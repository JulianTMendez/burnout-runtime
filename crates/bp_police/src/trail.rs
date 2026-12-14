//! DESIGN (not from MW): tail-chasing along the perp's own driven line. A chasing cop that is on the line the perp
//! drove follows it point by point, so it takes every turn the perp took instead of aiming at a point in the perp's
//! frame (which, after a turn, lies inside the corner and sends the cop into the buildings or past the junction).
//! Its speed is the perp's plus a catch-up term, capped by the bends ahead on the line (it brakes for the turns the
//! perp took), and it boosts to close a gap on a straight.

use glam::{Vec2, Vec3};
use std::collections::VecDeque;

/// DESIGN: the perp's line is sampled every this many metres.
const SPACING: f32 = 2.5;
/// DESIGN: and kept for this many metres behind the perp.
const MAX_LENGTH: f32 = 600.0;
/// DESIGN: a jump this long between samples is a reset/respawn: the line starts again.
const JUMP: f32 = 40.0;
/// DESIGN: a height change this big between samples (a fall, a reset) also restarts the line.
const CLIMB: f32 = 8.0;
/// DESIGN: a cop within this ground distance of the line joins it.
pub const JOIN: f32 = 12.0;
/// DESIGN: a cop already on the line keeps it while within this distance (hysteresis).
pub const KEEP: f32 = 25.0;
/// DESIGN: within this distance (along the line) of the perp the director's close-range orders (ram, box-in) apply.
const CLOSE: f32 = 18.0;
/// DESIGN: the gap the follower settles at.
const FOLLOW_GAP: f32 = 10.0;
/// DESIGN: catch-up speed per metre of extra gap, and its cap (m/s).
/// MW `AIActionRace::GetPotentialSpeed` (pursuit): a cop behind the perp asks for the perp's speed plus
/// `KPH2MPS(200) * 0.01` = 0.556 m/s per metre of gap.
const CATCH_UP_GAIN: f32 = 200.0 / 3.6 * 0.01;
const CATCH_UP_MAX: f32 = 25.0;
/// DESIGN: lateral acceleration a cop takes a bend at (m/s^2) and the deceleration it plans braking with.
const LATERAL_ACCEL: f32 = 11.0;
const BRAKING: f32 = 9.0;
/// DESIGN: bends are measured over chords this long.
const BEND_CHORD: f32 = 10.0;
/// DESIGN: a gap this long on a line straight enough to run flat out is closed with boost.
const BOOST_GAP: f32 = 25.0;

/// The perp's recent line, oldest point first.
#[derive(Debug, Default, Clone)]
pub struct Trail {
    points: VecDeque<Vec3>,
    length: f32,
}

/// How a cop on the line should drive this tick.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrailFollow {
    /// The point on the line to steer at.
    pub target: Vec3,
    pub desired_speed: f32,
    pub boost: bool,
    /// Distance along the line from the cop to the perp.
    pub gap: f32,
}

fn flat(v: Vec3) -> Vec2 {
    Vec2::new(v.x, v.z)
}

impl Trail {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn len(&self) -> usize {
        self.points.len()
    }

    pub fn is_empty(&self) -> bool {
        self.points.is_empty()
    }

    pub fn clear(&mut self) {
        self.points.clear();
        self.length = 0.0;
    }

    /// Record the perp's position (call every tick).
    pub fn push(&mut self, position: Vec3) {
        if !position.is_finite() {
            return;
        }
        if let Some(&last) = self.points.back() {
            let d = flat(position - last).length();
            if d > JUMP || (position.y - last.y).abs() > CLIMB {
                self.clear();
            } else if d < SPACING {
                return;
            } else {
                self.length += d;
            }
        }
        self.points.push_back(position);
        while self.length > MAX_LENGTH && self.points.len() > 2 {
            let a = self.points.pop_front().unwrap();
            self.length -= flat(self.points[0] - a).length();
        }
    }

    /// The point `distance` metres back along the line from the perp at `perp`, with the line's direction there
    /// (toward the perp): where a reinforcement can enter the chase behind the perp. None if the line is shorter.
    pub fn behind(&self, perp: Vec3, distance: f32) -> Option<(Vec3, Vec3)> {
        let mut s = 0.0;
        let mut next = perp;
        for &p in self.points.iter().rev() {
            let step = flat(next - p).length();
            if s + step >= distance && step > 1e-3 {
                let t = (distance - s) / step;
                let at = next.lerp(p, t);
                let dir = (next - p).normalize_or_zero();
                return Some((at, Vec3::new(dir.x, 0.0, dir.z).normalize_or_zero()));
            }
            s += step;
            next = p;
        }
        None
    }

    /// The follow for a cop at `here` moving at `speed` (forward `forward`), the perp at `perp` doing `perp_speed`.
    /// `reach` is how close to the line the cop must be (`JOIN`, or `KEEP` once it is following); `fury`
    /// (`tuning::fury`) makes it close gaps harder and boost sooner. None: the cop is
    /// not on the line, is facing back along it, or is close enough for the director's own close-range orders.
    pub fn follow(&self, here: Vec3, forward: Vec3, speed: f32, perp: Vec3, perp_speed: f32, reach: f32, fury: f32) -> Option<TrailFollow> {
        if self.points.len() < 2 {
            return None;
        }
        let h = flat(here);
        let (k, d) = self
            .points
            .iter()
            .enumerate()
            .map(|(i, p)| (i, flat(*p).distance(h)))
            .min_by(|a, b| a.1.total_cmp(&b.1))?;
        if d > reach {
            return None;
        }
        let k = k.min(self.points.len() - 2);
        // the line's direction where the cop joins it; a cop facing back along it is not tailing
        let along = (flat(self.points[k + 1]) - flat(self.points[k])).normalize_or_zero();
        let fwd = flat(forward).normalize_or_zero();
        if fwd != Vec2::ZERO && along.dot(fwd) < -0.3 {
            return None;
        }
        // arc lengths from the join point, and the perp's own position as the line's last point
        let mut line: Vec<(f32, Vec3)> = Vec::with_capacity(self.points.len() - k + 1);
        let mut s = 0.0;
        let mut prev = self.points[k];
        for &p in self.points.iter().skip(k) {
            s += flat(p - prev).length();
            line.push((s, p));
            prev = p;
        }
        s += flat(perp - prev).length();
        line.push((s, perp));
        let gap = s;
        if gap < CLOSE {
            return None;
        }
        let lookahead = (10.0 + 0.6 * speed.max(0.0)).clamp(12.0, 35.0).min(gap);
        let target = point_at(&line, lookahead);
        // the bends ahead: each chord's turn sets a cornering speed, reachable by braking from here
        let horizon = (speed.max(0.0) * 2.5).max(40.0).min(gap);
        let mut cap = f32::MAX;
        let mut a = 0.0;
        while a + 2.0 * BEND_CHORD <= horizon {
            let (p0, p1, p2) = (point_at(&line, a), point_at(&line, a + BEND_CHORD), point_at(&line, a + 2.0 * BEND_CHORD));
            let (u, v) = (flat(p1 - p0).normalize_or_zero(), flat(p2 - p1).normalize_or_zero());
            let angle = u.perp_dot(v).atan2(u.dot(v)).abs();
            if angle > 0.05 {
                let radius = BEND_CHORD / angle;
                let corner = (LATERAL_ACCEL * radius).sqrt();
                cap = cap.min((corner * corner + 2.0 * BRAKING * (a + BEND_CHORD)).sqrt());
            }
            a += BEND_CHORD * 0.5;
        }
        let catch_up = ((gap - FOLLOW_GAP) * CATCH_UP_GAIN * (1.0 + fury)).clamp(0.0, CATCH_UP_MAX * (1.0 + 0.6 * fury));
        let wanted = (perp_speed.max(0.0) + catch_up).max(8.0);
        let desired_speed = wanted.min(cap);
        // MW cops in pursuit have unlimited NOS (`mUsableNOS = 1`) and fire it on a speed gap (`fNosSpeedGapOn`); here the gap
        // is to the speed the line allows, so they boost out of every corner and down every straight while behind
        let boost = gap > BOOST_GAP * (1.0 - 0.65 * fury) && speed > 10.0 && cap > speed + 4.0 && wanted > speed + 2.0;
        Some(TrailFollow { target, desired_speed, boost, gap })
    }
}

/// The point `s` metres along `line` (arc length, point), clamped to its ends.
fn point_at(line: &[(f32, Vec3)], s: f32) -> Vec3 {
    let i = line.partition_point(|(a, _)| *a < s);
    if i == 0 {
        return line[0].1;
    }
    if i >= line.len() {
        return line[line.len() - 1].1;
    }
    let (s0, p0) = line[i - 1];
    let (s1, p1) = line[i];
    let t = if s1 > s0 { (s - s0) / (s1 - s0) } else { 0.0 };
    p0.lerp(p1, t)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A line driven 200 m north, then a right-angle turn east for 100 m.
    fn l_shaped() -> Trail {
        let mut t = Trail::new();
        for i in 0..=80 {
            t.push(Vec3::new(0.0, 0.0, i as f32 * 2.5));
        }
        for i in 1..=40 {
            t.push(Vec3::new(i as f32 * 2.5, 0.0, 200.0));
        }
        t
    }

    #[test]
    fn a_cop_on_the_line_steers_along_it_round_the_corner_not_across_it() {
        let t = l_shaped();
        let perp = Vec3::new(100.0, 0.0, 200.0);
        // cop 15 m before the corner, still heading north
        let f = t.follow(Vec3::new(0.5, 0.0, 185.0), Vec3::Z, 20.0, perp, 20.0, JOIN, 0.0).expect("on the line");
        // the target is on the line: up to the corner then along the new road, never cutting the corner diagonally
        let on_first_leg = f.target.x.abs() < 0.6 && f.target.z <= 200.1;
        let on_second_leg = (f.target.z - 200.0).abs() < 0.6;
        assert!(on_first_leg || on_second_leg, "target {:?} is off the driven line", f.target);
        // a right angle 15 m ahead: it must be slowing for it, whatever the 100 m gap asks for
        assert!(f.desired_speed < 20.0, "no braking for the corner: {}", f.desired_speed);
        assert!(!f.boost);
    }

    #[test]
    fn a_cop_far_behind_on_a_straight_closes_with_boost() {
        let mut t = Trail::new();
        for i in 0..=160 {
            t.push(Vec3::new(0.0, 0.0, i as f32 * 2.5));
        }
        let perp = Vec3::new(0.0, 0.0, 400.0);
        let f = t.follow(Vec3::new(0.0, 0.0, 100.0), Vec3::Z, 30.0, perp, 30.0, JOIN, 0.0).unwrap();
        assert!(f.desired_speed > 45.0, "should run faster than the perp to close 300 m: {}", f.desired_speed);
        assert!(f.boost);
        assert!((f.gap - 300.0).abs() < 3.0);
    }

    #[test]
    fn off_the_line_wrong_way_or_close_in_there_is_no_follow() {
        let t = l_shaped();
        let perp = Vec3::new(100.0, 0.0, 200.0);
        assert!(t.follow(Vec3::new(40.0, 0.0, 100.0), Vec3::Z, 20.0, perp, 20.0, JOIN, 0.0).is_none(), "40 m off the line");
        assert!(t.follow(Vec3::new(0.0, 0.0, 100.0), -Vec3::Z, 20.0, perp, 20.0, JOIN, 0.0).is_none(), "facing back along it");
        assert!(t.follow(Vec3::new(90.0, 0.0, 200.0), Vec3::X, 20.0, perp, 20.0, JOIN, 0.0).is_none(), "10 m behind the perp");
    }

    #[test]
    fn a_point_behind_the_perp_lies_back_along_the_line() {
        let t = l_shaped();
        let perp = Vec3::new(100.0, 0.0, 200.0);
        let (at, dir) = t.behind(perp, 150.0).unwrap();
        // 100 m back along the east leg is the corner; 50 m more is down the north leg, heading north
        assert!(at.x.abs() < 0.6 && (at.z - 150.0).abs() < 1.0, "{at:?}");
        assert!(dir.dot(Vec3::Z) > 0.99, "{dir:?}");
        assert!(t.behind(perp, 5000.0).is_none());
    }

    #[test]
    fn the_line_is_bounded_and_restarts_after_a_jump() {
        let mut t = Trail::new();
        for i in 0..2000 {
            t.push(Vec3::new(0.0, 0.0, i as f32 * 2.5));
        }
        assert!(t.len() <= (MAX_LENGTH / SPACING) as usize + 2, "{} points", t.len());
        t.push(Vec3::new(5000.0, 0.0, 0.0));
        assert_eq!(t.len(), 1);
    }
}
