//! One police car: turns its [`Assignment`] (from [`crate::planner`]) into a [`UnitOrder`] for the
//! host's driver. Speeds are m/s, capped at [`SPEED_CAP`] (DESIGN, from the brief).
//!
//! # Execution per goal
//! - PATROL: walk the road graph. At each arrival (within 10 m of the section centre) pick a
//!   neighbour section, avoiding the one just left when there is another choice. Speed
//!   [`PATROL_SPEED`] (brief). Lights off.
//! - INVESTIGATE: drive to the assigned (believed) position at [`INVESTIGATE_SPEED`] (DESIGN).
//! - PURSUIT: aim at the planner's slot (a few metres behind the perp). Speed = the perp's speed
//!   from `speed_reaction_time` ago (MW `AIActionPursuitOffRoad` `mSpeedDelay.get_sample`) plus a
//!   catch-up term that grows with the gap (DESIGN).
//! - INTERCEPT: solve the time `t` for the unit (at max(own speed, 20 m/s)) to meet the perp moving
//!   at its velocity, capped at 3 s (brief). The aim point is `t` seconds of perp travel along the
//!   road ahead ([`road::walk_forward`]), falling back to the straight-line predicted point.
//!   Speed closes the gap to that point in `t` (MW `AIGoalHeadOnRam` uses `GetDesiredSpeedToTarget`).
//! - RAM: plain RAM aims at the perp's predicted centre, `tau <= 0.5 s` ahead. Contact RAM (formation
//!   finisher or collapse ring, slot nonzero) steers directly at the slot's contact point. Speed =
//!   perp speed + 10 m/s (brief). Direct steering within 35 m (`AIActionRam`).
//! - BOX_IN / SUPPORT: hold the planner's slot. Speed matches the perp, plus `k` times the slot's
//!   error along the perp's heading, where `k` = `0.4 + 0.8 * tightness` for BOX_IN and 0.3 for
//!   SUPPORT (DESIGN; MW speed rules are not transcribed here).
//! - BLOCK_ROUTE: drive to the planner's point; `hold` within 4 m (brief).
//! - SEARCH: drive to the planner's section at the search speed `search_mode_city_mph` (tuning).
//! - REGROUP: drive back to the planner's road point at [`REGROUP_SPEED`] (DESIGN).
//! - DISENGAGE: drive to the road section about 120 m away from the perp at [`DISENGAGE_SPEED`]
//!   (brief), lights off.
//! - RECOVER: MW `AIActionGetUnstuck` reverses for `fGetUnstuckDuration`; a `UnitOrder` cannot ask
//!   for reverse, so this is a DESIGN substitute: hold still (`hold`, speed 0) for [`RECOVER_HOLD`]
//!   (1 s) after the crash ends or the stuck state starts, then drive at [`RECOVER_SPEED`] (6 m/s)
//!   toward the nearest road section centre.
//!
//! Overtaking (DESIGN, brief): a route-driving unit with a slower unit within 12 m ahead in its own
//! lane offsets its target 3.5 m away from that car.
//!
//! When the perp is unseen the unit reasons from [`PoliceVehicleAI`]'s memory of the perp's speed
//! and from the believed position (never the perp's true position).
use crate::planner::{
    Frame, flat, flat_dir, motion_dir, perp_right, reference_point, road_point_ahead,
};
use crate::rng::Rng;
use crate::road::{RoadGraph, SectionId};
use crate::tuning::HeatTuning;
use crate::types::{
    Assignment, FormationKind, Goal, PerpSnapshot, UnitId, UnitOrder, UnitSnapshot,
};
use glam::{Vec2, Vec3};
use std::collections::VecDeque;

/// Brief: DESIGN cap on every desired speed, m/s.
pub const SPEED_CAP: f32 = 75.0;
/// Brief: PATROL speed.
pub const PATROL_SPEED: f32 = 14.0;
/// DESIGN.
pub const INVESTIGATE_SPEED: f32 = 22.0;
/// DESIGN.
pub const REGROUP_SPEED: f32 = 25.0;
/// Brief.
pub const DISENGAGE_SPEED: f32 = 20.0;
/// Brief: RECOVER drives out at 6 m/s after its hold.
pub const RECOVER_SPEED: f32 = 6.0;
/// Brief: RECOVER holds for 1 s.
pub const RECOVER_HOLD: f32 = 1.0;
/// Brief: ram speed over the perp.
/// DESIGN: a patrol farther than this (m) from the perp heads back towards it.
pub const PATROL_LEASH: f32 = 120.0;
pub const RAM_SPEED_BONUS: f32 = 10.0;
/// MW `AIActionHeadOnRam::Update`: `SetDriveSpeed(KPH2MPS(100))`.
pub const HEAD_ON_RAM_SPEED: f32 = 100.0 / 3.6;
/// Brief: intercept time cap.
pub const INTERCEPT_MAX_TIME: f32 = 3.0;
/// Brief: direct steering range.
pub const DIRECT_RANGE: f32 = 35.0;
/// Brief: a block holds within this distance.
pub const HOLD_RADIUS: f32 = 4.0;
/// Brief: overtaking look-ahead and sideways offset.
pub const OVERTAKE_RANGE: f32 = 12.0;
pub const OVERTAKE_OFFSET: f32 = 3.5;
/// Seconds of perp speed history kept (must exceed `speed_reaction_time`).
const HISTORY_SECONDS: f32 = 10.0;

/// Everything one unit needs for one tick.
pub struct UnitContext<'a> {
    pub dt: f32,
    pub unit: &'a UnitSnapshot,
    pub assignment: &'a Assignment,
    pub perp: &'a PerpSnapshot,
    pub believed: Option<Vec3>,
    pub perp_seen: bool,
    pub others: &'a [UnitSnapshot],
    pub tuning: &'a HeatTuning,
    pub road: &'a dyn RoadGraph,
    pub rng: &'a mut Rng,
}

/// Per-unit driving state.
pub struct PoliceVehicleAI {
    pub id: UnitId,
    time: f32,
    /// (time, perp speed) samples for the reaction delay.
    speed_history: VecDeque<(f32, f32)>,
    last_goal: Goal,
    recover_hold: f32,
    patrol_at: Option<SectionId>,
    patrol_from: Option<SectionId>,
}

impl PoliceVehicleAI {
    pub fn new(id: UnitId) -> Self {
        Self {
            id,
            time: 0.0,
            speed_history: VecDeque::new(),
            last_goal: Goal::Patrol,
            recover_hold: 0.0,
            patrol_at: None,
            patrol_from: None,
        }
    }

    /// The perp's speed as it was `delay` seconds ago (the latest sample at or before that time).
    fn delayed_speed(&self, delay: f32) -> f32 {
        let at = self.time - delay.max(0.0);
        let mut out = None;
        for (t, v) in &self.speed_history {
            if *t <= at {
                out = Some(*v);
            } else {
                break;
            }
        }
        out.or_else(|| self.speed_history.front().map(|s| s.1))
            .unwrap_or(0.0)
    }

    /// Advance the patrol route when the current section is reached.
    fn pick_patrol(&mut self, road: &dyn RoadGraph, pos: Vec3, perp: Vec3, rng: &mut Rng) {
        let arrived = self
            .patrol_at
            .is_none_or(|s| flat(road.centre(s) - pos).length() < 10.0);
        if !arrived {
            return;
        }
        let Some(current) = self.patrol_at.or_else(|| road.nearest(pos)) else {
            return;
        };
        let all = road.neighbours(current);
        let onward: Vec<SectionId> = all
            .iter()
            .copied()
            .filter(|n| Some(*n) != self.patrol_from)
            .collect();
        let options = if onward.is_empty() { all } else { onward };
        if options.is_empty() {
            self.patrol_at = Some(current);
            return;
        }
        // DESIGN: a patrol strayed beyond PATROL_LEASH cruises back towards the perp's area (the road that brings it
        // nearest); within it, it wanders freely, so the player keeps running into patrol cars
        let next = if flat(perp - pos).length() > PATROL_LEASH {
            options
                .iter()
                .copied()
                .min_by(|a, b| flat(road.centre(*a) - perp).length().total_cmp(&flat(road.centre(*b) - perp).length()))
                .unwrap_or(options[0])
        } else {
            options[rng.index(options.len())]
        };
        self.patrol_from = Some(current);
        self.patrol_at = Some(next);
    }

    /// Compute this tick's order.
    pub fn update(&mut self, ctx: UnitContext<'_>) -> UnitOrder {
        let UnitContext {
            dt,
            unit,
            assignment,
            perp,
            believed,
            perp_seen,
            others,
            tuning,
            road,
            rng,
        } = ctx;
        let dt = if dt.is_finite() { dt.max(0.0) } else { 0.0 };
        self.time += dt;
        let goal = assignment.goal;

        let ref_pos = reference_point(perp, believed, perp_seen);
        let ref_dir = motion_dir(perp.forward, perp.velocity);
        let frame = Frame::new(ref_pos, ref_dir);
        // Unseen: the last speed this unit saw (not the perp's true speed).
        let speed_now = if perp_seen {
            perp.speed.max(0.0)
        } else {
            self.speed_history
                .back()
                .map_or(perp.speed.max(0.0), |s| s.1)
        };
        self.speed_history.push_back((self.time, speed_now));
        while self
            .speed_history
            .front()
            .is_some_and(|s| s.0 < self.time - HISTORY_SECONDS)
        {
            self.speed_history.pop_front();
        }
        let delayed = self.delayed_speed(tuning.speed_reaction_time);

        let my_pos = unit.position;
        let my_dir = motion_dir(unit.forward, unit.velocity);
        let my_speed = unit.speed.abs();
        let perp_vel = if perp_seen {
            flat(perp.velocity)
        } else {
            ref_dir * speed_now
        };

        let mut o = UnitOrder {
            goal,
            target: my_pos,
            target_velocity: if perp_seen { perp.velocity } else { Vec3::ZERO },
            desired_speed: 0.0,
            aggression: 0.0,
            direct: false,
            lights: false,
            hold: false,
            boost: false,
        };

        if unit.wrecked {
            o.hold = true;
            self.last_goal = goal;
            return o;
        }

        let fury = crate::tuning::fury(tuning.heat);
        let mut route = false;
        match goal {
            Goal::Recover => {
                if self.last_goal != Goal::Recover {
                    self.recover_hold = RECOVER_HOLD;
                }
                if unit.crashing {
                    self.recover_hold = RECOVER_HOLD;
                } else {
                    self.recover_hold = (self.recover_hold - dt).max(0.0);
                }
                o.lights = true;
                if self.recover_hold > 0.0 {
                    o.hold = true;
                } else {
                    o.target = road.nearest(my_pos).map_or(my_pos, |s| road.centre(s));
                    o.desired_speed = RECOVER_SPEED;
                }
            }
            Goal::Patrol => {
                self.pick_patrol(road, my_pos, perp.position, rng);
                o.target = self.patrol_at.map_or(my_pos, |s| road.centre(s));
                o.desired_speed = PATROL_SPEED;
                route = true;
            }
            Goal::Investigate => {
                o.target = assignment.target.or(believed).unwrap_or(ref_pos);
                o.desired_speed = INVESTIGATE_SPEED;
                o.aggression = 0.2;
                o.lights = true;
                route = true;
            }
            Goal::Pursuit => {
                let gap = flat(ref_pos - my_pos).length();
                let catch_up = (gap - 20.0).clamp(0.0, 60.0) * 0.25;
                o.target = frame.to_world(assignment.slot);
                o.desired_speed = delayed + catch_up;
                o.aggression = 0.3;
                o.lights = true;
                route = true;
            }
            Goal::Intercept => {
                let rel = flat(ref_pos - my_pos);
                let t = intercept_time(
                    Vec2::new(rel.x, rel.z),
                    Vec2::new(perp_vel.x, perp_vel.z),
                    my_speed.max(20.0),
                    INTERCEPT_MAX_TIME,
                );
                let walk = perp_vel.length() * t;
                let predicted = ref_pos + perp_vel * t;
                // DESIGN: a (nearly) stopped perp is intercepted where it is, not on the road ahead
                let target = if perp_vel.length() < 3.0 { ref_pos } else { road_point_ahead(road, ref_pos, ref_dir, walk).unwrap_or(predicted) };
                let d = flat(target - my_pos).length();
                o.target = target;
                o.desired_speed = (d / t.max(0.5)).max(speed_now + 5.0);
                o.aggression = 0.6;
                o.lights = true;
                route = true;
            }
            Goal::Ram => {
                o.lights = true;
                if assignment.slot != Vec2::ZERO {
                    o.target = frame.to_world(assignment.slot);
                    o.direct = true;
                    o.desired_speed = speed_now + RAM_SPEED_BONUS * (1.0 + fury);
                    o.aggression = if assignment.formation.is_some() {
                        tuning.collapse_aggression
                    } else {
                        1.0
                    };
                } else {
                    let gap = flat(ref_pos - my_pos).length();
                    let tau = (gap / my_speed.max(5.0)).min(0.5);
                    o.target = ref_pos + perp_vel * tau;
                    o.direct = perp_seen && gap < DIRECT_RANGE;
                    o.desired_speed = speed_now + RAM_SPEED_BONUS * (1.0 + fury);
                    o.aggression = 1.0;
                    // DESIGN: at high heat a rammer boosts into the perp
                    o.boost = fury >= 0.5 && gap > 8.0;
                    o.direct = o.direct || (perp_seen && gap < DIRECT_RANGE * (1.0 + fury));
                }
            }
            Goal::HeadOnRam => {
                // MW `AIActionHeadOnRam`: drive at the perp at 100 km/h, steering at where it will be (`AISteer::Ram`, not
                // decompiled: the intercept point is ours), straight at it once close
                let rel = flat(ref_pos - my_pos);
                let t = intercept_time(Vec2::new(rel.x, rel.z), Vec2::new(perp_vel.x, perp_vel.z), my_speed.max(HEAD_ON_RAM_SPEED), INTERCEPT_MAX_TIME);
                o.target = ref_pos + perp_vel * t;
                o.desired_speed = HEAD_ON_RAM_SPEED;
                o.aggression = 1.0;
                o.lights = true;
                o.direct = perp_seen && rel.length() < DIRECT_RANGE * 2.0;
                route = !o.direct;
            }
            Goal::BoxIn | Goal::Support => {
                let target = frame.to_world(assignment.slot);
                let to_slot = flat(target - my_pos);
                // Positive when the slot is ahead of this unit along the perp's heading.
                let err = to_slot.dot(ref_dir);
                let tight = match assignment.formation {
                    Some(FormationKind::RollingBlock) => tuning.rolling_block_tightness,
                    Some(FormationKind::BoxIn) => tuning.boxin_tightness,
                    _ => 0.5,
                };
                let is_box = goal == Goal::BoxIn;
                let k = if is_box { 0.4 + 0.8 * tight } else { 0.3 };
                o.target = target;
                o.desired_speed = speed_now + k * err;
                o.direct = is_box && perp_seen && to_slot.length() < DIRECT_RANGE;
                o.aggression = if is_box { 0.3 + 0.4 * tight } else { 0.2 };
                o.lights = true;
            }
            Goal::BlockRoute => {
                let t = assignment.target.unwrap_or(my_pos);
                let d = flat(t - my_pos).length();
                o.target = t;
                o.hold = d < HOLD_RADIUS;
                o.desired_speed = if o.hold {
                    0.0
                } else {
                    (d * 0.6).clamp(6.0, 30.0)
                };
                o.lights = true;
            }
            Goal::Search => {
                // MW `AIActionTraffic`: search mode cruises at `SearchModeHwyMPH` on highways, `SearchModeCityMPH` elsewhere
                let highway = unit.section.is_some_and(|s| road.is_highway(s));
                let mph = if highway { tuning.search_mode_hwy_mph } else { tuning.search_mode_city_mph } * 0.44704;
                o.target = assignment.target.unwrap_or(ref_pos);
                o.desired_speed = if mph.is_finite() { mph } else { 20.0 };
                o.aggression = 0.1;
                o.lights = true;
                route = true;
            }
            Goal::Regroup => {
                o.target = assignment.target.unwrap_or(ref_pos);
                o.desired_speed = REGROUP_SPEED;
                o.lights = true;
                route = true;
            }
            Goal::Disengage => {
                o.target = assignment.target.unwrap_or_else(|| {
                    let away = my_pos + flat_dir(my_pos - ref_pos) * 120.0;
                    road.nearest(away).map_or(away, |s| road.centre(s))
                });
                o.desired_speed = DISENGAGE_SPEED;
                o.lights = false;
                route = true;
            }
        }

        if route {
            overtake(&mut o, unit, others, my_pos, my_dir);
        }
        if o.hold {
            o.desired_speed = 0.0;
        }
        o.desired_speed = if o.desired_speed.is_finite() {
            o.desired_speed.clamp(0.0, SPEED_CAP)
        } else {
            0.0
        };
        o.aggression = if o.aggression.is_finite() {
            o.aggression.clamp(0.0, 1.0)
        } else {
            0.0
        };
        if !o.target.is_finite() {
            o.target = my_pos;
        }
        if !o.target_velocity.is_finite() {
            o.target_velocity = Vec3::ZERO;
        }
        self.last_goal = goal;
        o
    }
}

/// Time (s) for a unit to reach a point moving at `vp`, driving at `vu`, from relative position
/// `rel` (target minus unit, ground plane). Smallest positive root of
/// `|rel + vp t| = vu t`, capped at `cap`.
pub fn intercept_time(rel: Vec2, vp: Vec2, vu: f32, cap: f32) -> f32 {
    let a = vp.dot(vp) - vu * vu;
    let b = 2.0 * rel.dot(vp);
    let c = rel.dot(rel);
    let mut roots: Vec<f32> = Vec::new();
    if a.abs() < 1e-6 {
        if b.abs() > 1e-6 {
            roots.push(-c / b);
        }
    } else {
        let disc = b * b - 4.0 * a * c;
        if disc >= 0.0 {
            let sq = disc.sqrt();
            roots.push((-b - sq) / (2.0 * a));
            roots.push((-b + sq) / (2.0 * a));
        }
    }
    roots
        .into_iter()
        .filter(|t| t.is_finite() && *t > 0.0)
        .fold(None, |best: Option<f32>, t| {
            Some(best.map_or(t, |b| b.min(t)))
        })
        .unwrap_or(cap)
        .min(cap)
}

/// Sidestep the target away from the first slower unit close ahead in the same lane.
fn overtake(
    o: &mut UnitOrder,
    me: &UnitSnapshot,
    others: &[UnitSnapshot],
    my_pos: Vec3,
    my_dir: Vec3,
) {
    let right = perp_right(my_dir);
    for other in others {
        if other.id == me.id || other.wrecked || other.crashing {
            continue;
        }
        let rel = flat(other.position - my_pos);
        let along = rel.dot(my_dir);
        let lateral = rel.dot(right);
        let same_way = flat_dir(other.forward).dot(my_dir) > 0.7;
        if along > 0.0
            && along < OVERTAKE_RANGE
            && lateral.abs() < 4.0
            && same_way
            && other.speed.abs() < o.desired_speed
        {
            let side = if lateral >= 0.0 { -1.0 } else { 1.0 };
            o.target += right * side * OVERTAKE_OFFSET;
            return;
        }
    }
}
