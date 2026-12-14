//! Tyre marks: the retail trail system (`BrnParticle::Native::TrailSystem` / `TrailEmitter` / `TrailRenderer`) and the
//! wheel rules of `EffectsModule::HandleWheels` that feed it.
//!
//! A wheel that slides (the skid factor is above its surface's threshold) lays one point per 0.3 m of travel; a point
//! within 1.8 degrees of the line of the previous two moves the previous point instead, so a straight skid costs one
//! segment and a curve one per 0.3 m. A strip (emitter) holds 16 segments; a full one is continued by a new strip seeded
//! with its last segment. A wheel keeps its strip only while marks keep coming: after 1.5 steps without one, or a change
//! of mark type, the next mark starts a new strip. A strip is released 10 s after its last segment, and each segment
//! fades from the surface's start colour to its end colour over those 10 s. Marks are 0.25 m wide ribbons, drawn 3 cm
//! above the road.

use glam::Vec3;

/// Segments a strip holds (`KN_MAX_TRAIL_SIZE`).
pub const MAX_SEGMENTS: usize = 16;
/// Half the width of a mark, metres (`kvHalfTrailSize`).
const HALF_WIDTH: f32 = 0.125;
/// The mark is lifted this far above the road (`kTrailHeightAdjustment`).
const HEIGHT_LIFT: f32 = 0.03;
/// A new segment needs this much travel from the previous one, squared (`krTrailsMinSegmentLengthSquared`).
const MIN_SEGMENT_SQ: f32 = 0.09;
/// Directions closer than this cosine are one line (`flt_82010C18`).
const MERGE_COS: f32 = 0.9995;
/// A wheel's strip is dropped after this many steps without a mark.
const TIMEOUT_STEPS: f32 = 1.5;
/// A strip idle this long is released, and a mark fades over it (`krTrailBaseLife`).
const LIFE: f32 = 10.0;
/// The least skid factor any surface's threshold is below (the shipped thresholds are 0.2 to 0.3).
const MIN_SKID_FACTOR: f32 = 0.05;
/// A wheel whose contact point moved this far along its contact normal since last step lifted off (`HandleWheels`).
const NORMAL_DRIFT_MAX: f32 = 0.02;

/// What a surface asks of its marks (`visualfxsurface`): the colour a mark starts and ends with (RGBA, the alpha
/// multiplied by the skid strength), the skid factor needed to leave one and the mark type.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MarkSurface {
    pub start: [f32; 4],
    pub end: [f32; 4],
    pub threshold: f32,
    pub enabled: bool,
    pub kind: u8,
}

impl MarkSurface {
    /// Tarmac: the dark surface of `SURFACELIST.BIN` whose marks are nearly black (start 0.0144, end 0.0152, alpha 1 to 0,
    /// threshold 0.3, type 0). The collision data's surface ids are not decoded, so every surface uses it.
    pub const ROAD: MarkSurface = MarkSurface {
        start: [0.01444, 0.01444, 0.01444, 1.0],
        end: [0.01521, 0.01521, 0.01521, 0.0],
        threshold: 0.3,
        enabled: true,
        kind: 0,
    };
}

#[derive(Debug, Clone, Copy)]
struct Segment {
    pos: Vec3,
    tangent: Vec3,
    time: f32,
    strength: f32,
}

#[derive(Debug, Clone)]
struct Emitter {
    segs: Vec<Segment>,
    kind: u8,
    last_added: f32,
    /// Seeded with the last segment of a full strip: the first direction test reads it.
    continuance: bool,
    surface: MarkSurface,
}

impl Emitter {
    /// `TrailEmitter::AddTrailSegment`.
    fn add(&mut self, now: f32, contact: Vec3, normal: Vec3, strength: f32) -> bool {
        let pos = contact + Vec3::new(0.0, HEIGHT_LIFT, 0.0);
        let n = self.segs.len();
        let mut tangent = Vec3::X;
        if n != 0 {
            let prev = self.segs[n - 1].pos;
            let d = pos - prev;
            if d.length_squared() <= MIN_SEGMENT_SQ {
                return false;
            }
            let dir = d.normalize();
            tangent = dir.cross(normal);
            if n != 1 || self.continuance {
                // a strip of one, not continued, has no earlier direction: its first segment gets the real tangent below
                let before = if n >= 2 {
                    Some(self.segs[n - 2].pos)
                } else {
                    None
                };
                if let Some(before) = before {
                    let prev_dir = (prev - before).normalize_or_zero();
                    if dir.dot(prev_dir) > MERGE_COS {
                        self.segs[n - 1] = Segment {
                            pos,
                            tangent,
                            time: now,
                            strength,
                        };
                        self.last_added = now;
                        return true;
                    }
                }
            } else {
                self.segs[0].tangent = tangent;
            }
        }
        self.segs.push(Segment {
            pos,
            tangent,
            time: now,
            strength,
        });
        self.last_added = now;
        true
    }
}

/// One wheel's link to its current strip.
#[derive(Debug, Clone, Copy)]
struct WheelTrail {
    emitter: Option<usize>,
    /// Time of the last mark, -1 after the trail ended.
    last_trail_time: f32,
    prev_contact: Option<Vec3>,
}

/// What `HandleWheels` reads of a wheel each step.
#[derive(Debug, Clone, Copy)]
pub struct WheelContact {
    pub position: Vec3,
    pub normal: Vec3,
    pub on_ground: bool,
    pub attached: bool,
    pub skid: f32,
}

#[derive(Debug, Clone)]
pub struct SkidMarks {
    emitters: Vec<Option<Emitter>>,
    wheels: [WheelTrail; 4],
    now: f32,
    step: f32,
    /// Set whenever a segment is laid, so the drawn mesh is rebuilt.
    pub dirty: bool,
}

impl Default for SkidMarks {
    fn default() -> Self {
        Self::new()
    }
}

impl SkidMarks {
    pub fn new() -> Self {
        SkidMarks {
            emitters: Vec::new(),
            wheels: [WheelTrail {
                emitter: None,
                last_trail_time: -1.0,
                prev_contact: None,
            }; 4],
            now: 0.0,
            step: 1.0 / 60.0,
            dirty: false,
        }
    }

    pub fn now(&self) -> f32 {
        self.now
    }

    #[cfg(test)]
    fn is_empty(&self) -> bool {
        self.emitters.iter().all(|e| e.is_none())
    }

    /// A car was placed somewhere else: no strip may bridge the jump (`mbResetCarTransform`).
    pub fn reset_transform(&mut self) {
        for w in &mut self.wheels {
            w.last_trail_time = -1.0;
            w.prev_contact = None;
        }
    }

    fn attach(&mut self, kind: u8, surface: MarkSurface) -> usize {
        let e = Emitter {
            segs: Vec::with_capacity(MAX_SEGMENTS),
            kind,
            last_added: self.now,
            continuance: false,
            surface,
        };
        if let Some(i) = self.emitters.iter().position(|e| e.is_none()) {
            self.emitters[i] = Some(e);
            i
        } else {
            self.emitters.push(Some(e));
            self.emitters.len() - 1
        }
    }

    /// `TrailSystem::AddTrailSegment`.
    fn add(
        &mut self,
        wheel: usize,
        contact: Vec3,
        normal: Vec3,
        surface: MarkSurface,
        strength: f32,
    ) {
        let now = self.now;
        let existing = self.wheels[wheel].emitter;
        let mut need_new = existing.is_none();
        let (mut changed, mut timed_out, mut full) = (true, true, true);
        if let Some(i) = existing {
            let e = self.emitters[i].as_ref().expect("a wheel's strip exists");
            changed = surface.kind != e.kind;
            timed_out = now > self.step * TIMEOUT_STEPS + self.wheels[wheel].last_trail_time;
            full = e.segs.len() == MAX_SEGMENTS;
            need_new = changed || timed_out || full;
        }
        if need_new {
            let fresh = self.attach(surface.kind, surface);
            if existing.is_some() && full && !changed && !timed_out {
                let old = self.emitters[existing.unwrap()].as_ref().unwrap();
                let last = *old.segs.last().unwrap();
                let last_time = last.time;
                let e = self.emitters[fresh].as_mut().unwrap();
                e.segs.push(last);
                e.continuance = true;
                e.last_added = last_time;
            }
            self.wheels[wheel].emitter = Some(fresh);
        }
        if let Some(i) = self.wheels[wheel].emitter {
            self.wheels[wheel].last_trail_time = now;
            if let Some(e) = self.emitters[i].as_mut() {
                if e.add(now, contact, normal, strength) {
                    self.dirty = true;
                }
            }
        }
    }

    /// One physics step of `EffectsModule::HandleWheels`: lays or ends each wheel's trail. `surface_of` gives the mark
    /// surface under a contact.
    pub fn step(
        &mut self,
        dt: f32,
        wheels: &[Option<WheelContact>; 4],
        surface_of: impl Fn(Vec3) -> MarkSurface,
    ) {
        self.now += dt;
        self.step = dt;
        for (i, w) in wheels.iter().enumerate() {
            let Some(w) = w else {
                self.wheels[i].last_trail_time = -1.0;
                self.wheels[i].prev_contact = None;
                continue;
            };
            let mut ended = true;
            // no surface asks for less than this, so the lookup waits for a wheel that is sliding at all
            if w.on_ground && w.attached && w.skid > MIN_SKID_FACTOR {
                let drift = self.wheels[i]
                    .prev_contact
                    .map_or(0.0, |p| (w.position - p).dot(w.normal).abs());
                if !(drift > NORMAL_DRIFT_MAX) {
                    let surface = surface_of(w.position);
                    if surface.enabled && w.skid > surface.threshold {
                        self.add(i, w.position, w.normal, surface, w.skid);
                        ended = false;
                    }
                }
            }
            if ended {
                self.wheels[i].last_trail_time = -1.0;
            }
            self.wheels[i].prev_contact = Some(w.position);
        }
        self.release_old();
    }

    /// `TrailSystem::EndOfFrame`: strips idle for 10 s go.
    fn release_old(&mut self) {
        let now = self.now;
        for slot in &mut self.emitters {
            if slot.as_ref().is_some_and(|e| now - e.last_added > LIFE) {
                *slot = None;
                self.dirty = true;
            }
        }
        for w in &mut self.wheels {
            if w.emitter.is_some_and(|i| self.emitters[i].is_none()) {
                w.emitter = None;
            }
        }
    }

    /// The ribbons as a triangle list: positions and RGBA colours (age and strength applied, as the skid vertex program
    /// does). Each strip of n segments is 2n vertices; a strip of one segment draws nothing.
    pub fn build(&self) -> (Vec<([f32; 3], [u8; 4])>, Vec<u32>) {
        let mut verts: Vec<([f32; 3], [u8; 4])> = Vec::new();
        let mut idx: Vec<u32> = Vec::new();
        for e in self.emitters.iter().flatten() {
            if e.segs.len() < 2 {
                continue;
            }
            let base = verts.len() as u32;
            for s in &e.segs {
                let age = ((self.now - s.time) / LIFE).clamp(0.0, 1.0);
                let lerp = |a: f32, b: f32| a + (b - a) * age;
                let c = [
                    lerp(e.surface.start[0], e.surface.end[0]),
                    lerp(e.surface.start[1], e.surface.end[1]),
                    lerp(e.surface.start[2], e.surface.end[2]),
                ];
                let a = lerp(e.surface.start[3], e.surface.end[3]) * s.strength;
                let col = [
                    (c[0].clamp(0.0, 1.0) * 255.0) as u8,
                    (c[1].clamp(0.0, 1.0) * 255.0) as u8,
                    (c[2].clamp(0.0, 1.0) * 255.0) as u8,
                    (a.clamp(0.0, 1.0) * 255.0) as u8,
                ];
                let off = s.tangent * HALF_WIDTH;
                verts.push(((s.pos + off).to_array(), col));
                verts.push(((s.pos - off).to_array(), col));
            }
            for k in 0..e.segs.len() as u32 - 1 {
                let a = base + k * 2;
                idx.extend_from_slice(&[a, a + 1, a + 2, a + 1, a + 3, a + 2]);
            }
        }
        (verts, idx)
    }

    #[cfg(test)]
    fn segments(&self) -> Vec<usize> {
        self.emitters
            .iter()
            .flatten()
            .map(|e| e.segs.len())
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn slide(m: &mut SkidMarks, wheel: usize, at: Vec3, skid: f32) {
        let mut w = [None; 4];
        w[wheel] = Some(WheelContact {
            position: at,
            normal: Vec3::Y,
            on_ground: true,
            attached: true,
            skid,
        });
        m.step(1.0 / 60.0, &w, |_| MarkSurface::ROAD);
    }

    #[test]
    fn a_straight_skid_is_one_growing_segment_and_a_curve_is_one_per_30_cm() {
        let mut m = SkidMarks::new();
        for i in 0..200 {
            slide(&mut m, 0, Vec3::new(i as f32 * 0.1, 0.0, 0.0), 0.8);
        }
        // a dead straight line: the first two points, then the tip keeps moving
        assert_eq!(m.segments(), vec![2]);
        let mut m = SkidMarks::new();
        for i in 0..200 {
            let a = i as f32 * 0.03;
            slide(&mut m, 0, Vec3::new(a.cos() * 5.0, 0.0, a.sin() * 5.0), 0.8);
        }
        // a 5 m circle covers about 30 m of arc at 0.3 m a segment, 16 to a strip, continued by new strips
        let total: usize = m.segments().iter().sum();
        assert!(total > 30 && total < 140, "{total}");
        assert!(m.segments().iter().all(|&n| n <= MAX_SEGMENTS));
    }

    #[test]
    fn no_mark_below_the_threshold_and_the_trail_ends() {
        let mut m = SkidMarks::new();
        for i in 0..30 {
            slide(&mut m, 1, Vec3::new(i as f32 * 0.2, 0.0, 0.0), 0.1);
        }
        assert!(m.is_empty());
        for i in 0..30 {
            slide(&mut m, 1, Vec3::new(i as f32 * 0.2, 0.0, 0.0), 0.9);
        }
        assert!(!m.is_empty());
        // stop sliding, then slide again further on: a new strip, not a bridge
        for i in 30..40 {
            slide(&mut m, 1, Vec3::new(i as f32 * 0.2, 0.0, 0.0), 0.0);
        }
        for i in 40..60 {
            slide(&mut m, 1, Vec3::new(i as f32 * 0.2, 0.0, 0.0), 0.9);
        }
        assert_eq!(m.segments().len(), 2);
    }

    #[test]
    fn a_full_strip_is_continued_from_its_last_segment() {
        let mut m = SkidMarks::new();
        for i in 0..400 {
            let a = i as f32 * 0.05;
            slide(&mut m, 0, Vec3::new(a.cos() * 4.0, 0.0, a.sin() * 4.0), 0.9);
        }
        let s = m.segments();
        assert!(s.len() >= 2);
        // the second strip starts with the segment the first ended on
        let first_last = m.emitters[0].as_ref().unwrap().segs.last().unwrap().pos;
        let second_first = m.emitters[1].as_ref().unwrap().segs[0].pos;
        assert_eq!(first_last, second_first);
    }

    #[test]
    fn marks_fade_and_are_released_after_ten_seconds() {
        let mut m = SkidMarks::new();
        for i in 0..40 {
            slide(&mut m, 0, Vec3::new(0.0, 0.0, i as f32 * 0.4), 1.0);
        }
        let (v, _) = m.build();
        let fresh = v.last().unwrap().1[3];
        assert!(fresh > 200, "{fresh}");
        for _ in 0..300 {
            m.step(1.0 / 60.0, &[None; 4], |_| MarkSurface::ROAD);
        }
        let (v, _) = m.build();
        assert!(
            v.iter().all(|p| p.1[3] < 140),
            "half way through its life a mark is fainter"
        );
        for _ in 0..360 {
            m.step(1.0 / 60.0, &[None; 4], |_| MarkSurface::ROAD);
        }
        assert!(m.is_empty());
    }

    #[test]
    fn the_ribbon_is_a_quarter_metre_wide_and_lies_3_cm_above_the_road() {
        let mut m = SkidMarks::new();
        for i in 0..10 {
            slide(&mut m, 0, Vec3::new(0.0, 0.0, i as f32 * 0.4), 1.0);
        }
        let (v, idx) = m.build();
        assert!(!idx.is_empty());
        let (a, b) = (Vec3::from(v[0].0), Vec3::from(v[1].0));
        assert!((a.distance(b) - 0.25).abs() < 1e-4);
        assert!((a.y - 0.03).abs() < 1e-5 && (b.y - 0.03).abs() < 1e-5);
    }
}
