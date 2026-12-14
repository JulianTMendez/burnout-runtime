//! Runtime deformation of a car: sensors that dent under impulses, tag points that follow them,
//! driven points solved from pairs of tag points, and the skin-offset array the renderer uses.
//!
//! Re-implemented from the documented behaviour of the original (sensor impulse absorption,
//! neighbour pass-on, tag blend, two-pass distance constraint). Everything here is in the
//! handling-body frame (x left, y up, z forward, origin at the centre of mass). Confidence: STRONG
//! for the order of operations and the tabulated constants; LIKELY for the hull limit box (the
//! original's drive-time limit attribute is not decoded here). Scratch marks follow the original's
//! sensor scratch ladder (`BrnDeformableObject::ApplyContact`): sliding contacts wear each sensor's paint
//! up to 0.75, which the tag points and driven points blend into the skin rows' scratch lane.

use crate::{DeformationSpec, NUM_DIRECTIONS};
use std::sync::Arc;

type V3 = [f32; 3];

fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn scale(a: V3, s: f32) -> V3 {
    [a[0] * s, a[1] * s, a[2] * s]
}
fn dot(a: V3, b: V3) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn normalize(a: V3) -> V3 {
    let l = dot(a, a).sqrt();
    if l > 1e-12 {
        scale(a, 1.0 / l)
    } else {
        a
    }
}

/// The six signed axes the impulses and limits are indexed by: +x, -x, +y, -y, +z, -z.
pub const AXES: [V3; NUM_DIRECTIONS] = [[1.0, 0.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0], [0.0, 0.0, -1.0]];

/// Which absorption curve applies (the original switches it with the crash state and game mode).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AbsorptionSet {
    Normal = 0,
    AiCrashing = 1,
    PlayerExtremeCrash = 2,
    Shutdown = 3,
    Invincible = 4,
}

/// (absorption, speed for max absorption, proportion to speed) per set and absorption level 0..9.
const CURVE: [[[f32; 3]; 10]; 5] = [
    [[0.98, 80.0, 0.0], [0.90, 80.0, 0.0], [0.80, 80.0, 0.6], [0.70, 80.0, 0.6], [0.60, 80.0, 0.6], [0.50, 80.0, 0.6], [0.40, 80.0, 0.6], [0.30, 80.0, 0.6], [0.20, 80.0, 0.6], [0.10, 80.0, 0.6]],
    [[0.98, 30.0, 0.5], [0.95, 30.0, 0.5], [0.92, 30.0, 0.5], [0.91, 30.0, 0.4], [0.90, 30.0, 0.4], [0.80, 30.0, 0.4], [0.50, 30.0, 0.4], [0.30, 30.0, 0.4], [0.20, 30.0, 0.4], [0.10, 30.0, 0.4]],
    [[0.98, 30.0, 1.0], [0.90, 30.0, 1.0], [0.80, 30.0, 0.7], [0.70, 30.0, 0.7], [0.60, 30.0, 0.7], [0.50, 30.0, 0.7], [0.40, 30.0, 0.7], [0.30, 30.0, 0.7], [0.20, 30.0, 0.7], [0.10, 30.0, 0.7]],
    [[0.98, 30.0, 0.5], [0.95, 30.0, 0.5], [0.92, 30.0, 0.5], [0.91, 30.0, 0.4], [0.90, 30.0, 0.4], [0.80, 30.0, 0.4], [0.50, 30.0, 0.4], [0.30, 30.0, 0.4], [0.20, 30.0, 0.4], [0.10, 30.0, 0.4]],
    [[0.0, 100.0, 0.0]; 10],
];
/// Per-direction scale of the speed-for-max-absorption column.
const SPEED_SCALE: [f32; NUM_DIRECTIONS] = [0.5, 0.5, 1.0, 0.2, 1.0, 1.0];
/// Per-set scale of the compression limits.
const SET_LIMIT_SCALE: [f32; 5] = [1.0, 1.0, 1.5, 1.25, 1.0];
/// Fraction of each limit usable while driving normally (1.0 once the car is crashing).
const DRIVE_TIME_FACTOR: f32 = 0.2;
const MIN_LIMIT: f32 = 0.01;
/// The scratch ladder's rows: wear per metre of sliding per unit of (scaled, capped) impulse, the impulse cap, the
/// multiplier while the car is crashing, and the level sliding alone can wear a sensor to.
const SCRATCH_RATE: f32 = 1.5e-4;
const SCRATCH_MAX_IMPULSE: f32 = 1000.0;
const SCRATCH_CRASH_SCALE: f32 = 5.0;
const SCRATCH_CAP: f32 = 0.75;
/// Safety bound on the neighbour chain (the authored chains end at the body slot).
const MAX_CHAIN: usize = 64;

/// One contact's effect on the car, already reduced to what the sensors need.
#[derive(Debug, Clone, Copy)]
pub struct Impulse {
    /// Impulse on the car in the body frame (direction * magnitude), N s.
    pub local: V3,
    /// `1/m + n . ((I^-1 (r x n)) x r)` for the contact, used to turn impulse into travel.
    pub inv_inertia: f32,
    /// Closing speed along the contact normal, m/s (>= 0).
    pub speed: f32,
    pub dt: f32,
    pub set: AbsorptionSet,
    pub crashing: bool,
}

#[derive(Debug, Clone)]
struct DrivenState {
    pos: V3,
    /// Unit vector from the A-B axis out to the point's rest position (keeps the solve on its side).
    side: V3,
}

#[derive(Debug, Clone)]
pub struct DeformState {
    pub spec: Arc<DeformationSpec>,
    /// Current centre of each sensor sphere (body frame).
    pub centres: Vec<V3>,
    /// Largest impulse each sensor received (used by the detachment tests).
    pub peak_impulse: Vec<f32>,
    /// How worn the paint around each sensor is (0 = new, at most 0.75 from sliding contact).
    pub scratch: Vec<f32>,
    tag_pos: Vec<V3>,
    driven: Vec<DrivenState>,
    slot_to_sensor: [Option<usize>; 32],
    /// Sensors may not travel past the hull box (half extents).
    limit_half: V3,
    /// Times the chain bound was hit (diagnostic; expected to stay 0).
    pub chain_overruns: u32,
    skinned_tags: Vec<usize>,
    /// Hinged and detached body parts.
    pub(crate) sim: crate::parts::PartSim,
}

impl DeformState {
    pub fn new(spec: Arc<DeformationSpec>) -> Self {
        let centres: Vec<V3> = spec.sensors.iter().map(|s| s.offset).collect();
        let mut slot_to_sensor = [None; 32];
        for (i, s) in spec.sensors.iter().enumerate() {
            if let Some(slot) = slot_to_sensor.get_mut(s.scene_index as usize) {
                *slot = Some(i);
            }
        }
        let skinned_tags = spec.tags.iter().enumerate().filter(|(_, t)| t.skinned).map(|(i, _)| i).collect();
        let limit_half = spec.handling_body_dimensions;
        let mut st = DeformState {
            peak_impulse: vec![0.0; centres.len()],
            scratch: vec![0.0; centres.len()],
            tag_pos: vec![[0.0; 3]; spec.tags.len()],
            driven: Vec::new(),
            centres,
            slot_to_sensor,
            limit_half,
            chain_overruns: 0,
            skinned_tags,
            sim: crate::parts::PartSim::new(spec.parts.len()),
            spec,
        };
        st.update_tags();
        st.driven = st
            .spec
            .driven
            .iter()
            .map(|d| {
                let a = st.spec.tags[d.tag_a as usize].initial_position;
                let b = st.spec.tags[d.tag_b as usize].initial_position;
                let axis = normalize(sub(b, a));
                let to_point = sub(d.initial_position, a);
                let side = sub(to_point, scale(axis, dot(to_point, axis)));
                let side = if side.iter().any(|x| x.abs() > 1.2e-7) { normalize(side) } else { side };
                DrivenState { pos: d.initial_position, side }
            })
            .collect();
        st.update_driven();
        st.sim.exhausts = st.spec.parts.iter().filter(|p| matches!(p.part_type, 84 | 85)).count();
        st
    }

    /// Put every sensor back to rest.
    pub fn reset(&mut self) {
        for (c, s) in self.centres.iter_mut().zip(&self.spec.sensors) {
            *c = s.offset;
        }
        self.peak_impulse.iter_mut().for_each(|p| *p = 0.0);
        self.scratch.iter_mut().for_each(|p| *p = 0.0);
        self.sim.reset();
        self.sim.exhausts = self.spec.parts.iter().filter(|p| matches!(p.part_type, 84 | 85)).count();
        for (d, s) in self.driven.iter_mut().zip(&self.spec.driven) {
            d.pos = s.initial_position;
        }
        self.update();
    }

    /// How far a sensor has moved from rest.
    pub fn sensor_displacement(&self, i: usize) -> V3 {
        sub(self.centres[i], self.spec.sensors[i].offset)
    }

    /// `DeformableObject::UpdateDeformedBBox` against `CalculateDriveTimeLimits` (BrnDeformableObject_BBox.cpp): is the
    /// car crushed past what it can still be driven with? The box over the sensor spheres at rest, shrunk by the car's
    /// drive-time deform limits (`mDrivetimeDeformLimits` x, y, z, w: max.x/min.x by x, max.y by y, max.z by w, min.z by
    /// z, min.y by nothing), must still contain the box over the deformed sensor spheres, to 0.01 m per axis.
    pub fn beyond_drive_time_limits(&self, limits: [f32; 4]) -> bool {
        const TOLERANCE: f32 = 0.01;
        let bounds = |points: &mut dyn Iterator<Item = (V3, f32)>| {
            let (mut lo, mut hi) = ([0.0f32; 3], [0.0f32; 3]);
            for (c, r) in points {
                for k in 0..3 {
                    hi[k] = hi[k].max(c[k] + r);
                    lo[k] = lo[k].min(c[k] - r);
                }
            }
            (lo, hi)
        };
        let (mut lim_lo, mut lim_hi) = bounds(&mut self.spec.sensors.iter().map(|s| (s.offset, s.radius)));
        lim_hi[0] -= limits[0];
        lim_hi[1] -= limits[1];
        lim_hi[2] -= limits[3];
        lim_lo[0] += limits[0];
        lim_lo[2] += limits[2];
        let (lo, hi) = bounds(&mut self.centres.iter().zip(&self.spec.sensors).map(|(c, s)| (*c, s.radius)));
        (0..3).any(|k| -TOLERANCE > lim_lo[k] - lo[k] || lim_hi[k] - hi[k] > TOLERANCE)
    }

    /// Largest displacement magnitude over all sensors.
    pub fn max_displacement(&self) -> f32 {
        (0..self.centres.len()).map(|i| dot(self.sensor_displacement(i), self.sensor_displacement(i)).sqrt()).fold(0.0, f32::max)
    }

    /// Largest scratch amount over all sensors.
    pub fn max_scratch(&self) -> f32 {
        self.scratch.iter().copied().fold(0.0, f32::max)
    }

    /// The scratch ladder for one sliding contact at `sensor`: `sliding_speed` is the length of the contact's
    /// tangential relative velocity (m/s) and `scaled_impulse` the contact's impulse magnitude scaled by
    /// `min(sliding_speed, 1)`. The wear grows with both, five times as fast while crashing, and never pushes a
    /// sensor past 0.75 (a level it may already exceed from elsewhere stays).
    pub fn add_scratch(&mut self, sensor: usize, sliding_speed: f32, scaled_impulse: f32, dt: f32, crashing: bool) {
        let Some(level) = self.scratch.get_mut(sensor) else { return };
        let mut add = sliding_speed * dt * SCRATCH_RATE * scaled_impulse.min(SCRATCH_MAX_IMPULSE);
        if crashing {
            add *= SCRATCH_CRASH_SCALE;
        }
        let now = (*level + add).max(0.0);
        *level = now.min(level.max(SCRATCH_CAP));
    }

    /// A tag point's scratch amount: its two sensors' wear weighted like the tag point's position blend.
    pub fn tag_scratch(&self, i: usize) -> f32 {
        let t = &self.spec.tags[i];
        self.scratch[t.sensor_a as usize] * t.weight_a + self.scratch[t.sensor_b as usize] * t.weight_b
    }

    /// Recompute tag and driven points from the sensors.
    pub fn update(&mut self) {
        self.update_tags();
        self.update_driven();
    }

    fn update_tags(&mut self) {
        for (i, t) in self.spec.tags.iter().enumerate() {
            let a = add(self.centres[t.sensor_a as usize], t.offset_a);
            let b = add(self.centres[t.sensor_b as usize], t.offset_b);
            self.tag_pos[i] = add(scale(a, t.weight_a_lane), scale(b, t.weight_b_lane));
        }
    }

    fn resolve(pos: V3, end: V3, side: V3, dist: f32) -> V3 {
        let mut d = sub(pos, end);
        let along = dot(side, d).min(0.0);
        d = sub(d, scale(side, along));
        add(end, scale(normalize(d), dist))
    }

    fn update_driven(&mut self) {
        for (i, d) in self.spec.driven.iter().enumerate() {
            let pa = self.tag_pos[d.tag_a as usize];
            let pb = self.tag_pos[d.tag_b as usize];
            let side = self.driven[i].side;
            let mut p = self.driven[i].pos;
            p = Self::resolve(p, pa, side, d.distance_a);
            p = Self::resolve(p, pb, side, d.distance_b);
            self.driven[i].pos = p;
        }
    }

    pub fn tag_position(&self, i: usize) -> V3 {
        self.tag_pos[i]
    }

    pub fn driven_position(&self, i: usize) -> V3 {
        self.driven[i].pos
    }

    /// Number of rows in the skin-offset array (skinned tag points, then every driven point).
    pub fn skin_rows(&self) -> usize {
        self.skinned_tags.len() + self.driven.len()
    }

    /// Summary counts of active damage for time-rewind bullet-time detection:
    /// `(detached_wheels, detached_or_hinged_parts, smashed_glass, cracked_glass)`.
    pub fn damage_counts(&self) -> (u8, u8, u8, u8) {
        let detached_wheels = self.sim.wheels.iter().filter(|w| w.detached || w.twisted).count().min(255) as u8;
        let detached_parts = self
            .sim
            .runtime
            .iter()
            .filter(|p| p.state != crate::parts::PartState::Attached)
            .count()
            .min(255) as u8;
        let smashed_glass = self
            .sim
            .glass
            .iter()
            .filter(|&&g| g == crate::parts::GlassState::Smashed)
            .count()
            .min(255) as u8;
        let cracked_glass = self
            .sim
            .glass
            .iter()
            .filter(|&&g| g == crate::parts::GlassState::Cracked)
            .count()
            .min(255) as u8;
        (detached_wheels, detached_parts, smashed_glass, cracked_glass)
    }

    /// Produce a smoothly interpolated `DeformState` and per-pane glass fracture strengths
    /// between snapshot `a` (earlier/less damaged) and `b` (later/more damaged) at `alpha` in 0..1.
    ///
    /// - Metal sensors, tag points, driven points, and paint scratches un-crumple smoothly.
    /// - Twisted wheels straighten out and detached wheels fly straight back onto their hubs (`pos0`/`rot0`).
    /// - Hinged panels swing shut and detached panels fly straight back onto their body mounts.
    /// - Smashed windows reform cleanly in stages: Smashed (shards converging) -> Cracked (spiderweb
    ///   fracture fading from 1.0 -> 0.0) -> Intact crystal-clear glass.
    pub fn blend_for_rewind(
        a: &DeformState,
        b: &DeformState,
        alpha: f32,
        glass_a: [f32; 8],
        glass_b: [f32; 8],
    ) -> (DeformState, [f32; 8]) {
        use crate::parts::{FreeBody, GlassState, PartState};
        let t = alpha.clamp(0.0, 1.0);
        let lerp_v3 = |u: V3, v: V3, k: f32| [u[0] + (v[0] - u[0]) * k, u[1] + (v[1] - u[1]) * k, u[2] + (v[2] - u[2]) * k];
        let blend_free = |pos_a: glam::Vec3, rot_a: glam::Mat3, fb: &FreeBody, k: f32| {
            let mut out = fb.clone();
            let pos = pos_a.lerp(fb.pos, k);
            let qa = glam::Quat::from_mat3(&rot_a).normalize();
            let qb = glam::Quat::from_mat3(&fb.rot).normalize();
            let rot = glam::Mat3::from_quat(qa.slerp(qb, k));
            out.pos = pos;
            out.prev_pos = pos;
            out.rot = rot;
            out.prev_rot = rot;
            out
        };

        let mut out = if t < 0.5 { a.clone() } else { b.clone() };

        // 1. Smoothly un-crumple metal sensors, tags, driven skin points, and paint scratches.
        if a.centres.len() == b.centres.len() {
            for ((dst, &ca), &cb) in out.centres.iter_mut().zip(&a.centres).zip(&b.centres) {
                *dst = lerp_v3(ca, cb, t);
            }
        }
        if a.tag_pos.len() == b.tag_pos.len() {
            for ((dst, &ta), &tb) in out.tag_pos.iter_mut().zip(&a.tag_pos).zip(&b.tag_pos) {
                *dst = lerp_v3(ta, tb, t);
            }
        }
        if a.driven.len() == b.driven.len() {
            for ((dst, da), db) in out.driven.iter_mut().zip(&a.driven).zip(&b.driven) {
                dst.pos = lerp_v3(da.pos, db.pos, t);
            }
        }
        if a.scratch.len() == b.scratch.len() {
            for ((dst, &sa), &sb) in out.scratch.iter_mut().zip(&a.scratch).zip(&b.scratch) {
                *dst = sa + (sb - sa) * t;
            }
        }

        // 2. Smoothly fly detached wheels back onto their axle hubs and straighten twisted wheels.
        for i in 0..4 {
            let wa = &a.sim.wheels[i];
            let wb = &b.sim.wheels[i];
            let dst = &mut out.sim.wheels[i];
            dst.twist = wa.twist + (wb.twist - wa.twist) * t;
            dst.twisted = (wa.twisted || wb.twisted) && (dst.twist.abs() > 1e-3 || t > 0.05);
            match (&wa.free, &wb.free) {
                (Some(fa), Some(fb)) => {
                    dst.detached = true;
                    dst.free = Some(blend_free(fa.pos, fa.rot, fb, t));
                }
                (None, Some(fb)) => {
                    // Torn off between `a` and `b`: smoothly fly back to exact hub pose `pos0`/`rot0`!
                    if t > 0.03 {
                        let k = ((t - 0.03) / 0.97).clamp(0.0, 1.0);
                        dst.detached = true;
                        dst.free = Some(blend_free(fb.pos0, fb.rot0, fb, k));
                    } else {
                        dst.detached = false;
                        dst.free = None;
                    }
                }
                (Some(fa), None) => {
                    if t < 0.97 {
                        let k = (t / 0.97).clamp(0.0, 1.0);
                        dst.detached = true;
                        dst.free = Some(blend_free(fa.pos, fa.rot, fa, 1.0 - k));
                    } else {
                        dst.detached = false;
                        dst.free = None;
                    }
                }
                (None, None) => {
                    dst.detached = false;
                    dst.free = None;
                }
            }
        }

        // 3. Smoothly fly detached hoods/doors/bumpers back onto the body and close hinged panels.
        if a.sim.runtime.len() == b.sim.runtime.len() {
            for (dst, (pa, pb)) in out
                .sim
                .runtime
                .iter_mut()
                .zip(a.sim.runtime.iter().zip(&b.sim.runtime))
            {
                match (&pa.free, &pb.free) {
                    (Some(fa), Some(fb)) => {
                        dst.state = PartState::Detached;
                        dst.free = Some(blend_free(fa.pos, fa.rot, fb, t));
                    }
                    (None, Some(fb)) => {
                        // Panel detached between `a` and `b`: smoothly fly it straight back to `pos0`/`rot0`!
                        if t > 0.03 {
                            let k = ((t - 0.03) / 0.97).clamp(0.0, 1.0);
                            dst.state = PartState::Detached;
                            dst.free = Some(blend_free(fb.pos0, fb.rot0, fb, k));
                        } else {
                            dst.state = pa.state;
                            dst.free = None;
                            dst.angle = pa.angle;
                            dst.prev_angle = pa.angle;
                        }
                    }
                    (Some(fa), None) => {
                        if t < 0.97 {
                            dst.state = PartState::Detached;
                            dst.free = Some(blend_free(fa.pos0, fa.rot0, fa, 1.0 - t));
                        } else {
                            dst.state = pb.state;
                            dst.free = None;
                        }
                    }
                    (None, None) => {
                        let ang_a = if pa.state == PartState::Hinged { pa.angle } else { 0.0 };
                        let ang_b = if pb.state == PartState::Hinged { pb.angle } else { 0.0 };
                        let ang = ang_a + (ang_b - ang_a) * t;
                        if (pa.state == PartState::Hinged || pb.state == PartState::Hinged)
                            && ang.abs() > 1e-3
                        {
                            dst.state = PartState::Hinged;
                            dst.angle = ang;
                            dst.prev_angle = ang;
                        } else {
                            dst.state = PartState::Attached;
                            dst.angle = 0.0;
                            dst.prev_angle = 0.0;
                        }
                        dst.free = None;
                    }
                }
            }
        }

        // 4. Staged glass healing: Smashed -> Cracked (spiderweb fading out) -> Intact!
        let mut glass_strength = [0.0f32; 8];
        let pane_count = out
            .spec
            .glass
            .len()
            .max(a.sim.glass.len())
            .max(b.sim.glass.len());
        if out.sim.glass.len() < pane_count {
            out.sim.glass.resize(pane_count, GlassState::Intact);
        }
        for pane in 0..pane_count {
            let ga = a.glass_state(pane);
            let gb = b.glass_state(pane);
            let sa = if pane < 8 { glass_a[pane] } else { 0.0 };
            let sb = if pane < 8 { glass_b[pane] } else { 0.0 };
            let (state, strength) = match (ga, gb) {
                (GlassState::Intact, GlassState::Smashed) => {
                    // As `t` rewinds 1.0 -> 0.0: shards fly back onto pane (1.0..0.58),
                    // then spiderweb cracks materialize and heal away (0.58..0.06), then Intact!
                    if t > 0.58 {
                        (GlassState::Smashed, 1.0)
                    } else if t > 0.06 {
                        let heal = ((t - 0.06) / 0.52).clamp(0.0, 1.0);
                        (GlassState::Cracked, heal)
                    } else {
                        (GlassState::Intact, 0.0)
                    }
                }
                (GlassState::Intact, GlassState::Cracked) => {
                    if t > 0.06 {
                        let heal = ((t - 0.06) / 0.94).clamp(0.0, 1.0);
                        (GlassState::Cracked, sb.max(0.45) * heal)
                    } else {
                        (GlassState::Intact, 0.0)
                    }
                }
                (GlassState::Cracked, GlassState::Smashed) => {
                    if t > 0.55 {
                        (GlassState::Smashed, 1.0)
                    } else {
                        let k = (t / 0.55).clamp(0.0, 1.0);
                        (GlassState::Cracked, sa + (1.0 - sa) * k)
                    }
                }
                (GlassState::Cracked, GlassState::Cracked) => {
                    (GlassState::Cracked, sa + (sb - sa) * t)
                }
                (GlassState::Intact, GlassState::Intact) => (GlassState::Intact, 0.0),
                (GlassState::Smashed, GlassState::Smashed) => (GlassState::Smashed, 1.0),
                _ => {
                    let s = if t < 0.5 { ga } else { gb };
                    let v = sa + (sb - sa) * t;
                    (s, v)
                }
            };
            out.sim.glass[pane] = state;
            if pane < 8 {
                glass_strength[pane] = strength.clamp(0.0, 1.0);
            }
        }

        (out, glass_strength)
    }

    /// The skin-offset array: per row the displacement of a skinned tag point or driven point
    /// from its rest position. At most 128 rows are meaningful.
    pub fn skin_offsets(&self) -> Vec<V3> {
        let mut out = Vec::with_capacity(self.skin_rows());
        for &t in &self.skinned_tags {
            out.push(sub(self.tag_pos[t], self.spec.tags[t].initial_position));
        }
        for (d, s) in self.driven.iter().zip(&self.spec.driven) {
            out.push(sub(d.pos, s.initial_position));
        }
        out
    }

    /// The scratch lane of the skin rows, parallel to [`skin_offsets`](Self::skin_offsets): a skinned tag point's
    /// scratch is its sensors' blend, a driven point's the blend of its two tag points by where it sits between them.
    pub fn skin_scratch(&self) -> Vec<f32> {
        let mut out = Vec::with_capacity(self.skin_rows());
        for &t in &self.skinned_tags {
            out.push(self.tag_scratch(t));
        }
        for d in &self.spec.driven {
            let total = d.distance_a + d.distance_b;
            let t = if total > 1e-9 { d.distance_a / total } else { 0.0 };
            out.push((1.0 - t) * self.tag_scratch(d.tag_a as usize) + self.tag_scratch(d.tag_b as usize) * t);
        }
        out
    }

    fn limit_to_box(&self, centre: V3, radius: f32, dir: usize) -> f32 {
        // travel left before the sphere would leave the hull box, along this direction
        let h = self.limit_half;
        let a = AXES[dir];
        let k = if a[0] != 0.0 {
            0
        } else if a[1] != 0.0 {
            1
        } else {
            2
        };
        if a[k] > 0.0 {
            h[k] - radius - centre[k]
        } else {
            centre[k] + h[k] - radius
        }
    }

    fn compression_limit(&self, sensor: usize, dir: usize, set: AbsorptionSet, allowed: f32) -> f32 {
        self.spec.sensors[sensor].limits[dir].max(MIN_LIMIT) * SET_LIMIT_SCALE[set as usize] * allowed
    }

    fn used(&self, sensor: usize, dir: usize) -> f32 {
        dot(AXES[dir], self.sensor_displacement(sensor)).max(0.0)
    }

    /// Apply a contact impulse at `sensor`: for each body direction the impulse pushes along,
    /// move the sensor, then hand half of what it absorbed to its neighbour in that direction.
    ///
    /// Returns, per direction, the part of the impulse the sensor did NOT absorb. In the original
    /// that remainder travels down the neighbour chain unchanged and is delivered to the vehicle
    /// body when the chain reaches slot 0, so it is the impulse the car body itself receives
    /// along `AXES[dir]` (0 for directions the impulse does not push along).
    pub fn apply_impulse(&mut self, sensor: usize, imp: &Impulse) -> [f32; NUM_DIRECTIONS] {
        let allowed = if imp.crashing { 1.0 } else { DRIVE_TIME_FACTOR };
        let mut to_body = [0.0; NUM_DIRECTIONS];
        for dir in 0..NUM_DIRECTIONS {
            let proj = dot(imp.local, AXES[dir]);
            if proj <= 0.0 {
                continue;
            }
            self.peak_impulse[sensor] = self.peak_impulse[sensor].max(proj);
            let s = &self.spec.sensors[sensor];
            let level = (s.absorption_level as usize).min(9);
            let [absorption, speed_max, proportion] = CURVE[imp.set as usize][level];
            let room_limit = self.compression_limit(sensor, dir, imp.set, allowed) - self.used(sensor, dir);
            let room = room_limit.min(self.limit_to_box(self.centres[sensor], s.radius, dir)).max(0.0);
            let ratio = (imp.speed / (speed_max * SPEED_SCALE[dir])).min(1.0);
            let fraction = absorption * (1.0 - proportion) + absorption * proportion * ratio;
            let base = allowed.min(fraction);
            let factor = base.powf(60.0 * imp.dt);
            let absorbed = proj * factor;
            let mv = (absorbed * imp.inv_inertia * imp.dt).min(room);
            self.centres[sensor] = add(self.centres[sensor], scale(AXES[dir], mv));
            let next = s.next[dir];
            self.pass_on(next, dir, absorbed * 0.5, imp, allowed, 0);
            to_body[dir] = proj - absorbed;
        }
        to_body
    }

    fn pass_on(&mut self, slot: u8, dir: usize, magnitude: f32, imp: &Impulse, allowed: f32, depth: usize) {
        // slot 0 is the vehicle body itself, which ends the chain
        if slot == 0 {
            return;
        }
        if depth >= MAX_CHAIN {
            self.chain_overruns += 1;
            return;
        }
        let Some(Some(sensor)) = self.slot_to_sensor.get(slot as usize).copied() else { return };
        let level = (self.spec.sensors[sensor].absorption_level as usize).min(9);
        let room_limit = self.compression_limit(sensor, dir, imp.set, allowed);
        let consumed = self.used(sensor, dir);
        let absorb = CURVE[imp.set as usize][level][0].min(allowed);
        let amount = (magnitude * absorb * imp.inv_inertia * imp.dt).min(room_limit - consumed);
        self.centres[sensor] = add(self.centres[sensor], scale(AXES[dir], amount));
        let next = self.spec.sensors[sensor].next[dir];
        self.pass_on(next, dir, magnitude, imp, allowed, depth + 1);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{DeformationSpec, Sensor, TagPoint};

    fn spec_with_two_sensors() -> DeformationSpec {
        let sensor = |z: f32, next: [u8; 6], scene: u8| Sensor {
            offset: [0.0, 0.3, z],
            limits: [0.3, 0.3, 0.2, 0.2, 0.3, 0.9],
            radius: 0.4,
            next,
            scene_index: scene,
            absorption_level: 3,
            next_boundary: [0, 0],
        };
        let tag = |a: i16, b: i16| TagPoint {
            offset_a: [0.0, 0.0, 0.0],
            weight_a_lane: 0.5,
            offset_b: [0.0, 0.0, 0.0],
            weight_b_lane: 0.5,
            initial_position: [0.0, 0.3, 0.0],
            detach_threshold_lane: 0.0,
            weight_a: 0.5,
            weight_b: 0.5,
            detach_threshold_sq: 0.0,
            sensor_a: a,
            sensor_b: b,
            joint_index: -1,
            skinned: true,
        };
        let mut s = DeformationSpec::empty_for_tests();
        // the front sensor passes -z impulses to slot 2 (the rear sensor), which ends at the body
        s.sensors = vec![sensor(1.0, [0, 0, 0, 0, 0, 2], 1), sensor(-1.0, [0; 6], 2)];
        s.tags = vec![tag(0, 1)];
        s.handling_body_dimensions = [0.9, 0.6, 2.3];
        s
    }

    fn head_on(speed: f32) -> Impulse {
        // 1360 kg car hitting a wall at `speed`: impulse along the car's -z
        Impulse { local: [0.0, 0.0, -1360.0 * speed * 0.6], inv_inertia: 1.5 / 1360.0, speed, dt: 1.0 / 60.0, set: AbsorptionSet::Normal, crashing: true }
    }

    #[test]
    fn rest_pose_has_zero_offsets() {
        let st = DeformState::new(Arc::new(spec_with_two_sensors()));
        assert!(st.skin_offsets().iter().all(|o| o.iter().all(|x| x.abs() < 1e-6)));
        assert_eq!(st.max_displacement(), 0.0);
    }

    #[test]
    fn head_on_hit_pushes_the_front_sensor_back_within_its_limit() {
        let mut st = DeformState::new(Arc::new(spec_with_two_sensors()));
        for _ in 0..30 {
            st.apply_impulse(0, &head_on(25.0));
        }
        let d = st.sensor_displacement(0);
        assert!(d[2] < -0.05, "front sensor moves rearwards: {d:?}");
        assert!(d[2] >= -0.9 - 1e-4, "within the 0.9 m limit: {d:?}");
        assert!(d[0].abs() < 1e-6 && d[1].abs() < 1e-6);
        assert_eq!(st.chain_overruns, 0);
        // early in the hit the neighbour has moved less than the struck sensor
        let mut st = DeformState::new(Arc::new(spec_with_two_sensors()));
        st.apply_impulse(0, &head_on(8.0));
        let (d, n) = (st.sensor_displacement(0), st.sensor_displacement(1));
        assert!(n[2] < 0.0 && n[2] > d[2], "neighbour dents less: {n:?} vs {d:?}");
    }

    #[test]
    fn harder_hits_dent_more_and_normal_driving_dents_less_than_crashing() {
        let dent = |speed: f32, crashing: bool| {
            let mut st = DeformState::new(Arc::new(spec_with_two_sensors()));
            let mut imp = head_on(speed);
            imp.crashing = crashing;
            for _ in 0..10 {
                st.apply_impulse(0, &imp);
            }
            -st.sensor_displacement(0)[2]
        };
        assert!(dent(30.0, true) > dent(10.0, true));
        assert!(dent(30.0, true) > dent(30.0, false) * 2.0);
    }

    #[test]
    fn the_tag_between_the_sensors_follows_their_blend() {
        let mut st = DeformState::new(Arc::new(spec_with_two_sensors()));
        for _ in 0..20 {
            st.apply_impulse(0, &head_on(25.0));
        }
        st.update();
        let d0 = st.sensor_displacement(0)[2];
        let d1 = st.sensor_displacement(1)[2];
        let off = st.skin_offsets()[0];
        assert!((off[2] - 0.5 * (d0 + d1)).abs() < 1e-5, "{off:?} vs {d0} {d1}");
    }

    #[test]
    fn the_body_receives_what_the_sensor_did_not_absorb() {
        let mut st = DeformState::new(Arc::new(spec_with_two_sensors()));
        let imp = head_on(20.0);
        let share = st.apply_impulse(0, &imp);
        let proj = -imp.local[2];
        // only the -z direction carries the hit
        for (d, s) in share.iter().enumerate() {
            if d != 5 {
                assert_eq!(*s, 0.0);
            }
        }
        assert!(share[5] > 0.0 && share[5] < proj, "{share:?} vs {proj}");
        // driving (not crashing) absorbs at most 20 %, so at least 80 % reaches the body
        let mut st = DeformState::new(Arc::new(spec_with_two_sensors()));
        let mut imp = head_on(20.0);
        imp.crashing = false;
        let share = st.apply_impulse(0, &imp);
        assert!(share[5] >= proj * 0.8 - 1e-3, "{share:?}");
    }

    #[test]
    fn sliding_contacts_wear_a_sensor_up_to_the_cap() {
        let mut st = DeformState::new(Arc::new(spec_with_two_sensors()));
        assert_eq!(st.max_scratch(), 0.0);
        // 10 m/s along a wall, a hard hit's impulse (capped at 1000): 10 * (1/60) * 1.5e-4 * 1000 per step
        st.add_scratch(0, 10.0, 5000.0, 1.0 / 60.0, false);
        assert!((st.scratch[0] - 0.025).abs() < 1e-6, "{}", st.scratch[0]);
        assert_eq!(st.scratch[1], 0.0);
        // crashing wears five times as fast
        st.add_scratch(1, 10.0, 5000.0, 1.0 / 60.0, true);
        assert!((st.scratch[1] - 0.125).abs() < 1e-6, "{}", st.scratch[1]);
        for _ in 0..600 {
            st.add_scratch(0, 10.0, 5000.0, 1.0 / 60.0, true);
        }
        assert_eq!(st.scratch[0], 0.75);
        st.reset();
        assert_eq!(st.max_scratch(), 0.0);
    }

    #[test]
    fn the_scratch_lane_follows_the_tag_blend() {
        let mut st = DeformState::new(Arc::new(spec_with_two_sensors()));
        st.scratch = vec![0.6, 0.2];
        let t = &st.spec.tags[0];
        let want = 0.6 * t.weight_a + 0.2 * t.weight_b;
        assert!((st.tag_scratch(0) - want).abs() < 1e-6);
        let rows = st.skin_scratch();
        assert_eq!(rows.len(), st.skin_rows());
        assert!(rows.iter().all(|&r| (0.0..=0.6 + 1e-6).contains(&r)), "{rows:?}");
    }

    #[test]
    fn blend_for_rewind_smoothly_uncrumples_metal_and_heals_glass_through_cracked_stage() {
        let mut spec = spec_with_two_sensors();
        spec.glass.push(crate::GlassPane {
            normal: [0.0, 1.0, 0.0],
            corner_offsets: [[0.0; 3]; 4],
            point_index: [0, 0, 0, 0],
            skin_to_control_point: [true; 4],
            parent_part: 0,
            crack_sensor: 0,
            smash_sensor: 0,
            part_type: 16,
        });
        let spec = Arc::new(spec);
        let intact = DeformState::new(spec.clone());
        let mut wrecked = DeformState::new(spec);
        for _ in 0..20 {
            wrecked.apply_impulse(0, &head_on(25.0));
        }
        wrecked.update();
        wrecked.sim.glass = vec![crate::parts::GlassState::Smashed];
        wrecked.sim.wheels[0].twisted = true;
        wrecked.sim.wheels[0].twist = 0.8;

        let full = wrecked.max_displacement();
        assert!(full > 0.1);

        // At t = 0.8 (shards converging): glass still smashed, metal ~80% dented, wheel ~80% twisted
        let (mid_hi, _) = DeformState::blend_for_rewind(&intact, &wrecked, 0.8, [0.0; 8], [1.0; 8]);
        assert_eq!(mid_hi.glass_state(0), crate::parts::GlassState::Smashed);
        assert!((mid_hi.max_displacement() - full * 0.8).abs() < 1e-3);
        assert!((mid_hi.sim.wheels[0].twist - 0.64).abs() < 1e-3);

        // At t = 0.32 (glass healing): glass is Cracked with partial strength (~0.5), metal ~32% dented
        let (mid_lo, gs) = DeformState::blend_for_rewind(&intact, &wrecked, 0.32, [0.0; 8], [1.0; 8]);
        assert_eq!(mid_lo.glass_state(0), crate::parts::GlassState::Cracked);
        assert!(gs[0] > 0.35 && gs[0] < 0.65, "expected mid healing crack strength, got {}", gs[0]);
        assert!((mid_lo.max_displacement() - full * 0.32).abs() < 1e-3);

        // At t = 0.02 (fully restored): glass Intact, strength 0, metal almost spotless
        let (done, gs_done) = DeformState::blend_for_rewind(&intact, &wrecked, 0.02, [0.0; 8], [1.0; 8]);
        assert_eq!(done.glass_state(0), crate::parts::GlassState::Intact);
        assert_eq!(gs_done[0], 0.0);
        assert!(done.max_displacement() < full * 0.05);
    }

    #[test]
    fn impulse_away_from_the_car_does_nothing() {
        let mut st = DeformState::new(Arc::new(spec_with_two_sensors()));
        let mut imp = head_on(20.0);
        imp.local = [0.0, 0.0, 0.0];
        st.apply_impulse(0, &imp);
        assert_eq!(st.max_displacement(), 0.0);
    }
}
