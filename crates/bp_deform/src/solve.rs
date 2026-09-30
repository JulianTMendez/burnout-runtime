//! Runtime deformation of a car: sensors that dent under impulses, tag points that follow them,
//! driven points solved from pairs of tag points, and the skin-offset array the renderer uses.
//!
//! Re-implemented from the documented behaviour of the original (sensor impulse absorption,
//! neighbour pass-on, tag blend, two-pass distance constraint). Everything here is in the
//! handling-body frame (x left, y up, z forward, origin at the centre of mass). Confidence: STRONG
//! for the order of operations and the tabulated constants; LIKELY for the hull limit box (the
//! original's drive-time limit attribute is not decoded here) and UNKNOWN for scratch marks.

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

    /// Largest displacement magnitude over all sensors.
    pub fn max_displacement(&self) -> f32 {
        (0..self.centres.len()).map(|i| dot(self.sensor_displacement(i), self.sensor_displacement(i)).sqrt()).fold(0.0, f32::max)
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
    pub fn apply_impulse(&mut self, sensor: usize, imp: &Impulse) {
        let allowed = if imp.crashing { 1.0 } else { DRIVE_TIME_FACTOR };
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
        }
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
    fn impulse_away_from_the_car_does_nothing() {
        let mut st = DeformState::new(Arc::new(spec_with_two_sensors()));
        let mut imp = head_on(20.0);
        imp.local = [0.0, 0.0, 0.0];
        st.apply_impulse(0, &imp);
        assert_eq!(st.max_displacement(), 0.0);
    }
}
