//! Body parts: panels that stay attached, swing on a hinge, or come off and tumble.
//!
//! Re-implemented from the documented behaviour of the original: the detachment test over a part's
//! tag points, the one-degree-of-freedom hinge (angle limited to `[-max, 0]`, gravity closing it,
//! the anchor's acceleration opening it), the joint-break test and the free rigid body a detached
//! part becomes (100 kg, small drag, speed caps). Coordinates: "model" space is the car model's
//! frame; the car moves by `world = pos + rot * (model - render_origin)`.

use crate::solve::DeformState;
use glam::{Mat3, Mat4, Vec3};

pub const PART_MASS: f32 = 100.0;
const PART_DRAG: f32 = 0.005;
const PART_MAX_SPEED: f32 = 30.0;
const PART_INERTIA_SCALE: f32 = 1.2;
const PART_INERTIA_FLOOR: f32 = 0.2;
const GRAVITY: f32 = 9.81;
const MIN_IMPULSE_FOR_DETACH: f32 = 500.0;
const MAX_IMPULSE_FOR_DETACH: f32 = 5000.0;
const MAX_IMPULSE_FOR_DETACH_TOUGH: f32 = 1200.0;
const ANCHOR_SPEED_CLAMP: f32 = 0.5;
const JOINT_RESTITUTION: f32 = 0.1;
const JOINT_RELAX: f32 = 0.975;
const JOINT_NEVER_BREAKS_BELOW: f32 = -0.9;
const ROTATION_PROPORTION_GATE: f32 = 0.3;
const JOINT_FORCE_MULTIPLIER: f32 = 0.4;
const JOINT_PENETRATION_MULTIPLIER: f32 = 1.5;
const RESOLVE_FALLOFF_RADIUS: f32 = 1.0;
const RESOLVE_FALLOFF_SCALE: f32 = 3.0;
const ANGULAR_DECAY: f32 = 0.99;
const ANGULAR_VELOCITY_FOR_DETACH: f32 = 8.0;
const MAX_PHYSICAL_PARTS: usize = 20;
/// Part types whose detachment is held to the tougher impulse band.
fn toughened(part_type: i32) -> bool {
    matches!(part_type, 1 | 2 | 26..=29 | 108..=115)
}

/// The car's state the part model needs each step.
#[derive(Debug, Clone, Copy)]
pub struct CarFrame {
    pub rot: Mat3,
    pub pos: Vec3,
    pub lin: Vec3,
    pub ang: Vec3,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PartState {
    Attached,
    Hinged,
    Detached,
}

/// What happened to a part this step (for sound, sparks, scoring).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PartEvent {
    pub part: usize,
    pub part_type: i32,
    pub hinged: bool,
    pub position: Vec3,
}

#[derive(Debug, Clone)]
pub struct FreeBody {
    pub pos0: Vec3,
    pub rot0: Mat3,
    /// Part-local to world at the moment the part came off.
    pub base: Mat4,
    pub pos: Vec3,
    pub rot: Mat3,
    pub lin: Vec3,
    pub ang: Vec3,
    /// Box corners relative to the part origin in the body axes at detach time.
    pub corners: [Vec3; 8],
    pub inv_inertia: Vec3,
    pub resting: f32,
}

#[derive(Debug, Clone)]
pub struct PartRuntime {
    pub state: PartState,
    /// Hinge angle (<= 0 opens the panel), rad.
    pub angle: f32,
    pub velocity: f32,
    pub joint: usize,
    pub tag: usize,
    pub anchor_velocity: Vec3,
    pub pen_stress: f32,
    pub pen_vec: Vec3,
    pub pen_point: Vec3,
    pub free: Option<FreeBody>,
    pub active: bool,
}

/// Placement data the viewer supplies once the meshes are known.
#[derive(Debug, Clone)]
pub struct PartGeometry {
    /// Part-local to model space.
    pub placement: Mat4,
    /// Box of the part's mesh in part-local space (min, max); None if it has no mesh.
    pub bounds: Option<(Vec3, Vec3)>,
}

pub struct PartSim {
    pub runtime: Vec<PartRuntime>,
    pub geometry: Vec<Option<PartGeometry>>,
    /// Model-space point that sits at the car's centre of mass in the world.
    pub render_origin: Vec3,
    pub ang_sum: f32,
    pub physical: usize,
    rng: u64,
}

impl std::fmt::Debug for PartSim {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "PartSim({} parts)", self.runtime.len())
    }
}

impl Clone for PartSim {
    fn clone(&self) -> Self {
        PartSim { runtime: self.runtime.clone(), geometry: self.geometry.clone(), render_origin: self.render_origin, ang_sum: self.ang_sum, physical: self.physical, rng: self.rng }
    }
}

impl PartSim {
    pub fn new(parts: usize) -> Self {
        PartSim {
            runtime: (0..parts)
                .map(|_| PartRuntime {
                    state: PartState::Attached,
                    angle: 0.0,
                    velocity: 0.0,
                    joint: 0,
                    tag: 0,
                    anchor_velocity: Vec3::ZERO,
                    pen_stress: 0.0,
                    pen_vec: Vec3::ZERO,
                    pen_point: Vec3::ZERO,
                    free: None,
                    active: false,
                })
                .collect(),
            geometry: vec![None; parts],
            render_origin: Vec3::ZERO,
            ang_sum: 0.0,
            physical: 0,
            rng: 0x9E37_79B9_7F4A_7C15,
        }
    }

    fn rand(&mut self) -> u32 {
        let mut x = self.rng;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.rng = x;
        (x >> 32) as u32
    }

    pub fn reset(&mut self) {
        let n = self.runtime.len();
        let (geometry, origin) = (std::mem::take(&mut self.geometry), self.render_origin);
        *self = PartSim::new(n);
        self.geometry = geometry;
        self.render_origin = origin;
    }
}

fn v(a: [f32; 3]) -> Vec3 {
    Vec3::from(a)
}

fn car_to_world(car: &CarFrame, origin: Vec3) -> Mat4 {
    Mat4::from_translation(car.pos) * Mat4::from_mat3(car.rot) * Mat4::from_translation(-origin)
}

impl DeformState {
    /// Give the part model the viewer's placement of every IK part's mesh.
    pub fn configure_parts(&mut self, geometry: Vec<Option<PartGeometry>>, render_origin: Vec3) {
        self.sim.geometry = geometry;
        self.sim.geometry.resize(self.spec.parts.len(), None);
        self.sim.render_origin = render_origin;
    }

    pub fn part_state(&self, part: usize) -> PartState {
        self.sim.runtime[part].state
    }

    /// Model-space position of a hinge pivot now.
    fn pivot_model(&self, part: usize) -> Vec3 {
        let rt = &self.sim.runtime[part];
        let j = &self.spec.parts[part].joints[rt.joint];
        let tag_off = v(self.tag_position(self.spec.parts[part].first_tag as usize + rt.tag)) - v(self.spec.tags[self.spec.parts[part].first_tag as usize + rt.tag].initial_position);
        v(j.position) + tag_off + v(self.spec.mesh_offset)
    }

    fn hinge_matrix(&self, part: usize) -> Mat4 {
        let rt = &self.sim.runtime[part];
        let j = &self.spec.parts[part].joints[rt.joint];
        let pivot = self.pivot_model(part);
        let r = Mat3::from_axis_angle(v(j.axis).normalize_or_zero(), rt.angle);
        Mat4::from_translation(pivot) * Mat4::from_mat3(r) * Mat4::from_translation(-pivot)
    }

    /// World matrix (part-local to world) for a part that is hinged or detached; None while attached.
    pub fn part_world_matrix(&self, part: usize, car: &CarFrame) -> Option<Mat4> {
        let rt = &self.sim.runtime[part];
        let geo = self.sim.geometry[part].as_ref()?;
        match rt.state {
            PartState::Attached => None,
            PartState::Hinged => Some(car_to_world(car, self.sim.render_origin) * self.hinge_matrix(part) * geo.placement),
            PartState::Detached => {
                let f = rt.free.as_ref()?;
                let rel = f.rot * f.rot0.transpose();
                Some(Mat4::from_translation(f.pos) * Mat4::from_mat3(rel) * Mat4::from_translation(-f.pos0) * f.base)
            }
        }
    }

    fn max_tag_impulse(&self, part: usize) -> f32 {
        let p = &self.spec.parts[part];
        (p.first_tag..p.first_tag + p.num_tags)
            .map(|t| {
                let tag = &self.spec.tags[t as usize];
                self.peak_impulse[tag.sensor_a as usize].max(self.peak_impulse[tag.sensor_b as usize])
            })
            .fold(0.0, f32::max)
    }

    /// The original's attached-part test: is some tag point stretched past its threshold, and is the
    /// hit inside the impulse band. Returns the tag (relative to the part) to hang the hinge from.
    fn check_for_detachment(&self, part: usize) -> Option<Option<usize>> {
        let p = &self.spec.parts[part];
        if p.num_tags == 0 {
            return None;
        }
        let mut candidate: Option<usize> = None;
        let mut smallest = 100_000.0f32;
        let mut largest = -100_000.0f32;
        for k in 0..p.num_tags as usize {
            let ti = p.first_tag as usize + k;
            let tag = &self.spec.tags[ti];
            let d = v(self.tag_position(ti)) - v(tag.initial_position);
            let excess = d.length_squared() - tag.detach_threshold_sq;
            largest = largest.max(excess);
            if excess < smallest && tag.joint_index >= 0 {
                smallest = excess;
                candidate = Some(k);
            }
        }
        if largest <= 0.0 {
            return None;
        }
        let max_impulse = self.max_tag_impulse(part);
        let band_hi = if toughened(p.part_type) { MAX_IMPULSE_FOR_DETACH_TOUGH } else { MAX_IMPULSE_FOR_DETACH };
        if candidate.is_none() || matches!(p.part_type, 1..=3) {
            if max_impulse < MIN_IMPULSE_FOR_DETACH || max_impulse > band_hi {
                return None;
            }
        }
        Some(candidate)
    }

    fn detach_part(&mut self, part: usize, hang_tag: Option<usize>, car: &CarFrame, events: &mut Vec<PartEvent>) {
        if self.sim.physical >= MAX_PHYSICAL_PARTS || self.spec.parts[part].mesh_id < 0 {
            return;
        }
        let Some(geo) = self.sim.geometry[part].clone() else { return };
        let origin_model = geo.placement.w_axis.truncate();
        let local = origin_model - self.sim.render_origin;
        let world_pos = car.pos + car.rot * local;
        let vel = car.lin + car.ang.cross(car.rot * local);
        let part_type = self.spec.parts[part].part_type;
        self.sim.physical += 1;
        self.sim.ang_sum = 0.0;
        match hang_tag {
            Some(k) => {
                let ti = self.spec.parts[part].first_tag as usize + k;
                let joint = self.spec.tags[ti].joint_index.max(0) as usize;
                let rt = &mut self.sim.runtime[part];
                rt.state = PartState::Hinged;
                rt.joint = joint.min(self.spec.parts[part].joints.len().saturating_sub(1));
                rt.tag = k;
                rt.angle = 0.0;
                rt.velocity = 0.0;
                rt.anchor_velocity = vel;
            }
            None => {
                self.make_free(part, car, vel, car.ang, car_to_world(car, self.sim.render_origin) * geo.placement);
            }
        }
        events.push(PartEvent { part, part_type, hinged: hang_tag.is_some(), position: world_pos });
    }

    fn make_free(&mut self, part: usize, car: &CarFrame, lin: Vec3, ang: Vec3, base: Mat4) {
        let Some(geo) = self.sim.geometry[part].clone() else { return };
        let (lo, hi) = geo.bounds.unwrap_or((Vec3::splat(-0.3), Vec3::splat(0.3)));
        let lin_part = Mat3::from_mat4(geo.placement);
        let origin = Vec3::ZERO; // part-local origin
        let mut corners = [Vec3::ZERO; 8];
        for (i, c) in corners.iter_mut().enumerate() {
            let p = Vec3::new(if i & 1 == 0 { lo.x } else { hi.x }, if i & 2 == 0 { lo.y } else { hi.y }, if i & 4 == 0 { lo.z } else { hi.z });
            *c = lin_part * (p - origin);
        }
        let half = (hi - lo) * 0.5;
        let (hx, hy, hz) = (half.x.max(0.05), half.y.max(0.05), half.z.max(0.05));
        let m = PART_MASS;
        let inertia = Vec3::new(m / 3.0 * (hy * hy + hz * hz), m / 3.0 * (hx * hx + hz * hz), m / 3.0 * (hx * hx + hy * hy)) * PART_INERTIA_SCALE + Vec3::splat(PART_INERTIA_FLOOR);
        let pos = base.w_axis.truncate();
        let rt = &mut self.sim.runtime[part];
        rt.state = PartState::Detached;
        rt.free = Some(FreeBody { pos0: pos, rot0: car.rot, base, pos, rot: car.rot, lin, ang, corners, inv_inertia: Vec3::ONE / inertia, resting: 0.0 });
    }

    /// One step of the part model after this step's impulses were applied: detachment tests,
    /// hinge motion, hinge breaking. `world(centre, radius)` returns (point, normal, depth) contacts.
    pub fn step_parts(&mut self, car: &CarFrame, crashing: bool, dt: f32, world: &dyn Fn(Vec3, f32) -> Vec<(Vec3, Vec3, f32)>) -> Vec<PartEvent> {
        let mut events = Vec::new();
        let n = self.spec.parts.len();
        // 1. attached parts that were pulled too far come off or start to swing
        for part in 0..n {
            if self.sim.runtime[part].state == PartState::Attached && self.sim.geometry[part].is_some() {
                if let Some(hang) = self.check_for_detachment(part) {
                    self.detach_part(part, hang, car, &mut events);
                }
            }
        }
        // 2. violent spinning shakes random jointed panels loose
        self.spinning_detachment(car, crashing, dt, &mut events);
        // 3. hinges swing; 4. hinges may break away
        for part in 0..n {
            if self.sim.runtime[part].state == PartState::Hinged {
                self.update_hinge(part, car, dt, world);
                if self.test_joint_for_breaking(part, car) {
                    let base = self.part_world_matrix(part, car).unwrap_or(Mat4::IDENTITY);
                    let detach_vel = {
                        let pos = base.w_axis.truncate();
                        car.lin + car.ang.cross(pos - car.pos)
                    };
                    self.make_free(part, car, detach_vel, car.ang, base);
                    let pos = base.w_axis.truncate();
                    let part_type = self.spec.parts[part].part_type;
                    events.push(PartEvent { part, part_type, hinged: false, position: pos });
                }
            }
        }
        self.peak_impulse.iter_mut().for_each(|p| *p = 0.0);
        events
    }

    fn spinning_detachment(&mut self, car: &CarFrame, crashing: bool, dt: f32, events: &mut Vec<PartEvent>) {
        if !crashing {
            self.sim.ang_sum = 0.0;
            return;
        }
        let l1 = car.ang.abs().element_sum();
        let mut sum = self.sim.ang_sum + l1 * dt;
        sum *= (ANGULAR_DECAY.ln() * dt * 60.0).exp();
        self.sim.ang_sum = sum;
        if sum <= ANGULAR_VELOCITY_FOR_DETACH {
            return;
        }
        let draw = (self.sim.rand() % 20) as usize;
        let jointed: Vec<usize> = (0..self.spec.parts.len())
            .filter(|&p| self.sim.runtime[p].state == PartState::Attached && !self.spec.parts[p].joints.is_empty() && self.sim.geometry[p].is_some())
            .collect();
        let Some(&part) = jointed.get(draw) else { return };
        let joints = self.spec.parts[part].joints.len() as u32;
        let target = (self.sim.rand() % joints.max(1)) as i32;
        let p = &self.spec.parts[part];
        let tag = (0..p.num_tags as usize).find(|&k| self.spec.tags[p.first_tag as usize + k].joint_index as i32 == target).unwrap_or(0);
        self.detach_part(part, Some(tag), car, events);
        self.sim.ang_sum = 0.0;
    }

    fn update_hinge(&mut self, part: usize, car: &CarFrame, dt: f32, world: &dyn Fn(Vec3, f32) -> Vec<(Vec3, Vec3, f32)>) {
        let (joint_idx, tag_k) = (self.sim.runtime[part].joint, self.sim.runtime[part].tag);
        let j = self.spec.parts[part].joints[joint_idx].clone();
        let ti = self.spec.parts[part].first_tag as usize + tag_k;
        let tag_off = v(self.tag_position(ti)) - v(self.spec.tags[ti].initial_position);
        let joint_local = v(j.position) + tag_off; // handling frame
        let axis = v(j.axis).normalize_or_zero();
        let rt = self.sim.runtime[part].clone();
        let part_rot = car.rot * Mat3::from_axis_angle(axis, rt.angle);
        let panel_dir = part_rot * v(j.default_direction);
        let arm = car.rot * joint_local;
        let anchor_vel = car.lin + car.ang.cross(arm);
        let anchor_speed = anchor_vel.dot(panel_dir);
        let prev_speed = rt.anchor_velocity.dot(panel_dir);
        let clamped = anchor_speed.clamp(-ANCHOR_SPEED_CLAMP, ANCHOR_SPEED_CLAMP);
        let pivot_accel = (anchor_speed - prev_speed) / dt;
        let ang_accel = clamped * clamped + (GRAVITY * panel_dir.y + pivot_accel);
        let neg_max = -j.max_angle;
        let mut vel = rt.velocity + ang_accel * dt;
        if rt.angle > 0.0 || neg_max > rt.angle {
            vel = -vel * JOINT_RESTITUTION;
        }
        let mut new_angle = rt.angle + vel * dt;
        vel *= JOINT_RELAX;

        // penetration of the swung panel with the world pushes it back along the panel direction
        let (pen_vec, pen_point, count) = self.panel_penetration(part, car, world);
        let pen_avg = if count > 0 { pen_vec / count as f32 } else { Vec3::ZERO };
        let contact_dist = if count > 0 { (car.rot.transpose() * (pen_point / count as f32 - car.pos) - joint_local).length() } else { 0.0 };
        let falloff = (contact_dist - RESOLVE_FALLOFF_RADIUS).max(0.0);
        let resolve = (pen_avg.dot(panel_dir) / (RESOLVE_FALLOFF_SCALE * falloff + 1.0)) * 1.0;
        new_angle += resolve;
        let below = (new_angle - neg_max).min(0.0);
        let above = new_angle.max(0.0);
        new_angle -= below + above;
        let stress = pen_avg.length() * 2.0;
        if resolve * vel < 0.0 {
            vel -= vel * (1.0 + JOINT_RESTITUTION);
        }
        let r = &mut self.sim.runtime[part];
        r.angle = new_angle;
        r.velocity = vel;
        r.anchor_velocity = anchor_vel;
        r.pen_stress = stress;
        r.pen_vec = pen_avg;
    }

    fn panel_penetration(&self, part: usize, car: &CarFrame, world: &dyn Fn(Vec3, f32) -> Vec<(Vec3, Vec3, f32)>) -> (Vec3, Vec3, usize) {
        let Some(geo) = self.sim.geometry[part].as_ref() else { return (Vec3::ZERO, Vec3::ZERO, 0) };
        let Some((lo, hi)) = geo.bounds else { return (Vec3::ZERO, Vec3::ZERO, 0) };
        let m = car_to_world(car, self.sim.render_origin) * self.hinge_matrix(part) * geo.placement;
        let mut sum = Vec3::ZERO;
        let mut point = Vec3::ZERO;
        let mut count = 0;
        for i in 0..8 {
            let p = Vec3::new(if i & 1 == 0 { lo.x } else { hi.x }, if i & 2 == 0 { lo.y } else { hi.y }, if i & 4 == 0 { lo.z } else { hi.z });
            let wp = m.transform_point3(p);
            for (_, n, depth) in world(wp, 0.05) {
                // the road under the car is the suspension's business
                if n.y > 0.7 {
                    continue;
                }
                sum += n * depth;
                point += wp;
                count += 1;
            }
        }
        (sum, point, count)
    }

    fn test_joint_for_breaking(&mut self, part: usize, car: &CarFrame) -> bool {
        let rt = self.sim.runtime[part].clone();
        let p = &self.spec.parts[part];
        let j = &p.joints[rt.joint];
        let max_stress = j.detach_threshold;
        if max_stress <= JOINT_NEVER_BREAKS_BELOW {
            return false;
        }
        let proportion = if j.max_angle > 0.0 { rt.angle / -j.max_angle } else { 0.0 };
        if proportion < ROTATION_PROPORTION_GATE || p.part_type == 3 {
            return false;
        }
        // sensor forces must sit inside the joint band
        let peak = self.max_tag_impulse(part);
        let (lo, hi) = if toughened(p.part_type) { (MIN_IMPULSE_FOR_DETACH, MAX_IMPULSE_FOR_DETACH_TOUGH) } else { (0.0, MAX_IMPULSE_FOR_DETACH) };
        if peak > hi || peak < lo {
            return false;
        }
        let mut brk = false;
        let world_axis = car.rot * Mat3::from_axis_angle(v(j.axis).normalize_or_zero(), rt.angle) * v(j.axis).normalize_or_zero();
        let along = world_axis.dot(rt.pen_vec);
        if (world_axis * along).abs().max_element() > 1.2e-7 {
            let force = rt.anchor_velocity.dot(world_axis).abs() * JOINT_FORCE_MULTIPLIER;
            if force > max_stress {
                brk = true;
            }
        }
        if rt.pen_stress * JOINT_PENETRATION_MULTIPLIER > max_stress {
            brk = true;
        }
        brk
    }

    /// Advance the free (detached) parts: gravity, drag and bouncing on the world.
    pub fn step_free_parts(&mut self, dt: f32, world: &dyn Fn(Vec3, f32) -> Vec<(Vec3, Vec3, f32)>) {
        for rt in &mut self.sim.runtime {
            let Some(f) = rt.free.as_mut() else { continue };
            f.lin.y -= GRAVITY * dt;
            f.lin *= 1.0 - PART_DRAG;
            f.ang *= 1.0 - PART_DRAG;
            if f.lin.length() > PART_MAX_SPEED {
                f.lin = f.lin.normalize() * PART_MAX_SPEED;
            }
            if f.ang.length() > PART_MAX_SPEED {
                f.ang = f.ang.normalize() * PART_MAX_SPEED;
            }
            for _ in 0..2 {
                let inv_world = |w: Vec3, rot: Mat3, inv: Vec3| rot * ((rot.transpose() * w) * inv);
                for c in f.corners {
                    let r = f.rot * f.rot0.transpose() * c;
                    let wp = f.pos + r;
                    for (_, n, depth) in world(wp, 0.05) {
                        let vel = f.lin + f.ang.cross(r);
                        let vn = vel.dot(n);
                        if vn < 0.0 {
                            let rot_term = n.dot(inv_world(r.cross(n), f.rot, f.inv_inertia).cross(r));
                            let denom = 1.0 / PART_MASS + rot_term;
                            let j = -(1.0 + 0.3) * vn / denom;
                            f.lin += n * (j / PART_MASS);
                            f.ang += inv_world(r.cross(n * j), f.rot, f.inv_inertia);
                            // Coulomb friction along the slip direction
                            let vel = f.lin + f.ang.cross(r);
                            let tangent = vel - n * vel.dot(n);
                            let tl = tangent.length();
                            if tl > 1e-4 {
                                let t = tangent / tl;
                                let jt = (tl / (1.0 / PART_MASS + t.dot(inv_world(r.cross(t), f.rot, f.inv_inertia).cross(r)))).min(0.4 * j);
                                f.lin -= t * (jt / PART_MASS);
                                f.ang -= inv_world(r.cross(t * jt), f.rot, f.inv_inertia);
                            }
                        }
                        f.pos += n * (depth * 0.5).min(0.05);
                    }
                }
            }
            f.pos += f.lin * dt;
            // rotate by the angular velocity (first order, then re-orthonormalise)
            let w = f.ang * dt;
            let angle = w.length();
            if angle > 1e-7 {
                f.rot = Mat3::from_axis_angle(w / angle, angle) * f.rot;
                let z = f.rot.z_axis.normalize();
                let y = (f.rot.y_axis - z * f.rot.y_axis.dot(z)).normalize();
                f.rot = Mat3::from_cols(y.cross(z), y, z);
            }
            f.resting = if f.lin.length() < 0.2 && f.ang.length() < 0.3 { f.resting + dt } else { 0.0 };
            if f.resting > 1.0 {
                f.lin = Vec3::ZERO;
                f.ang = Vec3::ZERO;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::solve::{AbsorptionSet, Impulse};
    use crate::{DeformationSpec, IkPart, Joint, JointType, Sensor, TagPoint};
    use std::sync::Arc;

    /// A one-panel spec: a hood hinged at the front of the car, hung from two front sensors.
    fn spec() -> DeformationSpec {
        let sensor = |x: f32| Sensor {
            offset: [x, 0.5, 1.5],
            limits: [0.3, 0.3, 0.2, 0.2, 0.3, 0.9],
            radius: 0.4,
            next: [0; 6],
            scene_index: if x < 0.0 { 1 } else { 2 },
            absorption_level: 3,
            next_boundary: [0, 0],
        };
        let tag = |x: f32, sensor: i16, thr: f32| TagPoint {
            offset_a: [0.0; 3],
            weight_a_lane: 1.0,
            offset_b: [0.0; 3],
            weight_b_lane: 0.0,
            initial_position: [x, 0.5, 1.5],
            detach_threshold_lane: 0.0,
            weight_a: 1.0,
            weight_b: 0.0,
            detach_threshold_sq: thr,
            sensor_a: sensor,
            sensor_b: sensor,
            joint_index: 0,
            skinned: true,
        };
        let mut s = DeformationSpec::empty_for_tests();
        s.sensors = vec![sensor(-0.5), sensor(0.5)];
        s.tags = vec![tag(-0.5, 0, 0.04), tag(0.5, 1, 0.04)];
        s.parts = vec![IkPart {
            graphics_transform: [[0.0; 4]; 4],
            bbox: crate::BBoxSpec { orientation: [[0.0; 4]; 4], points: vec![] },
            joints: vec![Joint { position: [0.0, 0.5, 1.0], axis: [1.0, 0.0, 0.0], default_direction: [0.0, 0.0, 1.0], max_angle: 1.0, detach_threshold: 0.65, kind: JointType::Hinge }],
            mesh_id: 0,
            first_driven: 0,
            num_driven: 0,
            first_tag: 0,
            num_tags: 2,
            part_type: 4,
        }];
        s.handling_body_dimensions = [0.9, 0.6, 2.3];
        s
    }

    fn car() -> CarFrame {
        CarFrame { rot: Mat3::IDENTITY, pos: Vec3::new(0.0, 0.7, 0.0), lin: Vec3::ZERO, ang: Vec3::ZERO }
    }

    fn state() -> DeformState {
        let mut st = DeformState::new(Arc::new(spec()));
        st.configure_parts(vec![Some(PartGeometry { placement: Mat4::from_translation(Vec3::new(0.0, 0.5, 1.5)), bounds: Some((Vec3::new(-0.6, -0.05, -0.5), Vec3::new(0.6, 0.05, 0.5))) })], Vec3::ZERO);
        st
    }

    fn hit(st: &mut DeformState, speed: f32, steps: usize) {
        for _ in 0..steps {
            for s in 0..2 {
                let imp = Impulse { local: [0.0, 0.0, -1360.0 * speed * 0.3], inv_inertia: 1.5 / 1360.0, speed, dt: 1.0 / 60.0, set: AbsorptionSet::Normal, crashing: true };
                st.apply_impulse(s, &imp);
            }
            st.update();
        }
    }

    fn no_world(_: Vec3, _: f32) -> Vec<(Vec3, Vec3, f32)> {
        vec![]
    }

    #[test]
    fn untouched_panel_stays_attached() {
        let mut st = state();
        for _ in 0..60 {
            st.step_parts(&car(), false, 1.0 / 60.0, &no_world);
        }
        assert_eq!(st.part_state(0), PartState::Attached);
    }

    #[test]
    fn a_pulled_tag_point_starts_a_hinged_swing_that_stays_inside_its_limits() {
        let mut st = state();
        hit(&mut st, 20.0, 8);
        let ev = st.step_parts(&car(), true, 1.0 / 60.0, &no_world);
        // the impulse band is only enforced for some part types; type 4 just needs a stretched tag
        assert_eq!(ev.len(), 1, "panel should come loose");
        assert!(ev[0].hinged);
        assert_eq!(st.part_state(0), PartState::Hinged);
        let mut car = car();
        // the car brakes hard: the panel's anchor decelerates and the panel flips open
        car.lin = Vec3::new(0.0, 0.0, 20.0);
        for i in 0..90 {
            if i == 10 {
                car.lin = Vec3::ZERO;
            }
            st.step_parts(&car, false, 1.0 / 60.0, &no_world);
            let a = st.sim.runtime[0].angle;
            assert!((-1.0 - 1e-4..=1e-4).contains(&a), "angle {a} outside [-max, 0]");
        }
    }

    #[test]
    fn a_detached_part_falls_and_lands_on_the_ground() {
        let mut st = state();
        st.make_free(0, &car(), Vec3::new(0.0, 2.0, 5.0), Vec3::new(1.0, 0.0, 0.0), Mat4::from_translation(Vec3::new(0.0, 1.2, 1.5)));
        st.sim.runtime[0].state = PartState::Detached;
        let ground = |p: Vec3, r: f32| -> Vec<(Vec3, Vec3, f32)> {
            if p.y < r { vec![(Vec3::new(p.x, 0.0, p.z), Vec3::Y, r - p.y)] } else { vec![] }
        };
        for _ in 0..300 {
            st.step_free_parts(1.0 / 60.0, &ground);
        }
        let f = st.sim.runtime[0].free.as_ref().unwrap();
        assert!(f.pos.y > -0.1 && f.pos.y < 0.8, "part should rest on the ground, y = {}", f.pos.y);
        assert!(f.pos.z > 2.0, "it keeps some forward travel: {}", f.pos.z);
        assert!(f.lin.length() < 1.0, "and slows down: {:?}", f.lin);
    }
}
