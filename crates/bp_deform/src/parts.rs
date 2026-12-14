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
const ANGULAR_DECAY: f32 = 0.99;
const ANGULAR_VELOCITY_FOR_DETACH: f32 = 8.0;
const MAX_PHYSICAL_PARTS: usize = 20;
/// The two exhaust parts: the car always keeps one.
fn is_structural(part_type: i32) -> bool {
    matches!(part_type, 84 | 85)
}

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
    /// `pos` / `rot` before the last step, to blend the drawn part between steps.
    pub prev_pos: Vec3,
    pub prev_rot: Mat3,
    pub lin: Vec3,
    pub ang: Vec3,
    /// Contact points relative to the body origin in the car axes at detach time.
    pub corners: Vec<Vec3>,
    pub inv_inertia: Vec3,
    pub resting: f32,
    pub mass: f32,
    pub drag: f32,
    pub max_lin: f32,
    pub max_ang: f32,
    pub restitution: f32,
    pub contact_radius: f32,
    /// Seconds since it came off (it ignores the car for a moment so it can clear it).
    pub age: f32,
}

impl FreeBody {
    /// Fixed-step debris simulation, independent of the car's repair/reset lifetime.
    pub fn matrix(&self, alpha: f32) -> Mat4 { free_matrix(self, alpha.clamp(0.0, 1.0)) }

    pub fn step(&mut self, dt: f32, world: &dyn Fn(Vec3, f32) -> Vec<(Vec3, Vec3, f32)>, car: Option<&CarObstacle>) {
        if !dt.is_finite() || dt <= 0.0 { return; }
        self.prev_pos = self.pos;
        self.prev_rot = self.rot;
        if self.resting > 1.0 {
            // Static road debris sleeps until the moving car reaches it.
            let reach = self.corners.iter().map(|p| p.length()).fold(0.0, f32::max);
            if car.is_none_or(|c| self.pos.distance(c.frame.pos) > c.half.length() + reach + self.contact_radius) {
                self.age += dt;
                return;
            }
            self.resting = 0.0;
        }
        // Limit contact-point travel so fast panels/tyres cannot cross a thin road in one tick.
        let reach = self.corners.iter().map(|p| p.length()).fold(0.0, f32::max);
        let travel = (self.lin.length() + self.ang.length() * reach + GRAVITY * dt) * dt;
        let steps = (travel / self.contact_radius.max(0.01)).ceil().clamp(1.0, 128.0) as usize;
        for _ in 0..steps { step_free_body(self, dt / steps as f32, world, car); }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DetachedSource { Panel(usize), Wheel(usize) }

/// The car as a box that loose parts bounce off.
#[derive(Debug, Clone, Copy)]
pub struct CarObstacle {
    pub frame: CarFrame,
    pub half: Vec3,
}

const CAR_CONTACT_GRACE: f32 = 0.4;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GlassState {
    Intact,
    Cracked,
    Smashed,
}

/// Sum of squared point displacements above which a pane cracks / smashes.
/// Deformation output consumed by glass rendering and the effects manager.
/// ARTIST SendGlassUpdateEvents @0x82608950; corners include the authored corner offsets.
#[derive(Debug, Clone, Copy)]
pub struct GlassEvent {
    pub pane: usize,
    pub part_type: i32,
    pub state: GlassState,
    pub crack_amount: f32,
    pub corners: [Vec3; 4],
    pub normal: Vec3,
    pub vehicle: Mat4,
    pub velocity: Vec3,
    pub suppress_smash: bool,
}

const GLASS_CRACK_SUM_SQ: f32 = 1.0e-6 * 4.0;
const GLASS_SMASH_SUM_SQ: f32 = 0.0025 * 4.0;
const MAX_TWIST_ANGLE: f32 = 1.57;
const MIN_SPEED_FOR_WHEEL_DETACH: f32 = 8.9408;
const MAX_BUCKLE_ANGLE: f32 = 0.2;
const TWIST_DIRECTIONS: [f32; 4] = [1.0, -1.0, 1.0, -1.0];
const WHEEL_MASS: f32 = 10.0;

#[derive(Debug, Clone)]
pub struct WheelRuntime {
    pub twisted: bool,
    pub twist_limit: f32,
    pub twist: f32,
    pub detached: bool,
    pub free: Option<FreeBody>,
}

/// How a still-attached wheel should be drawn while the car is being wrecked.
#[derive(Debug, Clone, Copy, Default)]
pub struct WheelVisual {
    /// Hub shift from the streamed position (handling frame, x and z follow the tag point).
    pub shift: Vec3,
    pub twist: f32,
    pub buckle: f32,
}

#[derive(Debug, Clone)]
pub struct PartRuntime {
    pub state: PartState,
    /// Hinge angle (<= 0 opens the panel), rad.
    pub angle: f32,
    /// `angle` before the last step, to blend the drawn hinge between steps.
    pub prev_angle: f32,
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
    pub glass: Vec<GlassState>,
    pub wheels: [WheelRuntime; 4],
    /// Exhaust (structural) parts still on; the last one is never shed.
    pub exhausts: usize,
    /// Shut-down rivals: keep this many panels hinged loose.
    pub force_hinging: usize,
    rng: u64,
}

impl std::fmt::Debug for PartSim {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "PartSim({} parts)", self.runtime.len())
    }
}

impl Clone for PartSim {
    fn clone(&self) -> Self {
        PartSim {
            runtime: self.runtime.clone(),
            geometry: self.geometry.clone(),
            render_origin: self.render_origin,
            ang_sum: self.ang_sum,
            physical: self.physical,
            glass: self.glass.clone(),
            wheels: self.wheels.clone(),
            exhausts: self.exhausts,
            force_hinging: self.force_hinging,
            rng: self.rng,
        }
    }
}

impl PartSim {
    pub fn new(parts: usize) -> Self {
        let wheel = || WheelRuntime { twisted: false, twist_limit: 0.0, twist: 0.0, detached: false, free: None };
        PartSim {
            exhausts: 0,
            force_hinging: 0,
            glass: Vec::new(),
            wheels: [wheel(), wheel(), wheel(), wheel()],
            runtime: (0..parts)
                .map(|_| PartRuntime {
                    state: PartState::Attached,
                    angle: 0.0,
                    prev_angle: 0.0,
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
        let glass = self.glass.len();
        let force = self.force_hinging;
        *self = PartSim::new(n);
        self.force_hinging = force;
        self.glass = vec![GlassState::Intact; glass];
        self.geometry = geometry;
        self.render_origin = origin;
    }
}

fn v(a: [f32; 3]) -> Vec3 {
    Vec3::from(a)
}

/// Part-local to world of a detached body, `alpha` of the way from its state before the last step to the current one.
fn free_matrix(f: &FreeBody, alpha: f32) -> Mat4 {
    let pos = f.prev_pos.lerp(f.pos, alpha);
    let rot = Mat3::from_quat(glam::Quat::from_mat3(&f.prev_rot).slerp(glam::Quat::from_mat3(&f.rot), alpha));
    let rel = rot * f.rot0.transpose();
    Mat4::from_translation(pos) * Mat4::from_mat3(rel) * Mat4::from_translation(-f.pos0) * f.base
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

    fn hinge_matrix_at(&self, part: usize, angle: f32) -> Mat4 {
        let rt = &self.sim.runtime[part];
        let j = &self.spec.parts[part].joints[rt.joint];
        let pivot = self.pivot_model(part);
        let r = Mat3::from_axis_angle(v(j.axis).normalize_or_zero(), angle);
        Mat4::from_translation(pivot) * Mat4::from_mat3(r) * Mat4::from_translation(-pivot)
    }

    /// World matrix (part-local to world) for a part that is hinged or detached; None while attached.
    pub fn part_world_matrix(&self, part: usize, car: &CarFrame) -> Option<Mat4> {
        self.part_world_matrix_at(part, car, 1.0)
    }

    /// As `part_world_matrix`, drawn `alpha` of the way from the state before the last step to the current one. `car` is the
    /// car's pose at the same blend, so a hinged panel stays on a car that is drawn between two steps.
    pub fn part_world_matrix_at(&self, part: usize, car: &CarFrame, alpha: f32) -> Option<Mat4> {
        let rt = &self.sim.runtime[part];
        let geo = self.sim.geometry[part].as_ref()?;
        match rt.state {
            PartState::Attached => None,
            PartState::Hinged => {
                let angle = rt.prev_angle + (rt.angle - rt.prev_angle) * alpha;
                Some(car_to_world(car, self.sim.render_origin) * self.hinge_matrix_at(part, angle) * geo.placement)
            }
            PartState::Detached => rt.free.as_ref().map(|f| free_matrix(f, alpha)),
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
        let structural = is_structural(self.spec.parts[part].part_type);
        if structural && self.sim.exhausts <= 1 && hang_tag.is_none() {
            return; // the last exhaust may swing but never comes off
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
                rt.prev_angle = 0.0;
                rt.velocity = 0.0;
                rt.anchor_velocity = vel;
            }
            None => {
                self.make_free(part, car, vel, car.ang, car_to_world(car, self.sim.render_origin) * geo.placement);
                if structural {
                    self.sim.exhausts = self.sim.exhausts.saturating_sub(1);
                }
            }
        }
        events.push(PartEvent { part, part_type, hinged: hang_tag.is_some(), position: world_pos });
    }

    fn make_free(&mut self, part: usize, car: &CarFrame, lin: Vec3, ang: Vec3, base: Mat4) {
        let Some(geo) = self.sim.geometry[part].clone() else { return };
        let (lo, hi) = geo.bounds.unwrap_or((Vec3::splat(-0.3), Vec3::splat(0.3)));
        let lin_part = Mat3::from_mat4(geo.placement);
        let origin = Vec3::ZERO; // part-local origin
        let mut corners = vec![Vec3::ZERO; 8];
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
        rt.free = Some(FreeBody { pos0: pos, rot0: car.rot, base, pos, rot: car.rot, prev_pos: pos, prev_rot: car.rot, lin, ang, corners, inv_inertia: Vec3::ONE / inertia, resting: 0.0, mass: PART_MASS, drag: PART_DRAG, max_lin: PART_MAX_SPEED, max_ang: PART_MAX_SPEED, restitution: 0.3, contact_radius: 0.05, age: 0.0 });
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
        // 1b. shut-down rivals keep a budget of panels hanging loose
        self.forced_hinging(car, &mut events);
        // 2. violent spinning shakes random jointed panels loose
        self.spinning_detachment(car, crashing, dt, &mut events);
        // 3. hinges swing; 4. hinges may break away
        for part in 0..n {
            if self.sim.runtime[part].state == PartState::Hinged {
                self.sim.runtime[part].prev_angle = self.sim.runtime[part].angle;
                self.update_hinge(part, car, dt, world);
                let structural = is_structural(self.spec.parts[part].part_type);
                if (!structural || self.sim.exhausts > 1) && self.test_joint_for_breaking(part, car) {
                    if structural {
                        self.sim.exhausts = self.sim.exhausts.saturating_sub(1);
                    }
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

    fn hinged_count(&self) -> usize {
        self.sim.runtime.iter().filter(|r| r.state == PartState::Hinged).count()
    }

    fn forced_hinging(&mut self, car: &CarFrame, events: &mut Vec<PartEvent>) {
        if self.sim.physical >= MAX_PHYSICAL_PARTS || self.sim.force_hinging <= self.hinged_count() {
            return;
        }
        let draw = (self.sim.rand() % 11) as usize;
        let jointed: Vec<usize> = (0..self.spec.parts.len())
            .filter(|&p| self.sim.runtime[p].state == PartState::Attached && !self.spec.parts[p].joints.is_empty() && self.sim.geometry[p].is_some())
            .collect();
        let Some(&part) = jointed.get(draw) else { return };
        let joints = self.spec.parts[part].joints.len() as u32;
        let target = (self.sim.rand() % joints.max(1)) as i32;
        let p = &self.spec.parts[part];
        let tag = (0..p.num_tags as usize).find(|&k| self.spec.tags[p.first_tag as usize + k].joint_index as i32 == target).unwrap_or(0);
        self.detach_part(part, Some(tag), car, events);
    }

    /// Keep `n` panels hinged loose (set for rivals that were shut down).
    pub fn set_force_hinging(&mut self, n: usize) {
        self.sim.force_hinging = n;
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
        // Sweep angular travel in small steps, then project contacts onto the hinge's
        // actual allowed motion. The normal of a road is just as relevant as a wall.
        let reach = self.sim.geometry[part].as_ref().and_then(|g| g.bounds.map(|(lo, hi)| {
            (g.placement.transform_point3((lo + hi) * 0.5) - self.pivot_model(part)).length()
                + (hi - lo).length() * 0.5
        })).unwrap_or(1.0).max(0.1);
        let steps = ((vel.abs() * dt * reach / 0.02).ceil() as usize).clamp(1, 128);
        let mut new_angle = rt.angle.clamp(neg_max, 0.0);
        let mut penetration = Vec3::ZERO;
        let mut contact_point = Vec3::ZERO;
        for _ in 0..steps {
            let proposed = new_angle + vel * dt / steps as f32;
            new_angle = proposed.clamp(neg_max, 0.0);
            if new_angle != proposed { vel *= -JOINT_RESTITUTION; }
            for _ in 0..16 {
                let contacts = self.panel_contacts(part, car, new_angle, world);
                let pivot = car_to_world(car, self.sim.render_origin).transform_point3(self.pivot_model(part));
                let world_axis = car.rot * axis;
                let mut correction: f32 = 0.0;
                for (point, normal, depth) in contacts {
                    if depth <= 0.0001 { continue; }
                    if depth > penetration.length() { penetration = normal * depth; contact_point = point; }
                    // d(point)/d(angle) = axis cross lever arm. Project penetration
                    // onto it rather than onto the panel's arbitrary rest direction.
                    let slope = normal.dot(world_axis.cross(point - pivot));
                    if slope.abs() < 0.001 { continue; }
                    let delta = (depth / slope).clamp(-0.15, 0.15);
                    let delta = (new_angle + delta).clamp(neg_max, 0.0) - new_angle;
                    if delta.abs() > correction.abs() { correction = delta; }
                }
                if correction.abs() < 0.00001 { break; }
                new_angle += correction;
                if correction * vel < 0.0 { vel *= -JOINT_RESTITUTION; }
            }
        }
        let r = &mut self.sim.runtime[part];
        r.angle = new_angle;
        r.velocity = vel * JOINT_RELAX;
        r.anchor_velocity = anchor_vel;
        r.pen_stress = penetration.length() * 2.0;
        r.pen_vec = penetration;
        r.pen_point = contact_point;
    }

    fn panel_contacts(&self, part: usize, car: &CarFrame, angle: f32,
        world: &dyn Fn(Vec3, f32) -> Vec<(Vec3, Vec3, f32)>) -> Vec<(Vec3, Vec3, f32)> {
        let Some(geo) = self.sim.geometry[part].as_ref() else { return Vec::new() };
        let Some((lo, hi)) = geo.bounds else { return Vec::new() };
        let m = car_to_world(car, self.sim.render_origin) * self.hinge_matrix_at(part, angle) * geo.placement;
        let mut contacts = Vec::new();
        // Corners, edge midpoints, and face centres cover broad, flat panels too.
        for x in 0..3 { for y in 0..3 { for z in 0..3 {
            if x == 1 && y == 1 && z == 1 { continue; }
            let p = lo + (hi - lo) * Vec3::new(x as f32, y as f32, z as f32) * 0.5;
            let wp = m.transform_point3(p);
            for (_, n, depth) in world(wp, 0.05) {
                contacts.push((wp, n, depth));
            }
        } } }
        contacts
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

    /// Advance the free (detached) parts and wheels: gravity, drag and bouncing on the world.
    pub fn step_free_parts(&mut self, dt: f32, car: Option<&CarFrame>, world: &dyn Fn(Vec3, f32) -> Vec<(Vec3, Vec3, f32)>) {
        let obstacle = car.map(|c| CarObstacle { frame: *c, half: v(self.spec.handling_body_dimensions) });
        for rt in &mut self.sim.runtime {
            if let Some(f) = rt.free.as_mut() {
                f.step(dt, world, obstacle.as_ref());
            }
        }
        for w in &mut self.sim.wheels {
            if let Some(f) = w.free.as_mut() {
                f.step(dt, world, obstacle.as_ref());
            }
        }
    }

    /// Visit existing loose bodies without transferring ownership or allocating.
    pub fn for_each_free_body_mut(&mut self, mut visit: impl FnMut(DetachedSource, &mut FreeBody)) {
        for (i, part) in self.sim.runtime.iter_mut().enumerate() {
            if let Some(body) = &mut part.free { visit(DetachedSource::Panel(i), body); }
        }
        for (i, wheel) in self.sim.wheels.iter_mut().enumerate() {
            if let Some(body) = &mut wheel.free { visit(DetachedSource::Wheel(i), body); }
        }
    }

    /// Transfer loose bodies to the world before repairing the car. Hinged panels stay with it.
    pub fn take_detached_bodies(&mut self) -> Vec<(DetachedSource, FreeBody)> {
        let mut bodies = Vec::new();
        for (i, rt) in self.sim.runtime.iter_mut().enumerate() {
            if let Some(body) = rt.free.take() { bodies.push((DetachedSource::Panel(i), body)); }
        }
        for (i, wheel) in self.sim.wheels.iter_mut().enumerate() {
            if let Some(body) = wheel.free.take() { bodies.push((DetachedSource::Wheel(i), body)); }
        }
        bodies
    }

    // ---------------------------------------------------------------- glass

    /// Re-evaluate every glass pane from the displacement of its four points; returns the panes
    /// whose state changed.
    pub fn update_glass(&mut self) -> Vec<(usize, GlassState)> {
        if self.sim.glass.len() != self.spec.glass.len() {
            self.sim.glass = vec![GlassState::Intact; self.spec.glass.len()];
        }
        let mut changed = Vec::new();
        for (i, pane) in self.spec.glass.iter().enumerate() {
            let mut sum = 0.0;
            for k in 0..4 {
                let Ok(idx) = usize::try_from(pane.point_index[k]) else { continue };
                let d = if pane.skin_to_control_point[k] {
                    if idx >= self.spec.tags.len() {
                        continue;
                    }
                    v(self.tag_position(idx)) - v(self.spec.tags[idx].initial_position)
                } else {
                    if idx >= self.spec.driven.len() {
                        continue;
                    }
                    v(self.driven_position(idx)) - v(self.spec.driven[idx].initial_position)
                };
                sum += d.length_squared();
            }
            let st = &mut self.sim.glass[i];
            if *st != GlassState::Smashed && sum > GLASS_SMASH_SUM_SQ {
                *st = GlassState::Smashed;
                changed.push((i, *st));
            } else if *st == GlassState::Intact && sum > GLASS_CRACK_SUM_SQ {
                *st = GlassState::Cracked;
                changed.push((i, *st));
            }
        }
        changed
    }

    pub fn glass_state(&self, pane: usize) -> GlassState {
        self.sim.glass.get(pane).copied().unwrap_or(GlassState::Intact)
    }

    /// Live control points plus each corner's authored offset, in handling-body space.
    /// Invalid signed indices are rejected rather than aliasing point zero.
    pub fn glass_corners(&self, pane: usize) -> Option<[Vec3; 4]> {
        let p = self.spec.glass.get(pane)?;
        let mut corners = [Vec3::ZERO; 4];
        for (k, corner) in corners.iter_mut().enumerate() {
            let idx = usize::try_from(p.point_index[k]).ok()?;
            let live = if p.skin_to_control_point[k] {
                self.spec.tags.get(idx)?;
                v(self.tag_position(idx))
            } else {
                self.spec.driven.get(idx)?;
                v(self.driven_position(idx))
            };
            *corner = live + v(p.corner_offsets[k]);
        }
        Some(corners)
    }

    /// SendGlassUpdateEvents remaps the greatest corner displacement from 1 mm to 5 cm.
    pub fn glass_crack_amount(&self, pane: usize) -> f32 {
        if self.glass_state(pane) != GlassState::Cracked { return 0.0; }
        let Some(p) = self.spec.glass.get(pane) else { return 0.0 };
        let mut max_sq = 0.0f32;
        for k in 0..4 {
            let Ok(idx) = usize::try_from(p.point_index[k]) else { continue };
            let pair = if p.skin_to_control_point[k] {
                self.spec.tags.get(idx).map(|t| (v(self.tag_position(idx)), v(t.initial_position)))
            } else {
                self.spec.driven.get(idx).map(|t| (v(self.driven_position(idx)), v(t.initial_position)))
            };
            if let Some((live, rest)) = pair { max_sq = max_sq.max(live.distance_squared(rest)); }
        }
        let t = ((max_sq.sqrt() - 0.001) / (0.05 - 0.001)).clamp(0.0, 1.0);
        1.0 - (1.0 - t) * (1.0 - t)
    }

    /// The source publishes cracked panes every tick to refresh strength, and smashed panes once.
    /// `origin` is mesh_offset minus centre-of-mass height, as used by deformation contacts.
    pub fn update_glass_events(&mut self, frame: &CarFrame, origin: Vec3, suppress_smash: bool) -> Vec<GlassEvent> {
        let changed = self.update_glass();
        let vehicle = Mat4::from_mat3_translation(frame.rot, frame.pos);
        let mut events = Vec::new();
        for pane in 0..self.spec.glass.len() {
            let state = self.glass_state(pane);
            if state != GlassState::Cracked && !changed.iter().any(|&(i, _)| i == pane) { continue; }
            let Some(corners) = self.glass_corners(pane) else { continue };
            events.push(GlassEvent {
                pane, part_type: self.spec.glass[pane].part_type, state,
                crack_amount: self.glass_crack_amount(pane),
                corners: corners.map(|p| vehicle.transform_point3(p + origin)),
                normal: frame.rot * v(self.spec.glass[pane].normal),
                vehicle, velocity: frame.lin, suppress_smash,
            });
        }
        events
    }

    /// Model-space centre of the authored pane at rest (including its corner offsets).
    pub fn glass_centre(&self, pane: usize) -> Vec3 {
        let p = &self.spec.glass[pane];
        let mut sum = Vec3::ZERO;
        for k in 0..4 {
            let Ok(idx) = usize::try_from(p.point_index[k]) else { continue };
            sum += if p.skin_to_control_point[k] {
                self.spec.tags.get(idx).map_or(Vec3::ZERO, |t| v(t.initial_position))
            } else {
                self.spec.driven.get(idx).map_or(Vec3::ZERO, |d| v(d.initial_position))
            } + v(p.corner_offsets[k]);
        }
        sum / 4.0 + v(self.spec.mesh_offset)
    }

    // ---------------------------------------------------------------- wheels

    /// Wheel hub shift and crash distortion for drawing an attached wheel.
    pub fn wheel_visual(&self, i: usize, crashing: bool) -> WheelVisual {
        let Some(ti) = self.wheel_tag(i) else { return WheelVisual::default() };
        let w = &self.sim.wheels[i];
        let off = v(self.tag_position(ti)) - v(self.spec.tags[ti].initial_position);
        let mut out = WheelVisual { shift: Vec3::new(off.x, 0.0, off.z), ..Default::default() };
        if crashing {
            out.buckle = (2.0 * off.z.abs()).powi(2).min(MAX_BUCKLE_ANGLE);
            out.twist = w.twist * TWIST_DIRECTIONS[i];
        }
        out
    }

    fn wheel_tag(&self, i: usize) -> Option<usize> {
        let t = self.spec.wheels[i].tag_point_index;
        (t >= 0 && (t as usize) < self.spec.tags.len()).then_some(t as usize)
    }

    pub fn wheel_detached(&self, i: usize) -> bool {
        self.sim.wheels[i].detached
    }

    pub fn free_wheel_speed(&self, i: usize) -> Option<f32> {
        self.sim.wheels.get(i)?.free.as_ref().map(|f| f.ang.length())
    }

    /// World matrix of a detached wheel (replaces the car-attached matrix).
    pub fn wheel_world_matrix(&self, i: usize) -> Option<Mat4> {
        self.wheel_world_matrix_at(i, 1.0)
    }

    /// As `wheel_world_matrix`, `alpha` of the way from the state before the last step.
    pub fn wheel_world_matrix_at(&self, i: usize, alpha: f32) -> Option<Mat4> {
        self.sim.wheels[i].free.as_ref().map(|f| free_matrix(f, alpha))
    }

    /// Wheel `i` is being twisted off and is still on the car (`Wheel::IsBeingTwisted`, mu8State 1).
    pub fn wheel_twisting(&self, i: usize) -> bool {
        self.sim.wheels.get(i).is_some_and(|w| w.twisted && !w.detached)
    }

    /// Twist and detach wheels whose tag point was torn away. `wheel_world` holds each wheel's
    /// current world matrix (with its scale), `spin` the wheel spin speeds (rad/s, about the axle).
    pub fn step_wheels(&mut self, car: &CarFrame, crashing: bool, showtime: bool, wheel_world: [Mat4; 4], spin: [f32; 4]) -> Vec<usize> {
        let mut detached = Vec::new();
        if !crashing {
            return detached;
        }
        let speed = car.lin.length();
        for i in 0..4 {
            if self.sim.wheels[i].detached {
                continue;
            }
            let Some(ti) = self.wheel_tag(i) else { continue };
            let off = v(self.tag_position(ti)) - v(self.spec.tags[ti].initial_position);
            let excess = off.length_squared() - self.spec.tags[ti].detach_threshold_sq;
            if !self.sim.wheels[i].twisted {
                if excess > 0.0 {
                    let limit = (self.sim.rand() as f32 / u32::MAX as f32) * MAX_TWIST_ANGLE;
                    let w = &mut self.sim.wheels[i];
                    w.twisted = true;
                    w.twist_limit = limit;
                }
                continue;
            }
            let limit = self.sim.wheels[i].twist_limit;
            let amount = excess * 8.0;
            self.sim.wheels[i].twist = amount.max(0.0).min(limit);
            let mut detach = amount > limit && speed > MIN_SPEED_FOR_WHEEL_DETACH;
            if !detach && showtime && excess > 0.0 {
                detach = true;
            }
            if !detach {
                continue;
            }
            let ws = &self.spec.wheels[i];
            let (half_h, radius) = (ws.scale[0] * 0.5, ws.scale[1] * 0.5);
            let base = wheel_world[i];
            let pos = base.w_axis.truncate();
            // Keep the actual steered/twisted axle, with the draw scale removed.
            let wheel_rot = Mat3::from_cols(base.x_axis.truncate().normalize(), base.y_axis.truncate().normalize(), base.z_axis.truncate().normalize());
            let axle = wheel_rot.x_axis * spin[i] * if self.spec.wheels[i].position[0] < 0.0 { -1.0 } else { 1.0 };
            let mut pts = Vec::new();
            for k in 0..8 {
                let a = k as f32 * std::f32::consts::TAU / 8.0;
                for side in [-1.0, 1.0] {
                    pts.push(wheel_rot * Vec3::new(side * half_h, radius * a.cos(), radius * a.sin()));
                }
            }
            let m = WHEEL_MASS;
            let (ri, ro) = (0.98 * radius, radius);
            let axial = 0.5 * m * (ri * ri + ro * ro);
            let transverse = m / 12.0 * (2.0 * half_h).powi(2) + 0.25 * m * (ri * ri + ro * ro);
            let lin = car.lin + car.ang.cross(pos - car.pos);
            self.sim.wheels[i].detached = true;
            self.sim.wheels[i].free = Some(FreeBody {
                pos0: pos,
                rot0: wheel_rot,
                base,
                pos,
                rot: wheel_rot,
                prev_pos: pos,
                prev_rot: wheel_rot,
                lin,
                ang: car.ang + axle,
                corners: pts,
                inv_inertia: Vec3::new(1.0 / axial, 1.0 / transverse, 1.0 / transverse),
                resting: 0.0,
                mass: m,
                drag: 0.001,
                max_lin: 60.0,
                // A road-speed tyre can turn at >100 rad/s. A 10 rad/s cap killed its rolling motion.
                max_ang: 200.0,
                restitution: 0.4,
                contact_radius: 0.03,
                age: 0.0,
            });
            detached.push(i);
        }
        detached
    }
}

fn step_free_body(f: &mut FreeBody, dt: f32, world: &dyn Fn(Vec3, f32) -> Vec<(Vec3, Vec3, f32)>, car: Option<&CarObstacle>) {
    f.age += dt;
    f.lin.y -= GRAVITY * dt;
    let damping = (1.0 - f.drag).powf(dt * 60.0);
    f.lin *= damping;
    f.ang *= damping;
    if f.lin.length() > f.max_lin {
        f.lin = f.lin.normalize() * f.max_lin;
    }
    if f.ang.length() > f.max_ang {
        f.ang = f.ang.normalize() * f.max_ang;
    }
    let inv_world = |w: Vec3, rot: Mat3, inv: Vec3| rot * ((rot.transpose() * w) * inv);
    let mut touching = false;
    for _ in 0..2 {
        for &c in &f.corners {
            let r = f.rot * f.rot0.transpose() * c;
            let wp = f.pos + r;
            let mut contacts: Vec<(Vec3, f32, Vec3)> = world(wp, f.contact_radius).into_iter().map(|(_, n, d)| (n, d, Vec3::ZERO)).collect();
            if let (Some(o), true) = (car, f.age > CAR_CONTACT_GRACE) {
                // inside the car's box: push out along the shallowest axis
                let local = o.frame.rot.transpose() * (wp - o.frame.pos);
                let pen = o.half - local.abs();
                if pen.min_element() > 0.0 {
                    let axis = if pen.x <= pen.y && pen.x <= pen.z { 0 } else if pen.y <= pen.z { 1 } else { 2 };
                    let mut dir = Vec3::ZERO;
                    dir[axis] = if local[axis] >= 0.0 { 1.0 } else { -1.0 };
                    let surface = o.frame.lin + o.frame.ang.cross(wp - o.frame.pos);
                    contacts.push((o.frame.rot * dir, pen[axis], surface));
                }
            }
            for (n, depth, surface) in contacts {
                touching = true;
                let vel = f.lin + f.ang.cross(r) - surface;
                let vn = vel.dot(n);
                if vn < 0.0 {
                    let rot_term = n.dot(inv_world(r.cross(n), f.rot, f.inv_inertia).cross(r));
                    let denom = 1.0 / f.mass + rot_term;
                    let j = -(1.0 + f.restitution) * vn / denom;
                    f.lin += n * (j / f.mass);
                    f.ang += inv_world(r.cross(n * j), f.rot, f.inv_inertia);
                    let vel = f.lin + f.ang.cross(r) - surface;
                    let tangent = vel - n * vel.dot(n);
                    let tl = tangent.length();
                    if tl > 1e-4 {
                        let t = tangent / tl;
                        let jt = (tl / (1.0 / f.mass + t.dot(inv_world(r.cross(t), f.rot, f.inv_inertia).cross(r)))).min(0.4 * j);
                        f.lin -= t * (jt / f.mass);
                        f.ang -= inv_world(r.cross(t * jt), f.rot, f.inv_inertia);
                    }
                }
                f.pos += n * (depth * 0.5).min(0.05);
            }
        }
    }
    f.pos += f.lin * dt;
    let w = f.ang * dt;
    let angle = w.length();
    if angle > 1e-7 {
        f.rot = Mat3::from_axis_angle(w / angle, angle) * f.rot;
        let z = f.rot.z_axis.normalize();
        let y = (f.rot.y_axis - z * f.rot.y_axis.dot(z)).normalize();
        f.rot = Mat3::from_cols(y.cross(z), y, z);
    }
    f.resting = if touching && f.lin.length() < 0.2 && f.ang.length() < 0.3 { f.resting + dt } else { 0.0 };
    if f.resting > 1.0 {
        f.lin = Vec3::ZERO;
        f.ang = Vec3::ZERO;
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

    fn pane() -> crate::GlassPane {
        crate::GlassPane {
            normal: [0.0, 1.0, 0.0],
            corner_offsets: [[0.0; 3]; 4],
            point_index: [0, 1, 0, 1],
            skin_to_control_point: [true; 4],
            parent_part: 4,
            crack_sensor: 0,
            smash_sensor: 0,
            part_type: 16,
        }
    }

    #[test]
    fn glass_is_intact_then_cracks_then_smashes_once() {
        let mut sp = spec();
        sp.glass = vec![pane()];
        let mut st = DeformState::new(Arc::new(sp));
        assert!(st.update_glass().is_empty());
        assert_eq!(st.glass_state(0), GlassState::Intact);
        // a few millimetres of movement cracks the pane
        st.centres[0][2] -= 0.004;
        st.update();
        assert_eq!(st.update_glass(), vec![(0, GlassState::Cracked)]);
        assert!(st.update_glass().is_empty(), "no repeated events");
        // a few centimetres smashes it
        st.centres[0][2] -= 0.2;
        st.centres[1][2] -= 0.2;
        st.update();
        assert_eq!(st.update_glass(), vec![(0, GlassState::Smashed)]);
        assert_eq!(st.glass_state(0), GlassState::Smashed);
    }

    #[test]
    fn glass_events_use_live_corners_offsets_and_refresh_crack_strength() {
        let mut sp = spec();
        let mut pane = pane();
        pane.corner_offsets = [[0.2, 0.3, 0.4]; 4];
        sp.glass = vec![pane];
        let mut st = DeformState::new(Arc::new(sp));
        let frame = CarFrame { rot: Mat3::from_rotation_z(0.4), pos: Vec3::new(4.0, 5.0, 6.0), lin: Vec3::Z * 20.0, ang: Vec3::ZERO };
        let origin = Vec3::new(0.0, -0.6, 0.0);
        assert!(st.update_glass_events(&frame, origin, false).is_empty());
        st.centres[0][2] -= 0.01;
        st.update();
        let event = st.update_glass_events(&frame, origin, false)[0];
        assert_eq!(event.state, GlassState::Cracked);
        assert!(event.crack_amount > 0.0 && event.crack_amount < 1.0);
        let want = frame.pos + frame.rot * (v(st.tag_position(0)) + Vec3::new(0.2, 0.3, 0.4) + origin);
        assert!(event.corners[0].distance(want) < 1e-6);
        assert_eq!(st.update_glass_events(&frame, origin, false).len(), 1, "cracked output refreshes every tick");
        st.centres[0][2] -= 0.3;
        st.centres[1][2] -= 0.3;
        st.update();
        let event = st.update_glass_events(&frame, origin, true)[0];
        assert_eq!(event.state, GlassState::Smashed);
        assert!(event.suppress_smash);
        assert!(st.update_glass_events(&frame, origin, false).is_empty(), "smash is emitted once");
        st.reset();
        assert_eq!(st.glass_state(0), GlassState::Intact);
    }

    #[test]
    fn a_wrecked_wheel_twists_and_leaves_the_car_only_when_fast_enough() {
        let mut sp = spec();
        sp.wheels[0] = crate::WheelSpec { position: [-0.5, 0.3, 1.5], scale: [0.3, 0.7, 0.7], tag_point_index: 0 };
        let run = |speed: f32| {
            let mut st = DeformState::new(Arc::new(sp.clone()));
            st.configure_parts(vec![None], Vec3::ZERO);
            let mut car = car();
            car.lin = Vec3::new(0.0, 0.0, speed);
            let mats = [Mat4::from_translation(Vec3::new(-0.5, 0.3, 1.5)); 4];
            let mut gone = vec![];
            for i in 0..80 {
                st.centres[0][2] -= 0.01 * (i as f32).min(30.0);
                st.update();
                gone.extend(st.step_wheels(&car, true, false, mats, [20.0; 4]));
            }
            (st.wheel_detached(0), gone)
        };
        assert!(!run(3.0).0, "a slow wreck keeps its wheel");
        let (off, gone) = run(25.0);
        assert!(off && gone == vec![0]);
    }

    #[test]
    fn a_tumbling_part_bounces_off_the_car_body() {
        let mut st = state();
        let car = car();
        // a part falling onto the roof of the car
        st.make_free(0, &car, Vec3::new(0.0, -3.0, 0.0), Vec3::ZERO, Mat4::from_translation(Vec3::new(0.0, 2.5, 0.0)));
        st.sim.runtime[0].state = PartState::Detached;
        st.sim.runtime[0].free.as_mut().unwrap().age = 1.0;
        let no_ground = |_: Vec3, _: f32| -> Vec<(Vec3, Vec3, f32)> { vec![] };
        let mut lowest = f32::MAX;
        for _ in 0..90 {
            st.step_free_parts(1.0 / 60.0, Some(&car), &no_ground);
            lowest = lowest.min(st.sim.runtime[0].free.as_ref().unwrap().pos.y);
        }
        // the car box tops out at 0.7 + 0.6 (half height of 0.6 above the COM)
        assert!(lowest > 0.9, "part sank into the car: {lowest}");
    }

    #[test]
    fn the_last_exhaust_is_never_shed() {
        let mut sp = spec();
        sp.parts[0].part_type = 84;
        let mut st = DeformState::new(Arc::new(sp));
        st.configure_parts(vec![Some(PartGeometry { placement: Mat4::from_translation(Vec3::new(0.0, 0.5, 1.5)), bounds: None })], Vec3::ZERO);
        assert_eq!(st.sim.exhausts, 1);
        // a part with no joint would come off free; the final exhaust refuses
        let mut events = vec![];
        st.detach_part(0, None, &car(), &mut events);
        assert!(events.is_empty());
        assert_eq!(st.part_state(0), PartState::Attached);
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
            st.step_free_parts(1.0 / 60.0, None, &ground);
        }
        let f = st.sim.runtime[0].free.as_ref().unwrap();
        assert!(f.pos.y > -0.1 && f.pos.y < 0.8, "part should rest on the ground, y = {}", f.pos.y);
        assert!(f.pos.z > 2.0, "it keeps some forward travel: {}", f.pos.z);
        assert!(f.lin.length() < 1.0, "and slows down: {:?}", f.lin);
    }
    #[test]
    fn world_debris_survives_a_car_repair_and_keeps_moving() {
        let mut st = state();
        st.make_free(0, &car(), Vec3::new(0.0, 1.0, 8.0), Vec3::X, Mat4::from_translation(Vec3::new(0.0, 2.0, 1.5)));
        st.sim.runtime[0].state = PartState::Detached;
        let mut bodies = st.take_detached_bodies();
        assert_eq!(bodies.len(), 1);
        assert_eq!(bodies[0].0, DetachedSource::Panel(0));
        assert!(st.take_detached_bodies().is_empty(), "transfer only once");
        let before = bodies[0].1.matrix(1.0);
        st.reset();
        assert_eq!(st.part_state(0), PartState::Attached);
        bodies[0].1.step(1.0 / 60.0, &no_world, None);
        assert!(bodies[0].1.pos.z > before.w_axis.z);
        assert_eq!(bodies[0].1.matrix(0.0), before, "no visual jump when ownership changes");
    }

    #[test]
    fn a_fast_panel_cannot_skip_through_a_thin_road_surface() {
        let mut st = state();
        st.make_free(0, &car(), Vec3::new(0.0, -60.0, 12.0), Vec3::ZERO, Mat4::from_translation(Vec3::new(0.0, 0.6, 0.0)));
        let f = st.sim.runtime[0].free.as_mut().unwrap();
        f.max_lin = 70.0;
        let thin_road = |p: Vec3, radius: f32| {
            if p.y.abs() < radius { vec![(Vec3::new(p.x, 0.0, p.z), Vec3::Y, radius - p.y)] } else { vec![] }
        };
        for _ in 0..120 { f.step(1.0 / 60.0, &thin_road, None); }
        assert!(f.pos.y > -0.05, "panel tunneled through road: {:?}", f.pos);
        assert!(f.pos.x.hypot(f.pos.z) > 0.1, "panel should scatter before settling: {:?}", f.pos);
    }

    fn rolling_wheel() -> FreeBody {
        let radius = 0.35;
        let half_width = 0.12;
        let mut points = Vec::new();
        for k in 0..16 {
            let angle = k as f32 * std::f32::consts::TAU / 16.0;
            for side in [-1.0, 1.0] { points.push(Vec3::new(side * half_width, radius * angle.cos(), radius * angle.sin())); }
        }
        let pos = Vec3::new(0.0, radius + 0.03, 0.0);
        FreeBody { pos0: pos, rot0: Mat3::IDENTITY, base: Mat4::from_translation(pos), pos, rot: Mat3::IDENTITY,
            prev_pos: pos, prev_rot: Mat3::IDENTITY, lin: Vec3::new(0.0, 0.0, 12.0), ang: Vec3::X * (12.0 / radius),
            corners: points, inv_inertia: Vec3::new(1.0 / (10.0 * radius * radius), 1.5, 1.5), resting: 0.0,
            mass: 10.0, drag: 0.001, max_lin: 60.0, max_ang: 200.0, restitution: 0.4, contact_radius: 0.03, age: 0.0 }
    }

    #[test]
    fn a_loose_tyre_rolls_down_the_road_instead_of_losing_its_spin() {
        let mut f = rolling_wheel();
        let road = |p: Vec3, r: f32| { if p.y < r { vec![(Vec3::new(p.x, 0.0, p.z), Vec3::Y, r - p.y)] } else { vec![] } };
        for _ in 0..120 { f.step(1.0 / 60.0, &road, None); }
        assert!(f.pos.z > 10.0, "wheel should roll away: {:?}", f.pos);
        assert!(f.ang.x > 10.0, "spin must remain consistent with travel: {:?}", f.ang);
        assert!(f.pos.y > 0.25 && f.pos.y < 1.0, "tyre should stay on road: {:?}", f.pos);
    }

    #[test]
    fn detached_wheels_are_transferred_once_and_both_sides_keep_the_same_spin_direction() {
        for (i, x) in [(0, -0.5), (1, 0.5)] {
            let mut sp = spec();
            sp.wheels[i] = crate::WheelSpec { position: [x, 0.3, 1.5], scale: [0.3, 0.7, 0.7], tag_point_index: 0 };
            let mut st = DeformState::new(Arc::new(sp));
            let mut frame = car(); frame.lin = Vec3::Z * 25.0;
            let steer = Mat4::from_rotation_y(0.3);
            let flip = if x < 0.0 { Mat4::from_rotation_y(std::f32::consts::PI) } else { Mat4::IDENTITY };
            let base = Mat4::from_translation(Vec3::new(x, 0.3, 1.5)) * steer * flip * Mat4::from_scale(Vec3::new(0.3, 0.7, 0.7));
            for tick in 0..80 {
                st.centres[0][2] -= 0.01 * (tick as f32).min(30.0); st.update();
                st.step_wheels(&frame, true, false, [base; 4], [60.0; 4]);
            }
            let mut bodies = st.take_detached_bodies();
            assert_eq!(bodies.len(), 1);
            assert_eq!(bodies[0].0, DetachedSource::Wheel(i));
            let f = &mut bodies[0].1;
            assert!((f.ang - steer.transform_vector3(Vec3::X * 60.0)).length() < 1e-4);
            assert!(f.matrix(1.0).abs_diff_eq(base, 1e-5));
            f.step(1.0 / 60.0, &no_world, None);
            assert!(f.ang.length() > 59.0, "detach spin should not clamp to 10");
        }
    }

    fn minimum_panel_y(st: &DeformState, car: &CarFrame) -> f32 {
        let g = st.sim.geometry[0].as_ref().unwrap();
        let (lo, hi) = g.bounds.unwrap();
        let m = car_to_world(car, st.sim.render_origin) * st.hinge_matrix_at(0, st.sim.runtime[0].angle) * g.placement;
        (0..8).map(|i| m.transform_point3(Vec3::new(
            if i & 1 == 0 { lo.x } else { hi.x },
            if i & 2 == 0 { lo.y } else { hi.y },
            if i & 4 == 0 { lo.z } else { hi.z })).y).fold(f32::INFINITY, f32::min)
    }

    #[test]
    fn upside_down_hinged_hood_stops_at_the_road() {
        let mut st = state();
        let mut c = car();
        c.rot = Mat3::from_rotation_z(std::f32::consts::PI);
        c.pos.y = 0.9;
        st.sim.runtime[0].angle = -0.05;
        st.sim.runtime[0].velocity = -12.0;
        let road = |p: Vec3, radius: f32| {
            if p.y < radius { vec![(Vec3::new(p.x, 0.0, p.z), Vec3::Y, radius - p.y)] } else { vec![] }
        };
        for _ in 0..120 {
            st.update_hinge(0, &c, 1.0/60.0, &road);
            assert!(minimum_panel_y(&st, &c) >= 0.049, "hood penetrated road: {}", minimum_panel_y(&st, &c));
        }
        assert!(st.sim.runtime[0].angle > -0.5);
    }

    #[test]
    fn fast_hinged_hood_cannot_tunnel_through_a_two_sided_thin_road() {
        let mut st = state();
        let mut c = car();
        c.rot = Mat3::from_rotation_z(std::f32::consts::PI);
        c.pos.y = 0.9;
        st.sim.runtime[0].angle = -0.01;
        st.sim.runtime[0].velocity = -100.0;
        let road = |p: Vec3, radius: f32| {
            if p.y.abs() < radius {
                vec![(Vec3::new(p.x, 0.0, p.z), Vec3::Y * p.y.signum(), radius - p.y.abs())]
            } else { vec![] }
        };
        st.update_hinge(0, &c, 1.0/60.0, &road);
        assert!(minimum_panel_y(&st, &c) >= 0.049);
        assert!(st.sim.runtime[0].velocity > -1.0);
    }

    #[test]
    fn hinged_panel_resolves_a_wall_instead_of_using_its_rest_direction() {
        let mut st = state();
        let c = car();
        st.sim.runtime[0].angle = -0.1;
        let wall = |p: Vec3, radius: f32| {
            if p.z + radius > 1.9 { vec![(Vec3::new(p.x, p.y, 1.9), -Vec3::Z, p.z + radius - 1.9)] } else { vec![] }
        };
        st.update_hinge(0, &c, 1.0/60.0, &wall);
        let contacts = st.panel_contacts(0, &c, st.sim.runtime[0].angle, &wall);
        assert!(contacts.iter().all(|(_, _, d)| *d < 0.001), "remaining contacts: {contacts:?}");
    }

}
