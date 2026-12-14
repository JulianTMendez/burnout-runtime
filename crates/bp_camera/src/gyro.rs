//! The gyro-cam rig and the tumbling moment that drives it.
//!
//! `BehaviourGyroCam` holds the camera a height and distance off a tracked car along a world-space vector from the
//! car (the car's flat velocity direction, turned to its side or inverted by the block), smooths the car's position
//! with a [`PositionLag`], eases an optional [`Truck`] in, turns the camera to look at the car with the [`Looker`] and
//! shakes it. `MomentTumbling` allocates one when the player's car is crashing and still moving, picks the block of
//! its subtype from the behaviour parameter bank, and asks for the tumble motion blur while it films.
//!
//! Follows the decompiled game (`BrnBehaviourGyroCam.cpp`, `BrnBehaviourParameterBank.h`, `BrnMomentTumbling.cpp`,
//! `BrnLooker.cpp`, `BrnPositionLag.cpp`, `BrnVisibilityCollisionPolicy.cpp`'s ground constraint); these formulas
//! come from the decompiled game, not from clean-room notes.
//!
//! Differences from the console, all deliberate:
//! - the console runs its director once per frame, and the smoothers (position lag, look tracking, the blends) are
//!   per-frame factors; here a factor `f` becomes `1 - (1 - f)^(dt * 30)` so the camera moves the same at any frame rate;
//! - the visibility and geometry-collision policy is reduced to line tests against the world: the camera fails when it
//!   has no ground, when the car is hidden from the first frame or for longer than 1.5 s, or off screen for longer than
//!   0.5 s, and it cannot be switched to while the car is hidden or the camera is about to hit geometry within 1 s;
//! - the zoom half of the looker is not run (every gyro block turns it off), nor is the plant request
//!   (`SignalIsGoodTimeToPlant`), which needs the impact slow-motion controller.

use crate::fx::{CameraFx, MotionBlur};
use crate::crash::create_look_at as create_look_at_frame;
use crate::{mult, rot_x, slerp_frame, CameraPose, Frame, Rng, Shake, ShakeParams, DEG_TO_RAD};
use glam::Vec3;

/// The console steps its camera once per frame at this rate; per-frame smoothing factors are rescaled from it.
const CONSOLE_FRAME_RATE: f32 = 30.0;
/// The car must be moving faster than this (squared, m^2/s^2) for a tumble to start or carry on.
pub const TUMBLE_SPEED_SQ: f32 = 200.0;
/// Cars blur by this much in the follow and lead subtypes (the side subtypes do not blur the car).
const TUMBLE_CARS_BLUR: f32 = 0.25;
/// How long the car may be hidden from the camera before the rig gives up (`mfOcclusionTimeout`).
const OCCLUSION_TIMEOUT: f32 = 1.5;
/// How long it may be off screen (`mfOffscreenTimeout`).
const OFFSCREEN_TIMEOUT: f32 = 0.5;
/// The ground line starts this far above the camera and runs at least this far down.
const GROUND_ABOVE: f32 = 1.0;
const GROUND_BELOW: f32 = 5.0;
/// `Plant()`'s slow motion request.
pub const PLANTED_TIME_DILATION: f32 = 0.285_714_3;

/// Rescales a per-console-frame factor to `dt` seconds.
fn per_frame(f: f32, dt: f32) -> f32 {
    1.0 - (1.0 - f.clamp(0.0, 1.0)).powf((dt * CONSOLE_FRAME_RATE).max(0.0))
}

fn rot_flat(v: Vec3) -> Vec3 {
    Vec3::new(v.x, 0.0, v.z)
}

// ---- smoothers -------------------------------------------------------------------------------------------

/// `Utils::PositionLag::Parameters`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LagParams {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub smoothing: f32,
}

impl Default for LagParams {
    fn default() -> Self {
        Self { x: 1.0, y: 1.0, z: 1.0, smoothing: 0.5 }
    }
}

/// `Utils::PositionLag`: eases a transform's position by the lag of its own local offset, so the target seems to trail.
#[derive(Clone, Debug, Default)]
pub struct PositionLag {
    last_local: Vec3,
    last_world: Vec3,
    first: bool,
}

impl PositionLag {
    pub fn new() -> Self {
        Self { first: true, ..Default::default() }
    }

    pub fn update(&mut self, p: &LagParams, dt: f32, target: &mut Frame) {
        let to_local = |w: Vec3| target.r.transpose() * (w - target.t);
        if self.first {
            self.last_world = target.t;
            self.last_local = to_local(target.t);
            self.first = false;
        }
        let local = to_local(self.last_world);
        self.last_world = target.t;
        let k = per_frame(1.0 - p.smoothing, dt);
        self.last_local += (local - self.last_local) * k;
        let scaled = self.last_local * Vec3::new(p.x, p.y, p.z);
        target.t += target.r * scaled;
    }
}

/// `AttachmentTruck::Parameters`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TruckParams {
    pub initial_offset: f32,
    pub convergence_secs: f32,
}

/// `AttachmentTruck`: a point that runs along the car's heading at a smoothed fraction of its speed, so a camera
/// hung off it drifts away from (or towards) the car.
#[derive(Clone, Debug, Default)]
pub struct Truck {
    position: Vec3,
    direction: Vec3,
    speed: f32,
    ratio: f32,
    first: bool,
}

impl Truck {
    pub fn new() -> Self {
        Self { first: true, ..Default::default() }
    }

    fn set(&mut self, ratio: f32, velocity: Vec3, position: Vec3) {
        self.position = position;
        self.first = false;
        if velocity.length_squared() < 1.2e-7 * 1.2e-7 {
            self.direction = Vec3::ZERO;
            self.speed = 0.0;
            self.ratio = 0.0;
        } else {
            self.direction = velocity.normalize();
            self.speed = velocity.length();
            self.ratio = ratio;
        }
    }

    pub fn velocity(&self) -> Vec3 {
        self.direction * self.speed
    }

    pub fn position(&self) -> Vec3 {
        self.position
    }

    pub fn update(&mut self, position: Vec3, velocity: Vec3, dt: f32, p: &TruckParams) {
        if self.first {
            self.set(0.0, velocity, position);
            if velocity.length_squared() >= 1.2e-7 * 1.2e-7 {
                let speed = self.speed - p.initial_offset / p.convergence_secs;
                let ratio = (speed / self.speed).clamp(0.0, 1.25);
                self.speed = speed;
                self.ratio = ratio;
                self.position = position + self.direction * p.initial_offset;
            }
        }
        self.speed += per_frame(0.1, dt) * (velocity.dot(self.direction) * self.ratio - self.speed);
        self.position += self.velocity() * dt;
        self.position.y = position.y;
    }
}

/// `Utils::Looker::Parameters`: the tracking half (the zoom half is off in every gyro block).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LookerParams {
    pub tracking_tolerance: f32,
    pub tracking_speed: f32,
    pub tracking_acceleration: f32,
    pub initialise_to_looking_at_target: bool,
}

impl Default for LookerParams {
    fn default() -> Self {
        Self { tracking_tolerance: 0.1, tracking_speed: 0.2, tracking_acceleration: 0.01, initialise_to_looking_at_target: true }
    }
}

/// `Utils::Looker::Track`: turn the camera towards the subject, quickly once it has drifted outside the tolerance cone.
#[derive(Clone, Debug)]
pub struct Looker {
    slerp_factor: f32,
    first: bool,
}

impl Looker {
    pub fn new() -> Self {
        Self { slerp_factor: 0.0, first: true }
    }

    pub fn track(&mut self, p: &LookerParams, dt: f32, cam: &mut Frame, fov_deg: f32, target: Vec3) {
        let look = create_look_at_frame(cam.t, target);
        if p.initialise_to_looking_at_target && self.first {
            *cam = look;
        } else {
            let cos_tolerance = (p.tracking_tolerance * fov_deg * 0.008_726_646_3).cos();
            let forward_dot = cam.z().dot(look.z());
            let rate = per_frame(p.tracking_acceleration, dt);
            if cos_tolerance > forward_dot {
                self.slerp_factor += (p.tracking_speed - self.slerp_factor) * rate;
            } else {
                self.slerp_factor += -self.slerp_factor * rate;
            }
            *cam = slerp_frame(cam, &look, self.slerp_factor);
        }
        self.first = false;
    }
}

impl Default for Looker {
    fn default() -> Self {
        Self::new()
    }
}

// ---- the parameter blocks ---------------------------------------------------------------------------------

/// `BehaviourGyroCam::Parameters`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GyroParams {
    pub shake: ShakeParams,
    pub lag: LagParams,
    pub looker: LookerParams,
    pub truck: TruckParams,
    pub slow_distance: f32,
    pub slow_height: f32,
    pub slow_pitch: f32,
    pub fast_distance: f32,
    pub fast_height: f32,
    pub fast_pitch: f32,
    /// The field of view the rig sets (degrees).
    pub fov: f32,
    pub blend_blend_factor: f32,
    pub min_blend_factor: f32,
    pub max_blend_factor: f32,
    pub height_distance_blend_factor: f32,
    pub height_distance_velocity_range: f32,
    pub use_truck: bool,
    pub use_side_vector: bool,
    pub invert_vector: bool,
    pub stick_to_ground: bool,
}

impl GyroParams {
    /// `mGyroCamTakedownParams` of `BehaviourParameterBank::Construct`: the rig the takedown players hang on the victim.
    pub fn takedown() -> Self {
        let mut p = Self::construct();
        p.looker.tracking_tolerance = 0.1;
        p.looker.initialise_to_looking_at_target = true;
        p.shake.wobble_centering = 1.0;
        p.shake.xy_shake_deg = 0.15;
        p.shake.z_shake_deg = 0.05;
        p.shake.xy_wobble_deg = 4.0;
        p.stick_to_ground = false;
        p.slow_distance = 4.0;
        p.fast_distance = 8.0;
        p.slow_height = 1.0;
        p.slow_pitch = -1.0;
        p.fast_height = 1.5;
        p
    }

    /// `mGyroCamHelicamParams` (`GetGyroCamMomentParams`): the high rig of the hit-traffic moment.
    pub fn helicam() -> Self {
        let mut p = Self::construct();
        p.looker.initialise_to_looking_at_target = true;
        p.looker.tracking_tolerance = 0.1;
        p.stick_to_ground = false;
        p.slow_distance = 20.0;
        p.fast_distance = 20.0;
        p
    }

    /// `Parameters::Construct`: the starting point of every authored block.
    pub fn construct() -> Self {
        Self {
            shake: ShakeParams { xy_shake_deg: 0.06, z_shake_deg: 0.0, xy_wobble_deg: 1.15, wobble_centering: 0.11 },
            lag: LagParams::default(),
            looker: LookerParams { tracking_tolerance: 0.0, ..Default::default() },
            truck: TruckParams { initial_offset: 4.0, convergence_secs: 0.5 },
            slow_distance: 3.0,
            slow_height: 0.2,
            slow_pitch: 0.0,
            fast_distance: 9.0,
            fast_height: 1.0,
            fast_pitch: 0.0,
            fov: 60.0,
            blend_blend_factor: 0.01,
            min_blend_factor: 0.001,
            max_blend_factor: 0.01,
            height_distance_blend_factor: 0.1,
            height_distance_velocity_range: 40.0,
            use_truck: false,
            use_side_vector: false,
            invert_vector: false,
            stick_to_ground: true,
        }
    }
}

/// The gyro blocks of `BehaviourParameterBank::Construct` that the tumbling moment adopts.
#[derive(Clone, Copy, Debug)]
pub struct GyroBank {
    /// `mGyroCamDefaultParams`: the lead subtype.
    pub default: GyroParams,
    /// `mGyroCamDefaultSideTruckingLeftParams` / `...RightParams`.
    pub side_trucking_left: GyroParams,
    pub side_trucking_right: GyroParams,
    pub truck_front: GyroParams,
    pub follow: GyroParams,
    /// `mGyroCamLeft`: the side subtype.
    pub left: GyroParams,
}

impl GyroBank {
    pub fn construct() -> Self {
        let mut default = GyroParams::construct();
        default.looker.tracking_tolerance = 0.1;
        default.shake.wobble_centering = 1.0;
        default.slow_distance = 3.5;
        default.slow_pitch = -4.0;
        let mut side_trucking_left = default;
        side_trucking_left.use_truck = true;
        side_trucking_left.use_side_vector = true;
        let mut side_trucking_right = side_trucking_left;
        side_trucking_right.invert_vector = true;
        let mut follow = default;
        follow.invert_vector = true;
        let mut truck_front = default;
        truck_front.truck = TruckParams { initial_offset: 7.5, convergence_secs: 2.0 };
        truck_front.use_truck = true;
        let mut left = default;
        left.use_side_vector = true;
        Self { default, side_trucking_left, side_trucking_right, truck_front, follow, left }
    }
}

// ---- the rig ----------------------------------------------------------------------------------------------

/// What the rig is told each frame.
pub struct GyroInput<'a> {
    /// Real time step (the game clock).
    pub dt: f32,
    /// World time step without slow motion (drives the truck and the visibility timeouts).
    pub dt_world: f32,
    /// The tracked car's transform and velocity.
    pub car: Frame,
    pub velocity: Vec3,
    /// Nearest hit between two world points: (point, normal).
    pub ray: &'a dyn Fn(Vec3, Vec3) -> Option<(Vec3, Vec3)>,
}

/// `BehaviourGyroCam`.
#[derive(Clone, Debug)]
pub struct GyroCam {
    p: GyroParams,
    transform: Frame,
    camera: Frame,
    fov: f32,
    looker: Looker,
    lag: PositionLag,
    truck: Truck,
    shake: Shake,
    rng: Rng,
    vector_from_car: Vec3,
    vector_set: bool,
    height: f32,
    distance: f32,
    pitch: f32,
    planted: bool,
    first_planted: bool,
    prepared: bool,
    failed: bool,
    can_switch_to: bool,
    can_switch_from: bool,
    occluded_for: f32,
    offscreen_for: f32,
    time_dilation: Option<f32>,
}

impl GyroCam {
    pub fn new(p: GyroParams, seed: u64) -> Self {
        Self {
            p,
            transform: Frame::IDENTITY,
            camera: Frame::IDENTITY,
            fov: p.fov,
            looker: Looker::new(),
            lag: PositionLag::new(),
            truck: Truck::new(),
            shake: Shake::default(),
            rng: Rng::new(seed),
            vector_from_car: Vec3::ZERO,
            vector_set: false,
            height: p.fast_height,
            distance: p.fast_distance,
            pitch: p.fast_pitch,
            planted: false,
            first_planted: false,
            prepared: false,
            failed: false,
            can_switch_to: false,
            can_switch_from: true,
            occluded_for: 0.0,
            offscreen_for: 0.0,
            time_dilation: None,
        }
    }

    /// `SetWorldSpaceNormalizedVectorFromCar`: the direction (from the car) the rig stands in, instead of the car's velocity.
    pub fn set_world_vector_from_car(&mut self, v: Vec3) {
        self.vector_from_car = v.normalize_or_zero();
        self.vector_set = true;
    }

    /// `Plant()`: stay where the rig stands and ask for slow motion.
    pub fn plant(&mut self) {
        self.planted = true;
        self.first_planted = true;
    }

    pub fn has_failed(&self) -> bool {
        self.failed
    }
    pub fn can_switch_to_me(&self) -> bool {
        self.can_switch_to
    }
    pub fn can_switch_from_me(&self) -> bool {
        self.can_switch_from
    }
    pub fn is_prepared(&self) -> bool {
        self.prepared
    }
    /// The slow motion a planted rig asks for.
    pub fn requested_time_dilation(&self) -> Option<f32> {
        self.time_dilation
    }
    pub fn pose(&self) -> CameraPose {
        CameraPose { frame: self.camera, fov_deg: self.fov }
    }

    /// `BehaviourGyroCam::Update`, then the ground constraint and the reduced visibility policy.
    pub fn update(&mut self, inp: &GyroInput) {
        let p = self.p;
        let first_update = !self.prepared;
        let (dt, dt_world) = (inp.dt, inp.dt_world);
        let mut target = inp.car;
        if self.planted && self.first_planted {
            self.truck = Truck::new();
            self.truck.set(0.5, inp.velocity, target.t);
            self.truck.first = false;
            self.first_planted = false;
        }
        let velocity = inp.velocity;
        let speed = velocity.length();
        if p.use_truck || self.planted {
            self.truck.update(target.t, velocity, dt_world, &p.truck);
            target.t = self.truck.position();
        }
        self.lag.update(&p.lag, dt, &mut target);

        let ratio = (speed / p.height_distance_velocity_range).min(1.0);
        if !self.vector_set {
            let flat = rot_flat(velocity);
            let mut v = if flat.length_squared() < 1.2e-7 * 1.2e-7 { target.z() } else { flat.normalize() };
            if p.use_side_vector {
                v = Vec3::Y.cross(v).normalize_or_zero();
            }
            if p.invert_vector {
                v = -v;
            }
            self.vector_from_car = v;
            self.vector_set = true;
        }
        let pitch = p.slow_pitch + ratio * (p.fast_pitch - p.slow_pitch);
        let height = p.slow_height + ratio * (p.fast_height - p.slow_height);
        let distance = p.slow_distance + ratio * (p.fast_distance - p.slow_distance);
        if !self.prepared {
            self.pitch = pitch;
            self.height = height;
            self.distance = distance;
        }
        let k = per_frame(p.height_distance_blend_factor, dt);
        self.pitch += (pitch - self.pitch) * k;
        self.height += (height - self.height) * k;
        self.distance += (distance - self.distance) * k;

        let eye = target.t + self.vector_from_car * self.distance;
        if self.prepared {
            self.transform.t = eye;
        } else {
            self.transform = create_look_at_frame(eye, target.t);
            self.camera = self.transform;
        }
        if p.stick_to_ground {
            self.transform.t.y = self.camera.t.y;
        } else {
            self.transform.t.y += self.height;
        }
        self.camera = self.transform;
        self.looker.track(&p.looker, dt, &mut self.camera, self.fov, target.t);
        self.transform = self.camera;
        self.shake.update(&mut self.camera, &p.shake, &mut self.rng, dt, 1.0);
        self.fov = p.fov;
        self.camera = mult(&rot_x(self.pitch * DEG_TO_RAD), &self.camera);

        self.time_dilation = None;
        self.can_switch_from = true;
        if self.planted {
            self.time_dilation = Some(PLANTED_TIME_DILATION);
            self.can_switch_from = false;
        }
        self.prepared = true;
        self.can_switch_to = true;

        // the ground constraint: the camera sits `height` above the ground below it
        if p.stick_to_ground {
            let start = self.camera.t + Vec3::Y * GROUND_ABOVE;
            let end = start - Vec3::Y * GROUND_BELOW.max(self.height);
            match (inp.ray)(start, end) {
                Some((hit, _)) => self.camera.t.y = hit.y + self.height,
                None => self.failed = true,
            }
        }

        // visibility: the subject must stay in view and unhidden
        let subject = inp.car.t + inp.car.y() * 0.6;
        let hidden = (inp.ray)(self.camera.t, subject).is_some();
        let to = (subject - self.camera.t).normalize_or_zero();
        let off_screen = to.dot(self.camera.z()).clamp(-1.0, 1.0).acos() > self.fov * 0.5 * DEG_TO_RAD;
        self.occluded_for = if hidden { self.occluded_for + dt_world } else { 0.0 };
        self.offscreen_for = if off_screen { self.offscreen_for + dt_world } else { 0.0 };
        if hidden {
            self.can_switch_to = false;
            if first_update || self.occluded_for > OCCLUSION_TIMEOUT {
                self.failed = true;
            }
        }
        if self.offscreen_for > OFFSCREEN_TIMEOUT {
            self.failed = true;
        }
        // about to run into geometry within a second
        let course = if p.use_truck { self.truck.velocity() } else { velocity };
        if course.length_squared() > 1e-4 && (inp.ray)(self.camera.t, self.camera.t + course).is_some() {
            self.can_switch_to = false;
        }
    }
}

// ---- the tumbling moment ----------------------------------------------------------------------------------

/// `MomentTumbling::Parameters::meSubType`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TumbleSubType {
    TruckingSide,
    TruckingFront,
    Follow,
    Lead,
    Side,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum MomentState {
    Searching,
    Preparing,
    Valid,
}

/// What the director tells the moment each frame.
pub struct TumbleInput<'a> {
    pub dt: f32,
    pub dt_world: f32,
    /// The player's car is crashing.
    pub crashing: bool,
    pub car: Frame,
    pub velocity: Vec3,
    pub ray: &'a dyn Fn(Vec3, Vec3) -> Option<(Vec3, Vec3)>,
}

/// What a valid tumbling moment hands the director.
#[derive(Clone, Copy, Debug)]
pub struct TumbleOutput {
    pub pose: CameraPose,
    pub fx: CameraFx,
}

/// `MomentTumbling`.
pub struct Tumbling {
    sub: TumbleSubType,
    bank: GyroBank,
    state: MomentState,
    gyro: Option<GyroCam>,
    try_left: bool,
    use_left: bool,
    use_right: bool,
    blocked: bool,
    seed: u64,
}

impl Tumbling {
    pub fn new(sub: TumbleSubType, seed: u64) -> Self {
        Self { sub, bank: GyroBank::construct(), state: MomentState::Searching, gyro: None, try_left: true, use_left: false, use_right: false, blocked: false, seed }
    }

    pub fn is_valid(&self) -> bool {
        self.state == MomentState::Valid
    }

    /// Whether the moment was just let go because its rig could not be switched to (the selector inhibits such a
    /// moment and un-inhibits the next); reading it clears it.
    pub fn take_blocked(&mut self) -> bool {
        std::mem::take(&mut self.blocked)
    }

    /// `Release`: let the rig go and search again.
    pub fn release(&mut self) {
        self.gyro = None;
        self.state = MomentState::Searching;
    }

    /// The block this subtype adopts (`SetGyroCamParameters`); the trucking-side subtype alternates left and right
    /// between allocations and keeps the side it settled on for the crash.
    fn block(&mut self) -> GyroParams {
        match self.sub {
            TumbleSubType::TruckingSide => {
                if self.use_left {
                    self.bank.side_trucking_left
                } else if self.use_right {
                    self.bank.side_trucking_right
                } else {
                    let left = self.try_left;
                    if left {
                        self.use_left = true;
                    } else {
                        self.use_right = true;
                    }
                    self.try_left = !self.try_left;
                    if left {
                        self.bank.side_trucking_left
                    } else {
                        self.bank.side_trucking_right
                    }
                }
            }
            TumbleSubType::TruckingFront => self.bank.truck_front,
            TumbleSubType::Follow => self.bank.follow,
            TumbleSubType::Lead => self.bank.default,
            TumbleSubType::Side => self.bank.left,
        }
    }

    fn follows_or_leads(&self) -> bool {
        matches!(self.sub, TumbleSubType::Follow | TumbleSubType::Lead)
    }

    /// `MomentTumbling::Update`. `Some` while the moment is valid and its camera is live.
    pub fn update(&mut self, inp: &TumbleInput) -> Option<TumbleOutput> {
        if !inp.crashing {
            // the per-crash latches re-arm between crashes
            self.use_left = false;
            self.use_right = false;
        }
        let moving = inp.velocity.length_squared() > TUMBLE_SPEED_SQ;
        if self.state == MomentState::Searching {
            if !(inp.crashing && moving) {
                return None;
            }
            let block = self.block();
            self.seed = self.seed.wrapping_mul(0x5851_F42D_4C95_7F2D).wrapping_add(1);
            self.gyro = Some(GyroCam::new(block, self.seed));
            self.state = MomentState::Preparing;
        }
        let gyro = self.gyro.as_mut()?;
        gyro.update(&GyroInput { dt: inp.dt, dt_world: inp.dt_world, car: inp.car, velocity: inp.velocity, ray: inp.ray });
        if gyro.has_failed() {
            self.release();
            return None;
        }
        if self.state == MomentState::Preparing {
            if !gyro.can_switch_to_me() {
                return None;
            }
            self.state = MomentState::Valid;
        }
        if !gyro.can_switch_to_me() {
            self.release();
            self.blocked = true;
            return None;
        }
        // the keep condition: still crashing and still moving; once it lapses the moment lets go
        if !(inp.crashing && moving) {
            self.release();
            return None;
        }
        let g = self.gyro.as_ref()?;
        let cars = if self.follows_or_leads() { TUMBLE_CARS_BLUR } else { 0.0 };
        let fx = CameraFx { blur: MotionBlur { active: true, expensive: true, cars, world: 1.0 }, ..CameraFx::default() };
        Some(TumbleOutput { pose: g.pose(), fx })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn flat_ground(from: Vec3, to: Vec3) -> Option<(Vec3, Vec3)> {
        // the ground is the plane y = 0; nothing else
        (from.y > 0.0 && to.y <= 0.0).then(|| (Vec3::new(from.x, 0.0, from.z), Vec3::Y))
    }

    fn inp<'a>(car: Frame, velocity: Vec3, ray: &'a dyn Fn(Vec3, Vec3) -> Option<(Vec3, Vec3)>) -> GyroInput<'a> {
        GyroInput { dt: 1.0 / 30.0, dt_world: 1.0 / 30.0, car, velocity, ray }
    }

    #[test]
    fn the_bank_holds_the_authored_blocks() {
        let b = GyroBank::construct();
        assert_eq!((b.default.slow_distance, b.default.slow_pitch, b.default.fast_distance), (3.5, -4.0, 9.0));
        assert_eq!(b.default.looker.tracking_tolerance, 0.1);
        assert!(b.follow.invert_vector && !b.default.invert_vector);
        assert!(b.side_trucking_left.use_truck && b.side_trucking_left.use_side_vector && !b.side_trucking_left.invert_vector);
        assert!(b.side_trucking_right.invert_vector);
        assert_eq!((b.truck_front.truck.initial_offset, b.truck_front.truck.convergence_secs), (7.5, 2.0));
        assert!(b.left.use_side_vector && !b.left.use_truck);
    }

    #[test]
    fn the_lead_rig_stands_ahead_of_the_car_low_and_looks_back_at_it() {
        let car = Frame::new(Vec3::X, Vec3::Y, Vec3::Z, Vec3::new(0.0, 0.5, 0.0));
        let vel = Vec3::new(0.0, 0.0, 20.0);
        let mut g = GyroCam::new(GyroParams { shake: ShakeParams { xy_shake_deg: 0.0, z_shake_deg: 0.0, xy_wobble_deg: 0.0, wobble_centering: 1.0 }, ..GyroBank::construct().default }, 1);
        for _ in 0..5 {
            g.update(&inp(car, vel, &flat_ground));
        }
        let pose = g.pose();
        assert!(pose.frame.t.z > 3.0, "ahead of the car along its velocity: {:?}", pose.frame.t);
        assert!((pose.frame.t.y - 0.4).abs() < 0.3, "a low camera: {:?}", pose.frame.t);
        assert!(pose.frame.z().z < -0.5, "it looks back at the car: {:?}", pose.frame.z());
        assert_eq!(pose.fov_deg, 60.0);
        assert!(g.can_switch_to_me() && !g.has_failed());
    }

    #[test]
    fn the_follow_block_stands_behind_and_the_side_block_beside() {
        let car = Frame::new(Vec3::X, Vec3::Y, Vec3::Z, Vec3::new(0.0, 0.5, 0.0));
        let vel = Vec3::new(0.0, 0.0, 20.0);
        let bank = GyroBank::construct();
        let mut f = GyroCam::new(bank.follow, 1);
        let mut s = GyroCam::new(bank.left, 1);
        for _ in 0..3 {
            f.update(&inp(car, vel, &flat_ground));
            s.update(&inp(car, vel, &flat_ground));
        }
        assert!(f.pose().frame.t.z < -3.0);
        assert!(s.pose().frame.t.x.abs() > 3.0 && s.pose().frame.t.z.abs() < 3.0);
    }

    #[test]
    fn a_camera_with_no_ground_fails() {
        let car = Frame::new(Vec3::X, Vec3::Y, Vec3::Z, Vec3::new(0.0, 0.5, 0.0));
        let mut g = GyroCam::new(GyroBank::construct().default, 1);
        g.update(&inp(car, Vec3::new(0.0, 0.0, 20.0), &|_, _| None));
        assert!(g.has_failed());
    }

    #[test]
    fn a_hidden_car_cannot_be_switched_to() {
        let car = Frame::new(Vec3::X, Vec3::Y, Vec3::Z, Vec3::new(0.0, 0.5, 0.0));
        let ray = |a: Vec3, b: Vec3| {
            // a wall across z = 2 hides the car from a camera ahead of it
            if (a.z - 2.0) * (b.z - 2.0) < 0.0 && a.y > 0.3 {
                Some((Vec3::new(0.0, 0.0, 2.0), Vec3::Z))
            } else {
                flat_ground(a, b)
            }
        };
        let mut g = GyroCam::new(GyroBank::construct().default, 1);
        g.update(&inp(car, Vec3::new(0.0, 0.0, 20.0), &ray));
        assert!(!g.can_switch_to_me() || g.has_failed());
    }

    #[test]
    fn the_position_lag_trails_a_moving_target() {
        let mut lag = PositionLag::new();
        let p = LagParams::default();
        let mut t = Frame::new(Vec3::X, Vec3::Y, Vec3::Z, Vec3::ZERO);
        lag.update(&p, 1.0 / 30.0, &mut t);
        assert_eq!(t.t, Vec3::ZERO, "the first frame is the target itself");
        let mut moved = Frame::new(Vec3::X, Vec3::Y, Vec3::Z, Vec3::new(0.0, 0.0, 1.0));
        lag.update(&p, 1.0 / 30.0, &mut moved);
        assert!(moved.t.z < 1.0 && moved.t.z > 0.0, "the lagged position sits between: {}", moved.t.z);
    }

    #[test]
    fn the_looker_snaps_on_the_first_frame_then_turns_gradually() {
        let mut l = Looker::new();
        let p = LookerParams::default();
        let mut cam = Frame::new(Vec3::X, Vec3::Y, Vec3::Z, Vec3::new(0.0, 0.0, -5.0));
        l.track(&p, 1.0 / 30.0, &mut cam, 60.0, Vec3::new(5.0, 0.0, 0.0));
        assert!(cam.z().x > 0.6, "snapped to the target: {:?}", cam.z());
        let before = cam.z();
        l.track(&p, 1.0 / 30.0, &mut cam, 60.0, Vec3::new(-5.0, 0.0, -5.0));
        assert!(cam.z().dot(before) > 0.99, "one step turns it only a little");
    }

    #[test]
    fn the_tumbling_moment_needs_a_moving_crash_and_asks_for_the_tumble_blur() {
        let car = Frame::new(Vec3::X, Vec3::Y, Vec3::Z, Vec3::new(0.0, 0.5, 0.0));
        let vel = Vec3::new(0.0, 0.0, 20.0);
        let ground = |a: Vec3, b: Vec3| flat_ground(a, b);
        let mut m = Tumbling::new(TumbleSubType::Lead, 7);
        let mk = |crashing: bool, v: Vec3| TumbleInput { dt: 1.0 / 30.0, dt_world: 1.0 / 30.0, crashing, car, velocity: v, ray: &ground };
        assert!(m.update(&mk(false, vel)).is_none(), "no crash, no tumble");
        assert!(m.update(&mk(true, Vec3::new(0.0, 0.0, 5.0))).is_none(), "too slow");
        let out = (0..4).find_map(|_| m.update(&mk(true, vel))).expect("a valid tumble");
        assert!(m.is_valid());
        assert_eq!((out.fx.blur.cars, out.fx.blur.world), (0.25, 1.0));
        assert!(out.fx.blur.active && out.fx.blur.expensive);
        // the keep condition lapses: the moment lets go
        assert!(m.update(&mk(true, Vec3::new(0.0, 0.0, 5.0))).is_none());
        assert!(!m.is_valid());
        // the side subtypes do not blur the car
        let mut s = Tumbling::new(TumbleSubType::Side, 7);
        let out = (0..4).find_map(|_| s.update(&mk(true, vel))).unwrap();
        assert_eq!(out.fx.blur.cars, 0.0);
    }

    #[test]
    fn the_trucking_side_subtype_alternates_sides_between_crashes() {
        let mut m = Tumbling::new(TumbleSubType::TruckingSide, 1);
        let first = m.block();
        assert!(!first.invert_vector, "the first allocation takes the left block");
        assert_eq!(m.block(), first, "the side is latched for the crash");
        m.use_left = false;
        m.use_right = false;
        assert!(m.block().invert_vector, "the next crash takes the right one");
    }
}
