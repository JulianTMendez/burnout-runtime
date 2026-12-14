//! Drift behaviour: the steering model, the handbrake latch, the drift state machine
//! (entry, exit guards), the drift scale, the yaw torque, the lateral "power slide" force,
//! speed maintenance and drift damping.
//!
//! Behaviour follows the game's own drift code as documented in the decomp reference
//! (function descriptions, thresholds and the record-to-lane field mapping); the code here is
//! independent. Coordinates match the simulation: x = left, y = up, z = forward, right-handed,
//! so positive yaw is a left turn, positive steering input is a right turn, and a positive
//! drift angle means the velocity points to the left of the car's nose.
//!
//! UNVERIFIED against the running original: the port is faithful to the documented logic, but
//! nothing has been measured. Not implemented: collision-driven exits (guard 5, VehiclePhysics.cpp:3679),
//! the world-collision entry gate (`mi8NumWorldCollisions`, :3441), AI forced drifts and the held-drift
//! flag (`mbForceDrift`), the DoMaintainSpeed/DoApplyTorque drift flags, surface grip.
//! Parameter fields that the shipped physics never reads (checked against VehicleAttribs.cpp and
//! VehiclePhysics.cpp): `GripFromSteering` (drift 0x60), `GripFromBrake` (0x68),
//! `TimeForNaturalDrift` (0x18), and the four unnamed drift offsets 0x40/0x5C/0x64/0x70.
//! Inertia: this module holds no inertia. Torque goes into `Motion::torque`; the host turns it into
//! angular velocity with the body's world inverse inertia (`body::box_inverse_inertia`, which
//! matches SimpleVehiclePhysics::SwitchAttribs phase 2, BrnSimpleVehiclePhysics.cpp:990-992).

use glam::Vec3;

pub const MPS_TO_MPH: f32 = 2.236_936_3;
const DEG_TO_RAD: f32 = 0.017_453_292;
const RAD_TO_DEG: f32 = 57.295_78;
/// Steering values below this are treated as zero (the game's "steer epsilon").
const STEER_EPSILON: f32 = 1e-4;

/// Drift parameters, in the game's authored units (speeds mph, angles degrees).
/// See `bp_vehicle::DriftHandling` for the source field of each member.
#[derive(Debug, Clone)]
pub struct DriftParams {
    pub min_speed_for_drift: f32,
    pub steering_drift_scale_factor: f32,
    pub counter_steering_drift_scale_factor: f32,
    pub base_counter_steering_drift_scale_factor: f32,
    pub braking_drift_scale_factor: f32,
    pub gas_drift_scale_factor: f32,
    pub time_to_cap_scale: f32,
    pub capped_scale: f32,
    pub drift_torque_fall_off: f32,
    pub side_force_scale_cutoff: f32,
    pub side_force_angle_cutoff: f32,
    pub side_force_speed_cutoff: f32,
    pub side_force_peak_angle: f32,
    pub side_force_magnitude: f32,
    pub natural_drift_decay: f32,
    pub natural_yaw_torque: f32,
    pub natural_yaw_torque_cutoff_angle: f32,
    pub drift_sideways_damping: f32,
    pub drift_angular_damping: f32,
    pub max_drift_angle: f32,
    pub counter_steer_torque_scale: f32,
    pub initial_drift_push_time: f32,
    pub max_power_slide_factor: f32,
    pub yaw_torque_curve: [f32; 3],
    pub torque_kick_from_gas_let_off: f32,
    // base record
    pub max_speed: f32,
    pub low_speed_driving_speed: f32,
    pub high_speed_angular_damping: f32,
    // steering record
    pub time_for_lock: f32,
    pub straight_reaction_bias: f32,
    pub steer_min_angle: f32,
    pub steer_max_angle: f32,
}

impl DriftParams {
    /// CARBB1GT-like values (for tests): the reference car's decoded records.
    pub fn placeholder() -> Self {
        DriftParams {
            min_speed_for_drift: 40.0,
            steering_drift_scale_factor: 0.3,
            counter_steering_drift_scale_factor: 2.5,
            base_counter_steering_drift_scale_factor: 0.45,
            braking_drift_scale_factor: 0.6,
            gas_drift_scale_factor: 0.1,
            time_to_cap_scale: 0.85,
            capped_scale: 0.75,
            drift_torque_fall_off: 0.1,
            side_force_scale_cutoff: 0.1,
            side_force_angle_cutoff: 45.0,
            side_force_speed_cutoff: 100.0,
            side_force_peak_angle: 22.5,
            side_force_magnitude: 20.0,
            natural_drift_decay: 0.4,
            natural_yaw_torque: 11000.0,
            natural_yaw_torque_cutoff_angle: 11.25,
            drift_sideways_damping: 0.02,
            drift_angular_damping: 0.1,
            max_drift_angle: 90.0,
            counter_steer_torque_scale: 0.45,
            initial_drift_push_time: 3.0,
            max_power_slide_factor: 6.0,
            yaw_torque_curve: [12_500.0, 25_000.0, 37_500.0],
            torque_kick_from_gas_let_off: 5000.0,
            max_speed: 170.0,
            low_speed_driving_speed: 50.0,
            high_speed_angular_damping: 1.0,
            time_for_lock: 0.45,
            straight_reaction_bias: 2.0,
            steer_min_angle: 1.2,
            steer_max_angle: 12.0,
        }
    }

    fn yaw_torque_at(&self, t: f32) -> f32 {
        // quadratic Bezier (de Casteljau) through A (t = 0) and C (t = 1), control point B
        let [a, b, c] = self.yaw_torque_curve;
        let ab = a + (b - a) * t;
        let bc = b + (c - b) * t;
        ab + (bc - ab) * t
    }
}

/// Which way the drift was entered (the sign of the steering at entry). `FacingLeft` is entered
/// with positive (right) steering input, as in the game's state numbering.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum DriftDir {
    #[default]
    None,
    FacingLeft,
    FacingRight,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct DriftControls {
    pub gas: f32,
    pub brake: f32,
    /// -1 (left) .. +1 (right)
    pub steering: f32,
    pub handbrake: f32,
}

/// `VehiclePhysics::UpdateHandBrake` (VehiclePhysics.cpp:3180, `@0x825CFA10`): the handbrake latch with its
/// two timers. Every car runs it, drifting or not (the console runs it unconditionally every step), so
/// `car::Car` owns one for cars without drift parameters and `DriftState` owns one for drifting cars.
#[derive(Debug, Clone, Copy)]
pub struct HandbrakeLatch {
    /// `mbHandBrake` (+0x1358): the latch is engaged, and the handbrake lock applies.
    pub engaged: bool,
    /// TimeHandbrakeHasBeenOn (+0x1080 .z), capped at `HANDBRAKE_TIME_CAP`.
    pub time_on: f32,
    /// TimeSinceLastHandBrake (+0x1080 .w), capped at `HANDBRAKE_TIME_CAP`.
    pub time_since: f32,
}

/// unk_82FB9080 <- flt_82005D9C (10000.0): the cap on both handbrake timers.
pub const HANDBRAKE_TIME_CAP: f32 = 10_000.0;
/// unk_82FB8B00 <- flt_8209D720 (0.275 s): a held handbrake releases after this long unless drifting.
pub const HANDBRAKE_ONTIME_RELEASE: f32 = 0.275;

impl HandbrakeLatch {
    /// The reset state: released, and the last release a very long time ago (TimeSinceLastHandBrake = 10000).
    pub fn new() -> Self {
        HandbrakeLatch { engaged: false, time_on: 0.0, time_since: HANDBRAKE_TIME_CAP }
    }

    /// One step of `UpdateHandBrake`. `input` is `mfHandBrake` (0..1), `speed_mph` is `mfSpeedMPH`, and
    /// `drifting` is `mu8DriftState != eDriftState_None`.
    ///
    /// Engaged: the on-time advances; under 0.1 input the handbrake releases when drifting, when the
    /// on-time exceeds 0.275 s, or when the car has stopped (|mph| not above FLT_EPSILON). Released: under
    /// 0.1 input (inclusive) the time since release advances; above 0.1 the latch engages and the on-time
    /// restarts from zero.
    pub fn update(&mut self, dt: f32, input: f32, speed_mph: f32, drifting: bool) {
        if self.engaged {
            self.time_on = (self.time_on + dt).min(HANDBRAKE_TIME_CAP);
            if input < 0.1 {
                let by_drift = drifting;
                let by_on_time = self.time_on > HANDBRAKE_ONTIME_RELEASE;
                // VehiclePhysics.cpp:3196-3207: `!(|mph| > FLT_EPSILON)`, so a NaN speed also releases.
                let by_stopped = !(speed_mph.abs() > f32::EPSILON);
                if by_drift || by_on_time || by_stopped {
                    self.engaged = false;
                    self.time_on = 0.0;
                    self.time_since = 0.0;
                }
            }
        } else if input <= 0.1 {
            self.time_since = (self.time_since + dt).min(HANDBRAKE_TIME_CAP);
        } else {
            self.engaged = true;
            self.time_on = 0.0;
        }
    }
}

impl Default for HandbrakeLatch {
    fn default() -> Self {
        Self::new()
    }
}

#[derive(Debug, Clone)]
pub struct DriftState {
    pub dir: DriftDir,
    /// Signed drift scale in [-1, 1].
    pub drift_scale: f32,
    pub maintained_speed: f32,
    /// Seconds spent drifting; counts down (goes negative) while not drifting.
    pub time_drifting: f32,
    pub time_static_friction: f32,
    /// The handbrake latch (`mbHandBrake`, +0x1358) and its two timers (`UpdateHandBrake`), kept as fields
    /// that `handbrake_latch` / `update_handbrake` read and write as a `HandbrakeLatch`.
    pub handbrake: bool,
    pub time_handbrake_on: f32,
    pub time_since_handbrake: f32,
    /// Steering register: wheel angle (rad, positive = left), normalised steering (+ = right),
    /// the unclamped integrator, and the gas-let-off latch.
    pub steer_angle: f32,
    pub steering: f32,
    pub prev_steering: f32,
    pub gas_let_off: f32,
    /// Current maximum steering angle in degrees.
    pub max_steer_deg: f32,
    pub lat_force_latch: f32,
    pub push_time: f32,
    pub current_drift_angle: f32,
    pub side_force_mag: f32,
    pub counter_steer_side_mag: f32,
    pub prop_along_z: f32,
    pub prop_along_vel: f32,
    pub time_without_traction: f32,
}

impl DriftState {
    pub fn new(p: &DriftParams) -> Self {
        DriftState {
            dir: DriftDir::None,
            drift_scale: 0.0,
            maintained_speed: 0.0,
            time_drifting: 0.0,
            time_static_friction: 0.0,
            handbrake: false,
            time_handbrake_on: 0.0,
            time_since_handbrake: HANDBRAKE_TIME_CAP,
            steer_angle: 0.0,
            steering: 0.0,
            prev_steering: 0.0,
            gas_let_off: 0.0,
            max_steer_deg: p.steer_max_angle,
            lat_force_latch: 1.0,
            push_time: 0.0,
            current_drift_angle: 0.0,
            side_force_mag: 0.0,
            counter_steer_side_mag: 0.0,
            prop_along_z: -0.1,
            prop_along_vel: 1.0,
            time_without_traction: 0.0,
        }
    }

    pub fn is_drifting(&self) -> bool {
        self.dir != DriftDir::None
    }
}

/// What the drift code needs to know about the car this step.
#[derive(Debug, Clone, Copy)]
pub struct DriftContext {
    pub dt: f32,
    /// DrivingMass (base record 0x104). The side force is `unscaled * mass * side_force_magnitude`
    /// (VehiclePhysics.cpp:4058-4060, mBaseAttribs.mvMass.x). Must match the body mass.
    pub mass: f32,
    pub fwd: Vec3,
    pub up: Vec3,
    /// The car's x axis (points to the driver's left).
    pub left: Vec3,
    pub all_wheels_traction: bool,
    pub any_wheel_on_ground: bool,
    /// Ground normal under the car (world up if unknown).
    pub ground_normal: Vec3,
    pub rear_both_broken: bool,
    pub all_broken: bool,
    pub all_adhesive: bool,
}

/// The car's motion, edited in place by the drift code (velocities directly, forces and torques
/// as accumulators added to the step's totals).
#[derive(Debug, Clone, Copy)]
pub struct Motion {
    pub lin_vel: Vec3,
    pub ang_vel: Vec3,
    pub force: Vec3,
    pub torque: Vec3,
}

fn signed_drift_angle_deg(fwd: Vec3, vel: Vec3, up: Vec3) -> f32 {
    let vdir = vel.normalize_or_zero();
    let f = fwd.normalize_or_zero();
    let cos = f.dot(vdir).clamp(-1.0, 1.0);
    let mut a = cos.acos();
    if f.cross(vdir).dot(up) < 0.0 {
        a = std::f32::consts::TAU - a;
    }
    let mut deg = a * RAD_TO_DEG;
    if deg > 180.0 {
        deg -= 360.0;
    }
    deg
}

impl DriftState {
    /// The game's handbrake latch with its release timers (input 0..1). Drifting releases it at once.
    pub fn update_handbrake(&mut self, dt: f32, input: f32, speed_mph: f32) {
        let drifting = self.is_drifting();
        let mut latch = self.handbrake_latch();
        latch.update(dt, input, speed_mph, drifting);
        self.handbrake = latch.engaged;
        self.time_handbrake_on = latch.time_on;
        self.time_since_handbrake = latch.time_since;
    }

    /// The handbrake latch of this drift state as a `HandbrakeLatch` value.
    pub fn handbrake_latch(&self) -> HandbrakeLatch {
        HandbrakeLatch { engaged: self.handbrake, time_on: self.time_handbrake_on, time_since: self.time_since_handbrake }
    }

    /// While drifting, remap the player's steering (asymmetric: helps hold the drift on throttle).
    pub fn modify_controls(&self, p: &DriftParams, c: DriftControls) -> DriftControls {
        if !self.is_drifting() {
            return c;
        }
        let sign = if self.dir == DriftDir::FacingLeft { 1.0 } else { -1.0 };
        let (wz, ww) = (p.time_to_cap_scale, p.capped_scale);
        let s = sign * c.steering;
        let wgas = ww * c.gas;
        let mapped = sign * ((1.0 - ww * c.gas * c.gas) * s.max(0.0) + (wz + wgas) * s.min(0.0) + wgas);
        DriftControls { steering: mapped, ..c }
    }

    /// Steering wheel angle target while drifting: countersteer toward the velocity, scaled by the
    /// drift angle and steering magnitude, capped at the authored maximum angle.
    fn max_steering_angle_during_drift(&self, p: &DriftParams, ctx: &DriftContext, vel: Vec3) -> f32 {
        let vdir = vel.normalize_or_zero();
        let angle = ctx.fwd.dot(vdir).clamp(-1.0, 1.0).acos();
        let r = (angle * self.steering.abs() * 1.5).min(p.steer_max_angle * DEG_TO_RAD);
        if vdir.dot(ctx.left) < 0.0 { -r } else { r }
    }

    /// Per-frame steering: rate-limited pad model with a speed-dependent maximum angle.
    pub fn update_steering(&mut self, p: &DriftParams, ctx: &DriftContext, motion: &Motion, input: f32, gas: f32, speed_mph: f32) {
        let dt = ctx.dt;
        let max_angle_deg = p.steer_max_angle;
        let max_angle_rad = max_angle_deg * DEG_TO_RAD;
        self.prev_steering = self.steering;
        let eff = if -5.0 > speed_mph && self.handbrake { speed_mph } else { speed_mph.abs() * (gas * 0.1 + 0.9) };
        let drift_max_rad = self.max_steering_angle_during_drift(p, ctx, motion.lin_vel);
        let side_speed = motion.lin_vel.dot(ctx.left);
        let cur_rad = self.max_steer_deg * DEG_TO_RAD;
        let drift_scale = if self.is_drifting() { p.initial_drift_push_time } else { 1.0 };
        let half_deg = 0.5 * DEG_TO_RAD;

        let max_deg = if ctx.rear_both_broken && drift_max_rad.abs() > cur_rad.abs() && 0.0 > side_speed * input {
            (cur_rad + half_deg).min(drift_max_rad.abs()) * RAD_TO_DEG
        } else if cur_rad.abs() > max_angle_rad.abs() {
            (cur_rad - half_deg) * RAD_TO_DEG
        } else if 30.0 > eff {
            max_angle_deg
        } else {
            // smooth falloff between full lock at 30 mph and the minimum angle at top speed
            let ms = p.max_speed as f64;
            let t1 = (1.0 / (ms + 1.0)).powf(0.1);
            let inner = ((eff - 30.0) * (p.max_speed / (p.max_speed - 30.0)) + 1.0) as f64;
            let t2 = (1.0 / inner).powf(0.1);
            let frac = (((t2 - t1) / (1.0 - t1)) as f32).clamp(0.0, 1.0);
            (max_angle_deg - p.steer_min_angle) * frac + p.steer_min_angle
        };
        self.max_steer_deg = max_deg;

        let reaction = 1.0 / p.time_for_lock;
        let deficit = max_deg - self.steer_angle.abs() * RAD_TO_DEG;
        let expo = (deficit / max_deg).exp();
        let mut step = reaction * dt * drift_scale * expo * max_deg;
        step = step.clamp(-p.steer_min_angle, p.steer_min_angle) / max_deg;
        if !self.is_drifting() {
            let prev = self.prev_steering;
            let returning = if prev > 0.0 { prev > input } else { input > prev };
            if returning {
                step *= p.straight_reaction_bias;
            }
        }
        // `prev_steering` doubles as the unclamped integrator, as in the game
        let delta = (input - self.prev_steering).clamp(-step, step);
        self.prev_steering += delta;
        self.steering = self.prev_steering.clamp(-1.0, 1.0);
        self.steer_angle = self.steering * -(1.5 * max_deg * DEG_TO_RAD);
    }

    fn enter_drift(&mut self, controls: &DriftControls, speed: f32, push_time: f32) {
        self.dir = if controls.steering > 0.0 { DriftDir::FacingLeft } else { DriftDir::FacingRight };
        self.maintained_speed = speed;
        self.drift_scale = 0.0;
        self.time_drifting = 0.0;
        self.prop_along_z = -0.1;
        self.prop_along_vel = 1.0;
        self.push_time = push_time;
        self.gas_let_off = 0.0;
        self.current_drift_angle = 0.0;
        self.side_force_mag = 0.0;
        self.counter_steer_side_mag = 0.0;
    }

    fn exit_drift(&mut self) {
        self.dir = DriftDir::None;
        self.drift_scale = 0.0;
        self.time_drifting = 0.0;
        self.lat_force_latch = 1.0;
        self.current_drift_angle = 0.0;
        self.side_force_mag = 0.0;
        self.counter_steer_side_mag = 0.0;
    }

    fn check_for_entering_drift(&mut self, p: &DriftParams, ctx: &DriftContext, motion: &Motion, c: &DriftControls, abs_steering: f32, speed_mps: f32, speed_mph: f32) {
        if self.is_drifting() || self.handbrake || !ctx.all_wheels_traction {
            return;
        }
        if !(speed_mph > p.min_speed_for_drift) {
            return;
        }
        if !(self.time_since_handbrake > 2.0) {
            return;
        }
        if c.brake > 0.1 && abs_steering > 0.1 {
            // snap the steering register to the live input and enter
            self.steering = c.steering;
            self.prev_steering = c.steering;
            self.steer_angle = self.steering * -self.max_steer_deg * 1.5 * DEG_TO_RAD;
            self.enter_drift(c, speed_mps, p.initial_drift_push_time);
            return;
        }
        // natural drift: all four tyres already past their adhesive limit
        if !ctx.all_broken {
            return;
        }
        let yaw_speed = motion.ang_vel.dot(ctx.up).abs();
        let cos_slip = (motion.lin_vel / speed_mps).dot(ctx.fwd);
        if !(cos_slip > 0.76) || cos_slip >= 0.985 || yaw_speed >= 2.0 {
            return;
        }
        self.enter_drift(c, speed_mps, 0.0);
    }

    fn update_drift_state(&mut self, p: &DriftParams, ctx: &DriftContext, motion: &Motion, c: &DriftControls, abs_steering: f32, speed_mps: f32, speed_mph: f32) {
        self.check_for_entering_drift(p, ctx, motion, c, abs_steering, speed_mps, speed_mph);
        if !self.is_drifting() {
            return;
        }
        if self.time_handbrake_on > 0.15 {
            return self.exit_drift();
        }
        if self.handbrake && 0.5 > self.time_since_handbrake {
            return self.exit_drift();
        }
        self.time_static_friction = if ctx.all_adhesive { self.time_static_friction + ctx.dt } else { 0.0 };
        if self.time_drifting > 1.0 && self.time_static_friction > 0.0625 {
            return self.exit_drift();
        }
        if p.min_speed_for_drift > speed_mps * MPS_TO_MPH {
            return self.exit_drift();
        }
        if self.time_without_traction > 1.0 {
            return self.exit_drift();
        }
        if !ctx.any_wheel_on_ground {
            return self.exit_drift();
        }
        if 10.0 > speed_mph {
            return self.exit_drift();
        }
        // steering crossed centre for the latched direction, once the drift has settled for half a second
        let slip = (motion.lin_vel / speed_mps).dot(ctx.left);
        if !(self.time_drifting > 0.5) {
            return;
        }
        let steer = c.steering;
        match self.dir {
            DriftDir::FacingRight if slip >= -0.01 && steer >= -0.005 => self.exit_drift(),
            DriftDir::FacingLeft if slip <= 0.01 && steer <= 0.005 => self.exit_drift(),
            _ => {}
        }
    }

    fn apply_natural_drift_forces(&mut self, p: &DriftParams, ctx: &DriftContext, motion: &mut Motion, drift_angle: f32, factor: f32, brake: f32) {
        if drift_angle.abs() > p.natural_yaw_torque_cutoff_angle {
            let decay = p.natural_drift_decay * factor * ctx.dt;
            if self.drift_scale > 0.0 {
                self.drift_scale -= decay.min(self.drift_scale);
            } else {
                self.drift_scale += decay.min(-self.drift_scale);
            }
        }
        let mag = p.natural_yaw_torque * brake;
        let signed = if self.dir == DriftDir::FacingLeft { -mag } else { mag };
        motion.torque += ctx.up * signed;
    }

    fn update_drift_scale(&mut self, p: &DriftParams, ctx: &DriftContext, motion: &mut Motion, c: &DriftControls, abs_steering: f32, speed_mph: f32) {
        let dt = ctx.dt;
        let old = self.drift_scale;
        let counter_steering = old * c.steering < 0.0;
        let angle = signed_drift_angle_deg(ctx.fwd, motion.lin_vel, ctx.up);
        if !(speed_mph > p.min_speed_for_drift) {
            self.apply_natural_drift_forces(p, ctx, motion, angle, 1.0, c.brake);
            return;
        }
        if abs_steering > 0.1 {
            let steering = self.steering;
            if counter_steering {
                let ratio = (angle / 90.0).clamp(-1.0, 1.0).abs();
                let delta = (steering * p.counter_steering_drift_scale_factor)
                    * (p.base_counter_steering_drift_scale_factor + ratio * ratio)
                    * steering
                    * steering
                    + steering * c.brake * p.braking_drift_scale_factor;
                self.drift_scale = old + delta * dt;
            } else {
                let mut delta = steering * p.steering_drift_scale_factor
                    + steering * c.gas * p.gas_drift_scale_factor
                    + steering * c.brake * p.braking_drift_scale_factor;
                delta *= dt;
                let sign = if delta > 0.0 {
                    1.0
                } else if delta < 0.0 {
                    -1.0
                } else {
                    0.0
                };
                let mag = (delta.abs() + old * sign).min(steering.abs()).max(0.0);
                self.drift_scale = mag * sign;
            }
        } else {
            self.apply_natural_drift_forces(p, ctx, motion, angle, 1.0, c.brake);
        }
        let factor = (1.0 - c.gas).min(1.0 - c.brake);
        self.apply_natural_drift_forces(p, ctx, motion, angle, factor, c.brake);
    }

    fn apply_drift_yaw(&mut self, p: &DriftParams, ctx: &DriftContext, motion: &mut Motion, c: &DriftControls, abs_steering: f32, abs_scale_snapshot: f32) {
        let angle = signed_drift_angle_deg(ctx.fwd, motion.lin_vel, ctx.up);
        self.gas_let_off = self.gas_let_off.max(1.0 - c.gas);
        let scale = self.drift_scale;
        let abs_scale = scale.abs();
        if !(abs_scale > STEER_EPSILON) {
            return;
        }
        let mut torque = 0.0;
        if p.max_drift_angle > angle.abs() {
            torque = p.yaw_torque_at(abs_scale);
            if 0.1 > abs_steering {
                if scale > 0.0 {
                    torque = -torque;
                }
                if p.drift_torque_fall_off > abs_scale_snapshot {
                    torque *= (abs_scale_snapshot / p.drift_torque_fall_off).sqrt();
                }
            } else {
                torque *= -self.steering * self.steering.abs();
                if scale * self.steering < 0.0 {
                    torque *= p.counter_steer_torque_scale;
                }
            }
        }
        let kick = p.torque_kick_from_gas_let_off * c.gas * self.gas_let_off * -self.steering * (1.0 - c.gas);
        motion.torque += ctx.up * (torque + kick);
    }

    fn apply_drift_lat_force(&mut self, p: &DriftParams, ctx: &DriftContext, motion: &mut Motion, c: &DriftControls, abs_scale: f32, speed_mph: f32) {
        let vdir = motion.lin_vel.normalize_or_zero();
        let angle = ctx.fwd.dot(vdir).clamp(-1.0, 1.0).acos() * RAD_TO_DEG;
        self.current_drift_angle = angle;

        let mut side_factor = 0.0;
        if motion.lin_vel.abs().max_element() > STEER_EPSILON {
            let scale_ratio = abs_scale.min(p.side_force_scale_cutoff) / p.side_force_scale_cutoff;
            let range = p.side_force_angle_cutoff - p.side_force_peak_angle;
            let past = range.min((angle.abs() - p.side_force_peak_angle).max(0.0));
            side_factor = scale_ratio * (1.0 - past / range);
        }
        let speed_ratio = if p.side_force_speed_cutoff > p.min_speed_for_drift {
            let clamped = speed_mph.clamp(p.min_speed_for_drift, p.side_force_speed_cutoff);
            ((clamped - p.min_speed_for_drift) / (p.side_force_speed_cutoff - p.min_speed_for_drift)).clamp(0.0, 1.0)
        } else {
            1.0
        };
        let yaw = motion.ang_vel.dot(ctx.up);
        if c.steering * yaw > 0.0 {
            let yaw_factor = (yaw.abs() * 0.5).clamp(0.0, 1.0);
            let target = p.max_power_slide_factor * self.drift_scale.abs() * yaw_factor;
            self.counter_steer_side_mag = self.counter_steer_side_mag.max(target);
        }
        self.counter_steer_side_mag = (self.counter_steer_side_mag - ctx.dt * 2.0).max(0.0);

        let unscaled = (side_factor * speed_ratio * self.lat_force_latch * (1.0 + self.counter_steer_side_mag)).min(5.0);
        let mag = unscaled * ctx.mass * p.side_force_magnitude;
        self.side_force_mag = mag;
        let signed = if self.dir == DriftDir::FacingLeft { mag } else { -mag };
        let mut f = ctx.left * signed;
        f -= ctx.ground_normal * ctx.ground_normal.dot(f);
        motion.force += f;
    }

    fn maintain_drift_speed(&mut self, ctx: &DriftContext, motion: &mut Motion, c: &DriftControls, speed_mps: f32) {
        let maintain = !(speed_mps > self.maintained_speed) && ctx.all_wheels_traction && !(c.gas < 0.3) && !self.handbrake && ctx.any_wheel_on_ground;
        if !maintain {
            self.maintained_speed = speed_mps;
            return;
        }
        let deficit = self.maintained_speed - speed_mps;
        let vel_dir = if speed_mps.abs() > f32::EPSILON { motion.lin_vel / speed_mps } else { Vec3::ZERO };
        let dir = ctx.fwd * self.prop_along_z + vel_dir * self.prop_along_vel;
        let tangent = dir - ctx.ground_normal * ctx.ground_normal.dot(dir);
        // impulse = tangent * deficit * mass, i.e. a velocity change of tangent * deficit
        motion.lin_vel += tangent * deficit;
    }

    /// Run the drift system for one step. `speed_mph` is the signed forward speed in mph.
    pub fn update_drift(&mut self, p: &DriftParams, ctx: &DriftContext, motion: &mut Motion, c: &DriftControls, speed_mph: f32) {
        let dt = ctx.dt;
        let abs_steering = self.steering.abs();
        let abs_scale = self.drift_scale.abs();
        let speed_mps = motion.lin_vel.length();

        // air time bookkeeping used by the exit guards
        if ctx.all_wheels_traction {
            self.time_without_traction = 0.0;
        } else {
            self.time_without_traction += dt;
        }

        self.update_drift_state(p, ctx, motion, c, abs_steering, speed_mps, speed_mph);

        if self.is_drifting() {
            self.time_drifting += dt;
            let exp = 60.0 * dt;
            let ang_damp = p.drift_angular_damping.powf(exp);
            let yaw = ctx.up.dot(motion.ang_vel);
            motion.ang_vel -= ctx.up * (yaw * ang_damp);
            let side_damp = p.drift_sideways_damping.powf(exp);
            let side = ctx.left.dot(motion.lin_vel);
            motion.lin_vel -= ctx.left * (side * side_damp);
            if ctx.all_wheels_traction {
                // ApplyDriftForces: speed maintenance, drift scale, yaw, then the side force
                self.maintain_drift_speed(ctx, motion, c, speed_mps);
                self.update_drift_scale(p, ctx, motion, c, abs_steering, speed_mph);
                self.apply_drift_yaw(p, ctx, motion, c, abs_steering, abs_scale);
                // C++ UpdateDrift (VehiclePhysics.cpp:4148) takes |DriftScale| BEFORE UpdateDriftState and
                // passes that snapshot down ApplyDriftForces (:4191) to ApplyDriftLatForce (:4115), not the
                // scale the drift-scale step just wrote. abs_scale is that snapshot.
                if ctx.all_wheels_traction && ctx.any_wheel_on_ground && !self.handbrake {
                    self.apply_drift_lat_force(p, ctx, motion, c, abs_scale, speed_mph);
                }
            }
        } else {
            self.time_drifting -= dt;
            // above the low-speed threshold, damp yaw more the faster the car goes
            if speed_mph > p.low_speed_driving_speed && !self.handbrake {
                let f = ((speed_mph - p.low_speed_driving_speed) / (p.max_speed - p.low_speed_driving_speed)).min(1.0);
                let yaw = ctx.up.dot(motion.ang_vel);
                motion.ang_vel -= ctx.up * (yaw * p.high_speed_angular_damping * f);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ctx(dt: f32) -> DriftContext {
        DriftContext {
            dt,
            mass: 1360.0,
            fwd: Vec3::Z,
            up: Vec3::Y,
            left: Vec3::X,
            all_wheels_traction: true,
            any_wheel_on_ground: true,
            ground_normal: Vec3::Y,
            rear_both_broken: false,
            all_broken: false,
            all_adhesive: true,
        }
    }

    fn motion(speed: f32) -> Motion {
        Motion { lin_vel: Vec3::new(0.0, 0.0, speed), ang_vel: Vec3::ZERO, force: Vec3::ZERO, torque: Vec3::ZERO }
    }

    #[test]
    fn yaw_curve_is_a_bezier() {
        let p = DriftParams::placeholder();
        assert!((p.yaw_torque_at(0.0) - 12_500.0).abs() < 1e-3);
        assert!((p.yaw_torque_at(1.0) - 37_500.0).abs() < 1e-3);
        assert!((p.yaw_torque_at(0.5) - 25_000.0).abs() < 1e-3);
    }

    #[test]
    fn steering_angle_shrinks_with_speed_and_is_rate_limited() {
        let p = DriftParams::placeholder();
        let mut slow = DriftState::new(&p);
        let mut fast = DriftState::new(&p);
        let c = ctx(1.0 / 60.0);
        for _ in 0..120 {
            slow.update_steering(&p, &c, &motion(5.0), 1.0, 0.0, 5.0 * MPS_TO_MPH);
            fast.update_steering(&p, &c, &motion(70.0), 1.0, 0.0, 70.0 * MPS_TO_MPH);
        }
        // full right: negative wheel angle (positive = left), magnitude 1.5 x max angle
        assert!(slow.steer_angle < 0.0 && fast.steer_angle < 0.0);
        assert!(slow.steer_angle.abs() > fast.steer_angle.abs() * 2.0, "{} vs {}", slow.steer_angle, fast.steer_angle);
        assert!((slow.max_steer_deg - 12.0).abs() < 1e-3);
        assert!(fast.max_steer_deg < 6.0);
        // rate limited: one frame from centre cannot reach full lock
        let mut s = DriftState::new(&p);
        s.update_steering(&p, &c, &motion(5.0), 1.0, 0.0, 11.0);
        // from exactly centre the documented 'returning' test is true both ways, so the first
        // step is doubled by the straight-reaction bias (0.1 x 2)
        assert!(s.steering > 0.05 && s.steering < 0.25, "{}", s.steering);
    }

    #[test]
    fn handbrake_latch_releases_after_hold_time() {
        let p = DriftParams::placeholder();
        let mut s = DriftState::new(&p);
        s.update_handbrake(0.016, 1.0, 40.0);
        assert!(s.handbrake);
        for _ in 0..10 {
            s.update_handbrake(0.016, 0.0, 40.0);
        }
        assert!(s.handbrake, "released too early (on-time 0.16 s < 0.275 s)");
        for _ in 0..12 {
            s.update_handbrake(0.016, 0.0, 40.0);
        }
        assert!(!s.handbrake);
        // the release resets the off-timer, which then counts up again (at most the 12 steps run)
        assert!(s.time_since_handbrake < 0.2, "{}", s.time_since_handbrake);
    }

    #[test]
    fn brake_plus_steering_enters_a_drift_only_when_fast_enough() {
        let p = DriftParams::placeholder();
        let c = DriftControls { gas: 0.5, brake: 0.6, steering: 1.0, handbrake: 0.0 };
        // too slow: 15 m/s = 33.5 mph < 40 mph
        let mut s = DriftState::new(&p);
        s.steering = 1.0;
        let mut m = motion(15.0);
        s.update_drift(&p, &ctx(1.0 / 60.0), &mut m, &c, 15.0 * MPS_TO_MPH);
        assert!(!s.is_drifting());
        // fast: 30 m/s = 67 mph
        let mut s = DriftState::new(&p);
        s.steering = 1.0;
        let mut m = motion(30.0);
        s.update_drift(&p, &ctx(1.0 / 60.0), &mut m, &c, 30.0 * MPS_TO_MPH);
        assert_eq!(s.dir, DriftDir::FacingLeft, "right steering enters FacingLeft");
        // left steering enters the other direction
        let mut s = DriftState::new(&p);
        s.steering = -1.0;
        let mut m = motion(30.0);
        s.update_drift(&p, &ctx(1.0 / 60.0), &mut m, &DriftControls { steering: -1.0, ..c }, 30.0 * MPS_TO_MPH);
        assert_eq!(s.dir, DriftDir::FacingRight);
    }

    #[test]
    fn a_held_handbrake_prevents_entry_and_recent_release_blocks_it() {
        let p = DriftParams::placeholder();
        let c = DriftControls { gas: 0.5, brake: 0.6, steering: 1.0, handbrake: 0.0 };
        let mut s = DriftState::new(&p);
        s.steering = 1.0;
        s.time_since_handbrake = 1.0; // handbrake released 1 s ago: needs > 2 s
        let mut m = motion(30.0);
        s.update_drift(&p, &ctx(1.0 / 60.0), &mut m, &c, 67.0);
        assert!(!s.is_drifting());
    }

    #[test]
    fn a_drift_applies_yaw_torque_in_the_steering_direction_and_side_force() {
        let p = DriftParams::placeholder();
        let mut s = DriftState::new(&p);
        s.steering = 1.0;
        s.prev_steering = 1.0;
        let c = DriftControls { gas: 0.5, brake: 0.6, steering: 1.0, handbrake: 0.0 };
        let mut m = motion(30.0);
        // let the drift latch and build for a while with a slight sideways slip
        for _ in 0..30 {
            m.lin_vel = Vec3::new(4.0, 0.0, 29.0);
            m.torque = Vec3::ZERO;
            m.force = Vec3::ZERO;
            s.update_drift(&p, &ctx(1.0 / 60.0), &mut m, &c, 29.0 * MPS_TO_MPH);
        }
        assert!(s.is_drifting());
        assert!(s.drift_scale > 0.0, "drift scale should grow with right steering: {}", s.drift_scale);
        assert!(m.torque.y < 0.0, "right steer should yaw the car right (negative): {:?}", m.torque);
        assert!(m.force.length() > 0.0, "side force expected");
    }

    #[test]
    fn leaving_the_drift_when_speed_drops() {
        let p = DriftParams::placeholder();
        let mut s = DriftState::new(&p);
        s.steering = 1.0;
        let c = DriftControls { gas: 0.5, brake: 0.6, steering: 1.0, handbrake: 0.0 };
        let mut m = motion(30.0);
        s.update_drift(&p, &ctx(1.0 / 60.0), &mut m, &c, 67.0);
        assert!(s.is_drifting());
        // slow below the minimum drift speed
        let mut m = motion(12.0);
        s.update_drift(&p, &ctx(1.0 / 60.0), &mut m, &c, 12.0 * MPS_TO_MPH);
        assert!(!s.is_drifting());
    }

    #[test]
    fn modify_controls_only_acts_while_drifting() {
        let p = DriftParams::placeholder();
        let c = DriftControls { gas: 1.0, brake: 0.0, steering: 0.0, handbrake: 0.0 };
        let mut s = DriftState::new(&p);
        assert_eq!(s.modify_controls(&p, c).steering, 0.0);
        s.dir = DriftDir::FacingLeft;
        // FacingLeft with full gas and neutral steering biases toward +capped scale
        let m = s.modify_controls(&p, c);
        assert!((m.steering - p.capped_scale).abs() < 1e-5, "{}", m.steering);
    }

    #[test]
    fn lateral_force_uses_the_drift_scale_from_before_the_step() {
        // Natural decay (no steering, no pedals) drives DriftScale to 0 inside the step. The C++
        // lateral force reads the |DriftScale| snapshot taken before UpdateDriftState, so the side
        // force is still produced in that step (VehiclePhysics.cpp:4148 -> ApplyDriftLatForce).
        let mut p = DriftParams::placeholder();
        p.natural_drift_decay = 1000.0;
        let mut s = DriftState::new(&p);
        s.dir = DriftDir::FacingLeft;
        s.drift_scale = 0.5;
        s.maintained_speed = 30.0;
        s.time_since_handbrake = 10_000.0;
        let c = DriftControls { gas: 0.0, brake: 0.0, steering: 0.0, handbrake: 0.0 };
        let mut m = Motion { lin_vel: Vec3::new(10.0, 0.0, 20.0), ang_vel: Vec3::ZERO, force: Vec3::ZERO, torque: Vec3::ZERO };
        s.update_drift(&p, &ctx(1.0 / 60.0), &mut m, &c, 22.4 * MPS_TO_MPH);
        assert!(s.is_drifting());
        assert!(s.drift_scale.abs() < 1e-6, "scale should have decayed to 0: {}", s.drift_scale);
        assert!(m.force.length() > 0.0, "side force must use the pre-step scale");
        assert!(s.side_force_mag > 0.0);
    }
}
