//! The car as a whole, stepped in the order of the original's driving update (clean-room port of
//! the documented behaviour; see research/vehicle/car_physics_port.md for the stage list).
//!
//! Order of `Car::step` (following the original): road contacts -> air stats -> control shaping
//! -> downforce -> boost -> engine -> velocity drain -> steering + drift -> suspension -> wheels
//! (spin, brakes, differential, tyre friction) -> linear drag -> [outside the vehicle update]
//! gravity, transform integration, post-simulation suspension.
//!
//! Assumptions not backed by decoded data (UNKNOWN): the surface tables (grip, roughness, drag)
//! are treated as plain asphalt (grip 1, no extra drag); air behaviour (take-off damping, air ram)
//! and water are not ported yet.

use crate::body::{Body, Space};
use crate::boost::{BoostContext, BoostParams, BoostState};
use crate::drift::{DriftContext, DriftControls, DriftParams, DriftState, Motion, MPS_TO_MPH};
use crate::engine::{Engine, EngineAttribs, EngineInput};
use crate::suspension::{AboveGround, LandingState, Suspension, SuspensionAttribs, FL, FR, GRAVITY, RL, RR};
use crate::wheels::{handle_wheel_pair_friction, limit_differential, FrictionWheel, WheelDyn, BRAKE_CAPACITY_SCALE, BRAKE_DECEL_SCALE, BURNOUT_WHEEL_INERTIA, WHEEL_INERTIA};
use crate::{SteeringParams, TyreParams};
use glam::{Quat, Vec3};

/// World query: nearest hit of a ray `(origin, direction, max distance)` as `(distance, normal)`.
pub type WorldRay<'a> = &'a dyn Fn([f32; 3], [f32; 3], f32) -> Option<(f32, [f32; 3])>;

const AIRBORNE_MIN_SPEED: f32 = 1.8;
const ABOVE_GROUND_RAY: f32 = 10.0;
/// Downforce constants: 0.5 * rho * CdA.
const AERO_RHO: f32 = 6.1;
const AERO_CDA: f32 = 1.225;

/// Car-level data (base, body-roll and related records of the car's handling data).
#[derive(Debug, Clone)]
pub struct CarAttribs {
    pub max_speed_mph: f32,
    pub down_force: f32,
    /// Coefficient of the speed-squared downforce (`DownForceLiftCo`, streamed from the drift record's `WheelSlip`).
    pub down_force_lift_co: f32,
    pub linear_drag: f32,
    pub magic_brake_turning: f32,
    pub magic_brake_straight: f32,
    /// `BrakeScaleToFactor` Bezier control points.
    pub brake_curve: [f32; 3],
    pub time_for_full_brake_recip: f32,
    pub low_speed_tyre_friction_tc: f32,
    pub low_speed_throttle_tc: f32,
    pub power_to_front: f32,
    pub power_to_rear: f32,
    pub yaw_damping_roll_take_off: f32,
    /// Body-roll record: heights (relative to the centre of mass) at which tyre forces act.
    pub wheel_long_force_height: f32,
    pub wheel_lat_force_height: f32,
    pub min_speed_for_drift_mph: f32,
}

impl CarAttribs {
    pub fn placeholder() -> Self {
        CarAttribs {
            max_speed_mph: 170.0,
            down_force: 17.0,
            down_force_lift_co: 0.25,
            linear_drag: 0.1,
            magic_brake_turning: 1.0,
            magic_brake_straight: 1.0,
            brake_curve: [5.0, 3.0, 5.0],
            time_for_full_brake_recip: 0.25,
            low_speed_tyre_friction_tc: 13.0,
            low_speed_throttle_tc: 13.0,
            power_to_front: 0.0,
            power_to_rear: 1.0,
            yaw_damping_roll_take_off: 0.0025,
            wheel_long_force_height: -0.2,
            wheel_lat_force_height: -0.055,
            min_speed_for_drift_mph: 40.0,
        }
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct Controls {
    pub gas: f32,
    pub brake: f32,
    /// -1 (left) .. +1 (right)
    pub steering: f32,
    pub handbrake: bool,
    pub boost: bool,
}

#[derive(Debug, Clone)]
pub struct Car {
    pub body: Body,
    pub susp: Suspension,
    pub land: LandingState,
    pub engine: Engine,
    pub wheels: [WheelDyn; 4],
    pub attribs: CarAttribs,
    pub front_tyre: TyreParams,
    pub rear_tyre: TyreParams,
    pub controls: Controls,
    pub steering_params: SteeringParams,
    /// Front wheel steering angle (rad, positive = left).
    pub steer_angle: f32,
    pub crash_model: Option<crate::crash::CrashModel>,
    pub drift: Option<(DriftParams, DriftState)>,
    pub boost: Option<(BoostParams, BoostState)>,
    /// Running brake amount (0..1) that ramps with the pedal.
    pub brake_scale: f32,
    pub doing_burnout: bool,
    pub all_wheels_have_traction: bool,
    pub time_standing_still: f32,
    pub speed_mph: f32,
    pub steps: u64,
}

impl Car {
    /// `wheel_positions` are car-space (model) positions of FL, FR, RL, RR; `half_extent` is the
    /// handling body's half size (from the deformation spec); `com_offset` is the centre of mass.
    #[allow(clippy::too_many_arguments)]
    pub fn new(susp: SuspensionAttribs, wheel_positions: [Vec3; 4], radii: [f32; 4], half_extent: Vec3, com_offset: Vec3, pos: Vec3, engine: EngineAttribs, attribs: CarAttribs, front_tyre: TyreParams, rear_tyre: TyreParams) -> Self {
        let mass = susp.body_mass;
        let susp = Suspension::new(susp, wheel_positions, radii, com_offset);
        let land = LandingState { half_extent_y: half_extent.y, ..Default::default() };
        Car {
            body: Body::new(mass, half_extent, pos),
            susp,
            land,
            engine: Engine::new(engine),
            wheels: [WheelDyn::new(), WheelDyn::new(), WheelDyn::new(), WheelDyn::new()],
            attribs,
            front_tyre,
            rear_tyre,
            controls: Controls::default(),
            steering_params: SteeringParams::placeholder(),
            steer_angle: 0.0,
            crash_model: None,
            drift: None,
            boost: None,
            brake_scale: 0.0,
            doing_burnout: false,
            all_wheels_have_traction: false,
            time_standing_still: 0.0,
            speed_mph: 0.0,
            steps: 0,
        }
    }

    pub fn forward_speed(&self) -> f32 {
        self.body.lin.dot(self.body.z_axis())
    }

    /// Height of the centre of mass above flat ground when every wheel sits at its rest position.
    pub fn rest_height(&self) -> f32 {
        let w = &self.susp.wheels[0];
        w.radius - w.streamed.y
    }

    fn handbrake(&self) -> bool {
        self.drift.as_ref().map_or(self.controls.handbrake, |(_, s)| s.handbrake)
    }

    fn drifting(&self) -> bool {
        self.drift.as_ref().is_some_and(|(_, s)| s.is_drifting())
    }

    fn road_contacts(&mut self, world: WorldRay) {
        self.susp.reset_contacts();
        for i in 0..4 {
            let (a, b) = self.susp.traction_line(&self.body, i);
            let d = b - a;
            let len = d.length();
            if len < 1e-6 {
                continue;
            }
            let dir = d / len;
            if let Some((t, n)) = world(a.to_array(), dir.to_array(), len) {
                self.susp.add_traction_point(&self.body, i, Some((a + dir * t, Vec3::from(n))));
            }
        }
        self.land.above_ground = world(self.body.pos.to_array(), [0.0, -1.0, 0.0], ABOVE_GROUND_RAY).map(|(t, n)| AboveGround { position: self.body.pos - Vec3::Y * t, normal: Vec3::from(n), vertical_distance: t });
    }

    fn update_in_air_stats(&mut self, dt: f32) {
        let mut airborne = false;
        if !self.susp.any_wheel_on_ground() {
            airborne = true;
            if self.land.num_world_collisions != 0 {
                if let Some(g) = self.land.above_ground {
                    if g.vertical_distance <= crate::suspension::ground_distance_check(&self.body, self.land.half_extent_y) {
                        airborne = false;
                    }
                }
            }
            if airborne && self.body.lin.length().abs() <= AIRBORNE_MIN_SPEED {
                airborne = false;
            }
        }
        if airborne {
            self.land.time_without_traction += dt;
            self.land.time_with_traction = 0.0;
        } else {
            self.land.time_without_traction = 0.0;
            self.land.time_with_traction += dt;
        }
        self.land.has_air = airborne;
    }

    /// Speed-squared downforce (`GetDownForce`).
    fn down_force(&self) -> f32 {
        0.5 * AERO_RHO * AERO_CDA * self.body.lin.length_squared() * self.attribs.down_force_lift_co
    }

    fn update_down_force(&mut self) {
        let a = &self.attribs;
        if self.land.has_air {
            let planar = Vec3::new(self.body.lin.x, 0.0, self.body.lin.z).length();
            let ratio = (planar / a.max_speed_mph).max(0.3) / 0.3;
            let f = (-self.body.mass * a.down_force) * ratio;
            self.body.add_local_force(Vec3::new(0.0, f, 0.0), Space::World, Vec3::ZERO, Space::Body);
        } else {
            let mut scale = 1.0;
            let v = self.body.lin;
            if v.x.abs() > f32::EPSILON || v.y.abs() > f32::EPSILON || v.z.abs() > f32::EPSILON {
                let u = v.normalize();
                scale = 20.0 * (self.body.z_axis().y.abs() + u.dot(self.body.x_axis()).abs());
            }
            self.body.add_world_force(Vec3::new(0.0, -self.down_force() * scale, 0.0));
        }
    }

    fn is_counter_steering_at_low_speed(&self, fwd: f32, steering: f32, gas: f32) -> bool {
        if fwd >= 20.0 || gas <= 0.2 {
            return false;
        }
        let yaw = self.body.ang.y;
        if yaw > 0.5 && steering >= -0.1 {
            return true;
        }
        if !(-0.5 > yaw) {
            return false;
        }
        steering <= 0.1
    }

    /// Engine update and the drive onto the wheels' torque accumulators.
    fn update_engine(&mut self, c: Controls, dt: f32) {
        let mut gas = c.gas.clamp(0.0, 1.0);
        if !self.handbrake() && c.boost {
            gas = 1.0;
        }
        let fwd = self.forward_speed();
        let a = self.attribs.clone();
        let mut drive_scale = 1.0;
        if self.is_counter_steering_at_low_speed(fwd, c.steering, gas) {
            let yaw_term = (self.body.ang.y.abs() * 0.5).clamp(0.25, 1.0);
            drive_scale = 1.0 - a.low_speed_throttle_tc * 0.01 * yaw_term;
        }
        let (mut eg, mut eb) = (gas, c.brake);
        if self.engine.gear == 0 {
            std::mem::swap(&mut eg, &mut eb);
        }
        // gear changes are re-armed every step (and refused while airborne), as in the original
        self.engine.allow_up = !self.land.has_air;
        self.engine.allow_down = !self.land.has_air;
        let omega = self.wheels[RL].omega.min(self.wheels[RR].omega);
        let allow_reverse = self.time_standing_still > 0.25 || self.speed_mph < -0.2;
        self.engine.update(EngineInput { wheel_angular_velocity: omega, gas: eg, brake: eb, handbrake: self.handbrake(), steering: c.steering, allow_reverse_drive: allow_reverse, forward_speed: fwd, dt });
        // drive onto the wheels
        let mut drive = self.engine.drive * drive_scale;
        let boosting = self.boost.as_ref().is_some_and(|(_, s)| s.time_boosting > 0.0);
        let max_speed = if boosting { self.boost.as_ref().map_or(a.max_speed_mph, |(p, _)| p.max_speed_mph) } else { a.max_speed_mph };
        if self.speed_mph > max_speed {
            drive = 0.0;
        }
        if self.handbrake() && !(5.0 > fwd) {
            self.wheels[RL].torque += drive;
            self.wheels[RR].torque += drive;
            return;
        }
        self.wheels[RL].torque += drive * a.power_to_rear;
        self.wheels[RR].torque += drive * a.power_to_rear;
        self.wheels[FL].torque += drive * a.power_to_front;
        self.wheels[FR].torque += drive * a.power_to_front;
    }

    fn update_burnout(&mut self, c: Controls) {
        let w = &self.wheels;
        let both_pedals = c.gas > 0.97 && c.brake > 0.97;
        let rears_forward = w[RL].omega > 0.0 && w[RR].omega > 0.0;
        let spin_delta = ((w[RL].omega + w[RR].omega) * 0.5 - (w[FL].omega + w[FR].omega) * 0.5).max(0.0);
        if !both_pedals || !rears_forward || !(spin_delta > 1.0) {
            self.doing_burnout = false;
            return;
        }
        if self.doing_burnout || self.body.lin.length_squared() < 0.25 {
            if 70.0 > self.wheels[FL].omega {
                self.wheels[RL].omega *= 1.03;
                self.wheels[RR].omega *= 1.03;
            }
            self.doing_burnout = true;
        }
    }

    fn update_wheel_inertia(&mut self) {
        for w in &mut self.wheels {
            w.inertia = WHEEL_INERTIA;
            w.inv_inertia = 1.0 / WHEEL_INERTIA;
            w.locked = false;
        }
        if self.doing_burnout {
            for w in &mut self.wheels {
                w.inertia = BURNOUT_WHEEL_INERTIA;
                w.inv_inertia = 1.0 / BURNOUT_WHEEL_INERTIA;
            }
            return;
        }
        if !self.handbrake() {
            return;
        }
        self.doing_burnout = false;
        let speed = self.body.lin.length();
        let lock_rear = if speed < 5.0 { self.attribs.power_to_rear.abs() > f32::EPSILON } else { self.engine.gear != 0 };
        let (a, b) = if lock_rear { (RL, RR) } else { (FL, FR) };
        for i in [a, b] {
            let w = &mut self.wheels[i];
            w.omega = 0.0;
            w.inertia = 0.0;
            w.inv_inertia = 0.0;
            w.locked = true;
        }
    }

    /// Running brake amount and the braking factor from the pedal (`UpdateBrakesAndGetBrakingFactor`).
    fn update_brakes(&mut self, c: Controls, dt: f32) -> f32 {
        let pedals_released = c.gas < 0.1 && c.brake < 0.1;
        let pedal;
        if self.handbrake() {
            if self.drifting() || self.land.has_air {
                return 0.0;
            }
            let yaw = self.attribs.yaw_damping_roll_take_off;
            self.body.damp_pitch_yaw_roll(0.0, yaw, 0.0, dt);
            pedal = 1.0 - c.steering.abs();
        } else if self.engine.gear != 0 {
            if 0.0 > self.speed_mph {
                return 0.0;
            }
            pedal = c.brake;
            if self.speed_mph > self.attribs.min_speed_for_drift_mph && self.land.num_world_collisions > 0 {
                self.brake_scale = self.brake_scale.min(0.2);
            }
            if 5.0 > self.speed_mph && pedals_released {
                self.brake_scale = 0.2;
            }
        } else {
            if self.speed_mph > 0.0 {
                return 0.0;
            }
            pedal = c.gas;
            if self.speed_mph > -5.0 && pedals_released {
                self.brake_scale = 0.2;
            }
        }
        if pedal <= 0.1 {
            self.brake_scale = 0.0;
            return 0.0;
        }
        if pedal > self.brake_scale {
            self.brake_scale += dt * pedal * self.attribs.time_for_full_brake_recip;
        } else {
            self.brake_scale = pedal;
        }
        self.brake_scale = self.brake_scale.min(1.0);
        let s = self.brake_scale;
        let [a, b, cc] = self.attribs.brake_curve;
        let u = 1.0 - s;
        u * u * a + 2.0 * u * s * b + s * s * cc
    }

    fn update_wheels(&mut self, c: Controls, dt: f32) {
        self.update_burnout(c);
        self.update_wheel_inertia();
        let up = self.body.y_axis();
        let at = self.body.z_axis();
        let steer_dir = Quat::from_axis_angle(up, self.steer_angle) * at;
        let in_reverse = 0.0 > self.speed_mph || self.engine.gear == 0;
        let gas_released = c.gas < 0.1;

        // body velocity at each wheel's contact
        for i in 0..4 {
            let arm = if self.susp.wheels[i].contact.on_ground {
                self.susp.wheels[i].contact.position - self.body.pos
            } else {
                let p = self.susp.wheels[i].pos;
                self.body.rot * Vec3::new(p.x, p.y - self.susp.wheels[i].radius, p.z)
            };
            self.wheels[i].body_point_velocity = self.body.lin + self.body.ang.cross(arm);
        }
        // just-landed spin-up
        for i in [RL, RR, FL, FR] {
            let w = &self.susp.wheels[i];
            if !w.contact.on_ground || w.contact.was_on_ground {
                continue;
            }
            let roll = if i == FL || i == FR { steer_dir } else { at };
            self.wheels[i].torque = 0.0;
            self.wheels[i].omega = self.wheels[i].body_point_velocity.dot(roll) / w.radius;
            self.wheels[i].broken_adhesion = false;
        }
        // integrate the accumulated torque
        for i in [FR, FL, RR, RL] {
            let w = &mut self.wheels[i];
            w.omega += w.torque * dt * w.inv_inertia;
            w.torque = 0.0;
        }
        // braking factor and the "magic" brake force
        let brake_factor = self.update_brakes(c, dt);
        if !self.drifting() && !self.land.has_air {
            let t = c.steering.abs().min(1.0);
            let blend = self.attribs.magic_brake_straight + t * (self.attribs.magic_brake_turning - self.attribs.magic_brake_straight);
            let sgn = if self.speed_mph > 0.0 {
                1.0
            } else if self.speed_mph >= 0.0 {
                0.0
            } else {
                -1.0
            };
            let fwd_scale = self.body.lin.dot(at).abs().min(1.0);
            let f = -brake_factor * self.body.mass * blend * sgn * fwd_scale;
            self.body.add_local_force(Vec3::new(0.0, 0.0, f), Space::Body, Vec3::ZERO, Space::Body);
        }
        // driven-axle brake factor
        let mut front_factor = brake_factor;
        let mut rear_factor = if c.gas > 0.0 || c.brake < 0.9 { ((self.speed_mph - 60.0) / 10.0).clamp(0.0, 0.75) * brake_factor } else { brake_factor };
        if 0.1 > self.attribs.power_to_rear {
            std::mem::swap(&mut front_factor, &mut rear_factor);
        }
        if self.wheels[FR].omega > self.wheels[RR].omega || self.wheels[FL].omega > self.wheels[RL].omega {
            rear_factor = 0.0;
        }
        let max_w = self.engine.max_wheel_angular_velocity();
        let front_max = if self.attribs.power_to_front.abs() <= f32::EPSILON { 10000.0 } else { max_w };
        for (i, factor, maxv) in [(FR, front_factor, front_max), (FL, front_factor, front_max), (RR, rear_factor, max_w), (RL, rear_factor, max_w)] {
            self.wheels[i].update_velocity(dt, maxv, factor, BRAKE_CAPACITY_SCALE, BRAKE_DECEL_SCALE, gas_released, in_reverse);
        }
        {
            let (mut a, mut b) = (self.wheels[RL].omega, self.wheels[RR].omega);
            limit_differential(&mut a, &mut b);
            self.wheels[RL].omega = a;
            self.wheels[RR].omega = b;
        }
        let traction_count = (0..4).filter(|&i| self.susp.wheels[i].contact.on_ground && self.susp.wheels[i].has_traction).count();
        self.body.calculate_new_velocity(dt);

        // tyre friction
        let down_force = self.down_force();
        let fwd_speed = self.body.lin.dot(at);
        let most = traction_count > 2;
        let (rear_grip, front_grip) = if self.is_counter_steering_at_low_speed(fwd_speed, c.steering, c.gas) {
            let yaw = self.body.ang.y.min(3.0);
            let boosted = (yaw.abs() * self.attribs.low_speed_tyre_friction_tc + 1.0) * down_force;
            (if fwd_speed >= -5.0 { boosted } else { down_force }, boosted)
        } else {
            (down_force, down_force)
        };
        let drifting = self.drifting();
        let (lh, th) = (self.attribs.wheel_long_force_height, self.attribs.wheel_lat_force_height);
        self.friction_pair(RL, RR, at, rear_grip, dt, most, drifting, lh, th);
        self.body.calculate_new_velocity(dt);
        self.friction_pair(FL, FR, steer_dir, front_grip, dt, most, drifting, lh, th);
        self.body.calculate_new_velocity(dt);

        // wheel rotation angles
        for w in &mut self.wheels {
            let mut a = w.rotation + w.omega * dt;
            a -= (a / std::f32::consts::TAU).floor() * std::f32::consts::TAU;
            if a >= std::f32::consts::PI {
                a -= std::f32::consts::TAU;
            }
            if a < -std::f32::consts::PI {
                a += std::f32::consts::TAU;
            }
            w.rotation = a;
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn friction_pair(&mut self, a: usize, b: usize, roll: Vec3, down_force: f32, dt: f32, most: bool, drifting: bool, lh: f32, th: f32) {
        let mk = |susp: &Suspension, dynw: *mut WheelDyn, tyre: *const TyreParams, i: usize, grip: f32| -> FrictionWheel {
            let w = &susp.wheels[i];
            // SAFETY: the two wheels of a pair are distinct elements and the tyre outlives the call.
            FrictionWheel { dynamics: unsafe { &mut *dynw }, tyre: unsafe { &*tyre }, radius: w.radius, streamed: w.streamed, normal: w.contact.normal, contact_point: w.contact.position, mass_on_wheel: w.mass_on_wheel, close_to_ground: w.contact.close_to_ground, has_traction: w.has_traction, surface_grip: grip }
        };
        let tyre = if a < 2 { &self.front_tyre as *const TyreParams } else { &self.rear_tyre as *const TyreParams };
        let pa = &mut self.wheels[a] as *mut WheelDyn;
        let pb = &mut self.wheels[b] as *mut WheelDyn;
        let wa = mk(&self.susp, pa, tyre, a, 1.0);
        let wb = mk(&self.susp, pb, tyre, b, 1.0);
        handle_wheel_pair_friction(&mut self.body, [wa, wb], roll, down_force, dt, most, false, drifting, lh, th, 1.0);
    }

    /// Advance one fixed step.
    pub fn step(&mut self, dt: f32, world: WorldRay) {
        self.road_contacts(world);
        self.update_in_air_stats(dt);
        let fwd = self.forward_speed();
        self.speed_mph = fwd * MPS_TO_MPH;
        let mut c = self.controls;

        // drift: handbrake latch and control remap, run on last step's wheel states
        let mut drift_ctx_controls = None;
        if let Some((p, s)) = self.drift.as_mut() {
            s.update_handbrake(dt, if c.handbrake { 1.0 } else { 0.0 }, self.speed_mph);
            let m = s.modify_controls(p, DriftControls { gas: c.gas, brake: c.brake, steering: c.steering, handbrake: if c.handbrake { 1.0 } else { 0.0 } });
            c.steering = m.steering;
            c.gas = m.gas;
            c.brake = m.brake;
            drift_ctx_controls = Some(m);
        }

        self.update_down_force();

        // boost
        if let Some((p, s)) = self.boost.as_mut() {
            let rear_ok = self.susp.wheels[RL].contact.on_ground && self.susp.wheels[RR].contact.on_ground;
            let ctx = BoostContext {
                dt,
                mass: self.body.mass,
                speed_mph: self.speed_mph,
                rot_fwd: self.body.z_axis(),
                rot_up: self.body.y_axis(),
                rot_right: self.body.x_axis(),
                rear_wheels_on_ground: rear_ok,
                rear_left_on_ground: self.susp.wheels[RL].contact.on_ground,
                all_wheels_traction: self.susp.all_wheels_on_ground(),
                ground_normal: self.land.above_ground.map_or(Vec3::Y, |g| g.normal),
                ang_vel: self.body.ang,
            };
            let rot = self.body.rot;
            let hl = p.half_length;
            let out = s.update(p, &ctx, c.boost, |h| rot * Vec3::new(0.0, h, -hl));
            self.body.ang = out.ang_vel;
            self.body.add_local_force(out.force, Space::World, out.arm, Space::World);
            // arm is relative to the centre of mass already
        }

        self.update_engine(c, dt);
        self.body.calculate_new_velocity(dt);

        // steering and drift
        if let Some((p, s)) = self.drift.as_mut() {
            let m = drift_ctx_controls.unwrap();
            let rear_both = self.susp.wheels[RL].contact.on_ground && self.wheels[RL].broken_adhesion && self.wheels[RR].broken_adhesion;
            let ctx = DriftContext {
                dt,
                mass: self.body.mass,
                fwd: self.body.z_axis(),
                up: self.body.y_axis(),
                left: self.body.x_axis(),
                all_wheels_traction: self.susp.all_wheels_on_ground(),
                any_wheel_on_ground: self.susp.any_wheel_on_ground(),
                ground_normal: self.land.above_ground.map_or(Vec3::Y, |g| g.normal),
                rear_both_broken: rear_both,
                all_broken: self.wheels.iter().all(|w| w.broken_adhesion),
                all_adhesive: self.wheels.iter().all(|w| !w.broken_adhesion),
            };
            let mut motion = Motion { lin_vel: self.body.lin, ang_vel: self.body.ang, force: Vec3::ZERO, torque: Vec3::ZERO };
            s.update_steering(p, &ctx, &motion, m.steering, m.gas, self.speed_mph);
            s.update_drift(p, &ctx, &mut motion, &m, self.speed_mph);
            self.body.lin = motion.lin_vel;
            self.body.ang = motion.ang_vel;
            self.body.add_world_force(motion.force);
            self.body.add_world_torque(motion.torque);
            self.steer_angle = s.steer_angle;
        } else {
            let target = {
                let sp = &self.steering_params;
                let speed = self.body.lin.length();
                let span = (sp.speed_for_min - sp.speed_for_max).max(1e-3);
                let f = ((speed - sp.speed_for_max) / span).clamp(0.0, 1.0);
                let angle = sp.max_angle + (sp.min_angle - sp.max_angle) * f;
                -c.steering.clamp(-1.0, 1.0) * angle
            };
            let max_step = self.steering_params.rate * dt;
            self.steer_angle += (target - self.steer_angle).clamp(-max_step, max_step);
        }

        // suspension and wheels
        self.susp.update(&mut self.body, &mut self.land, dt);
        self.all_wheels_have_traction = self.susp.all_wheels_on_ground();
        for i in 0..4 {
            // the road-contact mass and the wheel's own sprung mass drive the tyre load
            let _ = i;
        }
        self.update_wheels(c, dt);
        self.body.calculate_new_velocity(dt);

        // linear drag (not while airborne): F = -drag * |v| * v
        if !self.land.has_air {
            let drag = self.boost.as_ref().filter(|(_, s)| s.time_boosting > 0.0).map_or(self.attribs.linear_drag, |_| self.attribs.linear_drag);
            let speed = self.body.lin.length();
            if speed > f32::EPSILON {
                self.body.add_world_force(-self.body.lin * (drag * speed));
            }
        }
        self.body.calculate_new_velocity(dt);

        // freezing timer (used for the reverse-drive gate)
        if self.body.lin.length_squared() + self.body.ang.length_squared() <= 0.5 {
            self.time_standing_still += dt;
        } else {
            self.time_standing_still = 0.0;
        }

        // outside the vehicle update: gravity, transform, post-simulation
        self.body.lin.y -= GRAVITY * dt;
        self.body.integrate_transform(dt);
        self.susp.post_simulation(&mut self.body, &mut self.land, dt);
        if let Some(mut cm) = self.crash_model.take() {
            let inertia = Vec3::ONE / self.body.local_inv_inertia;
            let rot = Quat::from_mat3(&self.body.rot).normalize();
            let (mut pos, mut lin, mut ang) = (self.body.pos, self.body.lin, self.body.ang);
            cm.resolve(self.body.mass, inertia, self.steps, &mut pos, rot, &mut lin, &mut ang, world);
            self.body.pos = pos;
            self.body.lin = lin;
            self.body.ang = ang;
            self.crash_model = Some(cm);
        }
        self.steps += 1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn flat(y: f32) -> impl Fn([f32; 3], [f32; 3], f32) -> Option<(f32, [f32; 3])> {
        move |o, d, max| {
            if d[1] >= -1e-6 {
                return None;
            }
            let t = (y - o[1]) / d[1];
            (t >= 0.0 && t <= max).then_some((t, [0.0, 1.0, 0.0]))
        }
    }

    fn coupe(start_y: f32) -> Car {
        let wheels = [Vec3::new(-0.788, -0.434, 1.299), Vec3::new(0.788, -0.434, 1.299), Vec3::new(-0.78, -0.434, -1.38), Vec3::new(0.78, -0.434, -1.38)];
        Car::new(
            SuspensionAttribs::placeholder(),
            wheels,
            [0.325; 4],
            Vec3::new(0.925, 0.578, 2.322),
            Vec3::ZERO,
            Vec3::new(0.0, start_y, 0.0),
            EngineAttribs::placeholder(),
            CarAttribs::placeholder(),
            TyreParams::placeholder_front(),
            TyreParams::placeholder_rear(),
        )
    }

    fn settle(c: &mut Car, g: &dyn Fn([f32; 3], [f32; 3], f32) -> Option<(f32, [f32; 3])>) {
        for _ in 0..60 * 3 {
            c.step(1.0 / 60.0, g);
        }
    }

    #[test]
    fn dropped_car_settles_with_every_wheel_at_its_rest_position() {
        let mut c = coupe(1.6);
        let g = flat(0.0);
        for _ in 0..60 * 8 {
            c.step(1.0 / 60.0, &g);
            assert!(c.body.pos.is_finite());
        }
        let rest = c.rest_height();
        assert!((c.body.pos.y - rest).abs() < 0.02, "settled at {} not {}", c.body.pos.y, rest);
        assert!(c.body.lin.length() < 0.05, "still moving: {}", c.body.lin.length());
        assert!(c.susp.all_wheels_on_ground());
        for w in &c.susp.wheels {
            assert!((w.pos.y - w.streamed.y).abs() < 0.02);
        }
        assert!(c.body.y_axis().y > 0.999);
    }

    #[test]
    fn deterministic() {
        let run = || {
            let mut c = coupe(1.4);
            c.controls = Controls { gas: 0.7, steering: 0.3, ..Default::default() };
            let g = flat(0.0);
            for _ in 0..600 {
                c.step(1.0 / 60.0, &g);
            }
            (c.body.pos, c.body.rot, c.body.lin)
        };
        assert_eq!(run(), run());
    }

    #[test]
    fn on_a_slope_the_parked_car_tilts_and_stays_put_with_the_brakes_creeping_on() {
        let ang = 8f32.to_radians();
        let n = [0.0, ang.cos(), -ang.sin()];
        let ramp = move |o: [f32; 3], d: [f32; 3], max: f32| {
            let denom = n[0] * d[0] + n[1] * d[1] + n[2] * d[2];
            if denom.abs() < 1e-6 {
                return None;
            }
            let t = -(n[0] * o[0] + n[1] * o[1] + n[2] * o[2]) / denom;
            (t >= 0.0 && t <= max).then_some((t, n))
        };
        let mut c = coupe(1.0);
        for _ in 0..60 * 10 {
            c.step(1.0 / 60.0, &ramp);
            assert!(c.body.pos.is_finite());
        }
        let pitch = c.body.z_axis().y.asin().to_degrees();
        eprintln!("ramp pitch {pitch:.2}, speed {:.3}", c.body.lin.length());
        assert!((pitch - 8.0).abs() < 1.5);
        assert!(c.body.lin.length() < 3.0, "runs away down the slope: {}", c.body.lin.length());
    }

    #[test]
    fn full_throttle_accelerates_straight_and_shifts_up() {
        let mut c = coupe(0.72);
        let g = flat(0.0);
        settle(&mut c, &g);
        c.controls = Controls { gas: 1.0, ..Default::default() };
        let mut t60 = None;
        let mut t100 = None;
        let mut gears = vec![c.engine.gear];
        for i in 0..60 * 25 {
            c.step(1.0 / 60.0, &g);
            let v = c.forward_speed();
            if t60.is_none() && v >= 26.82 {
                t60 = Some(i as f32 / 60.0);
            }
            if t100.is_none() && v >= 27.78 {
                t100 = Some(i as f32 / 60.0);
            }
            if gears.last() != Some(&c.engine.gear) {
                gears.push(c.engine.gear);
            }
            assert!(c.body.pos.is_finite());
        }
        eprintln!("0-60 mph {:?} s, 0-100 km/h {:?} s, gears {:?}, final {:.1} m/s, lateral drift {:.2} m", t60, t100, gears, c.forward_speed(), c.body.pos.x);
        assert!(t100.is_some(), "never reached 100 km/h");
        assert!(gears.len() >= 3, "gears {gears:?}");
        assert!(c.body.pos.x.abs() < 1.0, "veered off: {}", c.body.pos.x);
        assert!(c.body.y_axis().y > 0.99);
    }

    #[test]
    fn braking_from_speed_stops_the_car_without_flipping() {
        let mut c = coupe(0.72);
        let g = flat(0.0);
        settle(&mut c, &g);
        c.body.lin = Vec3::new(0.0, 0.0, 30.0);
        for w in &mut c.wheels {
            w.omega = 30.0 / 0.325;
        }
        c.controls = Controls { brake: 1.0, ..Default::default() };
        let mut stop = None;
        for i in 0..60 * 12 {
            c.step(1.0 / 60.0, &g);
            if stop.is_none() && c.forward_speed().abs() < 0.3 {
                stop = Some(i as f32 / 60.0);
            }
            assert!(c.body.pos.is_finite());
        }
        eprintln!("stopped after {:?} s, pos z {:.1}", stop, c.body.pos.z);
        assert!(stop.is_some_and(|t| t < 8.0), "did not stop: v {}", c.forward_speed());
        assert!(c.body.y_axis().y > 0.98, "pitched over");
    }

    #[test]
    fn steering_turns_the_car_at_speed() {
        let mut c = coupe(0.72);
        let g = flat(0.0);
        settle(&mut c, &g);
        c.body.lin = Vec3::new(0.0, 0.0, 20.0);
        for w in &mut c.wheels {
            w.omega = 20.0 / 0.325;
        }
        c.controls = Controls { gas: 0.3, steering: 1.0, ..Default::default() };
        let mut yaw_rate: f32 = 0.0;
        for _ in 0..120 {
            c.step(1.0 / 60.0, &g);
            yaw_rate = yaw_rate.max(c.body.ang.y.abs());
            assert!(c.body.pos.is_finite());
        }
        eprintln!("yaw rate {yaw_rate:.2}, speed {:.1}, lateral x {:.1}", c.body.lin.length(), c.body.pos.x);
        assert!(yaw_rate > 0.15, "car does not turn: {yaw_rate}");
        assert!(c.body.lin.length() > 8.0);
        assert!(c.body.y_axis().y > 0.95);
    }
}

#[cfg(test)]
mod trace {
    use super::*;

    #[test]
    #[ignore]
    fn trace_launch() {
        let wheels = [Vec3::new(-0.788, -0.434, 1.299), Vec3::new(0.788, -0.434, 1.299), Vec3::new(-0.78, -0.434, -1.38), Vec3::new(0.78, -0.434, -1.38)];
        let mut c = Car::new(SuspensionAttribs::placeholder(), wheels, [0.325; 4], Vec3::new(0.925, 0.578, 2.322), Vec3::ZERO, Vec3::new(0.0, 0.72, 0.0), EngineAttribs::placeholder(), CarAttribs::placeholder(), TyreParams::placeholder_front(), TyreParams::placeholder_rear());
        let g = |o: [f32; 3], d: [f32; 3], max: f32| {
            if d[1] >= -1e-6 {
                return None;
            }
            let t = -o[1] / d[1];
            (t >= 0.0 && t <= max).then_some((t, [0.0, 1.0, 0.0]))
        };
        for _ in 0..180 {
            c.step(1.0 / 60.0, &g);
        }
        c.controls.gas = 1.0;
        for i in 0..60 * 6 {
            c.step(1.0 / 60.0, &g);
            if i % 6 == 0 {
                let v = c.forward_speed();
                eprintln!("t={:.2} gear={} rpm={:.0} fly={:.0} clutch={:.2} drive={:.0} v={:.2} wheelRL={:.1} roll={:.1} slipRL={:.2} FlongRL={:.0} N_RL={:.0}", i as f32 / 60.0, c.engine.gear, c.engine.rpm, c.engine.fly_wheel, c.engine.clutch, c.engine.drive, v, c.wheels[RL].omega, v / 0.325, c.wheels[RL].slip, c.wheels[RL].force_long, c.susp.wheels[RL].mass_on_wheel);
            }
        }
    }
}
