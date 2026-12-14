//! The car as a whole, stepped in the order of the original's driving update (clean-room port of
//! the documented behaviour; see research/vehicle/car_physics_port.md for the stage list).
//!
//! Order of `Car::step` (following the original): road contacts -> freezing (`freezing.rs`) -> handbrake
//! latch -> then, unless the car is frozen (engine only), the driving update: air stats -> control shaping
//! -> downforce -> boost -> engine -> velocity drain -> steering + drift -> suspension -> wheels
//! (spin, brakes, differential, tyre friction) -> linear drag -> [outside the vehicle update]
//! gravity, transform integration, post-simulation suspension.
//!
//! While the car is crashing, `Car::step` runs the crash update instead of the driving one (see
//! `update_crashing` and research/vehicle/crash.md); body-vs-world contacts go through the
//! deformation sensors when a `Crumple` is supplied (`contact.rs`).
//!
//! Surface grip and drag come from the host (`Car::surface_grip`, `surface_linear_drag`, see
//! `crate::surface`); the defaults are plain road. Not ported yet: surface roughness (road noise),
//! air ram and water.

use crate::body::{Body, Space};
use crate::boost::{BoostContext, BoostParams, BoostState};
use crate::contact::{self, ContactFilter, ContactOutcome, Crumple, SphereQuery};
use crate::crash_state::{first_world_crash, CrashBox, CrashClock, WorldContact, WorldCrashKind};
use crate::drift::{DriftContext, DriftControls, DriftParams, DriftState, HandbrakeLatch, Motion, MPS_TO_MPH};
use crate::engine::{allow_reverse_drive, Engine, EngineAttribs, EngineInput};
use crate::freezing::{FreezeInputs, FreezeState};
use crate::suspension::{AboveGround, LandingState, Suspension, SuspensionAttribs, FL, FR, GRAVITY, RL, RR};
use crate::wheels::{handle_wheel_pair_friction, limit_differential, FrictionWheel, WheelDyn, BRAKE_CAPACITY_SCALE, BRAKE_DECEL_SCALE, BURNOUT_WHEEL_INERTIA, WHEEL_INERTIA};
use crate::spikes::TyreDamage;
use crate::{SteeringParams, TyreParams};
use glam::{Quat, Vec3};

/// World query: nearest hit of a ray `(origin, direction, max distance)` as `(distance, normal)`.
pub type WorldRay<'a> = &'a dyn Fn([f32; 3], [f32; 3], f32) -> Option<(f32, [f32; 3])>;

const AIRBORNE_MIN_SPEED: f32 = 1.8;

// UpdateInAirBehaviour constants (VehiclePhysics.cpp:2212-2300 and the tail). All image-read from the
// X360 build per the comments there (.data run 0x82F2A258..0x82F2A274 and the .bss splat thunks).
/// kfFullDampThreshold @0x82F2A26C: |right.y| at which the take-off roll factor reaches its minimum.
const IN_AIR_X_AXIS_Y_FULL_DAMP: f32 = 0.125;
/// kfNoDampThreshold @0x82F2A270: |right.y| at which the take-off roll factor reaches 1 (no roll damp).
const IN_AIR_X_AXIS_Y_NO_DAMP: f32 = 0.25;
/// kfMinRollFactor @0x82F2A274.
const IN_AIR_MIN_ROLL_FACTOR: f32 = 0.3;
/// kfMinRollToAllowCorrection @0x82F2A260: |right.y| past which the jump counts as "rolled".
const IN_AIR_MIN_ROLL_TO_ALLOW_CORRECTION: f32 = 0.3;
/// kfLandingAssistDamping @0x82F2A258.
const IN_AIR_LANDING_ASSIST_DAMPING: f32 = 0.14;
/// kYawDamp_Target @0x82FB8FF0 (thunk 0x82C5C938 <- flt_820047C8).
const IN_AIR_YAW_DAMP_TARGET: f32 = 0.05;
/// kYawDamp_Min @0x82FB91B0 (thunk 0x82C5C910 <- flt_82002138).
const IN_AIR_YAW_DAMP_MIN: f32 = 0.01;
/// kDamp_BlendRate @0x82FB8470 (thunk 0x82C5C4F0 <- flt_82092BC4).
const IN_AIR_DAMP_BLEND_RATE: f32 = 60.0;
/// unk_82FB8B60 (thunk 0x82C5C870): scale of the alignment torque.
const IN_AIR_ALIGN_TORQUE_SCALE: f32 = 1.0;
/// unk_82FB9330 (thunk 0x82C5C898): scale of the rate-damping torque.
const IN_AIR_RATE_TORQUE_SCALE: f32 = 10.0;
/// unk_82FB9230 (thunk 0x82C5C8C0): time constant of the tilted-car angular bleed (dt / 0.1).
const IN_AIR_ANG_BLEED_TIME: f32 = 0.1;
/// unk_82FB9190 (thunk 0x82C5C8E8): take-off roll snapshot at or above which roll control is skipped.
const IN_AIR_TAKEOFF_ROLL_GATE: f32 = 0.25;
/// flt_82001D9C: half-turns per revolution factor in the roll-limit conversion.
const IN_AIR_REVS_TO_HALF_TURNS: f32 = 2.0;
/// flt_8208F5FC (0x40490FDB).
const IN_AIR_PI: f32 = 3.1415927;

/// `InAirSelectSign` (VehiclePhysics.cpp:2194): +1 above zero, 0 at zero, -1 below and for NaN.
fn in_air_select_sign(v: f32) -> f32 {
    if v > 0.0 {
        1.0
    } else if v >= 0.0 {
        0.0
    } else {
        -1.0
    }
}
const ABOVE_GROUND_RAY: f32 = 10.0;
/// Downforce constants: 0.5 * rho * CdA.
const AERO_RHO: f32 = 6.1;
const AERO_CDA: f32 = 1.225;

// Crash update constants (the original's, see research/vehicle/crash.md).
/// Velocity damping while crashing normally: `v *= 0.995^(60 dt)`, same for spin.
const CRASH_LIN_DAMP: f32 = 0.995;
const CRASH_ANG_DAMP: f32 = 0.995;
const DAMP_RATE_SCALE: f32 = 60.0;
/// Spin is clamped to +-6.5 rad/s about each body axis while crashing.
const MAX_CRASH_ANGULAR_VELOCITY: f32 = 6.5;
/// The player's pedal is halved while crashing.
const CRASH_GAS_SCALE: f32 = 0.5;
/// Cars lighter than this get the tyre "scrub" that rolls a sliding wreck.
const CRASH_SCRUB_MASS: f32 = 3500.0;
const CRASH_SPIN_DECAY: f32 = 0.95;
const CRASH_SCRUB_MIN_PLANAR_SPEED_SQ: f32 = 0.1;
const CRASH_SCRUB_SPEED_FOR_MAX_ROLL: f32 = 30.0;
const CRASH_SCRUB_MAX_HEIGHT_OFFSET: f32 = 3.0;
const CRASH_SCRUB_LATERAL_FRICTION: f32 = 0.95;
const CRASH_SCRUB_LINEAR_FORCE_SCALE: f32 = 1.0;
/// A wall touched within this many seconds counts as "contacting a wall".
const WALL_CONTACT_WINDOW: f32 = 0.4;
/// The car is seated this much low on a reset and the suspension settles it.
const TYRE_COMPRESSION_ALLOWANCE: f32 = 0.035;

/// The steering record (`physicsvehiclesteeringattribs`, streamed by `VehicleAttribs::InitializeFromAttribs`
/// at VehicleAttribs.cpp ~l.995-1013). Angles are degrees and speeds mph, as the console stores them.
/// `Default` is the console's `SteeringAttribs::Construct` (VehicleAttribs.cpp l.597-607, KF_STEERING_*).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SteeringAttribs {
    /// Record 0x00. The console keeps `1 / TimeForLock` as the reaction-per-second lane (`.x`).
    pub time_for_lock: f32,
    /// Record 0x04 `StraightReactionBias` (`mvMaxAngle_StraightReactionBias.y`): the reaction speed-up when
    /// the wheel is returning toward the input.
    pub straight_reaction_bias: f32,
    /// Record 0x08 `SpeedForMinAngle`. Streamed by the console but not read by `UpdateSteering`.
    pub speed_for_min_angle: f32,
    /// Record 0x10 `MinAngle` (degrees): the lock available at the top speed.
    pub min_angle_deg: f32,
    /// Record 0x14 `MaxAngle` (degrees): the lock available at low speed.
    pub max_angle_deg: f32,
}

impl Default for SteeringAttribs {
    fn default() -> Self {
        SteeringAttribs { time_for_lock: 0.4, straight_reaction_bias: 1.5, speed_for_min_angle: 150.0, min_angle_deg: 1.8, max_angle_deg: 20.0 }
    }
}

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
    /// Fraction of pitch spin removed on take-off, from the base handling record.
    pub pitch_damping_on_take_off: f32,
    /// Body-roll record: heights (relative to the centre of mass) at which tyre forces act.
    pub wheel_long_force_height: f32,
    pub wheel_lat_force_height: f32,
    pub min_speed_for_drift_mph: f32,
    /// Base record +0x120..+0x12C: on entering a crash the world angular velocity's x, y, z grow
    /// by lanes 0..2 and the horizontal linear velocity by lane 3.
    pub crash_extra_velocity: [f32; 4],
    /// Collision record lane 1: scales the spin from car-vs-car contacts while crashing.
    pub car_angular_impulse_scale: f32,
}

impl CarAttribs {
    pub fn placeholder() -> Self {
        // Fallback values = the console's VehicleAttribs::VehicleBaseAttribs Construct defaults
        // (VehicleAttribs.cpp l.148-172: KF_MAX_SPEED 185, KF_DOWN_FORCE 40, KF_DOWN_FORCE_LIFT_CO 0.24,
        // KF_BRAKE_CURVE_PARAM_A/BC 0.01/5.5/5.5, KF_TIME_FOR_FULL_BRAKE_RECIP 1/1.5 s,
        // KF_LOW_SPEED_TYRE_FRICTION_TC 25, KF_LOW_SPEED_THROTTLE_TC 20, KF_ROLL_DAMPING_ON_TAKE_OFF 0.25,
        // KF_PITCH_DAMPING_ON_TAKE_OFF 0.7). Only used when the handling record is missing.
        CarAttribs {
            max_speed_mph: 185.0,
            down_force: 40.0,
            down_force_lift_co: 0.24,
            linear_drag: 0.1,
            magic_brake_turning: 1.0,
            magic_brake_straight: 1.0,
            brake_curve: [0.01, 5.5, 5.5],
            time_for_full_brake_recip: 1.0 / 1.5,
            low_speed_tyre_friction_tc: 25.0,
            low_speed_throttle_tc: 20.0,
            power_to_front: 0.0,
            power_to_rear: 1.0,
            // The console reads the RollDampingOnTakeOff lane (.z, record 0x60) and applies it as the
            // handbrake yaw damping in UpdateBrakesAndGetBrakingFactor (VehiclePhysics.cpp:7294+).
            yaw_damping_roll_take_off: 0.25,
            pitch_damping_on_take_off: 0.7,
            wheel_long_force_height: -0.2,
            wheel_lat_force_height: -0.055,
            min_speed_for_drift_mph: 40.0,
            crash_extra_velocity: [0.0, 0.3, 0.3, 0.3],
            car_angular_impulse_scale: 1.0,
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

/// The crash latch and its bookkeeping.
#[derive(Debug, Clone, Default)]
pub struct CrashState {
    pub crashing: bool,
    /// True on the step the crash began.
    pub crashed_this_frame: bool,
    /// What wrecked the car (None when crashed by other means, e.g. `force_crash`).
    pub kind: Option<WorldCrashKind>,
    /// Contact normal (out of the surface, towards the car) and the car point, world space.
    pub normal: Vec3,
    pub point: Vec3,
    pub speed_on_last_crash_mph: f32,
    pub time_crashing: f32,
    pub seconds_since_wall_contact: f32,
    pub contacting_wall: bool,
    pub clock: Option<CrashClock>,
    /// The crash clock ran out: the owner should put the car back on the road (`place_on_road`).
    pub finished: bool,
    /// Crashes since the car was made.
    pub count: u32,
    /// The last step's sensor contact response.
    pub last_contacts: ContactOutcome,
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
    /// Steering record for the pad steering model (`VehiclePhysics::UpdateSteering`). Set from the
    /// vault's steering record by the host; the default is the console's Construct values.
    pub steer_attribs: SteeringAttribs,
    /// `mvSteeringAngle..y` (UpdateSteering): the clamped steering wheel position, -1..1.
    pub steer_wheel: f32,
    /// `mvSteeringAngle..z`: the rate-limited integrator (also holds the previous step's wheel position).
    pub steer_integrator: f32,
    /// `mvLatDriftForceFactor..z` (UpdateSteering): the maximum steering lock this step, in degrees.
    pub steer_max_deg: f32,
    /// Front wheel steering angle (rad, positive = left).
    pub steer_angle: f32,
    pub crash_model: Option<crate::crash::CrashModel>,
    pub drift: Option<(DriftParams, DriftState)>,
    pub boost: Option<(BoostParams, BoostState)>,
    /// Running brake amount (0..1) that ramps with the pedal.
    pub brake_scale: f32,
    pub doing_burnout: bool,
    pub all_wheels_have_traction: bool,
    /// The freeze timers and latch (`freezing.rs`, `UpdateFreezing`). `freeze.time_standing_still` feeds the
    /// reverse gate.
    pub freeze: FreezeState,
    /// The handbrake latch of a car without drift parameters (a drifting car latches in `drift`).
    pub handbrake_latch: HandbrakeLatch,
    /// `mbIsOnStartLine` (+0x40), set by the host: freezes the car, and re-seats its velocity on the ground.
    pub on_start_line: bool,
    /// `mbForceFrozen` (+0x10F6), set by the host: holds the car still whatever else is happening.
    pub force_frozen: bool,
    /// `IsPlayerVehicleActuallyInShowtime()`, set by the host: showtime wakes a frozen car.
    pub actually_in_showtime: bool,
    pub speed_mph: f32,
    pub steps: u64,
    pub crash: CrashState,
    /// Box the head-on crash test measures the front face of (body frame, about the centre of mass).
    pub crash_box: CrashBox,
    /// Half the body box (`mHalfExtent`): where boost force acts, behind the centre of mass.
    pub half_extent: Vec3,
    /// Crash vulnerability factor (1 normally).
    pub vulnerability: f32,
    /// Player aftertouch input while crashing (`RaceCarPhysics::UpdateAftertouch`); set by the host.
    pub aftertouch: Option<crate::aftertouch::AftertouchHost>,
    /// What the last crash step's aftertouch asked for (aim direction, event-53 latch).
    pub aftertouch_out: Option<crate::aftertouch::AftertouchOutput>,
    /// `mbHadAirLastFrame` (+0x1351): whether the car was airborne on the previous step.
    pub had_air_last_frame: bool,
    /// `mbRollingInAir` (+0x13D8): latched once |right.y| passes the correction threshold in the air.
    pub rolling_in_air: bool,
    /// `mPitchYawRollFromTakeOff` (+0x13C0): pitch, yaw and roll rates snapshotted on the take-off frame
    /// after the take-off damp (VehiclePhysics.cpp:2353-2355). Zero while grounded.
    pub take_off_attitude: Vec3,
    /// `mvDampRollVel.x` (the lane parked by the take-off frame): per-frame roll bleed rate of the
    /// already-airborne roll-limit bleed, before the `* dt * 60` applied each frame (VehiclePhysics.cpp:2305).
    pub roll_bleed_rate: f32,
    /// `GetRollLimitOnTakeOff()` in turns (base record +0x5C, VehicleAttribs.cpp). Not carried in
    /// `CarAttribs` because the viewer builds that struct with a full literal; the record decode
    /// should set this from `RollLimitOnTakeOff`. Default: `KF_ROLL_LIMIT_ON_TAKE_OFF` = 1.0
    /// (VehicleAttribs.cpp:172).
    pub roll_limit_on_take_off: f32,
    /// Per-wheel surface grip (FL, FR, RL, RR): `GetSurfaceGrip` (VehiclePhysics.cpp:215-231) of the surface under
    /// each wheel, the friction-cap scale. The host fills it from `vehicle_sim::surface`; 1.0 is plain road.
    pub surface_grip: [f32; 4],
    /// The surface linear drag (VehiclePhysics.cpp:250-263) added to the car's drag while every wheel has
    /// traction (:8528). Host-filled; 0.0 when unknown.
    pub surface_linear_drag: f32,
    /// Per-wheel tyre damage (FL, FR, RL, RR) from spike strips; see `spikes.rs`. All intact on a new car.
    pub tyre_damage: [TyreDamage; 4],
    /// The NFS Most Wanted speedbreaker's handling blend (`SuspensionRacer::mGameBreaker`), 0..1, set by the host
    /// from `speedbreaker::SpeedBreaker::handling`: extra downforce, less drag, a 60 degree steering lock.
    pub speedbreaker: f32,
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
            steer_attribs: SteeringAttribs::default(),
            steer_wheel: 0.0,
            steer_integrator: 0.0,
            steer_max_deg: 0.0,
            steer_angle: 0.0,
            crash_model: None,
            drift: None,
            boost: None,
            brake_scale: 0.0,
            doing_burnout: false,
            all_wheels_have_traction: false,
            freeze: FreezeState::default(),
            handbrake_latch: HandbrakeLatch::new(),
            on_start_line: false,
            force_frozen: false,
            actually_in_showtime: false,
            speed_mph: 0.0,
            steps: 0,
            crash: CrashState { seconds_since_wall_contact: 1000.0, ..Default::default() },
            crash_box: CrashBox { min: -half_extent, max: half_extent },
            half_extent,
            vulnerability: 1.0,
            aftertouch: None,
            aftertouch_out: None,
            had_air_last_frame: false,
            rolling_in_air: false,
            take_off_attitude: Vec3::ZERO,
            roll_bleed_rate: 0.0,
            roll_limit_on_take_off: 1.0,
            surface_grip: [1.0; 4],
            surface_linear_drag: 0.0,
            tyre_damage: [TyreDamage::Intact; 4],
            speedbreaker: 0.0,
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

    /// `mbHandBrake`: the latched handbrake. Drifting cars latch in their drift state, the rest in `handbrake_latch`.
    fn handbrake(&self) -> bool {
        self.drift.as_ref().map_or(self.handbrake_latch.engaged, |(_, s)| s.handbrake)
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

    /// `UpdateEngine` (VehiclePhysics.cpp:6833) and, with `drive_wheels`, `ApplyEngineForcesOntoWheels`
    /// (VehiclePhysics.cpp:6937, behind `if (!mbFrozen)`). The frozen leg runs the engine alone and only
    /// re-arms the gear-change flags on the driving and crashing legs, as `UpdateDriving` does.
    fn update_engine(&mut self, c: Controls, dt: f32, drive_wheels: bool) {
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
        if drive_wheels {
            self.engine.allow_up = !self.land.has_air;
            self.engine.allow_down = !self.land.has_air;
        }
        let omega = self.wheels[RL].omega.min(self.wheels[RR].omega);
        let allow_reverse = allow_reverse_drive(self.freeze.time_standing_still, self.speed_mph);
        self.engine.update(EngineInput { wheel_angular_velocity: omega, gas: eg, brake: eb, handbrake: self.handbrake(), steering: c.steering, allow_reverse_drive: allow_reverse, forward_speed: fwd, dt });
        if !drive_wheels {
            return;
        }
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
            // VehiclePhysics.cpp:7294+ reads the record's RollDampingOnTakeOff lane (.z) and applies it
            // in the YAW slot (DampPitchYawRoll(0, yaw, 0)). Faithful to the shipped asm; the field name is
            // historical.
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
            self.wheels[i].update_velocity(dt, maxv, self.tyre_brake(i, factor), BRAKE_CAPACITY_SCALE, BRAKE_DECEL_SCALE, gas_released, in_reverse);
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
        // a punctured or blown tyre runs on reduced friction (spikes.rs); intact tyres are unchanged
        let axle = if a < 2 { self.front_tyre } else { self.rear_tyre };
        let (mut tyre_a, mut tyre_b) = (self.wheel_tyre(a, &axle), self.wheel_tyre(b, &axle));
        // MW speedbreaker: the front tyres grip harder the more the wheel is turned (`TuneWheelParams`)
        if a < 2 && self.speedbreaker > 0.0 {
            let k = crate::speedbreaker::handling::front_grip(self.speedbreaker, self.controls.steering);
            tyre_a = crate::spikes::scaled_traction(&tyre_a, k);
            tyre_b = crate::spikes::scaled_traction(&tyre_b, k);
        }
        let pa = &mut self.wheels[a] as *mut WheelDyn;
        let pb = &mut self.wheels[b] as *mut WheelDyn;
        let (ga, gb) = (self.surface_grip[a], self.surface_grip[b]);
        let wa = mk(&self.susp, pa, &tyre_a as *const TyreParams, a, ga);
        let wb = mk(&self.susp, pb, &tyre_b as *const TyreParams, b, gb);
        // the per-wheel enable selects the crash test on mbCrashing (VehiclePhysics.cpp:592-599)
        handle_wheel_pair_friction(&mut self.body, [wa, wb], roll, down_force, dt, most, self.crash.crashing, drifting, lh, th, 1.0);
    }

    fn drift_context(&self, dt: f32) -> DriftContext {
        let rear_both = self.susp.wheels[RL].contact.on_ground && self.wheels[RL].broken_adhesion && self.wheels[RR].broken_adhesion;
        DriftContext {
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
        }
    }

    /// Front wheel steering only (no drift forces): the drift model's steering when present,
    /// otherwise the simple rate model.
    fn update_steering_only(&mut self, c: Controls, dt: f32) {
        let ctx = self.drift_context(dt);
        if let Some((p, s)) = self.drift.as_mut() {
            let motion = Motion { lin_vel: self.body.lin, ang_vel: self.body.ang, force: Vec3::ZERO, torque: Vec3::ZERO };
            s.update_steering(p, &ctx, &motion, c.steering, c.gas, self.speed_mph);
            self.steer_angle = s.steer_angle;
            return;
        }
        self.update_steering_pad(c.steering, c.gas, dt);
    }

    /// Maximum drift steering angle (rad) from the velocity's angle to the car's forward axis
    /// (`VehiclePhysics::GetMaxSteeringAngleDuringDrift`, VehiclePhysics.cpp:2994). Uses last step's
    /// wheel position, as the console reads `mvSteeringAngle..y`.
    fn steer_drift_max_rad(&self) -> f32 {
        const DEG_TO_RAD: f32 = 0.017_453_292;
        let v = self.body.lin;
        let len = v.length();
        let unit = if len > 0.0 { v / len } else { Vec3::ZERO };
        let fwd_dot = unit.dot(self.body.z_axis()).clamp(-1.0, 1.0);
        let vel_angle = fwd_dot.acos();
        let max_rad = self.steer_attribs.max_angle_deg * DEG_TO_RAD;
        let mut r = (vel_angle * self.steer_wheel.abs() * 1.5).min(max_rad);
        if unit.dot(self.body.x_axis()) < 0.0 {
            r = -r;
        }
        r
    }

    /// The console's pad steering model: `VehiclePhysics::UpdateSteering` (VehiclePhysics.cpp:9100) with
    /// `lbIsSteeringWheel == false`, no drift state (`mu8DriftState == 0`, so the drift scale is 1).
    /// Steps: effective speed; maximum lock (a drift grow/shrink branch, the attribs max angle below
    /// 30 mph, and the `pow(x, 0.1)` falloff to the min angle up to MaxSpeed); then the rate-limited
    /// integrator, with the reaction speed-up while returning toward the input.
    /// Sets `steer_angle` (rad, positive = left), `steer_wheel`, `steer_integrator` and `steer_max_deg`.
    fn update_steering_pad(&mut self, steering: f32, gas: f32, dt: f32) {
        const DEG_TO_RAD: f32 = 0.017_453_292;   // flt_8208F5F4
        const RAD_TO_DEG: f32 = 57.295_78;       // flt_8208F5F8
        const HALF_DEG_RAD: f32 = 0.5 * DEG_TO_RAD;   // unk_82FB9090
        const REVERSE_SPEED_MPH: f32 = -5.0;     // flt_82094774
        const GAS_BLEND_SCALE: f32 = 0.1;        // flt_82004014
        const GAS_BLEND_BASE: f32 = 0.9;         // flt_82005450
        const LOW_SPEED_MPH: f32 = 30.0;         // flt_82004F5C
        const ANGLE_OVERSTEER: f32 = 1.5;        // flt_820945DC

        let sa = self.steer_attribs;
        let attrib_max_deg = sa.max_angle_deg;
        let attrib_max_rad = attrib_max_deg * DEG_TO_RAD;

        // 1) the previous wheel position starts the integrator (`lrReg.z = lrReg.y`).
        self.steer_integrator = self.steer_wheel;

        // 2) effective speed: |mph| scaled by the gas, unless braking backwards on the handbrake.
        let mut eff = self.speed_mph;
        if !(REVERSE_SPEED_MPH > eff && self.handbrake()) {
            eff = eff.abs() * (gas * GAS_BLEND_SCALE + GAS_BLEND_BASE);
        }

        // 3) the maximum lock this step.
        let rear_sliding = self.wheels[RL].broken_adhesion && self.wheels[RR].broken_adhesion;
        let drift_max_rad = self.steer_drift_max_rad();
        let side_speed = self.body.lin.dot(self.body.x_axis());
        let current_rad = self.steer_max_deg * DEG_TO_RAD;
        let max_deg = if rear_sliding && drift_max_rad.abs() > current_rad.abs() && 0.0 > side_speed * steering {
            // a. grow toward the drift max, 0.5 degrees a step.
            (current_rad + HALF_DEG_RAD).min(drift_max_rad.abs()) * RAD_TO_DEG
        } else if current_rad.abs() > attrib_max_rad.abs() {
            // b. shrink back toward the attribs max, 0.5 degrees a step.
            (current_rad - HALF_DEG_RAD) * RAD_TO_DEG
        } else if LOW_SPEED_MPH > eff {
            // c. full lock below 30 mph.
            attrib_max_deg
        } else {
            // d. the pow(x, 0.1) falloff from the attribs max angle to the min angle at MaxSpeed.
            let max_speed = self.attribs.max_speed_mph;
            let min_deg = sa.min_angle_deg;
            let t1 = (1.0 / (max_speed as f64 + 1.0)).powf(0.1) as f32;
            let inner = (eff - LOW_SPEED_MPH) * (max_speed / (max_speed - LOW_SPEED_MPH)) + 1.0;
            let t2 = (1.0 / inner as f64).powf(0.1) as f32;
            let frac = ((t2 - t1) / (1.0 - t1)).clamp(0.0, 1.0);
            (attrib_max_deg - min_deg) * frac + min_deg
        };
        self.steer_max_deg = max_deg;

        // 4) rate-limited integration toward the input (the pad path).
        let lock = if max_deg != 0.0 { max_deg } else { f32::EPSILON };
        let min_deg = sa.min_angle_deg;
        let reaction_per_sec = 1.0 / sa.time_for_lock;
        let deficit_deg = max_deg - self.steer_angle.abs() * RAD_TO_DEG;
        let exp = (deficit_deg / lock).exp();
        let mut step = reaction_per_sec * dt * exp * max_deg;
        step = step.max(-min_deg).min(min_deg);
        step /= lock;
        // a reversal back toward the input returns faster.
        let prev = self.steer_integrator;
        let returning = if prev > 0.0 { prev > steering } else { steering > prev };
        if returning {
            step *= sa.straight_reaction_bias;
        }
        let delta = (steering - self.steer_integrator).max(-step).min(step);
        self.steer_integrator += delta;
        let wheel = self.steer_integrator.clamp(-1.0, 1.0);
        self.steer_wheel = wheel;
        self.steer_angle = wheel * -(ANGLE_OVERSTEER * max_deg * DEG_TO_RAD);
    }

    /// Wreck the car now: drift and boost end, every wheel spins at the road speed, the speed is
    /// recorded, the crash-extra velocity factors are applied and the crash clock starts.
    /// `normal` points out of the surface hit, towards the car.
    pub fn set_crashing(&mut self, kind: Option<WorldCrashKind>, normal: Vec3, point: Vec3) {
        if self.crash.crashing {
            return;
        }
        if let Some((p, s)) = self.drift.as_mut() {
            *s = DriftState::new(p);
        }
        if let Some((_, s)) = self.boost.as_mut() {
            s.time_boosting = 0.0;
        }
        let fwd = self.forward_speed();
        for i in 0..4 {
            let w = &mut self.wheels[i];
            w.torque = 0.0;
            w.omega = fwd / self.susp.wheels[i].radius;
            w.broken_adhesion = false;
        }
        let speed_mph = self.body.lin.length() * MPS_TO_MPH;
        let f = self.attribs.crash_extra_velocity;
        self.body.ang += self.body.ang * Vec3::new(f[0], f[1], f[2]);
        self.body.lin.x += self.body.lin.x * f[3];
        self.body.lin.z += self.body.lin.z * f[3];
        self.crash = CrashState {
            crashing: true,
            crashed_this_frame: true,
            kind,
            normal,
            point,
            speed_on_last_crash_mph: speed_mph,
            time_crashing: 0.0,
            seconds_since_wall_contact: self.crash.seconds_since_wall_contact,
            contacting_wall: self.crash.contacting_wall,
            clock: Some(CrashClock::player_free_roam()),
            finished: false,
            count: self.crash.count + 1,
            last_contacts: self.crash.last_contacts,
        };
        self.land.crashing = true;
    }

    /// End the crash state (the original does this when the car is reset after a crash).
    pub fn clear_crashing(&mut self) {
        self.crash.crashing = false;
        self.crash.crashed_this_frame = false;
        self.crash.clock = None;
        self.crash.finished = false;
        self.land.crashing = false;
    }

    /// Put the car back on the road after a crash: upright on `road_point` (with surface normal
    /// `up`), facing `forward`, moving at `speed`, crash state cleared, wheels re-seated.
    pub fn place_on_road(&mut self, road_point: Vec3, up: Vec3, forward: Vec3, speed: f32) {
        let up = up.normalize_or_zero();
        let z = (forward - up * forward.dot(up)).normalize_or_zero();
        let x = up.cross(z);
        // drop anything still queued on the body before re-seating it
        self.body.calculate_new_velocity(0.0);
        self.body.rot = glam::Mat3::from_cols(x, up, z);
        self.body.pos = road_point + up * (self.rest_height() - TYRE_COMPRESSION_ALLOWANCE);
        self.body.lin = z * speed;
        self.body.ang = Vec3::ZERO;
        self.body.update_world_inertia();
        for w in &mut self.susp.wheels {
            w.pos = w.streamed;
            w.detached = false;
            w.contact = Default::default();
            w.has_traction = false;
        }
        self.susp.setup();
        for i in 0..4 {
            let w = &mut self.wheels[i];
            w.torque = 0.0;
            w.omega = speed / self.susp.wheels[i].radius;
            w.broken_adhesion = false;
            w.twisted = false;
        }
        // VehiclePhysics::Reset zeroes the steering state (pad integrator, wheel and the max-lock memory)
        self.steer_wheel = 0.0;
        self.steer_integrator = 0.0;
        self.steer_max_deg = 0.0;
        if let Some((p, s)) = self.drift.as_mut() {
            *s = DriftState::new(p);
        }
        if let Some((_, s)) = self.boost.as_mut() {
            s.time_boosting = 0.0;
        }
        self.land = LandingState { half_extent_y: self.land.half_extent_y, ..Default::default() };
        self.brake_scale = 0.0;
        self.steer_angle = 0.0;
        // the freeze timers and latch reset with the car (mbFrozen = false, +0x1060 .x/.y zeroed)
        self.freeze = FreezeState::default();
        self.clear_crashing();
    }

    /// The crash update: the driving phases run on a damped, spin-limited body with half the gas,
    /// no drift or boost, and a tyre scrub that rolls a sliding wreck.
    fn update_crashing(&mut self, dt: f32) {
        let c = self.controls;
        let k = DAMP_RATE_SCALE * dt;
        self.body.lin *= CRASH_LIN_DAMP.powf(k);
        self.body.ang *= CRASH_ANG_DAMP.powf(k);
        let rot = self.body.rot;
        let limit = Vec3::splat(MAX_CRASH_ANGULAR_VELOCITY);
        self.body.ang = rot * (rot.transpose() * self.body.ang).clamp(-limit, limit);

        self.update_in_air_stats(dt);
        self.apply_aftertouch(dt);
        self.speed_mph = self.forward_speed() * MPS_TO_MPH;
        let half = Controls { gas: c.gas * CRASH_GAS_SCALE, boost: false, ..c };
        self.body.update_world_inertia();
        let down = self.down_force();
        self.body.add_local_force(Vec3::new(0.0, -down, 0.0), Space::Body, Vec3::ZERO, Space::Body);
        self.update_engine(half, dt, true);
        self.body.calculate_new_velocity(dt);
        self.update_steering_only(half, dt);
        self.susp.update(&mut self.body, &mut self.land, dt);
        self.all_wheels_have_traction = self.susp.all_wheels_on_ground();
        // the wheels see the player's own pedals, not the halved gas
        self.update_wheels(Controls { boost: false, ..c }, dt);
        if CRASH_SCRUB_MASS > self.body.mass {
            for i in [RL, RR, FL, FR] {
                self.crash_scrub(i);
            }
        }
        self.body.calculate_new_velocity(dt);
        self.speed_mph = self.forward_speed() * MPS_TO_MPH;
        self.crash.crashed_this_frame = false;
        self.crash.contacting_wall = WALL_CONTACT_WINDOW > self.crash.seconds_since_wall_contact;
        self.crash.seconds_since_wall_contact += dt;
        self.crash.time_crashing += dt;
    }

    /// `UpdateAftertouch` @0x8262EBE8: the player's steering of the crashing car, from the host's
    /// camera basis and sticks plus this car's own air and ground state.
    fn apply_aftertouch(&mut self, dt: f32) {
        let Some(h) = self.aftertouch else {
            self.aftertouch_out = None;
            return;
        };
        let frame = crate::aftertouch::AftertouchFrame {
            is_crashing: true,
            actually_in_showtime: h.actually_in_showtime,
            player_in_showtime: h.player_in_showtime,
            bounce_boosting: h.bounce_boosting,
            time_in_air: self.land.time_without_traction,
            has_air: self.land.has_air,
            force_additive: h.force_additive,
            sixaxis_tilt: h.sixaxis_tilt,
            camera_x: h.camera_x,
            camera_z: h.camera_z,
            position: self.body.pos,
            linear_velocity: self.body.lin,
            above_ground_distance: self.land.above_ground.map(|g| g.vertical_distance),
            dt,
        };
        let out = crate::aftertouch::update_aftertouch(&h.controls, &frame);
        if let Some(f) = out.world_force {
            self.body.add_world_force(f);
        }
        for i in [out.roll_impulse, out.pitch_impulse].into_iter().flatten() {
            self.body.add_local_impulse(i.impulse, Space::World, i.at, Space::World);
        }
        self.aftertouch_out = Some(out);
    }

    /// A grounded wheel of a sliding wreck pushes sideways against the slide at a point up to 3 m
    /// below its contact (by speed): the torque that tips a sideways wreck into a roll.
    fn crash_scrub(&mut self, i: usize) {
        let w = &self.susp.wheels[i];
        if !(w.has_traction && w.contact.on_ground) || self.doing_burnout {
            self.wheels[i].omega *= CRASH_SPIN_DECAY;
            return;
        }
        let (p, n) = (w.contact.position, w.contact.normal);
        let v = self.body.lin + self.body.ang.cross(p - self.body.pos);
        let planar = v - n * v.dot(n);
        if !(planar.length_squared() > CRASH_SCRUB_MIN_PLANAR_SPEED_SQ) {
            return;
        }
        let lateral = n.cross(self.body.z_axis()).normalize_or_zero();
        let against = -planar.normalize();
        let weight = w.mass_on_wheel * GRAVITY;
        let scale = v.length().min(CRASH_SCRUB_SPEED_FOR_MAX_ROLL) / CRASH_SCRUB_SPEED_FOR_MAX_ROLL;
        let mut at = p;
        at.y -= CRASH_SCRUB_MAX_HEIGHT_OFFSET * scale;
        let friction = lateral * (lateral.dot(against) * weight * CRASH_SCRUB_LATERAL_FRICTION);
        self.body.add_world_torque((at - self.body.pos).cross(friction));
        self.body.add_world_force(friction * CRASH_SCRUB_LINEAR_FORCE_SCALE);
    }

    /// Advance one fixed step with the old sampled-box body contacts (`crash_model`, if any).
    pub fn step(&mut self, dt: f32, world: WorldRay) {
        self.step_with_contacts(dt, world, None);
    }

    /// Advance one fixed step. With `contacts`, the car body meets the world through its
    /// deformation sensors (the original's model, `contact.rs`) and world crashes are detected.
    pub fn step_with_contacts(&mut self, dt: f32, world: WorldRay, contacts: Option<(&mut dyn Crumple, SphereQuery)>) {
        self.road_contacts(world);
        self.update_tyre_damage(dt);
        // Order as `VehiclePhysics::Update` (VehiclePhysics.cpp:9564-9610): UpdateFreezing, then the
        // start-line re-seat, then UpdateHandBrake, then the frozen / crashing / driving split.
        self.update_freezing(dt);
        if self.on_start_line {
            if let Some(g) = self.land.above_ground {
                // VehiclePhysics.cpp:9596-9603: unfreeze, and keep only the velocity along the ground normal.
                self.freeze.frozen = false;
                self.body.lin = g.normal * self.body.lin.dot(g.normal);
            }
        }
        self.update_handbrake_latch(dt);
        if self.freeze.frozen {
            // The engine-only leg (VehiclePhysics.cpp:9612-9622): no drive onto the wheels, no crash or
            // driving update. TimeCrashing keeps running while the car is crashing and frozen.
            let c = self.controls;
            self.update_engine(c, dt, false);
            if self.crash.crashing {
                self.crash.time_crashing += dt;
            } else {
                self.crash.time_crashing = 0.0;
            }
        } else if self.crash.crashing {
            self.update_crashing(dt);
        } else {
            self.update_driving(dt);
        }

        // outside the vehicle update: gravity, contacts, transform, post-simulation. The console has no
        // separate gravity term (weight enters through the suspension and wheel forces), and
        // UpdateSuspensionPostSimulation returns at once while mbFrozen (VehiclePhysics.cpp:5460), so a
        // frozen car neither falls nor is pushed back up.
        let frozen = self.freeze.frozen;
        if !frozen {
            self.body.lin.y -= GRAVITY * dt;
        }
        let pass = contacts.map(|(crumple, query)| self.world_contacts(crumple, query, dt));
        self.body.integrate_transform(dt);
        self.land.crashing = self.crash.crashing;
        if !frozen {
            self.susp.post_simulation(&mut self.body, &mut self.land, dt);
        }
        if let Some(pass) = &pass {
            contact::resolve_penetration(&mut self.body, pass);
        } else if let Some(mut cm) = self.crash_model.take() {
            let inertia = Vec3::ONE / self.body.local_inv_inertia;
            let rot = Quat::from_mat3(&self.body.rot).normalize();
            let (mut pos, mut lin, mut ang) = (self.body.pos, self.body.lin, self.body.ang);
            cm.resolve(self.body.mass, inertia, self.steps, &mut pos, rot, &mut lin, &mut ang, world);
            self.body.pos = pos;
            self.body.lin = lin;
            self.body.ang = ang;
            self.crash_model = Some(cm);
        }
        if self.crash.crashing {
            let mph = self.forward_speed() * MPS_TO_MPH;
            let spin = self.body.ang.length();
            if let Some(clock) = self.crash.clock.as_mut() {
                if clock.tick(dt, mph, spin) {
                    self.crash.finished = true;
                }
            }
        }
        self.steps += 1;
    }

    /// Body contacts through the sensors, with the world crash test before the response.
    fn world_contacts(&mut self, crumple: &mut dyn Crumple, query: SphereQuery, dt: f32) -> contact::ContactPass {
        // the original validates a driving car's contacts (kerbs and ramps are driven over); a crashing car keeps all
        let filter = ContactFilter { wheel_plane_y: self.wheel_plane_y(), ignore_below_wheel_plane: false };
        let frame = (!self.crash.crashing).then(|| self.validation_frame(dt));
        let pass = contact::gather_validated(&self.body, crumple, query, dt, filter, frame.as_ref());
        if !self.crash.crashing {
            let candidates: Vec<WorldContact> = pass.latched.iter().map(|c| WorldContact { point_on_car: c.point_on_car, point_on_world: c.point_on_world, normal: c.normal }).collect();
            if let Some((kind, c)) = first_world_crash(&self.body, &self.crash_box, self.vulnerability, &candidates, dt) {
                self.set_crashing(Some(kind), c.normal, c.point_on_car);
            }
        }
        let out = contact::apply_world(&mut self.body, crumple, &pass, dt, self.crash.crashing);
        self.land.num_world_collisions = out.world_collisions;
        if out.world_collisions > 0 {
            self.crash.seconds_since_wall_contact = 0.0;
        }
        self.crash.last_contacts = out;
        pass
    }

    /// What `validate` reads of the car this step (`CalculateNewWheelPlane`, `GetHeightAboveRoad`, the above-ground test).
    fn validation_frame(&self, dt: f32) -> crate::validate::CarFrame {
        let up = self.body.y_axis();
        let mut road = Vec::new();
        // the wheels' plane: the contact whose wheel bottom sits lowest above it; any detached wheel voids it
        let (mut best, mut best_at, mut any, mut detached) = (1000.0_f32, Vec3::ZERO, false, false);
        for w in &self.susp.wheels {
            detached |= w.detached;
            if !w.contact.line_test_valid {
                continue;
            }
            any = true;
            if w.contact.normal.dot(up) > crate::validate::ROAD_UP_DOT_MIN {
                road.push((w.contact.position, w.contact.normal));
            }
            if w.contact.on_ground {
                best = 0.0;
                best_at = w.contact.position;
                continue;
            }
            let bottom = self.body.pos + self.body.rot * Vec3::new(w.pos.x, w.pos.y - w.radius, w.pos.z);
            let h = (bottom - w.contact.position).dot(up);
            if !(h > best) {
                best = h;
                best_at = w.contact.position;
            }
        }
        crate::validate::CarFrame {
            pos: self.body.pos,
            x: self.body.x_axis(),
            y: up,
            z: self.body.z_axis(),
            lin: self.body.lin,
            dt,
            speed_mph: self.speed_mph,
            road,
            wheel_plane: (any && !detached).then_some((best_at, best.max(0.0))),
            above_ground: self.land.above_ground.map(|g| (g.position, g.normal)),
            anchor: self.body.pos + self.body.rot * self.susp.wheels[crate::suspension::FL].streamed,
            box_min: self.crash_box.min,
            box_max: self.crash_box.max,
            airborne: self.land.has_air,
        }
    }

    /// Body-frame height of the tyres' contact plane at rest.
    pub fn wheel_plane_y(&self) -> f32 {
        self.susp.wheels.iter().map(|w| w.streamed.y - w.radius).fold(f32::MAX, f32::min)
    }

    /// `VehiclePhysics::UpdateInAirBehaviour` (@0x825D0BE8, VehiclePhysics.cpp:2212-2472 and the
    /// shared tail to ~2480). Runs once per step after the wheels, before the velocity drain
    /// (C++ call site VehiclePhysics.cpp:8508).
    ///
    /// `steering` is the (drift-shaped) `mfSteering` of the controls copy (`lpControls`).
    ///
    /// Three cooperating parts, as in the original:
    /// 1. Take-off frame (`!had_air_last_frame`, C++ :2259): damp the pitch by the authored
    ///    `PitchDampingOnTakeOff`, damp the roll by `1 - rollFactor` where the roll factor ramps with
    ///    |right.y| (level car: full roll removal; car on its side: roll kept), clamp the surviving
    ///    roll rate to `RollLimitOnTakeOff` turns, and snapshot pitch/yaw/roll.
    /// 2. Already airborne (C++ :2368+): latch `rolling_in_air` past the threshold; once rolled back
    ///    near level and right-side up, assist the roll against the player's steering; then bleed
    ///    the roll rate down at the take-off-parked rate while it keeps its take-off sign.
    /// 3. Shared tail (C++ :2421+): per-axis restoring torque towards the velocity (climb) or a
    ///    proportional angular bleed (dive).
    ///
    /// The dive branches also bleed the pending `mTotalTorque` and `mTotalAngularImpulse`
    /// accumulators (via `Body::pending_torque_mut` / `pending_angular_impulse_mut`). The yaw damp on take-off is the literal 0 in C++ (VehiclePhysics.cpp:2305-2309) so it is
    /// not read; `GetYawDampingOnTakeOff`/`GetRollDampingOnTakeOff` only feed a console assert.
    /// The wheel FF spring coefficient reset (C++ :2481) has no Rust counterpart.
    fn update_in_air_behaviour(&mut self, steering: f32, dt: f32) {
        // C++ gate (:2243-2245): on the ground the whole controller is a no-op apart from clearing state.
        if !self.land.has_air {
            self.take_off_attitude = Vec3::ZERO;
            self.rolling_in_air = false;
            return;
        }

        let right = self.body.x_axis();
        let up = self.body.y_axis();
        let at = self.body.z_axis();
        // C++ lvfRollVelocity (:2254), computed before the branch and not refreshed inside it.
        let roll_velocity = self.body.ang.dot(at);

        if !self.had_air_last_frame {
            // ----- A) take-off frame (C++ :2259-2357) -----
            let pitch_damping = self.attribs.pitch_damping_on_take_off;

            // Roll factor: |right.y| is 0 level, 1 on its side (C++ :2283-2300).
            let abs_right_y = right.y.abs();
            let roll_factor = if IN_AIR_X_AXIS_Y_FULL_DAMP >= abs_right_y {
                IN_AIR_MIN_ROLL_FACTOR * (abs_right_y / IN_AIR_X_AXIS_Y_FULL_DAMP)
            } else if IN_AIR_X_AXIS_Y_NO_DAMP >= abs_right_y {
                IN_AIR_MIN_ROLL_FACTOR
                    + (1.0 - IN_AIR_MIN_ROLL_FACTOR)
                        * ((abs_right_y - IN_AIR_X_AXIS_Y_FULL_DAMP) / (IN_AIR_X_AXIS_Y_NO_DAMP - IN_AIR_X_AXIS_Y_FULL_DAMP))
            } else {
                1.0
            };

            // Parked roll-bleed rate for the rest of the jump (C++ :2305-2308).
            let base_roll_bleed = IN_AIR_YAW_DAMP_TARGET + (IN_AIR_YAW_DAMP_MIN - IN_AIR_YAW_DAMP_TARGET) * roll_factor;
            self.roll_bleed_rate = base_roll_bleed * IN_AIR_DAMP_BLEND_RATE * dt;

            // DampPitchYawRoll(pitch, yaw = literal 0, roll = 1 - factor) (C++ :2332, body helper of
            // ExternalPhysicsBody::DampPitchYawRoll, ExternalPhysicsBody.cpp:1387).
            let roll_damping = 1.0 - roll_factor;
            self.body.damp_pitch_yaw_roll(pitch_damping, 0.0, roll_damping, dt);

            // Roll-rate limit: RollLimitOnTakeOff turns * 2 * PI (C++ :2340-2347), applied by removing the
            // excess along the forward axis.
            let max_roll_velocity = self.roll_limit_on_take_off * IN_AIR_REVS_TO_HALF_TURNS * IN_AIR_PI;
            let pitch_snapshot = self.body.ang.dot(right);
            let yaw_snapshot = self.body.ang.dot(up);
            let mut roll_snapshot = self.body.ang.dot(at);
            if roll_snapshot.abs() > max_roll_velocity {
                let clamped = max_roll_velocity * in_air_select_sign(roll_snapshot);
                self.body.ang -= at * (roll_snapshot - clamped);
                roll_snapshot = clamped;
            }
            self.take_off_attitude = Vec3::new(pitch_snapshot, yaw_snapshot, roll_snapshot);
        } else {
            // ----- B) already airborne (C++ :2362-2410) -----
            let abs_right_y = right.y.abs();
            if abs_right_y > IN_AIR_MIN_ROLL_TO_ALLOW_CORRECTION {
                self.rolling_in_air = true;
            }

            // Landing assist (C++ :2373-2392): rolled, back inside the roll threshold, right way up,
            // and steering against the roll.
            if self.rolling_in_air && IN_AIR_MIN_ROLL_TO_ALLOW_CORRECTION > abs_right_y && up.y > 0.0 {
                // `fcmpu` against 0 first, so a dead stick yields 0.0 (C++ :2380-2383).
                let steer_sign = if steering == 0.0 {
                    0.0
                } else if steering >= 0.0 {
                    1.0
                } else {
                    -1.0
                };
                if in_air_select_sign(roll_velocity) != steer_sign {
                    let assist = steering.abs() * IN_AIR_LANDING_ASSIST_DAMPING * dt * DAMP_RATE_SCALE;
                    self.body.ang -= at * (roll_velocity * assist);
                }
            }

            // Roll-limit bleed (C++ :2396-2410): while the car still rolls the way it did at take-off.
            let current_roll = self.body.ang.dot(at);
            if in_air_select_sign(self.take_off_attitude.z) == in_air_select_sign(current_roll) {
                let rate = self.roll_bleed_rate * dt * DAMP_RATE_SCALE;
                let step = rate.min(current_roll.abs()) * in_air_select_sign(current_roll);
                self.body.ang -= at * step;
            }
        }

        // ----- shared tail (C++ :2421+) -----
        let lin = self.body.lin;
        let lin_dot_z = lin.dot(at);
        let lin_dot_x = lin.dot(right);
        let vel_z_axis = at * lin_dot_z;
        let vel_x_axis = right * lin_dot_x;
        let mass = self.body.mass;

        // PITCH axis (about body x): climbing -> torque towards the velocity, minus a rate brake;
        // diving -> proportional bleed of the pitch rate (C++ :2426-2455).
        if vel_z_axis.y > 0.0 {
            let dir = if lin_dot_z >= 0.0 { at } else { -at };
            let lin_in_plane = lin - vel_x_axis;
            let alignment = lin_in_plane.cross(right).dot(dir);
            let pitch_velocity = self.body.ang.dot(right);
            let torque = right * (alignment * (mass * IN_AIR_ALIGN_TORQUE_SCALE));
            let torque_damp = right * (pitch_velocity * (mass * IN_AIR_RATE_TORQUE_SCALE));
            self.body.add_world_torque(torque - torque_damp);
        } else {
            let factor = dt / IN_AIR_ANG_BLEED_TIME;
            let pitch_velocity = right.dot(self.body.ang);
            if pitch_velocity * lin_dot_z > 0.0 {
                self.body.ang -= right * (pitch_velocity * factor);
            }
            // Pending accumulators, same gate on the Z-axis velocity dot (C++ :2456-2466).
            let pitch_torque = right.dot(*self.body.pending_torque_mut());
            if pitch_torque * lin_dot_z > 0.0 {
                *self.body.pending_torque_mut() -= right * (pitch_torque * factor);
            }
            let pitch_impulse = right.dot(*self.body.pending_angular_impulse_mut());
            if pitch_impulse * lin_dot_z > 0.0 {
                *self.body.pending_angular_impulse_mut() -= right * (pitch_impulse * factor);
            }
        }

        // ROLL axis (about body z), skipped when the take-off roll snapshot is large (a deliberate
        // barrel roll is left alone) (C++ :2472-2510).
        if IN_AIR_TAKEOFF_ROLL_GATE > self.take_off_attitude.z.abs() {
            if vel_x_axis.y > 0.0 {
                let dir = if lin_dot_x >= 0.0 { right } else { -right };
                let lin_in_plane = lin - vel_z_axis;
                let roll_rate = self.body.ang.dot(at);
                let alignment = lin_in_plane.cross(at).dot(dir);
                let torque = at * (alignment * (mass * IN_AIR_ALIGN_TORQUE_SCALE));
                let torque_damp = at * (roll_rate * (mass * IN_AIR_RATE_TORQUE_SCALE));
                self.body.add_world_torque(torque - torque_damp);
            } else {
                let factor = dt / IN_AIR_ANG_BLEED_TIME;
                // NOTE the console's asymmetry: the roll bleed gates on the Z-axis velocity dot (C++ :2499-2500).
                let roll_rate = at.dot(self.body.ang);
                if roll_rate * lin_dot_z > 0.0 {
                    self.body.ang -= at * (roll_rate * factor);
                }
                // Pending accumulators, same gate on the Z-axis velocity dot (C++ :2502-2513).
                let roll_torque = at.dot(*self.body.pending_torque_mut());
                if roll_torque * lin_dot_z > 0.0 {
                    *self.body.pending_torque_mut() -= at * (roll_torque * factor);
                }
                let roll_impulse = at.dot(*self.body.pending_angular_impulse_mut());
                if roll_impulse * lin_dot_z > 0.0 {
                    *self.body.pending_angular_impulse_mut() -= at * (roll_impulse * factor);
                }
            }
        }
    }

    /// The driving update (everything the vehicle does when it is not crashing).
    /// `UpdateFreezing` (VehiclePhysics.cpp:6761, see `freezing.rs`): the timers and latch, then the
    /// velocity of a frozen car is zeroed (VehiclePhysics.cpp:6821-6826).
    fn update_freezing(&mut self, dt: f32) {
        let c = self.controls;
        // `mfSpeedMPH` (the forward speed the reverse gate and the handbrake's stop test read). The
        // console's copy is the previous step's splat; this is the current value, taken before the zeroing.
        self.speed_mph = self.forward_speed() * MPS_TO_MPH;
        // max |mIntegrationVariables.x| over the four wheels (VehiclePhysics.cpp:6766-6772)
        let max_wheel_spin = self.wheels.iter().fold(0.0f32, |m, w| m.max(w.omega.abs()));
        let inputs = FreezeInputs {
            gas: c.gas,
            brake: c.brake,
            handbrake: if c.handbrake { 1.0 } else { 0.0 },
            boost: c.boost,
            on_start_line: self.on_start_line,
            actually_in_showtime: self.actually_in_showtime,
            force_frozen: self.force_frozen,
        };
        if self.freeze.update(dt, max_wheel_spin, self.body.lin, self.body.ang, &inputs) {
            self.body.lin = Vec3::ZERO;
            self.body.ang = Vec3::ZERO;
        }
    }

    /// `UpdateHandBrake` (VehiclePhysics.cpp:3180, `drift::HandbrakeLatch`). Runs every step, whether the
    /// car is frozen, crashing or driving, as the console calls it from `Update` (VehiclePhysics.cpp:9610).
    /// A drifting car latches in its drift state; the rest latch in `handbrake_latch`.
    fn update_handbrake_latch(&mut self, dt: f32) {
        let input = if self.controls.handbrake { 1.0 } else { 0.0 };
        let speed_mph = self.speed_mph;
        match self.drift.as_mut() {
            Some((_, s)) => s.update_handbrake(dt, input, speed_mph),
            None => self.handbrake_latch.update(dt, input, speed_mph, false),
        }
    }

    fn update_driving(&mut self, dt: f32) {
        let was_airborne = self.land.has_air;
        self.update_in_air_stats(dt);
        // `mbHadAirLastFrame <- mbHasAir` at the top of UpdateInAirStats (VehiclePhysics.cpp:6703).
        self.had_air_last_frame = was_airborne;
        let fwd = self.forward_speed();
        self.speed_mph = fwd * MPS_TO_MPH;
        let mut c = self.controls;

        // drift: control remap, run on last step's wheel states (the handbrake latch ran in step_with_contacts)
        let mut drift_ctx_controls = None;
        if let Some((p, s)) = self.drift.as_mut() {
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
                // the wheelie test dots the forward axis with the rear-left road contact normal (VehiclePhysics.cpp:2755)
                ground_normal: self.susp.wheels[RL].contact.normal,
                ang_vel: self.body.ang,
            };
            // the force acts at (0, height offset, -half extent z) in the body's own frame (`AddLocalForce(force, WORLD_SPACE,
            // position, BODY_SPACE)`): behind the centre of mass, so it also pitches the car by `height offset * force`
            let hl = self.half_extent.z;
            let out = s.update(p, &ctx, c.boost, |h| Vec3::new(0.0, h, -hl));
            self.body.ang = out.ang_vel;
            if out.wheelie_limited {
                // the wheelie limit also bleeds mTotalTorque and mTotalAngularImpulse (VehiclePhysics.cpp:2757-2769)
                let right = self.body.x_axis();
                let t = self.body.pending_torque_mut();
                *t = crate::boost::wheelie_bleed(right, *t);
                let l = self.body.pending_angular_impulse_mut();
                *l = crate::boost::wheelie_bleed(right, *l);
            }
            self.body.add_local_force(out.force, Space::World, out.arm, Space::Body);
        }

        self.update_engine(c, dt, true);
        self.body.calculate_new_velocity(dt);

        // steering and drift
        let ctx = self.drift_context(dt);
        if let Some((p, s)) = self.drift.as_mut() {
            let m = drift_ctx_controls.unwrap();
            let mut motion = Motion { lin_vel: self.body.lin, ang_vel: self.body.ang, force: Vec3::ZERO, torque: Vec3::ZERO };
            s.update_steering(p, &ctx, &motion, m.steering, m.gas, self.speed_mph);
            s.update_drift(p, &ctx, &mut motion, &m, self.speed_mph);
            self.body.lin = motion.lin_vel;
            self.body.ang = motion.ang_vel;
            self.body.add_world_force(motion.force);
            self.body.add_world_torque(motion.torque);
            self.steer_angle = s.steer_angle;
        } else {
            // UpdateSteering(lCopy.mfSteering, lCopy.mfGas, dt, pad) (VehiclePhysics.cpp:8489)
            self.update_steering_pad(c.steering, c.gas, dt);
        }
        // MW speedbreaker: whichever model steered, the angle is pulled toward the raw input at a 60 degree lock
        // (`DoSteering`'s tail); a right (+1) input is a negative angle here.
        if self.speedbreaker > 0.0 {
            self.steer_angle = crate::speedbreaker::handling::steer_angle(self.steer_angle, c.steering, self.speedbreaker, -1.0);
        }

        // suspension and wheels
        self.susp.update(&mut self.body, &mut self.land, dt);
        self.all_wheels_have_traction = self.susp.all_wheels_on_ground();
        for i in 0..4 {
            // the road-contact mass and the wheel's own sprung mass drive the tyre load
            let _ = i;
        }
        self.update_wheels(c, dt);
        // UpdateWheels -> UpdateInAirBehaviour -> CalculateNewVelocity (VehiclePhysics.cpp:8505-8510).
        self.update_in_air_behaviour(c.steering, dt);
        self.body.calculate_new_velocity(dt);

        // MW speedbreaker: extra weight along the body's up axis, in the air too (`OnTaskSimulate`)
        if self.speedbreaker > 0.0 {
            let up = self.body.y_axis();
            self.body.add_world_force(crate::speedbreaker::handling::downforce(self.speedbreaker, self.body.mass, up));
        }
        // linear drag (not while airborne): F = -drag * |v| * v
        if !self.land.has_air {
            let drag = self.boost.as_ref().filter(|(_, s)| s.time_boosting > 0.0).map_or(self.attribs.linear_drag, |_| self.attribs.linear_drag);
            // MW speedbreaker: a quarter of the car's own drag (`drag_pct`); the surface's drag is unchanged
            let drag = drag * crate::speedbreaker::handling::drag_scale(self.speedbreaker);
            // the surface's drag joins only when all four wheels have traction (VehiclePhysics.cpp:8528)
            let all_traction = (0..4).all(|i| self.susp.wheels[i].contact.on_ground && self.susp.wheels[i].has_traction);
            let drag = drag + if all_traction { self.surface_linear_drag } else { 0.0 };
            let speed = self.body.lin.length();
            if speed > f32::EPSILON {
                self.body.add_world_force(-self.body.lin * (drag * speed));
            }
        }
        self.body.calculate_new_velocity(dt);

        self.crash.contacting_wall = WALL_CONTACT_WINDOW > self.crash.seconds_since_wall_contact;
        self.crash.seconds_since_wall_contact += dt;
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

    /// Boost force acts at a point behind the centre of mass in the body's own frame; passed as a world point it made a
    /// lever arm as long as the car's distance from the world origin and spun the car at hundreds of rad/s. The world is
    /// thousands of metres across, so the car starts far from the origin here.
    #[test]
    fn boosting_far_from_the_origin_accelerates_the_car_without_spinning_it() {
        use crate::boost::{BoostParams, BoostState};
        let mut c = coupe(0.6);
        c.body.pos = Vec3::new(2040.0, 0.6, -1060.0);
        c.boost = Some((
            BoostParams { max_speed_mph: 185.0, acceleration: 14.0, kick_acceleration: 15.0, kick_max_start_speed_mph: 100.0, kick_min_time: 0.75, kick_max_time: 1.0, height_offset: 0.0, kick_height_offset: 0.0, half_length: 2.0 },
            BoostState::new(),
        ));
        let g = flat(0.0);
        c.controls = Controls { gas: 1.0, boost: true, ..Default::default() };
        let mut worst_spin: f32 = 0.0;
        let mut worst_up: f32 = 0.0;
        for _ in 0..60 * 4 {
            c.step(1.0 / 60.0, &g);
            worst_spin = worst_spin.max(c.body.ang.length());
            worst_up = worst_up.max(c.body.lin.y.abs());
        }
        assert!(c.body.lin.length() > 25.0, "boost should accelerate the car: {}", c.body.lin.length());
        assert!(worst_spin < 2.0, "the car spun at {worst_spin} rad/s");
        assert!(worst_up < 2.0, "the car was thrown up at {worst_up} m/s");
        assert!(c.body.y_axis().y > 0.98);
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
mod crash_tests {
    use super::*;
    use crate::contact::{Crumple, WorldTouch, AXES, NUM_DIRECTIONS};

    /// Six car-sized sensors that absorb a fixed share.
    struct Ring(Vec<Vec3>);

    impl Crumple for Ring {
        fn sensor_count(&self) -> usize {
            self.0.len()
        }
        fn sensor_centre(&self, i: usize) -> Vec3 {
            self.0[i]
        }
        fn sensor_radius(&self, _: usize) -> f32 {
            0.45
        }
        fn absorb(&mut self, _: usize, local: Vec3, _: f32, _: f32, _: f32, crashing: bool) -> [f32; NUM_DIRECTIONS] {
            let keep = if crashing { 0.5 } else { 0.8 };
            let mut out = [0.0; NUM_DIRECTIONS];
            for d in 0..NUM_DIRECTIONS {
                out[d] = local.dot(AXES[d]).max(0.0) * keep;
            }
            out
        }
    }

    fn ring() -> Ring {
        let mut v = Vec::new();
        for z in [-1.9f32, 0.0, 1.9] {
            for x in [-0.55f32, 0.55] {
                v.push(Vec3::new(x, 0.1, z));
            }
        }
        Ring(v)
    }

    fn coupe() -> Car {
        let wheels = [Vec3::new(-0.788, -0.434, 1.299), Vec3::new(0.788, -0.434, 1.299), Vec3::new(-0.78, -0.434, -1.38), Vec3::new(0.78, -0.434, -1.38)];
        let mut c = Car::new(SuspensionAttribs::placeholder(), wheels, [0.325; 4], Vec3::new(0.925, 0.578, 2.322), Vec3::ZERO, Vec3::new(0.0, 0.72, 0.0), EngineAttribs::placeholder(), CarAttribs::placeholder(), TyreParams::placeholder_front(), TyreParams::placeholder_rear());
        c.crash_box = CrashBox { min: Vec3::new(-1.0, -0.6, -2.35), max: Vec3::new(1.0, 0.7, 2.35) };
        c
    }

    fn ground(o: [f32; 3], d: [f32; 3], max: f32) -> Option<(f32, [f32; 3])> {
        if d[1] >= -1e-6 {
            return None;
        }
        let t = -o[1] / d[1];
        (t >= 0.0 && t <= max).then_some((t, [0.0, 1.0, 0.0]))
    }

    /// Flat ground plus a wall `z = wall_z` facing back down the road.
    fn world(wall_z: f32) -> impl Fn(Vec3, f32) -> Vec<WorldTouch> {
        move |c: Vec3, r: f32| {
            let mut v = Vec::new();
            if wall_z - c.z < r {
                v.push(WorldTouch { point: Vec3::new(c.x, c.y, wall_z), normal: Vec3::NEG_Z, tri: None });
            }
            if c.y < r {
                v.push(WorldTouch { point: Vec3::new(c.x, 0.0, c.z), normal: Vec3::Y, tri: None });
            }
            v
        }
    }

    fn settled() -> Car {
        let mut c = coupe();
        let mut r = ring();
        let w = world(1e9);
        for _ in 0..180 {
            c.step_with_contacts(1.0 / 60.0, &ground, Some((&mut r, &w)));
        }
        c
    }

    fn drive_into_wall(speed: f32) -> (Car, f32) {
        let mut c = settled();
        c.body.lin = Vec3::new(0.0, 0.0, speed);
        for w in &mut c.wheels {
            w.omega = speed / 0.325;
        }
        c.controls.gas = 1.0;
        let wall_z = c.body.pos.z + 2.35 + speed * 0.2;
        let mut r = ring();
        let w = world(wall_z);
        for _ in 0..90 {
            c.step_with_contacts(1.0 / 60.0, &ground, Some((&mut r, &w)));
            assert!(c.body.pos.is_finite());
            assert!(c.body.pos.z + 1.9 + 0.45 <= wall_z + 0.02, "through the wall at {}", c.body.pos.z);
            if c.crash.crashing {
                break;
            }
        }
        (c, wall_z)
    }

    #[test]
    fn a_wall_at_30_metres_per_second_stops_the_car_without_a_crash() {
        let (c, _) = drive_into_wall(30.0);
        assert!(!c.crash.crashing);
        assert!(c.forward_speed() < 5.0, "still {}", c.forward_speed());
        assert!(c.body.y_axis().y > 0.95);
    }

    #[test]
    fn a_wall_at_45_metres_per_second_is_a_head_on_crash_that_ends_and_resets() {
        let (mut c, wall_z) = drive_into_wall(45.0);
        assert!(c.crash.crashing, "no crash, speed {}", c.forward_speed());
        assert_eq!(c.crash.kind, Some(WorldCrashKind::HeadOn));
        // a head-on needs >= 40.5 m/s along the normal, i.e. >= 90.6 mph
        assert!(c.crash.speed_on_last_crash_mph >= 90.5, "crash at {} mph, now {} m/s", c.crash.speed_on_last_crash_mph, c.forward_speed());
        let mut r = ring();
        let w = world(wall_z);
        let mut steps = 0;
        while !c.crash.finished {
            c.step_with_contacts(1.0 / 60.0, &ground, Some((&mut r, &w)));
            assert!(c.body.pos.is_finite());
            steps += 1;
            assert!(steps < 60 * 20, "crash never ends");
        }
        let t = steps as f32 / 60.0;
        assert!(t > 3.5, "crash too short: {t}");
        c.place_on_road(Vec3::new(0.0, 0.0, 0.0), Vec3::Y, Vec3::Z, 0.0);
        c.controls = Controls::default();
        assert!(!c.crash.crashing && !c.crash.finished);
        let w = world(1e9);
        for _ in 0..120 {
            c.step_with_contacts(1.0 / 60.0, &ground, Some((&mut r, &w)));
        }
        assert!((c.body.pos.y - c.rest_height()).abs() < 0.03, "reset car settles: {}", c.body.pos.y);
        assert!(c.body.lin.length() < 0.2);
    }

    #[test]
    fn a_sliding_wreck_rolls_over() {
        let mut c = settled();
        c.set_crashing(None, Vec3::Y, c.body.pos);
        assert!(c.crash.crashing);
        c.body.lin = Vec3::new(25.0, 0.0, 0.0);
        let mut r = ring();
        let w = world(1e9);
        let mut min_up: f32 = 1.0;
        for _ in 0..120 {
            c.step_with_contacts(1.0 / 60.0, &ground, Some((&mut r, &w)));
            min_up = min_up.min(c.body.y_axis().y);
            assert!(c.body.pos.is_finite());
            assert!(c.body.ang.length() < 6.5 * 1.8, "spin over the per-axis clamp: {}", c.body.ang);
        }
        assert!(min_up < 0.5, "a 25 m/s sideways wreck should tip over (min up.y {min_up})");
    }

    #[test]
    fn crash_extra_velocity_raises_horizontal_speed_by_the_factor() {
        let mut c = settled();
        c.body.lin = Vec3::new(3.0, -1.0, 40.0);
        c.set_crashing(None, Vec3::NEG_Z, c.body.pos);
        assert!((c.body.lin - Vec3::new(3.9, -1.0, 52.0)).length() < 1e-4, "{}", c.body.lin);
    }
    /// Settled car with every wheel off the ground and the air latch set as on a jump's first frame.
    fn airborne_coupe() -> Car {
        let mut c = settled();
        c.land.num_world_collisions = 0;
        for wheel in &mut c.susp.wheels {
            wheel.contact.on_ground = false;
            wheel.contact.line_test_valid = false;
            wheel.has_traction = false;
        }
        c.land.has_air = true;
        c.had_air_last_frame = false;
        c.body.lin = Vec3::ZERO;
        c
    }

    /// Body rotation rolled about the forward (z) axis: right = (cos a, sin a, 0), so right.y = sin a.
    fn rolled_by(a: f32) -> glam::Mat3 {
        glam::Mat3::from_rotation_z(a)
    }

    #[test]
    fn take_off_removes_pitch_in_the_body_frame_without_changing_the_launch() {
        // Level car (right.y = 0): take-off pitch damp = 1 - 0.7 = 0.3 of the pitch rate kept
        // (4.0 -> 1.2; PitchDampingOnTakeOff 0.7, KF_PITCH_DAMPING_ON_TAKE_OFF); the roll is fully removed (roll factor 0, so damp 1), yaw is untouched.
        for heading in [0.0, 1.1, std::f32::consts::PI] {
            let mut c = airborne_coupe();
            c.body.rot = glam::Mat3::from_rotation_y(heading);
            c.body.ang = c.body.rot * Vec3::new(4.0, 0.4, 0.8);
            // Zero launch velocity keeps the shared tail (dive/climb bleed, which needs
            // velocity . at != 0) out of this check, so only the take-off damp is measured.
            let velocity = Vec3::ZERO;
            c.body.lin = velocity;
            c.update_in_air_behaviour(0.0, 1.0 / 60.0);
            let local = c.body.rot.transpose() * c.body.ang;
            assert!((local - Vec3::new(1.2, 0.4, 0.0)).length() < 1e-5, "{local}");
            assert!((c.take_off_attitude - Vec3::new(1.2, 0.4, 0.0)).length() < 1e-5, "{}", c.take_off_attitude);
            assert_eq!(c.body.lin, velocity);
        }
    }

    #[test]
    fn take_off_pitch_damping_is_an_event_not_continuous_airborne_damping() {
        // Pitch is damped on the take-off frame only; the take-off latch then makes later frames
        // skip the take-off branch (with no launch velocity the shared tail does not touch pitch).
        let mut c = airborne_coupe();
        c.body.ang = Vec3::new(4.0, 0.0, 0.0);
        c.update_in_air_behaviour(0.0, 1.0 / 60.0);
        assert!((c.body.ang.x - 1.2).abs() < 1e-5, "{}", c.body.ang);
        c.had_air_last_frame = true;
        c.update_in_air_behaviour(0.0, 1.0 / 60.0);
        assert!((c.body.ang.x - 1.2).abs() < 1e-5, "pitch must not shrink every air frame: {}", c.body.ang);
    }

    #[test]
    fn rolled_take_off_loses_roll_rate_within_half_a_second() {
        // right.y = 0.125 -> roll factor 0.3 -> take-off roll damp 1 - 0.3 keeps 0.3 of the roll
        // on the take-off frame (2.0 -> 0.6). Afterwards the roll-limit bleed (parked rate
        // (0.05 + (0.01 - 0.05) * 0.3) * 60 * dt per frame) removes the rest well inside 0.5 s.
        let mut c = settled();
        for wheel in &mut c.susp.wheels {
            wheel.contact.on_ground = false;
            wheel.contact.line_test_valid = false;
            wheel.has_traction = false;
        }
        c.land.num_world_collisions = 0;
        c.land.has_air = false;
        c.body.rot = rolled_by(0.125f32.asin());
        c.body.lin = Vec3::new(0.0, 0.0, 20.0);
        c.body.ang = c.body.rot.z_axis * 2.0;
        let dt = 1.0 / 60.0;
        c.update_driving(dt);
        assert!(c.land.has_air);
        let roll = |c: &Car| c.body.ang.dot(c.body.z_axis());
        assert!((roll(&c) - 0.6).abs() < 1e-3, "take-off roll {}", roll(&c));
        for _ in 0..30 {
            c.update_driving(dt);
        }
        assert!(roll(&c).abs() < 0.05, "roll not lost within 0.5 s: {}", roll(&c));
    }

    #[test]
    fn take_off_on_its_level_removes_all_roll_but_a_car_on_its_side_keeps_it() {
        // Level: roll factor 0 -> full roll damp (factor 1) -> roll removed.
        let mut level = airborne_coupe();
        level.body.ang = Vec3::new(0.0, 0.0, 2.0);
        level.update_in_air_behaviour(0.0, 1.0 / 60.0);
        assert!(level.body.ang.z.abs() < 1e-5, "{}", level.body.ang);

        // On its side (right.y = 1): roll factor 1 -> roll damp 0 -> roll kept on the take-off frame.
        let mut side = airborne_coupe();
        side.body.rot = rolled_by(std::f32::consts::FRAC_PI_2);
        side.body.ang = side.body.rot.z_axis * 2.0;
        side.update_in_air_behaviour(0.0, 1.0 / 60.0);
        let roll = side.body.ang.dot(side.body.z_axis());
        assert!((roll - 2.0).abs() < 1e-5, "{roll}");
        assert!((side.take_off_attitude.z - 2.0).abs() < 1e-5);
    }

    #[test]
    fn take_off_roll_rate_is_clamped_to_the_roll_limit_in_turns() {
        // RollLimitOnTakeOff = 0.5 turns -> max roll rate 0.5 * 2 * PI rad/s; the excess is removed
        // along the forward axis. Side-on so the damp itself does not remove anything.
        let mut c = airborne_coupe();
        c.roll_limit_on_take_off = 0.5;
        c.body.rot = rolled_by(std::f32::consts::FRAC_PI_2);
        c.body.ang = c.body.rot.z_axis * 10.0;
        c.update_in_air_behaviour(0.0, 1.0 / 60.0);
        let limit = 0.5 * 2.0 * std::f32::consts::PI;
        assert!((c.body.ang.dot(c.body.z_axis()) - limit).abs() < 1e-4, "{}", c.body.ang);
        assert!((c.take_off_attitude.z - limit).abs() < 1e-4);
    }

    #[test]
    fn landing_assist_steers_the_roll_back_only_against_the_roll() {
        let dt = 1.0 / 60.0;
        // Rolled past the threshold first (latches rolling_in_air), then back inside it.
        let mut c = airborne_coupe();
        c.had_air_last_frame = true;
        c.body.rot = rolled_by(0.5f32.asin());
        c.update_in_air_behaviour(0.0, dt);
        assert!(c.rolling_in_air);

        let base = |steer: f32| {
            let mut c = airborne_coupe();
            c.had_air_last_frame = true;
            c.rolling_in_air = true;
            c.body.rot = rolled_by(0.2f32.asin());
            c.body.ang = c.body.rot.z_axis * -1.0;
            c.update_in_air_behaviour(steer, dt);
            c.body.ang.dot(c.body.z_axis())
        };
        // Roll rate is -1 (sign -1). Steering +1 (opposite sign) assists: -1 - (-1 * 0.14) = -0.86.
        assert!((base(1.0) + 0.86).abs() < 1e-4, "{}", base(1.0));
        // Steering -1 (same sign as the roll) does not assist.
        assert!((base(-1.0) + 1.0).abs() < 1e-5, "{}", base(-1.0));
    }

    #[test]
    fn grounded_frame_clears_the_take_off_snapshot_and_the_roll_latch() {
        let mut c = airborne_coupe();
        c.take_off_attitude = Vec3::new(1.0, 2.0, 3.0);
        c.rolling_in_air = true;
        c.land.has_air = false;
        let ang = Vec3::new(0.5, 0.0, 0.0);
        c.body.ang = ang;
        c.update_in_air_behaviour(0.0, 1.0 / 60.0);
        assert_eq!(c.take_off_attitude, Vec3::ZERO);
        assert!(!c.rolling_in_air);
        assert_eq!(c.body.ang, ang);
    }

    #[test]
    fn dive_bleeds_pending_torque_and_angular_impulse_with_the_angular_rate() {
        // Level car (at.y = 0 -> vel_z.y = 0 -> the dive branch on both axes), moving forward so
        // lin_dot_z = 10 > 0. factor = dt / 0.1 = 1/6 for dt = 1/60.
        // C++ VehiclePhysics.cpp:2456-2466 (pitch) and :2502-2513 (roll): each pending accumulator
        // loses (component * factor) along its axis, gated on component * lin_dot_z > 0.
        let dt = 1.0 / 60.0;
        let factor = dt / 0.1;
        let mut c = airborne_coupe();
        c.had_air_last_frame = true;
        c.body.lin = Vec3::new(0.0, 0.0, 10.0);
        *c.body.pending_torque_mut() = Vec3::new(2.0, 0.0, 4.0);
        *c.body.pending_angular_impulse_mut() = Vec3::new(3.0, 0.0, 6.0);
        c.update_in_air_behaviour(0.0, dt);
        let t = *c.body.pending_torque_mut();
        let j = *c.body.pending_angular_impulse_mut();
        assert!((t.x - (2.0 - 2.0 * factor)).abs() < 1e-5, "pitch torque {}", t.x);
        assert!((t.z - (4.0 - 4.0 * factor)).abs() < 1e-5, "roll torque {}", t.z);
        assert!((j.x - (3.0 - 3.0 * factor)).abs() < 1e-5, "pitch impulse {}", j.x);
        assert!((j.z - (6.0 - 6.0 * factor)).abs() < 1e-5, "roll impulse {}", j.z);

        // Opposite sign to the travel direction: the gate is closed, nothing is bled.
        let mut c = airborne_coupe();
        c.had_air_last_frame = true;
        c.body.lin = Vec3::new(0.0, 0.0, 10.0);
        *c.body.pending_torque_mut() = Vec3::new(-2.0, 0.0, -4.0);
        c.update_in_air_behaviour(0.0, dt);
        assert_eq!(*c.body.pending_torque_mut(), Vec3::new(-2.0, 0.0, -4.0));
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

#[cfg(test)]
mod freeze_tests {
    use super::*;

    const DT: f32 = 1.0 / 60.0;

    /// The coupe of the car tests, with no drift or boost parameters (so the handbrake latch is the car's own).
    fn coupe() -> Car {
        let wheels = [Vec3::new(-0.788, -0.434, 1.299), Vec3::new(0.788, -0.434, 1.299), Vec3::new(-0.78, -0.434, -1.38), Vec3::new(0.78, -0.434, -1.38)];
        Car::new(SuspensionAttribs::placeholder(), wheels, [0.325; 4], Vec3::new(0.925, 0.578, 2.322), Vec3::ZERO, Vec3::new(0.0, 0.72, 0.0), EngineAttribs::placeholder(), CarAttribs::placeholder(), TyreParams::placeholder_front(), TyreParams::placeholder_rear())
    }

    /// Flat ground at y = 0 (a ray query, no body contacts).
    fn ground(o: [f32; 3], d: [f32; 3], max: f32) -> Option<(f32, [f32; 3])> {
        if d[1] >= -1e-6 {
            return None;
        }
        let t = -o[1] / d[1];
        (t >= 0.0 && t <= max).then_some((t, [0.0, 1.0, 0.0]))
    }

    /// A coupe dropped on the ground and left alone for four seconds.
    fn parked() -> Car {
        let mut c = coupe();
        for _ in 0..240 {
            c.step(DT, &ground);
        }
        c
    }

    #[test]
    fn a_parked_car_with_no_input_freezes_and_does_not_sink() {
        let mut c = parked();
        assert!(c.freeze.frozen, "not frozen; cool-down {}", c.freeze.cool_down);
        let p0 = c.body.pos;
        for _ in 0..120 {
            c.step(DT, &ground);
        }
        assert!(c.freeze.frozen);
        assert_eq!(c.body.lin, Vec3::ZERO);
        assert_eq!(c.body.ang, Vec3::ZERO);
        assert!((c.body.pos - p0).length() < 1e-4, "frozen car moved {}", (c.body.pos - p0).length());
    }

    #[test]
    fn throttle_wakes_a_frozen_car_in_the_same_step() {
        let mut c = parked();
        assert!(c.freeze.frozen);
        c.controls.gas = 0.5;
        c.step(DT, &ground);
        assert!(!c.freeze.frozen, "still frozen with the throttle down");
        assert_eq!(c.freeze.cool_down, 0.0);
    }

    #[test]
    fn reverse_engages_only_after_a_quarter_second_of_standing_still() {
        let mut c = parked();
        // start the count afresh: the car has been standing for seconds already
        c.freeze.time_standing_still = 0.0;
        c.controls.brake = 1.0;
        let mut engaged_step = None;
        for i in 1..=40 {
            c.step(DT, &ground);
            if c.engine.gear == 0 {
                engaged_step = Some(i);
                break;
            }
        }
        let i = engaged_step.expect("reverse never engaged");
        let t = i as f32 * DT;
        assert!(t > 0.25 && t < 0.3, "reverse engaged at {t} s, expected just after 0.25 s");
    }

    #[test]
    fn the_handbrake_latches_on_a_car_without_drift_parameters_and_holds_for_its_release_time() {
        let mut c = parked();
        assert!(c.drift.is_none());
        c.body.lin = Vec3::new(0.0, 0.0, 10.0);
        for w in &mut c.wheels {
            w.omega = 10.0 / 0.325;
        }
        c.controls.handbrake = true;
        c.step(DT, &ground);
        assert!(c.handbrake(), "the latch did not engage");
        assert_eq!(c.handbrake_latch.time_on, 0.0, "the engaging step does not advance the on-time");

        c.controls.handbrake = false;
        // 10 released steps = 0.167 s < 0.275 s: still latched
        for _ in 0..10 {
            c.step(DT, &ground);
        }
        assert!(c.handbrake(), "released too early at on-time {}", c.handbrake_latch.time_on);
        // 20 released steps = 0.333 s > 0.275 s: released, and the time since release restarts
        for _ in 0..10 {
            c.step(DT, &ground);
        }
        assert!(!c.handbrake(), "still latched at on-time {}", c.handbrake_latch.time_on);
        assert!(c.handbrake_latch.time_since > 0.0 && c.handbrake_latch.time_since < 0.1, "{}", c.handbrake_latch.time_since);
    }
}
