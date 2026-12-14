//! `BrnAI::AIDriver` (BrnAIDriver.cpp, BrnAIDriver_Update.cpp, PID/BrnPIDController.cpp): the layer
//! that turns the steering fan's target and the balancer's speed into car controls.
//!
//! Each tick: refresh the centre line, pick the fan's bias mode, (re)initialise the racing line over
//! the car's route, update the behaviour (stuck detection, turn-arounds), then
//! - **steering**: the signed angle from the car's heading to the fan's driving target goes through
//!   a PID controller (P 1.5, D 0.5), is clamped to [-1, 1] and stepped into the steering angle;
//! - **speed**: the desired speed is the balancer's top speed, capped by the hard-shoulder speed
//!   (75 % when the car is near the road edge), the proximity speed (traffic ahead), the cornering
//!   speed (up to 75 % for a 90 degree turn ahead), then scaled by the fan's speed ratio
//!   (`ratio * 0.75 + 0.25`); the accelerator ramps over 20 mph below it, the brake ramps from 20
//!   to 40 mph over it, and boost fires when far below it.
//!
//! The steering sign is retail's: positive when the target is counter-clockwise from the heading
//! in the (x, z) plane. The host maps it to its steering axis.
//!
//! The drift state machine (`DoDrivingBehaviour` / `EstimateNeedForDrifting` / `StartDrift`) is ported,
//! including the want-to-enter / want-to-exit / drifting-required latches. Not ported yet: the player-car arms.
use crate::aggression::{AggrCar, Aggression};
use crate::racing_line::{CarContext, RacingLine};
use crate::route::{Route, Status};
use crate::steering_fan::{BiasMode, FanCar, NearbyVehicle, SteeringFan};
use glam::Vec2;

// ---- PIDController (PID/BrnPIDController.cpp) ----------------------------------------------

pub const PID_SLOTS: usize = 10;

#[derive(Debug, Clone)]
pub struct PidController {
    error: [f32; PID_SLOTS],
    time_step: [f32; PID_SLOTS],
    p: f32,
    i: f32,
    d: f32,
    integral: f32,
    current: i32,
    previous: i32,
    recorded: i32,
}

impl PidController {
    /// `Prepare`: coefficients {P, I, D}, history cleared.
    pub fn new(p: f32, i: f32, d: f32) -> Self {
        Self { error: [0.0; PID_SLOTS], time_step: [0.0; PID_SLOTS], p, i, d, integral: 0.0, current: -1, previous: -1, recorded: 0 }
    }
    /// `Record`: push an error into the 10-slot ring, keeping the running integral over the window.
    pub fn record(&mut self, error: f32, time_step: f32) {
        let previous = self.current;
        let full = self.recorded == PID_SLOTS as i32;
        self.previous = previous;
        self.current = (previous + 1) % PID_SLOTS as i32;
        let c = self.current as usize;
        if full {
            self.integral -= self.error[c] * self.time_step[c];
        }
        self.error[c] = error;
        self.time_step[c] = time_step;
        self.integral += error * time_step;
        self.recorded = (self.recorded + 1).min(PID_SLOTS as i32);
    }
    pub fn error(&self) -> f32 {
        if self.recorded < 1 { 0.0 } else { self.error[self.current as usize] }
    }
    /// `GetErrorDerivative`: (error - previous error) / step, 999999 for a step under a millisecond.
    pub fn error_derivative(&self) -> f32 {
        if self.recorded < 2 {
            return 0.0;
        }
        let dt = self.time_step[self.current as usize];
        if !(dt > 0.001) {
            return 999_999.0;
        }
        (self.error[self.current as usize] - self.error[self.previous as usize]) / dt
    }
    pub fn output(&self) -> f32 {
        self.error() * self.p + self.i * self.integral + self.error_derivative() * self.d
    }
}

// ---- constants (BrnAIDriver_Constants.h; speeds in m/s) --------------------------------------

const MIN_BRAKING_ANGLE: f32 = 0.523_598_8;
const BRAKING_ANGLE_RANGE: f32 = 1.047_197_6;
const AI_MAX_BRAKING_SPEED_PROPORTION: f32 = 0.75;
const AI_HARD_SHOULDER_PROPORTION: f32 = 0.75;
const HARD_SHOULDER_START: f32 = 0.85;
const HARD_SHOULDER_RAMP: f32 = 10.000_004;
const BRAKING_ANTICIPATION_TIME: f32 = 1.5;
const BRAKING_MAX_LOOK_AHEAD_DIST: f32 = 75.0;
const BRAKING_MIN_LOOK_AHEAD_DIST: f32 = 16.0;
const AI_TIME_TO_START_TURNING: f32 = 2.0;
const AI_TIME_FOR_BEING_STUCK: f32 = 5.0;
const RACE_STUCK_FREE_TIME: f32 = 10.0;
const FORCED_BOOST_TIME: f32 = 3.0;
const PROXIMITY_CLOSE: f32 = 4.0;
const PROXIMITY_FAR_RECIP: f32 = 0.25;
const PROXIMITY_MIN_SPEED_SCALE: f32 = 0.5;
const PROXIMITY_SPEED_REDUCTION: f32 = 4.4704;
const SPEED_RATIO_SCALE: f32 = 0.75;
const SPEED_RATIO_BASE: f32 = 0.25;
/// `K_ROAD_RAGE_SPREAD_HNG` (BrnAIDriver_Constants.h, flt_820C4870): HNG spread while FIGHTING with a valid target.
const K_ROAD_RAGE_SPREAD_HNG: f32 = 25.0;
/// `K_NORMAL_SPREAD_HNG` (BrnAIDriver_Constants.h, flt_820C4244): HNG spread otherwise.
const K_NORMAL_SPREAD_HNG: f32 = 50.0;
const QUICKTURN_SLOWNESS_DROPOUT: f32 = 4.4704;
const SLOW_TURN_DROP_OUT: f32 = 0.939_692_6;
const SLOW_TURN_SPEED: f32 = 8.9408;
const SLOW_TURN_PHASE_RATE: f32 = 0.333_333_34;
const TRIGGER_TURN: f32 = 0.5;
const ALWAYS_BOOST_SPEED: f32 = 58.1152;
const MAX_SPEED_FOR_BEING_STUCK: f32 = 4.4704;
const NO_BOOST_SPEED: f32 = 17.8816;
/// `KF_PRE_AGGRESSION_DELAY` (BrnAIDriver_Constants.h, flt_820C488C == 5.0): the race-timer gate used by
/// `IsPlayerProtected` and `ChooseAggressiveSteeringFan`. Used here as the host's gate before the
/// `RaceDangerous` / `SlamRivals` rows. UNCERTAIN: C++ `ChooseRaceSteeringFan` itself has no time gate; the
/// gate stays a host approximation, now at the C++ constant instead of the earlier invented 10 s.
const KF_PRE_AGGRESSION_DELAY: f32 = 5.0;
const MIN_DRIFT_SPEED: f32 = 13.4112;
const DRIFT_TRIGGER_ANGLE: f32 = 0.9;
const MAX_DRIFT_UNNECESSARY_ANGLE: f32 = 0.069_813_17;
const DRIFT_LOOK_AHEAD_SPEED_SCALE: f32 = 1.1;
const DRIFT_LOOK_AHEAD_MIN: f32 = 10.0;
const DRIFT_SPEED_RATIO_THRESHOLD: f32 = 0.75;
const FORCED_BOOST_SPEED: f32 = 67.056;
const BOOST_TO_CLOSE_SPEED_GAP: f32 = 2.2352;
const QUICKTURN_SLOWNESS_DROPIN: f32 = 13.4112;
const BRAKING_START_DIFF: f32 = 8.9408;
const STOP_BRAKE_SPEED: f32 = 2.2352;
const ACCELERATION_MAX_DIFF: f32 = 8.9408;
const BRAKING_MAX_DIFF: f32 = 17.8816;
const BOOST_UP_TO_DESIRED_SPEED_OFFSET: f32 = 22.352;
const QUICKTURN_DROP_OUT: f32 = 0.866_025_4;
const POST_RACE_BRAKE: f32 = 0.2;
const VECTOR_EPSILON: f32 = 1.192_092_9e-7;
/// `KF_PID_NORMAL_{P,I,D}` (BrnAIDriver_Constants.h:130-132), `ResetPIDTuningState` mPIDController.
const PID_NORMAL: (f32, f32, f32) = (1.5, 0.0, 0.5);
/// `KF_PID_DRIFT_{P,I,D}` (BrnAIDriver_Constants.h:133-135), mPIDControllerDrift.
const PID_DRIFT: (f32, f32, f32) = (2.0, 0.0, 1.0);
const SCHEDULE_NORMAL_SPREAD_HNG: f32 = 50.0;

/// `EAIBehaviour`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Behaviour {
    /// Holding the grid: steer, but brake if moving.
    #[default]
    StartLine = 0,
    RollingStart = 1,
    DriveThru = 2,
    Cruising = 3,
    Fighting = 4,
    QuickTurn = 5,
    SlowTurn = 6,
    Crashing = 7,
    Launch = 8,
    PostRace = 9,
    Finished = 10,
}

/// The car controls a driver produces (retail `mfSteeringAngle` etc.).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Controls {
    pub steering: f32,
    pub accelerator: f32,
    pub brake: f32,
    pub hand_brake: f32,
    pub boost: bool,
}

/// What the driver reads of its `AICar` and the world each tick.
#[derive(Clone, Copy)]
pub struct DriverInput<'a> {
    pub dt: f32,
    pub car: FanCar,
    /// Signed speed along the car's facing (m/s); negative when reversing.
    pub speed: f32,
    pub crashing: bool,
    pub in_air: bool,
    /// The car's route (the race route to the next checkpoint) and the index of the next node.
    pub route: &'a Route,
    pub next_route_node: usize,
    /// The AI section the car is in (`GetBestSectionIndex`), for backwards racing-line extension.
    pub best_section: Option<u16>,
    /// `AICar::GetDesiredSpeed`: the race balancer's target speed.
    pub desired_speed: f32,
    pub race_timer: f32,
    pub nearby: &'a [NearbyVehicle],
    /// `mfScheduleOffset0` / `mfDistanceAheadOfPlayer` / `GetOpponentIndex`, for the fan's mode.
    pub schedule_offset: f32,
    pub distance_ahead_of_player: f32,
    pub opponent_index: i32,
    /// `meRelativeLocation` (0/1: behind the player, 3: far ahead).
    pub relative_location: i32,
    /// The rival's and the player's aggression facts; `None` leaves the aggression state machine idle.
    pub aggression: Option<AggressionInput>,
    /// `AICar::mbIsDrifting`: the car is in a drift now.
    pub is_drifting: bool,
}

/// `EDriftState`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DriftState {
    NormalDriving,
    StartDrift,
    Drifting,
    ExitDrifting,
}

/// What `AIAggression::Update` reads each tick (`bp_ai::aggression`).
#[derive(Debug, Clone, Copy)]
pub struct AggressionInput {
    pub car: AggrCar,
    pub player: Option<AggrCar>,
}

fn saturate(v: f32) -> f32 {
    v.clamp(0.0, 1.0)
}
fn normalize2(v: Vec2) -> Vec2 {
    let l2 = v.x * v.x + v.y * v.y;
    if l2 == 0.0 { Vec2::ZERO } else { v / l2.sqrt() }
}
/// `FindUnsignedAngleBetween2DVectors`.
fn unsigned_angle(a: Vec2, b: Vec2) -> f32 {
    let (la, lb) = (a.length(), b.length());
    if la == 0.0 || lb == 0.0 {
        return 0.0;
    }
    (a.dot(b) / (la * lb)).clamp(-1.0, 1.0).acos()
}
/// `FindSignedAngleBetween2DVectors`: positive when `cross(a, b) > 0`.
fn signed_angle(a: Vec2, b: Vec2) -> f32 {
    let angle = unsigned_angle(a, b);
    if angle == 0.0 {
        return angle;
    }
    let cross = a.x * b.y - a.y * b.x;
    let sign = if cross >= 0.0 { if cross > 0.0 { 1.0 } else { 0.0 } } else { -1.0 };
    sign * angle
}
/// `InitialiseRacingLine`'s HNG spread (BrnAIDriver_Update.cpp:1103-1106): FIGHTING (behaviour 4) with a
/// valid aggression target uses `K_ROAD_RAGE_SPREAD_HNG` (25 m); every other case `K_NORMAL_SPREAD_HNG` (50 m).
/// `has_target` is `IsTargetPosValid` (AIAggression +0x44). UNCERTAIN: mapped to `Aggression::has_target`.
fn spread_hng_for(behaviour: Behaviour, has_target: bool) -> f32 {
    if behaviour == Behaviour::Fighting && has_target { K_ROAD_RAGE_SPREAD_HNG } else { K_NORMAL_SPREAD_HNG }
}
fn step_to(current: f32, target: f32, rate: f32) -> f32 {
    if current < target { (current + rate).min(target) } else { (current - rate).max(target) }
}

/// `BrnAI::AIDriver` for a race rival.
#[derive(Clone)]
pub struct AiDriver {
    pub line: RacingLine,
    pub fan: SteeringFan,
    pid: PidController,
    /// `mPIDControllerDrift` (AIDriver +0x1B98): steers while the car is drifting.
    pid_drift: PidController,
    pub behaviour: Behaviour,
    pub previous_behaviour: Behaviour,
    pub behaviour_timer: f32,
    pub steering_angle: f32,
    pub calculated_steering_angle: f32,
    pub pid_output: f32,
    pub accelerator: f32,
    pub brake: f32,
    pub hand_brake: f32,
    pub boosting: bool,
    pub boost_time_remaining: f32,
    pub desired_speed: f32,
    pub top_speed: f32,
    pub stuck_time: f32,
    pub angle_to_braking_target: f32,
    braking_anticipation_pos: Vec2,
    braking_road_dir: Vec2,
    quick_turn_steering_lock: f32,
    car_pos: Vec2,
    pub is_racing_line_initialised: bool,
    pub invulnerable_time: f32,
    /// `AIDriver::mAggression`: the pass / slam / veer state machine and its speed matching.
    pub aggression: Aggression,
    /// `mfForcedSpeed` / `mbUseForcedSpeed`: the speed-match speed the driver is forcing.
    pub forced_speed: f32,
    pub use_forced_speed: bool,
    /// `AICar::meSpeedSelectionMethod != FREE_ROAM`: speed matching applies.
    pub speed_selection_method: i32,
    /// `meDriftState` / `mfAngleForDrift`.
    pub drift_state: DriftState,
    /// Whether `EstimateNeedForDrifting` may start a drift (retail: always; the host leaves it off
    /// unless its rivals' cars can hold a drift).
    pub allow_drift: bool,
    pub angle_for_drift: f32,
    /// `mbWantToEnterDrift` (AIDriver +0x1D65): latched by StartDrift and while DRIFTING.
    pub want_to_enter_drift: bool,
    /// `mbWantToExitDrift` (AIDriver +0x1D64): raised in EXIT_DRIFTING.
    pub want_to_exit_drift: bool,
    /// `mbDriftingRequired` (AIDriver +0x1D67): cleared in EXIT_DRIFTING. UNCERTAIN: the C++ bodies here
    /// never set it to 1; its writer is outside the Update path read so far.
    pub drifting_required: bool,
    rng: u32,
    /// The route's node count when the racing line was last built (a new route clears the cache).
    route_signature: Option<(usize, u32)>,
}

impl AiDriver {
    pub fn new(sections: std::sync::Arc<Vec<crate::data::AiSection>>) -> Self {
        Self::with_centre_line_ahead(sections, 0.9975)
    }
    /// `AIDriver::Prepare`: `centre_line_ahead` is the per-driver random 0.985..0.9975.
    pub fn with_centre_line_ahead(sections: std::sync::Arc<Vec<crate::data::AiSection>>, centre_line_ahead: f32) -> Self {
        let mut line = RacingLine::new(sections);
        line.set_centre_line_ahead(centre_line_ahead);
        Self {
            line,
            fan: SteeringFan::new(),
            pid: PidController::new(PID_NORMAL.0, PID_NORMAL.1, PID_NORMAL.2),
            pid_drift: PidController::new(PID_DRIFT.0, PID_DRIFT.1, PID_DRIFT.2),
            behaviour: Behaviour::StartLine,
            previous_behaviour: Behaviour::StartLine,
            behaviour_timer: 0.0,
            steering_angle: 0.0,
            calculated_steering_angle: 0.0,
            pid_output: 0.0,
            accelerator: 0.0,
            brake: 0.0,
            hand_brake: 0.0,
            boosting: false,
            boost_time_remaining: 0.0,
            desired_speed: 0.0,
            top_speed: 0.0,
            stuck_time: 0.0,
            aggression: Aggression::new(),
            forced_speed: 0.0,
            use_forced_speed: false,
            speed_selection_method: 1,
            drift_state: DriftState::NormalDriving,
            allow_drift: true,
            angle_for_drift: 0.0,
            want_to_enter_drift: false,
            want_to_exit_drift: false,
            drifting_required: false,
            rng: 0x9E37_79B9,
            angle_to_braking_target: 0.0,
            braking_anticipation_pos: Vec2::ZERO,
            braking_road_dir: Vec2::ZERO,
            quick_turn_steering_lock: 0.0,
            car_pos: Vec2::ZERO,
            is_racing_line_initialised: false,
            invulnerable_time: 0.0,
            route_signature: None,
        }
    }

    pub fn controls(&self) -> Controls {
        Controls { steering: self.steering_angle, accelerator: self.accelerator, brake: self.brake, hand_brake: self.hand_brake, boost: self.boosting }
    }

    /// `AIDriver::SetBehaviour` through the AICar (resets the behaviour timer).
    pub fn set_behaviour(&mut self, b: Behaviour) {
        self.previous_behaviour = self.behaviour;
        self.behaviour = b;
        self.behaviour_timer = 0.0;
    }

    fn clear_controls(&mut self) {
        self.accelerator = 0.0;
        self.brake = 0.0;
        self.hand_brake = 0.0;
        self.boosting = false;
    }

    // ------------------------------------------------------------------ update

    /// `AIDriver::Update`: one tick. Returns the controls to apply.
    pub fn update(&mut self, input: &DriverInput) -> Controls {
        self.behaviour_timer += input.dt;
        let pos = Vec2::new(input.car.position.x, input.car.position.z);
        if self.line.is_initialised {
            self.line.update_centre_line(pos, pos);
        } else {
            self.line.centre_line_here_known = false;
        }
        self.set_driving_fan_biases(input);
        if input.crashing {
            self.update_behaviour(input);
            self.invulnerable_time = 2.0;
            return self.controls();
        }
        if self.invulnerable_time > 0.0 {
            self.invulnerable_time -= input.dt;
        }
        self.car_pos = pos;
        if input.in_air {
            self.clear_controls();
            self.update_steering_angle(0.0, input);
            return self.controls();
        }
        self.initialise_racing_line(input);
        self.update_behaviour(input);
        if self.is_racing_line_initialised {
            self.line.car_pos = input.car.position;
            self.line.definite_destination = false;
            self.line.default_perpendicular_offset = 0.0;
            self.update_braking_anticipation(input);
            // the round-robin work: four hard no-go slices a tick
            for _ in 0..4 {
                if self.line.spread_hng_back_one_step() {
                    break;
                }
            }
            self.fan.update_weightings(&input.car, &mut self.line, input.nearby);
        }
        if let Some(a) = &input.aggression {
            let mut rng = self.rng;
            let mut roll = || {
                rng ^= rng << 13;
                rng ^= rng >> 17;
                rng ^= rng << 5;
                (rng >> 8) as f32 / (1u32 << 24) as f32
            };
            self.aggression.update(input.dt, &a.car, a.player.as_ref(), &mut roll);
            self.rng = rng;
        }
        self.calculate_car_controls(input);
        self.controls()
    }

    /// `SetDrivingFanBiases` / `ChooseRaceSteeringFan` for a race rival: the Race row, except that a
    /// rival that is ahead of its schedule and just ahead of the player goes "dangerous" (willing
    /// to shunt rivals) and every third far-ahead rival slams rivals.
    fn set_driving_fan_biases(&mut self, input: &DriverInput) {
        let mode = (|| {
            // HOST: on the grid and for the first seconds every car is bunched together; the "dangerous" and
            // "slam rivals" rows (which stop avoiding the player and shunt rivals) wait until the field has spread
            if input.race_timer < KF_PRE_AGGRESSION_DELAY {
                return BiasMode::Race;
            }
            if input.relative_location == 1 || input.relative_location == 0 {
                return BiasMode::Race;
            }
            let gate = input.schedule_offset;
            if gate > 0.0 && input.distance_ahead_of_player > 0.0 && input.distance_ahead_of_player < saturate(gate * 0.1) * SCHEDULE_NORMAL_SPREAD_HNG {
                return BiasMode::RaceDangerous;
            }
            if input.relative_location != 3 || input.opponent_index % 3 == 0 {
                return BiasMode::Race;
            }
            BiasMode::SlamRivals
        })();
        self.fan.set_bias_mode(mode);
    }

    /// `InitialiseRacingLine`: (re)build the line over the route from two nodes before the car.
    fn initialise_racing_line(&mut self, input: &DriverInput) {
        self.is_racing_line_initialised = false;
        self.line.is_initialised = false;
        self.line.last_known_section = crate::racing_line::INVALID_SECTION;
        if input.route.status == Status::Uninitialised || input.route.node_count() == 0 {
            return;
        }
        let signature = (input.route.node_count(), input.route.nodes().first().map_or(0, |n| n.x.to_bits() ^ n.y.to_bits()));
        if self.route_signature != Some(signature) {
            self.line.clear_section_cache();
            self.route_signature = Some(signature);
        }
        self.angle_to_braking_target = 0.0;
        self.braking_anticipation_pos = Vec2::ZERO;
        self.braking_road_dir = Vec2::ZERO;
        self.line.spread_distance = spread_hng_for(self.behaviour, self.aggression.has_target());
        let car = input.best_section.map(|best_section| CarContext { best_section, direction: Vec2::new(input.car.direction.x, input.car.direction.z) });
        self.line.initialise(input.route, input.next_route_node as i32 - 2, car.as_ref());
        self.is_racing_line_initialised = self.line.is_initialised;
    }

    // ------------------------------------------------------------------ behaviour

    /// `ComputeRouteDirection`: the direction of the route leg the car is on.
    fn route_direction(input: &DriverInput) -> Option<Vec2> {
        let route = input.route;
        if route.status == Status::Uninitialised || route.node_count() <= 1 {
            return None;
        }
        let next = input.next_route_node.min(route.node_count() - 1);
        let (from, to) = if next == 0 { (route.node(0)?, route.node(1)?) } else { (route.node(next - 1)?, route.node(next)?) };
        Some(normalize2(to.position() - from.position()))
    }

    /// `UpdateBehaviour`.
    fn update_behaviour(&mut self, input: &DriverInput) {
        if input.crashing {
            self.set_behaviour(Behaviour::Crashing);
        }
        match self.behaviour {
            Behaviour::StartLine | Behaviour::PostRace | Behaviour::Finished => self.stuck_time = 0.0,
            Behaviour::RollingStart | Behaviour::DriveThru | Behaviour::Launch => {}
            Behaviour::Cruising | Behaviour::Fighting => self.update_stuck(input),
            Behaviour::QuickTurn => self.update_quick_turn(input),
            Behaviour::SlowTurn => {
                self.do_slow_turn_behaviour(input);
                self.update_stuck(input);
            }
            Behaviour::Crashing => {
                self.clear_controls();
                self.update_steering_angle(0.0, input);
                self.stuck_time = 0.0;
                if !input.crashing {
                    self.set_behaviour(Behaviour::Cruising);
                }
            }
        }
    }

    /// `UpdateStuck @0x`: two seconds under 10 mph and the car starts a slow turn-around.
    fn update_stuck(&mut self, input: &DriverInput) {
        if self.behaviour != Behaviour::SlowTurn && self.behaviour != Behaviour::StartLine && !(self.stuck_time < AI_TIME_TO_START_TURNING) {
            self.set_behaviour(Behaviour::SlowTurn);
        }
        if !(input.speed.abs() < MAX_SPEED_FOR_BEING_STUCK) {
            self.stuck_time = 0.0;
        } else {
            self.stuck_time += input.dt;
        }
    }

    /// `IsStuck`: stuck for five seconds (not in the first ten of a race); the host resets the car.
    pub fn is_stuck(&self, race_timer: f32, active: bool) -> bool {
        if race_timer < RACE_STUCK_FREE_TIME || !active {
            return false;
        }
        self.stuck_time > AI_TIME_FOR_BEING_STUCK
    }

    /// `Determine180Turn`: a route that doubles back starts a quick turn at speed, else a slow turn.
    fn determine_180_turn(&mut self, input: &DriverInput) {
        let Some(route_dir) = Self::route_direction(input) else { return };
        let facing = normalize2(Vec2::new(input.car.direction.x, input.car.direction.z));
        if !(-TRIGGER_TURN > route_dir.dot(facing)) {
            return;
        }
        if input.speed >= QUICKTURN_SLOWNESS_DROPIN {
            self.quick_turn_steering_lock = self.quick_turn_steering(route_dir, input);
            self.set_behaviour(Behaviour::QuickTurn);
        } else {
            self.set_behaviour(Behaviour::SlowTurn);
        }
    }

    /// `GetQuickTurnSteering`: lock toward the centre line's side (else the target's side).
    fn quick_turn_steering(&self, to_target: Vec2, input: &DriverInput) -> f32 {
        let facing = normalize2(Vec2::new(input.car.direction.x, input.car.direction.z));
        let selector = if self.line.centre_line_here_known {
            let d = self.line.centre_here - self.car_pos;
            facing.x * d.y - facing.y * d.x
        } else {
            signed_angle(facing, to_target)
        };
        if selector >= 0.0 { 1.0 } else { -1.0 }
    }

    fn update_quick_turn(&mut self, input: &DriverInput) {
        let useful = normalize2(Vec2::new(input.car.useful_direction().x, input.car.useful_direction().z));
        let target = self.target_position(input);
        let delta = target - self.car_pos;
        if useful.dot(delta) > QUICKTURN_DROP_OUT || input.speed < QUICKTURN_SLOWNESS_DROPOUT {
            let previous = self.previous_behaviour;
            self.set_behaviour(if previous == Behaviour::QuickTurn { Behaviour::Cruising } else { previous });
        }
    }

    fn do_slow_turn_behaviour(&mut self, input: &DriverInput) {
        let Some(route_dir) = Self::route_direction(input) else { return };
        let facing = Vec2::new(input.car.direction.x, input.car.direction.z);
        if !(route_dir.dot(facing) > SLOW_TURN_DROP_OUT) {
            return;
        }
        self.set_behaviour(Behaviour::Cruising);
        self.stuck_time = 0.0;
        self.update_steering_angle(0.0, input);
    }

    /// `DoSlowTurn`: reverse out, alternating throttle and brake in three second phases, steering
    /// away from the route's side.
    fn do_slow_turn(&mut self, input: &DriverInput) {
        let Some(route_dir) = Self::route_direction(input) else {
            self.update_steering_angle(0.0, input);
            return;
        };
        let right = Vec2::new(input.car.right.x, input.car.right.z);
        let steer = -(if route_dir.dot(right) >= 0.0 { 1.0 } else { -1.0 });
        self.update_steering_angle(steer, input);
        let phase = (self.behaviour_timer * SLOW_TURN_PHASE_RATE) as i32;
        if phase % 2 == 0 {
            self.accelerator = 1.0 - saturate(input.speed / SLOW_TURN_SPEED);
        } else {
            self.brake = 1.0 - saturate(-(input.speed / SLOW_TURN_SPEED));
        }
    }

    // ------------------------------------------------------------------ steering

    /// `GetTargetPosition`: the fan's driving target (a fallback along the route without a line).
    fn target_position(&mut self, input: &DriverInput) -> Vec2 {
        if self.is_racing_line_initialised {
            return self.fan.get_driving_target();
        }
        let dir = Self::route_direction(input).unwrap_or_else(|| normalize2(Vec2::new(input.car.direction.x, input.car.direction.z)));
        let mut target = self.car_pos + dir * 10.0;
        if input.route.status != Status::Uninitialised && input.route.node_count() > 0 {
            let look = (input.next_route_node + 1).min(input.route.node_count() - 1);
            if let Some(n) = input.route.node(look) {
                if dir.dot(n.position() - self.car_pos) > 0.0 {
                    target = n.position();
                }
            }
        }
        target
    }

    /// `UpdateSteeringAngle`: step the angle toward the PID output (a full step for an AI car).
    fn update_steering_angle(&mut self, target: f32, input: &DriverInput) {
        let target = if input.speed < 0.0 { -target } else { target };
        self.steering_angle = step_to(self.steering_angle, target, 1.0);
    }

    /// `CalculateSteeringAngle`: heading -> target angle -> PID -> steering.
    fn calculate_steering_angle(&mut self, input: &DriverInput) {
        if !self.is_racing_line_initialised {
            return;
        }
        // C++ CalculateSteeringAngle (BrnAIDriver.cpp:638): a drifting car steers from its useful
        // (velocity) direction and uses mPIDControllerDrift; otherwise its facing and mPIDController.
        let drifting = input.is_drifting;
        let heading_3d = if drifting { input.car.useful_direction() } else { input.car.direction };
        let heading_raw = Vec2::new(heading_3d.x, heading_3d.z);
        let heading_raw = if !(heading_raw.x.abs() > VECTOR_EPSILON) && !(heading_raw.y.abs() > VECTOR_EPSILON) { Vec2::X } else { heading_raw };
        let heading = normalize2(heading_raw);
        let target = self.target_position(input);
        let delta = target - self.car_pos;
        let mut angle_to_target = 0.0;
        if delta.x.abs() > VECTOR_EPSILON || delta.y.abs() > VECTOR_EPSILON {
            angle_to_target = signed_angle(heading, normalize2(delta));
        }
        self.calculated_steering_angle = angle_to_target;
        let pid = if drifting { &mut self.pid_drift } else { &mut self.pid };
        pid.record(angle_to_target, input.dt);
        let steer = pid.output().clamp(-1.0, 1.0);
        self.pid_output = steer;
        self.update_steering_angle(steer, input);
    }

    // ------------------------------------------------------------------ speed

    /// `UpdateBrakingAnticipationData`: the point 1.5 s ahead on the racing line (16..75 m) and the
    /// road's direction there.
    fn update_braking_anticipation(&mut self, input: &DriverInput) {
        let distance = (input.speed * BRAKING_ANTICIPATION_TIME).clamp(BRAKING_MIN_LOOK_AHEAD_DIST, BRAKING_MAX_LOOK_AHEAD_DIST);
        match self.line.point_far_ahead(distance, self.car_pos) {
            Some((pos, dir)) => {
                self.braking_anticipation_pos = pos;
                self.braking_road_dir = dir;
            }
            None => {
                let u = input.car.useful_direction();
                self.braking_anticipation_pos = Vec2::new(input.car.position.x + u.x, input.car.position.y + u.y);
                self.braking_road_dir = Vec2::new(u.x, u.y);
            }
        }
        self.braking_road_dir = normalize2(self.braking_road_dir);
    }

    /// `HardShoulderSpeed`: down to 75 % of the input speed as the car nears the road edge.
    fn hard_shoulder_speed(&mut self, input_speed: f32) -> f32 {
        let delta = input_speed * AI_HARD_SHOULDER_PROPORTION - input_speed;
        let percentage = self.line.road_position_as_percentage(self.car_pos);
        let ramp = saturate((percentage - HARD_SHOULDER_START) * HARD_SHOULDER_RAMP);
        ramp.mul_add(delta, input_speed)
    }

    /// `ProximitySpeed`: slow toward the speed of traffic ahead as the impact distance drops under 8 m.
    fn proximity_speed(&self, input: &DriverInput, min_speed: f32) -> f32 {
        let t = saturate((self.line.immediate_distance_to_traffic_impact - PROXIMITY_CLOSE) * PROXIMITY_FAR_RECIP);
        let mut v = (input.speed - self.line.immediate_approach_speed_of_traffic_ahead) - PROXIMITY_SPEED_REDUCTION;
        let floor = min_speed * PROXIMITY_MIN_SPEED_SCALE;
        if v < floor {
            v = floor;
        }
        (min_speed - v).mul_add(t, v)
    }

    /// `CorneringTopSpeed`: down to 75 % for a 90 degree change of road direction ahead.
    fn cornering_top_speed(&mut self, input: &DriverInput, input_speed: f32) -> f32 {
        let u = input.car.useful_direction();
        let useful = normalize2(Vec2::new(u.x, u.z));
        let angle1 = unsigned_angle(useful, self.braking_road_dir);
        let to_anticip = normalize2(self.braking_anticipation_pos - self.car_pos);
        let angle2 = unsigned_angle(useful, to_anticip);
        let angle = if angle1 >= angle2 { angle1 } else { angle2 };
        self.angle_to_braking_target = angle;
        let ramp = saturate((angle - MIN_BRAKING_ANGLE) / BRAKING_ANGLE_RANGE);
        let scaled = input_speed * AI_MAX_BRAKING_SPEED_PROPORTION;
        (scaled - input_speed).mul_add(ramp, input_speed)
    }

    /// `CalculateDesiredSpeed`.
    fn calculate_desired_speed(&mut self, input: &DriverInput) {
        self.top_speed = input.desired_speed;
        let hard_shoulder = self.hard_shoulder_speed(self.top_speed);
        let proximity = self.proximity_speed(input, self.top_speed);
        let cornering = self.cornering_top_speed(input, self.top_speed);
        let mut desired = if cornering - hard_shoulder >= 0.0 { hard_shoulder } else { cornering };
        desired = if desired - proximity >= 0.0 { proximity } else { desired };
        // C++ CalculateDesiredSpeed (BrnAIDriver_Update.cpp:552-574) applies `mSteeringFan.GetSpeedRatio()`. On the
        // console the round robin refreshes the fan weightings every frame (BrnAIModule_Drive.cpp:582,611), so an
        // all-zero fan is never read while driving; read anyway it picks ray 0 and caps the car at a quarter speed
        // (the decomp's own note at :553-569, measured in run6). This port fills the weightings only once the racing
        // line is up, so until then it uses the unobstructed straight-ahead ratio, 1.0 (the same fallback the decomp uses).
        let ratio = if self.is_racing_line_initialised { self.fan.speed_ratio() } else { 1.0 };
        self.desired_speed = (ratio * SPEED_RATIO_SCALE + SPEED_RATIO_BASE) * desired;
    }

    /// `CheckForSpeedMatch @0x82793020`: when the aggression state machine is speed matching, force
    /// the matched speed (never below the car's decent speed) and, if under the top speed, make it
    /// the desired speed.
    fn check_for_speed_match(&mut self, input: &DriverInput) {
        self.use_forced_speed = false;
        let Some(a) = &input.aggression else { return };
        if self.speed_selection_method == 0 || !self.aggression.is_speed_matching() {
            return;
        }
        let matched = self.aggression.calc_speed_match_speed(&a.car, a.player.as_ref(), self.desired_speed, input.dt);
        let below_top = self.desired_speed < self.top_speed;
        let speed = if a.car.decent_speed - matched >= 0.0 { a.car.decent_speed } else { matched };
        self.forced_speed = speed;
        if below_top {
            self.desired_speed = speed;
        }
        self.use_forced_speed = true;
    }

    /// `CheckForBoosting`: a forced speed boosts above 150 mph or 5 mph under it; otherwise boost
    /// when well under the desired speed, or while spurting forward.
    fn check_for_boosting(&self, input: &DriverInput) -> bool {
        if self.use_forced_speed {
            return input.speed > FORCED_BOOST_SPEED || self.forced_speed > BOOST_TO_CLOSE_SPEED_GAP + input.speed;
        }
        if input.speed < self.desired_speed && input.speed > NO_BOOST_SPEED {
            return self.desired_speed > ALWAYS_BOOST_SPEED || input.speed < self.desired_speed - BOOST_UP_TO_DESIRED_SPEED_OFFSET;
        }
        self.aggression.is_spurt_forward()
    }

    /// `AttemptToDriveAtDesiredSpeed`: accelerator ramps over 20 mph below, brake from 20 to 40 mph above.
    fn attempt_to_drive_at_desired_speed(&mut self, input: &DriverInput) {
        self.brake = 0.0;
        self.accelerator = 0.0;
        self.hand_brake = 0.0;
        if !(self.boost_time_remaining > 0.0) {
            if self.check_for_boosting(input) {
                self.boost_time_remaining = FORCED_BOOST_TIME;
                self.boosting = true;
            } else {
                self.boosting = false;
            }
        } else {
            self.boosting = true;
            self.boost_time_remaining -= input.dt;
        }
        let (speed, desired) = (input.speed, self.desired_speed);
        if speed < desired {
            self.accelerator = saturate((desired - speed) / ACCELERATION_MAX_DIFF);
        } else if speed > desired {
            self.brake = saturate(((speed - desired) - BRAKING_START_DIFF) / (BRAKING_MAX_DIFF - BRAKING_START_DIFF));
        }
    }

    /// `DoDrivingBehaviour` (normal driving state): steer, then drive at the desired speed, and
    /// watch for a route that doubles back.
    fn do_driving_behaviour(&mut self, input: &DriverInput) {
        self.calculate_steering_angle(input);
        // with drifting disallowed the car's own slides are not treated as drifts either
        let drifting = DriverInput { is_drifting: input.is_drifting && self.allow_drift, ..*input };
        let input = &drifting;
        match self.drift_state {
            DriftState::NormalDriving => {
                self.check_for_speed_match(input);
                self.attempt_to_drive_at_desired_speed(input);
                if input.is_drifting {
                    self.drift_state = DriftState::Drifting;
                }
                if self.estimate_need_for_drifting(input) {
                    self.drift_state = DriftState::StartDrift;
                }
                self.determine_180_turn(input);
            }
            DriftState::StartDrift => {
                self.check_for_speed_match(input);
                self.attempt_to_drive_at_desired_speed(input);
                if input.is_drifting {
                    self.drift_state = DriftState::Drifting;
                } else if !self.estimate_need_for_drifting(input) {
                    self.drift_state = DriftState::NormalDriving;
                } else {
                    self.start_drift(input);
                }
            }
            DriftState::Drifting => {
                // DoDrivingBehaviour case 2 (BrnAIDriver_Update.cpp:652-665): latch enter, clear exit.
                self.want_to_enter_drift = true;
                self.want_to_exit_drift = false;
                self.attempt_to_drive_at_desired_speed_in_drift();
                if !input.is_drifting {
                    self.drift_state = DriftState::NormalDriving;
                }
                if self.determine_drift_steering_angle(input).abs() < MAX_DRIFT_UNNECESSARY_ANGLE {
                    self.drift_state = DriftState::ExitDrifting;
                }
            }
            DriftState::ExitDrifting => {
                // DoDrivingBehaviour case 3 (BrnAIDriver_Update.cpp:667-679).
                self.brake = 0.0;
                self.use_forced_speed = false;
                self.accelerator = 0.0;
                self.boosting = false;
                self.hand_brake = 0.0;
                self.drifting_required = false;
                self.angle_for_drift = 0.0;
                self.want_to_enter_drift = false;
                self.want_to_exit_drift = true;
                if !input.is_drifting {
                    self.drift_state = DriftState::NormalDriving;
                }
            }
        }
    }

    /// `DetermineDriftSteeringAngle(CAR_MOVING)`: the signed angle from the car's motion to the
    /// racing line's direction `max(1.1 x speed, 10)` m ahead.
    fn determine_drift_steering_angle(&mut self, input: &DriverInput) -> f32 {
        if !self.line.is_initialised {
            return 0.0;
        }
        let flat = |v: glam::Vec3| Vec2::new(v.x, v.z);
        let mut from = flat(input.car.velocity);
        if !(from.x.abs() > VECTOR_EPSILON || from.y.abs() > VECTOR_EPSILON) {
            from = flat(input.car.direction);
        }
        if !(from.x.abs() > VECTOR_EPSILON || from.y.abs() > VECTOR_EPSILON) {
            return 0.0;
        }
        let from = normalize2(from);
        let look_ahead = (input.car.speed() * DRIFT_LOOK_AHEAD_SPEED_SCALE).max(DRIFT_LOOK_AHEAD_MIN);
        let Some((_, direction)) = self.line.point_far_ahead(look_ahead, self.car_pos) else { return 0.0 };
        signed_angle(from, direction)
    }

    /// `EstimateNeedForDrifting`: over 30 mph and the line turns more than 0.9 rad from the motion.
    fn estimate_need_for_drifting(&mut self, input: &DriverInput) -> bool {
        if !self.allow_drift || input.car.speed() < MIN_DRIFT_SPEED {
            return false;
        }
        let angle = self.determine_drift_steering_angle(input);
        self.angle_for_drift = angle;
        angle.abs() > DRIFT_TRIGGER_ANGLE
    }

    /// `StartDrift`: brake and full lock toward the turn, throttle on.
    fn start_drift(&mut self, input: &DriverInput) {
        self.brake = 1.0;
        self.want_to_enter_drift = true;
        self.want_to_exit_drift = false;
        let lock = if self.angle_for_drift >= 0.0 { 1.0 } else { -1.0 };
        self.hand_brake = 0.0;
        // C++ stores the accelerator after UpdateSteeringAngle (BrnAIDriver_Update.cpp:822-834).
        self.update_steering_angle(lock, input);
        self.accelerator = 1.0;
    }

    /// `AttemptToDriveAtDesiredSpeedInDrift`: on the throttle while the fan's speed ratio is at
    /// least 0.75, braking otherwise.
    fn attempt_to_drive_at_desired_speed_in_drift(&mut self) {
        self.use_forced_speed = false;
        self.boosting = false;
        if !(self.fan.speed_ratio() < DRIFT_SPEED_RATIO_THRESHOLD) {
            self.brake = 0.0;
            self.accelerator = 1.0;
        } else {
            self.brake = 1.0;
            self.accelerator = 0.0;
        }
    }

    /// `CalculateCarControls`.
    fn calculate_car_controls(&mut self, input: &DriverInput) {
        // C++ CalculateCarControls (BrnAIDriver.cpp:734): reset the forced-speed latch first.
        self.accelerator = 0.0;
        self.brake = 0.0;
        self.use_forced_speed = false;
        self.forced_speed = 0.0;
        self.boosting = false;
        self.hand_brake = 0.0;
        self.calculate_desired_speed(input);
        match self.behaviour {
            Behaviour::StartLine => {
                self.calculate_steering_angle(input);
                if input.speed > STOP_BRAKE_SPEED {
                    self.forced_speed = 0.0;
                    self.brake = 1.0;
                    self.use_forced_speed = true;
                }
            }
            Behaviour::RollingStart | Behaviour::DriveThru | Behaviour::Cruising | Behaviour::Fighting | Behaviour::Finished => self.do_driving_behaviour(input),
            Behaviour::QuickTurn => self.update_steering_angle(self.quick_turn_steering_lock, input),
            Behaviour::SlowTurn => self.do_slow_turn(input),
            Behaviour::Crashing => {}
            Behaviour::Launch => {
                self.brake = 0.0;
                self.boosting = false;
                self.accelerator = 1.0;
                self.steering_angle = -1.0;
            }
            Behaviour::PostRace => {
                self.calculate_steering_angle(input);
                self.brake = POST_RACE_BRAKE;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::data::tests::strip;
    use crate::route::RouteNode;
    use glam::Vec3;
    use std::sync::Arc;

    fn straight_route(n: usize) -> Route {
        let mut route = Route::default();
        for i in 0..n - 1 {
            route.add_node(RouteNode { x: 0.0, y: (i + 1) as f32 * 20.0, distance_to_checkpoint: 0.0, section: i as u16, portal: if i == 0 { 0 } else { 1 } });
        }
        route.status = Status::Complete;
        route.prepare(0);
        route
    }

    fn input<'a>(route: &'a Route, x: f32, z: f32, speed: f32, desired: f32) -> DriverInput<'a> {
        DriverInput {
            dt: 1.0 / 60.0,
            car: FanCar { position: Vec3::new(x, 0.0, z), velocity: Vec3::new(0.0, 0.0, speed), direction: Vec3::Z, right: Vec3::X },
            speed,
            crashing: false,
            in_air: false,
            aggression: None,
            is_drifting: false,
            route,
            next_route_node: 0,
            best_section: Some(0),
            desired_speed: desired,
            race_timer: 20.0,
            nearby: &[],
            schedule_offset: 0.0,
            distance_ahead_of_player: 0.0,
            opponent_index: 0,
            relative_location: 2,
        }
    }

    fn driver(sections: usize) -> (AiDriver, Route) {
        let data = Arc::new(strip(sections, 0));
        let mut d = AiDriver::new(data);
        d.set_behaviour(Behaviour::Cruising);
        (d, straight_route(sections))
    }

    fn run(d: &mut AiDriver, route: &Route, ticks: usize, x: f32, z: f32, speed: f32, desired: f32) -> Controls {
        let mut c = Controls::default();
        for _ in 0..ticks {
            c = d.update(&input(route, x, z, speed, desired));
        }
        c
    }

    #[test]
    fn the_pid_follows_p_plus_d_over_a_ring_of_ten() {
        let mut pid = PidController::new(1.5, 0.0, 0.5);
        assert_eq!(pid.output(), 0.0);
        pid.record(0.2, 0.1);
        assert!((pid.output() - 0.3).abs() < 1e-6);
        pid.record(0.4, 0.1);
        // 1.5 * 0.4 + 0.5 * (0.2 / 0.1)
        assert!((pid.output() - 1.6).abs() < 1e-5);
        for _ in 0..30 {
            pid.record(1.0, 0.1);
        }
        assert!((pid.output() - 1.5).abs() < 1e-5);
        pid.record(1.0, 0.0);
        assert!(pid.error_derivative() == 999_999.0);
        // the integral is a sliding window over ten records
        let mut i = PidController::new(0.0, 1.0, 0.0);
        for _ in 0..30 {
            i.record(1.0, 0.1);
        }
        assert!((i.output() - 1.0).abs() < 1e-4);
    }

    #[test]
    fn a_slow_car_on_a_straight_road_accelerates_and_steers_straight() {
        let (mut d, route) = driver(8);
        let c = run(&mut d, &route, 20, 0.0, 5.0, 5.0, 30.0);
        assert!(c.accelerator > 0.9 && c.brake == 0.0, "{c:?}");
        assert!(c.steering.abs() < 0.3, "{c:?}");
        assert!(!c.boost);
    }

    #[test]
    fn a_car_far_over_the_desired_speed_brakes_and_far_under_it_boosts() {
        let (mut d, route) = driver(8);
        let c = run(&mut d, &route, 20, 0.0, 5.0, 45.0, 20.0);
        assert!(c.brake > 0.9 && c.accelerator == 0.0, "{c:?}");
        let (mut d, route) = driver(8);
        let c = run(&mut d, &route, 20, 0.0, 5.0, 25.0, 60.0);
        assert!(c.boost, "{c:?}");
        assert!(c.accelerator > 0.99);
    }

    #[test]
    fn a_car_off_to_one_side_steers_back_toward_the_road() {
        let (mut left, route) = driver(8);
        let a = run(&mut left, &route, 30, -3.5, 5.0, 20.0, 30.0);
        let (mut right, route2) = driver(8);
        let b = run(&mut right, &route2, 30, 3.5, 5.0, 20.0, 30.0);
        assert!(a.steering != 0.0 && b.steering != 0.0, "{a:?} {b:?}");
        // opposite sides steer opposite ways
        assert!(a.steering.signum() != b.steering.signum(), "{a:?} {b:?}");
        // a car on the right (+x) steers toward -x: retail's positive-is-counter-clockwise gives a positive angle
        assert!(b.steering > 0.0, "{b:?}");
    }

    #[test]
    fn the_start_line_holds_the_grid_and_post_race_brakes_gently() {
        let (mut d, route) = driver(8);
        d.set_behaviour(Behaviour::StartLine);
        let c = run(&mut d, &route, 5, 0.0, 5.0, 8.0, 30.0);
        assert_eq!(c.brake, 1.0);
        assert_eq!(c.accelerator, 0.0);
        d.set_behaviour(Behaviour::PostRace);
        let c = run(&mut d, &route, 5, 0.0, 5.0, 8.0, 30.0);
        assert_eq!(c.brake, POST_RACE_BRAKE);
    }

    #[test]
    fn a_car_sliding_far_off_the_line_enters_and_leaves_a_drift() {
        let (mut d, route) = driver(8);
        let mut inp = input(&route, 0.0, 5.0, 20.0, 30.0);
        // moving mostly sideways (+x) while the road runs along +z: the line is ~1.1 rad off the motion
        inp.car.velocity = glam::Vec3::new(18.0, 0.0, 9.0);
        inp.car.direction = glam::Vec3::new(0.9, 0.0, 0.44).normalize();
        inp.car.right = glam::Vec3::new(-0.44, 0.0, 0.9).normalize();
        inp.speed = 20.0;
        let mut c = d.update(&inp);
        for _ in 0..4 {
            c = d.update(&inp);
        }
        assert_eq!(d.drift_state, DriftState::StartDrift, "angle {}", d.angle_for_drift);
        assert!(d.angle_for_drift.abs() > 0.9);
        // StartDrift latches want-to-enter (BrnAIDriver_Update.cpp:822-826)
        assert!(d.want_to_enter_drift && !d.want_to_exit_drift);
        // StartDrift: brake and throttle together with full lock toward the turn
        assert_eq!((c.brake, c.accelerator), (1.0, 1.0), "{c:?}");
        assert_eq!(c.steering.signum(), d.angle_for_drift.signum());
        // the car reports it is drifting: Drifting, throttle while the fan ratio is high
        inp.is_drifting = true;
        d.update(&inp);
        assert_eq!(d.drift_state, DriftState::Drifting);
        // once the motion lines up with the road the drift is unnecessary: exit, then normal driving
        inp.car.velocity = glam::Vec3::new(0.0, 0.0, 20.0);
        inp.car.direction = glam::Vec3::Z;
        inp.car.right = glam::Vec3::X;
        d.update(&inp);
        assert_eq!(d.drift_state, DriftState::ExitDrifting);
        inp.is_drifting = false;
        let c = d.update(&inp);
        assert_eq!(d.drift_state, DriftState::NormalDriving);
        assert_eq!((c.brake, c.accelerator), (0.0, 0.0));
        // EXIT_DRIFTING clears enter, raises exit, clears drifting-required (BrnAIDriver_Update.cpp:667-679)
        assert!(!d.want_to_enter_drift && d.want_to_exit_drift && !d.drifting_required);
        let _ = c;
        // below 30 mph a drift is never wanted
        let (mut slow, route2) = driver(8);
        let mut inp2 = input(&route2, 0.0, 5.0, 8.0, 30.0);
        inp2.car.velocity = glam::Vec3::new(8.0, 0.0, 4.0);
        for _ in 0..6 {
            slow.update(&inp2);
        }
        assert_eq!(slow.drift_state, DriftState::NormalDriving);
    }

    #[test]
    fn traffic_right_ahead_caps_the_desired_speed() {
        let (mut d, route) = driver(8);
        run(&mut d, &route, 5, 0.0, 5.0, 20.0, 40.0);
        let free = d.desired_speed;
        let blocker = [NearbyVehicle { velocity: Vec2::ZERO, centre: Vec2::new(0.0, 8.0), kind: crate::steering_fan::NearbyKind::Traffic }];
        let mut inp = input(&route, 0.0, 5.0, 20.0, 40.0);
        inp.nearby = &blocker;
        for _ in 0..40 {
            d.update(&inp);
        }
        assert!(d.desired_speed < free * 0.8, "{} vs {free}", d.desired_speed);
    }

    #[test]
    fn a_stuck_car_turns_around_and_a_crashing_car_lets_go_of_the_controls() {
        let (mut d, route) = driver(8);
        // 2 s at under 10 mph
        let mut turned = false;
        for _ in 0..150 {
            d.update(&input(&route, 0.0, 5.0, 0.5, 30.0));
            turned |= d.behaviour == Behaviour::SlowTurn;
        }
        // a car already facing the route drops straight back out of the turn (within 20 degrees)
        assert!(turned);
        let mut inp = input(&route, 0.0, 5.0, 0.5, 30.0);
        inp.crashing = true;
        let c = d.update(&inp);
        assert_eq!(d.behaviour, Behaviour::Crashing);
        assert_eq!((c.accelerator, c.brake), (0.0, 0.0));
        assert!(d.is_stuck(20.0, true) || d.stuck_time == 0.0);
    }

    #[test]
    fn a_route_that_doubles_back_triggers_a_slow_turn_when_slow_and_a_quick_turn_when_fast() {
        let (mut d, route) = driver(8);
        // facing -Z while the route runs +Z
        let mut inp = input(&route, 0.0, 5.0, 8.0, 30.0);
        inp.car.direction = -Vec3::Z;
        inp.car.right = -Vec3::X;
        for _ in 0..5 {
            d.update(&inp);
        }
        assert_eq!(d.behaviour, Behaviour::SlowTurn);
        let (mut d, route) = driver(8);
        let mut inp = input(&route, 0.0, 5.0, 20.0, 30.0);
        inp.car.direction = -Vec3::Z;
        inp.car.right = -Vec3::X;
        for _ in 0..5 {
            d.update(&inp);
        }
        assert_eq!(d.behaviour, Behaviour::QuickTurn);
        assert_eq!(d.steering_angle.abs(), 1.0);
    }

    #[test]
    fn the_fan_mode_follows_schedule_and_position() {
        let (mut d, route) = driver(8);
        let mut inp = input(&route, 0.0, 5.0, 20.0, 30.0);
        inp.schedule_offset = 5.0;
        inp.distance_ahead_of_player = 10.0;
        d.update(&inp);
        assert_eq!(d.fan.bias_mode, BiasMode::RaceDangerous);
        inp.relative_location = 0;
        d.update(&inp);
        assert_eq!(d.fan.bias_mode, BiasMode::Race);
        inp.relative_location = 3;
        inp.schedule_offset = 0.0;
        inp.opponent_index = 1;
        d.update(&inp);
        assert_eq!(d.fan.bias_mode, BiasMode::SlamRivals);
        inp.opponent_index = 3;
        d.update(&inp);
        assert_eq!(d.fan.bias_mode, BiasMode::Race);
    }

    /// Before the racing line is up the fan holds no live weightings, so the speed ratio is the straight-ahead 1.0
    /// whatever the stale weights say (the console never reads an unrefreshed fan; see calculate_desired_speed).
    #[test]
    fn an_unweighted_fan_does_not_cap_the_speed_before_the_racing_line_is_up() {
        let empty = Route::default();
        let mut straight = AiDriver::new(Arc::new(strip(8, 0)));
        let mut hard_left = AiDriver::new(Arc::new(strip(8, 0)));
        straight.set_behaviour(Behaviour::Cruising);
        hard_left.set_behaviour(Behaviour::Cruising);
        straight.fan.cumulative_weighting[8] = 1.0;
        hard_left.fan.cumulative_weighting[0] = 1.0;
        straight.update(&input(&empty, 0.0, 5.0, 20.0, 30.0));
        hard_left.update(&input(&empty, 0.0, 5.0, 20.0, 30.0));
        assert!(!straight.is_racing_line_initialised && !hard_left.is_racing_line_initialised);
        assert!(straight.desired_speed > 0.0);
        assert!((hard_left.desired_speed - straight.desired_speed).abs() < 1e-4, "{} vs {}", hard_left.desired_speed, straight.desired_speed);
    }

    /// (b) the race-timer gate before the aggressive race rows is KF_PRE_AGGRESSION_DELAY (5 s).
    #[test]
    fn the_race_rows_wait_for_the_pre_aggression_delay() {
        let (mut d, route) = driver(8);
        let mut inp = input(&route, 0.0, 5.0, 20.0, 30.0);
        inp.schedule_offset = 5.0;
        inp.distance_ahead_of_player = 10.0;
        inp.race_timer = 4.9;
        d.update(&inp);
        assert_eq!(d.fan.bias_mode, BiasMode::Race);
        inp.race_timer = 5.1;
        d.update(&inp);
        assert_eq!(d.fan.bias_mode, BiasMode::RaceDangerous);
    }

    /// (c) InitialiseRacingLine: 25 m only while FIGHTING with a valid aggression target, else 50 m.
    #[test]
    fn the_hng_spread_is_25_only_for_fighting_with_a_target() {
        assert_eq!(spread_hng_for(Behaviour::Fighting, true), 25.0);
        assert_eq!(spread_hng_for(Behaviour::Fighting, false), 50.0);
        assert_eq!(spread_hng_for(Behaviour::Cruising, true), 50.0);
        assert_eq!(spread_hng_for(Behaviour::QuickTurn, true), 50.0);
    }

    /// (e) AICar::GetSpeed is the signed forward speed (mafSpeeds from mfSpeedMPH), not |velocity|.
    #[test]
    fn the_fan_speed_is_the_signed_forward_speed() {
        let forward = FanCar { position: Vec3::ZERO, velocity: Vec3::new(0.0, 0.0, -5.0), direction: Vec3::Z, right: Vec3::X };
        assert_eq!(forward.speed(), -5.0);
        let sliding = FanCar { velocity: Vec3::new(3.0, 0.0, 4.0), ..forward };
        assert!((sliding.speed() - 4.0).abs() < 1e-6);
    }
}
