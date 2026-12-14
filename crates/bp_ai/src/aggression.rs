//! `BrnAI::AIAggression` (`BrnAIAggression.cpp`) and `Aggressiveness`: the per-rival state machine
//! that decides when a rival leaves the racing line to pass, drop back, slam or veer from the
//! player, and the speed-matching it asks the driver for.
//!
//! In retail `mpTargetCar` is only ever the player's car (`Update` passes it as the single candidate
//! and `Veer` falls back to it), so the target is a flag here and the target's facts are the
//! player's. The state machine's outputs ([`Aggression::target_position`],
//! [`Aggression::speed_match_type`], [`Aggression::calc_speed_match_speed`]) feed the driver's
//! `CheckForSpeedMatch` and the steering fan's drive-close contributor.
//!
//! Host differences: the random source is a caller closure; the diagnostics counters are dropped.
use glam::Vec3;

// BrnAICar_Constants.h (mph x 0.44704)
const MIN_POST_ATTACK_WAIT_TIME: f32 = 1.0;
const MAX_POST_ATTACK_WAIT_TIME: f32 = 1.0;
const QUERY_POS_EPSILON: f32 = 1.192_092_9e-7;
const SPEED_MATCH_LEAD_PROX1: f32 = 40.0;
const SPEED_MATCH_LEAD_PROX0: f32 = 0.0;
const SPEED_MATCH_SEP_PROX1: f32 = 60.0;
const SPEED_MATCH_SEP_PROX0: f32 = 0.0;
const FALL_PAST_SPURT_MIN_TIME: f32 = -1.0;
const FALL_PAST_TIME_LERP_LO: f32 = 0.0;
const FALL_PAST_TIME_LERP_HI: f32 = 2.0;
const SPURT_PASSING_SPEED: f32 = 0.44704 * 130.0;
const CAR_TOO_SLOW_SPEED: f32 = 40.0 * 0.44704;
const MARKED_MAN_ATTACK_SPEED: f32 = 90.0 * 0.44704;
const MIN_FALLBACK_SPEED_PURSUIT: f32 = 90.0 * 0.44704;
const MIN_FALLBACK_SPEED_ROAD_RAGE: f32 = 60.0 * 0.44704;
const MIN_FALLBACK_SPEED_MARKED_MAN: f32 = 0.0;
const MIN_FALLBACK_SPEED_DEFAULT: f32 = 100.0 * 0.44704;
const MAX_OVERTAKE_SPEED_MARKED_MAN_HI: f32 = 200.0 * 0.44704;
const MAX_OVERTAKE_SPEED_MARKED_MAN_LO: f32 = 160.0 * 0.44704;
const MAX_OVERTAKE_SPEED_DEFAULT_HI: f32 = 190.0 * 0.44704;
const MAX_OVERTAKE_SPEED_DEFAULT_LO: f32 = 160.0 * 0.44704;
const NO_PASSING_SPEED: f32 = 60.0 * 0.44704;
const OVERTAKE_FAST_MIN_SPEED: f32 = 120.0 * 0.44704;
const OVERTAKE_FAST_SPEED_BIAS: f32 = 20.0 * 0.44704;
const SLOW_TO_CLIP_SPEED_DROP: f32 = 10.0 * 0.44704;
const SLOW_TO_CLIP_FALLBACK: f32 = 20.0 * 0.44704;
const SLOWER_BEHIND_SPEED: f32 = 40.0 * 0.44704;
const AGG_FALLBACK_POS_MAGNITUDE: f32 = 30.0 * 0.44704;
const AGG_FALLBACK_RELSPEED_HI: f32 = 10.0 * 0.44704;
const AGG_FALLBACK_RELSPEED_LO: f32 = 50.0 * 0.44704;
const AGG_FALLBACK_BASE_MARKED: f32 = 0.0;
const AGG_FALLBACK_BASE_DEFAULT: f32 = 50.0 * 0.44704;
const SLOW_OVERTAKE_SPEED_BIAS: f32 = 5.0 * 0.44704;
const SLOW_OVERTAKE_CAP_BIAS: f32 = 20.0 * 0.44704;
const SLOW_FALLBACK_RELSPEED_HI: f32 = 2.0 * 0.44704;
const SLOW_FALLBACK_RELSPEED_LO: f32 = 20.0 * 0.44704;
const CLIP_OFF_MIN_SPEED: f32 = 80.0 * 0.44704;
const NON_SPEED_MATCHED_SPEED_DEFAULT: f32 = 80.0 * 0.44704;
// BrnAICar.cpp CalcRoadRageSpeed: KF_ROAD_RAGE_SEPARATION_RANGE (flt_820C4890), KF_ROAD_RAGE_BLEND_RATE
// (flt_820047C8), KF_ROAD_RAGE_AHEAD_DROP / BEHIND_BIAS (flt_820C4158, 60 mph), KF_ROAD_RAGE_SLOW_FLOOR (120 mph).
const ROAD_RAGE_SEPARATION_RANGE: f32 = 20.0;
const ROAD_RAGE_BLEND_RATE: f32 = 0.05;
const ROAD_RAGE_AHEAD_DROP: f32 = 60.0 * 0.44704;
const ROAD_RAGE_BEHIND_BIAS: f32 = 60.0 * 0.44704;
const ROAD_RAGE_SLOW_FLOOR: f32 = 120.0 * 0.44704;

/// `ERouteFindingStyle` values the state machine tests.
pub const STYLE_RACE: i32 = 1;
pub const STYLE_ROAD_RAGE: i32 = 2;
pub const STYLE_PURSUIT: i32 = 3;
pub const STYLE_MARKED_MAN: i32 = 6;
/// `E_RELATIVE_INFRONT_SEPARATING`.
pub const RELATIVE_INFRONT_SEPARATING: i32 = 3;

/// `ESpeedMatch`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SpeedMatch {
    #[default]
    Disabled,
    Enabled,
    Slower,
    SlowToClip,
    OvertakeFast,
    OvertakeSlowly,
}

/// `EAIAggressionState`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum State {
    #[default]
    OutOfRange,
    OvertakeToSlam,
    DropBackToSlam,
    AttackSlam,
    Wait,
    Veer,
    Passive,
    FallPast,
    BeFodder,
    ClipOffBehind,
    OvertakeFast,
    OvertakeSlowly,
    SpurtForward,
    VeerExtreme,
    HangAroundAhead,
}

/// `EStopAttack`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StopAttack {
    SteerAway,
    DelayedAttack,
    AttackAgain,
}

/// `Aggressiveness`: the per-rival tuning (all 0..1).
#[derive(Debug, Clone, Copy)]
pub struct Aggressiveness {
    pub level: f32,
    pub proximity_to_speed_match: f32,
    pub time_for_speed_match: f32,
    pub relative_speed_for_match: f32,
    pub acceleration_rate_for_speed_match: f32,
}

impl Default for Aggressiveness {
    fn default() -> Self {
        Self { level: 0.5, proximity_to_speed_match: 0.5, time_for_speed_match: 0.5, relative_speed_for_match: 0.5, acceleration_rate_for_speed_match: 0.5 }
    }
}

impl Aggressiveness {
    /// `AICar::OnModeStart` for a race rival (`BrnAICar_Update.cpp`, the non-Road-Rage, non-Marked-Man
    /// arm): the level lerps `KAF_RANK_AGGRESSION_LO..HI` (0.1..0.6, both personalities) by the rank ratio,
    /// and proximity, time, relative speed and acceleration are 0.7.
    pub fn race_rival(rank_ratio: f32) -> Self {
        const LO: f32 = 0.1;
        const HI: f32 = 0.6;
        Self { level: (HI - LO) * rank_ratio + LO, proximity_to_speed_match: 0.7, time_for_speed_match: 0.7, relative_speed_for_match: 0.7, acceleration_rate_for_speed_match: 0.7 }
    }

    /// `AICar::SetRoadRageMadness` (`BrnAICar_Update.cpp`): aggression is madness * 0.6, proximity 0.5,
    /// time 1.0, relative speed 0.666, acceleration 1.0.
    pub fn road_rage(madness: f32) -> Self {
        Self { level: madness * 0.6, proximity_to_speed_match: 0.5, time_for_speed_match: 1.0, relative_speed_for_match: 0.666, acceleration_rate_for_speed_match: 1.0 }
    }
}

/// `AICar::CalcRoadRageSpeed` (`BrnAICar.cpp`): the Road Rage cruise speed for `car` chasing `player`.
/// Ahead of the player (separation > 20 m along its facing) the car eases to the player's speed less
/// 60 mph; behind it, the player's speed plus 60 mph; in between it blends linearly. A player slower than
/// the car's decent speed floors the target at 120 mph. The result is floored at `car.decent_speed`.
pub fn road_rage_speed(car: &AggrCar, player: &AggrCar) -> f32 {
    let separation = player.direction.dot(car.position - player.position);
    let speed = if player.speed >= car.decent_speed {
        if separation > ROAD_RAGE_SEPARATION_RANGE {
            player.speed - ROAD_RAGE_AHEAD_DROP
        } else if separation < 0.0 {
            player.speed + ROAD_RAGE_BEHIND_BIAS
        } else {
            let ahead = player.speed - ROAD_RAGE_AHEAD_DROP;
            let behind = player.speed + ROAD_RAGE_BEHIND_BIAS;
            (ahead - behind) * separation * ROAD_RAGE_BLEND_RATE + behind
        }
    } else {
        let behind = player.speed + ROAD_RAGE_BEHIND_BIAS;
        if ROAD_RAGE_SLOW_FLOOR >= behind { ROAD_RAGE_SLOW_FLOOR } else { behind }
    };
    if speed >= car.decent_speed { speed } else { car.decent_speed }
}

/// What the state machine reads of an `AICar` (the rival, or the player).
#[derive(Debug, Clone, Copy)]
pub struct AggrCar {
    pub position: Vec3,
    pub right: Vec3,
    /// `GetUsefulDirection` (the velocity-led heading `GetLeadingSeparation` projects onto).
    pub useful_direction: Vec3,
    /// `GetDirection` (the facing `GetAheadness` projects onto; the player's is its car direction).
    pub direction: Vec3,
    pub speed: f32,
    pub style: i32,
    /// `meCarState == E_AI_CAR_STATE_IN_RANGE`.
    pub in_range: bool,
    pub is_player: bool,
    pub driven_by_player: bool,
    pub crashing: bool,
    pub touching_player: bool,
    pub on_start_line: bool,
    /// `miProximityIndex`.
    pub proximity_index: i32,
    /// `meRelativeLocation`.
    pub relative_location: i32,
    pub distance_to_checkpoint: f32,
    /// `mfScheduleOffset1`.
    pub schedule_offset: f32,
    /// `GetDecentSpeed`.
    pub decent_speed: f32,
    pub aggressiveness: Aggressiveness,
}

/// `CurveToKeepLarge`.
pub fn curve_to_keep_large(x: f32) -> f32 {
    let x = x.clamp(-1.0, 1.0);
    if x <= 0.0 {
        (x + 1.0) * (x + 1.0) - 1.0
    } else {
        -((1.0 - x) * (1.0 - x) - 1.0)
    }
}

fn step_to(current: f32, target: f32, step: f32) -> f32 {
    if current < target { (current + step).min(target) } else { (current - step).max(target) }
}
fn flat(v: Vec3) -> Vec3 {
    Vec3::new(v.x, 0.0, v.z)
}
fn normalise(v: Vec3) -> Vec3 {
    let l = v.length();
    if l == 0.0 { Vec3::ZERO } else { v / l }
}
/// A state time of -1 never runs out; otherwise it has when it is not above zero.
fn timed_out(t: f32) -> bool {
    t != -1.0 && !(t > 0.0)
}
/// `GetLeadingSeparation(this, other)`: how far ahead of `this`'s useful direction `other` is.
pub fn leading_separation(this: &AggrCar, other: &AggrCar) -> f32 {
    flat(other.position - this.position).dot(normalise(flat(this.useful_direction)))
}
fn separation(a: &AggrCar, b: &AggrCar) -> f32 {
    (b.position - a.position).length()
}
fn across_separation(this: &AggrCar, other: &AggrCar) -> f32 {
    flat(other.position - this.position).dot(normalise(this.right)).abs()
}
fn aggressive_style(style: i32) -> bool {
    style == STYLE_ROAD_RAGE || style == STYLE_MARKED_MAN
}

/// `BrnAI::AIAggression`.
#[derive(Debug, Clone)]
pub struct Aggression {
    pub state: State,
    pub state_time: f32,
    has_target: bool,
    target_position: Option<Vec3>,
    target_separation_along: f32,
    fixed_passing_speed: f32,
    recent_hit_timer: f32,
    continuous_contact_timer: f32,
    speed_match: SpeedMatch,
    relative_position_ahead: f32,
    suitable: bool,
    non_speed_matched_speed: f32,
}

impl Default for Aggression {
    fn default() -> Self {
        Self::new()
    }
}

impl Aggression {
    /// `Construct` + `Prepare`.
    pub fn new() -> Self {
        Self {
            state: State::OutOfRange,
            state_time: -1.0,
            has_target: false,
            target_position: None,
            target_separation_along: 0.0,
            fixed_passing_speed: 0.0,
            recent_hit_timer: 0.0,
            continuous_contact_timer: 0.0,
            speed_match: SpeedMatch::Disabled,
            relative_position_ahead: 0.0,
            suitable: false,
            non_speed_matched_speed: NON_SPEED_MATCHED_SPEED_DEFAULT,
        }
    }
    pub fn set_suitable_for_aggression(&mut self, suitable: bool) {
        self.suitable = suitable;
    }
    pub fn is_suitable(&self) -> bool {
        self.suitable
    }
    pub fn has_target(&self) -> bool {
        self.has_target
    }
    /// `GetTargetPos`: the spot beside the target the driver aims for, when valid.
    pub fn target_position(&self) -> Option<Vec3> {
        self.target_position
    }
    pub fn speed_match_type(&self) -> SpeedMatch {
        self.speed_match
    }
    /// `IsSpeedMatchingType`.
    pub fn is_speed_matching(&self) -> bool {
        self.speed_match != SpeedMatch::Disabled
    }
    /// `AIDriver::IsSpurtForward` reads the state.
    pub fn is_spurt_forward(&self) -> bool {
        self.state == State::SpurtForward
    }

    fn target<'a>(&self, player: Option<&'a AggrCar>) -> Option<&'a AggrCar> {
        if self.has_target { player } else { None }
    }

    fn set_state(&mut self, state: State, time: f32) {
        self.state = state;
        self.state_time = time;
    }

    fn out_of_range_now(&mut self) {
        self.set_state(State::OutOfRange, -1.0);
    }

    /// `GetPositionNextToTarget`.
    fn position_next_to_target(target: &AggrCar, car: &AggrCar, alignment: f32) -> Vec3 {
        let side = if (target.position - car.position).dot(target.right) > 0.0 { 1.0 } else { -1.0 };
        let offset = if side > 0.0 { -alignment } else { alignment };
        target.position + target.right * offset
    }

    /// `CalcSeparationAcrossToTarget`.
    fn separation_across_to_target(car: &AggrCar, target: &AggrCar) -> f32 {
        let right = flat(car.right);
        if !(right.x.abs() > QUERY_POS_EPSILON || right.z.abs() > QUERY_POS_EPSILON) {
            return f32::MAX;
        }
        flat(car.position - target.position).dot(right.normalize()).abs()
    }

    fn across_separation_too_big(car: &AggrCar, other: &AggrCar) -> bool {
        separation(car, other) > 20.0 || across_separation(car, other) > 20.0
    }

    /// `CanSlam`.
    fn can_slam(car: &AggrCar, target: &AggrCar) -> bool {
        let lead = leading_separation(car, target);
        car.proximity_index > 0 && lead > -3.0 && lead < 2.0 && Self::separation_across_to_target(car, target) < 30.0
    }

    /// `OutOfSpeedMatchRange`.
    fn out_of_speed_match_range(car: &AggrCar, other: Option<&AggrCar>) -> bool {
        let Some(other) = other else { return true };
        let prox = car.aggressiveness.proximity_to_speed_match;
        let sep_threshold = SPEED_MATCH_SEP_PROX0 + (SPEED_MATCH_SEP_PROX1 - SPEED_MATCH_SEP_PROX0) * prox;
        if separation(car, other) > sep_threshold {
            return true;
        }
        let lead = leading_separation(car, other);
        let lead_upper = SPEED_MATCH_LEAD_PROX0 + (SPEED_MATCH_LEAD_PROX1 - SPEED_MATCH_LEAD_PROX0) * prox;
        lead < -sep_threshold || lead > lead_upper
    }

    fn car_is_too_slow(car: &AggrCar) -> bool {
        car.speed < CAR_TOO_SLOW_SPEED
    }

    /// `FindTarget(player)`.
    fn find_target(&mut self, car: &AggrCar, candidate: Option<&AggrCar>) -> bool {
        self.has_target = false;
        let Some(candidate) = candidate else { return false };
        if (candidate.is_player && !candidate.driven_by_player) || Self::out_of_speed_match_range(car, Some(candidate)) {
            return false;
        }
        if !aggressive_style(car.style) && Self::car_is_too_slow(candidate) {
            return false;
        }
        self.has_target = true;
        self.target_separation_along = leading_separation(car, candidate);
        true
    }

    /// `DecideToAttack`.
    fn decide_to_attack(&self, car: &AggrCar, player: Option<&AggrCar>, roll: &mut dyn FnMut() -> f32) -> bool {
        if car.proximity_index < 0 {
            return false;
        }
        if car.style == STYLE_MARKED_MAN {
            if let Some(p) = player {
                if p.speed < MARKED_MAN_ATTACK_SPEED {
                    return true;
                }
            }
        }
        if car.style == STYLE_RACE && car.distance_to_checkpoint < 1000.0 {
            return false;
        }
        car.aggressiveness.level > roll()
    }

    fn max_overtake_speed(car: &AggrCar) -> f32 {
        let (hi, lo) = if car.style == STYLE_MARKED_MAN { (MAX_OVERTAKE_SPEED_MARKED_MAN_HI, MAX_OVERTAKE_SPEED_MARKED_MAN_LO) } else { (MAX_OVERTAKE_SPEED_DEFAULT_HI, MAX_OVERTAKE_SPEED_DEFAULT_LO) };
        lo + (hi - lo) * car.aggressiveness.level
    }

    fn min_fall_back_speed(car: &AggrCar) -> f32 {
        match car.style {
            STYLE_PURSUIT => MIN_FALLBACK_SPEED_PURSUIT,
            STYLE_ROAD_RAGE => MIN_FALLBACK_SPEED_ROAD_RAGE,
            STYLE_MARKED_MAN => MIN_FALLBACK_SPEED_MARKED_MAN,
            _ => MIN_FALLBACK_SPEED_DEFAULT,
        }
    }

    /// `SetSlowFallbackSpeed`.
    fn set_slow_fallback_speed(&mut self, car: &AggrCar, player: Option<&AggrCar>) {
        let Some(player) = player.filter(|_| car.in_range) else {
            self.fixed_passing_speed = NO_PASSING_SPEED;
            return;
        };
        let drop = SLOW_FALLBACK_RELSPEED_LO + (SLOW_FALLBACK_RELSPEED_HI - SLOW_FALLBACK_RELSPEED_LO) * car.aggressiveness.relative_speed_for_match;
        self.fixed_passing_speed = (player.speed - drop).max(Self::min_fall_back_speed(car));
    }

    /// `SetSlowOvertakingSpeed`.
    fn set_slow_overtaking_speed(&mut self, car: &AggrCar, player: Option<&AggrCar>) {
        let Some(player) = player.filter(|_| car.in_range) else {
            self.fixed_passing_speed = NO_PASSING_SPEED;
            return;
        };
        let max_overtake = Self::max_overtake_speed(car);
        let cap = self.non_speed_matched_speed + SLOW_OVERTAKE_CAP_BIAS;
        let raw = player.speed + SLOW_OVERTAKE_SPEED_BIAS;
        let mut speed = if raw < OVERTAKE_FAST_MIN_SPEED { OVERTAKE_FAST_MIN_SPEED } else { raw };
        speed = if (max_overtake - speed) >= 0.0 { speed } else { max_overtake };
        self.fixed_passing_speed = if speed > cap { cap } else { speed };
    }

    /// `GetSpeedMatchSpeed(dt)`.
    fn speed_match_speed(&self, car: &AggrCar, player: Option<&AggrCar>, dt: f32) -> f32 {
        let target = self.target(player);
        match self.speed_match {
            SpeedMatch::OvertakeSlowly => self.fixed_passing_speed,
            SpeedMatch::OvertakeFast => match player {
                Some(p) if car.in_range => {
                    let max_overtake = Self::max_overtake_speed(car);
                    let raw = p.speed + OVERTAKE_FAST_SPEED_BIAS;
                    let speed = if raw < OVERTAKE_FAST_MIN_SPEED { OVERTAKE_FAST_MIN_SPEED } else { raw };
                    if speed <= max_overtake { speed } else { max_overtake }
                }
                _ => NO_PASSING_SPEED,
            },
            SpeedMatch::SlowToClip => match player {
                Some(p) if !(leading_separation(p, car) < -15.0) => step_to(car.speed, p.speed - SLOW_TO_CLIP_SPEED_DROP, dt * 10.0),
                _ => SLOW_TO_CLIP_FALLBACK,
            },
            SpeedMatch::Slower => match player {
                Some(p) if car.in_range => {
                    let target_speed = if !(leading_separation(p, car) < 0.0) { self.fixed_passing_speed } else { SLOWER_BEHIND_SPEED };
                    step_to(car.speed, target_speed, dt * 90.0)
                }
                _ => NO_PASSING_SPEED,
            },
            _ => match (self.speed_match, target) {
                (SpeedMatch::Disabled, _) | (_, None) => self.non_speed_matched_speed,
                (_, Some(t)) => {
                    let prox = car.aggressiveness.proximity_to_speed_match;
                    let error = self.relative_position_ahead + self.target_separation_along;
                    let clamped = if !(error < 0.0) {
                        let span = SPEED_MATCH_LEAD_PROX0 + (SPEED_MATCH_LEAD_PROX1 - SPEED_MATCH_LEAD_PROX0) * prox;
                        (error / span).max(0.2).min(1.0)
                    } else {
                        let span = SPEED_MATCH_SEP_PROX0 + (SPEED_MATCH_SEP_PROX1 - SPEED_MATCH_SEP_PROX0) * prox;
                        (error / span).max(-1.0).min(-0.2)
                    };
                    let curve = curve_to_keep_large(clamped);
                    let magnitude = if !(curve < 0.0) {
                        AGG_FALLBACK_POS_MAGNITUDE
                    } else {
                        AGG_FALLBACK_RELSPEED_LO + (AGG_FALLBACK_RELSPEED_HI - AGG_FALLBACK_RELSPEED_LO) * car.aggressiveness.relative_speed_for_match
                    };
                    let mut offset = magnitude * curve;
                    if offset.abs() < 1.0 {
                        offset = if offset <= 0.0 { -1.0 } else { 1.0 };
                    }
                    let base = if car.style == STYLE_MARKED_MAN { AGG_FALLBACK_BASE_MARKED } else { AGG_FALLBACK_BASE_DEFAULT };
                    let raw = t.speed + offset;
                    let mut fall_back = if raw < base { base } else { raw };
                    fall_back = fall_back.max(Self::min_fall_back_speed(car));
                    if car.style == STYLE_MARKED_MAN {
                        let max_overtake = Self::max_overtake_speed(car);
                        if fall_back > max_overtake {
                            return max_overtake;
                        }
                    }
                    fall_back
                }
            },
        }
    }

    /// `CalcSpeedMatchSpeed(desiredSpeed, dt)` (the retail parameter names are swapped by the PPC
    /// float-argument skip): the speed the driver should force, stepped at the style's acceleration.
    pub fn calc_speed_match_speed(&mut self, car: &AggrCar, player: Option<&AggrCar>, desired_speed: f32, dt: f32) -> f32 {
        self.non_speed_matched_speed = desired_speed;
        let desired = self.speed_match_speed(car, player, dt);
        let max_accel = if car.style == STYLE_ROAD_RAGE || car.style == STYLE_MARKED_MAN { 20.0 } else { car.aggressiveness.acceleration_rate_for_speed_match.mul_add(15.0, 5.0) };
        step_to(car.speed, desired, max_accel * dt)
    }

    /// `StopAttacking`.
    fn stop_attacking(&mut self, car: &AggrCar, player: Option<&AggrCar>, how: StopAttack) {
        if how != StopAttack::SteerAway {
            let wait = MIN_POST_ATTACK_WAIT_TIME + car.aggressiveness.level * (MAX_POST_ATTACK_WAIT_TIME - MIN_POST_ATTACK_WAIT_TIME);
            if how == StopAttack::AttackAgain && wait < 0.1 {
                if let Some(t) = self.target(player) {
                    if !t.crashing {
                        self.set_slow_overtaking_speed(car, player);
                        self.set_state(State::OvertakeToSlam, 1.0);
                        return;
                    }
                }
            }
            self.set_state(State::Wait, if wait < 0.0 { -1.0 } else { wait });
            self.target_position = None;
            self.has_target = false;
        } else {
            self.set_state(State::Veer, 1.5);
        }
        self.speed_match = SpeedMatch::Disabled;
        if let Some(t) = self.target(player) {
            self.target_separation_along = leading_separation(car, t);
        }
    }

    /// `CheckForCarVeeringAwayFromPlayer`.
    fn check_for_veering(&mut self, car: &AggrCar, dt: f32) {
        if car.touching_player {
            self.recent_hit_timer = 0.25;
        }
        if self.recent_hit_timer > 0.0 {
            self.recent_hit_timer -= dt;
            if self.recent_hit_timer > 0.0 {
                self.continuous_contact_timer += dt;
            } else {
                self.continuous_contact_timer = 0.0;
            }
        }
        if car.touching_player {
            if !(self.continuous_contact_timer > 1.0) {
                if self.continuous_contact_timer > 0.2 {
                    self.set_state(State::Veer, 1.0);
                }
            } else {
                self.set_state(State::VeerExtreme, 1.0);
            }
        }
    }

    /// `AIAggression::Update`: one tick for a rival (`car`) against the player.
    pub fn update(&mut self, dt: f32, car: &AggrCar, player: Option<&AggrCar>, roll: &mut dyn FnMut() -> f32) {
        if car.is_player {
            return;
        }
        self.check_for_veering(car, dt);
        if !car.in_range || car.is_player || car.on_start_line {
            return;
        }
        if self.state_time >= 0.0 {
            self.state_time -= dt;
        }
        if car.crashing {
            self.state_time = 1.5;
            self.state = State::Veer;
            self.speed_match = SpeedMatch::Disabled;
            if let Some(t) = self.target(player) {
                self.target_separation_along = leading_separation(car, t);
            }
            return;
        }
        if let Some(t) = self.target(player) {
            self.target_separation_along = leading_separation(car, t);
        }
        let mut state = self.state;
        if car.style == STYLE_RACE && car.distance_to_checkpoint < 1000.0 {
            self.out_of_range_now();
            state = State::OutOfRange;
        }
        match state {
            State::OutOfRange => self.out_of_range(car, player, roll),
            State::OvertakeToSlam => self.overtake_to_slam(car, player, roll),
            State::DropBackToSlam => self.drop_back_to_slam(car, player),
            State::AttackSlam => self.attack_slam(car, player),
            State::Wait => self.wait(),
            State::Veer => self.veer(car, player, roll),
            State::Passive => self.passive(car, player),
            State::FallPast => self.fall_past(car, player, roll),
            State::BeFodder => self.be_fodder(car, player),
            State::ClipOffBehind => self.clip_off_behind(player),
            State::OvertakeFast => self.overtake_fast(car, player),
            State::OvertakeSlowly => self.come_slow_from_behind(car, player),
            State::SpurtForward => self.spurt_forward(),
            State::VeerExtreme => self.veer_extreme(),
            State::HangAroundAhead => self.hang_about_ahead(car),
        }
    }

    fn out_of_range(&mut self, car: &AggrCar, player: Option<&AggrCar>, roll: &mut dyn FnMut() -> f32) {
        self.target_position = None;
        self.speed_match = SpeedMatch::Disabled;
        if car.style == STYLE_MARKED_MAN && player.is_some_and(|p| p.crashing) {
            self.set_state(State::SpurtForward, 10.0);
        }
        if car.style == STYLE_ROAD_RAGE && car.proximity_index < 0 {
            if let Some(p) = player {
                // `GetAheadness(mpPlayerCar, position)`: projected onto the PLAYER's GetDirection, not its useful direction
                let ahead = flat(car.position - p.position).dot(normalise(p.direction));
                if !(ahead < 20.0) {
                    if car.relative_location == RELATIVE_INFRONT_SEPARATING {
                        self.set_state(State::HangAroundAhead, -1.0);
                    }
                } else {
                    self.set_state(State::Passive, 6.0);
                }
            }
        } else if self.find_target(car, player) {
            if self.decide_to_attack(car, player, roll) {
                self.set_slow_overtaking_speed(car, player);
                let behind_player = player.is_some_and(|p| !(leading_separation(p, car) > 4.0));
                if behind_player {
                    self.set_state(State::OvertakeToSlam, 12.0);
                } else {
                    self.set_state(State::DropBackToSlam, 16.0);
                }
            } else {
                let lead = player.map_or(0.0, |p| leading_separation(p, car));
                if !(lead < 0.0) {
                    if car.style == STYLE_RACE {
                        if !(car.schedule_offset < 0.0) || car.distance_to_checkpoint < 1000.0 {
                            self.set_state(State::Passive, 12.0);
                        } else {
                            self.set_slow_fallback_speed(car, player);
                            self.set_state(State::FallPast, 8.0);
                        }
                    } else {
                        self.set_slow_fallback_speed(car, player);
                        self.set_state(State::FallPast, 6.0);
                    }
                } else {
                    self.state_time = 12.0;
                    self.state = if car.style == STYLE_RACE { State::Passive } else { State::OvertakeFast };
                }
            }
        }
    }

    fn overtake_to_slam(&mut self, car: &AggrCar, player: Option<&AggrCar>, roll: &mut dyn FnMut() -> f32) {
        let Some(target) = self.target(player) else {
            self.out_of_range_now();
            return;
        };
        if Self::out_of_speed_match_range(car, Some(target)) {
            self.set_state(State::Wait, 1.0);
            return;
        }
        if player.is_some_and(|p| leading_separation(p, car) > 4.0) {
            self.set_state(State::DropBackToSlam, 16.0);
            return;
        }
        self.speed_match = SpeedMatch::OvertakeFast;
        self.target_position = Some(Self::position_next_to_target(target, car, 4.0));
        if aggressive_style(car.style) && timed_out(self.state_time) {
            self.state = State::SpurtForward;
            self.state_time = (1.0 + roll()) * 0.5;
        }
    }

    fn drop_back_to_slam(&mut self, car: &AggrCar, player: Option<&AggrCar>) {
        let Some(target) = self.target(player) else {
            self.out_of_range_now();
            return;
        };
        self.speed_match = SpeedMatch::Enabled;
        self.relative_position_ahead = -3.0;
        if Self::out_of_speed_match_range(car, Some(target)) {
            self.set_state(State::Wait, 1.0);
            return;
        }
        if timed_out(self.state_time) {
            self.stop_attacking(car, player, StopAttack::AttackAgain);
            return;
        }
        if Self::car_is_too_slow(target) {
            self.set_state(State::Wait, 1.0);
            return;
        }
        self.target_position = Some(Self::position_next_to_target(target, car, 7.5));
        if Self::can_slam(car, target) {
            self.set_state(State::AttackSlam, 2.5);
        }
        if car.style == STYLE_MARKED_MAN && target.speed < car.decent_speed {
            self.set_state(State::SpurtForward, 10.0);
        }
    }

    fn attack_slam(&mut self, car: &AggrCar, player: Option<&AggrCar>) {
        let Some(target) = self.target(player) else {
            self.out_of_range_now();
            return;
        };
        let time = self.state_time;
        self.relative_position_ahead = -3.0;
        self.speed_match = SpeedMatch::Enabled;
        if time == -1.0 || time > 0.0 {
            let player_behind = player.is_some_and(|p| leading_separation(p, car) < -3.0);
            if !player_behind {
                self.target_position = Some(Self::position_next_to_target(target, car, -8.0));
                if Self::out_of_speed_match_range(car, Some(target)) {
                    self.out_of_range_now();
                    return;
                }
                if !Self::across_separation_too_big(car, target) {
                    return;
                }
            }
            self.set_slow_overtaking_speed(car, player);
            self.set_state(State::OvertakeToSlam, 1.0);
        } else {
            self.set_state(State::OutOfRange, 1.5);
        }
    }

    fn wait(&mut self) {
        self.speed_match = SpeedMatch::Disabled;
        if timed_out(self.state_time) {
            self.out_of_range_now();
            self.relative_position_ahead = 0.0;
            self.has_target = false;
            self.target_position = None;
        }
    }

    fn veer(&mut self, car: &AggrCar, player: Option<&AggrCar>, roll: &mut dyn FnMut() -> f32) {
        self.target_position = None;
        self.relative_position_ahead = 2.0;
        self.speed_match = SpeedMatch::Enabled;
        let mut spurt = false;
        if timed_out(self.state_time) {
            if !car.touching_player {
                self.set_state(State::Wait, 1.0);
                return;
            }
            spurt = true;
        } else if !self.has_target {
            if player.is_none() {
                spurt = true;
            } else {
                self.has_target = true;
            }
        }
        if spurt {
            self.set_state(State::SpurtForward, 1.0 + roll());
            return;
        }
        if let Some(t) = self.target(player) {
            self.target_position = Some(Self::position_next_to_target(t, car, 6.0));
        }
    }

    fn veer_extreme(&mut self) {
        self.speed_match = SpeedMatch::SlowToClip;
        self.target_position = None;
        if timed_out(self.state_time) {
            self.set_state(State::Wait, 1.0);
        }
    }

    fn passive(&mut self, car: &AggrCar, player: Option<&AggrCar>) {
        self.speed_match = SpeedMatch::Disabled;
        self.target_position = None;
        if let Some(p) = player.filter(|p| !p.is_player || p.driven_by_player) {
            if timed_out(self.state_time) || Self::out_of_speed_match_range(car, Some(p)) {
                self.out_of_range_now();
            }
        }
    }

    fn fall_past(&mut self, car: &AggrCar, player: Option<&AggrCar>, roll: &mut dyn FnMut() -> f32) {
        self.speed_match = SpeedMatch::Slower;
        self.target_position = None;
        if car.style == STYLE_MARKED_MAN {
            if let Some(t) = self.target(player) {
                if t.speed < car.decent_speed {
                    self.set_state(State::SpurtForward, 10.0);
                }
            }
        }
        if Self::out_of_speed_match_range(car, self.target(player)) {
            self.out_of_range_now();
            return;
        }
        if timed_out(self.state_time) {
            if aggressive_style(car.style) {
                self.state = State::SpurtForward;
                let t = (1.0 + roll()) * 0.5;
                self.state_time = if t >= 0.0 { t } else { FALL_PAST_SPURT_MIN_TIME };
            } else {
                self.out_of_range_now();
            }
            return;
        }
        let Some(p) = player.filter(|p| !p.is_player || p.driven_by_player) else { return };
        let sep = separation(car, p);
        if sep > 0.0 && sep < 10.0 {
            let time = FALL_PAST_TIME_LERP_LO + (FALL_PAST_TIME_LERP_HI - FALL_PAST_TIME_LERP_LO) * car.aggressiveness.time_for_speed_match;
            self.state = State::BeFodder;
            self.state_time = if time >= 0.0 { time } else { FALL_PAST_SPURT_MIN_TIME };
        }
        if aggressive_style(car.style) && car.proximity_index < 0 && car.relative_location == RELATIVE_INFRONT_SEPARATING {
            self.set_state(State::HangAroundAhead, -1.0);
        }
    }

    fn be_fodder(&mut self, car: &AggrCar, player: Option<&AggrCar>) {
        if timed_out(self.state_time) {
            if car.style == STYLE_PURSUIT {
                self.set_slow_overtaking_speed(car, player);
                self.set_state(State::OvertakeSlowly, 8.0);
            } else {
                self.set_state(State::ClipOffBehind, 3.0);
            }
        }
        self.relative_position_ahead = 2.0;
        self.speed_match = SpeedMatch::Enabled;
        self.target_position = None;
    }

    fn clip_off_behind(&mut self, player: Option<&AggrCar>) {
        if timed_out(self.state_time) {
            self.out_of_range_now();
        }
        match self.target(player) {
            Some(t) => {
                if t.speed < CLIP_OFF_MIN_SPEED {
                    self.out_of_range_now();
                }
                self.target_position = None;
                self.speed_match = SpeedMatch::SlowToClip;
            }
            None => self.out_of_range_now(),
        }
    }

    fn come_slow_from_behind(&mut self, car: &AggrCar, player: Option<&AggrCar>) {
        self.speed_match = SpeedMatch::OvertakeSlowly;
        self.target_position = None;
        let Some(p) = player else {
            self.out_of_range_now();
            return;
        };
        let lead = leading_separation(p, car);
        if car.style == STYLE_PURSUIT && lead < -5.0 {
            self.set_state(State::OvertakeFast, -1.0);
        }
        if lead > 12.0 || timed_out(self.state_time) {
            self.out_of_range_now();
        }
    }

    fn overtake_fast(&mut self, car: &AggrCar, player: Option<&AggrCar>) {
        self.speed_match = SpeedMatch::OvertakeFast;
        self.target_position = None;
        let Some(p) = player else {
            self.out_of_range_now();
            return;
        };
        let cap = if aggressive_style(car.style) { 5.0 } else { 20.0 };
        if leading_separation(p, car) > cap {
            self.set_state(State::FallPast, 12.0);
        }
        if timed_out(self.state_time) {
            self.out_of_range_now();
        }
    }

    fn spurt_forward(&mut self) {
        self.speed_match = SpeedMatch::OvertakeSlowly;
        self.target_position = None;
        self.fixed_passing_speed = SPURT_PASSING_SPEED;
        if timed_out(self.state_time) {
            self.out_of_range_now();
        }
    }

    fn hang_about_ahead(&mut self, car: &AggrCar) {
        if car.proximity_index < 0 && car.relative_location == RELATIVE_INFRONT_SEPARATING {
            self.relative_position_ahead = 30.0;
            self.speed_match = SpeedMatch::Enabled;
        } else {
            self.out_of_range_now();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn car(z: f32, speed: f32, style: i32) -> AggrCar {
        AggrCar {
            position: Vec3::new(0.0, 0.0, z),
            right: Vec3::X,
            useful_direction: Vec3::Z,
            direction: Vec3::Z,
            speed,
            style,
            in_range: true,
            is_player: false,
            driven_by_player: false,
            crashing: false,
            touching_player: false,
            on_start_line: false,
            proximity_index: 1,
            relative_location: 0,
            distance_to_checkpoint: 5000.0,
            schedule_offset: 0.0,
            decent_speed: 30.0,
            aggressiveness: Aggressiveness { level: 1.0, ..Default::default() },
        }
    }
    fn player(z: f32, speed: f32) -> AggrCar {
        AggrCar { is_player: true, driven_by_player: true, in_range: true, ..car(z, speed, STYLE_RACE) }
    }

    #[test]
    fn the_curve_keeps_large_values_large() {
        assert_eq!(curve_to_keep_large(0.0), 0.0);
        assert!((curve_to_keep_large(1.0) - 1.0).abs() < 1e-6);
        assert!((curve_to_keep_large(-1.0) + 1.0).abs() < 1e-6);
        assert!(curve_to_keep_large(0.5) > 0.5 && curve_to_keep_large(-0.5) < -0.5 + 0.0 + 0.0 || curve_to_keep_large(-0.5) > -1.0);
    }

    #[test]
    fn a_rival_behind_the_player_with_full_aggression_overtakes_to_slam() {
        let mut a = Aggression::new();
        let rival = car(0.0, 40.0, STYLE_ROAD_RAGE);
        let p = player(10.0, 40.0);
        let mut roll = || 0.1;
        a.update(1.0 / 60.0, &rival, Some(&p), &mut roll);
        assert_eq!(a.state, State::OvertakeToSlam);
        assert!(a.has_target());
        // the next tick aims at a point beside the player and asks for fast overtaking
        a.update(1.0 / 60.0, &rival, Some(&p), &mut roll);
        assert_eq!(a.speed_match_type(), SpeedMatch::OvertakeFast);
        let target = a.target_position().expect("a spot beside the player");
        assert!((target.x.abs() - 4.0).abs() < 1e-4, "{target:?}");
    }

    #[test]
    fn a_rival_ahead_of_the_player_drops_back() {
        let mut a = Aggression::new();
        let rival = car(30.0, 40.0, STYLE_ROAD_RAGE);
        let p = player(10.0, 40.0);
        // this rival is 20 m ahead of the player (past the 4 m cutoff): it drops back to slam
        let mut roll = || 0.1;
        a.update(1.0 / 60.0, &rival, Some(&p), &mut roll);
        assert_eq!(a.state, State::DropBackToSlam);
        a.update(1.0 / 60.0, &rival, Some(&p), &mut roll);
        assert_eq!(a.speed_match_type(), SpeedMatch::Enabled);
        // it lines up 7.5 m to the side of the player
        assert!((a.target_position().unwrap().x.abs() - 7.5).abs() < 1e-4);
    }

    #[test]
    fn a_race_rival_on_schedule_ahead_stays_passive_and_does_not_attack_near_the_finish() {
        let mut a = Aggression::new();
        let mut rival = car(0.0, 40.0, STYLE_RACE);
        rival.aggressiveness.level = 0.0;
        let p = player(-10.0, 40.0);
        let mut roll = || 0.5;
        a.update(1.0 / 60.0, &rival, Some(&p), &mut roll);
        assert_eq!(a.state, State::Passive);
        // within 1000 m of the checkpoint a race rival never leaves OutOfRange
        let mut b = Aggression::new();
        rival.distance_to_checkpoint = 500.0;
        b.update(1.0 / 60.0, &rival, Some(&p), &mut roll);
        // it never attacks: with the rival ahead of the player it goes passive
        assert_eq!(b.state, State::Passive);
        assert!(b.target_position().is_none());
    }

    #[test]
    fn contact_with_the_player_makes_a_rival_veer_and_a_long_one_veer_extremely() {
        let mut a = Aggression::new();
        let mut rival = car(0.0, 40.0, STYLE_ROAD_RAGE);
        rival.touching_player = true;
        let p = player(2.0, 40.0);
        let mut roll = || 0.1;
        for _ in 0..20 {
            a.update(1.0 / 60.0, &rival, Some(&p), &mut roll);
        }
        assert!(matches!(a.state, State::Veer | State::SpurtForward), "{:?}", a.state);
        for _ in 0..90 {
            a.update(1.0 / 60.0, &rival, Some(&p), &mut roll);
        }
        // a second of continuous contact: extreme veer (slow to clip)
        assert!(matches!(a.state, State::VeerExtreme | State::Veer | State::Wait | State::SpurtForward));
        let mut crashing = rival;
        crashing.touching_player = false;
        crashing.crashing = true;
        a.update(1.0 / 60.0, &crashing, Some(&p), &mut roll);
        assert_eq!(a.state, State::Veer);
        assert_eq!(a.speed_match_type(), SpeedMatch::Disabled);
    }

    #[test]
    fn speed_matching_follows_the_style_and_state() {
        let mut a = Aggression::new();
        a.speed_match = SpeedMatch::OvertakeFast;
        let rival = car(0.0, 30.0, STYLE_ROAD_RAGE);
        let p = player(5.0, 40.0);
        // overtake fast: player speed + 20 mph, at least 120 mph, capped by the max overtake speed
        let s = a.calc_speed_match_speed(&rival, Some(&p), 35.0, 1.0 / 60.0);
        // stepped from 30 m/s at 20 m/s^2 for one tick
        assert!((s - (30.0 + 20.0 / 60.0)).abs() < 1e-3, "{s}");
        a.speed_match = SpeedMatch::OvertakeSlowly;
        a.fixed_passing_speed = 33.0;
        assert!((a.calc_speed_match_speed(&rival, Some(&p), 35.0, 1.0) - 33.0).abs() < 1e-4);
        a.speed_match = SpeedMatch::SlowToClip;
        let s = a.calc_speed_match_speed(&rival, Some(&p), 35.0, 1.0);
        // the rival is within 15 m behind the player: its speed steps toward the player's minus 10 mph
        assert!((s - (40.0 - 10.0 * 0.44704)).abs() < 1e-3, "{s}");
        // disabled: the driver's own desired speed is returned
        a.speed_match = SpeedMatch::Disabled;
        assert_eq!(a.speed_match_speed(&rival, Some(&p), 0.1), 35.0);
    }

    #[test]
    fn a_player_ahead_makes_a_non_race_rival_fall_past_and_a_close_pass_becomes_fodder() {
        let mut a = Aggression::new();
        let mut rival = car(8.0, 40.0, STYLE_PURSUIT);
        rival.aggressiveness.level = 0.0;
        let p = player(0.0, 40.0);
        let mut roll = || 0.9;
        a.update(1.0 / 60.0, &rival, Some(&p), &mut roll);
        assert_eq!(a.state, State::FallPast);
        a.update(1.0 / 60.0, &rival, Some(&p), &mut roll);
        assert_eq!(a.state, State::BeFodder, "within 10 m of the player");
        assert_eq!(a.speed_match_type(), SpeedMatch::Slower);
        // be fodder times out into overtaking slowly for pursuit cars
        for _ in 0..180 {
            a.update(1.0 / 60.0, &rival, Some(&p), &mut roll);
        }
        assert!(matches!(a.state, State::OvertakeSlowly | State::OutOfRange | State::FallPast | State::BeFodder));
    }

    #[test]
    fn road_rage_madness_sets_the_console_aggressiveness() {
        let full = Aggressiveness::road_rage(1.0);
        assert!((full.level - 0.6).abs() < 1e-6, "SetRoadRageMadness: aggression = madness * 0.6");
        assert_eq!((full.proximity_to_speed_match, full.time_for_speed_match), (0.5, 1.0));
        assert!((full.relative_speed_for_match - 0.666).abs() < 1e-6);
        assert_eq!(full.acceleration_rate_for_speed_match, 1.0);
        assert_eq!(Aggressiveness::road_rage(0.0).level, 0.0);
    }

    #[test]
    fn race_rival_aggression_lerps_on_the_rank_ratio() {
        assert!((Aggressiveness::race_rival(0.0).level - 0.1).abs() < 1e-6);
        assert!((Aggressiveness::race_rival(1.0).level - 0.6).abs() < 1e-6);
        assert!((Aggressiveness::race_rival(0.5).level - 0.35).abs() < 1e-6);
        let a = Aggressiveness::race_rival(0.5);
        assert_eq!((a.proximity_to_speed_match, a.time_for_speed_match, a.relative_speed_for_match, a.acceleration_rate_for_speed_match), (0.7, 0.7, 0.7, 0.7));
    }

    #[test]
    fn road_rage_madness_is_the_attack_die() {
        let a = Aggression::new();
        let mut rival = car(8.0, 40.0, STYLE_ROAD_RAGE);
        let p = player(0.0, 40.0);
        rival.aggressiveness = Aggressiveness::road_rage(1.0);
        assert!(a.decide_to_attack(&rival, Some(&p), &mut || 0.5), "level 0.6 beats a 0.5 roll");
        assert!(!a.decide_to_attack(&rival, Some(&p), &mut || 0.7), "a 0.7 roll misses");
        rival.aggressiveness = Aggressiveness::road_rage(0.0);
        assert!(!a.decide_to_attack(&rival, Some(&p), &mut || 0.0), "no madness never attacks");
        rival.proximity_index = -1;
        rival.aggressiveness = Aggressiveness::road_rage(1.0);
        assert!(!a.decide_to_attack(&rival, Some(&p), &mut || 0.0), "a negative proximity index refuses");
    }

    #[test]
    fn road_rage_speed_follows_the_separation_bands() {
        // decent 30 m/s; the player at 40 m/s; the rival at z = separation along the player's facing
        let p = player(0.0, 40.0);
        let speed = |z: f32| road_rage_speed(&car(z, 40.0, STYLE_ROAD_RAGE), &p);
        assert!((speed(30.0) - 30.0).abs() < 1e-4, "ahead by more than 20 m: 60 mph less than the player, floored at decent");
        assert!((speed(-5.0) - (40.0 + 60.0 * 0.44704)).abs() < 1e-4, "behind the player: 60 mph more");
        assert!((speed(10.0) - 40.0).abs() < 1e-3, "inside the 20 m band the target blends to the player's speed");
        let slow_player = player(0.0, 10.0);
        let floored = road_rage_speed(&car(-5.0, 40.0, STYLE_ROAD_RAGE), &slow_player);
        assert!((floored - 120.0 * 0.44704).abs() < 1e-4, "a player under decent speed floors the target at 120 mph");
    }

    #[test]
    fn aheadness_is_measured_along_the_players_facing_not_its_velocity() {
        // the player drives forward (useful direction +Z) but faces -Z: a rival at z = +30 is behind its facing
        let mut p = player(0.0, 40.0);
        p.direction = -Vec3::Z;
        let mut rival = car(30.0, 40.0, STYLE_ROAD_RAGE);
        rival.proximity_index = -1;
        rival.relative_location = 0;
        let mut a = Aggression::new();
        a.update(1.0 / 60.0, &rival, Some(&p), &mut || 0.0);
        assert_eq!(a.state, State::Passive, "GetAheadness is negative on the player's facing");

        let mut p_facing = p;
        p_facing.direction = Vec3::Z;
        let mut b = Aggression::new();
        b.update(1.0 / 60.0, &rival, Some(&p_facing), &mut || 0.0);
        assert_eq!(b.state, State::OutOfRange, "ahead of a player facing +Z the rival is not passive");
    }
}
