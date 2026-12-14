//! `StuntAttackMode` ("Stunt Race", BrnStuntAttackMode.cpp) driving the offline
//! [`StuntScoring`]. Owner: stunt-run track (agent 4).
//!
//! C++ sources:
//! - StuntAttackMode::Start @0x82331E98 (target, time limit, traffic 0.25, boost fill, 1-car grid)
//! - StuntAttackMode::GetIntroDurationSeconds @0x827E2538 (6 s), GetOutroTimeout @0x827E2548 (0)
//! - StuntAttackMode::ShouldFinish @0x823162B8 (idle finish: no input > 4 s and stationary > 3 s
//!   while no combo runs)
//! - ScoringSystem::DetectPlayerStationary @0x82320008 (the two idle timers)
//! - ScoringSystem::HasStuntAttackModeEnded @0x82326708 / HasModeTimeExpired @0x82310B20 (the
//!   time-up end gate, measured 0.99 s past the deadline)
//! - ModeManager::GetPlayersFinishPosition (mode 7 arm, BrnModeManager_Finish.cpp): pass when
//!   `miCurrentScore >= miTargetScore`
//! - ScoringSystem::OnModeStart @0x823382A8: `Activate((s32)mfNeedForGold)`
//!
//! The scorer reads `RaceCarState` fields the host does not publish; this mode derives them from
//! [`Frame::player`] and the tick's runtime events (see `research/events/track4_stunt_run.md`,
//! "Host requirements").
use super::stunt_scoring::{self, ScoreEvent, StuntFrame, StuntScoring};
use crate::io::{FailReason, Frame, Notice, Output, Request};
use crate::mode::{GameMode, ModeContext, ModeHud, ModeKind, Outcome};
use crate::results::Results;
use crate::scoring::ScoringSystem;
use bp_runtime::{Event, TickEvent};
use glam::Vec3;

/// StuntAttackMode::KF_INTRO_TIME_SECONDS (GetIntroDurationSeconds @0x827E2538).
pub const INTRO_SECONDS: f32 = 6.0;
/// GetOutroTimeout @0x827E2548: no outro hold.
pub const OUTRO_SECONDS: f32 = 0.0;
/// Start @0x82331E98, flt_82021138: GameModeParams::mfTrafficDensityScale.
pub const TRAFFIC_DENSITY_SCALE: f32 = 0.25;
/// PreWorldUpdate @0x82344EE0: SetBoostAction amount (flt_82001C98 == 1.0, a full bar).
pub const START_BOOST_FRACTION: f32 = 1.0;
/// HasModeTimeExpired @0x82310B20: the deadline is measured against `time - 0.99`.
pub const TIME_UP_GRACE: f32 = 0.99;
/// ShouldFinish @0x823162B8: flt_820211D4 (no input) / flt_82020F90 (stationary), seconds.
pub const MAX_NO_INPUT_TIME_FOR_MODE_FINISH: f32 = 4.0;
pub const MAX_STATIONARY_TIME_FOR_MODE_FINISH: f32 = 3.0;
/// DetectPlayerStationary @0x82320008: input / speed thresholds (gas, brake, |steer| > 0.1;
/// speed > 2 mph).
const IDLE_INPUT_THRESHOLD: f32 = 0.1;
const IDLE_SPEED_MPH: f32 = 2.0;
const MPS_TO_MPH: f32 = 2.236_936;
const RAD_TO_DEG: f32 = 57.295_78;
/// vehicle_sim::stunts (CheckForHandBreakTurns @0x825E3A38): a handbrake attempt closes after
/// 1 s of stable traction. The host has no traction flag, so the attempt closes 1 s after the
/// handbrake is released. UNCERTAIN: traction approximated by "handbrake released".
const HANDBRAKE_ATTEMPT_CLOSE_SECONDS: f32 = 1.0;

/// Derives the `RaceCarState` inputs the scorer needs from host frames.
#[derive(Debug, Clone, Default)]
struct CarTracker {
    time_in_air: f32,
    /// Body-axis rotation accumulated in the current jump (degrees; x pitch, y spin, z roll).
    rotations: Vec3,
    drifting: bool,
    drift_time: f32,
    time_boosting: f32,
    handbrake_attempting: bool,
    handbrake_bearing: Option<f32>,
    handbrake_angle: f32,
    handbrake_released_for: f32,
    // Per-tick event latches (filled by handle_event, consumed by update).
    crashed_this_tick: bool,
    completed_spin_degrees: f32,
    completed_roll_degrees: f32,
    completed_handbrake_degrees: f32,
}

#[derive(Debug, Default)]
pub struct StuntRunMode {
    /// Progression rank for this mode (`GetProgressionRankForGameMode(E_MODE_STUNT_ATTACK)`).
    /// The host has no rank ladder yet, so this is 0 unless set before start.
    pub rank: u8,
    /// `(wins for this rank, wins for the next, player's stunt wins)` for the target
    /// interpolation of GetStuntRunScoreTarget, when the host knows them.
    pub rank_ladder: Option<(f32, f32, f32)>,
    pub scorer: StuntScoring,
    time_limit: f32,
    car: CarTracker,
    no_input_time: f32,
    stationary_time: f32,
    wrecks: u32,
    outcome: Option<Outcome>,
    decided: bool,
}

impl StuntRunMode {
    pub fn time_limit(&self) -> f32 {
        self.time_limit
    }

    fn verdict(&self) -> Outcome {
        if self.scorer.current_score >= self.scorer.target_score {
            Outcome::Success { rank: 0 }
        } else {
            Outcome::Fail(FailReason::TargetNotReached)
        }
    }

    /// Build this tick's scorer input.
    fn stunt_frame(&mut self, frame: &Frame) -> StuntFrame {
        let p = &frame.player;
        let dt = frame.dt;
        let car = &mut self.car;
        let in_air = p.wheels_on_ground == 0 && !p.crashing;
        if in_air {
            car.time_in_air += dt;
            car.rotations += (p.rotation.conjugate() * p.angular_velocity) * dt * RAD_TO_DEG;
        } else {
            car.time_in_air = 0.0;
            car.rotations = Vec3::ZERO;
        }
        // The physics completion (vehicle_sim::stunts) arrives on the landing tick; fold it in
        // as that frame's rotation so a host without angular velocity still rates spins/rolls.
        // StuntModeScoring keeps the per-lane maximum, so this cannot double count.
        let mut rotations = car.rotations;
        rotations.y = rotations.y.abs().max(car.completed_spin_degrees);
        rotations.z = rotations.z.abs().max(car.completed_roll_degrees);
        if car.drifting {
            car.drift_time += dt;
        } else {
            car.drift_time = 0.0;
        }
        // VehiclePhysics only accumulates mfTimeBoosting with the rear wheels down.
        if p.boosting && !in_air {
            car.time_boosting += dt;
        } else {
            car.time_boosting = 0.0;
        }
        // Handbrake turn in progress (bearing integrated from the handbrake press).
        let forward = p.forward();
        if frame.controls.handbrake && !car.handbrake_attempting {
            car.handbrake_attempting = true;
            car.handbrake_bearing = None;
            car.handbrake_angle = 0.0;
        }
        if car.handbrake_attempting {
            let bearing = forward.z.atan2(forward.x);
            if let Some(last) = car.handbrake_bearing {
                let mut d = bearing - last;
                if d > std::f32::consts::PI {
                    d -= std::f32::consts::TAU;
                } else if d < -std::f32::consts::PI {
                    d += std::f32::consts::TAU;
                }
                car.handbrake_angle += d * RAD_TO_DEG;
            }
            car.handbrake_bearing = Some(bearing);
            if frame.controls.handbrake {
                car.handbrake_released_for = 0.0;
            } else {
                car.handbrake_released_for += dt;
                if car.handbrake_released_for >= HANDBRAKE_ATTEMPT_CLOSE_SECONDS {
                    car.handbrake_attempting = false;
                    car.handbrake_angle = 0.0;
                }
            }
        }
        let handbrake = car.handbrake_angle.abs().max(car.completed_handbrake_degrees);
        let speed_mph = p.forward_speed() * MPS_TO_MPH;
        let sf = StuntFrame {
            dt,
            player_active: true,
            crashing: p.crashing || car.crashed_this_tick,
            fatally_crashing: p.wrecked,
            in_air,
            time_in_air: car.time_in_air,
            in_air_rotations: rotations,
            velocity: p.velocity,
            direction: forward,
            position: p.position,
            drift_time: car.drift_time,
            boosting: p.boosting,
            time_boosting: car.time_boosting,
            chain_completed: None,
            // UNCERTAIN: IsPlayerInReverseGear approximated by "brake held while rolling back".
            reverse_gear: frame.controls.brake > 0.0 && speed_mph < 0.0,
            speed_mph,
            handbrake_turn_angle: handbrake,
        };
        car.crashed_this_tick = false;
        car.completed_spin_degrees = 0.0;
        car.completed_roll_degrees = 0.0;
        car.completed_handbrake_degrees = 0.0;
        sf
    }

    /// DetectPlayerStationary @0x82320008 + StuntAttackMode::ShouldFinish @0x823162B8.
    fn idle_finish(&mut self, frame: &Frame, sf: &StuntFrame) -> bool {
        self.no_input_time += frame.dt;
        self.stationary_time += frame.dt;
        let c = &frame.controls;
        if sf.crashing || sf.time_in_air > 0.0 || sf.time_boosting > 0.0 || c.brake > IDLE_INPUT_THRESHOLD || c.accelerate > IDLE_INPUT_THRESHOLD {
            self.no_input_time = 0.0;
            self.stationary_time = 0.0;
        }
        if sf.speed_mph > IDLE_SPEED_MPH {
            self.stationary_time = 0.0;
        }
        if c.steer.abs() > IDLE_INPUT_THRESHOLD {
            self.no_input_time = 0.0;
        }
        if self.scorer.combo_in_progress {
            self.no_input_time = 0.0;
            self.stationary_time = 0.0;
            return false;
        }
        self.no_input_time > MAX_NO_INPUT_TIME_FOR_MODE_FINISH && self.stationary_time > MAX_STATIONARY_TIME_FOR_MODE_FINISH
    }
}

fn notices(events: Vec<ScoreEvent>, out: &mut Output) {
    for e in events {
        match e {
            ScoreEvent::Stunt { kind, points, multiplier, .. } => out.notice(Notice::StuntScored { kind, points, multiplier }),
            ScoreEvent::ComboEnded { points, .. } => out.notice(Notice::ComboEnded { points, banked: points > 0 }),
        }
    }
}

impl GameMode for StuntRunMode {
    fn kind(&self) -> ModeKind {
        ModeKind::StuntRun
    }
    fn start(&mut self, ctx: &ModeContext, scoring: &mut ScoringSystem, out: &mut Output) {
        scoring.add_racer(ctx.setup.player.entity, true, ctx.setup.player.position);
        let rank = self.rank as usize;
        let (target, limit) = match ctx.setup.event.as_ref() {
            Some(e) => (
                stunt_scoring::stunt_run_score_target(&e.rank_scores, rank, self.rank_ladder),
                stunt_scoring::stunt_run_time_limit(&e.rank_times, rank),
            ),
            None => (0, stunt_scoring::DEFAULT_STUNT_TIME_LIMIT_SECONDS),
        };
        self.time_limit = limit;
        self.car = CarTracker::default();
        self.no_input_time = 0.0;
        self.stationary_time = 0.0;
        self.wrecks = 0;
        self.outcome = None;
        self.decided = false;
        // ScoringSystem::OnModeStart: ClearData then Activate((s32)mfNeedForGold).
        self.scorer = StuntScoring::default();
        self.scorer.activate(target);
        // SetStartingGrid(params, rivals + 1 == 1 car); KU_FLAG_REMOVE_RIVALS_FROM_WORLD.
        if let Some((position, forward)) = ctx.setup.start.as_ref().and_then(|s| s.grid.first().copied()) {
            out.request(Request::PlacePlayer { position, forward });
        }
        out.request(Request::RemoveOpponents);
        out.request(Request::SetTrafficDensity(TRAFFIC_DENSITY_SCALE));
        out.request(Request::SetBoostFraction(START_BOOST_FRACTION));
    }
    fn intro_seconds(&self) -> f32 {
        INTRO_SECONDS
    }
    fn on_go(&mut self, _ctx: &ModeContext, scoring: &mut ScoringSystem, _out: &mut Output) {
        // UpdateCurrentMode timer-start arm: SetTimeLimitSeconds(mfModeTimeLimit) for mode 7.
        scoring.time_left = Some(self.time_limit);
    }
    fn handle_event(&mut self, _ctx: &ModeContext, event: &TickEvent, frame: &Frame, _scoring: &mut ScoringSystem, _out: &mut Output) {
        let player = frame.player.entity;
        match &event.event {
            Event::Interaction(bp_runtime::interactions::InteractionEvent::Collectible {key,kind,..}) => {
                use bp_runtime::interactions::CollectibleKind;
                use super::stunt_scoring::StuntElement;
                let element=match kind {CollectibleKind::Jump=>StuntElement::SuperJump,CollectibleKind::Smash=>StuntElement::Smash,CollectibleKind::Billboard=>StuntElement::Billboard};
                self.scorer.deal_with_stunt(element,*key);
            }
            Event::CompletedStunt(s) => {
                if s.mask & 2 != 0 {
                    self.car.completed_spin_degrees = s.air_spin_angle.abs() * RAD_TO_DEG;
                }
                if s.mask & 1 != 0 {
                    self.car.completed_roll_degrees = s.barrel_rolls.max(0) as f32 * 360.0;
                }
                if s.mask & 4 != 0 {
                    self.car.completed_handbrake_degrees = s.handbrake_turn_angle.abs();
                }
            }
            Event::DrivingBoostStateChanged(state) => self.car.drifting = state.drifting,
            Event::VehicleCrash { entity, .. } | Event::CarCrashed { entity, .. } if entity.same_entity(player) => {
                self.car.crashed_this_tick = true;
            }
            Event::VehicleWrecked { entity } if entity.same_entity(player) => {
                self.car.crashed_this_tick = true;
                self.wrecks += 1;
            }
            _ => {}
        }
    }
    fn update(&mut self, _ctx: &ModeContext, frame: &Frame, scoring: &mut ScoringSystem, out: &mut Output) {
        let sf = self.stunt_frame(frame);
        let events = self.scorer.update(&sf);
        notices(events, out);
        scoring.score = self.scorer.current_score.max(0) as u64;
        if let Some(r) = scoring.player_mut() {
            r.wrecks = self.wrecks;
        }
        if self.decided {
            return;
        }
        let time_up = scoring.elapsed >= self.time_limit + TIME_UP_GRACE;
        if self.scorer.has_stunt_mode_ended(time_up) || self.idle_finish(frame, &sf) {
            self.decided = true;
            self.outcome = Some(self.verdict());
        }
    }
    fn should_finish(&mut self, _ctx: &ModeContext, _scoring: &ScoringSystem) -> Option<Outcome> {
        self.outcome.take()
    }
    fn outro_seconds(&self) -> f32 {
        OUTRO_SECONDS
    }
    fn results(&self, ctx: &ModeContext, scoring: &ScoringSystem, outcome: Outcome) -> Results {
        let mut r = Results::new(ModeKind::StuntRun, outcome);
        r.junction_id = ctx.setup.event.as_ref().map(|e| e.junction_id);
        r.score = Some(self.scorer.current_score.max(0) as u64);
        // ShowModeResults finish-time field: min(finish time, mfModeTimeLimit).
        r.time = Some(scoring.elapsed.min(self.time_limit));
        r.wrecks = self.wrecks;
        r
    }
    fn hud(&self, _scoring: &ScoringSystem) -> ModeHud {
        ModeHud {
            score: Some(self.scorer.current_score.max(0) as u64),
            target_score: Some(self.scorer.target_score.max(0) as u64),
            multiplier: Some(self.scorer.combo_multiplier.max(0) as u32),
            combo_points: Some(self.scorer.combo_score_int().max(0) as u64),
            combo_seconds_left: self.scorer.combo_seconds_left(),
            label: Some("Stunt Run"),
            ..ModeHud::default()
        }
    }
    fn cleanup(&mut self, _out: &mut Output) {
        // Nothing was spawned; drop all run state so free drive starts clean.
        self.scorer = StuntScoring::default();
        self.car = CarTracker::default();
        self.outcome = None;
        self.decided = false;
    }
}
