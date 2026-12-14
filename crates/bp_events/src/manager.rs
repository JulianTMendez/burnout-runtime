//! `BrnGameState::ModeManager` + the GameModeState machine (BrnModeManager*.cpp,
//! GameModeStates/). Owns the active mode and drives
//! free drive -> setup -> intro -> countdown -> in progress -> outro -> results -> quit -> free drive.
//!
//! Every transition goes through [`EventManager::enter`], so each phase's entry work (and the
//! finish / fail notices) happens exactly once per run.
//!
//! The console state machine (`GameMode::SendEvent` @0x8232FDA0) maps onto the phases:
//! - `E_GME_RESTART` -> INTRO (Initialise, and ExitCurrentMode's reset) -- [`EventManager::begin`]
//! - INTRO + NEXT / USER_ACCEPT -> COUNTDOWN (IntroState::Update @0x823164A0, or the offline
//!   GUI's FinishOfflineModeIntro @0x823119B0); here: `intro_seconds()` elapsed or `accept`.
//! - COUNTDOWN + NEXT -> IN_PROGRESS (CountdownState::Update @0x82316518: time <= 0 AND
//!   `ShouldCountdownEnd`).
//! - IN_PROGRESS + NEXT -> OUTRO (FinishCurrentMode @0x8234B978) -- [`EventManager::conclude`].
//! - OUTRO + NEXT -> RESULTS (OutroState::Update @0x82316650 after `GetOutroTimeout`).
//! - RESULTS + USER_ACCEPT -> QUIT (ResultsAccept @0x82311858, sent when the results GUI has
//!   finished its pages) -> ExitCurrentMode @0x8234FFE0 -- [`EventManager::quit`].
//! - `E_GME_ABORT` -> QUIT from anywhere (UserCancelCurrentMode): no results, no progression.
use crate::catalog::{Catalog, EventStart};
use crate::io::{FailReason, Frame, Notice, Output, Request};
use crate::modes::showtime::RoadRuleProgression;
use crate::mode::{self, GameMode, ModeContext, ModeHud, ModeKind, ModeSetup, Outcome};
use crate::results::{Progression, Results};
use crate::road_rules::RoadRules;
use crate::scoring::ScoringSystem;
use crate::triggers::{EventTriggers, TriggerState};
use std::sync::Arc;

/// `EGameModeState` plus the host's free-drive state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Phase {
    FreeDrive,
    Intro,
    Countdown,
    InProgress,
    Outro,
    Results,
}

/// KF_TIME_UP_OUTRO_SECONDS (BrnModeManager_UpdateMode.cpp, UpdateCurrentMode @0x82350EC8): how
/// long a mode that opts in ([`GameMode::time_up_outro_seconds`]) stays in progress after its
/// clock expires before it finishes timed out.
pub const TIME_UP_OUTRO_SECONDS: f32 = 3.0;

// The offline results screen (BrnOfflineInstantResults.cpp) is GUI-timed: its substates dwell
// for ResetStateTimer @0x824B38C0's values, then TriggerExitResults @0x824D58A8 -> game event 26
// -> ResultsAccept (E_GME_USER_ACCEPT). The manager reproduces the default page run
// (RESULTS -> TAKE_PHOTO -> LEAVING); rank-up / car-unlock pages are not modelled.
/// E_ACTIVE_SUBSTATE_EVENT_RESULTS dwell.
pub const RESULTS_PAGE_SECONDS: f32 = 4.5;
/// UpdateEventResults @0x824BE228: +4.0 on a win that counts towards progression (licence).
pub const RESULTS_WIN_BONUS_SECONDS: f32 = 4.0;
/// E_ACTIVE_SUBSTATE_EVENT_TAKE_PHOTO dwell.
pub const RESULTS_PHOTO_SECONDS: f32 = 2.0;
/// E_ACTIVE_SUBSTATE_EVENT_LEAVING dwell on a win / a loss.
pub const RESULTS_LEAVING_WIN_SECONDS: f32 = 0.5;
pub const RESULTS_LEAVING_LOSS_SECONDS: f32 = 1.5;

/// How long the results screen stays up for `r` before it accepts itself.
/// UNCERTAIN: Showtime uses a different GUI state (BrnShowtimeInstantResults.cpp) whose dwell
/// times were not traced; the offline run is used for every mode.
pub fn results_duration(r: &Results) -> f32 {
    let won = r.won();
    let bonus = if won && r.counts_towards_progression { RESULTS_WIN_BONUS_SECONDS } else { 0.0 };
    let leaving = if won { RESULTS_LEAVING_WIN_SECONDS } else { RESULTS_LEAVING_LOSS_SECONDS };
    RESULTS_PAGE_SECONDS + bonus + RESULTS_PHOTO_SECONDS + leaving
}

/// Continuous HUD state for the host.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct EventHud {
    pub phase: Option<Phase>,
    pub mode: Option<ModeKind>,
    pub countdown: Option<u8>,
    pub elapsed: f32,
    pub time_left: Option<f32>,
    pub mode_hud: ModeHud,
    pub results: Option<Results>,
    /// The event start the player is standing in (free drive).
    pub available: Option<u32>,
    /// In the time-up outro (`mbIsInTimeUpOutro`): the clock ran out, finish pending.
    pub time_up: bool,
    /// Seconds before the results screen accepts itself.
    pub results_seconds_left: Option<f32>,
}

/// Builds a fresh mode object (used again on restart).
pub type ModeFactory = Arc<dyn Fn() -> Box<dyn GameMode>>;

struct Active {
    mode: Box<dyn GameMode>,
    factory: Option<ModeFactory>,
    setup: ModeSetup,
    outcome: Option<Outcome>,
    /// `mfTimeUpStateTimer` while `mbIsInTimeUpOutro`.
    time_up_timer: Option<f32>,
    /// ShowModeResults ran (progression recorded) for this run.
    results_shown: bool,
    /// The free-drive road when the event began (Road Rules hand-off for Showtime).
    road_at_start: Option<u16>,
}

pub struct EventManager {
    catalog: Arc<Catalog>,
    phase: Phase,
    phase_time: f32,
    active: Option<Active>,
    scoring: ScoringSystem,
    triggers: EventTriggers,
    pub road_rules: RoadRules,
    pub progression: Progression,
    last_results: Option<Results>,
    countdown_shown: Option<u8>,
    pending_restart: bool,
    results_duration: f32,
    /// Free-drive Showtime start gate (GameStateModule::DetectModeStarts).
    pub showtime_gate: crate::modes::showtime::ShowtimeStartGate,
}

impl EventManager {
    pub fn new(catalog: Arc<Catalog>) -> Self {
        Self {
            catalog,
            phase: Phase::FreeDrive,
            phase_time: 0.0,
            active: None,
            scoring: ScoringSystem::default(),
            triggers: EventTriggers::default(),
            road_rules: RoadRules::default(),
            progression: Progression::default(),
            last_results: None,
            countdown_shown: None,
            pending_restart: false,
            results_duration: 0.0,
            showtime_gate: Default::default(),
        }
    }
    pub fn catalog(&self) -> &Catalog {
        &self.catalog
    }
    pub fn phase(&self) -> Phase {
        self.phase
    }
    /// Seconds spent in the current phase.
    pub fn phase_time(&self) -> f32 {
        self.phase_time
    }
    pub fn active_mode(&self) -> Option<ModeKind> {
        self.active.as_ref().map(|a| a.mode.kind())
    }
    pub fn scoring(&self) -> &ScoringSystem {
        &self.scoring
    }
    pub fn last_results(&self) -> Option<&Results> {
        self.last_results.as_ref()
    }
    /// The setup of the running event, if any.
    pub fn active_setup(&self) -> Option<&ModeSetup> {
        self.active.as_ref().map(|a| &a.setup)
    }

    /// Start the event at `junction_id` (world trigger or debug command). Only from free drive.
    pub fn start_event(&mut self, junction_id: u32, frame: &Frame, out: &mut Output) -> Result<(), String> {
        if self.phase != Phase::FreeDrive {
            return Err("an event is already running".into());
        }
        let event = self.catalog.event_for_junction(junction_id).cloned().ok_or_else(|| format!("no event for junction {junction_id}"))?;
        let start = self.catalog.start_for_junction(junction_id).cloned();
        let kind = ModeKind::for_event(event.mode);
        if !crate::modes::burning_route::eligible(&event, frame.player_vehicle) {
            out.notice(Notice::EventRequiresCar { junction_id, car: event.special_car });
            return Err("burning route needs its own car".into());
        }
        let destination = choose_destination(start.as_ref(), &event);
        let setup = ModeSetup { event: Some(event), start, destination, player: frame.player, player_vehicle: frame.player_vehicle };
        self.begin(kind, None, setup, out)
    }
    /// Start a mode with no event behind it (Showtime from free drive).
    pub fn start_freeform(&mut self, kind: ModeKind, frame: &Frame, out: &mut Output) -> Result<(), String> {
        if self.phase != Phase::FreeDrive {
            return Err("an event is already running".into());
        }
        let setup = ModeSetup { event: None, start: None, destination: None, player: frame.player, player_vehicle: frame.player_vehicle };
        self.begin(kind, None, setup, out)
    }
    /// Start a host- or test-supplied mode object with an explicit setup. `factory` is called
    /// now and again on every restart.
    pub fn start_custom(&mut self, factory: ModeFactory, setup: ModeSetup, out: &mut Output) -> Result<(), String> {
        if self.phase != Phase::FreeDrive {
            return Err("an event is already running".into());
        }
        let kind = factory().kind();
        self.begin(kind, Some(factory), setup, out)
    }
    /// Abort the running event (`UserCancelCurrentMode` -> E_GME_ABORT -> QuitState): straight
    /// to cleanup. The console posts no results and records no progression for a cancel; a
    /// `Failed(Abandoned)` notice is emitted for presentation only (not after a conclusion).
    pub fn abort(&mut self, out: &mut Output) {
        if let Some(a) = self.active.as_mut() {
            if a.outcome.is_none() {
                a.outcome = Some(Outcome::Fail(FailReason::Abandoned));
                out.notice(Notice::Failed(FailReason::Abandoned));
            }
            self.quit(out);
        }
    }
    /// Restart the running (or just finished) event from the grid (the results screen's
    /// $GENERAL_OPTION_RETRY / E_GME_RESTART): tear down, then start the same setup again.
    /// A restart in progress records no results; from the results screen they were already
    /// recorded.
    pub fn restart(&mut self, out: &mut Output) {
        if self.active.is_some() {
            self.pending_restart = true;
            self.quit(out);
        }
    }

    fn begin(&mut self, kind: ModeKind, factory: Option<ModeFactory>, setup: ModeSetup, out: &mut Output) -> Result<(), String> {
        let mode = match &factory {
            Some(f) => f(),
            None if kind == ModeKind::MarkedMan => Box::new(crate::modes::marked_man::MarkedManMode::with_profile(
                crate::modes::marked_man::MarkedManProfile { rank_wins: self.progression.rank_wins_for(ModeKind::MarkedMan), ..Default::default() },
            )),
            None if kind == ModeKind::RoadRage => Box::new(crate::modes::road_rage::RoadRageMode::with_profile(
                crate::modes::road_rage::RoadRageProfile {
                    rank_wins: self.progression.rank_wins_for(ModeKind::RoadRage),
                    ..Default::default()
                },
            )),
            None => mode::create(kind).ok_or_else(|| format!("{kind:?} is not implemented"))?,
        };
        let road_at_start = self.road_rules.current_road;
        self.road_rules.interrupt();
        self.triggers.reset();
        // ScoringSystem::ClearData (SendModeStopMessages / OnModeStart): clean board per run.
        self.scoring.reset();
        self.last_results = None;
        self.countdown_shown = None;
        let junction_id = setup.event.as_ref().map(|e| e.junction_id).unwrap_or(0);
        self.active = Some(Active { mode, factory, setup, outcome: None, time_up_timer: None, results_shown: false, road_at_start });
        out.notice(Notice::EventStarting { junction_id, mode: kind });
        out.request(Request::SetRuntimeMode(kind.runtime_mode()));
        // Baseline only: each mode's Start sets its own GameModeParams traffic scale (race =
        // event density * rank density, stunt 0.25, ...) and may override this request.
        if let Some(e) = self.active.as_ref().and_then(|a| a.setup.event.as_ref()) {
            out.request(Request::SetTrafficDensity(e.traffic_density));
        }
        let catalog = self.catalog.clone();
        let a = self.active.as_mut().unwrap();
        let ctx = ModeContext { catalog: &catalog, setup: &a.setup };
        a.mode.start(&ctx, &mut self.scoring, out);
        // An untimed intro (has_timed_intro false) belongs to the host's presentation: go straight
        // to the countdown (coordinator ruling; restart takes the same path).
        // IntroState::OnEnter @0x823163C8: mbUseCountdown = online || OFFLINE_SHOWTIME, so Showtime's
        // intro is always timed by the game itself.
        let timed = a.mode.has_timed_intro() || a.mode.kind() == ModeKind::Showtime;
        let next = if timed && a.mode.intro_seconds() > 0.0 {
            Phase::Intro
        } else if a.mode.countdown_seconds().is_some() {
            Phase::Countdown
        } else {
            Phase::InProgress
        };
        self.enter(next, out);
        Ok(())
    }

    fn enter(&mut self, phase: Phase, out: &mut Output) {
        self.phase = phase;
        self.phase_time = 0.0;
        match phase {
            Phase::Intro => {
                out.request(Request::FreezeControls(true));
                if self.active_mode() != Some(ModeKind::Showtime) {
                    out.request(Request::Camera(crate::io::CameraHint::RaceIntro));
                }
            }
            Phase::Countdown => {
                out.request(Request::FreezeControls(true));
                out.request(Request::Camera(crate::io::CameraHint::Chase));
                self.countdown_shown = None;
            }
            Phase::InProgress => {
                // InProgressState::OnEnter @0x82316600 -> timer-start latch: StartModeTimer,
                // StartPlayingMode (pad back to the player), per-mode time limit (the modes set
                // it in on_go).
                out.request(Request::FreezeControls(false));
                out.request(Request::Camera(crate::io::CameraHint::Chase));
                out.notice(Notice::Go);
                self.scoring.elapsed = 0.0;
                self.scoring.reset_idle_timers();
                let catalog = self.catalog.clone();
                if let Some(a) = self.active.as_mut() {
                    let ctx = ModeContext { catalog: &catalog, setup: &a.setup };
                    a.mode.on_go(&ctx, &mut self.scoring, out);
                }
            }
            Phase::Outro => {}
            Phase::Results => {
                // ResultsState::OnEnter @0x82316690 -> ShowModeResults @0x823436D0: the
                // progression payoff, once per run.
                out.request(Request::FreezeControls(true));
                out.request(Request::Camera(crate::io::CameraHint::Results));
                if let Some(a) = self.active.as_mut() {
                    if !a.results_shown {
                        a.results_shown = true;
                        if let Some(r) = self.last_results.as_mut() {
                            self.progression.record(r);
                        }
                    }
                }
                self.results_duration = self.last_results.as_ref().map_or(0.0, results_duration);
            }
            Phase::FreeDrive => {}
        }
    }

    /// Finish the run once (FinishCurrentMode @0x8234B978): results, attempt streak, notices,
    /// then OUTRO. Progression is recorded on entering RESULTS (ShowModeResults).
    fn conclude(&mut self, outcome: Outcome, timed_out: bool, out: &mut Output) {
        let catalog = self.catalog.clone();
        let Some(a) = self.active.as_mut() else { return };
        if a.outcome.is_some() {
            return;
        }
        a.outcome = Some(outcome);
        a.time_up_timer = None;
        let ctx = ModeContext { catalog: &catalog, setup: &a.setup };
        let mut results = a.mode.results(&ctx, &self.scoring, outcome);
        results.outcome = outcome;
        if results.junction_id.is_none() {
            results.junction_id = a.setup.event.as_ref().map(|e| e.junction_id);
        }
        results.finalize(timed_out);
        results.first_win = results.junction_id.is_some_and(|j| !self.progression.has_won(j));
        self.progression.note_attempt(results.mode, results.attempt_succeeded);
        if let Outcome::Fail(reason) = outcome {
            out.notice(Notice::Failed(reason));
        }
        out.notice(Notice::Finished(results.clone()));
        self.last_results = Some(results);
        self.enter(Phase::Outro, out);
    }

    /// `ShouldExit` -> ExitCurrentMode(timedOut): no results; counts as an unsuccessful attempt
    /// (ModeManager::PreWorldUpdate @0x823537B8 arm).
    fn exit_idle(&mut self, out: &mut Output) {
        let Some(a) = self.active.as_mut() else { return };
        let kind = a.mode.kind();
        a.outcome = Some(Outcome::Fail(FailReason::Abandoned));
        self.progression.note_attempt(kind, false);
        out.notice(Notice::Failed(FailReason::Abandoned));
        self.quit(out);
    }

    /// Tear the event down and return to free drive (QuitState -> ExitCurrentMode @0x8234FFE0 ->
    /// SendModeStopMessages @0x8234BEC0 -> E_ACTION_STOP_MODE): traffic back to the free-roam
    /// regime (TrafficEntityModule::HandleStopModeAction -> ResetEventData), rivals removed and
    /// boost modifiers reset (RaceCarEntityModule::HandleStopModeAction), player out of the
    /// mode, scoring cleared (ClearData).
    fn quit(&mut self, out: &mut Output) {
        if let Some(mut a) = self.active.take() {
            a.mode.cleanup(out);
            if a.mode.kind() == ModeKind::Showtime {
                self.showtime_gate.ended();
                let score = self.last_results.as_ref().and_then(|r| r.score).unwrap_or(0);
                self.road_rules.showtime_finished(a.road_at_start, score, out);
            }
            out.request(Request::FreezeControls(false));
            out.request(Request::RemoveOpponents);
            out.request(Request::SetRuntimeMode(bp_runtime::GameMode::None));
            // UNCERTAIN: ResetEventData returns traffic to the free-roam density; 1.0 is the
            // neutral scale (the rank-based free-roam scale is posted separately by
            // E_ACTION_SET_TRAFFIC_SCALE_BASED_ON_RANK).
            out.request(Request::SetTrafficDensity(1.0));
            out.request(Request::Camera(crate::io::CameraHint::Chase));
            if std::mem::take(&mut self.pending_restart) {
                self.scoring.reset();
                self.phase = Phase::FreeDrive;
                let kind = a.mode.kind();
                if self.begin(kind, a.factory.clone(), a.setup, out).is_err() {
                    self.finish_quit(out);
                }
                return;
            }
        }
        self.finish_quit(out);
    }
    fn finish_quit(&mut self, out: &mut Output) {
        self.active = None;
        self.scoring.reset();
        self.triggers.reset();
        self.countdown_shown = None;
        self.pending_restart = false;
        self.phase = Phase::FreeDrive;
        self.phase_time = 0.0;
        out.notice(Notice::ReturnedToFreeDrive);
    }

    /// One fixed tick.
    pub fn update(&mut self, frame: &Frame) -> Output {
        let mut out = Output::default();
        self.phase_time += frame.dt;
        let catalog = self.catalog.clone();
        match self.phase {
            Phase::FreeDrive => {
                self.road_rules.update(&catalog, frame, &mut out);
                match self.triggers.update(&catalog, frame) {
                    TriggerState::Inside { start, entered: true } => {
                        let s: &EventStart = &catalog.starts[start];
                        if let Some(e) = catalog.event_for_junction(s.event_junction_id) {
                            out.notice(Notice::EventAvailable { junction_id: s.event_junction_id, mode: e.mode });
                        }
                    }
                    TriggerState::Left => out.notice(Notice::EventUnavailable),
                    TriggerState::Start { start } => {
                        let id = catalog.starts[start].event_junction_id;
                        let _ = self.start_event(id, frame, &mut out);
                    }
                    _ => {}
                }
                // ProgressionManager::AreRoadRulesAvailable inputs: medals from the start, and
                // the number of roads whose personal best beats par (crash / time).
                let ruled = |showtime: bool| {
                    self.road_rules.records.iter().filter(|r| self.road_rules.is_ruled(&catalog, r.road, showtime)).count() as u32
                };
                let road_rule_progression = RoadRuleProgression {
                    medals_from_the_start: self.progression.medals,
                    par_crash_roads_ruled: ruled(true),
                    par_time_roads_ruled: ruled(false),
                };
                let gate = self.showtime_gate.update(
                    frame.dt,
                    frame.controls.showtime,
                    self.phase == Phase::FreeDrive,
                    road_rule_progression,
                );
                if gate && self.phase == Phase::FreeDrive {
                    let _ = self.start_freeform(ModeKind::Showtime, frame, &mut out);
                }
            }
            Phase::Intro => {
                if frame.controls.cancel {
                    self.abort(&mut out);
                    return out;
                }
                let (done, countdown) = self
                    .active
                    .as_ref()
                    .map_or((true, None), |a| (self.phase_time >= a.mode.intro_seconds(), a.mode.countdown_seconds()));
                if done || frame.controls.accept {
                    self.enter(if countdown.is_some() { Phase::Countdown } else { Phase::InProgress }, &mut out);
                }
            }
            Phase::Countdown => {
                if frame.controls.cancel {
                    self.abort(&mut out);
                    return out;
                }
                let (len, may_end) = self
                    .active
                    .as_ref()
                    .map_or((0.0, true), |a| (a.mode.countdown_seconds().unwrap_or(0.0), a.mode.should_countdown_end(&self.scoring)));
                let left = len - self.phase_time;
                if left <= 0.0 && may_end {
                    self.enter(Phase::InProgress, &mut out);
                } else {
                    // CountdownState::Update: ceil(remaining), pushed only when it changes.
                    let digit = left.ceil().max(0.0) as u8;
                    if digit > 0 && self.countdown_shown != Some(digit) {
                        self.countdown_shown = Some(digit);
                        out.notice(Notice::Countdown(digit));
                    }
                }
            }
            Phase::InProgress => {
                if frame.controls.cancel {
                    self.abort(&mut out);
                    return out;
                }
                if frame.controls.restart {
                    self.restart(&mut out);
                    return out;
                }
                self.scoring.tick_timer(frame.dt);
                self.scoring.detect_player_stationary(&frame.player, &frame.controls, frame.dt);
                self.scoring.update_rivals_visible(&frame.player, frame.opponents);
                let a = self.active.as_mut().unwrap();
                let ctx = ModeContext { catalog: &catalog, setup: &a.setup };
                for ev in frame.events {
                    a.mode.handle_event(&ctx, ev, frame, &mut self.scoring, &mut out);
                }
                a.mode.update(&ctx, frame, &mut self.scoring, &mut out);
                if let Some(outcome) = a.mode.should_finish(&ctx, &self.scoring) {
                    self.conclude(outcome, false, &mut out);
                    return out;
                }
                // The time-up outro (UpdateCurrentMode arm 14), for modes that opt in.
                if let Some(hold) = a.mode.time_up_outro_seconds() {
                    match a.time_up_timer.as_mut() {
                        None if self.scoring.time_expired() => a.time_up_timer = Some(hold),
                        Some(t) => {
                            *t -= frame.dt;
                            if *t < 0.0 {
                                let outcome = a.mode.time_up_outcome(&self.scoring);
                                self.conclude(outcome, true, &mut out);
                                return out;
                            }
                        }
                        None => {}
                    }
                }
                if a.mode.should_exit(&self.scoring) {
                    self.exit_idle(&mut out);
                }
            }
            Phase::Outro => {
                let t = self.active.as_ref().map_or(0.0, |a| a.mode.outro_seconds());
                if self.phase_time >= t {
                    self.enter(Phase::Results, &mut out);
                }
            }
            Phase::Results => {
                if frame.controls.restart {
                    self.restart(&mut out);
                } else if frame.controls.accept || frame.controls.cancel || self.phase_time >= self.results_duration {
                    self.quit(&mut out);
                }
            }
        }
        out
    }

    pub fn hud(&self) -> EventHud {
        let countdown = (self.phase == Phase::Countdown).then_some(self.countdown_shown).flatten();
        EventHud {
            phase: Some(self.phase),
            mode: self.active_mode(),
            countdown,
            elapsed: self.scoring.elapsed,
            time_left: self.scoring.time_left,
            mode_hud: self.active.as_ref().map(|a| a.mode.hud(&self.scoring)).unwrap_or_default(),
            results: (self.phase == Phase::Results).then(|| self.last_results.clone()).flatten(),
            available: (self.phase == Phase::FreeDrive)
                .then(|| self.triggers.current(&self.catalog).map(|s| s.event_junction_id))
                .flatten(),
            time_up: self.active.as_ref().is_some_and(|a| a.time_up_timer.is_some()),
            results_seconds_left: (self.phase == Phase::Results).then(|| (self.results_duration - self.phase_time).max(0.0)),
        }
    }
}

/// The finish landmark: the event's last checkpoint (route::finish_landmark); the start data's
/// first destination only for an event without checkpoints.
fn choose_destination(start: Option<&EventStart>, event: &crate::catalog::EventDef) -> Option<u64> {
    crate::route::finish_landmark(event).or_else(|| start.and_then(|s| s.destinations.first()).map(|d| d.landmark_id))
}
