//! `BrnGameState::GameMode`: the per-mode rules the manager drives. The trait mirrors the console
//! vtable (BrnGameMode.h, 26 slots) where it matters to gameplay; streaming, networking and
//! frame-rate slots have no host counterpart and are left out.
use crate::catalog::{Catalog, EventDef, EventStart};
use crate::io::{CarSnapshot, Frame, Output};
use crate::results::Results;
use crate::scoring::ScoringSystem;
use bp_runtime::TickEvent;

/// The offline game modes (`GameStateModuleIO::EGameModeType`, offline half).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ModeKind {
    Race,
    Showtime,
    RoadRage,
    Pursuit,
    BurningRoute,
    StuntRun,
    MarkedMan,
}
impl ModeKind {
    pub fn runtime_mode(self) -> bp_runtime::GameMode {
        match self {
            Self::Race => bp_runtime::GameMode::Race,
            Self::Showtime => bp_runtime::GameMode::Showtime,
            Self::RoadRage => bp_runtime::GameMode::RoadRage,
            Self::Pursuit => bp_runtime::GameMode::Pursuit,
            Self::BurningRoute => bp_runtime::GameMode::BurningRoute,
            Self::StuntRun => bp_runtime::GameMode::StuntAttack,
            Self::MarkedMan => bp_runtime::GameMode::MarkedMan,
        }
    }
    /// The mode an event's `RaceEventData::EModeType` starts.
    pub fn for_event(mode: crate::catalog::EventMode) -> Self {
        use crate::catalog::EventMode as E;
        match mode {
            E::Race => Self::Race,
            E::RoadRage => Self::RoadRage,
            E::StuntAttack => Self::StuntRun,
            E::Survivor => Self::MarkedMan,
            E::BurningRoute => Self::BurningRoute,
            E::Pursuit => Self::Pursuit,
        }
    }
}

/// How an event ended.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Outcome {
    /// Won / target reached. `rank` 0 is best (`RaceEventData::KU_NUM_RANKS`).
    Success { rank: u8 },
    Fail(crate::io::FailReason),
}

/// Everything a mode is started with (`StartGameModeParams` / `GameModeParams`).
#[derive(Debug, Clone)]
pub struct ModeSetup {
    pub event: Option<EventDef>,
    pub start: Option<EventStart>,
    /// The chosen destination landmark id (finish line), if the mode has one.
    pub destination: Option<u64>,
    pub player: CarSnapshot,
    pub player_vehicle: u64,
}

/// Read-only view the manager hands a mode every call.
pub struct ModeContext<'a> {
    pub catalog: &'a Catalog,
    pub setup: &'a ModeSetup,
}

/// `BrnGameState::GameMode`.
pub trait GameMode {
    fn kind(&self) -> ModeKind;
    /// `GameMode::Start`: reset all per-run state, request placement/opponents.
    fn start(&mut self, ctx: &ModeContext, scoring: &mut ScoringSystem, out: &mut Output);
    /// `GetIntroDurationSeconds` (vtable slot 8): seconds of race-intro presentation before the
    /// countdown. Default per kind: [`intro_seconds_for`]. 0 skips the intro phase.
    fn intro_seconds(&self) -> f32 {
        intro_seconds_for(self.kind())
    }
    /// `HasTimedIntro` (slot 9, base TRUE). IntroState::OnEnter @0x823163C8 only times the intro
    /// itself online and in offline Showtime; offline the pre-event GUI ends it
    /// (FinishOfflineModeIntro @0x823119B0) after the `StartModeIntroAction::mfDurationSeconds`
    /// presentation. The manager therefore ends an intro after `intro_seconds()` either way, or
    /// on `Controls::accept` (E_GME_USER_ACCEPT); this flag is informational.
    fn has_timed_intro(&self) -> bool {
        true
    }
    /// Countdown length (`ModeManager::GetCountdownTimeForMode` @0x82327D10, table
    /// flt_82020E98). Default per kind: [`countdown_seconds_for`]; None (an authored 0.0) skips it.
    fn countdown_seconds(&self) -> Option<f32> {
        countdown_seconds_for(self.kind())
    }
    /// `ShouldCountdownEnd` (slot 11, base TRUE): the countdown may only reach GO when this
    /// agrees (Stunt Run: the player points in the start direction).
    fn should_countdown_end(&self, _scoring: &ScoringSystem) -> bool {
        true
    }
    /// The countdown reached GO: release controls, start timers.
    fn on_go(&mut self, _ctx: &ModeContext, _scoring: &mut ScoringSystem, _out: &mut Output) {}
    /// In-progress update (`GameModeState` IN_PROGRESS + `PreWorldUpdate`).
    fn update(&mut self, ctx: &ModeContext, frame: &Frame, scoring: &mut ScoringSystem, out: &mut Output);
    /// `HandleGameEvents`: shared runtime events (takedowns, crashes, stunts).
    fn handle_event(&mut self, _ctx: &ModeContext, _event: &TickEvent, _frame: &Frame, _scoring: &mut ScoringSystem, _out: &mut Output) {}
    /// `ShouldFinish`: Some once the run is decided. The manager calls this every in-progress tick
    /// and leaves IN_PROGRESS on the first Some, so finishing happens exactly once.
    fn should_finish(&mut self, ctx: &ModeContext, scoring: &ScoringSystem) -> Option<Outcome>;
    /// `GetOutroTimeout` (slot 16). Default per kind: [`outro_seconds_for`].
    fn outro_seconds(&self) -> f32 {
        outro_seconds_for(self.kind())
    }
    /// `ShouldExit` (slot 13): leave the event silently (no results, an unsuccessful attempt)
    /// because the player has stopped. Polled by the manager every in-progress tick after
    /// `should_finish`. Default: [`base_should_exit`] for the modes that inherit the base
    /// (Race, Burning Route), false for the modes that override it to false (Showtime, Road
    /// Rage, Pursuit, Stunt Run -- those end on idle through ShouldFinish instead), and
    /// SurvivorMode::ShouldExit's stricter rule for Marked Man (minus its reverse timer).
    fn should_exit(&self, scoring: &ScoringSystem) -> bool {
        match self.kind() {
            ModeKind::Race | ModeKind::BurningRoute => base_should_exit(scoring),
            ModeKind::MarkedMan => {
                (scoring.player_no_input_time >= 3.0 && scoring.player_stationary_time >= 3.0) || base_should_exit(scoring)
            }
            _ => false,
        }
    }
    /// Opt-in time-up outro (`mbIsInTimeUpOutro`, UpdateCurrentMode @0x82350EC8 arm 14, used by
    /// Road Rage and Burning Route on the console): when Some, the manager watches
    /// [`ScoringSystem::time_expired`], holds the run in progress this many seconds
    /// (KF_TIME_UP_OUTRO_SECONDS = [`crate::manager::TIME_UP_OUTRO_SECONDS`]), then concludes
    /// with [`GameMode::time_up_outcome`] and `Results::timed_out`. Default None: the mode
    /// handles its own clock (or has none).
    fn time_up_outro_seconds(&self) -> Option<f32> {
        None
    }
    /// The outcome of a time-up conclusion (E_ACTION_MODE_TIME_UP's success byte: Road Rage
    /// succeeds if its target was met; Burning Route always fails).
    fn time_up_outcome(&self, _scoring: &ScoringSystem) -> Outcome {
        Outcome::Fail(crate::io::FailReason::TimeUp)
    }
    /// `FillInGameModeSpecificResults`.
    fn results(&self, ctx: &ModeContext, scoring: &ScoringSystem, outcome: Outcome) -> Results;
    /// Mode-specific HUD values (score, targets, combo...).
    fn hud(&self, _scoring: &ScoringSystem) -> ModeHud {
        ModeHud::default()
    }
    /// Release anything the mode asked the host for (opponents, showtime body).
    fn cleanup(&mut self, _out: &mut Output) {}
}

/// Mode HUD fields; the host formats them.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ModeHud {
    pub score: Option<u64>,
    pub target_score: Option<u64>,
    pub multiplier: Option<u32>,
    pub combo_points: Option<u64>,
    pub combo_seconds_left: Option<f32>,
    pub takedowns: Option<(u32, u32)>,
    pub position: Option<(u8, u8)>,
    pub checkpoint: Option<(u32, u32)>,
    pub label: Option<&'static str>,
    /// A mode-owned bar, 0..=1 (Showtime: the CrashPlayManager boost meter / 100).
    pub meter: Option<f32>,
}

/// Construct the mode object for a kind (`ModeManager::mapGameModes`).
pub fn create(kind: ModeKind) -> Option<Box<dyn GameMode>> {
    use crate::modes::*;
    Some(match kind {
        ModeKind::Race => Box::new(race::RaceMode::default()),
        ModeKind::BurningRoute => Box::new(burning_route::BurningRouteMode::default()),
        ModeKind::RoadRage => Box::new(road_rage::RoadRageMode::default()),
        ModeKind::StuntRun => Box::new(stunt_run::StuntRunMode::default()),
        ModeKind::Showtime => Box::new(showtime::ShowtimeMode::default()),
        ModeKind::MarkedMan => Box::new(marked_man::MarkedManMode::default()),
        ModeKind::Pursuit => return None,
    })
}

/// `GetIntroDurationSeconds` per offline mode: the base @0x82315A88 returns
/// KF_INTRO_TIME_SECONDS = 6.0 (flt_820211C8) offline; CrashMode @0x827E2600 returns 0.0002
/// (flt_82008718); StuntAttackMode @0x827E2538 returns 6.0.
/// UNCERTAIN: PursuitMode @0x827E24E8 returns KF_PURSUIT_INTRO_TIME whose value was not read
/// (the base 6.0 is used); Pursuit has no mode implementation.
pub fn intro_seconds_for(kind: ModeKind) -> f32 {
    match kind {
        ModeKind::Showtime => 0.0002,
        _ => 6.0,
    }
}

/// `ModeManager::GetCountdownTimeForMode` @0x82327D10 (flt_82020E98, indexed by EGameModeType):
/// race 2.5, showtime 0.0 (authored zero -> None), road rage 3.3, pursuit 3.0, burning route
/// 5.0, stunt attack 2.5, marked man 3.3.
pub fn countdown_seconds_for(kind: ModeKind) -> Option<f32> {
    match kind {
        ModeKind::Race => Some(2.5),
        ModeKind::Showtime => None,
        ModeKind::RoadRage => Some(3.3),
        ModeKind::Pursuit => Some(3.0),
        ModeKind::BurningRoute => Some(5.0),
        ModeKind::StuntRun => Some(2.5),
        ModeKind::MarkedMan => Some(3.3),
    }
}

/// `GetOutroTimeout`: base 0.1 (KF_OUTRO_TIME_SECONDS, leaf 0x827DFBC8: Crash, Pursuit, RoadRage);
/// RaceMode @0x827E2498, BurningRouteMode @0x827E2518, StuntAttack @0x827E2548 and SurvivorMode
/// override to 0.0.
pub fn outro_seconds_for(kind: ModeKind) -> f32 {
    match kind {
        ModeKind::Race | ModeKind::BurningRoute | ModeKind::StuntRun | ModeKind::MarkedMan => 0.0,
        ModeKind::Showtime | ModeKind::RoadRage | ModeKind::Pursuit => 0.1,
    }
}

/// `GameMode::ShouldExit` @0x82315B80: no input for > 4 s (flt_820211D4) AND stationary for
/// > 3 s (flt_82020F90), or > 10 s (flt_82004A20) while a rival is visible.
pub fn base_should_exit(scoring: &ScoringSystem) -> bool {
    const KF_MAX_STATIONARY_TIME_FOR_MODE_EXIT: f32 = 4.0;
    const KF_STATIONARY_TIME_FOR_MODE_EXIT: f32 = 3.0;
    const KF_NO_INPUT_TIME_FOR_MODE_EXIT: f32 = 10.0;
    let stationary = scoring.player_stationary_time;
    scoring.player_no_input_time > KF_MAX_STATIONARY_TIME_FOR_MODE_EXIT
        && stationary > KF_STATIONARY_TIME_FOR_MODE_EXIT
        && (!scoring.rivals_visible || stationary > KF_NO_INPUT_TIME_FOR_MODE_EXIT)
}

/// `GameMode::CalculateMaxPlayerWrecks` @0x82315BD8: player car strength stat -> wrecks allowed
/// (<= 2 -> 2, <= 3 -> 3, <= 7 -> 4, else 5).
pub fn calculate_max_player_wrecks(strength: u8) -> u32 {
    match strength {
        0..=2 => 2,
        3 => 3,
        4..=7 => 4,
        _ => 5,
    }
}
