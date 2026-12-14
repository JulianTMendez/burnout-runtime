//! `BurningRouteMode` (BrnBurningRoute.cpp) plus the ModeManager rules that run it. Owner: race
//! track (agent 2). Notes: `research/events/track2_race.md`.
//!
//! Retail flow (D:/recomp/b5-decomp/src/GameSource/GameState/):
//! - Eligibility: `GameStateModule` event start (GameStateModule_gSR_00.cpp @0x82396F28..0x82396FAC)
//!   refuses ANY event whose `mSpecialEventCarId != 0` unless `GetOriginalCarId(activeCar)` equals
//!   it, posting `E_ACTION_WRONG_CAR_FOR_CHALLENGE`. See [`eligible`].
//! - `BurningRouteMode::Start @0x82331A80`: no rivals; flags `race::flags::BURNING_ROUTE`; grid
//!   slot 0; time = the profile's downloaded target (`TargetEventScore::miScore * 0.001`) if any,
//!   else `RaceEventData::GetTimeLimitSlow()`. Gold = silver = bronze = mode limit = that time.
//!   `time_limit_fast` is not read by any offline code.
//! - At GO (UpdateCurrentMode timer-start latch, BrnModeManager_UpdateMode.cpp) the scorer gets
//!   `SetMedalModeTimer(gold, silver, bronze)`: deadline = start + gold.
//! - Time up: `ScoringSystem::HasModeTimeExpired @0x82310B20` is true once
//!   `limit - (elapsed - 0.99) <= 0`; UpdateCurrentMode then enters a 3.0 s time-up outro
//!   (`KF_TIME_UP_OUTRO_SECONDS`), still IN_PROGRESS, during which crossing the finish does
//!   nothing (`RaceCarFinishes @0x82327DF8`); when it runs out the player finishes TIMED OUT.
//! - Finish: the player crossing the last checkpoint finishes the mode; `FinishCurrentMode
//!   @0x8234B978` burning-route arm: not timed out -> `E_FINISH_TYPE_1ST` (success), timed out ->
//!   `E_FINISH_TYPE_TIMED_OUT` (failure, counts a loss).
use super::race::{flags, track_cars, KF_INTRO_TIME_SECONDS};
use crate::catalog::EventDef;
use crate::io::{FailReason, Frame, Output, Request};
use crate::mode::{GameMode, ModeContext, ModeHud, ModeKind, Outcome};
use crate::results::Results;
use crate::route::Route;
use crate::scoring::ScoringSystem;
use bp_runtime::EntityId;

/// `KAF_COUNTDOWN_TIME_FOR_MODE[5]` (E_MODE_BURNING_ROUTE), image-dumped 0x40A00000
/// (ModeManager::GetCountdownTimeForMode @0x82327D10, BrnModeManager_Finish.cpp).
pub const KF_BURNING_ROUTE_COUNTDOWN_SECONDS: f32 = 5.0;
/// `BurningRouteMode::GetOutroTimeout`: `KF_OUTRO_TIME_SECONDS` == 0.0 (BrnBurningRoute.cpp:27).
pub const KF_BURNING_ROUTE_OUTRO_SECONDS: f32 = 0.0;
/// `KF_TIME_UP_OUTRO_SECONDS` (flt_82020F90 == 3.0, BrnModeManager_UpdateMode.cpp).
pub const KF_TIME_UP_OUTRO_SECONDS: f32 = 3.0;
/// `HasModeTimeExpired @0x82310B20` measures remaining time at `now - 0.99 s`.
pub const KF_TIME_EXPIRED_GRACE_SECONDS: f32 = 0.99;
/// `SetMedalModeTimer @0x823108E0`: the fourth medal time is bronze + 10 s (unused: all medals
/// are equal on a burning route, so only gold / timed-out are reachable).
pub const KF_MEDAL_OUTER_BOUND_SECONDS: f32 = 10.0;
/// `ProgressionManager::OnEventFinishUpdateProfile` (BrnProgressionManager_EventFinish.cpp):
/// the unlocked car's deformation, `KF_UNLOCK_DEFORM_AMOUNT` (flt_82029BB8).
pub const KF_UNLOCK_DEFORM_AMOUNT: f32 = 0.85;

/// Whether `player_original_car` may start `event`: GameStateModule event start (Trap 3,
/// @0x82396F28): `special_car == 0 || GetOriginalCarId(active car) == special_car`. The check
/// applies to every event mode, not just Burning Routes, and compares the ORIGINAL (parent) car
/// id, so the host must pass the base car of a livery/variant.
pub fn eligible(event: &EventDef, player_original_car: u64) -> bool {
    event.special_car == 0 || event.special_car == player_original_car
}

/// The time limit a run gets: the profile target (seconds) when the host has one, else
/// `time_limit_slow` (BurningRouteMode::Start @0x82331A80).
pub fn time_limit(event: &EventDef, profile_target_seconds: Option<f32>) -> f32 {
    profile_target_seconds.unwrap_or(event.time_limit_slow)
}

/// The car a FIRST win unlocks: the event's special car family. Retail
/// (OnEventFinishUpdateProfile, branch 5(c), only when the profile event lacks
/// `E_FLAG_WON_SPECIAL_EVENT_BEFORE`): `DerivedCarArray::ConstructPatternLiveryList(special_car)`,
/// then `AddCar(variants[1], E_UNLOCK_TYPE_GIFT)` with deformation [`KF_UNLOCK_DEFORM_AMOUNT`] and
/// `UnlockDerivedCarCollection(variants)`. The host / progression resolves the livery list.
pub fn reward_car(event: &EventDef) -> Option<u64> {
    (event.special_car != 0).then_some(event.special_car)
}

#[derive(Debug, Default)]
pub struct BurningRouteMode {
    route: Option<Route>,
    limit: f32,
    /// `mbIsInTimeUpOutro` / `mfTimeUpStateTimer`.
    time_up_outro: Option<f32>,
    timed_out: bool,
    wrecked: Vec<(EntityId, bool)>,
}

impl BurningRouteMode {
    pub fn time_limit(&self) -> f32 {
        self.limit
    }
    pub fn in_time_up_outro(&self) -> bool {
        self.time_up_outro.is_some()
    }
}

impl GameMode for BurningRouteMode {
    fn kind(&self) -> ModeKind {
        ModeKind::BurningRoute
    }
    fn start(&mut self, ctx: &ModeContext, scoring: &mut ScoringSystem, out: &mut Output) {
        let event = ctx.setup.event.as_ref();
        let route = Route::for_event(ctx.catalog, event, ctx.setup.destination);
        // UNCERTAIN: the profile's downloaded target (Profile::GetTargetEvent) is not available to
        // the event layer; time_limit_slow is the offline default.
        self.limit = event.map_or(0.0, |e| time_limit(e, None));
        self.time_up_outro = None;
        self.timed_out = false;
        self.wrecked.clear();
        out.request(Request::GameModeFlags(flags::BURNING_ROUTE));
        let mut player_pos = ctx.setup.player.position;
        if let Some(&(p, d)) = ctx.setup.start.as_ref().and_then(|s| s.grid.first()) {
            out.request(Request::PlacePlayer { position: p, forward: d });
            player_pos = p;
        }
        scoring.add_racer(ctx.setup.player.entity, true, player_pos);
        if let Some(r) = scoring.player_mut() {
            r.distance_to_finish = route.distance_left(0, player_pos);
        }
        self.route = Some(route);
    }
    fn intro_seconds(&self) -> f32 {
        KF_INTRO_TIME_SECONDS
    }
    /// Offline intro is untimed (IntroState::OnEnter @0x823163C8); see RaceMode.
    fn has_timed_intro(&self) -> bool {
        false
    }
    fn countdown_seconds(&self) -> Option<f32> {
        Some(KF_BURNING_ROUTE_COUNTDOWN_SECONDS)
    }
    fn on_go(&mut self, _ctx: &ModeContext, scoring: &mut ScoringSystem, _out: &mut Output) {
        // SetMedalModeTimer(gold, silver, bronze) at the timer-start latch; gold == the limit.
        if self.limit > 0.0 {
            scoring.time_left = Some(self.limit);
        }
    }
    fn update(&mut self, _ctx: &ModeContext, frame: &Frame, scoring: &mut ScoringSystem, out: &mut Output) {
        let Some(route) = &self.route else { return };
        // Same tick order as UpdateCurrentMode: the time-up arm reads the timer before
        // PostWorldUpdate's landmark triggers.
        match self.time_up_outro.as_mut() {
            Some(t) => {
                *t -= frame.dt;
                if *t < 0.0 {
                    self.timed_out = true;
                }
            }
            None => {
                if self.limit > 0.0 && self.limit - (scoring.elapsed - KF_TIME_EXPIRED_GRACE_SECONDS) <= 0.0 {
                    self.time_up_outro = Some(KF_TIME_UP_OUTRO_SECONDS);
                }
            }
        }
        let allow_finish = self.time_up_outro.is_none();
        track_cars(route, frame, scoring, &mut self.wrecked, out, allow_finish);
    }
    fn should_finish(&mut self, _ctx: &ModeContext, scoring: &ScoringSystem) -> Option<Outcome> {
        if scoring.player().and_then(|p| p.finished).is_some() {
            return Some(Outcome::Success { rank: 0 });
        }
        self.timed_out.then_some(Outcome::Fail(FailReason::TimeUp))
    }
    fn outro_seconds(&self) -> f32 {
        KF_BURNING_ROUTE_OUTRO_SECONDS
    }
    fn results(&self, ctx: &ModeContext, scoring: &ScoringSystem, outcome: Outcome) -> Results {
        let mut r = Results::new(ModeKind::BurningRoute, outcome);
        r.junction_id = ctx.setup.event.as_ref().map(|e| e.junction_id);
        let player = scoring.player();
        if let Some(f) = player.and_then(|p| p.finished) {
            // ShowModeResults: finish time capped at the mode limit (`fsel`); timed out -> 1e8
            // sentinel, represented here as None.
            r.time = Some(if self.limit > 0.0 { f.time.min(self.limit) } else { f.time });
            // GetPlayersFinishPosition: medal target + 1 == 1 (gold).
            r.position = Some((1, 1));
        }
        r.wrecks = player.map_or(0, |p| p.wrecks);
        r
    }
    fn hud(&self, scoring: &ScoringSystem) -> ModeHud {
        let total = self.route.as_ref().map_or(0, |r| r.len());
        ModeHud {
            checkpoint: scoring.player().map(|p| (p.next_checkpoint.min(total), total)),
            label: Some("Burning Route"),
            ..Default::default()
        }
    }
    fn cleanup(&mut self, _out: &mut Output) {
        self.route = None;
        self.time_up_outro = None;
        self.wrecked.clear();
    }
}
