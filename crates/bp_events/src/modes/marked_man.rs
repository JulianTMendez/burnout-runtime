//! `BrnGameState::SurvivorMode` (Marked Man, b5-decomp `GameSource/GameState/ModeManager/GameModes/BrnSurvivor.cpp`)
//! and the Marked Man arms of the shared ModeManager (SetupGameMode, UpdateCurrentMode, the finish
//! jumptable case 8, `CalculateMaxPlayerWrecks`). The pure threat and exit logic lives in
//! [`bp_ai::marked_man`]; this file owns the scoring, the host requests and the outcome.
//!
//! Rules, as the console runs them:
//! - Tuning comes from the player's Marked Man rank (`wins_to_rank_up[3]`, see
//!   [`crate::results::rank_mode_index`]). The rival cap is `fma(3, ratio, 2)` capped at 4. Every
//!   rival in that cap is placed on the grid; the threat ramp decides how many may attack at once.
//! - The threat ramp builds for 5 s of in-progress time and resets on a crash or a paint-shop visit.
//!   The count is also pushed up as the player nears the finish (under 2000 m), and forced to zero
//!   while the player is in a shortcut.
//! - No clock and no finish line. The run ends when the player is totalled (crash allowance spent,
//!   then 0.1 s of grace) or when the player stops (SurvivorMode::ShouldExit, a silent exit with no
//!   results).
//! - Outcome: passed if the player was not totalled (finish position 1). Failed if totalled (2).
//!
//! Host approximations:
//! - The console's reverse timer reads the reverse gear (`mi8Gear == 0`). The host has no gear, so
//!   a reversing car is one moving backwards faster than 2 mph.
//! - `mfTrafficDensitySurvival` is not in the catalog's rank record yet. [`MarkedManProfile::traffic_density_survival`]
//!   carries it when the host has it; without it the traffic scale is 1.0.
//! - The near-finish term needs the player's distance to the run's destination on the racer; the
//!   racer's default (`f32::MAX`) keeps the term off.
use crate::catalog::ProgressionRank;
use crate::io::{FailReason, Frame, Notice, OpponentSpawn, Output, Request};
use crate::mode::{GameMode, ModeContext, ModeHud, ModeKind, Outcome};
use crate::modes::road_rage::{max_player_wrecks, RETAIL_RANKS};
use crate::results::{progression_rank_for_mode, Results};
use crate::scoring::ScoringSystem;
use bp_ai::marked_man::{self, Threat};
use bp_runtime::{EntityId, EntityType, Event, TickEvent, PLAYER};

/// `GameModeParams::KU_FLAG_*` (BrnGameModeParams.h) for the Marked Man set.
pub mod flags {
    pub const SET_CARS_TO_START_GRID: u64 = 0x0000_0001;
    pub const REMOVE_RIVALS_FROM_WORLD: u64 = 0x0000_0002;
    pub const WRAP_AI_CARS_WHEN_OUT_OF_RANGE: u64 = 0x0000_0020;
    pub const CLEAR_NEARBY_TRAFFIC: u64 = 0x0000_0800;
    pub const HAS_ROUTE: u64 = 0x0000_2000;
    pub const AI_DRIVE_BY_START: u64 = 0x0000_4000;
    pub const SET_ALL_CARS_TO_STARTING_AI_CONTROL: u64 = 0x0001_0000;
    pub const ROLLING_START: u64 = 0x0400_0000;
    pub const USES_NAVIGATION: u64 = 0x2000_0000;
    pub const AI_PERSISTENT_DAMAGE: u64 = 0x4000_0000;
    pub const AI_RESET_ON_TRACK_BEHIND: u64 = 0x8000_0000;
    pub const ENFORCE_SOFT_TAKEDOWNS: u64 = 0x2_0000_0000;
    pub const SET_OPPONENTS_TO_COPS: u64 = 0x4_0000_0000;
    /// `SurvivorMode::Start`'s `OR 0x00000006E4016823` (BrnSurvivor.cpp:90-96).
    pub const MARKED_MAN: u64 = SET_CARS_TO_START_GRID
        | REMOVE_RIVALS_FROM_WORLD
        | WRAP_AI_CARS_WHEN_OUT_OF_RANGE
        | CLEAR_NEARBY_TRAFFIC
        | HAS_ROUTE
        | AI_DRIVE_BY_START
        | SET_ALL_CARS_TO_STARTING_AI_CONTROL
        | ROLLING_START
        | USES_NAVIGATION
        | AI_PERSISTENT_DAMAGE
        | AI_RESET_ON_TRACK_BEHIND
        | ENFORCE_SOFT_TAKEDOWNS
        | SET_OPPONENTS_TO_COPS;
}

/// `muNumWinsToRankUp{...,MarkedMan}` index into `ProgressionRank::wins_to_rank_up`.
const MARKED_MAN_WINS_INDEX: usize = 3;
/// `KF_PLAYER_TOTALLED_GRACE_SECONDS` (BrnModeManager_UpdateMode.cpp), shared with road rage.
const PLAYER_TOTALLED_GRACE_SECONDS: f32 = 0.1;
/// The wreck allowance when the player's car strength is unknown: the medium-car count.
const UNKNOWN_STRENGTH_WRECKS: u32 = 4;

/// The player-profile inputs Marked Man needs (`Profile::GetNumRankWinsForGameMode(MARKED_MAN)`, the
/// car's strength stat, the unlock-deformation flag, and the rank's survival traffic density).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct MarkedManProfile {
    pub rank_wins: u32,
    /// `VehicleListEntry::GetStrengthStat()` of the player's car.
    pub player_strength: Option<u8>,
    /// One crash less (`ReducePlayerDurability`, ModeManager::StartGameMode).
    pub unlock_deformed: bool,
    /// `ProgressionRankData::mfTrafficDensitySurvival`, when the host has the rank record.
    pub traffic_density_survival: Option<f32>,
}

/// Everything `SurvivorMode::Start` derives from the rank before the run.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MarkedManTuning {
    pub rank: usize,
    pub rank_ratio: f32,
    /// `miMaxOpponentCount`: rivals placed on the grid and the threat's cap.
    pub max_opponents: i32,
    pub max_wrecks: u32,
    /// Multiplies the event's traffic density (`mfTrafficDensitySurvival`, or 1.0).
    pub traffic_scale: f32,
}

impl MarkedManTuning {
    pub fn resolve(ranks: &[ProgressionRank], profile: &MarkedManProfile) -> Self {
        let ranks = if ranks.is_empty() { &RETAIL_RANKS[..] } else { ranks };
        let ratio = rank_ratio(ranks, profile.rank_wins);
        let mut max_wrecks = profile.player_strength.map_or(UNKNOWN_STRENGTH_WRECKS, max_player_wrecks);
        if profile.unlock_deformed {
            // ReducePlayerDurability asserts the allowance stays above zero.
            max_wrecks = max_wrecks.saturating_sub(1).max(1);
        }
        Self {
            rank: progression_rank_for_mode(ModeKind::MarkedMan, profile.rank_wins, ranks),
            rank_ratio: ratio,
            max_opponents: marked_man::max_opponents(ratio),
            max_wrecks,
            traffic_scale: profile.traffic_density_survival.unwrap_or(1.0),
        }
    }
}

/// `GetProgressionRankForGameModeNormalised` (road rage's algorithm) on the Marked Man threshold.
/// 0.0 at the start of a rank, 1.0 at the last rank.
pub fn rank_ratio(ranks: &[ProgressionRank], wins: u32) -> f32 {
    let max_rank = ranks.len().saturating_sub(1) as f32;
    let r = progression_rank_for_mode(ModeKind::MarkedMan, wins, ranks);
    if r as f32 >= max_rank {
        return 1.0;
    }
    let threshold = |i: usize| ranks[i].wins_to_rank_up[MARKED_MAN_WINS_INDEX] as f32;
    let (low, high) = (threshold(r), threshold(r + 1));
    let per_rank = 100.0 / max_rank;
    let span = high - low;
    let within = if span > 0.0 { (wins as f32 - low) * (per_rank / span) } else { 0.0 };
    let mut percent = within + per_rank * r as f32;
    if percent > 0.0 {
        percent *= 0.01;
    }
    percent
}

/// Marked Man (`SurvivorMode`).
#[derive(Debug, Default)]
pub struct MarkedManMode {
    profile: MarkedManProfile,
    tuning: Option<MarkedManTuning>,
    /// The threat ramp and reverse timer (`mfRampTimer`, `miBroadcastOpponentCount`, `mbInShortcut`,
    /// `mfTimeInReverse`). None until Start.
    threat: Option<Threat>,
    /// The rivals on the grid, in spawn order: rival `k` is active slot `k + 1`.
    rivals: Vec<EntityId>,
    active: bool,
    wrecks: u32,
    max_wrecks: u32,
    /// `IsPlayerTotalled` (ScoringSystem +0x4B70) and the grace time since it was set.
    totalled: bool,
    totalled_time: f32,
    /// One wreck per crash life: latched on the first crash event, cleared by CarReset.
    player_down: bool,
}

impl MarkedManMode {
    pub fn with_profile(profile: MarkedManProfile) -> Self {
        Self { profile, ..Self::default() }
    }
    pub fn tuning(&self) -> Option<&MarkedManTuning> {
        self.tuning.as_ref()
    }
    pub fn threat(&self) -> Option<&Threat> {
        self.threat.as_ref()
    }
    pub fn wrecks(&self) -> (u32, u32) {
        (self.wrecks, self.max_wrecks)
    }
    pub fn is_totalled(&self) -> bool {
        self.totalled
    }

    /// `SurvivorMode::OnPlayerInShortCut` (ARTIST 0x82316398). No host signal drives this yet.
    pub fn on_player_in_shortcut(&mut self) {
        if let Some(t) = self.threat.as_mut() {
            t.on_player_in_shortcut();
        }
    }

    /// `SurvivorMode::OnPlayerUsesPaintShop` (ARTIST 0x827E2580). No host signal drives this yet.
    pub fn on_player_uses_paint_shop(&mut self) {
        if let Some(t) = self.threat.as_mut() {
            t.on_player_uses_paint_shop();
        }
    }

    /// `ScoringSystem::OnRoadRagePlayerCrashed`: one wreck, and the crash allowance spent totals the
    /// player.
    fn on_player_crashed(&mut self, scoring: &mut ScoringSystem, out: &mut Output) {
        self.wrecks += 1;
        if let Some(p) = scoring.player_mut() {
            p.wrecks = self.wrecks;
        }
        let remaining = self.max_wrecks as i64 - self.wrecks as i64;
        out.notice(Notice::PlayerWrecked { count: self.wrecks });
        if remaining == 0 {
            self.totalled = true;
        }
    }

    /// `UpdateOpponents` (BrnSurvivor.cpp, ARTIST 0x823451F8): `AllowCarToJoinRoadRage` for each
    /// rival, true while its slot is below `count + 1`.
    fn broadcast_allowed(&self, count: i32, out: &mut Output) {
        for (k, &entity) in self.rivals.iter().enumerate() {
            out.request(Request::OpponentAllowed { entity, allowed: marked_man::allowed_to_attack(k + 1, count) });
        }
    }
}

impl GameMode for MarkedManMode {
    fn kind(&self) -> ModeKind {
        ModeKind::MarkedMan
    }

    /// `SurvivorMode::Start` (BrnSurvivor.cpp) with the grid placement of `SetupGameMode`'s
    /// opponent path: the player on slot 0, then `max_opponents` rivals from the start grid.
    fn start(&mut self, ctx: &ModeContext, scoring: &mut ScoringSystem, out: &mut Output) {
        let profile = self.profile;
        *self = Self::with_profile(profile);
        let tuning = MarkedManTuning::resolve(&ctx.catalog.ranks, &profile);
        self.tuning = Some(tuning);
        self.threat = Some(Threat::new(tuning.rank_ratio));
        self.active = true;
        self.max_wrecks = tuning.max_wrecks;

        scoring.add_racer(ctx.setup.player.entity, true, ctx.setup.player.position);

        let base_density = ctx.setup.event.as_ref().map_or(1.0, |e| e.traffic_density);
        out.request(Request::SetTrafficDensity(base_density * tuning.traffic_scale));
        out.request(Request::GameModeFlags(flags::MARKED_MAN));

        let grid = ctx.setup.start.as_ref().map(|s| s.grid.as_slice()).unwrap_or(&[]);
        if let Some(&(p, d)) = grid.first() {
            out.request(Request::PlacePlayer { position: p, forward: d });
        }
        let mut spawns = Vec::new();
        for (k, &(position, forward)) in grid.iter().skip(1).take(tuning.max_opponents.max(0) as usize).enumerate() {
            let entity = EntityId::new(EntityType::RaceCar as u8, k as u16 + 1, 0);
            let slot = ctx.setup.event.as_ref().and_then(|e| e.grid.get(k));
            let personality = slot
                .and_then(|s| ctx.catalog.personalities.get(s.personality_index as usize).copied())
                .unwrap_or_default();
            spawns.push(OpponentSpawn {
                vehicle: None,
                entity,
                position,
                forward,
                grid_slot: k as u8 + 1,
                personality,
                flags: slot.map_or(0, |s| s.flags),
            });
            self.rivals.push(entity);
            scoring.add_racer(entity, false, position);
        }
        if !spawns.is_empty() {
            out.request(Request::SpawnOpponents(spawns));
        }
    }

    /// `GameMode::HandleGameEvents`: the player's crashes feed the wreck count (one per crash life).
    fn handle_event(&mut self, _ctx: &ModeContext, event: &TickEvent, _frame: &Frame, scoring: &mut ScoringSystem, out: &mut Output) {
        match &event.event {
            Event::VehicleCrash { entity, .. } | Event::VehicleWrecked { entity } | Event::CarCrashed { entity, .. } if *entity == PLAYER => {
                if self.player_down || self.totalled {
                    return;
                }
                self.player_down = true;
                self.on_player_crashed(scoring, out);
            }
            Event::CarReset { entity } if *entity == PLAYER => self.player_down = false,
            _ => {}
        }
    }

    /// `SurvivorMode::PreWorldUpdate` (ARTIST 0x8234D188): the ramp step and the broadcast when the
    /// count changes, the totalled grace, and the reverse timer.
    fn update(&mut self, _ctx: &ModeContext, frame: &Frame, scoring: &mut ScoringSystem, out: &mut Output) {
        let dt = frame.dt;
        let distance = scoring.player().map_or(f32::MAX, |p| p.distance_to_finish);
        let in_reverse = !frame.player.crashing && frame.player.forward_speed() < -marked_man::REVERSE_SPEED_MS;
        let mut broadcast = None;
        if let Some(threat) = self.threat.as_mut() {
            broadcast = threat.step(dt, true, frame.player.crashing, distance);
            threat.step_reverse(dt, in_reverse);
        }
        if let Some(count) = broadcast {
            self.broadcast_allowed(count, out);
        }

        if self.totalled {
            self.totalled_time += dt;
        }
    }

    /// The Finish arm for Marked Man (BrnModeManager_Finish.cpp jumptable case 8): a run fails once
    /// the player is totalled and the grace has run out. Reported once.
    fn should_finish(&mut self, _ctx: &ModeContext, _scoring: &ScoringSystem) -> Option<Outcome> {
        if !self.active {
            return None;
        }
        if self.totalled && self.totalled_time > PLAYER_TOTALLED_GRACE_SECONDS {
            self.active = false;
            return Some(Outcome::Fail(FailReason::TooManyWrecks));
        }
        None
    }

    /// `SurvivorMode::ShouldExit` (ARTIST 0x82316318): a silent exit when the player has gone idle
    /// or has reversed too long. Polled by the manager every in-progress tick.
    fn should_exit(&self, scoring: &ScoringSystem) -> bool {
        match self.threat.as_ref() {
            Some(t) => marked_man::should_exit(
                scoring.player_no_input_time,
                scoring.player_stationary_time,
                t.time_in_reverse,
                scoring.rivals_visible,
            ),
            None => false,
        }
    }

    /// `SurvivorMode::FillInGameModeSpecificResults`: position 2 if totalled, else 1. The Results
    /// arm for MarkedMan turns the outcome into the same pair.
    fn results(&self, ctx: &ModeContext, _scoring: &ScoringSystem, outcome: Outcome) -> Results {
        let mut r = Results::new(ModeKind::MarkedMan, outcome);
        r.junction_id = ctx.setup.event.as_ref().map(|e| e.junction_id);
        r.wrecks = self.wrecks;
        r.time = None;
        r
    }

    fn hud(&self, _scoring: &ScoringSystem) -> ModeHud {
        ModeHud { label: Some("Marked Man"), ..ModeHud::default() }
    }

    fn cleanup(&mut self, out: &mut Output) {
        out.request(Request::RemoveOpponents);
        self.rivals.clear();
        self.active = false;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::catalog::Catalog;
    use crate::io::CarSnapshot;
    use crate::mode::ModeSetup;
    use glam::Vec3;

    const DT: f32 = 1.0 / 60.0;

    fn ctx_for<'a>(catalog: &'a Catalog, setup: &'a ModeSetup) -> ModeContext<'a> {
        ModeContext { catalog, setup }
    }

    fn setup() -> ModeSetup {
        ModeSetup {
            event: None,
            start: None,
            destination: None,
            player: CarSnapshot::at(PLAYER, Vec3::ZERO),
            player_vehicle: 0,
        }
    }

    fn frame<'a>(dt: f32, player: CarSnapshot) -> Frame<'a> {
        Frame {
            tick: 0,
            dt,
            player,
            player_vehicle: 0,
            opponents: &[],
            events: &[],
            controls: Default::default(),
        }
    }

    fn rival_entity(k: u16) -> EntityId {
        EntityId::new(EntityType::RaceCar as u8, k + 1, 0)
    }

    #[test]
    fn the_marked_man_flag_set_matches_the_console_literal() {
        assert_eq!(flags::MARKED_MAN, 0x6_E401_6823);
    }

    #[test]
    fn rank_zero_caps_the_rivals_at_two_and_the_top_rank_at_four() {
        let low = MarkedManTuning::resolve(&[], &MarkedManProfile { rank_wins: 0, ..Default::default() });
        assert_eq!(low.rank, 0);
        assert_eq!(low.max_opponents, 2);
        let top = MarkedManTuning::resolve(&[], &MarkedManProfile { rank_wins: 1000, ..Default::default() });
        assert_eq!(top.rank_ratio, 1.0);
        assert_eq!(top.max_opponents, 4);
    }

    #[test]
    fn start_places_the_player_and_the_rivals_on_the_grid() {
        let catalog = Catalog::default();
        let mut s = setup();
        s.start = Some(crate::catalog::EventStart {
            light_trigger_id: 0,
            junction_box_id: 0,
            event_junction_id: 0,
            position: Vec3::ZERO,
            trigger: crate::catalog::BoxRegion { centre: Vec3::ZERO, half_extents: Vec3::ONE, rotation: glam::Quat::IDENTITY },
            grid: (0..6).map(|i| (Vec3::new(0.0, 0.0, -4.0 * i as f32), Vec3::Z)).collect(),
            online_grid: vec![],
            destinations: vec![],
            lanes: 2,
            county: None,
        });
        let mut mode = MarkedManMode::with_profile(MarkedManProfile::default());
        let mut scoring = ScoringSystem::default();
        let mut out = Output::default();
        mode.start(&ctx_for(&catalog, &s), &mut scoring, &mut out);

        let spawned: usize = out
            .requests
            .iter()
            .filter_map(|r| match r {
                Request::SpawnOpponents(v) => Some(v.len()),
                _ => None,
            })
            .sum();
        assert_eq!(spawned, 2, "rank 0 places two rivals");
        assert!(out.requests.contains(&Request::GameModeFlags(flags::MARKED_MAN)));
        assert_eq!(mode.threat().unwrap().max_ramp, 5.0);
    }

    #[test]
    fn the_threat_ramp_broadcasts_which_rivals_may_attack() {
        let catalog = Catalog::default();
        let s = setup();
        let mut mode = MarkedManMode::with_profile(MarkedManProfile::default());
        let mut scoring = ScoringSystem::default();
        scoring.add_racer(PLAYER, true, Vec3::ZERO);
        // Two rivals on the grid (rank 0).
        mode.rivals = vec![rival_entity(0), rival_entity(1)];
        mode.threat = Some(Threat::new(0.0));
        let mut out = Output::default();
        // About half the 5 s ramp (2.67 s): count = floor(2 * 0.53) = 1, so rival 0 may attack and
        // rival 1 may not.
        for _ in 0..160 {
            mode.update(&ctx_for(&catalog, &s), &frame(DT, CarSnapshot::at(PLAYER, Vec3::ZERO)), &mut scoring, &mut out);
        }
        assert!(out.requests.contains(&Request::OpponentAllowed { entity: rival_entity(0), allowed: true }));
        assert!(out.requests.contains(&Request::OpponentAllowed { entity: rival_entity(1), allowed: false }));
        assert_eq!(mode.threat().unwrap().broadcast_count, 1);
    }

    #[test]
    fn two_crashes_total_the_player_and_fail_after_the_grace() {
        let catalog = Catalog::default();
        let s = setup();
        let mut mode = MarkedManMode::with_profile(MarkedManProfile::default());
        let mut scoring = ScoringSystem::default();
        scoring.add_racer(PLAYER, true, Vec3::ZERO);
        let mut out = Output::default();
        mode.start(&ctx_for(&catalog, &s), &mut scoring, &mut out);
        mode.max_wrecks = 2;
        let crash = |tick| TickEvent { tick, event: Event::VehicleWrecked { entity: PLAYER } };
        let f = frame(DT, CarSnapshot::at(PLAYER, Vec3::ZERO));

        let mut ev_out = Output::default();
        mode.handle_event(&ctx_for(&catalog, &s), &crash(1), &f, &mut scoring, &mut ev_out);
        assert_eq!(mode.wrecks(), (1, 2));
        mode.player_down = false;
        mode.handle_event(&ctx_for(&catalog, &s), &crash(2), &f, &mut scoring, &mut ev_out);
        assert!(mode.is_totalled());
        assert_eq!(mode.should_finish(&ctx_for(&catalog, &s), &scoring), None, "the 0.1 s grace first");
        for _ in 0..10 {
            mode.update(&ctx_for(&catalog, &s), &f, &mut scoring, &mut ev_out);
        }
        assert_eq!(mode.should_finish(&ctx_for(&catalog, &s), &scoring), Some(Outcome::Fail(FailReason::TooManyWrecks)));
        assert_eq!(mode.should_finish(&ctx_for(&catalog, &s), &scoring), None, "reported once");
    }

    #[test]
    fn an_idle_player_exits_silently_and_a_long_reverse_exits_too() {
        let catalog = Catalog::default();
        let s = setup();
        let mut mode = MarkedManMode::with_profile(MarkedManProfile::default());
        let mut scoring = ScoringSystem::default();
        let mut out = Output::default();
        mode.start(&ctx_for(&catalog, &s), &mut scoring, &mut out);

        scoring.player_no_input_time = 3.0;
        scoring.player_stationary_time = 3.0;
        assert!(mode.should_exit(&scoring));

        scoring.player_no_input_time = 0.0;
        scoring.player_stationary_time = 0.0;
        assert!(!mode.should_exit(&scoring));
        mode.threat.as_mut().unwrap().time_in_reverse = 7.5;
        assert!(mode.should_exit(&scoring));
    }

    #[test]
    fn a_passed_run_is_position_one_and_a_totalled_one_is_position_two() {
        let catalog = Catalog::default();
        let s = setup();
        let scoring = ScoringSystem::default();
        let mode = MarkedManMode::with_profile(MarkedManProfile::default());
        let mut ok = mode.results(&ctx_for(&catalog, &s), &scoring, Outcome::Success { rank: 0 });
        ok.finalize(false);
        assert!(ok.attempt_succeeded);
        assert_eq!(ok.finish_position, 1);
        let mut lost = mode.results(&ctx_for(&catalog, &s), &scoring, Outcome::Fail(FailReason::TooManyWrecks));
        lost.finalize(false);
        assert!(!lost.attempt_succeeded);
        assert_eq!(lost.finish_position, 2);
    }
}
