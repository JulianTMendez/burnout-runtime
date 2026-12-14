//! `BrnGameState::RaceMode` (BrnRaceMode.cpp) plus the ModeManager / ScoringSystem race rules it
//! relies on. Owner: race track (agent 2). Notes: `research/events/track2_race.md`.
//!
//! Retail flow (D:/recomp/b5-decomp/src/GameSource/GameState/ModeManager/):
//! - `RaceMode::Start @0x82330018`: rivals = min(StartRivalCount, rank RaceRivalsNumber); flags
//!   [`flags::RACE`]; `SetStartingGrid(params, rivals + 1, false)` seats the cars on the junction's
//!   offline `LightTriggerStartData` grid.
//! - Player grid slot 0 (`KI_PLAYER_START_GRID_SLOT`, BrnRaceCarEntityModule_ModeArming.cpp
//!   SetUpPlayerCarForMode @0x823058F8); rivals: see [`rival_grid_slot`].
//! - Checkpoints in order, last = finish (`route`). A car crossing the finish is registered with
//!   `ScoringSystem::RegisterFinishForCar @0x8231F198` (finish place = cars finished so far).
//! - The PLAYER finishing ends the mode on the next update (`ModeManager::RaceCarFinishes
//!   @0x82327DF8` sets `mbFinishCurrentModeNextUpdate` for the player only): the race does not wait
//!   for rivals. `RaceMode` has no ShouldFinish override (base `GameMode::ShouldFinish` returns
//!   false) and no time limit (UpdateCurrentMode's timer-start switch has no OFFLINE_RACE arm).
//! - Win = finish position 1 (`ModeManager::FinishCurrentMode @0x8234B978` race arm:
//!   `lbAttemptSucceeded = (finishType == E_FINISH_TYPE_1ST)`; `HasPlayerWon @0x823283E8`'s
//!   "2nd also wins" arm is gated on `mbWinIfSecond`, which is only ever cleared).
//! - No wreck limit (only RoadRage / Survivor call `CalculateMaxPlayerWrecks`).
use crate::catalog::{EventDef, EventStart, Personality};
use crate::io::{FailReason, Frame, Notice, OpponentSpawn, Output, Request};
use crate::mode::{GameMode, ModeContext, ModeHud, ModeKind, Outcome};
use crate::results::Results;
use crate::route::{Progress, Route};
use crate::scoring::ScoringSystem;
use bp_runtime::{EntityId, EntityType};
use glam::Vec3;

/// `GameModeParams::KU_FLAG_*` sets (BrnGameModeParams.h:142-177).
pub mod flags {
    pub const SET_CARS_TO_START_GRID: u64 = 0x1;
    pub const REMOVE_RIVALS_FROM_WORLD: u64 = 0x2;
    pub const CLEAR_NEARBY_TRAFFIC: u64 = 0x800;
    pub const HAS_ROUTE: u64 = 0x2000;
    pub const AI_DRIVE_BY_START: u64 = 0x4000;
    pub const USE_RACE_BALANCING: u64 = 0x8000;
    pub const DISABLE_ALL_TDS: u64 = 0x40_0000;
    pub const DISABLE_CRASH_EXTENSIONS: u64 = 0x80_0000;
    pub const USES_NAVIGATION: u64 = 0x2000_0000;
    pub const ALLOW_REVENGE_TAKEDOWNS: u64 = 0x8_0000_0000;
    /// RaceMode::Start @0x82330018: `muFlags |= 0x0000_0008_2080_E803`.
    pub const RACE: u64 = SET_CARS_TO_START_GRID
        | REMOVE_RIVALS_FROM_WORLD
        | CLEAR_NEARBY_TRAFFIC
        | HAS_ROUTE
        | AI_DRIVE_BY_START
        | USE_RACE_BALANCING
        | DISABLE_CRASH_EXTENSIONS
        | USES_NAVIGATION
        | ALLOW_REVENGE_TAKEDOWNS;
    /// BurningRouteMode::Start @0x82331A80: `OR 0x20C02803`.
    pub const BURNING_ROUTE: u64 = SET_CARS_TO_START_GRID
        | REMOVE_RIVALS_FROM_WORLD
        | CLEAR_NEARBY_TRAFFIC
        | HAS_ROUTE
        | DISABLE_ALL_TDS
        | DISABLE_CRASH_EXTENSIONS
        | USES_NAVIGATION;
}

/// `ModeManager::GetCountdownTimeForMode @0x82327D10`, `KAF_COUNTDOWN_TIME_FOR_MODE[0]`
/// (E_MODE_OFFLINE_RACE), image-dumped 0x40200000.
pub const KF_RACE_COUNTDOWN_SECONDS: f32 = 2.5;
/// `GameMode::GetIntroDurationSeconds @0x82315A88` offline arm, `KF_INTRO_TIME_SECONDS`
/// (flt_820211C8 == 6.0). Race / BurningRoute inherit it.
pub const KF_INTRO_TIME_SECONDS: f32 = 6.0;
/// `RaceMode::GetOutroTimeout @0x827E2498`: `KF_OUTRO_TIME_SECONDS` == 0.0.
pub const KF_RACE_OUTRO_SECONDS: f32 = 0.0;
/// `KI_MAX_RIVALS_IN_MODE` (Array<OpponentData,7>, SetupOpponentData @0x82329348 `cmplwi r11, 7`).
pub const KI_MAX_RIVALS_IN_MODE: usize = 7;
/// `RaceMode::Start`: `mfNearestPlayerDistToFinish` seed, flt_82CDB7D0 == FLT_MAX
/// (ScoringSystem::UpdateRacePositions banner, recovered from PS3 ClearData 0x1E364C).
pub const KF_INVALID_RACE_DISTANCE: f32 = f32::MAX;

/// The rank cap on rivals (`ProgressionRankData::GetRaceRivalsNumber`).
/// UNCERTAIN: ProgressionRankData is not in the Catalog (PROGRESSION.DAT rank table not parsed),
/// so the cap cannot be applied; [`KI_MAX_RIVALS_IN_MODE`] stands in. RaceMode::Start @0x82330018
/// clamps `StartRivalCount` to it.
pub const RANK_RACE_RIVALS_CAP_UNKNOWN: usize = KI_MAX_RIVALS_IN_MODE;

/// How many rivals the race spawns: `min(StartRivalCount, rank cap)` (RaceMode::Start
/// @0x82330018), further limited by what the host data can seat (`SetStartingGrid` asserts
/// `GetNumStartPositions() >= rivals + 1`; one `EventStartGridSlot` per rival).
/// `AddRivalCount` is only summed into `miNumRivalsInRace` (start + add) and never spawns anything
/// in the recovered code.
pub fn rival_count(event: &EventDef, start: Option<&EventStart>) -> usize {
    let mut n = (event.start_rival_count as usize).min(RANK_RACE_RIVALS_CAP_UNKNOWN);
    n = n.min(event.grid.len());
    if let Some(s) = start {
        n = n.min(s.grid.len().saturating_sub(1));
    } else {
        n = 0;
    }
    n
}

/// Start-grid slot of rival `i` (0-based).
/// UNCERTAIN: RaceCarEntityModule::SetUpAIForMode @0x82301620 (BrnRaceCarEntityModule_Rivals.cpp)
/// is transcribed as `GetStartPosition(liOpponentIndex)`, which would put rival 0 on the player's
/// slot 0 (SetUpPlayerCarForMode reads slot 0). SetStartingGrid seats `rivals + 1` slots, i.e.
/// one per car, so rivals are placed on slots 1..=rivals here. Verify the loop's index register
/// against the ARTIST asm before trusting either reading.
pub fn rival_grid_slot(i: usize) -> usize {
    i + 1
}

/// Entity id the host must give rival `i` (and report back in `Frame::opponents`).
pub fn rival_entity(i: usize) -> EntityId {
    EntityId::new(EntityType::RaceCar as u8, (i + 1) as u16, 0)
}

/// The `OpponentSpawn` requests for an event (SetupOpponentData @0x82329348 + SetUpAIForMode
/// @0x82301620). Personality: retail takes it from the player car's `CarOpponentSet`
/// (`CarOpponent::GetPersonalityIndex`, selected by `slot.opponent_index % set count`).
/// UNCERTAIN: opponent sets are not in the Catalog, so the slot's own `personality_index` is used.
pub fn opponent_spawns(catalog: &crate::catalog::Catalog, event: &EventDef, start: Option<&EventStart>) -> Vec<OpponentSpawn> {
    opponent_spawns_for(catalog, event, start, 0)
}

/// `GameStateModule::OnPlayerCarChange`: the player car's `CarOpponentSet` (`FindCarOpponentSet`: the
/// exact rank, else the nearest lower one) names each rival's car, taken in order and wrapping.
/// HOST VALUE: the player's progression rank is not tracked here, so the highest rank's set is used.
pub fn car_opponent_set(catalog: &crate::catalog::Catalog, player_vehicle: u64) -> Option<&crate::catalog::CarOpponentSet> {
    const PLAYER_RANK: i32 = i32::MAX;
    let mut best: Option<&crate::catalog::CarOpponentSet> = None;
    for set in catalog.car_opponent_sets.iter().filter(|s| s.player_car == player_vehicle) {
        if set.rank == PLAYER_RANK {
            return Some(set);
        }
        if set.rank < PLAYER_RANK && best.map_or(true, |b| set.rank > b.rank) {
            best = Some(set);
        }
    }
    best
}

/// `opponent_spawns` with the player's vehicle, which picks the rivals' cars.
pub fn opponent_spawns_for(catalog: &crate::catalog::Catalog, event: &EventDef, start: Option<&EventStart>, player_vehicle: u64) -> Vec<OpponentSpawn> {
    let Some(s) = start else { return Vec::new() };
    let set = car_opponent_set(catalog, player_vehicle).filter(|s| !s.opponents.is_empty());
    (0..rival_count(event, Some(s)))
        .map(|i| {
            let slot = &event.grid[i];
            let (position, forward) = s.grid[rival_grid_slot(i)];
            OpponentSpawn {
                entity: rival_entity(i),
                position,
                forward,
                grid_slot: rival_grid_slot(i) as u8,
                personality: catalog.personalities.get(slot.personality_index as usize).copied().unwrap_or(Personality::default()),
                flags: slot.flags,
                vehicle: set.map(|s| s.opponents[i % s.opponents.len()].0),
            }
        })
        .collect()
}

/// The AI route request for an event's checkpoints (SetUpCheckPointsForGameMode +
/// SetupPathfinding). None when the route is empty.
pub fn opponent_route(route: &Route, event: Option<&EventDef>) -> Option<Request> {
    if route.is_empty() {
        return None;
    }
    let waypoints: Vec<Vec3> = (0..route.len()).filter_map(|i| route.gate_position(i)).collect();
    let block_sections = route
        .gates
        .iter()
        .map(|g| {
            event
                .and_then(|e| e.checkpoints.iter().find(|c| c.landmark_id as u64 == g.id || c.landmark_id == g.id as u32))
                .map(|c| c.block_sections.clone())
                .unwrap_or_default()
        })
        .collect();
    Some(Request::OpponentRoute { waypoints, block_sections, astar_type: event.map_or(0, |e| e.astar_type) })
}

/// Host value: the player's normalised progression rank used to blend each rival's slow and fast
/// catch-up graphs (`ModeManager::SetupOpponentData` takes it from the progression manager, which
/// the host does not have). 0 = slowest rivals, 1 = fastest.
pub const HOST_RANK_NORMALISED: f32 = 0.5;

/// `AIModule::SetupRaceBalancingManager` inputs for an event's rivals: per grid slot,
/// `GetInterpolatedAIBalanceGraph(slow, fast, rank)` (SLOW is A, FAST is B; the console crosses
/// the slot's two indices into that order).
pub fn race_balance(catalog: &crate::catalog::Catalog, event: &EventDef, rivals: usize, checkpoints: usize) -> Option<crate::balance::RaceBalanceSetup> {
    use crate::balance::BalanceGraph;
    if catalog.ai_balances.is_empty() {
        return None;
    }
    let graph = |i: i32| catalog.ai_balances.get(usize::try_from(i).ok()?);
    let graphs = (0..rivals)
        .map(|i| {
            let slot = &event.grid[i];
            match (graph(slot.slow_balance_graph), graph(slot.fast_balance_graph)) {
                (Some(slow), Some(fast)) => BalanceGraph::interpolate(slow, fast, HOST_RANK_NORMALISED),
                _ => BalanceGraph::default(),
            }
        })
        .collect();
    Some(crate::balance::RaceBalanceSetup { graphs, speeds: catalog.ai_section_speeds, checkpoint_count: checkpoints as i32, high_taken_down_penalty: false, sections: catalog.ai_sections.clone(), lookup: catalog.ai_lookup.clone() })
}

/// Shared per-car route tracking for Race and Burning Route. Returns the player's progress.
pub(crate) fn track_cars(route: &Route, frame: &Frame, scoring: &mut ScoringSystem, wrecked: &mut Vec<(EntityId, bool)>, out: &mut Output, allow_player_finish: bool) -> Progress {
    let total = route.len();
    let mut player_progress = Progress::None;
    let mut cars = vec![frame.player];
    cars.extend_from_slice(frame.opponents);
    for car in cars {
        let Some(r) = scoring.racer_mut(car.entity) else { continue };
        let from = r.last_position;
        r.last_position = car.position;
        // Wrecks: counted on the rising edge of the host's wrecked flag.
        let was = wrecked.iter().find(|(e, _)| *e == car.entity).map(|w| w.1).unwrap_or(false);
        if car.wrecked && !was {
            r.wrecks += 1;
            if r.is_player {
                out.notice(Notice::PlayerWrecked { count: r.wrecks });
            }
        }
        match wrecked.iter_mut().find(|(e, _)| *e == car.entity) {
            Some(w) => w.1 = car.wrecked,
            None => wrecked.push((car.entity, car.wrecked)),
        }
        if r.finished.is_some() {
            continue;
        }
        let player = r.is_player;
        let mut next = r.next_checkpoint;
        let mut p = route.advance(&mut next, from, car.position);
        r.next_checkpoint = next;
        r.distance_to_finish = route.distance_left(next, car.position);
        if p == Progress::Finished && player && !allow_player_finish {
            // BurningRoute time-up outro: the finish gate is consumed (no checkpoints remain) but
            // RaceCarFinishes returns early (ModeManager::RaceCarFinishes @0x82327DF8,
            // `E_MODE_BURNING_ROUTE && mbIsInTimeUpOutro`), so the run is never finished.
            p = Progress::None;
        }
        match p {
            Progress::Checkpoint(i) if player => out.notice(Notice::CheckpointPassed { index: i, total }),
            Progress::Finished => {
                r.distance_to_finish = 0.0;
                scoring.finish(car.entity);
            }
            _ => {}
        }
        if player {
            player_progress = p;
        }
    }
    player_progress
}

#[derive(Debug, Default)]
pub struct RaceMode {
    route: Option<Route>,
    rivals: usize,
    /// `miNumRivalsInRace` = StartRivalCount + AddRivalCount (RaceMode::Start, cached only).
    num_rivals_in_race: u32,
    /// `mfNearestPlayerDistToFinish` (RaceMode::Start seeds it; nearest the player got).
    nearest_player_dist_to_finish: f32,
    last_position: Option<u8>,
    wrecked: Vec<(EntityId, bool)>,
}

impl RaceMode {
    pub fn rivals(&self) -> usize {
        self.rivals
    }
    pub fn num_rivals_in_race(&self) -> u32 {
        self.num_rivals_in_race
    }
    pub fn nearest_player_dist_to_finish(&self) -> f32 {
        self.nearest_player_dist_to_finish
    }
}

impl GameMode for RaceMode {
    fn kind(&self) -> ModeKind {
        ModeKind::Race
    }
    fn start(&mut self, ctx: &ModeContext, scoring: &mut ScoringSystem, out: &mut Output) {
        let event = ctx.setup.event.as_ref();
        let start = ctx.setup.start.as_ref();
        let route = Route::for_event(ctx.catalog, event, ctx.setup.destination);
        self.nearest_player_dist_to_finish = KF_INVALID_RACE_DISTANCE;
        self.num_rivals_in_race = event.map_or(0, |e| e.start_rival_count as u32 + e.add_rival_count as u32);
        self.wrecked.clear();
        self.last_position = None;
        out.request(Request::GameModeFlags(flags::RACE));

        // Player: grid slot 0 (KI_PLAYER_START_GRID_SLOT).
        let mut player_pos = ctx.setup.player.position;
        if let Some(&(p, d)) = start.and_then(|s| s.grid.first()) {
            out.request(Request::PlacePlayer { position: p, forward: d });
            player_pos = p;
        }
        scoring.add_racer(ctx.setup.player.entity, true, player_pos);

        // Rivals.
        let spawns = event.map(|e| opponent_spawns_for(ctx.catalog, e, start, ctx.setup.player_vehicle)).unwrap_or_default();
        self.rivals = spawns.len();
        for s in &spawns {
            scoring.add_racer(s.entity, false, s.position);
        }
        for r in scoring.racers.iter_mut() {
            r.distance_to_finish = route.distance_left(0, r.last_position);
        }
        let rival_count = spawns.len();
        if !spawns.is_empty() {
            out.request(Request::SpawnOpponents(spawns));
            if let Some(req) = opponent_route(&route, event) {
                out.request(req);
            }
            if let Some(setup) = event.and_then(|e| race_balance(ctx.catalog, e, rival_count, route.len() as usize)) {
                out.request(Request::RaceBalance(setup));
            }
            if let Some(p) = route.gate_position(route.len().saturating_sub(1)) {
                out.request(Request::OpponentDestination { position: p });
            }
        }
        self.route = Some(route);
    }
    fn intro_seconds(&self) -> f32 {
        KF_INTRO_TIME_SECONDS
    }
    /// IntroState::OnEnter @0x823163C8: the intro is timed only online and in offline Showtime;
    /// an offline race's intro ends when the pre-event GUI finishes (game event 25 ->
    /// ModeManager::FinishOfflineModeIntro). The host's presentation owns that wait.
    fn has_timed_intro(&self) -> bool {
        false
    }
    fn countdown_seconds(&self) -> Option<f32> {
        Some(KF_RACE_COUNTDOWN_SECONDS)
    }
    fn update(&mut self, _ctx: &ModeContext, frame: &Frame, scoring: &mut ScoringSystem, out: &mut Output) {
        let Some(route) = &self.route else { return };
        track_cars(route, frame, scoring, &mut self.wrecked, out, true);
        if let Some(p) = scoring.player() {
            self.nearest_player_dist_to_finish = self.nearest_player_dist_to_finish.min(p.distance_to_finish);
        }
        let racers = scoring.racers.len() as u8;
        if racers > 1 {
            let pos = scoring.position(frame.player.entity);
            if pos.is_some() && pos != self.last_position {
                self.last_position = pos;
                out.notice(Notice::PositionChanged { position: pos.unwrap(), racers });
            }
        }
    }
    fn should_finish(&mut self, _ctx: &ModeContext, scoring: &ScoringSystem) -> Option<Outcome> {
        let p = scoring.player()?;
        p.finished.map(|f| if f.place == 1 { Outcome::Success { rank: 0 } } else { Outcome::Fail(FailReason::TargetNotReached) })
    }
    fn outro_seconds(&self) -> f32 {
        KF_RACE_OUTRO_SECONDS
    }
    fn results(&self, ctx: &ModeContext, scoring: &ScoringSystem, outcome: Outcome) -> Results {
        let mut r = Results::new(ModeKind::Race, outcome);
        r.junction_id = ctx.setup.event.as_ref().map(|e| e.junction_id);
        let player = scoring.player();
        r.time = player.and_then(|p| p.finished).map(|f| f.time);
        // FinishCurrentMode race arm: GetCarRacePosition(player) (frozen at the finish).
        let place = player.and_then(|p| p.finished).map(|f| f.place).or_else(|| scoring.position(ctx.setup.player.entity));
        r.position = place.map(|p| (p, scoring.racers.len() as u8));
        r.order = scoring.standings().iter().map(|e| e.word()).collect();
        r.wrecks = player.map_or(0, |p| p.wrecks);
        r
    }
    fn hud(&self, scoring: &ScoringSystem) -> ModeHud {
        let total = self.route.as_ref().map_or(0, |r| r.len());
        let player = scoring.player();
        ModeHud {
            position: player.and_then(|p| scoring.position(p.entity)).map(|p| (p, scoring.racers.len() as u8)),
            checkpoint: player.map(|p| (p.next_checkpoint.min(total), total)),
            label: Some("Race"),
            ..Default::default()
        }
    }
    fn cleanup(&mut self, out: &mut Output) {
        // KU_FLAG_REMOVE_RIVALS_FROM_WORLD.
        out.request(Request::RemoveOpponents);
        self.route = None;
        self.wrecked.clear();
    }
}
