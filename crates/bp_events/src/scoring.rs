//! `BrnGameState::ScoringSystem`: the shared per-event scoreboard (timer, racers, standings,
//! finish order, wrecks, idle detection). Mode-specific scoring (road rage, stunt) sits beside it
//! in `modes`.
//!
//! C++ references (D:/recomp/b5-decomp/src/GameSource/GameState/ModeManager/Scoring/):
//! - timer: BrnScoringSystem_Timer.cpp (`StartModeTimer` inlined in UpdateCurrentMode
//!   @0x82350EC8, `SetTimeLimitSeconds` @0x82310838, `IncreaseTimeLimit` @0x823109E8,
//!   `GetModeTimeRemaining` @0x82310A80, `HasModeTimeExpired` @0x82310B20,
//!   `StopModeTimer` @0x8231F590).
//! - standings: `UpdateRacePositions` @0x8232A668 + `CompareRaceCarDistances` @0x823125B8.
//! - finish: `RegisterFinishForCar` @0x8231F198.
//! - idle: `DetectPlayerStationary` @0x82320008 (BrnScoringSystem_UpdateB.cpp).
use crate::io::{CarSnapshot, Controls};
use bp_runtime::EntityId;
use glam::Vec3;

/// `HasModeTimeExpired` @0x82310B20 offsets the clock back by 0.99 s before measuring the time
/// remaining, so a mode expires 0.99 s after the HUD clock shows zero.
pub const TIME_EXPIRY_GRACE_SECONDS: f32 = 0.99;
/// `DetectPlayerStationary` @0x82320008: pedal / steering "input" threshold (all `bgt`).
pub const IDLE_INPUT_THRESHOLD: f32 = 0.1;
/// `DetectPlayerStationary` @0x82320008: `mfSpeedMPH > 2.0` counts as moving.
pub const IDLE_SPEED_MPH: f32 = 2.0;
/// `GameMode::PreWorldUpdate` @0x8232FB20 rival-visibility scan: flt_82006530 (ahead).
pub const VISIBLE_DISTANCE_AHEAD: f32 = 150.0;
/// `GameMode::PreWorldUpdate` @0x8232FB20 rival-visibility scan: flt_82004A20 (behind).
pub const VISIBLE_DISTANCE_BEHIND: f32 = 10.0;

/// Per-racer scoreboard entry (`CarData` + `CarScoreData`).
#[derive(Debug, Clone, PartialEq)]
pub struct Racer {
    pub entity: EntityId,
    pub is_player: bool,
    /// Checkpoints passed (index of the next one) == `CarData::GetCurrentCheckPoint`.
    pub next_checkpoint: u32,
    /// Remaining route distance to the finish (metres); lower is ahead. Within one checkpoint
    /// this orders exactly like the console's distance-to-next-checkpoint key.
    pub distance_to_finish: f32,
    pub finished: Option<FinishRecord>,
    pub wrecks: u32,
    pub takedowns: u32,
    pub last_position: Vec3,
    /// `maEliminatedActiveRaceCarIndexs`: eliminated cars get no race position.
    pub eliminated: bool,
}
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FinishRecord {
    /// `CarScoreData::miFinishPosition` (1-based, `++muNumCarsFinishedRace`).
    pub place: u8,
    /// Seconds from GO (`lTime - mStartTime`, single lap).
    pub time: f32,
}

/// The shared scoreboard.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ScoringSystem {
    /// Seconds since GO (`GetElapsedTime`). Counts up; frozen once the event concludes because
    /// the manager only ticks it in progress (`StopModeTimer` at FinishCurrentMode).
    pub elapsed: f32,
    /// Remaining seconds for timed modes (`mEndTime - now`, clamped at 0 for display; None =
    /// no time limit). Modes may write it directly; prefer [`ScoringSystem::set_time_limit`].
    pub time_left: Option<f32>,
    pub racers: Vec<Racer>,
    finished: u8,
    pub score: u64,
    /// Seconds the clock has been at zero (for the 0.99 s expiry grace).
    overtime: f32,
    /// `mfPlayerTimeStationary` (+23792).
    pub player_stationary_time: f32,
    /// `mfPlayerTimeWithoutInput` (+23796).
    pub player_no_input_time: f32,
    /// `GameMode::mbVisibleCars` (+179): a rival within 150 m ahead / 10 m behind this tick.
    pub rivals_visible: bool,
}
impl ScoringSystem {
    /// `ScoringSystem::ClearData` (BrnScoringSystem_Lookup.cpp): everything back to zero.
    pub fn reset(&mut self) {
        *self = Self::default();
    }
    pub fn add_racer(&mut self, entity: EntityId, is_player: bool, position: Vec3) {
        self.racers.push(Racer {
            entity,
            is_player,
            next_checkpoint: 0,
            distance_to_finish: f32::MAX,
            finished: None,
            wrecks: 0,
            takedowns: 0,
            last_position: position,
            eliminated: false,
        });
    }
    pub fn racer(&self, entity: EntityId) -> Option<&Racer> {
        self.racers.iter().find(|r| r.entity == entity)
    }
    pub fn racer_mut(&mut self, entity: EntityId) -> Option<&mut Racer> {
        self.racers.iter_mut().find(|r| r.entity == entity)
    }
    pub fn player(&self) -> Option<&Racer> {
        self.racers.iter().find(|r| r.is_player)
    }
    pub fn player_mut(&mut self) -> Option<&mut Racer> {
        self.racers.iter_mut().find(|r| r.is_player)
    }

    // ---- timer -------------------------------------------------------------------------------

    /// `SetTimeLimitSeconds` @0x82310838: deadline = start + `seconds` (call at/after GO; the
    /// console applies per-mode limits on the timer-start latch, i.e. at GO).
    pub fn set_time_limit(&mut self, seconds: f32) {
        self.time_left = Some((seconds - self.elapsed).max(0.0));
        self.overtime = 0.0;
    }
    /// `IncreaseTimeLimit` @0x823109E8: push the deadline back.
    pub fn increase_time_limit(&mut self, seconds: f32) {
        if let Some(t) = self.time_left.as_mut() {
            // Remaining is `end - now`; overtime below zero is part of that signed value.
            let signed = *t - self.overtime + seconds;
            *t = signed.max(0.0);
            self.overtime = (-signed).max(0.0);
        }
    }
    /// `ClearTimeLimit`.
    pub fn clear_time_limit(&mut self) {
        self.time_left = None;
        self.overtime = 0.0;
    }
    /// `IsTimeLimitActive`.
    pub fn has_time_limit(&self) -> bool {
        self.time_left.is_some()
    }
    /// `HasModeTimeExpired` @0x82310B20: `end - (now - 0.99) <= 0`. False with no limit.
    pub fn time_expired(&self) -> bool {
        match self.time_left {
            Some(t) => t - self.overtime + TIME_EXPIRY_GRACE_SECONDS <= 0.0,
            None => false,
        }
    }
    /// Advance the clock by `dt`; returns true on the tick [`ScoringSystem::time_expired`] first
    /// becomes true (0.99 s after the displayed time reaches zero).
    pub fn tick_timer(&mut self, dt: f32) -> bool {
        let was = self.time_expired();
        self.elapsed += dt;
        if let Some(t) = self.time_left.as_mut() {
            if *t > 0.0 {
                self.overtime = 0.0;
            }
            let rem = *t - dt;
            if rem < 0.0 {
                self.overtime += -rem.max(-dt);
            }
            *t = rem.max(0.0);
        }
        !was && self.time_expired()
    }

    // ---- finish / standings ----------------------------------------------------------------

    /// `RegisterFinishForCar` @0x8231F198 (single lap): idempotent per racer. Returns its place.
    pub fn finish(&mut self, entity: EntityId) -> Option<u8> {
        let elapsed = self.elapsed;
        let next = self.finished + 1;
        let r = self.racers.iter_mut().find(|r| r.entity == entity)?;
        if let Some(f) = r.finished {
            return Some(f.place);
        }
        r.finished = Some(FinishRecord { place: next, time: elapsed });
        self.finished = next;
        Some(next)
    }
    /// `muNumCarsFinishedRace`.
    pub fn cars_finished(&self) -> u8 {
        self.finished
    }
    /// `SetPlayerEliminated` @0x823267A0: the car leaves the standings.
    ///
    /// C++ caller audit (b5-decomp `BrnScoringSystem_Standings.cpp:233`, `BrnModeManager_UpdateMode.cpp:1095`):
    /// the ONLY caller is `ModeManager::HandleOnlineTeamTakedowns`, reached only in
    /// `E_MODE_ONLINE_ROAD_RAGE` (11), where a red-team takedown of a blue-team car eliminates it.
    /// Offline Road Rage (3), Race and Burning Route never call it, so this has no offline caller.
    /// Offline free-burn rival removal is a different path (`ShutdownFinishedAction`, action 121 ->
    /// `RaceCarEntityModule::RemoveRaceCar`, world removal, no scoring change).
    /// The C++ body also stamps the eliminator index (+0x60), raises the eliminated flag (+0xD9),
    /// freezes distance-to-finish (+0x48) and bumps the eliminator's tally (+0x64); this port only
    /// sets the `eliminated` flag.
    pub fn eliminate(&mut self, entity: EntityId) {
        if let Some(r) = self.racer_mut(entity) {
            r.eliminated = true;
        }
    }
    /// Current standings, best first (`UpdateRacePositions` @0x8232A668 sorted with
    /// `CompareRaceCarDistances` @0x823125B8): lower finish position first (unfinished cars hold
    /// the ClearData seed 9, so they sort after every finisher), then more checkpoints reached,
    /// then less distance to go. Eliminated cars are skipped.
    pub fn standings(&self) -> Vec<EntityId> {
        let mut v: Vec<&Racer> = self.racers.iter().filter(|r| !r.eliminated).collect();
        v.sort_by(|a, b| match (a.finished, b.finished) {
            (Some(x), Some(y)) => x.place.cmp(&y.place),
            (Some(_), None) => std::cmp::Ordering::Less,
            (None, Some(_)) => std::cmp::Ordering::Greater,
            (None, None) => b
                .next_checkpoint
                .cmp(&a.next_checkpoint)
                .then(a.distance_to_finish.total_cmp(&b.distance_to_finish)),
        });
        v.into_iter().map(|r| r.entity).collect()
    }
    /// 1-based race position of `entity` (`GetCarRacePosition`).
    pub fn position(&self, entity: EntityId) -> Option<u8> {
        self.standings().iter().position(|&e| e == entity).map(|p| p as u8 + 1)
    }

    // ---- idle / visibility -------------------------------------------------------------------

    /// `DetectPlayerStationary` @0x82320008, run by the manager while an event is in progress
    /// (WorldTick @0x8234AF98: in progress or no mode, never while merely prepared). Both timers
    /// advance, then: crashing / airborne / boosting / brake > 0.1 / gas > 0.1 reset both; speed
    /// > 2 mph resets the stationary timer; |steer| > 0.1 resets the no-input timer.
    pub fn detect_player_stationary(&mut self, player: &CarSnapshot, controls: &Controls, dt: f32) {
        self.player_stationary_time += dt;
        self.player_no_input_time += dt;
        let airborne = player.wheels_on_ground == 0;
        if player.crashing || airborne || player.boosting || controls.boost || controls.brake > IDLE_INPUT_THRESHOLD || controls.accelerate > IDLE_INPUT_THRESHOLD {
            self.player_stationary_time = 0.0;
            self.player_no_input_time = 0.0;
        }
        if player.speed_mph() > IDLE_SPEED_MPH {
            self.player_stationary_time = 0.0;
        }
        if controls.steer.abs() > IDLE_INPUT_THRESHOLD {
            self.player_no_input_time = 0.0;
        }
    }
    /// `ResetPlayerNoInputTime` + `ResetPlayerStationaryTime`.
    pub fn reset_idle_timers(&mut self) {
        self.player_stationary_time = 0.0;
        self.player_no_input_time = 0.0;
    }
    /// The `mbVisibleCars` scan of `GameMode::PreWorldUpdate` @0x8232FB20: any other active car
    /// with `dot(playerForward, delta) >= 0` closer than 150 m, or behind and closer than 10 m.
    pub fn update_rivals_visible(&mut self, player: &CarSnapshot, others: &[CarSnapshot]) {
        let fwd = player.forward();
        self.rivals_visible = others.iter().filter(|o| o.entity != player.entity).any(|o| {
            let d = o.position - player.position;
            let limit = if fwd.dot(d) >= 0.0 { VISIBLE_DISTANCE_AHEAD } else { VISIBLE_DISTANCE_BEHIND };
            d.length() < limit
        });
    }
}
