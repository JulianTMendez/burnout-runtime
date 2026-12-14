//! `BrnGameState::RoadRageMode` (BrnRoadRageMode.cpp) together with the road-rage pieces of the
//! shared scorer it relies on: `RoadRageModeScoring` (BrnRoadRageModeScoring.cpp), the road-rage
//! crash allowance of `ScoringSystem` (BrnScoringSystem_RoadRage.cpp / _Timer.cpp), and the
//! road-rage arms of `ModeManager` (SetupGameMode, UpdateCurrentMode, FinishCurrentMode,
//! GetRoadRageTakedownTarget). Owner: road-rage track (agent 3). See
//! `research/events/track3_road_rage.md`.
//!
//! Rules, as the console runs them:
//! - Tuning comes from the player's career rank (`ProgressionRankData`), NOT from the event's
//!   `RaceEventData` (whose rank scores / extension time are zero for road rage in retail data).
//! - Every takedown the player scores counts (any `ETakedownType`), while the mode timer runs and
//!   has not expired. Every takedown adds `extension_time + 3` seconds.
//! - Reaching the target does NOT end the event. It ends on time-up (+3 s time-up outro), when
//!   the player is totalled (crash allowance spent, +0.1 s), or when the player sits still without
//!   input (ShouldFinish). The outcome is always `takedowns >= target`.
use crate::catalog::{ProgressionRank, Personality};
use crate::io::{FailReason, Frame, Notice, OpponentSpawn, Output, Request};
use crate::mode::{GameMode, ModeContext, ModeHud, ModeKind, Outcome};
use crate::results::Results;
use crate::scoring::ScoringSystem;
use bp_runtime::{EntityId, EntityType, Event, TickEvent, PLAYER};

/// `GameModeParams::KU_FLAG_*` (BrnGameModeParams.h) and the road-rage set.
pub mod flags {
    pub const SET_CARS_TO_START_GRID: u64 = 0x0000_0001;
    pub const REMOVE_RIVALS_FROM_WORLD: u64 = 0x0000_0002;
    pub const WRAP_AI_CARS_WHEN_OUT_OF_RANGE: u64 = 0x0000_0020;
    pub const CLEAR_NEARBY_TRAFFIC: u64 = 0x0000_0800;
    pub const AI_DRIVE_BY_START: u64 = 0x0000_4000;
    pub const SET_ALL_CARS_TO_STARTING_AI_CONTROL: u64 = 0x0001_0000;
    pub const DISABLE_UPCOMING_ROAD_SIGNS: u64 = 0x0010_0000;
    pub const DISABLE_AFTERTOUCH_TDS: u64 = 0x0020_0000;
    pub const ROLLING_START: u64 = 0x0400_0000;
    pub const AI_PERSISTENT_DAMAGE: u64 = 0x4000_0000;
    pub const AI_RESET_ON_TRACK_BEHIND: u64 = 0x8000_0000;
    /// BrnRoadRageMode.cpp RoadRageMode::Start @0x82330A20 `oris 0xC431 / ori 0x4823`.
    pub const ROAD_RAGE: u64 = SET_CARS_TO_START_GRID
        | REMOVE_RIVALS_FROM_WORLD
        | WRAP_AI_CARS_WHEN_OUT_OF_RANGE
        | CLEAR_NEARBY_TRAFFIC
        | AI_DRIVE_BY_START
        | SET_ALL_CARS_TO_STARTING_AI_CONTROL
        | DISABLE_UPCOMING_ROAD_SIGNS
        | DISABLE_AFTERTOUCH_TDS
        | ROLLING_START
        | AI_PERSISTENT_DAMAGE
        | AI_RESET_ON_TRACK_BEHIND;
}

// ---- RoadRageMode::Start @0x82330678 -------------------------------------------------------
/// BrnRoadRageMode.cpp KI_MIN_ROAD_RAGE_RIVAL_COUNT (`lfs flt_82020F98` == 5.0f @0x82330914).
const MIN_RIVAL_COUNT: i32 = 5;
/// BrnRoadRageMode.cpp KI_MAX_ROAD_RAGE_RIVAL_COUNT (`li r28, 7` @0x8233090C).
const MAX_RIVAL_COUNT: i32 = 7;
/// BrnRoadRageMode.cpp KF_RIVAL_COUNT_RANK_SPAN (`lfs flt_82020F90` == 3.0f @0x82330910).
const RIVAL_COUNT_RANK_SPAN: f32 = 3.0;
/// BrnRoadRageMode.cpp KI_ROAD_RAGE_RIVALS_AT_START (`stw r28(7), 0xC0` @0x823309DC) and
/// KI_ROAD_RAGE_RIVALS_AT_START_LINE (@0x82315FD0).
const RIVALS_AT_START: i32 = 7;

// ---- RoadRageMode::ShouldFinish @0x82315D60 ------------------------------------------------
/// `lfs flt_820211D4` == 4.0f @0x82315D6C.
const MAX_NO_INPUT_TIME_FOR_MODE_FINISH: f32 = 4.0;
/// `lfs flt_82020F90` == 3.0f @0x82315D80.
const MAX_STATIONARY_TIME_FOR_MODE_FINISH: f32 = 3.0;

// ---- ScoringSystem::DetectPlayerStationary @0x82320008 --------------------------------------
/// The three compare literals 0.1 (brake / gas / steering) and 2.0 (mph).
const IDLE_PEDAL_THRESHOLD: f32 = 0.1;
const IDLE_SPEED_MPH: f32 = 2.0;

// ---- RoadRageMode::UpdateMaxActiveCars @0x82315E58 -----------------------------------------
/// KF_BROADCAST_MADNESS_TRESHOLD, image @0x820211FC == 0.0025f.
const BROADCAST_MADNESS_THRESHOLD: f32 = 0.0025;
/// KF_EARLY/LATE_RANK_MAX_MADNESS, @0x82021208 == 0.1f, @0x8202120C == 1.0f.
const EARLY_RANK_MAX_MADNESS: f32 = 0.1;
const LATE_RANK_MAX_MADNESS: f32 = 1.0;
/// KF_POST_TARGET_TAKEDOWN_MADNESS_INCREASE, @0x82021210 == 0.4f.
const POST_TARGET_TAKEDOWN_MADNESS_INCREASE: f32 = 0.4;
/// KF_EARLY/LATE_TIME_TO_REACH_MAX_MADNESS, @0x82021214 == 30.0f, @0x82021218 == 10.0f.
const EARLY_TIME_TO_REACH_MAX_MADNESS: f32 = 30.0;
const LATE_TIME_TO_REACH_MAX_MADNESS: f32 = 10.0;
/// `lfs flt_820054D0` == 7.0f @0x82315F7C (allowed-rivals lerp origin).
const MAX_RIVAL_COUNT_F: f32 = 7.0;

// ---- RoadRageMode::UpdateHiddenRivals @0x82315DC0 / OnPlayerInShortCut @0x823160A0 ----------
/// KF_MAX_HIDDEN_TIME / KF_MIN_HIDDEN_TIME, @0x82021200 == 0.5f, @0x82021204 == 0.0f.
const MAX_HIDDEN_TIME: f32 = 0.5;
const MIN_HIDDEN_TIME: f32 = 0.0;
/// KF_HIDE_TIME_IF_PLAYER_IN_SHORTCUT, `lis r9, 0x40A0` == 5.0f @0x823160A4.
const HIDE_TIME_IF_PLAYER_IN_SHORTCUT: f32 = 5.0;
/// `mfHiddenTime[8]` / `mtctr 8`: one timer per active race-car index.
const ACTIVE_RACE_CARS: usize = 8;

// ---- RoadRageModeScoring::IncrementPlayerNumTakedowns @0x823445D0 ---------------------------
/// KU_TAKEDOWN_COVER_TIME, `addi r11, r11, 3` @0x82344698.
const TAKEDOWN_COVER_TIME: u32 = 3;
/// `muRoadRageTriggerExtension = 1` in the inlined Prepare, ModeManager::SetupGameMode
/// `sth r15(1), 0x4B48` @0x8234B588..0x8234B5C4: every takedown triggers an extension.
const TRIGGER_EXTENSION: u32 = 1;

// ---- ScoringSystem::HasModeTimeExpired @0x82310B20 -----------------------------------------
/// The deadline is measured against `now - 0.99 s`: the mode expires 0.99 s after the clock
/// reaches zero.
const EXPIRY_GRACE: f32 = 0.99;

// ---- ModeManager::UpdateCurrentMode @0x82350EC8 (BrnModeManager_UpdateMode.cpp:97-98) --------
/// KF_PLAYER_TOTALLED_GRACE_SECONDS.
const PLAYER_TOTALLED_GRACE_SECONDS: f32 = 0.1;
/// KF_TIME_UP_OUTRO_SECONDS.
const TIME_UP_OUTRO_SECONDS: f32 = 3.0;

// ---- ModeManager::GetCountdownTimeForMode (BrnModeManager_Finish.cpp KAF_COUNTDOWN_TIME_FOR_MODE[3])
/// 0x40533333 == 3.3f.
const COUNTDOWN_SECONDS: f32 = 3.3;

// ---- GameMode::CalculateMaxPlayerWrecks @0x82315BD8 (BrnGameMode.cpp:44-50) ------------------
const HIGHEST_WEAKEST_CAR_STRENGTH: u8 = 2;
const HIGHEST_WEAK_CAR_STRENGTH: u8 = 3;
const HIGHEST_MEDIUM_CAR_STRENGTH: u8 = 7;
const NUM_WEAKEST_CAR_CRASHES: u32 = 2;
const NUM_WEAK_CAR_CRASHES: u32 = 3;
const NUM_MEDIUM_CAR_CRASHES: u32 = 4;
const NUM_STRONG_CAR_CRASHES: u32 = 5;
/// UNCERTAIN: the player's car strength (`VehicleListEntry` gameplay byte +0x9B,
/// `GetStrengthStat`) is not in the event layer's inputs (Frame carries only the CgsID and
/// `bp_vehicle::parse_vehicle_list` does not decode it). When the host does not supply it we
/// assume a medium car (strength 4..=7 -> 4 wrecks). Not a retail value.
const UNKNOWN_STRENGTH_WRECKS: u32 = NUM_MEDIUM_CAR_CRASHES;

/// `RoadRageModeScoring::GetRoadRageTakedownTarget` index into `wins_to_rank_up`
/// (`GetRankThresholdForEvent` case E_MODE_ROAD_RAGE -> rank+0x62).
const ROAD_RAGE_WINS_INDEX: usize = 2;

/// The six retail `ProgressionRankData` records, read from build/game_official/PROGRESSION.DAT
/// (resource at 0x70, ranks at +96, stride 112) through the BrnProgressionRankData.h layout.
/// Only the fields a mode reads. Used when the catalog carries no parsed ranks.
pub const RETAIL_RANKS: [ProgressionRank; 6] = [
    rank(0.50, 0.25, 0.0, 3, 180, 5, [0, 0, 0, 0]),
    rank(0.70, 0.30, 0.5, 6, 210, 5, [4, 4, 3, 3]),
    rank(0.80, 0.40, 0.5, 10, 240, 5, [10, 8, 6, 6]),
    rank(0.90, 0.45, 0.5, 15, 270, 5, [18, 12, 11, 11]),
    rank(0.95, 0.50, 0.5, 20, 300, 5, [35, 17, 19, 17]),
    rank(1.00, 0.60, 1.0, 30, 330, 5, [70, 22, 35, 35]),
];
const fn rank(race: f32, road_rage: f32, large: f32, target: u16, time: u16, ext: u16, wins: [u8; 4]) -> ProgressionRank {
    ProgressionRank {
        traffic_density_race: race,
        traffic_density_road_rage: road_rage,
        large_vehicle_probability: large,
        road_rage_takedown_target: target,
        road_rage_time: time,
        road_rage_extension_time: ext,
        race_rivals: 7,
        road_rage_rivals: 7,
        wins_to_rank_up: wins,
    }
}

/// The player-profile inputs road rage needs (`Profile::GetNumRankWinsForGameMode(ROAD_RAGE)`,
/// the player car's strength stat, `CarData::mfUnlockDeformedAmount > 0`). The host owns the
/// profile; until the manager threads it through `ModeSetup`, [`crate::mode::create`] uses the
/// default (a fresh career: rank 0, unknown car).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct RoadRageProfile {
    pub rank_wins: u32,
    /// `VehicleListEntry::GetStrengthStat()` of the player's car.
    pub player_strength: Option<u8>,
    /// The car is carrying unlock deformation: one crash less (ScoringSystem::ReducePlayerDurability,
    /// ModeManager::StartGameMode @0x8234FF80).
    pub unlock_deformed: bool,
}

/// Everything Start / SetupGameMode derive from the rank before the run.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RoadRageTuning {
    pub rank: usize,
    pub rank_ratio: f32,
    pub takedown_target: u32,
    /// `mfModeTimeLimit` = `muRoadRageTime`.
    pub time_limit: f32,
    /// `muRoadRageExtensionTime` (the HUD figure; the clock gets +3 s cover on top).
    pub extension_time: u32,
    pub rivals: u32,
    /// Multiplies the event's traffic density (`mfTrafficDensityRoadRage`).
    pub traffic_scale: f32,
    pub max_wrecks: u32,
}
impl RoadRageTuning {
    pub fn resolve(ranks: &[ProgressionRank], profile: &RoadRageProfile) -> Self {
        let ranks = if ranks.is_empty() { &RETAIL_RANKS[..] } else { ranks };
        let r = rank_for_mode(ranks, profile.rank_wins);
        let ratio = rank_ratio(ranks, profile.rank_wins);
        let data = &ranks[r];
        let mut max_wrecks = profile.player_strength.map_or(UNKNOWN_STRENGTH_WRECKS, max_player_wrecks);
        if profile.unlock_deformed {
            // ReducePlayerDurability asserts the allowance stays > 0; never go below one crash.
            max_wrecks = max_wrecks.saturating_sub(1).max(1);
        }
        Self {
            rank: r,
            rank_ratio: ratio,
            takedown_target: takedown_target(ranks, profile.rank_wins),
            time_limit: data.road_rage_time as f32,
            extension_time: data.road_rage_extension_time as u32,
            rivals: rival_count(ratio, data.road_rage_rivals),
            traffic_scale: data.traffic_density_road_rage,
            max_wrecks,
        }
    }
}

fn wins_threshold(ranks: &[ProgressionRank], r: usize) -> f32 {
    ranks[r].wins_to_rank_up[ROAD_RAGE_WINS_INDEX] as f32
}

/// `ProgressionManager::GetProgressionRankForGameMode` (BrnProgressionManager.cpp, X360 per
/// banner): climb from rank 1 while the wins reach the next rank's threshold, then step back.
pub fn rank_for_mode(ranks: &[ProgressionRank], wins: u32) -> usize {
    let n = ranks.len();
    let mut r = 1;
    while r < n && wins as f32 >= wins_threshold(ranks, r) {
        r += 1;
    }
    r.saturating_sub(1)
}

/// `ProgressionManager::GetProgressionRankForGameModeNormalised` @0x8237BE10.
pub fn rank_ratio(ranks: &[ProgressionRank], wins: u32) -> f32 {
    let max_rank = ranks.len().saturating_sub(1) as f32;
    let r = rank_for_mode(ranks, wins);
    if r as f32 >= max_rank {
        return 1.0; // flt_82001C98
    }
    let (low, high) = (wins_threshold(ranks, r), wins_threshold(ranks, r + 1));
    let per_rank = 100.0 / max_rank; // flt_820049E0 == 100.0f
    let span = high - low;
    // Host guard: retail thresholds strictly increase; equal thresholds would divide by zero.
    let within = if span > 0.0 { (wins as f32 - low) * (per_rank / span) } else { 0.0 };
    let mut percent = within + per_rank * r as f32;
    if percent > 0.0 {
        percent *= 0.01; // flt_82029F24
    }
    percent
}

/// `ModeManager::GetRoadRageTakedownTarget` @0x82327518: the rank's target, interpolated toward
/// the next rank's by the wins inside this rank, rounded half up; flat at the last rank.
pub fn takedown_target(ranks: &[ProgressionRank], wins: u32) -> u32 {
    let last = ranks.len() - 1;
    let r = rank_for_mode(ranks, wins);
    if r >= last {
        return ranks[last].road_rage_takedown_target as u32;
    }
    let this = ranks[r].road_rage_takedown_target as f32;
    let next = ranks[r + 1].road_rage_takedown_target as f32;
    let (low, high) = (wins_threshold(ranks, r), wins_threshold(ranks, r + 1));
    let ratio = if high > low { (wins as f32 - low) / (high - low) } else { 0.0 };
    ((next - this) * ratio + this + 0.5).floor() as u32
}

/// `GameMode::CalculateMaxPlayerWrecks` @0x82315BD8.
pub fn max_player_wrecks(strength: u8) -> u32 {
    if strength <= HIGHEST_WEAKEST_CAR_STRENGTH {
        NUM_WEAKEST_CAR_CRASHES
    } else if strength <= HIGHEST_WEAK_CAR_STRENGTH {
        NUM_WEAK_CAR_CRASHES
    } else if strength > HIGHEST_MEDIUM_CAR_STRENGTH {
        NUM_STRONG_CAR_CRASHES
    } else {
        NUM_MEDIUM_CAR_CRASHES
    }
}

/// RoadRageMode::Start @0x823308FC..0x82330950: `(s32)(ratio * 3 + 5)`, clamped to 7, then to the
/// rank's `muRoadRageRivalsNumber`.
pub fn rival_count(rank_ratio: f32, rank_rivals: u8) -> u32 {
    let mut n = (rank_ratio * RIVAL_COUNT_RANK_SPAN + MIN_RIVAL_COUNT as f32) as i32;
    n = n.min(MAX_RIVAL_COUNT);
    if n >= rank_rivals as i32 {
        n = rank_rivals as i32;
    }
    n.max(0) as u32
}

fn lerp(from: f32, to: f32, t: f32) -> f32 {
    (to - from) * t + from
}

/// Why the run is about to finish (the `PlayerFinishedModeEvent` flags).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum EndCause {
    TimedOut,
    CarDestroyed,
    /// ShouldFinish: the player stopped and let go of the pad.
    Stopped,
}

#[derive(Debug, Default)]
pub struct RoadRageMode {
    profile: RoadRageProfile,
    tuning: Option<RoadRageTuning>,

    // ---- RoadRageModeScoring --------------------------------------------------------------
    takedowns: u32,
    takedowns_for_next_extension: u32,
    target: u32,
    active: bool,
    /// (victim word, tick) of every credit already counted.
    credited: Vec<(u32, u64)>,

    // ---- ScoringSystem road-rage state ----------------------------------------------------
    /// `mStartTime` / `mEndTime`, in `ScoringSystem::elapsed` seconds. None until GO.
    deadline: Option<f32>,
    wrecks: u32,
    max_wrecks: u32,
    totalled: bool,
    totalled_time: f32,
    /// `mbIsInTimeUpOutro` / `mfTimeUpStateTimer`.
    time_up_timer: Option<f32>,
    stationary_time: f32,
    no_input_time: f32,
    /// One wreck per crash life: latched on the first crash/wreck event, cleared by CarReset.
    player_down: bool,
    end: Option<EndCause>,

    // ---- RoadRageMode members (DWARF BrnRoadRageMode.h:111-124) ----------------------------
    rivals: Vec<EntityId>,
    num_rivals: i32,
    transmitted_rivals: i32,
    allowed_rivals: i32,
    madness: f32,
    madness_ratio: f32,
    hidden_time: [f32; ACTIVE_RACE_CARS],
    update_rivals: bool,
    update_madness: bool,
    madness_broadcast_level: f32,
    rank_ratio: f32,
}

impl RoadRageMode {
    pub fn with_profile(profile: RoadRageProfile) -> Self {
        Self { profile, ..Self::default() }
    }
    pub fn tuning(&self) -> Option<&RoadRageTuning> {
        self.tuning.as_ref()
    }
    pub fn takedowns(&self) -> u32 {
        self.takedowns
    }
    pub fn target(&self) -> u32 {
        self.target
    }
    pub fn wrecks(&self) -> (u32, u32) {
        (self.wrecks, self.max_wrecks)
    }
    pub fn madness(&self) -> f32 {
        self.madness
    }
    /// Seconds on the mode clock (negative once past the deadline, until expiry).
    pub fn time_remaining(&self, scoring: &ScoringSystem) -> Option<f32> {
        self.deadline.map(|d| d - scoring.elapsed)
    }
    /// `HasBeatenRoadRageTarget` (FinishCurrentMode @0x8234BBB4, signed `>=`).
    pub fn has_beaten_target(&self) -> bool {
        self.takedowns >= self.target
    }

    /// `ScoringSystem::HasModeTimeExpired` @0x82310B20.
    fn time_expired(&self, scoring: &ScoringSystem) -> bool {
        self.deadline.is_some_and(|d| d - (scoring.elapsed - EXPIRY_GRACE) <= 0.0)
    }

    /// `RoadRageMode::OnPlayerInShortCut` @0x823160A0. No host signal drives this yet.
    pub fn on_player_in_shortcut(&mut self) {
        self.hidden_time = [HIDE_TIME_IF_PLAYER_IN_SHORTCUT; ACTIVE_RACE_CARS];
        self.update_rivals = true;
    }
    /// `HandleGameEvents` id 40 (RACE_CAR_NEEDS_HIDING) @0x82315FF8. No host signal drives this yet.
    pub fn hide_rival(&mut self, active_index: usize, seconds: f32) {
        if let Some(t) = self.hidden_time.get_mut(active_index) {
            *t = seconds;
            self.update_rivals = true;
        }
    }

    /// `RoadRageModeScoring::IncrementPlayerNumTakedowns` @0x823445D0.
    fn increment_player_takedowns(&mut self, scoring: &mut ScoringSystem, out: &mut Output) {
        if !self.active || self.deadline.is_none() || self.time_expired(scoring) {
            return;
        }
        self.takedowns += 1;
        self.takedowns_for_next_extension += 1;
        if let Some(p) = scoring.player_mut() {
            p.takedowns = self.takedowns;
        }
        // == target posts PlayerReachedRoadRageTarget (action 103); the HUD notice carries it.
        out.notice(Notice::Takedown { count: self.takedowns, target: self.target });
        // The medal ladder (`meCurrentMedalAchieved == GOLD -> return`, CheckRoadRageMedalAwarded)
        // is inert for offline road rage: the timer start's SetTimeLimitSeconds @0x82310838 resets
        // target and achieved to NONE, and mauiMedalScores[NONE] is never reached, so achieved never
        // becomes GOLD and the takedown target never moves. Reproduced by omission.
        if self.takedowns_for_next_extension >= TRIGGER_EXTENSION {
            let ext = self.tuning.map_or(0, |t| t.extension_time);
            if let Some(d) = self.deadline.as_mut() {
                // IncreaseTimeLimit((f32)(u32)(muRoadRageExtensionTime + 3)).
                *d += (ext + TAKEDOWN_COVER_TIME) as f32;
            }
            // HUDMessageRoadRageTimeExtensionAction (255) carries the extension WITHOUT the cover
            // seconds. The console posts it twice back to back; one notice here.
            out.notice(Notice::TimeExtended { seconds: ext as f32 });
            self.takedowns_for_next_extension = 0;
        }
    }

    /// `ScoringSystem::OnRoadRagePlayerCrashed` @0x823444B0.
    fn on_player_crashed(&mut self, scoring: &mut ScoringSystem, out: &mut Output) {
        self.wrecks += 1;
        if let Some(p) = scoring.player_mut() {
            p.wrecks = self.wrecks;
        }
        // `extsb` of max - current: the console compares a signed byte against 1 and 0.
        let remaining = self.max_wrecks as i64 - self.wrecks as i64;
        out.notice(Notice::PlayerWrecked { count: self.wrecks });
        if remaining == 0 {
            self.totalled = true;
        }
    }

    /// `RoadRageMode::UpdateMaxActiveCars` @0x82315E58.
    fn update_max_active_cars(&mut self, dt: f32) {
        let time_to_max = lerp(EARLY_TIME_TO_REACH_MAX_MADNESS, LATE_TIME_TO_REACH_MAX_MADNESS, self.rank_ratio);
        let mut ratio = dt / time_to_max + self.madness_ratio;
        if 1.0 - ratio < 0.0 {
            ratio = 1.0;
        }
        self.madness_ratio = ratio;
        let mut max_madness = lerp(EARLY_RANK_MAX_MADNESS, LATE_RANK_MAX_MADNESS, self.rank_ratio);
        let past_target = self.takedowns as i64 - self.target as i64;
        if past_target > 0 {
            max_madness += past_target as f32 * POST_TARGET_TAKEDOWN_MADNESS_INCREASE;
            if 1.0 - max_madness < 0.0 {
                max_madness = 1.0;
            }
        }
        self.madness = ratio * max_madness;
        if (self.madness - self.madness_broadcast_level).abs() > BROADCAST_MADNESS_THRESHOLD {
            self.madness_broadcast_level = self.madness;
            self.update_madness = true;
        }
        // In progress: lerp from 7 to rivals + 1 on the madness ratio (fctiwz truncation).
        self.allowed_rivals = lerp(MAX_RIVAL_COUNT_F, (self.num_rivals + 1) as f32, self.madness_ratio) as i32;
        if self.allowed_rivals != self.transmitted_rivals {
            self.update_rivals = true;
            self.transmitted_rivals = self.allowed_rivals;
        }
    }

    /// `RoadRageMode::UpdateHiddenRivals` @0x82315DC0.
    fn update_hidden_rivals(&mut self, dt: f32) {
        let cap = lerp(MAX_HIDDEN_TIME, MIN_HIDDEN_TIME, self.madness);
        for t in self.hidden_time.iter_mut() {
            if *t > 0.0 {
                if *t > cap {
                    *t = cap;
                }
                *t -= dt;
                if *t <= 0.0 {
                    self.update_rivals = true;
                }
            }
        }
    }

    /// `RoadRageMode::BroadcastEventsToRivals` @0x82344798. Active race-car index 0 is the player;
    /// rival `k` (0-based spawn order) is index `k + 1`.
    fn broadcast_events_to_rivals(&mut self, out: &mut Output) {
        if self.update_rivals {
            for index in 0..=self.num_rivals.max(0) as usize {
                let Some(&entity) = index.checked_sub(1).and_then(|k| self.rivals.get(k)) else { continue };
                let hidden = self.hidden_time.get(index).copied().unwrap_or(0.0);
                let allowed = hidden <= 0.0 && (index as i32) < self.allowed_rivals;
                out.request(Request::OpponentAllowed { entity, allowed });
            }
            self.update_rivals = false;
        } else if self.update_madness {
            for &entity in &self.rivals {
                out.request(Request::OpponentMadness { entity, madness: self.madness });
            }
            self.madness_broadcast_level = self.madness;
            self.update_madness = false;
        }
    }

    /// `ScoringSystem::DetectPlayerStationary` @0x82320008, from the frame's player snapshot and
    /// mapped controls.
    fn detect_player_stationary(&mut self, frame: &Frame) {
        let p = &frame.player;
        let c = &frame.controls;
        self.stationary_time += frame.dt;
        self.no_input_time += frame.dt;
        let airborne = p.wheels_on_ground == 0;
        if p.crashing || p.wrecked || airborne || p.boosting || c.brake > IDLE_PEDAL_THRESHOLD || c.accelerate > IDLE_PEDAL_THRESHOLD {
            self.stationary_time = 0.0;
            self.no_input_time = 0.0;
        }
        if p.speed_mph() > IDLE_SPEED_MPH {
            self.stationary_time = 0.0;
        }
        if c.steer.abs() > IDLE_PEDAL_THRESHOLD {
            self.no_input_time = 0.0;
        }
    }

    fn outcome(&self, cause: EndCause) -> Outcome {
        // GetPlayersFinishPosition / FinishCurrentMode road-rage arm: passed iff target beaten.
        if self.has_beaten_target() {
            Outcome::Success { rank: 0 }
        } else {
            Outcome::Fail(match cause {
                EndCause::TimedOut => FailReason::TimeUp,
                EndCause::CarDestroyed => FailReason::TooManyWrecks,
                EndCause::Stopped => FailReason::TargetNotReached,
            })
        }
    }
}

fn is_race_car(word: u32) -> bool {
    let id = EntityId::from_word(word);
    id.owner() == EntityType::RaceCar as u8 && id.part() == 0
}

impl GameMode for RoadRageMode {
    fn kind(&self) -> ModeKind {
        ModeKind::RoadRage
    }

    /// `RoadRageMode::Start` @0x82330678 + `ModeManager::SetupGameMode`'s road-rage arm
    /// @0x8234B544..0x8234B5D8.
    fn start(&mut self, ctx: &ModeContext, scoring: &mut ScoringSystem, out: &mut Output) {
        let profile = self.profile;
        *self = Self::with_profile(profile);
        let tuning = RoadRageTuning::resolve(&ctx.catalog.ranks, &profile);
        self.tuning = Some(tuning);
        self.rank_ratio = tuning.rank_ratio;
        self.target = tuning.takedown_target;
        self.max_wrecks = tuning.max_wrecks;
        self.active = true;
        self.num_rivals = tuning.rivals as i32;
        self.transmitted_rivals = 0;
        self.allowed_rivals = RIVALS_AT_START;
        self.update_rivals = true;
        self.update_madness = true;

        scoring.add_racer(ctx.setup.player.entity, true, ctx.setup.player.position);

        let base_density = ctx.setup.event.as_ref().map_or(1.0, |e| e.traffic_density);
        out.request(Request::SetTrafficDensity(base_density * tuning.traffic_scale));
        out.request(Request::GameModeFlags(flags::ROAD_RAGE));

        // SetStartingGrid(params, rivals + 1, false): the player and the rivals on the start grid.
        let grid = ctx.setup.start.as_ref().map(|s| s.grid.as_slice()).unwrap_or(&[]);
        if let Some(&(p, d)) = grid.first() {
            out.request(Request::PlacePlayer { position: p, forward: d });
        }
        let mut spawns = Vec::new();
        for (k, &(position, forward)) in grid.iter().skip(1).take(tuning.rivals as usize).enumerate() {
            let entity = EntityId::new(EntityType::RaceCar as u8, k as u16 + 1, 0);
            let slot = ctx.setup.event.as_ref().and_then(|e| e.grid.get(k));
            let personality: Personality = slot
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

    fn countdown_seconds(&self) -> Option<f32> {
        Some(COUNTDOWN_SECONDS)
    }

    /// The timer-start latch (UpdateCurrentMode case E_MODE_ROAD_RAGE): StartModeTimer +
    /// SetTimeLimitSeconds(mfModeTimeLimit).
    fn on_go(&mut self, _ctx: &ModeContext, scoring: &mut ScoringSystem, _out: &mut Output) {
        let limit = self.tuning.map_or(0.0, |t| t.time_limit);
        self.deadline = Some(scoring.elapsed + limit);
        scoring.time_left = Some(limit);
    }

    /// GameStateModule::ProcessTakedownEvents @0x8238FC50 (player-aggressor takedowns of any type
    /// feed OnPlayerDoesATakedown) and ModeManager::ProcessPlayerCrashes @0x8231E638 (one primary
    /// player crash per frame feeds OnRoadRagePlayerCrashed).
    fn handle_event(&mut self, _ctx: &ModeContext, event: &TickEvent, frame: &Frame, scoring: &mut ScoringSystem, out: &mut Output) {
        match &event.event {
            Event::Takedown(c) | Event::TrafficTakedown(c) => {
                if c.attacker != PLAYER.word() || c.victim == PLAYER.word() || !is_race_car(c.victim) {
                    return;
                }
                let key = (c.victim, c.tick);
                if self.credited.contains(&key) {
                    return;
                }
                self.credited.push(key);
                self.increment_player_takedowns(scoring, out);
            }
            Event::VehicleCrash { entity, .. } | Event::VehicleWrecked { entity } | Event::CarCrashed { entity, .. } if *entity == PLAYER => {
                if self.player_down || self.end.is_some() {
                    return;
                }
                self.player_down = true;
                let _ = frame;
                self.on_player_crashed(scoring, out);
            }
            Event::CarReset { entity } if *entity == PLAYER => self.player_down = false,
            _ => {}
        }
    }

    /// `RoadRageMode::PreWorldUpdate` @0x823448C0 + the road-rage arms (13) and (14) of
    /// `ModeManager::UpdateCurrentMode` @0x82350EC8.
    fn update(&mut self, _ctx: &ModeContext, frame: &Frame, scoring: &mut ScoringSystem, out: &mut Output) {
        let dt = frame.dt;
        self.detect_player_stationary(frame);
        self.update_max_active_cars(dt);
        self.update_hidden_rivals(dt);
        self.broadcast_events_to_rivals(out);

        if self.end.is_none() && self.totalled {
            self.totalled_time += dt;
            if self.totalled_time > PLAYER_TOTALLED_GRACE_SECONDS {
                self.end = Some(EndCause::CarDestroyed);
            }
        }
        if self.end.is_none() {
            if let Some(t) = self.time_up_timer.as_mut() {
                *t -= dt;
                if *t < 0.0 {
                    self.end = Some(EndCause::TimedOut);
                }
            } else if self.time_expired(scoring) {
                self.time_up_timer = Some(TIME_UP_OUTRO_SECONDS);
            }
        }
        if let Some(left) = self.time_remaining(scoring) {
            scoring.time_left = Some(left.max(0.0));
        }
    }

    /// `RoadRageMode::ShouldFinish` @0x82315D60 (idle stop) plus the PlayerFinishedMode paths.
    fn should_finish(&mut self, _ctx: &ModeContext, _scoring: &ScoringSystem) -> Option<Outcome> {
        if self.end.is_none()
            && self.no_input_time >= MAX_NO_INPUT_TIME_FOR_MODE_FINISH
            && self.stationary_time >= MAX_STATIONARY_TIME_FOR_MODE_FINISH
        {
            self.madness_ratio = 0.0;
            self.update_rivals = true;
            self.madness = 0.0;
            self.update_madness = true;
            self.madness_broadcast_level = 0.0;
            self.end = Some(EndCause::Stopped);
        }
        let cause = self.end?;
        if !self.active {
            return None;
        }
        // Report exactly once.
        self.active = false;
        Some(self.outcome(cause))
    }

    /// `RoadRageMode::FillInGameModeSpecificResults` @0x82315D40 + FinishCurrentMode's road-rage arm.
    fn results(&self, ctx: &ModeContext, _scoring: &ScoringSystem, outcome: Outcome) -> Results {
        let mut r = Results::new(ModeKind::RoadRage, outcome);
        r.junction_id = ctx.setup.event.as_ref().map(|e| e.junction_id);
        r.takedowns = Some(self.takedowns);
        r.wrecks = self.wrecks;
        // Road rage reports no finish time (FinishedModeAction +0x0C = 0.0f, ShowModeResults).
        r.time = None;
        r
    }

    fn hud(&self, _scoring: &ScoringSystem) -> ModeHud {
        ModeHud { takedowns: Some((self.takedowns, self.target)), label: Some("Road Rage"), ..ModeHud::default() }
    }

    fn cleanup(&mut self, out: &mut Output) {
        out.request(Request::RemoveOpponents);
        self.rivals.clear();
        self.active = false;
    }
}
