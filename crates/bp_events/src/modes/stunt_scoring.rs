//! `BrnGameState::StuntModeScoring`: the offline Stunt Run scorer (stunt detection per frame,
//! pending-score buffer, combo and multiplier rules, end-of-run gate). Owner: stunt-run track
//! (agent 4).
//!
//! Decomp sources (D:/recomp/b5-decomp/src/GameSource/GameState/ModeManager/Scoring/):
//! - BrnStuntModeScoring.h (layout, member roles)
//! - BrnStuntModeScoring_StuntTypes.cpp: UpdateAirStunts @0x8232C640, UpdateDriftStunts
//!   @0x8232CAE0, UpdateBoostStunts @0x8232CC18, UpdateDrivingStunts @0x8232CD70
//! - BrnStuntModeScoring_UpdatePass.cpp: Update @0x82340B40, UpdateStunts @0x82338908,
//!   UpdateScore @0x823212D8, UpdateBufferedScore @0x8232C118, UpdateScores @0x82338A98
//! - BrnStuntModeScoring_Combo.cpp: BeginCombo @0x82313428, EndCombo @0x823215D8, UpdateCombo
//!   @0x82320FF0, BankMultiplier @0x82312D68, CalculateMultiplier @0x82312DE8
//! - BrnStuntModeScoring_Register.cpp: RegisterStunt @0x82313370, DealWithStunt @0x8232CEB0,
//!   DealWithHitProp @0x823214C8, DealWithPowerPark @0x82321530, UpdateStuntRepetition
//!   @0x82312F38, UpdateStuntRating @0x823130C8, DealWithInProgressStunt @0x82321710
//! - BrnStuntModeScoring_Queries.cpp: ShouldBankScore @0x82313208, HasAnyPendingScore
//!   @0x82313198, HasStuntModeEnded @0x82313518, WasStuntRecentlyPerformed @0x82313280,
//!   WasComboRecentlyPerformed @0x823132D0, IsComboWarningActive (inlined @0x8232B1A8)
//! - BrnStuntModeScoring_Lifecycle.cpp: Activate @0x82312FA0, ClearData @0x82321108
//!
//! The scorer is pure: the mode feeds it a [`StuntFrame`] (the subset of
//! `RCEntityActiveRaceCarOutputInterface` / `RaceCarState` it reads) and world-stunt calls.
//! Every value below is a big-endian f32 read of the cited X360 ARTIST rodata address, as
//! recorded in the decomp; nothing is invented. Rotation lanes are DEGREES (the gates compare
//! `GetCurrentInAirRotations` against 45/180 degree constants).
use glam::Vec3;

/// Score sources (`EStuntType`, BrnGameStateTypes.h:76, X360 range 0..18). APPEND-ONLY: the
/// first 13 variants are the skeleton's names; the source index each maps to is [`StuntKind::from_type`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum StuntKind {
    /// E_STUNT_TYPE_DRIFT (3).
    Drift,
    /// E_STUNT_TYPE_AIR (2).
    Air,
    /// E_STUNT_TYPE_BARREL_ROLL (1).
    BarrelRoll,
    /// E_STUNT_TYPE_SPIN (0): the flat spin.
    FlatSpin,
    /// No source category: the X360 scorer has no corkscrew type (roll and spin score separately).
    Corkscrew,
    /// No offline stunt-scorer category (near misses do not reach StuntModeScoring).
    NearMiss,
    /// No offline stunt-scorer category.
    Oncoming,
    /// E_STUNT_TYPE_BILLBOARD (6).
    Billboard,
    /// E_STUNT_TYPE_SUPER_JUMP (4).
    SuperJump,
    /// E_STUNT_TYPE_SUPER_SMASH (5) (smash elements and scoring prop hits).
    Smash,
    /// E_STUNT_TYPE_BURNOUT (7): a completed boost chain.
    BoostChain,
    /// No offline stunt-scorer category.
    Tailgate,
    /// Any index without a dedicated variant.
    Other,
    /// E_STUNT_TYPE_BOOST (8).
    Boost,
    /// E_STUNT_TYPE_REVERSE_DRIVING (9).
    ReverseDriving,
    /// E_STUNT_TYPE_HANDBRAKE_TURN (10).
    HandbrakeTurn,
    /// E_STUNT_TYPE_POWER_PARK (11).
    PowerPark,
    /// E_STUNT_TYPE_PROP (13).
    Prop,
    /// E_STUNT_TYPE_REVERSE_TAKEOFF (14).
    ReverseTakeoff,
    /// Type 17: the convoy award of DealWithInProgressStunt (`li r5,0x11`).
    Convoy,
}
impl StuntKind {
    /// Map an `EStuntType` index (0..18) to a kind.
    pub fn from_type(t: u8) -> Self {
        match t {
            T_SPIN => Self::FlatSpin,
            T_BARREL_ROLL => Self::BarrelRoll,
            T_AIR => Self::Air,
            T_DRIFT => Self::Drift,
            T_SUPER_JUMP => Self::SuperJump,
            T_SUPER_SMASH => Self::Smash,
            T_BILLBOARD => Self::Billboard,
            T_BURNOUT => Self::BoostChain,
            T_BOOST => Self::Boost,
            T_REVERSE_DRIVING => Self::ReverseDriving,
            T_HANDBRAKE_TURN => Self::HandbrakeTurn,
            T_POWER_PARK => Self::PowerPark,
            13 => Self::Prop,
            T_REVERSE_TAKEOFF => Self::ReverseTakeoff,
            T_CONVOY => Self::Convoy,
            _ => Self::Other,
        }
    }
}

// --- EStuntType indices (BrnGameStateTypes.h:77..91) -------------------------------------------
pub const T_SPIN: u8 = 0;
pub const T_BARREL_ROLL: u8 = 1;
pub const T_AIR: u8 = 2;
pub const T_DRIFT: u8 = 3;
pub const T_SUPER_JUMP: u8 = 4;
pub const T_SUPER_SMASH: u8 = 5;
pub const T_BILLBOARD: u8 = 6;
pub const T_BURNOUT: u8 = 7;
pub const T_BOOST: u8 = 8;
pub const T_REVERSE_DRIVING: u8 = 9;
pub const T_HANDBRAKE_TURN: u8 = 10;
pub const T_POWER_PARK: u8 = 11;
pub const T_REVERSE_TAKEOFF: u8 = 14;
/// DealWithInProgressStunt @0x82321710 awards type 17 (`li r5,0x11`).
pub const T_CONVOY: u8 = 17;
/// Every per-type array is 18 wide (X360 loops `cmpwi 0x12`).
const TYPE_COUNT: usize = 18;

// --- bit masks over muStuntTypesInProgress (raw asm literals) ---------------------------------
/// UpdateScore @0x823212D8: types whose award falls off with sustained activity (bits 3,8,9,17).
const MASK_FALLOFF: u32 = 0x20308;
/// ShouldBankScore @0x82313208 (`lis 1; ori 0x1EF7`): categories that must stop before banking.
const MASK_BANKABLE: u32 = 0x11EF7;
/// Jump / world-element repetition error bit (UpdateAirStunts `|= 0x40000`, DealWithStunt `oris 4`).
const BIT_REPETITION: u32 = 0x40000;
/// UpdateBufferedScore @0x8232C118: the error bits that still produce a (zero) recent stunt.
const MASK_ERRORS: u32 = 0xC0000;
/// UpdateStuntRating @0x823130C8: "good" (`oris 0x10`) and "awesome" (`oris 0x20`) rating bits.
const BIT_RATING_GOOD: u32 = 0x100000;
const BIT_RATING_AWESOME: u32 = 0x200000;

// --- tuning (BrnStuntModeScoring.cpp anonymous namespace; X360 rodata VA per constant) --------
/// flt_82CDB76C: air gate + takeoff catch-up seconds (UpdateAirStunts).
pub const MIN_AIR_TIME: f32 = 0.4;
/// flt_82CDB74C / flt_82CDB758: AIR good / awesome seconds.
pub const GOOD_SECONDS_OF_AIR: f32 = 0.7;
pub const AWESOME_SECONDS_OF_AIR: f32 = 1.0;
/// flt_82CDB764 / flt_82CDB750 / flt_82CDB75C: spin gate / good / awesome (degrees).
pub const MIN_SPIN_DEGREES: f32 = 45.0;
pub const GOOD_DEGREES_SPUN: f32 = 80.0;
pub const AWESOME_DEGREES_SPUN: f32 = 160.0;
/// flt_82CDB768 / flt_82CDB754 / flt_82CDB760: roll gate / good / awesome (degrees).
pub const MIN_ROLL_DEGREES: f32 = 180.0;
pub const GOOD_DEGREES_ROLLED: f32 = 160.0;
pub const AWESOME_DEGREES_ROLLED: f32 = 320.0;
/// flt_82CDB77C: a takeoff within this many metres of an earlier one in the combo is a repeat.
pub const JUMP_REPETITION_RADIUS: f32 = 4.0;
/// RecentJumpSet capacity (KI_MAX_RECENT_JUMPS, FixedRingBuffer<Vector3,256>).
const MAX_RECENT_JUMPS: usize = 256;
/// Set<CgsID,512> mRecentStuntElementSet capacity.
const MAX_RECENT_ELEMENTS: usize = 512;
/// flt_82CDB730: points per second of air.
pub const SCORE_PER_SECOND_OF_AIR: f32 = 1000.0;
/// flt_82CDB780: reverse-takeoff multiplier on air / spin / roll score.
pub const REVERSE_TAKEOFF_SCORE_MULTIPLIER: f32 = 2.0;
/// KVF_REVERSE_TAKEOFF_MIN_VELOCITY (splat 1) / KVF_REVERSE_TAKEOFF_COS_MAX_ANGLE (-0.3).
const REVERSE_TAKEOFF_MIN_VELOCITY: f32 = 1.0;
const REVERSE_TAKEOFF_COS_MAX_ANGLE: f32 = -0.3;
/// flt_82020B30 (FLT_EPSILON): "any rotation accumulated" gate in the landing pass.
const EPSILON: f32 = 1.192_092_9e-7;
/// flt_82CDB770: drift gate seconds; flt_82CDB734: drift points per second.
pub const MIN_DRIFT_TIME: f32 = 1.0;
pub const SCORE_PER_SECOND_DRIFTING: f32 = 300.0;
/// flt_82CDB774: boost gate seconds; flt_82CDB738: boost points per second;
/// flt_82CDB724: points per burnout in a completed chain.
pub const MIN_BOOST_TIME: f32 = 0.01;
pub const SCORE_PER_SECOND_OF_BOOST: f32 = 120.0;
pub const SCORE_PER_BURNOUT_CHAINED: f32 = 1000.0;
/// flt_82CDB7A4: reverse driving needs signed speed below this (mph).
pub const MIN_SPEED_FOR_REVERSING_STUNT: f32 = -25.0;
/// flt_82CDB740: reverse driving points per second.
pub const SCORE_PER_SECOND_OF_REVERSING: f32 = 200.0;
/// flt_82CDB7A8: handbrake-turn angle gate (degrees); flt_82CDB72C: flat award.
pub const HANDBRAKE_TURN_MIN_ANGLE: f32 = 160.0;
pub const SCORE_PER_HANDBRAKE_TURN: f32 = 200.0;
/// flt_82CDB718 / flt_82CDB71C / flt_82CDB720: world stunt element awards (DealWithStunt).
pub const SUPER_JUMP_SCORE: f32 = 2000.0;
pub const SUPER_SMASH_SCORE: f32 = 100.0;
pub const BILLBOARD_SCORE: f32 = 1000.0;
/// flt_82CDB728: power park points per rating point.
pub const POWER_PARK_SCORE_PER_RATING: f32 = 100.0;
/// flt_82CDB778 / flt_82CDB73C: convoy leg distance gate / points per convoy slot per second.
pub const CONVOY_LEG_DISTANCE_THRESHOLD: f32 = 1.0;
pub const CONVOY_SLOT_SCORE_MULTIPLIER: f32 = 100.0;
/// flt_82CDB794 / flt_82CDB798 / flt_82CDB79C: falloff per active second (type 8 uses 0.15),
/// floored at 0.01.
const FALLOFF_RATE_DEFAULT: f32 = 0.25;
const FALLOFF_RATE_BOOST: f32 = 0.15;
const FALLOFF_FLOOR: f32 = 0.01;
/// flt_82CDB744 / flt_82CDB748: banked points per degree of flat spin / barrel roll.
pub const FLAT_SPIN_SCORE_PER_DEGREE: f32 = 15.0;
pub const BARREL_ROLL_SCORE_PER_DEGREE: f32 = 20.0;
/// flt_8202616C (1/180) / flt_82004920 (1/360) / flt_82001DA0 (0.5): spin and roll counts.
const SPINS_PER_DEGREE: f32 = 0.005_555_555_7;
const ROLLS_PER_DEGREE: f32 = 0.002_777_777_8;
const COUNT_ROUNDING_BIAS: f32 = 0.5;
/// flt_82CDB788: the pending-score window before a stunt banks; flt_82CDB784: "not started".
pub const PENDING_SCORE_TIME: f32 = 0.5;
const PENDING_TIMER_NOT_STARTED: f32 = 1000.0;
/// flt_82CDB7A0: a category's falloff run resets after this long unused.
pub const STUNT_TYPE_REPETITION_TIMEOUT: f32 = 10.0;
/// flt_82CDB790: seconds without a scoring stunt before the combo ends (and banks).
pub const TIME_WITHOUT_STUNT_TO_LOSE_COMBO: f32 = 5.0;
/// flt_82CDB78C: combo-warning threshold (HUD).
pub const COMBO_WARNING_TIME_THRESHOLD: f32 = 0.01;
/// flt_82CDB7B0: delay after the last combo ends past the time limit before the mode ends.
pub const TIME_DELAY_BEFORE_MODE_END: f32 = 3.0;

/// The world stunt elements (`StuntElementType`, BrnGameStateTypes.h:131).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StuntElement {
    SuperJump = 0,
    Smash = 1,
    Billboard = 2,
}

/// What the scorer reads from the player car each frame (`RCEntityActiveRaceCarOutputInterface`
/// + `RaceCarState` + `BoostOutputInfo` fields named in the comments).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct StuntFrame {
    pub dt: f32,
    /// `IsPlayerCarActive`.
    pub player_active: bool,
    /// `RaceCarState::mbCrashing` (or the player-level crashing flag).
    pub crashing: bool,
    /// `RaceCarState::mbIsFatalyCrashing`.
    pub fatally_crashing: bool,
    /// `IsPlayerInAir`.
    pub in_air: bool,
    /// `RaceCarState::mfTimeInAir` (seconds).
    pub time_in_air: f32,
    /// `GetCurrentInAirRotations` (degrees per body axis: x pitch, y spin, z roll).
    pub in_air_rotations: Vec3,
    /// `GetPlayerLinearVelocity` (m/s), `GetPlayerDirection`, `GetPlayerPosition`.
    pub velocity: Vec3,
    pub direction: Vec3,
    pub position: Vec3,
    /// `RaceCarState::mfInProgressDriftTime` (seconds; 0 when not drifting).
    pub drift_time: f32,
    /// `BoostOutputInfo::mbIsBoosting`.
    pub boosting: bool,
    /// `RaceCarState::mfTimeBoosting` (seconds).
    pub time_boosting: f32,
    /// `BoostOutputInfo::mbWasChainJustCompleted` -> `muNumChained`.
    pub chain_completed: Option<u32>,
    /// `IsPlayerInReverseGear`.
    pub reverse_gear: bool,
    /// `RaceCarState::mfMaxSpeedMPH` as read by the reverse test (signed mph).
    pub speed_mph: f32,
    /// `RaceCarState::mfInProgressHandbreakTurnAngle` (degrees).
    pub handbrake_turn_angle: f32,
}

/// `StuntTypeInfo` (BrnStuntModeScoring.h:74).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct StuntTypeInfo {
    pub time_active: f32,
    pub time_since_last: f32,
    pub score: f32,
    pub active: bool,
}

/// `StuntInfo` (BrnStuntModeScoring.h:98): a banked stunt.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct StuntInfo {
    pub types: u32,
    pub awesome_types: u32,
    pub score: i32,
    pub multiplier: i32,
    pub flat_spins: u16,
    pub barrel_rolls: u16,
}

/// Something the scorer reports to the mode this frame (presentation only).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ScoreEvent {
    /// A stunt banked into the combo (`WasStuntRecentlyPerformed`). `points` is what entered the
    /// combo this bank: the 100-rounded non-guaranteed score plus the guaranteed pot.
    Stunt { kind: StuntKind, points: u32, multiplier: u32, info: StuntInfo },
    /// `EndCombo`: `points` = multiplier * combo score, added to the run score.
    ComboEnded { points: u64, multiplier: u32 },
}

/// `BrnGameState::StuntModeScoring` (offline). Field names follow the C++ members.
#[derive(Debug, Clone, PartialEq)]
pub struct StuntScoring {
    pub current_score: i32,
    pub target_score: i32,
    pub pending_non_guaranteed: f32,
    pub pending_guaranteed: f32,
    pub combo_score: f32,
    pub combo_multiplier: i32,
    pub mode_active: bool,
    pub stunt_in_progress: bool,
    pub combo_in_progress: bool,
    pub valid_stunt: bool,
    pub was_in_air_last_frame: bool,
    pub initial_drift_ongoing: bool,
    pub time_limit_expired: bool,
    pub time_up_message_sent: bool,
    pub player_car_crashing: bool,
    /// `mStuntRollInProgress`: per-lane max |rotation| (degrees) of the stunt being rated.
    pub roll_in_progress: Vec3,
    pub types_in_progress: u32,
    pub awesome_types_in_progress: u32,
    /// `mfTimeSinceLastStunt` (+0x58): combo-loss countdown.
    pub time_since_last_stunt: f32,
    /// +0x5C (DWARF `mfSpeedMPHBeforeCrashing`): the combo-active timer.
    pub combo_timer: f32,
    pub time_delay_before_mode_end: f32,
    pub recent_stunt: Option<StuntInfo>,
    pub recent_combo: Option<(i32, f32)>,
    pub pending_score_timer: f32,
    pub type_info: [StuntTypeInfo; TYPE_COUNT],
    pub type_score_count: [i32; TYPE_COUNT],
    recent_jumps: Vec<Vec3>,
    recent_jump_next: usize,
    recent_elements: Vec<u64>,
    pub endless: bool,
    /// Guaranteed points folded into the combo by the last bank (for the notice only).
    last_bank_guaranteed: f32,
}

impl Default for StuntScoring {
    fn default() -> Self {
        let mut s = Self {
            current_score: 0,
            target_score: 0,
            pending_non_guaranteed: 0.0,
            pending_guaranteed: 0.0,
            combo_score: 0.0,
            combo_multiplier: 1,
            mode_active: false,
            stunt_in_progress: false,
            combo_in_progress: false,
            valid_stunt: true,
            was_in_air_last_frame: false,
            initial_drift_ongoing: false,
            time_limit_expired: false,
            time_up_message_sent: false,
            player_car_crashing: false,
            roll_in_progress: Vec3::ZERO,
            types_in_progress: 0,
            awesome_types_in_progress: 0,
            time_since_last_stunt: 0.0,
            combo_timer: 0.0,
            time_delay_before_mode_end: 0.0,
            recent_stunt: None,
            recent_combo: None,
            pending_score_timer: PENDING_TIMER_NOT_STARTED,
            type_info: [StuntTypeInfo::default(); TYPE_COUNT],
            type_score_count: [0; TYPE_COUNT],
            recent_jumps: Vec::new(),
            recent_jump_next: 0,
            recent_elements: Vec::new(),
            endless: false,
            last_bank_guaranteed: 0.0,
        };
        s.clear_data();
        s
    }
}

fn is_zero(v: f32) -> bool {
    (-EPSILON..=EPSILON).contains(&v)
}

/// `TidyStuntScore`: truncate to a whole score (BrnStuntModeScoring.h:101; exact X360 rounding at
/// 0x82312CD0 is unrecovered, the call sites store the result as s32).
pub fn tidy_stunt_score(score: f32) -> f32 {
    score as i32 as f32
}

/// `CalculateMultiplier` @0x82312DE8: popcount(awesome types) + max(rolls-1,0) + max(spins-1,0)
/// + rolls.
pub fn calculate_multiplier(info: &StuntInfo) -> i32 {
    let rolls = info.barrel_rolls as i32;
    let spins = info.flat_spins as i32;
    info.awesome_types.count_ones() as i32 + (rolls - 1).max(0) + (spins - 1).max(0) + rolls
}

impl StuntScoring {
    /// `ClearData` @0x82321108.
    pub fn clear_data(&mut self) {
        self.current_score = 0;
        self.target_score = 0;
        self.pending_non_guaranteed = 0.0;
        self.pending_guaranteed = 0.0;
        self.combo_score = 0.0;
        self.combo_multiplier = 1;
        self.mode_active = false;
        self.stunt_in_progress = false;
        self.combo_in_progress = false;
        self.valid_stunt = true;
        self.was_in_air_last_frame = false;
        self.initial_drift_ongoing = false;
        self.time_limit_expired = false;
        self.time_up_message_sent = false;
        self.player_car_crashing = false;
        self.roll_in_progress = Vec3::ZERO;
        self.types_in_progress = 0;
        self.awesome_types_in_progress = 0;
        self.time_delay_before_mode_end = 0.0;
        self.recent_stunt = None;
        self.recent_combo = None;
        self.pending_score_timer = PENDING_TIMER_NOT_STARTED;
        self.type_info = [StuntTypeInfo::default(); TYPE_COUNT];
        self.type_score_count = [0; TYPE_COUNT];
        self.recent_jumps.clear();
        self.recent_jump_next = 0;
        self.recent_elements.clear();
    }

    /// `Activate` @0x82312FA0 (called from ScoringSystem::OnModeStart with `(s32)mfNeedForGold`).
    pub fn activate(&mut self, target_score: i32) {
        self.target_score = target_score;
        self.mode_active = true;
        // A drift already running when the event starts does not score until it ends.
        self.initial_drift_ongoing = true;
    }

    /// `GetComboScore`: (s32)mfComboScore.
    pub fn combo_score_int(&self) -> i32 {
        self.combo_score as i32
    }

    /// `HasAnyPendingScore` @0x82313198.
    pub fn has_any_pending_score(&self) -> bool {
        !is_zero(self.pending_guaranteed) || !is_zero(self.pending_non_guaranteed)
    }

    /// `ShouldBankScore` @0x82313208.
    fn should_bank_score(&self) -> bool {
        for t in 0..TYPE_COUNT {
            if (1u32 << t) & MASK_BANKABLE != 0 && self.type_info[t].active {
                return false;
            }
        }
        self.types_in_progress & MASK_BANKABLE != 0 || !self.stunt_in_progress
    }

    /// `HasTargetScoreBeenExceeded` (declared, body not recovered): current >= target, the same
    /// comparison ModeManager::GetPlayersFinishPosition makes for mode 7.
    pub fn has_target_been_reached(&self) -> bool {
        self.current_score >= self.target_score
    }

    /// `IsComboWarningActive` (inlined in WriteDataToOutput @0x8232B1A8).
    pub fn is_combo_warning_active(&self) -> bool {
        self.combo_in_progress && self.combo_score_int() > 0 && self.time_since_last_stunt >= COMBO_WARNING_TIME_THRESHOLD
    }

    /// `GetTimeSinceComboWarningActivated` (@0x8232B21C): min(t - 0.01, 5).
    pub fn time_since_combo_warning(&self) -> f32 {
        if !self.is_combo_warning_active() {
            return 0.0;
        }
        (self.time_since_last_stunt - COMBO_WARNING_TIME_THRESHOLD).min(TIME_WITHOUT_STUNT_TO_LOSE_COMBO)
    }

    /// Seconds before the combo is lost if nothing scores (HUD; derived from UpdateCombo).
    pub fn combo_seconds_left(&self) -> Option<f32> {
        self.combo_in_progress.then(|| (TIME_WITHOUT_STUNT_TO_LOSE_COMBO - self.time_since_last_stunt).max(0.0))
    }

    /// `HasStuntModeEnded` @0x82313518: latches the time-up flag, then the mode may end only once
    /// no stunt or combo is running, the player is not crashing and the end delay has run out.
    pub fn has_stunt_mode_ended(&mut self, time_up: bool) -> bool {
        let stunt_in_progress = self.stunt_in_progress;
        self.time_limit_expired = time_up;
        !stunt_in_progress
            && !self.combo_in_progress
            && time_up
            && !self.player_car_crashing
            && !self.endless
            && self.time_delay_before_mode_end <= 0.0
    }

    /// `WasTimeRecentlyUp` @0x82313330: one-shot "time is up, finish your combo".
    pub fn was_time_recently_up(&mut self) -> bool {
        if !self.time_limit_expired || self.time_up_message_sent || !self.combo_in_progress {
            return false;
        }
        self.time_up_message_sent = true;
        true
    }

    /// `WasStuntRecentlyPerformed` @0x82313280.
    pub fn take_recent_stunt(&mut self) -> Option<StuntInfo> {
        self.recent_stunt.take()
    }

    /// `WasComboRecentlyPerformed` @0x823132D0: (score, valid = score >= current/2, combo time).
    pub fn take_recent_combo(&mut self) -> Option<(i32, bool, f32)> {
        let (score, time) = self.recent_combo.take()?;
        Some((score, score >= self.current_score / 2, time))
    }

    // ---- combo -----------------------------------------------------------------------------

    /// `BeginCombo` @0x82313428.
    fn begin_combo(&mut self) {
        self.combo_score = 0.0;
        self.time_since_last_stunt = 0.0;
        self.combo_timer = 0.0;
        self.combo_in_progress = true;
        self.combo_multiplier = 1;
    }

    /// `EndCombo` @0x823215D8: bank multiplier * combo score into the run score, drop anything
    /// still pending, reset the combo.
    fn end_combo(&mut self, events: &mut Vec<ScoreEvent>) {
        let combo = self.combo_score as i32;
        if combo > 0 {
            self.recent_combo = Some((self.combo_multiplier * combo, self.combo_timer));
        }
        if self.combo_in_progress && self.time_limit_expired && !self.endless {
            self.time_delay_before_mode_end = TIME_DELAY_BEFORE_MODE_END;
        }
        let banked = self.combo_multiplier * combo;
        if self.combo_in_progress {
            events.push(ScoreEvent::ComboEnded { points: banked.max(0) as u64, multiplier: self.combo_multiplier.max(0) as u32 });
        }
        self.current_score += banked;
        self.recent_jumps.clear();
        self.recent_jump_next = 0;
        self.recent_elements.clear();
        for info in &mut self.type_info {
            *info = StuntTypeInfo::default();
        }
        self.pending_guaranteed = 0.0;
        self.combo_multiplier = 1;
        self.pending_non_guaranteed = 0.0;
        self.combo_in_progress = false;
        self.combo_score = 0.0;
        self.stunt_in_progress = false;
        self.types_in_progress = 0;
    }

    /// `UpdateCombo` @0x82320FF0.
    fn update_combo(&mut self, dt: f32, events: &mut Vec<ScoreEvent>) {
        if !self.combo_in_progress {
            return;
        }
        self.combo_timer += dt;
        if self.stunt_in_progress || self.has_any_pending_score() {
            self.time_since_last_stunt = 0.0;
        } else {
            self.time_since_last_stunt += dt;
            if self.time_since_last_stunt > TIME_WITHOUT_STUNT_TO_LOSE_COMBO {
                self.end_combo(events);
            }
            if self.time_limit_expired && is_zero(self.combo_score) && !self.has_any_pending_score() {
                self.end_combo(events);
            }
        }
    }

    // ---- registration / award --------------------------------------------------------------

    /// `RegisterStunt` @0x82313370.
    fn register_stunt(&mut self) -> bool {
        if !self.stunt_in_progress {
            if self.time_delay_before_mode_end > 0.0 || self.player_car_crashing {
                return false;
            }
            if self.has_any_pending_score() {
                self.pending_score_timer = PENDING_SCORE_TIME;
            } else {
                self.valid_stunt = true;
            }
            let combo = self.combo_in_progress;
            self.stunt_in_progress = true;
            if !combo {
                self.begin_combo();
            }
        }
        true
    }

    /// `UpdateScore` @0x823212D8. `guaranteed` is the C++ `lbAwesome` argument: it selects the
    /// pending pot that banks without a multiplier contribution.
    fn update_score(&mut self, mut score: f32, t: u8, guaranteed: bool) {
        let i = t as usize;
        if (1u32 << t) & MASK_FALLOFF != 0 {
            let rate = if t == T_BOOST { FALLOFF_RATE_BOOST } else { FALLOFF_RATE_DEFAULT };
            let raw = 1.0 - self.type_info[i].time_active * rate;
            let scale = if raw - FALLOFF_FLOOR >= 0.0 { raw } else { FALLOFF_FLOOR };
            score *= scale;
        }
        self.type_info[i].score += score;
        self.type_info[i].active = true;
        self.type_score_count[i] += 1;
        self.types_in_progress |= 1 << t;
        let pot = if guaranteed { &mut self.pending_guaranteed } else { &mut self.pending_non_guaranteed };
        *pot = (*pot + score).max(0.0);
    }

    /// `UpdateStuntRating` @0x823130C8.
    fn update_stunt_rating(&mut self, t: u8, value: f32, good: f32, awesome: f32) {
        if value >= good {
            self.types_in_progress |= BIT_RATING_GOOD;
        }
        if value >= awesome {
            self.types_in_progress |= BIT_RATING_AWESOME;
            self.awesome_types_in_progress |= 1 << t;
        }
    }

    fn takeoff_multiplier(&self) -> f32 {
        if self.types_in_progress >> T_REVERSE_TAKEOFF & 1 != 0 {
            REVERSE_TAKEOFF_SCORE_MULTIPLIER
        } else {
            1.0
        }
    }

    // ---- the four detectors ----------------------------------------------------------------

    /// `UpdateAirStunts` @0x8232C640.
    fn update_air_stunts(&mut self, f: &StuntFrame) -> bool {
        let mut result = false;
        let stunting = f.in_air && f.time_in_air > 0.0;
        if stunting && f.time_in_air > MIN_AIR_TIME && self.register_stunt() {
            if !self.was_in_air_last_frame {
                self.was_in_air_last_frame = true;
                let speed = f.velocity.length();
                if speed >= REVERSE_TAKEOFF_MIN_VELOCITY && (f.velocity / speed).dot(f.direction) <= REVERSE_TAKEOFF_COS_MAX_ANGLE {
                    self.types_in_progress |= 1 << T_REVERSE_TAKEOFF;
                }
                let mult = self.takeoff_multiplier();
                // Catch-up award for the air time below the gate.
                self.update_score(mult * SCORE_PER_SECOND_OF_AIR * MIN_AIR_TIME, T_AIR, false);
                let r2 = JUMP_REPETITION_RADIUS * JUMP_REPETITION_RADIUS;
                if self.recent_jumps.iter().any(|j| (f.position - *j).length_squared() <= r2) {
                    self.valid_stunt = false;
                    self.types_in_progress |= BIT_REPETITION;
                }
                if self.valid_stunt {
                    if self.recent_jumps.len() < MAX_RECENT_JUMPS {
                        self.recent_jumps.push(f.position);
                    } else {
                        self.recent_jumps[self.recent_jump_next] = f.position;
                        self.recent_jump_next = (self.recent_jump_next + 1) % MAX_RECENT_JUMPS;
                    }
                }
            }
            let mult = self.takeoff_multiplier();
            self.update_score(mult * SCORE_PER_SECOND_OF_AIR * f.dt, T_AIR, false);
            self.update_stunt_rating(T_AIR, f.time_in_air, GOOD_SECONDS_OF_AIR, AWESOME_SECONDS_OF_AIR);
            result = true;
        } else {
            self.was_in_air_last_frame = false;
        }

        // Landing pass: fold the accumulated rotation into the stunt being rated.
        let abs = f.in_air_rotations.abs();
        if abs.x > EPSILON || abs.y > EPSILON || abs.z > EPSILON {
            self.roll_in_progress = abs.max(self.roll_in_progress);
            let spin = self.roll_in_progress.y.abs();
            let roll = self.roll_in_progress.z.abs();
            if spin > MIN_SPIN_DEGREES && self.register_stunt() {
                self.update_stunt_rating(T_SPIN, spin, GOOD_DEGREES_SPUN, AWESOME_DEGREES_SPUN);
                self.update_score(0.0, T_SPIN, false);
            }
            if roll > MIN_ROLL_DEGREES && self.register_stunt() {
                self.update_stunt_rating(T_BARREL_ROLL, roll, GOOD_DEGREES_ROLLED, AWESOME_DEGREES_ROLLED);
                self.update_score(0.0, T_BARREL_ROLL, false);
            }
            let spin_or_roll = self.types_in_progress & ((1 << T_SPIN) | (1 << T_BARREL_ROLL)) != 0;
            result = result || spin_or_roll;
        }
        result
    }

    /// `UpdateDriftStunts` @0x8232CAE0.
    fn update_drift_stunts(&mut self, f: &StuntFrame) -> bool {
        if self.initial_drift_ongoing && !is_zero(f.drift_time) {
            return false;
        }
        self.initial_drift_ongoing = false;
        if f.drift_time <= MIN_DRIFT_TIME || !self.register_stunt() {
            return false;
        }
        if self.types_in_progress & (1 << T_DRIFT) == 0 {
            self.update_score(SCORE_PER_SECOND_DRIFTING * MIN_DRIFT_TIME, T_DRIFT, true);
        }
        self.update_score(SCORE_PER_SECOND_DRIFTING * f.dt, T_DRIFT, true);
        true
    }

    /// `UpdateBoostStunts` @0x8232CC18.
    fn update_boost_stunts(&mut self, f: &StuntFrame) -> bool {
        if let Some(n) = f.chain_completed {
            if self.register_stunt() {
                self.update_score(n as f32 * SCORE_PER_BURNOUT_CHAINED, T_BURNOUT, true);
                return true;
            }
        }
        if f.boosting && f.time_boosting > MIN_BOOST_TIME && self.register_stunt() {
            if self.types_in_progress & (1 << T_BOOST) == 0 {
                self.update_score(SCORE_PER_SECOND_OF_BOOST * MIN_BOOST_TIME, T_BOOST, true);
            }
            self.update_score(SCORE_PER_SECOND_OF_BOOST * f.dt, T_BOOST, true);
            return true;
        }
        false
    }

    /// `UpdateDrivingStunts` @0x8232CD70.
    fn update_driving_stunts(&mut self, f: &StuntFrame) -> bool {
        if f.reverse_gear && f.speed_mph < MIN_SPEED_FOR_REVERSING_STUNT && self.register_stunt() {
            self.update_score(SCORE_PER_SECOND_OF_REVERSING * f.dt, T_REVERSE_DRIVING, true);
            true
        } else if f.handbrake_turn_angle >= HANDBRAKE_TURN_MIN_ANGLE && self.register_stunt() {
            let award = if self.types_in_progress & (1 << T_HANDBRAKE_TURN) != 0 { 0.0 } else { SCORE_PER_HANDBRAKE_TURN };
            self.update_score(award, T_HANDBRAKE_TURN, true);
            true
        } else {
            false
        }
    }

    // ---- per-frame driver ------------------------------------------------------------------

    /// `Update` @0x82340B40 (= UpdateStunts + UpdateScores + the mode-end delay). Returns what
    /// happened this frame for presentation.
    pub fn update(&mut self, f: &StuntFrame) -> Vec<ScoreEvent> {
        let mut events = Vec::new();
        if !self.mode_active {
            return events;
        }
        for info in &mut self.type_info {
            info.active = false;
        }
        self.update_stunts(f, &mut events);
        if f.player_active {
            self.update_combo(f.dt, &mut events);
            self.update_buffered_score(f.dt);
            self.update_stunt_repetition(f.dt);
        }
        if self.time_delay_before_mode_end > 0.0 {
            if self.player_car_crashing {
                self.time_delay_before_mode_end = 0.0;
            } else {
                self.time_delay_before_mode_end -= f.dt;
            }
        }
        // The HUD consumes WasStuntRecentlyPerformed every frame (UpdateBufferedScore asserts the
        // latch is clear on entry), so the bank is reported here.
        if let Some(info) = self.take_recent_stunt() {
            let points = info.score as f32 + self.last_bank_guaranteed;
            if points > 0.0 {
                events.push(ScoreEvent::Stunt { kind: self.primary_kind(&info), points: points as u32, multiplier: info.multiplier.max(0) as u32, info });
            }
        }
        events
    }

    /// The category with the largest running score among a banked stunt's types (the first entry
    /// OutputStuntsToDisplay @0x823211E8 would surface).
    fn primary_kind(&self, info: &StuntInfo) -> StuntKind {
        (0..TYPE_COUNT as u8)
            .filter(|&t| info.types & (1 << t) != 0)
            .max_by(|&a, &b| self.type_info[a as usize].score.total_cmp(&self.type_info[b as usize].score))
            .map(StuntKind::from_type)
            .unwrap_or(StuntKind::Other)
    }

    /// `UpdateStunts` @0x82338908.
    fn update_stunts(&mut self, f: &StuntFrame, events: &mut Vec<ScoreEvent>) {
        if !f.player_active {
            return;
        }
        let disturbed = f.crashing || f.fatally_crashing;
        let mut any = false;
        if self.player_car_crashing || disturbed {
            // A crash drops the stunt being rated (pending pots) and ends the combo, which banks
            // what the combo had already collected.
            self.valid_stunt = false;
            self.end_combo(events);
        } else {
            let air = self.update_air_stunts(f);
            let drift = self.update_drift_stunts(f);
            let boost = self.update_boost_stunts(f);
            let driving = self.update_driving_stunts(f);
            any = air || drift || boost || driving;
        }
        self.player_car_crashing = disturbed;
        self.stunt_in_progress = self.stunt_in_progress && any;
    }

    /// `UpdateBufferedScore` @0x8232C118: once nothing bankable is active for the pending
    /// window, the stunt banks into the combo.
    fn update_buffered_score(&mut self, dt: f32) {
        self.last_bank_guaranteed = 0.0;
        if self.has_any_pending_score() {
            if !self.should_bank_score() {
                return;
            }
            if self.pending_score_timer >= PENDING_TIMER_NOT_STARTED {
                self.pending_score_timer = PENDING_SCORE_TIME;
            }
            self.pending_score_timer -= dt;
            if self.pending_score_timer > 0.0 {
                return;
            }
            let mut recent = StuntInfo { types: self.types_in_progress, awesome_types: self.awesome_types_in_progress, ..Default::default() };
            let mult = self.takeoff_multiplier();
            let mut has_recent = false;
            if self.valid_stunt {
                if recent.types & 1 != 0 {
                    let spin = self.roll_in_progress.y;
                    self.update_score(FLAT_SPIN_SCORE_PER_DEGREE * (mult * spin), T_SPIN, false);
                    if recent.awesome_types & 1 != 0 {
                        recent.flat_spins = (spin * SPINS_PER_DEGREE + COUNT_ROUNDING_BIAS) as i32 as u16;
                    }
                }
                if recent.types & 2 != 0 {
                    let roll = self.roll_in_progress.z;
                    self.update_score(mult * roll * BARREL_ROLL_SCORE_PER_DEGREE, T_BARREL_ROLL, false);
                    if recent.awesome_types & 2 != 0 {
                        recent.barrel_rolls = (roll * ROLLS_PER_DEGREE + COUNT_ROUNDING_BIAS) as i32 as u16;
                    }
                }
                recent.score = 100 * (self.pending_non_guaranteed as i32 / 100);
                recent.multiplier = calculate_multiplier(&recent);
                has_recent = recent.score > 0;
                if has_recent {
                    self.combo_multiplier += recent.multiplier;
                    self.combo_score += recent.score as f32;
                }
            } else if recent.types & MASK_ERRORS != 0 {
                recent.score = 0;
                recent.multiplier = 0;
                has_recent = true;
            }
            if has_recent {
                self.recent_stunt = Some(recent);
            }
            let before = self.combo_score;
            self.combo_score += self.pending_guaranteed;
            self.combo_score = tidy_stunt_score(self.combo_score);
            self.last_bank_guaranteed = (self.combo_score - before).max(0.0);
            if !has_recent && self.last_bank_guaranteed > 0.0 {
                // Guaranteed-only banks (drift, boost...) are not a recent stunt in the C++; they
                // are reported with multiplier 0 so the HUD can show the points.
                self.recent_stunt = Some(StuntInfo { types: recent.types, ..Default::default() });
            }
            self.types_in_progress = 0;
            self.awesome_types_in_progress = 0;
            self.pending_guaranteed = 0.0;
            self.pending_non_guaranteed = 0.0;
            self.pending_score_timer = PENDING_TIMER_NOT_STARTED;
            self.roll_in_progress = Vec3::ZERO;
        } else if !self.stunt_in_progress {
            self.roll_in_progress = Vec3::ZERO;
            self.types_in_progress = 0;
            self.awesome_types_in_progress = 0;
            for info in &mut self.type_info {
                info.score = 0.0;
            }
        }
    }

    /// `UpdateStuntRepetition` @0x82312F38.
    fn update_stunt_repetition(&mut self, dt: f32) {
        for info in &mut self.type_info {
            if info.active {
                info.time_active += dt;
                info.time_since_last = 0.0;
            } else {
                info.time_since_last += dt;
                if info.time_since_last >= STUNT_TYPE_REPETITION_TIMEOUT {
                    info.time_active = 0.0;
                }
            }
        }
    }

    // ---- world-driven awards ---------------------------------------------------------------

    /// `DealWithStunt` @0x8232CEB0: a super jump / smash / billboard element was performed.
    /// Jumps and billboards count once per combo (de-duped by element id); smashes are not.
    pub fn deal_with_stunt(&mut self, element: StuntElement, id: u64) {
        if !self.mode_active {
            return;
        }
        if !self.recent_elements.contains(&id) {
            let scored = match element {
                StuntElement::SuperJump if self.register_stunt() => {
                    self.update_score(SUPER_JUMP_SCORE, T_SUPER_JUMP, false);
                    self.update_stunt_rating(T_SUPER_JUMP, 0.0, 0.0, 0.0);
                    true
                }
                StuntElement::Smash => {
                    if self.register_stunt() {
                        self.update_score(SUPER_SMASH_SCORE, T_SUPER_SMASH, false);
                    }
                    false
                }
                StuntElement::Billboard if self.register_stunt() => {
                    self.update_score(BILLBOARD_SCORE, T_BILLBOARD, false);
                    self.update_stunt_rating(T_BILLBOARD, 0.0, 0.0, 0.0);
                    true
                }
                _ => false,
            };
            if scored && self.recent_elements.len() < MAX_RECENT_ELEMENTS {
                self.recent_elements.push(id);
            }
        } else if self.register_stunt() {
            self.types_in_progress |= BIT_REPETITION;
            self.valid_stunt = false;
        }
    }

    /// `DealWithHitProp` @0x823214C8: a prop hit with flag bit 0 keeps a stunt alive (0 points).
    pub fn deal_with_hit_prop(&mut self, flags: u8) {
        if self.mode_active && flags & 1 != 0 && self.register_stunt() {
            self.update_score(0.0, T_SUPER_SMASH, false);
        }
    }

    /// `DealWithPowerPark` @0x82321530: a successful power park scores rating * 100 and ends
    /// the combo.
    pub fn deal_with_power_park(&mut self, success: bool, overall_rating: i32) -> Vec<ScoreEvent> {
        let mut events = Vec::new();
        if self.mode_active && success && self.register_stunt() {
            self.update_score(overall_rating as f32 * POWER_PARK_SCORE_PER_RATING, T_POWER_PARK, true);
            self.end_combo(&mut events);
        }
        events
    }

    /// `DealWithInProgressStunt` @0x82321710 (convoy): `leg_distances`/`members` are the
    /// action's 8-entry tables; `player` is the player's active-race-car index.
    pub fn deal_with_convoy(&mut self, leg_distances: &[f32], members: &[i32], player: i32, dt: f32) {
        if !self.mode_active || members.len() <= 1 || !self.register_stunt() {
            return;
        }
        if !leg_distances.iter().take(8).any(|&d| d >= CONVOY_LEG_DISTANCE_THRESHOLD) {
            return;
        }
        let Some(slot) = members.iter().take(8).position(|&m| m == player) else { return };
        self.update_score(slot as f32 * CONVOY_SLOT_SCORE_MULTIPLIER * dt, T_CONVOY, true);
    }
}

/// `BrnMath::RoundWithNumSignificantFigures` @0x82361600.
pub fn round_with_significant_figures(value: f32, figures: f32) -> i32 {
    let threshold = 10f64.powf(figures as f64) as f32;
    let mut mag = value.abs();
    let mut scale = 1.0f32;
    while mag >= threshold {
        mag *= 0.1;
        scale *= 10.0;
    }
    let rounded = (mag + 0.5).floor();
    let sign = if value < 0.0 { -1.0 } else { 1.0 };
    (sign * rounded * scale) as i32
}

/// flt_82001D9C: GetStuntRunScoreTarget rounds to this many significant figures.
pub const STUNT_TARGET_SIGNIFICANT_FIGURES: f32 = 2.0;

/// `ProgressionManager::GetStuntRunScoreTarget` @0x8237B6B0. `ladder` is
/// `(wins needed for this rank, wins needed for the next, the player's stunt wins)`; `None`
/// (or the last rank) returns the rank's own score unrounded, as the top-rank arm does.
pub fn stunt_run_score_target(rank_scores: &[i32; 6], rank: usize, ladder: Option<(f32, f32, f32)>) -> i32 {
    let rank = rank.min(5);
    let Some((this, next, wins)) = ladder.filter(|_| rank < 5) else { return rank_scores[rank] };
    let ratio = (wins - this) / (next - this);
    let a = rank_scores[rank] as f32;
    let b = rank_scores[rank + 1] as f32;
    round_with_significant_figures((b - a) * ratio + a, STUNT_TARGET_SIGNIFICANT_FIGURES)
}

/// flt_82004A28: a stunt run with no rank time gets this limit (StuntAttackMode::Start).
pub const DEFAULT_STUNT_TIME_LIMIT_SECONDS: f32 = 120.0;

/// StuntAttackMode::Start @0x82331E98: `GetRankTime(rank)`, or 120 s when it is (within
/// epsilon) zero.
pub fn stunt_run_time_limit(rank_times: &[f32; 6], rank: usize) -> f32 {
    let t = rank_times[rank.min(5)];
    if is_zero(t) {
        DEFAULT_STUNT_TIME_LIMIT_SECONDS
    } else {
        t
    }
}
