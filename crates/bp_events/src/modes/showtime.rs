//! `BrnGameState::CrashMode` (Showtime, ModeManager slot 2 `E_MODE_OFFLINE_SHOWTIME`).
//! Owner: showtime track (agent 6). Research note: research/events/track6_showtime.md.
//!
//! Retail splits Showtime over four objects; each has a section here, in the console's update
//! order:
//! - [`CrashScorer`]: `CrashModeScoring` (BrnCrashModeScoring.cpp): per-traffic-car scores, the
//!   multiplier, crash chains, distance, and `HasCrashModeEnded` (the only thing that ends an
//!   offline Showtime).
//! - [`CrashPlay`]: `BrnWorld::CrashPlayManager` (BrnCrashPlayManager.cpp): the 0..100 showtime
//!   boost meter, bounce arming / cost, aftertouch power, difficulty ramp.
//! - [`BouncePhysics`]: the `RaceCarPhysics` showtime singleton (RaceCarPhysics.cpp
//!   `UpdateAftertouch` / `UpdateShowtimePhysics` / `CapShowtimeVelocities` /
//!   `SetPlayerVehicleInShowtime`), expressed as host [`Request`]s.
//! - the traffic hand-off of `GameStateModule::UpdateShowtimeMode` @0x82380EF8 (pending stack,
//!   one traffic-type request every two ticks, the answer scored the tick after).
//!
//! Addresses are ARTIST X360 (BURNOUT_X360_ARTIST.XEX) as cited by the decomp.
use crate::io::{CameraHint, CarSnapshot, Controls, Frame, Notice, Output, Request};
use crate::mode::{GameMode, ModeContext, ModeHud, ModeKind, Outcome};
use crate::results::Results;
use crate::scoring::ScoringSystem;
use bp_runtime::{EntityId, Event, TickEvent};
use glam::Vec3;

// =================================================================================================
// Constants (each cited to its decomp source).
// =================================================================================================

/// BrnCrashMode.cpp CrashMode::GetIntroDurationSeconds @0x827E2600 (flt_82008718 = 0.0002).
pub const INTRO_SECONDS: f32 = 0.0002;
/// BrnCrashMode.cpp CrashMode::Start @0x82322210: mfTrafficDensityScale (PS3 DecFIGS 0x1D6B70).
pub const TRAFFIC_DENSITY_SCALE: f32 = 2.5;
/// CrashMode::Start: mfLargeVehicleProbability = 1.3, which
/// TrafficEntityModule::HandlePrepareForModeAction @0x827480D8 turns into a percent clamped to 100.
pub const LARGE_VEHICLE_PROBABILITY: f32 = 1.3;
/// HandlePrepareForModeAction: KF_LARGE_VEHICLE_PERCENT_SCALE (100) / KI_LARGE_VEHICLE_PERCENT_MAX.
pub const BIG_VEHICLE_PERCENT: i32 = {
    let p = (LARGE_VEHICLE_PROBABILITY * 100.0) as i32;
    if p > 100 {
        100
    } else {
        p
    }
};

/// GameStateModule_Showtime.cpp ShouldStartShowtimeMode @0x82356B18: the crash-start hold,
/// flt_82029F24 = 0.0099999998.
pub const START_HOLD_SECONDS: f32 = 0.0099999998;
/// GameStateModule_gTD_00.cpp OnModeEnd: `stfs 2.0, +284444` mfTimeSinceLastCrashMode (the
/// post-mode lockout), also the BrnGameStateModule.h initial value.
pub const POST_MODE_LOCKOUT_SECONDS: f32 = 2.0;

/// GameStateModule_Showtime.cpp: KI_SHOWTIME_TRAFFIC_RESPONSE_FRAMES (`li r11, 2` @0x82381124).
const TRAFFIC_RESPONSE_FRAMES: i32 = 2;
/// BrnGameStateModule.h: Stack<u16, KI_MAX_SIMULTANEOUS_SHOWTIME_CRASHES> (8).
const MAX_PENDING_CRASHES: usize = 8;
/// BrnGameStateModule.cpp:386 miShowtimePendingFrameDelay = 1.
const PENDING_DELAY_INIT: i32 = 1;

// ---- CrashModeScoring (BrnCrashModeScoring.cpp / BrnCrashModeScoringRecentCrash.h) ----
/// KI_MAX_RECENTLY_HIT_CARS (BrnCrashModeScoring.h:44).
const MAX_RECENT_CRASHES: usize = 64;
/// KI_SCORE_BONUS_FOR_COMBO_CRASH (BrnCrashModeScoring.h:47), per chain link once chain >= 2.
pub const SCORE_BONUS_FOR_COMBO_CRASH: i32 = 1000;
/// IsActiveCrash @0x82312A30: a recorded crash chains for 5 s.
const ACTIVE_CRASH_SECONDS: f32 = 5.0;
/// HasCrashModeEnded @0x823129A0: both idle timers must exceed 3 s.
pub const IDLE_END_SECONDS: f32 = 3.0;
/// Update @0x82320808 flt_82020F9C / flt_82001DA0: wall-contact combo break / grace.
const WALL_CONTACT_COMBO_BREAK_SECONDS: f32 = 0.30000001;
const COMBO_BREAK_GRACE_SECONDS: f32 = 0.5;
/// Update @0x82320808 flt_820211D4 / flt_820211C8: "the player has moved" (m/s, rad/s).
pub const MOVED_LINEAR_SPEED: f32 = 4.0;
pub const MOVED_ANGULAR_SPEED: f32 = 6.0;
/// Update @0x82320808 flt_82022E34: the distance anchor re-store window.
const DISTANCE_UNTIL_STORE_POSITION: f32 = 20.0;
/// FLT_EPSILON (flt_82020B30), the "is set / is zero" tolerance in Update and HasCrashModeEnded.
const FLT_EPSILON: f32 = 1.1920929e-7;
/// GetOverallScore: image word 0x3F8BFB85, metres -> yards.
pub const METRES_TO_YARDS: f32 = 1.093_613_3;

// ---- CrashPlayManager (BrnCrashPlayManager.cpp, file-scope tunables @0x82CDB508..) ----
/// BrnCrashPlayDebugComponent.h KF_MAX_BOOST.
pub const MAX_BOOST: f32 = 100.0;
const BOOST_FOR_VEHICLE_IMPACT_LOW: f32 = 20.0; // 0x82CDB508
const BOOST_FOR_VEHICLE_IMPACT_HIGH: f32 = 35.0; // 0x82CDB50C
const BOOST_FOR_EVERY_10_CARS_HIT_LO: f32 = 50.0; // 0x82CDB510
const BOOST_FOR_EVERY_10_CARS_HIT_HI: f32 = 20.0; // 0x82CDB514
const BOOST_FOR_INITIAL_AIRTIME: f32 = 40.0; // 0x82CDB51C (per second)
const BOOST_FOR_DISTANCE_TRAVELLED: f32 = 0.0; // 0x82FAD2FC -- tuned OFF in retail
/// 0x82CDB520 / 0x82CDB524: re-arm window and bounce-boost duration.
pub const MINIMUM_BOUNCE_BOOST_TIME: f32 = 0.3;
pub const MAXIMUM_BOUNCE_BOOST_TIME: f32 = 1.0;
/// 0x82CDB528 / 0x82CDB52C: the bounce cost, lerped by the difficulty level.
pub const COST_FOR_BOUNCE_BOOST_EASY: f32 = 10.0;
pub const COST_FOR_BOUNCE_BOOST_HARD: f32 = 20.0;
/// 0x82CDB530: percent per second while on the ground past TIME_ON_GROUND_NO_PENALTY.
pub const COST_FOR_BEING_ON_GROUND: f32 = 20.0;
const COST_FOR_1_BOUNCE_ON_GROUND: f32 = 0.0; // 0x82FAD300 -- tuned OFF
const COST_FOR_2_BOUNCES_ON_GROUND: f32 = 0.0; // 0x82FAD304 -- tuned OFF
/// 0x82CDB534: Activate's seed and the grace-period floor.
pub const INITIAL_MIN_BOOST: f32 = 51.0;
const LOSE_BOOST_GRACE_PERIOD: f32 = 0.25; // 0x82CDB538
/// 0x82CDB53C.
pub const INITIAL_GRACE_PERIOD: f32 = 10.0;
const TIME_ON_GROUND_NO_PENALTY: f32 = 1.0; // 0x82CDB540
const TIME_NO_GROUND_TO_COUNT_AS_AIR: f32 = 0.5; // 0x82CDB548
const EASY_TO_HARD_OVER_N_VEHICLES: f32 = 100.0; // 0x82CDB54C
const AWARD_BOOST_EVERY_N_VEHICLES: i32 = 10; // 0x82CDB550
const MIN_TRAFFIC_DENSITY: f32 = 0.4; // 0x82CDB554
const MAX_TRAFFIC_DENSITY: f32 = 1.0; // 0x82CDB558
const LOWER_LIMIT_VEHICLE_SCORE: f32 = 1000.0; // 0x82CDB55C
const UPPER_LIMIT_VEHICLE_SCORE: f32 = 5000.0; // 0x82CDB560
/// KF_AFTERTOUCH_GROUND/AIR/NO_BOOST_DECAY_TIME (flt_8200AECC / flt_8201FA48 / flt_820147FC).
const AFTERTOUCH_GROUND_DECAY: f32 = 0.66666669;
const AFTERTOUCH_AIR_DECAY: f32 = 0.071428575;
const AFTERTOUCH_NO_BOOST_DECAY: f32 = 0.5;
/// KF_AFTERTOUCH_FOR_CAR_IMPACT / _FOR_STATIONARY_BOUNCE_BOOST (flt_820147FC).
const AFTERTOUCH_FOR_CAR_IMPACT: f32 = 0.5;
const AFTERTOUCH_FOR_STATIONARY_BOUNCE_BOOST: f32 = 0.5;
/// GetMaxAftertouchPower (BrnCrashPlayDebugComponent.h): 1.0.
const MAX_AFTERTOUCH_POWER: f32 = 1.0;
/// KF_MIN_TIME_BETWEEN_AIR_RAMS (flt_82CDB648).
const MIN_TIME_BETWEEN_AIR_RAMS: f32 = 1.2;
/// GetAftertouchLevel (ProcessPlayerVehicleInput 0x823000E8): power > 0.001 (flt_82013F90).
const AFTERTOUCH_LEVEL_THRESHOLD: f32 = 0.001;

// ---- RaceCarPhysics showtime (RaceCarPhysics.cpp, all image-read per the decomp) ----
const TIMEUNTILPUSH_DELAY: f32 = 0.4; // flt_82F2A2A4
/// flt_82F2A2A0: the launch velocity overwrite (m/s along the flattened heading).
pub const LAUNCH_PUSH_SPEED: f32 = 20.0;
const LAUNCH_AIRRAM_FACTOR: f32 = 0.02; // flt_82F2A2AC
const LAUNCH_AIRRAM_DECAY: f32 = 0.1; // flt_82F2A2B0
const LAUNCH_MIN_SPEED2D: f32 = 0.0099999998; // inline 0.01
const ALREADY_AIRBORNE_PUSH_DELAY: f32 = 0.001; // SetPlayerVehicleInShowtime airborne arm
/// flt_82F2A2F4 / flt_82F2A2F0: boosted-good / boosted bounce AirRam factors.
pub const BOUNCE_AIRRAM_FACTOR: f32 = 0.004;
pub const BOUNCE_AIRRAM_FACTOR_NB: f32 = 0.001;
/// flt_82FB7E2C: the not-boosting bounce factor (dev-watch slot, ships 0.0 => no ram).
const BOUNCE_AIRRAM_FACTOR_DEV: f32 = 0.0;
/// flt_82FB9140 <- flt_82F2A298 (init @0x82C5CFA0).
pub const BOUNCE_AIRRAM_DECAY: f32 = 0.2;
/// flt_82F2A2EC: 3.0 (the "too slow" bounce test and, +1.0, the vertical floor).
const BOUNCE_VELOCITY_SCALE: f32 = 3.0;
/// flt_82F2A2CC: good-bounce spin, camera X * 10000.
pub const BOUNCE_SPIN_SCALE: f32 = 10000.0;
const PUSH_AIRRAM_FACTOR: f32 = 0.01; // flt_82F2A29C
const PUSH_AIRRAM_DECAY: f32 = 0.2; // flt_82F2A298
const PUSH_SPIN_SCALE: f32 = 500.0; // flt_82F2A2A8
const CAP_ANGULAR: f32 = 2.0; // flt_82F2A2D8
const CAP_ANGULAR_BOOST: f32 = 4.0; // flt_82F2A2DC
const CAP_LINEAR: f32 = 8.0; // flt_82F2A2E0
const CAP_LINEAR_BOOST: f32 = 20.0; // flt_82F2A2E4
const CAP_VERTICAL_SPEED: f32 = 9.0; // flt_82F2A2E8
/// UpdateAftertouch @0x8262EBE8 force scales (all negated at use).
pub const AT_FORCE_YAW: f32 = 12000.0; // flt_82F2A308
pub const AT_FORCE_PITCH_UP: f32 = 8000.0; // flt_82F2A30C
pub const AT_FORCE_PITCH_DOWN: f32 = 20000.0; // flt_82F2A310
const AT_LEVER_IMPULSE_YAW: f32 = 1400.0; // flt_82F2A2FC
const AT_LEVER_IMPULSE_PITCH: f32 = 1400.0; // flt_82F2A300
const AT_LEVER_ARM: f32 = 4.0; // flt_8208FA0C
/// unk_82FB8830 <- flt_82005548: aftertouch force x2.5 while bounce-boosting.
pub const AT_BOOST_MULTIPLIER: f32 = 2.5;
const AT_ENABLE_AIR_FACTOR: f32 = 0.4; // flt_82F2A2D0
const AT_ENABLE_GROUND_FACTOR: f32 = 0.1; // flt_82F2A2D4
const AIRTIME_GATE: f32 = 0.5; // flt_82F2A2F8
const FORCESET_HEIGHT: f32 = 2.5; // flt_82005548
const PITCH_NEAR_GROUND: f32 = 2.0; // flt_82001D9C
/// BrnPlayerDriverControls::KF_STICK_AFTERTOUCH_MODIFIER (0.25).
const STICK_AFTERTOUCH_MODIFIER: f32 = 0.25;

/// AddAirRam flags: bit0 world-space custom impulse; 0x2|0x8 body +Y; 0x400 -z; 0x800 -x;
/// 0x1000 +x (VehiclePhysics.cpp AddAirRam @0x825FE118). SetPlayerVehicleInShowtime uses
/// 5130 (0x140A) when the angular velocity's y >= 0, 3082 (0xC0A) otherwise.
pub const AIRRAM_WORLD: u32 = 1;
const AIRRAM_LAUNCH_RISING: u32 = 5130;
const AIRRAM_LAUNCH_FALLING: u32 = 3082;

// ---- host heuristics (NOT in the decomp) ----
/// UNCERTAIN: retail reads RaceCarState::mfTimeInAir (wheel/body contact) and the above-ground
/// ray (mAboveGroundTestResult). The Frame carries neither, so "airborne" is: no wheel on the
/// ground, no player contact event this tick and |vertical speed| above this value (m/s). A
/// body resting on its roof therefore counts as grounded. Looked in: CarSnapshot, bp_runtime
/// Event; no body-contact or ground-distance input exists.
const AIRBORNE_VERTICAL_SPEED: f32 = 0.5;
/// UNCERTAIN: the aftertouch axes are camera-relative in retail (camera X/Z flattened); the
/// Frame has no camera, so the basis follows the player's flattened velocity once it exceeds
/// this horizontal speed (m/s), else keeps the last basis (initially the car's heading).
const BASIS_MIN_SPEED: f32 = 1.0;

// =================================================================================================
// Vehicle score table.
// =================================================================================================

/// `BrnTraffic::VehicleClass`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VehicleClass {
    Car = 0,
    Van = 1,
    Bus = 2,
    BigRig = 3,
}
impl VehicleClass {
    pub fn from_u8(v: u8) -> Option<Self> {
        Some(match v {
            0 => Self::Car,
            1 => Self::Van,
            2 => Self::Bus,
            3 => Self::BigRig,
            _ => return None,
        })
    }
}

/// `BrnTraffic::VehicleScoreCategory`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ScoreCategory {
    Car,
    Van,
    Truck,
    Taxi,
    Limo,
    Bus,
    BigRig,
    TargetVehicle,
}

/// CrashModeScoring::GetVehicleScoreData @0x82312AB0, K_VEHICLE_SCORE_LOOKUP_TABLE read from X360
/// rodata @unk_82020FA8: (asset CgsID, category, score, multiplier). Names decoded with
/// CgsIDUnCompress @0x82815C78. The two buses (TUSB01/02) are the only multiplier vehicles.
pub const VEHICLE_SCORES: [(u64, ScoreCategory, i32, i32); 24] = {
    use ScoreCategory::*;
    [
        (0xBC45991F98700000, Car, 1150, 0),           // TASS01
        (0xBF2E4A6770360000, Car, 1000, 0),           // TUSCC01
        (0xBF2EAB1CD2D60000, Car, 1200, 0),           // TUSSL01
        (0xBCDC5901FE33C000, Car, 1300, 0),           // TEUMPV01
        (0xBF2E99150A360000, Car, 1400, 0),           // TUSPK01
        (0xBF2EACC070B60000, Car, 1250, 0),           // TUSSW01
        (0xBF2EAC91B07AD000, Car, 1450, 0),           // TUSSUV02
        (0xBF2EAC91B053C000, Car, 1500, 0),           // TUSSUV01
        (0xBF2EB9DF2F940000, Van, 1800, 0),           // TUSV02
        (0xBF2EB9DF85070000, Van, 2200, 0),           // TUSV02B
        (0xBF2EB9DE90E30000, Van, 2600, 0),           // TUSV01B
        (0xBF2E64BEC6280000, Van, 2650, 0),           // TUSGSV
        (0xBF2EAC9756400000, Van, 2700, 0),           // TUSSV
        (0xBF2EB9DE3B700000, Van, 2450, 0),           // TUSV01
        (0xBF2EAC9A4B160000, Van, 3350, 0),           // TUSSV01
        (0xBF2EA6A470308000, Van, 1850, 0),           // TUSRV02
        (0xBF2EAB5E9B59E000, Truck, 3400, 0),         // TUSSMT03
        (0xBF2EAB5E9B80F000, Truck, 3150, 0),         // TUSSMT04
        (0xBF2EAB5E9B0BC000, Truck, 3000, 0),         // TUSSMT01
        (0xBF2EAB5E9B32D000, Truck, 3200, 0),         // TUSSMT02
        (0xBF2E5301736BC000, Taxi, 1250, 0),          // TUSDTT01
        (0xBF2E8189D1760000, Limo, 5000, 0),          // TUSLM01
        (0xBF2E42A8A7700000, TargetVehicle, 6000, 1), // TUSB01 (bus)
        (0xBF2E42A99B940000, TargetVehicle, 6500, 1), // TUSB02 (bus)
    ]
};

/// GetVehicleScoreData @0x82312AB0: (base score, multiplier earned, category). Unknown types fall
/// back per class: car 750, van 2000, bus 5000, big rig 10000, all multiplier 0.
pub fn vehicle_score(class: VehicleClass, type_id: u64) -> (i32, i32, ScoreCategory) {
    if let Some(&(_, cat, score, mult)) = VEHICLE_SCORES.iter().find(|r| r.0 == type_id) {
        return (score, mult, cat);
    }
    match class {
        VehicleClass::Car => (750, 0, ScoreCategory::Car),
        VehicleClass::Van => (2000, 0, ScoreCategory::Van),
        VehicleClass::Bus => (5000, 0, ScoreCategory::Bus),
        VehicleClass::BigRig => (10000, 0, ScoreCategory::BigRig),
    }
}

/// GetOverallScore (inlined in ModeManager::SendModeStopMessages and
/// GameStateModule::UpdateRoadRulesManager): `(trunc(m * yards) * 100 + base) * multiplier`.
pub fn overall_score(distance_m: f32, base: i32, multiplier: i32) -> i32 {
    let yards = (distance_m * METRES_TO_YARDS) as i32;
    yards.wrapping_mul(100).wrapping_add(base).wrapping_mul(multiplier)
}

// =================================================================================================
// CrashModeScoring.
// =================================================================================================

#[derive(Debug, Clone, Copy, PartialEq)]
struct RecentCrash {
    traffic_index: u16,
    chain: u16,
    time: f32,
}

/// What one scored traffic car earned (GameStateModuleIO::VehicleHitAction, action 140).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VehicleHit {
    pub traffic_index: u16,
    pub class: VehicleClass,
    pub category: ScoreCategory,
    pub base_score: i32,
    pub multiplier_earned: i32,
    pub chain_bonus: i32,
    pub total_crashed: i32,
    pub total_multiplier: i32,
}

/// `BrnGameState::CrashModeScoring`.
#[derive(Debug, Clone)]
pub struct CrashScorer {
    recent: Vec<RecentCrash>,
    pos_last_frame: Vec3,
    pos_last_stored: Vec3,
    time_since_moved: f32,
    time_since_last_event: f32,
    time_since_mode_start: f32,
    distance_until_store: f32,
    boost_fraction: f32,
    player_crashing: bool,
    pub infinite: bool,
    pub base_score: i32,
    pub combo: i32,
    pub multiplier: i32,
    pub crashed: [i32; 4],
    about_to_reset_combo: bool,
    reset_combo_grace: f32,
    pub distance: f32,
    time_contacting_wall: f32,
    pub total_air_time: f32,
    current_jump: f32,
    pub longest_jump: f32,
}
impl Default for CrashScorer {
    /// ClearData @0x82320D10 (store for store).
    fn default() -> Self {
        Self {
            recent: Vec::new(),
            pos_last_frame: Vec3::ZERO,
            pos_last_stored: Vec3::ZERO,
            time_since_moved: 0.0,
            time_since_last_event: 0.0,
            time_since_mode_start: 0.0,
            distance_until_store: 0.0,
            boost_fraction: 1.0,
            player_crashing: true,
            infinite: false,
            base_score: 0,
            combo: 0,
            multiplier: 1,
            crashed: [0; 4],
            about_to_reset_combo: false,
            reset_combo_grace: 0.0,
            distance: 0.0,
            time_contacting_wall: 0.0,
            total_air_time: 0.0,
            current_jump: 0.0,
            longest_jump: 0.0,
        }
    }
}
impl CrashScorer {
    pub fn cars_crashed(&self) -> i32 {
        self.crashed.iter().sum()
    }
    pub fn overall_score(&self) -> i32 {
        overall_score(self.distance, self.base_score, self.multiplier)
    }
    fn recent_index(&self, traffic_index: u16) -> Option<usize> {
        self.recent.iter().position(|r| r.traffic_index == traffic_index)
    }
    /// IsActiveCrash @0x82312A30.
    fn is_active(&self, c: &RecentCrash) -> bool {
        self.time_since_mode_start - c.time < ACTIVE_CRASH_SECONDS
    }
    /// DealWithHitTrafficCar @0x82338558: returns the new victim's traffic index.
    pub fn hit_traffic_car(&mut self, player: EntityId, a: EntityId, b: EntityId) -> Option<u16> {
        const RACE_CAR: u8 = 1;
        const TRAFFIC: u8 = 2;
        let (victim, chain) = if a.owner() == RACE_CAR {
            if b.owner() != TRAFFIC || a.index() != player.index() || self.recent_index(b.index()).is_some() {
                return None;
            }
            (b.index(), 1)
        } else if b.owner() == RACE_CAR {
            if a.owner() != TRAFFIC || b.index() != player.index() || self.recent_index(a.index()).is_some() {
                return None;
            }
            (a.index(), 1)
        } else if a.owner() == TRAFFIC && b.owner() == TRAFFIC {
            let ca = self.recent_index(a.index()).map(|i| self.recent[i]);
            let cb = self.recent_index(b.index()).map(|i| self.recent[i]);
            match (ca, cb) {
                (Some(ca), None) if self.is_active(&ca) => (b.index(), ca.chain + 1),
                (None, Some(cb)) if self.is_active(&cb) => (a.index(), cb.chain + 1),
                _ => return None,
            }
        } else {
            return None;
        };
        if self.recent.len() >= MAX_RECENT_CRASHES {
            self.recent.remove(0);
        }
        self.recent.push(RecentCrash { traffic_index: victim, chain, time: self.time_since_mode_start });
        self.combo += 1;
        self.about_to_reset_combo = false;
        Some(victim)
    }
    /// DealWithScoreForVehicleClass @0x82338778.
    pub fn score_vehicle(&mut self, traffic_index: u16, class: VehicleClass, type_id: u64) -> VehicleHit {
        let (base, mult, category) = vehicle_score(class, type_id);
        let chain_bonus = match self.recent_index(traffic_index).map(|i| self.recent[i].chain) {
            Some(c) if c >= 2 => SCORE_BONUS_FOR_COMBO_CRASH * c as i32,
            _ => 0,
        };
        self.base_score += chain_bonus + base;
        self.multiplier += mult;
        self.crashed[class as usize] += 1;
        VehicleHit {
            traffic_index,
            class,
            category,
            base_score: base,
            multiplier_earned: mult,
            chain_bonus,
            total_crashed: self.cars_crashed(),
            total_multiplier: self.multiplier,
        }
    }
    /// Update @0x82320808. `in_air` stands for RaceCarState::mfTimeInAir > 0; `touching_wall`
    /// for mbContactingWall.
    fn update(&mut self, car: &CarSnapshot, boost_fraction: f32, in_air: bool, touching_wall: bool, dt: f32) {
        let linear = car.velocity.length();
        let angular = car.angular_velocity.length();
        let pos = car.position;
        self.time_since_mode_start += dt;
        self.time_since_moved += dt;
        self.time_since_last_event += dt;
        self.player_crashing = car.crashing;
        self.boost_fraction = boost_fraction;
        if touching_wall || !in_air {
            self.time_contacting_wall += dt;
            if self.time_contacting_wall > WALL_CONTACT_COMBO_BREAK_SECONDS && !self.about_to_reset_combo {
                self.reset_combo_grace = COMBO_BREAK_GRACE_SECONDS;
                self.about_to_reset_combo = true;
            }
        } else {
            self.time_contacting_wall = 0.0;
        }
        if self.about_to_reset_combo {
            self.reset_combo_grace -= dt;
            if self.reset_combo_grace <= 0.0 {
                self.about_to_reset_combo = false;
                self.combo = 0;
            }
        }
        if linear > MOVED_LINEAR_SPEED || angular > MOVED_ANGULAR_SPEED {
            self.time_since_moved = 0.0;
        }
        let set = |v: Vec3| v.abs().max_element() > FLT_EPSILON;
        if set(self.pos_last_frame) {
            let delta = self.pos_last_frame - pos;
            // BrnMath::Magnitude2D @0x822B1DD8 (XZ). UNCERTAIN: the mbResetCarTransform zeroing
            // has no Frame input; a teleport during showtime would count as travel.
            let moved = Vec3::new(delta.x, 0.0, delta.z).length();
            if !set(self.pos_last_stored) {
                self.pos_last_stored = self.pos_last_frame;
            }
            let stored = self.pos_last_stored - pos;
            if delta.dot(stored) >= 0.0 {
                self.distance += moved;
                if moved >= self.distance_until_store {
                    self.pos_last_stored = pos;
                    self.distance_until_store = DISTANCE_UNTIL_STORE_POSITION;
                } else {
                    self.distance_until_store -= dt;
                }
            } else {
                self.distance = (self.distance - moved).max(0.0);
            }
        }
        if in_air {
            self.current_jump += dt;
            self.total_air_time += dt;
            self.longest_jump = self.longest_jump.max(self.current_jump);
        } else {
            self.current_jump = 0.0;
        }
        self.pos_last_frame = pos;
    }
    /// HasCrashModeEnded @0x823129A0 (padding 0, as ModeManager::UpdateMode arm 12 passes).
    pub fn has_ended(&self) -> bool {
        if self.infinite {
            return false;
        }
        if !self.player_crashing {
            return true;
        }
        if self.boost_fraction > FLT_EPSILON || self.boost_fraction < -FLT_EPSILON {
            return false;
        }
        self.time_since_moved > IDLE_END_SECONDS && self.time_since_last_event > IDLE_END_SECONDS
    }
}

// =================================================================================================
// CrashPlayManager.
// =================================================================================================

/// `BrnWorld::CrashPlayManager` (the showtime meter).
#[derive(Debug, Clone, Default)]
pub struct CrashPlay {
    /// mfBoostPercentage, 0..=100.
    pub boost: f32,
    pub aftertouch: f32,
    pub difficulty: f32,
    pub bounce_timer: f32,
    lose_boost_grace: f32,
    bounces_on_ground: i32,
    time_since_last_in_air: f32,
    time_since_last_on_ground: f32,
    time_since_last_vehicle_impact: f32,
    crash_play_time: f32,
    earning_air_time_boost: bool,
    about_to_lose_boost: bool,
    charge_pending: bool,
    bounce_prompt: bool,
    last_pos: Vec3,
    recent_crash_set: Vec<u32>,
}
impl CrashPlay {
    /// Activate @0x822C31A8.
    pub fn activate() -> Self {
        Self {
            boost: INITIAL_MIN_BOOST,
            aftertouch: MAX_AFTERTOUCH_POWER,
            earning_air_time_boost: true,
            time_since_last_vehicle_impact: MIN_TIME_BETWEEN_AIR_RAMS,
            ..Default::default()
        }
    }
    fn clamp(&mut self) {
        // ClampBoostLevel: rwmath Clamp (a NaN meter comes out 100).
        self.boost = if self.boost.is_nan() { MAX_BOOST } else { self.boost.clamp(0.0, MAX_BOOST) };
    }
    /// IsBounceBoosting (BrnCrashPlayDebugComponent.h): mfBounceBoostTimer > 0.
    pub fn bouncing(&self) -> bool {
        self.bounce_timer > 0.0
    }
    /// GetAftertouchLevel in showtime (0x823000E8): 1.0 while power > 0.001, else 0.
    pub fn aftertouch_level(&self) -> f32 {
        if self.aftertouch > AFTERTOUCH_LEVEL_THRESHOLD {
            1.0
        } else {
            0.0
        }
    }
    /// GetShowtimeTrafficDensityScale @0x822A8088.
    pub fn traffic_density_scale(&self) -> f32 {
        (MAX_TRAFFIC_DENSITY - MIN_TRAFFIC_DENSITY).mul_add(1.0 - self.difficulty, MIN_TRAFFIC_DENSITY)
    }
    /// Update @0x82306530 (UpdateMomentum + UpdateBounceBoost + the grace floor). Returns whether
    /// the bounce prompt changed (SetBouncePromptNeeded's edge, event 51).
    fn update(&mut self, dt: f32, pos: Vec3, in_air: bool, bounce_button: bool) {
        self.crash_play_time += dt;
        self.time_since_last_vehicle_impact += dt;
        // ---- UpdateMomentum @0x823020D0 ----
        if self.last_pos.abs().max_element() > FLT_EPSILON {
            let d = pos - self.last_pos;
            self.boost = BOOST_FOR_DISTANCE_TRAVELLED.mul_add(Vec3::new(d.x, 0.0, d.z).length(), self.boost);
        }
        self.last_pos = pos;
        if in_air {
            self.time_since_last_on_ground += dt;
            if self.time_since_last_on_ground > TIME_NO_GROUND_TO_COUNT_AS_AIR {
                self.time_since_last_in_air = 0.0;
                self.bounce_prompt = false;
            }
        } else {
            self.time_since_last_on_ground = 0.0;
            self.time_since_last_in_air += dt;
            if self.time_since_last_in_air > TIME_ON_GROUND_NO_PENALTY {
                self.boost = (-COST_FOR_BEING_ON_GROUND).mul_add(dt, self.boost);
            }
            // KF_TIME_ON_GROUND_PROMPT_NEEDED (0.4, 0x82CDB544): the HUD bounce prompt.
            if self.time_since_last_in_air > 0.4 {
                self.bounce_prompt = self.boost > 0.0;
            }
        }
        if self.earning_air_time_boost {
            if in_air {
                self.boost = BOOST_FOR_INITIAL_AIRTIME.mul_add(dt, self.boost);
                self.clamp();
            } else {
                self.earning_air_time_boost = false;
            }
        }
        if self.about_to_lose_boost {
            self.lose_boost_grace -= dt;
            if !(self.lose_boost_grace > 0.0) {
                self.about_to_lose_boost = false;
                self.boost -= if self.bounces_on_ground == 1 { COST_FOR_1_BOUNCE_ON_GROUND } else { COST_FOR_2_BOUNCES_ON_GROUND };
            }
        }
        self.clamp();
        let rate = if self.time_since_last_in_air.abs() <= 1e-6 { AFTERTOUCH_AIR_DECAY } else { AFTERTOUCH_GROUND_DECAY };
        self.aftertouch = (-dt).mul_add(rate, self.aftertouch).max(0.0);
        if self.boost.abs() <= 1e-6 {
            self.aftertouch = (-dt).mul_add(AFTERTOUCH_NO_BOOST_DECAY, self.aftertouch).max(0.0);
        }
        // ---- UpdateBounceBoost @0x822A7CD0 ----
        if self.boost.abs() <= 1e-6 {
            self.bounce_timer = 0.0;
        } else if bounce_button && self.bounce_timer < MINIMUM_BOUNCE_BOOST_TIME {
            self.bounce_timer = MAXIMUM_BOUNCE_BOOST_TIME;
            self.charge_pending = true;
        }
        if self.bounce_timer > 0.0 {
            self.bounce_timer -= dt;
        }
        // ---- the opening grace period ----
        if self.crash_play_time <= INITIAL_GRACE_PERIOD {
            self.aftertouch = MAX_AFTERTOUCH_POWER;
            self.boost = self.boost.max(INITIAL_MIN_BOOST);
        }
    }
    /// OnBounce @0x822A7EF8 (JustBouncedAction 144). Returns the boost spent.
    fn on_bounce(&mut self, on_car: bool, from_stationary: bool) -> f32 {
        let mut spent = 0.0;
        if self.bouncing() && self.charge_pending {
            self.charge_pending = false;
            spent = (COST_FOR_BOUNCE_BOOST_HARD - COST_FOR_BOUNCE_BOOST_EASY).mul_add(self.difficulty, COST_FOR_BOUNCE_BOOST_EASY);
            self.boost -= spent;
            self.clamp();
        }
        if on_car {
            self.bounces_on_ground = 0;
            self.about_to_lose_boost = false;
        } else {
            self.bounces_on_ground += 1;
            if !self.about_to_lose_boost {
                self.lose_boost_grace = LOSE_BOOST_GRACE_PERIOD;
                self.about_to_lose_boost = true;
            }
        }
        if from_stationary {
            self.aftertouch = (self.aftertouch + AFTERTOUCH_FOR_STATIONARY_BOUNCE_BOOST).min(MAX_AFTERTOUCH_POWER);
        }
        spent
    }
    /// OnCarCrash @0x822C3280 (reached through HandlePlayerToVehicleImpact @0x822D5928).
    fn on_car_crash(&mut self, vehicle: u32) {
        if self.recent_crash_set.contains(&vehicle) {
            return;
        }
        // FixedRingBuffer<EntityId,32> mRecentCrashSet.
        if self.recent_crash_set.len() >= 32 {
            self.recent_crash_set.remove(0);
        }
        self.recent_crash_set.push(vehicle);
        self.aftertouch = (self.aftertouch + AFTERTOUCH_FOR_CAR_IMPACT).min(MAX_AFTERTOUCH_POWER);
        if self.time_since_last_vehicle_impact >= MIN_TIME_BETWEEN_AIR_RAMS {
            self.time_since_last_vehicle_impact = 0.0;
        }
    }
    /// OnVehicleHitConfirmed @0x822C3348 (VehicleHitAction 140).
    fn on_vehicle_hit(&mut self, base_score: i32, chain_bonus: i32, total_hit: i32) {
        if chain_bonus == 0 {
            let s = (base_score as f32).clamp(LOWER_LIMIT_VEHICLE_SCORE, UPPER_LIMIT_VEHICLE_SCORE);
            let scaled = (s - LOWER_LIMIT_VEHICLE_SCORE) / (UPPER_LIMIT_VEHICLE_SCORE - LOWER_LIMIT_VEHICLE_SCORE);
            self.boost += scaled.mul_add(BOOST_FOR_VEHICLE_IMPACT_HIGH - BOOST_FOR_VEHICLE_IMPACT_LOW, BOOST_FOR_VEHICLE_IMPACT_LOW);
            self.clamp();
        }
        if total_hit > 0 {
            self.difficulty = (total_hit as f32 / EASY_TO_HARD_OVER_N_VEHICLES).clamp(0.0, 1.0);
            if total_hit % AWARD_BOOST_EVERY_N_VEHICLES == 0 {
                self.boost = (BOOST_FOR_EVERY_10_CARS_HIT_HI - BOOST_FOR_EVERY_10_CARS_HIT_LO).mul_add(self.difficulty, self.boost)
                    + BOOST_FOR_EVERY_10_CARS_HIT_LO;
                self.clamp();
            }
        }
    }
}

// =================================================================================================
// RaceCarPhysics showtime singleton.
// =================================================================================================

/// The `PlayerParameters` subset Showtime drives (RaceCarPhysics.h msPlayerParams).
#[derive(Debug, Clone, Default)]
pub struct BouncePhysics {
    /// mbBounceBoosting (lbBounceBoosting): the physics-side latch.
    pub bounce_boosting: bool,
    just_bounced: bool,
    car_bounce: bool,
    pub chain: i32,
    should_bounce_boost: bool,
    bounce_boost_pending: bool,
    disable_showtime: bool,
    launch_active: bool,
    time_until_push: f32,
    aim: Vec3,
}

/// One bounce the physics reported this tick (GetRecentBounce @0x825B8B08 -> event 52).
#[derive(Debug, Clone, Copy, PartialEq)]
struct Bounce {
    on_car: bool,
    from_stationary: bool,
    /// `JustBouncedAction::mu8EventByte7`.
    good_impact: bool,
}

// =================================================================================================
// Start gate (for the manager).
// =================================================================================================

/// `ProgressionManager::AreRoadRulesAvailable` @0x82311520 (BrnProgressionManager.cpp:638-652):
/// `Profile::GetMedalCountFromTheStart() >= 4`, or either par road-rule tally non-zero.
/// The host / manager fills this from `Progression::medals` and the road-rule records; the
/// default is the C++ fresh profile (no medals, no ruled road), which refuses the gate.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct RoadRuleProgression {
    /// `Profile::muMedalCountFromTheStart` (`Progression::medals`).
    pub medals_from_the_start: u32,
    /// `miNumberOfParCrashRoadRulesRuledByPlayer`.
    pub par_crash_roads_ruled: u32,
    /// `miNumberOfParTimeRoadRulesRuledByPlayer`.
    pub par_time_roads_ruled: u32,
}
impl RoadRuleProgression {
    /// `MEDALS_FOR_ROAD_RULES` in the C++ `>= 4u` test.
    pub const MEDALS_REQUIRED: u32 = 4;
    /// `AreRoadRulesAvailable` @0x82311520.
    pub fn available(&self) -> bool {
        self.medals_from_the_start >= Self::MEDALS_REQUIRED
            || self.par_crash_roads_ruled != 0
            || self.par_time_roads_ruled != 0
    }
}

/// `GameStateModule::ShouldStartShowtimeMode` @0x82356B18, the free-drive half the manager owns:
/// the progression gate, the 2 s post-mode lockout, the 0.01 s both-bumpers hold, and the
/// and-chain of remaining console terms (`allowed`). The sim-timer refusal
/// (BrnGameStateModule_Showtime.cpp:@0x82356BF0) and the online terms are not modelled: this
/// port has no sim-timer requests and no online modes. Call [`ShowtimeStartGate::update`] every
/// free-drive tick; [`ShowtimeStartGate::ended`] when a Showtime session ends (OnModeEnd).
#[derive(Debug, Clone)]
pub struct ShowtimeStartGate {
    hold: f32,
    lockout: f32,
}
impl Default for ShowtimeStartGate {
    fn default() -> Self {
        // BrnGameStateModule.h: mfTimeSinceLastCrashMode = 2.0 initially.
        Self { hold: START_HOLD_SECONDS, lockout: POST_MODE_LOCKOUT_SECONDS }
    }
}
impl ShowtimeStartGate {
    /// True on the one tick the hold expires with every condition met. Order follows
    /// ShouldStartShowtimeMode: (1) progression refusal, which touches no state and does NOT
    /// re-arm the hold (@0x82356B5C); (2) lockout, which decrements and re-arms the hold (@0x82356BB4);
    /// (3) the conditions, which re-arm the hold on refusal (@0x82356D7C); (4) hold -= dt.
    pub fn update(&mut self, dt: f32, pressed: bool, allowed: bool, progression: RoadRuleProgression) -> bool {
        if !progression.available() {
            return false;
        }
        if self.lockout > 0.0 {
            self.lockout -= dt;
            self.hold = START_HOLD_SECONDS;
            return false;
        }
        if !(pressed && allowed) {
            self.hold = START_HOLD_SECONDS;
            return false;
        }
        self.hold -= dt;
        self.hold <= 0.0
    }
    /// OnModeEnd @0x823767xx (BrnGameStateModule_gTD_00.cpp:541-544): re-arm the 2 s lockout.
    pub fn ended(&mut self) {
        self.lockout = POST_MODE_LOCKOUT_SECONDS;
        self.hold = START_HOLD_SECONDS;
    }
    /// Remaining post-mode lockout (`mfTimeSinceLastCrashMode`), seconds.
    pub fn lockout_remaining(&self) -> f32 {
        self.lockout
    }
}

// =================================================================================================
// The mode.
// =================================================================================================

#[derive(Debug, Default)]
pub struct ShowtimeMode {
    pub scorer: CrashScorer,
    pub play: CrashPlay,
    pub physics: BouncePhysics,
    pending: Vec<u16>,
    pending_delay: i32,
    requested: Option<u16>,
    answered: bool,
    basis_z: Vec3,
    contact_this_tick: bool,
    car_contact_this_tick: bool,
    ended: bool,
    reported: bool,
    ended_notice: bool,
    exited: bool,
    last_score: Option<(u64, u32)>,
    traffic_scale_sent: f32,
    hits: Vec<VehicleHit>,
}

impl ShowtimeMode {
    /// Every traffic car scored this session (VehicleHitAction 140 records).
    pub fn hits(&self) -> &[VehicleHit] {
        &self.hits
    }
    pub fn score(&self) -> u64 {
        self.scorer.overall_score().max(0) as u64
    }
    fn is_player(e: EntityId, player: EntityId) -> bool {
        e.same_entity(player)
    }
    fn traffic(&self) -> Request {
        Request::ShowtimeTraffic {
            active: true,
            density_scale: TRAFFIC_DENSITY_SCALE,
            big_vehicle_percent: BIG_VEHICLE_PERCENT,
            top_up_scale: self.play.traffic_density_scale(),
        }
    }
    fn camera_basis(&mut self, car: &CarSnapshot) -> (Vec3, Vec3) {
        let flat = Vec3::new(car.velocity.x, 0.0, car.velocity.z);
        if flat.length() > BASIS_MIN_SPEED {
            self.basis_z = flat.normalize();
        }
        if self.basis_z == Vec3::ZERO {
            let f = car.forward();
            let f = Vec3::new(f.x, 0.0, f.z);
            self.basis_z = if f.length_squared() > 0.0 { f.normalize() } else { Vec3::Z };
        }
        // RW camera xAxis = up x at (flattened, normalised, as UpdateAftertouch does).
        (Vec3::Y.cross(self.basis_z).normalize_or_zero(), self.basis_z)
    }
    fn in_air(&self, car: &CarSnapshot) -> bool {
        car.wheels_on_ground == 0 && !self.contact_this_tick && car.velocity.y.abs() > AIRBORNE_VERTICAL_SPEED
    }

    /// RaceCarPhysics::SetPlayerVehicleInShowtime @0x826000F8 (the launch).
    fn launch(&mut self, car: &CarSnapshot, out: &mut Output) {
        self.physics = BouncePhysics { bounce_boost_pending: true, ..Default::default() };
        if car.wheels_on_ground == 0 || car.crashing {
            self.physics.time_until_push = ALREADY_AIRBORNE_PUSH_DELAY;
            return;
        }
        let mut dir = Vec3::new(car.velocity.x, 0.0, car.velocity.z);
        if dir.length() <= LAUNCH_MIN_SPEED2D {
            dir = car.forward();
        }
        let mut push = dir.normalize_or_zero();
        push.y = 0.0; // flt_82FB7E28 (dev-watch, ships 0.0)
        let push = push * LAUNCH_PUSH_SPEED;
        out.request(Request::SetPlayerVelocity { linear: push, angular: car.angular_velocity });
        let flags = if car.angular_velocity.y < 0.0 { AIRRAM_LAUNCH_FALLING } else { AIRRAM_LAUNCH_RISING };
        out.request(Request::PlayerAirRam {
            flags,
            factor: LAUNCH_AIRRAM_FACTOR,
            decay: LAUNCH_AIRRAM_DECAY,
            impulse: Vec3::ZERO,
            position: Vec3::ZERO,
        });
        self.physics.time_until_push = TIMEUNTILPUSH_DELAY;
        self.physics.launch_active = true;
    }

    /// RaceCarPhysics::UpdateAftertouch @0x8262EBE8 + UpdateShowtimePhysics @0x825FFBD8 +
    /// CapShowtimeVelocities @0x825D7600. Returns the bounce reported to the game side.
    fn update_physics(&mut self, car: &CarSnapshot, controls: &Controls, air_time: f32, dt: f32, out: &mut Output) -> Option<Bounce> {
        if !car.crashing {
            return None; // UpdateAftertouch's IsCrashing() gate
        }
        let (cam_x, cam_z) = self.camera_basis(car);
        let button = self.play.bouncing(); // BrnPlayerDriverControls::mbBoostBounce
        let mut enable = self.play.aftertouch_level();
        if !self.physics.bounce_boosting {
            enable *= if air_time > AIRTIME_GATE { AT_ENABLE_AIR_FACTOR } else { AT_ENABLE_GROUND_FACTOR };
        }
        let near_ground = !self.in_air(car);
        if enable > 0.0 {
            // GetAftertouchValues @0x825B2E88. UNCERTAIN: the pad form reads the left stick Y
            // (mfForwardSteering); Controls has none, so the steering-wheel form
            // (gas - brake) * -0.25 is used.
            let yaw = controls.steer * STICK_AFTERTOUCH_MODIFIER;
            let pitch = (controls.accelerate - controls.brake) * -STICK_AFTERTOUCH_MODIFIER;
            let pitch_scale = if pitch >= 0.0 { AT_FORCE_PITCH_UP } else { AT_FORCE_PITCH_DOWN };
            let mut force = cam_x * (yaw * -AT_FORCE_YAW * enable) + cam_z * (pitch * -pitch_scale * enable);
            if self.physics.bounce_boosting {
                force *= AT_BOOST_MULTIPLIER;
            }
            if force.length_squared() > FLT_EPSILON {
                out.request(Request::ApplyPlayerForce { force });
            }
            // The yaw angular impulse is worldUp * scalar * -2000 with scalar == 0.0 in retail
            // (GetAftertouchValues' third output): structurally dead, not emitted.
            let roll = Vec3::Y * (yaw.abs() * AT_LEVER_IMPULSE_YAW * dt * enable);
            if roll.length_squared() > FLT_EPSILON {
                let at = if yaw > 0.0 { car.position + cam_x * AT_LEVER_ARM } else { car.position - cam_x * AT_LEVER_ARM };
                out.request(Request::ApplyPlayerImpulseAt { impulse: roll, at });
            }
            // UNCERTAIN: "verticalDistance < 2.0" uses the near-ground heuristic.
            if near_ground || !(pitch > 0.0) {
                let wheelie = Vec3::Y * (pitch.abs() * AT_LEVER_IMPULSE_PITCH * dt * enable);
                if wheelie.length_squared() > FLT_EPSILON {
                    let at = if pitch > 0.0 { car.position + cam_z * AT_LEVER_ARM } else { car.position - cam_z * AT_LEVER_ARM };
                    out.request(Request::ApplyPlayerImpulseAt { impulse: wheelie, at });
                }
            }
            let _ = PITCH_NEAR_GROUND; // the 2.0 m gate (see UNCERTAIN above)
        }

        // ---- UpdateShowtimePhysics ----
        let p = &mut self.physics;
        let bouncing = !(enable > 0.0) || car.velocity.length() < BOUNCE_VELOCITY_SCALE;
        let mut did_bounce = false;
        let mut bounced_this_frame = false;
        let mut was_good = false;
        let mut good_impact = false;
        p.disable_showtime = bouncing;
        // SetJustBounced: UNCERTAIN trigger -- retail latches it from the deformation contacts;
        // here any player contact event this tick.
        if self.contact_this_tick {
            p.just_bounced = true;
            p.car_bounce = self.car_contact_this_tick;
        }
        if p.just_bounced {
            p.bounce_boosting = p.bounce_boost_pending || p.time_until_push > 0.0;
            p.just_bounced = false;
            bounced_this_frame = true;
            p.should_bounce_boost = false;
            p.launch_active = true;
            if bouncing || !p.bounce_boosting {
                p.chain = 0;
            } else {
                did_bounce = true;
                good_impact = true;
                p.chain += 1;
            }
        }
        // The force-set bounce: button held, near the ground (or in fresh car contact), no
        // bounce yet this frame. UNCERTAIN: !mbHasAir / verticalDistance < FORCESET_HEIGHT use
        // the near-ground heuristic.
        let _ = FORCESET_HEIGHT;
        if near_ground && button && !did_bounce {
            p.bounce_boosting = true;
            did_bounce = true;
            good_impact = true;
            was_good = true;
            bounced_this_frame = true;
            p.should_bounce_boost = false;
        }
        p.should_bounce_boost = p.should_bounce_boost || !button;
        p.bounce_boost_pending = button;
        let _ = good_impact;

        let mut linear = car.velocity;
        let mut angular = car.angular_velocity;
        let mut velocity_changed = false;
        if did_bounce {
            let mut dir = Vec3::Y;
            let mut factor = BOUNCE_AIRRAM_FACTOR_DEV;
            if p.bounce_boosting {
                if was_good {
                    factor = BOUNCE_AIRRAM_FACTOR;
                    let floor = BOUNCE_VELOCITY_SCALE + 1.0;
                    if linear.y < floor {
                        linear.y = floor;
                        velocity_changed = true;
                    }
                    out.request(Request::ApplyPlayerAngularImpulse { impulse: cam_x * BOUNCE_SPIN_SCALE });
                    dir = (cam_z + Vec3::Y).normalize();
                } else {
                    factor = BOUNCE_AIRRAM_FACTOR_NB;
                }
            }
            if factor > 0.0 {
                out.request(Request::PlayerAirRam { flags: AIRRAM_WORLD, factor, decay: BOUNCE_AIRRAM_DECAY, impulse: dir, position: Vec3::ZERO });
            }
        }
        if p.time_until_push > 0.0 {
            p.time_until_push -= dt;
            if p.time_until_push <= 0.0 {
                if p.launch_active {
                    // UNCERTAIN: mAimDirection is written by SetShowtimeAimDirection (game action
                    // 146), whose producer was not traced; zero here, so the pop goes straight up.
                    let dir = (Vec3::Y + p.aim).normalize();
                    out.request(Request::PlayerAirRam { flags: AIRRAM_WORLD, factor: PUSH_AIRRAM_FACTOR, decay: PUSH_AIRRAM_DECAY, impulse: dir, position: Vec3::ZERO });
                    out.request(Request::ApplyPlayerAngularImpulse { impulse: cam_x * PUSH_SPIN_SCALE });
                }
                p.bounce_boosting = true;
                p.should_bounce_boost = false;
            }
        }
        // CapShowtimeVelocities (only once a launch / bounce armed it).
        if p.launch_active {
            let (ang_cap, lin_cap) = if p.bounce_boosting { (CAP_ANGULAR_BOOST, CAP_LINEAR_BOOST) } else { (CAP_ANGULAR, CAP_LINEAR) };
            if angular.length() > ang_cap {
                angular = angular.normalize() * ang_cap;
                velocity_changed = true;
            }
            let original = linear;
            let mut mag = linear.length();
            let mut unit = linear.normalize_or_zero();
            let mut changed = false;
            // IsPlayerVehicleWithUncappedShowtimeSpeed: mfUncappedSpeedTimer has no writer of a
            // positive value in the decomp, so the vertical cap always applies.
            if mag.abs() > FLT_EPSILON {
                let limit = CAP_VERTICAL_SPEED / lin_cap;
                if unit.y > limit {
                    unit.y = limit;
                    changed = true;
                }
            }
            if mag > lin_cap {
                mag = lin_cap;
                changed = true;
            }
            if changed {
                let mut capped = unit * mag;
                if 0.0 > original.y {
                    capped.y = original.y;
                }
                linear = capped;
                velocity_changed = true;
            }
        }
        if velocity_changed {
            out.request(Request::SetPlayerVelocity { linear, angular });
        }
        bounced_this_frame.then_some(Bounce { on_car: p.car_bounce && !was_good, from_stationary: was_good, good_impact })
    }
}

impl GameMode for ShowtimeMode {
    fn kind(&self) -> ModeKind {
        ModeKind::Showtime
    }
    fn start(&mut self, ctx: &ModeContext, scoring: &mut ScoringSystem, out: &mut Output) {
        *self = Self { pending_delay: PENDING_DELAY_INIT, ..Default::default() };
        scoring.add_racer(ctx.setup.player.entity, true, ctx.setup.player.position);
        self.play = CrashPlay::activate();
        out.request(Request::EnterShowtime);
        out.request(Request::Camera(CameraHint::Showtime));
        out.request(Request::SetTrafficDensity(TRAFFIC_DENSITY_SCALE));
        self.traffic_scale_sent = self.play.traffic_density_scale();
        out.request(self.traffic());
        let car = ctx.setup.player;
        self.launch(&car, out);
        out.notice(Notice::ShowtimeStarted);
    }
    /// The 0.0002 s intro is one console mode update (IntroState::Update @0x823164A0 posts NEXT
    /// once it is spent); the manager spends exactly one tick in Intro, during which the host
    /// applies EnterShowtime.
    fn intro_seconds(&self) -> f32 {
        INTRO_SECONDS
    }
    fn has_timed_intro(&self) -> bool {
        false
    }
    fn countdown_seconds(&self) -> Option<f32> {
        None
    }
    fn handle_event(&mut self, ctx: &ModeContext, ev: &TickEvent, _frame: &Frame, _scoring: &mut ScoringSystem, _out: &mut Output) {
        let player = ctx.setup.player.entity;
        match &ev.event {
            Event::VehicleCollision(c) | Event::HeavyCollision(c) => {
                let a = EntityId::from_word(c.a);
                let b = c.b.map(EntityId::from_word);
                let player_a = Self::is_player(a, player);
                let player_b = b.is_some_and(|b| Self::is_player(b, player));
                if player_a || player_b {
                    self.contact_this_tick = true;
                    if let Some(other) = if player_a { b } else { Some(a) } {
                        self.car_contact_this_tick = true;
                        // HandlePlayerToVehicleImpact: UNCERTAIN, the 0.08 normal-stress gate
                        // (KF_MIN_CRASH_MAGNITUDE_REACTION) has no runtime equivalent.
                        self.play.on_car_crash(other.word());
                    }
                }
                // GameStateModule::ProcessContacts leg 2: traffic contacts only, while the
                // pending stack has room.
                if let Some(b) = b {
                    if self.pending.len() < MAX_PENDING_CRASHES {
                        if let Some(victim) = self.scorer.hit_traffic_car(player, a, b) {
                            self.pending.push(victim);
                        }
                    }
                }
            }
            Event::CarCrashed { entity, .. } if Self::is_player(*entity, player) => {
                self.contact_this_tick = true;
            }
            Event::TrafficTypeResponse { traffic_index, class, type_id } => {
                if self.requested == Some(*traffic_index) && !self.answered {
                    if let Some(class) = VehicleClass::from_u8(*class) {
                        let hit = self.scorer.score_vehicle(*traffic_index, class, *type_id);
                        self.play.on_vehicle_hit(hit.base_score, hit.chain_bonus, hit.total_crashed);
                        self.hits.push(hit);
                    }
                    self.answered = true;
                }
            }
            _ => {}
        }
    }
    fn update(&mut self, _ctx: &ModeContext, frame: &Frame, _scoring: &mut ScoringSystem, out: &mut Output) {
        let dt = frame.dt;
        let car = frame.player;
        // ---- UpdateShowtimeMode @0x82380EF8 legs 2/3 ----
        // A request is answered on the tick after it is made; a missing answer is dropped
        // (the console asserts at :1611 and invalidates the index).
        if self.requested.is_some() && (self.answered || self.pending_delay < TRAFFIC_RESPONSE_FRAMES) {
            self.requested = None;
        }
        if !self.pending.is_empty() {
            self.pending_delay -= 1;
            if self.pending_delay <= 0 {
                let idx = self.pending.pop().unwrap(); // Peek + Pop: LIFO
                out.request(Request::QueryTrafficType { traffic_index: idx });
                self.requested = Some(idx);
                self.answered = false;
                self.pending_delay = TRAFFIC_RESPONSE_FRAMES;
            }
        }

        let in_air = self.in_air(&car);
        // ---- CrashPlayManager::Update (only while the player car is crashing) ----
        if car.crashing {
            self.play.update(dt, car.position, in_air, frame.controls.boost);
        }
        let air_time = self.scorer.current_jump;
        // ---- physics ----
        if let Some(b) = self.update_physics(&car, &frame.controls, air_time, dt, out) {
            self.play.on_bounce(b.on_car, b.from_stationary);
            if b.on_car && b.good_impact {
                out.notice(Notice::ShowtimeBounce);
            }
        }
        // ---- CrashModeScoring::Update ----
        // UNCERTAIN: mbContactingWall -> a world contact this tick.
        let wall = self.contact_this_tick && !self.car_contact_this_tick;
        self.scorer.update(&car, self.play.boost * 0.01, in_air, wall, dt);
        self.contact_this_tick = false;
        self.car_contact_this_tick = false;

        let scale = self.play.traffic_density_scale();
        if scale != self.traffic_scale_sent {
            self.traffic_scale_sent = scale;
            out.request(self.traffic());
        }
        let now = (self.score(), self.scorer.multiplier.max(0) as u32);
        if self.last_score != Some(now) {
            self.last_score = Some(now);
            out.notice(Notice::ShowtimeScore { score: now.0, multiplier: now.1 });
        }
        // ---- ModeManager::UpdateMode arm 12: HasCrashModeEnded(0.0) ----
        if !self.ended && self.scorer.has_ended() {
            self.ended = true;
            self.ended_notice = true;
            out.notice(Notice::ShowtimeEnded { score: self.score() });
        }
    }
    fn should_finish(&mut self, _ctx: &ModeContext, _scoring: &ScoringSystem) -> Option<Outcome> {
        if self.ended && !self.reported {
            self.reported = true;
            return Some(Outcome::Success { rank: 0 });
        }
        None
    }
    fn results(&self, _ctx: &ModeContext, scoring: &ScoringSystem, outcome: Outcome) -> Results {
        let mut r = Results::new(ModeKind::Showtime, outcome);
        r.score = Some(self.score());
        r.time = Some(scoring.elapsed);
        // Retail results show "cars crashed" (GetNumCarsCrashed); carried in `takedowns`.
        r.takedowns = Some(self.scorer.cars_crashed().max(0) as u32);
        r
    }
    fn hud(&self, _scoring: &ScoringSystem) -> ModeHud {
        ModeHud {
            score: Some(self.score()),
            multiplier: Some(self.scorer.multiplier.max(0) as u32),
            combo_points: Some(self.scorer.combo.max(0) as u64),
            takedowns: Some((self.scorer.cars_crashed().max(0) as u32, 0)),
            label: Some("Showtime"),
            meter: Some(self.play.boost / MAX_BOOST),
            ..Default::default()
        }
    }
    /// HandleStopModeAction / OnModeEnd: crash play deactivated, traffic rules restored, the car
    /// handed back to normal crash recovery.
    fn cleanup(&mut self, out: &mut Output) {
        if self.exited {
            return;
        }
        self.exited = true;
        if !self.ended_notice {
            self.ended_notice = true;
            out.notice(Notice::ShowtimeEnded { score: self.score() });
        }
        self.pending.clear();
        self.requested = None;
        self.play = CrashPlay::default(); // Deactivate: meter 0, inactive
        out.request(Request::ExitShowtime);
        out.request(Request::ShowtimeTraffic { active: false, density_scale: 1.0, big_vehicle_percent: 0, top_up_scale: 1.0 });
        out.request(Request::ResetPlayer);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bus_rows_carry_the_multiplier_and_unknowns_fall_back_by_class() {
        assert_eq!(vehicle_score(VehicleClass::Bus, 0xBF2E42A8A7700000), (6000, 1, ScoreCategory::TargetVehicle));
        assert_eq!(vehicle_score(VehicleClass::Car, 0xBF2E4A6770360000), (1000, 0, ScoreCategory::Car));
        assert_eq!(vehicle_score(VehicleClass::BigRig, 7), (10000, 0, ScoreCategory::BigRig));
        assert_eq!(vehicle_score(VehicleClass::Van, 7).0, 2000);
        assert_eq!(BIG_VEHICLE_PERCENT, 100);
    }

    #[test]
    fn overall_score_is_yards_times_100_plus_base_times_multiplier() {
        // 10 m = 10.936 yd -> 10 yd.
        assert_eq!(overall_score(10.0, 1500, 3), (1000 + 1500) * 3);
        assert_eq!(overall_score(0.0, 0, 1), 0);
    }

    #[test]
    fn chain_bonus_needs_an_active_crash_and_two_links() {
        let player = bp_runtime::PLAYER;
        let t = |i| EntityId::new(2, i, 0);
        let mut s = CrashScorer::default();
        assert_eq!(s.hit_traffic_car(player, player, t(5)), Some(5));
        assert_eq!(s.hit_traffic_car(player, t(5), player), None, "already recorded");
        assert_eq!(s.hit_traffic_car(player, t(5), t(6)), Some(6));
        assert_eq!(s.score_vehicle(6, VehicleClass::Car, 0).chain_bonus, 2000);
        assert_eq!(s.score_vehicle(5, VehicleClass::Car, 0).chain_bonus, 0);
        assert_eq!(s.combo, 2);
    }

    #[test]
    fn start_gate_holds_then_locks_out() {
        let open = RoadRuleProgression { medals_from_the_start: 4, ..Default::default() };
        let mut g = ShowtimeStartGate { hold: START_HOLD_SECONDS, lockout: 0.0 };
        assert!(!g.update(0.005, true, true, open));
        assert!(g.update(0.006, true, true, open));
        g.ended();
        let mut fired = 0;
        for _ in 0..119 {
            fired += g.update(1.0 / 60.0, true, true, open) as u32;
        }
        assert_eq!(fired, 0, "2 s lockout");
        for _ in 0..3 {
            fired += g.update(1.0 / 60.0, true, true, open) as u32;
        }
        assert!(fired >= 1);
    }

    #[test]
    fn fresh_profile_never_starts_showtime_offline() {
        // ProgressionManager::AreRoadRulesAvailable is false on a fresh profile (0 medals, no
        // ruled road), so the console's gate refuses; the lockout is not decremented either.
        let fresh = RoadRuleProgression::default();
        assert!(!fresh.available());
        let mut g = ShowtimeStartGate::default();
        for _ in 0..600 {
            assert!(!g.update(1.0 / 60.0, true, true, fresh));
        }
        assert_eq!(g.lockout_remaining(), POST_MODE_LOCKOUT_SECONDS, "lockout untouched");
    }

    #[test]
    fn each_progression_term_opens_the_gate_alone() {
        let three = RoadRuleProgression { medals_from_the_start: 3, ..Default::default() };
        assert!(!three.available(), "needs >= 4 medals");
        assert!(RoadRuleProgression { medals_from_the_start: 4, ..Default::default() }.available());
        assert!(RoadRuleProgression { par_crash_roads_ruled: 1, ..Default::default() }.available());
        assert!(RoadRuleProgression { par_time_roads_ruled: 1, ..Default::default() }.available());
    }

    #[test]
    fn closed_progression_does_not_rearm_or_drain_the_hold() {
        // Progress made before the gate closed survives: the refusal branch returns before the
        // re-arm (@0x82356B5C), unlike the conditions refusal (@0x82356D7C).
        let open = RoadRuleProgression { medals_from_the_start: 4, ..Default::default() };
        let fresh = RoadRuleProgression::default();
        let mut g = ShowtimeStartGate { hold: START_HOLD_SECONDS, lockout: 0.0 };
        assert!(!g.update(0.005, true, true, open));
        for _ in 0..60 {
            assert!(!g.update(1.0, true, true, fresh));
        }
        assert!(g.update(0.006, true, true, open), "hold kept across the closed period");
    }

    #[test]
    fn released_button_or_refused_term_restarts_the_hold() {
        let open = RoadRuleProgression { medals_from_the_start: 4, ..Default::default() };
        let mut g = ShowtimeStartGate { hold: START_HOLD_SECONDS, lockout: 0.0 };
        assert!(!g.update(0.005, true, true, open));
        assert!(!g.update(0.005, false, true, open), "release re-arms");
        assert!(!g.update(0.005, true, false, open), "refused term re-arms");
        assert!(!g.update(0.005, true, true, open), "hold restarted, not expired");
        assert!(g.update(0.006, true, true, open));
    }

    #[test]
    fn traffic_density_scale_follows_difficulty() {
        let mut p = CrashPlay::activate();
        assert_eq!(p.traffic_density_scale(), 1.0);
        p.on_vehicle_hit(1000, 0, 50);
        assert!((p.traffic_density_scale() - 0.7).abs() < 1e-6);
    }
}
