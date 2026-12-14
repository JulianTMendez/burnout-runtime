//! Race-car vs race-car crash decision: the ladder that runs on one race-car/race-car contact, ported
//! from the ARTIST/PC VehicleManager:
//!
//!   HandleRaceCarRaceCarContact early-outs            @0x82642F78 (BrnVehicleManager.cpp:382-383)
//!   CheckForAllTypesOfImpacts energy gate            @0x82642E58 (BrnVehicleManager.cpp:746, const :158)
//!   VehicleManager::CheckForPlayerSlammingAIIntoAI    @0x8263E000 (BrnVehicleManager.cpp:1843)
//!   VehicleManager::CheckForHittingAlreadyCrashingCar @0x8263DAC0 (BrnVehicleManager.cpp:1899)
//!   VehicleManager::CheckForSlamAndTradingPaint       @0x82619F30 (BrnVehicleManager.cpp:1680), force only
//!   VehicleManager::CarCarImpactSpeed                 inline in CheckForHittingAlreadyCrashingCar
//!                                                     (asm 0x8263DC30..DC68, 0x8263DE40..DE78)
//!
//! The crash tests call `VehicleManager::ShouldRaceCarCrashOnCarImpact @0x825C6FF8`, which is
//! `traffic_contact::should_crash`.
//!
//! The ladder order, as CheckForAllTypesOfImpacts runs it (BrnVehicleManager.cpp:595-900):
//!   1. [`pair_step`] = early-outs, energy gate, then [`decide`] (player slam, pile-on).
//!   2. "REJECT already-crashing" ([`blocks_fresh_classification`]) once no pair rung decided.
//!   3. The geometric rungs (vertical, T-bone, head-on, shunt/nudge): NOT ported here.
//!   4. [`slam_and_trading_paint`]: force only. Returns true (ends the ladder) whenever it passes its
//!      gates, even when neither arm sets an impact type.
//!   5. The stationary-target rung: NOT ported here.
//! The InstantTakedown commit itself is not ported here; this module only reports which car it would
//! be credited to.
use crate::traffic_contact::{should_crash, RaceCarKind};
use glam::Vec3;

/// CheckForPlayerSlammingAIIntoAI's per-victim threshold scale: 2.0 when the player is this car's
/// current attacker (the `vsel` TRUE arm, materialised inline), else `unk_82FB8320 <- flt_82004018`.
pub const SLAM_SHOVED_SCALE: f32 = 2.0;
pub const SLAM_DEFAULT_SCALE: f32 = 0.75;
/// CheckForHittingAlreadyCrashingCar passes a flat 1.0 scale.
pub const PILEON_SCALE: f32 = 1.0;
/// Revenge window on a car's time since its last race-car contact, for the player-slam rung
/// (`unk_82FB7F80 <- flt_8208F834`, 0.25 s).
pub const SLAM_REVENGE_WINDOW: f32 = 0.25;
/// Pile-on obstacle floor: the already-crashing car must have been crashing longer than this, unless
/// it is a network car (`asm vcsxwfp128 v124,0 -> 1.0f`).
pub const PILEON_MIN_TIME_CRASHING: f32 = 1.0;
/// Pile-on takedown ceiling on the obstacle's time crashing (`asm vcsxwfp128 v124,1 -> 0.5f`).
pub const PILEON_REVENGE_MAX_TIME_CRASHING: f32 = 0.5;
/// Pile-on takedown window on the obstacle's time since its last race-car contact (1.0 s).
pub const PILEON_REVENGE_WINDOW: f32 = 1.0;
/// KF_MIN_IMPACT_SPEED_SUM = 0.44704f * 50.0f (BrnVehicleManager.cpp:158, 22.352 m/s). The energy gate:
/// |speedB| + |speedA| strictly below this rejects the contact before any rung runs (:746).
pub const KF_MIN_IMPACT_SPEED_SUM: f32 = 0.44704 * 50.0;
/// KF_SPEED_UNIT_SCALE = flt_82F31928 (BrnVehicleManager.cpp:1352), MPH to m/s.
pub const KF_SPEED_UNIT_SCALE: f32 = 0.44704;
/// KF_PAINT_ALIGNMENT_GATE = unk_82FB8310 <- flt_82004018 = 0.75 (BrnVehicleManager.cpp:1359).
pub const KF_PAINT_ALIGNMENT_GATE: f32 = 0.75;
/// CheckForSlamAndTradingPaint's per-type steering thresholds, indexed by E_RACE_CAR_TYPE
/// (`flt_82F2A218`, BrnVehicleManager.cpp:1708): PLAYER 0.1, AI 0.3, NETWORK 0.1.
pub const PAINT_STEER_THRESHOLD_PLAYER: f32 = 0.1;
pub const PAINT_STEER_THRESHOLD_AI: f32 = 0.3;
pub const PAINT_STEER_THRESHOLD_NETWORK: f32 = 0.1;
/// Grinding veto: a player slam (steer < 0.5) is vetoed while the grinding counters are below 30 frames
/// (the literal `< 30` at BrnVehicleManager.cpp:1720, :1735).
pub const PAINT_GRIND_VETO_FRAMES: u8 = 30;

/// The race-car side of one contact, as the two rungs read it from a car's record.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PairCar {
    /// E_RACE_CAR_TYPE_AI (a rival). The player and network cars are not.
    pub is_ai: bool,
    pub is_network: bool,
    /// `mbCrashing`.
    pub crashing: bool,
    pub mass: f32,
    /// `mafVulnerabilityFactor[index]`.
    pub vulnerability: f32,
    /// `attribs->mCollisionAttribs.GetCrashSpeedMPS()`.
    pub crash_speed: f32,
    /// The car's own Up axis (`mTransform.Up()`).
    pub up: Vec3,
    /// `mi8LastAttackersRaceCarIndex`; `None` is the console's -1.
    pub last_attacker: Option<u16>,
    /// `mi8LastContactedRaceCar`; `None` is the console's -1.
    pub last_contacted: Option<u16>,
    /// `mvPropSpeed...TimeSinceLastRaceCarContact...z`, seconds.
    pub time_since_contact: f32,
    /// `mvSpeedOnLastCrashMPH_TimeCrashing_...y`, seconds.
    pub time_crashing: f32,
}

/// The contact the pair is evaluated on.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PairContact {
    /// `mpContact->mNormal`, unit length.
    pub normal: Vec3,
    /// `mfClosingSpeed` = |`mClosingVelocityAtoB`|.
    pub closing_speed: f32,
    /// `mClosingVelocityAtoB` = last-frame velocity of A minus that of B.
    pub closing_velocity: Vec3,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Rung {
    PlayerSlamAiIntoAi,
    HittingAlreadyCrashing,
}

/// A decided pair. `None` from [`decide`] means neither rung fired.
///
/// A `Some` can crash nothing: CheckForHittingAlreadyCrashingCar returns true before it sets the crash
/// flag when the VICTIM is a network car (BrnVehicleManager.cpp:1920-1921). The rung still decided, so
/// the ladder stops there.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PairOutcome {
    pub rung: Rung,
    /// `mbCrashRaceCarA` / `mbCrashRaceCarB`: the car is crashed by this contact.
    pub crash_a: bool,
    pub crash_b: bool,
    /// An InstantTakedown(car, player) is committed for that car (`lpInfo->mbCrashRaceCar*` set and
    /// the takedown credited to the player). Only ever true where the matching crash flag is.
    pub takedown_a: bool,
    pub takedown_b: bool,
}

/// What the pair-scoped part of CheckForAllTypesOfImpacts does with one contact.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PairStep {
    /// HandleRaceCarRaceCarContact returned before the ladder: both cars already crashing, or both
    /// network cars (BrnVehicleManager.cpp:382-383). Nothing runs, not even the geometric rungs.
    Skipped,
    /// The energy gate (BrnVehicleManager.cpp:746) rejected the contact. The ladder returns with
    /// nothing set; no rung runs.
    EnergyRejected,
    /// A pair rung decided. The ladder stops here.
    Decided(PairOutcome),
    /// No pair rung decided. The caller continues with the geometric rungs.
    Continue,
}

/// `(closing velocity, flat normal)` impact speed of CheckForHittingAlreadyCrashingCar: the contact
/// normal with the VICTIM's Up projected out, dotted with the closing velocity, absolute value.
pub fn car_car_impact_speed(normal: Vec3, victim_up: Vec3, closing_velocity: Vec3) -> f32 {
    let flat = normal - victim_up * normal.dot(victim_up);
    flat.dot(closing_velocity).abs()
}

/// The energy gate of CheckForAllTypesOfImpacts (BrnVehicleManager.cpp:745-746): the contact is
/// rejected only when `|speedB| + |speedA| < KF_MIN_IMPACT_SPEED_SUM`. A NaN sum is not rejected, since
/// the console's `fcmpu` leaves an unordered compare false.
pub fn energy_gate_passes(speed_a: f32, speed_b: f32) -> bool {
    let sum = speed_b.abs() + speed_a.abs();
    !(sum < KF_MIN_IMPACT_SPEED_SUM)
}

/// The player's attack chain on a car: it is the car's last attacker, the last car it touched, and
/// that touch is inside the slam revenge window. `player` is the console's index with -1 as `None`,
/// compared as the console compares it, so an absent player matches a car with no attacker recorded.
fn shoved_by(car: PairCar, player: Option<u16>) -> bool {
    car.last_attacker == player && car.last_contacted == player && car.time_since_contact < SLAM_REVENGE_WINDOW
}

/// CheckForPlayerSlammingAIIntoAI. Both cars must be AI and neither crashing. The impact is the
/// closing speed, and each car is tested against the other's mass with its own scale.
fn player_slam(a: PairCar, b: PairCar, contact: PairContact, player: Option<u16>) -> Option<PairOutcome> {
    if !a.is_ai || !b.is_ai || a.crashing || b.crashing {
        return None;
    }
    let shoved_a = shoved_by(a, player);
    let shoved_b = shoved_by(b, player);
    if !shoved_a && !shoved_b {
        return None;
    }
    let scale = |shoved: bool| if shoved { SLAM_SHOVED_SCALE } else { SLAM_DEFAULT_SCALE };
    let crash_a = should_crash(contact.closing_speed, b.mass, a.mass, a.vulnerability, a.crash_speed, scale(shoved_a));
    let crash_b = should_crash(contact.closing_speed, a.mass, b.mass, b.vulnerability, b.crash_speed, scale(shoved_b));
    if !crash_a && !crash_b {
        return None;
    }
    Some(PairOutcome {
        rung: Rung::PlayerSlamAiIntoAi,
        crash_a,
        crash_b,
        takedown_a: crash_a,
        takedown_b: crash_b,
    })
}

/// CheckForHittingAlreadyCrashingCar. The obstacle is A if A qualifies, else B. A car qualifies as an
/// obstacle when it is crashing and has been for over a second, or is a network car. The victim is the
/// other car, tested with the flat impact speed and a scale of 1.
fn pile_on(a: PairCar, b: PairCar, contact: PairContact, player: Option<u16>) -> Option<PairOutcome> {
    let obstacle_is_a = a.crashing && (a.time_crashing > PILEON_MIN_TIME_CRASHING || a.is_network);
    let obstacle_is_b = !obstacle_is_a && b.crashing && (b.time_crashing > PILEON_MIN_TIME_CRASHING || b.is_network);
    if !obstacle_is_a && !obstacle_is_b {
        return None;
    }
    let (obstacle, victim) = if obstacle_is_a { (a, b) } else { (b, a) };
    let victim_is_a = !obstacle_is_a;
    let impact = car_car_impact_speed(contact.normal, victim.up, contact.closing_velocity);
    if !should_crash(impact, obstacle.mass, victim.mass, victim.vulnerability, victim.crash_speed, PILEON_SCALE) {
        return None;
    }
    // A network VICTIM ends the rung here with no crash flag and no takedown
    // (`if (lbAIsObstacle ? B.network : A.network) return true;`, BrnVehicleManager.cpp:1921-1922).
    if victim.is_network {
        return Some(PairOutcome {
            rung: Rung::HittingAlreadyCrashing,
            crash_a: false,
            crash_b: false,
            takedown_a: false,
            takedown_b: false,
        });
    }
    // The revenge takedown (BrnVehicleManager.cpp:1922-1927). Both cars must be AI, which an AI
    // obstacle with time crashing > 1.0 cannot satisfy together with time crashing < 0.5, so this is
    // dead code in the decomp; kept literal.
    let mut takedown = false;
    if a.is_ai
        && b.is_ai
        && obstacle.time_crashing < PILEON_REVENGE_MAX_TIME_CRASHING
        && obstacle.last_contacted == player
        && obstacle.time_since_contact < PILEON_REVENGE_WINDOW
    {
        takedown = true;
    }
    Some(PairOutcome {
        rung: Rung::HittingAlreadyCrashing,
        crash_a: victim_is_a,
        crash_b: !victim_is_a,
        takedown_a: victim_is_a && takedown,
        takedown_b: !victim_is_a && takedown,
    })
}

/// The pair-scoped rungs for one contact, in the ladder's order: the player-slam rung, then the
/// pile-on rung. The HandleRaceCarRaceCarContact early-outs are applied here too: both cars already
/// crashing, or both network cars, is no contact at all.
///
/// Returns `Some` only when a rung decides. `None` means neither rung decided, so the caller falls
/// through to the geometric rungs. Use [`pair_step`] to also apply the energy gate.
pub fn decide(a: PairCar, b: PairCar, contact: PairContact, player: Option<u16>) -> Option<PairOutcome> {
    if (a.crashing && b.crashing) || (a.is_network && b.is_network) {
        return None;
    }
    if let Some(outcome) = player_slam(a, b, contact, player) {
        return Some(outcome);
    }
    pile_on(a, b, contact, player)
}

/// The whole pair-scoped front of the ladder for one contact, in the console's order:
/// HandleRaceCarRaceCarContact's early-outs, the energy gate, then [`decide`].
///
/// `speed_a` / `speed_b` are `mfRaceCarASpeed` / `mfRaceCarBSpeed`: |mLastLinearVelocity| of each car.
pub fn pair_step(
    a: PairCar,
    b: PairCar,
    contact: PairContact,
    player: Option<u16>,
    speed_a: f32,
    speed_b: f32,
) -> PairStep {
    if (a.crashing && b.crashing) || (a.is_network && b.is_network) {
        return PairStep::Skipped;
    }
    if !energy_gate_passes(speed_a, speed_b) {
        return PairStep::EnergyRejected;
    }
    match decide(a, b, contact, player) {
        Some(outcome) => PairStep::Decided(outcome),
        None => PairStep::Continue,
    }
}

/// The ladder's "REJECT already-crashing" rung: once neither pair rung decided, a car that is already
/// crashing cannot be freshly taken down by the geometric rungs.
pub fn blocks_fresh_classification(a: PairCar, b: PairCar) -> bool {
    a.crashing || b.crashing
}

/// The per-car inputs CheckForSlamAndTradingPaint reads.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PaintCar {
    pub kind: RaceCarKind,
    pub crashing: bool,
    /// `mafNoImpactTimeSeconds[index]`. HasRaceCarHadRecentImpact is `> 0.0`.
    pub no_impact_time: f32,
    /// The transform's position (`Pos()`, wAxis).
    pub position: Vec3,
    /// The transform's forward axis (`At()`, zAxis).
    pub at: Vec3,
    /// The transform's right axis (`Right()`, xAxis).
    pub right: Vec3,
    /// `GetSlamSteering()`, the raw value before the side sign.
    pub raw_slam_steering: f32,
    /// `IsBeingSlamedOrShuntedByRaceCar(other)`: this car is already being slammed by the other.
    pub being_slammed_by_other: bool,
    /// `maRaceCarDrivers[index].mControls.mbBoost`.
    pub boost: bool,
    /// `mau8FramesSincePlayerGrindingOther[index]`.
    pub frames_since_player_grinding_other: u8,
    /// `mau8FramesSinceOtherGrindingPlayer[index]`.
    pub frames_since_other_grinding_player: u8,
}

/// The impact types the paint rung can set (`meImpactType`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PaintImpact {
    Slam,
    TradingPaint,
    BoostSlam,
}

/// The tuning CheckForSlamAndTradingPaint reads from VehicleManager (BrnVehicleManager_Construct.cpp:331-332).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PaintTuning {
    /// `mfMinTradingPaintSpeed` (+171616), MPH.
    pub min_trading_paint_mph: f32,
    /// `mfFatalSlamSpeed` (+171620), MPH.
    pub fatal_slam_mph: f32,
}

impl Default for PaintTuning {
    fn default() -> Self {
        Self { min_trading_paint_mph: 0.8, fatal_slam_mph: 140.0 }
    }
}

/// What CheckForSlamAndTradingPaint returned true with.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PaintOutcome {
    /// Only the fatal-speed arm crashes (`mbCrashRaceCarA/B`, not set for a network car).
    pub crash_a: bool,
    pub crash_b: bool,
    /// The impact type the arm set. `None` when neither arm fired but the rung still returned true
    /// (`meImpactType` is left as it was).
    pub impact: Option<PaintImpact>,
    /// `Some(true)` when A is the aggressor, `Some(false)` when B is. `None` when no arm set one.
    pub a_aggresses: Option<bool>,
    /// `mvfSlamMagnitude`: the aggressor's signed steering. Zero when no arm fired.
    pub magnitude: f32,
}

/// The side sign the console uses: `(side > 0 ? 1 : side >= 0 ? 0 : -1)`. A NaN side gives -1.
fn side_sign(side: f32) -> f32 {
    if side > 0.0 {
        1.0
    } else if side >= 0.0 {
        0.0
    } else {
        -1.0
    }
}

/// The steering threshold for a car's type (`KAF_SLAM_STEERING_THRESHOLD[maeRaceCarTypes]`).
fn paint_threshold(kind: RaceCarKind) -> f32 {
    match kind {
        RaceCarKind::Player => PAINT_STEER_THRESHOLD_PLAYER,
        RaceCarKind::Opponent => PAINT_STEER_THRESHOLD_AI,
        RaceCarKind::Network => PAINT_STEER_THRESHOLD_NETWORK,
    }
}

/// CheckForSlamAndTradingPaint @0x82619F30 (BrnVehicleManager.cpp:1680-1748). Force only, no crash
/// except the fatal-speed arm.
///
/// Returns `None` when the rung does not fire (the ladder continues to the stationary rung). Returns
/// `Some` when the rung returns true, which ends the ladder even if no impact type was set.
///
/// The impact is the closing speed, and `closing_speed` is `mfClosingSpeed`.
pub fn slam_and_trading_paint(
    a: PaintCar,
    b: PaintCar,
    closing_speed: f32,
    tuning: PaintTuning,
) -> Option<PaintOutcome> {
    if a.crashing || b.crashing {
        return None;
    }
    if a.no_impact_time > 0.0 || b.no_impact_time > 0.0 {
        return None;
    }
    if KF_PAINT_ALIGNMENT_GATE > a.at.dot(b.at) {
        return None;
    }
    let to_a = a.position - b.position;
    let side_a = to_a.dot(a.right);
    let side_b = to_a.dot(b.right);
    let steer_a = side_sign(side_a) * a.raw_slam_steering;
    let steer_b = -side_sign(side_b) * b.raw_slam_steering;
    let player_involved = a.kind == RaceCarKind::Player || b.kind == RaceCarKind::Player;

    // `!(closing > min)` (not `closing <= min`), so a NaN closing is rejected here too (:1699).
    if !(closing_speed > tuning.min_trading_paint_mph * KF_SPEED_UNIT_SCALE) {
        return None;
    }
    if closing_speed > tuning.fatal_slam_mph * KF_SPEED_UNIT_SCALE {
        return Some(PaintOutcome {
            crash_a: a.kind != RaceCarKind::Network,
            crash_b: b.kind != RaceCarKind::Network,
            impact: None,
            a_aggresses: None,
            magnitude: 0.0,
        });
    }

    let grind_veto = |check_steer: f32| {
        player_involved
            && check_steer < 0.5
            && ((a.kind == RaceCarKind::Player && b.frames_since_player_grinding_other < PAINT_GRIND_VETO_FRAMES)
                || (b.kind == RaceCarKind::Player && a.frames_since_other_grinding_player < PAINT_GRIND_VETO_FRAMES))
    };

    let mut out = PaintOutcome {
        crash_a: false,
        crash_b: false,
        impact: None,
        a_aggresses: None,
        magnitude: 0.0,
    };
    if !(steer_a < steer_b) && steer_a > 0.0 && !a.being_slammed_by_other {
        if grind_veto(steer_a) {
            return None;
        }
        out.impact = Some(if steer_a > paint_threshold(a.kind) {
            PaintImpact::Slam
        } else {
            PaintImpact::TradingPaint
        });
        out.a_aggresses = Some(true);
        out.magnitude = steer_a;
    } else if steer_b > 0.0 && !b.being_slammed_by_other {
        // The B arm tests A's steering for the veto too (fcmpu f31,f0 at 0x8261A294).
        if grind_veto(steer_a) {
            return None;
        }
        out.impact = Some(if steer_b > paint_threshold(b.kind) {
            PaintImpact::Slam
        } else {
            PaintImpact::TradingPaint
        });
        out.a_aggresses = Some(false);
        out.magnitude = steer_b;
    }

    // A slam by a boosting aggressor is a boost slam (:1745-1747).
    if out.impact == Some(PaintImpact::Slam) {
        let aggressor_boost = if out.a_aggresses == Some(true) { a.boost } else { b.boost };
        if aggressor_boost {
            out.impact = Some(PaintImpact::BoostSlam);
        }
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rival(mass: f32) -> PairCar {
        PairCar {
            is_ai: true,
            is_network: false,
            crashing: false,
            mass,
            vulnerability: 1.,
            crash_speed: 40.5,
            up: Vec3::Y,
            last_attacker: None,
            last_contacted: None,
            time_since_contact: 100.,
            time_crashing: 0.,
        }
    }
    fn player(mass: f32) -> PairCar {
        PairCar { is_ai: false, ..rival(mass) }
    }
    fn head_on(speed: f32) -> PairContact {
        PairContact { normal: Vec3::Z, closing_speed: speed, closing_velocity: Vec3::Z * speed }
    }
    fn shoved(car: PairCar) -> PairCar {
        PairCar { last_attacker: Some(0), last_contacted: Some(0), time_since_contact: 0.1, ..car }
    }

    #[test]
    fn impact_speed_projects_the_victims_up_out_of_the_normal() {
        let closing = Vec3::Z * 30.;
        assert!((car_car_impact_speed(Vec3::Z, Vec3::Y, closing) - 30.).abs() < 1e-5);
        // a purely vertical normal has no flat part for the victim, so no impact speed
        assert_eq!(car_car_impact_speed(Vec3::Y, Vec3::Y, closing), 0.);
        // the victim's own up is what is removed, not the other car's
        assert!(car_car_impact_speed(Vec3::Z, Vec3::Z, closing).abs() < 1e-5);
    }

    #[test]
    fn player_shove_uses_the_revenge_scale_on_the_shoved_car_and_the_default_on_the_other() {
        // A is shoved: scale 2.0, threshold 81. B is not: scale 0.75, threshold 30.375.
        // At 50 m/s: A's stress is 50 * 1000 / 1500 = 33.3 (no crash), B's is 50 * 1500 / 1000 = 75 (crash).
        let a = shoved(rival(1500.));
        let b = rival(1000.);
        let out = decide(a, b, head_on(50.), Some(0)).expect("the default-scale car crashes");
        assert_eq!(out.rung, Rung::PlayerSlamAiIntoAi);
        assert!(!out.crash_a && out.crash_b);
        assert!(!out.takedown_a && out.takedown_b);
    }

    #[test]
    fn player_slam_needs_two_ai_cars_neither_crashing_and_a_live_attack_chain() {
        let a = shoved(rival(1000.));
        let b = rival(1000.);
        // the player is not AI; the slam rung is AI-into-AI only, so it does not decide
        assert!(player_slam(a, PairCar { is_ai: false, ..b }, head_on(200.), Some(0)).is_none());
        assert!(decide(a, PairCar { crashing: true, ..b }, head_on(200.), Some(0)).is_none());
        // no attacker recorded on either car: the chain is not a live player's
        assert!(player_slam(a, b, head_on(200.), None).is_none());
        // the chain window is strict: 0.25 s no longer counts
        let stale = PairCar { time_since_contact: SLAM_REVENGE_WINDOW, ..a };
        assert!(!shoved_by(stale, Some(0)));
        // only the attacker and the contacted car being the player both count
        let other = PairCar { last_contacted: Some(3), ..a };
        assert!(!shoved_by(other, Some(0)));
    }

    #[test]
    fn absent_player_matches_a_car_with_no_attacker_recorded_as_the_console_does() {
        // mePlayerActiveRaceCarIndex == -1 and mi8LastAttacker == -1 compare equal in the console.
        let unattacked = PairCar { time_since_contact: 0.1, ..rival(1000.) };
        assert!(shoved_by(unattacked, None));
        let attacked = PairCar { last_attacker: Some(2), last_contacted: Some(2), ..unattacked };
        assert!(!shoved_by(attacked, None));
    }

    #[test]
    fn pile_on_crashes_a_victim_hit_by_a_car_that_has_been_crashing_over_a_second() {
        let obstacle = PairCar { crashing: true, time_crashing: 1.5, ..rival(1500.) };
        let victim = rival(1000.);
        // 50 m/s along Z (flat impact 50): stress 50 * 1500 / 1000 = 75 > 40.5 -> crash the victim
        let out = decide(obstacle, victim, head_on(50.), Some(0)).expect("victim crashes");
        assert_eq!(out.rung, Rung::HittingAlreadyCrashing);
        assert!(!out.crash_a && out.crash_b);
        assert!(!out.takedown_a && !out.takedown_b);
        // 20 m/s: stress 30 < 40.5, so the pile-on does not decide
        assert!(decide(obstacle, victim, head_on(20.), Some(0)).is_none());
    }

    #[test]
    fn pile_on_obstacle_needs_over_a_second_of_crashing_or_a_network_car() {
        let short = PairCar { crashing: true, time_crashing: 1.0, ..rival(1500.) };
        let victim = rival(1000.);
        assert!(pile_on(short, victim, head_on(50.), Some(0)).is_none());
        let network = PairCar { crashing: true, time_crashing: 0., is_network: true, ..rival(1500.) };
        let out = decide(network, victim, head_on(50.), Some(0)).expect("network obstacle");
        assert!(out.crash_b);
    }

    #[test]
    fn pile_on_takedown_branch_never_fires_as_the_decomp_is_written() {
        // The obstacle gate needs timeCrashing > 1.0 (or a network car). The takedown needs
        // timeCrashing < 0.5 AND both cars AI. An AI obstacle cannot satisfy both, and a network
        // obstacle is not AI, so the revenge takedown is dead code in CheckForHittingAlreadyCrashingCar.
        // Ported literally; this test pins that reading.
        let fresh_chain = |time_crashing: f32| PairCar {
            crashing: true,
            time_crashing,
            last_contacted: Some(0),
            time_since_contact: 0.,
            ..rival(1500.)
        };
        let victim = rival(1000.);
        for t in [0.0, 0.4, 1.0, 1.5, 4.0] {
            let out = decide(fresh_chain(t), victim, head_on(50.), Some(0));
            if let Some(out) = out {
                assert!(!out.takedown_a && !out.takedown_b, "takedown at timeCrashing {t}");
            }
        }
        // a network car is E_RACE_CAR_TYPE_NETWORK, not AI
        let network_obstacle = PairCar { is_network: true, is_ai: false, ..fresh_chain(0.) };
        let out = decide(network_obstacle, victim, head_on(50.), Some(0)).expect("network obstacle crashes the victim");
        assert!(out.crash_b && !out.takedown_b);
    }

    #[test]
    fn a_network_victim_decides_the_pile_on_with_no_crash_and_no_takedown() {
        // CheckForHittingAlreadyCrashingCar: `if (lbAIsObstacle ? mbRaceCarBIsNetworkCar :
        // mbRaceCarAIsNetworkCar) return true;` sits BEFORE the crash flag is set (BrnVehicleManager.cpp:1920-1921).
        let obstacle = PairCar { crashing: true, time_crashing: 1.5, ..rival(1500.) };
        let net_victim = PairCar { is_network: true, is_ai: false, ..rival(1000.) };
        let out = decide(obstacle, net_victim, head_on(50.), Some(0)).expect("the rung decides");
        assert_eq!(out.rung, Rung::HittingAlreadyCrashing);
        assert!(!out.crash_a && !out.crash_b);
        assert!(!out.takedown_a && !out.takedown_b);
        // and the ladder stops there: pair_step reports Decided, not Continue
        assert_eq!(
            pair_step(obstacle, net_victim, head_on(50.), Some(0), 50., 0.),
            PairStep::Decided(out)
        );
    }

    #[test]
    fn two_crashing_cars_or_two_network_cars_are_no_contact() {
        let crashing = PairCar { crashing: true, time_crashing: 5., ..rival(1500.) };
        assert!(decide(crashing, crashing, head_on(90.), Some(0)).is_none());
        let net = PairCar { is_network: true, ..rival(1000.) };
        assert!(decide(net, net, head_on(90.), Some(0)).is_none());
        // HandleRaceCarRaceCarContact returns before the ladder, so the geometric rungs do not run either
        assert_eq!(pair_step(crashing, crashing, head_on(90.), Some(0), 50., 50.), PairStep::Skipped);
        assert_eq!(pair_step(net, net, head_on(90.), Some(0), 50., 50.), PairStep::Skipped);
    }

    #[test]
    fn a_crashing_player_can_be_the_obstacle_for_a_rival() {
        let player_car = PairCar { crashing: true, time_crashing: 2., ..player(1500.) };
        let rival_car = rival(1000.);
        let out = decide(player_car, rival_car, head_on(50.), Some(0)).expect("rival crashes");
        assert!(!out.crash_a && out.crash_b);
        assert!(!out.takedown_b);
    }

    #[test]
    fn already_crashing_cars_block_the_fresh_classification() {
        let crashing = PairCar { crashing: true, ..rival(1000.) };
        assert!(blocks_fresh_classification(crashing, rival(1000.)));
        assert!(!blocks_fresh_classification(rival(1000.), rival(1000.)));
    }

    #[test]
    fn energy_gate_is_strict_below_22_352_mps_and_sums_both_cars() {
        // BrnVehicleManager.cpp:745-746: reject only when the sum is strictly below KF_MIN_IMPACT_SPEED_SUM
        assert!((KF_MIN_IMPACT_SPEED_SUM - 22.352).abs() < 1e-3);
        assert!(!energy_gate_passes(10., 12.)); // 22.0 < 22.352
        assert!(energy_gate_passes(10., 12.5)); // 22.5 is not below it
        assert!(energy_gate_passes(-15., 8.)); // |speed|, not the signed speed
        assert!(energy_gate_passes(f32::NAN, 0.)); // unordered compare leaves it unrejected
    }

    #[test]
    fn energy_gate_rejects_before_any_pair_rung_including_a_slam() {
        // A slam at 50 m/s closing would decide, but the cars are moving too slowly for the gate.
        let a = shoved(rival(1500.));
        let b = rival(1000.);
        assert!(decide(a, b, head_on(50.), Some(0)).is_some());
        assert_eq!(pair_step(a, b, head_on(50.), Some(0), 5., 5.), PairStep::EnergyRejected);
        assert!(matches!(pair_step(a, b, head_on(50.), Some(0), 30., 5.), PairStep::Decided(_)));
        // nothing decides and the energy is fine: the geometric rungs run
        let calm = PairCar { time_since_contact: 100., ..rival(1000.) };
        assert_eq!(pair_step(calm, calm, head_on(1.), Some(0), 30., 0.), PairStep::Continue);
    }

    fn paint_car(kind: RaceCarKind) -> PaintCar {
        PaintCar {
            kind,
            crashing: false,
            no_impact_time: 0.,
            position: Vec3::ZERO,
            at: Vec3::Z,
            right: Vec3::X,
            raw_slam_steering: 0.,
            being_slammed_by_other: false,
            boost: false,
            frames_since_player_grinding_other: 255,
            frames_since_other_grinding_player: 255,
        }
    }
    /// A at +1 on X, B at the origin: A's side is +1 (steer A = raw A), B's side is +1 (steer B = -raw B).
    fn a_on_the_right_of_b() -> (PaintCar, PaintCar) {
        let mut a = paint_car(RaceCarKind::Opponent);
        let mut b = paint_car(RaceCarKind::Opponent);
        a.position = Vec3::X;
        a.raw_slam_steering = 0.5;
        b.raw_slam_steering = 0.;
        (a, b)
    }
    const MID_CLOSING: f32 = 10.;

    #[test]
    fn paint_slam_when_the_aggressor_steers_past_its_type_threshold() {
        let (a, b) = a_on_the_right_of_b();
        let out = slam_and_trading_paint(a, b, MID_CLOSING, PaintTuning::default()).expect("the rung fires");
        assert_eq!(out.impact, Some(PaintImpact::Slam)); // 0.5 > AI 0.3
        assert_eq!(out.a_aggresses, Some(true));
        assert!((out.magnitude - 0.5).abs() < 1e-6);
        assert!(!out.crash_a && !out.crash_b);
    }

    #[test]
    fn paint_is_trading_paint_at_or_below_the_type_threshold() {
        let (mut a, b) = a_on_the_right_of_b();
        a.raw_slam_steering = 0.2; // 0.2 is not above the AI threshold 0.3
        let out = slam_and_trading_paint(a, b, MID_CLOSING, PaintTuning::default()).expect("the rung fires");
        assert_eq!(out.impact, Some(PaintImpact::TradingPaint));
        // the player threshold is lower, so the same steering is a slam for a player aggressor
        let mut p = a;
        p.kind = RaceCarKind::Player;
        p.frames_since_player_grinding_other = 255;
        let out = slam_and_trading_paint(p, b, MID_CLOSING, PaintTuning::default()).expect("the rung fires");
        assert_eq!(out.impact, Some(PaintImpact::Slam));
    }

    #[test]
    fn paint_second_arm_makes_b_the_aggressor() {
        let mut a = paint_car(RaceCarKind::Opponent);
        let mut b = paint_car(RaceCarKind::Opponent);
        // A is at the origin, B is on the +X side of A's origin: side A = -1 (steer A = -raw A), side B = -1
        // (steer B = raw B)
        b.position = Vec3::X;
        a.raw_slam_steering = 0.;
        b.raw_slam_steering = 0.5;
        let out = slam_and_trading_paint(a, b, MID_CLOSING, PaintTuning::default()).expect("the rung fires");
        assert_eq!(out.a_aggresses, Some(false));
        assert_eq!(out.impact, Some(PaintImpact::Slam));
        assert!((out.magnitude - 0.5).abs() < 1e-6);
    }

    #[test]
    fn paint_gates_closing_speed_strictly_above_the_minimum() {
        let (a, b) = a_on_the_right_of_b();
        let min = 0.8 * KF_SPEED_UNIT_SCALE;
        assert!(slam_and_trading_paint(a, b, min, PaintTuning::default()).is_none());
        assert!(slam_and_trading_paint(a, b, f32::NAN, PaintTuning::default()).is_none());
        assert!(slam_and_trading_paint(a, b, min + 0.01, PaintTuning::default()).is_some());
    }

    #[test]
    fn paint_fatal_speed_crashes_the_non_network_cars_and_sets_no_impact() {
        let (a, mut b) = a_on_the_right_of_b();
        b.kind = RaceCarKind::Network;
        let fatal = 140. * KF_SPEED_UNIT_SCALE + 1.;
        let out = slam_and_trading_paint(a, b, fatal, PaintTuning::default()).expect("the fatal arm returns true");
        assert!(out.crash_a && !out.crash_b);
        assert_eq!(out.impact, None);
        assert_eq!(out.a_aggresses, None);
    }

    #[test]
    fn paint_alignment_gate_is_0_75_on_the_at_axes() {
        let (a, mut b) = a_on_the_right_of_b();
        b.at = Vec3::X; // dot 0 < 0.75
        assert!(slam_and_trading_paint(a, b, MID_CLOSING, PaintTuning::default()).is_none());
        b.at = Vec3::new(0.6, 0., 0.8); // dot 0.8 >= 0.75
        assert!(slam_and_trading_paint(a, b, MID_CLOSING, PaintTuning::default()).is_some());
    }

    #[test]
    fn paint_is_blocked_by_a_recent_impact_or_a_crashing_car() {
        let (mut a, b) = a_on_the_right_of_b();
        a.no_impact_time = 0.1;
        assert!(slam_and_trading_paint(a, b, MID_CLOSING, PaintTuning::default()).is_none());
        let (mut a, b) = a_on_the_right_of_b();
        a.crashing = true;
        assert!(slam_and_trading_paint(a, b, MID_CLOSING, PaintTuning::default()).is_none());
    }

    #[test]
    fn paint_is_vetoed_for_a_player_slam_while_the_grinding_counter_is_young() {
        let (mut a, b) = a_on_the_right_of_b();
        a.kind = RaceCarKind::Player;
        a.raw_slam_steering = 0.2; // below 0.5, so the veto applies
        let mut b = b;
        b.frames_since_player_grinding_other = 29;
        assert!(slam_and_trading_paint(a, b, MID_CLOSING, PaintTuning::default()).is_none());
        b.frames_since_player_grinding_other = 30; // 30 is not below 30
        assert!(slam_and_trading_paint(a, b, MID_CLOSING, PaintTuning::default()).is_some());
    }

    #[test]
    fn paint_boost_slam_when_the_aggressor_is_boosting() {
        let (mut a, b) = a_on_the_right_of_b();
        a.boost = true;
        let out = slam_and_trading_paint(a, b, MID_CLOSING, PaintTuning::default()).expect("the rung fires");
        assert_eq!(out.impact, Some(PaintImpact::BoostSlam));
    }

    #[test]
    fn paint_ends_the_ladder_even_when_no_arm_sets_an_impact() {
        // Neither steering is positive: no arm fires, but the rung returns true (BrnVehicleManager.cpp:1748).
        let (mut a, b) = a_on_the_right_of_b();
        a.raw_slam_steering = 0.;
        let out = slam_and_trading_paint(a, b, MID_CLOSING, PaintTuning::default()).expect("returns true");
        assert_eq!(out.impact, None);
        assert_eq!(out.a_aggresses, None);
        assert_eq!(out.magnitude, 0.);
    }
}
