//! TakedownManager's attack attribution and per-race-car clocks.
//! Sources: GameSource/GameState/TakedownManager/{BrnTakedownManager,
//! BrnTakedownManagerRaceCarData}.cpp. Detection/confirmation/event dispatch
//! are separate functions and are not implied by these bookkeeping ports.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RaceCarData {
    pub revenge: [bool; 8],
    pub waiting: bool,
    pub chain: i32,
    pub multiple: i32,
    pub since_taken_down: f32,
    pub since_victim_crashed: f32,
    pub since_takedown: f32,
}
impl Default for RaceCarData {
    /// RaceCarData::Clear @0x82355CE8.
    fn default() -> Self {
        Self {
            revenge: [false; 8],
            waiting: false,
            chain: 0,
            multiple: 0,
            since_taken_down: f32::MAX,
            since_victim_crashed: 0.,
            since_takedown: -1.,
        }
    }
}
impl RaceCarData {
    /// One iteration of UpdateTakedownTimes @0x823660C0.
    pub fn update_times(&mut self, dt: f32, active: bool, crashing: bool) {
        assert!(dt.is_finite() && dt >= 0.);
        self.since_takedown += dt;
        if self.since_taken_down < f32::MAX - dt {
            self.since_taken_down += dt;
        }
        if self.since_takedown == -1. || self.since_takedown > 15. {
            self.chain = 0;
        }
        if self.since_takedown == -1. || self.since_takedown > 1. {
            self.multiple = 0;
        }
        if active && crashing {
            self.chain = 0;
        }
    }
}
/// The console's per-car attack fields (RaceCarState / VehiclePhysics): slam life (+0x111C), shunt
/// activity (ShuntEffect::IsActive), mi8LastAttackersRaceCarIndex, mfTimeSinceLastRaceCarContact and
/// mi8LastContactedRaceCar. `T` is the source identity; `None` is the console's invalid index (-1).
#[derive(Debug, Clone, Copy)]
pub struct AttackState<T> {
    pub slam_life: f32,
    pub shunt_active: bool,
    pub last_attacker: T,
    pub since_contact: f32,
    pub last_contact: T,
}
/// IsBeingAttacked @0x8236F120. A live slam or shunt names the last attacker at any age. Otherwise
/// the last contacted car counts while the contact timer is below the window. The result is `T`
/// unvalidated: an invalid source (`None` in the caller's `T`) is passed through, as the console does.
pub fn attacker<T: Copy>(state: AttackState<T>, online: bool) -> Option<T> {
    if state.slam_life > 0. || state.shunt_active {
        return Some(state.last_attacker);
    }
    if state.since_contact >= if online { 4. } else { 2. } {
        return None;
    }
    Some(state.last_contact)
}
/// IsValidTakedownSituation (inlined @0x8237A4A8): no victim or speed predicate.
pub fn valid_situation(aggressor_crashing: bool) -> bool {
    !aggressor_crashing
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn timeout_edges_are_strict_and_crashing_only_clears_active_chain() {
        let mut d = RaceCarData {
            chain: 3,
            multiple: 2,
            since_takedown: 0.,
            ..Default::default()
        };
        d.update_times(1., false, true);
        assert_eq!((d.chain, d.multiple), (3, 2));
        d.update_times(0.01, false, true);
        assert_eq!((d.chain, d.multiple), (3, 0));
        d.since_takedown = 15.;
        d.update_times(0., true, false);
        assert_eq!(d.chain, 3);
        d.update_times(0.01, true, false);
        assert_eq!(d.chain, 0);
        d.chain = 4;
        d.since_takedown = 0.;
        d.update_times(0., true, true);
        assert_eq!(d.chain, 0);
    }
    #[test]
    fn cleared_never_timer_advances_and_max_taken_down_timer_does_not() {
        let mut d = RaceCarData::default();
        d.update_times(0.25, false, false);
        assert_eq!(d.since_takedown, -0.75);
        assert_eq!(d.since_taken_down, f32::MAX);
        assert_eq!(d.since_victim_crashed, 0.);
    }
    #[test]
    fn live_effects_override_contact_age_and_online_window_is_longer() {
        let mut s = AttackState {
            slam_life: 0.,
            shunt_active: false,
            last_attacker: 6,
            since_contact: 2.,
            last_contact: 3,
        };
        assert_eq!(attacker(s, false), None);
        assert_eq!(attacker(s, true), Some(3));
        s.since_contact = 4.;
        assert_eq!(attacker(s, true), None);
        s.shunt_active = true;
        assert_eq!(attacker(s, false), Some(6));
        s.shunt_active = false;
        s.slam_life = 0.001;
        s.last_attacker = -1;
        assert_eq!(attacker(s, false), Some(-1));
        assert!(valid_situation(false));
        assert!(!valid_situation(true));
    }
}

// Causal attribution follows the console's per-car attack fields: the last contacted car
// (HandleRaceCarRaceCarContact), the last attacker written by AddSlam / AddShunt, and the live-effect
// and contact-window test of IsBeingAttacked. The console applies no impulse, delta-v, closing-speed
// or chain floor to these writes, so none is applied here. Each method documents what the host
// cannot evaluate (the front-of-car contact test, the slam verdict, the counter-slam).
use glam::Vec3;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VehicleRole {
    Player,
    Opponent,
    Traffic,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CrashCause {
    World,
    Vehicle(u32),
    OffRoad,
    Direct(u32),
}
#[derive(Debug, Clone, Copy)]
pub struct ContactEvidence {
    pub attacker: u32,
    pub victim: u32,
    pub tick: u64,
    pub impulse: f32,
    pub closing_speed: f32,
    pub delta_speed: f32,
    /// Unit direction of the impulse applied TO the victim.
    pub direction: Vec3,
    pub attacker_velocity: Vec3,
}
#[derive(Debug, Clone, Copy)]
pub struct CrashEvidence {
    pub victim: u32,
    pub tick: u64,
    pub cause: CrashCause,
    /// Victim's motion toward the final hazard, not the outward contact normal.
    pub direction: Vec3,
}
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TakedownCredit {
    pub attacker: u32,
    pub victim: u32,
    pub tick: u64,
    pub cause: CrashCause,
    pub impulse: f32,
    pub chain_depth: u8,
    /// What the console's confirm/dispatch decided (`ProcessTakedownEvent`); `None` for a bare
    /// attribution that has not been through it (the tracker's own output).
    pub dispatch: Option<TakedownDispatch>,
}
/// The dispatched part of a confirmed takedown (TakedownEvent meType / miTakedownChainCount /
/// miMultipleTakedownCount, plus the side effects ProcessTakedownEvent decided).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TakedownDispatch {
    pub kind: TakedownKind,
    pub chain_count: i32,
    pub multiple_count: i32,
    /// StartTakedownCamera: player aggressor, offline, mode not enforcing soft takedowns.
    pub takedown_camera: bool,
    /// Free burn: the player shut the rival down (ShutdownAction + ProgressionManager::OnPursuitWon).
    pub shutdown: bool,
    /// Physics-classified (DetectInstantTakedown) rather than confirmed after the window.
    pub instant: bool,
}
/// AddShunt's life seed (VehiclePhysics.cpp:6213, unk_82FB90A0 = 2.0).
const KF_SHUNT_LIFE: f32 = 2.0;
/// AddShunt refuses to overwrite a shunt whose life is above this (VehiclePhysics.cpp:6176, 1.0).
const KF_SHUNT_OVERWRITE_LIFE: f32 = 1.0;
/// ApplyShunt's paired slam duration (BrnVehicleManager_ImpactHelpers.cpp:518, 0.2 s).
const KF_SHUNT_SLAM_DURATION: f32 = 0.2;
/// AddSlam refuses while a live slam is under this old (VehiclePhysics.cpp:6110, 0.5 s).
const KF_SLAM_RATE_LIMIT: f32 = 0.5;

/// A timed effect, live while `remaining` is positive. The console counts a slam life down in
/// UpdateSlam and a shunt life down in UpdateShunt; the host derives the same remaining time from the
/// start tick and the fixed step.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Timed {
    start: u64,
    duration: f32,
}
impl Timed {
    fn remaining(self, tick: u64, hz: f32) -> f32 {
        self.duration - tick.saturating_sub(self.start) as f32 / hz
    }
}
/// mi8LastContactedRaceCar with the timer it resets: mfTimeSinceLastRaceCarContact is zeroed by the
/// same write (BrnVehicleManager.cpp:565, 571). Only the latest touch is kept.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Contact {
    car: u32,
    tick: u64,
    impulse: f32,
}
#[derive(Debug, Clone)]
struct TrackedVehicle {
    id: u32,
    role: VehicleRole,
    crash_tick: Option<u64>,
    last_contact: Option<Contact>,
    /// mi8LastAttackersRaceCarIndex. Written by AddSlam and AddShunt; expiry does not clear it.
    last_attacker: Option<u32>,
    /// mSlamEffect (mfSlamLife counting down from mfTotalSlamTime).
    slam: Option<Timed>,
    /// mShuntEffect life.
    shunt: Option<Timed>,
    /// Impulse of the attack that set last_attacker (telemetry only).
    attack_impulse: f32,
}
impl TrackedVehicle {
    fn new(id: u32, role: VehicleRole) -> Self {
        Self {
            id,
            role,
            crash_tick: None,
            last_contact: None,
            last_attacker: None,
            slam: None,
            shunt: None,
            attack_impulse: 0.,
        }
    }
}
/// Sparse bounded identity registry. Allocation happens only at construction; each vehicle holds one
/// last contact and one last attacker, as the console's RaceCarState does.
#[derive(Debug, Clone)]
pub struct CausalTakedownTracker {
    vehicles: Vec<TrackedVehicle>,
    max_vehicles: usize,
    fixed_hz: f32,
    online: bool,
}
impl CausalTakedownTracker {
    pub fn new(fixed_hz: u32, max_vehicles: usize) -> Self {
        assert!(fixed_hz > 0);
        Self {
            vehicles: Vec::with_capacity(max_vehicles),
            max_vehicles,
            fixed_hz: fixed_hz as f32,
            online: false,
        }
    }
    /// Selects the contact window of IsBeingAttacked: 4 s online, 2 s offline. The host sets it before
    /// the evidence it feeds (the console reads the game mode when it evaluates the window).
    pub fn set_online(&mut self, online: bool) {
        self.online = online;
    }
    /// Repeated registration preserves the current life; use reset on respawn.
    pub fn register_vehicle(&mut self, id: u32, role: VehicleRole) -> bool {
        if let Some(v) = self.vehicles.iter_mut().find(|v| v.id == id) {
            v.role = role;
            return true;
        }
        if self.vehicles.len() == self.max_vehicles {
            return false;
        }
        self.vehicles.push(TrackedVehicle::new(id, role));
        true
    }
    fn index(&self, id: u32) -> Option<usize> {
        self.vehicles.iter().position(|v| v.id == id)
    }
    /// A vehicle that left or was reset no longer names its old identity as attacker or contact.
    fn invalidate_identity(&mut self, id: u32) {
        for v in &mut self.vehicles {
            if v.last_attacker == Some(id) {
                v.last_attacker = None;
            }
            if v.last_contact.is_some_and(|c| c.car == id) {
                v.last_contact = None;
            }
        }
    }
    pub fn reset_vehicle(&mut self, id: u32) {
        self.invalidate_identity(id);
        if let Some(i) = self.index(id) {
            self.vehicles[i] = TrackedVehicle::new(id, self.vehicles[i].role);
        }
    }
    pub fn retire_vehicle(&mut self, id: u32) {
        self.invalidate_identity(id);
        if let Some(i) = self.index(id) {
            self.vehicles.swap_remove(i);
        }
    }
    fn is_race(role: VehicleRole) -> bool {
        matches!(role, VehicleRole::Player | VehicleRole::Opponent)
    }
    /// The two race cars of a directed evidence, distinct, finite, and neither crashed. The console
    /// gates the contact record, ApplyShunt and ApplySlam on the same crash checks (BrnVehicleManager.cpp
    /// :433 `mbCrashing` early-out; CheckForAllTypesOfImpacts' crash gate).
    fn race_pair(&self, e: ContactEvidence) -> Option<(usize, usize)> {
        if e.attacker == e.victim || !e.impulse.is_finite() {
            return None;
        }
        let ai = self.index(e.attacker)?;
        let vi = self.index(e.victim)?;
        let (a, v) = (&self.vehicles[ai], &self.vehicles[vi]);
        if !Self::is_race(a.role) || !Self::is_race(v.role) || a.crash_tick.is_some() || v.crash_tick.is_some() {
            return None;
        }
        Some((ai, vi))
    }
    /// IsBeingSlamedOrShuntedByRaceCar @0x82615290 (VehiclePhysics.cpp:78-88): `other` is the last attacker
    /// and a slam or shunt is live.
    fn attacked_by(&self, i: usize, other: u32, tick: u64) -> bool {
        let v = &self.vehicles[i];
        v.last_attacker == Some(other)
            && (v.slam.is_some_and(|s| s.remaining(tick, self.fixed_hz) > 0.)
                || v.shunt.is_some_and(|s| s.remaining(tick, self.fixed_hz) > 0.))
    }
    /// The victim's fields as IsBeingAttacked reads them at `tick`. A contact stamped after `tick` is not
    /// yet part of the victim's history.
    fn attack_state(&self, i: usize, tick: u64) -> AttackState<Option<u32>> {
        let v = &self.vehicles[i];
        let hz = self.fixed_hz;
        let (since_contact, last_contact) = match v.last_contact.filter(|c| c.tick <= tick) {
            Some(c) => (tick.saturating_sub(c.tick) as f32 / hz, Some(c.car)),
            None => (f32::INFINITY, None),
        };
        AttackState {
            slam_life: v.slam.map_or(0., |s| s.remaining(tick, hz)),
            shunt_active: v.shunt.is_some_and(|s| s.remaining(tick, hz) > 0.),
            last_attacker: v.last_attacker,
            since_contact,
            last_contact,
        }
    }
    /// AddSlam (VehiclePhysics.cpp:6096-6135): refused while a live slam is under KF_SLAM_RATE_LIMIT old.
    /// The attacker is written only when the slam arms.
    fn add_slam(&mut self, i: usize, tick: u64, duration: f32, attacker: u32, impulse: f32) -> bool {
        let hz = self.fixed_hz;
        let v = &mut self.vehicles[i];
        if let Some(s) = v.slam {
            let remaining = s.remaining(tick, hz);
            if remaining > 0. && s.duration - remaining < KF_SLAM_RATE_LIMIT {
                return false;
            }
        }
        v.slam = Some(Timed { start: tick, duration });
        v.last_attacker = Some(attacker);
        v.attack_impulse = impulse;
        true
    }
    /// AddShunt (VehiclePhysics.cpp:6162-6214): a live shunt with more than KF_SHUNT_OVERWRITE_LIFE left is
    /// kept, and then the attacker is not written either.
    fn add_shunt(&mut self, i: usize, tick: u64, attacker: u32, impulse: f32) -> bool {
        let hz = self.fixed_hz;
        let v = &mut self.vehicles[i];
        if v.shunt.is_some_and(|s| s.remaining(tick, hz) > KF_SHUNT_OVERWRITE_LIFE) {
            return false;
        }
        v.shunt = Some(Timed { start: tick, duration: KF_SHUNT_LIFE });
        v.last_attacker = Some(attacker);
        v.attack_impulse = impulse;
        true
    }
    /// Records the console's last-contact write of HandleRaceCarRaceCarContact (BrnVehicleManager.cpp:
    /// 560-573). Evidence is directed: `attacker` is the car whose contact point is on its non-rear side,
    /// and its name is written into `victim`. Call it once per direction of a touch, as the console does.
    ///
    /// The console's gates are applied: a player is in the pair, both are race cars, neither is crashing,
    /// and the attacker is not already being slammed or shunted by the victim. It has no speed, impulse
    /// or closing gate. Traffic never writes this field (BrnVehicleManager_RaceCarTrafficContact.cpp
    /// writes no race-car contact). Not evaluated here: the contact point's front-of-car test, which
    /// needs the deformable box, and the console's previous-controls driver-type gate. Both are treated
    /// as passing.
    pub fn record_contact(&mut self, e: ContactEvidence) -> bool {
        let Some((ai, vi)) = self.race_pair(e) else {
            return false;
        };
        let player = self.vehicles[ai].role == VehicleRole::Player || self.vehicles[vi].role == VehicleRole::Player;
        if !player || self.attacked_by(ai, e.victim, e.tick) {
            return false;
        }
        self.vehicles[vi].last_contact = Some(Contact {
            car: e.attacker,
            tick: e.tick,
            impulse: e.impulse,
        });
        true
    }
    /// ApplyShunt (BrnVehicleManager_ImpactHelpers.cpp:478-527): AddShunt on the victim, then AddSlam for
    /// KF_SHUNT_SLAM_DURATION. Both write the aggressor as last attacker, each subject to its own refusal.
    /// No magnitude floor: the console applies a shunt at any closing speed the classifier passes, and the
    /// caller decides that verdict. Returns true when either effect armed. The magnitude (`impulse`) is
    /// stored for telemetry only. The shunt's direction must be a non-zero vector; the console's
    /// desired-speed term needs the victim's velocity, which the host does not pass here, so the shunt
    /// is taken as active with its full life.
    pub fn record_attack(&mut self, e: ContactEvidence) -> bool {
        if !e.direction.is_finite() || e.direction.normalize_or_zero() == Vec3::ZERO {
            return false;
        }
        let Some((_, vi)) = self.race_pair(e) else {
            return false;
        };
        let shunt = self.add_shunt(vi, e.tick, e.attacker, e.impulse);
        let slam = self.add_slam(vi, e.tick, KF_SHUNT_SLAM_DURATION, e.attacker, e.impulse);
        shunt || slam
    }
    /// ApplySlam (BrnVehicleManager_ImpactHelpers.cpp:536-575): AddSlam on the victim for `duration`
    /// seconds (CalculateSlamData's duration, supplied by the caller). The slam verdict itself
    /// (CheckForSlamAndTradingPaint) is the caller's. The offline counter-slam on the aggressor is not
    /// modelled, because its duration (CalculateSlamData's counter term) is not ported.
    pub fn record_slam(&mut self, e: ContactEvidence, duration: f32) -> bool {
        if !duration.is_finite() || duration <= 0. {
            return false;
        }
        let Some((_, vi)) = self.race_pair(e) else {
            return false;
        };
        self.add_slam(vi, e.tick, duration, e.attacker, e.impulse)
    }
    /// DetectStandardTakedown's attribution (BrnTakedownManager_Detect.cpp:453): IsBeingAttacked names the
    /// aggressor. Call once on the transition INTO a crash, after all same-tick contacts. The cause and
    /// direction are not read by the console's predicate and do not gate the credit. The credit is only
    /// the attribution. The confirm/dispatch pipeline decides whether the aggressor is still active.
    /// An unattributed crash still closes this life, preventing later rewards. Traffic is never a
    /// takedown victim.
    pub fn record_crash(&mut self, e: CrashEvidence) -> Option<TakedownCredit> {
        let vi = self.index(e.victim)?;
        if self.vehicles[vi].crash_tick.is_some() {
            return None;
        }
        let credit = if self.vehicles[vi].role == VehicleRole::Traffic {
            None
        } else {
            self.credit(vi, e)
        };
        self.vehicles[vi].crash_tick = Some(e.tick);
        credit
    }
    fn credit(&self, vi: usize, e: CrashEvidence) -> Option<TakedownCredit> {
        let state = self.attack_state(vi, e.tick);
        let live = state.slam_life > 0. || state.shunt_active;
        let aggressor = attacker(state, self.online).flatten()?;
        if aggressor == e.victim {
            return None;
        }
        let ai = self.index(aggressor)?;
        if !Self::is_race(self.vehicles[ai].role) {
            return None;
        }
        let v = &self.vehicles[vi];
        let impulse = if live {
            v.attack_impulse
        } else {
            v.last_contact.map_or(0., |c| c.impulse)
        };
        Some(TakedownCredit {
            attacker: aggressor,
            victim: e.victim,
            tick: e.tick,
            cause: e.cause,
            impulse,
            chain_depth: 0,
            dispatch: None,
        })
    }
}

#[cfg(test)]
mod causal_tests {
    use super::*;
    const HZ: u32 = 60;
    fn tracker() -> CausalTakedownTracker {
        let mut t = CausalTakedownTracker::new(HZ, 8);
        for (id, role) in [
            (1, VehicleRole::Player),
            (2, VehicleRole::Opponent),
            (3, VehicleRole::Opponent),
            (4, VehicleRole::Traffic),
        ] {
            assert!(t.register_vehicle(id, role));
        }
        t
    }
    /// One direction of a touch, with no magnitude: the console records a contact of any strength.
    fn touch(a: u32, b: u32, tick: u64) -> ContactEvidence {
        ContactEvidence {
            attacker: a,
            victim: b,
            tick,
            impulse: 1.,
            closing_speed: 0.,
            delta_speed: 0.,
            direction: Vec3::X,
            attacker_velocity: Vec3::ZERO,
        }
    }
    /// A slam or shunt applied by `a` onto `b`, with a non-zero direction.
    fn push(a: u32, b: u32, tick: u64) -> ContactEvidence {
        ContactEvidence {
            impulse: 8000.,
            ..touch(a, b, tick)
        }
    }
    fn crash(victim: u32, tick: u64, cause: CrashCause) -> CrashEvidence {
        CrashEvidence {
            victim,
            tick,
            cause,
            direction: Vec3::X,
        }
    }
    fn secs(s: f32) -> u64 {
        (s * HZ as f32).round() as u64
    }
    #[test]
    fn any_touch_is_recorded_and_credits_the_struck_car_causes_ignored() {
        for cause in [
            CrashCause::World,
            CrashCause::Vehicle(4),
            CrashCause::OffRoad,
            CrashCause::Direct(1),
        ] {
            let mut t = tracker();
            assert!(t.record_contact(touch(1, 2, 10)));
            let c = t.record_crash(crash(2, 20, cause)).unwrap();
            assert_eq!((c.attacker, c.chain_depth), (1, 0));
            assert_eq!(c.impulse, 1.);
        }
        // Direction is not read by IsBeingAttacked.
        let mut t = tracker();
        t.record_contact(touch(1, 2, 10));
        assert_eq!(
            t.record_crash(CrashEvidence {
                direction: -Vec3::X,
                ..crash(2, 20, CrashCause::World)
            })
            .unwrap()
            .attacker,
            1
        );
    }
    #[test]
    fn only_a_race_car_pair_with_a_player_records_a_contact() {
        let mut t = tracker();
        // Traffic never writes the last-contacted field (RaceCarTrafficContact has no such write).
        assert!(!t.record_contact(touch(4, 2, 1)));
        assert!(!t.record_contact(touch(2, 4, 1)));
        // Race-car-only contact: HandleRaceCarRaceCarContact's player gate (lbPlayerInvolved).
        assert!(!t.record_contact(touch(2, 3, 1)));
        assert!(!t.record_contact(touch(2, 2, 1)));
        assert!(t.record_crash(crash(2, 2, CrashCause::World)).is_none());
        assert!(t.record_crash(crash(4, 3, CrashCause::Vehicle(2))).is_none());
    }
    #[test]
    fn a_traffic_touch_is_not_a_relay_for_a_race_car_crash() {
        // Player hits a traffic car, which hits an opponent: the opponent was never touched by the player.
        let mut t = tracker();
        assert!(!t.record_contact(touch(1, 4, 10)));
        assert!(!t.record_contact(touch(4, 2, 11)));
        assert!(t.record_crash(crash(2, 12, CrashCause::Vehicle(4))).is_none());
    }
    #[test]
    fn a_touch_credits_only_the_struck_car_and_the_last_touch_wins() {
        let mut t = tracker();
        assert!(t.record_contact(touch(1, 2, 10)));
        // The striker is not credited for being touched by the car it hit.
        assert!(t.record_crash(crash(1, 11, CrashCause::World)).is_none());
        // Last touch wins, not the strongest: the console keeps one last-contacted car. Car 1 is the player,
        // so both touches must involve it.
        let mut t = tracker();
        t.record_contact(ContactEvidence { impulse: 8000., ..touch(2, 1, 10) });
        t.record_contact(touch(3, 1, 11));
        assert_eq!(t.record_crash(crash(1, 12, CrashCause::World)).unwrap().attacker, 3);
    }
    #[test]
    fn contact_window_is_two_seconds_offline_and_four_online_and_strict() {
        let mut t = tracker();
        t.record_contact(touch(1, 2, 0));
        assert!(t.record_crash(crash(2, secs(2.) - 1, CrashCause::World)).is_some());
        let mut t = tracker();
        t.record_contact(touch(1, 2, 0));
        assert!(t.record_crash(crash(2, secs(2.), CrashCause::World)).is_none());
        let mut t = tracker();
        t.set_online(true);
        t.record_contact(touch(1, 2, 0));
        assert!(t.record_crash(crash(2, secs(4.) - 1, CrashCause::World)).is_some());
        let mut t = tracker();
        t.set_online(true);
        t.record_contact(touch(1, 2, 0));
        assert!(t.record_crash(crash(2, secs(4.), CrashCause::World)).is_none());
    }
    #[test]
    fn a_striker_being_shunted_by_the_victim_is_not_recorded() {
        // Opponent 2 shunts player 1: player 1's attacker is 2 while the shunt lives.
        let mut t = tracker();
        assert!(t.record_attack(push(2, 1, 10)));
        assert!(!t.record_contact(touch(1, 2, 11)));
        assert!(t.record_crash(crash(2, 12, CrashCause::World)).is_none());
        // Once the shunt has expired, the same touch records again.
        let mut t = tracker();
        assert!(t.record_attack(push(2, 1, 0)));
        assert!(t.record_contact(touch(1, 2, secs(2.5))));
        assert_eq!(t.record_crash(crash(2, secs(2.5) + 1, CrashCause::World)).unwrap().attacker, 1);
    }
    #[test]
    fn crashing_cars_neither_record_nor_are_recorded() {
        let mut t = tracker();
        assert!(t.record_crash(crash(1, 5, CrashCause::World)).is_none());
        assert!(!t.record_contact(touch(1, 2, 10)));
        assert!(t.record_crash(crash(2, 11, CrashCause::World)).is_none());
        // An opponent that is already crashing is not struck either.
        let mut t = tracker();
        t.record_crash(crash(2, 5, CrashCause::World));
        assert!(!t.record_contact(touch(1, 2, 10)));
    }
    #[test]
    fn each_victim_is_credited_with_its_own_striker_and_mutual_touches_are_per_victim() {
        let mut t = tracker();
        t.record_contact(touch(1, 2, 10));
        t.record_contact(touch(1, 3, 10));
        assert_eq!(t.record_crash(crash(2, 10, CrashCause::Direct(1))).unwrap().attacker, 1);
        assert_eq!(t.record_crash(crash(3, 10, CrashCause::Direct(1))).unwrap().attacker, 1);
        // Two touches in both directions: each car is credited with the other, and neither is
        // refused by the other's crash (the aggressor's crash is the pipeline's gate, not this one).
        let mut t = tracker();
        t.record_contact(touch(1, 2, 10));
        t.record_contact(touch(2, 1, 10));
        assert_eq!(t.record_crash(crash(1, 10, CrashCause::Direct(2))).unwrap().attacker, 2);
        assert_eq!(t.record_crash(crash(2, 10, CrashCause::Direct(1))).unwrap().attacker, 1);
    }
    #[test]
    fn a_crash_closes_the_life_and_a_crashing_striker_still_names_the_victims_attacker() {
        let mut t = tracker();
        t.record_contact(touch(1, 2, 10));
        assert!(t.record_crash(crash(2, 11, CrashCause::World)).is_some());
        assert!(t.record_crash(crash(2, 12, CrashCause::World)).is_none());
        assert!(!t.record_contact(touch(1, 2, 12)));
        // The aggressor's own crash does not change the victim's attribution: standard_aggressor
        // decides that later, in the pipeline.
        let mut t = tracker();
        t.record_contact(touch(1, 2, 10));
        assert!(t.record_crash(crash(1, 11, CrashCause::World)).is_none());
        assert_eq!(t.record_crash(crash(2, 12, CrashCause::World)).unwrap().attacker, 1);
    }
    #[test]
    fn reset_retire_and_expiry_forget_the_old_life() {
        let mut t = tracker();
        t.record_contact(touch(1, 2, 10));
        t.reset_vehicle(2);
        assert!(t.record_crash(crash(2, 13, CrashCause::World)).is_none());
        t.reset_vehicle(2);
        t.record_contact(touch(1, 2, 20));
        t.retire_vehicle(1);
        t.register_vehicle(1, VehicleRole::Player);
        assert!(t.record_crash(crash(2, 21, CrashCause::World)).is_none());
        // A live slam survives its attacker's reset only as an unnamed effect: no credit.
        let mut t = tracker();
        assert!(t.record_slam(push(1, 2, 10), 1.0));
        t.reset_vehicle(1);
        assert!(t.record_crash(crash(2, 11, CrashCause::World)).is_none());
    }
    #[test]
    fn traffic_and_wrecks_are_never_credited_and_future_evidence_is_not_credited() {
        let mut t = tracker();
        t.record_contact(touch(1, 4, 10));
        assert!(t.record_crash(crash(4, 11, CrashCause::Direct(1))).is_none());
        let mut t = CausalTakedownTracker::new(60, 2);
        assert!(t.register_vehicle(u32::MAX, VehicleRole::Player));
        assert!(t.register_vehicle(2, VehicleRole::Opponent));
        assert!(!t.register_vehicle(3, VehicleRole::Traffic));
        assert!(t.record_contact(touch(u32::MAX, 2, 20)));
        assert!(t.record_crash(crash(2, 19, CrashCause::World)).is_none());
    }
    #[test]
    fn a_live_shunt_names_its_attacker_at_any_contact_age() {
        let mut t = tracker();
        assert!(t.record_attack(push(3, 2, 0)));
        // 1.67 s after a shunt with no contact at all: still credited (IsBeingAttacked, slam or shunt live).
        assert_eq!(t.record_crash(crash(2, secs(1.67), CrashCause::Vehicle(4))).unwrap().attacker, 3);
        // Past the shunt's 2 s life, and with no contact: no credit.
        let mut t = tracker();
        assert!(t.record_attack(push(3, 2, 0)));
        assert!(t.record_crash(crash(2, secs(2.) + 1, CrashCause::World)).is_none());
    }
    #[test]
    fn a_shunt_refused_while_strong_but_its_slam_still_names_the_attacker() {
        let mut t = tracker();
        assert!(t.record_attack(push(1, 2, 0)));
        // 0.5 s later the first shunt has 1.5 s left, so AddShunt refuses. ApplyShunt's AddSlam is past its
        // 0.2 s life, so it arms and names car 3 as the attacker.
        assert!(t.record_attack(push(3, 2, secs(0.5))));
        assert_eq!(t.record_crash(crash(2, secs(0.5) + 1, CrashCause::World)).unwrap().attacker, 3);
        // A shunt at 1.0 s or later finds the first life at or below 1.0 s and overwrites it.
        let mut t = tracker();
        assert!(t.record_attack(push(1, 2, 0)));
        assert!(t.record_attack(push(3, 2, secs(1.) + 1)));
        assert_eq!(t.record_crash(crash(2, secs(1.) + 2, CrashCause::World)).unwrap().attacker, 3);
    }
    #[test]
    fn a_live_slam_refuses_a_new_slam_for_half_a_second() {
        let mut t = tracker();
        assert!(t.record_slam(push(1, 2, 0), 1.0));
        assert!(!t.record_slam(push(3, 2, secs(0.4)), 1.0));
        assert_eq!(t.record_crash(crash(2, secs(0.4) + 1, CrashCause::World)).unwrap().attacker, 1);
        let mut t = tracker();
        assert!(t.record_slam(push(1, 2, 0), 1.0));
        assert!(t.record_slam(push(3, 2, secs(0.6)), 1.0));
        assert_eq!(t.record_crash(crash(2, secs(0.6) + 1, CrashCause::World)).unwrap().attacker, 3);
    }
    #[test]
    fn attacks_need_a_race_pair_a_direction_and_a_live_victim() {
        let mut t = tracker();
        assert!(!t.record_attack(push(1, 4, 0)));
        assert!(!t.record_attack(ContactEvidence { direction: Vec3::ZERO, ..push(1, 2, 0) }));
        assert!(!t.record_attack(push(2, 2, 0)));
        assert!(!t.record_slam(push(1, 2, 0), 0.));
        assert!(t.record_crash(crash(2, 1, CrashCause::World)).is_none());
    }
}

// ===========================================================================================
// Takedown classification (physics side), confirmation and reward dispatch (game-state side).
//
// Everything below is a pure function of its arguments: no clocks, no queues, no entity lookups.
// The host owns the car records and the pending event; these functions answer what the console
// decides. Sources:
//   GameSource/Physics/VehicleManager/BrnVehicleManager.cpp            (contact ladder, T-bone,
//       head-on, shunt, stationary, vertical), BrnVehicleManager_ImpactHelpers.cpp (footprint,
//       parallel planes), BrnVehicleManager_RaceCarTrafficContact.cpp (crash threshold),
//       BrnVehicleManager_CrashState.cpp (grinding arms), BrnVehicleManager_Construct.cpp (tuning)
//   GameSource/GameState/TakedownManager/BrnTakedownManager_Detect.cpp (detect / confirm / dispatch)
//   GameSource/GameState/BrnTakedownType.h (kind values)
// Speeds the console stores in mph are kept in mph in TakedownTuning and scaled by KF_MPH_TO_MPS
// at the comparison, as the console does. Physics-side speeds (|velocity|) are already m/s.
// Not ported: the slam/pile-on pre-rungs (need per-car VehiclePhysics history; see
// classify_contact), the paint rung (CheckForSlamAndTradingPaint @0x82619F30), ApplyShunt,
// marked-man tagging, scoring, and the traffic-check classifier's gate (see report).
// ===========================================================================================

use std::f32::consts::FRAC_PI_2;

/// flt_82F31928 (0.44704). MPH to m/s. BrnVehicleManager.cpp:1352, BrnTakedownManager_Detect.cpp:59.
pub const KF_MPH_TO_MPS: f32 = 0.44704;
/// KF_MIN_TAKEDOWN_SPEED = 50 mph (0x82FADECC). BrnTakedownManager.cpp:83.
pub const KF_MIN_TAKEDOWN_SPEED: f32 = 50.0 * KF_MPH_TO_MPS;
/// KF_TAKEDOWN_CONFIRMATION_TIME (0x82004014). BrnTakedownManager.cpp:60.
pub const KF_TAKEDOWN_CONFIRMATION_TIME: f32 = 0.1;
/// KF_ONLINE_TAKEDOWN_CONFIRMATION_TIME (0x82001C98). BrnTakedownManager.cpp:61.
pub const KF_ONLINE_TAKEDOWN_CONFIRMATION_TIME: f32 = 1.0;
/// KF_ONLINE_TAKEDOWN_IGNORE_TIME (0x82CDBDBC). BrnTakedownManager.cpp:58.
pub const KF_ONLINE_TAKEDOWN_IGNORE_TIME: f32 = 5.05;
/// KF_STATIONARY_MIN_SPEED_DIFF = 40 * 0.44704 m/s (0x82C5B950 init). BrnVehicleManager.cpp:1354.
pub const KF_STATIONARY_MIN_SPEED_DIFF: f32 = 40.0 * KF_MPH_TO_MPS;
/// KF_STATIONARY_SLOW_CAP = 20 * 0.44704 m/s (0x82C5B970 init). BrnVehicleManager.cpp:1355.
pub const KF_STATIONARY_SLOW_CAP: f32 = 20.0 * KF_MPH_TO_MPS;
/// KF_STATIONARY_FAST_FLOOR = 60 * 0.44704 m/s (0x82C5B990 init). BrnVehicleManager.cpp:1356.
pub const KF_STATIONARY_FAST_FLOOR: f32 = 60.0 * KF_MPH_TO_MPS;
/// KF_MAX_IMPACT_MASS (BrnVehicleManager_RaceCarTrafficContact.cpp:91).
pub const KF_MAX_IMPACT_MASS: f32 = 5000.0;
/// KF_PILEON_CRASH_THRESHOLD_SCALE (BrnVehicleManager.cpp:114). CheckForHittingAlreadyCrashingCar.
pub const KF_PILEON_CRASH_THRESHOLD_SCALE: f32 = 1.0;
/// KF_SLAM_REVENGE_CRASH_THRESHOLD_SCALE (BrnVehicleManager.cpp:121): victim shoved by the player.
pub const KF_SLAM_REVENGE_CRASH_THRESHOLD_SCALE: f32 = 2.0;
/// KF_SLAM_DEFAULT_CRASH_THRESHOLD_SCALE (BrnVehicleManager.cpp:122, flt_82004018).
pub const KF_SLAM_DEFAULT_CRASH_THRESHOLD_SCALE: f32 = 0.75;
/// KU8_GRINDING_FRAMES_TIMEOUT (byte_82F2A1A4). BrnVehicleManager_CrashState.cpp:103.
pub const KU8_GRINDING_FRAMES_TIMEOUT: u8 = 30;
/// KU8_GRINDING_FRAMES_TAKEDOWN_LIVE (byte_82F2A1A5). BrnVehicleManager_CrashState.cpp:104.
pub const KU8_GRINDING_FRAMES_TAKEDOWN_LIVE: u8 = 3;
/// KF_GRINDING_DURATION_FOR_GUI_SECONDS (flt_82001C98). BrnVehicleManager_CrashState.cpp:106.
pub const KF_GRINDING_DURATION_FOR_GUI_SECONDS: f32 = 1.0;
/// KF_OTHER_GRINDING_TAKEDOWN_SECONDS (flt_82001D9C). BrnVehicleManager_CrashState.cpp:107.
pub const KF_OTHER_GRINDING_TAKEDOWN_SECONDS: f32 = 2.0;
/// Air-time lane threshold of RaceCarPhysics::IsReallyInAir (splat @0x82FB82A0).
pub const KF_REALLY_IN_AIR_TIME: f32 = 0.2;

/// BrnGameState::ETakedownType (BrnTakedownType.h:11). NONE (-1) is `Option::None` at this layer.
/// UNKNOWN0/UNKNOWN1 (6, 7) are never produced by the console and are not represented.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TakedownKind {
    Standard = 0,
    Grinding = 1,
    TBone = 2,
    Vertical = 3,
    TrafficCheck = 4,
    HeadOn = 5,
    Double = 8,
    Revenge = 9,
    IntoCar = 10,
    IntoVan = 11,
    IntoBus = 12,
}
impl TakedownKind {
    /// The raw ETakedownType value the console writes into TakedownEvent::meType.
    pub fn decomp_value(self) -> i32 {
        self as i32
    }
    /// Inverse of decomp_value. None for NONE (-1) and for values the console never produces.
    pub fn from_decomp(v: i32) -> Option<Self> {
        Some(match v {
            0 => Self::Standard,
            1 => Self::Grinding,
            2 => Self::TBone,
            3 => Self::Vertical,
            4 => Self::TrafficCheck,
            5 => Self::HeadOn,
            8 => Self::Double,
            9 => Self::Revenge,
            10 => Self::IntoCar,
            11 => Self::IntoVan,
            12 => Self::IntoBus,
            _ => return None,
        })
    }
}

/// Which of the two contact cars. A is the first car of the contact pair in the console's
/// RaceCarResponseInfo (mpRaceCarA / meActiveRaceCarIndexA).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Side {
    A,
    B,
}
impl Side {
    pub fn other(self) -> Side {
        match self {
            Side::A => Side::B,
            Side::B => Side::A,
        }
    }
}

/// Vehicle class of a traffic car, as the traffic type response reports it
/// (BrnTraffic::VehicleClass; BrnTakedownManager_Detect.cpp:764).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrafficClass {
    Car,
    Van,
    Bus,
    BigRig,
}

/// Who crashed the victim, as far as the standard-path classifier cares. A traffic crasher picks an
/// INTO_* kind from its class; a missing class falls back to INTO_CAR (the console's default arm).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Crasher {
    Other,
    Traffic { class: Option<TrafficClass> },
}

/// Per-race-car inputs the contact classifiers read: the RaceCarPhysics transform, deformable AABB
/// (car frame, z fore/aft, x lateral), last-frame linear velocity, air-time lane z and the latches.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImpactCar {
    /// EntityId muValue of this car (the order the console compares for network head-ons).
    pub entity_id: u32,
    /// Transform origin (wAxis).
    pub origin: Vec3,
    /// Transform x axis (lateral, "right").
    pub right: Vec3,
    /// Transform y axis (up).
    pub up: Vec3,
    /// Transform z axis (forward, At).
    pub forward: Vec3,
    /// Deformable AABB min / max in the car frame (only x and z are read).
    pub aabb_min: Vec3,
    pub aabb_max: Vec3,
    /// mLastLinearVelocity (last frame, not post-solver).
    pub velocity: Vec3,
    pub mass: f32,
    /// Air-time lane z (mvTimeStandingStill_..._TimeWithTraction.z). > KF_REALLY_IN_AIR_TIME is
    /// airborne; == 0 is the grounded test the vertical arms use.
    pub air_time: f32,
    /// mbCrashing.
    pub crashing: bool,
    /// Network-controlled car (E_RACE_CAR_TYPE_NETWORK).
    pub network: bool,
    /// The player's car (mbRaceCarXIsPlayer).
    pub player: bool,
    /// HasRaceCarHadRecentImpact.
    pub recently_impacted: bool,
    /// The driver's boost control (maRaceCarDrivers[i].mControls.mbBoost).
    pub boosting: bool,
}

/// Contact-level inputs (RaceCarResponseInfo + the contact manifold).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ContactGeometry {
    /// mpContact->mNormal.
    pub normal: Vec3,
    /// mpContact->mPointOnA / mPointOnB.
    pub point_a: Vec3,
    pub point_b: Vec3,
    /// mfAngleBetweenCars: |acos(dot(normalize(At_A), normalize(At_B)))|, radians.
    pub angle_between_cars: f32,
    /// mfClosingSpeed = |mClosingVelocityAtoB| (m/s).
    pub closing_speed: f32,
    /// A is currently being slammed or shunted by B (IsBeingSlamedOrShuntedByRaceCar).
    pub a_shunted_by_b: bool,
    /// B is currently being slammed or shunted by A.
    pub b_shunted_by_a: bool,
}

/// Tuning the console reads from VehicleManager (BrnVehicleManager_Construct.cpp:318-334). Speeds
/// are mph, matching the console's stored values; the comparisons scale them by KF_MPH_TO_MPS.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TakedownTuning {
    /// mfTBoneTakedownMaxAngle (+171564) = 35 deg.
    pub t_bone_max_angle_deg: f32,
    /// mfTBoneTakedownSpeed (+171568) = 30 mph.
    pub t_bone_speed_mph: f32,
    /// mfMaxHeadToHeadAngle (+171628) = 45 deg.
    pub max_head_to_head_angle_deg: f32,
    /// mfMinHeadToHeadIndividualSpeed (+171636) = 40 mph.
    pub min_head_to_head_speed_mph: f32,
    /// mfMinShuntSpeed (+171580) = 12 mph.
    pub min_shunt_speed_mph: f32,
    /// mfFatalShuntSpeed (+171584) = 140 mph.
    pub fatal_shunt_speed_mph: f32,
}
impl Default for TakedownTuning {
    fn default() -> Self {
        Self {
            t_bone_max_angle_deg: 35.0,
            t_bone_speed_mph: 30.0,
            max_head_to_head_angle_deg: 45.0,
            min_head_to_head_speed_mph: 40.0,
            min_shunt_speed_mph: 12.0,
            fatal_shunt_speed_mph: 140.0,
        }
    }
}

/// Result of one contact through the classifier ladder.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ContactClass {
    /// No classifier fired.
    None,
    /// InstantTakedown committed: the victim crashes and the aggressor is credited with `kind`.
    Takedown {
        kind: TakedownKind,
        aggressor: Side,
        victim: Side,
    },
    /// Cars crash with NO takedown credit (SetRaceCarCrashing with type NONE).
    Crash,
    /// Force only, no crash: the shunt tiers of CheckForShuntAndNudge.
    Shove {
        impact: ShoveImpact,
        aggressor: Side,
        victim: Side,
    },
}

/// Impact tier of a force-only shove (BrnVehicleManager.cpp:1650-1660).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ShoveImpact {
    Nudge,
    Shunt,
    BoostShunt,
}

/// Result of the head-on rung's momentum decision (CheckForHeadToHead @0x8263D1A0).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HeadOn {
    /// The rung does not apply: angle or speed gate, or the loser is a network car.
    NotHeadOn,
    /// Equal momentum: both cars crash.
    Mutual,
    /// The lighter-momentum car is the victim.
    Decided { aggressor: Side },
}

// ---------------------------------------------------------------------------------------------
// Geometry helpers.
// ---------------------------------------------------------------------------------------------

/// SignOrZero as the console builds it: an `fcmpu` against 0.0, then `fsel(x, 1, -1)`.
fn sign_or_zero(x: f32) -> i8 {
    if x == 0.0 {
        0
    } else if x >= 0.0 {
        1
    } else {
        -1
    }
}

/// IsPointBetweenTwoParallelPlanes @0x825C5660 (BrnVehicleManager_ImpactHelpers.cpp:82). True when
/// the two plane points lie on opposite sides of `point` along `normal`.
pub fn point_between_parallel_planes(point: Vec3, plane_a: Vec3, plane_b: Vec3, normal: Vec3) -> bool {
    sign_or_zero((plane_a - point).dot(normal)) != sign_or_zero((plane_b - point).dot(normal))
}

/// CheckForVerticalTakedownSituation @0x825C56D8 (BrnVehicleManager_ImpactHelpers.cpp:108). Is the
/// contact point inside 80% of the car's deformable footprint (fore/aft z, lateral x)?
pub fn contact_on_footprint(car: &ImpactCar, contact_point: Vec3) -> bool {
    const KF_FOOTPRINT_SCALE: f32 = 0.8; // splat(flt_8208F9C8) @0x82FB9F70
    let offset = contact_point - car.origin;
    let fore_aft = offset.dot(car.forward);
    let lateral = offset.dot(car.right);
    car.aabb_max.z * KF_FOOTPRINT_SCALE > fore_aft
        && fore_aft > car.aabb_min.z * KF_FOOTPRINT_SCALE
        && car.aabb_max.x * KF_FOOTPRINT_SCALE > lateral
        && lateral > car.aabb_min.x * KF_FOOTPRINT_SCALE
}

/// ShouldRaceCarCrashOnCarImpact @0x825C6FF8 (BrnVehicleManager_RaceCarTrafficContact.cpp:160).
/// stress = (impactSpeed * min(otherMass, 5000) / victimMass) * vulnerability; crash when it beats
/// the victim's crash speed scaled by `scale`.
pub fn should_crash_on_car_impact(
    impact_speed: f32,
    other_mass: f32,
    victim_mass: f32,
    vulnerability: f32,
    victim_crash_speed_mps: f32,
    scale: f32,
) -> bool {
    let other = other_mass.min(KF_MAX_IMPACT_MASS);
    let stress = (impact_speed * other / victim_mass) * vulnerability;
    stress > victim_crash_speed_mps * scale
}

/// CarCarImpactSpeed (BrnVehicleManager.cpp:97): |normal projected onto the victim's ground plane
/// dot closing velocity|.
pub fn car_car_impact_speed(normal: Vec3, victim_up: Vec3, closing_velocity: Vec3) -> f32 {
    let flat = normal - victim_up * normal.dot(victim_up);
    flat.dot(closing_velocity).abs()
}

// ---------------------------------------------------------------------------------------------
// Physics-side classifiers.
// ---------------------------------------------------------------------------------------------

/// One side of the T-bone test: `rammer` drives across `victim`'s side. The rammer's lateral speed
/// across the victim's right axis must beat the threshold, and the rammer's origin must lie between
/// the victim's inset fore and aft planes.
fn side_ram(rammer: &ImpactCar, victim: &ImpactCar, min_lateral_mps: f32) -> bool {
    const KF_SLAB_INSET: f32 = 1.0; // splat(flt_82001C98) @0x82FB8280
    if victim.right.dot(rammer.velocity).abs() <= min_lateral_mps {
        return false;
    }
    let front = victim.forward * victim.aabb_max.z + victim.origin - victim.forward * KF_SLAB_INSET;
    let rear = victim.forward * victim.aabb_min.z + victim.origin + victim.forward * KF_SLAB_INSET;
    point_between_parallel_planes(rammer.origin, front, rear, victim.forward)
}

/// CheckForTBoneTakedown @0x8263D480 (BrnVehicleManager.cpp:1379). Returns the AGGRESSOR; the
/// victim is the other side. Gates: neither car crashing; ||angle| - pi/2| < max angle band; then A
/// rams B's side (A is tested first) or B rams A's side.
pub fn t_bone(a: &ImpactCar, b: &ImpactCar, angle_rad: f32, t: &TakedownTuning) -> Option<Side> {
    if a.crashing || b.crashing {
        return None;
    }
    let band = t.t_bone_max_angle_deg.to_radians();
    if !((angle_rad.abs() - FRAC_PI_2).abs() < band) {
        return None;
    }
    let min_lateral = t.t_bone_speed_mph * KF_MPH_TO_MPS;
    if side_ram(a, b, min_lateral) {
        return Some(Side::A);
    }
    if side_ram(b, a, min_lateral) {
        return Some(Side::B);
    }
    None
}

/// CheckForVerticalTakedown @0x8263D728 (BrnVehicleManager.cpp:1759). Returns the AGGRESSOR. The
/// aggressor must be airborne and the victim grounded. Gate: not both cars recently impacted. The
/// second arm (B falls on A) overwrites the first when both fire, as the console does.
pub fn vertical(a: &ImpactCar, b: &ImpactCar, c: &ContactGeometry) -> Option<Side> {
    if a.recently_impacted && b.recently_impacted {
        return None;
    }
    let mut fired = None;
    if contact_on_footprint(b, c.point_b) && a.air_time > KF_REALLY_IN_AIR_TIME && b.air_time == 0.0 {
        fired = Some(Side::A);
    }
    if contact_on_footprint(a, c.point_a) && b.air_time > KF_REALLY_IN_AIR_TIME && a.air_time == 0.0 {
        fired = Some(Side::B);
    }
    fired
}

/// CheckForHeadToHead @0x8263D1A0 (BrnVehicleManager.cpp:1487): the momentum decision only. Gates:
/// neither car crashing; |angle| >= (180 - max angle) deg; at least one car faster than the
/// individual minimum; the loser must not be a network car. Equal momentum crashes both.
pub fn head_on(a: &ImpactCar, b: &ImpactCar, angle_rad: f32, t: &TakedownTuning) -> HeadOn {
    if a.crashing || b.crashing {
        return HeadOn::NotHeadOn;
    }
    if angle_rad.abs() < (180.0 - t.max_head_to_head_angle_deg).to_radians() {
        return HeadOn::NotHeadOn;
    }
    let min_speed = t.min_head_to_head_speed_mph * KF_MPH_TO_MPS;
    let (sa, sb) = (a.velocity.length(), b.velocity.length());
    if !(sa > min_speed) && !(sb > min_speed) {
        return HeadOn::NotHeadOn;
    }
    let (ma, mb) = (a.mass * sa, b.mass * sb);
    if ma > mb {
        if b.network {
            return HeadOn::NotHeadOn;
        }
        HeadOn::Decided { aggressor: Side::A }
    } else if ma < mb {
        if a.network {
            return HeadOn::NotHeadOn;
        }
        HeadOn::Decided { aggressor: Side::B }
    } else {
        HeadOn::Mutual
    }
}

/// CheckForShuntAndNudge @0x8261A3A0 (BrnVehicleManager.cpp:1634). Force only, plus a crash above the
/// fatal speed. `closing` is passed in because the head-on rung scales it before this rung runs.
/// Gates: neither car recently impacted; the summed |dot(normal, At)| must reach 1.9; the aggressor
/// must not already be shunted by the victim. The aggressor is the car behind (A when the B origin
/// lies ahead of A along A's At axis).
pub fn shunt_or_nudge(
    a: &ImpactCar,
    b: &ImpactCar,
    c: &ContactGeometry,
    closing: f32,
    t: &TakedownTuning,
) -> ContactClass {
    if a.recently_impacted || b.recently_impacted {
        return ContactClass::None;
    }
    let alignment = c.normal.dot(a.forward).abs() + c.normal.dot(b.forward).abs();
    if 1.9 > alignment {
        return ContactClass::None;
    }
    let a_is_behind = (b.origin - a.origin).dot(a.forward) >= 0.0;
    let (aggressor, victim, aggressor_car, aggressor_shunted) = if a_is_behind {
        (Side::A, Side::B, a, c.a_shunted_by_b)
    } else {
        (Side::B, Side::A, b, c.b_shunted_by_a)
    };
    if aggressor_shunted {
        return ContactClass::None;
    }
    if closing > t.fatal_shunt_speed_mph * KF_MPH_TO_MPS {
        return ContactClass::Crash;
    }
    let impact = if closing > t.min_shunt_speed_mph * KF_MPH_TO_MPS {
        ShoveImpact::Shunt
    } else {
        ShoveImpact::Nudge
    };
    let impact = if aggressor_car.boosting && impact == ShoveImpact::Shunt {
        ShoveImpact::BoostShunt
    } else {
        impact
    };
    ContactClass::Shove {
        impact,
        aggressor,
        victim,
    }
}

/// CheckForStationaryTargetTakedown @0x8263D948 (BrnVehicleManager.cpp:1547). Online only. Cars
/// closer than 0.2 m apart (squared < 0.04) are ignored, as are cars whose speeds differ by less
/// than 40 mph. The slower car must be under 20 mph and the faster over 60 mph. The slower car is
/// the victim. Commits STANDARD.
pub fn stationary_target(a: &ImpactCar, b: &ImpactCar, online: bool) -> ContactClass {
    if a.crashing || b.crashing || !online {
        return ContactClass::None;
    }
    if (a.origin - b.origin).length_squared() < 0.040000003 {
        return ContactClass::None;
    }
    let (sa, sb) = (a.velocity.length(), b.velocity.length());
    if (sa - sb).abs() < KF_STATIONARY_MIN_SPEED_DIFF {
        return ContactClass::None;
    }
    let (aggressor, victim) = if !(sa > sb) {
        if sa > KF_STATIONARY_SLOW_CAP || sb < KF_STATIONARY_FAST_FLOOR {
            return ContactClass::None;
        }
        (Side::B, Side::A)
    } else {
        if sb > KF_STATIONARY_SLOW_CAP || sa < KF_STATIONARY_FAST_FLOOR {
            return ContactClass::None;
        }
        (Side::A, Side::B)
    };
    ContactClass::Takedown {
        kind: TakedownKind::Standard,
        aggressor,
        victim,
    }
}

/// Physics-side contact ladder, in the console's order (CheckForAllTypesOfImpacts @0x82642E58,
/// BrnVehicleManager.cpp:577 onward, after its pre-rungs): vertical, T-bone, head-on, shunt/nudge,
/// stationary. Returns the first rung that fires.
///
/// Not run here: CheckForPlayerSlammingAIIntoAI @0x8263E000 and CheckForHittingAlreadyCrashingCar
/// @0x8263DAC0. They run first in the console and need per-car VehiclePhysics history (last
/// attacker, last contacted car, time since contact). The host runs them, and calls this only when
/// they did not fire. The paint rung is not ported.
///
/// Head-on, offline: the console scales the closing speed by 5 and does NOT return (ApplyShunt is
/// not ported here), so the shunt rung sees the scaled value. Head-on, with a network car: commits
/// HEAD_ON when the entity-id order check passes (BrnVehicleManager.cpp:1518-1524).
pub fn classify_contact(
    a: &ImpactCar,
    b: &ImpactCar,
    c: &ContactGeometry,
    online: bool,
    t: &TakedownTuning,
) -> ContactClass {
    if a.crashing || b.crashing {
        return ContactClass::None;
    }
    if let Some(aggressor) = vertical(a, b, c) {
        return takedown(TakedownKind::Vertical, aggressor);
    }
    if let Some(aggressor) = t_bone(a, b, c.angle_between_cars, t) {
        return takedown(TakedownKind::TBone, aggressor);
    }
    let mut closing = c.closing_speed;
    match head_on(a, b, c.angle_between_cars, t) {
        HeadOn::Mutual => return ContactClass::Crash,
        HeadOn::Decided { aggressor } => {
            closing *= 5.0;
            if (a.network || b.network) && head_on_order_ok(a, b, aggressor) {
                return takedown(TakedownKind::HeadOn, aggressor);
            }
        }
        HeadOn::NotHeadOn => {}
    }
    let shove = shunt_or_nudge(a, b, c, closing, t);
    if shove != ContactClass::None {
        return shove;
    }
    if online {
        return stationary_target(a, b, online);
    }
    ContactClass::None
}

fn takedown(kind: TakedownKind, aggressor: Side) -> ContactClass {
    ContactClass::Takedown {
        kind,
        aggressor,
        victim: aggressor.other(),
    }
}

/// The entity-id order gate CheckForHeadToHead applies before a network head-on commit:
/// `mbPlayerWonImpact ? !(aggressor < victim) : !(victim < aggressor)` returns false.
fn head_on_order_ok(a: &ImpactCar, b: &ImpactCar, aggressor: Side) -> bool {
    let (agg, vic) = match aggressor {
        Side::A => (a, b),
        Side::B => (b, a),
    };
    if agg.player {
        agg.entity_id < vic.entity_id
    } else {
        vic.entity_id < agg.entity_id
    }
}

// ---------------------------------------------------------------------------------------------
// Grinding (UpdateAggressiveDriving @0x82640690, the two grind arms).
// ---------------------------------------------------------------------------------------------

/// Per-pair grind counters (mafPlayerGrindingOtherDurationSeconds / mau8FramesSincePlayerGrindingOther
/// and their reverse). The caller zeroes frames_since on each grind contact.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct GrindArm {
    pub duration: f32,
    pub frames_since: u8,
}

/// What one grind-arm step reports.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct GrindStep {
    /// Rising edge of the 1.0 s GUI threshold.
    pub gui_edge: bool,
    /// Commit InstantTakedown(GRINDING) this step.
    pub takedown: bool,
}

/// One step of a grind arm. Past the frame timeout the duration resets and nothing else happens
/// (frames are not counted). Otherwise the duration advances, the rising GUI edge is reported, and a
/// takedown fires when the duration reaches `takedown_after` on a live grind (fewer than
/// KU8_GRINDING_FRAMES_TAKEDOWN_LIVE frames since the last contact) against a non-network car.
/// The player-grinds-other arm uses takedown_after = 1.0 s; the rival-grinds-player arm uses
/// KF_OTHER_GRINDING_TAKEDOWN_SECONDS (2.0 s).
pub fn step_grind_arm(arm: &mut GrindArm, dt: f32, takedown_after: f32, takedown_allowed: bool) -> GrindStep {
    if arm.frames_since >= KU8_GRINDING_FRAMES_TIMEOUT {
        arm.duration = 0.0;
        return GrindStep::default();
    }
    let prev = arm.duration;
    arm.duration = prev + dt;
    let gui_edge = arm.duration >= KF_GRINDING_DURATION_FOR_GUI_SECONDS
        && prev < KF_GRINDING_DURATION_FOR_GUI_SECONDS;
    let takedown = takedown_allowed
        && arm.duration >= takedown_after
        && arm.frames_since < KU8_GRINDING_FRAMES_TAKEDOWN_LIVE;
    arm.frames_since += 1;
    GrindStep { gui_edge, takedown }
}

// ---------------------------------------------------------------------------------------------
// Game-state side: detection gates, standard classification, confirmation, dispatch.
// ---------------------------------------------------------------------------------------------

impl RaceCarData {
    /// Mark a primary crash of this car (DetectTakedowns @0x8239D808, BrnTakedownManager_Detect.cpp:315).
    /// Its own armed takedown, if it was the aggressor of an unconfirmed one, is dropped.
    pub fn on_victim_crashed(&mut self) {
        self.since_victim_crashed = 0.0;
        self.waiting = false;
    }
    /// Arm this car as the aggressor of a not-yet-confirmed takedown (DetectStandardTakedown
    /// @0x8237A3C0, BrnTakedownManager_Detect.cpp:473; the console also writes the pending event).
    pub fn arm_pending(&mut self) {
        self.since_victim_crashed = 0.0;
        self.waiting = true;
    }
}

/// DetectTakedowns candidate gate (BrnTakedownManager_Detect.cpp:291-310). Offline every primary
/// crash is a candidate; online only the local player's own crash is.
pub fn crash_is_candidate(online: bool, crashed_is_player: bool) -> bool {
    !online || crashed_is_player
}

/// The enable test Update uses before DetectTakedowns (BrnTakedownManager_Detect.cpp:159-167). An
/// offline car needs its engine running. `disable_all_tds` must already be ANDed with "a game mode is
/// present", as the console only reads the mode flag when a mode exists.
pub fn detection_enabled(player_active: bool, online: bool, engine_running: bool, disable_all_tds: bool) -> bool {
    player_active && (online || engine_running) && !disable_all_tds
}

/// The instant path of DetectInstantTakedown (BrnTakedownManager_Detect.cpp:330-386). `physics_kind`
/// is the kind the physics side tagged on the crash. Returns Some(kind) when the instant takedown
/// commits. None means the instant path declined, and the caller must run standard detection, as the
/// console does (DetectTakedowns falls through when DetectInstantTakedown returns false).
pub fn resolve_instant(
    physics_kind: Option<TakedownKind>,
    online: bool,
    victim_since_taken_down: f32,
    aggressor_active: bool,
    aggressor_crashing: bool,
) -> Option<TakedownKind> {
    let kind = physics_kind?;
    if online && victim_since_taken_down <= KF_ONLINE_TAKEDOWN_IGNORE_TIME {
        return None;
    }
    if !aggressor_active || aggressor_crashing {
        return None;
    }
    Some(kind)
}

/// The gate of the standard path (DetectStandardTakedown @0x8237A3C0). `attacker` is the output of
/// `attacker(state, online)` (IsBeingAttacked). A negative slot is the console's invalid index and is
/// treated as no attacker. Returns the aggressor slot to arm.
pub fn standard_aggressor(
    victim_active: bool,
    attacker: Option<i8>,
    aggressor_active: bool,
    aggressor_crashing: bool,
) -> Option<usize> {
    if !victim_active {
        return None;
    }
    let slot = usize::try_from(attacker?).ok()?;
    if slot >= 8 || !aggressor_active || aggressor_crashing {
        return None;
    }
    Some(slot)
}

/// The type the standard path gives an armed takedown (BrnTakedownManager_Detect.cpp:483-505).
/// Multiple > 1 is DOUBLE. Otherwise REVENGE when the aggressor owes the victim one and the mode
/// allows revenge (that clears the owed flag), then INTO_* for a traffic crasher, else STANDARD.
pub fn classify_standard(
    aggressor: &mut RaceCarData,
    victim_slot: usize,
    revenge_allowed: bool,
    crasher: Crasher,
) -> TakedownKind {
    if aggressor.multiple > 1 {
        return TakedownKind::Double;
    }
    if aggressor.revenge[victim_slot] && revenge_allowed {
        aggressor.revenge[victim_slot] = false;
        return TakedownKind::Revenge;
    }
    match crasher {
        Crasher::Traffic { class } => match class {
            Some(TrafficClass::Van) => TakedownKind::IntoVan,
            Some(TrafficClass::Bus) => TakedownKind::IntoBus,
            _ => TakedownKind::IntoCar,
        },
        Crasher::Other => TakedownKind::Standard,
    }
}

/// Outcome of one confirmation tick on an armed aggressor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ConfirmOutcome {
    /// Not armed.
    Idle,
    /// Still inside the confirmation window.
    Wait,
    /// The takedown stands: process the pending event.
    Confirm,
    /// The aggressor crashed, went inactive, or (offline) was too slow. The arm is dropped.
    Discard,
}

/// The aggressor's state at confirmation time.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AggressorView {
    pub active: bool,
    pub crashing: bool,
    /// RaceCarState::mfSpeedMPH.
    pub speed_mph: f32,
}

/// ProcessQueuedTakedowns per-car step (BrnTakedownManager_Detect.cpp:580-619). Advances the
/// confirmation clock, and once it passes the window (0.1 s offline, 1.0 s online) either confirms or
/// discards. Confirmation needs an active, non-crashing aggressor, and offline also needs
/// KF_MIN_TAKEDOWN_SPEED. Either way the arm clears.
pub fn tick_pending(car: &mut RaceCarData, dt: f32, online: bool, aggressor: AggressorView) -> ConfirmOutcome {
    if !car.waiting {
        return ConfirmOutcome::Idle;
    }
    car.since_victim_crashed += dt;
    let window = if online {
        KF_ONLINE_TAKEDOWN_CONFIRMATION_TIME
    } else {
        KF_TAKEDOWN_CONFIRMATION_TIME
    };
    if car.since_victim_crashed <= window {
        return ConfirmOutcome::Wait;
    }
    let stands = aggressor.active
        && !aggressor.crashing
        && (aggressor.speed_mph * KF_MPH_TO_MPS > KF_MIN_TAKEDOWN_SPEED || online);
    car.since_victim_crashed = 0.0;
    car.waiting = false;
    if stands {
        ConfirmOutcome::Confirm
    } else {
        ConfirmOutcome::Discard
    }
}

/// Inputs ProcessTakedownEvent reads (BrnTakedownManager_Detect.cpp:627-757).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DispatchInput {
    pub kind: TakedownKind,
    pub aggressor_slot: usize,
    pub victim_slot: usize,
    pub aggressor_is_player: bool,
    pub victim_is_player: bool,
    pub online: bool,
    /// mpModeManager->GetCurrentGameMode() != nullptr.
    pub in_game_mode: bool,
    /// KU_FLAG_ENFORCE_SOFT_TAKEDOWNS of the current mode.
    pub mode_enforces_soft_takedowns: bool,
}

/// What a confirmed takedown produces. The credit is the final kind plus the chain and multiple
/// counts that feed the scoring; the booleans say which side effects the host must perform.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TakedownOutcome {
    /// Final type. DOUBLE overrides in a mode when the multiple count is above one.
    pub kind: TakedownKind,
    pub chain_count: i32,
    pub multiple_count: i32,
    /// Start the takedown camera (player aggressor, offline, soft takedowns not enforced).
    pub start_takedown_camera: bool,
    /// Queue OnPlayerTakedown (player aggressor).
    pub player_takedown_action: bool,
    /// Push the event to the scoring queue (inside a mode).
    pub scoring_event: bool,
    /// Free burn: a player taking down a rival shuts the rival down and wins the pursuit.
    pub free_burn_shutdown: bool,
}

/// ProcessTakedownEvent @0x82393D40 (BrnTakedownManager_Detect.cpp:627-757): counters, the victim's
/// revenge debt and last-taken-down clock, and the mode-dependent dispatch. Marked-man tagging is not
/// modelled here.
pub fn process_takedown(
    aggressor: &mut RaceCarData,
    victim: &mut RaceCarData,
    input: DispatchInput,
) -> TakedownOutcome {
    let start_takedown_camera =
        !input.mode_enforces_soft_takedowns && !input.online && input.aggressor_is_player;

    aggressor.since_takedown = 0.0;
    aggressor.chain += 1;
    aggressor.multiple += 1;

    let mut kind = input.kind;
    let mut scoring_event = false;
    let mut free_burn_shutdown = false;
    if input.in_game_mode {
        if aggressor.multiple > 1 {
            kind = TakedownKind::Double;
        }
        scoring_event = true;
    } else if input.aggressor_is_player && !input.victim_is_player {
        free_burn_shutdown = true;
    }

    victim.since_taken_down = 0.0;
    victim.revenge[input.aggressor_slot] = true;

    TakedownOutcome {
        kind,
        chain_count: aggressor.chain,
        multiple_count: aggressor.multiple,
        start_takedown_camera,
        player_takedown_action: input.aggressor_is_player,
        scoring_event,
        free_burn_shutdown,
    }
}

#[cfg(test)]
mod pipeline_tests {
    use super::*;

    fn car(origin: Vec3, forward: Vec3, velocity: Vec3) -> ImpactCar {
        ImpactCar {
            entity_id: 0,
            origin,
            right: Vec3::X,
            up: Vec3::Y,
            forward,
            aabb_min: Vec3::new(-1.0, -1.0, -2.0),
            aabb_max: Vec3::new(1.0, 1.0, 2.0),
            velocity,
            mass: 1500.0,
            air_time: 0.0,
            crashing: false,
            network: false,
            player: false,
            recently_impacted: false,
            boosting: false,
        }
    }
    fn geometry(normal: Vec3, closing: f32) -> ContactGeometry {
        ContactGeometry {
            normal,
            point_a: Vec3::ZERO,
            point_b: Vec3::ZERO,
            angle_between_cars: 0.0,
            closing_speed: closing,
            a_shunted_by_b: false,
            b_shunted_by_a: false,
        }
    }

    #[test]
    fn kind_values_match_etakedowntype() {
        assert_eq!(TakedownKind::Standard.decomp_value(), 0);
        assert_eq!(TakedownKind::TBone.decomp_value(), 2);
        assert_eq!(TakedownKind::Vertical.decomp_value(), 3);
        assert_eq!(TakedownKind::IntoBus.decomp_value(), 12);
        assert_eq!(TakedownKind::from_decomp(-1), None);
        assert_eq!(TakedownKind::from_decomp(6), None);
        for v in [0, 1, 2, 3, 4, 5, 8, 9, 10, 11, 12] {
            assert_eq!(TakedownKind::from_decomp(v).unwrap().decomp_value(), v);
        }
    }

    #[test]
    fn footprint_is_eighty_percent_and_strict() {
        let b = car(Vec3::ZERO, Vec3::Z, Vec3::ZERO);
        assert!(contact_on_footprint(&b, Vec3::ZERO));
        // Lateral limit is 0.8 * 1.0 = 0.8, strict.
        assert!(!contact_on_footprint(&b, Vec3::new(0.8, 0.0, 0.0)));
        assert!(contact_on_footprint(&b, Vec3::new(0.79, 0.0, 0.0)));
        // Fore/aft limit is 0.8 * 2.0 = 1.6.
        assert!(!contact_on_footprint(&b, Vec3::new(0.0, 0.0, 1.6)));
        assert!(!contact_on_footprint(&b, Vec3::new(0.0, 0.0, -1.6)));
    }

    #[test]
    fn parallel_planes_split_the_point() {
        let (a, b) = (Vec3::new(0.0, 0.0, 1.0), Vec3::new(0.0, 0.0, -1.0));
        assert!(point_between_parallel_planes(Vec3::ZERO, a, b, Vec3::Z));
        assert!(!point_between_parallel_planes(Vec3::new(0.0, 0.0, 2.0), a, b, Vec3::Z));
    }

    #[test]
    fn car_car_speed_projects_out_the_victim_up() {
        let v = car_car_impact_speed(Vec3::X, Vec3::Y, Vec3::new(5.0, 0.0, 0.0));
        assert!((v - 5.0).abs() < 1e-6);
        // A normal purely along the victim's up projects to nothing.
        let v = car_car_impact_speed(Vec3::Y, Vec3::Y, Vec3::new(5.0, 0.0, 0.0));
        assert!(v.abs() < 1e-6);
    }

    #[test]
    fn crash_threshold_scales_with_mass_and_vulnerability() {
        // stress 20 * 1000/1000 = 20 vs threshold 10 * 0.75 = 7.5.
        assert!(should_crash_on_car_impact(20.0, 1000.0, 1000.0, 1.0, 10.0, 0.75));
        assert!(!should_crash_on_car_impact(5.0, 1000.0, 1000.0, 1.0, 10.0, 0.75));
        // Other mass is clamped at 5000.
        let capped = should_crash_on_car_impact(1.0, 1.0e6, 1000.0, 1.0, 1.0, 1.0);
        let at_cap = should_crash_on_car_impact(1.0, 5000.0, 1000.0, 1.0, 1.0, 1.0);
        assert_eq!(capped, at_cap);
        assert!(at_cap);
    }

    #[test]
    fn t_bone_needs_perpendicular_angle_and_lateral_ram() {
        let t = TakedownTuning::default();
        // B at origin facing Z. A sits off B's side (x = 3), in B's fore/aft slab, moving -X at 20 m/s.
        let b = car(Vec3::ZERO, Vec3::Z, Vec3::ZERO);
        let a = car(Vec3::new(3.0, 0.0, 0.0), Vec3::X, Vec3::new(-20.0, 0.0, 0.0));
        let right_angle = FRAC_PI_2;
        assert_eq!(t_bone(&a, &b, right_angle, &t), Some(Side::A));
        // Head-on angle is outside the 35 degree band.
        assert_eq!(t_bone(&a, &b, 0.0, &t), None);
        // Lateral speed below 30 mph (13.4 m/s) does not qualify.
        let slow = car(Vec3::new(3.0, 0.0, 0.0), Vec3::X, Vec3::new(-5.0, 0.0, 0.0));
        assert_eq!(t_bone(&slow, &b, right_angle, &t), None);
        // Crashing cars are excluded.
        let crashing = ImpactCar { crashing: true, ..b };
        assert_eq!(t_bone(&a, &crashing, right_angle, &t), None);
        // Swapped roles: B rams A's side, so the aggressor is B.
        let b_ram = car(Vec3::ZERO, Vec3::Z, Vec3::new(20.0, 0.0, 0.0));
        let a_still = car(Vec3::new(3.0, 0.0, 0.0), Vec3::Z, Vec3::ZERO);
        assert_eq!(t_bone(&a_still, &b_ram, right_angle, &t), Some(Side::B));
    }

    #[test]
    fn vertical_needs_airborne_aggressor_on_grounded_victim() {
        let mut b = car(Vec3::ZERO, Vec3::Z, Vec3::ZERO);
        let mut a = car(Vec3::new(0.0, 2.0, 0.0), Vec3::Z, Vec3::ZERO);
        let c = geometry(Vec3::Y, 5.0);
        a.air_time = 0.3;
        assert_eq!(vertical(&a, &b, &c), Some(Side::A));
        // Airtime at the threshold is not airborne.
        a.air_time = KF_REALLY_IN_AIR_TIME;
        assert_eq!(vertical(&a, &b, &c), None);
        a.air_time = 0.3;
        // An airborne victim fails the grounded test.
        b.air_time = 0.1;
        assert_eq!(vertical(&a, &b, &c), None);
        // Both cars recently impacted rejects outright.
        b.air_time = 0.0;
        a.recently_impacted = true;
        b.recently_impacted = true;
        assert_eq!(vertical(&a, &b, &c), None);
    }

    #[test]
    fn head_on_momentum_picks_the_lighter_loser() {
        let t = TakedownTuning::default();
        let pi = std::f32::consts::PI;
        let a = car(Vec3::ZERO, Vec3::Z, Vec3::new(0.0, 0.0, 30.0));
        let b = car(Vec3::new(0.0, 0.0, 5.0), -Vec3::Z, Vec3::new(0.0, 0.0, -10.0));
        // 1500*30 = 45000 vs 1500*10 = 15000: A is the aggressor.
        assert_eq!(head_on(&a, &b, pi, &t), HeadOn::Decided { aggressor: Side::A });
        // Not head-on enough.
        assert_eq!(head_on(&a, &b, 1.0, &t), HeadOn::NotHeadOn);
        // Equal momentum crashes both.
        let a_fast = car(Vec3::ZERO, Vec3::Z, Vec3::new(0.0, 0.0, 20.0));
        let b_slow = car(Vec3::new(0.0, 0.0, 5.0), -Vec3::Z, Vec3::new(0.0, 0.0, -20.0));
        assert_eq!(head_on(&a_fast, &b_slow, pi, &t), HeadOn::Mutual);
    }

    #[test]
    fn shunt_tiers_follow_closing_speed() {
        let t = TakedownTuning::default();
        let a = car(Vec3::ZERO, Vec3::Z, Vec3::ZERO);
        let b = car(Vec3::new(0.0, 0.0, 5.0), Vec3::Z, Vec3::ZERO);
        let c = geometry(Vec3::Z, 0.0);
        let shove = |impact| ContactClass::Shove {
            impact,
            aggressor: Side::A,
            victim: Side::B,
        };
        assert_eq!(shunt_or_nudge(&a, &b, &c, 50.0, &t), shove(ShoveImpact::Shunt));
        assert_eq!(shunt_or_nudge(&a, &b, &c, 2.0, &t), shove(ShoveImpact::Nudge));
        assert_eq!(shunt_or_nudge(&a, &b, &c, 80.0, &t), ContactClass::Crash);
        let boosted = ImpactCar { boosting: true, ..a };
        assert_eq!(shunt_or_nudge(&boosted, &b, &c, 50.0, &t), shove(ShoveImpact::BoostShunt));
        // Sideways contact is too glancing to be a shunt.
        let glancing = geometry(Vec3::X, 50.0);
        assert_eq!(shunt_or_nudge(&a, &b, &glancing, 50.0, &t), ContactClass::None);
    }

    #[test]
    fn stationary_target_is_online_only_and_speed_gated() {
        let a = car(Vec3::ZERO, Vec3::Z, Vec3::new(0.0, 0.0, 30.0));
        let b = car(Vec3::new(0.0, 0.0, 5.0), Vec3::Z, Vec3::new(0.0, 0.0, 5.0));
        let expect = ContactClass::Takedown {
            kind: TakedownKind::Standard,
            aggressor: Side::A,
            victim: Side::B,
        };
        assert_eq!(stationary_target(&a, &b, true), expect);
        assert_eq!(stationary_target(&a, &b, false), ContactClass::None);
        // Speed difference below 40 mph (17.9 m/s).
        let close = car(Vec3::new(0.0, 0.0, 5.0), Vec3::Z, Vec3::new(0.0, 0.0, 15.0));
        assert_eq!(stationary_target(&a, &close, true), ContactClass::None);
        // Faster car must exceed 60 mph (26.8 m/s): 25 m/s fails.
        let slow_fast = car(Vec3::ZERO, Vec3::Z, Vec3::new(0.0, 0.0, 25.0));
        assert_eq!(stationary_target(&slow_fast, &b, true), ContactClass::None);
    }

    #[test]
    fn classify_contact_prefers_vertical_and_respects_crashing() {
        let t = TakedownTuning::default();
        let b = car(Vec3::ZERO, Vec3::Z, Vec3::ZERO);
        let mut a = car(Vec3::new(0.0, 2.0, 0.0), Vec3::Z, Vec3::new(0.0, -5.0, 0.0));
        a.air_time = 0.5;
        let c = geometry(Vec3::Y, 5.0);
        assert_eq!(
            classify_contact(&a, &b, &c, false, &t),
            ContactClass::Takedown {
                kind: TakedownKind::Vertical,
                aggressor: Side::A,
                victim: Side::B
            }
        );
        let crashing = ImpactCar { crashing: true, ..b };
        assert_eq!(classify_contact(&a, &crashing, &c, false, &t), ContactClass::None);
    }

    #[test]
    fn grind_arm_takedown_timing_and_timeout() {
        let mut arm = GrindArm::default();
        assert_eq!(step_grind_arm(&mut arm, 0.5, 1.0, true), GrindStep::default());
        let s2 = step_grind_arm(&mut arm, 0.5, 1.0, true);
        assert!(s2.gui_edge);
        assert!(s2.takedown);
        // Network rival: no takedown, but the GUI edge still shows.
        let mut net = GrindArm::default();
        step_grind_arm(&mut net, 0.5, 1.0, false);
        let s = step_grind_arm(&mut net, 0.5, 1.0, false);
        assert!(s.gui_edge && !s.takedown);
        // Rival-grinds-player needs 2 s.
        // Continuous contact resets frames_since each step (the caller does this on every grind).
        let mut rival = GrindArm::default();
        for _ in 0..3 {
            rival.frames_since = 0;
            assert!(!step_grind_arm(&mut rival, 0.5, KF_OTHER_GRINDING_TAKEDOWN_SECONDS, true).takedown);
        }
        rival.frames_since = 0;
        assert!(step_grind_arm(&mut rival, 0.5, KF_OTHER_GRINDING_TAKEDOWN_SECONDS, true).takedown);
        // Stale contact past the frame timeout resets and fires nothing.
        let mut stale = GrindArm { duration: 1.5, frames_since: KU8_GRINDING_FRAMES_TIMEOUT };
        assert_eq!(step_grind_arm(&mut stale, 0.5, 1.0, true), GrindStep::default());
        assert_eq!(stale.duration, 0.0);
        assert_eq!(stale.frames_since, KU8_GRINDING_FRAMES_TIMEOUT);
        // A live grind older than 3 frames no longer takes down.
        let mut old = GrindArm { duration: 0.9, frames_since: KU8_GRINDING_FRAMES_TAKEDOWN_LIVE };
        assert!(!step_grind_arm(&mut old, 0.5, 1.0, true).takedown);
    }

    #[test]
    fn confirmation_window_and_speed_gate() {
        let fast = AggressorView { active: true, crashing: false, speed_mph: 60.0 };
        let slow = AggressorView { speed_mph: 20.0, ..fast };
        let mut car = RaceCarData::default();
        assert_eq!(tick_pending(&mut car, 0.1, false, fast), ConfirmOutcome::Idle);
        car.arm_pending();
        assert_eq!(tick_pending(&mut car, 0.05, false, fast), ConfirmOutcome::Wait);
        assert_eq!(tick_pending(&mut car, 0.06, false, fast), ConfirmOutcome::Confirm);
        assert!(!car.waiting);
        // Offline and too slow: discarded.
        car.arm_pending();
        assert_eq!(tick_pending(&mut car, 0.2, false, slow), ConfirmOutcome::Discard);
        // Online waits a full second and ignores speed.
        car.arm_pending();
        assert_eq!(tick_pending(&mut car, 0.9, true, slow), ConfirmOutcome::Wait);
        assert_eq!(tick_pending(&mut car, 0.2, true, slow), ConfirmOutcome::Confirm);
        // A crashed aggressor is discarded even online.
        car.arm_pending();
        let crashed = AggressorView { crashing: true, ..fast };
        assert_eq!(tick_pending(&mut car, 2.0, true, crashed), ConfirmOutcome::Discard);
    }

    #[test]
    fn instant_path_falls_back_to_standard_inside_ignore_window() {
        let k = Some(TakedownKind::Grinding);
        assert_eq!(resolve_instant(k, false, 0.0, true, false), k);
        assert_eq!(resolve_instant(k, true, 5.0, true, false), None);
        assert_eq!(resolve_instant(k, true, 5.1, true, false), k);
        assert_eq!(resolve_instant(k, false, 0.0, false, false), None);
        assert_eq!(resolve_instant(k, false, 0.0, true, true), None);
        assert_eq!(resolve_instant(None, false, 0.0, true, false), None);
    }

    #[test]
    fn standard_aggressor_rejects_invalid_slots() {
        assert_eq!(standard_aggressor(true, Some(3), true, false), Some(3));
        assert_eq!(standard_aggressor(true, Some(-1), true, false), None);
        assert_eq!(standard_aggressor(true, None, true, false), None);
        assert_eq!(standard_aggressor(false, Some(3), true, false), None);
        assert_eq!(standard_aggressor(true, Some(3), true, true), None);
    }

    #[test]
    fn standard_classification_order() {
        let mut agg = RaceCarData::default();
        assert_eq!(classify_standard(&mut agg, 1, true, Crasher::Other), TakedownKind::Standard);
        assert_eq!(
            classify_standard(&mut agg, 1, true, Crasher::Traffic { class: Some(TrafficClass::Van) }),
            TakedownKind::IntoVan
        );
        assert_eq!(
            classify_standard(&mut agg, 1, true, Crasher::Traffic { class: Some(TrafficClass::BigRig) }),
            TakedownKind::IntoCar
        );
        assert_eq!(
            classify_standard(&mut agg, 1, true, Crasher::Traffic { class: None }),
            TakedownKind::IntoCar
        );
        // Owed revenge wins over traffic and is consumed once.
        agg.revenge[1] = true;
        assert_eq!(
            classify_standard(&mut agg, 1, true, Crasher::Traffic { class: Some(TrafficClass::Bus) }),
            TakedownKind::Revenge
        );
        assert!(!agg.revenge[1]);
        // Revenge not allowed by the mode: the debt stays and the normal arm runs.
        agg.revenge[1] = true;
        assert_eq!(classify_standard(&mut agg, 1, false, Crasher::Other), TakedownKind::Standard);
        assert!(agg.revenge[1]);
        // A takedown inside the multiple window is DOUBLE.
        agg.multiple = 2;
        assert_eq!(classify_standard(&mut agg, 1, true, Crasher::Other), TakedownKind::Double);
    }

    #[test]
    fn dispatch_in_mode_double_and_scoring() {
        let mut agg = RaceCarData { multiple: 1, ..RaceCarData::default() };
        let mut vic = RaceCarData::default();
        let input = DispatchInput {
            kind: TakedownKind::Standard,
            aggressor_slot: 0,
            victim_slot: 1,
            aggressor_is_player: true,
            victim_is_player: false,
            online: false,
            in_game_mode: true,
            mode_enforces_soft_takedowns: false,
        };
        let out = process_takedown(&mut agg, &mut vic, input);
        assert_eq!(out.kind, TakedownKind::Double);
        assert_eq!((out.chain_count, out.multiple_count), (1, 2));
        assert!(out.scoring_event);
        assert!(!out.free_burn_shutdown);
        assert!(out.start_takedown_camera);
        assert!(out.player_takedown_action);
        assert!(vic.revenge[0]);
        assert_eq!(vic.since_taken_down, 0.0);
        assert_eq!(agg.since_takedown, 0.0);
    }

    #[test]
    fn dispatch_free_burn_shutdown_and_no_camera_online() {
        let input = DispatchInput {
            kind: TakedownKind::TBone,
            aggressor_slot: 0,
            victim_slot: 1,
            aggressor_is_player: true,
            victim_is_player: false,
            online: false,
            in_game_mode: false,
            mode_enforces_soft_takedowns: false,
        };
        let mut agg = RaceCarData::default();
        let mut vic = RaceCarData::default();
        let out = process_takedown(&mut agg, &mut vic, input);
        assert_eq!(out.kind, TakedownKind::TBone);
        assert!(out.free_burn_shutdown);
        assert!(!out.scoring_event);
        let mut agg2 = RaceCarData::default();
        let mut vic2 = RaceCarData::default();
        let out2 = process_takedown(&mut agg2, &mut vic2, DispatchInput { online: true, ..input });
        assert!(!out2.start_takedown_camera);
    }

    #[test]
    fn detection_gates() {
        assert!(detection_enabled(true, false, true, false));
        assert!(!detection_enabled(true, false, false, false));
        assert!(detection_enabled(true, true, false, false));
        assert!(!detection_enabled(true, true, true, true));
        assert!(!detection_enabled(false, true, true, false));
        assert!(crash_is_candidate(false, false));
        assert!(!crash_is_candidate(true, false));
        assert!(crash_is_candidate(true, true));
    }

    #[test]
    fn classify_contact_head_on_network_commit_needs_order() {
        let t = TakedownTuning::default();
        let pi = std::f32::consts::PI;
        let mut a = car(Vec3::ZERO, Vec3::Z, Vec3::new(0.0, 0.0, 30.0));
        let mut b = car(Vec3::new(0.0, 0.0, 5.0), -Vec3::Z, Vec3::new(0.0, 0.0, -10.0));
        a.network = true;
        a.entity_id = 10;
        b.entity_id = 20;
        let c = ContactGeometry {
            angle_between_cars: pi,
            ..geometry(Vec3::Z, 40.0)
        };
        // A is the non-player aggressor, so the console needs victim id < aggressor id: 20 < 10 fails.
        // The order gate then falls through; the offline-style shunt rung sees 40 * 5 = 200 m/s, past the
        // fatal speed, so the contact is a crash with no takedown credit.
        assert!(!head_on_order_ok(&a, &b, Side::A));
        assert_eq!(classify_contact(&a, &b, &c, true, &t), ContactClass::Crash);
        // A is the player: aggressor id < victim id is required, 10 < 20 passes.
        a.player = true;
        assert!(head_on_order_ok(&a, &b, Side::A));
        assert_eq!(
            classify_contact(&a, &b, &c, true, &t),
            ContactClass::Takedown {
                kind: TakedownKind::HeadOn,
                aggressor: Side::A,
                victim: Side::B
            }
        );
    }
}
