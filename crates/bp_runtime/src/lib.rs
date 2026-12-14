//! Shared Rust runtime identities, entity snapshots, and ordered tick events.
//! EntityId/EEntityTypeID are source ports. World and Event are host integration:
//! they do not claim to reproduce C++ module pools, scheduling, or all game events.
pub mod gameplay;
pub mod oncoming;
pub mod props;
pub mod interactions;
use gameplay::NearMissManager;
pub use gameplay::{BoostAction, GameMode, NearMissType};
use glam::{Quat, Vec3};
use std::collections::{BTreeMap, BTreeSet, VecDeque};
use vehicle_sim::boost_meter::{BoostMeter, BoostReward, CompletedStunt};
pub use vehicle_sim::collision_result::CollisionResult;
use vehicle_sim::takedown::{self as td, CausalTakedownTracker, ContactEvidence, CrashEvidence, RaceCarData};
pub use vehicle_sim::takedown::{CrashCause, TakedownCredit, TakedownDispatch, TakedownKind, TrafficClass, VehicleRole};

/// `GameModeParams::muFlags` bits the takedown manager reads (BrnGameModeParams.h:164-177).
pub const MODE_FLAG_DISABLE_ALL_TDS: u64 = 0x40_0000;
pub const MODE_FLAG_ENFORCE_SOFT_TAKEDOWNS: u64 = 0x2_0000_0000;
pub const MODE_FLAG_ALLOW_REVENGE_TAKEDOWNS: u64 = 0x8_0000_0000;
/// The console's active race car slots (E_ACTIVE_RACE_CAR_INDEX_COUNT); slot 0 is the player.
const RACE_CAR_SLOTS: usize = 8;
/// The fixed step the takedown clocks advance by (the tracker's window is also 60 Hz).
const FIXED_DT: f32 = 1.0 / 60.0;
/// HOST VALUE: how long a physics-classified (instant) takedown tag waits for its crash. The console
/// carries the type on the crash event itself; the host's contact and crash are recorded a few calls
/// apart within the same step.
const INSTANT_TAG_TICKS: u64 = 10;

/// A takedown DetectStandardTakedown armed on its aggressor, waiting for ProcessQueuedTakedowns.
#[derive(Debug, Clone, Copy)]
struct PendingTakedown {
    victim: EntityId,
    kind: TakedownKind,
    credit: TakedownCredit,
}
/// TakedownManager::RaceCarData for one active race car, plus its pending event.
#[derive(Debug, Clone, Copy)]
struct RaceCarRecord {
    slot: usize,
    data: RaceCarData,
    pending: Option<PendingTakedown>,
}

/// BrnWorld::EEntityTypeID, X360-attested values in BrnEntityTypes.h.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(i32)]
pub enum EntityType {
    Invalid = -1,
    World = 0,
    RaceCar = 1,
    TrafficVehicle = 2,
    Prop = 3,
    Trigger = 4,
    WorldGraphics = 5,
    RaceCarPart = 6,
    TrafficPart = 7,
    RaceCarWheel = 8,
    DetachedRaceCarWheel = 9,
    DetachedTrafficWheel = 10,
    PropCollisionRaceCar = 11,
    PropCollisionTraffic = 12,
    FirstReplayType = 32,
    ReplayRaceCar = 33,
    Count = 34,
}

/// CgsSceneManager::EntityId: owner:[31..24], entity:[23..10], part:[9..0].
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct EntityId(u32);
impl EntityId {
    pub const INVALID: Self = Self(u32::MAX);
    /// EntityId::Set @0x82277330. Owner bound is <128, distinct from SetOwner.
    pub const fn new(owner: u8, index: u16, part: u16) -> Self {
        assert!(owner < 128 && index < 16384 && part < 1024);
        Self((owner as u32) << 24 | (index as u32) << 10 | part as u32)
    }
    pub const fn from_word(word: u32) -> Self {
        Self(word)
    }
    pub const fn word(self) -> u32 {
        self.0
    }
    pub const fn owner(self) -> u8 {
        (self.0 >> 24) as u8
    }
    pub const fn index(self) -> u16 {
        ((self.0 >> 10) & 0x3fff) as u16
    }
    pub const fn part(self) -> u16 {
        (self.0 & 0x3ff) as u16
    }
    pub const fn valid(self) -> bool {
        self.0 != u32::MAX
    }
    pub const fn same_entity(self, other: Self) -> bool {
        self.0 & !0x3ff == other.0 & !0x3ff
    }
    /// SetOwner @0x8229FEF0 preserves the source's narrower <=12 assertion.
    pub fn set_owner(&mut self, owner: u8) {
        assert!(owner <= 12);
        self.0 = self.0 & 0x00ffffff | (owner as u32) << 24;
    }
    pub fn set_index(&mut self, index: u16) {
        assert!(index < 16384);
        self.0 = self.0 & 0xff0003ff | (index as u32) << 10;
    }
    pub fn set_part(&mut self, part: u16) {
        assert!(part < 1024);
        self.0 = self.0 & !0x3ff | part as u32;
    }
}
pub const PLAYER: EntityId = EntityId::new(EntityType::RaceCar as u8, 0, 0);

/// Readable cross-subsystem snapshot; physics bodies remain owned by their simulator.
#[derive(Debug, Clone, Copy)]
pub struct EntityState {
    pub position: Vec3,
    pub rotation: Quat,
    pub velocity: Vec3,
    pub crashing: bool,
}
impl EntityState {
    /// Signed forward m/s, matching RaceCarState::mfSpeedMPH after the mph conversion.
    /// Lateral motion and reverse travel must not become forward speed for gameplay gates.
    pub fn forward_speed(&self) -> f32 {
        (self.rotation * Vec3::Z).dot(self.velocity)
    }
}
#[derive(Debug, Clone, PartialEq)]
pub enum Event {
    Prop(props::PropEvent),
    Interaction(interactions::InteractionEvent),
    CompletedStunt(CompletedStunt),
    DrivingBoostStateChanged(DrivingBoostState),
    NearMiss {
        entity: EntityId,
        kind: NearMissType,
        count: u32,
    },
    NearMissChainInProgress {
        count: u32,
    },
    NearMissChainComplete {
        count: u32,
        succeeded: bool,
    },
    VehicleCollision(CollisionResult),
    HeavyCollision(CollisionResult),
    VehicleCrash {
        entity: EntityId,
        cause: CrashCause,
        direction: Vec3,
    },
    VehicleWrecked {
        entity: EntityId,
    },
    Slam {
        attacker: EntityId,
        victim: EntityId,
        impulse: f32,
    },
    Takedown(TakedownCredit),
    TrafficTakedown(TakedownCredit),
    /// Free burn: the player took down a rival race car (ProcessTakedownEvent's ShutdownAction; the
    /// console also calls ProgressionManager::OnPursuitWon with the rival's id).
    RivalShutdown {
        attacker: EntityId,
        victim: EntityId,
    },
    PartDetached {
        vehicle: EntityId,
        part: u16,
        position: Vec3,
    },
    /// Host notification from the existing simulation; no invented retail event number.
    CarCrashed {
        entity: EntityId,
        normal: Vec3,
        speed_mph: f32,
    },
    CarReset {
        entity: EntityId,
    },
    /// HandleRaceCarTrafficCarContact posts AddEvent(...,73,2).
    PlayerCheckedTraffic {
        traffic_global_index: u16,
    },
    /// Answer to a showtime traffic-type request (BrnTrafficIO::TrafficTypeResponse, consumed by
    /// GameStateModule::UpdateShowtimeMode @0x82380EF8). `class` is BrnTraffic::VehicleClass
    /// (0 car, 1 van, 2 bus, 3 big rig); `type_id` is the vehicle asset CgsID.
    TrafficTypeResponse {
        traffic_index: u16,
        class: u8,
        type_id: u64,
    },
}
impl Event {
    pub fn game_event_id(&self) -> Option<u16> {
        match self {
            Self::NearMiss { .. } => Some(64),
            Self::NearMissChainInProgress { .. } => Some(65),
            Self::NearMissChainComplete { .. } => Some(66),
            Self::PlayerCheckedTraffic { .. } => Some(73),
            _ => None,
        }
    }
}
#[derive(Debug, Clone, PartialEq)]
pub struct TickEvent {
    pub tick: u64,
    pub event: Event,
}

/// Host coordination for shared snapshots and event ownership, independent of rendering.
/// No automatic index allocation: subsystem pools supply source-compatible identities.
/// Host reward tuning; these counters are not source event IDs or retail rates.
#[derive(Debug, Clone, Copy, Default)]
pub struct GameplayStats {
    pub collisions: u64,
    pub heavy_collisions: u64,
    pub crashes: u64,
    pub wrecks: u64,
    pub slams: u64,
    pub takedowns: u64,
    pub traffic_takedowns: u64,
    pub score: u64,
    pub near_misses: u64,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Notification {
    TrafficCheck,
    BarrelRoll,
    AirSpin,
    HandbrakeTurn,
    CleanLanding,
    Tailgating,
    Oncoming,
    InAir,
    Drifting,
    AirSpinning,
    NearMiss,
    CrashEscape,
    Slam,
    Takedown,
    TrafficTakedown,
    Wrecked,
}
#[derive(Debug, Clone, Copy)]
pub struct HudNotification {
    pub tick: u64,
    pub kind: Notification,
    /// For Takedown / TrafficTakedown: the dispatched type and counters the HUD message reads.
    pub takedown: Option<TakedownDispatch>,
}
/// Neutral hardware hook. Hosts may drain and send this to a supported device.
#[derive(Debug, Clone, Copy)]
pub struct HapticFeedback {
    pub tick: u64,
    pub intensity: f32,
    pub seconds: f32,
}
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct DrivingBoostState {
    pub in_air: bool,
    pub drifting: bool,
    pub spinning: bool,
    pub oncoming: bool,
    pub tailgating: bool,
}
const MAX_EVENTS: usize = 512;
const MAX_FEEDBACK: usize = 16;
#[derive(Clone)]
pub struct World {
    tick: u64,
    entities: BTreeMap<EntityId, EntityState>,
    events: Vec<TickEvent>,
    tracker: CausalTakedownTracker,
    roles: BTreeMap<EntityId, VehicleRole>,
    crashed: BTreeSet<EntityId>,
    wrecked: BTreeSet<EntityId>,
    awarded: BTreeSet<EntityId>,
    slams: [Option<(u32, u32, u64)>; 64],
    next_slam: usize,
    stats: GameplayStats,
    boost_actions: Vec<BoostAction>,
    near_misses: NearMissManager,
    mode: GameMode,
    oncoming_detector: oncoming::OncomingDetector,
    oncoming_active: bool,
    tailgate_seconds: f32,
    tailgate_distance: f32,
    oncoming_distance: f32,
    air_seconds: f32,
    driving_boost_state: DrivingBoostState,
    gameplay_updated_tick: Option<u64>,
    stunt_record_tick: Option<u64>,
    checked_this_tick: [Option<u16>; 8],
    notifications: VecDeque<HudNotification>,
    haptics: VecDeque<HapticFeedback>,
    pub dropped_presentation_events: u64,
    race_cars: BTreeMap<EntityId, RaceCarRecord>,
    instant_tags: VecDeque<(EntityId, EntityId, TakedownKind, u64)>,
    mode_flags: u64,
    traffic_classes: BTreeMap<EntityId, TrafficClass>,
}
impl Default for World {
    fn default() -> Self {
        Self {
            tick: 0,
            entities: BTreeMap::new(),
            events: Vec::with_capacity(MAX_EVENTS),
            tracker: CausalTakedownTracker::new(60, 1024),
            roles: BTreeMap::new(),
            crashed: BTreeSet::new(),
            wrecked: BTreeSet::new(),
            awarded: BTreeSet::new(),
            slams: [None; 64],
            next_slam: 0,
            stats: GameplayStats::default(),
            boost_actions: Vec::new(),
            near_misses: NearMissManager::default(),
            mode: GameMode::None,
            oncoming_detector: oncoming::OncomingDetector::default(),
            oncoming_active: false,
            tailgate_seconds: 0.0,
            tailgate_distance: 0.0,
            oncoming_distance: 0.0,
            air_seconds: 0.0,
            driving_boost_state: DrivingBoostState::default(),
            gameplay_updated_tick: None,
            stunt_record_tick: None,
            checked_this_tick: [None; 8],
            notifications: VecDeque::with_capacity(MAX_FEEDBACK),
            haptics: VecDeque::with_capacity(MAX_FEEDBACK),
            dropped_presentation_events: 0,
            race_cars: BTreeMap::new(),
            instant_tags: VecDeque::with_capacity(MAX_FEEDBACK),
            mode_flags: 0,
            traffic_classes: BTreeMap::new(),
        }
    }
}
impl World {
    pub fn tick(&self) -> u64 {
        self.tick
    }
    /// Advance one fixed step. The takedown clocks run here (UpdateTakedownTimes, then
    /// ProcessQueuedTakedowns), so a confirmed takedown carries the new tick.
    pub fn next_tick(&mut self) {
        self.tick = self.tick.checked_add(1).expect("runtime tick overflow");
        self.checked_this_tick = [None; 8];
        self.update_takedowns(FIXED_DT);
    }
    pub fn observe(&mut self, id: EntityId, state: EntityState) {
        assert!(id.valid());
        if !self.roles.contains_key(&id) {
            let role = if id == PLAYER {
                Some(VehicleRole::Player)
            } else if id.owner() == EntityType::RaceCar as u8 && id.part() == 0 {
                Some(VehicleRole::Opponent)
            } else if id.owner() == EntityType::TrafficVehicle as u8 && id.part() == 0 {
                Some(VehicleRole::Traffic)
            } else {
                None
            };
            if let Some(role) = role {
                self.register_vehicle(id, role);
            }
        }
        self.entities.insert(id, state);
    }
    pub fn get(&self, id: EntityId) -> Option<&EntityState> {
        self.entities.get(&id)
    }
    pub fn remove(&mut self, id: EntityId) -> Option<EntityState> {
        self.tracker.retire_vehicle(id.word());
        self.near_misses.retire(id);
        self.roles.remove(&id);
        self.crashed.remove(&id);
        self.wrecked.remove(&id);
        self.awarded.remove(&id);
        self.drop_race_car(id);
        self.traffic_classes.remove(&id);
        self.instant_tags.retain(|&(v, a, _, _)| v != id && a != id);
        self.entities.remove(&id)
    }
    pub fn entity_count(&self) -> usize {
        self.entities.len()
    }
    /// Core gameplay consumes events immediately, independently of rendering/drains.
    pub fn emit(&mut self, event: Event) {
        if let Event::PlayerCheckedTraffic {
            traffic_global_index,
        } = &event
        {
            if self
                .checked_this_tick
                .contains(&Some(*traffic_global_index))
            {
                return;
            }
            if let Some(slot) = self
                .checked_this_tick
                .iter_mut()
                .find(|slot| slot.is_none())
            {
                *slot = Some(*traffic_global_index);
            }
        }
        if matches!(event, Event::CompletedStunt(_)) {
            if self.stunt_record_tick == Some(self.tick) {
                return;
            }
            self.stunt_record_tick = Some(self.tick);
        }
        match &event {
            Event::VehicleCollision(r) => {
                if r.a == PLAYER.word() {
                    if let Some(b) = r.b {
                        self.near_misses.contact(EntityId::from_word(b));
                    }
                } else if r.b == Some(PLAYER.word()) {
                    self.near_misses.contact(EntityId::from_word(r.a));
                }
                self.stats.collisions += 1;
                if r.a == PLAYER.word() || r.b == Some(PLAYER.word()) {
                    self.push_haptic((r.impact_speed / 40.0).clamp(0.0, 1.0), 0.12);
                }
            }
            Event::HeavyCollision(_) => self.stats.heavy_collisions += 1,
            Event::VehicleCrash { entity, .. } => {
                self.stats.crashes += 1;
                if *entity != PLAYER && entity.owner() != 2 {
                    self.near_misses.crash(*entity);
                }
            }
            Event::VehicleWrecked { entity } => {
                self.stats.wrecks += 1;
                if *entity == PLAYER {
                    self.notify(Notification::Wrecked);
                    self.boost_actions.push(BoostAction::Wrecked);
                }
            }
            Event::Slam {
                attacker, victim, ..
            } => {
                if *victim == PLAYER {
                    self.boost_actions.push(BoostAction::Slammed);
                }
                self.stats.slams += 1;
                if *attacker == PLAYER {
                    self.notify(Notification::Slam);
                    self.boost_actions.push(BoostAction::Slam);
                }
            }
            Event::Takedown(c) | Event::TrafficTakedown(c) => {
                if c.victim == PLAYER.word() && c.attacker != PLAYER.word() {
                    self.boost_actions.push(BoostAction::TakenDown);
                }
                if c.attacker == PLAYER.word()
                    && self.roles.get(&EntityId::from_word(c.victim))
                        == Some(&VehicleRole::Opponent)
                    && self.awarded.insert(EntityId::from_word(c.victim))
                {
                    self.stats.takedowns += 1;
                    let traffic = matches!(&event, Event::TrafficTakedown(_));
                    if traffic {
                        self.stats.traffic_takedowns += 1;
                    }
                    self.stats.score = self.stats.score.saturating_add(1000);
                    self.boost_actions.push(BoostAction::Takedown);
                    self.near_misses.takedown(EntityId::from_word(c.victim));
                    self.notify_with(
                        if traffic {
                            Notification::TrafficTakedown
                        } else {
                            Notification::Takedown
                        },
                        c.dispatch,
                    );
                    self.push_haptic(0.8, 0.2);
                }
            }
            Event::CompletedStunt(stunt) => {
                self.boost_actions.push(BoostAction::Stunt(*stunt));
                if stunt.mask & 1 != 0 && stunt.barrel_rolls > 0 {
                    self.notify(Notification::BarrelRoll);
                }
                if stunt.mask & 2 != 0 && stunt.air_spin_angle != 0.0 {
                    self.notify(Notification::AirSpin);
                }
                if stunt.mask & 4 != 0 && stunt.handbrake_turn_angle != 0.0 {
                    self.notify(Notification::HandbrakeTurn);
                }

                if stunt.mask & 8 != 0 {
                    self.notify(Notification::CleanLanding);
                }
            }
            Event::NearMiss { kind, .. } => {
                self.stats.near_misses += 1;
                self.boost_actions.push(BoostAction::NearMiss(*kind));
                self.notify(
                    if matches!(
                        kind,
                        NearMissType::CrashEscapeTraffic | NearMissType::CrashEscapeRaceCar
                    ) {
                        Notification::CrashEscape
                    } else {
                        Notification::NearMiss
                    },
                );
            }
            Event::PlayerCheckedTraffic {
                traffic_global_index,
            } => {
                self.near_misses
                    .check(EntityId::new(2, *traffic_global_index, 0));
                self.boost_actions.push(BoostAction::TrafficCheck);
                self.notify(Notification::TrafficCheck);
            }
            Event::CarReset { entity } => self.reset_vehicle(*entity),
            Event::Interaction(interactions::InteractionEvent::Boost {kind}) => {
                use vehicle_sim::boost_meter::StuntElement;
                let element=match kind {interactions::CollectibleKind::Jump=>StuntElement::Jump,interactions::CollectibleKind::Smash=>StuntElement::Smash,interactions::CollectibleKind::Billboard=>StuntElement::Billboard};
                self.boost_actions.push(BoostAction::StuntElement(element));
            }
            _ => {}
        }
        if self.events.len() == MAX_EVENTS {
            self.dropped_presentation_events += 1;
            return;
        }
        self.events.push(TickEvent {
            tick: self.tick,
            event,
        });
    }
    pub fn register_vehicle(&mut self, id: EntityId, role: VehicleRole) -> bool {
        if !id.valid() || !self.tracker.register_vehicle(id.word(), role) {
            return false;
        }
        self.roles.insert(id, role);
        match role {
            VehicleRole::Traffic => self.drop_race_car(id),
            VehicleRole::Player | VehicleRole::Opponent => self.ensure_race_car(id, role),
        }
        true
    }
    /// Give a race car a TakedownManager slot (0 is the player's). Without a free slot the car has
    /// no record: takedowns involving it are reported without a type, as before the pipeline.
    fn ensure_race_car(&mut self, id: EntityId, role: VehicleRole) {
        if self.race_cars.contains_key(&id) {
            return;
        }
        let used = |slot: usize| self.race_cars.values().any(|r| r.slot == slot);
        let slot = if role == VehicleRole::Player {
            (!used(0)).then_some(0)
        } else {
            (1..RACE_CAR_SLOTS).find(|&s| !used(s))
        };
        if let Some(slot) = slot {
            self.race_cars.insert(id, RaceCarRecord { slot, data: RaceCarData::default(), pending: None });
        }
    }
    /// A race car left the race-car pool: its slot's revenge debts and any takedown armed on it go too.
    fn drop_race_car(&mut self, id: EntityId) {
        let Some(gone) = self.race_cars.remove(&id) else { return };
        for r in self.race_cars.values_mut() {
            r.data.revenge[gone.slot] = false;
            if r.pending.is_some_and(|p| p.victim == id) {
                r.pending = None;
                r.data.waiting = false;
                r.data.since_victim_crashed = 0.0;
            }
        }
    }
    /// The current mode's `GameModeParams::muFlags` (only read while a mode is running).
    pub fn set_mode_flags(&mut self, flags: u64) {
        self.mode_flags = flags;
    }
    /// The traffic-type answer for a traffic car (BrnTraffic::VehicleClass), which picks INTO_CAR /
    /// INTO_VAN / INTO_BUS when a race car is checked into it.
    pub fn set_traffic_class(&mut self, id: EntityId, class: TrafficClass) {
        if self.traffic_classes.get(&id) != Some(&class) {
            self.traffic_classes.insert(id, class);
        }
    }
    /// The physics side classified a contact as an InstantTakedown (vertical, T-bone, head-on, ...):
    /// when `victim`'s crash is recorded, `aggressor` is credited with `kind` at once
    /// (DetectInstantTakedown), without the confirmation window.
    pub fn tag_instant_takedown(&mut self, victim: EntityId, aggressor: EntityId, kind: TakedownKind) {
        if victim == aggressor {
            return;
        }
        if self.instant_tags.len() == MAX_FEEDBACK {
            self.instant_tags.pop_front();
        }
        self.instant_tags.push_back((victim, aggressor, kind, self.tick));
    }
    /// TakedownManager::RaceCarData of a race car (revenge debts, chain and multiple counters).
    pub fn race_car_data(&self, id: EntityId) -> Option<&RaceCarData> {
        self.race_cars.get(&id).map(|r| &r.data)
    }
    /// A takedown armed on `aggressor` and not yet confirmed: its victim and type.
    pub fn pending_takedown(&self, aggressor: EntityId) -> Option<(EntityId, TakedownKind)> {
        self.race_cars.get(&aggressor)?.pending.map(|p| (p.victim, p.kind))
    }
    fn online(&self) -> bool {
        (self.mode as i32) >= GameMode::OnlineRace as i32
    }
    fn in_mode(&self) -> bool {
        self.mode != GameMode::None
    }
    /// IsRaceCarActive, RaceCarState::mbCrashing and mfSpeedMPH for a race car.
    fn race_car_state(&self, id: EntityId) -> (bool, bool, f32) {
        match self.entities.get(&id) {
            Some(s) => (true, s.crashing || self.crashed.contains(&id), s.forward_speed() / td::KF_MPH_TO_MPS),
            None => (false, self.crashed.contains(&id), 0.0),
        }
    }
    /// The enable test TakedownManager::Update applies before DetectTakedowns. The host has no
    /// engine-off state, so a present player car counts as running.
    fn takedown_detection_enabled(&self) -> bool {
        let disable = self.in_mode() && self.mode_flags & MODE_FLAG_DISABLE_ALL_TDS != 0;
        td::detection_enabled(self.entities.contains_key(&PLAYER), self.online(), true, disable)
    }
    /// UpdateTakedownTimes + ProcessQueuedTakedowns for one step.
    fn update_takedowns(&mut self, dt: f32) {
        let online = self.online();
        let mut ids = [None; RACE_CAR_SLOTS];
        for (slot, id) in ids.iter_mut().zip(self.race_cars.keys()) {
            *slot = Some(*id);
        }
        for id in ids.into_iter().flatten() {
            let (active, crashing, speed_mph) = self.race_car_state(id);
            let Some(r) = self.race_cars.get_mut(&id) else { continue };
            r.data.update_times(dt, active, crashing);
            let confirmed = match td::tick_pending(&mut r.data, dt, online, td::AggressorView { active, crashing, speed_mph }) {
                td::ConfirmOutcome::Confirm => r.pending.take(),
                td::ConfirmOutcome::Discard => {
                    r.pending = None;
                    None
                }
                td::ConfirmOutcome::Idle | td::ConfirmOutcome::Wait => None,
            };
            if let Some(p) = confirmed {
                self.dispatch_takedown(id, p.victim, p.kind, p.credit, false);
            }
        }
    }
    /// DetectInstantTakedown. True when the physics-classified takedown committed.
    fn instant_takedown(&mut self, victim: EntityId, cause: CrashCause, attribution: Option<TakedownCredit>) -> bool {
        let oldest = self.tick.saturating_sub(INSTANT_TAG_TICKS);
        let tag = self.instant_tags.iter().rev().find(|t| t.0 == victim && t.3 >= oldest && t.3 <= self.tick).copied();
        self.instant_tags.retain(|t| t.0 != victim);
        let Some((_, aggressor, kind, _)) = tag else { return false };
        let (Some(v), true) = (self.race_cars.get(&victim), self.race_cars.contains_key(&aggressor)) else { return false };
        let (active, crashing, _) = self.race_car_state(aggressor);
        let Some(kind) = td::resolve_instant(Some(kind), self.online(), v.data.since_taken_down, active, crashing) else {
            return false;
        };
        let credit = TakedownCredit {
            attacker: aggressor.word(),
            victim: victim.word(),
            tick: self.tick,
            cause,
            impulse: attribution.map_or(0.0, |c| c.impulse),
            chain_depth: 0,
            dispatch: None,
        };
        self.dispatch_takedown(aggressor, victim, kind, credit, true);
        if let Some(a) = self.race_cars.get_mut(&aggressor) {
            a.data.waiting = false;
            a.data.since_victim_crashed = 0.0;
            a.pending = None;
        }
        true
    }
    /// DetectStandardTakedown: arm the attributed aggressor; ProcessQueuedTakedowns confirms it.
    fn arm_standard_takedown(&mut self, victim: EntityId, cause: CrashCause, credit: TakedownCredit) {
        let aggressor = EntityId::from_word(credit.attacker);
        let (Some(v_slot), Some(a_slot)) = (self.race_cars.get(&victim).map(|r| r.slot), self.race_cars.get(&aggressor).map(|r| r.slot)) else {
            // a race car without a slot: reported at once, untyped
            self.emit_takedown(credit);
            return;
        };
        let (victim_active, _, _) = self.race_car_state(victim);
        let (active, crashing, _) = self.race_car_state(aggressor);
        if td::standard_aggressor(victim_active, Some(a_slot as i8), active, crashing).is_none() {
            return;
        }
        let crasher = match cause {
            CrashCause::Vehicle(other) if self.roles.get(&EntityId::from_word(other)) == Some(&VehicleRole::Traffic) => {
                td::Crasher::Traffic { class: self.traffic_classes.get(&EntityId::from_word(other)).copied() }
            }
            _ => td::Crasher::Other,
        };
        let revenge_allowed = self.in_mode() && self.mode_flags & MODE_FLAG_ALLOW_REVENGE_TAKEDOWNS != 0;
        let Some(r) = self.race_cars.get_mut(&aggressor) else { return };
        let kind = td::classify_standard(&mut r.data, v_slot, revenge_allowed, crasher);
        r.data.arm_pending();
        r.pending = Some(PendingTakedown { victim, kind, credit });
    }
    /// ProcessTakedownEvent, then the takedown event (and, in free burn, the rival shutdown).
    fn dispatch_takedown(&mut self, aggressor: EntityId, victim: EntityId, kind: TakedownKind, credit: TakedownCredit, instant: bool) {
        let (Some(a), Some(v)) = (self.race_cars.get(&aggressor).copied(), self.race_cars.get(&victim).copied()) else { return };
        let (mut ad, mut vd) = (a.data, v.data);
        let in_mode = self.in_mode();
        let out = td::process_takedown(
            &mut ad,
            &mut vd,
            td::DispatchInput {
                kind,
                aggressor_slot: a.slot,
                victim_slot: v.slot,
                aggressor_is_player: aggressor == PLAYER,
                victim_is_player: victim == PLAYER,
                online: self.online(),
                in_game_mode: in_mode,
                mode_enforces_soft_takedowns: in_mode && self.mode_flags & MODE_FLAG_ENFORCE_SOFT_TAKEDOWNS != 0,
            },
        );
        if let Some(r) = self.race_cars.get_mut(&aggressor) {
            r.data = ad;
        }
        if let Some(r) = self.race_cars.get_mut(&victim) {
            r.data = vd;
        }
        self.emit_takedown(TakedownCredit {
            tick: self.tick,
            dispatch: Some(TakedownDispatch {
                kind: out.kind,
                chain_count: out.chain_count,
                multiple_count: out.multiple_count,
                takedown_camera: out.start_takedown_camera,
                shutdown: out.free_burn_shutdown,
                instant,
            }),
            ..credit
        });
        if out.free_burn_shutdown {
            self.emit(Event::RivalShutdown { attacker: aggressor, victim });
        }
    }
    fn emit_takedown(&mut self, credit: TakedownCredit) {
        let traffic = match credit.cause {
            CrashCause::Vehicle(other) => self.roles.get(&EntityId::from_word(other)) == Some(&VehicleRole::Traffic),
            _ => false,
        };
        self.emit(if traffic { Event::TrafficTakedown(credit) } else { Event::Takedown(credit) });
    }
    pub fn reset_vehicle(&mut self, id: EntityId) {
        self.tracker.reset_vehicle(id.word());
        self.near_misses.retire(id);
        if id == PLAYER {
            self.near_misses = NearMissManager::default();
            self.boost_actions.clear();
            self.tailgate_seconds = 0.0;
            self.tailgate_distance = 0.0;
            self.oncoming_distance = 0.0;
            self.air_seconds = 0.0;
            self.oncoming_detector = oncoming::OncomingDetector::default();
            self.oncoming_active = false;
            self.driving_boost_state = DrivingBoostState::default();
        }
        self.crashed.remove(&id);
        self.wrecked.remove(&id);
        self.awarded.remove(&id);
        for entry in &mut self.slams {
            if entry.is_some_and(|(a, b, _)| a == id.word() || b == id.word()) {
                *entry = None;
            }
        }
    }
    /// Without actual masses this only publishes collision evidence. Attribution
    /// must use record_collision_with_masses, never guessed vehicle masses.
    pub fn record_collision(&mut self, result: CollisionResult) {
        if result.tick != self.tick
            || !result.impulse.is_finite()
            || result.impulse <= 0.0
            || !result.impact_speed.is_finite()
            || result.impact_speed <= 0.0
            || !result.normal.is_finite()
            || !result.point.is_finite()
        {
            return;
        }
        self.emit(Event::VehicleCollision(result));
    }
    pub fn record_collision_with_masses(&mut self, result: CollisionResult, masses: [f32; 2]) {
        if result.tick != self.tick
            || !masses[0].is_finite()
            || masses[0] <= 0.0
            || !result.impulse.is_finite()
            || result.impulse <= 0.0
            || !result.impact_speed.is_finite()
            || result.impact_speed <= 0.0
            || !result.normal.is_finite()
            || !result.point.is_finite()
        {
            return;
        }
        self.record_collision(result);
        let delta_a = (result.impulse / masses[0]).min(result.impact_speed);
        let delta_b = if masses[1].is_finite() && masses[1] > 0.0 {
            (result.impulse / masses[1]).min(result.impact_speed)
        } else {
            0.0
        };
        if delta_a.max(delta_b) >= 10.0 {
            self.emit(Event::HeavyCollision(result));
        }
        let Some(b) = result.b else {
            return;
        };
        self.tracker.set_online(self.online());
        for (attacker, victim, direction, delta, velocity) in [
            (
                result.a,
                b,
                -result.normal,
                delta_b,
                result.pre_velocities[0],
            ),
            (
                b,
                result.a,
                result.normal,
                delta_a,
                result.pre_velocities[1],
            ),
        ] {
            // Attribution is the console's last-contacted write (HandleRaceCarRaceCarContact), which has no
            // speed gate. The Slam event is presentation only: it keeps its impulse floors, which were
            // attribution floors before, and does not set an attacker. The slam verdict and its
            // AddSlam belong to the host's ladder (record_slam), which World does not run.
            let touched = self.tracker.record_contact(ContactEvidence {
                attacker,
                victim,
                tick: result.tick,
                impulse: result.impulse,
                closing_speed: result.impact_speed,
                delta_speed: delta,
                direction,
                attacker_velocity: velocity,
            });
            if touched && result.impulse >= 1500. && delta >= 1.5 && result.impact_speed >= 3. {
                let recent = self.slams.iter().flatten().any(|&(a, b, t)| {
                    a == attacker && b == victim && result.tick.saturating_sub(t) < 30
                });
                if !recent {
                    self.slams[self.next_slam] = Some((attacker, victim, result.tick));
                    self.next_slam = (self.next_slam + 1) % self.slams.len();
                    self.emit(Event::Slam {
                        attacker: EntityId::from_word(attacker),
                        victim: EntityId::from_word(victim),
                        impulse: result.impulse,
                    });
                }
            }
        }
    }
    /// A shunt applied to `victim` (ApplyShunt: AddShunt, then AddSlam for 0.2 s). The victim keeps the
    /// attacker as its last attacker while the effect lives, at any strength, and the tracker's own gates
    /// (a live shunt above 1 s, a live slam under 0.5 s old) decide whether it is overwritten.
    /// `IsBeingAttacked` @0x8236F120 then credits `attacker` to a later wall, traffic or off-road crash.
    pub fn record_shunt(&mut self, attacker: EntityId, victim: EntityId, direction: Vec3, speed_change: f32, attacker_velocity: Vec3) {
        self.tracker.set_online(self.online());
        self.tracker.record_attack(ContactEvidence {
            attacker: attacker.word(),
            victim: victim.word(),
            tick: self.tick,
            impulse: speed_change,
            closing_speed: speed_change,
            delta_speed: speed_change,
            direction,
            attacker_velocity,
        });
    }
    pub fn record_crash(
        &mut self,
        id: EntityId,
        cause: CrashCause,
        direction: Vec3,
    ) -> Option<TakedownCredit> {
        if !self.roles.contains_key(&id) || !self.crashed.insert(id) {
            return None;
        }
        let credit = self.tracker.record_crash(CrashEvidence {
            victim: id.word(),
            tick: self.tick,
            cause,
            direction,
        });
        self.emit(Event::VehicleCrash {
            entity: id,
            cause,
            direction,
        });
        // DetectTakedowns: the crashed car is the victim, and a takedown it had armed as an
        // aggressor is dropped.
        if let Some(r) = self.race_cars.get_mut(&id) {
            r.data.on_victim_crashed();
            r.pending = None;
        }
        if !self.race_cars.contains_key(&id) {
            // traffic is never a takedown victim; a race car without a slot keeps the untyped report
            if let (Some(c), Some(VehicleRole::Player | VehicleRole::Opponent)) = (credit, self.roles.get(&id)) {
                self.emit_takedown(c);
            }
            return credit;
        }
        // online only the local player's own crash is a candidate (the rest arrive over the network)
        if !self.takedown_detection_enabled() || !td::crash_is_candidate(self.online(), id == PLAYER) {
            self.instant_tags.retain(|t| t.0 != id);
            return credit;
        }
        if !self.instant_takedown(id, cause, credit) {
            if let Some(c) = credit {
                self.arm_standard_takedown(id, cause, c);
            }
        }
        credit
    }
    pub fn mark_wrecked(&mut self, id: EntityId) {
        if self.roles.contains_key(&id) && self.wrecked.insert(id) {
            // A wreck cannot become a new aggressor. Normal integration records
            // its causal crash first; standalone wrecking still closes the life.
            if self.crashed.insert(id) {
                self.tracker.record_crash(CrashEvidence {
                    victim: id.word(),
                    tick: self.tick,
                    cause: CrashCause::Direct(id.word()),
                    direction: Vec3::ZERO,
                });
            }
            self.emit(Event::VehicleWrecked { entity: id });
        }
    }
    pub fn stats(&self) -> &GameplayStats {
        &self.stats
    }
    /// Source callbacks are consumed once independently of the presentation event queue.
    pub fn drain_boost_actions(&mut self) -> std::vec::Drain<'_, BoostAction> {
        self.boost_actions.drain(..)
    }
    pub fn apply_boost_actions(&mut self, meter: &mut BoostMeter) -> f32 {
        if let Some(player) = self.entities.get(&PLAYER) {
            meter.set_gameplay_context(
                player.forward_speed(),
                player.crashing || self.crashed.contains(&PLAYER),
            );
        }
        self.boost_actions
            .drain(..)
            .map(|action| match action {
                BoostAction::NearMiss(NearMissType::Traffic | NearMissType::RaceCar) => {
                    meter.award(BoostReward::NearMiss)
                }
                BoostAction::NearMiss(_) => meter.award(BoostReward::CrashEscape),
                BoostAction::TrafficCheck => meter.award(BoostReward::TrafficCheck),
                BoostAction::Takedown => meter.award(BoostReward::Takedown),
                BoostAction::TakenDown => meter.on_taken_down(),
                BoostAction::Slam => meter.award(BoostReward::Slam),
                BoostAction::Slammed => meter.on_slammed(),
                BoostAction::Stunt(stunt) => meter.award_stunt(stunt),
                // a smash pays through OnPropHit (Danger banks it, Aggression adds it, Stunt has no body)
                BoostAction::StuntElement(vehicle_sim::boost_meter::StuntElement::Smash) => meter.on_prop_hit(),
                BoostAction::StuntElement(element) => meter.on_stunt_completion(element),
                BoostAction::Wrecked => {
                    let before = meter.amount();
                    meter.on_wrecked(matches!(
                        self.mode,
                        GameMode::OnlineRace
                            | GameMode::OnlineRoadRage
                            | GameMode::OnlineFugitive
                            | GameMode::OnlineBurningHomeRun
                            | GameMode::OnlineFreeBurn
                            | GameMode::OnlineFreeBurnLobby
                            | GameMode::OnlineShowtime
                    ));
                    meter.amount() - before
                }
            })
            .sum()
    }
    pub fn start_mode(&mut self, mode: GameMode, meter: &mut BoostMeter) {
        self.mode = mode;
        self.boost_actions.clear();
        self.near_misses = NearMissManager::default();
        self.tailgate_seconds = 0.0;
        self.tailgate_distance = 0.0;
        self.oncoming_detector = oncoming::OncomingDetector::default();
        self.oncoming_active = false;
        self.oncoming_distance = 0.0;
        self.air_seconds = 0.0;
        self.driving_boost_state = DrivingBoostState::default();
        self.gameplay_updated_tick = None;
        self.stunt_record_tick = None;
        self.checked_this_tick = [None; 8];
        meter.on_mode_start(mode as i32 as u32, false);
    }
    pub fn mode(&self) -> GameMode {
        self.mode
    }
    /// Run after all current-tick snapshots and collision evidence. Source proximity gates:
    /// speed strictly >30mph, traffic transform-origin distance <=5m, other race cars <=10m
    /// (TrafficEntityModule::ProcessNearbyTrafficSceneQueryResults, BrnTrafficEntityModule.cpp
    /// KF_NEAR_MISS_MIN_PLAYER_SPEED_MPH / _MAX_TRAFFIC_DISTANCE / _MAX_RACE_CAR_DISTANCE).
    pub fn update_gameplay(&mut self, dt: f32) {
        if !dt.is_finite() || dt < 0.0 || self.gameplay_updated_tick == Some(self.tick) {
            return;
        }
        self.gameplay_updated_tick = Some(self.tick);
        let Some(player) = self.entities.get(&PLAYER).copied() else {
            return;
        };
        let mut traffic = [EntityId::INVALID; 4];
        let mut race = [EntityId::INVALID; 4];
        let mut traffic_count = 0;
        let mut race_count = 0;
        if player.forward_speed() > 30.0 * 0.44704 {
            for (&id, state) in &self.entities {
                if id == PLAYER || id.part() != 0 {
                    continue;
                }
                let distance = state.position.distance(player.position);
                if self.roles.get(&id) == Some(&VehicleRole::Traffic) && distance <= 5.0 {
                    if traffic_count < 4 {
                        traffic[traffic_count] = id;
                        traffic_count += 1;
                    }
                }
                if self.roles.get(&id) == Some(&VehicleRole::Opponent) && distance <= 10.0 {
                    if race_count < 4 {
                        race[race_count] = id;
                        race_count += 1;
                    }
                }
                if state.crashing && id.owner() == 1 {
                    self.near_misses.crash(id);
                }
            }
        }
        if self.tailgating_target().is_some() {
            self.tailgate_seconds += dt;
        } else {
            self.tailgate_seconds = 0.0;
        }
        if self.tailgating() {
            let before = self.tailgate_distance;
            self.tailgate_distance += player.forward_speed() * dt;
            if before <= 10.0 && self.tailgate_distance > 10.0 {
                self.notify(Notification::Tailgating);
            }
        } else {
            self.tailgate_distance = 0.0;
        }
        if self.driving_boost_state.in_air {
            let before = self.air_seconds;
            self.air_seconds += dt;
            if before <= 0.25 && self.air_seconds > 0.25 {
                self.notify(Notification::InAir);
            }
        } else {
            self.air_seconds = 0.0;
        }
        let crashing = player.crashing || self.crashed.contains(&PLAYER);
        let events =
            self.near_misses
                .update(dt, &traffic[..traffic_count], &race[..race_count], crashing);
        for event in events.into_iter().flatten() {
            self.emit(event);
        }
    }
    /// Source traffic-crash input explicitly uses the producer's volume entity index,
    /// preserving the retail fine-queue field choice instead of substituting a crash entity id.
    pub fn record_nearby_traffic_crash(&mut self, volume_entity_index: u16) {
        self.near_misses
            .crash(EntityId::new(2, volume_entity_index, 0));
    }
    pub fn record_stunt(&mut self, stunt: CompletedStunt) {
        self.emit(Event::CompletedStunt(stunt));
    }
    pub fn update_oncoming(&mut self, dt: f32, material: Option<u16>) -> bool {
        if let Some(player) = self.entities.get(&PLAYER) {
            let direction = player.rotation * Vec3::Z;
            self.oncoming_active = self.oncoming_detector.update(
                dt,
                material,
                direction.z.atan2(direction.x),
                player.forward_speed(),
                player.crashing || self.crashed.contains(&PLAYER),
            );
        }
        if self.oncoming_active {
            let before = self.oncoming_distance;
            self.oncoming_distance += self
                .entities
                .get(&PLAYER)
                .map_or(0.0, |p| p.forward_speed())
                * dt;
            if before <= 50.0 && self.oncoming_distance > 50.0 {
                self.notify(Notification::Oncoming);
            }
        } else {
            self.oncoming_distance = 0.0;
        }
        self.oncoming_active
    }
    pub fn oncoming(&self) -> bool {
        self.oncoming_active
    }
    pub fn tailgating(&self) -> bool {
        self.tailgate_seconds > 1.0
    }
    pub fn set_driving_boost_state(
        &mut self,
        in_air: bool,
        drifting: bool,
        spinning: bool,
        oncoming: bool,
        tailgating: bool,
    ) {
        let next = DrivingBoostState {
            in_air,
            drifting,
            spinning,
            oncoming,
            tailgating,
        };
        if next == self.driving_boost_state {
            return;
        }
        let previous = self.driving_boost_state;
        self.driving_boost_state = next;
        for (now, before, notice) in [
            (drifting, previous.drifting, Notification::Drifting),
            (spinning, previous.spinning, Notification::AirSpinning),
        ] {
            if now && !before {
                self.notify(notice);
            }
        }
        self.emit(Event::DrivingBoostStateChanged(next));
    }
    /// `RaceCarEntityModule::IsPlayerCarTailgatingOtherRaceCars` (BrnRaceCarEntityModule_NearMissTailgate.cpp):
    /// the five-term predicate only. The source has no crash exclusion: a crashing player keeps
    /// the tailgate timer running (UpdateTailgateTimer @BrnRaceCarEntityModule.cpp:194), and
    /// BoostMeter::add already withholds the earning while crashing.
    pub fn tailgating_target(&self) -> Option<EntityId> {
        let player = *self.entities.get(&PLAYER)?;
        self.entities.iter().find_map(|(&id, &state)| {
            (self.roles.get(&id) == Some(&VehicleRole::Opponent)
                && !self.wrecked.contains(&id)
                && gameplay::is_tailgating(player, state))
            .then_some(id)
        })
    }
    pub fn latest_notification(&self) -> Option<&HudNotification> {
        self.notifications.back()
    }
    pub fn drain_notifications(
        &mut self,
    ) -> std::collections::vec_deque::Drain<'_, HudNotification> {
        self.notifications.drain(..)
    }
    pub fn drain_haptics(&mut self) -> std::collections::vec_deque::Drain<'_, HapticFeedback> {
        self.haptics.drain(..)
    }
    fn notify(&mut self, kind: Notification) {
        self.notify_with(kind, None);
    }
    fn notify_with(&mut self, kind: Notification, takedown: Option<TakedownDispatch>) {
        if self.notifications.len() == MAX_FEEDBACK {
            self.notifications.pop_front();
        }
        self.notifications.push_back(HudNotification {
            tick: self.tick,
            kind,
            takedown,
        });
    }
    fn push_haptic(&mut self, intensity: f32, seconds: f32) {
        if self.haptics.len() == MAX_FEEDBACK {
            self.haptics.pop_front();
        }
        self.haptics.push_back(HapticFeedback {
            tick: self.tick,
            intensity,
            seconds,
        });
    }
    /// Read-only fanout for camera/audio/VFX without cloning the event queue.
    pub fn events(&self) -> &[TickEvent] {
        &self.events
    }
    pub fn clear_events(&mut self) {
        self.events.clear();
    }
    pub fn drain_events(&mut self) -> std::vec::Drain<'_, TickEvent> {
        self.events.drain(..)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn exact_entity_words_and_part_mask_match_console() {
        let mut id = EntityId::new(2, 0x1234, 0x155);
        assert_eq!(id.word(), 0x0248d155);
        assert_eq!((id.owner(), id.index(), id.part()), (2, 0x1234, 0x155));
        let other = EntityId::new(2, 0x1234, 0x3ff);
        assert!(id.same_entity(other));
        id.set_owner(12);
        id.set_index(0x3fff);
        id.set_part(0x3ff);
        assert_eq!(id.word(), 0x0cffffff);
        assert!(!EntityId::INVALID.valid());
        assert!(EntityId::new(33, 0, 0).valid());
    }
    #[test]
    #[should_panic]
    fn setter_does_not_widen_source_owner_bound() {
        EntityId::new(33, 0, 0).set_owner(33);
    }
    #[test]
    fn events_preserve_all_tick_edges_and_drain_exactly_once() {
        let mut w = World::default();
        w.next_tick();
        w.emit(Event::CarReset { entity: PLAYER });
        w.next_tick();
        w.emit(Event::PlayerCheckedTraffic {
            traffic_global_index: 77,
        });
        let events: Vec<_> = w.drain_events().collect();
        assert_eq!(
            events.iter().map(|e| e.tick).collect::<Vec<_>>(),
            vec![1, 2]
        );
        assert_eq!(events[1].event.game_event_id(), Some(73));
        assert_eq!(events[0].event.game_event_id(), None);
        assert_eq!(w.drain_events().count(), 0);
    }
    #[test]
    fn parts_and_entity_owners_do_not_alias_snapshots() {
        let mut w = World::default();
        let state = EntityState {
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
            velocity: Vec3::ZERO,
            crashing: false,
        };
        let traffic = EntityId::new(2, 0, 0);
        let part = EntityId::new(1, 0, 1);
        for id in [PLAYER, traffic, part] {
            w.observe(id, state);
        }
        w.observe(
            PLAYER,
            EntityState {
                position: Vec3::Z,
                ..state
            },
        );
        assert_eq!(w.entity_count(), 3);
        assert_eq!(w.get(traffic).unwrap().position, Vec3::ZERO);
        w.remove(part);
        assert!(w.get(part).is_none());
        assert!(w.get(PLAYER).is_some());
    }
}

#[cfg(test)]
mod collision_tests {
    use super::*;
    use vehicle_sim::boost_meter::BoostMeterParams;
    use vehicle_sim::collision_result::CollisionCategory;
    fn opponent() -> EntityId {
        EntityId::new(EntityType::RaceCar as u8, 1, 0)
    }
    fn opponent2() -> EntityId {
        EntityId::new(EntityType::RaceCar as u8, 2, 0)
    }
    fn traffic() -> EntityId {
        EntityId::new(EntityType::TrafficVehicle as u8, 1, 0)
    }
    fn moving(speed: f32) -> EntityState {
        EntityState {
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
            velocity: Vec3::Z * speed,
            crashing: false,
        }
    }
    /// The player drives at 30 m/s (67 mph, above KF_MIN_TAKEDOWN_SPEED); both rivals are present.
    fn setup() -> World {
        let mut w = World::default();
        w.register_vehicle(PLAYER, VehicleRole::Player);
        w.register_vehicle(opponent(), VehicleRole::Opponent);
        w.register_vehicle(opponent2(), VehicleRole::Opponent);
        w.register_vehicle(traffic(), VehicleRole::Traffic);
        w.observe(PLAYER, moving(30.0));
        w.observe(opponent(), moving(30.0));
        w.observe(opponent2(), moving(30.0));
        w.next_tick();
        w
    }
    fn contact(a: EntityId, b: EntityId) -> CollisionResult {
        CollisionResult::new(
            a.word(),
            Some(b.word()),
            1,
            Vec3::ZERO,
            Vec3::NEG_X,
            [Vec3::X * 20.0, Vec3::ZERO],
            12000.0,
            CollisionCategory::Vehicle,
        )
    }
    /// A directed attack of `a` on `b` at the world's current tick.
    fn hit(w: &mut World, a: EntityId, b: EntityId) {
        let mut r = contact(a, b);
        r.tick = w.tick();
        w.record_collision_with_masses(r, [1500.0; 2]);
    }
    /// Past KF_TAKEDOWN_CONFIRMATION_TIME (0.1 s offline).
    fn confirm(w: &mut World) {
        for _ in 0..7 {
            w.next_tick();
        }
    }
    fn takedowns(w: &World) -> Vec<TakedownCredit> {
        w.events()
            .iter()
            .filter_map(|e| match e.event {
                Event::Takedown(c) | Event::TrafficTakedown(c) => Some(c),
                _ => None,
            })
            .collect()
    }
    fn start(w: &mut World, mode: GameMode, flags: u64) {
        let mut meter = BoostMeter::new(BoostMeterParams::default(), 20, 0);
        w.start_mode(mode, &mut meter);
        w.set_mode_flags(flags);
    }
    #[test]
    fn rewards_follow_confirmation_and_same_wreck_never_rewards_twice() {
        let mut w = setup();
        w.record_collision_with_masses(contact(PLAYER, opponent()), [1500.0; 2]);
        assert_eq!(
            w.record_crash(opponent(), CrashCause::World, Vec3::X)
                .unwrap()
                .attacker,
            PLAYER.word()
        );
        // armed on the aggressor, not yet confirmed (ProcessQueuedTakedowns)
        assert_eq!(w.stats().takedowns, 0);
        assert_eq!(w.pending_takedown(PLAYER), Some((opponent(), TakedownKind::Standard)));
        confirm(&mut w);
        assert_eq!(w.pending_takedown(PLAYER), None);
        assert_eq!(w.stats().takedowns, 1);
        assert_eq!(w.stats().score, 1000);
        assert!(w.drain_boost_actions().any(|a| a == BoostAction::Takedown));
        assert_eq!(w.drain_boost_actions().count(), 0);
        assert!(w
            .record_crash(opponent(), CrashCause::World, Vec3::X)
            .is_none());
        w.mark_wrecked(opponent());
        w.mark_wrecked(opponent());
        assert_eq!(w.stats().wrecks, 1);
        assert_eq!(w.stats().takedowns, 1);
        let d = takedowns(&w)[0].dispatch.unwrap();
        assert_eq!((d.kind, d.chain_count, d.multiple_count, d.instant), (TakedownKind::Standard, 1, 1, false));
        assert!(d.takedown_camera);
    }
    #[test]
    fn pushed_opponent_into_traffic_awards_typed_traffic_takedown() {
        for (class, kind) in [
            (None, TakedownKind::IntoCar),
            (Some(TrafficClass::Van), TakedownKind::IntoVan),
            (Some(TrafficClass::Bus), TakedownKind::IntoBus),
            (Some(TrafficClass::BigRig), TakedownKind::IntoCar),
        ] {
            let mut w = setup();
            if let Some(class) = class {
                w.set_traffic_class(traffic(), class);
            }
            w.record_collision_with_masses(contact(PLAYER, opponent()), [1500.0; 2]);
            w.record_crash(opponent(), CrashCause::Vehicle(traffic().word()), Vec3::X);
            confirm(&mut w);
            assert_eq!(w.stats().traffic_takedowns, 1);
            let note = w.latest_notification().unwrap();
            assert_eq!(note.kind, Notification::TrafficTakedown);
            assert_eq!(note.takedown.unwrap().kind, kind);
        }
    }
    #[test]
    fn slow_or_crashing_aggressor_discards_the_armed_takedown() {
        // offline the aggressor must still be faster than 50 mph when the window closes
        let mut w = setup();
        w.observe(PLAYER, moving(20.0));
        w.record_collision_with_masses(contact(PLAYER, opponent()), [1500.0; 2]);
        w.record_crash(opponent(), CrashCause::World, Vec3::X);
        assert!(w.pending_takedown(PLAYER).is_some());
        confirm(&mut w);
        assert!(w.pending_takedown(PLAYER).is_none());
        assert_eq!(w.stats().takedowns, 0);
        assert!(takedowns(&w).is_empty());
        // an aggressor that crashes inside the window loses it
        let mut w = setup();
        w.record_collision_with_masses(contact(PLAYER, opponent()), [1500.0; 2]);
        w.record_crash(opponent(), CrashCause::World, Vec3::X);
        w.record_crash(PLAYER, CrashCause::World, Vec3::X);
        confirm(&mut w);
        assert_eq!(w.stats().takedowns, 0);
    }
    #[test]
    fn instant_takedown_skips_the_window_and_the_speed_gate() {
        let mut w = setup();
        w.observe(PLAYER, moving(5.0));
        w.tag_instant_takedown(opponent(), PLAYER, TakedownKind::TBone);
        w.record_crash(opponent(), CrashCause::Direct(PLAYER.word()), Vec3::X);
        assert_eq!(w.stats().takedowns, 1);
        let d = takedowns(&w)[0].dispatch.unwrap();
        assert_eq!((d.kind, d.instant), (TakedownKind::TBone, true));
        // a tag left too long goes stale
        let mut w = setup();
        w.tag_instant_takedown(opponent(), PLAYER, TakedownKind::Vertical);
        for _ in 0..=INSTANT_TAG_TICKS {
            w.next_tick();
        }
        w.record_crash(opponent(), CrashCause::World, Vec3::X);
        assert_eq!(w.stats().takedowns, 0);
        // a crashing aggressor declines the instant path (and there is no attribution to fall back on)
        let mut w = setup();
        w.observe(PLAYER, EntityState { crashing: true, ..moving(30.0) });
        w.tag_instant_takedown(opponent(), PLAYER, TakedownKind::Vertical);
        w.record_crash(opponent(), CrashCause::World, Vec3::X);
        confirm(&mut w);
        assert_eq!(w.stats().takedowns, 0);
    }
    #[test]
    fn free_burn_takedown_shuts_the_rival_down_and_a_mode_scores_doubles() {
        let mut w = setup();
        w.tag_instant_takedown(opponent(), PLAYER, TakedownKind::TBone);
        w.record_crash(opponent(), CrashCause::World, Vec3::X);
        assert!(w.events().iter().any(|e| e.event == Event::RivalShutdown { attacker: PLAYER, victim: opponent() }));
        assert!(takedowns(&w)[0].dispatch.unwrap().shutdown);
        // inside a mode there is no shutdown, and a second takedown inside the 1 s multiple window is DOUBLE
        let mut w = setup();
        start(&mut w, GameMode::RoadRage, 0);
        for victim in [opponent(), opponent2()] {
            w.tag_instant_takedown(victim, PLAYER, TakedownKind::TBone);
            w.record_crash(victim, CrashCause::World, Vec3::X);
            w.next_tick();
        }
        let kinds: Vec<_> = takedowns(&w).iter().map(|c| c.dispatch.unwrap().kind).collect();
        assert_eq!(kinds, [TakedownKind::TBone, TakedownKind::Double]);
        assert!(!w.events().iter().any(|e| matches!(e.event, Event::RivalShutdown { .. })));
        assert_eq!(w.race_car_data(PLAYER).unwrap().chain, 2);
    }
    #[test]
    fn revenge_needs_an_owed_takedown_and_a_mode_that_allows_it() {
        for (flags, expected) in [(MODE_FLAG_ALLOW_REVENGE_TAKEDOWNS, TakedownKind::Revenge), (0, TakedownKind::Standard)] {
            let mut w = setup();
            start(&mut w, GameMode::RoadRage, flags);
            // the rival takes the player down: the player is now owed a revenge on it
            w.tag_instant_takedown(PLAYER, opponent(), TakedownKind::TBone);
            w.record_crash(PLAYER, CrashCause::World, Vec3::X);
            assert!(w.race_car_data(PLAYER).unwrap().revenge[1]);
            w.reset_vehicle(PLAYER);
            for _ in 0..90 {
                w.next_tick(); // past the multiple window
            }
            hit(&mut w, PLAYER, opponent());
            w.record_crash(opponent(), CrashCause::World, Vec3::X);
            confirm(&mut w);
            let last = takedowns(&w).last().unwrap().dispatch.unwrap();
            assert_eq!(last.kind, expected);
            assert_eq!(w.race_car_data(PLAYER).unwrap().revenge[1], flags == 0);
        }
    }
    #[test]
    fn disabled_takedowns_soft_mode_camera_and_removed_slots() {
        let mut w = setup();
        start(&mut w, GameMode::Race, MODE_FLAG_DISABLE_ALL_TDS);
        w.record_collision_with_masses(contact(PLAYER, opponent()), [1500.0; 2]);
        w.record_crash(opponent(), CrashCause::World, Vec3::X);
        confirm(&mut w);
        assert_eq!(w.stats().takedowns, 0);
        let mut w = setup();
        start(&mut w, GameMode::Race, MODE_FLAG_ENFORCE_SOFT_TAKEDOWNS);
        w.record_collision_with_masses(contact(PLAYER, opponent()), [1500.0; 2]);
        w.record_crash(opponent(), CrashCause::World, Vec3::X);
        confirm(&mut w);
        assert!(!takedowns(&w)[0].dispatch.unwrap().takedown_camera);
        // online, a rival's crash is not a local candidate
        let mut w = setup();
        start(&mut w, GameMode::OnlineRace, 0);
        w.record_collision_with_masses(contact(PLAYER, opponent()), [1500.0; 2]);
        w.record_crash(opponent(), CrashCause::World, Vec3::X);
        assert!(w.pending_takedown(PLAYER).is_none());
        // a rival that leaves mid-window takes the armed takedown with it
        let mut w = setup();
        w.record_collision_with_masses(contact(PLAYER, opponent()), [1500.0; 2]);
        w.record_crash(opponent(), CrashCause::World, Vec3::X);
        w.remove(opponent());
        confirm(&mut w);
        assert_eq!(w.stats().takedowns, 0);
        assert!(w.pending_takedown(PLAYER).is_none());
    }
    #[test]
    fn traffic_crash_and_traffic_as_attacker_never_award_player() {
        let mut w = setup();
        w.record_collision_with_masses(contact(PLAYER, traffic()), [1500.0; 2]);
        w.record_crash(traffic(), CrashCause::Direct(PLAYER.word()), Vec3::X);
        w.reset_vehicle(traffic());
        w.record_collision_with_masses(contact(traffic(), opponent()), [1500.0; 2]);
        w.record_crash(opponent(), CrashCause::Vehicle(traffic().word()), Vec3::X);
        confirm(&mut w);
        assert_eq!(w.stats().takedowns, 0);
    }
    #[test]
    fn observing_a_wreck_does_not_revive_it_but_reset_does() {
        let mut w = setup();
        w.record_collision_with_masses(contact(PLAYER, opponent()), [1500.0; 2]);
        w.record_crash(opponent(), CrashCause::World, Vec3::X);
        w.observe(opponent(), moving(0.0));
        hit(&mut w, PLAYER, opponent());
        assert!(w
            .record_crash(opponent(), CrashCause::World, Vec3::X)
            .is_none());
        confirm(&mut w);
        w.reset_vehicle(opponent());
        hit(&mut w, PLAYER, opponent());
        assert!(w
            .record_crash(opponent(), CrashCause::World, Vec3::X)
            .is_some());
        confirm(&mut w);
        assert_eq!(w.stats().takedowns, 2);
    }
    #[test]
    fn missing_mass_is_no_evidence_and_a_slow_touch_is_the_console_contact() {
        let mut w = setup();
        // Without masses the evidence is not published, so nothing is attributed.
        w.record_collision(contact(PLAYER, opponent()));
        assert!(w
            .record_crash(opponent(), CrashCause::World, Vec3::X)
            .is_none());
        w.reset_vehicle(opponent());
        // HandleRaceCarRaceCarContact records the last contacted car with no speed gate, so a 1 m/s
        // touch is the player's. The pipeline still needs the aggressor above 50 mph at confirmation.
        let mut r = contact(PLAYER, opponent());
        r.impact_speed = 1.0;
        w.record_collision_with_masses(r, [1500.0; 2]);
        assert_eq!(
            w.record_crash(opponent(), CrashCause::World, Vec3::X)
                .unwrap()
                .attacker,
            PLAYER.word()
        );
        confirm(&mut w);
        assert_eq!(w.stats().takedowns, 1);
        // A stopped aggressor is attributed but the offline confirmation discards it.
        let mut w = setup();
        w.observe(PLAYER, moving(0.0));
        w.record_collision_with_masses(contact(PLAYER, opponent()), [1500.0; 2]);
        assert!(w
            .record_crash(opponent(), CrashCause::World, Vec3::X)
            .is_some());
        confirm(&mut w);
        assert_eq!(w.stats().takedowns, 0);
    }
    #[test]
    fn capped_presentation_does_not_drop_core_rewards_and_feedback_is_bounded() {
        let mut w = setup();
        for _ in 0..1000 {
            w.record_collision(contact(PLAYER, traffic()));
        }
        assert_eq!(w.events().len(), MAX_EVENTS);
        assert_eq!(w.stats().collisions, 1000);
        w.record_collision_with_masses(contact(PLAYER, opponent()), [1500.0; 2]);
        w.record_crash(opponent(), CrashCause::World, Vec3::X);
        confirm(&mut w);
        assert_eq!(w.stats().takedowns, 1);
        assert!(w.drain_boost_actions().any(|a| a == BoostAction::Takedown));
        assert!(w.dropped_presentation_events > 0);
        assert_eq!(w.drain_haptics().count(), MAX_FEEDBACK);
        w.clear_events();
        assert!(w.events().is_empty());
    }
    #[test]
    fn retired_attacker_cannot_credit_a_new_life_or_transfer_old_history() {
        let mut w = setup();
        w.record_collision_with_masses(contact(PLAYER, opponent()), [1500.0; 2]);
        w.remove(PLAYER);
        w.register_vehicle(PLAYER, VehicleRole::Player);
        assert!(w
            .record_crash(opponent(), CrashCause::World, Vec3::X)
            .is_none());
    }
}

#[cfg(test)]
mod severity_tests {
    use super::*;
    use vehicle_sim::collision_result::CollisionCategory;
    #[test]
    fn heavy_severity_cannot_exceed_available_normal_closing_speed() {
        let mut w = World::default();
        w.register_vehicle(PLAYER, VehicleRole::Player);
        let r = CollisionResult::new(
            PLAYER.word(),
            None,
            0,
            Vec3::ZERO,
            Vec3::NEG_X,
            [Vec3::X, Vec3::ZERO],
            100000.0,
            CollisionCategory::World,
        );
        w.record_collision_with_masses(r, [1000.0, f32::INFINITY]);
        assert_eq!(w.stats().heavy_collisions, 0);
        assert_eq!(w.stats().collisions, 1);
    }
}

#[cfg(test)]
mod gameplay_world_tests {
    use super::*;
    fn state(position: Vec3) -> EntityState {
        EntityState {
            position,
            rotation: Quat::IDENTITY,
            velocity: Vec3::Z * 20.0,
            crashing: false,
        }
    }
    #[test]
    fn current_snapshot_exit_and_tick_dedup() {
        let mut w = World::default();
        let traffic = EntityId::new(2, 1, 0);
        w.observe(PLAYER, state(Vec3::ZERO));
        w.observe(traffic, state(Vec3::Z * 4.0));
        w.update_gameplay(0.016);
        w.next_tick();
        w.observe(traffic, state(Vec3::Z * 6.0));
        w.update_gameplay(0.016);
        w.update_gameplay(0.016);
        assert_eq!(w.stats().near_misses, 1);
        assert_eq!(
            w.drain_boost_actions()
                .filter(|a| matches!(a, BoostAction::NearMiss(_)))
                .count(),
            1
        );
        w.clear_events();
        assert_eq!(w.stats().near_misses, 1);
    }
    #[test]
    fn reset_does_not_turn_previous_proximity_into_new_reward() {
        let mut w = World::default();
        let traffic = EntityId::new(2, 1, 0);
        w.observe(PLAYER, state(Vec3::ZERO));
        w.observe(traffic, state(Vec3::Z * 4.0));
        w.update_gameplay(0.016);
        w.reset_vehicle(PLAYER);
        w.next_tick();
        w.observe(traffic, state(Vec3::Z * 6.0));
        w.update_gameplay(0.016);
        assert_eq!(w.stats().near_misses, 0);
    }
    #[test]
    fn tailgate_cone_source_speed_and_maturation() {
        let mut w = World::default();
        let rival = EntityId::new(1, 1, 0);
        w.observe(PLAYER, state(Vec3::ZERO));
        w.observe(rival, state(Vec3::Z * 8.0));
        assert_eq!(w.tailgating_target(), Some(rival));
        w.update_gameplay(1.0);
        assert!(!w.tailgating());
        w.next_tick();
        w.update_gameplay(0.01);
        assert!(w.tailgating());
        w.observe(rival, state(Vec3::X * 20.0));
        w.next_tick();
        w.update_gameplay(0.01);
        assert!(!w.tailgating());
    }
}

#[cfg(test)]
mod callback_tests {
    use super::*;
    use vehicle_sim::boost_meter::BoostMeterParams;
    #[test]
    fn typed_callback_units_and_duplicate_traffic_checks() {
        let mut w = World::default();
        let mut p = BoostMeterParams::default();
        p.traffic_check = 7.0;
        p.speed_for_min_earning = 20.0;
        p.speed_for_max_earning = 100.0;
        let mut meter = BoostMeter::new(p, 20, 0);
        meter.set_gameplay_context(0.0, false);
        for _ in 0..2 {
            w.emit(Event::PlayerCheckedTraffic {
                traffic_global_index: 1,
            });
        }
        assert_eq!(w.apply_boost_actions(&mut meter), 7.0);
        assert_eq!(w.apply_boost_actions(&mut meter), 0.0);
    }
    #[test]
    fn completion_mask_and_current_tick_stunt_dedup() {
        let mut w = World::default();
        let mut p = BoostMeterParams::default();
        p.clean_landing = 3.0;
        p.speed_for_min_earning = 20.0;
        p.speed_for_max_earning = 100.0;
        let mut meter = BoostMeter::new(p, 20, 0);
        let stunt = CompletedStunt {
            mask: 8,
            ..CompletedStunt::default()
        };
        w.record_stunt(stunt);
        w.record_stunt(stunt);
        assert_eq!(w.apply_boost_actions(&mut meter), 3.0);
        assert_eq!(
            w.latest_notification().unwrap().kind,
            Notification::CleanLanding
        );
        assert_eq!(w.drain_events().count(), 1);
        assert_eq!(w.apply_boost_actions(&mut meter), 0.0);
    }
}

#[cfg(test)]
mod mode_lifecycle_tests {
    use super::*;
    use vehicle_sim::boost_meter::BoostMeterParams;
    #[test]
    fn changing_mode_closes_driving_exposure_and_reopens_current_tick_callbacks() {
        let mut world = World::default();
        let player = EntityState {
            position: Vec3::ZERO,
            rotation: Quat::from_rotation_y(-std::f32::consts::FRAC_PI_2),
            velocity: Vec3::NEG_X * 20.0,
            crashing: false,
        };
        let rival = EntityId::new(1, 1, 0);
        world.observe(PLAYER, player);
        world.observe(
            rival,
            EntityState {
                position: Vec3::NEG_X * 8.0,
                ..player
            },
        );
        world.set_driving_boost_state(true, false, false, false, false);
        world.update_gameplay(1.1);
        world.update_oncoming(3.0, Some(2));
        assert!(world.tailgating());
        assert!(world.oncoming());
        world.record_stunt(CompletedStunt {
            mask: 8,
            ..CompletedStunt::default()
        });
        world.emit(Event::PlayerCheckedTraffic {
            traffic_global_index: 1,
        });
        let mut tuning = BoostMeterParams::default();
        tuning.clean_landing = 3.0;
        tuning.traffic_check = 7.0;
        tuning.speed_for_min_earning = 100.0;
        tuning.speed_for_max_earning = 150.0;
        let mut meter = BoostMeter::new(tuning, 20, 0);
        world.start_mode(GameMode::StuntAttack, &mut meter);
        assert!(!world.tailgating());
        assert!(!world.oncoming());
        assert_eq!(world.driving_boost_state, DrivingBoostState::default());
        assert_eq!(
            (
                world.tailgate_distance,
                world.oncoming_distance,
                world.air_seconds
            ),
            (0.0, 0.0, 0.0)
        );
        assert_eq!(world.apply_boost_actions(&mut meter), 0.0);
        world.record_stunt(CompletedStunt {
            mask: 8,
            ..CompletedStunt::default()
        });
        world.emit(Event::PlayerCheckedTraffic {
            traffic_global_index: 1,
        });
        assert_eq!(world.apply_boost_actions(&mut meter), 10.0);
        world.update_gameplay(0.1);
        assert_eq!(world.tailgate_seconds, 0.1);
        assert!(!world.tailgating());
        assert!(!world.update_oncoming(0.1, None));
    }
}

#[cfg(test)]
mod signed_gameplay_speed_tests {
    use super::*;
    use vehicle_sim::boost_meter::BoostMeterParams;
    #[test]
    fn reverse_and_lateral_motion_do_not_open_forward_risk_gates_or_double_rewards() {
        for velocity in [Vec3::NEG_Z * 60.0, Vec3::X * 60.0] {
            let mut world = World::default();
            let player = EntityState {
                position: Vec3::ZERO,
                rotation: Quat::IDENTITY,
                velocity,
                crashing: false,
            };
            let traffic = EntityId::new(2, 1, 0);
            let rival = EntityId::new(1, 1, 0);
            world.observe(PLAYER, player);
            world.observe(
                traffic,
                EntityState {
                    position: Vec3::Z * 4.0,
                    ..player
                },
            );
            world.observe(
                rival,
                EntityState {
                    position: Vec3::Z * 8.0,
                    ..player
                },
            );
            assert!(player.forward_speed() <= 0.0);
            assert!(world.tailgating_target().is_none());
            world.update_gameplay(0.1);
            world.next_tick();
            world.observe(
                traffic,
                EntityState {
                    position: Vec3::Z * 6.0,
                    ..player
                },
            );
            world.update_gameplay(0.1);
            assert_eq!(world.stats().near_misses, 0);
            assert!(!world.update_oncoming(0.1, Some(9)));
            let mut params = BoostMeterParams::default();
            params.traffic_check = 7.0;
            params.speed_for_min_earning = 20.0;
            params.speed_for_max_earning = 100.0;
            let mut meter = BoostMeter::new(params, 20, 0);
            world.emit(Event::PlayerCheckedTraffic {
                traffic_global_index: 1,
            });
            assert_eq!(world.apply_boost_actions(&mut meter), 7.0);
        }
    }
}
