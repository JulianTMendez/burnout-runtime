//! The manager's tick interface. The host fills a [`Frame`] from its simulators each fixed tick and
//! applies the returned [`Output`]: [`Request`]s change the simulation (teleports, opponents,
//! control locks), [`Notice`]s are presentation (HUD, audio, camera) and never feed back.
//!
//! Enums here are APPEND-ONLY: add variants at the end, never rename or reorder.
use bp_runtime::{EntityId, TickEvent};
use glam::{Quat, Vec3};

/// The player's buttons, already mapped by the host.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Controls {
    pub accelerate: f32,
    pub brake: f32,
    pub steer: f32,
    pub boost: bool,
    pub handbrake: bool,
    /// The event-start gesture (retail: accelerate + brake held while stopped at the lights).
    pub start_event: bool,
    /// Abort the current event / dismiss.
    pub cancel: bool,
    /// Accept results / continue.
    pub accept: bool,
    pub restart: bool,
    /// The Showtime button (retail: both bumpers).
    pub showtime: bool,
}

/// A car's state as the event layer sees it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CarSnapshot {
    pub entity: EntityId,
    pub position: Vec3,
    pub rotation: Quat,
    pub velocity: Vec3,
    pub angular_velocity: Vec3,
    pub crashing: bool,
    pub wrecked: bool,
    pub wheels_on_ground: u8,
    pub boosting: bool,
    /// Boost bar amount / max (0..=1), if the car has a meter.
    pub boost_fraction: f32,
}
impl CarSnapshot {
    pub fn at(entity: EntityId, position: Vec3) -> Self {
        Self {
            entity,
            position,
            rotation: Quat::IDENTITY,
            velocity: Vec3::ZERO,
            angular_velocity: Vec3::ZERO,
            crashing: false,
            wrecked: false,
            wheels_on_ground: 4,
            boosting: false,
            boost_fraction: 0.0,
        }
    }
    pub fn forward(&self) -> Vec3 {
        self.rotation * Vec3::Z
    }
    /// Signed forward speed in m/s.
    pub fn forward_speed(&self) -> f32 {
        self.forward().dot(self.velocity)
    }
    pub fn speed_mph(&self) -> f32 {
        self.velocity.length() * 2.236_936
    }
}

/// One fixed tick of input.
#[derive(Debug, Clone, Copy)]
pub struct Frame<'a> {
    pub tick: u64,
    pub dt: f32,
    pub player: CarSnapshot,
    /// CgsID of the player's vehicle (Burning Route eligibility, special cars).
    pub player_vehicle: u64,
    pub opponents: &'a [CarSnapshot],
    /// This tick's shared runtime events (takedowns, crashes, stunts, near misses...).
    pub events: &'a [TickEvent],
    pub controls: Controls,
}

/// An opponent the host should place on the grid.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OpponentSpawn {
    pub entity: EntityId,
    pub position: Vec3,
    pub forward: Vec3,
    pub grid_slot: u8,
    pub personality: crate::catalog::Personality,
    /// `EventStartGridSlot` flags.
    pub flags: u8,
    /// The rival's car (`CarOpponent::GetCarId`, a `CgsID`) from the player car's opponent set.
    pub vehicle: Option<u64>,
}

/// Camera states the event layer asks for (presentation hint; the camera owns the behaviour).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CameraHint {
    Chase,
    RaceIntro,
    Showtime,
    Results,
}

/// Simulation changes the host must apply.
#[derive(Debug, Clone, PartialEq)]
pub enum Request {
    /// Teleport the player, zero its motion, repair as for a reset.
    PlacePlayer { position: Vec3, forward: Vec3 },
    SpawnOpponents(Vec<OpponentSpawn>),
    RemoveOpponents,
    /// Opponents should race toward this landmark (route hint for lane choice).
    OpponentDestination { position: Vec3 },
    /// Hold (true) or release the player's and opponents' controls (countdown / results).
    FreezeControls(bool),
    SetTrafficDensity(f32),
    /// Set the boost bar to this fraction of its maximum.
    SetBoostFraction(f32),
    /// Forward to `bp_runtime::World::start_mode` (boost rules per mode).
    SetRuntimeMode(bp_runtime::GameMode),
    /// Showtime: the player's car becomes the bouncing crash body.
    EnterShowtime,
    /// Showtime aftertouch / bounce: a world-space impulse on the player's crash body (N*s).
    ApplyPlayerImpulse { impulse: Vec3 },
    ExitShowtime,
    /// Reset the player onto the road after a wreck (event rules decide whether it is allowed).
    ResetPlayer,
    Camera(CameraHint),
    /// Road Rage `AllowCarToJoinRoadRageAction` (X360 game action 129): whether this rival may
    /// currently drive at / hunt the player. A disallowed rival should hang back or stay hidden.
    OpponentAllowed { entity: EntityId, allowed: bool },
    /// Road Rage `UpdateRoadRageMadnessAction` (X360 game action 131): rival aggression level
    /// 0..=1 (AI shunt / attack eagerness).
    OpponentMadness { entity: EntityId, madness: f32 },
    /// `GameModeParams::muFlags` (BrnGameModeParams.h KU_FLAG_*): AI / world rules for the event
    /// (rival wrap-around, reset behind the player, persistent damage, ...). Bits are documented
    /// where each mode defines its set (e.g. `modes::road_rage::flags`).
    GameModeFlags(u64),
    /// Race AI route (Race / Burning Route, `KU_FLAG_HAS_ROUTE`): every rival drives through these
    /// checkpoint positions in order, the last being the finish (GameModeParams checkpoint array,
    /// ModeManager::SetUpCheckPointsForGameMode @0x82328BC8). `block_sections[i]` are the AI
    /// section ids the route finder must avoid on the leg into checkpoint i
    /// (ModeManager::SetupPathfinding @0x823291B0). `astar_type` is RaceEventData's A* type
    /// (0 euclidean, 1 x-biased, 2 y-biased).
    OpponentRoute { waypoints: Vec<Vec3>, block_sections: Vec<Vec<u32>>, astar_type: u8 },
    /// Race rubber band (`AIModule::SetupRaceBalancingManager` -> `RaceBalancingManager::OnRaceStart`):
    /// each rival's catch-up curves; the host drives the rivals at the balancer's target speed.
    RaceBalance(crate::balance::RaceBalanceSetup),
    /// Showtime: ask the traffic simulation which vehicle type traffic car `traffic_index` is
    /// (GameStateModule::UpdateShowtimeMode @0x82380EF8 action 116, TrafficTypeRequestAction).
    /// The host must answer on the NEXT tick with `bp_runtime::Event::TrafficTypeResponse`.
    QueryTrafficType { traffic_index: u16 },
    /// Showtime: queue an air ram on the player's body exactly as `VehiclePhysics::AddAirRam`
    /// @0x825FE118 (flags/factor/decay/impulse/position, metres and body or world space per
    /// `flags`) and fire it every physics step as `VehiclePhysics::UpdateAirRam`. See
    /// research/events/track6_showtime.md "Host requirements".
    PlayerAirRam { flags: u32, factor: f32, decay: f32, impulse: Vec3, position: Vec3 },
    /// Showtime aftertouch: a world-space force (newtons) on the player's crash body for this
    /// tick only, through the centre of mass (`AddWorldSpaceForce`).
    ApplyPlayerForce { force: Vec3 },
    /// Showtime aftertouch lever: a world-space impulse (N*s) applied at world point `at`
    /// (`AddLocalImpulse(.., WORLD_SPACE, .., WORLD_SPACE)`).
    ApplyPlayerImpulseAt { impulse: Vec3, at: Vec3 },
    /// Showtime spin: a world-space angular impulse (N*m*s) (`AddWorldSpaceAngularImpulse`).
    ApplyPlayerAngularImpulse { impulse: Vec3 },
    /// Overwrite the player's linear (m/s) and angular (rad/s) world velocity (showtime launch,
    /// bounce floor, `CapShowtimeVelocities` @0x825D7600).
    SetPlayerVelocity { linear: Vec3, angular: Vec3 },
    /// Showtime traffic rules (CrashMode::Start @0x82322210 GameModeParams +
    /// TrafficEntityModule::HandlePrepareForModeAction @0x827480D8): `active` sets
    /// bp_traffic `Policy::showtime`; `density_scale` is the mode density scale (2.5);
    /// `big_vehicle_percent` the bus/big-rig acceptance (100); `top_up_scale` the
    /// CrashPlayManager::GetShowtimeTrafficDensityScale (0.4..1.0) multiplying the 20 vpm
    /// showtime top-up (SpawnShowtimeTraffic @0x82743038). `active: false` restores normal rules.
    ShowtimeTraffic { active: bool, density_scale: f32, big_vehicle_percent: i32, top_up_scale: f32 },
}

/// Why an event failed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FailReason {
    TimeUp,
    TooManyWrecks,
    WrongCar,
    Abandoned,
    Wrecked,
    TargetNotReached,
}

/// Presentation events for HUD / audio / camera. Never fed back into the simulation.
#[derive(Debug, Clone, PartialEq)]
pub enum Notice {
    /// The player is in an event start's trigger box (sat-nav / prompt).
    EventAvailable { junction_id: u32, mode: crate::catalog::EventMode },
    EventUnavailable,
    /// Burning Route needs a specific car.
    EventRequiresCar { junction_id: u32, car: u64 },
    EventStarting { junction_id: u32, mode: crate::mode::ModeKind },
    /// Countdown digit (3, 2, 1).
    Countdown(u8),
    Go,
    CheckpointPassed { index: u32, total: u32 },
    PositionChanged { position: u8, racers: u8 },
    TimeExtended { seconds: f32 },
    Takedown { count: u32, target: u32 },
    PlayerWrecked { count: u32 },
    StuntScored { kind: crate::modes::stunt_scoring::StuntKind, points: u32, multiplier: u32 },
    ComboEnded { points: u64, banked: bool },
    Finished(crate::results::Results),
    Failed(FailReason),
    ReturnedToFreeDrive,
    RoadEntered { road: u16 },
    RoadTimeRecord { road: u16, seconds: f32, previous: Option<f32> },
    RoadShowtimeRecord { road: u16, score: u64, previous: Option<u64> },
    ShowtimeStarted,
    ShowtimeScore { score: u64, multiplier: u32 },
    /// A bounce off another car with a good impact: the effects fire the bounce burst.
    ShowtimeBounce,
    ShowtimeEnded { score: u64 },
}

/// What one manager tick produces.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Output {
    pub requests: Vec<Request>,
    pub notices: Vec<Notice>,
}
impl Output {
    pub fn request(&mut self, r: Request) {
        self.requests.push(r);
    }
    pub fn notice(&mut self, n: Notice) {
        self.notices.push(n);
    }
    pub fn append(&mut self, other: Output) {
        self.requests.extend(other.requests);
        self.notices.extend(other.notices);
    }
}
