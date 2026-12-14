//! Plain data shared by every police module. World space is the runtime's: Y up, the ground
//! plane is (x, z), metres and seconds, speeds in m/s.
use glam::{Vec2, Vec3};
use serde::{Deserialize, Serialize};

/// Host-assigned identity of one police vehicle (stable for the unit's life).
pub type UnitId = u32;

/// The car being chased (MW `IPerpetrator` / the player's `ISimable`), sampled each tick.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct PerpSnapshot {
    pub position: Vec3,
    pub velocity: Vec3,
    /// Unit heading (body +Z).
    pub forward: Vec3,
    /// Signed speed along `forward`.
    pub speed: f32,
    pub crashing: bool,
    /// The AI section the perp is on, when known.
    pub section: Option<u16>,
}

impl PerpSnapshot {
    pub fn ground(&self) -> Vec2 {
        Vec2::new(self.position.x, self.position.z)
    }
}

/// One police vehicle as the host simulates it, sampled each tick.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct UnitSnapshot {
    pub id: UnitId,
    pub position: Vec3,
    pub velocity: Vec3,
    pub forward: Vec3,
    pub speed: f32,
    /// In a crash (tumbling / spinning out); not drivable this tick.
    pub crashing: bool,
    /// Wrecked for good (counts as a cop destroyed / taken down).
    pub wrecked: bool,
    /// Seconds below 1 m/s while asked to move (host measured).
    pub stuck_time: f32,
    pub section: Option<u16>,
    /// Lightbar/siren on (MW: bust meter fills 4x faster with a flashing lightbar).
    pub lights_on: bool,
    /// Part of a stationary roadblock rather than the chase.
    pub in_roadblock: bool,
}

impl UnitSnapshot {
    pub fn ground(&self) -> Vec2 {
        Vec2::new(self.position.x, self.position.z)
    }
}

/// MW `IPursuit` status plus the brief's extra phases.
/// IDLE → DETECTED → ACTIVE → EVADING → SEARCHING → COOLDOWN → ESCAPED, any active phase → BUSTED.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
pub enum PursuitState {
    #[default]
    Idle,
    /// A cop has seen an infraction; the chase is being raised (`PursueAtHeatLevel`).
    Detected,
    /// Cops have line of sight; heat and bounty accumulate.
    Active,
    /// No cop sees the perp; the evade meter (`mEvadeLevel`) is filling.
    Evading,
    /// Cops sweep the last known position (MW "search mode": `SearchModeCityMPH` etc.).
    Searching,
    /// MW `PS_COOL_DOWN`: out of sight long enough; `evadetimeout` counts down.
    Cooldown,
    /// MW `PS_EVADED`: pursuit over, perp got away.
    Escaped,
    /// MW `mIsPerpBusted`.
    Busted,
}

impl PursuitState {
    /// Still a live pursuit (cops chase / search).
    pub fn is_live(self) -> bool {
        matches!(self, Self::Detected | Self::Active | Self::Evading | Self::Searching | Self::Cooldown)
    }
    pub fn is_over(self) -> bool {
        matches!(self, Self::Escaped | Self::Busted)
    }
}

/// What one unit is trying to do. Each goal's activation/exit rules live in [`crate::planner`];
/// its driving in [`crate::unit`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
pub enum Goal {
    /// No pursuit: drive the road network (MW `AIGoalPatrol`).
    #[default]
    Patrol,
    /// Drive to a reported position (a 911 call / last sighting) without full pursuit.
    Investigate,
    /// Chase the perp along the road (MW `AIGoalPursuit` + `AIActionRace`).
    Pursuit,
    /// Cut the perp off at a predicted point ahead (MW `AIGoalHeadOnRam` / intercept).
    Intercept,
    /// Drive into the perp (MW `AIGoalRam` / `AIGoalPit` finisher).
    Ram,
    /// Hold a formation slot beside/ahead of the perp (MW BOX_IN / ROLLING_BLOCK / PIT setup).
    BoxIn,
    /// Park across a predicted escape road (MW `AIGoalStaticRoadBlock`).
    BlockRoute,
    /// Trail the formation as a reserve (MW FOLLOW / STAGGER_FOLLOW / HERD support).
    Support,
    /// Fall back and re-join when the formation broke up or the unit is far behind.
    Regroup,
    /// Sweep around the last known position (MW search mode).
    Search,
    /// Leave the pursuit (cooldown over, too damaged, too far): drive away, then despawn.
    Disengage,
    /// Get unstuck / back on the road after a crash (MW `AIActionGetUnstuck` / `AIActionTooDamaged`).
    Recover,
    /// Heavy support: an SUV sent in from ahead to ram the perp head-on (MW `AIGoalHeadOnRam`).
    HeadOnRam,
}

/// MW `FormationType` (`AI/aireflectedtypes.h`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum FormationKind {
    Pit = 1,
    BoxIn = 2,
    RollingBlock = 3,
    Follow = 4,
    HeliPursuit = 5,
    Herd = 6,
    StaggerFollow = 7,
}

impl FormationKind {
    pub fn from_raw(v: u32) -> Option<Self> {
        Some(match v {
            1 => Self::Pit,
            2 => Self::BoxIn,
            3 => Self::RollingBlock,
            4 => Self::Follow,
            5 => Self::HeliPursuit,
            6 => Self::Herd,
            7 => Self::StaggerFollow,
            _ => return None,
        })
    }
}

/// The director's instruction to one unit for this tick. The host turns it into vehicle controls
/// (route over the AI sections + `bp_ai::driver::AiDriver`, or direct steering when `direct`).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct UnitOrder {
    pub goal: Goal,
    /// Where to drive (ground position; y is a hint).
    pub target: Vec3,
    /// The target's own velocity (for lead/prediction by the host's controller).
    pub target_velocity: Vec3,
    /// Speed to ask the driver for, m/s.
    pub desired_speed: f32,
    /// 0..1: how willing to make contact (1 = ram through).
    pub aggression: f32,
    /// Steer straight at `target` instead of following the road route (close-range ram / box-in).
    pub direct: bool,
    /// Lightbar + siren.
    pub lights: bool,
    /// Stop and hold position (roadblock, parked).
    pub hold: bool,
    /// Use the car's boost (the host sets it to catch up along the perp's trail; DESIGN).
    pub boost: bool,
}

/// A request for the host to create a police vehicle.
#[derive(Debug, Clone, PartialEq)]
pub struct SpawnRequest {
    /// MW cop vehicle class from the tuning (`copmidsize`, `copsuvpatrol`, …); the host maps it
    /// onto an available Burnout vehicle asset.
    pub kind: String,
    pub position: Vec3,
    /// Unit heading.
    pub forward: Vec3,
    pub speed: f32,
    pub section: Option<u16>,
    /// Part of roadblock `Some(id)`, else a chase unit.
    pub roadblock: Option<u32>,
    pub goal: Goal,
}

/// A spike strip the host must place (a thin box across the road that punctures tyres).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SpikeStripPlacement {
    pub roadblock: u32,
    pub centre: Vec3,
    /// Unit vector along the strip (across the road).
    pub along: Vec3,
    pub length: f32,
}

/// Pursuit events for logs, HUD and career (emitted once, not per frame).
#[derive(Debug, Clone, PartialEq)]
pub enum PursuitEvent {
    StateChanged { from: PursuitState, to: PursuitState },
    HeatChanged { from: u32, to: u32 },
    GoalChanged { unit: UnitId, from: Goal, to: Goal },
    FormationStarted { kind: FormationKind, units: Vec<UnitId> },
    FormationEnded { kind: FormationKind },
    Dispatched { kind: String, count: usize, reason: &'static str },
    BackupCalled,
    RoadblockPlaced { id: u32, units: usize, spikes: bool },
    RoadblockRammed { id: u32 },
    RoadblockCleared { id: u32 },
    UnitDestroyed { unit: UnitId },
    /// MW `PursuitBoard::SetNumCopsDestroyed`: the HUD's "cop taken out" message, with the bounty it earned and the
    /// destroy bonus multiplier (1-3).
    CopTakenOut { unit: UnitId, bounty: u32, multiplier: u32 },
    UnitDespawned { unit: UnitId },
    SpikesHit,
    Busted,
    Escaped { bounty: u32, duration: f32 },
}

/// Everything the host learns from one director tick.
#[derive(Debug, Clone, Default)]
pub struct TickOutput {
    pub orders: Vec<(UnitId, UnitOrder)>,
    /// New units: the id the director gave each (report failures with `PursuitDirector::spawn_failed`).
    pub spawns: Vec<(UnitId, SpawnRequest)>,
    /// Units the host should remove (only ever out of the perp's sight).
    pub despawns: Vec<UnitId>,
    pub spike_strips: Vec<SpikeStripPlacement>,
    pub events: Vec<PursuitEvent>,
}

/// The planner's decision for one unit (input to [`crate::unit::PoliceVehicleAI`]).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Assignment {
    pub unit: UnitId,
    pub goal: Goal,
    /// The formation this goal is part of, if any.
    pub formation: Option<FormationKind>,
    /// Formation slot in the perp's frame: x = metres to the perp's right, y = metres ahead
    /// (negative = behind). MW formation offsets (`PitFormation` etc.) use the same convention.
    pub slot: Vec2,
    /// Explicit world target (search point, roadblock spot, investigate position).
    pub target: Option<Vec3>,
}
