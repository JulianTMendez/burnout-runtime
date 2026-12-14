//! The world data events are built from, in host form. Parsed by [`crate::data`]; every field
//! names the C++ member it comes from so the parsers and the modes agree on meaning.
use glam::{Quat, Vec3};

/// `BrnProgression::RaceEventData::EModeType` (BrnRaceEventData.h).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum EventMode {
    Race = 0,
    RoadRage = 1,
    StuntAttack = 2,
    Survivor = 3,
    BurningRoute = 4,
    Pursuit = 5,
}
impl EventMode {
    pub fn from_u8(v: u8) -> Option<Self> {
        Some(match v {
            0 => Self::Race,
            1 => Self::RoadRage,
            2 => Self::StuntAttack,
            3 => Self::Survivor,
            4 => Self::BurningRoute,
            5 => Self::Pursuit,
            _ => return None,
        })
    }
}

/// An oriented box (BrnTrigger::BoxRegion / BrnTraffic::LightTrigger / JunctionLogicBox areas).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BoxRegion {
    pub centre: Vec3,
    /// Half extents in the box's own frame.
    pub half_extents: Vec3,
    pub rotation: Quat,
}
impl BoxRegion {
    pub fn contains(&self, p: Vec3) -> bool {
        let local = self.rotation.inverse() * (p - self.centre);
        local.abs().cmple(self.half_extents).all()
    }
    /// Whether the segment `a -> b` enters the box (finish lines are crossed between ticks).
    pub fn segment_hits(&self, a: Vec3, b: Vec3) -> bool {
        let inv = self.rotation.inverse();
        let (a, b) = (inv * (a - self.centre), inv * (b - self.centre));
        let d = b - a;
        let (mut t0, mut t1) = (0.0f32, 1.0f32);
        for i in 0..3 {
            let h = self.half_extents[i];
            if d[i].abs() < 1e-9 {
                if a[i].abs() > h {
                    return false;
                }
                continue;
            }
            let (mut n, mut f) = ((-h - a[i]) / d[i], (h - a[i]) / d[i]);
            if n > f {
                std::mem::swap(&mut n, &mut f);
            }
            t0 = t0.max(n);
            t1 = t1.min(f);
            if t0 > t1 {
                return false;
            }
        }
        true
    }
}

/// `BrnProgression::CarOpponentSet` (144 bytes): the rivals a race gets against one player car at one
/// progression rank (`CarOpponent`: the rival's car id and its personality index).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct CarOpponentSet {
    pub player_car: u64,
    pub rank: i32,
    /// (`CgsID` of the rival's car, `miPersonalityIndex`).
    pub opponents: Vec<(u64, i32)>,
}

/// `EventRacerPersonality` (16 bytes).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Personality {
    pub min_aggression: f32,
    pub max_aggression: f32,
    pub skill: f32,
    pub speed: f32,
}

/// `EventStartGridSlot` (20 bytes).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct GridSlot {
    pub opponent_index: u32,
    pub personality_index: u32,
    pub fast_balance_graph: i32,
    pub slow_balance_graph: i32,
    pub colour_index: u8,
    /// `E_FLAG_CAN_DEVIATE_FROM_ROUTE = 1`, `E_FLAG_CAN_TAKE_SHORTCUTS = 2`.
    pub flags: u8,
}

/// `CheckpointData` (40 bytes): a landmark the route passes, plus blocked AI sections.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Checkpoint {
    pub landmark_id: u32,
    pub block_sections: Vec<u32>,
}

/// `RaceEventData` (248 bytes) joined with its `EventJunction` (PROGRESSION.DAT).
#[derive(Debug, Clone, PartialEq)]
pub struct EventDef {
    /// `EventJunction::muID` == `JunctionLogicBox::muEventJunctionID`: the key that ties an
    /// event to its junction in the world.
    pub junction_id: u32,
    /// `RaceEventData::muId`.
    pub id: u32,
    pub flags: u32,
    pub mode: EventMode,
    pub online_mode: u8,
    pub traffic_density: f32,
    pub boost_earning: f32,
    /// `mSpecialEventCarId` (CgsID): Burning Routes are tied to this car. 0 == none.
    pub special_car: u64,
    pub checkpoints: Vec<Checkpoint>,
    pub time_limit_fast: f32,
    pub time_limit_slow: f32,
    pub rank_scores: [i32; 6],
    pub rank_times: [f32; 6],
    pub extension_time: f32,
    pub grid: Vec<GridSlot>,
    pub start_rival_count: u8,
    pub add_rival_count: u8,
    pub astar_type: u8,
    pub shot_group: i32,
}

/// One destination a junction can send a race to (`LightTriggerStartData::maDestinationIDs`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Destination {
    /// A landmark CgsID.
    pub landmark_id: u64,
    /// `ERaceDesinationType`.
    pub difficulty: u8,
}

/// One event start in the world: a traffic-light trigger whose junction has both start grids
/// (GameStateModule::SendSetUpAllEventStartsMessage).
#[derive(Debug, Clone, PartialEq)]
pub struct EventStart {
    /// `(hull << 8) | 0x39000000 | triggerIndex`.
    pub light_trigger_id: u32,
    /// `JunctionLogicBox::muID`.
    pub junction_box_id: u32,
    /// `JunctionLogicBox::muEventJunctionID`: matches [`EventDef::junction_id`].
    pub event_junction_id: u32,
    /// `JunctionLogicBox::GetPosition()`: what the map shows.
    pub position: Vec3,
    /// The light trigger's box (where the player must stop to start the event).
    pub trigger: BoxRegion,
    /// Offline start grid (`GetStartDataForTrafficLight(id, false)`): (position, direction).
    pub grid: Vec<(Vec3, Vec3)>,
    /// Online grid (`..., true`), kept for completeness.
    pub online_grid: Vec<(Vec3, Vec3)>,
    pub destinations: Vec<Destination>,
    pub lanes: u8,
    /// `WorldRegion::DistrictToCounty(district)`, if the district map was available.
    pub county: Option<u8>,
}

/// `BrnTrigger::Landmark`: finish lines and checkpoints.
#[derive(Debug, Clone, PartialEq)]
pub struct Landmark {
    pub id: u64,
    pub design_index: u8,
    pub online: bool,
    pub regions: Vec<BoxRegion>,
    /// Landmark start grid, when authored (used by events that start at a landmark).
    pub grid: Vec<(Vec3, Vec3)>,
    pub flags: u32,
}
impl Landmark {
    pub fn contains(&self, p: Vec3) -> bool {
        self.regions.iter().any(|r| r.contains(p))
    }
    pub fn crossed(&self, a: Vec3, b: Vec3) -> bool {
        self.regions.iter().any(|r| r.segment_hits(a, b))
    }
}

/// `BrnTrigger::SignatureStunt` (super jumps, billboards): stunt-run score sources.
#[derive(Debug, Clone, PartialEq)]
pub struct SignatureStunt {
    pub id: u64,
    pub camera: i64,
    pub regions: Vec<BoxRegion>,
}

/// A road of STREETDATA.DAT (BrnStreetData): what Road Rules keeps records for.
#[derive(Debug, Clone, PartialEq)]
pub struct Road {
    pub index: u16,
    pub id: u64,
    pub name: String,
    /// Retail par / target values (`RoadRules` challenge targets), if present.
    pub time_target: f32,
    pub showtime_target: u32,
    /// The AI sections / spans that make the road up, as world positions to test against.
    pub spans: Vec<RoadSpan>,
    /// `Road::miRoadLimitId0/1` (CgsIDs of the TRIGGERS.DAT road-limit regions at each end).
    /// Added by the road-rules track (agent 5).
    pub limit_ids: [u64; 2],
    /// The road-limit trigger boxes resolved from `limit_ids` (one or more per end).
    /// Added by the road-rules track (agent 5).
    pub limits: Vec<RoadLimit>,
    /// `Road::maReferencePosition` as stored (not a reliable ground height on PC data).
    /// Added by the road-rules track (agent 5).
    pub reference_position: Vec3,
}
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RoadSpan {
    pub start: Vec3,
    pub end: Vec3,
    pub ai_section: u16,
    /// `AISection::mpaCorners`: the section's convex footprint in the world (x, z) plane.
    /// Added by the road-rules track (agent 5).
    pub corners: [glam::Vec2; 4],
    /// `AISection::miSpanIndex` (a street index of STREETDATA.DAT). Added by agent 5.
    pub street: u16,
}

/// A road-limit region (`BrnTrigger::GenericRegion` of type road-limit) at one end of a [`Road`].
/// Added by the road-rules track (agent 5).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RoadLimit {
    /// The limit id (`GenericRegion::GetGroupId()`, else `GetId()`), sign-extended like the console.
    pub id: u64,
    /// 0 when it matches `Road::miRoadLimitId0`, 1 for `miRoadLimitId1`.
    pub end: u8,
    pub region: BoxRegion,
    /// `BoxRegion::ComputeDirection()` (@0x821F2CA8): velocity . direction > 0 is an entry.
    pub direction: Vec3,
}

/// Everything the event layer reads from the world.
#[derive(Debug, Clone, Default)]
pub struct Catalog {
    pub events: Vec<EventDef>,
    pub personalities: Vec<Personality>,
    pub starts: Vec<EventStart>,
    pub landmarks: Vec<Landmark>,
    pub signature_stunts: Vec<SignatureStunt>,
    pub roads: Vec<Road>,
    /// `TriggerData::mPlayerStartPosition/Direction`.
    pub player_start: Option<(Vec3, Vec3)>,
    /// `ProgressionData::mpaProgressionRankData` (PROGRESSION.DAT, 6 x 112-byte records), in rank
    /// order. Empty when not parsed; modes fall back to their own cited retail tables.
    /// Added by the road-rage track (agent 3); the world-data track fills it.
    pub ranks: Vec<ProgressionRank>,
    /// `EventJunction::mpOnlineEvent` per junction (PROGRESSION.DAT), `junction_id` set like
    /// [`Self::events`]. Junctions without an online event are absent. (world-data track)
    pub online_events: Vec<EventDef>,
    /// The third event slot of the PC v44 `EventJunction` (+0x0C; not in the X360 v43 record the
    /// decomp describes). UNCERTAIN meaning: every referenced record is a Burning-Route-mode event
    /// with `muFlags == 3`, consistent with the Ultimate Box bike events. (world-data track)
    pub alt_events: Vec<EventDef>,
    /// `TriggerData::mpGenericRegions` (TRIGGERS.DAT), preserving the file's raw categories.
    /// PC v39 inserts category 1: jumps are 8, smashes 9, billboards 13. The constants below
    /// describe the X360 v34 enum; callers must account for the source resource version.
    pub generic_regions: Vec<GenericRegion>,
    /// `TriggerData::mpKillzones`. (world-data track)
    pub killzones: Vec<Killzone>,
    /// `ProgressionData::mpaAIBalances` (PROGRESSION.DAT): the race rubber-band curves.
    pub ai_balances: Vec<crate::balance::BalanceGraph>,
    /// `mpaCarOpponentSet`: the rival cars per player car and rank.
    pub car_opponent_sets: Vec<CarOpponentSet>,
    /// AI.DAT sections and speed-class bands (race balancing par speeds).
    pub ai_sections: std::sync::Arc<Vec<bp_ai::AiSection>>,
    pub ai_lookup: std::sync::Arc<bp_ai::SectionLookup>,
    pub ai_section_speeds: crate::balance::SectionSpeeds,
}

/// `BrnTrigger::GenericRegion` (56 bytes: TriggerRegion + group/camera/type, BrnGenericRegion.h).
#[derive(Debug, Clone, PartialEq)]
pub struct GenericRegion {
    /// `TriggerRegion::mId` (a 32-bit id on disk).
    pub id: u64,
    /// `miGroupID` (0 == none): multi-box stunts share a group.
    pub group_id: u64,
    /// `GenericRegion::Type` (`E_TYPE_JUMP = 7`, `E_TYPE_SMASH = 8`, `E_TYPE_SIGNATURE_CRASH = 9`,
    /// `E_TYPE_ROAD_LIMIT = 11`, ... see [`GenericRegion::KIND_JUMP`] etc.).
    pub kind: u8,
    pub region: BoxRegion,
    pub camera_cut: [i16; 2],
    pub camera_type: [i8; 2],
    pub one_way: bool,
}
impl GenericRegion {
    pub const KIND_JUNK_YARD: u8 = 0;
    pub const KIND_GAS_STATION: u8 = 1;
    pub const KIND_BODY_SHOP: u8 = 2;
    pub const KIND_PAINT_SHOP: u8 = 3;
    pub const KIND_CAR_PARK: u8 = 4;
    pub const KIND_SIGNATURE_TAKEDOWN: u8 = 5;
    pub const KIND_KILLZONE: u8 = 6;
    pub const KIND_JUMP: u8 = 7;
    pub const KIND_SMASH: u8 = 8;
    pub const KIND_SIGNATURE_CRASH: u8 = 9;
    /// X360's OVERDRIVE_BOOST category is the billboard collectible (OnPropHit).
    pub const KIND_BILLBOARD: u8 = 12;
    pub const KIND_ROAD_LIMIT: u8 = 11;
    pub const KIND_RAMP: u8 = 31;
}

/// `BrnTrigger::Killzone` (16 bytes): generic regions that wreck the player.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Killzone {
    /// Indices into [`Catalog::generic_regions`] (`mppTriggers`).
    pub triggers: Vec<usize>,
    /// `mpRegionIds` (CgsIDs).
    pub region_ids: Vec<u64>,
}

/// `BrnProgression::ProgressionRankData` (112 bytes, BrnProgressionRankData.h): per-career-rank
/// tuning. Only the members an event mode reads are carried; offsets are the console's.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct ProgressionRank {
    /// +0x00 `mfTrafficDensityRace`.
    pub traffic_density_race: f32,
    /// +0x0C `mfTrafficDensityRoadRage`.
    pub traffic_density_road_rage: f32,
    /// +0x24 `mfLargeVehicleProbability`.
    pub large_vehicle_probability: f32,
    /// +0x50 `muRoadRageTakedownTarget`.
    pub road_rage_takedown_target: u16,
    /// +0x52 `muRoadRageTime` (seconds).
    pub road_rage_time: u16,
    /// +0x56 `muRoadRageExtensionTime` (seconds).
    pub road_rage_extension_time: u16,
    /// +0x5C `muRaceRivalsNumber`.
    pub race_rivals: u8,
    /// +0x5E `muRoadRageRivalsNumber`.
    pub road_rage_rivals: u8,
    /// +0x60..+0x63 `muNumWinsToRankUp{Race,Stunt,RoadRage,MarkedMan}`.
    pub wins_to_rank_up: [u8; 4],
}
impl Catalog {
    /// `ProgressionData::FindOfflineEvent`.
    pub fn event_for_junction(&self, junction_id: u32) -> Option<&EventDef> {
        self.events.iter().find(|e| e.junction_id == junction_id)
    }
    pub fn start_for_junction(&self, junction_id: u32) -> Option<&EventStart> {
        self.starts.iter().find(|s| s.event_junction_id == junction_id)
    }
    /// Every approach (light trigger) of a junction: retail publishes one event start per light
    /// trigger, so a junction usually has 3-4. (world-data track)
    pub fn starts_for_junction(&self, junction_id: u32) -> impl Iterator<Item = &EventStart> {
        self.starts.iter().filter(move |s| s.event_junction_id == junction_id)
    }
    /// The start whose light trigger is `light_trigger_id` (`(hull << 8) | 0x39000000 | index`).
    pub fn start_for_light_trigger(&self, light_trigger_id: u32) -> Option<&EventStart> {
        self.starts.iter().find(|s| s.light_trigger_id == light_trigger_id)
    }
    /// Landmarks are referenced by 64-bit CgsID from start data and 32-bit ids from checkpoints.
    pub fn landmark(&self, id: u64) -> Option<&Landmark> {
        self.landmarks.iter().find(|l| l.id == id || (id >> 32 == 0 && l.id as u32 == id as u32))
    }
}
