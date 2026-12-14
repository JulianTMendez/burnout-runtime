//! PROGRESSION.DAT (resource type 0x1000E, `BrnProgression::ProgressionData`) -> event
//! definitions, personalities and progression ranks. Owner: world-data track (agent 7).
//!
//! On-disk layout (PC, little-endian, 32-bit file-relative offsets; the serialised slots are
//! FixUp-rebased, BrnProgressionData.h / BrnRaceEventData.h banners):
//! - `ProgressionData` 0x50: `+0 muVersionNumber`, `+4 muSize`, then {offset, count} pairs at
//!   +0x08 player cars (CgsID), +0x10 ranks (112 B), +0x18 junctions, +0x20 events (248 B),
//!   +0x28 rivals, +0x30 AI balances, +0x38 personalities (16 B), +0x40 trophies, +0x48 car sets.
//! - `EventJunction`: X360 v43 is 16 bytes {id, offline, online, shotGroup}
//!   (ProgressionData::FixDown @0x8267F220 strides 16). The installed PC file is **v44 with a
//!   20-byte record** {id, offline, online, alt, shotGroup}: measured, 120 records span exactly
//!   0x300..0xC60, and +0x0C always holds 0 or an exact event-table offset. See
//!   [`crate::catalog::Catalog::alt_events`].
//! - `RaceEventData` 248 bytes (offsets on the members in BrnRaceEventData.h; stride from
//!   FixDown @0x8267F220).
//! - `CheckpointData` 40 bytes (RaceEventData::GetCheckpointData @0x8230F808 `i*40 + base`);
//!   each event's table is 16-byte aligned in the tail.
use super::Rd;
use crate::balance::BalanceGraph;
use crate::catalog::{CarOpponentSet, Checkpoint, EventDef, EventMode, GridSlot, Personality, ProgressionRank};
use anyhow::{bail, ensure, Context, Result};

/// `KU_PROGRESSION_RESOURCE_TYPE_ID` (BrnProgressionResourceType.cpp:15).
pub const TYPE_PROGRESSION: u32 = 0x1000E;
const EVENT_SIZE: usize = 248;
const CHECKPOINT_SIZE: usize = 40;
const RANK_SIZE: usize = 112;
/// `BrnProgression::OpponentBalanceData` (BrnRaceBalance.h, 68 bytes).
const BALANCE_SIZE: usize = 68;
const PERSONALITY_SIZE: usize = 16;
/// `RaceEventData::KU_MAX_START_GRID_SLOTS` == `BrnWorld::KI_MAX_RIVALS_IN_MODE` (BrnRaceEventData.h).
const MAX_GRID_SLOTS: usize = 7;
/// `CheckpointData::KI_MAX_BLOCK_SECTION_COUNT` (BrnRaceEventData.h:248).
const MAX_BLOCK_SECTIONS: usize = 8;

/// One `EventJunction` record, resolved to indices into [`Progression::records`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct JunctionRecord {
    pub id: u32,
    pub offline: Option<usize>,
    pub online: Option<usize>,
    /// v44 only: the extra slot at +0x0C (UNCERTAIN meaning, see the module docs).
    pub alt: Option<usize>,
    pub shot_group: i32,
}

#[derive(Debug, Clone, Default)]
pub struct Progression {
    pub version: u32,
    pub player_car_ids: Vec<u64>,
    /// Every `RaceEventData` record in file order (`junction_id` == 0).
    pub records: Vec<EventDef>,
    pub junctions: Vec<JunctionRecord>,
    pub personalities: Vec<Personality>,
    pub ranks: Vec<ProgressionRank>,
    /// `mpaAIBalances`: the rival catch-up graphs (`OpponentBalanceData`, 68 bytes).
    pub ai_balances: Vec<BalanceGraph>,
    pub car_opponent_sets: Vec<CarOpponentSet>,
}

impl Progression {
    /// One record per junction, with `junction_id` and `shot_group` filled from the junction
    /// (`StartModeAtLights` @0x82396CF8 takes the shot group off the junction, not the event).
    fn per_junction(&self, pick: impl Fn(&JunctionRecord) -> Option<usize>) -> Vec<EventDef> {
        self.junctions
            .iter()
            .filter_map(|j| {
                let mut e = self.records.get(pick(j)?)?.clone();
                e.junction_id = j.id;
                e.shot_group = j.shot_group;
                Some(e)
            })
            .collect()
    }
    /// `EventJunction::GetOfflineEvent` for every junction: what [`crate::catalog::Catalog::events`] holds.
    pub fn offline_events(&self) -> Vec<EventDef> {
        self.per_junction(|j| j.offline)
    }
    pub fn online_events(&self) -> Vec<EventDef> {
        self.per_junction(|j| j.online)
    }
    pub fn alt_events(&self) -> Vec<EventDef> {
        self.per_junction(|j| j.alt)
    }
}

pub fn load(inst: &assets::Install) -> Result<Progression> {
    let file = inst.file_index("PROGRESSION.DAT").context("PROGRESSION.DAT missing")?;
    let id = *inst.ids_of_type(file, TYPE_PROGRESSION)?.first().context("no ProgressionData resource")?;
    parse(&inst.load(id, Some(file))?.main)
}

pub fn parse(data: &[u8]) -> Result<Progression> {
    let r = Rd(data);
    r.bytes(0, 0x50)?;
    let version = r.u32(0)?;
    ensure!(matches!(version, 43 | 44), "unsupported ProgressionData version {version}");
    let table = |o: usize| -> Result<(usize, usize)> { Ok((r.u32(o)? as usize, r.u32(o + 4)? as usize)) };
    let (cars_at, ncars) = table(0x08)?;
    let (ranks_at, nranks) = table(0x10)?;
    let (junc_at, njunc) = table(0x18)?;
    let (events_at, nevents) = table(0x20)?;
    let (pers_at, npers) = table(0x38)?;
    let (bal_at, nbal) = table(0x30)?;

    let player_car_ids = (0..ncars).map(|i| r.u64(cars_at + i * 8)).collect::<Result<_>>()?;

    r.array(events_at, nevents, EVENT_SIZE)?;
    let mut records = Vec::with_capacity(nevents);
    for i in 0..nevents {
        records.push(parse_event(&r, events_at + i * EVENT_SIZE).with_context(|| format!("event {i}"))?);
    }

    let junction_size = if version >= 44 { 20 } else { 16 };
    r.array(junc_at, njunc, junction_size)?;
    let slot = |p: u32| -> Result<Option<usize>> {
        if p == 0 {
            return Ok(None);
        }
        let p = p as usize;
        ensure!(
            p >= events_at && (p - events_at) % EVENT_SIZE == 0 && (p - events_at) / EVENT_SIZE < nevents,
            "junction event slot {p:#x} is not an event record"
        );
        Ok(Some((p - events_at) / EVENT_SIZE))
    };
    let mut junctions = Vec::with_capacity(njunc);
    for i in 0..njunc {
        let o = junc_at + i * junction_size;
        let (alt, shot_group) = if junction_size == 20 {
            (slot(r.u32(o + 0xC)?)?, r.i32(o + 0x10)?)
        } else {
            (None, r.i32(o + 0xC)?) // EventJunction::miShotGroup +0x0C (BrnRaceEventData.h:85)
        };
        junctions.push(JunctionRecord {
            id: r.u32(o)?,
            offline: slot(r.u32(o + 4)?)?,
            online: slot(r.u32(o + 8)?)?,
            alt,
            shot_group,
        });
    }

    r.array(pers_at, npers, PERSONALITY_SIZE)?;
    let personalities = (0..npers)
        .map(|i| {
            let o = pers_at + i * PERSONALITY_SIZE;
            // EventRacerPersonality: mfMinAggression, mfMaxAggression, mfSkill, mfSpeed.
            Ok(Personality { min_aggression: r.f32(o)?, max_aggression: r.f32(o + 4)?, skill: r.f32(o + 8)?, speed: r.f32(o + 12)? })
        })
        .collect::<Result<_>>()?;

    r.array(bal_at, nbal, BALANCE_SIZE)?;
    let ai_balances = (0..nbal)
        .map(|i| {
            let o = bal_at + i * BALANCE_SIZE; // OpponentBalanceData: ahead[8] +0, behind[8] +0x20, cut-off +0x40
            let mut g = BalanceGraph::default();
            for k in 0..8 {
                g.ahead[k] = r.f32(o + k * 4)?;
                g.behind[k] = r.f32(o + 0x20 + k * 4)?;
            }
            Ok(g)
        })
        .collect::<Result<Vec<_>>>()?;

    r.array(ranks_at, nranks, RANK_SIZE)?;
    let ranks = (0..nranks)
        .map(|i| {
            let o = ranks_at + i * RANK_SIZE; // BrnProgressionRankData.h member offsets
            Ok(ProgressionRank {
                traffic_density_race: r.f32(o)?,
                traffic_density_road_rage: r.f32(o + 0x0C)?,
                large_vehicle_probability: r.f32(o + 0x24)?,
                road_rage_takedown_target: r.u16(o + 0x50)?,
                road_rage_time: r.u16(o + 0x52)?,
                road_rage_extension_time: r.u16(o + 0x56)?,
                race_rivals: r.u8(o + 0x5C)?,
                road_rage_rivals: r.u8(o + 0x5E)?,
                wins_to_rank_up: [r.u8(o + 0x60)?, r.u8(o + 0x61)?, r.u8(o + 0x62)?, r.u8(o + 0x63)?],
            })
        })
        .collect::<Result<_>>()?;

    // CarOpponentSet (144 bytes): 8 x { CgsID u64, personality s32, pad } then player car id +0x80,
    // rank +0x88, opponent count +0x8C
    let (sets_at, nsets) = table(0x48)?;
    let car_opponent_sets = if nsets == 0 || sets_at == 0 {
        Vec::new()
    } else {
        r.array(sets_at, nsets, 144)?;
        (0..nsets)
            .map(|i| {
                let o = sets_at + i * 144;
                let count = (r.u32(o + 0x8C)? as usize).min(8);
                let opponents = (0..count).map(|k| Ok((r.u64(o + k * 16)?, r.i32(o + k * 16 + 8)?))).collect::<Result<Vec<_>>>()?;
                Ok(CarOpponentSet { player_car: r.u64(o + 0x80)?, rank: r.i32(o + 0x88)?, opponents })
            })
            .collect::<Result<Vec<_>>>()?
    };

    Ok(Progression { version, player_car_ids, records, junctions, personalities, ranks, ai_balances, car_opponent_sets })
}

/// `RaceEventData` (248 bytes). Offsets: BrnRaceEventData.h private members.
fn parse_event(r: &Rd, o: usize) -> Result<EventDef> {
    let mode_byte = r.u8(o + 0xEC)?; // mu8Mode
    let Some(mode) = EventMode::from_u8(mode_byte) else { bail!("mode {mode_byte} out of EModeType") };
    let cp_at = r.u32(o + 0x18)? as usize; // muaCheckpointsOffset
    let ncp = r.i32(o + 0x1C)?; // miCheckpointCount
    ensure!((0..=64).contains(&ncp), "checkpoint count {ncp}");
    let ncp = ncp as usize;
    if ncp > 0 {
        r.array(cp_at, ncp, CHECKPOINT_SIZE)?;
    }
    let checkpoints = (0..ncp)
        .map(|i| {
            let c = cp_at + i * CHECKPOINT_SIZE;
            // CheckpointData: muLandmarkId +0, miBlockSectionCount +4, mauBlockSectionIds +8.
            // Slots past the count hold uninitialised bytes in the retail file: only read `n`.
            let n = r.i32(c + 4)?;
            ensure!((0..=MAX_BLOCK_SECTIONS as i32).contains(&n), "block section count {n}");
            Ok(Checkpoint {
                landmark_id: r.u32(c)?,
                block_sections: (0..n as usize).map(|k| r.u32(c + 8 + k * 4)).collect::<Result<_>>()?,
            })
        })
        .collect::<Result<_>>()?;
    let ngrid = r.u32(o + 0xE8)? as usize; // muStartGridCount
    ensure!(ngrid <= MAX_GRID_SLOTS, "start grid count {ngrid}"); // BrnRaceEventData.h:1166 assert
    let grid = (0..ngrid)
        .map(|i| {
            let g = o + 0x5C + i * 20; // maStartGridSlots, EventStartGridSlot 20 bytes
            Ok(GridSlot {
                opponent_index: r.u32(g)?,
                personality_index: r.u32(g + 4)?,
                fast_balance_graph: r.i32(g + 8)?,
                slow_balance_graph: r.i32(g + 0xC)?,
                colour_index: r.u8(g + 0x10)?,
                flags: r.u8(g + 0x11)?,
            })
        })
        .collect::<Result<_>>()?;
    let mut rank_scores = [0i32; 6];
    let mut rank_times = [0f32; 6];
    for k in 0..6 {
        rank_scores[k] = r.i32(o + 0x28 + k * 4)?; // maiRankScores (GetRankScore @0x823543D0)
        rank_times[k] = r.f32(o + 0x40 + k * 4)?; // mafRankTimes (GetRankTime @0x8230F748)
    }
    Ok(EventDef {
        junction_id: 0,
        id: r.u32(o)?,
        flags: r.u32(o + 4)?,
        mode,
        online_mode: r.u8(o + 0xED)?,
        traffic_density: r.f32(o + 0x08)?,
        boost_earning: r.f32(o + 0x0C)?,
        special_car: r.u64(o + 0x10)?,
        checkpoints,
        time_limit_fast: r.f32(o + 0x20)?,
        time_limit_slow: r.f32(o + 0x24)?,
        rank_scores,
        rank_times,
        extension_time: r.f32(o + 0x58)?,
        grid,
        start_rival_count: r.u8(o + 0xEE)?,
        add_rival_count: r.u8(o + 0xEF)?,
        astar_type: r.u8(o + 0xF5)?, // mu8AStarType (ARTIST 0x823291FC)
        shot_group: -1,
    })
}
