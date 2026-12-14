//! Junction logic boxes, traffic-light triggers and their event start data (ADDITIVE, event
//! framework track 7). Parsed from the same TrafficData resource as [`crate::TrafficData`] but
//! kept in its own type so the lane/flow parser and its fixtures are untouched.
//!
//! Layouts (PC 32-bit little-endian, verified against B5TRAFFIC.BNDL v45):
//! - Hull header (BrnTrafficHull.h:53): `+2 muNumJunctions`, `+0xE muNumLightTriggers`,
//!   `+0xF muNumLightTriggersStartData`, `+0x2C mpaJunctions`, `+0x34 mpaLightTriggers`,
//!   `+0x38 mpaLightTriggerStartData`, `+0x3C mpaLightTriggerJunctionLookup`.
//! - `JunctionLogicBox` 0x120 bytes (BrnJunctionLogicBox.h `_AssertLayout`; stride from
//!   HullRuntime::Prepare @0x82751534): `+0 muID`, `+4 mauStateTimings[16]`,
//!   `+0x24 mauStoppedLightStates[16]`, `+0x34 muNumStates`, `+0x35 muNumLights`,
//!   `+0x38 muEventJunctionID`, `+0x3C miOfflineStartDataIndex`, `+0x40 miOnlineStartDataIndex`,
//!   `+0x110 mPosition`.
//! - `LightTrigger` 0x20 bytes (BrnTrafficLightTrigger.h:89; stride from
//!   TrafficEntityModule::ManageTriggers @0x82747884): `+0 mDimensions` (FULL extents),
//!   `+0x10 mPosPlusYRot` (xyz centre, w = Y rotation in radians).
//! - `LightTriggerStartData` 0x1A0 bytes (BrnTrafficLightTrigger.h:133; stride `mulli 0x1A0` in
//!   Hull::GetLightTriggerStartDataForJunction @0x82752900): 8 positions @0, 8 directions @0x80,
//!   16 CgsID destinations @0x100, 16 u8 difficulties @0x180, counts @0x190/0x191/0x192.
use super::{Error, Reader, Result, TYPE_TRAFFIC};
use glam::{Quat, Vec3};

/// `BrnTraffic::KU_LIGHT_TRIGGER_ID_OWNER_TAG` (BrnTrafficLightTrigger.h): owner 57 in bits 24..31.
pub const LIGHT_TRIGGER_ID_OWNER_TAG: u32 = 0x3900_0000;
/// `KU_MAX_HULLS` (BrnTrafficSharedConstants.h:30, asserted at BrnTrafficLightTrigger.h:211).
pub const MAX_HULLS: usize = 400;
/// `LightTriggerStartData::KU_MAX_START_POSITIONS` (BrnTrafficLightTrigger.h:136).
pub const MAX_START_POSITIONS: usize = 8;

const JUNCTION_STRIDE: usize = 0x120;
const LIGHT_TRIGGER_STRIDE: usize = 0x20;
const START_DATA_STRIDE: usize = 0x1A0;

/// `BrnTraffic::JunctionLogicBox` (the fields the event and light code read).
#[derive(Debug, Clone, PartialEq)]
pub struct JunctionLogicBox {
    pub id: u32,
    /// Phase lengths in tenths of a second (`GetTimeInState` multiplies by 0.1).
    pub state_timings: [u16; 16],
    pub stopped_light_states: [u8; 16],
    pub num_states: u8,
    pub num_lights: u8,
    /// Key into PROGRESSION.DAT's EventJunction table (<= 0: no event).
    pub event_junction_id: u32,
    pub offline_start_data: i32,
    pub online_start_data: i32,
    pub position: Vec3,
}

/// `BrnTraffic::LightTrigger`: one junction-approach box.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LightTrigger {
    /// `abs(mDimensions)`: FULL extents (TriggerEntityModule::ProcessAddTriggerEvents halves them).
    pub dimensions: Vec3,
    pub centre: Vec3,
    /// `mPosPlusYRot.w`, radians about +Y.
    pub y_rotation: f32,
    /// `mpaLightTriggerJunctionLookup[i]`: index into the hull's junctions.
    pub junction: u8,
}
impl LightTrigger {
    /// `ExpandPosPlusYRotToTransform` (BrnTrafficLightCollection.cpp, X360 @0x823610B8): rows
    /// x = (cos, 0, -sin), z = (sin, 0, cos), i.e. a right-handed rotation about +Y.
    pub fn rotation(&self) -> Quat {
        Quat::from_rotation_y(self.y_rotation)
    }
    pub fn half_extents(&self) -> Vec3 {
        self.dimensions * 0.5
    }
}

/// `BrnTraffic::LightTriggerStartData`.
#[derive(Debug, Clone, PartialEq)]
pub struct LightTriggerStartData {
    /// (position, direction) for each of `muNumStartingPositions` slots.
    pub grid: Vec<(Vec3, Vec3)>,
    /// (`maDestinationIDs[i]`, `maeDestinationDifficulties[i]`).
    pub destinations: Vec<(u64, u8)>,
    pub lanes: u8,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct HullJunctions {
    pub junctions: Vec<JunctionLogicBox>,
    pub light_triggers: Vec<LightTrigger>,
    pub start_data: Vec<LightTriggerStartData>,
}

/// Every hull's junction / light-trigger tables, indexed like `TrafficData::hulls`.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Junctions {
    pub hulls: Vec<HullJunctions>,
}

/// `LightTriggerId::Set(hull, index)` as TrafficEntityModule::ManageTriggers packs it
/// (@0x827477EC..FC): `(hull << 8) | 0x39000000 | index`.
pub fn light_trigger_id(hull: usize, index: usize) -> u32 {
    ((hull as u32) << 8) | LIGHT_TRIGGER_ID_OWNER_TAG | index as u32
}
/// The unpack of TrafficData::GetJunctionLogicBoxForTrafficLight @0x82207FA4: `(hull, index)`,
/// or None when either half is all-ones (`LightTriggerId::IsValid`).
pub fn split_light_trigger_id(id: u32) -> Option<(usize, usize)> {
    let (hull, index) = ((id >> 8) & 0xFFFF, id & 0xFF);
    (hull != 0xFFFF && index != 0xFF).then_some((hull as usize, index as usize))
}

impl Junctions {
    pub fn load(inst: &assets::Install) -> Result<Self> {
        let file = inst
            .file_index("B5TRAFFIC.BNDL")
            .ok_or_else(|| Error::Invalid("B5TRAFFIC.BNDL missing".into()))?;
        let id = inst
            .ids_of_type(file, TYPE_TRAFFIC)?
            .first()
            .copied()
            .ok_or_else(|| Error::Invalid("traffic resource missing".into()))?;
        Self::parse(&inst.load(id, Some(file))?.main)
    }

    pub fn parse(data: &[u8]) -> Result<Self> {
        let r = Reader(data);
        r.bytes(0, 0x170)?;
        let version = r.u8(0)?;
        if !matches!(version, 44 | 45) {
            return Err(Error::Invalid(format!("unsupported traffic version {version}")));
        }
        let nh = r.u16(2)? as usize;
        let ht = r.pointer(0xc)?;
        r.array(ht, nh, 4)?;
        let mut hulls = Vec::with_capacity(nh);
        for i in 0..nh {
            let h = r.pointer(ht + i * 4)?;
            r.bytes(h, 0x50)?;
            let nj = r.u8(h + 2)? as usize;
            let nlt = r.u8(h + 0xe)? as usize;
            let nsd = r.u8(h + 0xf)? as usize;
            let (jt, lt, sd, lk) =
                (r.pointer(h + 0x2c)?, r.pointer(h + 0x34)?, r.pointer(h + 0x38)?, r.pointer(h + 0x3c)?);
            let mut junctions = Vec::with_capacity(nj);
            if nj > 0 {
                r.array(jt, nj, JUNCTION_STRIDE)?;
            }
            for j in 0..nj {
                let o = jt + j * JUNCTION_STRIDE;
                let mut state_timings = [0u16; 16];
                for (k, t) in state_timings.iter_mut().enumerate() {
                    *t = r.u16(o + 4 + k * 2)?;
                }
                let mut stopped_light_states = [0u8; 16];
                stopped_light_states.copy_from_slice(r.bytes(o + 0x24, 16)?);
                junctions.push(JunctionLogicBox {
                    id: r.u32(o)?,
                    state_timings,
                    stopped_light_states,
                    num_states: r.u8(o + 0x34)?,
                    num_lights: r.u8(o + 0x35)?,
                    event_junction_id: r.u32(o + 0x38)?,
                    offline_start_data: r.u32(o + 0x3c)? as i32,
                    online_start_data: r.u32(o + 0x40)? as i32,
                    position: assets::flip::vec3(r.vec3(o + 0x110)?),
                });
            }
            let mut light_triggers = Vec::with_capacity(nlt);
            if nlt > 0 {
                r.array(lt, nlt, LIGHT_TRIGGER_STRIDE)?;
                r.array(lk, nlt, 1)?;
            }
            for t in 0..nlt {
                let o = lt + t * LIGHT_TRIGGER_STRIDE;
                let junction = r.u8(lk + t)?;
                // Hull::GetJunctionForLightTrigger @0x82752870 asserts this (BrnTrafficHull.cpp:276).
                if junction as usize >= nj {
                    return Err(Error::Invalid(format!("light trigger {i}:{t} names junction {junction} of {nj}")));
                }
                light_triggers.push(LightTrigger {
                    dimensions: r.vec3(o)?.abs(),
                    centre: assets::flip::vec3(r.vec3(o + 0x10)?),
                    y_rotation: assets::flip::yaw(r.f32(o + 0x1c)?),
                    junction,
                });
            }
            let mut start_data = Vec::with_capacity(nsd);
            if nsd > 0 {
                r.array(sd, nsd, START_DATA_STRIDE)?;
            }
            for s in 0..nsd {
                let o = sd + s * START_DATA_STRIDE;
                let np = (r.u8(o + 400)? as usize).min(MAX_START_POSITIONS);
                let nd = (r.u8(o + 401)? as usize).min(16);
                let grid = (0..np)
                    .map(|k| Ok((assets::flip::vec3(r.vec3(o + k * 16)?), assets::flip::vec3(r.vec3(o + 128 + k * 16)?))))
                    .collect::<Result<Vec<_>>>()?;
                let destinations =
                    (0..nd).map(|k| Ok((r.u64(o + 256 + k * 8)?, r.u8(o + 384 + k)?))).collect::<Result<Vec<_>>>()?;
                start_data.push(LightTriggerStartData { grid, destinations, lanes: r.u8(o + 402)? });
            }
            hulls.push(HullJunctions { junctions, light_triggers, start_data });
        }
        Ok(Self { hulls })
    }

    /// TrafficData::GetJunctionLogicBoxForTrafficLight @0x82207F90.
    pub fn junction_for_light_trigger(&self, id: u32) -> Option<&JunctionLogicBox> {
        let (hull, index) = split_light_trigger_id(id)?;
        let h = self.hulls.get(hull)?;
        h.junctions.get(h.light_triggers.get(index)?.junction as usize)
    }

    pub fn light_trigger(&self, id: u32) -> Option<&LightTrigger> {
        let (hull, index) = split_light_trigger_id(id)?;
        self.hulls.get(hull)?.light_triggers.get(index)
    }

    /// TrafficData::GetStartDataForTrafficLight @0x8231CC48 ->
    /// Hull::GetLightTriggerStartDataForJunction @0x82752900. `alternate` selects the ONLINE
    /// index; it falls back to the offline one when the online index is exactly -1 (`cmpwi -1 /
    /// beq` @0x82752954), and any negative offline index means "no grid" (`ble` @0x827529A0).
    pub fn start_data_for_light_trigger(&self, id: u32, alternate: bool) -> Option<&LightTriggerStartData> {
        let (hull, index) = split_light_trigger_id(id)?;
        let h = self.hulls.get(hull)?;
        let j = h.junctions.get(h.light_triggers.get(index)?.junction as usize)?;
        let idx = if alternate && j.online_start_data != -1 {
            j.online_start_data
        } else if j.offline_start_data <= -1 {
            return None;
        } else {
            j.offline_start_data
        };
        h.start_data.get(usize::try_from(idx).ok()?)
    }
}
