//! Event starts: the table GameStateModule::SendSetUpAllEventStartsMessage @0x823759D0 builds
//! (GameStateModule_SendSetUpAllEventStarts.cpp), from the traffic data's light triggers,
//! junction logic boxes and start data (`bp_traffic::junctions`) plus the district map
//! (DISTRICTS.DAT). Owner: world-data track (agent 7).
use super::Rd;
use crate::catalog::{BoxRegion, Destination, EventStart};
use anyhow::{ensure, Context, Result};
use bp_traffic::junctions::{light_trigger_id, Junctions};
use glam::Vec3;

/// CgsResource::BinaryFileResource (research/formats/resource_types.md: DISTRICTS.DAT 0x30).
pub const TYPE_BINARY_FILE: u32 = 0x30;
/// `KV2_DISTRICT_MAP_WORLD_ORIGIN` (unk_82FADED0; SendSetUpAllEventStartsMessage @0x82375A78 and
/// StuntManager::Prepare @0x8239CA70).
pub const DISTRICT_MAP_ORIGIN: [f32; 2] = [-4208.0, -3846.0];
/// `KV2_DISTRICT_MAP_WORLD_SIZE` (unk_82FAE140, same two sites).
pub const DISTRICT_MAP_SIZE: [f32; 2] = [8270.0, 6101.0];
/// `CgsWorld::KU_INVALID_WORLD_MAP_VALUE`.
pub const INVALID_MAP_VALUE: u8 = 255;
/// `BrnWorld::E_DISTRICT_VALID_COUNT` (BrnWorldRegion.h). UNCERTAIN on PC: the installed
/// DISTRICTS.DAT also holds values 18..=20 (measured), which the X360 enum does not name;
/// DistrictToCounty maps them to E_COUNTY_INVALID (None here) exactly as the decomp does.
pub const DISTRICT_VALID_COUNT: u8 = 18;

/// `CgsWorld::WorldMap2D` over DISTRICTS.DAT (CgsWorldMap2D.cpp).
#[derive(Debug, Clone)]
pub struct DistrictMap {
    pub width: u16,
    pub height: u16,
    pub values: Vec<u8>,
}
impl DistrictMap {
    pub fn load(inst: &assets::Install) -> Result<Self> {
        let file = inst.file_index("DISTRICTS.DAT").context("DISTRICTS.DAT missing")?;
        let id = *inst.ids_of_type(file, TYPE_BINARY_FILE)?.first().context("no district map resource")?;
        Self::parse(&inst.load(id, Some(file))?.main)
    }
    /// BinaryFileResource::GetData == `base + *(u32*)(base + 4)` (folded at @0x82375A80..88);
    /// WorldMap2D::Construct then reads u16 width, u16 height and the byte grid.
    pub fn parse(data: &[u8]) -> Result<Self> {
        let r = Rd(data);
        let at = r.u32(4)? as usize;
        let (width, height) = (r.u16(at)?, r.u16(at + 2)?);
        let n = width as usize * height as usize;
        ensure!(n > 0, "empty district map");
        Ok(Self { width, height, values: r.bytes(at + 4, n)?.to_vec() })
    }
    /// WorldMap2D::GetValue over the ground plane (x, z) (the console vperms (x, z) out of the
    /// trigger position @0x82375C20). 255 off the map.
    pub fn value(&self, p: Vec3) -> u8 {
        // The map grid stays in file coordinates; a turned world looks it up unturned.
        let p = assets::flip::vec3(p);
        let rx = (p.x - DISTRICT_MAP_ORIGIN[0]) / DISTRICT_MAP_SIZE[0];
        let ry = (p.z - DISTRICT_MAP_ORIGIN[1]) / DISTRICT_MAP_SIZE[1];
        // static_cast<int32_t> truncates toward zero, as `as i32` does.
        let (x, y) = ((rx * self.width as f32) as i32, (ry * self.height as f32) as i32);
        if x < 0 || x >= self.width as i32 || y < 0 || y >= self.height as i32 {
            return INVALID_MAP_VALUE;
        }
        self.values[y as usize * self.width as usize + x as usize]
    }
}

/// `BrnWorld::WorldRegion::DistrictToCounty` (BrnWorldRegion.cpp:15). None == E_COUNTY_INVALID.
pub fn district_to_county(district: u8) -> Option<u8> {
    Some(match district {
        0..=3 => 0,   // Ocean View, West Acres, Twin Bridges, Big Surf Beach -> Palm Bay Heights
        4..=6 => 1,   // Eastern Shore, Hillside Pass, Heartbreak Hills -> Silver Lake
        7..=10 => 2,  // Rockridge Cliffs, South Bay, Park Vale, Paradise Wharf -> Harbor Town
        11..=13 => 3, // Cristal Summit, Lone Peaks, Sunset Valley -> White Mountain
        14..=17 => 4, // Downtown, River City, Motor City, Waterfront -> Downtown Paradise
        _ => return None,
    })
}

/// SendSetUpAllEventStartsMessage, leg by leg: for every light trigger of every hull, pack
/// the id, keep it only when BOTH `GetStartDataForTrafficLight(id, false)` and `(id, true)` are
/// non-null (@0x82375BD4), position = the JUNCTION's `mPosition` (+0x110, not the trigger's),
/// county = DistrictToCounty(district map at the TRIGGER centre (x, z)). The trigger box,
/// grids, destinations and lane count are extra host data the console reads later from the same
/// records (ModeManager::GetStartDataForTrafficLight @0x82327310 passes `false`).
/// Not reproduced: the nearest AI section (needs AISectionsData::FindNearestAISection).
pub fn build_event_starts(j: &Junctions, districts: Option<&DistrictMap>) -> Vec<EventStart> {
    let mut out = Vec::new();
    for (h, hull) in j.hulls.iter().enumerate() {
        for (t, trig) in hull.light_triggers.iter().enumerate() {
            let id = light_trigger_id(h, t);
            let (Some(off), Some(on), Some(jb)) = (
                j.start_data_for_light_trigger(id, false),
                j.start_data_for_light_trigger(id, true),
                j.junction_for_light_trigger(id),
            ) else {
                continue; // the console's "WARNING: Missing event data for junction" arm
            };
            let county = districts.and_then(|d| district_to_county(d.value(trig.centre)));
            out.push(EventStart {
                light_trigger_id: id,
                junction_box_id: jb.id,
                event_junction_id: jb.event_junction_id,
                position: jb.position,
                trigger: BoxRegion { centre: trig.centre, half_extents: trig.half_extents(), rotation: trig.rotation() },
                grid: off.grid.clone(),
                online_grid: on.grid.clone(),
                destinations: off
                    .destinations
                    .iter()
                    .map(|&(landmark_id, difficulty)| Destination { landmark_id, difficulty })
                    .collect(),
                lanes: off.lanes,
                county,
            });
        }
    }
    out
}
