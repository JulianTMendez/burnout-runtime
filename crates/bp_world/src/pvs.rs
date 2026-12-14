//! The world's potentially-visible set: which track units the console keeps resident (and so draws) around the
//! player. Evidence: `BrnWorld::PVSModule::Update` (0x822EE050), `CgsSceneManager::ZoneList`/`Zone`
//! (`GetFirstZoneForPoint` 0x822BADA8, `IsPointInZone` 0x822BAB60) and `WorldEntityModule::UpdateStream`
//! (0x822F9740), which feeds every zone of the PVS reply to the world graphics streamer.
//!
//! `PVS.BNDL` holds one `ZoneList` resource (type 0xB000): the zones are convex 2D polygons on the ground plane
//! (x, z), each with a 64-bit id whose low half is the track unit number and a list of neighbouring zones.

use assets::Install;

pub const TYPE_ZONE_LIST: u32 = 0xB000;
const ZONE_STRIDE: usize = 0x30;
const NEIGHBOUR_STRIDE: usize = 0x10;
const POINT_STRIDE: usize = 0x10;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Neighbour {
    /// Index into `ZoneList::zones`.
    pub zone: u32,
    /// `Neighbour::E_NEIGHBOURFLAG_RENDER` = 1, `E_NEIGHBOURFLAG_IMMEDIATE` = 2.
    pub flags: u32,
}

#[derive(Debug, Clone)]
pub struct Zone {
    pub id: u64,
    /// The zone's track unit number (low half of the id).
    pub unit: u32,
    pub points: Vec<[f32; 2]>,
    pub safe: Vec<Neighbour>,
    pub unsafe_: Vec<Neighbour>,
}

impl Zone {
    /// `Zone::IsPointInZone`: inside iff the point is on one consistent side of every edge.
    pub fn contains(&self, x: f32, z: f32) -> bool {
        let n = self.points.len();
        let (mut left, mut right) = (0, 0);
        for i in 0..n {
            let (a, b) = (self.points[i], self.points[(i + 1) % n]);
            let dot = (x - a[0]) * -(b[1] - a[1]) + (z - a[1]) * (b[0] - a[0]);
            if dot < 0.0 {
                left += 1;
            } else if dot > 0.0 {
                right += 1;
            }
        }
        left == 0 || right == 0
    }
}

pub struct ZoneList {
    pub zones: Vec<Zone>,
}

fn u32_at(b: &[u8], at: usize) -> Option<u32> {
    b.get(at..at + 4).map(|s| u32::from_le_bytes(s.try_into().unwrap()))
}

fn i16_at(b: &[u8], at: usize) -> Option<i16> {
    b.get(at..at + 2).map(|s| i16::from_le_bytes(s.try_into().unwrap()))
}

fn f32_at(b: &[u8], at: usize) -> Option<f32> {
    u32_at(b, at).map(f32::from_bits)
}

impl ZoneList {
    /// Parses the resource's main block (the PC bundle keeps the console's layout with 32-bit, block-relative
    /// pointers): header { points, zones, zonePointStarts, zonePointCounts, totalZones, totalPoints }, zones of
    /// 0x30 bytes { points, safe, unsafe, pad, id u64, type s16, numPoints s16, numSafe s16, numUnsafe s16 },
    /// neighbours of 0x10 bytes { zone pointer, flags }, points of 0x10 bytes (x, z, pad, pad).
    pub fn parse(b: &[u8]) -> Option<Self> {
        let zones_at = u32_at(b, 4)? as usize;
        let total = u32_at(b, 0x10)? as usize;
        let neighbours = |at: usize, n: usize| -> Option<Vec<Neighbour>> {
            (0..n)
                .map(|k| {
                    let p = u32_at(b, at + k * NEIGHBOUR_STRIDE)? as usize;
                    let index = p.checked_sub(zones_at)? / ZONE_STRIDE;
                    (index < total).then(|| Neighbour { zone: index as u32, flags: u32_at(b, at + k * NEIGHBOUR_STRIDE + 4).unwrap_or(0) })
                })
                .collect()
        };
        let mut zones = Vec::with_capacity(total);
        for i in 0..total {
            let o = zones_at + i * ZONE_STRIDE;
            let (points, safe, unsafe_) = (u32_at(b, o)? as usize, u32_at(b, o + 4)? as usize, u32_at(b, o + 8)? as usize);
            let id = u64::from(u32_at(b, o + 0x10)?) | u64::from(u32_at(b, o + 0x14)?) << 32;
            let (num_points, num_safe, num_unsafe) = (i16_at(b, o + 0x1A)?, i16_at(b, o + 0x1C)?, i16_at(b, o + 0x1E)?);
            if num_points < 0 || num_safe < 0 || num_unsafe < 0 {
                return None;
            }
            let pts = (0..num_points as usize)
                .map(|k| {
                    let (x, z) = crate::flip::xz(f32_at(b, points + k * POINT_STRIDE)?, f32_at(b, points + k * POINT_STRIDE + 4)?);
                    Some([x, z])
                })
                .collect::<Option<Vec<_>>>()?;
            zones.push(Zone {
                id,
                unit: id as u32,
                points: pts,
                safe: if num_safe > 0 { neighbours(safe, num_safe as usize)? } else { Vec::new() },
                unsafe_: if num_unsafe > 0 { neighbours(unsafe_, num_unsafe as usize)? } else { Vec::new() },
            });
        }
        Some(ZoneList { zones })
    }

    /// Reads `PVS.BNDL` of the install.
    pub fn load(inst: &Install) -> Option<Self> {
        let file = inst.file_index("PVS.BNDL")?;
        let id = *inst.ids_of_type(file, TYPE_ZONE_LIST).ok()?.first()?;
        Self::parse(&inst.load(id, Some(file)).ok()?.main)
    }

    /// `ZoneList::GetFirstZoneForPoint`: the hint zone, then its neighbours, then every zone in order.
    pub fn first_zone_for_point(&self, x: f32, z: f32, hint: Option<usize>) -> Option<usize> {
        if let Some(h) = hint.and_then(|h| self.zones.get(h).map(|zone| (h, zone))) {
            if h.1.contains(x, z) {
                return Some(h.0);
            }
            for n in h.1.safe.iter().chain(&h.1.unsafe_) {
                if self.zones[n.zone as usize].contains(x, z) {
                    return Some(n.zone as usize);
                }
            }
        }
        self.zones.iter().position(|zone| zone.contains(x, z))
    }

    /// The PVS answer for a query in zone `centre`: the zone itself, then its safe and unsafe neighbours.
    pub fn visible_from(&self, centre: usize) -> Visible {
        let zone = &self.zones[centre];
        let mut units = vec![zone.unit];
        units.extend(zone.safe.iter().chain(&zone.unsafe_).map(|n| self.zones[n.zone as usize].unit));
        Visible { centre_zone: centre, centre: zone.unit, units }
    }
}

/// The set of track units resident around the player.
#[derive(Debug, Clone, Default)]
pub struct Visible {
    /// Index of the player's zone in the list (the next query's search hint).
    pub centre_zone: usize,
    /// The player's track unit.
    pub centre: u32,
    /// Every resident track unit, the player's first.
    pub units: Vec<u32>,
}

impl Visible {
    pub fn is_resident(&self, unit: u32) -> bool {
        self.units.contains(&unit)
    }

    /// Whether an instance of the world is drawn. Real instances are drawn when their unit is resident. The
    /// backdrop stand-ins of the player's own unit (`WorldEntityModule::LoadBackdropForZone`) are drawn while the
    /// unit they represent is not resident (`UpdateBackdropSceneEntities`); a stand-in that names no unit
    /// (0xFFFF) always is. Stand-ins of any other unit are never in the scene.
    pub fn draws(&self, unit: u32, stand_in_for: Option<u32>) -> bool {
        match stand_in_for {
            None => self.is_resident(unit),
            Some(real) => unit == self.centre && (real == 0xFFFF || !self.is_resident(real)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square(id: u64, x: f32, z: f32, neighbours: &[(u32, u32)]) -> Zone {
        Zone { id, unit: id as u32, points: vec![[x, z], [x, z + 10.0], [x + 10.0, z + 10.0], [x + 10.0, z]], safe: vec![], unsafe_: neighbours.iter().map(|&(zone, flags)| Neighbour { zone, flags }).collect() }
    }

    #[test]
    fn a_point_is_found_by_hint_neighbour_and_scan() {
        let list = ZoneList { zones: vec![square(5, 0.0, 0.0, &[(1, 1)]), square(6, 10.0, 0.0, &[(0, 1)]), square(7, 50.0, 0.0, &[])] };
        assert_eq!(list.first_zone_for_point(5.0, 5.0, Some(0)), Some(0));
        assert_eq!(list.first_zone_for_point(15.0, 5.0, Some(0)), Some(1));
        assert_eq!(list.first_zone_for_point(55.0, 5.0, Some(0)), Some(2));
        assert_eq!(list.first_zone_for_point(55.0, 5.0, None), Some(2));
        assert_eq!(list.first_zone_for_point(500.0, 5.0, None), None);
    }

    #[test]
    fn stand_ins_are_drawn_only_from_the_players_unit_and_only_for_units_that_are_not_resident() {
        let v = Visible { centre_zone: 0, centre: 5, units: vec![5, 6] };
        assert!(v.draws(5, None) && v.draws(6, None) && !v.draws(7, None));
        assert!(v.draws(5, Some(9)), "stand-in for a unit that is not resident");
        assert!(!v.draws(5, Some(6)), "its real unit is resident");
        assert!(v.draws(5, Some(0xFFFF)));
        assert!(!v.draws(6, Some(9)), "only the player's unit lists backdrops");
    }

    /// Against the retail install, when present: 369 zones, each four-cornered, every neighbour a real zone.
    #[test]
    fn retail_zone_list_parses() {
        let root = std::path::Path::new("D:/Games/Burnout Paradise");
        if !root.join("PVS.BNDL").exists() {
            return;
        }
        let inst = Install::open(root).unwrap();
        let list = ZoneList::load(&inst).expect("PVS.BNDL");
        assert_eq!(list.zones.len(), 369);
        assert!(list.zones.iter().all(|z| z.points.len() == 4));
        assert_eq!(list.zones[0].unit, 0x7c);
        let at = list.first_zone_for_point(-4300.0, -3800.0, None).expect("a point inside zone 0");
        assert_eq!(at, 0);
        let v = list.visible_from(at);
        assert_eq!(v.centre, 0x7c);
        assert!(v.units.len() > 9, "the centre and its neighbours: {:?}", v.units);
    }
}
