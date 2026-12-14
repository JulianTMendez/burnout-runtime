//! District plan: 128 m cells of the kept area typed from what stands there (building height, density, road
//! share, water nearby, the retail district), smoothed into contiguous districts.

use crate::audit::{Audit, ROAD};
use crate::raster::{distance, Raster};
use serde::Serialize;

pub const CELL: f32 = 128.0;

/// Retail district names (DISTRICTS.DAT values, `district_to_county` in bp_events).
pub const RETAIL: [&str; 18] = [
    "Ocean View", "West Acres", "Twin Bridges", "Big Surf Beach", "Eastern Shore", "Hillside Pass", "Heartbreak Hills",
    "Rockridge Cliffs", "South Bay", "Park Vale", "Paradise Wharf", "Cristal Summit", "Lone Peaks", "Sunset Valley",
    "Downtown", "River City", "Motor City", "Waterfront",
];

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, PartialOrd, Ord)]
#[serde(rename_all = "kebab-case")]
pub enum Kind {
    Downtown,
    Commercial,
    Residential,
    Industrial,
    Suburban,
}

impl Kind {
    pub const ALL: [Kind; 5] = [Kind::Downtown, Kind::Commercial, Kind::Residential, Kind::Industrial, Kind::Suburban];
    pub fn name(self) -> &'static str {
        match self {
            Kind::Downtown => "Downtown",
            Kind::Commercial => "Commercial strip",
            Kind::Residential => "Residential",
            Kind::Industrial => "Industrial / harbour",
            Kind::Suburban => "Suburban fringe",
        }
    }
    pub fn colour(self) -> [u8; 3] {
        match self {
            Kind::Downtown => [200, 60, 70],
            Kind::Commercial => [235, 160, 40],
            Kind::Residential => [90, 170, 90],
            Kind::Industrial => [90, 110, 170],
            Kind::Suburban => [190, 210, 130],
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize)]
pub struct CellStat {
    pub land: usize,
    pub road: f32,
    pub occupied: f32,
    pub height75: f32,
    pub water_dist: f32,
    pub retail: u8,
    /// Building instances (trees, poles and merged blocks left out): footprint-weighted mean height, building
    /// footprint per land area, and footprint shares of towers+offices, warehouses+industrial, houses, shops.
    pub mean_height: f32,
    pub coverage: f32,
    pub tall: f32,
    pub industrial: f32,
    pub houses: f32,
    pub shops: f32,
}

#[derive(Debug, Clone, Serialize)]
pub struct District {
    pub id: u32,
    pub kind: Kind,
    pub name: String,
    pub cells: usize,
    pub area_km2: f32,
    pub centre: [f32; 2],
    pub height75: f32,
}

pub struct Plan {
    pub kind: Raster<Option<Kind>>,
    pub district: Raster<u32>,
    pub districts: Vec<District>,
    pub stats: Raster<Option<CellStat>>,
}

impl Plan {
    pub fn kind_at(&self, x: f32, z: f32) -> Option<Kind> {
        self.kind.at(x, z).flatten()
    }
}

pub fn run(a: &Audit, retail: &bp_events::data::starts::DistrictMap) -> Plan {
    let r = &a.road;
    // Water / void: kept-area cells off the road with no ground and nothing rendered above.
    let mut void = Raster::like(r, false);
    for k in 0..r.v.len() {
        let c = r.centre(k % r.w, k / r.w);
        void.v[k] = a.kept_mask.at(c.x, c.y).unwrap_or(false) && r.v[k] & ROAD == 0 && a.ground.v[k].is_nan() && a.render_top.v[k].is_nan();
    }
    let water = distance(&void);
    let mut stats: Raster<Option<CellStat>> = Raster::new(r.x0, r.z0, r.x0 + r.w as f32 * r.cell, r.z0 + r.h as f32 * r.cell, CELL, None);
    let per = (CELL / r.cell) as usize;
    for cj in 0..stats.h {
        for ci in 0..stats.w {
            let c = stats.centre(ci, cj);
            if !a.kept_mask.at(c.x, c.y).unwrap_or(false) {
                continue;
            }
            let (mut land, mut road, mut occ, mut wd) = (0usize, 0usize, 0usize, f32::MAX);
            let mut hs = Vec::new();
            // Building heights over the lowest ground collision under them; where there is none (building interiors),
            // over the cell's 10th-percentile street level.
            let mut lows: Vec<f32> = Vec::new();
            for j in cj * per..((cj + 1) * per).min(r.h) {
                for i in ci * per..((ci + 1) * per).min(r.w) {
                    let g = a.ground_low.v[j * r.w + i];
                    if g.is_finite() {
                        lows.push(g);
                    }
                }
            }
            lows.sort_by(f32::total_cmp);
            let floor = lows.get(lows.len() / 10).copied().unwrap_or(f32::NAN);
            for j in cj * per..((cj + 1) * per).min(r.h) {
                for i in ci * per..((ci + 1) * per).min(r.w) {
                    let k = j * r.w + i;
                    wd = wd.min(water.v[k]);
                    if void.v[k] {
                        continue;
                    }
                    land += 1;
                    if r.v[k] & ROAD != 0 {
                        road += 1;
                    } else if a.occupied.v[k] || (a.ground.v[k].is_nan() && a.render_top.v[k] - floor > 2.5) {
                        occ += 1;
                        let base = if a.ground_low.v[k].is_finite() { a.ground_low.v[k].min(floor + 3.0) } else { floor };
                        let h = a.render_top.v[k] - base;
                        if h.is_finite() {
                            hs.push(h);
                        }
                    }
                }
            }
            if land * 4 < per * per {
                continue;
            }
            hs.sort_by(f32::total_cmp);
            let h75 = hs.get(hs.len() * 3 / 4).copied().unwrap_or(0.0);
            stats.set(ci, cj, Some(CellStat { land, road: road as f32 / land as f32, occupied: occ as f32 / land as f32, height75: h75, water_dist: wd, retail: retail.value(glam::Vec3::new(c.x, 0.0, c.y)), mean_height: 0.0, coverage: 0.0, tall: 0.0, industrial: 0.0, houses: 0.0, shops: 0.0 }));
        }
    }
    // Building mix per cell from the instances themselves.
    let mut acc: std::collections::HashMap<usize, [f32; 6]> = Default::default();
    for rec in &a.recs {
        if matches!(rec.reason, "merged-block" | "road-surface" | "over-road" | "tilted" | "prop") || rec.size[0].max(rec.size[1]) < 7.0 {
            continue;
        }
        // Height above the street: models reach below ground on slopes, so measure from the ground under the
        // footprint (lowest collision there, else the nearest road level) rather than from the model's base.
        let gl = a.ground_low.at(rec.pos[0], rec.pos[2]).filter(|g| g.is_finite());
        let street = gl.filter(|g| *g > rec.base && *g < rec.top).unwrap_or(rec.base);
        let h = rec.top - street;
        let cat = crate::audit::category(rec.size[0], rec.size[1], h);
        if !matches!(cat, "house" | "shop" | "apartment" | "office" | "tower" | "warehouse" | "industrial") {
            continue;
        }
        let Some((ci, cj)) = stats.ij(rec.pos[0], rec.pos[2]) else { continue };
        let area = rec.size[0] * rec.size[1];
        let e = acc.entry(cj * stats.w + ci).or_default();
        e[0] += area;
        e[1] += area * h;
        match cat {
            "tower" | "office" => e[2] += area,
            "warehouse" | "industrial" => e[3] += area,
            "house" => e[4] += area,
            "shop" => e[5] += area,
            _ => {}
        }
    }
    for (k, e) in acc {
        if let Some(st) = stats.v[k].as_mut() {
            let land = st.land as f32 * r.cell * r.cell;
            st.mean_height = e[1] / e[0].max(1.0);
            st.coverage = e[0] / land.max(1.0);
            st.tall = e[2] / e[0].max(1.0);
            st.industrial = e[3] / e[0].max(1.0);
            st.houses = e[4] / e[0].max(1.0);
            st.shops = e[5] / e[0].max(1.0);
        }
    }
    let mut kind: Raster<Option<Kind>> = Raster::like(&stats, None);
    for k in 0..stats.v.len() {
        let Some(s) = &stats.v[k] else { continue };
        let harbour_district = matches!(s.retail, 8 | 10 | 16 | 17);
        kind.v[k] = Some(if s.coverage < 0.04 {
            Kind::Suburban
        } else if s.industrial >= 0.35 || (harbour_district && s.water_dist < 200.0 && s.mean_height < 18.0) {
            Kind::Industrial
        } else if s.mean_height >= 28.0 {
            Kind::Downtown
        } else if s.mean_height >= 14.0 {
            Kind::Commercial
        } else {
            Kind::Residential
        });
    }
    // Majority smoothing: a cell takes the commonest kind of its 3x3 neighbourhood when that kind holds 5+ cells.
    for _ in 0..3 {
        let prev = kind.clone();
        for j in 0..kind.h {
            for i in 0..kind.w {
                if prev.get(i, j).is_none() {
                    continue;
                }
                let mut n = [0usize; 5];
                for dj in -1i32..=1 {
                    for di in -1i32..=1 {
                        let (x, y) = (i as i32 + di, j as i32 + dj);
                        if x >= 0 && y >= 0 && (x as usize) < kind.w && (y as usize) < kind.h {
                            if let Some(k) = prev.get(x as usize, y as usize) {
                                n[Kind::ALL.iter().position(|q| *q == k).unwrap()] += 1;
                            }
                        }
                    }
                }
                let (best, cnt) = n.iter().enumerate().max_by_key(|(_, c)| **c).map(|(b, c)| (b, *c)).unwrap();
                if cnt >= 4 {
                    kind.set(i, j, Some(Kind::ALL[best]));
                }
            }
        }
    }
    // Contiguous districts; small ones (under 6 cells, 0.1 km2) join their commonest neighbour.
    let mut district = Raster::like(&kind, u32::MAX);
    let mut districts = Vec::new();
    for j in 0..kind.h {
        for i in 0..kind.w {
            let Some(k) = kind.get(i, j) else { continue };
            if district.get(i, j) != u32::MAX {
                continue;
            }
            let id = districts.len() as u32;
            let mut stack = vec![(i, j)];
            let mut cells = Vec::new();
            while let Some((x, y)) = stack.pop() {
                if district.get(x, y) != u32::MAX || kind.get(x, y) != Some(k) {
                    continue;
                }
                district.set(x, y, id);
                cells.push((x, y));
                if x > 0 {
                    stack.push((x - 1, y));
                }
                if x + 1 < kind.w {
                    stack.push((x + 1, y));
                }
                if y > 0 {
                    stack.push((x, y - 1));
                }
                if y + 1 < kind.h {
                    stack.push((x, y + 1));
                }
            }
            let mut c = glam::Vec2::ZERO;
            let mut retail_n = [0usize; 19];
            let mut hs = Vec::new();
            for &(x, y) in &cells {
                c += kind.centre(x, y);
                if let Some(s) = stats.get(x, y) {
                    retail_n[(s.retail as usize).min(18)] += 1;
                    hs.push(s.height75);
                }
            }
            c /= cells.len() as f32;
            hs.sort_by(f32::total_cmp);
            let r = retail_n[..18].iter().enumerate().max_by_key(|(_, n)| **n).map(|(r, _)| r).unwrap_or(0);
            districts.push(District {
                id,
                kind: k,
                name: format!("{} {}", RETAIL[r], k.name()),
                cells: cells.len(),
                area_km2: cells.len() as f32 * CELL * CELL / 1e6,
                centre: c.to_array(),
                height75: hs.get(hs.len() * 3 / 4).copied().unwrap_or(0.0),
            });
        }
    }
    // Absorb small fragments into the neighbour district they touch most.
    for _ in 0..3 {
        let small: Vec<u32> = districts.iter().filter(|d| d.cells < 6 && d.cells > 0).map(|d| d.id).collect();
        for id in small {
            let mut touch = std::collections::HashMap::<u32, usize>::new();
            for j in 0..kind.h {
                for i in 0..kind.w {
                    if district.get(i, j) != id {
                        continue;
                    }
                    for (di, dj) in [(-1i32, 0i32), (1, 0), (0, -1), (0, 1)] {
                        let (x, y) = (i as i32 + di, j as i32 + dj);
                        if x >= 0 && y >= 0 && (x as usize) < kind.w && (y as usize) < kind.h {
                            let o = district.get(x as usize, y as usize);
                            if o != u32::MAX && o != id {
                                *touch.entry(o).or_default() += 1;
                            }
                        }
                    }
                }
            }
            if let Some((&to, _)) = touch.iter().max_by_key(|(_, n)| **n) {
                let to_kind = districts[to as usize].kind;
                let mut moved = 0;
                for k in 0..district.v.len() {
                    if district.v[k] == id {
                        district.v[k] = to;
                        kind.v[k] = Some(to_kind);
                        moved += 1;
                    }
                }
                districts[to as usize].cells += moved;
                districts[to as usize].area_km2 = districts[to as usize].cells as f32 * CELL * CELL / 1e6;
                districts[id as usize].cells = 0;
            }
        }
    }
    districts.retain(|d| d.cells > 0);
    Plan { kind, district, districts, stats }
}

impl Plan {
    /// District map over the audit picture's road layer: 4 m per pixel.
    pub fn picture(&self, a: &Audit, path: &std::path::Path) -> anyhow::Result<()> {
        let s = 2usize;
        let r = &a.road;
        let (w, h) = (r.w / s, r.h / s);
        let mut rgb = vec![255u8; w * h * 3];
        for j in 0..h {
            for i in 0..w {
                let (ri, rj) = (i * s, j * s);
                let c = r.centre(ri, rj);
                let k = (j * w + i) * 3;
                let col = if r.get(ri, rj) & ROAD != 0 {
                    [120, 120, 120]
                } else if let Some(kind) = self.kind_at(c.x, c.y) {
                    let base = kind.colour();
                    if a.occupied.get(ri, rj) { base.map(|v| (v as f32 * 0.6) as u8) } else { base }
                } else {
                    continue;
                };
                rgb[k..k + 3].copy_from_slice(&col);
            }
        }
        crate::raster::write_png(path, w, h, &rgb)
    }
}
