//! Layout: decides what happens to every movable structure and fills free land, then writes city overrides.
//!
//! Rules (in order):
//! 1. Everything the user deleted in Blender goes; outside the kept area the runtime drops it all.
//! 2. Movable structures and decor inside junction sightline zones or stunt/event buffers are removed.
//! 3. Movable structures that do not fit their district (a house downtown, a warehouse on a residential
//!    street) move to a fitting parcel in a district that wants them, when one exists.
//! 4. Free frontage parcels get copies of complete retail structures from the district's palette, facing the
//!    road, never the same structure twice within 60 m.
//! 5. Deep lots get trees; arterial gaps get streetlights; the biggest junctions get a landmark nearby.
//! 6. Roads that run out of the kept area end at a fence line with a collision wall.

use crate::audit::{Audit, Class, CollisionPlan, Group, AI_SURFACE, JUNCTION, ROAD, STRUCTURE, TRIGGER};
use crate::data::Data;
use crate::districts::{Kind, Plan};
use crate::raster::{distance, Geo, Raster, Xz};
use bp_world::city::{self, Added, CityOverrides, CollisionCopy, Mask, Moved, PropAdded, Wall};
use glam::{Mat4, Quat, Vec2, Vec3};
use serde::Serialize;
use std::collections::{BTreeMap, HashMap, HashSet};

/// Setback of building fronts from the road edge, per district.
fn setback(k: Kind) -> f32 {
    match k {
        Kind::Downtown => 6.5,
        Kind::Commercial => 8.0,
        Kind::Residential => 9.0,
        Kind::Industrial => 9.0,
        Kind::Suburban => 12.0,
    }
}

/// Structure categories a district builds with, and how much it wants each (relative weights).
fn palette(k: Kind) -> &'static [(&'static str, f32)] {
    match k {
        Kind::Downtown => &[("tower", 3.0), ("office", 3.0), ("apartment", 1.5), ("shop", 1.0)],
        Kind::Commercial => &[("shop", 3.0), ("office", 1.5), ("apartment", 1.5), ("warehouse", 0.5)],
        Kind::Residential => &[("house", 3.0), ("apartment", 2.0), ("shop", 0.7)],
        Kind::Industrial => &[("warehouse", 3.0), ("industrial", 2.5), ("low-structure", 1.5), ("shop", 0.3)],
        Kind::Suburban => &[("house", 3.0), ("shop", 0.8), ("low-structure", 0.8)],
    }
}

/// Height band of new structures per district: downtown builds big, the fringe stays low.
fn height_ok(k: Kind, h: f32) -> bool {
    match k {
        Kind::Downtown => h >= 20.0,
        Kind::Commercial => h >= 6.0,
        Kind::Residential => h <= 16.0,
        Kind::Industrial => true,
        Kind::Suburban => h <= 10.0,
    }
}

fn fits(k: Kind, cat: &str) -> bool {
    match cat {
        "pole" | "decor" | "wall-or-fence" | "low-structure" => true,
        _ => palette(k).iter().any(|(c, _)| *c == cat),
    }
}

/// Share of the free parcel cells a district fills with new structures (the rest stays open: lots, yards, parks).
fn fill_share(k: Kind) -> f32 {
    match k {
        Kind::Downtown => 0.65,
        Kind::Commercial => 0.55,
        Kind::Residential => 0.45,
        Kind::Industrial => 0.55,
        Kind::Suburban => 0.30,
    }
}

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
    fn f(&mut self) -> f32 {
        (self.next() >> 40) as f32 / (1u64 << 24) as f32
    }
}

/// A structure that can be copied (or moved): its frame, local box and front.
#[derive(Clone)]
struct Template {
    group: u32,
    sig: u64,
    cat: &'static str,
    members: Vec<u32>,
    frame: Mat4,
    /// Frame-local box.
    lo: Vec3,
    hi: Vec3,
    /// Frame-local outward normal of the front side (xz) and the world front-centre on the street.
    front_local: Vec3,
    pivot: Vec3,
    /// Width along the front, depth away from it, height.
    width: f32,
    depth: f32,
    height: f32,
    /// Lowest point above the ground under it (an upper part stands on something else).
    lift: f32,
    collision: CollisionPlan,
    owned: Vec<usize>,
}

#[derive(Serialize, Default)]
pub struct DistrictReport {
    pub name: String,
    pub kind: String,
    pub added: BTreeMap<String, usize>,
    pub moved_in: usize,
    pub moved_out: usize,
    pub removed_sightline: usize,
    pub trees: usize,
    pub lamps: usize,
    pub landmarks: Vec<String>,
}

#[derive(Serialize, Default)]
pub struct Report {
    pub removed_user_deleted: usize,
    pub removed_sightline: usize,
    pub relocated: Vec<serde_json::Value>,
    pub added: usize,
    pub trees: usize,
    pub lamps: usize,
    pub landmarks: Vec<serde_json::Value>,
    pub boundary_walls: usize,
    pub boundary_fences: usize,
    pub fence_spots: Vec<[f32; 3]>,
    pub districts: Vec<DistrictReport>,
    pub placements: Vec<serde_json::Value>,
}

pub struct Layout {
    pub ov: CityOverrides,
    pub report: Report,
    /// Footprints of every placed or moved structure (for validation and pictures): corners, base, kind of action.
    pub placed: Vec<([Vec2; 4], f32, &'static str)>,
}

fn frame_of(d: &Data, a: &Audit, g: &Group) -> Template {
    let m = d.matrix(g.frame);
    let (lo, hi) = (Vec3::from(g.lo), Vec3::from(g.hi));
    let c = (lo + hi) * 0.5;
    let (front_local, centre_local) = match g.front {
        0 => (Vec3::X, Vec3::new(hi.x, lo.y, c.z)),
        1 => (Vec3::Z, Vec3::new(c.x, lo.y, hi.z)),
        2 => (-Vec3::X, Vec3::new(lo.x, lo.y, c.z)),
        _ => (-Vec3::Z, Vec3::new(c.x, lo.y, lo.z)),
    };
    // Instances can be scaled differently per axis: each side takes its own axis' scale.
    let (ex, ez) = ((hi.x - lo.x) * m.x_axis.truncate().length(), (hi.z - lo.z) * m.z_axis.truncate().length());
    let (width, depth) = if g.front % 2 == 0 { (ez, ex) } else { (ex, ez) };
    let mut pivot = m.transform_point3(centre_local);
    // Ground level: the lowest ground under the whole structure (so a copy keeps its height off the ground).
    let mut low = f32::MAX;
    a.ground_low.convex_cells(&g.foot.map(Vec2::from), |i, j| {
        let y = a.ground_low.get(i, j);
        if y.is_finite() {
            low = low.min(y);
        }
    });
    pivot.y = if low < f32::MAX { low } else { g.base };
    let mut sig: u64 = 0xcbf29ce484222325;
    let mut ms: Vec<u64> = g.members.iter().map(|i| d.world.instances[*i as usize].model).collect();
    ms.sort_unstable();
    for x in ms {
        sig = (sig ^ x).wrapping_mul(0x100000001b3);
    }
    Template {
        group: g.id,
        sig,
        cat: g.cat,
        members: g.members.clone(),
        frame: m,
        lo,
        hi,
        front_local,
        pivot,
        width,
        depth,
        height: g.base + g.size[2] - pivot.y,
        lift: g.base - pivot.y,
        collision: g.collision,
        owned: g.owned.clone(),
    }
}

/// Fraction of a structure's box (frame-local, 1 m cells) covered by its triangles seen from above.
fn fill_ratio(d: &Data, t: &Template) -> f32 {
    let inv = t.frame.inverse();
    let scale = t.frame.x_axis.truncate().length().max(0.01);
    let cell = 1.0 / scale;
    let grid = Raster::new(t.lo.x, t.lo.z, t.hi.x, t.hi.z, cell, false);
    let geo = grid.geom();
    let mut hit = vec![false; geo.w * geo.h];
    for &i in &t.members {
        let ins = &d.world.instances[i as usize];
        let Some(g) = d.models.get(&ins.model) else { continue };
        let m = inv * d.matrix(i);
        for tri in &g.tris {
            let w = [m.transform_point3(tri[0]), m.transform_point3(tri[1]), m.transform_point3(tri[2])];
            geo.tri_cells(w, |a, b| hit[b * geo.w + a] = true);
        }
    }
    hit.iter().filter(|h| **h).count() as f32 / hit.len().max(1) as f32
}

/// World corners of a placement rectangle: front edge centred on `anchor`, extending `depth` along `away`.
fn rect(anchor: Vec2, away: Vec2, width: f32, depth: f32, margin: f32) -> [Vec2; 4] {
    let t = Vec2::new(-away.y, away.x);
    let (hw, f0, f1) = (width * 0.5 + margin, -margin, depth + margin);
    [anchor + t * hw + away * f0, anchor - t * hw + away * f0, anchor - t * hw + away * f1, anchor + t * hw + away * f1]
}

pub fn run(d: &Data, a: &Audit, p: &Plan) -> Layout {
    let geo: Geo = a.road.geom();
    let n = a.road.v.len();
    let mut report = Report::default();
    let mut ov = CityOverrides {
        format: city::FORMAT.into(),
        version: city::VERSION,
        instance_count: d.world.instances.len(),
        instance_checksum: city::instance_checksum(&d.world.instances),
        kept: Mask::from_bits(a.kept_mask.x0, a.kept_mask.z0, a.kept_mask.cell, a.kept_mask.w as u32, a.kept_mask.h as u32, &a.kept_mask.v),
        removed: Vec::new(),
        moved: Vec::new(),
        added: Vec::new(),
        pvs_free: Vec::new(),
        removed_units: Vec::new(),
        keep_always: Vec::new(),
        collision: Default::default(),
        props: Default::default(),
        spawn: None,
        custom: Vec::new(),
        custom_bin: None,
    };
    let kept_at = |x: f32, z: f32| a.kept_mask.at(x, z).unwrap_or(false);

    // ---- 1. what the user deleted inside the kept area, and units deleted entirely
    let kept_units: HashSet<u32> = d.kept.iter().map(|i| d.world.instances[*i as usize].unit).collect();
    let mut all_units: HashSet<u32> = HashSet::new();
    for (i, ins) in d.world.instances.iter().enumerate() {
        all_units.insert(ins.unit);
        if ins.stand_in_for.is_none() && !d.kept.contains(&(i as u32)) && kept_at(ins.position[0], ins.position[2]) && d.exported.contains(&(i as u32)) {
            ov.removed.push(i as u32);
        }
        // Never in the blend: the ten sea tiles (y -1.5). All stay: around the kept city they are its sea, and over
        // the cut area they turn it into open water behind the boundary instead of a void.
        if ins.stand_in_for.is_none() && !d.exported.contains(&(i as u32)) {
            ov.keep_always.push(i as u32);
        }
    }
    report.removed_user_deleted = ov.removed.len();
    if std::env::var_os("BP_CITY_DIAG").is_some() {
        let mut by_model: BTreeMap<u64, (usize, [f32; 3], u32)> = BTreeMap::new();
        for (i, ins) in d.world.instances.iter().enumerate() {
            if ins.stand_in_for.is_none() && !d.exported.contains(&(i as u32)) {
                let e = by_model.entry(ins.model).or_insert((0, ins.position, i as u32));
                e.0 += 1;
            }
        }
        eprintln!("non-exported complete instances: {} models", by_model.len());
        for (m, (n, p, i)) in by_model.iter().take(60) {
            eprintln!("  {m:016x} x{n} e.g. #{i} at ({:.0}, {:.1}, {:.0}) scale {:.2}", p[0], p[1], p[2], d.world.instances[*i as usize].scale);
        }
    }
    ov.removed_units = all_units.difference(&kept_units).copied().collect();
    ov.removed_units.sort_unstable();

    // ---- build rasters: where structures may stand
    let junction = distance(&Raster { x0: geo.x0, z0: geo.z0, cell: geo.cell, w: geo.w, h: geo.h, v: a.road.v.iter().map(|b| b & JUNCTION != 0).collect() });
    let trigger = distance(&Raster { x0: geo.x0, z0: geo.z0, cell: geo.cell, w: geo.w, h: geo.h, v: a.road.v.iter().map(|b| b & TRIGGER != 0).collect() });
    // Sightline zone: near a junction and close to the road (corners stay open at speed).
    let sight = |k: usize| junction.v[k] < 32.0 && a.road_dist.v[k] < 14.0;
    let free = a.free();
    let mut ok: Vec<bool> = (0..n).map(|k| free.v[k] && !sight(k) && trigger.v[k] >= 15.0).collect();
    let mut claimed = vec![false; n];
    let kind_at = |x: f32, z: f32| p.kind_at(x, z);
    let district_at = |x: f32, z: f32| p.district.at(x, z).filter(|d| *d != u32::MAX);
    let mut dreport: HashMap<u32, DistrictReport> = HashMap::new();
    for dd in &p.districts {
        dreport.insert(dd.id, DistrictReport { name: dd.name.clone(), kind: dd.kind.name().into(), ..Default::default() });
    }

    // Collision props words for generated boxes: the commonest wall and roof surfaces of the kept area.
    let mut wall_props: HashMap<u32, usize> = HashMap::new();
    let mut roof_props: HashMap<u32, usize> = HashMap::new();
    for pl in d.polys.iter().filter(|q| !q.ai && kept_at(q.centre.x, q.centre.z)) {
        let m = if pl.normal.y < 0.3 { &mut wall_props } else { &mut roof_props };
        *m.entry(pl.props).or_default() += 1;
    }
    let wall_word = wall_props.iter().max_by_key(|(_, c)| **c).map(|(p, _)| *p).unwrap_or(0x7FFF);
    let roof_word = roof_props.iter().max_by_key(|(_, c)| **c).map(|(p, _)| *p).unwrap_or(0x7FFF);

    // ---- templates: complete structures with a box-like shape, of building categories
    let mut templates: Vec<Template> = Vec::new();
    let mut seen_sig: HashSet<u64> = HashSet::new();
    for g in &a.groups {
        if !matches!(g.cat, "house" | "shop" | "apartment" | "office" | "tower" | "warehouse" | "industrial" | "low-structure") {
            continue;
        }
        if g.members.len() > 8 || g.size[0].max(g.size[1]) > 70.0 || g.size[0].min(g.size[1]) < 4.0 || g.road_dist > 40.0 {
            continue;
        }
        if g.members.iter().any(|i| d.models.get(&d.world.instances[*i as usize].model).is_none_or(|m| m.cutout > 0.3)) {
            continue;
        }
        let mut t = frame_of(d, a, g);
        if t.lift > 1.5 || t.lift < -12.0 || !seen_sig.insert(t.sig) || t.height < 3.5 || t.height > 140.0 {
            continue;
        }
        if fill_ratio(d, &t) < 0.75 {
            continue;
        }
        // Copies of locked structures never take their collision along (it is not separable): they get a box.
        if g.class == Class::Locked || t.collision == CollisionPlan::None {
            t.collision = CollisionPlan::Box;
            t.owned.clear();
        }
        templates.push(t);
    }
    let mut by_cat: BTreeMap<&str, Vec<usize>> = BTreeMap::new();
    for (k, t) in templates.iter().enumerate() {
        by_cat.entry(t.cat).or_default().push(k);
    }
    eprintln!("templates: {}", by_cat.iter().map(|(c, v)| format!("{c} {}", v.len())).collect::<Vec<_>>().join(", "));

    // Instances with a final matrix (moved or added) and the units to file additions under.
    let mut placed: Vec<([Vec2; 4], f32, &'static str)> = Vec::new();
    let mut sig_at: HashMap<u64, Vec<Vec2>> = HashMap::new();
    let mut rng = Rng(0x9E3779B97F4A7C15);
    let mut next_index = d.world.instances.len() as u32;
    let structure_counter = std::cell::Cell::new(0u32);
    let next_structure = || {
        structure_counter.set(structure_counter.get() + 1);
        structure_counter.get()
    };
    let unit_near = |x: f32, z: f32| -> u32 {
        let mut ids = Vec::new();
        d.world.query(x, z, 120.0, &mut ids);
        ids.into_iter()
            .filter(|i| d.kept.contains(i))
            .min_by(|i, j| {
                let (pi, pj) = (d.world.instances[*i as usize].position, d.world.instances[*j as usize].position);
                ((pi[0] - x).hypot(pi[2] - z)).total_cmp(&(pj[0] - x).hypot(pj[2] - z))
            })
            .map_or(0, |i| d.world.instances[i as usize].unit)
    };

    // The outward direction (away from the road) at a cell: the road-distance gradient.
    let away_at = |i: usize, j: usize| -> Vec2 {
        let dv = |a2: usize, b2: usize| a.road_dist.get(a2.min(geo.w - 1), b2.min(geo.h - 1));
        let gx = dv(i + 2, j) - dv(i.saturating_sub(2), j);
        let gz = dv(i, j + 2) - dv(i, j.saturating_sub(2));
        Vec2::new(gx, gz).normalize_or_zero()
    };
    // Ground stats over a rectangle: (cells, ok cells, min, max, render-ground mismatch cells).
    let survey = |r: &[Vec2; 4], ok: &[bool], claimed: &[bool]| -> (usize, usize, f32, f32) {
        let (mut nn, mut good, mut lo, mut hi) = (0usize, 0usize, f32::MAX, f32::MIN);
        geo.convex_cells(r, |i, j| {
            let k = j * geo.w + i;
            nn += 1;
            if ok[k] && !claimed[k] && (a.ground.v[k] - a.render_ground.v[k]).abs() < 0.6 {
                good += 1;
            }
            let g = a.ground.v[k];
            if g.is_finite() {
                lo = lo.min(g);
                hi = hi.max(g);
            }
        });
        (nn, good, lo, hi)
    };

    // Places a template at an anchor (front edge centre, xz) facing the road; returns the transform delta.
    let try_place = |t: &Template, anchor: Vec2, away: Vec2, ok: &[bool], claimed: &[bool], slope: f32| -> Option<(Mat4, [Vec2; 4], f32)> {
        let full = rect(anchor, away, t.width, t.depth, 1.0);
        let (nn, good, lo, hi) = survey(&full, ok, claimed);
        // 95% of the lot must be clean, and the footprint itself (no margin) entirely so.
        let (fnn, fgood, _, _) = survey(&rect(anchor, away, t.width, t.depth, 0.0), ok, claimed);
        if nn == 0 || good * 20 < nn * 19 || fgood < fnn || hi - lo > slope {
            return None;
        }
        let cur = t.frame.transform_vector3(t.front_local).truncate_y().normalize_or_zero();
        let want = -away;
        let (c3, w3) = (Vec3::new(cur.x, 0.0, cur.y), Vec3::new(want.x, 0.0, want.y));
        let q = if c3.dot(w3) < -0.999 { Quat::from_rotation_y(std::f32::consts::PI) } else { Quat::from_rotation_arc(c3, w3) };
        let target = Vec3::new(anchor.x, lo, anchor.y);
        let delta = Mat4::from_translation(target) * Mat4::from_quat(q) * Mat4::from_translation(-t.pivot);
        let r = rect(anchor, away, t.width, t.depth, 0.0);
        if std::env::var_os("BP_CITY_DIAG").is_some() {
            // The members' footprints after the move must lie inside the surveyed lot.
            for &i in &t.members {
                let g = &d.models[&d.world.instances[i as usize].model];
                let (f, _, _) = crate::audit::footprint(delta * d.matrix(i), g.lo, g.hi);
                let worst = f.iter().map(|p| {
                    let c = (r[0] + r[2]) * 0.5;
                    if crate::raster::inside_convex(&r, *p) { 0.0 } else { p.distance(c) }
                }).fold(0.0f32, f32::max);
                if worst > 0.0 {
                    eprintln!("member {i} of group {} leaves its lot: corner {:.1} m from the lot centre (lot {:.1} x {:.1}), corners {:?} lot {:?}", t.group, worst, t.width, t.depth, f, r);
                }
            }
        }
        Some((delta, r, lo))
    };

    // Applies a placement: claims cells, records instances and collision.
    #[allow(clippy::too_many_arguments)]
    fn commit(
        d: &Data,
        t: &Template,
        delta: Mat4,
        r: [Vec2; 4],
        base: f32,
        moving: bool,
        ov: &mut CityOverrides,
        claimed: &mut [bool],
        geo: &Geo,
        next_index: &mut u32,
        unit: u32,
        walls: (u32, u32),
        structure: u32,
    ) {
        // The lot plus a 3 m gap all round.
        let c = (r[0] + r[1] + r[2] + r[3]) * 0.25;
        let grown = r.map(|p| p + (p - c).normalize_or_zero() * 3.0);
        geo.convex_cells(&grown, |i, j| claimed[j * geo.w + i] = true);
        for &i in &t.members {
            let m = delta * d.matrix(i);
            if moving {
                ov.moved.push(Moved { idx: i, matrix: m.to_cols_array(), structure });
                ov.pvs_free.push(i);
            } else {
                ov.added.push(Added { src: i, matrix: m.to_cols_array(), unit, structure });
                ov.pvs_free.push(*next_index);
                *next_index += 1;
            }
        }
        match t.collision {
            CollisionPlan::Owned => {
                ov.collision.copies.push(CollisionCopy { polys: t.owned.iter().map(|k| d.polys[*k].r).collect(), delta: delta.to_cols_array() });
                if moving {
                    ov.collision.drop.extend(t.owned.iter().map(|k| d.polys[*k].r));
                }
            }
            CollisionPlan::Box => box_collision(ov, r, base - 1.0, base + t.height.min(60.0), walls),
            _ => {}
        }
    }

    // ---- 2. & 3. movable structures: sightline removals and district relocations
    let mut relocate: Vec<usize> = Vec::new();
    for (gk, g) in a.groups.iter().enumerate() {
        if !matches!(g.class, Class::Movable | Class::Decor) {
            continue;
        }
        let f = g.foot.map(Vec2::from);
        let c = (f[0] + f[2]) * 0.5;
        let mut blocks = false;
        geo.convex_cells(&f, |i, j| {
            let k = j * geo.w + i;
            if sight(k) || trigger.v[k] < 15.0 {
                blocks = true;
            }
        });
        let tall = g.size[2] > 1.2 && g.cat != "pole";
        if blocks && tall {
            ov.removed.extend(&g.members);
            if g.collision == CollisionPlan::Owned {
                ov.collision.drop.extend(g.owned.iter().map(|k| d.polys[*k].r));
            }
            report.removed_sightline += 1;
            if let Some(dr) = district_at(c.x, c.y).and_then(|id| dreport.get_mut(&id)) {
                dr.removed_sightline += 1;
            }
            // The vacated lot can take something else, set back properly.
            geo.convex_cells(&f, |i, j| {
                let k = j * geo.w + i;
                ok[k] = !sight(k) && a.road_dist.v[k] > 6.0 && trigger.v[k] >= 15.0 && a.ground.v[k].is_finite();
            });
            continue;
        }
        if g.class == Class::Movable && kind_at(c.x, c.y).is_some_and(|k| !fits(k, g.cat)) {
            relocate.push(gk);
        }
        // What stays claims its lot.
        geo.convex_cells(&f, |i, j| claimed[j * geo.w + i] = true);
    }

    // Frontage anchors per district kind: free cells at the setback line, in raster order with jitter.
    let mut anchors: Vec<(usize, usize, Kind)> = Vec::new();
    for j in (0..geo.h).step_by(2) {
        for i in (0..geo.w).step_by(2) {
            let k = j * geo.w + i;
            if !ok[k] {
                continue;
            }
            let c = geo.centre(i, j);
            let Some(kind) = kind_at(c.x, c.y) else { continue };
            let s = setback(kind);
            // Fronts at the setback line, or up to 12 m further back behind a forecourt.
            let rd = a.road_dist.v[k];
            if rd >= s - 1.0 && rd <= s + 12.0 && (rd - s).rem_euclid(4.0) < 2.0 {
                anchors.push((i, j, kind));
            }
        }
    }
    // Shuffle so placements do not sweep the map in one direction.
    for x in (1..anchors.len()).rev() {
        let y = (rng.next() % (x as u64 + 1)) as usize;
        anchors.swap(x, y);
    }
    let slope_of = |k: Kind| if k == Kind::Downtown { 1.5 } else { 2.5 };
    if std::env::var_os("BP_CITY_DIAG").is_some() {
        let mut per: BTreeMap<Kind, usize> = BTreeMap::new();
        for x in &anchors {
            *per.entry(x.2).or_default() += 1;
        }
        eprintln!("anchors {per:?}, ok cells {}", ok.iter().filter(|b| **b).count());
        // How deep is free land behind each anchor, and how wide along it.
        let mut hist = [0usize; 6];
        let mut fails = [0usize; 3];
        for &(i, j, kind) in anchors.iter().take(3000) {
            let c = geo.centre(i, j);
            let away = away_at(i, j);
            let mut depth = 0.0;
            while depth < 60.0 {
                let q = c + away * (depth + 2.0);
                if !geo.ij(q.x, q.y).is_some_and(|(a2, b2)| ok[b2 * geo.w + a2]) {
                    break;
                }
                depth += 2.0;
            }
            hist[((depth / 10.0) as usize).min(5)] += 1;
            let r = rect(c, away, 12.0, 12.0, 2.0);
            let (nn, good, lo, hi) = survey(&r, &ok, &claimed);
            if good < nn {
                fails[0] += 1;
            } else if hi - lo > slope_of(kind) {
                fails[1] += 1;
            } else {
                fails[2] += 1;
            }
        }
        eprintln!("free depth behind anchors (0-10, 10-20, ... m): {hist:?}; 12x12 lot: [not free, too steep, fits] {fails:?}");
    }

    // Relocations first: each mismatched structure looks for the nearest fitting anchor (within 1.5 km).
    for gk in relocate {
        let g = &a.groups[gk];
        let mut t = frame_of(d, a, g);
        if g.collision == CollisionPlan::None {
            t.collision = CollisionPlan::Box;
        }
        let f = g.foot.map(Vec2::from);
        let from = (f[0] + f[2]) * 0.5;
        let mut best: Option<(f32, Mat4, [Vec2; 4], f32, Vec2)> = None;
        for &(i, j, kind) in &anchors {
            if !fits(kind, g.cat) {
                continue;
            }
            let c = geo.centre(i, j);
            let dist = c.distance(from);
            if dist > 1500.0 || best.as_ref().is_some_and(|b| b.0 <= dist) {
                continue;
            }
            let away = away_at(i, j);
            if away == Vec2::ZERO {
                continue;
            }
            if let Some((delta, r, base)) = try_place(&t, c, away, &ok, &claimed, slope_of(kind)) {
                best = Some((dist, delta, r, base, c));
            }
        }
        if let Some((_, delta, r, base, c)) = best {
            // Vacate: the old collision goes (copied to the new place by `commit`), the old lot reopens.
            commit(d, &t, delta, r, base, true, &mut ov, &mut claimed, &geo, &mut next_index, 0, (wall_word, roof_word), next_structure());
            geo.convex_cells(&f, |i, j| claimed[j * geo.w + i] = false);
            placed.push((r, base, "moved"));
            sig_at.entry(t.sig).or_default().push(c);
            report.relocated.push(serde_json::json!({"group": g.id, "cat": g.cat, "from": from.to_array(), "to": c.to_array(), "y": base,
                "from_district": district_at(from.x, from.y).map(|i| dreport[&i].name.clone()), "to_district": district_at(c.x, c.y).map(|i| dreport[&i].name.clone())}));
            if let Some(dr) = district_at(from.x, from.y).and_then(|id| dreport.get_mut(&id)) {
                dr.moved_out += 1;
            }
            if let Some(dr) = district_at(c.x, c.y).and_then(|id| dreport.get_mut(&id)) {
                dr.moved_in += 1;
            }
        }
    }

    // ---- 5a. landmarks: the biggest junctions get a tall, unique structure within 160 m
    let mut junctions: Vec<(f32, Vec2)> = d
        .ai
        .iter()
        .filter(|s| s.flags & 0x10 != 0)
        .map(|s| {
            let c = s.corners.iter().copied().sum::<Vec2>() * 0.25;
            let area = (s.corners[2] - s.corners[0]).perp_dot(s.corners[3] - s.corners[1]).abs() * 0.5;
            (area, c)
        })
        .filter(|(_, c)| kept_at(c.x, c.y))
        .collect();
    junctions.sort_by(|x, y| y.0.total_cmp(&x.0));
    let mut tall: Vec<usize> = (0..templates.len()).filter(|k| templates[*k].height >= 20.0 && sig_at.get(&templates[*k].sig).is_none()).collect();
    tall.sort_by(|x, y| templates[*y].height.total_cmp(&templates[*x].height));
    let mut landmark_spots: Vec<Vec2> = Vec::new();
    for (_, jc) in junctions.iter().take(40) {
        if landmark_spots.len() >= 8 || landmark_spots.iter().any(|q| q.distance(*jc) < 500.0) {
            continue;
        }
        let mut done = false;
        for &(i, j, kind) in &anchors {
            let c = geo.centre(i, j);
            if c.distance(*jc) > 250.0 || claimed[j * geo.w + i] || kind == Kind::Suburban {
                continue;
            }
            let away = away_at(i, j);
            for (n2, &tk) in tall.iter().enumerate() {
                let t = &templates[tk];
                if let Some((delta, r, base)) = try_place(t, c, away, &ok, &claimed, 2.5) {
                    let unit = unit_near(c.x, c.y);
                    commit(d, t, delta, r, base, false, &mut ov, &mut claimed, &geo, &mut next_index, unit, (wall_word, roof_word), next_structure());
                    placed.push((r, base, "landmark"));
                    sig_at.entry(t.sig).or_default().push(c);
                    landmark_spots.push(*jc);
                    let name = district_at(c.x, c.y).map(|id| dreport[&id].name.clone()).unwrap_or_default();
                    report.landmarks.push(serde_json::json!({"junction": jc.to_array(), "at": c.to_array(), "y": base, "height_m": t.height, "template_group": t.group, "district": name}));
                    if let Some(dr) = district_at(c.x, c.y).and_then(|id| dreport.get_mut(&id)) {
                        dr.landmarks.push(format!("{:.0} m {} near junction ({:.0}, {:.0})", t.height, t.cat, jc.x, jc.y));
                    }
                    tall.remove(n2);
                    done = true;
                    break;
                }
            }
            if done {
                break;
            }
        }
    }

    // ---- 4. new structures on free frontage, by district palette
    let mut free_cells: HashMap<Kind, usize> = HashMap::new();
    for j in 0..geo.h {
        for i in 0..geo.w {
            if ok[j * geo.w + i] {
                let c = geo.centre(i, j);
                if let Some(k) = kind_at(c.x, c.y) {
                    *free_cells.entry(k).or_default() += 1;
                }
            }
        }
    }
    let mut used_cells: HashMap<Kind, f32> = HashMap::new();
    for &(i, j, kind) in &anchors {
        let k = j * geo.w + i;
        if claimed[k] || !ok[k] {
            continue;
        }
        let budget = free_cells.get(&kind).copied().unwrap_or(0) as f32 * fill_share(kind) * geo.cell * geo.cell;
        if used_cells.get(&kind).copied().unwrap_or(0.0) >= budget {
            continue;
        }
        let c = geo.centre(i, j);
        let away = away_at(i, j);
        if away == Vec2::ZERO {
            continue;
        }
        // Weighted category order for this spot, then templates of each category, biggest first with jitter.
        let pal = palette(kind);
        let mut cats: Vec<(&str, f32)> = pal.iter().map(|(c2, w)| (*c2, w * (0.5 + rng.f()))).collect();
        cats.sort_by(|x, y| y.1.total_cmp(&x.1));
        let mut done = false;
        'cats: for (cat, _) in cats {
            let Some(list) = by_cat.get(cat) else { continue };
            let mut order: Vec<(f32, usize)> = list.iter().map(|&tk| (templates[tk].width * templates[tk].depth * (0.6 + rng.f()), tk)).collect();
            order.sort_by(|x, y| y.0.total_cmp(&x.0));
            for &(_, tk) in order.iter().take(40) {
                let t = &templates[tk];
                if !height_ok(kind, t.height) {
                    continue;
                }
                if sig_at.get(&t.sig).is_some_and(|v| v.iter().any(|q| q.distance(c) < 60.0)) {
                    continue;
                }
                if let Some((delta, r, base)) = try_place(t, c, away, &ok, &claimed, slope_of(kind)) {
                    let unit = unit_near(c.x, c.y);
                    commit(d, t, delta, r, base, false, &mut ov, &mut claimed, &geo, &mut next_index, unit, (wall_word, roof_word), next_structure());
                    placed.push((r, base, "added"));
                    sig_at.entry(t.sig).or_default().push(c);
                    *used_cells.entry(kind).or_default() += t.width * t.depth;
                    report.added += 1;
                    report.placements.push(serde_json::json!({"cat": t.cat, "at": c.to_array(), "y": base, "height": t.height, "template_group": t.group, "kind": kind.name(), "collision": t.collision}));
                    if let Some(dr) = district_at(c.x, c.y).and_then(|id| dreport.get_mut(&id)) {
                        *dr.added.entry(t.cat.to_string()).or_default() += 1;
                    }
                    done = true;
                    break 'cats;
                }
            }
        }
        let _ = done;
    }

    // ---- 5b. trees in deep free lots (not downtown cores), as copies of retail trees with a trunk collider
    let tree_models: Vec<&crate::audit::Rec> = a
        .recs
        .iter()
        .filter(|r| {
            let g = d.models.get(&d.world.instances[r.idx as usize].model);
            // A tree: mostly foliage cards, 5-22 m tall, a roughly round crown centred on the trunk (the origin).
            let round = r.size[0].max(r.size[1]) < 1.6 * r.size[0].min(r.size[1]);
            let centred = g.is_some_and(|g| ((g.lo + g.hi) * 0.5).truncate_y().length() < 1.0);
            g.is_some_and(|g| g.cutout > 0.6) && round && centred && r.size[2] > 5.0 && r.size[2] < 22.0 && r.size[0].max(r.size[1]) < 14.0 && r.size[0].max(r.size[1]) > 3.0 && r.reason != "merged-block"
        })
        .collect();
    let mut tree_kinds: Vec<&crate::audit::Rec> = Vec::new();
    let mut tseen = HashSet::new();
    for r in &tree_models {
        if tseen.insert(r.model.clone()) {
            tree_kinds.push(r);
        }
    }
    eprintln!("tree models: {}", tree_kinds.len());
    let mut trees: Vec<Vec2> = Vec::new();
    if !tree_kinds.is_empty() {
        for j in (0..geo.h).step_by(5) {
            for i in (0..geo.w).step_by(5) {
                let k = j * geo.w + i;
                if !ok[k] || claimed[k] || a.road_dist.v[k] < 14.0 {
                    continue;
                }
                let c = geo.centre(i, j) + Vec2::new(rng.f() - 0.5, rng.f() - 0.5) * 6.0;
                let Some(kind) = kind_at(c.x, c.y) else { continue };
                let spacing = match kind {
                    Kind::Downtown => 22.0,
                    Kind::Industrial => 30.0,
                    Kind::Commercial => 14.0,
                    _ => 10.0,
                };
                if rng.f() < 0.25 || trees.iter().rev().take(400).any(|q| q.distance(c) < spacing) {
                    continue;
                }
                let r = tree_kinds[(rng.next() % tree_kinds.len() as u64) as usize];
                // The 5 m trunk spot must be clean, level ground; the tree sits on its lowest point.
                let spot = [c + Vec2::new(-2.5, -2.5), c + Vec2::new(2.5, -2.5), c + Vec2::new(2.5, 2.5), c + Vec2::new(-2.5, 2.5)];
                let (sn, sg, slo, shi) = survey(&spot, &ok, &claimed);
                if sn == 0 || sg < sn || shi - slo > 0.8 {
                    continue;
                }
                let g = slo;
                let m = d.matrix(r.idx);
                let pos = Vec3::from(r.pos);
                // The trunk base (the model's lowest point) goes 0.3 m into the ground.
                let delta = Mat4::from_translation(Vec3::new(c.x, g - 0.3, c.y)) * Mat4::from_rotation_y(rng.f() * 6.283) * Mat4::from_translation(-Vec3::new(pos.x, r.base, pos.z));
                let unit = unit_near(c.x, c.y);
                ov.added.push(Added { src: r.idx, matrix: (delta * m).to_cols_array(), unit, structure: next_structure() });
                ov.pvs_free.push(next_index);
                next_index += 1;
                let h = 0.35;
                box_collision(&mut ov, [c + Vec2::new(-h, -h), c + Vec2::new(h, -h), c + Vec2::new(h, h), c + Vec2::new(-h, h)], g - 0.5, g + 3.0, (wall_word, roof_word));
                geo.convex_cells(&[c + Vec2::new(-3.0, -3.0), c + Vec2::new(3.0, -3.0), c + Vec2::new(3.0, 3.0), c + Vec2::new(-3.0, 3.0)], |i2, j2| claimed[j2 * geo.w + i2] = true);
                trees.push(c);
                if let Some(dr) = district_at(c.x, c.y).and_then(|id| dreport.get_mut(&id)) {
                    dr.trees += 1;
                }
            }
        }
    }
    report.trees = trees.len();

    // ---- 5c. streetlights: fill gaps over 40 m along road edges with copies of the retail type-53 lamp
    const LAMP: u32 = 53;
    let lamps: Vec<(usize, &bp_world::props::PropPlacement)> = d.props.placements.iter().enumerate().filter(|(_, q)| q.type_id == LAMP).collect();
    if let Some(&(src, _)) = lamps.iter().find(|(_, q)| kept_at(q.matrix[12], q.matrix[14])) {
        // Which way the arm points: the lamp-local axis (+z or -z) that faces the road, by majority.
        let mut vote = 0i32;
        for (_, q) in &lamps {
            if !kept_at(q.matrix[12], q.matrix[14]) {
                continue;
            }
            let Some((i, j)) = geo.ij(q.matrix[12], q.matrix[14]) else { continue };
            let toward = -away_at(i, j);
            let z = Vec2::new(q.matrix[8], q.matrix[10]).normalize_or_zero();
            vote += if z.dot(toward) > 0.0 { 1 } else { -1 };
        }
        let sign = if vote >= 0 { 1.0 } else { -1.0 };
        let mut existing: Vec<Vec2> = lamps.iter().map(|(_, q)| Vec2::new(q.matrix[12], q.matrix[14])).collect();
        let mut grid: HashMap<(i32, i32), Vec<Vec2>> = HashMap::new();
        let key = |p: Vec2| ((p.x / 40.0).floor() as i32, (p.y / 40.0).floor() as i32);
        for p in existing.drain(..) {
            grid.entry(key(p)).or_default().push(p);
        }
        let near = |grid: &HashMap<(i32, i32), Vec<Vec2>>, p: Vec2, r: f32| {
            let (kx, kz) = key(p);
            (kx - 1..=kx + 1).any(|x| (kz - 1..=kz + 1).any(|z| grid.get(&(x, z)).is_some_and(|v| v.iter().any(|q| q.distance(p) < r))))
        };
        let src_m = Mat4::from_cols_array(&d.props.placements[src].matrix);
        let src_scale = src_m.x_axis.truncate().length();
        for j in (0..geo.h).step_by(2) {
            for i in (0..geo.w).step_by(2) {
                let k = j * geo.w + i;
                let rd = a.road_dist.v[k];
                if !(2.0..=3.5).contains(&rd) || a.road.v[k] & (ROAD | TRIGGER | STRUCTURE) != 0 || claimed[k] || a.occupied.v[k] || junction.v[k] < 14.0 {
                    continue;
                }
                let c = geo.centre(i, j);
                if !kept_at(c.x, c.y) || near(&grid, c, 40.0) {
                    continue;
                }
                // Only along roads the player drives: the nearest road cell must be AI road surface.
                let toward = -away_at(i, j);
                let probe = c + toward * (rd + 1.0);
                if !a.road.at(probe.x, probe.y).is_some_and(|b| b & AI_SURFACE != 0) {
                    continue;
                }
                let Some(g) = a.ground.at(c.x, c.y).filter(|y| y.is_finite() && (*y - a.render_ground.at(c.x, c.y).unwrap_or(f32::NAN)).abs() < 0.5) else { continue };
                let zdir = Vec3::new(toward.x, 0.0, toward.y) * sign;
                let xdir = Vec3::Y.cross(zdir).normalize();
                let m = Mat4::from_cols((xdir * src_scale).extend(0.0), (Vec3::Y * src_scale).extend(0.0), (zdir * src_scale).extend(0.0), Vec3::new(c.x, g, c.y).extend(1.0));
                ov.props.added.push(PropAdded { src: src as u32, matrix: m.to_cols_array() });
                grid.entry(key(c)).or_default().push(c);
                report.lamps += 1;
                if let Some(dr) = district_at(c.x, c.y).and_then(|id| dreport.get_mut(&id)) {
                    dr.lamps += 1;
                }
            }
        }
    }

    // ---- 6. boundary: where a road leaves the kept area, a wall across it (and fence panels to see it by)
    let km = &a.kept_mask;
    let mut walls = 0usize;
    let mut fences = 0usize;
    let fence = d.props.placements.iter().position(|q| q.type_id == 22);
    for j in 0..km.h {
        for i in 0..km.w {
            if !km.get(i, j) {
                continue;
            }
            for (di, dj) in [(1i32, 0i32), (-1, 0), (0, 1), (0, -1)] {
                let (x, y) = (i as i32 + di, j as i32 + dj);
                let outside = x < 0 || y < 0 || x as usize >= km.w || y as usize >= km.h || !km.get(x as usize, y as usize);
                if !outside {
                    continue;
                }
                // The shared edge of the two 16 m cells.
                let c = km.centre(i, j);
                let h = km.cell * 0.5;
                let (e0, e1) = match (di, dj) {
                    (1, 0) => (Vec2::new(c.x + h, c.y - h), Vec2::new(c.x + h, c.y + h)),
                    (-1, 0) => (Vec2::new(c.x - h, c.y - h), Vec2::new(c.x - h, c.y + h)),
                    (0, 1) => (Vec2::new(c.x - h, c.y + h), Vec2::new(c.x + h, c.y + h)),
                    _ => (Vec2::new(c.x - h, c.y - h), Vec2::new(c.x + h, c.y - h)),
                };
                // Height range from the ground and roads just inside.
                let (mut lo, mut hi, mut road) = (f32::MAX, f32::MIN, false);
                for s in 0..=8 {
                    let q = e0 + (e1 - e0) * (s as f32 / 8.0) - Vec2::new(di as f32, dj as f32) * 2.0;
                    if let Some(k) = geo.ij(q.x, q.y).map(|(a2, b2)| b2 * geo.w + a2) {
                        for y in [a.ground.v[k], a.road_y.v[k]] {
                            if y.is_finite() {
                                lo = lo.min(y);
                                hi = hi.max(y);
                            }
                        }
                        road |= a.road.v[k] & AI_SURFACE != 0;
                    }
                }
                if lo > hi {
                    continue;
                }
                let corners = [[e0.x, lo - 2.0, e0.y], [e1.x, lo - 2.0, e1.y], [e1.x, hi + 4.0, e1.y], [e0.x, hi + 4.0, e0.y]];
                ov.collision.walls.push(Wall { corners, props: wall_word });
                walls += 1;
                if road {
                    if let Some(f) = fence {
                        let src_m = Mat4::from_cols_array(&d.props.placements[f].matrix);
                        let s = src_m.x_axis.truncate().length();
                        let dir = (e1 - e0).normalize();
                        let xdir = Vec3::new(dir.x, 0.0, dir.y);
                        let zdir = xdir.cross(Vec3::Y);
                        for t in [0.25f32, 0.75] {
                            let q = e0 + (e1 - e0) * t - Vec2::new(di as f32, dj as f32) * 1.0;
                            let m = Mat4::from_cols((xdir * s).extend(0.0), (Vec3::Y * s).extend(0.0), (zdir * s).extend(0.0), Vec3::new(q.x, hi, q.y).extend(1.0));
                            ov.props.added.push(PropAdded { src: f as u32, matrix: m.to_cols_array() });
                            fences += 1;
                            if fences % 2 == 0 {
                                report.fence_spots.push([q.x, hi, q.y]);
                            }
                        }
                    }
                }
            }
        }
    }
    report.boundary_walls = walls;
    report.boundary_fences = fences;

    // ---- spawn: the viewer's default downtown start or the retail player start when kept (no override then),
    // else a plain road section (real road collision under its middle) nearest the main downtown district
    let (sp, sd) = d.triggers.player_start;
    let viewer_default = kept_at(2040.0, -1060.0) && a.road.at(2040.0, -1060.0).is_some_and(|b| b & AI_SURFACE != 0);
    ov.spawn = if viewer_default {
        None
    } else if kept_at(sp.x, sp.z) {
        Some((sp.to_array(), sd.to_array()))
    } else {
        let centre = p.districts.iter().filter(|x| x.kind == Kind::Downtown).max_by_key(|x| x.cells).map_or(Vec2::ZERO, |x| Vec2::from(x.centre));
        let mut best: Option<(f32, Vec3, Vec3)> = None;
        for s in &d.ai {
            let c = s.corners.iter().copied().sum::<Vec2>() * 0.25;
            if s.flags & 0x51 != 0 || !kept_at(c.x, c.y) || s.portals.len() != 2 || !a.road.at(c.x, c.y).is_some_and(|b| b & AI_SURFACE != 0) {
                continue;
            }
            let dist = c.distance(centre);
            if best.as_ref().is_none_or(|b| dist < b.0) {
                let (p0, p1) = (s.portals[0].position, s.portals[1].position);
                let y = a.road_y.at(c.x, c.y).filter(|y| y.is_finite()).unwrap_or((p0.y + p1.y) * 0.5);
                best = Some((dist, Vec3::new(c.x, y + 1.0, c.y), (p1 - p0).normalize_or_zero()));
            }
        }
        best.map(|(_, p2, d2)| (p2.to_array(), d2.to_array()))
    };

    let mut ds: Vec<DistrictReport> = dreport.into_values().collect();
    ds.sort_by(|x, y| x.name.cmp(&y.name));
    report.districts = ds;
    ov.pvs_free.sort_unstable();
    ov.pvs_free.dedup();
    eprintln!(
        "layout: {} user-deleted removed, {} sightline removals, {} relocated, {} added, {} landmarks, {} trees, {} lamps, {} boundary walls",
        report.removed_user_deleted, report.removed_sightline, report.relocated.len(), report.added, report.landmarks.len(), report.trees, report.lamps, report.boundary_walls
    );
    Layout { ov, report, placed }
}

/// Four walls and a roof around a world rectangle (corners in order), between heights `y0` and `y1`.
fn box_collision(ov: &mut CityOverrides, r: [Vec2; 4], y0: f32, y1: f32, (wall, roof): (u32, u32)) {
    for k in 0..4 {
        let (a, b) = (r[k], r[(k + 1) % 4]);
        ov.collision.walls.push(Wall { corners: [[a.x, y0, a.y], [b.x, y0, b.y], [b.x, y1, b.y], [a.x, y1, a.y]], props: wall });
    }
    ov.collision.walls.push(Wall { corners: r.map(|p| [p.x, y1, p.y]), props: roof });
}
