//! Audit of the kept city: road mask, protected (locked) instances, structures (overlapping instances that
//! move as one) with the collision they own, ground under them, and the kept-area mask.

use crate::data::Data;
use crate::raster::{distance, Raster, Xz};
use glam::{Mat4, Vec2, Vec3};
use serde::Serialize;
use std::collections::{HashMap, HashSet};

pub const CELL: f32 = 2.0;
/// Road mask bits.
pub const ROAD: u8 = 1;
pub const JUNCTION: u8 = 2;
pub const SHORTCUT: u8 = 4;
pub const TRIGGER: u8 = 8;
pub const AI_SURFACE: u8 = 16;
/// Inside a tunnel / overpass / bridge / warehouse / overhead-object / alley region: what stands there stays.
pub const STRUCTURE: u8 = 32;

/// `GenericRegion` kinds (BrnTrigger::GenericRegion::RegionType) that must stay clear: services (junkyard, bike,
/// gas, body, paint, car park), signature takedowns, jumps, smashes, signature crashes, Picture Paradise, ramps.
fn keep_clear(kind: u8) -> bool {
    matches!(kind, 0..=6 | 8..=11 | 19 | 32..)
}
/// Structure regions: tunnel, overpass, bridge, warehouse, large overhead object, narrow alley.
fn structure(kind: u8) -> bool {
    (20..=25).contains(&kind)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize)]
#[serde(rename_all = "kebab-case")]
pub enum Class {
    /// Tilted, over 150 m, carries road surface, stands over a road, touches an event/stunt trigger, or has
    /// collision that cannot be separated from its neighbours.
    Locked,
    /// Duplicates a dynamic prop placement (moved through the prop edits instead).
    Prop,
    /// A structure that can be vacated and placed elsewhere with its collision.
    Movable,
    /// Small decoration (under 3.5 m, under 12 m across).
    Decor,
}

#[derive(Debug, Clone, Serialize)]
pub struct Rec {
    pub idx: u32,
    pub model: String,
    pub unit: u32,
    pub class: Class,
    pub reason: &'static str,
    pub cat: &'static str,
    /// Structure the instance belongs to (`u32::MAX`: none, it is locked on its own).
    pub group: u32,
    /// Footprint size (model x, model z, metres after scale) and height.
    pub size: [f32; 3],
    pub pos: [f32; 3],
    /// Yaw of the model's +x axis (radians, atan2(z, x)).
    pub yaw: f32,
    /// Lowest and highest point of the model (world y).
    pub base: f32,
    pub top: f32,
}

/// How a structure's collision follows it when it moves.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "kebab-case")]
pub enum CollisionPlan {
    /// Locked: nothing changes.
    Keep,
    /// The polygons it owns are dropped and copied to the new place.
    Owned,
    /// It has no wall collision now; a box is generated at the new place.
    Box,
    /// Small decoration without collision.
    None,
}

/// Overlapping instances that form one structure (moved, removed and copied as a unit).
#[derive(Debug, Clone, Serialize)]
pub struct Group {
    pub id: u32,
    pub members: Vec<u32>,
    /// The member whose transform is the structure's frame.
    pub frame: u32,
    /// Box of all members in the frame's model space.
    pub lo: [f32; 3],
    pub hi: [f32; 3],
    pub foot: [[f32; 2]; 4],
    pub size: [f32; 3],
    pub base: f32,
    pub class: Class,
    pub reason: &'static str,
    pub collision: CollisionPlan,
    pub cat: &'static str,
    #[serde(skip)]
    pub owned: Vec<usize>,
    pub owned_count: usize,
    pub coverage: f32,
    pub near: usize,
    /// Side of the frame box facing the nearest road (0 +x, 1 +z, 2 -x, 3 -z) and the distance to it.
    pub front: u8,
    pub road_dist: f32,
}

pub struct Audit {
    pub road: Raster<u8>,
    pub render_top: Raster<f32>,
    pub road_y: Raster<f32>,
    pub road_dist: Raster<f32>,
    pub ground: Raster<f32>,
    /// Lowest upward-facing collision (the street level under roofs that have collision).
    pub ground_low: Raster<f32>,
    pub render_ground: Raster<f32>,
    pub occupied: Raster<bool>,
    pub kept_mask: Raster<bool>,
    pub recs: Vec<Rec>,
    pub groups: Vec<Group>,
    /// The footprint (four xz corners) of every kept instance.
    pub foot: HashMap<u32, [Vec2; 4]>,
}

/// World footprint corners and y range of an instance from its model box.
pub fn footprint(m: Mat4, lo: Vec3, hi: Vec3) -> ([Vec2; 4], f32, f32) {
    let c = [Vec3::new(lo.x, lo.y, lo.z), Vec3::new(hi.x, lo.y, lo.z), Vec3::new(hi.x, lo.y, hi.z), Vec3::new(lo.x, lo.y, hi.z)];
    let f = c.map(|p| m.transform_point3(p).truncate_y());
    let (a, b) = (m.transform_point3(lo).y, m.transform_point3(hi).y);
    (f, a.min(b), a.max(b))
}

pub fn category(sx: f32, sz: f32, h: f32) -> &'static str {
    let (a, b) = (sx.max(sz), sx.min(sz));
    let area = sx * sz;
    if a < 2.0 && h > 3.0 {
        return "pole";
    }
    if h < 3.5 {
        return if a < 12.0 { "decor" } else { "low-structure" };
    }
    if a > 3.5 * b && b < 6.0 {
        "wall-or-fence"
    } else if h > 45.0 {
        "tower"
    } else if h > 20.0 {
        if area > 1500.0 { "tower" } else { "office" }
    } else if area > 1200.0 && h < 16.0 {
        "warehouse"
    } else if h > 11.0 {
        "apartment"
    } else if area < 220.0 {
        "house"
    } else if area < 700.0 {
        "shop"
    } else {
        "industrial"
    }
}

pub fn run(d: &Data) -> Audit {
    // ---- bounds of the kept area
    let (mut lo, mut hi) = (Vec2::splat(f32::MAX), Vec2::splat(f32::MIN));
    for &i in &d.kept {
        let p = Vec3::from(d.world.instances[i as usize].position).truncate_y();
        lo = lo.min(p);
        hi = hi.max(p);
    }
    let (lo, hi) = (lo - Vec2::splat(300.0), hi + Vec2::splat(300.0));
    let mut road = Raster::new(lo.x, lo.y, hi.x, hi.y, CELL, 0u8);
    let mut road_y = Raster::like(&road, f32::NAN);
    eprintln!("audit raster {} x {} at {} m", road.w, road.h, CELL);

    // ---- road mask: AI section footprints and flat road-tagged collision
    for s in &d.ai {
        let mut bits = ROAD;
        if s.flags & 0x10 != 0 {
            bits |= JUNCTION;
        }
        if s.flags & 0x40 != 0 {
            bits |= SHORTCUT;
        }
        road.geom().convex_cells(&s.corners, |i, j| road.v[j * road.w + i] |= bits);
    }
    for p in d.polys.iter().filter(|p| p.ai && p.normal.y > 0.7) {
        for t in &p.tris {
            let y = (t[0].y + t[1].y + t[2].y) / 3.0;
            road.geom().tri_cells(*t, |i, j| {
                let k = j * road.w + i;
                road.v[k] |= ROAD | AI_SURFACE;
                if road_y.v[k].is_nan() || y > road_y.v[k] {
                    road_y.v[k] = y;
                }
            });
        }
    }
    // Trigger volumes (landmarks, stunts, services, jumps, smashes) stay clear; structure regions lock what is in them.
    let mut boxes: Vec<(&bp_events::catalog::BoxRegion, u8)> = Vec::new();
    for l in &d.triggers.landmarks {
        boxes.extend(l.regions.iter().map(|r| (r, TRIGGER)));
    }
    for s in &d.triggers.signature_stunts {
        boxes.extend(s.regions.iter().map(|r| (r, TRIGGER)));
    }
    for g in &d.triggers.generic_regions {
        if keep_clear(g.kind) {
            boxes.push((&g.region, TRIGGER));
        } else if structure(g.kind) {
            boxes.push((&g.region, STRUCTURE));
        }
    }
    for (b, bit) in boxes {
        let e = b.half_extents;
        let c = [Vec3::new(-e.x, 0.0, -e.z), Vec3::new(e.x, 0.0, -e.z), Vec3::new(e.x, 0.0, e.z), Vec3::new(-e.x, 0.0, e.z)];
        let poly = c.map(|p| (b.centre + b.rotation * p).truncate_y());
        road.geom().convex_cells(&poly, |i, j| road.v[j * road.w + i] |= bit);
    }
    let road_dist = distance(&Raster { x0: road.x0, z0: road.z0, cell: road.cell, w: road.w, h: road.h, v: road.v.iter().map(|b| b & ROAD != 0).collect() });

    // ---- spatial hash of collision polygons by centre
    let mut pgrid: HashMap<(i32, i32), Vec<usize>> = HashMap::new();
    let key = |x: f32, z: f32| ((x / 16.0).floor() as i32, (z / 16.0).floor() as i32);
    for (k, p) in d.polys.iter().enumerate() {
        if p.centre.x >= lo.x && p.centre.x <= hi.x && p.centre.z >= lo.y && p.centre.z <= hi.y {
            pgrid.entry(key(p.centre.x, p.centre.z)).or_default().push(k);
        }
    }

    // ---- prop duplicates (the runtime suppresses static instances matching a prop placement exactly)
    let prop_keys: HashSet<(u64, u32, u32, u32)> = d
        .props
        .placements
        .iter()
        .filter_map(|p| p.model.map(|m| (m, p.matrix[12].to_bits(), p.matrix[13].to_bits(), p.matrix[14].to_bits())))
        .collect();

    // ---- per instance: footprint and locking reasons
    let mut recs = Vec::new();
    let mut foot = HashMap::new();
    let mut kept: Vec<u32> = d.kept.iter().copied().collect();
    kept.sort_unstable();
    for &i in &kept {
        let ins = &d.world.instances[i as usize];
        let Some(g) = d.models.get(&ins.model) else { continue };
        let m = d.matrix(i);
        let (f, y0, y1) = footprint(m, g.lo, g.hi);
        foot.insert(i, f);
        let size = [f[0].distance(f[1]), f[1].distance(f[2]), y1 - y0];
        let up = m.y_axis.truncate().normalize_or_zero();
        let xa = m.x_axis.truncate();
        let radius = g.radius * ins.scale;
        // Road surface carried by the model: near-flat triangles lying on the road mask at road height.
        let mut road_area = 0.0;
        if radius <= 150.0 && up.y > 0.98 {
            for t in &g.tris {
                let w = [m.transform_point3(t[0]), m.transform_point3(t[1]), m.transform_point3(t[2])];
                let n = (w[1] - w[0]).cross(w[2] - w[0]);
                let area = n.length() * 0.5;
                if area < 0.05 || n.normalize().y.abs() < 0.85 {
                    continue;
                }
                let c = (w[0] + w[1] + w[2]) / 3.0;
                if let Some((ci, cj)) = road.ij(c.x, c.z) {
                    let k = cj * road.w + ci;
                    if road.v[k] & ROAD != 0 && (road_y.v[k].is_nan() || (c.y - road_y.v[k]).abs() < 0.6) {
                        road_area += area;
                    }
                }
            }
        }
        let (mut cells, mut on_road, mut on_trigger, mut on_structure) = (0usize, 0usize, 0usize, 0usize);
        road.convex_cells(&f, |ci, cj| {
            cells += 1;
            let b = road.get(ci, cj);
            on_road += (b & AI_SURFACE != 0) as usize;
            on_trigger += (b & TRIGGER != 0) as usize;
            on_structure += (b & STRUCTURE != 0) as usize;
        });
        let fc = (f[0] + f[1] + f[2] + f[3]) * 0.25;
        let centre_road = road.at(fc.x, fc.y).is_some_and(|b| b & AI_SURFACE != 0);
        let reason = if up.y < 0.98 {
            "tilted"
        } else if radius > 150.0 {
            "merged-block"
        } else if road_area > 8.0 {
            "road-surface"
        } else if centre_road || (cells > 0 && on_road * 4 >= cells) {
            "over-road"
        } else if on_trigger > 0 {
            "trigger"
        } else if on_structure > 0 {
            "structure-region"
        } else if prop_keys.contains(&(ins.model, ins.position[0].to_bits(), ins.position[1].to_bits(), ins.position[2].to_bits())) {
            "prop"
        } else {
            ""
        };
        recs.push(Rec {
            idx: i,
            model: format!("{:016x}", ins.model),
            unit: ins.unit,
            class: match reason {
                "" => Class::Movable,
                "prop" => Class::Prop,
                _ => Class::Locked,
            },
            reason,
            cat: category(size[0], size[1], size[2]),
            group: u32::MAX,
            size,
            pos: ins.position,
            yaw: xa.z.atan2(xa.x),
            base: y0,
            top: y1,
        });
    }

    // ---- structures: instances whose footprints overlap by 30% of the smaller one (a tower and its top,
    // rooftop details, signs). Trigger- and structure-region-locked instances join so they lock their structure.
    let groupable = |r: &Rec| matches!(r.reason, "" | "trigger" | "structure-region");
    let mut cell_ids: HashMap<(usize, usize), Vec<usize>> = HashMap::new();
    let mut ncells = vec![0usize; recs.len()];
    for (k, r) in recs.iter().enumerate().filter(|(_, r)| groupable(r)) {
        road.convex_cells(&foot[&r.idx], |i, j| {
            cell_ids.entry((i, j)).or_default().push(k);
            ncells[k] += 1;
        });
        if ncells[k] == 0 {
            if let Some(c) = road.ij(r.pos[0], r.pos[2]) {
                cell_ids.entry(c).or_default().push(k);
                ncells[k] = 1;
            }
        }
    }
    let mut shared: HashMap<(usize, usize), usize> = HashMap::new();
    for ids in cell_ids.values() {
        for (a, &x) in ids.iter().enumerate() {
            for &y in &ids[a + 1..] {
                *shared.entry((x.min(y), x.max(y))).or_default() += 1;
            }
        }
    }
    let mut parent: Vec<usize> = (0..recs.len()).collect();
    fn root(p: &mut [usize], mut x: usize) -> usize {
        while p[x] != x {
            p[x] = p[p[x]];
            x = p[x];
        }
        x
    }
    for (&(a, b), &n) in &shared {
        if n * 10 >= ncells[a].min(ncells[b]).max(1) * 3 {
            let (ra, rb) = (root(&mut parent, a), root(&mut parent, b));
            parent[ra] = rb;
        }
    }
    let mut members: HashMap<usize, Vec<usize>> = HashMap::new();
    for k in 0..recs.len() {
        if groupable(&recs[k]) {
            let r = root(&mut parent, k);
            members.entry(r).or_default().push(k);
        }
    }
    let mut roots: Vec<usize> = members.keys().copied().collect();
    roots.sort_unstable();

    let mut groups = Vec::new();
    let mut owners: HashMap<usize, u32> = HashMap::new();
    for root_k in roots {
        let ks = &members[&root_k];
        let gid = groups.len() as u32;
        let area = |k: usize| recs[k].size[0] * recs[k].size[1];
        let frame_k = *ks.iter().max_by(|a, b| area(**a).total_cmp(&area(**b))).unwrap();
        let fm = d.matrix(recs[frame_k].idx);
        let inv = fm.inverse();
        let (mut glo, mut ghi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
        for &k in ks {
            recs[k].group = gid;
            let g = &d.models[&d.world.instances[recs[k].idx as usize].model];
            let m = d.matrix(recs[k].idx);
            for c in 0..8 {
                let p = Vec3::new(if c & 1 == 0 { g.lo.x } else { g.hi.x }, if c & 2 == 0 { g.lo.y } else { g.hi.y }, if c & 4 == 0 { g.lo.z } else { g.hi.z });
                let l = inv.transform_point3(m.transform_point3(p));
                glo = glo.min(l);
                ghi = ghi.max(l);
            }
        }
        let scale = fm.x_axis.truncate().length().max(0.01);
        let (gf, y0, y1) = footprint(fm, glo, ghi);
        let size = [gf[0].distance(gf[1]), gf[1].distance(gf[2]), y1 - y0];
        // Owned collision: polygons wholly inside the structure box (walls may reach 3 m below it to meet sloping
        // ground). Flat road polygons never belong to a structure.
        let slack = 0.75 / scale;
        let (bl, bh) = (glo - Vec3::new(slack, 3.0 / scale, slack), ghi + Vec3::splat(slack));
        let (fx0, fx1) = (gf.iter().map(|p| p.x).fold(f32::MAX, f32::min), gf.iter().map(|p| p.x).fold(f32::MIN, f32::max));
        let (fz0, fz1) = (gf.iter().map(|p| p.y).fold(f32::MAX, f32::min), gf.iter().map(|p| p.y).fold(f32::MIN, f32::max));
        let (k0, k1) = (key(fx0 - 16.0, fz0 - 16.0), key(fx1 + 16.0, fz1 + 16.0));
        let mut mine = Vec::new();
        let mut near = 0usize;
        let (mut olo, mut ohi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
        for cx in k0.0..=k1.0 {
            for cz in k0.1..=k1.1 {
                for &k in pgrid.get(&(cx, cz)).into_iter().flatten() {
                    let p = &d.polys[k];
                    // Road-tagged polygons belong to a structure only when every triangle is a wall.
                    if p.ai && p.tris.iter().any(|t| (t[1] - t[0]).cross(t[2] - t[0]).normalize_or_zero().y.abs() > 0.5) {
                        continue;
                    }
                    // Steep collision of any owner within the structure's box: walls a car would hit.
                    if p.normal.y < 0.7 && p.hi.x >= fx0 - 1.0 && p.lo.x <= fx1 + 1.0 && p.hi.z >= fz0 - 1.0 && p.lo.z <= fz1 + 1.0 && p.lo.y < y1 && p.hi.y > y0 - 3.0 {
                        near += 1;
                    }
                    let all_in = p.tris.iter().flatten().all(|v| {
                        let l = inv.transform_point3(*v);
                        l.cmpge(bl).all() && l.cmple(bh).all()
                    });
                    if all_in {
                        for v in p.tris.iter().flatten() {
                            let l = inv.transform_point3(*v);
                            olo = olo.min(l);
                            ohi = ohi.max(l);
                        }
                        mine.push(k);
                    }
                }
            }
        }
        let ext = (ghi - glo).max(Vec3::splat(0.01));
        let coverage = if mine.is_empty() { 0.0 } else { (((ohi.x - olo.x) / ext.x).min(1.0) * ((ohi.z - olo.z) / ext.z).min(1.0)).max(0.0) };
        for &k in &mine {
            if let Some(prev) = owners.insert(k, gid) {
                if prev != gid {
                    owners.insert(k, u32::MAX);
                }
            }
        }
        let locked_member = ks.iter().find(|k| recs[**k].class == Class::Locked).map(|k| recs[*k].reason);
        let small = size[2] < 3.5 && size[0].max(size[1]) < 12.0;
        let (class, reason, collision) = if let Some(r) = locked_member {
            (Class::Locked, r, CollisionPlan::Keep)
        } else if small {
            (Class::Decor, "", if mine.is_empty() { CollisionPlan::None } else { CollisionPlan::Owned })
        } else if coverage >= 0.5 {
            (Class::Movable, "", CollisionPlan::Owned)
        } else if near == 0 {
            // No wall collision anywhere at the structure (cars pass through it today): it moves with a generated box.
            (Class::Movable, "", CollisionPlan::Box)
        } else {
            (Class::Locked, "block-collision", CollisionPlan::Keep)
        };
        groups.push(Group {
            id: gid,
            members: ks.iter().map(|k| recs[*k].idx).collect(),
            frame: recs[frame_k].idx,
            lo: glo.to_array(),
            hi: ghi.to_array(),
            foot: gf.map(|p| p.to_array()),
            size,
            base: y0,
            class,
            reason,
            collision,
            cat: category(size[0], size[1], size[2]),
            owned_count: mine.len(),
            owned: mine,
            coverage,
            near,
            front: 0,
            road_dist: f32::MAX,
        });
    }
    // Collision claimed by two structures is ambiguous: both stay.
    for g in groups.iter_mut() {
        let n = g.owned.iter().filter(|k| owners.get(k) == Some(&u32::MAX)).count();
        if n * 10 > g.owned.len().max(1) && g.class != Class::Locked {
            g.class = Class::Locked;
            g.reason = "shared-collision";
            g.collision = CollisionPlan::Keep;
        }
        if g.class == Class::Locked {
            g.owned.clear();
        }
    }
    let movable_polys: HashSet<usize> = groups.iter().flat_map(|g| g.owned.iter().copied()).collect();

    // ---- ground: highest upward-facing collision not owned by a movable structure; render ground from locked models
    let mut ground = Raster::like(&road, f32::NAN);
    let mut ground_low = Raster::like(&road, f32::NAN);
    for (k, p) in d.polys.iter().enumerate() {
        if p.normal.y < 0.5 || movable_polys.contains(&k) || p.centre.x < lo.x || p.centre.x > hi.x || p.centre.z < lo.y || p.centre.z > hi.y {
            continue;
        }
        for t in &p.tris {
            let plane = (t[1] - t[0]).cross(t[2] - t[0]);
            ground.geom().tri_cells(*t, |i, j| {
                let c = ground.centre(i, j);
                let y = if plane.y.abs() > 1e-6 { t[0].y - (plane.x * (c.x - t[0].x) + plane.z * (c.y - t[0].z)) / plane.y } else { t[0].y };
                let k = j * ground.w + i;
                if ground.v[k].is_nan() || y > ground.v[k] {
                    ground.v[k] = y;
                }
                if ground_low.v[k].is_nan() || y < ground_low.v[k] {
                    ground_low.v[k] = y;
                }
            });
        }
    }
    fn is_locked(r: &Rec, groups: &[Group]) -> bool {
        r.class != Class::Prop && (r.group == u32::MAX || groups[r.group as usize].class == Class::Locked)
    }
    // Render ground: an upward-facing locked-model triangle within 1 m of the collision ground. Render top:
    // the highest locked-model triangle (buildings and trees baked into merged blocks show up there).
    let mut render_ground = Raster::like(&road, f32::NAN);
    let mut render_top = Raster::like(&road, f32::NAN);
    for r in recs.iter().filter(|r| is_locked(r, &groups)) {
        let ins = &d.world.instances[r.idx as usize];
        let (g, m) = (&d.models[&ins.model], d.matrix(r.idx));
        for t in &g.tris {
            let w = [m.transform_point3(t[0]), m.transform_point3(t[1]), m.transform_point3(t[2])];
            let n = (w[1] - w[0]).cross(w[2] - w[0]).normalize_or_zero();
            let top = w[0].y.max(w[1].y).max(w[2].y);
            let y = (w[0].y + w[1].y + w[2].y) / 3.0;
            let up = n.y.abs() >= 0.7;
            let geo = render_top.geom();
            geo.tri_cells(w, |i, j| {
                let k = j * geo.w + i;
                if render_top.v[k].is_nan() || top > render_top.v[k] {
                    render_top.v[k] = top;
                }
                if up && (ground.v[k] - y).abs() < 1.0 {
                    render_ground.v[k] = y;
                }
            });
        }
    }

    // ---- upper parts: a structure whose lowest point is well above the ground under it stands on something
    // else (a tower top on a base baked into a merged block); it stays with what carries it.
    for g in groups.iter_mut().filter(|g| g.class != Class::Locked) {
        let f = g.foot.map(Vec2::from);
        let mut low = f32::MAX;
        ground_low.convex_cells(&f, |i, j| {
            let y = ground_low.get(i, j);
            if y.is_finite() {
                low = low.min(y);
            }
        });
        if low < f32::MAX && g.base > low + 1.5 {
            g.class = Class::Locked;
            g.reason = "upper-part";
            g.collision = CollisionPlan::Keep;
            g.owned.clear();
        }
    }

    // ---- vacating: a movable structure must leave ground behind (collision and render)
    for g in groups.iter_mut().filter(|g| g.class != Class::Locked) {
        let f = g.foot.map(Vec2::from);
        let (mut n, mut cg, mut rg) = (0usize, 0usize, 0usize);
        ground.convex_cells(&f, |i, j| {
            n += 1;
            let y = ground.get(i, j);
            cg += (!y.is_nan() && (y - g.base).abs() < 3.0) as usize;
            rg += (!render_ground.get(i, j).is_nan()) as usize;
        });
        if n > 0 && (cg * 10 < n * 8 || rg * 10 < n * 8) {
            g.class = Class::Locked;
            g.reason = "no-ground-under";
            g.collision = CollisionPlan::Keep;
            g.owned.clear();
        }
    }
    let mut occupied = Raster::like(&road, false);
    for r in recs.iter().filter(|r| is_locked(r, &groups)) {
        if r.size[2] > 2.0 && !matches!(r.reason, "merged-block" | "road-surface") {
            occupied.geom().convex_cells(&foot[&r.idx], |i, j| occupied.v[j * occupied.w + i] = true);
        }
    }
    for k in 0..occupied.v.len() {
        if render_top.v[k] - ground.v[k] > 2.5 && road.v[k] & ROAD == 0 {
            occupied.v[k] = true;
        }
    }

    // ---- which side of each structure faces the road
    for g in groups.iter_mut() {
        let m = d.matrix(g.frame);
        let (lo3, hi3) = (Vec3::from(g.lo), Vec3::from(g.hi));
        let c = (lo3 + hi3) * 0.5;
        let sides = [Vec3::new(hi3.x, c.y, c.z), Vec3::new(c.x, c.y, hi3.z), Vec3::new(lo3.x, c.y, c.z), Vec3::new(c.x, c.y, lo3.z)];
        let mut best = (0u8, f32::MAX);
        for (s, p) in sides.iter().enumerate() {
            let w = m.transform_point3(*p);
            let out = (w - m.transform_point3(c)).truncate_y().normalize_or_zero();
            for step in 1..=25 {
                let q = w.truncate_y() + out * (step as f32 * 2.0);
                if road.at(q.x, q.y).is_some_and(|b| b & AI_SURFACE != 0) {
                    if (step as f32 * 2.0) < best.1 {
                        best = (s as u8, step as f32 * 2.0);
                    }
                    break;
                }
            }
        }
        g.front = best.0;
        g.road_dist = best.1;
    }

    // ---- kept area: cells near kept geometry, holes filled
    let mut kept_mask = Raster::new(lo.x, lo.y, hi.x, hi.y, 16.0, false);
    for f in foot.values() {
        let (mut a, mut b) = (Vec2::splat(f32::MAX), Vec2::splat(f32::MIN));
        for p in f {
            a = a.min(*p);
            b = b.max(*p);
        }
        let (a, b) = (a - Vec2::splat(32.0), b + Vec2::splat(32.0));
        if let (Some((i0, j0)), Some((i1, j1))) = (kept_mask.ij(a.x, a.y), kept_mask.ij(b.x, b.y)) {
            for j in j0..=j1 {
                for i in i0..=i1 {
                    kept_mask.set(i, j, true);
                }
            }
        }
    }
    fill_holes(&mut kept_mask);
    // Stray fragments the deletion left on roads out in the cut area (under 0.05 km2 and touching road) go:
    // keeping them would leave walled-off scraps of road.
    {
        let mut seen = vec![false; kept_mask.v.len()];
        for start in 0..kept_mask.v.len() {
            if !kept_mask.v[start] || seen[start] {
                continue;
            }
            let mut comp = Vec::new();
            let mut stack = vec![start];
            while let Some(k) = stack.pop() {
                if seen[k] || !kept_mask.v[k] {
                    continue;
                }
                seen[k] = true;
                comp.push(k);
                let (i, j) = (k % kept_mask.w, k / kept_mask.w);
                if i > 0 {
                    stack.push(k - 1);
                }
                if i + 1 < kept_mask.w {
                    stack.push(k + 1);
                }
                if j > 0 {
                    stack.push(k - kept_mask.w);
                }
                if j + 1 < kept_mask.h {
                    stack.push(k + kept_mask.w);
                }
            }
            let area = comp.len() as f32 * kept_mask.cell * kept_mask.cell;
            let on_road = comp.iter().any(|&k| {
                let c = kept_mask.centre(k % kept_mask.w, k / kept_mask.w);
                road.at(c.x, c.y).is_some_and(|b| b & AI_SURFACE != 0)
            });
            if area < 50_000.0 && on_road {
                for k in comp {
                    kept_mask.v[k] = false;
                }
            }
        }
    }

    Audit { road, render_top, road_y, road_dist, ground, ground_low, render_ground, occupied, kept_mask, recs, groups, foot }
}

/// Marks every cell not reachable from the border through unmarked cells.
pub fn fill_holes(m: &mut Raster<bool>) {
    let mut outside = vec![false; m.v.len()];
    let mut stack: Vec<(usize, usize)> = Vec::new();
    for i in 0..m.w {
        stack.push((i, 0));
        stack.push((i, m.h - 1));
    }
    for j in 0..m.h {
        stack.push((0, j));
        stack.push((m.w - 1, j));
    }
    while let Some((i, j)) = stack.pop() {
        let k = j * m.w + i;
        if outside[k] || m.v[k] {
            continue;
        }
        outside[k] = true;
        if i > 0 {
            stack.push((i - 1, j));
        }
        if i + 1 < m.w {
            stack.push((i + 1, j));
        }
        if j > 0 {
            stack.push((i, j - 1));
        }
        if j + 1 < m.h {
            stack.push((i, j + 1));
        }
    }
    for k in 0..m.v.len() {
        m.v[k] = !outside[k];
    }
}

impl Audit {
    /// Buildable ground: in the kept area, 6+ m from any road, not occupied, collision and render ground present
    /// and level with each other, not in a trigger.
    pub fn free(&self) -> Raster<bool> {
        let mut f = Raster::like(&self.road, false);
        for j in 0..f.h {
            for i in 0..f.w {
                let k = j * f.w + i;
                let c = f.centre(i, j);
                f.v[k] = self.kept_mask.at(c.x, c.y).unwrap_or(false)
                    && self.road_dist.v[k] > 6.0
                    && !self.occupied.v[k]
                    && self.road.v[k] & (TRIGGER | STRUCTURE) == 0
                    && !self.ground.v[k].is_nan()
                    && !self.render_ground.v[k].is_nan();
            }
        }
        f
    }

    /// The class of an instance after grouping.
    pub fn class_of(&self, r: &Rec) -> (Class, &'static str) {
        if r.group != u32::MAX {
            let g = &self.groups[r.group as usize];
            (g.class, g.reason)
        } else {
            (r.class, r.reason)
        }
    }

    /// Overview PNG at 4 m per pixel, north up (game -z up): merged/road blocks pale green under the roads
    /// (grey, junctions dark, shortcuts orange), triggers violet, other locked dark green, movable blue
    /// (generated-collision movers purple), decor cyan, props orange, outside the kept area beige.
    pub fn picture(&self, path: &std::path::Path) -> anyhow::Result<()> {
        let s = 2usize;
        let (w, h) = (self.road.w / s, self.road.h / s);
        let mut rgb = vec![255u8; w * h * 3];
        let geo = self.road.geom();
        let mut put = |x: f32, z: f32, c: [u8; 3]| {
            if let Some((i, j)) = geo.ij(x, z) {
                let (i, j) = (i / s, j / s);
                if i < w && j < h {
                    let k = (j * w + i) * 3;
                    rgb[k..k + 3].copy_from_slice(&c);
                }
            }
        };
        let base = |r: &Rec| matches!(r.reason, "merged-block" | "road-surface" | "over-road" | "tilted");
        for r in self.recs.iter().filter(|r| base(r)) {
            geo.convex_cells(&self.foot[&r.idx], |i, j| {
                let c = geo.centre(i, j);
                put(c.x, c.y, [190, 225, 185]);
            });
        }
        for j in 0..self.road.h {
            for i in 0..self.road.w {
                let c = geo.centre(i, j);
                let b = self.road.get(i, j);
                let col = if b & JUNCTION != 0 {
                    [90, 90, 90]
                } else if b & SHORTCUT != 0 {
                    [200, 120, 40]
                } else if b & ROAD != 0 {
                    [150, 150, 150]
                } else if b & TRIGGER != 0 {
                    [215, 190, 240]
                } else if !self.kept_mask.at(c.x, c.y).unwrap_or(false) {
                    [235, 230, 220]
                } else {
                    continue;
                };
                put(c.x, c.y, col);
            }
        }
        for r in self.recs.iter().filter(|r| !base(r)) {
            let (class, _) = self.class_of(r);
            let boxed = r.group != u32::MAX && self.groups[r.group as usize].collision == CollisionPlan::Box;
            let col = match class {
                Class::Locked => [30, 100, 30],
                Class::Movable if boxed => [150, 60, 200],
                Class::Movable => [40, 80, 220],
                Class::Decor => [40, 190, 210],
                Class::Prop => [240, 140, 0],
            };
            geo.convex_cells(&self.foot[&r.idx], |i, j| {
                let c = geo.centre(i, j);
                put(c.x, c.y, col);
            });
        }
        crate::raster::write_png(path, w, h, &rgb)
    }
}
