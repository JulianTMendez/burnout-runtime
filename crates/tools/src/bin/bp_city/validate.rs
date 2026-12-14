//! Validation of a city-overrides file, through the same functions the runtime uses (`WorldIndex::apply_city`,
//! `city::apply_collision`): roads unchanged, placements clear of roads and each other and on the ground,
//! no walls left behind, no generated collision across a drivable road.

use crate::audit::{Audit, Class, AI_SURFACE};
use crate::data::Data;
use crate::raster::Xz;
use bp_world::city::{self, CityOverrides};
use glam::{Mat4, Vec2, Vec3};
use serde::Serialize;
use std::collections::{HashMap, HashSet};

#[derive(Serialize, Default)]
pub struct Check {
    pub name: &'static str,
    pub passed: bool,
    pub detail: String,
}

fn check(out: &mut Vec<Check>, name: &'static str, passed: bool, detail: String) {
    eprintln!("[{}] {name}: {detail}", if passed { "PASS" } else { "FAIL" });
    out.push(Check { name, passed, detail });
}

/// Quantised polygon identity (vertices to 1 cm, sorted, plus props).
fn poly_key(v: &[Vec3], props: u32) -> (Vec<[i32; 3]>, u32) {
    let mut k: Vec<[i32; 3]> = v.iter().map(|p| [(p.x * 100.0).round() as i32, (p.y * 100.0).round() as i32, (p.z * 100.0).round() as i32]).collect();
    k.sort_unstable();
    (k, props)
}

pub fn run(d: &Data, a: &Audit, ov: &CityOverrides) -> anyhow::Result<Vec<Check>> {
    let mut out = Vec::new();
    let kept = |x: f32, z: f32| ov.kept(x, z);

    // ---- 1a. road-carrying and other locked instances: same model, same matrix bits, still drawn
    let mut after = bp_world::WorldIndex::build(d.inst)?;
    after.apply_city(ov)?;
    let removed: HashSet<u32> = ov.removed.iter().copied().collect();
    let moved: HashSet<u32> = ov.moved.iter().map(|m| m.idx).collect();
    let (mut road_n, mut road_bad, mut locked_n, mut locked_bad) = (0usize, Vec::new(), 0usize, Vec::new());
    let mut fragments = 0usize;
    for r in &a.recs {
        let (class, reason) = a.class_of(r);
        if class != Class::Locked {
            continue;
        }
        // Kept by the user but in a stray road fragment out in the cut area: dropped with that area.
        if !kept(r.pos[0], r.pos[2]) {
            fragments += 1;
            continue;
        }
        let is_road = matches!(reason, "merged-block" | "road-surface" | "over-road" | "tilted" | "structure-region" | "trigger");
        let b = &d.world.instances[r.idx as usize];
        let x = &after.instances[r.idx as usize];
        let mut ids = Vec::new();
        after.query(x.position[0], x.position[2], 0.01, &mut ids);
        let same = b.model == x.model && b.matrix.iter().zip(&x.matrix).all(|(p, q)| p.to_bits() == q.to_bits()) && ids.contains(&r.idx) && !removed.contains(&r.idx) && !moved.contains(&r.idx);
        if is_road {
            road_n += 1;
            if !same {
                road_bad.push(r.idx);
            }
        } else {
            locked_n += 1;
            if !same {
                locked_bad.push(r.idx);
            }
        }
    }
    check(&mut out, "road instances unchanged", road_bad.is_empty(), format!("{} road-carrying / road-structure instances in the kept area, {} changed {:?} ({} locked instances in stray fragments outside it dropped with the cut area)", road_n, road_bad.len(), &road_bad[..road_bad.len().min(10)], fragments));
    check(&mut out, "other locked instances unchanged", locked_bad.is_empty(), format!("{} locked (non-separable) instances, {} changed", locked_n, locked_bad.len()));

    // ---- 1b. road collision: every flat road-tagged polygon of the kept area survives, unchanged
    let mut lists = d.lists.clone();
    let extra = city::apply_collision(&mut lists, ov);
    // Both sides read the same way: flat road-tagged polygons whose first-triangle centroid (the point
    // `apply_collision` tests) lies in the kept area, keyed by quantised vertices and props.
    let roads_of = |ls: &[&collision_bp::SoupList]| -> HashMap<(Vec<[i32; 3]>, u32), usize> {
        let mut m = HashMap::new();
        for l in ls {
            for s in &l.soups {
                for p in &s.polys {
                    let v0 = [Vec3::from(s.vertices[p.v[0] as usize]), Vec3::from(s.vertices[p.v[1] as usize]), Vec3::from(s.vertices[p.v[2] as usize])];
                    let mut v = v0.to_vec();
                    if let Some(k) = p.v3 {
                        v.push(Vec3::from(s.vertices[k as usize]));
                    }
                    let n = (v0[1] - v0[0]).cross(v0[2] - v0[0]).normalize_or_zero();
                    let c = (v0[0] + v0[1] + v0[2]) / 3.0;
                    if (p.props & 0x7FFF) != 0x7FFF && n.y.abs() > 0.7 && kept(c.x, c.z) {
                        *m.entry(poly_key(&v, p.props)).or_default() += 1;
                    }
                }
            }
        }
        m
    };
    let before_roads = roads_of(&d.lists.iter().collect::<Vec<_>>());
    let after_roads = roads_of(&lists.iter().chain(std::iter::once(&extra)).collect::<Vec<_>>());
    let extra_roads: usize = roads_of(&[&extra]).values().sum();
    let missing = before_roads.iter().filter(|(k, n)| after_roads.get(*k).is_none_or(|m| m < *n)).count();
    let added = after_roads.iter().filter(|(k, n)| before_roads.get(*k).is_none_or(|m| m < *n)).count();
    check(&mut out, "road collision unchanged", missing == 0 && added == 0 && extra_roads == 0, format!("{} road polygons in the kept area; {} missing, {} new, {} road polygons among generated soups", before_roads.values().sum::<usize>(), missing, added, extra_roads));

    // ---- 1c. AI road graph: links between kept sections are all intact (the data is not edited); cut links
    // only where a road leaves the kept area
    let mid = |s: &bp_ai::AiSection| s.corners.iter().copied().sum::<Vec2>() * 0.25;
    let kept_sections: Vec<usize> = (0..d.ai.len()).filter(|&i| kept(mid(&d.ai[i]).x, mid(&d.ai[i]).y)).collect();
    let set: HashSet<usize> = kept_sections.iter().copied().collect();
    let (mut links, mut cut) = (0usize, 0usize);
    for &i in &kept_sections {
        for p in &d.ai[i].portals {
            links += 1;
            if !set.contains(&(p.link_section as usize)) {
                cut += 1;
            }
        }
    }
    // Connected components of the kept graph.
    let mut comp = vec![usize::MAX; d.ai.len()];
    let mut sizes = Vec::new();
    for &i in &kept_sections {
        if comp[i] != usize::MAX {
            continue;
        }
        let c = sizes.len();
        let mut stack = vec![i];
        let mut n = 0;
        while let Some(x) = stack.pop() {
            if comp[x] != usize::MAX || !set.contains(&x) {
                continue;
            }
            comp[x] = c;
            n += 1;
            for p in &d.ai[x].portals {
                stack.push(p.link_section as usize);
            }
        }
        sizes.push(n);
    }
    sizes.sort_unstable_by(|x, y| y.cmp(x));
    check(&mut out, "road graph", true, format!("{} AI sections in the kept area with {} portal links; {} links lead out of the kept area (cut by the deletion, walled); {} connected parts, largest {} sections, next {:?}", kept_sections.len(), links, cut, sizes.len(), sizes.first().unwrap_or(&0), &sizes[1.min(sizes.len())..sizes.len().min(6)]));

    // ---- 2. placements: footprints of moved and added instances
    let geo = a.road.geom();
    let foot_of = |m: Mat4, model: u64| -> Option<([Vec2; 4], f32, f32, f32)> {
        let g = d.models.get(&model)?;
        let (f, y0, y1) = crate::audit::footprint(m, g.lo, g.hi);
        Some((f, y0, y1, g.cutout))
    };
    // (id, footprint, base, tree, source instance)
    let mut placed: Vec<(u32, [Vec2; 4], f32, bool, u32)> = Vec::new();
    for m in &ov.moved {
        let model = d.world.instances[m.idx as usize].model;
        if let Some((f, y0, _, cut)) = foot_of(Mat4::from_cols_array(&m.matrix), model) {
            placed.push((m.idx, f, y0, cut > 0.6, m.idx));
        }
    }
    for (k, ad) in ov.added.iter().enumerate() {
        let model = d.world.instances[ad.src as usize].model;
        if let Some((f, y0, _, cut)) = foot_of(Mat4::from_cols_array(&ad.matrix), model) {
            placed.push((ov.instance_count as u32 + k as u32, f, y0, cut > 0.6, ad.src));
        }
    }
    // How the source sat on its own ground: lowest and highest ground under a footprint.
    let ground_range = |f: &[Vec2; 4]| {
        let (mut lo, mut hi) = (f32::MAX, f32::MIN);
        geo.convex_cells(f, |i, j| {
            let g = a.ground.v[j * geo.w + i];
            if g.is_finite() {
                lo = lo.min(g);
                hi = hi.max(g);
            }
        });
        (lo, hi)
    };
    // Members of one structure share cells by design: count overlaps between different structures only.
    let structure_of: HashMap<u32, usize> = ov
        .added
        .iter()
        .enumerate()
        .map(|(n, ad)| (ov.instance_count as u32 + n as u32, ad.structure as usize))
        .chain(ov.moved.iter().map(|m| (m.idx, m.structure as usize)))
        .collect();
    let (mut on_road, mut floating, mut buried) = (Vec::new(), Vec::new(), Vec::new());
    let mut cell_owner: HashMap<usize, u32> = HashMap::new();
    let mut overlaps: HashSet<(u32, u32)> = HashSet::new();
    // Per structure: lowest base of its members and the ground range under all of them.
    let mut st: HashMap<usize, (f32, f32, f32, u32)> = HashMap::new();
    let mut st_old: HashMap<usize, (f32, f32, f32)> = HashMap::new();
    for (id, f, base, tree, src) in &placed {
        // Trees spread their canopy over pavements; only their trunk spot counts.
        let poly = if *tree {
            let c = (f[0] + f[2]) * 0.5;
            [c + Vec2::new(-0.5, -0.5), c + Vec2::new(0.5, -0.5), c + Vec2::new(0.5, 0.5), c + Vec2::new(-0.5, 0.5)]
        } else {
            *f
        };
        let mut road = 0;
        let (mut gmin, mut gmax) = (f32::MAX, f32::MIN);
        geo.convex_cells(&poly, |i, j| {
            let k = j * geo.w + i;
            if a.road.v[k] & AI_SURFACE != 0 {
                road += 1;
            }
            let g = a.ground.v[k];
            if g.is_finite() {
                gmin = gmin.min(g);
                gmax = gmax.max(g);
            }
            if !*tree {
                if let Some(o) = cell_owner.insert(k, *id) {
                    if o != *id {
                        overlaps.insert((o.min(*id), o.max(*id)));
                    }
                }
            }
        });
        if road > 0 {
            on_road.push(*id);
        }
        let key = structure_of.get(id).copied().unwrap_or(usize::MAX - *id as usize);
        let e = st.entry(key).or_insert((f32::MAX, f32::MAX, f32::MIN, *id));
        e.0 = e.0.min(*base);
        e.1 = e.1.min(gmin);
        e.2 = e.2.max(gmax);
        if let Some((fo, yo, _, _)) = foot_of(d.matrix(*src), d.world.instances[*src as usize].model) {
            let (lo, hi) = ground_range(&fo);
            let o = st_old.entry(key).or_insert((f32::MAX, f32::MAX, f32::MIN));
            o.0 = o.0.min(yo);
            o.1 = o.1.min(lo);
            o.2 = o.2.max(hi);
        }
    }
    // Relative to the source: no more than 0.3 m higher off its lowest ground, and no more than 2.5 m deeper
    // on its high side, than where it came from.
    for (key, (base, gmin, gmax, id)) in &st {
        if gmin > gmax {
            continue;
        }
        let (ob, olo, ohi) = st_old.get(key).copied().unwrap_or((*base, *gmin, *gmax));
        let (old_lift, old_sink) = if olo <= ohi { (ob - olo, ohi - ob) } else { (0.0, 0.0) };
        if *base - *gmin > old_lift.max(0.0) + 0.3 {
            floating.push((*id, *base - *gmin - old_lift.max(0.0)));
            eprintln!("  floating structure {key} (instance {id}): base {base:.2}, ground {gmin:.2}..{gmax:.2}; at its source base {ob:.2}, ground {olo:.2}..{ohi:.2}");
        }
        if (*gmax - *base) - old_sink.max(0.0) > 2.5 {
            buried.push((*id, (*gmax - *base) - old_sink.max(0.0)));
            eprintln!("  buried structure {key} (instance {id}): base {base:.1}, ground {gmin:.1}..{gmax:.1}; at its source base {ob:.1}, ground {olo:.1}..{ohi:.1}");
        }
    }
    let real_overlaps: Vec<_> = overlaps.iter().filter(|(x, y)| structure_of.get(x) != structure_of.get(y)).collect();
    check(&mut out, "placements clear of roads", on_road.is_empty(), format!("{} moved/added instances, {} touch road surface {:?}", placed.len(), on_road.len(), &on_road[..on_road.len().min(10)]));
    check(&mut out, "placements do not overlap", real_overlaps.is_empty(), format!("{} overlapping pairs of different structures", real_overlaps.len()));
    check(&mut out, "no floating placements", floating.is_empty(), format!("{} structures, {} sit over 0.3 m higher above their lowest ground than at their source {:?}", st.len(), floating.len(), &floating[..floating.len().min(8)]));
    check(&mut out, "no buried placements", buried.is_empty(), format!("{} sunk over 2.5 m deeper on their high side than at their source {:?}", buried.len(), &buried[..buried.len().min(8)]));

    // ---- 3. vacated lots: no wall collision left inside a removed or moved structure (shrunk 1 m)
    let vacated: Vec<&crate::audit::Group> = a.groups.iter().filter(|g| g.members.iter().any(|m| removed.contains(m) || moved.contains(m)) && g.class != Class::Locked).collect();
    let dropped: HashSet<[u32; 3]> = ov.collision.drop.iter().copied().collect();
    let mut orphans = 0usize;
    for g in &vacated {
        let f = g.foot.map(Vec2::from);
        let c = (f[0] + f[2]) * 0.5;
        let inner = f.map(|p| p + (c - p).normalize_or_zero() * 1.0);
        for p in d.polys.iter().filter(|p| !p.ai && p.normal.y < 0.7) {
            if (p.centre.truncate_y() - c).length() > g.size[0].max(g.size[1]) {
                continue;
            }
            if p.tris.iter().flatten().all(|v| crate::raster::inside_convex(&inner, v.truncate_y())) && p.lo.y < g.base + g.size[2] && !dropped.contains(&p.r) {
                orphans += 1;
            }
        }
    }
    check(&mut out, "no orphan walls", orphans == 0, format!("{} vacated structures, {} wall polygons left inside them", vacated.len(), orphans));

    // ---- 4. generated collision never crosses a road the player can still drive (boundary walls excepted)
    let km = &ov.kept;
    let near_edge = |x: f32, z: f32| {
        [(-20.0, 0.0), (20.0, 0.0), (0.0, -20.0), (0.0, 20.0)].iter().any(|(dx, dz)| !km.contains(x + dx, z + dz))
    };
    let mut blocking = 0usize;
    for w in &ov.collision.walls {
        let (p0, p1) = (Vec2::new(w.corners[0][0], w.corners[0][2]), Vec2::new(w.corners[1][0], w.corners[1][2]));
        if (w.corners[0][1] - w.corners[2][1]).abs() < 0.01 {
            continue; // roofs
        }
        if near_edge(p0.x, p0.y) && near_edge(p1.x, p1.y) {
            continue; // the boundary
        }
        let n = ((p1 - p0).length() / 1.0).ceil().max(1.0) as usize;
        if (0..=n).any(|s| {
            let q = p0 + (p1 - p0) * (s as f32 / n as f32);
            a.road.at(q.x, q.y).is_some_and(|b| b & AI_SURFACE != 0)
        }) {
            blocking += 1;
            eprintln!("  wall across road at ({:.0}, {:.1}, {:.0}) - ({:.0}, {:.0})", p0.x, w.corners[0][1], p0.y, p1.x, p1.y);
        }
    }
    check(&mut out, "no generated walls across roads", blocking == 0, format!("{} generated wall quads, {} cross road surface away from the boundary", ov.collision.walls.len(), blocking));

    // ---- 5. spawn on road
    let spawn = ov.spawn.map_or((2040.0, -1060.0), |(p, _)| (p[0], p[2]));
    let on = a.road.at(spawn.0, spawn.1).is_some_and(|b| b & AI_SURFACE != 0) && kept(spawn.0, spawn.1);
    check(&mut out, "spawn on a kept road", on, format!("({:.0}, {:.0})", spawn.0, spawn.1));
    Ok(out)
}
