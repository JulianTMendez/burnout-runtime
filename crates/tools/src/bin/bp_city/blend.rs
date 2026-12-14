//! `bp-city blend`: the hand-edited redesign blend (`tools/paradise-redesign/blender/export_city.py`) as city overrides.
//!
//! Starts from the layout's overrides (`--base`, the kept area, props, boundary walls and spawn stay) and rewrites the
//! instance edits from what is in the blend now: deleted objects are removed, moved ones moved, redesign copies kept or
//! dropped, and meshes edited in Blender (faces deleted, added, UVs fixed) become custom meshes the game draws instead.
//!
//! Collision is rebuilt around every change: a collision polygon near changed geometry stays only while drawn geometry
//! still backs it (so deleted buildings leave no invisible walls), and new faces made in Blender (extruded fences, lot
//! fills), and retail meshes moved or duplicated in Blender, get collision triangles with the surface of the nearest polygon of their kind. The layout's boundary walls
//! (invisible on purpose) are never touched.

use crate::audit;
use crate::data::Data;
use anyhow::{Context, Result};
use bp_world::city::{Added, CityOverrides, CustomMesh, CustomSub, Moved, PolyRef, Tri, Wall, CUSTOM_VERTEX_BYTES};
use glam::{Mat3, Mat4, Vec3};
use serde::Deserialize;
use std::collections::{HashMap, HashSet};
use std::path::Path;

/// Synthetic model ids of custom meshes: `CUSTOM_MODEL | n`.
const CUSTOM_MODEL: u64 = 0xC17E_0000_0000_0000;
/// A collision polygon is backed when at least half its sample points lie this close to drawn geometry.
const BACKED_M: f32 = 0.75;
/// Before the edits, a polygon counts as standing for drawn geometry this far from it: retail building collision is a
/// coarse box that can sit metres off the facade it stands for.
const BACKED_BEFORE_M: f32 = 4.0;
/// A new face needs collision when fewer than half its sample points lie this close to a collision polygon.
const COVERED_M: f32 = 0.5;
/// Faces smaller than this get no collision of their own (trims, small details).
const MIN_COLLIDER_M2: f32 = 0.1;
/// A face of an edited mesh is original geometry (not new) when it lies this close to the retail model's surface.
const ORIGINAL_M: f32 = 0.05;

#[derive(Deserialize)]
struct ExSub {
    tex: Option<String>,
    cutout: bool,
    blend: bool,
    verts: u32,
    tris: u32,
    offset: u64,
}
#[derive(Deserialize)]
struct ExCustom {
    model: Option<String>,
    submeshes: Vec<ExSub>,
}
#[derive(Deserialize)]
struct ExObj {
    matrix: [f32; 16],
    idx: Option<u32>,
    src: Option<u32>,
    new: Option<usize>,
    custom: Option<usize>,
    #[serde(default)]
    empty: bool,
    /// Hand-made collision (objects in a "Collision" collection in Blender): world triangles, not drawn.
    #[serde(default)]
    collision: Option<Vec<[[f32; 3]; 3]>>,
}
#[derive(Deserialize)]
struct Export {
    objects: Vec<ExObj>,
    custom: Vec<ExCustom>,
}

#[derive(Clone, Copy)]
struct Aabb {
    lo: Vec3,
    hi: Vec3,
}
impl Aabb {
    fn empty() -> Self {
        Aabb { lo: Vec3::splat(f32::MAX), hi: Vec3::splat(f32::MIN) }
    }
    fn add(&mut self, p: Vec3) {
        self.lo = self.lo.min(p);
        self.hi = self.hi.max(p);
    }
    fn of_model(m: Mat4, lo: Vec3, hi: Vec3) -> Self {
        let mut b = Aabb::empty();
        for k in 0..8 {
            b.add(m.transform_point3(Vec3::new(if k & 1 == 0 { lo.x } else { hi.x }, if k & 2 == 0 { lo.y } else { hi.y }, if k & 4 == 0 { lo.z } else { hi.z })));
        }
        b
    }
    fn grow(self, r: f32) -> Self {
        Aabb { lo: self.lo - Vec3::splat(r), hi: self.hi + Vec3::splat(r) }
    }
    fn hits(&self, o: &Aabb) -> bool {
        self.lo.cmple(o.hi).all() && o.lo.cmple(self.hi).all()
    }
}

/// Boxes with a coarse xz grid for overlap tests.
#[derive(Default)]
struct Regions {
    boxes: Vec<Aabb>,
    grid: HashMap<(i32, i32), Vec<usize>>,
}
impl Regions {
    const CELL: f32 = 32.0;
    fn add(&mut self, b: Aabb) {
        if b.lo.x > b.hi.x {
            return;
        }
        let k = self.boxes.len();
        self.boxes.push(b);
        for i in (b.lo.x / Self::CELL).floor() as i32..=(b.hi.x / Self::CELL).floor() as i32 {
            for j in (b.lo.z / Self::CELL).floor() as i32..=(b.hi.z / Self::CELL).floor() as i32 {
                self.grid.entry((i, j)).or_default().push(k);
            }
        }
    }
    fn hits(&self, b: &Aabb) -> bool {
        for i in (b.lo.x / Self::CELL).floor() as i32..=(b.hi.x / Self::CELL).floor() as i32 {
            for j in (b.lo.z / Self::CELL).floor() as i32..=(b.hi.z / Self::CELL).floor() as i32 {
                if self.grid.get(&(i, j)).is_some_and(|v| v.iter().any(|&k| self.boxes[k].hits(b))) {
                    return true;
                }
            }
        }
        false
    }
}

/// Triangles in a 4 m xz hash, each filed in every cell its box (grown by `reach`) touches; point queries then only look
/// at the point's own cell. Very large triangles go to a short list checked by box.
struct TriHash<T> {
    reach: f32,
    cells: HashMap<(i32, i32), Vec<u32>>,
    big: Vec<u32>,
    tris: Vec<([Vec3; 3], T)>,
}
impl<T: Copy> TriHash<T> {
    const CELL: f32 = 4.0;
    fn new(reach: f32) -> Self {
        TriHash { reach, cells: HashMap::new(), big: Vec::new(), tris: Vec::new() }
    }
    fn add(&mut self, t: [Vec3; 3], tag: T) {
        let k = self.tris.len() as u32;
        self.tris.push((t, tag));
        let lo = t[0].min(t[1]).min(t[2]) - Vec3::splat(self.reach);
        let hi = t[0].max(t[1]).max(t[2]) + Vec3::splat(self.reach);
        let (i0, i1) = ((lo.x / Self::CELL).floor() as i32, (hi.x / Self::CELL).floor() as i32);
        let (j0, j1) = ((lo.z / Self::CELL).floor() as i32, (hi.z / Self::CELL).floor() as i32);
        if (i1 - i0 + 1) * (j1 - j0 + 1) > 256 {
            self.big.push(k);
            return;
        }
        for i in i0..=i1 {
            for j in j0..=j1 {
                self.cells.entry((i, j)).or_default().push(k);
            }
        }
    }
    /// Nearest triangle to `p` within the hash's reach: (distance, tag).
    fn nearest(&self, p: Vec3, accept: impl Fn(&[Vec3; 3], T) -> bool) -> Option<(f32, T)> {
        let key = ((p.x / Self::CELL).floor() as i32, (p.z / Self::CELL).floor() as i32);
        let mut best: Option<(f32, T)> = None;
        let mut test = |k: u32| {
            let (t, tag) = &self.tris[k as usize];
            if !accept(t, *tag) {
                return;
            }
            let d = point_tri(p, t);
            if d <= self.reach && best.is_none_or(|(b, _)| d < b) {
                best = Some((d, *tag));
            }
        };
        if let Some(v) = self.cells.get(&key) {
            for &k in v {
                test(k);
            }
        }
        for &k in &self.big {
            test(k);
        }
        best
    }
}

/// Distance from `p` to triangle `t`.
fn point_tri(p: Vec3, t: &[Vec3; 3]) -> f32 {
    let (a, b, c) = (t[0], t[1], t[2]);
    let (ab, ac, ap) = (b - a, c - a, p - a);
    let (d1, d2) = (ab.dot(ap), ac.dot(ap));
    if d1 <= 0.0 && d2 <= 0.0 {
        return p.distance(a);
    }
    let bp = p - b;
    let (d3, d4) = (ab.dot(bp), ac.dot(bp));
    if d3 >= 0.0 && d4 <= d3 {
        return p.distance(b);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        return p.distance(a + ab * (d1 / (d1 - d3)));
    }
    let cp = p - c;
    let (d5, d6) = (ab.dot(cp), ac.dot(cp));
    if d6 >= 0.0 && d5 <= d6 {
        return p.distance(c);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        return p.distance(a + ac * (d2 / (d2 - d6)));
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        return p.distance(b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6))));
    }
    let denom = 1.0 / (va + vb + vc);
    p.distance(a + ab * (vb * denom) + ac * (vc * denom))
}

/// Sample points of a polygon: each triangle's centre and every corner pulled 30% towards the polygon's centre.
fn samples(tris: &[[Vec3; 3]]) -> Vec<Vec3> {
    let n = tris.len() as f32 * 3.0;
    let c = tris.iter().flat_map(|t| t.iter()).copied().sum::<Vec3>() / n;
    let mut out: Vec<Vec3> = tris.iter().map(|t| (t[0] + t[1] + t[2]) / 3.0).collect();
    for t in tris {
        for v in t {
            out.push(v.lerp(c, 0.3));
        }
    }
    out
}

fn backed<T: Copy>(h: &TriHash<T>, tris: &[[Vec3; 3]], within: f32) -> bool {
    let s = samples(tris);
    let near = s.iter().filter(|p| h.nearest(**p, |_, _| true).is_some_and(|(d, _)| d <= within)).count();
    near * 2 >= s.len()
}

struct Custom {
    model: Option<u64>,
    subs: Vec<(ExSub, Vec<[f32; 3]>, Vec<[f32; 3]>, Vec<[f32; 2]>, Vec<[u8; 4]>, Vec<u32>)>,
    bbox: Aabb,
}

fn read_custom(c: ExCustom, bin: &[u8]) -> Result<Custom> {
    let mut subs = Vec::new();
    let mut bbox = Aabb::empty();
    for s in c.submeshes {
        let (n, t, o) = (s.verts as usize, s.tris as usize, s.offset as usize);
        let vb = bin.get(o..o + n * CUSTOM_VERTEX_BYTES).context("blend-meshes.bin too short")?;
        let ib = bin.get(o + n * CUSTOM_VERTEX_BYTES..o + n * CUSTOM_VERTEX_BYTES + t * 12).context("blend-meshes.bin too short")?;
        let f = |r: &[u8], k: usize| f32::from_le_bytes(r[k * 4..k * 4 + 4].try_into().unwrap());
        let (mut p, mut nr, mut uv, mut col) = (Vec::with_capacity(n), Vec::with_capacity(n), Vec::with_capacity(n), Vec::with_capacity(n));
        for r in vb.chunks_exact(CUSTOM_VERTEX_BYTES) {
            p.push([f(r, 0), f(r, 1), f(r, 2)]);
            nr.push([f(r, 3), f(r, 4), f(r, 5)]);
            uv.push([f(r, 6), f(r, 7)]);
            col.push([r[32], r[33], r[34], r[35]]);
            bbox.add(Vec3::from(*p.last().unwrap()));
        }
        let idx: Vec<u32> = ib.chunks_exact(4).map(|c| u32::from_le_bytes(c.try_into().unwrap())).collect();
        anyhow::ensure!(idx.iter().all(|&i| (i as usize) < n), "custom mesh index out of range");
        subs.push((s, p, nr, uv, col, idx));
    }
    let model = c.model.map(|m| u64::from_str_radix(&m, 16)).transpose()?;
    Ok(Custom { model, subs, bbox })
}

impl Custom {
    fn tris(&self, solid_only: bool) -> impl Iterator<Item = [Vec3; 3]> + '_ {
        self.subs.iter().filter(move |s| !(solid_only && s.0.blend)).flat_map(|s| s.5.chunks_exact(3).map(move |t| [0, 1, 2].map(|k| Vec3::from(s.1[t[k] as usize]))))
    }
}

pub fn run(d: &Data, export_dir: &Path, base: &Path, out: &Path) -> Result<serde_json::Value> {
    let ex: Export = serde_json::from_slice(&std::fs::read(export_dir.join("blend-export.json")).context("blend-export.json")?)?;
    let bin = std::fs::read(export_dir.join("blend-meshes.bin")).context("blend-meshes.bin")?;
    let ov0 = CityOverrides::load(base)?;
    let n = d.world.instances.len();
    anyhow::ensure!(ov0.instance_count == n, "base overrides are for another install");
    let customs: Vec<Custom> = ex.custom.into_iter().map(|c| read_custom(c, &bin)).collect::<Result<_>>()?;
    let a = audit::run(d);

    let orig = |i: u32| d.matrix(i);
    let prev_moved: HashMap<u32, Mat4> = ov0.moved.iter().map(|m| (m.idx, Mat4::from_cols_array(&m.matrix))).collect();
    let prev = |i: u32| prev_moved.get(&i).copied().unwrap_or_else(|| orig(i));
    let model_box = |model: u64, m: Mat4| d.models.get(&model).map(|g| Aabb::of_model(m, g.lo, g.hi));
    let same = |a: &Mat4, b: &Mat4| a.to_cols_array().iter().zip(b.to_cols_array()).all(|(x, y)| (x - y).abs() < 1e-3);

    // ---- instance edits
    let mut ov = ov0.clone();
    ov.removed.clear();
    ov.moved.clear();
    ov.added.clear();
    ov.custom.clear();
    ov.pvs_free.clear();
    let mut changed = Regions::default();
    let mut present: HashSet<u32> = HashSet::new();
    let mut present_copies: HashSet<usize> = HashSet::new();
    // final drawn geometry: (model, matrix) for retail meshes, or a custom index
    let mut drawn: Vec<(Option<(u64, Mat4)>, Option<usize>, Aabb)> = Vec::new();
    let mut custom_host: Vec<(usize, Option<u32>, u32, u32, Mat4)> = Vec::new(); // (custom, instance, file, unit, matrix)
    let mut edited_original: Vec<(u64, Mat4)> = Vec::new();
    // retail meshes standing somewhere new (moved, duplicated in Blender, copies moved): they need collision there
    let mut placed: Vec<(u64, Mat4)> = Vec::new();
    let (mut n_moved, mut n_edited, mut n_copies_edited) = (0usize, 0usize, 0usize);
    let mut hand: Vec<[Vec3; 3]> = Vec::new();
    for o in &ex.objects {
        let m = Mat4::from_cols_array(&o.matrix);
        if let Some(c) = &o.collision {
            hand.extend(c.iter().map(|t| t.map(Vec3::from)));
            continue;
        }
        if let Some(i) = o.idx {
            let ins = d.world.instances.get(i as usize).with_context(|| format!("instance {i} past the world index"))?;
            present.insert(i);
            let p = prev(i);
            let mut was = Aabb::empty();
            if let Some(b) = model_box(ins.model, p) {
                was = b;
            }
            if let Some(k) = o.custom {
                n_edited += 1;
                changed.add(was);
                changed.add(customs[k].bbox);
                edited_original.push((ins.model, p));
                custom_host.push((k, Some(i), ins.file, ins.unit, m));
                drawn.push((None, Some(k), customs[k].bbox));
            } else if o.empty {
                present.remove(&i);
            } else {
                if !same(&m, &orig(i)) {
                    ov.moved.push(Moved { idx: i, matrix: o.matrix, structure: 0 });
                    ov.pvs_free.push(i);
                    n_moved += 1;
                }
                if !same(&m, &p) {
                    changed.add(was);
                    if let Some(b) = model_box(ins.model, m) {
                        changed.add(b);
                    }
                    placed.push((ins.model, m));
                }
                if let Some(b) = model_box(ins.model, m) {
                    drawn.push((Some((ins.model, m)), None, b));
                }
            }
        } else if let Some(src) = o.src {
            // a redesign copy (`new` = its number in the layout's list) or a duplicate made in Blender (no number)
            if o.empty {
                continue;
            }
            let s = d.world.instances.get(src as usize).with_context(|| format!("copy source {src} past the world index"))?;
            let old = o.new.and_then(|k| ov0.added.get(k));
            if let Some(k) = o.new {
                present_copies.insert(k);
            }
            let here = n + ov.added.len();
            ov.added.push(Added { src, matrix: o.matrix, unit: old.map_or(s.unit, |a| a.unit), structure: old.map_or(0, |a| a.structure) });
            ov.pvs_free.push(here as u32);
            let was = old.and_then(|a| model_box(s.model, Mat4::from_cols_array(&a.matrix)));
            if let Some(c) = o.custom {
                n_copies_edited += 1;
                if let Some(b) = was {
                    changed.add(b);
                }
                changed.add(customs[c].bbox);
                edited_original.push((s.model, old.map_or(m, |a| Mat4::from_cols_array(&a.matrix))));
                custom_host.push((c, Some(here as u32), s.file, old.map_or(s.unit, |a| a.unit), m));
                drawn.push((None, Some(c), customs[c].bbox));
            } else {
                if !old.is_some_and(|a| same(&m, &Mat4::from_cols_array(&a.matrix))) {
                    if let Some(b) = was {
                        changed.add(b);
                    }
                    if let Some(b) = model_box(s.model, m) {
                        changed.add(b);
                    }
                    placed.push((s.model, m));
                }
                if let Some(b) = model_box(s.model, m) {
                    drawn.push((Some((s.model, m)), None, b));
                }
            }
        } else if let Some(c) = o.custom {
            // standalone geometry: filed under the nearest kept instance's unit and bundle
            let centre = (customs[c].bbox.lo + customs[c].bbox.hi) * 0.5;
            let mut near = Vec::new();
            d.world.query(centre.x, centre.z, 200.0, &mut near);
            let host = near.iter().copied().filter(|i| d.kept.contains(i)).min_by(|x, y| {
                let px = Vec3::from(d.world.instances[*x as usize].position);
                let py = Vec3::from(d.world.instances[*y as usize].position);
                px.distance(centre).total_cmp(&py.distance(centre))
            });
            let h = host.map(|i| &d.world.instances[i as usize]);
            changed.add(customs[c].bbox);
            custom_host.push((c, None, h.map_or(0, |h| h.file), h.map_or(0, |h| h.unit), m));
            drawn.push((None, Some(c), customs[c].bbox));
        }
    }
    // removed: what the blend lost, and layout removals of instances that were never exported
    for &i in &d.kept {
        if !present.contains(&i) {
            ov.removed.push(i);
            let ins = &d.world.instances[i as usize];
            for m in [orig(i), prev(i)] {
                if let Some(b) = model_box(ins.model, m) {
                    changed.add(b);
                }
            }
        }
    }
    for &i in &ov0.removed {
        if !d.exported.contains(&i) && !present.contains(&i) {
            ov.removed.push(i);
        }
    }
    ov.removed.sort_unstable();
    ov.removed.dedup();
    for (k, a0) in ov0.added.iter().enumerate() {
        if !present_copies.contains(&k) {
            if let Some(b) = model_box(d.world.instances[a0.src as usize].model, Mat4::from_cols_array(&a0.matrix)) {
                changed.add(b);
            }
        }
    }

    // ---- custom meshes, model space of their own matrix; standalone ones are numbered after every copy
    let mut out_bin: Vec<u8> = Vec::new();
    let mut standalone = 0usize;
    for (k, &(c, idx, file, unit, m)) in custom_host.iter().enumerate() {
        let cm = &customs[c];
        let inv = m.inverse();
        let nrm = Mat3::from_mat4(m).transpose();
        let mut subs = Vec::new();
        let mut bb = Aabb::empty();
        for (s, p, nr, uv, col, idx) in &cm.subs {
            let offset = out_bin.len() as u64;
            for v in 0..p.len() {
                let lp = inv.transform_point3(Vec3::from(p[v]));
                bb.add(lp);
                let ln = (nrm * Vec3::from(nr[v])).normalize_or_zero();
                for x in lp.to_array().into_iter().chain(ln.to_array()).chain(uv[v]) {
                    out_bin.extend_from_slice(&x.to_le_bytes());
                }
                out_bin.extend_from_slice(&col[v]);
            }
            for i in idx {
                out_bin.extend_from_slice(&i.to_le_bytes());
            }
            let tex = s.tex.as_deref().map(|t| u64::from_str_radix(t, 16)).transpose()?;
            subs.push(CustomSub { tex, cutout: s.cutout, blend: s.blend, verts: s.verts, tris: s.tris, offset });
        }
        let centre = (bb.lo + bb.hi) * 0.5;
        let radius = (bb.hi - bb.lo).length() * 0.5;
        ov.custom.push(CustomMesh {
            model: CUSTOM_MODEL | k as u64,
            idx,
            template: cm.model,
            file,
            unit,
            matrix: m.to_cols_array(),
            sphere: [centre.x, centre.y, centre.z, radius],
            subs,
        });
        if idx.is_none() {
            ov.pvs_free.push((n + ov.added.len() + standalone) as u32);
            standalone += 1;
        }
    }
    ov.pvs_free.sort_unstable();
    ov.custom_bin = Some("city-meshes.bin".into());
    // Backdrop stand-ins are low-detail copies of whole units as shipped: any unit edited here would show its old
    // buildings from afar, so they go (the unit's real instances are drawn instead).
    let mut units: HashSet<u32> = ov0.removed_units.iter().copied().collect();
    units.extend(ov.removed.iter().map(|&i| d.world.instances[i as usize].unit));
    units.extend(custom_host.iter().filter_map(|h| h.1).filter(|&i| (i as usize) < n).map(|i| d.world.instances[i as usize].unit));
    ov.removed_units = units.into_iter().collect();
    ov.removed_units.sort_unstable();

    // ---- drawn geometry near the changes
    let mut render: TriHash<()> = TriHash::new(BACKED_M);
    for (rm, c, b) in &drawn {
        if !changed.hits(&b.grow(2.0)) {
            continue;
        }
        if let Some((model, m)) = rm {
            if let Some(g) = d.models.get(model) {
                for t in g.tris.iter().chain(&g.decals) {
                    render.add(t.map(|v| m.transform_point3(v)), ());
                }
            }
        }
        if let Some(c) = c {
            for t in customs[*c].tris(false) {
                render.add(t, ());
            }
        }
    }

    // what the game drew before the edits (the layout's state), near the changes
    let mut render0: TriHash<()> = TriHash::new(BACKED_BEFORE_M);
    {
        let removed0: HashSet<u32> = ov0.removed.iter().copied().collect();
        let mut add_model = |model: u64, m: Mat4| {
            if let Some(g) = d.models.get(&model) {
                if changed.hits(&Aabb::of_model(m, g.lo, g.hi).grow(2.0)) {
                    for t in g.tris.iter().chain(&g.decals) {
                        render0.add(t.map(|v| m.transform_point3(v)), ());
                    }
                }
            }
        };
        for &i in &d.kept {
            if !removed0.contains(&i) {
                add_model(d.world.instances[i as usize].model, prev(i));
            }
        }
        for a0 in &ov0.added {
            add_model(d.world.instances[a0.src as usize].model, Mat4::from_cols_array(&a0.matrix));
        }
    }
    // a polygon goes when drawn geometry backed it before the edits and none does now
    // (the loose test is for walls only: a floor kept or dropped on a loose match could open holes under the car)
    let lost = |tris: &[[Vec3; 3]], steep: bool| {
        backed(&render0, tris, if steep { BACKED_BEFORE_M } else { BACKED_M }) && !backed(&render, tris, BACKED_M)
    };
    // ---- collision: candidates near changes, kept only while drawn geometry backs them
    let kept_mask = |p: Vec3| ov0.kept(p.x, p.z);
    let drop0: HashSet<PolyRef> = ov0.collision.drop.iter().copied().collect();
    let mut drop: Vec<PolyRef> = ov0.collision.drop.clone();
    let (mut dropped, mut kept_ai_unbacked, mut kept_ai_m2) = (0usize, 0usize, 0.0f32);
    let mut road_gaps = Vec::new();
    let mut final_col: TriHash<(u32, bool)> = TriHash::new(6.0);
    let area = |t: &[Vec3; 3]| (t[1] - t[0]).cross(t[2] - t[0]).length() * 0.5;
    let near_custom = {
        let mut r = Regions::default();
        for c in &customs {
            r.add(c.bbox.grow(8.0));
        }
        for (model, m) in &placed {
            if let Some(b) = model_box(*model, *m) {
                r.add(b.grow(8.0));
            }
        }
        for t in &hand {
            let mut b = Aabb::empty();
            t.iter().for_each(|v| b.add(*v));
            r.add(b.grow(8.0));
        }
        r
    };
    let mut tall_diag: HashMap<&str, usize> = HashMap::new();
    for p in &d.polys {
        if drop0.contains(&p.r) || !kept_mask(p.centre) {
            continue;
        }
        let b = Aabb { lo: p.lo, hi: p.hi };
        if p.hi.y - p.lo.y > 15.0 && p.normal.y.abs() < 0.3 {
            let k = if !changed.hits(&b) { "outside-changes" } else if backed(&render, &p.tris, BACKED_M) { "still-drawn" } else if !backed(&render0, &p.tris, BACKED_BEFORE_M) { "never-drawn" } else { "dropped" };
            *tall_diag.entry(k).or_default() += 1;
        }
        if changed.hits(&b) && lost(&p.tris, p.normal.y.abs() < 0.7) {
            // road: flat AI-tagged polygons (steep collision near roads carries AI tags too, and is no road)
            if p.ai && p.normal.y > 0.7 {
                // road collision is never dropped: a road surface deleted in Blender is listed instead
                if kept_ai_unbacked < 200 {
                    road_gaps.push(p.centre.to_array().map(|v| v.round()));
                }
                kept_ai_unbacked += 1;
                kept_ai_m2 += p.tris.iter().map(area).sum::<f32>();
            } else {
                drop.push(p.r);
                dropped += 1;
                continue;
            }
        }
        if near_custom.hits(&b) {
            let steep = p.normal.y.abs() < 0.5;
            for t in &p.tris {
                final_col.add(*t, (p.props, steep));
            }
        }
    }
    // the layout's extra collision: copies follow moved/added structures, walls are their boxes and the boundary
    let mut extras_dropped = 0usize;
    let mut copies = Vec::new();
    for c in &ov0.collision.copies {
        let m = Mat4::from_cols_array(&c.delta);
        let mut keep = Vec::new();
        for r in &c.polys {
            let Some(s) = d.lists.get(r[0] as usize).and_then(|l| l.soups.get(r[1] as usize)) else { continue };
            let Some(p) = s.polys.get(r[2] as usize) else { continue };
            let v = |k: u8| m.transform_point3(Vec3::from(s.vertices[k as usize]));
            let mut tris = vec![[v(p.v[0]), v(p.v[1]), v(p.v[2])]];
            if let Some(k) = p.v3 {
                tris.push([v(p.v[0]), v(p.v[2]), v(k)]);
            }
            let mut b = Aabb::empty();
            tris.iter().flatten().for_each(|q| b.add(*q));
            let n = (tris[0][1] - tris[0][0]).cross(tris[0][2] - tris[0][0]).normalize_or_zero();
            if changed.hits(&b) && lost(&tris, n.y.abs() < 0.7) {
                extras_dropped += 1;
                continue;
            }
            keep.push(*r);
        }
        if !keep.is_empty() {
            copies.push(bp_world::city::CollisionCopy { polys: keep, delta: c.delta });
        }
    }
    let boundary = |w: &Wall| {
        let (e0, e1) = (Vec3::from(w.corners[0]), Vec3::from(w.corners[1]));
        let along = (e1 - e0).normalize_or_zero();
        let side = Vec3::new(-along.z, 0.0, along.x) * 2.0;
        let mid = (e0 + e1) * 0.5;
        ov0.kept(mid.x + side.x, mid.z + side.z) != ov0.kept(mid.x - side.x, mid.z - side.z)
    };
    let mut walls = Vec::new();
    let mut boundary_walls = 0usize;
    for w in &ov0.collision.walls {
        if boundary(w) {
            boundary_walls += 1;
            walls.push(w.clone());
            continue;
        }
        let c = w.corners.map(Vec3::from);
        let tris = [[c[0], c[1], c[2]], [c[0], c[2], c[3]]];
        let mut b = Aabb::empty();
        c.iter().for_each(|q| b.add(*q));
        // generated boxes have no drawn surface of their own: they go with the structure they stood in
        if changed.hits(&b) && !backed(&render, &tris, 2.0 * BACKED_M) {
            extras_dropped += 1;
            continue;
        }
        walls.push(w.clone());
    }
    for w in &walls {
        let c = w.corners.map(Vec3::from);
        for t in [[c[0], c[1], c[2]], [c[0], c[2], c[3]]] {
            final_col.add(t, (w.props, true));
        }
    }
    ov.collision.copies = copies;
    ov.collision.walls = walls;
    drop.sort_unstable();
    drop.dedup();
    ov.collision.drop = drop;

    // ---- collision for faces made in Blender (not on the retail model's surface) that nothing collides with yet
    let mut original: TriHash<()> = TriHash::new(ORIGINAL_M);
    for (model, m) in &edited_original {
        if let Some(g) = d.models.get(model) {
            for t in &g.tris {
                original.add(t.map(|v| m.transform_point3(v)), ());
            }
        }
    }
    let mode = |steep: bool| {
        let mut c: HashMap<u32, usize> = HashMap::new();
        for p in &d.polys {
            if !p.ai && (p.normal.y.abs() < 0.5) == steep {
                *c.entry(p.props).or_default() += 1;
            }
        }
        c.into_iter().max_by_key(|(_, n)| *n).map_or(0x7FFF, |(p, _)| p)
    };
    let (wall_word, floor_word) = (mode(true), mode(false));
    let mut tris_out = Vec::new();
    for &(c, ..) in &custom_host {
        for t in customs[c].tris(true) {
            if area(&t) < MIN_COLLIDER_M2 {
                continue;
            }
            let s = samples(&[t]);
            let new_face = s.iter().filter(|p| original.nearest(**p, |_, _| true).is_none()).count() * 2 > s.len();
            if !new_face {
                continue;
            }
            let covered = s.iter().filter(|p| final_col.nearest(**p, |_, _| true).is_some_and(|(dd, _)| dd <= COVERED_M)).count() * 2 >= s.len();
            if covered {
                continue;
            }
            let steep = (t[1] - t[0]).cross(t[2] - t[0]).normalize_or_zero().y.abs() < 0.5;
            let centre = (t[0] + t[1] + t[2]) / 3.0;
            let props = final_col
                .nearest(centre, |_, (props, st)| st == steep && (props & 0x7FFF) == 0x7FFF)
                .map(|(_, (p, _))| p)
                .unwrap_or(if steep { wall_word } else { floor_word });
            tris_out.push(Tri { corners: t.map(|v| v.to_array()), props: (props & !0x7FFF) | 0x7FFF });
        }
    }
    // moved and duplicated retail meshes: every solid face that nothing collides with yet
    let mut placed_tris = 0usize;
    for (model, m) in &placed {
        let Some(g) = d.models.get(model) else { continue };
        for t in &g.tris {
            let t = t.map(|v| m.transform_point3(v));
            if area(&t) < MIN_COLLIDER_M2 {
                continue;
            }
            let s = samples(&[t]);
            if s.iter().filter(|p| final_col.nearest(**p, |_, _| true).is_some_and(|(dd, _)| dd <= COVERED_M)).count() * 2 >= s.len() {
                continue;
            }
            let steep = (t[1] - t[0]).cross(t[2] - t[0]).normalize_or_zero().y.abs() < 0.5;
            let centre = (t[0] + t[1] + t[2]) / 3.0;
            let props = final_col
                .nearest(centre, |_, (props, st)| st == steep && (props & 0x7FFF) == 0x7FFF)
                .map(|(_, (p, _))| p)
                .unwrap_or(if steep { wall_word } else { floor_word });
            tris_out.push(Tri { corners: t.map(|v| v.to_array()), props: (props & !0x7FFF) | 0x7FFF });
            placed_tris += 1;
        }
    }
    // hand-made collision: always added, with the surface of the nearest polygon of its kind (walls, floors)
    for t in &hand {
        if area(t) < 1e-4 {
            continue;
        }
        let steep = (t[1] - t[0]).cross(t[2] - t[0]).normalize_or_zero().y.abs() < 0.5;
        let centre = (t[0] + t[1] + t[2]) / 3.0;
        let props = final_col
            .nearest(centre, |_, (props, st)| st == steep && (props & 0x7FFF) == 0x7FFF)
            .map(|(_, (p, _))| p)
            .unwrap_or(if steep { wall_word } else { floor_word });
        tris_out.push(Tri { corners: t.map(|v| v.to_array()), props: (props & !0x7FFF) | 0x7FFF });
    }
    let generated = tris_out.len();
    ov.collision.tris = tris_out;

    // ---- check: wall collision left standing inside the footprints of removed buildings
    let dropped_set: HashSet<PolyRef> = ov.collision.drop.iter().copied().collect();
    let mut walls_left: TriHash<u8> = TriHash::new(1.0);
    let removed_buildings: Vec<&audit::Rec> = a
        .recs
        .iter()
        .filter(|r| matches!(r.cat, "apartment" | "house" | "office" | "tower" | "shop" | "warehouse" | "industrial") && ov.removed.binary_search(&r.idx).is_ok())
        .collect();
    let mut rb = Regions::default();
    for r in &removed_buildings {
        rb.add(Aabb { lo: Vec3::new(r.pos[0] - 80.0, r.base - 5.0, r.pos[2] - 80.0), hi: Vec3::new(r.pos[0] + 80.0, r.top + 5.0, r.pos[2] + 80.0) });
    }
    for p in &d.polys {
        if p.normal.y.abs() < 0.7 && !dropped_set.contains(&p.r) && kept_mask(p.centre) && rb.hits(&Aabb { lo: p.lo, hi: p.hi }) {
            // 0: drawn now (visible wall), 1: retail invisible blocker, 2: invisible wall left by the edits
            let tag = if backed(&render, &p.tris, BACKED_M) { 0 } else if !backed(&render0, &p.tris, BACKED_BEFORE_M) { 1 } else { 2 };
            for t in &p.tris {
                walls_left.add(*t, tag);
            }
        }
    }
    let (mut clear, mut left_drawn, mut left_blocker, mut left_invisible) = (0usize, 0usize, 0usize, 0usize);
    for r in &removed_buildings {
        let Some(f) = a.foot.get(&r.idx) else { continue };
        let c = (f[0] + f[1] + f[2] + f[3]) * 0.25;
        let mut hit = [false; 3];
        for k in 0..4 {
            for t in [0.25f32, 0.5] {
                let q2 = c.lerp(f[k], t);
                for y in [r.base + 2.0, r.base + (r.top - r.base).min(12.0) * 0.6] {
                    for tag in 0..3u8 {
                        if walls_left.nearest(Vec3::new(q2.x, y, q2.y), |_, t| t == tag).is_some() {
                            hit[tag as usize] = true;
                        }
                    }
                }
            }
        }
        if hit[2] { left_invisible += 1 } else if hit[0] { left_drawn += 1 } else if hit[1] { left_blocker += 1 } else { clear += 1 }
    }

    // ---- report: the road network first
    let road_reason = |r: &str| matches!(r, "road-surface" | "merged-block" | "over-road" | "tilted");
    let removed_set: HashSet<u32> = ov.removed.iter().copied().collect();
    let edited_set: HashSet<u32> = custom_host.iter().filter_map(|h| h.1).collect();
    let (mut road_total, mut road_removed, mut road_edited) = (0usize, 0usize, 0usize);
    let mut road_removed_list = Vec::new();
    for r in &a.recs {
        if road_reason(r.reason) {
            road_total += 1;
            if removed_set.contains(&r.idx) {
                road_removed += 1;
                road_removed_list.push(serde_json::json!({"idx": r.idx, "model": r.model, "reason": r.reason, "pos": r.pos}));
            } else if edited_set.contains(&r.idx) {
                road_edited += 1;
            }
        }
    }
    std::fs::write(out.join("city-meshes.bin"), &out_bin)?;
    std::fs::write(out.join("city-overrides.json"), serde_json::to_string(&ov)?)?;
    let report = serde_json::json!({
        "instances": {"removed": ov.removed.len(), "moved": n_moved, "copies": ov.added.len(), "edited": n_edited,
                      "copies_edited": n_copies_edited, "standalone": standalone, "custom_meshes": ov.custom.len(),
                      "custom_bin_mb": out_bin.len() as f64 / 1e6},
        "road_instances": {"total": road_total, "unchanged": road_total - road_removed - road_edited, "edited_in_blender": road_edited,
                           "removed": road_removed, "removed_list": road_removed_list},
        "collision": {"dropped": dropped, "road_kept_without_surface": kept_ai_unbacked, "road_kept_without_surface_m2": kept_ai_m2.round(),
                      "layout_extras_dropped": extras_dropped, "generated_for_placed_objects": placed_tris, "hand_made_tris": hand.len(), "placed_objects": placed.len(), "boundary_walls_kept": boundary_walls, "generated_tris": generated},
        "road_without_surface_first_200": road_gaps,
        "tall_walls_15m": tall_diag,
        "removed_building_footprints": {"total": removed_buildings.len(), "clear": clear,
            "invisible_walls_left": left_invisible, "visible_walls_inside": left_drawn, "only_retail_invisible_blockers": left_blocker},
        "spawn_kept": ov.spawn.is_some_and(|(p, _)| ov.kept(p[0], p[2])),
    });
    Ok(report)
}
