//! City overrides: a redesigned layout of the retail city, written by `bp-city layout` and loaded by
//! `bp-viewer --world --city-overrides <file>`. Roads are never edited: the file only removes, moves and
//! adds world instances (by their `WorldIndex` index), edits non-road collision and props, and names the
//! kept area (everything outside it is dropped: render, collision, props, traffic and events).
//! `bp-city blend` also writes hand-edited geometry from the Blender redesign: `custom` meshes replace (or add to) instances
//! and are read from `custom_bin` beside the file; their collision is rebuilt in `collision.drop` / `collision.tris`.
//! Evidence and workflow: D:\recomp\docs\paradise-city-blender\redesign\README.md.

use super::*;
use collision_bp::{Poly, Soup, SoupList};
use glam::{Mat4, Vec3};
use serde::{Deserialize, Serialize};
use std::sync::OnceLock;

pub const FORMAT: &str = "bp-city-overrides";
pub const VERSION: u32 = 1;

/// A cell mask over the xz plane, run-length encoded (row-major, runs alternate starting with "outside").
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Mask {
    pub x0: f32,
    pub z0: f32,
    pub cell: f32,
    pub w: u32,
    pub h: u32,
    pub runs: Vec<u32>,
    #[serde(skip)]
    bits: Vec<bool>,
}

impl Mask {
    pub fn from_bits(x0: f32, z0: f32, cell: f32, w: u32, h: u32, bits: &[bool]) -> Self {
        let mut runs = Vec::new();
        let (mut cur, mut n) = (false, 0u32);
        for &b in bits {
            if b != cur {
                runs.push(n);
                cur = b;
                n = 0;
            }
            n += 1;
        }
        runs.push(n);
        Mask { x0, z0, cell, w, h, runs, bits: bits.to_vec() }
    }
    fn decode(&mut self) {
        let mut bits = Vec::with_capacity((self.w * self.h) as usize);
        for (k, &n) in self.runs.iter().enumerate() {
            bits.extend(std::iter::repeat(k % 2 == 1).take(n as usize));
        }
        bits.resize((self.w * self.h) as usize, false);
        self.bits = bits;
    }
    pub fn contains(&self, x: f32, z: f32) -> bool {
        let (i, j) = (((x - self.x0) / self.cell).floor(), ((z - self.z0) / self.cell).floor());
        if i < 0.0 || j < 0.0 || i >= self.w as f32 || j >= self.h as f32 {
            return false;
        }
        self.bits[j as usize * self.w as usize + i as usize]
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Moved {
    pub idx: u32,
    pub matrix: [f32; 16],
    /// Placement the instance belongs to (members of one structure share it); informational.
    #[serde(default)]
    pub structure: u32,
}

/// A copy of an existing instance's model at a new place, filed under `unit`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Added {
    pub src: u32,
    pub matrix: [f32; 16],
    pub unit: u32,
    /// Placement the instance belongs to (members of one structure share it); informational.
    #[serde(default)]
    pub structure: u32,
}

/// A collision polygon: ordinal of its list among `WORLDCOL.BIN`'s 0x43 resources (load order), soup, polygon.
pub type PolyRef = [u32; 3];

/// Polygons copied with the transform `delta` applied (new placement times inverse old placement).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CollisionCopy {
    pub polys: Vec<PolyRef>,
    pub delta: [f32; 16],
}

/// A vertical boundary quad (four corners, wound as stored) with the props word to give it.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Wall {
    pub corners: [[f32; 3]; 4],
    pub props: u32,
}

/// A generated collision triangle (from edited Blender geometry) with the props word to give it.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Tri {
    pub corners: [[f32; 3]; 3],
    pub props: u32,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct CollisionEdits {
    pub drop: Vec<PolyRef>,
    pub copies: Vec<CollisionCopy>,
    pub walls: Vec<Wall>,
    #[serde(default)]
    pub tris: Vec<Tri>,
}

/// One material's part of a custom mesh: `verts` records of (position 3f, normal 3f, uv 2f, rgba 4u8) at `offset` in
/// the custom bin, followed by `tris` x 3 u32 indices. Model space of the owning `CustomMesh`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CustomSub {
    /// Slot-0 texture (resource id); the template model's mesh with this texture gives the shader and other slots.
    pub tex: Option<u64>,
    pub cutout: bool,
    pub blend: bool,
    pub verts: u32,
    pub tris: u32,
    pub offset: u64,
}

pub const CUSTOM_VERTEX_BYTES: usize = 36;

/// Geometry edited in Blender, drawn as model `model` (a synthetic id): it replaces instance `idx`'s model, or, with
/// no `idx`, is a new instance placed at `matrix` (added after every `added` copy, in this order).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CustomMesh {
    pub model: u64,
    pub idx: Option<u32>,
    /// Retail model whose materials the submeshes reuse.
    pub template: Option<u64>,
    /// Bundle to resolve the template and textures in.
    pub file: u32,
    pub unit: u32,
    pub matrix: [f32; 16],
    /// Bounding sphere (model space): centre, radius.
    pub sphere: [f32; 4],
    pub subs: Vec<CustomSub>,
}

impl CustomSub {
    /// Decodes this part from the custom bin.
    pub fn decode(&self, bin: &[u8]) -> Option<bp_model::DecodedMesh> {
        let (n, t, o) = (self.verts as usize, self.tris as usize, self.offset as usize);
        let vb = bin.get(o..o + n * CUSTOM_VERTEX_BYTES)?;
        let ib = bin.get(o + n * CUSTOM_VERTEX_BYTES..o + n * CUSTOM_VERTEX_BYTES + t * 12)?;
        let f = |b: &[u8], k: usize| f32::from_le_bytes(b[k * 4..k * 4 + 4].try_into().unwrap());
        let mut m = bp_model::DecodedMesh {
            positions: Vec::with_capacity(n),
            normals: Vec::with_capacity(n),
            uvs: Vec::with_capacity(n),
            uvs1: vec![[0.0; 2]; n],
            tangents: vec![[0.0; 3]; n],
            colors: Vec::with_capacity(n),
            indices: ib.chunks_exact(4).map(|c| u32::from_le_bytes(c.try_into().unwrap())).collect(),
            skin: Vec::new(),
        };
        for r in vb.chunks_exact(CUSTOM_VERTEX_BYTES) {
            m.positions.push([f(r, 0), f(r, 1), f(r, 2)]);
            m.normals.push([f(r, 3), f(r, 4), f(r, 5)]);
            m.uvs.push([f(r, 6), f(r, 7)]);
            m.colors.push([r[32], r[33], r[34], r[35]]);
        }
        (m.indices.iter().all(|&i| (i as usize) < n)).then_some(m)
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PropAdded {
    /// Index into `PropCatalog::placements` of the placement to copy.
    pub src: u32,
    pub matrix: [f32; 16],
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct PropEdits {
    /// Indices into `PropCatalog::placements` (as loaded) to drop.
    pub removed: Vec<u32>,
    pub moved: Vec<Moved>,
    pub added: Vec<PropAdded>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CityOverrides {
    pub format: String,
    pub version: u32,
    /// `WorldIndex::instances.len()` and a checksum of (model, unit) over them: the file is tied to one install.
    pub instance_count: usize,
    pub instance_checksum: u64,
    pub kept: Mask,
    pub removed: Vec<u32>,
    pub moved: Vec<Moved>,
    pub added: Vec<Added>,
    /// Instances (by index; added ones count on from `instance_count`) drawn regardless of PVS residency.
    pub pvs_free: Vec<u32>,
    /// Units wholly outside the kept area: their backdrop stand-ins are dropped wherever they stand.
    pub removed_units: Vec<u32>,
    /// Instances kept even when their position is outside the kept area (water planes that reach into it).
    #[serde(default)]
    pub keep_always: Vec<u32>,
    pub collision: CollisionEdits,
    pub props: PropEdits,
    /// Player start (position, heading direction) inside the kept area.
    pub spawn: Option<([f32; 3], [f32; 3])>,
    /// Hand-edited geometry (see `CustomMesh`) and its bin, relative to this file.
    #[serde(default)]
    pub custom: Vec<CustomMesh>,
    #[serde(default)]
    pub custom_bin: Option<String>,
}

pub fn instance_checksum(instances: &[Instance]) -> u64 {
    let mut h: u64 = 0xcbf29ce484222325;
    for i in instances {
        for b in i.model.to_le_bytes().into_iter().chain(i.unit.to_le_bytes()) {
            h = (h ^ b as u64).wrapping_mul(0x100000001b3);
        }
    }
    h
}

static ACTIVE: OnceLock<CityOverrides> = OnceLock::new();
static CUSTOM: OnceLock<(std::collections::HashMap<u64, usize>, Vec<u8>)> = OnceLock::new();

/// The custom mesh drawn as `model`, and the bin its parts are read from.
pub fn custom(model: u64) -> Option<(&'static CustomMesh, &'static [u8])> {
    let ov = ACTIVE.get()?;
    let (map, bin) = CUSTOM.get()?;
    map.get(&model).map(|&k| (&ov.custom[k], bin.as_slice()))
}

/// Loads the overrides for the whole process (before any world data is loaded): `WorldIndex::build`,
/// `PropCatalog::load` and the viewer's collision apply them, and `assets::area` gets the kept area.
pub fn activate(path: &std::path::Path) -> anyhow::Result<&'static CityOverrides> {
    let ov = CityOverrides::load(path)?;
    anyhow::ensure!(ACTIVE.set(ov).is_ok(), "city overrides already active");
    let ov = ACTIVE.get().unwrap();
    let bin = match &ov.custom_bin {
        Some(name) => {
            let p = path.parent().unwrap_or(std::path::Path::new(".")).join(name);
            std::fs::read(&p).map_err(|e| anyhow::anyhow!("{}: {e}", p.display()))?
        }
        None => Vec::new(),
    };
    let map = ov.custom.iter().enumerate().map(|(k, c)| (c.model, k)).collect();
    tracing::info!("city overrides: {} custom meshes ({:.1} MB)", ov.custom.len(), bin.len() as f64 / 1e6);
    let _ = CUSTOM.set((map, bin));
    assets::area::set(move |x, z| ov.kept(x, z));
    Ok(ov)
}

pub fn active() -> Option<&'static CityOverrides> {
    ACTIVE.get()
}

impl CityOverrides {
    pub fn load(path: &std::path::Path) -> anyhow::Result<Self> {
        let mut ov: CityOverrides = serde_json::from_slice(&std::fs::read(path)?)?;
        anyhow::ensure!(ov.format == FORMAT && ov.version == VERSION, "{}: not a {FORMAT} v{VERSION} file", path.display());
        ov.kept.decode();
        Ok(ov)
    }
    pub fn kept(&self, x: f32, z: f32) -> bool {
        self.kept.contains(x, z)
    }
}

impl WorldIndex {
    /// Apply city overrides: removals, moves and copies; instances outside the kept area are dropped.
    /// Indices of existing instances stay valid (removed ones only leave the spatial grid).
    pub fn apply_city(&mut self, ov: &CityOverrides) -> anyhow::Result<()> {
        anyhow::ensure!(
            self.instances.len() == ov.instance_count && instance_checksum(&self.instances) == ov.instance_checksum,
            "city overrides were made for another install ({} instances here, {} in the file)",
            self.instances.len(),
            ov.instance_count
        );
        let set = |ins: &mut Instance, m: [f32; 16]| {
            ins.matrix = m;
            ins.position = [m[12], m[13], m[14]];
        };
        for m in &ov.moved {
            set(&mut self.instances[m.idx as usize], m.matrix);
        }
        for a in &ov.added {
            let mut ins = self.instances[a.src as usize];
            set(&mut ins, a.matrix);
            ins.unit = a.unit;
            ins.stand_in_for = None;
            self.instances.push(ins);
        }
        for c in &ov.custom {
            match c.idx {
                Some(i) => {
                    if let Some(ins) = self.instances.get_mut(i as usize) {
                        ins.model = c.model;
                        set(ins, c.matrix);
                    }
                }
                None => {
                    let mut ins = Instance { model: c.model, file: c.file, matrix: c.matrix, position: [0.0; 3], scale: 1.0, unit: c.unit, stand_in_for: None, max_draw_sq: 0.0 };
                    set(&mut ins, c.matrix);
                    let len = |a: usize| (c.matrix[a].powi(2) + c.matrix[a + 1].powi(2) + c.matrix[a + 2].powi(2)).sqrt();
                    ins.scale = len(0).max(len(4)).max(len(8));
                    self.instances.push(ins);
                }
            }
        }
        let mut removed: HashSet<u32> = ov.removed.iter().copied().collect();
        let always: HashSet<u32> = ov.keep_always.iter().copied().collect();
        for (i, ins) in self.instances.iter().enumerate() {
            if always.contains(&(i as u32)) {
                continue;
            }
            // Outside the kept area everything goes, backdrop stand-ins included. Stand-ins of edited units inside it
            // stay: they are low-detail distant copies, and moved or added structures are drawn outside the PVS.
            if !ov.kept(ins.position[0], ins.position[2]) || ins.stand_in_for.is_some_and(|u| ov.removed_units.contains(&u)) {
                removed.insert(i as u32);
            }
        }
        self.pvs_free = ov.pvs_free.iter().copied().collect();
        self.grid.clear();
        for (i, ins) in self.instances.iter().enumerate() {
            if !removed.contains(&(i as u32)) {
                self.grid.entry(cell_of(ins.position[0], ins.position[2])).or_default().push(i as u32);
            }
        }
        tracing::info!(
            "city overrides: {} removed, {} moved, {} added, {} custom, {} drawn outside the PVS",
            removed.len(),
            ov.moved.len(),
            ov.added.len(),
            ov.custom.len(),
            self.pvs_free.len()
        );
        Ok(())
    }
}

/// Collision edits over the lists in `WORLDCOL.BIN` load order: drops listed and outside-the-kept-area
/// polygons, then appends the copies and boundary walls as extra soups (one more list).
pub fn apply_collision(lists: &mut [SoupList], ov: &CityOverrides) -> SoupList {
    // Copies read the original geometry, so gather them before anything is dropped.
    let mut extra: Vec<Soup> = Vec::new();
    let mut all = Vec::new();
    for c in &ov.collision.copies {
        let m = Mat4::from_cols_array(&c.delta);
        let tris: Vec<([[f32; 3]; 4], bool, u32, [u8; 4])> = c
            .polys
            .iter()
            .filter_map(|r| {
                let s = lists.get(r[0] as usize)?.soups.get(r[1] as usize)?;
                let p = s.polys.get(r[2] as usize)?;
                let v = |k: u8| m.transform_point3(Vec3::from(s.vertices[k as usize])).to_array();
                Some(([v(p.v[0]), v(p.v[1]), v(p.v[2]), p.v3.map_or([0.0; 3], v)], p.v3.is_some(), p.props, p.tail))
            })
            .collect();
        all.extend(tris);
    }
    all.extend(ov.collision.walls.iter().map(|w| (w.corners, true, w.props, [0; 4])));
    all.extend(ov.collision.tris.iter().map(|t| ([t.corners[0], t.corners[1], t.corners[2], [0.0; 3]], false, t.props, [0; 4])));
    pack(&mut extra, all);

    let drop: HashSet<PolyRef> = ov.collision.drop.iter().copied().collect();
    let mut dropped = 0usize;
    for (li, list) in lists.iter_mut().enumerate() {
        for (si, s) in list.soups.iter_mut().enumerate() {
            let verts = &s.vertices;
            let before = s.polys.len();
            let mut pi = 0u32;
            s.polys.retain(|p| {
                let r = [li as u32, si as u32, pi];
                pi += 1;
                let (a, b, c) = (verts[p.v[0] as usize], verts[p.v[1] as usize], verts[p.v[2] as usize]);
                let (x, z) = ((a[0] + b[0] + c[0]) / 3.0, (a[2] + b[2] + c[2]) / 3.0);
                !drop.contains(&r) && ov.kept(x, z)
            });
            dropped += before - s.polys.len();
        }
    }
    tracing::info!("city overrides: collision {} polygons dropped, {} soups added", dropped, extra.len());
    let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
    for s in &extra {
        for k in 0..3 {
            lo[k] = lo[k].min(s.min[k]);
            hi[k] = hi[k].max(s.max[k]);
        }
    }
    SoupList { min: lo, max: hi, soups: extra }
}

/// Packs world-space polygons into soups of at most 255 vertices (u8 indices), each soup spatially compact
/// (polygons sorted by 32 m cell, a soup closed once it would grow past 48 m): the collision broad phase
/// registers a soup in every cell its box touches.
fn pack(out: &mut Vec<Soup>, mut polys: Vec<([[f32; 3]; 4], bool, u32, [u8; 4])>) {
    let cell = |p: &([[f32; 3]; 4], bool, u32, [u8; 4])| ((p.0[0][0] / 32.0).floor() as i32, (p.0[0][2] / 32.0).floor() as i32);
    polys.sort_by_key(cell);
    let empty = || Soup { vertices: Vec::new(), polys: Vec::new(), min: [f32::MAX; 3], max: [f32::MIN; 3] };
    let mut cur = empty();
    for (v, quad, props, tail) in polys {
        let n = if quad { 4 } else { 3 };
        let (mut lo, mut hi) = (cur.min, cur.max);
        for p in &v[..n] {
            for k in 0..3 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
        let wide = hi[0] - lo[0] > 48.0 || hi[2] - lo[2] > 48.0;
        if !cur.polys.is_empty() && (cur.vertices.len() + n > 255 || wide) {
            out.push(std::mem::replace(&mut cur, empty()));
        }
        let base = cur.vertices.len() as u8;
        for p in &v[..n] {
            cur.vertices.push(*p);
            for k in 0..3 {
                cur.min[k] = cur.min[k].min(p[k]);
                cur.max[k] = cur.max[k].max(p[k]);
            }
        }
        cur.polys.push(Poly { v: [base, base + 1, base + 2], v3: quad.then_some(base + 3), props, tail });
    }
    if !cur.polys.is_empty() {
        out.push(cur);
    }
}

/// Prop edits: drops removed and outside-the-kept-area placements, moves, then appends copies.
pub fn apply_props(catalog: &mut props::PropCatalog, ov: &CityOverrides) {
    let removed: HashSet<u32> = ov.props.removed.iter().copied().collect();
    let mut added = Vec::new();
    for a in &ov.props.added {
        if let Some(src) = catalog.placements.get(a.src as usize) {
            let mut p = src.clone();
            p.matrix = a.matrix;
            added.push(p);
        }
    }
    for m in &ov.props.moved {
        if let Some(p) = catalog.placements.get_mut(m.idx as usize) {
            // (prop moves reuse `Moved`; `structure` is unused there)
            p.matrix = m.matrix;
        }
    }
    let before = catalog.placements.len();
    let mut i = 0u32;
    catalog.placements.retain(|p| {
        let keep = !removed.contains(&i) && ov.kept(p.matrix[12], p.matrix[14]);
        i += 1;
        keep
    });
    let kept = catalog.placements.len();
    // Copies get fresh per-zone indices past every existing one.
    let mut next = catalog.placements.iter().map(|p| p.index).max().unwrap_or(0) + 1;
    for mut p in added {
        p.index = next;
        next += 1;
        catalog.placements.push(p);
    }
    tracing::info!("city overrides: props {} dropped, {} added", before - kept, catalog.placements.len() - kept);
}
