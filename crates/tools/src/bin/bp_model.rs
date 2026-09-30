//! bp-model: list models in a bundle, export one as OBJ, and render a
//! software preview (side/top/front) for visual verification.

use anyhow::{bail, Context, Result};
use bp_model::{semantic, Model, Renderable, VertexDescriptor};
use bundle::{Bundle, ResourceEntry};
use clap::Parser;
use std::{collections::HashMap, fs::File, io::BufWriter, io::Write, path::PathBuf};

const TYPE_MODEL: u32 = 0x2a;
const TYPE_RENDERABLE: u32 = 0x0c;
const TYPE_VDESC: u32 = 0x0a;

#[derive(Parser)]
#[command(name = "bp-model")]
struct Cli {
    /// Bundle file, or a directory to check every renderable in
    file: PathBuf,
    /// Model resource id (hex). Default: first model.
    #[arg(long)]
    model: Option<String>,
    #[arg(long, default_value_t = 0)]
    lod: usize,
    /// Assemble every part of the first vehicle graphics spec (type 0x10006)
    #[arg(long)]
    vehicle: bool,
    /// With --vehicle: only the first N parts
    #[arg(long)]
    parts: Option<usize>,
    #[arg(long)]
    obj: Option<PathBuf>,
    #[arg(long)]
    preview: Option<PathBuf>,
}

/// Decoded geometry ready for export: positions, normals, uvs, triangle list.
struct Geometry {
    pos: Vec<[f32; 3]>,
    nrm: Vec<[f32; 3]>,
    uv: Vec<[f32; 2]>,
    tris: Vec<[u32; 3]>,
}

struct Ctx<'a> {
    b: &'a Bundle<'a>,
    by_id: HashMap<u64, &'a ResourceEntry>,
}

impl<'a> Ctx<'a> {
    fn new(b: &'a Bundle<'a>) -> Self {
        Ctx { by_id: b.entries.iter().map(|e| (e.id, e)).collect(), b }
    }

    fn imports(&self, e: &ResourceEntry) -> Result<Vec<(u64, u32)>> {
        Ok(self.b.imports(e)?.into_iter().map(|i| (i.id, i.offset)).collect())
    }

    fn renderable(&self, e: &ResourceEntry) -> Result<Renderable> {
        Ok(Renderable::parse(&self.b.block(e, 0)?, &self.b.block(e, 1)?, &self.imports(e)?)?)
    }

    fn descriptor(&self, id: u64) -> Option<VertexDescriptor> {
        let e = self.by_id.get(&id).filter(|e| e.type_id == TYPE_VDESC)?;
        VertexDescriptor::parse(&self.b.block(e, 0).ok()?).ok()
    }

    /// Fraction of a mesh's vertices that look sane when read with `stride` and the
    /// offsets of `d`: position inside the bounding sphere (with slack) and, when a
    /// normal exists, unit length.
    fn score(&self, r: &Renderable, m: &bp_model::Mesh, stride: u32, d: &VertexDescriptor) -> f32 {
        let Some(po) = d.find(semantic::POSITION).map(|e| e.offset) else { return 0.0 };
        let no = d.find(semantic::NORMAL).map(|e| e.offset);
        let [cx, cy, cz, rad] = r.bounding_sphere;
        let mut good = 0;
        for v in m.base_vertex..m.base_vertex + m.num_vertices {
            let Some(p) = r.read_f32s::<3>(stride, v, po) else { return 0.0 };
            let inside = ((p[0] - cx).powi(2) + (p[1] - cy).powi(2) + (p[2] - cz).powi(2)).sqrt() <= rad * 1.2 + 0.01;
            let unit = no.map_or(true, |o| {
                r.read_f32s::<3>(stride, v, o)
                    .is_some_and(|n| ((n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt() - 1.0).abs() < 0.05)
            });
            good += (inside && unit) as u32;
        }
        good as f32 / m.num_vertices.max(1) as f32
    }

    /// Pick (stride, descriptor) for one mesh among its declared descriptors.
    /// HEURISTIC: the declared strides of a mesh's four descriptor slots do not
    /// always agree with the physical layout, so the best-scoring candidate wins.
    fn mesh_layout(&self, r: &Renderable, m: &bp_model::Mesh) -> Option<(u32, VertexDescriptor)> {
        let mut best: Option<(f32, u32, VertexDescriptor)> = None;
        for id in m.descriptors.iter().flatten() {
            let Some(d) = self.descriptor(*id) else { continue };
            let Some(stride) = d.declared_stride() else { continue };
            let sc = self.score(r, m, stride, &d);
            if best.as_ref().is_none_or(|(b, _, _)| sc > *b) {
                best = Some((sc, stride, d));
            }
        }
        best.filter(|(sc, _, _)| *sc >= 0.95).map(|(_, st, d)| (st, d))
    }

    /// Decode all meshes; vertices are duplicated per mesh (no sharing across meshes).
    fn geometry(&self, r: &Renderable) -> Result<Geometry> {
        let mut g = Geometry { pos: vec![], nrm: vec![], uv: vec![], tris: vec![] };
        for m in &r.meshes {
            let Some((stride, d)) = self.mesh_layout(r, m) else { bail!("vertex layout unresolved") };
            let po = d.find(semantic::POSITION).map(|e| e.offset).context("no position")?;
            let no = d.find(semantic::NORMAL).map(|e| e.offset);
            let uo = d.find(semantic::UV0).map(|e| e.offset);
            let first = g.pos.len() as u32;
            for v in m.base_vertex..m.base_vertex + m.num_vertices {
                g.pos.push(r.read_f32s::<3>(stride, v, po).context("position out of range")?);
                g.nrm.push(no.and_then(|o| r.read_f32s::<3>(stride, v, o)).unwrap_or([0.0, 1.0, 0.0]));
                g.uv.push(uo.and_then(|o| r.read_f32s::<2>(stride, v, o)).unwrap_or([0.0, 0.0]));
            }
            for t in 0..m.triangle_count {
                let i = (m.start_index + t * 3) as usize;
                let tri = [0, 1, 2].map(|k| r.indices[i + k] as u32);
                if tri.iter().any(|&x| x < m.base_vertex || x >= m.base_vertex + m.num_vertices) {
                    bail!("index outside mesh vertex range");
                }
                g.tris.push(tri.map(|x| x - m.base_vertex + first));
            }
        }
        Ok(g)
    }
}

fn main() -> Result<()> {
    let cli = Cli::parse();
    if cli.file.is_dir() {
        return check_all(&cli.file);
    }
    let data = std::fs::read(&cli.file).with_context(|| cli.file.display().to_string())?;
    let b = Bundle::parse(&data)?;
    let cx = Ctx::new(&b);
    let models: Vec<&ResourceEntry> = b.entries.iter().filter(|e| e.type_id == TYPE_MODEL).collect();
    for e in &models {
        let m = Model::parse(&b.block(e, 0)?, &cx.imports(e)?)?;
        println!("model {:#010x}: {} LODs {:x?} dist {:?}", e.id, m.lods.len(), m.lods, m.lod_distances);
    }
    if cli.vehicle {
        let se = b.entries.iter().find(|e| e.type_id == 0x10006).context("no graphics spec in bundle")?;
        let spec = bp_model::GraphicsSpec::parse(&b.block(se, 0)?, &cx.imports(se)?)?;
        let mut g = Geometry { pos: vec![], nrm: vec![], uv: vec![], tris: vec![] };
        let (mut placed, mut missing) = (0, 0);
        for part in spec.parts.iter().take(cli.parts.unwrap_or(usize::MAX)) {
            let lod0 = cx.by_id.get(&part.model).and_then(|e| Model::parse(&b.block(e, 0).ok()?, &cx.imports(e).ok()?).ok()).and_then(|m| m.lods.first().copied());
            let Some(re) = lod0.and_then(|id| cx.by_id.get(&id)) else {
                missing += 1;
                continue;
            };
            let pg = cx.geometry(&cx.renderable(re)?)?;
            let base = g.pos.len() as u32;
            let m = part.matrix;
            for (p, n) in pg.pos.iter().zip(&pg.nrm) {
                g.pos.push([0, 1, 2].map(|k| p[0] * m[k] + p[1] * m[4 + k] + p[2] * m[8 + k] + m[12 + k]));
                g.nrm.push([0, 1, 2].map(|k| n[0] * m[k] + n[1] * m[4 + k] + n[2] * m[8 + k]));
            }
            g.uv.extend(&pg.uv);
            g.tris.extend(pg.tris.iter().map(|t| t.map(|i| i + base)));
            placed += 1;
        }
        println!("vehicle: {placed} parts placed, {missing} without geometry in this bundle; {} verts, {} tris", g.pos.len(), g.tris.len());
        if let Some(p) = &cli.preview {
            write_preview(p, &g)?;
        }
        return Ok(());
    }
    let want = cli.model.as_deref().map(|s| u64::from_str_radix(s.trim_start_matches("0x"), 16)).transpose()?;
    let Some(me) = models.iter().find(|e| want.is_none_or(|w| e.id == w)) else { bail!("model not found") };
    let model = Model::parse(&b.block(me, 0)?, &cx.imports(me)?)?;
    let rid = *model.lods.get(cli.lod).context("LOD out of range")?;
    let re = cx.by_id.get(&rid).filter(|e| e.type_id == TYPE_RENDERABLE).context("renderable not in this bundle")?;
    let r = cx.renderable(re)?;
    let g = cx.geometry(&r)?;
    println!(
        "renderable {rid:#x}: {} meshes, {} verts, {} tris, sphere {:?}",
        r.meshes.len(),
        g.pos.len(),
        g.tris.len(),
        r.bounding_sphere
    );
    if let Some(p) = &cli.obj {
        let mut w = BufWriter::new(File::create(p)?);
        for v in &g.pos {
            writeln!(w, "v {} {} {}", v[0], v[1], v[2])?;
        }
        for v in &g.uv {
            writeln!(w, "vt {} {}", v[0], 1.0 - v[1])?;
        }
        for v in &g.nrm {
            writeln!(w, "vn {} {} {}", v[0], v[1], v[2])?;
        }
        for t in &g.tris {
            let f = |i: u32| format!("{0}/{0}/{0}", i + 1);
            writeln!(w, "f {} {} {}", f(t[0]), f(t[1]), f(t[2]))?;
        }
    }
    if let Some(p) = &cli.preview {
        write_preview(p, &g)?;
    }
    Ok(())
}

/// Every renderable in every bundle under `dir`: report layout resolution and
/// sanity of decoded normals/positions.
fn check_all(dir: &std::path::Path) -> Result<()> {
    fn walk(d: &std::path::Path, out: &mut Vec<PathBuf>) {
        if let Ok(rd) = std::fs::read_dir(d) {
            for e in rd.flatten() {
                let p = e.path();
                if p.is_dir() {
                    if p.file_name().is_some_and(|n| n == "DLC Unlocker") {
                        continue;
                    }
                    walk(&p, out)
                } else {
                    out.push(p)
                }
            }
        }
    }
    let mut files = Vec::new();
    walk(dir, &mut files);
    let (mut total, mut parse_fail, mut layout_fail, mut ok, mut bad_normals, mut outside) = (0, 0, 0, 0, 0, 0);
    for f in files {
        let Ok(data) = std::fs::read(&f) else { continue };
        let Ok(b) = Bundle::parse(&data) else { continue };
        let cx = Ctx::new(&b);
        for e in b.entries.iter().filter(|e| e.type_id == TYPE_RENDERABLE) {
            total += 1;
            let Ok(r) = cx.renderable(e) else {
                parse_fail += 1;
                continue;
            };
            let Ok(g) = cx.geometry(&r) else {
                layout_fail += 1;
                continue;
            };
            ok += 1;
            // unit-length normals within 5 % for at least 95 % of vertices
            let unit = g
                .nrm
                .iter()
                .filter(|n| ((n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt() - 1.0).abs() < 0.05)
                .count();
            if unit * 100 < g.nrm.len() * 95 {
                bad_normals += 1;
            }
            let [cx_, cy, cz, rad] = r.bounding_sphere;
            let inside = g
                .pos
                .iter()
                .filter(|p| ((p[0] - cx_).powi(2) + (p[1] - cy).powi(2) + (p[2] - cz).powi(2)).sqrt() <= rad * 1.05 + 0.01)
                .count();
            if inside * 100 < g.pos.len() * 95 {
                outside += 1;
            }
        }
    }
    println!("renderables: {total}  parse-failed: {parse_fail}  layout-unresolved: {layout_fail}  decoded: {ok}");
    println!("decoded but <95% unit normals: {bad_normals}   decoded but <95% verts inside bounding sphere: {outside}");
    Ok(())
}

/// Three orthographic views (side, top, front) with a z-buffer and a headlight
/// on the vertex normal. Just enough to eyeball that geometry is right.
fn write_preview(path: &std::path::Path, g: &Geometry) -> Result<()> {
    const W: usize = 420;
    const H: usize = 300;
    let mut img = vec![0u8; W * 3 * H * 3];
    let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
    for p in &g.pos {
        for k in 0..3 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    // (horizontal axis, vertical axis, depth axis, flip depth)
    let views = [(2usize, 1usize, 0usize, 1.0f32), (0, 2, 1, -1.0), (0, 1, 2, 1.0)];
    for (vi, (hx, vy, dz, dsign)) in views.iter().copied().enumerate() {
        let sx = (W as f32 - 20.0) / (hi[hx] - lo[hx]).max(1e-3);
        let sy = (H as f32 - 20.0) / (hi[vy] - lo[vy]).max(1e-3);
        let s = sx.min(sy);
        let proj = |p: [f32; 3]| ((p[hx] - lo[hx]) * s + 10.0, (H as f32 - 10.0) - (p[vy] - lo[vy]) * s, p[dz] * dsign);
        let mut zbuf = vec![f32::MIN; W * H];
        for t in &g.tris {
            let a = proj(g.pos[t[0] as usize]);
            let b = proj(g.pos[t[1] as usize]);
            let c = proj(g.pos[t[2] as usize]);
            let (minx, maxx) = (a.0.min(b.0).min(c.0).floor().max(0.0) as usize, (a.0.max(b.0).max(c.0).ceil() as usize).min(W - 1));
            let (miny, maxy) = (a.1.min(b.1).min(c.1).floor().max(0.0) as usize, (a.1.max(b.1).max(c.1).ceil() as usize).min(H - 1));
            let area = (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0);
            if area.abs() < 1e-6 {
                continue;
            }
            for y in miny..=maxy {
                for x in minx..=maxx {
                    let (px, py) = (x as f32 + 0.5, y as f32 + 0.5);
                    let w0 = ((b.0 - px) * (c.1 - py) - (b.1 - py) * (c.0 - px)) / area;
                    let w1 = ((c.0 - px) * (a.1 - py) - (c.1 - py) * (a.0 - px)) / area;
                    let w2 = 1.0 - w0 - w1;
                    if w0 < 0.0 || w1 < 0.0 || w2 < 0.0 {
                        continue;
                    }
                    let z = w0 * a.2 + w1 * b.2 + w2 * c.2;
                    if z <= zbuf[y * W + x] {
                        continue;
                    }
                    zbuf[y * W + x] = z;
                    // shade: normal component toward the viewer
                    let mut n = [0f32; 3];
                    for (w, i) in [(w0, t[0]), (w1, t[1]), (w2, t[2])] {
                        for k in 0..3 {
                            n[k] += w * g.nrm[i as usize][k];
                        }
                    }
                    let facing = (n[dz] * dsign).abs().clamp(0.0, 1.0);
                    let v = (60.0 + 190.0 * facing) as u8;
                    let o = ((y * W * 3) + vi * W + x) * 3;
                    img[o..o + 3].copy_from_slice(&[v, v, v]);
                }
            }
        }
    }
    let f = BufWriter::new(File::create(path)?);
    let mut enc = png::Encoder::new(f, (W * 3) as u32, H as u32);
    enc.set_color(png::ColorType::Rgb);
    enc.set_depth(png::BitDepth::Eight);
    enc.write_header()?.write_image_data(&img[..W * 3 * H * 3])?;
    Ok(())
}
