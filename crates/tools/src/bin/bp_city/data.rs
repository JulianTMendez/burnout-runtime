//! Loads what the city tools need from the install: world instances, model geometry (LOD0, model
//! space), WORLDCOL polygons with their identities, AI sections, triggers and props.

use anyhow::{Context, Result};
use assets::Install;
use bp_world::{props::PropCatalog, ModelLoader, WorldIndex};
use collision_bp::SoupList;
use glam::{Mat4, Vec3};
use std::collections::{HashMap, HashSet};
use std::path::Path;

/// Triangles of a model's LOD0 (alpha-blended decal meshes left out), model space.
pub struct ModelGeo {
    pub tris: Vec<[Vec3; 3]>,
    pub lo: Vec3,
    pub hi: Vec3,
    pub radius: f32,
    /// Share of triangles in alpha-cutout meshes (foliage, fences).
    pub cutout: f32,
    /// Triangles of the alpha-blended layers left out of `tris` (road surfaces drawn as decals, markings).
    pub decals: Vec<[Vec3; 3]>,
}

/// One collision polygon (a triangle or a quad split into two triangles).
pub struct CPoly {
    pub r: [u32; 3],
    pub tris: Vec<[Vec3; 3]>,
    pub props: u32,
    pub ai: bool,
    pub normal: Vec3,
    pub centre: Vec3,
    pub lo: Vec3,
    pub hi: Vec3,
}

pub struct Data {
    pub inst: &'static Install,
    pub world: WorldIndex,
    pub kept: HashSet<u32>,
    /// Instances the Blender export contained (`exported.json` beside kept.json). Only these can have been
    /// deleted by the user; the rest (water, non-mesh instances) were never in the blend.
    pub exported: HashSet<u32>,
    pub models: HashMap<u64, ModelGeo>,
    pub lists: Vec<SoupList>,
    pub polys: Vec<CPoly>,
    pub ai: Vec<bp_ai::AiSection>,
    pub triggers: bp_events::data::triggers::Triggers,
    pub props: PropCatalog,
    pub roads: Vec<bp_events::catalog::Road>,
}

pub fn open_install(game_dir: Option<&Path>) -> Result<&'static Install> {
    let root = platform::install::detect(game_dir).context("no Burnout Paradise install found (use --game-dir)")?;
    Ok(Box::leak(Box::new(Install::open(&root)?)))
}

pub fn read_kept(path: &Path, world: &WorldIndex) -> Result<HashSet<u32>> {
    let v: serde_json::Value = serde_json::from_slice(&std::fs::read(path).with_context(|| path.display().to_string())?)?;
    let mut kept = HashSet::new();
    for k in v["kept"].as_array().context("kept.json: no kept array")? {
        let idx = k["idx"].as_u64().context("kept idx")? as u32;
        let model = u64::from_str_radix(k["model"].as_str().context("kept model")?, 16)?;
        let ins = world.instances.get(idx as usize).with_context(|| format!("kept index {idx} past the world index"))?;
        anyhow::ensure!(ins.model == model, "kept index {idx}: model {model:016x} in the blend, {:016x} in the install", ins.model);
        kept.insert(idx);
    }
    Ok(kept)
}

impl Data {
    pub fn load(game_dir: Option<&Path>, kept: &Path) -> Result<Data> {
        let t = std::time::Instant::now();
        let inst = open_install(game_dir)?;
        let world = WorldIndex::build(inst)?;
        let exported_path = kept.with_file_name("exported.json");
        let kept = read_kept(kept, &world)?;
        let ex: serde_json::Value = serde_json::from_slice(&std::fs::read(&exported_path).with_context(|| exported_path.display().to_string())?)?;
        let exported: HashSet<u32> = ex["exported"].as_array().context("exported.json: no exported array")?.iter().filter_map(|v| v.as_u64().map(|v| v as u32)).collect();
        eprintln!("world: {} instances, {} kept", world.instances.len(), kept.len());

        let mut loader = ModelLoader::new(inst);
        loader.hide_white = true;
        let mut models = HashMap::new();
        for &i in &kept {
            let ins = &world.instances[i as usize];
            if models.contains_key(&ins.model) {
                continue;
            }
            let Some(m) = loader.load(ins.model, ins.file, 0) else { continue };
            let mut tris = Vec::new();
            let mut decals = Vec::new();
            let mut cut = 0usize;
            let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
            for pm in &m.meshes {
                let p = &pm.mesh.positions;
                if pm.blend {
                    for t in pm.mesh.indices.chunks_exact(3) {
                        decals.push([Vec3::from(p[t[0] as usize]), Vec3::from(p[t[1] as usize]), Vec3::from(p[t[2] as usize])]);
                    }
                    continue;
                }
                for t in pm.mesh.indices.chunks_exact(3) {
                    let tri = [Vec3::from(p[t[0] as usize]), Vec3::from(p[t[1] as usize]), Vec3::from(p[t[2] as usize])];
                    for v in tri {
                        lo = lo.min(v);
                        hi = hi.max(v);
                    }
                    tris.push(tri);
                    cut += pm.cutout as usize;
                }
            }
            loader.take_new_textures();
            if tris.is_empty() {
                continue;
            }
            let cutout = cut as f32 / tris.len() as f32;
            models.insert(ins.model, ModelGeo { tris, lo, hi, radius: m.sphere[3], cutout, decals });
        }
        eprintln!("models: {} loaded ({:.0} s)", models.len(), t.elapsed().as_secs_f32());

        let file = inst.file_index("WORLDCOL.BIN").context("WORLDCOL.BIN missing")?;
        let mut lists = Vec::new();
        for id in inst.ids_of_type(file, 0x43)? {
            let l = inst.load(id, Some(file))?;
            lists.push(collision_bp::parse_soup_list(&l.main).with_context(|| format!("collision list {id:#x}"))?);
        }
        let mut polys = Vec::new();
        for (li, l) in lists.iter().enumerate() {
            for (si, s) in l.soups.iter().enumerate() {
                for (pi, p) in s.polys.iter().enumerate() {
                    let v = |k: u8| Vec3::from(s.vertices[k as usize]);
                    let mut tris = vec![[v(p.v[0]), v(p.v[1]), v(p.v[2])]];
                    if let Some(k) = p.v3 {
                        tris.push([v(p.v[0]), v(p.v[2]), v(k)]);
                    }
                    let n = tris.iter().map(|t| (t[1] - t[0]).cross(t[2] - t[0])).sum::<Vec3>().normalize_or_zero();
                    let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
                    for t in &tris {
                        for q in t {
                            lo = lo.min(*q);
                            hi = hi.max(*q);
                        }
                    }
                    polys.push(CPoly {
                        r: [li as u32, si as u32, pi as u32],
                        tris,
                        props: p.props,
                        ai: (p.props & 0x7FFF) != 0x7FFF,
                        normal: if n.y < 0.0 { -n } else { n },
                        centre: (lo + hi) * 0.5,
                        lo,
                        hi,
                    });
                }
            }
        }
        eprintln!("collision: {} lists, {} polygons", lists.len(), polys.len());
        let (ai, _) = bp_events::data::streets::load_ai(inst)?;
        let triggers = bp_events::data::triggers::load(inst)?;
        let props = PropCatalog::load(inst)?;
        let roads = bp_events::data::streets::load(inst)?;
        eprintln!("ai sections {}, landmarks {}, props {}, roads {} ({:.0} s)", ai.len(), triggers.landmarks.len(), props.placements.len(), roads.len(), t.elapsed().as_secs_f32());
        Ok(Data { inst, world, kept, exported, models, lists, polys, ai, triggers, props, roads })
    }

    pub fn matrix(&self, i: u32) -> Mat4 {
        Mat4::from_cols_array(&self.world.instances[i as usize].matrix)
    }
}
