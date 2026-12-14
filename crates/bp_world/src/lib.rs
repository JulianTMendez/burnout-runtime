//! World layer: instance index over all track units, and on-demand model /
//! material / texture loading. Renderer-agnostic (no GPU types).
//! Evidence: research/formats/world.md.

use assets::{Install, Loaded};
use bp_material::{texture_of_state, Material};
use bp_model::{DecodedMesh, Model, Renderable, VertexDescriptor};
use bp_texture::TextureHeader;
use std::{
    collections::{HashMap, HashSet},
    rc::Rc,
};

pub mod authored;
pub mod city;
pub mod flip;
pub mod pvs;
pub mod props;

pub const TYPE_MODEL: u32 = 0x2a;
pub const TYPE_INSTANCES: u32 = 0x23;
pub const TYPE_VDESC: u32 = 0x0a;
/// Texture states of a material the loader keeps (techniques sample up to seven registers: s0-s6).
pub const SLOTS: usize = 6;
const CELL: f32 = 128.0;

// ---------------------------------------------------------------- instances

#[derive(Debug, Clone, Copy)]
pub struct Instance {
    pub model: u64,
    /// Bundle the instance list came from (preferred when resolving the model).
    pub file: u32,
    /// Column-major 4x4 (glam layout): row-vector rows of the file become columns.
    pub matrix: [f32; 16],
    pub position: [f32; 3],
    /// Largest axis scale of the transform.
    pub scale: f32,
    /// Track unit the instance list belongs to (`TRK_UNIT<n>_GR.BNDL`).
    pub unit: u32,
    /// For a backdrop stand-in (the tail of the list, past its complete instances), the unit it stands in for
    /// (`Instance::muBackdropZoneNumber`, 0xFFFF = none); `None` for a complete instance.
    pub stand_in_for: Option<u32>,
    /// Squared distance beyond which the instance is not drawn (`Instance::mfMaxDrawDistanceSq`); zero throughout the
    /// shipped data, so it is not applied.
    pub max_draw_sq: f32,
}

/// All type-0x23 instances of all track units with a coarse xz grid.
/// Record layout (LIKELY): 0x50 bytes from word0; +0 model slot, +0x10/+0x20/+0x30
/// rotation rows, +0x40 translation.
pub struct WorldIndex {
    pub instances: Vec<Instance>,
    grid: HashMap<(i32, i32), Vec<u32>>,
    pub bounds_min: [f32; 3],
    pub bounds_max: [f32; 3],
    /// Instances drawn whenever they are in range, whatever the PVS says (moved and added by city overrides).
    pub pvs_free: HashSet<u32>,
}

fn cell_of(x: f32, z: f32) -> (i32, i32) {
    ((x / CELL).floor() as i32, (z / CELL).floor() as i32)
}

impl WorldIndex {
    pub fn build(inst: &Install) -> Result<Self, assets::AssetError> {
        let mut instances = Vec::new();
        for file in 0..inst.files.len() as u32 {
            let name = inst.files[file as usize].file_name().and_then(|n| n.to_str()).unwrap_or("");
            if !(name.starts_with("TRK_UNIT") && name.ends_with("_GR.BNDL")) {
                continue;
            }
            let unit = name.trim_start_matches("TRK_UNIT").trim_end_matches("_GR.BNDL").parse::<u32>().unwrap_or(u32::MAX);
            for id in inst.ids_of_type(file, TYPE_INSTANCES)? {
                let l = inst.load(id, Some(file))?;
                let Some(first) = l.main.get(0..4).map(|b| u32::from_le_bytes(b.try_into().unwrap()) as usize) else { continue };
                // InstanceList header: instance array, total entries, complete entries (the rest are stand-ins)
                let complete = l.main.get(8..12).map_or(usize::MAX, |b| u32::from_le_bytes(b.try_into().unwrap()) as usize);
                for (model, off) in &l.imports {
                    let r = *off as usize;
                    if r < first || r + 0x50 > l.main.len() {
                        continue;
                    }
                    let word = |o: usize| u32::from_le_bytes(l.main[r + o..r + o + 4].try_into().unwrap());
                    let stand_in = (r - first) / 0x50 >= complete;
                    let f = |o: usize| f32::from_le_bytes(l.main[r + o..r + o + 4].try_into().unwrap());
                    let mut matrix = [
                        f(0x10), f(0x14), f(0x18), 0.0, //
                        f(0x20), f(0x24), f(0x28), 0.0, //
                        f(0x30), f(0x34), f(0x38), 0.0, //
                        f(0x40), f(0x44), f(0x48), 1.0,
                    ];
                    flip::matrix(&mut matrix);
                    if matrix.iter().any(|v| !v.is_finite()) {
                        continue;
                    }
                    let len = |a: usize| (matrix[a].powi(2) + matrix[a + 1].powi(2) + matrix[a + 2].powi(2)).sqrt();
                    instances.push(Instance {
                        model: *model,
                        file,
                        matrix,
                        position: [matrix[12], matrix[13], matrix[14]],
                        scale: len(0).max(len(4)).max(len(8)),
                        unit,
                        stand_in_for: stand_in.then(|| word(4)),
                        max_draw_sq: f32::from_bits(word(0xC)),
                    });
                }
            }
        }
        let mut grid: HashMap<(i32, i32), Vec<u32>> = HashMap::new();
        let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
        for (i, ins) in instances.iter().enumerate() {
            grid.entry(cell_of(ins.position[0], ins.position[2])).or_default().push(i as u32);
            for k in 0..3 {
                lo[k] = lo[k].min(ins.position[k]);
                hi[k] = hi[k].max(ins.position[k]);
            }
        }
        tracing::info!("world index: {} instances in {} cells", instances.len(), grid.len());
        let mut index = WorldIndex { instances, grid, bounds_min: lo, bounds_max: hi, pvs_free: HashSet::new() };
        if let Some(ov) = city::active() {
            // A file made for another install would move the wrong instances: refuse to run with it.
            if let Err(e) = index.apply_city(ov) {
                panic!("--city-overrides: {e:#}");
            }
        }
        Ok(index)
    }

    /// Indices of instances whose *position* lies within `radius` (xz) of the point.
    pub fn query(&self, x: f32, z: f32, radius: f32, out: &mut Vec<u32>) {
        let (c0, c1) = (cell_of(x - radius, z - radius), cell_of(x + radius, z + radius));
        for cx in c0.0..=c1.0 {
            for cz in c0.1..=c1.1 {
                if let Some(v) = self.grid.get(&(cx, cz)) {
                    for &i in v {
                        let p = self.instances[i as usize].position;
                        if (p[0] - x).hypot(p[2] - z) <= radius {
                            out.push(i);
                        }
                    }
                }
            }
        }
    }
}

// ---------------------------------------------------------------- models

pub struct PreparedMesh {
    pub flags: u8,
    pub mesh: DecodedMesh,
    /// Texture keys per sampler slot (resource ids of textures).
    pub slots: [Option<u64>; SLOTS],
    /// Slot-0 texture looks like a cutout mask (part of the alpha channel is clearly
    /// transparent, part opaque) - a heuristic: some textures carry other data in alpha.
    pub cutout: bool,
    /// Slot-0 texture is a mostly transparent decal layer (road markings): draw alpha-blended.
    pub blend: bool,
    /// Shader resource id of the mesh's material (selects how the slots are combined).
    pub shader: Option<u64>,
    /// The material's `materialDiffuse` constant (linear RGBA as stored), when it has one.
    pub diffuse: Option<[f32; 4]>,
    /// The material's `Specularity` and `SpecularPower` constants (x lane each), when it has them.
    pub specular: Option<[f32; 2]>,
    /// Every single-float4 constant of the material as (name hash, value).
    pub constants: Vec<(u32, [f32; 4])>,
}

pub struct PreparedModel {
    pub meshes: Vec<PreparedMesh>,
    /// Bounding sphere of the chosen LOD's renderable (model space).
    pub sphere: [f32; 4],
    /// Number of LODs the model has; the loaded LOD is min(requested, lods - 1).
    pub lod_count: usize,
    /// Distances (metres) at which the model switches to its next LOD, when the resource lists plausible ones.
    pub lod_distances: Vec<f32>,
    pub skipped_meshes: usize,
    pub hidden_white_meshes: usize,
}

pub struct DecodedTexture {
    pub width: u32,
    pub height: u32,
    pub rgba: Vec<u8>,
    /// The stored DXT1/DXT5 mip chain (`ModelLoader::keep_blocks`), for devices that sample BC textures: uploaded as
    /// is, it takes a quarter to an eighth of the decoded RGBA8 and needs no mip building. None for other formats,
    /// cube maps, sizes that are not whole blocks and large textures stored without mips (those get built mips).
    pub blocks: Option<StoredBlocks>,
}

pub struct StoredBlocks {
    pub format: bp_texture::Format,
    /// The levels packed one after another, level 0 first.
    pub data: Vec<u8>,
    pub levels: u32,
}

impl StoredBlocks {
    fn of(h: &TextureHeader, gfx: &[u8]) -> Option<Self> {
        if !matches!(h.format, bp_texture::Format::Bc1 | bp_texture::Format::Bc3) || h.width % 4 != 0 || h.height % 4 != 0 {
            return None;
        }
        if h.mip_count <= 1 && h.width.max(h.height) > 64 {
            return None;
        }
        let levels = h.mip_ranges(gfx)?;
        let end = levels.last()?.end;
        Some(StoredBlocks { format: h.format, data: gfx[..end].to_vec(), levels: levels.len() as u32 })
    }
}

pub struct ModelLoader<'a> {
    inst: &'a Install,
    material_slots: HashMap<u64, ([Option<u64>; SLOTS], Option<u64>)>,
    material_diffuse: HashMap<u64, Option<[f32; 4]>>,
    material_specular: HashMap<u64, Option<[f32; 2]>>,
    material_constants: HashMap<u64, Vec<(u32, [f32; 4])>>,
    blend_textures: HashSet<u64>,
    known_textures: HashSet<u64>,
    white_textures: HashSet<u64>,
    cutout_textures: HashSet<u64>,
    failed_textures: HashSet<u64>,
    /// Textures decoded since the last `take_new_textures` call.
    pending: Vec<(u64, DecodedTexture)>,
    /// Drop meshes whose first texture is a tiny pure-white swatch (proxy geometry).
    pub hide_white: bool,
    /// Keep each texture's stored blocks (`DecodedTexture::blocks`).
    pub keep_blocks: bool,
}

impl<'a> ModelLoader<'a> {
    pub fn new(inst: &'a Install) -> Self {
        ModelLoader {
            inst,
            material_slots: HashMap::new(),
            material_diffuse: HashMap::new(),
            material_specular: HashMap::new(),
            material_constants: HashMap::new(),
            blend_textures: HashSet::new(),
            known_textures: HashSet::new(),
            white_textures: HashSet::new(),
            cutout_textures: HashSet::new(),
            failed_textures: HashSet::new(),
            pending: Vec::new(),
            hide_white: true,
            keep_blocks: false,
        }
    }

    pub fn take_new_textures(&mut self) -> Vec<(u64, DecodedTexture)> {
        std::mem::take(&mut self.pending)
    }

    /// Decode LOD `lod` (clamped) of a model, resolving everything it references
    /// preferring the model's own bundle. None when it is missing or undecodable.
    pub fn load(&mut self, model_id: u64, prefer: u32, lod: usize) -> Option<PreparedModel> {
        if let Some((c, bin)) = city::custom(model_id) {
            return self.load_custom(c, bin);
        }
        let inst = self.inst;
        let model_res = inst.load(model_id, Some(prefer)).ok()?;
        if model_res.type_id != TYPE_MODEL {
            return None;
        }
        let file = model_res.file;
        let model = Model::parse(&model_res.main, &model_res.imports).ok()?;
        let lod_count = model.lods.len();
        let rid = *model.lods.get(lod).or(model.lods.last())?;
        let rres = inst.load(rid, Some(file)).ok()?;
        let rend = Renderable::parse(&rres.main, &rres.gfx, &rres.imports).ok()?;
        let descriptor_of = |id: u64| {
            let l = inst.load(id, Some(file)).ok().filter(|l| l.type_id == TYPE_VDESC)?;
            VertexDescriptor::parse(&l.main).ok()
        };
        let mut out = PreparedModel {
            meshes: vec![],
            sphere: rend.bounding_sphere,
            lod_count,
            lod_distances: model.lod_distances.clone(),
            skipped_meshes: 0,
            hidden_white_meshes: 0,
        };
        for mesh in &rend.meshes {
            if std::env::var_os("BP_DUMP_DESCRIPTORS").is_some() {
                if let Some((stride, d)) = bp_model::choose_layout(&rend, mesh, descriptor_of) {
                    let els: Vec<_> = d.elements.iter().map(|e| (e.semantic, e.format, e.offset)).collect();
                    eprintln!("descriptor stride {stride} shader {:?}: {els:?}", mesh.material);
                }
            }
            let Some(dm) = bp_model::decode_mesh(&rend, mesh, descriptor_of) else {
                out.skipped_meshes += 1;
                continue;
            };
            let (slots, shader) = match mesh.material {
                Some(mid) => self.material(file, mid),
                None => ([None; SLOTS], None),
            };
            if self.hide_white && slots[0].is_some_and(|k| self.white_textures.contains(&k)) {
                out.hidden_white_meshes += 1;
                continue;
            }
            let blend = slots[0].is_some_and(|k| self.blend_textures.contains(&k));
            let cutout = !blend && slots[0].is_some_and(|k| self.cutout_textures.contains(&k));
            let diffuse = mesh.material.and_then(|m| self.material_diffuse.get(&m).copied().flatten());
            let specular = mesh.material.and_then(|m| self.material_specular.get(&m).copied().flatten());
            let constants = mesh.material.and_then(|m| self.material_constants.get(&m).cloned()).unwrap_or_default();
            out.meshes.push(PreparedMesh { flags: mesh.flags, mesh: dm, slots, cutout, blend, shader, diffuse, specular, constants });
        }
        Some(out)
    }

    /// A mesh edited in Blender (`city::CustomMesh`): its parts take shader, slots and constants from the template model's
    /// mesh with the same slot-0 texture; parts with a texture the template lacks are drawn plainly with that texture.
    fn load_custom(&mut self, c: &city::CustomMesh, bin: &[u8]) -> Option<PreparedModel> {
        let template = c.template.and_then(|t| self.load(t, c.file, 0));
        let mut out = PreparedModel { meshes: vec![], sphere: c.sphere, lod_count: 1, lod_distances: vec![], skipped_meshes: 0, hidden_white_meshes: 0 };
        for s in &c.subs {
            let Some(mesh) = s.decode(bin) else {
                out.skipped_meshes += 1;
                continue;
            };
            if self.hide_white && s.tex.is_some_and(|k| self.white_textures.contains(&k)) {
                out.hidden_white_meshes += 1;
                continue;
            }
            let found = template.as_ref().and_then(|m| {
                m.meshes.iter().find(|pm| pm.slots[0] == s.tex && pm.cutout == s.cutout && pm.blend == s.blend).or_else(|| m.meshes.iter().find(|pm| pm.slots[0] == s.tex))
            });
            out.meshes.push(match found {
                Some(t) => PreparedMesh { flags: t.flags, mesh, slots: t.slots, cutout: t.cutout, blend: t.blend, shader: t.shader, diffuse: t.diffuse, specular: t.specular, constants: t.constants.clone() },
                None => {
                    let mut slots = [None; SLOTS];
                    slots[0] = s.tex.filter(|&k| self.ensure_texture(k, c.file));
                    let blend = slots[0].is_some_and(|k| self.blend_textures.contains(&k)) || s.blend;
                    let cutout = !blend && (slots[0].is_some_and(|k| self.cutout_textures.contains(&k)) || s.cutout);
                    PreparedMesh { flags: 0, mesh, slots, cutout, blend, shader: None, diffuse: None, specular: None, constants: Vec::new() }
                }
            });
        }
        Some(out)
    }

    /// material -> texture states (sampler order) -> textures.
    fn material(&mut self, file: u32, material: u64) -> ([Option<u64>; SLOTS], Option<u64>) {
        if let Some(s) = self.material_slots.get(&material) {
            return *s;
        }
        let inst = self.inst;
        let mut out = [None; SLOTS];
        let mut shader = None;
        if let Ok(mat) = inst.load(material, Some(file)) {
            let parsed = Material::parse(&mat.imports, |id| inst.type_of(id, Some(file)));
            if std::env::var_os("BP_DUMP_MATERIALS").is_some() {
                let mut line = format!("material {material:#x} shader {:?}:", parsed.shader);
                for ts_id in &parsed.texture_states {
                    if let Ok(ts) = inst.load(*ts_id, Some(file)) {
                        if let Some(t) = texture_of_state(&ts.imports) {
                            let d = inst.load(t, Some(ts.file)).ok().and_then(|l| TextureHeader::parse(&l.main).ok());
                            line += &format!("  [{t:#x} {:?}]", d.map(|h| (h.format, h.width, h.height)));
                        }
                    }
                }
                eprintln!("{line}");
                for ms_id in &parsed.material_states {
                    if let Ok(ms) = inst.load(*ms_id, Some(file)) {
                        let words: Vec<String> = ms.main.chunks_exact(4).map(|w| format!("{:x}", u32::from_le_bytes(w.try_into().unwrap()))).collect();
                        eprintln!("  state {ms_id:#x} ({} bytes): {}", ms.main.len(), words.join(" "));
                    }
                }
            }
            shader = parsed.shader;
            let constants = bp_material::constants(&mat.main);
            let diffuse = constants.iter().find(|(h, _)| *h == bp_material::MATERIAL_DIFFUSE).map(|(_, v)| *v);
            self.material_diffuse.insert(material, diffuse);
            self.material_constants.insert(material, constants.clone());
            let find = |name: &str| constants.iter().find(|(h, _)| *h == bp_material::name_hash(name)).map(|(_, v)| v[0]);
            self.material_specular.insert(material, find("Specularity").zip(find("SpecularPower")).map(|(a, b)| [a, b]));
            for (slot, ts_id) in parsed.texture_states.iter().take(SLOTS).enumerate() {
                let Ok(ts) = inst.load(*ts_id, Some(file)) else { continue };
                let Some(tex_id) = texture_of_state(&ts.imports) else { continue };
                if self.ensure_texture(tex_id, ts.file) {
                    out[slot] = Some(tex_id);
                }
            }
        }
        self.material_slots.insert(material, (out, shader));
        (out, shader)
    }

    fn ensure_texture(&mut self, id: u64, prefer: u32) -> bool {
        if self.known_textures.contains(&id) {
            return true;
        }
        if self.failed_textures.contains(&id) {
            return false;
        }
        let keep_blocks = self.keep_blocks;
        let decoded = self.inst.load(id, Some(prefer)).ok().and_then(|t: Loaded| {
            let h = TextureHeader::parse(&t.main).ok()?;
            let rgba = h.decode_mip0(&t.gfx).ok()?;
            let blocks = keep_blocks.then(|| StoredBlocks::of(&h, &t.gfx)).flatten();
            Some(DecodedTexture { width: h.width, height: h.height, rgba, blocks })
        });
        match decoded {
            Some(d) => {
                if d.width <= 64 && d.rgba.chunks_exact(4).all(|c| c[0] > 250 && c[1] > 250 && c[2] > 250) {
                    self.white_textures.insert(id);
                }
                let clear = d.rgba.chunks_exact(4).filter(|c| c[3] < 128).count() as f32 / (d.rgba.len() / 4).max(1) as f32;
                let mean_alpha = d.rgba.chunks_exact(4).map(|c| c[3] as u64).sum::<u64>() as f32 / (d.rgba.len() / 4).max(1) as f32;
                if mean_alpha < 40.0 && clear > 0.5 {
                    // decal layer: mostly transparent with marks on it
                    self.blend_textures.insert(id);
                } else if (0.02..0.98).contains(&clear) {
                    self.cutout_textures.insert(id);
                }
                self.known_textures.insert(id);
                self.pending.push((id, d));
                true
            }
            None => {
                self.failed_textures.insert(id);
                false
            }
        }
    }

    pub fn texture_count(&self) -> usize {
        self.known_textures.len()
    }

    /// Forget a texture (after the renderer evicted it) so a later use re-decodes it.
    /// Material slot caches keep pointing at the key, so callers must re-ensure via `load`.
    pub fn forget_texture(&mut self, id: u64) {
        self.known_textures.remove(&id);
        self.material_slots.clear();
        self.material_diffuse.clear();
        self.material_specular.clear();
        self.material_constants.clear();
        // white/cutout classification stays valid; it is recomputed only on re-decode.
    }
}

/// Reference-counted convenience alias used by callers that cache models.
pub type SharedModel = Rc<PreparedModel>;
