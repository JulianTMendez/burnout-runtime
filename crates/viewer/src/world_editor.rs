//! Versioned, compiled editor scenes. Original map compilation is unchanged.
use super::retail_roads::NativeMaterial;
use anyhow::{bail, Context, Result};
use collision_bp::{Poly, Soup, SoupList};
use glam::{Mat4, Vec3, Vec4};
use renderer::scene::{MeshData, MeshMaterial, Scene, TextureData, Vertex};
use renderer::Renderer;
use serde_json::{json, Value};
use std::io::{Read, Seek, SeekFrom};
use std::{
    cell::RefCell,
    collections::{BTreeMap, HashMap, HashSet},
    path::{Path, PathBuf},
};

thread_local! { static CAPTURE: RefCell<Option<Package>> = const { RefCell::new(None) }; }
struct Package {
    root: PathBuf,
    assets: BTreeMap<String, Value>,
    instances: Vec<Value>,
}
pub(crate) fn begin(root: &Path) -> Result<()> {
    std::fs::create_dir_all(root.join("assets"))?;
    CAPTURE.with(|p| {
        *p.borrow_mut() = Some(Package {
            root: root.to_owned(),
            assets: BTreeMap::new(),
            instances: Vec::new(),
        })
    });
    Ok(())
}
pub(crate) fn capturing() -> bool {
    CAPTURE.with(|p| p.borrow().is_some())
}
fn material(m: &MeshData, native: Option<&NativeMaterial>) -> Value {
    json!({"slots":m.slots,"cutout":m.cutout,"blend":m.blend,"detail":m.detail,"tint":m.tint,
        "shader":native.and_then(|n|n.shader),"constants":native.map(|n|n.constants.clone()).unwrap_or_default(),
        "native_slots":native.map(|n|n.slots.clone()).unwrap_or_default()})
}
fn bytes(mesh: &MeshData, anchor: Vec3) -> Vec<u8> {
    let mut out = Vec::with_capacity(16 + mesh.vertices.len() * 64 + mesh.indices.len() * 4);
    out.extend(b"BWE1");
    out.extend((mesh.vertices.len() as u32).to_le_bytes());
    out.extend((mesh.indices.len() as u32).to_le_bytes());
    out.extend(64u32.to_le_bytes());
    for v in &mesh.vertices {
        for f in (Vec3::from(v.pos) - anchor)
            .to_array()
            .into_iter()
            .chain(v.nrm)
            .chain(v.uv)
        {
            out.extend(f.to_le_bytes());
        }
        out.extend(v.color);
        for f in v.uv1.into_iter().chain(v.tan) {
            out.extend(f.to_le_bytes());
        }
        out.extend(v.bone);
        out.extend(v.bone_w);
    }
    for i in &mesh.indices {
        out.extend(i.to_le_bytes());
    }
    out
}
fn soup_bytes(soups: &[Soup], anchor: Vec3) -> Vec<u8> {
    let mut out = Vec::new();
    out.extend(b"BWC1");
    out.extend(0u32.to_le_bytes());
    let mut count = 0u32;
    for s in soups {
        for p in &s.polys {
            for indices in [
                [p.v[0], p.v[1], p.v[2]],
                [p.v[0], p.v[2], p.v3.unwrap_or(p.v[2])],
            ]
            .into_iter()
            .take(if p.v3.is_some() { 2 } else { 1 })
            {
                for i in indices {
                    for f in (Vec3::from(s.vertices[i as usize]) - anchor).to_array() {
                        out.extend(f.to_le_bytes());
                    }
                }
                out.extend(p.props.to_le_bytes());
                out.extend(p.tail);
                count += 1;
            }
        }
    }
    out[4..8].copy_from_slice(&count.to_le_bytes());
    out
}
fn write_immutable(root: &Path, data: &[u8], ext: &str) -> Result<String> {
    use sha2::{Digest, Sha256};
    let hash = format!("{:x}", Sha256::digest(data));
    let file = format!("assets/{hash}.{ext}");
    let path = root.join(&file);
    if !path.exists() {
        std::fs::write(path, data)?;
    }
    Ok(file)
}
/// Called only during an explicit headless capture; world data is never mutated.
pub(crate) fn capture(
    id: &str,
    meshes: &[(&MeshData, Option<&NativeMaterial>)],
    soups: &[Soup],
    anchor: Vec3,
    metadata: Value,
    library: bool,
) -> Result<()> {
    CAPTURE.with(|cell|->Result<()> {
        let mut borrow=cell.borrow_mut();let Some(p)=borrow.as_mut() else{return Ok(())};
        let mut parts=Vec::new();let mut lo=Vec3::splat(f32::INFINITY);let mut hi=Vec3::splat(f32::NEG_INFINITY);
        for (m,n) in meshes {if m.indices.is_empty(){continue;}
            for v in &m.vertices {lo=lo.min(Vec3::from(v.pos)-anchor);hi=hi.max(Vec3::from(v.pos)-anchor);}
            parts.push(json!({"mesh":write_immutable(&p.root,&bytes(m,anchor),"bmesh")?,"material":material(m,*n)}));
        }
        for s in soups {for v in &s.vertices {lo=lo.min(Vec3::from(*v)-anchor);hi=hi.max(Vec3::from(*v)-anchor);}}
        if !lo.is_finite(){return Ok(())}
        let collision=if soups.iter().any(|s|!s.polys.is_empty()) {Some(write_immutable(&p.root,&soup_bytes(soups,anchor),"bcollision")?)}else{None};
        let asset=json!({"id":id,"parts":parts,"collision":collision,"bounds":[lo.to_array(),hi.to_array()],"metadata":metadata,"library":library});
        p.assets.insert(id.to_owned(),asset);
        if !library {p.instances.push(json!({"id":id,"asset":id,"matrix":Mat4::from_translation(anchor).to_cols_array(),"district":metadata["district"],"visible":true,"metadata":metadata}));}
        Ok(())
    })
}
pub(crate) fn capture_texture(key: u64, w: u32, h: u32, rgba: &[u8]) -> Result<()> {
    CAPTURE.with(|cell| -> Result<()> {
        let borrow = cell.borrow();
        let Some(p) = borrow.as_ref() else {
            return Ok(());
        };
        let path = p.root.join(format!("assets/texture-{key:016x}.png"));
        if path.exists() {
            return Ok(());
        }
        let mut e = png::Encoder::new(std::fs::File::create(path)?, w, h);
        e.set_color(png::ColorType::Rgba);
        e.set_depth(png::BitDepth::Eight);
        e.write_header()?.write_image_data(rgba)?;
        Ok(())
    })
}
pub(crate) fn capture_instance(id: &str, asset: &str, anchor: Vec3) -> Result<()> {
    CAPTURE.with(|cell|->Result<()> {let mut b=cell.borrow_mut();let p=b.as_mut().context("capture not initialized")?;let meta=p.assets[asset]["metadata"].clone();p.instances.push(json!({"id":id,"asset":asset,"matrix":Mat4::from_translation(anchor).to_cols_array(),"district":"world","visible":true,"metadata":meta}));Ok(())})
}
pub(crate) fn finish(world: &super::aster_bay::AsterWorld, source: &Path) -> Result<()> {
    world.capture_editor_geometry()?;
    CAPTURE.with(|cell|->Result<()> {let Some(p)=cell.borrow_mut().take() else{bail!("capture not initialized")};
        let network=serde_json::to_value(&world.compiled.network)?;
        std::fs::write(p.root.join("road-network.json"),serde_json::to_vec(&network)?)?;
        let scene=json!({"format":"burnout-world-editor","version":1,"coordinates":"x-east/y-up/z-south/metres","assets":p.assets,"instances":p.instances,
            "source_map":source.to_string_lossy(),"network":network,"spawn":{"position":world.compiled.spawn.position,"heading_radians":world.compiled.spawn.heading_radians},"markers":[],"connections":[]});
        std::fs::write(p.root.join("world-editor.json"),serde_json::to_vec(&scene)?)?;Ok(())})
}

/// Finish a library-only capture (retail model kit): assets, no instances or base map.
pub(crate) fn finish_library(root: &Path, extra: Value) -> Result<()> {
    CAPTURE.with(|cell|->Result<()> {let Some(p)=cell.borrow_mut().take() else{bail!("capture not initialized")};
        let scene=json!({"format":"burnout-world-editor","version":1,"coordinates":"x-east/y-up/z-south/metres","assets":p.assets,"instances":[],
            "markers":[],"connections":[],"library":extra});
        std::fs::write(p.root.join("world-editor.json"),serde_json::to_vec(&scene)?)?;let _=root;Ok(())})
}

fn safe_file(root: &Path, name: &str) -> Result<PathBuf> {
    let r = root.canonicalize()?;
    let p = root
        .join(name)
        .canonicalize()
        .with_context(|| format!("missing asset {name}"))?;
    anyhow::ensure!(p.starts_with(r), "asset escapes package: {name}");
    Ok(p)
}
struct Pack {
    file: std::fs::File,
    entries: HashMap<String, (u64, u64)>,
}
thread_local! {static PACKS:RefCell<HashMap<PathBuf,Option<Pack>>>=RefCell::new(HashMap::new());}
fn read_blob(root: &Path, name: &str) -> Result<Vec<u8>> {
    let relative = Path::new(name);
    anyhow::ensure!(
        !relative.is_absolute()
            && relative
                .components()
                .all(|c| matches!(c, std::path::Component::Normal(_))),
        "invalid asset name"
    );
    PACKS.with(|cell| -> Result<Vec<u8>> {
        let mut cache = cell.borrow_mut();
        if !cache.contains_key(root) {
            let index = root.join("assets.pack-index.json");
            let pack = if index.exists() {
                let v: Value = serde_json::from_slice(&std::fs::read(index)?)?;
                anyhow::ensure!(v["version"] == 1, "unsupported asset archive");
                let mut file = std::fs::File::open(safe_file(
                    root,
                    v["file"].as_str().context("archive filename")?,
                )?)?;
                let mut header = [0; 4];
                file.read_exact(&mut header)?;
                anyhow::ensure!(&header == b"BWA1", "invalid archive header");
                let entries = serde_json::from_value(v["entries"].clone())?;
                Some(Pack { file, entries })
            } else {
                None
            };
            cache.insert(root.to_owned(), pack);
        }
        if let Some(Some(pack)) = cache.get_mut(root) {
            if let Some(&(offset, size)) = pack.entries.get(name) {
                anyhow::ensure!(
                    size <= 1_500_000_000 && offset >= 4,
                    "invalid archive entry"
                );
                let mut bytes = vec![0; size as usize];
                pack.file.seek(SeekFrom::Start(offset))?;
                pack.file.read_exact(&mut bytes)?;
                return Ok(bytes);
            }
        }
        Ok(std::fs::read(safe_file(root, name)?)?)
    })
}
fn material_value<'a>(part: &'a Value, pool: &'a BTreeMap<String, Value>) -> Result<&'a Value> {
    if let Some(id) = part["material"].as_str() {
        pool.get(id).context("missing material reference")
    } else {
        Ok(&part["material"])
    }
}
fn array<const N: usize>(v: &Value) -> Result<[f32; N]> {
    let a = v.as_array().context("expected numeric array")?;
    anyhow::ensure!(a.len() == N, "wrong array size");
    let mut result = [0.; N];
    for (i, x) in a.iter().enumerate() {
        result[i] = x.as_f64().context("expected number")? as f32;
        anyhow::ensure!(result[i].is_finite(), "non-finite number");
    }
    Ok(result)
}
fn u32_at(b: &[u8], i: usize) -> u32 {
    u32::from_le_bytes(b[i..i + 4].try_into().unwrap())
}
fn float(b: &[u8], i: usize) -> f32 {
    f32::from_bits(u32_at(b, i))
}
fn read_mesh(root: &Path, part: &Value, pool: &BTreeMap<String, Value>) -> Result<MeshData> {
    let b = read_blob(root, part["mesh"].as_str().context("mesh reference")?)?;
    anyhow::ensure!(
        b.len() >= 16 && &b[..4] == b"BWE1" && u32_at(&b, 12) == 64,
        "invalid mesh header"
    );
    let n = u32_at(&b, 4) as usize;
    let k = u32_at(&b, 8) as usize;
    anyhow::ensure!(
        n <= 20_000_000 && k <= 60_000_000 && k % 3 == 0 && b.len() == 16 + n * 64 + k * 4,
        "invalid mesh size"
    );
    let mut vertices = Vec::with_capacity(n);
    for i in 0..n {
        let o = 16 + i * 64;
        let v = Vertex {
            pos: std::array::from_fn(|j| float(&b, o + j * 4)),
            nrm: std::array::from_fn(|j| float(&b, o + 12 + j * 4)),
            uv: std::array::from_fn(|j| float(&b, o + 24 + j * 4)),
            color: b[o + 32..o + 36].try_into().unwrap(),
            uv1: std::array::from_fn(|j| float(&b, o + 36 + j * 4)),
            tan: std::array::from_fn(|j| float(&b, o + 44 + j * 4)),
            bone: b[o + 56..o + 60].try_into().unwrap(),
            bone_w: b[o + 60..o + 64].try_into().unwrap(),
        };
        anyhow::ensure!(
            v.pos
                .iter()
                .chain(&v.nrm)
                .chain(&v.uv)
                .chain(&v.uv1)
                .chain(&v.tan)
                .all(|f| f.is_finite()),
            "non-finite vertex"
        );
        vertices.push(v);
    }
    let indices = (0..k)
        .map(|i| u32_at(&b, 16 + n * 64 + i * 4))
        .collect::<Vec<_>>();
    anyhow::ensure!(
        indices.iter().all(|i| (*i as usize) < n),
        "mesh index out of bounds"
    );
    let m = material_value(part, pool)?;
    let slots = std::array::from_fn(|i| m["slots"][i].as_u64());
    Ok(MeshData {
        vertices,
        indices,
        slots,
        cutout: m["cutout"].as_bool().unwrap_or(false),
        blend: m["blend"].as_bool().unwrap_or(false),
        detail: m["detail"].as_bool().unwrap_or(false),
        tint: m["tint"].as_bool().unwrap_or(false),
        material: MeshMaterial::default(),
        technique: None,
        material_values: Vec::new(),
        gpu_damage: false,
        tech_textures: [None; renderer::scene::TECH_TEXTURES],
    })
}
fn read_collision(root: &Path, name: &str, matrix: Mat4) -> Result<Vec<Soup>> {
    let b = read_blob(root, name)?;
    anyhow::ensure!(
        b.len() >= 8 && &b[..4] == b"BWC1",
        "invalid collision header"
    );
    let n = u32_at(&b, 4) as usize;
    anyhow::ensure!(
        n <= 20_000_000 && b.len() == 8 + n * 44,
        "invalid collision size"
    );
    let mut soups = Vec::new();
    for range in (0..n).collect::<Vec<_>>().chunks(85) {
        let mut vertices = Vec::new();
        let mut polys = Vec::new();
        let mut lo = Vec3::splat(f32::INFINITY);
        let mut hi = Vec3::splat(f32::NEG_INFINITY);
        for &i in range {
            let o = 8 + i * 44;
            let index = vertices.len() as u8;
            for j in 0..3 {
                let p = matrix.transform_point3(Vec3::new(
                    float(&b, o + j * 12),
                    float(&b, o + j * 12 + 4),
                    float(&b, o + j * 12 + 8),
                ));
                anyhow::ensure!(p.is_finite(), "invalid collision position");
                lo = lo.min(p);
                hi = hi.max(p);
                vertices.push(p.to_array());
            }
            polys.push(Poly {
                v: [index, index + 1, index + 2],
                v3: None,
                props: u32_at(&b, o + 36),
                tail: b[o + 40..o + 44].try_into().unwrap(),
            });
        }
        soups.push(Soup {
            vertices,
            polys,
            min: lo.to_array(),
            max: hi.to_array(),
        });
    }
    Ok(soups)
}
/// `range`: optional camera-to-anchor distance window from asset metadata `draw_range` (generated LODs, vegetation).
/// `render_key`: interned id of the asset's render parts (assets with identical parts share GPU meshes).
struct Instance {
    asset: String,
    render_key: usize,
    matrix: Mat4,
    centre: Vec3,
    radius: f32,
    visible: bool,
    far: bool,
    range: (f32, f32),
}
/// `lod_scale` multiplies every `draw_range` (LOD pairs keep their shared switch point); `min_size` skips instances
/// whose bounding radius is under that fraction of their distance (the retail world's `--min-size` cut).
pub(crate) struct EditorWorld {
    root: PathBuf,
    assets: BTreeMap<String, Value>,
    materials: BTreeMap<String, Value>,
    instances: Vec<Instance>,
    resident: HashMap<usize, (Vec<usize>, usize, u64)>,
    textures: HashSet<u64>,
    frame: u64,
    grid: InstanceGrid,
    scratch: Vec<u32>,
    lod_scale: f32,
    min_size: f32,
}

/// Instances bucketed by the xz cell of their bounding-sphere centre, so a pass visits only the cells within its
/// draw distance. Big (radius over a cell) and far-LOD instances are kept in `always` and visited every pass.
#[derive(Default)]
struct InstanceGrid {
    cells: HashMap<(i32, i32), Vec<u32>>,
    always: Vec<u32>,
}
const GRID_CELL: f32 = 128.;
impl InstanceGrid {
    fn new(instances: &[Instance]) -> Self {
        let mut g = Self::default();
        for (n, i) in instances.iter().enumerate() {
            if i.far || i.radius > GRID_CELL {
                g.always.push(n as u32);
            } else {
                g.cells
                    .entry((
                        (i.centre.x / GRID_CELL).floor() as i32,
                        (i.centre.z / GRID_CELL).floor() as i32,
                    ))
                    .or_default()
                    .push(n as u32);
            }
        }
        g
    }
    /// Every instance that can lie within `reach` of `camera` (bucketed ones have radius <= one cell), in ascending order.
    fn candidates(&self, camera: Vec3, reach: f32, out: &mut Vec<u32>) {
        out.clear();
        out.extend_from_slice(&self.always);
        let r = reach + GRID_CELL;
        for cx in ((camera.x - r) / GRID_CELL).floor() as i32
            ..=((camera.x + r) / GRID_CELL).floor() as i32
        {
            for cz in ((camera.z - r) / GRID_CELL).floor() as i32
                ..=((camera.z + r) / GRID_CELL).floor() as i32
            {
                if let Some(v) = self.cells.get(&(cx, cz)) {
                    out.extend_from_slice(v);
                }
            }
        }
        out.sort_unstable();
    }
}
pub(crate) fn manifest(path: &Path) -> Result<Option<Value>> {
    let file = path.with_file_name("world-editor.json");
    if !file.exists() {
        return Ok(None);
    }
    // A bare file name has an empty parent, which does not canonicalize on Windows.
    let dir = file
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    let mut v: Value = serde_json::from_slice(&std::fs::read(&file)?)?;
    if let Some(base) = v["base"].as_str() {
        let base_path = dir.join(base).canonicalize()?;
        let mut b: Value = serde_json::from_slice(&std::fs::read(&base_path)?)?;
        anyhow::ensure!(b["base"].is_null(), "nested overlays unsupported");
        let root = b["asset_root"]
            .as_str()
            .map_or_else(|| base_path.parent().unwrap().to_owned(), PathBuf::from);
        b["asset_root"] = json!(root.to_string_lossy());
        let removed: HashSet<_> = v["removed"]
            .as_array()
            .context("overlay removed IDs")?
            .iter()
            .filter_map(|s| s.as_str())
            .collect();
        let mut instances: BTreeMap<String, Value> = b["instances"]
            .as_array()
            .context("base instances")?
            .iter()
            .filter(|i| !removed.contains(i["id"].as_str().unwrap_or("")))
            .map(|i| (i["id"].as_str().unwrap_or("").to_owned(), i.clone()))
            .collect();
        for i in v["instances"].as_array().context("overlay instances")? {
            instances.insert(
                i["id"].as_str().context("instance ID")?.to_owned(),
                i.clone(),
            );
        }
        for (id, a) in v["assets"].as_object().context("overlay assets")? {
            let mut a = a.clone();
            a["asset_root"] = json!(dir.canonicalize()?.to_string_lossy());
            b["assets"][id] = a;
        }
        if let Some(materials) = v["materials"].as_object() {
            if b["materials"].is_null() {
                b["materials"] = json!({});
            }
            for (id, m) in materials {
                b["materials"][id] = m.clone();
            }
        }
        b["instances"] = json!(instances.into_values().collect::<Vec<_>>());
        for key in ["network", "spawn", "markers", "connections"] {
            if !v[key].is_null() {
                b[key] = v[key].clone();
            }
        }
        v = b;
    }
    anyhow::ensure!(
        v["format"] == "burnout-world-editor" && v["version"] == 1,
        "unsupported editor format/version"
    );
    Ok(Some(v))
}
impl EditorWorld {
    pub(crate) fn resident_count(&self) -> usize {
        self.resident
            .values()
            .map(|(handles, _, _)| handles.len())
            .sum()
    }
    pub(crate) fn gpu_bytes(&self) -> usize {
        self.resident.values().map(|(_, bytes, _)| bytes).sum()
    }
    pub(crate) fn load(path: &Path, v: &mut Value) -> Result<Self> {
        let root = v["asset_root"]
            .as_str()
            .map_or_else(|| path.parent().unwrap().to_owned(), PathBuf::from);
        let assets: BTreeMap<String, Value> =
            serde_json::from_value(std::mem::take(&mut v["assets"]))?;
        let mut instances = Vec::new();
        let mut seen = HashSet::new();
        let mut keys: HashMap<String, usize> = HashMap::new();
        let mut asset_keys: HashMap<String, usize> = HashMap::new();
        let materials = if v["materials"].is_object() {
            serde_json::from_value(std::mem::take(&mut v["materials"]))?
        } else {
            BTreeMap::new()
        };
        for i in v["instances"].as_array().context("instances array")? {
            let id = i["id"].as_str().context("ID")?.to_owned();
            anyhow::ensure!(seen.insert(id.clone()), "duplicate instance {id}");
            let asset = i["asset"].as_str().context("asset ID")?.to_owned();
            let a = assets
                .get(&asset)
                .with_context(|| format!("missing asset {asset}"))?;
            let matrix = Mat4::from_cols_array(&array::<16>(&i["matrix"])?);
            anyhow::ensure!(
                matrix.determinant() > 1e-8,
                "singular/reflected transform {id}"
            );
            let lo = Vec3::from(array::<3>(&a["bounds"][0])?);
            let hi = Vec3::from(array::<3>(&a["bounds"][1])?);
            let centre = matrix.transform_point3((lo + hi) * 0.5);
            let scale = matrix
                .x_axis
                .truncate()
                .length()
                .max(matrix.y_axis.truncate().length())
                .max(matrix.z_axis.truncate().length());
            let far = a["metadata"]["lod"] == "far";
            let range = match a["metadata"]["draw_range"].as_array() {
                Some(r) if r.len() == 2 => (
                    r[0].as_f64().unwrap_or(0.) as f32,
                    r[1].as_f64().unwrap_or(f64::INFINITY) as f32,
                ),
                _ => (0., f32::INFINITY),
            };
            anyhow::ensure!(range.0 <= range.1, "invalid draw_range {id}");
            use sha2::{Digest, Sha256};
            // Interned once per asset: the draw loop looks resident meshes up by integer, not by a 64-char hash.
            let render_key = match asset_keys.get(&asset) {
                Some(&k) => k,
                None => {
                    let digest = format!("{:x}", Sha256::digest(serde_json::to_vec(&a["parts"])?));
                    let n = keys.len();
                    let k = *keys.entry(digest).or_insert(n);
                    asset_keys.insert(asset.clone(), k);
                    k
                }
            };
            instances.push(Instance {
                asset,
                render_key,
                matrix,
                centre,
                radius: (hi - lo).length() * 0.5 * scale,
                visible: i["visible"].as_bool().unwrap_or(true),
                far,
                range,
            });
        }
        let grid = InstanceGrid::new(&instances);
        Ok(Self {
            root,
            assets,
            materials,
            instances,
            resident: HashMap::new(),
            textures: HashSet::new(),
            frame: 0,
            grid,
            scratch: Vec::new(),
            lod_scale: 1.,
            min_size: 0.,
        })
    }
    pub(crate) fn set_quality(&mut self, lod_scale: f32, min_size: f32) {
        self.lod_scale = lod_scale.max(0.1);
        self.min_size = min_size.max(0.);
    }
    fn asset_root(&self, a: &Value) -> PathBuf {
        a["asset_root"]
            .as_str()
            .map_or_else(|| self.root.clone(), PathBuf::from)
    }
    pub(crate) fn collision_lists(&self) -> Result<Vec<SoupList>> {
        let mut lists = Vec::new();
        for i in &self.instances {
            if !i.visible {
                continue;
            }
            let a = &self.assets[&i.asset];
            if let Some(name) = a["collision"].as_str() {
                let soups = read_collision(&self.asset_root(a), name, i.matrix)?;
                if soups.is_empty() {
                    continue;
                }
                let lo = soups
                    .iter()
                    .fold(Vec3::splat(f32::INFINITY), |v, s| v.min(Vec3::from(s.min)));
                let hi = soups.iter().fold(Vec3::splat(f32::NEG_INFINITY), |v, s| {
                    v.max(Vec3::from(s.max))
                });
                lists.push(SoupList {
                    min: lo.to_array(),
                    max: hi.to_array(),
                    soups,
                });
            }
        }
        Ok(lists)
    }
    pub(crate) fn collect(
        &mut self,
        r: &Renderer,
        scene: &mut Scene,
        camera: Vec3,
        radius: f32,
        planes: &[Vec4; 6],
        shadows: Option<&[[Vec4; 6]; 3]>,
        builders: &mut super::DrawBuilders,
        main: bool,
        unbounded: bool,
    ) -> Result<()> {
        if main {
            self.frame += 1;
        }
        let started = std::time::Instant::now();
        let mut ids = std::mem::take(&mut self.scratch);
        self.grid.candidates(camera, radius, &mut ids);
        for &n in &ids {
            let i = &self.instances[n as usize];
            let distance = i.centre.distance(camera) - i.radius;
            if !i.visible
                || distance > if i.far { 6500. } else { radius }
                || (i.far && distance <= radius)
            {
                continue;
            }
            // LOD pairs share an anchor, so exactly one of a pair passes this test.
            let anchor = i.matrix.w_axis.truncate().distance(camera);
            if anchor < i.range.0 * self.lod_scale || anchor >= i.range.1 * self.lod_scale {
                continue;
            }
            if self.min_size > 0. && i.radius < self.min_size * distance.max(0.) {
                continue;
            }
            // Reflection-cube faces (the only non-main pass) are low resolution: skip objects under ~5% of their distance there.
            if !main && i.radius < 0.05 * distance.max(0.0) {
                continue;
            }
            let visible = super::sphere_visible(planes, i.centre, i.radius);
            let cast: [bool; 3] = std::array::from_fn(|k| {
                shadows.is_some_and(|p| super::sphere_visible(&p[k], i.centre, i.radius))
            });
            if !visible && !cast.iter().any(|v| *v) {
                continue;
            }
            if !self.resident.contains_key(&i.render_key) {
                if !unbounded && (!main || started.elapsed().as_millis() > 8) {
                    continue;
                }
                let a = &self.assets[&i.asset];
                let root = self.asset_root(a);
                let mut handles = Vec::new();
                let mut size = 0;
                for part in a["parts"].as_array().context("asset parts")? {
                    let mut mesh = read_mesh(&root, part, &self.materials)?;
                    let m = material_value(part, &self.materials)?;
                    let slots: Vec<Option<u64>> =
                        serde_json::from_value(m["native_slots"].clone()).unwrap_or_default();
                    for key in mesh.slots.iter().chain(&slots).flatten() {
                        if self.textures.insert(*key) && !scene.has_texture(*key) {
                            if *key == super::WHITE_TEXTURE {
                                scene.add_texture(
                                    r,
                                    *key,
                                    &TextureData {
                                        width: 1,
                                        height: 1,
                                        rgba: vec![255; 4],
                                    },
                                );
                            } else {
                                let f =
                                    safe_file(&root, &format!("assets/texture-{key:016x}.png"))?;
                                let mut decoder = png::Decoder::new(std::fs::File::open(f)?);
                                decoder.set_transformations(png::Transformations::EXPAND);
                                let mut reader = decoder.read_info()?;
                                let mut rgba = vec![0; reader.output_buffer_size()];
                                let info = reader.next_frame(&mut rgba)?;
                                rgba.truncate(info.buffer_size());
                                anyhow::ensure!(
                                    info.color_type == png::ColorType::Rgba,
                                    "editor texture must be RGBA"
                                );
                                scene.add_texture(
                                    r,
                                    *key,
                                    &TextureData {
                                        width: info.width,
                                        height: info.height,
                                        rgba,
                                    },
                                );
                            }
                        }
                    }
                    let native = NativeMaterial {
                        shader: m["shader"].as_u64(),
                        constants: serde_json::from_value(m["constants"].clone())
                            .unwrap_or_default(),
                        slots,
                    };
                    super::retail_roads::bind_native_material(scene, &mut mesh, &native);
                    size += mesh.vertices.len() * 64 + mesh.indices.len() * 4;
                    handles.push(scene.add_mesh(r, &mesh));
                }
                self.resident
                    .insert(i.render_key, (handles, size, self.frame));
            }
            let (handles, _, used) = self.resident.get_mut(&i.render_key).unwrap();
            *used = self.frame;
            for &handle in handles.iter() {
                if visible {
                    builders.main.push(handle, i.matrix.to_cols_array());
                }
                for (yes, b) in cast.iter().zip(&mut builders.shadow) {
                    if *yes {
                        b.push(handle, i.matrix.to_cols_array());
                    }
                }
            }
        }
        self.scratch = ids;
        if main {
            let stale = self
                .resident
                .iter()
                .filter(|(_, (_, _, used))| *used + 120 < self.frame)
                .map(|(id, _)| *id)
                .collect::<Vec<_>>();
            for id in stale {
                if let Some((handles, _, _)) = self.resident.remove(&id) {
                    for h in handles {
                        scene.remove_mesh(h);
                    }
                }
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn root() -> PathBuf {
        let p = std::env::temp_dir().join(format!(
            "bwe-test-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        std::fs::create_dir_all(p.join("assets")).unwrap();
        p
    }
    #[test]
    fn collision_preserves_properties_and_applies_instance_pose() {
        let root = root();
        let soup = Soup {
            vertices: vec![[0., 0., 0.], [1., 0., 0.], [0., 0., 1.]],
            polys: vec![Poly {
                v: [0, 1, 2],
                v3: None,
                props: 0x12345678,
                tail: [9, 8, 7, 6],
            }],
            min: [0.; 3],
            max: [1.; 3],
        };
        let name = write_immutable(&root, &soup_bytes(&[soup], Vec3::ZERO), "bcollision").unwrap();
        let pose = Mat4::from_translation(Vec3::new(10., 20., 30.)) * Mat4::from_rotation_y(0.5);
        let soups = read_collision(&root, &name, pose).unwrap();
        assert_eq!(soups[0].polys[0].props, 0x12345678);
        assert_eq!(soups[0].polys[0].tail, [9, 8, 7, 6]);
        assert_eq!(soups[0].vertices[0], [10., 20., 30.]);
        let expected = pose.transform_point3(Vec3::X);
        assert!((Vec3::from(soups[0].vertices[1]) - expected).length() < 1e-6);
        std::fs::remove_dir_all(root).unwrap();
    }
    #[test]
    fn truncated_and_escaping_assets_are_rejected() {
        let root = root();
        std::fs::write(root.join("assets/bad.bcollision"), b"BWC1\x01\x00\x00\x00").unwrap();
        assert!(read_collision(&root, "assets/bad.bcollision", Mat4::IDENTITY).is_err());
        assert!(safe_file(&root, "../../not-an-asset").is_err());
        assert!(array::<16>(&json!([0, 0, 0])).is_err());
        std::fs::remove_dir_all(root).unwrap();
    }
    #[test]
    fn packed_collision_is_identical_to_loose_collision() {
        let root = root();
        let soup = Soup {
            vertices: vec![[0., 0., 0.], [2., 0., 0.], [0., 0., 2.]],
            polys: vec![Poly {
                v: [0, 1, 2],
                v3: None,
                props: 0x10000001,
                tail: [1, 2, 3, 4],
            }],
            min: [0.; 3],
            max: [2.; 3],
        };
        let data = soup_bytes(&[soup], Vec3::ZERO);
        let name = write_immutable(&root, &data, "bcollision").unwrap();
        let mut archive = b"BWA1".to_vec();
        archive.extend(&data);
        std::fs::write(root.join("assets.bwepack"), archive).unwrap();
        std::fs::write(root.join("assets.pack-index.json"),serde_json::to_vec(&json!({"version":1,"file":"assets.bwepack","entries":{name.clone():[4,data.len()]}})).unwrap()).unwrap();
        assert_eq!(read_blob(&root, &name).unwrap(), data);
        let soups = read_collision(&root, &name, Mat4::IDENTITY).unwrap();
        assert_eq!(soups[0].polys[0].tail, [1, 2, 3, 4]);
        PACKS.with(|p| {
            p.borrow_mut().remove(&root);
        });
        std::fs::remove_dir_all(root).unwrap();
    }
}
