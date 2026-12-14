//! Headless export of the retail city (every complete TRK_UNIT world instance, LOD0) to glTF 2.0 so it
//! can be opened in Blender (File > Import > glTF 2.0).
//!
//! Each unique model becomes one shared glTF mesh and each placement a node with the instance's matrix,
//! so Blender imports linked duplicates instead of millions of copied vertices. Slot-0 textures are
//! written as PNG beside the .gltf; cutout and decal layers keep their alpha mode. Game coordinates are
//! right-handed Y-up metres (X east, Z south), the same convention as glTF, so nothing is flipped:
//! Blender's importer turns game (x, y, z) into Blender (x, -z, y).
use super::*;
use std::io::{BufWriter, Write};
use std::path::Path;

struct Gltf {
    bin: BufWriter<std::fs::File>,
    len: usize,
    views: Vec<serde_json::Value>,
    accessors: Vec<serde_json::Value>,
}

impl Gltf {
    fn push(&mut self, bytes: &[u8], target: u32) -> Result<usize> {
        self.bin.write_all(bytes)?;
        self.views.push(serde_json::json!({"buffer": 0, "byteOffset": self.len, "byteLength": bytes.len(), "target": target}));
        self.len += bytes.len();
        Ok(self.views.len() - 1)
    }
    fn accessor(
        &mut self,
        bytes: &[u8],
        target: u32,
        ty: &str,
        component: u32,
        count: usize,
        normalized: bool,
        minmax: Option<([f32; 3], [f32; 3])>,
    ) -> Result<usize> {
        let view = self.push(bytes, target)?;
        let mut a = serde_json::json!({"bufferView": view, "componentType": component, "count": count, "type": ty});
        if normalized {
            a["normalized"] = true.into();
        }
        if let Some((lo, hi)) = minmax {
            a["min"] = serde_json::json!(lo);
            a["max"] = serde_json::json!(hi);
        }
        self.accessors.push(a);
        Ok(self.accessors.len() - 1)
    }
}

fn bytes_of<T: Copy>(v: &[T]) -> &[u8] {
    // SAFETY: plain f32/u32/u8 arrays without padding.
    unsafe { std::slice::from_raw_parts(v.as_ptr() as *const u8, std::mem::size_of_val(v)) }
}

pub(super) fn run(
    inst: &'static Install,
    out: &Path,
    centre: Option<(f32, f32)>,
    radius: Option<f32>,
    hide_white: bool,
) -> Result<()> {
    let started = std::time::Instant::now();
    let world = WorldIndex::build(inst)?;
    let picked: Vec<u32> = match (centre, radius) {
        (Some((x, z)), Some(r)) => {
            let mut ids = Vec::new();
            world.query(x, z, r, &mut ids);
            ids.retain(|&i| {
                let p = world.instances[i as usize].position;
                (p[0] - x).hypot(p[2] - z) <= r
            });
            ids
        }
        _ => (0..world.instances.len() as u32).collect(),
    };
    let picked: Vec<u32> = picked
        .into_iter()
        .filter(|&i| world.instances[i as usize].stand_in_for.is_none())
        .collect();
    tracing::info!(
        "world export: {} instances of {}",
        picked.len(),
        world.instances.len()
    );

    let dir = out
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    let stem = out
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("paradise-city")
        .to_string();
    std::fs::create_dir_all(dir.join("textures"))?;
    let bin_name = format!("{stem}.bin");
    let mut g = Gltf {
        bin: BufWriter::new(std::fs::File::create(dir.join(&bin_name))?),
        len: 0,
        views: Vec::new(),
        accessors: Vec::new(),
    };

    let mut loader = ModelLoader::new(inst);
    loader.hide_white = hide_white;
    let mut meshes = Vec::new();
    let mut mesh_of: HashMap<u64, Option<usize>> = HashMap::new();
    let mut materials = Vec::new();
    let mut material_of: HashMap<(Option<u64>, bool, bool), usize> = HashMap::new();
    let mut images = Vec::new();
    let mut image_of: HashMap<u64, usize> = HashMap::new();
    let mut nodes = Vec::new();
    let mut units: std::collections::BTreeMap<u32, Vec<usize>> = Default::default();
    let (mut tris, mut skipped) = (0usize, 0usize);

    for &i in &picked {
        let ins = &world.instances[i as usize];
        let mesh = match mesh_of.get(&ins.model) {
            Some(m) => *m,
            None => {
                let m = match loader.load(ins.model, ins.file, 0) {
                    Some(model) => {
                        // Slot-0 textures of this model become PNG images; other slots are not exported.
                        let wanted: HashSet<u64> =
                            model.meshes.iter().filter_map(|m| m.slots[0]).collect();
                        for (key, t) in loader.take_new_textures() {
                            if wanted.contains(&key)
                                && !image_of.contains_key(&key)
                                && t.width > 0
                                && t.height > 0
                            {
                                let name = format!("textures/{key:016x}.png");
                                let f = BufWriter::new(std::fs::File::create(dir.join(&name))?);
                                let mut enc = png::Encoder::new(f, t.width, t.height);
                                enc.set_color(png::ColorType::Rgba);
                                enc.set_depth(png::BitDepth::Eight);
                                enc.write_header()?.write_image_data(&t.rgba)?;
                                images.push(
                                    serde_json::json!({"uri": name, "name": format!("{key:016x}")}),
                                );
                                image_of.insert(key, images.len() - 1);
                            }
                        }
                        let mut prims = Vec::new();
                        for pm in &model.meshes {
                            let d = Streamer::to_mesh_data(pm, None);
                            if d.indices.is_empty() || d.vertices.is_empty() {
                                continue;
                            }
                            let n = d.vertices.len();
                            let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
                            let mut pos = Vec::with_capacity(n * 3);
                            let mut nrm = Vec::with_capacity(n * 3);
                            let mut uv = Vec::with_capacity(n * 2);
                            let mut col = Vec::with_capacity(n * 4);
                            for v in &d.vertices {
                                for k in 0..3 {
                                    lo[k] = lo[k].min(v.pos[k]);
                                    hi[k] = hi[k].max(v.pos[k]);
                                }
                                pos.extend_from_slice(&v.pos);
                                let nv = Vec3::from(v.nrm).try_normalize().unwrap_or(Vec3::Y);
                                nrm.extend_from_slice(&nv.to_array());
                                uv.extend_from_slice(&v.uv);
                                col.extend_from_slice(&v.color);
                            }
                            let p = g.accessor(
                                bytes_of(&pos),
                                34962,
                                "VEC3",
                                5126,
                                n,
                                false,
                                Some((lo, hi)),
                            )?;
                            let nr =
                                g.accessor(bytes_of(&nrm), 34962, "VEC3", 5126, n, false, None)?;
                            let t =
                                g.accessor(bytes_of(&uv), 34962, "VEC2", 5126, n, false, None)?;
                            let c = g.accessor(&col, 34962, "VEC4", 5121, n, true, None)?;
                            let ix = g.accessor(
                                bytes_of(&d.indices),
                                34963,
                                "SCALAR",
                                5125,
                                d.indices.len(),
                                false,
                                None,
                            )?;
                            tris += d.indices.len() / 3;
                            let tex = d.slots[0].filter(|k| image_of.contains_key(k));
                            let key = (tex, d.cutout, d.blend);
                            let mat = *material_of.entry(key).or_insert_with(|| {
                                let mut m = serde_json::json!({"name": tex.map_or("untextured".to_string(), |k| format!("{k:016x}")),
                                    "pbrMetallicRoughness": {"metallicFactor": 0.0, "roughnessFactor": 0.8}});
                                if let Some(k) = tex {
                                    m["pbrMetallicRoughness"]["baseColorTexture"] = serde_json::json!({"index": image_of[&k]});
                                }
                                if d.cutout {
                                    m["alphaMode"] = "MASK".into();
                                    m["alphaCutoff"] = 0.5.into();
                                    m["doubleSided"] = true.into();
                                } else if d.blend {
                                    m["alphaMode"] = "BLEND".into();
                                }
                                materials.push(m);
                                materials.len() - 1
                            });
                            prims.push(serde_json::json!({"attributes": {"POSITION": p, "NORMAL": nr, "TEXCOORD_0": t, "COLOR_0": c}, "indices": ix, "material": mat}));
                        }
                        if prims.is_empty() {
                            None
                        } else {
                            meshes.push(serde_json::json!({"name": format!("{:016x}", ins.model), "primitives": prims}));
                            Some(meshes.len() - 1)
                        }
                    }
                    None => None,
                };
                mesh_of.insert(ins.model, m);
                if mesh_of.len() % 500 == 0 {
                    tracing::info!(
                        "world export: {} models, {} M triangles, {:.0} s",
                        mesh_of.len(),
                        tris / 1_000_000,
                        started.elapsed().as_secs_f32()
                    );
                }
                m
            }
        };
        let Some(mesh) = mesh else {
            skipped += 1;
            continue;
        };
        nodes.push(serde_json::json!({"name": format!("{:016x}#{i}", ins.model), "mesh": mesh, "matrix": ins.matrix}));
        units.entry(ins.unit).or_default().push(nodes.len() - 1);
    }

    // One parent node per track unit, so Blender gets a collapsible hierarchy.
    let mut roots = Vec::new();
    for (unit, children) in units {
        nodes.push(serde_json::json!({"name": format!("TRK_UNIT{unit}"), "children": children}));
        roots.push(nodes.len() - 1);
    }
    let textures: Vec<_> = (0..images.len())
        .map(|i| serde_json::json!({"source": i, "sampler": 0}))
        .collect();
    g.bin.flush()?;
    let doc = serde_json::json!({
        "asset": {"version": "2.0", "generator": "bp-viewer --export-world"},
        "scene": 0,
        "scenes": [{"name": stem, "nodes": roots}],
        "nodes": nodes,
        "meshes": meshes,
        "materials": materials,
        "textures": textures,
        "images": images,
        "samplers": [{"wrapS": 10497, "wrapT": 10497}],
        "accessors": g.accessors,
        "bufferViews": g.views,
        "buffers": [{"uri": bin_name, "byteLength": g.len}],
    });
    std::fs::write(out, serde_json::to_vec(&doc)?)?;
    tracing::info!(
        "world export: {} placements, {} unique meshes, {} triangles (unique), {} textures, {} skipped, {:.1} MB bin in {:.0} s -> {}",
        doc["nodes"].as_array().map_or(0, |n| n.len()) - doc["scenes"][0]["nodes"].as_array().map_or(0, |n| n.len()),
        meshes.len(), tris, images.len(), skipped, g.len as f64 / 1e6, started.elapsed().as_secs_f32(), out.display()
    );
    Ok(())
}
