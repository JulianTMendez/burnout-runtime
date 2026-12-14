//! Authored greybox adapter. Geometry uses the existing Scene allocator and collision queries.
//! CPU geometry and collision stay resident for the initial PC prototype; GPU cells are evicted.
use anyhow::Result;
use bp_world::authored::{load_and_compile, BuildOptions, CompiledWorld, Spawn};
use glam::{Vec3, Vec4};
use renderer::scene::{MeshData, MeshMaterial, Scene, TextureData, Vertex};
use renderer::Renderer;
use std::{
    collections::{BTreeMap, HashMap, HashSet},
    path::Path,
    time::{Duration, Instant},
};

struct Resident {
    meshes: Vec<usize>,
    bytes: usize,
    last_used: u64,
}
struct FarResident {
    mesh: usize,
    centre: Vec3,
    radius: f32,
    key: [i32; 2],
}
pub(crate) struct AsterWorld {
    pub(crate) compiled: CompiledWorld,
    resident: HashMap<usize, Resident>,
    white_uploaded: bool,
    road_textures: Vec<(u64, TextureData)>,
    retail: Option<super::retail_roads::RetailRoadKit>,
    retail_counted: bool,
    corridors: Option<super::retail_corridors::RetailCorridors>,
    frame: u64,
    pub(crate) gpu_bytes: usize,
    pub(crate) evictions: usize,
    pub(crate) uploads: usize,
    pub(crate) upload_ms: f64,
    tour: Vec<[f32; 3]>,
    tour_stations: Vec<f32>,
    far_resident: Vec<FarResident>,
    pub(crate) far_gpu_bytes: usize,
    pub(crate) far_triangles: usize,
    far_uploaded: bool,
    cell_size: f32,
    editor: Option<super::world_editor::EditorWorld>,
    editor_collision: Option<Vec<collision_bp::SoupList>>,
}
impl AsterWorld {
    pub(crate) fn load(
        path: &Path,
        chunk_size: f32,
        terrain_step: f32,
        inst: &assets::Install,
    ) -> Result<Self> {
        if let Some(mut v) = super::world_editor::manifest(path)? {
            let editor = super::world_editor::EditorWorld::load(path, &mut v)?;
            let editor_collision = Some(editor.collision_lists()?);
            let network = serde_json::from_value(v["network"].clone())?;
            let position: [f32; 3] = serde_json::from_value(v["spawn"]["position"].clone())?;
            let heading_radians = v["spawn"]["heading_radians"].as_f64().unwrap_or(0.) as f32;
            let compiled = CompiledWorld {
                chunks: vec![],
                far_meshes: vec![],
                spawn: Spawn {
                    position,
                    heading_radians,
                },
                stats: Default::default(),
                network,
            };
            return Ok(Self {
                compiled,
                resident: HashMap::new(),
                white_uploaded: false,
                road_textures: vec![],
                retail: None,
                retail_counted: false,
                corridors: None,
                frame: 0,
                gpu_bytes: 0,
                evictions: 0,
                uploads: 0,
                upload_ms: 0.,
                tour: vec![],
                tour_stations: vec![],
                far_resident: vec![],
                far_gpu_bytes: 0,
                far_triangles: 0,
                far_uploaded: false,
                cell_size: chunk_size,
                editor: Some(editor),
                editor_collision,
            });
        }
        let mut road_textures = Vec::new();
        for key in [0x630d39d2, 0x4710c5d5, 0x51836365, 0x48990bf6] {
            let raw = inst.load(key, None)?;
            let header = bp_texture::TextureHeader::parse(&raw.main)?;
            let rgba = header.decode_mip0(&raw.gfx)?;
            tracing::info!(
                "Aster Bay retail road texture {key:#x}: {}x{} from {}",
                header.width,
                header.height,
                inst.files[raw.file as usize].display()
            );
            road_textures.push((
                key,
                TextureData {
                    width: header.width,
                    height: header.height,
                    rgba,
                },
            ));
        }
        road_textures.push((
            bp_world::authored::roads::JUNCTION_ASPHALT,
            junction_asphalt(inst)?,
        ));
        let started = Instant::now();
        let mut compiled = load_and_compile(
            path,
            BuildOptions {
                chunk_size,
                terrain_step,
            },
        )?;
        tracing::info!(
            "Aster Bay compiled in {:.1} ms: {:?}",
            started.elapsed().as_secs_f64() * 1000.,
            compiled.stats
        );
        let retail = super::retail_roads::RetailRoadKit::load(
            inst,
            &mut compiled,
            &path.with_file_name("retail-road-kit.json"),
        )?;
        let corridors = super::retail_corridors::RetailCorridors::load(
            inst,
            &mut compiled,
            &path.with_file_name("retail-corridor-kit.json"),
            chunk_size,
            retail.as_ref().map_or(&[][..], |k| k.positions()),
        )?;
        let tour = highway_tour(&compiled.network);
        let mut tour_stations = vec![0.];
        for pair in tour.windows(2) {
            tour_stations.push(
                tour_stations.last().copied().unwrap()
                    + Vec3::from(pair[0]).distance(Vec3::from(pair[1])),
            );
        }
        tracing::info!("Aster Bay renderer benchmark route: {:.1} m, {} samples; camera traversal is not a vehicle playtest",tour_stations.last().copied().unwrap_or(0.),tour.len());
        Ok(Self {
            compiled,
            resident: HashMap::new(),
            white_uploaded: false,
            road_textures,
            retail,
            retail_counted: false,
            corridors,
            frame: 0,
            gpu_bytes: 0,
            evictions: 0,
            uploads: 0,
            upload_ms: 0.,
            tour,
            tour_stations,
            far_resident: Vec::new(),
            far_gpu_bytes: 0,
            far_triangles: 0,
            far_uploaded: false,
            cell_size: chunk_size,
            editor: None,
            editor_collision: None,
        })
    }
    pub(crate) fn collision_world(&self) -> collision_bp::CollisionWorld {
        if let Some(lists) = &self.editor_collision {
            let mut w = collision_bp::CollisionWorld::default();
            for list in lists {
                w.add_list(list.clone());
            }
            return w;
        }
        let mut w = self.compiled.collision_world();
        if let Some(kit) = &self.retail {
            kit.add_collision(&mut w);
        }
        if let Some(kit) = &self.corridors {
            kit.add_collision(&mut w);
        }
        w
    }
    /// Quality profile for editor packages (`--lod-scale`, `--min-size`); the authored path ignores it.
    pub(crate) fn set_editor_quality(&mut self, lod_scale: f32, min_size: f32) {
        if let Some(e) = &mut self.editor {
            e.set_quality(lod_scale, min_size);
        }
    }
    pub(crate) fn spawn(&self) -> Spawn {
        self.compiled.spawn.clone()
    }
    pub(crate) fn network(&self) -> &bp_world::authored::RoadNetwork {
        &self.compiled.network
    }
    /// Select the nearest authored road sample, preserving its own deck height.
    /// --at is intentionally a horizontal road selection; road-ID selection can be added later.
    pub(crate) fn spawn_at(&self, x: f32, z: f32) -> Spawn {
        let mut best = self.spawn();
        let mut distance = f32::INFINITY;
        for edge in &self.compiled.network.edges {
            for pair in edge.polyline_m.windows(2) {
                let a = Vec3::from(pair[0]);
                let b = Vec3::from(pair[1]);
                let d = b - a;
                let len = d.x * d.x + d.z * d.z;
                if len < 0.001 {
                    continue;
                }
                let t = (((x - a.x) * d.x + (z - a.z) * d.z) / len).clamp(0., 1.);
                let p = a + d * t;
                let dist = (p.x - x).powi(2) + (p.z - z).powi(2);
                if dist < distance {
                    distance = dist;
                    best = Spawn {
                        position: p.to_array(),
                        heading_radians: d.x.atan2(d.z),
                    };
                }
            }
        }
        best
    }
    pub(crate) fn resident_count(&self) -> usize {
        self.editor
            .as_ref()
            .map_or(self.resident.len(), |e| e.resident_count())
    }
    /// Camera follows one connected highway at 110 m/s and reverses at its ends.
    /// This deliberately does not move or teleport the simulated player car.
    pub(crate) fn tour_camera(&self, seconds: f32) -> (Vec3, Vec3) {
        let total = self.tour_stations.last().copied().unwrap_or(0.);
        if total < 1. {
            let eye = Vec3::from(self.compiled.spawn.position) + Vec3::Y * 6.;
            return (eye, eye + Vec3::Z * 30.);
        }
        let phase = (seconds * 110.).rem_euclid(total * 2.);
        let (at, forward) = if phase <= total {
            (phase, true)
        } else {
            (total * 2. - phase, false)
        };
        let sample = |station: f32| {
            let j = self
                .tour_stations
                .partition_point(|s| *s < station)
                .clamp(1, self.tour.len() - 1);
            let a = self.tour_stations[j - 1];
            let b = self.tour_stations[j];
            Vec3::from(self.tour[j - 1]).lerp(
                Vec3::from(self.tour[j]),
                ((station - a) / (b - a).max(0.001)).clamp(0., 1.),
            )
        };
        let eye = sample(at) + Vec3::Y * 6.;
        let mut look_station = (at + if forward { 45. } else { -45. }).clamp(0., total);
        if (look_station - at).abs() < 1. {
            look_station = (at + if forward { -10. } else { 10. }).clamp(0., total);
        }
        let target = sample(look_station) + Vec3::Y * 3.;
        (
            eye,
            if target.distance_squared(eye) > 0.1 {
                target
            } else {
                eye + Vec3::Z
            },
        )
    }
    pub(crate) fn collect(
        &mut self,
        renderer: &Renderer,
        scene: &mut Scene,
        camera: Vec3,
        radius: f32,
        planes: &[Vec4; 6],
        shadows: Option<&[[Vec4; 6]; 3]>,
        builders: &mut super::DrawBuilders,
        main: bool,
        unbounded: bool,
    ) {
        if let Some(editor) = &mut self.editor {
            if let Err(e) = editor.collect(
                renderer, scene, camera, radius, planes, shadows, builders, main, unbounded,
            ) {
                tracing::error!("editor rendering: {e:#}");
            }
            self.gpu_bytes = editor.gpu_bytes();
            return;
        }
        if !self.white_uploaded {
            scene.add_texture(
                renderer,
                super::WHITE_TEXTURE,
                &TextureData {
                    width: 1,
                    height: 1,
                    rgba: vec![255; 4],
                },
            );
            for (key, texture) in &self.road_textures {
                if !scene.has_texture(*key) {
                    let (mips, levels) = renderer::scene::texture_mips(
                        texture.width,
                        texture.height,
                        texture.rgba.clone(),
                    );
                    scene.add_texture_mips(
                        renderer,
                        *key,
                        texture.width,
                        texture.height,
                        &mips,
                        levels,
                    );
                }
            }
            if let Some(kit) = &mut self.corridors {
                kit.upload_textures(renderer, scene);
                self.gpu_bytes += kit.texture_bytes;
            }
            self.white_uploaded = true;
        }
        // A coarse non-colliding city silhouette stays resident beyond streamed detail.
        // It shares the existing Scene allocator/material and is counted in GPU bytes.
        if !self.far_uploaded && (main || unbounded) {
            let t = Instant::now();
            for geometry in &self.compiled.far_meshes {
                if geometry.indices.is_empty() {
                    continue;
                }
                let (lo, hi) = geometry.vertices.iter().fold(
                    (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY)),
                    |(lo, hi), v| {
                        let p = Vec3::from(v.position);
                        (lo.min(p), hi.max(p))
                    },
                );
                let data = geometry_mesh(geometry);
                self.far_gpu_bytes +=
                    data.vertices.len() * std::mem::size_of::<Vertex>() + data.indices.len() * 4;
                self.far_triangles += data.indices.len() / 3;
                let centre = (lo + hi) * 0.5;
                self.far_resident.push(FarResident {
                    mesh: scene.add_mesh(renderer, &data),
                    centre,
                    radius: (hi - lo).length() * 0.5,
                    key: [
                        (centre.x / self.cell_size).floor() as i32,
                        (centre.z / self.cell_size).floor() as i32,
                    ],
                });
            }
            self.gpu_bytes += self.far_gpu_bytes;
            self.far_uploaded = true;
            tracing::info!("Aster Bay coarse distant geometry: {} draws, {} triangles, {:.2} MiB, {:.1} ms initial upload",self.far_resident.len(),self.far_triangles,self.far_gpu_bytes as f64/1048576.,t.elapsed().as_secs_f64()*1000.);
        }
        if main {
            self.frame += 1;
        }
        let started = Instant::now();
        let mut near: Vec<(usize, f32)> = self
            .compiled
            .chunks
            .iter()
            .enumerate()
            .filter_map(|(i, c)| {
                let lo = Vec3::from(c.bounds_min);
                let hi = Vec3::from(c.bounds_max);
                let dx = (lo.x - camera.x).max(0.).max(camera.x - hi.x);
                let dz = (lo.z - camera.z).max(0.).max(camera.z - hi.z);
                let distance = (dx * dx + dz * dz).sqrt();
                (distance <= radius).then_some((i, distance))
            })
            .collect();
        near.sort_by(|a, b| a.1.total_cmp(&b.1));
        let mut detailed = HashSet::new();
        for (i, _) in near {
            let chunk = &self.compiled.chunks[i];
            let lo = Vec3::from(chunk.bounds_min);
            let hi = Vec3::from(chunk.bounds_max);
            let centre = (lo + hi) * 0.5;
            let bound = (hi - lo).length() * 0.5;
            let visible = super::sphere_visible(planes, centre, bound);
            let cast: [bool; 3] = std::array::from_fn(|n| {
                shadows.is_some_and(|p| super::sphere_visible(&p[n], centre, bound))
            });
            if !visible && !cast.iter().any(|v| *v) {
                continue;
            }
            if !self.resident.contains_key(&i) {
                // Upload a complete cell atomically. A single cell may exceed the time budget;
                // log and measure this rather than leaving half a road resident.
                if !unbounded && (!main || started.elapsed() > Duration::from_millis(2)) {
                    continue;
                }
                let mut meshes = Vec::new();
                let mut bytes = 0;
                for geometry in &chunk.meshes {
                    if geometry.indices.is_empty() {
                        continue;
                    }
                    let data = geometry_mesh(geometry);
                    bytes += data.vertices.len() * std::mem::size_of::<Vertex>()
                        + geometry.indices.len() * 4;
                    meshes.push(scene.add_mesh(renderer, &data));
                }
                if let Some(kit) = &self.corridors {
                    let (native, native_bytes) = kit.upload_cell(chunk.key, renderer, scene);
                    meshes.extend(native);
                    bytes += native_bytes;
                }
                self.gpu_bytes += bytes;
                self.uploads += 1;
                self.resident.insert(
                    i,
                    Resident {
                        meshes,
                        bytes,
                        last_used: self.frame,
                    },
                );
            }
            let resident = self.resident.get_mut(&i).unwrap();
            resident.last_used = self.frame;
            if visible {
                detailed.insert(chunk.key);
            }
            for &mesh in &resident.meshes {
                if visible {
                    builders.main.push(mesh, super::IDENTITY);
                }
                for (yes, list) in cast.iter().zip(&mut builders.shadow) {
                    if *yes {
                        list.push(mesh, super::IDENTITY);
                    }
                }
            }
        }
        for far in &self.far_resident {
            if !detailed.contains(&far.key)
                && far.centre.distance(camera) - far.radius <= 6500.
                && super::sphere_visible(planes, far.centre, far.radius)
            {
                builders.main.push(far.mesh, super::IDENTITY);
            }
        }
        if let Some(kit) = &mut self.retail {
            kit.collect(renderer, scene, camera, radius, planes, shadows, builders);
            if !self.retail_counted {
                self.gpu_bytes += kit.bytes;
                self.retail_counted = true;
            }
        }
        if main {
            self.upload_ms += started.elapsed().as_secs_f64() * 1000.;
            let budget = std::env::var("BP_ASTER_GPU_BUDGET_MB")
                .ok()
                .and_then(|n| n.parse::<usize>().ok())
                .unwrap_or(128)
                * 1048576;
            let mut stale: Vec<_> = self
                .resident
                .iter()
                .filter(|(_, r)| r.last_used + 120 < self.frame)
                .map(|(&i, r)| (i, r.last_used))
                .collect();
            stale.sort_by_key(|(_, frame)| *frame);
            for (i, _) in stale {
                let c = &self.compiled.chunks[i];
                let centre = (Vec3::from(c.bounds_min) + Vec3::from(c.bounds_max)) * 0.5;
                if self.gpu_bytes <= budget
                    && centre.distance(camera) < radius * 2. + self.compiled_chunk_size()
                {
                    continue;
                }
                if let Some(old) = self.resident.remove(&i) {
                    for mesh in old.meshes {
                        scene.remove_mesh(mesh);
                    }
                    self.gpu_bytes -= old.bytes;
                    self.evictions += 1;
                }
            }
        }
    }
    pub(crate) fn capture_editor_geometry(&self) -> Result<()> {
        for (key, t) in &self.road_textures {
            super::world_editor::capture_texture(*key, t.width, t.height, &t.rgba)?;
        }
        for c in &self.compiled.chunks {
            for (i, g) in c.meshes.iter().enumerate() {
                if g.indices.is_empty() {
                    continue;
                }
                let mesh = geometry_mesh(g);
                let anchor = (Vec3::from(c.bounds_min) + Vec3::from(c.bounds_max)) * 0.5;
                let mut soups = Vec::new();
                if g.collidable {
                    for tri in g.indices.chunks_exact(3) {
                        super::retail_roads::soup_emit(
                            &mut soups,
                            tri.try_into()
                                .map(|indices: &[u32; 3]| {
                                    indices.map(|j| g.vertices[j as usize].position)
                                })
                                .unwrap(),
                            g.props,
                            [0; 4],
                        );
                    }
                }
                super::world_editor::capture(
                    &format!("cell-{}-{}-{i}", c.key[0], c.key[1]),
                    &[(&mesh, None)],
                    &soups,
                    anchor,
                    serde_json::json!({"category":"Terrain","cell":c.key,"source":"authored compiled geometry","district":"world","collidable":g.collidable}),
                    false,
                )?;
            }
        }
        for (i, g) in self.compiled.far_meshes.iter().enumerate() {
            let mesh = geometry_mesh(g);
            super::world_editor::capture(
                &format!("far-{i}"),
                &[(&mesh, None)],
                &[],
                Vec3::ZERO,
                serde_json::json!({"category":"Terrain","lod":"far","district":"world"}),
                false,
            )?;
        }
        if let Some(k) = &self.retail {
            k.capture_editor()?;
        }
        Ok(())
    }
    fn compiled_chunk_size(&self) -> f32 {
        self.cell_size
    }
}

pub(crate) fn geometry_mesh(geometry: &bp_world::authored::Geometry) -> MeshData {
    // Junction asphalt tiles every 16 m (authored UVs repeat every 4 m).
    let uv_scale = if geometry.texture == Some(bp_world::authored::roads::JUNCTION_ASPHALT) {
        0.25
    } else {
        1.0
    };
    let vertices = geometry
        .vertices
        .iter()
        .map(|v| Vertex {
            pos: v.position,
            nrm: v.normal,
            color: v.color,
            uv: [v.uv[0] * uv_scale, v.uv[1] * uv_scale],
            uv1: [0.; 2],
            tan: [0.; 3],
            bone: [0; 4],
            bone_w: [0; 4],
        })
        .collect();
    let mut mesh = MeshData {
        vertices,
        indices: geometry.indices.clone(),
        slots: [
            Some(geometry.texture.unwrap_or(super::WHITE_TEXTURE)),
            None,
            None,
            None,
        ],
        cutout: false,
        blend: false,
        detail: false,
        tint: false,
        material: MeshMaterial::default(),
        technique: None,
        material_values: Vec::new(),
        gpu_damage: false,
        tech_textures: [None; renderer::scene::TECH_TEXTURES],
    };
    // Fallback connectors and terrain retain exact UV/color/skin seams while
    // sharing equivalent vertices, just as the native road batches do.
    super::retail_corridors::reindex(&mut mesh);
    mesh
}

/// Follow actual graph adjacency; concatenating unrelated edge IDs would teleport the camera.
fn highway_tour(network: &bp_world::authored::RoadNetwork) -> Vec<[f32; 3]> {
    let mut lengths: BTreeMap<&str, f32> = BTreeMap::new();
    for e in &network.edges {
        if e.road_type == "highway" {
            *lengths.entry(&e.road_id).or_default() += e.length_m;
        }
    }
    let Some((&road, _)) = lengths.iter().max_by(|a, b| a.1.total_cmp(b.1)) else {
        return network
            .edges
            .first()
            .map_or(Vec::new(), |e| e.polyline_m.clone());
    };
    let edges: Vec<_> = network.edges.iter().filter(|e| e.road_id == road).collect();
    let mut degrees: BTreeMap<usize, usize> = BTreeMap::new();
    for e in &edges {
        for node in [e.from_node, e.to_node] {
            *degrees.entry(node).or_default() += 1;
        }
    }
    let Some((&start, _)) = degrees
        .iter()
        .min_by_key(|(node, degree)| (**degree, **node))
    else {
        return Vec::new();
    };
    let mut node = start;
    let mut used = HashSet::new();
    let mut points = Vec::new();
    loop {
        let Some(edge) = edges
            .iter()
            .find(|e| !used.contains(&e.id) && (e.from_node == node || e.to_node == node))
        else {
            break;
        };
        used.insert(edge.id);
        let mut segment = edge.polyline_m.clone();
        if edge.to_node == node {
            segment.reverse();
            node = edge.from_node;
        } else {
            node = edge.to_node;
        }
        if !points.is_empty() && !segment.is_empty() {
            segment.remove(0);
        }
        points.extend(segment);
    }
    points
}

#[cfg(test)]
mod tests {
    use super::*;
    fn fixture() -> bp_world::authored::RoadNetwork {
        serde_json::from_value(serde_json::json!({"city":"test","roads":[],"nodes":[],"edges":[
            {"id":0,"road_id":"h","from_node":0,"to_node":1,"polyline_m":[[0.,0.,0.],[0.,0.,100.]],"width_m":16.,"road_type":"highway","length_m":100.},
            {"id":1,"road_id":"h","from_node":1,"to_node":2,"polyline_m":[[0.,0.,100.],[100.,0.,100.]],"width_m":16.,"road_type":"highway","length_m":100.},
            {"id":2,"road_id":"h","from_node":10,"to_node":11,"polyline_m":[[9000.,0.,0.],[9100.,0.,0.]],"width_m":16.,"road_type":"highway","length_m":100.}
        ]})).unwrap()
    }
    #[test]
    fn renderer_tour_does_not_teleport_between_disconnected_graph_fragments() {
        let route = highway_tour(&fixture());
        assert_eq!(route, vec![[0., 0., 0.], [0., 0., 100.], [100., 0., 100.]]);
    }
    #[test]
    fn renderer_camera_remains_finite_at_both_route_reversals() {
        let network = fixture();
        let tour = highway_tour(&network);
        let world = AsterWorld {
            compiled: CompiledWorld {
                chunks: vec![],
                far_meshes: vec![],
                spawn: Spawn {
                    position: [0.; 3],
                    heading_radians: 0.,
                },
                stats: Default::default(),
                network,
            },
            resident: HashMap::new(),
            white_uploaded: false,
            road_textures: vec![],
            retail: None,
            retail_counted: false,
            corridors: None,
            frame: 0,
            gpu_bytes: 0,
            evictions: 0,
            uploads: 0,
            upload_ms: 0.,
            tour,
            tour_stations: vec![0., 100., 200.],
            far_resident: Vec::new(),
            far_gpu_bytes: 0,
            far_triangles: 0,
            far_uploaded: false,
            cell_size: 512.,
            editor: None,
            editor_collision: None,
        };
        for seconds in [0., 200. / 110., 400. / 110.] {
            let (eye, target) = world.tour_camera(seconds);
            assert!(glam::Mat4::look_at_rh(eye, target, Vec3::Y).is_finite());
        }
    }
}

/// Plain asphalt for authored junction aprons and connectors: the native road atlas's plain-asphalt block
/// (lower-left 1024 px of 2048), halved to 512 px and brightened to street grey (the game lightens it in its
/// road shader; the authored geometry draws diffuse only).
fn junction_asphalt(inst: &assets::Install) -> Result<TextureData> {
    let key = bp_world::authored::roads::JUNCTION_ASPHALT_SOURCE;
    let raw = inst.load(key, None)?;
    let header = bp_texture::TextureHeader::parse(&raw.main)?;
    let rgba = header.decode_mip0(&raw.gfx)?;
    let (w, h) = (header.width as usize, header.height as usize);
    anyhow::ensure!(w == 2048 && h == 2048, "unexpected road atlas size {w}x{h}");
    let (n, mut sum) = (512usize, 0f64);
    let mut out = vec![0u8; n * n * 4];
    for y in 0..n {
        for x in 0..n {
            for c in 0..3 {
                let mut v = 0u32;
                for dy in 0..2 {
                    for dx in 0..2 {
                        v += rgba[((1024 + y * 2 + dy) * w + x * 2 + dx) * 4 + c] as u32;
                    }
                }
                out[(y * n + x) * 4 + c] = (v / 4) as u8;
                sum += (v / 4) as f64;
            }
            out[(y * n + x) * 4 + 3] = 255;
        }
    }
    // Flatten the block's large light/dark patches (subtract a wrapped 64 px box blur, keep the grain) so
    // repeats are not visible, then lift it to street grey.
    let mean = sum / (n * n * 3) as f64;
    let r = 32usize;
    let mut flat = vec![0f64; n * n * 3];
    for c in 0..3 {
        let src: Vec<f64> = (0..n * n).map(|i| out[i * 4 + c] as f64).collect();
        let mut rows = vec![0f64; n * n];
        for y in 0..n {
            let mut acc: f64 = (0..=2 * r).map(|k| src[y * n + (k + n - r) % n]).sum();
            for x in 0..n {
                rows[y * n + x] = acc;
                acc += src[y * n + (x + r + 1) % n] - src[y * n + (x + n - r) % n];
            }
        }
        for x in 0..n {
            let mut acc: f64 = (0..=2 * r).map(|k| rows[((k + n - r) % n) * n + x]).sum();
            for y in 0..n {
                let blur = acc / ((2 * r + 1) * (2 * r + 1)) as f64;
                flat[(y * n + x) * 3 + c] = src[y * n + x] - blur + mean;
                acc += rows[((y + r + 1) % n) * n + x] - rows[((y + n - r) % n) * n + x];
            }
        }
    }
    let gain = (150.0 / mean).clamp(1.0, 4.0);
    for (i, p) in out.chunks_exact_mut(4).enumerate() {
        for c in 0..3 {
            p[c] = (flat[i * 3 + c] * gain).clamp(0.0, 255.0) as u8;
        }
    }
    tracing::info!("Aster Bay junction asphalt: {n}x{n} from {key:#x}, gain {gain:.2}");
    Ok(TextureData {
        width: n as u32,
        height: n as u32,
        rgba: out,
    })
}
