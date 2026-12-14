//! Authored greybox compilation, independent of the GPU renderer.
use anyhow::{Context, Result};
use collision_bp::{CollisionWorld, Poly, Soup, SoupList};
use serde::{Deserialize, Serialize};
use std::{collections::BTreeMap, path::Path};
#[path = "authored/roads.rs"]
pub mod roads;
#[path = "authored/terrain.rs"]
pub mod terrain;

#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct RoadNetwork {
    #[serde(default)]
    pub city: String,
    pub roads: Vec<Road>,
    pub nodes: Vec<Node>,
    pub edges: Vec<Edge>,
    #[serde(default)]
    pub geography: serde_json::Value,
    #[serde(default)]
    pub districts: serde_json::Value,
    #[serde(default)]
    pub landmarks: serde_json::Value,
    #[serde(default)]
    pub stunts: serde_json::Value,
    #[serde(default)]
    pub grade_separated_crossings: Vec<Crossing>,
    /// Validated station profiles authored for the compiled road topology.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub resolved_profiles: Option<Vec<Vec<[f32; 3]>>>,
    /// Locally tessellate vertical profile corners without moving the road path.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub smooth_profile_edges: Vec<usize>,
    /// Authored portal topology has already been resolved and locally repaired.
    #[serde(default)]
    pub topology_resolved: bool,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub junction_mouth_extensions: Vec<JunctionMouthExtension>,
    /// Explicit short ground links whose overlapping aprons share one solved height.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub unified_apron_edges: Vec<usize>,
}
#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct JunctionMouthExtension {
    pub node: usize,
    pub position_xz_m: [f32; 2],
    pub radius_m: f32,
}
#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct Road {
    pub id: String,
    pub name: String,
    #[serde(default)]
    pub control_points_km: Vec<[f32; 2]>,
    #[serde(default)]
    pub points: Vec<[f32; 3]>,
    #[serde(default)]
    pub road_type: String,
    #[serde(default)]
    pub district: String,
    #[serde(default)]
    pub structure: String,
    #[serde(default)]
    pub width_m: f32,
    #[serde(default)]
    pub lane_count: u32,
    #[serde(default)]
    pub bank_degrees: f32,
    #[serde(default)]
    pub shortcut: bool,
    #[serde(default)]
    pub traffic_eligible: bool,
    #[serde(default)]
    pub design_speed_kmh: f32,
}
#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct Node {
    pub id: usize,
    pub position_m: [f32; 3],
    #[serde(default)]
    pub layer: serde_json::Value,
    #[serde(default)]
    pub edges: Vec<usize>,
}
#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct Edge {
    pub id: usize,
    pub road_id: String,
    pub from_node: usize,
    pub to_node: usize,
    pub polyline_m: Vec<[f32; 3]>,
    pub width_m: f32,
    #[serde(default)]
    pub shoulder_width_m: f32,
    #[serde(default)]
    pub structure: String,
    #[serde(default)]
    pub road_type: String,
    #[serde(default)]
    pub district: String,
    #[serde(default)]
    pub surface_type: String,
    #[serde(default)]
    pub bank_degrees: f32,
    #[serde(default)]
    pub lane_count: u32,
    #[serde(default)]
    pub design_speed_kmh: f32,
    #[serde(default)]
    pub shortcut: bool,
    #[serde(default)]
    pub traffic_eligible: bool,
    #[serde(default)]
    pub length_m: f32,
    #[serde(default)]
    pub bidirectional: bool,
}
#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct Crossing {
    /// Stable edge ownership for locally repaired or repeated road crossings.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub edge_a: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub edge_b: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub upper_edge: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub station_a_m: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub station_b_m: Option<f32>,
    pub road_a: String,
    pub road_b: String,
    pub position_xz_m: [f32; 2],
    pub clearance_m: f32,
}
#[derive(Clone, Copy, Debug)]
pub struct GeneratedVertex {
    pub position: [f32; 3],
    pub normal: [f32; 3],
    pub color: [u8; 4],
    pub uv: [f32; 2],
}
#[derive(Clone, Debug)]
pub struct Geometry {
    pub vertices: Vec<GeneratedVertex>,
    pub indices: Vec<u32>,
    pub props: u32,
    pub collidable: bool,
    /// Installed retail texture resource; None uses the shared white material.
    pub texture: Option<u64>,
}
impl Geometry {
    pub fn new(props: u32, collidable: bool) -> Self {
        Self {
            vertices: Vec::new(),
            indices: Vec::new(),
            props,
            collidable,
            texture: None,
        }
    }
    pub fn triangle(&mut self, a: [f32; 3], b: [f32; 3], c: [f32; 3], color: [u8; 4]) {
        let av = glam::Vec3::from(a);
        let bv = glam::Vec3::from(b);
        let cv = glam::Vec3::from(c);
        let cross = (bv - av).cross(cv - av);
        if cross.length_squared() < 1e-10 {
            return;
        }
        let n = cross.normalize().to_array();
        let i = self.vertices.len() as u32;
        for position in [a, b, c] {
            self.vertices.push(GeneratedVertex {
                position,
                uv: [position[0] / 4., position[2] / 4.],
                normal: n,
                color,
            });
        }
        self.indices.extend([i, i + 1, i + 2]);
    }
}
#[derive(Clone, Debug)]
pub struct Chunk {
    pub key: [i32; 2],
    pub meshes: Vec<Geometry>,
    pub bounds_min: [f32; 3],
    pub bounds_max: [f32; 3],
}
impl Chunk {
    pub fn new(key: [i32; 2]) -> Self {
        Self {
            key,
            meshes: Vec::new(),
            bounds_min: [f32::INFINITY; 3],
            bounds_max: [f32::NEG_INFINITY; 3],
        }
    }
}
/// Bucket triangles, not whole roads, so resident geometry follows spatial cells.
pub fn add_geometry(chunks: &mut BTreeMap<(i32, i32), Chunk>, geometry: Geometry, chunk_size: f32) {
    let mut grouped: BTreeMap<(i32, i32), Geometry> = BTreeMap::new();
    for tri in geometry.indices.chunks_exact(3) {
        let p = [
            geometry.vertices[tri[0] as usize],
            geometry.vertices[tri[1] as usize],
            geometry.vertices[tri[2] as usize],
        ];
        let x = p.iter().map(|v| v.position[0]).sum::<f32>() / 3.;
        let z = p.iter().map(|v| v.position[2]).sum::<f32>() / 3.;
        let key = (
            (x / chunk_size).floor() as i32,
            (z / chunk_size).floor() as i32,
        );
        let g = grouped
            .entry(key)
            .or_insert_with(|| { let mut g=Geometry::new(geometry.props, geometry.collidable); g.texture=geometry.texture; g });
        let n = g.vertices.len() as u32;
        g.vertices.extend(p);
        g.indices.extend([n, n + 1, n + 2]);
    }
    for (key, g) in grouped {
        let c = chunks
            .entry(key)
            .or_insert_with(|| Chunk::new([key.0, key.1]));
        for v in &g.vertices {
            for k in 0..3 {
                c.bounds_min[k] = c.bounds_min[k].min(v.position[k]);
                c.bounds_max[k] = c.bounds_max[k].max(v.position[k]);
            }
        }
        c.meshes.push(g);
    }
}
#[derive(Clone, Copy, Debug)]
pub struct BuildOptions {
    pub chunk_size: f32,
    pub terrain_step: f32,
}
impl Default for BuildOptions {
    fn default() -> Self {
        Self {
            chunk_size: 512.,
            terrain_step: 16.,
        }
    }
}
#[derive(Clone, Copy, Debug)]
pub struct Spawn {
    pub position: [f32; 3],
    pub heading_radians: f32,
}
#[derive(Default, Debug, Serialize)]
pub struct BuildStats {
    pub roads: usize,
    pub graph_nodes: usize,
    pub graph_edges: usize,
    pub chunks: usize,
    pub triangles: usize,
    pub vertices: usize,
    pub collision_triangles: usize,
    pub junction_clusters: usize,
    pub clearance_corrections: usize,
    pub unresolved_clearances: usize,
    pub max_grade_percent: f32,
    pub compile_ms: f64,
}
pub struct CompiledWorld {
    pub chunks: Vec<Chunk>,
    pub far_meshes: Vec<Geometry>,
    pub spawn: Spawn,
    pub stats: BuildStats,
    pub network: RoadNetwork,
}
pub fn load_and_compile(path: &Path, options: BuildOptions) -> Result<CompiledWorld> {
    let t = std::time::Instant::now();
    anyhow::ensure!(
        options.chunk_size >= 64. && options.terrain_step >= 4.,
        "invalid authored chunk/terrain sampling dimensions"
    );
    let mut network: RoadNetwork = serde_json::from_slice(
        &std::fs::read(path).with_context(|| format!("read {}", path.display()))?,
    )?;
    anyhow::ensure!(!network.edges.is_empty(), "authored network has no roads");
    for (i, n) in network.nodes.iter().enumerate() {
        anyhow::ensure!(n.id == i, "node identifiers must be dense");
    }
    let mut chunks = BTreeMap::new();
    let mut stats = BuildStats {
        roads: network.roads.len(),
        graph_nodes: network.nodes.len(),
        graph_edges: network.edges.len(),
        ..Default::default()
    };
    roads::build(&mut network, options, &mut chunks, &mut stats)?;
    terrain::build(&network, options, &mut chunks)?;
    let spawn_edge = network
        .edges
        .iter()
        .find(|e| {
            e.district == "lantern"
                && e.structure == "surface"
                && !e.shortcut
                && e.polyline_m.len() > 1
        })
        .unwrap_or(&network.edges[0]);
    let p = spawn_edge.polyline_m[0];
    let q = spawn_edge.polyline_m[1];
    let spawn = Spawn {
        position: [p[0], p[1] + 1.0, p[2]],
        heading_radians: (q[0] - p[0]).atan2(q[2] - p[2]),
    };
    let chunks: Vec<_> = chunks.into_values().collect();
    stats.chunks = chunks.len();
    for c in &chunks {
        for g in &c.meshes {
            stats.vertices += g.vertices.len();
            stats.triangles += g.indices.len() / 3;
            if g.collidable {
                stats.collision_triangles += g.indices.len() / 3;
            }
        }
    }
    stats.compile_ms = t.elapsed().as_secs_f64() * 1000.;
    let far_meshes = terrain::build_far(&network, 64., options.chunk_size);
    Ok(CompiledWorld {
        chunks,
        far_meshes,
        spawn,
        stats,
        network,
    })
}
impl CompiledWorld {
    pub fn collision_world(&self) -> CollisionWorld {
        let mut world = CollisionWorld::default();
        for c in &self.chunks {
            let mut soups = Vec::new();
            for g in &c.meshes {
                if !g.collidable {
                    continue;
                }
                let mut soup = Soup {
                    vertices: Vec::new(),
                    polys: Vec::new(),
                    min: [f32::INFINITY; 3],
                    max: [f32::NEG_INFINITY; 3],
                };
                for tri in g.indices.chunks_exact(3) {
                    if soup.vertices.len() + 3 > 255 {
                        soups.push(soup);
                        soup = Soup {
                            vertices: Vec::new(),
                            polys: Vec::new(),
                            min: [f32::INFINITY; 3],
                            max: [f32::NEG_INFINITY; 3],
                        };
                    }
                    let b = soup.vertices.len() as u8;
                    for &i in tri {
                        let p = g.vertices[i as usize].position;
                        for k in 0..3 {
                            soup.min[k] = soup.min[k].min(p[k]);
                            soup.max[k] = soup.max[k].max(p[k]);
                        }
                        soup.vertices.push(p);
                    }
                    soup.polys.push(Poly {
                        v: [b, b + 1, b + 2],
                        v3: None,
                        props: g.props,
                        tail: [0; 4],
                    });
                }
                if !soup.polys.is_empty() {
                    soups.push(soup);
                }
            }
            world.add_list(SoupList {
                min: c.bounds_min,
                max: c.bounds_max,
                soups,
            });
        }
        world
    }
}

