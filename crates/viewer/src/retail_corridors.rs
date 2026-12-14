//! Cropped retail road modules fitted to authored guides, batched into the existing world cells.
use super::retail_roads::{
    bare, bounds, clip, emit, generated, inside, outside, soup_emit, ungenerated, NativeMaterial,
};
use anyhow::{Context, Result};
use assets::Install;
use bp_world::{
    authored::{Chunk, CompiledWorld, Geometry},
    ModelLoader,
};
use collision_bp::{CollisionWorld, Soup, SoupList};
use glam::{Mat4, Vec2, Vec3};
use renderer::{
    scene::{MeshData, Scene, Vertex},
    Renderer,
};
use std::{
    collections::{BTreeMap, HashMap, HashSet},
    path::Path,
};

struct Piece {
    name: String,
    kind: String,
    length: f32,
    usable_width: f32,
    placement_width_reference: f32,
    full_width: f32,
    surface_limit: f32,
    min_y: f32,
    max_y: f32,
    seam_before: f32,
    seam_after: f32,
    meshes: Vec<MeshData>,
    materials: Vec<NativeMaterial>,
    soups: Vec<Soup>,
}
struct Batch {
    surface_samples: Vec<Vec3>,
    mesh: MeshData,
    piece: usize,
    material: usize,
}
include!("lane_masks.rs");
include!("connector_blends.rs");
fn generated_clipping_sliver(tri: [[f32; 3]; 3], original: &[[f32; 3]]) -> bool {
    // Preserve intact source faces, including thin authored rails. The tolerance
    // applies only to fragments with a new clipping intersection vertex.
    if tri.iter().all(|p| original.contains(p)) {
        return false;
    }
    let a = Vec3::from(tri[0]);
    let b = Vec3::from(tri[1]);
    let c = Vec3::from(tri[2]);
    let edge = (b - a)
        .length_squared()
        .max((c - a).length_squared())
        .max((c - b).length_squared());
    (b - a).cross(c - a).length_squared() < edge * 0.002_f32.powi(2)
}
fn emit_corridor_collision(soups: &mut Vec<Soup>, tri: [[f32; 3]; 3], props: u32, tail: [u8; 4]) {
    soup_emit(soups, tri, props, tail);
}
fn is_ghost_surface_delta(delta: f32) -> bool {
    delta > 0.08 && delta < 0.8
}
fn candidate_order_for_support(candidates: &HashSet<usize>) -> Vec<usize> {
    let mut order = candidates.iter().copied().collect::<Vec<_>>();
    order.sort_unstable();
    order
}
struct Cut {
    boundary: Vec<Vec2>,
    lo: Vec3,
    hi: Vec3,
    edge: usize,
    station: f32,
}
#[derive(Clone)]
struct Strip {
    edge: usize,
    piece: usize,
    start: f32,
    end: f32,
    scale: f32,
}
struct RoadProbe {
    position: Vec3,
    edge: usize,
    kind: String,
    station: f32,
    seam: u8,
}
pub(crate) struct RetailCorridors {
    road_probes: Vec<RoadProbe>,
    pieces: Vec<Piece>,
    cells: HashMap<[i32; 2], Vec<Batch>>,
    textures: Vec<(u64, bp_world::DecodedTexture)>,
    collision: Vec<SoupList>,
    textures_uploaded: bool,
    pub(crate) texture_bytes: usize,
}
#[derive(Clone)]
struct Guide {
    points: Vec<Vec3>,
    stations: Vec<f32>,
    sides: Vec<Vec3>,
}
impl Guide {
    fn new(points: &[[f32; 3]], frames: Option<&[[f32; 3]]>) -> Self {
        let points: Vec<_> = points.iter().copied().map(Vec3::from).collect();
        let mut stations = vec![0.];
        for w in points.windows(2) {
            stations.push(
                stations.last().unwrap() + Vec2::new(w[1].x - w[0].x, w[1].z - w[0].z).length(),
            );
        }
        let mut sides = Vec::new();
        for i in 0..points.len() {
            let dir = |a: Vec3, b: Vec3| {
                let d = b - a;
                Vec3::new(d.x, 0., d.z).normalize_or_zero()
            };
            let prev = dir(points[i.saturating_sub(1)], points[i]);
            let next = dir(points[i], points[(i + 1).min(points.len() - 1)]);
            let d = (prev + next).normalize_or_zero();
            let d = if d.length_squared() > 0.1 {
                d
            } else if prev.length_squared() > 0.1 {
                prev
            } else {
                next
            };
            sides.push(frames.map_or(Vec3::new(d.z, 0., -d.x), |f| Vec3::from(f[i])));
        }
        Self {
            points,
            stations,
            sides,
        }
    }
    fn sample(&self, station: f32) -> (Vec3, Vec3) {
        let i = self
            .stations
            .partition_point(|s| *s < station)
            .clamp(1, self.points.len() - 1);
        let t = ((station - self.stations[i - 1])
            / (self.stations[i] - self.stations[i - 1]).max(0.001))
        .clamp(0., 1.);
        (
            self.points[i - 1].lerp(self.points[i], t),
            self.sides[i - 1].lerp(self.sides[i], t),
        )
    }
    // Exact derivative of the piecewise-linear guide mapping, including width,
    // longitudinal compression and the change in bank across the carriageway.
    fn frame(&self, p: Vec3, strip: &Strip, length: f32) -> glam::Mat3 {
        let station = strip.start + (p.z / length + 0.5) * (strip.end - strip.start);
        let i = self
            .stations
            .partition_point(|s| *s < station)
            .clamp(1, self.points.len() - 1);
        let ds = (self.stations[i] - self.stations[i - 1]).max(0.001);
        let (_, side) = self.sample(station);
        let forward = ((self.points[i] - self.points[i - 1])
            + (self.sides[i] - self.sides[i - 1]) * (p.x * strip.scale))
            / ds;
        glam::Mat3::from_cols(
            side * strip.scale,
            Vec3::Y,
            forward * ((strip.end - strip.start) / length),
        )
    }
    fn place(&self, p: Vec3, strip: &Strip, length: f32) -> Vec3 {
        let s = strip.start + (p.z / length + 0.5) * (strip.end - strip.start);
        let (centre, side) = self.sample(s);
        centre + side * (p.x * strip.scale) + Vec3::Y * p.y
    }
}
fn empty_like(mesh: &MeshData) -> MeshData {
    let mut m = mesh.clone();
    m.vertices.clear();
    m.indices.clear();
    m
}
fn surface_normal(mut frame: glam::Mat3, normal: Vec3) -> Vec3 {
    if frame.determinant().abs() < 1e-8 {
        frame.y_axis = Vec3::Y * 0.0001;
    }
    (frame.inverse().transpose() * normal).normalize_or_zero()
}
fn rectangle(half_width: f32, half_length: f32) -> Vec<Vec2> {
    vec![
        Vec2::new(-half_width, -half_length),
        Vec2::new(half_width, -half_length),
        Vec2::new(half_width, half_length),
        Vec2::new(-half_width, half_length),
    ]
}
fn tessellate(poly: Vec<Vertex>, half: f32) -> Vec<Vec<Vertex>> {
    let mut out = Vec::new();
    let mut z = -half;
    // Equal source station cuts in both render and collision limit deformation interpolation error.
    while z < half - 0.001 {
        let a = clip(&poly, |p| p.z as f64 - z as f64, true);
        let b = clip(&a, |p| (z + 4.).min(half) as f64 - p.z as f64, true);
        if b.len() > 2 {
            out.push(b);
        }
        z += 4.;
    }
    out
}
fn fit_seam(p: Vec3, half: f32, half_width: f32, low_surface_limit: f32) -> Vec3 {
    let mut q = p;
    // Retain source curbs/rails; only low road surface residuals meet the exact guide at a tile end.
    if p.y.abs() < low_surface_limit {
        let t = ((half - p.z.abs()) / 8.).clamp(0., 1.);
        let lateral = ((half_width - p.x.abs()) / 8.).clamp(0., 1.);
        q.y *= t * t * (3. - 2. * t) * lateral * lateral * (3. - 2. * lateral);
    }
    q
}
// Exact UV/colour/skin keys and direction values preserve attribute seams
// and tangent discontinuities. Only identical vertices in one material batch share indices.
fn vertex_key(v: &Vertex) -> [u32; 16] {
    let mut key = [0; 16];
    for (i, f) in v
        .pos
        .iter()
        .chain(&v.nrm)
        .chain(&v.uv)
        .chain(&v.uv1)
        .chain(&v.tan)
        .enumerate()
    {
        // Signed zero carries no direction in a normal or tangent. Preserve
        // the first vertex verbatim, and retain exact UV/color/skin keys.
        key[i] = if ((3..6).contains(&i) || (10..13).contains(&i)) && *f == 0. {
            0
        } else {
            f.to_bits()
        };
    }
    key[13] = u32::from_le_bytes(v.color);
    key[14] = u32::from_le_bytes(v.bone);
    key[15] = u32::from_le_bytes(v.bone_w);
    key
}
pub(crate) fn reindex(mesh: &mut MeshData) -> usize {
    let old = std::mem::take(&mut mesh.vertices);
    let mut unique = HashMap::new();
    for i in &mut mesh.indices {
        let v = old[*i as usize];
        *i = *unique.entry(vertex_key(&v)).or_insert_with(|| {
            let id = mesh.vertices.len() as u32;
            mesh.vertices.push(v);
            id
        });
    }
    old.len() - mesh.vertices.len()
}
fn seam_residual(mesh: &MeshData, half: f32, usable_width: f32) -> f32 {
    mesh.vertices
        .iter()
        .filter(|v| {
            (v.pos[2].abs() - half).abs() < 0.002
                && v.pos[0].abs() < usable_width * 0.4
                && v.nrm[1].abs() > 0.8
                && v.pos[1].abs() < 0.12
        })
        .map(|v| v.pos[1].abs())
        .fold(0., f32::max)
}
fn load_piece(
    inst: &Install,
    loader: &mut ModelLoader<'_>,
    r: &serde_json::Value,
) -> Result<Piece> {
    let array3 = |v: &serde_json::Value| -> Result<Vec3> {
        let a = v.as_array().context("native vector")?;
        Ok(Vec3::new(
            a[0].as_f64().context("x")? as f32,
            a[1].as_f64().context("y")? as f32,
            a[2].as_f64().context("z")? as f32,
        ))
    };
    let source = array3(&r["source_centre"])?;
    let forward = array3(&r["source_forward"])?.normalize();
    let across = Vec3::new(forward.z, 0., -forward.x);
    let samples = r["source_strip_24m_collision_samples"]
        .as_array()
        .context("source deck samples")?;
    let ends: Vec<_> = samples
        .iter()
        .filter(|p| p["lateral_m"].as_f64() == Some(0.))
        .collect();
    let first = ends.first().context("source first deck")?;
    let last = ends.last().context("source last deck")?;
    let slope = (last["point"][1].as_f64().unwrap() - first["point"][1].as_f64().unwrap())
        / (last["station_m"].as_f64().unwrap() - first["station_m"].as_f64().unwrap());
    let canonical = |world: Vec3| {
        let d = world - source;
        let z = d.dot(forward);
        Vec3::new(d.dot(across), d.y - z * slope as f32, z)
    };
    let length = r["strip_length_m"].as_f64().context("source length")? as f32;
    let usable_width = r["usable_width_m"].as_f64().context("usable width")? as f32;
    // Calibrating the clear driving width must not silently change the set of
    // authored widths admitted by the established placement policy.
    let placement_width_reference = r["placement_width_reference_m"]
        .as_f64()
        .unwrap_or(usable_width as f64) as f32;
    anyhow::ensure!(
        placement_width_reference.is_finite() && placement_width_reference >= 3.,
        "invalid native placement width reference"
    );
    let full_width = r["full_width_m"].as_f64().context("full width")? as f32;
    let low = r["height_window_m"][0].as_f64().context("height low")? as f32;
    let high = r["height_window_m"][1].as_f64().context("height high")? as f32;
    let boundary = rectangle(full_width * 0.5, length * 0.5);
    let low_surface_limit = if r["kit_kind"].as_str() == Some("bridge") {
        0.65
    } else {
        0.12
    };
    let crop = |poly: Vec<Vertex>| {
        let p = clip(&poly, |p| p.y as f64 - low as f64, true);
        let p = clip(&p, |p| high as f64 - p.y as f64, true);
        inside(p, &boundary)
    };
    let mut seam_before = 0_f32;
    let mut seam_after = 0_f32;
    let mut meshes = Vec::new();
    let mut materials = Vec::new();
    for record in r["source_instances"]
        .as_array()
        .context("source instances")?
    {
        let name = Path::new(record["bundle"].as_str().context("bundle")?)
            .file_name()
            .context("bundle name")?
            .to_string_lossy();
        let file = inst.file_index(&name).context("source bundle missing")?;
        let id = u64::from_str_radix(
            record["model"]
                .as_str()
                .context("model")?
                .trim_start_matches("0x"),
            16,
        )?;
        let values: Vec<f32> = record["matrix"]
            .as_array()
            .context("matrix")?
            .iter()
            .map(|v| v.as_f64().unwrap() as f32)
            .collect();
        let matrix = Mat4::from_cols_array(values.as_slice().try_into().context("matrix size")?);
        let normal_matrix = matrix.inverse().transpose();
        let prepared = loader.load(id, file, 0).context("native source model")?;
        let selected: HashSet<_> = record["meshes"]
            .as_array()
            .context("meshes")?
            .iter()
            .map(|m| m["mesh_index"].as_u64().unwrap() as usize)
            .collect();
        for (i, m) in prepared.meshes.into_iter().enumerate() {
            if !selected.contains(&i) {
                continue;
            }
            let mut raw = super::Streamer::to_mesh_data(&m, None);
            for v in &mut raw.vertices {
                v.pos = canonical(matrix.transform_point3(Vec3::from(v.pos))).to_array();
                let n = normal_matrix.transform_vector3(Vec3::from(v.nrm));
                v.nrm = Vec3::new(n.dot(across), n.y, n.dot(forward) + n.y * slope as f32)
                    .normalize_or_zero()
                    .to_array();
                let t = matrix.transform_vector3(Vec3::from(v.tan));
                v.tan = Vec3::new(
                    t.dot(across),
                    t.y - t.dot(forward) * slope as f32,
                    t.dot(forward),
                )
                .normalize_or_zero()
                .to_array();
            }
            let mut next = empty_like(&raw);
            for t in raw.indices.chunks_exact(3) {
                let p = crop(t.iter().map(|&i| raw.vertices[i as usize]).collect());
                for mut p in tessellate(p, length * 0.5) {
                    for v in &p {
                        if (v.pos[2].abs() - length * 0.5).abs() < 0.002
                            && v.pos[0].abs() < usable_width * 0.4
                            && v.nrm[1].abs() > 0.8
                            && v.pos[1].abs() < 0.12
                        {
                            seam_before = seam_before.max(v.pos[1].abs());
                        }
                    }
                    for v in &mut p {
                        // Map the source shading frame through the local seam easing.
                        let source = Vec3::from(v.pos);
                        if source.y.abs() < low_surface_limit {
                            let t = ((length * 0.5 - source.z.abs()) / 8.).clamp(0., 1.);
                            let lateral =
                                ((usable_width * 0.5 - source.x.abs()) / 8.).clamp(0., 1.);
                            let lateral_ease = lateral * lateral * (3. - 2. * lateral);
                            let longitudinal_ease = t * t * (3. - 2. * t);
                            let ease = longitudinal_ease * lateral_ease;
                            let dx = if lateral > 0. && lateral < 1. {
                                -source.x.signum()
                                    * 0.75
                                    * lateral
                                    * (1. - lateral)
                                    * longitudinal_ease
                            } else {
                                0.
                            };
                            let dz = if t > 0. && t < 1. {
                                -source.z.signum() * 0.75 * t * (1. - t) * lateral_ease
                            } else {
                                0.
                            };
                            let frame = glam::Mat3::from_cols(
                                Vec3::new(1., source.y * dx, 0.),
                                Vec3::Y * ease,
                                Vec3::new(0., source.y * dz, 1.),
                            );
                            let normal = Vec3::from(v.nrm);
                            v.nrm = surface_normal(frame, normal).to_array();
                            if Vec3::from(v.tan).length_squared() > 0.01 {
                                v.tan = (frame * Vec3::from(v.tan)).normalize_or_zero().to_array();
                            }
                        }
                        v.pos = fit_seam(
                            Vec3::from(v.pos),
                            length * 0.5,
                            usable_width * 0.5,
                            low_surface_limit,
                        )
                        .to_array();
                    }
                    emit(&mut next, &p);
                }
            }
            if !next.indices.is_empty() {
                seam_after = seam_after.max(seam_residual(&next, length * 0.5, usable_width));
                meshes.push(next);
                materials.push(NativeMaterial {
                    shader: m.shader,
                    constants: m.constants,
                    slots: m.slots.to_vec(),
                });
            }
        }
    }
    let file = inst
        .file_index("WORLDCOL.BIN")
        .context("source collision file")?;
    let mut soups = Vec::new();
    for record in r["source_collision"]
        .as_array()
        .context("source collision")?
    {
        let id = u64::from_str_radix(
            record["resource"]
                .as_str()
                .context("collision id")?
                .trim_start_matches("0x"),
            16,
        )?;
        let list = collision_bp::parse_soup_list(&inst.load(id, Some(file))?.main)?;
        let selected: HashSet<_> = record["soups"]
            .as_array()
            .context("soups")?
            .iter()
            .map(|s| s["soup"].as_u64().unwrap() as usize)
            .collect();
        for (i, s) in list.soups.iter().enumerate() {
            if !selected.contains(&i) {
                continue;
            }
            for p in &s.polys {
                let mut tris = vec![[p.v[0], p.v[1], p.v[2]]];
                if let Some(d) = p.v3 {
                    tris.push([p.v[1], d, p.v[2]]);
                }
                for t in tris {
                    let poly = crop(
                        t.iter()
                            .map(|&i| {
                                bare(canonical(Vec3::from(s.vertices[i as usize])).to_array())
                            })
                            .collect(),
                    );
                    for poly in tessellate(poly, length * 0.5) {
                        for j in 1..poly.len().saturating_sub(1) {
                            let tri = [poly[0], poly[j], poly[j + 1]].map(|v| {
                                fit_seam(
                                    Vec3::from(v.pos),
                                    length * 0.5,
                                    usable_width * 0.5,
                                    low_surface_limit,
                                )
                                .to_array()
                            });
                            if (Vec3::from(tri[1]) - Vec3::from(tri[0]))
                                .cross(Vec3::from(tri[2]) - Vec3::from(tri[0]))
                                .length_squared()
                                > 1e-10
                            {
                                emit_corridor_collision(&mut soups, tri, p.props, p.tail);
                            }
                        }
                    }
                }
            }
        }
    }
    for s in &mut soups {
        (s.min, s.max) = bounds(&s.vertices);
    }
    anyhow::ensure!(
        !meshes.is_empty() && !soups.is_empty(),
        "empty native source piece"
    );
    Ok(Piece {
        name: r["name"].as_str().unwrap_or("native").into(),
        kind: r["kit_kind"].as_str().context("kit kind")?.into(),
        length,
        usable_width,
        placement_width_reference,
        full_width,
        surface_limit: low_surface_limit,
        min_y: meshes
            .iter()
            .flat_map(|m| m.vertices.iter().map(|v| v.pos[1]))
            .chain(soups.iter().flat_map(|s| s.vertices.iter().map(|v| v[1])))
            .fold(f32::INFINITY, f32::min),
        max_y: meshes
            .iter()
            .flat_map(|m| m.vertices.iter().map(|v| v.pos[1]))
            .chain(soups.iter().flat_map(|s| s.vertices.iter().map(|v| v[1])))
            .fold(f32::NEG_INFINITY, f32::max),
        seam_before,
        seam_after,
        meshes,
        materials,
        soups,
    })
}

impl RetailCorridors {
    pub(crate) fn load(
        inst: &Install,
        world: &mut CompiledWorld,
        path: &Path,
        cell_size: f32,
        junctions: &[Vec3],
    ) -> Result<Option<Self>> {
        if !path.exists() {
            return Ok(None);
        }
        let descriptor: serde_json::Value = serde_json::from_slice(&std::fs::read(path)?)?;
        let mut loader = ModelLoader::new(inst);
        let mut pieces = Vec::new();
        for r in descriptor["pieces"]
            .as_array()
            .context("native corridor pieces")?
        {
            pieces.push(load_piece(inst, &mut loader, r)?);
        }
        let needed: HashSet<u64> = pieces
            .iter()
            .flat_map(|p| {
                p.materials
                    .iter()
                    .flat_map(|m| m.slots.iter().flatten().copied())
            })
            .collect();
        let textures: Vec<(u64, bp_world::DecodedTexture)> = loader
            .take_new_textures()
            .into_iter()
            .filter(|(k, _)| needed.contains(k))
            .collect();
        let frames = bp_world::authored::roads::road_side_frames(&world.network);
        let guides: Vec<_> = world
            .network
            .edges
            .iter()
            .enumerate()
            .map(|(i, e)| Guide::new(&e.polyline_m, Some(&frames[i])))
            .collect();
        let baseline = world.collision_world();
        let lane_masks = LaneMasks::new(&world.network, &guides);
        let retained: HashSet<usize> = descriptor["retain_authored_edges"]
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(|v| v.as_u64().map(|v| v as usize))
            .collect();
        let reservations = descriptor["authored_connector_reservations"].as_array();
        let mut rejected = 0usize;
        let mut strips = Vec::new();
        let mut coverage = BTreeMap::<String, f64>::new();
        let mut placement_report = Vec::new();
        for (edge, e) in world.network.edges.iter().enumerate() {
            if retained.contains(&edge)
                || e.shortcut
                || e.surface_type == "dirt"
                || matches!(e.structure.as_str(), "tunnel" | "garage")
            {
                continue;
            }
            let kind = match e.structure.as_str() {
                "bridge" => "bridge",
                "viaduct" => "flyover",
                "ramp" => "ramp",
                _ => {
                    if e.road_type == "highway" {
                        "flyover"
                    } else if matches!(e.road_type.as_str(), "local" | "secondary" | "arterial") {
                        "straight"
                    } else {
                        continue;
                    }
                }
            };
            let piece = pieces
                .iter()
                .position(|p| p.kind == kind)
                .with_context(|| format!("missing native {kind} piece"))?;
            let p = &pieces[piece];
            // Same-kind variants (other windows of the same native road) break up the 24 m repeat.
            // They share the first variant's dimensions; the choice is a stable hash of edge and tile.
            let variants: Vec<usize> = (0..pieces.len())
                .filter(|&i| pieces[i].kind == kind)
                .collect();
            let variant = |n: usize| -> usize {
                let mut h = (edge as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15)
                    ^ (n as u64).wrapping_mul(0xC2B2_AE3D_27D4_EB4F);
                h ^= h >> 31;
                h = h.wrapping_mul(0xBF58_476D_1CE4_E5B9);
                h ^= h >> 29;
                variants[(h % variants.len() as u64) as usize]
            };
            let scale = e.width_m / p.usable_width;
            if !(0.5..=1.55).contains(&(e.width_m / p.placement_width_reference)) {
                continue;
            }
            let guide = &guides[edge];
            let total = *guide.stations.last().unwrap();
            let reserve = |id: usize| {
                let node = &world.network.nodes[id];
                let mut r = if node.edges.len() >= 3 {
                    node.edges
                        .iter()
                        .map(|&i| world.network.edges[i].width_m)
                        .fold(e.width_m, f32::max)
                        * 0.65
                        + 10.
                } else {
                    6.
                };
                if junctions
                    .iter()
                    .any(|p| p.distance(Vec3::from(node.position_m)) < 0.1)
                {
                    r = r.max(29.);
                }
                r
            };
            let start = reserve(e.from_node);
            let end = total - reserve(e.to_node);
            if end - start < 12. {
                continue;
            }
            let count = ((end - start) / p.length).ceil() as usize;
            let length = (end - start) / count as f32;
            for n in 0..count {
                let piece = variant(n);
                let a = start + n as f32 * length;
                let b = a + length;
                // Sharp turns or severe profile changes retain the authored connector.
                let (pa, sa) = guide.sample(a);
                let (pb, sb) = guide.sample(b);
                if sa.normalize_or_zero().dot(sb.normalize_or_zero()) < 0.93 {
                    continue;
                }
                let (mid, _) = guide.sample((a + b) * 0.5);
                // Do not overwrite an apron/profile transition whose physical deck differs
                // from this edge's guide. It remains an authored connector.
                let mut fits = true;
                if let Some(reservations) = reservations {
                    for r in reservations {
                        let position = &r["position_m"];
                        let q = Vec3::new(
                            position[0].as_f64().context("connector x")? as f32,
                            position[1].as_f64().context("connector y")? as f32,
                            position[2].as_f64().context("connector z")? as f32,
                        );
                        let radius = r["radius_m"].as_f64().context("connector radius")? as f32;
                        let d = Vec2::new(pb.x - pa.x, pb.z - pa.z);
                        let t = ((Vec2::new(q.x - pa.x, q.z - pa.z).dot(d))
                            / d.length_squared().max(0.001))
                        .clamp(0., 1.);
                        let point = pa.lerp(pb, t);
                        let bank_reach = p.full_width * scale * 0.5 * sa.y.abs().max(sb.y.abs());
                        // Source rails and retained upper/lower fragments can reach a
                        // neighboring deck even when their guide centres do not.
                        if q.y >= point.y + p.min_y - bank_reach - 0.5
                            && q.y <= point.y + p.max_y + bank_reach + 0.5
                            && Vec2::new(point.x - q.x, point.z - q.z).length()
                                < radius + p.full_width * scale * 0.5
                        {
                            fits = false;
                            break;
                        }
                    }
                }
                for station in [a - 0.1, a + 0.1, (a + b) * 0.5, b - 0.1, b + 0.1] {
                    for lateral in [-0.45, -0.25, 0., 0.25, 0.45] {
                        let (centre, side) = guide.sample(station);
                        let q = centre + side * (e.width_m * lateral);
                        if baseline
                            .raycast((q + Vec3::Y * 0.8).to_array(), [0., -1., 0.], 1.6)
                            .is_none_or(|h| (0.8 - h.t).abs() > 0.025)
                        {
                            fits = false;
                        }
                    }
                }
                // A tile can have compatible ends yet cross a crest or changing bank
                // between them. Check the actual source triangulation's deformation
                // against the continuous guide before replacing its authored connector.
                if fits {
                    let candidate = Strip {
                        edge,
                        piece,
                        start: a,
                        end: b,
                        scale,
                    };
                    'surface: for mesh in &p.meshes {
                        if mesh.cutout {
                            continue;
                        }
                        for tri in mesh.indices.chunks_exact(3) {
                            let vertices = [
                                mesh.vertices[tri[0] as usize],
                                mesh.vertices[tri[1] as usize],
                                mesh.vertices[tri[2] as usize],
                            ];
                            let source = vertices.map(|v| Vec3::from(v.pos));
                            let centre = source.iter().copied().sum::<Vec3>() / 3.;
                            let normal = vertices
                                .iter()
                                .map(|v| Vec3::from(v.nrm))
                                .sum::<Vec3>()
                                .normalize_or_zero();
                            if centre.y.abs() >= p.surface_limit
                                || centre.x.abs() > p.usable_width * 0.45
                                || normal.y < 0.8
                            {
                                continue;
                            }
                            let mapped = source.map(|v| guide.place(v, &candidate, p.length));
                            for weights in [
                                [1. / 3.; 3],
                                [0.5, 0.25, 0.25],
                                [0.25, 0.5, 0.25],
                                [0.25, 0.25, 0.5],
                            ] {
                                let source_point =
                                    (0..3).map(|i| source[i] * weights[i]).sum::<Vec3>();
                                let triangle_point =
                                    (0..3).map(|i| mapped[i] * weights[i]).sum::<Vec3>();
                                let desired = guide.place(source_point, &candidate, p.length);
                                if (triangle_point.y - desired.y).abs() > 0.025 {
                                    fits = false;
                                    break 'surface;
                                }
                            }
                        }
                    }
                }
                // Source render and collision have different triangulations.
                // Both must approximate the same curved guide before a tile can
                // replace the authored connector.
                if fits {
                    let candidate = Strip {
                        edge,
                        piece,
                        start: a,
                        end: b,
                        scale,
                    };
                    'collision: for soup in &p.soups {
                        for poly in &soup.polys {
                            let source = poly.v.map(|i| Vec3::from(soup.vertices[i as usize]));
                            let centre = source.iter().copied().sum::<Vec3>() / 3.;
                            let normal = (source[1] - source[0])
                                .cross(source[2] - source[0])
                                .normalize_or_zero();
                            if centre.y.abs() >= p.surface_limit
                                || centre.x.abs() > p.usable_width * 0.45
                                || normal.y.abs() < 0.8
                            {
                                continue;
                            }
                            let mapped = source.map(|v| guide.place(v, &candidate, p.length));
                            for weights in [
                                [1. / 3.; 3],
                                [0.5, 0.25, 0.25],
                                [0.25, 0.5, 0.25],
                                [0.25, 0.25, 0.5],
                            ] {
                                let source_point =
                                    (0..3).map(|i| source[i] * weights[i]).sum::<Vec3>();
                                let triangle_point =
                                    (0..3).map(|i| mapped[i] * weights[i]).sum::<Vec3>();
                                if (triangle_point.y
                                    - guide.place(source_point, &candidate, p.length).y)
                                    .abs()
                                    > 0.025
                                {
                                    fits = false;
                                    break 'collision;
                                }
                            }
                        }
                    }
                }
                if fits {
                    let candidate = Strip {
                        edge,
                        piece,
                        start: a,
                        end: b,
                        scale,
                    };
                    'envelope: for soup in &p.soups {
                        for triangle in &soup.polys {
                            let source =
                                triangle.v.map(|id| Vec3::from(soup.vertices[id as usize]));
                            if e.structure == "surface"
                                && e.road_type == "highway"
                                && source.iter().all(|p| p.y < -0.35)
                            {
                                continue;
                            }
                            let mapped = source.map(|v| guide.place(v, &candidate, p.length));
                            if !lane_masks.obstructs(mapped, edge) {
                                continue;
                            }
                            let centre = source.iter().copied().sum::<Vec3>() / 3.;
                            let normal = (source[1] - source[0])
                                .cross(source[2] - source[0])
                                .normalize_or_zero();
                            let roadside = centre.y.abs() >= p.surface_limit
                                || centre.y > 0.08
                                || normal.y.abs() < 0.8;
                            let polygons = if roadside {
                                lane_masks
                                    .trim(mapped.map(|v| bare(v.to_array())).to_vec(), Some(edge))
                            } else {
                                vec![mapped.map(|v| bare(v.to_array())).to_vec()]
                            };
                            for polygon in polygons {
                                for j in 1..polygon.len().saturating_sub(1) {
                                    if lane_masks.obstructs(
                                        [polygon[0], polygon[j], polygon[j + 1]]
                                            .map(|v| Vec3::from(v.pos)),
                                        edge,
                                    ) {
                                        fits = false;
                                        break 'envelope;
                                    }
                                }
                            }
                        }
                    }
                }
                if !fits {
                    rejected += 1;
                    continue;
                }
                strips.push(Strip {
                    edge,
                    piece,
                    start: a,
                    end: b,
                    scale,
                });
                *coverage.entry(kind.into()).or_default() += length as f64;
                if n == count / 2 {
                    placement_report.push(serde_json::json!({"edge":edge,"road":e.road_id,"kind":kind,"point":mid.to_array(),"native_width_scale":scale,"source_name":p.name}));
                }
            }
        }
        let connector_blends = ConnectorBlends::new(&descriptor);
        let collision_corrections = descriptor["collision_surface_ownership"].as_array();
        let mut cell_batches = BTreeMap::<([i32; 2], usize, usize), MeshData>::new();
        let mut cell_soups = BTreeMap::<[i32; 2], Vec<Soup>>::new();
        let mut cell_bounds = HashMap::<[i32; 2], (Vec3, Vec3)>::new();
        let mut cut_bins = HashMap::<(i32, i32), Vec<usize>>::new();
        let mut cuts = Vec::<Cut>::new();
        let mut road_samples = HashMap::<([i32; 2], usize, usize), Vec<Vec3>>::new();
        let mut road_probes = Vec::new();
        let mut render_triangles = 0usize;

        let capture = super::world_editor::capturing();
        if capture {
            for (i, p) in pieces.iter().enumerate() {
                let meshes = p
                    .meshes
                    .iter()
                    .enumerate()
                    .map(|(j, m)| (m, Some(&p.materials[j])))
                    .collect::<Vec<_>>();
                let ports = vec![
                    serde_json::json!({"position":[0.,0.,-p.length*0.5],"forward":[0.,0.,-1.],"side":[1.,0.,0.],"width":p.usable_width,"lanes":0}),
                    serde_json::json!({"position":[0.,0.,p.length*0.5],"forward":[0.,0.,1.],"side":[1.,0.,0.],"width":p.usable_width,"lanes":0}),
                ];
                super::world_editor::capture(
                    &format!("source-corridor-{i}"),
                    &meshes,
                    &p.soups,
                    Vec3::ZERO,
                    serde_json::json!({"category":"Roads","source":p.name,"road_type":p.kind,"length":p.length,"width":p.usable_width,"lane_count":0,"ports":ports,"profile":true,"mirror_valid":false,"district":"library"}),
                    true,
                )?;
            }
            for (key, t) in &textures {
                super::world_editor::capture_texture(*key, t.width, t.height, &t.rgba)?;
            }
        }
        for (strip_id, s) in strips.iter().enumerate() {
            let mut captured_meshes = if capture {
                pieces[s.piece]
                    .meshes
                    .iter()
                    .map(empty_like)
                    .collect::<Vec<_>>()
            } else {
                vec![]
            };
            let mut captured_soups = Vec::new();
            let p = &pieces[s.piece];
            let guide = &guides[s.edge];
            let e = &world.network.edges[s.edge];
            let ground_highway = e.structure == "surface" && e.road_type == "highway";
            for lateral in [-0.45, -0.25, 0., 0.25, 0.45] {
                for (station, seam) in [
                    (s.start - 0.1, 1),
                    (s.start + 0.1, 2),
                    ((s.start + s.end) * 0.5, 0),
                    (s.end - 0.1, 3),
                    (s.end + 0.1, 4),
                ] {
                    let (centre, side) = guide.sample(station);
                    road_probes.push(RoadProbe {
                        position: centre + side * (e.width_m * lateral),
                        edge: s.edge,
                        kind: p.kind.clone(),
                        station,
                        seam,
                    });
                }
            }
            // Keep the existing outer road/shoulder support where source collision
            // represents only the verified carriageway; native curbs/rails sit above it.
            let half = e.width_m * 0.45;
            for j in 0..6 {
                let a = s.start + (s.end - s.start) * j as f32 / 6.;
                let b = s.start + (s.end - s.start) * (j + 1) as f32 / 6.;
                let (pa, sa) = guide.sample(a);
                let (pb, sb) = guide.sample(b);
                let corners = [
                    pa - sa * half,
                    pa + sa * half,
                    pb + sb * half,
                    pb - sb * half,
                ];
                let mut boundary = corners
                    .iter()
                    .map(|p| Vec2::new(p.x, p.z))
                    .collect::<Vec<_>>();
                if (0..4)
                    .map(|i| boundary[i].perp_dot(boundary[(i + 1) % 4]))
                    .sum::<f32>()
                    < 0.
                {
                    boundary.reverse();
                }
                let lo = corners
                    .iter()
                    .copied()
                    .fold(Vec3::splat(f32::INFINITY), Vec3::min);
                let hi = corners
                    .iter()
                    .copied()
                    .fold(Vec3::splat(f32::NEG_INFINITY), Vec3::max);
                let id = cuts.len();
                cuts.push(Cut {
                    boundary,
                    lo,
                    hi,
                    edge: s.edge,
                    station: (a + b) * 0.5,
                });
                for x in (lo.x / 64.).floor() as i32..=(hi.x / 64.).floor() as i32 {
                    for z in (lo.z / 64.).floor() as i32..=(hi.z / 64.).floor() as i32 {
                        cut_bins.entry((x, z)).or_default().push(id);
                    }
                }
            }
            for (mi, m) in p.meshes.iter().enumerate() {
                for t in m.indices.chunks_exact(3) {
                    let mut tri = t
                        .iter()
                        .map(|&i| m.vertices[i as usize])
                        .collect::<Vec<_>>();
                    if ground_highway && tri.iter().all(|v| v.pos[1] < -0.35) {
                        continue;
                    }
                    let source_centre = tri.iter().map(|v| Vec3::from(v.pos)).sum::<Vec3>() / 3.;
                    let source_normal = tri.iter().map(|v| Vec3::from(v.nrm)).sum::<Vec3>() / 3.;
                    let is_road_surface = !m.cutout
                        && source_centre.y.abs() < p.surface_limit
                        && source_centre.x.abs() < p.usable_width * 0.4
                        && source_normal.normalize_or_zero().y > 0.8;
                    for v in &mut tri {
                        let original = Vec3::from(v.pos);
                        let frame = guide.frame(original, s, p.length);
                        let n = Vec3::from(v.nrm);
                        v.nrm = surface_normal(frame, n).to_array();
                        v.tan = (frame * Vec3::from(v.tan)).normalize_or_zero().to_array();
                        v.pos = guide.place(original, s, p.length).to_array();
                    }
                    let centre = tri.iter().map(|v| Vec3::from(v.pos)).sum::<Vec3>() / 3.;
                    let key = [
                        (centre.x / cell_size).floor() as i32,
                        (centre.z / cell_size).floor() as i32,
                    ];
                    let batch = cell_batches
                        .entry((key, s.piece, mi))
                        .or_insert_with(|| empty_like(m));
                    let face = (Vec3::from(m.vertices[t[1] as usize].pos)
                        - Vec3::from(m.vertices[t[0] as usize].pos))
                    .cross(
                        Vec3::from(m.vertices[t[2] as usize].pos)
                            - Vec3::from(m.vertices[t[0] as usize].pos),
                    )
                    .normalize_or_zero();
                    let roadside = source_centre.y.abs() >= p.surface_limit
                        || source_centre.y > 0.08
                        || face.y.abs() < 0.8;
                    let polys = if roadside {
                        lane_masks.trim(tri.clone(), Some(s.edge))
                    } else {
                        vec![tri.clone()]
                    };
                    for poly in polys {
                        for j in 1..poly.len().saturating_sub(1) {
                            let points = [poly[0].pos, poly[j].pos, poly[j + 1].pos];
                            if generated_clipping_sliver(
                                points,
                                &[tri[0].pos, tri[1].pos, tri[2].pos],
                            ) {
                                continue;
                            }
                            emit(batch, &[poly[0], poly[j], poly[j + 1]]);
                            if is_road_surface && render_triangles % 31 == 0 {
                                let sample =
                                    points.map(Vec3::from).iter().copied().sum::<Vec3>() / 3.;
                                road_samples
                                    .entry((key, s.piece, mi))
                                    .or_default()
                                    .push(sample);
                            }
                            if capture {
                                emit(&mut captured_meshes[mi], &[poly[0], poly[j], poly[j + 1]]);
                            }
                        }
                    }
                    render_triangles += 1;
                    let b = cell_bounds
                        .entry(key)
                        .or_insert((Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY)));
                    for v in &tri {
                        b.0 = b.0.min(Vec3::from(v.pos));
                        b.1 = b.1.max(Vec3::from(v.pos));
                    }
                }
            }
            for soup in &p.soups {
                for poly in &soup.polys {
                    let source = poly.v.map(|i| soup.vertices[i as usize]);
                    if ground_highway && source.iter().all(|v| v[1] < -0.35) {
                        continue;
                    }
                    let tri = source.map(|v| guide.place(Vec3::from(v), s, p.length).to_array());
                    let c = tri.iter().copied().map(Vec3::from).sum::<Vec3>() / 3.;
                    let key = [
                        (c.x / cell_size).floor() as i32,
                        (c.z / cell_size).floor() as i32,
                    ];
                    let source_centre = source.iter().copied().map(Vec3::from).sum::<Vec3>() / 3.;
                    let source_normal = (Vec3::from(source[1]) - Vec3::from(source[0]))
                        .cross(Vec3::from(source[2]) - Vec3::from(source[0]))
                        .normalize_or_zero();
                    let roadside = source_centre.y.abs() >= p.surface_limit
                        || source_centre.y > 0.08
                        || source_normal.y.abs() < 0.8;
                    let polys = if roadside {
                        lane_masks.trim(tri.map(bare).to_vec(), Some(s.edge))
                    } else {
                        vec![tri.map(bare).to_vec()]
                    };
                    for polygon in polys {
                        for j in 1..polygon.len().saturating_sub(1) {
                            if generated_clipping_sliver(
                                [polygon[0].pos, polygon[j].pos, polygon[j + 1].pos],
                                &tri,
                            ) {
                                continue;
                            }
                            if capture {
                                soup_emit(
                                    &mut captured_soups,
                                    [polygon[0].pos, polygon[j].pos, polygon[j + 1].pos],
                                    poly.props,
                                    poly.tail,
                                );
                            }
                            emit_corridor_collision(
                                cell_soups.entry(key).or_default(),
                                [polygon[0].pos, polygon[j].pos, polygon[j + 1].pos],
                                poly.props,
                                poly.tail,
                            );
                        }
                    }
                }
            }
            if capture {
                for m in &mut captured_meshes {
                    reindex(m);
                }
                let anchor = guide.sample((s.start + s.end) * 0.5).0;
                let port = |station: f32, sign: f32| {
                    let (point, side) = guide.sample(station);
                    let d = (guide
                        .sample((station + 0.1).min(*guide.stations.last().unwrap()))
                        .0
                        - guide.sample((station - 0.1).max(0.)).0)
                        .normalize_or_zero();
                    serde_json::json!({"position":(point-anchor).to_array(),"forward":(d*sign).to_array(),"side":side.to_array(),"width":e.width_m,"lanes":e.lane_count})
                };
                let meshes = captured_meshes
                    .iter()
                    .enumerate()
                    .map(|(j, m)| (m, Some(&p.materials[j])))
                    .collect::<Vec<_>>();
                super::world_editor::capture(
                    &format!("road-{strip_id:05}"),
                    &meshes,
                    &captured_soups,
                    anchor,
                    serde_json::json!({"category":if e.structure=="bridge"||e.structure=="tunnel"{"Bridges and tunnels"}else if e.road_type=="highway"{"Highways"}else{"Roads"},"source":p.name,"edge":s.edge,"road":e.road_id,"district":e.district,"road_type":e.road_type,"structure":e.structure,"length":s.end-s.start,"width":e.width_m,"lane_count":e.lane_count,"bidirectional":e.bidirectional,"traffic_eligible":e.traffic_eligible,"shortcut":e.shortcut,"ports":[port(s.start,-1.),port(s.end,1.)],"mirror_valid":false}),
                    false,
                )?;
            }
        }
        let native_counts = if capture {
            cell_soups
                .iter()
                .map(|(key, soups)| (*key, soups.iter().map(|s| s.polys.len()).sum::<usize>()))
                .collect::<HashMap<_, _>>()
        } else {
            HashMap::new()
        };
        let native_collision_triangles = cell_soups
            .values()
            .flatten()
            .map(|s| s.polys.len())
            .sum::<usize>();
        // Cut authored road, shoulder and paint triangles once, using a 64m candidate index.
        // Terrain and other decks remain owned by their existing systems.
        for chunk in &mut world.chunks {
            for g in &mut chunk.meshes {
                let has_barrier = g.vertices.iter().any(|v| v.color == [183, 179, 158, 255]);
                if g.texture.is_none() && g.collidable && !has_barrier {
                    continue;
                }
                // Keep authored deck support, except measured ghost surfaces where an
                // overlapping native carriageway owns the visible driving surface.
                let retain_deck = g.texture.is_some() && g.collidable;
                let mut next = Geometry::new(g.props, g.collidable && !retain_deck);
                next.texture = g.texture;
                for t in g.indices.chunks_exact(3) {
                    // Structure batches can mix support piers and barrier ribbons.
                    // Classify each triangle, retaining the existing native ownership
                    // cuts for every triangle in the batch.
                    let barrier = t
                        .iter()
                        .all(|&i| g.vertices[i as usize].color == [183, 179, 158, 255]);
                    let poly = t
                        .iter()
                        .map(|&i| {
                            let mut v = generated(g.vertices[i as usize]);
                            if (g.texture.is_some() || !g.collidable) && !barrier {
                                v = connector_blends.apply(v, g.collidable, &guides);
                            }
                            v
                        })
                        .collect::<Vec<_>>();
                    let lo = poly
                        .iter()
                        .map(|v| Vec3::from(v.pos))
                        .fold(Vec3::splat(f32::INFINITY), Vec3::min);
                    let hi = poly
                        .iter()
                        .map(|v| Vec3::from(v.pos))
                        .fold(Vec3::splat(f32::NEG_INFINITY), Vec3::max);
                    let mut candidates = HashSet::new();
                    for x in (lo.x / 64.).floor() as i32..=(hi.x / 64.).floor() as i32 {
                        for z in (lo.z / 64.).floor() as i32..=(hi.z / 64.).floor() as i32 {
                            if let Some(ids) = cut_bins.get(&(x, z)) {
                                candidates.extend(ids.iter().copied());
                            }
                        }
                    }
                    let original_positions = poly.iter().map(|v| v.pos).collect::<Vec<_>>();
                    // Generated roadside barriers, like shoulders, must not occupy
                    // another usable carriageway. Native source geometry stays immutable.
                    let mut polygons = if g.texture == Some(0x48990bf6) || barrier {
                        lane_masks.trim(poly, None)
                    } else {
                        vec![poly]
                    };
                    if retain_deck {
                        let mut support = polygons.clone();
                        if let Some(corrections) = collision_corrections {
                            for r in corrections {
                                let q = Vec3::new(
                                    r["position_m"][0].as_f64().unwrap() as f32,
                                    r["position_m"][1].as_f64().unwrap() as f32,
                                    r["position_m"][2].as_f64().unwrap() as f32,
                                );
                                let radius = r["radius_m"].as_f64().unwrap() as f32;
                                if hi.x < q.x - radius
                                    || lo.x > q.x + radius
                                    || hi.z < q.z - radius
                                    || lo.z > q.z + radius
                                {
                                    continue;
                                }
                                let owner = r["edge"].as_u64().unwrap() as usize;
                                let guide = &guides[owner];
                                let support_delta_max =
                                    r["support_delta_max_m"].as_f64().unwrap_or(0.8) as f32;
                                let mut next_support = Vec::new();
                                for poly in support {
                                    // Only the measured near-road ghost band is removed.
                                    // A triangle can cross this band even when its centroid does not.
                                    let below = clip(
                                        &poly,
                                        |p| (p.y - guide_height(guide, p.x, p.z) - 0.08) as f64,
                                        false,
                                    );
                                    let above = clip(
                                        &poly,
                                        |p| {
                                            (p.y - guide_height(guide, p.x, p.z)
                                                - support_delta_max)
                                                as f64
                                        },
                                        true,
                                    );
                                    if below.len() >= 3 {
                                        next_support.push(below);
                                    }
                                    if above.len() >= 3 {
                                        next_support.push(above);
                                    }
                                    let band = clip(
                                        &poly,
                                        |p| (p.y - guide_height(guide, p.x, p.z) - 0.08) as f64,
                                        true,
                                    );
                                    let band = clip(
                                        &band,
                                        |p| {
                                            (p.y - guide_height(guide, p.x, p.z)
                                                - support_delta_max)
                                                as f64
                                        },
                                        false,
                                    );
                                    let mut ghost = if band.len() >= 3 {
                                        vec![band]
                                    } else {
                                        Vec::new()
                                    };
                                    for id in candidate_order_for_support(&candidates) {
                                        let cut = &cuts[id];
                                        if cut.edge != owner {
                                            continue;
                                        }
                                        ghost = ghost
                                            .into_iter()
                                            .flat_map(|p| outside(p, &cut.boundary))
                                            .collect();
                                    }
                                    next_support.extend(ghost);
                                }
                                support = next_support;
                            }
                        }
                        for p in support {
                            for j in 1..p.len().saturating_sub(1) {
                                if generated_clipping_sliver(
                                    [p[0].pos, p[j].pos, p[j + 1].pos],
                                    &original_positions,
                                ) {
                                    continue;
                                }
                                emit_corridor_collision(
                                    cell_soups.entry(chunk.key).or_default(),
                                    [p[0].pos, p[j].pos, p[j + 1].pos],
                                    g.props,
                                    [0; 4],
                                );
                            }
                        }
                    }
                    let mut candidate_order: Vec<_> = candidates.into_iter().collect();
                    candidate_order.sort_unstable();
                    for i in candidate_order {
                        let s = &cuts[i];
                        if hi.x < s.lo.x || lo.x > s.hi.x || hi.z < s.lo.z || lo.z > s.hi.z {
                            continue;
                        }
                        let (centre, _) = guides[s.edge].sample(s.station);
                        if lo.y > centre.y + 2.5 || hi.y < centre.y - 2.5 {
                            continue;
                        }
                        polygons = polygons
                            .into_iter()
                            .flat_map(|p| outside(p, &s.boundary))
                            .collect();
                        if polygons.is_empty() {
                            break;
                        }
                    }
                    for p in polygons {
                        for j in 1..p.len().saturating_sub(1) {
                            if generated_clipping_sliver(
                                [p[0].pos, p[j].pos, p[j + 1].pos],
                                &original_positions,
                            ) {
                                continue;
                            }
                            let n = next.vertices.len() as u32;
                            next.vertices.extend([
                                ungenerated(p[0]),
                                ungenerated(p[j]),
                                ungenerated(p[j + 1]),
                            ]);
                            next.indices.extend([n, n + 1, n + 2]);
                        }
                    }
                }
                *g = next;
            }
        }
        let mut cells = HashMap::<[i32; 2], Vec<Batch>>::new();
        let mut removed_vertices = 0usize;
        for ((key, piece, material), mut mesh) in cell_batches {
            removed_vertices += reindex(&mut mesh);
            cells.entry(key).or_default().push(Batch {
                surface_samples: road_samples
                    .remove(&(key, piece, material))
                    .unwrap_or_default(),
                mesh,
                piece,
                material,
            });
        }
        for (key, (lo, hi)) in cell_bounds {
            if let Some(c) = world.chunks.iter_mut().find(|c| c.key == key) {
                for i in 0..3 {
                    c.bounds_min[i] = c.bounds_min[i].min(lo[i]);
                    c.bounds_max[i] = c.bounds_max[i].max(hi[i]);
                }
            } else {
                let mut c = Chunk::new(key);
                c.bounds_min = lo.to_array();
                c.bounds_max = hi.to_array();
                world.chunks.push(c);
            }
        }
        if capture {
            for (key, soups) in &cell_soups {
                let mut skip = *native_counts.get(key).unwrap_or(&0);
                let mut support = Vec::new();
                for soup in soups {
                    let start = skip.min(soup.polys.len());
                    skip -= start;
                    if start < soup.polys.len() {
                        let mut s = soup.clone();
                        s.polys = s.polys[start..].to_vec();
                        support.push(s);
                    }
                }
                super::world_editor::capture(
                    &format!("support-{}-{}", key[0], key[1]),
                    &[],
                    &support,
                    Vec3::new(key[0] as f32 * cell_size, 0., key[1] as f32 * cell_size),
                    serde_json::json!({"category":"Collision","district":"world","source":"retained authored road support"}),
                    false,
                )?;
            }
        }
        let collision: Vec<SoupList> = cell_soups
            .into_iter()
            .map(|(_, mut soups)| {
                for s in &mut soups {
                    (s.min, s.max) = bounds(&s.vertices);
                }
                let min = soups
                    .iter()
                    .map(|s| Vec3::from(s.min))
                    .fold(Vec3::splat(f32::INFINITY), Vec3::min);
                let max = soups
                    .iter()
                    .map(|s| Vec3::from(s.max))
                    .fold(Vec3::splat(f32::NEG_INFINITY), Vec3::max);
                SoupList {
                    min: min.to_array(),
                    max: max.to_array(),
                    soups,
                }
            })
            .collect();
        let render_triangles = cells
            .values()
            .flatten()
            .map(|b| b.mesh.indices.len() / 3)
            .sum::<usize>();
        let corridor_and_support_collision_triangles = collision
            .iter()
            .flat_map(|l| &l.soups)
            .map(|s| s.polys.len())
            .sum::<usize>();
        let vertex_bytes = cells
            .values()
            .flatten()
            .map(|b| b.mesh.vertices.len() * std::mem::size_of::<Vertex>())
            .sum::<usize>();
        let index_bytes = cells
            .values()
            .flatten()
            .map(|b| b.mesh.indices.len() * 4)
            .sum::<usize>();
        let report = serde_json::json!({"native_vertex_bytes":vertex_bytes,"native_index_bytes":index_bytes,"revision":"04-collision-continuity","pieces":pieces.iter().map(|p|serde_json::json!({"name":p.name,"kind":p.kind,"render_triangles":p.meshes.iter().map(|m|m.indices.len()/3).sum::<usize>(),"collision_triangles":p.soups.iter().map(|s|s.polys.len()).sum::<usize>(),"usable_width_m":p.usable_width,"full_width_m":p.full_width,"source_seam_before_max_m":p.seam_before,"fitted_seam_max_m":p.seam_after})).collect::<Vec<_>>(),"deduplicated_vertices":removed_vertices,"saved_vertex_bytes":removed_vertices*std::mem::size_of::<Vertex>(),"module_placements":strips.len(),"retained_connector_candidates":rejected,"coverage_metres":coverage,"native_render_triangles":render_triangles,"native_collision_triangles":native_collision_triangles,"corridor_and_support_collision_triangles":corridor_and_support_collision_triangles,"native_cells":cells.len(),"examples":placement_report});
        std::fs::write(
            path.with_file_name("native-corridor-placements.json"),
            serde_json::to_vec_pretty(&report)?,
        )?;
        let anchors: Vec<_> = strips
            .iter()
            .enumerate()
            .map(|(id, s)| {
                let e = &world.network.edges[s.edge];
                let p = &pieces[s.piece];
                let g = &guides[s.edge];
                let anchor = |station| {
                    let (position, side) = g.sample(station);
                    let delta = g.sample((station + 0.1).min(*g.stations.last().unwrap())).0
                        - g.sample((station - 0.1).max(0.)).0;
                    serde_json::json!({"station_m":station,"position_m":position.to_array(),
                    "heading_radians":delta.x.atan2(delta.z),"side_frame":side.to_array()})
                };
                serde_json::json!({"id":id,"edge":s.edge,"road":e.road_id,"source_asset":p.name,
                "road_type":e.road_type,"structure":e.structure,"lane_count":e.lane_count,
                "road_width_m":e.width_m,"native_full_width_m":p.full_width*s.scale,
                "width_scale":s.scale,"longitudinal_scale":(s.end-s.start)/p.length,
                "entrance":anchor(s.start),"exit":anchor(s.end)})
            })
            .collect();
        std::fs::write(
            path.with_file_name("native-module-inventory.json"),
            serde_json::to_vec(&anchors)?,
        )?;
        tracing::info!("Aster Bay original corridor modules: {} pieces, {} placements, {} native cells, {} render triangles",pieces.len(),strips.len(),cells.len(),render_triangles);
        Ok(Some(Self {
            road_probes,
            pieces,
            cells,
            textures,
            collision,
            textures_uploaded: false,
            texture_bytes: 0,
        }))
    }
    pub(crate) fn add_collision(&self, w: &mut CollisionWorld) {
        for s in &self.collision {
            w.add_list(s.clone());
        }
    }
    pub(crate) fn upload_textures(&mut self, r: &Renderer, scene: &mut Scene) {
        if self.textures_uploaded {
            return;
        }
        for (key, t) in &self.textures {
            if !scene.has_texture(*key) {
                let (mips, n) = renderer::scene::texture_mips(t.width, t.height, t.rgba.clone());
                self.texture_bytes += mips.len();
                scene.add_texture_mips(r, *key, t.width, t.height, &mips, n);
            }
        }
        self.textures_uploaded = true;
    }
    pub(crate) fn upload_cell(
        &self,
        key: [i32; 2],
        r: &Renderer,
        scene: &mut Scene,
    ) -> (Vec<usize>, usize) {
        let mut handles = Vec::new();
        let mut bytes = 0;
        if let Some(cell) = self.cells.get(&key) {
            for b in cell {
                let mut data = b.mesh.clone();
                super::retail_roads::bind_native_material(
                    scene,
                    &mut data,
                    &self.pieces[b.piece].materials[b.material],
                );
                bytes +=
                    data.vertices.len() * std::mem::size_of::<Vertex>() + data.indices.len() * 4;
                handles.push(scene.add_mesh(r, &data));
            }
        }
        (handles, bytes)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    include!("retail_corridor_diagnostics.rs");
    include!("network_continuity_audit.rs");
    #[test]
    fn short_carriageway_masks_survive_city_coordinates() {
        let polygon = vec![
            Vec2::new(-10., 0.),
            Vec2::new(10., 0.),
            Vec2::new(10., 0.01),
            Vec2::new(-10., 0.01),
        ];
        let city: Vec<_> = polygon.iter().map(|p| *p + Vec2::splat(6000.)).collect();
        let area = lane_mask_area(&city);
        assert!(
            area > 0.35 && area < 0.45,
            "A centimetre-long road segment must retain a correctly oriented lane mask: {area}"
        );
    }
    #[test]
    fn indexing_shares_equivalent_zero_directions_without_merging_uv_seams() {
        let a = bare([0., 0., 0.]);
        let mut b = a;
        b.nrm[0] = -0.;
        b.tan[0] = -0.;
        assert_eq!(vertex_key(&a), vertex_key(&b));
        b.uv[0] = -0.;
        assert_ne!(vertex_key(&a), vertex_key(&b));
        b = a;
        b.nrm[0] = 0.001;
        assert_ne!(vertex_key(&a), vertex_key(&b));
    }
    #[test]
    fn native_floor_meets_authored_deck_at_both_lateral_and_longitudinal_edges() {
        assert_eq!(fit_seam(Vec3::new(10., 0.2, 0.), 12., 10., 0.65).y, 0.);
        assert_eq!(fit_seam(Vec3::new(0., 0.2, 12.), 12., 10., 0.65).y, 0.);
        assert_eq!(fit_seam(Vec3::new(0., 0.2, 0.), 12., 10., 0.65).y, 0.2);
        assert_eq!(fit_seam(Vec3::new(10., 1.2, 0.), 12., 10., 0.65).y, 1.2);
    }
    #[test]
    fn roadside_trim_preserves_owner_and_separate_decks() {
        assert!(is_ghost_surface_delta(0.64));
        assert!(!is_ghost_surface_delta(-0.64));
        assert!(!is_ghost_surface_delta(7.));
        assert!(!is_ghost_surface_delta(0.015));
        let masks = LaneMasks {
            masks: vec![LaneMask {
                edge: 1,
                boundary: rectangle(5., 5.),
                lo: Vec3::new(-5., 0., -5.),
                hi: Vec3::new(5., 0., 5.),
            }],
            bins: HashMap::from([
                ((-1, -1), vec![0]),
                ((-1, 0), vec![0]),
                ((0, -1), vec![0]),
                ((0, 0), vec![0]),
            ]),
        };
        let low_roof = [
            Vec3::new(-1., 1., -1.),
            Vec3::new(1., 1., -1.),
            Vec3::new(0., 1., 1.),
        ];
        assert!(
            masks.obstructs(low_roof, 2),
            "A native roof must not intrude on another road's car body"
        );
        assert!(
            !masks.obstructs(low_roof, 1),
            "The owner's source geometry retains its ownership"
        );
        assert!(
            !masks.obstructs(low_roof.map(|p| p + Vec3::Y * 6.), 2),
            "A safely separated upper deck remains"
        );
        let triangle = vec![
            bare([-1., 0.15, -1.]),
            bare([1., 0.15, -1.]),
            bare([0., 0.15, 1.]),
        ];
        assert!(
            masks.trim(triangle.clone(), Some(2)).is_empty(),
            "neighbor curb must not occupy the carriageway"
        );
        assert_eq!(
            masks.trim(triangle.clone(), Some(1)).len(),
            1,
            "owner geometry remains"
        );
        let separate_shoulder = triangle
            .iter()
            .copied()
            .map(|mut v| {
                v.pos[1] += 1.6;
                v
            })
            .collect();
        assert_eq!(
            masks.trim(separate_shoulder, Some(2)).len(),
            1,
            "a distinct upper shoulder must not become a collision hole"
        );
        let elevated = triangle
            .into_iter()
            .map(|mut v| {
                v.pos[1] += 7.;
                v
            })
            .collect();
        assert_eq!(masks.trim(elevated, Some(2)).len(), 1, "overpass remains");
    }
    #[test]
    fn guide_frames_meet_across_tile_boundaries() {
        let g = Guide::new(&[[0., 0., 0.], [0., 2., 12.], [4., 4., 24.]], None);
        let a = Strip {
            edge: 0,
            piece: 0,
            start: 0.,
            end: 12.,
            scale: 1.,
        };
        let b = Strip {
            start: 12.,
            end: 24.,
            ..a.clone()
        };
        for x in [-10., 0., 10.] {
            assert!(
                g.place(Vec3::new(x, 0., 12.), &a, 24.).distance(g.place(
                    Vec3::new(x, 0., -12.),
                    &b,
                    24.
                )) < 1e-5
            );
        }
    }
    #[test]
    fn flattened_source_seam_preserves_vertical_normals() {
        let frame = glam::Mat3::from_cols(Vec3::X, Vec3::ZERO, Vec3::Z);
        for n in [Vec3::X, Vec3::Y, Vec3::Z] {
            let mapped = surface_normal(frame, n);
            assert!(mapped.is_finite() && (mapped.length() - 1.).abs() < 1e-5);
        }
    }
    #[test]
    fn compressed_banked_frame_is_the_surface_derivative() {
        let g = Guide::new(
            &[[0., 0., 0.], [0., 4., 20.]],
            Some(&[[1., 0., 0.], [1., 0.2, 0.]]),
        );
        let s = Strip {
            edge: 0,
            piece: 0,
            start: 0.,
            end: 12.,
            scale: 0.75,
        };
        let p = Vec3::new(8., 0., 0.);
        let frame = g.frame(p, &s, 24.);
        let dz =
            (g.place(p + Vec3::Z * 0.01, &s, 24.) - g.place(p - Vec3::Z * 0.01, &s, 24.)) / 0.02;
        assert!(frame.z_axis.distance(dz) < 0.0001);
        let tangent = frame * Vec3::Z;
        let normal = frame.inverse().transpose() * Vec3::Y;
        assert!(normal.dot(tangent).abs() < 1e-6);
    }
    #[test]
    fn thin_source_faces_survive_and_generated_slivers_are_paired() {
        let tri = [[0., 0., 0.], [0.001, 0., 0.], [0., 1., 0.]];
        assert!(!generated_clipping_sliver(tri, &tri));
        assert!(generated_clipping_sliver(
            tri,
            &[[0., 0., 0.], [2., 0., 0.], [0., 1., 0.]]
        ));
    }
    #[test]
    fn exact_reindex_retains_attribute_discontinuities() {
        let a = bare([0., 0., 0.]);
        let mut uv = a;
        uv.uv[0] = 1.;
        let mut n = a;
        n.nrm[0] = 1.;
        let mut mesh = MeshData {
            vertices: vec![a, uv, n, a],
            indices: vec![0, 1, 2, 3, 2, 1],
            slots: [None; renderer::scene::SLOTS],
            cutout: false,
            blend: false,
            detail: false,
            tint: false,
            material: Default::default(),
            technique: None,
            material_values: vec![],
            gpu_damage: false,
            tech_textures: [None; renderer::scene::TECH_TEXTURES],
        };
        let before: Vec<_> = mesh
            .indices
            .iter()
            .map(|&i| vertex_key(&mesh.vertices[i as usize]))
            .collect();
        assert_eq!(reindex(&mut mesh), 1);
        assert_eq!(
            before,
            mesh.indices
                .iter()
                .map(|&i| vertex_key(&mesh.vertices[i as usize]))
                .collect::<Vec<_>>()
        );
    }
    #[test]
    fn installed_corridors_match_render_and_collision() {
        let Ok(path) = std::env::var("BP_ASTER_CORRIDOR_SMOKE") else {
            return;
        };
        let inst = Install::open(Path::new("D:/Games/Burnout Paradise")).unwrap();
        let mut world =
            bp_world::authored::load_and_compile(Path::new(&path), Default::default()).unwrap();
        trace_thin_authored_owner(Path::new(&path), &world);
        let junction = super::super::retail_roads::RetailRoadKit::load(
            &inst,
            &mut world,
            &Path::new(&path).with_file_name("retail-road-kit.json"),
        )
        .unwrap()
        .unwrap();
        let kit = RetailCorridors::load(
            &inst,
            &mut world,
            &Path::new(&path).with_file_name("retail-corridor-kit.json"),
            512.,
            junction.positions(),
        )
        .unwrap()
        .unwrap();
        let mut native = CollisionWorld::default();
        kit.add_collision(&mut native);
        let mut full = world.collision_world();
        junction.add_collision(&mut full);
        kit.add_collision(&mut full);
        let mut probes = 0;
        let mut missing = Vec::new();
        let mut errors = Vec::new();
        let mut surface_outliers = Vec::new();
        let mut probes_by_source = BTreeMap::<String, usize>::new();
        for batches in kit.cells.values() {
            for b in batches {
                for &p in &b.surface_samples {
                    probes += 1;
                    *probes_by_source
                        .entry(kit.pieces[b.piece].name.clone())
                        .or_default() += 1;
                    if let Some(h) =
                        native.raycast((p + Vec3::Y * 0.8).to_array(), [0., -1., 0.], 1.6)
                    {
                        let error = (0.8 - h.t).abs();
                        errors.push(error);
                        if error > 0.08 {
                            surface_outliers.push(serde_json::json!({"source_asset":kit.pieces[b.piece].name,
                                "material":b.material,"position_m":p.to_array(),"collision_position_m":h.point,
                                "height_error_m":error}));
                        }
                    } else {
                        missing.push(p.to_array());
                    }
                }
            }
        }
        for p in &kit.pieces {
            assert!(
                p.seam_after < 0.01,
                "{} fitted road-end residual {}m",
                p.name,
                p.seam_after
            );
        }
        assert!(
            probes > 1000,
            "render sampling must cover native asphalt across the map"
        );
        assert_eq!(
            probes_by_source.len(),
            kit.pieces.len(),
            "all four road families need render probes"
        );
        let mut road_missing = Vec::new();
        let mut road_errors = Vec::new();
        let mut seam_steps = Vec::new();
        let mut prior: Option<(&RoadProbe, f32)> = None;
        for p in &kit.road_probes {
            if let Some(h) =
                full.raycast((p.position + Vec3::Y * 0.8).to_array(), [0., -1., 0.], 1.6)
            {
                let residual = 0.8 - h.t;
                road_errors.push(residual.abs());
                if let Some((prev, r)) = prior {
                    if prev.edge == p.edge
                        && prev.seam + 1 == p.seam
                        && p.station - prev.station < 0.3
                        && (r - residual).abs() > 0.05
                    {
                        seam_steps.push(serde_json::json!({"edge":p.edge,"kind":p.kind,"station":p.station,"height_step_m":(r-residual).abs()}));
                    }
                }
                prior = Some((p, residual));
            } else {
                road_missing.push(serde_json::json!({"edge":p.edge,"kind":p.kind,"station":p.station,"position":p.position.to_array()}));
                prior = None;
            }
        }
        errors.sort_by(f32::total_cmp);
        let descriptor: serde_json::Value = serde_json::from_slice(
            &std::fs::read(Path::new(&path).with_file_name("retail-corridor-kit.json")).unwrap(),
        )
        .unwrap();
        let mut reserved_probes = 0;
        let mut reserved_missing = Vec::new();
        let mut reserved_steps = Vec::new();
        let frames = bp_world::authored::roads::road_side_frames(&world.network);
        for r in descriptor["authored_connector_reservations"]
            .as_array()
            .into_iter()
            .flatten()
        {
            let a = &r["position_m"];
            let q = Vec3::new(
                a[0].as_f64().unwrap() as f32,
                a[1].as_f64().unwrap() as f32,
                a[2].as_f64().unwrap() as f32,
            );
            let mut best = (f32::INFINITY, Vec3::Z, Vec3::X, 0usize);
            for (edge, e) in world.network.edges.iter().enumerate() {
                if r["evidence_edge"]
                    .as_u64()
                    .is_some_and(|id| id as usize != edge)
                {
                    continue;
                }
                for (i, pts) in e.polyline_m.windows(2).enumerate() {
                    let a = Vec3::from(pts[0]);
                    let d = Vec3::from(pts[1]) - a;
                    let t = ((q - a).dot(d) / d.length_squared().max(0.001)).clamp(0., 1.);
                    let distance = q.distance_squared(a + d * t);
                    if distance < best.0 {
                        best = (
                            distance,
                            d.normalize_or_zero(),
                            Vec3::from(frames[edge][i]).lerp(Vec3::from(frames[edge][i + 1]), t),
                            edge,
                        );
                    }
                }
            }
            let laterals = if r["evidence_edge"].is_null() {
                vec![0.]
            } else {
                vec![-0.45, -0.25, 0., 0.25, 0.45]
            };
            for lateral in laterals {
                let centre = q + best.2 * (world.network.edges[best.3].width_m * lateral);
                let mut heights = Vec::new();
                let mut probe_positions = Vec::new();
                let mut hit_normals = Vec::new();
                for sign in [-1., 1.] {
                    let p = centre + best.1 * (sign * 0.1);
                    reserved_probes += 1;
                    probe_positions.push(p.to_array());
                    if let Some(h) =
                        full.raycast((p + Vec3::Y * 0.8).to_array(), [0., -1., 0.], 1.6)
                    {
                        heights.push(h.point[1]);
                        hit_normals.push(h.normal);
                    } else {
                        reserved_missing.push(p.to_array());
                    }
                }
                if heights.len() == 2 && (heights[1] - heights[0]).abs() > 0.05 {
                    reserved_steps.push(serde_json::json!({"edge":best.3,"road":world.network.edges[best.3].road_id,"lateral":lateral,"position_m":centre.to_array(),"probe_positions":probe_positions,"hit_heights":heights,"hit_normals":hit_normals,"height_step_m":(heights[1]-heights[0]).abs()}));
                }
            }
        }
        let p95 = errors.get(errors.len() * 95 / 100).copied().unwrap_or(0.);
        let max = errors.last().copied().unwrap_or(0.);
        surface_outliers.sort_by(|a, b| {
            b["height_error_m"]
                .as_f64()
                .unwrap()
                .total_cmp(&a["height_error_m"].as_f64().unwrap())
        });
        let outlier_count = surface_outliers.len();
        surface_outliers.truncate(100);
        let report = serde_json::json!({"reserved_connector_probes":reserved_probes,"reserved_connector_missing":reserved_missing,"reserved_connector_steps":reserved_steps,"drivable_corridor_probes":kit.road_probes.len(),"drivable_missing":road_missing,"seam_steps":seam_steps,"max_drivable_guide_height_difference_m":road_errors.iter().copied().fold(0_f32,f32::max),"render_surface_probes":probes,"render_probes_by_source":probes_by_source,"render_height_outlier_count":outlier_count,"render_height_outliers":surface_outliers,"missing":missing,"p95_height_error_m":p95,"max_height_error_m":max,"native_cells":kit.cells.len()});
        std::fs::write(
            Path::new(&path).with_file_name("native-corridor-collision-audit.json"),
            serde_json::to_vec_pretty(&report).unwrap(),
        )
        .unwrap();
        trace_collision_ownership(Path::new(&path), &kit, &world, &full, &report);
        audit_complete_network(Path::new(&path), &world, &kit, &full);
        assert!(
            reserved_missing.is_empty(),
            "reserved authored connector gaps: {}",
            reserved_missing.len()
        );
        assert!(
            reserved_steps.is_empty(),
            "reserved authored connector steps: {}",
            reserved_steps.len()
        );
        assert!(
            road_missing.is_empty(),
            "drivable corridor gaps: {}",
            road_missing.len()
        );
        assert!(
            seam_steps.is_empty(),
            "native road seams have height steps: {}",
            seam_steps.len()
        );
        assert!(
            missing.is_empty(),
            "native corridor surface has gaps: {} of {}",
            missing.len(),
            probes
        );
        assert!(
            surface_outliers.is_empty(),
            "unresolved native surface/collision outliers: {outlier_count}"
        );
        assert!(
            p95 < 0.08,
            "native corridor height mismatch p95={p95}, max={max}"
        );
    }
}
