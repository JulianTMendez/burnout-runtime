//! Original track geometry reused as an instanced road kit, with paired retail collision.
use anyhow::{Context, Result};
use assets::Install;
use bp_world::{
    authored::{CompiledWorld, GeneratedVertex, Geometry},
    ModelLoader,
};
use collision_bp::{CollisionWorld, Poly, Soup, SoupList};
use glam::{Mat4, Vec2, Vec3, Vec4};
use renderer::{
    scene::{MeshData, Scene, Vertex},
    Renderer,
};
use std::{collections::HashSet, path::Path};

pub(super) struct NativeMaterial {
    pub(super) shader: Option<u64>,
    pub(super) constants: Vec<(u32, [f32; 4])>,
    pub(super) slots: Vec<Option<u64>>,
}
pub(super) fn bind_native_material(
    scene: &mut Scene,
    data: &mut MeshData,
    material: &NativeMaterial,
) {
    // Follow the ordinary world streamer's translated retail technique path.
    if let Some(t) = super::techniques::ensure(scene, material.shader) {
        scene.set_technique_decal_bias(t.id, true);
        data.technique = Some(t.id);
        data.material_values = material.constants.clone();
        if t.alpha_blend {
            data.blend = true;
            data.cutout = false;
        }
        for (k, reg) in t.registers.iter().enumerate() {
            if (*reg as usize) < renderer::scene::TECH_TEXTURES {
                data.tech_textures[*reg as usize] = material.slots.get(k).copied().flatten();
            }
        }
    }
}

pub(crate) struct RetailRoadKit {
    data: Vec<MeshData>,
    materials: Vec<NativeMaterial>,
    textures: Vec<(u64, bp_world::DecodedTexture)>,
    gpu: Vec<usize>,
    placements: Vec<Vec3>,
    collision: Vec<SoupList>,
    radius: f32,
    uploaded: bool,
    pub(crate) bytes: usize,
}

fn polygon(radius: f32) -> Vec<Vec2> {
    (0..32)
        .map(|i| {
            let a = i as f32 * std::f32::consts::TAU / 32.;
            Vec2::new(a.cos(), a.sin()) * radius
        })
        .collect()
}
fn lerp(a: Vertex, b: Vertex, t: f32) -> Vertex {
    let mut v = a;
    v.pos = Vec3::from(a.pos).lerp(Vec3::from(b.pos), t).to_array();
    v.nrm = Vec3::from(a.nrm)
        .lerp(Vec3::from(b.nrm), t)
        .normalize_or_zero()
        .to_array();
    v.tan = Vec3::from(a.tan)
        .lerp(Vec3::from(b.tan), t)
        .normalize_or_zero()
        .to_array();
    v.uv = Vec2::from(a.uv).lerp(Vec2::from(b.uv), t).to_array();
    v.uv1 = Vec2::from(a.uv1).lerp(Vec2::from(b.uv1), t).to_array();
    v.color = std::array::from_fn(|i| {
        (a.color[i] as f32 + (b.color[i] as f32 - a.color[i] as f32) * t).round() as u8
    });
    v
}
pub(super) fn clip(poly: &[Vertex], distance: impl Fn(Vec3) -> f64, keep: bool) -> Vec<Vertex> {
    let mut out = Vec::new();
    let sign = if keep { 1. } else { -1. };
    for i in 0..poly.len() {
        let a = poly[i];
        let b = poly[(i + 1) % poly.len()];
        let da = distance(Vec3::from(a.pos)) * sign;
        let db = distance(Vec3::from(b.pos)) * sign;
        if da >= 0. {
            out.push(a);
        }
        if (da >= 0.) != (db >= 0.) {
            out.push(lerp(a, b, (da / (da - db)).clamp(0., 1.) as f32));
        }
    }
    out
}
fn half(poly: &[Vertex], a: Vec2, b: Vec2, keep: bool) -> Vec<Vertex> {
    clip(
        poly,
        |p| {
            (b.x as f64 - a.x as f64) * (p.z as f64 - a.y as f64)
                - (b.y as f64 - a.y as f64) * (p.x as f64 - a.x as f64)
        },
        keep,
    )
}
pub(super) fn inside(mut poly: Vec<Vertex>, boundary: &[Vec2]) -> Vec<Vertex> {
    for i in 0..boundary.len() {
        poly = half(&poly, boundary[i], boundary[(i + 1) % boundary.len()], true);
        if poly.len() < 3 {
            break;
        }
    }
    poly
}
pub(super) fn outside(poly: Vec<Vertex>, boundary: &[Vec2]) -> Vec<Vec<Vertex>> {
    let mut rest = poly;
    let mut out = Vec::new();
    for i in 0..boundary.len() {
        let a = boundary[i];
        let b = boundary[(i + 1) % boundary.len()];
        let piece = half(&rest, a, b, false);
        if piece.len() > 2 {
            out.push(piece);
        }
        rest = half(&rest, a, b, true);
        if rest.len() < 3 {
            break;
        }
    }
    out
}
pub(super) fn emit(data: &mut MeshData, poly: &[Vertex]) {
    for i in 1..poly.len().saturating_sub(1) {
        let a = Vec3::from(poly[0].pos);
        let b = Vec3::from(poly[i].pos);
        let c = Vec3::from(poly[i + 1].pos);
        if (b - a).cross(c - a).length_squared() < 1e-10 {
            continue;
        }
        let n = data.vertices.len() as u32;
        data.vertices.extend([poly[0], poly[i], poly[i + 1]]);
        data.indices.extend([n, n + 1, n + 2]);
    }
}
pub(super) fn bare(p: [f32; 3]) -> Vertex {
    Vertex {
        pos: p,
        nrm: [0., 1., 0.],
        uv: [0.; 2],
        uv1: [0.; 2],
        color: [255; 4],
        tan: [0.; 3],
        bone: [0; 4],
        bone_w: [0; 4],
    }
}
pub(super) fn generated(v: GeneratedVertex) -> Vertex {
    let mut p = bare(v.position);
    p.nrm = v.normal;
    p.uv = v.uv;
    p.color = v.color;
    p
}
pub(super) fn ungenerated(v: Vertex) -> GeneratedVertex {
    GeneratedVertex {
        position: v.pos,
        normal: v.nrm,
        uv: v.uv,
        color: v.color,
    }
}
pub(super) fn bounds(vertices: &[[f32; 3]]) -> ([f32; 3], [f32; 3]) {
    let (a, b) = vertices.iter().fold(
        (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY)),
        |(a, b), p| (a.min(Vec3::from(*p)), b.max(Vec3::from(*p))),
    );
    (a.to_array(), b.to_array())
}
pub(super) fn soup_emit(soups: &mut Vec<Soup>, tri: [[f32; 3]; 3], props: u32, tail: [u8; 4]) {
    if soups.last().is_none_or(|s| s.vertices.len() + 3 > 255) {
        soups.push(Soup {
            vertices: vec![],
            polys: vec![],
            min: [f32::INFINITY; 3],
            max: [f32::NEG_INFINITY; 3],
        });
    }
    let s = soups.last_mut().unwrap();
    let i = s.vertices.len() as u8;
    s.vertices.extend(tri);
    s.polys.push(Poly {
        v: [i, i + 1, i + 2],
        v3: None,
        props,
        tail,
    });
}

impl RetailRoadKit {
    pub(crate) fn capture_editor(&self) -> Result<()> {
        for (key, t) in &self.textures {
            super::world_editor::capture_texture(*key, t.width, t.height, &t.rgba)?;
        }
        for (i, at) in self.placements.iter().enumerate() {
            let soups = self
                .collision
                .get(i)
                .map(|s| s.soups.clone())
                .unwrap_or_default();
            let meshes = self
                .data
                .iter()
                .enumerate()
                .map(|(j, m)| (m, Some(&self.materials[j])))
                .collect::<Vec<_>>();
            // Render geometry is already local; collision is translated world-space.
            let mut local_soups = soups;
            for soup in &mut local_soups {
                for v in &mut soup.vertices {
                    *v = (Vec3::from(*v) - *at).to_array();
                }
            }
            super::world_editor::capture(
                &format!("junction-{i}"),
                &meshes,
                &local_soups,
                Vec3::ZERO,
                serde_json::json!({"category":"Intersections","district":"world","source":"native four-way junction","mirror_valid":false}),
                true,
            )?;
            super::world_editor::capture_instance(
                &format!("junction-{i}"),
                &format!("junction-{i}"),
                *at,
            )?;
        }
        Ok(())
    }

    pub(crate) fn positions(&self) -> &[Vec3] {
        &self.placements
    }

    pub(crate) fn load(
        inst: &Install,
        world: &mut CompiledWorld,
        path: &Path,
    ) -> Result<Option<Self>> {
        if !path.exists() {
            return Ok(None);
        }
        let descriptor: serde_json::Value = serde_json::from_slice(&std::fs::read(path)?)?;
        let c = descriptor["source_centre"]
            .as_array()
            .context("kit source_centre")?;
        let source = Vec3::new(
            c[0].as_f64().unwrap() as f32,
            c[1].as_f64().unwrap() as f32,
            c[2].as_f64().unwrap() as f32,
        );
        let radius = 25.;
        let footprint = polygon(radius);
        let mut placements = Vec::new();
        // Reuse only four-way, approximately orthogonal ground streets. Never put this kit on a ramp/stacked junction.
        for node in &world.network.nodes {
            if node.edges.len() != 4 {
                continue;
            }
            let edges: Vec<_> = node
                .edges
                .iter()
                .map(|&i| &world.network.edges[i])
                .collect();
            if edges.iter().any(|e| {
                // The native crop is not scaled: its arms are ~18 m streets. Lantern's validated placements stay;
                // elsewhere only 16-21 m arms join it cleanly.
                (e.district != "lantern" && !(16.0..=21.0).contains(&e.width_m))
                    || e.structure != "surface"
                    || e.shortcut
                    || e.surface_type == "dirt"
                    || e.width_m + 2. * e.shoulder_width_m > 31.
            }) {
                continue;
            }
            let centre = Vec3::from(node.position_m);
            let mut angles = Vec::new();
            let mut flat = true;
            for e in edges {
                let points = &e.polyline_m;
                // Check the entire approach, including sparsely sampled segments.
                let ordered: Vec<_> = if e.from_node == node.id {
                    points.iter().copied().collect()
                } else {
                    points.iter().rev().copied().collect()
                };
                for pair in ordered.windows(2) {
                    let a = Vec3::from(pair[0]);
                    let b = Vec3::from(pair[1]);
                    let da = Vec2::new(a.x - centre.x, a.z - centre.z).length();
                    let db = Vec2::new(b.x - centre.x, b.z - centre.z).length();
                    if da > radius + 2. {
                        break;
                    }
                    let t = if db > radius + 2. {
                        ((radius + 2. - da) / (db - da)).clamp(0., 1.)
                    } else {
                        1.
                    };
                    if (a.lerp(b, t).y - centre.y).abs() > 0.1 {
                        flat = false;
                    }
                }
                let p = if e.from_node == node.id {
                    points[1]
                } else {
                    points[points.len() - 2]
                };
                let d = Vec3::from(p) - centre;
                angles.push(d.x.atan2(d.z));
                for p in points
                    .iter()
                    .filter(|p| Vec2::new(p[0] - centre.x, p[2] - centre.z).length() < radius + 2.)
                {
                    if (p[1] - centre.y).abs() > 0.1 {
                        flat = false;
                    }
                }
            }
            angles.sort_by(f32::total_cmp);
            let aligned = angles.iter().all(|a| {
                let step = std::f32::consts::FRAC_PI_2;
                (*a - (*a / step).round() * step).abs() < 8_f32.to_radians()
            });
            let regular = (0..4).all(|i| {
                ((angles[(i + 1) % 4] - angles[i]).rem_euclid(std::f32::consts::TAU)
                    - std::f32::consts::FRAC_PI_2)
                    .abs()
                    < 10_f32.to_radians()
            });
            if flat
                && aligned
                && regular
                && placements
                    .iter()
                    .all(|p: &Vec3| p.distance(centre) > radius * 2. + 8.)
            {
                placements.push(centre);
            }
        }
        anyhow::ensure!(
            !placements.is_empty(),
            "no compatible authored junctions for native kit"
        );
        let mut loader = ModelLoader::new(inst);
        let mut data = Vec::new();
        let mut materials = Vec::new();
        // Native UVs, vertex colours, tangent space and material flags survive spatial cropping.
        for record in descriptor["source_instances"]
            .as_array()
            .context("kit instances")?
        {
            let bundle = Path::new(record["bundle"].as_str().context("kit bundle")?)
                .file_name()
                .unwrap()
                .to_string_lossy();
            let file = inst.file_index(&bundle).context("kit bundle missing")?;
            let model = u64::from_str_radix(
                record["model"].as_str().unwrap().trim_start_matches("0x"),
                16,
            )?;
            let mat: Vec<f32> = record["matrix"]
                .as_array()
                .unwrap()
                .iter()
                .map(|v| v.as_f64().unwrap() as f32)
                .collect();
            let matrix =
                Mat4::from_cols_array(mat.as_slice().try_into().context("kit instance matrix")?);
            let normal_matrix = matrix.inverse().transpose();
            let prepared = loader
                .load(model, file, 0)
                .context("native kit model failed to decode")?;
            let indices: HashSet<usize> = record["meshes"]
                .as_array()
                .unwrap()
                .iter()
                .map(|v| v["mesh_index"].as_u64().unwrap() as usize)
                .collect();
            for (index, m) in prepared.meshes.into_iter().enumerate() {
                if !indices.contains(&index) {
                    continue;
                }
                let mut raw = super::Streamer::to_mesh_data(&m, None);
                for v in &mut raw.vertices {
                    v.pos = (matrix.transform_point3(Vec3::from(v.pos)) - source).to_array();
                    v.nrm = normal_matrix
                        .transform_vector3(Vec3::from(v.nrm))
                        .normalize_or_zero()
                        .to_array();
                    v.tan = matrix
                        .transform_vector3(Vec3::from(v.tan))
                        .normalize_or_zero()
                        .to_array();
                }
                let mut cropped = raw.clone();
                cropped.vertices.clear();
                cropped.indices.clear();
                for t in raw.indices.chunks_exact(3) {
                    let mut poly = t
                        .iter()
                        .map(|&i| raw.vertices[i as usize])
                        .collect::<Vec<_>>();
                    poly = clip(&poly, |p| p.y as f64 + 0.2, true);
                    poly = clip(&poly, |p| 0.5 - p.y as f64, true);
                    let mut poly = inside(poly, &footprint);
                    for v in &mut poly {
                        v.pos[1] = deck_height(Vec3::from(v.pos), radius);
                    }
                    emit(&mut cropped, &poly);
                }
                if !cropped.indices.is_empty() {
                    materials.push(NativeMaterial {
                        shader: m.shader,
                        constants: m.constants,
                        slots: m.slots.to_vec(),
                    });
                    data.push(cropped);
                }
            }
        }
        anyhow::ensure!(
            !data.is_empty(),
            "native junction crop has no render geometry"
        );
        let needed: HashSet<u64> = materials
            .iter()
            .flat_map(|m| m.slots.iter().flatten().copied())
            .collect();
        let textures = loader
            .take_new_textures()
            .into_iter()
            .filter(|(key, _)| needed.contains(key))
            .collect::<Vec<_>>();
        // Original collision is cropped and transformed by the identical placement and seam-height mapping.
        let file = inst
            .file_index("WORLDCOL.BIN")
            .context("kit WORLDCOL missing")?;
        let mut template = Vec::new();
        for r in descriptor["source_collision"]
            .as_array()
            .context("kit collision")?
        {
            let id =
                u64::from_str_radix(r["resource"].as_str().unwrap().trim_start_matches("0x"), 16)?;
            let list = collision_bp::parse_soup_list(&inst.load(id, Some(file))?.main)?;
            let selected: HashSet<usize> = r["soups"]
                .as_array()
                .unwrap()
                .iter()
                .map(|v| v["soup"].as_u64().unwrap() as usize)
                .collect();
            for (i, soup) in list.soups.iter().enumerate() {
                if !selected.contains(&i) {
                    continue;
                }
                for p in &soup.polys {
                    let mut tris = vec![[p.v[0], p.v[1], p.v[2]]];
                    if let Some(d) = p.v3 {
                        tris.push([p.v[1], d, p.v[2]]);
                    }
                    for t in tris {
                        let poly = t
                            .iter()
                            .map(|&i| {
                                bare((Vec3::from(soup.vertices[i as usize]) - source).to_array())
                            })
                            .collect::<Vec<_>>();
                        let poly = clip(&poly, |p| p.y as f64 + 0.2, true);
                        let poly = clip(&poly, |p| 0.5 - p.y as f64, true);
                        let poly = inside(poly, &footprint);
                        for j in 1..poly.len().saturating_sub(1) {
                            let tri = [poly[0].pos, poly[j].pos, poly[j + 1].pos].map(|p| {
                                let p = Vec3::from(p);
                                [p.x, deck_height(p, radius), p.z]
                            });
                            if (Vec3::from(tri[1]) - Vec3::from(tri[0]))
                                .cross(Vec3::from(tri[2]) - Vec3::from(tri[0]))
                                .length_squared()
                                > 1e-10
                            {
                                soup_emit(&mut template, tri, p.props, p.tail);
                            }
                        }
                    }
                }
            }
        }
        for soup in &mut template {
            (soup.min, soup.max) = bounds(&soup.vertices);
        }
        anyhow::ensure!(!template.is_empty(), "native kit has no paired collision");
        let mut native_template = CollisionWorld::default();
        native_template.add_list(SoupList {
            min: [-radius, -2., -radius],
            max: [radius, 2., radius],
            soups: template.clone(),
        });
        // Preserve the authored apron if the original crop places a curb or
        // a discontinuous surface inside an actual connected carriageway.
        placements.retain(|centre| {
            for edge in &world.network.edges {
                for segment in edge.polyline_m.windows(2) {
                    let a = Vec3::from(segment[0]);
                    let b = Vec3::from(segment[1]);
                    let forward = Vec3::new(b.x - a.x, 0., b.z - a.z).normalize_or_zero();
                    let side = Vec3::new(forward.z, 0., -forward.x);
                    for t in [0., 0.5, 1.] {
                        let point = a.lerp(b, t);
                        if (point.y - centre.y).abs() > 0.1
                            || Vec2::new(point.x - centre.x, point.z - centre.z).length()
                                > radius + edge.width_m
                        {
                            continue;
                        }
                        for lateral in [-0.45, -0.25, 0., 0.25, 0.45] {
                            let q = point + side * (edge.width_m * lateral) - *centre;
                            if Vec2::new(q.x, q.z).length() > radius - 1. {
                                continue;
                            }
                            if native_template
                                .raycast((q + Vec3::Y * 0.8).to_array(), [0., -1., 0.], 1.6)
                                .is_none_or(|h| (h.point[1] - q.y).abs() > 0.025)
                            {
                                return false;
                            }
                        }
                    }
                }
            }
            true
        });
        let mut collision = Vec::new();
        for centre in &placements {
            let soups: Vec<_> = template
                .iter()
                .map(|s| {
                    let mut s = s.clone();
                    for p in &mut s.vertices {
                        *p = (Vec3::from(*p) + *centre).to_array();
                    }
                    (s.min, s.max) = bounds(&s.vertices);
                    s
                })
                .collect();
            collision.push(SoupList {
                min: (*centre - Vec3::new(radius, 2., radius)).to_array(),
                max: (*centre + Vec3::new(radius, 2., radius)).to_array(),
                soups,
            });
        }
        // Cut the owned footprint out of generated road/terrain meshes and collision together.
        // Retain distant geometry and structures at other levels.
        for chunk in &mut world.chunks {
            for g in &mut chunk.meshes {
                let is_surface = g.texture.is_some()
                    || !g.collidable
                    || g.vertices.first().is_some_and(|v| {
                        matches!(
                            v.color,
                            [91, 112, 83, 255] | [130, 137, 110, 255] | [148, 117, 89, 255]
                        )
                    });
                if !is_surface {
                    continue;
                }
                for centre in &placements {
                    if centre.x + radius < chunk.bounds_min[0]
                        || centre.x - radius > chunk.bounds_max[0]
                        || centre.z + radius < chunk.bounds_min[2]
                        || centre.z - radius > chunk.bounds_max[2]
                    {
                        continue;
                    }
                    let boundary: Vec<_> = footprint
                        .iter()
                        .map(|p| *p + Vec2::new(centre.x, centre.z))
                        .collect();
                    let mut next = Geometry::new(g.props, g.collidable);
                    next.texture = g.texture;
                    for t in g.indices.chunks_exact(3) {
                        let poly = t
                            .iter()
                            .map(|&i| generated(g.vertices[i as usize]))
                            .collect::<Vec<_>>();
                        let elevated = poly
                            .iter()
                            .all(|v| v.pos[1] > centre.y + 3. || v.pos[1] < centre.y - 3.);
                        let distant = poly.iter().all(|v| v.pos[0] < centre.x - radius)
                            || poly.iter().all(|v| v.pos[0] > centre.x + radius)
                            || poly.iter().all(|v| v.pos[2] < centre.z - radius)
                            || poly.iter().all(|v| v.pos[2] > centre.z + radius);
                        let pieces = if elevated || distant {
                            vec![poly]
                        } else {
                            outside(poly, &boundary)
                        };
                        for p in pieces {
                            for j in 1..p.len().saturating_sub(1) {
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
        }
        tracing::info!("Aster Bay ORIGINAL junction kit: {} placed native crops, {} shared material meshes, {} textures, {} source collision triangles; source {:?}",placements.len(),data.len(),textures.len(),template.iter().map(|s|s.polys.len()).sum::<usize>(),source);
        // Record provenance/placements for editing and checking the paired native deck.
        let report = serde_json::json!({"source_centre":source.to_array(),"radius_m":radius,"placements":placements.iter().map(|p|p.to_array()).collect::<Vec<_>>(),"render_triangles":data.iter().map(|m|m.indices.len()/3).sum::<usize>(),"shared_meshes":data.len(),"texture_count":textures.len(),"collision_triangles_per_placement":template.iter().map(|s|s.polys.len()).sum::<usize>()});
        std::fs::write(
            path.with_file_name("retail-kit-placements.json"),
            serde_json::to_vec_pretty(&report)?,
        )?;
        Ok(Some(Self {
            data,
            materials,
            textures,
            gpu: vec![],
            placements,
            collision,
            radius,
            uploaded: false,
            bytes: 0,
        }))
    }
    pub(crate) fn add_collision(&self, world: &mut CollisionWorld) {
        for list in &self.collision {
            world.add_list(list.clone());
        }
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
    ) {
        if !self.uploaded {
            for (key, t) in &self.textures {
                if !scene.has_texture(*key) {
                    let (mips, n) =
                        renderer::scene::texture_mips(t.width, t.height, t.rgba.clone());
                    scene.add_texture_mips(r, *key, t.width, t.height, &mips, n);
                    self.bytes += mips.len();
                }
            }
            for (data, material) in self.data.iter_mut().zip(&self.materials) {
                bind_native_material(scene, data, material);
                self.bytes +=
                    data.vertices.len() * std::mem::size_of::<Vertex>() + data.indices.len() * 4;
                self.gpu.push(scene.add_mesh(r, data));
            }
            self.uploaded = true;
        }
        for &p in &self.placements {
            if p.distance(camera) > radius + self.radius {
                continue;
            }
            let visible = super::sphere_visible(planes, p, self.radius + 2.);
            let matrix = Mat4::from_translation(p).to_cols_array();
            for &mesh in &self.gpu {
                if visible {
                    builders.main.push(mesh, matrix);
                }
                for (i, b) in builders.shadow.iter_mut().enumerate() {
                    if shadows.is_some_and(|s| super::sphere_visible(&s[i], p, self.radius + 2.)) {
                        b.push(mesh, matrix);
                    }
                }
            }
        }
    }
}
fn deck_height(p: Vec3, radius: f32) -> f32 {
    // Keep native curb/road shapes in the interior; adapt the outer 4m to the authored deck.
    let q = Vec2::new(p.x, p.z);
    let boundary = polygon(radius);
    let distance = (0..boundary.len())
        .map(|i| {
            let a = boundary[i];
            let b = boundary[(i + 1) % boundary.len()];
            (b - a).perp_dot(q - a) / (b - a).length()
        })
        .fold(f32::INFINITY, f32::min);
    let t = (distance / 4.).clamp(0., 1.);
    let t = t * t * (3. - 2. * t);
    p.y * t
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn native_crop_preserves_uvs_and_partitions_triangle_area() {
        let mut a = bare([-2., 0., 0.]);
        a.uv = [0., 0.];
        let mut b = bare([2., 0., 0.]);
        b.uv = [1., 0.];
        let c = bare([0., 0., 4.]);
        let p = clip(&[a, b, c], |p| p.x as f64, true);
        assert!(p.iter().all(|v| v.pos[0] >= 0.));
        assert!(p.iter().any(|v| v.pos == [0., 0., 0.] && v.uv == [0.5, 0.]));
    }
    #[test]
    fn installed_native_junctions_have_paired_drivable_collision() {
        let Ok(path) = std::env::var("BP_ASTER_KIT_SMOKE") else {
            return;
        };
        let inst = Install::open(Path::new("D:/Games/Burnout Paradise")).unwrap();
        let mut world = if std::env::var_os("BP_ASTER_KIT_NATIVE_ONLY").is_some() {
            bp_world::authored::CompiledWorld {
                chunks: vec![],
                far_meshes: vec![],
                spawn: bp_world::authored::Spawn {
                    position: [0.; 3],
                    heading_radians: 0.,
                },
                stats: Default::default(),
                network: serde_json::from_slice(
                    &std::fs::read(Path::new(&path).with_file_name("compiled-network.json"))
                        .unwrap(),
                )
                .unwrap(),
            }
        } else {
            bp_world::authored::load_and_compile(
                Path::new(&path),
                bp_world::authored::BuildOptions::default(),
            )
            .unwrap()
        };
        let kit = RetailRoadKit::load(
            &inst,
            &mut world,
            &Path::new(&path).with_file_name("retail-road-kit.json"),
        )
        .unwrap()
        .unwrap();
        let mut collision = world.collision_world();
        kit.add_collision(&mut collision);
        let mut probes = 0;
        let mut missing = Vec::new();
        let mut native_probes = 0;
        let mut native_missing = 0;
        let mut height_errors = Vec::<f32>::new();
        let mut outliers = Vec::new();
        let descriptor: serde_json::Value = serde_json::from_slice(
            &std::fs::read(Path::new(&path).with_file_name("retail-road-kit.json")).unwrap(),
        )
        .unwrap();
        let sc = &descriptor["source_centre"];
        let source = Vec3::new(
            sc[0].as_f64().unwrap() as f32,
            sc[1].as_f64().unwrap() as f32,
            sc[2].as_f64().unwrap() as f32,
        );
        let file = inst.file_index("WORLDCOL.BIN").unwrap();
        let mut original_collision = CollisionWorld::default();
        for r in descriptor["source_collision"].as_array().unwrap() {
            let id =
                u64::from_str_radix(r["resource"].as_str().unwrap().trim_start_matches("0x"), 16)
                    .unwrap();
            original_collision.add_list(
                collision_bp::parse_soup_list(&inst.load(id, Some(file)).unwrap().main).unwrap(),
            );
        }
        for &centre in &kit.placements {
            for x in -5..=5 {
                for z in -5..=5 {
                    let dx = x as f32 * 4.;
                    let dz = z as f32 * 4.;
                    if dx * dx + dz * dz > 23_f32.powi(2) {
                        continue;
                    }
                    probes += 1;
                    let q = centre + Vec3::new(dx, 1.3, dz);
                    if collision.raycast(q.to_array(), [0., -1., 0.], 2.).is_none() {
                        missing.push(q.to_array());
                    }
                }
            }
        }
        // Sample the original rendered native road/curb triangles against paired collision.
        let mut only_native = CollisionWorld::default();
        kit.add_collision(&mut only_native);
        let centre = kit.placements[0];
        for m in &kit.data {
            if m.blend || m.cutout {
                continue;
            }
            for t in m.indices.chunks_exact(3) {
                let a = Vec3::from(m.vertices[t[0] as usize].pos);
                let b = Vec3::from(m.vertices[t[1] as usize].pos);
                let c = Vec3::from(m.vertices[t[2] as usize].pos);
                let normal = (b - a).cross(c - a).normalize_or_zero();
                if normal.y.abs() < 0.8 {
                    continue;
                }
                for weights in [
                    [1. / 3., 1. / 3., 1. / 3.],
                    [0.8, 0.1, 0.1],
                    [0.1, 0.8, 0.1],
                    [0.1, 0.1, 0.8],
                ] {
                    native_probes += 1;
                    let surface = a * weights[0] + b * weights[1] + c * weights[2] + centre;
                    let q = surface + Vec3::Y * 0.8;
                    if let Some(hit) = only_native.raycast(q.to_array(), [0., -1., 0.], 1.6) {
                        let error = (0.8 - hit.t).abs();
                        height_errors.push(error);
                        if error > 0.05 {
                            let local = surface - centre;
                            let factor = deck_height(Vec3::new(local.x, 1., local.z), kit.radius);
                            let source_point =
                                source + Vec3::new(local.x, local.y / factor, local.z);
                            let original_error = original_collision
                                .raycast(
                                    (source_point + Vec3::Y * 0.8).to_array(),
                                    [0., -1., 0.],
                                    1.6,
                                )
                                .map(|h| (0.8 - h.t).abs());
                            outliers.push(serde_json::json!({"position":surface.to_array(),"height_error_m":error,"original_source_height_error_m":original_error,"seam_factor":factor,"collision_point":hit.point,"blend":m.blend,"cutout":m.cutout,"slots":m.slots}));
                        }
                    } else {
                        native_missing += 1;
                    }
                }
            }
        }
        height_errors.sort_by(f32::total_cmp);
        let max_height_error = height_errors.last().copied().unwrap_or(0.);
        let p95_height_error = height_errors
            .get(height_errors.len() * 95 / 100)
            .copied()
            .unwrap_or(0.);
        let report = serde_json::json!({"native_only_fixture":std::env::var_os("BP_ASTER_KIT_NATIVE_ONLY").is_some(),"height_outliers":outliers,"max_render_collision_height_error_m":max_height_error,"p95_render_collision_height_error_m":p95_height_error,"placements":kit.placements.len(),"junction_grid_probes":probes,"missing":missing,"native_render_surface_probes":native_probes,"native_render_surface_missing_collision":native_missing});
        std::fs::write(
            Path::new(&path).with_file_name(
                if std::env::var_os("BP_ASTER_KIT_NATIVE_ONLY").is_some() {
                    "native-kit-height-detail.json"
                } else {
                    "native-kit-collision-audit.json"
                },
            ),
            serde_json::to_vec_pretty(&report).unwrap(),
        )
        .unwrap();
        assert!(
            missing.is_empty(),
            "native junction grid has gaps: {:?}",
            missing
        );
        assert_eq!(
            native_missing, 0,
            "rendered native road surface lacks matching collision"
        );
        assert!(
            p95_height_error < 0.05,
            "native road height mismatch: p95={p95_height_error}, max={max_height_error}"
        );
    }
    #[test]
    fn native_seam_reaches_authored_deck_without_a_step() {
        assert_eq!(deck_height(Vec3::new(25., 0.2, 0.), 25.), 0.);
        let p = (polygon(25.)[0] + polygon(25.)[1]) * 0.5;
        assert!(deck_height(Vec3::new(p.x, 0.2, p.y), 25.).abs() < 1e-6);
        assert!((deck_height(Vec3::new(0., 0.2, 0.), 25.) - 0.2).abs() < 0.0001);
    }
}
