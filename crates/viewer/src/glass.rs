//! Native glass debris: EffectsModule::BurstAreaEmitParticles @0x82292160,
//! BrnDebrisArray::SpawnDebris @0x82294DC8, BrnDebrisArrayLite @0x82C08410.
//! Uses the original Glass_debris.rf3 collection (type 0x10019), never substitute geometry.
use anyhow::{ensure, Context, Result};
use assets::Install;
use bp_deform::parts::{GlassEvent, GlassState};
use bp_lion::sim::Rng;
use glam::{Quat, Vec3};
use renderer::scene::{MeshData, MeshMaterial, TextureData, Vertex};
use std::rc::Rc;

const CAPACITY: usize = 480; // five 96-particle buckets: source's 400 budget rounded up by buckets
#[derive(Clone)]
struct PieceMesh {
    vertices: Vec<Vertex>,
    indices: Vec<u32>,
}
#[derive(Clone)]
struct Shard {
    origin: Vec3,
    pos: Vec3,
    prev: Vec3,
    velocity: Vec3,
    axis: Vec3,
    angle: f32,
    spin: f32,
    scale: f32,
    age: f32,
    lifetime: f32,
    bounces: u8,
}
pub struct Debris {
    pieces: Vec<PieceMesh>,
    shards: Vec<Shard>,
    next: usize,
    rng: Rng,
    pub mesh: Option<usize>,
    texture: Option<(u64, Rc<TextureData>)>,
    data: MeshData,
}

fn word(bytes: &[u8], at: usize) -> Result<u32> {
    Ok(u32::from_le_bytes(
        bytes
            .get(at..at + 4)
            .context("truncated glass collection")?
            .try_into()?,
    ))
}
fn float(bytes: &[u8], at: usize) -> Result<f32> {
    Ok(f32::from_bits(word(bytes, at)?))
}

/// PC and converted console serialisation share 36-byte WorldTexturedVertex records.
/// tools/assets/bundles/particles_transcode.py::mesh_layout corroborates the buffer headers.
fn parse(main: &[u8], gfx: &[u8]) -> Result<(String, Vec<PieceMesh>)> {
    ensure!(word(main, 0)? == 2, "unsupported VFX collection version");
    let helper = word(main, 0x84)? as usize;
    ensure!(
        word(main, helper)? == 1 && word(main, helper + 4)? == 1,
        "unsupported mesh helper"
    );
    let ib = word(main, helper + 8)? as usize;
    let vb = word(main, helper + 12)? as usize;
    let nidx = word(main, 0x88)? as usize;
    let nvtx = word(main, 0x8c)? as usize;
    ensure!(
        nidx > 0 && nvtx > 0 && nvtx <= 65536 && nidx <= 262144,
        "invalid collection counts"
    );
    // TUB D3D9 headers (retail-measured): IB count/flags/offset/D3DFMT,
    // VB offset/flags/byte-size. Converted X360 data retains the console buffer headers.
    let (ia, isize, va, vsize, width) =
        if word(main, ib)? as usize == nidx && matches!(word(main, ib + 12)?, 101 | 102) {
            let width = if word(main, ib + 12)? == 101 { 2 } else { 4 };
            (
                word(main, ib + 8)? as usize,
                nidx * width,
                word(main, vb)? as usize,
                word(main, vb + 8)? as usize,
                width,
            )
        } else {
            ensure!(
                word(main, ib + 0x20)? as usize == nidx,
                "invalid console index count"
            );
            (
                word(main, ib + 0x18)? as usize,
                word(main, ib + 0x1c)? as usize,
                word(main, vb + 0x18)? as usize & !3,
                word(main, vb + 0x20)? as usize,
                if word(main, ib)? & 0x80000000 != 0 {
                    4
                } else {
                    2
                },
            )
        };
    ensure!(
        nidx * width <= isize && nvtx * 36 == vsize,
        "invalid collection buffers"
    );
    let indices = gfx
        .get(ia..ia + isize)
        .context("glass indices outside gfx")?;
    let vertices = gfx
        .get(va..va + vsize)
        .context("glass vertices outside gfx")?;
    let name_at = word(main, 0x90)? as usize;
    let name = main
        .get(name_at..)
        .context("glass texture name outside main")?;
    let name = std::str::from_utf8(
        &name[..name
            .iter()
            .position(|&c| c == 0)
            .context("unterminated texture")?],
    )?
    .to_owned();
    let mut pieces = vec![
        PieceMesh {
            vertices: Vec::new(),
            indices: Vec::new()
        };
        32
    ];
    let mut mapping = Vec::new();
    for i in 0..nvtx {
        let at = i * 36;
        let slot = float(vertices, at + 12)?;
        ensure!(
            slot.is_finite() && (0.0..32.0).contains(&slot),
            "invalid baked instance index"
        );
        let slot = slot.floor() as usize;
        mapping.push((slot, pieces[slot].vertices.len() as u32));
        let pos = [
            float(vertices, at)?,
            float(vertices, at + 4)?,
            float(vertices, at + 8)?,
        ];
        let nrm = [
            float(vertices, at + 16)?,
            float(vertices, at + 20)?,
            float(vertices, at + 24)?,
        ];
        let uv = [float(vertices, at + 28)?, float(vertices, at + 32)?];
        ensure!(
            pos.iter().chain(&nrm).chain(&uv).all(|v| v.is_finite()),
            "nonfinite glass vertex"
        );
        pieces[slot].vertices.push(Vertex {
            pos,
            nrm,
            uv,
            color: [255; 4],
            uv1: [0.0; 2],
            tan: [0.0; 3],
            bone: [0; 4],
            bone_w: [0; 4],
        });
    }
    ensure!(nidx % 3 == 0, "glass indices are not triangles");
    for tri in 0..nidx / 3 {
        let mut points = [(0usize, 0u32); 3];
        for (k, point) in points.iter_mut().enumerate() {
            let at = (tri * 3 + k) * width;
            let idx = if width == 4 {
                word(indices, at)?
            } else {
                u16::from_le_bytes(indices[at..at + 2].try_into()?) as u32
            };
            *point = *mapping
                .get(idx as usize)
                .context("glass index outside vertices")?;
        }
        ensure!(
            points.iter().all(|p| p.0 == points[0].0),
            "glass triangle spans instances"
        );
        pieces[points[0].0].indices.extend(points.map(|p| p.1));
    }
    ensure!(
        pieces
            .iter()
            .all(|p| !p.vertices.is_empty() && !p.indices.is_empty()),
        "missing baked glass pieces"
    );
    Ok((name, pieces))
}

impl Debris {
    pub fn load(inst: &Install) -> Result<Self> {
        let file = inst
            .file_index("PARTICLES.BUNDLE")
            .context("missing particle bundle")?;
        let raw = inst.load(bp_lion::texture_id("Glass_debris.rf3") as u64, Some(file))?;
        let (name, pieces) = parse(&raw.main, &raw.gfx)?;
        // Native debris names are CgsResource CRC IDs, unlike Lion's texture-name map.
        let id = bp_lion::texture_id(&name) as u64;
        let key = (1 << 40) | id;
        let texture = Rc::new(super::fx::decode_texture(inst, file, id)?);
        let mut data = MeshData {
            vertices: Vec::new(),
            indices: Vec::new(),
            slots: [Some(key), None, None, None],
            cutout: false,
            blend: true,
            detail: false,
            tint: false,
            material: MeshMaterial {
                fx: true,
                ..MeshMaterial::default()
            },
            technique: None,
            material_values: Vec::new(),
            gpu_damage: false,
            tech_textures: [None; renderer::scene::TECH_TEXTURES],
        };
        for i in 0..CAPACITY {
            let piece = &pieces[i & 31];
            let base = data.vertices.len() as u32;
            data.indices.extend(piece.indices.iter().map(|j| base + j));
            data.vertices
                .extend(piece.vertices.iter().copied().map(|mut v| {
                    v.pos = [0.0; 3];
                    v.color[3] = 0;
                    v
                }));
        }
        tracing::info!(
            "authored glass debris: {} variants, {} vertices per pool",
            pieces.len(),
            data.vertices.len()
        );
        Ok(Self {
            pieces,
            shards: Vec::with_capacity(CAPACITY),
            next: 0,
            rng: Rng::new(0xDEA615),
            mesh: None,
            texture: Some((key, texture)),
            data,
        })
    }

    pub fn fire(&mut self, event: &GlassEvent, crashing: bool) {
        if !crashing || event.suppress_smash || event.state != GlassState::Smashed {
            return;
        }
        if !event.corners.iter().all(|p| p.is_finite())
            || !event.velocity.is_finite()
            || !event.normal.is_finite()
        {
            return;
        }
        let [a, b, c, d] = event.corners;
        let area = ((b - a).cross(c - a).length() + (c - a).cross(d - a).length()) * 0.5;
        if !area.is_finite() {
            return;
        }
        let count = (area * 320.0).ceil().min(CAPACITY as f32) as usize;
        let centre = (a + b + c + d) * 0.25;
        let speed = event.velocity.length().min(40.0);
        for _ in 0..count {
            let outward = self.rng.build(2.0 + speed * 0.01, 8.0 + speed * 0.14);
            let inherited = self.rng.build(0.4, 0.2);
            let radial = self.rng.build(3.0, 5.0);
            let u = self.rng.unit();
            let v = self.rng.unit();
            let size = self.rng.build(1.0, 1.75f32.sqrt() - 1.0).powi(2);
            let pos = a + (d - a) * v + ((b - a) + (a - b + c - d) * v) * u;
            let velocity = event.normal * (4.0 * u * (1.0 - u) * 4.0 * v * (1.0 - v) * outward)
                + event.velocity * inherited
                + (pos - centre) * radial;
            let axis = loop {
                let a = Vec3::new(
                    self.rng.build(-1.0, 2.0),
                    self.rng.build(-1.0, 2.0),
                    self.rng.build(-1.0, 2.0),
                );
                if (1e-8..1.0).contains(&a.length_squared()) {
                    break a.normalize();
                }
            };
            let spin = self.rng.build(1.0, 3.0);
            let seed = (spin + 2.4679999) * (size + 1.357);
            let bounces = ((seed * seed).fract() * 3.0 + 2.5).floor() as u8;
            let i = self.next;
            self.next = (self.next + 1) % CAPACITY;
            let shard = Shard {
                origin: pos,
                pos,
                prev: pos,
                velocity,
                axis,
                angle: spin,
                spin,
                scale: size,
                age: 0.0,
                lifetime: [7.0, 9.000001, 7.999999, 10.0][i & 3] * 0.2,
                bounces,
            };
            if i < self.shards.len() {
                self.shards[i] = shard;
            } else {
                self.shards.push(shard);
            }
        }
        tracing::info!("glass debris pane {}: {count} native pieces", event.pane);
    }

    /// World-space particles keep moving independently of the vehicle and its repair.
    pub fn update(&mut self, dt: f32, ray: &impl Fn(Vec3, Vec3, f32) -> Option<(Vec3, Vec3)>) {
        if !dt.is_finite() || dt <= 0.0 {
            return;
        }
        for s in &mut self.shards {
            s.prev = s.pos;
            s.age += dt;
            if s.age >= s.lifetime || s.bounces == 0 {
                continue;
            }
            s.velocity = (s.velocity + Vec3::new(0.0, -9.8, 0.0) * dt) * (1.0 - 0.8 * dt);
            let motion = s.velocity * dt;
            let length = motion.length();
            if let Some((point, normal)) = (length > 1e-6)
                .then(|| ray(s.pos, motion / length, length))
                .flatten()
            {
                s.pos = s.pos.lerp(point, 0.95);
                s.velocity -= normal * (2.0 * normal.dot(s.velocity));
                s.velocity *= Vec3::new(0.7, 0.6, 0.7) * 0.8 * self.rng.build(0.6, 0.4);
                s.velocity.x += self.rng.build(-0.5, 1.0) * s.velocity.y;
                s.velocity.z += self.rng.build(-0.5, 1.0) * s.velocity.y;
                s.bounces -= 1;
            } else {
                s.pos += motion;
            }
            // The source rotates by distance travelled, not elapsed time.
            s.angle = s.spin.mul_add(length, s.angle);
        }
    }

    pub fn live(&self) -> bool {
        self.shards.iter().any(|s| s.age < s.lifetime)
    }
    pub fn take_texture(&mut self) -> Option<(u64, Rc<TextureData>)> {
        self.texture.take()
    }
    /// Vertices and indices up to the last live shard (the mesh lays the shards out in pool order): what a frame needs
    /// to upload and draw.
    pub fn live_prefix(&self) -> (usize, usize) {
        let live = |i: usize| self.shards.get(i).is_some_and(|s| s.age < s.lifetime);
        let Some(last) = (0..CAPACITY).rev().find(|&i| live(i)) else {
            return (0, 0);
        };
        (0..=last).fold((0, 0), |(v, n), i| {
            let piece = &self.pieces[i & 31];
            (v + piece.vertices.len(), n + piece.indices.len())
        })
    }

    pub fn mesh_data(&self) -> &MeshData {
        &self.data
    }
    pub fn vertices(&mut self, alpha: f32) -> &[Vertex] {
        let mut base = 0;
        for i in 0..CAPACITY {
            let piece = &self.pieces[i & 31];
            let shard = self.shards.get(i).filter(|s| s.age < s.lifetime);
            for (dst, original) in self.data.vertices[base..base + piece.vertices.len()]
                .iter_mut()
                .zip(&piece.vertices)
            {
                if let Some(s) = shard {
                    let rotation = Quat::from_axis_angle(s.axis, s.angle);
                    let scale = s.scale * (s.age / 0.001).min(1.0);
                    dst.pos = (s.prev.lerp(s.pos, alpha.clamp(0.0, 1.0))
                        + rotation * Vec3::from(original.pos) * scale)
                        .to_array();
                    dst.nrm = (rotation * Vec3::from(original.nrm)).to_array();
                    dst.color[3] = (((s.lifetime - s.age) * 1.25).clamp(0.0, 1.0) * 255.0) as u8;
                } else {
                    dst.pos = [0.0; 3];
                    dst.color[3] = 0;
                }
            }
            base += piece.vertices.len();
        }
        &self.data.vertices
    }
}

/// Snapshot of glass shard debris for smooth time rewind.
#[derive(Clone)]
pub struct DebrisSnapshot {
    shards: Vec<Shard>,
    next: usize,
    rng: Rng,
}

impl Debris {
    pub fn snapshot(&self) -> DebrisSnapshot {
        DebrisSnapshot {
            shards: self.shards.clone(),
            next: self.next,
            rng: self.rng.clone(),
        }
    }

    pub fn restore(&mut self, snap: &DebrisSnapshot) {
        self.shards = snap.shards.clone();
        self.next = snap.next;
        self.rng = snap.rng.clone();
    }

    /// Interpolate glass shards between snapshot `a` and `b` (`alpha` in 0..1) so flying glass
    /// smoothly reverses all the way back to its exact shatter origin on the pane and merges into
    /// the reforming cracked window right as `alpha` crosses 0.54.
    pub fn restore_interpolated(&mut self, a: &DebrisSnapshot, b: &DebrisSnapshot, alpha: f32) {
        let t = alpha.clamp(0.0, 1.0);
        let max_len = a.shards.len().max(b.shards.len());
        self.shards.clear();
        self.shards.reserve(max_len);
        self.next = if t < 0.5 { a.next } else { b.next };
        self.rng = if t < 0.5 { a.rng.clone() } else { b.rng.clone() };
        for i in 0..max_len {
            let sa = a.shards.get(i).filter(|s| s.age < s.lifetime);
            let sb = b.shards.get(i).filter(|s| s.age < s.lifetime);
            match (sa, sb) {
                (Some(sa), Some(sb))
                    if (sb.age - sa.age).abs() < 0.5 && sa.origin == sb.origin =>
                {
                    let mut dst = sb.clone();
                    let pos = sa.pos.lerp(sb.pos, t);
                    dst.prev = pos;
                    dst.pos = pos;
                    dst.angle = sa.angle + (sb.angle - sa.angle) * t;
                    dst.age = (sa.age + (sb.age - sa.age) * t).max(0.002);
                    self.shards.push(dst);
                }
                (_, Some(sb)) => {
                    // Newly shattered in `b`: fly every shard smoothly back into its exact `origin`
                    // on the window pane during `alpha = 1.0 -> 0.52`, right as the Cracked glass reforms!
                    let mut dst = sb.clone();
                    if t > 0.52 {
                        let u = ((t - 0.52) / 0.48).clamp(0.0, 1.0);
                        let pos = sb.origin.lerp(sb.pos, u);
                        dst.prev = pos;
                        dst.pos = pos;
                        dst.angle = sb.spin + (sb.angle - sb.spin) * u;
                        // Keep full visibility while converging back into the pane!
                        dst.age = (sb.age * u).max(0.002);
                    } else {
                        // Merged back into the solid cracked window pane.
                        dst.age = dst.lifetime;
                    }
                    self.shards.push(dst);
                }
                (Some(sa), None) => {
                    let mut dst = sa.clone();
                    if t > 0.5 {
                        dst.age = dst.lifetime;
                    } else {
                        dst.prev = dst.pos;
                    }
                    self.shards.push(dst);
                }
                (None, None) => {
                    if let Some(dead) = b.shards.get(i).or_else(|| a.shards.get(i)) {
                        self.shards.push(dead.clone());
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn pool() -> Debris {
        let vertex = Vertex {
            pos: [0.0; 3],
            nrm: [0.0, 1.0, 0.0],
            uv: [0.0; 2],
            color: [255; 4],
            uv1: [0.0; 2],
            tan: [0.0; 3],
            bone: [0; 4],
            bone_w: [0; 4],
        };
        Debris {
            pieces: vec![
                PieceMesh {
                    vertices: vec![vertex; 3],
                    indices: vec![0, 1, 2]
                };
                32
            ],
            shards: Vec::new(),
            next: 0,
            rng: Rng::new(3),
            mesh: None,
            texture: None,
            data: MeshData {
                vertices: vec![vertex; CAPACITY * 3],
                indices: Vec::new(),
                slots: [None; 4],
                cutout: false,
                blend: true,
                detail: false,
                tint: false,
                material: MeshMaterial::default(),
                technique: None,
                material_values: Vec::new(),
                gpu_damage: false,
                tech_textures: [None; renderer::scene::TECH_TEXTURES],
            },
        }
    }
    fn event() -> GlassEvent {
        GlassEvent {
            pane: 0,
            part_type: 20,
            state: GlassState::Smashed,
            crack_amount: 0.0,
            corners: [Vec3::ZERO, Vec3::X, Vec3::X + Vec3::Y, Vec3::Y],
            normal: Vec3::Z,
            vehicle: glam::Mat4::IDENTITY,
            velocity: Vec3::X * 20.0,
            suppress_smash: false,
        }
    }
    #[test]
    fn native_burst_uses_source_density_inheritance_and_bounded_pool() {
        let mut d = pool();
        d.fire(&event(), false);
        assert!(d.shards.is_empty(), "race car debris requires a crash");
        d.fire(&event(), true);
        assert_eq!(d.shards.len(), 320);
        assert!(d
            .shards
            .iter()
            .all(|s| (1.0..=1.75).contains(&s.scale) && (2..=5).contains(&s.bounces)));
        assert!(d
            .shards
            .iter()
            .all(|s| s.pos.z == 0.0 && s.velocity.z > 0.0));
        let before = d.shards[0].pos;
        d.update(1.0 / 60.0, &|_, _, _| None);
        assert_ne!(d.shards[0].pos, before);
        d.fire(&event(), true);
        assert_eq!(d.shards.len(), CAPACITY);
        let mut suppressed = event();
        suppressed.suppress_smash = true;
        let cursor = d.next;
        d.fire(&suppressed, true);
        assert_eq!(d.next, cursor);
        for _ in 0..130 {
            d.update(1.0 / 60.0, &|_, _, _| None);
        }
        assert!(!d.live());
    }
    #[test]
    fn native_collision_reflects_and_exhausts_the_bounce_budget() {
        let mut d = pool();
        d.fire(&event(), true);
        d.shards[0].pos = Vec3::Y;
        d.shards[0].velocity = Vec3::NEG_Y * 20.0;
        let bounces = d.shards[0].bounces;
        d.update(0.1, &|_, _, _| Some((Vec3::ZERO, Vec3::Y)));
        assert!(d.shards[0].velocity.y > 0.0);
        assert_eq!(d.shards[0].bounces, bounces - 1);
        assert!((d.shards[0].pos.y - 0.05).abs() < 1e-6);
        assert!(parse(&[], &[]).is_err());
    }
}

/// BrnGameModule's persistent glass_fracture texture, shared by every pane.
pub fn load_fracture(inst: &Install) -> Result<TextureData> {
    let id = bp_lion::texture_id(
        "gamedb://burnout5/Playground/GlobalTextures/glass_fracture.TextureConfig2d?ID=440917",
    ) as u64;
    let (file, _, _) = inst
        .lookup(id, None)
        .context("glass fracture resource missing")?;
    super::fx::decode_texture(inst, file, id)
}

/// SetGlassFractureConstants and the eight ARTIST per-pane UV offsets.
pub fn fracture_constants(strength: f32, pane: usize, corners: [Vec3; 4]) -> [[f32; 4]; 3] {
    const OFFSETS: [[f32; 4]; 8] = [
        [0.0, 0.5, 0.9, 0.1],
        [-0.2, -0.7, 0.3, 0.8],
        [-0.5, 0.8, 0.6, 0.9],
        [-0.1, 0.7, 0.5, 0.7],
        [-0.9, -0.9, 0.8, 0.4],
        [-0.5, 0.3, 0.6, 0.6],
        [-0.8, 0.5, 0.5, 0.1],
        [-0.3, -0.3, 0.9, 0.4],
    ];
    let strength = strength.clamp(0.0, 1.0);
    let inv = if strength > 0.0 {
        strength.recip()
    } else {
        0.0
    };
    let width = (corners[2] - corners[1]).length();
    let height = (corners[1] - corners[0]).length();
    [
        [(1.0 - strength) * inv, inv, 0.0, 0.0],
        OFFSETS[pane.min(7)],
        [width, height, width, height],
    ]
}

#[cfg(test)]
mod fracture_tests {
    use super::*;
    #[test]
    fn crack_constants_preserve_source_threshold_and_pane_aspect() {
        let corners = [Vec3::ZERO, Vec3::Y, Vec3::new(2.0, 1.0, 0.0), Vec3::X * 2.0];
        let values = fracture_constants(0.25, 3, corners);
        assert_eq!(values[0], [3.0, 4.0, 0.0, 0.0]);
        assert_eq!(values[1], [-0.1, 0.7, 0.5, 0.7]);
        assert_eq!(values[2], [2.0, 1.0, 2.0, 1.0]);
        assert_eq!(fracture_constants(0.0, 0, corners)[0], [0.0; 4]);
        assert_eq!(fracture_constants(1.0, 0, corners)[0], [0.0, 1.0, 0.0, 0.0]);
    }
    #[test]
    #[ignore = "requires both local game-data installations"]
    fn original_fracture_maps_decode_from_retail_and_decomp() {
        for path in ["D:/Games/Burnout Paradise", "D:/recomp/build/game_official"] {
            let inst = Install::open(std::path::Path::new(path)).unwrap();
            let map = load_fracture(&inst).unwrap();
            assert!(map.width >= 128 && map.height >= 128);
            assert!(map.rgba.chunks_exact(4).any(|p| p[0] != map.rgba[0]));
        }
    }
}

/// RenderParams drains every physics event before drawing: temporary deformation
/// relaxation must never erase an already recorded fracture. Repair clears the slot.
pub fn retain_fracture(current: &mut f32, amount: f32) {
    if amount.is_finite() {
        *current = current.max(amount).clamp(0.0, 1.0);
    }
}

#[cfg(test)]
mod live_fracture_tests {
    use super::*;
    #[test]
    fn short_impact_peak_survives_later_ticks_before_the_next_render() {
        let mut strength = 0.0;
        for amount in [0.01, 0.7, 0.03, 0.0] {
            retain_fracture(&mut strength, amount);
        }
        assert_eq!(strength, 0.7);
        retain_fracture(&mut strength, 1.2);
        assert_eq!(strength, 1.0);
        retain_fracture(&mut strength, f32::NAN);
        assert_eq!(strength, 1.0);
    }
}
