//! The game's native particles in the viewer: grinding and crash sparks, impact smoke, crash dust, tyre smoke and debris.
//! `bp_spark` flies them; this loads their textures and meshes and draws them.
//!
//! Decomp-derived (not clean-room): `SparkVertexBufferBuilder` / `SparkRenderer::Dispatch` for the sparks,
//! `SimpleParticleVertexBufferBuilder` for the puffs, `BrnDebrisRenderer` for the debris, and
//! `EffectsModule::ProcessRaceCarContacts` for what a scrape does.

use assets::Install;
use bp_spark::{
    CarStep, CrashFx, DebrisMesh, JumpFx, JumpInput, LandingDust, Owner, QuadCamera, ShowerFrame,
    SmokeLayer, SmokeSurface, SparkParams, SparkSystem, WheelSmoke,
};
use collision_bp::CollisionWorld;
use glam::{Mat3, Mat4, Vec3};
use renderer::scene::{MeshData, MeshMaterial, Scene, TextureData, Vertex};
use renderer::Renderer;
use std::collections::HashMap;

/// The key the spark streak texture is uploaded under (clear of the models' resource ids and of `fx.rs`' `1 << 40`).
pub const TEXTURE_KEY: u64 = (1 << 41) | 0x5350_4152;
const SIMPLE_KEY: u64 = (1 << 41) | 0x1000;
const DEBRIS_KEY: u64 = (1 << 41) | 0x2000;
/// Quads the spark ribbon mesh holds; sparks past this are not drawn that frame.
const MAX_QUADS: usize = 4096;
/// Puffs one simple-particle array draws per frame.
const MAX_PUFFS: usize = 768;
/// Debris pieces per shard shape and mesh (the mesh holds `SHARD_COPIES * 32` pieces).
const SHARD_COPIES: usize = 12;

/// Texture of each simple-particle array. The `nativeparticleparams` texture-name pointers do not resolve in the vault
/// reader, so this is read from the vault's string table (`fxspark`, `fxsmoke`, `surface_grass`, `_gravel`, `_sand`,
/// `_dirt`) and the arrays' colours (INFERRED, not authored data).
const SIMPLE_TEXTURE: [&str; 13] = [
    "",
    "fxsmoke",
    "fxsmoke",
    "fxsmoke",
    "surface_gravel",
    "surface_dirt",
    "surface_sand",
    "surface_grass",
    "fxsmoke",
    "surface_gravel",
    "surface_dirt",
    "surface_sand",
    "surface_grass",
];

/// What a surface does to a scraping car or a rolling wheel (`visualfxsurface`).
#[derive(Clone, Copy, Debug, Default)]
pub struct SurfaceSpark {
    pub enabled: bool,
    pub grinding: f32,
    pub spark: f32,
    pub smoke: SmokeSurface,
}

/// A surface id of the collision record's material tag (`(tag >> 4) & 0x3F` of the high half of its first word).
fn surface_id(props: u32) -> usize {
    ((props >> 20) & 0x3F) as usize
}

/// The effect settings of each surface id (`SURFACELIST.BIN`). An id with no record has none (the console reads a zeroed
/// default for it).
pub fn load_surfaces(inst: &Install) -> Vec<SurfaceSpark> {
    let fx = inst
        .file_index("SURFACELIST.BIN")
        .and_then(|f| {
            inst.ids_of_type(f, 0x1c)
                .ok()
                .and_then(|ids| ids.first().copied())
                .and_then(|id| inst.load(id, Some(f)).ok())
        })
        .map(|l| bp_vehicle::parse_surface_fx(&l.main))
        .unwrap_or_default();
    let layer = |l: bp_vehicle::SmokeLayerFx| SmokeLayer {
        enabled: l.enabled,
        skid_start: l.skid_start,
        array: l.particle_type,
        per_metre: l.per_metre,
        backward: l.backward,
        angular_scale: l.angular_scale,
    };
    let out: Vec<SurfaceSpark> = fx
        .iter()
        .map(|s| {
            s.map_or(SurfaceSpark::default(), |s| SurfaceSpark {
                enabled: s.sparks_enabled,
                grinding: s.grinding_scale,
                spark: s.spark_scale,
                smoke: SmokeSurface {
                    layers: [layer(s.smoke[0]), layer(s.smoke[1])],
                },
            })
        })
        .collect();
    tracing::info!(
        "sparks: {} surfaces, {} grind, {} smoke",
        out.len(),
        out.iter()
            .filter(|s| s.grinding > bp_spark::MIN_EFFECT_SCALE)
            .count(),
        out.iter()
            .filter(|s| s.smoke.layers.iter().any(|l| l.enabled))
            .count()
    );
    out
}

/// The effect settings of the surface under a contact (the collision record just behind the point).
pub fn surface_under(
    ground: &CollisionWorld,
    table: &[SurfaceSpark],
    point: Vec3,
    normal: Vec3,
) -> SurfaceSpark {
    let origin = point + normal * 0.15;
    ground
        .raycast(origin.to_array(), (-normal).to_array(), 0.5)
        .and_then(|h| table.get(surface_id(h.props)).copied())
        .unwrap_or_default()
}

/// One contact the car slid along, with the surface it slid on resolved.
#[derive(Clone, Copy, Debug)]
pub struct ScrapeFx {
    pub point: Vec3,
    pub normal: Vec3,
    pub velocity: Vec3,
    pub crashing: bool,
    pub surface: SurfaceSpark,
    pub ground_y: f32,
    pub dt: f32,
}

/// Find the surface under a contact and the ground below it.
pub fn resolve_scrape(
    ground: &CollisionWorld,
    table: &[SurfaceSpark],
    point: Vec3,
    normal: Vec3,
    velocity: Vec3,
    crashing: bool,
    dt: f32,
) -> ScrapeFx {
    let surface = surface_under(ground, table, point, normal);
    let ground_y = ground
        .raycast([point.x, point.y + 0.3, point.z], [0.0, -1.0, 0.0], 3.0)
        .map_or(point.y, |h| h.point[1]);
    ScrapeFx {
        point,
        normal,
        velocity,
        crashing,
        surface,
        ground_y,
        dt,
    }
}

/// A step of a crashing car: its motion (for the trail) and the contact it is in, if any.
#[derive(Clone, Copy, Debug)]
pub struct CrashStepFx {
    pub step: CarStep,
    pub contact: Option<(Vec3, Vec3)>,
    /// Whose parameter set shapes the shower: the player's, or a rival's (`Owner::Ai`).
    pub owner: Owner,
}

/// The soft streak used when the retail texture can't be found: bright at the head (u = 0), fading to the tail, soft
/// across.
fn streak_texture() -> TextureData {
    let (w, h) = (64u32, 8u32);
    let mut rgba = Vec::with_capacity((w * h * 4) as usize);
    for y in 0..h {
        let across = 1.0 - ((y as f32 + 0.5) / h as f32 * 2.0 - 1.0).abs();
        for x in 0..w {
            let along = 1.0 - x as f32 / (w - 1) as f32;
            let a = (along * across.sqrt() * 255.0) as u8;
            rgba.extend_from_slice(&[255, 255, 255, a]);
        }
    }
    TextureData {
        width: w,
        height: h,
        rgba,
    }
}

/// A soft round puff, for when a smoke texture can't be found.
fn puff_texture() -> TextureData {
    let n = 32u32;
    let mut rgba = Vec::new();
    for y in 0..n {
        for x in 0..n {
            let (dx, dy) = (
                (x as f32 + 0.5) / n as f32 * 2.0 - 1.0,
                (y as f32 + 0.5) / n as f32 * 2.0 - 1.0,
            );
            let a = (1.0 - (dx * dx + dy * dy).sqrt()).clamp(0.0, 1.0);
            rgba.extend_from_slice(&[255, 255, 255, (a * a * 255.0) as u8]);
        }
    }
    TextureData {
        width: n,
        height: n,
        rgba,
    }
}

fn white_texture() -> TextureData {
    TextureData {
        width: 1,
        height: 1,
        rgba: vec![255; 4],
    }
}

/// The textures of `PARTICLES.BUNDLE` by name (through its name map).
fn named_texture(inst: &Install, names: &[(u32, String)], name: &str) -> Option<TextureData> {
    let file = inst.file_index("PARTICLES.BUNDLE")?;
    let want = bp_lion::hash_string(name);
    let (_, path) = names.iter().find(|(h, _)| *h == want)?;
    crate::fx::decode_texture(inst, file, bp_lion::texture_id(path) as u64).ok()
}

/// A debris mesh collection on the GPU: its shards, the texture it uses and the mesh once built.
struct DebrisGpu {
    mesh: DebrisMesh,
    key: u64,
    mesh_id: Option<usize>,
    /// Vertices each piece slot reserves (the largest shard).
    stride: usize,
}

impl DebrisGpu {
    fn slots(&self) -> usize {
        SHARD_COPIES * bp_spark::SHARDS
    }

    fn mesh_data(&self) -> MeshData {
        let mut indices = Vec::new();
        for slot in 0..self.slots() {
            let shard = &self.mesh.shards[slot % bp_spark::SHARDS];
            let base = (slot * self.stride) as u32;
            indices.extend(shard.indices.iter().map(|&i| base + i as u32));
        }
        let blank = Vertex {
            pos: [0.0; 3],
            nrm: [0.0, 1.0, 0.0],
            uv: [0.0; 2],
            color: [0; 4],
            uv1: [0.0; 2],
            tan: [0.0; 3],
            bone: [0; 4],
            bone_w: [0; 4],
        };
        MeshData {
            vertices: vec![blank; self.slots() * self.stride],
            indices,
            slots: [Some(self.key), None, None, None],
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
        }
    }
}

/// The sparks and the crash particles: simulation, textures and meshes.
pub struct SparkFx {
    pub sys: SparkSystem,
    pub crash: Option<CrashFx>,
    jump: JumpFx,
    eye: Vec3,
    ribbon_mesh: Option<usize>,
    uploads: Vec<(u64, TextureData)>,
    simple_mesh: HashMap<usize, usize>,
    debris: Vec<DebrisGpu>,
}

/// CPU simulation state snapshot of all sparks, crash smoke, tyre smoke, and crash debris.
#[derive(Clone)]
pub struct SparkFxSnapshot {
    sys: SparkSystem,
    crash: Option<CrashFx>,
    jump: JumpFx,
}

impl SparkFxSnapshot {
    #[cfg(test)]
    pub fn from_parts(sys: SparkSystem, crash: Option<CrashFx>, jump: JumpFx) -> Self {
        Self { sys, crash, jump }
    }
}

impl SparkFx {
    pub fn snapshot(&self) -> SparkFxSnapshot {
        SparkFxSnapshot {
            sys: self.sys.clone(),
            crash: self.crash.clone(),
            jump: self.jump.clone(),
        }
    }

    pub fn restore(&mut self, snap: &SparkFxSnapshot) {
        self.sys = snap.sys.clone();
        self.crash = snap.crash.clone();
        self.jump = snap.jump.clone();
    }

    /// Smoothly interpolate sparks, crash smoke, and metal/paint debris between snapshots `a` and `b`
    /// (`alpha` in 0..1). Because `SparkSystem` and `SimpleSystem` evaluate analytically from `time`,
    /// advancing `time` smoothly gives true 60/120 fps motion in bullet-time with zero heap churn!
    pub fn restore_interpolated(
        &mut self,
        a: &SparkFxSnapshot,
        b: &SparkFxSnapshot,
        alpha: f32,
        pair_changed: bool,
    ) {
        let t = alpha.clamp(0.0, 1.0);
        if pair_changed {
            // Load the later snapshot's particle lists so particles spawned in `b` stay alive as `time` rewinds.
            self.sys = b.sys.clone();
            self.crash = b.crash.clone();
            self.jump = b.jump.clone();
        }
        // Smooth analytic time interpolation drives every spark streak and smoke puff at native FPS!
        self.sys.time = a.sys.time + (b.sys.time - a.sys.time) * t;
        if let (Some(dst), Some(ca), Some(cb)) = (&mut self.crash, &a.crash, &b.crash) {
            dst.time = ca.time + (cb.time - ca.time) * t;
            dst.debris.blend_from(&ca.debris, &cb.debris, t);
        }
    }

    pub fn load(inst: &Install, seed: u32) -> Self {
        let data = std::fs::read(inst.root.join("POSTFX").join("POSTFXVAULT.BIN"))
            .ok()
            .and_then(|d| bp_spark::load_particle_data(&d));
        if data.is_none() {
            tracing::warn!("sparks: POSTFXVAULT.BIN particle collections missing, using the shared spark defaults and no crash particles");
        }
        let sparks = data.as_ref().map_or_else(
            || std::array::from_fn(|_| SparkParams::default()),
            |d| d.sparks.clone(),
        );
        let mut uploads = Vec::new();
        let names = inst
            .file_index("PARTICLES.BUNDLE")
            .and_then(|f| {
                inst.ids_of_type(f, 0x1000b)
                    .ok()
                    .and_then(|ids| ids.first().copied())
                    .and_then(|id| inst.load(id, Some(f)).ok())
            })
            .map(|l| bp_lion::parse_texture_names(&l.main))
            .unwrap_or_default();
        // the spark streak
        let streak = named_texture(inst, &names, "fxspark");
        if streak.is_none() {
            tracing::warn!("sparks: fxspark texture not found, drawing a generated streak");
        }
        uploads.push((TEXTURE_KEY, streak.unwrap_or_else(streak_texture)));
        let mut debris = Vec::new();
        if data.is_some() {
            // one texture per distinct name of the simple arrays
            let mut seen: HashMap<&str, u64> = HashMap::new();
            for (i, name) in SIMPLE_TEXTURE.iter().enumerate().skip(1) {
                if !seen.contains_key(name) {
                    let key = SIMPLE_KEY + i as u64;
                    uploads.push((
                        key,
                        named_texture(inst, &names, name).unwrap_or_else(|| {
                            tracing::warn!(
                                "sparks: texture {name} not found, drawing a generated puff"
                            );
                            puff_texture()
                        }),
                    ));
                    seen.insert(name, key);
                }
            }
            if let Some(file) = inst.file_index("PARTICLES.BUNDLE") {
                // the presets index the collections as low resolution, high resolution, glass; the bundle lists them by id
                let mut found = Vec::new();
                for id in inst.ids_of_type(file, 0x10019).unwrap_or_default() {
                    let Ok(l) = inst.load(id, Some(file)) else {
                        continue;
                    };
                    let Some(mesh) = DebrisMesh::parse(&l.main, &l.gfx) else {
                        continue;
                    };
                    let rank = match mesh.texture.to_ascii_lowercase().as_str() {
                        "white" => 0,
                        "highres_debris" => 1,
                        _ => 2,
                    };
                    found.push((rank, mesh));
                }
                found.sort_by_key(|(rank, _)| *rank);
                for (rank, mesh) in found {
                    let key = DEBRIS_KEY + rank as u64;
                    let texture = if mesh.texture.eq_ignore_ascii_case("white") {
                        white_texture()
                    } else {
                        named_texture(inst, &names, &mesh.texture).unwrap_or_else(white_texture)
                    };
                    uploads.push((key, texture));
                    let stride = mesh
                        .shards
                        .iter()
                        .map(|s| s.positions.len())
                        .max()
                        .unwrap_or(0);
                    debris.push(DebrisGpu {
                        mesh,
                        key,
                        mesh_id: None,
                        stride,
                    });
                }
            }
            tracing::info!(
                "crash particles: {} debris meshes, {} textures",
                debris.len(),
                uploads.len()
            );
        }
        let crash = data.as_ref().map(|d| CrashFx::new(d, seed ^ 0x5eed));
        Self {
            sys: SparkSystem::new(sparks, seed),
            crash,
            jump: JumpFx::default(),
            eye: Vec3::ZERO,
            ribbon_mesh: None,
            uploads,
            simple_mesh: HashMap::new(),
            debris,
        }
    }

    /// Advances everything by `dt`; the debris bounce off `ground`.
    pub fn update(&mut self, dt: f32, ground: Option<&CollisionWorld>) {
        self.sys.update(dt);
        if let Some(fx) = &mut self.crash {
            let mut collide = |from: Vec3, to: Vec3| -> Option<(f32, Vec3)> {
                let d = to - from;
                let len = d.length();
                if len < 1e-5 {
                    return None;
                }
                ground?
                    .raycast(from.to_array(), (d / len).to_array(), len)
                    .map(|h| (h.t / len, Vec3::from(h.normal)))
            };
            fx.update(dt, &mut collide);
        }
    }

    /// A car slid along a contact: grinding sparks while it drives, the crash shower while it crashes.
    pub fn scrape(&mut self, s: &ScrapeFx) {
        if s.crashing {
            self.sys.crash_contact(
                s.point,
                s.normal,
                s.velocity,
                s.surface.enabled,
                s.surface.grinding,
                s.ground_y,
            );
        } else {
            self.sys.world_grinding(
                s.dt,
                s.point,
                s.normal,
                s.velocity,
                s.surface.grinding,
                s.ground_y,
            );
        }
    }

    /// A crashing car's step: the trail it sheds and the burst and dust of its contact.
    pub fn crash_step(&mut self, c: &CrashStepFx) {
        let Some(fx) = &mut self.crash else { return };
        fx.crash_trail(&c.step, c.owner);
        if let Some((point, normal)) = c.contact {
            fx.crash_contact(&c.step, point, normal, true, self.eye, c.owner);
        }
    }

    /// The tyre smoke of one wheel for one step.
    pub fn wheel_smoke(&mut self, w: &WheelSmoke) {
        if let Some(fx) = &mut self.crash {
            fx.wheel_smoke(w);
        }
    }

    /// One step of the jump-landing state machine; returns the landing dust clouds to start.
    pub fn jump(&mut self, input: &JumpInput) -> Vec<LandingDust> {
        match &mut self.crash {
            Some(fx) => self.jump.tick(input, &mut self.sys, fx),
            None => Vec::new(),
        }
    }

    /// A Showtime bounce off a car at `point`: the debris burst and the glass pane, a wide spark shower; returns the
    /// contact frame for the explosion effect.
    pub fn showtime_bounce(&mut self, point: Vec3, velocity: Vec3, colour: [f32; 4]) -> Mat4 {
        let Some(fx) = &mut self.crash else {
            return Mat4::from_translation(point);
        };
        let (x, y, z) = fx.showtime_bounce(point, velocity, colour, self.eye);
        let count = 150 + (self.sys.rng.float() * 150.0) as u32;
        let size = self.sys.rng.float();
        self.sys.shower(
            &bp_spark::SHOWTIME_BOUNCE,
            size,
            ShowerFrame {
                x,
                y,
                z,
                origin: point,
            },
            velocity,
            -1000.0,
            count,
        );
        Mat4::from_cols(
            x.extend(0.0),
            y.extend(0.0),
            z.extend(0.0),
            point.extend(1.0),
        )
    }

    /// Two cars grinding: the sparks of `HandleVehicleVehicleSparks`.
    pub fn vehicle_grinding(
        &mut self,
        dt: f32,
        point: Vec3,
        car_velocity: Vec3,
        other_velocity: Vec3,
        ground_y: f32,
    ) {
        self.sys
            .vehicle_grinding(dt, point, car_velocity, other_velocity, ground_y);
    }

    fn vertex(p: Vec3, nrm: Vec3, uv: [f32; 2], c: [u8; 4]) -> Vertex {
        Vertex {
            pos: p.to_array(),
            nrm: nrm.to_array(),
            uv,
            color: c,
            uv1: [0.0, 0.0],
            tan: [0.0; 3],
            bone: [0; 4],
            bone_w: [0; 4],
        }
    }

    /// The quads of every spark streak, padded with degenerate ones to the mesh's fixed size.
    /// The live streak quads (four vertices each, at most `MAX_QUADS`).
    fn ribbon_vertices(&self) -> Vec<Vertex> {
        let mut out = Vec::with_capacity(MAX_QUADS * 4);
        'ribbons: for r in self.sys.ribbons(1.0, 1.0) {
            for w in r.edges.windows(2) {
                if out.len() >= MAX_QUADS * 4 {
                    break 'ribbons;
                }
                let ((a0, b0, u0), (a1, b1, u1)) = (w[0], w[1]);
                out.push(Self::vertex(a0, Vec3::Y, [u0, 0.0], r.colour));
                out.push(Self::vertex(b0, Vec3::Y, [u0, 1.0], r.colour));
                out.push(Self::vertex(b1, Vec3::Y, [u1, 1.0], r.colour));
                out.push(Self::vertex(a1, Vec3::Y, [u1, 0.0], r.colour));
            }
        }
        out
    }

    /// `live` padded with degenerate quads to `quads` quads (the capacity a particle mesh is created with).
    fn padded(mut live: Vec<Vertex>, quads: usize) -> Vec<Vertex> {
        live.resize(quads * 4, Self::vertex(Vec3::ZERO, Vec3::Y, [0.0, 0.0], [0; 4]));
        live
    }

    /// Both windings of every quad, so the streaks and puffs show from either side.
    fn quad_indices(quads: usize) -> Vec<u32> {
        let mut indices = Vec::with_capacity(quads * 12);
        for q in 0..quads as u32 {
            let b = q * 4;
            indices.extend_from_slice(&[
                b,
                b + 1,
                b + 2,
                b,
                b + 2,
                b + 3,
                b,
                b + 2,
                b + 1,
                b,
                b + 3,
                b + 2,
            ]);
        }
        indices
    }

    fn fx_mesh(
        vertices: Vec<Vertex>,
        indices: Vec<u32>,
        key: u64,
        additive: bool,
        soft: bool,
    ) -> MeshData {
        MeshData {
            vertices,
            indices,
            slots: [Some(key), None, None, None],
            cutout: false,
            blend: true,
            detail: false,
            tint: false,
            material: MeshMaterial {
                additive,
                fx: true,
                soft_particle: soft,
                ..MeshMaterial::default()
            },
            technique: None,
            material_values: Vec::new(),
            gpu_damage: false,
            tech_textures: [None; renderer::scene::TECH_TEXTURES],
        }
    }

    /// Records where the camera is and which way it faces for the frame's motion blur.
    pub fn record_camera(&mut self, eye: Vec3, rot: Mat3) {
        self.eye = eye;
        self.sys.record_camera(eye, rot);
    }

    /// Records the camera and pushes everything that is alive. `push` queues a mesh for the main pass.
    pub fn render(
        &mut self,
        scene: &mut Scene,
        r: &Renderer,
        push: &mut dyn FnMut(usize),
        vp: Mat4,
        cam: Vec3,
        main: bool,
    ) {
        for (key, tex) in self.uploads.drain(..) {
            if !scene.has_texture(key) {
                scene.add_texture(r, key, &tex);
            }
        }
        let (row0, row1, row3) = (
            vp.row(0).truncate(),
            vp.row(1).truncate(),
            vp.row(3).truncate(),
        );
        let (right, up, forward) = (
            row0.normalize_or_zero(),
            row1.normalize_or_zero(),
            row3.normalize_or_zero(),
        );
        if main {
            self.record_camera(cam, Mat3::from_cols(right, up, forward).transpose());
        }

        if self.sys.live() > 0 {
            if self.ribbon_mesh.is_none() {
                let data = Self::fx_mesh(
                    Self::padded(Vec::new(), MAX_QUADS),
                    Self::quad_indices(MAX_QUADS),
                    TEXTURE_KEY,
                    true,
                    false,
                );
                self.ribbon_mesh = Some(scene.add_mesh(r, &data));
            }
            if let Some(m) = self.ribbon_mesh {
                // only the live quads go up and are drawn (12 indices a quad: both windings)
                let live = self.ribbon_vertices();
                scene.update_mesh_prefix(r, m, &live, (live.len() / 4 * 12) as u32);
                if !live.is_empty() {
                    push(m);
                }
            }
        }

        let Some(fx) = &self.crash else { return };
        let camera = QuadCamera {
            eye: cam,
            right,
            up,
            forward,
            cot_h: row0.length(),
            cot_v: row1.length(),
            near: 0.3,
            far: 2000.0,
        };
        for batch in fx.simple.batches(fx.time, 1.0, &camera) {
            let mut quads = batch.quads;
            // back to front
            quads.sort_by(|a, b| {
                let d = |q: &bp_spark::Quad| (q.corners[0] - cam).length_squared();
                d(b).total_cmp(&d(a))
            });
            let mut vertices = Vec::with_capacity(MAX_PUFFS * 4);
            for q in quads.iter().take(MAX_PUFFS) {
                for k in 0..4 {
                    vertices.push(Self::vertex(q.corners[k], Vec3::Y, q.uv[k], q.colours[k]));
                }
            }
            let key = SIMPLE_KEY + batch.array as u64;
            let key = SIMPLE_TEXTURE
                .iter()
                .position(|n| *n == SIMPLE_TEXTURE[batch.array])
                .map_or(key, |first| SIMPLE_KEY + first as u64);
            let id = match self.simple_mesh.get(&batch.array) {
                Some(&id) => id,
                None => {
                    let id = scene.add_mesh(
                        r,
                        &Self::fx_mesh(
                            Self::padded(Vec::new(), MAX_PUFFS),
                            Self::quad_indices(MAX_PUFFS),
                            key,
                            batch.additive,
                            true,
                        ),
                    );
                    self.simple_mesh.insert(batch.array, id);
                    id
                }
            };
            scene.update_mesh_prefix(r, id, &vertices, (vertices.len() / 4 * 12) as u32);
            if !vertices.is_empty() {
                push(id);
            }
        }

        // debris: pieces sorted into the slots of their shard
        const SUN: Vec3 = Vec3::new(0.4, 0.8, 0.3);
        let sun = SUN.normalize();
        for g in &mut self.debris {
            let (mesh_index, slots) = (g.key - DEBRIS_KEY, g.slots());
            let mut vertices: Option<Vec<Vertex>> = None;
            let mut used = vec![0usize; bp_spark::SHARDS];
            for (kind, array) in fx.debris.arrays.iter().enumerate() {
                if debris_mesh_of(kind) as u64 != mesh_index {
                    continue;
                }
                for d in array.draws(fx.time, true) {
                    let copy = used[d.shard];
                    if copy >= SHARD_COPIES {
                        continue;
                    }
                    used[d.shard] += 1;
                    let slot = copy * bp_spark::SHARDS + d.shard;
                    let out = vertices.get_or_insert_with(|| {
                        vec![Self::vertex(Vec3::ZERO, Vec3::Y, [0.0; 2], [0; 4]); slots * g.stride]
                    });
                    let shard = &g.mesh.shards[d.shard];
                    for (v, ((p, n), uv)) in shard
                        .positions
                        .iter()
                        .zip(&shard.normals)
                        .zip(&shard.uvs)
                        .enumerate()
                    {
                        let world_n = (d.axes * *n).normalize_or_zero();
                        let shade = 0.45 + 0.55 * world_n.dot(sun).max(0.0);
                        let c = [
                            (d.colour[0] * shade).clamp(0.0, 1.0),
                            (d.colour[1] * shade).clamp(0.0, 1.0),
                            (d.colour[2] * shade).clamp(0.0, 1.0),
                            d.colour[3].clamp(0.0, 1.0),
                        ]
                        .map(|x| (x * 255.0) as u8);
                        out[slot * g.stride + v] =
                            Self::vertex(d.axes * *p + d.pos, world_n, *uv, c);
                    }
                }
            }
            let Some(mut vertices) = vertices else { continue };
            let id = match g.mesh_id {
                Some(id) => id,
                None => {
                    let id = scene.add_mesh(r, &g.mesh_data());
                    g.mesh_id = Some(id);
                    id
                }
            };
            // the slots are laid out one after another (`DebrisGroup::mesh_data`): upload and draw up to the last used
            let last = (0..slots).rev().find(|&slot| used[slot % bp_spark::SHARDS] > slot / bp_spark::SHARDS);
            let Some(last) = last else { continue };
            vertices.truncate((last + 1) * g.stride);
            let indices: usize = (0..=last).map(|slot| g.mesh.shards[slot % bp_spark::SHARDS].indices.len()).sum();
            scene.update_mesh_prefix(r, id, &vertices, indices as u32);
            push(id);
        }
    }
}

/// Which debris mesh collection an array draws: the first three arrays the low-resolution chips, high detail the large
/// ones, glass the glass chunks. The collections are loaded in resource order, so this is matched by name below.
fn debris_mesh_of(kind: usize) -> usize {
    bp_spark::debris::PRESETS[kind].mesh
}
