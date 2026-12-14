//! Particle effects on the car, played with the game's own effect files (`PARTICLES.BUNDLE`, see `bp_lion`) and driven
//! by the state machine of `BrnEffects::BoostStateMachine`:
//!
//! - **exhaust smoke**: while the engine runs and the car is slower than 13.4 mph an `ExhaustSmoke` effect plays at each
//!   of the car's four boost nozzles (`ETagPointType` 41..44), its layers blended by how fast the car moves
//!   (`clamp(max(speed, wheel surface speed) * 0.0746)`); above that speed, or after a crash, it fades out (the blend runs
//!   up to 1 in a second, then the effects stop);
//! - **boost flames**: while the car boosts the boost effect of its type (`BoostYellow` / `BoostRed` / `BoostGreen`)
//!   plays at the same nozzles, its two layers blended by the boost left (`1 - smoothstep(boost, 3, 6)`: a full bar burns
//!   hard, the last of it sputters); when the boost ends the nozzles are switched off for 0.75 s and the flames die out.

use anyhow::{Context, Result};
use assets::Install;
use bp_lion::sim::{Emitter, Locator, Sprite};
use bp_lion::Effect;
use glam::{Mat3, Mat4, Vec3};
use renderer::scene::{MeshData, MeshMaterial, TextureData, Vertex};
use std::collections::HashMap;
use std::rc::Rc;

pub const EXHAUST_SMOKE: &str =
    "gamedb://burnout5/Burnout/Effects/ExhaustSmoke.lef.BurnoutFXLionEffectFile?ID=323059";
pub const BOOST_EFFECTS: [&str; 3] = [
    "gamedb://burnout5/Burnout/Effects/BoostYellow.lef.BurnoutFXLionEffectFile?ID=560104",
    "gamedb://burnout5/Burnout/Effects/BoostRed.lef.BurnoutFXLionEffectFile?ID=559640",
    "gamedb://burnout5/Burnout/Effects/BoostGreen.lef.BurnoutFXLionEffectFile?ID=560102",
];
pub const BOOST_RECHARGE: &str =
    "gamedb://burnout5/Burnout/Effects/BoostRecharge.lef.BurnoutFXLionEffectFile?ID=321336";
/// How long the pop state lasts (`OnChangeState`, `mTime = 0.5`).
const POP_TIME: f32 = 0.5;
/// Texture keys of the effect bundle live above this, clear of the models' (which are resource ids).
const TEXTURE_KEY_BASE: u64 = 1 << 40;
/// Sprites one emitter's mesh holds.
pub const MAX_SPRITES: usize = 256;
/// The smoke runs below this speed, mph (`KF_EXHAUST_MAX_VEHICLE_SPEED`, compared with the car's speed in mph).
const EXHAUST_MAX_MPH: f32 = 13.4112;
/// `KF_EXHAUST_SMOKE_SPEED_SCALE`.
const SPEED_SCALE: f32 = 0.074_564_546;
/// How long the flames take to die out after a boost (`OnChangeState`, `mTime = 0.75`).
const BOOST_STOP_TIME: f32 = 0.75;
/// The boost-bar range over which the flames' layers blend (`KF_BOOST_TRANSITION_MIN/MAX_DEFAULT`).
const BOOST_BLEND_MIN: f32 = 3.0;
const BOOST_BLEND_MAX: f32 = 6.0;

/// `cParticleMaterial::eBlendMode` values that add the colour to what is behind.
fn is_additive(mode: u8) -> bool {
    matches!(mode, 6 | 7 | 11 | 12 | 20 | 21 | 25)
}

/// An effect read from `PARTICLES.BUNDLE` with the textures of its emitters decoded.
pub struct LoadedEffect {
    pub effect: Effect,
    /// By lower-cased texture name: the key it is uploaded under and its pixels.
    pub textures: HashMap<String, (u64, Rc<TextureData>)>,
}

pub(crate) fn decode_texture(inst: &Install, file: u32, id: u64) -> Result<TextureData> {
    let t = inst
        .load(id, Some(file))
        .with_context(|| format!("texture {id:#x}"))?;
    let h =
        bp_texture::TextureHeader::parse(&t.main).map_err(|e| anyhow::anyhow!("{id:#x}: {e}"))?;
    let rgba = h
        .decode_mip0(&t.gfx)
        .map_err(|e| anyhow::anyhow!("{id:#x}: {e}"))?;
    Ok(TextureData {
        width: h.width,
        height: h.height,
        rgba,
    })
}

/// Read the effect named by `path` and the textures its emitters use.
pub fn load_effect(inst: &Install, path: &str) -> Result<LoadedEffect> {
    let file = inst
        .file_index("PARTICLES.BUNDLE")
        .context("PARTICLES.BUNDLE missing")?;
    let id = bp_lion::hash_string(path) as u64;
    let res = inst
        .load(id, Some(file))
        .with_context(|| format!("effect {path} not in the bundle"))?;
    let effect = Effect::parse(&res.main).map_err(|e| anyhow::anyhow!("{path}: {e}"))?;
    let names_id = *inst
        .ids_of_type(file, 0x1000b)?
        .first()
        .context("no texture name map")?;
    let names = bp_lion::parse_texture_names(&inst.load(names_id, Some(file))?.main);
    let mut textures = HashMap::new();
    for d in &effect.descriptors {
        if std::env::var_os("BP_FX_LOG").is_some() {
            let m = &d.material;
            tracing::info!("fx material {path}: {} tex {} flags {:#x} blend {} ztest {} alphatest {}/{} shape {} dflags {:#x}", d.name, m.texture, m.flags, m.blend_mode, m.z_test_mode, m.alpha_test_mode, m.alpha_test_value, d.shape, d.flags);
        }
        let name = d.material.texture.to_ascii_lowercase();
        if textures.contains_key(&name) {
            continue;
        }
        let want = bp_lion::hash_string(&name);
        let tex_path = names
            .iter()
            .find(|(h, _)| *h == want)
            .map(|(_, p)| p.clone())
            .with_context(|| format!("texture {name} not in the name map"))?;
        let tex_id = bp_lion::texture_id(&tex_path) as u64;
        textures.insert(
            name,
            (
                TEXTURE_KEY_BASE | tex_id,
                Rc::new(decode_texture(inst, file, tex_id)?),
            ),
        );
    }
    Ok(LoadedEffect { effect, textures })
}

/// The car as the effects see it.
#[derive(Debug, Clone, Copy, Default)]
pub struct CarState {
    pub pos: Vec3,
    pub rot: Mat3,
    pub lin: Vec3,
    pub ang: Vec3,
    pub speed_mph: f32,
    /// The largest wheel surface speed, m/s.
    pub wheel_speed: f32,
    pub crashing: bool,
    pub boosting: bool,
    /// The boost left, in the bar's units, and the kind of boost (0 danger, 1 aggression, 2 stunt).
    pub boost_amount: f32,
    pub boost_type: usize,
    /// An exhaust pop happened this frame, with its intensity (0..1): the engine sound's sweeteners post it.
    pub pop: Option<f32>,
}

/// One emitter of an effect, at every nozzle.
struct Layer {
    emitters: Vec<Emitter>,
    texture_key: u64,
    atlas: (u32, u32),
    additive: bool,
    tilt: bool,
    mesh: Option<usize>,
}

/// An effect instance: its emitters at the car's nozzles.
pub struct Instance {
    layers: Vec<Layer>,
    textures: Vec<(u64, Rc<TextureData>)>,
}

impl Instance {
    fn new(loaded: &LoadedEffect, nozzles: &[(Vec3, Mat3)], seed: u64) -> Self {
        let at = Locator {
            matrix: Mat4::IDENTITY,
            velocity: Vec3::ZERO,
        };
        let mut layers = Vec::new();
        let mut textures: Vec<(u64, Rc<TextureData>)> = Vec::new();
        for (k, d) in loaded.effect.descriptors.iter().enumerate() {
            let (key, tex) = &loaded.textures[&d.material.texture.to_ascii_lowercase()];
            if !textures.iter().any(|(k2, _)| k2 == key) {
                textures.push((*key, tex.clone()));
            }
            let emitters = (0..nozzles.len())
                .map(|i| Emitter::new(d.clone(), seed + (k * 16 + i) as u64, at))
                .collect();
            let m = &d.material;
            let atlas = if m.flags & bp_lion::sim::MULTIFRAME != 0 {
                (m.x_frames, m.y_frames)
            } else {
                (1, 1)
            };
            layers.push(Layer {
                emitters,
                texture_key: *key,
                atlas,
                additive: is_additive(m.blend_mode),
                tilt: matches!(d.shape, 3 | 6),
                mesh: None,
            });
        }
        Instance { layers, textures }
    }

    /// Start the effect again at the nozzles (`StartEffects`).
    fn restart(&mut self, locators: &[Locator], blend: f32) {
        for l in &mut self.layers {
            for (e, loc) in l.emitters.iter_mut().zip(locators) {
                e.restart(*loc, blend);
            }
        }
    }

    fn update(&mut self, dt: f32, locators: &[Locator], blend: f32, emitting: bool) {
        for l in &mut self.layers {
            for (e, loc) in l.emitters.iter_mut().zip(locators) {
                e.update(dt, *loc, blend, emitting);
            }
        }
    }

    #[cfg(test)]
    fn live(&self) -> usize {
        self.layers
            .iter()
            .map(|l| l.emitters.iter().map(|e| e.live()).sum::<usize>())
            .sum()
    }

    /// The textures this instance needs, once.
    pub fn take_textures(&mut self) -> Vec<(u64, Rc<TextureData>)> {
        std::mem::take(&mut self.textures)
    }

    pub fn layers_mut(&mut self) -> impl Iterator<Item = LayerRef<'_>> {
        self.layers.iter_mut().map(|l| LayerRef { l })
    }

    pub fn snapshot(&self) -> InstanceSnapshot {
        InstanceSnapshot {
            layers: self.layers.iter().map(|l| l.emitters.clone()).collect(),
        }
    }

    pub fn restore(&mut self, snap: &InstanceSnapshot) {
        for (l, saved) in self.layers.iter_mut().zip(&snap.layers) {
            l.emitters = saved.clone();
        }
    }
}

#[derive(Clone)]
pub struct InstanceSnapshot {
    layers: Vec<Vec<Emitter>>,
}

#[derive(Clone)]
pub struct GlassSlotSnapshot {
    instance: InstanceSnapshot,
    local: Mat4,
    locator: Locator,
    elapsed: f32,
    active: bool,
}

#[derive(Clone)]
pub struct GlassFxSnapshot {
    slots: Vec<GlassSlotSnapshot>,
    next: usize,
    random: bp_lion::sim::Rng,
}

#[derive(Clone)]
pub struct DustSlotSnapshot {
    instance: InstanceSnapshot,
    locator: Locator,
    elapsed: f32,
    active: bool,
}

#[derive(Clone)]
pub struct DustFxSnapshot {
    slots: Vec<DustSlotSnapshot>,
    next: usize,
}

#[derive(Clone)]
pub struct CarFxSnapshot {
    smoke: InstanceSnapshot,
    boost: Vec<InstanceSnapshot>,
    recharge: InstanceSnapshot,
    state: State,
    blend: f32,
    timer: f32,
    boost_type: usize,
}

/// Retail glass shatter. HandleGlassSmashEventsForAllCars @0x82297420 and
/// BrnEffectsGlassManager @0x82295D50: eight round-robin slots, one second of emission.
pub const GLASS_SHATTER: &str =
    "gamedb://burnout5/Burnout/Effects/Glass_shattering.lef.BurnoutFXLionEffectFile?ID=507406";
const GLASS_SLOTS: usize = 8;
struct GlassSlot {
    instance: Instance,
    local: Mat4,
    locator: Locator,
    elapsed: f32,
    active: bool,
}
pub struct GlassFx {
    slots: [GlassSlot; GLASS_SLOTS],
    next: usize,
    random: bp_lion::sim::Rng,
}

impl GlassFx {
    pub fn snapshot(&self) -> GlassFxSnapshot {
        GlassFxSnapshot {
            slots: self
                .slots
                .iter()
                .map(|s| GlassSlotSnapshot {
                    instance: s.instance.snapshot(),
                    local: s.local,
                    locator: s.locator,
                    elapsed: s.elapsed,
                    active: s.active,
                })
                .collect(),
            next: self.next,
            random: self.random.clone(),
        }
    }

    pub fn restore(&mut self, snap: &GlassFxSnapshot) {
        for (dst, src) in self.slots.iter_mut().zip(&snap.slots) {
            dst.instance.restore(&src.instance);
            dst.local = src.local;
            dst.locator = src.locator;
            dst.elapsed = src.elapsed;
            dst.active = src.active;
        }
        self.next = snap.next;
        self.random = snap.random.clone();
    }
}

/// Triangle-area count and placements along the pane's longer midline, from the source.
pub fn glass_placements(corners: [Vec3; 4]) -> Vec<Vec3> {
    let [a, b, c, d] = corners;
    if !corners.iter().all(|p| p.is_finite()) {
        return Vec::new();
    }
    let ca = c - a;
    let area = ((b - a).cross(ca).length() + ca.cross(d - a).length()) * 0.5;
    let n = ((area * 3.0).min(3.0) + 0.5).floor() as usize;
    if n == 0 {
        return Vec::new();
    }
    let mid_a = (ca - (d - b)) * 0.5;
    let mid_b = (ca + (d - b)) * 0.5;
    let (long, edge) = if mid_a.length_squared() > mid_b.length_squared() {
        (mid_a, d - a)
    } else {
        (mid_b, b - a)
    };
    let step = long / n as f32;
    (0..n)
        .map(|i| a + (edge + step) * 0.5 + step * i as f32)
        .collect()
}

impl GlassFx {
    pub fn new(loaded: &LoadedEffect) -> Self {
        Self {
            slots: std::array::from_fn(|i| GlassSlot {
                instance: Instance::new(
                    loaded,
                    &[(Vec3::ZERO, Mat3::IDENTITY)],
                    0x61A55 + i as u64 * 256,
                ),
                local: Mat4::IDENTITY,
                locator: Locator {
                    matrix: Mat4::IDENTITY,
                    velocity: Vec3::ZERO,
                },
                elapsed: 0.0,
                active: false,
            }),
            next: 0,
            random: bp_lion::sim::Rng::new(0x61A55),
        }
    }

    pub fn fire(&mut self, event: &bp_deform::parts::GlassEvent) {
        if event.state != bp_deform::parts::GlassState::Smashed || event.suppress_smash {
            return;
        }
        if !event.vehicle.is_finite() || event.vehicle.determinant().abs() < 1e-8 {
            return;
        }
        let normal = event.normal.normalize_or_zero();
        if normal == Vec3::ZERO || !normal.is_finite() {
            return;
        }
        // PC guard for horizontal roof panes: the source up x normal has no zero guard.
        let x = if normal.y.abs() > 0.999 {
            Vec3::X.cross(normal)
        } else {
            Vec3::Y.cross(normal)
        }
        .normalize();
        let y = normal.cross(x);
        let positions = glass_placements(event.corners);
        tracing::info!(
            "glass shatter pane {}: {} authored effects",
            event.pane,
            positions.len()
        );
        for pos in positions {
            let angle = self.random.unit().mul_add(6.28, -3.14);
            let (sn, cs) = angle.sin_cos();
            let matrix = Mat4::from_cols(
                (x * cs + y * sn).extend(0.0),
                (y * cs - x * sn).extend(0.0),
                normal.extend(0.0),
                pos.extend(1.0),
            );
            let slot = &mut self.slots[self.next];
            self.next = (self.next + 1) & (GLASS_SLOTS - 1);
            // glam uses column vectors and a homogeneous 1; C++ uses affine row vectors.
            slot.local = event.vehicle.inverse() * matrix;
            slot.locator = Locator {
                matrix,
                velocity: Vec3::ZERO,
            };
            slot.instance.restart(&[slot.locator], 0.0);
            slot.elapsed = 0.0;
            slot.active = true;
        }
    }

    pub fn update(&mut self, dt: f32, vehicle: Mat4) {
        if !dt.is_finite() || dt <= 0.0 || !vehicle.is_finite() {
            return;
        }
        for slot in &mut self.slots {
            if !slot.active {
                continue;
            }
            slot.elapsed += dt;
            if slot.elapsed <= 1.0 {
                slot.locator.matrix = vehicle * slot.local;
            }
            // Stop new emission, allow existing particles to finish in their last locator.
            slot.instance
                .update(dt, &[slot.locator], 0.0, slot.elapsed <= 1.0);
            slot.active = slot.elapsed <= 1.0
                || slot
                    .instance
                    .layers
                    .iter()
                    .any(|l| l.emitters.iter().any(|e| e.live() > 0));
        }
    }

    pub fn reset(&mut self) {
        for slot in &mut self.slots {
            slot.instance.restart(&[slot.locator], 0.0);
            slot.active = false;
        }
        self.next = 0;
    }

    pub fn instances_mut(&mut self) -> impl Iterator<Item = &mut Instance> {
        self.slots
            .iter_mut()
            .filter(|s| s.active)
            .map(|s| &mut s.instance)
    }
}

/// The dust a landing wheel kicks up (`JumpStateMachine`: `Cam_DustImpactL` in the world), one slot per wheel.
/// The Showtime bounce's explosion, in one of three round-robin slots.
pub const SHOWTIME_BOUNCE: &str =
    "gamedb://burnout5/Burnout/Effects/ExploShort.lef.BurnoutFXLionEffectFile?ID=592011";
pub const LANDING_DUST: &str =
    "gamedb://burnout5/Burnout/Effects/Cam_DustImpactL.lef.BurnoutFXLionEffectFile?ID=614063";
/// How long a landing's dust keeps emitting.
const DUST_TIME: f32 = 1.0;
struct DustSlot {
    instance: Instance,
    locator: Locator,
    elapsed: f32,
    active: bool,
}
pub struct DustFx {
    slots: Vec<DustSlot>,
    next: usize,
}

impl DustFx {
    pub fn snapshot(&self) -> DustFxSnapshot {
        DustFxSnapshot {
            slots: self
                .slots
                .iter()
                .map(|s| DustSlotSnapshot {
                    instance: s.instance.snapshot(),
                    locator: s.locator,
                    elapsed: s.elapsed,
                    active: s.active,
                })
                .collect(),
            next: self.next,
        }
    }

    pub fn restore(&mut self, snap: &DustFxSnapshot) {
        for (dst, src) in self.slots.iter_mut().zip(&snap.slots) {
            dst.instance.restore(&src.instance);
            dst.locator = src.locator;
            dst.elapsed = src.elapsed;
            dst.active = src.active;
        }
        self.next = snap.next;
    }

    /// `count` slots of one effect.
    pub fn new(loaded: &LoadedEffect, count: usize) -> Self {
        Self {
            slots: (0..count)
                .map(|i| DustSlot {
                    instance: Instance::new(
                        loaded,
                        &[(Vec3::ZERO, Mat3::IDENTITY)],
                        0xD057 + i as u64 * 256,
                    ),
                    locator: Locator {
                        matrix: Mat4::IDENTITY,
                        velocity: Vec3::ZERO,
                    },
                    elapsed: 0.0,
                    active: false,
                })
                .collect(),
            next: 0,
        }
    }

    /// Starts the effect in the next of the round-robin slots (the one before it is replaced) at `matrix`, carrying
    /// `velocity` (`HandleShowtimeTrafficBounce`'s `ExploShort`).
    pub fn start_next(&mut self, matrix: Mat4, velocity: Vec3) {
        let at = self.next;
        self.next = (at + 1) % self.slots.len();
        let slot = &mut self.slots[at];
        slot.locator = Locator { matrix, velocity };
        slot.instance.restart(&[slot.locator], 0.0);
        slot.elapsed = 0.0;
        slot.active = true;
    }

    /// A wheel landed at `point` on a surface facing `normal`, moving along it at `velocity`: the effect's frame is the
    /// surface normal and the direction of travel, and it carries the wheel's velocity.
    pub fn start(&mut self, wheel: usize, point: Vec3, normal: Vec3, velocity: Vec3) {
        let forward = if velocity.length_squared() > 1e-6 {
            velocity.normalize()
        } else {
            normal.any_orthonormal_vector()
        };
        let right = normal.cross(forward).normalize_or_zero();
        let wheel = wheel % self.slots.len();
        let slot = &mut self.slots[wheel];
        let matrix = Mat4::from_cols(
            right.extend(0.0),
            normal.extend(0.0),
            forward.extend(0.0),
            point.extend(1.0),
        );
        slot.locator = Locator { matrix, velocity };
        slot.instance.restart(&[slot.locator], 0.0);
        slot.elapsed = 0.0;
        slot.active = true;
    }

    pub fn update(&mut self, dt: f32) {
        if !dt.is_finite() || dt <= 0.0 {
            return;
        }
        for slot in &mut self.slots {
            if !slot.active {
                continue;
            }
            slot.elapsed += dt;
            slot.instance
                .update(dt, &[slot.locator], 0.0, slot.elapsed <= DUST_TIME);
            slot.active = slot.elapsed <= DUST_TIME
                || slot
                    .instance
                    .layers
                    .iter()
                    .any(|l| l.emitters.iter().any(|e| e.live() > 0));
        }
    }

    pub fn reset(&mut self) {
        for slot in &mut self.slots {
            slot.instance.restart(&[slot.locator], 0.0);
            slot.active = false;
        }
    }

    pub fn instances_mut(&mut self) -> impl Iterator<Item = &mut Instance> {
        self.slots
            .iter_mut()
            .filter(|s| s.active)
            .map(|s| &mut s.instance)
    }
}

/// A quad's four corners for a sprite: camera-facing, or stretched along its motion for tilted shapes.
fn corners(s: &Sprite, tilt: bool, right: Vec3, up: Vec3, eye: Vec3) -> [Vec3; 4] {
    let (w, h) = (s.size[0], s.size[1]);
    let (px, py) = (s.pivot[0], s.pivot[1]);
    let (x0, x1) = (-w * px, w * (1.0 - px));
    let (y0, y1) = (-h * py, h * (1.0 - py));
    if tilt {
        let axis = if s.axis.length_squared() > 1e-8 {
            s.axis
        } else {
            up
        };
        let view = (eye - s.pos).normalize_or_zero();
        let side = axis.cross(view).normalize_or_zero();
        let side = if side == Vec3::ZERO { right } else { side };
        // length along the motion, width across it
        return [
            s.pos + side * x0 + axis * y0,
            s.pos + side * x1 + axis * y0,
            s.pos + side * x1 + axis * y1,
            s.pos + side * x0 + axis * y1,
        ];
    }
    let (sn, cs) = s.rot.sin_cos();
    let at = |cx: f32, cy: f32| s.pos + right * (cx * cs + cy * sn) + up * (cy * cs - cx * sn);
    [at(x0, y0), at(x1, y0), at(x1, y1), at(x0, y1)]
}

fn layer_vertices(
    l: &Layer,
    right: Vec3,
    up: Vec3,
    eye: Vec3,
    alpha: f32,
    attached_delta: Mat4,
) -> Vec<Vertex> {
    let mut sprites = Vec::new();
    for e in &l.emitters {
        e.sprites_at(&mut sprites, alpha, attached_delta);
    }
    sprites.sort_by(|a, b| {
        b.pos
            .distance_squared(eye)
            .total_cmp(&a.pos.distance_squared(eye))
    });
    sprites.truncate(MAX_SPRITES);
    if std::env::var_os("BP_FX_SIZES").is_some() && !sprites.is_empty() {
        static N: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
        if N.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
            % std::env::var("BP_FX_SIZES")
                .ok()
                .and_then(|v| v.parse().ok())
                .unwrap_or(90)
            == 0
        {
            let big = sprites
                .iter()
                .fold(0.0f32, |m, s| m.max(s.size[0].max(s.size[1])));
            let a = sprites.iter().fold(0.0f32, |m, s| m.max(s.colour[3]));
            tracing::info!("fx layer tex {:#x} additive {} tilt {} sprites {} max size {:.2} max alpha {:.2} first {:?}", l.texture_key, l.additive, l.tilt, sprites.len(), big, a, sprites[0].size);
        }
    }
    let (xf, yf) = (l.atlas.0.max(1), l.atlas.1.max(1));
    let v = |p: Vec3, uv: [f32; 2], c: [u8; 4]| Vertex {
        pos: p.to_array(),
        nrm: [0.0, 1.0, 0.0],
        uv,
        color: c,
        uv1: [0.0, 0.0],
        tan: [0.0; 3],
        bone: [0; 4],
        bone_w: [0; 4],
    };
    let mut out = Vec::with_capacity(MAX_SPRITES * 4);
    for s in &sprites {
        let (col, row) = (s.frame % xf, s.frame / xf % yf);
        let (u0, u1) = (col as f32 / xf as f32, (col + 1) as f32 / xf as f32);
        let (v0, v1) = (row as f32 / yf as f32, (row + 1) as f32 / yf as f32);
        let c = [
            (s.colour[0].clamp(0.0, 1.0) * 255.0) as u8,
            (s.colour[1].clamp(0.0, 1.0) * 255.0) as u8,
            (s.colour[2].clamp(0.0, 1.0) * 255.0) as u8,
            (s.colour[3].clamp(0.0, 1.0) * 255.0) as u8,
        ];
        // Keep the authored nozzle/world position. The GPU fades intersections using scene depth.
        let q = corners(s, l.tilt, right, up, eye);
        let uvs = [[u0, v1], [u1, v1], [u1, v0], [u0, v0]];
        for (p, uv) in q.iter().zip(uvs) {
            out.push(v(*p, uv, c));
        }
    }
    out
}

fn layer_mesh(l: &Layer) -> MeshData {
    // created for the most sprites a layer draws; a frame writes and draws only its live ones (`update_mesh_prefix`)
    let mut vertices = layer_vertices(l, Vec3::X, Vec3::Y, Vec3::ZERO, 1.0, Mat4::IDENTITY);
    let blank = Vertex { pos: [0.0; 3], nrm: [0.0, 1.0, 0.0], uv: [0.0; 2], color: [0; 4], uv1: [0.0; 2], tan: [0.0; 3], bone: [0; 4], bone_w: [0; 4] };
    vertices.resize(MAX_SPRITES * 4, blank);
    let mut indices = Vec::with_capacity(MAX_SPRITES * 6);
    for q in 0..MAX_SPRITES as u32 {
        let b = q * 4;
        indices.extend_from_slice(&[b, b + 1, b + 2, b, b + 2, b + 3]);
    }
    MeshData {
        vertices,
        indices,
        slots: [Some(l.texture_key), None, None, None],
        cutout: false,
        blend: true,
        detail: false,
        tint: false,
        material: MeshMaterial {
            additive: l.additive,
            fx: true,
            soft_particle: true,
            ..MeshMaterial::default()
        },
        technique: None,
        material_values: Vec::new(),
        gpu_damage: false,
        tech_textures: [None; renderer::scene::TECH_TEXTURES],
    }
}

/// What the renderer needs of one emitter layer.
pub struct LayerRef<'a> {
    l: &'a mut Layer,
}

impl LayerRef<'_> {
    pub fn mesh(&self) -> Option<usize> {
        self.l.mesh
    }

    pub fn set_mesh(&mut self, id: usize) {
        self.l.mesh = Some(id);
    }

    pub fn mesh_data(&self) -> MeshData {
        layer_mesh(self.l)
    }

    pub fn live(&self) -> bool {
        self.l.emitters.iter().any(|e| e.live() > 0)
    }

    /// Sample at the car's rendered time, without shifting billboards away from their emitters.
    pub fn vertices(
        &self,
        right: Vec3,
        up: Vec3,
        eye: Vec3,
        alpha: f32,
        attached_delta: Mat4,
    ) -> Vec<Vertex> {
        layer_vertices(self.l, right, up, eye, alpha, attached_delta)
    }
}

/// The engine sound's exhaust pops (`SweetenersEffect::UpdatePopingDuration` / `UpdateParams`), which the effects turn into the
/// recharge flash: above 5 mph a gear change or lifting off the throttle opens a 0.15 s window in which pops come at the
/// pace of a square wave (a pop every 0.025 to 0.16 s), each with a random intensity.
pub struct PopSource {
    rng: bp_lion::sim::Rng,
    prev_gear: usize,
    prev_gas: f32,
    window: f32,
    next_pop: f32,
    cooldown: f32,
}

impl PopSource {
    pub fn new(seed: u64) -> Self {
        PopSource {
            rng: bp_lion::sim::Rng::new(seed),
            prev_gear: 0,
            prev_gas: 0.0,
            window: 0.0,
            next_pop: 0.0,
            cooldown: 0.0,
        }
    }

    /// One frame; the intensity of the pop that happens in it, if any.
    pub fn update(&mut self, dt: f32, speed_mph: f32, gear: usize, gas: f32) -> Option<f32> {
        let shifted = gear != self.prev_gear;
        let lifted = self.prev_gas > 0.0 && gas <= 0.0;
        self.prev_gear = gear;
        self.prev_gas = gas;
        self.cooldown = (self.cooldown - dt).max(0.0);
        if speed_mph < 5.0 {
            self.window = 0.0;
            return None;
        }
        let mut pop = None;
        if (shifted || lifted) && self.window <= 0.0 && self.cooldown <= 0.0 {
            // the sample starts: the first pop comes with it
            self.window = 0.15;
            self.next_pop = self.rng.build(0.025, 0.125) + self.rng.build(0.0, 0.01);
            self.cooldown = 0.4;
            pop = Some(self.rng.unit());
        } else if self.window > 0.0 {
            self.window -= dt;
            self.next_pop -= dt;
            if self.next_pop <= 0.0 {
                self.next_pop = self.rng.build(0.025, 0.125) + self.rng.build(0.0, 0.01);
                pop = Some(self.rng.unit());
            }
        }
        pop
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum State {
    Off,
    Boosting,
    BoostStopping,
    SmokeOn,
    SmokeStopping,
    PopRestart,
    Pop,
}

/// `BrnCurves::SmoothStep` over [min, max], scaled to 0..1.
fn smooth_step(x: f32, min: f32, max: f32) -> f32 {
    let t = ((x - min) / (max - min)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// The car's effects: the boost state machine and the effect instances it starts.
pub struct CarFx {
    nozzles: Vec<(Vec3, Mat3)>,
    smoke: Instance,
    boost: Vec<Instance>,
    recharge: Instance,
    state: State,
    blend: f32,
    timer: f32,
    boost_type: usize,
}

impl CarFx {
    pub fn snapshot(&self) -> CarFxSnapshot {
        CarFxSnapshot {
            smoke: self.smoke.snapshot(),
            boost: self.boost.iter().map(|b| b.snapshot()).collect(),
            recharge: self.recharge.snapshot(),
            state: self.state,
            blend: self.blend,
            timer: self.timer,
            boost_type: self.boost_type,
        }
    }

    pub fn restore(&mut self, snap: &CarFxSnapshot) {
        self.smoke.restore(&snap.smoke);
        for (dst, src) in self.boost.iter_mut().zip(&snap.boost) {
            dst.restore(src);
        }
        self.recharge.restore(&snap.recharge);
        self.state = snap.state;
        self.blend = snap.blend;
        self.timer = snap.timer;
        self.boost_type = snap.boost_type;
    }

    pub fn new(
        smoke: &LoadedEffect,
        boosts: &[LoadedEffect],
        recharge: &LoadedEffect,
        nozzles: Vec<(Vec3, Mat3)>,
        seed: u64,
    ) -> Self {
        let smoke = Instance::new(smoke, &nozzles, seed);
        let recharge = Instance::new(recharge, &nozzles, seed + 77_000);
        let boost = boosts
            .iter()
            .enumerate()
            .map(|(i, b)| Instance::new(b, &nozzles, seed + 1000 * (i as u64 + 1)))
            .collect();
        CarFx {
            nozzles,
            smoke,
            boost,
            recharge,
            state: State::Off,
            blend: 1.0,
            timer: 0.0,
            boost_type: 0,
        }
    }

    /// The state after this frame's `OnDetermineNextState`, and the blend value it sets.
    fn next_state(&mut self, dt: f32, car: &CarState) -> State {
        let slow = car.speed_mph < EXHAUST_MAX_MPH;
        match self.state {
            State::Off => {
                if car.boosting {
                    State::Boosting
                } else if car.pop.is_some() {
                    State::PopRestart
                } else if slow && !car.crashing {
                    State::SmokeOn
                } else {
                    State::Off
                }
            }
            State::Boosting => {
                if car.crashing || !car.boosting {
                    State::BoostStopping
                } else {
                    self.blend =
                        1.0 - smooth_step(car.boost_amount, BOOST_BLEND_MIN, BOOST_BLEND_MAX);
                    State::Boosting
                }
            }
            State::SmokeOn => {
                if car.boosting {
                    State::Boosting
                } else if car.pop.is_some() {
                    State::PopRestart
                } else if !slow || car.crashing {
                    State::SmokeStopping
                } else {
                    self.blend =
                        (car.lin.length().max(car.wheel_speed) * SPEED_SCALE).clamp(0.0, 1.0);
                    State::SmokeOn
                }
            }
            State::SmokeStopping => {
                if car.boosting {
                    State::Boosting
                } else if car.pop.is_some() {
                    State::PopRestart
                } else {
                    self.blend += dt;
                    if self.blend >= 1.0 {
                        self.blend = 1.0;
                        State::Off
                    } else {
                        State::SmokeStopping
                    }
                }
            }
            State::BoostStopping => {
                if car.boosting {
                    State::Boosting
                } else {
                    self.timer -= dt;
                    if self.timer <= 0.0 {
                        State::Off
                    } else {
                        State::BoostStopping
                    }
                }
            }
            State::PopRestart => State::Pop,
            State::Pop => {
                if car.boosting {
                    State::Boosting
                } else if car.pop.is_some() {
                    State::PopRestart
                } else {
                    self.timer -= dt;
                    if self.timer <= 0.0 {
                        State::Off
                    } else {
                        State::Pop
                    }
                }
            }
        }
    }

    /// One frame of `dt` seconds.
    pub fn update(&mut self, dt: f32, car: &CarState) {
        let locators: Vec<Locator> = self
            .nozzles
            .iter()
            .map(|(local, axes)| {
                let arm = car.rot * *local;
                let r = car.rot * *axes;
                let matrix = Mat4::from_cols(
                    r.x_axis.extend(0.0),
                    r.y_axis.extend(0.0),
                    r.z_axis.extend(0.0),
                    (car.pos + arm).extend(1.0),
                );
                Locator {
                    matrix,
                    velocity: car.lin + car.ang.cross(arm),
                }
            })
            .collect();
        let next = self.next_state(dt, car);
        if next != self.state {
            // `OnChangeState`
            match next {
                State::Off => self.blend = 1.0,
                State::Boosting => {
                    self.boost_type = car.boost_type.min(self.boost.len().saturating_sub(1))
                }
                State::BoostStopping => self.timer = BOOST_STOP_TIME,
                State::PopRestart => {
                    // the recharge effect starts over, its layers blended by how soft the pop was
                    self.blend = (1.0 - car.pop.unwrap_or(0.0)).max(0.0);
                    self.recharge.restart(&locators, self.blend);
                }
                State::Pop => self.timer = POP_TIME,
                _ => {}
            }
            self.state = next;
        }
        let smoking = matches!(self.state, State::SmokeOn | State::SmokeStopping);
        self.smoke.update(dt, &locators, self.blend, smoking);
        let boosting = self.state == State::Boosting;
        for (i, b) in self.boost.iter_mut().enumerate() {
            b.update(dt, &locators, self.blend, boosting && i == self.boost_type);
        }
        self.recharge.update(
            dt,
            &locators,
            self.blend,
            matches!(self.state, State::PopRestart | State::Pop),
        );
    }

    #[cfg(test)]
    pub fn live(&self) -> usize {
        self.smoke.live()
            + self.recharge.live()
            + self.boost.iter().map(|b| b.live()).sum::<usize>()
    }

    /// Every effect instance, to upload their textures and draw their layers.
    pub fn instances_mut(&mut self) -> impl Iterator<Item = &mut Instance> {
        std::iter::once(&mut self.smoke)
            .chain(std::iter::once(&mut self.recharge))
            .chain(self.boost.iter_mut())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use bp_lion::{Behaviour, Descriptor, Material};

    fn layer(rate: f32) -> Behaviour {
        let z = [Vec3::ZERO, Vec3::ZERO];
        Behaviour {
            acc: [Vec3::new(0.0, 1.0, 0.0), Vec3::ZERO],
            vel: [Vec3::new(0.0, 0.0, 0.5), Vec3::ZERO],
            pos: z,
            rot: z,
            rot_vel: z,
            rot_acc: z,
            size: [Vec3::new(0.2, 0.0, 0.0), Vec3::ZERO],
            size_vel: z,
            size_acc: z,
            rgba0: [1.0; 4],
            rgba_diff: [0.0; 4],
            rgba_variance_mode: 0,
            pivot: [0.5, 0.5],
            colour_steps: vec![],
            alpha_fade_in: 0.1,
            alpha_fade_out: 0.5,
            drag: 0.0,
            emission_rate: [rate, 0.0],
            life: [0.5, 0.0],
            scale: 1.0,
            emission_count: [0, 0],
            flags: 0,
            time_scale: [1.0, 0.0],
            emitter_start_weight: 1.0,
            emitter_end_weight: 0.0,
            emitter_vel_weight: 1.0,
        }
    }

    fn effect(shape: u32, blend_mode: u8) -> LoadedEffect {
        let d = Descriptor {
            name: "t".into(),
            flags: 0x30,
            pause: [0.0; 2],
            repeat: [0.0; 2],
            life: [1.0, 0.0],
            life_infinite: true,
            shape,
            behaviours: vec![layer(20.0), layer(5.0)],
            material: Material {
                texture: "x".into(),
                flags: 0,
                frame_count: 1,
                x_frames: 1,
                y_frames: 1,
                blend_mode,
                alpha_test_mode: 6,
                alpha_test_value: 0,
                z_test_mode: 2,
                anim_tex_options: 0,
                fps: [0.0; 2],
            },
        };
        let mut textures = HashMap::new();
        textures.insert(
            "x".to_string(),
            (
                7u64,
                Rc::new(TextureData {
                    width: 1,
                    height: 1,
                    rgba: vec![255; 4],
                }),
            ),
        );
        LoadedEffect {
            effect: Effect {
                name: "t".into(),
                descriptors: vec![d],
            },
            textures,
        }
    }

    fn glass_event() -> bp_deform::parts::GlassEvent {
        bp_deform::parts::GlassEvent {
            pane: 0,
            part_type: 20,
            state: bp_deform::parts::GlassState::Smashed,
            crack_amount: 0.0,
            corners: [Vec3::ZERO, Vec3::X * 2.0, Vec3::new(2.0, 1.0, 0.0), Vec3::Y],
            normal: Vec3::Z,
            vehicle: Mat4::IDENTITY,
            velocity: Vec3::Z * 30.0,
            suppress_smash: false,
        }
    }

    #[test]
    fn glass_area_placements_follow_the_longer_midline() {
        let e = glass_event();
        let p = glass_placements(e.corners);
        assert_eq!(p.len(), 3);
        assert!(p[0].distance(Vec3::new(1.0 / 3.0, 0.5, 0.0)) < 1e-6);
        assert!(p[2].distance(Vec3::new(5.0 / 3.0, 0.5, 0.0)) < 1e-6);
        assert!(glass_placements([Vec3::ZERO; 4]).is_empty());
        assert!(glass_placements([Vec3::splat(f32::NAN); 4]).is_empty());
    }

    #[test]
    fn glass_slots_follow_the_car_expire_and_wrap_at_eight() {
        let mut f = GlassFx::new(&effect(0, 1));
        let mut e = glass_event();
        e.suppress_smash = true;
        f.fire(&e);
        assert_eq!(f.next, 0);
        e.suppress_smash = false;
        e.state = bp_deform::parts::GlassState::Cracked;
        f.fire(&e);
        assert_eq!(f.next, 0);
        e.state = bp_deform::parts::GlassState::Smashed;
        f.fire(&e);
        let initial = f.slots[0].locator.matrix;
        let car = Mat4::from_rotation_translation(
            glam::Quat::from_rotation_y(0.5),
            Vec3::new(3.0, 4.0, 5.0),
        );
        f.update(0.2, car);
        assert!(f.slots[0].locator.matrix.abs_diff_eq(car * initial, 1e-5));
        assert!(f.slots[0].instance.live() > 0);
        for _ in 0..150 {
            f.update(1.0 / 60.0, car);
        }
        assert!(f.slots.iter().all(|s| !s.active));
        f.fire(&e);
        f.fire(&e);
        assert_eq!(f.next, 1);
        assert_eq!(f.slots.iter().filter(|s| s.active).count(), 6);
        f.reset();
        assert!(f.slots.iter().all(|s| !s.active));
    }

    #[test]
    #[ignore = "requires the user's retail and converted decomp data"]
    fn glass_authored_assets_in_both_data_sets() {
        for root in [
            r"D:\Games\Burnout Paradise",
            r"D:\recomp\build\game_official",
        ] {
            let inst = Install::open(std::path::Path::new(root)).unwrap();
            let loaded = load_effect(&inst, GLASS_SHATTER).unwrap();
            assert!(!loaded.effect.descriptors.is_empty());
            for d in &loaded.effect.descriptors {
                println!("{root}: {} shape={} flags={:#x} behaviours={} texture={} life={:?} finite={} burst={:?}", d.name, d.shape, d.flags, d.behaviours.len(), d.material.texture, d.life, !d.life_infinite, d.behaviours.iter().map(|b| (b.emission_count,b.flags)).collect::<Vec<_>>());
                assert!(
                    matches!(d.shape, 0 | 1 | 3 | 6),
                    "unsupported glass emitter shape"
                );
            }
            let mut f = GlassFx::new(&loaded);
            f.fire(&glass_event());
            for _ in 0..20 {
                f.update(1.0 / 60.0, Mat4::IDENTITY);
            }
            let live: usize = f.slots.iter().map(|s| s.instance.live()).sum();
            println!("{root}: {live} live authored glass particles");
            assert!(live > 0);
            let mut debris = super::super::glass::Debris::load(&inst).unwrap();
            debris.fire(&glass_event(), true);
            debris.update(1.0 / 60.0, &|_, _, _| None);
            assert!(debris.live());
            assert!(debris
                .vertices(1.0)
                .iter()
                .all(|v| v.pos.iter().all(|x| x.is_finite())));
            println!("{root}: native glass debris decoded and simulated");
        }
    }

    fn car(speed_mph: f32) -> CarState {
        CarState {
            rot: Mat3::IDENTITY,
            lin: Vec3::Z * speed_mph * 0.447,
            speed_mph,
            wheel_speed: speed_mph * 0.447,
            boost_amount: 50.0,
            ..Default::default()
        }
    }

    fn fx() -> CarFx {
        let nozzles = vec![
            (Vec3::new(0.5, -0.3, -2.0), Mat3::IDENTITY),
            (Vec3::new(-0.5, -0.3, -2.0), Mat3::IDENTITY),
        ];
        CarFx::new(
            &effect(0, 1),
            &[effect(3, 6), effect(3, 6), effect(3, 6)],
            &effect(0, 6),
            nozzles,
            9,
        )
    }

    #[test]
    fn an_idling_car_smokes_from_every_nozzle() {
        let mut f = fx();
        for _ in 0..120 {
            f.update(1.0 / 60.0, &car(0.0));
        }
        assert!(f.smoke.live() >= 10, "{}", f.smoke.live());
        let mut sprites = Vec::new();
        for l in &f.smoke.layers {
            for e in &l.emitters {
                e.sprites(&mut sprites);
            }
        }
        let sides: std::collections::BTreeSet<bool> =
            sprites.iter().map(|s| s.pos.x > 0.0).collect();
        assert_eq!(sides.len(), 2, "both sides");
    }

    #[test]
    fn above_13_4_mph_the_smoke_fades_out_within_about_a_second() {
        let mut f = fx();
        for _ in 0..60 {
            f.update(1.0 / 60.0, &car(0.0));
        }
        assert!(f.live() > 0);
        for _ in 0..120 {
            f.update(1.0 / 60.0, &car(40.0));
        }
        assert_eq!(f.live(), 0);
        assert_eq!(f.state, State::Off);
    }

    #[test]
    fn a_crashing_car_does_not_start_smoke() {
        let mut f = fx();
        let mut c = car(0.0);
        c.crashing = true;
        for _ in 0..60 {
            f.update(1.0 / 60.0, &c);
        }
        assert_eq!(f.live(), 0);
    }

    #[test]
    fn boosting_lights_the_flames_and_they_die_out_after_it() {
        let mut f = fx();
        let mut c = car(60.0);
        c.boosting = true;
        for _ in 0..60 {
            f.update(1.0 / 60.0, &c);
        }
        assert_eq!(f.state, State::Boosting);
        assert!(f.boost[0].live() > 0 && f.smoke.live() == 0);
        c.boosting = false;
        f.update(1.0 / 60.0, &c);
        assert_eq!(f.state, State::BoostStopping);
        for _ in 0..90 {
            f.update(1.0 / 60.0, &c);
        }
        assert_eq!(f.state, State::Off);
        assert_eq!(f.boost[0].live(), 0);
    }

    #[test]
    fn the_flame_layers_blend_with_the_boost_left() {
        let mut f = fx();
        let mut c = car(60.0);
        c.boosting = true;
        c.boost_amount = 80.0;
        f.update(1.0 / 60.0, &c);
        f.update(1.0 / 60.0, &c);
        assert!(
            f.blend < 0.01,
            "a full bar burns with the first layer: {}",
            f.blend
        );
        c.boost_amount = 1.0;
        f.update(1.0 / 60.0, &c);
        assert!(f.blend > 0.99, "{}", f.blend);
    }

    #[test]
    fn a_pop_plays_the_recharge_flash_and_returns_to_the_state_machine() {
        let mut f = fx();
        for _ in 0..30 {
            f.update(1.0 / 60.0, &car(0.0));
        }
        let mut c = car(0.0);
        c.pop = Some(0.2);
        f.update(1.0 / 60.0, &c);
        assert_eq!(f.state, State::PopRestart);
        assert!((f.blend - 0.8).abs() < 1e-5, "{}", f.blend);
        c.pop = None;
        f.update(1.0 / 60.0, &c);
        assert_eq!(f.state, State::Pop);
        for _ in 0..10 {
            f.update(1.0 / 60.0, &c);
        }
        assert!(f.recharge.live() > 0);
        for _ in 0..60 {
            f.update(1.0 / 60.0, &c);
        }
        // the flash is over; a stopped car goes back to its idle smoke
        assert_eq!(f.state, State::SmokeOn);
    }

    #[test]
    fn lifting_off_or_changing_gear_above_5_mph_pops_the_exhaust_but_not_when_crawling() {
        let mut p = PopSource::new(3);
        let mut pops = 0;
        for i in 0..60 {
            // full throttle for a second, then off
            let gas = if i < 30 { 1.0 } else { 0.0 };
            if p.update(1.0 / 60.0, 40.0, 3, gas).is_some() {
                pops += 1;
            }
        }
        assert!((1..=6).contains(&pops), "{pops}");
        let mut p = PopSource::new(3);
        for i in 0..60 {
            let gas = if i < 30 { 1.0 } else { 0.0 };
            assert!(p.update(1.0 / 60.0, 3.0, 1, gas).is_none());
        }
        let mut p = PopSource::new(4);
        p.update(1.0 / 60.0, 0.0, 2, 1.0);
        for _ in 0..30 {
            assert!(p.update(1.0 / 60.0, 50.0, 2, 1.0).is_none());
        }
        assert!(
            p.update(1.0 / 60.0, 50.0, 3, 1.0).is_some(),
            "a gear change pops"
        );
    }

    #[test]
    fn sprites_stay_at_the_authored_nozzles_instead_of_following_the_eye_or_floor() {
        let mut f = fx();
        for _ in 0..60 {
            f.update(1.0 / 60.0, &car(0.0));
        }
        let l = &f.smoke.layers[0];
        let a = layer_vertices(
            l,
            Vec3::X,
            Vec3::Y,
            Vec3::new(0.0, 0.0, 10.0),
            1.0,
            Mat4::IDENTITY,
        );
        let b = layer_vertices(
            l,
            Vec3::X,
            Vec3::Y,
            Vec3::new(0.0, 0.0, -10.0),
            1.0,
            Mat4::IDENTITY,
        );
        let centres = |v: &[Vertex]| {
            v.chunks(4)
                .filter(|q| q[0].color[3] > 0)
                .map(|q| q.iter().map(|v| Vec3::from(v.pos)).sum::<Vec3>() / 4.0)
                .collect::<Vec<_>>()
        };
        let mut a = centres(&a);
        let mut b = centres(&b);
        a.sort_by(|a, b| {
            a.x.total_cmp(&b.x)
                .then(a.y.total_cmp(&b.y))
                .then(a.z.total_cmp(&b.z))
        });
        b.sort_by(|a, b| {
            a.x.total_cmp(&b.x)
                .then(a.y.total_cmp(&b.y))
                .then(a.z.total_cmp(&b.z))
        });
        assert_eq!(a, b, "camera position must not lift or push the emitters");
        assert!(!a.is_empty());
    }

    #[test]
    fn a_boost_ends_a_smoke_in_progress() {
        let mut f = fx();
        for _ in 0..30 {
            f.update(1.0 / 60.0, &car(0.0));
        }
        assert_eq!(f.state, State::SmokeOn);
        let mut c = car(20.0);
        c.boosting = true;
        f.update(1.0 / 60.0, &c);
        assert_eq!(f.state, State::Boosting);
    }

    #[test]
    fn quads_face_the_camera_and_use_their_pivot() {
        let s = Sprite {
            pos: Vec3::new(0.0, 0.0, 5.0),
            size: [1.0, 2.0],
            pivot: [0.5, 0.25],
            axis: Vec3::Y,
            rot: 0.0,
            colour: [1.0; 4],
            frame: 0,
            life_fraction: 0.0,
        };
        let q = corners(&s, false, Vec3::X, Vec3::Y, Vec3::ZERO);
        // width 1 centred, height 2 with a quarter below the centre
        assert!((q[0].x + 0.5).abs() < 1e-5 && (q[1].x - 0.5).abs() < 1e-5);
        assert!((q[0].y + 0.5).abs() < 1e-5 && (q[2].y - 1.5).abs() < 1e-5);
    }

    #[test]
    fn a_tilted_particle_stretches_along_its_motion_and_faces_the_eye() {
        let s = Sprite {
            pos: Vec3::new(0.0, 0.0, 5.0),
            size: [0.4, 1.0],
            pivot: [0.5, 0.0],
            axis: Vec3::X,
            rot: 0.0,
            colour: [1.0; 4],
            frame: 0,
            life_fraction: 0.0,
        };
        let q = corners(&s, true, Vec3::X, Vec3::Y, Vec3::ZERO);
        // length 1 along +x, width 0.4 across (in the plane facing the eye)
        let len = (q[3] - q[0]).length();
        let wid = (q[1] - q[0]).length();
        assert!(
            (len - 1.0).abs() < 1e-4 && (wid - 0.4).abs() < 1e-4,
            "{len} {wid}"
        );
    }

    #[test]
    fn meshes_are_a_fixed_size_and_additive_where_the_material_says_so() {
        let f = fx();
        let m = layer_mesh(&f.boost[0].layers[0]);
        assert_eq!(m.vertices.len(), MAX_SPRITES * 4);
        assert!(m.blend && m.material.fx && m.material.additive);
        let m = layer_mesh(&f.smoke.layers[0]);
        assert!(m.material.fx && !m.material.additive);
    }
}
