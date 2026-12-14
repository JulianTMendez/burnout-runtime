//! The `sparkeffect` collections of `POSTFX/POSTFXVAULT.BIN`: the four spark arrays' look and flight tuning.
//!
//! Decomp-derived (not clean-room): layout from `Attrib::Gen::sparkeffect` (class 0xCAF7F032BCD68E9C, 0x90 bytes) and
//! `EffectsModule::PushSparkParams`, which copies the four colours in REVERSE (array colour `i` is the attribute's
//! colour `3 - i`).

use attrib_sys::Vault;
use bundle::Bundle;
use glam::Vec3;

const BUNDLE_TYPE_VAULT: u32 = 0x1c;

/// Collection names (`Attrib::StringToKey`) of the four `sparkeffect` collections, by spark array id.
pub const SPARK_COLLECTIONS: [&str; 4] = ["376835", "376836", "376837", "554431"];

/// The spark arrays (`BrnParticle::Native::ESparkArrayID`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SparkArrayId {
    GrindingWorld = 0,
    GrindingRaceCars = 1,
    Crashing = 2,
    BodyPartContact = 3,
}

/// What one spark array is drawn and flown with.
#[derive(Clone, Debug, PartialEq)]
pub struct SparkParams {
    /// RGBA, already in the array's order (the attribute's colours reversed).
    pub colours: [[f32; 4]; 4],
    /// Seconds a spark lives, by spark variant (`particle index & 3`).
    pub lifetimes: [f32; 4],
    pub radius: f32,
    pub motion_blur_time: f32,
    pub gravity: f32,
    pub drag_terminal: f32,
    pub drag_initial: f32,
    pub drag_duration: f32,
    pub bounce: f32,
}

impl Default for SparkParams {
    /// The values the four retail collections share (used when the vault is missing).
    fn default() -> Self {
        let warm = [1.0, 0.88, 0.68, 1.0];
        Self {
            colours: [warm; 4],
            lifetimes: [0.2, 0.1, 0.1667, 0.1333],
            radius: 0.02,
            motion_blur_time: 0.025,
            gravity: -9.81,
            drag_terminal: 0.5,
            drag_initial: 1.0,
            drag_duration: 0.4,
            bounce: 0.5,
        }
    }
}

fn f(d: &[u8], at: usize) -> Option<f32> {
    Some(f32::from_le_bytes(d.get(at..at + 4)?.try_into().ok()?))
}

impl SparkParams {
    /// Reads one `sparkeffect` data area (0x90 bytes).
    pub fn parse(d: &[u8]) -> Option<Self> {
        let mut colours = [[0.0; 4]; 4];
        for (i, c) in colours.iter_mut().enumerate() {
            let src = 3 - i;
            for (k, v) in c.iter_mut().enumerate() {
                *v = f(d, src * 16 + k * 4)?;
            }
        }
        Some(Self {
            colours,
            lifetimes: [f(d, 0x40)?, f(d, 0x44)?, f(d, 0x48)?, f(d, 0x4c)?],
            radius: f(d, 0x68)?,
            motion_blur_time: f(d, 0x74)?,
            gravity: f(d, 0x78)?,
            drag_terminal: f(d, 0x7c)?,
            drag_initial: f(d, 0x80)?,
            drag_duration: f(d, 0x84)?,
            bounce: f(d, 0x88)?,
        })
    }
}

/// The four spark arrays' parameters from the bytes of `POSTFXVAULT.BIN`; `None` when a collection is missing.
pub fn load_spark_params(postfx_vault_bin: &[u8]) -> Option<[SparkParams; 4]> {
    let b = Bundle::parse(postfx_vault_bin).ok()?;
    let e = b.entries.iter().find(|e| e.type_id == BUNDLE_TYPE_VAULT)?;
    let main = b.block(e, 0).ok()?;
    let v = Vault::parse(&main).ok()?;
    let mut out = Vec::with_capacity(4);
    for name in SPARK_COLLECTIONS {
        let c = v.find(bp_ice::hash_key(name))?;
        out.push(SparkParams::parse(v.layout(c, 0x90)?)?);
    }
    out.try_into().ok()
}

fn u(d: &[u8], at: usize) -> Option<u32> {
    Some(u32::from_le_bytes(d.get(at..at + 4)?.try_into().ok()?))
}

/// Collection names of the twelve `nativeparticleparams` collections, by simple-particle array id 1..=12
/// (`EffectsModule::LoadNativeParticleParams`).
pub const SIMPLE_COLLECTIONS: [&str; 12] = ["504146", "504147", "554556", "554558", "554557", "554559", "561481", "561868", "561870", "561869", "561872", "561871"];

/// The simple-particle arrays (`ENativeParticleType`): 1 impact smoke, 2 crash impact dust, 3..=12 the skid smokes.
pub const SIMPLE_ARRAYS: usize = 13;
pub const IMPACT_SMOKE: usize = 1;
pub const CRASH_IMPACT_DUST: usize = 2;

/// One `nativeparticleparams` collection: a camera-facing puff whose colour and size follow a start / mid / end ramp.
#[derive(Clone, Debug, PartialEq)]
pub struct SimpleParams {
    /// Start, mid and end colour, RGBA 0..1.
    pub colours: [[f32; 4]; 3],
    pub use_drag: bool,
    pub start_size: f32,
    pub mid_size: f32,
    pub end_size: f32,
    /// Revolutions per second, min and max.
    pub rotation_speed: [f32; 2],
    pub tiles: [u32; 2],
    pub near_fade: f32,
    pub near_clip: f32,
    pub far_fade: f32,
    pub far_clip: f32,
    /// Fraction of the life the mid key sits at.
    pub mid_time: f32,
    /// Largest size on screen, in pixels of a 1280-wide screen.
    pub max_screen_size: f32,
    pub lighting: [f32; 2],
    pub life_time: f32,
    pub gravity: f32,
    pub drag_terminal: f32,
    pub drag_initial: f32,
    pub drag_duration: f32,
}

impl Default for SimpleParams {
    fn default() -> Self {
        Self {
            colours: [[1.0, 1.0, 1.0, 0.0], [1.0, 1.0, 1.0, 0.5], [0.6, 0.6, 0.6, 0.0]],
            use_drag: true,
            start_size: 1.5,
            mid_size: 2.25,
            end_size: 4.0,
            rotation_speed: [0.05, 0.4],
            tiles: [1, 1],
            near_fade: 0.3,
            near_clip: 0.3,
            far_fade: 100.0,
            far_clip: 150.0,
            mid_time: 0.05,
            max_screen_size: 256.0,
            lighting: [0.5, 3.0],
            life_time: 4.0,
            gravity: 0.2,
            drag_terminal: 0.0,
            drag_initial: 1.0,
            drag_duration: 2.0,
        }
    }
}

impl SimpleParams {
    /// Reads one `nativeparticleparams` data area (0x90 bytes).
    pub fn parse(d: &[u8]) -> Option<Self> {
        let col = |at: usize| Some([f(d, at)?, f(d, at + 4)?, f(d, at + 8)?, f(d, at + 12)?]);
        Some(Self {
            colours: [col(0x00)?, col(0x10)?, col(0x20)?],
            use_drag: *d.get(0x34)? != 0,
            start_size: f(d, 0x38)?,
            mid_size: f(d, 0x5c)?,
            end_size: f(d, 0x7c)?,
            rotation_speed: [f(d, 0x3c)?, f(d, 0x40)?],
            tiles: [u(d, 0x48)?, u(d, 0x4c)?],
            near_fade: f(d, 0x50)?,
            near_clip: f(d, 0x54)?,
            far_fade: f(d, 0x74)?,
            far_clip: f(d, 0x78)?,
            mid_time: f(d, 0x58)?,
            max_screen_size: f(d, 0x60)?,
            lighting: [f(d, 0x64)?, f(d, 0x68)?],
            life_time: f(d, 0x6c)?,
            gravity: f(d, 0x70)?,
            drag_terminal: f(d, 0x80)?,
            drag_initial: f(d, 0x84)?,
            drag_duration: f(d, 0x88)?,
        })
    }
}

/// What one debris array gets per crash trail or burst: the emission rate and size range of the trail, and the piece count
/// and size range of the burst.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DebrisKind {
    pub trail_rate: f32,
    pub trail_size: [f32; 2],
    pub trail_threshold: f32,
    pub burst_count: i32,
    pub burst_size: [f32; 2],
}

/// One `debrisparams` collection (0xE0 bytes): the crash trail and burst tuning. The kinds are in debris array order:
/// coloured, shiny, dark, high detail, glass chunks.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DebrisParams {
    pub emitter_half_extents: Vec3,
    pub trail_velocity: [f32; 2],
    pub trail_start_speed: f32,
    pub trail_max_speed: f32,
    pub smoke_rate: f32,
    pub smoke_size: [f32; 2],
    pub kinds: [DebrisKind; 5],
    pub burst_velocity: [f32; 2],
    /// Half angle of the burst cone, degrees.
    pub burst_angle: f32,
    pub camera_probability: f32,
    /// Seconds between bursts.
    pub burst_interval: f32,
    /// Burst scale by speed: (scale, speed) at the minimum, the middle and the maximum.
    pub speed_ramp: [(f32, f32); 3],
}

impl DebrisParams {
    pub fn parse(d: &[u8]) -> Option<Self> {
        // (rate, size min, size max, threshold) of the trail and (count, size min, size max) of the burst, by array.
        const TRAIL: [(usize, usize, usize, usize); 5] = [(0x5c, 0x2c, 0x44, 0x70), (0x4c, 0x1c, 0x34, 0x60), (0x58, 0x28, 0x40, 0x6c), (0x50, 0x20, 0x38, 0x64), (0x54, 0x24, 0x3c, 0x68)];
        const BURST: [(usize, usize, usize); 4] = [(0xb4, 0x94, 0xa4), (0xa8, 0x88, 0x98), (0xb0, 0x90, 0xa0), (0xac, 0x8c, 0x9c)];
        let mut kinds = [DebrisKind::default(); 5];
        for (i, k) in kinds.iter_mut().enumerate() {
            let (rate, s0, s1, th) = TRAIL[i];
            k.trail_rate = f(d, rate)?;
            k.trail_size = [f(d, s0)?, f(d, s1)?];
            k.trail_threshold = f(d, th)?;
            if let Some(&(n, b0, b1)) = BURST.get(i) {
                k.burst_count = u(d, n)? as i32;
                k.burst_size = [f(d, b0)?, f(d, b1)?];
            }
        }
        Some(Self {
            emitter_half_extents: Vec3::new(f(d, 0)?, f(d, 4)?, f(d, 8)?),
            trail_velocity: [f(d, 0x10)?, f(d, 0x14)?],
            trail_start_speed: f(d, 0x74)?,
            trail_max_speed: f(d, 0x78)?,
            smoke_rate: f(d, 0x48)?,
            smoke_size: [f(d, 0x18)?, f(d, 0x30)?],
            kinds,
            burst_velocity: [f(d, 0x7c)?, f(d, 0x80)?],
            burst_angle: f(d, 0xd0)?,
            camera_probability: f(d, 0xd4)?,
            burst_interval: f(d, 0x84)?,
            speed_ramp: [(f(d, 0xb8)?, f(d, 0xbc)?), (f(d, 0xc0)?, f(d, 0xc4)?), (f(d, 0xc8)?, f(d, 0xcc)?)],
        })
    }
}

/// Everything `POSTFXVAULT.BIN` holds for the native particles.
#[derive(Clone, Debug)]
pub struct ParticleData {
    pub sparks: [SparkParams; 4],
    /// By simple-particle array id (0 is unused).
    pub simple: Vec<SimpleParams>,
    /// The player's crashing car (`383338`), a Road Rage takedown (`595518`) and the AI cars' trails (`608203`).
    pub crashing: DebrisParams,
    pub road_rage: DebrisParams,
    pub ai_trail: DebrisParams,
}

/// Reads the spark, simple-particle and debris collections of `POSTFXVAULT.BIN`.
pub fn load_particle_data(postfx_vault_bin: &[u8]) -> Option<ParticleData> {
    let b = Bundle::parse(postfx_vault_bin).ok()?;
    let e = b.entries.iter().find(|e| e.type_id == BUNDLE_TYPE_VAULT)?;
    let main = b.block(e, 0).ok()?;
    let v = Vault::parse(&main).ok()?;
    let sparks = load_spark_params(postfx_vault_bin)?;
    let mut simple = vec![SimpleParams::default(); SIMPLE_ARRAYS];
    for (i, name) in SIMPLE_COLLECTIONS.iter().enumerate() {
        let c = v.find(bp_ice::hash_key(name))?;
        simple[i + 1] = SimpleParams::parse(v.layout(c, 0x90)?)?;
    }
    let debris = |name: &str| -> Option<DebrisParams> { DebrisParams::parse(v.layout(v.find(bp_ice::hash_key(name))?, 0xe0)?) };
    Some(ParticleData { sparks, simple, crashing: debris("383338")?, road_rage: debris("595518")?, ai_trail: debris("608203")? })
}
