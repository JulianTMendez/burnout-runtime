//! The world's time-of-day lighting: keyframes from `ENVIRONMENTSETTINGS` bundles (resource
//! type 0x10012), the 24 h timeline that blends them (0x10013), the sun direction, the analytic
//! sky model, the 9-coefficient irradiance matrices and the fog ("scattering") coefficients, packed
//! into one uniform block ([`LightFrame`]) for the scene and sky shaders.
//!
//! Everything here is pure arithmetic, so it is unit-tested without a GPU. The formulas follow the
//! original's environment manager (`GenerateShaderConstants`, `ComputeKeyLightDirection`,
//! `ComputeSkyColour`, the global irradiance manager and `FindKeyframeInds`); the keyframe layout
//! was checked against the retail PC `000_DLC24HR_*.BUNDLE` records (592-byte 0x10012 resources,
//! version 8, same offsets as the console record up to +0x240).
//!
//! Surface shading is done by the retail techniques themselves: `bp-shaders build` compiles the effect
//! source each `SHADERS.BNDL` technique carries, `crate::technique` translates it to WGSL, and this module
//! supplies the constants those shaders read (key light, irradiance quadrics, fog, shadow cascades). A mesh
//! without a translated technique falls back to the hand-written lighting in `scene.rs`.
//! See research/rendering/lighting.md.
//!
//! Shadows are the retail three-cascade map: `fit_cascades` follows `CalculateShadowMapCameras` and
//! `ComputeBoundingBoxMatrix` (one shared sun camera, then per cascade the minimum-area rotated box around the
//! camera's 0-10.5 / 10.5-34 / 34-120 m slab), packed as bands of one 4096x3072 depth texture.
//!
//! The keyframe also carries the vignette that `postfx.rs` composites and the cloud layers the sky dome (`sky.rs`) draws.

use bytemuck::{Pod, Zeroable};
use glam::{Mat4, Vec2, Vec3};

/// Seconds of day at which the sun is on the horizon (06:30).
const SUN_ELEVATION_ZERO_SECONDS: f32 = 23400.0;
/// 2*pi / 86400.
const RADIANS_PER_SECOND_OF_DAY: f32 = 7.272_205_4e-5;
/// Default time of day (13:00).
pub const DEFAULT_TIME_OF_DAY: f32 = 46800.0;
/// The sun elevation is clamped into 09:00..16:00 so the world is never lit from the side.
const SUN_ELEV_TOD_LOWER_BOUND: f32 = 32400.0;
const SUN_ELEV_TOD_UPPER_BOUND: f32 = 57600.0;
/// Sun rig tuning (degrees): heading, tilt at the horizon, tilt at midday.
const SUN_RIG_ROTATION: f32 = 45.0;
const SUN_TILT_AT_HORIZON: f32 = 20.0;
const SUN_TILT_AT_MIDDAY: f32 = 50.0;
/// The console builds the published colours with a white level of 0.5; its tone map divides it
/// back out. With no post-fx the lit colour is simply left at that scale.
pub const DEFAULT_WHITE_LEVEL: f32 = 0.5;

pub type Rgb = [f32; 3];

/// Sky and fog parameters (`ScatteringData`, keyframe +0x90, 0xA8 bytes).
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct Scattering {
    pub sky_top: Rgb,
    pub sky_hor: Rgb,
    pub sky_sun: Rgb,
    pub sky_hor_pow: f32,
    pub sky_sun_pow: f32,
    pub sky_drk: f32,
    pub sky_hor_bleed_scl: f32,
    pub sky_hor_bleed_pow: f32,
    pub sky_sun_bleed_pow: f32,
    pub scatt_top: Rgb,
    pub scatt_hor: Rgb,
    pub scatt_sun: Rgb,
    pub scatt_hor_pow: f32,
    pub scatt_sun_pow: f32,
    pub scatt_drk: f32,
    pub scatt_hor_bleed_scl: f32,
    pub scatt_hor_bleed_pow: f32,
    pub scatt_sun_bleed_pow: f32,
    /// Fog start and end distance (metres).
    pub scatt_dist: [f32; 2],
    pub scatt_pow: f32,
    pub scatt_cap: f32,
}

/// Light colours (`LightingData`, keyframe +0x140, 0x84 bytes).
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct Lighting {
    pub key_light: Rgb,
    pub specular: Rgb,
    /// Fill from the sun's side, the opposite side, +x/-x relative to the sun heading, up, down.
    pub key_fill: Rgb,
    pub shadow_fill: Rgb,
    pub right_fill: Rgb,
    pub left_fill: Rgb,
    pub up_fill: Rgb,
    pub down_fill: Rgb,
    pub ambient_irradiance_scale: f32,
}

/// Bloom settings (`BloomData`, keyframe +0x10, 0x20 bytes): how much of the bright part of the scene glows.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct Bloom {
    pub luminance: f32,
    pub threshold: f32,
    pub colour: Rgb,
}

/// Screen-border tint (`VignetteData`, keyframe +0x30, 0x50 bytes): angle in degrees, gradient sharpness,
/// the (x, y) scale and centre of the oval, and the inner and outer colours (rgba).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Vignette {
    pub angle: f32,
    pub sharpness: f32,
    pub amount: [f32; 2],
    pub centre: [f32; 2],
    pub inner: [f32; 4],
    pub outer: [f32; 4],
}

impl Default for Vignette {
    /// `VignetteData::Construct`'s defaults (the values a keyframe starts from).
    fn default() -> Self {
        Self {
            angle: 0.0,
            sharpness: 0.33,
            amount: [0.5, 0.6],
            centre: [0.5, 0.7],
            inner: [0.9765, 0.9882, 1.0, 0.0],
            outer: [0.0549, 0.2078, 0.3765, 1.0],
        }
    }
}

/// Cloud layers (`CloudsData`, keyframe +0x1D0, 0x6C bytes): two are authored, the sky draws the first.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct Clouds {
    /// Colour of the lit and the shadowed side of each layer's clouds.
    pub lite: [Rgb; 2],
    pub dark: [Rgb; 2],
    /// The keyframe stores a "negative density"; the sky shader's cloudiness threshold is `1 - density`.
    pub negative_density: [f32; 2],
    /// Width of the soft edge; the shader takes its reciprocal.
    pub feathering: [f32; 2],
    pub opacity: [f32; 2],
    /// Drift speed and texture scale (world metres per texture repeat).
    pub speed: [f32; 2],
    pub scale: [f32; 2],
    /// Direction of the drift, degrees.
    pub direction_angle: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct Keyframe {
    pub scattering: Scattering,
    pub lighting: Lighting,
    pub bloom: Bloom,
    pub vignette: Vignette,
    pub clouds: Clouds,
}

/// Size of the console keyframe record that carries the fields we read.
const KEYFRAME_MIN_LEN: usize = 0x1D0 + 0x6C;
const SCATTERING_AT: usize = 0x90;
const LIGHTING_AT: usize = 0x140;
const CLOUDS_AT: usize = 0x1D0;

fn f32_at(b: &[u8], at: usize) -> f32 {
    f32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}

fn rgb_at(b: &[u8], at: usize) -> Rgb {
    [f32_at(b, at), f32_at(b, at + 4), f32_at(b, at + 8)]
}

impl Keyframe {
    /// Reads a little-endian (PC) 0x10012 keyframe resource. `None` if it is too short or its
    /// version word is not 8.
    pub fn parse(b: &[u8]) -> Option<Self> {
        if b.len() < KEYFRAME_MIN_LEN || u32::from_le_bytes(b[0..4].try_into().ok()?) != 8 {
            return None;
        }
        let s = SCATTERING_AT;
        let scattering = Scattering {
            sky_top: rgb_at(b, s),
            sky_hor: rgb_at(b, s + 0x10),
            sky_sun: rgb_at(b, s + 0x20),
            sky_hor_pow: f32_at(b, s + 0x30),
            sky_sun_pow: f32_at(b, s + 0x34),
            sky_drk: f32_at(b, s + 0x38),
            sky_hor_bleed_scl: f32_at(b, s + 0x3C),
            sky_hor_bleed_pow: f32_at(b, s + 0x40),
            sky_sun_bleed_pow: f32_at(b, s + 0x44),
            scatt_top: rgb_at(b, s + 0x50),
            scatt_hor: rgb_at(b, s + 0x60),
            scatt_sun: rgb_at(b, s + 0x70),
            scatt_hor_pow: f32_at(b, s + 0x80),
            scatt_sun_pow: f32_at(b, s + 0x84),
            scatt_drk: f32_at(b, s + 0x88),
            scatt_hor_bleed_scl: f32_at(b, s + 0x8C),
            scatt_hor_bleed_pow: f32_at(b, s + 0x90),
            scatt_sun_bleed_pow: f32_at(b, s + 0x94),
            scatt_dist: [f32_at(b, s + 0x98), f32_at(b, s + 0x9C)],
            scatt_pow: f32_at(b, s + 0xA0),
            scatt_cap: f32_at(b, s + 0xA4),
        };
        let l = LIGHTING_AT;
        let lighting = Lighting {
            key_light: rgb_at(b, l),
            specular: rgb_at(b, l + 0x10),
            key_fill: rgb_at(b, l + 0x20),
            shadow_fill: rgb_at(b, l + 0x30),
            right_fill: rgb_at(b, l + 0x40),
            left_fill: rgb_at(b, l + 0x50),
            up_fill: rgb_at(b, l + 0x60),
            down_fill: rgb_at(b, l + 0x70),
            ambient_irradiance_scale: f32_at(b, l + 0x80),
        };
        let bloom = Bloom {
            luminance: f32_at(b, 0x10),
            threshold: f32_at(b, 0x14),
            colour: rgb_at(b, 0x20),
        };
        let v = 0x30;
        let vignette = Vignette {
            angle: f32_at(b, v),
            sharpness: f32_at(b, v + 0x04),
            amount: [f32_at(b, v + 0x10), f32_at(b, v + 0x14)],
            centre: [f32_at(b, v + 0x20), f32_at(b, v + 0x24)],
            inner: [
                f32_at(b, v + 0x30),
                f32_at(b, v + 0x34),
                f32_at(b, v + 0x38),
                f32_at(b, v + 0x3C),
            ],
            outer: [
                f32_at(b, v + 0x40),
                f32_at(b, v + 0x44),
                f32_at(b, v + 0x48),
                f32_at(b, v + 0x4C),
            ],
        };
        let c = CLOUDS_AT;
        let pair = |at: usize| [f32_at(b, at), f32_at(b, at + 4)];
        let clouds = Clouds {
            lite: [rgb_at(b, c), rgb_at(b, c + 0x10)],
            dark: [rgb_at(b, c + 0x20), rgb_at(b, c + 0x30)],
            negative_density: pair(c + 0x40),
            feathering: pair(c + 0x48),
            opacity: pair(c + 0x50),
            speed: pair(c + 0x58),
            scale: pair(c + 0x60),
            direction_angle: f32_at(b, c + 0x68),
        };
        Some(Self {
            scattering,
            lighting,
            bloom,
            vignette,
            clouds,
        })
    }

    /// Weighted sum of keyframes (`SetToBlend`, element-wise over every float).
    pub fn blend(parts: &[(f32, &Keyframe)]) -> Keyframe {
        fn mix(parts: &[(f32, f32)]) -> f32 {
            parts.iter().map(|(w, v)| w * v).sum()
        }
        fn mix3(parts: &[(f32, Rgb)]) -> Rgb {
            let c = |i: usize| parts.iter().map(|(w, v)| w * v[i]).sum();
            [c(0), c(1), c(2)]
        }
        macro_rules! s {
            ($f:ident) => {
                mix(&parts
                    .iter()
                    .map(|(w, k)| (*w, k.scattering.$f))
                    .collect::<Vec<_>>())
            };
        }
        macro_rules! s3 {
            ($f:ident) => {
                mix3(
                    &parts
                        .iter()
                        .map(|(w, k)| (*w, k.scattering.$f))
                        .collect::<Vec<_>>(),
                )
            };
        }
        macro_rules! l3 {
            ($f:ident) => {
                mix3(
                    &parts
                        .iter()
                        .map(|(w, k)| (*w, k.lighting.$f))
                        .collect::<Vec<_>>(),
                )
            };
        }
        Keyframe {
            scattering: Scattering {
                sky_top: s3!(sky_top),
                sky_hor: s3!(sky_hor),
                sky_sun: s3!(sky_sun),
                sky_hor_pow: s!(sky_hor_pow),
                sky_sun_pow: s!(sky_sun_pow),
                sky_drk: s!(sky_drk),
                sky_hor_bleed_scl: s!(sky_hor_bleed_scl),
                sky_hor_bleed_pow: s!(sky_hor_bleed_pow),
                sky_sun_bleed_pow: s!(sky_sun_bleed_pow),
                scatt_top: s3!(scatt_top),
                scatt_hor: s3!(scatt_hor),
                scatt_sun: s3!(scatt_sun),
                scatt_hor_pow: s!(scatt_hor_pow),
                scatt_sun_pow: s!(scatt_sun_pow),
                scatt_drk: s!(scatt_drk),
                scatt_hor_bleed_scl: s!(scatt_hor_bleed_scl),
                scatt_hor_bleed_pow: s!(scatt_hor_bleed_pow),
                scatt_sun_bleed_pow: s!(scatt_sun_bleed_pow),
                scatt_dist: [
                    mix(&parts
                        .iter()
                        .map(|(w, k)| (*w, k.scattering.scatt_dist[0]))
                        .collect::<Vec<_>>()),
                    mix(&parts
                        .iter()
                        .map(|(w, k)| (*w, k.scattering.scatt_dist[1]))
                        .collect::<Vec<_>>()),
                ],
                scatt_pow: s!(scatt_pow),
                scatt_cap: s!(scatt_cap),
            },
            lighting: Lighting {
                key_light: l3!(key_light),
                specular: l3!(specular),
                key_fill: l3!(key_fill),
                shadow_fill: l3!(shadow_fill),
                right_fill: l3!(right_fill),
                left_fill: l3!(left_fill),
                up_fill: l3!(up_fill),
                down_fill: l3!(down_fill),
                ambient_irradiance_scale: mix(&parts
                    .iter()
                    .map(|(w, k)| (*w, k.lighting.ambient_irradiance_scale))
                    .collect::<Vec<_>>()),
            },
            bloom: Bloom {
                luminance: mix(&parts
                    .iter()
                    .map(|(w, k)| (*w, k.bloom.luminance))
                    .collect::<Vec<_>>()),
                threshold: mix(&parts
                    .iter()
                    .map(|(w, k)| (*w, k.bloom.threshold))
                    .collect::<Vec<_>>()),
                colour: mix3(
                    &parts
                        .iter()
                        .map(|(w, k)| (*w, k.bloom.colour))
                        .collect::<Vec<_>>(),
                ),
            },
            vignette: {
                let m = |f: &dyn Fn(&Vignette) -> f32| {
                    mix(&parts
                        .iter()
                        .map(|(w, k)| (*w, f(&k.vignette)))
                        .collect::<Vec<_>>())
                };
                Vignette {
                    angle: m(&|v| v.angle),
                    sharpness: m(&|v| v.sharpness),
                    amount: [m(&|v| v.amount[0]), m(&|v| v.amount[1])],
                    centre: [m(&|v| v.centre[0]), m(&|v| v.centre[1])],
                    inner: [
                        m(&|v| v.inner[0]),
                        m(&|v| v.inner[1]),
                        m(&|v| v.inner[2]),
                        m(&|v| v.inner[3]),
                    ],
                    outer: [
                        m(&|v| v.outer[0]),
                        m(&|v| v.outer[1]),
                        m(&|v| v.outer[2]),
                        m(&|v| v.outer[3]),
                    ],
                }
            },
            clouds: {
                let m = |f: &dyn Fn(&Clouds) -> f32| {
                    mix(&parts
                        .iter()
                        .map(|(w, k)| (*w, f(&k.clouds)))
                        .collect::<Vec<_>>())
                };
                let m3 = |f: &dyn Fn(&Clouds) -> Rgb| {
                    mix3(
                        &parts
                            .iter()
                            .map(|(w, k)| (*w, f(&k.clouds)))
                            .collect::<Vec<_>>(),
                    )
                };
                Clouds {
                    lite: [m3(&|c| c.lite[0]), m3(&|c| c.lite[1])],
                    dark: [m3(&|c| c.dark[0]), m3(&|c| c.dark[1])],
                    negative_density: [
                        m(&|c| c.negative_density[0]),
                        m(&|c| c.negative_density[1]),
                    ],
                    feathering: [m(&|c| c.feathering[0]), m(&|c| c.feathering[1])],
                    opacity: [m(&|c| c.opacity[0]), m(&|c| c.opacity[1])],
                    speed: [m(&|c| c.speed[0]), m(&|c| c.speed[1])],
                    scale: [m(&|c| c.scale[0]), m(&|c| c.scale[1])],
                    direction_angle: m(&|c| c.direction_angle),
                }
            },
        }
    }
}

/// A 24 h series of keyframes, `times` in seconds of day, ascending.
pub struct Timeline {
    pub times: Vec<f32>,
    pub frames: Vec<Keyframe>,
}

impl Timeline {
    pub fn new(times: Vec<f32>, frames: Vec<Keyframe>) -> Option<Self> {
        (!frames.is_empty() && times.len() == frames.len()).then_some(Self { times, frames })
    }

    /// `FindKeyframeInds`: the two keyframes around `t` and their weights. Before the first
    /// keyframe or after the last, the end keyframe is held. Returns (later index, its weight,
    /// earlier index, its weight).
    pub fn find(&self, t: f32) -> (usize, f32, usize, f32) {
        let n = self.times.len();
        let i0 = self.times.iter().position(|&k| t < k).unwrap_or(n);
        if i0 == n {
            (n - 1, 0.0, n - 1, 1.0)
        } else if i0 == 0 {
            (0, 1.0, 0, 0.0)
        } else {
            let i1 = i0 - 1;
            let w = (self.times[i0] - t) / (self.times[i0] - self.times[i1]);
            // w is the earlier keyframe's share: 1 at times[i1], 0 at times[i0]
            (i0, 1.0 - w, i1, w)
        }
    }

    pub fn at(&self, t: f32) -> Keyframe {
        let (i0, w0, i1, w1) = self.find(t);
        Keyframe::blend(&[(w0, &self.frames[i0]), (w1, &self.frames[i1])])
    }
}

/// `ComputeKeyLightDirection`: the direction light travels (towards the scene) for a sun angle in
/// radians from the horizon, y up.
pub fn key_light_direction(
    sun_angle: f32,
    rig_rotation_deg: f32,
    tilt_at_horizon_deg: f32,
    tilt_at_midday_deg: f32,
) -> Vec3 {
    let deg = std::f32::consts::PI / 180.0;
    let tilt_h = tilt_at_horizon_deg * deg;
    let midday =
        1.0 - ((sun_angle - std::f32::consts::FRAC_PI_2) * (2.0 / std::f32::consts::PI)).abs();
    let tilt = midday * (tilt_at_midday_deg * deg - tilt_h) + tilt_h;
    let rig = rig_rotation_deg * deg;
    let d = Vec3::new(-sun_angle.cos(), -sun_angle.sin(), 0.0);
    // rotate about X by the tilt, then about Y by the rig heading (row-vector convention)
    let (st, ct) = tilt.sin_cos();
    let (sr, cr) = rig.sin_cos();
    let t = Vec3::new(d.x, d.y * ct - d.z * st, d.y * st + d.z * ct);
    Vec3::new(t.x * cr + t.z * sr, t.y, t.z * cr - t.x * sr)
}

/// The sun direction the world is lit by at `time_of_day` (seconds), with the elevation window
/// applied.
pub fn world_key_light_direction(time_of_day: f32) -> Vec3 {
    let t = time_of_day.clamp(SUN_ELEV_TOD_LOWER_BOUND, SUN_ELEV_TOD_UPPER_BOUND);
    key_light_direction(
        (t - SUN_ELEVATION_ZERO_SECONDS) * RADIANS_PER_SECOND_OF_DAY,
        SUN_RIG_ROTATION,
        SUN_TILT_AT_HORIZON,
        SUN_TILT_AT_MIDDAY,
    )
}

fn xz_len(v: Vec3) -> f32 {
    (v.x * v.x + v.z * v.z).sqrt()
}

fn lerp4(a: [f32; 4], b: [f32; 4], t: f32) -> [f32; 4] {
    std::array::from_fn(|i| a[i] + (b[i] - a[i]) * t)
}

/// `ComputeSkyColour`: the analytic sky for one view direction. `sun_dir` points towards the sun.
/// `top`/`hor`/`sun` carry their exponent or darkening in `.w`; `bleed` is (scale, pow, sun pow).
pub fn sky_colour(
    top: [f32; 4],
    hor: [f32; 4],
    sun: [f32; 4],
    bleed: [f32; 3],
    sun_dir: Vec3,
    dir: Vec3,
) -> Rgb {
    let prod = xz_len(sun_dir) * xz_len(dir);
    let cos_az = if prod >= 0.001 {
        (dir.x * sun_dir.x + dir.z * sun_dir.z) / prod
    } else {
        0.0
    };
    let hor_bleed = ((cos_az + 1.0) * 0.5).max(0.0).powf(bleed[1]);
    let hor_pow = hor[3] * (1.0 + bleed[0] * (1.0 - sun_dir.y) * hor_bleed);
    let top_blend = dir.y.max(0.0).powf(hor_pow);
    let dot = sun_dir.dot(dir);
    let dot_sat = dot.max(0.0);
    let sun_core = dot_sat.powf(sun[3]);
    let sun_bleed = dot_sat.powf(bleed[2]);
    let darkening = top[3] * ((dot + 1.0) * 0.5) + (1.0 - top[3]);
    let c = lerp4(hor, sun, sun_bleed);
    let c = lerp4(c, top, top_blend);
    let c = lerp4(c, sun, sun_core);
    [c[0] * darkening, c[1] * darkening, c[2] * darkening]
}

/// The nine spherical-harmonic coefficients (per colour) the fill colours add up to.
fn sh_basis(v: Vec3) -> [f32; 9] {
    let (x, y, z) = (v.x, v.y, v.z);
    [
        0.282_094_8,
        0.488_603 * y,
        0.488_603 * z,
        0.488_603 * x,
        1.092_548 * x * y,
        1.092_548 * y * z,
        0.315_392 * (3.0 * z * z - 1.0),
        1.092_548 * x * z,
        0.546_274 * (x * x - y * y),
    ]
}

/// `GlobalIrradianceManager::ComputeIrradiance`: one 4x4 matrix per colour channel, evaluated as
/// `E(n) = [n 1] M [n 1]^T`. The key direction must not be vertical.
pub fn irradiance_matrices(key_dir: Vec3, l: &Lighting) -> [Mat4; 3] {
    let up = Vec3::Y;
    let sun_fill = Vec3::new(key_dir.x, 0.0, key_dir.z).normalize_or(Vec3::X);
    let right = up.cross(sun_fill).normalize_or(Vec3::Z);
    let s = l.ambient_irradiance_scale;
    let fills = [
        (l.key_fill, -sun_fill),
        (l.shadow_fill, sun_fill),
        (l.up_fill, -up),
        (l.down_fill, up),
        (l.right_fill, -right),
        (l.left_fill, right),
    ];
    let mut coeffs = [[0.0f32; 3]; 9];
    for (colour, v) in fills {
        let basis = sh_basis(v);
        for (k, b) in basis.iter().enumerate() {
            for c in 0..3 {
                coeffs[k][c] += colour[c] * s * b;
            }
        }
    }
    std::array::from_fn(|c| {
        let [l00, l1m1, l10, l11, l2m2, l2m1, l20, l21, l22] =
            std::array::from_fn(|k| coeffs[k][c]);
        let (c1, c2, c3, c4, c5) = (0.429_043, 0.511_664, 0.743_125, 0.886_227, 0.247_708);
        // columns of the symmetric matrix (x, y, z, 1)
        Mat4::from_cols_array_2d(&[
            [c1 * l22, c1 * l2m2, c1 * l21, c2 * l11],
            [c1 * l2m2, -c1 * l22, c1 * l2m1, c2 * l1m1],
            [c1 * l21, c1 * l2m1, c3 * l20, c2 * l10],
            [c2 * l11, c2 * l1m1, c2 * l10, c4 * l00 - c5 * l20],
        ])
    })
}

/// Irradiance for a unit normal from the matrices [`irradiance_matrices`] returned.
pub fn irradiance(m: &[Mat4; 3], n: Vec3) -> Rgb {
    let v = n.extend(1.0);
    std::array::from_fn(|c| v.dot(m[c] * v))
}

// ---------------------------------------------------------------- shadow cascades

/// Three-cascade shadow map: the cascades cover these camera-depth slabs (metres) and are packed as
/// three 4096x1024 bands of one 4096x3072 depth texture (the size the soft-shadow kernel is written for) (`KAF_SHADOWMAP_SUBSET_FRUSTUM_*_CLIP`,
/// `KU_SHADOW_MAP_*` in the decomp).
pub const CASCADE_SLABS: [(f32, f32); 3] = [(0.0, 10.5), (10.5, 34.0), (34.0, 120.0)];
pub const SHADOW_MAP_WIDTH: u32 = 4096;
pub const SHADOW_BAND_HEIGHT: u32 = 1024;
pub const SHADOW_MAP_HEIGHT: u32 = SHADOW_BAND_HEIGHT * 3;

/// DESIGN: the "improved lighting" look laid over the retail lighting. The retail game lights in gamma space and its
/// composite hard-clips at the white level, so sunlit asphalt saturates to white while shadowed facades get only the
/// keyframe's dim irradiance. These knobs rebalance that without touching the translated retail shaders: they scale
/// the per-frame light block (sun, skylight, fog), soften the shadow-map lookups, and shape the composite's tone curve.
/// [`Look::classic`] is the unmodified retail picture.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Look {
    /// Key (sun) light scale, and its tint (warmer than the keyframe's).
    pub key_scale: f32,
    pub key_tint: Rgb,
    /// Irradiance (skylight / indirect) scale per channel: lifts shadowed surfaces with a sky-blue bias.
    pub sky_fill: Rgb,
    /// The least a shadowed pixel keeps of the key light (0 = retail hard black-out of the sun).
    pub shadow_floor: f32,
    /// 2x2 PCF on every shadow-map lookup (four compare taps instead of one).
    pub shadow_pcf: bool,
    /// Light in linear space: the retail techniques sum light in gamma space (textures are sampled as stored and the
    /// sum of skylight and sun is written straight out), which pushes sunlit mid-tones towards white while shade
    /// stays dark. With this on, colour textures, vertex colours and colour constants are decoded (x^2.2), the light
    /// constants are linearized, and each technique re-encodes its output, so a single product (albedo x light) is
    /// exactly the retail value and only the sums change. See `col_dec` / `col_enc` in `scene::FRAME_WGSL`.
    pub linear_light: bool,
    /// Which inputs [`Look::linear_light`] decodes (diagnostic): 1 colour textures, 2 vertex colours, 4 colour
    /// constants.
    pub linear_mask: u32,
    /// Fog reaches its cap this many times sooner (atmospheric depth); 1 = retail.
    pub haze: f32,
    /// Composite: exposure multiplier, shadow lift (0 = none), highlight shoulder start (>= 1 disables the shoulder,
    /// the retail hard clip), saturation (1 = none).
    pub exposure: f32,
    pub lift: f32,
    pub shoulder: f32,
    pub saturation: f32,
    /// Final grade, after the colour cube: per-channel white balance (the retail keyframes leave a yellow-green cast
    /// on concrete and asphalt) and an S-curve contrast (0 = none, 1 = full smoothstep).
    pub white_balance: Rgb,
    pub contrast: f32,
    /// Fog / haze colour tint (warm, so distance fades into sunlit air rather than grey-green).
    pub fog_tint: Rgb,
    /// Sun specular scale (`KeyLightSpecularColour`): the retail world techniques' Phong lobe turns asphalt into a
    /// mirror when driving towards a low sun.
    pub spec_scale: f32,
    /// Bloom strength scale (the retail bright pass smears that glare into coloured blotches).
    pub bloom_scale: f32,
    /// How much of the retail vignette's hue is kept (1 = retail). Its inner multiplier is green (0.93, 0.98, 0.92)
    /// and its edge one teal (0.32, 0.57, 0.66): on dark pixels that reads as darkening, but sunlit asphalt near
    /// white takes the tint itself and turns cyan. 0 keeps only its luminance.
    pub vignette_hue: f32,
    /// Sky dome colour multipliers: zenith (`TopColour`) and horizon (`HorColour`). The retail model already blends
    /// towards the sun colour along the sun direction; these only deepen the zenith blue and warm the horizon.
    pub sky_top_tint: Rgb,
    pub sky_hor_tint: Rgb,
    /// Horizon exponent scale (`HorColourPow.w`): the zenith colour's share is elevation^pow, so the retail
    /// exponent leaves the sky a camera sees (10-30 degrees up) almost pure horizon colour, which only the retail
    /// vignette's teal multiplier turned blue. < 1 brings the zenith blue down and narrows the pale horizon band.
    pub sky_hor_pow: f32,
    /// Sunlight bounced off the ground into the skylight: ground albedo x visibility. A surface with normal n sees
    /// the lit ground plane with weight (1 - n.y) / 2, so walls get half, undersides all, and roads and roofs
    /// nothing (shaded facades lift without the scene brightening as a whole). 0 = retail.
    pub ground_bounce: f32,
    /// Grain layers of the road-like world techniques: how much of the `detailMapSampler` albedo grain (a 2x
    /// modulate around 0.5) and of the `NormalDetailTextureSampler` tilt is kept (1 = retail). At a grazing sun
    /// the detail normal's N.L swing is most of the asphalt's pixel-to-pixel noise.
    pub detail_albedo: f32,
    pub detail_normal: f32,
}

impl Look {
    pub const fn classic() -> Self {
        Self {
            key_scale: 1.0,
            key_tint: [1.0; 3],
            sky_fill: [1.0; 3],
            shadow_floor: 0.0,
            shadow_pcf: false,
            linear_light: false,
            linear_mask: 7,
            haze: 1.0,
            exposure: 1.0,
            lift: 0.0,
            shoulder: 1.0,
            saturation: 1.0,
            white_balance: [1.0; 3],
            contrast: 0.0,
            fog_tint: [1.0; 3],
            spec_scale: 1.0,
            bloom_scale: 1.0,
            vignette_hue: 1.0,
            sky_top_tint: [1.0; 3],
            sky_hor_tint: [1.0; 3],
            sky_hor_pow: 1.0,
            ground_bounce: 0.0,
            detail_albedo: 1.0,
            detail_normal: 1.0,
        }
    }

    pub const fn enhanced() -> Self {
        Self {
            key_scale: 0.92,
            key_tint: [1.12, 0.98, 0.80],
            sky_fill: [1.22, 1.22, 1.30],
            shadow_floor: 0.08,
            shadow_pcf: true,
            linear_light: false,
            linear_mask: 7,
            haze: 1.45,
            exposure: 1.0,
            lift: 0.3,
            shoulder: 0.7,
            saturation: 1.15,
            white_balance: [1.03, 0.98, 0.97],
            contrast: 0.35,
            fog_tint: [1.15, 1.0, 0.82],
            spec_scale: 1.0,
            bloom_scale: 1.0,
            vignette_hue: 0.0,
            sky_top_tint: [0.6, 0.8, 1.08],
            sky_hor_tint: [1.02, 1.0, 0.96],
            sky_hor_pow: 0.4,
            ground_bounce: 0.18,
            detail_albedo: 0.7,
            detail_normal: 0.45,
        }
    }

    /// The default for this build. Android keeps every part: they are a few ALU ops plus three extra shadow taps.
    pub const fn platform_default() -> Self {
        Self::enhanced()
    }
}

/// Debug views that isolate one lighting contribution (`--light-debug N`, F6 cycles them).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LightDebug {
    Off,
    /// Sun N.L diffuse removed (`KeyLightColour` = 0).
    NoSunDiffuse,
    /// Sun specular lobe removed (`KeyLightSpecularColour` = 0).
    NoSunSpecular,
    /// Skylight / irradiance removed (the quadrics = 0).
    NoSkylight,
    /// Reflection-cube lookups return black.
    NoEnvReflection,
    /// Only the sun specular and the reflection cube (diffuse sun and skylight removed).
    SpecularOnly,
    /// The bloom pass left out of the composite.
    NoBloom,
    /// False colour of the scene before the tone curve, in white-level units: blue < 0.25, cyan < 0.5,
    /// green < 1, yellow < 2, red < 4, magenta above.
    HdrHeatmap,
    /// The bloom buffer alone, as the composite adds it.
    BloomOnly,
    /// The composite without the colour cube and vignette (the retail grade).
    NoGrade,
}

impl LightDebug {
    pub const ALL: [LightDebug; 10] = [
        LightDebug::Off,
        LightDebug::NoSunDiffuse,
        LightDebug::NoSunSpecular,
        LightDebug::NoSkylight,
        LightDebug::NoEnvReflection,
        LightDebug::SpecularOnly,
        LightDebug::NoBloom,
        LightDebug::HdrHeatmap,
        LightDebug::BloomOnly,
        LightDebug::NoGrade,
    ];
}

static LIGHT_DEBUG: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);

pub fn set_light_debug(d: LightDebug) {
    let i = LightDebug::ALL.iter().position(|x| *x == d).unwrap_or(0);
    LIGHT_DEBUG.store(i, std::sync::atomic::Ordering::Relaxed);
}

pub fn light_debug() -> LightDebug {
    LightDebug::ALL[LIGHT_DEBUG.load(std::sync::atomic::Ordering::Relaxed) % LightDebug::ALL.len()]
}

static LOOK: std::sync::RwLock<Look> = std::sync::RwLock::new(Look::platform_default());

/// Sets the lighting look for the following frames (see [`Look`]).
pub fn set_look(look: Look) {
    *LOOK.write().unwrap_or_else(|e| e.into_inner()) = look;
}

pub fn look() -> Look {
    *LOOK.read().unwrap_or_else(|e| e.into_inner())
}

static SHADOW_SHIFT: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);

/// Halves the shadow map's width and height this many times (0 = the retail 4096x3072). Call before `Scene::new`.
pub fn set_shadow_shift(shift: u32) {
    SHADOW_SHIFT.store(shift.min(2), std::sync::atomic::Ordering::Relaxed);
}

/// The shadow map's width and one cascade band's height, after `set_shadow_shift`.
pub fn shadow_dims() -> (u32, u32) {
    let s = SHADOW_SHIFT.load(std::sync::atomic::Ordering::Relaxed);
    (SHADOW_MAP_WIDTH >> s, SHADOW_BAND_HEIGHT >> s)
}
/// Shadows fade out between this distance and the last cascade's far clip (`KF_FADE_START_DISTANCE`).
const SHADOW_FADE_START: f32 = 30.0;
/// `KF_SHADOWMAP_FADE_TO_VALUE`, `KF_BIAS_FRUSTUM_LENGTH`, and the shadow camera's near/far plane offsets.
const SHADOW_FADE_TO: f32 = 0.825;
const SHADOW_BIAS_FRUSTUM_LENGTH: f32 = 500.0;
const SHADOW_NEAR_PLANE_OFFSET: f32 = -450.0;
const SHADOW_FAR_PLANE_OFFSET: f32 = 650.0;
/// The retail light camera (`ShadowMap::CalculateShadowMapCameras`): the focus point sits 7.5 m ahead of the
/// camera and the light's eye 450 m from it toward the sun, looking at the focus with the camera's forward
/// vector as its up reference. All three cascades share that camera and one orthographic depth range.
const SHADOW_FOCUS_AHEAD: f32 = 7.5;
const SHADOW_EYE_OFFSET: f32 = 450.0;
/// `ComputeBoundingBoxMatrix` tries this many orientations of the fitted box over a quarter turn
/// (`KU_NUM_BOUNDING_BOX_ITERATIONS`, dumped from the image).
const BOX_ITERATIONS: usize = 16;
/// `mfIdealAspectRatio`: boxes whose long:short ratio is near this are not penalised.
const SHADOW_IDEAL_ASPECT: f32 = 2.0;
/// `gShadowConstantRowOffset`: added to every cascade's lookup translation (u, v).
const SHADOW_LOOKUP_OFFSET: [f32; 2] = [0.000_390_625, 0.000_255_102_03];

/// One cascade: the orthographic light camera fitted to a slab of the view frustum.
#[derive(Clone, Copy, Debug)]
pub struct ShadowCascade {
    /// World -> light clip space (right-handed, depth 0..1).
    pub view_proj: Mat4,
    /// Far clip of the slab (camera depth).
    pub far: f32,
}

fn unproject(inv: Mat4, x: f32, y: f32, z: f32) -> Vec3 {
    let p = inv * glam::Vec4::new(x, y, z, 1.0);
    p.truncate() / p.w
}

/// The fitted box around the eight corners of a frustum slice, seen in the light's image plane: its centre,
/// the unit direction `u` of the long side, the perpendicular `v` and the half extents along each.
struct FittedBox {
    centre: Vec2,
    u: Vec2,
    v: Vec2,
    half_u: f32,
    half_v: f32,
}

/// `ComputeBoundingBoxMatrix`'s search: rotate a base direction (perpendicular to the line through the near
/// and far face centres) through 16 steps of a quarter turn and keep the orientation whose bounding rectangle
/// has the smallest area, the area weighted up to double when the rectangle is far from the ideal 2:1.
/// `pts` are the near face's four corners then the far face's. The long side becomes the box's x axis
/// (`mbPreferShortAndFatProjection`).
fn fit_box(pts: &[Vec2; 8]) -> FittedBox {
    let mean = |r: std::ops::Range<usize>| r.map(|i| pts[i]).sum::<Vec2>() / 4.0;
    let centre_line = (mean(4..8) - mean(0..4)).try_normalize().unwrap_or(Vec2::X);
    let original_base = Vec2::new(centre_line.y, -centre_line.x);
    let extent = |axis: Vec2| {
        pts.iter().fold((f32::MAX, f32::MIN), |(lo, hi), p| {
            let d = axis.dot(*p);
            (lo.min(d), hi.max(d))
        })
    };
    let step = std::f32::consts::FRAC_PI_2 / BOX_ITERATIONS as f32;
    let mut best: Option<(f32, Vec2, Vec2, (f32, f32), (f32, f32))> = None;
    for i in 0..BOX_ITERATIONS {
        let (sin, cos) = (i as f32 * step).sin_cos();
        let base = Vec2::new(
            original_base.x * cos - original_base.y * sin,
            original_base.x * sin + original_base.y * cos,
        );
        let side = Vec2::new(-base.y, base.x);
        let (eb, es) = (extent(base), extent(side));
        let (width, height) = (eb.1 - eb.0, es.1 - es.0);
        let mut area = width * height;
        let ratio = width.max(height) / width.min(height).max(1e-6);
        let (hi, lo) = (
            ratio.max(SHADOW_IDEAL_ASPECT),
            ratio.min(SHADOW_IDEAL_ASPECT),
        );
        area *= 1.0 + (((hi / lo) - 1.0 - 0.25) * (1.0 / 0.75)).clamp(0.0, 1.0);
        if best.is_none_or(|(a, ..)| area < a) {
            best = Some((area, base, side, eb, es));
        }
    }
    let (_, base, side, eb, es) = best.expect("at least one orientation");
    let centre = base * ((eb.0 + eb.1) * 0.5) + side * ((es.0 + es.1) * 0.5);
    let (half_base, half_side) = ((eb.1 - eb.0) * 0.5, (es.1 - es.0) * 0.5);
    let (u, v, half_u, half_v) = if half_side > half_base {
        (side, -base, half_side, half_base)
    } else {
        (base, side, half_base, half_side)
    };
    FittedBox {
        centre,
        u,
        v,
        half_u: half_u.max(1e-3),
        half_v: half_v.max(1e-3),
    }
}

/// Fits the three cascades to the camera's frustum, as the retail `BOUNDINGBOX` shadow maps do. The light
/// camera is shared (`CalculateShadowMapCameras`); each cascade then gets the minimum-area rotated box around its
/// slice of the camera frustum (`ComputeBoundingBoxMatrix`), scaled onto the cascade's band of the atlas. The
/// retail does not snap the box to the texel grid, and neither does this.
/// `key_dir` is the direction the light travels.
pub fn fit_cascades(cam_view_proj: Mat4, eye: Vec3, key_dir: Vec3) -> [ShadowCascade; 3] {
    let inv = cam_view_proj.inverse();
    let corners = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)];
    let near: [Vec3; 4] = corners.map(|(x, y)| unproject(inv, x, y, 0.0));
    let far: [Vec3; 4] = corners.map(|(x, y)| unproject(inv, x, y, 1.0));
    let forward =
        (unproject(inv, 0.0, 0.0, 1.0) - unproject(inv, 0.0, 0.0, 0.0)).normalize_or(Vec3::Z);
    let depth = |p: Vec3| (p - eye).dot(forward);
    let (dn, df) = (depth(near[0]), depth(far[0]));

    // the shared light camera: z toward the sun, x perpendicular to it and to the camera's forward vector
    let z_axis = (-key_dir).normalize_or(Vec3::Y);
    let light_eye = eye + forward * SHADOW_FOCUS_AHEAD + z_axis * SHADOW_EYE_OFFSET;
    let x_axis = forward.cross(z_axis).try_normalize().unwrap_or(Vec3::X);
    let y_axis = z_axis.cross(x_axis);
    let view = Mat4::from_cols(
        glam::Vec4::new(x_axis.x, y_axis.x, z_axis.x, 0.0),
        glam::Vec4::new(x_axis.y, y_axis.y, z_axis.y, 0.0),
        glam::Vec4::new(x_axis.z, y_axis.z, z_axis.z, 0.0),
        glam::Vec4::new(
            -x_axis.dot(light_eye),
            -y_axis.dot(light_eye),
            -z_axis.dot(light_eye),
            1.0,
        ),
    );
    // depth 0..1 over the retail near/far offsets (-450..650 m along the view direction, which is -z)
    let (znear, zfar) = (SHADOW_NEAR_PLANE_OFFSET, SHADOW_FAR_PLANE_OFFSET);
    let range = zfar - znear;

    std::array::from_fn(|i| {
        let (a, b) = CASCADE_SLABS[i];
        let a = a.max(dn);
        let b = b.min(df).max(a + 0.01);
        let at = |d: f32, k: usize| {
            near[k].lerp(far[k], ((d - dn) / (df - dn).max(1e-3)).clamp(0.0, 1.0))
        };
        let mut pts = [Vec2::ZERO; 8];
        for k in 0..4 {
            let (n, f) = (
                view.transform_point3(at(a, k)),
                view.transform_point3(at(b, k)),
            );
            pts[k] = Vec2::new(n.x, n.y);
            pts[4 + k] = Vec2::new(f.x, f.y);
        }
        let fit = fit_box(&pts);
        // box -> [-1, 1]^2, then the shared depth range
        let rows = [
            [
                fit.u.x / fit.half_u,
                fit.u.y / fit.half_u,
                0.0,
                -fit.u.dot(fit.centre) / fit.half_u,
            ],
            [
                fit.v.x / fit.half_v,
                fit.v.y / fit.half_v,
                0.0,
                -fit.v.dot(fit.centre) / fit.half_v,
            ],
            [0.0, 0.0, -1.0 / range, -znear / range],
            [0.0, 0.0, 0.0, 1.0],
        ];
        let clip = Mat4::from_cols_array_2d(&rows).transpose();
        ShadowCascade {
            view_proj: clip * view,
            far: b,
        }
    })
}

/// `ShadowMap_WorldToLight[i]`: world -> (u, v in the 1x3 atlas, depth), column-vector form.
pub fn shadow_atlas_matrix(c: &ShadowCascade, band: usize) -> Mat4 {
    let atlas = Mat4::from_cols_array_2d(&[
        [0.5, 0.0, 0.0, 0.0],
        [0.0, -0.5 / 3.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [
            0.5 + SHADOW_LOOKUP_OFFSET[0],
            (band as f32 + 0.5) / 3.0 + SHADOW_LOOKUP_OFFSET[1],
            0.0,
            1.0,
        ],
    ]);
    atlas * c.view_proj
}

/// `ShadowMap_Constants` and `ShadowMap_Constants2` (`ShadowMap::SetConstants`).
pub fn shadow_constants(cascades: &[ShadowCascade; 3]) -> ([f32; 4], [f32; 4]) {
    shadow_constants_for(cascades, active_cascades())
}

static ACTIVE_CASCADES: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(3);

/// How many cascades get casters (1 to 3). With fewer, shadows fade out by the last one's far clip instead of
/// ending abruptly where the empty cascades begin.
pub fn set_active_cascades(n: usize) {
    ACTIVE_CASCADES.store(n.clamp(1, 3), std::sync::atomic::Ordering::Relaxed);
}

fn active_cascades() -> usize {
    ACTIVE_CASCADES.load(std::sync::atomic::Ordering::Relaxed)
}

fn shadow_constants_for(cascades: &[ShadowCascade; 3], active: usize) -> ([f32; 4], [f32; 4]) {
    let far2 = cascades[2].far;
    // the fade ends where the last cascade with casters does; it starts at 30 m, or earlier when that is close
    let end = cascades[active.clamp(1, 3) - 1].far;
    let start = SHADOW_FADE_START.min(end * 0.6);
    let fade_scale = if (end - start).abs() > 0.001 {
        end / (end - start)
    } else {
        1.0
    };
    (
        [cascades[0].far, cascades[1].far, far2, fade_scale],
        [
            (cascades[0].far + cascades[1].far) * 0.5,
            SHADOW_FADE_TO,
            SHADOW_BIAS_FRUSTUM_LENGTH / (SHADOW_FAR_PLANE_OFFSET - SHADOW_NEAR_PLANE_OFFSET),
            fade_scale / end,
        ],
    )
}

/// Edge of one face of the reflection cube map (`KU_ENV_MAP_FACE_SIZE`).
pub const ENV_FACE_SIZE: u32 = 128;
/// Near and far planes of the face cameras (the far plane is the console's 10000 m, which only the sky reaches).
pub const ENV_NEAR: f32 = 0.5;
pub const ENV_FAR: f32 = 10000.0;

/// World-space forward and up vectors of the six cube faces, in cube-texture layer order (+x, -x, +y, -y, +z, -z
/// of the cube's own frame). The cube is addressed in a left-handed frame (the way D3D and Vulkan define cube
/// lookups) while the world is right-handed, so the cube's z axis is the world's -z: the shader flips z before
/// the lookup, and the +z/-z faces look along the world's -z/+z.
const ENV_FACES: [([f32; 3], [f32; 3]); 6] = [
    ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
    ([-1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
    ([0.0, 1.0, 0.0], [0.0, 0.0, 1.0]),
    ([0.0, -1.0, 0.0], [0.0, 0.0, -1.0]),
    ([0.0, 0.0, -1.0], [0.0, 1.0, 0.0]),
    ([0.0, 0.0, 1.0], [0.0, 1.0, 0.0]),
];

/// World -> clip for face `face` of the reflection cube map centred on `centre`: a 90 degree square view.
pub fn env_face_view_proj(face: usize, centre: Vec3) -> Mat4 {
    let (forward, up) = ENV_FACES[face % 6];
    let view = Mat4::look_to_rh(centre, Vec3::from(forward), Vec3::from(up));
    Mat4::perspective_rh(std::f32::consts::FRAC_PI_2, 1.0, ENV_NEAR, ENV_FAR) * view
}

/// The retail world shaders read the irradiance as a "quadric": two packed matrices
/// (`IrradianceQuadricA/B`) instead of the nine-coefficient form, with z^2 folded away because the
/// normal is unit length (`GenerateShaderConstantsForQuadricIrradiance`). Returned as rows:
/// A row 0 = (constant R, G, B, 0); A rows 1-3 = (x, y, z, xx) coefficients of R, G, B;
/// B rows 0-2 = (xy, yz, zx, yy) coefficients of R, G, B; B row 3 = (0, 0, 0, 1).
pub fn quadric_irradiance(m: &[Mat4; 3]) -> ([[f32; 4]; 4], [[f32; 4]; 4]) {
    let mut a = [[0.0f32; 4]; 4];
    let mut b = [[0.0f32; 4]; 4];
    for (c, mat) in m.iter().enumerate() {
        // matrices are symmetric, so (row, col) order does not matter
        let e = |r: usize, k: usize| mat.col(k)[r];
        let czz = e(2, 2);
        a[0][c] = e(3, 3) + czz;
        a[c + 1] = [2.0 * e(0, 3), 2.0 * e(1, 3), 2.0 * e(2, 3), e(0, 0) - czz];
        b[c] = [2.0 * e(0, 1), 2.0 * e(1, 2), 2.0 * e(2, 0), e(1, 1) - czz];
    }
    b[3] = [0.0, 0.0, 0.0, 1.0];
    (a, b)
}

/// `ComputeIrradianceFast` from the retail world shaders (before the saturate): the CPU reference
/// for what the vertex shader computes.
pub fn quadric_eval(a: &[[f32; 4]; 4], b: &[[f32; 4]; 4], n: Vec3) -> Rgb {
    let nx = [n.x, n.y, n.z, n.x * n.x];
    let ny = [n.x * n.y, n.y * n.z, n.z * n.x, n.y * n.y];
    let dot = |r: &[f32; 4], v: &[f32; 4]| r[0] * v[0] + r[1] * v[1] + r[2] * v[2] + r[3] * v[3];
    std::array::from_fn(|c| a[0][c] + dot(&a[c + 1], &nx) + dot(&b[c], &ny))
}

/// The display gamma [`Look::linear_light`] decodes and re-encodes with.
pub const GAMMA: f32 = 2.2;

/// Fits the irradiance quadric (per channel: constant, x, y, z, x^2, xy, yz, zx, y^2) to `f` of the quadric
/// (`a`, `b`) over the sphere, by least squares over evenly spread directions. B row 3 is kept.
pub fn refit_quadric(a: &[[f32; 4]; 4], b: &[[f32; 4]; 4], f: impl Fn(f32) -> f32) -> ([[f32; 4]; 4], [[f32; 4]; 4]) {
    refit_quadric_with(a, b, |_, e| e.map(&f))
}

/// Fits the irradiance quadric to `f(direction, irradiance of (a, b) there)` over the sphere.
pub fn refit_quadric_with(
    a: &[[f32; 4]; 4],
    b: &[[f32; 4]; 4],
    f: impl Fn(Vec3, Rgb) -> Rgb,
) -> ([[f32; 4]; 4], [[f32; 4]; 4]) {
    const N: usize = 256;
    let basis = |n: Vec3| [1.0, n.x, n.y, n.z, n.x * n.x, n.x * n.y, n.y * n.z, n.z * n.x, n.y * n.y];
    let mut ata = [[0.0f64; 9]; 9];
    let mut atb = [[0.0f64; 9]; 3];
    for i in 0..N {
        // Fibonacci sphere
        let y = 1.0 - 2.0 * (i as f32 + 0.5) / N as f32;
        let r = (1.0 - y * y).max(0.0).sqrt();
        let t = i as f32 * 2.399_963;
        let n = Vec3::new(r * t.cos(), y, r * t.sin());
        let phi = basis(n);
        let e = f(n, quadric_eval(a, b, n));
        for j in 0..9 {
            for k in 0..9 {
                ata[j][k] += (phi[j] * phi[k]) as f64;
            }
            for c in 0..3 {
                atb[c][j] += (phi[j] * e[c]) as f64;
            }
        }
    }
    let mut qa = [[0.0f32; 4]; 4];
    let mut qb = *b;
    for c in 0..3 {
        let x = solve9(ata, atb[c]);
        qa[0][c] = x[0] as f32;
        qa[c + 1] = [x[1] as f32, x[2] as f32, x[3] as f32, x[4] as f32];
        qb[c] = [x[5] as f32, x[6] as f32, x[7] as f32, x[8] as f32];
    }
    qa[0][3] = a[0][3];
    (qa, qb)
}

/// Gaussian elimination with partial pivoting for the 9x9 normal equations.
fn solve9(mut m: [[f64; 9]; 9], mut v: [f64; 9]) -> [f64; 9] {
    for col in 0..9 {
        let p = (col..9).max_by(|&i, &j| m[i][col].abs().total_cmp(&m[j][col].abs())).unwrap_or(col);
        m.swap(col, p);
        v.swap(col, p);
        let d = m[col][col];
        if d.abs() < 1e-12 {
            continue;
        }
        for r in 0..9 {
            if r != col {
                let k = m[r][col] / d;
                for c in col..9 {
                    m[r][c] -= k * m[col][c];
                }
                v[r] -= k * v[col];
            }
        }
    }
    std::array::from_fn(|i| if m[i][i].abs() < 1e-12 { 0.0 } else { v[i] / m[i][i] })
}

/// Everything the scene and sky shaders read per frame (uniform block, 752 bytes). Colours that the
/// console scales by the white level are scaled here, exactly as `GenerateShaderConstants` does.
#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable, Debug)]
pub struct LightFrame {
    pub inv_view_proj: [[f32; 4]; 4],
    /// xyz = eye position.
    pub eye: [f32; 4],
    /// xyz = direction the key light travels (towards the scene), w = white level.
    pub key_dir: [f32; 4],
    /// `KeyLightColour`, white level applied.
    pub key_col: [f32; 4],
    /// `KeyLightSpecularColour`, white level applied.
    pub key_spec: [f32; 4],
    /// `IrradianceQuadricA` rows, white level applied.
    pub qa: [[f32; 4]; 4],
    /// `IrradianceQuadricB` rows, white level applied (row 3 stays (0,0,0,1)).
    pub qb: [[f32; 4]; 4],
    /// `FogColourPlusWhiteLevel`: the scattering horizon colour x white level, white level in w.
    pub fog_col: [f32; 4],
    /// `ScattCoeffs` (1/(far-near), near/(far-near), pow, cap): amount = pow(saturate(d*x - y), z) * w.
    pub sc_coeffs: [f32; 4],
    /// The sky dome's inputs (colours not yet white-level scaled; the sky shader does that).
    pub sky_top: [f32; 4],
    pub sky_hor: [f32; 4],
    pub sky_sun: [f32; 4],
    pub sky_bleed: [f32; 4],
    /// `ShadowMap_WorldToLight[3]` (column-vector form).
    pub shadow_to_light: [[[f32; 4]; 4]; 3],
    /// `ShadowMap_Constants`, `ShadowMap_Constants2`.
    pub shadow_c1: [f32; 4],
    pub shadow_c2: [f32; 4],
    /// (A, B, 1, 0): the retail `ViewProjectionModified` row 3. Its rows 0, 1 are the clip x and y rows and
    /// row 2 the clip w row; clip z = A * w + B and clip w = 1 * w + 0, which reproduces a perspective view-projection.
    pub vp_zw: [f32; 4],
    /// The sky dome's cloud inputs (layer 0): `g_liteColour` and `g_darkColour` (the authored colours, scaled by the
    /// white level and, as `BrnSkyDomeManager::Render` does, by 2), `g_layerCloudiness` (1 - negative density),
    /// `g_layerInvFeather`, `g_layerAlphas`, `g_textureScaleAndOffsets` (scroll offset xy, scale zw) and
    /// `g_domeRanges` (zenith distance, 1 / (horizon - zenith) distance, distance falloff).
    pub cloud_lite: [f32; 4],
    pub cloud_dark: [f32; 4],
    pub cloud_density: [f32; 4],
    pub cloud_feather: [f32; 4],
    pub cloud_opacity: [f32; 4],
    pub cloud_uv: [f32; 4],
    pub dome_ranges: [f32; 4],
    /// [`Look`] shader inputs: (PCF texel width, PCF texel height (0 = single tap), shadow floor, 0).
    pub look: [f32; 4],
    /// (linear light on (1) / off (0), 0, 0, 0); see [`Look::linear_light`].
    pub look2: [f32; 4],
    /// (detail albedo kept, detail normal kept, 0, 0); see [`Look::detail_albedo`].
    pub look3: [f32; 4],
}

fn v4(c: Rgb, w: f32) -> [f32; 4] {
    [c[0], c[1], c[2], w]
}

impl LightFrame {
    /// `cloud_offset` is the accumulated scroll of the first cloud layer (see `sky::CloudScroll`).
    pub fn new(
        kf: &Keyframe,
        time_of_day: f32,
        view_proj: Mat4,
        eye: Vec3,
        cascades: &[ShadowCascade; 3],
        cloud_offset: [f32; 2],
    ) -> Self {
        let key_dir = world_key_light_direction(time_of_day);
        let white = DEFAULT_WHITE_LEVEL;
        let s = &kf.scattering;
        let l = &kf.lighting;
        let irr = irradiance_matrices(key_dir, l);
        let (mut qa, mut qb) = quadric_irradiance(&irr);
        let look = look();
        // skylight fill per channel: qa row 0 holds the constant rgb, rows 1-3 and qb rows 0-2 one channel each
        let f = look.sky_fill;
        for (c, k) in f.iter().enumerate() {
            qa[0][c] *= k;
            for v in qa[c + 1].iter_mut().chain(qb[c].iter_mut()) {
                *v *= k;
            }
        }
        // ScaleMatrixRows scales every lane of the matrices before the quadric is packed; the pack is
        // linear except for B row 3's constant, so scaling the packed rows is equivalent.
        for row in qa.iter_mut().chain(qb.iter_mut().take(3)) {
            for v in row.iter_mut() {
                *v *= white;
            }
        }
        let scale = |c: Rgb| [c[0] * white, c[1] * white, c[2] * white, 0.0];
        let range = (s.scatt_dist[1] - s.scatt_dist[0]).max(1e-3) / look.haze.max(0.1);
        let inv = 1.0 / range;
        let mut fog_col = scale(s.scatt_hor);
        for (c, t) in fog_col.iter_mut().zip(look.fog_tint) {
            *c *= t;
        }
        fog_col[3] = white;
        let cl = &kf.clouds;
        let cloud_scale = cl.scale[0] * crate::sky::CLOUD_SCALE_TO_UV;
        let (zenith, horizon) = (
            crate::sky::zenith_distance(),
            crate::sky::horizon_distance(),
        );
        let inv_feather = |f: f32| 1.0 / f.max(1e-4);
        let mut frame = Self {
            inv_view_proj: view_proj.inverse().to_cols_array_2d(),
            eye: v4(eye.to_array(), 0.0),
            key_dir: v4(key_dir.to_array(), white),
            key_col: {
                let k = scale(l.key_light);
                let t = look.key_tint;
                [
                    k[0] * t[0] * look.key_scale,
                    k[1] * t[1] * look.key_scale,
                    k[2] * t[2] * look.key_scale,
                    0.0,
                ]
            },
            key_spec: {
                let k = scale(l.specular);
                [k[0] * look.spec_scale, k[1] * look.spec_scale, k[2] * look.spec_scale, 0.0]
            },
            qa,
            qb,
            fog_col,
            sc_coeffs: [inv, s.scatt_dist[0] * inv, s.scatt_pow, s.scatt_cap],
            sky_top: {
                let t = look.sky_top_tint;
                [s.sky_top[0] * t[0], s.sky_top[1] * t[1], s.sky_top[2] * t[2], s.sky_drk]
            },
            sky_hor: {
                let t = look.sky_hor_tint;
                [s.sky_hor[0] * t[0], s.sky_hor[1] * t[1], s.sky_hor[2] * t[2], s.sky_hor_pow * look.sky_hor_pow]
            },
            sky_sun: v4(s.sky_sun, s.sky_sun_pow),
            sky_bleed: [
                s.sky_hor_bleed_scl,
                s.sky_hor_bleed_pow,
                s.sky_sun_bleed_pow,
                0.0,
            ],
            shadow_to_light: std::array::from_fn(|i| {
                shadow_atlas_matrix(&cascades[i], i).to_cols_array_2d()
            }),
            shadow_c1: shadow_constants(cascades).0,
            shadow_c2: shadow_constants(cascades).1,
            vp_zw: {
                let row = |r: usize| {
                    glam::Vec4::new(
                        view_proj.col(0)[r],
                        view_proj.col(1)[r],
                        view_proj.col(2)[r],
                        view_proj.col(3)[r],
                    )
                };
                let (z, w) = (row(2), row(3));
                let a = z.truncate().dot(w.truncate()) / w.truncate().length_squared().max(1e-12);
                [a, z.w - a * w.w, 1.0, 0.0]
            },
            // the cloud colours are pushed at twice (keyframe x white level): the authored colour at the console's white level
            cloud_lite: [
                cl.lite[0][0] * white * 2.0,
                cl.lite[0][1] * white * 2.0,
                cl.lite[0][2] * white * 2.0,
                white * 2.0,
            ],
            cloud_dark: [
                cl.dark[0][0] * white * 2.0,
                cl.dark[0][1] * white * 2.0,
                cl.dark[0][2] * white * 2.0,
                white * 2.0,
            ],
            cloud_density: [
                1.0 - cl.negative_density[0],
                1.0 - cl.negative_density[1],
                0.0,
                0.0,
            ],
            cloud_feather: [
                inv_feather(cl.feathering[0]),
                inv_feather(cl.feathering[1]),
                0.0,
                0.0,
            ],
            cloud_opacity: [cl.opacity[0], cl.opacity[1], 0.0, 0.0],
            cloud_uv: [cloud_offset[0], cloud_offset[1], cloud_scale, cloud_scale],
            dome_ranges: [
                zenith,
                1.0 / (horizon - zenith),
                crate::sky::CLOUD_DISTANCE_CURVE,
                0.0,
            ],
            look2: [0.0; 4],
            look3: [1.0, 1.0, 0.0, 0.0],
            look: {
                let (w, band) = shadow_dims();
                if look.shadow_pcf {
                    [
                        0.5 / w as f32,
                        0.5 / (band * 3) as f32,
                        look.shadow_floor,
                        0.0,
                    ]
                } else {
                    [0.0, 0.0, look.shadow_floor, 0.0]
                }
            },
        };
        frame.look[3] = 1.0;
        frame.look3 = [look.detail_albedo, look.detail_normal, 0.0, 0.0];
        if look.ground_bounce > 0.0 {
            // sunlight on the ground (N.L of a flat ground with the sun's elevation), reflected with the ground's
            // albedo, seen through the (1 - n.y) / 2 view factor; key_col already carries the white level
            let elev = (-frame.key_dir[1]).max(0.0);
            let g = [0, 1, 2].map(|c| frame.key_col[c] * elev * look.ground_bounce);
            let (qa, qb) = refit_quadric_with(&frame.qa, &frame.qb, |n, e| {
                let w = (1.0 - n.y) * 0.5;
                [e[0] + g[0] * w, e[1] + g[1] * w, e[2] + g[2] * w]
            });
            frame.qa = qa;
            frame.qb = qb;
        }
        if look.linear_light {
            frame.linearize(white);
        }
        frame.apply_debug(light_debug());
        frame
    }

    /// Converts the light constants for [`Look::linear_light`]: a colour carrying the white level, w * c, becomes
    /// w * c^2.2, so the techniques' re-encode (w * (x / w)^(1 / 2.2)) gives back the retail value for one light.
    /// The irradiance quadric is not linear in its result, so it is re-fitted to the linearized irradiance.
    fn linearize(&mut self, white: f32) {
        let lin = |v: f32, w: f32| if w > 0.0 { w * (v.max(0.0) / w).powf(GAMMA) } else { 0.0 };
        let lin3 = |c: &mut [f32; 4], w: f32| {
            for v in c.iter_mut().take(3) {
                *v = lin(*v, w);
            }
        };
        lin3(&mut self.key_col, white);
        lin3(&mut self.key_spec, white);
        lin3(&mut self.fog_col, white);
        // the sky colours are pushed unscaled (the sky programs scale them), the clouds at twice the white level
        lin3(&mut self.sky_top, 1.0);
        lin3(&mut self.sky_hor, 1.0);
        lin3(&mut self.sky_sun, 1.0);
        lin3(&mut self.cloud_lite, white * 2.0);
        lin3(&mut self.cloud_dark, white * 2.0);
        let (qa, qb) = refit_quadric(&self.qa, &self.qb, |v| lin(v, white));
        self.qa = qa;
        self.qb = qb;
        let m = look().linear_mask;
        let bit = |b: u32| if m & b != 0 { 1.0 } else { 0.0 };
        self.look2 = [1.0, bit(1), bit(2), bit(4)];
    }

    /// Removes the lighting terms a [`LightDebug`] mode isolates. Every technique reads them from this block, so
    /// zeroing a term here takes it out of every surface (env reflections through `look.w`, see `cube_env`).
    fn apply_debug(&mut self, d: LightDebug) {
        let (diffuse, spec, sky, env) = match d {
            LightDebug::Off
            | LightDebug::NoBloom
            | LightDebug::HdrHeatmap
            | LightDebug::BloomOnly
            | LightDebug::NoGrade => (true, true, true, true),
            LightDebug::NoSunDiffuse => (false, true, true, true),
            LightDebug::NoSunSpecular => (true, false, true, true),
            LightDebug::NoSkylight => (true, true, false, true),
            LightDebug::NoEnvReflection => (true, true, true, false),
            LightDebug::SpecularOnly => (false, true, false, true),
        };
        if !diffuse {
            self.key_col = [0.0; 4];
        }
        if !spec {
            self.key_spec = [0.0; 4];
        }
        if !sky {
            self.qa = [[0.0; 4]; 4];
            for row in self.qb.iter_mut().take(3) {
                *row = [0.0; 4];
            }
        }
        if !env {
            self.look[3] = 0.0;
        }
    }
}

/// A plain midday keyframe used until an environment bundle is loaded (the sunny DLC
/// keyframe's 12:00 values, rounded).
pub fn default_keyframe() -> Keyframe {
    Keyframe {
        scattering: Scattering {
            sky_top: [0.011, 0.869, 1.588],
            sky_hor: [1.301, 0.836, 0.346],
            sky_sun: [1.201, 1.037, 0.779],
            sky_hor_pow: 0.9,
            sky_sun_pow: 13.1,
            sky_drk: 0.0,
            sky_hor_bleed_scl: 2.1,
            sky_hor_bleed_pow: 4.3,
            sky_sun_bleed_pow: 6.7,
            scatt_top: [0.0, 0.1, 0.3],
            scatt_hor: [0.393, 0.562, 0.747],
            scatt_sun: [1.0, 1.0, 1.0],
            scatt_hor_pow: 0.0,
            scatt_sun_pow: 0.0,
            scatt_drk: 0.0,
            scatt_hor_bleed_scl: 0.01,
            scatt_hor_bleed_pow: 0.01,
            scatt_sun_bleed_pow: 0.01,
            scatt_dist: [24.2, 1500.0],
            scatt_pow: 1.0,
            scatt_cap: 0.83,
        },
        lighting: Lighting {
            key_light: [1.301, 0.9, 0.323],
            specular: [1.296, 0.871, 0.442],
            key_fill: [0.782, 0.961, 1.048],
            shadow_fill: [0.217, 0.334, 0.458],
            right_fill: [0.383, 0.522, 0.588],
            left_fill: [0.555, 0.75, 0.844],
            up_fill: [0.319, 0.243, 0.189],
            down_fill: [0.515, 0.692, 0.869],
            ambient_irradiance_scale: 0.58,
        },
        bloom: Bloom {
            luminance: 0.98,
            threshold: 0.77,
            colour: [1.0, 1.0, 1.0],
        },
        vignette: Vignette::default(),
        clouds: Clouds {
            lite: [[0.753, 0.753, 0.753], [0.0; 3]],
            dark: [[1.0, 0.985, 0.924], [0.0; 3]],
            negative_density: [1.0, 0.0],
            feathering: [1.1, 0.1],
            opacity: [0.5, 0.0],
            speed: [3.0, 6.0],
            scale: [1.0, 7000.0],
            direction_angle: 0.0,
        },
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Re-fitting the irradiance quadric through the identity gives it back, and through the linearization it
    /// matches the linearized irradiance closely in every direction.
    #[test]
    fn the_quadric_refit_reproduces_and_linearizes() {
        let kf = default_keyframe();
        let irr = irradiance_matrices(world_key_light_direction(13.0 * 3600.0), &kf.lighting);
        let (a, b) = quadric_irradiance(&irr);
        let (a2, b2) = refit_quadric(&a, &b, |v| v);
        let (al, bl) = refit_quadric(&a, &b, |v| v.max(0.0).powf(GAMMA));
        for n in [Vec3::Y, -Vec3::Y, Vec3::X, Vec3::new(0.3, 0.5, -0.8).normalize()] {
            let (e, e2, el) = (quadric_eval(&a, &b, n), quadric_eval(&a2, &b2, n), quadric_eval(&al, &bl, n));
            for c in 0..3 {
                assert!((e[c] - e2[c]).abs() < 1e-4, "{n:?} {e:?} {e2:?}");
                assert!((e[c].max(0.0).powf(GAMMA) - el[c]).abs() < 0.03, "{n:?} {e:?} {el:?}");
            }
        }
    }

    #[test]
    fn sun_is_unit_and_above_horizon_at_midday() {
        let d = world_key_light_direction(DEFAULT_TIME_OF_DAY);
        assert!((d.length() - 1.0).abs() < 1e-4);
        // light travels downwards
        assert!(d.y < -0.5, "{d:?}");
    }

    #[test]
    fn sun_elevation_is_clamped_to_the_window() {
        assert_eq!(
            world_key_light_direction(0.0),
            world_key_light_direction(SUN_ELEV_TOD_LOWER_BOUND)
        );
        assert_eq!(
            world_key_light_direction(86000.0),
            world_key_light_direction(SUN_ELEV_TOD_UPPER_BOUND)
        );
    }

    #[test]
    fn timeline_holds_ends_and_interpolates() {
        let a = Keyframe::default();
        let mut b = Keyframe::default();
        b.lighting.ambient_irradiance_scale = 1.0;
        let t = Timeline::new(vec![0.0, 100.0], vec![a, b]).unwrap();
        assert_eq!(t.at(-5.0).lighting.ambient_irradiance_scale, 0.0);
        assert_eq!(t.at(500.0).lighting.ambient_irradiance_scale, 1.0);
        assert!((t.at(25.0).lighting.ambient_irradiance_scale - 0.25).abs() < 1e-6);
    }

    #[test]
    fn uniform_fills_give_uniform_irradiance() {
        let mut l = default_keyframe().lighting;
        let c = [0.5, 0.5, 0.5];
        l.key_fill = c;
        l.shadow_fill = c;
        l.right_fill = c;
        l.left_fill = c;
        l.up_fill = c;
        l.down_fill = c;
        l.ambient_irradiance_scale = 1.0;
        let m = irradiance_matrices(world_key_light_direction(DEFAULT_TIME_OF_DAY), &l);
        let a = irradiance(&m, Vec3::Y);
        for n in [
            Vec3::X,
            Vec3::NEG_Y,
            Vec3::Z,
            Vec3::new(1.0, 1.0, 1.0).normalize(),
        ] {
            let e = irradiance(&m, n);
            for i in 0..3 {
                assert!((e[i] - a[i]).abs() < 0.02, "{n:?}: {e:?} vs {a:?}");
            }
        }
    }

    #[test]
    fn the_up_fill_lights_surfaces_that_face_down() {
        let mut l = default_keyframe().lighting;
        l.up_fill = [1.0, 1.0, 1.0];
        l.down_fill = [0.0, 0.0, 0.0];
        l.key_fill = [0.0; 3];
        l.shadow_fill = [0.0; 3];
        l.right_fill = [0.0; 3];
        l.left_fill = [0.0; 3];
        let m = irradiance_matrices(world_key_light_direction(DEFAULT_TIME_OF_DAY), &l);
        // The "up" fill is lit from below the surface (the coefficient direction is -up),
        // exactly as the original builds it, so it favours the surface whose normal faces -up.
        assert!(irradiance(&m, Vec3::NEG_Y)[0] > irradiance(&m, Vec3::Y)[0]);
    }

    #[test]
    fn sky_is_horizon_coloured_at_the_horizon_and_blue_overhead() {
        let k = default_keyframe();
        let s = &k.scattering;
        let sun = -world_key_light_direction(DEFAULT_TIME_OF_DAY);
        let top = v4(s.sky_top, s.sky_drk);
        let hor = v4(s.sky_hor, s.sky_hor_pow);
        let sn = v4(s.sky_sun, s.sky_sun_pow);
        let bleed = [
            s.sky_hor_bleed_scl,
            s.sky_hor_bleed_pow,
            s.sky_sun_bleed_pow,
        ];
        let away = Vec3::new(-sun.x, 0.0, -sun.z).normalize();
        let horizon = sky_colour(top, hor, sn, bleed, sun, away);
        let zenith = sky_colour(top, hor, sn, bleed, sun, Vec3::Y);
        assert!(horizon[0] > horizon[2], "{horizon:?}");
        assert!(zenith[2] > zenith[0], "{zenith:?}");
    }

    #[test]
    fn the_quadric_form_matches_the_matrix_form_for_unit_normals() {
        let key_dir = world_key_light_direction(DEFAULT_TIME_OF_DAY);
        let m = irradiance_matrices(key_dir, &default_keyframe().lighting);
        let (a, b) = quadric_irradiance(&m);
        assert_eq!(b[3], [0.0, 0.0, 0.0, 1.0]);
        for n in [
            Vec3::X,
            Vec3::Y,
            Vec3::NEG_Z,
            Vec3::new(0.3, -0.5, 0.8).normalize(),
            Vec3::new(-1.0, 2.0, 0.5).normalize(),
        ] {
            let q = quadric_eval(&a, &b, n);
            let e = irradiance(&m, n);
            for c in 0..3 {
                assert!(
                    (q[c] - e[c]).abs() < 1e-4,
                    "{n:?}: quadric {q:?} vs matrix {e:?}"
                );
            }
        }
    }

    fn test_camera() -> (Mat4, Vec3) {
        let eye = Vec3::new(10.0, 3.0, -20.0);
        let view = Mat4::look_to_rh(eye, Vec3::new(0.3, -0.05, 1.0).normalize(), Vec3::Y);
        (
            Mat4::perspective_rh(1.0, 16.0 / 9.0, 0.25, 700.0) * view,
            eye,
        )
    }

    fn forward_of(vp: Mat4) -> Vec3 {
        (vp.inverse().project_point3(Vec3::new(0.0, 0.0, 1.0))
            - vp.inverse().project_point3(Vec3::new(0.0, 0.0, 0.0)))
        .normalize()
    }

    #[test]
    fn with_two_cascades_the_shadow_fade_ends_at_the_second_split() {
        let (vp, eye) = test_camera();
        let cascades = fit_cascades(vp, eye, world_key_light_direction(DEFAULT_TIME_OF_DAY));
        let fade = |active: usize, depth: f32| {
            let (c1, c2) = shadow_constants_for(&cascades, active);
            (c1[3] - depth * c2[3]).clamp(0.0, 1.0)
        };
        assert!((fade(3, 30.0) - 1.0).abs() < 1e-4 && fade(3, 120.0) < 1e-4);
        let end = cascades[1].far;
        assert!(fade(2, end) < 1e-4, "no shadow left where the casters stop");
        assert!((fade(2, end * 0.6) - 1.0).abs() < 1e-4);
        assert!(fade(2, end * 0.8) > 0.0 && fade(2, end * 0.8) < 1.0);
    }

    #[test]
    fn each_cascade_contains_the_centre_of_its_slab() {
        let (vp, eye) = test_camera();
        let cascades = fit_cascades(vp, eye, world_key_light_direction(DEFAULT_TIME_OF_DAY));
        let fwd = forward_of(vp);
        for (i, c) in cascades.iter().enumerate() {
            let (a, b) = CASCADE_SLABS[i];
            let uvz = shadow_atlas_matrix(c, i).project_point3(eye + fwd * ((a + b) * 0.5));
            assert!((0.0..=1.0).contains(&uvz.x), "cascade {i}: u {uvz:?}");
            assert!(
                uvz.y > i as f32 / 3.0 && uvz.y < (i as f32 + 1.0) / 3.0,
                "cascade {i}: v {uvz:?}"
            );
            assert!((0.0..=1.0).contains(&uvz.z), "cascade {i}: depth {uvz:?}");
            assert_eq!(c.far, b);
        }
    }

    /// Every corner of each slab lands inside its band of the atlas (the box is a bound, not an estimate).
    #[test]
    fn the_box_contains_every_corner_of_its_slab() {
        let (vp, eye) = test_camera();
        let key = world_key_light_direction(DEFAULT_TIME_OF_DAY);
        let cascades = fit_cascades(vp, eye, key);
        let inv = vp.inverse();
        let fwd = forward_of(vp);
        let (dn, df) = (
            (inv.project_point3(Vec3::new(0.0, 0.0, 0.0)) - eye).dot(fwd),
            (inv.project_point3(Vec3::new(0.0, 0.0, 1.0)) - eye).dot(fwd),
        );
        for (i, c) in cascades.iter().enumerate() {
            let (a, b) = (CASCADE_SLABS[i].0.max(dn), CASCADE_SLABS[i].1.min(df));
            for (x, y) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
                for d in [a, b] {
                    let ray = inv.project_point3(Vec3::new(x, y, 1.0))
                        - inv.project_point3(Vec3::new(x, y, 0.0));
                    let p = inv.project_point3(Vec3::new(x, y, 0.0)) + ray * ((d - dn) / (df - dn));
                    let clip = c.view_proj.project_point3(p);
                    assert!(
                        clip.x.abs() <= 1.001 && clip.y.abs() <= 1.001,
                        "cascade {i} corner ({x},{y}) at {d}: {clip:?}"
                    );
                }
            }
        }
    }

    /// The cascades share one light camera and depth range, so a point has the same depth in all of them
    /// (the shader reads cascades 1 and 2's depth from cascade 0), and the fitted box is never absurdly loose.
    #[test]
    fn cascades_share_depth_and_fit_tightly() {
        let (vp, eye) = test_camera();
        let key = world_key_light_direction(DEFAULT_TIME_OF_DAY);
        let c = fit_cascades(vp, eye, key);
        let p = eye + forward_of(vp) * 15.0;
        let z: Vec<f32> = c.iter().map(|c| c.view_proj.project_point3(p).z).collect();
        assert!(
            (z[0] - z[1]).abs() < 1e-5 && (z[1] - z[2]).abs() < 1e-5,
            "{z:?}"
        );
        // the focus 7.5 m ahead sits 450 m from the light's eye: (450 + 450) / 1100 into the range
        let focus = c[0]
            .view_proj
            .project_point3(eye + forward_of(vp) * SHADOW_FOCUS_AHEAD);
        assert!((focus.z - 900.0 / 1100.0).abs() < 1e-4, "{focus:?}");
        // a box around a slab never needs to be a hundred times the slab's depth across
        let corner = c[0].view_proj.project_point3(eye + forward_of(vp) * 10.0);
        assert!(corner.x.abs() <= 1.0 && corner.y.abs() <= 1.0);
    }

    #[test]
    fn the_box_search_prefers_the_ideal_aspect() {
        // a long thin strip of points: the best box is as long as the strip, with its long side as u
        let pts = [
            Vec2::new(-10.0, -1.0),
            Vec2::new(10.0, -1.0),
            Vec2::new(10.0, 1.0),
            Vec2::new(-10.0, 1.0),
            Vec2::new(-10.0, -1.0),
            Vec2::new(10.0, -1.0),
            Vec2::new(10.0, 1.0),
            Vec2::new(-10.0, 1.0),
        ];
        let f = fit_box(&pts);
        assert!(f.half_u >= f.half_v);
        assert!(f.half_u * f.half_v <= 25.0, "{} x {}", f.half_u, f.half_v);
        assert!((f.u.dot(f.v)).abs() < 1e-5);
    }

    /// A direction looked up in the cube (with z flipped, as the shader does) lands on the texel of the face camera
    /// that sees it: the face chosen by the cube-map rules and the (s, t) they give agree with the projection.
    #[test]
    fn env_faces_agree_with_the_cube_lookup_convention() {
        let centre = Vec3::new(12.0, 3.0, -7.0);
        for k in 0..400 {
            let t = k as f32;
            let d = Vec3::new(
                (t * 0.7).sin(),
                (t * 1.3).cos() * 0.9,
                (t * 2.1).sin() * 1.1 + 0.05,
            )
            .normalize();
            // Vulkan/D3D cube lookup on the flipped direction
            let r = Vec3::new(d.x, d.y, -d.z);
            let (ax, ay, az) = (r.x.abs(), r.y.abs(), r.z.abs());
            let (face, sc, tc, ma) = if ax >= ay && ax >= az {
                if r.x > 0.0 {
                    (0, -r.z, -r.y, ax)
                } else {
                    (1, r.z, -r.y, ax)
                }
            } else if ay >= az {
                if r.y > 0.0 {
                    (2, r.x, r.z, ay)
                } else {
                    (3, r.x, -r.z, ay)
                }
            } else if r.z > 0.0 {
                (4, r.x, -r.y, az)
            } else {
                (5, -r.x, -r.y, az)
            };
            let (s, tt) = ((sc / ma + 1.0) * 0.5, (tc / ma + 1.0) * 0.5);
            let clip = env_face_view_proj(face, centre) * (centre + d * 10.0).extend(1.0);
            let (nx, ny) = (clip.x / clip.w, clip.y / clip.w);
            let (ps, pt) = ((nx + 1.0) * 0.5, (1.0 - ny) * 0.5);
            assert!(
                (s - ps).abs() < 1e-3 && (tt - pt).abs() < 1e-3,
                "dir {d:?}: face {face} cube ({s}, {tt}) vs projected ({ps}, {pt})"
            );
        }
    }

    #[test]
    fn a_caster_toward_the_light_is_nearer_in_depth() {
        let (vp, eye) = test_camera();
        let key = world_key_light_direction(DEFAULT_TIME_OF_DAY);
        let c = fit_cascades(vp, eye, key)[1];
        let p = eye + forward_of(vp) * 20.0;
        let m = shadow_atlas_matrix(&c, 1);
        assert!(m.project_point3(p - key * 30.0).z < m.project_point3(p).z);
    }

    #[test]
    fn shadow_constants_fade_from_30_m_to_the_last_split() {
        let (vp, eye) = test_camera();
        let cascades = fit_cascades(vp, eye, world_key_light_direction(DEFAULT_TIME_OF_DAY));
        let (c1, c2) = shadow_constants(&cascades);
        let fade = |z: f32| (c1[3] - z * c2[3]).clamp(0.0, 1.0);
        assert!((fade(30.0) - 1.0).abs() < 1e-5);
        assert!(fade(120.0).abs() < 1e-5);
        assert_eq!((c1[0], c1[1], c1[2]), (10.5, 34.0, 120.0));
    }

    #[test]
    fn keyframe_fields_come_from_the_console_offsets() {
        let mut b = vec![0u8; 0x250];
        b[0..4].copy_from_slice(&8u32.to_le_bytes());
        let mut put = |at: usize, v: f32| b[at..at + 4].copy_from_slice(&v.to_le_bytes());
        put(0x90, 0.011); // sky top r
        put(0xD0, 4.3); // sky hor bleed pow
        put(0x90 + 0x98, 24.2); // scatt dist near
        put(0x90 + 0x9C, 1500.0); // scatt dist far
        put(0x140, 1.301); // key light r
        put(0x140 + 0x80, 0.58); // ambient irradiance scale
        put(0x10, 0.99); // bloom luminance
        put(0x14, 0.44); // bloom threshold
        put(0x20, 0.958); // bloom colour r
        put(0x34, 0.4); // vignette sharpness
        put(0x40, 0.55); // vignette amount x
        put(0x78, 0.3765); // vignette outer blue
        put(0x1D0, 0.9); // cloud layer 0 lite colour r
        put(0x1D0 + 0x30, 0.25); // cloud layer 1 dark colour r
        put(0x1D0 + 0x40, 0.3); // layer 0 negative density
        put(0x1D0 + 0x4C, 0.07); // layer 1 feathering
        put(0x1D0 + 0x50, 0.8); // layer 0 opacity
        put(0x1D0 + 0x58, 2.5); // layer 0 speed
        put(0x1D0 + 0x64, 9000.0); // layer 1 scale
        put(0x1D0 + 0x68, 135.0); // direction
        let k = Keyframe::parse(&b).unwrap();
        assert_eq!(k.scattering.sky_top[0], 0.011);
        assert_eq!(k.scattering.sky_hor_bleed_pow, 4.3);
        assert_eq!(k.scattering.scatt_dist, [24.2, 1500.0]);
        assert_eq!(k.lighting.key_light[0], 1.301);
        assert_eq!(k.lighting.ambient_irradiance_scale, 0.58);
        assert_eq!(
            (k.bloom.luminance, k.bloom.threshold, k.bloom.colour[0]),
            (0.99, 0.44, 0.958)
        );
        assert_eq!(
            (
                k.vignette.sharpness,
                k.vignette.amount[0],
                k.vignette.outer[2]
            ),
            (0.4, 0.55, 0.3765)
        );
        let c = &k.clouds;
        assert_eq!(
            (
                c.lite[0][0],
                c.dark[1][0],
                c.negative_density[0],
                c.feathering[1]
            ),
            (0.9, 0.25, 0.3, 0.07)
        );
        assert_eq!(
            (c.opacity[0], c.speed[0], c.scale[1], c.direction_angle),
            (0.8, 2.5, 9000.0, 135.0)
        );
        b[0] = 7;
        assert!(Keyframe::parse(&b).is_none());
        assert!(Keyframe::parse(&b[..0x100]).is_none());
    }
}
