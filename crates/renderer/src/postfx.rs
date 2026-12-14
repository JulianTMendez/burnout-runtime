//! The post-fx chain: the scene is drawn into an HDR target, the bright parts are down-sampled to a
//! 320x180 bloom buffer and blurred, optionally a half-size blurred copy is made for depth of field, and
//! one composite pass puts it all on the screen.
//!
//! The maths is the retail one (`BrnPostFxBloom::PrepareDownSampleBuffer`, `Generate2PassBlurredBloomBuffer`,
//! `DepthOfField::DownSampleAndGaussianBlur` and the twelve-permutation composite of
//! `BrnPostFxShader::Render`, whose pixel programs the decomp recovered from the console microcode):
//!   bright = saturate((dot(tap, k/white) - threshold) * tap), four taps at +-1 source texel, summed and
//!            scaled by 0.25 / (1 - threshold);
//!   blur   = the five-tap separable Gaussian (weights and offsets as the binary holds them), horizontal
//!            then vertical;
//!   source = scene (motion-blurred along the screen velocity, then lerped towards the blurred copy by the
//!            depth-of-field ramp) / white;
//!   screen = source + bloom * (luminance/white * bloom colour) - saturate(source * bloom);
//!   tinted = the 32^3 colour cube looked up with `screen` (when the environment has one);
//!   output = tinted * vignette + tint2d, where the vignette is a smoothstep'd oval between the keyframe's
//!            inner and outer colours and `contrast`/`brightness` ride in the vignette colours and tint2d.
//!
//! Deliberate difference: the console's motion blur is one anisotropic fetch whose footprint is the screen
//! velocity; here it is a fixed number of taps over the same footprint. The velocity comes from reprojecting
//! the pixel through the previous frame's view-projection (the console folds that into three constant
//! vectors because its pixel shader has so few instructions). The velocity is scaled per pixel by a mask the
//! console keeps in the stencil buffer (the world's blur amount everywhere, the cars' amount on the cars); here
//! the scene pass's alpha lane carries it (see `Scene`'s mask pass, which stamps it just before the post-fx).

use crate::lighting::{Bloom, Vignette};
use bytemuck::{Pod, Zeroable};

/// Scene colour format: the lit colours carry the white-level scale and can exceed 1 before the composite.
pub const HDR_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba16Float;
const BLOOM_W: u32 = 320;
const BLOOM_H: u32 = 180;
/// The four-tap average scale `KF_DOWNSAMPLE_TAP_SCALE` (not exactly 1/3 in the binary).
const DOWNSAMPLE_TAP_SCALE: f32 = 0.333_333;
/// `KF_VIGNETTE_GRADIENT_POWER` and `KF_VIGNETTE_GRADIENT_LIMIT`.
const VIGNETTE_GRADIENT_POWER: f32 = 16.0;
const VIGNETTE_GRADIENT_LIMIT: f32 = 500.0;
/// Default depth-of-field blur radius (`m_blurRadius`); the blur kernel is written for this radius.
pub const DEFAULT_DOF_BLUR_RADIUS: f32 = 4.5;
/// Motion blur: the cheap quality integrates a footprint offset by 1/4 of the velocity, the expensive one 1/16.
const BLUR_JITTER_CHEAP: f32 = 0.25;
const BLUR_JITTER_EXPENSIVE: f32 = 0.0625;
/// Longest streak, as a fraction of the screen.
const BLUR_MAX_LENGTH: f32 = 0.12;

const FLAG_DOF: u32 = 4;
const FLAG_BLUR: u32 = 2;
const FLAG_TINT3D: u32 = 8;

/// Depth of field (the camera's `DepthOfField` block): distances in metres, plus the projection planes the
/// depth buffer was written with.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DepthOfField {
    /// Near blur ends, perfect focus starts, perfect focus ends, far blur starts (metres from the eye).
    pub focal_planes: [f32; 4],
    pub proj_near: f32,
    pub proj_far: f32,
    /// How much of the blurred copy replaces the scene at full defocus (0..1).
    pub amount: f32,
    pub blur_radius: f32,
}

/// Camera motion blur: `inv_view_proj` is this frame's inverse and `prev_view_proj` the previous frame's
/// view-projection. How long each pixel's streak is comes from the alpha lane of the scene target.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotionBlur {
    pub inv_view_proj: glam::Mat4,
    pub prev_view_proj: glam::Mat4,
    pub expensive: bool,
}

/// The camera's motion-blur request (`MotionBlurData`): how strongly the cars and the rest of the world are streaked
/// (0..1 each) and at which quality.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotionBlurSettings {
    pub cars: f32,
    pub world: f32,
    pub expensive: bool,
}

/// One slot of the GUI effects layer (`BrnGui::EffectsArbitrator`'s frames): each effect carries a weight, 0 meaning
/// absent. The renderer's arbitrator folds the slots over the camera and environment layers.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct GuiSlot {
    pub bloom: Option<(Bloom, f32)>,
    pub vignette: Option<(Vignette, f32)>,
    /// The four focal planes (near blur ends, focus starts, focus ends, far blur starts), metres.
    pub dof: Option<([f32; 4], f32)>,
    /// A colour added to the picture.
    pub tint2d: Option<([f32; 3], f32)>,
}

/// The GUI layer: two slots (the current hook; the menu or background hook).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct GuiFx {
    pub slots: [GuiSlot; 2],
}

fn layers<T: Copy>(
    slots: &[GuiSlot; 2],
    pick: impl Fn(&GuiSlot) -> Option<(T, f32)>,
) -> Vec<(T, f32)> {
    slots
        .iter()
        .filter_map(|s| pick(s))
        .filter(|l| l.1 > 0.0)
        .collect()
}

fn fold1(base: f32, layers: &[(f32, f32)]) -> f32 {
    let total: f32 = layers.iter().map(|l| l.1).sum();
    base * (1.0 - total) + layers.iter().map(|l| l.0 * l.1).sum::<f32>()
}

fn fold_n<const N: usize>(base: [f32; N], layers: &[([f32; N], f32)]) -> [f32; N] {
    let mut o = base;
    for (i, v) in o.iter_mut().enumerate() {
        *v = fold1(
            base[i],
            &layers.iter().map(|l| (l.0[i], l.1)).collect::<Vec<_>>(),
        );
    }
    o
}

impl GuiFx {
    /// `EvalEffectData` for the effects the environment always supplies: `base * (1 - sum w) + sum data * w`.
    pub fn bloom(&self, base: Bloom) -> Bloom {
        let l = layers(&self.slots, |s| s.bloom);
        Bloom {
            luminance: fold1(
                base.luminance,
                &l.iter().map(|b| (b.0.luminance, b.1)).collect::<Vec<_>>(),
            ),
            threshold: fold1(
                base.threshold,
                &l.iter().map(|b| (b.0.threshold, b.1)).collect::<Vec<_>>(),
            ),
            colour: fold_n(
                base.colour,
                &l.iter().map(|b| (b.0.colour, b.1)).collect::<Vec<_>>(),
            ),
        }
    }

    pub fn vignette(&self, base: Vignette) -> Vignette {
        let l = layers(&self.slots, |s| s.vignette);
        let f = |get: &dyn Fn(&Vignette) -> f32, b: f32| {
            fold1(b, &l.iter().map(|v| (get(&v.0), v.1)).collect::<Vec<_>>())
        };
        Vignette {
            angle: f(&|v| v.angle, base.angle),
            sharpness: f(&|v| v.sharpness, base.sharpness),
            amount: fold_n(
                base.amount,
                &l.iter().map(|v| (v.0.amount, v.1)).collect::<Vec<_>>(),
            ),
            centre: fold_n(
                base.centre,
                &l.iter().map(|v| (v.0.centre, v.1)).collect::<Vec<_>>(),
            ),
            inner: fold_n(
                base.inner,
                &l.iter().map(|v| (v.0.inner, v.1)).collect::<Vec<_>>(),
            ),
            outer: fold_n(
                base.outer,
                &l.iter().map(|v| (v.0.outer, v.1)).collect::<Vec<_>>(),
            ),
        }
    }

    /// Depth of field only changes a band the camera already asked for (the arbitrator gates on the base layer).
    pub fn dof(&self, base: DepthOfField) -> DepthOfField {
        let l = layers(&self.slots, |s| s.dof);
        DepthOfField {
            focal_planes: fold_n(base.focal_planes, &l),
            ..base
        }
    }

    /// The 2D tint added to the picture: a base of nothing, folded.
    pub fn tint2d(&self) -> [f32; 3] {
        fold_n([0.0; 3], &layers(&self.slots, |s| s.tint2d))
    }
}

/// Everything the chain needs for one frame.
#[derive(Clone, Copy, Debug)]
pub struct Effects {
    /// The white level the scene was lit with; the composite scales by its reciprocal.
    pub white: f32,
    pub bloom: Bloom,
    pub vignette: Option<Vignette>,
    /// Use the colour cube loaded with [`PostFx::set_colour_cube`].
    pub tint3d: bool,
    /// Options-menu values; 1 and 0 are neutral.
    pub contrast: f32,
    pub brightness: f32,
    pub dof: Option<DepthOfField>,
    pub blur: Option<MotionBlur>,
    /// Colour added to the picture after the vignette (the GUI layer's 2D tint).
    pub tint2d: [f32; 3],
    /// NFS Most Wanted's speedbreaker look: the radial blur (0..1) and the colour grade (0..1). See [`BreakerLook`].
    pub breaker: BreakerLook,
    /// Forza-style time-rewind cinematic effect (chromatic aberration, tape shimmer, cool grade, shutter flash).
    pub rewind: RewindLook,
}

/// Cinematic post-process overlay while time rewind is active.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RewindLook {
    /// Overall strength (0 = off, 1 = full rewind look).
    pub intensity: f32,
    /// Running time in seconds for scanline/shimmer animation.
    pub phase: f32,
    /// Brief shutter flash (0..1) on engage and resume.
    pub flash: f32,
    /// Normalized reverse playback rate (0..1).
    pub speed: f32,
}

/// NFS Most Wanted's speedbreaker look laid over the picture (`IVisualTreatment`).
///
/// - `radial_blur` (0..1): the GameCube's look, which is the radial blur alone (`UpdateHeat`: the breaker blend times
///   the `pursuitbreaker` record's `radialblur_scale`). The blur itself is DESIGN: the scene averaged along the line to
///   the screen centre, up to `RADIAL_BLUR_MAX_LENGTH` of the screen at full strength (the console's pass is not
///   ported).
/// - `grade` (0..1): DESIGN, the cool, washed-out picture of the PC and Xbox 360 releases (their visual-treatment
///   shader is not in the decomp, and the GC build has no tint): the picture desaturated towards a cold blue and
///   darkened a little at the edges, `grade` of the way.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BreakerLook {
    pub radial_blur: f32,
    pub grade: f32,
}

/// DESIGN: the radial blur's longest streak at full strength, as a fraction of the distance to the screen centre.
const RADIAL_BLUR_MAX_LENGTH: f32 = 0.035;
/// DESIGN: taps along the radial streak.
const RADIAL_BLUR_TAPS: f32 = 10.0;
/// DESIGN: the speedbreaker grade: how much colour is taken out, the cold tint the grey takes on, and how much the
/// corners darken, at full grade.
const BREAKER_DESATURATE: f32 = 0.55;
const BREAKER_TINT: [f32; 3] = [0.78, 0.92, 1.12];
const BREAKER_EDGE_DARKEN: f32 = 0.25;

/// What the host chooses about the post-fx (the keyframe supplies bloom and vignette values).
#[derive(Clone, Copy, Debug)]
pub struct PostSettings {
    pub vignette: bool,
    pub tint3d: bool,
    pub contrast: f32,
    pub brightness: f32,
    pub dof: Option<DepthOfField>,
    pub motion_blur: Option<MotionBlurSettings>,
    /// Effects the GUI layer (screen-effect hooks) lays over the base ones.
    pub gui: GuiFx,
    /// The speedbreaker look ([`BreakerLook`]); zero is none.
    pub breaker: BreakerLook,
    /// The time-rewind cinematic look ([`RewindLook`]); zero is none.
    pub rewind: RewindLook,
}

impl Default for PostSettings {
    fn default() -> Self {
        Self {
            vignette: true,
            tint3d: true,
            contrast: 1.0,
            brightness: 0.0,
            dof: None,
            motion_blur: None,
            gui: GuiFx::default(),
            breaker: BreakerLook::default(),
            rewind: RewindLook::default(),
        }
    }
}

impl Effects {
    /// Bloom and the tone scale only.
    pub fn basic(white: f32, bloom: Bloom) -> Self {
        Self {
            white,
            bloom,
            vignette: None,
            tint3d: false,
            contrast: 1.0,
            brightness: 0.0,
            dof: None,
            blur: None,
            tint2d: [0.0; 3],
            breaker: BreakerLook::default(),
            rewind: RewindLook::default(),
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable, Default)]
struct Params {
    a: [f32; 4],
    b: [f32; 4],
    bloom: [f32; 4],
    vig_inner: [f32; 4],
    vig_outer: [f32; 4],
    tint2d: [f32; 4],
    vig_cs: [f32; 4],
    vig_angle: [f32; 4],
    dof_a: [f32; 4],
    dof_b: [f32; 4],
    glob: [f32; 4],
    blur: [f32; 4],
    inv_vp: [[f32; 4]; 4],
    prev_vp: [[f32; 4]; 4],
    /// The speedbreaker: (radial blur length, taps, grade, edge darkening), and (tint rgb, desaturation).
    breaker: [f32; 4],
    breaker_tint: [f32; 4],
    /// `lighting::Look`'s tone curve: (exposure, shadow lift, shoulder start, saturation).
    look: [f32; 4],
    /// The final grade: (white balance rgb, contrast).
    grade: [f32; 4],
    /// (vignette hue kept, 0, 0, 0).
    look3: [f32; 4],
    /// Forza-style rewind look: (intensity, phase_secs, shutter_flash, speed_norm).
    rewind: [f32; 4],
}

const SHADER: &str = r#"
struct P {
    a: vec4<f32>, b: vec4<f32>, bloom: vec4<f32>,
    vig_inner: vec4<f32>, vig_outer: vec4<f32>, tint2d: vec4<f32>, vig_cs: vec4<f32>, vig_angle: vec4<f32>,
    dof_a: vec4<f32>, dof_b: vec4<f32>, glob: vec4<f32>, blur: vec4<f32>,
    inv_vp: mat4x4<f32>, prev_vp: mat4x4<f32>,
    breaker: vec4<f32>, breaker_tint: vec4<f32>, look: vec4<f32>, grade: vec4<f32>, look3: vec4<f32>,
    rewind: vec4<f32>,
};
@group(0) @binding(0) var<uniform> p: P;
@group(0) @binding(1) var src: texture_2d<f32>;
@group(0) @binding(2) var src2: texture_2d<f32>;
@group(0) @binding(3) var samp: sampler;
@group(0) @binding(4) var dof_tex: texture_2d<f32>;
@group(0) @binding(5) var depth_tex: texture_depth_2d;
@group(0) @binding(6) var cube_tex: texture_3d<f32>;
struct VO { @builtin(position) pos: vec4<f32>, @location(0) uv: vec2<f32> };
@vertex fn vs(@builtin(vertex_index) vi: u32) -> VO {
    let xy = vec2<f32>(f32((vi << 1u) & 2u), f32(vi & 2u));
    var o: VO;
    o.pos = vec4<f32>(xy * 2.0 - 1.0, 0.0, 1.0);
    o.uv = vec2<f32>(xy.x, 1.0 - xy.y);
    return o;
}
// down-sample + bright pass: a = (1/src width, 1/src height, k/white, threshold), b.x = 0.25 / (1 - threshold)
fn bright(uv: vec2<f32>) -> vec3<f32> {
    let t = textureSampleLevel(src, samp, uv, 0.0).rgb;
    return saturate((dot(t, vec3<f32>(p.a.z)) - p.a.w) * t);
}
@fragment fn fs_ds(i: VO) -> @location(0) vec4<f32> {
    let d = p.a.xy;
    let s = bright(i.uv + vec2<f32>(-d.x, -d.y)) + bright(i.uv + vec2<f32>(d.x, -d.y))
          + bright(i.uv + vec2<f32>(-d.x, d.y)) + bright(i.uv + vec2<f32>(d.x, d.y));
    return vec4<f32>(s * p.b.x, 0.0);
}
// plain 16-tap (four bilinear taps) down-sample for the depth-of-field buffer
@fragment fn fs_dsq(i: VO) -> @location(0) vec4<f32> {
    let d = p.a.xy;
    var s = textureSampleLevel(src, samp, i.uv + vec2<f32>(-d.x, -d.y), 0.0).rgb
          + textureSampleLevel(src, samp, i.uv + vec2<f32>(d.x, -d.y), 0.0).rgb
          + textureSampleLevel(src, samp, i.uv + vec2<f32>(-d.x, d.y), 0.0).rgb
          + textureSampleLevel(src, samp, i.uv + vec2<f32>(d.x, d.y), 0.0).rgb;
    return vec4<f32>(s * 0.25, 0.0);
}
// five-tap separable Gaussian: a.xy = texel size along the blur axis (the other component is 0), scaled by the radius
@fragment fn fs_blur(i: VO) -> @location(0) vec4<f32> {
    var w = array<f32, 5>(0.15075992, 0.2732667, 0.29776809, 0.224264, 0.053941276);
    var o = array<f32, 5>(-3.357796, -1.4663771, 0.48971456, 2.4317174, 4.0);
    var c = vec3<f32>(0.0);
    for (var k = 0; k < 5; k = k + 1) {
        c += textureSampleLevel(src, samp, i.uv + p.a.xy * o[k], 0.0).rgb * w[k];
    }
    return vec4<f32>(c, 0.0);
}
fn scene(uv: vec2<f32>) -> vec3<f32> {
    return textureSampleLevel(src, samp, uv, 0.0).rgb;
}
// The `Look` tone curve, in the game's gamma space. The retail composite clips at the white level, which turns
// sunlit asphalt flat white; here the brightest channel rolls off exponentially above look.z (the hue is kept by
// scaling all three channels), the lower mid-tones are lifted by look.y * x * (1 - x)^2 (black and white stay put),
// and look.w sets saturation. look = (1, 0, 1, 1) is the retail picture.
fn tone(x: vec3<f32>) -> vec3<f32> {
    var c = max(x, vec3<f32>(0.0));
    let k = p.look.z;
    if (k < 1.0) {
        let m = max(c.r, max(c.g, c.b));
        if (m > k) {
            let r = 1.0 - k;
            c = c * ((k + r * (1.0 - exp(-(m - k) / r))) / m);
        }
        c = saturate(c);
    }
    c = c + p.look.y * c * (1.0 - c) * (1.0 - c);
    let l = dot(c, vec3<f32>(0.299, 0.587, 0.114));
    return max(mix(vec3<f32>(l), c, p.look.w), vec3<f32>(0.0));
}
// composite: glob = (1 / white level, flags, blur taps, 0), see the module docs for the rest
@fragment fn fs_composite(i: VO) -> @location(0) vec4<f32> {
    let flags = u32(p.glob.y);
    let uv = i.uv;
    var depth = 0.0;
    if ((flags & 6u) != 0u) {
        depth = textureLoad(depth_tex, vec2<i32>(i.pos.xy), 0);
    }
    var s: vec3<f32>;
    if ((flags & 2u) != 0u) {
        // where this point was on screen last frame; the streak runs from here towards there
        let w = p.inv_vp * vec4<f32>(uv.x * 2.0 - 1.0, 1.0 - uv.y * 2.0, depth, 1.0);
        let pc = p.prev_vp * (w / w.w);
        let prev_uv = vec2<f32>(pc.x / pc.w * 0.5 + 0.5, 0.5 - pc.y / pc.w * 0.5);
        // the streak is scaled by the stamped mask: the world's blur amount, or the cars' on the cars
        var vel = (prev_uv - uv) * textureSampleLevel(src, samp, uv, 0.0).a;
        let len = length(vel);
        if (len > p.blur.z) { vel = vel * (p.blur.z / len); }
        let n = u32(p.glob.z);
        var acc = vec3<f32>(0.0);
        for (var k = 0u; k < n; k = k + 1u) {
            let t = (f32(k) + 0.5) / f32(n) - 0.5 + p.blur.x;
            acc += scene(uv + vel * t);
        }
        s = acc / f32(n);
    } else {
        s = scene(uv);
    }
    // Forza-style time-rewind optical split: radial chromatic aberration + subtle tape tracking wave
    if (p.rewind.x > 0.001) {
        let rw = p.rewind.x;
        let phase = p.rewind.y;
        let spd = p.rewind.w;
        let center_dir = uv - vec2<f32>(0.5);
        let r2 = dot(center_dir, center_dir);
        // Subtle horizontal tracking wave moving upwards like high-speed tape scrub
        let band = pow(max(0.0, sin(uv.y * 14.0 + phase * 16.0)), 6.0);
        let jitter = vec2<f32>(sin(uv.y * 85.0 - phase * 42.0) * 0.0018 * band * rw * (0.3 + spd), 0.0);
        let ca = center_dir * (0.012 + 0.010 * spd) * rw * (0.35 + r2 * 2.2);
        let uv_r = clamp(uv + ca + jitter, vec2<f32>(0.0), vec2<f32>(1.0));
        let uv_g = clamp(uv + jitter * 0.5, vec2<f32>(0.0), vec2<f32>(1.0));
        let uv_b = clamp(uv - ca + jitter, vec2<f32>(0.0), vec2<f32>(1.0));
        let split = vec3<f32>(scene(uv_r).r, scene(uv_g).g, scene(uv_b).b);
        s = mix(s, split, rw);
    }
    // the speedbreaker's radial blur: the picture averaged along the line towards the screen centre
    if (p.breaker.x > 0.0) {
        let n = u32(p.breaker.y);
        let step = (vec2<f32>(0.5) - uv) * p.breaker.x;
        var acc = s;
        for (var k = 1u; k < n; k = k + 1u) {
            acc += scene(uv + step * (f32(k) / f32(n - 1u)));
        }
        s = acc / f32(n);
    }
    if ((flags & 4u) != 0u) {
        let t = saturate(max((p.dof_a.y - depth) * p.dof_b.y, (depth - p.dof_a.z) * p.dof_b.z)) * p.dof_b.x;
        s = mix(s, textureSampleLevel(dof_tex, samp, uv, 0.0).rgb, t);
    }
    s = s * p.glob.x;
    let b = textureSampleLevel(src2, samp, uv, 0.0).rgb * p.bloom.xyz;
    // `LightDebug::HdrHeatmap`: the scene before bloom and the tone curve, in white-level units
    if (p.glob.w == 1.0) {
        let y = dot(s * p.look.x, vec3<f32>(0.299, 0.587, 0.114));
        var h = vec3<f32>(0.0, 0.0, 1.0);
        if (y >= 0.25) { h = vec3<f32>(0.0, 1.0, 1.0); }
        if (y >= 0.5) { h = vec3<f32>(0.0, 1.0, 0.0); }
        if (y >= 1.0) { h = vec3<f32>(1.0, 1.0, 0.0); }
        if (y >= 2.0) { h = vec3<f32>(1.0, 0.0, 0.0); }
        if (y >= 4.0) { h = vec3<f32>(1.0, 0.0, 1.0); }
        return vec4<f32>(h * (0.35 + 0.65 * fract(y * 4.0)), 1.0);
    }
    // Bloom is a screen blend, a + b - a*b, which is defined on 0..1. The retail composite applies it to the scene
    // before its hard clip, where sunlit asphalt sits at 1-2x white: saturate(s * b) then clips each channel at a
    // different point, and the hue skew is hidden only because the clip turns it all white. With the `Look` shoulder
    // that range stays visible and the skew showed as pink and yellow blotches, so the scene is tone-mapped first and
    // the bloom screened over the 0..1 result. The retail order is kept for the classic hard clip (look.z >= 1).
    var c: vec3<f32>;
    if (p.look.z < 1.0) {
        let t = tone(s * p.look.x);
        let bb = saturate(b);
        c = t + bb - t * bb;
    } else {
        c = tone(s * p.look.x + b - saturate(s * b));
    }
    if (p.glob.w == 2.0) { return vec4<f32>(b, 1.0); }
    if (p.glob.w == 3.0) { return vec4<f32>(c, 1.0); }
    if ((flags & 8u) != 0u) {
        c = textureSampleLevel(cube_tex, samp, saturate(c), 0.0).rgb;
    }
    // the `Look` grade: white balance, then an S-curve towards smoothstep (grade = (1, 1, 1, 0) is none)
    if (p.grade.w > 0.0 || any(p.grade.xyz != vec3<f32>(1.0))) {
        c = saturate(c * p.grade.xyz);
        c = c + p.grade.w * (c * c * (3.0 - 2.0 * c) - c);
    }
    // vignette: the oval is built in the vertex stage on the console
    let sc = uv * 2.0 - 1.0;
    let ca = cos(p.vig_angle.x);
    let sa = sin(p.vig_angle.x);
    let rot = vec2<f32>(sc.x * ca - sc.y * sa, sc.x * sa + sc.y * ca);
    let vuv = (rot - (p.vig_cs.xy * 2.0 - 1.0)) * p.vig_cs.zw;
    let t = saturate(length(vuv) + p.vig_outer.w);
    let g = t * t * (3.0 - 2.0 * t);
    var vig = mix(p.vig_inner.rgb, p.vig_outer.rgb, g);
    // `Look::vignette_hue`: keep the darkening, drop the green/teal tint
    vig = mix(vec3<f32>(dot(vig, vec3<f32>(0.299, 0.587, 0.114))), vig, p.look3.x);
    var o = c * vig + p.tint2d.rgb;
    // the speedbreaker grade: colour drained towards a cold grey, the corners a little darker
    if (p.breaker.z > 0.0) {
        let grey = vec3<f32>(dot(o, vec3<f32>(0.299, 0.587, 0.114))) * p.breaker_tint.rgb;
        let graded = mix(o, grey, p.breaker_tint.w) * (1.0 - p.breaker.w * dot(sc, sc) * 0.5);
        o = mix(o, graded, p.breaker.z);
    }
    // Forza-style time-rewind colour grade: crisp cool-cyan silver tint, fine scanlines, edge vignette, shutter flash
    if (p.rewind.x > 0.001 || p.rewind.z > 0.001) {
        let rw = p.rewind.x;
        let phase = p.rewind.y;
        let flash = p.rewind.z;
        let lum = dot(o, vec3<f32>(0.299, 0.587, 0.114));
        let cool = vec3<f32>(lum) * vec3<f32>(0.86, 0.98, 1.14);
        var graded = mix(o, cool, 0.34 * rw);
        // Subtle fine horizontal scanlines scrolling during rewind
        let scan = 1.0 - 0.045 * rw * (0.5 + 0.5 * sin(i.pos.y * 1.4 - phase * 24.0));
        // Focused cinematic edge vignette
        let edge = 1.0 - 0.28 * rw * clamp(dot(sc, sc) * 0.55, 0.0, 1.0);
        graded = graded * scan * edge;
        // Brief bright cyan-white shutter flash on engage and resume
        let flash_col = vec3<f32>(0.78, 0.94, 1.0) * flash * 0.55;
        o = saturate(mix(o, graded, rw) + flash_col);
    }
    return vec4<f32>(o, 1.0);
}
"#;

struct Targets {
    size: (u32, u32),
    hdr: wgpu::TextureView,
    bloom: wgpu::TextureView,
    work: wgpu::TextureView,
    dof: wgpu::TextureView,
    dof_work: wgpu::TextureView,
}

pub struct PostFx {
    ds: wgpu::RenderPipeline,
    dsq: wgpu::RenderPipeline,
    blur: wgpu::RenderPipeline,
    composite: wgpu::RenderPipeline,
    layout: wgpu::BindGroupLayout,
    sampler: wgpu::Sampler,
    bufs: [wgpu::Buffer; 7],
    targets: Option<Targets>,
    dummy_depth: wgpu::TextureView,
    dummy_cube: wgpu::TextureView,
    cube: Option<wgpu::TextureView>,
}

fn target(d: &wgpu::Device, w: u32, h: u32, label: &str) -> wgpu::TextureView {
    d.create_texture(&wgpu::TextureDescriptor {
        label: Some(label),
        size: wgpu::Extent3d {
            width: w.max(1),
            height: h.max(1),
            depth_or_array_layers: 1,
        },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: HDR_FORMAT,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
        view_formats: &[],
    })
    .create_view(&Default::default())
}

/// A texture the colour-cube slot can be bound to when no cube is loaded.
fn volume(
    d: &wgpu::Device,
    q: &wgpu::Queue,
    n: u32,
    rgba: &[u8],
    label: &str,
) -> wgpu::TextureView {
    let t = d.create_texture(&wgpu::TextureDescriptor {
        label: Some(label),
        size: wgpu::Extent3d {
            width: n,
            height: n,
            depth_or_array_layers: n,
        },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D3,
        format: wgpu::TextureFormat::Rgba8Unorm,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        view_formats: &[],
    });
    q.write_texture(
        wgpu::TexelCopyTextureInfo {
            texture: &t,
            mip_level: 0,
            origin: wgpu::Origin3d::ZERO,
            aspect: wgpu::TextureAspect::All,
        },
        rgba,
        wgpu::TexelCopyBufferLayout {
            offset: 0,
            bytes_per_row: Some(4 * n),
            rows_per_image: Some(n),
        },
        wgpu::Extent3d {
            width: n,
            height: n,
            depth_or_array_layers: n,
        },
    );
    t.create_view(&Default::default())
}

impl PostFx {
    pub fn new(d: &wgpu::Device, q: &wgpu::Queue, surface_format: wgpu::TextureFormat) -> Self {
        let module = d.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("postfx"),
            source: wgpu::ShaderSource::Wgsl(SHADER.into()),
        });
        let tex =
            |b: u32, dim: wgpu::TextureViewDimension, depth: bool| wgpu::BindGroupLayoutEntry {
                binding: b,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Texture {
                    sample_type: if depth {
                        wgpu::TextureSampleType::Depth
                    } else {
                        wgpu::TextureSampleType::Float { filterable: true }
                    },
                    view_dimension: dim,
                    multisampled: false,
                },
                count: None,
            };
        let layout = d.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("postfx_layout"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                tex(1, wgpu::TextureViewDimension::D2, false),
                tex(2, wgpu::TextureViewDimension::D2, false),
                wgpu::BindGroupLayoutEntry {
                    binding: 3,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
                tex(4, wgpu::TextureViewDimension::D2, false),
                tex(5, wgpu::TextureViewDimension::D2, true),
                tex(6, wgpu::TextureViewDimension::D3, false),
            ],
        });
        let pl = d.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("postfx_pl"),
            bind_group_layouts: &[&layout],
            push_constant_ranges: &[],
        });
        let make = |fs: &str, format: wgpu::TextureFormat| {
            d.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some("postfx"),
                layout: Some(&pl),
                vertex: wgpu::VertexState {
                    module: &module,
                    entry_point: Some("vs"),
                    compilation_options: Default::default(),
                    buffers: &[],
                },
                fragment: Some(wgpu::FragmentState {
                    module: &module,
                    entry_point: Some(fs),
                    compilation_options: Default::default(),
                    targets: &[Some(wgpu::ColorTargetState {
                        format,
                        blend: None,
                        write_mask: wgpu::ColorWrites::ALL,
                    })],
                }),
                primitive: Default::default(),
                depth_stencil: None,
                multisample: Default::default(),
                multiview: None,
                cache: None,
            })
        };
        let sampler = d.create_sampler(&wgpu::SamplerDescriptor {
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            address_mode_w: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            ..Default::default()
        });
        let buf = || {
            d.create_buffer(&wgpu::BufferDescriptor {
                label: Some("postfx_params"),
                size: std::mem::size_of::<Params>() as u64,
                usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            })
        };
        let dummy_depth = d
            .create_texture(&wgpu::TextureDescriptor {
                label: Some("postfx_dummy_depth"),
                size: wgpu::Extent3d {
                    width: 1,
                    height: 1,
                    depth_or_array_layers: 1,
                },
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format: wgpu::TextureFormat::Depth32Float,
                usage: wgpu::TextureUsages::TEXTURE_BINDING
                    | wgpu::TextureUsages::RENDER_ATTACHMENT,
                view_formats: &[],
            })
            .create_view(&Default::default());
        Self {
            ds: make("fs_ds", HDR_FORMAT),
            dsq: make("fs_dsq", HDR_FORMAT),
            blur: make("fs_blur", HDR_FORMAT),
            composite: make("fs_composite", surface_format),
            layout,
            sampler,
            bufs: [buf(), buf(), buf(), buf(), buf(), buf(), buf()],
            targets: None,
            dummy_depth,
            dummy_cube: volume(d, q, 1, &[255, 255, 255, 255], "postfx_dummy_cube"),
            cube: None,
        }
    }

    /// Loads the environment's colour cube: `n`^3 RGB cells, red fastest then green then blue.
    pub fn set_colour_cube(&mut self, d: &wgpu::Device, q: &wgpu::Queue, n: u32, rgb: &[u8]) {
        let cells = (n * n * n) as usize;
        if n == 0 || rgb.len() < cells * 3 {
            self.cube = None;
            return;
        }
        // what the grade does to a few reference colours (nearest cell; red fastest, then green, then blue)
        let at = |c: [f32; 3]| {
            let i = |v: f32| ((v * (n - 1) as f32).round() as usize).min(n as usize - 1);
            let k = (i(c[0]) + i(c[1]) * n as usize + i(c[2]) * (n * n) as usize) * 3;
            [rgb[k], rgb[k + 1], rgb[k + 2]]
        };
        tracing::info!(
            "colour cube {n}: white {:?} warm white {:?} grey {:?} warm grey {:?} red {:?}",
            at([1.0; 3]),
            at([1.0, 0.92, 0.78]),
            at([0.5; 3]),
            at([0.55, 0.5, 0.42]),
            at([0.8, 0.1, 0.1])
        );
        let mut rgba = Vec::with_capacity(cells * 4);
        for c in rgb[..cells * 3].chunks_exact(3) {
            rgba.extend_from_slice(&[c[0], c[1], c[2], 255]);
        }
        self.cube = Some(volume(d, q, n, &rgba, "colour_cube"));
    }

    pub fn has_colour_cube(&self) -> bool {
        self.cube.is_some()
    }

    /// The HDR colour target the scene is drawn into (recreated when the size changes).
    pub fn scene_target(&mut self, d: &wgpu::Device, w: u32, h: u32) -> wgpu::TextureView {
        if self.targets.as_ref().is_none_or(|t| t.size != (w, h)) {
            self.targets = Some(Targets {
                size: (w, h),
                hdr: target(d, w, h, "hdr"),
                bloom: target(d, BLOOM_W, BLOOM_H, "bloom"),
                work: target(d, BLOOM_W, BLOOM_H, "bloom_work"),
                dof: target(d, w / 2, h / 2, "dof"),
                dof_work: target(d, w / 2, h / 2, "dof_work"),
            });
        }
        self.targets
            .as_ref()
            .map(|t| t.hdr.clone())
            .expect("targets just created")
    }

    /// The post-fx parameter blocks for one frame: one per pass, in pass order.
    fn params(&self, fx: &Effects, size: (u32, u32)) -> [Params; 7] {
        let inv_white = 1.0 / fx.white;
        let thr = fx.bloom.threshold;
        let (w, h) = (size.0 as f32, size.1 as f32);
        let mut flags = 0u32;

        // composite
        let bloom_scale = fx.bloom.luminance * inv_white * crate::lighting::look().bloom_scale;
        let contrast = [fx.contrast, fx.contrast, fx.contrast, 1.0];
        let mut c = Params {
            bloom: [
                fx.bloom.colour[0] * bloom_scale,
                fx.bloom.colour[1] * bloom_scale,
                fx.bloom.colour[2] * bloom_scale,
                0.0,
            ],
            vig_inner: contrast,
            vig_outer: contrast,
            vig_cs: [1.0; 4],
            tint2d: {
                let bias = -(fx.contrast * 0.5 - (fx.brightness + 0.5));
                [
                    bias + fx.tint2d[0],
                    bias + fx.tint2d[1],
                    bias + fx.tint2d[2],
                    0.0,
                ]
            },
            ..Default::default()
        };
        if let Some(v) = &fx.vignette {
            let sharp = (v.sharpness * 0.5 + 0.5).powf(VIGNETTE_GRADIENT_POWER);
            let mul = sharp * VIGNETTE_GRADIENT_LIMIT + 1.0;
            let add = -(sharp * VIGNETTE_GRADIENT_LIMIT);
            c.vig_angle = [v.angle.to_radians(), 0.0, 0.0, 0.0];
            c.vig_cs = [
                v.centre[0],
                v.centre[1],
                v.amount[0] * mul,
                v.amount[1] * mul,
            ];
            c.vig_inner = [
                v.inner[0] * fx.contrast,
                v.inner[1] * fx.contrast,
                v.inner[2] * fx.contrast,
                mul,
            ];
            c.vig_outer = [
                v.outer[0] * fx.contrast,
                v.outer[1] * fx.contrast,
                v.outer[2] * fx.contrast,
                add,
            ];
        }
        let mut taps = 0.0;
        if let Some(b) = &fx.blur {
            flags |= FLAG_BLUR;
            taps = if b.expensive { 24.0 } else { 12.0 };
            c.blur = [
                if b.expensive {
                    BLUR_JITTER_EXPENSIVE
                } else {
                    BLUR_JITTER_CHEAP
                },
                1.0,
                BLUR_MAX_LENGTH,
                0.0,
            ];
            c.inv_vp = b.inv_view_proj.to_cols_array_2d();
            c.prev_vp = b.prev_view_proj.to_cols_array_2d();
        }
        let mut dof_radius = DEFAULT_DOF_BLUR_RADIUS;
        if let Some(d) = &fx.dof {
            flags |= FLAG_DOF;
            dof_radius = d.blur_radius;
            let z_scale = d.proj_far / (d.proj_far - d.proj_near);
            let w_offset = -(d.proj_near * z_scale);
            let project = |plane: f32| {
                if plane == 0.0 {
                    0.0
                } else {
                    (((plane * z_scale) + w_offset) / plane).clamp(0.0, 1.0)
                }
            };
            let a = [
                project(d.focal_planes[0]),
                project(d.focal_planes[1]),
                project(d.focal_planes[2]),
                project(d.focal_planes[3]),
            ];
            let recip = |x: f32| if x == 0.0 { 0.0 } else { 1.0 / x };
            c.dof_a = a;
            c.dof_b = [d.amount, recip(a[1] - a[0]), recip(a[3] - a[2]), 0.0];
        }
        if fx.tint3d && self.cube.is_some() {
            flags |= FLAG_TINT3D;
        }
        let debug = crate::lighting::light_debug();
        let debug_view = match debug {
            crate::lighting::LightDebug::HdrHeatmap => 1.0,
            crate::lighting::LightDebug::BloomOnly => 2.0,
            crate::lighting::LightDebug::NoGrade => 3.0,
            _ => 0.0,
        };
        if debug == crate::lighting::LightDebug::NoBloom {
            c.bloom = [0.0; 4];
        }
        c.glob = [inv_white, flags as f32, taps, debug_view];
        let b = fx.breaker;
        let radial = b.radial_blur.clamp(0.0, 1.0) * RADIAL_BLUR_MAX_LENGTH;
        c.breaker = [
            radial,
            RADIAL_BLUR_TAPS,
            b.grade.clamp(0.0, 1.0),
            BREAKER_EDGE_DARKEN,
        ];
        c.breaker_tint = [
            BREAKER_TINT[0],
            BREAKER_TINT[1],
            BREAKER_TINT[2],
            BREAKER_DESATURATE,
        ];
        let look = crate::lighting::look();
        c.look = [look.exposure, look.lift, look.shoulder, look.saturation];
        c.look3 = [look.vignette_hue, 0.0, 0.0, 0.0];
        c.rewind = [
            fx.rewind.intensity.clamp(0.0, 1.0),
            fx.rewind.phase,
            fx.rewind.flash.clamp(0.0, 1.0),
            fx.rewind.speed.clamp(0.0, 1.0),
        ];
        c.grade = [look.white_balance[0], look.white_balance[1], look.white_balance[2], look.contrast];

        // DoF buffer: 16-tap down-sample, then the Gaussian along x and y at the dof buffer's texel size
        let (hw, hh) = ((size.0 / 2).max(1) as f32, (size.1 / 2).max(1) as f32);
        let k = dof_radius / DEFAULT_DOF_BLUR_RADIUS;
        [
            Params {
                a: [1.0 / w, 1.0 / h, DOWNSAMPLE_TAP_SCALE / fx.white, thr],
                b: [0.25 / (1.0 - thr).max(1e-3), 0.0, 0.0, 0.0],
                ..Default::default()
            },
            Params {
                a: [1.0 / BLOOM_W as f32, 0.0, 0.0, 0.0],
                ..Default::default()
            },
            Params {
                a: [0.0, 1.0 / BLOOM_H as f32, 0.0, 0.0],
                ..Default::default()
            },
            Params {
                a: [1.0 / w, 1.0 / h, 0.0, 0.0],
                ..Default::default()
            },
            Params {
                a: [k / hw, 0.0, 0.0, 0.0],
                ..Default::default()
            },
            Params {
                a: [0.0, k / hh, 0.0, 0.0],
                ..Default::default()
            },
            c,
        ]
    }

    /// Bloom, depth of field and the composite onto `out`. `depth` is the scene's depth buffer
    /// (it must have been created with `TEXTURE_BINDING`).
    pub fn run(
        &self,
        d: &wgpu::Device,
        q: &wgpu::Queue,
        enc: &mut wgpu::CommandEncoder,
        out: &wgpu::TextureView,
        depth: &wgpu::TextureView,
        fx: &Effects,
        timer: Option<&crate::gpu_timer::GpuTimer>,
    ) {
        let Some(t) = &self.targets else { return };
        let params = self.params(fx, t.size);
        for (b, p) in self.bufs.iter().zip(&params) {
            q.write_buffer(b, 0, bytemuck::bytes_of(p));
        }
        let cube = self.cube.as_ref().unwrap_or(&self.dummy_cube);
        let group = |buf: &wgpu::Buffer,
                     a: &wgpu::TextureView,
                     b: &wgpu::TextureView,
                     dof: &wgpu::TextureView,
                     depth: &wgpu::TextureView| {
            d.create_bind_group(&wgpu::BindGroupDescriptor {
                label: None,
                layout: &self.layout,
                entries: &[
                    wgpu::BindGroupEntry {
                        binding: 0,
                        resource: buf.as_entire_binding(),
                    },
                    wgpu::BindGroupEntry {
                        binding: 1,
                        resource: wgpu::BindingResource::TextureView(a),
                    },
                    wgpu::BindGroupEntry {
                        binding: 2,
                        resource: wgpu::BindingResource::TextureView(b),
                    },
                    wgpu::BindGroupEntry {
                        binding: 3,
                        resource: wgpu::BindingResource::Sampler(&self.sampler),
                    },
                    wgpu::BindGroupEntry {
                        binding: 4,
                        resource: wgpu::BindingResource::TextureView(dof),
                    },
                    wgpu::BindGroupEntry {
                        binding: 5,
                        resource: wgpu::BindingResource::TextureView(depth),
                    },
                    wgpu::BindGroupEntry {
                        binding: 6,
                        resource: wgpu::BindingResource::TextureView(cube),
                    },
                ],
            })
        };
        let dd = &self.dummy_depth;
        let mut passes: Vec<(&wgpu::RenderPipeline, wgpu::BindGroup, &wgpu::TextureView)> = vec![
            (
                &self.ds,
                group(&self.bufs[0], &t.hdr, &t.hdr, &t.hdr, dd),
                &t.bloom,
            ),
            (
                &self.blur,
                group(&self.bufs[1], &t.bloom, &t.bloom, &t.hdr, dd),
                &t.work,
            ),
            (
                &self.blur,
                group(&self.bufs[2], &t.work, &t.work, &t.hdr, dd),
                &t.bloom,
            ),
        ];
        if fx.dof.is_some() {
            passes.push((
                &self.dsq,
                group(&self.bufs[3], &t.hdr, &t.hdr, &t.hdr, dd),
                &t.dof,
            ));
            passes.push((
                &self.blur,
                group(&self.bufs[4], &t.dof, &t.dof, &t.hdr, dd),
                &t.dof_work,
            ));
            passes.push((
                &self.blur,
                group(&self.bufs[5], &t.dof_work, &t.dof_work, &t.hdr, dd),
                &t.dof,
            ));
        }
        passes.push((
            &self.composite,
            group(&self.bufs[6], &t.hdr, &t.bloom, &t.dof, depth),
            out,
        ));
        let count = passes.len();
        for (index, (pipeline, bg, target)) in passes.into_iter().enumerate() {
            let mut pass = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("postfx"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: target,
                    resolve_target: None,
                    depth_slice: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                timestamp_writes: timer.and_then(|t| t.part(crate::gpu_timer::POST, index, count)),
                ..Default::default()
            });
            pass.set_pipeline(pipeline);
            pass.set_bind_group(0, &bg, &[]);
            pass.draw(0..3, 0..1);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn params_struct_is_uniform_sized() {
        // 12 vec4 + 2 mat4 + the speedbreaker's 2 vec4 + look, grade, look3, rewind = 416 bytes, a multiple of 16
        assert_eq!(std::mem::size_of::<Params>(), 416);
    }

    #[test]
    fn the_gui_layer_folds_over_the_base_effects() {
        let base = Bloom {
            luminance: 1.0,
            threshold: 0.5,
            colour: [0.2, 0.4, 0.6],
        };
        let flash = Bloom {
            luminance: 3.0,
            threshold: 0.1,
            colour: [1.0, 1.0, 1.0],
        };
        let none = GuiFx::default();
        assert_eq!(none.bloom(base), base, "an empty layer changes nothing");
        assert_eq!(none.tint2d(), [0.0; 3]);

        let half = GuiFx {
            slots: [
                GuiSlot {
                    bloom: Some((flash, 0.5)),
                    tint2d: Some(([1.0, 0.0, 0.0], 0.5)),
                    ..Default::default()
                },
                GuiSlot::default(),
            ],
        };
        let b = half.bloom(base);
        assert!(
            (b.luminance - 2.0).abs() < 1e-6
                && (b.threshold - 0.3).abs() < 1e-6
                && (b.colour[0] - 0.6).abs() < 1e-6
        );
        assert_eq!(half.tint2d(), [0.5, 0.0, 0.0]);

        // two slots add: the base keeps what neither takes
        let two = GuiFx {
            slots: [
                GuiSlot {
                    tint2d: Some(([1.0; 3], 0.25)),
                    ..Default::default()
                },
                GuiSlot {
                    tint2d: Some(([0.0, 1.0, 0.0], 0.25)),
                    ..Default::default()
                },
            ],
        };
        assert_eq!(two.tint2d(), [0.25, 0.5, 0.25]);

        // depth of field only reshapes a band the camera asked for
        let dof = DepthOfField {
            focal_planes: [0.0, 10.0, 30.0, 40.0],
            proj_near: 0.1,
            proj_far: 1000.0,
            amount: 0.7,
            blur_radius: 4.5,
        };
        let g = GuiFx {
            slots: [
                GuiSlot {
                    dof: Some(([0.0, 20.0, 60.0, 80.0], 0.5)),
                    ..Default::default()
                },
                GuiSlot::default(),
            ],
        };
        let d = g.dof(dof);
        assert_eq!(d.focal_planes, [0.0, 15.0, 45.0, 60.0]);
        assert_eq!(d.amount, 0.7, "the amount is the camera's");
    }
}
