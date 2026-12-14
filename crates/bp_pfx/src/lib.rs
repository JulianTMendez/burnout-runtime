//! The GUI post-fx layer: the hook bundle (`POSTFX/PFXHOOKS.PFX`), the effect assets it names
//! (`POSTFX/POSTFXVAULT.BIN`) and the colour cubes (`POSTFX/COLOURCUBEDICTIONARY.BIN`), run the way the console's
//! `BrnGui::EffectsArbitrator` runs them.
//!
//! A *hook* is one authored screen effect (`Crash`, `2dflash`, `Event_Win(50)`, ...): a few *nodes*, each placing a
//! *group* (a fade-in / hold / fade-out envelope and the assets it drives) at a start time. Gameplay starts and stops
//! hooks by name or id; the arbitrator runs the current hook (crossfaded against the one it replaces), a menu hook and
//! a background hook, and every frame publishes two frames of weighted effect data. The renderer's arbitrator then
//! folds those frames over the camera and environment layers (see [`fold`]).
//!
//! The formulas are the decomp's reconstruction of the console (`BrnGuiEffectsArbitrator.cpp`,
//! `BrnPfxHookBlender*.cpp`, `BrnEffectsArbitrator.cpp`), so this crate is not clean-room.
//!
//! Not carried over: the retail "B4" radial blur assets, because the console never drives that blur.

use attrib_sys::Vault;
use bundle::Bundle;
use std::collections::HashMap;

pub use bp_ice::hash_key;

const BUNDLE_TYPE_HOOKS: u32 = 0x31;
const BUNDLE_TYPE_VAULT: u32 = 0x1c;
const BUNDLE_TYPE_COLOUR_CUBE: u32 = 0x2b;
/// Longest name a hook or an asset key carries.
const NAME_LEN: usize = 32;
/// Faders a hook can run at once.
const MAX_NODES: usize = 8;
/// Fall-back hook the start and stop requests use when a name is not in the bundle.
const FALLBACK_HOOK: &str = "2dflash";

#[derive(Debug, thiserror::Error)]
pub enum PfxError {
    #[error("{0}")]
    Bundle(String),
    #[error("hook bundle is truncated or malformed")]
    Malformed,
    #[error("no {0} resource in the file")]
    Missing(&'static str),
}

// ---- effect data -----------------------------------------------------------------------------------------------

/// `BloomData`: luminance, threshold and the colour scale (rgb in xyz).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bloom {
    pub luminance: f32,
    pub threshold: f32,
    pub scale: [f32; 4],
}

/// `VignetteData`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Vignette {
    pub angle: f32,
    pub sharpness: f32,
    pub amount: [f32; 2],
    pub centre: [f32; 2],
    pub inner: [f32; 4],
    pub outer: [f32; 4],
}

/// `DepthOfFieldData`: near, focal, focal2 and far planes (the order the console's accumulator keeps them in) and
/// the amount, which blends never touch.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Dof {
    pub planes: [f32; 4],
    pub amount: f32,
}

/// `TintData2d`: a colour added to the picture.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tint2d {
    pub colour: [f32; 4],
}

impl Default for Bloom {
    fn default() -> Self {
        Self { luminance: 0.98, threshold: 0.77, scale: [0.2627, 0.298, 1.0, 1.0] }
    }
}
impl Default for Vignette {
    fn default() -> Self {
        Self { angle: 0.0, sharpness: 0.33, amount: [0.5, 0.6], centre: [0.5, 0.7], inner: [0.9765, 0.9882, 1.0, 0.0], outer: [0.0549, 0.2078, 0.3765, 1.0] }
    }
}
impl Default for Dof {
    fn default() -> Self {
        Self { planes: [0.0; 4], amount: 1.0 }
    }
}
impl Default for Tint2d {
    fn default() -> Self {
        Self { colour: [0.0; 4] }
    }
}

/// Linear combinations of effect data (the console's `SetToBlend`).
pub trait Mix: Copy + Default {
    /// `a * wa + b * wb`, member by member.
    fn mix(a: &Self, wa: f32, b: &Self, wb: f32) -> Self;
}

fn m(a: f32, wa: f32, b: f32, wb: f32) -> f32 {
    a * wa + b * wb
}
fn m4(a: &[f32; 4], wa: f32, b: &[f32; 4], wb: f32) -> [f32; 4] {
    [m(a[0], wa, b[0], wb), m(a[1], wa, b[1], wb), m(a[2], wa, b[2], wb), m(a[3], wa, b[3], wb)]
}
fn m2(a: &[f32; 2], wa: f32, b: &[f32; 2], wb: f32) -> [f32; 2] {
    [m(a[0], wa, b[0], wb), m(a[1], wa, b[1], wb)]
}

impl Mix for Bloom {
    fn mix(a: &Self, wa: f32, b: &Self, wb: f32) -> Self {
        Self { luminance: m(a.luminance, wa, b.luminance, wb), threshold: m(a.threshold, wa, b.threshold, wb), scale: m4(&a.scale, wa, &b.scale, wb) }
    }
}
impl Mix for Vignette {
    fn mix(a: &Self, wa: f32, b: &Self, wb: f32) -> Self {
        Self {
            angle: m(a.angle, wa, b.angle, wb),
            sharpness: m(a.sharpness, wa, b.sharpness, wb),
            amount: m2(&a.amount, wa, &b.amount, wb),
            centre: m2(&a.centre, wa, &b.centre, wb),
            inner: m4(&a.inner, wa, &b.inner, wb),
            outer: m4(&a.outer, wa, &b.outer, wb),
        }
    }
}
impl Mix for Dof {
    /// Four planes only: the amount of the second operand (the running result) stays.
    fn mix(a: &Self, wa: f32, b: &Self, wb: f32) -> Self {
        Self { planes: m4(&a.planes, wa, &b.planes, wb), amount: b.amount }
    }
}
impl Mix for Tint2d {
    fn mix(a: &Self, wa: f32, b: &Self, wb: f32) -> Self {
        Self { colour: m4(&a.colour, wa, &b.colour, wb) }
    }
}

/// Folds `layers` (data, weight) over `base`: `base * (1 - sum w) + sum data * w`. This is how the renderer's
/// arbitrator applies a layer of slots to the running result (`EvalEffectData`).
pub fn fold<T: Mix>(base: &T, layers: &[(T, f32)]) -> T {
    let total: f32 = layers.iter().map(|l| l.1).sum();
    let mut out = T::mix(base, 1.0 - total, &T::default(), 0.0);
    for (d, w) in layers {
        out = T::mix(&out, 1.0, d, *w);
    }
    out
}

// ---- the weighted accumulator ------------------------------------------------------------------------------------

/// `PfxContainer<T>`: the first source is copied in, later ones blend in at their weight; the weight kept is the
/// largest seen.
#[derive(Clone, Copy, Debug, Default)]
struct Acc<T: Mix> {
    data: T,
    weight: f32,
    count: f32,
}

impl<T: Mix> Acc<T> {
    fn add(&mut self, src: Option<&T>, w: f32) {
        let Some(src) = src else { return };
        self.count += 1.0;
        if self.weight < w {
            self.weight = w;
        }
        if self.count == 1.0 {
            self.data = *src;
        } else {
            self.data = T::mix(src, w, &self.data, 1.0 - w);
        }
    }
}

// ---- the bundle -----------------------------------------------------------------------------------------------

/// One authored group: the envelope and the assets (by collection name) it drives.
#[derive(Clone, Debug)]
pub struct Group {
    pub id: i32,
    pub fade_in: f32,
    pub fade_out: f32,
    pub duration: f32,
    pub use_bloom: bool,
    pub use_vignette: bool,
    pub use_dof: bool,
    pub use_blur: bool,
    pub use_tint2d: bool,
    pub use_tint3d: bool,
    pub bloom: String,
    pub vignette: String,
    pub dof: String,
    pub blur: String,
    pub tint2d: String,
    pub tint3d: u64,
}

/// How a hook replaces the one already on screen.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Transition {
    /// Straight swap.
    Cut,
    /// Crossfade over the hook's transition time.
    Crossfade,
}

#[derive(Clone, Debug)]
pub struct Hook {
    pub name: String,
    pub id: u32,
    /// Lower is stronger.
    pub priority: i32,
    pub transition: Transition,
    pub transition_time: f32,
    pub is_menu: bool,
    /// (start time, index into the bundle's groups)
    pub nodes: Vec<(f32, usize)>,
}

#[derive(Clone, Debug, Default)]
pub struct HookBundle {
    pub hooks: Vec<Hook>,
    pub groups: Vec<Group>,
}

fn rd_u32(d: &[u8], at: usize) -> Result<u32, PfxError> {
    d.get(at..at + 4).map(|b| u32::from_le_bytes(b.try_into().unwrap())).ok_or(PfxError::Malformed)
}
fn rd_f32(d: &[u8], at: usize) -> Result<f32, PfxError> {
    rd_u32(d, at).map(f32::from_bits)
}
fn rd_str(d: &[u8], at: usize) -> Result<String, PfxError> {
    let s = d.get(at..at + NAME_LEN).ok_or(PfxError::Malformed)?;
    let end = s.iter().position(|&c| c == 0).unwrap_or(NAME_LEN);
    Ok(String::from_utf8_lossy(&s[..end]).into_owned())
}

impl HookBundle {
    /// Reads the hook resource (type 0x31) of a `PFXHOOKS.PFX` file.
    pub fn from_file(data: &[u8]) -> Result<Self, PfxError> {
        let b = Bundle::parse(data).map_err(|e| PfxError::Bundle(e.to_string()))?;
        let e = b.entries.iter().find(|e| e.type_id == BUNDLE_TYPE_HOOKS).ok_or(PfxError::Missing("hook bundle"))?;
        Self::parse(&b.block(e, 0).map_err(|e| PfxError::Bundle(e.to_string()))?)
    }

    /// The resource itself: counts, then offset tables (every link is an offset from the first byte).
    pub fn parse(d: &[u8]) -> Result<Self, PfxError> {
        let hook_count = rd_u32(d, 0)? as usize;
        let group_count = rd_u32(d, 4)? as usize;
        let hook_table = rd_u32(d, 8)? as usize;
        let group_table = rd_u32(d, 12)? as usize;
        if hook_count > 4096 || group_count > 4096 {
            return Err(PfxError::Malformed);
        }
        let mut group_at = HashMap::new();
        let mut groups = Vec::with_capacity(group_count);
        for i in 0..group_count {
            let at = rd_u32(d, group_table + 4 * i)? as usize;
            let flag = |o: usize| d.get(at + o).map(|&b| b != 0).ok_or(PfxError::Malformed);
            let id = rd_u32(d, at)? as i32;
            let tint3d = u64::from(rd_u32(d, at + 0xb8)?) | u64::from(rd_u32(d, at + 0xbc)?) << 32;
            groups.push(Group {
                id,
                fade_in: rd_f32(d, at + 4)?,
                fade_out: rd_f32(d, at + 8)?,
                duration: rd_f32(d, at + 12)?,
                use_bloom: flag(0x10)?,
                use_vignette: flag(0x11)?,
                use_dof: flag(0x12)?,
                use_blur: flag(0x13)?,
                use_tint2d: flag(0x14)?,
                use_tint3d: flag(0x15)?,
                bloom: rd_str(d, at + 0x16)?,
                vignette: rd_str(d, at + 0x36)?,
                dof: rd_str(d, at + 0x56)?,
                blur: rd_str(d, at + 0x76)?,
                tint2d: rd_str(d, at + 0x96)?,
                tint3d,
            });
            group_at.insert(at, i);
        }
        let mut hooks = Vec::with_capacity(hook_count);
        for i in 0..hook_count {
            let at = rd_u32(d, hook_table + 4 * i)? as usize;
            let node_table = rd_u32(d, at + 0x34)? as usize;
            let node_count = rd_u32(d, at + 0x38)? as usize;
            if node_count > MAX_NODES {
                return Err(PfxError::Malformed);
            }
            let mut nodes = Vec::with_capacity(node_count);
            for n in 0..node_count {
                let node = rd_u32(d, node_table + 4 * n)? as usize;
                let group = *group_at.get(&(rd_u32(d, node + 4)? as usize)).ok_or(PfxError::Malformed)?;
                nodes.push((rd_f32(d, node)?, group));
            }
            hooks.push(Hook {
                name: rd_str(d, at)?,
                id: rd_u32(d, at + 0x20)?,
                priority: rd_u32(d, at + 0x24)? as i32,
                transition: if rd_u32(d, at + 0x28)? == 1 { Transition::Crossfade } else { Transition::Cut },
                transition_time: rd_f32(d, at + 0x2c)?,
                is_menu: d.get(at + 0x30).copied().ok_or(PfxError::Malformed)? != 0,
                nodes,
            });
        }
        Ok(Self { hooks, groups })
    }

    fn by_guid(&self, guid: u32) -> Option<usize> {
        self.hooks.iter().position(|h| h.id == guid)
    }
    fn by_name(&self, name: &str) -> Option<usize> {
        self.hooks.iter().position(|h| h.name.eq_ignore_ascii_case(name))
    }
    /// Id, then name, then (for start and stop requests) the `2dflash` fall-back.
    fn resolve(&self, guid: u32, name: &str, fallback: bool) -> Option<usize> {
        self.by_guid(guid).or_else(|| self.by_name(name)).or_else(|| fallback.then(|| self.by_name(FALLBACK_HOOK)).flatten())
    }
}

// ---- the assets ---------------------------------------------------------------------------------------------------

/// The effect assets of `POSTFXVAULT.BIN`, by collection key.
#[derive(Clone, Debug, Default)]
pub struct Assets {
    bloom: HashMap<u64, Bloom>,
    vignette: HashMap<u64, Vignette>,
    dof: HashMap<u64, Dof>,
    tint2d: HashMap<u64, Tint2d>,
}

fn floats<const N: usize>(b: &[u8], at: usize) -> Option<[f32; N]> {
    let mut o = [0.0; N];
    for (i, v) in o.iter_mut().enumerate() {
        *v = f32::from_le_bytes(b.get(at + 4 * i..at + 4 * i + 4)?.try_into().ok()?);
    }
    Some(o)
}

impl Assets {
    /// Reads every bloom, vignette, depth-of-field and 2D tint collection of a `POSTFXVAULT.BIN` file.
    pub fn from_file(data: &[u8]) -> Result<Self, PfxError> {
        let b = Bundle::parse(data).map_err(|e| PfxError::Bundle(e.to_string()))?;
        let e = b.entries.iter().find(|e| e.type_id == BUNDLE_TYPE_VAULT).ok_or(PfxError::Missing("attribute vault"))?;
        let main = b.block(e, 0).map_err(|e| PfxError::Bundle(e.to_string()))?;
        let v = Vault::parse(&main).map_err(|e| PfxError::Bundle(e.to_string()))?;
        let (c_bloom, c_vig, c_dof, c_tint) = (hash_key("bloomasset"), hash_key("vignetteasset"), hash_key("depthoffieldasset"), hash_key("tint2dasset"));
        let mut a = Self::default();
        for c in &v.collections {
            if c.class == c_bloom {
                if let Some(l) = v.layout(c, 24) {
                    let s = floats::<4>(l, 0).unwrap();
                    a.bloom.insert(c.key, Bloom { luminance: floats::<1>(l, 20).unwrap()[0], threshold: floats::<1>(l, 16).unwrap()[0], scale: s });
                }
            } else if c.class == c_vig {
                if let Some(l) = v.layout(c, 0x48) {
                    a.vignette.insert(
                        c.key,
                        Vignette {
                            angle: floats::<1>(l, 0x44).unwrap()[0],
                            sharpness: floats::<1>(l, 0x40).unwrap()[0],
                            amount: floats::<2>(l, 0x30).unwrap(),
                            centre: floats::<2>(l, 0x20).unwrap(),
                            inner: floats::<4>(l, 0x10).unwrap(),
                            outer: floats::<4>(l, 0).unwrap(),
                        },
                    );
                }
            } else if c.class == c_dof {
                if let Some(l) = v.layout(c, 20) {
                    let f = floats::<5>(l, 0).unwrap();
                    a.dof.insert(c.key, Dof { planes: [f[3], f[2], f[1], f[0]], amount: f[4] });
                }
            } else if c.class == c_tint {
                if let Some(l) = v.layout(c, 16) {
                    a.tint2d.insert(c.key, Tint2d { colour: floats::<4>(l, 0).unwrap() });
                }
            }
        }
        Ok(a)
    }

    pub fn bloom(&self, name: &str) -> Bloom {
        self.bloom.get(&hash_key(name)).copied().unwrap_or_default()
    }
    pub fn vignette(&self, name: &str) -> Vignette {
        self.vignette.get(&hash_key(name)).copied().unwrap_or_default()
    }
    pub fn dof(&self, name: &str) -> Dof {
        self.dof.get(&hash_key(name)).copied().unwrap_or_default()
    }
    pub fn tint2d(&self, name: &str) -> Tint2d {
        self.tint2d.get(&hash_key(name)).copied().unwrap_or_default()
    }
    /// How many collections of each kind loaded: bloom, vignette, depth of field, 2D tint.
    pub fn counts(&self) -> [usize; 4] {
        [self.bloom.len(), self.vignette.len(), self.dof.len(), self.tint2d.len()]
    }
}

/// A colour grading cube: edge length and `edge^3` rgb cells, red fastest.
#[derive(Clone, Debug)]
pub struct Cube {
    pub n: u32,
    pub rgb: Vec<u8>,
}

/// The cubes of `COLOURCUBEDICTIONARY.BIN` by resource id.
pub fn load_cubes(data: &[u8]) -> Result<HashMap<u64, Cube>, PfxError> {
    let b = Bundle::parse(data).map_err(|e| PfxError::Bundle(e.to_string()))?;
    let mut out = HashMap::new();
    for e in b.entries.iter().filter(|e| e.type_id == BUNDLE_TYPE_COLOUR_CUBE) {
        let block = b.block(e, 0).map_err(|e| PfxError::Bundle(e.to_string()))?;
        let n = rd_u32(&block, 0)?;
        let cells = (n as usize).checked_pow(3).ok_or(PfxError::Malformed)?;
        if n == 0 || n > 64 || block.len() < 16 + cells * 3 {
            continue;
        }
        out.insert(e.id, Cube { n, rgb: block[16..16 + cells * 3].to_vec() });
    }
    Ok(out)
}

/// Blends cube `b` into `a` at weight `w` (both the same size); `None` if the sizes differ.
pub fn blend_cubes(a: &Cube, b: &Cube, w: f32) -> Option<Cube> {
    if a.n != b.n || a.rgb.len() != b.rgb.len() {
        return None;
    }
    let w = w.clamp(0.0, 1.0);
    let rgb = a.rgb.iter().zip(&b.rgb).map(|(&x, &y)| (f32::from(x) * (1.0 - w) + f32::from(y) * w).round() as u8).collect();
    Some(Cube { n: a.n, rgb })
}

// ---- node faders and hook blenders ------------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Phase {
    Waiting,
    FadeIn,
    Hold,
    FadeOut,
    Finished,
}

fn nonzero(t: f32) -> bool {
    t >= 0.01 || t <= -0.01
}

/// One node of a playing hook (`PFXNodeFader`).
#[derive(Clone, Debug)]
struct Fader {
    start: f32,
    group: usize,
    phase: Phase,
    weight: f32,
    expired: f32,
    forced_fade_out: f32,
    bloom: Bloom,
    vignette: Vignette,
    dof: Dof,
    tint2d: Tint2d,
}

impl Fader {
    fn new(start: f32, group: usize, g: &Group, assets: &Assets) -> Self {
        Self {
            start,
            group,
            phase: Phase::Waiting,
            weight: 0.0,
            expired: 0.0,
            forced_fade_out: 0.0,
            bloom: if g.use_bloom { assets.bloom(&g.bloom) } else { Bloom::default() },
            vignette: if g.use_vignette { assets.vignette(&g.vignette) } else { Vignette::default() },
            dof: if g.use_dof { assets.dof(&g.dof) } else { Dof::default() },
            tint2d: if g.use_tint2d { assets.tint2d(&g.tint2d) } else { Tint2d::default() },
        }
    }

    fn active(&self) -> bool {
        !matches!(self.phase, Phase::Waiting | Phase::Finished)
    }

    /// `PFXNodeFader::Update`: placed by absolute hook time while it runs free, by timestep once a fade-out was forced.
    fn update(&mut self, g: &Group, now: f32, dt: f32) {
        let fade_in = g.fade_in;
        let duration = g.duration;
        let fade_out = if self.forced_fade_out > 0.01 { self.forced_fade_out } else { g.fade_out };
        if nonzero(self.forced_fade_out) {
            match self.phase {
                Phase::Waiting => {
                    self.expired += dt;
                    if self.expired > self.start {
                        self.expired = 0.0;
                        self.phase = Phase::FadeIn;
                        self.weight = 0.0;
                    }
                }
                Phase::FadeIn => {
                    self.expired += dt;
                    self.weight += dt / fade_in;
                    if self.expired > fade_in || self.weight >= 1.0 {
                        self.weight = 1.0;
                        self.expired = 0.0;
                        self.phase = Phase::Hold;
                    }
                }
                Phase::Hold => {
                    self.expired += dt;
                    if self.expired > duration && nonzero(duration) {
                        self.expired = 0.0;
                        self.phase = Phase::FadeOut;
                        self.weight = 1.0;
                    }
                }
                Phase::FadeOut => {
                    self.expired += dt;
                    self.weight -= dt / fade_out;
                    if self.expired > fade_out || self.weight <= 0.0 {
                        self.expired = 0.0;
                        self.weight = 0.0;
                        self.phase = Phase::Finished;
                    }
                }
                Phase::Finished => {}
            }
            return;
        }
        if now < self.start {
            self.expired = now;
            self.weight = 0.0;
            self.phase = Phase::Waiting;
        } else if now < fade_in + self.start {
            self.expired = now - self.start;
            self.phase = Phase::FadeIn;
            self.weight = self.expired / fade_in;
        } else if !(nonzero(duration) && now >= (duration + fade_in) + self.start) {
            self.weight = 1.0;
            self.phase = Phase::Hold;
            self.expired = (now - self.start) - fade_in;
        } else if now >= ((fade_out + duration) + fade_in) + self.start {
            self.expired = 0.0;
            self.phase = Phase::Finished;
            self.weight = 0.0;
        } else {
            self.phase = Phase::FadeOut;
            self.expired = ((now - self.start) - fade_in) - duration;
            self.weight = 1.0 - self.expired / fade_out;
        }
    }

    fn start_fade_out(&mut self, time: f32) {
        self.forced_fade_out = if time <= 0.01 { -1.0 } else { time };
        self.phase = match self.phase {
            Phase::Waiting | Phase::Finished => Phase::Finished,
            _ => Phase::FadeOut,
        };
        self.expired = 0.0;
    }
}

/// One playing hook (`PFXHookNodeBlender`): its faders and the accumulators they fold into.
#[derive(Clone, Debug, Default)]
struct Blender {
    hook: Option<usize>,
    faders: Vec<Fader>,
    time: f32,
    bloom: Acc<Bloom>,
    vignette: Acc<Vignette>,
    dof: Acc<Dof>,
    tint2d: Acc<Tint2d>,
    /// (cube id, weight, count): the 3D tint is stored outright, the last node wins.
    tint3d: Option<(u64, f32)>,
    /// Per type: bloom, vignette, blur, depth of field, 2D tint, 3D tint.
    max: [f32; 6],
}

impl Blender {
    fn initialise(&mut self, hook: usize, bundle: &HookBundle, assets: &Assets, max: [f32; 6]) {
        let h = &bundle.hooks[hook];
        *self = Blender {
            hook: Some(hook),
            faders: h.nodes.iter().map(|&(start, g)| Fader::new(start, g, &bundle.groups[g], assets)).collect(),
            max,
            ..Default::default()
        };
    }

    fn active(&self) -> bool {
        self.hook.is_some() && self.faders.iter().any(|f| f.phase != Phase::Finished)
    }

    fn start_fade_out(&mut self, time: f32) {
        for f in &mut self.faders {
            f.start_fade_out(time);
        }
    }

    fn update(&mut self, bundle: &HookBundle, dt: f32) {
        if self.hook.is_none() {
            return;
        }
        self.bloom = Acc::default();
        self.vignette = Acc::default();
        self.dof = Acc::default();
        self.tint2d = Acc::default();
        self.tint3d = None;
        let now = self.time;
        let max = self.max;
        for f in &mut self.faders {
            let g = &bundle.groups[f.group];
            f.update(g, now, dt);
            if !f.active() {
                continue;
            }
            let w = |cap: f32| if f.weight - cap >= 0.0 { cap } else { f.weight };
            self.bloom.add(g.use_bloom.then_some(&f.bloom), w(max[0]));
            self.vignette.add(g.use_vignette.then_some(&f.vignette), w(max[1]));
            self.dof.add(g.use_dof.then_some(&f.dof), w(max[3]));
            self.tint2d.add(g.use_tint2d.then_some(&f.tint2d), w(max[4]));
            if g.use_tint3d {
                self.tint3d = Some((g.tint3d, w(max[5])));
            }
        }
        self.time += dt;
    }
}

// ---- the arbitrator -----------------------------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum State {
    Normal,
    Crossfade,
    FadeToMenu,
    FullMenu,
    FadeFromMenu,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Background {
    Inactive,
    Running,
    Crossfading,
}

/// One of the two frames of weighted data the arbitrator publishes: a weight of 0 means the effect is absent.
#[derive(Clone, Copy, Debug, Default)]
pub struct Frame {
    pub bloom: (Bloom, f32),
    pub vignette: (Vignette, f32),
    pub dof: (Dof, f32),
    pub tint2d: (Tint2d, f32),
    /// Colour cube resource id and weight.
    pub tint3d: Option<(u64, f32)>,
}

const CUR_A: usize = 0;
const CUR_B: usize = 1;
const MENU: usize = 2;
const BG_A: usize = 3;
const BG_B: usize = 4;

/// `BrnGui::EffectsArbitrator`.
pub struct Arbitrator {
    bundle: HookBundle,
    assets: Assets,
    blenders: [Blender; 5],
    cur: usize,
    out: usize,
    bg_cur: usize,
    bg_out: usize,
    state: State,
    state_before_menu: State,
    background: Background,
    menu_expired: f32,
    menu_to_end: f32,
    cross_expired: f32,
    cross_to_end: f32,
    bg_expired: f32,
    bg_to_end: f32,
}

fn half_fade(bundle: &HookBundle, hook: usize, fade_in: bool) -> f32 {
    let h = &bundle.hooks[hook];
    h.nodes.first().map(|&(_, g)| if fade_in { bundle.groups[g].fade_in } else { bundle.groups[g].fade_out }).unwrap_or(0.0)
}

impl Arbitrator {
    pub fn new(bundle: HookBundle, assets: Assets) -> Self {
        Self {
            bundle,
            assets,
            blenders: Default::default(),
            cur: CUR_A,
            out: CUR_B,
            bg_cur: BG_A,
            bg_out: BG_B,
            state: State::Normal,
            state_before_menu: State::Normal,
            background: Background::Inactive,
            menu_expired: 0.0,
            menu_to_end: 0.0,
            cross_expired: 0.0,
            cross_to_end: 0.0,
            bg_expired: 0.0,
            bg_to_end: 0.0,
        }
    }

    pub fn bundle(&self) -> &HookBundle {
        &self.bundle
    }

    /// The colour cube ids the bundle's groups tint with.
    pub fn cube_ids(&self) -> Vec<u64> {
        let mut v: Vec<u64> = self.bundle.groups.iter().filter(|g| g.use_tint3d).map(|g| g.tint3d).collect();
        v.sort_unstable();
        v.dedup();
        v
    }

    /// Whether a (non-menu) hook is on screen.
    pub fn is_playing(&self) -> bool {
        self.blenders[self.cur].active()
    }

    /// The name of the hook on screen, if any.
    pub fn current_hook(&self) -> Option<&str> {
        self.blenders[self.cur].active().then(|| self.blenders[self.cur].hook.map(|h| self.bundle.hooks[h].name.as_str())).flatten()
    }

    /// Event 495: start a hook (by id, then name) with the per-type weight caps
    /// `[bloom, vignette, blur, depth of field, 2D tint, 3D tint]`.
    pub fn start_hook(&mut self, guid: u32, name: &str, max: [f32; 6]) {
        let Some(hook) = self.bundle.resolve(guid, name, true) else { return };
        let h = &self.bundle.hooks[hook];
        let (priority, transition, time, is_menu) = (h.priority, h.transition, h.transition_time, h.is_menu);
        if !is_menu {
            let cur_active = self.blenders[self.cur].active();
            // a running hook with a stronger (numerically lower) priority keeps the screen
            if cur_active {
                if let Some(ch) = self.blenders[self.cur].hook {
                    if priority > self.bundle.hooks[ch].priority {
                        return;
                    }
                }
            }
            self.out = self.cur;
            self.cur = if self.cur == CUR_A { CUR_B } else { CUR_A };
            self.blenders[self.cur].initialise(hook, &self.bundle, &self.assets, max);
            if cur_active && transition == Transition::Crossfade {
                self.cross_expired = 0.0;
                self.cross_to_end = time;
                self.state = State::Crossfade;
            } else {
                self.state = State::Normal;
            }
            return;
        }
        // a menu hook
        self.blenders[MENU].initialise(hook, &self.bundle, &self.assets, max);
        self.menu_expired = 0.0;
        let was = self.state;
        let keep = !matches!(was, State::FadeToMenu | State::FullMenu | State::FadeFromMenu);
        match transition {
            Transition::Crossfade => {
                let t = if time.abs() < 0.01 { half_fade(&self.bundle, hook, true) } else { time };
                self.menu_to_end = t;
                if keep {
                    self.state_before_menu = was;
                }
                self.state = State::FadeToMenu;
            }
            Transition::Cut => {
                if keep {
                    self.state_before_menu = was;
                }
                self.state = State::FullMenu;
            }
        }
    }

    /// Event 496: stop a hook (and any menu hook).
    pub fn stop_hook(&mut self, guid: u32, name: &str) {
        let Some(hook) = self.bundle.resolve(guid, name, true) else { return };
        if !self.bundle.hooks[hook].is_menu && self.blenders[self.cur].active() && self.blenders[self.cur].hook == Some(hook) {
            self.blenders[self.cur].start_fade_out(0.0);
        }
        self.stop_menu_hook();
    }

    /// Event 497.
    pub fn stop_menu_hook(&mut self) {
        if !matches!(self.state, State::FadeToMenu | State::FullMenu) {
            return;
        }
        let Some(hook) = self.blenders[MENU].hook else { return };
        if self.bundle.hooks[hook].transition == Transition::Crossfade {
            self.blenders[MENU].start_fade_out(0.0);
            self.menu_expired = 0.0;
            self.state = State::FadeFromMenu;
            self.menu_to_end = half_fade(&self.bundle, hook, false);
        } else {
            self.blenders[MENU].start_fade_out(0.0);
            self.state = State::FullMenu;
        }
    }

    /// Event 498: start a background hook at `weight` (no name fall-back: an unknown name is ignored).
    pub fn start_background(&mut self, guid: u32, name: &str, weight: f32) {
        let Some(hook) = self.bundle.resolve(guid, name, false) else { return };
        if self.blenders[self.bg_cur].active() {
            self.bg_out = self.bg_cur;
            self.bg_cur = if self.bg_cur == BG_A { BG_B } else { BG_A };
            let h = &self.bundle.hooks[hook];
            if h.transition == Transition::Crossfade {
                self.bg_to_end = if h.transition_time.abs() < 0.01 { half_fade(&self.bundle, hook, true) } else { h.transition_time };
            }
            self.bg_expired = 0.0;
            self.background = Background::Crossfading;
        } else {
            self.background = Background::Running;
        }
        self.blenders[self.bg_cur].initialise(hook, &self.bundle, &self.assets, [weight; 6]);
    }

    /// Event 499.
    pub fn stop_background(&mut self, guid: u32, name: &str) {
        let Some(hook) = self.bundle.resolve(guid, name, false) else { return };
        if self.blenders[self.bg_cur].active() && self.blenders[self.bg_cur].hook == Some(hook) {
            self.blenders[self.bg_cur].start_fade_out(0.0);
        }
    }

    /// `UpdateHooks`: one step of `dt` seconds.
    pub fn update(&mut self, dt: f32) {
        let bundle = &self.bundle;
        if matches!(self.state, State::Normal | State::Crossfade) {
            match self.background {
                Background::Running => {
                    self.blenders[self.bg_cur].update(bundle, dt);
                    if !self.blenders[self.bg_cur].active() {
                        self.background = Background::Inactive;
                    }
                }
                Background::Crossfading => {
                    self.bg_expired += dt;
                    self.blenders[self.bg_cur].update(bundle, dt);
                    if self.bg_expired >= self.bg_to_end {
                        self.background = Background::Running;
                    }
                }
                Background::Inactive => {}
            }
        }
        match self.state {
            State::Normal => {
                if self.blenders[self.cur].active() {
                    self.blenders[self.cur].update(bundle, dt);
                }
            }
            State::Crossfade => {
                self.cross_expired += dt;
                self.blenders[self.cur].update(bundle, dt);
                if self.cross_expired >= self.cross_to_end {
                    self.state = State::Normal;
                }
            }
            State::FadeToMenu => {
                self.menu_expired += dt;
                self.blenders[MENU].update(bundle, dt);
                if self.menu_expired >= self.menu_to_end {
                    self.menu_expired = 0.0;
                    self.state = State::FullMenu;
                    self.menu_to_end = 0.0;
                }
            }
            State::FadeFromMenu | State::FullMenu => {
                if self.state == State::FadeFromMenu {
                    self.menu_expired += dt;
                }
                self.blenders[MENU].update(bundle, dt);
                if !self.blenders[MENU].active() {
                    self.state = self.state_before_menu;
                }
            }
        }
        // the outgoing blenders of a crossfade keep their last blended data: they are not stepped
    }

    /// `GenerateEffectFrameEvents`: frame 0 carries the current hook (crossfaded against the outgoing one), frame 1 the
    /// menu hook while a menu phase runs, else the background hook, weighted by what frame 0 left over.
    pub fn frames(&self) -> [Frame; 2] {
        let (mut f0, mut f1) = (Frame::default(), Frame::default());
        let (w0, w1) = match self.state {
            State::Normal | State::Crossfade => (1.0, 0.0),
            State::FadeToMenu => {
                let w = self.menu_expired / self.menu_to_end;
                (1.0 - w, w)
            }
            State::FullMenu => (0.0, 1.0),
            State::FadeFromMenu => {
                let w = self.menu_expired / self.menu_to_end;
                (w, 1.0 - w)
            }
        };
        let cur = &self.blenders[self.cur];
        let out = &self.blenders[self.out];
        let crossfading = self.state == State::Crossfade;
        let cross = if crossfading { self.cross_expired / self.cross_to_end } else { 0.0 };
        let menu_phase = matches!(self.state, State::FadeToMenu | State::FullMenu | State::FadeFromMenu);

        // one effect type across the three frame-1 arms
        fn pick<T: Mix>(cur: &Acc<T>, out: &Acc<T>, crossfading: bool, cross: f32) -> Option<Acc<T>> {
            if cur.count <= 0.0 {
                return None;
            }
            if crossfading && out.count > 0.0 {
                let mut a = Acc::default();
                a.add(Some(&cur.data), cross * cur.weight);
                a.add(Some(&out.data), (1.0 - cross) * out.weight);
                return Some(a);
            }
            Some(*cur)
        }
        macro_rules! effect {
            ($field:ident, $f1w:ident) => {{
                let mut acc_w = 0.0;
                if self.state != State::FullMenu && cur.hook.is_some() && cur.active() {
                    if let Some(a) = pick(&cur.$field, &out.$field, crossfading, cross) {
                        f0.$field = (a.data, a.weight * w0);
                        acc_w = a.weight * w0;
                    }
                }
                let $f1w = acc_w;
                let menu = &self.blenders[MENU];
                let bg = &self.blenders[self.bg_cur];
                let bg_out = &self.blenders[self.bg_out];
                if menu_phase && menu.$field.count > 0.0 {
                    f1.$field = (menu.$field.data, menu.$field.weight * w1);
                } else if self.background != Background::Inactive && bg.$field.count > 0.0 {
                    let fade = if self.background == Background::Crossfading { self.bg_expired / self.bg_to_end } else { 0.0 };
                    if self.background == Background::Crossfading && bg_out.$field.count > 0.0 {
                        let mut a = Acc::default();
                        a.add(Some(&bg.$field.data), fade * bg.$field.weight);
                        a.add(Some(&bg_out.$field.data), (1.0 - fade) * bg_out.$field.weight);
                        f1.$field = (a.data, (1.0 - $f1w) * a.weight);
                    } else {
                        f1.$field = (bg.$field.data, (1.0 - $f1w) * bg.$field.weight);
                    }
                }
            }};
        }
        effect!(bloom, _b);
        effect!(vignette, _v);
        effect!(dof, _d);
        effect!(tint2d, _t);

        // the 3D tint is a cube id, not a blend
        let mut f0_tint_w = 0.0;
        let mut f0_has = false;
        if self.state != State::FullMenu && cur.active() {
            if let Some((id, w)) = cur.tint3d {
                if crossfading && out.tint3d.is_some() {
                    f0.tint3d = Some((id, w * cross));
                    f0_tint_w = w * cross;
                    f1.tint3d = out.tint3d.map(|(i, ow)| (i, (1.0 - cross) * ow));
                } else {
                    f0.tint3d = Some((id, w));
                    f0_tint_w = w;
                }
                f0_has = true;
            }
        }
        let menu = &self.blenders[MENU];
        let bg = &self.blenders[self.bg_cur];
        let bg_out = &self.blenders[self.bg_out];
        if menu_phase && menu.tint3d.is_some() {
            let (id, w) = menu.tint3d.unwrap();
            f1.tint3d = Some((id, w * w1));
        } else if self.background != Background::Inactive && bg.tint3d.is_some() {
            let (id, w) = bg.tint3d.unwrap();
            let fade = if self.background == Background::Crossfading { self.bg_expired / self.bg_to_end } else { 0.0 };
            if self.background == Background::Crossfading && bg_out.tint3d.is_some() && !f0_has {
                let (oid, ow) = bg_out.tint3d.unwrap();
                f0.tint3d = Some((oid, (1.0 - fade) * ow));
                f1.tint3d = Some((id, fade * w));
                } else {
                f1.tint3d = Some((id, (1.0 - f0_tint_w) * w));
                }
        }
        [f0, f1]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    fn root() -> Option<PathBuf> {
        let p = std::env::var_os("BP_GAME_DIR").map(PathBuf::from).unwrap_or_else(|| PathBuf::from(r"D:\Games\Burnout Paradise"));
        p.join("POSTFX").is_dir().then_some(p)
    }

    fn retail() -> Option<(HookBundle, Assets, HashMap<u64, Cube>)> {
        let r = root()?.join("POSTFX");
        Some((
            HookBundle::from_file(&std::fs::read(r.join("PFXHOOKS.PFX")).ok()?).ok()?,
            Assets::from_file(&std::fs::read(r.join("POSTFXVAULT.BIN")).ok()?).ok()?,
            load_cubes(&std::fs::read(r.join("COLOURCUBEDICTIONARY.BIN")).ok()?).ok()?,
        ))
    }

    fn group(fade_in: f32, duration: f32, fade_out: f32) -> Group {
        Group {
            id: 0,
            fade_in,
            fade_out,
            duration,
            use_bloom: false,
            use_vignette: false,
            use_dof: false,
            use_blur: false,
            use_tint2d: true,
            use_tint3d: false,
            bloom: String::new(),
            vignette: String::new(),
            dof: String::new(),
            blur: String::new(),
            tint2d: "white".into(),
            tint3d: 0,
        }
    }

    fn flash() -> HookBundle {
        HookBundle {
            groups: vec![group(0.1, 0.2, 0.3)],
            hooks: vec![
                Hook { name: "2dflash".into(), id: 1, priority: 5, transition: Transition::Cut, transition_time: 0.0, is_menu: false, nodes: vec![(0.0, 0)] },
                Hook { name: "strong".into(), id: 2, priority: 1, transition: Transition::Crossfade, transition_time: 0.5, is_menu: false, nodes: vec![(0.0, 0)] },
            ],
        }
    }

    #[test]
    fn retail_bundle_parses_with_its_assets_and_cubes() {
        let Some((b, a, cubes)) = retail() else { return };
        assert_eq!((b.hooks.len(), b.groups.len()), (68, 70));
        assert!(b.by_name("2dflash").is_some(), "the fall-back hook exists");
        assert!(b.by_name("Crash").is_some());
        let [bloom, vig, dof, tint] = a.counts();
        assert!(bloom + vig + dof + tint > 40, "assets loaded: {:?}", a.counts());
        // every asset a group names is in the vault, every cube a group names is in the dictionary
        let (mut missing, mut named) = (0, 0);
        for g in &b.groups {
            for (used, name, found) in [
                (g.use_bloom, &g.bloom, a.bloom.contains_key(&hash_key(&g.bloom))),
                (g.use_vignette, &g.vignette, a.vignette.contains_key(&hash_key(&g.vignette))),
                (g.use_dof, &g.dof, a.dof.contains_key(&hash_key(&g.dof))),
                (g.use_tint2d, &g.tint2d, a.tint2d.contains_key(&hash_key(&g.tint2d))),
            ] {
                if used {
                    named += 1;
                    if !found {
                        missing += 1;
                        eprintln!("group {} names {name:?}, not in the vault", g.id);
                    }
                }
            }
            if g.use_tint3d {
                named += 1;
                if !cubes.contains_key(&g.tint3d) {
                    missing += 1;
                    eprintln!("group {} names cube {:#x}, not in the dictionary", g.id, g.tint3d);
                }
            }
        }
        assert!(named > 30);
        assert_eq!(missing, 0, "{missing} of {named} named assets are unresolved");
    }

    #[test]
    fn fader_envelope_runs_in_absolute_time() {
        let g = group(0.1, 0.2, 0.3);
        let mut f = Fader::new(0.0, 0, &g, &Assets::default());
        let at = |t: f32, f: &mut Fader| {
            f.update(&g, t, 0.0);
            (f.phase, f.weight)
        };
        assert_eq!(at(0.05, &mut f), (Phase::FadeIn, 0.5));
        assert_eq!(at(0.2, &mut f), (Phase::Hold, 1.0));
        let (p, w) = at(0.4, &mut f);
        assert_eq!(p, Phase::FadeOut);
        assert!((w - (1.0 - 0.1 / 0.3)).abs() < 1e-5);
        assert_eq!(at(0.7, &mut f), (Phase::Finished, 0.0));
    }

    #[test]
    fn forced_fade_out_steps_by_timestep() {
        let g = group(0.1, 0.0, 0.4);
        let mut f = Fader::new(0.0, 0, &g, &Assets::default());
        f.update(&g, 1.0, 0.0);
        assert_eq!(f.phase, Phase::Hold, "zero duration holds until stopped");
        f.start_fade_out(0.0);
        for _ in 0..3 {
            f.update(&g, 0.0, 0.1);
        }
        assert_eq!(f.phase, Phase::FadeOut);
        for _ in 0..3 {
            f.update(&g, 0.0, 0.1);
        }
        assert_eq!(f.phase, Phase::Finished);
    }

    #[test]
    fn a_hook_plays_and_ends() {
        let mut a = Arbitrator::new(flash(), Assets::default());
        a.start_hook(0, "2dflash", [1.0; 6]);
        assert!(a.is_playing());
        a.update(0.0);
        for _ in 0..20 {
            a.update(0.01);
        }
        let w = a.frames()[0].tint2d.1;
        assert!(w > 0.0 && w <= 1.0, "mid-hook weight {w}");
        for _ in 0..200 {
            a.update(0.01);
        }
        assert!(!a.is_playing());
        assert_eq!(a.frames()[0].tint2d.1, 0.0);
    }

    #[test]
    fn a_stronger_hook_keeps_the_screen_and_an_unknown_name_falls_back() {
        let mut a = Arbitrator::new(flash(), Assets::default());
        a.start_hook(2, "", [1.0; 6]);
        a.update(0.0);
        a.start_hook(1, "", [1.0; 6]);
        assert_eq!(a.current_hook(), Some("strong"), "priority 5 does not replace priority 1");
        let mut b = Arbitrator::new(flash(), Assets::default());
        b.start_hook(0, "no such hook", [1.0; 6]);
        assert_eq!(b.current_hook(), Some("2dflash"));
        let mut c = Arbitrator::new(flash(), Assets::default());
        c.start_background(0, "no such hook", 1.0);
        assert_eq!(c.background, Background::Inactive, "backgrounds have no fall-back");
    }

    #[test]
    fn the_per_type_cap_limits_a_node() {
        let mut a = Arbitrator::new(flash(), Assets::default());
        a.start_hook(1, "", [1.0, 1.0, 1.0, 1.0, 0.25, 1.0]);
        a.update(0.0);
        for _ in 0..30 {
            a.update(0.01);
        }
        assert!((a.frames()[0].tint2d.1 - 0.25).abs() < 1e-5);
    }

    #[test]
    fn fold_keeps_the_base_where_no_layer_applies() {
        let base = Tint2d { colour: [0.1, 0.2, 0.3, 0.0] };
        assert_eq!(fold(&base, &[(Tint2d { colour: [1.0; 4] }, 0.0)]), base);
        let r = fold(&base, &[(Tint2d { colour: [1.0, 1.0, 1.0, 0.0] }, 0.5)]);
        assert!((r.colour[0] - 0.55).abs() < 1e-6);
        let two = fold(&base, &[(Tint2d { colour: [1.0; 4] }, 0.25), (Tint2d { colour: [0.0; 4] }, 0.25)]);
        assert!((two.colour[0] - (0.1 * 0.5 + 0.25)).abs() < 1e-6);
    }

    #[test]
    fn retail_crash_hook_publishes_weighted_effects() {
        let Some((b, a, _)) = retail() else { return };
        let mut arb = Arbitrator::new(b, a);
        arb.start_hook(0, "Crash", [1.0; 6]);
        arb.update(0.0);
        let mut peak = 0.0f32;
        for _ in 0..240 {
            arb.update(1.0 / 60.0);
            let f = arb.frames()[0];
            peak = peak.max(f.bloom.1).max(f.vignette.1).max(f.dof.1).max(f.tint2d.1);
        }
        assert!(peak > 0.0, "the Crash hook shows something");
    }
}
