//! Retail collision splices and impulse driven selection.
//! Layout evidence: Volatility Splicer.cs and ARTIST BrnCollisionStateManager.
//! Host debounce is intentionally separate from the authored bin parameters.
use super::{
    catalog::{self, u32_at},
    codec::{Decoder, Pcm},
};
use anyhow::{ensure, Context, Result};
use std::{collections::HashMap, num::NonZero, path::Path, time::Duration};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ImpactSize {
    Small,
    Medium,
    Heavy,
}
#[derive(Debug, Clone, Copy)]
pub struct CollisionInput {
    /// Authored prop resource id selects the separate E_PROP material/bin pipeline.
    /// Unmapped props stay silent, as MapPropTypeToMaterial culls them.
    pub prop_resource: Option<u64>,
    pub contact_id: u64,
    /// Actual contact impulse in N s. Do not use the crash-state bool as a trigger.
    pub impulse_ns: f32,
    pub relative_speed: f32,
    pub physics_dt: f32,
    pub material_a: u64,
    pub material_b: u64,
    /// Retail eAction: Collision=1, Detach=2, Hinging=4, Cracking=32.
    pub action: u32,
    /// Retail eOrientation flags: front1, side2, rear4, roof8, bottom16.
    pub orientation: u32,
    pub game_mode_flags: u32,
    pub camera_flags: u32,
    pub fatal: bool,
}
impl Default for CollisionInput {
    fn default() -> Self {
        Self {
            prop_resource: None,
            contact_id: 0,
            impulse_ns: 0.,
            relative_speed: 0.,
            physics_dt: 1. / 60.,
            material_a: 16,
            material_b: 2,
            action: 1,
            orientation: 1,
            game_mode_flags: 1,
            camera_flags: 1,
            fatal: false,
        }
    }
}
#[derive(Clone)]
pub(super) struct Layer {
    pcm: Pcm,
    volume: f32,
    pitch: f32,
    offset: f32,
    duration: f32,
    fade_in: f32,
    fade_out: f32,
}
pub(super) struct Splice {
    volume: f32,
    layers: Vec<Layer>,
}
#[derive(Clone)]
struct Bin {
    prop: bool,
    key: u64,
    material_a: u64,
    material_b: u64,
    action: u32,
    orientation: u32,
    game_modes: u32,
    cameras: u32,
    fatality: u32,
    min: f32,
    max: f32,
    threshold: [f32; 2],
    volume: [f32; 3],
    pitch: [f32; 3],
    ids: [Vec<u16>; 3],
}
pub struct CollisionBank {
    bins: Vec<Bin>,
    prop_materials: HashMap<u64, u64>,
    splices: HashMap<u16, Splice>,
}
fn word(d: &[u8], at: usize) -> Result<u64> {
    Ok(u64::from_le_bytes(
        d.get(at..at + 8).context("collision qword")?.try_into()?,
    ))
}
fn float(d: &[u8], at: usize) -> Result<f32> {
    let f = f32::from_bits(u32_at(d, at)?);
    ensure!(f.is_finite(), "nonfinite collision parameter");
    Ok(f)
}
fn half(d: &[u8], at: usize) -> Result<u16> {
    Ok(u16::from_le_bytes(
        d.get(at..at + 2).context("collision word")?.try_into()?,
    ))
}
fn slice(d: &[u8], o: usize, n: usize) -> Result<&[u8]> {
    let a = u32_at(d, o)? as usize;
    let n = u32_at(d, n)? as usize;
    d.get(a..a.checked_add(n).context("collision range overflow")?)
        .context("collision vault range")
}
fn bins(d: &[u8]) -> Result<(Vec<Bin>, HashMap<u64, u64>)> {
    let v = slice(d, 0, 4)?;
    let b = slice(d, 8, 12)?;
    let (mut at, mut exp, mut ptr) = (0, None, None);
    while at < v.len() {
        let n = u32_at(v, at + 4)? as usize;
        ensure!(n >= 8, "invalid collision vault chunk");
        let end = at.checked_add(n).context("collision chunk overflow")?;
        let c = v.get(at + 8..end).context("truncated collision vault")?;
        match &v[at..at + 4] {
            b"NpxE" => exp = Some(c),
            b"NrtP" => ptr = Some(c),
            _ => {}
        }
        at = end;
    }
    let (mut ctx, mut fix, mut texts) = (0, HashMap::new(), HashMap::new());
    for r in ptr.context("collision PtrN missing")?.chunks_exact(16) {
        let slot = u32_at(r, 0)? as usize;
        let kind = half(r, 4)?;
        let flag = half(r, 6)?;
        let target = word(r, 8)? as usize;
        match kind {
            0 => break,
            2 => ctx = flag,
            3 if ctx == 0 => {
                fix.insert(slot, target);
            }
            3 if ctx == 1 => {
                texts.insert(slot, target);
            }
            _ => {}
        }
    }
    let exp = exp.context("collision ExpN missing")?;
    let n = u32_at(exp, 0)? as usize;
    ensure!(
        n <= exp.len().saturating_sub(8) / 24,
        "collision exports truncated"
    );
    // The PC vault carries separate regular and prop lists. Select by each
    // Attrib class key, preserving authored list order for both pipelines.
    let mut ordered_keys = Vec::new();
    let mut prop_keys = Vec::new();
    let mut prop_materials = HashMap::new();
    let mut list_count = 0usize;
    for i in 0..n {
        let pos = u32_at(exp, 8 + i * 24 + 20)? as usize;
        let class = word(v, pos + 8)?;
        if class == 0xF86D8C0755C79CC2 || class == 0x963577B14F10D01F {
            let keys = if class == 0x963577B14F10D01F {
                &mut prop_keys
            } else {
                &mut ordered_keys
            };
            list_count += 1;
            if let Some(&layout) = fix.get(&(pos + 40)) {
                let count = u32_at(b, layout + 0x4d0)? as usize;
                ensure!(count <= 51, "invalid collision bin list");
                for j in 0..count {
                    keys.push(word(b, layout + 16 + 24 * j)?);
                }
            }
        } else if class == 0x4916214D378020A6 {
            if let Some(&layout) = fix.get(&(pos + 40)) {
                let count = u32_at(b, layout + 0x1008)? as usize;
                ensure!(count < 500, "prop material mapping count");
                for j in 0..count {
                    let resource = word(b, layout + 8 + j * 8)?;
                    let index = *b.get(layout + 0x1018 + j).context("prop material index")?;
                    ensure!(index < 64, "prop material index exceeds mask width");
                    prop_materials.insert(resource, 1u64 << index);
                }
            }
        }
    }
    ensure!(
        list_count == 2 && !ordered_keys.is_empty() && !prop_keys.is_empty(),
        "active collision bin list missing"
    );
    let mut out = Vec::new();
    for i in 0..n {
        let a = u32_at(exp, 8 + 24 * i + 20)? as usize;
        let class = word(v, a + 8)?;
        if class != 0x3DFA53FAFE5BD9D7 && class != 0x4154BD6DE9FF326C {
            continue;
        }
        let Some(&a) = fix.get(&(a + 40)) else {
            continue;
        };
        let bank = texts
            .get(&(a + 0x30))
            .and_then(|&p| b.get(p..))
            .and_then(|s| s.iter().position(|&c| c == 0).map(|n| &s[..n]));
        if bank != Some(b"CollisionSpliceBank".as_slice()) {
            continue;
        }
        let mut ids: [Vec<u16>; 3] = Default::default();
        for (j, (o, c)) in [(0x50, 0x160), (0xa8, 0x164), (0x100, 0x168)]
            .into_iter()
            .enumerate()
        {
            let n = u32_at(b, a + c)? as usize;
            ensure!(
                n <= 20,
                "collision sample count exceeds authored fixed layout"
            );
            for k in 0..n {
                ids[j].push(
                    u16::try_from(u32_at(b, a + o + 4 * k)?)
                        .context("negative collision splice id")?,
                );
            }
        }
        out.push(Bin {
            prop: class == 0x4154BD6DE9FF326C,
            key: word(v, u32_at(exp, 8 + 24 * i + 20)? as usize)?,
            material_a: word(b, a + 0x40)?,
            material_b: word(b, a + 0x38)?,
            action: u32_at(b, a + 0x180)?,
            orientation: u32_at(b, a + 0x15c)?,
            game_modes: u32_at(b, a + 0x174)?,
            cameras: u32_at(b, a + 0x17c)?,
            fatality: u32_at(b, a + 0x178)?,
            min: float(b, a + 0x154)?,
            max: float(b, a + 0x158)?,
            threshold: [float(b, a + 0x20)?, float(b, a + 0x24)?],
            volume: [float(b, a)?, float(b, a + 4)?, float(b, a + 8)?],
            pitch: [
                float(b, a + 0x10)?,
                float(b, a + 0x14)?,
                float(b, a + 0x18)?,
            ],
            ids,
        });
    }
    // Preserve the authored list order used by BinLookupCache, rather than
    // interpreting ExpN export order or sorting by collection hash.
    out.retain(|b| {
        if b.prop {
            prop_keys.contains(&b.key)
        } else {
            ordered_keys.contains(&b.key)
        }
    });
    out.sort_by_key(|b| {
        (
            b.prop,
            (if b.prop { &prop_keys } else { &ordered_keys })
                .iter()
                .position(|&key| key == b.key)
                .unwrap(),
        )
    });
    ensure!(!out.is_empty(), "no retail collision bins");
    Ok((out, prop_materials))
}
/// Decodes a splice bank (`SOUND/SPLICER/*.BUNDLE`, resource 0xa025): shared PCM samples, then the
/// splice headers and their layer references. The collision and HUD presentation banks share this layout.
pub(super) fn decode_splices(d: &[u8], decoder: &Decoder) -> Result<(HashMap<u16, Splice>, usize)> {
    ensure!(u32_at(d, 0)? == 1, "unsupported collision splice version");
    let n = u32_at(d, 8)? as usize;
    ensure!(n > 0 && n <= 4096, "invalid collision splice count");
    let refs_at = 12 + n * 24;
    let table = 12usize
        .checked_add(u32_at(d, 4)? as usize)
        .context("collision table overflow")?;
    let count = u32_at(d, table)? as usize;
    ensure!(count <= 4096, "too many collision samples");
    let start = table + 4 + count * 4;
    let mut pcm = Vec::with_capacity(count);
    for i in 0..count {
        let at = start + u32_at(d, table + 4 + 4 * i)? as usize;
        let end = if i + 1 < count {
            start + u32_at(d, table + 8 + 4 * i)? as usize
        } else {
            d.len()
        };
        let bytes = d.get(at..end).context("collision sample bounds")?;
        pcm.push(
            decoder
                .decode(bytes, "snr", 0, None)
                .with_context(|| format!("retail collision sample {i}"))?,
        );
    }
    let mut cursor = refs_at;
    let mut splices = HashMap::new();
    for i in 0..n {
        let at = 12 + 24 * i;
        let h = d.get(at..at + 24).context("collision header bounds")?;
        let id = half(h, 4)?;
        let nr = h[7] as usize;
        ensure!(nr <= 16, "too many collision layers");
        let mut layers = Vec::with_capacity(nr);
        for _ in 0..nr {
            let r = d
                .get(cursor..cursor + 44)
                .context("collision reference bounds")?;
            cursor += 44;
            let s = half(r, 0)? as usize;
            layers.push(Layer {
                pcm: pcm.get(s).context("collision sample reference")?.clone(),
                volume: float(r, 4)?,
                pitch: float(r, 8)?,
                offset: float(r, 12)?.max(0.),
                duration: float(r, 20)?.max(0.),
                fade_in: float(r, 24)?.max(0.),
                fade_out: float(r, 28)?.max(0.),
            });
        }
        splices.insert(
            id,
            Splice {
                volume: float(h, 8)?,
                layers,
            },
        );
    }
    ensure!(cursor == table, "collision sizedata mismatch");
    Ok((splices, pcm.len()))
}
/// Plays one splice from its layers, scaled by the splice's own volume (`CollisionCue::source` path).
pub(super) fn splice_source(splice: &Splice) -> CollisionSource {
    let layers = splice
        .layers
        .iter()
        .map(|l| {
            let mut l = l.clone();
            l.volume *= splice.volume;
            l
        })
        .collect();
    CollisionSource::new(layers)
}
impl CollisionBank {
    /// Called on the asset worker; all compressed audio and I/O stays off playback.
    pub fn prepare(root: &Path, decoder: &Decoder) -> Result<Self> {
        let global = catalog::resources(&root.join("SOUND/BURNOUTGLOBALDATA.BIN"), &[28])?
            .into_iter()
            .next()
            .context("collision global vault missing")?;
        let (bins, prop_materials) = bins(&global.data)?;
        let bank = catalog::resources(
            &root.join("SOUND/SPLICER/COLLISIONSPLICEBANK.BUNDLE"),
            &[0xa025],
        )?
        .into_iter()
        .next()
        .context("collision splice bank missing")?;
        let d = catalog::body(&bank.data)?;
        let (splices, samples) = decode_splices(d, decoder)?;
        let bank = Self {
            bins,
            splices,
            prop_materials,
        };
        tracing::info!(
            "retail collision bank: {} bins, {} splices, {} shared samples",
            bank.bins.len(),
            bank.splices.len(),
            samples
        );
        Ok(bank)
    }
    pub fn cue(&self, input: &CollisionInput, sequence: u64) -> Option<CollisionCue> {
        if !input.impulse_ns.is_finite()
            || input.impulse_ns <= 0.
            || !input.physics_dt.is_finite()
            || input.physics_dt <= 0.
        {
            return None;
        }
        let impulse = input.impulse_ns / (320000. * input.physics_dt);
        let prop = input.prop_resource.is_some();
        let material_a = if let Some(resource) = input.prop_resource {
            *self.prop_materials.get(&resource)?
        } else {
            input.material_a
        };
        for bin in self.bins.iter().filter(|b| {
            b.prop == prop
                && ((b.material_a & material_a != 0 && b.material_b & input.material_b != 0)
                    || (!prop
                        && b.material_a & input.material_b != 0
                        && b.material_b & material_a != 0))
                && b.action & input.action != 0
                && b.orientation & input.orientation != 0
                && b.game_modes & input.game_mode_flags != 0
                && b.cameras & input.camera_flags != 0
                && b.fatality & (if input.fatal { 2 } else { 1 }) != 0
                && impulse >= b.min
        }) {
            let norm = normalized_bin_impulse(impulse, bin.min, bin.max);
            let index = if norm > bin.threshold[1] {
                2
            } else if norm > bin.threshold[0] {
                1
            } else {
                0
            };
            let ids = &bin.ids[index];
            if ids.is_empty() {
                continue;
            }
            let id = ids[(sequence as usize) % ids.len()];
            let Some(splice) = self.splices.get(&id) else {
                continue;
            };
            let gain = (bin.volume[index] * splice.volume).max(0.);
            let pitch = bin.pitch[index].clamp(0.25, 4.);
            let layers = splice
                .layers
                .iter()
                .map(|l| {
                    let mut l = l.clone();
                    l.volume *= gain;
                    l.pitch *= pitch;
                    l
                })
                .collect();
            return Some(CollisionCue {
                splice_id: id,
                size: [ImpactSize::Small, ImpactSize::Medium, ImpactSize::Heavy][index],
                gain,
                layers,
            });
        }
        None
    }
}
/// SelectCollisionBin @0x826AA324: preserve PPC fsel behavior, including
/// MAX==MIN (NaN/positive infinity ends on the second select's 1.0).
fn normalized_bin_impulse(impulse: f32, min: f32, max: f32) -> f32 {
    let x = (impulse - min) / (max - min);
    let x = if -x >= 0. { 0. } else { x };
    if 1. - x >= 0. {
        x
    } else {
        1.
    }
}
pub struct CollisionCue {
    pub splice_id: u16,
    pub size: ImpactSize,
    pub gain: f32,
    layers: Vec<Layer>,
}
impl CollisionCue {
    pub fn source(self) -> CollisionSource {
        CollisionSource::new(self.layers)
    }
}
/// Bounded contact history prevents a resting/sliding wall manifold from re-firing
/// its initial impact every simulation step. A stronger distinct impact can escalate.
pub struct CollisionController {
    bank: CollisionBank,
    history: Vec<(u64, f32, f32)>,
    sequence: u64,
}
impl CollisionController {
    pub fn new(bank: CollisionBank) -> Self {
        Self {
            bank,
            history: Vec::with_capacity(16),
            sequence: 0,
        }
    }
    pub fn reset(&mut self) {
        self.history.clear();
        self.sequence = 0;
    }
    pub fn advance(&mut self, dt: f32) {
        let dt = if dt.is_finite() { dt.clamp(0., 1.) } else { 0. };
        for h in &mut self.history {
            h.1 += dt;
        }
        self.history.retain(|h| h.1 < 0.5);
    }
    pub fn update(&mut self, input: &CollisionInput, dt: f32) -> Option<CollisionCue> {
        let dt = if dt.is_finite() { dt.clamp(0., 1.) } else { 0. };
        for h in &mut self.history {
            h.1 += dt;
        }
        self.history.retain(|h| h.1 < 0.5);
        if !input.relative_speed.is_finite()
            || input.relative_speed < 0.15
            || !input.impulse_ns.is_finite()
            || input.impulse_ns <= 0.
        {
            return None;
        }
        if let Some(h) = self.history.iter_mut().find(|h| h.0 == input.contact_id) {
            let age = h.1;
            h.1 = 0.;
            if age < 0.12 || input.impulse_ns <= h.2 * 1.8 {
                return None;
            }
            h.2 = input.impulse_ns;
        }
        let cue = self.bank.cue(input, self.sequence);
        if cue.is_some() {
            if !self.history.iter().any(|h| h.0 == input.contact_id) {
                if self.history.len() == 16 {
                    self.history.remove(0);
                }
                self.history.push((input.contact_id, 0., input.impulse_ns));
            }
            self.sequence = self.sequence.wrapping_add(1);
        }
        cue
    }
}
/// Mix short retail layers directly from shared PCM. The host adapter normalizes
/// the raised-cosine phase so authored attack/decay joins remain continuous. All storage is prepared before
/// queueing; next() performs bounded interpolation and applies authored fade envelopes.
pub struct CollisionSource {
    layers: Vec<Layer>,
    at: usize,
    frames: usize,
}
impl CollisionSource {
    fn new(layers: Vec<Layer>) -> Self {
        let end = layers
            .iter()
            .map(|l| {
                let full = l.pcm.samples.len() as f32
                    / l.pcm.channels as f32
                    / l.pcm.rate as f32
                    / l.pitch.max(0.01);
                l.offset
                    + if l.duration > 0. {
                        l.duration.min(full)
                    } else {
                        full
                    }
            })
            .fold(0., f32::max)
            .min(12.);
        Self {
            layers,
            at: 0,
            frames: (end * 48000.).ceil() as usize,
        }
    }
}
impl Iterator for CollisionSource {
    type Item = f32;
    fn next(&mut self) -> Option<f32> {
        if self.at >= self.frames * 2 {
            return None;
        }
        let time = (self.at / 2) as f32 / 48000.;
        let channel = self.at % 2;
        self.at += 1;
        let mut output = 0.;
        for l in &self.layers {
            let time = time - l.offset;
            if time < 0. || l.pitch <= 0. {
                continue;
            }
            let frames = l.pcm.samples.len() / l.pcm.channels as usize;
            let full = frames as f32 / l.pcm.rate as f32 / l.pitch;
            let duration = if l.duration > 0. {
                l.duration.min(full)
            } else {
                full
            };
            if time >= duration {
                continue;
            }
            let pos = time * l.pitch * l.pcm.rate as f32;
            let a = pos as usize;
            if a >= frames {
                continue;
            }
            let b = (a + 1).min(frames - 1);
            let c = channel.min(l.pcm.channels as usize - 1);
            let v = l.pcm.samples[a * l.pcm.channels as usize + c];
            let w = l.pcm.samples[b * l.pcm.channels as usize + c];
            let envelope = if l.fade_in > f32::EPSILON && time < l.fade_in {
                1. - ((time / l.fade_in) * std::f32::consts::FRAC_PI_2).cos()
            } else if l.fade_out > f32::EPSILON && time > l.fade_out && l.duration > l.fade_out {
                (1. - ((1. - (time - l.fade_out) / (l.duration - l.fade_out))
                    * std::f32::consts::FRAC_PI_2)
                    .cos())
                .max(0.)
            } else {
                1.
            };
            output += (v + (w - v) * (pos - a as f32)) * l.volume * envelope;
        }
        Some(output.clamp(-1., 1.))
    }
}
impl rodio::Source for CollisionSource {
    fn current_span_len(&self) -> Option<usize> {
        Some(self.frames * 2 - self.at)
    }
    fn channels(&self) -> NonZero<u16> {
        NonZero::new(2).unwrap()
    }
    fn sample_rate(&self) -> NonZero<u32> {
        NonZero::new(48000).unwrap()
    }
    fn total_duration(&self) -> Option<Duration> {
        Some(Duration::from_secs_f64(self.frames as f64 / 48000.))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Arc;
    fn bank() -> CollisionBank {
        let pcm = Pcm {
            rate: 48000,
            channels: 1,
            samples: Arc::new(vec![0.2; 480]),
        };
        let mut splices = HashMap::new();
        for id in 0..3 {
            splices.insert(
                id,
                Splice {
                    volume: 1.,
                    layers: vec![Layer {
                        pcm: pcm.clone(),
                        volume: 1.,
                        pitch: 1.,
                        offset: 0.,
                        duration: 0.,
                        fade_in: 0.,
                        fade_out: 0.,
                    }],
                },
            );
        }
        CollisionBank {
            bins: vec![Bin {
                prop: false,
                key: 0,
                material_a: 16,
                material_b: 2,
                action: 1,
                orientation: 31,
                game_modes: 0x7fff_ffff,
                cameras: 0x7fff_ffff,
                fatality: 3,
                min: 0.01,
                max: 1.,
                threshold: [0.3, 0.7],
                volume: [1.; 3],
                pitch: [1.; 3],
                ids: [vec![0], vec![1], vec![2]],
            }],
            splices,
            prop_materials: HashMap::new(),
        }
    }
    fn input(impulse: f32) -> CollisionInput {
        CollisionInput {
            impulse_ns: impulse,
            relative_speed: 4.,
            ..Default::default()
        }
    }
    #[test]
    fn tiny_contacts_stay_silent_and_impulse_selects_authored_size() {
        let b = bank();
        assert!(b.cue(&input(1.), 0).is_none());
        assert_eq!(b.cue(&input(600.), 0).unwrap().size, ImpactSize::Small);
        assert_eq!(b.cue(&input(2500.), 0).unwrap().size, ImpactSize::Medium);
        assert_eq!(b.cue(&input(5000.), 0).unwrap().size, ImpactSize::Heavy);
    }
    #[test]
    fn prop_pipeline_never_falls_back_to_vehicle_collision_or_reverses_materials() {
        let mut b = bank();
        let mut i = input(2500.);
        i.prop_resource = Some(42);
        assert!(b.cue(&i, 0).is_none(), "unmapped prop must be culled");
        b.prop_materials.insert(42, 16);
        assert!(b.cue(&i, 0).is_none(), "regular bins cannot serve props");
        b.bins[0].prop = true;
        assert_eq!(b.cue(&i, 0).unwrap().size, ImpactSize::Medium);
        b.bins[0].material_a = 2;
        b.bins[0].material_b = 16;
        assert!(
            b.cue(&i, 0).is_none(),
            "E_PROP requires forward material order"
        );
    }
    #[test]
    fn authored_zero_width_normalization_matches_console_selects() {
        assert_eq!(normalized_bin_impulse(1., 1., 1.), 1.);
        assert_eq!(normalized_bin_impulse(2., 1., 1.), 1.);
        assert_eq!(normalized_bin_impulse(0., 1., 1.), 0.);
        assert_eq!(normalized_bin_impulse(0.5, 0., 1.), 0.5);
    }
    #[test]
    fn installed_prop_collision_materials_and_bins_are_authored() {
        let root = std::env::var_os("BP_TEST_INSTALL")
            .map(std::path::PathBuf::from)
            .unwrap_or_else(|| "D:/Games/Burnout Paradise".into());
        let file = root.join("SOUND/BURNOUTGLOBALDATA.BIN");
        if !file.exists() {
            return;
        }
        let data = catalog::resources(&file, &[28]).unwrap().remove(0);
        let (b, m) = bins(&data.data).unwrap();
        assert!(!m.is_empty());
        assert!(b.iter().any(|b| b.prop));
        assert!(b.iter().any(|b| !b.prop));
        assert!(b
            .iter()
            .filter(|b| b.prop)
            .any(|b| b.ids.iter().any(|ids| !ids.is_empty())));
        // Seven retail prop bins explicitly author no samples at any size;
        // three also carry a zero A mask. SelectCollisionBin skips these rather
        // than inventing a vehicle-impact fallback (source 0x826AA38C..0x826AA4F0).
        assert_eq!(
            b.iter()
                .filter(|b| b.prop && b.ids.iter().all(Vec::is_empty))
                .count(),
            7
        );
        assert_eq!(b.iter().filter(|b| b.prop && b.material_a == 0).count(), 3);
        let install = assets::Install::open(&root).unwrap();
        let props = bp_world::props::PropCatalog::load(&install).unwrap();
        let mapped = props
            .types
            .values()
            .filter(|t| m.contains_key(&t.resource))
            .count();
        assert!(
            mapped > 0,
            "physics resource IDs must join authored audio mappings"
        );
        let pole = props
            .types
            .get(&53)
            .expect("installed authored pole type 53");
        assert!(
            m.contains_key(&pole.resource),
            "pole uses its real authored sound material"
        );
        let resource = catalog::resources(
            &root.join("SOUND/SPLICER/COLLISIONSPLICEBANK.BUNDLE"),
            &[0xa025],
        )
        .unwrap()
        .remove(0);
        let body = catalog::body(&resource.data).unwrap();
        let count = u32_at(body, 8).unwrap() as usize;
        let ids = (0..count)
            .map(|i| half(body, 12 + i * 24 + 4).unwrap())
            .collect::<std::collections::HashSet<_>>();
        for bin in b.iter().filter(|b| b.prop) {
            for id in bin.ids.iter().flatten() {
                assert!(
                    ids.contains(id),
                    "prop splice {id} must exist in prepared shared collision bank"
                );
            }
        }
        let pcm = Pcm {
            rate: 48000,
            channels: 1,
            samples: Arc::new(vec![0.; 16]),
        };
        let splices = ids
            .into_iter()
            .map(|id| {
                (
                    id,
                    Splice {
                        volume: 1.,
                        layers: vec![Layer {
                            pcm: pcm.clone(),
                            volume: 1.,
                            pitch: 1.,
                            offset: 0.,
                            duration: 0.,
                            fade_in: 0.,
                            fade_out: 0.,
                        }],
                    },
                )
            })
            .collect();
        let bank = CollisionBank {
            bins: b.clone(),
            prop_materials: m.clone(),
            splices,
        };
        assert!(
            [100., 600., 2500., 20000., 100000.]
                .iter()
                .any(|&impulse| bank
                    .cue(
                        &CollisionInput {
                            prop_resource: Some(pole.resource),
                            material_a: 0,
                            material_b: 2,
                            ..input(impulse)
                        },
                        0
                    )
                    .is_some()),
            "real pole contact selects authored prop splice"
        );
        println!(
            "retail prop audio: {} mapped physics types, {} prop bins, {} resource mappings",
            mapped,
            b.iter().filter(|b| b.prop).count(),
            m.len()
        );
        tracing::info!(
            regular = b.iter().filter(|b| !b.prop).count(),
            props = b.iter().filter(|b| b.prop).count(),
            mappings = m.len(),
            "verified retail prop sound routing"
        );
    }
    #[test]
    fn resting_wall_contact_does_not_repeat() {
        let mut c = CollisionController::new(bank());
        assert!(c.update(&input(2500.), 0.016).is_some());
        for _ in 0..120 {
            assert!(c.update(&input(2500.), 0.016).is_none());
        }
        let zero = CollisionInput::default();
        for _ in 0..40 {
            c.update(&zero, 0.016);
        }
        assert!(c.update(&input(2500.), 0.016).is_some());
    }
    #[test]
    fn separate_contact_and_reset_rearm() {
        let mut c = CollisionController::new(bank());
        assert!(c.update(&input(2500.), 0.016).is_some());
        let other = CollisionInput {
            contact_id: 1,
            ..input(2500.)
        };
        assert!(c.update(&other, 0.016).is_some());
        c.reset();
        assert!(c.update(&input(2500.), 0.016).is_some());
    }
    #[test]
    fn malformed_and_nonfinite_physics_are_silent() {
        let b = bank();
        assert!(b.cue(&input(f32::NAN), 0).is_none());
        assert!(b
            .cue(
                &CollisionInput {
                    physics_dt: 0.,
                    ..input(10.)
                },
                0
            )
            .is_none());
    }
    #[test]
    fn source_shares_samples_and_stops() {
        let cue = bank().cue(&input(600.), 0).unwrap();
        let mut source = cue.source();
        assert_eq!(source.next(), Some(0.2));
        assert_eq!(source.count(), 959);
    }
    #[test]
    fn tiny_contact_does_not_debounce_the_following_real_hit() {
        let mut c = CollisionController::new(bank());
        assert!(c.update(&input(1.), 0.016).is_none());
        assert!(c.update(&input(2500.), 0.016).is_some());
    }
    #[test]
    fn authored_size_without_samples_advances_to_next_bin() {
        let mut b = bank();
        let mut empty = b.bins[0].clone();
        empty.ids[0].clear();
        b.bins.insert(0, empty);
        assert_eq!(b.cue(&input(600.), 0).unwrap().size, ImpactSize::Small);
    }
    #[test]
    fn raised_cosine_attack_and_decay_use_authored_times() {
        let pcm = Pcm {
            rate: 48000,
            channels: 1,
            samples: Arc::new(vec![1.; 48000]),
        };
        let mut s = CollisionSource::new(vec![Layer {
            pcm,
            volume: 1.,
            pitch: 1.,
            offset: 0.,
            duration: 1.,
            fade_in: 0.1,
            fade_out: 0.5,
        }]);
        assert_eq!(s.next(), Some(0.));
        s.at = 4800;
        assert!(s.next().unwrap() > 0.);
        s.at = 95998;
        assert!(s.next().unwrap() < 0.00001);
    }
}
