//! ICE camera takes: the game's authored camera animations (crash replays, takedowns, shakes).
//!
//! The retail install keeps them in `CAMERAS.BUNDLE`: one resource of type 0x41 holding every take
//! and one attribute vault (type 0x1C) that names them. A take is a header, per-channel key and
//! interval tables and 48 bit-packed element arrays (eye, look, lens, shake quaternions, spaces ...).
//! Layout and element tables follow the behaviour of the original's ICE runtime (take data,
//! element descriptions); confidence STRONG for the layout (the 565 takes of the retail bundle all
//! parse with in-range counts), LIKELY for value scaling where noted.

pub mod eval;
pub use eval::Sample;

use attrib_sys::Vault;
use std::collections::HashMap;

#[derive(Debug, thiserror::Error)]
pub enum IceError {
    #[error("take table truncated at {0:#x}")]
    Truncated(usize),
    #[error("take {guid} is inconsistent: {why}")]
    Take { guid: i32, why: &'static str },
}

pub const NUM_CHANNELS: usize = 12;
pub const NUM_ELEMENTS: usize = 48;
/// Elements below this index hold one value per key, the rest one per interval.
pub const FIRST_INTERVAL_ELEMENT: usize = 28;
/// Header bytes before the variable data of a take.
const TAKE_HEADER: usize = 100;
pub const ICE_FPS: f32 = 30.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    Int,
    Uint,
    Hash,
    Fixed,
    Float,
}

/// Element indices used by the rest of the code.
pub mod el {
    pub const EYE_X: usize = 0;
    pub const EYE_Y: usize = 1;
    pub const EYE_Z: usize = 2;
    pub const LOOK_X: usize = 3;
    pub const LOOK_Y: usize = 4;
    pub const LOOK_Z: usize = 5;
    pub const DUTCH: usize = 6;
    pub const TANGENT_EYE: usize = 7;
    pub const TANGENT_LOOK: usize = 8;
    pub const LENS_LENGTH: usize = 9;
    pub const CAMERA_BLEND_AMOUNT: usize = 10;
    pub const CAMERA_LAG_AMOUNT: usize = 11;
    pub const NEAR_FOCUS: usize = 12;
    pub const FAR_FOCUS: usize = 13;
    pub const BLUR_FALLOFF: usize = 14;
    pub const BLUR_INTENSITY: usize = 15;
    pub const TANGENT_RAWFOCUS: usize = 16;
    pub const SHAKE_AMPLITUDE: usize = 17;
    pub const SHAKE_FREQUENCY: usize = 18;
    pub const TIME_SCALE: usize = 19;
    pub const LETTERBOX: usize = 20;
    pub const FADE: usize = 21;
    pub const SHAKE_QUAT_X: usize = 22;
    pub const SHAKE_QUAT_Y: usize = 23;
    pub const SHAKE_QUAT_Z: usize = 24;
    pub const SHAKE_POS_X: usize = 25;
    pub const SHAKE_POS_Y: usize = 26;
    pub const SHAKE_POS_Z: usize = 27;
    pub const CUBIC_EYE: usize = 28;
    pub const CUBIC_LOOK: usize = 29;
    pub const SPACE_EYE: usize = 30;
    pub const SPACE_LOOK: usize = 31;
    pub const AVATAR_EYE: usize = 32;
    pub const AVATAR_LOOK: usize = 33;
    pub const CONSTRAIN_TO_CARS: usize = 34;
    pub const CONSTRAIN_TO_WORLD: usize = 35;
    pub const BLEND_CURVE: usize = 36;
    pub const INTERPOLATE_TYPE: usize = 37;
    pub const CUBIC_RAWFOCUS: usize = 38;
    pub const RAWFOCUS_OVERRIDE: usize = 39;
    pub const SHAKE_TYPE: usize = 40;
    pub const EVENT_TAG: usize = 41;
    pub const OVERLAY: usize = 42;
    pub const FADE_TO_COLOR: usize = 43;
    pub const POSTFX_HOOK: usize = 44;
    pub const TAKE_START: usize = 45;
    pub const TAKE_NUMBER: usize = 46;
    pub const CONTAINS_SUBTAKE: usize = 47;
}

/// (channel, kind, bits, default, min, max) of each of the 48 elements.
#[derive(Debug, Clone, Copy)]
pub struct Desc {
    pub channel: usize,
    pub kind: Kind,
    pub bits: u32,
    pub default: f32,
    pub min: f32,
    pub max: f32,
}

const fn d(channel: usize, kind: Kind, bits: u32, default: f32, min: f32, max: f32) -> Desc {
    Desc { channel, kind, bits, default, min, max }
}

pub const DESCS: [Desc; NUM_ELEMENTS] = [
    d(0, Kind::Float, 32, 0.0, -100000.0, 100000.0),  // EYE_X
    d(0, Kind::Float, 32, 5.0, -100000.0, 100000.0),  // EYE_Y
    d(0, Kind::Float, 32, -8.0, -100000.0, 100000.0), // EYE_Z
    d(0, Kind::Float, 32, 0.0, -100000.0, 100000.0),  // LOOK_X
    d(0, Kind::Float, 32, 0.0, -100000.0, 100000.0),  // LOOK_Y
    d(0, Kind::Float, 32, 0.0, -100000.0, 100000.0),  // LOOK_Z
    d(0, Kind::Fixed, 10, 0.0, -0.25, 0.25),          // DUTCH
    d(0, Kind::Fixed, 6, 1.0, 0.0, 8.0),              // TANGENT_EYE
    d(0, Kind::Fixed, 6, 1.0, 0.0, 8.0),              // TANGENT_LOOK
    d(0, Kind::Fixed, 9, 24.0, 5.0, 500.0),           // LENS_LENGTH
    d(1, Kind::Uint, 7, 0.0, 0.0, 100.0),             // CAMERA_BLEND_AMOUNT
    d(1, Kind::Uint, 7, 0.0, 0.0, 100.0),             // CAMERA_LAG_AMOUNT
    d(2, Kind::Fixed, 16, 0.0, 0.0, 10000.0),         // NEAR_FOCUS
    d(2, Kind::Fixed, 16, 0.0, 0.0, 10000.0),         // FAR_FOCUS
    d(2, Kind::Fixed, 7, 0.0, 0.0, 1.0),              // BLUR_FALLOFF
    d(2, Kind::Fixed, 7, 0.0, 0.0, 1.0),              // BLUR_INTENSITY
    d(2, Kind::Fixed, 6, 1.0, 0.0, 8.0),              // TANGENT_RAWFOCUS
    d(3, Kind::Fixed, 7, 0.0, 0.0, 1.0),              // SHAKE_AMPLITUDE
    d(3, Kind::Fixed, 7, 0.0, 0.0, 1.0),              // SHAKE_FREQUENCY
    d(4, Kind::Uint, 7, 100.0, 0.0, 100.0),           // TIME_SCALE
    d(7, Kind::Uint, 7, 0.0, 0.0, 100.0),             // LETTERBOX
    d(8, Kind::Uint, 7, 0.0, 0.0, 100.0),             // FADE
    d(11, Kind::Fixed, 16, 0.0, -1.0, 1.0),           // SHAKE_QUAT_X
    d(11, Kind::Fixed, 16, 0.0, -1.0, 1.0),           // SHAKE_QUAT_Y
    d(11, Kind::Fixed, 16, 0.0, -1.0, 1.0),           // SHAKE_QUAT_Z
    d(11, Kind::Fixed, 16, 0.0, -1.0, 1.0),           // SHAKE_POS_X
    d(11, Kind::Fixed, 16, 0.0, -1.0, 1.0),           // SHAKE_POS_Y
    d(11, Kind::Fixed, 16, 0.0, -1.0, 1.0),           // SHAKE_POS_Z
    d(0, Kind::Uint, 1, 1.0, 0.0, 1.0),               // CUBIC_EYE
    d(0, Kind::Uint, 1, 1.0, 0.0, 1.0),               // CUBIC_LOOK
    d(0, Kind::Uint, 4, 0.0, 0.0, 14.0),              // SPACE_EYE
    d(0, Kind::Uint, 4, 0.0, 0.0, 14.0),              // SPACE_LOOK
    d(0, Kind::Uint, 5, 0.0, 0.0, 31.0),              // AVATAR_EYE
    d(0, Kind::Uint, 5, 0.0, 0.0, 31.0),              // AVATAR_LOOK
    d(0, Kind::Uint, 1, 0.0, 0.0, 1.0),               // CONSTRAIN_TO_CARS
    d(0, Kind::Uint, 1, 0.0, 0.0, 1.0),               // CONSTRAIN_TO_WORLD
    d(1, Kind::Uint, 3, 0.0, 0.0, 4.0),               // BLEND_CURVE
    d(1, Kind::Uint, 2, 0.0, 0.0, 2.0),               // INTERPOLATE_TYPE
    d(2, Kind::Uint, 1, 1.0, 0.0, 1.0),               // CUBIC_RAWFOCUS
    d(2, Kind::Uint, 1, 0.0, 0.0, 1.0),               // RAWFOCUS_OVERRIDE
    d(3, Kind::Uint, 5, 0.0, 0.0, 6.0),               // SHAKE_TYPE
    d(5, Kind::Hash, 32, 0.0, 0.0, 0.0),              // EVENT_TAG
    d(6, Kind::Uint, 4, 0.0, 0.0, 15.0),              // OVERLAY
    d(8, Kind::Uint, 3, 0.0, 0.0, 5.0),               // FADE_TO_COLOR
    d(9, Kind::Uint, 32, 0.0, 0.0, 0.0),              // POSTFX_HOOK
    d(10, Kind::Fixed, 16, 0.0, 0.0, 1.0),            // TAKE_START
    d(10, Kind::Uint, 32, 0.0, 0.0, 0.0),             // TAKE_NUMBER
    d(10, Kind::Uint, 1, 0.0, 0.0, 1.0),              // CONTAINS_SUBTAKE
];

impl Desc {
    /// Slot counts and spans below / above the default for fixed-point elements.
    fn quant(&self) -> (f32, f32, f32, f32) {
        let max_value = ((1u64 << self.bits) - 1) as f32;
        let range_lo = self.default - self.min;
        let range_hi = self.max - self.default;
        let slots_hi = ((range_hi * max_value) / (self.max - self.min) + 0.5).floor();
        let slots_lo = max_value - slots_hi;
        (slots_lo, range_lo, slots_hi, range_hi)
    }

    fn decode_fixed(&self, raw: u32) -> f32 {
        let (slots_lo, range_lo, slots_hi, range_hi) = self.quant();
        let off = raw as f32 - slots_lo;
        let v = if off >= 0.0 { range_hi * off / slots_hi } else { range_lo * off / slots_lo };
        v + self.default
    }
}

/// Read `bits` bits at element `index` of a big-endian-bit-order packed array.
fn raw_bits(data: &[u8], bits: u32, index: usize) -> Option<u32> {
    let start = bits as usize * index;
    let end = start + bits as usize;
    let mut acc: u64 = 0;
    for bit in start..end {
        let byte = *data.get(bit >> 3)?;
        acc = (acc << 1) | ((byte >> (7 - (bit & 7))) & 1) as u64;
    }
    Some(acc as u32)
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Value {
    Float(f32),
    Int(i32),
}

impl Value {
    pub fn f32(self) -> f32 {
        match self {
            Value::Float(f) => f,
            Value::Int(i) => i as f32,
        }
    }
    pub fn i32(self) -> i32 {
        match self {
            Value::Float(f) => f as i32,
            Value::Int(i) => i,
        }
    }
}

#[derive(Debug, Clone)]
pub struct Take {
    pub guid: i32,
    pub name: String,
    /// Seconds.
    pub length: f32,
    /// Per channel: (intervals, keys).
    pub counts: [(u16, u16); NUM_CHANNELS],
    bytes: Vec<u8>,
    key_index_at: [usize; NUM_CHANNELS],
    param_at: [usize; NUM_CHANNELS],
    element_at: [usize; NUM_ELEMENTS],
}

fn u16_at(b: &[u8], at: usize) -> Option<u16> {
    Some(u16::from_le_bytes(b.get(at..at + 2)?.try_into().ok()?))
}
fn u32_at(b: &[u8], at: usize) -> Option<u32> {
    Some(u32::from_le_bytes(b.get(at..at + 4)?.try_into().ok()?))
}

impl Take {
    /// Parse the take starting at `data[0]` (the slice may extend past it).
    pub fn parse(data: &[u8]) -> Result<Take, IceError> {
        let guid = u32_at(data, 8).ok_or(IceError::Truncated(8))? as i32;
        let name_bytes = data.get(12..44).ok_or(IceError::Truncated(44))?;
        let name = String::from_utf8_lossy(name_bytes.split(|&b| b == 0).next().unwrap_or(&[])).into_owned();
        let length = f32::from_bits(u32_at(data, 0x2c).ok_or(IceError::Truncated(0x2c))?);
        let mut counts = [(0u16, 0u16); NUM_CHANNELS];
        for (i, c) in counts.iter_mut().enumerate() {
            *c = (u16_at(data, 0x34 + 4 * i).ok_or(IceError::Truncated(0x34))?, u16_at(data, 0x36 + 4 * i).ok_or(IceError::Truncated(0x36))?);
            if c.0 > 10_000 || c.1 > 10_000 {
                return Err(IceError::Take { guid, why: "implausible key count" });
            }
        }
        let total_idx: usize = counts.iter().map(|c| (c.0 as usize).saturating_sub(2)).sum();
        let total_par: usize = counts.iter().map(|c| (c.0 as usize).saturating_sub(1)).sum();
        let param_base = (TAKE_HEADER + 2 * total_idx + 1) & !1;
        let value_base = (param_base + 2 * total_par + 3) & !3;
        let mut key_index_at = [0; NUM_CHANNELS];
        let mut param_at = [0; NUM_CHANNELS];
        let (mut ic, mut pc) = (TAKE_HEADER, param_base);
        for (ch, c) in counts.iter().enumerate() {
            key_index_at[ch] = ic;
            param_at[ch] = pc;
            ic += 2 * (c.0 as usize).saturating_sub(2);
            pc += 2 * (c.0 as usize).saturating_sub(1);
        }
        let mut element_at = [0; NUM_ELEMENTS];
        let mut vc = value_base;
        for (e, desc) in DESCS.iter().enumerate() {
            element_at[e] = vc;
            let count = if e >= FIRST_INTERVAL_ELEMENT { counts[desc.channel].0 } else { counts[desc.channel].1 } as usize;
            vc += ((desc.bits as usize * count + 31) >> 3) & !3;
        }
        let bytes = data.get(..vc).ok_or(IceError::Truncated(vc))?.to_vec();
        Ok(Take { guid, name, length, counts, bytes, key_index_at, param_at, element_at })
    }

    pub fn num_keys(&self, channel: usize) -> usize {
        self.counts[channel].1 as usize
    }
    pub fn num_intervals(&self, channel: usize) -> usize {
        self.counts[channel].0 as usize
    }

    /// Value of `element` at key (or interval, for interval elements) `index`.
    pub fn value(&self, element: usize, index: usize) -> Option<Value> {
        let desc = DESCS.get(element)?;
        let count = if element >= FIRST_INTERVAL_ELEMENT { self.num_intervals(desc.channel) } else { self.num_keys(desc.channel) };
        if index >= count {
            return None;
        }
        let data = self.bytes.get(self.element_at[element]..)?;
        Some(match desc.kind {
            Kind::Float => Value::Float(f32::from_bits(u32_at(data, 4 * index)?)),
            Kind::Fixed => Value::Float(desc.decode_fixed(raw_bits(data, desc.bits, index)?)),
            Kind::Uint | Kind::Hash => Value::Int(raw_bits(data, desc.bits, index)? as i32),
            Kind::Int => {
                let raw = raw_bits(data, desc.bits, index)? as i32;
                let shift = 32 - desc.bits;
                Value::Int((raw << shift) >> shift)
            }
        })
    }

    pub fn float(&self, element: usize, index: usize) -> f32 {
        self.value(element, index).map_or(DESCS[element].default, Value::f32)
    }

    pub fn int(&self, element: usize, index: usize) -> i32 {
        self.value(element, index).map_or(DESCS[element].default as i32, Value::i32)
    }

    /// Key index table of a channel: the first key of each interval but the first and last.
    pub fn key_indices(&self, channel: usize) -> Vec<u16> {
        let n = self.num_intervals(channel).saturating_sub(2);
        (0..n).filter_map(|i| u16_at(&self.bytes, self.key_index_at[channel] + 2 * i)).collect()
    }

    /// Start parameter (0..1) of each interval boundary: `intervals - 1` values.
    pub fn parameters(&self, channel: usize) -> Vec<f32> {
        let n = self.num_intervals(channel).saturating_sub(1);
        (0..n).filter_map(|i| u16_at(&self.bytes, self.param_at[channel] + 2 * i)).map(|p| p as f32 / 65535.0).collect()
    }

    /// The first key of interval `interval` of a channel.
    pub fn interval_key(&self, channel: usize, interval: usize) -> usize {
        if interval == 0 {
            return 0;
        }
        let intervals = self.num_intervals(channel);
        if interval + 1 < intervals {
            self.key_indices(channel).get(interval - 1).copied().unwrap_or(0) as usize
        } else {
            self.num_keys(channel).saturating_sub(2)
        }
    }
}

// ---------------------------------------------------------------------------- take table

/// Every take of the 0x41 resource, by guid.
#[derive(Debug, Default)]
pub struct TakeTable {
    takes: Vec<Take>,
    by_guid: HashMap<i32, usize>,
}

impl TakeTable {
    /// `blob`: the resource's main block: `{count, size, 16}`, then 16-byte entries
    /// `{hash, 0, offset | 0x80000000, ...}` pointing at the takes.
    pub fn parse(blob: &[u8]) -> Result<Self, IceError> {
        let n = u32_at(blob, 0).ok_or(IceError::Truncated(0))? as usize;
        let mut t = TakeTable::default();
        for i in 0..n {
            let off = u32_at(blob, 16 + 16 * i + 8).ok_or(IceError::Truncated(16 + 16 * i))? as usize & 0x7fff_ffff;
            let take = Take::parse(blob.get(off..).ok_or(IceError::Truncated(off))?)?;
            t.by_guid.insert(take.guid, t.takes.len());
            t.takes.push(take);
        }
        Ok(t)
    }

    pub fn get(&self, guid: i32) -> Option<&Take> {
        self.by_guid.get(&guid).map(|&i| &self.takes[i])
    }

    pub fn len(&self) -> usize {
        self.takes.len()
    }

    pub fn is_empty(&self) -> bool {
        self.takes.is_empty()
    }

    pub fn iter(&self) -> impl Iterator<Item = &Take> {
        self.takes.iter()
    }
}

// ---------------------------------------------------------------------------- attribute side

pub const CLASS_ICEANIM: u64 = 0x4644_E379_A997_C1EE;
pub const CLASS_SHOTGROUP: u64 = 0x38ED_2D37_3887_CBC7;
pub const CLASS_PROCEDURAL_SHOT: u64 = 0x9B2E_3C86_E027_37B0;
const SHOTLIST_ATTRIBUTE: u64 = 0x7533_C0E2_1524_6B49;

/// A reference from a shot group to an `iceanim` or `proceduralshot` collection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ShotRef {
    pub class: u64,
    pub key: u64,
}

const M64: u64 = u64::MAX;

fn mix(mut a: u64, mut b: u64, mut c: u64) -> (u64, u64, u64) {
    a = a.wrapping_sub(b).wrapping_sub(c) ^ (c >> 43);
    b = b.wrapping_sub(c).wrapping_sub(a) ^ (a << 9);
    c = c.wrapping_sub(a).wrapping_sub(b) ^ (b >> 8);
    a = a.wrapping_sub(b).wrapping_sub(c) ^ (c >> 38);
    b = b.wrapping_sub(c).wrapping_sub(a) ^ (a << 23);
    c = c.wrapping_sub(a).wrapping_sub(b) ^ (b >> 5);
    a = a.wrapping_sub(b).wrapping_sub(c) ^ (c >> 35);
    b = b.wrapping_sub(c).wrapping_sub(a) ^ (a << 49);
    c = c.wrapping_sub(a).wrapping_sub(b) ^ (b >> 11);
    a = a.wrapping_sub(b).wrapping_sub(c) ^ (c >> 12);
    b = b.wrapping_sub(c).wrapping_sub(a) ^ (a << 18);
    c = c.wrapping_sub(a).wrapping_sub(b) ^ (b >> 22);
    (a & M64, b & M64, c & M64)
}

/// The 64-bit key of an attribute / collection name (Bob Jenkins' lookup8, the game's seed).
pub fn hash_key(name: &str) -> u64 {
    let k = name.as_bytes();
    let length = k.len();
    let mut a: u64 = 0xABCD_EF00_1122_3344;
    let mut b = a;
    let mut c: u64 = 0x9e37_79b9_7f4a_7c13;
    let mut p = 0;
    let mut ln = length;
    while ln >= 24 {
        a = a.wrapping_add(u64::from_le_bytes(k[p..p + 8].try_into().unwrap()));
        b = b.wrapping_add(u64::from_le_bytes(k[p + 8..p + 16].try_into().unwrap()));
        c = c.wrapping_add(u64::from_le_bytes(k[p + 16..p + 24].try_into().unwrap()));
        (a, b, c) = mix(a, b, c);
        p += 24;
        ln -= 24;
    }
    c = c.wrapping_add(length as u64);
    let t = &k[p..];
    for i in (16..ln).rev() {
        c = c.wrapping_add((t[i] as u64) << (8 * (i - 15)));
    }
    for i in (8..ln.min(16)).rev() {
        b = b.wrapping_add((t[i] as u64) << (8 * (i - 8)));
    }
    for i in (0..ln.min(8)).rev() {
        a = a.wrapping_add((t[i] as u64) << (8 * i));
    }
    (_, _, c) = mix(a, b, c);
    c
}

/// The shots listed by the shot group collection `key`, in order.
pub fn shot_group(vault: &Vault, key: u64) -> Option<Vec<ShotRef>> {
    let c = vault.find(key).filter(|c| c.class == CLASS_SHOTGROUP)?;
    let e = c.entries.iter().find(|e| e.key == SHOTLIST_ATTRIBUTE)?;
    let at = e.bin? as usize;
    let head = vault.bin(at, 8)?;
    let count = u16::from_le_bytes([head[2], head[3]]) as usize;
    let size = u32::from_le_bytes(head[4..8].try_into().ok()?) as usize;
    if size < 16 {
        return None;
    }
    let mut out = Vec::with_capacity(count);
    for i in 0..count {
        let r = vault.bin(at + 8 + i * size, 16)?;
        out.push(ShotRef { class: u64::from_le_bytes(r[0..8].try_into().ok()?), key: u64::from_le_bytes(r[8..16].try_into().ok()?) });
    }
    Some(out)
}

/// The take guid an `iceanim` collection points at.
pub fn iceanim_guid(vault: &Vault, key: u64) -> Option<i32> {
    let c = vault.find(key).filter(|c| c.class == CLASS_ICEANIM)?;
    let d = vault.layout(c, 16)?;
    Some(i32::from_le_bytes(d[12..16].try_into().ok()?))
}

/// Everything the camera needs from `CAMERAS.BUNDLE`.
pub struct CameraData {
    pub takes: TakeTable,
    vault_bytes: Vec<u8>,
}

impl CameraData {
    pub fn new(take_blob: &[u8], vault_main: Vec<u8>) -> Result<Self, IceError> {
        Ok(CameraData { takes: TakeTable::parse(take_blob)?, vault_bytes: vault_main })
    }

    pub fn vault(&self) -> Option<Vault<'_>> {
        Vault::parse(&self.vault_bytes).ok()
    }

    /// Shots of the group whose collection key is the decimal string `name` (as the game names them).
    pub fn group(&self, name: &str) -> Vec<ShotRef> {
        self.vault().and_then(|v| shot_group(&v, hash_key(name))).unwrap_or_default()
    }

    /// The take an `iceanim` shot plays.
    pub fn take_of(&self, shot: ShotRef) -> Option<&Take> {
        if shot.class != CLASS_ICEANIM {
            return None;
        }
        let guid = iceanim_guid(&self.vault()?, shot.key)?;
        self.takes.get(guid)
    }

    /// Raw 16..24-byte layout of a collection of any class (procedural shots, camera defaults).
    pub fn layout_of(&self, key: u64, len: usize) -> Option<Vec<u8>> {
        let v = self.vault()?;
        let c = v.find(key)?;
        v.layout(c, len).map(|b| b.to_vec())
    }
}

/// The shake take of a shake type (1-based, as in the original: type 0 is "none").
pub fn shake_take(data: &CameraData, shake_type: u8) -> Option<&Take> {
    let shot = *data.group("428114").get(shake_type.checked_sub(1)? as usize)?;
    data.take_of(shot)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hash_matches_known_class_keys() {
        assert_eq!(hash_key("physicsvehiclehandling"), 0x9661_2139_7B50_2EED);
        assert_eq!(hash_key("iceanim"), CLASS_ICEANIM);
        assert_eq!(hash_key("shotgroup"), CLASS_SHOTGROUP);
        assert_eq!(hash_key("428114"), 0xdb14_797b_4b1a_2bb6);
    }

    #[test]
    fn bits_are_read_most_significant_first() {
        // 7-bit values: 0b1010101 0b0101010 ...
        let data = [0b1010_1010, 0b1010_1010, 0b1010_1010];
        assert_eq!(raw_bits(&data, 7, 0), Some(0b1010101));
        assert_eq!(raw_bits(&data, 7, 1), Some(0b0101010));
        assert_eq!(raw_bits(&data, 16, 0), Some(0xAAAA));
        assert_eq!(raw_bits(&data, 4, 5), Some(0b1010));
    }

    #[test]
    fn fixed_point_decodes_default_and_extremes() {
        let q = DESCS[el::SHAKE_QUAT_X];
        let (slots_lo, _, slots_hi, _) = q.quant();
        assert_eq!(slots_lo + slots_hi, 65535.0);
        assert!((q.decode_fixed(slots_lo as u32)).abs() < 1e-6, "default maps to the default value");
        assert!((q.decode_fixed(65535) - 1.0).abs() < 1e-4);
        assert!((q.decode_fixed(0) + 1.0).abs() < 1e-4);
        let lens = DESCS[el::LENS_LENGTH];
        let (lo, _, _, _) = lens.quant();
        assert!((lens.decode_fixed(lo as u32) - 24.0).abs() < 1e-4);
    }
}
