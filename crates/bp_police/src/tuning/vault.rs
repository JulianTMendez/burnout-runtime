//! Reader for the user's `GLOBAL/ATTRIBUTES.BIN` (EA "VPAK" vault) pursuit tables, and the DESIGN
//! fallback used when no retail file is configured.
//!
//! This is a straight port of the reference tools (no MW data is shipped; the user supplies the file):
//! - `vlt.py`: VPAK header (little-endian), VLT chunks (big-endian `DepN/StrN/DatN/ExpN/PtrN`),
//!   pointer fixups (`PtrN` type 2 = set base dep, type 3 = pointer at (base, fixup offset) ->
//!   (dep index, offset)), exports and collections.
//! - `pursuit_dump.py`: `pursuitlevels` (0x551e22b3) layouts and entries, `pursuitescalation`
//!   (0xd6d4330b) `heattable` / `supporttable`, `pursuitsupport` (0x77b93104) rows.
//! - Heat `n` reads `heattable[n-1]`; `pursuitsupport` entries inherit from its `default` row;
//!   pursuitlevels entries inherit from the collection's parent chain (own entries win).
//!
//! Name keys (the 32-bit attribute hashes) are from the MW symbol list `vlt.txt` (SRC
//! `mwai/nfsmw/symbols/vlt.txt`). The layout offsets are from `pursuitlevels.h` `_LayoutStruct`.
use std::collections::HashMap;
use std::path::Path;

use anyhow::{anyhow, bail, ensure, Context, Result};

use super::{CopCount, FormationChoice, HeatTuning, HeavySupport, PursuitTuning, TuningSource};
use crate::types::FormationKind;

// ---- class / key / type hashes ----
const CLASS_PURSUIT_LEVELS: u32 = 0x551e_22b3;
const CLASS_ESCALATION: u32 = 0xd6d4_330b;
const CLASS_SUPPORT: u32 = 0x77b9_3104;
/// `default` collection key (`vlt.txt`: `0xeec2271a - default`).
const KEY_DEFAULT: u32 = 0xeec2_271a;
/// `heattable` / `supporttable` entry keys in the pursuitescalation collections.
const KEY_HEATTABLE: u32 = 0xd4b0_cc11;
const KEY_SUPPORTTABLE: u32 = 0xf391_8f68;
const TYPE_FLOAT: u32 = 0x3c16_ec5e;
const TYPE_INT32: u32 = 0x5763_da41;
const TYPE_U8: u32 = 0x6f27_b5bc;

// ---- pursuitlevels entry keys (vlt.txt) ----
const K_BUST_SPEED: u32 = 0x769e_8d9e;
const K_NUM_PATROL_CARS: u32 = 0x24f7_a1bc;
const K_BOXIN_DURATION: u32 = 0x858b_1097;
const K_BOXIN_TIGHTNESS: u32 = 0x67a1_5750;
const K_ROLLING_BLOCK_DURATION: u32 = 0x5c9f_5f55;
const K_ROLLING_BLOCK_TIGHTNESS: u32 = 0xc146_fc03;
const K_ROADBLOCK_SPIKE_CHANCE: u32 = 0x5a31_8af6;
const K_COLLAPSE_SPEED: u32 = 0xdb66_950c;
const K_COLLAPSE_INNER_RADIUS: u32 = 0x1e0a_f662;
const K_COLLAPSE_OUTER_RADIUS: u32 = 0x9475_42f2;
const K_COLLAPSE_AGGRESSION: u32 = 0x594e_1492;
const K_MAX_COPS_COLLAPSING: u32 = 0x0c77_d463;
const K_SPEED_REACTION_TIME: u32 = 0x0f57_5b64;
const K_TIME_BETWEEN_FIRST_FOUR_SPAWN: u32 = 0x9bf0_f433;
const K_STAGGER_FORMATION_TIME: u32 = 0x7648_c884;
const K_HIDDEN_ZONE_TIME_MULTIPLIER: u32 = 0x7fce_e250;
const K_SEARCH_MODE_HELI_SPAWN_CHANCE: u32 = 0x3f11_fbfc;
const K_DESTROY_COP_BONUS_TIME: u32 = 0xbef7_8612;
const K_METER_DEAD_ZONE_BUSTED_DISTANCE: u32 = 0x8ce3_219f;
const K_METER_DEAD_ZONE_EVADE_DIST: u32 = 0xeda0_e29c;
const K_COP_FORMATIONS: u32 = 0x5c2a_7972;
/// `ScaleEscalationPerBucket` (symbols/vlt.txt: 0x80deb840).
const K_SCALE_ESCALATION_PER_BUCKET: u32 = 0x80de_b840;
// ---- pursuitsupport entry keys ----
const K_MINIMUM_SUPPORT_DELAY: u32 = 0xe4e4_bc48;
const K_HEAVY_SUPPORT_OPTIONS: u32 = 0xa73c_3512;

/// `pursuitlevels._LayoutStruct` field offsets (`pursuitlevels.h`), relative to the layout pointer.
mod layout {
    pub const COPS_ARRAY: usize = 0x00;
    pub const HELI_LOS_DISTANCE: usize = 0x50;
    pub const ROADBLOCK_HELI_CHANCE: usize = 0x54;
    pub const ROADBLOCK_PROBABILITY: usize = 0x5c;
    pub const SEARCH_MODE_ROADBLOCK_CHANCE: usize = 0x68;
    pub const HELI_FUEL_TIME: usize = 0x6c;
    /// i32.
    pub const FULL_ENGAGEMENT_COP_COUNT: usize = 0x70;
    pub const TIME_BETWEEN_HELI_ACTIVE: usize = 0x74;
    pub const TIME_PER_HEAT_LEVEL: usize = 0x78;
    pub const TIME_BETWEEN_COP_SPAWN: usize = 0x80;
    /// i32.
    pub const REP_POINTS_PER_MINUTE: usize = 0x88;
    pub const SEARCH_MODE_CITY_MPH: usize = 0x8c;
    pub const EVADETIMEOUT: usize = 0x90;
    pub const SEARCH_MODE_HWY_MPH: usize = 0x94;
    pub const FULL_ENGAGEMENT_RADIUS: usize = 0x98;
    /// i32.
    pub const NUM_COPS_TO_TRIGGER_BACKUP: usize = 0x9c;
    pub const BACKUP_CALL_TIMER: usize = 0xa0;
    pub const FRONT_LOS_DISTANCE: usize = 0xb0;
    pub const TIME_TO_HIDE_IN_ZONE: usize = 0xb4;
    pub const REAR_LOS_DISTANCE: usize = 0xb8;
    pub const SEARCH_MODE_ROADBLOCK_RADIUS: usize = 0xc0;
    /// Stride of one `CopCountRecord`.
    pub const COP_RECORD_SIZE: usize = 0x18;
}

/// Number of heat rows the runtime uses (`PursuitTuning::MAX_HEAT`).
const HEATS: usize = PursuitTuning::MAX_HEAT as usize;
/// Depth limit for the collection parent chain (real data is 1-2 deep).
const MAX_INHERITANCE_DEPTH: usize = 8;

// ---------------------------------------------------------------------------------------------
// Bounds-checked big/little-endian reads.
// ---------------------------------------------------------------------------------------------

fn bytes_at<const N: usize>(b: &[u8], at: usize) -> Result<[u8; N]> {
    let end = at
        .checked_add(N)
        .ok_or_else(|| anyhow!("offset overflow reading {N} bytes at {at:#x}"))?;
    let s = b.get(at..end).ok_or_else(|| {
        anyhow!(
            "read of {N} bytes at {at:#x} past end ({:#x} bytes)",
            b.len()
        )
    })?;
    let mut out = [0u8; N];
    out.copy_from_slice(s);
    Ok(out)
}

fn be_u16(b: &[u8], at: usize) -> Result<u16> {
    Ok(u16::from_be_bytes(bytes_at::<2>(b, at)?))
}

fn be_u32(b: &[u8], at: usize) -> Result<u32> {
    Ok(u32::from_be_bytes(bytes_at::<4>(b, at)?))
}

fn be_f32(b: &[u8], at: usize) -> Result<f32> {
    Ok(f32::from_bits(be_u32(b, at)?))
}

fn le_u32(b: &[u8], at: usize) -> Result<u32> {
    Ok(u32::from_le_bytes(bytes_at::<4>(b, at)?))
}

fn slice(b: &[u8], off: usize, len: usize) -> Result<&[u8]> {
    let end = off
        .checked_add(len)
        .ok_or_else(|| anyhow!("slice overflow at {off:#x} + {len:#x}"))?;
    b.get(off..end)
        .ok_or_else(|| anyhow!("slice {off:#x}..{end:#x} past end ({:#x} bytes)", b.len()))
}

// ---------------------------------------------------------------------------------------------
// SHA-1 (FIPS 180-4), used for the `TuningSource::Retail` fingerprint.
// ---------------------------------------------------------------------------------------------

/// Lower-case hex SHA-1 digest of `data`.
pub fn sha1_hex(data: &[u8]) -> String {
    let mut h: [u32; 5] = [
        0x6745_2301,
        0xEFCD_AB89,
        0x98BA_DCFE,
        0x1032_5476,
        0xC3D2_E1F0,
    ];
    let bit_len = (data.len() as u64).wrapping_mul(8);
    let mut msg = data.to_vec();
    msg.push(0x80);
    while msg.len() % 64 != 56 {
        msg.push(0);
    }
    msg.extend_from_slice(&bit_len.to_be_bytes());

    for block in msg.chunks_exact(64) {
        let mut w = [0u32; 80];
        for (i, word) in w.iter_mut().take(16).enumerate() {
            *word = u32::from_be_bytes([
                block[4 * i],
                block[4 * i + 1],
                block[4 * i + 2],
                block[4 * i + 3],
            ]);
        }
        for i in 16..80 {
            w[i] = (w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16]).rotate_left(1);
        }
        let [mut a, mut b, mut c, mut d, mut e] = h;
        for (i, wi) in w.iter().enumerate() {
            let (f, k) = match i {
                0..=19 => ((b & c) | (!b & d), 0x5A82_7999),
                20..=39 => (b ^ c ^ d, 0x6ED9_EBA1),
                40..=59 => ((b & c) | (b & d) | (c & d), 0x8F1B_BCDC),
                _ => (b ^ c ^ d, 0xCA62_C1D6),
            };
            let temp = a
                .rotate_left(5)
                .wrapping_add(f)
                .wrapping_add(e)
                .wrapping_add(k)
                .wrapping_add(*wi);
            e = d;
            d = c;
            c = b.rotate_left(30);
            b = a;
            a = temp;
        }
        h[0] = h[0].wrapping_add(a);
        h[1] = h[1].wrapping_add(b);
        h[2] = h[2].wrapping_add(c);
        h[3] = h[3].wrapping_add(d);
        h[4] = h[4].wrapping_add(e);
    }
    h.iter().map(|x| format!("{x:08x}")).collect()
}

// ---------------------------------------------------------------------------------------------
// VPAK / VLT parsing (vlt.py).
// ---------------------------------------------------------------------------------------------

/// A pointer fixup target: dependency index (0 = VLT, 1 = BIN) and byte offset in it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Ptr {
    dep: u16,
    off: usize,
}

/// One collection entry (`pursuit_dump.py` `ents`): the attribute type hash, the raw data word and
/// the pointer fixup on the data word, if any.
#[derive(Debug, Clone, Copy)]
struct Entry {
    ty: u32,
    data: u32,
    ptr: Option<Ptr>,
}

#[derive(Debug)]
struct Collection {
    class: u32,
    key: u32,
    parent: u32,
    layout: Option<Ptr>,
    entries: HashMap<u32, Entry>,
}

/// Split the VPAK container into its VLT and BIN dependency slices (`vlt.py` header unpack).
fn split_archive(archive: &[u8]) -> Result<(&[u8], &[u8])> {
    ensure!(
        bytes_at::<4>(archive, 0)? == *b"VPAK",
        "not a VPAK archive (bad magic)"
    );
    let bin_size = le_u32(archive, 20)? as usize;
    let vlt_size = le_u32(archive, 24)? as usize;
    let bin_off = le_u32(archive, 28)? as usize;
    let vlt_off = le_u32(archive, 32)? as usize;
    let vlt = slice(archive, vlt_off, vlt_size).context("VLT dependency")?;
    let bin = slice(archive, bin_off, bin_size).context("BIN dependency")?;
    Ok((vlt, bin))
}

/// Locate a VLT chunk by tag. Like `vlt.py`, the last chunk with a given tag wins.
fn find_chunk(vlt: &[u8], tag: &[u8; 4]) -> Result<(usize, usize)> {
    let mut found = None;
    let mut o = 0usize;
    while o < vlt.len() {
        let t = bytes_at::<4>(vlt, o)?;
        let s = be_u32(vlt, o + 4)? as usize;
        ensure!(s >= 8, "VLT chunk at {o:#x} has size {s}");
        ensure!(
            o + s <= vlt.len(),
            "VLT chunk at {o:#x} overruns the dependency"
        );
        if &t == tag {
            found = Some((o, s));
        }
        o += s;
    }
    found.ok_or_else(|| anyhow!("VLT chunk {} missing", String::from_utf8_lossy(tag)))
}

/// Parse the `PtrN` chunk into `(base dep, fixup offset) -> target` (`vlt.py` fixup loop).
fn parse_fixups(vlt: &[u8], po: usize, ps: usize) -> Result<HashMap<(u16, usize), Ptr>> {
    let mut map = HashMap::new();
    let mut base: Option<u16> = None;
    let end = po + ps;
    let mut p = po + 8;
    while p < end {
        ensure!(p + 12 <= end, "truncated PtrN record at {p:#x}");
        let fo = be_u32(vlt, p)? as usize;
        let typ = be_u16(vlt, p + 4)?;
        let idx = be_u16(vlt, p + 6)?;
        let off = be_u32(vlt, p + 8)? as usize;
        p += 12;
        match typ {
            0 => break,
            2 => base = Some(idx),
            3 => {
                if let Some(b) = base {
                    map.insert((b, fo), Ptr { dep: idx, off });
                }
            }
            _ => {}
        }
    }
    Ok(map)
}

/// Parse one collection whose export data starts at `edo` (`vlt.py` `collections`).
fn parse_collection(
    vlt: &[u8],
    fixups: &HashMap<(u16, usize), Ptr>,
    edo: usize,
) -> Result<Collection> {
    let key = be_u32(vlt, edo)?;
    let class = be_u32(vlt, edo + 4)?;
    let parent = be_u32(vlt, edo + 8)?;
    let ne = be_u32(vlt, edo + 20)? as usize;
    let nt = be_u32(vlt, edo + 24)? as usize;
    let layout = fixups.get(&(0, edo + 0x1c)).copied();

    let mut types = Vec::new();
    for i in 0..nt {
        types.push(be_u32(vlt, edo + 0x20 + 4 * i)?);
    }
    let eb0 = edo + 0x20 + 4 * nt;
    let mut entries = HashMap::new();
    for i in 0..ne {
        let a = eb0 + 12 * i;
        let k = be_u32(vlt, a)?;
        let d = be_u32(vlt, a + 4)?;
        let ti = be_u16(vlt, a + 8)? as usize;
        let ty = *types.get(ti).ok_or_else(|| {
            anyhow!("entry type index {ti} out of range in collection {key:#010x}")
        })?;
        let ptr = fixups.get(&(0, a + 4)).copied();
        entries.insert(k, Entry { ty, data: d, ptr });
    }
    Ok(Collection {
        class,
        key,
        parent,
        layout,
        entries,
    })
}

/// The parsed vault: BIN bytes, pointer fixups and the relevant collections.
struct Vault<'a> {
    bin: &'a [u8],
    fixups: HashMap<(u16, usize), Ptr>,
    /// Collections of the three pursuit classes, in export order (later entries win on lookup).
    collections: Vec<Collection>,
}

impl<'a> Vault<'a> {
    fn parse(archive: &'a [u8]) -> Result<Self> {
        let (vlt, bin) = split_archive(archive)?;
        let (po, ps) = find_chunk(vlt, b"PtrN")?;
        let fixups = parse_fixups(vlt, po, ps)?;
        let (eo, _) = find_chunk(vlt, b"ExpN")?;
        let count = be_u32(vlt, eo + 8)? as usize;
        let mut collections = Vec::new();
        for i in 0..count {
            let at = eo + 12 + i * 20;
            // Export record: (id, type, number, bank, data offset).
            let bank = be_u32(vlt, at + 12)?;
            let edo = be_u32(vlt, at + 16)? as usize;
            if bank < 0x20 {
                continue;
            }
            let class = be_u32(vlt, edo + 4)?;
            if matches!(
                class,
                CLASS_PURSUIT_LEVELS | CLASS_ESCALATION | CLASS_SUPPORT
            ) {
                collections.push(parse_collection(vlt, &fixups, edo)?);
            }
        }
        Ok(Self {
            bin,
            fixups,
            collections,
        })
    }

    /// Last collection with this class and key (`vlt.py` builds dicts, so the last one wins).
    fn collection(&self, class: u32, key: u32) -> Option<&Collection> {
        self.collections
            .iter()
            .rev()
            .find(|c| c.class == class && c.key == key)
    }

    /// Entries of every collection of `class`, flattened (later collections win), as `pursuit_dump.py`'s
    /// `esc` dictionary is built.
    fn flattened_entries(&self, class: u32) -> HashMap<u32, Entry> {
        let mut out = HashMap::new();
        for c in self.collections.iter().filter(|c| c.class == class) {
            for (k, e) in &c.entries {
                out.insert(*k, *e);
            }
        }
        out
    }

    /// `resolve()` inheritance: the parent chain's entries, overridden by the collection's own.
    fn inherited_entries(&self, class: u32, key: u32, depth: usize) -> Result<HashMap<u32, Entry>> {
        ensure!(
            depth <= MAX_INHERITANCE_DEPTH,
            "collection {key:#010x}: inheritance too deep"
        );
        let c = self
            .collection(class, key)
            .ok_or_else(|| anyhow!("collection {key:#010x} (class {class:#010x}) not found"))?;
        let mut out = if c.parent != 0 {
            self.inherited_entries(class, c.parent, depth + 1)?
        } else {
            HashMap::new()
        };
        for (k, e) in &c.entries {
            out.insert(*k, *e);
        }
        Ok(out)
    }

    /// Pointer target in BIN (pointers in the attribute data always point into BIN).
    fn bin_target(&self, p: Ptr) -> Result<usize> {
        ensure!(
            p.dep == 1,
            "pointer targets dependency {} (expected BIN)",
            p.dep
        );
        ensure!(p.off < self.bin.len(), "pointer {:#x} past BIN end", p.off);
        Ok(p.off)
    }

    /// `arr()` in `pursuit_dump.py`: an 8-byte header (u16 alloc, count, size, typePad) and the data
    /// start (8 bytes further when `typePad & 0x8000`). Returns `(count, size, data offset)`.
    fn array_header(&self, at: usize) -> Result<(usize, usize, usize)> {
        let count = be_u16(self.bin, at + 2)? as usize;
        let size = be_u16(self.bin, at + 4)? as usize;
        let type_pad = be_u16(self.bin, at + 6)?;
        let data = at + 8 + if type_pad & 0x8000 != 0 { 8 } else { 0 };
        Ok((count, size, data))
    }

    /// `cstr()`: the NUL-terminated string at a BIN offset.
    fn cstr(&self, at: usize) -> Result<String> {
        let rest = self
            .bin
            .get(at..)
            .ok_or_else(|| anyhow!("string at {at:#x} past BIN end"))?;
        let len = rest
            .iter()
            .position(|b| *b == 0)
            .ok_or_else(|| anyhow!("unterminated string at {at:#x}"))?;
        String::from_utf8(rest[..len].to_vec())
            .with_context(|| format!("string at {at:#x} is not UTF-8"))
    }

    /// `strkey()`: a `GameCore::StringKey` at `rec`. The string pointer sits at +12; without one the
    /// hash at +8 is used (rendered as hex, since no name table ships with the crate).
    fn string_key(&self, rec: usize) -> Result<String> {
        match self.fixups.get(&(1, rec + 12)) {
            Some(p) if p.dep == 1 => self.cstr(p.off),
            _ => {
                let hash = be_u32(self.bin, rec + 8)?;
                tracing::warn!(
                    hash = format_args!("{hash:#010x}"),
                    "cop class without a string pointer"
                );
                Ok(format!("0x{hash:08x}"))
            }
        }
    }

    /// The `_Array_cops` records at the layout start (`CopCountRecord`, 0x18 bytes each).
    fn cop_counts(&self, layout_at: usize) -> Result<Vec<CopCount>> {
        let (count, _size, data) = self.array_header(layout_at + layout::COPS_ARRAY)?;
        let mut cops = Vec::with_capacity(count.min(64));
        for i in 0..count {
            let rec = data + i * layout::COP_RECORD_SIZE;
            cops.push(CopCount {
                kind: self.string_key(rec)?,
                count: be_u32(self.bin, rec + 0x10)?,
                chance: be_u32(self.bin, rec + 0x14)?,
            });
        }
        Ok(cops)
    }

    fn layout_f32(&self, layout_at: usize, off: usize) -> Result<f32> {
        be_f32(self.bin, layout_at + off)
    }

    fn layout_i32(&self, layout_at: usize, off: usize) -> Result<i32> {
        Ok(be_u32(self.bin, layout_at + off)? as i32)
    }

    /// A scalar entry as f32: float (no pointer), i32 or u8 (`val()` in `pursuit_dump.py`).
    fn entry_f32(&self, e: &HashMap<u32, Entry>, key: u32, name: &str) -> Result<f32> {
        let entry = e
            .get(&key)
            .ok_or_else(|| anyhow!("attribute {name} ({key:#010x}) missing"))?;
        match entry.ty {
            TYPE_FLOAT if entry.ptr.is_none() => Ok(f32::from_bits(entry.data)),
            TYPE_INT32 => Ok(entry.data as i32 as f32),
            TYPE_U8 => Ok((entry.data >> 24) as f32),
            other => bail!("attribute {name} has unsupported scalar type {other:#010x}"),
        }
    }

    /// A scalar entry as u32 (i32 or u8 types; negative values are rejected).
    fn entry_u32(&self, e: &HashMap<u32, Entry>, key: u32, name: &str) -> Result<u32> {
        let entry = e
            .get(&key)
            .ok_or_else(|| anyhow!("attribute {name} ({key:#010x}) missing"))?;
        match entry.ty {
            TYPE_INT32 => {
                let v = entry.data as i32;
                ensure!(v >= 0, "attribute {name} is negative ({v})");
                Ok(v as u32)
            }
            TYPE_U8 => Ok(entry.data >> 24),
            other => bail!("attribute {name} has unsupported integer type {other:#010x}"),
        }
    }

    /// The array an entry points at: `(count, size, data offset)`.
    fn entry_array(
        &self,
        e: &HashMap<u32, Entry>,
        key: u32,
        name: &str,
    ) -> Result<(usize, usize, usize)> {
        let entry = e
            .get(&key)
            .ok_or_else(|| anyhow!("attribute {name} ({key:#010x}) missing"))?;
        let p = entry
            .ptr
            .ok_or_else(|| anyhow!("attribute {name} has no array pointer"))?;
        let at = self
            .bin_target(p)
            .with_context(|| format!("attribute {name}"))?;
        self.array_header(at)
    }

    /// `table()` in `pursuit_dump.py`: RefSpec records `{class u32, collection key u32, ptr}`; returns
    /// the collection keys.
    fn ref_table(&self, e: &HashMap<u32, Entry>, key: u32, name: &str) -> Result<Vec<u32>> {
        let (count, size, data) = self.entry_array(e, key, name)?;
        ensure!(size >= 8, "{name}: RefSpec stride {size} too small");
        let mut keys = Vec::with_capacity(count);
        for i in 0..count {
            keys.push(be_u32(self.bin, data + i * size + 4)?);
        }
        Ok(keys)
    }

    /// `ScaleEscalationPerBucket`: one f32 per career bin (`AIPursuit.cpp:1667-1680`).
    fn float_list(&self, e: &HashMap<u32, Entry>, key: u32, name: &str) -> Result<Vec<f32>> {
        let (count, size, data) = self.entry_array(e, key, name)?;
        ensure!(size >= 4, "{name} stride {size} too small");
        (0..count).map(|i| be_f32(self.bin, data + i * size)).collect()
    }

    /// `CopFormations`: records `{formation u32, duration f32, frequency f32}`.
    fn formations(&self, e: &HashMap<u32, Entry>) -> Result<Vec<FormationChoice>> {
        let (count, size, data) = self.entry_array(e, K_COP_FORMATIONS, "CopFormations")?;
        ensure!(size >= 12, "CopFormations stride {size} too small");
        let mut out = Vec::with_capacity(count);
        for i in 0..count {
            let at = data + i * size;
            let raw = be_u32(self.bin, at)?;
            let kind = FormationKind::from_raw(raw)
                .ok_or_else(|| anyhow!("CopFormations: unknown formation type {raw}"))?;
            out.push(FormationChoice {
                kind,
                duration: be_f32(self.bin, at + 4)?,
                frequency: be_f32(self.bin, at + 8)?,
            });
        }
        Ok(out)
    }

    /// `HeavySupportOptions`: records `{strategy u32, chance u32, duration f32, chance_big_suv u32}`.
    fn heavy_support(&self, e: &HashMap<u32, Entry>) -> Result<Vec<HeavySupport>> {
        let (count, size, data) =
            self.entry_array(e, K_HEAVY_SUPPORT_OPTIONS, "HeavySupportOptions")?;
        ensure!(size >= 16, "HeavySupportOptions stride {size} too small");
        let mut out = Vec::with_capacity(count);
        for i in 0..count {
            let at = data + i * size;
            out.push(HeavySupport {
                strategy: be_u32(self.bin, at)?,
                chance: be_u32(self.bin, at + 4)?,
                duration: be_f32(self.bin, at + 8)?,
                chance_big_suv: be_u32(self.bin, at + 12)?,
            });
        }
        Ok(out)
    }

    /// `support()` in `pursuit_dump.py`: a pursuitsupport row over its `default` row.
    fn support_entries(&self, key: u32) -> Result<HashMap<u32, Entry>> {
        let mut out = self
            .collection(CLASS_SUPPORT, KEY_DEFAULT)
            .ok_or_else(|| anyhow!("pursuitsupport default collection missing"))?
            .entries
            .clone();
        let own = self
            .collection(CLASS_SUPPORT, key)
            .ok_or_else(|| anyhow!("pursuitsupport collection {key:#010x} not found"))?;
        for (k, e) in &own.entries {
            out.insert(*k, *e);
        }
        Ok(out)
    }

    /// One heat row: `pursuitlevels` collection `level_key` (layout + inherited entries) and the
    /// pursuitsupport row `support_key`.
    fn heat_row(&self, heat: u32, level_key: u32, support_key: u32) -> Result<HeatTuning> {
        let coll = self
            .collection(CLASS_PURSUIT_LEVELS, level_key)
            .ok_or_else(|| anyhow!("heat {heat}: pursuitlevels {level_key:#010x} not found"))?;
        let layout_ptr = coll
            .layout
            .ok_or_else(|| anyhow!("heat {heat}: pursuitlevels {level_key:#010x} has no layout"))?;
        let lb = self
            .bin_target(layout_ptr)
            .with_context(|| format!("heat {heat} layout"))?;
        let e = self.inherited_entries(CLASS_PURSUIT_LEVELS, level_key, 0)?;
        let sup = self.support_entries(support_key)?;

        let row = (|| -> Result<HeatTuning> {
            let l = |off| self.layout_f32(lb, off);
            let li = |off| self.layout_i32(lb, off);
            let cops = self.cop_counts(lb)?;
            let formations = self.formations(&e)?;
            let heavy_support = self.heavy_support(&sup)?;
            Ok(HeatTuning {
                heat,
                cops,
                heli_los_distance: l(layout::HELI_LOS_DISTANCE)?,
                roadblock_heli_chance: l(layout::ROADBLOCK_HELI_CHANCE)?,
                roadblock_probability: l(layout::ROADBLOCK_PROBABILITY)?,
                search_mode_roadblock_chance: l(layout::SEARCH_MODE_ROADBLOCK_CHANCE)?,
                search_mode_roadblock_radius: l(layout::SEARCH_MODE_ROADBLOCK_RADIUS)?,
                heli_fuel_time: l(layout::HELI_FUEL_TIME)?,
                full_engagement_cop_count: li(layout::FULL_ENGAGEMENT_COP_COUNT)? as u32,
                time_between_heli_active: l(layout::TIME_BETWEEN_HELI_ACTIVE)?,
                time_per_heat_level: l(layout::TIME_PER_HEAT_LEVEL)?,
                time_between_cop_spawn: l(layout::TIME_BETWEEN_COP_SPAWN)?,
                search_mode_city_mph: l(layout::SEARCH_MODE_CITY_MPH)?,
                evade_timeout: l(layout::EVADETIMEOUT)?,
                search_mode_hwy_mph: l(layout::SEARCH_MODE_HWY_MPH)?,
                full_engagement_radius: l(layout::FULL_ENGAGEMENT_RADIUS)?,
                num_cops_to_trigger_backup: li(layout::NUM_COPS_TO_TRIGGER_BACKUP)? as u32,
                backup_call_timer: l(layout::BACKUP_CALL_TIMER)?,
                front_los_distance: l(layout::FRONT_LOS_DISTANCE)?,
                rear_los_distance: l(layout::REAR_LOS_DISTANCE)?,
                time_to_hide_in_zone: l(layout::TIME_TO_HIDE_IN_ZONE)?,
                rep_points_per_minute: li(layout::REP_POINTS_PER_MINUTE)?,
                bust_speed: self.entry_f32(&e, K_BUST_SPEED, "BustSpeed")?,
                num_patrol_cars: self.entry_u32(&e, K_NUM_PATROL_CARS, "NumPatrolCars")?,
                boxin_duration: self.entry_f32(&e, K_BOXIN_DURATION, "BoxinDuration")?,
                boxin_tightness: self.entry_f32(&e, K_BOXIN_TIGHTNESS, "BoxinTightness")?,
                rolling_block_duration: self.entry_f32(
                    &e,
                    K_ROLLING_BLOCK_DURATION,
                    "RollingBlockDuration",
                )?,
                rolling_block_tightness: self.entry_f32(
                    &e,
                    K_ROLLING_BLOCK_TIGHTNESS,
                    "RollingBlockTightness",
                )?,
                roadblock_spike_chance: self.entry_f32(
                    &e,
                    K_ROADBLOCK_SPIKE_CHANCE,
                    "roadblockspikechance",
                )?,
                collapse_speed: self.entry_f32(&e, K_COLLAPSE_SPEED, "CollapseSpeed")?,
                collapse_inner_radius: self.entry_f32(
                    &e,
                    K_COLLAPSE_INNER_RADIUS,
                    "CollapseInnerRadius",
                )?,
                collapse_outer_radius: self.entry_f32(
                    &e,
                    K_COLLAPSE_OUTER_RADIUS,
                    "CollapseOuterRadius",
                )?,
                collapse_aggression: self.entry_f32(
                    &e,
                    K_COLLAPSE_AGGRESSION,
                    "CollapseAggression",
                )?,
                max_cops_collapsing: self.entry_u32(
                    &e,
                    K_MAX_COPS_COLLAPSING,
                    "MaxCopsCollapsing",
                )?,
                scale_escalation_per_bucket: self.float_list(&e, K_SCALE_ESCALATION_PER_BUCKET, "ScaleEscalationPerBucket")?,
                speed_reaction_time: self.entry_f32(
                    &e,
                    K_SPEED_REACTION_TIME,
                    "SpeedReactionTime",
                )?,
                time_between_first_four_spawn: self.entry_f32(
                    &e,
                    K_TIME_BETWEEN_FIRST_FOUR_SPAWN,
                    "TimeBetweenFirstFourSpawn",
                )?,
                stagger_formation_time: self.entry_f32(
                    &e,
                    K_STAGGER_FORMATION_TIME,
                    "StaggerFormationTime",
                )?,
                hidden_zone_time_multiplier: self.entry_f32(
                    &e,
                    K_HIDDEN_ZONE_TIME_MULTIPLIER,
                    "HiddenZoneTimeMultiplier",
                )?,
                search_mode_heli_spawn_chance: self.entry_f32(
                    &e,
                    K_SEARCH_MODE_HELI_SPAWN_CHANCE,
                    "SearchModeHeliSpawnChance",
                )?,
                destroy_cop_bonus_time: self.entry_f32(
                    &e,
                    K_DESTROY_COP_BONUS_TIME,
                    "DestroyCopBonusTime",
                )?,
                meter_dead_zone_busted_distance: self.entry_f32(
                    &e,
                    K_METER_DEAD_ZONE_BUSTED_DISTANCE,
                    "MeterDeadZoneBustedDistance",
                )?,
                meter_dead_zone_evade_dist: self.entry_f32(
                    &e,
                    K_METER_DEAD_ZONE_EVADE_DIST,
                    "MeterDeadZoneEvadeDist",
                )?,
                formations,
                minimum_support_delay: self.entry_f32(
                    &sup,
                    K_MINIMUM_SUPPORT_DELAY,
                    "MinimumSupportDelay",
                )?,
                heavy_support,
            })
        })();
        row.with_context(|| format!("heat {heat}"))
    }
}

/// Retail numbers from the user's `ATTRIBUTES.BIN`.
impl PursuitTuning {
    /// Reads heats 1..=10 from the user's `GLOBAL/ATTRIBUTES.BIN`.
    pub fn load_attributes(path: &Path) -> Result<Self> {
        let bytes = std::fs::read(path).with_context(|| format!("reading {}", path.display()))?;
        Self::parse_attributes(&bytes).with_context(|| format!("parsing {}", path.display()))
    }

    /// Parses an in-memory `ATTRIBUTES.BIN` (VPAK). Heat `n` is `heattable[n - 1]` with its
    /// `supporttable[n - 1]` row. Returns [`TuningSource::Retail`] with the file's SHA-1.
    pub fn parse_attributes(bytes: &[u8]) -> Result<Self> {
        let vault = Vault::parse(bytes)?;
        let escalation = vault.flattened_entries(CLASS_ESCALATION);
        let heat_keys = vault.ref_table(&escalation, KEY_HEATTABLE, "heattable")?;
        let support_keys = vault.ref_table(&escalation, KEY_SUPPORTTABLE, "supporttable")?;
        ensure!(
            heat_keys.len() >= HEATS && support_keys.len() >= HEATS,
            "ATTRIBUTES.BIN has {} heat rows and {} support rows; need {HEATS} of each",
            heat_keys.len(),
            support_keys.len()
        );
        let mut heats = Vec::with_capacity(HEATS);
        for i in 0..HEATS {
            heats.push(vault.heat_row(i as u32 + 1, heat_keys[i], support_keys[i])?);
        }
        Ok(Self {
            source: TuningSource::Retail {
                sha1: sha1_hex(bytes),
            },
            heats,
        })
    }

    /// DESIGN fallback: this project's own tuning targets, NOT Most Wanted's values.
    ///
    /// Heat 1 is a basic chase (few units, no roadblocks); heat 2 is more aggressive with
    /// reinforcements; heat 3 adds coordinated interceptors and roadblocks; heat 4 adds aggressive
    /// formations and spike strips; heat 5 is the maximum ordinary escalation. Heats 6..=10 repeat
    /// heat 5 with their own heat numbers. Cop kinds are `copmidsize`, `copsport`, `copsuv` and
    /// `copsporthench`. Speeds are m/s; `*_mph` fields are mph as in MW.
    pub fn design_default() -> Self {
        let heats = (1..=HEATS as u32).map(design_row).collect();
        Self {
            source: TuningSource::Design,
            heats,
        }
    }
}

/// One DESIGN row. `tier` is 1..=5; heats above 5 use tier 5.
fn design_row(heat: u32) -> HeatTuning {
    let tier = heat.clamp(1, 5);
    let cop = |kind: &str, count: u32, chance: u32| CopCount {
        kind: kind.to_string(),
        count,
        chance,
    };
    let form = |kind: FormationKind, duration: f32, frequency: f32| FormationChoice {
        kind,
        duration,
        frequency,
    };
    let (cops, formations, roadblock_probability, roadblock_spike_chance, search_rb_chance, backup) =
        match tier {
            1 => (
                vec![cop("copmidsize", 2, 100)],
                vec![form(FormationKind::Follow, 30.0, 100.0)],
                0.0,
                0.0,
                0.0,
                (2, 120.0),
            ),
            2 => (
                vec![cop("copmidsize", 3, 100), cop("copsport", 1, 50)],
                vec![
                    form(FormationKind::Follow, 25.0, 60.0),
                    form(FormationKind::BoxIn, 20.0, 40.0),
                ],
                10.0,
                0.0,
                0.0,
                (2, 120.0),
            ),
            3 => (
                vec![
                    cop("copmidsize", 3, 100),
                    cop("copsport", 2, 100),
                    cop("copsuv", 1, 40),
                ],
                vec![
                    form(FormationKind::BoxIn, 30.0, 50.0),
                    form(FormationKind::RollingBlock, 25.0, 50.0),
                ],
                25.0,
                15.0,
                20.0,
                (2, 90.0),
            ),
            4 => (
                vec![
                    cop("copsport", 3, 100),
                    cop("copsuv", 2, 60),
                    cop("copmidsize", 2, 50),
                ],
                vec![
                    form(FormationKind::Pit, 30.0, 40.0),
                    form(FormationKind::BoxIn, 25.0, 30.0),
                    form(FormationKind::RollingBlock, 25.0, 30.0),
                ],
                40.0,
                50.0,
                35.0,
                (2, 60.0),
            ),
            _ => (
                vec![
                    cop("copsporthench", 10, 50),
                    cop("copsuv", 3, 70),
                    cop("copmidsize", 4, 100),
                ],
                vec![
                    form(FormationKind::Pit, 30.0, 35.0),
                    form(FormationKind::BoxIn, 25.0, 25.0),
                    form(FormationKind::RollingBlock, 25.0, 25.0),
                    form(FormationKind::StaggerFollow, 20.0, 15.0),
                ],
                60.0,
                80.0,
                50.0,
                (1, 45.0),
            ),
        };
    // Per-tier scalars: (full engagement cops, spawn first four, spawn, patrol cars, bust speed m/s,
    // evade timeout s, minimum support delay s, search speed city mph, search speed hwy mph).
    let (full_engagement, first_four, spawn, patrol, bust, evade, support_delay, city_mph, hwy_mph) =
        match tier {
            1 => (2, 20.0, 20.0, 1, 8.0, 20.0, 60.0, 50.0, 60.0),
            2 => (3, 15.0, 15.0, 1, 9.0, 30.0, 60.0, 55.0, 70.0),
            3 => (4, 12.0, 12.0, 2, 10.0, 45.0, 50.0, 60.0, 75.0),
            4 => (5, 10.0, 10.0, 2, 12.0, 70.0, 40.0, 65.0, 80.0),
            _ => (6, 8.0, 6.0, 3, 15.0, 120.0, 30.0, 70.0, 90.0),
        };
    let heavy_support = if tier >= 3 {
        vec![HeavySupport {
            strategy: 1,
            chance: 30,
            duration: 20.0,
            chance_big_suv: 50,
        }]
    } else {
        Vec::new()
    };
    HeatTuning {
        heat,
        cops,
        heli_los_distance: 0.0,
        roadblock_heli_chance: 0.0,
        roadblock_probability,
        search_mode_roadblock_chance: search_rb_chance,
        search_mode_roadblock_radius: 600.0,
        heli_fuel_time: 0.0,
        full_engagement_cop_count: full_engagement,
        time_between_heli_active: 0.0,
        time_per_heat_level: 20.0,
        time_between_cop_spawn: spawn,
        search_mode_city_mph: city_mph,
        evade_timeout: evade,
        search_mode_hwy_mph: hwy_mph,
        full_engagement_radius: 50.0,
        num_cops_to_trigger_backup: backup.0,
        backup_call_timer: backup.1,
        front_los_distance: 150.0,
        rear_los_distance: 150.0,
        time_to_hide_in_zone: 1.0,
        rep_points_per_minute: 100,
        bust_speed: bust,
        num_patrol_cars: patrol,
        boxin_duration: 4.0,
        boxin_tightness: 0.5,
        rolling_block_duration: 4.0,
        rolling_block_tightness: 0.5,
        roadblock_spike_chance,
        collapse_speed: 25.0,
        collapse_inner_radius: 6.0,
        collapse_outer_radius: 15.0,
        collapse_aggression: 0.4,
        max_cops_collapsing: 4,
        // DESIGN: 90 s per heat level at every career bin
        scale_escalation_per_bucket: vec![90.0; 15],
        speed_reaction_time: 1.5,
        time_between_first_four_spawn: first_four,
        stagger_formation_time: 6.0,
        hidden_zone_time_multiplier: 4.0,
        search_mode_heli_spawn_chance: 0.0,
        destroy_cop_bonus_time: 10.0,
        meter_dead_zone_busted_distance: 35.0,
        meter_dead_zone_evade_dist: 50.0,
        formations,
        minimum_support_delay: support_delay,
        heavy_support,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sha1_matches_known_vectors() {
        assert_eq!(sha1_hex(b"abc"), "a9993e364706816aba3e25717850c26c9cd0d89d");
        assert_eq!(sha1_hex(b""), "da39a3ee5e6b4b0d3255bfef95601890afd80709");
        // Multi-block input (56 bytes forces the padding into a second block).
        assert_eq!(
            sha1_hex(b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq"),
            "84983e441c3bd26ebaae4aa1f95129e5e54670f1"
        );
    }

    #[test]
    fn design_default_has_ten_rows_and_escalates() {
        let t = PursuitTuning::design_default();
        assert_eq!(t.heats.len(), HEATS);
        assert_eq!(t.source, TuningSource::Design);
        assert_eq!(t.heat(1).heat, 1);
        assert!(t.heat(1).cops.iter().all(|c| c.kind == "copmidsize"));
        assert!(t.heat(1).roadblock_probability == 0.0);
        assert!(
            t.heat(5).cops.iter().map(|c| c.count).sum::<u32>()
                > t.heat(1).cops.iter().map(|c| c.count).sum::<u32>()
        );
        assert_eq!(t.heat(10).cops, t.heat(5).cops);
        assert_eq!(t.heat(10).heat, 10);
    }

    #[test]
    fn malformed_archives_are_errors_not_panics() {
        assert!(PursuitTuning::parse_attributes(&[]).is_err());
        assert!(PursuitTuning::parse_attributes(b"VPAK").is_err());
        let mut junk = vec![0u8; 64];
        junk[..4].copy_from_slice(b"VPAK");
        junk[20..24].copy_from_slice(&1000u32.to_le_bytes());
        junk[24..28].copy_from_slice(&1000u32.to_le_bytes());
        junk[28..32].copy_from_slice(&64u32.to_le_bytes());
        junk[32..36].copy_from_slice(&64u32.to_le_bytes());
        assert!(PursuitTuning::parse_attributes(&junk).is_err());
    }
}
