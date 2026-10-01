//! Reader for AttribSys vaults (bundle type 0x1C): per-vehicle attribute data such as
//! engine, suspension, tyre and mass tuning. Little-endian (PC) only.
//! Evidence: research/formats/attribsys.md.
//!
//! Container (LIKELY, decoded from retail vehicle vaults, 451/451 parse):
//! ```text
//! +0 u32 vlt offset (16)  +4 u32 vlt size  +8 u32 bin offset  +12 u32 bin size
//! VLT: chunks { u32 fourCC (byte-reversed ASCII), s32 total size incl. this 8-byte head, payload }
//!   Vers, DepN, StrN, DatN, ExpN, PtrN
//!   ExpN: u32 count, u32 (base), then count * 24 bytes { u64 export hash, u64 type hash, s32 size, s32 vltPos }
//!   at vltPos (VLT-relative) a collection record:
//!     u64 key, u64 class, u64 parent, u32 tableReserve, u32 keyShift, u32 numEntries,
//!     u16 numTypes, u16 typesLen, u32 layout slot, u32 pad, typesLen * u64, numEntries * 16 { u64 key, u32 value, u16 typeIndex, u8 flags, u8 pad }
//!   PtrN: 16-byte records { u32 slotVltPos, s16 kind, s16 flag, u64 binOffset }; kind 3 = pointer fixup:
//!     the slot (layout slot of a collection or an entry's value slot) points at binOffset in BIN.
//! BIN: string table then the payload arena that fixups point into.
//! ```
//! A collection's `layout` is the packed attribute data of its class. The container stores no
//! field names; per-class field layouts must come from elsewhere (see `bp_vehicle`).

use std::collections::HashMap;

#[derive(Debug, thiserror::Error)]
pub enum VaultError {
    #[error("vault truncated at {at:#x} (need {need}, have {have})")]
    Truncated { at: usize, need: usize, have: usize },
    #[error("missing chunk {0}")]
    MissingChunk(&'static str),
    #[error("bad chunk size {0}")]
    BadChunk(i32),
}

#[derive(Debug, Clone)]
pub struct Entry {
    pub key: u64,
    pub value: u32,
    pub type_index: u16,
    pub flags: u8,
    /// BIN offset of this entry's payload when its value slot is a pointer fixup.
    pub bin: Option<u32>,
}

#[derive(Debug, Clone)]
pub struct Collection {
    pub key: u64,
    pub class: u64,
    pub parent: u64,
    /// BIN offset of the collection's packed layout data.
    pub layout: Option<u32>,
    pub entries: Vec<Entry>,
}

#[derive(Debug)]
pub struct Vault<'a> {
    bin: &'a [u8],
    pub collections: Vec<Collection>,
    by_key: HashMap<u64, usize>,
}

fn rd<const N: usize>(d: &[u8], at: usize) -> Result<[u8; N], VaultError> {
    d.get(at..at + N)
        .map(|b| b.try_into().unwrap())
        .ok_or(VaultError::Truncated { at, need: N, have: d.len() })
}
fn u16_at(d: &[u8], at: usize) -> Result<u16, VaultError> {
    rd::<2>(d, at).map(u16::from_le_bytes)
}
fn u32_at(d: &[u8], at: usize) -> Result<u32, VaultError> {
    rd::<4>(d, at).map(u32::from_le_bytes)
}
fn i32_at(d: &[u8], at: usize) -> Result<i32, VaultError> {
    rd::<4>(d, at).map(i32::from_le_bytes)
}
fn u64_at(d: &[u8], at: usize) -> Result<u64, VaultError> {
    rd::<8>(d, at).map(u64::from_le_bytes)
}

impl<'a> Vault<'a> {
    pub fn parse(data: &'a [u8]) -> Result<Self, VaultError> {
        let vlt_off = u32_at(data, 0)? as usize;
        let vlt_size = u32_at(data, 4)? as usize;
        let bin_off = u32_at(data, 8)? as usize;
        let bin_size = u32_at(data, 12)? as usize;
        let vlt = data.get(vlt_off..vlt_off + vlt_size).ok_or(VaultError::Truncated { at: vlt_off, need: vlt_size, have: data.len() })?;
        let bin = data.get(bin_off..bin_off + bin_size).ok_or(VaultError::Truncated { at: bin_off, need: bin_size, have: data.len() })?;

        // Chunk stream.
        let mut chunks: HashMap<[u8; 4], &[u8]> = HashMap::new();
        let mut pos = 0;
        while pos + 8 <= vlt.len() {
            let mut cc = rd::<4>(vlt, pos)?;
            cc.reverse();
            let size = i32_at(vlt, pos + 4)?;
            if size < 8 || pos + size as usize > vlt.len() {
                return Err(VaultError::BadChunk(size));
            }
            chunks.insert(cc, &vlt[pos + 8..pos + size as usize]);
            pos += size as usize;
        }
        let expn = *chunks.get(b"ExpN").ok_or(VaultError::MissingChunk("ExpN"))?;
        let ptrn = *chunks.get(b"PtrN").ok_or(VaultError::MissingChunk("PtrN"))?;

        // Pointer fixups: slot position (VLT-relative) -> BIN offset.
        let mut fix: HashMap<u32, u32> = HashMap::new();
        for r in ptrn.chunks_exact(16) {
            let slot = u32::from_le_bytes(r[0..4].try_into().unwrap());
            let kind = i16::from_le_bytes(r[4..6].try_into().unwrap());
            let target = u64::from_le_bytes(r[8..16].try_into().unwrap());
            if kind == 3 {
                fix.insert(slot, target as u32);
            }
        }

        let count = u32_at(expn, 0)? as usize;
        let mut collections = Vec::with_capacity(count);
        let mut by_key = HashMap::new();
        for i in 0..count {
            let pos = i32_at(expn, 8 + i * 24 + 20)? as usize;
            let key = u64_at(vlt, pos)?;
            let class = u64_at(vlt, pos + 8)?;
            let parent = u64_at(vlt, pos + 16)?;
            let n_entries = u32_at(vlt, pos + 32)? as usize;
            let types_len = u16_at(vlt, pos + 38)? as usize;
            let entries_at = pos + 0x30 + 8 * types_len;
            let mut entries = Vec::with_capacity(n_entries.min(4096));
            for k in 0..n_entries {
                let e = entries_at + 16 * k;
                entries.push(Entry {
                    key: u64_at(vlt, e)?,
                    value: u32_at(vlt, e + 8)?,
                    type_index: u16_at(vlt, e + 12)?,
                    flags: rd::<1>(vlt, e + 14)?[0],
                    bin: fix.get(&((e + 8) as u32)).copied(),
                });
            }
            by_key.insert(key, collections.len());
            collections.push(Collection { key, class, parent, layout: fix.get(&((pos + 0x28) as u32)).copied(), entries });
        }
        Ok(Vault { bin, collections, by_key })
    }

    pub fn find(&self, key: u64) -> Option<&Collection> {
        self.by_key.get(&key).map(|&i| &self.collections[i])
    }

    pub fn find_class(&self, class: u64) -> Option<&Collection> {
        self.collections.iter().find(|c| c.class == class)
    }

    /// `len` bytes of the vault's data block at `at`.
    pub fn bin(&self, at: usize, len: usize) -> Option<&'a [u8]> {
        self.bin.get(at..at.checked_add(len)?)
    }

    /// `len` bytes of a collection's packed layout data.
    pub fn layout(&self, c: &Collection, len: usize) -> Option<&'a [u8]> {
        let at = c.layout? as usize;
        self.bin.get(at..at.checked_add(len)?)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn chunk(name: &[u8; 4], payload: &[u8]) -> Vec<u8> {
        let mut c: Vec<u8> = name.iter().rev().copied().collect();
        c.extend_from_slice(&((payload.len() + 8) as i32).to_le_bytes());
        c.extend_from_slice(payload);
        c
    }

    /// One collection with one 16-byte layout in BIN.
    fn synthetic() -> Vec<u8> {
        let mut rec = Vec::new();
        for v in [0x1111u64, 0x2222, 0] {
            rec.extend_from_slice(&v.to_le_bytes());
        }
        rec.extend_from_slice(&[0; 12]); // reserve, shift, numEntries = 0
        rec.extend_from_slice(&0u16.to_le_bytes());
        rec.extend_from_slice(&0u16.to_le_bytes()); // numTypes, typesLen
        rec.extend_from_slice(&[0; 8]); // layout slot + pad
        let mut vlt = chunk(b"Vers", &[0; 8]);
        let rec_pos = vlt.len() + 8; // inside the DatN chunk payload
        vlt.extend_from_slice(&chunk(b"DatN", &rec));
        let mut expn = 1u32.to_le_bytes().to_vec();
        expn.extend_from_slice(&0u32.to_le_bytes());
        expn.extend_from_slice(&0x1111u64.to_le_bytes());
        expn.extend_from_slice(&0u64.to_le_bytes());
        expn.extend_from_slice(&(rec.len() as i32).to_le_bytes());
        expn.extend_from_slice(&(rec_pos as i32).to_le_bytes());
        vlt.extend_from_slice(&chunk(b"ExpN", &expn));
        let mut ptrn = Vec::new();
        ptrn.extend_from_slice(&((rec_pos + 0x28) as u32).to_le_bytes());
        ptrn.extend_from_slice(&3i16.to_le_bytes());
        ptrn.extend_from_slice(&1i16.to_le_bytes());
        ptrn.extend_from_slice(&4u64.to_le_bytes());
        vlt.extend_from_slice(&chunk(b"PtrN", &ptrn));
        let bin: Vec<u8> = (0u8..20).collect();
        let mut d = Vec::new();
        for v in [16u32, vlt.len() as u32, 16 + vlt.len() as u32, bin.len() as u32] {
            d.extend_from_slice(&v.to_le_bytes());
        }
        d.extend_from_slice(&vlt);
        d.extend_from_slice(&bin);
        d
    }

    #[test]
    fn parses_collection_and_layout() {
        let d = synthetic();
        let v = Vault::parse(&d).unwrap();
        assert_eq!(v.collections.len(), 1);
        let c = v.find(0x1111).unwrap();
        assert_eq!(c.class, 0x2222);
        assert_eq!(v.layout(c, 4).unwrap(), &[4, 5, 6, 7]);
        assert!(v.layout(c, 100).is_none());
        assert!(v.find_class(0x2222).is_some());
    }

    #[test]
    fn rejects_garbage() {
        assert!(Vault::parse(&[0; 8]).is_err());
        let mut d = synthetic();
        d.truncate(40);
        assert!(Vault::parse(&d).is_err());
    }
}
