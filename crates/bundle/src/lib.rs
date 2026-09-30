//! Read-only BundleV2 ("bnd2") parser.
//!
//! Layout below is LIKELY-confidence: taken from public community docs and a
//! diagnostic script in the sibling decomp workspace, NOT yet validated against
//! a retail PC Ultimate Box file. Every field must be re-checked on real data
//! before anything depends on it. See research/formats/bundlev2.md.
//!
//! Header (32-bit words, little-endian unless detected otherwise):
//!   0x00 magic "bnd2"
//!   0x04 version            (== 2)
//!   0x08 platform
//!   0x0C debug-data offset
//!   0x10 resource count
//!   0x14 resource entries offset
//!   0x18 data offsets [3]   (main / gfx-sys / gfx-local)
//!   0x24 flags  bit0 = zlib-compressed blocks
//! Entry (0x40 bytes):
//!   +0x00 u64 resource id      +0x08 u64 (unknown)
//!   +0x10 u32 uncompressed[3]  +0x1C u32 on-disk[3]   (low 28 bits size, high 4 bits log2 align)
//!   +0x28 u32 disk offset[3]   +0x34 u32 import offset
//!   +0x38 u32 type id          +0x3C u16 import count, u8 flags, u8 stream index

use flate2::read::ZlibDecoder;
use std::io::Read;

pub const MAGIC: &[u8; 4] = b"bnd2";
pub const HEADER_LEN: usize = 0x28;
pub const ENTRY_LEN: usize = 0x40;
pub const IMPORT_LEN: usize = 16;
pub const FLAG_COMPRESSED: u32 = 1;

#[derive(Debug, thiserror::Error)]
pub enum BundleError {
    #[error("not a BundleV2 file (bad magic)")]
    BadMagic,
    #[error("truncated: need {need} bytes at {at:#x}, file has {have}")]
    Truncated { at: usize, need: usize, have: usize },
    #[error("unsupported bundle version {0}")]
    BadVersion(u32),
    #[error("decompression failed for resource {id:#018x} block {block}: {msg}")]
    Decompress { id: u64, block: usize, msg: String },
    #[error("resource {id:#018x} block {block}: decompressed {got} bytes, expected {want}")]
    SizeMismatch { id: u64, block: usize, got: usize, want: usize },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Endian {
    Little,
    Big,
}

#[derive(Debug, Clone)]
pub struct Header {
    pub endian: Endian,
    pub version: u32,
    pub platform: u32,
    pub debug_offset: u32,
    pub resource_count: u32,
    pub entries_offset: u32,
    pub data_offsets: [u32; 3],
    pub flags: u32,
}

impl Header {
    pub fn compressed(&self) -> bool {
        self.flags & FLAG_COMPRESSED != 0
    }
}

/// Size word: low 28 bits size, high 4 bits log2(alignment).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SizeWord(pub u32);

impl SizeWord {
    pub fn size(self) -> usize {
        (self.0 & 0x0FFF_FFFF) as usize
    }
    pub fn alignment(self) -> usize {
        1usize << (self.0 >> 28)
    }
}

#[derive(Debug, Clone)]
pub struct ResourceEntry {
    pub id: u64,
    pub uncompressed: [SizeWord; 3],
    pub on_disk: [SizeWord; 3],
    pub disk_offset: [u32; 3],
    pub import_offset: u32,
    pub type_id: u32,
    pub import_count: u16,
    pub flags: u8,
    pub stream_index: u8,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Import {
    pub id: u64,
    /// Offset within the resource's main block where the pointer is patched.
    pub offset: u32,
}

pub struct Bundle<'a> {
    data: &'a [u8],
    pub header: Header,
    pub entries: Vec<ResourceEntry>,
}

struct Rd<'a> {
    d: &'a [u8],
    e: Endian,
}

impl Rd<'_> {
    fn bytes<const N: usize>(&self, at: usize) -> Result<[u8; N], BundleError> {
        at.checked_add(N)
            .and_then(|end| self.d.get(at..end))
            .map(|s| s.try_into().unwrap())
            .ok_or(BundleError::Truncated { at, need: N, have: self.d.len() })
    }
    fn u16(&self, at: usize) -> Result<u16, BundleError> {
        let b = self.bytes::<2>(at)?;
        Ok(match self.e {
            Endian::Little => u16::from_le_bytes(b),
            Endian::Big => u16::from_be_bytes(b),
        })
    }
    fn u32(&self, at: usize) -> Result<u32, BundleError> {
        let b = self.bytes::<4>(at)?;
        Ok(match self.e {
            Endian::Little => u32::from_le_bytes(b),
            Endian::Big => u32::from_be_bytes(b),
        })
    }
    fn u64(&self, at: usize) -> Result<u64, BundleError> {
        let b = self.bytes::<8>(at)?;
        Ok(match self.e {
            Endian::Little => u64::from_le_bytes(b),
            Endian::Big => u64::from_be_bytes(b),
        })
    }
}

impl<'a> Bundle<'a> {
    pub fn parse(data: &'a [u8]) -> Result<Self, BundleError> {
        if data.len() < 4 || &data[..4] != MAGIC {
            return Err(BundleError::BadMagic);
        }
        // Endianness is inferred from the version word rather than the
        // platform field, so it works for any platform id.
        let raw = Rd { d: data, e: Endian::Little };
        let ver_le = raw.u32(4)?;
        let endian = if ver_le == 2 {
            Endian::Little
        } else if ver_le.swap_bytes() == 2 {
            Endian::Big
        } else {
            return Err(BundleError::BadVersion(ver_le));
        };
        let r = Rd { d: data, e: endian };
        let header = Header {
            endian,
            version: r.u32(4)?,
            platform: r.u32(8)?,
            debug_offset: r.u32(0x0C)?,
            resource_count: r.u32(0x10)?,
            entries_offset: r.u32(0x14)?,
            data_offsets: [r.u32(0x18)?, r.u32(0x1C)?, r.u32(0x20)?],
            flags: r.u32(0x24)?,
        };
        let base = header.entries_offset as usize;
        // Bound the allocation by what the file could actually hold.
        let max = data.len().saturating_sub(base) / ENTRY_LEN;
        if header.resource_count as usize > max {
            return Err(BundleError::Truncated {
                at: base,
                need: header.resource_count as usize * ENTRY_LEN,
                have: data.len(),
            });
        }
        let mut entries = Vec::with_capacity(header.resource_count as usize);
        for i in 0..header.resource_count as usize {
            let b = base + i * ENTRY_LEN;
            let three = |o: usize| -> Result<[u32; 3], BundleError> {
                Ok([r.u32(b + o)?, r.u32(b + o + 4)?, r.u32(b + o + 8)?])
            };
            entries.push(ResourceEntry {
                id: r.u64(b)?,
                uncompressed: three(0x10)?.map(SizeWord),
                on_disk: three(0x1C)?.map(SizeWord),
                disk_offset: three(0x28)?,
                import_offset: r.u32(b + 0x34)?,
                type_id: r.u32(b + 0x38)?,
                import_count: r.u16(b + 0x3C)?,
                flags: r.bytes::<1>(b + 0x3E)?[0],
                stream_index: r.bytes::<1>(b + 0x3F)?[0],
            });
        }
        Ok(Bundle { data, header, entries })
    }

    /// Decompressed bytes of one of the three memory blocks of a resource.
    pub fn block(&self, e: &ResourceEntry, block: usize) -> Result<Vec<u8>, BundleError> {
        let want = e.uncompressed[block].size();
        let disk = e.on_disk[block].size();
        if want == 0 && disk == 0 {
            return Ok(Vec::new());
        }
        let start = self.header.data_offsets[block] as usize + e.disk_offset[block] as usize;
        let raw = start
            .checked_add(disk)
            .and_then(|end| self.data.get(start..end))
            .ok_or(BundleError::Truncated { at: start, need: disk, have: self.data.len() })?;
        if !self.header.compressed() {
            return Ok(raw.to_vec());
        }
        let mut out = Vec::with_capacity(want);
        ZlibDecoder::new(raw)
            .read_to_end(&mut out)
            .map_err(|er| BundleError::Decompress { id: e.id, block, msg: er.to_string() })?;
        if out.len() != want {
            return Err(BundleError::SizeMismatch { id: e.id, block, got: out.len(), want });
        }
        Ok(out)
    }

    /// Import table, stored at `import_offset` in the resource's main block.
    pub fn imports(&self, e: &ResourceEntry) -> Result<Vec<Import>, BundleError> {
        if e.import_count == 0 {
            return Ok(Vec::new());
        }
        let main = self.block(e, 0)?;
        let r = Rd { d: &main, e: self.header.endian };
        (0..e.import_count as usize)
            .map(|i| {
                let at = e.import_offset as usize + i * IMPORT_LEN;
                Ok(Import { id: r.u64(at)?, offset: r.u32(at + 8)? })
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use flate2::{write::ZlibEncoder, Compression};
    use std::io::Write;

    struct W {
        v: Vec<u8>,
        be: bool,
    }
    impl W {
        fn u16(&mut self, x: u16) {
            self.v.extend_from_slice(&if self.be { x.to_be_bytes() } else { x.to_le_bytes() });
        }
        fn u32(&mut self, x: u32) {
            self.v.extend_from_slice(&if self.be { x.to_be_bytes() } else { x.to_le_bytes() });
        }
        fn u64(&mut self, x: u64) {
            self.v.extend_from_slice(&if self.be { x.to_be_bytes() } else { x.to_le_bytes() });
        }
    }

    /// Synthetic one-resource bundle. Proves parser self-consistency only, NOT
    /// that the layout matches retail files.
    fn build(compressed: bool, be: bool) -> (Vec<u8>, Vec<u8>) {
        // main block: 0x20 pad, then one import {id 0xAABB, offset 8}
        let mut mw = W { v: vec![0u8; 0x20], be };
        mw.u64(0xAABB);
        mw.u32(8);
        mw.u32(0);
        let main = mw.v;
        let disk = if compressed {
            let mut z = ZlibEncoder::new(Vec::new(), Compression::default());
            z.write_all(&main).unwrap();
            z.finish().unwrap()
        } else {
            main.clone()
        };
        let mut w = W { v: b"bnd2".to_vec(), be };
        for x in [2u32, 1, 0, 1, 0x28, 0x68, 0x68, 0x68, compressed as u32] {
            w.u32(x);
        }
        w.u64(0x1122334455667788);
        w.u64(0);
        for x in [main.len() as u32 | (4 << 28), 0, 0] {
            w.u32(x);
        }
        for x in [disk.len() as u32, 0, 0] {
            w.u32(x);
        }
        for x in [0u32, 0, 0] {
            w.u32(x);
        }
        w.u32(0x20); // import offset
        w.u32(0x12); // type id
        w.u16(1); // import count
        w.v.extend_from_slice(&[0, 0]); // flags, stream index
        assert_eq!(w.v.len(), HEADER_LEN + ENTRY_LEN);
        w.v.extend_from_slice(&disk);
        (w.v, main)
    }

    #[test]
    fn parses_le_uncompressed() {
        let (f, main) = build(false, false);
        let b = Bundle::parse(&f).unwrap();
        assert_eq!(b.header.endian, Endian::Little);
        assert_eq!(b.entries.len(), 1);
        let e = &b.entries[0];
        assert_eq!(e.id, 0x1122334455667788);
        assert_eq!(e.type_id, 0x12);
        assert_eq!(e.uncompressed[0].alignment(), 16);
        assert_eq!(b.block(e, 0).unwrap(), main);
        assert_eq!(b.imports(e).unwrap(), vec![Import { id: 0xAABB, offset: 8 }]);
    }

    #[test]
    fn parses_compressed_and_big_endian() {
        let (f, main) = build(true, true);
        let b = Bundle::parse(&f).unwrap();
        assert_eq!(b.header.endian, Endian::Big);
        assert!(b.header.compressed());
        assert_eq!(b.block(&b.entries[0], 0).unwrap(), main);
        assert_eq!(b.imports(&b.entries[0]).unwrap()[0].id, 0xAABB);
    }

    #[test]
    fn rejects_garbage() {
        assert!(matches!(Bundle::parse(b"nope"), Err(BundleError::BadMagic)));
        let mut f = b"bnd2".to_vec();
        f.extend_from_slice(&[9, 0, 0, 0]);
        f.resize(0x40, 0);
        assert!(matches!(Bundle::parse(&f), Err(BundleError::BadVersion(9))));
    }

    #[test]
    fn rejects_huge_count() {
        let (mut f, _) = build(false, false);
        f[0x10..0x14].copy_from_slice(&u32::MAX.to_le_bytes());
        assert!(matches!(Bundle::parse(&f), Err(BundleError::Truncated { .. })));
    }
}
