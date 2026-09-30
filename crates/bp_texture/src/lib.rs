//! Burnout texture resource (bundle type 0x00): 32-byte main-block header plus
//! pixel data in the gfx-sys block. Layout evidence: research/formats/texture.md.
//!
//! Header (little-endian u32 words), retail PC:
//!   w0..w2  zero (pointer slots)          w3  flags-like, meaning UNKNOWN
//!   w4      format: 'DXT1' | 'DXT5' | 0x15 (D3DFMT_A8R8G8B8)
//!   w5      width (low 16) | height (high 16)
//!   w6      byte1 = mip count, byte2 = 1 for cube map (6 faces)  (STRONG)
//!   w7      zero
//! Only mip 0 is decoded here; inter-mip padding rules are UNKNOWN.

#[derive(Debug, thiserror::Error)]
pub enum TextureError {
    #[error("texture header must be 32 bytes, got {0}")]
    BadHeader(usize),
    #[error("unsupported texture format {0:#x}")]
    UnsupportedFormat(u32),
    #[error("pixel data too short: need {need}, have {have}")]
    ShortData { need: usize, have: usize },
    #[error("zero-sized texture")]
    Empty,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Format {
    Bc1,
    Bc3,
    Bgra8,
}

impl Format {
    fn from_word(w: u32) -> Result<Self, TextureError> {
        match w {
            0x3154_5844 => Ok(Format::Bc1), // 'DXT1'
            0x3554_5844 => Ok(Format::Bc3), // 'DXT5'
            0x15 => Ok(Format::Bgra8),
            o => Err(TextureError::UnsupportedFormat(o)),
        }
    }

    /// Byte size of one mip level.
    pub fn level_size(self, w: u32, h: u32) -> usize {
        let blocks = |v: u32| (v.max(1) as usize).div_ceil(4);
        match self {
            Format::Bc1 => blocks(w) * blocks(h) * 8,
            Format::Bc3 => blocks(w) * blocks(h) * 16,
            Format::Bgra8 => w.max(1) as usize * h.max(1) as usize * 4,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TextureHeader {
    pub format: Format,
    pub width: u32,
    pub height: u32,
    pub mip_count: u32,
    pub cube: bool,
    /// w3, meaning unknown; kept for research.
    pub unknown_w3: u32,
}

impl TextureHeader {
    pub fn parse(main: &[u8]) -> Result<Self, TextureError> {
        if main.len() != 32 {
            return Err(TextureError::BadHeader(main.len()));
        }
        let w = |i: usize| u32::from_le_bytes(main[i * 4..i * 4 + 4].try_into().unwrap());
        let hdr = TextureHeader {
            format: Format::from_word(w(4))?,
            width: w(5) & 0xFFFF,
            height: w(5) >> 16,
            mip_count: (w(6) >> 8) & 0xFF,
            cube: (w(6) >> 16) & 0xFF == 1,
            unknown_w3: w(3),
        };
        if hdr.width == 0 || hdr.height == 0 {
            return Err(TextureError::Empty);
        }
        Ok(hdr)
    }

    /// Size in bytes of the mip chain without any padding (lower bound of the
    /// stored size); multiply by 6 for cube maps.
    pub fn packed_chain_size(&self) -> usize {
        let faces = if self.cube { 6 } else { 1 };
        let mut t = 0;
        for i in 0..self.mip_count.max(1) {
            t += self.format.level_size(self.width >> i, self.height >> i);
        }
        t * faces
    }

    /// Decode mip 0 of the first face to RGBA8.
    pub fn decode_mip0(&self, pixels: &[u8]) -> Result<Vec<u8>, TextureError> {
        let need = self.format.level_size(self.width, self.height);
        let data = pixels.get(..need).ok_or(TextureError::ShortData { need, have: pixels.len() })?;
        let (w, h) = (self.width as usize, self.height as usize);
        let mut out = vec![0u8; w * h * 4];
        match self.format {
            Format::Bgra8 => {
                for (o, p) in out.chunks_exact_mut(4).zip(data.chunks_exact(4)) {
                    o.copy_from_slice(&[p[2], p[1], p[0], p[3]]);
                }
            }
            Format::Bc1 | Format::Bc3 => {
                let bs = if self.format == Format::Bc1 { 8 } else { 16 };
                let bw = w.div_ceil(4);
                for (bi, blk) in data.chunks_exact(bs).enumerate() {
                    let (bx, by) = (bi % bw, bi / bw);
                    let color = decode_bc1_colors(&blk[bs - 8..]);
                    let alpha = (self.format == Format::Bc3).then(|| decode_bc3_alpha(&blk[..8]));
                    for py in 0..4 {
                        for px in 0..4 {
                            let (x, y) = (bx * 4 + px, by * 4 + py);
                            if x >= w || y >= h {
                                continue;
                            }
                            let i = py * 4 + px;
                            let mut c = color[i];
                            if let Some(a) = &alpha {
                                c[3] = a[i];
                            }
                            out[(y * w + x) * 4..][..4].copy_from_slice(&c);
                        }
                    }
                }
            }
        }
        Ok(out)
    }
}

fn rgb565(c: u16) -> [u8; 3] {
    let (r, g, b) = ((c >> 11) & 31, (c >> 5) & 63, c & 31);
    [
        ((r * 255 + 15) / 31) as u8,
        ((g * 255 + 31) / 63) as u8,
        ((b * 255 + 15) / 31) as u8,
    ]
}

/// 8-byte BC1 colour block -> 16 RGBA texels (row-major).
fn decode_bc1_colors(b: &[u8]) -> [[u8; 4]; 16] {
    let c0 = u16::from_le_bytes([b[0], b[1]]);
    let c1 = u16::from_le_bytes([b[2], b[3]]);
    let (p0, p1) = (rgb565(c0), rgb565(c1));
    let mix = |a: u8, b: u8, wa: u32, wb: u32, d: u32| ((a as u32 * wa + b as u32 * wb) / d) as u8;
    let mut pal = [[0u8, 0, 0, 255]; 4];
    pal[0] = [p0[0], p0[1], p0[2], 255];
    pal[1] = [p1[0], p1[1], p1[2], 255];
    if c0 > c1 {
        for k in 0..3 {
            pal[2][k] = mix(p0[k], p1[k], 2, 1, 3);
            pal[3][k] = mix(p0[k], p1[k], 1, 2, 3);
        }
    } else {
        for k in 0..3 {
            pal[2][k] = mix(p0[k], p1[k], 1, 1, 2);
        }
        pal[3] = [0, 0, 0, 0];
    }
    let bits = u32::from_le_bytes([b[4], b[5], b[6], b[7]]);
    let mut out = [[0u8; 4]; 16];
    for (i, o) in out.iter_mut().enumerate() {
        *o = pal[((bits >> (2 * i)) & 3) as usize];
    }
    out
}

/// 8-byte BC3 alpha block -> 16 alpha values.
fn decode_bc3_alpha(b: &[u8]) -> [u8; 16] {
    let (a0, a1) = (b[0] as u32, b[1] as u32);
    let mut pal = [0u8; 8];
    pal[0] = a0 as u8;
    pal[1] = a1 as u8;
    if a0 > a1 {
        for i in 1..7u32 {
            pal[i as usize + 1] = (((7 - i) * a0 + i * a1) / 7) as u8;
        }
    } else {
        for i in 1..5u32 {
            pal[i as usize + 1] = (((5 - i) * a0 + i * a1) / 5) as u8;
        }
        pal[6] = 0;
        pal[7] = 255;
    }
    let mut bits = 0u64;
    for (i, v) in b[2..8].iter().enumerate() {
        bits |= (*v as u64) << (8 * i);
    }
    let mut out = [0u8; 16];
    for (i, o) in out.iter_mut().enumerate() {
        *o = pal[((bits >> (3 * i)) & 7) as usize];
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hdr(fmt: u32, w: u32, h: u32, mips: u32, cube: bool) -> Vec<u8> {
        let words = [0, 0, 0, 1, fmt, w | (h << 16), 0x0800_0001 | (mips << 8) | ((cube as u32) << 16), 0];
        words.iter().flat_map(|x| x.to_le_bytes()).collect()
    }

    #[test]
    fn parses_header_and_sizes() {
        let h = TextureHeader::parse(&hdr(0x3554_5844, 256, 256, 9, false)).unwrap();
        assert_eq!((h.width, h.height, h.mip_count, h.format), (256, 256, 9, Format::Bc3));
        assert_eq!(h.packed_chain_size(), 87408); // game data stores 87424 (16 B padding)
        let c = TextureHeader::parse(&hdr(0x3154_5844, 128, 128, 1, true)).unwrap();
        assert!(c.cube);
        assert_eq!(c.packed_chain_size(), 49152);
    }

    #[test]
    fn rejects_bad_format() {
        assert!(matches!(
            TextureHeader::parse(&hdr(0x1234, 4, 4, 1, false)),
            Err(TextureError::UnsupportedFormat(0x1234))
        ));
    }

    #[test]
    fn bc1_solid_and_transparent() {
        // c0 = pure red (0xF800) > c1 = 0, all indices 0 -> red, opaque.
        let blk = [0x00, 0xF8, 0, 0, 0, 0, 0, 0];
        let px = decode_bc1_colors(&blk);
        assert_eq!(px[0], [255, 0, 0, 255]);
        // c0 <= c1, index 3 -> transparent black.
        let blk = [0, 0, 0, 0, 0xFF, 0xFF, 0xFF, 0xFF];
        assert_eq!(decode_bc1_colors(&blk)[5], [0, 0, 0, 0]);
    }

    #[test]
    fn bc3_alpha_endpoints() {
        let blk = [255, 0, 0, 0, 0, 0, 0, 0];
        assert_eq!(decode_bc3_alpha(&blk)[0], 255);
        let blk = [255, 0, 0b0000_1001, 0, 0, 0, 0, 0]; // idx0=1, idx1=1
        assert_eq!(decode_bc3_alpha(&blk)[0], 0);
    }

    #[test]
    fn decodes_bgra() {
        let h = TextureHeader::parse(&hdr(0x15, 1, 1, 1, false)).unwrap();
        assert_eq!(h.decode_mip0(&[1, 2, 3, 4]).unwrap(), vec![3, 2, 1, 4]);
    }
}
