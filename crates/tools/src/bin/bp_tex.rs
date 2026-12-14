//! bp-tex: list textures in a bundle, or dump them as PNG (mip 0).

use anyhow::{Context, Result};
use bp_texture::TextureHeader;
use bundle::Bundle;
use clap::Parser;
use std::{fs::File, io::BufWriter, path::PathBuf};

#[derive(Parser)]
#[command(name = "bp-tex")]
struct Cli {
    file: PathBuf,
    /// Write PNGs here (omit to only list)
    #[arg(long)]
    out: Option<PathBuf>,
    /// Stop after this many textures
    #[arg(long)]
    limit: Option<usize>,
}

fn main() -> Result<()> {
    let cli = Cli::parse();
    if cli.file.is_dir() {
        return check_all(&cli.file);
    }
    let data = std::fs::read(&cli.file).with_context(|| cli.file.display().to_string())?;
    let b = Bundle::parse(&data)?;
    if let Some(o) = &cli.out {
        std::fs::create_dir_all(o)?;
    }
    let mut n = 0;
    for e in b.entries.iter().filter(|e| e.type_id == 0) {
        if cli.limit.is_some_and(|l| n >= l) {
            break;
        }
        n += 1;
        let h = TextureHeader::parse(&b.block(e, 0)?)?;
        let px = b.block(e, 1)?;
        println!(
            "{:#018x} {:?} {}x{} mips={} cube={} data={}B (packed chain {}B)",
            e.id, h.format, h.width, h.height, h.mip_count, h.cube, px.len(), h.packed_chain_size()
        );
        if let Some(o) = &cli.out {
            let rgba = h.decode_mip0(&px)?;
            let f = BufWriter::new(File::create(o.join(format!("{:016x}.png", e.id)))?);
            let mut enc = png::Encoder::new(f, h.width, h.height);
            enc.set_color(png::ColorType::Rgba);
            enc.set_depth(png::BitDepth::Eight);
            enc.write_header()?.write_image_data(&rgba)?;
        }
    }
    Ok(())
}

/// Decode mip 0 of every texture under `dir`; print totals and failures.
fn check_all(dir: &std::path::Path) -> Result<()> {
    fn walk(d: &std::path::Path, out: &mut Vec<PathBuf>) {
        if let Ok(rd) = std::fs::read_dir(d) {
            for e in rd.flatten() {
                let p = e.path();
                if p.is_dir() {
                    if p.file_name().is_some_and(|n| n == "DLC Unlocker") {
                        continue;
                    }
                    walk(&p, out)
                } else {
                    out.push(p)
                }
            }
        }
    }
    let mut files = Vec::new();
    walk(dir, &mut files);
    let (mut ok, mut cube, mut fail) = (0, 0, 0);
    let mut pad = std::collections::BTreeMap::<usize, usize>::new();
    let mut audit = Audit::default();
    for f in files {
        let Ok(data) = std::fs::read(&f) else { continue };
        let Ok(b) = Bundle::parse(&data) else { continue };
        for e in b.entries.iter().filter(|e| e.type_id == 0) {
            let r = (|| -> Result<(TextureHeader, usize)> {
                let h = TextureHeader::parse(&b.block(e, 0)?)?;
                let px = b.block(e, 1)?;
                let rgba = h.decode_mip0(&px)?;
                audit.add(e.id, &h, &px, &rgba);
                Ok((h, px.len()))
            })();
            match r {
                Ok((h, len)) => {
                    ok += 1;
                    if h.cube {
                        cube += 1;
                    } else {
                        *pad.entry(len.saturating_sub(h.packed_chain_size())).or_default() += 1;
                    }
                }
                Err(er) => {
                    fail += 1;
                    println!("FAIL {} {:#x}: {er}", f.display(), e.id);
                }
            }
        }
    }
    println!("decoded ok: {ok} (cube: {cube}), failed: {fail}");
    println!("stored minus packed chain (non-cube), bytes -> count: {pad:?}");
    audit.print();
    Ok(())
}

/// Texture statistics over the install (each resource id counted once): formats, sizes, mip chains, alpha use, GPU
/// memory as decoded RGBA8 (what the viewer uploads without block compression) versus the stored blocks, and whether
/// the stored mip levels are packed back to back (level 1 read at the end of level 0 matches a 2x2 average of level 0).
#[derive(Default)]
struct Audit {
    seen: std::collections::HashSet<u64>,
    content: std::collections::HashMap<u64, u32>,
    formats: std::collections::BTreeMap<String, usize>,
    sizes: std::collections::BTreeMap<u32, usize>,
    single_mip_large: usize,
    opaque_bc3: usize,
    opaque_bgra: usize,
    rgba_bytes: u64,
    stored_bytes: u64,
    /// mean absolute difference (0..255) of stored level 1 vs the 2x2 average of level 0, bucketed
    mip_err: [usize; 4],
    mip_err_shifted: [usize; 4],
}

impl Audit {
    fn add(&mut self, id: u64, h: &TextureHeader, px: &[u8], rgba: &[u8]) {
        if !self.seen.insert(id) {
            return;
        }
        let hash = px.iter().fold(0xcbf29ce484222325u64, |a, &b| (a ^ b as u64).wrapping_mul(0x100000001b3));
        *self.content.entry(hash).or_default() += 1;
        *self.formats.entry(format!("{:?}{}", h.format, if h.cube { " cube" } else { "" })).or_default() += 1;
        *self.sizes.entry(h.width.max(h.height).next_power_of_two()).or_default() += 1;
        if h.mip_count <= 1 && h.width.max(h.height) > 64 {
            self.single_mip_large += 1;
        }
        let opaque = rgba.chunks_exact(4).all(|p| p[3] == 255);
        match h.format {
            bp_texture::Format::Bc3 if opaque => self.opaque_bc3 += 1,
            bp_texture::Format::Bgra8 if opaque => self.opaque_bgra += 1,
            _ => {}
        }
        let faces = if h.cube { 6 } else { 1 };
        self.rgba_bytes += rgba.len() as u64 * 4 / 3 * faces;
        self.stored_bytes += h.packed_chain_size() as u64;
        let Some(levels) = h.mip_ranges(px) else { return };
        if levels.len() < 2 || h.width < 8 || h.height < 8 {
            return;
        }
        let (w, hh) = (h.width as usize, h.height as usize);
        let err = |at: usize| -> Option<f64> {
            let m1 = h.decode_level(px.get(at..)?, h.width / 2, h.height / 2).ok()?;
            let mut sum = 0u64;
            for y in 0..hh / 2 {
                for x in 0..w / 2 {
                    for c in 0..3 {
                        let s = |dx: usize, dy: usize| rgba[((2 * y + dy) * w + 2 * x + dx) * 4 + c] as u32;
                        let avg = (s(0, 0) + s(1, 0) + s(0, 1) + s(1, 1) + 2) / 4;
                        sum += (avg as i32 - m1[(y * (w / 2) + x) * 4 + c] as i32).unsigned_abs() as u64;
                    }
                }
            }
            Some(sum as f64 / (w / 2 * hh / 2 * 3) as f64)
        };
        let bucket = |e: f64| [4.0, 8.0, 16.0].iter().filter(|&&t| e >= t).count();
        if let Some(e) = err(levels[1].start) {
            self.mip_err[bucket(e)] += 1;
        }
        // control: the same comparison half a level later, which must not match if the measure means anything
        if let Some(e) = err(levels[1].start + levels[1].len() / 2) {
            self.mip_err_shifted[bucket(e)] += 1;
        }
    }

    fn print(&self) {
        let dupes: u32 = self.content.values().map(|n| n - 1).sum();
        println!("unique texture ids: {}; byte-identical copies under other ids: {dupes}", self.seen.len());
        println!("formats: {:?}", self.formats);
        println!("largest side (rounded up to a power of two) -> count: {:?}", self.sizes);
        println!("over 64 px with a single mip level: {}", self.single_mip_large);
        println!("fully opaque but stored with alpha: DXT5 {}, A8R8G8B8 {}", self.opaque_bc3, self.opaque_bgra);
        println!(
            "GPU memory if all were resident: decoded RGBA8 + mips {:.0} MiB, stored blocks + mips {:.0} MiB",
            self.rgba_bytes as f64 / 1048576.0,
            self.stored_bytes as f64 / 1048576.0
        );
        println!("stored mip 1 vs 2x2 average of mip 0, mean abs error <4 / 4-8 / 8-16 / >=16: {:?}", self.mip_err);
        println!("control (read half a level late):                         {:?}", self.mip_err_shifted);
    }
}
