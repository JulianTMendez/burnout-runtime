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
    for f in files {
        let Ok(data) = std::fs::read(&f) else { continue };
        let Ok(b) = Bundle::parse(&data) else { continue };
        for e in b.entries.iter().filter(|e| e.type_id == 0) {
            let r = (|| -> Result<(TextureHeader, usize)> {
                let h = TextureHeader::parse(&b.block(e, 0)?)?;
                let px = b.block(e, 1)?;
                h.decode_mip0(&px)?;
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
    Ok(())
}
