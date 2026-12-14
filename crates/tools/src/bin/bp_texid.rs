//! bp-texid: dump textures by resource id from anywhere in the install as PNG (mip 0).

use anyhow::{Context, Result};
use bp_texture::TextureHeader;
use clap::Parser;
use std::{fs::File, io::BufWriter, path::PathBuf};

#[derive(Parser)]
#[command(name = "bp-texid")]
struct Cli {
    #[arg(long)]
    game_dir: Option<PathBuf>,
    #[arg(long)]
    out: PathBuf,
    /// Hex resource ids
    ids: Vec<String>,
}

fn main() -> Result<()> {
    let cli = Cli::parse();
    let root = platform::install::detect(cli.game_dir.as_deref()).context("no install found")?;
    let inst = assets::Install::open(&root)?;
    std::fs::create_dir_all(&cli.out)?;
    for s in &cli.ids {
        let id = u64::from_str_radix(s.trim_start_matches("0x"), 16)?;
        let t = inst.load(id, None)?;
        let h = TextureHeader::parse(&t.main)?;
        if std::env::var_os("BP_TEX_RAW").is_some() {
            let hex = |b: &[u8]| b.iter().map(|x| format!("{x:02x}")).collect::<String>();
            println!("header {}", hex(&t.main[..t.main.len().min(48)]));
            println!("first blocks {}", hex(&t.gfx[..t.gfx.len().min(96)]));
        }
        let rgba = h.decode_mip0(&t.gfx)?;
        let n = rgba.len() as u64 / 4;
        let avg: Vec<u64> = (0..4).map(|c| rgba.chunks_exact(4).map(|p| p[c] as u64).sum::<u64>() / n.max(1)).collect();
        println!("{id:#x} {:?} {}x{} avg rgba {:?}", h.format, h.width, h.height, avg);
        let f = BufWriter::new(File::create(cli.out.join(format!("{id:x}.png")))?);
        let mut enc = png::Encoder::new(f, h.width, h.height);
        enc.set_color(png::ColorType::Rgba);
        enc.set_depth(png::BitDepth::Eight);
        enc.write_header()?.write_image_data(&rgba)?;
    }
    Ok(())
}
