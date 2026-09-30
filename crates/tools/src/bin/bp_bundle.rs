//! bp-bundle: list / info / extract for BundleV2 files (read-only on input).

use anyhow::{Context, Result};
use bundle::Bundle;
use clap::{Parser, Subcommand};
use std::path::PathBuf;

#[derive(Parser)]
#[command(name = "bp-bundle")]
struct Cli {
    #[command(subcommand)]
    cmd: Cmd,
}

#[derive(Subcommand)]
enum Cmd {
    /// Print the resource table
    List { file: PathBuf },
    /// Print header details
    Info { file: PathBuf },
    /// Write each resource block to <out>/<id>_<type>.blk<N>
    Extract { file: PathBuf, #[arg(long, default_value = "extracted")] out: PathBuf },
}

fn main() -> Result<()> {
    match Cli::parse().cmd {
        Cmd::List { file } => {
            let data = std::fs::read(&file).with_context(|| file.display().to_string())?;
            let b = Bundle::parse(&data)?;
            for (i, e) in b.entries.iter().enumerate() {
                println!(
                    "[{i}] id={:#018x} type={:#x} sizes={:?} imports={}",
                    e.id,
                    e.type_id,
                    e.uncompressed.map(|s| s.size()),
                    e.import_count
                );
            }
        }
        Cmd::Info { file } => {
            let data = std::fs::read(&file).with_context(|| file.display().to_string())?;
            let b = Bundle::parse(&data)?;
            let h = &b.header;
            println!("file:        {}", file.display());
            println!("endian:      {:?}", h.endian);
            println!("version:     {}", h.version);
            println!("platform:    {}", h.platform);
            println!("flags:       {:#x} (compressed: {})", h.flags, h.compressed());
            println!("resources:   {}", h.resource_count);
            println!("entries at:  {:#x}", h.entries_offset);
            println!("data offs:   {:x?}", h.data_offsets);
            println!("debug off:   {:#x}", h.debug_offset);
        }
        Cmd::Extract { file, out } => {
            let data = std::fs::read(&file).with_context(|| file.display().to_string())?;
            let b = Bundle::parse(&data)?;
            std::fs::create_dir_all(&out)?;
            for e in &b.entries {
                for blk in 0..3 {
                    let bytes = b.block(e, blk)?;
                    if bytes.is_empty() {
                        continue;
                    }
                    let p = out.join(format!("{:016x}_{:x}.blk{blk}", e.id, e.type_id));
                    std::fs::write(&p, bytes)?;
                }
            }
            println!("extracted {} resources to {}", b.entries.len(), out.display());
        }
    }
    Ok(())
}
