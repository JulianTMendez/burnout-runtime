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
    /// Parse every bnd2 file under a directory and decode all blocks and imports
    Verify { dir: PathBuf },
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
        Cmd::Verify { dir } => verify(&dir)?,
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

fn collect(dir: &std::path::Path, out: &mut Vec<PathBuf>) {
    let Ok(rd) = std::fs::read_dir(dir) else { return };
    for e in rd.flatten() {
        let p = e.path();
        if p.is_dir() {
            collect(&p, out);
        } else {
            out.push(p);
        }
    }
}

fn verify(dir: &std::path::Path) -> Result<()> {
    use std::collections::BTreeMap;
    let mut files = Vec::new();
    collect(dir, &mut files);
    files.sort();
    let (mut ok, mut bad, mut res) = (0usize, 0usize, 0usize);
    let mut by_plat: BTreeMap<(u32, bool), usize> = BTreeMap::new();
    let mut types: BTreeMap<u32, usize> = BTreeMap::new();
    let mut reasons: BTreeMap<String, (usize, PathBuf)> = BTreeMap::new();
    for f in files {
        let Ok(data) = std::fs::read(&f) else { continue };
        if data.get(..4) != Some(&b"bnd2"[..]) {
            continue;
        }
        let r = (|| -> Result<(Bundle, usize)> {
            let b = Bundle::parse(&data)?;
            for e in &b.entries {
                for blk in 0..3 {
                    b.block(e, blk)?;
                }
                b.imports(e)?;
            }
            let n = b.entries.len();
            Ok((b, n))
        })();
        match r {
            Ok((b, n)) => {
                ok += 1;
                res += n;
                *by_plat.entry((b.header.platform, b.header.compressed())).or_default() += 1;
                for e in &b.entries {
                    *types.entry(e.type_id).or_default() += 1;
                }
            }
            Err(e) => {
                bad += 1;
                let key = e.to_string().split_whitespace().take(4).collect::<Vec<_>>().join(" ");
                let ent = reasons.entry(key).or_insert((0, f.clone()));
                ent.0 += 1;
            }
        }
    }
    println!("bundles ok: {ok}  failed: {bad}  resources decoded: {res}");
    for ((p, c), n) in by_plat {
        println!("  platform {p:#x} compressed={c}: {n}");
    }
    println!("distinct type ids: {}", types.len());
    for (k, (n, ex)) in reasons {
        println!("FAIL x{n}: {k}  e.g. {}", ex.display());
    }
    Ok(())
}
