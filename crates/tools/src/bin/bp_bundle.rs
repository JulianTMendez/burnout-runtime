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
    /// Tally resource type ids across a directory tree
    Catalog { dir: PathBuf },
    /// Import edges by resource type, resolved within the given bundle files
    Deps { files: Vec<PathBuf> },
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
        Cmd::Catalog { dir } => catalog(&dir)?,
        Cmd::Deps { files } => deps(&files)?,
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

fn catalog(dir: &std::path::Path) -> Result<()> {
    use std::collections::{BTreeMap, BTreeSet};
    #[derive(Default)]
    struct T {
        n: usize,
        bytes: [u64; 3],
        min: [usize; 3],
        max: [usize; 3],
        imports: u64,
        files: BTreeSet<String>,
        ext: BTreeMap<String, usize>,
    }
    let mut files = Vec::new();
    collect(dir, &mut files);
    files.sort();
    let mut t: BTreeMap<u32, T> = BTreeMap::new();
    for f in files {
        if f.components().any(|c| c.as_os_str() == "DLC Unlocker") {
            continue;
        }
        let Ok(data) = std::fs::read(&f) else { continue };
        let Ok(b) = Bundle::parse(&data) else { continue };
        let rel = f.strip_prefix(dir).unwrap_or(&f).to_string_lossy().replace('\\', "/");
        let ext = f.extension().map(|e| e.to_string_lossy().to_uppercase()).unwrap_or_default();
        for e in &b.entries {
            let x = t.entry(e.type_id).or_insert_with(|| T { min: [usize::MAX; 3], ..Default::default() });
            x.n += 1;
            x.imports += e.import_count as u64;
            for k in 0..3 {
                let s = e.uncompressed[k].size();
                x.bytes[k] += s as u64;
                x.min[k] = x.min[k].min(s);
                x.max[k] = x.max[k].max(s);
            }
            if x.files.len() < 4 {
                x.files.insert(rel.clone());
            }
            *x.ext.entry(ext.clone()).or_default() += 1;
        }
    }
    println!("| type | count | main B (min/max/total) | gfx-sys B | gfx-lcl B | imports | extensions | examples |");
    println!("|---|---|---|---|---|---|---|---|");
    for (id, x) in &t {
        let r = |k: usize| if x.bytes[k] == 0 { "-".to_string() } else { format!("{}/{}/{}", x.min[k], x.max[k], x.bytes[k]) };
        let ex: Vec<_> = x.ext.iter().map(|(e, n)| format!("{e}:{n}")).collect();
        let fl: Vec<_> = x.files.iter().cloned().collect();
        println!("| {id:#x} | {} | {} | {} | {} | {} | {} | {} |", x.n, r(0), r(1), r(2), x.imports, ex.join(" "), fl.join(", "));
    }
    Ok(())
}

fn deps(files: &[PathBuf]) -> Result<()> {
    use std::collections::BTreeMap;
    let mut edges: BTreeMap<(u32, String), usize> = BTreeMap::new();
    for f in files {
        let data = std::fs::read(f).with_context(|| f.display().to_string())?;
        let b = Bundle::parse(&data)?;
        let ids: std::collections::HashMap<u64, u32> = b.entries.iter().map(|e| (e.id, e.type_id)).collect();
        for e in &b.entries {
            for i in b.imports(e)? {
                let to = match ids.get(&i.id) {
                    Some(t) => format!("{t:#x}"),
                    None => "external".to_string(),
                };
                *edges.entry((e.type_id, to)).or_default() += 1;
            }
        }
    }
    for ((from, to), n) in edges {
        println!("{from:#x} -> {to}: {n}");
    }
    Ok(())
}
