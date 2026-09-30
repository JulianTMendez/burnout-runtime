//! bp-info: identify and summarise a Burnout Paradise install (read-only).

use anyhow::{bail, Result};
use clap::Parser;
use platform::install::{self, VersionStatus};
use std::path::PathBuf;

#[derive(Parser)]
#[command(name = "bp-info")]
struct Cli {
    /// Install directory; auto-detected if omitted
    game_dir: Option<PathBuf>,
    /// Also list every bundle file
    #[arg(long)]
    list_bundles: bool,
}

fn main() -> Result<()> {
    let cli = Cli::parse();
    let Some(root) = install::detect(cli.game_dir.as_deref()) else {
        bail!("no Burnout Paradise install found; pass a path or set BP_GAME_DIR");
    };
    let i = install::scan(&root)?;
    println!("Game:         Burnout Paradise The Ultimate Box (PC)");
    println!("Install path: {}", i.root.display());
    println!("Executable:   {} ({} bytes)", i.exe.display(), i.exe_size);
    println!("SHA-256:      {}", i.exe_sha256);
    match &i.version {
        VersionStatus::Verified(l) => println!("Version:      {l}"),
        VersionStatus::Unverified => {
            println!("Version:      UNVERIFIED (hash not in known table; record it in platform::install::KNOWN_EXES)")
        }
    }
    println!("Files:        {} ({:.2} GiB)", i.file_count, i.total_bytes as f64 / (1u64 << 30) as f64);
    println!("Bundles:      {}", i.bundle_count);
    if cli.list_bundles {
        for b in &i.bundles {
            println!("  {}", b.strip_prefix(&i.root).unwrap_or(b).display());
        }
    }
    Ok(())
}
