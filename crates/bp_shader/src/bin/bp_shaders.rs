//! `bp-shaders build --game-dir <install> --out <cache> --fxc <fxc.exe>`: reads every technique of the
//! install's `SHADERS.BNDL`, compiles each technique's vertex and pixel shader with `fxc` and writes the
//! assembly listings and a manifest to the cache directory the viewer reads.

use anyhow::{bail, Context, Result};
use bp_shader::asm::Stage;
use bp_shader::source::{self, Manifest};
use bundle::Bundle;
use clap::{Parser, Subcommand};
use std::path::PathBuf;

const TYPE_TECHNIQUE: u32 = 0x32;

#[derive(Parser)]
struct Cli {
    #[command(subcommand)]
    cmd: Cmd,
}

#[derive(Subcommand)]
enum Cmd {
    /// Compile every technique into the cache directory.
    Build {
        #[arg(long)]
        game_dir: PathBuf,
        #[arg(long, default_value = "shader_cache")]
        out: PathBuf,
        /// Path to fxc.exe (a Windows SDK tool).
        #[arg(long, env = "FXC")]
        fxc: PathBuf,
        /// Extra preprocessor defines, e.g. D_SOFT_SHADOWS.
        #[arg(long = "define")]
        defines: Vec<String>,
    },
    /// Write the effect source one technique resource carries (for reading what a shader does).
    Source {
        #[arg(long)]
        game_dir: PathBuf,
        /// Technique resource id, hex (e.g. 8414a2 or 0x00000000008414a2).
        #[arg(long)]
        id: String,
        /// Output file (default: <id>.fx in the current directory).
        #[arg(long)]
        out: Option<PathBuf>,
    },
}

fn dump_source(game_dir: &std::path::Path, id: &str, out: Option<PathBuf>) -> Result<()> {
    let want = u64::from_str_radix(id.trim_start_matches("0x"), 16).with_context(|| format!("bad id {id}"))?;
    let path = game_dir.join("SHADERS.BNDL");
    let data = std::fs::read(&path).with_context(|| format!("read {}", path.display()))?;
    let bundle = Bundle::parse(&data).map_err(|e| anyhow::anyhow!("{}: {e}", path.display()))?;
    let e = bundle.entries.iter().find(|e| e.type_id == TYPE_TECHNIQUE && e.id == want).with_context(|| format!("no technique {want:#018x}"))?;
    let block = bundle.block(e, 0).map_err(|er| anyhow::anyhow!("{er}"))?;
    let src = source::extract_source(&block).context("technique has no effect source")?;
    let out = out.unwrap_or_else(|| PathBuf::from(format!("{want:016x}.fx")));
    std::fs::write(&out, src.bytes().map(|c| c as u8).collect::<Vec<u8>>())?;
    println!("wrote {} ({} bytes)", out.display(), src.len());
    Ok(())
}

fn main() -> Result<()> {
    let cli = Cli::parse();
    let (game_dir, out, fxc, defines) = match cli.cmd {
        Cmd::Build { game_dir, out, fxc, defines } => (game_dir, out, fxc, defines),
        Cmd::Source { game_dir, id, out } => return dump_source(&game_dir, &id, out),
    };
    let path = game_dir.join("SHADERS.BNDL");
    let data = std::fs::read(&path).with_context(|| format!("read {}", path.display()))?;
    let bundle = Bundle::parse(&data).map_err(|e| anyhow::anyhow!("{}: {e}", path.display()))?;
    std::fs::create_dir_all(&out)?;
    let defs: Vec<&str> = defines.iter().map(String::as_str).collect();
    let (mut ok, mut failed) = (0usize, 0usize);
    for e in bundle.entries.iter().filter(|e| e.type_id == TYPE_TECHNIQUE) {
        let block = bundle.block(e, 0).map_err(|er| anyhow::anyhow!("{er}"))?;
        let Some(src) = source::extract_source(&block) else {
            eprintln!("{:#018x}: no effect source", e.id);
            failed += 1;
            continue;
        };
        let techniques = source::parse_techniques(&src);
        if techniques.is_empty() {
            bail!("{:#018x}: no techniques found", e.id);
        }
        let src_file = out.join(format!("{:016x}.fx", e.id));
        std::fs::write(&src_file, src.bytes().map(|c| c as u8).collect::<Vec<u8>>())?;
        let mut good = Vec::new();
        for t in techniques {
            let r = source::compile(&fxc, &src_file, &t.vs, Stage::Vertex, &defs, &bp_shader::asm_path(&out, e.id, &t.name, Stage::Vertex))
                .and_then(|_| source::compile(&fxc, &src_file, &t.ps, Stage::Pixel, &defs, &bp_shader::asm_path(&out, e.id, &t.name, Stage::Pixel)));
            match r {
                Ok(()) => good.push(t),
                Err(er) => {
                    eprintln!("{:#018x} {}: {er:#}", e.id, t.name);
                    failed += 1;
                }
            }
        }
        let manifest = Manifest { id: e.id, techniques: good.clone(), defaults: source::parse_defaults(&src), samplers: source::parse_material_samplers(&src) };
        std::fs::write(bp_shader::manifest_path(&out, e.id), serde_json::to_string_pretty(&manifest)?)?;
        // the .fx is only an intermediate (it is the game's own source): do not keep it
        let _ = std::fs::remove_file(&src_file);
        ok += good.len();
    }
    println!("{ok} techniques compiled, {failed} failed -> {}", out.display());
    Ok(())
}
