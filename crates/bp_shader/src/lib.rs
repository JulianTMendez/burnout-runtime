//! Retail shader techniques as WGSL.
//!
//! The retail `SHADERS.BNDL` carries each technique's effect source as text. `bp-shaders build` compiles
//! it with `fxc` to shader-model-3 assembly listings (kept in a cache directory); at run time this crate
//! parses a listing ([`asm`]) and translates it to WGSL ([`emit`]), asking the renderer's [`emit::Env`]
//! what each named constant and sampler is.

pub mod asm;
pub mod emit;
pub mod source;

use std::path::{Path, PathBuf};

/// Cache file names for technique `id` (`<id>.json`, `<id>.<technique>.vs.asm`, `.ps.asm`).
pub fn manifest_path(dir: &Path, id: u64) -> PathBuf {
    dir.join(format!("{id:016x}.json"))
}

pub fn asm_path(dir: &Path, id: u64, technique: &str, stage: asm::Stage) -> PathBuf {
    let suffix = if stage == asm::Stage::Vertex { "vs" } else { "ps" };
    dir.join(format!("{id:016x}.{technique}.{suffix}.asm"))
}
