//! Game installation discovery and scanning. Read-only: never writes to the
//! install directory.
//!
//! Version identification is by SHA-256 of the executable against
//! `KNOWN_EXES`. That table is deliberately EMPTY until real hashes are
//! recorded from a verified install; we do not invent hashes. Until then a
//! recognised executable *name* yields `VersionStatus::Unverified`.

use serde::Serialize;
use sha2::{Digest, Sha256};
use std::io::Read;
use std::path::{Path, PathBuf};

/// (sha256 hex lowercase, human label). Fill from `bp-info` output on a
/// verified install.
pub const KNOWN_EXES: &[(&str, &str)] = &[(
    "5e1a135a3cc20bd24b22f8fdd13d5cee4c2fcf386a5d741e3f3f8f97c8f5ae36",
    "BurnoutParadise.exe, 12835656 bytes (observed on dev install 2026-09-30; provenance of this build not independently established)",
)];

/// Third-party tool folders that hold modified copies of game files.
const SKIP_DIRS: &[&str] = &["DLC Unlocker"];

const EXE_NAMES: &[(&str, ExeKind)] = &[
    ("BurnoutParadise.exe", ExeKind::UltimateBox),
    ("BurnoutPR.exe", ExeKind::Remastered),
];

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub enum ExeKind {
    UltimateBox,
    /// Remastered (2018) is a different build; not the target of this project.
    Remastered,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub enum VersionStatus {
    Verified(String),
    /// Recognised executable name but hash is not in `KNOWN_EXES`.
    Unverified,
}

#[derive(Debug, thiserror::Error)]
pub enum InstallError {
    #[error("no Burnout Paradise executable found in {0}")]
    NoExecutable(PathBuf),
    #[error("{0} is Burnout Paradise Remastered, which is unsupported (target is The Ultimate Box)")]
    UnsupportedRemastered(PathBuf),
    #[error("io error on {path}: {source}")]
    Io { path: PathBuf, source: std::io::Error },
}

#[derive(Debug, Serialize)]
pub struct InstallInfo {
    pub root: PathBuf,
    pub exe: PathBuf,
    pub exe_sha256: String,
    pub exe_size: u64,
    pub version: VersionStatus,
    pub file_count: usize,
    pub total_bytes: u64,
    pub bundle_count: usize,
    pub bundles: Vec<PathBuf>,
}

/// Candidate install locations (existence not checked).
pub fn candidate_roots() -> Vec<PathBuf> {
    let mut v = Vec::new();
    if let Some(p) = std::env::var_os("BP_GAME_DIR") {
        v.push(PathBuf::from(p));
    }
    let names = ["Burnout Paradise The Ultimate Box", "Burnout Paradise"];
    for base in [
        r"C:\Program Files (x86)\Steam\steamapps\common",
        r"C:\Program Files\Steam\steamapps\common",
        r"D:\SteamLibrary\steamapps\common",
        r"D:\Games",
        r"C:\Program Files (x86)\Origin Games",
        r"C:\Program Files\EA Games",
        r"C:\Program Files (x86)\EA Games",
        "/usr/share/burnout-paradise",
    ] {
        for n in names {
            v.push(Path::new(base).join(n));
        }
    }
    v
}

/// The explicit path if given, else the first candidate holding a recognised exe.
pub fn detect(explicit: Option<&Path>) -> Option<PathBuf> {
    if let Some(p) = explicit {
        return Some(p.to_path_buf());
    }
    candidate_roots().into_iter().find(|r| find_exe(r).is_some())
}

fn find_exe(root: &Path) -> Option<(PathBuf, ExeKind)> {
    EXE_NAMES.iter().find_map(|(n, k)| {
        let p = root.join(n);
        p.is_file().then_some((p, *k))
    })
}

pub fn sha256_file(path: &Path) -> std::io::Result<String> {
    let mut f = std::fs::File::open(path)?;
    let mut h = Sha256::new();
    let mut buf = vec![0u8; 1 << 20];
    loop {
        let n = f.read(&mut buf)?;
        if n == 0 {
            break;
        }
        h.update(&buf[..n]);
    }
    Ok(h.finalize().iter().map(|b| format!("{b:02x}")).collect())
}

/// BundleV2 files start with "bnd2".
fn is_bundle(path: &Path) -> bool {
    let mut magic = [0u8; 4];
    std::fs::File::open(path)
        .and_then(|mut f| f.read_exact(&mut magic))
        .map(|_| &magic == b"bnd2")
        .unwrap_or(false)
}

fn walk(dir: &Path, out: &mut Vec<(PathBuf, u64)>) {
    let Ok(rd) = std::fs::read_dir(dir) else { return };
    for e in rd.flatten() {
        let p = e.path();
        match e.metadata() {
            Ok(m) if m.is_dir() => {
                let skip = p.file_name().and_then(|n| n.to_str()).is_some_and(|n| SKIP_DIRS.contains(&n));
                if !skip {
                    walk(&p, out)
                }
            }
            Ok(m) => out.push((p, m.len())),
            Err(_) => {}
        }
    }
}

pub fn scan(root: &Path) -> Result<InstallInfo, InstallError> {
    let (exe, kind) = find_exe(root).ok_or_else(|| InstallError::NoExecutable(root.to_path_buf()))?;
    if kind == ExeKind::Remastered {
        return Err(InstallError::UnsupportedRemastered(exe));
    }
    let io = |path: &Path, source| InstallError::Io { path: path.to_path_buf(), source };
    let exe_size = std::fs::metadata(&exe).map_err(|e| io(&exe, e))?.len();
    let exe_sha256 = sha256_file(&exe).map_err(|e| io(&exe, e))?;
    let version = match KNOWN_EXES.iter().find(|(h, _)| *h == exe_sha256) {
        Some((_, label)) => VersionStatus::Verified((*label).to_string()),
        None => VersionStatus::Unverified,
    };
    let mut files = Vec::new();
    walk(root, &mut files);
    files.sort();
    let bundles: Vec<PathBuf> = files
        .iter()
        .filter(|(p, len)| *len >= 0x28 && is_bundle(p))
        .map(|(p, _)| p.clone())
        .collect();
    Ok(InstallInfo {
        root: root.to_path_buf(),
        exe,
        exe_sha256,
        exe_size,
        version,
        file_count: files.len(),
        total_bytes: files.iter().map(|(_, l)| l).sum(),
        bundle_count: bundles.len(),
        bundles,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tmpdir(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("bp_test_{name}_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        d
    }

    #[test]
    fn rejects_empty_dir() {
        let d = tmpdir("empty");
        assert!(matches!(scan(&d), Err(InstallError::NoExecutable(_))));
    }

    #[test]
    fn rejects_remastered() {
        let d = tmpdir("pr");
        std::fs::write(d.join("BurnoutPR.exe"), b"x").unwrap();
        assert!(matches!(scan(&d), Err(InstallError::UnsupportedRemastered(_))));
    }

    #[test]
    fn scans_fake_install() {
        let d = tmpdir("ok");
        std::fs::write(d.join("BurnoutParadise.exe"), b"MZfake").unwrap();
        let mut b = b"bnd2".to_vec();
        b.resize(0x40, 0);
        std::fs::write(d.join("A.BNDL"), &b).unwrap();
        std::fs::write(d.join("not_a_bundle.bin"), vec![0u8; 0x40]).unwrap();
        let i = scan(&d).unwrap();
        assert_eq!(i.bundle_count, 1);
        assert_eq!(i.file_count, 3);
        assert_eq!(i.version, VersionStatus::Unverified);
        assert_eq!(i.exe_sha256.len(), 64);
    }
}
