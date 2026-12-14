//! Install-wide resource index: resolves a 64-bit resource id to a bundle and
//! entry across every bundle in the game directory, and loads resources on
//! demand. Read-only; caches whole bundle files in memory.

pub mod area;
pub mod flip;

use bundle::{Bundle, BundleError, ENTRY_LEN, HEADER_LEN};
use std::{
    collections::{HashMap, VecDeque},
    io::Read,
    path::{Path, PathBuf},
    sync::{Arc, Mutex},
};

#[derive(Debug, thiserror::Error)]
pub enum AssetError {
    #[error("io error on {path}: {source}")]
    Io { path: PathBuf, source: std::io::Error },
    #[error(transparent)]
    Bundle(#[from] BundleError),
    #[error("resource {0:#x} not found in the install")]
    NotFound(u64),
}

/// A resource fully read from its bundle.
#[derive(Debug, Clone)]
pub struct Loaded {
    pub id: u64,
    pub type_id: u32,
    pub file: u32,
    pub main: Vec<u8>,
    /// gfx-sys block (pixel / vertex / index data)
    pub gfx: Vec<u8>,
    /// (referenced id, patch offset in `main`)
    pub imports: Vec<(u64, u32)>,
}

pub struct Install {
    pub root: PathBuf,
    pub files: Vec<PathBuf>,
    /// id -> [(file index, entry index, type id)]
    index: HashMap<u64, Vec<(u32, u32, u32)>>,
    /// Shared by the main thread and the model-loading worker: held only to look up or insert a file, never while
    /// reading one.
    cache: Mutex<Cache>,
}

/// Bundle files kept in memory, evicted oldest-first above `CACHE_LIMIT` bytes.
#[derive(Default)]
struct Cache {
    files: HashMap<u32, Arc<Vec<u8>>>,
    order: VecDeque<u32>,
    bytes: usize,
}

const DEFAULT_CACHE_LIMIT: usize = 768 << 20;

/// Bytes of bundle files kept in memory: `BP_ASSET_CACHE_MB` megabytes, else 768 MB (a phone sets a small one).
fn cache_limit() -> usize {
    static LIMIT: std::sync::OnceLock<usize> = std::sync::OnceLock::new();
    *LIMIT.get_or_init(|| {
        std::env::var("BP_ASSET_CACHE_MB").ok().and_then(|v| v.parse::<usize>().ok()).map_or(DEFAULT_CACHE_LIMIT, |mb| mb << 20)
    })
}

impl Install {
    /// Scan every bundle header under `root` (skipping the third-party
    /// `DLC Unlocker` folder). Only headers and entry tables are read.
    pub fn open(root: &Path) -> Result<Self, AssetError> {
        let mut files = Vec::new();
        walk(root, &mut files);
        files.sort();
        let mut index: HashMap<u64, Vec<(u32, u32, u32)>> = HashMap::new();
        let mut bundles = Vec::new();
        for (fi, path) in files.iter().enumerate() {
            let Some(prefix) = read_table_prefix(path) else { continue };
            let Ok(b) = Bundle::parse(&prefix) else { continue };
            bundles.push(fi);
            for (ei, e) in b.entries.iter().enumerate() {
                index.entry(e.id).or_default().push((fi as u32, ei as u32, e.type_id));
            }
        }
        tracing::info!("indexed {} bundles, {} resource ids", bundles.len(), index.len());
        let files = files;
        Ok(Install { root: root.to_path_buf(), files, index, cache: Mutex::new(Cache::default()) })
    }

    pub fn file_index(&self, relative: &str) -> Option<u32> {
        let want = self.root.join(relative);
        self.files.iter().position(|f| f.eq_ignore_ascii_case_path(&want)).map(|i| i as u32)
    }

    /// Locations of an id; `prefer` (a file index) wins when the id is in several bundles.
    pub fn lookup(&self, id: u64, prefer: Option<u32>) -> Option<(u32, u32, u32)> {
        let v = self.index.get(&id)?;
        prefer.and_then(|p| v.iter().find(|(f, _, _)| *f == p)).or_else(|| v.first()).copied()
    }

    pub fn type_of(&self, id: u64, prefer: Option<u32>) -> Option<u32> {
        self.lookup(id, prefer).map(|(_, _, t)| t)
    }

    pub fn resource_count(&self) -> usize {
        self.index.len()
    }

    fn bytes(&self, file: u32) -> Result<Arc<Vec<u8>>, AssetError> {
        if let Some(b) = self.cache.lock().unwrap_or_else(|e| e.into_inner()).files.get(&file) {
            return Ok(b.clone());
        }
        let path = &self.files[file as usize];
        let data = std::fs::read(path).map_err(|source| AssetError::Io { path: path.clone(), source })?;
        let rc = Arc::new(data);
        let mut c = self.cache.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(b) = c.files.get(&file) {
            // another thread read it meanwhile
            return Ok(b.clone());
        }
        c.bytes += rc.len();
        c.order.push_back(file);
        c.files.insert(file, rc.clone());
        while c.bytes > cache_limit() && c.order.len() > 1 {
            if let Some(old) = c.order.pop_front() {
                if let Some(v) = c.files.remove(&old) {
                    c.bytes -= v.len();
                }
            }
        }
        Ok(rc)
    }

    /// Load by id, preferring `prefer` when the id exists in several bundles.
    pub fn load(&self, id: u64, prefer: Option<u32>) -> Result<Loaded, AssetError> {
        let (file, entry, _) = self.lookup(id, prefer).ok_or(AssetError::NotFound(id))?;
        self.load_at(file, entry)
    }

    pub fn load_at(&self, file: u32, entry: u32) -> Result<Loaded, AssetError> {
        let data = self.bytes(file)?;
        let b = Bundle::parse(&data)?;
        let e = &b.entries[entry as usize];
        Ok(Loaded {
            id: e.id,
            type_id: e.type_id,
            file,
            main: b.block(e, 0)?,
            gfx: b.block(e, 1)?,
            imports: b.imports(e)?.into_iter().map(|i| (i.id, i.offset)).collect(),
        })
    }

    /// All entries of one type inside one file, as ids.
    pub fn ids_of_type(&self, file: u32, type_id: u32) -> Result<Vec<u64>, AssetError> {
        let data = self.bytes(file)?;
        let b = Bundle::parse(&data)?;
        Ok(b.entries.iter().filter(|e| e.type_id == type_id).map(|e| e.id).collect())
    }
}

trait PathEq {
    fn eq_ignore_ascii_case_path(&self, other: &Path) -> bool;
}
impl PathEq for PathBuf {
    fn eq_ignore_ascii_case_path(&self, other: &Path) -> bool {
        self.to_string_lossy().replace('\\', "/").eq_ignore_ascii_case(&other.to_string_lossy().replace('\\', "/"))
    }
}

fn walk(dir: &Path, out: &mut Vec<PathBuf>) {
    let Ok(rd) = std::fs::read_dir(dir) else { return };
    for e in rd.flatten() {
        let p = e.path();
        if p.is_dir() {
            if p.file_name().is_some_and(|n| n == "DLC Unlocker") {
                continue;
            }
            walk(&p, out);
        } else {
            out.push(p);
        }
    }
}

/// Read just the header and entry table of a possible bundle file.
fn read_table_prefix(path: &Path) -> Option<Vec<u8>> {
    let mut f = std::fs::File::open(path).ok()?;
    let mut head = vec![0u8; HEADER_LEN];
    f.read_exact(&mut head).ok()?;
    if &head[..4] != b"bnd2" {
        return None;
    }
    let u32_at = |o: usize| u32::from_le_bytes(head[o..o + 4].try_into().unwrap()) as usize;
    let (count, off) = (u32_at(0x10), u32_at(0x14));
    let need = off.checked_add(count.checked_mul(ENTRY_LEN)?)?;
    if need > 64 << 20 {
        return None;
    }
    head.resize(need, 0);
    f.read_exact(&mut head[HEADER_LEN..]).ok()?;
    Some(head)
}
