//! Runtime configuration (`burnout-runtime.toml` in the working dir).
//! Precedence: CLI flag > env `BP_GAME_DIR` > config file > auto-detect.

use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};

#[derive(Debug, Default, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct Config {
    pub game_dir: Option<PathBuf>,
    pub log_dir: Option<PathBuf>,
}

impl Config {
    pub const FILE_NAME: &'static str = "burnout-runtime.toml";

    pub fn load(path: &Path) -> Config {
        match std::fs::read_to_string(path) {
            Ok(s) => toml::from_str(&s).unwrap_or_else(|e| {
                tracing::warn!("ignoring malformed {}: {e}", path.display());
                Config::default()
            }),
            Err(_) => Config::default(),
        }
    }

    pub fn load_default() -> Config {
        Self::load(Path::new(Self::FILE_NAME))
    }
}
