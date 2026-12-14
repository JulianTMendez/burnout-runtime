//! `--city-overrides`: the kept area of a reduced retail world. Loaders and spawners that place world-space
//! things (traffic, events) skip what lies outside it. Unset (the default) everything is kept, so the full
//! map is unchanged. Lives here because every data crate depends on `assets`; set by `bp_world::city`.

use std::sync::OnceLock;

type Test = Box<dyn Fn(f32, f32) -> bool + Send + Sync>;
static AREA: OnceLock<Test> = OnceLock::new();

/// Set once, before any world data is loaded.
pub fn set(test: impl Fn(f32, f32) -> bool + Send + Sync + 'static) {
    let _ = AREA.set(Box::new(test));
}

pub fn active() -> bool {
    AREA.get().is_some()
}

/// Whether world position (x, z) is in the kept area (always true when no area is set).
pub fn kept(x: f32, z: f32) -> bool {
    AREA.get().is_none_or(|t| t(x, z))
}
