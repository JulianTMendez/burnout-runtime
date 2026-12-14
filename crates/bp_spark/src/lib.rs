//! The game's native spark system (grinding and crash sparks), ported from the decomp's `GameSource/Effects`.
//!
//! Decomp-derived, like `bp_camera::fx`. The retail tuning comes from the `sparkeffect` collections of
//! `POSTFXVAULT.BIN`; flight, showers and ribbons follow `BrnSparkRenderer` and `EffectsModule`.

pub mod crash;
#[cfg(test)]
mod crash_tests;
pub mod debris;
pub mod params;
pub mod sim;
pub mod simple;

pub use crash::{CarStep, CrashFx, JumpFx, JumpInput, JumpState, JumpWheel, LandingDust, Owner, SmokeLayer, SmokeSurface, WheelSmoke};
pub use debris::{DebrisMesh, Draw as DebrisDraw, DEBRIS_ARRAYS, SHARDS};
pub use params::{load_particle_data, load_spark_params, DebrisParams, ParticleData, SimpleParams, SparkArrayId, SparkParams};
pub use sim::{
    BurstAccumulator, CameraFrame, Ribbon, Rng, ShowerController, ShowerFrame, Spark, SparkArray, SparkSystem, CRASHING, GRINDING_MIN_SPEED,
    JUMP_SPARKS, MIN_EFFECT_SCALE, SHOWTIME_BOUNCE, VEHICLE_GRINDING, WORLD_GRINDING,
};
pub use simple::{Batch, Quad, QuadCamera, SimpleSystem};

#[cfg(test)]
mod retail {
    use super::*;

    /// The retail vault, when the game is installed: the four collections resolve and carry the known values.
    #[test]
    fn retail_spark_collections_resolve() {
        let Ok(data) = std::fs::read(r"D:\Games\Burnout Paradise\POSTFX\POSTFXVAULT.BIN") else { return };
        let p = load_spark_params(&data).expect("four sparkeffect collections");
        for (i, q) in p.iter().enumerate() {
            println!("array {i}: {q:?}");
        }
        assert!((p[0].gravity + 9.81).abs() < 1e-3, "{:?}", p[0]);
        assert!((p[0].radius - 0.02).abs() < 1e-4);
        assert!((p[0].bounce - 0.5).abs() < 1e-4);
        assert!((p[0].motion_blur_time - 0.025).abs() < 1e-4);
        assert!((p[0].lifetimes[0] - 0.2).abs() < 1e-4 && (p[0].lifetimes[1] - 0.1).abs() < 1e-4, "{:?}", p[0].lifetimes);
        // The four collections are distinct assets, not one repeated.
        assert!(p.iter().any(|q| q.lifetimes != p[0].lifetimes) || p.iter().any(|q| q.colours != p[0].colours), "{p:?}");
    }

    #[test]
    fn retail_sparks_fly_from_a_sustained_scrape() {
        let Ok(data) = std::fs::read(r"D:\Games\Burnout Paradise\POSTFX\POSTFXVAULT.BIN") else { return };
        let mut s = SparkSystem::new(load_spark_params(&data).unwrap(), 0xC0FFEE);
        let point = glam::Vec3::new(2039.9955, 1.2029979, -1059.9574);
        let velocity = glam::Vec3::new(0.0002, -0.58, 29.99);
        let mut most = 0;
        for _ in 0..90 {
            s.update(1.0 / 60.0);
            s.world_grinding(1.0 / 60.0, point, glam::Vec3::Y, velocity, 1.0, point.y);
            most = most.max(s.live());
        }
        assert!(most > 20, "most alive {most}, at the end {}", s.live());
    }
}
