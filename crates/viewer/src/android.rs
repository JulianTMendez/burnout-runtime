//! Android entry: the driving mode with the touch buttons, reading the game files from `/sdcard/BurnoutRuntime/`.
//! Files `adb push`ed into the app's own `Android/data` folder belong to the shell and the app may not read them, so
//! the data lives in a plain folder and the app needs "All files access" (`MANAGE_EXTERNAL_STORAGE`), granted with
//! `adb shell appops set --uid dev.burnout.runtime MANAGE_EXTERNAL_STORAGE allow`.
//!
//! - `game/`         a copy of the install (the folder that holds `BurnoutParadise.exe`; the exe itself is not needed)
//! - `shader_cache/` the translated retail shaders (`bp-shaders build` on the desktop)
//! - `args.txt`      optional extra command-line arguments, whitespace separated (e.g. `--quality high` or
//!                   `--draw-distance 300`); they override the defaults below, so this is where settings persist
//!
//! The log goes to logcat under the tag `burnout` and to `logs/` in the app's external files directory, with
//! `perf.csv` (one line of frame statistics a second, see perf.rs) next to it.

use crate::{quality, run_cli, Cli};
use clap::Parser;
use std::path::PathBuf;
use tracing_subscriber::{layer::SubscriberExt, util::SubscriberInitExt, EnvFilter};
use winit::event_loop::EventLoop;
use winit::platform::android::{activity::AndroidApp, EventLoopBuilderExtAndroid};

/// Where the game files, the shader cache and `args.txt` are.
const DATA_DIR: &str = "/sdcard/BurnoutRuntime";

/// GPU memory the world streamer may hold on a phone unless `BP_GPU_BUDGET_MB` says otherwise.
const PHONE_GPU_BUDGET_MB: &str = "768";

/// Bundle file bytes the asset loader may keep in RAM on a phone (the desktop keeps up to 768 MB).
const PHONE_ASSET_CACHE_MB: &str = "96";

pub fn main(app: AndroidApp) {
    let base = PathBuf::from(DATA_DIR);
    // SAFETY: set before starting our audio and renderer workers.
    unsafe {
        std::env::set_var("BP_AUDIO_CACHE", base.join("audio-v1"));
        if let Some(path) = app.internal_data_path() {
            std::env::set_var("BP_WORLD_PROFILE", path.join("world-profile.json"));
        }
    }

    let log_dir = app
        .external_data_path()
        .unwrap_or_else(|| base.clone())
        .join("logs");
    let _ = std::fs::create_dir_all(&log_dir);
    let file = tracing_appender::rolling::never(&log_dir, "bp_viewer.log");
    let (nb, _guard) = tracing_appender::non_blocking(file);
    let _ = tracing_subscriber::registry()
        .with(EnvFilter::new(
            "info,wgpu_hal=warn,wgpu_core=warn,naga=warn",
        ))
        .with(paranoid_android::layer("burnout").with_ansi(false))
        .with(
            tracing_subscriber::fmt::layer()
                .with_ansi(false)
                .with_writer(nb),
        )
        .try_init();
    std::panic::set_hook(Box::new(|info| tracing::error!("panic: {info}")));
    if std::env::var_os("BP_ASSET_CACHE_MB").is_none() {
        // SAFETY: set before any other thread of ours reads the environment
        unsafe { std::env::set_var("BP_ASSET_CACHE_MB", PHONE_ASSET_CACHE_MB) };
    }
    if std::env::var_os("BP_GPU_BUDGET_MB").is_none() {
        // SAFETY: set before any other thread of ours reads the environment
        unsafe { std::env::set_var("BP_GPU_BUDGET_MB", PHONE_GPU_BUDGET_MB) };
    }

    // Phone defaults: the `medium` preset (a 60 fps cap, 75% dynamic resolution, half-size shadow map, one
    // reflection face a frame, shorter prop / traffic ranges and earlier LODs; see quality.rs) and the quality
    // governor for sustained play. args.txt can name another preset or override any of it.
    let mut args: Vec<String> = [
        "burnout_runtime",
        "--world",
        "--drop-car",
        "--touch",
        "--quality",
        "medium",
        "--auto-quality",
    ]
    .map(String::from)
    .to_vec();
    args.push("--game-dir".into());
    args.push(base.join("game").display().to_string());
    args.push("--shader-cache".into());
    args.push(base.join("shader_cache").display().to_string());
    if let Ok(extra) = std::fs::read_to_string(base.join("args.txt")) {
        args.extend(extra.split_whitespace().map(String::from));
    }
    let args = match quality::expand_preset(args) {
        Ok(a) => a,
        Err(e) => {
            tracing::error!("bad arguments: {e}");
            return;
        }
    };
    tracing::info!(
        "data directory {}; arguments {:?}",
        base.display(),
        &args[1..]
    );
    let mut cli = match Cli::try_parse_from(&args) {
        Ok(c) => c,
        Err(e) => {
            tracing::error!("bad arguments: {e}");
            return;
        }
    };
    // Keep the Android build clean of debug HUDs and wireframe/lighting overlays.
    cli.perf_overlay = false;
    cli.police_overlay = false;
    cli.collision = false;
    cli.collision_only = false;
    cli.light_debug = 0;
    let game_dir = cli.game_dir.clone();
    if let Err(e) = run_cli(cli, game_dir, move || {
        EventLoop::builder().with_android_app(app).build()
    }) {
        tracing::error!("{e:#}");
    }
}
