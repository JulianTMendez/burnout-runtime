//! Desktop launcher (Phase 0): logging, config, game-path detection, window,
//! wgpu clear pass, deterministic fixed-step simulation loop.

use anyhow::Result;
use clap::Parser;
use platform::{clock::FixedClock, config::Config, install, logging};
use renderer::Renderer;
use std::{path::PathBuf, sync::Arc, time::Instant};
use winit::{
    application::ApplicationHandler,
    event::WindowEvent,
    event_loop::{ActiveEventLoop, ControlFlow, EventLoop},
    window::{Window, WindowId},
};

#[derive(Parser, Debug)]
#[command(name = "burnout_runtime", about = "Clean-room Burnout Paradise runtime")]
struct Cli {
    /// Game install directory (overrides BP_GAME_DIR, config file, auto-detect)
    #[arg(long)]
    game_dir: Option<PathBuf>,
    /// Simulation rate in Hz (placeholder until the original's rate is measured)
    #[arg(long, default_value_t = platform::clock::DEFAULT_SIM_HZ)]
    sim_hz: u32,
    /// Deterministic mode: exactly one sim step per rendered frame, wall clock ignored
    #[arg(long)]
    fixed_dt: bool,
    /// Exit after this many rendered frames (smoke tests)
    #[arg(long)]
    frames: Option<u64>,
    /// Log directory
    #[arg(long, default_value = "logs")]
    log_dir: PathBuf,
}

struct App {
    cli: Cli,
    window: Option<Arc<Window>>,
    renderer: Option<Renderer>,
    clock: FixedClock,
    last: Instant,
    frames: u64,
    error: Option<anyhow::Error>,
}

impl ApplicationHandler for App {
    fn resumed(&mut self, el: &ActiveEventLoop) {
        if self.window.is_some() {
            return;
        }
        let attrs = Window::default_attributes().with_title("Burnout Runtime");
        let res = el
            .create_window(attrs)
            .map_err(anyhow::Error::from)
            .and_then(|w| {
                let w = Arc::new(w);
                let r = Renderer::new(w.clone())?;
                Ok((w, r))
            });
        match res {
            Ok((w, r)) => {
                self.window = Some(w);
                self.renderer = Some(r);
                self.last = Instant::now();
            }
            Err(e) => {
                self.error = Some(e);
                el.exit();
            }
        }
    }

    fn window_event(&mut self, el: &ActiveEventLoop, _id: WindowId, ev: WindowEvent) {
        match ev {
            WindowEvent::CloseRequested => el.exit(),
            WindowEvent::Resized(s) => {
                if let Some(r) = &mut self.renderer {
                    r.resize(s.width, s.height);
                }
            }
            WindowEvent::RedrawRequested => {
                let now = Instant::now();
                let dt = now - self.last;
                self.last = now;
                let ticks = if self.cli.fixed_dt {
                    self.clock.advance(self.clock.step())
                } else {
                    self.clock.advance(dt)
                };
                // Simulation would step `ticks` times here.
                let _ = ticks;
                let t = self.clock.tick_count() as f64 / self.cli.sim_hz as f64;
                if let Some(r) = &mut self.renderer {
                    r.render_clear([0.05, 0.08 + 0.05 * (t * 0.5).sin().abs(), 0.15]);
                }
                self.frames += 1;
                if self.frames % 300 == 0 {
                    tracing::debug!("frame {} tick {}", self.frames, self.clock.tick_count());
                }
                if self.cli.frames.is_some_and(|n| self.frames >= n) {
                    tracing::info!(
                        "exiting after {} frames, {} sim ticks",
                        self.frames,
                        self.clock.tick_count()
                    );
                    el.exit();
                } else if let Some(w) = &self.window {
                    w.request_redraw();
                }
            }
            _ => {}
        }
    }
}

fn main() -> Result<()> {
    let cli = Cli::parse();
    let cfg = Config::load_default();
    let _log = logging::init(cfg.log_dir.as_deref().unwrap_or(&cli.log_dir), "burnout_runtime");

    let explicit = cli.game_dir.clone().or(cfg.game_dir.clone());
    match install::detect(explicit.as_deref()) {
        Some(root) => match install::scan(&root) {
            Ok(i) => tracing::info!(
                "game install: {} ({} files, {} bundles, exe sha256 {}, {:?})",
                i.root.display(),
                i.file_count,
                i.bundle_count,
                i.exe_sha256,
                i.version
            ),
            Err(e) => tracing::warn!("game install unusable: {e}"),
        },
        None => tracing::warn!("no Burnout Paradise install found (set --game-dir or BP_GAME_DIR)"),
    }

    let event_loop = EventLoop::new()?;
    event_loop.set_control_flow(ControlFlow::Poll);
    let mut app = App {
        clock: FixedClock::new(cli.sim_hz),
        cli,
        window: None,
        renderer: None,
        last: Instant::now(),
        frames: 0,
        error: None,
    };
    event_loop.run_app(&mut app)?;
    match app.error {
        Some(e) => Err(e),
        None => Ok(()),
    }
}
