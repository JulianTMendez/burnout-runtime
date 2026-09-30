//! Console + file logging. Keep the returned guard alive for the whole process,
//! or buffered file output is lost on exit.

use std::path::Path;
use tracing_appender::non_blocking::WorkerGuard;
use tracing_subscriber::{fmt, layer::SubscriberExt, util::SubscriberInitExt, EnvFilter};

pub fn init(log_dir: &Path, file_prefix: &str) -> WorkerGuard {
    let _ = std::fs::create_dir_all(log_dir);
    let file = tracing_appender::rolling::never(log_dir, format!("{file_prefix}.log"));
    let (nb, guard) = tracing_appender::non_blocking(file);
    let filter = EnvFilter::try_from_default_env().unwrap_or_else(|_| EnvFilter::new("info,wgpu_hal=warn,wgpu_core=warn,naga=warn"));
    let _ = tracing_subscriber::registry()
        .with(filter)
        .with(fmt::layer().with_writer(std::io::stderr))
        .with(fmt::layer().with_ansi(false).with_writer(nb))
        .try_init();
    guard
}
