//! Platform services: config, logging, install discovery, fixed-step clock.
//! No Windows-only APIs; everything here must build on Linux and Android.

pub mod alloc_count;
pub mod clock;
pub mod config;
pub mod install;
pub mod logging;
