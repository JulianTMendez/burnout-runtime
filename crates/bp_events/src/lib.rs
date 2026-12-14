//! Event framework: the ModeManager / GameMode / ScoringSystem layer of BrnGameState, ported for
//! the Rust runtime. Decomp-derived (D:/recomp/b5-decomp/src/GameSource/GameState/ModeManager),
//! not clean-room.
//!
//! Layering (simulation only; nothing here renders):
//! - [`catalog`]: world data the events are built from (PROGRESSION.DAT events, TRIGGERS.DAT
//!   landmarks, traffic-data junction start grids, street data roads). Parsers live in [`data`].
//! - [`io`]: what the host gives the manager each fixed tick ([`io::Frame`]) and what it gets back
//!   ([`io::Output`]: host [`io::Request`]s plus presentation [`io::Notice`]s).
//! - [`mode`]: the [`mode::GameMode`] trait every event mode implements (BrnGameMode's virtuals).
//! - [`manager`]: [`manager::EventManager`], the lifecycle state machine
//!   (free drive -> setup -> intro -> countdown -> in progress -> outro -> results -> quit).
//! - [`scoring`]: the shared ScoringSystem (timer, racer standings, finish order).
//! - [`route`]: checkpoint / finish-line tracking over landmarks.
//! - [`triggers`]: event-start discovery in free drive.
//! - [`modes`]: Race, Burning Route, Road Rage, Stunt Run, Showtime.
//! - [`road_rules`]: free-drive per-road time and showtime records.
//! - [`results`]: ranks, medals and progression hooks.
pub mod balance;
pub mod catalog;
pub mod data;
pub mod io;
pub mod manager;
pub mod mode;
pub mod modes;
pub mod results;
pub mod road_rules;
pub mod route;
pub mod scoring;
pub mod triggers;

pub use catalog::Catalog;
pub use io::{CarSnapshot, Controls, Frame, Notice, Output, Request};
pub use manager::{EventManager, Phase};
pub use mode::{GameMode, ModeKind, Outcome};
