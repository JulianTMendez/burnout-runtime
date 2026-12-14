//! Most Wanted (2005)-style police pursuits for the Burnout Paradise runtime.
//!
//! Behaviour is transcribed from the NFS Most Wanted decompilation (dbalatoni13/nfsmw, GC
//! `GOWE69`; paths below are relative to its `src/Speed/Indep/Src/`) and tuned from the user's own
//! `GLOBAL/ATTRIBUTES.BIN` (see `docs/police-ai/REVERSE_ENGINEERING.md`). No MW code or data is
//! shipped: the tuning is read from the user's file at start-up, with a labelled DESIGN fallback.
//!
//! Every module is pure logic over the plain types in [`types`]: no renderer, no physics, no
//! viewer. The host (`viewer::police`) feeds it perpetrator/unit snapshots each fixed tick and
//! drives real `vehicle_sim` cars with the [`types::UnitOrder`]s it returns.
//!
//! Layers (MW analogue in brackets):
//! - [`tuning`]: per-heat parameters (`pursuitlevels` / `pursuitsupport` / `pursuitescalation`)
//!   and the `ATTRIBUTES.BIN` vault reader.
//! - [`heat`]: `HeatManager` (heat rises by `dT / TimePerHeatLevel`, `AIPursuit::OnTask`).
//! - [`perception`]: `PursuitPerception` (line of sight, last known position, evade meter).
//! - [`bust`]: `BustManager` (`mBustedTimer`, `kBustedTimeout`, `kBustedCopDistance`).
//! - [`bounty`]: cost to state (`AIPursuit::CalcTotalCostToState`).
//! - [`state`]: the pursuit state machine (IDLE → … → ESCAPED / BUSTED).
//! - [`road`]: `RoadGraph`, the AI-section network queries police need (`WRoadNav` stand-in).
//! - [`planner`]: `PoliceGoalPlanner` (formations: PIT, BOX_IN, ROLLING_BLOCK, FOLLOW, HERD,
//!   STAGGER_FOLLOW; `AIPursuit::InitFormation` / `AssignClosestOffsets`).
//! - [`unit`]: `PoliceVehicleAI` (one cop: goal → steering target, speed, aggression; recovery).
//! - [`dispatch`]: `PoliceDispatch` (`AICopManager` spawn ring, `CopRequest`, backup).
//! - [`roadblock`]: `RoadblockManager` (`AICopManager::CreateRoadBlock`, `AIRoadBlock`, spikes).
//! - [`director`]: `PursuitDirector`, which owns all of the above and runs one tick.
pub mod bounty;
pub mod bust;
pub mod career;
pub mod director;
pub mod dispatch;
pub mod heat;
pub mod perception;
pub mod planner;
pub mod rng;
pub mod road;
pub mod road_build;
pub mod roadblock;
pub mod state;
pub mod support;
pub mod trail;
pub mod tuning;
pub mod types;
pub mod unit;

pub use types::*;
