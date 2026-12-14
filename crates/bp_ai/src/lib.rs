//! `BrnAI`: the retail race AI (b5-decomp `GameSource/World/AI/`). Built in layers, each a port of
//! one retail subsystem and testable without a game:
//!
//! 1. [`data`]: `AISectionsData` (AI.DAT) sections and portals, the section lookup.
//! 2. [`hng`] / [`racing_line`]: the hard no-go map and the racing line (hermite centre line
//!    through the route's sections).
//! 3. [`steering_fan`]: the 17-ray fan that turns the racing line, the hard no-go map and nearby
//!    traffic into a driving target.
//! 4. [`driver`]: the `AIDriver`: PID steering to the fan's target, desired speed, accelerator,
//!    brake and boost, stuck/turn-around behaviours.
//! 5. [`route`] / [`astar`] / [`router`]: `Route`, `AStar` and the `RouteMapModule` race-route
//!    service: the section/portal path from a car to its checkpoint.
//!
//! Later layers (racing line, steering fan, driver controls, aggression) build on these.
pub mod aggression;
pub mod astar;
pub mod buzz_by;
pub mod data;
pub mod driver;
pub mod hng;
pub mod module;
pub mod racing_line;
pub mod route;
pub mod placement;
pub mod reset;
pub mod router;
pub mod steering_fan;
pub mod marked_man;
pub mod rivals;

pub use data::{AiSection, BoundaryLine, Portal, SectionLookup};
