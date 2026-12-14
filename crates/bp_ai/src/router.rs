//! `BrnAI::RouteMapModule::ProcessRaceRoute @0x8278C2E0` and the request the
//! `RouteRequestManager::GenerateStandardRouteRequest @0x82791490` builds for it: run the A* to
//! completion (retail runs one pass per frame, up to twelve) and finish the route.
use crate::astar::{AStar, DistanceFunction, Quality, MAX_ITERATIONS};
use crate::data::{AiSection, SectionLookup};
use crate::route::{Route, Status};
use glam::Vec3;

/// `RouteMapModuleIO::RaceRouteRequest`.
#[derive(Debug, Clone)]
pub struct RaceRouteRequest {
    pub start: Vec3,
    /// The destination section's middle (`AISectionsData::GetMiddle`).
    pub end: Vec3,
    pub start_section: u16,
    pub end_section: u16,
    pub quality: Quality,
    pub distance_function: DistanceFunction,
    pub use_ai_shortcuts: bool,
    /// `AISection::mId`s the route must not enter (checkpoint block sections, the section behind).
    pub block_sections: Vec<u32>,
}

impl RaceRouteRequest {
    /// A route to the middle of `end_section` (resolved by [`find_route`]).
    pub fn new(start: Vec3, start_section: u16, end_section: u16) -> Self {
        Self { start, end: Vec3::ZERO, start_section, end_section, quality: Quality::Low, distance_function: DistanceFunction::Euclidean, use_ai_shortcuts: false, block_sections: Vec::new() }
    }
}

/// Run the request to completion. `None` when a section index is out of range.
pub fn find_route(sections: &[AiSection], request: &RaceRouteRequest) -> Option<Route> {
    let end_section = sections.get(request.end_section as usize)?;
    sections.get(request.start_section as usize)?;
    let end = if request.end == Vec3::ZERO { end_section.middle() } else { request.end };
    let mut astar = AStar::new();
    astar.prepare(
        glam::Vec2::new(request.start.x, request.start.z),
        glam::Vec2::new(end.x, end.z),
        request.start_section,
        request.end_section,
        request.quality,
        request.distance_function,
        request.use_ai_shortcuts,
    );
    for id in &request.block_sections {
        astar.add_block_section_id(*id);
    }
    // one pass per frame in retail; the last pass has no node budget so the search always ends
    for _ in 0..MAX_ITERATIONS {
        astar.compute(sections);
        if !astar.is_in_progress() {
            break;
        }
    }
    if astar.is_in_progress() || astar.status() == Status::Uninitialised {
        return None;
    }
    let mut route = Route::default();
    astar.build_route(sections, &mut route);
    route.prepare(0);
    Some(route)
}

/// A route between two world positions: the nearest sections to each are the start and goal
/// (`FindNearestAISection`, as the car's best section and a checkpoint's section are chosen).
pub fn find_route_between(sections: &[AiSection], lookup: &SectionLookup, start: Vec3, end: Vec3, quality: Quality, distance_function: DistanceFunction, block_sections: &[u32]) -> Option<Route> {
    let start_section = lookup.nearest(start)?;
    let end_section = lookup.nearest(end)?;
    if start_section == end_section {
        return None;
    }
    let mut request = RaceRouteRequest::new(start, start_section, end_section);
    request.end = end;
    request.quality = quality;
    request.distance_function = distance_function;
    request.block_sections = block_sections.to_vec();
    find_route(sections, &request)
}
