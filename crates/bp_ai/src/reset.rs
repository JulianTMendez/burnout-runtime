//! Reset on track (`ResetOnTrack/BrnResetOnTrackManager*.cpp`): the road pose a stuck or wrecked
//! rival is put back on.
//!
//! Ported: the per-car reset section (`UpdateResetOnTrackSectionUsingRoute @0x82768...`,
//! `...UsingCurrentSection @0x82786338`), `ComputeNearestPositionInSegment @0x82768908`,
//! `ComputeAISectionWidth @0x82778250`, `ComputeInitialCoordinatesStandard @0x82783DD8` (reset type
//! 1, the one the stuck sweep and the crash exit use) and the stuck sweep's request constants
//! (`AIModule::ProcessRequestInterface`).
//!
//! Not ported: the other six placement strategies (they place relative to the player: grid,
//! behind/ahead of the player, side turnings, away), `AvoidObstacles` (the sideways sweep that
//! clears hard no-go lines, recent resets and nearby cars), the section reset pairs
//! (`mpaSectionResetPairs`, which the AI.DAT parser does not read yet) and the request queue (the
//! host resolves one rival's request directly).
use crate::data::{AiSection, SectionLookup};
use crate::route::Route;
use glam::{Vec2, Vec3};

/// `muResetOnTrackSectionIndex` and the two portals of the pair the car is reset across
/// (`AICar::UpdateResetOnTrackSection`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ResetSection {
    pub section: u16,
    pub start_portal: u8,
    pub end_portal: u8,
}

/// Section flags `ResetOnTrackManager` tests (`mx8Flags`): 0x02/0x04 mark sections a car is not
/// reset into, 0x08 a section whose reset position is shifted off the centre.
const FLAGS_NOT_RESETTABLE: u8 = 0x06;
const FLAG_OFFSET_RESET: u8 = 0x08;
/// `ComputeInitialCoordinatesStandard`: a reset farther than this (squared, metres) from the car's
/// last good position is refused (stale section).
const MAX_RESET_DISTANCE_SQUARED: f32 = 40_000.0;
/// Fraction of the section width a `FLAG_OFFSET_RESET` section shifts the pose by.
const OFFSET_WIDTH_FRACTION: f32 = 0.3;

/// Stuck-sweep request (`AIModule::ProcessRequestInterface`): speed (m/s) and distance by race style.
pub const STUCK_RESET_SPEED_RACE: f32 = 120.0 * 0.44704;
pub const STUCK_RESET_SPEED_DEFAULT: f32 = 60.0 * 0.44704;
pub const STUCK_RESET_DISTANCE_RACE: f32 = 5.0;

/// `UpdateResetOnTrackSectionUsingRoute` for a non-player car: the pair is the portal the route
/// entered the current node's section by and the one it leaves through.
pub fn section_from_route(sections: &[AiSection], route: &Route, next_node: usize) -> Option<ResetSection> {
    let nodes = route.nodes();
    if nodes.len() < 2 {
        return None;
    }
    let index = if next_node == 0 { 1 } else { next_node };
    let (previous, current) = (nodes.get(index - 1)?, nodes.get(index)?);
    let section = sections.get(current.section as usize)?;
    if section.portals.len() < 2 || section.flags & FLAGS_NOT_RESETTABLE != 0 {
        return None;
    }
    let end = current.portal;
    let start = section.portals.iter().position(|p| p.link_section == previous.section)? as u8;
    (start != end && (end as usize) < section.portals.len()).then_some(ResetSection { section: current.section, start_portal: start, end_portal: end })
}

/// `UpdateResetOnTrackSectionUsingCurrentSection` (without the section reset pairs): the section the
/// car is in, its two portals toward usable neighbours, ordered along the car's velocity direction.
pub fn section_from_current(sections: &[AiSection], best_section: u16, velocity_direction: Vec3, in_showtime: bool) -> Option<ResetSection> {
    let section = sections.get(best_section as usize)?;
    let mut good = Vec::new();
    for (p, portal) in section.portals.iter().enumerate() {
        let linked = sections.get(portal.link_section as usize)?;
        if !linked.unsuitable_for_lookup() || section.unsuitable_for_lookup() || in_showtime {
            good.push(p as u8);
        }
    }
    if !(good.len() == 2 && (in_showtime || section.flags & FLAGS_NOT_RESETTABLE == 0)) {
        return None;
    }
    let (first, second) = (good[0], good[1]);
    let along = section.portals[second as usize].position - section.portals[first as usize].position;
    Some(if along.dot(velocity_direction) > 0.0 {
        ResetSection { section: best_section, start_portal: first, end_portal: second }
    } else {
        ResetSection { section: best_section, start_portal: second, end_portal: first }
    })
}

/// `ComputeNearestPositionInSegment`: the nearest point to `position` on the finite segment.
pub fn nearest_position_in_segment(position: Vec3, start: Vec3, end: Vec3) -> Vec3 {
    let segment = end - start;
    let length_squared = segment.length_squared();
    if length_squared < 1.5258789e-5 {
        return start;
    }
    let direction = segment / length_squared.sqrt();
    let distance = direction.dot(position - start);
    // an unordered (NaN) distance answers the start, as the retail compare does
    if !(distance > 0.0) {
        return start;
    }
    if distance * distance >= length_squared {
        return end;
    }
    start + direction * distance
}

/// `ComputeAISectionWidth`: the mean length of the pair of opposite footprint edges across `direction`.
pub fn section_width(section: &AiSection, direction: Vec2) -> f32 {
    let c = &section.corners;
    let (a, b) = (c[1] - c[0], c[2] - c[1]);
    let (la, lb) = (a.length(), b.length());
    let da = (direction.dot(a) / la).abs();
    let db = (direction.dot(b) / lb).abs();
    if da > db {
        0.5 * (lb + (c[0] - c[3]).length())
    } else {
        0.5 * (la + (c[3] - c[2]).length())
    }
}

/// A road pose to put a car on.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ResetPose {
    pub section: u16,
    pub position: Vec3,
    pub direction: Vec3,
}

/// `ComputeInitialCoordinatesStandard`: project the car's last good position onto the reset
/// section's portal segment, face along the segment's start-to-end direction, shift off-centre
/// sections by 30% of their width, and refuse a pose more than 200 m from the last good position.
pub fn compute_initial_coordinates(sections: &[AiSection], reset: ResetSection, last_good: Vec3) -> Option<ResetPose> {
    let section = sections.get(reset.section as usize)?;
    let start = section.portals.get(reset.start_portal as usize)?.position;
    let end = section.portals.get(reset.end_portal as usize)?.position;
    let along = end - start;
    if along.length_squared() < 1.5258789e-5 {
        return None;
    }
    let direction = along.normalize();
    let mut position = nearest_position_in_segment(last_good, start, end);
    if section.flags & FLAG_OFFSET_RESET != 0 {
        let width = section_width(section, Vec2::new(direction.x, direction.z));
        // Cross(direction, up)
        let side = Vec3::new(0.0, 1.0, 0.0).cross(direction) * -1.0;
        position += side * (OFFSET_WIDTH_FRACTION * width);
    }
    let delta = last_good - position;
    if delta.x * delta.x + delta.z * delta.z > MAX_RESET_DISTANCE_SQUARED {
        return None;
    }
    Some(ResetPose { section: reset.section, position, direction })
}

/// Speed the player's crash exit puts the car back on the road at, engine running, offline:
/// `KF_RESET_ON_TRACK_SPEED` = 0.44704 * 50.0 (`RaceCarEntityModule::ProcessRaceCarCrashCompleteEvents`
/// @0x822F3FE0 reads `flt_82FAD720` at 0x822F4440..0x822F4478; BrnRaceCarEntityModule_CrashExit.cpp:102).
/// Online the original uses 75 mph (`flt_82FAD8C0`); the host is offline only.
pub const PLAYER_CRASH_RESET_SPEED: f32 = 0.44704 * 50.0;

/// The player's reset state the AI keeps for a car: the reset pair of the section it was last
/// validly on (`AICar::muResetOnTrackSectionIndex` and its start/end portals) and its last good
/// position (`AICar::GetLastGoodPosition`). Fed while the car drives, read when a crash exit asks
/// for a reset.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct PlayerResetTrack {
    section: Option<ResetSection>,
    last_good: Vec3,
}

impl PlayerResetTrack {
    /// `UpdateResetOnTrackSectionUsingCurrentSection` for the player: the section nearest the car
    /// and its pair of portals ordered along `velocity_direction`. A car on no usable section keeps
    /// the pair it had (the one it was last validly on). Returns whether this sample found one.
    /// HOST: the original's per-frame caller is not decoded; the host calls this on its drive sample.
    pub fn observe(&mut self, sections: &[AiSection], lookup: &SectionLookup, position: Vec3, velocity_direction: Vec3) -> bool {
        let Some(best) = lookup.nearest(position) else { return false };
        self.observe_section(sections, best, position, velocity_direction)
    }

    /// As `observe`, with the section the car stands on already known: the console's own source, the
    /// AI section index carried by the ground's collision tag (`ActiveRaceCar::SetAISection(
    /// TagAISectionIndex(mAboveGroundTestResult.mCollisionTag))`, BrnRaceCarEntityModule_ResetOnTrack.cpp:177,
    /// `CollisionTag::GetAISectionIndex` = group tag & 0x7FFF). Unlike the 2D nearest-section search it
    /// cannot pick a road on another level.
    pub fn observe_section(&mut self, sections: &[AiSection], section: u16, position: Vec3, velocity_direction: Vec3) -> bool {
        if usize::from(section) >= sections.len() {
            return false;
        }
        let Some(pair) = section_from_current(sections, section, velocity_direction, false) else { return false };
        self.section = Some(pair);
        self.last_good = position;
        true
    }

    /// The reset pair the car would be put back on, if it has one.
    pub fn section(&self) -> Option<ResetSection> {
        self.section
    }

    /// Reset type 1 (`E_RESET_TYPE_STANDARD`) for the player: `ComputeInitialCoordinatesStandard`
    /// from the remembered pair, then `AvoidObstacles` (`ResetOnTrackManager::ComputeResetOnTrack`
    /// -> `AvoidObstacles @0x827941E0`). No other car is passed to the sweep: the host has no
    /// nearby-vehicle set for the player here (UNCERTAIN: the original sweeps the AI's car list).
    pub fn standard_pose(&self, sections: &[AiSection], manager: &ResetManager, speed: f32) -> Option<ResetPose> {
        let pose = compute_initial_coordinates(sections, self.section?, self.last_good)?;
        let request = ResetRequest { race_start: false, standard: true, speed, nearby: None };
        Some(manager.avoid_obstacles(sections, pose, &request))
    }
}

/// `LineTestSectionHNG @BrnHNGTest.cpp`: does the segment cross any of the section's no-go lines.
pub fn line_test_section_hng(section: &AiSection, start: Vec2, end: Vec2) -> bool {
    section.no_go_lines.iter().any(|line| match crate::racing_line::intersection_parameters(start, end, line.start, line.end) {
        Some((along_edge, along_segment)) => (0.0..=1.0).contains(&along_edge) && (0.0..=1.0).contains(&along_segment),
        None => false,
    })
}

/// `AISection::PassesThrough`: the segment starts, ends or crosses inside the section's footprint.
fn passes_through(section: &AiSection, start: Vec2, end: Vec2) -> bool {
    if section.is_inside(start) || section.is_inside(end) {
        return true;
    }
    (0..4).any(|i| {
        let (a, b) = (section.corners[i], section.corners[(i + 1) % 4]);
        crate::racing_line::intersection_parameters(start, end, a, b).is_some_and(|(s, t)| (0.0..=1.0).contains(&s) && (0.0..=1.0).contains(&t))
    })
}

/// `TestSectionHNG @0x82785F90`: the section's own no-go lines, then (if clear) those of each linked
/// section the segment passes through. The linked result is *assigned*, as retail does.
pub fn test_section_hng(sections: &[AiSection], section: &AiSection, start: Vec2, end: Vec2) -> bool {
    let mut hit = line_test_section_hng(section, start, end);
    for portal in &section.portals {
        if hit {
            break;
        }
        let Some(linked) = sections.get(portal.link_section as usize) else { continue };
        if passes_through(linked, start, end) {
            hit = line_test_section_hng(linked, start, end);
        }
    }
    hit
}

/// `KF_TOO_CLOSE_TOO_TRAFFIC`: a vehicle farther than this from a tested line is ignored.
const TOO_CLOSE_TO_TRAFFIC: f32 = 5.0;
/// A nearby vehicle's footprint for `LineTestTrafficHNG` (retail keeps four HNG lines per vehicle;
/// the host's nearby set has no heading, so the box follows the velocity, else the world axes).
const VEHICLE_HALF_WIDTH: f32 = 1.0;
const VEHICLE_HALF_LENGTH: f32 = 2.2;

/// `LineTestTrafficHNG @0x8277A878`.
pub fn line_test_traffic_hng(nearby: &[crate::steering_fan::NearbyVehicle], start: Vec2, end: Vec2) -> bool {
    let b = end - start;
    for v in nearby {
        // nearest point on the (clamped) segment, as DistancePointToLine reports it
        let len2 = b.length_squared();
        let t = if len2 > 0.0 { ((v.centre - start).dot(b) / len2).clamp(0.0, 1.0) } else { 0.0 };
        let on_line = start + b * t;
        if !((v.centre - on_line).length() < TOO_CLOSE_TO_TRAFFIC) {
            continue;
        }
        if !((on_line - start).dot(b) > 0.0) || !((on_line - end).dot(b) < 0.0) {
            continue;
        }
        let forward = if v.velocity.length_squared() > 1.0 { v.velocity.normalize() } else { Vec2::Y };
        let side = Vec2::new(forward.y, -forward.x);
        let corner = |l: f32, w: f32| v.centre + forward * (l * VEHICLE_HALF_LENGTH) + side * (w * VEHICLE_HALF_WIDTH);
        let corners = [corner(1.0, 1.0), corner(1.0, -1.0), corner(-1.0, -1.0), corner(-1.0, 1.0)];
        for i in 0..4 {
            let (c, d) = (corners[i], corners[(i + 1) % 4]);
            let (dc, denominator) = (d - c, (d - c).y * b.x - (d - c).x * b.y);
            if denominator == 0.0 {
                continue;
            }
            let r = (((start.y - c.y) * dc.x) - ((start.x - c.x) * dc.y)) / denominator;
            if !(0.0..=1.0).contains(&r) {
                continue;
            }
            let s = (((start.y - c.y) * b.x) - ((start.x - c.x) * b.y)) / denominator;
            if (0.0..=1.0).contains(&s) {
                return true;
            }
        }
    }
    false
}

/// `TestCarHNG @0x82790BD8`: a look-ahead line (`speed + 6` m) and a 2.5 m line across the nose
/// (4.5 m ahead) against the section's no-go lines and, when given, the nearby vehicles.
pub fn test_car_hng(sections: &[AiSection], section: &AiSection, nearby: Option<&[crate::steering_fan::NearbyVehicle]>, position: Vec2, direction: Vec2, speed: f32) -> bool {
    let front = position + direction * (speed + 6.0);
    let middle = position + direction * 4.5;
    let half = Vec2::new(direction.y * 2.5, -direction.x * 2.5) * 0.5;
    let (across_start, across_end) = (middle + half, middle - half);
    if test_section_hng(sections, section, position, front) || test_section_hng(sections, section, across_start, across_end) {
        return true;
    }
    match nearby {
        None => false,
        Some(n) => line_test_traffic_hng(n, position, front) || line_test_traffic_hng(n, across_start, across_end),
    }
}

/// `mRecentResets`: the 8 most recent reset positions, dropped when the newest is over 3 s old.
const RECENT_RESETS: usize = 8;
const RECENT_RESET_SEPARATION_SQUARED: f32 = 36.0;
const RECENT_RESET_MAX_AGE: f32 = 3.0;
const SWEEP_MAX_ATTEMPTS: i32 = 3;
const SWEEP_DISTANCE: f32 = 2.0;

/// What `ResetOnTrackManager` keeps between requests that `AvoidObstacles` reads.
#[derive(Debug, Clone, Default)]
pub struct ResetManager {
    recent: std::collections::VecDeque<(Vec3, f32)>,
    /// `miResetCount`.
    pub reset_count: i32,
}

/// The facts about the car being placed that `AvoidObstacles` reads.
pub struct ResetRequest<'a> {
    /// `E_RESET_TYPE_BEHIND_PLAYER_RACE_START` (type 6) skips the recent-reset test.
    pub race_start: bool,
    /// Reset type 1 keeps its pose when the sweep finds nothing; the others take the spread shove.
    pub standard: bool,
    pub speed: f32,
    pub nearby: Option<&'a [crate::steering_fan::NearbyVehicle]>,
}

impl ResetManager {
    /// `Update`'s ring ageing: when the newest entry is over 3 s old the oldest is dropped.
    pub fn age(&mut self, time: f32) {
        if self.recent.back().is_some_and(|&(_, t)| time - t > RECENT_RESET_MAX_AGE) {
            self.recent.pop_front();
        }
    }
    /// `TestRecentResets`.
    pub fn test_recent_resets(&self, position: Vec3) -> bool {
        self.recent.iter().any(|&(p, _)| RECENT_RESET_SEPARATION_SQUARED > (position - p).length_squared())
    }
    /// `ProcessResetOnTrackRequest`'s success arm: remember the placed pose in `mRecentResets` and
    /// count the reset (`++miResetCount` runs after both arms, see [`Self::count_failed_request`]).
    pub fn push(&mut self, position: Vec3, time: f32) {
        if self.recent.len() == RECENT_RESETS {
            self.recent.pop_front();
        }
        self.recent.push_back((position, time));
        self.reset_count += 1;
    }
    /// `ProcessResetOnTrackRequest`'s failure arm: the request is still counted (`++miResetCount`, the
    /// same increment the success arm reaches, BrnResetOnTrackManager.cpp ProcessResetOnTrackRequest
    /// tail), but no recent reset is recorded, since nothing was placed.
    pub fn count_failed_request(&mut self) {
        self.reset_count += 1;
    }

    /// `AvoidObstacles @0x827941E0`: sweep the pose sideways (2, 4, 6 m, both sides, the side
    /// `Cross(up, direction)` negated first) until it clears the no-go lines, recent resets and
    /// nearby cars. Returns the (possibly shifted) pose.
    pub fn avoid_obstacles(&self, sections: &[AiSection], pose: ResetPose, request: &ResetRequest) -> ResetPose {
        let Some(section) = sections.get(pose.section as usize) else { return pose };
        let position2d = Vec2::new(pose.position.x, pose.position.z);
        let direction2d = Vec2::new(pose.direction.x, pose.direction.z).normalize_or_zero();
        // Cross(worldUp, direction) == (direction.z, 0, -direction.x)
        let lateral = Vec3::new(pose.direction.z, 0.0, -pose.direction.x);
        let test_car = |p: Vec2| test_car_hng(sections, section, request.nearby, p, direction2d, request.speed);
        let need_sweep = test_car(position2d) || (self.test_recent_resets(pose.position) && !request.race_start);
        if !need_sweep {
            return pose;
        }
        let laterals = [-lateral, lateral];
        let mut blocked = [false; 2];
        for attempt in 1..=SWEEP_MAX_ATTEMPTS {
            for side in 0..2 {
                if blocked[side] {
                    continue;
                }
                let offset = laterals[side] * (attempt as f32 * SWEEP_DISTANCE);
                let candidate2d = position2d + Vec2::new(offset.x, offset.z);
                if test_section_hng(sections, section, position2d, candidate2d) {
                    blocked[side] = true;
                    continue;
                }
                if !request.race_start && self.test_recent_resets(pose.position + offset) {
                    continue;
                }
                if !test_car(candidate2d) {
                    return ResetPose { position: pose.position + offset, ..pose };
                }
            }
        }
        if request.standard {
            return pose;
        }
        let spread = ((self.reset_count % 8) as f32 - 4.0) * 3.0 * SWEEP_DISTANCE;
        ResetPose { position: pose.position + lateral * spread, ..pose }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::data::{AiSection, Portal};
    use crate::route::{Route, RouteNode, Status};

    /// A straight road of 20 m sections along +z, portals across x in [-5, 5].
    fn road(n: usize, flags: u8) -> Vec<AiSection> {
        (0..n)
            .map(|i| {
                let (z0, z1) = (i as f32 * 20.0, (i + 1) as f32 * 20.0);
                let portal = |z: f32, link: usize| Portal { position: Vec3::new(0.0, 0.0, z), link_section: link as u16, boundary_lines: vec![] };
                let mut portals = Vec::new();
                if i > 0 {
                    portals.push(portal(z0, i - 1));
                }
                if i + 1 < n {
                    portals.push(portal(z1, i + 1));
                }
                AiSection { id: i as u32, span_index: 0, corners: [Vec2::new(-5.0, z0), Vec2::new(5.0, z0), Vec2::new(5.0, z1), Vec2::new(-5.0, z1)], portals, no_go_lines: vec![], speed: 0, district: 0, flags }
            })
            .collect()
    }

    #[test]
    fn the_nearest_position_clamps_to_the_segment() {
        let (a, b) = (Vec3::new(-5.0, 0.0, 0.0), Vec3::new(5.0, 0.0, 0.0));
        assert_eq!(nearest_position_in_segment(Vec3::new(2.0, 1.0, 3.0), a, b), Vec3::new(2.0, 0.0, 0.0));
        assert_eq!(nearest_position_in_segment(Vec3::new(-9.0, 0.0, 0.0), a, b), a);
        assert_eq!(nearest_position_in_segment(Vec3::new(9.0, 0.0, 0.0), a, b), b);
        assert_eq!(nearest_position_in_segment(Vec3::X, a, a), a);
        assert_eq!(nearest_position_in_segment(Vec3::splat(f32::NAN), a, b), a);
    }

    #[test]
    fn the_current_section_pair_follows_the_velocity() {
        let s = road(5, 0);
        let forward = section_from_current(&s, 2, Vec3::Z, false).unwrap();
        assert_eq!((forward.start_portal, forward.end_portal), (0, 1));
        let backward = section_from_current(&s, 2, -Vec3::Z, false).unwrap();
        assert_eq!((backward.start_portal, backward.end_portal), (1, 0));
        // an end section has one portal: no pair
        assert!(section_from_current(&s, 0, Vec3::Z, false).is_none());
        // flagged sections are refused unless showtime
        let flagged = road(5, 0x02);
        assert!(section_from_current(&flagged, 2, Vec3::Z, false).is_none());
        assert!(section_from_current(&flagged, 2, Vec3::Z, true).is_some());
    }

    #[test]
    fn the_route_pair_is_the_portal_in_and_the_portal_out() {
        let s = road(6, 0);
        let mut route = Route::default();
        for i in 0..5u16 {
            route.add_node(RouteNode { x: 0.0, y: (i + 1) as f32 * 20.0, distance_to_checkpoint: 0.0, section: i, portal: 1 });
        }
        route.status = Status::Complete;
        route.prepare(0);
        let pair = section_from_route(&s, &route, 3).unwrap();
        assert_eq!(pair, ResetSection { section: 3, start_portal: 0, end_portal: 1 });
        // node 0 uses node 1 (retail clamps the index up)
        assert_eq!(section_from_route(&s, &route, 0).unwrap().section, 1);
        // a single-node route has no pair
        let mut short = Route::default();
        short.add_node(RouteNode { x: 0.0, y: 20.0, distance_to_checkpoint: 0.0, section: 1, portal: 1 });
        assert!(section_from_route(&s, &short, 0).is_none());
    }

    #[test]
    fn the_standard_pose_is_on_the_portal_segment_facing_along_the_pair() {
        let s = road(5, 0);
        let pair = ResetSection { section: 2, start_portal: 0, end_portal: 1 };
        // a car that flipped 3 m to the side: projected onto the portal line (the start-to-end
        // portal segment runs along z here, so the pose lands on the section's centre line)
        let pose = compute_initial_coordinates(&s, pair, Vec3::new(3.0, 0.5, 55.0)).unwrap();
        assert_eq!(pose.section, 2);
        assert!((pose.direction - Vec3::Z).length() < 1e-5);
        assert!((pose.position - Vec3::new(0.0, 0.0, 55.0)).length() < 1e-4, "{:?}", pose.position);
        // a car parked 300 m away from its stale section is refused
        assert!(compute_initial_coordinates(&s, pair, Vec3::new(0.0, 0.0, 400.0)).is_none());
    }

    #[test]
    fn offset_sections_shift_the_pose_by_a_width_fraction() {
        let s = road(5, FLAG_OFFSET_RESET);
        let pair = ResetSection { section: 2, start_portal: 0, end_portal: 1 };
        let plain = compute_initial_coordinates(&road(5, 0), pair, Vec3::new(0.0, 0.0, 50.0)).unwrap().position;
        let shifted = compute_initial_coordinates(&s, pair, Vec3::new(0.0, 0.0, 50.0)).unwrap().position;
        // width across the direction of travel is the 10 m road: 30% = 3 m sideways
        assert!(((shifted - plain).length() - 3.0).abs() < 1e-3, "{shifted:?}");
        assert!((shifted - plain).z.abs() < 1e-4);
    }

    #[test]
    fn width_is_the_mean_of_the_edges_across_the_direction() {
        let s = road(3, 0);
        // travelling along z the edges across the road are the 10 m ones
        assert!((section_width(&s[1], Vec2::new(0.0, 1.0)) - 10.0).abs() < 1e-4);
        assert!((section_width(&s[1], Vec2::new(1.0, 0.0)) - 20.0).abs() < 1e-4);
    }

    #[test]
    fn a_pose_beside_a_wall_is_swept_to_clear_road() {
        use crate::data::BoundaryLine;
        let mut s = road(5, 0);
        // a wall across the road ahead of the pose, x in [-1, 1]: the look-ahead line hits it and a
        // 2 m shove sideways clears it
        s[2].no_go_lines.push(BoundaryLine { start: Vec2::new(-1.0, 43.0), end: Vec2::new(1.0, 43.0) });
        let pose = ResetPose { section: 2, position: Vec3::new(0.0, 0.0, 40.0), direction: Vec3::Z };
        let manager = ResetManager::default();
        let request = ResetRequest { race_start: false, standard: true, speed: 0.0, nearby: None };
        let moved = manager.avoid_obstacles(&s, pose, &request);
        assert!(moved.position.x.abs() >= 2.0 - 1e-4, "{:?}", moved.position);
        assert_eq!(moved.position.z, 40.0);
        // an unobstructed pose is untouched
        let clear = ResetPose { section: 2, position: Vec3::new(0.0, 0.0, 25.0), direction: Vec3::Z };
        assert_eq!(manager.avoid_obstacles(&road(5, 0), clear, &request), clear);
    }

    #[test]
    fn recent_resets_push_new_poses_aside_and_age_out() {
        let s = road(5, 0);
        let mut manager = ResetManager::default();
        manager.push(Vec3::new(0.0, 0.0, 50.0), 10.0);
        assert!(manager.test_recent_resets(Vec3::new(1.0, 0.0, 52.0)));
        assert!(!manager.test_recent_resets(Vec3::new(8.0, 0.0, 50.0)));
        let pose = ResetPose { section: 2, position: Vec3::new(0.0, 0.0, 50.0), direction: Vec3::Z };
        let request = ResetRequest { race_start: false, standard: true, speed: 0.0, nearby: None };
        let moved = manager.avoid_obstacles(&s, pose, &request);
        assert!(moved.position.x.abs() >= 2.0, "{:?}", moved.position);
        // the grid (race start) ignores recent resets
        let grid = ResetRequest { race_start: true, ..request };
        assert_eq!(manager.avoid_obstacles(&s, pose, &grid), pose);
        manager.age(12.0);
        assert!(manager.test_recent_resets(pose.position));
        manager.age(14.0);
        assert!(!manager.test_recent_resets(pose.position));
    }

    #[test]
    fn a_car_on_the_look_ahead_line_blocks_a_pose() {
        use crate::steering_fan::{NearbyKind, NearbyVehicle};
        let s = road(5, 0);
        let car = NearbyVehicle { velocity: Vec2::new(0.0, 5.0), centre: Vec2::new(0.0, 46.0), kind: NearbyKind::Traffic };
        assert!(line_test_traffic_hng(&[car], Vec2::new(0.0, 40.0), Vec2::new(0.0, 52.0)));
        assert!(!line_test_traffic_hng(&[car], Vec2::new(8.0, 40.0), Vec2::new(8.0, 52.0)));
        let pose = ResetPose { section: 2, position: Vec3::new(0.0, 0.0, 40.0), direction: Vec3::Z };
        let request = ResetRequest { race_start: false, standard: false, speed: 0.0, nearby: Some(&[car]) };
        let moved = ResetManager::default().avoid_obstacles(&s, pose, &request);
        assert!(moved.position.x.abs() >= 2.0, "{:?}", moved.position);
    }

    #[test]
    fn the_section_test_sees_linked_sections() {
        use crate::data::BoundaryLine;
        let mut s = road(5, 0);
        s[3].no_go_lines.push(BoundaryLine { start: Vec2::new(-3.0, 70.0), end: Vec2::new(3.0, 70.0) });
        assert!(test_section_hng(&s, &s[2], Vec2::new(0.0, 50.0), Vec2::new(0.0, 75.0)));
        assert!(!test_section_hng(&s, &s[2], Vec2::new(0.0, 50.0), Vec2::new(0.0, 65.0)));
    }

    #[test]
    fn the_player_reset_speed_is_fifty_mph() {
        assert!((PLAYER_CRASH_RESET_SPEED - 22.352).abs() < 1e-3, "{PLAYER_CRASH_RESET_SPEED}");
    }

    #[test]
    fn the_player_has_no_reset_pose_before_it_has_been_on_a_section() {
        let s = road(5, 0);
        let lookup = SectionLookup::new(&s);
        let track = PlayerResetTrack::default();
        assert!(track.standard_pose(&s, &ResetManager::default(), PLAYER_CRASH_RESET_SPEED).is_none());
        let mut track = PlayerResetTrack::default();
        assert!(!track.observe(&s, &SectionLookup::new(&[]), Vec3::new(0.0, 0.0, 50.0), Vec3::Z));
        assert!(track.section().is_none());
        assert!(track.observe(&s, &lookup, Vec3::new(0.0, 0.0, 50.0), Vec3::Z));
    }

    #[test]
    fn the_player_is_put_back_at_its_last_good_point_facing_along_the_section() {
        let s = road(5, 0);
        let lookup = SectionLookup::new(&s);
        let mut track = PlayerResetTrack::default();
        // on section 2 (z 40..60) heading +z, then the crash comes 5 m further on
        assert!(track.observe(&s, &lookup, Vec3::new(0.5, 0.0, 55.0), Vec3::Z));
        let pose = track.standard_pose(&s, &ResetManager::default(), PLAYER_CRASH_RESET_SPEED).unwrap();
        assert_eq!(pose.section, 2);
        assert!((pose.position - Vec3::new(0.0, 0.0, 55.0)).length() < 1e-4, "{:?}", pose.position);
        assert!((pose.direction - Vec3::Z).length() < 1e-4, "{:?}", pose.direction);
    }

    #[test]
    fn the_player_keeps_the_last_valid_pair_when_the_lookup_finds_no_section() {
        let s = road(5, 0);
        let lookup = SectionLookup::new(&s);
        let mut track = PlayerResetTrack::default();
        assert!(track.observe(&s, &lookup, Vec3::new(0.0, 0.0, 30.0), Vec3::Z));
        let kept = track;
        // an empty road answers no section, so the sample changes nothing
        assert!(!track.observe(&s, &SectionLookup::new(&[]), Vec3::new(0.0, 0.0, 90.0), Vec3::Z));
        assert_eq!(track, kept);
    }
}
