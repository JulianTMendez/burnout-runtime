//! The player-relative reset placement strategies
//! (`ResetOnTrack/BrnResetOnTrackManager_Strategies.cpp`, `ComputeResetOnTrack @0x82797D78`) and
//! `RacingLineGenerator::ExtrapolateRouteForwards @0x82781AE8`.
//!
//! Reset types: 1 standard (see `reset::compute_initial_coordinates`), 2/3 behind the player, 4
//! ahead and on-coming, 5 side turnings, 6 the starting grid, 7 away from the player. All of them
//! place a car relative to the player's AI car, described here by [`PlayerFrame`].
//!
//! Host differences: `AICar::GetRandomNumber` is a caller-supplied closure (the retail PRNG is not
//! reproduced bit for bit); the player's camera direction is a plain flag; the nearby-vehicle set
//! `AvoidObstacles` reads is the caller's.
use crate::data::{AiSection, BoundaryLine};
use crate::reset::{compute_initial_coordinates, ResetManager, ResetPose, ResetRequest, ResetSection};
use crate::route::Route;
use crate::steering_fan::NearbyVehicle;
use glam::{Vec2, Vec3};

const SIMILAR_EPSILON: f32 = 1.525_878_9e-5;
const NORMALISE_EPSILON: f32 = 1.192_092_9e-7;
const NO_PORTAL: u8 = 0xFF;
const MAX_STUCK_ITERATIONS: i32 = 2;
const LOOK_BACK_DISTANCE: f32 = -10.0;
const STARTING_LINE_CAR_WIDTH: f32 = 8.0;
const STARTING_LINE_SPREAD: f32 = 2.0;
const STARTING_LINE_MAX_OFFSET: f32 = 0.25;
const ROAD_CENTRE: f32 = 0.5;
const DISTANCE_BEHIND_PLAYER: f32 = 20.0;
const AWAY_FROM_PLAYER_MIN_DISTANCE: f32 = 2000.0;
const AWAY_FROM_PLAYER_MAX_REPEATS: i32 = 10;
const NEAR_PLAYER_RESET_AHEAD_DISTANCE: f32 = 160.0;
const RESET_AHEAD_VARIABILITY: f32 = 40.0;
const MIN_RESET_DISTANCE_BEHIND: f32 = -25.0;
const TOO_CLOSE_TO_JOIN_FROM_SIDE: f32 = 100.0;
const TOO_CLOSE_DISTANCE: f32 = 50.0;
const TOO_CLOSE_TO_SPAWN_IN_VIEW: f32 = 100.0;
/// cos 20 degrees
const ANGLE_TO_JOIN_FROM_SIDE_ROAD: f32 = 0.939_692_6;
/// cos 40 degrees
const ASSUMED_FOV_FOR_RESET_AHEAD: f32 = 0.766_044_43;
const SIDE_SCAN_BAIL_OUT: i32 = 10;

/// `E_RESET_TYPE_*`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ResetType {
    Standard = 1,
    BehindPlayer = 2,
    BehindPlayerRoadRage = 3,
    AheadPlayerOnComing = 4,
    FromTurningsRoadRage = 5,
    BehindPlayerRaceStart = 6,
    AwayFromPlayer = 7,
}

/// `EExtrapolateType`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Extrapolate {
    RaceStart,
    RoadRage,
}

/// The player's `AICar` as the strategies read it.
pub struct PlayerFrame<'a> {
    pub position: Vec3,
    pub direction: Vec3,
    /// `muBestSectionIndex`, else `muDefaultSectionIndex`.
    pub section: Option<u16>,
    pub route: Option<&'a Route>,
    pub next_route_node: usize,
    /// `muResetOnTrackSectionIndex` and its portals (routeless players).
    pub reset_section: Option<ResetSection>,
    /// `PlayerIsLookingBackwards`: the camera looks against the car's heading.
    pub looking_backwards: bool,
}

impl PlayerFrame<'_> {
    fn position2(&self) -> Vec2 {
        Vec2::new(self.position.x, self.position.z)
    }
    fn direction2(&self) -> Vec2 {
        Vec2::new(self.direction.x, self.direction.z)
    }
}

/// A scan result (`mHelperNodeNext` / `mHelperNodePrev`): a portal's position, its section and its
/// index in that section.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HelperNode {
    pub position: Vec2,
    pub section: u16,
    pub portal: u8,
}

fn similar2(a: Vec2, b: Vec2) -> bool {
    !((b.x - a.x).abs() > SIMILAR_EPSILON || (b.y - a.y).abs() > SIMILAR_EPSILON)
}
fn zero2(v: Vec2) -> bool {
    !(v.x.abs() > NORMALISE_EPSILON) && !(v.y.abs() > NORMALISE_EPSILON)
}
fn zero3(v: Vec3) -> bool {
    !(v.x.abs() > NORMALISE_EPSILON) && !(v.y.abs() > NORMALISE_EPSILON) && !(v.z.abs() > NORMALISE_EPSILON)
}
fn flat(v: Vec3) -> Vec2 {
    Vec2::new(v.x, v.z)
}
fn is_shortcut(s: &AiSection) -> bool {
    s.flags & AiSection::FLAG_NO_GO != 0
}
fn is_ai_shortcut(s: &AiSection) -> bool {
    s.flags & AiSection::FLAG_AI_SHORTCUT != 0
}
fn is_junction(s: &AiSection) -> bool {
    s.flags & AiSection::FLAG_JUNCTION != 0
}
fn line_length(line: &BoundaryLine) -> f32 {
    (line.end - line.start).length()
}
/// `BoundaryLine::GetInterp`.
fn line_interp(line: &BoundaryLine, t: f32) -> Vec2 {
    line.start + (line.end - line.start) * t
}

/// `ExtrapolateRouteForwards @0x82781AE8`: up to `count` (section, portal-out) pairs walking the
/// road along `car_direction` from `start_section`. Each entry is the section and the portal that
/// leaves it (unlike the backwards walk, which records the section entered and its portal).
pub fn extrapolate_route_forwards(count: usize, start_section: u16, car_direction: Vec2, sections: &[AiSection]) -> Vec<(u16, u8)> {
    let Some(start) = sections.get(start_section as usize) else { return Vec::new() };
    if count == 0 {
        return Vec::new();
    }
    let use_shortcuts = is_shortcut(start);
    let use_ai_shortcuts = is_ai_shortcut(start);
    let (mut blocked, mut previous, mut stuck) = (-1i32, -1i32, 0);
    let mut current = start_section as i32;
    let mut generated = 0usize;
    let mut slots: Vec<(u16, u8)> = vec![(0, NO_PORTAL); count + 1];
    loop {
        slots[generated] = (current as u16, NO_PORTAL);
        let mut section = &sections[current as usize];
        if section.portals.len() == 1 {
            slots[generated].1 = 0;
            stuck += 1;
            if stuck > MAX_STUCK_ITERATIONS {
                slots.truncate((generated + 1).min(count));
                return slots;
            }
            // walk back to the last generated section with the junction (track-back stop) flag
            let mut found = false;
            for back in (0..generated).rev() {
                current = slots[back].0 as i32;
                section = &sections[current as usize];
                if section.flags & AiSection::FLAG_JUNCTION != 0 {
                    blocked = slots[back + 1].0 as i32;
                    generated = back;
                    found = true;
                    break;
                }
            }
            if !found {
                slots.truncate((generated + 1).min(count));
                return slots;
            }
        }
        let mut best = f32::MIN;
        let mut exit_to = -1i32;
        for (p, portal) in section.portals.iter().enumerate() {
            let linked = portal.link_section as i32;
            if linked == blocked || linked == previous {
                continue;
            }
            let Some(next) = sections.get(linked as usize) else { continue };
            if (!use_shortcuts && is_shortcut(next)) || (!use_ai_shortcuts && is_ai_shortcut(next)) {
                continue;
            }
            let middle = next.middle();
            let leads_to = Vec2::new(middle.x - portal.position.x, middle.z - portal.position.z);
            if zero2(leads_to) {
                continue;
            }
            let ahead = leads_to.normalize().dot(car_direction);
            if ahead > best {
                best = ahead;
                exit_to = linked;
                slots[generated].1 = p as u8;
            }
        }
        if exit_to == -1 {
            slots.truncate(generated);
            return slots;
        }
        previous = current;
        current = exit_to;
        generated += 1;
        if generated >= count {
            slots.truncate(count);
            return slots;
        }
    }
}

/// The strategies' shared state: the AI sections and a random source for `GetRandomNumber`.
pub struct Placer<'a> {
    pub sections: &'a [AiSection],
    pub random: &'a mut dyn FnMut() -> f32,
}

impl Placer<'_> {
    fn portal_xz(&self, section: u16, portal: u8) -> Option<Vec2> {
        self.sections.get(section as usize)?.portals.get(portal as usize).map(|p| flat(p.position))
    }

    /// `ScanBackwardsAlongExtrapolatedRoute @0x827847D0`: the portal pair straddling `reset_distance`
    /// metres of along-heading distance behind the player. Returns (prev, next) nodes.
    pub fn scan_backwards(&self, player: &PlayerFrame, reset_distance: f32, kind: Extrapolate) -> Option<(HelperNode, HelperNode)> {
        let start = player.section?;
        let (dir, pos) = (player.direction2(), player.position2());
        let forwards = extrapolate_route_forwards(1, start, dir, self.sections);
        let backwards = crate::racing_line::extrapolate_route_backwards(if kind == Extrapolate::RaceStart { 16 } else { 8 }, start, dir, self.sections);
        let total = backwards.len() + forwards.len();
        if total <= 1 {
            return None;
        }
        let ((mut prev_section, mut prev_portal), mut index) = if let Some(&first) = forwards.first() { (first, 0) } else { (backwards[0], 1) };
        let last = total - 1;
        let mut best_separation = 0.0f32;
        let (mut prev_node, mut next_node): (Option<HelperNode>, Option<HelperNode>) = (None, None);
        while index < last {
            let Some(&(next_section, next_portal)) = backwards.get(index) else { break };
            let (Some(prev_pos), Some(next_pos)) = (self.portal_xz(prev_section, prev_portal), self.portal_xz(next_section, next_portal)) else { break };
            let ahead = dir.dot(next_pos - pos);
            index += 1;
            if ahead > best_separation {
                continue;
            }
            best_separation = ahead;
            let helper_next = HelperNode { position: prev_pos, section: prev_section, portal: prev_portal };
            let helper_prev = HelperNode { position: next_pos, section: next_section, portal: next_portal };
            next_node = Some(helper_next);
            prev_node = Some(helper_prev);
            if !(ahead < reset_distance) {
                prev_section = next_section;
                prev_portal = next_portal;
                continue;
            }
            if !similar2(helper_next.position, helper_prev.position) {
                return Some((helper_prev, helper_next));
            }
        }
        if kind == Extrapolate::RoadRage && best_separation < LOOK_BACK_DISTANCE {
            if let (Some(p), Some(n)) = (prev_node, next_node) {
                return Some((p, n));
            }
        }
        None
    }

    /// `ScanForwardsAlongExtrapolatedRoute @0x82784C40`.
    pub fn scan_forwards(&self, player: &PlayerFrame, reset_distance: f32) -> Option<(HelperNode, HelperNode)> {
        let start = player.section?;
        let (dir, pos) = (player.direction2(), player.position2());
        let generated = extrapolate_route_forwards(16, start, dir, self.sections);
        if generated.len() <= 1 {
            return None;
        }
        let last = generated.len() - 1;
        if last <= 1 {
            return None;
        }
        let (mut prev_section, mut prev_portal) = generated[0];
        for &(next_section, next_portal) in &generated[1..last] {
            let prev = self.sections.get(prev_section as usize)?;
            if is_ai_shortcut(prev) || is_shortcut(prev) {
                continue;
            }
            let (prev_pos, next_pos) = (self.portal_xz(prev_section, prev_portal)?, self.portal_xz(next_section, next_portal)?);
            let helper_next = HelperNode { position: prev_pos, section: prev_section, portal: prev_portal };
            let helper_prev = HelperNode { position: next_pos, section: next_section, portal: next_portal };
            let ahead = dir.dot(next_pos - pos);
            if !(ahead > reset_distance) {
                prev_section = next_section;
                prev_portal = next_portal;
                continue;
            }
            if !similar2(helper_next.position, helper_prev.position) {
                return Some((helper_prev, helper_next));
            }
        }
        None
    }

    /// `GetRoadSideForStartingLine @0x82784378`: the [0.25, 0.75] lateral interpolant of a grid slot.
    pub fn road_side_for_starting_line(&mut self, next: &HelperNode, race_car_index: i32) -> f32 {
        let Some(line) = self.sections.get(next.section as usize).and_then(|s| s.portals.get(next.portal as usize)).and_then(|p| p.boundary_lines.first()) else { return ROAD_CENTRE };
        let width = line_length(line);
        if width == 0.0 {
            return ROAD_CENTRE;
        }
        let draw = (self.random)();
        let mut interp = draw.mul_add(STARTING_LINE_SPREAD, STARTING_LINE_CAR_WIDTH / width) - 1.0;
        interp = if (-STARTING_LINE_MAX_OFFSET - interp) >= 0.0 { -STARTING_LINE_MAX_OFFSET } else { interp };
        interp = if (STARTING_LINE_MAX_OFFSET - interp) >= 0.0 { interp } else { STARTING_LINE_MAX_OFFSET };
        if race_car_index & 1 != 0 {
            ROAD_CENTRE - interp
        } else {
            interp + ROAD_CENTRE
        }
    }

    /// `DeterminePositionBetweenNodes @0x82785DC8`.
    fn position_between(prev: Vec3, next: Vec3, player: &PlayerFrame, reset_distance: f32) -> Vec3 {
        let (pos, dir) = (player.position2(), player.direction2());
        let prev_ahead = (flat(prev) - pos).dot(dir);
        let next_ahead = (flat(next) - pos).dot(dir);
        if next_ahead - prev_ahead == 0.0 {
            return prev;
        }
        let t = (reset_distance - prev_ahead) / (next_ahead - prev_ahead);
        if t < 0.0 {
            prev
        } else if t > 1.0 {
            next
        } else {
            prev + (next - prev) * t
        }
    }

    /// `ConvertNodesToPositionAndDirection @0x82790300`.
    pub fn convert_nodes(&self, prev: &HelperNode, next: &HelperNode, road_side: f32, reset_distance: f32, player: &PlayerFrame) -> Option<ResetPose> {
        let prev_section = self.sections.get(prev.section as usize)?;
        let next_section = self.sections.get(next.section as usize)?;
        let prev_portal = prev_section.portals.get(prev.portal as usize)?;
        let next_portal = next_section.portals.get(next.portal as usize)?;
        let prev_interp = line_interp(prev_portal.boundary_lines.first()?, road_side);
        let next_interp = line_interp(next_portal.boundary_lines.first()?, road_side);
        if similar2(prev_interp, next_interp) {
            return None;
        }
        let prev_position = Vec3::new(prev_interp.x, prev_portal.position.y, prev_interp.y);
        let next_position = Vec3::new(next_interp.x, next_portal.position.y, next_interp.y);
        let position = Self::position_between(prev_position, next_position, player, reset_distance);
        let delta = next_position - prev_position;
        (delta.length_squared() > 0.0).then(|| ResetPose { section: next.section, position, direction: delta.normalize() })
    }

    /// `EnsureAIIsDrivingSameDirectionAsPlayer`.
    fn same_direction_as_player(player: &PlayerFrame, pose: &mut ResetPose) {
        if 0.0 > player.direction.dot(pose.direction) {
            pose.direction = -pose.direction;
        }
    }

    /// `ResetNearRoutelessPlayer @0x827844D8`: the player's own reset pair, forced behind the player.
    pub fn reset_near_routeless_player(&self, player: &PlayerFrame) -> Option<ResetPose> {
        let reset = player.reset_section?;
        let section = self.sections.get(reset.section as usize)?;
        let start = section.portals.get(reset.start_portal as usize)?.position;
        let end = section.portals.get(reset.end_portal as usize)?.position;
        let along = end - start;
        if along.length_squared() < SIMILAR_EPSILON {
            return None;
        }
        let mut pose = ResetPose { section: reset.section, position: start, direction: along.normalize() };
        let mut relative = pose.position - player.position;
        if !zero3(relative) {
            relative = relative.normalize();
        }
        if relative.dot(player.direction) > 0.0 {
            pose.position = player.position - player.direction * DISTANCE_BEHIND_PLAYER;
        }
        Some(pose)
    }

    /// `ResetAwayFromPlayer @0x82784148`: a random section over 2 km from the player, facing +x.
    pub fn reset_away_from_player(&mut self, player: &PlayerFrame) -> Option<ResetPose> {
        for _ in 0..AWAY_FROM_PLAYER_MAX_REPEATS {
            let draw = (self.random)();
            // `(f32)(u16)muNumSections * lfRandom`: the count is narrowed to 16 bits first (0x82784230,
            // `clrlwi r11, r11, 16`); reproduced, not "fixed".
            let count = (self.sections.len() as u16) as f32;
            let index = (count * draw) as usize;
            let section = self.sections.get(index)?;
            let middle = section.middle();
            if (middle - player.position).length() > AWAY_FROM_PLAYER_MIN_DISTANCE {
                return Some(ResetPose { section: index as u16, position: middle, direction: Vec3::X });
            }
        }
        None
    }

    /// `ResetFixedDistanceBehindPlayerAtStartOfRace @0x827908F0` (type 6): `car_index` picks the grid side.
    pub fn reset_behind_player_at_start(&mut self, player: &PlayerFrame, reset_distance: f32, car_index: i32) -> Option<ResetPose> {
        player.section?;
        let Some((prev, next)) = self.scan_backwards(player, reset_distance, Extrapolate::RaceStart) else { return self.reset_near_routeless_player(player) };
        let side = self.road_side_for_starting_line(&next, car_index);
        let mut pose = self.convert_nodes(&prev, &next, side, reset_distance, player)?;
        pose.section = next.section;
        Some(pose)
    }

    /// `ResetFixedDistanceBehindPlayer @0x82790628` (types 2 and 3).
    pub fn reset_behind_player(&mut self, player: &PlayerFrame, reset_distance: f32) -> Option<ResetPose> {
        player.section?;
        let Some((prev, next)) = self.scan_backwards(player, reset_distance, Extrapolate::RoadRage) else { return self.reset_away_from_player(player) };
        let mut pose = self.convert_nodes(&prev, &next, ROAD_CENTRE, reset_distance, player)?;
        pose.section = next.section;
        Self::same_direction_as_player(player, &mut pose);
        Some(pose)
    }

    /// `ResetFixedDistanceAheadOfPlayer @0x827907D8` (type 4): ahead of the player, facing it.
    pub fn reset_ahead_of_player(&mut self, player: &PlayerFrame, reset_distance: f32) -> Option<ResetPose> {
        player.section?;
        let Some((prev, next)) = self.scan_forwards(player, reset_distance) else { return self.reset_away_from_player(player) };
        let mut pose = self.convert_nodes(&prev, &next, ROAD_CENTRE, reset_distance, player)?;
        pose.section = next.section;
        Self::same_direction_as_player(player, &mut pose);
        pose.direction = -pose.direction;
        Some(pose)
    }

    /// `InterpolatePositionFromAngle @0x82784FD8`.
    fn interpolate_from_angle(player_position: Vec2, player_direction: Vec2, entrance: Vec3, exit: Vec3, angle_to_join: f32) -> Vec3 {
        let from_entrance = flat(entrance) - player_position;
        if zero2(from_entrance) {
            return exit;
        }
        let entrance_dot = from_entrance.normalize().dot(player_direction).abs();
        let from_exit = flat(exit) - player_position;
        if zero2(from_exit) {
            return exit;
        }
        let exit_dot = from_exit.normalize().dot(player_direction).abs();
        let range = exit_dot - entrance_dot;
        if range == 0.0 {
            return exit;
        }
        let t = (angle_to_join - entrance_dot) / range;
        if t < 0.0 {
            entrance
        } else if t > 1.0 {
            exit
        } else {
            entrance + (exit - entrance) * t
        }
    }

    /// `ScanForwardsAndAlongJunction @0x827852C0`: the first junction at least 100 m up the player's
    /// route, the side road running back into it, walked outwards until the join point leaves the
    /// player's 20-degree cone.
    pub fn scan_forwards_and_along_junction(&mut self, player: &PlayerFrame) -> Option<ResetPose> {
        let route = player.route?;
        let nodes = route.nodes();
        let first = if player.next_route_node > 0 { player.next_route_node - 1 } else { player.next_route_node };
        let last = nodes.len().checked_sub(1)?;
        let _ = (self.random)();
        let mut index = first;
        let mut junction: Option<&AiSection> = None;
        let mut entry: Option<&AiSection> = None;
        let mut found = false;
        while index < last {
            let section = self.sections.get(nodes[index].section as usize)?;
            junction = Some(section);
            if !((player.position - section.middle()).length() < TOO_CLOSE_TO_JOIN_FROM_SIDE) && is_junction(section) {
                found = true;
                break;
            }
            entry = Some(section);
            index += 1;
        }
        let (junction, entry) = (junction.filter(|_| found)?, entry?);
        let junction_middle = flat(junction.middle());
        let after = self.sections.get(nodes.get(index + 1)?.section as usize)?;
        let route_delta = flat(after.middle()) - junction_middle;
        if zero2(route_delta) {
            return None;
        }
        let route_direction = route_delta.normalize();
        let mut best_ahead = 0.0f32;
        let mut side: Option<&AiSection> = None;
        let mut entrance_position = Vec3::ZERO;
        for portal in &junction.portals {
            let candidate = self.sections.get(portal.link_section as usize)?;
            if std::ptr::eq(candidate, entry) || is_shortcut(candidate) {
                continue;
            }
            let to_junction = junction_middle - flat(candidate.middle());
            if zero2(to_junction) {
                continue;
            }
            let ahead = to_junction.normalize().dot(route_direction);
            if ahead < 0.0 {
                continue;
            }
            let ahead = ahead.abs();
            if !(ahead > best_ahead) {
                continue;
            }
            best_ahead = ahead;
            side = Some(candidate);
            entrance_position = portal.position;
        }
        let mut side = side?;
        let player_direction = player.direction2();
        let mut exit_position = Vec3::ZERO;
        let mut next_side: Option<&AiSection>;
        let mut scans = 0;
        loop {
            if side.portals.is_empty() {
                return None;
            }
            let mut furthest = 0.0f32;
            next_side = None;
            for portal in &side.portals {
                let candidate = self.sections.get(portal.link_section as usize)?;
                if std::ptr::eq(candidate, junction) {
                    continue;
                }
                let distance = (flat(candidate.middle()) - junction_middle).length();
                if !(distance > furthest) {
                    continue;
                }
                furthest = distance;
                next_side = Some(candidate);
                exit_position = portal.position;
            }
            side = next_side?;
            let exit_from_player = flat(exit_position - player.position);
            if !zero2(exit_from_player) {
                if exit_from_player.normalize().dot(player_direction).abs() < ANGLE_TO_JOIN_FROM_SIDE_ROAD {
                    break;
                }
                entrance_position = exit_position;
            }
            scans += 1;
            if scans >= SIDE_SCAN_BAIL_OUT {
                break;
            }
        }
        let position = Self::interpolate_from_angle(player.position2(), player_direction, entrance_position, exit_position, ANGLE_TO_JOIN_FROM_SIDE_ROAD);
        let relative = position - player.position;
        let separation = relative.length();
        if TOO_CLOSE_DISTANCE > separation {
            return None;
        }
        let relative = if zero3(relative) { relative } else { relative.normalize() };
        if relative.dot(player.direction) < ASSUMED_FOV_FOR_RESET_AHEAD && separation < TOO_CLOSE_TO_SPAWN_IN_VIEW {
            return None;
        }
        let direction = entrance_position - exit_position;
        if zero3(direction) {
            return None;
        }
        let section = self.sections.iter().position(|s| std::ptr::eq(s, side))? as u16;
        Some(ResetPose { section, position, direction: direction.normalize() })
    }

    /// `ResetAheadFromSideTurnings @0x827909F0` (types 5, and 3 while looking backwards).
    pub fn reset_ahead_from_side_turnings(&mut self, player: &PlayerFrame) -> Option<ResetPose> {
        player.section?;
        if let Some(pose) = self.scan_forwards_and_along_junction(player) {
            return Some(pose);
        }
        let mut distance = (self.random)() * RESET_AHEAD_VARIABILITY + NEAR_PLAYER_RESET_AHEAD_DISTANCE;
        let nodes = match self.scan_forwards(player, distance) {
            Some(n) => n,
            None => {
                if player.looking_backwards {
                    return None;
                }
                distance = MIN_RESET_DISTANCE_BEHIND;
                match self.scan_backwards(player, distance, Extrapolate::RoadRage) {
                    Some(n) => n,
                    None => return self.reset_away_from_player(player),
                }
            }
        };
        let (prev, next) = nodes;
        let Some(mut pose) = self.convert_nodes(&prev, &next, ROAD_CENTRE, distance, player) else { return self.reset_away_from_player(player) };
        Self::same_direction_as_player(player, &mut pose);
        pose.section = next.section;
        Some(pose)
    }

    /// `ComputeResetOnTrack @0x82797D78` for the player-relative types (type 1 is
    /// `reset::compute_initial_coordinates`). `distance` is the request's reset distance and
    /// `car_index` the requesting car's global index.
    pub fn compute(&mut self, kind: ResetType, player: &PlayerFrame, distance: f32, car_index: i32) -> Option<ResetPose> {
        match kind {
            ResetType::Standard => None,
            ResetType::BehindPlayer => self.reset_behind_player(player, distance),
            ResetType::BehindPlayerRoadRage => {
                if player.looking_backwards {
                    self.reset_ahead_from_side_turnings(player)
                } else {
                    self.reset_behind_player(player, distance)
                }
            }
            ResetType::AheadPlayerOnComing => self.reset_ahead_of_player(player, distance),
            ResetType::FromTurningsRoadRage => self.reset_ahead_from_side_turnings(player),
            ResetType::BehindPlayerRaceStart => self.reset_behind_player_at_start(player, distance, car_index),
            ResetType::AwayFromPlayer => self.reset_away_from_player(player),
        }
    }
}

/// A reset request as `ComputeResetOnTrack` reads it (`AIModuleIO::ResetOnTrackRequest`).
pub struct Request<'a> {
    pub kind: ResetType,
    /// `GetResetDistance` (m; negative is behind the player).
    pub distance: f32,
    /// `GetResetSpeed` (m/s): the sweep's look-ahead length reads it.
    pub speed: f32,
    /// `GetGlobalRaceCarIndex` of the requesting car: the grid side for type 6.
    pub car_index: i32,
    /// The requesting car's reset pair and its last good position: type 1 (`ComputeInitialCoordinatesStandard`).
    pub standard: Option<(ResetSection, Vec3)>,
    /// The cars `AvoidObstacles` keeps clear of (the AI driver's nearby set). Type 5 reads none.
    pub nearby: Option<&'a [NearbyVehicle]>,
}

/// The requesting car's `AICar` state as the reset reads it. `active` is `AICar::IsActive` (in or out
/// of range): `ComputeInitialCoordinatesStandard` (BrnResetOnTrackManager_Strategies / BrnResetOnTrackManager.cpp
/// 0x82783DD8, "the console's own two gates") and `AvoidObstacles @0x82794318` both return false for an
/// inactive car. `in_range` is `E_AI_CAR_STATE_IN_RANGE`: only then does `AvoidObstacles @0x82794330` hand the
/// car's driver's nearby set to the sweep.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Requester {
    pub active: bool,
    pub in_range: bool,
}

impl Requester {
    /// A car the AI drives (what every rival the host resets is): active and in range.
    pub const IN_RANGE: Requester = Requester { active: true, in_range: true };
}

/// `ResetOnTrackManager::ComputeResetOnTrack @0x82797D78` in full, for a rival that is in range: see
/// [`resolve_for`].
pub fn resolve(placer: &mut Placer<'_>, manager: &ResetManager, player: &PlayerFrame<'_>, request: &Request<'_>) -> Option<ResetPose> {
    resolve_for(placer, manager, player, request, Requester::IN_RANGE)
}

/// `ResetOnTrackManager::ComputeResetOnTrack @0x82797D78` in full: the pose the request's type picks, then
/// `AvoidObstacles` for every type but 5 (`return (type == 5) ? true : AvoidObstacles(...)`,
/// BrnResetOnTrackManager.cpp ComputeResetOnTrack tail). `None` is the console's `return false`: the request
/// resolves to a failure and the caller takes the car's reset-coords fallback (`ActiveRaceCar::GetResetCoords`).
/// `requester` is the requesting car's `AICar` state (see [`Requester`]).
pub fn resolve_for(placer: &mut Placer<'_>, manager: &ResetManager, player: &PlayerFrame<'_>, request: &Request<'_>, requester: Requester) -> Option<ResetPose> {
    let pose = match request.kind {
        ResetType::Standard => {
            // ComputeInitialCoordinatesStandard's first gate: an inactive car is not placed
            if !requester.active {
                return None;
            }
            let (pair, last_good) = request.standard?;
            compute_initial_coordinates(placer.sections, pair, last_good)?
        }
        kind => placer.compute(kind, player, request.distance, request.car_index)?,
    };
    if request.kind == ResetType::FromTurningsRoadRage {
        return Some(pose);
    }
    // AvoidObstacles' gate (0x82794318), after the strategy has run and drawn, as the console does
    if !requester.active {
        return None;
    }
    let sweep = ResetRequest {
        race_start: request.kind == ResetType::BehindPlayerRaceStart,
        standard: request.kind == ResetType::Standard,
        speed: request.speed,
        nearby: if requester.in_range { request.nearby } else { None },
    };
    Some(manager.avoid_obstacles(placer.sections, pose, &sweep))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::data::Portal;
    use crate::route::{RouteNode, Status};

    /// A straight road of 100 m sections along +z, portals across x in [-6, 6].
    fn road(n: usize) -> Vec<AiSection> {
        (0..n)
            .map(|i| {
                let (z0, z1) = (i as f32 * 100.0, (i + 1) as f32 * 100.0);
                let portal = |z: f32, link: usize| Portal { position: Vec3::new(0.0, 0.0, z), link_section: link as u16, boundary_lines: vec![BoundaryLine { start: Vec2::new(-6.0, z), end: Vec2::new(6.0, z) }] };
                let mut portals = Vec::new();
                if i > 0 {
                    portals.push(portal(z0, i - 1));
                }
                if i + 1 < n {
                    portals.push(portal(z1, i + 1));
                }
                AiSection { id: i as u32, span_index: 0, corners: [Vec2::new(-6.0, z0), Vec2::new(6.0, z0), Vec2::new(6.0, z1), Vec2::new(-6.0, z1)], portals, no_go_lines: vec![], speed: 0, district: 0, flags: 0 }
            })
            .collect()
    }

    fn player(z: f32, forward: bool) -> PlayerFrame<'static> {
        PlayerFrame { position: Vec3::new(0.0, 0.0, z), direction: if forward { Vec3::Z } else { -Vec3::Z }, section: Some((z / 100.0) as u16), route: None, next_route_node: 0, reset_section: None, looking_backwards: false }
    }

    fn placer<'a>(sections: &'a [AiSection], random: &'a mut dyn FnMut() -> f32) -> Placer<'a> {
        Placer { sections, random }
    }

    #[test]
    fn forwards_extrapolation_records_the_portal_out_of_each_section() {
        let s = road(8);
        let f = extrapolate_route_forwards(4, 2, Vec2::new(0.0, 1.0), &s);
        assert_eq!(f.iter().map(|x| x.0).collect::<Vec<_>>(), vec![2, 3, 4, 5]);
        // section 2's portals are [back to 1, on to 3]; the walk leaves through portal 1
        assert!(f.iter().all(|x| x.1 == 1), "{f:?}");
        let b = extrapolate_route_forwards(3, 5, Vec2::new(0.0, -1.0), &s);
        assert_eq!(b.iter().map(|x| x.0).collect::<Vec<_>>(), vec![5, 4, 3]);
        assert!(b.iter().all(|x| x.1 == 0));
    }

    #[test]
    fn a_car_behind_the_player_lands_the_requested_distance_back_facing_the_same_way() {
        let s = road(8);
        let mut r = || 0.5;
        let mut p = placer(&s, &mut r);
        let frame = player(450.0, true);
        let pose = p.reset_behind_player(&frame, -60.0).expect("a pose behind the player");
        assert!((pose.position.z - 390.0).abs() < 1.0, "{:?}", pose.position);
        assert!(pose.position.x.abs() < 0.1);
        assert!(pose.direction.dot(Vec3::Z) > 0.99, "{:?}", pose.direction);
        // a player driving the other way: the car still follows the player
        let back = player(450.0, false);
        let pose = p.reset_behind_player(&back, -60.0).unwrap();
        assert!((pose.position.z - 510.0).abs() < 1.0, "{:?}", pose.position);
        assert!(pose.direction.dot(-Vec3::Z) > 0.99);
    }

    #[test]
    fn a_car_ahead_of_the_player_comes_on_facing_it() {
        let s = road(8);
        let mut r = || 0.5;
        let mut p = placer(&s, &mut r);
        let pose = p.reset_ahead_of_player(&player(150.0, true), 200.0).expect("a pose ahead");
        assert!((pose.position.z - 350.0).abs() < 1.0, "{:?}", pose.position);
        assert!(pose.direction.dot(Vec3::Z) < -0.99, "on-coming: {:?}", pose.direction);
    }

    #[test]
    fn grid_cars_take_alternate_sides_of_the_road() {
        let s = road(8);
        let mut r = || 0.5;
        let mut p = placer(&s, &mut r);
        let frame = player(450.0, true);
        let even = p.reset_behind_player_at_start(&frame, -20.0, 2).unwrap();
        let odd = p.reset_behind_player_at_start(&frame, -20.0, 1).unwrap();
        assert!(even.position.x * odd.position.x <= 0.0 && (even.position.x - odd.position.x).abs() > 1.0, "{:?} {:?}", even.position, odd.position);
        assert!(even.position.x.abs() <= 6.0 * 0.25 + 0.01 + 6.0 * 0.5);
        assert!((even.position.z - odd.position.z).abs() < 0.5);
    }

    #[test]
    fn away_from_the_player_needs_a_section_over_two_kilometres_off() {
        let s = road(40); // 4 km
        let mut calls = 0;
        let mut r = || {
            calls += 1;
            0.95
        };
        let mut p = placer(&s, &mut r);
        let pose = p.reset_away_from_player(&player(150.0, true)).expect("a far section");
        assert!(pose.position.z > 2150.0);
        assert_eq!(pose.direction, Vec3::X);
        // a short road has nothing that far away
        let short = road(10);
        let mut r2 = || 0.9;
        assert!(placer(&short, &mut r2).reset_away_from_player(&player(150.0, true)).is_none());
    }

    #[test]
    fn side_turnings_fall_back_to_ahead_on_the_route_and_a_looking_back_player_gets_none() {
        let s = road(8);
        let mut r = || 0.5;
        let mut p = placer(&s, &mut r);
        let frame = player(150.0, true);
        let pose = p.reset_ahead_from_side_turnings(&frame).expect("ahead on the road");
        assert!(pose.position.z > 150.0 + 150.0, "{:?}", pose.position);
        // at the end of the road nothing is ahead: a player looking backwards gets no reset
        let end = PlayerFrame { looking_backwards: true, ..player(790.0, true) };
        assert!(p.reset_ahead_from_side_turnings(&end).is_none());
    }

    #[test]
    fn dispatch_maps_the_types() {
        let s = road(8);
        let mut r = || 0.5;
        let mut p = placer(&s, &mut r);
        let frame = player(450.0, true);
        assert!(p.compute(ResetType::Standard, &frame, 0.0, 0).is_none());
        let behind = p.compute(ResetType::BehindPlayerRoadRage, &frame, -60.0, 0).unwrap();
        assert!(behind.position.z < 450.0);
        let ahead = p.compute(ResetType::AheadPlayerOnComing, &frame, 200.0, 0).unwrap();
        assert!(ahead.position.z > 450.0);
        // looking backwards turns the road-rage type into side turnings
        let back = PlayerFrame { looking_backwards: true, ..player(450.0, true) };
        let turned = p.compute(ResetType::BehindPlayerRoadRage, &back, -60.0, 0).unwrap();
        assert!(turned.position.z > 450.0);
    }

    #[test]
    fn a_routeless_player_gets_the_grid_car_behind_it() {
        let s = road(8);
        let mut r = || 0.5;
        let p = placer(&s, &mut r);
        let mut frame = player(450.0, true);
        frame.reset_section = Some(ResetSection { section: 4, start_portal: 1, end_portal: 0 });
        // section 4's portals are [to 3, to 5]; the pair runs 500 -> 400 m (backwards)
        let pose = p.reset_near_routeless_player(&frame).unwrap();
        assert!(pose.position.z < 450.0);
        // a route over the road keeps `route` unused here
        let mut route = Route::default();
        route.add_node(RouteNode { x: 0.0, y: 500.0, distance_to_checkpoint: 0.0, section: 4, portal: 1 });
        route.status = Status::Complete;
        assert_eq!(route.nodes().len(), 1);
    }

    #[test]
    fn a_standard_request_keeps_its_pose_on_the_pair_and_needs_one() {
        let s = road(8);
        let pair = ResetSection { section: 2, start_portal: 0, end_portal: 1 };
        let mut r = || 0.5;
        let mut p = placer(&s, &mut r);
        let frame = player(450.0, true);
        let request = Request { kind: ResetType::Standard, distance: 0.0, speed: 0.0, car_index: 0, standard: Some((pair, Vec3::new(0.5, 0.0, 250.0))), nearby: None };
        let pose = resolve(&mut p, &ResetManager::default(), &frame, &request).expect("on the pair");
        assert!((pose.position - Vec3::new(0.0, 0.0, 250.0)).length() < 1e-3, "{:?}", pose.position);
        let no_pair = Request { standard: None, ..request };
        assert!(resolve(&mut p, &ResetManager::default(), &frame, &no_pair).is_none());
    }

    #[test]
    fn a_road_rage_request_lands_behind_the_player_and_steps_clear_of_a_car_on_its_line() {
        use crate::steering_fan::{NearbyKind, NearbyVehicle};
        let s = road(8);
        let mut r = || 0.5;
        let mut p = placer(&s, &mut r);
        let frame = player(450.0, true);
        let open = Request { kind: ResetType::BehindPlayerRoadRage, distance: -60.0, speed: 0.0, car_index: 0, standard: None, nearby: None };
        let pose = resolve(&mut p, &ResetManager::default(), &frame, &open).unwrap();
        assert!((pose.position.z - 390.0).abs() < 1.0 && pose.position.x.abs() < 0.1, "{:?}", pose.position);
        assert!(pose.direction.dot(Vec3::Z) > 0.99, "{:?}", pose.direction);
        // a car stopped 4 m ahead of the pose, on its line: the sweep moves the pose sideways, along z unchanged
        let blocker = NearbyVehicle { velocity: Vec2::ZERO, centre: Vec2::new(0.0, 394.0), kind: NearbyKind::Traffic };
        let blocked = Request { nearby: Some(std::slice::from_ref(&blocker)), ..open };
        let moved = resolve(&mut p, &ResetManager::default(), &frame, &blocked).unwrap();
        assert!(moved.position.x.abs() >= 2.0 - 1e-4, "{:?}", moved.position);
        assert!((moved.position.z - pose.position.z).abs() < 1e-3, "{:?}", moved.position);
    }

    #[test]
    fn side_turnings_are_never_swept() {
        use crate::steering_fan::{NearbyKind, NearbyVehicle};
        let s = road(8);
        let frame = player(150.0, true);
        let mut r = || 0.5;
        let direct = placer(&s, &mut r).reset_ahead_from_side_turnings(&frame).unwrap();
        // a car on the pose's own line; type 5 reads no nearby cars (AvoidObstacles: 0x8279433C)
        let blocker = NearbyVehicle { velocity: Vec2::ZERO, centre: Vec2::new(direct.position.x, direct.position.z + 4.0), kind: NearbyKind::Traffic };
        let mut r2 = || 0.5;
        let mut p = placer(&s, &mut r2);
        let request = Request { kind: ResetType::FromTurningsRoadRage, distance: 0.0, speed: 0.0, car_index: 0, standard: None, nearby: Some(std::slice::from_ref(&blocker)) };
        assert_eq!(resolve(&mut p, &ResetManager::default(), &frame, &request).unwrap(), direct);
    }

    #[test]
    fn a_routeless_request_with_no_player_section_has_no_pose() {
        let s = road(8);
        let mut r = || 0.5;
        let mut p = placer(&s, &mut r);
        let lost = PlayerFrame { section: None, ..player(450.0, true) };
        let behind = Request { kind: ResetType::BehindPlayer, distance: -60.0, speed: 0.0, car_index: 0, standard: None, nearby: None };
        assert!(resolve(&mut p, &ResetManager::default(), &lost, &behind).is_none());
    }
}
