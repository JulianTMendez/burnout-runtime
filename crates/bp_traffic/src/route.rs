//! Host-side lane-graph pathfinding (HOST VALUE: retail rivals use the race AI's A* over the
//! navigation graph, which is not recovered; this searches the traffic lane graph instead).
//! Nodes are lanes, edges are `Section::forward` links, cost is the lane length.

use crate::{LaneId, TrafficData};
use glam::Vec3;
use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap};

/// A lane within this distance (metres) of the goal, by any rung centre, ends the search.
pub const GOAL_RADIUS: f32 = 30.;
/// Search budget (lanes popped) so a goal that is unreachable cannot stall a tick.
const MAX_EXPANSIONS: usize = 60_000;

struct Entry {
    f: f32,
    lane: LaneId,
}
impl PartialEq for Entry {
    fn eq(&self, o: &Self) -> bool {
        self.f == o.f
    }
}
impl Eq for Entry {}
impl PartialOrd for Entry {
    fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}
impl Ord for Entry {
    fn cmp(&self, o: &Self) -> Ordering {
        // min-heap on f
        o.f.total_cmp(&self.f)
    }
}

fn end_of(data: &TrafficData, lane: LaneId) -> Option<Vec3> {
    let (h, s) = data.lane(lane)?;
    Some(h.rungs[s.rung_offset + s.segments()].centre())
}

/// Whether the lane passes within [`GOAL_RADIUS`] of `goal`.
pub fn lane_reaches(data: &TrafficData, lane: LaneId, goal: Vec3) -> bool {
    let Some((h, s)) = data.lane(lane) else { return false };
    let r2 = GOAL_RADIUS * GOAL_RADIUS;
    (0..=s.segments()).any(|i| h.rungs[s.rung_offset + i].centre().distance_squared(goal) < r2)
}

/// The lanes to drive from `from` (inclusive) to a lane passing within [`GOAL_RADIUS`] of `goal`.
pub fn find_route(data: &TrafficData, from: LaneId, goal: Vec3) -> Option<Vec<LaneId>> {
    let mut open = BinaryHeap::new();
    let mut cost: HashMap<LaneId, f32> = HashMap::new();
    let mut parent: HashMap<LaneId, LaneId> = HashMap::new();
    let h = |l: LaneId| end_of(data, l).map_or(0., |e| (e.distance(goal) - GOAL_RADIUS).max(0.));
    cost.insert(from, 0.);
    open.push(Entry { f: h(from), lane: from });
    let mut expansions = 0;
    while let Some(Entry { lane, .. }) = open.pop() {
        if lane_reaches(data, lane, goal) {
            let mut path = vec![lane];
            let mut at = lane;
            while let Some(&p) = parent.get(&at) {
                path.push(p);
                at = p;
            }
            path.reverse();
            return Some(path);
        }
        expansions += 1;
        if expansions > MAX_EXPANSIONS {
            return None;
        }
        let Some((_, section)) = data.lane(lane) else { continue };
        let here = cost[&lane];
        for next in section.forward.iter().flatten().copied() {
            let Some((_, ns)) = data.lane(next) else { continue };
            let c = here + ns.length.max(1.);
            if cost.get(&next).is_none_or(|&old| c < old) {
                cost.insert(next, c);
                parent.insert(next, lane);
                open.push(Entry { f: c + h(next), lane: next });
            }
        }
    }
    None
}

/// Which way the route turns at the next junction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Turn {
    Straight,
    Left,
    Right,
}

/// Heading change (degrees, +left / -right: the world is right-handed and a car's nose points along +z, so its left is
/// +x) from the end of `a` to the start
/// of `b`, using the final and first segments' directions.
fn heading_change(data: &TrafficData, a: LaneId, b: LaneId) -> Option<f32> {
    let (ha, sa) = data.lane(a)?;
    let (hb, sb) = data.lane(b)?;
    let n = sa.segments();
    let da = (ha.rungs[sa.rung_offset + n].centre() - ha.rungs[sa.rung_offset + n - 1].centre()).normalize_or_zero();
    // look a few rungs into b so a short connector lane still shows the real exit direction
    let k = sb.segments().min(3);
    let db = (hb.rungs[sb.rung_offset + k].centre() - hb.rungs[sb.rung_offset].centre()).normalize_or_zero();
    let cross = da.cross(db).y;
    Some(cross.atan2(da.dot(db)).to_degrees())
}

/// The first non-straight turn along `route` (lanes starting with the one the car is on) and the
/// distance in metres from `position` to it, or `None` when the route goes straight to the end.
/// A turn is a heading change over 30 degrees across one link, or a fork where the chosen exit
/// differs from the straightest option by more than 30 degrees.
pub fn next_turn(data: &TrafficData, route: &[LaneId], position: Vec3) -> Option<(Turn, f32)> {
    let mut travelled_from = position;
    let mut distance = 0.;
    for pair in route.windows(2) {
        let end = end_of(data, pair[0])?;
        distance += travelled_from.distance(end);
        travelled_from = end;
        let change = heading_change(data, pair[0], pair[1])?;
        let (_, section) = data.lane(pair[0])?;
        // the straightest alternative at a fork
        let forks = section.forward.iter().flatten().count() > 1;
        let straightest = section.forward.iter().flatten().filter_map(|&l| heading_change(data, pair[0], l)).map(f32::abs).fold(f32::MAX, f32::min);
        let turning = change.abs() > 30. || (forks && change.abs() - straightest > 30.);
        if turning {
            return Some((if change > 0. { Turn::Left } else { Turn::Right }, distance));
        }
        if distance > 600. {
            break;
        }
    }
    None
}
