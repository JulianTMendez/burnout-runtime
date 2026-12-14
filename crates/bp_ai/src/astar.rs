//! `BrnAI::AStar` / `AStarNodePool` (Route/BrnAStar.h/.cpp): a greedy A* over the AI sections'
//! *portal* graph. Each node is a portal crossing: its ground-plane (x, z), the section it belongs
//! to, the section it leads into and its portal index. `f = cost_weight * g + h` with a weight
//! below 1 (0.25 low / 0.5 medium quality), so the search is deliberately greedy; it runs in up to
//! twelve passes with a growing live-node budget over a pool of 1024 nodes (4 hash buckets of 256,
//! at most 128 open).
use crate::data::{AiSection, Portal};
use crate::route::{Route, RouteNode, Status};
use glam::Vec2;

/// `AStarNodePool::KU_*`.
const HASH_MASK: u16 = 3;
const PARTITIONS: usize = 4;
const MAX_PARTITION_NODES: u16 = 256;
const MAX_OPEN_NODES: usize = 128;
const MAX_NODES: usize = 1024;
const INVALID_NODE: u16 = 0xFFFF;
pub const INVALID_PORTAL: u8 = 0xFF;
/// `AStar::KI_MAX_BLOCK_SECTION_COUNT` / `KI_MAX_ITERATIONS`.
pub const MAX_BLOCK_SECTIONS: usize = 16;
pub const MAX_ITERATIONS: usize = 12;
/// `KAF_QUALITY_COST_WEIGHTS` (flt_820C47C0).
const QUALITY_COST_WEIGHTS: [f32; 2] = [0.25, 0.5];
/// `KAI_ITERATION_NODE_BUDGET` (dword_820C4790): the live-node budget of each pass.
const ITERATION_NODE_BUDGET: [u32; MAX_ITERATIONS] = [128, 256, 384, 512, 576, 640, 704, 768, 832, 896, 960, i32::MAX as u32];
/// `KF_EUCLIDEAN_BIAS` (flt_820C478C).
const EUCLIDEAN_BIAS: f32 = 500.0;
const BUILDROUTE_DOT_SEED: f32 = -2.0;
const ZERO_EPSILON: f32 = 1.192_092_9e-7;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Quality {
    Low = 0,
    Medium = 1,
}

/// `AStarDistanceFunction`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum DistanceFunction {
    #[default]
    Euclidean = 0,
    EuclideanXBiased,
    EuclideanYBiased,
    Manhattan,
    Diagonal,
}

impl DistanceFunction {
    /// `RaceEventData::mu8AStarType` / the game-mode parameter's index into the enum.
    pub fn from_index(i: u8) -> Self {
        match i {
            1 => Self::EuclideanXBiased,
            2 => Self::EuclideanYBiased,
            3 => Self::Manhattan,
            4 => Self::Diagonal,
            _ => Self::Euclidean,
        }
    }
    pub fn distance(self, a: Vec2, b: Vec2) -> f32 {
        let (dx, dy) = (a.x - b.x, a.y - b.y);
        match self {
            Self::Euclidean => (dx * dx + dy * dy).sqrt(),
            Self::EuclideanXBiased => ((dx * EUCLIDEAN_BIAS).powi(2) + dy * dy).sqrt(),
            Self::EuclideanYBiased => (dx * dx + (dy * EUCLIDEAN_BIAS).powi(2)).sqrt(),
            Self::Manhattan => dy.abs() + dx.abs(),
            Self::Diagonal => {
                let (ax, ay) = (dx.abs(), dy.abs());
                if ax - ay >= 0.0 { ax } else { ay }
            }
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct Node {
    position: Vec2,
    cost: f32,
    heuristic: f32,
    parent: u16,
    section: u16,
    link_section: u16,
    portal: u8,
    open: bool,
}

#[derive(Debug, Clone)]
struct NodePool {
    nodes: Vec<Node>,
    open: Vec<u16>,
    counts: [u16; PARTITIONS],
}

impl NodePool {
    fn new() -> Self {
        let blank = Node { position: Vec2::ZERO, cost: 0.0, heuristic: 0.0, parent: INVALID_NODE, section: 0, link_section: 0, portal: 0, open: false };
        Self { nodes: vec![blank; MAX_NODES], open: Vec::with_capacity(MAX_OPEN_NODES), counts: [0; PARTITIONS] }
    }
    fn reset(&mut self) {
        self.counts = [0; PARTITIONS];
        self.open.clear();
    }
    fn live_nodes(&self) -> u32 {
        self.counts.iter().map(|&c| c as u32).sum()
    }
    /// `NewNode @0x82774A20`: None when the bucket (256) or the open set (128) is full.
    fn new_node(&mut self, position: Vec2, link_section: u16, section: u16, portal: u8) -> Option<u16> {
        let bucket = (section & HASH_MASK) as usize;
        let count = self.counts[bucket];
        if count >= MAX_PARTITION_NODES || self.open.len() >= MAX_OPEN_NODES {
            return None;
        }
        let index = ((bucket as u16) << 8) + count;
        self.nodes[index as usize] = Node { position, cost: 0.0, heuristic: 0.0, parent: INVALID_NODE, section, link_section, portal, open: true };
        self.open.push(index);
        self.counts[bucket] += 1;
        Some(index)
    }
    /// `ExtractBestOpenNode @0x82767788`: pop the open node with the lowest `cost * weight + h`
    /// (first wins ties), swapping the last open entry into its place.
    fn extract_best_open(&mut self, cost_weight: f32) -> Option<u16> {
        let mut best: Option<(usize, f32)> = None;
        for (slot, &index) in self.open.iter().enumerate() {
            let n = &self.nodes[index as usize];
            let score = n.cost * cost_weight + n.heuristic;
            if score < best.map_or(f32::MAX, |b| b.1) {
                best = Some((slot, score));
            }
        }
        let (slot, _) = best?;
        let index = self.open[slot];
        self.nodes[index as usize].open = false;
        self.open.swap_remove(slot);
        Some(index)
    }
    /// `FindNode @0x82767978`: linear over the bucket's live prefix.
    fn find_node(&self, section: u16, portal: u8) -> Option<u16> {
        let bucket = (section & HASH_MASK) as u16;
        let first = bucket << 8;
        (first..first + self.counts[bucket as usize]).find(|&i| {
            let n = &self.nodes[i as usize];
            n.section == section && n.portal == portal
        })
    }
}

/// `BrnAI::AStar`.
#[derive(Debug, Clone)]
pub struct AStar {
    pool: NodePool,
    end_position: Vec2,
    distance_function: DistanceFunction,
    best: Option<u16>,
    status: Status,
    iteration: usize,
    cost_weight: f32,
    block_section_ids: Vec<u32>,
    end_section: u16,
    use_ai_shortcuts: bool,
    in_progress: bool,
}

impl Default for AStar {
    fn default() -> Self {
        Self::new()
    }
}

impl AStar {
    pub fn new() -> Self {
        Self {
            pool: NodePool::new(),
            end_position: Vec2::ZERO,
            distance_function: DistanceFunction::Euclidean,
            best: None,
            status: Status::Uninitialised,
            iteration: 0,
            cost_weight: -1.0,
            block_section_ids: Vec::new(),
            end_section: 0,
            use_ai_shortcuts: false,
            in_progress: false,
        }
    }
    pub fn is_in_progress(&self) -> bool {
        self.in_progress
    }
    pub fn status(&self) -> Status {
        self.status
    }

    /// `Prepare @0x82774AE8`: seed a search with the start node as the best node.
    pub fn prepare(&mut self, start: Vec2, end: Vec2, start_section: u16, end_section: u16, quality: Quality, distance_function: DistanceFunction, use_ai_shortcuts: bool) -> bool {
        self.end_position = end;
        self.in_progress = true;
        self.end_section = end_section;
        self.use_ai_shortcuts = use_ai_shortcuts;
        self.iteration = 0;
        self.status = Status::Uninitialised;
        self.cost_weight = QUALITY_COST_WEIGHTS[quality as usize];
        self.distance_function = distance_function;
        self.pool.reset();
        self.block_section_ids.clear();
        let index = self.pool.new_node(start, start_section, start_section, INVALID_PORTAL).expect("an empty pool holds the start node");
        let h = distance_function.distance(start, end);
        let n = &mut self.pool.nodes[index as usize];
        n.cost = 0.0;
        n.heuristic = h;
        self.best = Some(index);
        true
    }

    /// `AddBlockSectionId @0x8278C418`: ignored past [`MAX_BLOCK_SECTIONS`].
    pub fn add_block_section_id(&mut self, section_id: u32) {
        if self.block_section_ids.len() < MAX_BLOCK_SECTIONS {
            self.block_section_ids.push(section_id);
        }
    }

    /// `Compute @0x82774C90`: one pass. While the live-node budget of this pass holds, pop the best
    /// open node; finish when its own section is the goal (COMPLETE) or the open set is empty
    /// (BLOCKED); otherwise expand through its LINK section's portals, relaxing or seeding the
    /// neighbours. A full pool ends the pass as PARTIAL.
    pub fn compute(&mut self, sections: &[AiSection]) {
        debug_assert!(self.status == Status::Uninitialised && self.iteration < MAX_ITERATIONS);
        let budget = ITERATION_NODE_BUDGET[self.iteration.min(MAX_ITERATIONS - 1)];
        while self.pool.live_nodes() <= budget {
            let Some(best_index) = self.pool.extract_best_open(self.cost_weight) else {
                self.status = Status::Blocked;
                self.in_progress = false;
                break;
            };
            self.best = Some(best_index);
            let best = self.pool.nodes[best_index as usize];
            if best.section == self.end_section {
                self.status = Status::Complete;
                self.in_progress = false;
                break;
            }
            let section_index = best.link_section;
            let Some(section) = sections.get(section_index as usize) else { continue };
            for (portal_index, portal) in section.portals.iter().enumerate() {
                if !self.expand(sections, &best, best_index, section, section_index, portal_index as u8, portal) {
                    // Pool exhausted: C++ sets PARTIAL / !mbInProgress and `goto next_iteration`
                    // (BrnAStar.cpp Compute), which skips the rest of this node's portals but
                    // still re-tests the budget `while` -- the pass does NOT return here.
                    self.in_progress = false;
                    self.status = Status::Partial;
                    break;
                }
            }
        }
        self.iteration += 1;
    }

    /// One portal of the expanded section. `false` when no node could be allocated.
    #[allow(clippy::too_many_arguments)]
    fn expand(&mut self, sections: &[AiSection], best: &Node, best_index: u16, section: &AiSection, section_index: u16, portal_index: u8, portal: &Portal) -> bool {
        let position = Vec2::new(portal.position.x, portal.position.z);
        // skip the portal we arrived through
        if position == best.position {
            return true;
        }
        let Some(link) = sections.get(portal.link_section as usize) else { return true };
        if self.block_section_ids.contains(&link.id) {
            return true;
        }
        // no-go gate: a non-no-go section may not lead into a no-go section
        if section.flags & AiSection::FLAG_NO_GO == 0 && link.flags & AiSection::FLAG_NO_GO != 0 {
            return true;
        }
        // AI-shortcut gate: only a shortcut section may lead into a shortcut unless shortcuts are on
        if !self.use_ai_shortcuts && section.flags & AiSection::FLAG_AI_SHORTCUT == 0 && link.flags & AiSection::FLAG_AI_SHORTCUT != 0 {
            return true;
        }
        let df = self.distance_function;
        match self.pool.find_node(section_index, portal_index) {
            Some(existing) => {
                let n = &mut self.pool.nodes[existing as usize];
                if n.open {
                    let tentative = best.cost + df.distance(best.position, n.position);
                    if tentative < n.cost {
                        n.cost = tentative;
                        n.parent = best_index;
                    }
                }
            }
            None => {
                let Some(index) = self.pool.new_node(position, portal.link_section, section_index, portal_index) else { return false };
                let n = &mut self.pool.nodes[index as usize];
                n.parent = best_index;
                n.cost = best.cost + df.distance(best.position, position);
                n.heuristic = df.distance(position, self.end_position);
            }
        }
        true
    }

    /// `BuildRoute @0x8278C210` (dispatcher): copy the status, empty the route when BLOCKED, else
    /// back-trace the best node into it.
    pub fn build_route(&self, sections: &[AiSection], route: &mut Route) {
        debug_assert!(self.status != Status::Uninitialised && !self.in_progress);
        route.status = self.status;
        if self.status == Status::Blocked {
            route.clear();
            return;
        }
        if let Some(best) = self.best {
            self.build_route_from(sections, best, route);
        }
    }

    /// `BuildRoute(AStarNode*, Route*) @0x8277F930`.
    fn build_route_from(&self, sections: &[AiSection], best_index: u16, route: &mut Route) {
        // 1. trace to the start node (never buffered), goal side first
        let mut traced: Vec<RouteNode> = Vec::new();
        let mut node = &self.pool.nodes[best_index as usize];
        while node.parent != INVALID_NODE && traced.len() < MAX_NODES {
            traced.push(RouteNode { x: node.position.x, y: node.position.y, distance_to_checkpoint: 0.0, section: node.section, portal: node.portal });
            node = &self.pool.nodes[node.parent as usize];
        }
        // 2. emit [count-1 .. 1]: start side to goal side, dropping the goal-side best node itself
        for i in (1..traced.len()).rev() {
            route.add_node(traced[i]);
        }
        // 3. one extrapolated exit node through the goal section's best-aligned portal
        if route.node_count() >= 2 {
            let nodes = route.nodes();
            let (last, prev) = (nodes[nodes.len() - 1], nodes[nodes.len() - 2]);
            let (dx, dy) = (last.x - prev.x, last.y - prev.y);
            let inv = 1.0 / (dx * dx + dy * dy).sqrt();
            let travel = Vec2::new(dx * inv, dy * inv);
            let exit_section = self.pool.nodes[best_index as usize].section;
            let Some(end_section) = sections.get(exit_section as usize) else { return };
            let (mut best_portal, mut best_dot) = (0u8, BUILDROUTE_DOT_SEED);
            for (i, portal) in end_section.portals.iter().enumerate() {
                let delta = Vec2::new(portal.position.x - last.x, portal.position.z - last.y);
                if !(delta.x.abs() > ZERO_EPSILON) && !(delta.y.abs() > ZERO_EPSILON) {
                    continue;
                }
                let inv = 1.0 / (delta.x * delta.x + delta.y * delta.y).sqrt();
                let dot = delta.x * inv * travel.x + delta.y * inv * travel.y;
                if dot > best_dot {
                    best_dot = dot;
                    best_portal = i as u8;
                }
            }
            if let Some(p) = end_section.portals.get(best_portal as usize) {
                route.add_node(RouteNode { x: p.position.x, y: p.position.z, distance_to_checkpoint: 0.0, section: exit_section, portal: best_portal });
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::data::tests::strip;
    use crate::router::{find_route, RaceRouteRequest};
    use glam::Vec3;

    #[test]
    fn distance_functions_match_the_retail_leaf_heuristics() {
        let (a, b) = (Vec2::new(0.0, 0.0), Vec2::new(3.0, 4.0));
        assert_eq!(DistanceFunction::Euclidean.distance(a, b), 5.0);
        assert_eq!(DistanceFunction::Manhattan.distance(a, b), 7.0);
        assert_eq!(DistanceFunction::Diagonal.distance(a, b), 4.0);
        assert!((DistanceFunction::EuclideanXBiased.distance(a, b) - ((1500.0f32).powi(2) + 16.0).sqrt()).abs() < 1e-2);
        assert!((DistanceFunction::EuclideanYBiased.distance(a, b) - (9.0 + (2000.0f32).powi(2)).sqrt()).abs() < 1e-2);
    }

    #[test]
    fn extract_best_takes_the_lowest_weighted_score_and_compacts_the_open_set() {
        let mut pool = NodePool::new();
        let a = pool.new_node(Vec2::ZERO, 1, 0, 0).unwrap();
        let b = pool.new_node(Vec2::ZERO, 1, 1, 0).unwrap();
        let c = pool.new_node(Vec2::ZERO, 1, 2, 0).unwrap();
        for (i, (cost, h)) in [(10.0, 100.0), (10.0, 20.0), (10.0, 50.0)].into_iter().enumerate() {
            let n = &mut pool.nodes[[a, b, c][i] as usize];
            n.cost = cost;
            n.heuristic = h;
        }
        assert_eq!(pool.extract_best_open(0.5), Some(b));
        assert!(!pool.nodes[b as usize].open);
        assert_eq!(pool.open.len(), 2);
        assert_eq!(pool.extract_best_open(0.5), Some(c));
        assert_eq!(pool.extract_best_open(0.5), Some(a));
        assert_eq!(pool.extract_best_open(0.5), None);
    }

    #[test]
    fn pool_refuses_a_129th_open_node() {
        let mut pool = NodePool::new();
        for i in 0..128u16 {
            assert!(pool.new_node(Vec2::ZERO, 0, i, 0).is_some());
        }
        assert!(pool.new_node(Vec2::ZERO, 0, 200, 0).is_none());
    }

    #[test]
    fn a_strip_routes_from_one_end_to_the_other() {
        let sections = strip(10, 0);
        let route = find_route(&sections, &RaceRouteRequest::new(Vec3::new(0.0, 0.0, 5.0), 0, 8)).unwrap();
        assert_eq!(route.status, Status::Complete);
        assert!(route.node_count() >= 2);
        // nodes run along the strip toward the goal, nearest first
        let ys: Vec<f32> = route.nodes().iter().map(|n| n.y).collect();
        assert!(ys.windows(2).all(|w| w[1] > w[0]), "{ys:?}");
        assert!(route.distance() > 100.0);
        // the goal test needs a second portal in the goal section: the exit node sits on it
        assert_eq!(route.nodes().last().unwrap().section, 8);
        assert_eq!(route.nodes().last().unwrap().y, 180.0);
    }

    #[test]
    fn blocking_the_only_way_gives_a_blocked_empty_route() {
        let sections = strip(10, 0);
        let mut request = RaceRouteRequest::new(Vec3::new(0.0, 0.0, 5.0), 0, 8);
        request.block_sections = vec![sections[5].id];
        let route = find_route(&sections, &request).unwrap();
        assert_eq!(route.status, Status::Blocked);
        assert_eq!(route.node_count(), 0);
    }

    #[test]
    fn a_no_go_section_cannot_be_entered_from_a_normal_one() {
        let mut sections = strip(8, 0);
        sections[3].flags = AiSection::FLAG_NO_GO;
        let route = find_route(&sections, &RaceRouteRequest::new(Vec3::new(0.0, 0.0, 5.0), 0, 6)).unwrap();
        assert_eq!(route.status, Status::Blocked);
    }
}
