//! `BrnAI::Route` (Route/BrnRoute.h/.cpp): the ordered node list the pathfinder produces.
use glam::Vec2;

/// `Route::KI_MAX_NODES`.
pub const MAX_NODES: usize = 320;

/// `Route::Status`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Status {
    #[default]
    Uninitialised = 0,
    Complete = 1,
    Partial = 2,
    Blocked = 3,
}

/// `BrnAI::RouteNode`: world (x, z), the distance left to the checkpoint, and the AI section and
/// portal the node sits on.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RouteNode {
    pub x: f32,
    /// World Z (retail `mfY`: the route works on the ground plane).
    pub y: f32,
    pub distance_to_checkpoint: f32,
    pub section: u16,
    pub portal: u8,
}

impl RouteNode {
    pub fn position(&self) -> Vec2 {
        Vec2::new(self.x, self.y)
    }
}

#[derive(Debug, Clone, Default)]
pub struct Route {
    nodes: Vec<RouteNode>,
    pub default_start_node: i32,
    pub status: Status,
}

impl Route {
    pub fn nodes(&self) -> &[RouteNode] {
        &self.nodes
    }
    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }
    pub fn node(&self, i: usize) -> Option<&RouteNode> {
        self.nodes.get(i)
    }
    /// Empty the node list (`miNodeCount = 0`).
    pub fn clear(&mut self) {
        self.nodes.clear();
    }
    /// `GetDistance`: node 0's distance to the checkpoint, i.e. the whole route length.
    pub fn distance(&self) -> f32 {
        self.nodes.first().map_or(0.0, |n| n.distance_to_checkpoint)
    }

    /// `AddNode @0x827642A0`: false when full; a node at the last node's (x, y) is a duplicate and
    /// is dropped but reported as success.
    pub fn add_node(&mut self, node: RouteNode) -> bool {
        if self.nodes.len() >= MAX_NODES {
            return false;
        }
        if let Some(last) = self.nodes.last() {
            if last.x == node.x && last.y == node.y {
                return true;
            }
        }
        self.nodes.push(node);
        true
    }

    /// `Prepare @0x82767B98`: fill each node's distance with the planar length from it forward to
    /// the last node (node 0 holds the whole route), then record the default start node.
    pub fn prepare(&mut self, default_start_node: i32) -> bool {
        let n = self.nodes.len();
        let mut accumulated = 0.0f32;
        for i in (0..n.saturating_sub(1)).rev() {
            self.nodes[i + 1].distance_to_checkpoint = accumulated;
            accumulated += self.nodes[i].position().distance(self.nodes[i + 1].position());
        }
        if n > 0 {
            self.nodes[0].distance_to_checkpoint = accumulated;
            debug_assert!(default_start_node < n as i32, "Can't default to node {default_start_node} in a route with {n} sections");
        }
        self.default_start_node = default_start_node;
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn node(x: f32, y: f32) -> RouteNode {
        RouteNode { x, y, distance_to_checkpoint: 0.0, section: 0, portal: 0 }
    }

    #[test]
    fn duplicates_are_dropped_and_capacity_is_capped() {
        let mut r = Route::default();
        assert!(r.add_node(node(0.0, 0.0)));
        assert!(r.add_node(node(0.0, 0.0)));
        assert_eq!(r.node_count(), 1);
        for i in 1..MAX_NODES {
            assert!(r.add_node(node(i as f32, 0.0)));
        }
        assert_eq!(r.node_count(), MAX_NODES);
        assert!(!r.add_node(node(1000.0, 0.0)));
    }

    #[test]
    fn prepare_accumulates_distance_to_the_last_node() {
        let mut r = Route::default();
        for (x, y) in [(0.0, 0.0), (0.0, 30.0), (40.0, 30.0)] {
            r.add_node(node(x, y));
        }
        r.status = Status::Complete;
        r.prepare(0);
        let d: Vec<f32> = r.nodes().iter().map(|n| n.distance_to_checkpoint).collect();
        assert_eq!(d, vec![70.0, 40.0, 0.0]);
        assert_eq!(r.distance(), 70.0);
    }
}
