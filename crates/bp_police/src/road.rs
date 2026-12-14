//! The road network as police see it: MW's `WRoadNav` (`kPathCop`) over Burnout's AI sections
//! (`bp_ai::AiSection`, AI.DAT). A section is a convex quad of road; its portals lead to the
//! sections it touches. Junction sections carry `AiSection::FLAG_JUNCTION` (MW `IsDecision()`).
//!
//! [`RoadGraph`] is the query surface every police module uses, so tests can run on the synthetic
//! [`GridRoads`] without game data.
use bp_ai::{AiSection, SectionLookup};
use glam::{Vec2, Vec3};
use std::sync::Arc;

/// Section index (`AiSection` position in AI.DAT, `Portal::link_section`).
pub type SectionId = u16;

pub trait RoadGraph {
    fn section_count(&self) -> usize;
    /// Nearest drivable section to a world position (`FindNearestAISection`).
    fn nearest(&self, position: Vec3) -> Option<SectionId>;
    /// Ground-plane centre with the section's height.
    fn centre(&self, s: SectionId) -> Vec3;
    /// Sections reachable through `s`'s portals (deduplicated, drivable only).
    fn neighbours(&self, s: SectionId) -> Vec<SectionId>;
    /// MW `IsDecision()`: a junction (more than one way on).
    fn is_junction(&self, s: SectionId) -> bool;
    /// Not drivable (no-go / AI shortcut).
    fn is_blocked(&self, s: SectionId) -> bool;
    /// Road width across `direction` (ground plane), metres.
    fn width(&self, s: SectionId, direction: Vec2) -> f32;
    /// Length of the section along `direction`, metres.
    fn length(&self, s: SectionId, direction: Vec2) -> f32;
    /// Is the ground-plane point inside the section?
    fn contains(&self, s: SectionId, p: Vec2) -> bool;
    /// A fast road (MW's highway search speed applies, `AIActionTraffic` `mTargetSpeedHighway`).
    fn is_highway(&self, _s: SectionId) -> bool {
        false
    }
}

/// Ground-plane direction from `a` to `b` (zero if they coincide).
pub fn ground_dir(a: Vec3, b: Vec3) -> Vec2 {
    (Vec2::new(b.x, b.z) - Vec2::new(a.x, a.z)).normalize_or_zero()
}

/// Walk the network forward from `start` along `heading`, choosing at each step the neighbour that
/// best continues the current direction, until `distance` metres have been covered. Returns the
/// sections visited (start included). MW `WRoadNav::IncNavPosition` along a cookie trail.
pub fn walk_forward(g: &dyn RoadGraph, start: SectionId, heading: Vec2, distance: f32) -> Vec<SectionId> {
    let mut path = vec![start];
    let mut dir = heading.normalize_or_zero();
    let mut covered = 0.0;
    let mut here = start;
    while covered < distance && path.len() < 512 {
        let c = g.centre(here);
        let next = g
            .neighbours(here)
            .into_iter()
            .filter(|n| !path.contains(n) && !g.is_blocked(*n))
            .map(|n| (n, ground_dir(c, g.centre(n)).dot(dir)))
            .filter(|(_, d)| *d > 0.0)
            .max_by(|a, b| a.1.total_cmp(&b.1));
        let Some((n, _)) = next else { break };
        let step = Vec2::new(c.x, c.z).distance(Vec2::new(g.centre(n).x, g.centre(n).z));
        let nd = ground_dir(c, g.centre(n));
        if nd != Vec2::ZERO {
            dir = nd;
        }
        covered += step;
        path.push(n);
        here = n;
    }
    path
}

/// Length of the road segment `s` lies on: MW's segment is the stretch between two junctions, which
/// a network split into short sections (AI.DAT, `road_build`) spreads over several. Walks both ways
/// along `direction` through non-junction sections and sums their lengths.
pub fn segment_length(g: &dyn RoadGraph, s: SectionId, direction: Vec2) -> f32 {
    if g.is_junction(s) {
        return g.length(s, direction);
    }
    let mut total = g.length(s, direction);
    for sign in [1.0f32, -1.0] {
        let mut prev = s;
        let mut here = s;
        let mut dir = direction * sign;
        for _ in 0..64 {
            let c = g.centre(here);
            let next = g
                .neighbours(here)
                .into_iter()
                .filter(|n| *n != prev && !g.is_junction(*n) && !g.is_blocked(*n))
                .map(|n| (n, ground_dir(c, g.centre(n)).dot(dir)))
                .filter(|(_, d)| *d > 0.5)
                .max_by(|a, b| a.1.total_cmp(&b.1));
            let Some((n, _)) = next else { break };
            dir = ground_dir(c, g.centre(n));
            total += g.length(n, dir);
            prev = here;
            here = n;
        }
    }
    total
}

/// Breadth-first path (fewest sections) between two sections, avoiding blocked ones.
pub fn shortest_path(g: &dyn RoadGraph, from: SectionId, to: SectionId, max_nodes: usize) -> Option<Vec<SectionId>> {
    use std::collections::{HashMap, VecDeque};
    if from == to {
        return Some(vec![from]);
    }
    let mut prev: HashMap<SectionId, SectionId> = HashMap::new();
    let mut queue = VecDeque::from([from]);
    prev.insert(from, from);
    while let Some(s) = queue.pop_front() {
        if prev.len() > max_nodes {
            return None;
        }
        for n in g.neighbours(s) {
            if g.is_blocked(n) || prev.contains_key(&n) {
                continue;
            }
            prev.insert(n, s);
            if n == to {
                let mut path = vec![to];
                let mut at = to;
                while at != from {
                    at = prev[&at];
                    path.push(at);
                }
                path.reverse();
                return Some(path);
            }
            queue.push_back(n);
        }
    }
    None
}

/// [`RoadGraph`] over the retail AI sections.
#[derive(Clone)]
pub struct AiSectionGraph {
    pub sections: Arc<Vec<AiSection>>,
    pub lookup: Arc<SectionLookup>,
}

impl AiSectionGraph {
    pub fn new(sections: Arc<Vec<AiSection>>, lookup: Arc<SectionLookup>) -> Self {
        Self { sections, lookup }
    }
    fn get(&self, s: SectionId) -> Option<&AiSection> {
        self.sections.get(s as usize)
    }
}

impl RoadGraph for AiSectionGraph {
    fn section_count(&self) -> usize {
        self.sections.len()
    }
    fn nearest(&self, position: Vec3) -> Option<SectionId> {
        self.lookup.nearest(position)
    }
    fn centre(&self, s: SectionId) -> Vec3 {
        self.get(s).map_or(Vec3::ZERO, AiSection::middle)
    }
    fn neighbours(&self, s: SectionId) -> Vec<SectionId> {
        let mut out: Vec<SectionId> = Vec::new();
        if let Some(sec) = self.get(s) {
            for p in &sec.portals {
                let n = p.link_section;
                if n != s && (n as usize) < self.sections.len() && !out.contains(&n) && !self.is_blocked(n) {
                    out.push(n);
                }
            }
        }
        out
    }
    fn is_junction(&self, s: SectionId) -> bool {
        self.get(s).is_some_and(|x| x.flags & AiSection::FLAG_JUNCTION != 0 || x.portals.len() > 2)
    }
    fn is_blocked(&self, s: SectionId) -> bool {
        self.get(s).map_or(true, AiSection::unsuitable_for_lookup)
    }
    fn width(&self, s: SectionId, direction: Vec2) -> f32 {
        self.get(s).map_or(0.0, |x| bp_ai::reset::section_width(x, direction))
    }
    fn length(&self, s: SectionId, direction: Vec2) -> f32 {
        let Some(x) = self.get(s) else { return 0.0 };
        let d = direction.normalize_or_zero();
        let (lo, hi) = x.corners.iter().fold((f32::MAX, f32::MIN), |(lo, hi), c| (lo.min(c.dot(d)), hi.max(c.dot(d))));
        (hi - lo).max(0.0)
    }
    fn contains(&self, s: SectionId, p: Vec2) -> bool {
        self.get(s).is_some_and(|x| x.is_inside(p))
    }
    /// DESIGN: Burnout's AI sections carry a speed band (`muSpeed`, 0 slowest .. 4 fastest); the two fastest
    /// bands are the highways.
    fn is_highway(&self, s: SectionId) -> bool {
        self.get(s).is_some_and(|x| x.speed >= 3)
    }
}

/// Synthetic Manhattan grid for tests: `n x n` junctions `spacing` m apart joined by straight road
/// sections (each block edge is one section, each crossing one junction section). Road width 12 m.
#[derive(Debug, Clone)]
pub struct GridRoads {
    pub n: usize,
    pub spacing: f32,
    centres: Vec<Vec3>,
    links: Vec<Vec<SectionId>>,
    junction: Vec<bool>,
    along_x: Vec<bool>,
    pub blocked: Vec<bool>,
}

impl GridRoads {
    pub const WIDTH: f32 = 12.0;

    pub fn new(n: usize, spacing: f32) -> Self {
        let mut g = GridRoads { n, spacing, centres: vec![], links: vec![], junction: vec![], along_x: vec![], blocked: vec![] };
        let j = |i: usize, k: usize| (i * n + k) as SectionId;
        for i in 0..n {
            for k in 0..n {
                g.centres.push(Vec3::new(i as f32 * spacing, 0.0, k as f32 * spacing));
                g.links.push(vec![]);
                g.junction.push(true);
                g.along_x.push(false);
            }
        }
        let road = |g: &mut GridRoads, a: SectionId, b: SectionId, along_x: bool| {
            let id = g.centres.len() as SectionId;
            g.centres.push((g.centres[a as usize] + g.centres[b as usize]) * 0.5);
            g.links.push(vec![a, b]);
            g.junction.push(false);
            g.along_x.push(along_x);
            g.links[a as usize].push(id);
            g.links[b as usize].push(id);
        };
        for i in 0..n {
            for k in 0..n {
                if i + 1 < n {
                    road(&mut g, j(i, k), j(i + 1, k), true);
                }
                if k + 1 < n {
                    road(&mut g, j(i, k), j(i, k + 1), false);
                }
            }
        }
        g.blocked = vec![false; g.centres.len()];
        g
    }
    /// The junction section at grid cell (i, k).
    pub fn junction_at(&self, i: usize, k: usize) -> SectionId {
        (i * self.n + k) as SectionId
    }
    /// The road section between two adjacent junctions.
    pub fn road_between(&self, a: SectionId, b: SectionId) -> Option<SectionId> {
        self.links[a as usize].iter().copied().find(|r| self.links[*r as usize].contains(&b))
    }
    fn half_extent(&self, s: SectionId) -> Vec2 {
        let w = Self::WIDTH * 0.5;
        if self.junction[s as usize] {
            Vec2::splat(w)
        } else if self.along_x[s as usize] {
            Vec2::new(self.spacing * 0.5 - w, w)
        } else {
            Vec2::new(w, self.spacing * 0.5 - w)
        }
    }
}

impl RoadGraph for GridRoads {
    fn section_count(&self) -> usize {
        self.centres.len()
    }
    fn nearest(&self, position: Vec3) -> Option<SectionId> {
        let p = Vec2::new(position.x, position.z);
        (0..self.centres.len() as SectionId)
            .filter(|s| !self.blocked[*s as usize])
            .min_by(|a, b| {
                let da = if self.contains(*a, p) { 0.0 } else { Vec2::new(self.centres[*a as usize].x, self.centres[*a as usize].z).distance(p) };
                let db = if self.contains(*b, p) { 0.0 } else { Vec2::new(self.centres[*b as usize].x, self.centres[*b as usize].z).distance(p) };
                da.total_cmp(&db)
            })
    }
    fn centre(&self, s: SectionId) -> Vec3 {
        self.centres[s as usize]
    }
    fn neighbours(&self, s: SectionId) -> Vec<SectionId> {
        self.links[s as usize].iter().copied().filter(|n| !self.blocked[*n as usize]).collect()
    }
    fn is_junction(&self, s: SectionId) -> bool {
        self.junction[s as usize]
    }
    fn is_blocked(&self, s: SectionId) -> bool {
        self.blocked[s as usize]
    }
    fn width(&self, s: SectionId, direction: Vec2) -> f32 {
        let h = self.half_extent(s);
        let d = direction.normalize_or_zero();
        // extent across the direction
        2.0 * (h.x * d.y.abs() + h.y * d.x.abs())
    }
    fn length(&self, s: SectionId, direction: Vec2) -> f32 {
        let h = self.half_extent(s);
        let d = direction.normalize_or_zero();
        2.0 * (h.x * d.x.abs() + h.y * d.y.abs())
    }
    fn contains(&self, s: SectionId, p: Vec2) -> bool {
        let c = self.centres[s as usize];
        let h = self.half_extent(s);
        (p.x - c.x).abs() <= h.x && (p.y - c.z).abs() <= h.y
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn grid_walk_follows_heading_and_crosses_junctions() {
        let g = GridRoads::new(5, 100.0);
        let start = g.junction_at(0, 2);
        let path = walk_forward(&g, start, Vec2::new(1.0, 0.0), 250.0);
        let last = g.centre(*path.last().unwrap());
        assert!(last.x >= 250.0 && (last.z - 200.0).abs() < 1.0, "{last:?}");
        assert!(path.iter().filter(|s| g.is_junction(**s)).count() >= 3);
    }

    #[test]
    fn grid_shortest_path_and_blocking() {
        let mut g = GridRoads::new(3, 100.0);
        let (a, b) = (g.junction_at(0, 0), g.junction_at(2, 0));
        assert_eq!(shortest_path(&g, a, b, 1000).unwrap().len(), 5);
        let r = g.road_between(g.junction_at(0, 0), g.junction_at(1, 0)).unwrap();
        g.blocked[r as usize] = true;
        assert!(shortest_path(&g, a, b, 1000).unwrap().len() > 5);
    }

    #[test]
    fn segment_length_spans_split_sections() {
        let (nodes, edges) = (
            vec![Vec3::ZERO, Vec3::new(200.0, 0.0, 0.0), Vec3::new(400.0, 0.0, 0.0), Vec3::new(200.0, 0.0, 200.0)],
            vec![
                crate::road_build::PolyEdge { from: 0, to: 1, points: vec![Vec3::ZERO, Vec3::new(200.0, 0.0, 0.0)], width: 10.0, shortcut: false, speed_class: 0 },
                crate::road_build::PolyEdge { from: 1, to: 2, points: vec![Vec3::new(200.0, 0.0, 0.0), Vec3::new(400.0, 0.0, 0.0)], width: 10.0, shortcut: false, speed_class: 0 },
                crate::road_build::PolyEdge { from: 1, to: 3, points: vec![Vec3::new(200.0, 0.0, 0.0), Vec3::new(200.0, 0.0, 200.0)], width: 10.0, shortcut: false, speed_class: 0 },
            ],
        );
        let built = crate::road_build::sections_from_network(&nodes, &edges, 20.0);
        let sections = Arc::new(built.sections);
        let g = AiSectionGraph::new(sections.clone(), Arc::new(bp_ai::SectionLookup::new(&sections)));
        let s = g.nearest(Vec3::new(100.0, 0.0, 0.0)).unwrap();
        assert!(g.length(s, Vec2::X) < 25.0);
        let seg = segment_length(&g, s, Vec2::X);
        // the edge between the dead end (junction radius 7) and the T junction (radius 7): ~186 m
        assert!(seg > 150.0 && seg < 200.0, "{seg}");
    }

    #[test]
    fn grid_width_and_length() {
        let g = GridRoads::new(3, 100.0);
        let r = g.road_between(g.junction_at(0, 0), g.junction_at(1, 0)).unwrap();
        assert!((g.width(r, Vec2::X) - 12.0).abs() < 1e-3);
        assert!((g.length(r, Vec2::X) - 88.0).abs() < 1e-3);
    }
}
