//! Build retail-shaped AI sections (`bp_ai::AiSection`, the AI.DAT model) from a polyline road
//! network, so the Burnout race-AI stack (A*, racing line, steering fan, `AIDriver`) and the police
//! road queries run on worlds that have no AI.DAT, e.g. the authored Aster Bay greybox
//! (`bp_world::authored::RoadNetwork`).
//!
//! DESIGN (no retail source: this is a host adapter). The sections follow the conventions of
//! `bp_ai::data`'s own test strip (`data.rs` `strip`), which the racing line and A* are tested on:
//! - a road section is a quad `[A - sA*w, A + sA*w, B + sB*w, B - sB*w]` for a stretch A→B of one
//!   edge, `s` the unit side vector at each end (`s = (d.z, -d.x)` for direction `d`), `w` half width;
//! - each section has one portal per neighbour, positioned on the shared edge midpoint, with
//!   boundary line 0 across the road: `(A + sA*w → A - sA*w)` at the entry end and
//!   `(B - sB*w → B + sB*w)` at the exit end. Two sections sharing a portal store the identical 3D
//!   position (the racing line pairs portals by position);
//! - a node of degree != 2 becomes a junction section (`FLAG_JUNCTION`): a square of half size `r`
//!   round the node with one portal per incident edge, the edges trimmed back by `r`; a node of
//!   degree 2 joins its two edges directly;
//! - the road sides become `no_go_lines` (the hard no-go map then keeps cars on the tarmac);
//! - shortcut edges carry `FLAG_AI_SHORTCUT` (plain routes avoid them, as retail's do).
use bp_ai::{AiSection, BoundaryLine, Portal};
use glam::{Vec2, Vec3};

/// One road edge between two nodes.
#[derive(Debug, Clone)]
pub struct PolyEdge {
    pub from: usize,
    pub to: usize,
    /// Centre line from `from` to `to` (world, Y up), at least two points.
    pub points: Vec<Vec3>,
    /// Full carriageway width, metres.
    pub width: f32,
    pub shortcut: bool,
    /// `AiSection::speed` value to store (an index into the host's speed bands).
    pub speed_class: u8,
}

/// Where a built section came from (for debugging and tests).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Origin {
    Junction { node: usize },
    Road { edge: usize, piece: usize },
}

/// The built sections plus their origin (parallel vectors).
#[derive(Debug, Clone, Default)]
pub struct BuiltSections {
    pub sections: Vec<AiSection>,
    pub origin: Vec<Origin>,
}

fn g(v: Vec3) -> Vec2 {
    Vec2::new(v.x, v.z)
}
/// Side vector of a ground direction, matching `bp_ai::data`'s strip (+z road → +x side).
fn side(d: Vec2) -> Vec2 {
    Vec2::new(d.y, -d.x)
}

/// Point and direction at arc length `t` along a polyline.
fn sample(points: &[Vec3], cumulative: &[f32], t: f32) -> (Vec3, Vec2) {
    let t = t.clamp(0.0, *cumulative.last().unwrap_or(&0.0));
    let mut i = cumulative.partition_point(|c| *c <= t).saturating_sub(1).min(points.len().saturating_sub(2));
    while i + 1 < points.len() - 1 && cumulative[i + 1] - cumulative[i] < 1e-4 {
        i += 1;
    }
    let (a, b) = (points[i], points[i + 1]);
    let span = (cumulative[i + 1] - cumulative[i]).max(1e-4);
    let f = ((t - cumulative[i]) / span).clamp(0.0, 1.0);
    let dir = (g(b) - g(a)).normalize_or(Vec2::Y);
    (a.lerp(b, f), dir)
}

/// Build the sections. `max_piece` is the longest road section (metres, e.g. 20).
pub fn sections_from_network(nodes: &[Vec3], edges: &[PolyEdge], max_piece: f32) -> BuiltSections {
    let max_piece = max_piece.max(4.0);
    let mut degree = vec![0usize; nodes.len()];
    let mut node_width = vec![0.0f32; nodes.len()];
    for e in edges.iter().filter(|e| e.points.len() >= 2) {
        for n in [e.from, e.to] {
            if n < nodes.len() {
                degree[n] += 1;
                node_width[n] = node_width[n].max(e.width);
            }
        }
    }
    let junction_radius = |n: usize| -> f32 {
        if n < nodes.len() && degree[n] != 2 && degree[n] > 0 {
            node_width[n] * 0.5 + 2.0
        } else {
            0.0
        }
    };
    let mut out = BuiltSections::default();
    // junction sections first: index = position in `junction_of`
    let mut junction_of = vec![u16::MAX; nodes.len()];
    for (n, p) in nodes.iter().enumerate() {
        if degree[n] >= 3 || degree[n] == 1 {
            let r = junction_radius(n);
            let c = g(*p);
            junction_of[n] = out.sections.len() as u16;
            out.sections.push(AiSection {
                id: out.sections.len() as u32,
                span_index: -1,
                corners: [c + Vec2::new(-r, -r), c + Vec2::new(r, -r), c + Vec2::new(r, r), c + Vec2::new(-r, r)],
                portals: Vec::new(),
                no_go_lines: Vec::new(),
                speed: 0,
                district: 0,
                flags: if degree[n] >= 3 { AiSection::FLAG_JUNCTION } else { 0 },
            });
            out.origin.push(Origin::Junction { node: n });
        }
    }
    // road pieces; remember each edge's first/last section and their end points
    struct EdgeEnds {
        first: u16,
        last: u16,
        start: (Vec3, Vec2, f32),
        end: (Vec3, Vec2, f32),
    }
    let mut ends: Vec<Option<EdgeEnds>> = Vec::with_capacity(edges.len());
    for (ei, e) in edges.iter().enumerate() {
        if e.points.len() < 2 || e.from >= nodes.len() || e.to >= nodes.len() {
            ends.push(None);
            continue;
        }
        let mut pts = e.points.clone();
        // pin the ends to the node positions so pieces meeting at a node share a portal exactly
        pts[0] = nodes[e.from];
        *pts.last_mut().unwrap() = nodes[e.to];
        let mut cumulative = vec![0.0f32];
        for w in pts.windows(2) {
            cumulative.push(cumulative.last().unwrap() + g(w[0]).distance(g(w[1])));
        }
        let length = *cumulative.last().unwrap();
        if length < 0.5 {
            ends.push(None);
            continue;
        }
        let (mut t0, mut t1) = (junction_radius(e.from), length - junction_radius(e.to));
        if t1 - t0 < 2.0 {
            t0 = length * 0.3;
            t1 = length * 0.7;
        }
        let pieces = ((t1 - t0) / max_piece).ceil().max(1.0) as usize;
        let w = e.width * 0.5;
        let mut stations: Vec<(Vec3, Vec2)> = (0..=pieces).map(|k| sample(&pts, &cumulative, t0 + (t1 - t0) * k as f32 / pieces as f32)).collect();
        // mitred side vectors: the mean of the directions either side of each station
        let dirs: Vec<Vec2> = stations.windows(2).map(|s| (g(s[1].0) - g(s[0].0)).normalize_or(s[0].1)).collect();
        for k in 0..stations.len() {
            let d = match (k.checked_sub(1).and_then(|i| dirs.get(i)), dirs.get(k)) {
                (Some(a), Some(b)) => (*a + *b).normalize_or(*b),
                (Some(a), None) => *a,
                (None, Some(b)) => *b,
                (None, None) => stations[k].1,
            };
            stations[k].1 = d;
        }
        let first = out.sections.len() as u16;
        for k in 0..pieces {
            let (a, da) = stations[k];
            let (b, db) = stations[k + 1];
            let (sa, sb) = (side(da) * w, side(db) * w);
            let (ga, gb) = (g(a), g(b));
            let idx = out.sections.len() as u16;
            let mut portals = Vec::new();
            if k > 0 {
                portals.push(Portal { position: a, link_section: idx - 1, boundary_lines: vec![BoundaryLine { start: ga + sa, end: ga - sa }] });
            }
            if k + 1 < pieces {
                portals.push(Portal { position: b, link_section: idx + 1, boundary_lines: vec![BoundaryLine { start: gb - sb, end: gb + sb }] });
            }
            let kerb = 1.0;
            let (ka, kb) = (side(da) * (w + kerb), side(db) * (w + kerb));
            out.sections.push(AiSection {
                id: idx as u32,
                span_index: ei.min(i16::MAX as usize) as i16,
                corners: [ga - sa, ga + sa, gb + sb, gb - sb],
                portals,
                no_go_lines: vec![BoundaryLine { start: ga - ka, end: gb - kb }, BoundaryLine { start: ga + ka, end: gb + kb }],
                speed: e.speed_class,
                district: 0,
                flags: if e.shortcut { AiSection::FLAG_AI_SHORTCUT } else { 0 },
            });
            out.origin.push(Origin::Road { edge: ei, piece: k });
        }
        let last = out.sections.len() as u16 - 1;
        ends.push(Some(EdgeEnds { first, last, start: (stations[0].0, stations[0].1, w), end: (stations[pieces].0, stations[pieces].1, w) }));
    }
    // link edge ends to junctions / to each other at degree-2 nodes
    let mut at_node: Vec<Vec<(u16, Vec3, Vec2, f32, bool)>> = vec![Vec::new(); nodes.len()];
    for (ei, e) in edges.iter().enumerate() {
        let Some(en) = &ends[ei] else { continue };
        // (section, portal position, direction pointing INTO the node, half width, is_start)
        at_node[e.from].push((en.first, en.start.0, -en.start.1, en.start.2, true));
        at_node[e.to].push((en.last, en.end.0, en.end.1, en.end.2, false));
    }
    for (n, list) in at_node.iter().enumerate() {
        if junction_of[n] != u16::MAX {
            let j = junction_of[n];
            for &(sec, pos, into, w, _) in list {
                let s = side(into) * w;
                let p = g(pos);
                // the road piece's portal toward the junction: an exit across its end
                out.sections[sec as usize].portals.push(Portal { position: pos, link_section: j, boundary_lines: vec![BoundaryLine { start: p - s, end: p + s }] });
                // the junction's portal back out along that road: the reverse line
                out.sections[j as usize].portals.push(Portal { position: pos, link_section: sec, boundary_lines: vec![BoundaryLine { start: p + s, end: p - s }] });
            }
        } else if list.len() == 2 {
            let (a, b) = (list[0], list[1]);
            // both ends sit on the node position (pinned above); one shared portal position
            let pos = nodes[n];
            let p = g(pos);
            let sa = side(a.2) * a.3;
            let sb = side(b.2) * b.3;
            out.sections[a.0 as usize].portals.push(Portal { position: pos, link_section: b.0, boundary_lines: vec![BoundaryLine { start: p - sa, end: p + sa }] });
            out.sections[b.0 as usize].portals.push(Portal { position: pos, link_section: a.0, boundary_lines: vec![BoundaryLine { start: p - sb, end: p + sb }] });
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::road::{AiSectionGraph, RoadGraph};
    use std::sync::Arc;

    /// A plus-shaped crossing: centre node 0, arms 1..=4 at 200 m, plus a dead end.
    fn plus() -> (Vec<Vec3>, Vec<PolyEdge>) {
        let nodes = vec![Vec3::ZERO, Vec3::new(200., 0., 0.), Vec3::new(-200., 0., 0.), Vec3::new(0., 0., 200.), Vec3::new(0., 0., -200.)];
        let edges = (1..5)
            .map(|k| PolyEdge { from: 0, to: k, points: vec![nodes[0], nodes[0].lerp(nodes[k], 0.5), nodes[k]], width: 12., shortcut: false, speed_class: 3 })
            .collect();
        (nodes, edges)
    }

    #[test]
    fn portals_pair_up_by_position_and_link_both_ways() {
        let (nodes, edges) = plus();
        let built = sections_from_network(&nodes, &edges, 20.);
        let s = &built.sections;
        for (i, sec) in s.iter().enumerate() {
            for p in &sec.portals {
                let back = s[p.link_section as usize].portals.iter().find(|q| q.link_section as usize == i).expect("reverse portal");
                assert!(back.position.distance(p.position) < 1e-3);
            }
        }
        // the centre is a 4-way junction
        let centre = built.origin.iter().position(|o| *o == Origin::Junction { node: 0 }).unwrap();
        assert_eq!(s[centre].portals.len(), 4);
        assert!(s[centre].flags & AiSection::FLAG_JUNCTION != 0);
    }

    #[test]
    fn a_star_routes_across_the_junction_and_quads_are_inside() {
        let (nodes, edges) = plus();
        let built = sections_from_network(&nodes, &edges, 20.);
        let sections = Arc::new(built.sections);
        let lookup = Arc::new(bp_ai::SectionLookup::new(&sections));
        let graph = AiSectionGraph::new(sections.clone(), lookup.clone());
        let a = graph.nearest(Vec3::new(150., 0., 0.)).unwrap();
        assert!(graph.contains(a, Vec2::new(150., 0.)));
        let route = bp_ai::router::find_route_between(&sections, &lookup, Vec3::new(150., 0., 1.), Vec3::new(0., 0., 150.), bp_ai::astar::Quality::Low, bp_ai::astar::DistanceFunction::from_index(0), &[]);
        let route = route.expect("route across the crossing");
        assert!(route.node_count() >= 3);
        assert!((graph.width(a, Vec2::X) - 12.).abs() < 0.5);
    }
}
