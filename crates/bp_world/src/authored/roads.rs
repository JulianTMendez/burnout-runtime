//! Road ribbons and clipped, shared junction aprons. Rendering/collision use these same triangles.
use super::*;
use glam::{Vec2, Vec3};
use std::collections::{BTreeMap, HashMap};

#[derive(Clone)]
struct Patch {
    polygon: Vec<Vec2>,
    height: f32,
    center: Vec2,
    radius: f32,
}
fn xz(p: [f32; 3]) -> Vec2 {
    Vec2::new(p[0], p[2])
}
fn cross(a: Vec2, b: Vec2) -> f32 {
    a.x * b.y - a.y * b.x
}
fn hull(mut p: Vec<Vec2>) -> Vec<Vec2> {
    p.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)));
    p.dedup_by(|a, b| a.distance_squared(*b) < 1e-5);
    if p.len() < 3 {
        return p;
    }
    let mut lo = Vec::new();
    for &v in &p {
        while lo.len() > 1 && cross(lo[lo.len() - 1] - lo[lo.len() - 2], v - lo[lo.len() - 1]) <= 0.
        {
            lo.pop();
        }
        lo.push(v);
    }
    let mut hi = Vec::new();
    for &v in p.iter().rev() {
        while hi.len() > 1 && cross(hi[hi.len() - 1] - hi[hi.len() - 2], v - hi[hi.len() - 1]) <= 0.
        {
            hi.pop();
        }
        hi.push(v);
    }
    lo.pop();
    hi.pop();
    lo.extend(hi);
    lo
}
fn root(parent: &mut [usize], mut i: usize) -> usize {
    while parent[i] != i {
        parent[i] = parent[parent[i]];
        i = parent[i];
    }
    i
}
fn patches(n: &RoadNetwork) -> (Vec<Patch>, Vec<Option<usize>>) {
    let mut radii = vec![0_f32; n.nodes.len()];
    for e in &n.edges {
        for id in [e.from_node, e.to_node] {
            if n.nodes[id].edges.len() >= 3 || n.junction_mouth_extensions.iter().any(|m|m.node==id) {
                radii[id] = radii[id].max(e.width_m * 0.65 + 2.);
            }
        }
    }
    let mut parent: Vec<_> = (0..n.nodes.len()).collect();
    for i in 0..n.nodes.len() {
        if radii[i] == 0. {
            continue;
        }
        for j in 0..i {
            if radii[j] > 0.
                && n.nodes[i].layer == n.nodes[j].layer
                && xz(n.nodes[i].position_m).distance(xz(n.nodes[j].position_m))
                    < radii[i] + radii[j] + 2.
            {
                let a = root(&mut parent, i);
                let b = root(&mut parent, j);
                parent[a] = b;
            }
        }
    }
    // A short connecting street cannot carry two overlapping flat aprons
    // at different heights. Join their ownership before solving the profile.
    for e in &n.edges {
        let a=e.from_node; let b=e.to_node;
        let length=e.polyline_m.windows(2).map(|p|xz(p[0]).distance(xz(p[1]))).sum::<f32>();
        if n.unified_apron_edges.contains(&e.id) && e.structure=="surface" && e.road_type!="highway" && radii[a]>0. && radii[b]>0. && n.nodes[a].layer==n.nodes[b].layer
            && length < radii[a]+radii[b]+e.width_m+32. {
            let ra=root(&mut parent,a);let rb=root(&mut parent,b);parent[ra]=rb;
        }
    }
    let mut groups: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for i in 0..n.nodes.len() {
        if radii[i] > 0. {
            let r = root(&mut parent, i);
            groups.entry(r).or_default().push(i);
        }
    }
    let mut out = Vec::new();
    let mut mapping = vec![None; n.nodes.len()];
    for ids in groups.into_values() {
        let mut points = Vec::new();
        let mut height = 0.;
        for &i in &ids {
            mapping[i] = Some(out.len());
            height += n.nodes[i].position_m[1];
            let c = xz(n.nodes[i].position_m);
            for k in 0..16 {
                let a = k as f32 * std::f32::consts::TAU / 16.;
                points.push(c + Vec2::new(a.cos(), a.sin()) * radii[i]);
            }
        }
        let polygon = hull(points);
        let center = polygon.iter().copied().sum::<Vec2>() / polygon.len() as f32;
        let radius = polygon
            .iter()
            .map(|v| v.distance(center))
            .fold(0., f32::max);
        out.push(Patch {
            polygon,
            height: height / ids.len() as f32,
            center,
            radius,
        });
    }
    // Explicit authored merge lanes share the endpoint's physical apron.
    // This is a connected road mouth, never a returning loop or an overpass.
    for extension in &n.junction_mouth_extensions {
        if let Some(pi) = mapping.get(extension.node).copied().flatten() {
            let p = &mut out[pi];
            let q = Vec2::from(extension.position_xz_m);
            let mut polygon = p.polygon.clone();
            for k in 0..16 {
                let angle=k as f32*std::f32::consts::TAU/16.;
                polygon.push(q+Vec2::new(angle.cos(),angle.sin())*extension.radius_m);
            }
            p.polygon=hull(polygon);
            p.center=p.polygon.iter().copied().sum::<Vec2>()/p.polygon.len() as f32;
            p.radius=p.polygon.iter().map(|v|v.distance(p.center)).fold(0.,f32::max);
        }
    }
    (out, mapping)
}
/// Exact convex footprints of ground-level junction decks for terrain exclusion.
pub(crate) fn ground_junction_footprints(n: &RoadNetwork) -> Vec<Vec<[f32; 2]>> {
    let (p, m) = patches(n);
    let ground: std::collections::HashSet<usize> = n
        .edges
        .iter()
        .filter(|e| e.structure == "surface" && e.road_type != "highway")
        .flat_map(|e| [m[e.from_node], m[e.to_node]])
        .flatten()
        .collect();
    p.into_iter()
        .enumerate()
        .filter(|(i, _)| ground.contains(i))
        .map(|(_, p)| p.polygon.into_iter().map(|v| v.to_array()).collect())
        .collect()
}
fn inside(p: Vec2, poly: &[Vec2]) -> bool {
    (0..poly.len()).all(|i| cross(poly[(i + 1) % poly.len()] - poly[i], p - poly[i]) >= -0.001)
}
fn boundary_distance(p: Vec2, poly: &[Vec2]) -> f32 {
    let mut d = f32::INFINITY;
    for i in 0..poly.len() {
        let a = poly[i];
        let b = poly[(i + 1) % poly.len()];
        let ab = b - a;
        let t = ((p - a).dot(ab) / ab.length_squared()).clamp(0., 1.);
        d = d.min(p.distance(a + t * ab));
    }
    d
}
fn clip(poly: &[Vec3], a: Vec2, b: Vec2, keep_inside: bool) -> Vec<Vec3> {
    let mut out = Vec::new();
    if poly.is_empty() {
        return out;
    }
    let sign = if keep_inside { 1. } else { -1. };
    for i in 0..poly.len() {
        let p = poly[i];
        let q = poly[(i + 1) % poly.len()];
        let dp = sign * cross(b - a, Vec2::new(p.x, p.z) - a);
        let dq = sign * cross(b - a, Vec2::new(q.x, q.z) - a);
        if dp >= 0. {
            out.push(p);
        }
        if (dp >= 0.) != (dq >= 0.) {
            out.push(p.lerp(q, (dp / (dp - dq)).clamp(0., 1.)));
        }
    }
    out
}
/// Subtract a convex apron from a road triangle, preserving its boundary vertices.
fn subtract(poly: Vec<Vec3>, patch: &Patch) -> Vec<Vec<Vec3>> {
    let mut inside_part = poly;
    let mut outside = Vec::new();
    for i in 0..patch.polygon.len() {
        let a = patch.polygon[i];
        let b = patch.polygon[(i + 1) % patch.polygon.len()];
        let piece = clip(&inside_part, a, b, false);
        if piece.len() > 2 {
            outside.push(piece);
        }
        inside_part = clip(&inside_part, a, b, true);
        if inside_part.len() < 3 {
            break;
        }
    }
    outside
}
fn resample(points: &[[f32; 3]], step: f32) -> Vec<Vec3> {
    let mut out = Vec::new();
    if points.is_empty() {
        return out;
    }
    out.push(Vec3::from(points[0]));
    for pair in points.windows(2) {
        let a = Vec3::from(pair[0]);
        let b = Vec3::from(pair[1]);
        let count = (a.distance(b) / step).ceil().max(1.) as usize;
        for i in 1..=count {
            out.push(a.lerp(b, i as f32 / count as f32));
        }
    }
    out
}
/// Round vertical polyline corners with tangent-continuous quadratic arcs.
/// XZ samples stay on the existing path; endpoint heights and slope bounds stay exact.
fn smooth_vertical_profile(points: &[[f32;3]], step: f32) -> Vec<[f32;3]> {
    if points.len() < 3 { return points.to_vec(); }
    let mut stations=vec![0_f32;points.len()];
    for i in 1..points.len() { stations[i]=stations[i-1]+xz(points[i]).distance(xz(points[i-1])); }
    let mut samples=vec![0.];
    let mut corners=Vec::new();
    for i in 1..points.len() {
        let a=stations[i-1];let b=stations[i];
        let count=((b-a)/step).ceil().max(1.) as usize;
        for k in 1..=count { samples.push(a+(b-a)*k as f32/count as f32); }
    }
    for i in 1..points.len()-1 {
        let left=stations[i]-stations[i-1];let right=stations[i+1]-stations[i];
        let radius=left.min(right)*0.49;
        if radius < 0.05 { continue; }
        let incoming=(points[i][1]-points[i-1][1])/left;
        let outgoing=(points[i+1][1]-points[i][1])/right;
        if (incoming-outgoing).abs()<0.00001 { continue; }
        let a=stations[i]-radius;let b=stations[i]+radius;
        corners.push((a,b,points[i][1]-incoming*radius,points[i][1],points[i][1]+outgoing*radius));
        samples.extend([a,b]);
    }
    samples.sort_by(f32::total_cmp);samples.dedup_by(|a,b|(*a-*b).abs()<0.0001);
    samples.into_iter().map(|s| {
        let i=stations.partition_point(|&v|v<s).max(1).min(points.len()-1);
        let t=((s-stations[i-1])/(stations[i]-stations[i-1]).max(0.0001)).clamp(0.,1.);
        let mut p=Vec3::from(points[i-1]).lerp(Vec3::from(points[i]),t);
        if let Some(&(a,b,y0,y1,y2))=corners.iter().find(|&&(a,b,_,_,_)|s>=a && s<=b) {
            let u=(s-a)/(b-a);p.y=(1.-u)*(1.-u)*y0+2.*(1.-u)*u*y1+u*u*y2;
        }
        p.to_array()
    }).collect()
}
fn nearest(n: &RoadNetwork, road: &str, p: Vec2, owner: Option<usize>, station_hint: Option<f32>) -> Option<(usize, usize, f32, f32)> {
    let mut best = None;
    let mut distance = f32::INFINITY;
    for (ei, e) in n.edges.iter().enumerate() {
        if e.road_id != road || owner.is_some_and(|id|id!=ei) {
            continue;
        }
        let mut station=0.;
        for (si, w) in e.polyline_m.windows(2).enumerate() {
            let a = xz(w[0]);
            let b = xz(w[1]);
            let ab = b - a;
            let t = ((p - a).dot(ab) / ab.length_squared().max(1e-8)).clamp(0., 1.);
            let projected_station=station+t*ab.length();
            station+=ab.length();
            if station_hint.is_some_and(|hint|(projected_station-hint).abs()>8.) {continue;}
            let d = p.distance(a + t * ab);
            if d < distance {
                distance = d;
                best = Some((ei, si, t, w[0][1] + t * (w[1][1] - w[0][1])));
            }
        }
    }
    best.filter(|_| distance < 5.)
}
fn elevated(e: &Edge) -> bool {
    matches!(e.structure.as_str(), "bridge" | "viaduct" | "garage") || e.road_type == "highway"
}
fn extend_portals(n: &mut RoadNetwork) {
    use std::collections::{HashSet, VecDeque};
    let mut requests: BTreeMap<(usize, bool), f32> = BTreeMap::new();
    for c in &n.grade_separated_crossings {
        let p = Vec2::from(c.position_xz_m);
        for (road, owner, station) in [(&c.road_a,c.edge_a,c.station_a_m), (&c.road_b,c.edge_b,c.station_b_m)] {
            if let Some((ei, _, _, _)) = nearest(n, road, p, owner, station) {
                let e = &n.edges[ei];
                let sign = if e.structure == "tunnel" {
                    -1.
                } else if elevated(e) || e.structure == "ramp" {
                    1.
                } else {
                    continue;
                };
                for (start, node) in [(true, e.from_node), (false, e.to_node)] {
                    if n.nodes[node].layer.as_i64() == Some(0)
                        && xz(n.nodes[node].position_m).distance(p) < 100.
                    {
                        requests.insert((ei, start), sign);
                    }
                }
            }
        }
    }
    let mut raised_portals = HashMap::<(usize, i32, u32), usize>::new();
    for ((ei, start), sign) in requests {
        let portal = if start {
            n.edges[ei].from_node
        } else {
            n.edges[ei].to_node
        };
        // Two crossing roads can request the same raised portal. They share the
        // same physical approach rather than emitting two coincident ramp decks.
        let portal_key = (portal, sign as i32, n.edges[ei].width_m.to_bits());
        if let Some(&clone_id) = raised_portals.get(&portal_key) {
            n.nodes[portal].edges.retain(|&id| id != ei);
            n.nodes[clone_id].edges.push(ei);
            let height = n.nodes[clone_id].position_m[1];
            if start {
                n.edges[ei].from_node = clone_id;
                n.edges[ei].polyline_m[0][1] = height;
            } else {
                n.edges[ei].to_node = clone_id;
                n.edges[ei].polyline_m.last_mut().unwrap()[1] = height;
            }
            continue;
        }
        // Find an existing approach corridor long enough for a gradual vertical split.
        let mut queue = VecDeque::from([(portal, Vec::<(usize, usize)>::new(), 0_f32)]);
        let mut seen = HashSet::from([portal]);
        let mut found = None;
        while let Some((at, path, length)) = queue.pop_front() {
            if length >= 200. {
                found = Some((at, path));
                break;
            }
            if path.len() >= 8 {
                continue;
            }
            for &id in &n.nodes[at].edges {
                let e = &n.edges[id];
                if id == ei || e.shortcut || e.structure != "surface" || e.road_type == "highway" {
                    continue;
                }
                let next = if e.from_node == at {
                    e.to_node
                } else {
                    e.from_node
                };
                if !seen.insert(next) {
                    continue;
                }
                let mut p = path.clone();
                p.push((id, at));
                queue.push_back((next, p, length + e.length_m));
            }
        }
        let Some((ground_start, path)) = found else {
            continue;
        };
        let mut points = Vec::new();
        for (id, from) in path.into_iter().rev() {
            let e = &n.edges[id];
            let segment: Vec<_> = if e.from_node == from {
                e.polyline_m.iter().rev().copied().collect()
            } else {
                e.polyline_m.clone()
            };
            if points.is_empty() {
                points.extend(segment);
            } else {
                points.extend(segment.into_iter().skip(1));
            }
        }
        if points.len() < 2 {
            continue;
        }
        let mut stations = vec![0.; points.len()];
        for i in 1..points.len() {
            stations[i] = stations[i - 1] + xz(points[i]).distance(xz(points[i - 1]));
        }
        let total = *stations.last().unwrap();
        let offset = sign * 12.;
        for (i, p) in points.iter_mut().enumerate() {
            let t = stations[i] / total;
            p[1] += offset * t * t * (3. - 2. * t);
        }
        let mut clone = n.nodes[portal].clone();
        clone.id = n.nodes.len();
        clone.position_m[1] += offset;
        clone.layer = serde_json::json!(if sign > 0. { 1 } else { -1 });
        clone.edges = vec![ei, n.edges.len()];
        let clone_id = clone.id;
        n.nodes.push(clone);
        raised_portals.insert(portal_key, clone_id);
        n.nodes[portal].edges.retain(|&id| id != ei);
        let source = n.edges[ei].clone();
        if start {
            n.edges[ei].from_node = clone_id;
            n.edges[ei].polyline_m[0][1] += offset;
        } else {
            n.edges[ei].to_node = clone_id;
            let last = n.edges[ei].polyline_m.len() - 1;
            n.edges[ei].polyline_m[last][1] += offset;
        }
        let id = n.edges.len();
        let road_id = format!("{}-approach-{}", source.road_id, id);
        let mut ramp = source.clone();
        ramp.id = id;
        ramp.road_id = road_id.clone();
        ramp.from_node = ground_start;
        ramp.to_node = clone_id;
        ramp.polyline_m = points.clone();
        ramp.structure = "ramp".into();
        ramp.bank_degrees = 0.;
        ramp.length_m = total;
        ramp.shortcut = false;
        n.nodes[ground_start].edges.push(id);
        n.edges.push(ramp);
        n.roads.push(Road {
            id: road_id,
            name: format!("{} extended approach", source.road_id),
            control_points_km: Vec::new(),
            points,
            road_type: source.road_type,
            district: source.district,
            structure: "ramp".into(),
            width_m: source.width_m,
            lane_count: source.lane_count,
            bank_degrees: 0.,
            shortcut: false,
            traffic_eligible: false,
            design_speed_kmh: 80.,
        });
    }
}
fn quarry_profiles(n: &mut RoadNetwork) {
    let names: HashMap<_, _> = n
        .roads
        .iter()
        .map(|r| (r.id.as_str(), r.name.to_lowercase()))
        .collect();
    let mut targets: HashMap<usize, (f32, usize)> = HashMap::new();
    for e in &n.edges {
        let name = names
            .get(e.road_id.as_str())
            .map(|s| s.as_str())
            .unwrap_or("");
        let level = if name.contains("lower pit") || name.contains("floor access") {
            Some(-12.)
        } else if name.contains("upper rim") {
            Some(58.)
        } else if name.contains("bench loop") || name.contains("terraced spiral") {
            Some(24.)
        } else {
            None
        };
        if let Some(h) = level {
            for i in [e.from_node, e.to_node] {
                let t = targets.entry(i).or_default();
                t.0 += h;
                t.1 += 1;
            }
        }
    }
    for (&id, &(total, count)) in &targets {
        n.nodes[id].position_m[1] = total / count as f32;
    }
    for e in &mut n.edges {
        let old_a = e.polyline_m[0][1];
        let old_b = e.polyline_m.last().unwrap()[1];
        let a = n.nodes[e.from_node].position_m[1];
        let b = n.nodes[e.to_node].position_m[1];
        let mut stations = vec![0.; e.polyline_m.len()];
        for i in 1..stations.len() {
            stations[i] = stations[i - 1] + xz(e.polyline_m[i]).distance(xz(e.polyline_m[i - 1]));
        }
        let total = stations.last().copied().unwrap_or(1.).max(0.01);
        for (i, p) in e.polyline_m.iter_mut().enumerate() {
            let t = stations[i] / total;
            p[1] += (a - old_a) * (1. - t) + (b - old_b) * t;
        }
    }
}
fn clearance(n: &mut RoadNetwork, stats: &mut BuildStats) {
    // Correct interior crossings without moving the approved horizontal topology or shared portals.
    for c in n.grade_separated_crossings.clone() {
        let p = Vec2::from(c.position_xz_m);
        let Some((ai, _, _, ay)) = nearest(n, &c.road_a, p, c.edge_a, c.station_a_m) else {
            continue;
        };
        let Some((bi, _, _, by)) = nearest(n, &c.road_b, p, c.edge_b, c.station_b_m) else {
            continue;
        };
        if (ay - by).abs() >= 6.5 {
            continue;
        }
        let choice = if elevated(&n.edges[ai]) {
            Some((ai, by, 1.))
        } else if elevated(&n.edges[bi]) {
            Some((bi, ay, 1.))
        } else if n.edges[ai].structure == "tunnel" {
            Some((ai, by, -1.))
        } else if n.edges[bi].structure == "tunnel" {
            Some((bi, ay, -1.))
        } else {
            None
        };
        let Some((ei, other, sign)) = choice else {
            continue;
        };
        let e = &mut n.edges[ei];
        let points = &mut e.polyline_m;
        let near = points
            .iter()
            .enumerate()
            .min_by(|(_, a), (_, b)| {
                xz(**a)
                    .distance_squared(p)
                    .total_cmp(&xz(**b).distance_squared(p))
            })
            .map(|v| v.0)
            .unwrap();
        let mut stations = vec![0.; points.len()];
        for i in 1..points.len() {
            stations[i] = stations[i - 1] + xz(points[i]).distance(xz(points[i - 1]));
        }
        let total = *stations.last().unwrap();
        let s = stations[near];
        if s < 25. || total - s < 25. {
            continue;
        }
        let old = points[near][1];
        let delta = (other + sign * 6.5 - old) * sign;
        if delta <= 0. {
            continue;
        }
        let spread = 180_f32.min(s).min(total - s).max(25.);
        for (i, q) in points.iter_mut().enumerate() {
            let t = ((stations[i] - s).abs() / spread).clamp(0., 1.);
            let w = 1. - t * t * (3. - 2. * t);
            q[1] += sign * delta * w;
        }
        stats.clearance_corrections += 1;
    }
    for c in &n.grade_separated_crossings {
        if let (Some((_, _, _, a)), Some((_, _, _, b))) = (
            nearest(n, &c.road_a, Vec2::from(c.position_xz_m), c.edge_a, c.station_a_m),
            nearest(n, &c.road_b, Vec2::from(c.position_xz_m), c.edge_b, c.station_b_m),
        ) {
            if (a - b).abs() < 6. {
                stats.unresolved_clearances += 1;
            }
        }
    }
}
/// Only the contiguous mouth of a route belongs to its endpoint apron.
/// A loop returning underneath the junction must retain its own height variables.
/// Plain asphalt for junction aprons and connector strips: derived by the viewer from the plain-asphalt
/// block of the native road surface atlas `JUNCTION_ASPHALT_SOURCE` (outside the game's 32-bit key range).
pub const JUNCTION_ASPHALT: u64 = 0x0001_a57e_0000_0001;
/// Native road surface atlas (2048 px; its lower-left 1024 px block is plain, tileable asphalt).
pub const JUNCTION_ASPHALT_SOURCE: u64 = 0x5c29106e;
/// Vertex tint for that asphalt: the native modules are darkened by their wear decals.
const ASPHALT_TONE: [u8; 4] = [200, 200, 200, 255];

fn apron_stations(points: &[Vec3], patch: &Patch, reverse: bool, margin: f32) -> Vec<bool> {
    let mut owned = vec![false; points.len()];
    let indices: Box<dyn Iterator<Item = usize>> = if reverse {
        Box::new((0..points.len()).rev())
    } else {
        Box::new(0..points.len())
    };
    for i in indices {
        let v = Vec2::new(points[i].x, points[i].z);
        if !inside(v, &patch.polygon) && boundary_distance(v, &patch.polygon) > margin {
            break;
        }
        owned[i] = true;
    }
    owned
}
/// Joint height solve. Shared junction stations have one variable; crossing
/// inequalities move their connected approaches rather than making steep local bumps.
fn solve_profiles(
    n: &mut RoadNetwork,
    patches: &mut [Patch],
    mapping: &[Option<usize>],
    stats: &mut BuildStats,
) -> Result<()> {
    let mut heights: Vec<f32> = patches
        .iter()
        .map(|p| p.height)
        .chain(n.nodes.iter().map(|p| p.position_m[1]))
        .collect();
    let node_groups: Vec<usize> = mapping
        .iter()
        .enumerate()
        .map(|(i, g)| g.unwrap_or(patches.len() + i))
        .collect();
    let mut ids: Vec<Vec<usize>> = Vec::new();
    let mut grades: Vec<(usize, usize, f32)> = Vec::new();
    for e in &mut n.edges {
        let pts = resample(&e.polyline_m, 8.);
        let mut groups = Vec::new();
        let mouths: Vec<_> = [(mapping[e.from_node], false), (mapping[e.to_node], true)]
            .into_iter().filter_map(|(pi, reverse)| pi.map(|pi|
                (pi, apron_stations(&pts, &patches[pi], reverse, e.width_m*0.5+16.)))).collect();
        for (i, p) in pts.iter().enumerate() {
            let g = if i == 0 {
                node_groups[e.from_node]
            } else if i + 1 == pts.len() {
                node_groups[e.to_node]
            } else {
                let v = Vec2::new(p.x, p.z);
                let patch = mouths.iter().filter(|(_, owned)| owned[i])
                    .map(|(pi, _)| *pi).min_by(|&a, &b| {
                        v.distance_squared(patches[a].center)
                            .total_cmp(&v.distance_squared(patches[b].center))
                    });
                if let Some(pi) = patch {
                    pi
                } else {
                    let j = heights.len();
                    heights.push(p.y);
                    j
                }
            };
            groups.push(g);
        }
        for (i, w) in pts.windows(2).enumerate() {
            if groups[i] != groups[i + 1] {
                let d = Vec2::new(w[1].x - w[0].x, w[1].z - w[0].z).length();
                grades.push((groups[i], groups[i + 1], d * 0.10));
            }
        }
        e.polyline_m = pts.iter().map(|p| p.to_array()).collect();
        ids.push(groups);
    }
    let mut separation: Vec<(Vec<(usize, f32)>, usize)> = Vec::new();
    let mut approaches = Vec::new();
    for (ci, c) in n.grade_separated_crossings.iter().enumerate() {
        let p = Vec2::from(c.position_xz_m);
        let Some((a, sa, ta, ay)) = nearest(n, &c.road_a, p, c.edge_a, c.station_a_m) else {
            continue;
        };
        let Some((b, sb, tb, by)) = nearest(n, &c.road_b, p, c.edge_b, c.station_b_m) else {
            continue;
        };
        let a_above = if let Some(upper)=c.upper_edge {
            anyhow::ensure!(upper==a || upper==b, "crossing upper owner is not one of its roads");
            upper==a
        } else if n.edges[a].structure == "tunnel" {
            false
        } else if n.edges[b].structure == "tunnel" {
            true
        } else if elevated(&n.edges[a]) != elevated(&n.edges[b]) {
            elevated(&n.edges[a])
        } else {
            ay >= by
        };
        let sign = if a_above { 1. } else { -1. };
        let mut coefficients: BTreeMap<usize, f32> = BTreeMap::new();
        for (group, weight) in [
            (ids[a][sa], sign * (1. - ta)),
            (ids[a][sa + 1], sign * ta),
            (ids[b][sb], -sign * (1. - tb)),
            (ids[b][sb + 1], -sign * tb),
        ] {
            *coefficients.entry(group).or_default() += weight;
        }
        let coeff: Vec<_> = coefficients
            .into_iter()
            .filter(|(_, w)| w.abs() > 0.0001)
            .collect();
        if coeff.is_empty() {
            approaches.push(ci);
        } else {
            separation.push((coeff, ci));
        }
    }
    if n.resolved_profiles.is_none() {
        // Alternating orthogonal projections satisfy the convex grade/clearance constraints.
        for iteration in 0..3000 {
            let mut worst = 0_f32;
            for &(a, b, limit) in &grades {
                let delta = heights[b] - heights[a];
                let violation = (delta.abs() - limit).max(0.);
                if violation > 0. {
                    let shift = violation * 0.5 * delta.signum();
                    heights[a] += shift;
                    heights[b] -= shift;
                    worst = worst.max(violation);
                }
            }
            for (coeff, _) in &separation {
                let value: f32 = coeff.iter().map(|&(g, w)| heights[g] * w).sum();
                let deficit = (7. - value).max(0.);
                if deficit > 0. {
                    let norm: f32 = coeff.iter().map(|(_, w)| w * w).sum();
                    for &(g, w) in coeff {
                        heights[g] += w * deficit / norm;
                    }
                    worst = worst.max(deficit);
                }
            }
            if iteration > 30 && worst < 0.001 {
                break;
            }
        }
    }
    if let Some(profiles) = &n.resolved_profiles {
        anyhow::ensure!(profiles.len() == n.edges.len(), "resolved profile edge count differs from compiled topology");
        let mut assigned = HashMap::<usize, f32>::new();
        for (ei, (profile, edge)) in profiles.iter().zip(&n.edges).enumerate() {
            anyhow::ensure!(profile.len() == edge.polyline_m.len(), "resolved profile station count differs on edge {ei}");
            for (i, (point, original)) in profile.iter().zip(&edge.polyline_m).enumerate() {
                anyhow::ensure!(point.iter().all(|v| v.is_finite()) && xz(*point).distance(xz(*original)) < 0.002,
                    "resolved profile horizontal topology differs on edge {ei} station {i}");
                let group = ids[ei][i];
                if let Some(old) = assigned.insert(group, point[1]) {
                    anyhow::ensure!((old-point[1]).abs() < 0.002, "resolved profiles disagree at shared junction on edge {ei}");
                }
                heights[group] = point[1];
            }
        }
        for &(a,b,limit) in &grades {
            anyhow::ensure!((heights[b]-heights[a]).abs() <= limit+0.002,
                "resolved profile exceeds ten percent grade");
        }
        for (coeff, _) in &separation {
            anyhow::ensure!(coeff.iter().map(|&(g,w)| heights[g]*w).sum::<f32>() >= 6.997,
                "resolved profile lacks seven metre crossing clearance");
        }
    }
    // Export slope-change rows for the offline authoring solver. A 333 m
    // vertical radius keeps 140 km/h crest acceleration below 0.47 g.
    let mut curvature = Vec::<(Vec<(usize, f32)>, f32)>::new();
    for (ei, edge) in n.edges.iter().enumerate() {
        for i in 1..edge.polyline_m.len().saturating_sub(1) {
            let a = xz(edge.polyline_m[i-1]).distance(xz(edge.polyline_m[i]));
            let b = xz(edge.polyline_m[i]).distance(xz(edge.polyline_m[i+1]));
            if a < 0.05 || b < 0.05 { continue; }
            let mut coeff = BTreeMap::<usize, f32>::new();
            for (g,w) in [(ids[ei][i-1],1./a),(ids[ei][i],-1./a-1./b),(ids[ei][i+1],1./b)] {
                *coeff.entry(g).or_default() += w;
            }
            let coeff = coeff.into_iter().filter(|(_,w)|w.abs()>0.00001).collect::<Vec<_>>();
            if !coeff.is_empty() { curvature.push((coeff,(a+b)*0.0015)); }
        }
    }
    if n.resolved_profiles.is_some() {
        for (coeff, limit) in &curvature {
            let delta: f32 = coeff.iter().map(|&(g,w)| heights[g]*w).sum();
            anyhow::ensure!(delta.abs() <= limit+0.0001, "resolved profile has an abrupt vertical crest or dip");
        }
    }
    if let Some(path) = std::env::var_os("BP_ASTER_PROFILE_PROBLEM") {
        std::fs::write(path, serde_json::to_vec(&serde_json::json!({
            "heights":heights,"grades":grades,"separation":separation,"curvature":curvature,"edge_groups":ids,
            "node_groups":node_groups,"patch_count":patches.len(),"network":n
        })).unwrap()).unwrap();
    }
    for (i, p) in patches.iter_mut().enumerate() {
        p.height = heights[i];
    }
    for (i, node) in n.nodes.iter_mut().enumerate() {
        node.position_m[1] = heights[node_groups[i]];
    }
    for (ei, e) in n.edges.iter_mut().enumerate() {
        for (i, p) in e.polyline_m.iter_mut().enumerate() {
            p[1] = heights[ids[ei][i]];
        }
    }
    stats.unresolved_clearances = 0;
    for (coeff, ci) in &separation {
        let value: f32 = coeff.iter().map(|&(g, w)| heights[g] * w).sum();
        n.grade_separated_crossings[*ci].clearance_m = value.abs();
        if value < 6.5 {
            stats.unresolved_clearances += 1;
        }
    }
    // A crossing fully inside one shared apron is a connected junction approach,
    // so remove its obsolete grade-separated record from the compiled graph.
    for &ci in approaches.iter().rev() {
        n.grade_separated_crossings.remove(ci);
    }
    Ok(())
}
// Estimate curvature over a wider span, with a numerical deadband. A sign-only
// cross product amplifies millimetre rounding into alternating full bank on straights.
fn bank_curve(points: &[Vec3], i: usize) -> f32 {
    if i == 0 || i + 1 >= points.len() {
        return 0.;
    }
    // Keep the curvature span in metres when a connector is tessellated more
    // finely; fixed index offsets amplify sub-millimetre XZ rounding.
    let mut ai=i;let mut bi=i;let mut left=0.;let mut right=0.;
    while ai>0 && left<50. { left+=Vec2::new(points[ai].x-points[ai-1].x,points[ai].z-points[ai-1].z).length();ai-=1; }
    while bi+1<points.len() && right<50. { right+=Vec2::new(points[bi+1].x-points[bi].x,points[bi+1].z-points[bi].z).length();bi+=1; }
    let a = points[ai];
    let q = points[i];
    let b = points[bi];
    let incoming = Vec2::new(q.x - a.x, q.z - a.z);
    let outgoing = Vec2::new(b.x - q.x, b.z - q.z);
    let span = (incoming.length() + outgoing.length()) * 0.5;
    if span < 0.01 {
        return 0.;
    }
    let curvature = cross(incoming, outgoing).atan2(incoming.dot(outgoing)) / span;
    let magnitude = ((curvature.abs() - 0.00001).max(0.) / 0.002).min(1.);
    curvature.signum() * magnitude
}
fn deck_side(points: &[Vec3], i: usize, approach: &[usize], patches: &[Patch], e: &Edge) -> Vec3 {
    let q = &points[i];
    let a = points[i.saturating_sub(1)];
    let b = points[(i + 1).min(points.len() - 1)];
    let tangent = (b - a).normalize_or_zero();
    let horizontal = Vec3::new(tangent.x, 0., tangent.z).normalize_or_zero();
    let lateral = Vec3::new(horizontal.z, 0., -horizontal.x);
    let curve = bank_curve(points, i);
    // Every graph endpoint shares an unbanked cross-section, including degree-two
    // nodes without an apron. Fade over distance rather than dropping the bank
    // only at the last station, which creates a sharp wheel-contact crease.
    let mut from_start=0_f32;
    for j in (1..=i).rev() {
        from_start+=Vec2::new(points[j].x-points[j-1].x,points[j].z-points[j-1].z).length();
        if from_start>=80. {break;}
    }
    let mut to_end=0_f32;
    for j in i+1..points.len() {
        to_end+=Vec2::new(points[j].x-points[j-1].x,points[j].z-points[j-1].z).length();
        if to_end>=80. {break;}
    }
    let t=(from_start.min(to_end)/80.).clamp(0.,1.);
    let mut fade=t*t*(3.-2.*t);
    for &pi in approach {
        let p = &patches[pi];
        let v = Vec2::new(q.x, q.z);
        fade = fade.min(if inside(v, &p.polygon) {
            0.
        } else {
            { let t=((boundary_distance(v, &p.polygon) - (e.width_m*0.5+16.)) / 90.).clamp(0., 1.); t*t*(3.-2.*t) }
        });
    }
    let bank = e.bank_degrees.clamp(-8., 8.).to_radians() * curve * fade;
    lateral * bank.cos() + Vec3::Y * bank.sin()
}

/// Shared banked cross-section frames used by generated roads and native corridor fitting.
pub fn road_side_frames(n: &RoadNetwork) -> Vec<Vec<[f32; 3]>> {
    let (patches, mapping) = patches(n);
    n.edges
        .iter()
        .map(|e| {
            let points: Vec<_> = e.polyline_m.iter().copied().map(Vec3::from).collect();
            let approach: Vec<_> = [mapping[e.from_node], mapping[e.to_node]]
                .into_iter()
                .flatten()
                .collect();
            (0..points.len())
                .map(|i| deck_side(&points, i, &approach, &patches, e).to_array())
                .collect()
        })
        .collect()
}

pub fn build(
    n: &mut RoadNetwork,
    options: BuildOptions,
    chunks: &mut BTreeMap<(i32, i32), Chunk>,
    stats: &mut BuildStats,
) -> Result<()> {
    for e in &n.edges {
        anyhow::ensure!(
            e.from_node < n.nodes.len()
                && e.to_node < n.nodes.len()
                && e.polyline_m.len() > 1
                && e.width_m >= 3.,
            "invalid road edge {}",
            e.id
        );
        anyhow::ensure!(
            e.polyline_m.iter().flatten().all(|f| f.is_finite()),
            "nonfinite road geometry"
        );
    }
    for &edge in &n.unified_apron_edges {
        anyhow::ensure!(n.edges.get(edge).is_some_and(|e|e.structure=="surface" && e.road_type!="highway"),
            "unified apron must belong to a ground street");
    }
    for crossing in &n.grade_separated_crossings {
        anyhow::ensure!([crossing.station_a_m,crossing.station_b_m].into_iter().flatten().all(|s|s.is_finite() && s>=0.),
            "crossing station must be finite and nonnegative");
        for (owner, road) in [(crossing.edge_a, &crossing.road_a), (crossing.edge_b, &crossing.road_b)] {
            if let Some(owner) = owner {
                anyhow::ensure!(n.edges.get(owner).is_some_and(|e| e.id == owner && &e.road_id == road),
                    "crossing edge owner differs from its road identity");
            }
        }
    }
    for extension in &n.junction_mouth_extensions {
        anyhow::ensure!(extension.node<n.nodes.len()
            && extension.radius_m.is_finite() && extension.radius_m>0.
            && extension.position_xz_m.iter().all(|v|v.is_finite()),
            "invalid authored junction mouth");
    }
    if !n.topology_resolved { extend_portals(n); }
    stats.roads = n.roads.len();
    stats.graph_nodes = n.nodes.len();
    stats.graph_edges = n.edges.len();
    if !n.topology_resolved {
        quarry_profiles(n);
        clearance(n, stats);
    }
    let (mut patches, mapping) = patches(n);
    for extension in &n.junction_mouth_extensions {
        anyhow::ensure!(mapping[extension.node].is_some(),
            "authored junction mouth must attach to a shared junction apron");
    }
    solve_profiles(n, &mut patches, &mapping, stats)?;
    for &edge in &n.smooth_profile_edges.clone() {
        anyhow::ensure!(edge<n.edges.len(), "profile smoothing edge is outside compiled topology");
        n.edges[edge].polyline_m=smooth_vertical_profile(&n.edges[edge].polyline_m,1.);
    }
    stats.junction_clusters = patches.len();
    let mut bins: HashMap<(i32, i32), Vec<usize>> = HashMap::new();
    for (i, p) in patches.iter().enumerate() {
        for x in ((p.center.x - p.radius) / 64.).floor() as i32
            ..=((p.center.x + p.radius) / 64.).floor() as i32
        {
            for z in ((p.center.y - p.radius) / 64.).floor() as i32
                ..=((p.center.y + p.radius) / 64.).floor() as i32
            {
                bins.entry((x, z)).or_default().push(i);
            }
        }
    }
    for e in &mut n.edges {
        let points: Vec<_> = e.polyline_m.iter().copied().map(Vec3::from).collect();
        let approach: Vec<_> = [mapping[e.from_node], mapping[e.to_node]]
            .into_iter()
            .flatten()
            .collect();
        for w in points.windows(2) {
            let horizontal = Vec2::new(w[1].x - w[0].x, w[1].z - w[0].z).length();
            if horizontal > 0.05 {
                stats.max_grade_percent = stats
                    .max_grade_percent
                    .max((w[1].y - w[0].y).abs() / horizontal * 100.);
            }
        }
        // Original WORLDTEX0 asphalt and gravel, loaded by the viewer through Install.
        let dirt = e.surface_type == "dirt";
        // Paved authored surfaces (connectors between native modules) share the native street
        // asphalt, toned down to sit with the decaled native modules around them.
        let texture = if dirt { 0x51836365 } else { JUNCTION_ASPHALT };
        let color = if dirt { [255; 4] } else { ASPHALT_TONE };
        let mut g = Geometry::new(1, true);
        g.texture = Some(texture);
        let mut shoulders = Geometry::new(1, true);
        shoulders.texture = Some(0x48990bf6);
        let mut markings = Geometry::new(0, false);
        let shoulder = if e.shoulder_width_m > 0. {
            e.shoulder_width_m
        } else if e.road_type == "highway" {
            2.
        } else {
            0.8
        };
        let half = e.width_m * 0.5;
        let mut rows = Vec::new();
        for (i, q) in points.iter().enumerate() {
            let side = deck_side(&points, i, &approach, &patches, e);
            rows.push([
                *q - side * (half + shoulder),
                *q - side * half,
                *q + side * half,
                *q + side * (half + shoulder),
            ]);
        }
        for i in 1..rows.len() {
            let mut strips = vec![
                (
                    0,
                    rows[i - 1][0],
                    rows[i][0],
                    rows[i - 1][1],
                    rows[i][1],
                    [255; 4],
                ),
                (
                    1,
                    rows[i - 1][1],
                    rows[i][1],
                    rows[i - 1][2],
                    rows[i][2],
                    color,
                ),
                (
                    0,
                    rows[i - 1][2],
                    rows[i][2],
                    rows[i - 1][3],
                    rows[i][3],
                    [255; 4],
                ),
            ];
            if !dirt && !e.shortcut {
                let lanes = e.lane_count.max(2);
                // Painted lines sit above the same banked deck, and stop inside junction aprons.
                let point = |row: usize, x: f32| {
                    rows[row][1].lerp(rows[row][2], x / e.width_m + 0.5) + Vec3::Y * 0.025
                };
                let mut lines = vec![(-half + 0.25, false, false), (half - 0.25, false, false)];
                for k in 1..lanes {
                    lines.push((
                        -half + e.width_m * k as f32 / lanes as f32,
                        k * 2 != lanes,
                        k * 2 == lanes,
                    ));
                }
                for (offset, dashed, yellow) in lines {
                    // Alternating eight-metre sections: 8m paint / 8m gap. Edge and centre lines solid.
                    if dashed && i % 2 == 0 {
                        continue;
                    }
                    let offsets = if yellow {
                        vec![offset - 0.16, offset + 0.16]
                    } else {
                        vec![offset]
                    };
                    for x in offsets {
                        strips.push((
                            2,
                            point(i - 1, x - 0.075),
                            point(i, x - 0.075),
                            point(i - 1, x + 0.075),
                            point(i, x + 0.075),
                            if yellow {
                                [231, 183, 58, 255]
                            } else {
                                [225, 225, 215, 255]
                            },
                        ));
                    }
                }
            }
            for (kind, a, b, c, d, col) in strips {
                for tri in [[a, b, c], [c, b, d]] {
                    let center = (tri[0] + tri[1] + tri[2]) / 3.;
                    let key = (
                        (center.x / 64.).floor() as i32,
                        (center.z / 64.).floor() as i32,
                    );
                    let mut pieces = vec![tri.to_vec()];
                    if let Some(ids) = bins.get(&key) {
                        for &pi in ids {
                            // Spatial proximity alone must not connect unrelated levels
                            // or cut holes into a road approaching a different junction.
                            if !approach.contains(&pi) {
                                continue;
                            }
                            let p = &patches[pi];
                            if (center.y - p.height).abs() > 4. {
                                continue;
                            }
                            pieces = pieces
                                .into_iter()
                                .flat_map(|poly| subtract(poly, p))
                                .collect();
                        }
                    }
                    for poly in pieces {
                        for j in 1..poly.len() - 1 {
                            let mut b = poly[j];
                            let mut c = poly[j + 1];
                            if (b - poly[0]).cross(c - poly[0]).y < 0. {
                                std::mem::swap(&mut b, &mut c);
                            }
                            let target = match kind {
                                0 => &mut shoulders,
                                1 => &mut g,
                                _ => &mut markings,
                            };
                            target.triangle(poly[0].to_array(), b.to_array(), c.to_array(), col);
                        }
                    }
                }
            }
        }
        add_geometry(chunks, g, options.chunk_size);
        add_geometry(chunks, shoulders, options.chunk_size);
        add_geometry(chunks, markings, options.chunk_size);
    }
    for p in patches {
        let mut g = Geometry::new(1, true);
        // Junction aprons use the native street asphalt (the diffuse of the retail Young Ave road
        // module), not the low-detail GLOBALBACKDROPS asphalt, which read as a dark oval up close.
        g.texture = Some(JUNCTION_ASPHALT);
        let c = [p.center.x, p.height, p.center.y];
        for i in 0..p.polygon.len() {
            let a = p.polygon[i];
            let b = p.polygon[(i + 1) % p.polygon.len()];
            g.triangle(c, [b.x, p.height, b.y], [a.x, p.height, a.y], ASPHALT_TONE);
        }
        add_geometry(chunks, g, options.chunk_size);
    }
    stats.unresolved_clearances = 0;
    for edge in &mut n.edges {
        edge.length_m = edge
            .polyline_m
            .windows(2)
            .map(|p| Vec3::from(p[0]).distance(Vec3::from(p[1])))
            .sum();
    }
    for c in n.grade_separated_crossings.clone() {
        if let (Some((_, _, _, a)), Some((_, _, _, b))) = (
            nearest(n, &c.road_a, Vec2::from(c.position_xz_m), c.edge_a, c.station_a_m),
            nearest(n, &c.road_b, Vec2::from(c.position_xz_m), c.edge_b, c.station_b_m),
        ) {
            if (a - b).abs() < 6. {
                stats.unresolved_clearances += 1;
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    fn profile_fixture(heights: [f32;4]) -> RoadNetwork {
        serde_json::from_value(serde_json::json!({
            "roads":[], "nodes":[{"id":0,"position_m":[0.,0.,0.],"layer":0,"edges":[0]},
                {"id":1,"position_m":[18.,0.,0.],"layer":0,"edges":[0]}],
            "edges":[{"id":0,"road_id":"profile-test","from_node":0,"to_node":1,
                "polyline_m":[[0.,0.,0.],[18.,0.,0.]],"width_m":12.,"structure":"surface"}],
            "resolved_profiles":[[[0.,heights[0],0.],[6.,heights[1],0.],
                [12.,heights[2],0.],[18.,heights[3],0.]]]
        })).unwrap()
    }
    fn build_profile_fixture(n: &mut RoadNetwork) -> Result<()> {
        build(n, BuildOptions::default(), &mut BTreeMap::new(), &mut BuildStats::default())
    }
    #[test]
    fn explicit_crossing_selects_the_authored_edge_on_a_repeated_road() {
        let mut n = profile_fixture([0.;4]);
        let mut other = n.edges[0].clone();
        other.id = 1;
        other.polyline_m = vec![[0.,7.,4.],[18.,7.,4.]];
        n.edges.push(other);
        let near = Vec2::new(9.,4.);
        assert_eq!(nearest(&n,"profile-test",near,None,None).unwrap().0,1);
        assert_eq!(nearest(&n,"profile-test",near,Some(0),None).unwrap().0,0);
        assert!(nearest(&n,"profile-test",near,Some(2),None).is_none());
    }
    #[test]
    fn crossing_station_distinguishes_a_returning_loop_from_the_endpoint_join() {
        let mut n=profile_fixture([0.;4]);
        n.edges[0].polyline_m=vec![[0.,0.,0.],[10.,0.,0.],[10.,0.,20.],[0.,7.,20.],[0.,7.,0.],[10.,7.,0.]];
        let q=Vec2::new(5.,0.);
        assert_eq!(nearest(&n,"profile-test",q,Some(0),Some(5.)).unwrap().3,0.);
        assert_eq!(nearest(&n,"profile-test",q,Some(0),Some(65.)).unwrap().3,7.);
    }
    #[test]
    fn malformed_crossing_owner_cannot_silently_drop_clearance() {
        let mut n = profile_fixture([0.;4]);
        n.grade_separated_crossings = serde_json::from_value(serde_json::json!([
            {"road_a":"profile-test","road_b":"profile-test","edge_a":99,
             "position_xz_m":[9.,0.],"clearance_m":7.}
        ])).unwrap();
        assert!(build_profile_fixture(&mut n).unwrap_err().to_string().contains("edge owner"));
    }
    #[test]
    fn malformed_junction_extension_rejects_nonexistent_nodes() {
        let mut n = profile_fixture([0.;4]);
        n.junction_mouth_extensions = serde_json::from_value(serde_json::json!([
            {"node":99,"position_xz_m":[9.,0.],"radius_m":10.}
        ])).unwrap();
        assert!(build_profile_fixture(&mut n).unwrap_err().to_string().contains("junction mouth"));
    }
    #[test]
    fn short_ground_link_unifies_overlapping_aprons_but_bridge_retains_its_level() {
        let mut n=profile_fixture([0.;4]);
        n.unified_apron_edges=vec![0];
        n.nodes[0].edges=vec![0,0,0];n.nodes[1].edges=vec![0,0,0];
        n.nodes[1].position_m=[40.,0.1,0.];
        n.edges[0].polyline_m=vec![[0.,0.,0.],[40.,0.1,0.]];
        let (_,mapping)=patches(&n);
        assert_eq!(mapping[0],mapping[1]);
        n.edges[0].structure="bridge".into();
        let (_,mapping)=patches(&n);
        assert_ne!(mapping[0],mapping[1]);
    }
    #[test]
    fn solved_profile_drives_the_rendered_road_and_shared_node_heights() {
        let mut n = profile_fixture([0.,0.15,0.3,0.45]);
        build_profile_fixture(&mut n).unwrap();
        assert_eq!(n.nodes[1].position_m[1],0.45);
        assert_eq!(n.edges[0].polyline_m[2][1],0.3);
    }
    #[test]
    fn stale_solved_profile_cannot_move_the_route() {
        let mut n = profile_fixture([0.;4]);
        n.resolved_profiles.as_mut().unwrap()[0][1][0] = 6.1;
        assert!(build_profile_fixture(&mut n).unwrap_err().to_string().contains("horizontal topology"));
    }
    #[test]
    fn unsafe_solved_profiles_reject_steep_grades_and_abrupt_crests() {
        let mut steep = profile_fixture([0.,1.,2.,3.]);
        assert!(build_profile_fixture(&mut steep).unwrap_err().to_string().contains("grade"));
        let mut crest = profile_fixture([0.,0.4,0.,0.]);
        assert!(build_profile_fixture(&mut crest).unwrap_err().to_string().contains("crest"));
    }
    #[test]
    fn vertical_corner_rounding_preserves_route_and_grade_without_a_sharp_crest() {
        let source=[[0.,0.,0.],[10.,0.,0.],[20.,1.,0.],[30.,1.,0.]];
        let road=smooth_vertical_profile(&source,1.);
        assert_eq!(road.first().unwrap(),&source[0]);assert_eq!(road.last().unwrap(),&source[3]);
        assert!(road.iter().all(|p|p[2]==0. && p[1]>=0. && p[1]<=1.));
        let slopes:Vec<_>=road.windows(2).map(|p|(p[1][1]-p[0][1])/(p[1][0]-p[0][0])).collect();
        assert!(slopes.iter().all(|g|*g>=-0.00001 && *g<=0.10001));
        assert!(slopes.windows(2).all(|g|(g[1]-g[0]).abs()<0.011));
    }
    #[test]
    fn looping_ramp_does_not_reenter_endpoint_apron() {
        let patch = Patch { polygon: vec![Vec2::new(-10.,-10.), Vec2::new(10.,-10.),
            Vec2::new(10.,10.), Vec2::new(-10.,10.)], height: 20., center: Vec2::ZERO, radius: 15. };
        let points = vec![Vec3::new(0.,20.,0.), Vec3::new(15.,20.,0.),
            Vec3::new(30.,15.,0.), Vec3::new(0.,10.,0.), Vec3::new(-30.,10.,0.)];
        assert_eq!(apron_stations(&points,&patch,false,12.), vec![true,true,false,false,false]);
        assert_eq!(apron_stations(&points,&patch,true,12.), vec![false;5]);
    }
    #[test]
    fn large_coordinate_straights_do_not_flip_bank() {
        let points: Vec<_> = (0..80)
            .map(|i| Vec3::new(9000. + i as f32 * 6.17, 40., 6000. + i as f32 * 3.91))
            .collect();
        assert!((0..points.len()).all(|i| bank_curve(&points, i).abs() < 0.001));
    }
    #[test]
    fn finely_tessellated_straight_does_not_generate_alternating_bank() {
        let points:Vec<_>=(0..200).map(|i|Vec3::new(9000.+i as f32*0.983,40.,6000.+i as f32*0.183)).collect();
        assert!((20..180).all(|i|bank_curve(&points,i).abs()<0.02));
    }
    #[test]
    fn bends_bank_continuously_in_the_turn_direction() {
        let points: Vec<_> = (0..80)
            .map(|i| {
                let a = i as f32 * 0.01;
                Vec3::new(a.cos() * 500., 0., a.sin() * 500.)
            })
            .collect();
        let curves: Vec<_> = (3..77).map(|i| bank_curve(&points, i)).collect();
        assert!(curves.iter().all(|v| *v > 0.9 && *v <= 1.));
        assert!(curves.windows(2).all(|v| (v[1] - v[0]).abs() < 0.01));
    }
    #[test]
    fn convex_subtraction_preserves_area() {
        let p = Patch {
            polygon: vec![
                Vec2::new(-1., -1.),
                Vec2::new(1., -1.),
                Vec2::new(1., 1.),
                Vec2::new(-1., 1.),
            ],
            height: 0.,
            center: Vec2::ZERO,
            radius: 2.,
        };
        let tri = vec![
            Vec3::new(-2., 0., -2.),
            Vec3::new(2., 0., -2.),
            Vec3::new(0., 0., 2.),
        ];
        let pieces = subtract(tri, &p);
        let area: f32 = pieces
            .iter()
            .map(|poly| {
                (1..poly.len() - 1)
                    .map(|i| (poly[i] - poly[0]).cross(poly[i + 1] - poly[0]).length() * 0.5)
                    .sum::<f32>()
            })
            .sum();
        assert!((area - 4.5).abs() < 0.001, "{area}");
    }
    #[test]
    fn hull_rejects_internal_mouth_points() {
        let p = hull(vec![
            Vec2::ZERO,
            Vec2::new(-1., -1.),
            Vec2::new(1., -1.),
            Vec2::new(1., 1.),
            Vec2::new(-1., 1.),
        ]);
        assert_eq!(p.len(), 4);
        assert!(inside(Vec2::ZERO, &p));
    }
    #[test]
    fn resample_keeps_endpoints() {
        let p = resample(&[[0., 0., 0.], [20., 2., 0.]], 8.);
        assert_eq!(p.first().unwrap(), &Vec3::ZERO);
        assert_eq!(p.last().unwrap(), &Vec3::new(20., 2., 0.));
        assert!(p.windows(2).all(|w| w[0].distance(w[1]) <= 8.01));
    }
}
