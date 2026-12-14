//! Terrain and structure greybox compiled into the existing world mesh/collision adapter.
//! All dimensions are metres in the approved, compacted Aster Bay coordinate system.
use super::{BuildOptions, Chunk, GeneratedVertex, Geometry, RoadNetwork};
use anyhow::Result;
use std::collections::{BTreeMap, HashMap};

pub fn base_height(x: f32, z: f32) -> f32 {
    let x = x / 1000.;
    let z = z / 1000.;
    let x = if x > 9.84 {
        x + 0.76
    } else if x > 6.8 {
        6.8 + (x - 6.8) / 0.8
    } else {
        x
    };
    let z = if z > 9.1 {
        z + 0.9
    } else if z > 5.5 {
        5.5 + (z - 5.5) / 0.8
    } else {
        z
    };
    12. + 325. * (-((x - 2.3) / 3.15).powi(2) - ((z - 2.15) / 3.8).powi(2)).exp()
        + 85. * (-((x - 5.4) / 2.25).powi(2) - ((z - 1.2) / 2.4).powi(2)).exp()
        + 55. * (-((x - 8.5) / 2.2).powi(2) - ((z - 3.2) / 1.7).powi(2)).exp()
}
#[derive(Clone)]
struct Segment {
    owner: usize,
    a: [f32; 3],
    b: [f32; 3],
    half: f32,
    tunnel: bool,
    ground: bool,
    bank: f32,
}
struct Corridors {
    segments: Vec<Segment>,
    grid: HashMap<(i32, i32), Vec<usize>>,
    junctions: Vec<Vec<[f32; 2]>>,
    junction_grid: HashMap<(i32, i32), Vec<usize>>,
}
impl Corridors {
    fn new(network: &RoadNetwork) -> Self {
        let mut out = Self {
            segments: vec![],
            grid: HashMap::new(),
            junctions: super::roads::ground_junction_footprints(network),
            junction_grid: HashMap::new(),
        };
        for (i, p) in out.junctions.iter().enumerate() {
            let minx = p.iter().map(|p| p[0]).fold(f32::INFINITY, f32::min) - 32.;
            let maxx = p.iter().map(|p| p[0]).fold(f32::NEG_INFINITY, f32::max) + 32.;
            let minz = p.iter().map(|p| p[1]).fold(f32::INFINITY, f32::min) - 32.;
            let maxz = p.iter().map(|p| p[1]).fold(f32::NEG_INFINITY, f32::max) + 32.;
            for x in (minx / 64.).floor() as i32..=(maxx / 64.).floor() as i32 {
                for z in (minz / 64.).floor() as i32..=(maxz / 64.).floor() as i32 {
                    out.junction_grid.entry((x, z)).or_default().push(i);
                }
            }
        }
        for e in &network.edges {
            for pair in e.polyline_m.windows(2) {
                let s = Segment {
                    owner: e.id,
                    a: pair[0],
                    b: pair[1],
                    half: e.width_m * 0.5,
                    tunnel: e.structure == "tunnel",
                    ground: e.structure == "surface" && e.road_type != "highway",
                    bank: e.bank_degrees.to_radians(),
                };
                let i = out.segments.len();
                let reach = s.half + 28.;
                for x in ((s.a[0].min(s.b[0]) - reach) / 64.).floor() as i32
                    ..=((s.a[0].max(s.b[0]) + reach) / 64.).floor() as i32
                {
                    for z in ((s.a[2].min(s.b[2]) - reach) / 64.).floor() as i32
                        ..=((s.a[2].max(s.b[2]) + reach) / 64.).floor() as i32
                    {
                        out.grid.entry((x, z)).or_default().push(i);
                    }
                }
                out.segments.push(s);
            }
        }
        out
    }
    fn nearby(&self, x: f32, z: f32) -> impl Iterator<Item = &Segment> {
        self.grid
            .get(&((x / 64.).floor() as i32, (z / 64.).floor() as i32))
            .into_iter()
            .flatten()
            .map(|&i| &self.segments[i])
    }
    fn clear(&self, x: f32, z: f32, radius: f32) -> bool {
        !self
            .nearby(x, z)
            .any(|s| project(s, x, z).0 < s.half + radius)
    }
    fn height(&self, x: f32, z: f32, base: f32) -> f32 {
        let mut height = base;
        let mut best = f32::MAX;
        for s in self.nearby(x, z).filter(|s| s.ground) {
            let (d, t, _side) = project(s, x, z);
            let edge = (d - s.half - 2.).max(0.);
            if edge < 26. && d < best {
                best = d;
                // Road banking changes sign with curvature and fades at junctions.
                // Conservative underlay avoids intersecting its lower banked edge.
                let target = s.a[1] + (s.b[1] - s.a[1]) * t
                    - (s.half + 2.) * s.bank.abs().min(8_f32.to_radians()).sin()
                    - 0.25;
                let blend = (1. - edge / 26.).clamp(0., 1.);
                let blend = blend * blend * (3. - 2. * blend);
                height = base + (target - base) * blend;
            }
        }
        height
    }
    fn tunnel_cell(&self, x: f32, z: f32, step: f32) -> bool {
        // Remove entire cells touching the tunnel interior, including portal cells.
        self.nearby(x, z)
            .filter(|s| s.tunnel)
            .any(|s| project(s, x, z).0 < s.half + step * 0.72 + 1.)
    }
}
// Check every emitted Container Crown post/arm footprint, including a 2m road margin.
// Segment-vs-expanded rectangle is conservative at corners and cannot miss an interior crossing.
fn container_crown_clear(corridors: &Corridors, x: f32, z: f32) -> bool {
    for off in [-40., 0., 40.] {
        for (half, back, front) in [(2., 12., 12.), (3., 12., 75.)] {
            for s in &corridors.segments {
                let margin = s.half + 2.;
                let lo = [x + off - half - margin, z - back - margin];
                let hi = [x + off + half + margin, z + front + margin];
                let a = [s.a[0], s.a[2]];
                let b = [s.b[0], s.b[2]];
                let (mut enter, mut exit) = (0_f32, 1_f32);
                let mut intersects = true;
                for axis in 0..2 {
                    let delta = b[axis] - a[axis];
                    if delta.abs() < 0.00001 {
                        if a[axis] < lo[axis] || a[axis] > hi[axis] {
                            intersects = false;
                            break;
                        }
                    } else {
                        let t0 = (lo[axis] - a[axis]) / delta;
                        let t1 = (hi[axis] - a[axis]) / delta;
                        enter = enter.max(t0.min(t1));
                        exit = exit.min(t0.max(t1));
                        if enter > exit {
                            intersects = false;
                            break;
                        }
                    }
                }
                if intersects {
                    return false;
                }
            }
        }
    }
    true
}
fn container_crown_position(corridors: &Corridors, origin: [f32; 2]) -> Option<[f32; 2]> {
    if container_crown_clear(corridors, origin[0], origin[1]) {
        return Some(origin);
    }
    // Keep the silhouette in the approved vicinity and move render/collision together.
    for radius in [45., 75., 105., 150.] {
        for off in [
            [radius, 0.],
            [-radius, 0.],
            [0., radius],
            [0., -radius],
            [radius, radius],
            [-radius, radius],
            [radius, -radius],
            [-radius, -radius],
        ] {
            let p = [origin[0] + off[0], origin[1] + off[1]];
            if container_crown_clear(corridors, p[0], p[1]) {
                return Some(p);
            }
        }
    }
    None
}
fn project(s: &Segment, x: f32, z: f32) -> (f32, f32, f32) {
    let dx = s.b[0] - s.a[0];
    let dz = s.b[2] - s.a[2];
    let l2 = dx * dx + dz * dz;
    let t = if l2 > 0.001 {
        ((x - s.a[0]) * dx + (z - s.a[2]) * dz) / l2
    } else {
        0.
    }
    .clamp(0., 1.);
    let px = x - s.a[0] - t * dx;
    let pz = z - s.a[2] - t * dz;
    let side = if l2 > 0.001 {
        (px * (-dz) + pz * dx) / l2.sqrt()
    } else {
        0.
    };
    ((px * px + pz * pz).sqrt(), t, side)
}
fn polygon(value: &serde_json::Value, key: &str) -> Vec<[f32; 2]> {
    value
        .get(key)
        .and_then(|v| v.as_array())
        .into_iter()
        .flatten()
        .filter_map(|p| {
            Some([
                p.get(0)?.as_f64()? as f32 * 1000.,
                p.get(1)?.as_f64()? as f32 * 1000.,
            ])
        })
        .collect()
}
fn inside(p: [f32; 2], poly: &[[f32; 2]]) -> bool {
    let mut odd = false;
    for i in 0..poly.len() {
        let a = poly[i];
        let b = poly[(i + 1) % poly.len()];
        if (a[1] > p[1]) != (b[1] > p[1])
            && p[0] < (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1]) + a[0]
        {
            odd = !odd;
        }
    }
    odd
}
fn empty(collidable: bool, props: u32) -> Geometry {
    Geometry {
        vertices: vec![],
        indices: vec![],
        props,
        collidable,
        texture: None,
    }
}
fn tri(g: &mut Geometry, a: [f32; 3], b: [f32; 3], c: [f32; 3], color: [u8; 4]) {
    let u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
    let n = [
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    ];
    let l = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
    if l < 1e-6 {
        return;
    }
    let n = [n[0] / l, n[1] / l, n[2] / l];
    let at = g.vertices.len() as u32;
    for p in [a, b, c] {
        g.vertices.push(GeneratedVertex {
            position: p,
            uv: [p[0] / 4., p[2] / 4.],
            normal: n,
            color,
        });
    }
    g.indices.extend([at, at + 1, at + 2]);
}
fn quad(g: &mut Geometry, a: [f32; 3], b: [f32; 3], c: [f32; 3], d: [f32; 3], color: [u8; 4]) {
    tri(g, a, b, c, color);
    tri(g, a, c, d, color);
}
fn clip_half(poly: &[[f32; 3]], a: [f32; 2], b: [f32; 2], keep_inside: bool) -> Vec<[f32; 3]> {
    let mut out = Vec::new();
    let sign = if keep_inside { 1. } else { -1. };
    for i in 0..poly.len() {
        let p = poly[i];
        let q = poly[(i + 1) % poly.len()];
        let distance =
            |v: [f32; 3]| sign * ((b[0] - a[0]) * (v[2] - a[1]) - (b[1] - a[1]) * (v[0] - a[0]));
        let dp = distance(p);
        let dq = distance(q);
        if dp >= 0. {
            out.push(p);
        }
        if (dp >= 0.) != (dq >= 0.) {
            let t = (dp / (dp - dq)).clamp(0., 1.);
            out.push([
                p[0] + (q[0] - p[0]) * t,
                p[1] + (q[1] - p[1]) * t,
                p[2] + (q[2] - p[2]) * t,
            ]);
        }
    }
    out
}
fn subtract_corridor(poly: Vec<[f32; 3]>, s: &Segment) -> Vec<Vec<[f32; 3]>> {
    let dx = s.b[0] - s.a[0];
    let dz = s.b[2] - s.a[2];
    let l = (dx * dx + dz * dz).sqrt();
    if l < 0.01 {
        return vec![poly];
    }
    let h = s.half + 2.;
    let rx = -dz / l * h;
    let rz = dx / l * h;
    let rect = [
        [s.a[0] - rx, s.a[2] - rz],
        [s.b[0] - rx, s.b[2] - rz],
        [s.b[0] + rx, s.b[2] + rz],
        [s.a[0] + rx, s.a[2] + rz],
    ];
    subtract_footprint(poly, &rect)
}
fn subtract_footprint(poly: Vec<[f32; 3]>, rect: &[[f32; 2]]) -> Vec<Vec<[f32; 3]>> {
    let mut remainder = poly;
    let mut outside = Vec::new();
    for i in 0..rect.len() {
        let a = rect[i];
        let b = rect[(i + 1) % rect.len()];
        let part = clip_half(&remainder, a, b, false);
        if part.len() > 2 {
            outside.push(part);
        }
        remainder = clip_half(&remainder, a, b, true);
        if remainder.len() < 3 {
            break;
        }
    }
    outside
}
fn terrain_quad(
    g: &mut Geometry,
    a: [f32; 3],
    b: [f32; 3],
    c: [f32; 3],
    d: [f32; 3],
    color: [u8; 4],
    corridors: &Corridors,
    step: f32,
) {
    let x = (a[0] + c[0]) * 0.5;
    let z = (a[2] + c[2]) * 0.5;
    let mut polygons = vec![vec![a, b, c], vec![a, c, d]];
    for s in corridors
        .nearby(x, z)
        .filter(|s| {
            let (distance,t,_) = project(s,x,z);
            let road_height=s.a[1]+(s.b[1]-s.a[1])*t;
            let terrain_high=a[1].max(b[1]).max(c[1]).max(d[1]);
            // Retain terrain beneath a high bridge, but cut terrain that
            // rises into the actual driving deck of an elevated road.
            distance < s.half+step*0.8+1.
                && (s.ground || (!s.tunnel && terrain_high>road_height-2.))
        })
    {
        polygons = polygons
            .into_iter()
            .flat_map(|p| subtract_corridor(p, s))
            .collect();
    }
    if let Some(ids) = corridors
        .junction_grid
        .get(&((x / 64.).floor() as i32, (z / 64.).floor() as i32))
    {
        for &id in ids {
            polygons = polygons
                .into_iter()
                .flat_map(|p| subtract_footprint(p, &corridors.junctions[id]))
                .collect();
        }
    }
    for p in polygons {
        for i in 1..p.len() - 1 {
            // Clipping can leave sub-centimetre slivers at kilometre-scale coordinates.
            // Their almost vertical numerical normals amplify the collision edge tolerance.
            let a = glam::Vec2::new(p[0][0], p[0][2]);
            let b = glam::Vec2::new(p[i][0], p[i][2]);
            let c = glam::Vec2::new(p[i + 1][0], p[i + 1][2]);
            let longest = a.distance(b).max(b.distance(c)).max(c.distance(a));
            if (b - a).perp_dot(c - a).abs() / longest.max(0.001) < 0.02 {
                continue;
            }
            tri(g, p[0], p[i], p[i + 1], color);
        }
    }
}
fn box_mesh(g: &mut Geometry, lo: [f32; 3], hi: [f32; 3], color: [u8; 4]) {
    let p = [
        [lo[0], lo[1], lo[2]],
        [hi[0], lo[1], lo[2]],
        [hi[0], lo[1], hi[2]],
        [lo[0], lo[1], hi[2]],
        [lo[0], hi[1], lo[2]],
        [hi[0], hi[1], lo[2]],
        [hi[0], hi[1], hi[2]],
        [lo[0], hi[1], hi[2]],
    ];
    for f in [
        [0, 3, 2, 1],
        [4, 5, 6, 7],
        [0, 1, 5, 4],
        [1, 2, 6, 5],
        [2, 3, 7, 6],
        [3, 0, 4, 7],
    ] {
        quad(g, p[f[0]], p[f[1]], p[f[2]], p[f[3]], color);
    }
}
fn store(chunks: &mut BTreeMap<(i32, i32), Chunk>, key: (i32, i32), g: Geometry, size: f32) {
    if g.indices.is_empty() {
        return;
    }
    let c = chunks.entry(key).or_insert_with(|| Chunk {
        key: [key.0, key.1],
        meshes: vec![],
        bounds_min: [key.0 as f32 * size, f32::MAX, key.1 as f32 * size],
        bounds_max: [
            (key.0 + 1) as f32 * size,
            f32::MIN,
            (key.1 + 1) as f32 * size,
        ],
    });
    for v in &g.vertices {
        for k in 0..3 {
            c.bounds_min[k] = c.bounds_min[k].min(v.position[k]);
            c.bounds_max[k] = c.bounds_max[k].max(v.position[k]);
        }
    }
    c.meshes.push(g);
}
fn key(x: f32, z: f32, size: f32) -> (i32, i32) {
    ((x / size).floor() as i32, (z / size).floor() as i32)
}

pub fn build(
    network: &RoadNetwork,
    options: BuildOptions,
    chunks: &mut BTreeMap<(i32, i32), Chunk>,
) -> Result<()> {
    let size = options.chunk_size;
    let step = options.terrain_step;
    anyhow::ensure!(
        size.is_finite() && size >= 128. && step.is_finite() && step >= 4. && step <= 64.,
        "invalid terrain tile dimensions"
    );
    let coast = polygon(&network.geography, "coastline_km");
    let reservoir = polygon(&network.geography, "reservoir_km");
    let harbor = polygon(&network.geography, "harbor_km");
    let river_points = polygon(&network.geography, "river_km");
    let river: Vec<Segment> = river_points
        .windows(2)
        .map(|p| Segment {
            owner: usize::MAX,
            a: [p[0][0], base_height(p[0][0], p[0][1]) - 6., p[0][1]],
            b: [p[1][0], base_height(p[1][0], p[1][1]) - 6., p[1][1]],
            half: 43.,
            tunnel: false,
            ground: false,
            bank: 0.,
        })
        .collect();
    let corridors = Corridors::new(network);
    let reservoir_level = base_height(5350., 3750.) - 8.;
    let mut pit_samples: Vec<f32> = network
        .edges
        .iter()
        .filter(|e| {
            network
                .roads
                .iter()
                .any(|r| r.id == e.road_id && r.name == "Redstone lower pit loop")
        })
        .flat_map(|e| e.polyline_m.iter().map(|p| p[1]))
        .collect();
    pit_samples.sort_by(f32::total_cmp);
    let pit_floor = pit_samples
        .get(pit_samples.len() / 2)
        .copied()
        .unwrap_or(18.)
        - 0.15;
    let ground_height = |x: f32, z: f32| {
        let p = [x, z];
        let mut base = if !inside(p, &coast) || inside(p, &harbor) {
            -8.
        } else if inside(p, &reservoir) {
            reservoir_level - 18.
        } else {
            base_height(x, z)
        };
        let radius = (((x - 4050.) / 1250.).powi(2) + ((z - 7540.) / 1100.).powi(2)).sqrt();
        if radius < 1. {
            let bench = if radius < 0.34 {
                pit_floor
            } else if radius < 0.61 {
                pit_floor + 14.
            } else if radius < 0.84 {
                pit_floor + 29.
            } else {
                pit_floor + 43.
            };
            let blend = ((1. - radius) / 0.12).clamp(0., 1.);
            base = base + (bench - base) * blend;
        }
        for s in &river {
            let (distance, t, _) = project(s, x, z);
            if distance < 61. {
                let river_y = s.a[1] + (s.b[1] - s.a[1]) * t;
                let blend = ((61. - distance) / 18.).clamp(0., 1.);
                base = base + ((river_y - 7.) - base) * blend;
            }
        }
        corridors.height(x, z, base)
    };
    // Cells share identical global grid coordinates at boundaries, preventing cracks.
    let nx = (14000. / size).ceil() as i32;
    let nz = (12000. / size).ceil() as i32;
    let n = (size / step).ceil() as usize;
    let stride = size / n as f32;
    for cx in 0..nx {
        for cz in 0..nz {
            let mut terrain = empty(true, 1);
            let mut water = empty(false, 1);
            for i in 0..n {
                for j in 0..n {
                    let x = cx as f32 * size + i as f32 * stride;
                    let z = cz as f32 * size + j as f32 * stride;
                    let xm = x + stride * 0.5;
                    let zm = z + stride * 0.5;
                    if !corridors.tunnel_cell(xm, zm, stride) {
                        let a = [x, ground_height(x, z), z];
                        let b = [x, ground_height(x, z + stride), z + stride];
                        let c = [
                            x + stride,
                            ground_height(x + stride, z + stride),
                            z + stride,
                        ];
                        let d = [x + stride, ground_height(x + stride, z), z];
                        let quarry =
                            ((xm - 4050.) / 1250.).powi(2) + ((zm - 7540.) / 1100.).powi(2) < 1.;
                        let col = if quarry {
                            [148, 117, 89, 255]
                        } else if xm < 6200. {
                            [91, 112, 83, 255]
                        } else {
                            [130, 137, 110, 255]
                        };
                        terrain_quad(&mut terrain, a, b, c, d, col, &corridors, stride);
                    }
                    let p = [xm, zm];
                    let level = if !inside(p, &coast) || inside(p, &harbor) {
                        Some(4.)
                    } else if inside(p, &reservoir) {
                        Some(reservoir_level)
                    } else {
                        None
                    };
                    if let Some(y) = level {
                        quad(
                            &mut water,
                            [x, y, z],
                            [x, y, z + stride],
                            [x + stride, y, z + stride],
                            [x + stride, y, z],
                            [38, 91, 113, 255],
                        );
                    }
                }
            }
            store(chunks, (cx, cz), terrain, size);
            store(chunks, (cx, cz), water, size);
        }
    }
    let mut structures: BTreeMap<(i32, i32), Geometry> = BTreeMap::new();
    for s in &river {
        let dx = s.b[0] - s.a[0];
        let dz = s.b[2] - s.a[2];
        let length = (dx * dx + dz * dz).sqrt();
        let count = (length / 64.).ceil() as usize;
        if length < 0.01 {
            continue;
        }
        let rx = -dz / length;
        let rz = dx / length;
        let mut water = empty(false, 1);
        for i in 0..count {
            let t = i as f32 / count as f32;
            let u = (i + 1) as f32 / count as f32;
            let a = [
                s.a[0] + dx * t,
                s.a[1] + (s.b[1] - s.a[1]) * t,
                s.a[2] + dz * t,
            ];
            let b = [
                s.a[0] + dx * u,
                s.a[1] + (s.b[1] - s.a[1]) * u,
                s.a[2] + dz * u,
            ];
            quad(
                &mut water,
                [a[0] + rx * 43., a[1], a[2] + rz * 43.],
                [b[0] + rx * 43., b[1], b[2] + rz * 43.],
                [b[0] - rx * 43., b[1], b[2] - rz * 43.],
                [a[0] - rx * 43., a[1], a[2] - rz * 43.],
                [38, 91, 113, 255],
            );
        }
        super::add_geometry(chunks, water, size);
    }
    for e in &network.edges {
        if e.structure == "tunnel" {
            for p in e.polyline_m.windows(2) {
                let a = p[0];
                let b = p[1];
                let dx = b[0] - a[0];
                let dz = b[2] - a[2];
                let len = (dx * dx + dz * dz).sqrt();
                if len < 0.01 {
                    continue;
                }
                let rx = -dz / len;
                let rz = dx / len;
                let h = e.width_m * 0.5 + 0.75;
                let l0 = [a[0] - rx * h, a[1], a[2] - rz * h];
                let r0 = [a[0] + rx * h, a[1], a[2] + rz * h];
                let l1 = [b[0] - rx * h, b[1], b[2] - rz * h];
                let r1 = [b[0] + rx * h, b[1], b[2] + rz * h];
                let up = |mut q: [f32; 3]| {
                    q[1] += 5.;
                    q
                };
                let mx = (a[0] + b[0]) * 0.5;
                let mz = (a[2] + b[2]) * 0.5;
                let my = (a[1] + b[1]) * 0.5;
                // Open the five-metre shell at other roads entering this tunnel
                // level, including a level junction. The tunnel itself must not
                // satisfy this test or close a road mouth with its sidewall.
                if corridors.nearby(mx, mz).any(|s| {
                    let (distance, t, _) = project(s, mx, mz);
                    let height = s.a[1] + (s.b[1] - s.a[1]) * t;
                    s.owner != e.id
                        && distance < s.half + e.width_m * 0.5 + 1.
                        && height > my - 0.25
                        && height < my + 5.8
                }) {
                    continue;
                }
                let g = structures
                    .entry(key((a[0] + b[0]) * 0.5, (a[2] + b[2]) * 0.5, size))
                    .or_insert_with(|| empty(true, 1));
                let col = [116, 122, 128, 255];
                quad(g, l0, l1, up(l1), up(l0), col);
                quad(g, r1, r0, up(r0), up(r1), col);
                quad(g, up(l0), up(l1), up(r1), up(r0), [89, 95, 100, 255]);
            }
        } else if matches!(e.structure.as_str(), "bridge" | "viaduct") || e.road_type == "highway" {
            let mut station = 0.;
            for p in e.polyline_m.windows(2) {
                station += ((p[1][0] - p[0][0]).powi(2) + (p[1][2] - p[0][2]).powi(2)).sqrt();
                if station < 100. {
                    continue;
                }
                station = 0.;
                let a = p[1];
                let ground = ground_height(a[0], a[2]);
                if a[1] - ground < 4. {
                    continue;
                }
                // Keep the space beneath a bridge open wherever another road passes.
                if corridors.nearby(a[0], a[2]).any(|s| {
                    let (distance, t, _) = project(s, a[0], a[2]);
                    let height = s.a[1] + (s.b[1] - s.a[1]) * t;
                    distance < s.half + 3. && height < a[1] - 3. && height > ground - 1.
                }) {
                    continue;
                }
                let g = structures
                    .entry(key(a[0], a[2], size))
                    .or_insert_with(|| empty(true, 1));
                box_mesh(
                    g,
                    [a[0] - 1.5, ground, a[2] - 1.5],
                    [a[0] + 1.5, a[1] - 0.6, a[2] + 1.5],
                    [151, 155, 151, 255],
                );
            }
        }
        // Barrier ribbons use road frames and leave junction/portal mouths open.
        if e.structure != "tunnel"
            && (matches!(e.structure.as_str(), "bridge" | "viaduct")
                || e.road_type == "highway"
                || e.district == "crown")
        {
            let total: f32 = e
                .polyline_m
                .windows(2)
                .map(|p| ((p[1][0] - p[0][0]).powi(2) + (p[1][2] - p[0][2]).powi(2)).sqrt())
                .sum();
            let mut station = 0.;
            for (sample, p) in e.polyline_m.windows(2).enumerate() {
                let a = p[0];
                let b = p[1];
                let dx = b[0] - a[0];
                let dz = b[2] - a[2];
                let len = (dx * dx + dz * dz).sqrt();
                let mid = station + len * 0.5;
                station += len;
                if len < 0.01 || mid < e.width_m * 1.5 || mid > total - e.width_m * 1.5 {
                    continue;
                }
                let rx = -dz / len;
                let rz = dx / len;
                let half = e.width_m * 0.5 + 2.0;
                let g = structures
                    .entry(key((a[0] + b[0]) * 0.5, (a[2] + b[2]) * 0.5, size))
                    .or_insert_with(|| empty(true, 1));
                for side in [-1., 1.] {
                    let previous = e.polyline_m[sample.saturating_sub(1)];
                    let turn = ((a[0] - previous[0]) * dz - (a[2] - previous[2]) * dx).signum();
                    let bank =
                        -side * half * e.bank_degrees.clamp(-8., 8.).to_radians().sin() * turn;
                    let a = [
                        a[0] + side * rx * half,
                        a[1] + bank,
                        a[2] + side * rz * half,
                    ];
                    let b = [
                        b[0] + side * rx * half,
                        b[1] + bank,
                        b[2] + side * rz * half,
                    ];
                    // Open a barrier at every same-height connecting road mouth,
                    // including roads whose graph node lies just outside this edge.
                    if [
                        a,
                        b,
                        [
                            (a[0] + b[0]) * 0.5,
                            (a[1] + b[1]) * 0.5,
                            (a[2] + b[2]) * 0.5,
                        ],
                    ]
                    .iter()
                    .any(|p| {
                        corridors.nearby(p[0], p[2]).any(|s| {
                            let (distance, t, _) = project(s, p[0], p[2]);
                            let height = s.a[1] + (s.b[1] - s.a[1]) * t;
                            distance < s.half + 0.8 && (height - p[1]).abs() < 2.
                        })
                    }) {
                        continue;
                    }
                    quad(
                        g,
                        a,
                        b,
                        [b[0], b[1] + 1.15, b[2]],
                        [a[0], a[1] + 1.15, a[2]],
                        [183, 179, 158, 255],
                    );
                    quad(
                        g,
                        [a[0], a[1] + 1.15, a[2]],
                        [b[0], b[1] + 1.15, b[2]],
                        b,
                        a,
                        [183, 179, 158, 255],
                    );
                }
            }
        }
    }
    // Sparse massing: deterministic blocks with generous road setbacks, not final architecture.
    for (xmin, xmax, zmin, zmax, height, width, color) in [
        (7600., 9800., 5200., 7200., 90., 35., [150, 158, 171, 255]),
        (6600., 8200., 6000., 8400., 25., 30., [152, 142, 126, 255]),
        (7400., 9900., 2000., 4400., 12., 25., [170, 161, 135, 255]),
        (7800., 10000., 7800., 9400., 20., 65., [127, 139, 147, 255]),
        (
            11900.,
            13200.,
            7800.,
            10300.,
            16.,
            60.,
            [159, 162, 155, 255],
        ),
    ] {
        let mut x = xmin;
        while x < xmax {
            let mut z = zmin;
            while z < zmax {
                if inside([x, z], &coast)
                    && !inside([x, z], &harbor)
                    && corridors.clear(x, z, width * 0.75 + 18.)
                {
                    let y = ground_height(x, z);
                    let h = height
                        * (0.55
                            + (((x as i32 * 31 + z as i32 * 17).unsigned_abs() % 100) as f32)
                                / 140.);
                    let g = structures
                        .entry(key(x, z, size))
                        .or_insert_with(|| empty(true, 1));
                    box_mesh(
                        g,
                        [x - width * 0.5, y, z - width * 0.5],
                        [x + width * 0.5, y + h, z + width * 0.5],
                        color,
                    );
                }
                z += 160.;
            }
            x += 160.;
        }
    }
    if let Some(landmarks) = network.landmarks.as_array() {
        for lm in landmarks {
            let Some(p) = lm.get("position_xz_km").and_then(|p| p.as_array()) else {
                continue;
            };
            let Some(x) = p.first().and_then(|v| v.as_f64()) else {
                continue;
            };
            let Some(z) = p.get(1).and_then(|v| v.as_f64()) else {
                continue;
            };
            let mut x = x as f32 * 1000.;
            let mut z = z as f32 * 1000.;
            let id = lm.get("id").and_then(|v| v.as_str()).unwrap_or("");
            // Anchor-only clearance misses Container Crown's offset posts and long arms.
            if id == "10" {
                let p = container_crown_position(&corridors, [x, z]).ok_or_else(|| {
                    anyhow::anyhow!(
                        "Container Crown has no road-clear footprint near its approved anchor"
                    )
                })?;
                x = p[0];
                z = p[1];
            }
            // Keep silhouettes near their approved anchors without placing collision on a road.
            if id != "10" && !corridors.clear(x, z, 24.) {
                let origin = [x, z];
                for off in [
                    [45., 0.],
                    [-45., 0.],
                    [0., 45.],
                    [0., -45.],
                    [75., 75.],
                    [-75., -75.],
                ] {
                    if corridors.clear(origin[0] + off[0], origin[1] + off[1], 24.) {
                        x = origin[0] + off[0];
                        z = origin[1] + off[1];
                        break;
                    }
                }
            }
            let y = ground_height(x, z);
            // Raised grandstands leave the existing stadium approach roads underneath.
            let y = if id == "04" { y + 10. } else { y };
            let g = structures
                .entry(key(x, z, size))
                .or_insert_with(|| empty(true, 1));
            let c = [195, 177, 125, 255];
            match id {
                "01" => {
                    box_mesh(g, [x - 4., y, z - 4.], [x + 4., y + 100., z + 4.], c);
                    box_mesh(g, [x - 16., y + 60., z - 2.], [x + 16., y + 65., z + 2.], c);
                }
                "02" => box_mesh(
                    g,
                    [x - 8., y - 28., z - 75.],
                    [x + 8., y + 2., z + 75.],
                    [155, 159, 151, 255],
                ),
                "03" => {
                    box_mesh(
                        g,
                        [x - 7., y, z - 7.],
                        [x + 7., y + 55., z + 7.],
                        [215, 208, 182, 255],
                    );
                    box_mesh(
                        g,
                        [x - 11., y + 47., z - 11.],
                        [x + 11., y + 52., z + 11.],
                        c,
                    );
                }
                "04" => {
                    for off in [
                        [-95., 0., 22., 150.],
                        [95., 0., 22., 150.],
                        [0., -85., 170., 22.],
                        [0., 85., 170., 22.],
                    ] {
                        box_mesh(
                            g,
                            [x + off[0] - off[2] * 0.5, y, z + off[1] - off[3] * 0.5],
                            [
                                x + off[0] + off[2] * 0.5,
                                y + 35.,
                                z + off[1] + off[3] * 0.5,
                            ],
                            c,
                        );
                    }
                }
                "05" => {} // Quarry silhouette is supplied by the terrain and road terraces.
                "06" => {
                    box_mesh(
                        g,
                        [x - 22., y, z - 22.],
                        [x + 22., y + 240., z + 22.],
                        [165, 179, 190, 255],
                    );
                    box_mesh(g, [x - 3., y + 240., z - 3.], [x + 3., y + 300., z + 3.], c);
                }
                "07" => {
                    box_mesh(g, [x - 4., y, z - 35.], [x + 4., y + 100., z - 29.], c);
                    box_mesh(g, [x - 4., y, z + 29.], [x + 4., y + 100., z + 35.], c);
                    box_mesh(g, [x - 4., y + 90., z - 35.], [x + 4., y + 98., z + 35.], c);
                }
                "08" => {
                    box_mesh(g, [x - 7., y, z - 7.], [x + 7., y + 65., z + 7.], c);
                    box_mesh(
                        g,
                        [x - 17., y + 58., z - 17.],
                        [x + 17., y + 72., z + 17.],
                        [168, 188, 185, 255],
                    );
                }
                "09" => {
                    for off in [-24., 24.] {
                        box_mesh(
                            g,
                            [x + off - 13., y, z - 13.],
                            [x + off + 13., y + 85., z + 13.],
                            c,
                        );
                    }
                }
                "10" => {
                    for off in [-40., 0., 40.] {
                        box_mesh(
                            g,
                            [x + off - 2., y, z - 12.],
                            [x + off + 2., y + 65., z + 12.],
                            c,
                        );
                        box_mesh(
                            g,
                            [x + off - 3., y + 58., z - 12.],
                            [x + off + 3., y + 64., z + 75.],
                            c,
                        );
                    }
                }
                _ => {}
            }
        }
    }
    // Optional side branches carry small greybox jumps; ordinary road surfaces stay continuous.
    // Take-off/landing are physical geometry. Gameplay rewards remain runtime-owned.
    if let Some(stunts) = network.stunts.as_array() {
        let mut placed = 0;
        for stunt in stunts {
            if placed >= 6 {
                break;
            }
            let typ = stunt.get("type").and_then(|v| v.as_str()).unwrap_or("");
            if !typ.contains("jump") && typ != "construction" && typ != "cliff_drop" {
                continue;
            }
            let Some(pos) = stunt.get("position_xz_km").and_then(|v| v.as_array()) else {
                continue;
            };
            let Some(x) = pos.first().and_then(|v| v.as_f64()) else {
                continue;
            };
            let Some(z) = pos.get(1).and_then(|v| v.as_f64()) else {
                continue;
            };
            let x = x as f32 * 1000.;
            let z = z as f32 * 1000.;
            let mut closest: Option<(f32, [f32; 3], [f32; 3], f32)> = None;
            for e in network
                .edges
                .iter()
                .filter(|e| e.shortcut && e.structure == "surface")
            {
                for p in e.polyline_m.windows(2) {
                    let s = Segment {
                        owner: usize::MAX,
                        a: p[0],
                        b: p[1],
                        half: e.width_m * 0.5,
                        tunnel: false,
                        ground: true,
                        bank: 0.,
                    };
                    let (distance, t, _) = project(&s, x, z);
                    if closest.as_ref().map_or(true, |v| distance < v.0) {
                        closest = Some((
                            distance,
                            [
                                s.a[0] + (s.b[0] - s.a[0]) * t,
                                s.a[1] + (s.b[1] - s.a[1]) * t,
                                s.a[2] + (s.b[2] - s.a[2]) * t,
                            ],
                            s.b,
                            s.half,
                        ));
                    }
                }
            }
            let Some((distance, p, b, half)) = closest else {
                continue;
            };
            if distance > 650. {
                continue;
            }
            let dx = b[0] - p[0];
            let dz = b[2] - p[2];
            let length = (dx * dx + dz * dz).sqrt();
            if length < 1. {
                continue;
            }
            let tx = dx / length;
            let tz = dz / length;
            let rx = -tz;
            let rz = tx;
            let offset = half + 7.;
            let mut selected = None;
            for sign in [-1., 1.] {
                let cx = p[0] + rx * offset * sign;
                let cz = p[2] + rz * offset * sign;
                if corridors.clear(cx, cz, 2.)
                    && inside([cx, cz], &coast)
                    && !inside([cx, cz], &reservoir)
                    && !inside([cx, cz], &harbor)
                {
                    selected = Some(sign);
                    break;
                }
            }
            let Some(sign) = selected else { continue };
            let station = |t: f32, lateral: f32, lift: f32| {
                let x = p[0] + tx * t + rx * lateral * sign;
                let z = p[2] + tz * t + rz * lateral * sign;
                [x, ground_height(x, z) + 0.25 + lift, z]
            };
            let path = [
                station(-28., 0., 0.),
                station(-12., offset, 0.),
                station(0., offset, 0.),
                station(20., offset, 2.4),
                station(43., offset, 0.),
                station(57., offset, 0.),
                station(80., 0., 0.),
            ];
            let mut ramp = empty(true, 1);
            for i in 0..path.len() - 1 {
                if i == 3 {
                    continue;
                }
                let a = path[i];
                let b = path[i + 1];
                let dx = b[0] - a[0];
                let dz = b[2] - a[2];
                let l = (dx * dx + dz * dz).sqrt();
                let nx = -dz / l * 3.;
                let nz = dx / l * 3.;
                terrain_quad(
                    &mut ramp,
                    [a[0] + nx, a[1], a[2] + nz],
                    [b[0] + nx, b[1], b[2] + nz],
                    [b[0] - nx, b[1], b[2] - nz],
                    [a[0] - nx, a[1], a[2] - nz],
                    [158, 130, 81, 255],
                    &corridors,
                    32.,
                );
            }
            super::add_geometry(chunks, ramp, size);
            placed += 1;
        }
    }
    for (k, g) in structures {
        store(chunks, k, g, size);
    }
    Ok(())
}

/// Persistent, renderer-only horizon geometry. Fine streamed cells cover it nearby.
pub fn build_far(network: &RoadNetwork, step: f32, cell_size: f32) -> Vec<Geometry> {
    let step = step.clamp(48., 128.);
    let coast = polygon(&network.geography, "coastline_km");
    let harbor = polygon(&network.geography, "harbor_km");
    let reservoir = polygon(&network.geography, "reservoir_km");
    let reservoir_level = base_height(5350., 3750.) - 8.;
    let mut terrain = empty(false, 1);
    let mut water = empty(false, 1);
    let height = |x: f32, z: f32| {
        let mut y = base_height(x, z) - 1.;
        let r = (((x - 4050.) / 1250.).powi(2) + ((z - 7540.) / 1100.).powi(2)).sqrt();
        if r < 1. {
            let floor = if r < 0.34 {
                18.
            } else if r < 0.61 {
                32.
            } else if r < 0.84 {
                47.
            } else {
                61.
            };
            let blend = ((1. - r) / 0.12).clamp(0., 1.);
            y = y + (floor - y) * blend;
        }
        y
    };
    let nx = (14000. / step).ceil() as usize;
    let nz = (12000. / step).ceil() as usize;
    for i in 0..nx {
        for j in 0..nz {
            let x = i as f32 * step;
            let z = j as f32 * step;
            let p = [x + step * 0.5, z + step * 0.5];
            if !inside(p, &coast) || inside(p, &harbor) || inside(p, &reservoir) {
                let y = if inside(p, &reservoir) {
                    reservoir_level - 1.
                } else {
                    3.
                };
                quad(
                    &mut water,
                    [x, y, z],
                    [x, y, z + step],
                    [x + step, y, z + step],
                    [x + step, y, z],
                    [38, 91, 113, 255],
                );
                continue;
            }
            let color = if x < 6200. {
                [91, 112, 83, 255]
            } else {
                [130, 137, 110, 255]
            };
            quad(
                &mut terrain,
                [x, height(x, z), z],
                [x, height(x, z + step), z + step],
                [x + step, height(x + step, z + step), z + step],
                [x + step, height(x + step, z), z],
                color,
            );
        }
    }
    let mut landmarks = empty(false, 1);
    if let Some(items) = network.landmarks.as_array() {
        for lm in items {
            let Some(p) = lm.get("position_xz_km").and_then(|v| v.as_array()) else {
                continue;
            };
            let Some(x) = p.first().and_then(|v| v.as_f64()) else {
                continue;
            };
            let Some(z) = p.get(1).and_then(|v| v.as_f64()) else {
                continue;
            };
            let x = x as f32 * 1000.;
            let z = z as f32 * 1000.;
            let y = base_height(x, z);
            let id = lm.get("id").and_then(|v| v.as_str()).unwrap_or("");
            let (width, h) = match id {
                "01" => (8., 100.),
                "02" => (16., 35.),
                "03" => (14., 55.),
                "04" => (170., 35.),
                "05" => continue,
                "06" => (44., 300.),
                "07" => (8., 100.),
                "08" => (30., 72.),
                "09" => (26., 85.),
                "10" => (12., 65.),
                _ => continue,
            };
            box_mesh(
                &mut landmarks,
                [x - width * 0.5, y, z - width * 0.5],
                [x + width * 0.5, y + h, z + width * 0.5],
                [180, 173, 151, 255],
            );
        }
    }
    let mut cells = BTreeMap::new();
    for g in [terrain, water, landmarks] {
        super::add_geometry(&mut cells, g, cell_size);
    }
    cells.into_values().flat_map(|c| c.meshes).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn road_footprint_clipping_keeps_only_exterior_terrain() {
        let s = Segment {
            owner: usize::MAX,
            a: [0., 0., -20.],
            b: [0., 0., 20.],
            half: 2.,
            ground: true,
            tunnel: false,
            bank: 0.,
        };
        let polygons =
            subtract_corridor(vec![[-10., 0., -10.], [10., 0., -10.], [0., 0., 10.]], &s);
        let area: f32 = polygons
            .iter()
            .map(|p| {
                (0..p.len())
                    .map(|i| p[i][0] * p[(i + 1) % p.len()][2] - p[(i + 1) % p.len()][0] * p[i][2])
                    .sum::<f32>()
                    .abs()
                    * 0.5
            })
            .sum();
        // A 4m exclusion half-width removes 128 square metres from the 200 square metres triangle.
        assert!((area - 72.).abs() < 0.001);
        for p in polygons {
            for v in p {
                assert!(v[0].abs() >= 3.999);
            }
        }
    }
    #[test]
    fn container_crown_relocates_when_offset_post_crosses_road() {
        let segment = Segment {
            owner: usize::MAX,
            a: [-40., 0., -100.],
            b: [-40., 0., 150.],
            half: 6.,
            tunnel: false,
            ground: true,
            bank: 0.,
        };
        let mut corridors = Corridors {
            segments: vec![segment],
            grid: HashMap::new(),
            junctions: vec![],
            junction_grid: HashMap::new(),
        };
        corridors.grid.insert((0, 0), vec![0]);
        assert!(
            corridors.clear(0., 0., 24.),
            "old anchor test clears the conflicting post"
        );
        assert!(!container_crown_clear(&corridors, 0., 0.));
        let relocated = container_crown_position(&corridors, [0., 0.]).unwrap();
        assert_eq!(relocated, [45., 0.]);
        assert!(container_crown_clear(
            &corridors,
            relocated[0],
            relocated[1]
        ));
        assert_eq!(corridors.segments[0].a, [-40., 0., -100.]);
        assert_eq!(corridors.segments[0].b, [-40., 0., 150.]);
    }
    #[test]
    fn approved_terrain_compaction_is_continuous() {
        assert!((base_height(6799.99, 5500.) - base_height(6800.01, 5500.)).abs() < 0.02);
        assert!((base_height(9840. - 0.01, 9100.) - base_height(9840. + 0.01, 9100.)).abs() < 0.02);
    }
    #[test]
    fn corridor_carves_road_without_filling_tunnel() {
        let ground = Segment {
            owner: usize::MAX,
            a: [0., 20., 0.],
            b: [100., 20., 0.],
            half: 5.,
            ground: true,
            tunnel: false,
            bank: 0.,
        };
        let tunnel = Segment {
            ground: false,
            tunnel: true,
            ..ground.clone()
        };
        let mut c = Corridors {
            segments: vec![ground, tunnel],
            grid: HashMap::new(),
            junctions: vec![],
            junction_grid: HashMap::new(),
        };
        c.grid.insert((0, 0), vec![0, 1]);
        assert!((c.height(30., 0., 80.) - 19.75).abs() < 0.01);
        assert!(c.tunnel_cell(30., 0., 16.));
    }
}
