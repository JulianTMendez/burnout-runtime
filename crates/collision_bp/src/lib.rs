//! Burnout world collision: polygon-soup lists (bundle type 0x43, `WORLDCOL.BIN`)
//! and a ray-queryable world built from them. Evidence: research/formats/collision.md.
//!
//! PolygonSoupList (LIKELY, decoded from retail data and checked geometrically):
//! ```text
//! 0x00 f32[3] world AABB min (+pad)   0x10 f32[3] AABB max (+pad)
//! 0x20 u32 offset of soup-offset table (0x30)   0x24 u32 offset of AABB groups (unused here)
//! 0x28 u32 soup count   0x2c u32 total size
//! table[count] of u32: offset of each PolygonSoup
//! soup: i32 ox,oy,oz   f32 scale (0.015)   u32 polygon offset   u32 vertex offset
//!       u32 w6 (undecoded)   u32 vertex count
//!   vertices at vertex offset: 3 x u16 (x,y,z); world = (o + q) * scale... i.e. o*scale + q*scale
//!   polygons at polygon offset, 12 bytes each: u32 props | u8 idx[4] | u8 tail[4]
//!     idx[3] == 0xFF marks a triangle; a zero props word ends the list.
//! ```

use std::collections::HashMap;

#[derive(Debug, thiserror::Error)]
pub enum CollisionError {
    #[error("collision block truncated at {at:#x} (need {need} bytes, have {have})")]
    Truncated { at: usize, need: usize, have: usize },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Poly {
    /// Vertex indices into the soup; `v[3] == None` for triangles.
    pub v: [u8; 3],
    pub v3: Option<u8>,
    /// First 4 record bytes (surface / flag bits; meaning UNKNOWN).
    pub props: u32,
    /// Last 4 record bytes (UNKNOWN, possibly per-edge data).
    pub tail: [u8; 4],
}

#[derive(Debug, Clone)]
pub struct Soup {
    /// World-space vertices.
    pub vertices: Vec<[f32; 3]>,
    pub polys: Vec<Poly>,
    pub min: [f32; 3],
    pub max: [f32; 3],
}

#[derive(Debug, Clone)]
pub struct SoupList {
    pub min: [f32; 3],
    pub max: [f32; 3],
    pub soups: Vec<Soup>,
}

impl SoupList {
    /// Turns the list 180° about Y (x, z negated). Determinant +1, so polygon
    /// winding is kept; only the xz bounds swap ends.
    pub fn rotate_y180(&mut self) {
        let flip = |min: &mut [f32; 3], max: &mut [f32; 3]| {
            for k in [0, 2] {
                (min[k], max[k]) = (-max[k], -min[k]);
            }
        };
        flip(&mut self.min, &mut self.max);
        for s in &mut self.soups {
            for v in &mut s.vertices {
                v[0] = -v[0];
                v[2] = -v[2];
            }
            flip(&mut s.min, &mut s.max);
        }
    }
}

fn u32_at(d: &[u8], at: usize) -> Result<u32, CollisionError> {
    d.get(at..at + 4)
        .map(|b| u32::from_le_bytes(b.try_into().unwrap()))
        .ok_or(CollisionError::Truncated { at, need: 4, have: d.len() })
}

fn f32_at(d: &[u8], at: usize) -> Result<f32, CollisionError> {
    u32_at(d, at).map(f32::from_bits)
}

pub fn parse_soup_list(d: &[u8]) -> Result<SoupList, CollisionError> {
    let min = [f32_at(d, 0)?, f32_at(d, 4)?, f32_at(d, 8)?];
    let max = [f32_at(d, 0x10)?, f32_at(d, 0x14)?, f32_at(d, 0x18)?];
    let table = u32_at(d, 0x20)? as usize;
    let count = u32_at(d, 0x28)? as usize;
    let mut offs = Vec::with_capacity(count.min(4096));
    for i in 0..count {
        offs.push(u32_at(d, table + i * 4)? as usize);
    }
    let mut soups = Vec::with_capacity(count);
    for (i, &o) in offs.iter().enumerate() {
        // Polygons of a soup end at the next soup (offsets are ascending) or the block end.
        let end = offs.get(i + 1).copied().unwrap_or(d.len()).min(d.len());
        let (ox, oy, oz) = (u32_at(d, o)? as i32, u32_at(d, o + 4)? as i32, u32_at(d, o + 8)? as i32);
        let scale = f32_at(d, o + 12)?;
        let poly_off = u32_at(d, o + 16)? as usize;
        let vert_off = u32_at(d, o + 20)? as usize;
        let nv = u32_at(d, o + 28)? as usize;
        if !scale.is_finite() || nv > 256 {
            soups.push(Soup { vertices: vec![], polys: vec![], min: [0.0; 3], max: [0.0; 3] });
            continue;
        }
        let base = [ox as f32 * scale, oy as f32 * scale, oz as f32 * scale];
        let mut vertices = Vec::with_capacity(nv);
        for v in 0..nv {
            let at = vert_off + v * 6;
            let b = d.get(at..at + 6).ok_or(CollisionError::Truncated { at, need: 6, have: d.len() })?;
            let q = |k: usize| u16::from_le_bytes([b[k * 2], b[k * 2 + 1]]) as f32;
            vertices.push([base[0] + q(0) * scale, base[1] + q(1) * scale, base[2] + q(2) * scale]);
        }
        let mut polys = Vec::new();
        let mut p = poly_off;
        while p + 12 <= end {
            let props = u32_at(d, p)?;
            if props == 0 {
                break;
            }
            let idx = &d[p + 4..p + 8];
            let tri = idx[3] == 0xFF;
            let limit = nv as u8;
            let valid = idx[..3].iter().all(|&i| i < limit) && (tri || idx[3] < limit);
            if !valid {
                break;
            }
            polys.push(Poly {
                v: [idx[0], idx[1], idx[2]],
                v3: (!tri).then_some(idx[3]),
                props,
                tail: d[p + 8..p + 12].try_into().unwrap(),
            });
            p += 12;
        }
        let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
        for v in &vertices {
            for k in 0..3 {
                lo[k] = lo[k].min(v[k]);
                hi[k] = hi[k].max(v[k]);
            }
        }
        soups.push(Soup { vertices, polys, min: lo, max: hi });
    }
    Ok(SoupList { min, max, soups })
}

// ---------------------------------------------------------------- queries

#[derive(Debug, Clone, Copy)]
pub struct Hit {
    /// Distance along the (normalised) ray.
    pub t: f32,
    pub point: [f32; 3],
    /// Unit normal, facing against the ray.
    pub normal: [f32; 3],
    pub props: u32,
    pub tail: [u8; 4],
}

/// A sphere touching world geometry.
#[derive(Debug, Clone, Copy)]
pub struct SphereContact {
    /// Closest point on the triangle.
    pub point: [f32; 3],
    /// Unit normal facing the sphere centre.
    pub normal: [f32; 3],
    /// How far the sphere is inside the surface (radius - distance).
    pub depth: f32,
    pub props: u32,
    /// The triangle's corners.
    pub tri: [[f32; 3]; 3],
}

/// Closest point to `p` on triangle `abc`.
fn closest_on_triangle(p: [f32; 3], a: [f32; 3], b: [f32; 3], c: [f32; 3]) -> [f32; 3] {
    let (ab, ac, ap) = (sub(b, a), sub(c, a), sub(p, a));
    let (d1, d2) = (dot(ab, ap), dot(ac, ap));
    if d1 <= 0.0 && d2 <= 0.0 {
        return a;
    }
    let bp = sub(p, b);
    let (d3, d4) = (dot(ab, bp), dot(ac, bp));
    if d3 >= 0.0 && d4 <= d3 {
        return b;
    }
    let vc = d1 * d4 - d3 * d2;
    let at = |t: f32, o: [f32; 3], d: [f32; 3]| [o[0] + d[0] * t, o[1] + d[1] * t, o[2] + d[2] * t];
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        return at(d1 / (d1 - d3), a, ab);
    }
    let cp = sub(p, c);
    let (d5, d6) = (dot(ab, cp), dot(ac, cp));
    if d6 >= 0.0 && d5 <= d6 {
        return c;
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        return at(d2 / (d2 - d6), a, ac);
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        return at((d4 - d3) / ((d4 - d3) + (d5 - d6)), b, sub(c, b));
    }
    let denom = 1.0 / (va + vb + vc);
    let (v, w) = (vb * denom, vc * denom);
    [a[0] + ab[0] * v + ac[0] * w, a[1] + ab[1] * v + ac[1] * w, a[2] + ab[2] * v + ac[2] * w]
}

/// Broad-phase cell size. Every sensor query gathers, sorts and dedups all soups registered
/// in the cells it touches, so cells must stay small next to dense generated districts.
const CELL: f32 = 32.0;

#[derive(Default)]
pub struct CollisionWorld {
    soups: Vec<Soup>,
    grid: HashMap<(i32, i32), Vec<u32>>,
}

fn sub(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn cross(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// Moller-Trumbore, double-sided. Returns t.
fn ray_tri(o: [f32; 3], d: [f32; 3], a: [f32; 3], b: [f32; 3], c: [f32; 3]) -> Option<f32> {
    // Evaluate barycentric coordinates in double precision. Large authored-city
    // coordinates exposed false misses at shared triangle edges with f32 products.
    let sub = |a: [f32;3], b: [f32;3]| [a[0] as f64-b[0] as f64,a[1] as f64-b[1] as f64,a[2] as f64-b[2] as f64];
    let cross = |a: [f64;3], b: [f64;3]| [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
    let dot = |a: [f64;3], b: [f64;3]| a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
    let d=d.map(f64::from);
    let e1 = sub(b, a);
    let e2 = sub(c, a);
    let p = cross(d, e2);
    let det = dot(e1, p);
    if det.abs() < 1e-9 {
        return None;
    }
    let inv = 1.0 / det;
    let normal=cross(e1,e2);
    let area=dot(normal,normal).sqrt();
    // Clipped road/apron boundaries can differ by one f32 coordinate ULP.
    // Bound edge acceptance in world metres instead of a scale-dependent barycentric epsilon.
    let edge_tolerance=0.002;
    let tolerance_u=edge_tolerance*dot(e2,e2).sqrt()/area;
    let tolerance_v=edge_tolerance*dot(e1,e1).sqrt()/area;
    let bc=sub(c,b);
    let tolerance_w=edge_tolerance*dot(bc,bc).sqrt()/area;
    let s = sub(o, a);
    let u = dot(s, p) * inv;
    if u < -tolerance_u {
        return None;
    }
    let q = cross(s, e1);
    let v = dot(d, q) * inv;
    if v < -tolerance_v || u + v > 1.0+tolerance_w {
        return None;
    }
    let t = dot(e2, q) * inv;
    (t >= 0.0).then_some(t as f32)
}

impl CollisionWorld {
    pub fn add_list(&mut self, list: SoupList) {
        for s in list.soups {
            if s.polys.is_empty() {
                continue;
            }
            let id = self.soups.len() as u32;
            let (c0, c1) = (
                ((s.min[0] / CELL).floor() as i32, (s.min[2] / CELL).floor() as i32),
                ((s.max[0] / CELL).floor() as i32, (s.max[2] / CELL).floor() as i32),
            );
            for cx in c0.0..=c1.0 {
                for cz in c0.1..=c1.1 {
                    self.grid.entry((cx, cz)).or_default().push(id);
                }
            }
            self.soups.push(s);
        }
    }

    pub fn soup_count(&self) -> usize {
        self.soups.len()
    }

    pub fn triangle_count(&self) -> usize {
        self.soups.iter().map(|s| s.polys.iter().map(|p| if p.v3.is_some() { 2 } else { 1 }).sum::<usize>()).sum()
    }

    /// All soups touching the given xz box (deduplicated), with their ids.
    pub fn soups_in(&self, min: [f32; 2], max: [f32; 2]) -> Vec<(u32, &Soup)> {
        let mut ids: Vec<u32> = Vec::new();
        for cx in (min[0] / CELL).floor() as i32..=(max[0] / CELL).floor() as i32 {
            for cz in (min[1] / CELL).floor() as i32..=(max[1] / CELL).floor() as i32 {
                if let Some(v) = self.grid.get(&(cx, cz)) {
                    ids.extend(v);
                }
            }
        }
        ids.sort_unstable();
        ids.dedup();
        ids.into_iter().map(|i| (i, &self.soups[i as usize])).collect()
    }

    /// Nearest hit along a ray (`dir` need not be normalised), up to `max_dist` metres.
    pub fn raycast(&self, origin: [f32; 3], dir: [f32; 3], max_dist: f32) -> Option<Hit> {
        let len = dot(dir, dir).sqrt();
        if len < 1e-9 {
            return None;
        }
        let d = [dir[0] / len, dir[1] / len, dir[2] / len];
        let end = [origin[0] + d[0] * max_dist, origin[2] + d[2] * max_dist];
        // Candidate soups: every cell under the segment's xz bounding box (exact for the short
        // wheel and probe rays); long diagonal rays sample a corridor along the segment instead.
        let mut ids: Vec<u32> = Vec::new();
        let (x0, x1) = (origin[0].min(end[0]), origin[0].max(end[0]));
        let (z0, z1) = (origin[2].min(end[1]), origin[2].max(end[1]));
        let (c0, c1) = (((x0 / CELL).floor() as i32, (z0 / CELL).floor() as i32), ((x1 / CELL).floor() as i32, (z1 / CELL).floor() as i32));
        if ((c1.0 - c0.0 + 1) as i64) * ((c1.1 - c0.1 + 1) as i64) <= 16 {
            for cx in c0.0..=c1.0 {
                for cz in c0.1..=c1.1 {
                    if let Some(v) = self.grid.get(&(cx, cz)) {
                        ids.extend(v);
                    }
                }
            }
        } else {
            let steps = ((max_dist / (CELL * 0.25)).ceil() as usize).max(1) + 1;
            for i in 0..=steps {
                let f = i as f32 / steps as f32;
                let x = origin[0] + (end[0] - origin[0]) * f;
                let z = origin[2] + (end[1] - origin[2]) * f;
                for (dx, dz) in [(0.0, 0.0), (0.5, 0.0), (-0.5, 0.0), (0.0, 0.5), (0.0, -0.5)] {
                    if let Some(v) = self.grid.get(&(((x + dx * CELL) / CELL).floor() as i32, ((z + dz * CELL) / CELL).floor() as i32)) {
                        ids.extend(v);
                    }
                }
            }
        }
        ids.sort_unstable();
        ids.dedup();
        let mut best: Option<Hit> = None;
        for id in ids {
            let s = &self.soups[id as usize];
            // slab test against the soup AABB
            let (mut t0, mut t1) = (0.0f32, max_dist);
            let mut miss = false;
            for k in 0..3 {
                if d[k].abs() < 1e-9 {
                    if origin[k] < s.min[k] - 0.05 || origin[k] > s.max[k] + 0.05 {
                        miss = true;
                        break;
                    }
                } else {
                    let (a, b) = ((s.min[k] - 0.05 - origin[k]) / d[k], (s.max[k] + 0.05 - origin[k]) / d[k]);
                    t0 = t0.max(a.min(b));
                    t1 = t1.min(a.max(b));
                }
            }
            if miss || t0 > t1 {
                continue;
            }
            for p in &s.polys {
                let a = s.vertices[p.v[0] as usize];
                let b = s.vertices[p.v[1] as usize];
                let c = s.vertices[p.v[2] as usize];
                let mut tris = [Some((a, b, c)), None];
                if let Some(i3) = p.v3 {
                    // quads are stored in strip order (0,1,2,3): the diagonal is 1-2
                    tris[1] = Some((b, s.vertices[i3 as usize], c));
                }
                for (a, b, c) in tris.into_iter().flatten() {
                    if let Some(t) = ray_tri(origin, d, a, b, c) {
                        if t <= max_dist && best.as_ref().is_none_or(|h| t < h.t) {
                            let mut n = cross(sub(b, a), sub(c, a));
                            let l = dot(n, n).sqrt().max(1e-12);
                            n = [n[0] / l, n[1] / l, n[2] / l];
                            if dot(n, d) > 0.0 {
                                n = [-n[0], -n[1], -n[2]];
                            }
                            best = Some(Hit {
                                t,
                                point: [origin[0] + d[0] * t, origin[1] + d[1] * t, origin[2] + d[2] * t],
                                normal: n,
                                props: p.props,
                                tail: p.tail,
                            });
                        }
                    }
                }
            }
        }
        best
    }

    /// Every triangle the sphere penetrates, deepest first (at most `max` of them).
    pub fn sphere_contacts(&self, centre: [f32; 3], radius: f32, max: usize) -> Vec<SphereContact> {
        let mut out: Vec<SphereContact> = Vec::new();
        self.for_each_triangle_near(centre, radius, |a, b, c, props| {
            out.extend(sphere_triangle_contact(centre, radius, a, b, c, props));
        });
        out.sort_by(|a, b| b.depth.total_cmp(&a.depth));
        out.truncate(max);
        out
    }

    /// The triangles `sphere_contacts(centre, radius, ..)` tests, in the order it tests them (soup id, then polygon).
    fn for_each_triangle_near(&self, centre: [f32; 3], radius: f32, mut f: impl FnMut([f32; 3], [f32; 3], [f32; 3], u32)) {
        for (_, s) in self.soups_in([centre[0] - radius, centre[2] - radius], [centre[0] + radius, centre[2] + radius]) {
            if (0..3).any(|k| centre[k] + radius < s.min[k] || centre[k] - radius > s.max[k]) {
                continue;
            }
            for p in &s.polys {
                let a = s.vertices[p.v[0] as usize];
                let b = s.vertices[p.v[1] as usize];
                let c = s.vertices[p.v[2] as usize];
                f(a, b, c, p.props);
                if let Some(i3) = p.v3 {
                    f(b, s.vertices[i3 as usize], c, p.props);
                }
            }
        }
    }

    /// Gathers the triangles within `radius` of `centre` once, so that many small sphere queries inside that ball (a
    /// loose panel's 26 probe points, swept and corrected many times a tick) need not scan whole soups each time.
    /// `NearTriangles::sphere_contacts` returns exactly what `sphere_contacts` would for any sphere it `covers`.
    pub fn near(&self, centre: [f32; 3], radius: f32) -> NearTriangles {
        let mut tris = Vec::new();
        self.for_each_triangle_near(centre, radius, |a, b, c, props| {
            let q = closest_on_triangle(centre, a, b, c);
            let d = sub(centre, q);
            // a millimetre of margin so float rounding at the rim cannot leave out a triangle a covered sphere touches
            if dot(d, d).sqrt() < radius + 1e-3 {
                tris.push(([a, b, c], props));
            }
        });
        NearTriangles { centre, radius, tris }
    }

    /// Height of the highest surface at or below `from_y` at (x, z), searching `max_drop` down.
    pub fn height_at(&self, x: f32, z: f32, from_y: f32, max_drop: f32) -> Option<Hit> {
        self.raycast([x, from_y, z], [0.0, -1.0, 0.0], max_drop)
    }
}

/// One triangle against a sphere, as `CollisionWorld::sphere_contacts` tests it: a contact when the triangle is closer
/// than `radius`, its normal turned to face the centre (degenerate triangles give none).
fn sphere_triangle_contact(centre: [f32; 3], radius: f32, a: [f32; 3], b: [f32; 3], c: [f32; 3], props: u32) -> Option<SphereContact> {
    let q = closest_on_triangle(centre, a, b, c);
    let d = sub(centre, q);
    let dist = dot(d, d).sqrt();
    if dist >= radius {
        return None;
    }
    let mut n = cross(sub(b, a), sub(c, a));
    let l = dot(n, n).sqrt();
    if l < 1e-12 {
        return None;
    }
    n = [n[0] / l, n[1] / l, n[2] / l];
    if dot(n, d) < 0.0 || (dist < 1e-6 && dot(n, sub(centre, a)) < 0.0) {
        n = [-n[0], -n[1], -n[2]];
    }
    Some(SphereContact { point: q, normal: n, depth: radius - dist, props, tri: [a, b, c] })
}

/// The triangles within a ball (`CollisionWorld::near`). A triangle a smaller sphere inside the ball touches is closer to
/// the ball's centre than its radius, so it is in the set; the set keeps `sphere_contacts`' order, so ties come out the same.
pub struct NearTriangles {
    centre: [f32; 3],
    radius: f32,
    tris: Vec<([[f32; 3]; 3], u32)>,
}

impl NearTriangles {
    /// The sphere lies inside the gathered ball, so `sphere_contacts` answers it exactly.
    pub fn covers(&self, centre: [f32; 3], radius: f32) -> bool {
        let d = sub(centre, self.centre);
        dot(d, d).sqrt() + radius <= self.radius
    }

    pub fn sphere_contacts(&self, centre: [f32; 3], radius: f32, max: usize) -> Vec<SphereContact> {
        let mut out: Vec<SphereContact> =
            self.tris.iter().filter_map(|&([a, b, c], props)| sphere_triangle_contact(centre, radius, a, b, c, props)).collect();
        out.sort_by(|a, b| b.depth.total_cmp(&a.depth));
        out.truncate(max);
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn shared_triangle_edges_remain_hittable_at_city_coordinates() {
        let a=[12324.344,12.,9563.936];
        let b=[12332.192,12.,9568.183];
        let c=[12320.147,12.,9571.776];
        let d=[12327.995,12.,9576.023];
        for i in 0..101 { let t=i as f32/100.; let p=[b[0]+(c[0]-b[0])*t,13.,b[2]+(c[2]-b[2])*t];
            assert!(ray_tri(p,[0.,-1.,0.],a,b,c).is_some() || ray_tri(p,[0.,-1.,0.],b,d,c).is_some());
        }
        assert!(ray_tri([12300.,13.,9500.],[0.,-1.,0.],a,b,c).is_none());
    }

    /// Build a one-soup list: a 10 x 10 m horizontal quad at y=5 and a triangle above it.
    fn synthetic() -> Vec<u8> {
        let scale = 0.015f32;
        let mut d = vec![0u8; 0x30 + 4];
        let put = |d: &mut Vec<u8>, at: usize, v: u32| d[at..at + 4].copy_from_slice(&v.to_le_bytes());
        for (i, v) in [-1.0f32, 0.0, -1.0].iter().enumerate() {
            put(&mut d, i * 4, v.to_bits());
        }
        for (i, v) in [11.0f32, 20.0, 11.0].iter().enumerate() {
            put(&mut d, 0x10 + i * 4, v.to_bits());
        }
        put(&mut d, 0x20, 0x30);
        put(&mut d, 0x28, 1);
        put(&mut d, 0x30, 0x34); // soup at 0x34
        // soup header (32 bytes): offsets 0, scale, poly off, vert off, w6, nv
        let soup = d.len();
        d.resize(soup + 32, 0);
        put(&mut d, soup + 12, scale.to_bits());
        let vert_off = d.len();
        let q = |m: f32| (m / scale).round() as u16;
        let verts = [(0.0, 5.0, 0.0), (10.0, 5.0, 0.0), (10.0, 5.0, 10.0), (0.0, 5.0, 10.0), (0.0, 15.0, 0.0), (5.0, 15.0, 0.0), (0.0, 15.0, 5.0)];
        for (x, y, z) in verts {
            for c in [q(x), q(y), q(z)] {
                d.extend_from_slice(&c.to_le_bytes());
            }
        }
        while d.len() % 4 != 0 {
            d.push(0);
        }
        let poly_off = d.len();
        d.extend_from_slice(&0x8570u32.to_le_bytes());
        d.extend_from_slice(&[0, 1, 3, 2, 9, 9, 9, 9]); // quad, strip order (0,1,2,3 = corners 0,1,3,2 of the loop)
        d.extend_from_slice(&0x8571u32.to_le_bytes());
        d.extend_from_slice(&[4, 5, 6, 0xFF, 7, 7, 7, 7]); // triangle
        d.extend_from_slice(&[0; 12]);
        put(&mut d, soup + 16, poly_off as u32);
        put(&mut d, soup + 20, vert_off as u32);
        put(&mut d, soup + 28, verts.len() as u32);
        d
    }

    #[test]
    fn parses_quads_and_triangles() {
        let l = parse_soup_list(&synthetic()).unwrap();
        assert_eq!(l.soups.len(), 1);
        let s = &l.soups[0];
        assert_eq!(s.vertices.len(), 7);
        assert_eq!(s.polys.len(), 2);
        assert_eq!(s.polys[0].v3, Some(2));
        assert_eq!(s.polys[1].v3, None);
        assert!((s.vertices[2][0] - 10.0).abs() < 0.02);
    }

    #[test]
    fn raycast_finds_height_and_normal() {
        let mut w = CollisionWorld::default();
        w.add_list(parse_soup_list(&synthetic()).unwrap());
        assert_eq!(w.triangle_count(), 3);
        let h = w.height_at(3.0, 4.0, 100.0, 200.0).unwrap();
        // the triangle at y=15 covers (0..5, 0..5) only partly: (3,4) has x+z > 5 so it misses it
        assert!((h.point[1] - 5.0).abs() < 0.02, "{:?}", h.point);
        assert!(h.normal[1] > 0.99);
        let h2 = w.height_at(1.0, 1.0, 100.0, 200.0).unwrap();
        assert!((h2.point[1] - 15.0).abs() < 0.02);
        assert!(w.height_at(50.0, 50.0, 100.0, 200.0).is_none());
        // ray shorter than the distance to the floor misses
        assert!(w.height_at(3.0, 4.0, 10.0, 2.0).is_none());
    }

    #[test]
    fn near_triangles_answer_covered_spheres_exactly_as_the_world() {
        let mut w = CollisionWorld::default();
        w.add_list(parse_soup_list(&synthetic()).unwrap());
        let near = w.near([2.0, 10.0, 2.0], 12.0);
        let mut compared = 0;
        for i in 0..400 {
            let t = i as f32 * 0.37;
            let p = [2.0 + 5.0 * t.sin(), 10.0 + 6.0 * (t * 1.3).cos(), 2.0 + 5.0 * (t * 0.7).sin()];
            let r = 0.05 + (i % 7) as f32 * 0.8;
            if !near.covers(p, r) {
                continue;
            }
            compared += 1;
            let key = |c: &SphereContact| (c.point, c.normal, c.depth, c.props);
            let a: Vec<_> = w.sphere_contacts(p, r, 3).iter().map(key).collect();
            let b: Vec<_> = near.sphere_contacts(p, r, 3).iter().map(key).collect();
            assert_eq!(a, b, "at {p:?} r {r}");
        }
        assert!(compared > 100);
        assert!(!near.covers([30.0, 10.0, 2.0], 0.1));
    }

    #[test]
    fn rotated_list_hits_at_negated_xz() {
        let mut l = parse_soup_list(&synthetic()).unwrap();
        l.rotate_y180();
        assert!(l.soups[0].min[0] <= l.soups[0].max[0] && l.soups[0].min[2] <= l.soups[0].max[2]);
        let mut w = CollisionWorld::default();
        w.add_list(l);
        let h = w.height_at(-1.0, -1.0, 100.0, 200.0).unwrap();
        assert!((h.point[1] - 15.0).abs() < 0.02, "{:?}", h.point);
        assert!((w.height_at(-3.0, -4.0, 100.0, 200.0).unwrap().point[1] - 5.0).abs() < 0.02);
        assert!(w.height_at(1.0, 1.0, 100.0, 200.0).is_none());
    }
}
