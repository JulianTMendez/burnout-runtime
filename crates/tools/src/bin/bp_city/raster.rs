//! Square-cell rasters over the xz plane (game axes: x east, z south, y up).

use glam::{Vec2, Vec3};

#[derive(Clone)]
pub struct Raster<T> {
    pub x0: f32,
    pub z0: f32,
    pub cell: f32,
    pub w: usize,
    pub h: usize,
    pub v: Vec<T>,
}

impl<T: Copy> Raster<T> {
    pub fn new(x0: f32, z0: f32, x1: f32, z1: f32, cell: f32, fill: T) -> Self {
        let w = ((x1 - x0) / cell).ceil().max(1.0) as usize;
        let h = ((z1 - z0) / cell).ceil().max(1.0) as usize;
        Raster { x0, z0, cell, w, h, v: vec![fill; w * h] }
    }
    pub fn like<U: Copy>(o: &Raster<U>, fill: T) -> Self {
        Raster { x0: o.x0, z0: o.z0, cell: o.cell, w: o.w, h: o.h, v: vec![fill; o.w * o.h] }
    }
    pub fn ij(&self, x: f32, z: f32) -> Option<(usize, usize)> {
        let (i, j) = (((x - self.x0) / self.cell).floor(), ((z - self.z0) / self.cell).floor());
        (i >= 0.0 && j >= 0.0 && (i as usize) < self.w && (j as usize) < self.h).then(|| (i as usize, j as usize))
    }
    pub fn at(&self, x: f32, z: f32) -> Option<T> {
        self.ij(x, z).map(|(i, j)| self.v[j * self.w + i])
    }
    pub fn get(&self, i: usize, j: usize) -> T {
        self.v[j * self.w + i]
    }
    pub fn set(&mut self, i: usize, j: usize, t: T) {
        self.v[j * self.w + i] = t;
    }
    pub fn centre(&self, i: usize, j: usize) -> Vec2 {
        self.geom().centre(i, j)
    }
    pub fn geom(&self) -> Geo {
        Geo { x0: self.x0, z0: self.z0, cell: self.cell, w: self.w, h: self.h }
    }
    pub fn convex_cells(&self, poly: &[Vec2], f: impl FnMut(usize, usize)) {
        self.geom().convex_cells(poly, f)
    }
    pub fn tri_cells(&self, t: [Vec3; 3], f: impl FnMut(usize, usize)) {
        self.geom().tri_cells(t, f)
    }
}

/// The cell layout of a raster without its data, so cell walks can write into the raster.
#[derive(Clone, Copy)]
pub struct Geo {
    pub x0: f32,
    pub z0: f32,
    pub cell: f32,
    pub w: usize,
    pub h: usize,
}

impl Geo {
    pub fn ij(&self, x: f32, z: f32) -> Option<(usize, usize)> {
        let (i, j) = (((x - self.x0) / self.cell).floor(), ((z - self.z0) / self.cell).floor());
        (i >= 0.0 && j >= 0.0 && (i as usize) < self.w && (j as usize) < self.h).then(|| (i as usize, j as usize))
    }
    pub fn centre(&self, i: usize, j: usize) -> Vec2 {
        Vec2::new(self.x0 + (i as f32 + 0.5) * self.cell, self.z0 + (j as f32 + 0.5) * self.cell)
    }
    /// Cells whose centre lies inside the convex polygon (any winding).
    pub fn convex_cells(&self, poly: &[Vec2], mut f: impl FnMut(usize, usize)) {
        let (mut lo, mut hi) = (Vec2::splat(f32::MAX), Vec2::splat(f32::MIN));
        for p in poly {
            lo = lo.min(*p);
            hi = hi.max(*p);
        }
        let Some((i0, j0)) = self.ij(lo.x.max(self.x0), lo.y.max(self.z0)) else { return };
        let i1 = (((hi.x - self.x0) / self.cell).floor() as isize).min(self.w as isize - 1);
        let j1 = (((hi.y - self.z0) / self.cell).floor() as isize).min(self.h as isize - 1);
        if i1 < 0 || j1 < 0 {
            return;
        }
        for j in j0..=j1 as usize {
            for i in i0..=i1 as usize {
                if inside_convex(poly, self.centre(i, j)) {
                    f(i, j);
                }
            }
        }
    }
    /// Cells touched by a triangle: centre inside, or (for slivers smaller than a cell) the cell of each corner.
    pub fn tri_cells(&self, t: [Vec3; 3], mut f: impl FnMut(usize, usize)) {
        let p = [t[0].truncate_y(), t[1].truncate_y(), t[2].truncate_y()];
        let mut any = false;
        self.convex_cells(&p, |i, j| {
            any = true;
            f(i, j)
        });
        if !any {
            for q in p {
                if let Some((i, j)) = self.ij(q.x, q.y) {
                    f(i, j);
                }
            }
        }
    }
}

pub trait Xz {
    fn truncate_y(self) -> Vec2;
}
impl Xz for Vec3 {
    fn truncate_y(self) -> Vec2 {
        Vec2::new(self.x, self.z)
    }
}

pub fn inside_convex(poly: &[Vec2], p: Vec2) -> bool {
    let mut sign = 0.0f32;
    for k in 0..poly.len() {
        let (a, b) = (poly[k], poly[(k + 1) % poly.len()]);
        let s = (b - a).perp_dot(p - a);
        if s != 0.0 {
            if sign != 0.0 && s.signum() != sign {
                return false;
            }
            sign = s.signum();
        }
    }
    true
}

/// Euclidean-ish (chamfer 3-4) distance in metres from every cell to the nearest `true` cell.
pub fn distance(mask: &Raster<bool>) -> Raster<f32> {
    let mut d = Raster::like(mask, f32::MAX);
    let (a, b) = (mask.cell, mask.cell * std::f32::consts::SQRT_2);
    for k in 0..mask.v.len() {
        if mask.v[k] {
            d.v[k] = 0.0;
        }
    }
    let (w, h) = (mask.w, mask.h);
    for j in 0..h {
        for i in 0..w {
            let mut m = d.get(i, j);
            if i > 0 {
                m = m.min(d.get(i - 1, j) + a);
            }
            if j > 0 {
                m = m.min(d.get(i, j - 1) + a);
                if i > 0 {
                    m = m.min(d.get(i - 1, j - 1) + b);
                }
                if i + 1 < w {
                    m = m.min(d.get(i + 1, j - 1) + b);
                }
            }
            d.set(i, j, m);
        }
    }
    for j in (0..h).rev() {
        for i in (0..w).rev() {
            let mut m = d.get(i, j);
            if i + 1 < w {
                m = m.min(d.get(i + 1, j) + a);
            }
            if j + 1 < h {
                m = m.min(d.get(i, j + 1) + a);
                if i + 1 < w {
                    m = m.min(d.get(i + 1, j + 1) + b);
                }
                if i > 0 {
                    m = m.min(d.get(i - 1, j + 1) + b);
                }
            }
            d.set(i, j, m);
        }
    }
    d
}

/// Writes an RGB PNG.
pub fn write_png(path: &std::path::Path, w: usize, h: usize, rgb: &[u8]) -> anyhow::Result<()> {
    let f = std::io::BufWriter::new(std::fs::File::create(path)?);
    let mut enc = png::Encoder::new(f, w as u32, h as u32);
    enc.set_color(png::ColorType::Rgb);
    enc.set_depth(png::BitDepth::Eight);
    enc.write_header()?.write_image_data(rgb)?;
    Ok(())
}
