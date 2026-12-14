//! The retail sky dome and its clouds.
//!
//! The game draws the sky as a dome mesh around the camera (`BrnSkyDomeManager::CreateGeometry`) with two small
//! programs: the vertex program computes the analytic sky colour, the fog-like haze and the cloud texture
//! coordinates per vertex, and the pixel program samples a density map and a four-quadrant lighting map to
//! add one layer of clouds. Those two programs are ported as they are: their assembly (`sky/skydome.*.asm`,
//! disassembled from the retail bytecode the decomp carries in `SkyDomeProgramsPC.cpp`) goes through
//! `bp_shader` like every other technique, and this module supplies the geometry, the constants and the scroll.
//!
//! Two domes exist: a dense one (22 rings of 45) for the frame and a coarse one (5 rings of 10) for the faces
//! of the reflection cube map.

use crate::scene::Vertex;

/// The dome's vertex and pixel programs (fxc listings).
pub const DOME_VS: &str = include_str!("sky/skydome.vs.asm");
pub const DOME_PS: &str = include_str!("sky/skydome.ps.asm");

/// Distance from the camera the dome is drawn at (`KF_SKY_SCALE`; the programs scale the unit dome by it).
pub const DOME_SCALE: f32 = 9500.0;
/// Rings and sectors of the dome drawn into the frame and into a reflection face (`BrnSkyDomeManager::Prepare`).
pub const MAIN_DOME: (usize, usize) = (22, 45);
pub const CUBE_DOME: (usize, usize) = (5, 10);
/// Cloud layer scale (metres per texture repeat) to texture coordinates: 1 / 8000.
pub const CLOUD_SCALE_TO_UV: f32 = 0.000_125;
/// `mfCloudDelta`: scroll speed multiplier.
pub const CLOUD_DELTA: f32 = 15.0;
/// `mfCloudDistanceCurve`: how quickly the clouds fade towards the horizon (1 .. 10).
pub const CLOUD_DISTANCE_CURVE: f32 = 1.0;
/// The two cloud textures live in the global texture dictionary under the (reflected CRC-32) ids of their
/// game-database paths: the density map (sampled at `.g`) and the four-quadrant lighting map.
pub const CLOUD_DENSITY_ID: u64 = 0x4b8c_7b76;
pub const CLOUD_LIGHTING_ID: u64 = 0x373a_d518;

/// The sphere the unit dome's rays are cast against: radius 100 km, centre 99 km below the camera, so the
/// distance a ray travels to it is 1 km straight up and 14 km towards the horizon.
const SKY_CENTRE_Y: f32 = -99000.0;
const SKY_RADIUS: f32 = 100_000.0;

/// `RaySphereDistance`: where a unit ray from the origin leaves the sky sphere (the origin is inside it).
pub fn ray_sphere_distance(dir: [f32; 3]) -> f32 {
    let centre = [0.0, SKY_CENTRE_Y, 0.0];
    let centre_dot_dir = centre[2] * dir[2] + (dir[0] * centre[0] + centre[1] * dir[1]);
    let centre_dist_sqr = centre[2] * centre[2] + (centre[0] * centre[0] + centre[1] * centre[1]);
    let radius_sqr = SKY_RADIUS * SKY_RADIUS;
    let m_sqr = centre_dist_sqr - centre_dot_dir * centre_dot_dir;
    let q = (radius_sqr - m_sqr).max(0.0).sqrt();
    if centre_dist_sqr <= radius_sqr {
        q + centre_dot_dir
    } else {
        centre_dot_dir - q
    }
}

pub fn horizon_distance() -> f32 {
    ray_sphere_distance([1.0, 0.0, 0.0])
}

pub fn zenith_distance() -> f32 {
    ray_sphere_distance([0.0, 1.0, 0.0])
}

/// One dome mesh: vertices as the dome's vertex format has them (the unit direction, the ray-sphere distance and
/// the direction's length in the xz plane) and the indices of the triangle strip that stitches them.
pub struct Dome {
    pub vertices: Vec<[f32; 5]>,
    pub indices: Vec<u16>,
}

/// `CreateGeometry`: `slices` rings of `sectors` vertices, the elevation of ring `k` being `(k / slices)^2 * pi / 2`
/// (so the rings crowd towards the horizon), every other ring offset by half a sector, and one apex vertex.
pub fn dome(slices: usize, sectors: usize) -> Dome {
    let sector_angle = std::f32::consts::TAU / sectors as f32;
    let mut vertices = Vec::with_capacity(slices * sectors + 1);
    let mut param = 0.0f32;
    let mut accum = 0.0f32;
    let step = 1.0 / slices as f32;
    for slice in 0..slices {
        let elevation = param * param * std::f32::consts::FRAC_PI_2;
        let (sin, cos) = (elevation.sin(), elevation.cos());
        // even rings start at the horizon axis; odd ones half a sector on
        let first = if slice % 2 == 1 {
            sector_angle * 0.5
        } else {
            0.0
        };
        for k in 0..sectors {
            let yaw = first + k as f32 * sector_angle;
            // (cos, sin, 0) turned about y by `yaw`
            let n = [cos * yaw.cos(), sin, -cos * yaw.sin()];
            vertices.push([
                n[0],
                n[1],
                n[2],
                ray_sphere_distance(n),
                (n[0] * n[0] + n[2] * n[2]).sqrt(),
            ]);
        }
        accum += step;
        param = accum;
    }
    vertices.push([0.0, 1.0, 0.0, ray_sphere_distance([0.0, 1.0, 0.0]), 0.0]);

    let mut indices: Vec<u16> = Vec::new();
    let mut row = 0usize;
    for slice in 0..slices.saturating_sub(1) {
        let next_row = row + sectors;
        let (mut lower, mut upper) = (row, next_row);
        if slice != 0 {
            indices.push(if slice % 2 == 1 { next_row } else { row } as u16);
        }
        for _ in 0..sectors {
            if slice % 2 == 1 {
                indices.extend([upper as u16, lower as u16]);
            } else {
                indices.extend([lower as u16, upper as u16]);
            }
            lower += 1;
            upper += 1;
        }
        let degenerate = if slice % 2 == 1 {
            indices.push(next_row as u16);
            row
        } else {
            indices.push(row as u16);
            next_row
        };
        indices.extend([degenerate as u16, degenerate as u16]);
        row = next_row;
    }
    // the cap: a fan from the apex around the last ring
    let apex = (slices * sectors) as u16;
    let last_row = row;
    indices.extend([last_row as u16, last_row as u16]);
    let mut running = last_row;
    for _ in 1..sectors {
        running += 1;
        indices.extend([apex, running as u16]);
    }
    indices.extend([apex, last_row as u16, last_row as u16]);
    Dome { vertices, indices }
}

impl Dome {
    /// The dome in the renderer's vertex format: the position slot carries the direction, the first texture
    /// coordinate the distance and the second the xz length (what the dome program's `v0` and `v1` read).
    pub fn mesh_vertices(&self) -> Vec<Vertex> {
        self.vertices
            .iter()
            .map(|v| Vertex {
                pos: [v[0], v[1], v[2]],
                nrm: [0.0; 3],
                uv: [v[3], v[4]],
                color: [255; 4],
                uv1: [0.0; 2],
                tan: [0.0; 3],
                bone: [0; 4],
                bone_w: [0; 4],
            })
            .collect()
    }
}

/// The accumulated scroll of the first cloud layer (`EnvironmentManager::Update`): each frame it moves
/// `(cos a, sin a) * speed * mfCloudDelta * dt` along the keyframe's wind direction.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CloudScroll {
    pub offset: [f32; 2],
}

impl CloudScroll {
    pub fn advance(&mut self, clouds: &crate::lighting::Clouds, dt: f32) {
        let angle = clouds.direction_angle.to_radians();
        let step = clouds.speed[0] * CLOUD_DELTA * dt;
        self.offset[0] += angle.cos() * step;
        self.offset[1] += angle.sin() * step;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn distances_to_the_sky_sphere() {
        assert!(
            (zenith_distance() - 1000.0).abs() < 0.1,
            "{}",
            zenith_distance()
        );
        assert!(
            (horizon_distance() - 14_106.7).abs() < 1.0,
            "{}",
            horizon_distance()
        );
    }

    #[test]
    fn both_domes_have_the_console_sizes() {
        for (slices, sectors) in [MAIN_DOME, CUBE_DOME] {
            let d = dome(slices, sectors);
            assert_eq!(d.vertices.len(), slices * sectors + 1);
            assert_eq!(
                d.indices.len(),
                (2 * sectors + 3) * (slices - 1) + 2 * sectors + slices + 1
            );
            assert!(d.indices.iter().all(|&i| (i as usize) < d.vertices.len()));
        }
        assert_eq!(dome(22, 45).indices.len(), 2066);
    }

    #[test]
    fn dome_vertices_are_unit_directions_above_the_horizon() {
        let d = dome(22, 45);
        for v in &d.vertices {
            let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
            assert!((len - 1.0).abs() < 1e-4, "{v:?}");
            assert!(v[1] >= 0.0);
            assert!(
                v[3] >= zenith_distance() - 1.0 && v[3] <= horizon_distance() + 1.0,
                "{v:?}"
            );
        }
        // first ring on the horizon, apex straight up
        assert!(d.vertices[0][1].abs() < 1e-6);
        assert_eq!(d.vertices.last().unwrap()[..3], [0.0, 1.0, 0.0]);
    }

    /// The strip's triangles (ignoring the degenerate stitches) cover every ring-to-ring quad of the dome once.
    #[test]
    fn the_strip_covers_the_dome() {
        let (slices, sectors) = (5, 10);
        let d = dome(slices, sectors);
        let tris: Vec<[u16; 3]> = d
            .indices
            .windows(3)
            .map(|w| [w[0], w[1], w[2]])
            .filter(|t| t[0] != t[1] && t[1] != t[2] && t[0] != t[2])
            .collect();
        // (slices - 1) bands of 2 * sectors triangles, plus `sectors` cap triangles
        assert_eq!(tris.len(), (slices - 1) * 2 * sectors + sectors);
        let mut used = vec![false; d.vertices.len()];
        for t in &tris {
            for &i in t {
                used[i as usize] = true;
            }
        }
        assert!(
            used.iter().all(|&u| u),
            "every vertex is part of a triangle"
        );
    }

    #[test]
    fn clouds_drift_along_the_wind() {
        let mut c = crate::lighting::Clouds::default();
        c.speed = [2.0, 0.0];
        c.direction_angle = 90.0;
        let mut s = CloudScroll::default();
        s.advance(&c, 0.5);
        assert!(s.offset[0].abs() < 1e-4);
        assert!((s.offset[1] - 15.0).abs() < 1e-3, "{:?}", s.offset);
    }
}
