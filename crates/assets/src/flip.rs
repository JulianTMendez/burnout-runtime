//! `--flip-map`: the retail world turned 180° about Y (x, z negated).
//! Determinant +1, so winding, normals and tangents stay valid. Applied once
//! at load by every loader that reads retail world-space data; off by default,
//! so the unflipped path is unchanged. Lives here because every data crate
//! depends on `assets` (re-exported as `bp_world::flip`).

use std::sync::atomic::{AtomicBool, Ordering};

static FLIPPED: AtomicBool = AtomicBool::new(false);

/// Set before any world data is loaded.
pub fn set(on: bool) {
    FLIPPED.store(on, Ordering::Relaxed);
}

pub fn enabled() -> bool {
    FLIPPED.load(Ordering::Relaxed)
}

/// World point (no-op when disabled).
pub fn point(p: [f32; 3]) -> [f32; 3] {
    if enabled() { [-p[0], p[1], -p[2]] } else { p }
}

pub fn xz(x: f32, z: f32) -> (f32, f32) {
    if enabled() { (-x, -z) } else { (x, z) }
}

/// Column-major object-to-world matrix: left-multiplied by diag(-1, 1, -1).
pub fn matrix(m: &mut [f32; 16]) {
    if enabled() {
        for c in 0..4 {
            m[c * 4] = -m[c * 4];
            m[c * 4 + 2] = -m[c * 4 + 2];
        }
    }
}

/// Heading about +Y (radians).
pub fn yaw(a: f32) -> f32 {
    if enabled() { a + std::f32::consts::PI } else { a }
}

pub fn vec3(v: glam::Vec3) -> glam::Vec3 {
    if enabled() { glam::Vec3::new(-v.x, v.y, -v.z) } else { v }
}

pub fn mat4(m: glam::Mat4) -> glam::Mat4 {
    if enabled() { glam::Mat4::from_diagonal(glam::Vec4::new(-1.0, 1.0, -1.0, 1.0)) * m } else { m }
}

pub fn quat(q: glam::Quat) -> glam::Quat {
    if enabled() { glam::Quat::from_rotation_y(std::f32::consts::PI) * q } else { q }
}


pub fn vec2_xz(v: glam::Vec2) -> glam::Vec2 {
    if enabled() { -v } else { v }
}
