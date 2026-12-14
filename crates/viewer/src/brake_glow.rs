//! Glowing brake discs: a presentation extra with no retail counterpart (the game never heats its brakes). Each disc
//! stores heat from braking, the handbrake and drifting, and cools off over a few seconds, so a car that braked hard
//! before a crash still shows red-hot discs in the crash replay. The glow is an additive shell over the whole of the
//! wheel model's authored brake mesh (the disc face and the hat standing out of its centre), pushed a few millimetres
//! outwards, so the rim's spokes still cover it.
use glam::{Mat4, Vec3};
use renderer::scene::{MeshData, MeshMaterial, TextureData, Vertex};

/// Key of the generated glow texture.
pub const TEXTURE_KEY: u64 = (1 << 43) | 0xb7a4e;
/// The wheel models' brake atlas (slot 0 of the disc-and-hat mesh in wheel state 1).
const BRAKE_ATLAS: u64 = 0x930d081e;
/// Segments of the stand-in disc used when a wheel has no brake mesh.
const SEGMENTS: u32 = 24;
/// How far (wheel-model units) the glow sits outside the brake's surface, towards the rim face and away from the axle.
const LIFT: f32 = 0.004;
/// Heat gained per second by a disc under full brake at `REF_SPEED` (heat 1 is as hot as a disc gets).
const BRAKE_GAIN: f32 = 0.55;
/// Heat gained per second by a rear disc with the handbrake on, and by every disc in a drift, at `REF_SPEED`.
const HANDBRAKE_GAIN: f32 = 0.45;
const DRIFT_GAIN: f32 = 0.3;
const REF_SPEED: f32 = 35.0;
/// Seconds for heat to fall to 1/e while the car stands still; airflow cools it faster at speed.
const COOL_TIME: f32 = 6.0;
/// Below this heat nothing shows; at 1 the disc is at its brightest.
const GLOW_START: f32 = 0.3;

/// The brake's surface in the wheel model's space (the rim face is towards +x on every wheel; left wheels are drawn
/// turned about Y): the glow's points, each with its distance from the axle as a fraction of the disc's radius (the
/// texture's v), and its triangles in both windings.
#[derive(Clone, Debug)]
pub struct Shape {
    points: Vec<(Vec3, f32)>,
    indices: Vec<u32>,
}

impl Default for Shape {
    /// A flat disc the size of the default car's (WHE_6220650, state 1), for a wheel without a brake mesh.
    fn default() -> Self {
        let (x, r) = (-0.0995 + LIFT, 0.31);
        let mut points = vec![(Vec3::new(x, 0.0, 0.0), 0.0)];
        for s in 0..SEGMENTS {
            let (sin, cos) = (s as f32 / SEGMENTS as f32 * std::f32::consts::TAU).sin_cos();
            points.push((Vec3::new(x, r * cos, r * sin), 1.0));
        }
        let indices = (0..SEGMENTS)
            .flat_map(|s| [0, 1 + s, 1 + (s + 1) % SEGMENTS])
            .collect();
        Self::two_sided(points, indices)
    }
}

impl Shape {
    /// The glow over a loaded wheel model's brake mesh (the mesh whose slot 0 is the brake atlas).
    pub fn from_meshes<'a>(meshes: impl IntoIterator<Item = &'a MeshData>) -> Option<Self> {
        let mesh = meshes
            .into_iter()
            .find(|m| m.slots[0] == Some(BRAKE_ATLAS))?;
        let radius = mesh
            .vertices
            .iter()
            .map(|v| v.pos[1].hypot(v.pos[2]))
            .fold(0.0, f32::max);
        if radius < 0.05 || mesh.indices.is_empty() {
            return None;
        }
        let points = mesh
            .vertices
            .iter()
            .map(|v| {
                let p = Vec3::from(v.pos);
                let out = Vec3::new(0.0, p.y, p.z).normalize_or_zero();
                (p + Vec3::X * LIFT + out * LIFT, p.y.hypot(p.z) / radius)
            })
            .collect();
        Some(Self::two_sided(points, mesh.indices.clone()))
    }

    fn two_sided(points: Vec<(Vec3, f32)>, mut indices: Vec<u32>) -> Self {
        let back: Vec<u32> = indices
            .chunks_exact(3)
            .flat_map(|t| [t[0], t[2], t[1]])
            .collect();
        indices.extend(back);
        Self { points, indices }
    }
}

#[derive(Default)]
pub struct BrakeGlow {
    /// Heat of each disc (0 cold .. 1 white-hot), wheels in the car's order (front left, front right, rear left, rear right).
    pub heat: [f32; 4],
    /// The glow's surface, from the wheel model once it is loaded.
    pub shape: Option<Shape>,
    pub mesh: Option<usize>,
}

impl BrakeGlow {
    /// One fixed step. `brake` is the service brake (0..1), `rubbing` each disc's speed through its pads (wheel spin
    /// times radius, m/s), `speed` the car's speed (m/s).
    pub fn update(
        &mut self,
        dt: f32,
        brake: f32,
        handbrake: bool,
        drifting: bool,
        rubbing: [f32; 4],
        speed: f32,
        front: [bool; 4],
    ) {
        let cool = dt / COOL_TIME * (1.0 + speed / REF_SPEED);
        for i in 0..4 {
            // the front discs take most of the braking
            let share = if front[i] { 1.0 } else { 0.6 };
            let mut gain = BRAKE_GAIN * brake * share * rubbing[i].abs() / REF_SPEED;
            if handbrake && !front[i] {
                gain += HANDBRAKE_GAIN * speed / REF_SPEED;
            }
            if drifting {
                gain += DRIFT_GAIN * share * speed / REF_SPEED;
            }
            let h = &mut self.heat[i];
            *h = (*h + gain * dt - *h * cool).clamp(0.0, 1.0);
        }
    }

    pub fn glowing(&self) -> bool {
        self.heat.iter().any(|&h| h > GLOW_START)
    }

    /// The dull-red to orange to yellow ramp of hot iron, with its brightness.
    fn colour(heat: f32) -> [u8; 4] {
        let t = ((heat - GLOW_START) / (1.0 - GLOW_START)).clamp(0.0, 1.0);
        let ramp = |a: f32, b: f32, x: f32| a + (b - a) * x;
        let (r, g, b) = if t < 0.6 {
            let x = t / 0.6;
            (ramp(0.55, 1.0, x), ramp(0.03, 0.28, x), ramp(0.0, 0.03, x))
        } else {
            let x = (t - 0.6) / 0.4;
            (1.0, ramp(0.28, 0.6, x), ramp(0.03, 0.2, x))
        };
        let a = t.sqrt();
        [
            (r * 255.0) as u8,
            (g * 255.0) as u8,
            (b * 255.0) as u8,
            (a * 255.0) as u8,
        ]
    }

    /// The four wheels' glows in one mesh (made after `shape` is set).
    pub fn mesh_data(&self) -> MeshData {
        let shape = self.shape.clone().unwrap_or_default();
        let n = shape.points.len() as u32;
        let indices = (0..4)
            .flat_map(|w| shape.indices.iter().map(move |&i| i + w * n))
            .collect();
        MeshData {
            vertices: vec![blank(); shape.points.len() * 4],
            indices,
            slots: [Some(TEXTURE_KEY), None, None, None],
            cutout: false,
            blend: true,
            detail: false,
            tint: false,
            material: MeshMaterial {
                additive: true,
                fx: true,
                receives_shadow: false,
                ..Default::default()
            },
            technique: None,
            material_values: Vec::new(),
            gpu_damage: false,
            tech_textures: [None; renderer::scene::TECH_TEXTURES],
        }
    }

    /// The four glows at the wheels' model-to-world matrices (`None`: a wheel that is gone draws nothing).
    pub fn vertices(&self, wheels: [Option<Mat4>; 4]) -> Vec<Vertex> {
        let shape = self.shape.clone().unwrap_or_default();
        let mut out = Vec::with_capacity(shape.points.len() * 4);
        for (i, m) in wheels.iter().enumerate() {
            let colour = Self::colour(self.heat[i]);
            for &(p, v) in &shape.points {
                let (pos, col) = match m {
                    Some(m) if colour[3] > 0 => (m.transform_point3(p), colour),
                    _ => (Vec3::ZERO, [0; 4]),
                };
                out.push(Vertex {
                    pos: pos.to_array(),
                    color: col,
                    uv: [0.5, v.clamp(0.0, 1.0)],
                    ..blank()
                });
            }
        }
        out
    }

    /// The glow's brightness from the axle (v 0) to the disc's edge (v 1): even over the brake, softer at the rim.
    pub fn texture() -> TextureData {
        let (w, h) = (4u32, 64u32);
        let mut rgba = Vec::with_capacity((w * h * 4) as usize);
        for y in 0..h {
            let v = (y as f32 + 0.5) / h as f32;
            let a = 1.0 - ((v - 0.9) / 0.1).clamp(0.0, 1.0) * 0.6;
            for _ in 0..w {
                rgba.extend([255, 255, 255, (a * 255.0) as u8]);
            }
        }
        TextureData {
            width: w,
            height: h,
            rgba,
        }
    }
}

fn blank() -> Vertex {
    Vertex {
        pos: [0.0; 3],
        nrm: [0.0, 1.0, 0.0],
        uv: [0.0; 2],
        color: [0; 4],
        uv1: [0.0; 2],
        tan: [1.0, 0.0, 0.0],
        bone: [0; 4],
        bone_w: [0; 4],
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hard_braking_heats_the_front_discs_and_they_cool_again() {
        let mut g = BrakeGlow::default();
        let front = [true, true, false, false];
        for _ in 0..120 {
            g.update(1.0 / 60.0, 1.0, false, false, [35.0; 4], 35.0, front);
        }
        assert!(
            g.heat[0] > GLOW_START && g.heat[0] > g.heat[2],
            "{:?}",
            g.heat
        );
        for _ in 0..60 * 20 {
            g.update(1.0 / 60.0, 0.0, false, false, [0.0; 4], 0.0, front);
        }
        assert!(!g.glowing(), "{:?}", g.heat);
    }

    #[test]
    fn a_handbrake_drift_heats_the_rear_discs() {
        let mut g = BrakeGlow::default();
        for _ in 0..120 {
            g.update(
                1.0 / 60.0,
                0.0,
                true,
                true,
                [0.0, 0.0, 0.0, 0.0],
                30.0,
                [true, true, false, false],
            );
        }
        assert!(
            g.heat[2] > GLOW_START && g.heat[2] > g.heat[0],
            "{:?}",
            g.heat
        );
    }

    #[test]
    fn the_stand_in_disc_covers_the_whole_face_from_both_sides() {
        let s = Shape::default();
        assert_eq!(s.points[0].1, 0.0);
        assert_eq!(s.indices.len(), SEGMENTS as usize * 6);
    }
}
