//! The native simple particles: impact smoke, crash impact dust and the skid smokes. Camera-facing quads whose path, colour
//! and size are evaluated from the spawn record at draw time.
//!
//! Decomp-derived (not clean-room): `BrnSimpleParticleArray` (SpawnParticle, the bank sizes) and
//! `CB4ParticleBank::Render` / `ShadedRotatingRenderMethod::BuildQuad` (BrnSimpleParticleArray_CB4ParticleBank_Render.cpp).

use crate::params::{SimpleParams, SIMPLE_ARRAYS};
use crate::sim::Rng;
use glam::Vec3;

/// Records per array (`gBrnParticleBankSize`, regular banks).
const BANK_SIZE: [usize; SIMPLE_ARRAYS] = [0, 208, 400, 512, 256, 256, 256, 256, 512, 256, 256, 256, 256];
/// The four particles of a pass live different lengths: the lane's lifetime is the array's times this.
const LANE_LIFETIME: [f32; 4] = [1.0, 0.8, 0.9, 0.7];
/// Below this alpha a quad is not drawn (4/255).
const ALPHA_CULL: f32 = 0.015_686_275;
/// The quad's half-diagonal scale (sqrt 2).
const SQRT_TWO: f32 = std::f32::consts::SQRT_2;

/// One spawn record.
#[derive(Clone, Copy, Debug)]
struct Particle {
    pos: Vec3,
    vel: Vec3,
    time: f32,
    size_scale: f32,
    /// Radians per second.
    rot_vel: f32,
    alpha: f32,
}

/// One array: its tuning and a ring of records (the newest overwrites the oldest).
#[derive(Clone, Debug)]
pub struct SimpleArray {
    pub params: SimpleParams,
    ring: Vec<Option<Particle>>,
    next: usize,
}

/// The camera as the quads need it.
#[derive(Clone, Copy, Debug)]
pub struct QuadCamera {
    pub eye: Vec3,
    pub right: Vec3,
    pub up: Vec3,
    pub forward: Vec3,
    /// 1 / tan(half fov), horizontal and vertical.
    pub cot_h: f32,
    pub cot_v: f32,
    pub near: f32,
    pub far: f32,
}

/// One drawn puff: four corners (world space) with texture coordinates and vertex colours.
#[derive(Clone, Copy, Debug)]
pub struct Quad {
    pub corners: [Vec3; 4],
    pub uv: [[f32; 2]; 4],
    pub colours: [[u8; 4]; 4],
}

/// The quads of one array, with the blend it wants.
#[derive(Clone, Debug)]
pub struct Batch {
    pub array: usize,
    pub additive: bool,
    pub quads: Vec<Quad>,
}

#[derive(Clone, Debug)]
pub struct SimpleSystem {
    pub arrays: Vec<SimpleArray>,
    /// Blend mode of each array (1 additive), as authored.
    blend: Vec<u32>,
}

impl Default for SimpleSystem {
    fn default() -> Self {
        Self::new(vec![SimpleParams::default(); SIMPLE_ARRAYS])
    }
}

impl SimpleSystem {
    pub fn new(params: Vec<SimpleParams>) -> Self {
        let arrays = params.into_iter().enumerate().map(|(i, p)| SimpleArray { params: p, ring: vec![None; BANK_SIZE.get(i).copied().unwrap_or(0)], next: 0 }).collect();
        Self { arrays, blend: vec![0; SIMPLE_ARRAYS] }
    }

    /// `SpawnSimple`: one puff of `array` at `pos` moving at `vel`, spawned at `time`.
    pub fn spawn(&mut self, array: usize, pos: Vec3, vel: Vec3, size_scale: f32, time: f32, alpha: f32, rng: &mut Rng) {
        let Some(a) = self.arrays.get_mut(array) else { return };
        if a.ring.is_empty() {
            return;
        }
        let rev = a.params.rotation_speed[0] + (a.params.rotation_speed[1] - a.params.rotation_speed[0]) * rng.float();
        a.put(Particle { pos, vel, time, size_scale, rot_vel: rev * std::f32::consts::TAU, alpha });
    }

    /// `SpawnWheelSmoke`: as `spawn`, with the layer's angular velocity scale and the turn direction.
    pub fn spawn_wheel_smoke(&mut self, array: usize, pos: Vec3, vel: Vec3, size_scale: f32, time: f32, angular_scale: f32, reverse: bool, rng: &mut Rng) {
        let Some(a) = self.arrays.get_mut(array) else { return };
        if a.ring.is_empty() {
            return;
        }
        let rev = (a.params.rotation_speed[0] + (a.params.rotation_speed[1] - a.params.rotation_speed[0]) * rng.float()) * angular_scale;
        let rev = if reverse { -rev } else { rev };
        a.put(Particle { pos, vel, time, size_scale, rot_vel: rev * std::f32::consts::TAU, alpha: 1.0 });
    }

    pub fn live(&self, now: f32) -> usize {
        self.arrays.iter().map(|a| a.ring.iter().flatten().filter(|p| now - p.time < a.params.life_time).count()).sum()
    }

    /// Every drawable puff of every array this frame.
    pub fn batches(&self, now: f32, white_level: f32, cam: &QuadCamera) -> Vec<Batch> {
        let mut out = Vec::new();
        for (i, a) in self.arrays.iter().enumerate() {
            let quads = a.quads(now, white_level, cam);
            if !quads.is_empty() {
                out.push(Batch { array: i, additive: self.blend.get(i).copied().unwrap_or(0) == 1, quads });
            }
        }
        out
    }
}

impl SimpleArray {
    /// How many records are still alive at `now`.
    pub fn live_count(&self, now: f32) -> usize {
        self.ring.iter().flatten().filter(|p| now - p.time < self.params.life_time).count()
    }

    fn put(&mut self, p: Particle) {
        let at = self.next;
        self.ring[at] = Some(p);
        // the console walks its ring downward
        self.next = if at == 0 { self.ring.len() - 1 } else { at - 1 };
    }

    fn quads(&self, now: f32, white: f32, cam: &QuadCamera) -> Vec<Quad> {
        let p = &self.params;
        let tiles = p.tiles[0].max(1) * p.tiles[1].max(1);
        if tiles > 16 {
            return Vec::new();
        }
        let (tw, th) = (p.tiles[0].max(1), p.tiles[1].max(1));
        let extent = 1.0 / tw as f32;
        let near_fade = p.near_fade * cam.cot_h;
        let far_fade = p.far_fade * cam.cot_h;
        let near_plane = cam.near.max(p.near_clip * cam.cot_h);
        let far_plane = (p.far_clip * cam.cot_h).min(cam.far);
        let max_screen = p.max_screen_size / 1280.0;
        let screen_scale = cam.cot_h * 0.25;
        let light_min = p.lighting[0].min(1.0);
        let light_max = p.lighting[1].min(1.0);
        let half_range = (light_max - light_min) * 0.5;
        let middle = light_min + half_range;
        let (drag_i, drag_t, drag_d) = if p.use_drag { (p.drag_initial, p.drag_terminal, p.drag_duration) } else { (0.0, 1.0, 0.0) };
        let slope = if p.use_drag { (drag_t - drag_i) / (drag_d * 2.0) } else { 0.0 };
        let area = drag_t * drag_d;
        let mut out = Vec::new();
        for (slot, particle) in self.ring.iter().enumerate() {
            let Some(q) = particle else { continue };
            let life = LANE_LIFETIME[slot & 3] * p.life_time;
            let age = now - q.time;
            if !(age > 0.0) || age >= life {
                continue;
            }
            let (lo, hi) = (age.min(drag_d), age.max(drag_d));
            let distance = lo * drag_i + hi * drag_t + lo * lo * slope - area;
            let pos = q.pos + q.vel * distance + Vec3::new(0.0, p.gravity * age * age, 0.0);

            // the three-key ramp
            let mid_life = life * p.mid_time;
            let before = age < mid_life;
            let origin = if before { 0.0 } else { life };
            let span = mid_life - origin;
            let fraction = if span != 0.0 { (age - origin) / span } else { 0.0 };
            let base = if before { p.colours[0] } else { p.colours[2] };
            let mid = p.colours[1];
            let colour: [f32; 4] = std::array::from_fn(|k| (mid[k] - base[k]) * fraction + base[k]);
            let base_size = if before { p.start_size } else { p.end_size };
            let size = (fraction * (p.mid_size - base_size) + base_size) * q.size_scale;

            let to = pos - cam.eye;
            let depth = to.dot(cam.forward);
            if depth <= 0.0 {
                continue;
            }
            let ndc_half = (size / depth * screen_scale).min(max_screen);
            let world_half = ndc_half * depth / cam.cot_h;
            let fade = ((depth - near_plane) / near_fade).min((far_plane - depth) / far_fade).min(1.0);
            let alpha = q.alpha * colour[3] * fade;
            if !(alpha > ALPHA_CULL) {
                continue;
            }
            // off screen: the quad lies wholly beyond an edge
            let (sx, sy) = (to.dot(cam.right) * cam.cot_h / depth, to.dot(cam.up) * cam.cot_v / depth);
            let edge = (sx.abs() - ndc_half).max(sy.abs() - ndc_half * cam.cot_v / cam.cot_h);
            if edge >= 1.0 {
                continue;
            }

            let theta = q.rot_vel * age;
            let (s, c) = theta.sin_cos();
            let offsets = [(c, s), (s, -c), (-c, -s), (-s, c)];
            let corners = offsets.map(|(x, y)| pos + cam.right * (x * SQRT_TWO * world_half) + cam.up * (y * SQRT_TWO * world_half));
            // top to bottom lighting by the rotation
            let shade = [middle + half_range * s, middle - half_range * c, middle - half_range * s, middle + half_range * c];
            let colours = shade.map(|sh| {
                [
                    ((colour[0] * white * sh).clamp(0.0, 1.0) * 255.0) as u8,
                    ((colour[1] * white * sh).clamp(0.0, 1.0) * 255.0) as u8,
                    ((colour[2] * white * sh).clamp(0.0, 1.0) * 255.0) as u8,
                    (alpha.clamp(0.0, 1.0) * 255.0) as u8,
                ]
            });
            let tile = (slot as u32) % tiles;
            let (tu, tv) = ((tile % tw) as f32 / tw as f32, (tile / tw) as f32 / th as f32);
            let uv = [[tu, tv], [tu + extent, tv], [tu + extent, tv + extent], [tu, tv + extent]];
            out.push(Quad { corners, uv, colours });
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn camera() -> QuadCamera {
        QuadCamera { eye: Vec3::ZERO, right: Vec3::X, up: Vec3::Y, forward: Vec3::Z, cot_h: 1.2, cot_v: 2.1, near: 0.3, far: 1000.0 }
    }

    #[test]
    fn a_puff_is_drawn_while_it_lives_and_not_before_or_after() {
        let mut rng = Rng::new(3);
        let mut s = SimpleSystem::new(vec![SimpleParams::default(); SIMPLE_ARRAYS]);
        s.spawn(1, Vec3::new(0.0, 0.0, 10.0), Vec3::ZERO, 1.0, 1.0, 1.0, &mut rng);
        let cam = camera();
        assert!(s.batches(0.9, 1.0, &cam).is_empty(), "not born yet");
        // by the mid key the puff has faded up to alpha 0.5
        let alive = s.batches(1.0 + 0.4 * 0.05 * 4.0 + 0.2, 1.0, &cam);
        assert_eq!(alive.len(), 1, "alive");
        assert_eq!(alive[0].quads.len(), 1);
        assert!(s.batches(1.0 + 4.1, 1.0, &cam).is_empty(), "dead");
    }

    #[test]
    fn a_puff_behind_the_camera_is_not_drawn() {
        let mut rng = Rng::new(3);
        let mut s = SimpleSystem::new(vec![SimpleParams::default(); SIMPLE_ARRAYS]);
        s.spawn(1, Vec3::new(0.0, 0.0, -10.0), Vec3::ZERO, 1.0, 1.0, 1.0, &mut rng);
        assert!(s.batches(1.5, 1.0, &camera()).is_empty());
    }

    #[test]
    fn the_ring_overwrites_the_oldest_record() {
        let mut rng = Rng::new(3);
        let mut s = SimpleSystem::new(vec![SimpleParams::default(); SIMPLE_ARRAYS]);
        for k in 0..1000 {
            s.spawn(1, Vec3::new(0.0, 0.0, 10.0), Vec3::ZERO, 1.0, k as f32 * 1e-4, 1.0, &mut rng);
        }
        assert!(s.live(0.2) <= BANK_SIZE[1]);
    }
}
