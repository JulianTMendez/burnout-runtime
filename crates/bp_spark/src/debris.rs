//! Crash debris: the pieces a wreck throws and sheds. Spawned in bursts and along the crash trail, flung under gravity with
//! damping, bounced off the world a few times, spun by how far they travel, and drawn as one of 32 shard shapes.
//!
//! Decomp-derived (not clean-room): `BrnDebrisArray::SpawnDebris`, `UpdateDebrisBucket` (BrnDebrisArrayLite.cpp),
//! `BrnDebrisRenderer::RenderDebrisArray` and the debris array presets (`_gaDebrisArrayParams`).

use crate::sim::Rng;
use glam::{Mat3, Vec3};

pub const DEBRIS_ARRAYS: usize = 5;
pub const COLOURED: usize = 0;
pub const SHINY: usize = 1;
pub const DARK: usize = 2;
pub const HIGH_DETAIL: usize = 3;
pub const GLASS: usize = 4;
/// Shard shapes per debris mesh.
pub const SHARDS: usize = 32;

/// `_gaDebrisArrayParams`.
#[derive(Clone, Copy, Debug)]
pub struct ArrayPreset {
    /// Which mesh collection: 0 lowres_debris, 1 highres_debris_02, 2 Glass_debris.
    pub mesh: usize,
    pub capacity: usize,
    pub diffuse_factor: f32,
    pub ambient_factor: f32,
    pub colour: [f32; 4],
    pub bounciness: Vec3,
    pub fade_in_time: f32,
    pub drag_resistance: f32,
}

const BOUNCINESS: Vec3 = Vec3::new(0.7, 0.6, 0.7);

pub const PRESETS: [ArrayPreset; DEBRIS_ARRAYS] = [
    ArrayPreset { mesh: 0, capacity: 400, diffuse_factor: 1.0, ambient_factor: 0.2, colour: [1.0; 4], bounciness: BOUNCINESS, fade_in_time: 0.1, drag_resistance: 0.8 },
    ArrayPreset { mesh: 0, capacity: 300, diffuse_factor: 0.7, ambient_factor: 0.3, colour: [1.0; 4], bounciness: Vec3::new(0.63, 0.54, 0.63), fade_in_time: 0.1, drag_resistance: 0.8 },
    ArrayPreset { mesh: 0, capacity: 400, diffuse_factor: 0.5, ambient_factor: 0.2, colour: [0.5, 0.5, 0.5, 1.0], bounciness: Vec3::new(0.56, 0.48, 0.56), fade_in_time: 0.1, drag_resistance: 0.8 },
    ArrayPreset { mesh: 1, capacity: 100, diffuse_factor: 1.0, ambient_factor: 0.2, colour: [1.0; 4], bounciness: Vec3::new(0.35, 0.3, 0.35), fade_in_time: 0.1, drag_resistance: 0.8 },
    ArrayPreset { mesh: 2, capacity: 400, diffuse_factor: 1.0, ambient_factor: 0.6, colour: [1.0; 4], bounciness: Vec3::new(0.56, 0.48, 0.56), fade_in_time: 0.001, drag_resistance: 0.8 },
];

/// How long a piece lives, by slot (`KAF_DEBRIS_LIFETIME`).
const LIFETIME: [f32; 4] = [7.0, 9.000_001, 7.999_999, 10.0];
const GRAVITY: f32 = -9.8;
const CONTACT_FRACTION: f32 = 0.95;
const FADE_OUT_RATE: f32 = 1.25;

#[derive(Clone, Copy, Debug)]
struct Piece {
    pos: Vec3,
    vel: Vec3,
    axis: Vec3,
    /// Rotation in turns.
    angle: f32,
    rot_vel: f32,
    scale: f32,
    colour: [f32; 4],
    bounces: u8,
    birth: f32,
    shard: u8,
}

/// One array of pieces.
#[derive(Clone, Debug)]
pub struct DebrisArray {
    pub preset: ArrayPreset,
    pieces: Vec<Piece>,
    next: usize,
    spawned: u32,
}

/// A piece ready to draw: its transform (columns x, y, z, w; the axes already scaled), diffuse colour and alpha, and which
/// shard shape it uses.
#[derive(Clone, Copy, Debug)]
pub struct Draw {
    pub axes: Mat3,
    pub pos: Vec3,
    pub colour: [f32; 4],
    pub shard: usize,
}

impl DebrisArray {
    fn new(preset: ArrayPreset) -> Self {
        Self { preset, pieces: Vec::new(), next: 0, spawned: 0 }
    }

    /// `SpawnDebris`.
    #[allow(clippy::too_many_arguments)]
    pub fn spawn(&mut self, pos: Vec3, vel: Vec3, axis: Vec3, colour: [f32; 4], rot_vel: f32, size: f32, birth: f32) {
        let seed = (rot_vel + 2.468) * (size + 1.357);
        let sq = seed * seed;
        let bounces = ((sq - sq.floor()) * 3.0 + 2.5).floor() as u8;
        let f = self.preset.diffuse_factor;
        let piece = Piece {
            pos,
            vel,
            axis,
            angle: rot_vel,
            rot_vel,
            scale: size,
            colour: [colour[0] * f, colour[1] * f, colour[2] * f, colour[3]],
            bounces,
            birth,
            shard: (self.spawned % SHARDS as u32) as u8,
        };
        self.spawned = self.spawned.wrapping_add(1);
        if self.pieces.len() < self.preset.capacity {
            self.pieces.push(piece);
        } else {
            self.pieces[self.next] = piece;
            self.next = (self.next + 1) % self.preset.capacity;
        }
    }

    pub fn live(&self, now: f32) -> usize {
        self.pieces.iter().filter(|p| now - p.birth < LIFETIME[p.shard as usize & 3]).count()
    }

    /// `UpdateDebrisBucket`: gravity and damping, spin by distance, and a bounce off whatever the segment hits.
    /// `collide(from, to)` returns the hit fraction along the segment and the surface normal.
    pub fn update(&mut self, dt: f32, now: f32, collide: &mut dyn FnMut(Vec3, Vec3) -> Option<(f32, Vec3)>, rng: &mut Rng) {
        let damping = 1.0 - self.preset.drag_resistance * dt;
        let bounciness = self.preset.bounciness;
        for p in &mut self.pieces {
            let age = now - p.birth;
            if !(age > 0.0) || age > LIFETIME[p.shard as usize & 3] || p.bounces == 0 {
                continue;
            }
            let from = p.pos;
            let vel = (p.vel + Vec3::new(0.0, GRAVITY * dt, 0.0)) * damping;
            let to = from + vel * dt;
            p.angle += p.rot_vel * (to - from).length();
            p.pos = to;
            p.vel = vel;
            if let Some((fraction, n)) = collide(from, to) {
                p.pos = from + (to - from) * (fraction * CONTACT_FRACTION);
                let into = n.dot(p.vel);
                p.vel -= n * (2.0 * into);
                let k = rng.float() * 0.4 + 0.6;
                p.vel = Vec3::new(p.vel.x * bounciness.x, p.vel.y * bounciness.y, p.vel.z * bounciness.z) * k;
                let (dz, dx) = (rng.float(), rng.float());
                let up = p.vel.y;
                p.vel.x += (dx - 0.5) * up;
                p.vel.z += (dz - 0.5) * up;
                p.bounces -= 1;
            }
        }
    }

    /// `RenderDebrisArray`: the live pieces' transforms. `full_lifetime` is false on the reduced frame rate path.
    pub fn draws(&self, now: f32, full_lifetime: bool) -> Vec<Draw> {
        let mut out = Vec::new();
        for p in &self.pieces {
            let mut life = LIFETIME[p.shard as usize & 3];
            if !full_lifetime {
                life *= 0.2;
            }
            let age = now - p.birth;
            if !(age >= 0.0) || age >= life {
                continue;
            }
            let fade_in = (age / self.preset.fade_in_time).min(1.0);
            let fade_out = ((life - age) * FADE_OUT_RATE).min(1.0);
            let scale = p.scale * fade_in;
            let (sin, cos) = (p.angle * std::f32::consts::TAU).sin_cos();
            let a = p.axis;
            let k = 1.0 - cos;
            // Rodrigues rotation, scaled
            let x = Vec3::new(a.x * a.x * k + cos, a.y * a.x * k + a.z * sin, a.z * a.x * k - a.y * sin) * scale;
            let y = Vec3::new(a.x * a.y * k - a.z * sin, a.y * a.y * k + cos, a.z * a.y * k + a.x * sin) * scale;
            let z = Vec3::new(a.x * a.z * k + a.y * sin, a.y * a.z * k - a.x * sin, a.z * a.z * k + cos) * scale;
            out.push(Draw { axes: Mat3::from_cols(x, y, z), pos: p.pos, colour: [p.colour[0], p.colour[1], p.colour[2], p.colour[3] * fade_out], shard: p.shard as usize });
        }
        out
    }
}

#[derive(Clone, Debug)]
pub struct DebrisSystem {
    pub arrays: [DebrisArray; DEBRIS_ARRAYS],
}

impl Default for DebrisSystem {
    fn default() -> Self {
        Self { arrays: PRESETS.map(DebrisArray::new) }
    }
}

impl DebrisSystem {
    /// Smoothly interpolate debris splinter positions and spin angles in-place between two snapshots
    /// for silky 60/120 fps bullet-time rewind.
    pub fn blend_from(&mut self, a: &DebrisSystem, b: &DebrisSystem, alpha: f32) {
        let t = alpha.clamp(0.0, 1.0);
        for (dst, (arr_a, arr_b)) in self
            .arrays
            .iter_mut()
            .zip(a.arrays.iter().zip(&b.arrays))
        {
            let n = dst.pieces.len().min(arr_a.pieces.len()).min(arr_b.pieces.len());
            for i in 0..n {
                let pa = &arr_a.pieces[i];
                let pb = &arr_b.pieces[i];
                if (pa.birth - pb.birth).abs() < 1e-4 && pa.shard == pb.shard {
                    dst.pieces[i].pos = pa.pos.lerp(pb.pos, t);
                    dst.pieces[i].angle = pa.angle + (pb.angle - pa.angle) * t;
                }
            }
        }
    }

    pub fn update(&mut self, dt: f32, now: f32, collide: &mut dyn FnMut(Vec3, Vec3) -> Option<(f32, Vec3)>, rng: &mut Rng) {
        for a in &mut self.arrays {
            a.update(dt, now, collide, rng);
        }
    }

    pub fn live(&self, now: f32) -> usize {
        self.arrays.iter().map(|a| a.live(now)).sum()
    }
}

/// One shard shape of a debris mesh: 36-byte vertices (position, transform index, normal, uv) and local triangle indices.
#[derive(Clone, Debug, Default)]
pub struct Shard {
    pub positions: Vec<Vec3>,
    pub normals: Vec<Vec3>,
    pub uvs: Vec<[f32; 2]>,
    pub indices: Vec<u16>,
}

/// A debris mesh collection (`BrnVFXMeshCollection`, resource 0x10019): 32 shard shapes in one vertex and index buffer,
/// each vertex tagged with its shard's slot (0.5 .. 31.5).
#[derive(Clone, Debug)]
pub struct DebrisMesh {
    pub texture: String,
    pub shards: Vec<Shard>,
}

impl DebrisMesh {
    /// `header` is the resource's first block (the collection record), `data` its second (indices, then vertices).
    pub fn parse(header: &[u8], data: &[u8]) -> Option<Self> {
        let w = |at: usize| -> Option<u32> { Some(u32::from_le_bytes(header.get(at..at + 4)?.try_into().ok()?)) };
        if w(0)? != 2 {
            return None;
        }
        let num_indices = w(34 * 4)? as usize;
        let num_vertices = w(35 * 4)? as usize;
        let name_at = w(36 * 4)? as usize;
        let name_bytes = header.get(name_at..)?;
        let texture = String::from_utf8_lossy(&name_bytes[..name_bytes.iter().position(|&b| b == 0)?]).into_owned();
        // indices first, the vertices at the next 32-byte boundary after them
        let vb = (num_indices * 2).div_ceil(32) * 32;
        let indices: Vec<u16> = data.get(..num_indices * 2)?.chunks_exact(2).map(|c| u16::from_le_bytes([c[0], c[1]])).collect();
        let vf = |at: usize| f32::from_le_bytes(data[at..at + 4].try_into().unwrap());
        let vbytes = data.get(vb..vb + num_vertices * 36)?;
        let mut shards = vec![Shard::default(); SHARDS];
        // vertex -> (shard, local index)
        let mut local = vec![(0usize, 0u16); num_vertices];
        for v in 0..num_vertices {
            let o = v * 36;
            let slot = (vf(vb + o + 12) - 0.5).round().clamp(0.0, (SHARDS - 1) as f32) as usize;
            let s = &mut shards[slot];
            local[v] = (slot, s.positions.len() as u16);
            s.positions.push(Vec3::new(vf(vb + o), vf(vb + o + 4), vf(vb + o + 8)));
            s.normals.push(Vec3::new(vf(vb + o + 16), vf(vb + o + 20), vf(vb + o + 24)));
            s.uvs.push([vf(vb + o + 28), vf(vb + o + 32)]);
        }
        let _ = vbytes;
        for tri in indices.chunks_exact(3) {
            let (slot, _) = *local.get(tri[0] as usize)?;
            let ids: Vec<u16> = tri.iter().map(|&i| local[i as usize].1).collect();
            shards[slot].indices.extend_from_slice(&ids);
        }
        Some(Self { texture, shards })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_piece_falls_bounces_and_loses_a_bounce() {
        let mut rng = Rng::new(9);
        let mut a = DebrisArray::new(PRESETS[0]);
        a.spawn(Vec3::new(0.0, 1.0, 0.0), Vec3::new(2.0, 0.0, 0.0), Vec3::Y, [1.0; 4], 1.0, 0.1, 0.0);
        let mut floor = |from: Vec3, to: Vec3| (to.y < 0.0).then(|| (from.y / (from.y - to.y), Vec3::Y));
        for k in 1..240 {
            a.update(1.0 / 60.0, k as f32 / 60.0, &mut floor, &mut rng);
        }
        let p = a.pieces[0];
        assert!(p.bounces < 5, "bounced at least once, {} left", p.bounces);
        assert!(p.pos.y > -0.05, "stayed above the floor: {}", p.pos.y);
    }

    #[test]
    fn a_piece_fades_in_and_out() {
        let mut a = DebrisArray::new(PRESETS[0]);
        a.spawn(Vec3::ZERO, Vec3::ZERO, Vec3::Y, [1.0; 4], 1.0, 0.1, 0.0);
        let early = a.draws(0.02, true)[0].axes.x_axis.length();
        let later = a.draws(1.0, true)[0].axes.x_axis.length();
        assert!(early < later, "{early} < {later}");
        let dying = a.draws(6.9, true)[0].colour[3];
        assert!(dying < 0.2, "{dying}");
        assert!(a.draws(7.1, true).is_empty());
    }

    #[test]
    fn retail_debris_meshes_split_into_32_shards() {
        let Ok(inst) = std::fs::read(r"D:\Games\Burnout Paradise\PARTICLES.BUNDLE") else { return };
        let b = bundle::Bundle::parse(&inst).unwrap();
        let meshes: Vec<_> = b.entries.iter().filter(|e| e.type_id == 0x10019).collect();
        assert_eq!(meshes.len(), 3);
        let mut names = Vec::new();
        for e in meshes {
            let m = DebrisMesh::parse(&b.block(e, 0).unwrap(), &b.block(e, 1).unwrap()).expect("debris mesh");
            assert_eq!(m.shards.len(), SHARDS);
            assert!(m.shards.iter().all(|s| !s.indices.is_empty() && s.indices.iter().all(|&i| (i as usize) < s.positions.len())));
            names.push(m.texture);
        }
        names.sort();
        assert_eq!(names, ["WHITE", "glass_debris", "highres_debris"]);
    }
}
