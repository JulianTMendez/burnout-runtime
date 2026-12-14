//! Playing a Lion effect: emission, ageing and the per-particle values a sprite renderer needs.
//! Rules from `cParticleEmitter::Generate`, `InitialiseParticle`, `ParticleBuild` and the behaviour kernels
//! (`SizeBehaviour`, `RotationBehaviour`, `ColourStepsBehaviour`, `AlphaFadeBehaviour`, `MultiFrameBehaviour`).

use crate::{bflag, dflag, Behaviour, Descriptor};
use glam::{Mat4, Vec3};

/// `cParticleMaterial::eFLAG_MULTIFRAME`: the texture is an atlas of animation frames.
pub const MULTIFRAME: u32 = 0x1;

/// The smallest emission rate the emitter will use (`KF_MIN_EMISSION_RATE`): a rate of zero stops it instead.
const MIN_EMISSION_RATE: f32 = 0.001;

/// A small random source; the game's own is a ring of canonical floats, this one only needs to be even.
#[derive(Debug, Clone)]
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Self {
        Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
    }

    /// Uniform in [0, 1).
    pub fn unit(&mut self) -> f32 {
        self.0 = self.0.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
        ((self.0 >> 40) as f32) / (1u32 << 24) as f32
    }

    /// `cParticleRandomSeed::Build(base, variance)`: `base + variance * u`.
    pub fn build(&mut self, base: f32, variance: f32) -> f32 {
        base + variance * self.unit()
    }

    /// The per-lane draw of a vector channel.
    pub fn build_v(&mut self, b: &[Vec3; 2]) -> Vec3 {
        Vec3::new(self.build(b[0].x, b[1].x), self.build(b[0].y, b[1].y), self.build(b[0].z, b[1].z))
    }
}

/// Where the effect is attached and how fast that point moves.
#[derive(Debug, Clone, Copy)]
pub struct Locator {
    pub matrix: Mat4,
    pub velocity: Vec3,
}

/// What a sprite renderer draws for one live particle.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Sprite {
    pub pos: Vec3,
    /// Width and height of the quad, metres (equal unless the layer sizes its axes apart).
    pub size: [f32; 2],
    /// Where on the quad the particle sits.
    pub pivot: [f32; 2],
    /// The direction the particle moves in, in the world (tilted shapes stretch along it).
    pub axis: Vec3,
    /// Roll about the view axis, radians.
    pub rot: f32,
    /// RGBA, 0..1 (straight alpha).
    pub colour: [f32; 4],
    /// Atlas cell.
    pub frame: u32,
    pub life_fraction: f32,
}

#[derive(Debug, Clone)]
struct Particle {
    birth: f32,
    prev_pos: Vec3,
    prev_drift: Vec3,
    prev_size: [f32; 2],
    prev_rot: f32,
    life: f32,
    pos: Vec3,
    vel: Vec3,
    acc: Vec3,
    rot: f32,
    rot_vel: f32,
    rot_acc: f32,
    size: [f32; 2],
    size_vel: [f32; 2],
    size_acc: [f32; 2],
    /// Height as a multiple of the width, for layers that size the quad in proportion.
    ratio_y: f32,
    spawn: Mat4,
    loc_vel: Vec3,
    /// What the inherited locator velocity has carried the particle so far.
    drift: Vec3,
    colour: [f32; 4],
    frame0: u32,
}

#[derive(Debug, Clone)]
pub struct Emitter {
    desc: Descriptor,
    particles: Vec<Particle>,
    rng: Rng,
    time: f32,
    /// Time since the last particle was emitted, carried between updates.
    since_emit: f32,
    last_dt: f32,
    was_emitting: bool,
    locator: Locator,
    blend: f32,
    /// How long this emitter keeps emitting (`EMITTER_LIFE_BASE` + variance) unless its life is infinite, and for how long
    /// it has.
    emit_life: f32,
    emit_time: f32,
}

impl Behaviour {
    /// `cParticleBehaviour::Lerp`: a mix of two layers.
    pub fn lerp(a: &Behaviour, b: &Behaviour, w: f32) -> Behaviour {
        let l = |x: f32, y: f32| x + (y - x) * w;
        let lv = |x: &[Vec3; 2], y: &[Vec3; 2]| [x[0].lerp(y[0], w), x[1].lerp(y[1], w)];
        let lc = |x: [f32; 4], y: [f32; 4]| [l(x[0], y[0]), l(x[1], y[1]), l(x[2], y[2]), l(x[3], y[3])];
        let steps = if w < 0.5 { a.colour_steps.clone() } else { b.colour_steps.clone() };
        Behaviour {
            acc: lv(&a.acc, &b.acc),
            vel: lv(&a.vel, &b.vel),
            pos: lv(&a.pos, &b.pos),
            rot: lv(&a.rot, &b.rot),
            rot_vel: lv(&a.rot_vel, &b.rot_vel),
            rot_acc: lv(&a.rot_acc, &b.rot_acc),
            size: lv(&a.size, &b.size),
            size_vel: lv(&a.size_vel, &b.size_vel),
            size_acc: lv(&a.size_acc, &b.size_acc),
            rgba0: lc(a.rgba0, b.rgba0),
            rgba_diff: lc(a.rgba_diff, b.rgba_diff),
            rgba_variance_mode: if w < 0.5 { a.rgba_variance_mode } else { b.rgba_variance_mode },
            pivot: [l(a.pivot[0], b.pivot[0]), l(a.pivot[1], b.pivot[1])],
            colour_steps: steps,
            alpha_fade_in: l(a.alpha_fade_in, b.alpha_fade_in),
            alpha_fade_out: l(a.alpha_fade_out, b.alpha_fade_out),
            drag: l(a.drag, b.drag),
            emission_rate: [l(a.emission_rate[0], b.emission_rate[0]), l(a.emission_rate[1], b.emission_rate[1])],
            life: [l(a.life[0], b.life[0]), l(a.life[1], b.life[1])],
            scale: l(a.scale, b.scale),
            emission_count: if w < 0.5 { a.emission_count } else { b.emission_count },
            flags: if w < 0.5 { a.flags } else { b.flags },
            time_scale: [l(a.time_scale[0], b.time_scale[0]), l(a.time_scale[1], b.time_scale[1])],
            emitter_start_weight: l(a.emitter_start_weight, b.emitter_start_weight),
            emitter_end_weight: l(a.emitter_end_weight, b.emitter_end_weight),
            emitter_vel_weight: l(a.emitter_vel_weight, b.emitter_vel_weight),
        }
    }
}

/// The weight of the locator's velocity on a particle of life fraction `life` (`ApplyEmitterWeighting`).
fn emitter_weight(b: &Behaviour, life: f32) -> f32 {
    // without the flag the locator's velocity is not passed on at all
    if b.flags & bflag::EMITTER_WEIGHTING == 0 {
        return 0.0;
    }
    if b.emitter_start_weight > life {
        1.0
    } else if b.emitter_end_weight > life {
        1.0 - (life - b.emitter_start_weight) / (b.emitter_end_weight - b.emitter_start_weight)
    } else {
        0.0
    }
}

impl Emitter {
    pub fn new(desc: Descriptor, seed: u64, locator: Locator) -> Self {
        let mut rng = Rng::new(seed);
        let emit_life = rng.build(desc.life[0], desc.life[1]);
        Emitter { desc, particles: Vec::new(), rng, time: 0.0, since_emit: 0.0, last_dt: 0.0, was_emitting: false, locator, blend: 0.0, emit_life, emit_time: 0.0 }
    }

    /// Start the effect again (`StartEffects` on a new instance): no particles, the emitter's life from zero, and for
    /// emitters that `PREFORM` already running, as if a whole particle life had passed.
    pub fn restart(&mut self, locator: Locator, blend: f32) {
        self.particles.clear();
        self.since_emit = 0.0;
        self.last_dt = 0.0;
        self.was_emitting = false;
        self.emit_time = 0.0;
        self.emit_life = self.rng.build(self.desc.life[0], self.desc.life[1]);
        self.locator = locator;
        self.blend = blend;
        if self.desc.flags & dflag::PREFORM != 0 {
            if let Some(b) = self.desc.behaviours.first() {
                let steps = ((b.life[0] + b.life[1]) * 60.0).ceil() as usize;
                for _ in 0..steps {
                    self.update(1.0 / 60.0, locator, blend, true);
                }
                // the pre-roll is not part of the emitter's life
                self.emit_time = 0.0;
            }
        }
    }

    pub fn descriptor(&self) -> &Descriptor {
        &self.desc
    }

    pub fn live(&self) -> usize {
        self.particles.len()
    }

    /// `cParticleEmitter::Blend`: the behaviour layer at position `blend` of the stack, a mix of two between layers.
    pub fn behaviour(&self) -> Behaviour {
        let n = self.desc.behaviours.len();
        let pos = self.blend.clamp(0.0, (n.saturating_sub(1)) as f32);
        let lo = pos.floor() as usize;
        let frac = pos - lo as f32;
        if frac < 0.01 || lo + 1 >= n {
            self.desc.behaviours[lo.min(n - 1)].clone()
        } else if frac > 0.99 {
            self.desc.behaviours[lo + 1].clone()
        } else {
            Behaviour::lerp(&self.desc.behaviours[lo], &self.desc.behaviours[lo + 1], frac)
        }
    }

    /// Advance by `dt` seconds. `emitting` starts and stops new particles; the live ones always run on.
    pub fn update(&mut self, dt: f32, locator: Locator, blend: f32, emitting: bool) {
        if self.desc.behaviours.is_empty() || dt <= 0.0 {
            return;
        }
        self.last_dt = dt;
        for p in &mut self.particles {
            p.prev_pos = p.pos;
            p.prev_drift = p.drift;
            p.prev_size = p.size;
            p.prev_rot = p.rot;
        }
        let prev = self.locator;
        self.locator = locator;
        self.blend = blend;
        let beh = self.behaviour();
        self.time += dt;

        // an emitter whose life is not infinite stops emitting when it has run its course
        let emitting = emitting && (self.desc.life_infinite || self.emit_time < self.emit_life);
        if emitting {
            self.emit_time += dt;
        }
        if emitting {
            if beh.flags & bflag::BURST != 0 {
                if !self.was_emitting {
                    let n = self.rng.build(beh.emission_count[0] as f32, beh.emission_count[1] as f32) as u32;
                    for _ in 0..n {
                        self.spawn(&beh, &prev, &locator, 1.0, 0.0);
                    }
                }
            } else {
                let rate = self.rng.build(beh.emission_rate[0], beh.emission_rate[1]).max(MIN_EMISSION_RATE);
                let interval = 1.0 / rate;
                self.since_emit += dt;
                let mut offset = self.since_emit;
                while self.since_emit >= interval && self.particles.len() < 512 {
                    self.since_emit -= interval;
                    // born part-way through the step, where the locator was then
                    let t = (1.0 - (self.since_emit / dt)).clamp(0.0, 1.0);
                    let age = self.since_emit;
                    self.spawn(&beh, &prev, &locator, t, age);
                    offset = self.since_emit;
                }
                let _ = offset;
            }
        } else {
            self.since_emit = 0.0;
        }
        self.was_emitting = emitting;

        let time = self.time;
        let beh_ref = &beh;
        let attached = self.desc.flags & dflag::DYNAMIC_PLACEMENT == 0;
        let _ = attached;
        self.particles.retain_mut(|p| {
            let age = (time - p.birth).max(0.0);
            if age > p.life {
                return false;
            }
            let ts = beh_ref.time_scale[0].max(1e-3);
            // New particles only advance for the part of this tick after their birth.
            let step = dt.min(age) * ts;
            let life = (age * ts / p.life).clamp(0.0, 1.0);
            // position, then velocity (semi-implicit, as the kernel's order)
            p.pos += p.vel * step * beh_ref.scale;
            p.vel += p.acc * step;
            if beh_ref.drag > 0.0 {
                let speed2 = p.vel.length_squared();
                let amount = (beh_ref.drag * speed2).min(1.0);
                p.vel -= p.vel * amount * step.min(1.0);
            }
            if beh_ref.flags & bflag::ROT != 0 || beh_ref.flags & bflag::ROTVELACC != 0 {
                p.rot += p.rot_vel * step;
                p.rot_vel += p.rot_acc * step;
            }
            let full = beh_ref.flags & bflag::SIZE_FULL != 0;
            p.size[0] += p.size_vel[0] * step;
            p.size_vel[0] += p.size_acc[0] * step;
            if full {
                p.size[1] += p.size_vel[1] * step;
                p.size_vel[1] += p.size_acc[1] * step;
            }
            p.drift += p.loc_vel * step * emitter_weight(beh_ref, life);
            true
        });
    }

    fn spawn(&mut self, beh: &Behaviour, prev: &Locator, now: &Locator, t: f32, age: f32) {
        let r = &mut self.rng;
        let life = r.build(beh.life[0], beh.life[1]).max(1e-3);
        let pos = r.build_v(&beh.pos);
        let vel = r.build_v(&beh.vel);
        let mut acc = r.build_v(&beh.acc);
        let rot = r.build_v(&beh.rot);
        let rot_vel = r.build_v(&beh.rot_vel);
        let rot_acc = r.build_v(&beh.rot_acc);
        let size = r.build_v(&beh.size);
        let size_vel = r.build_v(&beh.size_vel);
        let size_acc = r.build_v(&beh.size_acc);
        let tr = prev.matrix.w_axis.truncate().lerp(now.matrix.w_axis.truncate(), t);
        let mut spawn = now.matrix;
        spawn.w_axis = tr.extend(1.0);
        if self.desc.flags & dflag::IGNORE_ROT != 0 {
            spawn = Mat4::from_translation(tr);
        }
        if self.desc.flags & dflag::WORLD_ACC != 0 {
            // authored in world space: bring it into the locator's frame
            acc = glam::Mat3::from_mat4(spawn).transpose() * acc;
        }
        let mut colour = beh.rgba0;
        match beh.rgba_variance_mode {
            1 => {
                for (c, d) in colour.iter_mut().zip(beh.rgba_diff) {
                    *c += d * r.unit();
                }
            }
            2 => {
                let u = r.unit();
                for (c, d) in colour.iter_mut().zip(beh.rgba_diff) {
                    *c += d * u;
                }
            }
            _ => {}
        }
        let frames = self.desc.material.frame_count.max(1);
        let frame0 = if self.desc.material.anim_tex_options == 1 { (r.unit() * frames as f32) as u32 % frames } else { 0 };
        self.particles.push(Particle {
            birth: self.time - age,
            prev_pos: pos,
            prev_drift: Vec3::ZERO,
            prev_size: [size.x, size.y],
            prev_rot: rot.z,
            life,
            pos,
            vel,
            acc,
            rot: rot.z,
            rot_vel: rot_vel.z,
            rot_acc: rot_acc.z,
            size: [size.x, size.y],
            size_vel: [size_vel.x, size_vel.y],
            size_acc: [size_acc.x, size_acc.y],
            ratio_y: if beh.size[0].x.abs() > 1e-6 { beh.size[0].y / beh.size[0].x } else { 1.0 },
            spawn,
            loc_vel: now.velocity * beh.emitter_vel_weight,
            drift: Vec3::ZERO,
            colour,
            frame0,
        });
    }

    /// The live particles as sprites, back to front is left to the caller.
    pub fn sprites(&self, out: &mut Vec<Sprite>) {
        self.sprites_at(out, 1.0, Mat4::IDENTITY);
    }

    /// Sample the fixed-step particle state at the same time as the rendered car.
    /// Only attached particles follow `attached_delta`; smoke trails keep their world-space birth frame.
    pub fn sprites_at(&self, out: &mut Vec<Sprite>, alpha: f32, attached_delta: Mat4) {
        let alpha = alpha.clamp(0.0, 1.0);
        let render_time = self.time - self.last_dt * (1.0 - alpha);
        let beh = self.behaviour();
        let dynamic = self.desc.flags & dflag::DYNAMIC_PLACEMENT != 0;
        let mat = &self.desc.material;
        for p in &self.particles {
            if render_time < p.birth {
                continue;
            }
            // A new particle has no state before its birth within this tick.
            let start = p.birth.max(self.time - self.last_dt);
            let a = if self.time > start { ((render_time - start) / (self.time - start)).clamp(0.0, 1.0) } else { 1.0 };
            let pos = p.prev_pos.lerp(p.pos, a);
            let drift = p.prev_drift.lerp(p.drift, a);
            let size = [p.prev_size[0] + (p.size[0] - p.prev_size[0]) * a, p.prev_size[1] + (p.size[1] - p.prev_size[1]) * a];
            let age = (render_time - p.birth).max(0.0);
            let ts = beh.time_scale[0].max(1e-3);
            let life = (age * ts / p.life).clamp(0.0, 1.0);
            let world = if dynamic {
                p.spawn.transform_point3(pos) + drift
            } else {
                (attached_delta * self.locator.matrix).transform_point3(pos)
            };
            let mut c = p.colour;
            // colour steps: a ramp over the life that multiplies the colour
            if !beh.colour_steps.is_empty() {
                let steps = &beh.colour_steps;
                let idx = steps.iter().position(|s| s.1 >= life).unwrap_or(steps.len());
                let ramp = if idx == 0 {
                    steps[0].0
                } else if idx >= steps.len() {
                    steps[steps.len() - 1].0
                } else {
                    let (lo, hi) = (steps[idx - 1], steps[idx]);
                    let w = (life - lo.1) / (hi.1 - lo.1).max(1e-6);
                    [lo.0[0] + (hi.0[0] - lo.0[0]) * w, lo.0[1] + (hi.0[1] - lo.0[1]) * w, lo.0[2] + (hi.0[2] - lo.0[2]) * w, lo.0[3] + (hi.0[3] - lo.0[3]) * w]
                };
                for i in 0..4 {
                    c[i] *= ramp[i];
                }
            }
            // alpha fade in and out (`AlphaFadeBehaviour`)
            let fade = if beh.alpha_fade_in > life {
                life / beh.alpha_fade_in
            } else if life > beh.alpha_fade_out {
                1.0 - (life - beh.alpha_fade_out) / (1.0 - beh.alpha_fade_out).max(1e-6)
            } else {
                1.0
            };
            c[3] *= fade;
            let frame = if mat.flags & MULTIFRAME == 0 {
                // the material is one image: `MultiFrameBehaviour` only runs with the flag
                0
            } else {
                match mat.anim_tex_options {
                3 => ((life * mat.frame_count as f32) as u32).min(mat.frame_count - 1),
                2 => {
                    let fps = mat.fps[0].max(0.0);
                    (p.frame0 + (age * fps) as u32).min(mat.frame_count - 1)
                }
                1 => (p.frame0 + (age * mat.fps[0].max(0.0)) as u32) % mat.frame_count,
                _ => p.frame0,
                }
            };
            let size = if beh.flags & bflag::SIZE_FULL != 0 {
                size
            } else if beh.flags & bflag::SIZE_PROPORTIONAL != 0 {
                [size[0], size[0] * p.ratio_y]
            } else {
                [size[0], size[0]]
            };
            let frame_vel = if dynamic { p.spawn.transform_vector3(p.vel) } else { (attached_delta * self.locator.matrix).transform_vector3(p.vel) };
            out.push(Sprite {
                pos: world,
                size: [size[0] * beh.scale, size[1] * beh.scale],
                pivot: beh.pivot,
                axis: frame_vel.normalize_or_zero(),
                rot: p.prev_rot + (p.rot - p.prev_rot) * a,
                colour: c,
                frame,
                life_fraction: life,
            });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Material};

    fn behaviour(rate: f32, life: f32) -> Behaviour {
        Behaviour {
            acc: [Vec3::new(0.0, 1.0, 0.0), Vec3::ZERO],
            vel: [Vec3::new(0.0, 0.0, 1.0), Vec3::ZERO],
            pos: [Vec3::ZERO, Vec3::ZERO],
            rot: [Vec3::ZERO, Vec3::ZERO],
            rot_vel: [Vec3::ZERO, Vec3::ZERO],
            rot_acc: [Vec3::ZERO, Vec3::ZERO],
            size: [Vec3::new(0.2, 0.0, 0.0), Vec3::ZERO],
            size_vel: [Vec3::new(0.1, 0.0, 0.0), Vec3::ZERO],
            size_acc: [Vec3::ZERO, Vec3::ZERO],
            rgba0: [1.0, 1.0, 1.0, 1.0],
            rgba_diff: [0.0; 4],
            rgba_variance_mode: 0,
            pivot: [0.5, 0.5],
            colour_steps: vec![],
            alpha_fade_in: 0.1,
            alpha_fade_out: 0.5,
            drag: 0.0,
            emission_rate: [rate, 0.0],
            life: [life, 0.0],
            scale: 1.0,
            emission_count: [0, 0],
            flags: 0,
            time_scale: [1.0, 0.0],
            emitter_start_weight: 1.0,
            emitter_end_weight: 0.0,
            emitter_vel_weight: 1.0,
        }
    }

    fn descriptor(layers: Vec<Behaviour>) -> Descriptor {
        Descriptor {
            name: "t".into(),
            flags: dflag::DYNAMIC_PLACEMENT,
            pause: [0.0; 2],
            repeat: [0.0; 2],
            life: [1.0, 0.0],
            life_infinite: true,
            shape: 0,
            behaviours: layers,
            material: Material { texture: "x".into(), flags: 0, frame_count: 16, x_frames: 4, y_frames: 4, blend_mode: 1, alpha_test_mode: 6, alpha_test_value: 0, z_test_mode: 2, anim_tex_options: 3, fps: [0.0; 2] },
        }
    }

    fn at(pos: Vec3) -> Locator {
        Locator { matrix: Mat4::from_translation(pos), velocity: Vec3::ZERO }
    }

    #[test]
    fn a_steady_emitter_holds_rate_times_life_particles() {
        let mut e = Emitter::new(descriptor(vec![behaviour(20.0, 0.5)]), 1, at(Vec3::ZERO));
        for _ in 0..240 {
            e.update(1.0 / 60.0, at(Vec3::ZERO), 0.0, true);
        }
        // 20 per second living 0.5 s
        assert!((9..=11).contains(&e.live()), "{}", e.live());
        for _ in 0..90 {
            e.update(1.0 / 60.0, at(Vec3::ZERO), 0.0, false);
        }
        assert_eq!(e.live(), 0);
    }

    #[test]
    fn particles_rise_with_the_acceleration_and_grow() {
        let mut e = Emitter::new(descriptor(vec![behaviour(10.0, 1.0)]), 2, at(Vec3::ZERO));
        for _ in 0..30 {
            e.update(1.0 / 60.0, at(Vec3::ZERO), 0.0, true);
        }
        let mut s = Vec::new();
        e.sprites(&mut s);
        assert!(!s.is_empty());
        let oldest = s.iter().max_by(|a, b| a.life_fraction.total_cmp(&b.life_fraction)).unwrap();
        assert!(oldest.pos.y > 0.01 && oldest.pos.z > 0.1, "{:?}", oldest.pos);
        assert!(oldest.size[0] > 0.2, "{}", oldest.size[0]);
    }

    #[test]
    fn the_blend_moves_the_emitter_between_its_layers() {
        let d = descriptor(vec![behaviour(20.0, 0.5), behaviour(5.0, 0.2)]);
        let e = Emitter::new(d, 3, at(Vec3::ZERO));
        assert_eq!(e.behaviour().emission_rate[0], 20.0);
        let mut e = e;
        e.blend = 1.0;
        assert_eq!(e.behaviour().emission_rate[0], 5.0);
        e.blend = 0.5;
        assert!((e.behaviour().emission_rate[0] - 12.5).abs() < 1e-4);
    }

    #[test]
    fn dynamic_particles_stay_in_the_world_and_ride_the_spawn_velocity_only_when_weighted() {
        let mut layer = behaviour(30.0, 1.0);
        layer.flags |= bflag::EMITTER_WEIGHTING;
        layer.emitter_start_weight = 1.0;
        let mut e = Emitter::new(descriptor(vec![layer]), 4, at(Vec3::ZERO));
        // the locator drives away along +x at 10 m/s
        for i in 0..60 {
            let l = Locator { matrix: Mat4::from_translation(Vec3::new(i as f32 * 10.0 / 60.0, 0.0, 0.0)), velocity: Vec3::new(10.0, 0.0, 0.0) };
            e.update(1.0 / 60.0, l, 0.0, true);
        }
        let mut s = Vec::new();
        e.sprites(&mut s);
        // weight 1 for the whole life: every particle was carried along with the locator
        let min = s.iter().map(|p| p.pos.x).fold(f32::MAX, f32::min);
        assert!(min > 8.0, "{min}");
        // without the flag they stay where they were born
        let mut e = Emitter::new(descriptor(vec![behaviour(30.0, 1.0)]), 4, at(Vec3::ZERO));
        for i in 0..60 {
            let l = Locator { matrix: Mat4::from_translation(Vec3::new(i as f32 * 10.0 / 60.0, 0.0, 0.0)), velocity: Vec3::new(10.0, 0.0, 0.0) };
            e.update(1.0 / 60.0, l, 0.0, true);
        }
        let mut s = Vec::new();
        e.sprites(&mut s);
        let min = s.iter().map(|p| p.pos.x).fold(f32::MAX, f32::min);
        assert!(min < 4.0, "{min}");
    }

    #[test]
    fn alpha_fades_in_and_out_over_the_life() {
        let mut e = Emitter::new(descriptor(vec![behaviour(40.0, 1.0)]), 5, at(Vec3::ZERO));
        for _ in 0..120 {
            e.update(1.0 / 60.0, at(Vec3::ZERO), 0.0, true);
        }
        let mut s = Vec::new();
        e.sprites(&mut s);
        let newest = s.iter().min_by(|a, b| a.life_fraction.total_cmp(&b.life_fraction)).unwrap();
        let oldest = s.iter().max_by(|a, b| a.life_fraction.total_cmp(&b.life_fraction)).unwrap();
        assert!(newest.colour[3] < 0.5, "{}", newest.colour[3]);
        assert!(oldest.colour[3] < 0.5, "{}", oldest.colour[3]);
        let mid = s.iter().find(|p| (0.2..0.4).contains(&p.life_fraction)).unwrap();
        assert!((mid.colour[3] - 1.0).abs() < 1e-3);
    }
    #[test]
    fn attached_flames_use_the_rendered_pose_on_a_fast_uphill_car() {
        let mut b = behaviour(60.0, 1.0);
        b.pos = [Vec3::ZERO; 2]; b.vel = [Vec3::ZERO; 2]; b.acc = [Vec3::ZERO; 2];
        let mut d = descriptor(vec![b]); d.flags = 0;
        let nozzle = Vec3::new(0.6, -0.33, -2.07);
        let prev = Mat4::from_rotation_translation(glam::Quat::IDENTITY, Vec3::new(0.0, 1.0, 0.0));
        let now = Mat4::from_rotation_translation(glam::Quat::from_rotation_x(-0.25), Vec3::new(0.0, 1.3, 1.0));
        let mut e = Emitter::new(d, 1, Locator { matrix: prev * Mat4::from_translation(nozzle), velocity: Vec3::Z * 60.0 });
        e.update(1.0/60.0, Locator { matrix: prev * Mat4::from_translation(nozzle), velocity: Vec3::Z * 60.0 }, 0.0, true);
        e.update(1.0/60.0, Locator { matrix: now * Mat4::from_translation(nozzle), velocity: Vec3::Z * 60.0 }, 0.0, true);
        for alpha in [0.0, 0.25, 0.5, 0.75, 1.0] {
            let render = Mat4::from_rotation_translation(glam::Quat::IDENTITY.slerp(glam::Quat::from_rotation_x(-0.25), alpha), Vec3::new(0.0,1.0,0.0).lerp(Vec3::new(0.0,1.3,1.0), alpha));
            let mut sprites = Vec::new();
            e.sprites_at(&mut sprites, alpha, render * now.inverse());
            assert!(!sprites.is_empty());
            for s in sprites { assert!(s.pos.distance(render.transform_point3(nozzle)) < 1e-5, "{alpha}: {:?}", s.pos); }
        }
    }

    #[test]
    fn smoke_trails_interpolate_in_world_space_and_do_not_follow_the_rendered_car() {
        let mut b = behaviour(60.0, 1.0); b.vel = [Vec3::ZERO;2]; b.acc = [Vec3::ZERO;2];
        let mut e = Emitter::new(descriptor(vec![b]), 1, at(Vec3::ZERO));
        e.update(1.0/60.0, at(Vec3::ZERO), 0.0, true);
        e.update(1.0/60.0, at(Vec3::new(1.0,0.0,0.0)), 0.0, false);
        let mut a = Vec::new(); let mut b = Vec::new();
        e.sprites_at(&mut a, 0.5, Mat4::IDENTITY);
        e.sprites_at(&mut b, 0.5, Mat4::from_translation(Vec3::new(100.0,100.0,100.0)));
        assert!(!a.is_empty()); assert_eq!(a,b, "world trails cannot be dragged around by render-pose correction");
    }

    #[test]
    fn a_particle_born_late_in_a_tick_is_not_drawn_before_its_birth() {
        let mut e = Emitter::new(descriptor(vec![behaviour(60.0,1.0)]), 1, at(Vec3::ZERO));
        e.update(1.0/60.0, at(Vec3::ZERO), 0.0, true);
        let mut early = Vec::new(); e.sprites_at(&mut early,0.25,Mat4::IDENTITY);
        assert!(early.is_empty());
        let mut now = Vec::new(); e.sprites(&mut now); assert!(!now.is_empty());
    }

    #[test]
    fn a_new_smoke_particle_does_not_jump_a_tick_ahead_of_a_fast_uphill_exhaust() {
        let mut b = behaviour(60.0, 1.0);
        b.vel = [Vec3::ZERO; 2]; b.acc = [Vec3::ZERO; 2];
        b.flags |= bflag::EMITTER_WEIGHTING;
        let mut e = Emitter::new(descriptor(vec![b]), 1, at(Vec3::ZERO));
        let nozzle = Vec3::new(0.0, 0.2, 1.0);
        e.update(1.0 / 60.0, Locator { matrix: Mat4::from_translation(nozzle), velocity: Vec3::new(0.0, 12.0, 60.0) }, 0.0, true);
        let mut sprites = Vec::new(); e.sprites(&mut sprites);
        assert_eq!(sprites.len(), 1);
        assert!(sprites[0].pos.distance(nozzle) < 1e-5, "new particle travelled beyond its birth time: {:?}", sprites[0].pos);
    }

}
