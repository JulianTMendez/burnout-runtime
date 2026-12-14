//! What crashes, skids and landings throw: the crashing trail, the debris burst, the impact dust, the tyre smoke and the
//! jump-landing sparks and debris.
//!
//! Decomp-derived (not clean-room): `EffectsModule::HandleCrashingTrail`, `HandleBurstDebris`,
//! `ProcessRaceCarContacts` (the dust arm), `ParticleModule::HandleFireDebrisBurstEvent`, `SpawnDebris`,
//! `WheelStateMachine::Update` / `HandleSmokeLayer` / `FireNativeParticle` and `JumpStateMachine`.

use crate::debris::{self, DebrisSystem, COLOURED, DARK, GLASS, HIGH_DETAIL, SHINY};
use crate::params::{DebrisParams, ParticleData, CRASH_IMPACT_DUST, IMPACT_SMOKE};
use crate::simple::SimpleSystem;
use crate::sim::SparkSystem;
use glam::{Mat3, Vec3};

/// Burst timers and the like tick at the physics rate.
const TWO_PI: f32 = std::f32::consts::TAU;
const DEG_TO_RAD: f32 = 0.017_453_292;
/// Below this effect scale a burst is dropped (`KF_MIN_EFFECT_SCALE`).
const MIN_EFFECT_SCALE: f32 = 0.01;
/// A debris burst starts this far out along the contact normal.
const BURST_NORMAL_OFFSET: f32 = 0.2;
/// A crashing car sheds impact dust above this speed against the world, at this many puffs a metre.
const DUST_MIN_SPEED: f32 = 5.0;
const DUST_PER_METRE: f32 = 2.5;

/// The car as the crash effects see it for one physics step.
#[derive(Clone, Copy, Debug)]
pub struct CarStep {
    pub dt: f32,
    pub prev_pos: Vec3,
    /// Last step's rotation (columns: the car's x, y, z axes in the world).
    pub prev_rot: Mat3,
    pub pos: Vec3,
    pub half_extent: Vec3,
    pub velocity: Vec3,
    /// The car's paint, RGBA.
    pub colour: [f32; 4],
}

/// How a debris array is drawn.
pub use crate::debris::Draw as DebrisDraw;

#[derive(Clone, Debug)]
pub struct CrashFx {
    pub simple: SimpleSystem,
    pub debris: DebrisSystem,
    pub time: f32,
    rng: crate::sim::Rng,
    crashing: DebrisParams,
    ai_trail: DebrisParams,
    road_rage: DebrisParams,
    /// Trail accumulators: five debris arrays, then the smoke.
    trail: [f32; 6],
    burst_timer: f32,
    dust: f32,
    /// Tyre smoke owed, by wheel and layer.
    wheel: [[f32; 2]; 4],
}

/// A debris burst's settings, by whose car it is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Owner {
    Player,
    Ai,
    RoadRage,
}

impl CrashFx {
    pub fn new(data: &ParticleData, seed: u32) -> Self {
        Self {
            simple: SimpleSystem::new(data.simple.clone()),
            debris: DebrisSystem::default(),
            time: 0.0,
            rng: crate::sim::Rng::new(seed),
            crashing: data.crashing.clone(),
            ai_trail: data.ai_trail.clone(),
            road_rage: data.road_rage.clone(),
            trail: [0.0; 6],
            burst_timer: 0.0,
            dust: 0.0,
            wheel: [[0.0; 2]; 4],
        }
    }

    fn params(&self, owner: Owner) -> &DebrisParams {
        match owner {
            Owner::Player => &self.crashing,
            Owner::Ai => &self.ai_trail,
            Owner::RoadRage => &self.road_rage,
        }
    }

    /// Advances the clock, the burst timer and the debris physics. `collide(from, to)` is the world: the hit fraction along
    /// the segment and the surface normal.
    pub fn update(&mut self, dt: f32, collide: &mut dyn FnMut(Vec3, Vec3) -> Option<(f32, Vec3)>) {
        self.time += dt;
        self.burst_timer -= dt;
        self.debris.update(dt, self.time, collide, &mut self.rng);
    }

    pub fn clear(&mut self) {
        let params = std::mem::take(&mut self.simple);
        self.simple = SimpleSystem::new(params.arrays.into_iter().map(|a| a.params).collect());
        self.debris = DebrisSystem::default();
        self.trail = [0.0; 6];
        self.dust = 0.0;
    }

    fn unit_vector(&mut self) -> Vec3 {
        loop {
            let x = self.rng.float() * 2.0 - 1.0;
            let y = self.rng.float() * 2.0 - 1.0;
            let s = x * x + y * y;
            if s < 1.0 {
                let k = (1.0 - s).sqrt() * 2.0;
                return Vec3::new(k * x, k * y, s * 2.0 - 1.0);
            }
        }
    }

    fn range(&mut self, lo: f32, hi: f32) -> f32 {
        lo + (hi - lo) * self.rng.float()
    }

    /// `ParticleModule::SpawnDebris`: a coloured piece takes a muted, brightness-varied version of the paint; the others
    /// take their array's own colour.
    fn spawn_debris(&mut self, kind: usize, pos: Vec3, vel: Vec3, axis: Vec3, colour: [f32; 4], size: f32, time: f32) {
        let rot = self.range(1.0, 4.0);
        let colour = if kind == COLOURED { self.randomise_colour(colour) } else { debris::PRESETS[kind].colour };
        self.debris.arrays[kind].spawn(pos, vel, axis, colour, rot, size, time);
    }

    /// `DebrisColourRandomiser`: the paint's grey pushed 25..75% of the way back to the paint, then darkened by 0.5..0.9.
    fn randomise_colour(&mut self, c: [f32; 4]) -> [f32; 4] {
        let grey = (c[0] + c[1] + c[2]) / 3.0;
        let (a, b) = (self.rng.float(), self.rng.float());
        let brightness = 0.5 + 0.4 * b;
        let sat = 0.25 + 0.5 * a;
        [(grey + (c[0] - grey) * sat) * brightness, (grey + (c[1] - grey) * sat) * brightness, (grey + (c[2] - grey) * sat) * brightness, 1.0]
    }

    /// `HandleCrashingTrail`: while a car is crashing it sheds debris and smoke along the path it moved this step.
    pub fn crash_trail(&mut self, step: &CarStep, owner: Owner) {
        let p = self.params(owner).clone();
        let moved = step.pos - step.prev_pos;
        let distance = moved.length();
        let ratio = (step.velocity.length() - p.trail_start_speed) / (p.trail_max_speed - p.trail_start_speed);
        let factor = if ratio.is_nan() { 1.0 } else { ratio.clamp(0.0, 1.0) };
        for kind in 0..=GLASS {
            let k = p.kinds[kind];
            let owed = distance.mul_add(k.trail_rate * factor, self.trail[kind]);
            let n = if owed < k.trail_threshold || !owed.is_finite() { 0 } else { owed as u32 };
            self.trail[kind] = owed - n as f32;
            if n == 0 {
                continue;
            }
            let colour = if kind == COLOURED { step.colour } else { [1.0; 4] };
            self.shed(&p, step, owed, n, |this, pos, vel, time| {
                let axis = this.unit_vector();
                let size = this.range(k.trail_size[0], k.trail_size[1]);
                this.spawn_debris(kind, pos, vel, axis, colour, size, time);
            });
        }
        let owed = (p.smoke_rate * factor).mul_add(distance, self.trail[5]);
        let n = if owed < 0.0 || !owed.is_finite() { 0 } else { owed as u32 };
        self.trail[5] = owed - n as f32;
        if n > 0 {
            let size_range = p.smoke_size;
            self.shed(&p, step, owed, n, |this, pos, vel, time| {
                let _ = this.unit_vector();
                let size = this.range(size_range[0], size_range[1]);
                this.simple.spawn(IMPACT_SMOKE, pos, vel, size, time, 1.0, &mut this.rng);
            });
        }
    }

    /// Spreads `n` pieces from last step's centre to this one, each a random spot of the car's box.
    fn shed(&mut self, p: &DebrisParams, step: &CarStep, owed: f32, n: u32, mut spawn: impl FnMut(&mut Self, Vec3, Vec3, f32)) {
        let reciprocal = 1.0 / owed;
        let pos_step = (step.pos - step.prev_pos) * reciprocal;
        let time_step = reciprocal * step.dt;
        let mut centre = step.prev_pos;
        let mut time = self.time;
        for _ in 0..n {
            let off = Vec3::new(self.range(-1.0, 1.0), self.range(-1.0, 1.0), self.range(-1.0, 1.0)) * step.half_extent;
            let pos = centre + step.prev_rot.x_axis * off.x + step.prev_rot.y_axis * off.y + step.prev_rot.z_axis * off.z;
            let scale = self.range(p.trail_velocity[0], p.trail_velocity[1]);
            let inherit = self.range(0.1, 0.4);
            let vel = (pos - centre) * scale + step.velocity * inherit;
            spawn(self, pos, vel, time);
            time += time_step;
            centre += pos_step;
        }
    }

    /// A contact of a crashing car: the debris burst (once per burst interval) and, against the world, the impact dust.
    /// `camera` is where the camera is, for the pieces thrown at it.
    #[allow(clippy::too_many_arguments)]
    pub fn crash_contact(&mut self, step: &CarStep, point: Vec3, normal: Vec3, against_world: bool, camera: Vec3, owner: Owner) {
        if self.burst_timer <= 0.0 {
            let interval = self.params(owner).burst_interval;
            self.burst(step.velocity, point, normal, step.colour, camera, owner);
            self.burst_timer = interval;
        }
        let speed = step.velocity.length();
        if against_world && speed > DUST_MIN_SPEED {
            self.dust = (speed * step.dt).mul_add(DUST_PER_METRE, self.dust);
            let n = self.dust as u32;
            self.dust -= n as f32;
            for _ in 0..n {
                let size = self.range(0.8, 1.2);
                let pos = Vec3::new(self.range(point.x - 1.0, point.x + 1.0), self.range(point.y, point.y + 1.0), self.range(point.z - 1.0, point.z + 1.0));
                let lane = Vec3::new(self.range(-6.0, 6.0), self.range(1.0, 4.0), self.range(-6.0, 6.0));
                let share = self.range(0.05, 0.15);
                let vel = lane + step.velocity * share;
                self.simple.spawn(CRASH_IMPACT_DUST, pos, vel, size, self.time, 1.0, &mut self.rng);
            }
        }
    }

    /// `HandleBurstDebris` + `HandleFireDebrisBurstEvent`: a burst sized by the car's speed through the debris params'
    /// two-piece ramp. Returns whether anything was thrown.
    pub fn burst(&mut self, velocity: Vec3, point: Vec3, normal: Vec3, colour: [f32; 4], camera: Vec3, owner: Owner) -> bool {
        let p = self.params(owner).clone();
        let speed = velocity.length();
        let [(s_min, v_min), (s_mid, v_mid), (s_max, v_max)] = p.speed_ramp;
        if speed < v_min {
            return false;
        }
        let scale = if speed < v_mid {
            ((speed - v_min) / (v_mid - v_min)).mul_add(s_mid - s_min, s_min)
        } else {
            let clamped = if speed >= v_max { v_max } else { speed };
            ((clamped - v_mid) / (v_max - v_mid)).mul_add(s_max - s_mid, s_mid)
        };
        if !(scale > MIN_EFFECT_SCALE) {
            return false;
        }
        let spawn_at = point + normal * BURST_NORMAL_OFFSET;
        let cone = p.burst_angle * DEG_TO_RAD;
        let time = self.time;
        let mut any = false;
        for kind in [COLOURED, SHINY, DARK, HIGH_DETAIL] {
            let k = p.kinds[kind];
            let base = if kind == COLOURED { colour } else { debris::PRESETS[kind].colour };
            let n = (k.burst_count as f32 * scale) as i32;
            for _ in 0..n.max(0) {
                let off = Vec3::new(self.range(-p.emitter_half_extents.x, p.emitter_half_extents.x), self.range(-p.emitter_half_extents.y, p.emitter_half_extents.y), self.range(-p.emitter_half_extents.z, p.emitter_half_extents.z));
                // z was drawn first on the console; the order only matters to the sequence
                let pos = spawn_at + off;
                let vel = if self.rng.float() >= p.camera_probability {
                    let lateral = self.range(-cone, cone);
                    let azimuth = self.rng.float() * TWO_PI;
                    let dir = Vec3::new(azimuth.cos() * lateral.sin(), lateral.cos(), azimuth.sin() * lateral.cos());
                    let speed = self.range(p.burst_velocity[0], p.burst_velocity[1]);
                    let inherit = self.rng.float().mul_add(0.149, 0.051);
                    dir * speed + velocity * inherit
                } else {
                    let to = camera + Vec3::new(0.0, 0.5, 0.0) - pos;
                    let distance = to.length().max(1e-3);
                    let flight = distance * 0.142_857_15;
                    let lift = (flight * 0.5) * -9.81;
                    to * (7.0 / distance) - Vec3::splat(lift)
                };
                let size = self.range(k.burst_size[0], k.burst_size[1]);
                let axis = self.unit_vector();
                let spin = self.rng.float();
                let colour = self.burst_colour(base);
                self.debris.arrays[kind].spawn(pos, vel, axis, colour, spin.mul_add(3.5, 0.5), size, time);
                any = true;
            }
        }
        any
    }

    /// `BurstAreaEmitParticles`: `density` pieces per unit area over the bilinear patch of four corners, thrown outward
    /// fastest from the middle (as glass bows out) and inheriting part of `inherited`.
    #[allow(clippy::too_many_arguments)]
    pub fn burst_area(&mut self, corners: [Vec3; 4], normal: Vec3, inherited: Vec3, kind: usize, size: [f32; 2], density: f32) {
        let [a, b, c, d] = corners;
        let area = ((b - a).cross(c - a).length() + (c - a).cross(d - a).length()) * 0.5;
        let count = area * density;
        let centre = (a + b + c + d) * 0.25;
        let speed = inherited.length().min(40.0);
        let (outward_min, outward_max) = (speed.mul_add(0.01, 2.0), speed.mul_add(0.15, 10.0));
        let (root_min, root_max) = (size[0].sqrt(), size[1].sqrt());
        let time = self.time;
        let mut n = 0.0;
        while n < count {
            let outward = self.range(outward_min, outward_max);
            let share = self.range(0.4, 0.6);
            let radial = self.range(3.0, 8.0);
            let (u, v) = (self.rng.float(), self.rng.float());
            let root = self.range(root_min, root_max);
            let pos = a + (d - a) * v + ((b - a) + (a - b + c - d) * v) * u;
            let out = (4.0 * u * (1.0 - u)) * (4.0 * v * (1.0 - v)) * outward;
            let vel = normal * out + inherited * share + (pos - centre) * radial;
            let axis = self.unit_vector();
            let spin = self.range(1.0, 4.0);
            self.debris.arrays[kind].spawn(pos, vel, axis, [1.0; 4], spin, root * root, time);
            n += 1.0;
        }
    }

    /// `HandleShowtimeTrafficBounce`: the player's wreck bursts where it hit. Returns the contact frame (columns x, y, z,
    /// w) the sparks and the explosion are placed on.
    pub fn showtime_bounce(&mut self, point: Vec3, velocity: Vec3, colour: [f32; 4], camera: Vec3) -> (Vec3, Vec3, Vec3) {
        let angle = self.rng.float() * TWO_PI;
        let (sin, cos) = angle.sin_cos();
        let x = Vec3::X * sin + Vec3::Z * cos;
        let z = Vec3::Z * sin - Vec3::X * cos;
        self.burst(velocity, point, Vec3::Y, colour, camera, Owner::Player);
        let corners = [point - x - z, point + x - z, point + x + z, point - x + z];
        self.burst_area(corners, Vec3::Y, velocity, GLASS, [1.25, 2.75], 100.0);
        (x, Vec3::Y, z)
    }

    /// The burst's colour: the base colour's grey pushed 25..75% of the way back, darkened by 0.5..0.9.
    fn burst_colour(&mut self, base: [f32; 4]) -> [f32; 4] {
        self.randomise_colour(base)
    }

    /// `WheelStateMachine::Update`: the skid smoke of one wheel for one step, from its two layers.
    pub fn wheel_smoke(&mut self, w: &WheelSmoke) {
        if !w.on_ground || !w.attached || !w.has_traction || w.crashing {
            return;
        }
        let surface_speed = w.radius * w.rad_per_s;
        let speed = w.velocity.length();
        let max_speed = speed.max(surface_speed);
        let travel = w.dt * max_speed;
        if max_speed < 1.0 {
            return;
        }
        let reverse_scale = ((6.704_167 - speed) * 0.149_160_97).max(0.0);
        let thrust = w.forward * -(reverse_scale * surface_speed);
        let lateral = (w.lateral_speed.abs() * 0.025).clamp(0.0, 1.0);
        for (layer, skid) in [w.skid, lateral].into_iter().enumerate() {
            let l = w.surface.layers[layer];
            if !l.enabled {
                continue;
            }
            self.smoke_layer(w, layer, skid, travel, thrust, l);
        }
    }

    fn smoke_layer(&mut self, w: &WheelSmoke, layer: usize, skid: f32, travel: f32, thrust: Vec3, l: SmokeLayer) {
        if !(skid > l.skid_start) {
            return;
        }
        let acc = &mut self.wheel[w.wheel & 3][layer];
        *acc = (skid * travel).mul_add(l.per_metre, *acc);
        if *acc < 1.0 {
            return;
        }
        let count = acc.floor();
        let bias = thrust * (self.rng.float() * l.backward);
        let step = w.dt / count;
        let mut pos = w.position;
        let mut time = self.time;
        let mut owed = self.wheel[w.wheel & 3][layer];
        loop {
            let size = self.rng.float().mul_add(0.800_000_07, 0.4);
            let unit = Vec3::new(self.rng.float(), self.rng.float(), self.rng.float());
            let kick = Vec3::new(0.0, self.rng.float() * 0.2, 0.0);
            let vel = (unit - Vec3::splat(0.5)).mul_add(Vec3::new(1.5, 0.6, 1.5), w.velocity.mul_add(Vec3::splat(0.4), kick)) + bias;
            let reverse = w.wheel == 2 || w.wheel == 0;
            self.simple.spawn_wheel_smoke(l.array as usize, pos, vel, size, time, l.angular_scale, reverse, &mut self.rng);
            owed -= 1.0;
            pos -= w.velocity * step;
            time -= step;
            if owed < 1.0 {
                break;
            }
        }
        self.wheel[w.wheel & 3][layer] = owed;
    }
}

/// One of a surface's two skid smoke layers (`visualfxsurface` +0x20.. / +0x34..).
#[derive(Clone, Copy, Debug, Default)]
pub struct SmokeLayer {
    pub enabled: bool,
    pub skid_start: f32,
    /// The simple-particle array (3..=12).
    pub array: u32,
    pub per_metre: f32,
    pub backward: f32,
    pub angular_scale: f32,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct SmokeSurface {
    pub layers: [SmokeLayer; 2],
}

/// One wheel for one step.
#[derive(Clone, Copy, Debug)]
pub struct WheelSmoke {
    pub wheel: usize,
    pub dt: f32,
    pub position: Vec3,
    pub velocity: Vec3,
    pub forward: Vec3,
    pub skid: f32,
    pub lateral_speed: f32,
    pub radius: f32,
    pub rad_per_s: f32,
    pub on_ground: bool,
    pub attached: bool,
    pub has_traction: bool,
    pub crashing: bool,
    pub surface: SmokeSurface,
}

// ---- the jump-landing effects --------------------------------------------------------------------------------------

/// `JumpStateMachine`'s states (the ones with effects of their own).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JumpState {
    AllOff,
    Jumping,
    MovingDown,
    Landed,
    FiringSparks,
    LandedWaiting,
    Finishing,
}

/// A wheel's road contact for the jump effects.
#[derive(Clone, Copy, Debug)]
pub struct JumpWheel {
    pub on_ground: bool,
    pub position: Vec3,
    pub normal: Vec3,
    pub velocity: Vec3,
    pub radius: f32,
    /// The surface's spark scale (`visualfxsurface` +0x54).
    pub spark_scale: f32,
}

#[derive(Clone, Copy, Debug)]
pub struct JumpInput {
    pub dt: f32,
    pub crashing: bool,
    pub jumping: bool,
    pub velocity: Vec3,
    pub up: Vec3,
    pub wheels: [JumpWheel; 4],
    pub ground_y: f32,
}

/// A landing dust cloud to start at a wheel (`Cam_DustImpactL`, in the world).
#[derive(Clone, Copy, Debug)]
pub struct LandingDust {
    pub wheel: usize,
    pub point: Vec3,
    pub normal: Vec3,
    /// The wheel's velocity along the surface.
    pub velocity: Vec3,
}

#[derive(Clone, Debug)]
pub struct JumpFx {
    pub state: JumpState,
    timer: f32,
    fade: f32,
    wheels_down: [bool; 4],
}

impl Default for JumpFx {
    fn default() -> Self {
        Self { state: JumpState::AllOff, timer: 0.0, fade: 0.0, wheels_down: [false; 4] }
    }
}

const LANDING_MIN_SPEED_SQ: f32 = 196.0;
const LANDING_SPARKS_TIME: f32 = 0.1;
const LANDED_WAITING_TIME: f32 = 3.0;
const DEBRIS_FADE_TIME: f32 = 1.0;

impl JumpFx {
    /// One physics step of the state machine. Returns the landing dust clouds to start this step.
    pub fn tick(&mut self, i: &JumpInput, sparks: &mut SparkSystem, fx: &mut CrashFx) -> Vec<LandingDust> {
        let mut dust = Vec::new();
        let mut expired = false;
        if self.timer > 0.0 {
            self.timer -= i.dt;
            expired = self.timer <= 0.0;
        }
        let mut next = self.state;
        if i.crashing {
            next = JumpState::AllOff;
        } else {
            match self.state {
                JumpState::AllOff => {
                    if i.jumping {
                        self.wheels_down = [false; 4];
                        next = JumpState::Jumping;
                    }
                }
                JumpState::Jumping => next = JumpState::MovingDown,
                JumpState::MovingDown => {
                    self.fade += i.dt;
                    if !i.jumping {
                        next = JumpState::Landed;
                    }
                }
                JumpState::Landed => {
                    let fast = i.velocity.length_squared() > LANDING_MIN_SPEED_SQ;
                    let mut started = false;
                    if fast {
                        for (n, w) in i.wheels.iter().enumerate() {
                            if !w.on_ground {
                                continue;
                            }
                            let tangent = w.velocity - w.normal * w.normal.dot(w.velocity);
                            dust.push(LandingDust { wheel: n, point: w.position, normal: w.normal, velocity: tangent });
                            self.wheels_down[n] = true;
                            started = true;
                        }
                        if started {
                            self.fire_wheel_sparks(i, sparks);
                        }
                    }
                    if self.fade > DEBRIS_FADE_TIME {
                        self.fire_wheel_debris(i, fx);
                        self.fade = 0.0;
                    }
                    if self.wheels_down.iter().all(|&d| d) || !fast {
                        next = JumpState::FiringSparks;
                    }
                }
                JumpState::FiringSparks => {
                    self.fire_wheel_sparks(i, sparks);
                    if expired {
                        next = JumpState::LandedWaiting;
                    }
                }
                JumpState::LandedWaiting => {
                    if i.jumping {
                        self.timer = 0.0;
                        next = JumpState::Jumping;
                    } else if expired {
                        next = JumpState::Finishing;
                    }
                }
                JumpState::Finishing => next = JumpState::AllOff,
            }
        }
        if next != self.state {
            self.timer = 0.0;
            match next {
                JumpState::Jumping => self.fade = 0.0,
                JumpState::FiringSparks => self.timer = LANDING_SPARKS_TIME,
                JumpState::LandedWaiting => self.timer = LANDED_WAITING_TIME,
                _ => {}
            }
            self.state = next;
        }
        dust
    }

    /// `FireWheelSparks`: two showers between the rear wheels' road contacts.
    fn fire_wheel_sparks(&mut self, i: &JumpInput, sparks: &mut SparkSystem) {
        let (left, right) = (i.wheels[2], i.wheels[3]);
        if !left.on_ground || !right.on_ground {
            return;
        }
        let a = sparks.rng.float() * 0.5;
        let b = 0.5f32.mul_add(sparks.rng.float(), 0.5);
        let span_p = right.position - left.position;
        let span_n = right.normal - left.normal;
        sparks.jump_sparks(i.dt, left.position + span_p * a, (left.normal + span_n * a).normalize_or_zero(), i.velocity, left.spark_scale, i.ground_y);
        sparks.jump_sparks(i.dt, left.position + span_p * b, (left.normal + span_n * b).normalize_or_zero(), i.velocity, right.spark_scale, i.ground_y);
    }

    /// `FireWheelDebris`: dark chips off the rear axle as the car comes down fast.
    fn fire_wheel_debris(&mut self, i: &JumpInput, fx: &mut CrashFx) {
        const SPEED_LOW: f32 = 17.877_777;
        const SPEED_HIGH: f32 = 53.633_335;
        let speed = i.velocity.length();
        let ramp = (speed - SPEED_LOW) / (SPEED_HIGH - SPEED_LOW);
        if ramp < 0.0 {
            return;
        }
        let burst_ramp = (fx.rng.float() * ramp).min(1.0);
        let count = (burst_ramp * 20.0 + 20.0) as i32;
        let (l, r) = (i.wheels[2], i.wheels[3]);
        let start = l.position + i.up * l.radius;
        let end = r.position + i.up * r.radius;
        let normal = (l.normal + r.normal) * 0.5;
        let width = fx.rng.float();
        let lerp = |a: Vec3, b: Vec3| a + (b - a) * width;
        let (cone_min, cone_max) = (lerp(Vec3::new(-3.0, 1.0, -3.0), Vec3::new(-7.0, 1.0, -7.0)), lerp(Vec3::new(3.0, 4.0, 3.0), Vec3::new(7.0, 6.0, 7.0)));
        let tangential = i.velocity - normal * normal.dot(i.velocity);
        for _ in 0..count {
            let t = fx.rng.float();
            let pos = start + (end - start) * t;
            let eject = Vec3::new(fx.range(cone_min.x, cone_max.x), fx.range(cone_min.y, cone_max.y), fx.range(cone_min.z, cone_max.z));
            let inherit = tangential * fx.range(0.8, 1.1);
            let axis = fx.unit_vector();
            let d = fx.rng.float();
            let size = (d * d).mul_add(0.06, 0.04);
            let time = fx.time;
            fx.spawn_debris(DARK, pos, eject + inherit, axis, [1.0; 4], size, time);
        }
    }
}
