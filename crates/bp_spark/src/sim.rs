//! The game's native spark system: analytic flight with one bounce, shower spawning, the world-grinding and crash
//! producers, and the motion-blur ribbons.
//!
//! Decomp-derived (not clean-room): `SparkArray::SpawnSpark` / `CalculateSparkPosition` / `RenderBank`
//! (BrnSparkRenderer*.cpp), `ParticleModule::HandleSpawnSparkShowerFromPointEvent`, `EffectsModule::ProcessRaceCarContacts`
//! and `BurstAccumulator::Update`. One clock stands in for the console's three (spawn, render and ring time).

use crate::params::{SparkArrayId, SparkParams};
use glam::{Mat3, Vec3};

/// Sparks one array holds (the console's bank is a bucket list; this is a generous ceiling).
const MAX_SPARKS: usize = 2048;
/// `knSparksMaxBlurFrames`: camera snapshots the motion blur samples.
pub const MAX_BLUR_FRAMES: usize = 8;
const DEG_TO_RAD: f32 = 0.017_453_292;
/// The shower spawn window: sparks of one record are spread over this long (`KF_SHOWER_SPAWN_WINDOW`).
const SPAWN_WINDOW: f32 = 1.0 / 60.0;

// EffectsModule.cpp constants.
const GRINDING_WOBBLE_FREQUENCY: f32 = 2.513_274_2;
const GRINDING_WOBBLE_AMPLITUDE: f32 = 5.0;
const GRINDING_WOBBLE_CENTRE: f32 = 20.0;
/// 10 mph in m/s.
pub const GRINDING_MIN_SPEED: f32 = 4.469_444_3;
const CRASH_MIN_TANGENTIAL_SPEED: f32 = 6.704_166_9;
const CRASH_SIZE_SLOPE: f32 = 0.055_935_364;
const CRASH_INTERVAL_RANGE: f32 = 0.130_000_01;
const CRASH_INTERVAL_MIN: f32 = 0.02;
const CRASH_COUNT_RANGE: f32 = 150.0;
const CRASH_COUNT_BASE: f32 = 100.5;
/// Below this surface scale an effect is off (`KF_MIN_EFFECT_SCALE`).
pub const MIN_EFFECT_SCALE: f32 = 0.01;

/// A small xorshift generator (the console's is `CgsNumeric::Random`; only the distribution matters).
#[derive(Clone, Debug)]
pub struct Rng(u32);

impl Rng {
    pub fn new(seed: u32) -> Self {
        Self(seed.max(1))
    }
    /// 0 up to (not including) 1.
    pub fn float(&mut self) -> f32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 17;
        self.0 ^= self.0 << 5;
        (self.0 >> 8) as f32 / (1u32 << 24) as f32
    }
    fn range(&mut self, lo: f32, hi: f32) -> f32 {
        lo + (hi - lo) * self.float()
    }
}

/// `BurstAccumulator`: turns a steady "amount of sparks" into whole bursts at irregular intervals.
#[derive(Clone, Debug)]
pub struct BurstAccumulator {
    min: f32,
    max: f32,
    timeout: f32,
    size_threshold: f32,
    time_threshold: f32,
    current: f32,
}

impl BurstAccumulator {
    pub fn new(min: f32, max: f32, timeout: f32) -> Self {
        Self { min, max, timeout, size_threshold: min, time_threshold: 0.0, current: min }
    }

    /// The world-grinding burst shape (`ActiveRaceCarData::Construct`: 8, 150, 1 s).
    pub fn world_grinding() -> Self {
        Self::new(8.0, 150.0, 1.0)
    }

    /// Adds `amount` and returns how many sparks to throw now (0 for none).
    pub fn update(&mut self, amount: f32, time: f32, rng: &mut Rng) -> u32 {
        self.current += amount;
        if !(time < self.time_threshold) {
            self.current = self.max;
        }
        if self.current < self.size_threshold {
            return 0;
        }
        let r = rng.float();
        let range = self.max - self.min;
        self.time_threshold = self.timeout + time;
        let count = if self.current.is_finite() { self.current.max(0.0) as u32 } else { 0 };
        self.size_threshold = (range * r).mul_add(r, self.min);
        self.current -= count as f32;
        count
    }

    /// Where `count` sits between the smallest and the largest burst, 0..1 (`GetBurstSizeAsInterpolatorBetweenMinAndMax`).
    pub fn size_interpolant(&self, count: u32) -> f32 {
        ((count as f32 - self.min) / (self.max - self.min)).clamp(0.0, 1.0)
    }
}

/// One spark, evaluated analytically at draw time. The `w` lanes carry the post-bounce track.
#[derive(Clone, Copy, Debug)]
pub struct Spark {
    pub pos: Vec3,
    pub pos_w: f32,
    pub vel: Vec3,
    pub vel_w: f32,
    pub size: f32,
    pub birth: f32,
    /// Index into the array's four colours and lifetimes.
    pub variant: u8,
}

/// One spark array: its tuning and the live sparks.
#[derive(Clone, Debug)]
pub struct SparkArray {
    pub params: SparkParams,
    pub sparks: Vec<Spark>,
    counter: u32,
}

impl SparkArray {
    pub fn new(params: SparkParams) -> Self {
        Self { params, sparks: Vec::new(), counter: 0 }
    }

    /// `SparkArray::SpawnSpark`: solves up front when the spark reaches the plane `height_above_plane` below it, under
    /// the drag ramp and gravity, and stores the bounce state in the `w` lanes.
    pub fn spawn(&mut self, position: Vec3, velocity: Vec3, size: f32, birth: f32, height_above_plane: f32) {
        if self.sparks.len() >= MAX_SPARKS || !height_above_plane.is_finite() {
            return;
        }
        let p = &self.params;
        let (init, term, dur, g) = (p.drag_initial, p.drag_terminal, p.drag_duration, p.gravity);
        let delta = term - init;
        let vy = velocity.y;
        let half_g = g * 0.5;
        let ramp_a = (delta * vy) / (dur * 2.0) + half_g;
        let ramp_b = vy * init;
        let term_b = vy * term;
        let term_c = height_above_plane - (delta * vy * dur) * 0.5;
        let ramp_disc = ramp_b * ramp_b - 4.0 * (ramp_a * height_above_plane);
        let term_disc = term_b * term_b - 4.0 * (term_c * half_g);

        let (mut pos_w, mut vel_w) = (position.y, velocity.y);
        let mut solved = false;
        if ramp_disc >= 0.0 {
            let t = (-ramp_b - ramp_disc.sqrt()) / (ramp_a * 2.0);
            if !(t > dur) {
                let neg_bounce = -p.bounce;
                let scale_at = delta * t + dur * init;
                vel_w = vy * neg_bounce + (((neg_bounce - 1.0) * t) * dur * g) / scale_at;
                let dv = vy - vel_w;
                pos_w = position.y + (dv * t) * init + (((dv * delta) * t) * t) / (dur * 2.0);
                solved = true;
            }
        }
        if !solved && term_disc >= 0.0 {
            let t = (-term_b - term_disc.sqrt()) / (half_g * 2.0);
            if !(t < dur) {
                let neg_bounce = -p.bounce;
                let ramp_area = (delta * dur) * 0.5 - t * term;
                vel_w = (((neg_bounce - 1.0) / term) * t) * g + vy * neg_bounce;
                pos_w = position.y + ramp_area * (vel_w - vy);
            }
        }
        if !(pos_w.is_finite() && vel_w.is_finite()) {
            return;
        }
        let variant = (self.counter & 3) as u8;
        self.counter = self.counter.wrapping_add(1);
        self.sparks.push(Spark { pos: position, pos_w, vel: velocity, vel_w, size, birth, variant });
    }

    /// `CalculateSparkPosition`: the velocity is scaled by a factor that ramps from the initial to the terminal drag
    /// scale over `drag_duration`; the higher of the direct and the bounced vertical tracks wins.
    pub fn position_at(&self, s: &Spark, age: f32) -> Vec3 {
        let p = &self.params;
        let (lo, hi) = (age.min(p.drag_duration), age.max(p.drag_duration));
        let half_slope = (p.drag_terminal - p.drag_initial) / (p.drag_duration * 2.0);
        let ramp_area = p.drag_duration * p.drag_terminal;
        let scale = lo * p.drag_initial + hi * p.drag_terminal + lo * lo * half_slope - ramp_area;
        let fall = p.gravity * 0.5 * age * age;
        let y = (s.vel.y * scale + s.pos.y + fall).max(s.vel_w * scale + s.pos_w + fall);
        Vec3::new(s.vel.x * scale + s.pos.x, y, s.vel.z * scale + s.pos.z)
    }

    fn retire(&mut self, now: f32, window: f32) {
        let life = self.params.lifetimes;
        self.sparks.retain(|s| life[s.variant as usize & 3] + s.birth + window > now);
    }
}

/// One side of a shower controller's arguments (`SparkShowerArgs`).
#[derive(Clone, Copy, Debug)]
pub struct ShowerArgs {
    /// Lateral angle min/max, forward angle min/max (degrees).
    pub angles: [f32; 4],
    /// Spawn speed min/max, inherited velocity share min/max.
    pub speeds: [f32; 4],
    /// Spark size min/max, spawn radius along the normal, spawn radius across it.
    pub sizes: [f32; 4],
}

/// `SparkShowerController`: small and large arguments blended by the burst size.
#[derive(Clone, Copy, Debug)]
pub struct ShowerController {
    pub small: ShowerArgs,
    pub large: ShowerArgs,
    pub reflection: f32,
    pub speed_threshold: f32,
    pub array: SparkArrayId,
}

const fn args(angles: [f32; 4], speeds: [f32; 4], sizes: [f32; 4]) -> ShowerArgs {
    ShowerArgs { angles, speeds, sizes }
}

pub const WORLD_GRINDING: ShowerController = ShowerController {
    small: args([2.0, 15.0, -10.0, 5.0], [4.0, 6.0, 0.8, 1.2], [0.5, 1.25, 0.0, 0.1]),
    large: args([2.0, 15.0, -10.0, 5.0], [8.0, 12.0, 0.8, 1.2], [0.75, 1.75, 0.0, 0.6]),
    reflection: 0.9,
    speed_threshold: 44.694_443,
    array: SparkArrayId::GrindingWorld,
};

pub const VEHICLE_GRINDING: ShowerController = ShowerController {
    small: args([-15.0, 15.0, -10.0, 5.0], [4.0, 6.0, 0.8, 1.2], [0.5, 1.25, 0.1, 0.1]),
    large: args([-15.0, 15.0, -10.0, 5.0], [8.0, 12.0, 0.8, 1.2], [0.75, 1.75, 0.1, 0.3]),
    reflection: 0.0,
    speed_threshold: 44.694_443,
    array: SparkArrayId::GrindingRaceCars,
};

pub const CRASHING: ShowerController = ShowerController {
    small: args([2.0, 10.0, -180.0, 180.0], [5.0, 12.0, 0.6, 1.0], [0.5, 1.25, 0.0, 0.1]),
    large: args([2.0, 15.0, -180.0, 180.0], [8.0, 20.0, 0.6, 1.2], [0.75, 1.75, 0.0, 0.2]),
    reflection: 2.0,
    speed_threshold: 44.694_443,
    array: SparkArrayId::Crashing,
};

/// The Showtime bounce's shower (`gSparkShowerControllerShowtimeBounce`): a wide crash-bank burst.
pub const SHOWTIME_BOUNCE: ShowerController = ShowerController {
    small: args([-45.0, 45.0, -45.0, 45.0], [8.0, 16.0, 0.8, 1.2], [0.5, 1.25, 0.1, 0.1]),
    large: args([-80.0, 80.0, -80.0, 80.0], [8.0, 32.0, 0.8, 1.2], [0.75, 1.75, 0.5, 0.5]),
    reflection: 0.0,
    speed_threshold: 44.694_443,
    array: SparkArrayId::Crashing,
};

/// The jump-landing spark shower (`gSparkShowerControllerJumpSparks`): world-grinding sparks thrown backwards.
pub const JUMP_SPARKS: ShowerController = ShowerController {
    small: args([2.0, 10.0, 150.0, 210.0], [5.0, 12.0, 0.8, 1.2], [0.5, 1.25, 0.0, 0.2]),
    large: args([2.0, 15.0, 140.0, 220.0], [8.0, 20.0, 0.8, 1.2], [0.75, 1.75, 0.0, 0.3]),
    reflection: 2.0,
    speed_threshold: 44.694_443,
    array: SparkArrayId::GrindingWorld,
};

fn lerp_lanes(small: [f32; 4], large: [f32; 4], size: f32) -> [f32; 4] {
    std::array::from_fn(|i| (large[i] - small[i]).mul_add(size, small[i]))
}

/// The frame a shower is thrown in: x the contact normal, y and z across it, `origin` the contact point.
#[derive(Clone, Copy, Debug)]
pub struct ShowerFrame {
    pub x: Vec3,
    pub y: Vec3,
    pub z: Vec3,
    pub origin: Vec3,
}

/// A camera snapshot of the motion-blur ring: where the camera was and which way it faced.
#[derive(Clone, Copy, Debug)]
pub struct CameraFrame {
    pub time: f32,
    pub eye: Vec3,
    /// World to view rotation (rows: right, up, forward).
    pub rot: Mat3,
}

/// A spark drawn as a strip: pairs of edge points (world space) with the texture coordinate along the streak.
#[derive(Clone, Debug)]
pub struct Ribbon {
    pub colour: [u8; 4],
    pub edges: Vec<(Vec3, Vec3, f32)>,
}

/// The whole spark system: four arrays, the producers' timers and the camera ring.
#[derive(Clone, Debug)]
pub struct SparkSystem {
    pub arrays: [SparkArray; 4],
    pub rng: Rng,
    pub time: f32,
    world_burst: BurstAccumulator,
    vehicle_burst: BurstAccumulator,
    crash_timer: f32,
    ring: Vec<CameraFrame>,
}

impl SparkSystem {
    pub fn new(params: [SparkParams; 4], seed: u32) -> Self {
        Self {
            arrays: params.map(SparkArray::new),
            rng: Rng::new(seed),
            time: 0.0,
            world_burst: BurstAccumulator::world_grinding(),
            vehicle_burst: BurstAccumulator::world_grinding(),
            crash_timer: 0.0,
            ring: Vec::new(),
        }
    }

    /// Records where the camera is for the frame at the current time (call once per drawn frame, after `update`).
    pub fn record_camera(&mut self, eye: Vec3, rot: Mat3) {
        if self.ring.first().is_some_and(|f| f.time >= self.time) {
            self.ring[0].eye = eye;
            self.ring[0].rot = rot;
            return;
        }
        self.ring.insert(0, CameraFrame { time: self.time, eye, rot });
        self.ring.truncate(MAX_BLUR_FRAMES);
    }

    /// Advances the clock and the producers' timers by `dt` and drops the dead sparks.
    pub fn update(&mut self, dt: f32) {
        self.time += dt;
        self.crash_timer -= dt;
        let now = self.time;
        for a in &mut self.arrays {
            let window = a.params.motion_blur_time;
            a.retire(now, window);
        }
    }

    pub fn live(&self) -> usize {
        self.arrays.iter().map(|a| a.sparks.len()).sum()
    }

    pub fn clear(&mut self) {
        for a in &mut self.arrays {
            a.sparks.clear();
        }
    }

    /// `DoSparkShower` + `HandleSpawnSparkShowerFromPointEvent`: throws `count` sparks from `frame`.
    pub fn shower(&mut self, c: &ShowerController, size: f32, frame: ShowerFrame, inherit: Vec3, ground_y: f32, count: u32) {
        if count == 0 {
            return;
        }
        let ang = lerp_lanes(c.small.angles, c.large.angles, size).map(|a| a * DEG_TO_RAD);
        let spd = lerp_lanes(c.small.speeds, c.large.speeds, size);
        let siz = lerp_lanes(c.small.sizes, c.large.sizes, size);
        let speed_scale = (inherit.length() / c.speed_threshold).min(1.0);
        let dir_min = [ang[0], ang[2], spd[0] * speed_scale, spd[2]];
        let dir_max = [ang[1], ang[3], spd[1] * speed_scale, spd[3]];
        let off_min = [-siz[2], -siz[3], -siz[3], siz[0]];
        let off_max = [siz[2], siz[3], siz[3], siz[1]];
        let reflect = frame.x * (c.reflection * 2.0);
        let step = SPAWN_WINDOW / count as f32;
        let mut birth = self.time;
        let array = &mut self.arrays[c.array as usize];
        for _ in 0..count {
            let d: [f32; 4] = std::array::from_fn(|i| self.rng.range(dir_min[i], dir_max[i]));
            let o: [f32; 4] = std::array::from_fn(|i| self.rng.range(off_min[i], off_max[i]));
            let (sin_l, cos_l) = d[0].sin_cos();
            let (sin_f, cos_f) = d[1].sin_cos();
            let across = frame.x * sin_l + frame.y * cos_l;
            let direction = across * cos_f + frame.z * sin_f;
            let launch = direction * d[2] + inherit * d[3];
            let into = launch.dot(frame.x).min(0.0);
            let velocity = launch - reflect * into;
            let position = frame.origin + frame.x * o[0] + frame.y * o[1] + frame.z * o[2];
            array.spawn(position, velocity, o[3], birth, position.y - ground_y);
            birth -= step;
        }
    }

    /// A car not crashing grinds against the world (an underbody or body scrape on the road, a wall slide): the
    /// world-grinding shower of `ProcessRaceCarContacts`. `surface_scale` is the surface's grinding scale.
    pub fn world_grinding(&mut self, dt: f32, point: Vec3, normal: Vec3, car_velocity: Vec3, surface_scale: f32, ground_y: f32) {
        let speed = car_velocity.length();
        if !(surface_scale > MIN_EFFECT_SCALE) || speed < GRINDING_MIN_SPEED {
            return;
        }
        let wobble = (self.time * GRINDING_WOBBLE_FREQUENCY).cos();
        let rate = wobble.mul_add(GRINDING_WOBBLE_AMPLITUDE, GRINDING_WOBBLE_CENTRE);
        let count = self.world_burst.update(((speed * dt) * rate) * surface_scale, self.time, &mut self.rng);
        if count == 0 {
            return;
        }
        let t = self.world_burst.size_interpolant(count);
        let size = t * t * t;
        let cross_y = normal.cross(Vec3::Y);
        let cross_x = normal.cross(Vec3::X);
        let across = if cross_y.dot(cross_y) >= 1.0e-6 { cross_y } else { cross_x }.normalize_or_zero();
        let frame = ShowerFrame {
            x: normal,
            y: across.cross(normal),
            z: if across.dot(car_velocity) >= 0.0 { across } else { -across },
            origin: point,
        };
        self.shower(&WORLD_GRINDING, size, frame, car_velocity, ground_y, count);
    }

    /// `FireJumpSparks`: one shower off a point of the rear axle as the car lands, while the surface throws sparks.
    pub fn jump_sparks(&mut self, dt: f32, point: Vec3, normal: Vec3, car_velocity: Vec3, spark_scale: f32, ground_y: f32) {
        if spark_scale < MIN_EFFECT_SCALE {
            return;
        }
        let along = car_velocity - normal * normal.dot(car_velocity);
        let speed = along.length();
        if !(speed > GRINDING_MIN_SPEED) {
            return;
        }
        let t = self.rng.float();
        let count = ((t * 40.0 + 50.5) * speed * dt) as u32;
        let y = along / speed;
        let frame = ShowerFrame { x: normal, y, z: normal.cross(y), origin: point };
        self.shower(&JUMP_SPARKS, t * t, frame, along, ground_y, count);
    }

    /// `HandleVehicleVehicleSparks`: two cars grinding against each other, framed on the horizontal part of their mean
    /// velocity. Uses its own burst accumulator.
    pub fn vehicle_grinding(&mut self, dt: f32, point: Vec3, car_velocity: Vec3, other_velocity: Vec3, ground_y: f32) {
        let speed = car_velocity.length();
        if speed < GRINDING_MIN_SPEED {
            return;
        }
        let wobble = (self.time * GRINDING_WOBBLE_FREQUENCY).cos();
        let rate = wobble.mul_add(GRINDING_WOBBLE_AMPLITUDE, GRINDING_WOBBLE_CENTRE);
        let count = self.vehicle_burst.update((rate * speed) * dt, self.time, &mut self.rng);
        if count == 0 {
            return;
        }
        let mean = (car_velocity + other_velocity) * 0.5;
        let horizontal = Vec3::new(mean.x, 0.0, mean.z);
        let t = self.vehicle_burst.size_interpolant(count);
        let size = t * t * t;
        let hat = horizontal.normalize_or_zero();
        // the console's own frame: its x row is (h.z, 0, h.x), not a cross product
        let frame = ShowerFrame { x: Vec3::new(hat.z, 0.0, hat.x), y: Vec3::Y, z: hat, origin: point };
        self.shower(&VEHICLE_GRINDING, size, frame, mean, ground_y, count);
    }

    /// A crashing car's contact: the crash shower, while the surface throws sparks and the slide is fast enough.
    pub fn crash_contact(&mut self, point: Vec3, normal: Vec3, car_velocity: Vec3, sparks_enabled: bool, surface_scale: f32, ground_y: f32) {
        let tangential = car_velocity - normal * normal.dot(car_velocity);
        let speed = tangential.length();
        if !sparks_enabled || speed <= CRASH_MIN_TANGENTIAL_SPEED || surface_scale < MIN_EFFECT_SCALE || self.crash_timer > 0.0 {
            return;
        }
        let ramp = ((speed - GRINDING_MIN_SPEED) * CRASH_SIZE_SLOPE).clamp(0.0, 1.0);
        self.crash_timer = self.rng.float().mul_add(CRASH_INTERVAL_RANGE, CRASH_INTERVAL_MIN);
        let size = (ramp * (self.rng.float() + 1.0)) * 0.5;
        let count = size.mul_add(CRASH_COUNT_RANGE, CRASH_COUNT_BASE) as u32;
        let along = tangential / speed;
        let frame = ShowerFrame { x: normal, y: along, z: normal.cross(along), origin: point };
        self.shower(&CRASHING, size * size, frame, tangential, ground_y, count);
    }

    /// The streaks to draw this frame, built from the camera ring like `RenderBank`. `white_level` scales the colours'
    /// rgb; `blur_scale` (0..1) is the quality dial the window is scaled by.
    pub fn ribbons(&self, white_level: f32, blur_scale: f32) -> Vec<Ribbon> {
        let mut out = Vec::new();
        let Some(newest) = self.ring.first() else { return out };
        for array in &self.arrays {
            let p = &array.params;
            let window = p.motion_blur_time * (blur_scale * 0.875 + 0.125);
            if window <= 0.0 {
                continue;
            }
            // The frames inside the blur window.
            let mut last = 0;
            while last + 1 < self.ring.len()
                && last < MAX_BLUR_FRAMES - 1
                && newest.time - self.ring[last].time < window
                && self.ring[last].time != self.ring[last + 1].time
            {
                last += 1;
            }
            if last == 0 {
                continue;
            }
            let frames = &self.ring[..=last];
            let colours: [[u8; 4]; 4] = std::array::from_fn(|i| {
                let c = p.colours[i];
                let k = [white_level, white_level, white_level, 1.0];
                std::array::from_fn(|j| (c[j] * k[j] * 255.9).clamp(0.0, 255.9) as u8)
            });
            for s in &array.sparks {
                let life = p.lifetimes[s.variant as usize & 3];
                if s.birth > newest.time || life + s.birth + window <= newest.time {
                    continue;
                }
                // One sample per ring frame, relative to that frame's camera.
                let pts: Vec<(Vec3, f32)> = frames
                    .iter()
                    .map(|f| {
                        let age = f.time - s.birth;
                        (f.rot * (array.position_at(s, age) - f.eye), age)
                    })
                    .collect();
                let n = pts.len();
                let tangents: Vec<Vec3> = (0..n)
                    .map(|i| {
                        let raw = if i == 0 {
                            pts[1].0 - pts[0].0
                        } else if i + 1 == n {
                            pts[i].0 - pts[i - 1].0
                        } else {
                            pts[i + 1].0 - pts[i - 1].0
                        };
                        // The ribbon's width direction: normalize(position x tangent).
                        let cross = pts[i].0.cross(raw);
                        if cross.abs().max_element() > 1.192_092_9e-7 && cross.length_squared() > 0.0 {
                            cross.normalize()
                        } else {
                            raw
                        }
                    })
                    .collect();
                let half = s.size * p.radius;
                let mut edges: Vec<(Vec3, Vec3, f32)> = Vec::new();
                for (i, (pos, age)) in pts.iter().enumerate() {
                    if *age >= life || *age <= 0.0 {
                        continue;
                    }
                    let u = (newest.time - frames[i].time) / window;
                    edges.push((*pos + tangents[i] * half, *pos - tangents[i] * half, u));
                }
                if edges.len() < 2 {
                    continue;
                }
                // Clip the tail back to u == 1.
                let l = edges.len() - 1;
                let (a0, b0, u0) = edges[l - 1];
                let (a1, b1, u1) = edges[l];
                let t = ((1.0 - u0) / (u1 - u0)).min(1.0);
                edges[l] = (a0 + (a1 - a0) * t, b0 + (b1 - b0) * t, u1.min(1.0));
                // Back to world through the newest camera, as the console draws view-space points with its newest projection.
                let back = newest.rot.transpose();
                for e in &mut edges {
                    e.0 = back * e.0 + newest.eye;
                    e.1 = back * e.1 + newest.eye;
                }
                out.push(Ribbon { colour: colours[s.variant as usize & 3], edges });
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn params() -> SparkParams {
        SparkParams::default()
    }

    #[test]
    fn a_spark_above_the_plane_bounces_and_never_sinks_through_it() {
        let mut a = SparkArray::new(params());
        a.spawn(Vec3::new(0.0, 0.3, 0.0), Vec3::new(2.0, 3.0, 0.0), 1.0, 0.0, 0.3);
        let s = a.sparks[0];
        assert!(s.vel_w < 0.0 || s.pos_w != s.pos.y, "a bounce was solved");
        // Within a spark's life (0.3 s at most): the console models exactly one bounce.
        let mut lowest = f32::MAX;
        for k in 0..=18 {
            lowest = lowest.min(a.position_at(&s, k as f32 / 60.0).y);
        }
        assert!(lowest > -0.02, "lowest {lowest}");
    }

    #[test]
    fn position_at_age_zero_is_the_spawn_point() {
        let mut a = SparkArray::new(params());
        a.spawn(Vec3::new(1.0, 2.0, 3.0), Vec3::new(1.0, 1.0, 1.0), 1.0, 0.0, 2.0);
        let p = a.position_at(&a.sparks[0], 0.0);
        assert!((p - Vec3::new(1.0, 2.0, 3.0)).length() < 1e-5, "{p:?}");
    }

    #[test]
    fn grinding_needs_speed_and_a_surface_that_sparks() {
        let mut s = SparkSystem::new([params(), params(), params(), params()], 7);
        for _ in 0..600 {
            s.update(1.0 / 60.0);
            s.world_grinding(1.0 / 60.0, Vec3::ZERO, Vec3::Y, Vec3::new(2.0, 0.0, 0.0), 1.0, 0.0);
            s.world_grinding(1.0 / 60.0, Vec3::ZERO, Vec3::Y, Vec3::new(30.0, 0.0, 0.0), 0.0, 0.0);
        }
        assert_eq!(s.live(), 0, "too slow, or a surface without sparks");
        let mut thrown = 0;
        for _ in 0..600 {
            s.update(1.0 / 60.0);
            s.world_grinding(1.0 / 60.0, Vec3::ZERO, Vec3::Y, Vec3::new(30.0, 0.0, 0.0), 1.0, 0.0);
            thrown = thrown.max(s.live());
        }
        assert!(thrown > 5, "{thrown}");
    }

    #[test]
    fn a_sustained_scrape_keeps_sparks_in_the_air() {
        let mut s = SparkSystem::new([params(), params(), params(), params()], 0xC0FFEE);
        let mut empty = 0;
        for step in 0..90 {
            s.update(1.0 / 60.0);
            s.world_grinding(1.0 / 60.0, Vec3::new(0.0, 1.0, 0.0), Vec3::Y, Vec3::new(0.0, 0.0, 30.0), 1.0, 1.0);
            if step > 20 && s.live() == 0 {
                empty += 1;
            }
        }
        assert!(empty < 5, "{empty} empty steps of 70");
    }

    #[test]
    fn burst_accumulator_throws_whole_sparks() {
        let mut b = BurstAccumulator::world_grinding();
        let mut r = Rng::new(3);
        let n = b.update(40.0, 1.0, &mut r);
        assert!(n >= 40, "{n}");
        assert!(b.update(0.5, 1.1, &mut r) == 0);
    }

    #[test]
    fn a_fresh_spark_makes_a_ribbon_from_the_camera_ring() {
        let mut s = SparkSystem::new([params(), params(), params(), params()], 5);
        let eye = Vec3::new(0.0, 1.0, 4.0);
        for _ in 0..3 {
            s.update(1.0 / 120.0);
            s.record_camera(eye, Mat3::IDENTITY);
        }
        s.arrays[0].spawn(Vec3::ZERO, Vec3::new(5.0, 2.0, 0.0), 1.0, s.time - 0.01, 0.2);
        for _ in 0..2 {
            s.update(1.0 / 120.0);
            s.record_camera(eye, Mat3::IDENTITY);
        }
        let r = s.ribbons(1.0, 1.0);
        assert!(!r.is_empty());
        assert!(r[0].edges.iter().all(|e| (e.0 - e.1).length() > 0.0));
    }
}
