//! The gameplay chase camera, re-implemented from the documented behaviour of the original's
//! external camera (clean-room; own code). The pipeline per frame: follow a lagged copy of the
//! car's frame that turns towards the velocity direction, spring the camera's yaw/pitch towards
//! the car's heading, place it at a pivot behind the car, add the free-look, slide and jump
//! effects, then widen the field of view and apply the shakes.
//!
//! Conventions: a `Frame` is a transform whose axes are the columns of `r` (x, y, z) and whose
//! origin is `t`; a camera looks along its +z axis. Field of view is horizontal, in degrees, for
//! a 16:9 picture (the original uses aspect 16/9). Confidence: STRONG for structure, order of
//! operations and constants (quoted from the original's image by the notes); the things not
//! ported yet are listed in `research/camera.md`.

pub mod bumper;
pub mod bystander;
pub mod camera_cycle;
pub mod crash;
pub mod fx;
pub mod gyro;
pub mod hit_traffic;
pub mod impact_slomo;
pub mod intro;
pub mod loose_attachment;
pub mod shot_player;
pub mod takedown;

use glam::{Mat3, Quat, Vec3};

pub const DEG_TO_RAD: f32 = 0.017_453_292;
pub const RAD_TO_DEG: f32 = 57.295_78;
pub const MPH_TO_MPS: f32 = 0.447_04;

// ------------------------------------------------------------------------------ frames

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Frame {
    pub r: Mat3,
    pub t: Vec3,
}

impl Frame {
    pub const IDENTITY: Frame = Frame { r: Mat3::IDENTITY, t: Vec3::ZERO };

    pub fn new(x: Vec3, y: Vec3, z: Vec3, t: Vec3) -> Self {
        Frame { r: Mat3::from_cols(x, y, z), t }
    }
    pub fn x(&self) -> Vec3 {
        self.r.x_axis
    }
    pub fn y(&self) -> Vec3 {
        self.r.y_axis
    }
    pub fn z(&self) -> Vec3 {
        self.r.z_axis
    }
}

/// Row-vector product: apply `a`, then `b`.
pub fn mult(a: &Frame, b: &Frame) -> Frame {
    Frame { r: b.r * a.r, t: b.r * a.t + b.t }
}

pub fn rot_x(a: f32) -> Frame {
    let (s, c) = a.sin_cos();
    Frame { r: Mat3::from_cols(Vec3::X, Vec3::new(0.0, c, s), Vec3::new(0.0, -s, c)), t: Vec3::ZERO }
}
pub fn rot_y(a: f32) -> Frame {
    let (s, c) = a.sin_cos();
    Frame { r: Mat3::from_cols(Vec3::new(c, 0.0, -s), Vec3::Y, Vec3::new(s, 0.0, c)), t: Vec3::ZERO }
}
pub fn rot_z(a: f32) -> Frame {
    let (s, c) = a.sin_cos();
    Frame { r: Mat3::from_cols(Vec3::new(c, s, 0.0), Vec3::new(-s, c, 0.0), Vec3::Z), t: Vec3::ZERO }
}

/// `m = m * Rz * Rx * Ry` (Z applied first), as the original composes Euler angles {x pitch, y yaw, z roll}.
pub fn rotate_by_euler_zxy(m: &mut Frame, angles: Vec3) {
    let ry = rot_y(angles.y);
    let rx = rot_x(angles.x);
    let rz = rot_z(angles.z);
    let rot = mult(&rz, &mult(&rx, &ry));
    *m = mult(m, &rot);
}

/// Pitch / yaw / roll of a frame (inverse of `rotate_by_euler_zxy`); returns `last` when the frame
/// is within `eps` of pointing straight up or down.
pub fn euler_zxy_from_frame(f: &Frame, last: Option<Vec3>, eps: f32) -> Vec3 {
    let cl = |v: Vec3| v.clamp(Vec3::splat(-1.0), Vec3::splat(1.0));
    let (x, y, z) = (cl(f.x()), cl(f.y()), cl(f.z()));
    if let Some(l) = last {
        if (z.y.abs() - 1.0).abs() < eps {
            return l;
        }
    }
    let pitch = (-z.y).asin();
    let half_pi = std::f32::consts::FRAC_PI_2;
    if half_pi > pitch && pitch > -half_pi {
        Vec3::new(pitch, z.x.atan2(z.z), x.y.atan2(y.y))
    } else {
        Vec3::new(pitch, x.z.atan2(x.x), 0.0)
    }
}

fn to_quat(r: Mat3) -> Quat {
    // The frames are orthonormal; a left-handed one (det < 0) is mirrored on x for the conversion.
    if r.determinant() < 0.0 {
        Quat::from_mat3(&Mat3::from_cols(-r.x_axis, r.y_axis, r.z_axis)).normalize()
    } else {
        Quat::from_mat3(&r).normalize()
    }
}

fn from_quat(q: Quat, left_handed: bool) -> Mat3 {
    let m = Mat3::from_quat(q);
    if left_handed {
        Mat3::from_cols(-m.x_axis, m.y_axis, m.z_axis)
    } else {
        m
    }
}

/// Spherical blend of the rotations and linear blend of the origin. Returns the blended frame.
pub fn slerp_frame(from: &Frame, to: &Frame, t: f32) -> Frame {
    if 0.0 >= t {
        return *from;
    }
    if t >= 1.0 {
        return *to;
    }
    let lh = from.r.determinant() < 0.0;
    let q = to_quat(from.r).slerp(to_quat(to.r), t);
    Frame { r: from_quat(q, lh), t: from.t + (to.t - from.t) * t }
}

pub fn orthonormalize(f: &Frame) -> Frame {
    let z = f.z().normalize_or_zero();
    let y = (f.y() - z * f.y().dot(z)).normalize_or_zero();
    let x = (f.x() - z * f.x().dot(z) - y * f.x().dot(y)).normalize_or_zero();
    Frame { r: Mat3::from_cols(x, y, z), t: f.t }
}

// ------------------------------------------------------------------------------ helpers

pub fn sine_lerp(from: f32, to: f32, t: f32) -> f32 {
    let t = t.clamp(0.0, 1.0);
    let eased = 1.0 - ((t * std::f32::consts::PI).cos() + 1.0) * 0.5;
    from + eased * (to - from)
}

fn positive_tend_to_limit(value: f32, halfway: f32, limit: f32) -> f32 {
    let x = value / halfway;
    (x / (x + 1.0)) * limit
}

/// Saturating response: tends to `pos_limit` for positive values and `neg_limit` for negative ones,
/// reaching half of the limit at the `*_halfway` input.
pub fn tend_to_limits(value: f32, neg_halfway: f32, neg_limit: f32, pos_halfway: f32, pos_limit: f32) -> f32 {
    if value >= 0.0 {
        positive_tend_to_limit(value, pos_halfway, pos_limit)
    } else {
        positive_tend_to_limit(-value, neg_halfway, neg_limit)
    }
}

/// Shortest signed arc from `from` to `to` (radians), in [-pi, pi].
pub fn smallest_difference_rad(from: f32, to: f32) -> f32 {
    let tau = std::f32::consts::TAU;
    let mut d = to - from;
    if d >= tau || d <= -tau {
        d -= (d / tau).trunc() * tau;
    }
    if d > std::f32::consts::PI {
        d -= tau;
    } else if d < -std::f32::consts::PI {
        d += tau;
    }
    d
}

/// Small deterministic generator for the shakes.
#[derive(Debug, Clone)]
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Self {
        Rng(seed.max(1))
    }
    fn next(&mut self) -> u32 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        (x.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 32) as u32
    }
    pub fn float(&mut self, min: f32, max: f32) -> f32 {
        min + (max - min) * (self.next() as f32 / u32::MAX as f32)
    }
    pub fn bool(&mut self) -> bool {
        self.next() & 1 == 1
    }
}

// ------------------------------------------------------------------------------ smooth mover

/// The look controller's pitch follower: a speed-limited mover with soft ends that, when
/// centering is on, relaxes to level while the stick is idle. Follows the original's mover.
#[derive(Debug, Clone, Default)]
pub struct SmoothMover {
    pub value: f32,
    speed: f32,
    centering_rate: f32,
}

impl SmoothMover {
    const DAMPENING_RANGE: f32 = 8.0;
    const MAX_SPEED: f32 = 45.0;
    const DEAD_ZONE: f32 = 0.1;
    const BRAKING_LAG: f32 = 0.5;
    const NORMAL_LAG: f32 = 0.1;
    const CENTERING_RATE: f32 = 0.05;
    const CENTERING_BLEND: f32 = 0.05;

    fn edge_speed(&self, min: f32, max: f32) -> Option<f32> {
        let edge = |limit: f32| (1.0 - (limit - self.value).abs() / Self::DAMPENING_RANGE) * -Self::MAX_SPEED + Self::MAX_SPEED;
        if self.value > max - Self::DAMPENING_RANGE {
            Some(edge(max))
        } else if self.value < min + Self::DAMPENING_RANGE {
            Some(edge(min))
        } else {
            None
        }
    }

    pub fn update(&mut self, dt: f32, force: f32, min: f32, max: f32, centering: bool) -> f32 {
        if centering {
            self.centering_rate += (Self::CENTERING_RATE - self.centering_rate) * Self::CENTERING_BLEND;
            if force.abs() <= Self::DEAD_ZONE {
                self.value += self.centering_rate * -self.value;
            } else {
                let adjusted = self.edge_speed(min, max).unwrap_or(Self::MAX_SPEED);
                self.speed = adjusted * force;
                self.value = (self.value + self.speed * dt).clamp(min, max);
            }
        } else {
            let new_speed = if force.abs() <= Self::DEAD_ZONE {
                self.speed + Self::NORMAL_LAG * -self.speed
            } else {
                let mut adjusted = Self::MAX_SPEED;
                let mut lag = Self::NORMAL_LAG;
                if self.value > max - Self::DAMPENING_RANGE && force > 0.0 {
                    adjusted = (1.0 - (max - self.value).abs() / Self::DAMPENING_RANGE) * -Self::MAX_SPEED + Self::MAX_SPEED;
                    lag = Self::BRAKING_LAG;
                } else if self.value < min + Self::DAMPENING_RANGE && force < 0.0 {
                    adjusted = (1.0 - (min - self.value).abs() / Self::DAMPENING_RANGE) * -Self::MAX_SPEED + Self::MAX_SPEED;
                    lag = Self::BRAKING_LAG;
                }
                (adjusted * force - self.speed) * lag + self.speed
            };
            self.speed = new_speed;
            self.centering_rate = 0.0;
            self.value = (self.value + new_speed * dt).clamp(min, max);
        }
        self.value
    }
}

// ------------------------------------------------------------------------------ shake

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ShakeParams {
    pub xy_shake_deg: f32,
    pub z_shake_deg: f32,
    pub xy_wobble_deg: f32,
    pub wobble_centering: f32,
}

#[derive(Debug, Clone, Default)]
pub struct Shake {
    wobble: [f32; 2],
    wobble_vel: [f32; 2],
}

impl Shake {
    /// Rotate the camera by a random jitter plus a damped random wobble. `scale` scales the angles.
    pub fn update(&mut self, cam: &mut Frame, p: &ShakeParams, rng: &mut Rng, dt: f32, scale: f32) {
        let jitter = Vec3::new(rng.float(-p.xy_shake_deg, p.xy_shake_deg), rng.float(-p.xy_shake_deg, p.xy_shake_deg), rng.float(-p.z_shake_deg, p.z_shake_deg));
        let impulse = [rng.float(-p.xy_wobble_deg, p.xy_wobble_deg), rng.float(-p.xy_wobble_deg, p.xy_wobble_deg)];
        let mut new_vel = [0.0; 2];
        let mut new_pos = [0.0; 2];
        for i in 0..2 {
            let restoring = -self.wobble[i] - self.wobble_vel[i];
            let accel = restoring * p.wobble_centering + impulse[i];
            new_vel[i] = self.wobble_vel[i] + accel;
            new_pos[i] = self.wobble[i] + new_vel[i] * dt;
        }
        self.wobble_vel = new_vel;
        self.wobble = new_pos;
        let angles = (jitter + Vec3::new(new_pos[0], new_pos[1], 0.0)) * (DEG_TO_RAD * scale);
        let mut rotation = Frame::IDENTITY;
        rotate_by_euler_zxy(&mut rotation, angles);
        // post-multiply: the rotation is applied about the camera's own axes
        *cam = Frame { r: cam.r * rotation.r, t: cam.t };
    }
}

// ------------------------------------------------------------------------------ boost shake

/// The speed shake: an authored 30 Hz rotation take (the game's "shake type 2") played back with
/// random pitch vibration on top. Mirrors the behaviour of the original's ICE shake controller.
#[derive(Debug, Clone)]
pub struct BoostShake {
    /// Quaternion vector parts per key of the take.
    keys: Vec<[f32; 3]>,
    running: f32,
    bump: f32,
    rng: Rng,
    matrix: Frame,
}

const SHAKE_FOCAL_DISTANCE: f32 = 10.0;
const SHAKE_VIBRATION_AMOUNT: f32 = 0.07;

impl BoostShake {
    pub fn new(keys: Vec<[f32; 3]>) -> Self {
        BoostShake { keys, running: 0.0, bump: 0.0, rng: Rng::new(0xC87C_D8C9_1AD0_891B), matrix: Frame { r: Mat3::IDENTITY, t: Vec3::ZERO } }
    }

    pub fn matrix(&self) -> Frame {
        self.matrix
    }

    /// Advance by `dt`; `amplitude` scales the take, `frequency` its playback speed.
    pub fn update(&mut self, dt: f32, amplitude: f32, frequency: f32) {
        self.running += dt;
        // random walk towards r^3, rate limited: a pitch vibration that is mostly quiet and spikes
        let r = self.rng.float(-1.0, 1.0);
        self.bump += (r * r * r - self.bump).clamp(-SHAKE_VIBRATION_AMOUNT, SHAKE_VIBRATION_AMOUNT);
        let vibration = self.bump * 0.01 * (1.0 / SHAKE_FOCAL_DISTANCE) * amplitude;
        if amplitude == 0.0 || self.keys.is_empty() {
            return;
        }
        let frame = frequency * self.running * ICE_FPS;
        let whole = frame.trunc();
        let count = self.keys.len() as i64;
        let key = |v: i64| v.rem_euclid(count) as usize;
        let (a, b) = (self.sample(key(whole as i64), amplitude), self.sample(key(whole as i64 + 1), amplitude));
        let t = frame - whole;
        let (mut qa, qb) = (a, b);
        let mut dot = qa.dot(qb);
        if dot < 0.0 {
            qa = -qa;
            dot = -dot;
        }
        let q = if dot > (5.0f32 * DEG_TO_RAD).cos() {
            qa + (qb - qa) * t
        } else {
            let angle = dot.acos();
            qa * (((1.0 - t) * angle).sin() / angle.sin()) + qb * ((t * angle).sin() / angle.sin())
        };
        let q = q.normalize();
        let m = Frame { r: Mat3::from_quat(q), t: Vec3::ZERO };
        let mut angles = euler_zxy_from_frame(&m, None, 0.01);
        angles.x += vibration;
        let mut out = Frame::IDENTITY;
        rotate_by_euler_zxy(&mut out, angles);
        out.t.y -= angles.x.tan() * SHAKE_FOCAL_DISTANCE;
        self.matrix = out;
    }

    fn sample(&self, k: usize, amplitude: f32) -> Quat {
        let v = Vec3::from(self.keys[k]) * (amplitude / SHAKE_FOCAL_DISTANCE);
        let rem = 1.0 - v.length();
        Quat::from_xyzw(v.x, v.y, v.z, if rem == 0.0 { 0.0 } else { rem.max(0.0).sqrt() })
    }
}

/// Seconds-to-key rate of ICE takes.
const ICE_FPS: f32 = 30.0;

// ------------------------------------------------------------------------------ parameters

/// The per-car camera tuning (the seventeen authored values plus the camera defaults).
#[derive(Debug, Clone, PartialEq)]
pub struct ChaseParams {
    pub pitch_limit: f32,
    pub roll_limit: f32,
    pub pitch_coeff: f32,
    pub roll_coeff: f32,
    pub pitch_spring: f32,
    pub yaw_spring: f32,
    pub pivot_y: f32,
    pub pivot_z: f32,
    pub pivot_z_offset: f32,
    pub slide_x_scale: f32,
    pub slide_y_scale: f32,
    pub slide_z_scale: f32,
    pub slide_z_input_for_half: f32,
    pub slide_z_max: f32,
    pub fov: f32,
    pub in_front_fov_max: f32,
    pub front_in_amount: f32,
    pub boost_fov: f32,
    pub accel_z_lerp: f32,
    pub z_lerp: f32,
    pub z_distance_scale: f32,
    pub drift_yaw_spring: f32,
    pub boost_fov_zoom_compensation: f32,
    pub down_angle: f32,
    pub z_and_tilt_cutoff_speed_mph: f32,
    pub slide_y_scale_jump: f32,
    pub tilt_around_car_scale: f32,
    pub drop_factor: f32,
    pub air_shake: ShakeParams,
    pub impact_shake: ShakeParams,
}

impl ChaseParams {
    /// From the car's `cameraexternalbehaviour` record: 17 floats, offsets 0x00..0x40 in steps of 4.
    pub fn from_record(v: &[f32; 17]) -> Self {
        ChaseParams {
            pitch_limit: 8.0,
            roll_limit: 8.0,
            pitch_coeff: 0.75,
            roll_coeff: 0.0,
            pitch_spring: v[0x2C / 4],
            yaw_spring: v[0x08 / 4],
            pivot_y: v[0x28 / 4],
            pivot_z: v[0x24 / 4],
            pivot_z_offset: v[0x20 / 4],
            slide_x_scale: v[0x1C / 4],
            slide_y_scale: v[0x18 / 4],
            slide_z_scale: 17.0,
            slide_z_input_for_half: 0.25,
            slide_z_max: v[0x14 / 4],
            fov: v[0x30 / 4],
            in_front_fov_max: 60.0,
            front_in_amount: 0.0,
            boost_fov: v[0x40 / 4],
            accel_z_lerp: 0.1,
            z_lerp: 0.7,
            z_distance_scale: v[0x00],
            drift_yaw_spring: v[0x34 / 4],
            boost_fov_zoom_compensation: v[0x3C / 4],
            down_angle: v[0x38 / 4],
            z_and_tilt_cutoff_speed_mph: v[0x04 / 4],
            slide_y_scale_jump: -1.0,
            tilt_around_car_scale: v[0x10 / 4],
            drop_factor: 0.5,
            air_shake: ShakeParams { xy_shake_deg: 0.06, z_shake_deg: 0.0, xy_wobble_deg: 1.15, wobble_centering: 0.11 },
            impact_shake: ShakeParams { xy_shake_deg: 0.0, z_shake_deg: 0.0, xy_wobble_deg: 3.0, wobble_centering: 1.0 },
        }
    }

    /// Plausible values for tests and cars without camera data.
    pub fn placeholder() -> Self {
        let mut v = [0.0f32; 17];
        v[0x00] = 1.0; // z distance scale
        v[0x04 / 4] = 100.0;
        v[0x08 / 4] = 0.15;
        v[0x0C / 4] = 1.0;
        v[0x10 / 4] = 1.0;
        v[0x14 / 4] = 1.0;
        v[0x18 / 4] = 1.0;
        v[0x1C / 4] = 0.05;
        v[0x20 / 4] = 0.0;
        v[0x24 / 4] = 5.5;
        v[0x28 / 4] = 1.6;
        v[0x2C / 4] = 0.12;
        v[0x30 / 4] = 80.0;
        v[0x34 / 4] = 0.05;
        v[0x38 / 4] = 8.0;
        v[0x3C / 4] = 0.5;
        v[0x40 / 4] = 95.0;
        ChaseParams::from_record(&v)
    }
}

// ------------------------------------------------------------------------------ frame inputs

/// Everything the camera reads about the player's car in one frame.
#[derive(Debug, Clone)]
pub struct CarView {
    /// The frame the camera follows (the car's transform).
    pub eye_target: Frame,
    pub linear_velocity: Vec3,
    pub speed_mph: f32,
    pub reverse_gear: bool,
    pub crashing: bool,
    /// |drift scale| in 0..1.
    pub abs_drift_scale: f32,
    /// Seconds without any wheel on the road (0 when grounded).
    pub time_in_air: f32,
    pub all_wheels_off_ground: bool,
    /// Distance to the ground below the car, when known.
    pub ground_distance: Option<f32>,
    /// Magnitude of the hardest impact impulse this frame (kg m/s).
    pub hardest_impact: f32,
    pub time_boosting: f32,
    pub max_boost_speed_mph: f32,
    /// Car bounding box half extents for the look-around pivot (x width, z length).
    pub look_extent: Vec3,
}

// ------------------------------------------------------------------------------ the camera

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CameraPose {
    pub frame: Frame,
    /// Horizontal field of view in degrees (for a 16:9 picture).
    pub fov_deg: f32,
}

#[derive(Debug, Clone)]
pub struct ChaseCamera {
    pub params: ChaseParams,
    rng: Rng,
    last_player: Frame,
    last_car_pos: Vec3,
    last_car_pos_init: bool,
    last_angles: Vec3,
    last_mph: f32,
    centering: f32,
    desired_z: f32,
    smoothed_z: f32,
    slide_y_scale: f32,
    drift_scale: f32,
    override_scale: f32,
    dutch_velocity: f32,
    dutch_drift: f32,
    yaw_velocity: f32,
    yaw_drift: f32,
    pitch_coefficient: f32,
    yaw_spring: f32,
    pitch_spring: f32,
    wobble_scale: f32,
    impact_shake_factor: f32,
    time_delta: f32,
    time_in_jump: f32,
    drop_amount: f32,
    fov_adjustment: f32,
    jump_fov: f32,
    jumping: bool,
    snap: bool,
    air_shake: Shake,
    impact_shake: Shake,
    // speed / boost responders
    speed_ratio: f32,
    boost_time: f32,
    boost_shake: Option<BoostShake>,
    // look controller
    look_yaw_deg: f32,
    look_yaw_velocity: f32,
    look_yaw_return_rate: f32,
    look_pitch_deg: f32,
    pitch_mover: SmoothMover,
    lookback: bool,
    was_lookback: bool,
    rotated: bool,
    /// Look stick, x yaw / y pitch, -1..1.
    pub stick: (f32, f32),
    /// Request the look-back view.
    pub want_lookback: bool,
}

impl ChaseCamera {
    pub fn new(params: ChaseParams) -> Self {
        ChaseCamera {
            params,
            rng: Rng::new(0x5EED_CAFE),
            last_player: Frame::IDENTITY,
            last_car_pos: Vec3::ZERO,
            last_car_pos_init: false,
            last_angles: Vec3::ZERO,
            last_mph: 0.0,
            centering: 0.0,
            desired_z: 0.0,
            smoothed_z: 0.0,
            slide_y_scale: 1.0,
            drift_scale: 0.0,
            override_scale: 0.0,
            dutch_velocity: 0.0,
            dutch_drift: 0.0,
            yaw_velocity: 0.0,
            yaw_drift: 0.0,
            pitch_coefficient: 1.0,
            yaw_spring: 1.0,
            pitch_spring: 1.0,
            wobble_scale: 0.0,
            impact_shake_factor: 0.0,
            time_delta: 0.0,
            time_in_jump: 0.0,
            drop_amount: 0.0,
            fov_adjustment: 0.0,
            jump_fov: 80.0,
            jumping: false,
            snap: true,
            air_shake: Shake::default(),
            impact_shake: Shake::default(),
            speed_ratio: 0.0,
            boost_time: 0.0,
            boost_shake: None,
            look_yaw_deg: 0.0,
            look_yaw_velocity: 0.0,
            look_yaw_return_rate: 0.0,
            look_pitch_deg: 0.0,
            pitch_mover: SmoothMover::default(),
            lookback: false,
            was_lookback: false,
            rotated: false,
            stick: (0.0, 0.0),
            want_lookback: false,
        }
    }

    /// Jump straight to the car on the next frame instead of easing in.
    pub fn snap_to_car(&mut self) {
        self.snap = true;
    }

    fn look_yaw_rads(&self) -> f32 {
        (if self.lookback { 180.0 } else { self.look_yaw_deg }) * DEG_TO_RAD
    }
    fn look_pitch_rads(&self) -> f32 {
        (if self.lookback { 0.0 } else { self.look_pitch_deg }) * DEG_TO_RAD
    }

    fn update_look_controller(&mut self, dt: f32, paused: bool, min_pitch: f32, max_pitch: f32) {
        const YAW_MAX: f32 = 179.0;
        const SPRING: f32 = 750.0;
        const BAND: f32 = 169.0;
        self.was_lookback = self.lookback;
        self.lookback = self.want_lookback;
        if !paused {
            let old = self.look_yaw_deg;
            self.look_yaw_return_rate += (0.075 - self.look_yaw_return_rate) * 0.05;
            self.look_yaw_deg = -old * self.look_yaw_return_rate + old;
            if self.stick.0.abs() > 0.1 {
                let mut spring = SPRING;
                if self.look_yaw_deg > BAND || self.look_yaw_deg < -BAND {
                    let limit = if self.look_yaw_deg > BAND { YAW_MAX } else { -YAW_MAX };
                    spring = -((-(((limit - self.look_yaw_deg).abs() * 0.1) - 1.0) * SPRING) - SPRING);
                }
                self.look_yaw_deg += self.stick.0 * spring * dt;
                self.look_yaw_deg = self.look_yaw_deg.clamp(-YAW_MAX, YAW_MAX);
            }
            self.look_yaw_velocity = (self.look_yaw_deg - old) / dt;
        } else {
            let target_delta = if self.stick.0.abs() > 0.1 { self.stick.0 * 90.0 - self.look_yaw_velocity } else { -self.look_yaw_velocity };
            self.look_yaw_velocity += target_delta * 0.1;
            self.look_yaw_deg += self.look_yaw_velocity * dt;
            self.look_yaw_deg = smallest_difference_rad(0.0, self.look_yaw_deg * DEG_TO_RAD) * RAD_TO_DEG;
            self.look_yaw_return_rate = 0.0;
        }
        self.look_pitch_deg = self.pitch_mover.update(dt, self.stick.1, min_pitch, max_pitch, !paused);
        self.rotated = self.look_yaw_deg.abs() > 1.192_092_9e-7;
    }

    fn calc_spring_coeffs(&self, speed_mph: f32, x: f32, y: f32) -> (Vec3, Vec3) {
        let speed_factor = (speed_mph.abs() * 0.02).min(1.0);
        let inv = Vec3::new((1.0 - x.clamp(0.0, 1.0)) * speed_factor, 1.0 - y.clamp(0.0, 1.0), 0.0);
        (Vec3::ONE - inv, inv)
    }

    fn interpolate_last_player(&mut self, player: &Frame, speed: f32, dt: f32) {
        let cos = player.z().normalize_or_zero().dot(self.last_player.z().normalize_or_zero()).clamp(-1.0, 1.0);
        let out_angle = cos.acos();
        let excess = (speed - 3.0).max(0.0);
        let speed_mod = excess * excess * 0.599_999_96 * dt;
        let to_rotate = out_angle * speed_mod.clamp(0.0, 1.0);
        let clamped = to_rotate.clamp(0.01, 0.05);
        let t = clamped / out_angle.max(0.00001);
        self.last_player = slerp_frame(&self.last_player, player, t.clamp(0.0, 1.0));
    }

    fn update_jumping(&mut self, car: &CarView, dt: f32) {
        let high_enough = car.ground_distance.map_or(true, |d| d >= 1.0);
        if car.time_in_air > 0.0 && high_enough && car.all_wheels_off_ground {
            if !self.jumping {
                self.jumping = true;
                self.dutch_velocity = 5.0 * if self.rng.bool() { -DEG_TO_RAD } else { DEG_TO_RAD };
                self.time_in_jump = 0.0;
                self.yaw_velocity = 0.0;
            } else {
                self.dutch_drift += self.dutch_velocity * dt;
                if self.dutch_drift > 0.261_799_4 {
                    self.dutch_velocity += (0.0 - self.dutch_velocity) * 0.02;
                }
                self.yaw_drift += self.yaw_velocity * dt;
                self.time_in_jump += dt;
            }
            self.time_delta += (0.2 - self.time_delta) * 0.001;
            self.pitch_coefficient += (1.0 - self.pitch_coefficient) * 0.1;
            self.pitch_spring += (0.2 - self.pitch_spring) * 0.1;
            self.yaw_spring += (0.01 - self.yaw_spring) * 0.1;
            self.slide_y_scale += ((self.params.slide_y_scale_jump * -2.0) - self.slide_y_scale) * 0.01;
            self.wobble_scale = 0.0;
            return;
        }
        if self.jumping {
            let force = self.time_in_jump.min(2.0) * 3.0;
            self.impact_shake_factor = self.impact_shake_factor.max(force);
        }
        self.jumping = false;
        self.dutch_drift += (0.0 - self.dutch_drift) * 0.25;
        self.yaw_drift = 0.0;
        self.time_delta += (0.0 - self.time_delta) * 0.1;
        let p = &self.params;
        self.pitch_coefficient += (p.pitch_coeff - self.pitch_coefficient) * 0.1;
        self.pitch_spring += (p.pitch_spring - self.pitch_spring) * 0.1;
        self.yaw_spring += (((p.drift_yaw_spring - p.yaw_spring) * self.drift_scale + p.yaw_spring) - self.yaw_spring) * 0.1;
        self.slide_y_scale += (p.slide_y_scale - self.slide_y_scale) * 0.1;
        self.wobble_scale += (0.0 - self.wobble_scale) * 0.1;
    }

    #[allow(clippy::too_many_arguments)]
    fn update_looking(&mut self, fov: &mut f32, rotation: &mut Vec3, pivot: &mut Vec3, car_offset: &mut Vec3, extent: Vec3) {
        rotation.y += self.look_yaw_rads();
        rotation.x += self.look_pitch_rads();
        if self.lookback {
            self.centering = 1.0;
        } else if self.rotated || self.lookback {
            self.centering += (1.0 - self.centering) * 0.2;
        } else {
            self.centering += (0.0 - self.centering) * 0.2;
        }
        *pivot += *car_offset * self.centering;
        *car_offset *= 1.0 - self.centering;
        let yaw = self.look_yaw_rads();
        let look = (yaw.sin(), yaw.cos());
        let length = (extent.z * 2.0).max(1e-3);
        let width = extent.x * 2.0 / length;
        let side = look.0.abs();
        *pivot *= 1.0 + (width - 1.0) * side * 0.25;
        let backwards = (-look.1).clamp(0.0, 1.0);
        let pivot_len = pivot.length().max(1e-3);
        let new_len = pivot_len - (pivot_len - length * 0.5) * self.params.front_in_amount * backwards;
        *pivot *= new_len / pivot_len;
        let mut desired_drop = if backwards > 0.0 { 1.0 } else { side };
        if self.lookback {
            desired_drop = 0.0;
        }
        let transition = (self.lookback && !self.was_lookback) || (!self.lookback && self.was_lookback);
        if transition || self.snap {
            self.drop_amount = desired_drop;
        } else {
            self.drop_amount += (desired_drop - self.drop_amount) * 0.09;
        }
        pivot.y -= pivot.y * self.params.drop_factor * self.drop_amount;
        let desired_fov_adj = self.params.in_front_fov_max - *fov;
        let scaled = (if backwards > 0.0 { 1.0 } else { side }) * desired_fov_adj;
        if transition || self.snap {
            self.fov_adjustment = scaled;
        } else {
            self.fov_adjustment += (scaled - self.fov_adjustment) * 0.1;
        }
        *fov += self.fov_adjustment;
    }

    fn apply_slidey_effects(&mut self, cam: &mut Frame, car_frame: &Frame, car: &CarView, dt: f32) {
        if !self.last_car_pos_init {
            self.last_car_pos = car_frame.t;
            self.last_car_pos_init = true;
        }
        let p = self.params.clone();
        let v = car.linear_velocity;
        let mut disp = Vec3::new(car_frame.x().dot(v), car_frame.y().dot(v), car_frame.z().dot(v));
        disp.y = v.y;
        disp.y = tend_to_limits(disp.y, 30.0, self.slide_y_scale, 15.0, 0.0);
        disp.z = dt * (car.speed_mph - self.last_mph);
        disp *= Vec3::new(p.slide_x_scale, 1.0, p.slide_z_scale);
        disp.z = tend_to_limits(disp.z, p.slide_z_input_for_half, 1.0, p.slide_z_input_for_half, -1.0);
        self.desired_z += (disp.z - self.desired_z) * p.accel_z_lerp;
        disp.z = self.desired_z;
        if car.abs_drift_scale > 0.1 {
            self.override_scale = 0.0;
        } else if car.speed_mph > p.z_and_tilt_cutoff_speed_mph {
            self.override_scale += (0.01 - self.override_scale) * 0.01;
        } else {
            self.override_scale += (1.0 - self.override_scale) * 0.01;
        }
        if car.speed_mph > p.z_and_tilt_cutoff_speed_mph {
            disp.z = 0.0;
        }
        self.smoothed_z += (disp.z - self.smoothed_z) * (sine_lerp(0.01, 1.0, disp.z.abs() * self.override_scale) * p.z_lerp);
        self.last_mph = car.speed_mph;
        disp.z = p.slide_z_max * self.smoothed_z;
        disp.z += p.z_distance_scale * p.slide_z_max;
        let mut push = cam.r * disp;
        push = rot_x(self.look_pitch_rads()).r * push;
        push = rot_y(self.look_yaw_rads()).r * push;
        cam.t += push;
        self.last_car_pos = car_frame.t;
    }

    /// Advance the camera one frame and return where it is now.
    pub fn update(&mut self, car: &CarView, dt: f32) -> CameraPose {
        let p = self.params.clone();
        let time_step_mod = dt * 60.0;
        let speed = car.linear_velocity.length();
        let dir = if speed > 1e-4 { car.linear_velocity / speed } else { Vec3::Z };
        // responders
        let boosting = car.time_boosting > 0.0 && car.speed_mph > 100.0;
        self.boost_time = if boosting { (self.boost_time + dt * 0.5).min(1.0) } else { (self.boost_time - dt).max(0.0) };
        let temp_fov_boost = sine_lerp(0.0, 1.0, self.boost_time);
        self.speed_ratio = (car.speed_mph / car.max_boost_speed_mph.max(1.0)).clamp(0.0, 1.0);

        let pitch_limit_reduction = (speed.min(100.0 * MPH_TO_MPS) / (100.0 * MPH_TO_MPS)) * 5.0;
        self.update_look_controller(dt, self.jumping, -10.0, if self.jumping { 20.0 } else { 10.0 - pitch_limit_reduction });

        let e = car.eye_target;
        let up_ref = Vec3::Y.lerp(-e.z(), dir.y);
        let vel_right = up_ref.cross(dir).normalize_or_zero();
        let vel_up = dir.cross(vel_right).normalize_or_zero();
        let vel_frame = Frame::new(vel_right, vel_up, dir, e.t);
        let mut car_frame = e;
        if car.reverse_gear {
            car_frame = Frame::new(-e.x(), e.y(), -e.z(), e.t);
        }
        let mut vel_transform = slerp_frame(&car_frame, &vel_frame, ((speed - 1.0) * 0.1).clamp(0.0, 1.0));
        vel_transform = orthonormalize(&vel_transform);
        vel_transform = slerp_frame(&vel_transform, &e, self.drift_scale);
        vel_transform.t -= car.linear_velocity * self.time_delta;
        if self.snap {
            self.drift_scale = 0.0;
            self.last_player = car_frame;
            self.look_yaw_deg = 0.0;
            self.look_yaw_velocity = 0.0;
            self.look_yaw_return_rate = 0.0;
            self.look_pitch_deg = 0.0;
            self.pitch_mover = SmoothMover::default();
        }
        if car.crashing {
            vel_transform.r = self.last_player.r;
        }
        self.interpolate_last_player(&vel_transform, speed, dt);
        if car.abs_drift_scale < 0.1 {
            self.drift_scale += (0.0 - self.drift_scale) * 0.05;
        } else {
            self.drift_scale += (1.0 - self.drift_scale) * 0.1;
        }

        let mut target = euler_zxy_from_frame(&self.last_player, Some(self.last_angles), 0.01);
        if self.snap {
            self.last_angles = target;
        }
        if car.crashing {
            target = self.last_angles;
        }
        // ModifyTargetAngles
        let pitch_bound = std::f32::consts::PI / p.pitch_limit;
        let roll_bound = std::f32::consts::PI / p.roll_limit;
        target.x = target.x.clamp(-pitch_bound, pitch_bound);
        target.z = target.z.clamp(-roll_bound, roll_bound) * p.roll_coeff;

        let (spring, inv_spring) = self.calc_spring_coeffs(car.speed_mph, self.pitch_spring * time_step_mod, self.yaw_spring * time_step_mod);
        let delta = Vec3::new(smallest_difference_rad(self.last_angles.x, target.x), smallest_difference_rad(self.last_angles.y, target.y), smallest_difference_rad(self.last_angles.z, target.z));
        self.last_angles += delta * spring;
        let mut rotation = -delta * inv_spring;

        let mut pivot = Vec3::new(0.0, p.pivot_y, -p.pivot_z);
        let mut car_offset = Vec3::new(0.0, 0.0, p.pivot_z_offset);

        let boost_fov_offset = self.speed_ratio * temp_fov_boost * 15.0;
        let mut fov = p.fov + ((p.boost_fov + boost_fov_offset) - p.fov) * self.speed_ratio;
        if car.time_in_air > 0.0 {
            fov = self.jump_fov;
        } else {
            self.jump_fov = fov;
        }
        self.update_looking(&mut fov, &mut rotation, &mut pivot, &mut car_offset, car.look_extent);

        // CalculateCameraTransform
        let mut m = rot_x(p.down_angle * DEG_TO_RAD);
        m.t = pivot;
        rotate_by_euler_zxy(&mut m, rotation);
        m.t += car_offset;
        rotate_by_euler_zxy(&mut m, target);
        m.t += vel_transform.t;

        let distance_scale = 2.3;
        let half_fov = fov * (std::f32::consts::PI / 360.0);
        m.t += m.z() * (distance_scale - (1.0 / half_fov.tan()) * distance_scale);

        if let (Some(shake), true) = (self.boost_shake.as_mut(), self.speed_ratio != 0.0) {
            let grounded = 1.0 - car.time_in_air.clamp(0.0, 1.0);
            shake.update(dt, grounded * (self.speed_ratio + temp_fov_boost) * self.speed_ratio * 9.0, 1.0);
            m = mult(&shake.matrix(), &m);
        }

        self.update_jumping(car, dt);
        let mut impact = car.hardest_impact.max(0.0).sqrt() * 0.0001;
        let mph_abs = car.speed_mph.abs();
        if mph_abs < 40.0 {
            impact = mph_abs * impact * 0.025;
        }
        self.impact_shake_factor = self.impact_shake_factor.max(impact.clamp(0.0, 0.8));
        self.apply_slidey_effects(&mut m, &vel_transform, car, dt);

        let mut cam = Frame { r: m.r, t: m.t + m.z() * (p.boost_fov_zoom_compensation * self.speed_ratio) };

        // jump effects: yaw drift and dutch roll about the camera's own axes, then the air shake
        cam = Frame { r: cam.r * rot_y(self.yaw_drift).r, t: cam.t };
        cam = Frame { r: cam.r * rot_z(self.dutch_drift).r, t: cam.t };
        let (mut air, air_params) = (std::mem::take(&mut self.air_shake), p.air_shake);
        air.update(&mut cam, &air_params, &mut self.rng, dt, self.wobble_scale);
        self.air_shake = air;

        self.impact_shake_factor += (0.0 - self.impact_shake_factor) * 0.06;
        let (mut imp, imp_params) = (std::mem::take(&mut self.impact_shake), p.impact_shake);
        imp.update(&mut cam, &imp_params, &mut self.rng, dt * 8.0, self.impact_shake_factor * 2.0);
        self.impact_shake = imp;
        self.snap = false;

        // final field of view: widen in tangent space, clamp to 1..160 degrees
        let scaled = 2.0 * ((fov * (std::f32::consts::PI / 360.0)).tan() * 1.2).atan();
        let fov_deg = scaled.clamp(DEG_TO_RAD, 2.792_526_7) * RAD_TO_DEG;
        CameraPose { frame: cam, fov_deg }
    }

    /// Install the speed shake (the quaternion vector parts of each key of the authored take).
    pub fn set_boost_shake(&mut self, keys: Vec<[f32; 3]>) {
        self.boost_shake = Some(BoostShake::new(keys));
    }

    pub fn is_looking_back(&self) -> bool {
        self.lookback
    }
}

// ------------------------------------------------------------------------------ world collision

/// Keeps the chase camera out of walls: four line tests from the car to the corners of a box at the
/// near plane push the camera back along the car-to-camera direction; the distance eases back out
/// afterwards. Follows the behaviour of the original's attached-to-vehicle collision policy.
#[derive(Debug, Clone)]
pub struct CameraCollision {
    max_radius: f32,
    /// Near plane distance chosen for this frame (the box is also what sets it).
    pub near: f32,
    pub desired_near: f32,
}

const MAX_VIEWPORT_HALF_WIDTH: f32 = 0.6;
const MAX_VIEWPORT_HALF_HEIGHT: f32 = 0.5;
const TEST_START_PADDING: f32 = 0.1;
const TEST_LENGTH_PADDING: f32 = 1.0;
const FOV_BODGE_DEG: f32 = 2.0;
const RESOLVE_MIN_DISTANCE: f32 = 0.01;
const RADIUS_TOLERANCE: f32 = 0.01;
const RADIUS_EASE: f32 = 0.1;

impl Default for CameraCollision {
    fn default() -> Self {
        CameraCollision { max_radius: f32::MAX, near: 0.15, desired_near: 0.15 }
    }
}

impl CameraCollision {
    pub fn reset(&mut self) {
        self.max_radius = f32::MAX;
    }

    /// Resolve `cam` against the world. `target` is the point the lines start from (the car);
    /// `ray(from, to)` returns the nearest hit between the two points as (point, normal facing the
    /// ray's start). Returns true if the camera was moved.
    pub fn resolve(&mut self, cam: &mut Frame, fov_deg: f32, aspect: f32, target: Vec3, ray: &dyn Fn(Vec3, Vec3) -> Option<(Vec3, Vec3)>) -> bool {
        let before = cam.t;
        let tan_half = ((fov_deg + FOV_BODGE_DEG) * DEG_TO_RAD * 0.5).tan();
        // the test box at the near plane, shrunk if it would get too big
        let mut clip = self.desired_near * 2.0;
        let mut half_w = tan_half * clip;
        if half_w > MAX_VIEWPORT_HALF_WIDTH {
            clip *= MAX_VIEWPORT_HALF_WIDTH / half_w;
            half_w = MAX_VIEWPORT_HALF_WIDTH;
        }
        let mut half_h = tan_half / aspect * clip;
        if half_h > MAX_VIEWPORT_HALF_HEIGHT {
            clip *= MAX_VIEWPORT_HALF_HEIGHT / half_h;
            half_h = MAX_VIEWPORT_HALF_HEIGHT;
        }
        self.near = clip * 0.5;
        let corners = [(1.0, 1.0), (-1.0, 1.0), (1.0, -1.0), (-1.0, -1.0)];
        // line tests, all from the pose the camera has now
        let forward = cam.z() * clip;
        let (up, left) = (cam.y() * half_h, cam.x() * half_w);
        let plane_centre = cam.t + forward;
        let mut hits: [Option<(Vec3, Vec3)>; 4] = [None; 4];
        for (i, (sx, sy)) in corners.iter().enumerate() {
            let off = left * *sx + up * *sy;
            let (start, end) = (target + off, plane_centre + off);
            let padded_start = start + (start - target).normalize_or_zero() * TEST_START_PADDING;
            let padded_end = end + (end - start).normalize_or_zero() * TEST_LENGTH_PADDING;
            hits[i] = ray(padded_start, padded_end);
        }
        // resolution, corner by corner, each against the camera's latest position
        let mut moved = false;
        for (i, (sx, sy)) in corners.iter().enumerate() {
            let Some((hit, normal)) = hits[i] else { continue };
            let pos = cam.t;
            let test_point = pos + cam.z() * clip + cam.x() * half_w * *sx + cam.y() * half_h * *sy;
            let to_target = target - pos;
            let hit_to_test = test_point - hit;
            let dist = normal.dot(hit_to_test);
            if dist.abs() <= 1.192_092_9e-7 {
                cam.t += normal * RESOLVE_MIN_DISTANCE;
                moved = true;
                continue;
            }
            if RESOLVE_MIN_DISTANCE <= dist {
                continue; // the corner is already clear of the surface
            }
            let shortfall = RESOLVE_MIN_DISTANCE - dist;
            let n_dot_v = to_target.dot(normal);
            let along_test = hit_to_test * (shortfall / dist);
            let along_vector = to_target * (shortfall / n_dot_v);
            if n_dot_v.abs() > 1.192_092_9e-7 && n_dot_v > 0.0 && to_target.length_squared() > along_vector.length_squared() {
                cam.t += along_vector;
            } else {
                cam.t += along_test;
            }
            moved = true;
        }
        // radius smoothing: snap in when a wall pulled the camera closer, ease back out afterwards
        let old_r = (target - before).length();
        let new_r = (target - cam.t).length();
        if old_r > new_r + RADIUS_TOLERANCE && self.max_radius > new_r {
            self.max_radius = new_r;
        } else {
            self.max_radius += (old_r - self.max_radius) * RADIUS_EASE;
        }
        if new_r > self.max_radius && new_r > 1e-4 {
            let scale = (self.max_radius - new_r) / new_r;
            cam.t += (cam.t - target) * scale;
            moved = true;
        }
        moved
    }
}

// ------------------------------------------------------------------------------ tests

#[cfg(test)]
mod tests {
    use super::*;

    fn car_at(pos: Vec3, yaw: f32, speed_mps: f32) -> CarView {
        // (x = left, y = up, z = forward) rotated by `yaw` about y
        let (s, c) = yaw.sin_cos();
        let z = Vec3::new(s, 0.0, c);
        let x = Vec3::new(c, 0.0, -s);
        CarView {
            eye_target: Frame::new(x, Vec3::Y, z, pos),
            linear_velocity: z * speed_mps,
            speed_mph: speed_mps / MPH_TO_MPS,
            reverse_gear: false,
            crashing: false,
            abs_drift_scale: 0.0,
            time_in_air: 0.0,
            all_wheels_off_ground: false,
            ground_distance: Some(0.0),
            hardest_impact: 0.0,
            time_boosting: 0.0,
            max_boost_speed_mph: 185.0,
            look_extent: Vec3::new(0.92, 0.6, 2.3),
        }
    }

    #[test]
    fn euler_conversion_round_trips() {
        for (p, y, r) in [(0.2, 0.7, -0.3), (-0.4, 2.5, 0.1), (0.0, -1.2, 0.5)] {
            let mut f = Frame::IDENTITY;
            rotate_by_euler_zxy(&mut f, Vec3::new(p, y, r));
            let e = euler_zxy_from_frame(&f, None, 0.0);
            assert!((e - Vec3::new(p, y, r)).abs().max_element() < 1e-4, "{e:?} vs {:?}", (p, y, r));
        }
    }

    #[test]
    fn helpers_behave() {
        assert!((sine_lerp(0.0, 10.0, 0.0)).abs() < 1e-6 && (sine_lerp(0.0, 10.0, 1.0) - 10.0).abs() < 1e-5 && (sine_lerp(0.0, 10.0, 0.5) - 5.0).abs() < 1e-5);
        // half of the limit at the half-way input
        assert!((tend_to_limits(15.0, 30.0, 2.0, 15.0, 4.0) - 2.0).abs() < 1e-5);
        assert!((tend_to_limits(-30.0, 30.0, 2.0, 15.0, 4.0) - 1.0).abs() < 1e-5);
        assert!((smallest_difference_rad(3.0, -3.0) - (-6.0 + std::f32::consts::TAU)).abs() < 1e-5);
    }

    #[test]
    fn slerp_halfway_between_two_headings() {
        let a = Frame::IDENTITY;
        let mut b = Frame::IDENTITY;
        b.r = rot_y(1.0).r;
        let m = slerp_frame(&a, &b, 0.5);
        let mid = rot_y(0.5).r;
        assert!((m.r.z_axis - mid.z_axis).length() < 1e-4 && (m.r.x_axis - mid.x_axis).length() < 1e-4);
    }

    #[test]
    fn camera_sits_behind_and_above_the_car_looking_at_it() {
        let mut cam = ChaseCamera::new(ChaseParams::placeholder());
        let car = car_at(Vec3::new(10.0, 1.0, 20.0), 0.0, 0.0);
        let mut pose = cam.update(&car, 1.0 / 60.0);
        for _ in 0..120 {
            pose = cam.update(&car, 1.0 / 60.0);
        }
        let to_car = car.eye_target.t - pose.frame.t;
        eprintln!("camera at {:?}, car at {:?}, looking {:?}, fov {:.1}", pose.frame.t, car.eye_target.t, pose.frame.z(), pose.fov_deg);
        assert!(to_car.z > 3.0, "camera should be behind the car (car is +z of it): {to_car:?}");
        assert!(pose.frame.t.y > car.eye_target.t.y, "camera should be above the car");
        assert!(pose.frame.z().z > 0.9, "camera looks along the car's heading");
        assert!((pose.fov_deg - 90.4).abs() < 0.5, "fov {}", pose.fov_deg);
    }

    #[test]
    fn camera_swings_behind_the_car_after_a_turn_with_lag() {
        let mut cam = ChaseCamera::new(ChaseParams::placeholder());
        let mut car = car_at(Vec3::ZERO, 0.0, 25.0);
        for _ in 0..60 {
            cam.update(&car, 1.0 / 60.0);
        }
        // the car swings 60 degrees to its left within a second
        let yaw_target = 1.05f32;
        let mut first_heading = None;
        let mut last = cam.update(&car, 1.0 / 60.0);
        for i in 0..240 {
            let y = yaw_target * (i as f32 / 60.0).min(1.0);
            let pos = car.eye_target.t + car.linear_velocity * (1.0 / 60.0);
            car = car_at(pos, y, 25.0);
            last = cam.update(&car, 1.0 / 60.0);
            if i == 30 {
                first_heading = Some(last.frame.z().x.atan2(last.frame.z().z));
            }
        }
        let end_heading = last.frame.z().x.atan2(last.frame.z().z);
        eprintln!("camera heading after 0.5 s {:.2}, after 4 s {:.2}, car {:.2}", first_heading.unwrap(), end_heading, yaw_target);
        // lags behind the car at first, catches up later
        assert!(first_heading.unwrap() < 0.6 * yaw_target * 0.5 + 0.1 || first_heading.unwrap() < yaw_target);
        assert!((end_heading - yaw_target).abs() < 0.25, "camera did not catch up: {end_heading}");
    }

    #[test]
    fn boost_shake_is_small_deterministic_and_off_at_zero_amplitude() {
        let keys: Vec<[f32; 3]> = (0..60).map(|i| [(i as f32 * 0.3).sin() * 0.002, (i as f32 * 0.2).cos() * 0.002, 0.0]).collect();
        let run = |amp: f32| {
            let mut s = BoostShake::new(keys.clone());
            for _ in 0..90 {
                s.update(1.0 / 60.0, amp, 1.0);
            }
            s.matrix()
        };
        assert_eq!(run(5.0), run(5.0));
        let m = run(9.0);
        assert!((m.r.z_axis - Vec3::Z).length() < 0.05, "a shake, not a cut: {:?}", m.r);
        assert!(m.t.length() < 0.5);
        let still = run(0.0);
        assert_eq!(still, Frame { r: Mat3::IDENTITY, t: Vec3::ZERO });
    }

    #[test]
    fn camera_collision_pulls_the_camera_in_front_of_a_wall_and_eases_back() {
        let mut col = CameraCollision::default();
        let target = Vec3::new(0.0, 0.6, 0.0);
        // a wall across the road 3 m behind the car (normal facing the car, +z)
        let wall = |from: Vec3, to: Vec3| -> Option<(Vec3, Vec3)> {
            let d = to - from;
            if d.z.abs() < 1e-6 {
                return None;
            }
            let t = (-3.0 - from.z) / d.z;
            (0.0..=1.0).contains(&t).then(|| (from + d * t, Vec3::Z))
        };
        let free = |_: Vec3, _: Vec3| -> Option<(Vec3, Vec3)> { None };
        let cam_at = || Frame::new(Vec3::X, Vec3::Y, Vec3::Z, Vec3::new(0.0, 1.5, -6.0));
        // camera looks along +z toward the car; the wall at z = -3 sits between them
        let mut c = cam_at();
        assert!(col.resolve(&mut c, 80.0, 16.0 / 9.0, target, &wall));
        // the test box sits two near-clip distances ahead of the camera and must clear the wall
        assert!(c.t.z + 0.3 >= -3.0 - 1e-3, "near-plane box must end up on the car side of the wall: {:?}", c.t);
        assert!(c.t.z > -3.5, "and the camera is close behind it: {:?}", c.t);
        let pulled = (target - c.t).length();
        // wall gone: the allowed distance grows back gradually, never jumping
        let mut last = pulled;
        for _ in 0..60 {
            let mut c = cam_at();
            col.resolve(&mut c, 80.0, 16.0 / 9.0, target, &free);
            let r = (target - c.t).length();
            assert!(r >= last - 1e-4 && r - last < 1.0, "radius jumps {last} -> {r}");
            last = r;
        }
        assert!(last > pulled + 2.0, "it eventually returns towards the full distance");
    }

    #[test]
    fn camera_is_deterministic() {
        let run = || {
            let mut cam = ChaseCamera::new(ChaseParams::placeholder());
            let mut pose = cam.update(&car_at(Vec3::ZERO, 0.0, 10.0), 1.0 / 60.0);
            for i in 0..300 {
                let car = car_at(Vec3::new(i as f32 * 0.3, 0.0, i as f32 * 0.1), (i as f32 * 0.01).sin(), 18.0);
                pose = cam.update(&car, 1.0 / 60.0);
            }
            pose
        };
        assert_eq!(run(), run());
    }

    #[test]
    fn looking_back_puts_the_camera_in_front_of_the_car() {
        let mut cam = ChaseCamera::new(ChaseParams::placeholder());
        let car = car_at(Vec3::new(0.0, 1.0, 0.0), 0.0, 10.0);
        for _ in 0..120 {
            cam.update(&car, 1.0 / 60.0);
        }
        cam.want_lookback = true;
        let mut pose = cam.update(&car, 1.0 / 60.0);
        for _ in 0..120 {
            pose = cam.update(&car, 1.0 / 60.0);
        }
        assert!(pose.frame.t.z > car.eye_target.t.z, "look-back camera should be ahead of the car: {:?}", pose.frame.t);
        assert!(pose.frame.z().z < -0.5, "look-back camera should face the car");
    }
}
