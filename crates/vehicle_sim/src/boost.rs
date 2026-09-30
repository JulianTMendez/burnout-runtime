//! Boost: a short strong "kick" at boost start (only from low speed, after a cooldown), then a
//! steady push, both as mass x acceleration along the body forward axis applied behind the centre
//! of mass. Behaviour re-implemented from the documented update logic; constants marked below.

use glam::Vec3;

/// Speeds in the data are in mph.
pub const MPS_TO_MPH: f32 = 2.2369363;

/// Boost is ignored below this speed (documented resolved constant, 5 mph).
const SPEED_FLOOR_MPH: f32 = 5.0;
/// Time that must pass since the last kick before another can fire (documented, 2 s).
const KICK_COOLDOWN: f32 = 2.0;
/// Wheelie self-limit: above this pitch the nose-up roll rate is bled (documented 11 deg, 0.15).
const MAX_WHEELIE_DEG: f32 = 11.0;
const WHEELIE_DAMPING: f32 = 0.15;

#[derive(Debug, Clone)]
pub struct BoostParams {
    /// `MaxBoostSpeed`, mph. No force is applied at or above it.
    pub max_speed_mph: f32,
    /// `BoostAcceleration`, m/s^2 (force = mass x this).
    pub acceleration: f32,
    pub kick_acceleration: f32,
    pub kick_max_start_speed_mph: f32,
    pub kick_min_time: f32,
    pub kick_max_time: f32,
    /// Application-point heights relative to the centre of mass.
    pub height_offset: f32,
    pub kick_height_offset: f32,
    /// Distance behind the centre of mass at which the force acts (car half length).
    pub half_length: f32,
}

#[derive(Debug, Clone, Default)]
pub struct BoostState {
    pub time_boosting: f32,
    pub time_since_kick: f32,
    pub kick_time: f32,
    pub in_kick: bool,
}

/// What the car looks like to the boost update this step.
pub struct BoostContext {
    pub dt: f32,
    pub mass: f32,
    pub speed_mph: f32,
    pub rot_fwd: Vec3,
    pub rot_up: Vec3,
    pub rot_right: Vec3,
    pub rear_wheels_on_ground: bool,
    pub rear_left_on_ground: bool,
    pub all_wheels_traction: bool,
    pub ground_normal: Vec3,
    pub ang_vel: Vec3,
}

/// Result: world force, a lever arm from the centre of mass (world), and the new angular velocity.
pub struct BoostOutput {
    pub force: Vec3,
    pub arm: Vec3,
    pub ang_vel: Vec3,
}

impl BoostState {
    pub fn new() -> Self {
        BoostState { time_since_kick: 10_000.0, ..Default::default() }
    }

    pub fn update(&mut self, p: &BoostParams, c: &BoostContext, button: bool, local_arm: impl Fn(f32) -> Vec3) -> BoostOutput {
        let mut out = BoostOutput { force: Vec3::ZERO, arm: Vec3::ZERO, ang_vel: c.ang_vel };
        let apply = button && c.speed_mph >= SPEED_FLOOR_MPH && c.rear_wheels_on_ground;
        if !apply {
            self.time_boosting = 0.0;
            self.kick_time = 0.0;
            self.time_since_kick += c.dt;
            self.in_kick = false;
            return out;
        }
        if c.speed_mph >= p.max_speed_mph {
            self.time_boosting += c.dt;
            return out;
        }
        if self.time_boosting == 0.0 && self.time_since_kick > KICK_COOLDOWN && p.kick_max_start_speed_mph >= c.speed_mph {
            let r = c.speed_mph / p.kick_max_start_speed_mph.max(1e-3);
            let t = p.kick_max_time * (1.0 - r) * (1.0 - r);
            self.kick_time = t.max(p.kick_min_time).min(p.kick_max_time);
        }
        self.in_kick = self.kick_time > self.time_boosting;
        if self.in_kick {
            self.time_since_kick = 0.0;
            out.force = c.rot_fwd * (c.mass * p.kick_acceleration);
            out.arm = local_arm(p.kick_height_offset);
            // wheelie self-limit
            let limit = MAX_WHEELIE_DEG.to_radians().sin();
            if c.rear_left_on_ground && c.rot_fwd.dot(c.ground_normal) > limit {
                let roll = c.rot_right.dot(out.ang_vel);
                if roll < 0.0 {
                    out.ang_vel -= c.rot_right * (roll * WHEELIE_DAMPING);
                }
            }
        } else {
            if c.all_wheels_traction {
                out.force = c.rot_fwd * (c.mass * p.acceleration);
                out.arm = local_arm(p.height_offset);
            }
            self.time_since_kick += c.dt;
            self.kick_time = 0.0;
        }
        self.time_boosting += c.dt;
        out
    }
}
