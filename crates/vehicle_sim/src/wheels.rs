//! Wheel spin, brakes, differential limiting and the tyre friction solver, re-implemented from
//! the documented behaviour of the original's wheel code (clean-room; own code). Confidence STRONG:
//! the maths and constants are quoted from the original's image by the notes this follows.
//!
//! Friction model per wheel (HandleWheelPairFriction): contact frame from the road normal and the
//! wheel's roll direction, slip ratio, load from the wheel's sprung mass, grip-curve coefficients,
//! friction cone with static -> dynamic latch, wheel spin reaction clamped at the free-rolling
//! speed, and the reaction on the body applied at the wheel's streamed x/z with the body-roll
//! height offsets.

use crate::body::Body;
use crate::suspension::GRAVITY;
use crate::{GripCurve, TyreParams};
use glam::Vec3;

pub const SPIN_HARD_CLAMP: f32 = 9000.0;
pub const FREEWHEEL_DECEL: f32 = 500.0;
pub const STOPPED_SPIN_EPSILON: f32 = 1.192_092_9e-7;
/// Brake capacity scale and deceleration scale passed to `update_velocity`.
pub const BRAKE_CAPACITY_SCALE: f32 = 100.0;
pub const BRAKE_DECEL_SCALE: f32 = 1000.0;
/// Inertia of a wheel with its share of the drivetrain, normal / burning out.
pub const WHEEL_INERTIA: f32 = 30.0;
pub const BURNOUT_WHEEL_INERTIA: f32 = 200.0;

#[derive(Debug, Clone, Default)]
pub struct WheelDyn {
    /// Spin, rad/s (positive rolls the car forward).
    pub omega: f32,
    /// Torque accumulator (engine drive), integrated into `omega` each step.
    pub torque: f32,
    pub inertia: f32,
    pub inv_inertia: f32,
    /// Wheel locked by the handbrake: does not spin.
    pub locked: bool,
    /// The wheel is being twisted off by a crash (`Wheel::Twist`, mu8State 1). UpdateVelocity and
    /// ApplyFrictionReaction test `mu8State == eWheelInertiaTypeLocked`, and that value is also 1, so a twisting
    /// wheel is held at zero spin like a locked one (Wheel.cpp:450, :565; Wheel.h:53, :174).
    pub twisted: bool,
    /// Visual rotation angle, wrapped to [-pi, pi).
    pub rotation: f32,
    pub broken_adhesion: bool,
    pub body_point_velocity: Vec3,
    pub long_speed: f32,
    pub lat_speed: f32,
    pub surface_speed: f32,
    pub slip: f32,
    pub skid: f32,
    pub force_long_pre: f32,
    pub force_lat_pre: f32,
    pub force_long: f32,
    pub force_lat: f32,
    pub long_dir: Vec3,
    pub lat_dir: Vec3,
}

impl WheelDyn {
    pub fn new() -> Self {
        WheelDyn { inertia: WHEEL_INERTIA, inv_inertia: 1.0 / WHEEL_INERTIA, long_dir: Vec3::Z, lat_dir: Vec3::X, ..Default::default() }
    }

    /// Integrate the accumulated torque, apply brake/freewheel deceleration and the rev limit.
    #[allow(clippy::too_many_arguments)]
    pub fn update_velocity(&mut self, dt: f32, max_angular_velocity: f32, brake_factor: f32, capacity_scale: f32, decel_scale: f32, gas_released: bool, in_reverse: bool) {
        let (inertia, inv_inertia) = (self.inertia, self.inv_inertia);
        let mut candidate = self.omega + self.torque * dt * inv_inertia;
        candidate = candidate.clamp(-SPIN_HARD_CLAMP, SPIN_HARD_CLAMP);
        let sign = if candidate > 0.0 {
            1.0
        } else if candidate >= 0.0 {
            0.0
        } else {
            -1.0
        };
        let momentum = (candidate * inertia).abs();
        let capacity = brake_factor * capacity_scale;
        let keep_spinning = momentum > capacity;
        let decel = if brake_factor > 0.0 {
            decel_scale * brake_factor
        } else if gas_released {
            FREEWHEEL_DECEL
        } else {
            0.0
        };
        let slowed = ((candidate.abs() - decel * dt * inv_inertia).max(0.0)) * sign;
        let mut result = if keep_spinning { slowed } else { 0.0 };
        if !in_reverse && result < 0.0 {
            result = 0.0;
        }
        if max_angular_velocity >= 0.0 {
            result = result.min(max_angular_velocity);
        } else {
            result = result.max(max_angular_velocity);
        }
        if self.locked || self.twisted {
            result = 0.0;
        }
        self.omega = result;
        self.torque = 0.0;
        let keep_inertia = keep_spinning || candidate.abs() < STOPPED_SPIN_EPSILON;
        self.inertia = if keep_inertia { inertia } else { 0.0 };
        self.inv_inertia = if keep_inertia { inv_inertia } else { 0.0 };
    }

    /// Spin reaction of the tyre force, stopping at the free-rolling speed.
    pub fn apply_friction_reaction(&mut self, wheel_torque: f32, road_long_speed: f32, radius: f32, dt: f32) {
        let rolling = if radius != 0.0 { road_long_speed / radius } else { 0.0 };
        let mut new_omega = self.omega + wheel_torque * self.inv_inertia * dt;
        if (self.omega - rolling >= 0.0) != (new_omega - rolling >= 0.0) {
            new_omega = rolling;
        }
        if self.locked || self.twisted {
            new_omega = 0.0;
        }
        self.omega = new_omega;
    }
}

/// Clamp two driven wheels' spins into a +-10 % band around their average.
pub fn limit_differential(a: &mut f32, b: &mut f32) {
    let avg = (*a + *b) * 0.5;
    let half = avg.abs() * 0.1;
    let (lo, hi) = (avg - half, avg + half);
    *a = a.clamp(lo, hi);
    *b = b.clamp(lo, hi);
}

/// Everything the friction solver needs about one wheel.
pub struct FrictionWheel<'a> {
    pub dynamics: &'a mut WheelDyn,
    pub tyre: &'a TyreParams,
    pub radius: f32,
    /// Streamed (rest) position relative to the centre of mass; x and z place the forces.
    pub streamed: Vec3,
    pub normal: Vec3,
    pub contact_point: Vec3,
    pub mass_on_wheel: f32,
    pub close_to_ground: bool,
    pub has_traction: bool,
    pub surface_grip: f32,
}

/// Solve the tyre forces of one wheel pair and apply them to the body (torque about the centre of
/// mass from the body-roll height offsets, plus the linear force scaled by
/// `linear_multiplier`). `roll_direction` is the direction the pair rolls in.
#[allow(clippy::too_many_arguments)]
pub fn handle_wheel_pair_friction(body: &mut Body, wheels: [FrictionWheel; 2], roll_direction: Vec3, down_force: f32, dt: f32, most_wheels_have_traction: bool, crashing: bool, drifting: bool, long_height: f32, lat_height: f32, linear_multiplier: f32) {
    struct Solve {
        long_dir: Vec3,
        lat_dir: Vec3,
        enabled: bool,
        long_final: f32,
        lat_final: f32,
    }
    let mut solves = Vec::with_capacity(2);
    for w in wheels {
        let n = w.normal.normalize_or_zero();
        let lat = n.cross(roll_direction).normalize_or_zero();
        let lng = lat.cross(n).normalize_or_zero();
        let r = w.contact_point - body.pos;
        let vel = body.lin + body.ang.cross(r);
        let long_speed = vel.dot(lng);
        let lat_speed = vel.dot(lat);
        let surf = w.dynamics.omega * w.radius;
        let denom = long_speed.abs().max(1.0);
        let long_slip = (surf - long_speed) / denom;
        let load = (w.mass_on_wheel * GRAVITY * w.normal.y).max(0.0);
        let lat_curve = if drifting { GripCurve { peak_slip: w.tyre.drift_peak_slip, ..w.tyre.lat } } else { w.tyre.lat };
        let long_coef = w.tyre.long.coef(long_slip);
        let lat_coef = lat_curve.coef(-lat_speed);
        let long_force = long_coef * load * (long_speed - surf).abs();
        let lat_force = lat_coef * load * lat_speed.abs();
        let adhesive = w.tyre.adhesive_limit * w.surface_grip;
        let n_plus = load + down_force;
        let mu = if w.dynamics.broken_adhesion { w.tyre.dynamic_mu } else { w.tyre.static_mu };
        let cone_cap = (mu * n_plus).min(adhesive);
        let scale_cap = (w.tyre.dynamic_mu * n_plus).min(adhesive);
        let cone = long_force * long_force + lat_force * lat_force > cone_cap * cone_cap;
        let (mut long_final, mut lat_final) = (long_force, lat_force);
        if cone {
            let biased = lat_force * (1.0 - w.tyre.long_force_bias);
            let f = lng * long_force + lat * biased;
            let capped = f.normalize_or_zero() * scale_cap;
            long_final = capped.dot(lng);
            lat_final = capped.dot(lat);
        }
        let enabled = if crashing { w.has_traction } else { most_wheels_have_traction && w.close_to_ground && w.normal.y > 0.5 };
        let d = w.dynamics;
        d.long_dir = lng;
        d.lat_dir = lat;
        d.surface_speed = surf;
        if enabled {
            d.long_speed = long_speed;
            d.lat_speed = lat_speed;
            d.slip = long_slip;
            d.force_long_pre = long_force;
            d.force_lat_pre = lat_force;
            d.force_long = long_final;
            d.force_lat = lat_final;
            d.broken_adhesion = cone;
            let torque = -long_final * w.radius;
            d.apply_friction_reaction(torque, long_speed, w.radius, dt);
            d.skid = ((lat_speed.abs() / 15.0 + (long_slip * 0.9).abs()) * (denom / 0.5).min(1.0)).min(1.0);
        } else {
            d.long_speed = 0.0;
            d.lat_speed = 0.0;
            d.slip = 0.0;
            d.force_long_pre = 0.0;
            d.force_lat_pre = 0.0;
            d.force_long = 0.0;
            d.force_lat = 0.0;
            d.broken_adhesion = false;
            d.apply_friction_reaction(0.0, 0.0, w.radius, dt);
            d.skid = 0.0;
        }
        solves.push((Solve { long_dir: lng, lat_dir: lat, enabled, long_final, lat_final }, w.streamed));
    }
    for (s, streamed) in solves {
        if !s.enabled {
            continue;
        }
        let points = [Vec3::new(streamed.x, long_height, streamed.z), Vec3::new(streamed.x, lat_height, streamed.z)];
        let forces = [s.long_dir * s.long_final, s.lat_dir * s.lat_final];
        for k in 0..2 {
            let arm = body.rot * points[k];
            body.add_world_torque(arm.cross(forces[k]));
            body.add_world_force(forces[k] * linear_multiplier);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fw<'a>(d: &'a mut WheelDyn, tyre: &'a TyreParams, x: f32) -> FrictionWheel<'a> {
        FrictionWheel { dynamics: d, tyre, radius: 0.325, streamed: Vec3::new(x, -0.4, 1.3), normal: Vec3::Y, contact_point: Vec3::new(x, 0.0, 1.3), mass_on_wheel: 340.0, close_to_ground: true, has_traction: true, surface_grip: 1.0 }
    }

    #[test]
    fn a_braked_wheel_stops_and_a_free_wheel_keeps_spinning() {
        let mut w = WheelDyn::new();
        w.omega = 50.0;
        // free wheel, gas on: keeps its spin
        w.update_velocity(1.0 / 60.0, 1000.0, 0.0, BRAKE_CAPACITY_SCALE, BRAKE_DECEL_SCALE, false, false);
        assert!((w.omega - 50.0).abs() < 1e-3);
        // gas released: slows a little (500 rad/s^2 * inv inertia)
        w.update_velocity(1.0 / 60.0, 1000.0, 0.0, BRAKE_CAPACITY_SCALE, BRAKE_DECEL_SCALE, true, false);
        assert!(w.omega < 50.0 && w.omega > 49.0);
        // strong brake with enough capacity stops the wheel dead and latches the inertia lanes
        let mut b = WheelDyn::new();
        b.omega = 2.0;
        b.update_velocity(1.0 / 60.0, 1000.0, 1.0, BRAKE_CAPACITY_SCALE, BRAKE_DECEL_SCALE, false, false);
        assert_eq!(b.omega, 0.0);
    }

    #[test]
    fn a_twisting_wheel_is_held_at_zero_spin_like_a_locked_one() {
        let mut w = WheelDyn::new();
        w.omega = 40.0;
        w.twisted = true;
        w.torque = 500.0;
        w.update_velocity(1.0 / 60.0, 1000.0, 0.0, BRAKE_CAPACITY_SCALE, BRAKE_DECEL_SCALE, false, false);
        assert_eq!(w.omega, 0.0);
        w.apply_friction_reaction(300.0, 20.0, 0.325, 1.0 / 60.0);
        assert_eq!(w.omega, 0.0);
        w.twisted = false;
        w.apply_friction_reaction(300.0, 20.0, 0.325, 1.0 / 60.0);
        assert!(w.omega != 0.0);
    }

    #[test]
    fn engine_torque_spins_the_wheel_up_through_its_inertia() {
        let mut w = WheelDyn::new();
        w.torque = 300.0;
        w.update_velocity(1.0, 1000.0, 0.0, BRAKE_CAPACITY_SCALE, BRAKE_DECEL_SCALE, false, false);
        assert!((w.omega - 10.0).abs() < 1e-4); // 300 / 30
    }

    #[test]
    fn differential_keeps_both_wheels_within_ten_percent() {
        let (mut a, mut b) = (100.0, 10.0);
        limit_differential(&mut a, &mut b);
        assert!((a - 60.5).abs() < 1e-3 && (b - 49.5).abs() < 1e-3, "{a} {b}");
    }

    #[test]
    fn friction_reaction_never_crosses_the_rolling_speed() {
        let mut w = WheelDyn::new();
        w.omega = 30.0; // faster than the road (6 m/s / r 0.3 = 20 rad/s)
        // an enormous braking torque would drive it far below the rolling speed; it lands on it instead
        w.apply_friction_reaction(-1e6, 6.0, 0.3, 1.0 / 60.0);
        assert!((w.omega - 20.0).abs() < 1e-4, "{}", w.omega);
    }

    #[test]
    fn a_rolling_car_with_no_slip_gets_no_tyre_force() {
        let tyre = TyreParams::placeholder_front();
        let mut body = Body::new(1360.0, Vec3::new(0.9, 0.6, 2.3), Vec3::new(0.0, 0.7, 0.0));
        body.lin = Vec3::new(0.0, 0.0, 20.0);
        let mut d0 = WheelDyn::new();
        let mut d1 = WheelDyn::new();
        d0.omega = 20.0 / 0.325;
        d1.omega = 20.0 / 0.325;
        let w0 = fw(&mut d0, &tyre, -0.79);
        let w1 = fw(&mut d1, &tyre, 0.79);
        handle_wheel_pair_friction(&mut body, [w0, w1], Vec3::Z, 0.0, 1.0 / 60.0, true, false, false, -0.2, -0.055, 1.0);
        body.calculate_new_velocity(1.0 / 60.0);
        assert!((body.lin.z - 20.0).abs() < 1e-3, "speed changed to {}", body.lin.z);
        assert!(d0.force_long.abs() < 1e-3 && d0.force_lat.abs() < 1e-3);
    }

    #[test]
    fn sideways_motion_produces_a_restoring_lateral_force() {
        let tyre = TyreParams::placeholder_front();
        let mut body = Body::new(1360.0, Vec3::new(0.9, 0.6, 2.3), Vec3::new(0.0, 0.7, 0.0));
        body.lin = Vec3::new(3.0, 0.0, 20.0); // sliding toward +x
        let mut d0 = WheelDyn::new();
        let mut d1 = WheelDyn::new();
        d0.omega = 20.0 / 0.325;
        d1.omega = 20.0 / 0.325;
        let (w0, w1) = (fw(&mut d0, &tyre, -0.79), fw(&mut d1, &tyre, 0.79));
        handle_wheel_pair_friction(&mut body, [w0, w1], Vec3::Z, 0.0, 1.0 / 60.0, true, false, false, -0.2, -0.055, 1.0);
        body.calculate_new_velocity(1.0 / 60.0);
        assert!(body.lin.x < 3.0, "sideways speed not reduced: {}", body.lin.x);
    }

    #[test]
    fn friction_cone_is_tested_at_static_mu_and_rescaled_to_dynamic_mu() {
        // Static 2.0 decides the cone is exceeded; the force is then capped at dynamic 1.0 * (N + downforce).
        let mut tyre = TyreParams::placeholder_front();
        tyre.static_mu = 2.0;
        tyre.dynamic_mu = 1.0;
        let mut body = Body::new(1360.0, Vec3::new(0.9, 0.6, 2.3), Vec3::new(0.0, 0.7, 0.0));
        let mut d0 = WheelDyn::new();
        let mut d1 = WheelDyn::new();
        // 32.5 m/s of surface speed against a standing car: a huge longitudinal slip
        d0.omega = 100.0;
        d1.omega = 100.0;
        let (w0, w1) = (fw(&mut d0, &tyre, -0.79), fw(&mut d1, &tyre, 0.79));
        handle_wheel_pair_friction(&mut body, [w0, w1], Vec3::Z, 0.0, 1.0 / 60.0, true, false, false, -0.2, -0.055, 1.0);
        let load = 340.0 * GRAVITY;
        let total = d0.force_long.hypot(d0.force_lat);
        assert!(d0.broken_adhesion);
        assert!((total - tyre.dynamic_mu * load).abs() < 0.05, "{total}");
    }
}
