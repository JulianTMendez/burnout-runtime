//! Boost: a short strong "kick" at boost start (only from low speed, after a cooldown), then a
//! steady push, both as mass x acceleration along the body forward axis applied behind the centre
//! of mass. Ported from `VehiclePhysics::UpdateBoost` (VehiclePhysics.cpp:2575),
//! `ApplyNormalBoostForce` (:2674) and `ApplyBoostKickForce` (:2720). The attribs lanes below are the
//! `BoostAttribs` Vector4 registers (VehicleAttribs.h:253-260).

use glam::Vec3;

/// Speeds in the data are in mph.
pub const MPS_TO_MPH: f32 = 2.2369363;

/// Boost is ignored below this speed (`KF_BOOST_SPEED_FLOOR`, VehiclePhysics.cpp:2578, 5.0 mph).
const SPEED_FLOOR_MPH: f32 = 5.0;
/// Time that must pass since the last kick before another can fire (`KF_KICK_COOLDOWN`, cpp:2580, 2.0 s).
const KICK_COOLDOWN: f32 = 2.0;
/// Wheelie self-limit (`ApplyBoostKickForce`, cpp:2745-2770): kfMaxWheelieAngle 11 deg (@0x82F2A264),
/// kfWheelieLimitDamping 0.15 (@0x82F2A268).
const MAX_WHEELIE_DEG: f32 = 11.0;
const WHEELIE_DAMPING: f32 = 0.15;

#[derive(Debug, Clone)]
pub struct BoostParams {
    /// `mvBoostBase_MaxBoostSpeed_BoostLinearDrag_NormalBoostHeightOffset`.y (`MaxBoostSpeed`), mph.
    /// No force is applied at or above `max_speed_mph * throttle` (cpp:2610-2614).
    pub max_speed_mph: f32,
    /// `mvNormalBoostAcceleration_BoostKickMaxStartSpeed_BoostKickMaxTime_BoostKickMinTime`.x
    /// (`NormalBoostAcceleration`), m/s^2; force = mass x this.
    pub acceleration: f32,
    /// `mvBoostKickAcceleration_BoostKickHeightOffset`.x (`BoostKickAcceleration`), m/s^2.
    pub kick_acceleration: f32,
    /// `mvNormalBoostAcceleration_..`.y (`BoostKickMaxStartSpeed`), mph. Also the speed ratio's divisor.
    pub kick_max_start_speed_mph: f32,
    /// `mvNormalBoostAcceleration_..`.w (`BoostKickMinTime`), s.
    pub kick_min_time: f32,
    /// `mvNormalBoostAcceleration_..`.z (`BoostKickMaxTime`), s.
    pub kick_max_time: f32,
    /// `mvBoostBase_..`.w (`NormalBoostHeightOffset`): height of the normal push above the centre of mass.
    pub height_offset: f32,
    /// `mvBoostKickAcceleration_BoostKickHeightOffset`.y (`BoostKickHeightOffset`): height of the kick.
    pub kick_height_offset: f32,
    /// Distance behind the centre of mass at which the force acts (`-mHalfExtent.z`). The caller's
    /// `local_arm` closure carries it; this field records it for hosts that build the closure from it.
    pub half_length: f32,
}

#[derive(Debug, Clone, Default)]
pub struct BoostState {
    /// `TimeBoosting` (+0x1040 .y).
    pub time_boosting: f32,
    /// `TimeSinceLastBoostKick` (+0x1040 .z).
    pub time_since_kick: f32,
    /// `CurrentBoostKickTime` (+0x1040 .w).
    pub kick_time: f32,
    /// `mbInBoostKick` (+0x10F5). Set by each boosting frame; the not-boosting reset path leaves it alone.
    pub in_kick: bool,
}

/// What the car looks like to the boost update this step.
pub struct BoostContext {
    pub dt: f32,
    pub mass: f32,
    pub speed_mph: f32,
    /// `mTransform.zAxis` (forward), `yAxis` (up) and `xAxis` (right), world space.
    pub rot_fwd: Vec3,
    pub rot_up: Vec3,
    pub rot_right: Vec3,
    /// Both rear wheels on the ground (the `UpdateBoost` master gate, cpp:2586-2592).
    pub rear_wheels_on_ground: bool,
    /// The rear-left road contact is grounded (wheelie self-limit gate, cpp:2750).
    pub rear_left_on_ground: bool,
    /// `mbAllWheelsHaveTraction` (+0x135B), gates the normal push.
    pub all_wheels_traction: bool,
    /// The rear-left road-contact normal (`maWheels[eRearLeftWheel].mNormal`, cpp:2755), the
    /// reference for the nose-up test. It is NOT the above-ground ray normal.
    pub ground_normal: Vec3,
    /// `mAngularVelocity`, world space.
    pub ang_vel: Vec3,
}

/// Result: world force, a lever arm from the centre of mass (body space, the caller rotates it), and
/// the new angular velocity.
pub struct BoostOutput {
    pub force: Vec3,
    pub arm: Vec3,
    pub ang_vel: Vec3,
    /// True when the kick's wheelie self-limit fired this frame. The caller must then also bleed the
    /// body right-axis roll out of `mTotalTorque` and `mTotalAngularImpulse` with [`wheelie_bleed`]
    /// (cpp:2757-2769); `ang_vel` above is already bled.
    pub wheelie_limited: bool,
}

/// The wheelie self-limit's bleed of one body vector (`ApplyBoostKickForce`, cpp:2757-2769). When the
/// component along the body right axis is negative it is cut by `WHEELIE_DAMPING`; a positive component
/// is left alone. Applied to `mAngularVelocity`, `mTotalTorque` and `mTotalAngularImpulse`.
pub fn wheelie_bleed(right: Vec3, v: Vec3) -> Vec3 {
    let roll = right.dot(v);
    if roll < 0.0 {
        v - right * (roll * WHEELIE_DAMPING)
    } else {
        v
    }
}

impl BoostState {
    pub fn new() -> Self {
        BoostState { time_since_kick: 10_000.0, ..Default::default() }
    }

    /// `UpdateBoost` with the throttle at full (`mfBoostMaxSpeedScale` == 1.0).
    pub fn update(&mut self, p: &BoostParams, c: &BoostContext, button: bool, local_arm: impl Fn(f32) -> Vec3) -> BoostOutput {
        self.update_with_throttle(p, c, button, 1.0, local_arm)
    }

    /// `UpdateBoost` (VehiclePhysics.cpp:2575). `throttle` is `lpControls->mfBoostMaxSpeedScale`
    /// (controls +0x34, cpp:2610), which scales the speed cap `MaxBoostSpeed`.
    pub fn update_with_throttle(&mut self, p: &BoostParams, c: &BoostContext, button: bool, throttle: f32, local_arm: impl Fn(f32) -> Vec3) -> BoostOutput {
        let mut out = BoostOutput { force: Vec3::ZERO, arm: Vec3::ZERO, ang_vel: c.ang_vel, wheelie_limited: false };
        let apply = button && c.speed_mph >= SPEED_FLOOR_MPH && c.rear_wheels_on_ground;
        if !apply {
            // Reset path (cpp:2663-2666): TimeBoosting and CurrentBoostKickTime clear, the cooldown runs on.
            self.time_boosting = 0.0;
            self.kick_time = 0.0;
            self.time_since_kick += c.dt;
            return out;
        }
        // At or above the throttle-scaled cap: no force this frame, the timers still advance (cpp:2614, 2658).
        if c.speed_mph >= p.max_speed_mph * throttle {
            self.time_boosting += c.dt;
            return out;
        }
        // Kick eligibility (cpp:2624-2626): a fresh boost, past the cooldown, starting at or below the start speed.
        if self.time_boosting == 0.0 && self.time_since_kick > KICK_COOLDOWN && p.kick_max_start_speed_mph >= c.speed_mph {
            // cpp:2636-2642: (1 - speed/start)^2 scaled by the max time, clamped to [min, max].
            let r = c.speed_mph / p.kick_max_start_speed_mph;
            let t = p.kick_max_time * (1.0 - r) * (1.0 - r);
            self.kick_time = t.max(p.kick_min_time).min(p.kick_max_time);
        }
        // mbInBoostKick = CurrentBoostKickTime > TimeBoosting (cpp:2648).
        self.in_kick = self.kick_time > self.time_boosting;
        if self.in_kick {
            // ApplyBoostKickForce (cpp:2720): resets the cooldown, pushes at the kick height.
            self.time_since_kick = 0.0;
            out.force = c.rot_fwd * (c.mass * p.kick_acceleration);
            out.arm = local_arm(p.kick_height_offset);
            // Wheelie self-limit: sin(11 deg) against the rear-left contact normal (cpp:2750-2770).
            let limit = MAX_WHEELIE_DEG.to_radians().sin();
            if c.rear_left_on_ground && c.rot_fwd.dot(c.ground_normal) > limit {
                out.ang_vel = wheelie_bleed(c.rot_right, out.ang_vel);
                out.wheelie_limited = true;
            }
        } else {
            // ApplyNormalBoostForce (cpp:2674): the push only with all four wheels in traction. The
            // cooldown runs on either way (cpp:2704-2705).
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

#[cfg(test)]
mod tests {
    use super::*;

    fn params() -> BoostParams {
        BoostParams {
            max_speed_mph: 185.0,
            acceleration: 14.0,
            kick_acceleration: 15.0,
            kick_max_start_speed_mph: 100.0,
            kick_min_time: 0.75,
            kick_max_time: 1.0,
            height_offset: 0.0,
            kick_height_offset: 0.5,
            half_length: 2.0,
        }
    }

    fn ctx(speed_mph: f32) -> BoostContext {
        BoostContext {
            dt: 1.0 / 60.0,
            mass: 1000.0,
            speed_mph,
            rot_fwd: Vec3::Z,
            rot_up: Vec3::Y,
            rot_right: Vec3::X,
            rear_wheels_on_ground: true,
            rear_left_on_ground: true,
            all_wheels_traction: true,
            ground_normal: Vec3::Y,
            ang_vel: Vec3::ZERO,
        }
    }

    fn arm(h: f32) -> Vec3 {
        Vec3::new(0.0, h, -2.0)
    }

    #[test]
    fn no_boost_below_the_five_mph_floor_or_with_a_rear_wheel_airborne() {
        let p = params();
        let mut s = BoostState::new();
        assert_eq!(s.update(&p, &ctx(4.0), true, arm).force, Vec3::ZERO);
        let mut c = ctx(50.0);
        c.rear_wheels_on_ground = false;
        assert_eq!(s.update(&p, &c, true, arm).force, Vec3::ZERO);
    }

    #[test]
    fn a_fresh_boost_from_low_speed_kicks_for_a_time_set_by_the_speed() {
        let p = params();
        let mut s = BoostState::new();
        // ratio 10/100 -> (1 - 0.1)^2 * 1.0 = 0.81 s, inside [0.75, 1.0]
        let out = s.update(&p, &ctx(10.0), true, arm);
        assert!(s.in_kick);
        assert!((s.kick_time - 0.81).abs() < 1e-5, "{}", s.kick_time);
        assert!((out.force.z - 1000.0 * 15.0).abs() < 1e-2);
        assert_eq!(out.arm, arm(0.5));
        assert_eq!(s.time_since_kick, 0.0);
        assert!(!out.wheelie_limited);
    }

    #[test]
    fn the_kick_hands_over_to_the_normal_push_once_its_time_has_run_out() {
        let p = params();
        let mut s = BoostState::new();
        let c = ctx(10.0);
        let mut last = None;
        // 0.81 s of kick at 60 Hz; the 60th frame starts at 0.983 s and is past the kick window.
        for _ in 0..60 {
            last = Some(s.update(&p, &c, true, arm));
        }
        let out = last.unwrap();
        assert!(!s.in_kick);
        assert!((out.force.z - 1000.0 * 14.0).abs() < 1e-2);
        assert_eq!(out.arm, arm(0.0));
    }

    #[test]
    fn the_speed_cap_is_scaled_by_the_throttle() {
        let p = params();
        // 150 mph is above the kick start speed, so no kick: only the normal push or the cap.
        let c = ctx(150.0);
        let mut s = BoostState::new();
        // cap 185 * 0.5 = 92.5 mph: at 150 mph there is no force
        assert_eq!(s.update_with_throttle(&p, &c, true, 0.5, arm).force, Vec3::ZERO);
        let mut s = BoostState::new();
        // cap 185 * 1.0: the normal push applies
        let out = s.update_with_throttle(&p, &c, true, 1.0, arm);
        assert!((out.force.z - 1000.0 * 14.0).abs() < 1e-2);
    }

    #[test]
    fn a_kick_that_pitches_the_nose_up_past_eleven_degrees_bleeds_the_roll_rate() {
        let p = params();
        let mut c = ctx(10.0);
        let t = 20.0_f32.to_radians();
        // nose up 20 deg: dot with the ground normal sin(20) > sin(11)
        c.rot_fwd = Vec3::new(0.0, t.sin(), t.cos());
        c.ang_vel = Vec3::new(-1.0, 0.0, 0.0);
        let mut s = BoostState::new();
        let out = s.update(&p, &c, true, arm);
        assert!(out.wheelie_limited);
        assert!((out.ang_vel.x - (-0.85)).abs() < 1e-5, "{}", out.ang_vel.x);
    }

    #[test]
    fn wheelie_bleed_only_touches_a_negative_roll_component() {
        assert_eq!(wheelie_bleed(Vec3::X, Vec3::new(2.0, 1.0, 0.0)), Vec3::new(2.0, 1.0, 0.0));
        assert!((wheelie_bleed(Vec3::X, Vec3::new(-2.0, 1.0, 0.0)).x + 1.7).abs() < 1e-6);
    }
}
