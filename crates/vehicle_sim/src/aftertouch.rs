//! Aftertouch: the player steers a crashing car in the air and the game pushes it by world-space
//! forces and lever impulses. Vehicle side only (the force, the lever impulses and the gates);
//! the showtime state machine (bounce, launch, boost meter) lives in `bp_events::modes::showtime`.
//!
//! Decomp sources (all under `b5-decomp/src/GameSource/Physics/VehicleManager/`):
//! - `VehiclePhysics/RaceCarPhysics.cpp` `RaceCarPhysics::UpdateAftertouch` @0x8262EBE8, the
//!   body this module follows. Gates at 0x8262EC1C..EC4C (`IsCrashing`, `!mbIsOnStartLine`,
//!   `IsPlayerVehicleActuallyInShowtime`), the camera-axis flattening at 0x8262EC54..ED28, the
//!   enable scale at 0x8262ED98..EE4C, the sixaxis tilt at 0x8262EE7C..EEDC, the combined world
//!   force at 0x8262EEE4..F1FC, the aim for target assist at 0x8262F26C..F2C8, the yaw angular
//!   impulse at 0x8262F2D0..F38C, the two lever impulses at 0x8262F394..F5D0 and the showtime tail
//!   (`UpdateShowtimePhysics`) at 0x8262F5D4.
//! - `SharedIO/BrnPlayerDriverControls.cpp` `GetAftertouchValues` @0x825B2E88 (the stick mapping).
//! - `VehiclePhysics/RaceCarPhysics.cpp` constants block (`KF_AT_*`, `KF_AIRTIME_GATE`, ...),
//!   each one annotated there with its `flt_...` literal address.
//! - `VehicleManager::ProcessAftertouchEvents` @0x82633DE8 (event 76 publishes the stick values
//!   and event 53 reports the one-shot sixaxis tilt latch; `ProcessAftertouchEvents` is the only
//!   reader of `msPlayerParams.mbSixaxisTiltApplied`).
//!
//! Confidence: the arithmetic, constants and gates follow the image-attested decomp comments.
//! The camera basis is an input here (the decomp takes it from the camera matrix; the Rust car has
//! no camera). The yaw angular impulse is structurally zero in retail (see
//! [`AftertouchOutput`]), so it is not emitted.

use glam::Vec3;

/// `KF_STICK_AFTERTOUCH_MODIFIER` (`BrnPlayerDriverControls::KF_STICK_AFTERTOUCH_MODIFIER`,
/// RaceCarPhysics/BrnPlayerDriverControls.cpp:20): the stick scale of `GetAftertouchValues`.
pub const STICK_AFTERTOUCH_MODIFIER: f32 = 0.25;
/// flt_82F2A308: yaw force scale (negated at use).
pub const FORCE_YAW: f32 = 12000.0;
/// flt_82F2A30C: pitch-up force scale (pitch >= 0, negated at use).
pub const FORCE_PITCH_UP: f32 = 8000.0;
/// flt_82F2A310: pitch-down force scale (pitch < 0, negated at use).
pub const FORCE_PITCH_DOWN: f32 = 20000.0;
/// flt_82F2A314: |SIXAXIS tilt| must reach this to count (airborne only).
pub const TILT_GATE: f32 = 0.2;
/// flt_82F2A318: yaw added per sign of the tilt.
pub const TILT_GAIN: f32 = 0.2;
/// flt_82F2A304 (`KF_AT_ROLL_SCALAR`): multiplies the aftertouch scalar in the yaw angular impulse.
pub const ROLL_SCALAR: f32 = -2000.0;
/// flt_82F2A2FC: |yaw| lever impulse scale.
pub const LEVER_IMPULSE_YAW: f32 = 1400.0;
/// flt_82F2A300: |pitch| lever impulse scale.
pub const LEVER_IMPULSE_PITCH: f32 = 1400.0;
/// flt_8208FA0C: lever arm offset in metres, along the camera X or Z axis.
pub const LEVER_ARM: f32 = 4.0;
/// unk_82FB8830 <- flt_82005548: force multiplier while bounce-boosting in showtime.
pub const BOOST_MULTIPLIER: f32 = 2.5;
/// flt_82F2A2B4: force multiplier outside showtime (then faded by alignment with the velocity).
pub const NONSHOWTIME_SCALE: f32 = 1.5;
/// flt_82F2A2D0: enable factor in showtime, not boosting, when the car has been airborne for longer
/// than [`AIRTIME_GATE`].
pub const ENABLE_AIR_FACTOR: f32 = 0.4;
/// flt_82F2A2D4: enable factor in showtime, not boosting, otherwise.
pub const ENABLE_GROUND_FACTOR: f32 = 0.1;
/// flt_82F2A2F8: time in air (`+0x1060.z`) above which the air factor applies.
pub const AIRTIME_GATE: f32 = 0.5;
/// flt_82001D9C: the pitch-up lever impulse is only applied this close to the ground, unless the
/// pitch is not upward.
pub const PITCH_NEAR_GROUND: f32 = 2.0;
/// `FLT_EPSILON`, the lane test the decomp uses before each force and impulse.
const FLT_EPSILON: f32 = f32::EPSILON;

/// The driver-control inputs `UpdateAftertouch` reads (`BrnVehicleDriverControls` layout).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct AftertouchControls {
    /// `mfSteering` (+0x10).
    pub steering: f32,
    /// `mfForwardSteering` (+0x14): the pad's in-air pitch stick.
    pub forward_steering: f32,
    /// `mfRequestedGas` (+0x1C).
    pub requested_gas: f32,
    /// `mfBrake` (+0x08).
    pub brake: f32,
    /// `mbIsSteeringWheel` (+0x41): the wheel form of the pitch axis (`gas - brake`).
    pub is_steering_wheel: bool,
    /// `mbIsOnStartLine` (+0x40): aftertouch is off on the start line.
    pub on_start_line: bool,
    /// `mfAftertouchLevel` (+0x20): the enable, `GetAftertouchEnable()`.
    pub enable: f32,
}

/// The `(yaw, pitch, scalar)` triple of `GetAftertouchValues` @0x825B2E88.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AftertouchValues {
    pub yaw: f32,
    pub pitch: f32,
    /// The third out-parameter. Both arms of the console leaf write `0.0` (flt_82001CC0), so the
    /// yaw angular impulse it scales is always the zero vector.
    pub scalar: f32,
}

/// `GetAftertouchValues` @0x825B2E88, store for store:
/// - `yaw = steering * 0.25`;
/// - `pitch = forward_steering * -0.25` for a pad, `(requested_gas - brake) * -0.25` for a wheel
///   (the choice is `this->mbIsSteeringWheel` at +0x41; the bool argument the callers pass is
///   never read by the console leaf);
/// - `scalar = 0.0`.
pub fn aftertouch_values(c: &AftertouchControls) -> AftertouchValues {
    let yaw = c.steering * STICK_AFTERTOUCH_MODIFIER;
    let pitch = if c.is_steering_wheel {
        (c.requested_gas - c.brake) * -STICK_AFTERTOUCH_MODIFIER
    } else {
        c.forward_steering * -STICK_AFTERTOUCH_MODIFIER
    };
    AftertouchValues { yaw, pitch, scalar: 0.0 }
}

/// The per-frame state `UpdateAftertouch` reads from the car, the showtime singleton and the
/// caller.
#[derive(Debug, Clone, Copy)]
pub struct AftertouchFrame {
    /// `this->IsCrashing()` (+0x710). False bails the whole body.
    pub is_crashing: bool,
    /// The vtbl+0x14 `IsPlayerVehicleActuallyInShowtime` (0x8262EC4C). False bails the whole body.
    pub actually_in_showtime: bool,
    /// `mbPlayerCarInShowtime` (+0x140C): selects the showtime scale and the showtime tail.
    pub player_in_showtime: bool,
    /// `IsBounceBoosting()` (virtual): the bounce-boost multiplier and the enable scale skip.
    pub bounce_boosting: bool,
    /// `mvTimeStandingStill_..z` (+0x1060.z): seconds the car has been in the air.
    pub time_in_air: f32,
    /// `mbHasAir` (+0x1350): the sixaxis tilt only counts while airborne.
    pub has_air: bool,
    /// The caller's `lbDoForceAdditiveAftertouch`: `VehicleManager::mbAftertouchIsForceAdditive`
    /// and the player car (0x8262EC.. caller side, `UpdateCrashing`).
    pub force_additive: bool,
    /// The sixaxis tilt `GetSixaxisTilt()` (lfs +0x18). Only read while airborne.
    pub sixaxis_tilt: f32,
    /// The camera X and Z axes as the caller passes them. They are flattened and normalised here
    /// (`lvCameraX.y = 0`, then `Normalize`).
    pub camera_x: Vec3,
    pub camera_z: Vec3,
    /// The car's world position (`mTransform.Pos()`), the origin of the lever arms.
    pub position: Vec3,
    /// The car's world linear velocity, for the non-showtime alignment fade.
    pub linear_velocity: Vec3,
    /// `mAboveGroundTestResult.mfVerticalDistance` when `mbValid` (+0x590 / +0x598). `None`
    /// means not valid.
    pub above_ground_distance: Option<f32>,
    /// The frame step (`lvfTimeStep.x`).
    pub dt: f32,
}

/// A world-space impulse at a world point (`AddLocalImpulse(.., WORLD_SPACE, .., WORLD_SPACE)`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WorldImpulse {
    pub impulse: Vec3,
    pub at: Vec3,
}

/// What `UpdateAftertouch` asks the car to do this step.
#[derive(Debug, Clone, PartialEq)]
pub struct AftertouchOutput {
    /// The enable after the showtime / airtime scale (`lfEnable`). Also the `dt`/enable factor
    /// of the lever impulses.
    pub enable: f32,
    /// The combined world-space force (`AddWorldSpaceForce`), if it survives the epsilon test.
    pub world_force: Option<Vec3>,
    /// Lever impulse 1, roll from yaw (worldUp * |yaw| * 1400 * dt * enable at carPos +/-
    /// cameraX * 4).
    pub roll_impulse: Option<WorldImpulse>,
    /// Lever impulse 2, wheelie from pitch (worldUp * |pitch| * 1400 * dt * enable at carPos +/-
    /// cameraZ * 4), gated on the near-ground test.
    pub pitch_impulse: Option<WorldImpulse>,
    /// The target-assist aim direction, `normalize(-(cameraX * yaw + cameraZ * pitch))` (zero when
    /// degenerate). Only in showtime. `UpdateTargetAssist` itself is not ported here.
    pub aim: Option<Vec3>,
    /// Set when the sixaxis tilt was applied. The caller latches it for event 53
    /// (`ProcessAftertouchEvents`: byte_82FB848A).
    pub sixaxis_tilt_applied: bool,
    /// The showtime tail: `UpdateShowtimePhysics` runs when `player_in_showtime`.
    pub run_showtime_physics: bool,
}

impl AftertouchOutput {
    fn nothing(enable: f32, run_showtime_physics: bool) -> Self {
        AftertouchOutput {
            enable,
            world_force: None,
            roll_impulse: None,
            pitch_impulse: None,
            aim: None,
            sixaxis_tilt_applied: false,
            run_showtime_physics,
        }
    }
}

/// The enable scale of `UpdateAftertouch` (0x8262EDDC..EE4C): in showtime and not bounce-boosting,
/// the enable is multiplied by 0.4 when the car has been airborne for more than 0.5 s, else 0.1.
/// Outside that case it is unchanged.
pub fn scaled_enable(enable: f32, player_in_showtime: bool, bounce_boosting: bool, time_in_air: f32) -> f32 {
    if player_in_showtime && !bounce_boosting {
        let factor = if time_in_air > AIRTIME_GATE { ENABLE_AIR_FACTOR } else { ENABLE_GROUND_FACTOR };
        enable * factor
    } else {
        enable
    }
}

/// The camera axis the decomp uses: the horizontal part, normalised. Degenerate input gives zero.
pub fn ground_axis(axis: Vec3) -> Vec3 {
    Vec3::new(axis.x, 0.0, axis.z).normalize_or_zero()
}

/// The sixaxis tilt yaw term (0x8262EE7C..EEDC): `sign(tilt) * 0.2` when `|tilt| >= 0.2`, with the
/// sign taken by `fsel` (exactly 0 for a zero tilt). Returns `(yaw_delta, applied)`.
pub fn sixaxis_tilt_yaw(tilt: f32) -> (f32, bool) {
    if tilt.abs() < TILT_GATE {
        return (0.0, false);
    }
    let sign = if tilt == 0.0 {
        0.0
    } else if tilt >= 0.0 {
        1.0
    } else {
        -1.0
    };
    (sign * TILT_GAIN, true)
}

/// `UpdateAftertouch` @0x8262EBE8, as a pure function of the frame. Returns what the car should
/// apply; the caller applies it with `Body::add_world_force` and `Body::add_local_impulse`.
///
/// The yaw angular impulse (0x8262F2D0) is not returned: its scalar is always zero in the console
/// (see [`AftertouchValues::scalar`]), so the impulse vector is zero and the decomp's epsilon guard
/// skips it.
pub fn update_aftertouch(c: &AftertouchControls, f: &AftertouchFrame) -> AftertouchOutput {
    // Gates: each one bails the whole body (0x8262EC1C, EC28, EC4C).
    if !f.is_crashing || c.on_start_line || !f.actually_in_showtime {
        return AftertouchOutput::nothing(c.enable, false);
    }
    // Only the showtime tail runs past this point in the caller; the force body needs nothing else.
    let run_showtime_physics = f.player_in_showtime;

    let cam_x = ground_axis(f.camera_x);
    let cam_z = ground_axis(f.camera_z);
    let enable = scaled_enable(c.enable, f.player_in_showtime, f.bounce_boosting, f.time_in_air);

    if !(f.force_additive && enable > 0.0) {
        return AftertouchOutput::nothing(enable, run_showtime_physics);
    }

    let mut values = aftertouch_values(c);

    // Sixaxis tilt: airborne only. It adds to the yaw and latches the notification.
    let mut sixaxis_tilt_applied = false;
    if f.has_air {
        let (delta, applied) = sixaxis_tilt_yaw(f.sixaxis_tilt);
        if applied {
            values.yaw += delta;
            sixaxis_tilt_applied = true;
        }
    }

    // One combined world force: cameraX * yaw * -12000 + cameraZ * pitch * -(8000 or 20000), both
    // times enable.
    let pitch_scale = if values.pitch >= 0.0 { FORCE_PITCH_UP } else { FORCE_PITCH_DOWN };
    let mut force = cam_x * (values.yaw * -FORCE_YAW * enable) + cam_z * (values.pitch * -pitch_scale * enable);

    if f.player_in_showtime {
        if f.bounce_boosting {
            force *= BOOST_MULTIPLIER;
        }
    } else {
        // Outside showtime: x1.5, then faded by the alignment with the velocity when they point the
        // same way (1 - dot), kept at full strength when they oppose.
        force *= NONSHOWTIME_SCALE;
        let mag_sq = force.length_squared();
        if mag_sq > FLT_EPSILON {
            let vel_sq = f.linear_velocity.length_squared();
            let dot = if vel_sq > 0.0 {
                (force / mag_sq.sqrt()).dot(f.linear_velocity / vel_sq.sqrt())
            } else {
                0.0
            };
            force *= if dot < 0.0 { 1.0 } else { 1.0 - dot };
        }
    }
    let world_force = (force.length_squared() > FLT_EPSILON).then_some(force);

    // Showtime aim for target assist: normalize(-(cameraX * yaw + cameraZ * pitch)), zero if degenerate.
    let aim = f.player_in_showtime.then(|| {
        let a = -(cam_x * values.yaw + cam_z * values.pitch);
        a.normalize_or_zero()
    });

    // Yaw angular impulse: worldUp * scalar * -2000 * dt * enable. scalar == 0, so it is never applied.
    debug_assert_eq!(values.scalar, 0.0);

    // Lever impulse 1: roll from yaw, at carPos +/- cameraX * 4 (sign of yaw).
    let roll_impulse = {
        let impulse = Vec3::Y * (values.yaw.abs() * LEVER_IMPULSE_YAW * f.dt * enable);
        let at = if values.yaw > 0.0 { f.position + cam_x * LEVER_ARM } else { f.position - cam_x * LEVER_ARM };
        (impulse.length_squared() > FLT_EPSILON).then_some(WorldImpulse { impulse, at })
    };

    // Lever impulse 2: wheelie from pitch, pitch-up only near the ground.
    let near_ground = matches!(f.above_ground_distance, Some(d) if d < PITCH_NEAR_GROUND);
    let pitch_impulse = if near_ground || !(values.pitch > 0.0) {
        let impulse = Vec3::Y * (values.pitch.abs() * LEVER_IMPULSE_PITCH * f.dt * enable);
        let at = if values.pitch > 0.0 { f.position + cam_z * LEVER_ARM } else { f.position - cam_z * LEVER_ARM };
        (impulse.length_squared() > FLT_EPSILON).then_some(WorldImpulse { impulse, at })
    } else {
        None
    };

    AftertouchOutput {
        enable,
        world_force,
        roll_impulse,
        pitch_impulse,
        aim,
        sixaxis_tilt_applied,
        run_showtime_physics,
    }
}

/// What the host supplies each frame for a crashing car under the player's aftertouch
/// (camera basis, showtime state, pad/wheel stick). `Car::update_crashing` combines it with its
/// own air and ground state and applies the result.
#[derive(Debug, Clone, Copy)]
pub struct AftertouchHost {
    pub controls: AftertouchControls,
    pub actually_in_showtime: bool,
    pub player_in_showtime: bool,
    pub bounce_boosting: bool,
    pub force_additive: bool,
    pub sixaxis_tilt: f32,
    pub camera_x: Vec3,
    pub camera_z: Vec3,
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: f32 = 1.0 / 60.0;

    fn controls(steering: f32) -> AftertouchControls {
        AftertouchControls { steering, enable: 1.0, ..Default::default() }
    }

    fn frame() -> AftertouchFrame {
        AftertouchFrame {
            is_crashing: true,
            actually_in_showtime: true,
            player_in_showtime: true,
            bounce_boosting: false,
            time_in_air: 0.0,
            has_air: false,
            force_additive: true,
            sixaxis_tilt: 0.0,
            camera_x: Vec3::X,
            camera_z: Vec3::Z,
            position: Vec3::new(10.0, 2.0, -5.0),
            linear_velocity: Vec3::ZERO,
            above_ground_distance: None,
            dt: DT,
        }
    }

    fn close(a: f32, b: f32) -> bool {
        (a - b).abs() <= 1e-3 * (1.0 + b.abs())
    }

    fn close_v(a: Vec3, b: Vec3) -> bool {
        close(a.x, b.x) && close(a.y, b.y) && close(a.z, b.z)
    }

    #[test]
    fn stick_mapping_pad_and_wheel() {
        // GetAftertouchValues: yaw = steering * 0.25 (both forms)
        let pad = AftertouchControls { steering: 0.8, forward_steering: 0.4, requested_gas: 1.0, brake: 0.2, ..Default::default() };
        let v = aftertouch_values(&pad);
        assert!(close(v.yaw, 0.2));
        assert!(close(v.pitch, -0.1), "pad pitch = forward_steering * -0.25, got {}", v.pitch);
        assert_eq!(v.scalar, 0.0);

        let wheel = AftertouchControls { is_steering_wheel: true, ..pad };
        let w = aftertouch_values(&wheel);
        assert!(close(w.yaw, 0.2));
        assert!(close(w.pitch, -0.25 * (1.0 - 0.2)), "wheel pitch = (gas - brake) * -0.25, got {}", w.pitch);
    }

    #[test]
    fn enable_scale_in_showtime_follows_airtime() {
        assert!(close(scaled_enable(1.0, true, false, 0.6), ENABLE_AIR_FACTOR));
        assert!(close(scaled_enable(1.0, true, false, 0.2), ENABLE_GROUND_FACTOR));
        // bounce-boosting leaves the enable alone
        assert_eq!(scaled_enable(1.0, true, true, 0.6), 1.0);
        // not in showtime: unchanged
        assert_eq!(scaled_enable(1.0, false, false, 0.0), 1.0);
    }

    #[test]
    fn gates_bail_the_whole_body() {
        let mut f = frame();
        f.is_crashing = false;
        assert!(update_aftertouch(&controls(1.0), &f).world_force.is_none());

        let mut f = frame();
        f.actually_in_showtime = false;
        let o = update_aftertouch(&controls(1.0), &f);
        assert!(o.world_force.is_none() && o.aim.is_none() && !o.run_showtime_physics);

        let c = AftertouchControls { on_start_line: true, ..controls(1.0) };
        assert!(update_aftertouch(&c, &frame()).world_force.is_none());
    }

    #[test]
    fn yaw_pushes_along_camera_x_with_the_12000_scale() {
        // steering 1.0 -> yaw 0.25. Airborne for 1 s in showtime -> enable 0.4.
        let mut f = frame();
        f.time_in_air = 1.0;
        let o = update_aftertouch(&controls(1.0), &f);
        assert!(close(o.enable, 0.4));
        // yaw * -12000 * enable = 0.25 * -12000 * 0.4 = -1200 along +x
        assert!(close_v(o.world_force.unwrap(), Vec3::new(-1200.0, 0.0, 0.0)), "{:?}", o.world_force);
    }

    #[test]
    fn pitch_down_uses_the_20000_scale() {
        // wheel with gas 1, brake 0: pitch = 1 * -0.25 = -0.25 -> scale 20000 -> +Z * 5000 * enable
        let mut f = frame();
        f.time_in_air = 1.0;
        let c = AftertouchControls { is_steering_wheel: true, requested_gas: 1.0, enable: 1.0, ..Default::default() };
        let o = update_aftertouch(&c, &f);
        assert!(close_v(o.world_force.unwrap(), Vec3::new(0.0, 0.0, 5000.0 * 0.4)), "{:?}", o.world_force);
    }

    #[test]
    fn pitch_up_uses_the_8000_scale() {
        // wheel with brake 1: pitch = -1 * -0.25 = +0.25 -> scale 8000 -> -Z * 2000 * enable
        let mut f = frame();
        f.time_in_air = 1.0;
        let c = AftertouchControls { is_steering_wheel: true, brake: 1.0, enable: 1.0, ..Default::default() };
        let o = update_aftertouch(&c, &f);
        assert!(close_v(o.world_force.unwrap(), Vec3::new(0.0, 0.0, -2000.0 * 0.4)), "{:?}", o.world_force);
    }

    #[test]
    fn bounce_boost_multiplies_the_force_by_2_5() {
        let mut f = frame();
        f.bounce_boosting = true;
        let o = update_aftertouch(&controls(1.0), &f);
        // enable not scaled while boosting: 0.25 * -12000 * 1.0 * 2.5 = -7500
        assert!(close(o.world_force.unwrap().x, -7500.0), "{:?}", o.world_force);
    }

    #[test]
    fn camera_height_is_flattened_before_use() {
        let mut f = frame();
        f.camera_x = Vec3::new(3.0, 9.0, 0.0);
        f.time_in_air = 1.0;
        let o = update_aftertouch(&controls(1.0), &f);
        assert!(close_v(o.world_force.unwrap(), Vec3::new(-1200.0, 0.0, 0.0)));
    }

    #[test]
    fn non_showtime_is_scaled_by_1_5_and_faded_by_alignment() {
        let mut f = frame();
        f.player_in_showtime = false;
        f.time_in_air = 1.0;
        // enable not scaled outside showtime: 0.25 * -12000 * 1.0 = -3000, times 1.5 = -4500
        f.linear_velocity = Vec3::new(10.0, 0.0, 0.0); // opposes the force (force is -x): dot < 0, no fade
        let o = update_aftertouch(&controls(1.0), &f);
        assert!(close(o.world_force.unwrap().x, -4500.0), "{:?}", o.world_force);
        assert!(o.aim.is_none() && o.roll_impulse.is_some());

        f.linear_velocity = Vec3::new(-10.0, 0.0, 0.0); // aligned with the force: 1 - dot = 0
        let o = update_aftertouch(&controls(1.0), &f);
        assert!(o.world_force.is_none(), "aligned velocity fades the force out");
    }

    #[test]
    fn roll_lever_impulse_and_arm_follow_the_sign_of_yaw() {
        let o = update_aftertouch(&controls(1.0), &frame());
        let r = o.roll_impulse.unwrap();
        // |yaw| 0.25 * 1400 * dt * 0.1 (ground enable): magnitude along world up
        assert!(close(r.impulse.y, 0.25 * 1400.0 * DT * 0.1), "{}", r.impulse.y);
        assert!(close_v(r.at, frame().position + Vec3::X * LEVER_ARM));

        let o = update_aftertouch(&controls(-1.0), &frame());
        assert!(close_v(o.roll_impulse.unwrap().at, frame().position - Vec3::X * LEVER_ARM));
    }

    #[test]
    fn pitch_up_lever_only_near_the_ground() {
        let mut f = frame();
        f.time_in_air = 1.0;
        let c = AftertouchControls { is_steering_wheel: true, brake: 1.0, enable: 1.0, ..Default::default() };
        // pitch is up (positive): needs a valid ground distance under 2 m
        f.above_ground_distance = Some(5.0);
        assert!(update_aftertouch(&c, &f).pitch_impulse.is_none());
        f.above_ground_distance = Some(1.5);
        let p = update_aftertouch(&c, &f).pitch_impulse.unwrap();
        assert!(close_v(p.at, f.position + Vec3::Z * LEVER_ARM));

        // a pitch that is not upward ignores the height gate
        let down = AftertouchControls { is_steering_wheel: true, requested_gas: 1.0, enable: 1.0, ..Default::default() };
        f.above_ground_distance = None;
        assert!(update_aftertouch(&down, &f).pitch_impulse.is_some());
    }

    #[test]
    fn sixaxis_tilt_needs_air_and_0_2() {
        let mut f = frame();
        f.has_air = true;
        f.sixaxis_tilt = 0.3;
        let o = update_aftertouch(&controls(0.0), &f);
        assert!(o.sixaxis_tilt_applied);
        // yaw 0 + 0.2 -> force = X * (0.2 * -12000 * 0.1) = -240
        assert!(close(o.world_force.unwrap().x, -240.0), "{:?}", o.world_force);

        f.sixaxis_tilt = 0.1;
        assert_eq!(update_aftertouch(&controls(0.0), &f).sixaxis_tilt_applied, false);

        f.sixaxis_tilt = -0.5;
        f.has_air = false;
        assert!(!update_aftertouch(&controls(0.0), &f).sixaxis_tilt_applied);
    }

    #[test]
    fn tilt_sign_is_zero_for_zero() {
        assert_eq!(sixaxis_tilt_yaw(0.0), (0.0, false));
        assert_eq!(sixaxis_tilt_yaw(-0.25), (-TILT_GAIN, true));
    }

    #[test]
    fn aim_is_the_negated_stick_direction_in_showtime_only() {
        let mut f = frame();
        f.time_in_air = 1.0;
        let o = update_aftertouch(&controls(1.0), &f);
        // -(X * 0.25) normalised -> -X
        assert!(close_v(o.aim.unwrap(), Vec3::NEG_X));
        f.player_in_showtime = false;
        assert!(update_aftertouch(&controls(1.0), &f).aim.is_none());
    }

    #[test]
    fn no_force_without_the_additive_flag() {
        let mut f = frame();
        f.force_additive = false;
        let o = update_aftertouch(&controls(1.0), &f);
        assert!(o.world_force.is_none() && o.roll_impulse.is_none());
        assert!(o.run_showtime_physics, "the showtime tail still runs");
    }
}
