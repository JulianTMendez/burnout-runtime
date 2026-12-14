//! The gameplay bumper camera: `BrnDirector::Camera::BehaviourGameplayBumper`, the in-car view and,
//! through the lookback override, the rear view. Clean-room port of the decomp's own transcription.
//!
//! Source (b5-decomp, `GameSource/Director/Camera/Behaviours/`):
//! - `BrnBehaviourGameplayBumper.cpp:230-` `Update` @0x82226778 (the whole per-frame pipeline below)
//! - `BrnBehaviourGameplayBumper.cpp:61-97` `Parameters::Set` @0x821F94C8 (the source-record mapping)
//! - `BrnBehaviourGameplayBumper.cpp:117-125` `Construct` @0x82242418; `:137-145` `Prepare` @0x821F9640
//! - `BrnBehaviourGameplayBumper.cpp:186-198` `Parameters::Construct` (impact-shake defaults)
//! - `Camera/BrnCameraState.h:55-69` the `E_FLAG_*` bit numbers the update raises
//!
//! The impact shake it drives is `CameraShake::Update` (`Camera/Utils/BrnCameraShakeUpdate.cpp`), which
//! is the `Shake` in `lib.rs`.

use glam::{Mat3, Vec3};

use crate::{euler_zxy_from_frame, mult, rotate_by_euler_zxy, smallest_difference_rad, CameraPose, Frame, Rng, Shake, ShakeParams};

/// `CameraState` flag bits raised by the bumper update (`1 << E_FLAG_*`, BrnCameraState.h:55-69).
pub mod flags {
    /// Raw `|= 2` on the camera's state word (`ld`/`ori r6,r7,2`, asm 0x8222691C). Its enum name is not attested.
    pub const STATE_BIT_1: u32 = 1 << 1;
    /// `E_FLAG_HIDE_PLAYER = 2` (BrnCameraState.h:55): the bumper view draws no car.
    pub const HIDE_PLAYER: u32 = 1 << 2;
    /// `E_FLAG_RACING_GAMEPLAY_CAMERA = 3`.
    pub const RACING_GAMEPLAY_CAMERA: u32 = 1 << 3;
    /// `E_FLAG_BUMPER_CAM = 4`.
    pub const BUMPER_CAM: u32 = 1 << 4;
    /// `E_FLAG_NEW_THIS_FRAME = 6`: set on the frame a lookback edge happens.
    pub const NEW_THIS_FRAME: u32 = 1 << 6;
    /// `E_FLAG_SMALL_NEAR_CLIP = 16`.
    pub const SMALL_NEAR_CLIP: u32 = 1 << 16;
}

/// The tuning constants the update reads from rodata (BrnBehaviourGameplayBumper.cpp:258-), named as the
/// decomp names them.
const KF_DEGENERATE_EPSILON: f32 = 1.192_092_9e-7; // flt_82001770, FLT_EPSILON
const KF_UP_BLEND_TOWARD_CAR: f32 = 0.6; // unk_82008758
const KF_ROLL_SPRING_SCALE: f32 = 0.1; // flt_82004014
const KF_LOOKBACK_YAW_RADS: f32 = -std::f32::consts::PI; // flt_82004964 (-pi, a 180-degree yaw)
const KF_FOV_BOOST_SCALE: f32 = 20.0; // flt_820054CC
const KF_IMPACT_FORCE_SCALE: f32 = 3.0; // flt_82004270
const KF_IMPACT_SHAKE_FREQ_MUL: f32 = 8.0; // flt_82004C88
const KF_FLOOR_SPEED_BELOW_MPH: f32 = 40.0; // flt_82004D0C
const KF_FLOOR_HARDEST_SCALE: f32 = 0.000_199_999_99; // flt_82008718
const KF_FLOOR_SPEED_SCALE: f32 = 0.025; // flt_82008714
const KF_FLOOR_CAP: f32 = 0.699_999_99; // flt_82004C68
const KF_IMPACT_DECAY: f32 = 0.059_999_999; // flt_820047B8
const KF_EYE_ABOVE_GROUND_M: f32 = 1.0; // flt_82001C98 (the jump latch's vertical-distance gate)
const KF_AIR_TIME_CAP: f32 = 2.0; // flt_82001D9C, the airtime cap on the landing impulse
const KF_EULER_EPS: f32 = 0.009_999_999_8; // flt_82002138

/// `BehaviourGameplayBumper::Parameters` (BrnBehaviourGameplayBumper.h:118-128). The per-vehicle tunables
/// come from the car's `camerabumperbehaviour` record: 11 floats, offsets 0x00..0x28 in steps of 4.
#[derive(Debug, Clone, PartialEq)]
pub struct BumperParams {
    /// `source[0x00]` "Z Offset": how far the eye sits back from the front corner (or forward of the rear).
    pub z_offset: f32,
    /// `source[0x04]` "Y Offset".
    pub y_offset: f32,
    /// `source[0x08]` "Yaw Spring".
    pub yaw_spring: f32,
    /// `source[0x0C]` "Roll Spring" (scaled by 0.1 in the update).
    pub roll_spring: f32,
    /// `source[0x10]` "Pitch Spring".
    pub pitch_spring: f32,
    /// `source[0x14]` the resting FOV (asserted > 0).
    pub fov: f32,
    /// `source[0x18]` "FOV during boost" (asserted > 0).
    pub boost_fov: f32,
    /// `source[0x1C]` "Body Roll Scale" (not read by the update; carried for the record).
    pub body_roll_scale: f32,
    /// `source[0x20]` "Body Pitch Scale" (not read by the update; carried for the record).
    pub body_pitch_scale: f32,
    /// `source[0x24]` "Accel. Response": pitch offset per mph/s of dampened acceleration.
    pub accel_response: f32,
    /// `source[0x28]` "Accel. Dampening": the one-pole low-pass constant on the acceleration.
    pub accel_dampening: f32,
    /// The embedded impact shake. The seeds are overwritten by the final values `0/0/3/1` in
    /// `Parameters::Set` (BrnBehaviourGameplayBumper.cpp:70-79), which is what this holds.
    pub impact_shake: ShakeParams,
}

impl BumperParams {
    /// `Parameters::Set` (BrnBehaviourGameplayBumper.cpp:61-97): the per-vehicle copy from the source record.
    pub fn from_record(v: &[f32; 11]) -> Self {
        let p = BumperParams {
            z_offset: v[0x00 / 4],
            y_offset: v[0x04 / 4],
            yaw_spring: v[0x08 / 4],
            roll_spring: v[0x0C / 4],
            pitch_spring: v[0x10 / 4],
            fov: v[0x14 / 4],
            boost_fov: v[0x18 / 4],
            body_roll_scale: v[0x1C / 4],
            body_pitch_scale: v[0x20 / 4],
            accel_response: v[0x24 / 4],
            accel_dampening: v[0x28 / 4],
            // Final committed values of mImpactShakeParams (xy 0, z 0, wobble 3, centering 1).
            impact_shake: ShakeParams { xy_shake_deg: 0.0, z_shake_deg: 0.0, xy_wobble_deg: 3.0, wobble_centering: 1.0 },
        };
        // CGS_ASSERT(mfBoostFOV > 0), CGS_ASSERT(mfFOV > 0) (:95-96)
        debug_assert!(p.boost_fov > 0.0 && p.fov > 0.0, "bumper FOV tunables must be positive");
        p
    }
}

impl BumperParams {
    /// Plausible values for cars without a bumper record (not the decomp's numbers; the viewer should load the
    /// car's `camerabumperbehaviour` record when it can).
    pub fn placeholder() -> Self {
        BumperParams::from_record(&[1.3, 0.7, 0.15, 1.0, 1.0, 80.0, 95.0, 0.5, 0.5, 0.05, 0.1])
    }
}

/// Everything the update reads from the car and the shared director info, for one frame.
#[derive(Debug, Clone)]
pub struct BumperInput {
    /// The behaviour's timestep (`lrInfo.GetTimestep(...)`); the shake runs at 8x this.
    pub dt: f32,
    /// The car's transform: `y()` up, `z()` forward, `t` the car position (`mRaceCarState.mTransform`).
    pub car: Frame,
    /// Per wheel, FL/FR/RL/RR: standing on the road. Wheels 0 and 1 are the front pair.
    pub wheel_on_ground: [bool; 4],
    /// Per wheel road normal (meaningful only while that wheel is on the ground).
    pub wheel_normal: [Vec3; 4],
    /// `mRaceCarState.mfSpeedMPH` (signed).
    pub speed_mph: f32,
    /// `mRaceCarState.mbResetCarTransform`: while set every spring is pinned at 1.
    pub resetting: bool,
    /// `mRaceCarState.mHalfExtent.z`.
    pub half_extent_z: f32,
    /// `mPlayerInfo.mAABB.mMin.z` / `mMax.z`.
    pub aabb_min_z: f32,
    pub aabb_max_z: f32,
    /// `mRaceCarState.mfTimeInAir`.
    pub time_in_air: f32,
    /// `mAboveGroundTestResult`: the vertical distance to the ground when the test is valid, `None` when not.
    pub above_ground: Option<f32>,
    /// `mPlayerInfo.mfHardestImpact`.
    pub hardest_impact: f32,
    /// `mfTempFOVBoostAmount` (the director's own temporary FOV boost).
    pub temp_fov_boost: f32,
    /// `mfSpeedRatio` (0 at rest, 1 at boost speed).
    pub speed_ratio: f32,
    /// `mRotationController.IsLookback()`: the rear view.
    pub lookback: bool,
    /// `IsStartingLookbackThisFrame() || IsEndingLookbackThisFrame()`.
    pub lookback_edge: bool,
}

/// What one update produces.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BumperOutput {
    /// The camera pose and its FOV.
    pub pose: CameraPose,
    /// The `flags` bits this camera raises (see [`flags`]).
    pub flags: u32,
}

/// The bumper behaviour's per-camera state (`BehaviourGameplayBumper`).
#[derive(Debug, Clone)]
pub struct BumperCamera {
    pub params: BumperParams,
    /// `mLastCameraAngles` (ZXY pitch/yaw/roll, radians).
    last_angles: Vec3,
    /// `mfLastSpeed`.
    last_speed: f32,
    /// `mfDampenedAcceleration`.
    dampened_accel: f32,
    /// `mbJumping`.
    jumping: bool,
    /// `mfImpactShakeFactor`.
    impact_factor: f32,
    /// `mImpactShake`: the shake state (the wobble it carries between frames).
    impact_shake: Shake,
}

impl BumperCamera {
    /// `Construct` (BrnBehaviourGameplayBumper.cpp:117-125) followed by the first `Prepare` (:137-145).
    pub fn new(params: BumperParams) -> Self {
        let mut c = BumperCamera {
            params,
            last_angles: Vec3::ZERO,
            last_speed: 0.0,
            dampened_accel: 0.0,
            jumping: false,
            impact_factor: 0.0,
            impact_shake: Shake::default(),
        };
        c.prepare();
        c
    }

    /// `Prepare` @0x821F9640: zero the carried angles, speed and dampened acceleration.
    pub fn prepare(&mut self) {
        self.last_angles = Vec3::ZERO;
        self.last_speed = 0.0;
        self.dampened_accel = 0.0;
    }

    /// `Update` @0x82226778. Returns the pose and the flags for this frame.
    pub fn update(&mut self, input: &BumperInput, rng: &mut Rng) -> BumperOutput {
        let p = &self.params;
        let car = &input.car;
        let car_up = car.y();
        let car_forward = car.z();

        // 1. the surface the FRONT wheels stand on (:240-269). Neither grounded: the car's own up.
        let mut surface_up = Vec3::ZERO;
        if input.wheel_on_ground[0] {
            surface_up += input.wheel_normal[0];
        }
        if input.wheel_on_ground[1] {
            surface_up += input.wheel_normal[1];
        }
        if !input.wheel_on_ground[0] && !input.wheel_on_ground[1] {
            surface_up = car_up;
        }
        let mut blended_up = if surface_up.abs().max_element() > KF_DEGENERATE_EPSILON {
            surface_up.normalize_or_zero()
        } else {
            Vec3::Y
        };

        // 2. lean that surface back toward the car's own up (:271-276): a plain lerp at 0.6.
        blended_up += (car_up - blended_up) * KF_UP_BLEND_TOWARD_CAR;

        // 3. the orthonormal car basis (:278-292): right = blendedUp x forward, up = forward x right.
        let right = blended_up.cross(car_forward).normalize_or_zero();
        let up = car_forward.cross(right);
        let car_basis = Frame { r: Mat3::from_cols(right, up, car_forward), t: car.t };

        // 4. the angles that frame implies, disambiguated toward last frame's answer (:294-300).
        let target = euler_zxy_from_frame(&car_basis, Some(self.last_angles), KF_EULER_EPS);

        // 5. the springs (:302-318). While resetting every axis is pinned; roll is scaled by 0.1.
        let springs = if input.resetting {
            Vec3::ONE
        } else {
            Vec3::new(p.pitch_spring, p.yaw_spring, p.roll_spring * KF_ROLL_SPRING_SCALE)
        };
        let one_minus_springs = Vec3::ONE - springs;
        let mut diff = Vec3::new(
            smallest_difference_rad(self.last_angles.x, target.x),
            smallest_difference_rad(self.last_angles.y, target.y),
            smallest_difference_rad(self.last_angles.z, target.z),
        );

        // 6. the acceleration the camera pitches against (:320-336): a one-pole low-pass on the speed delta.
        self.dampened_accel =
            ((input.speed_mph - self.last_speed) - self.dampened_accel) * p.accel_dampening + self.dampened_accel;
        diff.x += p.accel_response * self.dampened_accel;

        // 7. LOOKBACK (:338-355): swing the frame through half a turn about its up axis.
        let mut x_axis = Vec3::X;
        let y_axis = Vec3::Y;
        let mut z_axis = Vec3::Z;
        if input.lookback {
            let cos = KF_LOOKBACK_YAW_RADS.cos();
            let sin = KF_LOOKBACK_YAW_RADS.sin();
            let rx = x_axis * cos - z_axis * sin;
            let rz = x_axis * sin + z_axis * cos;
            x_axis = rx;
            z_axis = rz;
        }

        // 8. where the eye sits (:357-372). Z reach is measured from the rear corner while looking back,
        //    from the front corner otherwise.
        let z_reach = input.half_extent_z - p.z_offset;
        let eye_z = if input.lookback {
            input.aabb_min_z + z_reach
        } else {
            input.aabb_max_z - z_reach
        };
        let mut camera_frame = Frame { r: Mat3::from_cols(x_axis, y_axis, z_axis), t: Vec3::new(0.0, p.y_offset, eye_z) };

        // 9. carry the sprung angles forward and turn the frame back by the UNsprung remainder (:374-387).
        self.last_angles += diff * springs;
        let residual = (Vec3::ZERO - diff) * one_minus_springs;
        rotate_by_euler_zxy(&mut camera_frame, residual);

        // Compose into world space: the camera frame, then the car basis (the vmaddfp ladder).
        let mut transform = mult(&camera_frame, &car_basis);

        // 10. the FOV (:389-400): a lerp from the resting FOV toward the boosted one by the speed ratio.
        self.last_speed = input.speed_mph;
        let boosted_fov = input.temp_fov_boost * KF_FOV_BOOST_SCALE + p.boost_fov;
        let fov = (boosted_fov - p.fov) * input.speed_ratio + p.fov;

        // 11. the jump latch and the impact-shake floor (:402-444).
        let all_wheels_off = !input.wheel_on_ground.iter().any(|&g| g);
        let high_enough = input.above_ground.map_or(true, |d| d >= KF_EYE_ABOVE_GROUND_M);
        if input.time_in_air > 0.0 && high_enough && all_wheels_off {
            self.jumping = true;
        } else if self.jumping {
            self.jumping = false;
            // The landing frame feeds min(airtime, 2) * 3 into the factor (max-latched).
            let impact = input.time_in_air.min(KF_AIR_TIME_CAP) * KF_IMPACT_FORCE_SCALE;
            self.impact_factor = self.impact_factor.max(impact);
        }
        // The running floor from the hardest impact, damped below 40 mph, capped, never below the carried factor.
        let speed_abs = input.speed_mph.abs();
        let mut floor = input.hardest_impact.sqrt() * KF_FLOOR_HARDEST_SCALE;
        if speed_abs < KF_FLOOR_SPEED_BELOW_MPH {
            floor = speed_abs * floor * KF_FLOOR_SPEED_SCALE;
        }
        floor = floor.max(0.0);
        floor = floor.min(KF_FLOOR_CAP);
        floor = floor.max(self.impact_factor);
        // The whole thing decays 6% a frame.
        self.impact_factor = floor - floor * KF_IMPACT_DECAY;

        // 12. the impact shake (:446-456): the authored impact params, at 8x the timestep and 3x the factor.
        self.impact_shake.update(
            &mut transform,
            &p.impact_shake,
            rng,
            input.dt * KF_IMPACT_SHAKE_FREQ_MUL,
            self.impact_factor * KF_IMPACT_FORCE_SCALE,
        );

        // 13. the flags this camera always raises (:458-476). The effects block's shake request
        //     {0.0, 0.2, type 1, curve 0} is not carried in the output.
        let mut out_flags = flags::STATE_BIT_1 | flags::HIDE_PLAYER | flags::SMALL_NEAR_CLIP | flags::RACING_GAMEPLAY_CAMERA | flags::BUMPER_CAM;
        if input.lookback_edge {
            out_flags |= flags::NEW_THIS_FRAME;
        }

        BumperOutput { pose: CameraPose { frame: transform, fov_deg: fov }, flags: out_flags }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn record() -> [f32; 11] {
        // z offset, y offset, yaw spring, roll spring, pitch spring, fov, boost fov, body roll, body pitch, accel response, accel dampening
        [1.3, 0.7, 0.15, 1.0, 1.0, 80.0, 95.0, 0.5, 0.5, 0.05, 0.1]
    }

    fn params() -> BumperParams {
        let mut p = BumperParams::from_record(&record());
        // zero the wobble so the shake is inert and the pose is deterministic in the tests
        p.impact_shake = ShakeParams { xy_shake_deg: 0.0, z_shake_deg: 0.0, xy_wobble_deg: 0.0, wobble_centering: 0.0 };
        p
    }

    fn car_at(pos: Vec3) -> Frame {
        Frame { r: Mat3::IDENTITY, t: pos }
    }

    fn input() -> BumperInput {
        BumperInput {
            dt: 1.0 / 60.0,
            car: car_at(Vec3::new(0.0, 0.5, 0.0)),
            wheel_on_ground: [true; 4],
            wheel_normal: [Vec3::Y; 4],
            speed_mph: 0.0,
            resetting: true, // pin the springs at 1 so the camera sits exactly on the car basis
            half_extent_z: 2.0,
            aabb_min_z: -2.0,
            aabb_max_z: 2.0,
            time_in_air: 0.0,
            above_ground: None,
            hardest_impact: 0.0,
            temp_fov_boost: 0.0,
            speed_ratio: 0.0,
            lookback: false,
            lookback_edge: false,
        }
    }

    #[test]
    fn from_record_maps_source_offsets_and_pins_impact_shake() {
        let p = BumperParams::from_record(&record());
        assert_eq!(p.z_offset, 1.3);
        assert_eq!(p.y_offset, 0.7);
        assert_eq!(p.yaw_spring, 0.15);
        assert_eq!(p.fov, 80.0);
        assert_eq!(p.boost_fov, 95.0);
        assert_eq!(p.accel_response, 0.05);
        assert_eq!(p.accel_dampening, 0.1);
        // the final impact-shake values from Parameters::Set (xy 0, z 0, wobble 3, centering 1)
        assert_eq!(p.impact_shake, ShakeParams { xy_shake_deg: 0.0, z_shake_deg: 0.0, xy_wobble_deg: 3.0, wobble_centering: 1.0 });
    }

    #[test]
    fn resting_camera_sits_at_the_eye_offset_on_the_car_basis() {
        let mut cam = BumperCamera::new(params());
        let mut rng = Rng::new(7);
        let out = cam.update(&input(), &mut rng);
        // Eye at (0, y_off, aabb_max_z - (half_extent_z - z_off)) in the car basis, car at (0,0.5,0), identity car.
        let expected_z = 2.0 - (2.0 - 1.3);
        let eye = out.pose.frame.t;
        assert!((eye - Vec3::new(0.0, 0.5 + 0.7, expected_z)).length() < 1e-4, "eye at {eye:?}");
        // car looks down +z with no residual rotation
        assert!((out.pose.frame.z() - Vec3::Z).length() < 1e-4, "forward {:?}", out.pose.frame.z());
    }

    #[test]
    fn lookback_turns_the_camera_round_and_moves_the_eye_to_the_rear_corner() {
        let mut cam = BumperCamera::new(params());
        let mut rng = Rng::new(7);
        let mut i = input();
        i.lookback = true;
        let out = cam.update(&i, &mut rng);
        assert!((out.pose.frame.z() + Vec3::Z).length() < 1e-4, "rear view looks back: {:?}", out.pose.frame.z());
        // rear corner is aabb_min_z; eye = aabb_min_z + (half_extent_z - z_off)
        let expected_z = -2.0 + (2.0 - 1.3);
        assert!((out.pose.frame.t.z - expected_z).abs() < 1e-4, "eye z {}", out.pose.frame.t.z);
    }

    #[test]
    fn fov_lerps_from_resting_to_boost_by_speed_ratio() {
        let mut cam = BumperCamera::new(params());
        let mut rng = Rng::new(7);
        let mut i = input();
        i.speed_ratio = 0.0;
        assert!((cam.update(&i, &mut rng).pose.fov_deg - 80.0).abs() < 1e-4);
        i.speed_ratio = 1.0;
        assert!((cam.update(&i, &mut rng).pose.fov_deg - 95.0).abs() < 1e-4);
        i.speed_ratio = 0.5;
        i.temp_fov_boost = 1.0; // adds 20 degrees to the boost FOV
        assert!((cam.update(&i, &mut rng).pose.fov_deg - (0.5 * (115.0 - 80.0) + 80.0)).abs() < 1e-4);
    }

    #[test]
    fn flags_always_raise_the_bumper_bits_and_new_this_frame_follows_the_lookback_edge() {
        let mut cam = BumperCamera::new(params());
        let mut rng = Rng::new(7);
        let mut i = input();
        let f = cam.update(&i, &mut rng).flags;
        assert_eq!(f & (flags::HIDE_PLAYER | flags::SMALL_NEAR_CLIP | flags::RACING_GAMEPLAY_CAMERA | flags::BUMPER_CAM), flags::HIDE_PLAYER | flags::SMALL_NEAR_CLIP | flags::RACING_GAMEPLAY_CAMERA | flags::BUMPER_CAM);
        assert_eq!(f & flags::NEW_THIS_FRAME, 0);
        i.lookback_edge = true;
        assert_ne!(cam.update(&i, &mut rng).flags & flags::NEW_THIS_FRAME, 0);
    }

    #[test]
    fn landing_after_airtime_raises_the_impact_factor_and_it_decays_six_percent() {
        let mut cam = BumperCamera::new(params());
        let mut rng = Rng::new(7);
        let mut air = input();
        air.wheel_on_ground = [false; 4];
        air.time_in_air = 1.0;
        cam.update(&air, &mut rng); // latches the jump
        assert!(cam.jumping);
        let mut land = input();
        land.time_in_air = 1.0; // the landing frame's airtime as the console reads it
        cam.update(&land, &mut rng);
        // impact = min(1, 2) * 3 = 3; floor = max(3, 0) = 3; factor = 3 - 3 * 0.06 = 2.82
        assert!((cam.impact_factor - 2.82).abs() < 1e-4, "factor {}", cam.impact_factor);
        assert!(!cam.jumping);
    }

    #[test]
    fn airtime_is_capped_at_two_seconds_for_the_landing_impulse() {
        let mut cam = BumperCamera::new(params());
        let mut rng = Rng::new(7);
        let mut air = input();
        air.wheel_on_ground = [false; 4];
        air.time_in_air = 5.0;
        cam.update(&air, &mut rng);
        let mut land = input();
        land.time_in_air = 5.0;
        cam.update(&land, &mut rng);
        assert!((cam.impact_factor - 2.0 * 3.0 * 0.94).abs() < 1e-4, "factor {}", cam.impact_factor);
    }

    #[test]
    fn prepare_zeroes_carried_state() {
        let mut cam = BumperCamera::new(params());
        let mut rng = Rng::new(7);
        let mut i = input();
        i.resetting = false;
        i.speed_mph = 30.0;
        cam.update(&i, &mut rng);
        cam.prepare();
        assert_eq!(cam.last_angles, Vec3::ZERO);
        assert_eq!(cam.last_speed, 0.0);
        assert_eq!(cam.dampened_accel, 0.0);
    }
}
