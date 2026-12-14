//! The freeze latch: `VehiclePhysics::UpdateFreezing` (VehiclePhysics.cpp:6761, `@0x825CFD20`).
//!
//! Two timers and one latch (the +0x1060 register and mbFrozen at +0x70):
//! * `time_standing_still` (`.x`, TimeStandingStill) counts while `|v|^2 + |w|^2 <= 0.5`. The engine's
//!   reverse gate reads it (`engine::allow_reverse_drive`, VehiclePhysics.cpp:6920).
//! * `cool_down` (`.y`) counts while the car is quiet: `max |wheel spin| + |v|^2 + |w|^2 <= 0.25`.
//!   A live throttle+brake input clears it, except that gas+brake above 0.25 together with the
//!   handbrake above 0.15 keeps it running while the car is quiet.
//! * The car freezes when `cool_down > 1.0 s` or it is on the start line, unless it is boosting or
//!   actually in showtime; `force_frozen` freezes it regardless. A frozen car has its linear and
//!   angular velocity zeroed (VehiclePhysics.cpp:6821-6826).
//!
//! The velocity zeroing and the frozen-leg dispatch live in `car.rs` (`Car::update_freezing`,
//! `Car::step_with_contacts`), because they touch the body and the wheels.

use glam::Vec3;

/// unk_82FB8460 <- flt_82001DA0: squared speed `|v|^2 + |w|^2` at or below which the car is standing still.
pub const FREEZE_SPEEDSQ_MAX: f32 = 0.5;
/// `vcfsx(1,1)` = 0.5, squared by `vmulfp`: the quiet window for the cool-down.
pub const FREEZE_QUIET_MAX: f32 = 0.25;
/// flt_8208F834 (image-read): gas+brake sum that keeps the cool-down alive with the handbrake held.
pub const FREEZE_INPUT_SUM_MIN: f32 = 0.25;
/// flt_82094574 (image-read): handbrake input that keeps the cool-down alive.
pub const FREEZE_HANDBRAKE_MIN: f32 = 0.15;
/// unk_8208FB1C (image-read): `|gas + brake|` that clears the cool-down.
pub const FREEZE_INPUT_CLEAR_MIN: f32 = 0.25;
/// `vcfsx(1,0)` = 1.0: cool-down time, in seconds, after which the car freezes.
pub const FREEZE_COOLDOWN_TIME: f32 = 1.0;

/// The freeze timers and the latch.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct FreezeState {
    /// `.x` TimeStandingStill, seconds.
    pub time_standing_still: f32,
    /// `.y` CoolDown, seconds.
    pub cool_down: f32,
    /// mbFrozen (+0x70).
    pub frozen: bool,
}

/// What `UpdateFreezing` reads besides the body velocities and the wheel spins.
#[derive(Debug, Clone, Copy, Default)]
pub struct FreezeInputs {
    /// `mfGas`, raw pedal.
    pub gas: f32,
    /// `mfBrake`, raw pedal.
    pub brake: f32,
    /// `mfHandBrake`, 0..1.
    pub handbrake: f32,
    /// `mbBoost` (+0x3B): boosting wakes the car.
    pub boost: bool,
    /// `mbIsOnStartLine` (+0x40).
    pub on_start_line: bool,
    /// `IsPlayerVehicleActuallyInShowtime()` (the vtable +0x14 call).
    pub actually_in_showtime: bool,
    /// `mbForceFrozen` (+0x10F6).
    pub force_frozen: bool,
}

impl FreezeState {
    /// One step of `UpdateFreezing`. `max_wheel_spin` is the largest `|wheel omega|` over the four wheels
    /// (`mIntegrationVariables.x`). Returns mbFrozen; the caller zeroes the velocities when it is set.
    pub fn update(&mut self, dt: f32, max_wheel_spin: f32, lin_vel: Vec3, ang_vel: Vec3, inp: &FreezeInputs) -> bool {
        let speed_sq = lin_vel.length_squared() + ang_vel.length_squared();

        // .x -- time standing still (VehiclePhysics.cpp:6785-6790).
        if !(speed_sq.abs() > FREEZE_SPEEDSQ_MAX) {
            self.time_standing_still += dt;
        } else {
            self.time_standing_still = 0.0;
        }

        // .y -- the cool-down, wheel spin included (VehiclePhysics.cpp:6792-6806).
        let mut controls_keep_awake = false;
        if !((max_wheel_spin + speed_sq).abs() > FREEZE_QUIET_MAX) {
            self.cool_down += dt;
            if inp.brake + inp.gas > FREEZE_INPUT_SUM_MIN && inp.handbrake > FREEZE_HANDBRAKE_MIN {
                controls_keep_awake = true;
            }
        } else {
            self.cool_down = 0.0;
        }
        // A live throttle+brake input clears the cool-down unless the keep-awake combination holds it
        // (VehiclePhysics.cpp:6808-6812).
        if (inp.brake + inp.gas).abs() > FREEZE_INPUT_CLEAR_MIN && !controls_keep_awake {
            self.cool_down = 0.0;
        }

        // The freeze decision (VehiclePhysics.cpp:6814-6820).
        let mut frozen = (self.cool_down > FREEZE_COOLDOWN_TIME) || inp.on_start_line;
        frozen = frozen && !inp.boost;
        frozen = frozen && !inp.actually_in_showtime;
        frozen = frozen || inp.force_frozen;
        self.frozen = frozen;
        frozen
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: f32 = 1.0 / 60.0;

    fn idle() -> FreezeInputs {
        FreezeInputs::default()
    }

    /// Runs the latch for `seconds` at a fixed state and returns the final frozen flag.
    fn run(st: &mut FreezeState, seconds: f32, spin: f32, lin: Vec3, inp: &FreezeInputs) -> bool {
        let steps = (seconds / DT).round() as usize;
        let mut frozen = false;
        for _ in 0..steps {
            frozen = st.update(DT, spin, lin, Vec3::ZERO, inp);
        }
        frozen
    }

    #[test]
    fn standing_still_timer_runs_only_under_the_squared_speed_threshold() {
        let mut st = FreezeState::default();
        // |v|^2 = 0.25 <= 0.5: still.
        st.update(DT, 0.0, Vec3::new(0.5, 0.0, 0.0), Vec3::ZERO, &idle());
        assert!((st.time_standing_still - DT).abs() < 1e-6);
        // |v|^2 = 0.64 > 0.5: moving, the timer resets.
        st.update(DT, 0.0, Vec3::new(0.8, 0.0, 0.0), Vec3::ZERO, &idle());
        assert_eq!(st.time_standing_still, 0.0);
        // Angular speed counts toward the same squared sum.
        st.update(DT, 0.0, Vec3::ZERO, Vec3::new(0.0, 0.8, 0.0), &idle());
        assert_eq!(st.time_standing_still, 0.0);
    }

    #[test]
    fn a_car_at_rest_with_no_input_freezes_once_the_cool_down_passes_one_second() {
        let mut st = FreezeState::default();
        assert!(!run(&mut st, 0.9, 0.0, Vec3::ZERO, &idle()), "frozen before 1.0 s");
        assert!(run(&mut st, 0.2, 0.0, Vec3::ZERO, &idle()), "not frozen after 1.1 s");
        assert!(st.frozen);
    }

    #[test]
    fn throttle_or_brake_input_keeps_a_car_awake() {
        let mut st = FreezeState::default();
        let gas = FreezeInputs { gas: 0.5, ..idle() };
        assert!(!run(&mut st, 2.0, 0.0, Vec3::ZERO, &gas));
        assert_eq!(st.cool_down, 0.0);
        let brake = FreezeInputs { brake: 0.5, ..idle() };
        assert!(!run(&mut st, 2.0, 0.0, Vec3::ZERO, &brake));
    }

    #[test]
    fn brake_with_the_handbrake_held_keeps_the_cool_down_running() {
        // Without the handbrake the brake input clears the cool-down every step.
        let mut st = FreezeState::default();
        let brake_only = FreezeInputs { brake: 0.3, ..idle() };
        assert!(!run(&mut st, 2.0, 0.0, Vec3::ZERO, &brake_only));
        // With gas+brake above 0.25 and the handbrake above 0.15 the cool-down keeps counting, so the car freezes.
        let mut st = FreezeState::default();
        let brake_hb = FreezeInputs { brake: 0.3, handbrake: 0.5, ..idle() };
        assert!(run(&mut st, 1.1, 0.0, Vec3::ZERO, &brake_hb));
    }

    #[test]
    fn wheel_spin_or_speed_blocks_the_cool_down() {
        let mut st = FreezeState::default();
        // A spinning wheel at 1 rad/s gives 1.0 > 0.25: never quiet.
        assert!(!run(&mut st, 2.0, 1.0, Vec3::ZERO, &idle()));
        // 0.6 m/s: |v|^2 = 0.36 plus no spin is still quiet (0.36 > 0.25 so not quiet).
        let mut st = FreezeState::default();
        assert!(!run(&mut st, 2.0, 0.0, Vec3::new(0.6, 0.0, 0.0), &idle()));
        // 0.4 m/s: |v|^2 = 0.16 <= 0.25: quiet, freezes.
        let mut st = FreezeState::default();
        assert!(run(&mut st, 1.1, 0.0, Vec3::new(0.4, 0.0, 0.0), &idle()));
    }

    #[test]
    fn start_line_freezes_at_once_and_boost_or_showtime_wake_the_car() {
        let mut st = FreezeState::default();
        let start = FreezeInputs { on_start_line: true, ..idle() };
        assert!(st.update(DT, 0.0, Vec3::ZERO, Vec3::ZERO, &start));
        let boosting = FreezeInputs { on_start_line: true, boost: true, ..idle() };
        assert!(!st.update(DT, 0.0, Vec3::ZERO, Vec3::ZERO, &boosting));
        let showtime = FreezeInputs { on_start_line: true, actually_in_showtime: true, ..idle() };
        assert!(!st.update(DT, 0.0, Vec3::ZERO, Vec3::ZERO, &showtime));
    }

    #[test]
    fn force_frozen_wins_over_boost_and_showtime() {
        let mut st = FreezeState::default();
        let forced = FreezeInputs { force_frozen: true, boost: true, actually_in_showtime: true, ..idle() };
        assert!(st.update(DT, 1.0, Vec3::new(9.0, 0.0, 0.0), Vec3::ZERO, &forced));
        assert!(st.frozen);
    }
}
