//! Engine + automatic gearbox + flywheel + clutch, re-implemented from the documented behaviour
//! of the original's powertrain update (clean-room; own code). Stage order follows those notes:
//! gear-change timer -> torque from the quadratic torque curve -> clutch cuts -> snap to first
//! -> low-speed first-gear lock -> flywheel -> gear-down RPM -> gear state machine -> engine drive.
//!
//! Gear 0 is reverse, 1..=5 forward. Speeds: wheel angular velocity in rad/s, forward speed in m/s.
//! Confidence: STRONG (constants and branch order are quoted from the original's image by the
//! notes); `GearChangeTime` is 0 on every retail car so gear changes are instantaneous.

pub const RAD_PER_SEC_TO_RPM: f32 = 9.549_296_4;
pub const RPM_TO_RAD_PER_SEC: f32 = 0.104_719_755;
/// Idle flywheel speed: 1000 rpm in rad/s.
pub const IDLE_FLYWHEEL: f32 = 104.719_757;

const EPS: f32 = 1.192_092_9e-7;
const MAX_GEAR_CHANGE_TIME: f32 = 10.0;
const STOP_GAS: f32 = 0.1;
const BRAKING_THRESHOLD: f32 = 0.95;
const HANDBRAKE_MAX_SPEED: f32 = 5.0;
const LOW_SPEED_FIRST_GEAR_LOCK: f32 = 8.0;
const STEERING_LOCK: f32 = 0.2;
const BRAKE_LOCK: f32 = 0.1;
const BURN_CLUTCH_NOT_FORWARD: f32 = 0.9;
const REVERSING_POWER_THROUGH: f32 = -5.0;
const START_REVERSING_BRAKE: f32 = 0.6;
const START_REVERSING_GASBRAKE: f32 = 0.1;
const DOWNSHIFT_FACTOR: f32 = 50.0;
pub const HIGHEST_GEAR: usize = 5;

/// flt_8208F834 (0.25): the car must have stood still this long (`freezing::FreezeState::time_standing_still`)
/// before the gear FSM may enter reverse (VehiclePhysics.cpp:6920, `KF_TIME_STANDING_STILL_TO_ALLOW_REVERSE`).
pub const TIME_STANDING_STILL_TO_ALLOW_REVERSE: f32 = 0.25;
/// flt_82020A84 (-0.2): a car already rolling backwards faster than this (mph) may enter reverse at once.
pub const ROLLING_BACKWARDS_MPH_TO_ALLOW_REVERSE: f32 = -0.2;

/// `lbAllowReverseDrive` as `ApplyEngineForces` computes it (VehiclePhysics.cpp:6920-6923):
/// `TimeStandingStill > 0.25 || mfSpeedMPH.x < -0.2`. It is handed to `Engine::update`, which only
/// honours it from first gear.
pub fn allow_reverse_drive(time_standing_still: f32, speed_mph: f32) -> bool {
    time_standing_still > TIME_STANDING_STILL_TO_ALLOW_REVERSE || speed_mph < ROLLING_BACKWARDS_MPH_TO_ALLOW_REVERSE
}

#[derive(Debug, Clone)]
pub struct EngineAttribs {
    pub gear_ratios: [f32; 6],
    pub gear_up_rpm: [f32; 6],
    pub torque_scales: [f32; 6],
    pub transmission_efficiency: f32,
    pub torque_fall_off_rpm: f32,
    pub max_torque: f32,
    pub max_rpm: f32,
    pub gear_change_time: f32,
    pub fly_wheel_inertia: f32,
    pub fly_wheel_friction: f32,
    pub low_end_torque_factor: f32,
    pub differential: f32,
}

impl EngineAttribs {
    /// Quadratic Bezier through A = MaxTorque * lowEnd, B = 2 MaxTorque - lowEnd / 2, C = 0.
    /// Not clamped: `InterpedParam3::GetInterped` (InterpedParam3.h, de Casteljau pair) and
    /// `Engine::Update` (Engine.cpp, `lfCurveT`) do not clamp t either.
    /// Form proven by VehicleAttribs.cpp `InitializeFromAttribs` (torque curve Prepare, ~l.474-483).
    pub fn torque_curve(&self, t: f32) -> f32 {
        let a = self.max_torque * self.low_end_torque_factor;
        let b = self.max_torque * 2.0 - self.low_end_torque_factor * 0.5;
        let u = 1.0 - t;
        u * u * a + 2.0 * u * t * b
    }

    /// The console's `EngineAttribs::Construct` defaults (VehicleAttribs.cpp:278-331, the
    /// `KF_DEFAULT_*` block at ~l.60-100), used only when no handling record is available. Every
    /// value is read from the X360 image (see the comment block there). The torque-curve domain
    /// (37, 740, 0) is the default Prepare, which is MaxTorque 370 * lowEnd 0.1 and 2 * 370.
    /// Gear 0 is reverse. Idle is 1000 rpm and the rev limit is `max_rpm` (8000 by default).
    pub fn placeholder() -> Self {
        EngineAttribs {
            gear_ratios: [-2.5, 3.20999998, 1.92999995, 1.29999995, 1.0, 0.75],
            gear_up_rpm: [6000.0, 7000.0, 5853.0, 5945.0, 6000.0, 6000.0],
            torque_scales: [1.6, 1.0, 1.0, 1.0, 1.0, 1.0],
            transmission_efficiency: 1.0,
            torque_fall_off_rpm: 4400.0,
            max_torque: 370.0,
            max_rpm: 8000.0,
            gear_change_time: 0.0,
            fly_wheel_inertia: 0.2,
            fly_wheel_friction: 500.0,
            low_end_torque_factor: 0.1,
            differential: 4.11000013,
        }
    }
}

fn sgn(x: f32) -> f32 {
    if x > 0.0 {
        1.0
    } else if x >= 0.0 {
        0.0
    } else {
        -1.0
    }
}

#[derive(Debug, Clone)]
pub struct Engine {
    pub attribs: EngineAttribs,
    /// Drive torque handed to the driven wheels (before the power split).
    pub drive: f32,
    /// Flywheel angular velocity, rad/s.
    pub fly_wheel: f32,
    pub clutch: f32,
    pub rpm: f32,
    pub gear_change_timer: f32,
    pub gear: usize,
    pub allow_up: bool,
    pub allow_down: bool,
    gear_down_rpm: f32,
}

/// Inputs of one engine update.
#[derive(Debug, Clone, Copy)]
pub struct EngineInput {
    /// Angular velocity of the driven (rear) wheels, rad/s (the original passes the smaller of the two).
    pub wheel_angular_velocity: f32,
    pub gas: f32,
    pub brake: f32,
    pub handbrake: bool,
    pub steering: f32,
    pub allow_reverse_drive: bool,
    pub forward_speed: f32,
    pub dt: f32,
}

impl Engine {
    pub fn new(attribs: EngineAttribs) -> Self {
        let mut e = Engine { attribs, drive: 0.0, fly_wheel: IDLE_FLYWHEEL, clutch: 0.0, rpm: 0.0, gear_change_timer: MAX_GEAR_CHANGE_TIME, gear: 1, allow_up: true, allow_down: true, gear_down_rpm: 0.0 };
        e.reset(0.0);
        e
    }

    /// The automatic gearbox selector: highest gear whose up-shift RPM the gearing exceeds.
    pub fn compute_gear(&self, drive: f32) -> usize {
        if !(drive >= -0.01) {
            return 0;
        }
        let a = &self.attribs;
        let metric = |g: usize| (drive * a.gear_ratios[g] * a.differential * RAD_PER_SEC_TO_RPM).abs();
        let mut gear = 1;
        if metric(gear) > a.gear_up_rpm[gear] {
            loop {
                if gear >= HIGHEST_GEAR {
                    break;
                }
                gear += 1;
                if !(metric(gear) > a.gear_up_rpm[gear]) {
                    break;
                }
            }
        }
        gear
    }

    pub fn reset(&mut self, wheel_omega: f32) {
        self.drive = 0.0;
        self.clutch = 0.0;
        self.fly_wheel = IDLE_FLYWHEEL;
        self.gear = self.compute_gear(wheel_omega);
        self.rpm = (wheel_omega * self.attribs.gear_ratios[self.gear] * self.attribs.differential * RAD_PER_SEC_TO_RPM).abs();
        self.allow_up = true;
        self.allow_down = true;
        self.gear_change_timer = MAX_GEAR_CHANGE_TIME;
    }

    /// Wheel angular velocity at the rev limiter in the current gear.
    pub fn max_wheel_angular_velocity(&self) -> f32 {
        let a = &self.attribs;
        let denom = a.gear_ratios[self.gear] * a.differential * RAD_PER_SEC_TO_RPM;
        if denom != 0.0 {
            a.max_rpm / denom
        } else {
            0.0
        }
    }

    pub fn update(&mut self, inp: EngineInput) {
        let a = self.attribs.clone();
        let (gas, brake, steering, fwd, dt) = (inp.gas, inp.brake, inp.steering, inp.forward_speed, inp.dt);
        let mut gear = self.gear;
        let mut allow_up = self.allow_up;
        let allow_down = self.allow_down;

        let mut timer = (self.gear_change_timer + dt).min(MAX_GEAR_CHANGE_TIME);

        let inv_inertia = 1.0 / a.fly_wheel_inertia;
        let curve_t = self.rpm / (2.0 * a.torque_fall_off_rpm);
        let mut torque = a.torque_curve(curve_t) * a.torque_scales[gear] * gas;

        let wheel_rpm = (inp.wheel_angular_velocity * a.gear_ratios[gear] * a.differential * RAD_PER_SEC_TO_RPM).abs();
        let wheel_omega = wheel_rpm * RPM_TO_RAD_PER_SEC;

        // clutch cuts
        let mut clutch = self.clutch;
        if wheel_omega < IDLE_FLYWHEEL && gear == 1 && gas < STOP_GAS {
            clutch = 0.0;
        }
        if gas.abs() <= EPS && brake > BRAKING_THRESHOLD && gear != 0 {
            clutch = 0.0;
        }
        if inp.handbrake && fwd <= HANDBRAKE_MAX_SPEED {
            clutch = 0.0;
        }
        if a.gear_change_time > timer {
            clutch = 0.0;
        }

        // snap back to first
        if clutch == 0.0 && gear > 1 && wheel_omega < 2.0 * IDLE_FLYWHEEL {
            gear = 1;
        }

        // low-speed first-gear lock
        let mut burn = 0.0;
        if fwd < LOW_SPEED_FIRST_GEAR_LOCK && gear != 0 && (steering.abs() > STEERING_LOCK || brake > BRAKE_LOCK || fwd < 0.0) {
            gear = 1;
            allow_up = false;
            self.allow_up = false;
            if fwd > 0.0 {
                burn = 1.0 - fwd * (1.0 / LOW_SPEED_FIRST_GEAR_LOCK);
            } else {
                burn = BURN_CLUTCH_NOT_FORWARD;
                torque *= 2.0;
            }
        }

        // flywheel
        let mut fly = self.fly_wheel;
        if timer >= a.gear_change_time {
            let lerp = (1.0 - burn) * a.transmission_efficiency * clutch;
            fly += (wheel_omega - fly) * lerp;
            fly += torque * inv_inertia * dt;
            let s = sgn(fly);
            fly -= (fly * s).min(a.fly_wheel_friction * s * dt);
        }
        fly = (a.max_rpm * RPM_TO_RAD_PER_SEC).min(IDLE_FLYWHEEL.max(fly));
        let rpm = fly * RAD_PER_SEC_TO_RPM;

        // gear-down rpm (hysteresis)
        let mut gear_down_rpm = self.gear_down_rpm;
        if gear > 0 {
            gear_down_rpm = a.gear_up_rpm[gear] * a.gear_ratios[gear] / a.gear_ratios[gear - 1] - DOWNSHIFT_FACTOR * a.gear_ratios[gear - 1];
        }

        // gear state machine (one flat chain)
        if gear == 0 && brake > BRAKE_LOCK && fwd > REVERSING_POWER_THROUGH {
            gear = 1;
            timer = 0.0;
        } else if gear == 1 && inp.allow_reverse_drive && brake > START_REVERSING_BRAKE && gas * brake < START_REVERSING_GASBRAKE {
            gear = 0;
            timer = 0.0;
            if !inp.handbrake {
                clutch = 1.0;
            }
        } else if clutch.abs() <= EPS {
            if rpm > a.gear_up_rpm[gear] * 0.25 && !inp.handbrake {
                clutch = 1.0;
            }
        } else if rpm > a.gear_up_rpm[gear] && gear >= 1 && gear < HIGHEST_GEAR && allow_up {
            gear += 1;
            timer = 0.0;
        } else if gear_down_rpm > rpm && gear > 1 && allow_down {
            gear -= 1;
            timer = 0.0;
        }

        self.drive = torque * clutch * a.gear_ratios[gear] * a.differential;
        self.gear = gear;
        self.gear_down_rpm = gear_down_rpm;
        self.rpm = rpm;
        self.fly_wheel = fly;
        self.clutch = clutch;
        self.gear_change_timer = timer;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn input(gas: f32, wheel_omega: f32, fwd: f32) -> EngineInput {
        EngineInput { wheel_angular_velocity: wheel_omega, gas, brake: 0.0, handbrake: false, steering: 0.0, allow_reverse_drive: false, forward_speed: fwd, dt: 1.0 / 60.0 }
    }

    #[test]
    fn torque_curve_has_the_documented_shape() {
        let a = EngineAttribs::placeholder();
        // starts at MaxTorque * lowEnd (370 * 0.1 = 37 with the console defaults), peaks near the
        // fall-off rpm region, ends at zero at t = 1
        assert!((a.torque_curve(0.0) - 37.0).abs() < 1e-3);
        assert!(a.torque_curve(0.5) > a.torque_curve(0.0));
        assert!(a.torque_curve(1.0).abs() < 1e-3);
    }

    #[test]
    fn compute_gear_picks_the_highest_gear_whose_upshift_rpm_is_passed() {
        let e = Engine::new(EngineAttribs::placeholder());
        assert_eq!(e.compute_gear(-1.0), 0); // reverse
        assert_eq!(e.compute_gear(0.0), 1);
        // wheel omega giving ~8000 rpm in fifth: 8000 / (0.75 * 4.11 * 9.549) = 273 rad/s; 337 is past it
        assert_eq!(e.compute_gear(337.0), 5);
    }

    #[test]
    fn launching_builds_revs_and_drive_then_upshifts() {
        let mut e = Engine::new(EngineAttribs::placeholder());
        let mut gears = vec![];
        let mut omega = 0.0f32;
        for i in 0..60 * 12 {
            e.update(input(1.0, omega, omega * 0.33));
            // crude wheel: accelerate at a fixed rate so the gearing is exercised
            omega += 4.0 / 60.0 * (1.0 + i as f32 * 0.002);
            if gears.last() != Some(&e.gear) {
                gears.push(e.gear);
            }
        }
        eprintln!("gear sequence {gears:?}, rpm {:.0}, drive {:.0}", e.rpm, e.drive);
        assert!(gears.contains(&1) && gears.len() >= 2, "never shifted: {gears:?}");
        assert!(e.rpm <= 8000.0 * 1.001 + 1.0);
        assert!(e.drive > 0.0);
    }

    #[test]
    fn reverse_gate_waits_a_quarter_second_of_standing_still_unless_rolling_back() {
        assert!(!allow_reverse_drive(0.25, 0.0), "exactly 0.25 s is not yet over the threshold");
        assert!(allow_reverse_drive(0.26, 0.0));
        assert!(!allow_reverse_drive(0.0, -0.1));
        assert!(allow_reverse_drive(0.0, -0.3), "rolling back faster than 0.2 mph is enough");
    }

    #[test]
    fn braking_from_a_stop_enters_reverse_only_when_allowed() {
        let mut e = Engine::new(EngineAttribs::placeholder());
        let inp = EngineInput { brake: 1.0, allow_reverse_drive: false, ..input(0.0, 0.0, 0.0) };
        for _ in 0..30 {
            e.update(inp);
        }
        assert_eq!(e.gear, 1);
        let inp = EngineInput { allow_reverse_drive: true, ..inp };
        e.update(inp);
        assert_eq!(e.gear, 0);
    }

    #[test]
    fn rev_limiter_caps_the_flywheel() {
        let mut e = Engine::new(EngineAttribs::placeholder());
        for _ in 0..600 {
            e.update(input(1.0, 0.0, 20.0));
        }
        assert!(e.fly_wheel <= 8000.0 * RPM_TO_RAD_PER_SEC + 1e-3);
    }
}
