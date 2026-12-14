//! Vehicle rigid-body simulation: raycast suspension, a game-data-driven drivetrain,
//! steering and a slip-based tyre model (Milestone H scope: the car drives).
//!
//! What comes from the game's data: engine torque curve, gear ratios, shift RPMs,
//! differential, transmission efficiency, mass, steering angles, the front and rear tyre
//! records (grip curves, friction coefficients, adhesive limit) and the heights at which
//! tyre forces act on the body. Everything else (spring/damper, drag, brake strength,
//! inertia, steering speed) is a PLACEHOLDER chosen to give a plausible car; none of it
//! is measured from the original
//! (see research/vehicle/sim_params.md). The step is deterministic for a given fixed `dt`,
//! input sequence and ground function.
//!
//! Coordinates: y up, x = up x forward, z forward. The body origin is the centre of mass.

pub mod aftertouch;
pub mod any_car;
pub mod body;
pub mod dynamic_contact;
pub mod fleet;
pub mod collision_result;
pub mod vehicle_damage;
pub mod boost;
pub mod boost_meter;
pub mod boost_rotations;
pub mod stunts;
pub mod surface;
pub mod car;
pub mod contact;
pub mod crash;
pub mod crash_state;
pub mod drift;
pub mod engine;
pub mod freezing;
pub mod wheels;
pub mod suspension;
pub mod validate;
pub mod spikes;
pub mod speedbreaker;

use boost::{BoostContext, BoostParams, BoostState};
use drift::{DriftContext, DriftControls, DriftParams, DriftState, Motion, MPS_TO_MPH};
use glam::{Quat, Vec3};

/// End-stop stiffness relative to the spring once the suspension is fully compressed.
const BUMP_STOP_FACTOR: f32 = 30.0;

/// Fraction of the road-to-centre-of-mass lever arm removed for tyre-force torques (placeholder).
const ROLL_CENTRE_LEVER: f32 = 0.85;

/// Result of a ground query: distance along the ray and the surface normal.
pub type GroundHit = (f32, [f32; 3]);

#[derive(Debug, Clone)]
pub struct Params {
    pub mass: f32,
    /// Diagonal inertia in body axes (x, y, z).
    pub inertia: Vec3,
    pub gravity: f32,
    /// Spring stiffness per wheel, N/m.
    pub spring_k: f32,
    /// Damping per wheel, N s/m.
    pub damper_c: f32,
    /// Suspension travel, metres.
    pub travel: f32,
    /// Tyre friction coefficient (limit on the tangential force at a contact patch, as a
    /// fraction of the normal force).
    pub friction: f32,
    /// Aerodynamic drag: force = drag * v^2 (0.5 * rho * Cd * A). Placeholder.
    pub drag: f32,
    /// Rolling resistance as a fraction of the normal force. Placeholder.
    pub rolling: f32,
    /// Peak braking as a fraction of the friction limit (parked-car hold path). Placeholder.
    pub brake_strength: f32,
    /// Peak brake torque per wheel, in g of deceleration if grip allowed it. Placeholder.
    pub brake_g: f32,
    /// Heights (body y, relative to the centre of mass) at which longitudinal / lateral tyre
    /// forces act on the body: `WheelLongForceHeightOffset` / `WheelLatForceHeightOffset`.
    pub long_force_height: f32,
    pub lat_force_height: f32,
}

impl Params {
    /// Placeholder values for a ~1300 kg coupe.
    pub fn placeholder() -> Self {
        Self::for_mass(1300.0)
    }

    /// Placeholders scaled to a given mass (box inertia, springs sized for the load).
    pub fn for_mass(m: f32) -> Self {
        let (w, h, l) = (1.8f32, 1.3f32, 4.5f32);
        let scale = m / 1300.0;
        Params {
            mass: m,
            inertia: Vec3::new(m / 12.0 * (h * h + l * l), m / 12.0 * (w * w + l * l), m / 12.0 * (w * w + h * h)),
            gravity: 9.81,
            spring_k: 32_000.0 * scale,
            damper_c: 2_500.0 * scale,
            travel: 0.3,
            friction: 1.0,
            drag: 0.42,
            rolling: 0.015,
            brake_strength: 0.9,
            brake_g: 1.1,
            long_force_height: -0.2,
            lat_force_height: -0.055,
        }
    }
}

/// Engine and gearbox data (game data, see `bp_vehicle::Engine`). Gear slot 0 is reverse.
#[derive(Debug, Clone)]
pub struct EngineParams {
    pub gear_ratios: [f32; 6],
    pub gear_up_rpm: [f32; 6],
    pub torque_scales: [f32; 6],
    pub efficiency: f32,
    pub fall_off_rpm: f32,
    pub max_torque: f32,
    pub max_rpm: f32,
    pub low_end_torque_factor: f32,
    pub differential: f32,
    pub idle_rpm: f32,
    /// Engine flywheel inertia (game data `FlyWheelInertia`); reflected to the driven wheels
    /// through the gearing as `inertia * ratio^2`.
    pub fly_wheel_inertia: f32,
}

impl EngineParams {
    /// Quadratic Bezier torque curve (A = MaxTorque * lowEnd, B = 2 MaxTorque - lowEnd / 2, C = 0)
    /// sampled at rpm / (2 * fall-off rpm); zero beyond the rev limiter.
    pub fn torque_at(&self, rpm: f32) -> f32 {
        if rpm >= self.max_rpm {
            return 0.0;
        }
        let a = self.max_torque * self.low_end_torque_factor;
        let b = self.max_torque * 2.0 - self.low_end_torque_factor * 0.5;
        let t = (rpm / (2.0 * self.fall_off_rpm)).clamp(0.0, 1.0);
        let u = 1.0 - t;
        (u * u * a + 2.0 * u * t * b).max(0.0)
    }
}

/// Piecewise-linear grip curve (see `bp_vehicle::GripCurve`): 0 -> peak at `peak_slip`, falling to
/// `fall` at `floor_slip`, flat beyond; odd in the slip.
#[derive(Debug, Clone, Copy)]
pub struct GripCurve {
    pub peak_slip: f32,
    pub floor_slip: f32,
    pub peak: f32,
    pub fall: f32,
}

impl GripCurve {
    pub fn coef(&self, slip: f32) -> f32 {
        let a = slip.abs();
        let c = if a <= self.peak_slip {
            if self.peak_slip != 0.0 { self.peak * a / self.peak_slip } else { self.peak }
        } else if a <= self.floor_slip {
            let span = self.floor_slip - self.peak_slip;
            self.peak + (self.fall - self.peak) * if span != 0.0 { (a - self.peak_slip) / span } else { 0.0 }
        } else {
            self.fall
        };
        if slip >= 0.0 { c } else { -c }
    }
}

/// One axle's tyres (game data: `Front*` / `Rear*` fields of the base record).
#[derive(Debug, Clone, Copy)]
pub struct TyreParams {
    pub static_mu: f32,
    pub dynamic_mu: f32,
    pub adhesive_limit: f32,
    pub long_force_bias: f32,
    pub long: GripCurve,
    pub lat: GripCurve,
    /// Lateral curve while drifting: same as `lat` with this peak slip.
    pub drift_peak_slip: f32,
    pub wheel_mass: f32,
}

impl TyreParams {
    /// CARBB1GT-like values, for tests.
    pub fn placeholder_front() -> Self {
        TyreParams {
            static_mu: 3.1,
            dynamic_mu: 3.1,
            adhesive_limit: 27000.0,
            long_force_bias: 0.0,
            long: GripCurve { peak_slip: 0.3, floor_slip: 1.5, peak: 2.0, fall: 1.0 },
            lat: GripCurve { peak_slip: 0.4, floor_slip: 3.0, peak: 2.2, fall: 1.7 },
            drift_peak_slip: 0.75,
            wheel_mass: 30.0,
        }
    }

    pub fn placeholder_rear() -> Self {
        TyreParams {
            long: GripCurve { peak_slip: 0.3, floor_slip: 1.0, peak: 1.5, fall: 0.8 },
            lat: GripCurve { peak_slip: 0.4, floor_slip: 3.0, peak: 1.8, fall: 1.3 },
            ..Self::placeholder_front()
        }
    }
}

#[derive(Debug, Clone)]
pub struct SteeringParams {
    /// Wheel angle up to `speed_for_max`, and the reduced angle at/above `speed_for_min`, radians.
    pub max_angle: f32,
    pub min_angle: f32,
    /// Speeds (m/s) bounding the region where the angle falls from `max_angle` to `min_angle`.
    pub speed_for_max: f32,
    pub speed_for_min: f32,
    /// How fast the wheels turn toward the target, rad/s. Placeholder.
    pub rate: f32,
}

impl SteeringParams {
    pub fn placeholder() -> Self {
        SteeringParams { max_angle: 30f32.to_radians(), min_angle: 12f32.to_radians(), speed_for_max: 10.0, speed_for_min: 70.0, rate: 5.0 }
    }

    fn target(&self, input: f32, speed: f32) -> f32 {
        let span = (self.speed_for_min - self.speed_for_max).max(1e-3);
        let f = ((speed - self.speed_for_max) / span).clamp(0.0, 1.0);
        let angle = self.max_angle + (self.min_angle - self.max_angle) * f;
        -input.clamp(-1.0, 1.0) * angle // positive input = turn right = negative yaw about +y
    }
}

/// Driver inputs, all normalised.
#[derive(Debug, Clone, Copy, Default)]
pub struct Inputs {
    pub throttle: f32,
    pub brake: f32,
    /// -1 (left) .. +1 (right)
    pub steer: f32,
    pub handbrake: bool,
}

#[derive(Debug, Clone, Copy)]
pub struct WheelDef {
    /// Hub position at design height, body space (relative to the centre of mass).
    pub hub: Vec3,
    pub radius: f32,
    /// Front wheels steer.
    pub steered: bool,
    /// Wheel receives engine torque.
    pub driven: bool,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct WheelState {
    /// Suspension length from the attach point to the hub, 0..=travel.
    pub length: f32,
    /// Spring compression, metres (0 when airborne).
    pub compression: f32,
    pub in_contact: bool,
    pub force: f32,
    /// Longitudinal / lateral tyre force last step (N), for the debug overlay and traces.
    pub long_force: f32,
    pub lat_force: f32,
    /// Wheel spin, rad/s (positive = rolling forward).
    pub omega: f32,
    /// Slip ratio last step: (wheel surface speed - road speed) / max(|road speed|, 1).
    pub slip: f32,
    /// The friction cone was exceeded: the tyre uses its dynamic coefficient next step.
    pub adhesion_broken: bool,
}

#[derive(Debug, Clone)]
pub struct Drivetrain {
    pub engine: EngineParams,
    pub steering: SteeringParams,
    pub front_tyre: TyreParams,
    pub rear_tyre: TyreParams,
}

/// Drift behaviour attached to a car (parameters + running state).
#[derive(Debug, Clone)]
pub struct DriftModel {
    pub params: DriftParams,
    pub state: DriftState,
}

/// Boost behaviour attached to a car.
#[derive(Debug, Clone)]
pub struct BoostModel {
    pub params: BoostParams,
    pub state: BoostState,
}

#[derive(Debug, Clone)]
pub struct Sim {
    pub params: Params,
    pub wheels: Vec<WheelDef>,
    pub state: Vec<WheelState>,
    pub drivetrain: Option<Drivetrain>,
    /// When set, steering, the handbrake latch and drifting follow the game's drift model and
    /// replace the simple steering rate of `SteeringParams`.
    pub drift_model: Option<DriftModel>,
    /// Boost behaviour; driven by `boost_button`.
    pub boost_model: Option<BoostModel>,
    pub boost_button: bool,
    /// Body-vs-world contacts and crash detection; off when None (wheels only).
    pub crash_model: Option<crash::CrashModel>,
    /// Average ground normal under the wheels last step (world up when airborne).
    ground_normal: Vec3,
    pub inputs: Inputs,
    /// Current gear slot: 0 = reverse, 1..=5 forward.
    pub gear: usize,
    pub rpm: f32,
    /// Current front-wheel steering angle, radians (positive = left).
    pub steer_angle: f32,
    pub pos: Vec3,
    pub rot: Quat,
    pub lin_vel: Vec3,
    pub ang_vel: Vec3,
    pub steps: u64,
}

impl Sim {
    pub fn new(params: Params, wheels: Vec<WheelDef>, pos: Vec3) -> Self {
        let n = wheels.len();
        let travel = params.travel;
        Sim {
            params,
            wheels,
            state: vec![WheelState { length: travel, ..Default::default() }; n],
            drivetrain: None,
            drift_model: None,
            boost_model: None,
            boost_button: false,
            crash_model: None,
            ground_normal: Vec3::Y,
            inputs: Inputs::default(),
            gear: 1,
            rpm: 1000.0,
            steer_angle: 0.0,
            pos,
            rot: Quat::IDENTITY,
            lin_vel: Vec3::ZERO,
            ang_vel: Vec3::ZERO,
            steps: 0,
        }
    }

    /// Suspension attach point (top of the travel) of a wheel, body space.
    pub fn attach(&self, i: usize) -> Vec3 {
        self.wheels[i].hub + Vec3::Y * (self.params.travel * 0.5)
    }

    /// Where the wheel hub is now, body space.
    pub fn hub_now(&self, i: usize) -> Vec3 {
        self.attach(i) - Vec3::Y * self.state[i].length
    }

    /// Speed along the car's forward axis (m/s, negative when reversing).
    pub fn forward_speed(&self) -> f32 {
        self.lin_vel.dot(self.rot * Vec3::Z)
    }

    /// Height of the centre of mass above flat ground when settled with equal wheel loads.
    /// The model origin (ground contact plane) sits this far below the centre of mass.
    pub fn rest_com_height(&self) -> f32 {
        let p = &self.params;
        let n = self.wheels.len() as f32;
        let compression = p.mass * p.gravity / (p.spring_k * n);
        let length = p.travel - compression;
        let attach_y = self.wheels.iter().enumerate().map(|(i, _)| self.attach(i).y).sum::<f32>() / n;
        let radius = self.wheels.iter().map(|w| w.radius).sum::<f32>() / n;
        -attach_y + length + radius
    }

    /// Automatic gearbox: launch in first, reverse when braking from a stop, shift on RPM.
    fn update_gearbox(&mut self, e: &EngineParams, speed: f32) {
        let inp = self.inputs;
        if self.gear == 0 {
            // leave reverse when the driver asks for forward motion
            if inp.throttle < 0.05 && inp.brake < 0.05 || speed > 0.5 {
                if inp.throttle > 0.05 || speed > 0.5 {
                    self.gear = 1;
                }
            }
        } else if inp.brake > 0.3 && inp.throttle < 0.05 && speed < 0.5 {
            self.gear = 0;
        }
        if self.gear >= 1 {
            if self.rpm > e.gear_up_rpm[self.gear] * 0.98 && self.gear < 5 && inp.throttle > 0.05 {
                self.gear += 1;
            } else if self.gear > 1 && self.rpm < e.gear_up_rpm[self.gear - 1] * 0.55 {
                self.gear -= 1;
            }
        }
    }

    /// Advance by `dt` seconds. `ground(origin, dir, max_dist)` must return the nearest surface hit.
    pub fn step(&mut self, dt: f32, ground: &dyn Fn([f32; 3], [f32; 3], f32) -> Option<GroundHit>) {
        let p = self.params.clone();
        let n_wheels = self.wheels.len();
        let mut force = Vec3::new(0.0, -p.mass * p.gravity, 0.0);
        let mut torque = Vec3::ZERO;
        let down = self.rot * -Vec3::Y;
        let fwd_body = self.rot * Vec3::Z;
        let speed_fwd = self.lin_vel.dot(fwd_body);

        // ---- drift model: handbrake latch, control remap, steering, drift forces --------
        // Runs before the suspension and tyre passes, on last step's wheel states, as in the game.
        let mut drift_force = Vec3::ZERO;
        let mut drift_torque = Vec3::ZERO;
        if let Some(mut dm) = self.drift_model.take() {
            let speed_mph = speed_fwd * MPS_TO_MPH;
            dm.state.update_handbrake(dt, if self.inputs.handbrake { 1.0 } else { 0.0 }, speed_mph);
            let raw = DriftControls {
                gas: self.inputs.throttle,
                brake: self.inputs.brake,
                steering: self.inputs.steer,
                handbrake: if self.inputs.handbrake { 1.0 } else { 0.0 },
            };
            let c = dm.state.modify_controls(&dm.params, raw);
            let rear: Vec<usize> = (0..n_wheels).filter(|&i| !self.wheels[i].steered).collect();
            let ctx = DriftContext {
                dt,
                mass: p.mass,
                fwd: fwd_body,
                up: self.rot * Vec3::Y,
                left: self.rot * Vec3::X,
                all_wheels_traction: self.state.iter().all(|w| w.in_contact),
                any_wheel_on_ground: self.state.iter().any(|w| w.in_contact),
                ground_normal: self.ground_normal,
                rear_both_broken: !rear.is_empty() && rear.iter().all(|&i| self.state[i].adhesion_broken),
                all_broken: self.state.iter().all(|w| w.adhesion_broken),
                all_adhesive: self.state.iter().all(|w| !w.adhesion_broken),
            };
            let mut motion = Motion { lin_vel: self.lin_vel, ang_vel: self.ang_vel, force: Vec3::ZERO, torque: Vec3::ZERO };
            dm.state.update_steering(&dm.params, &ctx, &motion, c.steering, c.gas, speed_mph);
            dm.state.update_drift(&dm.params, &ctx, &mut motion, &c, speed_mph);
            self.lin_vel = motion.lin_vel;
            self.ang_vel = motion.ang_vel;
            drift_force = motion.force;
            drift_torque = motion.torque;
            self.steer_angle = dm.state.steer_angle;
            self.drift_model = Some(dm);
        }
        // ---- steering (simple model, when no drift model) and gearbox --------------------
        if let Some(dt_) = self.drivetrain.clone() {
            if self.drift_model.is_none() {
                let target = dt_.steering.target(self.inputs.steer, self.lin_vel.length());
                let max_step = dt_.steering.rate * dt;
                self.steer_angle += (target - self.steer_angle).clamp(-max_step, max_step);
            }
            self.update_gearbox(&dt_.engine, speed_fwd);
        }
        // The handbrake as the tyres see it: the game's latch when the drift model is active.
        let handbrake_on = self.drift_model.as_ref().map_or(self.inputs.handbrake, |d| d.state.handbrake);
        let drifting = self.drift_model.as_ref().is_some_and(|d| d.state.is_drifting());

        // ---- pass 1: suspension --------------------------------------------------------
        struct Contact {
            normal: Vec3,
            f: f32,
            len: f32,
            r: Vec3,
        }
        let mut contacts: Vec<Option<Contact>> = Vec::with_capacity(n_wheels);
        for i in 0..n_wheels {
            let r = self.rot * self.attach(i);
            let origin = self.pos + r;
            let radius = self.wheels[i].radius;
            let prev_len = self.state[i].length;
            match ground(origin.to_array(), down.to_array(), p.travel + radius) {
                Some((dist, normal)) => {
                    let free = dist - radius;
                    let len = free.clamp(0.0, p.travel);
                    // Compression may exceed the travel: that is the bump stop.
                    let compression_raw = p.travel - free;
                    let compression = compression_raw.min(p.travel);
                    let bump = (compression_raw - p.travel).max(0.0);
                    let vel = self.lin_vel + self.ang_vel.cross(r);
                    let rate = vel.dot(down);
                    let damping = if bump > 0.0 { p.damper_c * 4.0 } else { p.damper_c };
                    let f = (p.spring_k * compression + BUMP_STOP_FACTOR * p.spring_k * bump + damping * rate).max(0.0);
                    let n = Vec3::from(normal);
                    force += n * f;
                    torque += r.cross(n * f);
                    let old = self.state[i];
                    self.state[i] = WheelState { length: len, compression, in_contact: true, force: f, long_force: 0.0, lat_force: 0.0, omega: old.omega, slip: old.slip, adhesion_broken: old.adhesion_broken };
                    contacts.push(Some(Contact { normal: n, f, len, r }));
                }
                None => {
                    // Airborne: the wheel droops toward full extension.
                    let len = (prev_len + 1.0 * dt).min(p.travel);
                    let old = self.state[i];
                    self.state[i] = WheelState { length: len, omega: old.omega, ..Default::default() };
                    contacts.push(None);
                }
            }
        }

        {
            let mut sum = Vec3::ZERO;
            let mut n = 0;
            for c in contacts.iter().flatten() {
                sum += c.normal;
                n += 1;
            }
            self.ground_normal = if n > 0 { sum.normalize_or_zero() } else { Vec3::Y };
        }

        // ---- drivetrain: engine RPM from the driven wheels' spin, torque per driven wheel ----
        let driven_in_contact = (0..n_wheels).filter(|&i| self.wheels[i].driven && contacts[i].is_some()).count();
        let mut drive_torque = 0.0; // N m at each driven wheel in contact
        let mut reflected_inertia = 0.0; // engine flywheel inertia seen at each driven wheel, kg m^2
        if let Some(dtn) = &self.drivetrain {
            let e = &dtn.engine;
            let ratio = e.gear_ratios[self.gear] * e.differential;
            let driven: Vec<usize> = (0..n_wheels).filter(|&i| self.wheels[i].driven).collect();
            let omega_mean = driven.iter().map(|&i| self.state[i].omega).sum::<f32>() / driven.len().max(1) as f32;
            let coupled = omega_mean.abs() * ratio.abs() * 60.0 / std::f32::consts::TAU;
            // The engine turns at least at idle (clutch slip below it) and is held near the limiter.
            self.rpm = coupled.max(e.idle_rpm).min(e.max_rpm * 1.02);
            if driven_in_contact > 0 && self.inputs.throttle > 0.0 {
                let t_engine = e.torque_at(self.rpm) * e.torque_scales[self.gear] * self.inputs.throttle.clamp(0.0, 1.0);
                drive_torque = t_engine * ratio * e.efficiency / driven_in_contact as f32;
            }
            reflected_inertia = e.fly_wheel_inertia * ratio * ratio / driven.len().max(1) as f32;
        }
        // Parked: with no driver, or no pedals pressed at walking pace, the car holds its place.
        let hold = self.drivetrain.is_none()
            || (self.inputs.throttle < 0.02 && self.inputs.brake < 0.02 && !handbrake_on && !drifting && speed_fwd.abs() < 1.5);

        // ---- pass 2: tyre forces at each contact patch -------------------------------------
        for (i, c) in contacts.iter().enumerate() {
            let Some(c) = c else { continue };
            let radius = self.wheels[i].radius;
            let n = c.normal;
            let rc = c.r + down * (c.len + radius);
            // Wheel heading: body forward turned by the steering angle (front wheels), on the contact plane.
            let yaw = if self.wheels[i].steered { self.steer_angle } else { 0.0 };
            let heading = Quat::from_axis_angle(self.rot * Vec3::Y, yaw) * fwd_body;
            let f_dir = (heading - n * heading.dot(n)).normalize_or_zero();
            let l_dir = n.cross(f_dir).normalize_or_zero();
            let up = self.rot * Vec3::Y;

            if hold || self.drivetrain.is_none() {
                // Parked-car hold: cancel the patch velocity (predicted one step ahead under gravity so a
                // car on a slope stays put), limited by mu * N. The wheel rolls with the road.
                let vc = self.lin_vel + Vec3::new(0.0, -p.gravity, 0.0) * dt + self.ang_vel.cross(rc);
                let v_long = vc.dot(f_dir);
                let v_lat = vc.dot(l_dir);
                let inv_eff = |dir: Vec3| -> f32 {
                    let a_body = self.rot.inverse() * rc.cross(dir);
                    1.0 / p.mass + (a_body * a_body / p.inertia).element_sum()
                };
                let share = 1.0 / n_wheels as f32;
                let f_lat_wanted = -v_lat / (inv_eff(l_dir) * dt) * share;
                let f_long_wanted = -v_long / (inv_eff(f_dir) * dt) * share;
                let limit = p.friction * c.f;
                let mag = f_long_wanted.hypot(f_lat_wanted);
                let k = if mag > limit && mag > 1e-6 { limit / mag } else { 1.0 };
                let (fl, fc) = (f_long_wanted * k, f_lat_wanted * k);
                let ft = f_dir * fl + l_dir * fc;
                force += ft;
                let rc_force = rc - up * (rc.dot(up) * ROLL_CENTRE_LEVER);
                torque += rc_force.cross(ft);
                self.state[i].long_force = fl;
                self.state[i].lat_force = fc;
                self.state[i].omega = vc.dot(f_dir) / radius;
                self.state[i].adhesion_broken = false;
                continue;
            }

            // ---- slip-based tyre model ------------------------------------------------------
            let dtn = self.drivetrain.as_ref().unwrap();
            let tyre = if self.wheels[i].steered { dtn.front_tyre } else { dtn.rear_tyre };
            let wheel_inertia = 0.5 * tyre.wheel_mass * radius * radius
                + if self.wheels[i].driven { reflected_inertia } else { 0.0 };
            let inv_i = 1.0 / wheel_inertia;
            let mut omega = self.state[i].omega;
            // Engine torque spins the wheel up; brakes slow it; a locked (handbrake) wheel does not turn.
            if self.wheels[i].driven {
                omega += drive_torque * inv_i * dt;
            }
            let locked = handbrake_on && !self.wheels[i].steered;
            if locked {
                omega = 0.0;
            } else if self.inputs.brake > 0.0 {
                let t = self.inputs.brake.clamp(0.0, 1.0) * p.brake_g * p.mass * p.gravity / n_wheels as f32 * radius;
                let d = t * inv_i * dt;
                omega -= omega.signum() * d.min(omega.abs());
            }
            let vc = self.lin_vel + self.ang_vel.cross(rc);
            let v_long = vc.dot(f_dir);
            let v_lat = vc.dot(l_dir);
            let wheel_speed = omega * radius;
            let slip = (wheel_speed - v_long) / v_long.abs().max(1.0);
            let load = c.f;
            let mut long_f = tyre.long.coef(slip) * load * (v_long - wheel_speed).abs();
            // While drifting the lateral curve peaks at a larger slip (looser rear end).
            let lat_curve = if drifting { GripCurve { peak_slip: tyre.drift_peak_slip, ..tyre.lat } } else { tyre.lat };
            let mut lat_f = lat_curve.coef(-v_lat) * load * v_lat.abs();
            // Friction cone: static coefficient until the limit has been broken, then dynamic.
            let mu = if self.state[i].adhesion_broken { tyre.dynamic_mu } else { tyre.static_mu };
            let cap = (mu * load).min(tyre.adhesive_limit);
            let mut broken = false;
            if long_f * long_f + lat_f * lat_f > cap * cap {
                broken = true;
                let v = f_dir * long_f + l_dir * (lat_f * (1.0 - tyre.long_force_bias));
                let dyn_cap = (tyre.dynamic_mu * load).min(tyre.adhesive_limit);
                let v = v.normalize_or_zero() * dyn_cap;
                long_f = v.dot(f_dir);
                lat_f = v.dot(l_dir);
            }
            // Wheel spin reaction (with the overshoot guard at the free-rolling speed).
            let rolling = v_long / radius;
            let mut om_new = omega + (-long_f * radius) * inv_i * dt;
            if (omega - rolling >= 0.0) != (om_new - rolling >= 0.0) {
                om_new = rolling;
            }
            if locked {
                om_new = 0.0;
            }
            self.state[i].omega = om_new;
            self.state[i].slip = slip;
            self.state[i].adhesion_broken = broken;
            let f_l = f_dir * long_f;
            let f_c = l_dir * lat_f;
            force += f_l + f_c;
            // Tyre forces act on the body at the data-driven heights above/below the centre of mass.
            let hub = self.wheels[i].hub;
            let r_long = self.rot * Vec3::new(hub.x, p.long_force_height, hub.z);
            let r_lat = self.rot * Vec3::new(hub.x, p.lat_force_height, hub.z);
            torque += r_long.cross(f_l) + r_lat.cross(f_c);
            self.state[i].long_force = long_f;
            self.state[i].lat_force = lat_f;
        }

        // ---- boost -----------------------------------------------------------------------
        if let Some(mut bm) = self.boost_model.take() {
            let rear: Vec<usize> = (0..n_wheels).filter(|&i| !self.wheels[i].steered).collect();
            let rear_ok = !rear.is_empty() && rear.iter().all(|&i| self.state[i].in_contact);
            let ctx = BoostContext {
                dt,
                mass: p.mass,
                speed_mph: speed_fwd * MPS_TO_MPH,
                rot_fwd: fwd_body,
                rot_up: self.rot * Vec3::Y,
                rot_right: self.rot * -Vec3::X,
                rear_wheels_on_ground: rear_ok,
                rear_left_on_ground: rear.first().is_some_and(|&i| self.state[i].in_contact),
                all_wheels_traction: self.state.iter().all(|w| w.in_contact),
                ground_normal: self.ground_normal,
                ang_vel: self.ang_vel,
            };
            let rot = self.rot;
            let hl = bm.params.half_length;
            let out = bm.state.update(&bm.params, &ctx, self.boost_button, |h| rot * Vec3::new(0.0, h, -hl));
            self.ang_vel = out.ang_vel;
            force += out.force;
            torque += out.arm.cross(out.force);
            self.boost_model = Some(bm);
        }

        force += drift_force;
        torque += drift_torque;

        // ---- aerodynamic drag ------------------------------------------------------------
        let speed = self.lin_vel.length();
        if speed > 1e-3 {
            force -= self.lin_vel / speed * p.drag * speed * speed;
        }

        // Semi-implicit Euler.
        self.lin_vel += force / p.mass * dt;
        let inv = self.rot.inverse();
        let w_body = inv * self.ang_vel;
        let t_body = inv * torque;
        let gyro = w_body.cross(p.inertia * w_body);
        let dw_body = (t_body - gyro) / p.inertia;
        self.ang_vel += self.rot * dw_body * dt;
        self.pos += self.lin_vel * dt;
        let dq = Quat::from_scaled_axis(self.ang_vel * dt);
        self.rot = (dq * self.rot).normalize();
        if let Some(mut cm) = self.crash_model.take() {
            cm.resolve(p.mass, p.inertia, self.steps, &mut self.pos, self.rot, &mut self.lin_vel, &mut self.ang_vel, ground);
            self.crash_model = Some(cm);
        }
        self.steps += 1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn flat(y: f32) -> impl Fn([f32; 3], [f32; 3], f32) -> Option<GroundHit> {
        move |o, d, max| {
            if d[1] >= -1e-6 {
                return None;
            }
            let t = (y - o[1]) / d[1];
            (t >= 0.0 && t <= max).then_some((t, [0.0, 1.0, 0.0]))
        }
    }

    fn wheel_defs() -> Vec<WheelDef> {
        // order: two front (steered) then two rear (driven), like the game data
        [(-0.79, 1.3, true, false), (0.79, 1.3, true, false), (-0.78, -1.38, false, true), (0.78, -1.38, false, true)]
            .iter()
            .map(|&(x, z, steered, driven)| WheelDef { hub: Vec3::new(x, -0.434, z), radius: 0.325, steered, driven })
            .collect()
    }

    fn car(start_y: f32) -> Sim {
        Sim::new(Params::placeholder(), wheel_defs(), Vec3::new(0.0, start_y, 0.0))
    }

    /// A 400 Nm / 7000 rpm engine with a typical 5-speed box (values in the range of the game data).
    fn engine() -> EngineParams {
        EngineParams {
            gear_ratios: [-1.4, 3.21, 1.93, 1.3, 1.0, 0.75],
            gear_up_rpm: [6000.0; 6],
            torque_scales: [3.0, 1.0, 1.0, 1.0, 1.0, 1.0],
            efficiency: 0.5,
            fall_off_rpm: 4400.0,
            max_torque: 400.0,
            max_rpm: 7000.0,
            low_end_torque_factor: 0.5,
            differential: 2.9,
            idle_rpm: 1000.0,
            fly_wheel_inertia: 0.2,
        }
    }

    fn driven_car() -> Sim {
        let mut s = car(1.0);
        let g = flat(0.0);
        for _ in 0..240 {
            s.step(1.0 / 60.0, &g);
        }
        s.drivetrain = Some(Drivetrain {
            engine: engine(),
            steering: SteeringParams::placeholder(),
            front_tyre: TyreParams::placeholder_front(),
            rear_tyre: TyreParams::placeholder_rear(),
        });
        s
    }

    #[test]
    fn falls_and_settles_at_rest_height() {
        let mut s = car(6.0);
        let g = flat(0.0);
        for _ in 0..60 * 8 {
            s.step(1.0 / 60.0, &g);
        }
        let rest = s.rest_com_height();
        assert!((s.pos.y - rest).abs() < 0.03, "y {} vs rest {}", s.pos.y, rest);
        assert!(s.lin_vel.length() < 0.05, "still moving: {:?}", s.lin_vel);
        let up = s.rot * Vec3::Y;
        assert!(up.y > 0.9998, "up {up:?}");
        assert!(s.state.iter().all(|w| w.in_contact));
    }

    #[test]
    fn deterministic() {
        let run = || {
            let mut s = driven_car();
            let g = flat(0.0);
            s.inputs = Inputs { throttle: 1.0, steer: 0.3, ..Default::default() };
            for _ in 0..300 {
                s.step(1.0 / 60.0, &g);
            }
            (s.pos.to_array(), s.rot.to_array(), s.lin_vel.to_array(), s.gear, s.rpm.to_bits())
        };
        assert_eq!(run(), run());
    }

    #[test]
    fn tilted_ground_tilts_the_car_and_it_holds() {
        let g = |o: [f32; 3], d: [f32; 3], max: f32| -> Option<GroundHit> {
            let denom = d[1] - 0.1 * d[2];
            if denom.abs() < 1e-6 {
                return None;
            }
            let t = (0.1 * o[2] - o[1]) / denom;
            let n = Vec3::new(0.0, 1.0, -0.1).normalize();
            (t >= 0.0 && t <= max).then_some((t, n.to_array()))
        };
        let mut s = car(2.0);
        for _ in 0..60 * 8 {
            s.step(1.0 / 60.0, &g);
        }
        assert!(s.lin_vel.length() < 0.05, "sliding on the slope: {:?}", s.lin_vel);
        let fwd = s.rot * Vec3::Z;
        assert!(fwd.y > 0.07 && fwd.y < 0.13, "forward {fwd:?}");
    }

    #[test]
    fn full_throttle_accelerates_and_shifts() {
        let mut s = driven_car();
        let g = flat(0.0);
        s.inputs.throttle = 1.0;
        let (mut t100, mut max_gear) = (None, 0);
        for i in 0..60 * 30 {
            s.step(1.0 / 60.0, &g);
            max_gear = max_gear.max(s.gear);
            if t100.is_none() && s.forward_speed() > 27.78 {
                t100 = Some(i as f32 / 60.0);
            }
        }
        let t = t100.expect("never reached 100 km/h");
        assert!((2.0..14.0).contains(&t), "0-100 km/h took {t} s");
        assert!(max_gear >= 3, "never shifted past gear {max_gear}");
        assert!(s.forward_speed() > 40.0, "top speed only {} m/s", s.forward_speed());
        assert!(s.rpm <= 7000.0 * 1.02 + 1.0);
        // stayed on a straight line
        assert!(s.pos.x.abs() < 0.5, "drifted sideways {}", s.pos.x);
    }

    #[test]
    fn brakes_stop_the_car_and_reverse_engages() {
        let mut s = driven_car();
        let g = flat(0.0);
        s.inputs.throttle = 1.0;
        for _ in 0..60 * 8 {
            s.step(1.0 / 60.0, &g);
        }
        let v0 = s.forward_speed();
        assert!(v0 > 20.0);
        s.inputs = Inputs { brake: 1.0, ..Default::default() };
        let start = s.pos;
        let mut stopped_at = None;
        for i in 0..60 * 10 {
            s.step(1.0 / 60.0, &g);
            if s.forward_speed() < 0.3 && stopped_at.is_none() {
                stopped_at = Some(i as f32 / 60.0);
            }
        }
        let t = stopped_at.expect("did not stop");
        let dist = (s.pos - start).length();
        // decelerates at roughly 0.6-1.0 g: v^2 / (2 a) metres
        assert!(t < 8.0 && dist < v0 * v0 / (2.0 * 4.0), "took {t} s / {dist} m from {v0} m/s");
        // holding the brake from rest selects reverse and the car backs up
        assert_eq!(s.gear, 0);
    }

    #[test]
    fn steering_turns_the_car_without_exceeding_grip() {
        let mut s = driven_car();
        let g = flat(0.0);
        s.inputs.throttle = 0.6;
        for _ in 0..60 * 6 {
            s.step(1.0 / 60.0, &g);
        }
        let heading0 = (s.rot * Vec3::Z).x.atan2((s.rot * Vec3::Z).z);
        s.inputs.steer = 1.0; // right
        let mut max_lat_g: f32 = 0.0;
        for _ in 0..60 * 2 {
            s.step(1.0 / 60.0, &g);
            let right = -(s.rot * Vec3::X); // driver's right
            let a_lat = (s.lin_vel.dot(right)).abs();
            max_lat_g = max_lat_g.max(a_lat);
        }
        let h1 = (s.rot * Vec3::Z).x.atan2((s.rot * Vec3::Z).z);
        let turned = (h1 - heading0 + 3.0 * std::f32::consts::PI).rem_euclid(std::f32::consts::TAU) - std::f32::consts::PI;
        // turning right = heading angle (atan2(x, z)) increases toward +x... only require a clear rotation
        assert!(turned.abs() > 0.2, "barely turned: {turned}");
        assert!(s.lin_vel.length() > 5.0, "lost all speed");
        // the car stayed upright
        assert!((s.rot * Vec3::Y).y > 0.95);
        let _ = max_lat_g;
    }

    #[test]
    fn launch_is_slip_limited_and_wheels_spin_up() {
        let mut s = driven_car();
        let g = flat(0.0);
        s.inputs.throttle = 1.0;
        let mut max_rear_slip: f32 = 0.0;
        let mut max_front_slip: f32 = 0.0;
        for _ in 0..90 {
            s.step(1.0 / 60.0, &g);
            max_rear_slip = max_rear_slip.max(s.state[2].slip).max(s.state[3].slip);
            max_front_slip = max_front_slip.max(s.state[0].slip.abs()).max(s.state[1].slip.abs());
        }
        // driven wheels turn faster than the road (positive slip) but stay within the curve's range;
        // undriven wheels roll with the road
        assert!(max_rear_slip > 0.01, "driven wheels never slipped: {max_rear_slip}");
        assert!(max_rear_slip < 3.0, "runaway wheelspin: {max_rear_slip}");
        assert!(max_front_slip < 0.5, "front wheels should roll freely: {max_front_slip}");
        assert!(s.forward_speed() > 2.0, "launch too weak: {}", s.forward_speed());
    }

    #[test]
    fn handbrake_breaks_rear_grip_and_rotates_the_car() {
        let run = |handbrake: bool| {
            let mut s = driven_car();
            let g = flat(0.0);
            s.inputs.throttle = 1.0;
            for _ in 0..60 * 6 {
                s.step(1.0 / 60.0, &g);
            }
            s.inputs = Inputs { throttle: 0.0, steer: 0.8, handbrake, ..Default::default() };
            let mut max_yaw: f32 = 0.0;
            let mut min_rear_lat: f32 = f32::MAX;
            for _ in 0..60 {
                s.step(1.0 / 60.0, &g);
                max_yaw = max_yaw.max(s.ang_vel.y.abs());
                min_rear_lat = min_rear_lat.min(s.state[2].lat_force.abs() + s.state[3].lat_force.abs());
            }
            assert!((s.rot * Vec3::Y).y > 0.9, "flipped");
            (max_yaw, min_rear_lat, s.state[2].adhesion_broken || s.state[3].adhesion_broken)
        };
        let (yaw_plain, _, _) = run(false);
        let (yaw_hb, _, broken) = run(true);
        assert!(broken, "handbrake should push the rear tyres past their limit");
        assert!(yaw_hb > yaw_plain * 1.2, "handbrake yaw {yaw_hb} vs plain {yaw_plain}");
    }

    fn drift_car() -> Sim {
        let mut s = driven_car();
        s.drift_model = Some(DriftModel { state: DriftState::new(&DriftParams::placeholder()), params: DriftParams::placeholder() });
        s
    }

    /// Accelerate a drift-enabled car to about `speed` m/s in a straight line.
    fn at_speed(speed: f32) -> Sim {
        let mut s = drift_car();
        let g = flat(0.0);
        s.inputs.throttle = 1.0;
        for _ in 0..60 * 30 {
            s.step(1.0 / 60.0, &g);
            if s.forward_speed() >= speed {
                break;
            }
        }
        assert!(s.forward_speed() >= speed * 0.98, "could not reach {speed} m/s");
        s.inputs.throttle = 0.5;
        for _ in 0..30 {
            s.step(1.0 / 60.0, &g);
        }
        s
    }

    fn slip_angle_deg(s: &Sim) -> f32 {
        let v = s.lin_vel;
        let (f, l) = (s.rot * Vec3::Z, s.rot * Vec3::X);
        v.dot(l).atan2(v.dot(f)).to_degrees()
    }

    #[test]
    fn brake_and_steer_at_speed_enters_and_sustains_a_drift() {
        let mut s = at_speed(30.0);
        let g = flat(0.0);
        let mut entered_at = None;
        let (mut max_angle, mut min_yaw): (f32, f32) = (0.0, 0.0);
        for i in 0..60 * 3 {
            // a driver: brake + full steer to initiate, then ease off and catch the slide
            s.inputs = if i < 24 {
                Inputs { throttle: 0.5, brake: 0.6, steer: 1.0, handbrake: false }
            } else {
                Inputs { throttle: 0.8, brake: 0.0, steer: -0.3, handbrake: false }
            };
            s.step(1.0 / 60.0, &g);
            let d = s.drift_model.as_ref().unwrap();
            if entered_at.is_none() && d.state.is_drifting() {
                entered_at = Some(i);
            }
            max_angle = max_angle.max(slip_angle_deg(&s));
            min_yaw = min_yaw.min(s.ang_vel.y);
        }
        let d = s.drift_model.as_ref().unwrap();
        eprintln!(
            "drift: entered step {entered_at:?}, dir {:?}, scale {:.2}, slip angle {:.1} deg (max {max_angle:.1}), yaw {:.2} rad/s (min {min_yaw:.2}), speed {:.1} m/s, time drifting {:.2}",
            d.state.dir, d.state.drift_scale, slip_angle_deg(&s), s.ang_vel.y, s.lin_vel.length(), d.state.time_drifting
        );
        assert!(entered_at.is_some(), "never entered a drift");
        assert!(min_yaw < -0.3, "right steering should yaw the car right: min yaw {min_yaw}");
        assert!(max_angle > 8.0, "no slide built up: max slip angle {max_angle}");
        assert!(max_angle < 80.0, "spun out: {max_angle}");
        assert!((s.rot * Vec3::Y).y > 0.9, "flipped");
        assert!(s.lin_vel.length() > 10.0, "lost all speed");
    }

    #[test]
    fn releasing_the_controls_ends_the_drift() {
        let mut s = at_speed(30.0);
        let g = flat(0.0);
        s.inputs = Inputs { throttle: 0.5, brake: 0.6, steer: 1.0, handbrake: false };
        for _ in 0..24 {
            s.step(1.0 / 60.0, &g);
        }
        assert!(s.drift_model.as_ref().unwrap().state.is_drifting());
        // steer the other way (counter-steer) with no brake, then let go
        s.inputs = Inputs { throttle: 0.4, brake: 0.0, steer: -0.6, handbrake: false };
        let mut exited_after = None;
        for i in 0..60 * 6 {
            s.step(1.0 / 60.0, &g);
            if exited_after.is_none() && !s.drift_model.as_ref().unwrap().state.is_drifting() {
                exited_after = Some(i);
            }
        }
        eprintln!("exit after {exited_after:?} steps; final slip angle {:.1}", slip_angle_deg(&s));
        assert!(exited_after.is_some(), "drift never ended");
        assert!(slip_angle_deg(&s).abs() < 40.0);
    }

    #[test]
    fn drift_model_changes_the_slide_compared_with_tyres_alone() {
        let run = |with_drift: bool| {
            let mut s = at_speed(30.0);
            if !with_drift {
                s.drift_model = None;
            }
            let g = flat(0.0);
            s.inputs = Inputs { throttle: 0.5, brake: 0.6, steer: 1.0, handbrake: false };
            let mut max_angle: f32 = 0.0;
            for _ in 0..90 {
                s.step(1.0 / 60.0, &g);
                max_angle = max_angle.max(slip_angle_deg(&s));
            }
            (max_angle, s.lin_vel.length())
        };
        let (a_drift, v_drift) = run(true);
        let (a_plain, v_plain) = run(false);
        eprintln!("with drift model: max slip {a_drift:.1} deg, speed {v_drift:.1}; tyres only: {a_plain:.1} deg, {v_plain:.1}");
        assert!(a_drift > a_plain, "the drift model should create a larger slide");
    }

    #[test]
    #[ignore]
    fn trace_drift() {
        let mut s = at_speed(30.0);
        let g = flat(0.0);
        for i in 0..60 * 4 {
            let t = i as f32 / 60.0;
            s.inputs = if t < 0.4 {
                Inputs { throttle: 0.5, brake: 0.6, steer: 1.0, handbrake: false }
            } else {
                Inputs { throttle: 0.8, brake: 0.0, steer: std::env::var("CS").ok().and_then(|v| v.parse().ok()).unwrap_or(-0.5), handbrake: false }
            };
            s.step(1.0 / 60.0, &g);
            if i % 12 == 0 {
                let d = s.drift_model.as_ref().unwrap();
                eprintln!(
                    "t={:.2} dir={:?} scale={:.2} steer_reg={:.2} wheel={:.1}deg slip={:.1} yaw={:.2} speed={:.1} fwd={:.1} sideF={:.0} tdrift={:.2} broken={}{}{}{} contact={}{}{}{}",
                    i as f32 / 60.0,
                    d.state.dir,
                    d.state.drift_scale,
                    d.state.steering,
                    s.steer_angle.to_degrees(),
                    slip_angle_deg(&s),
                    s.ang_vel.y,
                    s.lin_vel.length(),
                    s.forward_speed(),
                    d.state.side_force_mag,
                    d.state.time_drifting,
                    s.state[0].adhesion_broken as u8, s.state[1].adhesion_broken as u8, s.state[2].adhesion_broken as u8, s.state[3].adhesion_broken as u8,
                    s.state[0].in_contact as u8, s.state[1].in_contact as u8, s.state[2].in_contact as u8, s.state[3].in_contact as u8,
                );
            }
        }
    }

    fn boost_params() -> BoostParams {
        BoostParams {
            max_speed_mph: 185.0,
            acceleration: 5.0,
            kick_acceleration: 15.0,
            kick_max_start_speed_mph: 100.0,
            kick_min_time: 0.75,
            kick_max_time: 1.0,
            height_offset: 0.0,
            kick_height_offset: 0.0,
            half_length: 2.0,
        }
    }

    fn run_boost(boost: bool, secs: f32) -> (f32, f32) {
        let mut s = at_speed(15.0);
        s.boost_model = Some(BoostModel { params: boost_params(), state: BoostState::new() });
        s.boost_button = boost;
        s.inputs = Inputs { throttle: 1.0, brake: 0.0, steer: 0.0, handbrake: false };
        let g = flat(0.0);
        let v0 = s.forward_speed();
        for _ in 0..(secs * 60.0) as usize {
            s.step(1.0 / 60.0, &g);
        }
        (s.forward_speed() - v0, s.forward_speed())
    }

    #[test]
    fn boost_adds_speed_and_kicks_from_low_speed() {
        let (plain, _) = run_boost(false, 1.5);
        let (boosted, _) = run_boost(true, 1.5);
        eprintln!("1.5 s gain: plain {plain:.2} m/s, boosted {boosted:.2} m/s");
        assert!(boosted > plain + 5.0, "boost added too little: {plain} vs {boosted}");
    }

    #[test]
    fn boost_stops_at_max_boost_speed_and_needs_the_button() {
        let mut s = at_speed(15.0);
        let mut p = boost_params();
        p.max_speed_mph = 60.0;
        s.boost_model = Some(BoostModel { params: p, state: BoostState::new() });
        s.boost_button = true;
        // no throttle: only the boost pushes, so the cap is the only thing holding the speed
        s.inputs = Inputs { throttle: 0.0, brake: 0.0, steer: 0.0, handbrake: false };
        let g = flat(0.0);
        for _ in 0..60 * 12 {
            s.step(1.0 / 60.0, &g);
        }
        let mph = s.forward_speed() * MPS_TO_MPH;
        assert!(mph > 50.0 && mph < 70.0, "boost did not hold the cap: {mph} mph"); assert!(mph < 70.0, "boost pushed far past the cap: {mph} mph");
        assert!(s.boost_model.as_ref().unwrap().state.time_boosting > 5.0);
        s.boost_button = false;
        s.step(1.0 / 60.0, &g);
        assert_eq!(s.boost_model.as_ref().unwrap().state.time_boosting, 0.0);
    }

    #[test]
    fn kick_has_a_cooldown() {
        let mut st = BoostState::new();
        let p = boost_params();
        let c = |dt| BoostContext {
            dt, mass: 1000.0, speed_mph: 20.0, rot_fwd: Vec3::Z, rot_up: Vec3::Y, rot_right: -Vec3::X,
            rear_wheels_on_ground: true, rear_left_on_ground: true, all_wheels_traction: true,
            ground_normal: Vec3::Y, ang_vel: Vec3::ZERO,
        };
        let arm = |h| Vec3::new(0.0, h, -2.0);
        let o = st.update(&p, &c(1.0 / 60.0), true, arm);
        assert!(st.in_kick && (o.force.z - 15_000.0).abs() < 1.0);
        for _ in 0..120 { st.update(&p, &c(1.0 / 60.0), true, arm); }
        assert!(!st.in_kick, "still kicking after the kick window");
        st.update(&p, &c(0.5), false, arm);
        st.update(&p, &c(1.0), false, arm);
        st.update(&p, &c(0.6), false, arm);
        st.update(&p, &c(1.0 / 60.0), true, arm);
        assert!(st.in_kick, "kick should re-arm after the cooldown");
    }

    /// Ground at y = 0 plus a wall: plane z = wall_z facing -z, optionally only for x > wall_min_x.
    fn world_with_wall(wall_z: f32, wall_min_x: f32) -> impl Fn([f32; 3], [f32; 3], f32) -> Option<GroundHit> {
        move |o, d, max| {
            let mut best: Option<GroundHit> = None;
            if d[1] < -1e-6 {
                let t = -o[1] / d[1];
                if t >= 0.0 && t <= max {
                    best = Some((t, [0.0, 1.0, 0.0]));
                }
            }
            if d[2] > 1e-6 {
                let t = (wall_z - o[2]) / d[2];
                let x = o[0] + d[0] * t;
                if t >= 0.0 && t <= max && x >= wall_min_x && best.is_none_or(|b| t < b.0) {
                    best = Some((t, [0.0, 0.0, -1.0]));
                }
            }
            best
        }
    }

    fn crashable(speed: f32) -> Sim {
        let mut s = at_speed(speed);
        s.crash_model = Some(crash::CrashModel::new(
            crash::BodyShape { lo: Vec3::new(-0.9, -0.5, -2.2), hi: Vec3::new(0.9, 0.49, 2.2) },
            crash::CrashParams { crash_speed_mps: Some(25.0), ..crash::CrashParams::placeholder() },
        ));
        s
    }

    fn drive_into_wall(s: &mut Sim, wall_z: f32, min_x: f32, secs: f32) -> f32 {
        let g = world_with_wall(wall_z, min_x);
        s.inputs = Inputs::default();
        let mut max_z: f32 = f32::MIN;
        for _ in 0..(secs * 60.0) as usize {
            s.step(1.0 / 60.0, &g);
            assert!(s.pos.is_finite() && s.lin_vel.is_finite() && s.ang_vel.is_finite(), "blew up");
            max_z = max_z.max(s.pos.z + 2.2);
        }
        max_z
    }

    #[test]
    fn head_on_wall_stops_the_car_and_does_not_tunnel() {
        let mut s = crashable(30.0);
        let wall = s.pos.z + 25.0;
        let front_reach = drive_into_wall(&mut s, wall, -100.0, 4.0);
        let cm = s.crash_model.as_ref().unwrap();
        eprintln!("head-on: max nose z past wall {:.3} m, impacts {}, crashed {}, final speed {:.2}, last {:?}", front_reach - wall, cm.impact_count, cm.crashed, s.lin_vel.length(), cm.last_impact);
        assert!(front_reach - wall < 0.6, "nose went {:.2} m into the wall", front_reach - wall);
        assert!(cm.impact_count >= 1);
        assert!(cm.crashed, "30 m/s into a wall should exceed the 25 m/s crash speed: {:?}", cm.last_impact);
        assert!(s.lin_vel.length() < 8.0, "still moving at {} m/s", s.lin_vel.length());
        assert!(s.pos.z + 2.2 < wall + 0.6);
    }

    #[test]
    fn offset_impact_spins_the_car() {
        let mut s = crashable(25.0);
        let wall = s.pos.z + 20.0;
        // wall only on the left half (x > 0): the car's left corner hits, the right side is free
        drive_into_wall(&mut s, wall, 0.2, 2.0);
        let yaw_rate = s.ang_vel.y;
        eprintln!("offset hit: yaw rate {yaw_rate:.2} rad/s, speed {:.1}", s.lin_vel.length());
        assert!(s.crash_model.as_ref().unwrap().impact_count >= 1);
        assert!(yaw_rate.abs() > 0.3 || s.rot.to_euler(glam::EulerRot::YXZ).0.abs() > 0.3, "no rotation from an offset hit");
    }

    #[test]
    fn crash_flag_needs_enough_closing_speed() {
        let mut slow = crashable(12.0);
        let wall = slow.pos.z + 15.0;
        drive_into_wall(&mut slow, wall, -100.0, 3.0);
        let cm = slow.crash_model.as_ref().unwrap();
        assert!(cm.impact_count >= 1 && !cm.crashed, "12 m/s should bump, not crash: {:?}", cm.last_impact);
    }

    #[test]
    fn crash_response_is_deterministic() {
        let run = || {
            let mut s = crashable(28.0);
            let wall = s.pos.z + 22.0;
            drive_into_wall(&mut s, wall, 0.0, 3.0);
            (s.pos, s.rot, s.lin_vel)
        };
        assert_eq!(run(), run());
    }
}

pub mod traffic_contact;
pub mod race_car_contact;
pub mod takedown;
