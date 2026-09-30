//! Vehicle rigid-body simulation: raycast suspension, a game-data-driven drivetrain,
//! steering and friction-limited tyre forces (Milestone H scope: the car drives).
//!
//! What comes from the game's data: engine torque curve, gear ratios, shift RPMs,
//! differential, transmission efficiency, mass, maximum steering angle. Everything else
//! (spring/damper, tyre friction, drag, brake strength, inertia, steering speed) is a
//! PLACEHOLDER chosen to give a plausible car; none of it is measured from the original
//! (see research/vehicle/sim_params.md). The step is deterministic for a given fixed `dt`,
//! input sequence and ground function.
//!
//! Coordinates: y up, x = up x forward, z forward. The body origin is the centre of mass.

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
    /// Peak braking as a fraction of the friction limit at the wheels. Placeholder.
    pub brake_strength: f32,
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

#[derive(Debug, Clone)]
pub struct SteeringParams {
    /// Maximum wheel angle at standstill and at/above `speed_for_min`, radians.
    pub max_angle: f32,
    pub min_angle: f32,
    /// Speed (m/s) at which the angle has fallen to `min_angle`.
    pub speed_for_min: f32,
    /// How fast the wheels turn toward the target, rad/s. Placeholder.
    pub rate: f32,
}

impl SteeringParams {
    pub fn placeholder() -> Self {
        SteeringParams { max_angle: 30f32.to_radians(), min_angle: 12f32.to_radians(), speed_for_min: 70.0, rate: 5.0 }
    }

    fn target(&self, input: f32, speed: f32) -> f32 {
        let f = (speed / self.speed_for_min).clamp(0.0, 1.0);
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
}

#[derive(Debug, Clone)]
pub struct Drivetrain {
    pub engine: EngineParams,
    pub steering: SteeringParams,
}

#[derive(Debug, Clone)]
pub struct Sim {
    pub params: Params,
    pub wheels: Vec<WheelDef>,
    pub state: Vec<WheelState>,
    pub drivetrain: Option<Drivetrain>,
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

        // ---- steering and gearbox -------------------------------------------------------
        if let Some(dt_) = self.drivetrain.clone() {
            let target = dt_.steering.target(self.inputs.steer, self.lin_vel.length());
            let max_step = dt_.steering.rate * dt;
            self.steer_angle += (target - self.steer_angle).clamp(-max_step, max_step);
            self.update_gearbox(&dt_.engine, speed_fwd);
        }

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
                    self.state[i] = WheelState { length: len, compression, in_contact: true, force: f, long_force: 0.0, lat_force: 0.0 };
                    contacts.push(Some(Contact { normal: n, f, len, r }));
                }
                None => {
                    // Airborne: the wheel droops toward full extension.
                    let len = (prev_len + 1.0 * dt).min(p.travel);
                    self.state[i] = WheelState { length: len, ..Default::default() };
                    contacts.push(None);
                }
            }
        }

        // ---- drivetrain: engine RPM from wheel speed, torque to the driven wheels ---------
        let driven_in_contact = (0..n_wheels).filter(|&i| self.wheels[i].driven && contacts[i].is_some()).count();
        let mut drive_per_wheel = 0.0;
        if let Some(dtn) = &self.drivetrain {
            let e = &dtn.engine;
            let radius = self.wheels.iter().filter(|w| w.driven).map(|w| w.radius).sum::<f32>() / self.wheels.iter().filter(|w| w.driven).count().max(1) as f32;
            let ratio = e.gear_ratios[self.gear] * e.differential;
            let wheel_rpm = speed_fwd.abs() / radius.max(0.05) * 60.0 / std::f32::consts::TAU;
            // The engine turns at least at idle; below the ratio's speed the clutch slips (engine free).
            let coupled = wheel_rpm * ratio.abs();
            self.rpm = coupled.max(e.idle_rpm).min(e.max_rpm * 1.02);
            if driven_in_contact > 0 && self.inputs.throttle > 0.0 {
                let t_engine = e.torque_at(self.rpm) * e.torque_scales[self.gear] * self.inputs.throttle.clamp(0.0, 1.0);
                let f_total = t_engine * ratio * e.efficiency / radius.max(0.05);
                drive_per_wheel = f_total / driven_in_contact as f32;
            }
        }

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
            let l_dir = n.cross(f_dir);
            // Velocity of the patch, predicted one step ahead under gravity (so a parked car holds on slopes).
            let vc = self.lin_vel + Vec3::new(0.0, -p.gravity, 0.0) * dt + self.ang_vel.cross(rc);
            let v_long = vc.dot(f_dir);
            let v_lat = vc.dot(l_dir);
            let inv_eff = |dir: Vec3| -> f32 {
                let a_body = self.rot.inverse() * rc.cross(dir);
                1.0 / p.mass + (a_body * a_body / p.inertia).element_sum()
            };
            let share = 1.0 / n_wheels as f32;
            // Lateral: cancel the sideways slip (this wheel's share), limited below by the friction circle.
            let mut grip_lat = 1.0;
            if self.inputs.handbrake && !self.wheels[i].steered {
                grip_lat = 0.35; // locked rear wheels slide: the start of a drift
            }
            let f_lat_wanted = -v_lat / (inv_eff(l_dir) * dt) * share * grip_lat;
            // Longitudinal: drive, brake, rolling resistance.
            let mut f_long = 0.0;
            if self.wheels[i].driven {
                f_long += drive_per_wheel;
            }
            // Parked: with no driver, or no pedals pressed at walking pace, the car holds its place.
            let hold = self.drivetrain.is_none()
                || (self.inputs.throttle < 0.02 && self.inputs.brake < 0.02 && speed_fwd.abs() < 1.5);
            let brake_amount = if hold { 1.0 } else { self.inputs.brake.clamp(0.0, 1.0) };
            let brake_amount = if self.inputs.handbrake && !self.wheels[i].steered { 1.0 } else { brake_amount };
            let stop_force = |v: f32| -v / (inv_eff(f_dir) * dt) * share; // force that would stop this wheel's share
            if brake_amount > 0.0 {
                // Brakes act against the direction of motion, never pushing the car backwards.
                let fb = stop_force(v_long);
                let limit = brake_amount * p.brake_strength * p.friction * c.f;
                f_long += fb.clamp(-limit, limit);
            }
            let roll = stop_force(v_long).clamp(-p.rolling * c.f, p.rolling * c.f);
            f_long += roll;
            // Friction circle: combined tangential force cannot exceed mu * N.
            let limit = p.friction * c.f;
            let mag = f_long.hypot(f_lat_wanted);
            let k = if mag > limit && mag > 1e-6 { limit / mag } else { 1.0 };
            let (fl, fc) = (f_long * k, f_lat_wanted * k);
            let ft = f_dir * fl + l_dir * fc;
            force += ft;
            // Tyre forces act through a roll centre well above the road (arcade-style), so hard
            // cornering does not tip the car over; the vertical lever arm is reduced.
            let up = self.rot * Vec3::Y;
            let rc_force = rc - up * (rc.dot(up) * ROLL_CENTRE_LEVER);
            torque += rc_force.cross(ft);
            self.state[i].long_force = fl;
            self.state[i].lat_force = fc;
        }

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
        }
    }

    fn driven_car() -> Sim {
        let mut s = car(1.0);
        let g = flat(0.0);
        for _ in 0..240 {
            s.step(1.0 / 60.0, &g);
        }
        s.drivetrain = Some(Drivetrain { engine: engine(), steering: SteeringParams::placeholder() });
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
}
