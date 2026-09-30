//! Vehicle rigid-body simulation (Milestone G scope: fall onto the road and settle).
//!
//! A rigid body with four raycast suspension units. All constants in `Params` are
//! PLACEHOLDERS chosen to give a plausible car; none are measured from the original
//! game (see research/vehicle/sim_params.md). The step is deterministic for a given
//! fixed `dt` and ground function.
//!
//! Coordinates: y up, x right, z forward. The body origin is the centre of mass; the
//! wheel positions come from the game's vehicle attribute block, which is expressed
//! relative to it.

use glam::{Quat, Vec3};

/// End-stop stiffness relative to the spring once the suspension is fully compressed.
const BUMP_STOP_FACTOR: f32 = 30.0;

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
    /// Tyre friction coefficient (Coulomb limit on the tangential force at a contact patch).
    pub friction: f32,
}

impl Params {
    /// Placeholder values for a ~1300 kg coupe.
    pub fn placeholder() -> Self {
        let (m, w, h, l) = (1300.0f32, 1.8f32, 1.3f32, 4.5f32);
        Params {
            mass: m,
            inertia: Vec3::new(m / 12.0 * (h * h + l * l), m / 12.0 * (w * w + l * l), m / 12.0 * (w * w + h * h)),
            gravity: 9.81,
            spring_k: 32_000.0,
            damper_c: 2_500.0,
            travel: 0.3,
            friction: 1.0,
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct WheelDef {
    /// Hub position at design height, body space (relative to the centre of mass).
    pub hub: Vec3,
    pub radius: f32,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct WheelState {
    /// Suspension length from the attach point to the hub, 0..=travel.
    pub length: f32,
    /// Spring compression, metres (0 when airborne).
    pub compression: f32,
    pub in_contact: bool,
    pub force: f32,
}

#[derive(Debug, Clone)]
pub struct Sim {
    pub params: Params,
    pub wheels: Vec<WheelDef>,
    pub state: Vec<WheelState>,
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

    /// Height of the centre of mass above flat ground when settled with equal wheel loads,
    /// and the resulting model-origin offset: the model origin (ground contact plane) sits
    /// this far below the centre of mass. Used to place the visual model.
    pub fn rest_com_height(&self) -> f32 {
        let p = &self.params;
        let n = self.wheels.len() as f32;
        let compression = p.mass * p.gravity / (p.spring_k * n);
        let length = p.travel - compression;
        // Average attach height and wheel radius (all wheels assumed similar).
        let attach_y = self.wheels.iter().enumerate().map(|(i, _)| self.attach(i).y).sum::<f32>() / n;
        let radius = self.wheels.iter().map(|w| w.radius).sum::<f32>() / n;
        -attach_y + length + radius
    }

    /// Advance by `dt` seconds. `ground(origin, dir, max_dist)` must return the nearest surface hit.
    pub fn step(&mut self, dt: f32, ground: &dyn Fn([f32; 3], [f32; 3], f32) -> Option<GroundHit>) {
        let p = self.params.clone();
        let mut force = Vec3::new(0.0, -p.mass * p.gravity, 0.0);
        let mut torque = Vec3::ZERO;
        let down = self.rot * -Vec3::Y;
        for i in 0..self.wheels.len() {
            let r_body = self.attach(i);
            let r = self.rot * r_body;
            let origin = self.pos + r;
            let max = p.travel + self.wheels[i].radius;
            let prev_len = self.state[i].length;
            match ground(origin.to_array(), down.to_array(), max) {
                Some((dist, normal)) => {
                    let free = dist - self.wheels[i].radius;
                    let len = free.clamp(0.0, p.travel);
                    // Compression may exceed the travel: that is the bump stop.
                    let compression_raw = p.travel - free;
                    let compression = compression_raw.min(p.travel);
                    let bump = (compression_raw - p.travel).max(0.0);
                    let vel = self.lin_vel + self.ang_vel.cross(r);
                    // Rate at which the suspension is being compressed (attach point moving toward the ground).
                    let rate = vel.dot(down);
                    let damping = if bump > 0.0 { p.damper_c * 4.0 } else { p.damper_c };
                    let f = (p.spring_k * compression + BUMP_STOP_FACTOR * p.spring_k * bump + damping * rate).max(0.0);
                    let n = Vec3::from(normal);
                    let fv = n * f;
                    force += fv;
                    torque += r.cross(fv);
                    // Tyre friction at the contact patch: remove this wheel's share of the sliding
                    // velocity in one step, using the effective mass at the contact point (linear
                    // plus rotational inertia, so the correction cannot overshoot), limited by
                    // mu * normal force.
                    let rc = r + down * (len + self.wheels[i].radius);
                    // Predict the velocity after gravity so a parked car on a slope does not creep.
                    let vc = self.lin_vel + Vec3::new(0.0, -p.gravity, 0.0) * dt + self.ang_vel.cross(rc);
                    let vt = vc - n * vc.dot(n);
                    let ft = if vt.length() > 1e-6 {
                        let t = vt / vt.length();
                        let a_body = self.rot.inverse() * rc.cross(t);
                        let inv_eff = 1.0 / p.mass + (a_body * a_body / p.inertia).element_sum();
                        let wanted = -vt / (inv_eff * dt * self.wheels.len() as f32);
                        let limit = p.friction * f;
                        if wanted.length() > limit { wanted * (limit / wanted.length()) } else { wanted }
                    } else {
                        Vec3::ZERO
                    };
                    force += ft;
                    torque += rc.cross(ft);
                    self.state[i] = WheelState { length: len, compression, in_contact: true, force: f };
                }
                None => {
                    // Airborne: the wheel droops toward full extension.
                    let len = (prev_len + 1.0 * dt).min(p.travel);
                    self.state[i] = WheelState { length: len, compression: 0.0, in_contact: false, force: 0.0 };
                }
            }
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
            // plane at height y, normal up
            if d[1] >= -1e-6 {
                return None;
            }
            let t = (y - o[1]) / d[1];
            (t >= 0.0 && t <= max).then_some((t, [0.0, 1.0, 0.0]))
        }
    }

    fn car(start_y: f32) -> Sim {
        let wheels = [(-0.79, 1.3), (0.79, 1.3), (-0.78, -1.38), (0.78, -1.38)]
            .iter()
            .map(|&(x, z)| WheelDef { hub: Vec3::new(x, -0.434, z), radius: 0.325 })
            .collect();
        Sim::new(Params::placeholder(), wheels, Vec3::new(0.0, start_y, 0.0))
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
        // level: the up vector stays within ~1 degree of vertical (wheel layout is not perfectly symmetric)
        let up = s.rot * Vec3::Y;
        assert!(up.y > 0.9998, "up {up:?}");
        assert!(s.state.iter().all(|w| w.in_contact));
    }

    #[test]
    fn deterministic() {
        let run = || {
            let mut s = car(3.0);
            let g = flat(0.0);
            for _ in 0..300 {
                s.step(1.0 / 60.0, &g);
            }
            (s.pos.to_array(), s.rot.to_array(), s.lin_vel.to_array())
        };
        assert_eq!(run(), run());
    }

    #[test]
    fn tilted_ground_tilts_the_car() {
        // ground plane sloping up along +z: y = 0.1 * z
        let g = |o: [f32; 3], d: [f32; 3], max: f32| -> Option<GroundHit> {
            // solve o.y + t*d.y = 0.1*(o.z + t*d.z)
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
        // nose points up the slope (~5.7 degrees)
        assert!(fwd.y > 0.07 && fwd.y < 0.13, "forward {fwd:?}");
    }
}
