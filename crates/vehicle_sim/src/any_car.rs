//! One interface over the two car simulations: the faithful `Car` and the older placeholder `Sim`.
//! The viewer and the tools drive cars through this so the two can be compared side by side.

use crate::car::Car;
use crate::crash::Impact;
use crate::spikes::TyreDamage;
use crate::{GroundHit, Inputs, Sim};
use glam::{Quat, Vec3};

#[derive(Debug, Clone)]
pub enum AnyCar {
    Legacy(Box<Sim>),
    Faithful(Box<Car>),
}

/// Driver input, all normalised; `steer` is -1 (left) .. +1 (right).
#[derive(Debug, Clone, Copy, Default)]
pub struct DriverInput {
    pub throttle: f32,
    pub brake: f32,
    pub steer: f32,
    pub handbrake: bool,
    pub boost: bool,
}

impl AnyCar {
    pub fn is_faithful(&self) -> bool {
        matches!(self, AnyCar::Faithful(_))
    }

    pub fn faithful(&self) -> Option<&Car> {
        match self {
            AnyCar::Faithful(c) => Some(c),
            AnyCar::Legacy(_) => None,
        }
    }

    pub fn faithful_mut(&mut self) -> Option<&mut Car> {
        match self {
            AnyCar::Faithful(c) => Some(c),
            AnyCar::Legacy(_) => None,
        }
    }

    pub fn step(&mut self, dt: f32, ground: &dyn Fn([f32; 3], [f32; 3], f32) -> Option<GroundHit>) {
        match self {
            AnyCar::Legacy(s) => s.step(dt, ground),
            AnyCar::Faithful(c) => c.step(dt, ground),
        }
    }

    pub fn set_input(&mut self, i: DriverInput) {
        match self {
            AnyCar::Legacy(s) => {
                s.inputs = Inputs { throttle: i.throttle, brake: i.brake, steer: i.steer, handbrake: i.handbrake };
                s.boost_button = i.boost;
            }
            AnyCar::Faithful(c) => {
                c.controls = crate::car::Controls { gas: i.throttle, brake: i.brake, steering: i.steer, handbrake: i.handbrake, boost: i.boost };
            }
        }
    }

    /// Set only the boost control (the boost bar decides when the car may boost).
    pub fn set_boost(&mut self, on: bool) {
        match self {
            AnyCar::Legacy(s) => s.boost_button = on,
            AnyCar::Faithful(c) => c.controls.boost = on,
        }
    }

    /// Raw service-brake demand for the presentation's brake lamps (handbrake is separate).
    pub fn brake_input(&self) -> f32 {
        match self {
            AnyCar::Legacy(s) => s.inputs.brake,
            AnyCar::Faithful(c) => c.controls.brake,
        }
    }

    pub fn boost_pressed(&self) -> bool {
        match self {
            AnyCar::Legacy(s) => s.boost_button,
            AnyCar::Faithful(c) => c.controls.boost,
        }
    }

    pub fn pos(&self) -> Vec3 {
        match self {
            AnyCar::Legacy(s) => s.pos,
            AnyCar::Faithful(c) => c.body.pos,
        }
    }

    pub fn rot(&self) -> Quat {
        match self {
            AnyCar::Legacy(s) => s.rot,
            AnyCar::Faithful(c) => Quat::from_mat3(&c.body.rot).normalize(),
        }
    }

    pub fn set_pose(&mut self, pos: Vec3, rot: Quat) {
        match self {
            AnyCar::Legacy(s) => {
                s.pos = pos;
                s.rot = rot;
            }
            AnyCar::Faithful(c) => {
                c.body.pos = pos;
                c.body.rot = glam::Mat3::from_quat(rot);
                c.body.update_world_inertia();
            }
        }
    }

    pub fn lin_vel(&self) -> Vec3 {
        match self {
            AnyCar::Legacy(s) => s.lin_vel,
            AnyCar::Faithful(c) => c.body.lin,
        }
    }

    pub fn ang_vel(&self) -> Vec3 {
        match self {
            AnyCar::Legacy(s) => s.ang_vel,
            AnyCar::Faithful(c) => c.body.ang,
        }
    }

    pub fn steps(&self) -> u64 {
        match self {
            AnyCar::Legacy(s) => s.steps,
            AnyCar::Faithful(c) => c.steps,
        }
    }

    pub fn forward_speed(&self) -> f32 {
        match self {
            AnyCar::Legacy(s) => s.forward_speed(),
            AnyCar::Faithful(c) => c.forward_speed(),
        }
    }

    /// Current gear (0 = reverse).
    pub fn gear(&self) -> usize {
        match self {
            AnyCar::Legacy(s) => s.gear,
            AnyCar::Faithful(c) => c.engine.gear,
        }
    }

    pub fn rpm(&self) -> f32 {
        match self {
            AnyCar::Legacy(s) => s.rpm,
            AnyCar::Faithful(c) => c.engine.rpm,
        }
    }

    pub fn steer_angle(&self) -> f32 {
        match self {
            AnyCar::Legacy(s) => s.steer_angle,
            AnyCar::Faithful(c) => c.steer_angle,
        }
    }

    /// Height of the centre of mass above the ground plane at rest.
    pub fn rest_com_height(&self) -> f32 {
        match self {
            AnyCar::Legacy(s) => s.rest_com_height(),
            AnyCar::Faithful(c) => c.rest_height(),
        }
    }

    /// Wheel hub position now, relative to the centre of mass.
    pub fn hub_now(&self, i: usize) -> Vec3 {
        match self {
            AnyCar::Legacy(s) => s.hub_now(i),
            AnyCar::Faithful(c) => c.susp.wheels[i].pos,
        }
    }

    /// Wheel visual rotation (rad), when the simulation tracks it.
    pub fn wheel_rotation(&self, i: usize) -> f32 {
        match self {
            AnyCar::Legacy(_) => 0.0,
            AnyCar::Faithful(c) => c.wheels[i].rotation,
        }
    }

    /// Suspension compression of wheel `i` for the trace (metres, 0 when airborne).
    pub fn wheel_compression(&self, i: usize) -> f32 {
        match self {
            AnyCar::Legacy(s) => s.state[i].compression,
            AnyCar::Faithful(c) => {
                let w = &c.susp.wheels[i];
                if w.contact.on_ground {
                    w.pos.y - w.streamed.y
                } else {
                    0.0
                }
            }
        }
    }

    /// Drift direction label and drift scale while drifting.
    pub fn drift_info(&self) -> Option<(String, f32)> {
        let st = match self {
            AnyCar::Legacy(s) => s.drift_model.as_ref().map(|d| &d.state),
            AnyCar::Faithful(c) => c.drift.as_ref().map(|(_, s)| s),
        }?;
        st.is_drifting().then(|| (format!("{:?}", st.dir), st.drift_scale))
    }

    /// Mass and world inverse inertia, for the faithful body only.
    pub fn mass_and_inverse_inertia(&self) -> Option<(f32, glam::Mat3)> {
        match self {
            AnyCar::Legacy(_) => None,
            AnyCar::Faithful(c) => Some((c.body.mass, c.body.world_inverse_inertia())),
        }
    }

    /// Closing speed (m/s) from which an impact counts as a crash, when known.
    pub fn crash_speed_mps(&self) -> Option<f32> {
        match self {
            AnyCar::Legacy(s) => s.crash_model.as_ref().and_then(|m| m.params.crash_speed_mps),
            AnyCar::Faithful(c) => c.crash_model.as_ref().and_then(|m| m.params.crash_speed_mps),
        }
    }

    /// Spin speed of a wheel (rad/s, positive rolls forward); 0 for the legacy model.
    pub fn wheel_omega(&self, i: usize) -> f32 {
        match self {
            AnyCar::Legacy(_) => 0.0,
            AnyCar::Faithful(c) => c.wheels[i].omega,
        }
    }

    /// The wheel has left the car: it no longer carries load or drives.
    /// `Wheel::Twist` (Wheel.h:174): the crash is twisting wheel `i` off; its spin is zeroed and held at zero.
    pub fn twist_wheel(&mut self, i: usize) {
        if let AnyCar::Faithful(c) = self {
            if !c.susp.wheels[i].detached {
                c.wheels[i].twisted = true;
                c.wheels[i].omega = 0.0;
            }
        }
    }

    pub fn detach_wheel(&mut self, i: usize) {
        if let AnyCar::Faithful(c) = self {
            c.susp.wheels[i].detached = true;
        }
    }

    /// Puncture tyre `i` (spike strip); faithful car only. False when already damaged or on the legacy model.
    pub fn puncture_wheel(&mut self, i: usize) -> bool {
        match self {
            AnyCar::Faithful(c) => c.puncture_wheel(i),
            AnyCar::Legacy(_) => false,
        }
    }

    /// The damage state of tyre `i`; intact for the legacy model.
    pub fn tyre_damage(&self, i: usize) -> TyreDamage {
        match self {
            AnyCar::Faithful(c) => c.tyre_damage(i),
            AnyCar::Legacy(_) => TyreDamage::Intact,
        }
    }

    /// How many tyres are damaged; 0 for the legacy model.
    pub fn punctured_count(&self) -> usize {
        match self {
            AnyCar::Faithful(c) => c.punctured_count(),
            AnyCar::Legacy(_) => 0,
        }
    }

    /// Restore all tyres; faithful car only.
    pub fn repair_tyres(&mut self) {
        if let AnyCar::Faithful(c) = self {
            c.repair_tyres();
        }
    }

    /// Where wheel `i` meets the road and how hard it is skidding: (contact point, normal, skid factor, wheel attached).
    /// None when the wheel is off the ground; faithful car only.
    pub fn wheel_contact(&self, i: usize) -> Option<(Vec3, Vec3, f32, bool)> {
        let AnyCar::Faithful(c) = self else { return None };
        let w = &c.susp.wheels[i];
        w.contact.on_ground.then(|| (w.contact.position, w.contact.normal, c.wheels[i].skid, !w.detached))
    }

    /// Seconds without traction (the vehicle's own air-time statistic); 0 for the legacy model.
    pub fn time_in_air(&self) -> f32 {
        match self {
            AnyCar::Legacy(_) => 0.0,
            AnyCar::Faithful(c) => c.land.time_without_traction,
        }
    }

    /// True when no wheel touches the road.
    pub fn airborne(&self) -> bool {
        match self {
            AnyCar::Legacy(s) => s.state.iter().all(|w| w.compression <= 0.0),
            AnyCar::Faithful(c) => c.susp.wheels.iter().all(|w| !w.contact.on_ground),
        }
    }

    /// Seconds the boost has been held down (0 when not boosting).
    pub fn time_boosting(&self) -> f32 {
        match self {
            AnyCar::Legacy(s) => s.boost_model.as_ref().map_or(0.0, |b| b.state.time_boosting),
            AnyCar::Faithful(c) => c.boost.as_ref().map_or(0.0, |(_, s)| s.time_boosting),
        }
    }

    pub fn max_boost_speed_mph(&self) -> f32 {
        match self {
            AnyCar::Legacy(s) => s.boost_model.as_ref().map_or(180.0, |b| b.params.max_speed_mph),
            AnyCar::Faithful(c) => c.boost.as_ref().map_or(180.0, |(p, _)| p.max_speed_mph),
        }
    }

    /// (impacts or crashes so far, crashed now). The faithful car without the old body box
    /// reports its own crash state.
    pub fn crash_counts(&self) -> (u32, bool) {
        match self {
            AnyCar::Legacy(s) => s.crash_model.as_ref().map_or((0, false), |m| (m.impact_count, m.crashed)),
            AnyCar::Faithful(c) => c.crash_model.as_ref().map_or((c.crash.count, c.crash.crashing), |m| (m.impact_count, m.crashed)),
        }
    }

    pub fn last_impact(&self) -> Option<Impact> {
        match self {
            AnyCar::Legacy(s) => s.crash_model.as_ref().and_then(|m| m.last_impact),
            AnyCar::Faithful(c) => c.crash_model.as_ref().and_then(|m| m.last_impact),
        }
    }

    /// Re-arm crash detection after a crash has been handled.
    pub fn clear_crashed(&mut self) {
        let cm = match self {
            AnyCar::Legacy(s) => s.crash_model.as_mut(),
            AnyCar::Faithful(c) => c.crash_model.as_mut(),
        };
        if let Some(m) = cm {
            m.crashed = false;
        }
    }
}
