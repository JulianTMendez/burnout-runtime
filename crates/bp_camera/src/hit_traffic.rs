//! The hit-traffic moment: port of `BrnDirector::MomentHitTraffic`
//! (`Director/MomentController/Moments/BrnMomentHitTraffic.cpp`).
//!
//! While the player is hitting traffic (and is not crashing) a high gyro rig (`mGyroCamHelicamParams`:
//! 20 m away, not stuck to the ground) films the car instead of the chase camera. It lets go
//! `KF_HIT_TRAFFIC_MAX_RUNNING_TIME` (1 s) after the contact ends, or when the rig fails. The moment
//! selector's own blend between cameras is not ported: LIKELY that the original eases in and out, here a
//! short blend (`BLEND_IN` / `BLEND_OUT`) hides the cut.

use crate::crash::blend_poses;
use crate::gyro::{GyroCam, GyroInput, GyroParams};
use crate::{sine_lerp, CameraPose, Frame};
use glam::Vec3;

/// `KF_HIT_TRAFFIC_MAX_RUNNING_TIME`.
pub const MAX_RUNNING_TIME: f32 = 1.0;
const BLEND_IN: f32 = 0.25;
const BLEND_OUT: f32 = 0.5;

pub struct HitTrafficInput<'a> {
    pub dt: f32,
    pub car: Frame,
    pub velocity: Vec3,
    /// The player is touching a traffic car right now.
    pub hitting: bool,
    /// The player's crash replay has the picture: the moment gives way.
    pub crashing: bool,
    pub gameplay: CameraPose,
    pub ray: &'a dyn Fn(Vec3, Vec3) -> Option<(Vec3, Vec3)>,
}

enum State {
    Searching,
    Valid { gyro: GyroCam, running: f32, age: f32 },
    /// Easing back to the chase camera from the last pose.
    Releasing { from: CameraPose, t: f32 },
}

pub struct HitTrafficCam {
    state: State,
    seed: u64,
    pub enabled: bool,
}

impl Default for HitTrafficCam {
    fn default() -> Self {
        Self::new()
    }
}

impl HitTrafficCam {
    pub fn new() -> Self {
        HitTrafficCam { state: State::Searching, seed: 0x417_7AF1C, enabled: true }
    }

    pub fn is_active(&self) -> bool {
        !matches!(self.state, State::Searching)
    }

    pub fn update(&mut self, inp: &HitTrafficInput) -> Option<CameraPose> {
        if !self.enabled || inp.crashing {
            self.state = State::Searching;
            return None;
        }
        match &mut self.state {
            State::Searching => {
                if inp.hitting {
                    self.seed = self.seed.wrapping_add(1);
                    self.state = State::Valid { gyro: GyroCam::new(GyroParams::helicam(), self.seed), running: 0.0, age: 0.0 };
                    return self.update(inp);
                }
                None
            }
            State::Valid { gyro, running, age } => {
                gyro.update(&GyroInput { dt: inp.dt, dt_world: inp.dt, car: inp.car, velocity: inp.velocity, ray: inp.ray });
                *age += inp.dt;
                if !inp.hitting {
                    *running += inp.dt;
                }
                let pose = gyro.pose();
                let blended = blend_poses(&inp.gameplay, &pose, sine_lerp(0.0, 1.0, (*age / BLEND_IN).min(1.0)));
                if *running > MAX_RUNNING_TIME || gyro.has_failed() {
                    self.state = State::Releasing { from: blended, t: 0.0 };
                }
                Some(blended)
            }
            State::Releasing { from, t } => {
                *t += inp.dt;
                if *t >= BLEND_OUT {
                    self.state = State::Searching;
                    return None;
                }
                Some(blend_poses(from, &inp.gameplay, sine_lerp(0.0, 1.0, *t / BLEND_OUT)))
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn input<'a>(hitting: bool, ray: &'a dyn Fn(Vec3, Vec3) -> Option<(Vec3, Vec3)>) -> HitTrafficInput<'a> {
        let car = Frame::new(Vec3::X, Vec3::Y, Vec3::Z, Vec3::new(0.0, 0.5, 0.0));
        HitTrafficInput {
            dt: 1.0 / 60.0,
            car,
            velocity: Vec3::new(0.0, 0.0, 20.0),
            hitting,
            crashing: false,
            gameplay: CameraPose { frame: Frame::new(Vec3::X, Vec3::Y, Vec3::Z, Vec3::new(0.0, 2.0, -6.0)), fov_deg: 70.0 },
            ray,
        }
    }

    #[test]
    fn films_while_hitting_and_lets_go_a_second_after() {
        let ray = |_: Vec3, _: Vec3| -> Option<(Vec3, Vec3)> { None };
        let mut cam = HitTrafficCam::new();
        assert!(cam.update(&input(false, &ray)).is_none());
        assert!(cam.update(&input(true, &ray)).is_some() && cam.is_active());
        // a gyro rig with no ground below it fails only when stuck to the ground; the helicam is not
        for _ in 0..30 {
            assert!(cam.update(&input(false, &ray)).is_some());
        }
        for _ in 0..70 {
            cam.update(&input(false, &ray));
        }
        assert!(!cam.is_active());
    }

    #[test]
    fn gives_way_to_the_crash_replay() {
        let ray = |_: Vec3, _: Vec3| -> Option<(Vec3, Vec3)> { None };
        let mut cam = HitTrafficCam::new();
        cam.update(&input(true, &ray));
        let mut crashing = input(true, &ray);
        crashing.crashing = true;
        assert!(cam.update(&crashing).is_none() && !cam.is_active());
    }
}
