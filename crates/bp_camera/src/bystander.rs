//! The bystander camera: port of `BrnDirector::Camera::BehaviourBystanderCam`
//! (`Camera/Behaviours/BehaviourBystanderCam.cpp`) and the parameter blocks
//! `mBystanderFarParameters` / `mBystanderCloseParameters` of `BehaviourParameterBank::Construct`.
//!
//! A camera stands beside the road where a bystander would, picks its position once (the original's
//! position finder searches the roadside near the car's predicted position, `velocity * 0.75`, within 40 m
//! and fails otherwise), then turns to the crashing car with the looker and zooms so the car keeps its
//! desired perceived distance (8 m far, 4 m close). It fails once it is more than 60 m from the car.
//! Used by the crash state as a 0.1-weight moment (`MomentBystanderSeesAction`, with
//! `BYSTANDER_FAR_CRASH_ONLY`), and for the takedown victim.
//!
//! Differences: the roadside is found with line tests on the world instead of the AI road network (a spot
//! 6-18 m to either side of the predicted path with ground below and a clear view of the car), and the
//! looker's zoom is a direct perceived-distance fit clamped to 10..80 degrees (LIKELY).

use crate::gyro::{Looker, LookerParams};
use crate::{CameraPose, Frame, Rng, Shake, ShakeParams, DEG_TO_RAD};
use glam::Vec3;

pub const VELOCITY_INFLUENCE: f32 = 0.75;
pub const MAX_INITIAL_DISTANCE: f32 = 40.0;
pub const DISTANCE_FOR_FAIL: f32 = 60.0;
const MIN_FOV: f32 = 10.0;
const MAX_FOV: f32 = 80.0;
/// The height the camera is lifted above its roadside spot (`mfHeight`).
const HEIGHT: f32 = 1.0;
const BASE_FOV: f32 = 60.0;
/// The subject's size used for the perceived-distance fit (a car is about 4.5 m long).
const SUBJECT_SIZE: f32 = 4.5;

#[derive(Debug, Clone, Copy)]
pub struct BystanderParams {
    pub desired_perceived_distance: f32,
    pub shake: ShakeParams,
    pub looker: LookerParams,
}

impl BystanderParams {
    /// `mBystanderFarParameters`.
    pub fn far() -> Self {
        Self {
            desired_perceived_distance: 8.0,
            shake: ShakeParams { xy_shake_deg: 0.0, z_shake_deg: 0.0, xy_wobble_deg: 1.0, wobble_centering: 0.25 },
            looker: LookerParams::default(),
        }
    }

    /// `mBystanderCloseParameters`: the far block with a closer perceived distance.
    pub fn close() -> Self {
        Self { desired_perceived_distance: 4.0, ..Self::far() }
    }
}

pub struct BystanderInput<'a> {
    pub dt: f32,
    /// The subject car and its velocity.
    pub car: Frame,
    pub velocity: Vec3,
    /// Nearest hit between two world points: (point, normal).
    pub ray: &'a dyn Fn(Vec3, Vec3) -> Option<(Vec3, Vec3)>,
}

pub struct BystanderCam {
    p: BystanderParams,
    position: Option<Vec3>,
    camera: Frame,
    fov: f32,
    looker: Looker,
    shake: Shake,
    rng: Rng,
    failed: bool,
}

/// Candidate roadside spots around the predicted position, nearest first: the side offsets alternate left and right.
fn candidates(centre: Vec3, velocity: Vec3) -> Vec<Vec3> {
    let flat = Vec3::new(velocity.x, 0.0, velocity.z);
    let along = if flat.length_squared() > 1e-4 { flat.normalize() } else { Vec3::Z };
    let side = Vec3::Y.cross(along);
    let mut out = Vec::new();
    for dist in [8.0f32, 12.0, 16.0, 22.0] {
        for sign in [1.0f32, -1.0] {
            for back in [0.0f32, 6.0, -6.0] {
                out.push(centre + side * (dist * sign) + along * back);
            }
        }
    }
    out
}

impl BystanderCam {
    pub fn new(p: BystanderParams, seed: u64) -> Self {
        Self { p, position: None, camera: Frame::IDENTITY, fov: BASE_FOV, looker: Looker::new(), shake: Shake::default(), rng: Rng::new(seed), failed: false }
    }

    pub fn has_failed(&self) -> bool {
        self.failed
    }

    pub fn pose(&self) -> CameraPose {
        CameraPose { frame: self.camera, fov_deg: self.fov }
    }

    /// `PositionFinder`: ground below the spot, a clear line to the car, within `MAX_INITIAL_DISTANCE`.
    fn find_position(&self, inp: &BystanderInput) -> Option<Vec3> {
        let centre = inp.car.t + inp.velocity * VELOCITY_INFLUENCE;
        let subject = inp.car.t + inp.car.y() * 0.6;
        for spot in candidates(centre, inp.velocity) {
            if (spot - inp.car.t).length() > MAX_INITIAL_DISTANCE {
                continue;
            }
            let Some((ground, _)) = (inp.ray)(spot + Vec3::Y * 4.0, spot - Vec3::Y * 8.0) else { continue };
            let eye = ground + Vec3::Y * HEIGHT;
            if (inp.ray)(eye, subject).is_none() {
                return Some(eye);
            }
        }
        None
    }

    pub fn update(&mut self, inp: &BystanderInput) {
        if self.failed {
            return;
        }
        if self.position.is_none() {
            match self.find_position(inp) {
                Some(p) => {
                    self.position = Some(p);
                    self.camera = Frame { r: crate::crash::create_look_at(p, inp.car.t).r, t: p };
                }
                None => {
                    self.failed = true;
                    return;
                }
            }
        }
        let Some(eye) = self.position else { return };
        let target = inp.car.t + inp.car.y() * 0.6;
        self.camera.t = eye;
        self.looker.track(&self.p.looker, inp.dt, &mut self.camera, self.fov, target);
        self.camera.t = eye;
        // zoom: the car should look as big as it would at the desired perceived distance
        let distance = (target - eye).length().max(0.1);
        let wanted = 2.0 * ((SUBJECT_SIZE * 0.5 / self.p.desired_perceived_distance) * (distance / SUBJECT_SIZE) * (BASE_FOV * 0.5 * DEG_TO_RAD).tan() * 2.0).atan() / DEG_TO_RAD;
        self.fov += (wanted.clamp(MIN_FOV, MAX_FOV) - self.fov) * (1.0 - (-6.0 * inp.dt).exp());
        let mut shaken = self.camera;
        self.shake.update(&mut shaken, &self.p.shake, &mut self.rng, inp.dt, 1.0);
        self.camera = shaken;
        self.camera.t = eye;
        if (target - eye).length() > DISTANCE_FOR_FAIL {
            self.failed = true;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn flat_ground(from: Vec3, to: Vec3) -> Option<(Vec3, Vec3)> {
        (from.y > 0.0 && to.y <= 0.0).then(|| (Vec3::new(from.x, 0.0, from.z), Vec3::Y))
    }

    fn input(car_z: f32, ray: &dyn Fn(Vec3, Vec3) -> Option<(Vec3, Vec3)>) -> BystanderInput<'_> {
        BystanderInput { dt: 1.0 / 60.0, car: Frame::new(Vec3::X, Vec3::Y, Vec3::Z, Vec3::new(0.0, 0.5, car_z)), velocity: Vec3::new(0.0, 0.0, 20.0), ray }
    }

    #[test]
    fn stands_beside_the_path_and_faces_the_car() {
        let ray = |a: Vec3, b: Vec3| flat_ground(a, b);
        let mut cam = BystanderCam::new(BystanderParams::far(), 3);
        for i in 0..30 {
            cam.update(&input(i as f32 * 0.3, &ray));
        }
        assert!(!cam.has_failed());
        let pose = cam.pose();
        assert!((pose.frame.t.x.abs() - 8.0).abs() < 0.5, "{:?}", pose.frame.t);
        let to_car = (Vec3::new(0.0, 0.5, 8.7) - pose.frame.t).normalize();
        // the looker only turns once the car leaves its tolerance cone, so the aim is loose
        assert!(pose.frame.z().dot(to_car) > 0.6, "{}", pose.frame.z().dot(to_car));
        assert!(pose.fov_deg >= MIN_FOV && pose.fov_deg <= MAX_FOV);
    }

    #[test]
    fn fails_without_a_view_of_the_car() {
        // everything is walled in: every line to the car is blocked
        let ray = |a: Vec3, b: Vec3| if (b - a).length() < 40.0 && b.y > 0.0 && a.y < 3.0 { Some((a, Vec3::Y)) } else { flat_ground(a, b) };
        let mut cam = BystanderCam::new(BystanderParams::far(), 3);
        cam.update(&input(0.0, &ray));
        assert!(cam.has_failed());
    }
}
