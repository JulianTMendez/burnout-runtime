//! The loose-attachment rig: port of `BrnDirector::Camera::BehaviourLooseAttachment`
//! (`Camera/Behaviours/BrnBehaviourLooseAttachment.cpp`, `...Parameters.cpp`).
//!
//! The camera hangs off one car (the attachment) at `distance` along the horizontal line from the other
//! car (the target) through the attachment, looks at the attachment, and trails it through a position lag.
//! A registered impact shakes it (`ImpactEffect`: the shake runs at `frequency scale * dt` with
//! `magnitude * impact factor`, the factor decaying by `decay` every frame). With `look_from_target` the
//! rig stands on the target's side instead, looking at the attachment *from* the target: the takedown
//! "zoom" beats use that. Differences: the camera's collision policy (world-only test with the frustum
//! resolver) is not applied.

use crate::crash::create_look_at;
use crate::gyro::{LagParams, PositionLag};
use crate::{mult, rot_x, rot_z, Frame, Rng, Shake, ShakeParams, DEG_TO_RAD};
use glam::Vec3;

/// `Utils::CameraImpactEffect::Parameters`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImpactParams {
    pub shake: ShakeParams,
    pub decay: f32,
    pub magnitude: f32,
    pub frequency_scale: f32,
}

impl ImpactParams {
    /// `Parameters::Construct`.
    pub fn construct() -> Self {
        Self { shake: ShakeParams { xy_shake_deg: 0.06, z_shake_deg: 0.0, xy_wobble_deg: 1.15, wobble_centering: 0.11 }, decay: 0.05, magnitude: 15.0, frequency_scale: 5.0 }
    }
}

/// `BehaviourLooseAttachment::Parameters`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LooseParams {
    pub lag: LagParams,
    pub shake: ShakeParams,
    pub impact: ImpactParams,
    pub pitch: f32,
    pub height: f32,
    pub distance: f32,
    pub fov: f32,
    pub dutch: f32,
    pub detach_lerp: f32,
    pub look_from_target: bool,
}

impl LooseParams {
    /// `Parameters::Construct` (the class defaults: pitch 5, distance 4, fov 90, detach lerp 0.1).
    pub fn construct() -> Self {
        Self {
            lag: LagParams::default(),
            shake: ShakeParams { xy_shake_deg: 0.06, z_shake_deg: 0.0, xy_wobble_deg: 1.15, wobble_centering: 0.11 },
            impact: ImpactParams::construct(),
            pitch: 5.0,
            height: 0.0,
            distance: 4.0,
            fov: 90.0,
            dutch: 0.0,
            detach_lerp: 0.1,
            look_from_target: false,
        }
    }

    /// `ShutdownTakedownPlayer::mLooseAttachmentParameters`: the lookback rig.
    pub fn shutdown_lookback() -> Self {
        Self { height: 0.95, fov: 100.0, distance: 1.5, ..Self::construct() }
    }

    /// `mLooseAttachmentTakedown1..3` (beat 0, 1 or 2): the three zoom beats.
    pub fn takedown_beat(beat: usize) -> Self {
        let mut p = Self::construct();
        p.impact.shake.xy_shake_deg = 0.1;
        p.impact.shake.xy_wobble_deg = 0.0;
        p.impact.decay = 0.15;
        p.impact.magnitude = 45.0;
        p.impact.frequency_scale = 2.5;
        p.height = 0.25;
        p.distance = if beat == 0 { 6.0 } else { 5.0 };
        p.fov = [90.0, 60.0, 40.0][beat.min(2)];
        p.dutch = 10.0 * (beat as f32 + 1.0);
        p.look_from_target = true;
        p
    }
}

pub struct LooseAttachment {
    p: LooseParams,
    offset: Vec3,
    prepared: bool,
    lag: PositionLag,
    shake: Shake,
    impact_shake: Shake,
    impact: f32,
    rng: Rng,
    camera: Frame,
}

impl LooseAttachment {
    pub fn new(p: LooseParams, seed: u64) -> Self {
        Self { p, offset: Vec3::ZERO, prepared: false, lag: PositionLag::new(), shake: Shake::default(), impact_shake: Shake::default(), impact: 0.0, rng: Rng::new(seed), camera: Frame::IDENTITY }
    }

    /// `RegisterImpact`: add to the pending impact factor.
    pub fn register_impact(&mut self, amount: f32) {
        self.impact += amount;
    }

    pub fn pose(&self) -> crate::CameraPose {
        crate::CameraPose { frame: self.camera, fov_deg: self.p.fov }
    }

    /// `Update`: `attachment` is the car the rig hangs off, `target` the position of the other car (None: the rig
    /// stands `distance` ahead along the attachment's own z axis).
    pub fn update(&mut self, dt: f32, attachment: &Frame, target: Option<Vec3>) {
        if !self.prepared {
            self.offset = match target {
                Some(t) => {
                    let mut v = attachment.t - t;
                    if self.p.look_from_target {
                        v = -v;
                    }
                    v.y = 0.0;
                    let dir = if v.length_squared() > 1.2e-7 * 1.2e-7 { v.normalize() } else { Vec3::Z };
                    dir * self.p.distance
                }
                None => attachment.z() * self.p.distance,
            };
            self.prepared = true;
        }
        let mut transform = *attachment;
        self.lag.update(&self.p.lag, dt, &mut transform);
        let position = attachment.t;
        let mut cam = create_look_at(position + self.offset, position);
        cam.t.y += self.p.height;
        cam = mult(&rot_z(self.p.dutch * DEG_TO_RAD), &cam);
        cam = mult(&rot_x(self.p.pitch * DEG_TO_RAD), &cam);
        self.shake.update(&mut cam, &self.p.shake, &mut self.rng, dt, 1.0);
        let imp = self.p.impact;
        self.impact_shake.update(&mut cam, &imp.shake, &mut self.rng, imp.frequency_scale * dt, imp.magnitude * self.impact);
        self.impact *= 1.0 - imp.decay;
        self.camera = cam;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn car(z: f32) -> Frame {
        Frame::new(Vec3::X, Vec3::Y, Vec3::Z, Vec3::new(0.0, 0.5, z))
    }

    #[test]
    fn the_rig_stands_on_the_far_side_of_the_attachment_and_looks_at_it() {
        let mut rig = LooseAttachment::new(LooseParams::construct(), 1);
        // attachment at z = 10, target at z = 0: the rig stands 4 m beyond the attachment, away from the target
        rig.update(1.0 / 60.0, &car(10.0), Some(Vec3::ZERO));
        let p = rig.pose();
        assert!(p.frame.t.z > 12.0 && p.fov_deg == 90.0, "{:?}", p.frame.t);
        assert!(p.frame.z().z < -0.5);
    }

    #[test]
    fn look_from_target_puts_the_rig_on_the_targets_side() {
        let mut rig = LooseAttachment::new(LooseParams::takedown_beat(0), 1);
        rig.update(1.0 / 60.0, &car(10.0), Some(Vec3::ZERO));
        assert!(rig.pose().frame.t.z < 10.0);
    }

    #[test]
    fn an_impact_shakes_and_decays() {
        let mut rig = LooseAttachment::new(LooseParams::takedown_beat(1), 7);
        rig.register_impact(1.0);
        rig.update(1.0 / 60.0, &car(10.0), Some(Vec3::ZERO));
        assert!(rig.impact < 1.0 && rig.impact > 0.5);
    }
}
