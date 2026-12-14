//! The pursuit-start camera: when a pursuit begins, a short slow-motion shot of the cop that spotted the player.
//!
//! From MW (NFSMWRELEASE.ELF, decompiled): `CameraAI::Director::PursuitStart` arms a 2.5 s pursuit-start window
//! (.rodata 0x803D227C) during which the director plays its cop-tracking action (`CDActionTrackCop` /
//! `TrackCopCameraMover`), and `EndPursuitStart` may only cut it short once at least 0.5 s has run (it ends the window
//! when under 2.0 s remain, 0x803D2284). The mover's own path and MW's moment time scale are in code Ghidra cannot
//! decompile (paired-single floating point), so the shot itself is DESIGN: a low camera ahead of and beside the cop's
//! nose that dollies in while the field of view narrows, with the game slowed and easing back to real time.
use bp_camera::{CameraPose, Frame};
use glam::{Mat3, Vec3};

/// MW `Director::PursuitStart`: the pursuit-start window, seconds of real time.
pub const DURATION: f32 = 2.5;
/// MW `Director::EndPursuitStart`: the shot cannot be cut short before this much of it has played.
pub const MIN_SHOWN: f32 = 0.5;
/// DESIGN: the game's speed during the shot, and the closing seconds over which it eases back to 1.
const SLOW_MOTION: f32 = 0.35;
const EASE_OUT: f32 = 0.7;
/// DESIGN: horizontal field of view at the start and end of the zoom (degrees).
const FOV_START: f32 = 55.0;
const FOV_END: f32 = 28.0;
/// DESIGN: the camera's place in the cop's frame at the start and end of the dolly (m ahead, to the side, up), and
/// the point on the cop it looks at.
const EYE_START: Vec3 = Vec3::new(4.0, 1.1, 12.0);
const EYE_END: Vec3 = Vec3::new(2.5, 0.9, 7.0);
const LOOK_AT: Vec3 = Vec3::new(0.0, 0.9, 1.2);

pub struct PursuitCam {
    pub unit: u32,
    elapsed: f32,
    /// +1: the camera stands on the cop's left, -1 on its right (the side towards the player).
    side: f32,
}

#[derive(Clone, Copy, Debug)]
pub struct PursuitCamOutput {
    pub pose: CameraPose,
    pub sim_time_scale: f32,
}

fn smooth(t: f32) -> f32 {
    let t = t.clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

impl PursuitCam {
    /// The shot of `unit`, framed from the side of the cop the player is on.
    pub fn new(unit: u32, cop_pos: Vec3, cop_forward: Vec3, player_pos: Vec3) -> Self {
        let left = Vec3::Y.cross(cop_forward).normalize_or(Vec3::X);
        let side = if (player_pos - cop_pos).dot(left) >= 0.0 {
            1.0
        } else {
            -1.0
        };
        Self {
            unit,
            elapsed: 0.0,
            side,
        }
    }

    pub fn elapsed(&self) -> f32 {
        self.elapsed
    }

    /// Whether the shot may be ended early now (MW `EndPursuitStart`).
    pub fn can_end(&self) -> bool {
        self.elapsed >= MIN_SHOWN
    }

    /// Advance by `dt` seconds of real time and frame the cop at `cop_pos` heading `cop_forward`. `ray(from, to)`
    /// returns the first world hit between two points. None: the shot is over.
    pub fn update(
        &mut self,
        dt: f32,
        cop_pos: Vec3,
        cop_forward: Vec3,
        ray: &dyn Fn(Vec3, Vec3) -> Option<Vec3>,
    ) -> Option<PursuitCamOutput> {
        self.elapsed += dt.max(0.0);
        if self.elapsed >= DURATION {
            return None;
        }
        let k = smooth(self.elapsed / DURATION);
        let forward = Vec3::new(cop_forward.x, 0.0, cop_forward.z).normalize_or(Vec3::Z);
        let left = Vec3::Y.cross(forward).normalize_or(Vec3::X);
        let local = EYE_START.lerp(EYE_END, k);
        let in_world = |v: Vec3| cop_pos + left * (v.x * self.side) + Vec3::Y * v.y + forward * v.z;
        let target = cop_pos + Vec3::Y * LOOK_AT.y + forward * LOOK_AT.z;
        let mut eye = in_world(local);
        // never inside a wall: stop the camera just short of whatever stands between it and the cop
        if let Some(hit) = ray(target, eye) {
            eye = hit + (target - hit).normalize_or_zero() * 0.4;
        }
        let z = (target - eye).normalize_or(forward);
        let x = Vec3::Y.cross(z).normalize_or(left);
        let y = z.cross(x);
        let fov_deg = FOV_START + (FOV_END - FOV_START) * k;
        let remaining = DURATION - self.elapsed;
        let sim_time_scale = if remaining < EASE_OUT {
            SLOW_MOTION + (1.0 - SLOW_MOTION) * smooth(1.0 - remaining / EASE_OUT)
        } else {
            SLOW_MOTION
        };
        Some(PursuitCamOutput {
            pose: CameraPose {
                frame: Frame {
                    r: Mat3::from_cols(x, y, z),
                    t: eye,
                },
                fov_deg,
            },
            sim_time_scale,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_shot_looks_at_the_cop_zooms_in_slows_the_game_and_ends_after_mw_s_window() {
        let none = |_: Vec3, _: Vec3| None;
        let mut cam = PursuitCam::new(3, Vec3::ZERO, Vec3::Z, Vec3::new(5.0, 0.0, -20.0));
        let first = cam.update(1.0 / 60.0, Vec3::ZERO, Vec3::Z, &none).unwrap();
        // ahead of the cop, looking back at it
        assert!(first.pose.frame.t.z > 5.0);
        assert!(
            first.pose.frame.z().z < -0.5,
            "camera should face the cop: {:?}",
            first.pose.frame.z()
        );
        assert!((first.sim_time_scale - SLOW_MOTION).abs() < 1e-6);
        assert!(!cam.can_end());
        let mut last = first;
        let mut frames = 1;
        while let Some(o) = cam.update(1.0 / 60.0, Vec3::ZERO, Vec3::Z, &none) {
            last = o;
            frames += 1;
        }
        assert!(last.pose.fov_deg < first.pose.fov_deg - 20.0, "zoom in");
        assert!(
            last.sim_time_scale > 0.9,
            "eased back to real time: {}",
            last.sim_time_scale
        );
        assert!(
            (frames as f32 / 60.0 - DURATION).abs() < 0.05,
            "{frames} frames"
        );
    }

    #[test]
    fn a_wall_between_camera_and_cop_pulls_the_camera_in() {
        let wall = |from: Vec3, to: Vec3| Some(from.lerp(to, 0.5));
        let mut cam = PursuitCam::new(3, Vec3::ZERO, Vec3::Z, Vec3::new(5.0, 0.0, 0.0));
        let o = cam.update(0.1, Vec3::ZERO, Vec3::Z, &wall).unwrap();
        let free = PursuitCam::new(3, Vec3::ZERO, Vec3::Z, Vec3::new(5.0, 0.0, 0.0))
            .update(0.1, Vec3::ZERO, Vec3::Z, &|_, _| None)
            .unwrap();
        assert!(o.pose.frame.t.length() < free.pose.frame.t.length());
    }
}
