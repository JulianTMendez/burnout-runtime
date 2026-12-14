//! Plays one authored ICE take as a camera: the part of the original's `BehaviourIceAnim` shared by
//! the crash replay, the takedown cam and the race intro. The take is sampled at `timer / length`,
//! placed in the spaces it is authored in, followed with the take's camera lag, shaken, and blended
//! towards the gameplay camera along the take's blend curve. Confidence: STRONG for the evaluation
//! (same code path as `crash::CrashDirector`), LIKELY for pause / loop handling.

use crate::crash::{blend_curve, blend_poses, pose_from_sample, ShakePlayer, Spaces};
use crate::fx::CameraFx;
use crate::{orthonormalize, slerp_frame, CameraPose, Frame};
use bp_ice::{el, CameraData};
use std::sync::Arc;

const MIN_SIM_TIME_SCALE: f32 = 0.005;

#[derive(Debug, Clone, Copy)]
pub struct ShotOutput {
    pub pose: CameraPose,
    /// Simulation speed the take asks for (1 = real time).
    pub sim_time_scale: f32,
    pub fx: CameraFx,
    /// The take reached its end (never set while looping).
    pub finished: bool,
}

pub struct ShotPlayer {
    data: Arc<CameraData>,
    guid: i32,
    timer: f32,
    length: f32,
    paused: bool,
    looping: bool,
    frames: u32,
    prev_actual: Frame,
    shake: ShakePlayer,
}

impl ShotPlayer {
    /// A player for the take with `guid`, or None when the table has no such take.
    pub fn new(data: Arc<CameraData>, guid: i32) -> Option<Self> {
        let length = data.takes.get(guid)?.length.max(0.01);
        Some(ShotPlayer { data, guid, timer: 0.0, length, paused: false, looping: false, frames: 0, prev_actual: Frame::IDENTITY, shake: ShakePlayer::new() })
    }

    /// A player for shot `index` of the shot group named `group` (decimal string key).
    pub fn from_group(data: &Arc<CameraData>, group: &str, index: usize) -> Option<Self> {
        let shots = data.group(group);
        let shot = *shots.get(index)?;
        let guid = data.take_of(shot)?.guid;
        Self::new(data.clone(), guid)
    }

    pub fn set_paused(&mut self, paused: bool) {
        self.paused = paused;
    }

    pub fn set_looping(&mut self, looping: bool) {
        self.looping = looping;
    }

    pub fn length(&self) -> f32 {
        self.length
    }

    pub fn time(&self) -> f32 {
        self.timer
    }

    pub fn update(&mut self, dt: f32, spaces: &Spaces, gameplay: &CameraPose) -> Option<ShotOutput> {
        let take = self.data.takes.get(self.guid)?;
        if !self.paused {
            self.timer += dt;
            if self.looping {
                self.timer %= self.length;
            } else {
                self.timer = self.timer.min(self.length);
            }
        }
        let param = (self.timer / self.length).min(1.0);
        let s = self.data.takes.sample(take, param);
        let mut pose = pose_from_sample(&s, spaces);
        self.frames += 1;
        let cut = self.frames == 1;
        let blend = 1.0 - s.f(el::CAMERA_LAG_AMOUNT) * 0.01;
        if cut || blend >= 1.0 {
            self.prev_actual = pose.frame;
        } else {
            let f = slerp_frame(&self.prev_actual, &pose.frame, blend.clamp(0.0, 1.0));
            self.prev_actual = f;
            pose.frame = f;
        }
        self.shake.apply(&self.data, &mut pose.frame, s.i(el::SHAKE_TYPE) as u8, s.f(el::SHAKE_AMPLITUDE), s.f(el::SHAKE_FREQUENCY), dt, cut);
        let sim_time_scale = (s.f(el::TIME_SCALE) * 0.01).max(MIN_SIM_TIME_SCALE).min(1.0);
        let mut fx = CameraFx::from_take(&s);
        let raw = s.f(el::CAMERA_BLEND_AMOUNT) * 0.01;
        if raw > 0.0 {
            let t = blend_curve(s.i(el::BLEND_CURVE), raw);
            pose = blend_poses(&pose, gameplay, t);
            fx = CameraFx::lerp(&fx, &CameraFx::default(), t);
        }
        pose.frame = orthonormalize(&pose.frame);
        Some(ShotOutput { pose, sim_time_scale, fx, finished: !self.looping && self.timer >= self.length })
    }
}
