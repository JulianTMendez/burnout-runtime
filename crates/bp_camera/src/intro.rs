//! The race-start (intro) camera: port of `BrnDirector::ArbStateRaceIntro`
//! (`Director/Arbitrator/States/BrnArbStateRaceIntro.cpp`) and `DirectorResourceManager::GetEventIntroShots`.
//!
//! On entry a shot group is picked from the event mode (race start, "rival in front" start, road rage,
//! burning route, stunt, marked man ...). A single-shot group is held paused on its first frame until the
//! event reaches the countdown, then played to its end; a multi-shot group loops its first shot and moves
//! on to the next shot at the countdown. When the take has finished the camera hands back to the chase
//! camera (the original's roaming state). Confidence: STRONG for the state machine and group choice
//! (transcribed); LIKELY that the second shot list of a multi-shot group is the shot after the first
//! (the vault parser exposes one list).

use crate::crash::{create_look_at, Spaces};
use crate::fx::CameraFx;
use crate::shot_player::ShotPlayer;
use crate::{CameraPose, Frame};
use bp_ice::CameraData;
use glam::Vec3;
use std::sync::Arc;

/// Event mode ids of `GameState::meEventType`.
pub mod mode {
    pub const OFFLINE_RACE: i32 = 0;
    pub const FACE_OFF: i32 = 1;
    pub const OFFLINE_SHOWTIME: i32 = 2;
    pub const ROAD_RAGE: i32 = 3;
    pub const PURSUIT: i32 = 4;
    pub const BURNING_ROUTE: i32 = 5;
    pub const STUNT_ATTACK: i32 = 7;
    pub const MARKED_MAN: i32 = 8;
    pub const TRAFFIC_ATTACK: i32 = 9;
    pub const ONLINE_FREE_BURN_LOBBY: i32 = 15;
    pub const ONLINE_SHOWTIME: i32 = 16;
}

/// `GetEventIntroShots`: the shot group (decimal key) for the event mode.
pub fn intro_group(event_mode: i32, car_in_front: bool) -> &'static str {
    match event_mode {
        mode::OFFLINE_SHOWTIME | mode::ONLINE_SHOWTIME => "424409",
        mode::ROAD_RAGE => "474399",
        mode::BURNING_ROUTE => "475199",
        mode::STUNT_ATTACK => "559418",
        mode::MARKED_MAN => "559367",
        10..=14 | 17 => "428118",
        mode::ONLINE_FREE_BURN_LOBBY => "480584",
        _ => {
            if car_in_front {
                "428119"
            } else {
                "424409"
            }
        }
    }
}

/// Is the nearest rival "in front" of the player: more along the player's forward axis than along its right axis.
pub fn rival_in_front(player: &Frame, rival_pos: Vec3) -> bool {
    let d = (rival_pos - player.t).normalize_or_zero();
    d.dot(player.z()) > d.dot(player.x())
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum State {
    Inactive,
    PreCountdown,
    Countdown,
    Done,
}

pub struct IntroInput {
    /// Real time step.
    pub dt: f32,
    /// The player's car frame (physics graphics transform).
    pub car: Frame,
    /// The nearest rival's frame (for the take's car-2 spaces); the player's again when there is none.
    pub rival: Frame,
    /// The event has reached its countdown (or later).
    pub countdown: bool,
    /// The event is running (past GO): the stunt event's "Car_Reset" effect plays from here.
    pub event_active: bool,
    pub gameplay: CameraPose,
}

#[derive(Debug, Clone, Copy)]
pub struct IntroOutput {
    pub pose: CameraPose,
    pub fx: CameraFx,
    /// A screen effect to keep playing (`EnsureEffectIsPlaying`), by name.
    pub hook: Option<&'static str>,
}

pub struct IntroDirector {
    data: Arc<CameraData>,
    state: State,
    group: &'static str,
    event_mode: i32,
    shots: usize,
    player: Option<ShotPlayer>,
    pub enabled: bool,
}

impl IntroDirector {
    pub fn new(data: Arc<CameraData>) -> Self {
        IntroDirector { data, state: State::Inactive, group: "424409", event_mode: 0, shots: 0, player: None, enabled: true }
    }

    /// Enter the intro (the arbitrator's `Prepare`). Returns false when the group has no playable shot.
    pub fn begin(&mut self, event_mode: i32, car_in_front: bool) -> bool {
        self.event_mode = event_mode;
        self.group = intro_group(event_mode, car_in_front);
        self.shots = self.data.group(self.group).len();
        self.player = ShotPlayer::from_group(&self.data, self.group, 0);
        let Some(p) = self.player.as_mut() else {
            self.state = State::Done;
            return false;
        };
        if self.shots <= 1 {
            // single shot: held until the countdown (modes 15 and 16 play it straight away)
            p.set_paused(event_mode != mode::ONLINE_FREE_BURN_LOBBY && event_mode != mode::ONLINE_SHOWTIME);
        } else {
            p.set_looping(true);
        }
        self.state = State::PreCountdown;
        true
    }

    pub fn is_active(&self) -> bool {
        matches!(self.state, State::PreCountdown | State::Countdown)
    }

    /// Abort back to the chase camera.
    pub fn end(&mut self) {
        self.state = State::Inactive;
        self.player = None;
    }

    pub fn update(&mut self, inp: &IntroInput) -> Option<IntroOutput> {
        if !self.enabled || !self.is_active() {
            return None;
        }
        if self.state == State::PreCountdown && inp.countdown {
            if self.shots <= 1 {
                if let Some(p) = self.player.as_mut() {
                    p.set_paused(false);
                }
            } else {
                self.player = ShotPlayer::from_group(&self.data, self.group, 1).or_else(|| self.player.take());
            }
            self.state = State::Countdown;
        }
        let spaces = Spaces { car: inp.car, car2: inp.rival, impact: inp.car, heading: heading_frame(&inp.car), gameplay: inp.gameplay.frame };
        let out = self.player.as_mut()?.update(inp.dt, &spaces, &inp.gameplay)?;
        if self.state == State::Countdown && out.finished {
            self.state = State::Done;
            self.player = None;
        }
        // the stunt event keeps its "Car_Reset" screen effect running once the event is on
        let hook = (self.state == State::Countdown && self.event_mode == mode::STUNT_ATTACK && inp.event_active).then_some("Car_Reset");
        Some(IntroOutput { pose: out.pose, fx: out.fx, hook })
    }
}

fn heading_frame(car: &Frame) -> Frame {
    let f = car.z();
    create_look_at(car.t, Vec3::new(car.t.x + f.x, car.t.y, car.t.z + f.z))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn group_choice_follows_the_event_mode() {
        assert_eq!(intro_group(mode::OFFLINE_RACE, false), "424409");
        assert_eq!(intro_group(mode::OFFLINE_RACE, true), "428119");
        assert_eq!(intro_group(mode::ROAD_RAGE, true), "474399");
        assert_eq!(intro_group(mode::BURNING_ROUTE, false), "475199");
        assert_eq!(intro_group(10, false), "428118");
        // pursuit and traffic attack use the plain race pair
        assert_eq!(intro_group(mode::PURSUIT, true), "428119");
    }

    #[test]
    fn rival_ahead_is_in_front_and_beside_is_not() {
        let car = Frame::new(Vec3::X, Vec3::Y, Vec3::Z, Vec3::ZERO);
        assert!(rival_in_front(&car, Vec3::new(0.0, 0.0, 10.0)));
        assert!(!rival_in_front(&car, Vec3::new(10.0, 0.0, 1.0)));
    }
}
