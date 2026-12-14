//! The takedown camera: port of `BrnDirector::ArbStateTakedown`
//! (`Director/Arbitrator/States/BrnArbStateTakedown.cpp`, `BrnSimpleIceTakedownPlayer.cpp`).
//!
//! The default takedown is the **B3-classic** player (`B3ClassicTakedownPlayer`): a gyro rig is hung off
//! the victim, standing on the victim-to-attacker side (`mGyroCamTakedownParams`), the gameplay camera is
//! blended into it in 0.5 s along the exponential-out-x-cubed curve with the world slowed to 2/7 speed and
//! the "Takedown" screen hook fired on the first frame; after 1.5 s the mirrored blend (gyro -> gameplay)
//! brings the picture and the sim speed back. Motion blur follows `sin(pi t)` (cars) and `sin(pi t / 2)` (world).
//!
//! The simple ICE player (`SimpleIceTakedownPlayer`) rolls an index through the takedown shot group
//! (`GetTakedown()`, group "475241": `++miIceMovieIndex % Num_ShotList`) and plays that take; the take's
//! TIME_SCALE slows the simulation and the picture eases back over `KF_TRANSITION_TIME` when it ends.
//! Confidence: STRONG for the classic player's timings and parameters and the group/index of the ICE one;
//! LIKELY for the ICE take's space assignment (car = the attacker, car 2 = the victim).

use crate::crash::{blend_curve, blend_poses, create_look_at, Spaces};
use crate::fx::{CameraFx, MotionBlur};
use crate::bystander::{BystanderCam, BystanderInput, BystanderParams};
use crate::gyro::{GyroCam, GyroInput, GyroParams, TumbleInput, TumbleSubType, Tumbling};
use crate::loose_attachment::{LooseAttachment, LooseParams};
use crate::shot_player::ShotPlayer;
use crate::{sine_lerp, CameraPose, Frame};
use bp_ice::CameraData;
use glam::Vec3;
use std::sync::Arc;

/// `DirectorResourceManager::GetTakedown()`.
pub const TAKEDOWN_GROUP: &str = "475241";
/// `ArbStateTakedown::KF_TRANSITION_TIME`: the blend back to the gameplay camera.
pub const TRANSITION_TIME: f32 = 1.0;
/// `TimeInTakedownCamera`: how long the takedown camera runs (the manager clears `mbTakedownActive` after it).
pub const NORMAL_CAMERA_TIME: f32 = 1.425;
pub const ROAD_RAGE_CAMERA_TIME: f32 = 2.0;
pub const PURSUIT_CAMERA_TIME: f32 = 1.9;
/// `KF_NON_TAKEDOWN_SIM_SCALE`: outside road rage, revenge and shutdown takedowns the state stamps this sim speed on
/// every frame it produces, over whatever the player asked for.
pub const NON_TAKEDOWN_SIM_SCALE: f32 = 0.666_666_7;
/// Road rage: `KI_MAX_ROADRAGE_CUTS`, `KF_TRANSITION_TIME` and `KF_MIN_FAILSAFE_TIME` of `ArbStateTakedown`.
const MAX_ROAD_RAGE_CUTS: u32 = 2;
const ROAD_RAGE_TRANSITION: f32 = 1.0;
const MIN_FAILSAFE_TIME: f32 = 1.0;
/// `KF_FAILSAFE_SIM_TIME_FLOOR`: the world is nearly stopped when the road-rage takedown starts.
const FAILSAFE_SIM_FLOOR: f32 = 0.033_333_335;
/// `TakedownManager`: the road-rage camera ends early once the victim is slower than 1 m/s for 0.2 s (after 1 s).
const EARLY_OUT_SPEED: f32 = 1.0;
const EARLY_OUT_MIN_TIME: f32 = 1.0;
const EARLY_OUT_TIME: f32 = 0.2;
/// `KF_SLOMO_RAMP`: how far the classic takedown slows the world (down to 2/7 of real time).
const SLOMO_RAMP: f32 = 0.714_285_7;
/// `KF_BLEND_DURATION` of the classic player's two blends.
const BLEND_DURATION: f32 = 0.5;
/// `KF_B3CLASSIC_HANDOFF_TIME`: the flyback holds the gyro cam at least this long before blending back.
const HANDOFF_TIME: f32 = 1.5;
/// `E_MAPPING_EXPONENTIAL_OUT_X_CUBED` of the interpolate blocks.
const BLEND_MAPPING: i32 = 3;

/// Which player the takedown state picks (`ArbStateTakedown::Prepare`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Style {
    /// The ordinary takedown: the gyro flyback.
    Classic,
    /// A shot of the takedown group played as an ICE take (the shutdown-cam path).
    SimpleIce,
    /// The revenge takedown (`ShutdownTakedownPlayer`): lookback, gyro flyback, then three zoom beats.
    Shutdown,
}

/// `ShutdownTakedownPlayer` timeline (seconds of its own active time).
mod shutdown {
    pub const LOOKBACK_BLEND: f32 = 0.2;
    pub const GYRO_TIME: f32 = 0.5;
    pub const FLYBACK_BLEND: f32 = 2.0;
    pub const FLYBACK_TIME: f32 = 1.0;
    pub const ZOOM1_FLASH_END: f32 = 1.1;
    pub const ZOOM2_TIME: f32 = 1.6;
    pub const ZOOM2_FLASH_END: f32 = 1.7;
    pub const ZOOM3_TIME: f32 = 2.2;
    pub const ZOOM3_FLASH_END: f32 = 2.3;
    pub const FINISH_TIME: f32 = 2.8;
    /// `KF_TAKEDOWN_SIM_TIME_SCALE` and `KF_ZOOM_SIM_TIME_SCALE`.
    pub const LOOKBACK_SCALE: f32 = 0.285_714_3;
    pub const ZOOM_SCALE: f32 = 0.033_333_335;
    pub const FLASH_HOOK: &str = "2dFlash";
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ShutdownStage {
    Lookback,
    Flyback,
    Zoom1,
    Zoom2,
    Zoom3,
}

/// The moments the takedown state selects between (weight 0.5 each): close bystander, trucking-side tumble, lead tumble.
enum RoadRageMoment {
    Bystander(BystanderCam),
    Tumble(Tumbling),
}

#[derive(Default)]
struct RoadRage {
    cuts: u32,
    failsafe: f32,
    early_out: f32,
    flashed: bool,
    moment: Option<RoadRageMoment>,
    picks: u32,
}

struct Shutdown {
    stage: ShutdownStage,
    active: f32,
    blend_b: f32,
    loose: LooseAttachment,
    gyro: Option<GyroCam>,
    zoom: Option<LooseAttachment>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum State {
    Idle,
    /// Simple ICE: the take is playing.
    Playing,
    /// Simple ICE: easing back to the gameplay camera.
    Returning(f32),
    /// Classic: blending into the gyro cam and holding on it (time since the start).
    Flyback(f32),
    /// Classic: blending from the gyro cam back to gameplay (time in the blend).
    Unwind(f32),
    /// Revenge: the shutdown player timeline runs (its state lives in `TakedownDirector::shutdown`).
    Shutdown,
}

pub struct TakedownInput<'a> {
    /// Real time step.
    pub dt: f32,
    /// The player's (attacker's) car frame.
    pub attacker: Frame,
    /// The victim's frame (kept updated; the wreck is moving).
    pub victim: Frame,
    pub victim_velocity: Vec3,
    pub gameplay: CameraPose,
    /// Nearest hit between two world points: (point, normal).
    pub ray: &'a dyn Fn(Vec3, Vec3) -> Option<(Vec3, Vec3)>,
}

#[derive(Debug, Clone, Copy)]
pub struct TakedownOutput {
    pub pose: CameraPose,
    /// Requested simulation speed (1 = real time).
    pub sim_time_scale: f32,
    pub fx: CameraFx,
    /// A screen-effect hook to start on this frame (`RequestStartEffectHook`), by name.
    pub hook: Option<&'static str>,
}

pub struct TakedownDirector {
    data: Arc<CameraData>,
    state: State,
    movie_index: i32,
    player: Option<ShotPlayer>,
    gyro: Option<GyroCam>,
    shutdown: Option<Shutdown>,
    road_rage_state: RoadRage,
    started: u64,
    last: Option<(CameraPose, CameraFx)>,
    /// How long the classic camera runs before the picture goes back to the gameplay camera (`TimeInTakedownCamera`).
    pub camera_time: f32,
    pub road_rage: bool,
    pub enabled: bool,
}

impl TakedownDirector {
    pub fn new(data: Arc<CameraData>) -> Self {
        TakedownDirector { data, state: State::Idle, movie_index: -1, player: None, gyro: None, shutdown: None, road_rage_state: RoadRage::default(), started: 0, last: None, camera_time: NORMAL_CAMERA_TIME, road_rage: false, enabled: true }
    }

    /// The shot index the next ICE takedown plays.
    pub fn next_index(&self, shots: usize) -> usize {
        next_movie_index(self.movie_index, shots)
    }

    /// A takedown happened: start the ordinary (classic) camera.
    pub fn begin(&mut self, to_attacker: Vec3) -> bool {
        self.begin_style(Style::Classic, to_attacker)
    }

    /// Start a takedown of the given style. `to_attacker` is the direction from the victim to the attacker (the
    /// classic rig's side). Returns false when nothing can play.
    pub fn begin_style(&mut self, style: Style, to_attacker: Vec3) -> bool {
        if !self.enabled {
            return false;
        }
        self.gyro = None;
        self.player = None;
        self.shutdown = None;
        self.last = None;
        match style {
            Style::Shutdown => {
                self.started += 1;
                self.shutdown = Some(Shutdown {
                    stage: ShutdownStage::Lookback,
                    active: 0.0,
                    blend_b: 0.0,
                    loose: LooseAttachment::new(LooseParams::shutdown_lookback(), 0x5D07 + self.started),
                    gyro: None,
                    zoom: None,
                });
                self.state = State::Shutdown;
                true
            }
            Style::Classic => {
                self.started += 1;
                self.road_rage_state = RoadRage::default();
                let mut gyro = GyroCam::new(GyroParams::takedown(), 0x007A_4ED0 + self.started);
                let v = if to_attacker.length_squared() > 1.2e-7 { to_attacker.normalize() } else { Vec3::Z };
                gyro.set_world_vector_from_car(v);
                self.gyro = Some(gyro);
                self.state = State::Flyback(0.0);
                true
            }
            Style::SimpleIce => {
                let shots = self.data.group(TAKEDOWN_GROUP).len();
                if shots == 0 {
                    self.state = State::Idle;
                    return false;
                }
                let index = self.next_index(shots);
                self.movie_index = index as i32;
                self.player = ShotPlayer::from_group(&self.data, TAKEDOWN_GROUP, index);
                self.state = if self.player.is_some() { State::Playing } else { State::Idle };
                self.player.is_some()
            }
        }
    }

    pub fn is_active(&self) -> bool {
        self.state != State::Idle
    }

    /// Whether the takedown shot is still on (the simulation follows its time scale then).
    pub fn is_playing(&self) -> bool {
        matches!(self.state, State::Playing | State::Flyback(_) | State::Unwind(_) | State::Shutdown)
    }

    pub fn end(&mut self) {
        self.state = State::Idle;
        self.player = None;
        self.gyro = None;
        self.shutdown = None;
        self.last = None;
    }

    /// A fresh moment for road rage's next cut, rotating through the three candidates.
    fn pick_moment(&mut self) -> RoadRageMoment {
        self.road_rage_state.picks += 1;
        let n = self.road_rage_state.picks as u64 + self.started * 3;
        match n % 3 {
            0 => RoadRageMoment::Bystander(BystanderCam::new(BystanderParams::close(), 0xB10 + n)),
            1 => RoadRageMoment::Tumble(Tumbling::new(TumbleSubType::TruckingSide, 0xB20 + n)),
            _ => RoadRageMoment::Tumble(Tumbling::new(TumbleSubType::Lead, 0xB30 + n)),
        }
    }

    /// `ArbStateTakedown::Update`, `E_STATE_ROAD_RAGE_TAKEDOWN_PLAYING`: a one second blend into the victim's gyro rig
    /// with the world crawling, then up to two cuts to a bystander or tumbling shot (the gyro rig fills the gaps), and
    /// the "Car_Reset" flash when the camera ends.
    fn update_road_rage(&mut self, inp: &TakedownInput, active: f32) -> Option<TakedownOutput> {
        let gyro = self.update_gyro(inp)?;
        // the camera ends after its time, or early once the victim has stopped
        if inp.victim_velocity.length() <= EARLY_OUT_SPEED {
            self.road_rage_state.early_out += inp.dt;
        } else {
            self.road_rage_state.early_out = 0.0;
        }
        let over = active > self.camera_time || (active > EARLY_OUT_MIN_TIME && self.road_rage_state.early_out > EARLY_OUT_TIME);
        if over {
            let (pose, fx) = self.last.unwrap_or((gyro, CameraFx::default()));
            self.end();
            return Some(TakedownOutput { pose, sim_time_scale: 1.0, fx, hook: Some("Car_Reset") });
        }
        self.state = State::Flyback(active + inp.dt);
        if active < ROAD_RAGE_TRANSITION {
            let param = (active / ROAD_RAGE_TRANSITION).min(1.0);
            let pose = blend_poses(&inp.gameplay, &gyro, blend_curve(BLEND_MAPPING, param));
            let blur = (param * std::f32::consts::PI).sin().clamp(0.0, 1.0);
            let ease = (param * std::f32::consts::FRAC_PI_2).sin().clamp(0.0, 1.0);
            let fx = CameraFx { blur: MotionBlur::request(blur, ease), ..Default::default() };
            self.last = Some((pose, fx));
            let hook = (active == 0.0).then_some("Takedown");
            return Some(TakedownOutput { pose, sim_time_scale: sine_lerp(FAILSAFE_SIM_FLOOR, 1.0, param), fx, hook });
        }
        // moments: pick one when none is selected and the failsafe has run its minimum
        if self.road_rage_state.moment.is_none() && self.road_rage_state.failsafe >= MIN_FAILSAFE_TIME && self.road_rage_state.cuts < MAX_ROAD_RAGE_CUTS {
            let m = self.pick_moment();
            self.road_rage_state.moment = Some(m);
        }
        let mut produced = None;
        let mut failed = false;
        if let Some(m) = self.road_rage_state.moment.as_mut() {
            match m {
                RoadRageMoment::Bystander(b) => {
                    b.update(&BystanderInput { dt: inp.dt, car: inp.victim, velocity: inp.victim_velocity, ray: inp.ray });
                    if b.has_failed() {
                        failed = true;
                    } else {
                        produced = Some((b.pose(), CameraFx { blur: MotionBlur::request(0.25, 1.0), ..Default::default() }));
                    }
                }
                RoadRageMoment::Tumble(t) => {
                    let ti = TumbleInput { dt: inp.dt, dt_world: inp.dt, crashing: true, car: inp.victim, velocity: inp.victim_velocity, ray: inp.ray };
                    match t.update(&ti) {
                        Some(o) => produced = Some((o.pose, o.fx)),
                        None => failed = !t.is_valid(),
                    }
                }
            }
        }
        if failed {
            self.road_rage_state.moment = None;
            self.road_rage_state.cuts += 1;
        }
        let (pose, fx) = match produced {
            Some(p) => {
                self.road_rage_state.failsafe = 0.0;
                p
            }
            None => {
                self.road_rage_state.failsafe += inp.dt;
                (gyro, CameraFx { blur: MotionBlur::request(0.0, 1.0), ..Default::default() })
            }
        };
        self.last = Some((pose, fx));
        Some(TakedownOutput { pose, sim_time_scale: 1.0, fx, hook: None })
    }

    /// The state stamps `KF_NON_TAKEDOWN_SIM_SCALE` on the classic player's frames (not in road rage).
    fn stamped_scale(&self, own: f32) -> f32 {
        if self.road_rage {
            own
        } else {
            NON_TAKEDOWN_SIM_SCALE
        }
    }

    /// `ShutdownTakedownPlayer::Update`.
    fn update_shutdown(&mut self, inp: &TakedownInput) -> Option<TakedownOutput> {
        use shutdown as sd;
        let sh = self.shutdown.as_mut()?;
        let (a, v) = (inp.attacker, inp.victim);
        let mut hook = None;
        let pose;
        let scale;
        let blur;
        match sh.stage {
            ShutdownStage::Lookback => {
                if sh.gyro.is_some() {
                    sh.blend_b = 0.0;
                    sh.stage = ShutdownStage::Flyback;
                }
                if sh.active > sd::GYRO_TIME && sh.gyro.is_none() {
                    let mut g = GyroCam::new(GyroParams::takedown(), 0x5D08 + self.started);
                    g.set_world_vector_from_car((a.t - v.t).normalize_or_zero());
                    sh.gyro = Some(g);
                }
                sh.loose.update(inp.dt, &a, Some(v.t));
                let t = (sh.active / sd::LOOKBACK_BLEND).min(1.0);
                pose = blend_poses(&inp.gameplay, &sh.loose.pose(), t);
                scale = if sh.active < sd::GYRO_TIME { sd::LOOKBACK_SCALE } else { 1.0 };
                blur = MotionBlur::request(0.0, 1.0);
            }
            ShutdownStage::Flyback => {
                sh.loose.update(inp.dt, &a, Some(v.t));
                let g = sh.gyro.as_mut()?;
                g.update(&GyroInput { dt: inp.dt, dt_world: inp.dt, car: v, velocity: inp.victim_velocity, ray: inp.ray });
                sh.blend_b += inp.dt;
                pose = blend_poses(&sh.loose.pose(), &g.pose(), blend_curve(BLEND_MAPPING, (sh.blend_b / sd::FLYBACK_BLEND).min(1.0)));
                scale = 1.0;
                blur = MotionBlur::request(1.0, 1.0);
                if sh.active > sd::FLYBACK_TIME {
                    let mut z = LooseAttachment::new(LooseParams::takedown_beat(0), 0x5D10 + self.started);
                    z.register_impact(1.0);
                    sh.zoom = Some(z);
                    sh.gyro = None;
                    sh.stage = ShutdownStage::Zoom1;
                }
            }
            stage => {
                // the zoom beats hang off the victim and look at the player; each starts a fresh rig with an impact
                let z = sh.zoom.as_mut()?;
                z.update(inp.dt, &v, Some(a.t));
                pose = z.pose();
                scale = sd::ZOOM_SCALE;
                blur = MotionBlur::request(0.0, 1.0);
                let (flash_end, next_time) = match stage {
                    ShutdownStage::Zoom1 => (sd::ZOOM1_FLASH_END, sd::ZOOM2_TIME),
                    ShutdownStage::Zoom2 => (sd::ZOOM2_FLASH_END, sd::ZOOM3_TIME),
                    _ => (sd::ZOOM3_FLASH_END, sd::FINISH_TIME),
                };
                if sh.active < flash_end {
                    hook = Some(sd::FLASH_HOOK);
                }
                if sh.active > next_time {
                    match stage {
                        ShutdownStage::Zoom1 | ShutdownStage::Zoom2 => {
                            let beat = if stage == ShutdownStage::Zoom1 { 1 } else { 2 };
                            let mut nz = LooseAttachment::new(LooseParams::takedown_beat(beat), 0x5D10 + beat as u64 + self.started);
                            nz.register_impact(1.0);
                            sh.zoom = Some(nz);
                            sh.stage = if beat == 1 { ShutdownStage::Zoom2 } else { ShutdownStage::Zoom3 };
                        }
                        _ => {
                            // finished: the picture eases back to the gameplay camera
                            let fx = CameraFx { blur: MotionBlur::request(0.0, 1.0), ..Default::default() };
                            self.last = Some((pose, fx));
                            self.shutdown = None;
                            self.state = State::Returning(0.0);
                            return Some(TakedownOutput { pose, sim_time_scale: 1.0, fx, hook });
                        }
                    }
                }
            }
        }
        sh.active += inp.dt;
        let fx = CameraFx { blur, ..Default::default() };
        self.last = Some((pose, fx));
        Some(TakedownOutput { pose, sim_time_scale: scale, fx, hook })
    }

    fn update_gyro(&mut self, inp: &TakedownInput) -> Option<CameraPose> {
        let g = self.gyro.as_mut()?;
        g.update(&GyroInput { dt: inp.dt, dt_world: inp.dt, car: inp.victim, velocity: inp.victim_velocity, ray: inp.ray });
        Some(g.pose())
    }

    pub fn update(&mut self, inp: &TakedownInput) -> Option<TakedownOutput> {
        match self.state {
            State::Idle => None,
            State::Shutdown => self.update_shutdown(inp),
            State::Flyback(active) if self.road_rage => self.update_road_rage(inp, active),
            State::Flyback(active) => {
                let gyro = self.update_gyro(inp)?;
                let param = (active / BLEND_DURATION).min(1.0);
                let pose = blend_poses(&inp.gameplay, &gyro, blend_curve(BLEND_MAPPING, param));
                let ease = (param * std::f32::consts::FRAC_PI_2).sin();
                let blur = (param * std::f32::consts::PI).sin().clamp(0.0, 1.0);
                let fx = CameraFx { blur: MotionBlur::request(blur, ease.clamp(0.0, 1.0)), ..Default::default() };
                self.last = Some((pose, fx));
                let hook = (active == 0.0).then_some("Takedown");
                let over = active >= self.camera_time || (param >= 1.0 && active > HANDOFF_TIME);
                self.state = if over { State::Unwind(0.0) } else { State::Flyback(active + inp.dt) };
                Some(TakedownOutput { pose, sim_time_scale: self.stamped_scale(1.0 - ease * SLOMO_RAMP), fx, hook })
            }
            State::Unwind(t) => {
                let gyro = self.update_gyro(inp)?;
                let param = (t / BLEND_DURATION).min(1.0);
                let pose = blend_poses(&gyro, &inp.gameplay, blend_curve(BLEND_MAPPING, param));
                // the blend-out runs the ease in reverse so the slow motion returns to normal
                let ease = 1.0 - (param * std::f32::consts::FRAC_PI_2).sin();
                let blur = (param * std::f32::consts::PI).sin().clamp(0.0, 1.0);
                let fx = CameraFx { blur: MotionBlur::request(blur, ease.clamp(0.0, 1.0)), ..Default::default() };
                if param >= 1.0 {
                    self.end();
                } else {
                    self.state = State::Unwind(t + inp.dt);
                }
                Some(TakedownOutput { pose, sim_time_scale: self.stamped_scale(1.0 - ease * SLOMO_RAMP), fx, hook: None })
            }
            State::Playing => {
                let fwd = inp.attacker.z();
                let spaces = Spaces {
                    car: inp.attacker,
                    car2: inp.victim,
                    impact: inp.victim,
                    heading: create_look_at(inp.attacker.t, Vec3::new(inp.attacker.t.x + fwd.x, inp.attacker.t.y, inp.attacker.t.z + fwd.z)),
                    gameplay: inp.gameplay.frame,
                };
                let out = self.player.as_mut()?.update(inp.dt, &spaces, &inp.gameplay)?;
                self.last = Some((out.pose, out.fx));
                if out.finished {
                    self.state = State::Returning(0.0);
                    self.player = None;
                }
                Some(TakedownOutput { pose: out.pose, sim_time_scale: out.sim_time_scale, fx: out.fx, hook: None })
            }
            State::Returning(t) => {
                let t = t + inp.dt;
                let Some((from, fx)) = self.last else {
                    self.state = State::Idle;
                    return None;
                };
                if t >= TRANSITION_TIME {
                    self.end();
                    return None;
                }
                self.state = State::Returning(t);
                let k = sine_lerp(0.0, 1.0, t / TRANSITION_TIME);
                Some(TakedownOutput { pose: blend_poses(&from, &inp.gameplay, k), sim_time_scale: 1.0, fx: CameraFx::lerp(&fx, &CameraFx::default(), k), hook: None })
            }
        }
    }
}

/// `++miIceMovieIndex % Num_ShotList` (a zero count plays shot 0).
pub fn next_movie_index(current: i32, shots: usize) -> usize {
    if shots == 0 {
        0
    } else {
        (current + 1).rem_euclid(shots as i32) as usize
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rolling_index_wraps_on_the_shot_count() {
        assert_eq!(next_movie_index(-1, 3), 0);
        assert_eq!(next_movie_index(2, 3), 0);
        assert_eq!(next_movie_index(0, 3), 1);
        assert_eq!(next_movie_index(5, 0), 0);
    }

    fn pose_at(z: f32) -> CameraPose {
        CameraPose { frame: Frame::new(Vec3::X, Vec3::Y, Vec3::Z, Vec3::new(0.0, 2.0, z)), fov_deg: 70.0 }
    }

    #[test]
    fn the_classic_rig_stands_on_the_attackers_side_of_the_victim() {
        let ground = |_: Vec3, _: Vec3| -> Option<(Vec3, Vec3)> { Some((Vec3::ZERO, Vec3::Y)) };
        let mut gyro = GyroCam::new(GyroParams::takedown(), 1);
        gyro.set_world_vector_from_car(Vec3::new(0.0, 0.0, -1.0));
        let victim = Frame::new(Vec3::X, Vec3::Y, Vec3::Z, Vec3::new(0.0, 0.0, 10.0));
        let inp = TakedownInput { dt: 1.0 / 60.0, attacker: victim, victim, victim_velocity: Vec3::new(0.0, 0.0, 30.0), gameplay: pose_at(0.0), ray: &ground };
        gyro.update(&GyroInput { dt: inp.dt, dt_world: inp.dt, car: inp.victim, velocity: inp.victim_velocity, ray: inp.ray });
        let p = gyro.pose();
        // the rig stands on the attacker's side of the victim, behind it
        assert!(p.frame.t.z < victim.t.z);
        assert!(blend_curve(BLEND_MAPPING, 0.0).abs() < 1e-6 && (blend_curve(BLEND_MAPPING, 1.0) - 1.0).abs() < 1e-3);
    }
}

// ----------------------------------------------------------------------------------------------
// Takedown camera SELECTION (pure). The choices the console makes from the dispatch facts:
//   - which player `ArbStateTakedown::Prepare` runs ............ BrnArbStateTakedown.cpp:1409-1466
//   - whether `StartTakedownCamera` is posted at all ............ BrnTakedownManager_Detect.cpp:650-668
//   - the camera duration and the post-takedown invulnerability . BrnTakedownManager.cpp:112-125, 439-453
//   - the road-rage early-out ................................... BrnTakedownManager.cpp:490-520
//   - the reset window .......................................... BrnTakedownManager.cpp:236-258
//   - the event-type / sim-speed housekeeping on the camera ..... BrnArbStateTakedown.cpp:1604-1606, 1772-1789
//
// FINDING: nothing here reads the vehicle type or class of the victim, the player, or a signature
// takedown. The victim enters only as an index (gyro attach, shake anchor, debug cam). The traffic
// class enters the takedown path only in `GetTakedownTypeFromTrafficVehicleIndex`
// (BrnTakedownManager_Detect.cpp:760-793): a van or bus crasher gets INTO_VAN / INTO_BUS, anything
// else INTO_CAR. The camera reads the resulting type only for the REVENGE test (`meType ==
// E_TAKEDOWN_REVENGE`, BrnTakedownManager.cpp:128-136 PostTakedownCameraState, Detect.cpp:486-489),
// and the revenge test runs before the traffic branch, so a van or bus crasher gives the same
// camera as a car crasher. `mbIsSignatureTD` is written by the director (BrnMainDirector.cpp:1813)
// and never read by any camera code, so it is not an input here.
pub mod selection {
    use super::{NON_TAKEDOWN_SIM_SCALE, NORMAL_CAMERA_TIME, PURSUIT_CAMERA_TIME, ROAD_RAGE_CAMERA_TIME};

    /// `GameStateModuleIO::EGameModeType` values the camera tests (BrnGameStateSharedIO.h:61-82).
    pub const MODE_NONE: i32 = -1;
    pub const MODE_OFFLINE_RACE: i32 = 0;
    pub const MODE_OFFLINE_SHOWTIME: i32 = 2;
    pub const MODE_ROAD_RAGE: i32 = 3;
    pub const MODE_PURSUIT: i32 = 4;
    pub const MODE_MARKED_MAN: i32 = 8;

    /// `KF_POST_TAKEDOWN_INVULNERABLE_TIME` (BrnTakedownManager.cpp:47, 0x8202AEB8).
    pub const POST_TAKEDOWN_INVULNERABLE_TIME: f32 = 2.5;
    /// `KR_MIN_TAKEDOWN_CAMERA_EARLY_OUT_SPEED` (m/s, |victim mLinearVelocity|, BrnTakedownManager.cpp:508-518).
    pub const EARLY_OUT_SPEED: f32 = 1.0;
    /// `KF_TAKEDOWN_CAMERA_EARLY_OUT_MIN_TIME` (BrnTakedownManager.cpp:518, 0x82001C98).
    pub const EARLY_OUT_MIN_TIME: f32 = 1.0;
    /// `KF_TAKEDOWN_CAMERA_EARLY_OUT_TIME` (BrnTakedownManager.cpp:508-518, 0x8202AC1C).
    pub const EARLY_OUT_TIME: f32 = 0.2;
    /// `KF_MIN_NORMAL_RESET_TIME` = 0.25 * 1.425 and `KF_MAX_NORMAL_RESET_TIME` = 1.425 - that
    /// (BrnTakedownManager.cpp anon block, flt_82CDBDB8 / flt_82FAE054).
    pub const MIN_RESET_TIME: f32 = 0.35625;
    pub const MAX_RESET_TIME: f32 = 1.06875;

    /// The dispatch facts the takedown camera reads. Each field names its C++ source.
    #[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
    pub struct Facts {
        /// `GameState::mbIsShutdown` (+0xDC), set by `E_ACTION_SHUTDOWN` (BrnMainDirector.cpp:2585-2590). The
        /// free-burn rival shutdown posts it (BrnTakedownManager_Detect.cpp, free-burn else arm of ProcessTakedownEvent).
        pub is_shutdown: bool,
        /// `ArbStateTakedown::mbAlwaysUseShutdownCam`. The `BRN_ALWAYS_SHUTDOWN_CAM` harness knob; off on the console.
        pub always_shutdown_cam: bool,
        /// `GameState::mbIsRevengeTD` (+0xDB), i.e. `SetTakedownCameraAction.mbIsRevengeTakedown` == `meType == E_TAKEDOWN_REVENGE`.
        pub is_revenge: bool,
        /// The running game mode type, or `None` when no mode is running (`GetCurrentGameMode() == 0`, the free-burn
        /// arm). Free burn is the no-mode case (BrnTakedownManager_Detect.cpp, the else arm of ProcessTakedownEvent).
        pub mode: Option<i32>,
        /// `GameState::meEventType` (+0x120), read by `ArbStateTakedown::Prepare`/`Update` (`== 3`, `== 8`).
        pub event_type: i32,
        /// `KU_FLAG_ENFORCE_SOFT_TAKEDOWNS` of the current mode (false when no mode).
        pub enforce_soft_takedowns: bool,
        /// `IsOnlineGameMode()`.
        pub online: bool,
        /// The aggressor is the player's car.
        pub aggressor_is_player: bool,
    }

    /// Which takedown player `ArbStateTakedown::Prepare` runs.
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub enum Player {
        /// `SimpleIceTakedownPlayer`: a shot of the takedown group, the rolling index (`Style::SimpleIce`).
        SimpleIce,
        /// `ShutdownTakedownPlayer`: the revenge lookback / flyback / zoom sequence (`Style::Shutdown`).
        Shutdown,
        /// `B3ClassicTakedownPlayer`: the gyro flyback (`Style::Classic`).
        B3Classic,
    }

    /// `ArbStateTakedown::Prepare`'s INACTIVE arm, BrnArbStateTakedown.cpp:1422-1466: shutdown (or the debug
    /// always-on flag) takes the ICE player; else revenge takes the shutdown player; else the classic player.
    /// The ICE branch is checked before the revenge branch, so a revenge that is also a shutdown plays ICE.
    pub fn choose_player(f: &Facts) -> Player {
        if f.is_shutdown || f.always_shutdown_cam {
            Player::SimpleIce
        } else if f.is_revenge {
            Player::Shutdown
        } else {
            Player::B3Classic
        }
    }

    /// `StartTakedownCamera` is posted only when this holds (BrnTakedownManager_Detect.cpp:650-668): soft takedowns
    /// are not enforced, the mode is offline, and the player is the aggressor.
    pub fn starts_camera(f: &Facts) -> bool {
        !f.enforce_soft_takedowns && !f.online && f.aggressor_is_player
    }

    /// `TimeInTakedownCamera` (BrnTakedownManager.cpp:112-125): no running mode -> 1.9 s (`KF_PURSUIT_TIME_IN_TAKEDOWN_CAM`,
    /// the free-burn arm); road rage (type 3) -> 2.0 s; any other mode, including pursuit (type 4), -> 1.425 s.
    pub fn camera_time(mode: Option<i32>) -> f32 {
        match mode {
            None => PURSUIT_CAMERA_TIME,
            Some(MODE_ROAD_RAGE) => ROAD_RAGE_CAMERA_TIME,
            Some(_) => NORMAL_CAMERA_TIME,
        }
    }

    /// The mode type for the type-based tests: `None` is `E_MODE_NONE`.
    fn mode_type(mode: Option<i32>) -> i32 {
        mode.unwrap_or(MODE_NONE)
    }

    /// The per-takedown output of the selection.
    #[derive(Debug, Clone, Copy, PartialEq)]
    pub struct Plan {
        pub player: Player,
        /// `meTakedownType = E_TYPE_B3CLASSIC` (BrnArbStateTakedown.cpp:1463). Set only on the classic arm.
        pub latches_b3classic: bool,
        /// How long the camera runs (`TimeInTakedownCamera`).
        pub camera_time: f32,
        /// `PlayerInvulnerableAction` time posted at the start: `camera_time + 2.5` (BrnTakedownManager.cpp:450).
        pub invulnerable_time: f32,
        /// `meEventType == 3`: the road-rage state, with its cut budget and the Car_Reset one-shot
        /// (BrnArbStateTakedown.cpp:1605-1609).
        pub road_rage: bool,
        /// `meEventType` 3 or 8: the camera output's hook latches and post-FX id are cleared (BrnArbStateTakedown.cpp:1774-1779).
        pub clears_effect_hooks: bool,
    }

    /// The whole selection for one takedown. The viewer maps `player` onto its `Style` and writes `camera_time` and
    /// `road_rage` onto the director.
    pub fn plan(f: &Facts) -> Plan {
        let player = choose_player(f);
        let camera_time = camera_time(f.mode);
        Plan {
            player,
            latches_b3classic: player == Player::B3Classic,
            camera_time,
            invulnerable_time: camera_time + POST_TAKEDOWN_INVULNERABLE_TIME,
            road_rage: f.event_type == MODE_ROAD_RAGE,
            clears_effect_hooks: f.event_type == MODE_ROAD_RAGE || f.event_type == MODE_MARKED_MAN,
        }
    }

    /// The sim speed the camera output carries (BrnArbStateTakedown.cpp:1784-1789). Outside road rage, and with
    /// neither a revenge nor a shutdown takedown running, the state overwrites `mfSimTimeScale` with 2/3 whatever
    /// the arm asked for. The arm's own value is kept otherwise.
    pub fn camera_sim_scale(f: &Facts, arm_scale: f32) -> f32 {
        if f.event_type != MODE_ROAD_RAGE && !f.is_revenge && !f.is_shutdown {
            NON_TAKEDOWN_SIM_SCALE
        } else {
            arm_scale
        }
    }

    /// The camera's own clock: `mfTakedownCameraTimer` and `mfTakedownCameraEarlyOutTimer`. Both start at zero in
    /// `StartTakedownCamera` (BrnTakedownManager.cpp:439-447).
    #[derive(Debug, Clone, Copy, Default, PartialEq)]
    pub struct CameraClock {
        pub timer: f32,
        pub early_out: f32,
    }

    impl CameraClock {
        pub fn start() -> Self {
            Self::default()
        }

        /// One `UpdateTakedownCamera` tick (BrnTakedownManager.cpp:490-520). Returns true when the camera ends.
        /// The camera ends when the timer passes the mode's camera time. In road rage it also ends early: once the
        /// timer is past 1.0 s and the victim has been at or under 1 m/s for more than 0.2 s. `victim_speed` is
        /// |victim mLinearVelocity| in m/s.
        pub fn tick(&mut self, dt: f32, mode: Option<i32>, victim_speed: f32) -> bool {
            self.timer += dt;
            let mut end = self.timer > camera_time(mode);
            if mode_type(mode) == MODE_ROAD_RAGE {
                if victim_speed <= EARLY_OUT_SPEED {
                    self.early_out += dt;
                } else {
                    self.early_out = 0.0;
                }
                if self.timer > EARLY_OUT_MIN_TIME && self.early_out > EARLY_OUT_TIME {
                    end = true;
                }
            }
            end
        }
    }

    /// `TakedownManager::IsAllowedToResetPlayer` (BrnTakedownManager.cpp:236-258). `camera_timer` is `None`
    /// outside the camera. Offline race: only inside the reset window. Every other mode, including free burn:
    /// once per takedown.
    pub fn may_reset_player(camera_timer: Option<f32>, mode: Option<i32>, done_this_takedown: bool) -> bool {
        let Some(t) = camera_timer else {
            return false;
        };
        if mode_type(mode) != MODE_OFFLINE_RACE {
            return !done_this_takedown;
        }
        t > MIN_RESET_TIME && t < MAX_RESET_TIME
    }

    #[cfg(test)]
    mod tests {
        use super::*;

        fn facts() -> Facts {
            Facts {
                is_shutdown: false,
                always_shutdown_cam: false,
                is_revenge: false,
                mode: Some(MODE_OFFLINE_RACE),
                event_type: MODE_OFFLINE_RACE,
                enforce_soft_takedowns: false,
                online: false,
                aggressor_is_player: true,
            }
        }

        #[test]
        fn default_takedown_is_b3_classic_and_latches() {
            let p = plan(&facts());
            assert_eq!(p.player, Player::B3Classic);
            assert!(p.latches_b3classic);
            assert!(!p.road_rage);
        }

        #[test]
        fn revenge_takes_shutdown_player_without_latch() {
            let f = Facts { is_revenge: true, ..facts() };
            let p = plan(&f);
            assert_eq!(p.player, Player::Shutdown);
            assert!(!p.latches_b3classic);
        }

        #[test]
        fn shutdown_wins_over_revenge() {
            let f = Facts { is_shutdown: true, is_revenge: true, ..facts() };
            assert_eq!(choose_player(&f), Player::SimpleIce);
        }

        #[test]
        fn debug_always_shutdown_flag_takes_ice_player() {
            let f = Facts { always_shutdown_cam: true, ..facts() };
            assert_eq!(choose_player(&f), Player::SimpleIce);
        }

        #[test]
        fn player_choice_does_not_depend_on_event_type() {
            // Road rage (3) and marked man (8) change the housekeeping, not the player.
            for ev in [MODE_ROAD_RAGE, MODE_MARKED_MAN, MODE_PURSUIT, MODE_NONE] {
                let f = Facts { event_type: ev, ..facts() };
                assert_eq!(choose_player(&f), Player::B3Classic, "event {ev}");
            }
        }

        #[test]
        fn road_rage_event_sets_road_rage_and_clears_hooks() {
            let f = Facts { event_type: MODE_ROAD_RAGE, mode: Some(MODE_ROAD_RAGE), ..facts() };
            let p = plan(&f);
            assert!(p.road_rage);
            assert!(p.clears_effect_hooks);
            assert_eq!(p.camera_time, ROAD_RAGE_CAMERA_TIME);
        }

        #[test]
        fn marked_man_event_clears_hooks_without_road_rage() {
            let f = Facts { event_type: MODE_MARKED_MAN, ..facts() };
            let p = plan(&f);
            assert!(!p.road_rage);
            assert!(p.clears_effect_hooks);
        }

        #[test]
        fn camera_time_by_mode() {
            assert_eq!(camera_time(None), 1.9);
            assert_eq!(camera_time(Some(MODE_ROAD_RAGE)), 2.0);
            assert_eq!(camera_time(Some(MODE_OFFLINE_RACE)), 1.425);
            // Pursuit is a real mode (type 4), not the no-mode arm: it takes the normal time.
            assert_eq!(camera_time(Some(MODE_PURSUIT)), 1.425);
            assert_eq!(camera_time(Some(MODE_OFFLINE_SHOWTIME)), 1.425);
        }

        #[test]
        fn invulnerability_is_camera_time_plus_2_5() {
            assert_eq!(plan(&facts()).invulnerable_time, 1.425 + 2.5);
            let free = Facts { mode: None, ..facts() };
            assert_eq!(plan(&free).invulnerable_time, 1.9 + 2.5);
        }

        #[test]
        fn starts_camera_gate() {
            assert!(starts_camera(&facts()));
            assert!(!starts_camera(&Facts { enforce_soft_takedowns: true, ..facts() }));
            assert!(!starts_camera(&Facts { online: true, ..facts() }));
            assert!(!starts_camera(&Facts { aggressor_is_player: false, ..facts() }));
        }

        #[test]
        fn sim_scale_overwritten_only_outside_road_rage_revenge_and_shutdown() {
            assert_eq!(camera_sim_scale(&facts(), 0.25), NON_TAKEDOWN_SIM_SCALE);
            let rr = Facts { event_type: MODE_ROAD_RAGE, ..facts() };
            assert_eq!(camera_sim_scale(&rr, 0.25), 0.25);
            let rv = Facts { is_revenge: true, ..facts() };
            assert_eq!(camera_sim_scale(&rv, 0.25), 0.25);
            let sd = Facts { is_shutdown: true, ..facts() };
            assert_eq!(camera_sim_scale(&sd, 0.25), 0.25);
        }

        #[test]
        fn road_rage_early_out_when_victim_stops() {
            let mut c = CameraClock::start();
            let mut ended_at = None;
            for i in 1..=20 {
                if c.tick(0.25, Some(MODE_ROAD_RAGE), 0.0) {
                    ended_at = Some(i);
                    break;
                }
            }
            // timer > 1.0 first at 5 ticks (1.25); early-out > 0.2 by then. Camera time 2.0 would end at 9.
            assert_eq!(ended_at, Some(5));
        }

        #[test]
        fn road_rage_victim_moving_runs_full_time() {
            let mut c = CameraClock::start();
            let mut ended_at = None;
            for i in 1..=20 {
                if c.tick(0.25, Some(MODE_ROAD_RAGE), 5.0) {
                    ended_at = Some(i);
                    break;
                }
            }
            // 8 ticks = 2.0 is not > 2.0; 9 ticks = 2.25 is.
            assert_eq!(ended_at, Some(9));
        }

        #[test]
        fn non_road_rage_has_no_early_out() {
            let mut c = CameraClock::start();
            let mut ended_at = None;
            for i in 1..=20 {
                if c.tick(0.25, Some(MODE_OFFLINE_RACE), 0.0) {
                    ended_at = Some(i);
                    break;
                }
            }
            // 1.425 s: 5 ticks = 1.25 is not past it, 6 ticks = 1.5 is.
            assert_eq!(ended_at, Some(6));
        }

        #[test]
        fn reset_window_offline_race() {
            assert!(!may_reset_player(None, Some(MODE_OFFLINE_RACE), false));
            assert!(!may_reset_player(Some(0.2), Some(MODE_OFFLINE_RACE), false));
            assert!(may_reset_player(Some(0.5), Some(MODE_OFFLINE_RACE), true));
            assert!(!may_reset_player(Some(1.2), Some(MODE_OFFLINE_RACE), false));
        }

        #[test]
        fn reset_once_per_takedown_other_modes() {
            assert!(may_reset_player(Some(0.1), None, false));
            assert!(!may_reset_player(Some(0.1), None, true));
            assert!(may_reset_player(Some(1.9), Some(MODE_ROAD_RAGE), false));
        }
    }
}
