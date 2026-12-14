//! Forza Horizon-style cinematic time rewind system.
//!
//! Records a bounded rolling ring buffer of full scene snapshots (vehicle physics,
//! deformation, glass shards, detached road debris, sparks, crash smoke, tyre marks,
//! displaced world props, traffic/police actors, camera path, and runtime world state)
//! at 30 Hz of simulation time.
//!
//! When the player crashes, a prominent on-screen Rewind button appears. Activating it
//! smoothly scrubs the entire scene backwards in slow-motion through the impact—reversing
//! glass shattering, flying debris, deformation, props, traffic, particles, camera, and
//! audio—until the car returns to its exact undamaged pre-collision state with full
//! velocity and control restored.

use crate::{fx, glass, hud, lights, skids, sparks, traffic};
use bp_camera::{slerp_frame, CameraPose, Frame};
use glam::{Mat3, Quat, Vec3};
use std::collections::{HashMap, VecDeque};

/// Record one snapshot every N fixed 60 Hz physics ticks (2 => 30 snapshots / sim-second).
pub const RECORD_STRIDE: u64 = 2;
/// Snapshot frequency in simulation Hz.
pub const RECORD_HZ: f32 = 60.0 / RECORD_STRIDE as f32;
/// Maximum rolling history kept (~18 seconds of simulation time for generous + chained rewinds).
pub const MAX_FRAMES: usize = 540;
/// Base pre-crash lead time (seconds before impact) at moderate speeds.
const PRE_CRASH_LEAD_BASE_SECS: f32 = 3.2;
/// Extra lead time added at high speed (> 130 mph) so you always have runway to brake or dodge.
const PRE_CRASH_LEAD_HIGH_SPEED_SECS: f32 = 3.8;
/// Lead time at lower speeds (< 60 mph).
const PRE_CRASH_LEAD_LOW_SPEED_SECS: f32 = 2.6;
/// Extra seconds scrubbed back when the player taps "Rewind More" to go even further back.
const CHAIN_REWIND_SECS: f32 = 2.6;
/// Minimum frames before impact if the crash happened shortly after start.
const MIN_HISTORY_TO_REWIND: usize = 6;
/// Brief dramatic freeze-frame + flash when rewind engages (real seconds).
const ENGAGE_DURATION: f32 = 0.14;
/// Comfortable "READY" lock-in hold (real seconds) so the player can get fingers onto Steer/Brake
/// before the car resumes at full speed, or tap "Rewind More" to go further back.
const RESUME_DURATION: f32 = 0.55;
/// Grace window after a crash finishes (e.g. drivable crash exit) during which Rewind stays offered.
const POST_CRASH_PROMPT_GRACE: f32 = 2.5;
/// Window right after a rewind completes during which "Rewind More" stays available to go further back.
const POST_REWIND_CHAIN_WINDOW: f32 = 3.5;

/// Snapshot of one detached road debris piece (panel or wheel).
#[derive(Clone)]
pub struct RoadDebrisSnapshot {
    pub body: bp_deform::parts::FreeBody,
    pub model: u64,
    pub file: u32,
    pub inverse: Mat3,
    pub skin: Option<(Vec<Vec3>, Vec<f32>)>,
    pub glass_mask: u8,
    pub wheel: bool,
}

/// Complete snapshot of the player vehicle and its visual/damage subsystems.
#[derive(Clone)]
pub struct PlayerSnapshot {
    pub sim: vehicle_sim::any_car::AnyCar,
    pub prev_pos: Vec3,
    pub prev_rot: Quat,
    pub prev_wheels: [(Vec3, f32, f32); 4],
    pub wheels: [(Vec3, f32, f32); 4],
    pub deform: Option<bp_deform::solve::DeformState>,
    pub skin_offsets: Vec<Vec3>,
    pub skin_scratch: Vec<f32>,
    pub glass_strength: [f32; 8],
    pub frozen: HashMap<usize, (Vec<Vec3>, Vec<f32>)>,
    pub vehicle_damage: vehicle_sim::vehicle_damage::DamageState,
    pub crash_timer: f32,
    pub crash_step: u64,
    pub speed_before_mph: f32,
    pub time_in_air: f32,
    pub air_spin: f32,
    pub seen_impact_step: u64,
    pub meter: Option<vehicle_sim::boost_meter::BoostMeter>,
    pub boost_fx: hud::logic::BoostFx,
    pub stunts: vehicle_sim::stunts::StuntDetector,
    pub boost_rotations: vehicle_sim::boost_rotations::BoostRotations,
    pub speedbreaker: vehicle_sim::speedbreaker::SpeedBreaker,
    pub lights_state: Option<lights::State>,
    pub brake_glow_heat: [f32; 4],
    pub drive_trail: VecDeque<(u64, Vec3, Vec3)>,
    pub reset_track: bp_ai::reset::PlayerResetTrack,
    pub under_section: Option<u16>,
    pub debris: Vec<RoadDebrisSnapshot>,
    pub fx_prev: Option<(Vec3, Mat3)>,
    pub car_contact: Option<(bp_runtime::EntityId, u64)>,
    pub crash_other: Option<bp_runtime::EntityId>,
    pub killer: Option<bp_runtime::EntityId>,
}

/// Snapshot of camera rig & the actual pose rendered on this frame.
#[derive(Clone)]
pub struct CameraSnapshot {
    pub rendered_pose: Option<CameraPose>,
    pub cam_pose: Option<CameraPose>,
    pub cam_prev: Option<CameraPose>,
    pub chase: bp_camera::ChaseCamera,
    pub bumper: bp_camera::bumper::BumperCamera,
    pub cycler: bp_camera::camera_cycle::CameraCycler,
}

/// One full world/vehicle/VFX point in time.
#[derive(Clone)]
pub struct RewindFrame {
    pub sim_step: u64,
    pub sim_time: f32,
    pub crashing: bool,
    pub max_deformation: f32,
    pub detached_wheels: u8,
    pub detached_parts: u8,
    pub smashed_glass: u8,
    pub cracked_glass: u8,
    pub upright: bool,
    pub grounded: bool,
    pub player: PlayerSnapshot,
    pub camera: CameraSnapshot,
    pub skids: skids::SkidMarks,
    pub glass_debris: Option<glass::DebrisSnapshot>,
    pub glass_fx: Option<fx::GlassFxSnapshot>,
    pub dust_fx: Option<fx::DustFxSnapshot>,
    pub bounce_fx: Option<fx::DustFxSnapshot>,
    pub car_fx: Option<fx::CarFxSnapshot>,
    pub sparks: sparks::SparkFxSnapshot,
    pub props: Option<bp_runtime::props::PropSnapshot>,
    pub traffic: Option<traffic::TrafficSnapshot>,
    pub world: bp_runtime::World,
}

/// Visual shader/HUD envelope driven by the rewind controller.
#[derive(Debug, Clone, Copy, Default)]
pub struct RewindVisuals {
    /// Overall cinematic rewind effect strength (0 = off, 1 = full).
    pub intensity: f32,
    /// Running animation clock (seconds) for scanlines / shimmer.
    pub phase: f32,
    /// Shutter flash intensity (0..1) on engage and resume.
    pub flash: f32,
    /// Normalized playback rate (0..1) for aberration & motion feel.
    pub speed_norm: f32,
}

/// Lock-free audio telemetry sent to `audio::Audio::set_rewind`.
#[derive(Debug, Clone, Copy, Default)]
pub struct RewindAudioState {
    pub active: bool,
    /// Reverse playback speed multiplier (0.0 during freeze/ready hold, ~0.6..1.8 while scrubbing).
    pub speed: f32,
    /// 0.0 at start of rewind -> 1.0 at completion.
    pub progress: f32,
    /// Rising-edge trigger for the tape-engage click/whoosh.
    pub engaged_edge: bool,
    /// Rising-edge trigger for the time-lock snap when resuming normal driving.
    pub resumed_edge: bool,
}

/// HUD data for rendering the Rewind prompt button and active timeline overlay.
#[derive(Debug, Clone, Copy)]
pub struct RewindHudState {
    /// Show the interactive on-screen REWIND button (on crash).
    pub show_button: bool,
    /// Show the compact "<< REWIND MORE" button (during READY hold or briefly after resuming)
    /// so the player can immediately rewind further back if they need more room to dodge.
    pub show_more_button: bool,
    /// Pulse clock for the glowing button & chevrons.
    pub pulse: f32,
    /// Rewind is currently executing (Engaging / Rewinding / Resuming).
    pub active: bool,
    /// True during the final "READY" lock-in before control returns.
    pub ready_hold: bool,
    /// 0.0 = at crash end, 1.0 = arrived at safe pre-crash target.
    pub progress: f32,
    /// Position of the crash impact along the timeline bar (0 = target/left, 1 = start/right).
    pub crash_marker: f32,
    /// Current playhead position along the timeline bar (1 = start/right -> 0 = target/left).
    pub playhead: f32,
    /// Remaining rewind seconds (display hint).
    pub sim_seconds_back: f32,
}

/// State machine phase.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Phase {
    Idle,
    Engaging {
        elapsed: f32,
        start_cursor: f32,
        target_idx: usize,
        crash_idx: usize,
    },
    Rewinding {
        cursor: f32,
        start_cursor: f32,
        target_idx: usize,
        crash_idx: usize,
        elapsed: f32,
        speed_ratio: f32,
    },
    Resuming {
        elapsed: f32,
        target_idx: usize,
        crash_idx: usize,
        start_cursor: f32,
    },
}

/// Zero-copy step result returned by `RewindController::update`.
#[derive(Debug, Clone, Copy)]
pub enum RewindStep {
    /// Normal gameplay; not rewinding.
    Inactive,
    /// Scrub smoothly between `frames[lo]` and `frames[hi]` at fraction `alpha` in 0..1.
    Scrub {
        lo: usize,
        hi: usize,
        alpha: f32,
        camera_pose: Option<CameraPose>,
    },
    /// Rewind completed! Call `RewindController::finish_at(target_idx)` to restore exact state.
    Finished {
        target_idx: usize,
        camera_pose: Option<CameraPose>,
    },
}

pub struct RewindController {
    frames: VecDeque<RewindFrame>,
    phase: Phase,
    /// Index in `frames` where the active/most-recent crash began.
    crash_start_idx: Option<usize>,
    /// True while the player is currently crashing.
    in_crash: bool,
    /// Keeps the Rewind button available for a brief window after a crash ends (e.g. drivable crash exit).
    grace_timer: f32,
    /// Keeps "<< REWIND MORE" available briefly right after a rewind finishes so the player can chain further back.
    post_rewind_timer: f32,
    /// Running animation time (seconds).
    clock: f32,
    /// Pre-computed Gaussian-smoothed reassembly slow-motion weight per frame interval (0 = normal, 1 = bullet-time).
    reassembly_weights: Vec<f32>,
    /// Exponentially filtered playback time-scale (sim-seconds per real-second) for liquid-smooth speed changes.
    smoothed_sim_speed: f32,
    /// Smoothed camera pose across any crash-cam cuts during reverse playback.
    smoothed_cam: Option<CameraPose>,
    /// Pending one-shot audio triggers.
    engaged_edge: bool,
    resumed_edge: bool,
    /// Last step recorded to enforce `RECORD_STRIDE`.
    last_recorded_step: Option<u64>,
}

impl Default for RewindController {
    fn default() -> Self {
        Self::new()
    }
}

impl RewindController {
    pub fn new() -> Self {
        Self {
            frames: VecDeque::with_capacity(MAX_FRAMES),
            phase: Phase::Idle,
            crash_start_idx: None,
            in_crash: false,
            grace_timer: 0.0,
            post_rewind_timer: 0.0,
            clock: 0.0,
            reassembly_weights: Vec::new(),
            smoothed_sim_speed: 0.0,
            smoothed_cam: None,
            engaged_edge: false,
            resumed_edge: false,
            last_recorded_step: None,
        }
    }

    pub fn is_active(&self) -> bool {
        !matches!(self.phase, Phase::Idle)
    }

    /// Borrow a recorded snapshot by index (zero-copy for 60/120 fps bullet-time rendering).
    pub fn frame(&self, idx: usize) -> Option<&RewindFrame> {
        self.frames.get(idx)
    }

    /// Commit completion at `target_idx`: truncates the undone future crash frames and returns the exact target frame.
    pub fn finish_at(&mut self, target_idx: usize) -> Option<RewindFrame> {
        if self.frames.is_empty() {
            self.phase = Phase::Idle;
            return None;
        }
        let target_idx = target_idx.min(self.frames.len() - 1);
        self.frames.truncate(target_idx + 1);
        let target = self.frames[target_idx].clone();
        self.phase = Phase::Idle;
        self.in_crash = false;
        self.crash_start_idx = None;
        self.grace_timer = 0.0;
        self.post_rewind_timer = if target_idx >= MIN_HISTORY_TO_REWIND * 2 {
            POST_REWIND_CHAIN_WINDOW
        } else {
            0.0
        };
        self.smoothed_cam = None;
        self.reassembly_weights.clear();
        self.smoothed_sim_speed = 0.0;
        self.last_recorded_step = Some(target.sim_step);
        tracing::info!(
            "rewind complete: restored sim_step {} (undamaged, {:.0} mph)",
            target.sim_step,
            target.player.sim.lin_vel().length() / 0.44704
        );
        Some(target)
    }

    /// Build a Gaussian-smoothed bullet-time weight curve across `0..frames.len()` so speed
    /// glides smoothly into ultra-slow reassembly and back out with zero step-jumps or ping-ponging.
    fn build_reassembly_profile(&mut self, crash_idx: usize) {
        let n = self.frames.len();
        let mut raw = vec![0.0f32; n];
        for i in 0..n.saturating_sub(1) {
            let a = &self.frames[i];
            let b = &self.frames[i + 1];
            let deform_delta = (b.max_deformation - a.max_deformation).abs();
            let glass_delta = (b.smashed_glass as i32 - a.smashed_glass as i32).abs()
                + (b.cracked_glass as i32 - a.cracked_glass as i32).abs();
            let part_delta = (b.detached_wheels as i32 - a.detached_wheels as i32).abs()
                + (b.detached_parts as i32 - a.detached_parts as i32).abs();
            let direct = (deform_delta * 3.5
                + glass_delta as f32 * 0.85
                + part_delta as f32 * 0.90)
                .clamp(0.0, 1.0);
            raw[i] = direct;
        }
        // Always ensure at least a gentle cinematic slow-mo peak around `crash_idx` even on light impacts.
        if crash_idx < n {
            raw[crash_idx] = raw[crash_idx].max(0.75);
        }
        // Smooth with a wide Gaussian kernel (radius 24 frames, sigma 9.5) so speed ramps are silky C-infinity.
        let mut smooth = vec![0.0f32; n];
        const RADIUS: isize = 24;
        const SIGMA: f32 = 9.5;
        for i in 0..n {
            let mut best = raw[i];
            let lo = (i as isize - RADIUS).max(0) as usize;
            let hi = (i as isize + RADIUS).min(n as isize - 1) as usize;
            for j in lo..=hi {
                let r = raw[j];
                if r <= 0.001 {
                    continue;
                }
                let d = (i as f32 - j as f32) / SIGMA;
                let w = (-0.5 * d * d).exp();
                best = best.max(r * w);
            }
            smooth[i] = best.clamp(0.0, 1.0);
        }
        self.reassembly_weights = smooth;
        self.smoothed_sim_speed = 0.0;
    }

    /// True during the brief "READY" lock-in right before physics resumes (touch steer/brake are unlocked).
    pub fn is_ready_hold(&self) -> bool {
        matches!(self.phase, Phase::Resuming { .. })
    }

    pub fn can_trigger(&self) -> bool {
        match self.phase {
            Phase::Idle => self.frames.len() >= MIN_HISTORY_TO_REWIND,
            Phase::Resuming { target_idx, .. } => target_idx >= MIN_HISTORY_TO_REWIND,
            Phase::Engaging { .. } | Phase::Rewinding { .. } => false,
        }
    }

    /// True when the main on-screen REWIND button should be displayed (on crash + brief grace window).
    pub fn button_visible(&self) -> bool {
        matches!(self.phase, Phase::Idle)
            && self.frames.len() >= MIN_HISTORY_TO_REWIND
            && (self.in_crash || self.grace_timer > 0.0)
    }

    /// True when the compact "<< REWIND MORE" button should be offered (during READY hold or
    /// right after resuming) so the player can easily scrub further back to dodge a tight wall.
    pub fn more_button_visible(&self) -> bool {
        match self.phase {
            Phase::Resuming { target_idx, .. } => target_idx >= MIN_HISTORY_TO_REWIND,
            Phase::Idle => {
                !self.button_visible()
                    && self.post_rewind_timer > 0.0
                    && self.frames.len() >= MIN_HISTORY_TO_REWIND * 2
            }
            Phase::Engaging { .. } | Phase::Rewinding { .. } => false,
        }
    }

    /// Should we capture a snapshot on `sim_step`?
    /// During crashes / active impact (`high_res`), records every 60 Hz physics tick (`stride = 1`)
    /// so metal crumpling, wheel detachment, and glass shattering rewind at full fidelity.
    pub fn should_record(&self, sim_step: u64, high_res: bool) -> bool {
        if self.is_active() {
            return false;
        }
        let stride = if high_res { 1 } else { RECORD_STRIDE };
        match self.last_recorded_step {
            None => true,
            Some(prev) => sim_step >= prev.saturating_add(stride),
        }
    }

    /// Push a newly captured snapshot into the rolling ring buffer.
    pub fn record(&mut self, frame: RewindFrame) {
        if self.is_active() {
            return;
        }
        self.last_recorded_step = Some(frame.sim_step);
        let now_crashing = frame.crashing;
        if self.frames.len() == MAX_FRAMES {
            self.frames.pop_front();
            if let Some(idx) = &mut self.crash_start_idx {
                if *idx > 0 {
                    *idx -= 1;
                }
            }
        }
        let pushed_idx = self.frames.len();
        if now_crashing && !self.in_crash {
            // Rising edge of a crash: mark the exact moment the crash began!
            self.crash_start_idx = Some(pushed_idx);
            self.grace_timer = POST_CRASH_PROMPT_GRACE;
        } else if now_crashing {
            self.grace_timer = POST_CRASH_PROMPT_GRACE;
        }
        self.in_crash = now_crashing;
        self.frames.push_back(frame);
    }

    /// Notify controller of a crash or heavy wreck even if detected outside `DropCar::step`
    /// (e.g. body-box impact or crash-cam fallback).
    pub fn notify_crash(&mut self) {
        if self.is_active() {
            return;
        }
        if !self.in_crash {
            self.crash_start_idx = Some(self.frames.len().saturating_sub(1));
        }
        self.in_crash = true;
        self.grace_timer = POST_CRASH_PROMPT_GRACE;
    }

    /// Clear recorded history (e.g. after a hard teleport / race start).
    pub fn clear(&mut self) {
        self.frames.clear();
        self.phase = Phase::Idle;
        self.crash_start_idx = None;
        self.in_crash = false;
        self.grace_timer = 0.0;
        self.post_rewind_timer = 0.0;
        self.smoothed_cam = None;
        self.last_recorded_step = None;
    }

    /// Pick the ideal safe, upright, grounded pre-collision snapshot index with speed-scaled
    /// dodge runway. Uses deformation *relative* to the pre-crash baseline so a minor prior dent
    /// never collapses the rewind target right next to the wall.
    fn choose_target(&self, crash_idx: usize) -> usize {
        // Estimate approach speed just before the crash to give fast cars extra dodge runway.
        let sample_idx = crash_idx.saturating_sub(4).min(self.frames.len().saturating_sub(1));
        let speed_mph = self
            .frames
            .get(sample_idx)
            .map_or(80.0, |f| f.player.sim.lin_vel().length() / 0.44704);
        let lead_secs = if speed_mph >= 130.0 {
            PRE_CRASH_LEAD_HIGH_SPEED_SECS
        } else if speed_mph <= 60.0 {
            PRE_CRASH_LEAD_LOW_SPEED_SECS
        } else {
            let t = (speed_mph - 60.0) / 70.0;
            PRE_CRASH_LEAD_LOW_SPEED_SECS
                + (PRE_CRASH_LEAD_BASE_SECS - PRE_CRASH_LEAD_LOW_SPEED_SECS) * t
        };

        let lead_frames = (lead_secs * RECORD_HZ).round() as usize;
        let min_lead_frames = (2.0 * RECORD_HZ).round() as usize;
        let ideal = crash_idx.saturating_sub(lead_frames);
        let latest_allowed = crash_idx.saturating_sub(min_lead_frames).max(ideal);
        let earliest = ideal.saturating_sub(30);

        // Baseline deformation before the crash so pre-existing dents don't disqualify clean frames.
        let baseline_deform = (earliest..=latest_allowed)
            .filter_map(|i| self.frames.get(i))
            .filter(|f| !f.crashing)
            .map(|f| f.max_deformation)
            .fold(f32::INFINITY, f32::min);
        let max_allowed_deform = if baseline_deform.is_finite() {
            baseline_deform + 0.025
        } else {
            0.05
        };

        let is_safe = |f: &RewindFrame| {
            !f.crashing
                && f.upright
                && f.max_deformation <= max_allowed_deform
                && !f.player.vehicle_damage.wrecked
        };

        // 1. Prefer right at `ideal` if safe & grounded.
        if let Some(f) = self.frames.get(ideal) {
            if is_safe(f) && f.grounded {
                return ideal;
            }
        }
        // 2. Search slightly earlier than `ideal` first (gives even more room to dodge!).
        for i in (earliest..=ideal).rev() {
            if let Some(f) = self.frames.get(i) {
                if is_safe(f) && f.grounded {
                    return i;
                }
            }
        }
        // 3. Search between `ideal` and `latest_allowed` (still >= 2.0 s before impact!).
        for i in ideal..=latest_allowed {
            if let Some(f) = self.frames.get(i) {
                if is_safe(f) && f.grounded {
                    return i;
                }
            }
        }
        // 4. Relax grounded requirement (e.g. player jumped before crashing) while staying well before impact.
        for i in (earliest..=latest_allowed).rev() {
            if let Some(f) = self.frames.get(i) {
                if is_safe(f) {
                    return i;
                }
            }
        }
        // 5. Never fall back right next to the wall: prefer `ideal` (or oldest non-crashing before it).
        for i in (0..=latest_allowed).rev() {
            if let Some(f) = self.frames.get(i) {
                if !f.crashing {
                    return i;
                }
            }
        }
        ideal.min(self.frames.len().saturating_sub(1))
    }

    /// Activate Forza-style time rewind (or chain further back if called during READY or right
    /// after a rewind)! Returns true if rewind began.
    pub fn trigger(&mut self) -> bool {
        if !self.can_trigger() {
            return false;
        }
        let chain_frames = (CHAIN_REWIND_SECS * RECORD_HZ).round() as usize;
        // Chaining directly out of READY hold: truncate the undone crash and scrub further back!
        if let Phase::Resuming { target_idx, .. } = self.phase {
            if target_idx < MIN_HISTORY_TO_REWIND {
                return false;
            }
            self.frames.truncate(target_idx + 1);
            let start_idx = self.frames.len() - 1;
            let new_target = start_idx.saturating_sub(chain_frames);
            self.phase = Phase::Rewinding {
                cursor: start_idx as f32,
                start_cursor: start_idx as f32,
                target_idx: new_target,
                crash_idx: start_idx,
                elapsed: 0.0,
                speed_ratio: 0.0,
            };
            self.build_reassembly_profile(start_idx);
            self.engaged_edge = true;
            self.resumed_edge = false;
            tracing::info!(
                "rewind chained from READY: scrubbing further back {} -> {}",
                start_idx,
                new_target
            );
            return true;
        }

        let start_idx = self.frames.len() - 1;
        let chaining_idle = !self.in_crash && self.grace_timer <= 0.0 && self.post_rewind_timer > 0.0;
        let (crash_idx, target_idx) = if chaining_idle {
            let new_target = start_idx.saturating_sub(chain_frames);
            (start_idx, new_target)
        } else {
            let crash_idx = self
                .crash_start_idx
                .unwrap_or(start_idx)
                .min(start_idx);
            (crash_idx, self.choose_target(crash_idx))
        };
        let target_idx = if start_idx <= target_idx {
            let fallback = start_idx.saturating_sub(chain_frames);
            if fallback == start_idx {
                return false;
            }
            fallback
        } else {
            target_idx
        };
        self.phase = Phase::Engaging {
            elapsed: 0.0,
            start_cursor: start_idx as f32,
            target_idx,
            crash_idx,
        };
        self.build_reassembly_profile(crash_idx);
        self.smoothed_cam = self
            .frames
            .get(start_idx)
            .and_then(|f| f.camera.rendered_pose.or(f.camera.cam_pose));
        self.engaged_edge = true;
        self.resumed_edge = false;
        tracing::info!(
            "rewind triggered: {} frames buffered, scrubbing from {} back to {} (crash at {})",
            self.frames.len(),
            start_idx,
            target_idx,
            crash_idx
        );
        true
    }

    /// Advance the rewind state machine by real frame delta `dt` seconds.
    pub fn update(&mut self, dt: f32) -> RewindStep {
        let dt = dt.clamp(0.0, 0.05);
        self.clock += dt;

        match self.phase {
            Phase::Idle => {
                if !self.in_crash && self.grace_timer > 0.0 {
                    self.grace_timer = (self.grace_timer - dt).max(0.0);
                    if self.grace_timer <= 0.0 {
                        self.crash_start_idx = None;
                    }
                }
                if self.post_rewind_timer > 0.0 {
                    self.post_rewind_timer = (self.post_rewind_timer - dt).max(0.0);
                }
                RewindStep::Inactive
            }
            Phase::Engaging {
                mut elapsed,
                start_cursor,
                target_idx,
                crash_idx,
            } => {
                elapsed += dt;
                if elapsed >= ENGAGE_DURATION {
                    self.phase = Phase::Rewinding {
                        cursor: start_cursor,
                        start_cursor,
                        target_idx,
                        crash_idx,
                        elapsed: 0.0,
                        speed_ratio: 0.0,
                    };
                } else {
                    self.phase = Phase::Engaging {
                        elapsed,
                        start_cursor,
                        target_idx,
                        crash_idx,
                    };
                }
                let idx = (start_cursor as usize).min(self.frames.len() - 1);
                let cam = self.compute_rewind_camera(start_cursor, start_cursor, target_idx, dt, 0.2);
                RewindStep::Scrub {
                    lo: idx,
                    hi: idx,
                    alpha: 1.0,
                    camera_pose: cam,
                }
            }
            Phase::Rewinding {
                mut cursor,
                start_cursor,
                target_idx,
                crash_idx,
                mut elapsed,
                ..
            } => {
                elapsed += dt;
                let remaining = (cursor - target_idx as f32).max(0.0);
                let cur_lo = (cursor.floor() as usize).min(self.frames.len().saturating_sub(1));
                let cur_hi = (cur_lo + 1).min(self.frames.len().saturating_sub(1));
                let frac = (cursor - cur_lo as f32).clamp(0.0, 1.0);

                // Smoothly interpolate the pre-computed Gaussian bullet-time weight (0 = normal, 1 = peak reassembly).
                let w_lo = self.reassembly_weights.get(cur_lo).copied().unwrap_or(0.0);
                let w_hi = self.reassembly_weights.get(cur_hi).copied().unwrap_or(w_lo);
                let bullet_w = w_lo + (w_hi - w_lo) * frac;

                // Check direct damage delta on this exact interval so even a single-frame wall crunch
                // glides luxuriously slowly across ~0.7–1.2 seconds!
                let f_lo = &self.frames[cur_lo];
                let f_hi = &self.frames[cur_hi];
                let direct_reassembly = (f_hi.max_deformation - f_lo.max_deformation).abs() > 0.008
                    || f_hi.smashed_glass != f_lo.smashed_glass
                    || f_hi.cracked_glass != f_lo.cracked_glass
                    || f_hi.detached_wheels != f_lo.detached_wheels
                    || f_hi.detached_parts != f_lo.detached_parts;

                // Compute smooth target simulation speed (sim-seconds per real-second):
                // - Normal driving portions: ~0.95x real-time
                // - Approaching/leaving impact (shards & wheels flying): ~0.22x slow-motion
                // - Peak reassembly (metal un-crumpling, wheels bolting on, glass healing): ~0.045x..0.09x bullet-time!
                let ease_in = smoothstep((elapsed / 0.30).clamp(0.0, 1.0));
                let ease_out = 0.25 + 0.75 * smoothstep((remaining / 24.0).clamp(0.0, 1.0));
                // Exponential mapping between 1.0x (bullet_w=0) and 0.065x (bullet_w=1) gives a super natural curve!
                let curve_sim_speed = 0.98 * (0.068f32).powf(bullet_w);
                let mut target_sim_speed = (curve_sim_speed * ease_in * ease_out).max(0.045);

                // Measure the actual physical duration of this recorded interval (handles mixed 60 Hz / 30 Hz cleanly!).
                let sim_dt = ((f_hi.sim_step.saturating_sub(f_lo.sim_step)).max(1) as f32) / 60.0;
                if direct_reassembly {
                    // Guarantee every active reassembly interval takes a lush ~0.55–0.85 s in real time
                    // (capped so `sim_dt / target_sim_speed >= 0.55 s` for big impacts).
                    let min_real_secs = 0.58f32;
                    let max_sim_speed = sim_dt / min_real_secs;
                    target_sim_speed = target_sim_speed.min(max_sim_speed.max(0.025));
                }

                // Liquid-smooth exponential slew filter on speed (zero jerks, zero ping-ponging!).
                let slew = 1.0 - (-dt * 7.5).exp();
                if self.smoothed_sim_speed <= 1e-4 {
                    self.smoothed_sim_speed = target_sim_speed * 0.35;
                }
                self.smoothed_sim_speed += (target_sim_speed - self.smoothed_sim_speed) * slew;
                let sim_speed = self.smoothed_sim_speed.max(0.022);

                // Advance cursor smoothly in physical simulation time (handles 60 Hz & 30 Hz intervals seamlessly!).
                let delta_frames = (dt * sim_speed) / sim_dt.max(1.0 / 120.0);
                // Cap per-render-frame jump to <= 0.75 frame so even a single frame hitch never skips reassembly.
                cursor = (cursor - delta_frames.min(0.75)).max(target_idx as f32);

                if cursor <= target_idx as f32 + 0.001 {
                    self.phase = Phase::Resuming {
                        elapsed: 0.0,
                        target_idx,
                        crash_idx,
                        start_cursor,
                    };
                    self.resumed_edge = true;
                    let cam = self.compute_rewind_camera(
                        target_idx as f32,
                        start_cursor,
                        target_idx,
                        dt,
                        0.2,
                    );
                    return RewindStep::Scrub {
                        lo: target_idx,
                        hi: target_idx,
                        alpha: 1.0,
                        camera_pose: cam,
                    };
                }

                self.phase = Phase::Rewinding {
                    cursor,
                    start_cursor,
                    target_idx,
                    crash_idx,
                    elapsed,
                    speed_ratio: sim_speed,
                };
                let lo = (cursor.floor() as usize).min(self.frames.len() - 1);
                let hi = (lo + 1).min(self.frames.len() - 1);
                let alpha = (cursor - lo as f32).clamp(0.0, 1.0);
                let cam = self.compute_rewind_camera(cursor, start_cursor, target_idx, dt, sim_speed);
                RewindStep::Scrub {
                    lo,
                    hi,
                    alpha,
                    camera_pose: cam,
                }
            }
            Phase::Resuming {
                mut elapsed,
                target_idx,
                crash_idx,
                start_cursor,
            } => {
                elapsed += dt;
                if elapsed >= RESUME_DURATION {
                    let target_idx = target_idx.min(self.frames.len().saturating_sub(1));
                    let cam = self.frames[target_idx]
                        .camera
                        .cam_pose
                        .or(self.frames[target_idx].camera.rendered_pose);
                    return RewindStep::Finished {
                        target_idx,
                        camera_pose: cam,
                    };
                }
                self.phase = Phase::Resuming {
                    elapsed,
                    target_idx,
                    crash_idx,
                    start_cursor,
                };
                let cam = self.compute_rewind_camera(
                    target_idx as f32,
                    start_cursor,
                    target_idx,
                    dt,
                    0.0,
                );
                RewindStep::Scrub {
                    lo: target_idx,
                    hi: target_idx,
                    alpha: 1.0,
                    camera_pose: cam,
                }
            }
        }
    }

    /// Compute the smooth cinematic camera pose during reverse playback, gliding from crash
    /// angles seamlessly back behind the car before resuming control.
    fn compute_rewind_camera(
        &mut self,
        cursor: f32,
        start_cursor: f32,
        target_idx: usize,
        dt: f32,
        speed_ratio: f32,
    ) -> Option<CameraPose> {
        let lo = (cursor.floor() as usize).min(self.frames.len() - 1);
        let hi = (lo + 1).min(self.frames.len() - 1);
        let alpha = (cursor - lo as f32).clamp(0.0, 1.0);

        let pose_a = self.frames[lo]
            .camera
            .rendered_pose
            .or(self.frames[lo].camera.cam_pose);
        let pose_b = self.frames[hi]
            .camera
            .rendered_pose
            .or(self.frames[hi].camera.cam_pose);

        let mut raw = match (pose_a, pose_b) {
            (Some(a), Some(b)) => {
                // Only directly lerp across continuous frames; cuts are handled by `smoothed_cam`.
                if a.frame.t.distance(b.frame.t) < 8.0 {
                    blend_camera(a, b, alpha)
                } else if alpha < 0.5 {
                    a
                } else {
                    b
                }
            }
            (Some(a), None) => a,
            (None, Some(b)) => b,
            (None, None) => return None,
        };

        // Keep the reassembling car squarely framed in view while keeping the recorded wall-safe eye position.
        let car_pos = self.frames[lo]
            .player
            .sim
            .pos()
            .lerp(self.frames[hi].player.sim.pos(), alpha);
        let focus = car_pos + Vec3::Y * 0.65;
        let to_car = focus - raw.frame.t;
        if to_car.length_squared() > 1.0 {
            let z = to_car.normalize();
            let x = Vec3::Y.cross(z).normalize_or(Vec3::X);
            let y = z.cross(x).normalize_or(Vec3::Y);
            let aimed = CameraPose {
                frame: Frame {
                    r: Mat3::from_cols(x, y, z),
                    t: raw.frame.t,
                },
                fov_deg: raw.fov_deg,
            };
            // Blend aim gently onto the car so crash-cam shots never look away during reassembly.
            raw = blend_camera(raw, aimed, 0.55);
        }

        // Smoothly glide into the exact target driving camera over the final 35% of the rewind
        // so returning control to the player feels natural with zero camera snap.
        let span = (start_cursor - target_idx as f32).max(1.0);
        let progress = ((start_cursor - cursor) / span).clamp(0.0, 1.0);
        if let Some(target_cam) = self
            .frames
            .get(target_idx)
            .and_then(|f| f.camera.cam_pose.or(f.camera.rendered_pose))
        {
            let align = smoothstep(((progress - 0.65) / 0.35).clamp(0.0, 1.0));
            if align > 0.0 {
                raw = blend_camera(raw, target_cam, align);
            }
        }

        // Smooth across any recorded crash-camera cuts.
        let smoothed = match self.smoothed_cam {
            Some(prev) => {
                let jump = prev.frame.t.distance(raw.frame.t);
                // Fast tight tracking normally; smooth glide if a crash-cam cut jumped the eye.
                let rate = if jump > 2.5 { 10.0 } else { 24.0 };
                let k = 1.0 - (-dt * rate).exp();
                blend_camera(prev, raw, k.clamp(0.0, 1.0))
            }
            None => raw,
        };
        self.smoothed_cam = Some(smoothed);

        // Subtle Forza-style cinematic FOV pulse + gentle Dutch roll while scrubbing backwards.
        let env = (speed_ratio / 1.2).clamp(0.0, 1.0) * (1.0 - smoothstep(((progress - 0.85) / 0.15).clamp(0.0, 1.0)));
        let mut out = smoothed;
        out.fov_deg = (out.fov_deg + 4.5 * env).clamp(40.0, 115.0);
        let roll_rad = (self.clock * 2.4).sin() * 0.018 * env;
        if roll_rad.abs() > 1e-5 {
            let roll = Mat3::from_rotation_z(roll_rad);
            out.frame.r = out.frame.r * roll;
        }
        Some(out)
    }

    /// Post-FX shader uniform parameters for the current frame.
    pub fn visuals(&self) -> RewindVisuals {
        match self.phase {
            Phase::Idle => RewindVisuals::default(),
            Phase::Engaging { elapsed, .. } => {
                let t = (elapsed / ENGAGE_DURATION).clamp(0.0, 1.0);
                // Sharp shutter flash peaking early then settling into rewind look.
                let flash = (1.0 - t).powi(2) * 0.75;
                RewindVisuals {
                    intensity: smoothstep(t),
                    phase: self.clock,
                    flash,
                    speed_norm: 0.25 * t,
                }
            }
            Phase::Rewinding {
                cursor,
                start_cursor,
                target_idx,
                speed_ratio,
                ..
            } => {
                let span = (start_cursor - target_idx as f32).max(1.0);
                let progress = ((start_cursor - cursor) / span).clamp(0.0, 1.0);
                let tail = 1.0 - 0.15 * smoothstep(((progress - 0.85) / 0.15).clamp(0.0, 1.0));
                RewindVisuals {
                    intensity: tail,
                    phase: self.clock,
                    flash: 0.0,
                    speed_norm: (speed_ratio / 1.4).clamp(0.15, 1.0),
                }
            }
            Phase::Resuming { elapsed, .. } => {
                let t = (elapsed / RESUME_DURATION).clamp(0.0, 1.0);
                // Crisp time-lock flash at the start of Resuming, fading cleanly back to normal!
                let flash = (1.0 - (t * 2.4).min(1.0)).powi(2) * 0.65;
                RewindVisuals {
                    intensity: (1.0 - smoothstep(t)) * 0.85,
                    phase: self.clock,
                    flash,
                    speed_norm: 0.0,
                }
            }
        }
    }

    /// Audio playback state (consumes one-shot engage/resume edges).
    pub fn take_audio_state(&mut self) -> RewindAudioState {
        let engaged_edge = std::mem::take(&mut self.engaged_edge);
        let resumed_edge = std::mem::take(&mut self.resumed_edge);
        match self.phase {
            Phase::Idle => RewindAudioState {
                active: false,
                speed: 0.0,
                progress: 0.0,
                engaged_edge,
                resumed_edge,
            },
            Phase::Engaging { .. } => RewindAudioState {
                active: true,
                speed: 0.15,
                progress: 0.0,
                engaged_edge,
                resumed_edge,
            },
            Phase::Rewinding {
                cursor,
                start_cursor,
                target_idx,
                speed_ratio,
                ..
            } => {
                let span = (start_cursor - target_idx as f32).max(1.0);
                let progress = ((start_cursor - cursor) / span).clamp(0.0, 1.0);
                RewindAudioState {
                    active: true,
                    speed: speed_ratio,
                    progress,
                    engaged_edge,
                    resumed_edge,
                }
            }
            Phase::Resuming { .. } => RewindAudioState {
                active: true,
                speed: 0.0,
                progress: 1.0,
                engaged_edge,
                resumed_edge,
            },
        }
    }

    /// HUD overlay state for rendering the Rewind prompt button and scrubbing timeline.
    pub fn hud_state(&self) -> RewindHudState {
        let show_more_button = self.more_button_visible();
        match self.phase {
            Phase::Idle => RewindHudState {
                show_button: self.button_visible(),
                show_more_button,
                pulse: self.clock,
                active: false,
                ready_hold: false,
                progress: 0.0,
                crash_marker: 0.5,
                playhead: 1.0,
                sim_seconds_back: 0.0,
            },
            Phase::Engaging {
                start_cursor,
                target_idx,
                crash_idx,
                ..
            } => {
                let span = (start_cursor - target_idx as f32).max(1.0);
                let crash_marker = ((crash_idx as f32 - target_idx as f32) / span).clamp(0.0, 1.0);
                RewindHudState {
                    show_button: false,
                    show_more_button: false,
                    pulse: self.clock,
                    active: true,
                    ready_hold: false,
                    progress: 0.0,
                    crash_marker,
                    playhead: 1.0,
                    sim_seconds_back: 0.0,
                }
            }
            Phase::Rewinding {
                cursor,
                start_cursor,
                target_idx,
                crash_idx,
                ..
            } => {
                let span = (start_cursor - target_idx as f32).max(1.0);
                let progress = ((start_cursor - cursor) / span).clamp(0.0, 1.0);
                let crash_marker = ((crash_idx as f32 - target_idx as f32) / span).clamp(0.0, 1.0);
                RewindHudState {
                    show_button: false,
                    show_more_button: false,
                    pulse: self.clock,
                    active: true,
                    ready_hold: false,
                    progress,
                    crash_marker,
                    playhead: (1.0 - progress).clamp(0.0, 1.0),
                    sim_seconds_back: (start_cursor - cursor) / RECORD_HZ,
                }
            }
            Phase::Resuming {
                start_cursor,
                target_idx,
                crash_idx,
                ..
            } => {
                let span = (start_cursor - target_idx as f32).max(1.0);
                let crash_marker = ((crash_idx as f32 - target_idx as f32) / span).clamp(0.0, 1.0);
                RewindHudState {
                    show_button: false,
                    show_more_button,
                    pulse: self.clock,
                    active: true,
                    ready_hold: true,
                    progress: 1.0,
                    crash_marker,
                    playhead: 0.0,
                    sim_seconds_back: span / RECORD_HZ,
                }
            }
        }
    }
}

/// Interpolate a `CameraPose` between `a` and `b` by `t` in 0..1.
pub fn blend_camera(a: CameraPose, b: CameraPose, t: f32) -> CameraPose {
    let t = t.clamp(0.0, 1.0);
    CameraPose {
        frame: slerp_frame(&a.frame, &b.frame, t),
        fov_deg: a.fov_deg + (b.fov_deg - a.fov_deg) * t,
    }
}

/// Interpolate a `FreeBody` pose (position + rotation) smoothly between two snapshots.
pub fn blend_free_body(
    a: &bp_deform::parts::FreeBody,
    b: &bp_deform::parts::FreeBody,
    t: f32,
) -> bp_deform::parts::FreeBody {
    let t = t.clamp(0.0, 1.0);
    let mut out = if t < 0.5 { a.clone() } else { b.clone() };
    out.pos = a.pos.lerp(b.pos, t);
    let qa = Quat::from_mat3(&a.rot).normalize();
    let qb = Quat::from_mat3(&b.rot).normalize();
    out.rot = Mat3::from_quat(qa.slerp(qb, t));
    out
}

fn smoothstep(t: f32) -> f32 {
    let t = t.clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn dummy_frame(step: u64, crashing: bool, deform: f32) -> RewindFrame {
        let sim = vehicle_sim::any_car::AnyCar::Legacy(Box::new(vehicle_sim::Sim::new(
            vehicle_sim::Params::placeholder(),
            Vec::new(),
            Vec3::new(0.0, 1.0, step as f32),
        )));
        let cam = CameraPose {
            frame: Frame {
                r: Mat3::IDENTITY,
                t: Vec3::new(0.0, 2.5, step as f32 - 5.0),
            },
            fov_deg: 75.0,
        };
        let sparks_sys = bp_spark::SparkSystem::new(
            std::array::from_fn(|_| bp_spark::SparkParams::default()),
            1,
        );
        RewindFrame {
            sim_step: step,
            sim_time: step as f32 / 60.0,
            crashing,
            max_deformation: deform,
            detached_wheels: 0,
            detached_parts: 0,
            smashed_glass: if crashing { 1 } else { 0 },
            cracked_glass: 0,
            upright: true,
            grounded: true,
            player: PlayerSnapshot {
                sim,
                prev_pos: Vec3::new(0.0, 1.0, step as f32),
                prev_rot: Quat::IDENTITY,
                prev_wheels: [(Vec3::ZERO, 0.0, 0.0); 4],
                wheels: [(Vec3::ZERO, 0.0, 0.0); 4],
                deform: None,
                skin_offsets: Vec::new(),
                skin_scratch: Vec::new(),
                glass_strength: [0.0; 8],
                frozen: HashMap::new(),
                vehicle_damage: vehicle_sim::vehicle_damage::DamageState::default(),
                crash_timer: if crashing { 3.5 } else { 0.0 },
                crash_step: if crashing { 120 } else { 0 },
                speed_before_mph: 100.0,
                time_in_air: 0.0,
                air_spin: 0.0,
                seen_impact_step: 0,
                meter: None,
                boost_fx: hud::logic::BoostFx::default(),
                stunts: vehicle_sim::stunts::StuntDetector::default(),
                boost_rotations: vehicle_sim::boost_rotations::BoostRotations::default(),
                speedbreaker: vehicle_sim::speedbreaker::SpeedBreaker::default(),
                lights_state: None,
                brake_glow_heat: [0.0; 4],
                drive_trail: VecDeque::new(),
                reset_track: bp_ai::reset::PlayerResetTrack::default(),
                under_section: None,
                debris: Vec::new(),
                fx_prev: None,
                car_contact: None,
                crash_other: None,
                killer: None,
            },
            camera: CameraSnapshot {
                rendered_pose: Some(cam),
                cam_pose: Some(cam),
                cam_prev: Some(cam),
                chase: bp_camera::ChaseCamera::new(bp_camera::ChaseParams::placeholder()),
                bumper: bp_camera::bumper::BumperCamera::new(
                    bp_camera::bumper::BumperParams::placeholder(),
                ),
                cycler: bp_camera::camera_cycle::CameraCycler::default(),
            },
            skids: skids::SkidMarks::new(),
            glass_debris: None,
            glass_fx: None,
            dust_fx: None,
            bounce_fx: None,
            car_fx: None,
            sparks: sparks::SparkFxSnapshot::from_parts(sparks_sys, None, bp_spark::JumpFx::default()),
            props: None,
            traffic: None,
            world: bp_runtime::World::default(),
        }
    }

    #[test]
    fn rewind_scrubs_back_to_undamaged_pre_crash_frame_and_truncates_crash() {
        let mut ctrl = RewindController::new();
        // Record 100 clean frames (step 0..200)
        for i in 0..100u64 {
            ctrl.record(dummy_frame(i * 2, false, 0.0));
        }
        assert!(!ctrl.button_visible());
        // Record 40 crashing frames with deformation (step 200..280)
        for i in 100..140u64 {
            ctrl.record(dummy_frame(i * 2, true, 0.45));
        }
        assert!(ctrl.button_visible());
        assert!(ctrl.trigger());
        assert!(ctrl.is_active());

        let mut last_step = u64::MAX;
        let mut finished = None;
        for _ in 0..1200 {
            match ctrl.update(1.0 / 60.0) {
                RewindStep::Scrub { lo, .. } => {
                    let s = ctrl.frame(lo).unwrap().sim_step;
                    assert!(s <= last_step, "rewind must move monotonically backwards");
                    last_step = s;
                }
                RewindStep::Finished { target_idx, .. } => {
                    finished = ctrl.finish_at(target_idx);
                    break;
                }
                RewindStep::Inactive => panic!("unexpected inactive"),
            }
        }
        let target = finished.expect("rewind should complete cleanly");
        assert!(!target.crashing, "restored frame must not be crashing");
        assert_eq!(target.max_deformation, 0.0, "restored frame must be undamaged");
        assert!(target.sim_step < 200, "restored frame must precede crash step 200 (got {})", target.sim_step);
        assert!(!ctrl.is_active());
        assert!(!ctrl.button_visible());
        // Future crash frames were truncated from the ring buffer
        assert_eq!(ctrl.frames.back().unwrap().sim_step, target.sim_step);
    }

    #[test]
    fn prior_minor_dent_still_rewinds_full_dodge_runway_and_allows_chaining() {
        let mut ctrl = RewindController::new();
        // Record 220 frames (7.3s) where the car already had a minor 0.08m bumper dent from earlier.
        for i in 0..220u64 {
            ctrl.record(dummy_frame(i * 2, false, 0.08));
        }
        // Crash into a wall at frame 220 (step 440) -> deformation jumps to 0.55m
        for i in 220..260u64 {
            ctrl.record(dummy_frame(i * 2, true, 0.55));
        }
        assert!(ctrl.trigger());

        // Advance until READY hold so we can verify both target distance AND chaining!
        let mut first_target_step = None;
        for _ in 0..1200 {
            let step = match ctrl.update(1.0 / 60.0) {
                RewindStep::Scrub { lo, .. } => ctrl.frame(lo).unwrap().sim_step,
                RewindStep::Finished { target_idx, .. } => {
                    let t = ctrl.finish_at(target_idx).unwrap();
                    first_target_step = Some(t.sim_step);
                    break;
                }
                RewindStep::Inactive => panic!("unexpected inactive"),
            };
            if ctrl.is_ready_hold() {
                first_target_step = Some(step);
                break;
            }
        }
        let step1 = first_target_step.expect("reached READY hold");
        // Must rewind at least 2.0 full seconds (>= 120 sim steps) before crash step 440, NOT 438!
        assert!(
            step1 <= 440 - 120,
            "expected at least 2s before crash (step <= 320), got step {step1}"
        );
        // Now chain REWIND MORE directly from READY to go even further back!
        assert!(ctrl.more_button_visible());
        assert!(ctrl.trigger());
        let mut second_target = None;
        for _ in 0..1200 {
            if let RewindStep::Finished { target_idx, .. } = ctrl.update(1.0 / 60.0) {
                second_target = ctrl.finish_at(target_idx);
                break;
            }
        }
        let target2 = second_target.expect("chained rewind should complete");
        assert!(
            target2.sim_step < step1.saturating_sub(60),
            "chained rewind should jump >1s further back: {} -> {}",
            step1,
            target2.sim_step
        );
    }

    #[test]
    fn ring_buffer_stays_bounded_and_adjusts_crash_index() {
        let mut ctrl = RewindController::new();
        for i in 0..(MAX_FRAMES as u64 + 50) {
            ctrl.record(dummy_frame(i * 2, i >= MAX_FRAMES as u64 + 20, 0.0));
        }
        assert_eq!(ctrl.frames.len(), MAX_FRAMES);
        assert!(ctrl.crash_start_idx.unwrap() < MAX_FRAMES);
    }
}
