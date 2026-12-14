//! The crash slow motion: `BrnDirector::Camera::ImpactSlomoController` and the tracked car's
//! linear-velocity journal it reads.
//!
//! Source (C++ root `D:/recomp/b5-decomp/src/GameSource`):
//! - `Director/Camera/Behaviours/BehaviourBystanderCamImpactControllers.cpp:56-58` the burst,
//!   cool-down and in-burst scale constants; `:109` `ImpactSlomoController::Update` @0x82227230.
//! - `Director/Camera/Behaviours/BehaviourBystanderCamImpactControllers.h:69-82` the class and its
//!   `Construct()` (cool-down seeded to FLT_MAX, so the first qualifying impact starts at once).
//! - `Director/Arbitrator/States/BrnArbStateCrashing.cpp:379-416` `ApplySlomoAndShake`: the four
//!   suppression gates and the call. It runs only from the ACTIVE arm (`:797`, `:1008`).
//! - `Director/Utils/BrnDirectorDataJournal.h:51-100` `DataJournal<T,N>` (`SetAll`, `SetCurrent`,
//!   `GetPrevious(int)`), instantiated for `Vector3, 8` in `Director/Utils/BrnDirectorVector3Journal8.cpp`.
//! - `Director/Utils/BrnDirectorVehicleTracker.cpp:169-181` the tracker pushes the journal every frame
//!   (seeded with `SetAll` on the first frame), before the arbitrator reads it.
//!
//! The controller's one output is the sim time scale it writes to `Camera::mEffects.mfSimTimeScale`
//! (`+0x104` on the camera). BrnMainDirector publishes that to the sim timer
//! (`Director/BrnMainDirector.cpp:3727-3750`, floor `KF_MINIMUM_SIM_TIME_SCALE` 0.005 at `:156`).

use crate::crash::CrashType;
use glam::Vec3;
use crate::{Frame, Rng, Shake, ShakeParams, DEG_TO_RAD};

/// `DataJournal<rw::math::vpu::Vector3, 8>`: the tracker's 8-frame history ring.
pub const JOURNAL_LEN: usize = 8;

/// `KF_SLOMO_DURATION` (flt_82CDAD34, cpp:56): length of one burst, seconds.
pub const SLOMO_DURATION: f32 = 2.0;
/// `KF_MIN_TIME_BETWEEN_SLOMOS` (flt_82CDAD30, cpp:57): cool-down between bursts, seconds.
pub const MIN_TIME_BETWEEN_SLOMOS: f32 = 2.0;
/// `KF_SLOMO_TIME_SCALE` (flt_8200177C, cpp:58): the sim-time scale inside a burst.
pub const SLOMO_TIME_SCALE: f32 = 0.2857143;
/// `KF_REAL_TIME_SCALE` (flt_82001C98, cpp:59): normal real time.
pub const REAL_TIME_SCALE: f32 = 1.0;
/// `KF_MIN_AIR_HEIGHT_M` (cpp:60, flt_82001C98): the car must be more than this clear of the ground.
pub const MIN_AIR_HEIGHT_M: f32 = 1.0;
/// `KF_MIN_VELOCITY_SQUARED_MPS` (cpp:70-74): 30 MPH squared, in (m/s)^2. Kept as the C++ literal;
/// `(30 * 0.447039992)^2 == 179.860275`.
pub const MIN_VELOCITY_SQUARED_MPS: f32 = 179.860_275;

/// `DataJournal<Vector3, 8>` (BrnDirectorDataJournal.h). Entry `[0]` is the newest sample, `[1]` the one
/// before it. `SetAll` seeds every slot and marks the ring full. `SetCurrent` steps the write cursor
/// back one slot and saturates the live count at `JOURNAL_LEN`.
#[derive(Debug, Clone, Copy)]
pub struct VelocityJournal {
    entries: [Vec3; JOURNAL_LEN],
    write_index: usize,
    size: usize,
}

impl Default for VelocityJournal {
    fn default() -> Self {
        Self::new()
    }
}

impl VelocityJournal {
    /// `DataJournal::Construct` (BrnDirectorDataJournal.h:~40): empty, cursor at 0.
    pub const fn new() -> Self {
        VelocityJournal { entries: [Vec3::ZERO; JOURNAL_LEN], write_index: 0, size: 0 }
    }

    /// `SetAll` (BrnDirectorDataJournal.h:51): every slot = `v`, cursor 0, full.
    pub fn set_all(&mut self, v: Vec3) {
        self.entries = [v; JOURNAL_LEN];
        self.write_index = 0;
        self.size = JOURNAL_LEN;
    }

    /// `SetCurrent` (BrnDirectorDataJournal.h:63): push `v` as the new `[0]`.
    pub fn set_current(&mut self, v: Vec3) {
        self.write_index = (self.write_index + JOURNAL_LEN - 1) % JOURNAL_LEN;
        self.entries[self.write_index] = v;
        if self.size < JOURNAL_LEN {
            self.size += 1;
        }
    }

    /// Live entry count (`GetSize`, saturating at `JOURNAL_LEN`).
    pub fn len(&self) -> usize {
        self.size
    }

    pub fn is_empty(&self) -> bool {
        self.size == 0
    }

    /// `operator[](i)`: the sample `i` frames back. Asserts the index is live.
    pub fn get(&self, i: usize) -> Vec3 {
        debug_assert!(i < self.size, "liIndex < miSize");
        self.entries[(self.write_index + i) % JOURNAL_LEN]
    }

    /// `GetCurrent()`: `[0]`.
    pub fn current(&self) -> Vec3 {
        self.get(0)
    }

    /// `GetPrevious(0)` (BrnDirectorDataJournal.h:90): `[1]`. Needs at least two live samples.
    pub fn previous(&self) -> Vec3 {
        debug_assert!(self.size >= 2, "miSize-1 > 0");
        self.get(1)
    }
}

/// `BrnPhysics::Vehicle::AboveGroundTestResult` as the entry test reads it: `mbValid` (`0x1E8` on the
/// player record) and `mfVerticalDistance` (`0x1E0`). See BrnDirectorAllVehicleData.h:214-267 and
/// BehaviourBystanderCamImpactControllers.cpp:90-101.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GroundTest {
    pub valid: bool,
    pub vertical_distance: f32,
}

impl GroundTest {
    /// No ground result at all: the car counts as airborne.
    pub const NO_GROUND: GroundTest = GroundTest { valid: false, vertical_distance: 0.0 };

    /// A ground hit at `distance` metres below the car, or no hit (`None`).
    pub fn from_distance(distance: Option<f32>) -> Self {
        match distance {
            Some(d) => GroundTest { valid: true, vertical_distance: d },
            None => Self::NO_GROUND,
        }
    }
}

/// What `ApplySlomoAndShake` hands the controller each frame.
#[derive(Debug, Clone, Copy)]
pub struct SlomoFrame {
    /// The tracked car's linear velocity this frame (m/s). It is pushed into the journal every frame
    /// whether or not the controller runs, as `VehicleTracker::Update` does.
    pub velocity: Vec3,
    /// This frame's real time step (`ArbStateSharedInfo::mfTimestep`, +0x5C).
    pub dt: f32,
    /// The car's above-ground test this frame.
    pub ground: GroundTest,
    /// Whether `ApplySlomoAndShake` runs this frame: the crash is in its ACTIVE state and did not change
    /// state (BrnArbStateCrashing.cpp:1000-1008).
    pub active: bool,
    /// `VehicleTracker::GetCrashType()` (BrnArbStateCrashing.cpp:369-400).
    pub crash_type: CrashType,
    /// The selected moment is the hard stop (`lbHardStopMoment`).
    pub hard_stop: bool,
    /// The event mode owns the sim clock: `meEventType` 0 or 3, or `mbImpactTimeActive` (cpp:400-404).
    pub event_owns_timing: bool,
}

/// The controller's answer for one frame.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct SlomoStep {
    /// The sim time scale written to the camera this frame. `None` means the camera's scale is left
    /// as the take set it: the `Construct` path, or a hard stop on an ordinary crash (`lbDontSetRealTime`).
    pub time_scale: Option<f32>,
    /// `IsFirstFrameOfSlomo()`: true only on the frame a burst starts.
    pub first_frame_of_slomo: bool,
}

/// `BrnDirector::Camera::ImpactSlomoController` (BehaviourBystanderCamImpactControllers.h:69).
/// Fields in the C++ order: `mfTimeSinceLastSlomo` +0x00, `mfTimeInSlomo` +0x04, `mbFirstFrameOfSlomo` +0x08.
#[derive(Debug, Clone)]
pub struct ImpactSlomoController {
    journal: VelocityJournal,
    /// Set until the first sample is pushed: the tracker's `mbFirstFrame`, which seeds the journal with `SetAll`.
    first_sample: bool,
    time_since_last_slomo: f32,
    time_in_slomo: f32,
    first_frame_of_slomo: bool,
}

impl Default for ImpactSlomoController {
    fn default() -> Self {
        Self::new()
    }
}

impl ImpactSlomoController {
    /// A fresh controller, already constructed (see `construct`).
    pub fn new() -> Self {
        let mut c = ImpactSlomoController {
            journal: VelocityJournal::new(),
            first_sample: true,
            time_since_last_slomo: 0.0,
            time_in_slomo: 0.0,
            first_frame_of_slomo: false,
        };
        c.construct();
        c
    }

    /// `Construct()` (BehaviourBystanderCamImpactControllers.h:75-79): no burst, cool-down already expired
    /// (`FLT_MAX`). Called at each crash's PREPARING arm (BrnArbStateCrashing.cpp:787) and on every
    /// suppressed frame (cpp:406). The journal is not touched.
    pub fn construct(&mut self) {
        self.time_since_last_slomo = f32::MAX;
        self.time_in_slomo = 0.0;
        self.first_frame_of_slomo = false;
    }

    /// Advance one frame. Push the velocity sample first, then run the state machine when `active`.
    /// Call every frame the crash is live; `active` marks the frames `ApplySlomoAndShake` would run.
    pub fn update(&mut self, f: &SlomoFrame) -> SlomoStep {
        // VehicleTracker::Update (BrnDirectorVehicleTracker.cpp:169-181): seed on the first frame, else push.
        if self.first_sample {
            self.journal.set_all(f.velocity);
            self.first_sample = false;
        } else {
            self.journal.set_current(f.velocity);
        }

        if !f.active {
            // ApplySlomoAndShake is not reached: the controller does not run and its latch holds.
            return SlomoStep { time_scale: None, first_frame_of_slomo: self.first_frame_of_slomo };
        }

        // BrnArbStateCrashing.cpp:400-406: a suppressed frame only resets the controller.
        // lbSuppressSlomo = hard stop on a band other than NORMAL; LOW never slows; the event gates.
        let suppressed = f.event_owns_timing
            || f.crash_type == CrashType::Low
            || (f.hard_stop && f.crash_type != CrashType::Normal);
        if suppressed {
            self.construct();
            return SlomoStep { time_scale: None, first_frame_of_slomo: false };
        }

        // BrnArbStateCrashing.cpp:375 lbDontSetRealTime: a hard stop on an ordinary crash keeps the
        // take's scale and does not restore real time itself.
        let dont_set_real_time = f.hard_stop && f.crash_type == CrashType::Normal;

        // Cpp:109 ImpactSlomoController::Update.
        self.first_frame_of_slomo = false;
        let mut time_scale = None;

        if self.time_in_slomo <= 0.0 {
            // not currently in a burst
            let should_do_slomo = self.entry_test(f.ground);
            if self.time_since_last_slomo >= MIN_TIME_BETWEEN_SLOMOS && should_do_slomo {
                // enter: the scale is applied in the same frame (no ramp)
                self.time_in_slomo += f.dt;
                time_scale = Some(SLOMO_TIME_SCALE);
                self.first_frame_of_slomo = true;
            } else if !dont_set_real_time {
                time_scale = Some(REAL_TIME_SCALE);
            }
            self.time_since_last_slomo += f.dt;
        } else if self.time_in_slomo < SLOMO_DURATION {
            // sustaining the burst
            self.time_in_slomo += f.dt;
            time_scale = Some(SLOMO_TIME_SCALE);
        } else {
            // the burst has expired
            self.time_in_slomo = 0.0;
            self.time_since_last_slomo = 0.0;
            if !dont_set_real_time {
                time_scale = Some(REAL_TIME_SCALE);
            }
        }

        SlomoStep { time_scale, first_frame_of_slomo: self.first_frame_of_slomo }
    }

    /// The burst's entry predicate (cpp:117-150): fast enough (|v|^2 > 30 MPH^2), the vertical velocity
    /// flipping from rising (`GetPrevious(0).y > 0`) to falling (`current.y < 0`), and airborne. Airborne
    /// means no valid ground result, or the ground more than `MIN_AIR_HEIGHT_M` below.
    fn entry_test(&self, ground: GroundTest) -> bool {
        let current = self.journal.current();
        let previous = self.journal.previous();
        if !(current.length_squared() > MIN_VELOCITY_SQUARED_MPS) {
            return false;
        }
        if !(previous.y > 0.0 && current.y < 0.0) {
            return false;
        }
        if !ground.valid {
            return true;
        }
        ground.vertical_distance > MIN_AIR_HEIGHT_M
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: f32 = 1.0 / 60.0;

    fn frame(velocity: Vec3, ground: GroundTest) -> SlomoFrame {
        SlomoFrame {
            velocity,
            dt: DT,
            ground,
            active: true,
            crash_type: CrashType::Normal,
            hard_stop: false,
            event_owns_timing: false,
        }
    }

    /// A downward flip at `speed` m/s: rising last frame, falling this frame. Feeds the journal the
    /// rising sample first, so the controller sees a previous sample with `y > 0`.
    fn flip(ctl: &mut ImpactSlomoController, speed: f32, ground: GroundTest) -> SlomoStep {
        ctl.update(&frame(Vec3::new(0.0, 20.0, 0.0), ground));
        ctl.update(&frame(Vec3::new(0.0, -speed, 0.0), ground))
    }

    const AIR: GroundTest = GroundTest::NO_GROUND;

    #[test]
    fn velocity_journal_matches_the_datajournal_ring() {
        let mut j = VelocityJournal::new();
        assert!(j.is_empty());
        j.set_all(Vec3::X);
        assert_eq!(j.len(), JOURNAL_LEN);
        assert_eq!(j.previous(), Vec3::X);
        j.set_current(Vec3::Y);
        assert_eq!(j.current(), Vec3::Y);
        assert_eq!(j.previous(), Vec3::X, "[1] is the sample before the newest");
        assert_eq!(j.get(2), Vec3::X);
        for _ in 0..(JOURNAL_LEN * 2) {
            j.set_current(Vec3::Z);
        }
        assert_eq!(j.len(), JOURNAL_LEN, "the live count saturates");
        assert_eq!(j.get(JOURNAL_LEN - 1), Vec3::Z);
    }

    #[test]
    fn the_30_mph_gate_is_on_squared_metres_per_second() {
        // 30 MPH in m/s, squared, matches the constant to the C++ precision
        let mps = 30.0 * 0.447_039_992_f32;
        assert!((mps * mps - MIN_VELOCITY_SQUARED_MPS).abs() < 0.01);
    }

    #[test]
    fn entry_starts_a_burst_at_the_speed_threshold_on_a_downward_flip_in_the_air() {
        // just above 30 MPH (sqrt(179.860275) ~ 13.4112 m/s): 13.42 m/s gives 180.10 > 179.86
        let mut ctl = ImpactSlomoController::new();
        let step = flip(&mut ctl, 13.42, AIR);
        assert_eq!(step.time_scale, Some(SLOMO_TIME_SCALE));
        assert!(step.first_frame_of_slomo, "the burst's first frame");
    }

    #[test]
    fn no_slomo_just_below_the_speed_threshold() {
        // 13.40 m/s gives 179.56 < 179.86: the gate fails, and real time is written instead
        let mut ctl = ImpactSlomoController::new();
        let step = flip(&mut ctl, 13.40, AIR);
        assert_eq!(step.time_scale, Some(REAL_TIME_SCALE));
        assert!(!step.first_frame_of_slomo);
    }

    #[test]
    fn no_slomo_without_a_downward_flip() {
        let mut ctl = ImpactSlomoController::new();
        ctl.update(&frame(Vec3::new(0.0, -20.0, 0.0), AIR));
        let step = ctl.update(&frame(Vec3::new(0.0, -20.0, 0.0), AIR));
        assert_eq!(step.time_scale, Some(REAL_TIME_SCALE), "falling, then falling again: no flip");
        // a rising flip (y goes from falling to rising) is not the trigger either
        let mut ctl = ImpactSlomoController::new();
        ctl.update(&frame(Vec3::new(0.0, -20.0, 0.0), AIR));
        let step = ctl.update(&frame(Vec3::new(0.0, 20.0, 0.0), AIR));
        assert_eq!(step.time_scale, Some(REAL_TIME_SCALE));
    }

    #[test]
    fn the_ground_test_decides_airborne() {
        // on the ground (valid, within 1 m): no burst
        let mut ctl = ImpactSlomoController::new();
        let low = GroundTest { valid: true, vertical_distance: 0.5 };
        assert_eq!(flip(&mut ctl, 20.0, low).time_scale, Some(REAL_TIME_SCALE));
        // more than 1 m clear: a burst
        let mut ctl = ImpactSlomoController::new();
        let high = GroundTest { valid: true, vertical_distance: 1.5 };
        assert_eq!(flip(&mut ctl, 20.0, high).time_scale, Some(SLOMO_TIME_SCALE));
        // exactly 1 m is not more than 1 m
        let mut ctl = ImpactSlomoController::new();
        let edge = GroundTest { valid: true, vertical_distance: 1.0 };
        assert_eq!(flip(&mut ctl, 20.0, edge).time_scale, Some(REAL_TIME_SCALE));
    }

    #[test]
    fn a_burst_holds_the_scale_for_two_seconds_then_restores_real_time() {
        let mut ctl = ImpactSlomoController::new();
        assert_eq!(flip(&mut ctl, 20.0, AIR).time_scale, Some(SLOMO_TIME_SCALE));
        // the entry frame already counted one step; count the frames that keep the burst
        let mut slomo_frames = 1;
        let mut elapsed = DT;
        let mut restored = None;
        for _ in 0..1000 {
            let step = ctl.update(&frame(Vec3::ZERO, AIR));
            match step.time_scale {
                Some(s) if s == SLOMO_TIME_SCALE => {
                    slomo_frames += 1;
                    elapsed += DT;
                }
                Some(s) => {
                    restored = Some(s);
                    break;
                }
                None => panic!("the burst always writes"),
            }
        }
        assert_eq!(restored, Some(REAL_TIME_SCALE), "the expired frame restores real time");
        // the burst runs until its own counter reaches 2.0 s: within one step of the duration
        assert!((elapsed - SLOMO_DURATION).abs() <= DT, "elapsed {elapsed}");
        assert!(slomo_frames >= 119 && slomo_frames <= 122, "frames {slomo_frames}");
    }

    #[test]
    fn the_scale_steps_straight_to_the_burst_value_with_no_ramp() {
        // ramp/duration: entry is an immediate step, not an interpolation
        let mut ctl = ImpactSlomoController::new();
        assert_eq!(flip(&mut ctl, 20.0, AIR).time_scale, Some(0.2857143));
        let next = ctl.update(&frame(Vec3::ZERO, AIR));
        assert_eq!(next.time_scale, Some(SLOMO_TIME_SCALE));
        assert!(!next.first_frame_of_slomo, "the latch lasts one frame");
    }

    #[test]
    fn the_cooldown_blocks_a_second_burst_until_two_seconds_have_passed() {
        let mut ctl = ImpactSlomoController::new();
        assert_eq!(flip(&mut ctl, 20.0, AIR).time_scale, Some(SLOMO_TIME_SCALE));
        // run the burst out: 2 s of sustain plus the expired frame
        let mut expired_at = 0;
        for i in 0..1000 {
            if ctl.update(&frame(Vec3::ZERO, AIR)).time_scale == Some(REAL_TIME_SCALE) {
                expired_at = i;
                break;
            }
        }
        assert!(expired_at > 100, "the burst lasted about 2 s");
        // an immediate second flip is inside the cool-down: no burst
        let again = flip(&mut ctl, 20.0, AIR);
        assert_eq!(again.time_scale, Some(REAL_TIME_SCALE), "cool-down still running");
        // after the cool-down (time_since_last counts the not-in-burst frames, incl. the two above)
        let mut started = false;
        for _ in 0..(3 * 60) {
            let step = flip(&mut ctl, 20.0, AIR);
            if step.time_scale == Some(SLOMO_TIME_SCALE) {
                started = true;
                break;
            }
        }
        assert!(started, "a later flip starts a burst once the cool-down has run out");
    }

    #[test]
    fn a_fresh_crash_can_start_a_burst_at_once() {
        // Construct seeds the cool-down at FLT_MAX, so the first qualifying impact is not held back
        let mut ctl = ImpactSlomoController::new();
        assert_eq!(flip(&mut ctl, 20.0, AIR).time_scale, Some(SLOMO_TIME_SCALE));
    }

    #[test]
    fn the_journal_is_fed_while_the_controller_is_inactive() {
        // the tracker pushes every frame; the flip that happens while the crash is not ACTIVE is consumed
        let mut ctl = ImpactSlomoController::new();
        ctl.update(&frame(Vec3::new(0.0, 20.0, 0.0), AIR));
        let inactive = SlomoFrame { active: false, ..frame(Vec3::new(0.0, -20.0, 0.0), AIR) };
        let step = ctl.update(&inactive);
        assert_eq!(step, SlomoStep { time_scale: None, first_frame_of_slomo: false });
        // the next active frame compares against that falling sample, so there is no flip and no burst
        let step = ctl.update(&frame(Vec3::new(0.0, -20.0, 0.0), AIR));
        assert_eq!(step.time_scale, Some(REAL_TIME_SCALE));
    }

    #[test]
    fn low_energy_and_event_gated_crashes_never_slow_down() {
        let mut ctl = ImpactSlomoController::new();
        let low = |v: Vec3| SlomoFrame { crash_type: CrashType::Low, ..frame(v, AIR) };
        ctl.update(&low(Vec3::new(0.0, 20.0, 0.0)));
        assert_eq!(ctl.update(&low(Vec3::new(0.0, -20.0, 0.0))).time_scale, None, "LOW never slows");

        let mut ctl = ImpactSlomoController::new();
        let gated = |v: Vec3| SlomoFrame { event_owns_timing: true, ..frame(v, AIR) };
        ctl.update(&gated(Vec3::new(0.0, 20.0, 0.0)));
        assert_eq!(ctl.update(&gated(Vec3::new(0.0, -20.0, 0.0))).time_scale, None, "an event that owns the sim clock is left alone");
    }

    #[test]
    fn hard_stop_suppression_depends_on_the_crash_band() {
        // a hard stop on HIGH energy is suppressed
        let mut ctl = ImpactSlomoController::new();
        let high = |v: Vec3| SlomoFrame { hard_stop: true, crash_type: CrashType::High, ..frame(v, AIR) };
        ctl.update(&high(Vec3::new(0.0, 20.0, 0.0)));
        assert_eq!(ctl.update(&high(Vec3::new(0.0, -20.0, 0.0))).time_scale, None, "hard stop on HIGH: suppressed");

        // a hard stop on NORMAL energy runs, but when no burst is running it writes nothing (no restore to 1.0)
        let mut ctl = ImpactSlomoController::new();
        let normal = |v: Vec3| SlomoFrame { hard_stop: true, ..frame(v, AIR) };
        ctl.update(&normal(Vec3::new(0.0, 20.0, 0.0)));
        assert_eq!(ctl.update(&normal(Vec3::new(0.0, -5.0, 0.0))).time_scale, None, "dont_set_real_time");
        // ...but a flip that starts a burst does write the burst scale
        ctl.update(&normal(Vec3::new(0.0, 20.0, 0.0)));
        assert_eq!(ctl.update(&normal(Vec3::new(0.0, -20.0, 0.0))).time_scale, Some(SLOMO_TIME_SCALE));
    }
}

// ------------------------------------------------------------------------------ impact shake

// `BrnDirector::Camera::ImpactShakeController::Update` @0x82243720
// (BehaviourBystanderCamImpactControllers.cpp:160-271; the class at .h:118-).
//
// The crash camera's impact shake. Each frame it turns the tracked car's hardest impact into a strength:
// scaled by 8e-8, damped below 30 mph, clamped to [0, 0.5], then faded out between 5 m and 80 m from the
// car (squared distance 25..6400), and clamped to [0, 1]. The strength is divided by the camera's zoom
// (1 / tan(fov/2)) and registered on the embedded CameraImpactEffect, which keeps the largest pending value.
// The shake then runs with the registered factor, and the factor eases back by 5% a frame.
//
// The shake's tunings are the stack block the console builds on each call (cpp:223-240): a
// CameraShake::Parameters {0.06, 0.0, 1.15, 0.11} plus decay 0.05, magnitude 15 and frequency scale 5.

const KF_IMPACT_FORCE_SCALE: f32 = 8.0e-8; // flt_82CDAD7C
const KF_SPEED_RANGE_MPH: f32 = 30.0; // flt_82CDAD78
const KF_FADE_NEAR_SQ: f32 = 25.0; // flt_82CDAD74
const KF_FADE_FAR_SQ: f32 = 6400.0; // flt_82CDAD70
const KF_MAX_IMPACT_STRENGTH: f32 = 0.5; // flt_82001DA0
const KF_SHAKE_DECAY: f32 = 0.05; // flt_820047C8
const KF_SHAKE_MAGNITUDE: f32 = 15.0; // flt_820047C4
const KF_SHAKE_FREQUENCY_SCALE: f32 = 5.0; // flt_8200426C

/// The `CameraShake::Parameters` the controller builds for itself (the `Construct()` seed defaults).
pub const IMPACT_SHAKE_PARAMS: ShakeParams = ShakeParams { xy_shake_deg: 0.06, z_shake_deg: 0.0, xy_wobble_deg: 1.15, wobble_centering: 0.11 };

/// What `ImpactShakeController::Update` reads from the tracked car, per frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImpactShakeInput {
    /// The car's `mfHardestImpact` this frame.
    pub hardest_impact: f32,
    /// The car's signed `mRaceCarState.mfSpeedMPH`.
    pub speed_mph: f32,
    /// The car's position (`mRaceCarState.mTransform.Pos()`).
    pub car_pos: Vec3,
}

/// `BrnDirector::Camera::ImpactShakeController` (`BehaviourBystanderCamImpactControllers.h:118`): the impact
/// factor on the embedded `CameraImpactEffect` and the shake state it drives.
#[derive(Debug, Clone, Default)]
pub struct ImpactShakeController {
    /// `CameraImpactEffect::mfImpactFactor`.
    impact_factor: f32,
    /// `CameraImpactEffect::mCameraShake`.
    shake: Shake,
}

impl ImpactShakeController {
    /// `Construct`: the impact factor and the shake's wobble are cleared.
    pub fn new() -> Self {
        Self::default()
    }

    /// The pending impact factor the shake is scaled by.
    pub fn impact_factor(&self) -> f32 {
        self.impact_factor
    }

    /// `CameraImpactEffect::RegisterImpact` (BrnCameraImpactEffectRegisterImpact.cpp:45-53): keep the largest.
    pub fn register_impact(&mut self, magnitude: f32) {
        debug_assert!(magnitude >= 0.0, "lfImpulseMagnitude >= 0.0f");
        if self.impact_factor - magnitude < 0.0 {
            self.impact_factor = magnitude;
        }
    }

    /// `Update` @0x82243720. `cam` is the camera transform the shake is applied to; `fov_deg` is `mfFOV`.
    pub fn update(&mut self, cam: &mut Frame, fov_deg: f32, dt: f32, rng: &mut Rng, input: &ImpactShakeInput) {
        // strength = 8e-8 * hardest impact, damped below 30 mph
        let mut strength = KF_IMPACT_FORCE_SCALE * input.hardest_impact;
        let abs_speed = input.speed_mph.abs();
        if abs_speed < KF_SPEED_RANGE_MPH {
            strength = (abs_speed / KF_SPEED_RANGE_MPH) * strength;
        }
        // clamp(strength, 0, 0.5)
        strength = strength.clamp(0.0, KF_MAX_IMPACT_STRENGTH);

        // distance fade (cpp:235-241): squared camera-to-car distance, 25..6400
        let dist_sq = (cam.t - input.car_pos).length_squared();
        if dist_sq > KF_FADE_NEAR_SQ {
            let clamped = dist_sq.min(KF_FADE_FAR_SQ);
            let fade = 1.0 - (clamped - KF_FADE_NEAR_SQ) / (KF_FADE_FAR_SQ - KF_FADE_NEAR_SQ);
            strength *= fade;
        }
        // clamp(strength, 0, 1)
        strength = strength.clamp(0.0, 1.0);

        // Utils::GetZoomFromFOVDegs = 1 / tan(fov * 0.5 deg)
        let zoom = 1.0 / (fov_deg * 0.5 * DEG_TO_RAD).tan();
        self.register_impact(strength / zoom);

        // The shake runs on the factor read before the decay.
        let factor = self.impact_factor;
        self.shake.update(cam, &IMPACT_SHAKE_PARAMS, rng, dt * KF_SHAKE_FREQUENCY_SCALE, factor * KF_SHAKE_MAGNITUDE);

        // Ease the factor back toward zero: f = -f * decay + f.
        self.impact_factor = -self.impact_factor * KF_SHAKE_DECAY + self.impact_factor;
    }
}

#[cfg(test)]
mod impact_shake_tests {
    use super::*;

    fn cam_at(pos: Vec3) -> Frame {
        Frame { r: glam::Mat3::IDENTITY, t: pos }
    }

    #[test]
    fn no_impact_leaves_the_factor_at_zero() {
        let mut c = ImpactShakeController::new();
        let mut rng = Rng::new(3);
        let input = ImpactShakeInput { hardest_impact: 0.0, speed_mph: 60.0, car_pos: Vec3::ZERO };
        let mut cam = cam_at(Vec3::new(0.0, 0.0, -5.0));
        c.update(&mut cam, 90.0, 1.0 / 60.0, &mut rng, &input);
        assert_eq!(c.impact_factor(), 0.0);
    }

    #[test]
    fn a_close_hard_impact_registers_and_then_decays_five_percent() {
        let mut c = ImpactShakeController::new();
        let mut rng = Rng::new(3);
        // strength = 8e-8 * 5e6 = 0.4 at >= 30 mph and zero distance (no fade); fov 90 gives zoom 1.
        let input = ImpactShakeInput { hardest_impact: 5.0e6, speed_mph: 60.0, car_pos: Vec3::ZERO };
        let mut cam = cam_at(Vec3::ZERO);
        c.update(&mut cam, 90.0, 1.0 / 60.0, &mut rng, &input);
        assert!((c.impact_factor() - 0.4 * 0.95).abs() < 1e-4, "factor {}", c.impact_factor());
    }

    #[test]
    fn low_speed_halves_the_strength_at_fifteen_mph() {
        let mut c = ImpactShakeController::new();
        let mut rng = Rng::new(3);
        let input = ImpactShakeInput { hardest_impact: 5.0e6, speed_mph: 15.0, car_pos: Vec3::ZERO };
        let mut cam = cam_at(Vec3::ZERO);
        c.update(&mut cam, 90.0, 1.0 / 60.0, &mut rng, &input);
        assert!((c.impact_factor() - 0.2 * 0.95).abs() < 1e-4, "factor {}", c.impact_factor());
    }

    #[test]
    fn the_fade_takes_the_strength_to_zero_at_eighty_metres() {
        let mut c = ImpactShakeController::new();
        let mut rng = Rng::new(3);
        // squared distance 6400 (80 m) is the far end of the fade: no strength at all.
        let input = ImpactShakeInput { hardest_impact: 5.0e6, speed_mph: 60.0, car_pos: Vec3::new(0.0, 0.0, 80.0) };
        let mut cam = cam_at(Vec3::ZERO);
        c.update(&mut cam, 90.0, 1.0 / 60.0, &mut rng, &input);
        assert_eq!(c.impact_factor(), 0.0);
    }

    #[test]
    fn register_keeps_the_largest_pending_impact() {
        let mut c = ImpactShakeController::new();
        c.register_impact(0.3);
        c.register_impact(0.1);
        assert!((c.impact_factor() - 0.3).abs() < 1e-6);
        c.register_impact(0.5);
        assert!((c.impact_factor() - 0.5).abs() < 1e-6);
    }
}
