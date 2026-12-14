//! The camera-cycle control: which gameplay camera drives the view, chase (external) or bumper.
//!
//! Source (b5-decomp, `GameSource/Director/Arbitrator/`):
//! - `BrnDirectorArbitrator.cpp:110-141` `UpdateCameraCycleControl` @0x821F5D28: the hold / tap control.
//!   While the button is held the timer runs; the first frame it lands in (1.0, 2.0) it snaps to 2.0,
//!   flips the normal-camera selector and reports "changed". On release a tap (0 < t < 1) reports "cycle".
//! - `BrnDirectorArbitrator.cpp:281-294` the arbitrator feeds the cycle request into the current state, and
//!   sets `mbLookbackOverride` from the controller.
//! - `Arbitrator/States/BrnArbStateRoaming.cpp:349-353` the roaming state flips `mbUseGameplayExternal`
//!   on a cycle request, unless the lookback override owns the choice.
//! - `Arbitrator/BrnDirectorArbitratorSharedCameraContainer.cpp:146-153` `GetSelectedGameplayCamera`:
//!   external when `mbUseGameplayExternal && !mbLookbackOverride`, else the bumper.
//!
//! There is no near/far pair in the decomp: the two gameplay cameras are the external chase cam and the
//! bumper cam, and the cycle switches between them.

/// Which gameplay camera the frame shows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GameplayCamera {
    /// `BehaviourGameplayExternal` (the chase camera; `bp_camera::ChaseCamera`).
    Chase,
    /// `BehaviourGameplayBumper` (the in-car / rear view; `bp_camera::bumper::BumperCamera`).
    Bumper,
}

/// What `UpdateCameraCycleControl` reports for one frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct CycleEvents {
    /// `*a5`: a short tap released this frame, a request to cycle the camera.
    pub cycle_requested: bool,
    /// `*a6`: the held timer crossed the (1.0, 2.0) window this frame (the selector flipped).
    pub changed_this_frame: bool,
}

/// `Arbitrator::UpdateCameraCycleControl` and its three fields (`mfTimeCycleCameraHeld`,
/// `mbCycleNormalCamSelector`, `mbCameraCycleInitialised`).
#[derive(Debug, Clone, PartialEq)]
pub struct CameraCycleControl {
    /// `mfTimeCycleCameraHeld`: how long the cycle button has been held (seconds).
    held: f32,
    /// `mbCycleNormalCamSelector`: toggled each time the hold lands in the (1.0, 2.0) window.
    selector: bool,
}

impl Default for CameraCycleControl {
    fn default() -> Self {
        // Construct (BrnDirectorArbitrator.cpp:89-90): timer 0, selector false.
        CameraCycleControl { held: 0.0, selector: false }
    }
}

/// The window in which a held button flips the selector (cpp:122).
const HOLD_WINDOW_LO: f32 = 1.0;
const HOLD_WINDOW_HI: f32 = 2.0;
/// The timer's value once the window is crossed (cpp:125).
const HOLD_SNAP: f32 = 2.0;

impl CameraCycleControl {
    /// One frame of `UpdateCameraCycleControl`.
    pub fn update(&mut self, dt: f32, held_now: bool) -> CycleEvents {
        let mut ev = CycleEvents::default();
        let before = self.held;
        if held_now {
            let now = dt + self.held;
            self.held = now;
            if now > HOLD_WINDOW_LO && now < HOLD_WINDOW_HI {
                self.held = HOLD_SNAP;
                self.selector = !self.selector;
                ev.changed_this_frame = true;
            }
        } else {
            // a tap: released while the timer is in (0, 1)
            if before > 0.0 && before < HOLD_WINDOW_LO {
                ev.cycle_requested = true;
            }
            self.held = 0.0;
        }
        ev
    }

    /// The toggled selector (`mbCycleNormalCamSelector`). The decomp keeps it but no consumer reads it, so
    /// it is exposed for a slow-motion consumer rather than used for the camera choice.
    pub fn selector(&self) -> bool {
        self.selector
    }

    /// The timer, for a consumer that wants the hold length.
    pub fn held_time(&self) -> f32 {
        self.held
    }
}

/// The shared choice between the two gameplay cameras: `mbUseGameplayExternal`, `mbLookbackOverride` and the
/// pending cycle request the roaming state consumes.
#[derive(Debug, Clone, PartialEq)]
pub struct GameplayCameraSelect {
    /// `mbUseGameplayExternal` (`SharedCameraContainer` +0x00): starts true, the chase camera.
    use_external: bool,
    /// `mbLookbackOverride` (`SharedCameraContainer` +0x01): the rear view owns the choice.
    lookback_override: bool,
    /// `ShouldCycleCameraThisFrame()`: a request raised this frame, consumed by the roaming state.
    cycle_pending: bool,
}

impl Default for GameplayCameraSelect {
    fn default() -> Self {
        GameplayCameraSelect { use_external: true, lookback_override: false, cycle_pending: false }
    }
}

impl GameplayCameraSelect {
    /// `GetSelectedGameplayCamera`: the chase camera only when the external flag is set and no lookback.
    pub fn selected(&self) -> GameplayCamera {
        if self.use_external && !self.lookback_override {
            GameplayCamera::Chase
        } else {
            GameplayCamera::Bumper
        }
    }

    /// `Arbitrator::CycleNormalCamera` (BrnDirectorArbitrator.cpp:624): raise the cycle request.
    pub fn request_cycle(&mut self) {
        self.cycle_pending = true;
    }

    /// `mbLookbackOverride` as set this frame by the arbitrator (`mpControllerInfo[4]`).
    pub fn set_lookback_override(&mut self, on: bool) {
        self.lookback_override = on;
    }

    /// The roaming state's per-frame step (BrnArbStateRoaming.cpp:349-353): a pending request flips the
    /// external flag, unless the lookback override owns the choice. The request is consumed either way.
    pub fn apply_pending_cycle(&mut self) {
        if self.cycle_pending && !self.lookback_override {
            self.use_external = !self.use_external;
        }
        self.cycle_pending = false;
    }

    /// The raw `mbUseGameplayExternal` flag, before the lookback override is applied.
    pub fn use_external(&self) -> bool {
        self.use_external
    }
}

/// The whole camera-cycle path for the viewer: the hold/tap control plus the selection.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct CameraCycler {
    pub control: CameraCycleControl,
    pub select: GameplayCameraSelect,
}

impl CameraCycler {
    /// Advance one frame. `cycle_key_held` is the cycle button's state this frame; `lookback` is the rear-view
    /// request. Returns the gameplay camera to show this frame.
    pub fn step(&mut self, dt: f32, cycle_key_held: bool, lookback: bool) -> GameplayCamera {
        let ev = self.control.update(dt, cycle_key_held);
        self.select.set_lookback_override(lookback);
        if ev.cycle_requested {
            self.select.request_cycle();
        }
        self.select.apply_pending_cycle();
        self.select.selected()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FRAME: f32 = 1.0 / 60.0;

    #[test]
    fn a_quick_tap_requests_one_cycle_on_release() {
        let mut c = CameraCycler::default();
        assert_eq!(c.step(FRAME, true, false), GameplayCamera::Chase);
        let mut cycles = 0;
        for _ in 0..3 {
            c.step(FRAME, true, false);
        }
        // release: the tap time is in (0, 1) so this frame requests a cycle
        let before = c.control.held_time();
        assert!(before > 0.0 && before < 1.0);
        let ev = c.control.update(FRAME, false);
        assert!(ev.cycle_requested);
        cycles += ev.cycle_requested as u32;
        assert_eq!(cycles, 1);
    }

    #[test]
    fn a_tap_flips_the_chase_to_bumper_and_back() {
        let mut c = CameraCycler::default();
        // one press: held a few frames then released
        for _ in 0..3 {
            c.step(FRAME, true, false);
        }
        assert_eq!(c.step(FRAME, false, false), GameplayCamera::Bumper);
        // a second tap comes back to the chase camera
        for _ in 0..3 {
            c.step(FRAME, true, false);
        }
        assert_eq!(c.step(FRAME, false, false), GameplayCamera::Chase);
    }

    #[test]
    fn a_hold_crossing_one_second_flips_the_selector_once_and_is_not_a_tap() {
        let mut c = CameraCycler::default();
        let mut changed = 0;
        let mut cycled = 0;
        // hold for 1.5 s (90 frames)
        for _ in 0..90 {
            let ev = c.control.update(FRAME, true);
            changed += ev.changed_this_frame as u32;
            cycled += ev.cycle_requested as u32;
        }
        assert_eq!(changed, 1, "the selector flips once on entering (1, 2)");
        assert!(c.control.selector());
        // the snap sets 2.0 once; the held timer then keeps accumulating (no clamp in the decomp)
        assert!(c.control.held_time() > HOLD_SNAP);
        // the release of a long hold is not a tap
        let ev = c.control.update(FRAME, false);
        assert!(!ev.cycle_requested);
        assert_eq!(cycled, 0);
    }

    #[test]
    fn lookback_owns_the_choice_and_the_request_is_still_consumed() {
        let mut sel = GameplayCameraSelect::default();
        sel.set_lookback_override(true);
        assert_eq!(sel.selected(), GameplayCamera::Bumper);
        sel.request_cycle();
        sel.apply_pending_cycle();
        // the flag did not move while looking back
        assert!(sel.use_external());
        sel.set_lookback_override(false);
        assert_eq!(sel.selected(), GameplayCamera::Chase);
        // a stale request is gone, so a later apply does nothing
        sel.apply_pending_cycle();
        assert!(sel.use_external());
    }

    #[test]
    fn the_request_flips_the_external_flag_once_per_request() {
        let mut sel = GameplayCameraSelect::default();
        sel.request_cycle();
        sel.apply_pending_cycle();
        assert!(!sel.use_external());
        assert_eq!(sel.selected(), GameplayCamera::Bumper);
        sel.apply_pending_cycle();
        assert!(!sel.use_external(), "no request, no flip");
    }
}
