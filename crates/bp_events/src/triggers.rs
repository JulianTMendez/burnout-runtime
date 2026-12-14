//! Event-start discovery in free drive: which [`EventStart`] light-trigger box the player is in,
//! when the junction banner is announced, and when the start gesture completes. Owner:
//! world-data track (agent 7). Reference: GameSource/GameState/GameStateModule_gSR_00.cpp and
//! TriggerQueryManager/BrnTriggerQueryManager.cpp.
//!
//! The retail chain, per frame (all reached from GameStateModule::PreWorldUpdate):
//! 1. TriggerQueryManager::PostWorldUpdate @0x82386BD8 re-derives "player in a traffic-light
//!    region" + the light trigger id from scratch every frame (owner-57 line-test results for the
//!    PLAYER car only). Here: a point test of the player's position against every start's
//!    light-trigger box (half extents = |mDimensions| * 0.5, Y rotation), first hit wins, which
//!    is exactly the PC stand-in FindLightTriggerContainingPoint in that file.
//! 2. CheckIfPlayerIsAtJunctionWithAnEvent @0x82390418 posts the arrival (action 201, the
//!    "hold accelerate + brake" banner) when in a region AND (`!mbAcceleratePressed` OR speed
//!    < 40 mph OR the player is in the event's special car OR an arrival was already posted).
//!    Leaving every region posts one departure. "Can enter" = no mode running and <= 30 mph and
//!    (special car event -> player is in that car).
//! 3. ShouldStartSnapRaceMode @0x82363700: the gesture is `accelerate > 0.25 && brake > 0.25`
//!    (ControllerInput::mbRaceModePressed, SetButtonPressed @0x823BA240), it must be HELD for
//!    0.35 s while in a light region, not crashing, at <= 30 mph and with no mode running; every
//!    bail re-arms the 0.35 s timer, success re-arms it too.
//! 4. StartModeAtLights @0x82396CF8: wrong car for a special-car event -> action 272 and NO start
//!    (the manager's `EventRequiresCar`), else the event starts.
//!
//! No post-event cooldown exists in that chain: the only gate is "no game mode running", and
//! since every bail (including "a mode is running") re-arms the timer, a fresh 0.35 s hold is
//! needed after returning to free drive. Reproduced by re-arming whenever ticks are skipped.
//!
//! [`crate::io::Controls::start_event`] is treated as an ALREADY COMPLETED gesture (a host /
//! debug start, the role the PC harness's direct StartModeAtLights call plays); it still has to
//! pass the region, speed and crash gates. Hosts should feed the analogue accelerate / brake axes
//! for the retail hold.
use crate::catalog::{Catalog, EventStart};
use crate::io::Frame;

/// ShouldStartSnapRaceMode @0x82363700: `mfSpeedMPH > 30.0f` bails (BrnGameStateModule.cpp:5196
/// region); CheckIfPlayerIsAtJunctionWithAnEvent's canEnter uses `<= 30.0f` (flt_82029F30).
pub const START_MAX_SPEED_MPH: f32 = 30.0;
/// SetButtonPressed @0x823BA454..0x823BA480: both analogue travels `> flt_82003F40 (0.25f)`.
pub const GESTURE_AXIS_THRESHOLD: f32 = 0.25;
/// ShouldStartSnapRaceMode: `mfSnapRaceStartHoldSeconds = 0.35f` on every re-arm.
pub const START_HOLD_SECONDS: f32 = 0.35;
/// CheckIfPlayerIsAtJunctionWithAnEvent @0x823907F0..0x8239086C: `mfSpeedMPH < 40.0f`
/// (flt_82004D0C) lets the banner show even with the throttle down.
pub const ANNOUNCE_MAX_SPEED_MPH: f32 = 40.0;
/// UNCERTAIN: `mbAcceleratePressed` is the HELD bit of the accelerate pad action
/// (BrnGameStateModuleIO.cpp:165, `mStatus004 & 1`); the analogue threshold that sets that bit
/// lives in the input layer and was not recovered. The gesture's 0.25 is reused.
pub const ACCELERATE_HELD_THRESHOLD: f32 = 0.25;

#[derive(Debug, Clone, Default)]
pub struct EventTriggers {
    /// Index into `Catalog::starts` of the box the player is in.
    current: Option<usize>,
    /// `mbAtJunctionWithEvent`: an arrival was posted for the region the player is still in.
    announced: bool,
    /// `mfSnapRaceStartHoldSeconds` elapsed so far (0 == armed).
    held: f32,
    last_tick: Option<u64>,
    can_enter: bool,
}

/// What the triggers saw this tick.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TriggerState {
    Outside,
    /// In a start box. `entered` is true on the tick the arrival is announced (retail action 201
    /// with `mbOnEntry`), which may be later than the tick the box was entered (throttle down at
    /// >= 40 mph suppresses it).
    Inside { start: usize, entered: bool },
    /// Left the box this tick (only after an announced arrival: the departure post).
    Left,
    /// The gesture completed in the box: start this event.
    Start { start: usize },
}

impl EventTriggers {
    pub fn reset(&mut self) {
        *self = Self::default();
    }
    pub fn current<'a>(&self, catalog: &'a Catalog) -> Option<&'a EventStart> {
        self.current.and_then(|i| catalog.starts.get(i))
    }
    /// `mbCanEnterEventAtJunction` / the action's `mbCanEnterEvent` for the current box.
    pub fn can_enter(&self) -> bool {
        self.current.is_some() && self.can_enter
    }
    /// Fraction of the 0.35 s gesture hold completed (HUD feedback).
    pub fn hold_progress(&self) -> f32 {
        (self.held / START_HOLD_SECONDS).clamp(0.0, 1.0)
    }

    pub fn update(&mut self, catalog: &Catalog, frame: &Frame) -> TriggerState {
        // A gap in ticks means the manager was not in free drive (a mode ran): the console
        // re-armed the hold on every one of those frames.
        if self.last_tick.is_some_and(|t| frame.tick != t.wrapping_add(1)) {
            self.held = 0.0;
        }
        self.last_tick = Some(frame.tick);

        let p = frame.player.position;
        let inside = catalog
            .starts
            .iter()
            .position(|s| s.trigger.contains(p) && catalog.event_for_junction(s.event_junction_id).is_some());
        self.current = inside;
        let Some(i) = inside else {
            self.held = 0.0;
            self.can_enter = false;
            return if std::mem::take(&mut self.announced) { TriggerState::Left } else { TriggerState::Outside };
        };

        let event = catalog.event_for_junction(catalog.starts[i].event_junction_id);
        let special = event.map_or(0, |e| e.special_car);
        let in_special_car = special != 0 && special == frame.player_vehicle;
        let speed = frame.player.speed_mph();
        let c = &frame.controls;
        // canEnter: no mode (we only run in free drive), <= 30 mph, unlocked (special car).
        self.can_enter = speed <= START_MAX_SPEED_MPH && (special == 0 || in_special_car);

        // The arrival gate.
        let show = c.accelerate <= ACCELERATE_HELD_THRESHOLD || speed < ANNOUNCE_MAX_SPEED_MPH || in_special_car;
        let entered = if show || self.announced { !std::mem::replace(&mut self.announced, true) } else { false };

        // The hold (ShouldStartSnapRaceMode). The special-car refusal happens after the hold, in
        // StartModeAtLights, so it is left to the manager.
        let gesture = c.accelerate > GESTURE_AXIS_THRESHOLD && c.brake > GESTURE_AXIS_THRESHOLD;
        let gated = !frame.player.crashing && !frame.player.wrecked && speed <= START_MAX_SPEED_MPH;
        if gated && c.start_event {
            self.held = 0.0;
            return TriggerState::Start { start: i };
        }
        if !gated || !gesture {
            self.held = 0.0;
        } else {
            self.held += frame.dt;
            if self.held >= START_HOLD_SECONDS {
                self.held = 0.0;
                return TriggerState::Start { start: i };
            }
        }
        if self.announced {
            TriggerState::Inside { start: i, entered }
        } else {
            TriggerState::Outside
        }
    }
}
