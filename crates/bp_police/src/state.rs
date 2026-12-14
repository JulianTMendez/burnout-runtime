//! The pursuit state machine.
//!
//! MW has no single state enum for this. `AIPursuit` keeps `mPursuitStatus` (`IAI.h:144-151`:
//! PS_INITIAL_CHASE, PS_BACKUP_REQUESTED, PS_COOL_DOWN, PS_BUSTED, PS_EVADED) and derives the
//! "in sight" flag and the evade meter from `mTimeSinceAnyCopSawPerp`. This file maps MW onto
//! [`PursuitState`] as follows (all SRC lines are `AI/Common/AIPursuit.cpp` unless noted):
//!
//! | State      | MW equivalent                                                              |
//! |------------|----------------------------------------------------------------------------|
//! | Idle       | No `AIPursuit` exists.                                                     |
//! | Detected   | `PS_INITIAL_CHASE` set up, no cop has looked yet. DESIGN: ends on the first sighting or after 1 s. |
//! | Active     | `PS_INITIAL_CHASE` and seen within the last 0.29 s (the meter threshold, `:2068`). |
//! | Evading    | `PS_INITIAL_CHASE` but unseen for more than 0.29 s. The pursuit meter drops (`:2068-2069`). The chase continues, and the perp is "in sight" for the bust until 7 s (`:2000`). |
//! | Searching  | `PS_COOL_DOWN` (`:2040`, entered after 7 s unseen and the 2.5 s dwell, `:2038`) while a live unit is within `full_engagement_radius` of the last known position. DESIGN: 1 s hold so it does not flap. |
//! | Cooldown   | `PS_COOL_DOWN` with no live unit near the last known position.              |
//! | Escaped    | `PS_EVADED` (`:2060`): the evade level reaches 1.0, `sum / evadetimeout`. |
//! | Busted     | `PS_BUSTED` (`:1942`).                                                     |
//!
//! Transitions, as MW does them:
//! - Sight returns during `Evading`: back to `Active` at once.
//! - Sight returns during `Searching` or `Cooldown`: `PS_COOL_DOWN` only ends after the 2.5 s dwell
//!   (`:2103-2107`). The state then goes back to `Active`, or to `Evading` if the perp is still
//!   unseen. Each re-sighting also resets the evade clock, because the evade clock is the time
//!   since the last sighting (`:2027`).
//! - Cooldown start: the perp has been unseen for more than 7 s and the 2.5 s dwell has passed.
//!   The evade meter (`mEvadeLevel`) then fills as `time_since_seen / evade_timeout` (`:2033`).
//!   Escaped when it reaches 1. The evade meter floors at 0.05 once shown (`:2052`).
//!
//! DESIGN differences from MW:
//! - No hidden-zone time (`mHiddenZoneTime`, `:2005-2023`): the perp snapshot has no hiding-zone
//!   flag. `hidden_zone_time_multiplier` and `time_to_hide_in_zone` are therefore unused here.
//! - MW's `mPursuitMeterModeTimer` counts from the last cooldown start or end, and that is what is
//!   used here. A fresh pursuit therefore enters cooldown right after 7 s unseen.
//! - MW's "search mode" is a speed and roadblock setting. Here `Searching` is a DESIGN label for
//!   "a cop is still close to the last known position".
//! - MW's full-engagement cop count (`mNumCopsRequiredToEvade`) gates backup and spawns, not
//!   escape. It is not used by this state machine.
use crate::perception::{PursuitPerception, IN_SIGHT_MEMORY, LOST_VISUAL_DELAY};
use crate::tuning::HeatTuning;
use crate::{PursuitState, UnitSnapshot};

/// SRC `AI/Common/AIPursuit.cpp:2038,2103`: `mPursuitMeterModeTimer > 2.5f` gates cooldown entry
/// and exit.
pub const COOL_DOWN_DWELL: f32 = 2.5;
/// SRC `AI/Common/AIPursuit.cpp:2052,2099`: the evade meter floor while cooldown shows.
pub const EVADE_FLOOR: f32 = 0.05;
/// SRC `AI/Common/AIPursuit.cpp:2097`: the evade meter decays by 0.93 per tick while the perp is seen.
pub const EVADE_DECAY_PER_TICK: f32 = 0.93;
/// DESIGN: how long `Detected` waits for a sighting before the chase carries on without one.
pub const DETECT_TIMEOUT: f32 = 1.0;
/// DESIGN: how long `Searching` holds after the last unit near the last known position leaves.
pub const SEARCH_HOLD: f32 = 1.0;

/// Inputs for one tick.
/// DESIGN: seconds a started pursuit waits for its first sighting before lapsing.
pub const DETECTED_LAPSE: f32 = 90.0;

pub struct StateInputs<'a> {
    pub dt: f32,
    pub tuning: &'a HeatTuning,
    pub perception: &'a PursuitPerception,
    pub units: &'a [UnitSnapshot],
    /// The perp has been busted this tick or earlier (the caller's `BustManager::busted`).
    pub busted: bool,
    /// The host or director asks for a pursuit to begin (infraction witnessed).
    pub start: bool,
}

/// One pursuit's state. Create one per pursuit and reuse it, or call [`Self::reset`].
#[derive(Debug, Clone)]
pub struct PursuitStateMachine {
    pub state: PursuitState,
    /// Seconds since the last state change.
    pub time_in_state: f32,
    /// MW `mEvadeLevel`, 0..1. Non-zero only while cooldown shows (`:2033`).
    pub evade_level: f32,
    /// Seconds left in cooldown (`mCoolDownTimeRemaining`, `:2114`).
    pub cooldown_remaining: f32,
    /// MW `mCoolDownTimeRequired`: the evade timeout (`evadetimeout`, `:728,1664`).
    pub cooldown_required: f32,
    /// MW `mTotalPursuitTime`: seconds of pursuit that are not in cooldown (`:1650`).
    pub total_time: f32,
    /// MW `mCoolDownMeterDisplayed`: PS_COOL_DOWN is active.
    cool_down_displayed: bool,
    /// MW `mPursuitMeterModeTimer`.
    mode_timer: f32,
    /// DESIGN: remaining Searching hold.
    search_hold: f32,
}

impl Default for PursuitStateMachine {
    fn default() -> Self {
        Self::new()
    }
}

impl PursuitStateMachine {
    pub fn new() -> Self {
        Self {
            state: PursuitState::Idle,
            time_in_state: 0.0,
            evade_level: 0.0,
            cooldown_remaining: 0.0,
            cooldown_required: 0.0,
            total_time: 0.0,
            cool_down_displayed: false,
            mode_timer: 0.0,
            search_hold: 0.0,
        }
    }

    /// Back to `Idle` with all counters cleared.
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// Advances one tick. Returns `Some((from, to))` when the state changes this tick.
    /// `Escaped` and `Busted` are terminal until [`Self::reset`].
    pub fn update(&mut self, input: &StateInputs) -> Option<(PursuitState, PursuitState)> {
        let from = self.state;
        if from.is_over() {
            return None;
        }
        if from == PursuitState::Idle {
            if !input.start {
                return None;
            }
            self.cooldown_required = input.tuning.evade_timeout;
            self.state = PursuitState::Detected;
            self.time_in_state = 0.0;
            return Some((from, PursuitState::Detected));
        }

        let dt = input.dt;
        self.time_in_state += dt;
        if !self.cool_down_displayed {
            // SRC :1650-1651: total pursuit time does not count cooldown.
            self.total_time += dt;
        }
        // SRC :1709: the mode timer runs every tick.
        self.mode_timer += dt;

        if input.busted {
            // SRC :1942 and :2120-2121: busted ends the evade meter.
            self.state = PursuitState::Busted;
            self.evade_level = 0.0;
        } else {
            self.step(input);
        }

        if self.state != from {
            self.time_in_state = 0.0;
            Some((from, self.state))
        } else {
            None
        }
    }

    /// One tick of the MW evade logic, followed by the mapping onto a state.
    fn step(&mut self, input: &StateInputs) {
        let dt = input.dt;
        let p = input.perception;
        let ts = p.time_since_seen;

        // DESIGN: MW raises a pursuit from a cop's own sighting, so it cannot be evaded before any cop
        // has seen the perp. A started pursuit (force start, a reported infraction) waits in Detected
        // for the first sighting while units are dispatched, and lapses back to Idle if none comes.
        if self.state == PursuitState::Detected && p.last_known_position.is_none() {
            if self.time_in_state > DETECTED_LAPSE {
                self.state = PursuitState::Idle;
            }
            return;
        }

        // SRC :1664: the required time is taken from the tuning while not in cooldown.
        if !self.cool_down_displayed {
            self.cooldown_required = input.tuning.evade_timeout;
        }
        let required = self.cooldown_required.max(1e-3);
        // DESIGN: hidden-zone time is not modelled, so the sum is the time unseen.
        let sum = ts;

        let mut evaded = false;
        // SRC :2029-2058: the perp has been unseen for more than 7 s.
        if ts > IN_SIGHT_MEMORY {
            self.evade_level = sum / required;
            if !self.cool_down_displayed {
                self.evade_level = 0.0;
                if self.mode_timer > COOL_DOWN_DWELL {
                    // SRC :2038-2045: enter PS_COOL_DOWN.
                    self.mode_timer = 0.0;
                    self.cool_down_displayed = true;
                }
            } else if self.evade_level < EVADE_FLOOR {
                self.evade_level = EVADE_FLOOR;
            } else if self.evade_level >= 1.0 {
                evaded = true;
            }
        } else {
            // SRC :2096-2110: seen within 7 s. The cooldown meter decays until the dwell passes.
            if self.cool_down_displayed {
                self.evade_level = (self.evade_level * EVADE_DECAY_PER_TICK).max(EVADE_FLOOR);
                if self.mode_timer > COOL_DOWN_DWELL {
                    // SRC :2103-2107: leave PS_COOL_DOWN.
                    self.mode_timer = 0.0;
                    self.cool_down_displayed = false;
                }
            } else {
                self.evade_level = 0.0;
            }
        }

        if evaded {
            // SRC :2060-2061.
            self.evade_level = 1.0;
            self.cooldown_remaining = 0.0;
            self.state = PursuitState::Escaped;
            return;
        }

        // SRC :2114-2117.
        self.cooldown_remaining = (required - sum).clamp(0.0, required);

        // DESIGN: `Searching` while a live unit is near the last known position, with a hold.
        if self.cool_down_displayed {
            let radius = input.tuning.full_engagement_radius;
            let near = p.last_known_position.is_some_and(|lk| {
                input
                    .units
                    .iter()
                    .any(|u| !u.wrecked && !u.crashing && u.position.distance(lk) < radius)
            });
            if near {
                self.search_hold = SEARCH_HOLD;
            } else {
                self.search_hold = (self.search_hold - dt).max(0.0);
            }
        } else {
            self.search_hold = 0.0;
        }

        self.state = if self.cool_down_displayed {
            if self.search_hold > 0.0 {
                PursuitState::Searching
            } else {
                PursuitState::Cooldown
            }
        } else if self.state == PursuitState::Detected
            && !p.seen
            && self.time_in_state < DETECT_TIMEOUT
        {
            // DESIGN: `Detected` holds until a cop sees the perp or the timeout passes.
            PursuitState::Detected
        } else if ts > LOST_VISUAL_DELAY {
            PursuitState::Evading
        } else {
            PursuitState::Active
        };
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::perception::test_support::{heat1_tuning, perp_at, unit_at};
    use crate::perception::{ClearSight, LineOfSight};
    use glam::Vec3;

    struct Blocked;
    impl LineOfSight for Blocked {
        fn clear(&self, _: Vec3, _: Vec3) -> bool {
            false
        }
    }

    #[test]
    fn idle_until_started() {
        let tuning = heat1_tuning();
        let mut sm = PursuitStateMachine::new();
        let p = PursuitPerception::new();
        let inputs = StateInputs {
            dt: 0.1,
            tuning: &tuning,
            perception: &p,
            units: &[],
            busted: false,
            start: false,
        };
        assert_eq!(sm.update(&inputs), None);
        assert_eq!(sm.state, PursuitState::Idle);
    }

    #[test]
    fn start_goes_to_detected_then_active_on_sight() {
        let tuning = heat1_tuning();
        let mut sm = PursuitStateMachine::new();
        let mut p = PursuitPerception::new();
        let cop = unit_at(1, Vec3::ZERO);
        let perp = perp_at(Vec3::new(0.0, 0.0, 30.0), 0.0);
        p.update(0.1, &perp, &[cop], &tuning, &ClearSight);
        let units = [cop];
        let start = StateInputs {
            dt: 0.1,
            tuning: &tuning,
            perception: &p,
            units: &units,
            busted: false,
            start: true,
        };
        assert_eq!(
            sm.update(&start),
            Some((PursuitState::Idle, PursuitState::Detected))
        );
        let tick = StateInputs {
            dt: 0.1,
            tuning: &tuning,
            perception: &p,
            units: &units,
            busted: false,
            start: false,
        };
        assert_eq!(
            sm.update(&tick),
            Some((PursuitState::Detected, PursuitState::Active))
        );
    }

    #[test]
    fn one_tick_of_lost_sight_does_not_leave_active() {
        let tuning = heat1_tuning();
        let mut sm = PursuitStateMachine::new();
        let mut p = PursuitPerception::new();
        let cop = unit_at(1, Vec3::ZERO);
        let perp = perp_at(Vec3::new(0.0, 0.0, 30.0), 0.0);
        let units = [cop];
        p.update(0.1, &perp, &units, &tuning, &ClearSight);
        sm.update(&StateInputs {
            dt: 0.1,
            tuning: &tuning,
            perception: &p,
            units: &units,
            busted: false,
            start: true,
        });
        sm.update(&StateInputs {
            dt: 0.1,
            tuning: &tuning,
            perception: &p,
            units: &units,
            busted: false,
            start: false,
        });
        assert_eq!(sm.state, PursuitState::Active);
        p.update(0.1, &perp, &units, &tuning, &Blocked);
        let change = sm.update(&StateInputs {
            dt: 0.1,
            tuning: &tuning,
            perception: &p,
            units: &units,
            busted: false,
            start: false,
        });
        assert_eq!(change, None);
        assert_eq!(sm.state, PursuitState::Active);
    }

    #[test]
    fn reset_returns_to_idle_and_terminal_states_are_sticky() {
        let tuning = heat1_tuning();
        let mut sm = PursuitStateMachine::new();
        let p = PursuitPerception::new();
        let units: [UnitSnapshot; 0] = [];
        sm.update(&StateInputs {
            dt: 0.1,
            tuning: &tuning,
            perception: &p,
            units: &units,
            busted: false,
            start: true,
        });
        assert_eq!(
            sm.update(&StateInputs {
                dt: 0.1,
                tuning: &tuning,
                perception: &p,
                units: &units,
                busted: true,
                start: false
            }),
            Some((PursuitState::Detected, PursuitState::Busted))
        );
        assert_eq!(
            sm.update(&StateInputs {
                dt: 0.1,
                tuning: &tuning,
                perception: &p,
                units: &units,
                busted: false,
                start: true
            }),
            None
        );
        sm.reset();
        assert_eq!(sm.state, PursuitState::Idle);
    }
}
