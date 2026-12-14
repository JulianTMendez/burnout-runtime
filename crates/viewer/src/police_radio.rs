//! Police radio chatter: which MW speech event the pursuit's events call for, and who says it.
//!
//! DESIGN (host mapping, after MW's speech flows `PursuitFlow` / `RoadblockFlow` / `Observer`, which raise the same
//! events from MW's own game state): a pursuit starting is "Spotted" then "InitPursuit" from the chasing cop and the
//! dispatcher's escalation; losing and regaining sight, losing the suspect, backup and roadblock calls, a unit
//! disabled, intent to ram, the suspect hitting traffic, heat jumps from dispatch, the arrest and the time-out. The
//! voices follow `SoundAI`: chasing cops take the primary voices (3-5), roadblock cops the secondary ones (6-8), and
//! dispatch is speaker 1. The parameters are MW's CSIS enum values (bit masks): intensity Normal 1 / High 2,
//! code "don't use 10-code" 2, backup "all available units" 1, roadblock 1 / spikes 2, heat N -> `1 << (N - 2)`.
use crate::audio::mw_speech::{event, speaker};
use bp_police::{Goal, PursuitEvent, PursuitState, UnitId};
use std::collections::{HashMap, VecDeque};

/// One line to put on the radio: MW speech event and its parameters (speaker first).
#[derive(Debug, Clone, PartialEq)]
pub struct RadioCall {
    pub event: u16,
    pub params: Vec<u32>,
}

/// HOST VALUES: a queued call is dropped if the radio has not been free for this long (s); the queue holds at most
/// this many; and these calls repeat no sooner than their cooldown (s).
const STALE: f32 = 6.0;
const MAX_QUEUE: usize = 4;
const COOLDOWNS: [(u16, f32); 7] = [
    (event::INTENT_TO_RAM, 20.0),
    (event::COLL_WORLD_CIVI, 25.0),
    (event::UNIT_DISABLED, 8.0),
    (event::LOST_VISUAL, 12.0),
    (event::REGAIN_VISUAL, 12.0),
    (event::RB_ENGAGE, 6.0),
    (event::CALL_FOR_BU, 30.0),
];

#[derive(Default)]
pub struct PoliceRadio {
    clock: f32,
    queue: VecDeque<(f32, RadioCall)>,
    voices: HashMap<UnitId, u32>,
    next_primary: usize,
    next_secondary: usize,
    last_said: HashMap<u16, f32>,
    lost_suspect_said: bool,
}

const INTENSITY_NORMAL: u32 = 1;
const INTENSITY_HIGH: u32 = 2;
const CODE_NO_10: u32 = 2;
const BACKUP_ALL_UNITS: u32 = 1;
const YES: u32 = 1;
const ONE_SUSPECT: u32 = 1;
const OTHER_UNIT: u32 = 2;

impl PoliceRadio {
    /// The voice a unit speaks with (assigned on first use, round-robin within its class).
    fn voice(&mut self, unit: UnitId, roadblock: bool) -> u32 {
        if let Some(&v) = self.voices.get(&unit) {
            return v;
        }
        let v = if roadblock {
            self.next_secondary += 1;
            speaker::SECONDARY[(self.next_secondary - 1) % 3]
        } else {
            self.next_primary += 1;
            speaker::PRIMARY[(self.next_primary - 1) % 3]
        };
        self.voices.insert(unit, v);
        v
    }

    fn say(&mut self, event: u16, params: Vec<u32>) {
        if let Some((_, cooldown)) = COOLDOWNS.iter().find(|(e, _)| *e == event) {
            if self
                .last_said
                .get(&event)
                .is_some_and(|&t| self.clock - t < *cooldown)
            {
                return;
            }
        }
        self.last_said.insert(event, self.clock);
        if self.queue.len() < MAX_QUEUE {
            self.queue
                .push_back((self.clock, RadioCall { event, params }));
        }
    }

    /// One tick: the director's events, the pursuit state and heat, the live units (id, in a roadblock) and the
    /// traffic the player hit this tick.
    pub fn tick(
        &mut self,
        dt: f32,
        events: &[PursuitEvent],
        heat: u32,
        units: &[(UnitId, bool)],
        traffic_hits: u32,
        state: PursuitState,
    ) {
        self.clock += dt;
        self.voices
            .retain(|id, _| units.iter().any(|(u, _)| u == id));
        let intensity = if heat >= 3 {
            INTENSITY_HIGH
        } else {
            INTENSITY_NORMAL
        };
        // the chasing cop who speaks for the pursuit: the first live chase unit
        let lead = units.iter().find(|(_, rb)| !rb).map(|(u, _)| *u);
        let lead_voice = match lead {
            Some(u) => self.voice(u, false),
            None => speaker::PRIMARY[0],
        };
        for e in events {
            match e {
                PursuitEvent::StateChanged { from, to } => match (from, to) {
                    (PursuitState::Idle | PursuitState::Detected, PursuitState::Active) => {
                        self.lost_suspect_said = false;
                        self.say(event::SPOTTED, vec![lead_voice, intensity]);
                        self.say(event::INIT_PURSUIT, vec![lead_voice, ONE_SUSPECT]);
                        self.say(
                            event::DISP_PURS_ESC_GEN,
                            vec![speaker::DISPATCH, ONE_SUSPECT],
                        );
                    }
                    (PursuitState::Active, PursuitState::Evading) => {
                        self.say(event::LOST_VISUAL, vec![lead_voice, intensity])
                    }
                    (
                        PursuitState::Evading | PursuitState::Searching | PursuitState::Cooldown,
                        PursuitState::Active,
                    ) => {
                        self.lost_suspect_said = false;
                        self.say(event::REGAIN_VISUAL, vec![lead_voice, intensity]);
                    }
                    (_, PursuitState::Searching | PursuitState::Cooldown)
                        if !self.lost_suspect_said =>
                    {
                        self.lost_suspect_said = true;
                        self.say(event::LOST_SUSPECT, vec![lead_voice, intensity]);
                    }
                    _ => {}
                },
                PursuitEvent::HeatChanged { from, to } if to > from && *to >= 2 => {
                    self.say(
                        event::HEAT_JUMP,
                        vec![speaker::DISPATCH, 1 << (to - 2).min(8)],
                    );
                }
                PursuitEvent::BackupCalled => {
                    self.say(
                        event::CALL_FOR_BU,
                        vec![lead_voice, CODE_NO_10, BACKUP_ALL_UNITS],
                    );
                    self.say(event::DISP_BACKUP_UPDATE, vec![speaker::DISPATCH, YES]);
                }
                PursuitEvent::RoadblockPlaced { spikes, .. } => {
                    self.say(
                        event::CALL_FOR_RB,
                        vec![lead_voice, CODE_NO_10, if *spikes { 2 } else { 1 }],
                    );
                }
                PursuitEvent::RoadblockRammed { .. } => {
                    let voice = units.iter().find(|(_, rb)| *rb).map(|(u, _)| *u);
                    let v = match voice {
                        Some(u) => self.voice(u, true),
                        None => speaker::SECONDARY[0],
                    };
                    self.say(event::RB_ENGAGE, vec![v, 1]);
                }
                PursuitEvent::SpikesHit => {
                    let v = speaker::SECONDARY[0];
                    self.say(event::RB_ENGAGE, vec![v, 2]);
                }
                PursuitEvent::UnitDestroyed { unit } => {
                    // another unit reports it
                    let other = units
                        .iter()
                        .find(|(u, rb)| u != unit && !rb)
                        .map(|(u, _)| *u);
                    let v = match other {
                        Some(u) => self.voice(u, false),
                        None => speaker::PRIMARY[1],
                    };
                    self.say(event::UNIT_DISABLED, vec![v, intensity, OTHER_UNIT]);
                }
                PursuitEvent::GoalChanged {
                    unit,
                    to: Goal::Ram,
                    ..
                } => {
                    let rb = units.iter().any(|(u, rb)| u == unit && *rb);
                    let v = self.voice(*unit, rb);
                    self.say(event::INTENT_TO_RAM, vec![v, intensity]);
                }
                PursuitEvent::Busted => {
                    self.say(event::BULLHORN_ARREST, vec![lead_voice, intensity]);
                    self.say(event::ARREST, vec![lead_voice, intensity]);
                    self.say(event::DISP_ARREST_REPLY, vec![speaker::DISPATCH]);
                }
                PursuitEvent::Escaped { .. } => {
                    self.say(event::DISP_TIME_EXPIRED, vec![speaker::DISPATCH])
                }
                _ => {}
            }
        }
        if traffic_hits > 0 && state.is_live() {
            self.say(event::COLL_WORLD_CIVI, vec![lead_voice, intensity]);
        }
        // calls that waited too long for the radio are no longer news
        let now = self.clock;
        self.queue.retain(|(t, _)| now - t < STALE);
    }

    /// The next call to play.
    pub fn peek(&self) -> Option<&RadioCall> {
        self.queue.front().map(|(_, c)| c)
    }

    /// The radio took the call from `peek`.
    pub fn pop(&mut self) {
        self.queue.pop_front();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_pursuit_start_is_called_in_and_a_ram_is_not_repeated_within_its_cooldown() {
        let mut r = PoliceRadio::default();
        let units = [(7, false)];
        r.tick(
            0.1,
            &[PursuitEvent::StateChanged {
                from: PursuitState::Detected,
                to: PursuitState::Active,
            }],
            1,
            &units,
            0,
            PursuitState::Active,
        );
        let first = r.peek().unwrap().clone();
        assert_eq!(first.event, event::SPOTTED);
        assert!(speaker::PRIMARY.contains(&first.params[0]));
        assert_eq!(first.params[1], INTENSITY_NORMAL);
        r.pop();
        assert_eq!(r.peek().unwrap().event, event::INIT_PURSUIT);
        r.pop();
        assert_eq!(r.peek().unwrap().params[0], speaker::DISPATCH);
        r.pop();
        let ram = PursuitEvent::GoalChanged {
            unit: 7,
            from: Goal::Pursuit,
            to: Goal::Ram,
        };
        r.tick(
            0.1,
            std::slice::from_ref(&ram),
            4,
            &units,
            0,
            PursuitState::Active,
        );
        assert_eq!(r.peek().unwrap().event, event::INTENT_TO_RAM);
        assert_eq!(
            r.peek().unwrap().params[1],
            INTENSITY_HIGH,
            "heat 4 is high intensity"
        );
        r.pop();
        r.tick(1.0, &[ram], 4, &units, 0, PursuitState::Active);
        assert!(r.peek().is_none(), "ram call repeated inside its cooldown");
    }

    #[test]
    fn heat_jumps_use_mw_heat_bits_and_stale_calls_expire() {
        let mut r = PoliceRadio::default();
        r.tick(
            0.1,
            &[PursuitEvent::HeatChanged { from: 3, to: 4 }],
            4,
            &[],
            0,
            PursuitState::Active,
        );
        let c = r.peek().unwrap();
        assert_eq!(
            (c.event, c.params.clone()),
            (event::HEAT_JUMP, vec![speaker::DISPATCH, 4])
        );
        r.tick(STALE + 0.1, &[], 4, &[], 0, PursuitState::Active);
        assert!(r.peek().is_none());
    }
}
