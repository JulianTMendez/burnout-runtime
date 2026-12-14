//! Heavy ground support (MW `AIPursuit::RequestGroundSupport`, `AICopManager::UpdateSupportCops`,
//! `GroundSupportRequest`): at high heat the pursuit calls in SUVs, either a pair sent from ahead to ram the perp
//! head-on (`RAM`, goal `AIGoalHeadOnRam`) or a four-SUV roadblock (`HEAVY_ROADBLOCK`).
//!
//! From the decompilation (AIPursuit.cpp:500-540, 2240-2275, 2540-2600; AICopManager.cpp:1444-1545, 1646-1670):
//! * the request is checked every `kSupportCheckTime` = 10 s once the pursuit has run `MinimumSupportDelay`, and only
//!   while there is no roadblock: one roll in [0, 100) has each `HeavySupportOptions` entry's `Chance` taken off in
//!   turn; the entry that takes it below zero is requested (and the roadblock timer is pushed back to 15 s);
//! * the request's timer (`Duration`) runs from the moment it is made; when it runs out the request is reset and its
//!   cars join the pursuit as ordinary cops (heavy roadblock cars stay with their roadblock);
//! * a `RAM` request takes two vehicles 3 s apart (`kHeavySupportDelayTime`) and spawns them ahead of the perp at the
//!   maximum spawn distance less 60 m, 70 m, … facing back at it; each is `copsuv` with `ChanceBigSUV` percent, else
//!   `copsuvl`;
//! * while it is active, losing the perp from sight (no cop saw it for 7 s) or the pursuit starting a collapse sends the
//!   support cars fleeing (`StartFlee` → `AIGoalFleePursuit`).
//!
//! The leader support (Cross, `LeaderSupportOptions`) and the E-brake strategies are not in the heats the runtime
//! uses (the retail data only has RAM and HEAVY_ROADBLOCK below heat 6) and are not implemented.
use crate::dispatch::directional_spawn;
use crate::rng::Rng;
use crate::road::RoadGraph;
use crate::tuning::HeatTuning;
use crate::types::{Goal, PerpSnapshot, PursuitEvent, SpawnRequest, UnitId, UnitSnapshot};
use glam::Vec3;

/// MW `kSupportCheckTime`.
pub const SUPPORT_CHECK_TIME: f32 = 10.0;
/// MW `kHeavySupportDelayTime`: the wait before the ram pair can go.
pub const HEAVY_SUPPORT_DELAY: f32 = 3.0;
/// MW `GetHeavySupportVehicles`: cars per strategy.
pub const RAM_CARS: usize = 2;
pub const HEAVY_ROADBLOCK_CARS: usize = 4;
/// MW `HeavyStrategy` (`aireflectedtypes.h`).
pub const STRATEGY_RAM: u32 = 3;
pub const STRATEGY_HEAVY_ROADBLOCK: u32 = 4;
/// MW `AIActionHeadOnRam::BeginAction`: a freshly placed rammer starts at no more than 60 mph.
pub const HEAD_ON_START_SPEED: f32 = 60.0 * 0.44704;
/// MW `mIsPerpInSight`: a cop saw the perp within this long (s).
pub const IN_SIGHT_TIME: f32 = 7.0;
/// DESIGN: a fleeing support car is removed once the player cannot see it and it is this far away (m).
const FLEE_DESPAWN_DIST: f32 = 80.0;

/// MW `GetHeavySupportVehicles`: `copsuv` (the big SUV) with `ChanceBigSUV` percent, else `copsuvl`.
pub fn heavy_kind(chance_big_suv: u32, rng: &mut Rng) -> String {
    if (rng.index(100) as u32) < chance_big_suv { "copsuv" } else { "copsuvl" }.to_string()
}

/// Is this cop vehicle class a heavy support SUV (the host makes it heavy)?
pub fn is_heavy_kind(kind: &str) -> bool {
    kind.eq_ignore_ascii_case("copsuv") || kind.eq_ignore_ascii_case("copsuvl")
}

#[derive(Debug, Clone, PartialEq)]
pub enum Status {
    NotActive,
    /// Requested; the cars are being found (`PENDING`).
    Pending { strategy: u32, chance_big_suv: u32, delay: f32 },
    /// The cars are out (`ACTIVE`).
    Active { strategy: u32 },
}

#[derive(Debug, Clone)]
pub struct GroundSupport {
    pub status: Status,
    /// MW `mSupportCheckTimer`.
    check_timer: f32,
    /// MW `mSupportTimer`.
    timer: f32,
    /// The ram cars of the current request.
    pub units: Vec<UnitId>,
    /// Support cars sent away (`StartFlee`); removed once out of sight.
    pub fleeing: Vec<UnitId>,
    /// Spawn requests handed out and not yet given ids.
    asked: usize,
}

impl Default for GroundSupport {
    fn default() -> Self {
        Self::new()
    }
}

pub struct SupportInput<'a> {
    pub dt: f32,
    pub live: bool,
    pub pursuit_time: f32,
    pub time_since_seen: f32,
    pub collapse: bool,
    pub roadblock_active: bool,
    pub perp: &'a PerpSnapshot,
    pub units: &'a [UnitSnapshot],
    pub tuning: &'a HeatTuning,
    pub road: &'a dyn RoadGraph,
    pub rng: &'a mut Rng,
    pub visible: &'a dyn Fn(Vec3) -> bool,
}

#[derive(Debug, Default)]
pub struct SupportOutput {
    pub spawns: Vec<SpawnRequest>,
    /// Ask the roadblock manager for a heavy roadblock (`Some(ChanceBigSUV)`).
    pub heavy_roadblock: Option<u32>,
    /// MW pushes the roadblock request back when heavy support is requested (`mRoadBlockTimer = 15`).
    pub delay_roadblocks: Option<f32>,
    pub despawns: Vec<UnitId>,
    pub events: Vec<PursuitEvent>,
}

impl GroundSupport {
    pub fn new() -> Self {
        Self { status: Status::NotActive, check_timer: SUPPORT_CHECK_TIME, timer: 0.0, units: Vec::new(), fleeing: Vec::new(), asked: 0 }
    }

    /// The director gave the ram cars it was asked for these ids.
    pub fn attach(&mut self, unit: UnitId) {
        if self.asked > 0 {
            self.asked -= 1;
            self.units.push(unit);
        }
    }

    /// The heavy roadblock was placed.
    pub fn heavy_roadblock_placed(&mut self) {
        if let Status::Pending { strategy: STRATEGY_HEAVY_ROADBLOCK, .. } = self.status {
            self.status = Status::Active { strategy: STRATEGY_HEAVY_ROADBLOCK };
        }
    }

    /// The goal this support car drives with this tick, if it is one.
    pub fn goal(&self, unit: UnitId) -> Option<Goal> {
        if self.fleeing.contains(&unit) {
            Some(Goal::Disengage)
        } else if self.units.contains(&unit) {
            Some(Goal::HeadOnRam)
        } else {
            None
        }
    }

    /// MW `GroundSupportRequest::Reset`: the ram cars join the pursuit as ordinary cops.
    fn reset(&mut self) {
        self.status = Status::NotActive;
        self.timer = 0.0;
        self.units.clear();
        self.asked = 0;
    }

    fn flee(&mut self) {
        self.fleeing.append(&mut self.units);
        self.reset();
    }

    pub fn update(&mut self, input: SupportInput) -> SupportOutput {
        let SupportInput { dt, live, pursuit_time, time_since_seen, collapse, roadblock_active, perp, units, tuning, road, rng, visible } = input;
        let mut out = SupportOutput::default();
        self.units.retain(|id| units.iter().any(|u| u.id == *id && !u.wrecked));
        self.fleeing.retain(|id| units.iter().any(|u| u.id == *id));
        for &id in &self.fleeing {
            if let Some(u) = units.iter().find(|u| u.id == id) {
                if !visible(u.position) && u.position.distance(perp.position) > FLEE_DESPAWN_DIST {
                    out.despawns.push(id);
                }
            }
        }
        if !live {
            self.flee();
            self.check_timer = SUPPORT_CHECK_TIME;
            return out;
        }

        // GroundSupportRequest::Update: the request's timer runs from when it was made
        if self.status != Status::NotActive {
            self.timer -= dt;
            if self.timer < 0.0 {
                self.reset();
            }
        }
        // AIPursuit::OnTask: out of sight or collapsing, the heavy support leaves
        if matches!(self.status, Status::Active { .. }) && (time_since_seen >= IN_SIGHT_TIME || collapse) {
            self.flee();
        }

        // AIPursuit::RequestGroundSupport
        self.check_timer -= dt;
        if self.status == Status::NotActive && self.check_timer < 0.0 {
            self.check_timer = SUPPORT_CHECK_TIME;
            if tuning.minimum_support_delay <= pursuit_time && !roadblock_active {
                let mut roll = rng.index(100) as i64;
                for option in &tuning.heavy_support {
                    roll -= option.chance as i64;
                    if roll < 0 {
                        self.status = Status::Pending { strategy: option.strategy, chance_big_suv: option.chance_big_suv, delay: HEAVY_SUPPORT_DELAY };
                        self.timer = option.duration;
                        out.delay_roadblocks = Some(15.0);
                        tracing::info!("pursuit: heavy support requested (strategy {}, {} s)", option.strategy, option.duration);
                        break;
                    }
                }
            }
        }

        // AICopManager::UpdateSupportCops
        if let Status::Pending { strategy, chance_big_suv, delay } = self.status.clone() {
            match strategy {
                STRATEGY_RAM => {
                    let delay = delay - dt;
                    self.status = Status::Pending { strategy, chance_big_suv, delay };
                    if delay < 0.0 {
                        let mut others: Vec<Vec3> = units.iter().map(|u| u.position).collect();
                        let mut placed = Vec::new();
                        for _ in 0..RAM_CARS {
                            match directional_spawn(road, perp, &others, visible, rng, true) {
                                Some((position, forward, section)) => {
                                    others.push(position);
                                    placed.push(SpawnRequest {
                                        kind: heavy_kind(chance_big_suv, rng),
                                        position,
                                        forward,
                                        speed: HEAD_ON_START_SPEED,
                                        section: Some(section),
                                        roadblock: None,
                                        goal: Goal::HeadOnRam,
                                    });
                                }
                                None => break,
                            }
                        }
                        // StartHeavySupport places both or neither, and tries again next tick
                        if placed.len() == RAM_CARS {
                            self.asked = RAM_CARS;
                            self.status = Status::Active { strategy };
                            out.events.push(PursuitEvent::Dispatched { kind: placed[0].kind.clone(), count: RAM_CARS, reason: "heavy ram" });
                            out.events.push(PursuitEvent::BackupCalled);
                            out.spawns = placed;
                        }
                    }
                }
                STRATEGY_HEAVY_ROADBLOCK => out.heavy_roadblock = Some(chance_big_suv),
                // E-brake strategies (not in the retail heats used here)
                _ => self.reset(),
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::road::GridRoads;
    use crate::tuning::{HeavySupport, PursuitTuning};

    fn row() -> HeatTuning {
        let mut t = PursuitTuning::design_default().heat(4).clone();
        t.minimum_support_delay = 0.0;
        t.heavy_support = vec![HeavySupport { strategy: STRATEGY_RAM, chance: 100, duration: 30.0, chance_big_suv: 100 }];
        t
    }

    #[test]
    fn a_ram_request_sends_two_suvs_from_ahead_that_flee_when_the_perp_is_lost() {
        let road = GridRoads::new(8, 120.0);
        let tuning = row();
        let perp = PerpSnapshot { position: road.centre(road.junction_at(1, 1)), velocity: Vec3::new(0.0, 0.0, 20.0), forward: Vec3::Z, speed: 20.0, ..Default::default() };
        let mut s = GroundSupport::new();
        let mut rng = Rng::new(3);
        let none = |_: Vec3| false;
        let mut spawned = Vec::new();
        for _ in 0..(15.0 / 0.1) as usize {
            let out = s.update(SupportInput { dt: 0.1, live: true, pursuit_time: 100.0, time_since_seen: 0.0, collapse: false, roadblock_active: false, perp: &perp, units: &[], tuning: &tuning, road: &road, rng: &mut rng, visible: &none });
            spawned.extend(out.spawns);
        }
        assert_eq!(spawned.len(), RAM_CARS, "{:?}", s.status);
        assert!(spawned.iter().all(|r| r.goal == Goal::HeadOnRam && is_heavy_kind(&r.kind)));
        // facing back at the perp
        assert!(spawned.iter().all(|r| r.forward.dot(perp.position - r.position) > 0.0));
        s.attach(10);
        s.attach(11);
        assert_eq!(s.goal(10), Some(Goal::HeadOnRam));
        let units: Vec<UnitSnapshot> = spawned.iter().zip([10, 11]).map(|(r, id)| UnitSnapshot { id, position: r.position, ..Default::default() }).collect();
        s.update(SupportInput { dt: 0.1, live: true, pursuit_time: 100.0, time_since_seen: IN_SIGHT_TIME, collapse: false, roadblock_active: false, perp: &perp, units: &units, tuning: &tuning, road: &road, rng: &mut rng, visible: &none });
        assert_eq!(s.goal(10), Some(Goal::Disengage));
    }

    #[test]
    fn the_request_timer_returns_the_cars_to_the_pursuit() {
        let road = GridRoads::new(8, 120.0);
        let mut tuning = row();
        tuning.heavy_support[0].duration = 5.0;
        let perp = PerpSnapshot { position: road.centre(road.junction_at(1, 1)), velocity: Vec3::new(0.0, 0.0, 20.0), forward: Vec3::Z, speed: 20.0, ..Default::default() };
        let mut s = GroundSupport::new();
        let mut rng = Rng::new(3);
        let none = |_: Vec3| false;
        let mut ids = 20;
        for _ in 0..200 {
            let out = s.update(SupportInput { dt: 0.1, live: true, pursuit_time: 100.0, time_since_seen: 0.0, collapse: false, roadblock_active: false, perp: &perp, units: &[], tuning: &tuning, road: &road, rng: &mut rng, visible: &none });
            for _ in out.spawns {
                s.attach(ids);
                ids += 1;
            }
            if ids > 20 {
                break;
            }
        }
        assert_eq!(s.goal(20), Some(Goal::HeadOnRam));
        let units = [UnitSnapshot { id: 20, ..Default::default() }, UnitSnapshot { id: 21, ..Default::default() }];
        for _ in 0..60 {
            s.update(SupportInput { dt: 0.1, live: true, pursuit_time: 100.0, time_since_seen: 0.0, collapse: false, roadblock_active: false, perp: &perp, units: &units, tuning: &tuning, road: &road, rng: &mut rng, visible: &none });
        }
        assert_eq!(s.goal(20), None, "timer over: an ordinary cop again");
    }
}
