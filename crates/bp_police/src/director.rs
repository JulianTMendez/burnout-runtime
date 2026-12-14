//! `PursuitDirector`: one pursuit's global coordinator (MW `AICopManager` + `AIPursuit`). Each fixed
//! tick it reads the perp and every police unit as the host simulates them and decides, in MW's
//! order (`AIPursuit::OnTask` → `AICopManager::UpdatePursuits`):
//!
//! 1. unit bookkeeping (destroyed / damaged cops → bounty);
//! 2. perception (who sees the perp, last known position);
//! 3. the infraction that starts a pursuit (Idle → Detected);
//! 4. bust timer, then the pursuit state machine;
//! 5. heat and bounty accumulation;
//! 6. dispatch (patrols, chase units, backup, despawns) and roadblocks (placement, spikes, cleanup);
//! 7. tactics: the planner gives every chase unit a goal / formation slot; each unit's
//!    `PoliceVehicleAI` turns that into a `UnitOrder` the host drives a real car with.
//!
//! The director never moves a car itself: spawns and despawns are requests (placed out of the
//! player's sight by dispatch), orders are targets and speeds.
use crate::bounty::Bounty;
use crate::bust::BustManager;
use crate::dispatch::{DispatchInput, PoliceDispatch};
use crate::heat::HeatManager;
use crate::perception::{LineOfSight, PursuitPerception};
use crate::planner::{PlannerInput, PoliceGoalPlanner};
use crate::rng::Rng;
use crate::road::RoadGraph;
use crate::roadblock::{RoadblockInput, RoadblockManager};
use crate::state::{PursuitStateMachine, StateInputs};
use crate::support::{GroundSupport, SupportInput};
use crate::tuning::PursuitTuning;
use crate::types::*;
use crate::unit::{PoliceVehicleAI, UnitContext};
use glam::Vec3;
use std::collections::{HashMap, HashSet};

/// MW `mPlatformBudgetCopCars` (AICopManager.cpp:285): cars beyond it are recycled.
pub const PLATFORM_BUDGET_COP_CARS: usize = 8;

/// Host configuration.
#[derive(Debug, Clone)]
pub struct DirectorConfig {
    /// Heat a new pursuit starts at (MW `PursueAtHeatLevel`; 1 = a fresh car).
    pub start_heat: f32,
    /// Highest heat this session allows (MW career `mMaximumHeat`; 5 = ordinary escalation).
    pub max_heat: f32,
    /// Career bin for `ScaleEscalationPerBucket` (0..=14; 0 = start of the blacklist).
    pub career_bin: usize,
    pub seed: u64,
    /// DESIGN: a patrol cop that sees the perp above this speed (m/s) starts a pursuit (speeding).
    pub detect_speed: f32,
    /// DESIGN: seconds after Escaped / Busted before a new pursuit may start.
    pub rearm_time: f32,
    /// Roadblocks may carry spike strips (the heat's `RoadblockSpikeChance`); off, they never do.
    pub spikes: bool,
}

impl Default for DirectorConfig {
    fn default() -> Self {
        Self { start_heat: 1.0, max_heat: 5.0, career_bin: 0, seed: 0x5EED_C0B5, detect_speed: 33.0, rearm_time: 8.0, spikes: true }
    }
}

/// One tick of host input.
pub struct DirectorInput<'a> {
    pub dt: f32,
    pub perp: PerpSnapshot,
    pub units: &'a [UnitSnapshot],
    pub road: &'a dyn RoadGraph,
    pub los: &'a dyn LineOfSight,
    /// Is this world point visible to the player's camera (spawns and despawns must not be)?
    pub visible: &'a dyn Fn(Vec3) -> bool,
    /// The host saw an infraction that starts a pursuit when a cop witnesses it (or force-start).
    pub infraction: bool,
    /// Units the perp collided with this tick.
    pub contacts: &'a [UnitId],
    /// Traffic cars the perp hit this tick (MW `mNumTrafficCarsHit`).
    pub traffic_hits: u32,
    /// The perp ran over a spike strip this tick.
    pub spikes_hit: bool,
}

/// How a pursuit ended.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PursuitResult {
    pub outcome: PursuitState,
    pub bounty: u32,
    pub cost_to_state: u32,
    pub duration: f32,
    pub heat: u32,
    pub cops_destroyed: u32,
    pub cops_damaged: u32,
    pub roadblocks_deployed: u32,
    pub roadblocks_rammed: u32,
    pub spike_strips: u32,
    pub cops_involved: u32,
}

/// What the debug overlay shows.
#[derive(Debug, Clone, Default)]
pub struct DebugView {
    pub state: PursuitState,
    pub heat: f32,
    pub heat_level: u32,
    pub bounty: u32,
    pub time_in_state: f32,
    pub time_since_seen: f32,
    pub evade_level: f32,
    pub cooldown_remaining: f32,
    pub bust_timer: f32,
    pub bust_meter: f32,
    pub last_known: Option<Vec3>,
    pub seeing: usize,
    pub engaged: usize,
    pub formation: Option<(FormationKind, f32)>,
    pub units: Vec<(UnitId, Goal, Vec3, f32)>,
    pub roadblocks: Vec<(u32, Vec3, usize, bool)>,
    pub spawn_timer: f32,
    pub backup_timer: f32,
    pub budget: usize,
    pub tuning_source: String,
}

pub struct PursuitDirector {
    pub tuning: PursuitTuning,
    pub config: DirectorConfig,
    pub heat: HeatManager,
    pub state: PursuitStateMachine,
    pub perception: PursuitPerception,
    pub bust: BustManager,
    pub bounty: Bounty,
    pub planner: PoliceGoalPlanner,
    pub dispatch: PoliceDispatch,
    pub roadblocks: RoadblockManager,
    pub support: GroundSupport,
    ais: HashMap<UnitId, PoliceVehicleAI>,
    rng: Rng,
    next_unit: UnitId,
    destroyed: HashSet<UnitId>,
    damaged_at: HashMap<UnitId, f32>,
    clock: f32,
    rearm: f32,
    /// MW `mCopDestroyedBonusTimer` / `mCopDestroyedBonusMultiplier`.
    destroy_bonus: (f32, u32),
    last_orders: HashMap<UnitId, UnitOrder>,
    /// Where a raised pursuit was reported (see `tick`).
    report: Option<Vec3>,
    pub results: Vec<PursuitResult>,
}

impl PursuitDirector {
    pub fn new(tuning: PursuitTuning, config: DirectorConfig) -> Self {
        let heat = HeatManager::new(config.start_heat, config.max_heat);
        Self {
            tuning,
            heat,
            state: PursuitStateMachine::new(),
            perception: PursuitPerception::new(),
            bust: BustManager::new(),
            bounty: Bounty::default(),
            planner: PoliceGoalPlanner::new(),
            dispatch: PoliceDispatch::new(),
            roadblocks: RoadblockManager::new(),
            support: GroundSupport::new(),
            ais: HashMap::new(),
            rng: Rng::new(config.seed),
            next_unit: 1,
            destroyed: HashSet::new(),
            damaged_at: HashMap::new(),
            clock: 0.0,
            rearm: 0.0,
            destroy_bonus: (0.0, 1),
            last_orders: HashMap::new(),
            report: None,
            results: Vec::new(),
            config,
        }
    }

    /// Start a pursuit now (debug key / scripted scenario): as if a cop witnessed an infraction.
    pub fn force_start(&mut self) {
        if self.state.state.is_over() {
            self.rearm_now();
        }
        if self.state.state == PursuitState::Idle {
            self.rearm = 0.0;
            // fresh sight timers, as for a witnessed start (see `tick`)
            self.perception = PursuitPerception::new();
            self.state.update(&StateInputs { dt: 0.0, tuning: self.tuning.heat(self.heat.level()), perception: &self.perception, units: &[], busted: false, start: true });
        }
    }

    /// End a finished pursuit now so the next can begin (otherwise it re-arms after `rearm_time`).
    pub fn rearm(&mut self) {
        if self.state.state.is_over() {
            self.rearm_now();
            // the grace period still applies: a driver still touching the cop that busted them is not
            // instantly in a new pursuit
            self.rearm = self.config.rearm_time;
        }
    }

    /// The host could not place a requested unit.
    pub fn spawn_failed(&mut self, unit: UnitId) {
        self.ais.remove(&unit);
        for rb in &mut self.roadblocks.roadblocks {
            rb.units.retain(|u| *u != unit);
        }
    }


    pub fn order(&self, unit: UnitId) -> Option<&UnitOrder> {
        self.last_orders.get(&unit)
    }

    pub fn tick(&mut self, input: DirectorInput) -> TickOutput {
        let mut out = TickOutput::default();
        let dt = input.dt;
        self.clock += dt;
        let perp = input.perp;
        let level = self.heat.level();
        let mut row = self.tuning.heat(level).clone();
        if !self.config.spikes {
            row.roadblock_spike_chance = 0.0;
        }

        // 1. units: destroyed (taken down) and damaged cops feed the bounty
        self.destroy_bonus.0 -= dt;
        for u in input.units {
            if u.wrecked && self.destroyed.insert(u.id) {
                self.bounty.cops_destroyed += 1;
                out.events.push(PursuitEvent::UnitDestroyed { unit: u.id });
                if self.state.state.is_live() {
                    // MW `AIPursuit::IncNumCopsDestroyed`: another cop taken out inside `DestroyCopBonusTime` raises the
                    // multiplier (up to 3) on the points it earns. DESIGN: MW's points are the cop class's
                    // `RepPointsForDestroying` (not loaded); here they are the cost-to-state of a destroyed cop, and the
                    // bonus part is added to the bounty's rep points.
                    let multiplier = if self.destroy_bonus.0 > 0.0 { (self.destroy_bonus.1 + 1).min(3) } else { 1 };
                    self.destroy_bonus = (row.destroy_cop_bonus_time, multiplier);
                    let base = crate::tuning::constants::COST_COP_DESTROYED;
                    self.bounty.rep_points += (base * (multiplier - 1)) as f32;
                    out.events.push(PursuitEvent::CopTakenOut { unit: u.id, bounty: base * multiplier, multiplier });
                }
            }
        }
        for &c in input.contacts {
            let last = self.damaged_at.get(&c).copied().unwrap_or(f32::MIN);
            if self.clock - last > 2.0 {
                self.damaged_at.insert(c, self.clock);
                if self.state.state.is_live() {
                    self.bounty.cops_damaged += 1;
                }
            }
        }
        if self.state.state.is_live() {
            self.bounty.traffic_hit += input.traffic_hits;
            if input.spikes_hit {
                out.events.push(PursuitEvent::SpikesHit);
            }
        }
        let live_units: Vec<UnitSnapshot> = input.units.iter().copied().filter(|u| !u.wrecked).collect();

        // 2. perception
        self.perception.update(dt, &perp, &live_units, &row, input.los);
        let mut believed = self.perception.believed_position();
        // DESIGN: a raised pursuit (MW `PursueAtHeatLevel` spawns its cars on the target) is reported
        // with the infraction's position, so units dispatched before the first sighting investigate it
        if self.state.state == PursuitState::Detected && believed.is_none() {
            if self.report.is_none() {
                self.report = Some(perp.position);
            }
            believed = self.report;
        } else if self.state.state != PursuitState::Detected {
            self.report = None;
        }
        let seen = self.perception.seen || self.perception.time_since_seen < 0.3;

        // 3. infraction witnessed: a cop sees the perp speeding, or the perp hits a cop
        self.rearm = (self.rearm - dt).max(0.0);
        let witnessed = self.perception.seen && (input.infraction || perp.speed.abs() > self.config.detect_speed);
        let rammed_cop = !input.contacts.is_empty();
        let start = self.state.state == PursuitState::Idle && self.rearm <= 0.0 && (witnessed || rammed_cop || (input.infraction && seen));

        // 4. bust, then the state machine
        let chase: Vec<UnitSnapshot> = live_units.iter().copied().filter(|u| !u.in_roadblock).collect();
        if self.state.state.is_live() {
            self.bust.update_sighted(dt, &perp, &live_units, &row, self.perception.time_since_seen);
        }
        let transition = self.state.update(&StateInputs { dt, tuning: &row, perception: &self.perception, units: &live_units, busted: self.bust.busted, start });
        if let Some((from, to)) = transition {
            tracing::info!("pursuit: {from:?} -> {to:?} (heat {:.2}, bounty {}, {} units)", self.heat.heat, self.bounty.total(), live_units.len());
            out.events.push(PursuitEvent::StateChanged { from, to });
            if from == PursuitState::Idle && to == PursuitState::Detected {
                // a new pursuit starts with fresh sight timers (MW starts mTimeSinceAnyCopSawPerp at -5,
                // `AIPursuit.cpp:564`): sightings made while idle do not count toward evading it
                let witnessed_now = self.perception.seen;
                self.perception = PursuitPerception::new();
                if witnessed_now {
                    self.perception.update(0.0, &perp, &live_units, &row, input.los);
                }
            }
            if to == PursuitState::Detected {
                if let Some((a, b)) = self.heat.raise_to(self.config.start_heat.floor() as u32) {
                    out.events.push(PursuitEvent::HeatChanged { from: a, to: b });
                }
            }
            if to.is_over() {
                let result = PursuitResult {
                    outcome: to,
                    bounty: self.bounty.total(),
                    cost_to_state: self.bounty.cost_to_state(),
                    duration: self.state.total_time,
                    heat: self.heat.level(),
                    cops_destroyed: self.bounty.cops_destroyed,
                    cops_damaged: self.bounty.cops_damaged,
                    roadblocks_deployed: self.bounty.roadblocks_deployed,
                    roadblocks_rammed: self.bounty.roadblocks_rammed,
                    spike_strips: self.bounty.spike_strips,
                    cops_involved: self.dispatch.cops_involved,
                };
                tracing::info!("pursuit over: {result:?}");
                out.events.push(match to {
                    PursuitState::Busted => PursuitEvent::Busted,
                    _ => PursuitEvent::Escaped { bounty: result.bounty, duration: result.duration },
                });
                self.results.push(result);
            }
        }

        // 5. heat (not in cooldown) and bounty
        let state = self.state.state;
        let accumulate = matches!(state, PursuitState::Detected | PursuitState::Active | PursuitState::Evading);
        let bin = self.config.career_bin.min(row.scale_escalation_per_bucket.len().saturating_sub(1));
        self.heat.escalation_scale = row.scale_escalation_per_bucket.get(bin).copied().unwrap_or(1.0).max(1e-3);
        if let Some((a, b)) = self.heat.tick(dt, &self.tuning, accumulate) {
            tracing::info!("pursuit: heat level {a} -> {b}");
            out.events.push(PursuitEvent::HeatChanged { from: a, to: b });
        }
        self.bounty.tick(dt, &row, accumulate);

        // 6. dispatch and roadblocks
        let mut rng = std::mem::replace(&mut self.rng, Rng::new(1));
        // dispatch gets the wrecks too: it removes them once out of sight for a while (otherwise they pile up forever)
        let d = self.dispatch.update(DispatchInput { dt, state, perp: &perp, believed, perp_seen: seen, units: input.units, tuning: &row, road: input.road, rng: &mut rng, visible: input.visible });
        for req in d.spawns {
            let id = self.alloc();
            if req.roadblock.is_none() {
                self.bounty.cop_cars_deployed += u32::from(state.is_live());
            }
            out.spawns.push((id, req));
        }
        out.despawns.extend(d.despawns);
        out.events.extend(d.events);
        let r = self.roadblocks.update(RoadblockInput { dt, state, perp: &perp, believed, perp_seen: seen, units: &live_units, tuning: &row, road: input.road, rng: &mut rng, visible: input.visible });
        for req in r.spawns {
            let id = self.alloc();
            if let Some(rb) = req.roadblock {
                self.roadblocks.attach_unit(rb, id);
            }
            out.spawns.push((id, req));
        }
        if !r.spikes.is_empty() {
            self.bounty.spike_strips += r.spikes.len() as u32;
        }
        out.spike_strips.extend(r.spikes);
        out.despawns.extend(r.despawns);
        for e in &r.events {
            match e {
                PursuitEvent::RoadblockPlaced { .. } => self.bounty.roadblocks_deployed += 1,
                PursuitEvent::RoadblockRammed { .. } => self.bounty.roadblocks_rammed += 1,
                _ => {}
            }
            tracing::info!("pursuit: {e:?}");
        }
        out.events.extend(r.events);
        let released: HashSet<UnitId> = r.released.into_iter().collect();
        if self.roadblocks.heavy_placed.take().is_some() {
            self.support.heavy_roadblock_placed();
        }
        // heavy ground support (MW `RequestGroundSupport` / `UpdateSupportCops`)
        let s = self.support.update(SupportInput {
            dt,
            live: state.is_live(),
            pursuit_time: self.roadblocks.pursuit_time,
            time_since_seen: self.perception.time_since_seen,
            collapse: self.planner.collapse_active(),
            roadblock_active: !self.roadblocks.roadblocks.is_empty(),
            perp: &perp,
            units: &live_units,
            tuning: &row,
            road: input.road,
            rng: &mut rng,
            visible: input.visible,
        });
        for req in s.spawns {
            let id = self.alloc();
            self.support.attach(id);
            self.bounty.support_vehicles += 1;
            out.spawns.push((id, req));
        }
        if let Some(big) = s.heavy_roadblock {
            self.roadblocks.heavy_request = Some(big);
        }
        if let Some(t) = s.delay_roadblocks {
            self.roadblocks.request_cooldown = self.roadblocks.request_cooldown.max(t);
        }
        out.despawns.extend(s.despawns);
        out.events.extend(s.events);

        // 7. tactics for chase units (released roadblock cars join the chase)
        let mut chase = chase;
        for u in live_units.iter().filter(|u| u.in_roadblock && released.contains(&u.id)) {
            let mut u = *u;
            u.in_roadblock = false;
            chase.push(u);
        }
        // support cars are not in the formations (MW `IsSupportVehicle`): they drive their own goal
        let support: Vec<UnitSnapshot> = chase.iter().copied().filter(|u| self.support.goal(u.id).is_some()).collect();
        chase.retain(|u| self.support.goal(u.id).is_none());
        let mut assignments = self.planner.update(PlannerInput { dt, state, perp: &perp, believed, perp_seen: seen, units: &chase, tuning: &row, road: input.road, rng: &mut rng });
        for u in &support {
            let goal = self.support.goal(u.id).unwrap_or(Goal::Pursuit);
            assignments.push(Assignment { unit: u.id, goal, ..Default::default() });
            chase.push(*u);
        }
        for (unit, from, to) in self.planner.take_transitions() {
            tracing::debug!("pursuit: unit {unit} goal {from:?} -> {to:?}");
            out.events.push(PursuitEvent::GoalChanged { unit, from, to });
        }
        self.last_orders.clear();
        for a in &assignments {
            let Some(unit) = chase.iter().find(|u| u.id == a.unit) else { continue };
            let ai = self.ais.entry(a.unit).or_insert_with(|| PoliceVehicleAI::new(a.unit));
            let order = ai.update(UnitContext { dt, unit, assignment: a, perp: &perp, believed, perp_seen: seen, others: &chase, tuning: &row, road: input.road, rng: &mut rng });
            self.last_orders.insert(a.unit, order);
            out.orders.push((a.unit, order));
        }
        // roadblock cars hold their place, lights on
        for u in live_units.iter().filter(|u| u.in_roadblock && !released.contains(&u.id)) {
            let order = UnitOrder { goal: Goal::BlockRoute, target: u.position, hold: true, lights: true, ..Default::default() };
            self.last_orders.insert(u.id, order);
            out.orders.push((u.id, order));
        }
        self.rng = rng;
        out.despawns.sort_unstable();
        out.despawns.dedup();
        // MW `AICopManager::UpdateCopPriorities` (AICopManager.cpp:2035-2080): past the platform budget
        // the lowest-priority cop is recycled: priority = dot(direction from the player, player forward),
        // +1 when in view. We never remove a car the player can see.
        let mut active = live_units.iter().filter(|u| !out.despawns.contains(&u.id)).count() + out.spawns.len();
        let mut candidates: Vec<(f32, UnitId)> = live_units
            .iter()
            .filter(|u| !out.despawns.contains(&u.id) && !(input.visible)(u.position))
            .filter(|u| !out.spawns.iter().any(|(_, r)| r.roadblock.is_some()) || !u.in_roadblock)
            .map(|u| ((u.position - perp.position).normalize_or_zero().dot(perp.forward), u.id))
            .collect();
        candidates.sort_by(|a, b| a.0.total_cmp(&b.0));
        for (_, id) in candidates {
            if active <= PLATFORM_BUDGET_COP_CARS {
                break;
            }
            out.despawns.push(id);
            active -= 1;
            tracing::debug!("pursuit: unit {id} recycled (cop budget)");
        }
        self.ais.retain(|id, _| input.units.iter().any(|u| u.id == *id));

        // a finished pursuit resets for the next one once its cars have gone
        if state.is_over() && self.state.time_in_state > self.config.rearm_time.max(3.0) {
            tracing::info!("pursuit: re-armed after {state:?}");
            self.rearm_now();
            self.rearm = self.config.rearm_time;
        }
        out
    }

    /// Clear a finished pursuit so a new one can start (units stay; dispatch recycles them).
    fn rearm_now(&mut self) {
        self.state.reset();
        self.bust = BustManager::new();
        self.bounty = Bounty::default();
        self.planner = PoliceGoalPlanner::new();
        self.perception = PursuitPerception::new();
        // `destroyed` is kept: a wreck still lying in the world was already credited
    }

    /// A unit id for a car the host places itself (it joins the director's units the tick it appears).
    pub fn new_unit_id(&mut self) -> UnitId {
        self.alloc()
    }

    fn alloc(&mut self) -> UnitId {
        let id = self.next_unit;
        self.next_unit += 1;
        id
    }

    pub fn debug_view(&self) -> DebugView {
        DebugView {
            state: self.state.state,
            heat: self.heat.heat,
            heat_level: self.heat.level(),
            bounty: self.bounty.total(),
            time_in_state: self.state.time_in_state,
            time_since_seen: self.perception.time_since_seen,
            evade_level: self.state.evade_level,
            cooldown_remaining: self.state.cooldown_remaining,
            bust_timer: self.bust.timer,
            bust_meter: self.bust.meter(self.state.evade_level),
            last_known: self.perception.last_known_position,
            seeing: self.perception.seeing.len(),
            engaged: self.perception.engaged.len(),
            formation: self.planner.active_formation(),
            units: {
                let mut v: Vec<_> = self.last_orders.iter().map(|(id, o)| (*id, o.goal, o.target, o.desired_speed)).collect();
                v.sort_by_key(|x| x.0);
                v
            },
            roadblocks: self.roadblocks.roadblocks.iter().map(|r| (r.id, r.centre, r.units.len(), r.spikes)).collect(),
            spawn_timer: self.dispatch.spawn_timer,
            backup_timer: self.dispatch.backup_timer,
            budget: self.dispatch.unit_budget(self.tuning.heat(self.heat.level())),
            tuning_source: match &self.tuning.source {
                crate::tuning::TuningSource::Retail { sha1 } => format!("RETAIL {}", &sha1[..sha1.len().min(8)]),
                crate::tuning::TuningSource::Design => "DESIGN (no ATTRIBUTES.BIN)".into(),
            },
        }
    }
}
