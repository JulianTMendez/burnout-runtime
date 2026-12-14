//! `PoliceDispatch`: how many police a pursuit wants, when they spawn, where, and when they leave.
//!
//! SRC paths are relative to `nfsmw/src/Speed/Indep/Src/` (the MW decompilation root).
//! - `AI/Activities/AICopManager.cpp`: spawn distances (257-258), active cap (281), SpawnPursuitCar
//!   (800-838), SpawnPursuitIVehicle (855-989), SpawnVehicleBehindTarget (1005-1024), UpdatePatrols
//!   (1330-1437), UpdatePursuits (1824-1968).
//! - `AI/Common/AISpawnManager.cpp`: RespawnAvailable (55-80), GetSpawnLocation (96-134),
//!   CheckSpawnPosition (137-195).
//! - `AI/Common/AIPursuit.cpp`: spawn timers (661, 788-806, 1705), backup (1844-1846, 1925-1931),
//!   GetAdjustedCopCounts (2165-2221), CopRequest (2356-2457).
//!
//! DESIGN deviations: `UnitSnapshot` carries no cop kind or goal, so MW's per-type contingent
//! (`mCopContingent`) is not tracked and chase and patrol units are not told apart. Kinds are picked
//! by chance weight over the heat's adjusted counts. The wrecked-unit and far-unit despawn rules are
//! DESIGN (see the constants).
use crate::rng::Rng;
use crate::road::{ground_dir, walk_forward, RoadGraph, SectionId};
use crate::tuning::{constants, CopCount, HeatTuning};
use crate::types::{Goal, PerpSnapshot, PursuitEvent, PursuitState, SpawnRequest, UnitId, UnitSnapshot};
use glam::{Vec2, Vec3};
use std::collections::{HashMap, HashSet, VecDeque};

/// SRC AICopManager.cpp:281 (`mMaxActiveCopCars(8)`): cap on live police cars, chase and roadblock.
pub const MAX_ACTIVE_COP_CARS: usize = 8;
/// SRC AISpawnManager.cpp:185-187: other vehicles closer than 40 m (squared distance 1600) forbid a spawn.
const CLEARANCE_SQ: f32 = 1600.0;
/// SRC AIPursuit.cpp:797: the alternate fast spawn interval when more than two cops are needed.
const FAST_SPAWN_INTERVAL: f32 = 0.2;
/// SRC AIPursuit.cpp:790 (`mTotalCopsInvolved < 3`): the first group of attaches uses the first-four timer.
const FIRST_GROUP_SIZE: u32 = 3;
/// DESIGN: chase units further than this from the perp and out of sight are removed.
const CHASE_DESPAWN_DIST: f32 = 500.0;
/// SRC AISpawnManager.cpp:142 (`dist > mMaxSpawnDist`): idle units beyond the spawn ring are recycled.
const IDLE_DESPAWN_DIST: f32 = constants::COP_MAX_SPAWN_DIST;
/// DESIGN: a wrecked unit out of sight this long is removed.
const WRECK_DESPAWN_AFTER: f32 = 10.0;
/// DESIGN: a wreck still in sight is removed anyway after this long, so wrecks never pile up.
const WRECK_FORCE_DESPAWN_AFTER: f32 = 45.0;
/// DESIGN: horizon of the graph search that collects spawn-ring candidates.
const RING_PATH_LIMIT: f32 = 600.0;
/// DESIGN: cap on sections visited by the spawn-ring search.
const RING_NODE_LIMIT: usize = 2000;

/// Input for one dispatch tick. `visible` is the host's camera test: spawns must be where it is false,
/// and despawns only where it is false.
pub struct DispatchInput<'a> {
    pub dt: f32,
    pub state: PursuitState,
    pub perp: &'a PerpSnapshot,
    /// Last known perp position. Dispatch spawns around the perp itself (MW spawns around the target).
    pub believed: Option<Vec3>,
    pub perp_seen: bool,
    /// All live police units (chase, patrol and roadblock).
    pub units: &'a [UnitSnapshot],
    pub tuning: &'a HeatTuning,
    pub road: &'a dyn RoadGraph,
    pub rng: &'a mut Rng,
    /// Host: is this world point visible to the player's camera?
    pub visible: &'a dyn Fn(Vec3) -> bool,
}

/// What dispatch wants the host to do this tick.
#[derive(Debug, Clone, Default)]
pub struct DispatchOutput {
    pub spawns: Vec<SpawnRequest>,
    pub despawns: Vec<UnitId>,
    pub events: Vec<PursuitEvent>,
}

/// Spawn and backup timers for one pursuit, plus the patrol and chase spawn rules.
#[derive(Debug, Clone, Default)]
pub struct PoliceDispatch {
    /// Seconds until the next chase unit may spawn (MW `mSpawnCopTimer`).
    pub spawn_timer: f32,
    /// Seconds left before a requested backup wave is called (MW `mBackupCountdownTimer`).
    pub backup_timer: f32,
    /// MW `PS_BACKUP_REQUESTED`.
    pub backup_called: bool,
    /// MW `mTotalCopsInvolved`: chase units spawned in this pursuit.
    pub cops_involved: u32,
    /// MW `mFastSpawnNext`.
    pub fast_spawn_next: bool,
    /// Whether the previous tick was a live pursuit (to reset counters on a new one).
    pub in_pursuit: bool,
    wrecked_for: HashMap<UnitId, f32>,
}

impl PoliceDispatch {
    pub fn new() -> Self {
        Self::default()
    }

    /// Chase budget for a live pursuit at this heat: MW's `GetAdjustedCopCounts` wants
    /// `min(nominal non-heli cops, mNumCopsRequiredToEvade)` (AIPursuit.cpp:2189-2201). Chance is
    /// not a gate here: in MW it weights the type choice in `CopRequest` (AIPursuit.cpp:2432-2456).
    pub fn unit_budget(&self, tuning: &HeatTuning) -> usize {
        nominal_cops(&tuning.cops).min(tuning.full_engagement_cop_count) as usize
    }

    pub fn update(&mut self, input: DispatchInput) -> DispatchOutput {
        let DispatchInput { dt, state, perp, believed: _, perp_seen: _, units, tuning, road, rng, visible } = input;
        let mut out = DispatchOutput::default();
        let mut gone: HashSet<UnitId> = HashSet::new();

        // Wrecked units out of sight for a while are removed, in every state.
        self.wrecked_for.retain(|id, _| units.iter().any(|u| u.id == *id && u.wrecked));
        for u in units.iter().filter(|u| u.wrecked) {
            *self.wrecked_for.entry(u.id).or_insert(0.0) += dt;
        }
        for u in units.iter().filter(|u| u.wrecked) {
            let t = self.wrecked_for.get(&u.id).copied().unwrap_or(0.0);
            if t > WRECK_FORCE_DESPAWN_AFTER || (t > WRECK_DESPAWN_AFTER && !visible(u.position)) {
                mark_despawn(&mut out, &mut gone, u.id);
            }
        }

        let live = state.is_live();
        if live && !self.in_pursuit {
            // A new AIPursuit starts with an empty count and a zero spawn timer (AIPursuit.cpp:661).
            self.spawn_timer = 0.0;
            self.backup_timer = 0.0;
            self.backup_called = false;
            self.cops_involved = 0;
            self.fast_spawn_next = false;
        }
        self.in_pursuit = live;

        if state.is_over() {
            // Escaped or busted: everything outside the roadblock that the player cannot see goes.
            for u in units.iter().filter(|u| !u.in_roadblock) {
                if !visible(u.position) {
                    mark_despawn(&mut out, &mut gone, u.id);
                }
            }
            return out;
        }

        if live {
            for u in units.iter().filter(|u| !u.in_roadblock && !u.wrecked) {
                if dist_xz(u.position, perp.position) > CHASE_DESPAWN_DIST && !visible(u.position) {
                    mark_despawn(&mut out, &mut gone, u.id);
                }
            }
            let cooldown = state == PursuitState::Cooldown;
            let budget = if cooldown { tuning.num_patrol_cars as usize } else { self.unit_budget(tuning) };
            let engaged = units.iter().filter(|u| !u.in_roadblock && !u.wrecked && !gone.contains(&u.id)).count();

            self.tick_backup(dt, tuning, cooldown, engaged, &mut out);

            self.spawn_timer -= dt;
            let alive = alive_count(units, &gone);
            if self.spawn_timer <= 0.0 && engaged < budget && alive < MAX_ACTIVE_COP_CARS {
                let entries = adjusted_cop_counts(&tuning.cops, budget as u32);
                if let Some(kind) = pick_weighted_kind(&entries, rng) {
                    let others = others(units, &gone, &out.spawns);
                    let found = if cooldown {
                        ring_spawn(road, perp, &others, visible, rng, Heading::TowardPerp).map(|(p, f, s)| (p, f, s, Goal::Pursuit, "cooldown"))
                    } else {
                        let ahead = rng.chance(50.0);
                        match directional_spawn(road, perp, &others, visible, rng, ahead) {
                            Some((p, f, s)) if ahead => Some((p, f, s, Goal::Intercept, "intercept")),
                            Some((p, f, s)) => Some((p, f, s, Goal::Pursuit, "pursuit")),
                            None => ring_spawn(road, perp, &others, visible, rng, Heading::TowardPerp)
                                .map(|(p, f, s)| (p, f, s, Goal::Pursuit, "pursuit")),
                        }
                    };
                    if let Some((position, forward, section, goal, reason)) = found {
                        let needed = budget - engaged;
                        self.spawn_timer = self.next_spawn_interval(tuning, cooldown, needed);
                        self.cops_involved += 1;
                        out.spawns.push(SpawnRequest {
                            kind: kind.clone(),
                            position,
                            forward,
                            speed: perp.speed.max(0.0),
                            section: Some(section),
                            roadblock: None,
                            goal,
                        });
                        out.events.push(PursuitEvent::Dispatched { kind, count: 1, reason });
                    }
                }
            }
        } else {
            // Idle: keep `num_patrol_cars` patrol units on the road around the perp (AICopManager.cpp:1330-1369).
            for u in units.iter().filter(|u| !u.in_roadblock && !u.wrecked) {
                if dist_xz(u.position, perp.position) > IDLE_DESPAWN_DIST && !visible(u.position) {
                    mark_despawn(&mut out, &mut gone, u.id);
                }
            }
            let want = tuning.num_patrol_cars as usize;
            let have = units.iter().filter(|u| !u.in_roadblock && !u.wrecked && !gone.contains(&u.id)).count();
            let alive = alive_count(units, &gone);
            if have < want && alive < MAX_ACTIVE_COP_CARS {
                let entries = adjusted_cop_counts(&tuning.cops, want as u32);
                if let Some(kind) = pick_weighted_kind(&entries, rng) {
                    let others = others(units, &gone, &out.spawns);
                    // DESIGN: patrols enter facing the perp's area, so they cruise towards the player
                    if let Some((position, forward, section)) = ring_spawn(road, perp, &others, visible, rng, Heading::TowardPerp) {
                        out.spawns.push(SpawnRequest {
                            kind: kind.clone(),
                            position,
                            forward,
                            speed: 0.0,
                            section: Some(section),
                            roadblock: None,
                            goal: Goal::Patrol,
                        });
                        out.events.push(PursuitEvent::Dispatched { kind, count: 1, reason: "patrol" });
                    }
                }
            }
        }
        out
    }

    /// MW `CopRequest` timers (AIPursuit.cpp:788-806): the first three attaches use the first-four
    /// interval, then the cop interval, with the 0.2 s alternate when more than two cops are needed.
    fn next_spawn_interval(&mut self, tuning: &HeatTuning, cooldown: bool, needed: usize) -> f32 {
        if self.cops_involved < FIRST_GROUP_SIZE && !cooldown {
            return tuning.time_between_first_four_spawn;
        }
        if needed > 2 {
            if self.fast_spawn_next {
                self.fast_spawn_next = false;
                return FAST_SPAWN_INTERVAL;
            }
            self.fast_spawn_next = true;
        }
        tuning.time_between_cop_spawn
    }

    /// MW `AIPursuit::RequestBackup` countdown (AIPursuit.cpp:1844-1846, 1925-1931). Entered when no
    /// more than `num_cops_to_trigger_backup` cops are engaged; on expiry the backup is called and a
    /// new wave may spawn.
    fn tick_backup(&mut self, dt: f32, tuning: &HeatTuning, cooldown: bool, engaged: usize, out: &mut DispatchOutput) {
        if !self.backup_called && !cooldown && tuning.full_engagement_cop_count > 0 && engaged as u32 <= tuning.num_cops_to_trigger_backup {
            self.backup_called = true;
            self.backup_timer = tuning.backup_call_timer;
        }
        if self.backup_called {
            self.backup_timer -= dt;
            if self.backup_timer < 0.0 {
                self.backup_called = false;
                self.backup_timer = 0.0;
                self.spawn_timer = 0.0;
                out.events.push(PursuitEvent::BackupCalled);
            }
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Heading {
    /// Face the perp along the road (MW chase spawns).
    TowardPerp,
    /// Patrol: either way along the road.
    Random,
}

fn mark_despawn(out: &mut DispatchOutput, gone: &mut HashSet<UnitId>, id: UnitId) {
    if gone.insert(id) {
        out.despawns.push(id);
    }
}

fn alive_count(units: &[UnitSnapshot], gone: &HashSet<UnitId>) -> usize {
    units.iter().filter(|u| !u.wrecked && !gone.contains(&u.id)).count()
}

/// Positions that a new spawn must keep 40 m from: live units plus spawns already queued this tick.
fn others(units: &[UnitSnapshot], gone: &HashSet<UnitId>, queued: &[SpawnRequest]) -> Vec<Vec3> {
    units.iter().filter(|u| !gone.contains(&u.id)).map(|u| u.position).chain(queued.iter().map(|s| s.position)).collect()
}

fn xz(v: Vec3) -> Vec2 {
    Vec2::new(v.x, v.z)
}

fn dist_xz(a: Vec3, b: Vec3) -> f32 {
    xz(a).distance(xz(b))
}

pub(crate) fn is_heli(kind: &str) -> bool {
    kind.eq_ignore_ascii_case("copheli")
}

/// Sum of the non-helicopter counts (MW `nominal_cops`, AIPursuit.cpp:2192-2199).
pub(crate) fn nominal_cops(cops: &[CopCount]) -> u32 {
    cops.iter().filter(|c| !is_heli(&c.kind)).map(|c| c.count).sum()
}

/// MW `GetAdjustedCopCounts` (AIPursuit.cpp:2165-2221): the per-type share of `max_cops`, rounded
/// the same way (`count * want / nominal + 0.5`), helicopters left out.
pub(crate) fn adjusted_cop_counts(cops: &[CopCount], max_cops: u32) -> Vec<(&CopCount, u32)> {
    let mut nominal = nominal_cops(cops);
    let mut want = max_cops.min(nominal);
    let mut out = Vec::new();
    for c in cops.iter().filter(|c| !is_heli(&c.kind)) {
        if nominal == 0 {
            break;
        }
        let adjusted = ((c.count * want) as f32 / nominal as f32 + 0.5) as u32;
        if adjusted > 0 {
            out.push((c, adjusted));
            want = want.saturating_sub(adjusted);
            nominal -= c.count;
        }
    }
    out
}

/// MW `CopRequest` type choice (AIPursuit.cpp:2429-2456): chance-weighted, a chance of 0 meaning 100.
pub(crate) fn pick_weighted_kind(entries: &[(&CopCount, u32)], rng: &mut Rng) -> Option<String> {
    let weights: Vec<u32> = entries.iter().map(|(c, _)| if c.chance == 0 { 100 } else { c.chance }).collect();
    let total: u32 = weights.iter().sum();
    if total == 0 {
        return None;
    }
    let mut r = rng.index(total as usize) as i64;
    for ((c, _), w) in entries.iter().zip(weights) {
        r -= w as i64;
        if r < 0 {
            return Some(c.kind.clone());
        }
    }
    None
}

/// The section a pursuit is anchored on: the perp's own, else the nearest.
pub(crate) fn start_section(road: &dyn RoadGraph, perp: &PerpSnapshot) -> Option<SectionId> {
    match perp.section {
        Some(s) if (s as usize) < road.section_count() => Some(s),
        _ => road.nearest(perp.position),
    }
}

/// Ground-plane direction of travel (MW `AICopManager.cpp:934-945`: below 1 m/s use the forward vector).
pub(crate) fn travel_dir(perp: &PerpSnapshot) -> Vec2 {
    let v = xz(perp.velocity);
    if v.length() >= 1.0 {
        return v.normalize();
    }
    xz(perp.forward).normalize_or_zero()
}

/// A section centre is a valid spawn if it is drivable, 150-400 m (xz) from the perp
/// (`AISpawnManager.cpp:142`, `AICopManager.cpp:257-258`), out of sight, and 40 m from other units.
fn spawn_ok(road: &dyn RoadGraph, s: SectionId, perp: &PerpSnapshot, others: &[Vec3], visible: &dyn Fn(Vec3) -> bool) -> Option<Vec3> {
    if road.is_junction(s) || road.is_blocked(s) {
        return None;
    }
    let c = road.centre(s);
    let d = dist_xz(c, perp.position);
    if !(constants::COP_MIN_SPAWN_DIST..=constants::COP_MAX_SPAWN_DIST).contains(&d) {
        return None;
    }
    if visible(c) {
        return None;
    }
    if others.iter().any(|o| o.distance_squared(c) < CLEARANCE_SQ) {
        return None;
    }
    Some(c)
}

/// Chase spawn along the perp's route (MW `GetSpawnPositionAheadOfTarget`, AICopManager.cpp:753-798):
/// walk the network ahead of the perp (interceptors) or behind it (chasers). The car faces back toward
/// the perp along the route.
pub(crate) fn directional_spawn(
    road: &dyn RoadGraph,
    perp: &PerpSnapshot,
    others: &[Vec3],
    visible: &dyn Fn(Vec3) -> bool,
    rng: &mut Rng,
    ahead: bool,
) -> Option<(Vec3, Vec3, SectionId)> {
    let s0 = start_section(road, perp)?;
    let heading = travel_dir(perp);
    if heading == Vec2::ZERO {
        return None;
    }
    let dir = if ahead { heading } else { -heading };
    let path = walk_forward(road, s0, dir, constants::COP_MAX_SPAWN_DIST);
    let picks: Vec<(usize, Vec3)> = (1..path.len()).filter_map(|k| spawn_ok(road, path[k], perp, others, visible).map(|c| (k, c))).collect();
    let (k, c) = *picks.get(rng.index(picks.len()))?;
    let toward = ground_dir(c, road.centre(path[k - 1]));
    if toward == Vec2::ZERO {
        return None;
    }
    Some((c, Vec3::new(toward.x, 0.0, toward.y), path[k]))
}

/// Breadth-first sections around the start, each with its BFS parent (the step back toward the perp).
fn ring_sections(road: &dyn RoadGraph, start: SectionId) -> Vec<(SectionId, SectionId)> {
    let mut seen: HashSet<SectionId> = HashSet::from([start]);
    let mut queue: VecDeque<(SectionId, SectionId, f32)> = VecDeque::from([(start, start, 0.0)]);
    let mut out = Vec::new();
    while let Some((s, parent, run)) = queue.pop_front() {
        out.push((s, parent));
        if out.len() >= RING_NODE_LIMIT {
            break;
        }
        for n in road.neighbours(s) {
            if road.is_blocked(n) || !seen.insert(n) {
                continue;
            }
            let next_run = run + dist_xz(road.centre(s), road.centre(n));
            if next_run <= RING_PATH_LIMIT {
                queue.push_back((n, s, next_run));
            }
        }
    }
    out
}

/// A random valid section in the 150-400 m ring (MW `GetSpawnLocation` on random road segments,
/// `AISpawnManager.cpp:96-134`, and the cooldown branch of `SpawnPursuitIVehicle`,
/// `AICopManager.cpp:861-874`).
fn ring_spawn(
    road: &dyn RoadGraph,
    perp: &PerpSnapshot,
    others: &[Vec3],
    visible: &dyn Fn(Vec3) -> bool,
    rng: &mut Rng,
    heading: Heading,
) -> Option<(Vec3, Vec3, SectionId)> {
    let s0 = start_section(road, perp)?;
    let picks: Vec<(SectionId, SectionId, Vec3)> = ring_sections(road, s0)
        .into_iter()
        .filter_map(|(s, parent)| spawn_ok(road, s, perp, others, visible).map(|c| (s, parent, c)))
        .collect();
    if picks.is_empty() {
        return None;
    }
    let (s, parent, c) = picks[rng.index(picks.len())];
    let mut dir = ground_dir(c, road.centre(parent));
    if heading == Heading::Random && rng.chance(50.0) {
        dir = -dir;
    }
    if dir == Vec2::ZERO {
        return None;
    }
    Some((c, Vec3::new(dir.x, 0.0, dir.y), s))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn adjusted_counts_follow_mw_rounding() {
        let cops = vec![
            CopCount { kind: "a".into(), count: 3, chance: 100 },
            CopCount { kind: "b".into(), count: 2, chance: 100 },
            CopCount { kind: "copheli".into(), count: 1, chance: 0 },
        ];
        let adj = adjusted_cop_counts(&cops, 4);
        assert_eq!(adj.iter().map(|(_, n)| *n).collect::<Vec<_>>(), vec![2, 2]);
        assert_eq!(nominal_cops(&cops), 5);
    }
}
