//! Global police tactics: the director calls [`PoliceGoalPlanner::update`] once per tick and gets one
//! [`Assignment`] per chase unit (goal, formation slot, optional explicit target). Driving the car
//! is [`crate::unit`]'s job.
//!
//! # Frames
//! Formation and role geometry is in the **perp's frame**: `Assignment::slot.x` is metres to the
//! perp's right, `slot.y` metres ahead (negative = behind). Right is `forward x Y` (flattened to the
//! ground), which is the runtime convention `x = left, y = up, z = forward, right-handed`
//! (`crates/vehicle_sim/src/drift.rs:7`), so a perp heading +z has its right side at -x. MW's
//! formation offsets (`AIPursuit.cpp`, `base_pos` / `AddTargetOffset`) use the same signs for x
//! (`+x` = the side `AIActionRam.cpp` GetSeekPosition calls `targetSide`) and z for forward.
//! When the perp is not seen, the reference point is the believed position ([`reference_point`]).
//!
//! # Goals: activation, execution, exit
//! Execution (steering, speed) is in [`crate::unit`]; the table below says when the planner picks a
//! goal and when it lets go. "Min time" is [`MIN_GOAL_TIME`] (DESIGN); RECOVER and DISENGAGE, and
//! anything assigned by a formation, bypass it.
//!
//! | Goal | Activation | Exit |
//! |---|---|---|
//! | PATROL | state `Idle` | any other state |
//! | INVESTIGATE | state `Detected` and perp not seen; target = believed position | perp seen (chase roles) or state changes |
//! | PURSUIT | nearest chase unit behind the perp (first one only), slot (0, -6) | role change after min time |
//! | INTERCEPT | unit ahead of the perp, or alongside it (|x| > 4 and y > -10) | role change; formation / RAM preempt |
//! | RAM | nearest chase unit, perp seen, within [`RAM_RANGE`] (25 m); formation finisher (PIT / BOX_IN / ROLLING_BLOCK) and collapse ring | perp out of range, or finisher window ends |
//! | BOX_IN | unit assigned a slot of the active BOX_IN / PIT / ROLLING_BLOCK formation | leaves the formation (candidate range 60 m) |
//! | BLOCK_ROUTE | the nearest unit more than [`BLOCK_AHEAD`] (80 m) ahead of a moving perp; target = where the perp's route reaches that distance | role change after min time |
//! | SUPPORT | trailing units behind the first pursuer, and every unit of FOLLOW / STAGGER_FOLLOW / HERD formations | leaves formation / role change |
//! | REGROUP | more than [`REGROUP_DISTANCE`] (250 m) away, or behind the perp and facing away | back within range |
//! | SEARCH | state `Searching` or `Cooldown`; distinct road section near the believed position | state changes (cycles to the next section on arrival) |
//! | DISENGAGE | wrecked, or state `Escaped` / `Busted` | never (host despawns) |
//! | RECOVER | crashing or `stuck_time > 2 s` | not stuck any more (min time) |
//!
//! # Formations (MW `AIPursuit`)
//! [`formation_def`] carries the MW offset tables for PIT, BOX_IN, ROLLING_BLOCK, FOLLOW,
//! STAGGER_FOLLOW and HERD. Selection ([`PoliceGoalPlanner::start_formation`]) follows
//! `AIPursuit::UpdateFormation`: on odd attempts a weighted pick from `tuning.formations`
//! (`randomWeight`), on even attempts STAGGER_FOLLOW with `stagger_formation_time`; duration is the
//! chosen duration plus `rand(0, 3)`. Slots: [`assign_slots`] (`EvenOutOffsets` +
//! `AssignClosestOffsets`). The finisher: a cop within 4 m of its slot counts as in position; the
//! in-formation timer fills while the average error is small and, once it reaches the time to
//! finisher, the formation switches to RAM on the in-position offsets for the finisher window.
//! COLLAPSE: while the perp is slower than `collapse_speed` and a formation cop is engaged, the
//! nearest `max_cops_collapsing` cops close on a ring ([`collapse_ring`]).
//!
//! # Coordination
//! Roles are chosen so no two units share a target: one lead behind, one or more intercepting from
//! ahead or alongside, one blocking far ahead, the rest trailing. Targets closer than
//! [`DEADLOCK_DISTANCE`] (6 m) are pushed apart: explicit targets sideways, slots laterally, and a
//! unit with no explicit target falls back to SUPPORT in a separate slot.
use crate::rng::Rng;
use crate::road::{self, RoadGraph, SectionId};
use crate::tuning::HeatTuning;
use crate::types::{
    Assignment, FormationKind, Goal, PerpSnapshot, PursuitState, UnitId, UnitSnapshot,
};
use glam::{Vec2, Vec3};
use std::collections::{HashMap, HashSet, VecDeque};

/// Minimum seconds a unit keeps its goal before the planner may change it (DESIGN).
pub const MIN_GOAL_TIME: f32 = 1.5;
/// Two targets closer than this are a deadlock to be broken (brief).
pub const DEADLOCK_DISTANCE: f32 = 6.0;
/// SRC `AIPursuit.cpp:1221` `kFormationCandidateDistance`.
pub const FORMATION_CANDIDATE_DISTANCE: f32 = 60.0;
/// SRC `AIPursuit.cpp` UpdateFormation: `distanceToTarget < 4.0f` means in position.
pub const IN_POSITION_DISTANCE: f32 = 4.0;
/// SRC `KPH2MPS(5.0f)`: below this the perp's heading is its body forward, above it its velocity
/// (`AIActionRam.cpp` GetSeekPosition, `AIPursuit.cpp` SetupCollapse).
pub const MOTION_SPEED_THRESHOLD: f32 = 5.0 / 3.6;
/// Brief: RAM is the nearest unit within this distance while the perp is seen (DESIGN range).
pub const RAM_RANGE: f32 = 25.0;
/// Brief: BLOCK_ROUTE needs a unit this far ahead of the perp.
pub const BLOCK_AHEAD: f32 = 80.0;
/// Brief: REGROUP beyond this distance.
pub const REGROUP_DISTANCE: f32 = 250.0;
/// Radius of the road sections SEARCH spreads over around the believed position (DESIGN).
pub const SEARCH_RADIUS: f32 = 150.0;
/// Pursuit lead's slot: a few metres directly behind the perp (DESIGN).
pub const PURSUIT_OFFSET: f32 = -6.0;
/// First trailing SUPPORT slot and the spacing between trailing slots (DESIGN).
pub const SUPPORT_OFFSET: f32 = -14.0;
pub const SUPPORT_SPACING: f32 = 8.0;
/// Herd crowding distance. MW computes it from the lane profile (`AIPursuit.cpp` HerdFormation::Update);
/// the road graph here has no lane profile, so the middle of MW's 1..3 clamp is used (DESIGN).
pub const HERD_CROWD: f32 = 2.0;
/// Seconds a stuck unit waits before RECOVER (brief).
pub const STUCK_TIME: f32 = 2.0;

/// MW `PursuitFormation` base defaults (`AIPursuit.cpp:88-99`): tolerance 1.0, finisher time 2.0,
/// time to finisher 4.0.
const TOLERANCE_DEFAULT: f32 = 1.0;
const FINISHER_TIME_DEFAULT: f32 = 2.0;
const TIME_TO_FINISHER_DEFAULT: f32 = 4.0;
/// SRC `PitFormation::GetTimeToFinisher` (1.2 s) and `GetFinisherTolerance` (0.5).
const PIT_TIME_TO_FINISHER: f32 = 1.2;
const PIT_TOLERANCE: f32 = 0.5;

/// Input for one planner tick. `units` are the chase units only (the director excludes roadblock
/// units). `believed` is where the cops think the perp is; it is used whenever `perp_seen` is false.
pub struct PlannerInput<'a> {
    pub dt: f32,
    pub state: PursuitState,
    pub perp: &'a PerpSnapshot,
    /// Where cops believe the perp is (None = no idea). Use THIS, not perp.position, whenever the perp is unseen.
    pub believed: Option<Vec3>,
    pub perp_seen: bool,
    pub units: &'a [UnitSnapshot],
    pub tuning: &'a HeatTuning,
    pub road: &'a dyn RoadGraph,
    pub rng: &'a mut Rng,
}

/// Ground position of the perp as the cops reason about it, and the heading they assume.
pub fn reference_point(perp: &PerpSnapshot, believed: Option<Vec3>, perp_seen: bool) -> Vec3 {
    if perp_seen {
        perp.position
    } else {
        believed.unwrap_or(perp.position)
    }
}

/// Drop the vertical component.
pub fn flat(v: Vec3) -> Vec3 {
    Vec3::new(v.x, 0.0, v.z)
}

/// Unit ground direction; +Z when degenerate.
pub fn flat_dir(v: Vec3) -> Vec3 {
    let f = flat(v).normalize_or_zero();
    if f == Vec3::ZERO { Vec3::Z } else { f }
}

/// Right-hand side of a heading on the ground: `forward x Y`. For forward +z this is -x (see the
/// module docs). Degenerate input falls back to the right of +z.
pub fn perp_right(forward: Vec3) -> Vec3 {
    let r = flat(forward).cross(Vec3::Y).normalize_or_zero();
    if r == Vec3::ZERO { Vec3::NEG_X } else { r }
}

/// The direction a car is actually moving: its velocity once above [`MOTION_SPEED_THRESHOLD`],
/// else its body forward (SRC `AIActionRam.cpp` GetSeekPosition).
pub fn motion_dir(forward: Vec3, velocity: Vec3) -> Vec3 {
    let v = flat(velocity);
    if v.length() >= MOTION_SPEED_THRESHOLD {
        flat_dir(v)
    } else {
        flat_dir(forward)
    }
}

/// A perp-relative frame: `origin` on the ground, `fwd` and `right` flat unit vectors.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Frame {
    pub origin: Vec3,
    pub fwd: Vec3,
    pub right: Vec3,
}

impl Frame {
    pub fn new(origin: Vec3, dir: Vec3) -> Self {
        let fwd = flat_dir(dir);
        Frame {
            origin,
            fwd,
            right: perp_right(fwd),
        }
    }
    /// Slot (x right, y ahead) to a world point; height from `origin`.
    pub fn to_world(&self, slot: Vec2) -> Vec3 {
        self.origin + self.right * slot.x + self.fwd * slot.y
    }
    /// World point to slot coordinates (ground only).
    pub fn to_local(&self, p: Vec3) -> Vec2 {
        let d = flat(p - self.origin);
        Vec2::new(d.dot(self.right), d.dot(self.fwd))
    }
}

/// One MW `TargetOffset`: the slot's position (scaled when `scaled`), its priority
/// (`mMinTargets`), and the finisher contact point (`mInPositionOffset`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SlotDef {
    pub base: Vec2,
    pub priority: u8,
    pub in_position: Vec2,
    pub scaled: bool,
}

/// A formation's slot table and finisher parameters.
#[derive(Debug, Clone, PartialEq)]
pub struct FormationDef {
    pub kind: FormationKind,
    pub slots: Vec<SlotDef>,
    pub max_cops: usize,
    pub has_finisher: bool,
    pub min_finisher_cops: usize,
    /// `GetTimeToFinisher()`: in-formation time needed before the finisher is attempted.
    pub time_to_finisher: f32,
    /// `GetFinisherTolerance()`.
    pub finisher_tolerance: f32,
    /// `GetFinisherTime()`: the finisher window (MW breaker timer).
    pub finisher_time: f32,
    /// `ftight`: how far scaled slots close in as the finisher nears (0 = fixed).
    pub shrink: f32,
    /// Goal while positioning.
    pub goal: Goal,
}

impl FormationDef {
    /// Slot offset (perp frame) for slot `idx`. `finisher` = `TimeToFinisherAttempt / GetTimeToFinisher`,
    /// 1 at the start of the formation and 0 at the finisher attempt (MW `BoxInFormation::Update`).
    pub fn offset(&self, idx: usize, finisher: f32) -> Vec2 {
        let s = self.slots[idx];
        if !s.scaled {
            return s.base;
        }
        let scale = finisher * self.shrink + (1.0 - self.shrink);
        s.base * scale
    }
}

fn slot(x: f32, y: f32, priority: u8, in_x: f32, in_y: f32, scaled: bool) -> SlotDef {
    SlotDef {
        base: Vec2::new(x, y),
        priority,
        in_position: Vec2::new(in_x, in_y),
        scaled,
    }
}

/// MW formation tables (`AIPursuit.cpp` BoxInFormation :160, RollingBlockFormation :229,
/// FollowFormation :316, StaggerFollowFormation :362, PitFormation :384, HerdFormation :470).
/// Tightness comes from the tuning, as MW reads it from `pursuitlevels`.
pub fn formation_def(kind: FormationKind, t: &HeatTuning) -> FormationDef {
    match kind {
        FormationKind::Pit => FormationDef {
            kind,
            // SRC PitFormation: (4, -2.7) with in-position (-10, -2.7), and mirrored.
            slots: vec![
                slot(4.0, -2.7, 1, -10.0, -2.7, false),
                slot(-4.0, -2.7, 1, 10.0, -2.7, false),
            ],
            max_cops: 1,
            has_finisher: true,
            // SetMinFinisherCops is not called for PIT in MW; one cop is the maximum (DESIGN).
            min_finisher_cops: 1,
            time_to_finisher: PIT_TIME_TO_FINISHER,
            finisher_tolerance: PIT_TOLERANCE,
            finisher_time: FINISHER_TIME_DEFAULT,
            shrink: 0.0,
            goal: Goal::BoxIn,
        },
        FormationKind::BoxIn => {
            let tight = t.boxin_tightness;
            let fscale = 0.7 - tight * 0.5;
            let foff = 2.0 - tight * 5.0;
            FormationDef {
                kind,
                // SRC BoxInFormation::BoxInFormation / getPosition base_pos.
                slots: vec![
                    slot(0.0, 14.0, 1, 0.0, foff, true),
                    slot(-3.5, 0.0, 2, -3.5 * fscale, 0.0, true),
                    slot(3.5, 0.0, 2, 3.5 * fscale, 0.0, true),
                    slot(0.0, -7.5, 4, 0.0, -7.5 * fscale, true),
                ],
                max_cops: 4,
                has_finisher: true,
                min_finisher_cops: 2,
                time_to_finisher: TIME_TO_FINISHER_DEFAULT,
                finisher_tolerance: TOLERANCE_DEFAULT,
                finisher_time: t.boxin_duration,
                shrink: 0.2 + tight * 0.2,
                goal: Goal::BoxIn,
            }
        }
        FormationKind::RollingBlock => {
            let tight = t.rolling_block_tightness;
            let fscale = 1.0 - tight * 0.8;
            let foff = 2.0 - tight * 5.0;
            let base = [
                (0.0, 14.0, 1u8),
                (-2.5, 14.0, 2),
                (2.5, 10.0, 2),
                (-5.0, 14.0, 3),
                (5.0, 14.0, 3),
            ];
            FormationDef {
                kind,
                slots: base
                    .iter()
                    .map(|&(x, y, p)| slot(x, y, p, x * fscale, foff, true))
                    .collect(),
                max_cops: 4,
                has_finisher: true,
                min_finisher_cops: 2,
                time_to_finisher: TIME_TO_FINISHER_DEFAULT,
                finisher_tolerance: TOLERANCE_DEFAULT,
                finisher_time: t.rolling_block_duration,
                shrink: tight * 0.4,
                goal: Goal::BoxIn,
            }
        }
        // HELI_PURSUIT reuses FollowFormation in MW (`AIPursuit::InitFormation`).
        FormationKind::Follow | FormationKind::HeliPursuit => FormationDef {
            kind,
            slots: vec![
                slot(0.0, -13.0, 1, 0.0, 0.0, false),
                slot(3.5, -13.0, 2, 0.0, 0.0, false),
                slot(-3.5, -13.0, 2, 0.0, 0.0, false),
                slot(0.0, -17.0, 3, 0.0, 0.0, false),
                slot(3.5, -17.0, 4, 0.0, 0.0, false),
                slot(-3.5, -17.0, 4, 0.0, 0.0, false),
            ],
            max_cops: 6,
            has_finisher: false,
            min_finisher_cops: 0,
            time_to_finisher: TIME_TO_FINISHER_DEFAULT,
            finisher_tolerance: TOLERANCE_DEFAULT,
            finisher_time: FINISHER_TIME_DEFAULT,
            shrink: 0.0,
            goal: Goal::Support,
        },
        FormationKind::StaggerFollow => FormationDef {
            kind,
            slots: vec![
                slot(0.0, -13.0, 1, 0.0, 0.0, false),
                slot(0.0, 13.0, 1, 0.0, 0.0, false),
                slot(3.5, -13.0, 2, 0.0, 0.0, false),
                slot(-3.5, 13.0, 2, 0.0, 0.0, false),
                slot(-3.5, -13.0, 3, 0.0, 0.0, false),
                slot(3.5, 13.0, 3, 0.0, 0.0, false),
            ],
            max_cops: 6,
            has_finisher: false,
            min_finisher_cops: 0,
            time_to_finisher: TIME_TO_FINISHER_DEFAULT,
            finisher_tolerance: TOLERANCE_DEFAULT,
            finisher_time: FINISHER_TIME_DEFAULT,
            shrink: 0.0,
            goal: Goal::Support,
        },
        FormationKind::Herd => FormationDef {
            kind,
            slots: vec![
                slot(-HERD_CROWD, 0.0, 1, 0.0, 0.0, false),
                slot(-HERD_CROWD, 5.0, 2, 0.0, 0.0, false),
                slot(-HERD_CROWD, -5.0, 3, 0.0, 0.0, false),
            ],
            max_cops: 3,
            has_finisher: false,
            min_finisher_cops: 0,
            time_to_finisher: TIME_TO_FINISHER_DEFAULT,
            finisher_tolerance: TOLERANCE_DEFAULT,
            finisher_time: FINISHER_TIME_DEFAULT,
            shrink: 0.0,
            goal: Goal::Support,
        },
    }
}

/// MW `cheap_atan_like_function` (`AIPursuit.cpp:1223`), used to order cops around the ring.
fn cheap_atan_like(f: f32, s: f32) -> f32 {
    if f == 0.0 && s == 0.0 {
        return 0.0;
    }
    if f > 0.0 {
        if s > 0.0 {
            if f > s { s / f } else { 2.0 - f / s }
        } else if f > -s {
            s / f
        } else {
            -2.0 - f / s
        }
    } else if s > 0.0 {
        if -f > s { s / f + 4.0 } else { 2.0 - f / s }
    } else if -f > -s {
        s / f - 4.0
    } else {
        -2.0 - f / s
    }
}

/// MW `AIPursuit::EvenOutOffsets` (`AIPursuit.cpp:1047`) followed by `AssignClosestOffsets`
/// (`:1095`). `cops` are perp-frame positions of the candidate cops. Returns `(cop index, slot
/// index)` pairs; each cop gets at most one slot.
///
/// Deviation (DESIGN): MW's furthest-first loop stops when every remaining distance is zero, so a
/// cop standing exactly on its slot would never be assigned. Here the furthest cop is taken even
/// at distance zero.
pub fn assign_slots(def: &FormationDef, finisher: f32, cops: &[Vec2]) -> Vec<(usize, usize)> {
    let n_slots = def.slots.len();
    let offsets: Vec<Vec2> = (0..n_slots).map(|s| def.offset(s, finisher)).collect();

    let mut chosen: Vec<usize> = Vec::new();
    let mut taken = vec![false; n_slots];
    while cops.len() > chosen.len() && chosen.len() < def.max_cops {
        let mut best: Option<usize> = None;
        let mut best_priority = 0u8;
        let mut best_distance = 0.0f32;
        for i in 0..n_slots {
            if taken[i] {
                continue;
            }
            if best.is_none() || def.slots[i].priority <= best_priority {
                let combined: f32 = cops.iter().map(|c| c.distance(offsets[i])).sum();
                if best.is_none() || combined <= best_distance {
                    best = Some(i);
                    best_distance = combined;
                    best_priority = def.slots[i].priority;
                }
            }
        }
        let Some(b) = best else { break };
        taken[b] = true;
        chosen.push(b);
    }

    let n_c = cops.len();
    let n_o = chosen.len();
    if n_c == 0 || n_o == 0 {
        return Vec::new();
    }
    // MW scales z (forward) by 0.25 before measuring: longitudinal error counts less than lateral.
    let key = |p: Vec2| Vec2::new(p.x, p.y * 0.25);
    let dist: Vec<Vec<f32>> = (0..n_c)
        .map(|i| {
            (0..n_o)
                .map(|j| key(cops[i]).distance(key(offsets[chosen[j]])))
                .collect()
        })
        .collect();
    let mut cop_free = vec![true; n_c];
    let mut off_free = vec![true; n_o];
    let mut out = Vec::new();
    loop {
        // The free cop whose furthest free offset is furthest away (MW copOffsetMaximums).
        let mut cur: Option<(usize, f32)> = None;
        for i in (0..n_c).filter(|&i| cop_free[i]) {
            let m = (0..n_o)
                .filter(|&j| off_free[j])
                .map(|j| dist[i][j])
                .fold(f32::NEG_INFINITY, f32::max);
            if m.is_finite() && cur.is_none_or(|(_, best)| m > best) {
                cur = Some((i, m));
            }
        }
        let Some((c, _)) = cur else { break };
        // That cop's furthest free offset.
        let mut far: Option<(usize, f32)> = None;
        for j in (0..n_o).filter(|&j| off_free[j]) {
            if far.is_none_or(|(_, best)| dist[c][j] > best) {
                far = Some((j, dist[c][j]));
            }
        }
        let Some((j, _)) = far else { break };
        // The free cop closest to that offset takes it.
        let mut near: Option<(usize, f32)> = None;
        for i in (0..n_c).filter(|&i| cop_free[i]) {
            if near.is_none_or(|(_, best)| dist[i][j] < best) {
                near = Some((i, dist[i][j]));
            }
        }
        let Some((k, _)) = near else { break };
        out.push((k, chosen[j]));
        cop_free[k] = false;
        off_free[j] = false;
        if !off_free.iter().any(|f| *f) || !cop_free.iter().any(|f| *f) {
            break;
        }
    }
    out
}

/// MW `AIPursuit::SetupCollapse` + `AssignCopsInCircle` (`AIPursuit.cpp:1239`, `:1268`): ring
/// points for cops closing on a slow perp. The `max_inner` nearest cops take the inner ring; any
/// farther cops take the outer ring. Ring positions are returned in the perp frame (x right, y
/// ahead).
pub fn collapse_ring(
    cops: &[Vec2],
    max_inner: usize,
    inner_radius: f32,
    outer_radius: f32,
) -> Vec<(usize, Vec2)> {
    let inner = inner_radius.max(3.0);
    let outer = outer_radius.max(inner + 1.0);
    if cops.is_empty() {
        return Vec::new();
    }
    let mut order: Vec<usize> = (0..cops.len()).collect();
    let mut out = Vec::new();
    if cops.len() > max_inner {
        // Farthest first (DESIGN reading of MW's distance predicate): the outer ring takes the
        // farthest cops, the nearest `max_inner` take the inner ring.
        order.sort_by(|a, b| cops[*b].length().total_cmp(&cops[*a].length()));
        let outer_n = cops.len() - max_inner;
        out.extend(ring(&order[..outer_n], outer, cops));
        order = order[outer_n..].to_vec();
    }
    out.extend(ring(&order, inner, cops));
    out
}

/// `AssignCopsInCircle`: the frontmost cop (smallest |angle|) takes the ring point at angle 0 and
/// the rest follow around the circle in angle order.
fn ring(idx: &[usize], radius: f32, cops: &[Vec2]) -> Vec<(usize, Vec2)> {
    if idx.is_empty() {
        return Vec::new();
    }
    let mut ids: Vec<(usize, f32)> = idx
        .iter()
        .map(|&i| (i, cheap_atan_like(cops[i].y, cops[i].x)))
        .collect();
    ids.sort_by(|a, b| a.1.total_cmp(&b.1));
    let n = ids.len();
    let mut frontmost = 0usize;
    let mut smallest = 4.0f32;
    for (k, (_, a)) in ids.iter().enumerate() {
        if a.abs() < smallest {
            smallest = a.abs();
            frontmost = k;
        }
    }
    let step = std::f32::consts::TAU / n as f32;
    (0..n)
        .map(|i| {
            let angle = i as f32 * step;
            let index = (i + frontmost) % n;
            (
                ids[index].0,
                Vec2::new(angle.sin() * radius, angle.cos() * radius),
            )
        })
        .collect()
}

/// A formation-assigned role for one unit.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Role {
    goal: Goal,
    slot: Vec2,
    kind: FormationKind,
}

/// A chase unit's perp-frame data for this tick.
#[derive(Debug, Clone, Copy)]
struct Local {
    /// Index into the `units` slice (also the index into `locals`).
    idx: usize,
    /// x right, y ahead, relative to the reference point.
    local: Vec2,
    /// Ground distance to the reference point.
    dist: f32,
    /// Heading is opposite to the perp's.
    wrong_way: bool,
}

/// Per-unit planner memory.
#[derive(Debug, Clone, Copy)]
struct UnitPlan {
    goal: Goal,
    time_in_goal: f32,
    formation_held: bool,
    search_pick: Option<usize>,
}

impl UnitPlan {
    fn new() -> Self {
        // Time in goal starts at the minimum so a unit's first goal is taken at once.
        UnitPlan {
            goal: Goal::Patrol,
            time_in_goal: MIN_GOAL_TIME,
            formation_held: false,
            search_pick: None,
        }
    }
}

/// The formation in progress (MW `mBreakerTimer`, `mInFormationTimer`, `mActiveFormationTime`).
struct ActiveFormation {
    def: FormationDef,
    /// Seconds left before a new formation is picked (MW `mActiveFormationTime`).
    time_left: f32,
    /// MW `mInFormationTimer`.
    in_formation: f32,
    /// MW `mBreakerTimer`: seconds into the finisher window, None before it starts.
    finisher: Option<f32>,
}

/// The planner. One per pursuit.
pub struct PoliceGoalPlanner {
    formation: Option<ActiveFormation>,
    /// MW `mFormationAttemptCount`.
    attempts: u32,
    plans: HashMap<UnitId, UnitPlan>,
    transitions: Vec<(UnitId, Goal, Goal)>,
    last_state: Option<PursuitState>,
    collapse_active: bool,
}

impl Default for PoliceGoalPlanner {
    fn default() -> Self {
        Self::new()
    }
}

impl PoliceGoalPlanner {
    pub fn new() -> Self {
        Self {
            formation: None,
            attempts: 0,
            plans: HashMap::new(),
            transitions: Vec::new(),
            last_state: None,
            collapse_active: false,
        }
    }

    /// The formation in progress and the seconds it has left.
    /// A collapse (cops closing on a slow perp) is under way.
    pub fn collapse_active(&self) -> bool {
        self.collapse_active
    }

    pub fn active_formation(&self) -> Option<(FormationKind, f32)> {
        self.formation
            .as_ref()
            .map(|f| (f.def.kind, f.time_left.max(0.0)))
    }

    /// Goal changes since the last call: (unit, from, to).
    pub fn take_transitions(&mut self) -> Vec<(UnitId, Goal, Goal)> {
        std::mem::take(&mut self.transitions)
    }

    /// One tick. Returns one [`Assignment`] per input unit, in input order.
    pub fn update(&mut self, input: PlannerInput<'_>) -> Vec<Assignment> {
        let PlannerInput {
            dt,
            state,
            perp,
            believed,
            perp_seen,
            units,
            tuning,
            road,
            rng,
        } = input;
        let dt = if dt.is_finite() { dt.max(0.0) } else { 0.0 };
        let state_changed = self.last_state != Some(state);
        self.last_state = Some(state);
        self.plans.retain(|id, _| units.iter().any(|u| u.id == *id));

        let ref_pos = reference_point(perp, believed, perp_seen);
        let ref_dir = motion_dir(perp.forward, perp.velocity);
        let frame = Frame::new(ref_pos, ref_dir);
        let locals: Vec<Local> = units
            .iter()
            .enumerate()
            .map(|(idx, u)| Local {
                idx,
                local: frame.to_local(u.position),
                dist: flat(ref_pos - u.position).length(),
                wrong_way: motion_dir(u.forward, u.velocity).dot(ref_dir) < -0.3,
            })
            .collect();

        let formation_allowed = matches!(state, PursuitState::Active | PursuitState::Evading);
        let members = if formation_allowed {
            self.formation_step(dt, perp, perp_seen, units, &locals, tuning, rng)
        } else {
            self.formation = None;
            self.collapse_active = false;
            HashMap::new()
        };

        // Searching units: distinct road sections around the anchor.
        let searching: Vec<usize> = locals
            .iter()
            .filter(|l| {
                let u = &units[l.idx];
                !members.contains_key(&u.id)
                    && !u.wrecked
                    && !u.crashing
                    && matches!(state, PursuitState::Searching | PursuitState::Cooldown)
            })
            .map(|l| l.idx)
            .collect();
        let search = self.search_targets(ref_pos, road, units, &searching);

        let plain = plain_roles(
            state, perp_seen, perp.speed, units, &locals, &members, believed, crate::tuning::fury(tuning.heat),
        );
        let geom = GeomCtx {
            frame,
            ref_pos,
            believed,
            road,
        };

        let mut out = Vec::with_capacity(units.len());
        let mut nominal: Vec<Vec3> = Vec::new();
        for (i, u) in units.iter().enumerate() {
            let formation = members.get(&u.id).copied();
            let (planned_goal, planned_k) = match formation {
                Some(r) => (r.goal, 0usize),
                None => plain.get(&u.id).copied().unwrap_or((Goal::Patrol, 0)),
            };
            let plan = self.plans.entry(u.id).or_insert_with(UnitPlan::new);
            let immediate = formation.is_some()
                || matches!(planned_goal, Goal::Recover | Goal::Disengage)
                || state_changed
                || plan.formation_held
                || plan.time_in_goal >= MIN_GOAL_TIME;
            let goal = if immediate || plan.goal == planned_goal {
                planned_goal
            } else {
                plan.goal
            };

            let (goal, slot, target, kind) = match formation {
                Some(r) if goal == r.goal => (r.goal, r.slot, None, Some(r.kind)),
                _ => {
                    let local = locals[i].local;
                    let (slot, target) = geometry(goal, u, local, planned_k, &geom, &search);
                    (goal, slot, target, None)
                }
            };

            if goal != plan.goal {
                self.transitions.push((u.id, plan.goal, goal));
                plan.goal = goal;
                plan.time_in_goal = 0.0;
            } else {
                plan.time_in_goal += dt;
            }
            plan.formation_held = kind.is_some();

            let mut a = Assignment {
                unit: u.id,
                goal,
                formation: kind,
                slot,
                target,
            };
            // Deadlock check on nominal points (see module docs).
            let mut p = nominal_point(&a, &frame, ref_pos, ref_dir, perp.speed);
            for step in 0..6 {
                let Some(pt) = p else { break };
                if !nominal
                    .iter()
                    .any(|q| flat(*q - pt).length() < DEADLOCK_DISTANCE)
                {
                    break;
                }
                let side = if i % 2 == 0 { 1.0 } else { -1.0 };
                match (a.target, a.goal) {
                    (Some(t), _) => a.target = Some(t + frame.right * DEADLOCK_DISTANCE),
                    (None, Goal::Pursuit | Goal::Support | Goal::BoxIn) => {
                        a.slot.x += side * DEADLOCK_DISTANCE
                    }
                    (None, _) => {
                        a.goal = Goal::Support;
                        a.formation = None;
                        a.slot = Vec2::new(
                            side * 6.0,
                            SUPPORT_OFFSET - SUPPORT_SPACING * (step as f32 + 1.0),
                        );
                    }
                }
                p = nominal_point(&a, &frame, ref_pos, ref_dir, perp.speed);
            }
            if let Some(pt) = p {
                nominal.push(pt);
            }
            out.push(a);
        }
        out
    }

    /// Start a formation, following MW `UpdateFormation` (`AIPursuit.cpp:1686-1772`).
    fn start_formation(&mut self, tuning: &HeatTuning, rng: &mut Rng) {
        let mut kind = FormationKind::StaggerFollow;
        let mut duration = tuning.stagger_formation_time;
        let sum: f32 = tuning.formations.iter().map(|c| c.frequency).sum();
        if self.attempts & 1 == 1 && sum > 0.0 {
            let mut r = rng.range(0.0, sum);
            for c in &tuning.formations {
                r -= c.frequency;
                if r <= 0.0 {
                    kind = c.kind;
                    duration = c.duration;
                    break;
                }
            }
        }
        self.attempts += 1;
        let time_left = rng.range(0.0, 3.0) + duration;
        self.formation = Some(ActiveFormation {
            def: formation_def(kind, tuning),
            time_left,
            in_formation: 0.0,
            finisher: None,
        });
    }

    /// Advance the formation one tick and return the goals of the units it assigned.
    #[allow(clippy::too_many_arguments)]
    fn formation_step(
        &mut self,
        dt: f32,
        perp: &PerpSnapshot,
        perp_seen: bool,
        units: &[UnitSnapshot],
        locals: &[Local],
        tuning: &HeatTuning,
        rng: &mut Rng,
    ) -> HashMap<UnitId, Role> {
        let mut out = HashMap::new();
        // A finished finisher window ends the formation (MW EndCurrentFormation).
        if self
            .formation
            .as_ref()
            .is_some_and(|f| f.finisher.is_some_and(|b| b >= f.def.finisher_time))
        {
            self.formation = None;
        }
        if let Some(f) = self.formation.as_mut() {
            f.time_left -= dt;
        }
        let expired = self
            .formation
            .as_ref()
            .is_some_and(|f| f.time_left <= 0.0 && f.finisher.is_none());
        if self.formation.is_none() || expired {
            self.start_formation(tuning, rng);
        }

        let perp_slow = perp_seen && perp.speed < tuning.collapse_speed / 3.6;
        let cands: Vec<usize> = locals
            .iter()
            .filter(|l| {
                let u = &units[l.idx];
                !u.crashing
                    && !u.wrecked
                    && !u.in_roadblock
                    && l.local.length() <= FORMATION_CANDIDATE_DISTANCE
            })
            .map(|l| l.idx)
            .collect();
        let cops: Vec<Vec2> = cands.iter().map(|&i| locals[i].local).collect();

        let collapse_was = self.collapse_active;
        let Some(f) = self.formation.as_mut() else {
            return out;
        };
        let kind = f.def.kind;
        let ttf = f.def.time_to_finisher.max(1e-3);
        let finisher_frac = ((ttf - f.in_formation) / ttf).clamp(0.0, 1.0);
        let pairs = assign_slots(&f.def, finisher_frac, &cops);
        let in_count = pairs.len();

        let mut in_pos = 0usize;
        let mut err_sum = 0.0f32;
        for &(c, s) in &pairs {
            let d = cops[c].distance(f.def.offset(s, finisher_frac));
            if d < IN_POSITION_DISTANCE {
                in_pos += 1;
                err_sum += d;
            }
        }

        // Timers (MW UpdateFormation): finisher window, collapse, or in-formation fill.
        if let Some(b) = f.finisher.as_mut() {
            *b += dt;
        } else if perp_slow && in_count > 0 {
            self.collapse_active = true;
        } else if collapse_was {
            self.collapse_active = false;
            f.in_formation = 0.0;
        } else if f.def.has_finisher && in_pos > 0 {
            let rate = f.def.finisher_tolerance * 4.0;
            let avg = err_sum / in_pos as f32;
            f.in_formation += ((2.0 * rate - avg) / rate).clamp(-1.0, 1.0) * dt;
            f.in_formation = f.in_formation.max(0.0);
            if f.in_formation >= ttf {
                if in_pos >= f.def.min_finisher_cops {
                    f.finisher = Some(0.0);
                } else {
                    f.in_formation = ttf - 0.01;
                }
            }
        }

        if f.finisher.is_some() {
            for &(c, s) in &pairs {
                out.insert(
                    units[cands[c]].id,
                    Role {
                        goal: Goal::Ram,
                        slot: f.def.slots[s].in_position,
                        kind,
                    },
                );
            }
        } else if self.collapse_active {
            for (c, pt) in collapse_ring(
                &cops,
                tuning.max_cops_collapsing as usize,
                tuning.collapse_inner_radius,
                tuning.collapse_outer_radius,
            ) {
                out.insert(
                    units[cands[c]].id,
                    Role {
                        goal: Goal::Ram,
                        slot: pt,
                        kind,
                    },
                );
            }
        } else {
            for &(c, s) in &pairs {
                out.insert(
                    units[cands[c]].id,
                    Role {
                        goal: f.def.goal,
                        slot: f.def.offset(s, finisher_frac),
                        kind,
                    },
                );
            }
        }
        out
    }

    /// Spread the searching units over distinct road sections near `anchor` (closest-first). A
    /// unit keeps its section until it is within 10 m of it, then moves to the nearest unclaimed
    /// one other than the one it just reached.
    fn search_targets(
        &mut self,
        anchor: Vec3,
        road: &dyn RoadGraph,
        units: &[UnitSnapshot],
        idxs: &[usize],
    ) -> HashMap<UnitId, Vec3> {
        let mut out = HashMap::new();
        if idxs.is_empty() {
            return out;
        }
        let Some(start) = road.nearest(anchor) else {
            return out;
        };
        let mut cands: Vec<(SectionId, Vec3)> = Vec::new();
        let mut seen: HashSet<SectionId> = HashSet::from([start]);
        let mut queue: VecDeque<SectionId> = VecDeque::from([start]);
        while let Some(s) = queue.pop_front() {
            if cands.len() >= 64 {
                break;
            }
            let c = road.centre(s);
            if s != start && flat(c - anchor).length() > SEARCH_RADIUS {
                continue;
            }
            cands.push((s, c));
            for n in road.neighbours(s) {
                if seen.insert(n) {
                    queue.push_back(n);
                }
            }
        }
        cands.sort_by(|a, b| {
            flat(a.1 - anchor)
                .length()
                .total_cmp(&flat(b.1 - anchor).length())
        });

        let mut ids: Vec<usize> = idxs.to_vec();
        ids.sort_by_key(|&i| units[i].id);
        let mut claimed: HashSet<usize> = HashSet::new();
        for i in ids {
            let u = &units[i];
            let prev = self
                .plans
                .entry(u.id)
                .or_insert_with(UnitPlan::new)
                .search_pick;
            let dist_to = |p: usize| flat(cands[p].1 - u.position).length();
            let keep =
                prev.filter(|&p| p < cands.len() && !claimed.contains(&p) && dist_to(p) > 10.0);
            let nearest_other = (0..cands.len())
                .filter(|p| !claimed.contains(p) && Some(*p) != prev)
                .min_by(|a, b| dist_to(*a).total_cmp(&dist_to(*b)));
            let fallback = prev.filter(|&p| p < cands.len() && !claimed.contains(&p));
            let pick = keep.or(nearest_other).or(fallback).unwrap_or(0);
            claimed.insert(pick);
            if let Some(plan) = self.plans.get_mut(&u.id) {
                plan.search_pick = Some(pick);
            }
            out.insert(u.id, cands[pick].1);
        }
        out
    }
}

/// Where a role wants the unit, for deadlock checks.
fn nominal_point(
    a: &Assignment,
    frame: &Frame,
    ref_pos: Vec3,
    ref_dir: Vec3,
    perp_speed: f32,
) -> Option<Vec3> {
    if let Some(t) = a.target {
        return Some(t);
    }
    match a.goal {
        Goal::Intercept => Some(ref_pos + ref_dir * perp_speed.max(0.0) * 2.0),
        Goal::Ram if a.slot == Vec2::ZERO => Some(ref_pos),
        Goal::Patrol | Goal::Recover => None,
        _ => Some(frame.to_world(a.slot)),
    }
}

/// Context for the geometry of non-formation roles.
struct GeomCtx<'a> {
    frame: Frame,
    ref_pos: Vec3,
    believed: Option<Vec3>,
    road: &'a dyn RoadGraph,
}

/// Point on the road reached by walking `dist` metres from the reference along `dir`.
pub fn road_point_ahead(road: &dyn RoadGraph, ref_pos: Vec3, dir: Vec3, dist: f32) -> Option<Vec3> {
    let start = road.nearest(ref_pos)?;
    let path = road::walk_forward(road, start, Vec2::new(dir.x, dir.z), dist.max(1.0));
    let last = *path.last()?;
    if last == start {
        return None;
    }
    let c = road.centre(last);
    (flat(c - ref_pos).dot(dir) > 0.0).then_some(c)
}

/// Slot and explicit target for a non-formation goal. `local` is the unit's perp-frame position,
/// `k` its trailing index for SUPPORT.
fn geometry(
    goal: Goal,
    u: &UnitSnapshot,
    local: Vec2,
    k: usize,
    g: &GeomCtx<'_>,
    search: &HashMap<UnitId, Vec3>,
) -> (Vec2, Option<Vec3>) {
    let ref_dir = g.frame.fwd;
    match goal {
        Goal::Pursuit => (Vec2::new(0.0, PURSUIT_OFFSET), None),
        Goal::Support => (
            Vec2::new(0.0, SUPPORT_OFFSET - SUPPORT_SPACING * k as f32),
            None,
        ),
        Goal::Intercept | Goal::Ram | Goal::HeadOnRam => (Vec2::ZERO, None),
        Goal::BlockRoute => {
            let at = road_point_ahead(g.road, g.ref_pos, ref_dir, local.y.max(20.0))
                .unwrap_or_else(|| g.frame.to_world(Vec2::new(0.0, local.y)));
            (Vec2::ZERO, Some(at))
        }
        Goal::Regroup => {
            let at = g
                .road
                .nearest(g.ref_pos)
                .map_or(g.ref_pos, |s| g.road.centre(s));
            (Vec2::ZERO, Some(at))
        }
        Goal::Investigate => (Vec2::ZERO, Some(g.believed.unwrap_or(g.ref_pos))),
        Goal::Search => (
            Vec2::ZERO,
            Some(search.get(&u.id).copied().unwrap_or(g.ref_pos)),
        ),
        Goal::Disengage => {
            let away = u.position + flat_dir(u.position - g.ref_pos) * 120.0;
            let at = g.road.nearest(away).map_or(away, |s| g.road.centre(s));
            (Vec2::ZERO, Some(at))
        }
        Goal::Patrol | Goal::Recover | Goal::BoxIn => (Vec2::ZERO, None),
    }
}

/// DESIGN: below this perp speed (m/s) every free unit converges on the perp.
const CONVERGE_SPEED: f32 = 5.0;

/// Non-formation roles: returns `(goal, trailing index)` per unit id.
fn plain_roles(
    state: PursuitState,
    perp_seen: bool,
    perp_speed: f32,
    units: &[UnitSnapshot],
    locals: &[Local],
    members: &HashMap<UnitId, Role>,
    believed: Option<Vec3>,
    fury: f32,
) -> HashMap<UnitId, (Goal, usize)> {
    let mut out = HashMap::new();
    let mut free: Vec<Local> = Vec::new();
    for l in locals {
        let u = &units[l.idx];
        if members.contains_key(&u.id) {
            continue;
        }
        if u.wrecked {
            out.insert(u.id, (Goal::Disengage, 0));
            continue;
        }
        if u.crashing || u.stuck_time > STUCK_TIME {
            out.insert(u.id, (Goal::Recover, 0));
            continue;
        }
        match state {
            PursuitState::Escaped | PursuitState::Busted => {
                out.insert(u.id, (Goal::Disengage, 0));
            }
            PursuitState::Idle => {
                out.insert(u.id, (Goal::Patrol, 0));
            }
            PursuitState::Searching | PursuitState::Cooldown => {
                out.insert(u.id, (Goal::Search, 0));
            }
            PursuitState::Detected if !perp_seen => {
                let goal = if believed.is_some() {
                    Goal::Investigate
                } else {
                    Goal::Patrol
                };
                out.insert(u.id, (goal, 0));
            }
            _ => free.push(*l),
        }
    }

    free.sort_by(|a, b| a.dist.total_cmp(&b.dist));
    let mut block_taken = false;
    let mut lead_taken = false;
    let mut trailing = 0usize;
    // DESIGN: at high heat more of the closest units ram, from further out (`tuning::fury`)
    let ram_range = RAM_RANGE * (1.0 + 1.4 * fury);
    let max_rammers = 1 + (3.0 * fury).round() as usize;
    let mut rammers = 0usize;
    for (rank, l) in free.iter().enumerate() {
        let goal =
            if l.dist > REGROUP_DISTANCE || (l.wrong_way && l.local.y < -40.0 && l.dist > 40.0) {
                Goal::Regroup
            } else if perp_seen && l.dist < ram_range && (rank == 0 || rammers < max_rammers) {
                rammers += 1;
                Goal::Ram
            } else if perp_seen && perp_speed < CONVERGE_SPEED {
                // DESIGN: MW's collapse (SetupCollapse) only recruits formation cops within 60 m; a
                // slow or stopped perp is closed on by every engaged unit so the bust can happen
                Goal::Ram
            } else if l.local.y > BLOCK_AHEAD && perp_speed > 5.0 && !block_taken {
                block_taken = true;
                Goal::BlockRoute
            } else if l.local.y >= 0.0 || (l.local.x.abs() > 4.0 && l.local.y > -10.0) {
                Goal::Intercept
            } else if !lead_taken {
                lead_taken = true;
                Goal::Pursuit
            } else {
                trailing += 1;
                Goal::Support
            };
        let k = if goal == Goal::Support {
            trailing - 1
        } else {
            0
        };
        out.insert(units[l.idx].id, (goal, k));
    }
    out
}
