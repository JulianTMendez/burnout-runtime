//! Planner and unit tests on the synthetic `GridRoads` network (6 x 6 junctions, 120 m apart).
//! Frame: the perp drives +x, so its right side is +z (`right = forward x Y`).
use bp_police::planner::{
    Frame, PlannerInput, PoliceGoalPlanner, assign_slots, collapse_ring, formation_def, perp_right,
};
use bp_police::rng::Rng;
use bp_police::road::GridRoads;
use bp_police::tuning::{CopCount, FormationChoice, HeatTuning};
use bp_police::types::{
    Assignment, FormationKind, Goal, PerpSnapshot, PursuitState, UnitId, UnitOrder, UnitSnapshot,
};
use bp_police::unit::{PoliceVehicleAI, SPEED_CAP, UnitContext};
use glam::{Vec2, Vec3};
use std::collections::{HashMap, HashSet};

const DT: f32 = 1.0 / 30.0;

/// Heat-3-like tuning, every field filled. Stagger lasts 40 s so static scenarios do not reroll.
fn heat3() -> HeatTuning {
    HeatTuning {
        heat: 3,
        cops: vec![CopCount {
            kind: "copmidsize".into(),
            count: 4,
            chance: 100,
        }],
        heli_los_distance: 0.0,
        roadblock_heli_chance: 0.0,
        roadblock_probability: 20.0,
        search_mode_roadblock_chance: 10.0,
        search_mode_roadblock_radius: 300.0,
        heli_fuel_time: 60.0,
        full_engagement_cop_count: 2,
        time_between_heli_active: 60.0,
        time_per_heat_level: 10.0,
        time_between_cop_spawn: 8.0,
        search_mode_city_mph: 35.0,
        evade_timeout: 10.0,
        search_mode_hwy_mph: 60.0,
        full_engagement_radius: 50.0,
        num_cops_to_trigger_backup: 2,
        backup_call_timer: 10.0,
        front_los_distance: 90.0,
        rear_los_distance: 50.0,
        time_to_hide_in_zone: 5.0,
        rep_points_per_minute: 0,
        bust_speed: 5.0,
        num_patrol_cars: 2,
        boxin_duration: 6.0,
        boxin_tightness: 0.8,
        rolling_block_duration: 6.0,
        rolling_block_tightness: 0.8,
        roadblock_spike_chance: 20.0,
        collapse_speed: 78.0,
        collapse_inner_radius: 6.0,
        collapse_outer_radius: 12.0,
        collapse_aggression: 0.7,
        max_cops_collapsing: 6,
        scale_escalation_per_bucket: vec![120.0; 15],
        speed_reaction_time: 0.75,
        time_between_first_four_spawn: 2.0,
        stagger_formation_time: 40.0,
        hidden_zone_time_multiplier: 1.0,
        search_mode_heli_spawn_chance: 0.0,
        destroy_cop_bonus_time: 5.0,
        meter_dead_zone_busted_distance: 10.0,
        meter_dead_zone_evade_dist: 30.0,
        formations: vec![
            FormationChoice {
                kind: FormationKind::BoxIn,
                duration: 40.0,
                frequency: 25.0,
            },
            FormationChoice {
                kind: FormationKind::Pit,
                duration: 40.0,
                frequency: 60.0,
            },
            FormationChoice {
                kind: FormationKind::RollingBlock,
                duration: 40.0,
                frequency: 20.0,
            },
            FormationChoice {
                kind: FormationKind::Herd,
                duration: 40.0,
                frequency: 40.0,
            },
        ],
        minimum_support_delay: 3.0,
        heavy_support: vec![],
    }
}

fn perp_at(x: f32, z: f32, speed: f32) -> PerpSnapshot {
    PerpSnapshot {
        position: Vec3::new(x, 0.0, z),
        velocity: Vec3::new(speed, 0.0, 0.0),
        forward: Vec3::X,
        speed,
        crashing: false,
        section: None,
    }
}

fn cop(id: UnitId, x: f32, z: f32, speed: f32) -> UnitSnapshot {
    UnitSnapshot {
        id,
        position: Vec3::new(x, 0.0, z),
        velocity: Vec3::new(speed, 0.0, 0.0),
        forward: Vec3::X,
        speed,
        lights_on: true,
        ..Default::default()
    }
}

/// Four cops around a perp at (60, 0, 0) driving +x at 30 m/s: one behind, one ahead on the right,
/// one on the intersecting road ahead, one far behind.
fn scene() -> (PerpSnapshot, Vec<UnitSnapshot>) {
    (
        perp_at(60.0, 0.0, 30.0),
        vec![
            cop(1, 20.0, 0.0, 28.0),
            cop(2, 110.0, 6.0, 25.0),
            cop(3, 120.0, 40.0, 25.0),
            cop(4, -30.0, 0.0, 26.0),
        ],
    )
}

/// One planner tick plus the unit orders it produces. `ais` keeps each unit's driving memory.
struct Harness {
    road: GridRoads,
    tuning: HeatTuning,
    planner: PoliceGoalPlanner,
    ais: HashMap<UnitId, PoliceVehicleAI>,
    rng: Rng,
}

impl Harness {
    fn new(seed: u64) -> Self {
        Harness {
            road: GridRoads::new(6, 120.0),
            tuning: heat3(),
            planner: PoliceGoalPlanner::new(),
            ais: HashMap::new(),
            rng: Rng::new(seed),
        }
    }

    fn tick(
        &mut self,
        state: PursuitState,
        perp: &PerpSnapshot,
        units: &[UnitSnapshot],
        seen: bool,
        believed: Option<Vec3>,
    ) -> (Vec<Assignment>, Vec<UnitOrder>) {
        let assigns = self.planner.update(PlannerInput {
            dt: DT,
            state,
            perp,
            believed,
            perp_seen: seen,
            units,
            tuning: &self.tuning,
            road: &self.road,
            rng: &mut self.rng,
        });
        let mut orders = Vec::new();
        for (i, a) in assigns.iter().enumerate() {
            let ai = self
                .ais
                .entry(a.unit)
                .or_insert_with(|| PoliceVehicleAI::new(a.unit));
            let order = ai.update(UnitContext {
                dt: DT,
                unit: &units[i],
                assignment: a,
                perp,
                believed,
                perp_seen: seen,
                others: units,
                tuning: &self.tuning,
                road: &self.road,
                rng: &mut self.rng,
            });
            orders.push(order);
        }
        (assigns, orders)
    }
}

fn dist2(a: Vec3, b: Vec3) -> f32 {
    Vec2::new(a.x - b.x, a.z - b.z).length()
}

#[test]
fn active_chase_gives_varied_goals_and_separated_targets() {
    let (perp, units) = scene();
    let mut h = Harness::new(7);
    let (assigns, orders) = h.tick(PursuitState::Active, &perp, &units, true, None);
    assert_eq!(assigns.len(), units.len());
    let goals: HashSet<Goal> = assigns.iter().map(|a| a.goal).collect();
    assert!(goals.len() >= 3, "goals: {goals:?}");
    for i in 0..orders.len() {
        for j in (i + 1)..orders.len() {
            let d = dist2(orders[i].target, orders[j].target);
            assert!(
                d >= 6.0,
                "units {} and {} target {d:.2} m apart: {:?} / {:?}",
                assigns[i].unit,
                assigns[j].unit,
                orders[i],
                orders[j]
            );
        }
    }
}

#[test]
fn pit_and_box_in_slots_are_assigned_closest_first() {
    let t = heat3();
    // Pit: the cop exactly on the right-hand slot (4, -2.7) must take it; the other is far away.
    let pit = formation_def(FormationKind::Pit, &t);
    let pairs = assign_slots(&pit, 1.0, &[Vec2::new(-20.0, 30.0), Vec2::new(4.0, -2.7)]);
    assert_eq!(pairs, vec![(1, 0)], "pit pairs {pairs:?}");

    // Box-in: four cops, each exactly on a different slot, must each take their own slot.
    let box_in = formation_def(FormationKind::BoxIn, &t);
    let cops = [
        Vec2::new(3.5, 0.0),
        Vec2::new(0.0, 14.0),
        Vec2::new(-3.5, 0.0),
        Vec2::new(0.0, -7.5),
    ];
    let pairs = assign_slots(&box_in, 1.0, &cops);
    assert_eq!(pairs.len(), 4, "box pairs {pairs:?}");
    for (c, s) in pairs {
        let off = box_in.offset(s, 1.0);
        assert!(
            cops[c].distance(off) < 1e-3,
            "cop {c} at {:?} took slot {s} at {:?}",
            cops[c],
            off
        );
    }
}

#[test]
fn static_scenario_does_not_oscillate() {
    let (perp, units) = scene();
    let mut h = Harness::new(11);
    let mut transitions = 0usize;
    let mut late = 0usize;
    for tick in 0..300 {
        let before = h.planner.take_transitions().len();
        h.tick(PursuitState::Active, &perp, &units, true, None);
        let n = h.planner.take_transitions().len();
        transitions += n;
        if tick >= 150 {
            late += n + before;
        }
    }
    assert_eq!(late, 0, "goals still changing late in the run");
    assert!(
        transitions <= 3 * units.len(),
        "{transitions} goal transitions in 300 ticks"
    );
}

#[test]
fn stuck_unit_recovers_after_three_seconds() {
    let (perp, mut units) = scene();
    units[3].stuck_time = 3.0;
    let mut h = Harness::new(3);
    let (assigns, orders) = h.tick(PursuitState::Active, &perp, &units, true, None);
    let a = assigns
        .iter()
        .find(|a| a.unit == 4)
        .expect("unit 4 assignment");
    assert_eq!(a.goal, Goal::Recover);
    // Recover holds still for its first second.
    assert!(
        orders[3].hold && orders[3].desired_speed == 0.0,
        "{:?}",
        orders[3]
    );
}

#[test]
fn searching_spreads_units_around_the_believed_position() {
    let (perp, units) = scene();
    let believed = Vec3::new(300.0, 0.0, 120.0);
    let mut h = Harness::new(5);
    let (assigns, orders) = h.tick(
        PursuitState::Searching,
        &perp,
        &units,
        false,
        Some(believed),
    );
    let mut pts = Vec::new();
    for (a, o) in assigns.iter().zip(&orders) {
        assert_eq!(a.goal, Goal::Search, "unit {} goal {:?}", a.unit, a.goal);
        let p = a.target.expect("search target");
        assert!(
            dist2(p, believed) <= 150.0 + 1e-3,
            "search point {p:?} outside radius"
        );
        assert!(
            dist2(p, perp.position) > 1.0,
            "search point equals the true perp position"
        );
        assert!(o.desired_speed > 0.0 && o.desired_speed <= SPEED_CAP);
        pts.push(p);
    }
    for i in 0..pts.len() {
        for j in (i + 1)..pts.len() {
            assert!(
                dist2(pts[i], pts[j]) > 1.0,
                "search points {i} and {j} coincide"
            );
        }
    }
}

#[test]
fn intercept_target_lies_ahead_of_the_perp() {
    let (perp, units) = scene();
    let mut h = Harness::new(9);
    let (assigns, orders) = h.tick(PursuitState::Active, &perp, &units, true, None);
    let mut checked = 0;
    for (a, o) in assigns.iter().zip(&orders) {
        if a.goal == Goal::Intercept {
            let ahead = Vec3::new(
                o.target.x - perp.position.x,
                0.0,
                o.target.z - perp.position.z,
            )
            .dot(Vec3::X);
            assert!(
                ahead > 0.0,
                "intercept target {:?} is not ahead of the perp",
                o.target
            );
            checked += 1;
        }
    }
    assert!(
        checked >= 1,
        "no unit intercepted: {:?}",
        assigns.iter().map(|a| a.goal).collect::<Vec<_>>()
    );
}

#[test]
fn speeds_stay_finite_and_capped_while_driving() {
    let (mut perp, mut units) = scene();
    let mut h = Harness::new(21);
    let mut believed: Option<Vec3> = None;
    for tick in 0..240 {
        // Perp is seen for the first 2 s, then escapes sight while the chase carries on.
        let seen = tick < 60;
        if !seen && believed.is_none() {
            believed = Some(perp.position);
        }
        let state = if seen {
            PursuitState::Active
        } else {
            PursuitState::Evading
        };
        let (_, orders) = h.tick(state, &perp, &units, seen, believed);
        for (u, o) in units.iter_mut().zip(&orders) {
            assert!(
                o.desired_speed.is_finite() && (0.0..=SPEED_CAP).contains(&o.desired_speed),
                "speed {:?}",
                o
            );
            assert!(o.aggression.is_finite() && (0.0..=1.0).contains(&o.aggression));
            assert!(o.target.is_finite());
            // Kinematic follow: head for the target at the desired speed.
            let to = Vec3::new(o.target.x - u.position.x, 0.0, o.target.z - u.position.z);
            let d = to.length();
            if d > 1e-4 && !o.hold {
                let dir = to / d;
                let step = (o.desired_speed * DT).min(d);
                u.position += dir * step;
                u.velocity = dir * o.desired_speed;
                u.speed = o.desired_speed;
                u.forward = dir;
            } else {
                u.velocity = Vec3::ZERO;
                u.speed = 0.0;
            }
        }
        perp.position += perp.velocity * DT;
    }
}

#[test]
fn right_of_the_perp_is_positive_slot_x() {
    // Perp heading +x: right is +z (forward x Y), so slot (4, 0) lands at z = +4.
    let frame = Frame::new(Vec3::ZERO, Vec3::X);
    assert!((perp_right(Vec3::X) - Vec3::Z).length() < 1e-5);
    let p = frame.to_world(Vec2::new(4.0, 0.0));
    assert!((p.z - 4.0).abs() < 1e-4 && p.x.abs() < 1e-4, "{p:?}");
    // And back again.
    let l = frame.to_local(p);
    assert!((l.x - 4.0).abs() < 1e-4 && l.y.abs() < 1e-4);
}

#[test]
fn collapse_ring_puts_nearest_cops_on_the_inner_ring() {
    // Three cops, two inner slots: the farthest takes the outer ring.
    let cops = [
        Vec2::new(0.0, 5.0),
        Vec2::new(0.0, -30.0),
        Vec2::new(4.0, 2.0),
    ];
    let ring = collapse_ring(&cops, 2, 6.0, 12.0);
    assert_eq!(ring.len(), 3);
    let outer = ring.iter().find(|(c, _)| *c == 1).expect("cop 1 on a ring");
    assert!(
        (outer.1.length() - 12.0).abs() < 1e-3,
        "outer radius {:?}",
        outer.1
    );
    for (c, p) in ring.iter().filter(|(c, _)| *c != 1) {
        assert!(
            (p.length() - 6.0).abs() < 1e-3,
            "cop {c} inner radius {:?}",
            p
        );
    }
}

#[test]
fn planner_reports_formation_and_transitions() {
    let (perp, units) = scene();
    let mut h = Harness::new(13);
    h.tick(PursuitState::Active, &perp, &units, true, None);
    let (kind, left) = h
        .planner
        .active_formation()
        .expect("a formation starts while the chase is live");
    assert!(left > 0.0, "{kind:?} time left {left}");
    let t = h.planner.take_transitions();
    assert!(
        !t.is_empty(),
        "first tick should log goal changes from Patrol"
    );
}
