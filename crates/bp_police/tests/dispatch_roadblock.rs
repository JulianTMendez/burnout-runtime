use bp_police::dispatch::{DispatchInput, PoliceDispatch};
use bp_police::rng::Rng;
use bp_police::road::{GridRoads, RoadGraph};
use bp_police::roadblock::{RoadblockInput, RoadblockManager};
use bp_police::tuning::{CopCount, HeatTuning};
use bp_police::types::{Goal, PerpSnapshot, PursuitEvent, PursuitState, SpawnRequest, UnitSnapshot};
use glam::{Vec2, Vec3};

const DT: f32 = 0.1;

/// Heat row with every field filled. `prob` / `search` drive roadblocks, `spike` the spike roll.
fn heat(prob: f32, spike: f32, search: f32) -> HeatTuning {
    HeatTuning {
        heat: 5,
        cops: vec![
            CopCount { kind: "copmidsize".into(), count: 3, chance: 100 },
            CopCount { kind: "copsuv".into(), count: 2, chance: 50 },
            CopCount { kind: "copheli".into(), count: 1, chance: 0 },
        ],
        heli_los_distance: 0.0,
        roadblock_heli_chance: 0.0,
        roadblock_probability: prob,
        search_mode_roadblock_chance: search,
        search_mode_roadblock_radius: 500.0,
        heli_fuel_time: 0.0,
        full_engagement_cop_count: 4,
        time_between_heli_active: 0.0,
        time_per_heat_level: 10.0,
        time_between_cop_spawn: 5.0,
        search_mode_city_mph: 0.0,
        evade_timeout: 10.0,
        search_mode_hwy_mph: 0.0,
        full_engagement_radius: 0.0,
        num_cops_to_trigger_backup: 2,
        backup_call_timer: 30.0,
        front_los_distance: 0.0,
        rear_los_distance: 0.0,
        time_to_hide_in_zone: 0.0,
        rep_points_per_minute: 0,
        bust_speed: 0.0,
        num_patrol_cars: 2,
        boxin_duration: 0.0,
        boxin_tightness: 0.0,
        rolling_block_duration: 0.0,
        rolling_block_tightness: 0.0,
        roadblock_spike_chance: spike,
        collapse_speed: 0.0,
        collapse_inner_radius: 0.0,
        collapse_outer_radius: 0.0,
        collapse_aggression: 0.0,
        max_cops_collapsing: 0,
        scale_escalation_per_bucket: vec![120.0; 15],
        speed_reaction_time: 0.0,
        time_between_first_four_spawn: 2.0,
        stagger_formation_time: 0.0,
        hidden_zone_time_multiplier: 0.0,
        search_mode_heli_spawn_chance: 0.0,
        destroy_cop_bonus_time: 0.0,
        meter_dead_zone_busted_distance: 0.0,
        meter_dead_zone_evade_dist: 0.0,
        formations: vec![],
        minimum_support_delay: 0.0,
        heavy_support: vec![],
    }
}

/// Perp on the junction at grid cell (1, 3), i.e. world (120, 0, 360), heading +x.
fn perp_at(pos: Vec3, speed: f32, section: Option<u16>) -> PerpSnapshot {
    PerpSnapshot {
        position: pos,
        velocity: Vec3::new(speed, 0.0, 0.0),
        forward: Vec3::X,
        speed,
        crashing: false,
        section,
    }
}

fn unit(id: u32, pos: Vec3) -> UnitSnapshot {
    UnitSnapshot { id, position: pos, forward: Vec3::Z, ..Default::default() }
}

fn xz(v: Vec3) -> Vec2 {
    Vec2::new(v.x, v.z)
}

fn junction(grid: &GridRoads, i: usize, k: usize) -> u16 {
    grid.junction_at(i, k)
}

#[test]
fn spawns_are_on_drivable_sections_in_the_ring_and_unseen() {
    let grid = GridRoads::new(8, 120.0);
    let tuning = heat(0.0, 0.0, 0.0);
    let perp_pos = Vec3::new(120.0, 0.0, 360.0);
    let perp = perp_at(perp_pos, 0.0, Some(junction(&grid, 1, 3)));
    let vis = move |p: Vec3| p.distance(perp_pos) < 120.0;
    let mut rng = Rng::new(11);
    let mut disp = PoliceDispatch::new();
    let mut units: Vec<UnitSnapshot> = Vec::new();
    let mut spawns: Vec<SpawnRequest> = Vec::new();
    for _ in 0..200 {
        let out = disp.update(DispatchInput {
            dt: DT,
            state: PursuitState::Active,
            perp: &perp,
            believed: None,
            perp_seen: true,
            units: &units,
            tuning: &tuning,
            road: &grid,
            rng: &mut rng,
            visible: &vis,
        });
        for s in out.spawns {
            units.push(unit(units.len() as u32 + 1, s.position));
            spawns.push(s);
        }
    }
    assert!(spawns.len() >= 4, "only {} spawns", spawns.len());
    for s in &spawns {
        let sec = s.section.expect("spawn has a section");
        assert!(!grid.is_junction(sec), "spawn on junction");
        assert!(grid.contains(sec, xz(s.position)), "spawn outside its section");
        let d = xz(s.position).distance(xz(perp_pos));
        assert!((150.0..=400.0).contains(&d), "spawn {d} m from perp");
        assert!(!vis(s.position), "spawn visible to the player");
        assert!(matches!(s.goal, Goal::Pursuit | Goal::Intercept));
    }
}

#[test]
fn chase_budget_is_respected_over_120_seconds() {
    let grid = GridRoads::new(8, 120.0);
    let tuning = heat(0.0, 0.0, 0.0);
    let disp_budget = PoliceDispatch::new().unit_budget(&tuning);
    assert_eq!(disp_budget, 4, "min(nominal 5, full engagement 4)");
    let mut disp = PoliceDispatch::new();
    let mut rng = Rng::new(3);
    let mut units: Vec<UnitSnapshot> = Vec::new();
    let mut next_id = 1u32;
    let mut pos = Vec3::new(120.0, 0.0, 360.0);
    let mut spawned = 0;
    for tick in 0..1200 {
        // Perp creeps along +x (5 m/s, 600 m in total) so it stays on the grid.
        pos.x = 120.0 + 5.0 * DT * tick as f32;
        let perp = perp_at(pos, 5.0, None);
        let p = pos;
        let vis = move |q: Vec3| q.distance(p) < 120.0;
        let out = disp.update(DispatchInput {
            dt: DT,
            state: PursuitState::Active,
            perp: &perp,
            believed: None,
            perp_seen: true,
            units: &units,
            tuning: &tuning,
            road: &grid,
            rng: &mut rng,
            visible: &vis,
        });
        for d in &out.despawns {
            units.retain(|u| u.id != *d);
        }
        for s in out.spawns {
            spawned += 1;
            units.push(unit(next_id, s.position));
            next_id += 1;
        }
        let engaged = units.iter().filter(|u| !u.in_roadblock && !u.wrecked).count();
        assert!(engaged <= disp_budget, "tick {tick}: {engaged} engaged > budget {disp_budget}");
        assert!(units.len() <= 8, "tick {tick}: {} live cars", units.len());
    }
    assert!(spawned >= 4);
}

#[test]
fn first_four_spacing_is_honoured() {
    let grid = GridRoads::new(8, 120.0);
    let tuning = heat(0.0, 0.0, 0.0);
    let perp_pos = Vec3::new(120.0, 0.0, 360.0);
    let perp = perp_at(perp_pos, 0.0, Some(junction(&grid, 1, 3)));
    let vis = move |p: Vec3| p.distance(perp_pos) < 120.0;
    let mut rng = Rng::new(21);
    let mut disp = PoliceDispatch::new();
    let mut units: Vec<UnitSnapshot> = Vec::new();
    let mut times: Vec<f32> = Vec::new();
    let mut t = 0.0;
    while times.len() < 4 && t < 60.0 {
        let out = disp.update(DispatchInput {
            dt: DT,
            state: PursuitState::Active,
            perp: &perp,
            believed: None,
            perp_seen: true,
            units: &units,
            tuning: &tuning,
            road: &grid,
            rng: &mut rng,
            visible: &vis,
        });
        for s in out.spawns {
            times.push(t);
            units.push(unit(units.len() as u32 + 1, s.position));
        }
        t += DT;
    }
    assert_eq!(times.len(), 4, "budget is 4, so no fifth car");
    let tol = DT + 0.02;
    // MW AIPursuit.cpp:790: the first three attaches use the first-four interval.
    for w in times.windows(2).take(3) {
        assert!((w[1] - w[0] - tuning.time_between_first_four_spawn).abs() < tol, "gap {}", w[1] - w[0]);
    }
}

#[test]
fn backup_is_called_after_the_backup_timer() {
    let grid = GridRoads::new(8, 120.0);
    let tuning = heat(0.0, 0.0, 0.0);
    let perp_pos = Vec3::new(120.0, 0.0, 360.0);
    let perp = perp_at(perp_pos, 0.0, Some(junction(&grid, 1, 3)));
    let vis = move |p: Vec3| p.distance(perp_pos) < 120.0;
    let mut rng = Rng::new(5);
    let mut disp = PoliceDispatch::new();
    let units: Vec<UnitSnapshot> = Vec::new();
    let mut called_at = None;
    let mut t = 0.0;
    while called_at.is_none() && t < 60.0 {
        let out = disp.update(DispatchInput {
            dt: DT,
            state: PursuitState::Active,
            perp: &perp,
            believed: None,
            perp_seen: true,
            units: &units,
            tuning: &tuning,
            road: &grid,
            rng: &mut rng,
            visible: &vis,
        });
        if out.events.iter().any(|e| matches!(e, PursuitEvent::BackupCalled)) {
            called_at = Some(t);
        }
        t += DT;
    }
    let at = called_at.expect("backup called");
    assert!((at - tuning.backup_call_timer).abs() < DT + 0.02, "called at {at}");
}

#[test]
fn idle_keeps_patrol_cars_and_no_chase() {
    let grid = GridRoads::new(8, 120.0);
    let tuning = heat(0.0, 0.0, 0.0);
    let perp_pos = Vec3::new(120.0, 0.0, 360.0);
    let perp = perp_at(perp_pos, 0.0, Some(junction(&grid, 1, 3)));
    let vis = move |p: Vec3| p.distance(perp_pos) < 120.0;
    let mut rng = Rng::new(9);
    let mut disp = PoliceDispatch::new();
    let mut units: Vec<UnitSnapshot> = Vec::new();
    let mut patrols = 0;
    for _ in 0..30 {
        let out = disp.update(DispatchInput {
            dt: DT,
            state: PursuitState::Idle,
            perp: &perp,
            believed: None,
            perp_seen: false,
            units: &units,
            tuning: &tuning,
            road: &grid,
            rng: &mut rng,
            visible: &vis,
        });
        for s in out.spawns {
            assert_eq!(s.goal, Goal::Patrol);
            patrols += 1;
            units.push(unit(units.len() as u32 + 1, s.position));
        }
    }
    assert_eq!(patrols, tuning.num_patrol_cars as usize);
}

fn roadblock_input<'a>(
    state: PursuitState,
    perp: &'a PerpSnapshot,
    units: &'a [UnitSnapshot],
    tuning: &'a HeatTuning,
    grid: &'a GridRoads,
    rng: &'a mut Rng,
    vis: &'a dyn Fn(Vec3) -> bool,
) -> RoadblockInput<'a> {
    RoadblockInput {
        dt: DT,
        state,
        perp,
        believed: Some(perp.position),
        perp_seen: true,
        units,
        tuning,
        road: grid,
        rng,
        visible: vis,
    }
}

/// Drive the perp along +x at 30 m/s and run the roadblock manager until one is placed.
fn place_roadblock(tuning: &HeatTuning, grid: &GridRoads, rng: &mut Rng) -> (RoadblockManager, Vec<SpawnRequest>, Vec<PursuitEvent>) {
    let mut mgr = RoadblockManager::new();
    let mut pos = Vec3::new(120.0, 0.0, 360.0);
    let mut spawns = Vec::new();
    let mut events = Vec::new();
    for tick in 0..400 {
        pos.x = 120.0 + 30.0 * DT * tick as f32;
        let perp = perp_at(pos, 30.0, None);
        let p = pos;
        let vis = move |q: Vec3| q.distance(p) < 120.0;
        let out = mgr.update(roadblock_input(PursuitState::Active, &perp, &[], tuning, grid, rng, &vis));
        events.extend(out.events);
        if !out.spawns.is_empty() {
            spawns = out.spawns;
            break;
        }
    }
    (mgr, spawns, events)
}

#[test]
fn roadblock_placed_ahead_on_a_plain_section_with_cars_across_the_road() {
    let grid = GridRoads::new(8, 120.0);
    let tuning = heat(100.0, 0.0, 0.0);
    let mut rng = Rng::new(42);
    let (mgr, spawns, events) = place_roadblock(&tuning, &grid, &mut rng);
    assert_eq!(mgr.roadblocks.len(), 1, "one roadblock");
    let rb = &mgr.roadblocks[0];
    assert!(events.iter().any(|e| matches!(e, PursuitEvent::RoadblockPlaced { .. })));
    assert!(!grid.is_junction(rb.section));
    assert!(grid.length(rb.section, xz(rb.facing)) >= 40.0);
    assert!(!spawns.is_empty());
    // Placed 250 m ahead of the perp at the moment of placement (road centre within the look-ahead).
    assert!(rb.centre.x > 120.0, "centre {:?}", rb.centre);
    let half = GridRoads::WIDTH * 0.5;
    let line = xz(rb.centre);
    for s in &spawns {
        assert_eq!(s.roadblock, Some(rb.id));
        assert_eq!(s.goal, Goal::BlockRoute);
        assert_eq!(s.speed, 0.0);
        let lateral = (xz(s.position) - line).dot(Vec2::new(rb.across.x, rb.across.z)).abs();
        // The layout may run a little past the edge (MW setups allow up to ~1 m).
        assert!(lateral <= half + 1.5, "car {lateral} m off the centreline");
    }
    assert_eq!(rb.planned_cars.len(), spawns.len());
}

#[test]
fn spikes_follow_the_spike_chance() {
    let grid = GridRoads::new(8, 120.0);
    let mut rng = Rng::new(7);
    let (mgr, spawns, events) = place_roadblock(&heat(100.0, 100.0, 0.0), &grid, &mut rng);
    assert!(!spawns.is_empty());
    assert!(mgr.roadblocks[0].spikes);
    assert!(events.iter().any(|e| matches!(e, PursuitEvent::RoadblockPlaced { spikes: true, .. })));

    let mut rng = Rng::new(7);
    let (mgr, _spawns, events) = place_roadblock(&heat(100.0, 0.0, 0.0), &grid, &mut rng);
    assert!(!mgr.roadblocks[0].spikes);
    assert!(!events.iter().any(|e| matches!(e, PursuitEvent::RoadblockPlaced { spikes: true, .. })));
}

#[test]
fn ram_and_pass_detection() {
    let grid = GridRoads::new(8, 120.0);
    let tuning = heat(100.0, 0.0, 0.0);
    let mut rng = Rng::new(42);
    let (mut mgr, spawns, _) = place_roadblock(&tuning, &grid, &mut rng);
    let rb_id = mgr.roadblocks[0].id;
    let centre = mgr.roadblocks[0].centre;
    let facing = mgr.roadblocks[0].facing;
    let mut units: Vec<UnitSnapshot> = Vec::new();
    for (i, s) in spawns.iter().enumerate() {
        let id = 100 + i as u32;
        mgr.attach_unit(rb_id, id);
        units.push(UnitSnapshot { id, position: s.position, in_roadblock: true, ..Default::default() });
    }
    // Perp drives through the block, one car crashes right beside it.
    let past = centre + facing * 6.0;
    let perp = perp_at(past, 20.0, None);
    let mut crashed = units.clone();
    crashed[0].crashing = true;
    crashed[0].position = past + Vec3::new(0.0, 0.0, 2.0);
    let vis = |_: Vec3| false;
    let out = mgr.update(roadblock_input(PursuitState::Active, &perp, &crashed, &tuning, &grid, &mut rng, &vis));
    assert!(out.events.iter().any(|e| matches!(e, PursuitEvent::RoadblockRammed { id } if *id == rb_id)));
    assert!(mgr.roadblocks[0].rammed);
    assert!(!out.released.is_empty(), "cars are released to chase");

    // Second block: pass without contact.
    let mut rng = Rng::new(42);
    let (mut mgr, spawns, _) = place_roadblock(&tuning, &grid, &mut rng);
    let rb_id = mgr.roadblocks[0].id;
    let centre = mgr.roadblocks[0].centre;
    let facing = mgr.roadblocks[0].facing;
    let units: Vec<UnitSnapshot> = spawns
        .iter()
        .enumerate()
        .map(|(i, s)| {
            mgr.attach_unit(rb_id, 200 + i as u32);
            UnitSnapshot { id: 200 + i as u32, position: s.position, in_roadblock: true, ..Default::default() }
        })
        .collect();
    let perp = perp_at(centre + facing * 6.0, 20.0, None);
    let out = mgr.update(roadblock_input(PursuitState::Active, &perp, &units, &tuning, &grid, &mut rng, &vis));
    assert!(!out.events.iter().any(|e| matches!(e, PursuitEvent::RoadblockRammed { .. })));
    assert!(mgr.roadblocks[0].passed);
    assert_eq!(out.released.len(), units.len());
}

#[test]
fn roadblock_cleared_and_unseen_cars_despawned_once_perp_is_far() {
    let grid = GridRoads::new(8, 120.0);
    let tuning = heat(100.0, 0.0, 0.0);
    let mut rng = Rng::new(42);
    let (mut mgr, spawns, _) = place_roadblock(&tuning, &grid, &mut rng);
    let rb_id = mgr.roadblocks[0].id;
    let centre = mgr.roadblocks[0].centre;
    let units: Vec<UnitSnapshot> = spawns
        .iter()
        .enumerate()
        .map(|(i, s)| {
            mgr.attach_unit(rb_id, 300 + i as u32);
            UnitSnapshot { id: 300 + i as u32, position: s.position, in_roadblock: true, ..Default::default() }
        })
        .collect();
    // Perp turned away and is far from the block; nothing is visible. An unpassed block is only stale
    // (cleared when far) after STALE_AGE, 30 s: blocks are placed ~250 m ahead, so "far" alone is not enough.
    let far = Vec3::new(centre.x - 400.0, 0.0, centre.z);
    let perp = perp_at(far, 0.0, None);
    let vis = |_: Vec3| false;
    let first = mgr.update(roadblock_input(PursuitState::Active, &perp, &units, &tuning, &grid, &mut rng, &vis));
    assert!(!mgr.roadblocks.is_empty() && first.despawns.is_empty(), "a fresh unpassed block is kept");
    let (mut events, mut despawns) = (Vec::new(), Vec::new());
    for _ in 0..(31.0 / DT) as usize {
        let out = mgr.update(roadblock_input(PursuitState::Active, &perp, &units, &tuning, &grid, &mut rng, &vis));
        events.extend(out.events);
        despawns.extend(out.despawns);
        if mgr.roadblocks.is_empty() {
            break;
        }
    }
    assert!(mgr.roadblocks.is_empty());
    assert!(events.iter().any(|e| matches!(e, PursuitEvent::RoadblockCleared { id } if *id == rb_id)));
    despawns.sort_unstable();
    despawns.dedup();
    assert_eq!(despawns.len(), units.len());
}

#[test]
fn no_roadblocks_at_heat_one() {
    let grid = GridRoads::new(8, 120.0);
    // Heat 1 retail row: roadblock_probability 0 and search chance 0.
    let tuning = heat(0.0, 0.0, 0.0);
    let mut rng = Rng::new(1);
    let mut mgr = RoadblockManager::new();
    let mut pos = Vec3::new(120.0, 0.0, 360.0);
    for tick in 0..1200 {
        pos.x = 120.0 + 5.0 * DT * tick as f32;
        let perp = perp_at(pos, 5.0, None);
        let vis = |_: Vec3| false;
        let out = mgr.update(roadblock_input(PursuitState::Active, &perp, &[], &tuning, &grid, &mut rng, &vis));
        assert!(out.spawns.is_empty() && out.events.is_empty());
    }
    assert!(mgr.roadblocks.is_empty());
}
