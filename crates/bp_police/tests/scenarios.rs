//! Deterministic end-to-end pursuit scenarios over the synthetic grid. The director runs exactly as in
//! the game; units are moved by a simple kinematic stand-in for the host (accelerate / brake toward the
//! ordered speed, turn toward the ordered target at a bounded rate). These prove the pursuit LOGIC
//! (detection, escalation, dispatch, roadblocks, search, escape, bust) end to end and reproducibly;
//! driving on the real physics is the viewer's `--police` playtest.
use bp_police::director::{DirectorConfig, DirectorInput, PursuitDirector};
use bp_police::perception::ClearSight;
use bp_police::road::{GridRoads, RoadGraph};
use bp_police::tuning::PursuitTuning;
use bp_police::*;
use glam::Vec3;

struct Unit {
    snap: UnitSnapshot,
}

fn step_unit(u: &mut Unit, order: &UnitOrder, dt: f32) {
    let s = &mut u.snap;
    if s.wrecked {
        return;
    }
    let to = Vec3::new(order.target.x - s.position.x, 0.0, order.target.z - s.position.z);
    let want = if order.hold { 0.0 } else { order.desired_speed.min(45.0) };
    if to.length() > 0.5 {
        let desired = to.normalize();
        let f = s.forward;
        let angle = (f.x * desired.z - f.z * desired.x).atan2(f.dot(desired));
        let turn = angle.clamp(-1.6 * dt, 1.6 * dt);
        let (sin, cos) = turn.sin_cos();
        s.forward = Vec3::new(f.x * cos - f.z * sin, 0.0, f.x * sin + f.z * cos).normalize();
    }
    let accel = if want > s.speed { 9.0 } else { -14.0 };
    s.speed = (s.speed + accel * dt).clamp(0.0, want.max(0.0).max(s.speed + accel * dt).min(if want > s.speed { want } else { f32::MAX }));
    if want <= s.speed {
        s.speed = s.speed.max(want);
        s.speed = (s.speed - 14.0 * dt).max(want);
    }
    s.velocity = s.forward * s.speed;
    s.position += s.velocity * dt;
    s.lights_on = order.lights;
}

struct Sim {
    grid: GridRoads,
    director: PursuitDirector,
    units: Vec<Unit>,
    perp: PerpSnapshot,
    log: Vec<PursuitEvent>,
}

impl Sim {
    fn new(tuning: PursuitTuning, heat: f32) -> Self {
        let grid = GridRoads::new(12, 150.0);
        let director = PursuitDirector::new(tuning, DirectorConfig { start_heat: heat, max_heat: 5.0, ..Default::default() });
        let perp = PerpSnapshot { position: Vec3::new(150.0, 0.0, 600.0), forward: Vec3::X, ..Default::default() };
        Sim { grid, director, units: vec![], perp, log: vec![] }
    }

    fn tick(&mut self, dt: f32, infraction: bool) {
        let snaps: Vec<UnitSnapshot> = self.units.iter().map(|u| u.snap).collect();
        let perp_pos = self.perp.position;
        let visible = move |p: Vec3| p.distance(perp_pos) < 100.0;
        let contacts: Vec<UnitId> = snaps.iter().filter(|u| u.position.distance(self.perp.position) < 3.0).map(|u| u.id).collect();
        let mut perp = self.perp;
        perp.section = self.grid.nearest(perp.position);
        let out = self.director.tick(DirectorInput {
            dt,
            perp,
            units: &snaps,
            road: &self.grid,
            los: &ClearSight,
            visible: &visible,
            infraction,
            contacts: &contacts,
            traffic_hits: 0,
            spikes_hit: false,
        });
        for (id, req) in out.spawns {
            assert!(!visible(req.position), "spawn in view at {:?}", req.position);
            self.units.push(Unit {
                snap: UnitSnapshot { id, position: req.position, forward: req.forward, speed: req.speed, velocity: req.forward * req.speed, in_roadblock: req.roadblock.is_some(), section: req.section, ..Default::default() },
            });
        }
        for id in &out.despawns {
            self.units.retain(|u| u.snap.id != *id);
        }
        for (id, order) in &out.orders {
            if let Some(u) = self.units.iter_mut().find(|u| u.snap.id == *id) {
                step_unit(u, order, dt);
            }
        }
        self.perp.position += self.perp.velocity * dt;
        self.log.extend(out.events);
    }

    fn state(&self) -> PursuitState {
        self.director.state.state
    }
}

const DT: f32 = 1.0 / 30.0;

#[test]
fn speeding_past_a_patrol_starts_a_pursuit_and_units_converge() {
    let mut sim = Sim::new(PursuitTuning::design_default(), 1.0);
    // let patrols spawn and settle while the perp idles
    for _ in 0..(10.0 / DT) as usize {
        sim.tick(DT, false);
    }
    assert_eq!(sim.state(), PursuitState::Idle);
    assert!(!sim.units.is_empty(), "patrol cars are dispatched while idle");
    // the perp speeds through the city toward the nearest patrol
    let cop = sim.units[0].snap.position;
    sim.perp.position = cop + Vec3::new(-120.0, 0.0, 0.0);
    sim.perp.velocity = Vec3::X * 40.0;
    sim.perp.forward = Vec3::X;
    sim.perp.speed = 40.0;
    for _ in 0..(20.0 / DT) as usize {
        sim.tick(DT, false);
        if sim.state() == PursuitState::Active {
            break;
        }
    }
    assert!(matches!(sim.state(), PursuitState::Active | PursuitState::Detected), "{:?}", sim.state());
    // keep driving: more units are dispatched and distinct goals appear
    for _ in 0..(30.0 / DT) as usize {
        sim.tick(DT, false);
    }
    let goals: std::collections::HashSet<_> = sim.director.debug_view().units.iter().map(|u| u.1).collect();
    assert!(sim.units.len() >= 2, "{} units", sim.units.len());
    assert!(goals.len() >= 2 || sim.units.len() < 3, "goals {goals:?}");
}

#[test]
fn a_stopped_perp_surrounded_by_cops_is_busted_but_not_instantly() {
    let mut sim = Sim::new(PursuitTuning::design_default(), 1.0);
    sim.director.force_start();
    sim.perp.speed = 0.0;
    let mut busted_at = None;
    for i in 0..(120.0 / DT) as usize {
        sim.tick(DT, false);
        if sim.state() == PursuitState::Busted {
            busted_at = Some(i as f32 * DT);
            break;
        }
        if i % 150 == 0 {
            let d = sim.director.debug_view();
            let near = sim.units.iter().map(|u| u.snap.position.distance(sim.perp.position)).fold(f32::MAX, f32::min);
            eprintln!("t {:.0} {:?} units {} near {:.1} bust {:.2} seen {:.1} goals {:?}", i as f32 * DT, d.state, sim.units.len(), near, d.bust_timer, d.time_since_seen, d.units.iter().map(|u| (u.1, u.3 as i32)).collect::<Vec<_>>());
        }
    }
    let t = busted_at.expect("a stationary perp is eventually busted");
    assert!(t > 5.0, "bust took {t:.1} s");
    assert!(sim.log.iter().any(|e| matches!(e, PursuitEvent::Busted)));
    assert_eq!(sim.director.results.last().unwrap().outcome, PursuitState::Busted);
}

#[test]
fn outrunning_the_cops_leads_to_search_then_escape() {
    let mut sim = Sim::new(PursuitTuning::design_default(), 1.0);
    sim.director.force_start();
    // wait (stationary) until the dispatched cops have actually seen the perp
    for _ in 0..(60.0 / DT) as usize {
        sim.tick(DT, false);
        if sim.state() == PursuitState::Active {
            break;
        }
    }
    assert_eq!(sim.state(), PursuitState::Active, "the cops never found the perp");
    // then the perp vanishes far across the map at a speed no cop matches
    sim.perp.velocity = Vec3::Z * 90.0;
    sim.perp.forward = Vec3::Z;
    sim.perp.speed = 90.0;
    let mut saw = std::collections::HashSet::new();
    for _ in 0..(400.0 / DT) as usize {
        sim.tick(DT, false);
        saw.insert(sim.state());
        if sim.perp.position.z > 1500.0 {
            sim.perp.position.z = -100000.0; // gone: far beyond any line of sight
            sim.perp.velocity = Vec3::ZERO;
            sim.perp.speed = 0.0;
        }
        if sim.state() == PursuitState::Escaped {
            break;
        }
    }
    assert!(saw.contains(&PursuitState::Evading), "{saw:?}");
    assert!(saw.contains(&PursuitState::Searching) || saw.contains(&PursuitState::Cooldown), "{saw:?}");
    assert_eq!(sim.state(), PursuitState::Escaped, "{saw:?}");
    let r = sim.director.results.last().unwrap();
    assert!(r.duration > 4.0 && r.bounty > 0, "{r:?}");
}

#[test]
fn heat_escalates_during_a_long_pursuit() {
    let mut t = PursuitTuning::design_default();
    for h in &mut t.heats {
        h.time_per_heat_level = 1.0;
        h.scale_escalation_per_bucket = vec![20.0; 15];
    }
    let mut sim = Sim::new(t, 1.0);
    sim.director.force_start();
    sim.perp.velocity = Vec3::X * 20.0;
    sim.perp.speed = 20.0;
    for _ in 0..(50.0 / DT) as usize {
        sim.tick(DT, false);
        // keep the perp on the map and in sight
        if sim.perp.position.x > 1500.0 {
            sim.perp.velocity = -sim.perp.velocity;
            sim.perp.forward = -sim.perp.forward;
        }
        if sim.perp.position.x < 50.0 {
            sim.perp.velocity = -sim.perp.velocity;
            sim.perp.forward = -sim.perp.forward;
        }
    }
    assert!(sim.director.heat.level() >= 2, "heat {}", sim.director.heat.heat);
    assert!(sim.log.iter().any(|e| matches!(e, PursuitEvent::HeatChanged { .. })));
}

#[test]
fn roadblocks_are_placed_ahead_on_road_sections_at_high_heat() {
    let mut t = PursuitTuning::design_default();
    for h in &mut t.heats {
        h.roadblock_probability = 100.0;
        h.minimum_support_delay = 0.0;
    }
    let mut sim = Sim::new(t, 4.0);
    sim.director.force_start();
    sim.perp.position = Vec3::new(150.0, 0.0, 300.0);
    sim.perp.velocity = Vec3::X * 25.0;
    sim.perp.forward = Vec3::X;
    sim.perp.speed = 25.0;
    let mut placed = None;
    for _ in 0..(40.0 / DT) as usize {
        sim.tick(DT, false);
        if let Some(rb) = sim.director.roadblocks.roadblocks.first() {
            placed = Some((rb.centre, rb.section));
            break;
        }
    }
    let (centre, section) = placed.expect("a roadblock request at 100% places one");
    assert!(!sim.grid.is_junction(section), "roadblock on a junction");
    assert!(centre.x > sim.perp.position.x, "roadblock behind the perp: {centre:?} vs {:?}", sim.perp.position);
    assert!(sim.log.iter().any(|e| matches!(e, PursuitEvent::RoadblockPlaced { .. })));
}

#[test]
fn a_raised_pursuit_cannot_be_evaded_before_any_cop_has_seen_the_perp() {
    let mut sim = Sim::new(PursuitTuning::design_default(), 1.0);
    sim.director.force_start();
    // the perp is far beyond every sight line from the start
    sim.perp.position = Vec3::new(1650.0, 0.0, 1650.0);
    for _ in 0..(30.0 / DT) as usize {
        sim.tick(DT, false);
        assert!(!matches!(sim.state(), PursuitState::Escaped | PursuitState::Evading | PursuitState::Cooldown), "{:?}", sim.state());
    }
}

#[test]
fn identical_seeds_replay_identically() {
    let run = || {
        let mut sim = Sim::new(PursuitTuning::design_default(), 2.0);
        sim.director.force_start();
        sim.perp.velocity = Vec3::X * 30.0;
        sim.perp.speed = 30.0;
        for _ in 0..(30.0 / DT) as usize {
            sim.tick(DT, false);
        }
        (sim.units.iter().map(|u| (u.snap.id, (u.snap.position * 100.0).round())).collect::<Vec<_>>(), sim.state())
    };
    assert_eq!(run(), run());
}
