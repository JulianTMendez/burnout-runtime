//! Race / Burning Route rules on synthetic catalogs (track 2).
use bp_events::catalog::*;
use bp_events::io::*;
use bp_events::modes::burning_route;
use bp_events::modes::race::{self, rival_entity};
use bp_events::route::{finish_landmark, Progress, Route};
use bp_events::{EventManager, Phase};
use bp_runtime::{EntityId, PLAYER};
use glam::{Quat, Vec3};
use std::sync::Arc;

const DT: f32 = 1.0 / 60.0;

fn gate(id: u64, z: f32) -> Landmark {
    Landmark {
        id,
        design_index: 0,
        online: false,
        regions: vec![BoxRegion { centre: Vec3::new(0.0, 0.0, z), half_extents: Vec3::new(20.0, 10.0, 1.0), rotation: Quat::IDENTITY }],
        grid: vec![],
        flags: 0,
    }
}

fn event(junction: u32, mode: EventMode, checkpoints: &[u32], rivals: u8) -> EventDef {
    EventDef {
        junction_id: junction,
        id: junction * 10,
        flags: 0,
        mode,
        online_mode: 0,
        traffic_density: 0.5,
        boost_earning: 1.0,
        special_car: 0,
        checkpoints: checkpoints.iter().map(|&l| Checkpoint { landmark_id: l, block_sections: vec![l + 1000] }).collect(),
        time_limit_fast: 5.0,
        time_limit_slow: 10.0,
        rank_scores: [0; 6],
        rank_times: [0.0; 6],
        extension_time: 0.0,
        grid: (0..rivals).map(|i| GridSlot { personality_index: i as u32, flags: 1, ..Default::default() }).collect(),
        start_rival_count: rivals,
        add_rival_count: 1,
        astar_type: 0,
        shot_group: 0,
    }
}

fn start(junction: u32, at: Vec3) -> EventStart {
    EventStart {
        light_trigger_id: 0x3900_0000 | junction,
        junction_box_id: junction,
        event_junction_id: junction,
        position: at,
        trigger: BoxRegion { centre: at, half_extents: Vec3::splat(5.0), rotation: Quat::IDENTITY },
        grid: (0..4).map(|i| (at + Vec3::new(i as f32 * 3.0, 0.0, 1.0), Vec3::Z)).collect(),
        online_grid: vec![],
        // A junction destination that is NOT the event's finish: must be ignored.
        destinations: vec![Destination { landmark_id: 999, difficulty: 0 }],
        lanes: 2,
        county: None,
    }
}

fn catalog() -> Catalog {
    let race = event(1, EventMode::Race, &[100, 200, 300], 3);
    let mut br = event(2, EventMode::BurningRoute, &[100, 300], 0);
    br.special_car = 0xCA7;
    Catalog {
        events: vec![race, br],
        starts: vec![start(1, Vec3::ZERO), start(2, Vec3::new(500.0, 0.0, 0.0))],
        landmarks: vec![gate(100, 50.0), gate(200, 100.0), gate(300, 150.0), gate(999, 400.0)],
        personalities: vec![Personality { skill: 0.5, ..Default::default() }; 4],
        ..Default::default()
    }
}

struct Sim {
    m: EventManager,
    tick: u64,
    player: Vec3,
    opps: Vec<CarSnapshot>,
    vehicle: u64,
    log: Vec<Notice>,
    requests: Vec<Request>,
}
impl Sim {
    fn new() -> Self {
        Self { m: EventManager::new(Arc::new(catalog())), tick: 0, player: Vec3::ZERO, opps: vec![], vehicle: 0, log: vec![], requests: vec![] }
    }
    fn frame_out(&mut self, mut controls: Controls) -> Output {
        self.tick += 1;
        // Hold the throttle: an idle player trips GameMode::ShouldExit (manager).
        controls.accelerate = 1.0;
        let frame = Frame { tick: self.tick, dt: DT, player: CarSnapshot::at(PLAYER, self.player), player_vehicle: self.vehicle, opponents: &self.opps, events: &[], controls };
        let out = self.m.update(&frame);
        self.absorb(&out);
        out
    }
    fn absorb(&mut self, out: &Output) {
        for r in &out.requests {
            match r {
                Request::PlacePlayer { position, .. } => self.player = *position,
                Request::SpawnOpponents(v) => self.opps = v.iter().map(|s| CarSnapshot::at(s.entity, s.position)).collect(),
                Request::RemoveOpponents => self.opps.clear(),
                _ => {}
            }
        }
        self.requests.extend(out.requests.iter().cloned());
        self.log.extend(out.notices.iter().cloned());
    }
    fn start(&mut self, junction: u32) -> Result<(), String> {
        let frame = Frame { tick: 0, dt: DT, player: CarSnapshot::at(PLAYER, self.player), player_vehicle: self.vehicle, opponents: &[], events: &[], controls: Controls::default() };
        let mut out = Output::default();
        let r = self.m.start_event(junction, &frame, &mut out);
        self.absorb(&out);
        r
    }
    fn to_in_progress(&mut self) {
        for _ in 0..2000 {
            if self.m.phase() == Phase::InProgress {
                return;
            }
            self.frame_out(Controls::default());
        }
        panic!("never reached InProgress");
    }
    /// Move the player and each opponent by its own velocity (m/s along +Z unless given).
    fn drive(&mut self, player_v: Vec3, opp_v: &[Vec3]) -> Output {
        self.player += player_v * DT;
        for (o, v) in self.opps.iter_mut().zip(opp_v) {
            o.position += *v * DT;
        }
        self.frame_out(Controls::default())
    }
    fn count(&self, f: impl Fn(&Notice) -> bool) -> usize {
        self.log.iter().filter(|n| f(n)).count()
    }
}

#[test]
fn finish_is_last_checkpoint_not_junction_destination() {
    let c = catalog();
    assert_eq!(finish_landmark(&c.events[0]), Some(300));
    let r = Route::for_event(&c, Some(&c.events[0]), Some(999));
    assert_eq!(r.gates.iter().map(|g| g.id).collect::<Vec<_>>(), vec![100, 200, 300]);
}

#[test]
fn checkpoints_must_be_hit_in_order() {
    let c = catalog();
    let r = Route::for_event(&c, Some(&c.events[0]), None);
    let mut next = 0;
    // Skip gate 100 by driving beside it (x = 30 is outside its 20 m half width), then cross 200.
    assert_eq!(r.advance(&mut next, Vec3::new(30.0, 0.0, 49.0), Vec3::new(30.0, 0.0, 51.0)), Progress::None);
    assert_eq!(r.advance(&mut next, Vec3::new(0.0, 0.0, 99.0), Vec3::new(0.0, 0.0, 101.0)), Progress::None, "skipped gate blocks the rest");
    assert_eq!(next, 0);
    assert_eq!(r.advance(&mut next, Vec3::new(0.0, 0.0, 49.5), Vec3::new(0.0, 0.0, 50.5)), Progress::Checkpoint(0));
    // A placement jump of >= 10 m through a gate triggers nothing.
    assert_eq!(r.advance(&mut next, Vec3::new(0.0, 0.0, 90.0), Vec3::new(0.0, 0.0, 110.0)), Progress::None);
    assert_eq!(r.advance(&mut next, Vec3::new(0.0, 0.0, 99.5), Vec3::new(0.0, 0.0, 100.5)), Progress::Checkpoint(1));
    assert_eq!(r.advance(&mut next, Vec3::new(0.0, 0.0, 149.5), Vec3::new(0.0, 0.0, 150.5)), Progress::Finished);
}

#[test]
fn race_spawns_rivals_on_the_grid() {
    let mut s = Sim::new();
    s.start(1).unwrap();
    let spawn = s.requests.iter().find_map(|r| if let Request::SpawnOpponents(v) = r { Some(v.clone()) } else { None }).unwrap();
    assert_eq!(spawn.len(), 3);
    assert_eq!(spawn[0].entity, rival_entity(0));
    assert_eq!(spawn[0].grid_slot, 1, "player owns slot 0");
    assert_eq!(spawn[2].flags, 1);
    assert!(s.requests.iter().any(|r| matches!(r, Request::OpponentRoute { waypoints, .. } if waypoints.len() == 3)));
    assert!(s.requests.iter().any(|r| matches!(r, Request::GameModeFlags(f) if *f == race::flags::RACE)));
    assert_eq!(s.player, Vec3::new(0.0, 0.0, 1.0));
    assert_eq!(s.m.scoring().racers.len(), 4);
}

#[test]
fn race_finishing_order_and_player_win() {
    let mut s = Sim::new();
    s.start(1).unwrap();
    s.to_in_progress();
    // Player fastest, then rival 1, rival 0, rival 2.
    let opp_v = [Vec3::Z * 20.0, Vec3::Z * 25.0, Vec3::Z * 10.0];
    for _ in 0..2000 {
        if s.m.phase() != Phase::InProgress {
            break;
        }
        s.drive(Vec3::Z * 30.0, &opp_v);
    }
    assert_eq!(s.count(|n| matches!(n, Notice::CheckpointPassed { .. })), 2);
    assert_eq!(s.count(|n| matches!(n, Notice::Finished(_))), 1);
    let r = s.m.last_results().unwrap().clone();
    assert!(r.won());
    assert_eq!(r.position, Some((1, 4)));
    assert!((r.time.unwrap() - 149.0 / 30.0).abs() < 0.1, "time {:?}", r.time);
    // The race ends when the player finishes; rivals are still racing, ordered by progress.
    let order: Vec<EntityId> = r.order.iter().map(|w| EntityId::from_word(*w)).collect();
    assert_eq!(order, vec![PLAYER, rival_entity(1), rival_entity(0), rival_entity(2)]);
}

#[test]
fn race_lost_when_a_rival_finishes_first() {
    let mut s = Sim::new();
    s.start(1).unwrap();
    s.to_in_progress();
    let opp_v = [Vec3::Z * 40.0, Vec3::Z * 10.0, Vec3::Z * 50.0];
    for _ in 0..3000 {
        if s.m.phase() != Phase::InProgress {
            break;
        }
        s.drive(Vec3::Z * 30.0, &opp_v);
    }
    let r = s.m.last_results().unwrap().clone();
    assert!(!r.won());
    assert_eq!(r.outcome, bp_events::Outcome::Fail(FailReason::TargetNotReached));
    assert_eq!(r.position, Some((3, 4)));
    let order: Vec<EntityId> = r.order.iter().map(|w| EntityId::from_word(*w)).collect();
    assert_eq!(&order[..3], &[rival_entity(2), rival_entity(0), PLAYER]);
    assert_eq!(s.count(|n| matches!(n, Notice::Finished(_))), 1);
    // Results -> free drive cleans up the rivals.
    s.frame_out(Controls::default());
    s.frame_out(Controls { accept: true, ..Default::default() });
    assert_eq!(s.m.phase(), Phase::FreeDrive);
    assert!(s.opps.is_empty());
}

#[test]
fn burning_route_wrong_car_blocked() {
    let mut s = Sim::new();
    s.player = Vec3::new(500.0, 0.0, 0.0);
    s.vehicle = 0x1234;
    assert!(s.start(2).is_err());
    assert_eq!(s.m.phase(), Phase::FreeDrive);
    assert_eq!(s.count(|n| matches!(n, Notice::EventRequiresCar { car: 0xCA7, .. })), 1);
    let c = catalog();
    assert!(!burning_route::eligible(&c.events[1], 0x1234));
    assert!(burning_route::eligible(&c.events[1], 0xCA7));
    assert!(burning_route::eligible(&c.events[0], 0x1234), "no special car: anyone");
    assert_eq!(burning_route::reward_car(&c.events[1]), Some(0xCA7));
}

fn br_sim() -> Sim {
    let mut s = Sim::new();
    s.player = Vec3::new(500.0, 0.0, 0.0);
    s.vehicle = 0xCA7;
    s.start(2).unwrap();
    s.to_in_progress();
    s
}

#[test]
fn burning_route_success_inside_the_limit() {
    let mut s = br_sim();
    // Gates at z = 50 and z = 150 but x = 0; the grid is at x = 500. Drive back to x = 0 first
    // via a placement (teleports never trigger), then race.
    s.player = Vec3::new(0.0, 0.0, 1.0);
    s.frame_out(Controls::default());
    for _ in 0..2000 {
        if s.m.phase() != Phase::InProgress {
            break;
        }
        s.drive(Vec3::Z * 30.0, &[]);
    }
    let r = s.m.last_results().unwrap().clone();
    assert!(r.won(), "{r:?}");
    assert!(r.time.unwrap() < 10.0);
    assert_eq!(s.count(|n| matches!(n, Notice::Failed(_))), 0);
}

#[test]
fn burning_route_time_up_fails_after_the_outro() {
    let mut s = br_sim();
    s.player = Vec3::new(0.0, 0.0, 1.0);
    s.frame_out(Controls::default());
    let mut ticks = 0;
    // 5 m/s: the finish (149 m) takes ~30 s, far over the 10 s limit.
    while s.m.phase() == Phase::InProgress && ticks < 5000 {
        s.drive(Vec3::Z * 5.0, &[]);
        ticks += 1;
    }
    // Expires at limit + 0.99 s, then a 3 s time-up outro.
    let t = ticks as f32 * DT;
    assert!((t - (10.0 + 0.99 + 3.0)).abs() < 0.2, "failed at {t}");
    let r = s.m.last_results().unwrap().clone();
    assert_eq!(r.outcome, bp_events::Outcome::Fail(FailReason::TimeUp));
    assert_eq!(s.count(|n| matches!(n, Notice::Failed(FailReason::TimeUp))), 1);
    assert_eq!(s.count(|n| matches!(n, Notice::Finished(_))), 1);
}

#[test]
fn burning_route_finish_during_time_up_outro_does_not_count() {
    let mut s = br_sim();
    s.player = Vec3::new(0.0, 0.0, 1.0);
    s.frame_out(Controls::default());
    // Sit still past the deadline (enter the outro), then cross both gates.
    for _ in 0..((11.2 / DT) as u32) {
        s.drive(Vec3::ZERO, &[]);
    }
    assert_eq!(s.m.phase(), Phase::InProgress);
    while s.m.phase() == Phase::InProgress {
        s.drive(Vec3::Z * 80.0, &[]);
    }
    assert_eq!(s.m.last_results().unwrap().outcome, bp_events::Outcome::Fail(FailReason::TimeUp));
}
