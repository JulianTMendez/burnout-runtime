//! Road Rage on a synthetic catalog with synthetic runtime events (no simulation): takedown
//! attribution, time extensions, target / time-up / wreck-limit / idle-stop endings, and the
//! rank-derived tuning (BrnRoadRageMode.cpp, BrnRoadRageModeScoring.cpp, ModeManager road-rage arms).
use bp_events::catalog::*;
use bp_events::io::*;
use bp_events::mode::{GameMode, ModeContext, ModeSetup, Outcome};
use bp_events::modes::road_rage::{self, RoadRageMode, RoadRageProfile, RoadRageTuning, RETAIL_RANKS};
use bp_events::scoring::ScoringSystem;
use bp_events::{EventManager, Phase};
use bp_runtime::{CrashCause, EntityId, EntityType, Event, TakedownCredit, TickEvent, PLAYER};
use glam::{Quat, Vec3};
use std::sync::Arc;

const DT: f32 = 1.0 / 60.0;
const JUNCTION: u32 = 9;

fn rival(i: u16) -> EntityId {
    EntityId::new(EntityType::RaceCar as u8, i, 0)
}

fn catalog() -> Catalog {
    let event = EventDef {
        junction_id: JUNCTION,
        id: 0x86650,
        flags: 0,
        mode: EventMode::RoadRage,
        online_mode: 0,
        traffic_density: 1.0,
        boost_earning: 1.0,
        special_car: 0,
        checkpoints: vec![],
        time_limit_fast: 0.0,
        time_limit_slow: 0.0,
        rank_scores: [0; 6],
        rank_times: [0.0; 6],
        extension_time: 0.0,
        grid: (0..7).map(|i| GridSlot { personality_index: i, ..Default::default() }).collect(),
        start_rival_count: 0,
        add_rival_count: 0,
        astar_type: 0,
        shot_group: 0,
    };
    let start = EventStart {
        light_trigger_id: 0x3900_0002,
        junction_box_id: 2,
        event_junction_id: JUNCTION,
        position: Vec3::ZERO,
        trigger: BoxRegion { centre: Vec3::ZERO, half_extents: Vec3::splat(5.0), rotation: Quat::IDENTITY },
        grid: (0..8).map(|i| (Vec3::new(0.0, 0.0, -4.0 * i as f32), Vec3::Z)).collect(),
        online_grid: vec![],
        destinations: vec![],
        lanes: 2,
        county: None,
    };
    Catalog { events: vec![event], starts: vec![start], ..Default::default() }
}

fn credit(attacker: EntityId, victim: EntityId, tick: u64) -> TickEvent {
    TickEvent { tick, event: Event::Takedown(TakedownCredit { attacker: attacker.word(), victim: victim.word(), tick, cause: CrashCause::World, impulse: 1.0, chain_depth: 0, dispatch: None }) }
}
fn ev(tick: u64, event: Event) -> TickEvent {
    TickEvent { tick, event }
}

/// Drives the real EventManager.
struct Driver {
    m: EventManager,
    tick: u64,
    log: Vec<Notice>,
    requests: Vec<Request>,
}
impl Driver {
    fn new() -> Self {
        Self { m: EventManager::new(Arc::new(catalog())), tick: 0, log: vec![], requests: vec![] }
    }
    fn step_with(&mut self, events: &[TickEvent], controls: Controls) {
        self.tick += 1;
        let mut player = CarSnapshot::at(PLAYER, Vec3::ZERO);
        player.velocity = Vec3::new(0.0, 0.0, 20.0);
        let frame = Frame { tick: self.tick, dt: DT, player, player_vehicle: 0, opponents: &[], events, controls };
        let out = self.m.update(&frame);
        self.log.extend(out.notices);
        self.requests.extend(out.requests);
    }
    /// One tick with the player driving (so the idle stop never fires).
    fn drive(&mut self, events: &[TickEvent]) {
        self.step_with(events, Controls { accelerate: 1.0, ..Default::default() });
    }
    fn seconds(&mut self, s: f32) {
        for _ in 0..(s / DT).round() as u32 {
            self.drive(&[]);
        }
    }
    fn start(&mut self) {
        let player = CarSnapshot::at(PLAYER, Vec3::ZERO);
        let frame = Frame { tick: 0, dt: DT, player, player_vehicle: 0, opponents: &[], events: &[], controls: Controls::default() };
        let mut out = Output::default();
        self.m.start_event(JUNCTION, &frame, &mut out).expect("start road rage");
        self.log.extend(out.notices);
        self.requests.extend(out.requests);
        for _ in 0..600 {
            if self.m.phase() == Phase::InProgress {
                return;
            }
            self.drive(&[]);
        }
        panic!("never reached InProgress: {:?}", self.m.phase());
    }
    fn takedown(&mut self, victim: u16) {
        let e = credit(PLAYER, rival(victim), self.tick + 1);
        self.drive(&[e]);
    }
    fn wreck(&mut self) {
        let t = self.tick + 1;
        self.drive(&[ev(t, Event::VehicleCrash { entity: PLAYER, cause: CrashCause::World, direction: Vec3::Z })]);
        self.drive(&[ev(t + 1, Event::VehicleWrecked { entity: PLAYER })]);
        self.drive(&[ev(t + 2, Event::CarReset { entity: PLAYER })]);
    }
    fn count(&self, f: impl Fn(&Notice) -> bool) -> usize {
        self.log.iter().filter(|n| f(n)).count()
    }
    fn takedowns(&self) -> (u32, u32) {
        self.m.hud().mode_hud.takedowns.unwrap()
    }
    fn time_left(&self) -> f32 {
        self.m.hud().time_left.unwrap()
    }
    fn outcome(&self) -> Outcome {
        self.m.last_results().expect("results").outcome
    }
}

#[test]
fn retail_rank_tuning() {
    // Fresh career: rank 0, 3 takedowns, 180 s, +5 s HUD extension, 5 rivals, density 0.25.
    let t = RoadRageTuning::resolve(&[], &RoadRageProfile::default());
    assert_eq!((t.rank, t.takedown_target, t.time_limit, t.extension_time, t.rivals), (0, 3, 180.0, 5, 5));
    assert_eq!(t.rank_ratio, 0.0);
    assert_eq!(t.traffic_scale, 0.25);
    // 4 road-rage wins: rank 1 (threshold 3), a third of the way to rank 2 (threshold 6).
    assert_eq!(road_rage::rank_for_mode(&RETAIL_RANKS, 4), 1);
    assert_eq!(road_rage::takedown_target(&RETAIL_RANKS, 4), 7); // floor((10-6)/3 + 6 + 0.5)
    let ratio = road_rage::rank_ratio(&RETAIL_RANKS, 4);
    assert!((ratio - (1.0 * 20.0 / 3.0 + 20.0) * 0.01).abs() < 1e-5, "{ratio}");
    // Last rank: flat target, ratio 1, rivals capped at 7.
    assert_eq!(road_rage::takedown_target(&RETAIL_RANKS, 500), 30);
    assert_eq!(road_rage::rank_ratio(&RETAIL_RANKS, 500), 1.0);
    assert_eq!(road_rage::rival_count(1.0, 7), 7);
    assert_eq!(road_rage::rival_count(0.5, 6), 6);
    // CalculateMaxPlayerWrecks buckets.
    let w: Vec<u32> = [0u8, 2, 3, 4, 7, 8, 10].iter().map(|&s| road_rage::max_player_wrecks(s)).collect();
    assert_eq!(w, vec![2, 2, 3, 4, 4, 5, 5]);
    let deformed = RoadRageTuning::resolve(&[], &RoadRageProfile { player_strength: Some(8), unlock_deformed: true, ..Default::default() });
    assert_eq!(deformed.max_wrecks, 4);
}

#[test]
fn start_spawns_rank_rivals_and_cleans_up() {
    let mut d = Driver::new();
    d.start();
    let spawned: Vec<&OpponentSpawn> = d.requests.iter().filter_map(|r| if let Request::SpawnOpponents(v) = r { Some(v) } else { None }).flatten().collect();
    assert_eq!(spawned.len(), 5, "rank 0 fields 5 rivals");
    assert_eq!(spawned[0].entity, rival(1));
    assert!(d.requests.contains(&Request::GameModeFlags(road_rage::flags::ROAD_RAGE)));
    assert_eq!(road_rage::flags::ROAD_RAGE, 0xC431_4823);
    assert!(d.requests.contains(&Request::SetTrafficDensity(0.25)));
    d.seconds(1.0);
    assert!(d.requests.iter().any(|r| matches!(r, Request::OpponentAllowed { entity, allowed: true } if *entity == rival(5))));
    assert!(d.requests.iter().any(|r| matches!(r, Request::OpponentMadness { madness, .. } if *madness > 0.0)), "madness rises over time");
    d.step_with(&[], Controls { cancel: true, ..Default::default() });
    assert_eq!(d.m.phase(), Phase::FreeDrive);
    assert!(d.requests.contains(&Request::RemoveOpponents));
    assert!(d.m.scoring().racers.is_empty());
}

#[test]
fn takedowns_count_once_per_credit_and_extend_time() {
    let mut d = Driver::new();
    d.start();
    assert_eq!(d.takedowns(), (0, 3));
    d.seconds(10.0);
    let before = d.time_left();
    assert!((before - 170.0).abs() < 0.1, "{before}");
    // The same credit delivered twice in a tick and again next tick counts once.
    let t = d.tick + 1;
    let e = credit(PLAYER, rival(1), t);
    d.drive(&[e.clone(), ev(t, Event::TrafficTakedown(match &e.event { Event::Takedown(c) => *c, _ => unreachable!() }))]);
    d.drive(&[e]);
    assert_eq!(d.takedowns(), (1, 3));
    assert_eq!(d.count(|n| matches!(n, Notice::TimeExtended { seconds } if *seconds == 5.0)), 1);
    // +5 s extension +3 s cover, minus the two ticks.
    let after = d.time_left();
    assert!((after - (before + 8.0 - 2.0 * DT)).abs() < 1e-3, "{before} -> {after}");
    // The same rival taken down again later is a new credit (rivals respawn).
    d.seconds(1.0);
    d.takedown(1);
    assert_eq!(d.takedowns(), (2, 3));
    assert_eq!(d.count(|n| matches!(n, Notice::Takedown { .. })), 2);
}

#[test]
fn takedowns_by_or_of_others_are_not_credited() {
    let mut d = Driver::new();
    d.start();
    let t = d.tick + 1;
    d.drive(&[
        credit(rival(1), rival(2), t),                                      // rival on rival
        credit(rival(1), PLAYER, t),                                        // the player taken down
        credit(PLAYER, EntityId::new(EntityType::TrafficVehicle as u8, 3, 0), t), // traffic is not a rival
    ]);
    assert_eq!(d.takedowns().0, 0);
    assert_eq!(d.count(|n| matches!(n, Notice::TimeExtended { .. })), 0);
}

#[test]
fn reaching_the_target_does_not_end_the_run_and_time_up_succeeds() {
    let mut d = Driver::new();
    d.start();
    for v in 1..=3 {
        d.takedown(v);
        d.seconds(0.5);
    }
    assert_eq!(d.takedowns(), (3, 3));
    assert_eq!(d.m.phase(), Phase::InProgress, "the event runs on past the target");
    d.takedown(4);
    assert_eq!(d.takedowns(), (4, 3));
    // 180 + 4 * 8 s, then the 0.99 s expiry grace and the 3 s time-up outro.
    for _ in 0..(230.0 / DT) as u32 {
        if d.m.phase() != Phase::InProgress {
            break;
        }
        d.drive(&[]);
    }
    assert_ne!(d.m.phase(), Phase::InProgress);
    assert_eq!(d.outcome(), Outcome::Success { rank: 0 });
    let r = d.m.last_results().unwrap();
    assert_eq!(r.takedowns, Some(4));
    assert_eq!(d.count(|n| matches!(n, Notice::Finished(_))), 1);
}

#[test]
fn time_up_below_target_fails_after_the_outro_and_late_takedowns_do_not_count() {
    let mut d = Driver::new();
    d.start();
    d.takedown(1);
    // Deadline 188 s. Expiry at 188.99 s, finish 3 s later.
    d.seconds(188.0 + 0.99 + 0.2);
    assert_eq!(d.m.phase(), Phase::InProgress, "time-up outro");
    assert_eq!(d.time_left(), 0.0);
    d.takedown(2);
    assert_eq!(d.takedowns().0, 1, "no takedowns once the mode time has expired");
    d.seconds(2.5);
    assert_eq!(d.m.phase(), Phase::InProgress);
    d.seconds(0.5);
    assert_ne!(d.m.phase(), Phase::InProgress);
    assert_eq!(d.outcome(), Outcome::Fail(FailReason::TimeUp));
    assert_eq!(d.count(|n| matches!(n, Notice::Failed(FailReason::TimeUp))), 1);
}

#[test]
fn spending_the_crash_allowance_fails_below_target() {
    let mut d = Driver::new();
    d.start();
    // Unknown car strength -> 4 crashes. Crash + wreck + reset is ONE crash.
    for i in 1..=3 {
        d.wreck();
        assert_eq!(d.m.scoring().player().unwrap().wrecks, i);
    }
    d.seconds(1.0);
    assert_eq!(d.m.phase(), Phase::InProgress);
    d.wreck();
    d.seconds(0.2);
    assert_ne!(d.m.phase(), Phase::InProgress);
    assert_eq!(d.outcome(), Outcome::Fail(FailReason::TooManyWrecks));
    assert_eq!(d.m.last_results().unwrap().wrecks, 4);
    assert_eq!(d.count(|n| matches!(n, Notice::PlayerWrecked { .. })), 4);
}

#[test]
fn totalled_after_the_target_is_a_win() {
    let mut d = Driver::new();
    d.start();
    for v in 1..=3 {
        d.takedown(v);
    }
    for _ in 0..4 {
        d.wreck();
    }
    d.seconds(0.2);
    assert_eq!(d.outcome(), Outcome::Success { rank: 0 });
}

#[test]
fn stopping_without_input_ends_the_run() {
    let mut d = Driver::new();
    d.start();
    for v in 1..=3 {
        d.takedown(v);
    }
    // Stationary, no pedals: ShouldFinish after 4 s without input and 3 s stationary.
    let mut stopped = CarSnapshot::at(PLAYER, Vec3::ZERO);
    stopped.velocity = Vec3::ZERO;
    for _ in 0..(5.0 / DT) as u32 {
        if d.m.phase() != Phase::InProgress {
            break;
        }
        d.tick += 1;
        let frame = Frame { tick: d.tick, dt: DT, player: stopped, player_vehicle: 0, opponents: &[], events: &[], controls: Controls::default() };
        let out = d.m.update(&frame);
        d.log.extend(out.notices);
    }
    assert_ne!(d.m.phase(), Phase::InProgress);
    assert_eq!(d.outcome(), Outcome::Success { rank: 0 });
}

#[test]
fn direct_mode_wreck_limit_follows_car_strength() {
    let cat = catalog();
    let player = CarSnapshot::at(PLAYER, Vec3::ZERO);
    let setup = ModeSetup { event: cat.events.first().cloned(), start: cat.starts.first().cloned(), destination: None, player, player_vehicle: 0 };
    let ctx = ModeContext { catalog: &cat, setup: &setup };
    let mut mode = RoadRageMode::with_profile(RoadRageProfile { player_strength: Some(1), ..Default::default() });
    let mut scoring = ScoringSystem::default();
    let mut out = Output::default();
    mode.start(&ctx, &mut scoring, &mut out);
    mode.on_go(&ctx, &mut scoring, &mut out);
    assert_eq!(mode.wrecks(), (0, 2));
    let controls = Controls { accelerate: 1.0, ..Default::default() };
    let mut finished = None;
    for tick in 1..40u64 {
        let events = match tick {
            1 => vec![ev(tick, Event::CarCrashed { entity: PLAYER, normal: Vec3::Y, speed_mph: 60.0 }), ev(tick, Event::VehicleCrash { entity: PLAYER, cause: CrashCause::World, direction: Vec3::Z })],
            2 => vec![ev(tick, Event::CarReset { entity: PLAYER })],
            3 => vec![ev(tick, Event::VehicleWrecked { entity: PLAYER })],
            _ => vec![],
        };
        let frame = Frame { tick, dt: DT, player, player_vehicle: 0, opponents: &[], events: &events, controls };
        scoring.tick_timer(DT);
        for e in &events {
            mode.handle_event(&ctx, e, &frame, &mut scoring, &mut out);
        }
        mode.update(&ctx, &frame, &mut scoring, &mut out);
        if let Some(o) = mode.should_finish(&ctx, &scoring) {
            assert!(finished.is_none(), "finish reported once");
            finished = Some(o);
        }
    }
    assert_eq!(mode.wrecks(), (2, 2));
    assert_eq!(finished, Some(Outcome::Fail(FailReason::TooManyWrecks)));
}
