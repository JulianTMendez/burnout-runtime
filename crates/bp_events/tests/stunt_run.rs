//! Stunt Run through the EventManager: start, timer, success at target, failure below it,
//! idle finish, crash notices.
use bp_events::catalog::*;
use bp_events::io::*;
use bp_events::mode::Outcome;
use bp_events::modes::stunt_scoring::StuntKind;
use bp_events::{EventManager, Phase};
use bp_runtime::{Event, TickEvent, PLAYER};
use glam::{Quat, Vec3};
use std::sync::Arc;

const DT: f32 = 1.0 / 60.0;
const JUNCTION: u32 = 9;

#[test]
fn physical_collectible_events_feed_stunt_run_scoring() {
    use bp_runtime::interactions::{CollectibleKind, InteractionEvent};
    let mut d = Driver::new(100_000, 60.0);
    d.start();
    let before = d.m.hud().mode_hud.combo_points.unwrap_or(0);
    let tick = d.tick + 1;
    let event = TickEvent {
        tick,
        event: Event::Interaction(InteractionEvent::Collectible {
            key: 123,
            kind: CollectibleKind::Billboard,
            first: true,
            count: 1,
            total: 120,
            zone: Some(1),
            instance: Some(2),
        }),
    };
    let car = d.car();
    d.step_with(car, Controls::default(), &[event]);
    // World elements enter the existing buffered stunt pot; they bank after
    // its settling delay rather than appearing as immediate combo points.
    d.drive(1.0);
    assert!(
        d.m.hud().mode_hud.combo_points.unwrap_or(0) > before,
        "billboard hit must reach the active stunt scorer"
    );
}

fn catalog(target: i32, time: f32) -> Catalog {
    let event = EventDef {
        junction_id: JUNCTION,
        id: 90,
        flags: 0,
        mode: EventMode::StuntAttack,
        online_mode: 0,
        traffic_density: 0.5,
        boost_earning: 1.0,
        special_car: 0,
        checkpoints: vec![],
        time_limit_fast: 0.0,
        time_limit_slow: 0.0,
        rank_scores: [target, target * 2, 0, 0, 0, 0],
        rank_times: [time, 0.0, 0.0, 0.0, 0.0, 0.0],
        extension_time: 0.0,
        grid: vec![],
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
        trigger: BoxRegion {
            centre: Vec3::new(0.0, 0.0, -500.0),
            half_extents: Vec3::splat(1.0),
            rotation: Quat::IDENTITY,
        },
        grid: vec![(Vec3::new(0.0, 0.0, 1.0), Vec3::Z)],
        online_grid: vec![],
        destinations: vec![],
        lanes: 2,
        county: None,
    };
    Catalog {
        events: vec![event],
        starts: vec![start],
        ..Default::default()
    }
}

struct Driver {
    m: EventManager,
    tick: u64,
    pos: Vec3,
    log: Vec<Notice>,
    requests: Vec<Request>,
}
impl Driver {
    fn new(target: i32, time: f32) -> Self {
        Self {
            m: EventManager::new(Arc::new(catalog(target, time))),
            tick: 0,
            pos: Vec3::ZERO,
            log: vec![],
            requests: vec![],
        }
    }
    fn car(&self) -> CarSnapshot {
        let mut c = CarSnapshot::at(PLAYER, self.pos);
        c.velocity = Vec3::Z * 20.0;
        c
    }
    fn step_with(&mut self, car: CarSnapshot, controls: Controls, events: &[TickEvent]) -> Output {
        self.tick += 1;
        self.pos += car.velocity * DT;
        let mut car = car;
        car.position = self.pos;
        let frame = Frame {
            tick: self.tick,
            dt: DT,
            player: car,
            player_vehicle: 0,
            opponents: &[],
            events,
            controls,
        };
        let out = self.m.update(&frame);
        self.log.extend(out.notices.iter().cloned());
        self.requests.extend(out.requests.iter().cloned());
        out
    }
    fn drive(&mut self, secs: f32) {
        let controls = Controls {
            accelerate: 1.0,
            ..Default::default()
        };
        for _ in 0..(secs / DT).round() as usize {
            let c = self.car();
            self.step_with(c, controls, &[]);
        }
    }
    fn jump(&mut self, secs: f32) {
        let controls = Controls {
            accelerate: 1.0,
            ..Default::default()
        };
        for _ in 0..(secs / DT).round() as usize {
            let mut c = self.car();
            c.wheels_on_ground = 0;
            self.step_with(c, controls, &[]);
        }
    }
    fn start(&mut self) {
        let c = self.car();
        let frame = Frame {
            tick: 0,
            dt: DT,
            player: c,
            player_vehicle: 0,
            opponents: &[],
            events: &[],
            controls: Controls::default(),
        };
        let mut out = Output::default();
        self.m.start_event(JUNCTION, &frame, &mut out).unwrap();
        self.requests.extend(out.requests);
        // Skip the 6 s intro, run the countdown.
        let accept = Controls {
            accept: true,
            ..Default::default()
        };
        let c = self.car();
        self.step_with(c, accept, &[]);
        while self.m.phase() != Phase::InProgress {
            let c = self.car();
            self.step_with(c, Controls::default(), &[]);
        }
    }
    fn run_until_results(&mut self, max_secs: f32) -> f32 {
        let mut t = 0.0;
        while self.m.phase() == Phase::InProgress && t < max_secs {
            self.drive(DT);
            t += DT;
        }
        t
    }
}

#[test]
fn start_requests_stunt_setup_and_hud() {
    let mut d = Driver::new(1000, 60.0);
    d.start();
    assert!(d.requests.contains(&Request::SetTrafficDensity(0.25)));
    assert!(d.requests.contains(&Request::SetBoostFraction(1.0)));
    assert!(d
        .requests
        .iter()
        .any(|r| matches!(r, Request::PlacePlayer { .. })));
    let hud = d.m.hud();
    assert_eq!(hud.mode_hud.target_score, Some(1000));
    assert_eq!(hud.mode_hud.score, Some(0));
    assert_eq!(hud.time_left, Some(60.0));
}

#[test]
fn reaching_the_target_succeeds_when_time_runs_out() {
    let mut d = Driver::new(1000, 20.0);
    d.start();
    d.jump(1.2);
    d.drive(0.6);
    assert!(d.log.iter().any(|n| matches!(
        n,
        Notice::StuntScored {
            kind: StuntKind::Air,
            multiplier: 1,
            ..
        }
    )));
    let hud = d.m.hud().mode_hud;
    assert_eq!(hud.multiplier, Some(2));
    assert!(hud.combo_points.unwrap() >= 1100);
    assert!(hud.combo_seconds_left.is_some());
    // Combo banks after 5 s without stunts; the run ends at the deadline (+0.99 s).
    let t = d.run_until_results(60.0);
    assert!(d
        .log
        .iter()
        .any(|n| matches!(n, Notice::ComboEnded { banked: true, .. })));
    let total = 1.2 + 0.6 + t;
    assert!((20.9..=21.1).contains(&total), "finished at {total}");
    let r = d.m.last_results().unwrap().clone();
    assert_eq!(r.outcome, Outcome::Success { rank: 0 });
    assert!(r.score.unwrap() >= 2200);
    assert_eq!(
        d.log
            .iter()
            .filter(|n| matches!(n, Notice::Finished(_)))
            .count(),
        1
    );
}

#[test]
fn falling_short_of_the_target_fails() {
    let mut d = Driver::new(50000, 10.0);
    d.start();
    d.jump(1.2);
    d.run_until_results(60.0);
    let r = d.m.last_results().unwrap();
    assert_eq!(r.outcome, Outcome::Fail(FailReason::TargetNotReached));
    assert!(d
        .log
        .contains(&Notice::Failed(FailReason::TargetNotReached)));
}

#[test]
fn a_combo_running_at_the_deadline_finishes_before_the_event_ends() {
    let mut d = Driver::new(100, 3.0);
    d.start();
    d.drive(1.0);
    d.jump(1.2);
    // Deadline (3 s + 0.99) passes during the combo; the event waits for the combo to end
    // (0.5 s pending + 5 s) and then the 3 s mode-end delay.
    let t = 2.2 + d.run_until_results(60.0);
    assert!(t > 10.0 && t < 11.0, "ended at {t}");
    assert_eq!(
        d.m.last_results().unwrap().outcome,
        Outcome::Success { rank: 0 }
    );
}

#[test]
fn crash_ends_the_combo_and_loses_the_pending_stunt() {
    let mut d = Driver::new(100, 30.0);
    d.start();
    d.jump(1.5);
    let mut c = d.car();
    c.crashing = true;
    let crash = [TickEvent {
        tick: 0,
        event: Event::VehicleCrash {
            entity: PLAYER,
            cause: bp_runtime::CrashCause::World,
            direction: Vec3::Z,
        },
    }];
    d.step_with(c, Controls::default(), &crash);
    let hud = d.m.hud().mode_hud;
    assert_eq!(hud.combo_points, Some(0));
    assert_eq!(hud.multiplier, Some(1));
    assert_eq!(hud.score, Some(0));
    assert!(hud.combo_seconds_left.is_none());
}

#[test]
fn sitting_idle_finishes_the_event_early() {
    let mut d = Driver::new(100, 120.0);
    d.start();
    let mut t = 0.0;
    while d.m.phase() == Phase::InProgress && t < 10.0 {
        let mut c = d.car();
        c.velocity = Vec3::ZERO;
        d.step_with(c, Controls::default(), &[]);
        t += DT;
    }
    // No input > 4 s and stationary > 3 s.
    assert!((4.0..4.2).contains(&t), "idle finish at {t}");
    assert_eq!(
        d.m.last_results().unwrap().outcome,
        Outcome::Fail(FailReason::TargetNotReached)
    );
}
