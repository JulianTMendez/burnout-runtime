//! Road Rules timing and record rules on a synthetic straight road (track 5).
//! Road 0 runs along +Z from z=0 to z=200 (AI sections every 50 m), limit regions at both ends
//! facing into the road. Road 1 continues from z=200 to z=300.
use bp_events::catalog::*;
use bp_events::io::*;
use bp_events::road_rules::*;
use bp_runtime::PLAYER;
use glam::{Quat, Vec2, Vec3};

fn span(z0: f32, z1: f32, x: f32) -> RoadSpan {
    RoadSpan {
        start: Vec3::new(x, 0.0, z0),
        end: Vec3::new(x, 0.0, z1),
        ai_section: 0,
        corners: [Vec2::new(x - 10.0, z0), Vec2::new(x + 10.0, z0), Vec2::new(x + 10.0, z1), Vec2::new(x - 10.0, z1)],
        street: 0,
    }
}
fn limit(id: u64, end: u8, z: f32, dir: Vec3) -> RoadLimit {
    RoadLimit {
        id,
        end,
        region: BoxRegion { centre: Vec3::new(0.0, 0.0, z), half_extents: Vec3::new(12.0, 10.0, 0.6), rotation: Quat::IDENTITY },
        direction: dir,
    }
}
fn catalog() -> Catalog {
    let r0 = Road {
        index: 0,
        id: 1000,
        name: "TestSt_1".into(),
        time_target: 10.0,
        showtime_target: 500_000,
        spans: (0..4).map(|i| span(i as f32 * 50.0, (i + 1) as f32 * 50.0, 0.0)).collect(),
        limit_ids: [11, 12],
        limits: vec![limit(11, 0, 2.0, Vec3::Z), limit(12, 1, 198.0, -Vec3::Z)],
        reference_position: Vec3::ZERO,
    };
    let r1 = Road {
        index: 1,
        id: 1001,
        name: "OtherSt_2".into(),
        time_target: 5.0,
        showtime_target: 100,
        spans: vec![span(200.0, 300.0, 0.0)],
        limit_ids: [21, 22],
        limits: vec![],
        reference_position: Vec3::ZERO,
    };
    Catalog { roads: vec![r0, r1], ..Default::default() }
}

struct D {
    rr: RoadRules,
    cat: Catalog,
    pos: Vec3,
    tick: u64,
    log: Vec<Notice>,
}
impl D {
    fn new(z: f32) -> Self {
        let mut rr = RoadRules::default();
        rr.seen_rules_tip = true;
        rr.set_active_rule(ActiveRule::Time);
        Self { rr, cat: catalog(), pos: Vec3::new(0.0, 0.5, z), tick: 0, log: vec![] }
    }
    fn step(&mut self, v: Vec3, controls: Controls) {
        self.tick += 1;
        let dt = 1.0 / 60.0;
        self.pos += v * dt;
        let mut player = CarSnapshot::at(PLAYER, self.pos);
        player.velocity = v;
        let frame = Frame { tick: self.tick, dt, player, player_vehicle: 0, opponents: &[], events: &[], controls };
        let mut out = Output::default();
        self.rr.update(&self.cat, &frame, &mut out);
        self.log.extend(out.notices);
    }
    fn drive(&mut self, v: Vec3, seconds: f32) {
        let gas = Controls { accelerate: 1.0, ..Default::default() };
        for _ in 0..(seconds * 60.0).round() as u32 {
            self.step(v, gas);
        }
    }
    fn records(&self) -> Vec<&Notice> {
        self.log.iter().filter(|n| matches!(n, Notice::RoadTimeRecord { .. })).collect()
    }
}

#[test]
fn whole_road_is_timed_and_recorded() {
    let mut d = D::new(-10.0);
    // 220 m at 25 m/s: enter at z=1.4 (limit 11), finish at z=198.6 (limit 12) after ~7.9 s.
    d.drive(Vec3::new(0.0, 0.0, 25.0), 8.8);
    assert!(d.log.contains(&Notice::RoadEntered { road: 0 }));
    let recs = d.records();
    assert_eq!(recs.len(), 1, "{:?}", d.log);
    let Notice::RoadTimeRecord { road, seconds, previous } = recs[0] else { unreachable!() };
    assert_eq!(*road, 0);
    assert!((*seconds - 7.9).abs() < 0.1, "{seconds}");
    assert_eq!(*previous, None);
    assert_eq!(d.rr.hud.last_ruled, Some((0, false)), "beat the 10 s par for the first time");
    assert!(d.rr.is_ruled(&d.cat, 0, false));
    assert!(d.log.contains(&Notice::RoadEntered { road: 1 }));
}

#[test]
fn slower_run_keeps_record_faster_replaces_it() {
    let mut d = D::new(-10.0);
    d.drive(Vec3::new(0.0, 0.0, 25.0), 9.0);
    let first = d.rr.record(0).unwrap().best_time.unwrap();
    // Come back round (teleport) and drive it slower: no record.
    d.rr.interrupt();
    d.pos = Vec3::new(0.0, 0.5, -10.0);
    d.drive(Vec3::new(0.0, 0.0, 22.0), 10.5);
    assert_eq!(d.records().len(), 1);
    assert_eq!(d.rr.record(0).unwrap().best_time.unwrap(), first);
    // Faster: replaces it, reports the previous one, but is not a "new ruling".
    d.rr.interrupt();
    d.pos = Vec3::new(0.0, 0.5, -10.0);
    d.rr.hud.last_ruled = None;
    d.drive(Vec3::new(0.0, 0.0, 40.0), 6.0);
    let recs = d.records();
    assert_eq!(recs.len(), 2);
    assert!(matches!(recs[1], Notice::RoadTimeRecord { road: 0, previous: Some(p), .. } if *p == first));
    assert_eq!(d.rr.hud.last_ruled, None);
}

#[test]
fn turning_back_or_leaving_does_not_score() {
    // Enter, then reverse back out through the start limit: entering the same limit's road again
    // from the far side is not "the other end".
    let mut d = D::new(-10.0);
    d.drive(Vec3::new(0.0, 0.0, 25.0), 2.0);
    assert!(d.rr.time_rule_active());
    d.drive(Vec3::new(0.0, 0.0, -25.0), 2.0);
    assert!(!d.rr.time_rule_active());
    assert!(d.records().is_empty());
}

#[test]
fn stopping_input_abandons_the_attempt() {
    let mut d = D::new(-10.0);
    d.drive(Vec3::new(0.0, 0.0, 25.0), 1.0);
    assert!(d.rr.time_rule_active());
    // Coast with no input for longer than KF_ROAD_RULE_NO_INPUT_QUIT_TIME.
    for _ in 0..(NO_INPUT_QUIT_TIME * 60.0) as u32 + 2 {
        d.step(Vec3::new(0.0, 0.0, 5.0), Controls::default());
    }
    assert!(!d.rr.time_rule_active());
}

#[test]
fn timeout_at_twice_par() {
    let mut d = D::new(-10.0);
    d.drive(Vec3::new(0.0, 0.0, 25.0), 1.0);
    assert!(d.rr.time_rule_active());
    d.drive(Vec3::new(0.0, 0.0, 0.5), 2.0 * 10.0);
    assert!(!d.rr.time_rule_active(), "par 10 s x KF_TIME_RULE_TIMEOUT_PROPORTION");
    assert!(d.records().is_empty());
}

#[test]
fn no_time_rule_selected_no_attempt() {
    let mut d = D::new(-10.0);
    d.rr.set_active_rule(ActiveRule::None);
    d.drive(Vec3::new(0.0, 0.0, 25.0), 9.0);
    assert!(d.records().is_empty());
    assert!(d.log.contains(&Notice::RoadEntered { road: 0 }), "roads are still tracked");
}

#[test]
fn off_road_timeout_leaves_road() {
    let mut d = D::new(100.0);
    d.drive(Vec3::ZERO, 0.1);
    assert_eq!(d.rr.current_road, Some(0));
    d.pos = Vec3::new(500.0, 0.5, 500.0);
    d.drive(Vec3::ZERO, IN_ROAD_TIMEOUT - 1.0);
    assert_eq!(d.rr.current_road, Some(0));
    d.drive(Vec3::ZERO, 1.5);
    assert_eq!(d.rr.current_road, None);
}

#[test]
fn showtime_records_on_the_road_it_started() {
    let mut d = D::new(100.0);
    d.drive(Vec3::ZERO, 0.1);
    d.rr.interrupt(); // the manager starting Showtime
    let mut out = Output::default();
    d.rr.showtime_finished(None, 600_000, &mut out);
    assert_eq!(out.notices, vec![Notice::RoadShowtimeRecord { road: 0, score: 600_000, previous: None }]);
    assert_eq!(d.rr.hud.last_ruled, Some((0, true)));
    assert_eq!(d.rr.active_rule, ActiveRule::Showtime);
    let mut out = Output::default();
    d.rr.showtime_finished(Some(0), 500_000, &mut out);
    assert!(out.notices.is_empty(), "lower score is not a record");
    d.rr.showtime_finished(Some(0), 700_000, &mut out);
    assert_eq!(out.notices, vec![Notice::RoadShowtimeRecord { road: 0, score: 700_000, previous: Some(600_000) }]);
    // Out-of-range scores are dropped (KAI_MAX_SCORES).
    let mut out = Output::default();
    d.rr.showtime_finished(Some(0), 2_000_000_000, &mut out);
    assert!(out.notices.is_empty());
}

#[test]
fn first_tip_turns_time_rule_on_and_start_cycles() {
    let mut rr = RoadRules::default();
    let cat = catalog();
    let mut tick = 0;
    let mut step = |rr: &mut RoadRules, c: Controls| {
        tick += 1;
        let frame = Frame { tick, dt: 1.0 / 60.0, player: CarSnapshot::at(PLAYER, Vec3::new(900.0, 0.0, 900.0)), player_vehicle: 0, opponents: &[], events: &[], controls: c };
        rr.update(&cat, &frame, &mut Output::default());
    };
    for _ in 0..170 {
        step(&mut rr, Controls::default());
    }
    assert_eq!(rr.active_rule, ActiveRule::None);
    for _ in 0..20 {
        step(&mut rr, Controls::default());
    }
    assert_eq!(rr.active_rule, ActiveRule::Time, "after FIRST_RULE_DELAY in free drive");
    let press = Controls { start_event: true, ..Default::default() };
    step(&mut rr, press);
    step(&mut rr, press);
    assert_eq!(rr.active_rule, ActiveRule::Showtime, "edge-triggered");
    step(&mut rr, Controls::default());
    step(&mut rr, press);
    assert_eq!(rr.active_rule, ActiveRule::None);
}

#[test]
fn point_in_quad() {
    let c = [Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0), Vec2::new(1.0, 1.0), Vec2::new(0.0, 1.0)];
    assert!(inside_quad(&c, Vec2::new(0.5, 0.5)));
    assert!(!inside_quad(&c, Vec2::new(1.5, 0.5)));
    let mut r = c;
    r.reverse();
    assert!(inside_quad(&r, Vec2::new(0.5, 0.5)));
}
