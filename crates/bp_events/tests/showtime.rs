//! Showtime (CrashMode) through the real EventManager: start from free drive, score traffic via
//! the traffic-type request/answer hand-off, bounce cost, termination exactly once, clean exit.
use bp_events::io::*;
use bp_events::modes::showtime::*;
use bp_events::{Catalog, EventManager, ModeKind, Phase};
use bp_runtime::{EntityId, Event, TickEvent, PLAYER};
use glam::Vec3;
use std::sync::Arc;
use vehicle_sim::collision_result::{CollisionCategory, CollisionResult};

const DT: f32 = 1.0 / 60.0;
const TUSCC01: u64 = 0xBF2E4A6770360000; // car, 1000
const TUSB01: u64 = 0xBF2E42A8A7700000; // bus, 6000, +1 multiplier
const TUSB02: u64 = 0xBF2E42A99B940000; // bus, 6500, +1 multiplier

struct Sim {
    m: EventManager,
    tick: u64,
    car: CarSnapshot,
    /// Traffic types the "host" answers QueryTrafficType with: (index, class, CgsID).
    types: Vec<(u16, u8, u64)>,
    next_events: Vec<TickEvent>,
    notices: Vec<Notice>,
    requests: Vec<Request>,
}
impl Sim {
    fn new() -> Self {
        let mut car = CarSnapshot::at(PLAYER, Vec3::ZERO);
        car.crashing = true; // the host applies EnterShowtime before the next frame
        Self { m: EventManager::new(Arc::new(Catalog::default())), tick: 0, car, types: vec![], next_events: vec![], notices: vec![], requests: vec![] }
    }
    fn step_with(&mut self, controls: Controls, mut events: Vec<Event>) -> Output {
        self.tick += 1;
        let mut evs: Vec<TickEvent> = std::mem::take(&mut self.next_events);
        evs.extend(events.drain(..).map(|event| TickEvent { tick: self.tick, event }));
        let frame = Frame { tick: self.tick, dt: DT, player: self.car, player_vehicle: 0, opponents: &[], events: &evs, controls };
        let out = self.m.update(&frame);
        self.absorb(&out);
        out
    }
    fn absorb(&mut self, out: &Output) {
        for r in &out.requests {
            if let Request::QueryTrafficType { traffic_index } = r {
                if let Some(&(_, class, type_id)) = self.types.iter().find(|t| t.0 == *traffic_index) {
                    self.next_events.push(TickEvent { tick: self.tick + 1, event: Event::TrafficTypeResponse { traffic_index: *traffic_index, class, type_id } });
                }
            }
        }
        self.notices.extend(out.notices.iter().cloned());
        self.requests.extend(out.requests.iter().cloned());
    }
    fn step(&mut self) -> Output {
        self.step_with(Controls::default(), vec![])
    }
    fn start(&mut self) {
        let mut out = Output::default();
        let frame = Frame { tick: 0, dt: DT, player: self.car, player_vehicle: 0, opponents: &[], events: &[], controls: Controls::default() };
        self.m.start_freeform(ModeKind::Showtime, &frame, &mut out).unwrap();
        self.absorb(&out);
        // CrashMode's 0.0002 s intro (IntroState posts NEXT on the first mode update), no countdown.
        assert_eq!(self.m.phase(), Phase::Intro);
        self.step();
        assert_eq!(self.m.phase(), Phase::InProgress, "one intro tick, no countdown");
    }
    fn count(&self, f: impl Fn(&Notice) -> bool) -> usize {
        self.notices.iter().filter(|n| f(n)).count()
    }
    fn meter(&self) -> f32 {
        self.m.hud().mode_hud.meter.unwrap() * MAX_BOOST
    }
}

fn hit(a: EntityId, b: EntityId) -> Event {
    Event::VehicleCollision(CollisionResult::new(a.word(), Some(b.word()), 0, Vec3::ZERO, Vec3::Y, [Vec3::ZERO; 2], 1000.0, CollisionCategory::Vehicle))
}
fn traffic(i: u16) -> EntityId {
    EntityId::new(2, i, 0)
}

#[test]
fn starts_without_countdown_and_requests_the_showtime_body() {
    let mut s = Sim::new();
    s.car.crashing = false; // driving when the bumpers go down
    s.start();
    assert!(s.requests.contains(&Request::EnterShowtime));
    assert!(s.requests.iter().any(|r| matches!(r, Request::SetPlayerVelocity { linear, .. } if (linear.length() - LAUNCH_PUSH_SPEED).abs() < 1e-3)), "launch push");
    assert!(s.requests.iter().any(|r| matches!(r, Request::ShowtimeTraffic { active: true, big_vehicle_percent: 100, .. })));
    assert_eq!(s.count(|n| matches!(n, Notice::ShowtimeStarted)), 1);
    assert_eq!(s.count(|n| matches!(n, Notice::Countdown(_))), 0);
}

#[test]
fn traffic_hits_score_and_bus_raises_the_multiplier() {
    let mut s = Sim::new();
    s.types = vec![(5, 0, TUSCC01), (6, 2, TUSB01), (7, 0, 0x1234)];
    s.start();
    s.step_with(Controls::default(), vec![hit(PLAYER, traffic(5)), hit(traffic(6), PLAYER)]);
    s.step_with(Controls::default(), vec![hit(PLAYER, traffic(5))]); // repeat contact: ignored
    for _ in 0..10 {
        s.step();
    }
    let hud = s.m.hud().mode_hud;
    assert_eq!(hud.multiplier, Some(2), "bus TUSB01 earns +1");
    assert_eq!(hud.score, Some((1000 + 6000) * 2));
    assert_eq!(hud.takedowns, Some((2, 0)));
    // Chain: traffic 6 (active crash) hits traffic 7 -> chain 2 -> 2000 bonus + class fallback 750.
    s.step_with(Controls::default(), vec![hit(traffic(6), traffic(7))]);
    for _ in 0..5 {
        s.step();
    }
    assert_eq!(s.m.hud().mode_hud.score, Some((1000 + 6000 + 750 + 2000) * 2));
    assert!(s.count(|n| matches!(n, Notice::ShowtimeScore { multiplier: 2, .. })) >= 1);
}

#[test]
fn unanswered_traffic_query_scores_nothing() {
    let mut s = Sim::new();
    s.start();
    s.step_with(Controls::default(), vec![hit(PLAYER, traffic(9))]);
    for _ in 0..10 {
        s.step();
    }
    assert_eq!(s.requests.iter().filter(|r| matches!(r, Request::QueryTrafficType { traffic_index: 9 })).count(), 1);
    assert_eq!(s.m.hud().mode_hud.score, Some(0));
}

#[test]
fn bounce_costs_ten_percent_and_requests_the_boosted_air_ram() {
    let mut s = Sim::new();
    s.start();
    // Airborne past the 10 s grace period: the initial air-time award fills the meter.
    s.car.wheels_on_ground = 0;
    s.car.velocity = Vec3::new(0.0, 5.0, 10.0);
    for _ in 0..(11.0 / DT) as u32 {
        s.step();
    }
    assert_eq!(s.meter(), MAX_BOOST);
    // Land and press bounce (boost button).
    s.car.wheels_on_ground = 4;
    s.car.velocity = Vec3::new(0.0, 0.0, 5.0);
    s.requests.clear();
    let press = Controls { boost: true, ..Default::default() };
    s.step_with(press, vec![]);
    assert!((s.meter() - (MAX_BOOST - COST_FOR_BOUNCE_BOOST_EASY)).abs() < 1e-3, "meter {}", s.meter());
    assert!(s.requests.iter().any(|r| matches!(r, Request::PlayerAirRam { flags: AIRRAM_WORLD, factor, decay, .. } if *factor == BOUNCE_AIRRAM_FACTOR && *decay == BOUNCE_AIRRAM_DECAY)));
    assert!(s.requests.iter().any(|r| matches!(r, Request::SetPlayerVelocity { linear, .. } if linear.y >= 4.0 - 1e-4)), "vertical floor 3+1");
    assert!(s.requests.iter().any(|r| matches!(r, Request::ApplyPlayerAngularImpulse { impulse } if (impulse.length() - BOUNCE_SPIN_SCALE).abs() < 1.0)));
    // Holding the button inside the re-arm window does not charge again.
    let before = s.meter();
    for _ in 0..10 {
        s.step_with(press, vec![]);
    }
    assert!((s.meter() - before).abs() < 1e-3);
}

#[test]
fn aftertouch_emits_camera_relative_force() {
    let mut s = Sim::new();
    s.start();
    s.car.wheels_on_ground = 0;
    s.car.velocity = Vec3::new(0.0, 5.0, 10.0);
    s.requests.clear();
    s.step_with(Controls { steer: 1.0, ..Default::default() }, vec![]);
    // basis Z = +Z, X = up x Z = +X; force = X * 0.25 * -12000 * enable(1 * 0.1 on first tick).
    let f = s.requests.iter().find_map(|r| if let Request::ApplyPlayerForce { force } = r { Some(*force) } else { None }).unwrap();
    assert!(f.x < 0.0 && f.z.abs() < 1e-3, "{f:?}");
}

#[test]
fn ends_once_when_idle_and_returns_to_free_drive() {
    let mut s = Sim::new();
    s.start();
    // Resting on the ground: grace to 10 s, then 20 %/s drains 51 in ~2.6 s, then idle ladder.
    let mut ticks = 0;
    while s.m.phase() == Phase::InProgress {
        s.step();
        ticks += 1;
        assert!(ticks < 60 * 30, "showtime never ended");
    }
    let secs = ticks as f32 * DT;
    assert!(secs > 12.0 && secs < 15.0, "ended after {secs}");
    for _ in 0..60 {
        s.step();
    }
    assert_eq!(s.count(|n| matches!(n, Notice::ShowtimeEnded { .. })), 1);
    assert_eq!(s.count(|n| matches!(n, Notice::Finished(_))), 1);
    let r = s.m.last_results().unwrap();
    assert_eq!(r.mode, ModeKind::Showtime);
    assert_eq!(r.score, Some(0));
    s.step_with(Controls { accept: true, ..Default::default() }, vec![]);
    assert_eq!(s.m.phase(), Phase::FreeDrive);
    assert_eq!(s.m.active_mode(), None);
    assert_eq!(s.m.scoring().racers.len(), 0);
    assert_eq!(s.requests.iter().filter(|r| **r == Request::ExitShowtime).count(), 1);
    assert!(s.requests.iter().any(|r| matches!(r, Request::ShowtimeTraffic { active: false, .. })));
    assert_eq!(s.count(|n| matches!(n, Notice::ShowtimeEnded { .. })), 1, "cleanup does not repeat it");
    assert_eq!(s.count(|n| matches!(n, Notice::ReturnedToFreeDrive)), 1);
}

#[test]
fn car_leaving_the_crash_ends_immediately_and_abort_cleans_up() {
    let mut s = Sim::new();
    s.start();
    s.car.crashing = false;
    s.step();
    assert_ne!(s.m.phase(), Phase::InProgress);
    assert_eq!(s.count(|n| matches!(n, Notice::ShowtimeEnded { .. })), 1);

    let mut s = Sim::new();
    s.start();
    s.step();
    s.step_with(Controls { cancel: true, ..Default::default() }, vec![]);
    assert_eq!(s.m.phase(), Phase::FreeDrive);
    assert_eq!(s.count(|n| matches!(n, Notice::ShowtimeEnded { .. })), 1);
    assert_eq!(s.requests.iter().filter(|r| **r == Request::ExitShowtime).count(), 1);
}

#[test]
fn free_drive_gate_needs_progression_then_fires_on_the_button() {
    // A fresh profile (0 medals, no ruled road) refuses the console's gate (AreRoadRulesAvailable
    // @0x82311520), however long both bumpers are held.
    let mut s = Sim::new();
    s.car.crashing = false;
    let held = Controls { showtime: true, ..Default::default() };
    for _ in 0..120 {
        s.step_with(held, vec![]);
    }
    assert_eq!(s.m.phase(), Phase::FreeDrive, "fresh profile: no showtime");
    // Four medals open the gate. The launch lockout (mfTimeSinceLastCrashMode = 2.0) was never
    // decremented while closed, so the held button starts the mode only after it runs out.
    s.m.progression.medals = 4;
    for _ in 0..119 {
        s.step_with(held, vec![]);
    }
    assert_eq!(s.m.phase(), Phase::FreeDrive, "2 s launch lockout still running");
    for _ in 0..3 {
        s.step_with(held, vec![]);
    }
    assert_eq!(s.m.phase(), Phase::Intro, "gate open: showtime starts");
}

/// `CgsIDCompress` (GameShared/GameClasses/Core/CgsID.cpp:18-110): base-40, most significant character first,
/// left-justified in the 12-digit word (KI_CGSID_STRING_LEN 13, CgsID.h:20).
fn cgs_id_compress(name: &str) -> u64 {
    let mut id = 0u64;
    let mut n = 0;
    for &c in name.as_bytes().iter().take(12) {
        id *= 40;
        id += match c {
            b'_' => 39,
            b'/' => 2,
            b'-' => 1,
            b'0'..=b'9' => (c - b'0') as u64 + 3,
            b'A'..=b'Z' => (c - b'A') as u64 + 13,
            b'a'..=b'z' => (c - b'a') as u64 + 13,
            _ => 0,
        };
        n += 1;
    }
    for _ in n..12 {
        id *= 40;
    }
    id
}

/// `CgsIDUnCompress` (CgsID.cpp:114-150): the 12 base-40 digits, least significant first, space-padded.
fn cgs_id_uncompress(mut id: u64) -> String {
    let mut out = [b' '; 12];
    for slot in out.iter_mut().rev() {
        let d = id % 40;
        id /= 40;
        *slot = match d {
            39 => b'_',
            2 => b'/',
            1 => b'-',
            0 => b' ',
            3..=12 => b'0' + (d as u8 - 3),
            _ => b'A' + (d as u8 - 13),
        };
    }
    String::from_utf8(out.to_vec()).unwrap().trim_end().to_string()
}

#[test]
fn the_score_table_keys_are_the_cgs_ids_of_the_retail_traffic_assets() {
    // K_VEHICLE_SCORE_LOOKUP_TABLE (GameSource/GameState/ModeManager/Scoring/BrnCrashModeScoring.cpp:727-756):
    // (asset name, category, base score, multiplier), in table order.
    use ScoreCategory::*;
    let rows: [(&str, ScoreCategory, i32, i32); 24] = [
        ("TASS01", Car, 1150, 0),
        ("TUSCC01", Car, 1000, 0),
        ("TUSSL01", Car, 1200, 0),
        ("TEUMPV01", Car, 1300, 0),
        ("TUSPK01", Car, 1400, 0),
        ("TUSSW01", Car, 1250, 0),
        ("TUSSUV02", Car, 1450, 0),
        ("TUSSUV01", Car, 1500, 0),
        ("TUSV02", Van, 1800, 0),
        ("TUSV02B", Van, 2200, 0),
        ("TUSV01B", Van, 2600, 0),
        ("TUSGSV", Van, 2650, 0),
        ("TUSSV", Van, 2700, 0),
        ("TUSV01", Van, 2450, 0),
        ("TUSSV01", Van, 3350, 0),
        ("TUSRV02", Van, 1850, 0),
        ("TUSSMT03", Truck, 3400, 0),
        ("TUSSMT04", Truck, 3150, 0),
        ("TUSSMT01", Truck, 3000, 0),
        ("TUSSMT02", Truck, 3200, 0),
        ("TUSDTT01", Taxi, 1250, 0),
        ("TUSLM01", Limo, 5000, 0),
        ("TUSB01", TargetVehicle, 6000, 1),
        ("TUSB02", TargetVehicle, 6500, 1),
    ];
    assert_eq!(VEHICLE_SCORES.len(), rows.len());
    for (name, cat, score, mult) in rows {
        let key = cgs_id_compress(name);
        assert_eq!(cgs_id_uncompress(key), name, "the key decodes back to its name");
        assert!(VEHICLE_SCORES.iter().any(|r| r.0 == key && r.1 == cat && r.2 == score && r.3 == mult), "row {name}");
        assert_eq!(vehicle_score(VehicleClass::Car, key), (score, mult, cat), "{name} looked up by its asset id");
    }
}

#[test]
fn the_bus_ids_are_the_asset_names_tusb01_and_tusb02() {
    // The retail B5TRAFFIC.BNDL asset table holds these exact 64-bit values (sorted block near file offset
    // 2752656: TUSB01 at 2752672, TUSB02 at 2752680).
    assert_eq!(cgs_id_compress("TUSB01"), TUSB01);
    assert_eq!(cgs_id_compress("TUSB02"), TUSB02);
    assert_eq!(cgs_id_uncompress(TUSB01), "TUSB01");
    assert_eq!(cgs_id_uncompress(TUSB02), "TUSB02");
    assert_eq!(vehicle_score(VehicleClass::Bus, TUSB01), (6000, 1, ScoreCategory::TargetVehicle));
    assert_eq!(vehicle_score(VehicleClass::Bus, TUSB02), (6500, 1, ScoreCategory::TargetVehicle));
}

#[test]
fn a_bus_with_an_unknown_asset_id_falls_back_to_the_class_score() {
    // "T_US_Bus_01" is not a retail asset name (the traffic asset names are the TUSxxnn form above), so it
    // takes GetVehicleScoreData's per-class fallback: bus 5000, no multiplier (BrnCrashModeScoring.cpp:775-786).
    let unknown = cgs_id_compress("T_US_Bus_01");
    assert!(VEHICLE_SCORES.iter().all(|r| r.0 != unknown));
    assert_eq!(vehicle_score(VehicleClass::Bus, unknown), (5000, 0, ScoreCategory::Bus));
}
