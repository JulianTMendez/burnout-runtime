//! Whole-loop tests on a synthetic catalog: free drive -> trigger -> intro -> countdown -> race ->
//! finish -> outro -> results -> free drive; restarts, aborts, idle exit, the time-up outro and
//! the progression / rank helpers (track 1).
use bp_events::catalog::*;
use bp_events::io::*;
use bp_events::manager::{results_duration, TIME_UP_OUTRO_SECONDS};
use bp_events::mode::{self, GameMode, ModeContext, ModeKind, ModeSetup, Outcome};
use bp_events::results::{self, FinishType, Results};
use bp_events::scoring::ScoringSystem;
use bp_events::{EventManager, Phase};
use bp_runtime::PLAYER;
use glam::{Quat, Vec3};
use std::sync::Arc;

const DT: f32 = 1.0 / 60.0;

fn gate(id: u64, x: f32, z: f32) -> Landmark {
    Landmark {
        id,
        design_index: 0,
        online: false,
        regions: vec![BoxRegion { centre: Vec3::new(x, 0.0, z), half_extents: Vec3::new(20.0, 10.0, 1.0), rotation: Quat::IDENTITY }],
        grid: vec![],
        flags: 0,
    }
}

fn race_event(junction_id: u32, checkpoints: &[u32]) -> EventDef {
    EventDef {
        junction_id,
        id: junction_id * 10,
        flags: 0,
        mode: EventMode::Race,
        online_mode: 0,
        traffic_density: 0.5,
        boost_earning: 1.0,
        special_car: 0,
        checkpoints: checkpoints.iter().map(|&l| Checkpoint { landmark_id: l, block_sections: vec![] }).collect(),
        time_limit_fast: 0.0,
        time_limit_slow: 0.0,
        rank_scores: [0; 6],
        rank_times: [0.0; 6],
        extension_time: 0.0,
        grid: vec![],
        start_rival_count: 0,
        add_rival_count: 0,
        astar_type: 0,
        shot_group: 0,
    }
}

fn start(junction_id: u32, x: f32) -> EventStart {
    EventStart {
        light_trigger_id: 0x3900_0000 | junction_id,
        junction_box_id: junction_id,
        event_junction_id: junction_id,
        position: Vec3::new(x, 0.0, 0.0),
        trigger: BoxRegion { centre: Vec3::new(x, 0.0, 0.0), half_extents: Vec3::splat(5.0), rotation: Quat::IDENTITY },
        grid: vec![(Vec3::new(x, 0.0, 1.0), Vec3::Z)],
        online_grid: vec![],
        destinations: vec![],
        lanes: 2,
        county: None,
    }
}

/// Two race events: junction 7 at x = 0 (checkpoint z=50, finish z=100) and junction 8 at
/// x = 500 (finish z=60 only).
pub fn catalog() -> Catalog {
    Catalog {
        events: vec![race_event(7, &[100, 200]), race_event(8, &[300])],
        starts: vec![start(7, 0.0), start(8, 500.0)],
        landmarks: vec![gate(100, 0.0, 50.0), gate(200, 0.0, 100.0), gate(300, 500.0, 60.0)],
        ..Default::default()
    }
}

pub struct Driver {
    pub manager: EventManager,
    pub tick: u64,
    pub pos: Vec3,
    pub log: Vec<Notice>,
    pub requests: Vec<Request>,
}
impl Driver {
    pub fn new() -> Self {
        Self { manager: EventManager::new(Arc::new(catalog())), tick: 0, pos: Vec3::ZERO, log: vec![], requests: vec![] }
    }
    fn frame(&mut self, controls: Controls, velocity: Vec3) -> CarSnapshot {
        self.tick += 1;
        self.pos += velocity * DT;
        let mut player = CarSnapshot::at(PLAYER, self.pos);
        player.velocity = velocity;
        let _ = controls;
        player
    }
    fn absorb(&mut self, out: Output) -> Output {
        for r in &out.requests {
            if let Request::PlacePlayer { position, .. } = r {
                self.pos = *position;
            }
        }
        self.log.extend(out.notices.iter().cloned());
        self.requests.extend(out.requests.iter().cloned());
        out
    }
    pub fn step(&mut self, controls: Controls, velocity: Vec3) -> Output {
        let player = self.frame(controls, velocity);
        let frame = Frame { tick: self.tick, dt: DT, player, player_vehicle: 0, opponents: &[], events: &[], controls };
        let out = self.manager.update(&frame);
        self.absorb(out)
    }
    pub fn run_until(&mut self, phase: Phase, velocity: Vec3, max: u32) {
        for _ in 0..max {
            if self.manager.phase() == phase {
                return;
            }
            self.step(Controls::default(), velocity);
        }
        panic!("never reached {phase:?}, stuck in {:?}", self.manager.phase());
    }
    pub fn count(&self, f: impl Fn(&Notice) -> bool) -> usize {
        self.log.iter().filter(|n| f(n)).count()
    }
    /// Stand in junction `x`'s start box and make the start gesture.
    pub fn start_at(&mut self, x: f32) {
        self.pos = Vec3::new(x, 0.0, 0.0);
        self.step(Controls::default(), Vec3::ZERO);
        self.step(Controls { start_event: true, ..Default::default() }, Vec3::ZERO);
        assert_ne!(self.manager.phase(), Phase::FreeDrive, "event did not start");
    }
    pub fn assert_clean_free_drive(&self) {
        assert_eq!(self.manager.phase(), Phase::FreeDrive);
        assert_eq!(self.manager.active_mode(), None);
        assert_eq!(*self.manager.scoring(), ScoringSystem::default(), "no scoring leaks into free drive");
        let hud = self.manager.hud();
        assert_eq!(hud.mode, None);
        assert_eq!(hud.countdown, None);
        assert_eq!(hud.time_left, None);
        assert!(!hud.time_up);
    }
}

const GO: Vec3 = Vec3::new(0.0, 0.0, 30.0);
/// Intro (6 s) + race countdown (2.5 s) at 60 Hz, with slack.
const TO_GO: u32 = 600;

#[test]
fn full_race_loop_results_and_progression() {
    let mut d = Driver::new();
    d.step(Controls::default(), Vec3::ZERO);
    assert_eq!(d.count(|n| matches!(n, Notice::EventAvailable { junction_id: 7, .. })), 1);
    d.step(Controls { start_event: true, ..Default::default() }, Vec3::ZERO);
    // RaceMode::has_timed_intro is false (the GUI owns the offline intro): straight to countdown.
    assert_eq!(d.manager.phase(), Phase::Countdown);
    let intro_ticks = d.tick;
    d.run_until(Phase::InProgress, Vec3::ZERO, 200);
    assert!(((d.tick - intro_ticks) as f32 * DT - 2.5).abs() < 0.05, "race countdown 2.5 s");
    assert_eq!(d.count(|n| matches!(n, Notice::Countdown(_))), 3, "3, 2, 1");
    assert_eq!(d.count(|n| matches!(n, Notice::Go)), 1);
    d.run_until(Phase::Results, GO, 1200);
    assert_eq!(d.count(|n| matches!(n, Notice::Finished(_))), 1, "finish exactly once");
    assert_eq!(d.count(|n| matches!(n, Notice::Failed(_))), 0);
    assert_eq!(d.count(|n| matches!(n, Notice::CheckpointPassed { .. })), 1);
    let r = d.manager.last_results().unwrap().clone();
    assert!(r.won());
    assert_eq!(r.position, Some((1, 1)));
    assert_eq!(r.finish_type, FinishType::Position(1));
    assert_eq!(r.finish_position, 1);
    assert!(r.counts_towards_progression && r.first_win && !r.timed_out);
    assert_eq!(d.manager.progression.medals, 1);
    assert_eq!(d.manager.progression.rank_wins_for(ModeKind::Race), 1);
    assert_eq!(d.manager.progression.completed, vec![7]);
    // Results accept themselves after the GUI page run: 4.5 + 4.0 (win) + 2.0 + 0.5.
    assert!((results_duration(&r) - 11.0).abs() < 1e-4);
    let before = d.tick;
    d.run_until(Phase::FreeDrive, Vec3::ZERO, 800);
    assert!(((d.tick - before) as f32 * DT - 11.0).abs() < 0.05);
    d.assert_clean_free_drive();
    assert_eq!(d.count(|n| matches!(n, Notice::Finished(_))), 1, "still exactly once");
    assert_eq!(d.count(|n| matches!(n, Notice::ReturnedToFreeDrive)), 1);

    // Same event again: a re-win counts as a win but not as a new medal / rank win.
    d.start_at(0.0);
    d.run_until(Phase::InProgress, Vec3::ZERO, TO_GO);
    d.run_until(Phase::Results, GO, 1200);
    let r = d.manager.last_results().unwrap().clone();
    assert!(r.won() && !r.first_win);
    assert_eq!(d.manager.progression.wins, 2);
    assert_eq!(d.manager.progression.medals, 1);
    assert_eq!(d.manager.progression.rank_wins_for(ModeKind::Race), 1);
    d.step(Controls { accept: true, ..Default::default() }, Vec3::ZERO);
    d.assert_clean_free_drive();
}

#[test]
fn quit_releases_the_host() {
    let mut d = Driver::new();
    d.start_at(0.0);
    assert!(d.requests.contains(&Request::SetRuntimeMode(bp_runtime::GameMode::Race)));
    assert!(d.requests.contains(&Request::SetTrafficDensity(0.5)));
    d.run_until(Phase::InProgress, Vec3::ZERO, TO_GO);
    d.run_until(Phase::Results, GO, 1200);
    d.requests.clear();
    d.step(Controls { accept: true, ..Default::default() }, Vec3::ZERO);
    for r in [
        Request::FreezeControls(false),
        Request::RemoveOpponents,
        Request::SetRuntimeMode(bp_runtime::GameMode::None),
        Request::SetTrafficDensity(1.0),
    ] {
        assert!(d.requests.contains(&r), "quit must request {r:?}");
    }
    d.assert_clean_free_drive();
}

#[test]
fn restart_in_progress_and_from_results() {
    let mut d = Driver::new();
    d.start_at(0.0);
    d.run_until(Phase::InProgress, Vec3::ZERO, TO_GO);
    for _ in 0..30 {
        d.step(Controls::default(), GO);
    }
    d.step(Controls { restart: true, ..Default::default() }, Vec3::ZERO);
    assert_eq!(d.manager.phase(), Phase::Countdown, "restart goes back to the grid (untimed intro skipped)");
    assert_eq!(d.count(|n| matches!(n, Notice::Finished(_))), 0, "a restart posts no results");
    assert_eq!(d.manager.scoring().elapsed, 0.0);
    assert_eq!(d.manager.scoring().player().unwrap().next_checkpoint, 0);
    assert_eq!(d.pos, Vec3::new(0.0, 0.0, 1.0), "back on the grid");
    assert_eq!(d.manager.progression.attempts, 0);

    d.run_until(Phase::InProgress, Vec3::ZERO, TO_GO);
    d.run_until(Phase::Results, GO, 1200);
    assert_eq!(d.count(|n| matches!(n, Notice::Finished(_))), 1);
    assert_eq!(d.manager.progression.attempts, 1);

    // Retry from the results screen: results are already recorded once.
    d.step(Controls { restart: true, ..Default::default() }, Vec3::ZERO);
    assert_eq!(d.manager.phase(), Phase::Countdown);
    assert!(d.manager.last_results().is_none());
    assert_eq!(d.manager.progression.attempts, 1);
    d.run_until(Phase::InProgress, Vec3::ZERO, TO_GO);
    d.run_until(Phase::Results, GO, 1200);
    assert_eq!(d.count(|n| matches!(n, Notice::Finished(_))), 2);
    assert_eq!(d.manager.progression.attempts, 2);
    assert_eq!(d.manager.progression.wins, 2);
    assert_eq!(d.manager.progression.medals, 1);
    assert_eq!(d.count(|n| matches!(n, Notice::ReturnedToFreeDrive)), 0, "restarts never visit free drive");
}

#[test]
fn abort_mid_event_leaves_nothing_behind() {
    let mut d = Driver::new();
    // Abort in the countdown.
    d.start_at(0.0);
    assert_eq!(d.manager.phase(), Phase::Countdown);
    d.step(Controls { cancel: true, ..Default::default() }, Vec3::ZERO);
    d.assert_clean_free_drive();
    // Abort in progress.
    d.start_at(0.0);
    d.run_until(Phase::InProgress, Vec3::ZERO, TO_GO);
    for _ in 0..120 {
        d.step(Controls::default(), GO);
    }
    assert_eq!(d.count(|n| matches!(n, Notice::CheckpointPassed { .. })), 1);
    d.step(Controls { cancel: true, ..Default::default() }, Vec3::ZERO);
    d.assert_clean_free_drive();
    assert_eq!(d.count(|n| matches!(n, Notice::Failed(FailReason::Abandoned))), 2);
    assert_eq!(d.count(|n| matches!(n, Notice::Finished(_))), 0, "a cancel posts no results");
    assert!(d.manager.last_results().is_none());
    assert_eq!(d.manager.progression, Default::default(), "a cancel records no progression");
    // Driving on in free drive does not touch the old event.
    for _ in 0..300 {
        d.step(Controls::default(), GO);
    }
    d.assert_clean_free_drive();
    assert_eq!(d.count(|n| matches!(n, Notice::CheckpointPassed { .. })), 1);
}

#[test]
fn a_different_event_after_the_first() {
    let mut d = Driver::new();
    d.start_at(0.0);
    d.run_until(Phase::InProgress, Vec3::ZERO, TO_GO);
    d.run_until(Phase::Results, GO, 1200);
    d.step(Controls { accept: true, ..Default::default() }, Vec3::ZERO);
    d.assert_clean_free_drive();

    d.start_at(500.0);
    assert_eq!(d.pos, Vec3::new(500.0, 0.0, 1.0));
    d.run_until(Phase::InProgress, Vec3::ZERO, TO_GO);
    assert_eq!(d.manager.scoring().racers.len(), 1);
    assert_eq!(d.manager.scoring().player().unwrap().next_checkpoint, 0);
    d.run_until(Phase::Results, GO, 1200);
    let r = d.manager.last_results().unwrap();
    assert_eq!(r.junction_id, Some(8));
    assert!(r.first_win);
    assert_eq!(d.count(|n| matches!(n, Notice::Finished(_))), 2);
    assert_eq!(d.manager.progression.completed, vec![7, 8]);
    assert_eq!(d.manager.progression.medals, 2);
    d.step(Controls { accept: true, ..Default::default() }, Vec3::ZERO);
    d.assert_clean_free_drive();
}

#[test]
fn stopping_in_a_race_exits_without_results() {
    let mut d = Driver::new();
    d.start_at(0.0);
    d.run_until(Phase::InProgress, Vec3::ZERO, TO_GO);
    let go = d.tick;
    d.run_until(Phase::FreeDrive, Vec3::ZERO, 400);
    let secs = (d.tick - go) as f32 * DT;
    // GameMode::ShouldExit: no input > 4 s and stationary > 3 s.
    assert!((4.0..4.1).contains(&secs), "idle exit after {secs} s");
    assert_eq!(d.count(|n| matches!(n, Notice::Finished(_))), 0);
    assert_eq!(d.count(|n| matches!(n, Notice::Failed(FailReason::Abandoned))), 1);
    assert_eq!(d.manager.progression.unsuccessful_attempts, 1);
    assert_eq!(d.manager.progression.attempts, 0);
    d.assert_clean_free_drive();
}

/// A minimal timed mode (Burning-Route-like clock) that never finishes on its own.
struct TimedMode;
impl GameMode for TimedMode {
    fn kind(&self) -> ModeKind {
        ModeKind::BurningRoute
    }
    fn start(&mut self, ctx: &ModeContext, scoring: &mut ScoringSystem, _out: &mut Output) {
        scoring.add_racer(ctx.setup.player.entity, true, ctx.setup.player.position);
    }
    fn on_go(&mut self, _ctx: &ModeContext, scoring: &mut ScoringSystem, _out: &mut Output) {
        scoring.set_time_limit(5.0);
    }
    fn update(&mut self, _ctx: &ModeContext, _frame: &Frame, _scoring: &mut ScoringSystem, _out: &mut Output) {}
    fn should_finish(&mut self, _ctx: &ModeContext, _scoring: &ScoringSystem) -> Option<Outcome> {
        None
    }
    fn time_up_outro_seconds(&self) -> Option<f32> {
        Some(TIME_UP_OUTRO_SECONDS)
    }
    fn results(&self, _ctx: &ModeContext, scoring: &ScoringSystem, outcome: Outcome) -> Results {
        let mut r = Results::new(ModeKind::BurningRoute, outcome);
        r.time = Some(scoring.elapsed);
        r
    }
}

#[test]
fn time_up_fails_once_after_the_outro() {
    let mut d = Driver::new();
    let setup = ModeSetup { event: None, start: None, destination: None, player: CarSnapshot::at(PLAYER, Vec3::ZERO), player_vehicle: 0 };
    let mut out = Output::default();
    d.manager.start_custom(Arc::new(|| Box::new(TimedMode) as Box<dyn GameMode>), setup, &mut out).unwrap();
    d.absorb(out);
    d.run_until(Phase::InProgress, Vec3::ZERO, 800);
    // Burning route countdown is 5.0 s.
    assert_eq!(d.count(|n| matches!(n, Notice::Countdown(_))), 5);
    assert_eq!(d.manager.hud().time_left, Some(5.0));
    // Keep moving so the idle exit does not fire first.
    let slow = Vec3::new(0.0, 0.0, 10.0);
    let mut saw_time_up_at = None;
    let mut ticks = 0;
    while d.manager.phase() == Phase::InProgress {
        d.step(Controls::default(), slow);
        ticks += 1;
        if saw_time_up_at.is_none() && d.manager.hud().time_up {
            saw_time_up_at = Some(ticks as f32 * DT);
        }
        assert!(ticks < 1000);
    }
    let up = saw_time_up_at.expect("time-up outro");
    assert!((up - 5.99).abs() < 0.05, "clock expires 0.99 s after zero, got {up}");
    let done = ticks as f32 * DT;
    assert!((done - 8.99).abs() < 0.05, "3 s time-up outro, finished at {done}");
    assert_eq!(d.count(|n| matches!(n, Notice::Failed(FailReason::TimeUp))), 1);
    assert_eq!(d.count(|n| matches!(n, Notice::Finished(_))), 1);
    let r = d.manager.last_results().unwrap().clone();
    assert!(r.timed_out && !r.won());
    assert_eq!(r.finish_type, FinishType::TimedOut);
    assert!(!r.counts_towards_progression);
    // The clock stopped at the finish (StopModeTimer).
    let t = d.manager.scoring().elapsed;
    d.run_until(Phase::Results, Vec3::ZERO, 10);
    assert_eq!(d.manager.scoring().elapsed, t);
    // Loss: 4.5 + 2.0 + 1.5.
    assert!((results_duration(&r) - 8.0).abs() < 1e-4);
    d.run_until(Phase::FreeDrive, Vec3::ZERO, 600);
    assert_eq!(d.count(|n| matches!(n, Notice::Finished(_))), 1, "still exactly once");
    assert_eq!(d.manager.progression.unsuccessful_attempts, 1);
    d.assert_clean_free_drive();

    // Restarting a custom mode rebuilds it from its factory.
    let setup = ModeSetup { event: None, start: None, destination: None, player: CarSnapshot::at(PLAYER, Vec3::ZERO), player_vehicle: 0 };
    let mut out = Output::default();
    d.manager.start_custom(Arc::new(|| Box::new(TimedMode) as Box<dyn GameMode>), setup, &mut out).unwrap();
    d.run_until(Phase::InProgress, Vec3::ZERO, 800);
    d.step(Controls { restart: true, ..Default::default() }, Vec3::ZERO);
    assert_eq!(d.manager.phase(), Phase::Intro);
    assert_eq!(d.manager.active_mode(), Some(ModeKind::BurningRoute));
}

#[test]
fn scoring_timer_and_standings() {
    let mut s = ScoringSystem::default();
    s.tick_timer(1.0);
    s.set_time_limit(3.0);
    assert_eq!(s.time_left, Some(2.0));
    assert!(!s.tick_timer(2.0));
    assert_eq!(s.time_left, Some(0.0));
    assert!(!s.time_expired(), "0.99 s grace");
    s.increase_time_limit(1.0);
    assert_eq!(s.time_left, Some(1.0));
    assert!(!s.tick_timer(1.5));
    assert!(s.tick_timer(0.5), "expires at 0.99 s past zero, once");
    assert!(!s.tick_timer(0.5));

    use bp_runtime::EntityId;
    let (a, b, c) = (EntityId::from_word(1), EntityId::from_word(2), EntityId::from_word(3));
    s.add_racer(a, true, Vec3::ZERO);
    s.add_racer(b, false, Vec3::ZERO);
    s.add_racer(c, false, Vec3::ZERO);
    s.racer_mut(a).unwrap().next_checkpoint = 1;
    s.racer_mut(a).unwrap().distance_to_finish = 50.0;
    s.racer_mut(b).unwrap().next_checkpoint = 1;
    s.racer_mut(b).unwrap().distance_to_finish = 40.0;
    s.racer_mut(c).unwrap().next_checkpoint = 0;
    s.racer_mut(c).unwrap().distance_to_finish = 10.0;
    assert_eq!(s.standings(), vec![b, a, c], "checkpoints first, then distance");
    assert_eq!(s.finish(c), Some(1));
    assert_eq!(s.finish(c), Some(1), "idempotent");
    assert_eq!(s.standings(), vec![c, b, a], "finishers first");
    s.eliminate(b);
    assert_eq!(s.position(a), Some(2));
    assert_eq!(s.position(b), None);
}

#[test]
fn mode_defaults_match_the_console_tables() {
    assert_eq!(mode::countdown_seconds_for(ModeKind::Race), Some(2.5));
    assert_eq!(mode::countdown_seconds_for(ModeKind::Showtime), None);
    assert_eq!(mode::countdown_seconds_for(ModeKind::RoadRage), Some(3.3));
    assert_eq!(mode::countdown_seconds_for(ModeKind::BurningRoute), Some(5.0));
    assert_eq!(mode::countdown_seconds_for(ModeKind::StuntRun), Some(2.5));
    assert_eq!(mode::intro_seconds_for(ModeKind::Race), 6.0);
    assert_eq!(mode::outro_seconds_for(ModeKind::Race), 0.0);
    assert_eq!(mode::outro_seconds_for(ModeKind::RoadRage), 0.1);
    assert_eq!(mode::calculate_max_player_wrecks(2), 2);
    assert_eq!(mode::calculate_max_player_wrecks(3), 3);
    assert_eq!(mode::calculate_max_player_wrecks(7), 4);
    assert_eq!(mode::calculate_max_player_wrecks(8), 5);
}

#[test]
fn rank_helpers() {
    use results::*;
    // Retail stunt thresholds 0 4 8 12 17 22.
    assert_eq!(progression_rank_for_mode(ModeKind::StuntRun, 0, &[]), 0);
    assert_eq!(progression_rank_for_mode(ModeKind::StuntRun, 4, &[]), 1);
    assert_eq!(progression_rank_for_mode(ModeKind::StuntRun, 21, &[]), 4);
    assert_eq!(progression_rank_for_mode(ModeKind::StuntRun, 99, &[]), 5);
    assert_eq!(progression_rank_for_mode(ModeKind::Race, 9, &[]), 1);
    assert_eq!(progression_rank_for_mode(ModeKind::Showtime, 99, &[]), 5, "threshold 0 for unscaled modes");
    assert_eq!(round_significant(12345.0, 2.0), 12000);
    assert_eq!(round_significant(-155.0, 2.0), -160);
    assert_eq!(round_significant(42.0, 2.0), 42);
    let mut e = race_event(1, &[]);
    e.rank_scores = [10000, 20000, 30000, 40000, 50000, 60000];
    e.rank_times = [0.0, 90.0, 0.0, 0.0, 0.0, 0.0];
    // 6 wins: rank 1 (4..8), halfway -> 25000.
    assert_eq!(stunt_score_target(&e, 6, &[]), 25000);
    assert_eq!(stunt_score_target(&e, 99, &[]), 60000, "last rank: its own score");
    assert_eq!(rank_time(&e, 1), Some(90.0));
    assert_eq!(rank_time(&e, 0), None, "zero = use the mode default");
}
