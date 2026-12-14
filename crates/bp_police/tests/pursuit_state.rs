//! Full-stack checks: perception, bust and state machine driven together over simulated time.
use bp_police::bust::BustManager;
use bp_police::perception::{ClearSight, LineOfSight, PursuitPerception};
use bp_police::state::{PursuitStateMachine, StateInputs};
use bp_police::tuning::HeatTuning;
use bp_police::{PerpSnapshot, PursuitState, UnitSnapshot};
use glam::Vec3;

/// Heat-1-like tuning, hand-built (values from the brief; not retail).
fn heat1_tuning() -> HeatTuning {
    HeatTuning {
        heat: 1,
        cops: Vec::new(),
        heli_los_distance: 300.0,
        roadblock_heli_chance: 0.0,
        roadblock_probability: 0.0,
        search_mode_roadblock_chance: 0.0,
        search_mode_roadblock_radius: 200.0,
        heli_fuel_time: 60.0,
        full_engagement_cop_count: 5,
        time_between_heli_active: 60.0,
        time_per_heat_level: 10.0,
        time_between_cop_spawn: 4.0,
        search_mode_city_mph: 30.0,
        evade_timeout: 20.0,
        search_mode_hwy_mph: 60.0,
        full_engagement_radius: 50.0,
        num_cops_to_trigger_backup: 2,
        backup_call_timer: 10.0,
        front_los_distance: 151.0,
        rear_los_distance: 151.0,
        time_to_hide_in_zone: 1.0,
        rep_points_per_minute: 0,
        bust_speed: 9.0,
        num_patrol_cars: 2,
        boxin_duration: 10.0,
        boxin_tightness: 0.5,
        rolling_block_duration: 10.0,
        rolling_block_tightness: 0.5,
        roadblock_spike_chance: 0.0,
        collapse_speed: 20.0,
        collapse_inner_radius: 10.0,
        collapse_outer_radius: 30.0,
        collapse_aggression: 0.5,
        max_cops_collapsing: 2,
        speed_reaction_time: 0.5,
        scale_escalation_per_bucket: vec![120.0; 15],
        time_between_first_four_spawn: 1.0,
        stagger_formation_time: 5.0,
        hidden_zone_time_multiplier: 4.0,
        search_mode_heli_spawn_chance: 0.0,
        destroy_cop_bonus_time: 0.0,
        meter_dead_zone_busted_distance: 35.0,
        meter_dead_zone_evade_dist: 50.0,
        formations: Vec::new(),
        minimum_support_delay: 0.0,
        heavy_support: Vec::new(),
    }
}

struct Blocked;
impl LineOfSight for Blocked {
    fn clear(&self, _from: Vec3, _to: Vec3) -> bool {
        false
    }
}

fn cop(id: u32, pos: Vec3, lights: bool) -> UnitSnapshot {
    UnitSnapshot {
        id,
        position: pos,
        forward: Vec3::Z,
        lights_on: lights,
        ..Default::default()
    }
}

fn perp(pos: Vec3, speed: f32) -> PerpSnapshot {
    PerpSnapshot {
        position: pos,
        velocity: Vec3::Z * speed,
        forward: Vec3::Z,
        speed,
        ..Default::default()
    }
}

/// Perception, bust and state machine stepped together, logging every state change with its time.
struct Harness {
    tuning: HeatTuning,
    perception: PursuitPerception,
    bust: BustManager,
    sm: PursuitStateMachine,
    t: f32,
    log: Vec<(f32, PursuitState, PursuitState)>,
}

impl Harness {
    fn new() -> Self {
        Self {
            tuning: heat1_tuning(),
            perception: PursuitPerception::new(),
            bust: BustManager::new(),
            sm: PursuitStateMachine::new(),
            t: 0.0,
            log: Vec::new(),
        }
    }

    fn tick(
        &mut self,
        dt: f32,
        perp: &PerpSnapshot,
        units: &[UnitSnapshot],
        los: &dyn LineOfSight,
        start: bool,
    ) {
        self.t += dt;
        self.perception.update(dt, perp, units, &self.tuning, los);
        self.bust.update_sighted(
            dt,
            perp,
            units,
            &self.tuning,
            self.perception.time_since_seen,
        );
        let change = self.sm.update(&StateInputs {
            dt,
            tuning: &self.tuning,
            perception: &self.perception,
            units,
            busted: self.bust.busted,
            start,
        });
        if let Some((from, to)) = change {
            self.log.push((self.t, from, to));
        }
    }

    /// Runs `secs` at `dt` with a fixed scene. `start` is applied to the first tick only.
    fn run(
        &mut self,
        secs: f32,
        dt: f32,
        perp: &PerpSnapshot,
        units: &[UnitSnapshot],
        los: &dyn LineOfSight,
        start: bool,
    ) {
        let steps = (secs / dt).round() as usize;
        for i in 0..steps {
            self.tick(dt, perp, units, los, start && i == 0);
        }
    }

    fn transitions(&self) -> Vec<(PursuitState, PursuitState)> {
        self.log.iter().map(|&(_, a, b)| (a, b)).collect()
    }

    fn first_time_entering(&self, state: PursuitState) -> Option<f32> {
        self.log
            .iter()
            .find(|&&(_, _, to)| to == state)
            .map(|&(t, _, _)| t)
    }
}

#[test]
fn full_sequence_idle_detected_active_evading_searching_escaped() {
    let mut h = Harness::new();
    let p = perp(Vec3::ZERO, 0.0);
    let near = cop(1, Vec3::new(0.0, 0.0, 30.0), false);

    // Seen for 1 s. Then the cop cannot see the perp, but stays close to it.
    h.run(1.0, 0.1, &p, &[near], &ClearSight, true);
    let last_seen = h.t;
    h.run(25.0, 0.1, &p, &[near], &Blocked, false);

    use PursuitState::*;
    assert_eq!(
        h.transitions(),
        vec![
            (Idle, Detected),
            (Detected, Active),
            (Active, Evading),
            (Evading, Searching),
            (Searching, Escaped)
        ]
    );
    assert_eq!(h.sm.state, Escaped);
    assert_eq!(h.sm.evade_level, 1.0);

    // Escape comes when the time unseen reaches evade_timeout (20 s), within one visibility cadence.
    let escaped_at = h.first_time_entering(Escaped).unwrap();
    let unseen = escaped_at - last_seen;
    assert!(
        (19.5..=21.5).contains(&unseen),
        "escaped {unseen} s after the last sighting"
    );

    // Terminal: nothing changes after escape.
    h.run(2.0, 0.1, &p, &[near], &ClearSight, true);
    assert_eq!(h.sm.state, Escaped);
    assert_eq!(h.log.len(), 5);
}

#[test]
fn sighting_during_evading_returns_to_active() {
    let mut h = Harness::new();
    let p = perp(Vec3::ZERO, 0.0);
    let c = cop(1, Vec3::new(0.0, 0.0, 30.0), false);
    h.run(1.0, 0.1, &p, &[c], &ClearSight, true);
    // a moment out of sight (under LOST_VISUAL_DELAY) is not lost; longer is
    h.run(1.0, 0.1, &p, &[c], &Blocked, false);
    assert_eq!(h.sm.state, PursuitState::Active);
    h.run(1.5, 0.1, &p, &[c], &Blocked, false);
    assert_eq!(h.sm.state, PursuitState::Evading);
    h.run(1.0, 0.1, &p, &[c], &ClearSight, false);
    assert_eq!(h.sm.state, PursuitState::Active);
    assert!(h
        .transitions()
        .contains(&(PursuitState::Evading, PursuitState::Active)));
}

#[test]
fn sighting_during_cooldown_waits_for_the_dwell() {
    let mut h = Harness::new();
    let p = perp(Vec3::ZERO, 0.0);
    let c = cop(1, Vec3::new(0.0, 0.0, 30.0), false);
    h.run(1.0, 0.1, &p, &[c], &ClearSight, true);

    // Unseen until the cooldown starts.
    let mut guard = 0;
    while !matches!(h.sm.state, PursuitState::Searching | PursuitState::Cooldown) {
        h.tick(0.1, &p, &[c], &Blocked, false);
        guard += 1;
        assert!(guard < 150, "cooldown never started");
    }
    let cooldown_at = h.t;
    // Unseen for another second, then seen again.
    h.run(1.0, 0.1, &p, &[c], &Blocked, false);
    h.run(0.5, 0.1, &p, &[c], &ClearSight, false);
    assert!(
        matches!(h.sm.state, PursuitState::Searching | PursuitState::Cooldown),
        "{:?}",
        h.sm.state
    );

    h.run(3.0, 0.1, &p, &[c], &ClearSight, false);
    assert_eq!(h.sm.state, PursuitState::Active);
    let back = h
        .log
        .iter()
        .find(|&&(t, _, to)| to == PursuitState::Active && t > cooldown_at)
        .map(|&(t, _, _)| t)
        .expect("returned to Active");
    // MW waits for the 2.5 s dwell, counted from cooldown entry (AIPursuit.cpp:2103).
    assert!(
        back - cooldown_at >= 2.4,
        "returned {} s after cooldown start",
        back - cooldown_at
    );
}

#[test]
fn cooldown_without_a_nearby_unit_is_cooldown_not_searching() {
    let mut h = Harness::new();
    let p = perp(Vec3::ZERO, 0.0);
    let near = cop(1, Vec3::new(0.0, 0.0, 30.0), false);
    h.run(1.0, 0.1, &p, &[near], &ClearSight, true);
    // The only cop drives 300 m away from the last known position.
    let far = cop(1, Vec3::new(300.0, 0.0, 300.0), false);
    h.run(10.0, 0.1, &p, &[far], &Blocked, false);
    let states: Vec<_> = h.transitions().into_iter().map(|(_, to)| to).collect();
    assert!(states.contains(&PursuitState::Cooldown), "{states:?}");
    assert!(!states.contains(&PursuitState::Searching), "{states:?}");
}

#[test]
fn stopped_perp_next_to_lit_cop_is_busted_about_five_seconds_in() {
    let mut h = Harness::new();
    let p = perp(Vec3::ZERO, 0.0);
    let c = cop(1, Vec3::new(0.0, 0.0, 5.0), true);
    h.run(10.0, 0.05, &p, &[c], &ClearSight, true);
    let t = h
        .first_time_entering(PursuitState::Busted)
        .expect("should bust");
    assert!(t > 4.5 && t < 6.0, "busted at {t}");
    assert_eq!(h.sm.state, PursuitState::Busted);
}

#[test]
fn stopped_perp_without_lights_takes_about_twenty_seconds() {
    let mut h = Harness::new();
    let p = perp(Vec3::ZERO, 0.0);
    let c = cop(1, Vec3::new(0.0, 0.0, 5.0), false);
    h.run(30.0, 0.05, &p, &[c], &ClearSight, true);
    let t = h
        .first_time_entering(PursuitState::Busted)
        .expect("should bust");
    assert!(t > 19.0 && t < 22.0, "busted at {t}");
}

#[test]
fn fast_perp_with_a_lit_cop_is_never_busted() {
    let mut h = Harness::new();
    let p = perp(Vec3::ZERO, 20.0);
    let c = cop(1, Vec3::new(0.0, 0.0, 5.0), true);
    h.run(30.0, 0.05, &p, &[c], &ClearSight, true);
    assert!(!h.bust.busted);
    assert_ne!(h.sm.state, PursuitState::Busted);
    assert_eq!(h.bust.timer, 0.0);
}

#[test]
fn passing_cop_at_speed_does_not_bust_a_fast_perp() {
    let mut h = Harness::new();
    let p = perp(Vec3::ZERO, 20.0);
    h.run(
        0.5,
        0.1,
        &p,
        &[cop(1, Vec3::new(3.0, 0.0, -30.0), true)],
        &ClearSight,
        true,
    );
    // The cop drives past at 20 m/s, 3 m to the side, for about 3 s.
    for i in 0..30 {
        let z = -30.0 + i as f32 * 2.0;
        h.tick(
            0.1,
            &p,
            &[cop(1, Vec3::new(3.0, 0.0, z), true)],
            &ClearSight,
            false,
        );
    }
    assert!(!h.bust.busted);
    assert_eq!(h.bust.timer, 0.0);
}

#[test]
fn passing_cop_for_one_second_does_not_bust_a_stopped_perp_immediately() {
    let mut h = Harness::new();
    let p = perp(Vec3::ZERO, 0.0);
    // Cop passes 3 m to the side at 15 m/s, within 15 m for about 2 s. Not stopping, no lights.
    for i in 0..20 {
        let z = -15.0 + i as f32 * 1.5;
        h.tick(
            0.1,
            &p,
            &[cop(1, Vec3::new(3.0, 0.0, z), false)],
            &ClearSight,
            i == 0,
        );
    }
    assert!(!h.bust.busted);
    assert!(h.bust.timer < 1.0, "timer {}", h.bust.timer);
    assert_ne!(h.sm.state, PursuitState::Busted);
}

#[test]
fn busted_is_terminal() {
    let mut h = Harness::new();
    let p = perp(Vec3::ZERO, 0.0);
    let c = cop(1, Vec3::new(0.0, 0.0, 5.0), true);
    h.run(8.0, 0.05, &p, &[c], &ClearSight, true);
    assert_eq!(h.sm.state, PursuitState::Busted);
    let n = h.log.len();
    h.run(5.0, 0.05, &p, &[c], &ClearSight, true);
    assert_eq!(h.log.len(), n);
}
