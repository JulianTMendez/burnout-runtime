//! Unit tests of the offline Stunt Run scorer (StuntModeScoring port).
use bp_events::modes::stunt_scoring::*;
use glam::Vec3;

const DT: f32 = 1.0 / 60.0;

fn ground(pos: Vec3) -> StuntFrame {
    StuntFrame { dt: DT, player_active: true, direction: Vec3::Z, velocity: Vec3::Z * 20.0, position: pos, ..Default::default() }
}

struct Sim {
    s: StuntScoring,
    events: Vec<ScoreEvent>,
}
impl Sim {
    fn new(target: i32) -> Self {
        let mut s = StuntScoring::default();
        s.activate(target);
        Self { s, events: vec![] }
    }
    fn step(&mut self, f: StuntFrame) {
        let e = self.s.update(&f);
        self.events.extend(e);
    }
    fn idle(&mut self, secs: f32, pos: Vec3) {
        for _ in 0..(secs / DT).round() as usize {
            self.step(ground(pos));
        }
    }
    /// A jump of `secs` air time from `pos`, rotating to `rot` degrees (body axes) by landing.
    fn jump(&mut self, secs: f32, pos: Vec3, rot: Vec3) {
        let n = (secs / DT).round() as usize;
        for i in 1..=n {
            let mut f = ground(pos);
            f.in_air = true;
            f.time_in_air = i as f32 * DT;
            f.in_air_rotations = rot * (i as f32 / n as f32);
            self.step(f);
        }
    }
    fn stunts(&self) -> Vec<(StuntKind, u32, u32)> {
        self.events
            .iter()
            .filter_map(|e| match *e {
                ScoreEvent::Stunt { kind, points, multiplier, .. } => Some((kind, points, multiplier)),
                _ => None,
            })
            .collect()
    }
}

#[test]
fn multiplier_formula_matches_calculate_multiplier() {
    // popcount(awesome) + (rolls-1) + (spins-1) + rolls.
    let info = StuntInfo { awesome_types: 0b111, barrel_rolls: 2, flat_spins: 3, ..Default::default() };
    assert_eq!(calculate_multiplier(&info), 3 + 1 + 2 + 2);
    assert_eq!(calculate_multiplier(&StuntInfo::default()), 0);
}

#[test]
fn jump_banks_into_combo_after_pending_window_and_combo_banks_after_five_seconds() {
    let mut sim = Sim::new(1000);
    sim.jump(1.2, Vec3::ZERO, Vec3::ZERO);
    assert!(sim.s.combo_in_progress);
    assert!(sim.s.has_any_pending_score());
    // Pending window (0.5 s) after landing, then the stunt banks.
    sim.idle(0.4, Vec3::ZERO);
    assert_eq!(sim.s.combo_score_int(), 0);
    sim.idle(0.2, Vec3::ZERO);
    let combo = sim.s.combo_score_int();
    // 400 catch-up + 1000/s for 0.8 s, rounded down to 100s.
    assert!((1100..=1200).contains(&combo), "combo {combo}");
    assert_eq!(combo % 100, 0);
    // Awesome air (>= 1 s): multiplier 1 + popcount(AIR) = 2.
    assert_eq!(sim.s.combo_multiplier, 2);
    assert_eq!(sim.stunts(), vec![(StuntKind::Air, combo as u32, 1)]);
    assert_eq!(sim.s.current_score, 0);
    // Combo survives < 5 s of nothing, then banks multiplier * combo.
    sim.idle(4.3, Vec3::ZERO);
    assert!(sim.s.combo_in_progress);
    assert!(sim.s.combo_seconds_left().unwrap() < 1.0);
    sim.idle(1.0, Vec3::ZERO);
    assert!(!sim.s.combo_in_progress);
    assert_eq!(sim.s.current_score, 2 * combo);
    assert!(sim.events.contains(&ScoreEvent::ComboEnded { points: 2 * combo as u64, multiplier: 2 }));
}

#[test]
fn short_hop_below_gate_scores_nothing() {
    let mut sim = Sim::new(0);
    sim.jump(0.35, Vec3::ZERO, Vec3::ZERO);
    sim.idle(6.0, Vec3::ZERO);
    assert!(!sim.s.combo_in_progress);
    assert_eq!(sim.s.current_score, 0);
}

#[test]
fn chained_stunts_add_multipliers_without_a_cap() {
    let mut sim = Sim::new(0);
    for i in 0..12 {
        sim.jump(1.1, Vec3::new(i as f32 * 50.0, 0.0, 0.0), Vec3::ZERO);
        sim.idle(1.0, Vec3::new(i as f32 * 50.0, 0.0, 0.0));
    }
    // Each awesome air adds 1; no cap was found in UpdateBufferedScore / EndCombo.
    assert_eq!(sim.s.combo_multiplier, 1 + 12);
    let combo = sim.s.combo_score_int();
    sim.idle(5.2, Vec3::ZERO);
    assert_eq!(sim.s.current_score, 13 * combo);
}

#[test]
fn barrel_roll_and_flat_spin_rate_and_multiply() {
    let mut sim = Sim::new(0);
    // 1.2 s of air with a 360-degree roll and a 200-degree flat spin.
    sim.jump(1.2, Vec3::ZERO, Vec3::new(0.0, 200.0, 360.0));
    sim.idle(0.6, Vec3::ZERO);
    let stunt = sim.stunts()[0];
    // Awesome: AIR, SPIN (>=160), BARREL_ROLL (>=320) -> popcount 3; rolls = 1, spins =
    // floor(200/180 + 0.5) = 1 -> 3 + 0 + 0 + 1 = 4.
    assert_eq!(stunt.2, 4);
    assert_eq!(sim.s.combo_multiplier, 5);
    // Spin 15/deg * 200 + roll 20/deg * 360 + air ~1200, rounded to 100s.
    let combo = sim.s.combo_score_int();
    assert!((11300..=11400).contains(&combo), "combo {combo}");
    assert_eq!(stunt.0, StuntKind::BarrelRoll);
}

#[test]
fn repeated_jump_from_the_same_spot_is_not_scored() {
    let mut sim = Sim::new(0);
    sim.jump(1.1, Vec3::ZERO, Vec3::ZERO);
    sim.idle(1.0, Vec3::ZERO);
    let combo = sim.s.combo_score_int();
    sim.jump(1.1, Vec3::new(1.0, 0.0, 1.0), Vec3::ZERO);
    sim.idle(1.0, Vec3::ZERO);
    assert_eq!(sim.s.combo_score_int(), combo);
    assert_eq!(sim.s.combo_multiplier, 2);
}

#[test]
fn crash_drops_the_pending_stunt_and_ends_the_combo() {
    let mut sim = Sim::new(0);
    sim.jump(1.1, Vec3::ZERO, Vec3::ZERO);
    sim.idle(1.0, Vec3::ZERO);
    let combo = sim.s.combo_score_int();
    assert!(combo > 0);
    // Second jump is still pending when the car crashes.
    sim.jump(1.5, Vec3::new(100.0, 0.0, 0.0), Vec3::ZERO);
    let mut f = ground(Vec3::new(100.0, 0.0, 0.0));
    f.crashing = true;
    sim.step(f);
    assert!(!sim.s.combo_in_progress);
    assert!(!sim.s.has_any_pending_score());
    assert_eq!(sim.s.combo_multiplier, 1);
    // EndCombo banks what the combo had already collected (x2), never the pending jump.
    assert_eq!(sim.s.current_score, 2 * combo);
    // While crashing nothing new can register.
    let mut f = ground(Vec3::ZERO);
    f.crashing = true;
    f.drift_time = 3.0;
    for _ in 0..30 {
        sim.step(f);
    }
    assert!(!sim.s.combo_in_progress);
    assert_eq!(sim.s.current_score, 2 * combo);
}

#[test]
fn drift_scores_guaranteed_points_with_falloff_and_initial_drift_is_ignored() {
    let mut sim = Sim::new(0);
    // A drift already running at Activate does not score until it ends.
    let mut f = ground(Vec3::ZERO);
    for i in 0..120 {
        f.drift_time = 2.0 + i as f32 * DT;
        sim.step(f);
    }
    assert!(!sim.s.combo_in_progress);
    sim.step(ground(Vec3::ZERO));
    // A fresh 3 s drift: 300 catch-up at 1 s, then 300/s scaled by 1 - 0.25 * active seconds.
    for i in 1..=180 {
        f.drift_time = i as f32 * DT;
        sim.step(f);
    }
    sim.idle(0.6, Vec3::ZERO);
    let combo = sim.s.combo_score_int();
    // ~300 + 300 * integral(1-0.25t, 0..2) = 300 + 300 * 1.5 = 750.
    assert!((730..=760).contains(&combo), "combo {combo}");
    // Guaranteed score adds no multiplier.
    assert_eq!(sim.s.combo_multiplier, 1);
    sim.idle(5.2, Vec3::ZERO);
    assert_eq!(sim.s.current_score, combo);
}

#[test]
fn boost_keeps_the_combo_alive() {
    let mut sim = Sim::new(0);
    sim.jump(1.1, Vec3::ZERO, Vec3::ZERO);
    let mut f = ground(Vec3::ZERO);
    f.boosting = true;
    for i in 1..=(8.0 / DT) as usize {
        f.time_boosting = i as f32 * DT;
        sim.step(f);
    }
    // 8 s of boosting: no 5 s gap, so the combo is still running.
    assert!(sim.s.combo_in_progress);
    assert_eq!(sim.s.current_score, 0);
}

#[test]
fn world_elements_score_once_per_combo() {
    let mut sim = Sim::new(0);
    sim.s.deal_with_stunt(StuntElement::Billboard, 42);
    sim.idle(0.6, Vec3::ZERO);
    assert_eq!(sim.s.combo_score_int(), 1000);
    sim.s.deal_with_stunt(StuntElement::Billboard, 42);
    sim.idle(0.6, Vec3::ZERO);
    assert_eq!(sim.s.combo_score_int(), 1000);
    sim.s.deal_with_stunt(StuntElement::SuperJump, 7);
    sim.idle(0.6, Vec3::ZERO);
    assert_eq!(sim.s.combo_score_int(), 3000);
}

#[test]
fn time_up_waits_for_the_combo_then_delays_three_seconds() {
    let mut sim = Sim::new(0);
    sim.jump(1.1, Vec3::ZERO, Vec3::ZERO);
    assert!(!sim.s.has_stunt_mode_ended(true));
    assert!(sim.s.was_time_recently_up());
    assert!(!sim.s.was_time_recently_up());
    // Combo still runs past the deadline; after it ends the mode waits 3 s.
    let mut ended_at = None;
    for i in 0..(12.0 / DT) as usize {
        sim.step(ground(Vec3::ZERO));
        if sim.s.has_stunt_mode_ended(true) {
            ended_at = Some(i as f32 * DT);
            break;
        }
    }
    let t = ended_at.expect("mode ends");
    assert!(sim.s.current_score > 0);
    // 0.5 s pending + combo ends once its score is non-zero? It ends at 5 s without a stunt,
    // then the 3 s delay: ~8.5 s.
    assert!((8.3..=8.8).contains(&t), "ended at {t}");
}

#[test]
fn score_target_interpolates_and_rounds_to_two_figures() {
    let scores = [10000, 20000, 30000, 40000, 50000, 60000];
    assert_eq!(stunt_run_score_target(&scores, 0, None), 10000);
    assert_eq!(stunt_run_score_target(&scores, 5, Some((0.0, 1.0, 0.5))), 60000);
    // 0.37 of the way from 10000 to 20000 -> 13700 -> 2 significant figures -> 14000.
    assert_eq!(stunt_run_score_target(&scores, 0, Some((0.0, 4.0, 1.48))), 14000);
    assert_eq!(round_with_significant_figures(1234.0, 2.0), 1200);
    assert_eq!(stunt_run_time_limit(&[0.0; 6], 0), 120.0);
    assert_eq!(stunt_run_time_limit(&[90.0, 0.0, 0.0, 0.0, 0.0, 0.0], 0), 90.0);
}
