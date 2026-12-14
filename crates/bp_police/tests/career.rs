//! Pursuit career: rivals, bounty, milestones, strikes, heat/bin progress and save/load.
use bp_police::career::{Career, CareerEvent, MilestoneKind};
use bp_police::director::PursuitResult;
use bp_police::PursuitState;

fn pursuit(
    outcome: PursuitState,
    bounty: u32,
    cops: u32,
    roadblocks: u32,
    duration: f32,
    heat: u32,
    spikes: u32,
) -> PursuitResult {
    PursuitResult {
        outcome,
        bounty,
        cost_to_state: 0,
        duration,
        heat,
        cops_destroyed: cops,
        cops_damaged: 0,
        roadblocks_deployed: roadblocks,
        roadblocks_rammed: roadblocks,
        spike_strips: spikes,
        cops_involved: cops,
    }
}

fn escape(
    bounty: u32,
    cops: u32,
    roadblocks: u32,
    duration: f32,
    heat: u32,
    spikes: u32,
) -> PursuitResult {
    pursuit(
        PursuitState::Escaped,
        bounty,
        cops,
        roadblocks,
        duration,
        heat,
        spikes,
    )
}

fn bust(cops: u32) -> PursuitResult {
    pursuit(PursuitState::Busted, 9_999, cops, 0, 10.0, 1, 0)
}

/// Push the career past the current rival's requirements by editing its totals directly.
fn meet_current_requirements(c: &mut Career) {
    let rank = c.current_rival().expect("rival").rank;
    c.bounty = 1 << 40;
    c.pursuits_escaped = 1_000;
    c.events_won = (0..100).collect();
    for mp in c.milestones.iter_mut().filter(|mp| mp.rival_rank == rank) {
        mp.done = true;
    }
}

fn unique_dir(name: &str) -> std::path::PathBuf {
    let nanos = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    std::env::temp_dir().join(format!(
        "bp_police_career_{}_{}_{}",
        std::process::id(),
        nanos,
        name
    ))
}

#[test]
fn new_career_has_15_rivals_ordered_15_to_1() {
    let c = Career::new();
    assert_eq!(c.version, 1);
    assert_eq!(c.rival_index, 0);
    assert_eq!(c.strikes, 3);
    assert_eq!(c.blacklist.len(), 15);
    let ranks: Vec<u32> = c.blacklist.iter().map(|r| r.rank).collect();
    assert_eq!(ranks, (1..=15).rev().collect::<Vec<u32>>());
    assert_eq!(c.blacklist[0].name, "Rival 15");
    assert_eq!(c.blacklist[14].name, "Rival 1");
    assert!(c.blacklist.iter().all(|r| !r.beaten));
    assert_eq!(c.current_rival().map(|r| r.rank), Some(15));
    assert_eq!(c.milestones.len(), 45);
    assert_eq!(
        c.milestones.iter().filter(|m| m.rival_rank == 15).count(),
        3
    );
}

#[test]
fn requirements_escalate_from_rival_15_to_rival_1() {
    let c = Career::new();
    let first = &c.blacklist[0];
    let last = &c.blacklist[14];
    assert_eq!(
        (
            first.bounty_required,
            first.escapes_required,
            first.events_required,
            first.milestones_required
        ),
        (10_000, 2, 1, 2)
    );
    assert_eq!(
        (
            last.bounty_required,
            last.escapes_required,
            last.events_required,
            last.milestones_required
        ),
        (2_000_000, 20, 10, 3)
    );
    assert!(c
        .blacklist
        .windows(2)
        .all(|w| w[0].bounty_required < w[1].bounty_required
            && w[0].escapes_required <= w[1].escapes_required));
}

#[test]
fn escaped_pursuit_banks_bounty_and_counts_stats() {
    let mut c = Career::new();
    let events = c.record_pursuit(&escape(5_000, 3, 2, 30.0, 3, 1));
    assert!(events.contains(&CareerEvent::BountyBanked(5_000)));
    assert_eq!(c.bounty, 5_000);
    assert_eq!(c.pursuits_escaped, 1);
    assert_eq!(c.pursuits_busted, 0);
    assert_eq!(c.cops_destroyed, 3);
    assert_eq!(c.roadblocks_rammed, 2);
    assert_eq!(c.spike_strips_dodged, 1);
    assert_eq!(c.longest_pursuit, 30.0);
    assert_eq!(c.highest_heat, 3);
    assert_eq!(c.strikes, 3);
}

#[test]
fn busted_pursuit_banks_nothing_and_costs_a_strike() {
    let mut c = Career::new();
    let events = c.record_pursuit(&bust(0));
    assert_eq!(c.bounty, 0);
    assert_eq!(c.pursuits_busted, 1);
    assert_eq!(c.pursuits_escaped, 0);
    assert_eq!(c.strikes, 2);
    assert!(events.contains(&CareerEvent::Strike { left: 2 }));
    assert!(!events
        .iter()
        .any(|e| matches!(e, CareerEvent::BountyBanked(_))));
}

#[test]
fn pursuit_that_is_not_over_is_ignored() {
    let mut c = Career::new();
    let before = c.clone();
    let events = c.record_pursuit(&pursuit(PursuitState::Active, 500, 9, 9, 999.0, 5, 9));
    assert!(events.is_empty());
    assert_eq!(c, before);
}

#[test]
fn three_busts_reset_current_rival_milestones() {
    let mut c = Career::new();
    // Cops destroyed target for #15 is 2. A busted pursuit still counts for milestones.
    let events = c.record_pursuit(&bust(2));
    assert!(events.contains(&CareerEvent::MilestoneDone { rank: 15, id: 150 }));
    assert!(c.milestones.iter().any(|m| m.rival_rank == 15 && m.done));
    assert_eq!(c.strikes, 2);

    c.record_pursuit(&bust(0));
    assert_eq!(c.strikes, 1);

    let events = c.record_pursuit(&bust(0));
    assert!(events.contains(&CareerEvent::Strike { left: 0 }));
    assert_eq!(c.strikes, 3);
    assert_eq!(c.pursuits_busted, 3);
    assert!(c
        .milestones
        .iter()
        .filter(|m| m.rival_rank == 15)
        .all(|m| !m.done));
}

#[test]
fn milestone_completes_from_pursuit_result() {
    let mut c = Career::new();
    // Rival #15, first milestone: cops destroyed in one pursuit >= 2.
    let events = c.record_pursuit(&escape(0, 1, 0, 1.0, 1, 0));
    assert!(!events
        .iter()
        .any(|e| matches!(e, CareerEvent::MilestoneDone { .. })));
    let events = c.record_pursuit(&escape(0, 2, 0, 1.0, 1, 0));
    assert!(events.contains(&CareerEvent::MilestoneDone { rank: 15, id: 150 }));
    let done = c
        .milestones
        .iter()
        .find(|m| m.milestone.id == 150)
        .expect("milestone 150");
    assert!(done.done);
    assert_eq!(
        done.milestone.kind,
        MilestoneKind::CopsDestroyedInOnePursuit
    );
    // Already done: not reported again.
    let events = c.record_pursuit(&escape(0, 5, 0, 1.0, 1, 0));
    assert!(!events
        .iter()
        .any(|e| matches!(e, CareerEvent::MilestoneDone { id: 150, .. })));
}

#[test]
fn can_challenge_only_after_all_requirements() {
    let mut c = Career::new();
    assert!(!c.can_challenge());

    // Rival #15: 10_000 bounty, 2 escapes, 1 event, 2 milestones.
    c.record_pursuit(&escape(10_000, 2, 0, 10.0, 1, 0));
    assert!(!c.can_challenge());
    let req = c.requirements().expect("requirements");
    assert!(req.bounty.met());
    assert!(!req.escapes.met());

    c.record_pursuit(&escape(0, 0, 1, 60.0, 1, 0));
    let req = c.requirements().expect("requirements");
    assert!(req.escapes.met());
    assert!(!req.events.met());
    assert!(!c.can_challenge());

    c.record_event_win(77);
    let req = c.requirements().expect("requirements");
    assert!(req.milestones.have >= 2);
    assert!(req.met());
    assert!(c.can_challenge());
}

#[test]
fn challenge_won_advances_and_unlocks_next() {
    let mut c = Career::new();
    // Challenge is a no-op before requirements are met.
    assert!(c.challenge_won().is_empty());
    assert_eq!(c.rival_index, 0);

    meet_current_requirements(&mut c);
    let events = c.challenge_won();
    assert_eq!(
        events,
        vec![
            CareerEvent::RivalBeaten { rank: 15 },
            CareerEvent::RivalUnlocked { rank: 14 }
        ]
    );
    assert_eq!(c.rival_index, 1);
    assert!(c.blacklist[0].beaten);
    assert_eq!(c.current_rival().map(|r| r.rank), Some(14));
    assert!(!c.can_challenge());
}

#[test]
fn beating_rival_1_completes_career() {
    let mut c = Career::new();
    for rank in (1..=15).rev() {
        assert_eq!(c.current_rival().map(|r| r.rank), Some(rank));
        meet_current_requirements(&mut c);
        let events = c.challenge_won();
        assert_eq!(events[0], CareerEvent::RivalBeaten { rank });
        if rank == 1 {
            assert_eq!(events.last(), Some(&CareerEvent::CareerComplete));
        } else {
            assert_eq!(
                events.last(),
                Some(&CareerEvent::RivalUnlocked { rank: rank - 1 })
            );
        }
    }
    assert!(c.current_rival().is_none());
    assert!(c.requirements().is_none());
    assert!(!c.can_challenge());
    assert!(c.challenge_won().is_empty());
}

#[test]
fn base_heat_and_career_bin_grow_with_progress() {
    let mut c = Career::new();
    assert_eq!(c.base_heat(), 1.0);
    assert_eq!(c.career_bin(), 0);

    for _ in 0..3 {
        meet_current_requirements(&mut c);
        c.challenge_won();
    }
    assert_eq!(c.base_heat(), 2.0);
    assert_eq!(c.career_bin(), 3);

    for _ in 0..12 {
        meet_current_requirements(&mut c);
        c.challenge_won();
    }
    assert_eq!(c.career_bin(), 14, "15 beaten rivals clamp to bin 14");
    assert_eq!(c.base_heat(), 5.0, "heat is capped at 5");
}

#[test]
fn record_event_win_counts_each_event_once() {
    let mut c = Career::new();
    c.record_event_win(7);
    c.record_event_win(7);
    c.record_event_win(8);
    assert_eq!(c.events_won, vec![7, 8]);
}

#[test]
fn save_and_load_round_trip() {
    let dir = unique_dir("round_trip").join("nested");
    let path = dir.join("career.json");
    let mut c = Career::new();
    c.record_pursuit(&escape(12_345, 2, 1, 75.0, 4, 2));
    c.record_event_win(42);
    c.save(&path).expect("save");
    let loaded = Career::load(&path).expect("load");
    assert_eq!(loaded, c);
    let text = std::fs::read_to_string(&path).expect("read back");
    assert!(text.contains('\n'), "pretty-printed");
    assert!(
        !path.with_extension("json.tmp").exists(),
        "temp file renamed away"
    );
    let _ = std::fs::remove_dir_all(dir.parent().expect("parent"));
}

#[test]
fn load_missing_file_gives_new_career() {
    let path = unique_dir("missing").join("career.json");
    let c = Career::load(&path).expect("missing is not an error");
    assert_eq!(c, Career::new());
}

#[test]
fn load_corrupt_file_is_error() {
    let dir = unique_dir("corrupt");
    std::fs::create_dir_all(&dir).expect("mkdir");
    let path = dir.join("career.json");
    std::fs::write(&path, "{ this is not json").expect("write");
    assert!(Career::load(&path).is_err());
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn load_future_version_is_error() {
    let dir = unique_dir("future");
    std::fs::create_dir_all(&dir).expect("mkdir");
    let path = dir.join("career.json");
    let mut value = serde_json::to_value(Career::new()).expect("to value");
    value["version"] = serde_json::json!(2);
    std::fs::write(&path, value.to_string()).expect("write");
    let err = Career::load(&path).expect_err("future version rejected");
    assert!(err.to_string().contains("version"));
    let _ = std::fs::remove_dir_all(&dir);
}
