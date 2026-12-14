//! World-data tests against the real install (skipped when it is missing). Run with
//! `--nocapture` to see the summary table. Owner: world-data track (agent 7).
use bp_events::catalog::{Catalog, EventMode, GenericRegion};
use bp_events::data;
use std::collections::{BTreeMap, HashSet};
use std::path::PathBuf;
use std::sync::OnceLock;

fn install() -> Option<&'static assets::Install> {
    static INST: OnceLock<Option<assets::Install>> = OnceLock::new();
    INST.get_or_init(|| {
        let root = std::env::var_os("BP_GAME_DIR")
            .map(PathBuf::from)
            .unwrap_or_else(|| PathBuf::from(r"D:\Games\Burnout Paradise"));
        if !root.join("PROGRESSION.DAT").exists() {
            eprintln!("install not found at {}: skipping", root.display());
            return None;
        }
        assets::Install::open(&root).ok()
    })
    .as_ref()
}

fn catalog() -> Option<&'static (Catalog, Vec<String>)> {
    static CAT: OnceLock<Option<(Catalog, Vec<String>)>> = OnceLock::new();
    CAT.get_or_init(|| install().map(|i| data::load_catalog(i).expect("load_catalog"))).as_ref()
}

#[test]
fn catalog_loads_and_summary() {
    let Some((cat, problems)) = catalog() else { return };
    println!("load problems: {problems:?}");
    let mut modes: BTreeMap<String, usize> = BTreeMap::new();
    for e in &cat.events {
        *modes.entry(format!("{:?}", e.mode)).or_default() += 1;
    }
    let mut kinds: BTreeMap<u8, usize> = BTreeMap::new();
    for g in &cat.generic_regions {
        *kinds.entry(g.kind).or_default() += 1;
    }
    let junctions: HashSet<u32> = cat.starts.iter().map(|s| s.event_junction_id).collect();
    println!("| table | count |\n|---|---|");
    println!("| offline events (junctions) | {} |", cat.events.len());
    for (m, n) in &modes {
        println!("|   {m} | {n} |");
    }
    println!("| online events | {} |", cat.online_events.len());
    println!("| alt (v44 +0x0C) events | {} |", cat.alt_events.len());
    println!("| personalities | {} |", cat.personalities.len());
    println!("| progression ranks | {} |", cat.ranks.len());
    println!("| event starts (light triggers) | {} |", cat.starts.len());
    println!("| distinct start junctions | {} |", junctions.len());
    println!("| starts with county | {} |", cat.starts.iter().filter(|s| s.county.is_some()).count());
    println!("| landmarks | {} (online {}) |", cat.landmarks.len(), cat.landmarks.iter().filter(|l| l.online).count());
    println!("| signature stunts | {} |", cat.signature_stunts.len());
    println!("| generic regions | {} |", cat.generic_regions.len());
    println!("|   by kind | {kinds:?} |");
    println!("| killzones | {} |", cat.killzones.len());
    println!("| roads | {} |", cat.roads.len());
    println!("| player start | {:?} |", cat.player_start);
    assert!(!cat.events.is_empty() && !cat.starts.is_empty() && !cat.landmarks.is_empty());
    assert_eq!(cat.ranks.len(), 6);
}

#[test]
fn every_event_junction_has_a_start() {
    let Some((cat, _)) = catalog() else { return };
    let missing: Vec<u32> =
        cat.events.iter().map(|e| e.junction_id).filter(|&j| cat.start_for_junction(j).is_none()).collect();
    assert!(missing.is_empty(), "junctions with no EventStart: {missing:?}");
    // and every start resolves to an event (SendSetUpAllEventStarts keeps only event junctions)
    for s in &cat.starts {
        assert!(cat.event_for_junction(s.event_junction_id).is_some(), "start {:#x} has no event", s.light_trigger_id);
        assert_eq!(s.light_trigger_id & 0xFF00_0000, 0x3900_0000);
        assert!(!s.grid.is_empty() && s.grid.len() <= 8);
    }
}

#[test]
fn every_landmark_reference_resolves() {
    let Some((cat, _)) = catalog() else { return };
    for e in cat.events.iter().chain(&cat.online_events).chain(&cat.alt_events) {
        for c in &e.checkpoints {
            assert!(cat.landmark(c.landmark_id as u64).is_some(), "event {} checkpoint landmark {}", e.id, c.landmark_id);
        }
    }
    for s in &cat.starts {
        for d in &s.destinations {
            assert!(cat.landmark(d.landmark_id).is_some(), "destination {}", d.landmark_id);
        }
    }
}

#[test]
fn burning_routes_have_a_special_car() {
    let Some((cat, _)) = catalog() else { return };
    for e in cat.events.iter().filter(|e| e.mode == EventMode::BurningRoute) {
        assert_ne!(e.special_car, 0, "burning route {} (junction {}) has no car", e.id, e.junction_id);
    }
}

#[test]
fn trigger_boxes_are_sane() {
    let Some((cat, _)) = catalog() else { return };
    for s in &cat.starts {
        let h = s.trigger.half_extents;
        assert!(h.min_element() >= 2.0 && h.max_element() <= 150.0, "start {:#x} box {h}", s.light_trigger_id);
        // the junction centre is near its approach boxes
        assert!(s.position.distance(s.trigger.centre) < 300.0);
        // and the grid sits near the junction
        assert!(s.grid.iter().all(|(p, d)| p.distance(s.position) < 400.0 && (d.length() - 1.0).abs() < 0.05));
    }
    for l in &cat.landmarks {
        let h = l.regions[0].half_extents;
        assert!(h.min_element() > 0.5 && h.max_element() < 500.0, "landmark {} box {h}", l.id);
    }
    assert!(cat.generic_regions.iter().any(|g| g.kind == GenericRegion::KIND_JUMP));
}
