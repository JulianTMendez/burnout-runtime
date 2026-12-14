//! Checks the `ATTRIBUTES.BIN` reader against the reference dump produced by the Python tools
//! (`pursuit_dump.py` -> `pursuit_tuning.json`). Skipped (passes) when the user's files are absent.
use std::path::Path;

use bp_police::tuning::{PursuitTuning, TuningSource};
use bp_police::types::FormationKind;
use serde_json::Value;

const ATTRIBUTES: &str = r"D:\mw-gc\extracted\ATTRIBUTES.BIN";
const REFERENCE: &str = r"D:\mw-gc\extracted\pursuit_tuning.json";
/// JSON floats are rounded to 4 decimals by the dump script.
const TOLERANCE: f64 = 1e-3;

fn check_f32(heat: u32, name: &str, got: f32, want: &Value) {
    let want = want.as_f64().unwrap_or_else(|| {
        panic!("heat {heat}: reference value for {name} missing or not a number: {want}")
    });
    assert!(
        (f64::from(got) - want).abs() < TOLERANCE,
        "heat {heat}: {name} = {got}, reference {want}"
    );
}

fn formation_name(kind: FormationKind) -> &'static str {
    match kind {
        FormationKind::Pit => "PIT",
        FormationKind::BoxIn => "BOX_IN",
        FormationKind::RollingBlock => "ROLLING_BLOCK",
        FormationKind::Follow => "FOLLOW",
        FormationKind::HeliPursuit => "HELI_PURSUIT",
        FormationKind::Herd => "HERD",
        FormationKind::StaggerFollow => "STAGGER_FOLLOW",
    }
}

fn check_heat(row: &bp_police::tuning::HeatTuning, r: &Value) {
    let heat = row.heat;
    let l = &r["layout"];
    let e = &r["entries"];
    let s = &r["support"];

    // pursuitlevels layout (`_LayoutStruct`).
    check_f32(
        heat,
        "heli_los_distance",
        row.heli_los_distance,
        &l["heliLOSdistance"],
    );
    check_f32(
        heat,
        "roadblock_heli_chance",
        row.roadblock_heli_chance,
        &l["roadblockhelichance"],
    );
    check_f32(
        heat,
        "roadblock_probability",
        row.roadblock_probability,
        &l["roadblockprobability"],
    );
    check_f32(
        heat,
        "search_mode_roadblock_chance",
        row.search_mode_roadblock_chance,
        &l["SearchModeRoadblockChance"],
    );
    check_f32(
        heat,
        "search_mode_roadblock_radius",
        row.search_mode_roadblock_radius,
        &l["SearchModeRoadblockRadius"],
    );
    check_f32(
        heat,
        "heli_fuel_time",
        row.heli_fuel_time,
        &l["HeliFuelTime"],
    );
    check_f32(
        heat,
        "full_engagement_cop_count",
        row.full_engagement_cop_count as f32,
        &l["FullEngagementCopCount"],
    );
    check_f32(
        heat,
        "time_between_heli_active",
        row.time_between_heli_active,
        &l["TimeBetweenHeliActive"],
    );
    check_f32(
        heat,
        "time_per_heat_level",
        row.time_per_heat_level,
        &l["TimePerHeatLevel"],
    );
    check_f32(
        heat,
        "time_between_cop_spawn",
        row.time_between_cop_spawn,
        &l["TimeBetweenCopSpawn"],
    );
    check_f32(
        heat,
        "search_mode_city_mph",
        row.search_mode_city_mph,
        &l["SearchModeCityMPH"],
    );
    check_f32(heat, "evade_timeout", row.evade_timeout, &l["evadetimeout"]);
    check_f32(
        heat,
        "search_mode_hwy_mph",
        row.search_mode_hwy_mph,
        &l["SearchModeHwyMPH"],
    );
    check_f32(
        heat,
        "full_engagement_radius",
        row.full_engagement_radius,
        &l["FullEngagementRadius"],
    );
    check_f32(
        heat,
        "num_cops_to_trigger_backup",
        row.num_cops_to_trigger_backup as f32,
        &l["NumCopsToTriggerBackup"],
    );
    check_f32(
        heat,
        "backup_call_timer",
        row.backup_call_timer,
        &l["BackupCallTimer"],
    );
    check_f32(
        heat,
        "front_los_distance",
        row.front_los_distance,
        &l["frontLOSdistance"],
    );
    check_f32(
        heat,
        "rear_los_distance",
        row.rear_los_distance,
        &l["rearLOSdistance"],
    );
    check_f32(
        heat,
        "time_to_hide_in_zone",
        row.time_to_hide_in_zone,
        &l["TimeToHideInZone"],
    );
    check_f32(
        heat,
        "rep_points_per_minute",
        row.rep_points_per_minute as f32,
        &l["RepPointsPerMinute"],
    );

    // Cop counts (`_Array_cops`).
    let want_cops = l["cops"].as_array().expect("reference cops array");
    assert_eq!(
        row.cops.len(),
        want_cops.len(),
        "heat {heat}: cop record count"
    );
    for (got, want) in row.cops.iter().zip(want_cops) {
        assert_eq!(
            got.kind,
            want["type"].as_str().unwrap(),
            "heat {heat}: cop kind"
        );
        assert_eq!(
            got.count,
            want["count"].as_u64().unwrap() as u32,
            "heat {heat}: {} count",
            got.kind
        );
        assert_eq!(
            got.chance,
            want["chance"].as_u64().unwrap() as u32,
            "heat {heat}: {} chance",
            got.kind
        );
    }

    // pursuitlevels entries (inherited from the collection parent chain).
    check_f32(heat, "bust_speed", row.bust_speed, &e["BustSpeed"]);
    check_f32(
        heat,
        "num_patrol_cars",
        row.num_patrol_cars as f32,
        &e["NumPatrolCars"],
    );
    check_f32(
        heat,
        "boxin_duration",
        row.boxin_duration,
        &e["BoxinDuration"],
    );
    check_f32(
        heat,
        "boxin_tightness",
        row.boxin_tightness,
        &e["BoxinTightness"],
    );
    check_f32(
        heat,
        "rolling_block_duration",
        row.rolling_block_duration,
        &e["RollingBlockDuration"],
    );
    check_f32(
        heat,
        "rolling_block_tightness",
        row.rolling_block_tightness,
        &e["RollingBlockTightness"],
    );
    check_f32(
        heat,
        "roadblock_spike_chance",
        row.roadblock_spike_chance,
        &e["roadblockspikechance"],
    );
    check_f32(
        heat,
        "collapse_speed",
        row.collapse_speed,
        &e["CollapseSpeed"],
    );
    check_f32(
        heat,
        "collapse_inner_radius",
        row.collapse_inner_radius,
        &e["CollapseInnerRadius"],
    );
    check_f32(
        heat,
        "collapse_outer_radius",
        row.collapse_outer_radius,
        &e["CollapseOuterRadius"],
    );
    check_f32(
        heat,
        "collapse_aggression",
        row.collapse_aggression,
        &e["CollapseAggression"],
    );
    check_f32(
        heat,
        "max_cops_collapsing",
        row.max_cops_collapsing as f32,
        &e["MaxCopsCollapsing"],
    );
    check_f32(
        heat,
        "speed_reaction_time",
        row.speed_reaction_time,
        &e["SpeedReactionTime"],
    );
    check_f32(
        heat,
        "time_between_first_four_spawn",
        row.time_between_first_four_spawn,
        &e["TimeBetweenFirstFourSpawn"],
    );
    check_f32(
        heat,
        "stagger_formation_time",
        row.stagger_formation_time,
        &e["StaggerFormationTime"],
    );
    check_f32(
        heat,
        "hidden_zone_time_multiplier",
        row.hidden_zone_time_multiplier,
        &e["HiddenZoneTimeMultiplier"],
    );
    check_f32(
        heat,
        "search_mode_heli_spawn_chance",
        row.search_mode_heli_spawn_chance,
        &e["SearchModeHeliSpawnChance"],
    );
    check_f32(
        heat,
        "destroy_cop_bonus_time",
        row.destroy_cop_bonus_time,
        &e["DestroyCopBonusTime"],
    );
    check_f32(
        heat,
        "meter_dead_zone_busted_distance",
        row.meter_dead_zone_busted_distance,
        &e["MeterDeadZoneBustedDistance"],
    );
    check_f32(
        heat,
        "meter_dead_zone_evade_dist",
        row.meter_dead_zone_evade_dist,
        &e["MeterDeadZoneEvadeDist"],
    );

    // CopFormations: {formation, duration, frequency}.
    let want_forms = e["CopFormations"]
        .as_array()
        .expect("reference CopFormations");
    assert_eq!(
        row.formations.len(),
        want_forms.len(),
        "heat {heat}: formation count"
    );
    for (got, want) in row.formations.iter().zip(want_forms) {
        assert_eq!(
            formation_name(got.kind),
            want["formation"].as_str().unwrap(),
            "heat {heat}: formation kind"
        );
        check_f32(heat, "formation duration", got.duration, &want["duration"]);
        check_f32(
            heat,
            "formation frequency",
            got.frequency,
            &want["frequency"],
        );
    }

    // pursuitsupport row.
    check_f32(
        heat,
        "minimum_support_delay",
        row.minimum_support_delay,
        &s["MinimumSupportDelay"],
    );
    let want_heavy = s["HeavySupportOptions"]
        .as_array()
        .expect("reference HeavySupportOptions");
    assert_eq!(
        row.heavy_support.len(),
        want_heavy.len(),
        "heat {heat}: heavy support count"
    );
    for (got, want) in row.heavy_support.iter().zip(want_heavy) {
        let w = want.as_array().unwrap();
        assert_eq!(
            got.strategy as u64,
            w[0].as_u64().unwrap(),
            "heat {heat}: heavy strategy"
        );
        assert_eq!(
            got.chance as u64,
            w[1].as_u64().unwrap(),
            "heat {heat}: heavy chance"
        );
        check_f32(heat, "heavy duration", got.duration, &w[2]);
        assert_eq!(
            got.chance_big_suv as u64,
            w[3].as_u64().unwrap(),
            "heat {heat}: heavy chance_big_suv"
        );
    }
}

#[test]
fn retail_attributes_match_reference_dump() {
    let bin = Path::new(ATTRIBUTES);
    let json = Path::new(REFERENCE);
    if !bin.exists() || !json.exists() {
        eprintln!("skipping retail tuning test: {ATTRIBUTES} or {REFERENCE} not present");
        return;
    }

    let tuning = PursuitTuning::load_attributes(bin).expect("ATTRIBUTES.BIN parses");
    let reference: Value =
        serde_json::from_str(&std::fs::read_to_string(json).expect("reference readable"))
            .expect("reference is JSON");

    assert_eq!(tuning.heats.len(), 10);
    match &tuning.source {
        TuningSource::Retail { sha1 } => {
            assert_eq!(
                sha1, "1571492dad5ab7493bd45639dfb38729925a52a1",
                "sha1 of ATTRIBUTES.BIN"
            );
        }
        TuningSource::Design => panic!("retail load reported a design source"),
    }
    for row in &tuning.heats {
        let r = &reference["heat"][row.heat.to_string()];
        assert!(!r.is_null(), "reference has no heat {}", row.heat);
        check_heat(row, r);
    }

    // Highlights called out in the brief.
    let h1 = tuning.heat(1);
    assert_eq!(h1.cops.len(), 1);
    assert_eq!(
        (
            h1.cops[0].kind.as_str(),
            h1.cops[0].count,
            h1.cops[0].chance
        ),
        ("copmidsize", 4, 100)
    );
    assert_eq!(h1.evade_timeout, 20.0);
    assert_eq!(h1.bust_speed, 9.0);
    let h5 = tuning.heat(5);
    assert_eq!(h5.cops[0].kind, "copsporthench");
    assert_eq!((h5.cops[0].count, h5.cops[0].chance), (10, 50));
    assert_eq!(h5.cops[1].kind, "copheli");
    assert_eq!((h5.cops[1].count, h5.cops[1].chance), (1, 60));
    assert_eq!(h5.evade_timeout, 120.0);
    assert_eq!(h5.bust_speed, 25.0);
    assert_eq!(h5.roadblock_spike_chance, 80.0);
}
