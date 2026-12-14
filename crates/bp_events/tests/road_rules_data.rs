//! STREETDATA.DAT / AI.DAT / TRIGGERS.DAT road parsing against the retail install (track 5).
//! Skips when the install is missing.
use bp_events::catalog::Catalog;
use bp_events::data::streets;
use bp_events::road_rules::locate_road;
use std::path::Path;

const INSTALL: &str = "D:/Games/Burnout Paradise";

#[test]
fn retail_roads() {
    let root = Path::new(INSTALL);
    if !root.join("STREETDATA.DAT").exists() {
        eprintln!("skipping: no install at {INSTALL}");
        return;
    }
    let inst = assets::Install::open(root).expect("install");
    let roads = streets::load(&inst).expect("roads");
    println!("{} roads", roads.len());
    assert_eq!(roads.len(), streets::DESIGN_ROAD_COUNT);
    for r in roads.iter().take(6) {
        println!(
            "  #{} {:#x} {:?} ({}) par {:.1} s / showtime {}  spans {} limits {}",
            r.index,
            r.id,
            r.name,
            streets::pretty_name(&r.name),
            r.time_target,
            r.showtime_target,
            r.spans.len(),
            r.limits.len()
        );
    }
    assert_eq!(roads[0].name, "AngusWharf_3835");
    assert_eq!(roads[0].id, 0x5da6b);
    assert!((roads[0].time_target - 41.799).abs() < 1e-3);
    assert_eq!(roads[0].showtime_target, 1_500_000);
    assert_eq!(streets::pretty_name(&roads[0].name), "Angus Wharf");
    for r in &roads {
        assert!(!r.spans.is_empty(), "{} has no AI sections", r.name);
        assert!(r.time_target > 0.0 && r.showtime_target > 0, "{} has no par", r.name);
        for end in 0..2u8 {
            assert!(r.limits.iter().any(|l| l.end == end), "{} has no limit region at end {end}", r.name);
        }
    }
    let spans: usize = roads.iter().map(|r| r.spans.len()).sum();
    println!("{spans} road AI sections");

    // Every limit region should sit on its own road or off-road (a junction), never on another
    // road: otherwise the time rule would end the instant it started.
    let cat = Catalog { roads: roads.clone(), ..Default::default() };
    let (mut own, mut none, mut other) = (0, 0, 0);
    for r in &roads {
        for l in &r.limits {
            match locate_road(&cat, l.region.centre + glam::Vec3::Y, None) {
                Some((ri, _)) if roads[ri].index == r.index => own += 1,
                None => none += 1,
                Some((ri, _)) => {
                    other += 1;
                    println!("  limit {:#x} of {} lies on {}", l.id, r.name, roads[ri].name);
                }
            }
        }
    }
    println!("limit regions: {own} on their road, {none} off-road, {other} on another road");
    // A point on a span middle resolves to that road.
    let s = roads[0].spans[roads[0].spans.len() / 2];
    let mid = (s.start + s.end) * 0.5 + glam::Vec3::Y;
    let found = locate_road(&cat, mid, None).map(|(ri, _)| roads[ri].index);
    println!("road 0 mid-span {mid:?} -> {found:?}");
    assert_eq!(found, Some(0));
}
