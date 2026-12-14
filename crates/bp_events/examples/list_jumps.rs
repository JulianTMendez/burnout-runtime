//! Print the super-jump (kind 7) and ramp (kind 31) generic regions: `cargo run -p bp_events --example list_jumps -- <game dir>`.
use bp_events::catalog::GenericRegion;

fn main() {
    let root = std::env::args().nth(1).unwrap_or_else(|| r"D:\Games\Burnout Paradise".into());
    let inst = assets::Install::open(std::path::Path::new(&root)).expect("install");
    let (catalog, _) = bp_events::data::load_catalog(&inst).expect("catalog");
    for g in catalog.generic_regions.iter().filter(|g| g.kind == GenericRegion::KIND_JUMP || g.kind == GenericRegion::KIND_RAMP) {
        let r = &g.region;
        let fwd = r.rotation * glam::Vec3::Z;
        println!("kind {:2} id {:>10} centre {:8.1} {:6.1} {:8.1} half {:5.1} {:5.1} {:5.1} heading {:6.1}", g.kind, g.id, r.centre.x, r.centre.y, r.centre.z, r.half_extents.x, r.half_extents.y, r.half_extents.z, fwd.x.atan2(fwd.z).to_degrees());
    }
}
