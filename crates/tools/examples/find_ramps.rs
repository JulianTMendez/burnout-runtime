//! Find drivable ramps in WORLDCOL.BIN: sloped faces (6..40 degrees) whose low edge meets a surface
//! below them. `cargo run -p tools --example find_ramps -- <game dir> [x z radius]`
use bundle::Bundle;
use collision_bp::parse_soup_list;

fn main() -> anyhow::Result<()> {
    let args: Vec<String> = std::env::args().collect();
    let game = std::path::PathBuf::from(args.get(1).cloned().unwrap_or_else(|| r"D:\Games\Burnout Paradise".into()));
    let centre = (args.get(2).map_or(0., |v| v.parse().unwrap()), args.get(3).map_or(0., |v| v.parse().unwrap()));
    let radius: f32 = args.get(4).map_or(1e9, |v| v.parse().unwrap());
    let data = std::fs::read(game.join("WORLDCOL.BIN"))?;
    let b = Bundle::parse(&data)?;
    let mut found = Vec::new();
    let mut world = collision_bp::CollisionWorld::default();
    let lists: Vec<_> = b.entries.iter().filter(|e| e.type_id == 0x43).filter_map(|e| parse_soup_list(&b.block(e, 0).ok()?).ok()).collect();
    for l in &lists {
        world.add_list(l.clone());
    }
    let wedge = args.iter().any(|a| a == "--wedge");
    for l in &lists {
        for s in &l.soups {
            for p in &s.polys {
                let v = |i: u8| glam::Vec3::from(s.vertices[i as usize]);
                let (a, bb, c) = (v(p.v[0]), v(p.v[1]), v(p.v[2]));
                let mut n = (bb - a).cross(c - a);
                let area = n.length() * 0.5 * if p.v3.is_some() { 2. } else { 1. };
                n = n.normalize_or_zero();
                if n.y < 0. { n = -n; }
                let tilt = n.y.clamp(-1., 1.).acos().to_degrees();
                let mid = (a + bb + c) / 3.;
                if !(6.0..=40.0).contains(&tilt) || area < 1.5 || area > 60. { continue; }
                if (mid.x - centre.0).hypot(mid.z - centre.1) > radius { continue; }
                let (lo, hi) = ([a, bb, c].iter().map(|p| p.y).fold(f32::MAX, f32::min), [a, bb, c].iter().map(|p| p.y).fold(f32::MIN, f32::max));
                // climbing direction: horizontal component of the normal points down-slope
                let up_dir = glam::Vec2::new(-n.x, -n.z).normalize_or_zero();
                if wedge {
                    if !(22.0..=40.0).contains(&tilt) || !(0.6..=2.2).contains(&(hi - lo)) { continue; }
                    // a level, clear 60 m run-up ending at the ramp's foot
                    let foot = glam::Vec3::new(mid.x, lo, mid.z) - glam::Vec3::new(up_dir.x, 0., up_dir.y) * 3.;
                    let start = foot - glam::Vec3::new(up_dir.x, 0., up_dir.y) * 60.;
                    let Some(g) = world.raycast([start.x, lo + 3., start.z], [0., -1., 0.], 6.) else { continue };
                    if (g.point[1] - lo).abs() > 0.8 || g.normal[1] < 0.95 { continue; }
                    let eye = [start.x, g.point[1] + 0.7, start.z];
                    if world.raycast(eye, [up_dir.x, 0., up_dir.y], 58.).is_some() { continue; }
                    println!("RUN at={:.1},{:.1} heading={:.1} ramp {:.1} {:.1} {:.1} tilt {:.1} rise {:.2}", start.x, start.z, up_dir.x.atan2(up_dir.y).to_degrees(), mid.x, mid.y, mid.z, tilt, hi - lo);
                }
                found.push((mid, tilt, hi - lo, area, up_dir.x.atan2(up_dir.y).to_degrees(), p.props));
            }
        }
    }
    found.sort_by(|a, b| (a.0.x, a.0.z).partial_cmp(&(b.0.x, b.0.z)).unwrap());
    for (mid, tilt, rise, area, climb, props) in &found {
        println!("{:8.1} {:6.1} {:8.1} tilt {:4.1} rise {:4.2} area {:5.1} climbs-toward {:6.1} props {:#010x}", mid.x, mid.y, mid.z, tilt, rise, area, climb, props);
    }
    eprintln!("{} faces", found.len());
    Ok(())
}
