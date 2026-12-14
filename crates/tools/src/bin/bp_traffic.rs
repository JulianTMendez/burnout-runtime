//! Inspect traffic data from the user's installed game; never writes game assets.
use anyhow::Result;
use clap::Parser;
use glam::Vec3;
#[derive(Parser)]
struct Cli {
    #[arg(long, default_value = "D:/Games/Burnout Paradise")]
    game_dir: std::path::PathBuf,
    /// Report the nearest decoded lane to x,y,z.
    #[arg(long, value_delimiter = ',', allow_hyphen_values = true, num_args = 3)]
    at: Option<Vec<f32>>,
    /// Exercise every lane segment, generating hull and traffic graphics reference.
    #[arg(long)]
    verify: bool,
    /// Compare authored and spawned parked-car origins against the collision road.
    #[arg(long)]
    verify_parked: bool,
    /// Exercise source single-section kinematics at 60 Hz; no AI/physical contacts.
    #[arg(long)]
    motion_steps: Option<u32>,
    /// Optional per-vehicle motion CSV, requires --motion-steps.
    #[arg(long, requires = "motion_steps")]
    motion_csv: Option<std::path::PathBuf>,
    /// Expand the motion verifier to all hulls, instead of the local simulation box.
    #[arg(long, requires = "motion_steps")]
    motion_all_hulls: bool,
    /// Follow junction links rather than stopping at each section boundary.
    #[arg(long, requires = "motion_steps")]
    live_motion: bool,
}
fn main() -> Result<()> {
    let cli = Cli::parse();
    let inst = assets::Install::open(&cli.game_dir)?;
    let d = bp_traffic::TrafficData::load(&inst)?;
    println!("traffic v{}: {} hulls, {} sections, {} rungs, {} flows, {} vehicle types, {} assets, {} traits, {} PVS cells",d.version,d.hulls.len(),d.hulls.iter().map(|h|h.sections.len()).sum::<usize>(),d.hulls.iter().map(|h|h.rungs.len()).sum::<usize>(),d.flows.len(),d.vehicle_types.len(),d.assets.len(),d.traits.len(),d.pvs.cells.len());
    for (i, &id) in d.assets.iter().enumerate() {
        println!("asset {i}: {} ({id:#018x})", bp_vehicle::decode_id(id));
    }
    if cli.verify_parked {
        let file = inst
            .file_index("WORLDCOL.BIN")
            .ok_or_else(|| anyhow::anyhow!("WORLDCOL.BIN missing"))?;
        let mut ground = collision_bp::CollisionWorld::default();
        for id in inst.ids_of_type(file, 0x43)? {
            let data = inst.load(id, Some(file))?;
            ground.add_list(collision_bp::parse_soup_list(&data.main)?);
        }
        let mut raw_gaps = vec![];
        let mut spawned_gaps = vec![];
        for parked in d.hulls.iter().flat_map(|h| &h.parked) {
            let raw = parked.matrix.w_axis.truncate();
            let up = parked.matrix.y_axis.truncate();
            if let Some(hit) = ground.raycast((raw + up * 0.1).to_array(), (-up).to_array(), 10.) {
                if Vec3::from(hit.normal).dot(up).abs() < 0.5 {
                    continue;
                }
                let point = Vec3::from(hit.point);
                raw_gaps.push((raw - point).dot(up));
                spawned_gaps.push((parked.spawn_matrix().w_axis.truncate() - point).dot(up));
            }
        }
        anyhow::ensure!(
            !raw_gaps.is_empty(),
            "no parked records above a collision surface"
        );
        raw_gaps.sort_by(f32::total_cmp);
        spawned_gaps.sort_by(f32::total_cmp);
        let i = raw_gaps.len() / 2;
        println!("parked road verification: {} records; median authored gap {:.4} m; median spawn gap {:.4} m",raw_gaps.len(),raw_gaps[i],spawned_gaps[i]);
        anyhow::ensure!(
            spawned_gaps[i].abs() < 0.15,
            "parked median spawn height differs from road"
        );
    }
    if cli.verify {
        let mut segments = 0;
        let mut requests = 0;
        let mut parts = 0;
        let mut parked_requests = 0;
        for (hi, h) in d.hulls.iter().enumerate() {
            for s in &h.sections {
                for i in 0..s.segments() {
                    let frame = s.sample(h, i as f32 + 0.5)?;
                    anyhow::ensure!(frame.matrix().is_finite(), "non-finite lane frame");
                    segments += 1;
                }
            }
            let mut random = bp_traffic::random::Random::new(hi as u64);
            let policy = bp_traffic::spawn::Policy {
                amount_scale: 1.,
                big_vehicle_percent: 100,
                showtime: false,
                debug_flow_override: None,
            };
            let spawns = d.fill_driving_hull(hi as u16, &mut random, policy)?;
            for spawn in &spawns {
                let (h, s) = d.lane(spawn.lane).unwrap();
                s.sample(h, spawn.parameter)?;
            }
            requests += spawns.len();
            let parked = d.fill_parked_hull(
                hi as u16,
                &mut random,
                policy,
                bp_traffic::spawn::ParkedPolicy {
                    allow_divergent: false,
                    camera: Vec3::ZERO,
                },
            )?;
            parked_requests += parked.len();
            for spawn in parked {
                anyhow::ensure!(
                    h.parked[spawn.record as usize].matrix.is_finite(),
                    "non-finite parked matrix"
                );
            }
        }
        for &asset in &d.assets {
            parts += bp_traffic::graphics::parts(&inst, asset)?.len();
        }
        println!("verified {segments} lane segments, {requests} driving spawn requests, {parked_requests} parked spawn requests, {} traffic graphics assets, {parts} model placements",d.assets.len());
    }
    if let Some(steps) = cli.motion_steps {
        let centre = cli.at.as_ref().map_or(Vec3::new(2040., 20., -1060.), |p| {
            Vec3::new(p[0], p[1], p[2])
        });
        let mut probes = Vec::new();
        let hulls = if cli.motion_all_hulls {
            (0..d.hulls.len() as u16).collect()
        } else {
            d.pvs.hulls_for_box(centre, 195.)
        };
        for &hull in &hulls {
            let mut random = bp_traffic::random::Random::new(0x5452414646494300 | hull as u64);
            let policy = bp_traffic::spawn::Policy {
                amount_scale: 1.,
                big_vehicle_percent: 100,
                showtime: false,
                debug_flow_override: None,
            };
            for spawn in d.fill_driving_hull(hull, &mut random, policy)? {
                let ty = d.vehicle_types[spawn.vehicle_type as usize];
                if ty.flags != 0 && ty.trailer_flow != 0xffff {
                    continue;
                }
                let geometry =
                    bp_traffic::motion::Geometry::load(&inst, d.assets[ty.asset as usize])?;
                probes.push(bp_traffic::motion::LaneProbe::new(
                    &d,
                    spawn.lane,
                    spawn.parameter,
                    geometry,
                )?);
            }
        }
        anyhow::ensure!(
            !probes.is_empty(),
            "no driving requests in selected simulation box"
        );
        use std::io::Write;
        let mut out = cli
            .motion_csv
            .as_ref()
            .map(std::fs::File::create)
            .transpose()?;
        if let Some(out) = &mut out {
            writeln!(out,"tick,vehicle,hull,section,param,px,py,pz,vx,vy,vz,steering,roll,wheel_rotation,ended")?;
        }
        for tick in 1..=steps {
            for (index, probe) in probes.iter_mut().enumerate() {
                if cli.live_motion {
                    let (_, s) = d.lane(probe.lane).unwrap();
                    probe.step_live(
                        &d,
                        1. / 60.,
                        bp_traffic::avoidance::Decision::normal(s.speed),
                        &hulls,
                    )?;
                } else {
                    probe.step(&d, 1. / 60.)?;
                }
                anyhow::ensure!(
                    probe.vehicle.velocity.is_finite(),
                    "non-finite traffic velocity"
                );
                if let Some(out) = &mut out {
                    let p = probe.vehicle.matrix.w_axis;
                    let v = probe.vehicle.velocity;
                    let a = probe.vehicle.angles;
                    writeln!(
                        out,
                        "{tick},{index},{},{},{},{},{},{},{},{},{},{},{},{},{}",
                        probe.lane.hull,
                        probe.lane.section,
                        probe.parameter,
                        p.x,
                        p.y,
                        p.z,
                        v.x,
                        v.y,
                        v.z,
                        a.z,
                        a.y,
                        a.w,
                        probe.ended
                    )?;
                }
            }
        }
        println!(
            "junction transitions: {}",
            probes.iter().map(|p| p.transitions).sum::<u64>()
        );
        let moved = probes.iter().filter(|p| p.travelled > 0.1).count();
        anyhow::ensure!(steps == 0 || moved > 0, "no traffic probe moved");
        println!("motion verified: {} vehicles, {steps} ticks at 60 Hz, {moved} moved, {} stopped at section ends; total travel {:.3} m",probes.len(),probes.iter().filter(|p|p.ended).count(),probes.iter().map(|p|p.travelled).sum::<f32>());
    }
    if let Some(p) = cli.at {
        let pos = Vec3::new(p[0], p[1], p[2]);
        println!("PVS {:?}", d.pvs.hulls_at(pos));
        let mut placements = Vec::new();
        println!("offline sim-box hulls {:?}", d.pvs.hulls_for_box(pos, 195.));
        for hull in d.pvs.hulls_for_box(pos, 195.) {
            let mut random = bp_traffic::random::Random::new(0x5452414646494300 | hull as u64);
            let policy = bp_traffic::spawn::Policy {
                amount_scale: 1.,
                big_vehicle_percent: 100,
                showtime: false,
                debug_flow_override: None,
            };
            for spawn in d.fill_driving_hull(hull, &mut random, policy)? {
                let ty = d.vehicle_types[spawn.vehicle_type as usize];
                if ty.flags != 0 && ty.trailer_flow != 0xffff {
                    continue;
                }
                let (h, s) = d.lane(spawn.lane).unwrap();
                let frame = s.sample(h, spawn.parameter)?;
                placements.push((
                    pos.distance_squared(frame.position),
                    frame,
                    bp_vehicle::decode_id(d.assets[ty.asset as usize]),
                ));
            }
        }
        placements.sort_by(|a, b| a.0.total_cmp(&b.0));
        for (distance, frame, name) in placements.into_iter().take(3) {
            println!("preview {name} distance {:.2}: {frame:?}", distance.sqrt());
        }
        if let Some((id, param, dist)) = bp_traffic::lane::nearest(&d, pos, 1000.) {
            let (h, s) = d.lane(id).unwrap();
            println!(
                "lane {id:?}, param {param}, distance {dist}, speed {}, frame {:?}",
                s.speed,
                s.sample(h, param)?
            );
        }
    }
    Ok(())
}
