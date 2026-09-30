//! bp-veh: vehicle handling data from the per-vehicle attribute vaults.

use anyhow::{Context, Result};
use bp_vehicle::{parse_handling, Handling};
use bundle::Bundle;
use clap::{Parser, Subcommand};
use std::path::{Path, PathBuf};

#[derive(Parser)]
#[command(name = "bp-veh")]
struct Cli {
    /// Game install directory
    game_dir: PathBuf,
    #[command(subcommand)]
    cmd: Cmd,
}

#[derive(Subcommand)]
enum Cmd {
    /// Parse every vehicle's vault and print roster statistics
    Survey,
    /// Print one vehicle's handling, e.g. CARBB1GT
    Show { id: String },
}

fn load(game_dir: &Path, id: &str) -> Result<Handling> {
    let path = game_dir.join("VEHICLES").join(format!("VEH_{id}_AT.BIN"));
    let data = std::fs::read(&path).with_context(|| path.display().to_string())?;
    let b = Bundle::parse(&data)?;
    let e = b.entries.iter().find(|e| e.type_id == 0x1c).context("no attribute vault in file")?;
    parse_handling(&b.block(e, 0)?).context("vault did not contain a full handling set")
}

fn ids(game_dir: &Path) -> Vec<String> {
    let mut v: Vec<String> = std::fs::read_dir(game_dir.join("VEHICLES"))
        .into_iter()
        .flatten()
        .flatten()
        .filter_map(|e| e.file_name().to_str().map(str::to_string))
        .filter_map(|n| n.strip_prefix("VEH_").and_then(|n| n.strip_suffix("_AT.BIN")).map(str::to_string))
        .collect();
    v.sort();
    v
}

fn main() -> Result<()> {
    let cli = Cli::parse();
    match cli.cmd {
        Cmd::Survey => {
            let all = ids(&cli.game_dir);
            let (mut ok, mut failed) = (0, 0);
            let mut stats: Vec<(&str, Vec<f32>)> = vec![
                ("mass", vec![]),
                ("engine max_rpm", vec![]),
                ("engine max_torque", vec![]),
                ("engine differential", vec![]),
                ("engine 1st gear", vec![]),
                ("engine top gear", vec![]),
                ("transmission efficiency", vec![]),
                ("max speed", vec![]),
            ];
            let mut bad_gears = 0;
            for id in &all {
                match load(&cli.game_dir, id) {
                    Ok(h) => {
                        ok += 1;
                        let e = &h.engine;
                        // reverse must be negative and forward ratios descending
                        let fwd = &e.gear_ratios[1..];
                        if !(e.gear_ratios[0] < 0.0 && fwd.windows(2).all(|w| w[0] >= w[1] - 1e-4)) {
                            bad_gears += 1;
                        }
                        for (i, v) in [h.mass, e.max_rpm, e.max_torque, e.differential, e.gear_ratios[1], e.gear_ratios[5], e.transmission_efficiency, h.max_speed]
                            .into_iter()
                            .enumerate()
                        {
                            stats[i].1.push(v);
                        }
                    }
                    Err(err) => {
                        failed += 1;
                        eprintln!("{id}: {err:#}");
                    }
                }
            }
            println!("vehicles: {} parsed, {failed} failed; gearboxes not (reverse<0, descending forward): {bad_gears}", ok);
            for (name, mut v) in stats {
                v.sort_by(|a, b| a.total_cmp(b));
                if let (Some(lo), Some(hi)) = (v.first(), v.last()) {
                    println!("  {name:<26} min {lo:>9.3}  median {:>9.3}  max {hi:>9.3}", v[v.len() / 2]);
                }
            }
        }
        Cmd::Show { id } => {
            let h = load(&cli.game_dir, &id)?;
            let e = &h.engine;
            println!("{id}: mass {} kg, max speed {}", h.mass, h.max_speed);
            println!("engine: max torque {} @ fall-off {} rpm, max rpm {}, low-end factor {}, efficiency {}, differential {}", e.max_torque, e.torque_fall_off_rpm, e.max_rpm, e.low_end_torque_factor, e.transmission_efficiency, e.differential);
            println!("  gear ratios (R,1..5): {:?}", e.gear_ratios);
            println!("  gear-up rpm:          {:?}", e.gear_up_rpm);
            println!("  torque scales:        {:?}", e.torque_scales);
            println!("  flywheel inertia {} friction {}, engine braking {}, engine resistance {}, lsdm {}, gear change {}", e.fly_wheel_inertia, e.fly_wheel_friction, e.engine_braking, e.engine_resistance, e.lsdm_gear_up_speed, e.gear_change_time);
            for (title, rec) in [
                ("suspension", &h.suspension),
                ("steering", &h.steering),
                ("drift", &h.drift),
                ("boost", &h.boost),
                ("bodyroll", &h.bodyroll),
                ("collision", &h.collision),
                ("base", &h.base),
            ] {
                println!("-- {title}");
                for (name, v) in rec.iter() {
                    let vals: Vec<String> = v.iter().map(|x| format!("{x}")).collect();
                    println!("   {name:<40} {}", vals.join(", "));
                }
            }
            if let (Some(f), Some(r)) = (h.front_tyre(), h.rear_tyre()) {
                println!("front tyre: {f:?}");
                println!("rear tyre:  {r:?}");
            }
        }
    }
    Ok(())
}
