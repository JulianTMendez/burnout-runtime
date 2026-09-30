//! bp-def: decode and summarise a vehicle's streamed deformation spec (type 0x1001C).

use anyhow::{Context, Result};
use bp_deform::DeformationSpec;
use bundle::Bundle;
use clap::Parser;
use std::path::PathBuf;

#[derive(Parser)]
#[command(name = "bp-def")]
struct Cli {
    /// A VEH_*_AT.BIN bundle
    file: PathBuf,
    /// Print every record, not just the summary
    #[arg(long)]
    full: bool,
}

fn main() -> Result<()> {
    let cli = Cli::parse();
    let data = std::fs::read(&cli.file).with_context(|| cli.file.display().to_string())?;
    let b = Bundle::parse(&data)?;
    let e = b.entries.iter().find(|e| e.type_id == 0x1001c).context("no deformation spec (type 0x1001c) in this bundle")?;
    let s = DeformationSpec::parse(&b.block(e, 0)?)?;
    println!("version {}  sensors {}  tag points {}  driven points {}  ik parts {}  glass panes {}", s.version, s.sensors.len(), s.tags.len(), s.driven.len(), s.parts.len(), s.glass.len());
    println!(
        "locators: generic {}  camera {}  light {}   handling body dims {:?}   mesh offset {:?}   COM offset {:?}",
        s.generic_locators.len(),
        s.camera_locators.len(),
        s.light_locators.len(),
        s.handling_body_dimensions,
        s.mesh_offset,
        s.com_offset
    );
    println!("car_to_handling {:?}", s.car_to_handling);
    for (i, p) in s.parts.iter().enumerate() {
        println!(
            "part {i:2}: type {:3} mesh {:3} driven {}+{} tags {}+{} joints {}{}",
            p.part_type,
            p.mesh_id,
            p.first_driven,
            p.num_driven,
            p.first_tag,
            p.num_tags,
            p.joints.len(),
            p.joints.first().map_or(String::new(), |j| format!(" ({:?}, max angle {:.2}, detach {:.1})", j.kind, j.max_angle, j.detach_threshold))
        );
    }
    {
        use bp_deform::solve::{AbsorptionSet, DeformState, Impulse};
        let st = DeformState::new(std::sync::Arc::new(s.clone()));
        let tag_err = s.tags.iter().enumerate().map(|(i, t)| {
            let p = st.tag_position(i);
            (0..3).map(|k| (p[k] - t.initial_position[k]).abs()).fold(0.0f32, f32::max)
        });
        let drv_err = s.driven.iter().enumerate().map(|(i, d)| {
            let p = st.driven_position(i);
            (0..3).map(|k| (p[k] - d.initial_position[k]).abs()).fold(0.0f32, f32::max)
        });
        println!("solver rest check: tag error max {:.4}, driven error max {:.4}, skin rows {}", tag_err.fold(0.0, f32::max), drv_err.fold(0.0, f32::max), st.skin_rows());
        let mut st = st;
        // frontal hit at 20 m/s on the sensor furthest forward, crashing
        let front = (0..s.sensors.len()).max_by(|&a, &b| s.sensors[a].offset[2].total_cmp(&s.sensors[b].offset[2])).unwrap_or(0);
        let imp = Impulse { local: [0.0, 0.0, -1360.0 * 20.0 * 0.6], inv_inertia: 1.5 / 1360.0, speed: 20.0, dt: 1.0 / 60.0, set: AbsorptionSet::PlayerExtremeCrash, crashing: true };
        for _ in 0..12 {
            st.apply_impulse(front, &imp);
        }
        st.update();
        let moved: Vec<usize> = (0..s.sensors.len()).filter(|&i| st.sensor_displacement(i).iter().any(|x| x.abs() > 1e-4)).collect();
        println!("frontal hit on sensor {front}: moved sensors {moved:?}, max displacement {:.3} m, chain overruns {}", st.max_displacement(), st.chain_overruns);
        let offs = st.skin_offsets();
        let big = offs.iter().enumerate().filter(|(_, o)| o.iter().any(|x| x.abs() > 0.02)).count();
        println!("skin rows displaced > 2 cm: {big} of {}", offs.len());
    }
    if std::env::var_os("BP_PARTS").is_some() {
        for (i, p) in s.parts.iter().enumerate() {
            println!("part {i} mesh {} gfx {:?}", p.mesh_id, p.graphics_transform[3]);
            println!("   bbox orient {:?}", p.bbox.orientation);
            for (k, sp) in p.bbox.points.iter().enumerate() {
                println!("   bp{k}: {:?} w {:?} bones {:?}", sp.vertex, sp.weights, sp.bones);
            }
            for j in &p.joints {
                println!("   joint {:?}", j);
            }
            if i > 3 { break; }
        }
    }
    if cli.full {
        for (i, x) in s.sensors.iter().enumerate() {
            println!("sensor {i:2}: {x:?}");
        }
        for (i, x) in s.tags.iter().enumerate() {
            println!("tag {i:3}: {x:?}");
        }
        for (i, x) in s.driven.iter().enumerate() {
            println!("driven {i:3}: {x:?}");
        }
        for (i, x) in s.glass.iter().enumerate() {
            println!("glass {i}: {x:?}");
        }
    }
    Ok(())
}
