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
