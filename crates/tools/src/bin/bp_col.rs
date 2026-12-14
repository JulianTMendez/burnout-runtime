//! bp-col: inspect world collision (WORLDCOL.BIN) and run ray queries.

use anyhow::{Context, Result};
use bundle::Bundle;
use clap::{Parser, Subcommand};
use collision_bp::{parse_soup_list, CollisionWorld};
use std::{collections::BTreeMap, path::PathBuf};

#[derive(Parser)]
#[command(name = "bp-col")]
struct Cli {
    /// Game install directory
    game_dir: PathBuf,
    #[command(subcommand)]
    cmd: Cmd,
}

#[derive(Subcommand)]
enum Cmd {
    /// Parse every polygon-soup list and report totals and sanity checks
    Stats,
    /// Cast a ray: origin xyz, direction xyz, max distance
    Ray {
        #[arg(allow_hyphen_values = true)]
        ox: f32,
        #[arg(allow_hyphen_values = true)]
        oy: f32,
        #[arg(allow_hyphen_values = true)]
        oz: f32,
        #[arg(allow_hyphen_values = true)]
        dx: f32,
        #[arg(allow_hyphen_values = true)]
        dy: f32,
        #[arg(allow_hyphen_values = true)]
        dz: f32,
        #[arg(default_value_t = 1000.0)]
        max: f32,
    },
}

fn load(game_dir: &std::path::Path) -> Result<(Vec<collision_bp::SoupList>, usize)> {
    let path = game_dir.join("WORLDCOL.BIN");
    let data = std::fs::read(&path).with_context(|| path.display().to_string())?;
    let b = Bundle::parse(&data)?;
    let mut lists = Vec::new();
    let mut failed = 0;
    for e in b.entries.iter().filter(|e| e.type_id == 0x43) {
        match parse_soup_list(&b.block(e, 0)?) {
            Ok(l) => lists.push(l),
            Err(err) => {
                failed += 1;
                eprintln!("list {:#x}: {err}", e.id);
            }
        }
    }
    Ok((lists, failed))
}

fn main() -> Result<()> {
    let cli = Cli::parse();
    let (lists, failed) = load(&cli.game_dir)?;
    match cli.cmd {
        Cmd::Stats => {
            let (mut soups, mut polys, mut quads, mut empty_soups) = (0usize, 0usize, 0usize, 0usize);
            let (mut verts, mut outside_verts) = (0usize, 0usize);
            let mut props: BTreeMap<u32, usize> = BTreeMap::new();
            let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
            for l in &lists {
                for s in &l.soups {
                    soups += 1;
                    if s.polys.is_empty() {
                        empty_soups += 1;
                    }
                    for p in &s.polys {
                        polys += 1;
                        quads += p.v3.is_some() as usize;
                        *props.entry(p.props).or_default() += 1;
                    }
                    for v in &s.vertices {
                        verts += 1;
                        // vertices should lie inside the list's world AABB (0.5 m tolerance)
                        if (0..3).any(|k| v[k] < l.min[k] - 0.5 || v[k] > l.max[k] + 0.5) {
                            outside_verts += 1;
                        }
                        for k in 0..3 {
                            lo[k] = lo[k].min(v[k]);
                            hi[k] = hi[k].max(v[k]);
                        }
                    }
                }
            }
            println!("lists parsed: {} (failed {failed}), soups {soups} ({empty_soups} with no polygons)", lists.len());
            println!("polygons {polys} ({quads} quads, {} triangles), vertices {verts}", polys - quads);
            println!("vertices outside their list AABB (+0.5 m): {outside_verts}");
            println!("world extent x {:.0}..{:.0}  y {:.0}..{:.0}  z {:.0}..{:.0}", lo[0], hi[0], lo[1], hi[1], lo[2], hi[2]);
            // Which bytes of the properties word / tail vary? (helps find the surface id)
            let mut per_byte: Vec<BTreeMap<u8, usize>> = vec![BTreeMap::new(); 8];
            for l in &lists {
                for s in &l.soups {
                    for p in &s.polys {
                        for k in 0..4 {
                            *per_byte[k].entry(p.props.to_le_bytes()[k]).or_default() += 1;
                            *per_byte[4 + k].entry(p.tail[k]).or_default() += 1;
                        }
                    }
                }
            }
            for (k, m) in per_byte.iter().enumerate() {
                let mut v: Vec<_> = m.iter().collect();
                v.sort_by(|a, b| b.1.cmp(a.1));
                let name = if k < 4 { format!("props byte {k}") } else { format!("tail byte {}", k - 4) };
                let top: Vec<String> = v.iter().take(6).map(|(b, n)| format!("{b:02x}:{n}")).collect();
                println!("{name}: {} distinct; top {}", m.len(), top.join(" "));
            }
            // candidate positions of the 6-bit surface id (tag >> 4 & 0x3F) in the two halves of the record's words
            let mut hyp: Vec<(&str, BTreeMap<u32, usize>)> = vec![("props>>4 (low half)", BTreeMap::new()), ("props>>20 (high half)", BTreeMap::new()), ("tail u16 lo >>4", BTreeMap::new()), ("tail u16 hi >>4", BTreeMap::new())];
            for l in &lists {
                for s in &l.soups {
                    for p in &s.polys {
                        let t = u32::from_le_bytes(p.tail);
                        *hyp[0].1.entry((p.props >> 4) & 0x3F).or_default() += 1;
                        *hyp[1].1.entry((p.props >> 20) & 0x3F).or_default() += 1;
                        *hyp[2].1.entry((t >> 4) & 0x3F).or_default() += 1;
                        *hyp[3].1.entry((t >> 20) & 0x3F).or_default() += 1;
                    }
                }
            }
            for (name, m) in &hyp {
                let mut v: Vec<_> = m.iter().collect();
                v.sort_by(|a, b| b.1.cmp(a.1));
                let top: Vec<String> = v.iter().take(10).map(|(b, n)| format!("{b}:{n}")).collect();
                println!("surface id as {name}: {} distinct; top {}", m.len(), top.join(" "));
            }
            let mut top: Vec<_> = props.iter().collect();
            top.sort_by(|a, b| b.1.cmp(a.1));
            println!("distinct props words: {}; top:", props.len());
            for (p, n) in top.iter().take(12) {
                println!("  {p:#010x}  x{n}");
            }
        }
        Cmd::Ray { ox, oy, oz, dx, dy, dz, max } => {
            let mut w = CollisionWorld::default();
            for l in lists {
                w.add_list(l);
            }
            println!("world: {} soups, {} triangles", w.soup_count(), w.triangle_count());
            match w.raycast([ox, oy, oz], [dx, dy, dz], max) {
                Some(h) => println!(
                    "hit t={:.3} point=({:.2}, {:.2}, {:.2}) normal=({:.3}, {:.3}, {:.3}) props={:#010x} tail={:02x?}",
                    h.t, h.point[0], h.point[1], h.point[2], h.normal[0], h.normal[1], h.normal[2], h.props, h.tail
                ),
                None => println!("no hit"),
            }
        }
    }
    Ok(())
}
