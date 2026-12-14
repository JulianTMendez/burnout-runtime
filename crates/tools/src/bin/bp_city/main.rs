//! bp-city: redesign the reduced retail city around its untouched roads.
//!
//! `audit`    classifies every kept instance (locked road/structure, movable building, decor, prop) and maps
//!            roads, ground and the kept area.
//! `layout`   plans districts and writes city overrides (`--city-overrides` in bp-viewer).
//! `validate` checks an overrides file against the road baseline and the placement rules.
//! `blend`    turns the hand-edited redesign blend into overrides with custom meshes and rebuilt collision.
//! Workflow: D:\recomp\docs\paradise-city-blender\redesign\README.md.

mod audit;
mod blend;
mod data;
mod districts;
mod layout;
mod validate;
mod raster;

use anyhow::Result;
use clap::{Parser, Subcommand};
use std::path::PathBuf;

#[derive(Parser)]
#[command(name = "bp-city")]
struct Cli {
    /// Game install directory (default: auto-detect)
    #[arg(long)]
    game_dir: Option<PathBuf>,
    /// kept.json from tools/paradise-redesign/blender/dump_kept.py
    #[arg(long)]
    kept: PathBuf,
    /// Output directory
    #[arg(long)]
    out: PathBuf,
    #[command(subcommand)]
    cmd: Cmd,
}

#[derive(Subcommand)]
enum Cmd {
    /// Classify the kept city and write audit/ (JSON and maps)
    Audit,
    /// Audit, then propose districts: districts/ (JSON, map, prop inventory)
    Plan,
    /// Audit, districts, then the layout: city-overrides.json, layout/ (report, map)
    Layout,
    /// Check city-overrides.json (roads unchanged, placements, collision): validation.json
    Validate,
    /// Overrides from the hand-edited blend (export_city.py output): city-overrides.json, city-meshes.bin, blend-report.json
    Blend {
        /// Directory with blend-export.json and blend-meshes.bin
        #[arg(long)]
        export: PathBuf,
        /// The layout's overrides to start from (kept area, props, boundary walls, spawn)
        #[arg(long)]
        base: PathBuf,
    },
}

fn main() -> Result<()> {
    let cli = Cli::parse();
    std::fs::create_dir_all(&cli.out)?;
    let d = data::Data::load(cli.game_dir.as_deref(), &cli.kept)?;
    match cli.cmd {
        Cmd::Audit => {
            let a = audit::run(&d);
            write_audit(&cli.out.join("audit"), &a)?;
        }
        Cmd::Plan => {
            let a = audit::run(&d);
            write_audit(&cli.out.join("audit"), &a)?;
            let map = bp_events::data::starts::DistrictMap::load(d.inst)?;
            let p = districts::run(&a, &map);
            write_plan(&cli.out.join("districts"), &d, &a, &p)?;
        }
        Cmd::Layout => {
            let a = audit::run(&d);
            let map = bp_events::data::starts::DistrictMap::load(d.inst)?;
            let p = districts::run(&a, &map);
            write_plan(&cli.out.join("districts"), &d, &a, &p)?;
            let l = layout::run(&d, &a, &p);
            let dir = cli.out.join("layout");
            std::fs::create_dir_all(&dir)?;
            std::fs::write(cli.out.join("city-overrides.json"), serde_json::to_string(&l.ov)?)?;
            std::fs::write(dir.join("report.json"), serde_json::to_string_pretty(&l.report)?)?;
            layout_picture(&a, &p, &l, &dir.join("layout.png"))?;
        }
        Cmd::Blend { export, base } => {
            let report = blend::run(&d, &export, &base, &cli.out)?;
            std::fs::write(cli.out.join("blend-report.json"), serde_json::to_string_pretty(&report)?)?;
            eprintln!("{}", serde_json::to_string_pretty(&report)?);
        }
        Cmd::Validate => {
            let a = audit::run(&d);
            let ov = bp_world::city::CityOverrides::load(&cli.out.join("city-overrides.json"))?;
            let checks = validate::run(&d, &a, &ov)?;
            let passed = checks.iter().all(|c| c.passed);
            std::fs::write(cli.out.join("validation.json"), serde_json::to_string_pretty(&serde_json::json!({"passed": passed, "checks": checks}))?)?;
            anyhow::ensure!(passed, "validation failed");
        }
    }
    Ok(())
}

fn write_audit(dir: &std::path::Path, a: &audit::Audit) -> Result<()> {
    use std::collections::BTreeMap;
    std::fs::create_dir_all(dir)?;
    let mut by_class: BTreeMap<String, BTreeMap<&str, usize>> = BTreeMap::new();
    let mut by_cat: BTreeMap<&str, BTreeMap<String, usize>> = BTreeMap::new();
    let mut structures: BTreeMap<String, BTreeMap<String, usize>> = BTreeMap::new();
    for r in &a.recs {
        let (class, reason) = a.class_of(r);
        let c = serde_json::to_value(class)?.as_str().unwrap_or("").to_string();
        *by_class.entry(c.clone()).or_default().entry(if reason.is_empty() { "-" } else { reason }).or_default() += 1;
        *by_cat.entry(r.cat).or_default().entry(c).or_default() += 1;
    }
    for g in &a.groups {
        let c = serde_json::to_value(g.class)?.as_str().unwrap_or("").to_string();
        let k = format!("{} {}", c, serde_json::to_value(g.collision)?.as_str().unwrap_or(""));
        *structures.entry(k).or_default().entry(g.cat.to_string()).or_default() += 1;
    }
    let road_cells = a.road.v.iter().filter(|b| *b & audit::ROAD != 0).count();
    let kept_cells = a.kept_mask.v.iter().filter(|b| **b).count();
    let free = a.free();
    let free_cells = free.v.iter().filter(|b| **b).count();
    {
        let mut rgb = vec![255u8; free.w / 2 * (free.h / 2) * 3];
        for j in 0..free.h / 2 * 2 {
            for i in 0..free.w / 2 * 2 {
                let k = j * free.w + i;
                let c = if free.v[k] { [40, 170, 60] } else if a.road.v[k] & audit::ROAD != 0 { [150, 150, 150] } else if a.occupied.v[k] { [70, 70, 90] } else { continue };
                let o = ((j / 2) * (free.w / 2) + i / 2) * 3;
                rgb[o..o + 3].copy_from_slice(&c);
            }
        }
        raster::write_png(&dir.join("free.png"), free.w / 2, free.h / 2, &rgb)?;
    }
    let summary = serde_json::json!({
        "instances": a.recs.len(),
        "by_class": by_class,
        "by_category": by_cat,
        "structures": structures,
        "road_area_km2": road_cells as f32 * audit::CELL * audit::CELL / 1e6,
        "free_land_km2": free_cells as f32 * audit::CELL * audit::CELL / 1e6,
        "kept_area_km2": kept_cells as f32 * a.kept_mask.cell * a.kept_mask.cell / 1e6,
        "raster": {"x0": a.road.x0, "z0": a.road.z0, "cell": a.road.cell, "w": a.road.w, "h": a.road.h},
    });
    std::fs::write(dir.join("summary.json"), serde_json::to_string_pretty(&summary)?)?;
    // Raw rasters (row-major, w x h from summary.raster) for the Blender scripts: road bits, road height, distance to road.
    std::fs::write(dir.join("road.u8"), &a.road.v)?;
    std::fs::write(dir.join("road_y.f32"), a.road_y.v.iter().flat_map(|f| f.to_le_bytes()).collect::<Vec<u8>>())?;
    std::fs::write(dir.join("road_dist.f32"), a.road_dist.v.iter().flat_map(|f| f.to_le_bytes()).collect::<Vec<u8>>())?;
    std::fs::write(dir.join("instances.json"), serde_json::to_string(&a.recs)?)?;
    std::fs::write(dir.join("structures.json"), serde_json::to_string(&a.groups)?)?;
    a.picture(&dir.join("classes.png"))?;
    eprintln!("{}", serde_json::to_string_pretty(&summary)?);
    Ok(())
}

fn write_plan(dir: &std::path::Path, d: &data::Data, a: &audit::Audit, p: &districts::Plan) -> Result<()> {
    use std::collections::BTreeMap;
    std::fs::create_dir_all(dir)?;
    p.picture(a, &dir.join("districts.png"))?;
    // What stands in each district kind today (structures by category and class).
    let mut contents: BTreeMap<String, BTreeMap<String, usize>> = BTreeMap::new();
    for g in &a.groups {
        let c = (glam::Vec2::from(g.foot[0]) + glam::Vec2::from(g.foot[2])) * 0.5;
        let k = p.kind_at(c.x, c.y).map_or("outside".to_string(), |k| k.name().to_string());
        let cls = serde_json::to_value(g.class)?.as_str().unwrap_or("").to_string();
        *contents.entry(k).or_default().entry(format!("{} {}", cls, g.cat)).or_default() += 1;
    }
    // Props in the kept area by type: count and half extents.
    let mut props: BTreeMap<u32, (usize, [f32; 3], Option<String>, u32)> = BTreeMap::new();
    for (i, pl) in d.props.placements.iter().enumerate() {
        if !a.kept_mask.at(pl.matrix[12], pl.matrix[14]).unwrap_or(false) {
            continue;
        }
        let e = props.entry(pl.type_id).or_insert((0, [0.0; 3], pl.model.map(|m| format!("{m:016x}")), i as u32));
        e.0 += 1;
        if let Some(t) = d.props.types.get(&pl.type_id) {
            e.1 = t.half_extents;
        }
    }
    let props: Vec<_> = props.into_iter().map(|(t, (n, e, m, first))| serde_json::json!({"type": t, "count": n, "half_extents": e, "model": m, "example": first})).collect();
    let mut by_kind: BTreeMap<String, f32> = BTreeMap::new();
    for dd in &p.districts {
        *by_kind.entry(dd.kind.name().to_string()).or_default() += dd.area_km2;
    }
    let out = serde_json::json!({
        "cell": districts::CELL,
        "area_by_kind_km2": by_kind,
        "districts": p.districts,
        "contents": contents,
        "props": props,
        "cells": p.stats.v.iter().enumerate().filter_map(|(k, c)| c.map(|c| {
            let ctr = p.stats.centre(k % p.stats.w, k / p.stats.w);
            serde_json::json!({"x": ctr.x, "z": ctr.y, "s": c, "kind": p.kind.v[k]})
        })).collect::<Vec<_>>(),
    });
    std::fs::write(dir.join("districts.json"), serde_json::to_string_pretty(&out)?)?;
    eprintln!("{}", serde_json::to_string_pretty(&serde_json::json!({"area_by_kind_km2": out["area_by_kind_km2"], "districts": p.districts.iter().filter(|x| x.cells >= 8).map(|x| format!("{} ({:.2} km2)", x.name, x.area_km2)).collect::<Vec<_>>()}))?);
    Ok(())
}

/// Districts with what the layout did: added structures black, moved magenta, landmarks red, removed spots white.
fn layout_picture(a: &audit::Audit, p: &districts::Plan, l: &layout::Layout, path: &std::path::Path) -> Result<()> {
    let s = 2usize;
    let r = &a.road;
    let (w, h) = (r.w / s, r.h / s);
    let mut rgb = vec![255u8; w * h * 3];
    for j in 0..h {
        for i in 0..w {
            let (ri, rj) = (i * s, j * s);
            let c = r.centre(ri, rj);
            let k = (j * w + i) * 3;
            let col = if r.get(ri, rj) & audit::ROAD != 0 {
                [130, 130, 130]
            } else if let Some(kind) = p.kind_at(c.x, c.y) {
                let b = kind.colour().map(|v| (v as u16 + 255 * 2) / 3);
                if a.occupied.get(ri, rj) { kind.colour().map(|v| (v as f32 * 0.75) as u8) } else { b.map(|v| v as u8) }
            } else {
                continue;
            };
            rgb[k..k + 3].copy_from_slice(&col);
        }
    }
    let geo = r.geom();
    for (f, _, what) in &l.placed {
        let col = match *what {
            "moved" => [220, 0, 200],
            "landmark" => [255, 0, 0],
            _ => [0, 0, 0],
        };
        geo.convex_cells(f, |i, j| {
            let (i, j) = (i / s, j / s);
            if i < w && j < h {
                let k = (j * w + i) * 3;
                rgb[k..k + 3].copy_from_slice(&col);
            }
        });
    }
    raster::write_png(path, w, h, &rgb)
}
