//! Headless export of reusable retail world models (buildings, trees, street furniture) into a
//! Burnout World Editor library package, for the Aster Bay district generator.
//!
//! Every *complete* (non stand-in) world instance is considered. Models are captured in their own
//! model space (the generator re-places them), so placement tilt/scale only goes into metadata
//! (`placements_upright`: up axis within 3 degrees, scale within 5%). A model qualifies when its bounding sphere is between
//! 1.5 m and 400 m (above 150 m it is a merged block of buildings, road and terrain that the generator splits)
//! LOD0 is captured with its native material (shader, constants, texture
//! slots) and textures, exactly as the editor already captures retail road modules. The generator
//! classifies the captured geometry itself; nothing here decides what is a building.
use super::*;
use std::path::Path;

pub(super) fn run(inst: &'static Install, out: &Path) -> Result<()> {
    if std::env::var_os("BWE_LIBRARY_PROPS").is_some() {
        return run_props(inst, out);
    }
    let started = std::time::Instant::now();
    let world = WorldIndex::build(inst)?;
    // model -> (count, upright, example placement)
    let mut usage: HashMap<u64, (u32, bool, u32, [f32; 16])> = HashMap::new();
    for ins in &world.instances {
        if ins.stand_in_for.is_some() {
            continue;
        }
        let m = Mat4::from_cols_array(&ins.matrix);
        let up = m.y_axis.truncate();
        // Upright enough to re-place with a yaw: up axis within 3 degrees of vertical, near-unit scale.
        let upright = up.normalize_or_zero().dot(Vec3::Y) > 3f32.to_radians().cos()
            && (ins.scale - 1.0).abs() < 0.05
            && (up.length() - 1.0).abs() < 0.05;
        let e = usage
            .entry(ins.model)
            .or_insert((0, true, ins.file, ins.matrix));
        e.0 += 1;
        e.1 &= upright;
    }
    tracing::info!(
        "retail library: {} unique models in {} complete instances",
        usage.len(),
        usage.values().map(|u| u.0).sum::<u32>()
    );
    world_editor::begin(out)?;
    let mut loader = ModelLoader::new(inst);
    loader.hide_white = true;
    let mut catalog = Vec::new();
    let mut rejected = Vec::new();
    let mut ids: Vec<_> = usage.keys().copied().collect();
    ids.sort_unstable();
    let (mut skipped, mut captured) = (0usize, 0usize);
    for id in ids {
        let (count, upright, file, matrix) = usage[&id];
        let Some(model) = loader.load(id, file, 0) else {
            skipped += 1;
            continue;
        };
        let r = model.sphere[3];
        if !(1.5..=400.0).contains(&r) || model.meshes.is_empty() {
            skipped += 1;
            rejected.push(serde_json::json!({"model": format!("{id:#x}"), "reason": "size", "sphere": model.sphere, "placements": count, "example_matrix": matrix, "meshes": model.meshes.len()}));
            for (key, t) in loader.take_new_textures() {
                world_editor::capture_texture(key, t.width, t.height, &t.rgba)?;
            }
            continue;
        }
        let mut datas = Vec::new();
        let mut natives = Vec::new();
        let mut shaders = Vec::new();
        for m in &model.meshes {
            let mut data = Streamer::to_mesh_data(m, None);
            data.material = mesh_material(m, false);
            natives.push(retail_roads::NativeMaterial {
                shader: m.shader,
                constants: m.constants.clone(),
                slots: m.slots.to_vec(),
            });
            shaders.push(m.shader);
            datas.push(data);
        }
        for (key, t) in loader.take_new_textures() {
            world_editor::capture_texture(key, t.width, t.height, &t.rgba)?;
        }
        let pairs: Vec<_> = datas
            .iter()
            .zip(natives.iter())
            .map(|(d, n)| (d, Some(n)))
            .collect();
        let asset = format!("retail-{id:016x}");
        world_editor::capture(
            &asset,
            &pairs,
            &[],
            Vec3::ZERO,
            serde_json::json!({
            "category": "Props", "district": "world", "source": "retail world model", "retail_model": format!("{id:#x}"),
            "placements": count, "placements_upright": upright, "example_matrix": matrix, "lod_count": model.lod_count, "lod_distances": model.lod_distances,
            "shaders": shaders, "sphere": model.sphere}),
            true,
        )?;
        catalog.push(serde_json::json!({"asset": asset, "model": format!("{id:#x}"), "placements": count, "sphere": model.sphere}));
        captured += 1;
        if captured % 250 == 0 {
            tracing::info!(
                "retail library: {captured} captured, {skipped} skipped, {:.0} s",
                started.elapsed().as_secs_f32()
            );
        }
    }
    world_editor::finish_library(
        out,
        serde_json::json!({"models": catalog, "rejected": rejected}),
    )?;
    tracing::info!(
        "retail library: {captured} models captured ({skipped} skipped) in {:.0} s -> {}",
        started.elapsed().as_secs_f32(),
        out.display()
    );
    Ok(())
}

/// `BWE_LIBRARY_PROPS=1`: capture the retail *prop* models instead (signals, signs, hydrants, benches ...),
/// one asset per (prop type, model), main model and part models, in prop model space, tagged with the type's
/// physics size so the generator can identify and re-place them.
fn run_props(inst: &'static Install, out: &Path) -> Result<()> {
    let catalog = bp_world::props::PropCatalog::load(inst)?;
    world_editor::begin(out)?;
    let mut loader = ModelLoader::new(inst);
    loader.hide_white = true;
    let mut seen = HashSet::new();
    let mut listed = Vec::new();
    for p in &catalog.placements {
        let Some(t) = catalog.types.get(&p.type_id) else {
            continue;
        };
        let mut models: Vec<(Option<usize>, u64)> =
            p.model.map(|m| (None, m)).into_iter().collect();
        models.extend(
            p.part_models
                .iter()
                .enumerate()
                .filter_map(|(i, m)| m.map(|m| (Some(i), m))),
        );
        for (part, id) in models {
            if !seen.insert((p.type_id, part, id)) {
                continue;
            }
            let Some(model) = loader.load(id, p.file, 0) else {
                continue;
            };
            if model.meshes.is_empty() {
                continue;
            }
            let mut datas = Vec::new();
            let mut natives = Vec::new();
            for m in &model.meshes {
                let mut data = Streamer::to_mesh_data(m, None);
                data.material = mesh_material(m, false);
                natives.push(retail_roads::NativeMaterial {
                    shader: m.shader,
                    constants: m.constants.clone(),
                    slots: m.slots.to_vec(),
                });
                datas.push(data);
            }
            for (key, tex) in loader.take_new_textures() {
                world_editor::capture_texture(key, tex.width, tex.height, &tex.rgba)?;
            }
            let pairs: Vec<_> = datas
                .iter()
                .zip(natives.iter())
                .map(|(d, n)| (d, Some(n)))
                .collect();
            let asset = match part {
                None => format!("prop-{}-{id:016x}", p.type_id),
                Some(i) => format!("prop-{}-part{i}-{id:016x}", p.type_id),
            };
            let placements = catalog
                .placements
                .iter()
                .filter(|q| q.type_id == p.type_id)
                .count();
            world_editor::capture(
                &asset,
                &pairs,
                &[],
                Vec3::ZERO,
                serde_json::json!({
                "category": "Props", "district": "world", "source": "retail prop model", "retail_model": format!("{id:#x}"),
                "prop_type": p.type_id, "prop_part": part, "placements": placements, "example_matrix": p.matrix.to_vec(),
                "half_extents": t.half_extents, "bounds_center": t.bounds_center, "mass": t.mass, "sphere": model.sphere}),
                true,
            )?;
            listed.push(serde_json::json!({"asset": asset, "prop_type": p.type_id, "part": part, "model": format!("{id:#x}"), "placements": placements}));
        }
    }
    let n = listed.len();
    world_editor::finish_library(out, serde_json::json!({"models": listed}))?;
    tracing::info!(
        "retail prop library: {n} prop models captured -> {}",
        out.display()
    );
    Ok(())
}
