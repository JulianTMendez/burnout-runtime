//! Dump the retail prop catalog (types with sizes, placement counts, sample models and positions) as JSON.
//! `cargo run --release -p viewer --example dump_props -- <game dir> <out.json>`
fn main() -> anyhow::Result<()> {
    let args: Vec<String> = std::env::args().collect();
    let inst = assets::Install::open(std::path::Path::new(&args[1]))?;
    let cat = bp_world::props::PropCatalog::load(&inst)?;
    let mut types = serde_json::Map::new();
    for (id, t) in &cat.types {
        let places: Vec<_> = cat.placements.iter().filter(|p| p.type_id == *id).collect();
        let models: std::collections::BTreeSet<String> = places
            .iter()
            .filter_map(|p| p.model.map(|m| format!("{m:#x}")))
            .collect();
        let samples: Vec<_> = places.iter().take(40).map(|p| serde_json::json!({"pos":[p.matrix[12],p.matrix[13],p.matrix[14]],"matrix":p.matrix.to_vec(),"model":p.model.map(|m|format!("{m:#x}")),"file":p.file})).collect();
        types.insert(id.to_string(), serde_json::json!({"half_extents":t.half_extents,"bounds_center":t.bounds_center,"mass":t.mass,"radius":t.radius,"parts":t.parts.len(),
            "smash":t.smash_threshold,"joint":t.joint_type,"count":places.len(),"models":models,"samples":samples}));
    }
    std::fs::write(
        &args[2],
        serde_json::to_vec_pretty(&serde_json::Value::Object(types))?,
    )?;
    println!(
        "{} types, {} placements",
        cat.types.len(),
        cat.placements.len()
    );
    Ok(())
}
