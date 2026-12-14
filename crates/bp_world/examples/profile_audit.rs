use bp_world::authored::{RoadNetwork, BuildStats, BuildOptions, roads};
fn main() -> anyhow::Result<()> {
    let path=std::env::args().nth(1).expect("map path");
    let mut n:RoadNetwork=serde_json::from_slice(&std::fs::read(path)?)?;
    let mut chunks=std::collections::BTreeMap::new();
    let mut stats=BuildStats::default();
    roads::build(&mut n,BuildOptions::default(),&mut chunks,&mut stats)?;
    if let Ok(path)=std::env::var("BP_ASTER_COMPILED_PROFILE") {
        std::fs::write(path,serde_json::to_vec(&serde_json::json!({"network":n,"frames":roads::road_side_frames(&n)}))?)?;
    }
    println!("{}",serde_json::to_string(&stats)?);
    Ok(())
}
