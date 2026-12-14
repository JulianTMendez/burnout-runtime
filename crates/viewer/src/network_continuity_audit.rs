// Optional complete graph sweep: static geometry evidence, never a driving result.
fn audit_complete_network(
    path: &Path,
    world: &CompiledWorld,
    kit: &RetailCorridors,
    full: &CollisionWorld,
) {
    if std::env::var_os("BP_ASTER_FULL_NETWORK").is_none() {
        return;
    }
    std::fs::write(path.with_file_name("compiled-network.json"), serde_json::to_vec_pretty(&world.network).unwrap()).unwrap();
    let mut authored_before=0usize;let mut authored_after=0usize;
    for geometry in world.chunks.iter().flat_map(|c|&c.meshes) {
        authored_before+=geometry.vertices.len()*std::mem::size_of::<Vertex>();
        authored_after+=crate::aster_bay::geometry_mesh(geometry).vertices.len()*std::mem::size_of::<Vertex>();
    }
    let native:serde_json::Value=serde_json::from_slice(&std::fs::read(path.with_file_name("native-corridor-placements.json")).unwrap()).unwrap();
    std::fs::write(path.with_file_name("render-memory-audit.json"),serde_json::to_vec_pretty(&serde_json::json!({
        "method":"Actual native batches plus retained authored render geometry, using the renderer's attribute-preserving indexing",
        "native_vertex_bytes":native["native_vertex_bytes"],"native_saved_vertex_bytes":native["saved_vertex_bytes"],
        "authored_vertex_bytes_before":authored_before,"authored_vertex_bytes_after":authored_after,
        "authored_saved_vertex_bytes":authored_before-authored_after,
        "total_saved_vertex_bytes":native["saved_vertex_bytes"].as_u64().unwrap()+(authored_before-authored_after) as u64
    })).unwrap()).unwrap();
    let frames = bp_world::authored::roads::road_side_frames(&world.network);
    let inventory: serde_json::Value = serde_json::from_slice(
        &std::fs::read(path.with_file_name("native-module-inventory.json")).unwrap(),
    )
    .unwrap();
    let mut edge_results = Vec::new();
    let mut issues = Vec::new();
    let mut samples = 0usize;
    let mut counts = BTreeMap::<&str, usize>::new();
    let mut add = |kind: &'static str,
                   edge: usize,
                   station: f32,
                   lateral: f32,
                   p: Vec3,
                   detail: serde_json::Value| {
        *counts.entry(kind).or_default() += 1;
        if issues.len() < 2000 {
            issues.push(serde_json::json!({"kind":kind,"module_ids":inventory.as_array().unwrap().iter().filter(|m|m["edge"].as_u64()==Some(edge as u64) && m["entrance"]["station_m"].as_f64().unwrap()<=station as f64+0.11 && m["exit"]["station_m"].as_f64().unwrap()>=station as f64-0.11).map(|m|m["id"].clone()).collect::<Vec<_>>(),"authored_segment_id":format!("authored-edge-{edge}"),"edge":edge,"road":world.network.edges[edge].road_id,"station_m":station,"lateral_fraction":lateral,"position_m":p.to_array(),"detail":detail}));
        }
    };
    for (edge, e) in world.network.edges.iter().enumerate() {
        let guide = Guide::new(&e.polyline_m, Some(&frames[edge]));
        let total = *guide.stations.last().unwrap();
        let mut stations = guide.stations.clone();
        let modules = inventory
            .as_array()
            .unwrap()
            .iter()
            .filter(|m| m["edge"].as_u64() == Some(edge as u64))
            .collect::<Vec<_>>();
        for m in &modules {
            for endpoint in ["entrance", "exit"] {
                stations.push(m[endpoint]["station_m"].as_f64().unwrap() as f32);
            }
        }
        stations.sort_by(f32::total_cmp);
        stations.dedup_by(|a, b| (*a - *b).abs() < 0.02);
        let mut edge_probes = 0;
        let mut missing = 0;
        let mut steps = 0;
        let mut normals = 0;
        for (i, &station) in stations.iter().enumerate() {
            for lateral in [-0.45, -0.25, 0., 0.25, 0.45] {
                let mut hits = Vec::new();
                for sign in [-1., 1.] {
                    let at = (station + sign * 0.1).clamp(0., total);
                    let (centre, side) = guide.sample(at);
                    let p = centre + side * (e.width_m * lateral);
                    samples += 1;
                    edge_probes += 1;
                    if let Some(h) =
                        full.raycast((p + Vec3::Y * 0.8).to_array(), [0., -1., 0.], 1.6)
                    {
                        hits.push((p, h));
                    } else {
                        // Diagnostic only: retain the failed short-ray result and issue count.
                        let elevated =
                            full.raycast((p + Vec3::Y * 3.).to_array(), [0., -1., 0.], 6.);
                        let elevated_hit = elevated.map(|h| serde_json::json!({
                            "position_m":h.point,"normal":h.normal,"props":h.props,"tail":h.tail,
                            "guide_residual_m":h.point[1]-p.y,
                            "above_original_ray_origin":h.point[1]>p.y+0.8,
                            "classification":if h.point[1]>p.y+0.8 {"surface_above_short_ray_origin"} else {"surface_outside_short_ray_or_numerical_miss"}
                        }));
                        missing += 1;
                        add(
                            "missing_surface",
                            edge,
                            station,
                            lateral,
                            p,
                            serde_json::json!({
                                "direction":sign,"short_ray_origin_m":(p+Vec3::Y*0.8).to_array(),
                                "elevated_diagnostic_origin_m":(p+Vec3::Y*3.).to_array(),
                                "elevated_diagnostic_hit":elevated_hit,
                                "note":"An elevated hit is evidence only; the original missing-surface issue remains. No geometry or suspension behavior changed."
                            }),
                        );
                    }
                }
                if hits.len() == 2 {
                    let delta =
                        (hits[1].1.point[1] - hits[0].1.point[1]) - (hits[1].0.y - hits[0].0.y);
                    if delta.abs() > 0.05 {
                        steps += 1;
                        add(
                            "surface_step",
                            edge,
                            station,
                            lateral,
                            (hits[0].0 + hits[1].0) * 0.5,
                            serde_json::json!({"residual_step_m":delta.abs(),"points":[hits[0].1.point,hits[1].1.point],"normals":[hits[0].1.normal,hits[1].1.normal]}),
                        );
                    }
                    let angle = Vec3::from(hits[0].1.normal)
                        .dot(Vec3::from(hits[1].1.normal))
                        .clamp(-1., 1.)
                        .acos()
                        .to_degrees();
                    if angle > 10. {
                        normals += 1;
                        add(
                            "normal_crease",
                            edge,
                            station,
                            lateral,
                            (hits[0].0 + hits[1].0) * 0.5,
                            serde_json::json!({"angle_deg":angle,"normals":[hits[0].1.normal,hits[1].1.normal]}),
                        );
                    }
                    // Coarse body-envelope check, not a vehicle configuration certification.
                    if i % 8 == 0 && lateral == 0. {
                        let centre = Vec3::from(hits[0].1.point) + Vec3::Y * 1.2;
                        for c in full.sphere_contacts(centre.to_array(), 0.65, 8) {
                            if c.normal[1].abs() < 0.8 {
                                add(
                                    "body_envelope_obstacle",
                                    edge,
                                    station,
                                    lateral,
                                    centre,
                                    serde_json::json!({"point":c.point,"normal":c.normal,"depth_m":c.depth,"triangle":c.tri}),
                                );
                                break;
                            }
                        }
                    }
                }
            }
        }
        edge_results.push(serde_json::json!({"edge":edge,"road":e.road_id,"structure":e.structure,"native_modules":modules.len(),"stations":stations.len(),"surface_rays":edge_probes,"missing":missing,"step_pairs":steps,"normal_crease_pairs":normals}));
    }
    let report = serde_json::json!({"method":"Every graph edge: all authored polyline vertices plus every accepted native entrance/exit; five lateral tracks; 10cm forward/backward ray pairs. Direction-symmetric static geometry checks, not simulated driving. Normals reported as returned by suspension's double-sided ray query. Coarse centreline body sphere every eighth station.","edges":world.network.edges.len(),"nodes":world.network.nodes.len(),"modules":inventory.as_array().unwrap().len(),"rays":samples,"native_cells":kit.cells.len(),"collision_triangles":full.triangle_count(),"issue_counts":counts,"issues":issues,"issue_records_truncated":issues.len()==2000,"edge_results":edge_results});
    std::fs::write(
        path.with_file_name("complete-network-continuity.json"),
        serde_json::to_vec_pretty(&report).unwrap(),
    )
    .unwrap();
}
