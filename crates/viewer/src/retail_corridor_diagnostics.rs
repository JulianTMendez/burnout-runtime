// Test-only triangle ownership evidence. Uses the same CollisionWorld ray test as driving.
fn triangle_evidence(
    q: Vec3,
    tri: [[f32; 3]; 3],
    props: u32,
    tail: [u8; 4],
) -> Option<serde_json::Value> {
    let lo = tri
        .iter()
        .copied()
        .map(Vec3::from)
        .fold(Vec3::splat(f32::INFINITY), Vec3::min);
    let hi = tri
        .iter()
        .copied()
        .map(Vec3::from)
        .fold(Vec3::splat(f32::NEG_INFINITY), Vec3::max);
    if q.x < lo.x - 0.002
        || q.x > hi.x + 0.002
        || q.z < lo.z - 0.002
        || q.z > hi.z + 0.002
        || lo.y > q.y + 0.8
        || hi.y < q.y - 0.8
    {
        return None;
    }
    let mut soups = Vec::new();
    soup_emit(&mut soups, tri, props, tail);
    for s in &mut soups {
        (s.min, s.max) = bounds(&s.vertices);
    }
    let mut cw = CollisionWorld::default();
    cw.add_list(SoupList {
        min: lo.to_array(),
        max: hi.to_array(),
        soups,
    });
    let hit = cw.raycast((q + Vec3::Y * 0.8).to_array(), [0., -1., 0.], 1.6)?;
    Some(
        serde_json::json!({"point":hit.point,"normal":hit.normal,"props":props,"tail":tail,"triangle":tri}),
    )
}

fn trace_collision_ownership(
    path: &Path,
    kit: &RetailCorridors,
    world: &CompiledWorld,
    full: &CollisionWorld,
    report: &serde_json::Value,
) {
    if std::env::var_os("BP_ASTER_TRACE_OWNERS").is_none() {
        return;
    }
    let before: serde_json::Value = serde_json::from_slice(
        &std::fs::read(
            path.parent()
                .unwrap()
                .parent()
                .unwrap()
                .join("baseline/native-corridor-collision-audit.json"),
        )
        .unwrap(),
    )
    .unwrap();
    let mut targets = Vec::new();
    for (i, a) in [
        [6798.735352, 22.925402, 6453.192383],
        [6798.589355, 22.926720, 6454.712891],
        [6801.197266, 23.665051, 6453.412109],
        [6801.048340, 23.664255, 6454.965332],
    ]
    .into_iter()
    .enumerate()
    {
        targets.push((format!("hidden_wheel_{i}"), Vec3::from(a)));
    }

    for (i, p) in before["render_height_outliers"]
        .as_array()
        .unwrap()
        .iter()
        .enumerate()
    {
        targets.push((
            format!("baseline_outlier_{i}"),
            Vec3::from(serde_json::from_value::<[f32; 3]>(p["position_m"].clone()).unwrap()),
        ));
    }
    for (i, p) in report["reserved_connector_steps"]
        .as_array()
        .unwrap()
        .iter()
        .enumerate()
    {
        for (j, q) in p["probe_positions"].as_array().unwrap().iter().enumerate() {
            targets.push((
                format!("reserved_step_{i}_{j}"),
                Vec3::from(serde_json::from_value::<[f32; 3]>(q.clone()).unwrap()),
            ));
        }
    }
    let repair_probes = path.with_file_name("repair-owner-probes.json");
    if repair_probes.is_file() {
        let probes: serde_json::Value = serde_json::from_slice(&std::fs::read(repair_probes).unwrap()).unwrap();
        for p in probes.as_array().unwrap() {
            targets.push((p["label"].as_str().unwrap().to_owned(),
                Vec3::from(serde_json::from_value::<[f32;3]>(p["position"].clone()).unwrap())));
        }
    }
    let original = bp_world::authored::load_and_compile(path, Default::default()).unwrap();
    let inventory: serde_json::Value = serde_json::from_slice(
        &std::fs::read(path.with_file_name("native-module-inventory.json")).unwrap(),
    )
    .unwrap();
    let frames = bp_world::authored::roads::road_side_frames(&world.network);
    let guides = world
        .network
        .edges
        .iter()
        .enumerate()
        .map(|(i, e)| Guide::new(&e.polyline_m, Some(&frames[i])))
        .collect::<Vec<_>>();
    let mut module_bins: HashMap<(i32,i32), Vec<&serde_json::Value>> = HashMap::new();
    for m in inventory.as_array().unwrap() {
        let a=Vec3::from(serde_json::from_value::<[f32;3]>(m["entrance"]["position_m"].clone()).unwrap());
        let b=Vec3::from(serde_json::from_value::<[f32;3]>(m["exit"]["position_m"].clone()).unwrap());
        let radius=m["native_full_width_m"].as_f64().unwrap() as f32+a.distance(b)+2.;
        for x in ((a.x-radius)/64.).floor() as i32..=((a.x+radius)/64.).floor() as i32 {
            for z in ((a.z-radius)/64.).floor() as i32..=((a.z+radius)/64.).floor() as i32 {
                module_bins.entry((x,z)).or_default().push(m);
            }
        }
    }
    let mut output = Vec::new();
    for (label, q) in targets {
        let mut authored = Vec::new();
        for chunk in &original.chunks {
            if (chunk.key[0]-(q.x/512.).floor() as i32).abs()>1 || (chunk.key[1]-(q.z/512.).floor() as i32).abs()>1 { continue; }
            for (mi, g) in chunk.meshes.iter().enumerate() {
                if !g.collidable {
                    continue;
                }
                for t in g.indices.chunks_exact(3) {
                    let tri = [
                        g.vertices[t[0] as usize].position,
                        g.vertices[t[1] as usize].position,
                        g.vertices[t[2] as usize].position,
                    ];
                    if let Some(mut h) = triangle_evidence(q, tri, g.props, [0; 4]) {
                        h["chunk"] = serde_json::json!(chunk.key);
                        h["mesh"] = mi.into();
                        h["texture"] = serde_json::json!(g.texture);
                        h["color"] = serde_json::json!(g.vertices[t[0] as usize].color);
                        authored.push(h);
                    }
                }
            }
        }
        let mut native = Vec::new();
        for m in module_bins.get(&((q.x/64.).floor() as i32,(q.z/64.).floor() as i32)).into_iter().flatten() {
            let a = Vec3::from(
                serde_json::from_value::<[f32; 3]>(m["entrance"]["position_m"].clone()).unwrap(),
            );
            let b = Vec3::from(
                serde_json::from_value::<[f32; 3]>(m["exit"]["position_m"].clone()).unwrap(),
            );
            let radius = m["native_full_width_m"].as_f64().unwrap() as f32 + a.distance(b) + 2.;
            if Vec2::new(q.x - a.x, q.z - a.z).length() > radius {
                continue;
            }
            let piece = kit
                .pieces
                .iter()
                .position(|p| p.name == m["source_asset"].as_str().unwrap())
                .unwrap();
            let s = Strip {
                edge: m["edge"].as_u64().unwrap() as usize,
                piece,
                start: m["entrance"]["station_m"].as_f64().unwrap() as f32,
                end: m["exit"]["station_m"].as_f64().unwrap() as f32,
                scale: m["width_scale"].as_f64().unwrap() as f32,
            };
            let p = &kit.pieces[piece];
            for (si, soup) in p.soups.iter().enumerate() {
                for (pi, poly) in soup.polys.iter().enumerate() {
                    let src = poly.v.map(|i| soup.vertices[i as usize]);
                    if world.network.edges[s.edge].structure == "surface"
                        && world.network.edges[s.edge].road_type == "highway"
                        && src.iter().all(|v| v[1] < -0.35)
                    {
                        continue;
                    }
                    let tri =
                        src.map(|v| guides[s.edge].place(Vec3::from(v), &s, p.length).to_array());
                    if let Some(mut h) = triangle_evidence(q, tri, poly.props, poly.tail) {
                        h["module"] = m["id"].clone();
                        h["edge"] = m["edge"].clone();
                        h["road"] = m["road"].clone();
                        h["source"] = m["source_asset"].clone();
                        h["source_triangle"] = serde_json::json!(src);
                        h["source_soup"] = si.into();
                        h["source_poly"] = pi.into();
                        native.push(h);
                    }
                }
            }
        }
        let mut aggregate = Vec::new();
        for (id, s) in full.soups_in([q.x - 0.01, q.z - 0.01], [q.x + 0.01, q.z + 0.01]) {
            for (pi, p) in s.polys.iter().enumerate() {
                let tri = p.v.map(|i| s.vertices[i as usize]);
                if let Some(mut h) = triangle_evidence(q, tri, p.props, p.tail) {
                    h["soup"] = id.into();
                    h["poly"] = pi.into();
                    aggregate.push(h);
                }
                if let Some(i) = p.v3 {
                    let tri = [
                        s.vertices[p.v[1] as usize],
                        s.vertices[i as usize],
                        s.vertices[p.v[2] as usize],
                    ];
                    if let Some(mut h) = triangle_evidence(q, tri, p.props, p.tail) {
                        h["soup"] = id.into();
                        h["poly"] = pi.into();
                        aggregate.push(h);
                    }
                }
            }
        }
        for hits in [&mut authored, &mut native, &mut aggregate] {
            hits.sort_by(|a, b| {
                b["point"][1]
                    .as_f64()
                    .unwrap()
                    .total_cmp(&a["point"][1].as_f64().unwrap())
            });
            hits.truncate(20);
        }
        output.push(serde_json::json!({"label":label,"position":q.to_array(),"authored_before":authored,"native_modules":native,"full_world":aggregate}));
    }
    std::fs::write(
        path.with_file_name("collision-owner-evidence.json"),
        serde_json::to_vec_pretty(&output).unwrap(),
    )
    .unwrap();
}

// Insert into retail_corridor_diagnostics.rs (test-only include). Call
// trace_thin_authored_owner(Path::new(&path), &world); once immediately after load_and_compile,
// before RetailRoadKit::load or RetailCorridors::load. Pass that pristine world directly.
fn trace_thin_authored_owner(path: &Path, pristine: &CompiledWorld) {
    if std::env::var_os("BP_ASTER_FULL_NETWORK").is_none() {
        return;
    }
    let target = [
        Vec3::new(10403.974609375, 32.63039779663086, 5725.04150390625),
        Vec3::new(10403.9755859375, 32.630401611328125, 5725.04150390625),
        Vec3::new(10403.974609375, 31.348560333251953, 5725.04150390625),
    ];
    let centre = (target[0] + target[1] + target[2]) / 3.;
    let mut exact = Vec::new();
    let mut nearby = Vec::new();
    for chunk in &pristine.chunks {
        if centre.x < chunk.bounds_min[0] - 2.
            || centre.x > chunk.bounds_max[0] + 2.
            || centre.z < chunk.bounds_min[2] - 2.
            || centre.z > chunk.bounds_max[2] + 2.
        {
            continue;
        }
        for (mesh, g) in chunk.meshes.iter().enumerate() {
            if !g.collidable {
                continue;
            }
            for (poly, indices) in g.indices.chunks_exact(3).enumerate() {
                let tri = [
                    g.vertices[indices[0] as usize].position,
                    g.vertices[indices[1] as usize].position,
                    g.vertices[indices[2] as usize].position,
                ]
                .map(Vec3::from);
                let lo = tri[0].min(tri[1]).min(tri[2]);
                let hi = tri[0].max(tri[1]).max(tri[2]);
                if centre.x < lo.x - 1.
                    || centre.x > hi.x + 1.
                    || centre.z < lo.z - 1.
                    || centre.z > hi.z + 1.
                    || centre.y < lo.y - 2.
                    || centre.y > hi.y + 2.
                {
                    continue;
                }
                let cross = (tri[1] - tri[0]).cross(tri[2] - tri[0]);
                let longest = tri[0]
                    .distance(tri[1])
                    .max(tri[1].distance(tri[2]))
                    .max(tri[2].distance(tri[0]));
                let mut used = [false; 3];
                let same = target.iter().all(|p| {
                    if let Some(i) = (0..3).find(|&i| !used[i] && p.distance(tri[i]) < 0.0001) {
                        used[i] = true;
                        true
                    } else {
                        false
                    }
                });
                let data = serde_json::json!({"chunk":chunk.key,"mesh":mesh,"poly":poly,
                    "texture":g.texture,"props":g.props,"color":g.vertices[indices[0] as usize].color,
                    "triangle":tri.map(|v|v.to_array()),"normal":cross.normalize_or_zero().to_array(),
                    "minimum_altitude_m":cross.length()/longest.max(0.000001),
                    "exact_vertex_match":same,
                    "owner_classification":if g.texture.is_some() {"authored_road_or_shoulder"}
                        else if g.vertices[indices[0] as usize].color == [183,179,158,255] {"authored_barrier"}
                        else {"authored_terrain_or_structure"}});
                if same {
                    exact.push(data.clone());
                }
                if nearby.len() < 150 {
                    nearby.push(data);
                }
            }
        }
    }
    let report = serde_json::json!({"target_triangle":target.map(|v|v.to_array()),
        "target_minimum_altitude_m":(target[1]-target[0]).cross(target[2]-target[0]).length()
            /target[0].distance(target[1]).max(target[1].distance(target[2])).max(target[2].distance(target[0])),
        "pristine_authored_exact_matches":exact,"nearby_pristine_authored_triangles":nearby,
        "note":"Pristine compiler output before native/junction crop. Exact match proves a source-generated authored face; no exact match does not prove native ownership, because source polygons may be clipped subsequently."});
    std::fs::write(
        path.with_file_name("thin-authored-owner.json"),
        serde_json::to_vec_pretty(&report).unwrap(),
    )
    .unwrap();
}
