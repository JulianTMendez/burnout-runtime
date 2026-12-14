//! Automated driving evidence. Route progress comes only from simulated vehicle motion.
use super::*;
use bp_world::authored::RoadNetwork;
use std::path::Path;
use vehicle_sim::any_car::DriverInput;

pub(super) fn route(net: &RoadNetwork, from: &str, to: &str) -> Result<Vec<Vec3>> {
    let anchor = |district: &str| -> Result<usize> {
        let label = net
            .districts
            .as_array()
            .and_then(|a| a.iter().find(|d| d["id"] == district))
            .and_then(|d| d["label_xz_km"].as_array())
            .context("district label missing")?;
        let target = Vec3::new(
            label[0].as_f64().unwrap() as f32 * 1000.,
            0.,
            label[1].as_f64().unwrap() as f32 * 1000.,
        );
        net.edges
            .iter()
            .filter(|e| e.district == district && !e.shortcut)
            .flat_map(|e| [e.from_node, e.to_node])
            .min_by(|a, b| {
                let distance = |id: usize| {
                    let p = Vec3::from(net.nodes[id].position_m);
                    Vec3::new(p.x, 0., p.z).distance_squared(target)
                };
                distance(*a).total_cmp(&distance(*b))
            })
            .context("no district node")
    };
    let (start, end) = (anchor(from)?, anchor(to)?);
    let mut distances = vec![f32::INFINITY; net.nodes.len()];
    let mut visited = vec![false; net.nodes.len()];
    let mut parents = vec![None; net.nodes.len()];
    distances[start] = 0.;
    for _ in 0..net.nodes.len() {
        let Some(u) = (0..net.nodes.len())
            .filter(|i| !visited[*i])
            .min_by(|a, b| distances[*a].total_cmp(&distances[*b]))
        else {
            break;
        };
        if u == end || !distances[u].is_finite() {
            break;
        }
        visited[u] = true;
        for (i, e) in net.edges.iter().enumerate().filter(|(_, e)| !e.shortcut) {
            let v = if e.from_node == u {
                e.to_node
            } else if e.to_node == u && e.bidirectional {
                e.from_node
            } else {
                continue;
            };
            let cost = e
                .polyline_m
                .windows(2)
                .map(|p| Vec3::from(p[0]).distance(Vec3::from(p[1])))
                .sum::<f32>()
                / (e.design_speed_kmh.max(30.) / 3.6);
            let candidate = distances[u] + cost;
            if candidate < distances[v] {
                distances[v] = candidate;
                parents[v] = Some((u, i));
            }
        }
    }
    anyhow::ensure!(distances[end].is_finite(), "disconnected test route");
    let mut edges = Vec::new();
    let mut node = end;
    while node != start {
        let (prev, edge) = parents[node].context("route predecessor")?;
        edges.push((edge, prev));
        node = prev;
    }
    edges.reverse();
    let mut points: Vec<Vec3> = Vec::new();
    for (id, prev) in edges {
        let e = &net.edges[id];
        let mut p = e
            .polyline_m
            .iter()
            .copied()
            .map(Vec3::from)
            .collect::<Vec<_>>();
        if prev != e.from_node {
            p.reverse();
        }
        for v in p {
            if points.last().is_none_or(|q| q.distance(v) > 0.5) {
                points.push(v);
            }
        }
    }
    Ok(points)
}

pub(super) fn run(app: &mut App, report: &Path) -> Result<()> {
    let network = match &app.content {
        Content::Authored(w) => w.network().clone(),
        _ => anyhow::bail!("playtest requires authored world"),
    };
    let cases = [
        ("lantern", "crown"),
        ("crown", "redstone"),
        ("redstone", "ironwake"),
        ("ironwake", "meridian"),
        ("meridian", "sunglass"),
        ("sunglass", "orchard"),
        ("orchard", "fern"),
        ("fern", "lantern"),
        ("crown", "meridian"),
    ];
    let seconds = app.cli.aster_playtest_seconds.max(9.);
    let ticks = (seconds / cases.len() as f32 * SIM_HZ as f32) as usize;
    let started = std::time::Instant::now();
    let mut results = Vec::new();
    let car = app.drop.as_mut().context("driving car missing")?;
    anyhow::ensure!(
        car.sim.is_faithful(),
        "playtest requires existing faithful simulation"
    );
    for (from, to) in cases {
        let points = route(&network, from, to)?;
        anyhow::ensure!(points.len() > 1, "route too short");
        let forward = (points[1] - points[0]).normalize();
        let up = car
            .ground
            .raycast((points[0] + Vec3::Y * 0.8).to_array(), [0., -1., 0.], 2.)
            .map_or(Vec3::Y, |h| Vec3::from(h.normal));
        car.drive_trail.clear();
        car.debris.clear();
        car.trace.clear();
        // Each journey starts with a repaired car; damage from an earlier test
        // must not alter the next district's handling/contact sensors.
        car.reset_after_crash(&mut app.runtime);
        car.sim
            .faithful_mut()
            .unwrap()
            .place_on_road(points[0], up, forward, 0.);
        let initial_crashes = car.sim.faithful().unwrap().crash.count;
        let initial_recoveries = car.authored_recoveries;
        let mut cursor: usize = 0;
        let mut distance = 0.;
        let mut peak = 0_f32;
        let mut offroad = 0;
        let mut max_error = 0_f32;
        let mut no_ground = 0;
        let mut previous = car.sim.pos();
        let mut ran = 0;
        let mut pose_jumps = 0;
        let route_length = points.windows(2).map(|p| p[0].distance(p[1])).sum::<f32>();
        // Anticipate braking before a junction rather than reacting after reaching it.
        let mut limits = vec![50_f32; points.len()];
        for i in 1..points.len() - 1 {
            let a = points[i] - points[i - 1];
            let b = points[i + 1] - points[i];
            let turn = a
                .normalize_or(Vec3::Z)
                .dot(b.normalize_or(Vec3::Z))
                .clamp(-1., 1.)
                .acos();
            if turn > 0.005 {
                let radius = (a.length() + b.length()) / (2. * turn);
                limits[i] = (4. * radius).sqrt().clamp(6., 50.);
            }
        }
        for i in (0..points.len() - 1).rev() {
            limits[i] = limits[i].min(
                (limits[i + 1] * limits[i + 1] + 8. * points[i].distance(points[i + 1])).sqrt(),
            );
        }
        for tick in 0..ticks {
            let pos = car.sim.pos();
            let speed = car.sim.lin_vel().length();
            // Search only adjacent route segments; never skip ahead to a nearby stacked road.
            let mut nearest = (cursor, f32::INFINITY, 0_f32);
            for i in cursor.saturating_sub(2)..(cursor + 16).min(points.len() - 1) {
                let delta = points[i + 1] - points[i];
                let t =
                    ((pos - points[i]).dot(delta) / delta.length_squared().max(0.01)).clamp(0., 1.);
                let error = pos.distance(points[i] + delta * t);
                if error < nearest.1 {
                    nearest = (i, error, t);
                }
            }
            cursor = cursor.max(nearest.0);
            let mut look = cursor;
            let mut remaining = (speed * 0.35 + 4.).clamp(5., 25.);
            while look + 1 < points.len() && remaining > 0. {
                remaining -= points[look].distance(points[look + 1]);
                look += 1;
            }
            let aim = (points[look] - pos).normalize_or(forward);
            let local = car.sim.rot().inverse() * aim;
            let angle = local.x.atan2(local.z);
            // Faithful Car wheel target is -controls.steering (car.rs), verified against live simulation.
            let steer = (-angle * 2.4).clamp(-0.9, 0.9);
            let ahead = (look + 5).min(points.len() - 1);
            let a = (points[look] - points[cursor]).normalize_or(aim);
            let b = (points[ahead] - points[look]).normalize_or(a);
            let corner = a.dot(b).clamp(-1., 1.).acos();
            let target =
                limits[cursor].min((50. / (1. + corner * 2. + angle.abs())).clamp(6., 50.));
            car.sim.set_input(DriverInput {
                throttle: if speed < target { 0.8 } else { 0. },
                brake: if speed > target + 2. { 0.5 } else { 0. },
                steer,
                handbrake: false,
                boost: false,
            });
            car.step(1, &mut app.runtime, None)?;
            let p = car.sim.pos();
            let travelled = p.distance(previous);
            // Existing recovery can replace a pose. Never count that displacement as driving.
            if travelled <= speed.max(car.sim.lin_vel().length()) / SIM_HZ as f32 + 2. {
                distance += travelled;
            } else {
                pose_jumps += 1;
            }
            previous = p;
            peak = peak.max(speed);
            max_error = max_error.max(nearest.1);
            if nearest.1 > 12. {
                offroad += 1;
            }
            if car
                .ground
                .raycast(p.to_array(), [0., -1., 0.], 5.)
                .is_none()
            {
                no_ground += 1;
            }
            ran = tick + 1;
            if tick % 600 == 0 {
                car.trace.clear();
            }
            if cursor + 2 >= points.len() && p.distance(*points.last().unwrap()) < 15. {
                break;
            }
            if !p.is_finite() {
                anyhow::bail!("nonfinite simulation pose");
            }
        }
        let completed = cursor + 2 >= points.len()
            && car.sim.pos().distance(*points.last().unwrap()) < 15.
            && car.authored_recoveries == initial_recoveries;
        let result = serde_json::json!({"from":from,"to":to,"route_length_m":route_length,"simulated_seconds":ran as f32/SIM_HZ as f32,"driven_distance_m":distance,"peak_speed_kmh":peak*3.6,"completed":completed,"waypoint_fraction":cursor as f32/(points.len()-1) as f32,"max_path_error_m":max_error,"off_route_seconds":offroad as f32/SIM_HZ as f32,"no_ground_seconds":no_ground as f32/SIM_HZ as f32,"crashes":car.sim.faithful().unwrap().crash.count.saturating_sub(initial_crashes),"pose_jumps_excluded_from_distance":pose_jumps,"boundary_recoveries":car.authored_recoveries.saturating_sub(initial_recoveries),"end_position_m":car.sim.pos().to_array()});
        tracing::info!("Aster driving result: {}", result);
        results.push(result);
    }
    if let Some(parent) = report.parent() {
        std::fs::create_dir_all(parent)?;
    }
    std::fs::write(
        report,
        serde_json::to_vec_pretty(
            &serde_json::json!({"method":"existing faithful car, 60Hz DropCar.step, autonomous pursuit; only route-start placement by the harness; existing crash and authored boundary recoveries are counted separately","vehicle_width_m":car.half_extents.x*2.,"requested_simulated_seconds":seconds,"wall_seconds":started.elapsed().as_secs_f64(),"routes":results}),
        )?,
    )?;
    Ok(())
}
