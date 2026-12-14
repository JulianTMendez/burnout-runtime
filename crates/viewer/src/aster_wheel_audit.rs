//! Opt-in diagnostic matrix: real faithful simulation, one installed world per vehicle.
use super::*;
use glam::Vec2;
use std::path::Path;

pub(super) fn run(app: &mut App, input: &Path) -> Result<()> {
    let fixtures: serde_json::Value = serde_json::from_slice(&std::fs::read(input)?)?;
    let fixtures = fixtures
        .as_array()
        .context("wheel fixtures must be an array")?;
    let safe = |s: &str| {
        s.chars()
            .map(|c| {
                if c.is_ascii_alphanumeric() || c == '-' {
                    c
                } else {
                    '_'
                }
            })
            .collect::<String>()
    };
    let output = input
        .parent()
        .unwrap_or(Path::new("."))
        .join(format!("matrix-{}", safe(&app.cli.vehicle)));
    std::fs::create_dir_all(&output)?;
    let started = std::time::Instant::now();
    let car = app
        .drop
        .as_mut()
        .context("wheel matrix requires authored driving")?;
    anyhow::ensure!(
        car.sim.is_faithful(),
        "wheel matrix requires faithful simulation"
    );
    let pristine_car = car.sim.faithful().unwrap().clone();
    let mut results = Vec::new();
    let steps = if app.cli.sim_steps > 0 {
        app.cli.sim_steps
    } else {
        360
    };
    for fixture in fixtures {
        let name = fixture["name"].as_str().context("fixture name")?;
        let vector = |field: &str| -> Result<Vec3> {
            let a = fixture[field].as_array().context("fixture vector")?;
            anyhow::ensure!(a.len() == 3, "fixture vector must have three coordinates");
            let p = Vec3::new(
                a[0].as_f64().context("x")? as f32,
                a[1].as_f64().context("y")? as f32,
                a[2].as_f64().context("z")? as f32,
            );
            anyhow::ensure!(p.is_finite(), "nonfinite fixture vector");
            Ok(p)
        };
        let surface_target = vector("target_position")?;
        let centre = vector("target_guide_projection")?;
        let lateral = Vec3::new(surface_target.x - centre.x, 0., surface_target.z - centre.z);
        let wheel_half_span = pristine_car
            .susp
            .wheels
            .iter()
            .map(|w| w.streamed.x.abs())
            .fold(0_f32, f32::max);
        let inward = if fixture["probe_role"].as_str() == Some("outer_wheel_track") {
            lateral.normalize_or_zero() * wheel_half_span
        } else {
            Vec3::ZERO
        };
        let hint = vector("start")? - inward;
        let target = surface_target - inward;
        let heading = fixture["heading_deg"].as_f64().context("fixture heading")? as f32;
        anyhow::ensure!(heading.is_finite(), "nonfinite heading");
        let path: Vec<Vec3> = fixture["path"]
            .as_array()
            .context("fixture path")?
            .iter()
            .map(|v| {
                let a = v.as_array().context("path point")?;
                anyhow::ensure!(a.len() == 3, "path point must have three coordinates");
                let p = Vec3::new(
                    a[0].as_f64().context("path x")? as f32,
                    a[1].as_f64().context("path y")? as f32,
                    a[2].as_f64().context("path z")? as f32,
                );
                anyhow::ensure!(p.is_finite(), "nonfinite path point");
                Ok(p - inward)
            })
            .collect::<Result<_>>()?;
        anyhow::ensure!(path.len() >= 2, "fixture path too short");
        for speed_kmh in [40., 80., 140.] {
            car.drive_trail.clear();
            car.debris.clear();
            car.trace.clear();
            car.reset_after_crash(&mut app.runtime);
            // Isolate engine/spring/weight-transfer caches and repaired-body debris between cases.
            *car.sim.faithful_mut().unwrap() = pristine_car.clone();
            car.debris.clear();
            let Some(hit) =
                car.ground
                    .raycast((hint + Vec3::Y * 0.8).to_array(), [0., -1., 0.], 1.6)
            else {
                results.push(serde_json::json!({"fixture":name,"speed_kmh":speed_kmh,"status":"start_ground_missing","start_hint":hint.to_array()}));
                continue;
            };
            let forward = Vec3::new(heading.to_radians().sin(), 0., heading.to_radians().cos());
            car.sim.faithful_mut().unwrap().place_on_road(
                Vec3::from(hit.point),
                Vec3::from(hit.normal),
                forward,
                speed_kmh / 3.6,
            );
            car.sim.set_input(vehicle_sim::any_car::DriverInput {
                throttle: 0.,
                brake: 0.,
                steer: 0.,
                handbrake: false,
                boost: false,
            });
            let initial_crashes = car.sim.faithful().unwrap().crash.count;
            let recoveries = car.authored_recoveries;
            let mut min_distance = f32::INFINITY;
            let mut near_samples = 0usize;
            let mut all_off = 0usize;
            let mut after_settle_off = 0usize;
            let mut droop = 0usize;
            let mut stable_ticks = 0usize;
            let mut settled = false;
            let mut no_ground_positions = Vec::new();
            let mut max_normal_angle = 0_f32;
            let mut previous_normals: [Option<Vec3>; 4] = [None; 4];
            let mut near_min_speed = f32::INFINITY;
            let mut near_max_speed = 0_f32;
            let mut cursor = 0usize;
            let mut min_wheel_target_distance = f32::INFINITY;
            let mut min_grounded_wheel_target_distance = f32::INFINITY;
            let mut max_body_contacts = 0u32;
            let mut first_body_contacts = Vec::new();
            for _ in 0..steps {
                // Existing pursuit steering convention: supply controls only, never route poses.
                let position = car.sim.pos();
                let mut closest = (cursor, f32::INFINITY);
                for i in cursor.saturating_sub(2)..(cursor + 16).min(path.len() - 1) {
                    let d = path[i + 1] - path[i];
                    let t =
                        ((position - path[i]).dot(d) / d.length_squared().max(0.001)).clamp(0., 1.);
                    let error = position.distance_squared(path[i] + d * t);
                    if error < closest.1 {
                        closest = (i, error);
                    }
                }
                cursor = cursor.max(closest.0);
                let mut look = cursor;
                let mut ahead = (car.sim.lin_vel().length() * 0.3 + 4.).clamp(5., 20.);
                while look + 1 < path.len() && ahead > 0. {
                    ahead -= path[look].distance(path[look + 1]);
                    look += 1;
                }
                let local = car.sim.rot().inverse() * (path[look] - position).normalize_or(forward);
                let steer = (-local.x.atan2(local.z) * 2.4).clamp(-0.9, 0.9);
                let desired = speed_kmh / 3.6;
                let speed = car.sim.forward_speed();
                car.sim.set_input(vehicle_sim::any_car::DriverInput {
                    throttle: if speed < desired { 0.8 } else { 0. },
                    brake: if speed > desired + 1.5 { 0.25 } else { 0. },
                    steer,
                    handbrake: false,
                    boost: false,
                });
                car.step(1, &mut app.runtime, None)?;
                let p = car.sim.pos();
                anyhow::ensure!(p.is_finite(), "nonfinite wheel matrix simulation pose");
                let distance = Vec2::new(p.x - target.x, p.z - target.z).length();
                min_distance = min_distance.min(distance);
                let c = car.sim.faithful().unwrap();
                max_body_contacts = max_body_contacts.max(c.crash.last_contacts.contacts_applied);
                if first_body_contacts.len() < 8 {
                    if let Some((point, normal, closing)) = c.crash.last_contacts.hardest {
                        first_body_contacts.push(serde_json::json!({"step":c.steps,"car_position":p.to_array(),"point_on_car_world":point.to_array(),"normal":normal.to_array(),"closing_mps":closing,"contacts_applied":c.crash.last_contacts.contacts_applied}));
                    }
                }
                for w in &c.susp.wheels {
                    if w.contact.line_test_valid {
                        let distance = Vec2::new(
                            w.contact.position.x - surface_target.x,
                            w.contact.position.z - surface_target.z,
                        )
                        .length();
                        min_wheel_target_distance = min_wheel_target_distance.min(distance);
                        if w.contact.on_ground {
                            min_grounded_wheel_target_distance =
                                min_grounded_wheel_target_distance.min(distance);
                        }
                    }
                }
                let grounded = c
                    .susp
                    .wheels
                    .iter()
                    .filter(|w| w.contact.on_ground && !w.detached)
                    .count();
                stable_ticks = if grounded >= 2 { stable_ticks + 1 } else { 0 };
                if stable_ticks >= 15 {
                    settled = true;
                }
                if distance <= 15. {
                    near_samples += 1;
                    near_min_speed = near_min_speed.min(c.forward_speed() * 3.6);
                    near_max_speed = near_max_speed.max(c.forward_speed() * 3.6);
                    if grounded == 0 {
                        all_off += 1;
                        if settled {
                            after_settle_off += 1;
                        }
                        if no_ground_positions.len() < 6 {
                            no_ground_positions.push(p.to_array());
                        }
                    }
                    if c.susp
                        .wheels
                        .iter()
                        .any(|w| w.contact.on_ground && w.pos.y < w.streamed.y)
                    {
                        droop += 1;
                    }
                    for i in 0..4 {
                        let w = &c.susp.wheels[i];
                        if w.contact.on_ground && w.contact.line_test_valid {
                            let n = w.contact.normal.normalize_or_zero();
                            if let Some(prev) = previous_normals[i] {
                                max_normal_angle = max_normal_angle
                                    .max(prev.dot(n).clamp(-1., 1.).acos().to_degrees());
                            }
                            previous_normals[i] = Some(n);
                        } else {
                            previous_normals[i] = None;
                        }
                    }
                } else {
                    previous_normals = [None; 4];
                }
                if min_distance < 3.
                    && cursor + 2 >= path.len()
                    && p.distance(*path.last().unwrap()) < 5.
                {
                    break;
                }
            }
            let filename = format!("{}-{speed_kmh:.0}kmh.csv", safe(name));
            let mut csv = vehicle_trace_csv_header();
            for row in &car.trace {
                csv.push_str(row);
                csv.push('\n');
            }
            std::fs::write(output.join(&filename), csv)?;
            let result = serde_json::json!({"fixture":name,"edge_hint":fixture["edge"],"road_hint":fixture["road"],"target":target.to_array(),"surface_probe_target":surface_target.to_array(),"probe_role":fixture["probe_role"],"car_centre_inward_shift_m":inward.length(),"nearest_wheel_probe_target_xz_m":if min_wheel_target_distance.is_finite(){min_wheel_target_distance}else{-1.},"nearest_grounded_wheel_probe_target_xz_m":if min_grounded_wheel_target_distance.is_finite(){min_grounded_wheel_target_distance}else{-1.},"max_body_contacts":max_body_contacts,"first_body_contacts":first_body_contacts,"start_hint":hint.to_array(),"start_ground":hit.point,"start_normal":hit.normal,"speed_kmh":speed_kmh,"steps":car.trace.len(),"trace":filename,"nearest_target_xz_m":min_distance,"target_reached_3m":min_distance<3.,"near_samples_15m":near_samples,"settled_at_least_15_consecutive_ticks":settled,"actual_all_wheels_off_ground_samples_near":all_off,"actual_all_wheels_off_ground_samples_near_after_settle":after_settle_off,"grounded_negative_compression_samples_near":droop,"max_successive_ground_normal_angle_deg_near":max_normal_angle,"near_speed_min_kmh":if near_samples>0 {near_min_speed} else {0.},"near_speed_max_kmh":near_max_speed,"first_actual_no_ground_positions":no_ground_positions,"crashes":car.sim.faithful().unwrap().crash.count.saturating_sub(initial_crashes),"boundary_recoveries":car.authored_recoveries.saturating_sub(recoveries),"status":"simulated"});
            tracing::info!("Aster wheel matrix result: {result}");
            results.push(result);
        }
    }
    std::fs::write(
        output.join("results.json"),
        serde_json::to_vec_pretty(
            &serde_json::json!({"method":"faithful vehicle's own handling and deformation sensors, installed combined collision, bank/grade-aligned real initial ray placement, DropCar.step at60Hz; pursuit steering and throttle/brake maintain requested speed, no pose moves after initial start; connector targets are outerwheel tracks with carcentre shifted inwardonewheelhalfspan; contact columns reflect start-of-step sampling with end-of-step pose","vehicle":app.cli.vehicle,"configuration":{"mass_kg":pristine_car.body.mass,"handling_half_extent_m":pristine_car.half_extent.to_array(),"body_sensor_box_min_m":pristine_car.crash_box.min.to_array(),"body_sensor_box_max_m":pristine_car.crash_box.max.to_array(),"wheel_rest_positions_m":pristine_car.susp.wheels.iter().map(|w|w.streamed.to_array()).collect::<Vec<_>>()},"wall_seconds":started.elapsed().as_secs_f64(),"cases":results}),
        )?,
    )?;
    Ok(())
}
