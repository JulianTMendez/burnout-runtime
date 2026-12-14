//! `--police-playtest <report.json>`: headless pursuit evidence on the real simulation. The player car
//! is driven by a route autopilot (the same one `aster_playtest` uses) through the city (the retail map's
//! AI sections, or Aster Bay's authored legs) while
//! `--police` runs; every police car is a faithful physics car driven by the retail AI stack. Nothing
//! is scripted on the police side: the report only records what the pursuit actually did.
//!
//! Phases:
//! 1. `chase`: a pursuit is started and the player drives a long cross-city route at speed.
//! 2. `bust`: the player stops; the cops must close in and hold the bust for the full timer.
//! 3. `evade`: a fresh pursuit; the player drives away along further routes; whether the pursuit is
//!    evaded is recorded, not forced.
use super::*;
use glam::Mat3;
use std::path::Path;
use vehicle_sim::any_car::DriverInput;

struct Autopilot {
    points: Vec<Vec3>,
    cursor: usize,
}

impl Autopilot {
    fn new(points: Vec<Vec3>) -> Self {
        Self { points, cursor: 0 }
    }
    fn done(&self) -> bool {
        self.cursor + 2 >= self.points.len()
    }
    /// The aster_playtest pure-pursuit controller, with a speed cap.
    fn input(&mut self, car: &DropCar, cap: f32) -> DriverInput {
        let pos = car.sim.pos();
        let speed = car.sim.lin_vel().length();
        let forward = Mat3::from_quat(car.sim.rot()).z_axis;
        let mut nearest = (self.cursor, f32::INFINITY);
        for i in self.cursor.saturating_sub(2)..(self.cursor + 16).min(self.points.len() - 1) {
            let delta = self.points[i + 1] - self.points[i];
            let t = ((pos - self.points[i]).dot(delta) / delta.length_squared().max(0.01))
                .clamp(0., 1.);
            let error = pos.distance(self.points[i] + delta * t);
            if error < nearest.1 {
                nearest = (i, error);
            }
        }
        self.cursor = self.cursor.max(nearest.0);
        let mut look = self.cursor;
        let mut remaining = (speed * 0.35 + 4.).clamp(5., 25.);
        while look + 1 < self.points.len() && remaining > 0. {
            remaining -= self.points[look].distance(self.points[look + 1]);
            look += 1;
        }
        let aim = (self.points[look] - pos).normalize_or(forward);
        let local = car.sim.rot().inverse() * aim;
        let angle = local.x.atan2(local.z);
        let steer = (-angle * 2.4).clamp(-0.9, 0.9);
        let ahead = (look + 5).min(self.points.len() - 1);
        let a = (self.points[look] - self.points[self.cursor]).normalize_or(aim);
        let b = (self.points[ahead] - self.points[look]).normalize_or(a);
        let corner = a.dot(b).clamp(-1., 1.).acos();
        let target = cap.min((50. / (1. + corner * 2. + angle.abs())).clamp(6., 50.));
        DriverInput {
            throttle: if speed < target { 0.85 } else { 0. },
            brake: if speed > target + 2. { 0.5 } else { 0. },
            steer,
            handbrake: false,
            boost: false,
        }
    }
}

/// Where the player autopilot drives next.
enum Routes {
    /// Aster Bay: district-to-district legs (`aster_playtest::route`).
    Authored(std::vec::IntoIter<Vec<Vec3>>),
    /// The retail map: a ~1.5 km drive along the AI sections from wherever the car is, turning a
    /// different way each leg (deterministic).
    Retail {
        graph: bp_police::road::AiSectionGraph,
        rng: bp_police::rng::Rng,
    },
}

impl Routes {
    fn next(&mut self, from: Vec3, heading: Vec3) -> Option<Vec<Vec3>> {
        use bp_police::road::RoadGraph;
        match self {
            Routes::Authored(it) => it.next(),
            Routes::Retail { graph, rng } => {
                let start = graph.nearest(from)?;
                let h = glam::Vec2::new(heading.x, heading.z).normalize_or(glam::Vec2::Y);
                for _ in 0..6 {
                    let turn = [0.0f32, 1.5708, -1.5708, 0.0][rng.index(4)];
                    let (sn, cs) = turn.sin_cos();
                    let dir = glam::Vec2::new(h.x * cs - h.y * sn, h.x * sn + h.y * cs);
                    let path = bp_police::road::walk_forward(graph, start, dir, 1500.0);
                    if path.len() < 12 {
                        continue;
                    }
                    let mut points = vec![from];
                    for w in path.windows(2) {
                        let portal = graph.sections[w[0] as usize]
                            .portals
                            .iter()
                            .find(|p| p.link_section == w[1]);
                        points.push(portal.map_or(graph.centre(w[1]), |p| p.position));
                    }
                    return Some(points);
                }
                None
            }
        }
    }
}

#[derive(Default)]
struct PhaseMetrics {
    ticks: u64,
    min_cop_distance: f32,
    cops_within_50m_ticks: u64,
    cop_speed_sum: f64,
    cop_speed_samples: u64,
    max_cop_speed: f32,
    cops_without_ground_ticks: u64,
    cop_samples: u64,
    /// Cop samples within 100 m of the player, and those of them behind the player (along its heading).
    near_samples: u64,
    near_behind_samples: u64,
    states: Vec<String>,
}

fn sample(
    m: &mut PhaseMetrics,
    car: &DropCar,
    traffic: &traffic::Preview,
    state: bp_police::PursuitState,
) {
    m.ticks += 1;
    let s = format!("{state:?}");
    if m.states.last() != Some(&s) {
        m.states.push(s);
    }
    let pos = car.sim.pos();
    for v in traffic.police_views() {
        if v.wrecked {
            continue;
        }
        let d = v.position.distance(pos);
        m.min_cop_distance = m.min_cop_distance.min(d);
        m.cops_within_50m_ticks += u64::from(d < 50.);
        if d < 100. {
            let heading = Mat3::from_quat(car.sim.rot()).z_axis;
            m.near_samples += 1;
            m.near_behind_samples += u64::from((v.position - pos).dot(heading) < 0.);
        }
        m.cop_speed_sum += v.velocity.length() as f64;
        m.cop_speed_samples += 1;
        m.max_cop_speed = m.max_cop_speed.max(v.velocity.length());
        m.cop_samples += 1;
        if car
            .ground
            .raycast((v.position + Vec3::Y * 2.).to_array(), [0., -1., 0.], 6.)
            .is_none()
        {
            m.cops_without_ground_ticks += 1;
        }
    }
}

fn phase_json(
    name: &str,
    m: &PhaseMetrics,
    host: &police::PoliceHost,
    extra: serde_json::Value,
) -> serde_json::Value {
    serde_json::json!({
        "phase": name,
        "simulated_seconds": m.ticks as f32 / SIM_HZ as f32,
        "states_visited": m.states,
        "min_cop_distance_m": if m.min_cop_distance.is_finite() { m.min_cop_distance } else { -1. },
        "cop_within_50m_seconds": m.cops_within_50m_ticks as f32 / SIM_HZ as f32,
        "mean_cop_speed_kmh": if m.cop_speed_samples > 0 { m.cop_speed_sum / m.cop_speed_samples as f64 * 3.6 } else { 0. },
        "max_cop_speed_kmh": m.max_cop_speed * 3.6,
        "cop_samples_without_ground": m.cops_without_ground_ticks,
        "cop_samples": m.cop_samples,
        "near_cops_behind_fraction": if m.near_samples > 0 { m.near_behind_samples as f64 / m.near_samples as f64 } else { -1. },
        "end_state": format!("{:?}", host.state()),
        "extra": extra,
    })
}

pub(super) fn run(app: &mut App, report: &Path, seconds: f32) -> Result<()> {
    let started = std::time::Instant::now();
    let mut routes = match &app.content {
        Content::Authored(w) => {
            let network = w.network().clone();
            let legs = [
                ("lantern", "crown"),
                ("crown", "redstone"),
                ("redstone", "ironwake"),
                ("ironwake", "meridian"),
                ("meridian", "sunglass"),
                ("sunglass", "orchard"),
            ];
            Routes::Authored(
                legs.iter()
                    .filter_map(|(a, b)| aster_playtest::route(&network, a, b).ok())
                    .filter(|r| r.len() > 2)
                    .collect::<Vec<_>>()
                    .into_iter(),
            )
        }
        _ => {
            let car = app.drop.as_ref().context("driving car missing")?;
            anyhow::ensure!(
                !car.reset_sections.is_empty(),
                "the retail playtest needs AI.DAT sections"
            );
            Routes::Retail {
                graph: bp_police::road::AiSectionGraph::new(
                    car.reset_sections.clone(),
                    car.reset_lookup.clone(),
                ),
                rng: bp_police::rng::Rng::new(0xD21E),
            }
        }
    };
    let retail = matches!(routes, Routes::Retail { .. });
    let mut results = Vec::new();
    let budget = (seconds.max(60.) * SIM_HZ as f32) as u64;
    // soak: BP_POLICE_SOAK=1 drives for the whole budget and restarts a pursuit whenever the director is idle (a
    // regression check for cost growing with play time)
    let soak = std::env::var_os("BP_POLICE_SOAK").is_some();
    if soak {
        let car = app.drop.as_mut().context("driving car missing")?;
        let first = routes
            .next(car.sim.pos(), Mat3::from_quat(car.sim.rot()).z_axis)
            .context("no playtest route")?;
        let mut pilot = Autopilot::new(first);
        let mut restarts = 0u32;
        for i in 0..budget {
            if pilot.done() {
                match routes.next(car.sim.pos(), Mat3::from_quat(car.sim.rot()).z_axis) {
                    Some(r) => pilot = Autopilot::new(r),
                    None => break,
                }
            }
            let input = pilot.input(car, 45.);
            car.sim.set_input(input);
            car.step(1, &mut app.runtime, app.traffic.as_mut())?;
            app.runtime.clear_events();
            let host = car.police.as_mut().unwrap();
            if host.state().is_over() {
                host.rearm();
            }
            if host.state() == bp_police::PursuitState::Idle && i % 300 == 0 {
                host.force_start();
                restarts += 1;
            }
        }
        tracing::info!("soak: {restarts} pursuit starts");
    }
    if !soak {
        let car = app.drop.as_mut().context("driving car missing")?;
        anyhow::ensure!(car.police.is_some(), "--police-playtest needs --police");
        // start on the first route
        let heading = Mat3::from_quat(car.sim.rot()).z_axis;
        let first = routes
            .next(car.sim.pos(), heading)
            .context("no playtest route")?;
        if !retail {
            // the authored legs start at district anchors; the retail ones start where the car stands
            let forward = (first[1] - first[0]).normalize();
            car.reset_after_crash(&mut app.runtime);
            car.sim
                .faithful_mut()
                .context("faithful car")?
                .place_on_road(first[0], Vec3::Y, forward, 0.);
        }
        let mut pilot = Autopilot::new(first);

        // 1. chase
        car.police.as_mut().unwrap().force_start();
        let mut m = PhaseMetrics {
            min_cop_distance: f32::INFINITY,
            ..Default::default()
        };
        let crashes_before = car.sim.faithful().map_or(0, |c| c.crash.count);
        for _ in 0..budget / 2 {
            if pilot.done() {
                match routes.next(car.sim.pos(), Mat3::from_quat(car.sim.rot()).z_axis) {
                    Some(r) => pilot = Autopilot::new(r),
                    None => break,
                }
            }
            let input = pilot.input(car, 45.);
            car.sim.set_input(input);
            car.step(1, &mut app.runtime, app.traffic.as_mut())?;
            app.runtime.clear_events();
            let state = car.police.as_ref().unwrap().state();
            sample(&mut m, car, app.traffic.as_ref().unwrap(), state);
            if state.is_over() {
                break;
            }
        }
        let player_crashes = car
            .sim
            .faithful()
            .map_or(0, |c| c.crash.count)
            .saturating_sub(crashes_before);
        results.push(phase_json(
            "chase",
            &m,
            car.police.as_ref().unwrap(),
            serde_json::json!({ "player_crashes": player_crashes }),
        ));

        // 2. bust: stop and wait
        if !car.police.as_ref().unwrap().state().is_live() {
            car.police.as_mut().unwrap().force_start();
        }
        let mut m = PhaseMetrics {
            min_cop_distance: f32::INFINITY,
            ..Default::default()
        };
        let mut busted_after = None;
        for i in 0..(120 * SIM_HZ) as u64 {
            car.sim.set_input(DriverInput {
                throttle: 0.,
                brake: 1.,
                steer: 0.,
                handbrake: true,
                boost: false,
            });
            car.step(1, &mut app.runtime, app.traffic.as_mut())?;
            app.runtime.clear_events();
            let state = car.police.as_ref().unwrap().state();
            sample(&mut m, car, app.traffic.as_ref().unwrap(), state);
            if state == bp_police::PursuitState::Busted {
                busted_after = Some(i as f32 / SIM_HZ as f32);
                break;
            }
        }
        results.push(phase_json(
            "bust",
            &m,
            car.police.as_ref().unwrap(),
            serde_json::json!({ "busted_after_s": busted_after }),
        ));

        // 3. evade: the bust is cleared, the player drives off; the next pursuit starts the ordinary way
        // (a cop witnessing speeding), or is raised after 20 s if none does
        car.police.as_mut().unwrap().rearm();
        let mut natural_start = None;
        for i in 0..(20 * SIM_HZ) as u64 {
            if pilot.done() {
                if let Some(r) = routes.next(car.sim.pos(), Mat3::from_quat(car.sim.rot()).z_axis) {
                    pilot = Autopilot::new(r);
                }
            }
            let input = pilot.input(car, 60.);
            car.sim.set_input(input);
            car.step(1, &mut app.runtime, app.traffic.as_mut())?;
            app.runtime.clear_events();
            if car.police.as_ref().unwrap().state() != bp_police::PursuitState::Idle {
                natural_start = Some(i as f32 / SIM_HZ as f32);
                break;
            }
        }
        if natural_start.is_none() {
            car.police.as_mut().unwrap().force_start();
        }
        let mut m = PhaseMetrics {
            min_cop_distance: f32::INFINITY,
            ..Default::default()
        };
        let mut evaded_after = None;
        for i in 0..budget / 2 {
            if pilot.done() {
                match routes.next(car.sim.pos(), Mat3::from_quat(car.sim.rot()).z_axis) {
                    Some(r) => pilot = Autopilot::new(r),
                    None => break,
                }
            }
            let input = pilot.input(car, 60.);
            car.sim.set_input(input);
            car.step(1, &mut app.runtime, app.traffic.as_mut())?;
            app.runtime.clear_events();
            let state = car.police.as_ref().unwrap().state();
            sample(&mut m, car, app.traffic.as_ref().unwrap(), state);
            if state == bp_police::PursuitState::Escaped {
                evaded_after = Some(i as f32 / SIM_HZ as f32);
                break;
            }
            if state == bp_police::PursuitState::Busted {
                break;
            }
        }
        results.push(phase_json("evade", &m, car.police.as_ref().unwrap(), serde_json::json!({ "evaded_after_s": evaded_after, "pursuit_started_by_witness_after_s": natural_start })));
    }
    let car = app.drop.as_ref().unwrap();
    let host = car.police.as_ref().unwrap();
    let s = &host.stats;
    let out = serde_json::json!({
        "method": format!("headless 60 Hz DropCar.step on {}; player = route autopilot; police = bp_police director + faithful physics cars driven by bp_ai AIDriver; no police positions are scripted", if retail { "the retail Paradise City map (AI.DAT)" } else { "an authored road network" }),
        "map": if retail { "retail" } else { "authored" },
        "wall_seconds": started.elapsed().as_secs_f64(),
        "police_ai_cpu_ms": { "mean": host.tick_ms.0, "max": host.tick_ms.1 },
        "police_host_cpu_ms_including_spawns": { "mean": host.host_ms.0, "max": host.host_ms.1 },
        "units_spawned": s.spawned, "spawn_failures": s.failed_spawns, "units_despawned": s.despawned,
        "max_simultaneous_units": s.max_units, "player_contact_ticks": s.contact_ticks,
        "cops_destroyed": s.destroyed, "cop_speed_anomalies": s.speed_anomalies, "cops_lost_out_of_world": s.lost_units, "roadblocks": s.roadblocks, "spike_strips": s.spike_strips, "player_punctures": s.punctures,
        "results": host.results().iter().map(|r| format!("{r:?}")).collect::<Vec<_>>(),
        "timeline": s.timeline.iter().map(|(t, e)| format!("{:.1}s {e}", *t as f32 / SIM_HZ as f32)).collect::<Vec<_>>(),
        "phases": results,
    });
    if let Some(parent) = report.parent() {
        std::fs::create_dir_all(parent)?;
    }
    std::fs::write(report, serde_json::to_vec_pretty(&out)?)?;
    tracing::info!("police playtest written to {}", report.display());
    Ok(())
}
