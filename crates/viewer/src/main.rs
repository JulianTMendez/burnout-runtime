//! bp-viewer: vehicle and world viewer for the user's install.
//!
//! Vehicle (default): orbit camera. `--world`: streaming fly camera over Paradise City.
//! Keys: G grey, N normals, V toggle baked vertex colours, 1-4 show that texture slot
//! (magenta = mesh has none), F toggle fly camera (WASD, Q/E down/up, Shift fast, drag
//! to look), [ / ] LOD (vehicle) or LOD bias (world), Esc quit.
//! `--screenshot out.png` renders one frame offscreen and exits.

mod audio;

use anyhow::{bail, Context, Result};
use assets::Install;
use bp_world::{ModelLoader, PreparedModel, WorldIndex};
use collision_bp::CollisionWorld;
use clap::Parser;
use glam::{Mat4, Vec3, Vec4};
use platform::install;
use renderer::scene::{InstanceMatrix, MeshData, Mode, Scene, TextureData, Vertex};
use renderer::Renderer;
use std::{
    collections::{HashMap, HashSet},
    path::PathBuf,
    rc::Rc,
    sync::Arc,
    time::{Duration, Instant},
};
use winit::{
    application::ApplicationHandler,
    dpi::PhysicalPosition,
    event::{ElementState, MouseButton, MouseScrollDelta, WindowEvent},
    event_loop::{ActiveEventLoop, ControlFlow, EventLoop},
    keyboard::{Key, KeyCode, NamedKey, PhysicalKey},
    window::{Window, WindowId},
};

const TYPE_MODEL: u32 = 0x2a;
const TYPE_SPEC: u32 = 0x10006;
/// Time allowed per frame for loading models on the main thread.
const LOAD_BUDGET: Duration = Duration::from_millis(12);

#[derive(Parser)]
struct Cli {
    /// Game install directory (default: auto-detect)
    #[arg(long)]
    game_dir: Option<PathBuf>,
    /// Vehicle graphics file under VEHICLES/, e.g. VEH_CARBB1GT_GR.BIN
    #[arg(long, default_value = "VEH_CARBB1GT_GR.BIN")]
    vehicle: String,
    /// Fixed LOD for vehicles (0 = best); LOD bias in the world
    #[arg(long, default_value_t = 0)]
    lod: usize,
    /// Do not add the wheels
    #[arg(long)]
    no_wheels: bool,
    /// Stream and draw the world instead of a vehicle
    #[arg(long)]
    world: bool,
    /// World start position "x,z" (metres); default: downtown
    #[arg(long, allow_hyphen_values = true)]
    at: Option<String>,
    /// World camera height above the local ground estimate
    #[arg(long, default_value_t = 60.0)]
    height: f32,
    /// World draw distance in metres
    #[arg(long, default_value_t = 700.0)]
    draw_distance: f32,
    /// Test mode: fly forward at 150 m/s for this many seconds, log frame-time statistics, exit
    #[arg(long)]
    autofly: Option<f32>,
    /// Show the collision overlay from the start (colour modes with K)
    #[arg(long)]
    collision: bool,
    /// Collision colouring: 0 walkability, 1-4 props bytes 0-3, 5 tail byte 0
    #[arg(long, default_value_t = 0)]
    col_mode: usize,
    /// With --collision: draw only the collision, not the models
    #[arg(long)]
    collision_only: bool,
    /// Drop the vehicle onto the road at --at and simulate it (needs --world)
    #[arg(long)]
    drop_car: bool,
    /// Height above the ground the car starts, metres
    #[arg(long, default_value_t = 8.0)]
    drop_height: f32,
    /// Car heading in degrees about Y
    #[arg(long, default_value_t = 0.0, allow_hyphen_values = true)]
    car_heading: f32,
    /// With --screenshot or --dump-vehicle: fixed 60 Hz simulation steps to run first
    #[arg(long, default_value_t = 0)]
    sim_steps: u32,
    /// Write a per-step CSV trace of the simulated vehicle here (runs --sim-steps, default 600)
    #[arg(long)]
    dump_vehicle: Option<PathBuf>,
    /// Constant throttle for --dump-vehicle / --screenshot simulations (0..1)
    #[arg(long, default_value_t = 0.0)]
    auto_throttle: f32,
    /// Constant steering for --dump-vehicle / --screenshot simulations (-1 left .. 1 right)
    #[arg(long, default_value_t = 0.0, allow_hyphen_values = true)]
    auto_steer: f32,
    /// Constant brake for --dump-vehicle / --screenshot simulations (0..1)
    #[arg(long, default_value_t = 0.0)]
    auto_brake: f32,
    /// Body paint colour "r,g,b" (0-255) for vehicles; paint colour data is not decoded yet
    #[arg(long, default_value = "190,30,30")]
    paint: String,
    /// Start with baked vertex colours off (toggle with V)
    #[arg(long)]
    no_vertex_colors: bool,
    /// Use the older placeholder car physics instead of the faithful port
    #[arg(long)]
    legacy_physics: bool,
    /// Disable the slow-motion crash replay camera (toggle with X)
    #[arg(long)]
    no_crash_cam: bool,
    /// Start with the orbit camera instead of the chase camera (toggle with H)
    #[arg(long)]
    no_chase: bool,
    /// Debug: before the first frame, hit the car with a synthetic impact at this speed (m/s) on
    /// the side given by --dent-side (front, rear, left, right)
    #[arg(long)]
    dent: Option<f32>,
    #[arg(long, default_value = "front")]
    dent_side: String,
    /// Debug: with --screenshot, start a crash at this speed (mph) and render the replay camera
    /// `--crash-time` seconds in
    #[arg(long)]
    crash_test: Option<f32>,
    #[arg(long, default_value_t = 1.0)]
    crash_time: f32,
    /// Do not draw the collision-derived base ground under the world
    #[arg(long)]
    no_ground: bool,
    /// Keep the pure-white proxy meshes (hidden by default)
    #[arg(long)]
    show_white: bool,
    /// Render one frame offscreen to this PNG and exit
    #[arg(long)]
    screenshot: Option<PathBuf>,
    /// With --screenshot: grey | normals | 1..4
    #[arg(long, default_value = "1")]
    mode: String,
    #[arg(long, default_value_t = 35.0, allow_hyphen_values = true)]
    yaw: f32,
    #[arg(long, default_value_t = 15.0, allow_hyphen_values = true)]
    pitch: f32,
    /// Orbit distance in metres (with --drop-car)
    #[arg(long)]
    dist: Option<f32>,
}

// ---------------------------------------------------------------- content

/// A placed model: which model, the bundle to prefer, and its transform.
struct Placed {
    model: u64,
    file: u32,
    matrix: Mat4,
}

fn vehicle_parts(inst: &Install, vehicle: &str, wheels: bool) -> Result<Vec<Placed>> {
    let file = inst
        .file_index(&format!("VEHICLES/{vehicle}"))
        .with_context(|| format!("VEHICLES/{vehicle} not found in the install"))?;
    let spec_id = *inst.ids_of_type(file, TYPE_SPEC)?.first().context("no graphics spec in this file")?;
    let spec_res = inst.load(spec_id, Some(file))?;
    let spec = bp_model::GraphicsSpec::parse(&spec_res.main, &spec_res.imports)?;
    // Our 16 floats are row-major with row-vector convention (v * A); reading them as
    // glam columns yields A^T, which is the column-form transform.
    let mut parts: Vec<Placed> = spec
        .parts
        .iter()
        .map(|p| Placed { model: p.model, file, matrix: Mat4::from_cols_array(&p.matrix) })
        .collect();
    if wheels {
        match wheel_parts(inst, vehicle) {
            Ok(w) => {
                tracing::info!("added {} wheels", w.len());
                parts.extend(w);
            }
            Err(e) => tracing::warn!("wheels not added: {e:#}"),
        }
    }
    Ok(parts)
}

/// Wheel model, its bundle, and the four placements (vehicle list + attribute block).
fn wheel_info(inst: &Install, vehicle: &str) -> Result<(u64, u32, [bp_vehicle::WheelPlacement; 4])> {
    let id = vehicle.strip_prefix("VEH_").and_then(|v| v.strip_suffix("_GR.BIN")).context("unexpected vehicle file name")?;
    let list_file = inst.file_index("VEHICLES/VEHICLELIST.BUNDLE").context("VEHICLELIST.BUNDLE missing")?;
    let list_id = *inst.ids_of_type(list_file, 0x10005)?.first().context("no vehicle list")?;
    let entries = bp_vehicle::parse_vehicle_list(&inst.load(list_id, Some(list_file))?.main);
    let entry = entries.iter().find(|e| e.id == id).with_context(|| format!("{id} not in the vehicle list"))?;
    let wheel_name = bp_vehicle::wheel_file_name(&entry.wheel).with_context(|| format!("cannot map wheel {:?}", entry.wheel))?;
    let wfile = inst.file_index(&format!("WHEELS/{wheel_name}")).with_context(|| format!("WHEELS/{wheel_name} missing"))?;
    tracing::info!("wheel {:?} -> {wheel_name}", entry.wheel);
    let at_file = inst.file_index(&format!("VEHICLES/VEH_{id}_AT.BIN")).context("attribute file missing")?;
    let at_id = *inst.ids_of_type(at_file, 0x1001c)?.first().context("no attribute block")?;
    let placements = bp_vehicle::wheel_placements(&inst.load(at_id, Some(at_file))?.main).context("wheel placements implausible")?;
    let model = *inst.ids_of_type(wfile, TYPE_MODEL)?.first().context("no model in wheel bundle")?;
    Ok((model, wfile, placements))
}

/// The vehicle's wheel model at its four hub positions, resting on the ground plane.
fn wheel_parts(inst: &Install, vehicle: &str) -> Result<Vec<Placed>> {
    let (model, wfile, placements) = wheel_info(inst, vehicle)?;
    Ok(placements
        .iter()
        .map(|w| {
            let p = w.position;
            // The wheel model is authored for one side; the other side is turned around Y.
            let flip = if p[0] < 0.0 { Mat4::from_rotation_y(std::f32::consts::PI) } else { Mat4::IDENTITY };
            // AT hub y is in physics space (differs from model space by a per-car amount), so rest
            // the tyre on the ground instead: hub y = radius.
            let hub = Vec3::new(p[0], w.scale[1] * 0.5, p[2]);
            Placed { model, file: wfile, matrix: Mat4::from_translation(hub) * flip * Mat4::from_scale(Vec3::from(w.scale)) }
        })
        .collect())
}

fn drift_params(d: bp_vehicle::DriftHandling) -> vehicle_sim::drift::DriftParams {
    vehicle_sim::drift::DriftParams {
        min_speed_for_drift: d.min_speed_for_drift,
        steering_drift_scale_factor: d.steering_drift_scale_factor,
        counter_steering_drift_scale_factor: d.counter_steering_drift_scale_factor,
        base_counter_steering_drift_scale_factor: d.base_counter_steering_drift_scale_factor,
        braking_drift_scale_factor: d.braking_drift_scale_factor,
        gas_drift_scale_factor: d.gas_drift_scale_factor,
        time_to_cap_scale: d.time_to_cap_scale,
        capped_scale: d.capped_scale,
        drift_torque_fall_off: d.drift_torque_fall_off,
        side_force_scale_cutoff: d.side_force_scale_cutoff,
        side_force_angle_cutoff: d.side_force_angle_cutoff,
        side_force_speed_cutoff: d.side_force_speed_cutoff,
        side_force_peak_angle: d.side_force_peak_angle,
        side_force_magnitude: d.side_force_magnitude,
        natural_drift_decay: d.natural_drift_decay,
        natural_yaw_torque: d.natural_yaw_torque,
        natural_yaw_torque_cutoff_angle: d.natural_yaw_torque_cutoff_angle,
        drift_sideways_damping: d.drift_sideways_damping,
        drift_angular_damping: d.drift_angular_damping,
        max_drift_angle: d.max_drift_angle,
        counter_steer_torque_scale: d.counter_steer_torque_scale,
        initial_drift_push_time: d.initial_drift_push_time,
        max_power_slide_factor: d.max_power_slide_factor,
        yaw_torque_curve: d.yaw_torque_curve,
        torque_kick_from_gas_let_off: d.torque_kick_from_gas_let_off,
        max_speed: d.max_speed,
        low_speed_driving_speed: d.low_speed_driving_speed,
        high_speed_angular_damping: d.high_speed_angular_damping,
        time_for_lock: d.time_for_lock,
        straight_reaction_bias: d.straight_reaction_bias,
        steer_min_angle: d.steer_min_angle,
        steer_max_angle: d.steer_max_angle,
    }
}

fn tyre_params(t: bp_vehicle::Tyre) -> vehicle_sim::TyreParams {
    let curve = |c: bp_vehicle::GripCurve| vehicle_sim::GripCurve {
        peak_slip: c.peak_slip,
        floor_slip: c.floor_slip,
        peak: c.peak_coefficient,
        fall: c.fall_coefficient,
    };
    vehicle_sim::TyreParams {
        static_mu: t.static_friction,
        dynamic_mu: t.dynamic_friction,
        adhesive_limit: t.adhesive_limit,
        long_force_bias: t.long_force_bias,
        long: curve(t.long),
        lat: curve(t.lat),
        drift_peak_slip: t.drift_peak_slip,
        wheel_mass: t.wheel_mass,
    }
}

/// Build the faithful car from the vehicle's own data (handling vault + deformation spec). Falls
/// back to placeholder values when the handling data is unavailable.
fn faithful_car(inst: &Install, vehicle: &str, handling: Option<&bp_vehicle::Handling>, placements: &[bp_vehicle::WheelPlacement; 4]) -> Result<vehicle_sim::car::Car> {
    use vehicle_sim::{car, engine, suspension};
    let id = vehicle.strip_prefix("VEH_").and_then(|v| v.strip_suffix("_GR.BIN")).context("unexpected vehicle file name")?;
    let at_file = inst.file_index(&format!("VEHICLES/VEH_{id}_AT.BIN")).context("attribute file missing")?;
    let at_id = *inst.ids_of_type(at_file, 0x1001c)?.first().context("no attribute block")?;
    let spec = bp_deform::DeformationSpec::parse(&inst.load(at_id, Some(at_file))?.main).context("deformation spec")?;
    let positions = [0, 1, 2, 3].map(|i| Vec3::from(placements[i].position));
    let radii = [0, 1, 2, 3].map(|i| placements[i].scale[1] * 0.5);
    let half = Vec3::from(spec.handling_body_dimensions);
    let com = Vec3::from(spec.com_offset);

    let (susp, eng, attribs, front, rear) = match handling {
        Some(h) => {
            let s = |n: &str, d: f32| h.suspension.get(n).unwrap_or(d);
            let susp = suspension::SuspensionAttribs {
                rest_displacement: s("SpringLength", 0.1),
                damping: s("Dampening", 3.5),
                upward_movement: s("UpwardMovement", 0.0725),
                downward_movement: s("DownwardMovement", 0.125),
                front_height: s("FrontHeight", 0.0),
                rear_height: s("RearHeight", 0.0),
                in_air_damping: s("InAirDamping", 30.0),
                max_pitch_damping_on_landing: s("MaxPitchDampingOnLanding", 0.6),
                max_roll_damping_on_landing: s("MaxRollDampingOnLanding", 1.0),
                max_vert_velocity_damping_on_landing: s("MaxVertVelocityDampingOnLanding", 0.1),
                time_to_damp_after_landing: s("TimeToDampAfterLanding", 0.1),
                traction_line_length: h.base.get("TractionLineLength").unwrap_or(0.2),
                body_mass: h.mass,
                weight_transfer_decay: [h.bodyroll.get("WeightTransferDecayX").unwrap_or(0.6), h.bodyroll.get("WeightTransferDecayZ").unwrap_or(0.8)],
                factor_of_weight: [h.bodyroll.get("FactorOfWeightX").unwrap_or(0.15), h.bodyroll.get("FactorOfWeightZ").unwrap_or(0.1)],
            };
            let e = &h.engine;
            let eng = engine::EngineAttribs {
                gear_ratios: e.gear_ratios,
                gear_up_rpm: e.gear_up_rpm,
                torque_scales: e.torque_scales,
                transmission_efficiency: e.transmission_efficiency,
                torque_fall_off_rpm: e.torque_fall_off_rpm,
                max_torque: e.max_torque,
                max_rpm: e.max_rpm,
                gear_change_time: e.gear_change_time,
                fly_wheel_inertia: e.fly_wheel_inertia,
                fly_wheel_friction: e.fly_wheel_friction,
                low_end_torque_factor: e.low_end_torque_factor,
                differential: e.differential,
            };
            let b = |n: &str, d: f32| h.base.get(n).unwrap_or(d);
            let curve = h.base.vec3("BrakeScaleToFactor").unwrap_or([5.0, 3.0, 5.0]);
            let attribs = car::CarAttribs {
                max_speed_mph: b("MaxSpeed", 170.0),
                down_force: b("DownForce", 17.0),
                down_force_lift_co: h.drift.get("WheelSlip").unwrap_or(0.25),
                linear_drag: b("LinearDrag", 0.1),
                magic_brake_turning: b("MagicBrakeFactorTurning", 1.0),
                magic_brake_straight: b("MagicBrakeFactorStraightLine", 1.0),
                brake_curve: curve,
                time_for_full_brake_recip: 1.0 / b("TimeForFullBrake", 4.0),
                low_speed_tyre_friction_tc: b("LowSpeedTyreFrictionTractionControl", 13.0),
                low_speed_throttle_tc: b("LowSpeedThrottleTractionControl", 13.0),
                power_to_front: b("PowerToFront", 0.0),
                power_to_rear: b("PowerToRear", 1.0),
                yaw_damping_roll_take_off: b("RollDampingOnTakeOff", 0.0025),
                wheel_long_force_height: h.bodyroll.get("WheelLongForceHeightOffset").unwrap_or(-0.2),
                wheel_lat_force_height: h.bodyroll.get("WheelLatForceHeightOffset").unwrap_or(-0.055),
                min_speed_for_drift_mph: h.drift.get("MinSpeedForDrift").unwrap_or(40.0),
            };
            let front = h.front_tyre().map_or_else(vehicle_sim::TyreParams::placeholder_front, tyre_params);
            let rear = h.rear_tyre().map_or_else(vehicle_sim::TyreParams::placeholder_rear, tyre_params);
            (susp, eng, attribs, front, rear)
        }
        None => (suspension::SuspensionAttribs::placeholder(), engine::EngineAttribs::placeholder(), car::CarAttribs::placeholder(), vehicle_sim::TyreParams::placeholder_front(), vehicle_sim::TyreParams::placeholder_rear()),
    };
    let mut c = car::Car::new(susp, positions, radii, half, com, Vec3::ZERO, eng, attribs, front, rear);
    if let Some(h) = handling {
        if let Some(sp) = h.steering_params() {
            c.steering_params = vehicle_sim::SteeringParams {
                max_angle: sp.max_angle.to_radians(),
                min_angle: sp.min_angle.to_radians(),
                speed_for_max: sp.speed_for_max_angle * 0.44704,
                speed_for_min: sp.speed_for_min_angle * 0.44704,
                rate: 5.0,
            };
        }
        if let Some(dp) = h.drift_params() {
            let dp = drift_params(dp);
            let st = vehicle_sim::drift::DriftState::new(&dp);
            c.drift = Some((dp, st));
        }
        if let Some(b) = h.boost_params() {
            let half_length = positions.iter().map(|p| p.z.abs()).fold(0.0, f32::max) + 0.5;
            let params = vehicle_sim::boost::BoostParams {
                max_speed_mph: b.max_boost_speed,
                acceleration: b.acceleration,
                kick_acceleration: b.kick_acceleration,
                kick_max_start_speed_mph: b.kick_max_start_speed,
                kick_min_time: b.kick_min_time,
                kick_max_time: b.kick_max_time,
                height_offset: b.height_offset,
                kick_height_offset: b.kick_height_offset,
                half_length,
            };
            c.boost = Some((params, vehicle_sim::boost::BoostState::new()));
        }
    }
    Ok(c)
}

/// The vehicle's handling data from its attribute vault (`VEH_<id>_AT.BIN`, resource type 0x1C).
fn load_handling(inst: &Install, vehicle: &str) -> Result<bp_vehicle::Handling> {
    let id = vehicle.strip_prefix("VEH_").and_then(|v| v.strip_suffix("_GR.BIN")).context("unexpected vehicle file name")?;
    let file = inst.file_index(&format!("VEHICLES/VEH_{id}_AT.BIN")).context("attribute file missing")?;
    let vault = *inst.ids_of_type(file, 0x1c)?.first().context("no attribute vault")?;
    bp_vehicle::parse_handling(&inst.load(vault, Some(file))?.main).context("incomplete handling set")
}

/// The car's chase-camera tuning from its attribute vault, when present.
fn load_camera(inst: &Install, vehicle: &str) -> Option<[f32; 17]> {
    let id = vehicle.strip_prefix("VEH_").and_then(|v| v.strip_suffix("_GR.BIN"))?;
    let file = inst.file_index(&format!("VEHICLES/VEH_{id}_AT.BIN"))?;
    let vault = *inst.ids_of_type(file, 0x1c).ok()?.first()?;
    bp_vehicle::parse_camera_external(&inst.load(vault, Some(file)).ok()?.main)
}

/// Something to show or hear because of a crash.
enum Fx {
    /// Sparks thrown from `pos` along `dir` (a hit or a scrape), `amount` 0..1.
    Spark { pos: Vec3, dir: Vec3, amount: f32 },
    Sound(audio::Sound, f32),
}

struct Spark {
    pos: Vec3,
    vel: Vec3,
    life: f32,
}

/// Short-lived glowing streaks. Positions are integrated on the CPU and drawn as tiny spikes.
#[derive(Default)]
struct Sparks {
    list: Vec<Spark>,
    mesh: Option<usize>,
    seed: u32,
}

impl Sparks {
    fn rand(&mut self) -> f32 {
        self.seed = self.seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        (self.seed >> 8) as f32 / (1u32 << 24) as f32
    }

    fn emit(&mut self, pos: Vec3, dir: Vec3, amount: f32) {
        let n = (amount.clamp(0.0, 1.0) * 14.0).ceil() as usize;
        for _ in 0..n {
            if self.list.len() > 600 {
                return;
            }
            let jitter = Vec3::new(self.rand() - 0.5, self.rand() * 0.6, self.rand() - 0.5) * 2.0;
            let speed = 3.0 + self.rand() * 9.0;
            let life = 0.25 + self.rand() * 0.55;
            self.list.push(Spark { pos, vel: (dir + jitter * 0.6).normalize_or_zero() * speed, life });
        }
    }

    fn update(&mut self, dt: f32) {
        for s in &mut self.list {
            s.vel.y -= 9.81 * dt;
            s.vel *= 1.0 - 0.6 * dt;
            s.pos += s.vel * dt;
            s.life -= dt;
        }
        self.list.retain(|s| s.life > 0.0);
    }

    fn instances(&self) -> Vec<InstanceMatrix> {
        self.list
            .iter()
            .map(|s| {
                let dir = s.vel.normalize_or_zero();
                let q = if dir == Vec3::ZERO { glam::Quat::IDENTITY } else { glam::Quat::from_rotation_arc(Vec3::Z, dir) };
                let len = 0.04 + s.vel.length() * 0.012;
                (Mat4::from_translation(s.pos) * Mat4::from_quat(q) * Mat4::from_scale(Vec3::new(0.02, 0.02, len))).to_cols_array()
            })
            .collect()
    }
}

/// A thin spike pointing along +z, bright orange.
fn spark_mesh() -> MeshData {
    let c = [255, 190, 70, 255];
    let v = |p: [f32; 3]| Vertex { pos: p, nrm: [0.0, 1.0, 0.0], uv: [0.0, 0.0], color: c };
    let vertices = vec![v([0.0, 0.0, 1.0]), v([-1.0, -1.0, 0.0]), v([1.0, -1.0, 0.0]), v([1.0, 1.0, 0.0]), v([-1.0, 1.0, 0.0])];
    let indices = vec![0, 1, 2, 0, 2, 3, 0, 3, 4, 0, 4, 1, 1, 3, 2, 1, 4, 3];
    MeshData { vertices, indices, slots: [Some(WHITE_TEXTURE), None, None, None], cutout: false, blend: false, detail: false }
}

/// The authored camera takes and their attribute vault from `CAMERAS.BUNDLE`.
fn load_camera_data(inst: &Install) -> Option<Arc<bp_ice::CameraData>> {
    let file = inst.file_index("CAMERAS.BUNDLE")?;
    let takes = *inst.ids_of_type(file, 0x41).ok()?.first()?;
    let vault = *inst.ids_of_type(file, 0x1c).ok()?.first()?;
    let take_blob = inst.load(takes, Some(file)).ok()?.main;
    let vault_main = inst.load(vault, Some(file)).ok()?.main;
    match bp_ice::CameraData::new(&take_blob, vault_main.to_vec()) {
        Ok(d) => {
            tracing::info!("camera takes: {}", d.takes.len());
            Some(Arc::new(d))
        }
        Err(e) => {
            tracing::warn!("CAMERAS.BUNDLE unreadable: {e}");
            None
        }
    }
}

/// The vehicle's deformation spec (sensors, tag points, driven points, parts).
fn load_deform_spec(inst: &Install, vehicle: &str) -> Option<std::sync::Arc<bp_deform::DeformationSpec>> {
    let id = vehicle.strip_prefix("VEH_").and_then(|v| v.strip_suffix("_GR.BIN"))?;
    let file = inst.file_index(&format!("VEHICLES/VEH_{id}_AT.BIN"))?;
    let at = *inst.ids_of_type(file, 0x1001c).ok()?.first()?;
    bp_deform::DeformationSpec::parse(&inst.load(at, Some(file)).ok()?.main).ok().map(std::sync::Arc::new)
}

/// A vehicle simulated on the collision world.
struct DropCar {
    deform: Option<bp_deform::solve::DeformState>,
    fx: Vec<Fx>,
    /// Graphics part index -> deformation IK part index.
    ik_of_mesh: Vec<Option<usize>>,
    parts_configured: bool,
    /// (body part, mesh within it) -> glass pane it draws.
    glass_of: HashMap<(usize, usize), usize>,
    /// Skin offsets frozen when a part came off (it keeps its dents).
    frozen: HashMap<usize, Vec<Vec3>>,
    /// Seconds the car stays in the crashing state after a hard hit (full-strength deformation).
    crash_timer: f32,
    /// The authored crash replay camera (None when CAMERAS.BUNDLE is missing).
    crash_dir: Option<bp_camera::crash::CrashDirector>,
    pending_hit: Option<bp_camera::crash::HitInfo>,
    crash_out: Option<bp_camera::crash::CrashOutput>,
    /// Simulation speed the replay asks for (1 = real time).
    sim_scale: f32,
    max_speed_mph: f32,
    half_extents: Vec3,
    speed_before_mph: f32,
    deform_dirty: bool,
    camera: bp_camera::ChaseCamera,
    cam_pose: Option<bp_camera::CameraPose>,
    cam_collision: bp_camera::CameraCollision,
    /// Width / height of the window, for the camera's collision box.
    aspect: f32,
    /// Camera pose one fixed step earlier, for blending between steps.
    cam_prev: Option<bp_camera::CameraPose>,
    prev_pos: Vec3,
    prev_rot: glam::Quat,
    /// Fraction of a fixed step the renderer is past the last simulated one.
    alpha: f32,
    look_stick: (f32, f32),
    look_back: bool,
    time_in_air: f32,
    seen_impact_step: u64,
    body: Vec<Placed>,
    wheel_model: u64,
    wheel_file: u32,
    placements: [bp_vehicle::WheelPlacement; 4],
    sim: vehicle_sim::any_car::AnyCar,
    /// Centre of mass height above the model origin (ground contact plane) at rest.
    com_h: f32,
    ground: CollisionWorld,
    trace: Vec<String>,
    clock: platform::clock::FixedClock,
}

const SIM_HZ: u32 = 60;

impl DropCar {
    /// Advance the chase camera by one rendered frame.
    fn update_camera(&mut self, dt: f32, stick: (f32, f32), look_back: bool) {
        let sim = &self.sim;
        let rot = glam::Mat3::from_quat(sim.rot());
        let origin = sim.pos() - rot.y_axis * self.com_h;
        let v = sim.lin_vel();
        let mph = sim.forward_speed() / bp_camera::MPH_TO_MPS;
        let airborne = sim.airborne();
        self.time_in_air = if airborne { self.time_in_air + dt } else { 0.0 };
        let mut hardest = 0.0;
        if let Some(imp) = sim.last_impact() {
            if imp.step != self.seen_impact_step {
                self.seen_impact_step = imp.step;
                hardest = imp.closing_speed * 1500.0;
            }
        }
        let (drift_label, drift_scale) = sim.drift_info().unzip();
        let _ = drift_label;
        let view = bp_camera::CarView {
            eye_target: bp_camera::Frame { r: rot, t: origin },
            linear_velocity: v,
            speed_mph: mph,
            reverse_gear: sim.gear() == 0 && sim.forward_speed() < -0.5,
            crashing: self.crash_timer > 0.0,
            abs_drift_scale: drift_scale.map_or(0.0, f32::abs),
            time_in_air: self.time_in_air,
            all_wheels_off_ground: airborne,
            ground_distance: None,
            hardest_impact: hardest,
            time_boosting: sim.time_boosting(),
            max_boost_speed_mph: sim.max_boost_speed_mph(),
            look_extent: Vec3::new(0.95, 0.6, 2.3),
        };
        self.camera.stick = stick;
        self.camera.want_lookback = look_back;
        self.cam_prev = self.cam_pose.or(None);
        let mut pose = self.camera.update(&view, dt);
        {
            // keep the camera out of walls (the original starts its line tests at the car)
            let ground = &self.ground;
            let ray = |from: Vec3, to: Vec3| -> Option<(Vec3, Vec3)> {
                let d = to - from;
                let len = d.length();
                if len < 1e-4 {
                    return None;
                }
                ground.raycast(from.to_array(), (d / len).to_array(), len).map(|h| (Vec3::from(h.point), Vec3::from(h.normal)))
            };
            let target = origin + Vec3::Y * 0.6;
            self.cam_collision.resolve(&mut pose.frame, pose.fov_deg, self.aspect, target, &ray);
        }
        self.cam_pose = Some(pose);
        if self.cam_prev.is_none() {
            self.cam_prev = self.cam_pose;
        }
    }

    /// Body position and orientation as drawn: blended between the last two fixed steps.
    fn render_pose(&self) -> (Vec3, glam::Quat) {
        let a = self.alpha.clamp(0.0, 1.0);
        (self.prev_pos.lerp(self.sim.pos(), a), self.prev_rot.slerp(self.sim.rot(), a))
    }

    /// The chase camera as drawn: blended between the last two fixed steps.
    fn render_camera(&self) -> Option<bp_camera::CameraPose> {
        let (cur, prev) = (self.cam_pose?, self.cam_prev?);
        let a = self.alpha.clamp(0.0, 1.0);
        let q = glam::Quat::from_mat3(&prev.frame.r).slerp(glam::Quat::from_mat3(&cur.frame.r), a);
        Some(bp_camera::CameraPose {
            frame: bp_camera::Frame { r: glam::Mat3::from_quat(q), t: prev.frame.t.lerp(cur.frame.t, a) },
            fov_deg: prev.fov_deg + (cur.fov_deg - prev.fov_deg) * a,
        })
    }

    /// Feed this step's sensor-sphere contacts with the world to the deformation model. Uses the
    /// velocity before the step, at the pose the step is about to reach.
    fn deform_contacts(&mut self, dt: f32) {
        let wheel_mats = [0, 1, 2, 3].map(|i| self.wheel_matrix(i));
        let spin = [0, 1, 2, 3].map(|i| self.sim.wheel_omega(i));
        let Some(def) = &mut self.deform else { return };
        let Some((mass, inv_i)) = self.sim.mass_and_inverse_inertia() else { return };
        let rot = glam::Mat3::from_quat(self.sim.rot());
        let pos = self.sim.pos();
        let (lin, ang) = (self.sim.lin_vel(), self.sim.ang_vel());
        let upright = rot.y_axis.y > 0.5;
        let origin = Vec3::from(def.spec.mesh_offset) - Vec3::new(0.0, self.com_h, 0.0);
        self.crash_timer = (self.crash_timer - dt).max(0.0);
        let crash_speed = self.sim.crash_speed_mps();
        self.speed_before_mph = lin.length() / bp_camera::MPH_TO_MPS;
        let predicted = pos + lin * dt;
        for i in 0..def.spec.sensors.len() {
            let radius = def.spec.sensors[i].radius;
            let centre = predicted + rot * (Vec3::from(def.centres[i]) + origin);
            for c in self.ground.sphere_contacts(centre.to_array(), radius, 3) {
                let n = Vec3::from(c.normal);
                if upright && n.y > 0.7 {
                    continue; // the suspension owns the road
                }
                let point = Vec3::from(c.point);
                let r = point - pos;
                let vel_at = lin + ang.cross(r);
                let vn = vel_at.dot(n);
                let slide = vel_at - n * vn;
                if slide.length() > 6.0 {
                    // scraping along a wall
                    self.fx.push(Fx::Spark { pos: point, dir: (-slide).normalize_or_zero() + n * 0.4, amount: (slide.length() / 40.0).min(0.6) });
                    self.fx.push(Fx::Sound(audio::Sound::Crunch, (slide.length() / 50.0).min(0.5)));
                }
                if vn >= -0.05 {
                    continue;
                }
                if -vn > 3.0 {
                    let k = (-vn / 25.0).min(1.0);
                    self.fx.push(Fx::Sound(audio::Sound::Impact, 0.3 + 0.7 * k));
                    self.fx.push(Fx::Spark { pos: point, dir: n + slide.normalize_or_zero() * 0.3, amount: k });
                }
                let d = 1.0 / mass + n.dot((inv_i * r.cross(n)).cross(r));
                let j = -vn / d;
                if crash_speed.is_some_and(|s| -vn >= s) {
                    if self.crash_timer <= 0.0 {
                        self.pending_hit = Some(bp_camera::crash::HitInfo { normal_out: -n, speed_mph: lin.length() / bp_camera::MPH_TO_MPS, vs_wall: true });
                    }
                    self.crash_timer = 6.0;
                }
                let local = rot.transpose() * (n * j);
                let imp = bp_deform::solve::Impulse {
                    local: local.to_array(),
                    inv_inertia: d,
                    speed: -vn,
                    dt,
                    set: bp_deform::solve::AbsorptionSet::Normal,
                    crashing: self.crash_timer > 0.0,
                };
                def.apply_impulse(i, &imp);
                self.deform_dirty = true;
            }
        }
        def.update();
        let frame = bp_deform::parts::CarFrame { rot, pos, lin, ang };
        let ground = &self.ground;
        let world = |p: Vec3, r: f32| -> Vec<(Vec3, Vec3, f32)> {
            ground.sphere_contacts(p.to_array(), r, 2).into_iter().map(|c| (Vec3::from(c.point), Vec3::from(c.normal), c.depth)).collect()
        };
        if self.parts_configured {
            for e in def.step_parts(&frame, self.crash_timer > 0.0, dt, &world) {
                tracing::info!("part {} (type {}) {} at {:.1?}", e.part, e.part_type, if e.hinged { "hinged loose" } else { "torn off" }, e.position);
                self.fx.push(Fx::Sound(audio::Sound::Clang, if e.hinged { 0.5 } else { 0.8 }));
                self.fx.push(Fx::Spark { pos: e.position, dir: Vec3::Y, amount: 0.7 });
                self.deform_dirty = true;
            }
            for i in def.step_wheels(&frame, self.crash_timer > 0.0, false, wheel_mats, spin) {
                tracing::info!("wheel {i} torn off");
                self.sim.detach_wheel(i);
                self.fx.push(Fx::Sound(audio::Sound::WheelRip, 0.9));
                self.fx.push(Fx::Spark { pos: wheel_mats[i].w_axis.truncate(), dir: Vec3::Y, amount: 1.0 });
                self.deform_dirty = true;
            }
            for (pane, st) in def.update_glass() {
                tracing::info!("glass pane {pane} is now {st:?}");
                self.fx.push(Fx::Sound(if st == bp_deform::parts::GlassState::Smashed { audio::Sound::GlassSmash } else { audio::Sound::GlassCrack }, 0.6));
                self.deform_dirty = true;
            }
            def.step_free_parts(dt, Some(&frame), &world);
        }
    }

    /// Debug aid: hit the car with a synthetic impact and let the part model settle.
    fn debug_dent(&mut self, speed: f32, side: &str) {
        let mut frame = self.car_frame();
        let wheel_mats = [0, 1, 2, 3].map(|i| self.wheel_matrix(i));
        let spin = [0, 1, 2, 3].map(|i| self.sim.wheel_omega(i));
        let mut gone: Vec<usize> = Vec::new();
        let ground = &self.ground;
        let world = |p: Vec3, r: f32| -> Vec<(Vec3, Vec3, f32)> {
            ground.sphere_contacts(p.to_array(), r, 2).into_iter().map(|c| (Vec3::from(c.point), Vec3::from(c.normal), c.depth)).collect()
        };
        let Some(d) = &mut self.deform else { return };
        let (axis, pick): (Vec3, fn(&[f32; 3]) -> f32) = match side {
            "rear" => (Vec3::Z, |o| -o[2]),
            "left" => (Vec3::NEG_X, |o| o[0]),
            "right" => (Vec3::X, |o| -o[0]),
            _ => (Vec3::NEG_Z, |o| o[2]),
        };
        let best = (0..d.spec.sensors.len()).map(|i| pick(&d.spec.sensors[i].offset)).fold(f32::MIN, f32::max);
        let hit: Vec<usize> = (0..d.spec.sensors.len()).filter(|&i| pick(&d.spec.sensors[i].offset) > best - 0.5).collect();
        let mass = 1360.0f32;
        for _ in 0..(speed as u32 + 4) {
            frame.lin = frame.rot.z_axis * speed;
            for &i in &hit {
                let imp = bp_deform::solve::Impulse { local: (axis * mass * speed * 0.6 / hit.len() as f32).to_array(), inv_inertia: 1.5 / mass, speed, dt: 1.0 / 60.0, set: bp_deform::solve::AbsorptionSet::Normal, crashing: true };
                d.apply_impulse(i, &imp);
            }
            d.update();
            for e in d.step_parts(&frame, true, 1.0 / 60.0, &world) {
                tracing::info!("part {} (type {}) {}", e.part, e.part_type, if e.hinged { "hinged loose" } else { "torn off" });
            }
            gone.extend(d.step_wheels(&frame, true, false, wheel_mats, spin));
            for (pane, st) in d.update_glass() {
                tracing::info!("glass pane {pane} is now {st:?}");
            }
        }
        frame.lin = Vec3::ZERO;
        for _ in 0..120 {
            d.step_parts(&frame, false, 1.0 / 60.0, &world);
            d.update_glass();
            d.step_free_parts(1.0 / 60.0, Some(&frame), &world);
        }
        for i in gone {
            tracing::info!("wheel {i} torn off");
            self.sim.detach_wheel(i);
        }
        self.deform_dirty = true;
    }

    /// Advance the crash replay camera by one rendered frame of `dt` real seconds in which the
    /// simulation ran `steps` fixed steps.
    fn update_crash_cam(&mut self, dt: f32, steps: u32) {
        let Some(dir) = self.crash_dir.as_mut() else {
            self.crash_out = None;
            self.sim_scale = 1.0;
            return;
        };
        let rot = glam::Mat3::from_quat(self.sim.rot());
        let origin = self.sim.pos() - rot.y_axis * self.com_h;
        let car = bp_camera::Frame { r: rot, t: origin };
        let ground = &self.ground;
        let ray = |from: Vec3, to: Vec3| -> Option<(Vec3, Vec3)> {
            let d = to - from;
            let len = d.length();
            if len < 1e-4 {
                return None;
            }
            ground.raycast(from.to_array(), (d / len).to_array(), len).map(|h| (Vec3::from(h.point), Vec3::from(h.normal)))
        };
        let down = ground.raycast(self.sim.pos().to_array(), [0.0, -1.0, 0.0], 3.0).map(|h| Vec3::from(h.normal));
        let gameplay = self.cam_pose.unwrap_or(bp_camera::CameraPose { frame: car, fov_deg: 90.0 });
        let input = bp_camera::crash::CrashInput {
            dt_game: dt,
            dt_sim: steps as f32 / SIM_HZ as f32,
            crashing: self.crash_timer > 0.0,
            hit: self.pending_hit.take(),
            car,
            car_up_ground_normal: down,
            max_speed_mph: self.max_speed_mph,
            half_extents: self.half_extents,
            gameplay,
            ray: &ray,
            random: 0.0,
        };
        self.crash_out = dir.update(&input);
        self.sim_scale = self.crash_out.map_or(1.0, |o| o.sim_time_scale);
    }

    /// Debug aid: start a crash now and run the replay for `seconds` of real time.
    fn debug_crash(&mut self, speed_mph: f32, seconds: f32) {
        let rot = glam::Mat3::from_quat(self.sim.rot());
        self.pending_hit = Some(bp_camera::crash::HitInfo { normal_out: rot.z_axis, speed_mph, vs_wall: true });
        self.crash_timer = 6.0;
        let frames = (seconds * 60.0) as u32;
        for _ in 0..frames {
            let n = self.clock.advance(Duration::from_secs_f32(self.sim_scale / 60.0));
            self.step(n);
            self.update_crash_cam(1.0 / 60.0, n);
        }
    }

    fn car_frame(&self) -> bp_deform::parts::CarFrame {
        bp_deform::parts::CarFrame { rot: glam::Mat3::from_quat(self.sim.rot()), pos: self.sim.pos(), lin: self.sim.lin_vel(), ang: self.sim.ang_vel() }
    }

    fn step(&mut self, n: u32) {
        for _ in 0..n {
            self.prev_pos = self.sim.pos();
            self.prev_rot = self.sim.rot();
            self.deform_contacts(1.0 / SIM_HZ as f32);
            self.step_once();
            // the chase camera runs on the same fixed step as the car, as in the original
            self.update_camera(1.0 / SIM_HZ as f32, self.look_stick, self.look_back);
        }
    }

    fn step_once(&mut self) {
        let DropCar { sim, ground, trace, .. } = self;
        let g = |o: [f32; 3], d: [f32; 3], max: f32| ground.raycast(o, d, max).map(|h| (h.t, h.normal));
        for _ in 0..1 {
            sim.step(1.0 / SIM_HZ as f32, &g);
            if trace.len() < 200_000 {
                let (p, q, v, w) = (sim.pos(), sim.rot(), sim.lin_vel(), sim.ang_vel());
                let (hits, crashed) = sim.crash_counts();
                trace.push(format!(
                    "{},{:.5},{:.5},{:.5},{:.6},{:.6},{:.6},{:.6},{:.5},{:.5},{:.5},{:.5},{:.5},{:.5},{:.4},{:.4},{:.4},{:.4},{:.4},{},{:.1},{:.4},{},{}",
                    sim.steps(), p.x, p.y, p.z, q.x, q.y, q.z, q.w, v.x, v.y, v.z, w.x, w.y, w.z,
                    sim.wheel_compression(0), sim.wheel_compression(1), sim.wheel_compression(2), sim.wheel_compression(3),
                    sim.forward_speed(), sim.gear(), sim.rpm(), sim.steer_angle(),
                    hits, crashed as u8
                ));
            }
        }
    }

    /// Model-to-world matrices of everything the car is made of right now.
    fn placed(&self) -> Vec<Placed> {
        let (rp, rr) = self.render_pose();
        let world = Mat4::from_rotation_translation(rr, rp) * Mat4::from_translation(Vec3::new(0.0, -self.com_h, 0.0));
        let frame = self.car_frame();
        let mut out: Vec<Placed> = self
            .body
            .iter()
            .enumerate()
            .map(|(k, p)| {
                let loose = self.deform.as_ref().zip(self.ik_of_mesh.get(k).copied().flatten()).and_then(|(d, ip)| d.part_world_matrix(ip, &frame));
                Placed { model: p.model, file: p.file, matrix: loose.unwrap_or(world * p.matrix) }
            })
            .collect();
        for i in 0..4 {
            out.push(Placed { model: self.wheel_model, file: self.wheel_file, matrix: self.wheel_matrix(i) });
        }
        out
    }

    /// Where wheel `i` is drawn: on its hub (spinning, steered, pushed around by a wreck) or,
    /// once torn off, wherever it has rolled to.
    fn wheel_matrix(&self, i: usize) -> Mat4 {
        if let Some(m) = self.deform.as_ref().and_then(|d| d.wheel_world_matrix(i)) {
            return m;
        }
        let sim = &self.sim;
        let (rp, rr) = self.render_pose();
        let world = Mat4::from_rotation_translation(rr, rp) * Mat4::from_translation(Vec3::new(0.0, -self.com_h, 0.0));
        let w = &self.placements[i];
        let vis = self.deform.as_ref().map(|d| d.wheel_visual(i, self.crash_timer > 0.0)).unwrap_or_default();
        let hub = sim.hub_now(i) + Vec3::Y * self.com_h + vis.shift;
        let flipped = w.position[0] < 0.0;
        let flip = if flipped { Mat4::from_rotation_y(std::f32::consts::PI) } else { Mat4::IDENTITY };
        let spin = sim.wheel_rotation(i) * if flipped { -1.0 } else { 1.0 };
        let steer = if i < 2 && vis.twist == 0.0 && vis.buckle == 0.0 { sim.steer_angle() } else { 0.0 };
        world
            * Mat4::from_translation(hub)
            * Mat4::from_rotation_y(steer)
            * flip
            * Mat4::from_rotation_y(vis.twist)
            * Mat4::from_rotation_x(spin)
            * Mat4::from_rotation_z(vis.buckle)
            * Mat4::from_scale(Vec3::from(w.scale))
    }
}

enum Content {
    Vehicle(Vec<Placed>),
    World(WorldIndex),
}

// ---------------------------------------------------------------- GPU model cache

/// Rest vertices and skin bindings of a deformable vehicle mesh.
struct SkinSource {
    vertices: Vec<Vertex>,
    skin: Vec<bp_model::SkinVertex>,
}

struct GpuModel {
    meshes: Vec<usize>,
    /// Same length as `meshes`: skin data of deformable vehicle meshes.
    skins: Vec<Option<SkinSource>>,
    center: Vec3,
    radius: f32,
    /// Approximate GPU bytes of the meshes.
    bytes: usize,
    /// Texture keys this model's meshes reference.
    textures: Vec<u64>,
    last_used: std::cell::Cell<u64>,
}

struct Streamer {
    loader: ModelLoader<'static>,
    gpu: HashMap<(u64, usize), Option<Rc<GpuModel>>>,
    lod_counts: HashMap<u64, usize>,
    tex_bytes: HashMap<u64, usize>,
    loaded_models: usize,
    skipped_meshes: usize,
    hidden_white: usize,
    frame: u64,
    /// texture key -> (meshes using it, bytes)
    tex_refs: HashMap<u64, (usize, usize)>,
    gpu_bytes: usize,
    evicted_models: usize,
    /// Bundles holding vehicle parts: their vertex colours are not tints, and body paint is
    /// applied from `paint`.
    vehicle_files: HashSet<u32>,
    /// The wheel bundle of the simulated car, if any.
    wheel_file: Option<u32>,
    paint: [u8; 4],
}

/// Shader ids (from the material's shader import) of vehicle body paint: the variant with a
/// detail map first (AO in slot 2) and the one that starts with AO. LIKELY, seen on CARBB1GT.
const PAINT_SHADER_WITH_DETAIL: u64 = 1459396746;
/// Road-like shader: slot 1 is a grain layer that multiplies the base colour. LIKELY.
const DETAIL_SHADER: u64 = 1337901917;
const DETAIL_SHADER_2: u64 = 2393013115;
const PAINT_SHADER_AO_FIRST: u64 = 22891915;

fn is_paint_shader(s: u64) -> bool {
    s == PAINT_SHADER_WITH_DETAIL || s == PAINT_SHADER_AO_FIRST
}

/// Approximate GPU memory allowed for streamed meshes and textures.
fn gpu_budget() -> usize {
    std::env::var("BP_GPU_BUDGET_MB").ok().and_then(|v| v.parse::<usize>().ok()).unwrap_or(1536) << 20
}

impl Streamer {
    fn to_mesh_data(m: &bp_world::PreparedMesh, vehicle: Option<[u8; 4]>) -> MeshData {
        let d = &m.mesh;
        let mut slots = m.slots;
        // Vehicle vertex colours hold other data (they render as rainbow noise), so they are not
        // used as tints. Body-paint materials: slot 1 is a fine detail/normal-like map and the
        // ambient-occlusion map is next to it; draw paint colour x AO (paint colour itself is a
        // shader constant that is not decoded, hence the `--paint` option).
        let colour = |i: usize| match vehicle {
            None => d.colors[i],
            Some(paint) => if m.shader.is_some_and(is_paint_shader) { paint } else { [255, 255, 255, 255] },
        };
        if vehicle.is_some() && m.shader == Some(PAINT_SHADER_WITH_DETAIL) {
            slots[0] = slots[1];
        }
        let mut vertices: Vec<Vertex> = (0..d.positions.len())
            .map(|i| Vertex { pos: d.positions[i], nrm: d.normals[i], uv: d.uvs[i], color: colour(i) })
            .collect();
        if std::env::var_os("BP_BIG_MESHES").is_some() && vehicle.is_none() {
            let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
            for p in &d.positions {
                lo = lo.min(Vec3::from(*p));
                hi = hi.max(Vec3::from(*p));
            }
            if (hi - lo).max_element() > 100.0 {
                eprintln!("bigmesh shader {:?} extent {:?} y {:.2}..{:.2} cutout={} blend={}", m.shader, (hi - lo).to_array(), lo.y, hi.y, m.cutout, m.blend);
            }
        }
        if std::env::var_os("BP_SHADER_TINT").is_some() && vehicle.is_none() {
            // debug: flat colour per shader id; prints the table as shaders are first seen
            let sh = m.shader.unwrap_or(0);
            let c = hash_colour((sh ^ (sh >> 8) ^ (sh >> 16)) as u8);
            eprintln!("shader {sh} -> rgb {:?} blend={} cutout={}", &c[..3], m.blend, m.cutout);
            for v in &mut vertices {
                v.color = c;
            }
            slots = [Some(WHITE_TEXTURE), None, None, None];
        }
        MeshData { vertices, indices: d.indices.clone(), slots, cutout: m.cutout, blend: m.blend, detail: m.shader.is_some_and(|s| s == DETAIL_SHADER || s == DETAIL_SHADER_2 || s == 3299356349) && m.slots[1].is_some() && vehicle.is_none() }
    }

    /// Free least-recently-used models (and textures nothing else uses) when over budget.
    /// Models used this frame are never evicted.
    fn evict(&mut self, scene: &mut Scene) {
        let budget = gpu_budget();
        if self.gpu_bytes <= budget {
            return;
        }
        let target = budget / 4 * 3;
        let mut candidates: Vec<(u64, Rc<GpuModel>)> = Vec::new();
        for g in self.gpu.values().flatten() {
            if g.last_used.get() < self.frame && !candidates.iter().any(|(_, c)| Rc::ptr_eq(c, g)) {
                candidates.push((g.last_used.get(), g.clone()));
            }
        }
        candidates.sort_by_key(|(t, _)| *t);
        for (_, g) in candidates {
            if self.gpu_bytes <= target {
                break;
            }
            for &m in &g.meshes {
                scene.remove_mesh(m);
            }
            self.gpu_bytes -= g.bytes;
            for k in &g.textures {
                if let Some(e) = self.tex_refs.get_mut(k) {
                    e.0 -= 1;
                    if e.0 == 0 {
                        self.gpu_bytes -= e.1;
                        scene.remove_texture(*k);
                        self.loader.forget_texture(*k);
                        self.tex_refs.remove(k);
                    }
                }
            }
            self.gpu.retain(|_, v| v.as_ref().is_none_or(|x| !Rc::ptr_eq(x, &g)));
            self.evicted_models += 1;
        }
    }

    /// Get (loading if needed and allowed by `deadline`) a model at the wanted LOD.
    fn get(
        &mut self,
        r: &Renderer,
        scene: &mut Scene,
        model: u64,
        file: u32,
        lod: usize,
        deadline: Option<Instant>,
    ) -> Option<Rc<GpuModel>> {
        let lod = self.lod_counts.get(&model).map_or(lod, |&n| lod.min(n.saturating_sub(1)));
        if let Some(g) = self.gpu.get(&(model, lod)) {
            if let Some(m) = g {
                m.last_used.set(self.frame);
            }
            return g.clone();
        }
        if deadline.is_some_and(|d| Instant::now() > d) {
            return None; // over budget: try again next frame
        }
        let prepared: Option<PreparedModel> = self.loader.load(model, file, lod);
        for (key, t) in self.loader.take_new_textures() {
            self.tex_bytes.insert(key, t.rgba.len());
            if !scene.has_texture(key) {
                scene.add_texture(r, key, &TextureData { width: t.width, height: t.height, rgba: t.rgba });
            }
        }
        let result = prepared.map(|p| {
            self.lod_counts.insert(model, p.lod_count);
            self.skipped_meshes += p.skipped_meshes;
            self.hidden_white += p.hidden_white_meshes;
            self.loaded_models += 1;
            let mut bytes = 0;
            let mut textures: Vec<u64> = Vec::new();
            let mut skins: Vec<Option<SkinSource>> = Vec::new();
            let meshes = p
                .meshes
                .iter()
                .map(|m| {
                    bytes += m.mesh.positions.len() * std::mem::size_of::<Vertex>() + m.mesh.indices.len() * 4;
                    for k in m.slots.iter().flatten() {
                        if !textures.contains(k) {
                            textures.push(*k);
                        }
                    }
                    if std::env::var_os("BP_MESH_DEBUG").is_some() && self.vehicle_files.contains(&file) {
                        eprintln!("mesh file {file} model {model:#x}: verts {} cutout {} blend {} shader {:?} slots {:?}", m.mesh.positions.len(), m.cutout, m.blend, m.shader, m.slots);
                    }
                    let mut data = Self::to_mesh_data(m, self.vehicle_files.contains(&file).then_some(self.paint));
                    if let Some(h) = std::env::var("BP_HIDE_SHADER").ok().and_then(|v| v.parse::<u64>().ok()) {
                        if self.vehicle_files.contains(&file) && m.shader == Some(h) {
                            data.indices = vec![0, 0, 0];
                        }
                    }
                    if self.wheel_file == Some(file) {
                        data.cutout = false; // tyre and rim textures keep other data in alpha
                    }
                    let id = scene.add_mesh(r, &data);
                    skins.push(self.vehicle_files.contains(&file).then(|| SkinSource { vertices: data.vertices.clone(), skin: m.mesh.skin.clone() }));
                    id
                })
                .collect();
            for k in &textures {
                let tb = self.tex_bytes.get(k).copied().unwrap_or(0);
                let e = self.tex_refs.entry(*k).or_insert((0, tb));
                if e.0 == 0 {
                    self.gpu_bytes += e.1;
                }
                e.0 += 1;
            }
            self.gpu_bytes += bytes;
            Rc::new(GpuModel {
                meshes,
                skins,
                center: Vec3::new(p.sphere[0], p.sphere[1], p.sphere[2]),
                radius: p.sphere[3],
                bytes,
                textures,
                last_used: std::cell::Cell::new(self.frame),
            })
        });
        // Key under the LOD actually loaded so repeated requests share one copy.
        let effective = self.lod_counts.get(&model).map_or(lod, |&n| lod.min(n.saturating_sub(1)));
        self.gpu.insert((model, effective), result.clone());
        if effective != lod {
            self.gpu.insert((model, lod), result.clone());
        }
        result
    }
}

// ---------------------------------------------------------------- cameras

fn dir_from(yaw: f32, pitch: f32) -> Vec3 {
    Vec3::new(
        pitch.to_radians().cos() * yaw.to_radians().sin(),
        pitch.to_radians().sin(),
        pitch.to_radians().cos() * yaw.to_radians().cos(),
    )
}

struct Orbit {
    yaw: f32,
    pitch: f32,
    dist: f32,
    center: Vec3,
    radius: f32,
    near: f32,
    far: f32,
}

impl Orbit {
    fn eye(&self) -> Vec3 {
        self.center + dir_from(self.yaw, self.pitch) * self.dist
    }

    fn view_proj(&self, aspect: f32) -> Mat4 {
        let view = Mat4::look_at_rh(self.eye(), self.center, Vec3::Y);
        Mat4::perspective_rh(45f32.to_radians(), aspect, self.near, self.far) * view
    }
}

/// Free-fly camera: `forward = dir_from(yaw, pitch)`.
struct Fly {
    eye: Vec3,
    yaw: f32,
    pitch: f32,
}

impl Fly {
    fn view_proj(&self, aspect: f32, far: f32) -> Mat4 {
        let view = Mat4::look_at_rh(self.eye, self.eye + dir_from(self.yaw, self.pitch), Vec3::Y);
        Mat4::perspective_rh(60f32.to_radians(), aspect, 0.3, far) * view
    }
}

/// Frustum planes (normalised) from a view-projection matrix.
fn frustum(vp: Mat4) -> [Vec4; 6] {
    let r = |i: usize| vp.row(i);
    let mut p = [r(3) + r(0), r(3) - r(0), r(3) + r(1), r(3) - r(1), r(3) + r(2), r(3) - r(2)];
    for pl in &mut p {
        *pl /= pl.truncate().length().max(1e-6);
    }
    p
}

fn sphere_visible(planes: &[Vec4; 6], c: Vec3, r: f32) -> bool {
    planes.iter().all(|p| p.truncate().dot(c) + p.w >= -r)
}

// ---------------------------------------------------------------- app

struct App {
    cli: Cli,
    content: Content,
    streamer: Streamer,
    inst: &'static Install,
    overlay: Overlay,
    drop: Option<DropCar>,
    window: Option<Arc<Window>>,
    renderer: Option<Renderer>,
    scene: Option<Scene>,
    orbit: Orbit,
    chase: bool,
    crash_cam_enabled: bool,
    audio: Option<audio::Audio>,
    sparks: Sparks,
    fly: Option<Fly>,
    keys: HashSet<KeyCode>,
    last_frame: Instant,
    frame_times: Vec<f32>,
    started: Instant,
    all_frames: Vec<f32>,
    last_title: Instant,
    mode: Mode,
    lod: usize,
    dragging: bool,
    last_cursor: Option<PhysicalPosition<f64>>,
    error: Option<anyhow::Error>,
}

impl App {
    fn camera(&self, aspect: f32) -> (Mat4, Vec3) {
        if self.fly.is_none() && self.chase {
            let replay = self.drop.as_ref().and_then(|d| d.crash_out).map(|o| o.pose);
            if let Some(pose) = replay.or_else(|| self.drop.as_ref().and_then(|d| d.render_camera())) {
                let eye = pose.frame.t;
                let view = Mat4::look_to_rh(eye, pose.frame.z(), pose.frame.y());
                // the authored field of view is horizontal
                let vfov = 2.0 * ((pose.fov_deg.to_radians() * 0.5).tan() / aspect).atan();
                let near = self.drop.as_ref().map_or(self.orbit.near, |d| d.cam_collision.near).max(0.05);
                return (Mat4::perspective_rh(vfov, aspect, near, self.orbit.far) * view, eye);
            }
        }
        match &self.fly {
            Some(f) => (f.view_proj(aspect, self.cli.draw_distance * 2.0 + 200.0), f.eye),
            None => (self.orbit.view_proj(aspect), self.orbit.eye()),
        }
    }

    /// Skin the car's body meshes with the current deformation and upload them.
    fn upload_deformation(&mut self) {
        let (Some(r), Some(scene), Some(car)) = (&self.renderer, &mut self.scene, &mut self.drop) else { return };
        let Some(def) = &mut car.deform else { return };
        if !car.parts_configured {
            // the part model needs each panel's placement and box, which come from its loaded mesh
            let mut geometry: Vec<Option<bp_deform::parts::PartGeometry>> = vec![None; def.spec.parts.len()];
            let mut all = true;
            for (k, p) in car.body.iter().enumerate() {
                let Some(ip) = car.ik_of_mesh.get(k).copied().flatten() else { continue };
                let Some(g) = self.streamer.get(r, scene, p.model, p.file, self.lod, None) else {
                    all = false;
                    continue;
                };
                let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
                for s in g.skins.iter().flatten() {
                    for v in &s.vertices {
                        lo = lo.min(Vec3::from(v.pos));
                        hi = hi.max(Vec3::from(v.pos));
                    }
                }
                geometry[ip] = Some(bp_deform::parts::PartGeometry { placement: p.matrix, bounds: (lo.x <= hi.x).then_some((lo, hi)) });
            }
            if all {
                def.configure_parts(geometry, Vec3::new(0.0, car.com_h, 0.0));
                car.parts_configured = true;
                // match each glass pane with the window mesh nearest to it (same place, same facing)
                for pi in 0..def.spec.glass.len() {
                    let centre = def.glass_centre(pi);
                    let pn = Vec3::from(def.spec.glass[pi].normal);
                    let mut best: Option<(f32, (usize, usize))> = None;
                    for (k, p) in car.body.iter().enumerate() {
                        let Some(g) = self.streamer.get(r, scene, p.model, p.file, self.lod, None) else { continue };
                        for (mi, src) in g.skins.iter().enumerate() {
                            let Some(src) = src else { continue };
                            if src.vertices.is_empty() || car.glass_of.contains_key(&(k, mi)) {
                                continue;
                            }
                            let n = src.vertices.len() as f32;
                            let c = src.vertices.iter().fold(Vec3::ZERO, |a, v| a + Vec3::from(v.pos)) / n;
                            let nrm = src.vertices.iter().fold(Vec3::ZERO, |a, v| a + Vec3::from(v.nrm)).normalize_or_zero();
                            let (lo, hi) = src.vertices.iter().fold((Vec3::splat(f32::MAX), Vec3::splat(f32::MIN)), |(l, h), v| (l.min(Vec3::from(v.pos)), h.max(Vec3::from(v.pos))));
                            if (hi - lo).length() > 2.0 {
                                continue;
                            }
                            let cm = p.matrix.transform_point3(c);
                            let nm = (glam::Mat3::from_mat4(p.matrix) * nrm).normalize_or_zero();
                            let score = (cm - centre).length() + 0.5 * (1.0 - nm.dot(pn).abs());
                            if best.is_none_or(|(b, _)| score < b) {
                                best = Some((score, (k, mi)));
                            }
                        }
                    }
                    if let Some((score, key)) = best.filter(|(s, _)| *s < 0.5) {
                        tracing::info!("glass pane {pi} -> body part {} mesh {} (score {score:.2})", key.0, key.1);
                        car.glass_of.insert(key, pi);
                    }
                }
            }
        }
        let displaced = def.max_displacement() > 1e-4;
        if !displaced && !car.deform_dirty {
            return;
        }
        car.deform_dirty = displaced;
        let live: Vec<Vec3> = def.skin_offsets().into_iter().map(Vec3::from).collect();
        for (k, p) in car.body.iter().enumerate() {
            let Some(g) = self.streamer.get(r, scene, p.model, p.file, self.lod, None) else { continue };
            let ik = car.ik_of_mesh.get(k).copied().flatten();
            let offsets = match ik {
                Some(ip) if def.part_state(ip) == bp_deform::parts::PartState::Detached => car.frozen.entry(ip).or_insert_with(|| live.clone()),
                _ => &live,
            };
            let inv = glam::Mat3::from_mat4(p.matrix).inverse();
            for (mi, (mesh, src)) in g.meshes.iter().zip(&g.skins).enumerate() {
                let Some(src) = src else { continue };
                let glass = car.glass_of.get(&(k, mi)).map(|&pi| def.glass_state(pi));
                if src.skin.is_empty() && glass.is_none() {
                    continue;
                }
                let mut verts = src.vertices.clone();
                for (v, s) in verts.iter_mut().zip(&src.skin) {
                    let w = s.weights();
                    let mut off = Vec3::ZERO;
                    for k in 0..3 {
                        if let Some(o) = offsets.get(s.index[k] as usize) {
                            off += *o * w[k];
                        }
                    }
                    let d = inv * off;
                    v.pos = [v.pos[0] + d.x, v.pos[1] + d.y, v.pos[2] + d.z];
                }
                match glass {
                    Some(bp_deform::parts::GlassState::Smashed) => {
                        // the pane is gone: collapse it to a point
                        let c = verts.iter().fold(Vec3::ZERO, |a, v| a + Vec3::from(v.pos)) / verts.len().max(1) as f32;
                        verts.iter_mut().for_each(|v| v.pos = c.to_array());
                    }
                    Some(bp_deform::parts::GlassState::Cracked) => verts.iter_mut().for_each(|v| v.color = [165, 170, 180, 255]),
                    _ => {}
                }
                scene.update_mesh_vertices(r, *mesh, &verts);
            }
        }
    }

    /// Work out what to draw this frame, loading models within `deadline`.
    fn collect(&mut self, vp: Mat4, cam: Vec3, deadline: Option<Instant>) -> Vec<(usize, Vec<InstanceMatrix>)> {
        let (Some(r), Some(scene)) = (&self.renderer, &mut self.scene) else { return vec![] };
        let mut per_mesh: HashMap<usize, Vec<InstanceMatrix>> = HashMap::new();
        match &self.content {
            _ if self.overlay.enabled && self.overlay.only => {}
            Content::Vehicle(parts) => {
                for p in parts {
                    if let Some(g) = self.streamer.get(r, scene, p.model, p.file, self.lod, deadline) {
                        for &m in &g.meshes {
                            per_mesh.entry(m).or_default().push(p.matrix.to_cols_array());
                        }
                    }
                }
            }
            Content::World(world) => {
                let planes = frustum(vp);
                let mut ids = Vec::new();
                // Query a little beyond the draw distance: big models start outside it.
                world.query(cam.x, cam.z, self.cli.draw_distance + 250.0, &mut ids);
                let bias = self.lod;
                for i in ids {
                    let ins = &world.instances[i as usize];
                    let pos = Vec3::from(ins.position);
                    // Radius is unknown until the model loads; assume a modest one.
                    let known = self.streamer.lod_counts.contains_key(&ins.model);
                    let mut radius = 40.0 * ins.scale.max(0.1);
                    let mut lod = 0;
                    let mut model_center = pos;
                    let dist0 = (pos - cam).length();
                    if known {
                        // Cached at LOD 0: use its sphere for culling.
                        if let Some(Some(g)) = self.streamer.gpu.get(&(ins.model, 0)) {
                            model_center = Mat4::from_cols_array(&ins.matrix).transform_point3(g.center);
                            radius = g.radius * ins.scale;
                        }
                    }
                    let d = ((model_center - cam).length() - radius).max(0.0);
                    if d > self.cli.draw_distance || !sphere_visible(&planes, model_center, radius) {
                        continue;
                    }
                    if d > 120.0 {
                        lod = 1;
                    }
                    if d > 300.0 {
                        lod = 2;
                    }
                    if d > 550.0 {
                        lod = 3;
                    }
                    let _ = dist0;
                    let lod = lod + bias;
                    if let Some(g) = self.streamer.get(r, scene, ins.model, ins.file, lod, deadline) {
                        for &m in &g.meshes {
                            per_mesh.entry(m).or_default().push(ins.matrix);
                        }
                    }
                }
            }
        }
        if let Some(car) = &self.drop {
            if let (Some(r), Some(scene)) = (&self.renderer, &mut self.scene) {
                for p in car.placed() {
                    if let Some(g) = self.streamer.get(r, scene, p.model, p.file, 0, deadline) {
                        for &m in &g.meshes {
                            per_mesh.entry(m).or_default().push(p.matrix.to_cols_array());
                        }
                    }
                }
            }
        }
        if self.cli.world && !self.cli.no_ground && !(self.overlay.enabled && self.overlay.only) {
            if self.overlay.world.is_none() {
                match load_collision(self.inst) {
                    Ok(w) => self.overlay.world = Some(w),
                    Err(e) => {
                        tracing::warn!("base ground unavailable: {e:#}");
                        self.cli.no_ground = true;
                    }
                }
            }
            if let (Some(r), Some(scene), Some(cw)) = (&self.renderer, &mut self.scene, &self.overlay.world) {
                if !self.overlay.white_uploaded {
                    scene.add_texture(r, WHITE_TEXTURE, &TextureData { width: 1, height: 1, rgba: vec![255; 4] });
                    self.overlay.white_uploaded = true;
                }
                let radius = self.cli.draw_distance.min(600.0);
                let mut uploaded = 0;
                for (id, soup) in cw.soups_in([cam.x - radius, cam.z - radius], [cam.x + radius, cam.z + radius]) {
                    let mesh = match self.overlay.ground_meshes.get(&id) {
                        Some(&usize::MAX) => continue,
                        Some(m) => *m,
                        None if uploaded < 60 || deadline.is_none() => {
                            uploaded += 1;
                            let gm = ground_mesh(soup);
                            if gm.indices.is_empty() {
                                self.overlay.ground_meshes.insert(id, usize::MAX);
                                continue;
                            }
                            let m = scene.add_mesh(r, &gm);
                            self.overlay.ground_meshes.insert(id, m);
                            m
                        }
                        None => continue,
                    };
                    per_mesh.entry(mesh).or_default().push(IDENTITY);
                }
            }
        }
        if self.overlay.enabled {
            if self.overlay.world.is_none() {
                match load_collision(self.inst) {
                    Ok(w) => self.overlay.world = Some(w),
                    Err(e) => {
                        tracing::warn!("collision unavailable: {e:#}");
                        self.overlay.enabled = false;
                    }
                }
            }
            if let (Some(r), Some(scene), Some(cw)) = (&self.renderer, &mut self.scene, &self.overlay.world) {
                if !self.overlay.white_uploaded {
                    scene.add_texture(r, WHITE_TEXTURE, &TextureData { width: 1, height: 1, rgba: vec![255; 4] });
                    self.overlay.white_uploaded = true;
                }
                let radius = 350.0;
                let mut uploaded = 0;
                for (id, soup) in cw.soups_in([cam.x - radius, cam.z - radius], [cam.x + radius, cam.z + radius]) {
                    let mesh = match self.overlay.meshes.get(&id) {
                        Some(m) => *m,
                        None if uploaded < 60 || deadline.is_none() => {
                            uploaded += 1;
                            let m = scene.add_mesh(r, &soup_mesh(soup, self.overlay.colour_mode));
                            self.overlay.meshes.insert(id, m);
                            m
                        }
                        None => continue,
                    };
                    per_mesh.entry(mesh).or_default().push(IDENTITY);
                }
            }
        }
        if let Some(scene) = &mut self.scene {
            self.streamer.evict(scene);
        }
        self.streamer.frame += 1;
        if !self.sparks.list.is_empty() {
            if let (Some(r), Some(scene)) = (&self.renderer, &mut self.scene) {
                if self.sparks.mesh.is_none() {
                    if !scene.has_texture(WHITE_TEXTURE) {
                        scene.add_texture(r, WHITE_TEXTURE, &TextureData { width: 1, height: 1, rgba: vec![255; 4] });
                    }
                    self.sparks.mesh = Some(scene.add_mesh(r, &spark_mesh()));
                }
                if let Some(m) = self.sparks.mesh {
                    per_mesh.entry(m).or_default().extend(self.sparks.instances());
                }
            }
        }
        per_mesh.into_iter().collect()
    }

    fn title(&self, fps: f32) -> String {
        let m = match self.mode {
            Mode::Grey => "grey".to_string(),
            Mode::Normals => "normals".to_string(),
            Mode::Slot(s) => format!("texture slot {}", s + 1),
        };
        let (inst, draws) = self.scene.as_ref().map_or((0, 0), |s| (s.last_instances, s.last_draws));
        let what = if self.cli.world { "world".to_string() } else { self.cli.vehicle.clone() };
        let telemetry = self.drop.as_ref().map_or(String::new(), |c| {
            let g = match c.sim.gear() {
                0 => "R".to_string(),
                n => n.to_string(),
            };
            {
                let boost = if c.sim.boost_pressed() { "BOOST  " } else { "" };
                let (hits, crashed) = c.sim.crash_counts();
                let crash = format!("{}{} hits  ", if crashed { "CRASHED  " } else { "" }, hits);
                let drift = c.sim.drift_info().map_or(String::new(), |(d, sc)| format!("  DRIFT {d} scale {sc:.2}"));
                let kind = if c.sim.is_faithful() { "" } else { "[legacy physics]  " };
                format!("  {:.0} km/h  gear {g}  {:.0} rpm{drift}  {boost}{crash}{kind}(WASD drive, Space handbrake, Shift boost, H chase cam, Q/E look, B look back, X crash cam)", c.sim.forward_speed() * 3.6, c.sim.rpm())
            }
        });
        format!(
            "bp-viewer  {what}{telemetry}  LOD {}  [{m}]  {fps:.0} fps  {inst} mesh-instances / {draws} draws  {} models ({} evicted) {} textures  {:.0} MB  {}",
            self.lod,
            self.streamer.loaded_models,
            self.streamer.evicted_models,
            self.scene.as_ref().map_or(0, |s| s.texture_count()),
            self.streamer.gpu_bytes as f32 / 1048576.0,
            if self.fly.is_some() { "fly: WASD QE shift" } else { "F = fly" }
        )
    }
}

fn parse_mode(s: &str) -> Mode {
    match s {
        "normals" => Mode::Normals,
        "grey" => Mode::Grey,
        "1" | "2" | "3" | "4" => Mode::Slot(s.parse::<usize>().unwrap() - 1),
        _ => Mode::Grey,
    }
}

impl ApplicationHandler for App {
    fn resumed(&mut self, el: &ActiveEventLoop) {
        if self.window.is_some() {
            return;
        }
        let shot = self.cli.screenshot.is_some();
        let attrs = Window::default_attributes()
            .with_title("bp-viewer")
            .with_visible(!shot)
            .with_inner_size(winit::dpi::LogicalSize::new(1280.0, 720.0));
        let res = el.create_window(attrs).map_err(anyhow::Error::from).and_then(|w| {
            let w = Arc::new(w);
            let r = Renderer::new(w.clone())?;
            Ok((w, r))
        });
        let (w, r) = match res {
            Ok(x) => x,
            Err(e) => {
                self.error = Some(e);
                el.exit();
                return;
            }
        };
        let mut scene = Scene::new(&r);
        scene.vertex_colors = !self.cli.no_vertex_colors;
        self.scene = Some(scene);
        self.renderer = Some(r);
        if let Some(car) = &mut self.drop {
            if self.cli.sim_steps > 0 {
                car.step(self.cli.sim_steps);
                self.orbit.center = car.sim.pos();
                for _ in 0..180 {
                    car.update_camera(1.0 / 60.0, (0.0, 0.0), false);
                }
                if let Some(pose) = car.cam_pose {
                    let rot = glam::Mat3::from_quat(car.sim.rot());
                    let rel = rot.transpose() * (pose.frame.t - (car.sim.pos() - rot.y_axis * car.com_h));
                    tracing::info!("camera relative to car (x left, y up, z forward): {:.2?}, fov {:.1}, params {:?}", rel, pose.fov_deg, car.camera.params);
                }
                if let Some(d) = &car.deform {
                    tracing::info!("deformation after {} steps: max sensor displacement {:.3} m, chain overruns {}; crash timer {:.1}, hit {:?}", self.cli.sim_steps, d.max_displacement(), d.chain_overruns, car.crash_timer, car.pending_hit);
                }
            }
        }
        if let Some(path) = self.cli.screenshot.clone() {
            let (pw, ph) = (1280u32, 720u32);
            let (vp, cam) = self.camera(pw as f32 / ph as f32);
            let _ = self.collect(vp, cam, None);
            self.upload_deformation();
            if let (Some(speed), Some(car)) = (self.cli.dent, &mut self.drop) {
                car.debug_dent(speed, &self.cli.dent_side);
            }
            self.upload_deformation();
            if let (Some(mph), Some(car)) = (self.cli.crash_test, &mut self.drop) {
                car.debug_crash(mph, self.cli.crash_time);
                if let Some(d) = &car.crash_dir {
                    tracing::info!("{}; max speed {:.0} mph; crash replay: shot {:?}, crash type {:?}, camera {:?}", d.debug, car.max_speed_mph, d.current_shot(), d.crash_type(), car.crash_out.map(|o| (o.pose.frame.t, o.pose.fov_deg, o.sim_time_scale)));
                }
            }
            self.upload_deformation();
            let (vp, cam) = self.camera(pw as f32 / ph as f32);
            let draws = self.collect(vp, cam, None);
            let (r, scene) = (self.renderer.as_ref().unwrap(), self.scene.as_mut().unwrap());
            let rgba = scene.capture(r, pw, ph, vp, self.mode, [0.08, 0.10, 0.14], &draws);
            let f = std::io::BufWriter::new(std::fs::File::create(&path).expect("create png"));
            let mut e = png::Encoder::new(f, pw, ph);
            e.set_color(png::ColorType::Rgba);
            e.set_depth(png::BitDepth::Eight);
            e.write_header().expect("png header").write_image_data(&rgba).expect("write png");
            tracing::info!(
                "wrote {} ({} mesh-instances, {} draws, {} models, {} textures, {} meshes skipped, {} white proxies hidden)",
                path.display(),
                scene.last_instances,
                scene.last_draws,
                self.streamer.loaded_models,
                scene.texture_count(),
                self.streamer.skipped_meshes,
                self.streamer.hidden_white
            );
            el.exit();
            return;
        }
        w.set_title(&self.title(0.0));
        self.window = Some(w);
    }

    fn window_event(&mut self, el: &ActiveEventLoop, _id: WindowId, ev: WindowEvent) {
        match ev {
            WindowEvent::CloseRequested => el.exit(),
            WindowEvent::Resized(s) => {
                if let Some(r) = &mut self.renderer {
                    r.resize(s.width, s.height);
                }
            }
            WindowEvent::MouseInput { button: MouseButton::Left, state, .. } => {
                self.dragging = state == ElementState::Pressed;
                if !self.dragging {
                    self.last_cursor = None;
                }
            }
            WindowEvent::CursorMoved { position, .. } => {
                if self.dragging {
                    if let Some(last) = self.last_cursor {
                        let (dx, dy) = ((position.x - last.x) as f32, (position.y - last.y) as f32);
                        if let Some(f) = &mut self.fly {
                            f.yaw -= dx * 0.2;
                            f.pitch = (f.pitch - dy * 0.2).clamp(-89.0, 89.0);
                        } else {
                            self.orbit.yaw -= dx * 0.4;
                            self.orbit.pitch = (self.orbit.pitch + dy * 0.4).clamp(-89.0, 89.0);
                        }
                    }
                    self.last_cursor = Some(position);
                }
            }
            WindowEvent::MouseWheel { delta, .. } => {
                let d = match delta {
                    MouseScrollDelta::LineDelta(_, y) => y,
                    MouseScrollDelta::PixelDelta(p) => p.y as f32 / 40.0,
                };
                self.orbit.dist = (self.orbit.dist * (1.0 - d * 0.1)).clamp(self.orbit.radius * 0.3, self.orbit.radius * 15.0);
            }
            WindowEvent::KeyboardInput { event, .. } => {
                if let PhysicalKey::Code(c) = event.physical_key {
                    if event.state == ElementState::Pressed {
                        self.keys.insert(c);
                    } else {
                        self.keys.remove(&c);
                    }
                }
                if event.state != ElementState::Pressed {
                    return;
                }
                match event.logical_key.as_ref() {
                    Key::Named(NamedKey::Escape) => el.exit(),
                    Key::Character("g") => self.mode = Mode::Grey,
                    Key::Character("n") => self.mode = Mode::Normals,
                    Key::Character("v") => {
                        if let Some(s) = &mut self.scene {
                            s.vertex_colors = !s.vertex_colors;
                        }
                    }
                    Key::Character(c @ ("1" | "2" | "3" | "4")) => self.mode = parse_mode(c),
                    Key::Character("]") => self.lod += 1,
                    Key::Character("[") => self.lod = self.lod.saturating_sub(1),
                    Key::Character("c") => {
                        self.overlay.enabled = !self.overlay.enabled;
                        if self.overlay.enabled && self.mode == Mode::Grey {
                            self.mode = Mode::Slot(0);
                        }
                    }
                    Key::Character("k") => {
                        self.overlay.colour_mode = (self.overlay.colour_mode + 1) % COLOUR_MODES.len();
                        if let Some(scene) = &mut self.scene {
                            for (_, m) in self.overlay.meshes.drain() {
                                scene.remove_mesh(m);
                            }
                        }
                        tracing::info!("collision colouring: {}", COLOUR_MODES[self.overlay.colour_mode]);
                    }
                    Key::Character("h") => self.chase = !self.chase,
                    Key::Character("x") => {
                        self.crash_cam_enabled = !self.crash_cam_enabled;
                    }
                    Key::Character("f") => {
                        self.fly = match self.fly.take() {
                            Some(_) => None,
                            None => Some(Fly { eye: self.orbit.eye(), yaw: self.orbit.yaw + 180.0, pitch: -self.orbit.pitch }),
                        };
                    }
                    _ => {}
                }
            }
            WindowEvent::RedrawRequested => {
                let now = Instant::now();
                let dt = (now - self.last_frame).as_secs_f32().min(0.1);
                self.last_frame = now;
                self.frame_times.push(dt);
                self.all_frames.push(dt);
                if let Some(secs) = self.cli.autofly {
                    if self.started.elapsed().as_secs_f32() > secs {
                        let mut t = self.all_frames.clone();
                        t.sort_by(|a, b| a.total_cmp(b));
                        let n = t.len();
                        tracing::info!(
                            "autofly: {n} frames, median {:.1} ms, p99 {:.1} ms, max {:.1} ms, {} models loaded ({} evicted), {} textures resident, {:.0} MB",
                            t[n / 2] * 1e3,
                            t[(n * 99 / 100).min(n - 1)] * 1e3,
                            t[n - 1] * 1e3,
                            self.streamer.loaded_models,
                            self.streamer.evicted_models,
                            self.scene.as_ref().map_or(0, |s| s.texture_count()),
                            self.streamer.gpu_bytes as f32 / 1048576.0
                        );
                        el.exit();
                        return;
                    }
                    if let Some(f) = &mut self.fly {
                        f.eye += dir_from(f.yaw, 0.0) * 150.0 * dt;
                    }
                }
                if let Some(car) = &mut self.drop {
                    if self.cli.screenshot.is_none() {
                        let k = |c: KeyCode| self.keys.contains(&c);
                        let axis = |neg: bool, pos: bool| pos as i32 as f32 - neg as i32 as f32;
                        car.sim.set_input(vehicle_sim::any_car::DriverInput {
                            throttle: (k(KeyCode::KeyW) || k(KeyCode::ArrowUp)) as u32 as f32,
                            brake: (k(KeyCode::KeyS) || k(KeyCode::ArrowDown)) as u32 as f32,
                            steer: axis(k(KeyCode::KeyA) || k(KeyCode::ArrowLeft), k(KeyCode::KeyD) || k(KeyCode::ArrowRight)),
                            handbrake: k(KeyCode::Space),
                            boost: k(KeyCode::ShiftLeft),
                        });
                    }
                    // crash replay: slow the simulation and take over the camera
                    let n = car.clock.advance(Duration::from_secs_f32(dt * car.sim_scale));
                    car.step(n);
                    if self.crash_cam_enabled && car.crash_timer <= 0.0 && car.pending_hit.is_none() && car.sim.crash_counts().1 {
                        // the body box crashed without any sensor sphere noticing: start the replay anyway
                        if let Some(imp) = car.sim.last_impact() {
                            car.pending_hit = Some(bp_camera::crash::HitInfo { normal_out: -imp.normal, speed_mph: car.speed_before_mph.max(imp.closing_speed / bp_camera::MPH_TO_MPS), vs_wall: true });
                            car.crash_timer = 6.0;
                        }
                    }
                    car.sim.clear_crashed();
                    if let Some(dir) = car.crash_dir.as_mut() {
                        dir.enabled = self.crash_cam_enabled;
                    }
                    car.update_crash_cam(dt, n);
                    for fx in car.fx.drain(..) {
                        match fx {
                            Fx::Spark { pos, dir, amount } => self.sparks.emit(pos, dir, amount),
                            Fx::Sound(s, v) => {
                                if let Some(a) = &mut self.audio {
                                    a.play(s, v);
                                }
                            }
                        }
                    }
                    self.sparks.update(dt);
                    if let Some(a) = &mut self.audio {
                        a.tick(dt);
                    }
                    self.orbit.center = car.sim.pos() + Vec3::Y * 0.8;
                    {
                        let k = |c: KeyCode| self.keys.contains(&c);
                        let look = k(KeyCode::KeyE) as i32 as f32 - k(KeyCode::KeyQ) as i32 as f32;
                        car.look_stick = (look, 0.0);
                        car.look_back = k(KeyCode::KeyB);
                        car.alpha = car.clock.alpha();
                        if let Some(r) = &self.renderer {
                            car.aspect = r.aspect();
                        }
                    }
                    if self.chase && self.fly.is_none() {
                        // Follow behind the car: camera direction (from car to eye) is opposite the heading.
                        let fwd = car.sim.rot() * Vec3::Z;
                        let want = fwd.x.atan2(fwd.z).to_degrees() + 180.0;
                        let diff = (want - self.orbit.yaw + 540.0).rem_euclid(360.0) - 180.0;
                        self.orbit.yaw += diff * (3.0 * dt).min(1.0);
                    }
                }
                if let Some(f) = &mut self.fly {
                    let fwd = dir_from(f.yaw, f.pitch);
                    let right = fwd.cross(Vec3::Y).normalize_or_zero();
                    let mut v = Vec3::ZERO;
                    let k = |c: KeyCode| self.keys.contains(&c);
                    if k(KeyCode::KeyW) { v += fwd; }
                    if k(KeyCode::KeyS) { v -= fwd; }
                    if k(KeyCode::KeyD) { v += right; }
                    if k(KeyCode::KeyA) { v -= right; }
                    if k(KeyCode::KeyE) { v += Vec3::Y; }
                    if k(KeyCode::KeyQ) { v -= Vec3::Y; }
                    let base = if self.cli.world { 80.0 } else { self.orbit.radius * 0.5 };
                    let speed = if k(KeyCode::ShiftLeft) { base * 5.0 } else { base };
                    f.eye += v.normalize_or_zero() * speed * dt;
                }
                self.upload_deformation();
                if let Some(r) = &self.renderer {
                    let aspect = r.aspect();
                    let (vp, cam) = self.camera(aspect);
                    let draws = self.collect(vp, cam, Some(Instant::now() + LOAD_BUDGET));
                    if let (Some(r), Some(s)) = (&mut self.renderer, &mut self.scene) {
                        s.render(r, vp, self.mode, [0.08, 0.10, 0.14], &draws);
                    }
                }
                if now - self.last_title > Duration::from_millis(500) {
                    self.last_title = now;
                    let avg = self.frame_times.iter().sum::<f32>() / self.frame_times.len().max(1) as f32;
                    self.frame_times.clear();
                    let title = self.title(1.0 / avg.max(1e-4));
                    tracing::debug!("{title}");
                    if let Some(w) = &self.window {
                        w.set_title(&title);
                    }
                }
                if let Some(w) = &self.window {
                    w.request_redraw();
                }
            }
            _ => {}
        }
    }
}

const WHITE_TEXTURE: u64 = u64::MAX - 1;
const IDENTITY: InstanceMatrix = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];

/// Collision debug overlay: polygons flat-coloured by a chosen attribute.
#[derive(Default)]
struct Overlay {
    enabled: bool,
    only: bool,
    world: Option<CollisionWorld>,
    /// soup id -> mesh id, for the current colour mode
    meshes: HashMap<u32, usize>,
    colour_mode: usize,
    white_uploaded: bool,
    /// soup id -> mesh id for the collision-derived base ground
    ground_meshes: HashMap<u32, usize>,
}

const COLOUR_MODES: [&str; 6] = ["walkability", "props byte 0", "props byte 1", "props byte 2", "props byte 3", "tail byte 0"];

fn hash_colour(v: u8) -> [u8; 4] {
    // Spread byte values over hues.
    let h = (v as f32 * 137.508).rem_euclid(360.0) / 60.0;
    let x = 1.0 - (h.rem_euclid(2.0) - 1.0).abs();
    let (r, g, b) = match h as u32 {
        0 => (1.0, x, 0.0),
        1 => (x, 1.0, 0.0),
        2 => (0.0, 1.0, x),
        3 => (0.0, x, 1.0),
        4 => (x, 0.0, 1.0),
        _ => (1.0, 0.0, x),
    };
    [(r * 220.0 + 30.0) as u8, (g * 220.0 + 30.0) as u8, (b * 220.0 + 30.0) as u8, 255]
}

fn load_collision(inst: &Install) -> Result<CollisionWorld> {
    let file = inst.file_index("WORLDCOL.BIN").context("WORLDCOL.BIN missing")?;
    let mut w = CollisionWorld::default();
    for id in inst.ids_of_type(file, 0x43)? {
        let l = inst.load(id, Some(file))?;
        match collision_bp::parse_soup_list(&l.main) {
            Ok(list) => w.add_list(list),
            Err(e) => tracing::warn!("collision list {id:#x}: {e}"),
        }
    }
    tracing::info!("collision: {} soups, {} triangles", w.soup_count(), w.triangle_count());
    Ok(w)
}

fn soup_mesh(s: &collision_bp::Soup, mode: usize) -> MeshData {
    let mut vertices = Vec::new();
    let mut indices = Vec::new();
    for p in &s.polys {
        let a = s.vertices[p.v[0] as usize];
        let b = s.vertices[p.v[1] as usize];
        let c = s.vertices[p.v[2] as usize];
        let tris: Vec<[[f32; 3]; 3]> = match p.v3 {
            Some(i3) => vec![[a, b, c], [b, s.vertices[i3 as usize], c]], // strip order: diagonal 1-2
            None => vec![[a, b, c]],
        };
        for t in tris {
            let (u, v) = (Vec3::from(t[1]) - Vec3::from(t[0]), Vec3::from(t[2]) - Vec3::from(t[0]));
            let mut n = u.cross(v).normalize_or_zero();
            if n.y < 0.0 {
                n = -n; // draw facing up-ish for consistent lighting; collision is double-sided
            }
            let col = match mode {
                0 => {
                    if n.y > 0.7 {
                        [70, 200, 90, 255]
                    } else if n.y > 0.3 {
                        [200, 170, 60, 255]
                    } else {
                        [200, 70, 70, 255]
                    }
                }
                1..=4 => hash_colour(p.props.to_le_bytes()[mode - 1]),
                _ => hash_colour(p.tail[0]),
            };
            let base = vertices.len() as u32;
            for q in t {
                vertices.push(Vertex { pos: q, nrm: n.to_array(), uv: [0.0, 0.0], color: col });
            }
            indices.extend([base, base + 1, base + 2]);
        }
    }
    MeshData { vertices, indices, slots: [Some(WHITE_TEXTURE), None, None, None], cutout: false, blend: false, detail: false }
}

/// Base ground for the world: the upward-facing collision triangles as plain asphalt, dropped a few
/// centimetres so the road decals drawn on the same surface stay on top. Stand-in for the real
/// road/terrain surfaces, which are not decoded (research/formats/world.md).
fn ground_mesh(s: &collision_bp::Soup) -> MeshData {
    let mut vertices = Vec::new();
    let mut indices = Vec::new();
    for p in &s.polys {
        let a = s.vertices[p.v[0] as usize];
        let b = s.vertices[p.v[1] as usize];
        let c = s.vertices[p.v[2] as usize];
        let tris: Vec<[[f32; 3]; 3]> = match p.v3 {
            Some(i3) => vec![[a, b, c], [b, s.vertices[i3 as usize], c]],
            None => vec![[a, b, c]],
        };
        for t in tris {
            let (u, v) = (Vec3::from(t[1]) - Vec3::from(t[0]), Vec3::from(t[2]) - Vec3::from(t[0]));
            let mut n = u.cross(v).normalize_or_zero();
            if n.y < 0.0 {
                n = -n;
            }
            if n.y < 0.6 {
                continue; // walls and steep faces
            }
            let base = vertices.len() as u32;
            for q in t {
                vertices.push(Vertex { pos: [q[0], q[1] - 0.06, q[2]], nrm: n.to_array(), uv: [0.0, 0.0], color: [58, 58, 62, 255] });
            }
            indices.extend([base, base + 1, base + 2]);
        }
    }
    MeshData { vertices, indices, slots: [Some(WHITE_TEXTURE), None, None, None], cutout: false, blend: false, detail: false }
}

fn parse_pair(s: &str) -> Option<(f32, f32)> {
    let v: Vec<f32> = s.split(',').filter_map(|t| t.trim().parse().ok()).collect();
    (v.len() == 2).then(|| (v[0], v[1]))
}

fn main() -> Result<()> {
    let cli = Cli::parse();
    let _log = platform::logging::init(std::path::Path::new("logs"), "bp_viewer");
    let root = install::detect(cli.game_dir.as_deref()).context("no Burnout Paradise install found (use --game-dir)")?;
    // The install index lives for the whole process; leaking it keeps the loader simple.
    let inst: &'static Install = Box::leak(Box::new(Install::open(&root)?));
    let mut loader = ModelLoader::new(inst);
    loader.hide_white = !cli.show_white;

    let mut orbit = Orbit { yaw: cli.yaw, pitch: cli.pitch, dist: 10.0, center: Vec3::ZERO, radius: 5.0, near: 0.25, far: 100.0 };
    let mut fly = None;
    let content = if cli.world {
        let world = WorldIndex::build(inst)?;
        let (x, z) = cli.at.as_deref().and_then(parse_pair).unwrap_or((2040.0, -1060.0));
        // Ground estimate: median y of instances near the start point.
        let mut ids = Vec::new();
        world.query(x, z, 120.0, &mut ids);
        let mut ys: Vec<f32> = ids.iter().map(|&i| world.instances[i as usize].position[1]).collect();
        ys.sort_by(|a, b| a.total_cmp(b));
        let ground = ys.get(ys.len() / 2).copied().unwrap_or(0.0);
        tracing::info!("start ({x}, {z}), ground estimate y={ground:.1}, {} instances nearby", ids.len());
        fly = Some(Fly { eye: Vec3::new(x, ground + cli.height, z), yaw: cli.yaw, pitch: cli.pitch });
        orbit.radius = 200.0;
        Content::World(world)
    } else {
        let parts = vehicle_parts(inst, &cli.vehicle, !cli.no_wheels)?;
        // Frame the vehicle: bounds from the parts' model spheres.
        let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
        let mut probe = ModelLoader::new(inst);
        for p in &parts {
            if let Some(m) = probe.load(p.model, p.file, 0) {
                let c = p.matrix.transform_point3(Vec3::new(m.sphere[0], m.sphere[1], m.sphere[2]));
                let s = p.matrix.x_axis.truncate().length().max(p.matrix.y_axis.truncate().length()).max(p.matrix.z_axis.truncate().length());
                lo = lo.min(c - Vec3::splat(m.sphere[3] * s));
                hi = hi.max(c + Vec3::splat(m.sphere[3] * s));
            }
        }
        if lo.x > hi.x {
            bail!("nothing to draw");
        }
        orbit.center = (lo + hi) * 0.5;
        orbit.radius = ((hi - lo).length() * 0.5).max(0.1);
        orbit.dist = orbit.radius * 2.0;
        orbit.near = orbit.radius * 0.05;
        orbit.far = orbit.radius * 20.0;
        Content::Vehicle(parts)
    };

    let mut drop = None;
    if cli.drop_car {
        if !cli.world {
            bail!("--drop-car needs --world");
        }
        let (x, z) = cli.at.as_deref().and_then(parse_pair).unwrap_or((2040.0, -1060.0));
        let ground = load_collision(inst)?;
        let hit = ground.raycast([x, 600.0, z], [0.0, -1.0, 0.0], 2000.0).with_context(|| format!("no ground under ({x}, {z})"))?;
        tracing::info!("ground at ({x}, {z}): y={:.2}, normal={:?}", hit.point[1], hit.normal);
        let body = vehicle_parts(inst, &cli.vehicle, false)?;
        let (wheel_model, wheel_file, placements) = wheel_info(inst, &cli.vehicle)?;
        let wheels = placements
            .iter()
            .enumerate()
            .map(|(i, w)| vehicle_sim::WheelDef { hub: Vec3::from(w.position), radius: w.scale[1] * 0.5, steered: i < 2, driven: i >= 2 })
            .collect();
        let handling = load_handling(inst, &cli.vehicle);
        let params = match &handling {
            Ok(h) => vehicle_sim::Params::for_mass(h.mass),
            Err(e) => {
                tracing::warn!("handling data unavailable ({e:#}); using placeholder mass");
                vehicle_sim::Params::placeholder()
            }
        };
        let mut params = params;
        if let Ok(h) = &handling {
            // body-roll record: heights (relative to the centre of mass) at which tyre forces act
            params.long_force_height = h.bodyroll.get("WheelLongForceHeightOffset").unwrap_or(params.long_force_height);
            params.lat_force_height = h.bodyroll.get("WheelLatForceHeightOffset").unwrap_or(params.lat_force_height);
        }
        let mut sim = vehicle_sim::Sim::new(params, wheels, Vec3::ZERO);
        if let Ok(h) = &handling {
            let e = &h.engine;
            sim.drivetrain = Some(vehicle_sim::Drivetrain {
                engine: vehicle_sim::EngineParams {
                    gear_ratios: e.gear_ratios,
                    gear_up_rpm: e.gear_up_rpm,
                    torque_scales: e.torque_scales,
                    efficiency: e.transmission_efficiency,
                    fall_off_rpm: e.torque_fall_off_rpm,
                    max_torque: e.max_torque,
                    max_rpm: e.max_rpm,
                    low_end_torque_factor: e.low_end_torque_factor,
                    differential: e.differential,
                    idle_rpm: 1000.0,
                    fly_wheel_inertia: e.fly_wheel_inertia,
                },
                // steering fields are named in the schema; units (degrees, mph) are LIKELY, not verified
                steering: h.steering_params().map_or_else(vehicle_sim::SteeringParams::placeholder, |s| vehicle_sim::SteeringParams {
                    max_angle: s.max_angle.to_radians(),
                    min_angle: s.min_angle.to_radians(),
                    speed_for_max: s.speed_for_max_angle * 0.44704,
                    speed_for_min: s.speed_for_min_angle * 0.44704,
                    rate: 5.0,
                }),
                front_tyre: h.front_tyre().map_or_else(vehicle_sim::TyreParams::placeholder_front, tyre_params),
                rear_tyre: h.rear_tyre().map_or_else(vehicle_sim::TyreParams::placeholder_rear, tyre_params),
            });
            if let Some(dp) = h.drift_params() {
                let dp = drift_params(dp);
                sim.drift_model = Some(vehicle_sim::DriftModel { state: vehicle_sim::drift::DriftState::new(&dp), params: dp });
            }
            if let Some(b) = h.boost_params() {
                let half_length = sim.wheels.iter().map(|w| w.hub.z.abs()).fold(0.0, f32::max) + 0.5;
                let params = vehicle_sim::boost::BoostParams {
                    max_speed_mph: b.max_boost_speed,
                    acceleration: b.acceleration,
                    kick_acceleration: b.kick_acceleration,
                    kick_max_start_speed_mph: b.kick_max_start_speed,
                    kick_min_time: b.kick_min_time,
                    kick_max_time: b.kick_max_time,
                    height_offset: b.height_offset,
                    kick_height_offset: b.kick_height_offset,
                    half_length,
                };
                sim.boost_model = Some(vehicle_sim::BoostModel { params, state: vehicle_sim::boost::BoostState::new() });
            }
            tracing::info!(
                "handling: mass {} kg, engine {} Nm / {} rpm, gears {:?}, diff {}, steering {:?}",
                h.mass, e.max_torque, e.max_rpm, e.gear_ratios, e.differential, h.steering_params()
            );
        }
        let auto_input = vehicle_sim::any_car::DriverInput { throttle: cli.auto_throttle, brake: cli.auto_brake, steer: cli.auto_steer, handbrake: false, boost: false };
        let use_auto = cli.screenshot.is_some() || cli.dump_vehicle.is_some();
        let mut sim = if cli.legacy_physics {
            vehicle_sim::any_car::AnyCar::Legacy(Box::new(sim))
        } else {
            let car = faithful_car(inst, &cli.vehicle, handling.as_ref().ok(), &placements)?;
            vehicle_sim::any_car::AnyCar::Faithful(Box::new(car))
        };
        if use_auto {
            sim.set_input(auto_input);
        }
        let com_h = sim.rest_com_height();
        {
            let hubs: Vec<Vec3> = placements.iter().map(|w| Vec3::from(w.position)).collect();
            // Body box from the wheel layout: track + tyre width, wheelbase + overhangs, a
            // chassis bottom 0.3 m above the road and a roof about 1.3 m above it (placeholders).
            let half_w = hubs.iter().map(|h| h.x.abs()).fold(0.0, f32::max) + 0.15;
            let half_l = hubs.iter().map(|h| h.z.abs()).fold(0.0, f32::max) + 0.75;
            let shape = vehicle_sim::crash::BodyShape {
                lo: Vec3::new(-half_w, 0.3 - com_h, -half_l),
                hi: Vec3::new(half_w, 1.3 - com_h, half_l),
            };
            let crash_speed = handling.as_ref().ok().and_then(|h| h.crash_speed_mph()).map(|mph| mph * 0.44704);
            let model = vehicle_sim::crash::CrashModel::new(
                shape,
                vehicle_sim::crash::CrashParams { crash_speed_mps: crash_speed, ..vehicle_sim::crash::CrashParams::placeholder() },
            );
            match &mut sim {
                vehicle_sim::any_car::AnyCar::Legacy(s) => s.crash_model = Some(model),
                vehicle_sim::any_car::AnyCar::Faithful(c) => c.crash_model = Some(model),
            }
        }
        sim.set_pose(Vec3::new(x, hit.point[1] + com_h + cli.drop_height, z), glam::Quat::from_rotation_y(cli.car_heading.to_radians()));
        tracing::info!("car dropped from {:.1} m above the road, rest CoM height {com_h:.3} m", cli.drop_height);
        orbit.center = sim.pos();
        orbit.dist = cli.dist.unwrap_or(9.0);
        orbit.near = 0.3;
        orbit.far = cli.draw_distance * 2.0 + 200.0;
        fly = None;
        let camera_params = load_camera(inst, &cli.vehicle).map_or_else(
            || {
                tracing::warn!("no chase-camera record for {}; using placeholder tuning", cli.vehicle);
                bp_camera::ChaseParams::placeholder()
            },
            |v| bp_camera::ChaseParams::from_record(&v),
        );
        let deform_state = (!cli.legacy_physics).then(|| load_deform_spec(inst, &cli.vehicle)).flatten().map(bp_deform::solve::DeformState::new);
        let mut ik_of_mesh = vec![None; body.len()];
        if let Some(d) = &deform_state {
            for (i, p) in d.spec.parts.iter().enumerate() {
                if p.mesh_id >= 0 && (p.mesh_id as usize) < ik_of_mesh.len() {
                    ik_of_mesh[p.mesh_id as usize] = Some(i);
                }
            }
        }
        let mut camera = bp_camera::ChaseCamera::new(camera_params);
        let camera_data = load_camera_data(inst);
        let deform_half = deform_state.as_ref().map_or(Vec3::new(0.9, 0.6, 2.3), |d| Vec3::from(d.spec.handling_body_dimensions));
        if let Some(shake) = camera_data.as_deref().and_then(|d| bp_ice::shake_take(d, 2)) {
            let keys = (0..shake.num_keys(11)).map(|k| [shake.float(bp_ice::el::SHAKE_QUAT_X, k), shake.float(bp_ice::el::SHAKE_QUAT_Y, k), shake.float(bp_ice::el::SHAKE_QUAT_Z, k)]).collect();
            camera.set_boost_shake(keys);
        }
        drop = Some(DropCar {
            fx: Vec::new(),
            ik_of_mesh,
            parts_configured: false,
            glass_of: HashMap::new(),
            frozen: HashMap::new(),
            deform: deform_state,
            crash_timer: 0.0,
            crash_dir: camera_data.clone().map(bp_camera::crash::CrashDirector::new),
            pending_hit: None,
            crash_out: None,
            sim_scale: 1.0,
            max_speed_mph: handling.as_ref().ok().map_or(170.0, |h| h.max_speed),
            half_extents: deform_half,
            speed_before_mph: 0.0,
            deform_dirty: false,
            camera,
            cam_pose: None,
            cam_collision: Default::default(),
            aspect: 16.0 / 9.0,
            cam_prev: None,
            prev_pos: Vec3::ZERO,
            prev_rot: glam::Quat::IDENTITY,
            alpha: 1.0,
            look_stick: (0.0, 0.0),
            look_back: false,
            time_in_air: 0.0,
            seen_impact_step: u64::MAX,
            body,
            wheel_model,
            wheel_file,
            placements,
            sim,
            com_h,
            ground,
            trace: Vec::new(),
            clock: platform::clock::FixedClock::new(SIM_HZ),
        });
    }

    let paint = {
        let v: Vec<u8> = cli.paint.split(',').filter_map(|t| t.trim().parse().ok()).collect();
        if v.len() == 3 { [v[0], v[1], v[2], 255] } else { [190, 30, 30, 255] }
    };
    let mut vehicle_files: HashSet<u32> = HashSet::new();
    if let Content::Vehicle(parts) = &content {
        vehicle_files.extend(parts.iter().map(|p| p.file));
    }
    if let Some(d) = &drop {
        vehicle_files.extend(d.body.iter().map(|p| p.file));
        vehicle_files.insert(d.wheel_file);
    }
    let cli_no_crash_cam = cli.no_crash_cam;
    let cli_no_chase = cli.no_chase;
    let want_audio = cli.screenshot.is_none() && cli.dump_vehicle.is_none();
    let has_drop = drop.is_some();
    let wheel_file = drop.as_ref().map(|d| d.wheel_file);
    let event_loop = EventLoop::new()?;
    event_loop.set_control_flow(ControlFlow::Poll);
    let mut app = App {
        mode: parse_mode(&cli.mode),
        lod: cli.lod,
        drop,
        overlay: Overlay { enabled: cli.collision, only: cli.collision_only, colour_mode: cli.col_mode.min(5), ..Default::default() },
        streamer: Streamer {
            loader,
            gpu: HashMap::new(),
            lod_counts: HashMap::new(),
            tex_bytes: HashMap::new(),
            loaded_models: 0,
            skipped_meshes: 0,
            hidden_white: 0,
            frame: 0,
            tex_refs: HashMap::new(),
            gpu_bytes: 0,
            evicted_models: 0,
            vehicle_files,
            wheel_file,
            paint,
        },
        cli,
        content,
        inst,
        window: None,
        renderer: None,
        scene: None,
        orbit,
        chase: !cli_no_chase,
        crash_cam_enabled: !cli_no_crash_cam,
        audio: (want_audio && has_drop).then(audio::Audio::new),
        sparks: Sparks { seed: 0xC0FFEE, ..Default::default() },
        fly,
        keys: HashSet::new(),
        last_frame: Instant::now(),
        frame_times: Vec::new(),
        started: Instant::now(),
        all_frames: Vec::new(),
        last_title: Instant::now(),
        dragging: false,
        last_cursor: None,
        error: None,
    };
    let _ = app.inst;
    // Headless trace: run the simulation, write the CSV, and exit without opening a window.
    if let Some(path) = app.cli.dump_vehicle.clone() {
        let Some(car) = &mut app.drop else { bail!("--dump-vehicle needs --drop-car") };
        let n = if app.cli.sim_steps > 0 { app.cli.sim_steps } else { 600 };
        car.step(n);
        let mut out = String::from("step,px,py,pz,qx,qy,qz,qw,vx,vy,vz,wx,wy,wz,comp0,comp1,comp2,comp3,fwd_speed,gear,rpm,steer,impacts,crashed\n");
        for l in &car.trace {
            out.push_str(l);
            out.push('\n');
        }
        std::fs::write(&path, out)?;
        let (p, v) = (car.sim.pos(), car.sim.lin_vel());
        tracing::info!("wrote {} steps to {}; final pos ({:.3}, {:.3}, {:.3}) speed {:.4} m/s", n, path.display(), p.x, p.y, p.z, v.length());
        return Ok(());
    }
    event_loop.run_app(&mut app)?;
    match app.error {
        Some(e) => Err(e),
        None => Ok(()),
    }
}
