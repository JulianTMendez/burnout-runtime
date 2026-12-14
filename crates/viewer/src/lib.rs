//! bp-viewer: vehicle and world viewer for the user's install.
//!
//! Vehicle (default): orbit camera. `--world`: streaming fly camera over Paradise City.
//! Keys: G grey, N normals, V toggle baked vertex colours, 1-4 show that texture slot
//! (magenta = mesh has none), F toggle fly camera (WASD, Q/E down/up, Shift fast, drag
//! to look), [ / ] LOD (vehicle) or LOD bias (world), Esc quit.
//! `--screenshot out.png` renders one frame offscreen and exits.

#[cfg(target_os = "android")]
pub mod android;
mod aster_bay;
mod aster_playtest;
mod aster_wheel_audit;
pub mod audio;
mod bindings;
mod brake_glow;
mod collision_camera;
mod collision_feedback;
mod debris_contact;
mod dynres;
mod perf;
mod quality;
mod environment;
mod events;
mod fx;
mod gamepad;
mod glass;
mod hud;
mod lights;
mod loading;
mod pfx;
mod police;
mod police_playtest;
mod police_radio;
mod pursuit_cam;
mod retail_corridors;
mod retail_library;
mod retail_roads;
mod rewind;
mod satnav;
mod skids;
mod sparks;
mod techniques;
mod touch;
mod traffic;
mod world_editor;
mod world_export;
mod world_interactions;

use anyhow::{bail, Context, Result};
use assets::Install;
use bp_world::{ModelLoader, WorldIndex};
use clap::Parser;
use collision_bp::CollisionWorld;
use glam::{Mat4, Vec3, Vec4};
use platform::install;
use renderer::scene::{
    DrawList, DrawListBuilder, InstanceMatrix, MeshData, MeshMaterial, Mode, Scene, TextureData,
    Vertex,
};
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
    event::{ElementState, MouseButton, MouseScrollDelta, TouchPhase, WindowEvent},
    event_loop::{ActiveEventLoop, ControlFlow, EventLoop},
    keyboard::{Key, KeyCode, NamedKey, PhysicalKey},
    window::{Window, WindowId},
};

const TYPE_SPEC: u32 = 0x10006;
/// Time within which a frame may still ask the loader thread for the models it is missing.
const LOAD_BUDGET: Duration = Duration::from_millis(12);
/// Time allowed per frame for creating the GPU resources of models the loader thread has finished.
const UPLOAD_BUDGET: Duration = Duration::from_millis(2);

#[derive(Parser)]
#[command(
    name = "burnout_runtime",
    about = "Burnout Paradise Rust runtime and asset viewer",
    // a later value replaces an earlier one, so presets, the Android defaults and args.txt can be overridden
    args_override_self = true
)]
#[command(group = clap::ArgGroup::new("aster").args(["aster_bay", "aster_world"]))]
struct Cli {
    /// Read glass effects/debris from another data set for a controlled asset comparison.
    #[arg(long)]
    glass_data_dir: Option<PathBuf>,
    /// Opt-in original authored Aster Bay greybox; automatically enables world driving.
    #[arg(long)]
    aster_bay: Option<PathBuf>,
    /// Aster Bay world variant by name (e.g. legacy, base, enhanced-test, enhanced), resolved through
    /// `--aster-worlds`; the same as passing that variant's package path to `--aster-bay`.
    #[arg(long)]
    aster_world: Option<String>,
    /// Aster Bay variant registry written by tools/map-pipeline (`python -m map_pipeline registry`).
    #[arg(long, default_value = "aster-worlds.json")]
    aster_worlds: PathBuf,
    /// Capture the assembled city into an immutable Blender editor package (headless).
    #[arg(long, requires = "aster")]
    bwe_export: Option<PathBuf>,
    /// Capture reusable retail world models (LOD0, native materials, textures) into an editor library package (headless).
    #[arg(long)]
    bwe_retail_library: Option<PathBuf>,
    /// Export the retail city (LOD0 world instances, slot-0 textures) to a glTF file for Blender (headless).
    /// With `--export-radius`, only instances within that many metres of `--at x,z`.
    #[arg(long)]
    export_world: Option<PathBuf>,
    #[arg(long)]
    export_radius: Option<f32>,
    /// Diagnostic exact surface X,Y,Z hint for Aster dump/screenshot probes; bypasses centreline snapping.
    #[arg(long, requires = "aster", value_parser = parse_aster_probe_at, allow_hyphen_values = true)]
    aster_probe_at: Option<[f32; 3]>,
    /// Free camera eye "x,y,z" (looking along --yaw/--pitch) instead of the chase camera; for fixed-pose screenshots.
    #[arg(long, value_parser = parse_aster_probe_at, allow_hyphen_values = true)]
    fly_at: Option<[f32; 3]>,
    /// Run exact local wheel-crossing fixtures in-process (JSON array); outputs CSV/results beside it.
    #[arg(long, requires = "aster", conflicts_with_all = ["dump_vehicle", "aster_playtest"])]
    aster_wheel_matrix: Option<PathBuf>,
    /// Authored GPU spatial cell size in metres (profiling option).
    #[arg(long, default_value_t = 512.0)]
    aster_chunk_size: f32,
    /// Authored terrain sampling spacing in metres (profiling option).
    #[arg(long, default_value_t = 16.0)]
    aster_terrain_step: f32,
    /// Write a headless real-vehicle route playtest report.
    #[arg(long, requires = "aster")]
    aster_playtest: Option<PathBuf>,
    /// Total automatic route playtest simulation duration in seconds.
    #[arg(long, default_value_t = 1200.0)]
    aster_playtest_seconds: f32,
    /// Scripted highway camera traversal for rendering and streaming measurements, not driving proof.
    #[arg(long, requires = "aster")]
    aster_render_tour: bool,
    /// Game install directory (default: auto-detect)
    #[arg(long)]
    game_dir: Option<PathBuf>,
    /// Deterministic smoke-test mode: one simulation tick per rendered frame.
    #[arg(long)]
    fixed_dt: bool,
    /// Seed the shared gameplay mode (diagnostic; applies the original mode-start boost rules).
    #[arg(long, default_value = "free-burn")]
    game_mode: bp_runtime::GameMode,
    /// Persistent collectible/service discovery profile (defaults to the app data directory).
    #[arg(long)]
    world_profile: Option<PathBuf>,
    /// Exit after this many rendered frames.
    #[arg(long)]
    frames: Option<u64>,
    /// The driving port currently uses 60 Hz; retained for launcher compatibility.
    #[arg(long, default_value_t = SIM_HZ, value_parser = clap::value_parser!(u32).range(60..=60))]
    sim_hz: u32,
    /// Log directory (otherwise configured default, or logs/).
    #[arg(long)]
    log_dir: Option<PathBuf>,
    /// Vehicle graphics file under VEHICLES/, e.g. VEH_CARBB1GT_GR.BIN
    #[arg(long, default_value = "VEH_CARBB1GT_GR.BIN")]
    vehicle: String,
    /// Disable all sound output and the audio decoding worker.
    #[arg(long)]
    no_audio: bool,
    /// Disable EA Trax background music (engine/tyres/ambience stay active).
    #[arg(long)]
    no_music: bool,
    /// Initial retail EA Trax stream name (see bp-audio-check catalog).
    #[arg(long)]
    music_track: Option<String>,
    /// Queue a retail speech stream by its exact name at startup.
    #[arg(long)]
    voice: Option<String>,
    /// Master sound level, 0..1.
    #[arg(long, default_value_t = 0.7)]
    audio_volume: f32,
    /// Music level against the master, 0..1.
    #[arg(long, default_value_t = 0.4)]
    music_volume: f32,
    /// World ambience (emitters and region beds) against the master, 0..1.
    #[arg(long, default_value_t = 0.35)]
    ambience_volume: f32,
    /// Collision and crash sounds against the master, 0..1.
    #[arg(long, default_value_t = 0.3)]
    crash_volume: f32,
    /// Fixed LOD for vehicles (0 = best); LOD bias in the world
    #[arg(long, default_value_t = 0)]
    lod: usize,
    /// Do not add the wheels
    #[arg(long)]
    no_wheels: bool,
    /// Stream and draw the world instead of a vehicle
    #[arg(long)]
    world: bool,
    /// Retail world only: turn the whole map 180° (x and z negated) at load: render, collision,
    /// props, PVS, traffic, events and spawn. Ignored for Aster Bay worlds.
    #[arg(long, requires = "world")]
    flip_map: bool,
    /// Retail world only: a redesigned layout written by `bp-city layout` (removed, moved and added structures,
    /// their collision, props, and the kept area; everything outside it is dropped). Roads are never edited.
    #[arg(long, requires = "world", conflicts_with = "flip_map")]
    city_overrides: Option<PathBuf>,
    /// Inspect source-ported driving spawn placements. Static preview; requires --world.
    #[arg(long, requires = "world")]
    traffic_spawn_preview: bool,
    /// Exercise source kinematics within single sections; no traffic AI or collisions.
    #[arg(long, requires_all = ["world", "drop_car"])]
    traffic_motion_preview: bool,
    /// Enable moving traffic with junction routing, avoidance and dynamic contacts.
    #[arg(long, requires_all = ["world", "drop_car"])]
    traffic: bool,
    /// Disable traffic during driving (also useful for physics-only comparison traces).
    #[arg(long, conflicts_with = "traffic")]
    no_traffic: bool,
    /// Host lane-driving rivals using the existing traffic fleet (maximum 8).
    #[arg(
        long,
        default_value_t = 0,
        requires = "drop_car",
        requires = "world",
        conflicts_with = "no_traffic"
    )]
    opponents: usize,
    /// Freeze source spawn placements for inspection.
    #[arg(long, requires = "world", conflicts_with = "traffic")]
    static_traffic_preview: bool,
    /// Most Wanted-style police pursuits (`bp_police`). F9 toggles the AI debug overlay, F10 starts a pursuit.
    #[arg(long)]
    police: bool,
    /// Heat a pursuit starts at (1..=10; 5 is Most Wanted's ordinary maximum).
    #[arg(long, default_value_t = 1.0, requires = "police")]
    police_heat: f32,
    /// Highest heat a pursuit may escalate to.
    #[arg(long, default_value_t = 5.0, requires = "police")]
    police_max_heat: f32,
    /// Career bin (0..=14) for Most Wanted's ScaleEscalationPerBucket heat timing.
    #[arg(long, default_value_t = 0, requires = "police")]
    police_career_bin: usize,
    /// Seed for the pursuit's random choices (reproducible pursuits).
    #[arg(long, default_value_t = 0x5EED_C0B5, requires = "police")]
    police_seed: u64,
    /// GLOBAL/ATTRIBUTES.BIN from your own NFS Most Wanted copy: the retail per-heat tuning (otherwise DESIGN values).
    #[arg(long, requires = "police")]
    police_tuning: Option<PathBuf>,
    /// Vehicle the police drive (VEH_<name>_GR.BIN stem); default the Hunter Citizen, Burnout Paradise's police car.
    #[arg(long, default_value = "PUSCCO01", requires = "police")]
    police_car: String,
    /// No patrol car on the road ahead of the player at the start.
    #[arg(long, requires = "police")]
    police_no_opening_patrol: bool,
    /// Let roadblocks carry spike strips (off by default).
    #[arg(long, requires = "police")]
    police_spikes: bool,
    /// NFS Most Wanted police radio chatter: a folder with your own copy's `COPSPEECH_EN.EVT`, `.IDX` and `.BIG`
    /// (`SOUND/SPEECH` on the disc).
    #[arg(long, requires = "police")]
    police_radio: Option<PathBuf>,
    /// NFS Most Wanted sounds outside a pursuit (the speedbreaker's): your own copy's `SOUND` folder, holding
    /// `SPEECH/NISAUDIO.*` and `IG_GLOBAL/FX_Misc_MB.abk`. `--police-radio` implies its parent.
    #[arg(long)]
    mw_sound: Option<PathBuf>,
    /// Show the police AI debug overlay from the start.
    #[arg(long, requires = "police")]
    police_overlay: bool,
    /// Start a pursuit immediately instead of waiting for a cop to witness speeding or a collision.
    #[arg(long, requires = "police")]
    police_start: bool,
    /// Blacklist career save file (default: the app data directory). `--police-no-career` disables it.
    #[arg(long, requires = "police")]
    police_career: Option<PathBuf>,
    #[arg(long, requires = "police")]
    police_no_career: bool,
    /// Headless pursuit playtest on Aster Bay (needs --police): writes a JSON report and exits.
    #[arg(long, requires = "police")]
    police_playtest: Option<PathBuf>,
    /// Simulated seconds for --police-playtest.
    #[arg(long, default_value_t = 240.0)]
    police_playtest_seconds: f32,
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
    /// Start the dropped car already moving forward at this speed (m/s); faithful car only
    #[arg(long, default_value_t = 0.0)]
    start_speed: f32,
    /// Car heading in degrees about Y
    #[arg(long, default_value_t = 0.0, allow_hyphen_values = true)]
    car_heading: f32,
    /// With --screenshot or --dump-vehicle: fixed 60 Hz simulation steps to run first
    #[arg(long, default_value_t = 0)]
    sim_steps: u32,
    /// Debug: with --screenshot and --drop-car, scrape the car's underbody along the road at 30 m/s for 0.8 s first
    /// (grinding sparks), or as a crashing car with --spark-test-crash
    #[arg(long, requires_all = ["drop_car", "screenshot"])]
    spark_test: bool,
    /// With --spark-test: the car is crashing (the crash shower instead of the grinding one)
    #[arg(long, requires = "spark_test")]
    spark_test_crash: bool,
    /// Write a per-step CSV trace of the simulated vehicle here (runs --sim-steps, default 600)
    #[arg(long)]
    dump_vehicle: Option<PathBuf>,
    /// Headless repeatable player impact into actual parked traffic (diagnostic).
    #[arg(
        long,
        requires = "world",
        requires = "drop_car",
        conflicts_with = "no_traffic"
    )]
    traffic_impact_test: bool,
    /// Initial speed in m/s for the explicitly selected traffic impact fixture.
    #[arg(long, default_value_t = 55., requires = "traffic_impact_test")]
    traffic_impact_speed: f32,
    /// Constant throttle for --dump-vehicle / --screenshot simulations (0..1)
    #[arg(long, default_value_t = 0.0)]
    auto_throttle: f32,
    /// Constant steering for --dump-vehicle / --screenshot simulations (-1 left .. 1 right)
    #[arg(long, default_value_t = 0.0, allow_hyphen_values = true)]
    auto_steer: f32,
    /// Constant brake for --dump-vehicle / --screenshot simulations (0..1)
    #[arg(long, default_value_t = 0.0)]
    auto_brake: f32,
    /// Initial turn signal (Z/X toggle left/right; I switches off).
    #[arg(long, value_enum, default_value_t = lights::Indicator::Off)]
    indicator: lights::Indicator,
    /// Hold the boost button for --screenshot / --dump-vehicle simulations
    #[arg(long)]
    auto_boost: bool,
    /// Switch the NFS Most Wanted speedbreaker on whenever it can start (for --sim-steps / --screenshot runs)
    #[arg(long)]
    auto_speedbreaker: bool,
    /// The speedbreaker look as the GameCube draws it: the radial blur only, without the PC-style colour grade
    #[arg(long)]
    speedbreaker_gc_look: bool,
    /// No speedbreaker look at all (no radial blur, no colour grade)
    #[arg(long)]
    no_speedbreaker_look: bool,
    /// Body paint "r,g,b" (0-255) for vehicles, overriding the palette colour (the pearlescent colour is set equal)
    #[arg(long)]
    paint: Option<String>,
    /// Body paint from the game's colour palettes: "palette,colour" (palette 0-3; 0,0 is the default red)
    #[arg(long, default_value = "0,0")]
    paint_index: String,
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
    /// Test: repair after --dent, then simulate this many steps to inspect persistent road debris.
    #[arg(long, requires_all = ["dent", "drop_car", "screenshot"])]
    repair_after_dent: Option<u32>,
    /// Debug: before the first frame, scuff the paint on the side given by --dent-side to this amount (0 .. 0.75)
    #[arg(long)]
    scratch: Option<f32>,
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
    /// Show the on-screen touch driving buttons from the start (they also appear at the first touch; the left
    /// mouse button presses them for testing on a desktop)
    #[arg(long)]
    touch: bool,
    /// Hide the whole HUD (boost bar, gameplay text, touch buttons) this many seconds after launch, for clean
    /// screenshots; the touch buttons keep working while hidden
    #[arg(long)]
    hide_hud_after: Option<f32>,
    #[arg(long, default_value_t = 35.0, allow_hyphen_values = true)]
    yaw: f32,
    #[arg(long, default_value_t = 15.0, allow_hyphen_values = true)]
    pitch: f32,
    /// Orbit distance in metres (with --drop-car)
    #[arg(long)]
    dist: Option<f32>,
    /// Time-of-day environment: a bundle name in ENVIRONMENTSETTINGS (000_DLC24HR_SUN_A, _FOG_A, _OC_A, _JUNKYARDT)
    #[arg(long, default_value = "000_DLC24HR_SUN_A")]
    env: String,
    /// Time of day for the lighting: HH:MM[:SS] or seconds (the sun is clamped to 09:00-16:00)
    #[arg(long, default_value = "13:00")]
    tod: String,
    /// Skip the environment and light with the built-in midday keyframe
    #[arg(long)]
    no_env: bool,
    /// Paint the sky as a plain analytic gradient instead of the retail dome with its clouds
    #[arg(long)]
    analytic_sky: bool,
    /// Faces of the reflection cube refreshed each frame: 3 alternates faces 0-2 and 3-5 as the console does (the
    /// default), 1 cycles one face a frame, 6 redraws the whole cube so the glass reflections never mix two moments
    #[arg(long, default_value_t = 3)]
    env_faces: usize,
    /// Render the 3D scene at this fraction of the window size (0.25 to 1) and scale it up: cuts the pixel work
    /// (the Android default is 0.75)
    #[arg(long, default_value_t = 1.0)]
    render_scale: f32,
    /// Limit the frame rate to this many frames a second, so a phone does not run flat out (0, the default, is
    /// unlimited; the display's vsync still applies)
    #[arg(long, default_value_t = 0.0)]
    fps_cap: f32,
    /// Adapt the render scale between `--render-scale-min` and `--render-scale` to hold the frame rate (the
    /// `--fps-cap`, else 60)
    #[arg(long)]
    dynamic_res: bool,
    /// Lowest render scale `--dynamic-res` goes to
    #[arg(long, default_value_t = 0.5)]
    render_scale_min: f32,
    /// Texture quality: 0 (high, the default) keeps every level; 1 and 2 leave out that many of the largest mip levels
    /// of textures over 256 pixels (a quarter / a sixteenth of their memory and upload)
    #[arg(long, default_value_t = 0, value_parser = clap::value_parser!(u32).range(0..=2))]
    texture_quality: u32,
    /// Upload every texture as decoded RGBA8 even where the GPU samples the retail DXT1/DXT5 blocks (for comparing
    /// the two; the blocks take a quarter to an eighth of the memory)
    #[arg(long)]
    no_texture_blocks: bool,
    /// Write one line of frame statistics a second (fps, mean / median / p95 / p99 frame time, CPU split, draws,
    /// memory, render scale, thermal state) to this CSV file (Android: `perf.csv` in the log folder)
    #[arg(long)]
    perf_log: Option<PathBuf>,
    /// Show those statistics on screen (F3 toggles; a three-finger tap on a phone)
    #[arg(long)]
    perf_overlay: bool,
    /// Lower (and later restore) shadow cascades, reflection faces, prop and draw distance and at last the frame rate
    /// target when frames stay late at the lowest dynamic resolution or the device reports thermal pressure
    /// (presets: `--quality low|medium|high|ultra`, see quality.rs)
    #[arg(long)]
    auto_quality: bool,
    /// Halve the shadow map's width and height this many times (0 to 2; 0, the default, is the retail 4096x3072)
    #[arg(long, default_value_t = 0)]
    shadow_shift: u32,
    /// Shadow cascades that get casters, 1 to 3 (3, the default, is all of them; 2 leaves out the farthest, the one
    /// that only covers the distance where shadows have mostly faded out)
    #[arg(long, default_value_t = 3)]
    shadow_cascades: usize,
    /// Lighting look: `enhanced` (the default: softer sun, sky fill, PCF shadows, haze, highlight roll-off) or
    /// `classic` (the retail picture). F8 switches between them while running.
    #[arg(long, default_value = "enhanced")]
    look: String,
    /// Exposure multiplier for the composite (1 = neutral)
    #[arg(long)]
    exposure: Option<f32>,
    /// Lighting debug view (F6 cycles): 0 off, 1 no sun diffuse, 2 no sun specular, 3 no skylight, 4 no reflection
    /// cube, 5 specular + reflections only, 6 no bloom, 7 HDR heatmap before the tone curve, 8 bloom only, 9 no retail grade (colour cube, vignette)
    #[arg(long, default_value_t = 0)]
    light_debug: usize,
    /// Diagnostic: which inputs the linear-light look decodes (1 textures, 2 vertex colours, 4 constants)
    #[arg(long)]
    linear_mask: Option<u32>,
    /// Diagnostic: turn the linear-light part of the look off
    #[arg(long)]
    no_linear_light: bool,
    /// The farthest cascade only takes casters at least this large on screen (the `--min-shadow-size` measure; 0, the
    /// default, keeps them all): its shadows fade out with distance, so small casters there are not missed
    #[arg(long, default_value_t = 0.0)]
    far_shadow_min_size: f32,
    /// Traffic cars are not drawn beyond this distance in metres (0, the default, uses `--draw-distance`)
    #[arg(long, default_value_t = 0.0)]
    traffic_distance: f32,
    /// Breakable props (street furniture the car can hit) are not drawn beyond this distance in metres (0, the
    /// default, uses `--draw-distance`)
    #[arg(long, default_value_t = 0.0)]
    prop_distance: f32,
    /// Traffic car parts too small for their distance (bounding radius over distance, as `--min-size`) are not
    /// drawn: wheels, mirrors and trim vanish first (0, the default, keeps them)
    #[arg(long, default_value_t = 0.0)]
    traffic_min_size: f32,
    /// Traffic cars farther than this (metres) cast no shadow (0, the default, leaves it to the cascades)
    #[arg(long, default_value_t = 0.0)]
    traffic_shadow_distance: f32,
    /// A traffic car is drawn only into the shadow cascades whose depth range it is within this many metres of
    /// (negative, the default, draws it into every cascade whose box holds it)
    #[arg(long, default_value_t = -1.0, allow_negative_numbers = true)]
    traffic_cascade_margin: f32,
    /// World LOD switch distances are divided by this: 0.7 drops to the next LOD at 70% of the distance (1 is retail)
    #[arg(long, default_value_t = 1.0)]
    lod_scale: f32,
    /// Smallest on-screen size an instance is drawn at, as bounding-sphere radius over distance (0.003 is about 3 px
    /// radius at 1080p): smaller ones are skipped in the camera pass. 0 (the default) draws everything
    #[arg(long, default_value_t = 0.0)]
    min_size: f32,
    /// The same cut for shadow casters (0, the default, keeps every caster)
    #[arg(long, default_value_t = 0.0)]
    min_shadow_size: f32,
    /// The same cut for the reflection cube (0, the default, keeps everything)
    #[arg(long, default_value_t = 0.0)]
    min_env_size: f32,
    /// Directory of translated retail shaders (`bp-shaders build`); meshes fall back to the built-in lighting without it
    #[arg(long, default_value = "shader_cache")]
    shader_cache: PathBuf,
    /// Use the built-in lighting for every mesh instead of the retail shader techniques
    #[arg(long)]
    legacy_shading: bool,
    /// Skip the keyframe's screen-border vignette
    #[arg(long)]
    no_vignette: bool,
    /// Skip the keyframe's colour-cube grade
    #[arg(long)]
    no_tint: bool,
    /// Options-menu contrast (1 = neutral)
    #[arg(long, default_value_t = 1.0)]
    contrast: f32,
    /// Options-menu brightness (0 = neutral)
    #[arg(long, default_value_t = 0.0, allow_hyphen_values = true)]
    brightness: f32,
    /// Depth of field: four distances in metres (near blur ends, focus starts, focus ends, far blur starts), e.g. 2,6,12,60
    #[arg(long, value_delimiter = ',')]
    dof: Option<Vec<f32>>,
    /// Depth-of-field strength (0..1)
    #[arg(long, default_value_t = 1.0)]
    dof_amount: f32,
    /// With --screenshot: also write the six faces of the reflection cube map side by side to this PNG
    #[arg(long)]
    dump_env: Option<PathBuf>,
    /// Camera motion blur strength (1 = the camera's full streak; try 1). With --screenshot the previous frame is faked by a camera half a metre to the side
    #[arg(long)]
    motion_blur: Option<f32>,
    /// Use the expensive motion-blur quality (more taps, smaller jitter)
    #[arg(long)]
    motion_blur_hq: bool,
    /// Play a screen effect (a hook of POSTFX/PFXHOOKS.PFX, e.g. 2dFlash, Crash, Black_White; --pfx-list names them)
    #[arg(long)]
    pfx_hook: Option<String>,
    /// How strongly --pfx-hook plays (0..1, the per-type weight cap)
    #[arg(long, default_value_t = 1.0)]
    pfx_weight: f32,
    /// With --screenshot: run the screen effect this many seconds before the picture is taken
    #[arg(long, default_value_t = 0.0)]
    pfx_time: f32,
    /// Print the names of the screen effects and exit
    #[arg(long)]
    pfx_list: bool,
    /// Do not play screen effects (the crash effect, camera-authored ones)
    #[arg(long)]
    no_pfx: bool,
    /// With --crash-test: roll the car over by this many degrees as the crash starts (a car tipped past 55 degrees is
    /// filmed by the tumbling moment's gyro camera instead of a hard-stop shot)
    #[arg(long, default_value_t = 0.0, allow_hyphen_values = true)]
    crash_roll: f32,
    /// Draw every track unit in range instead of the units the console keeps resident around the player (PVS.BNDL)
    #[arg(long)]
    no_pvs: bool,
    /// Event framework: start the event at this junction id (EventJunction::muID) on the first tick (needs --world --drop-car)
    #[arg(long)]
    event: Option<u32>,
    /// Print the event catalog (junction id, event id, mode, start position) and exit
    #[arg(long)]
    list_events: bool,
    /// Headless event smoke test: start --event (or the first catalog event, or a synthetic race ahead of the car),
    /// teleport through its gates, accept the results, check free drive is restored, exit
    #[arg(long, requires_all = ["world", "drop_car"])]
    event_test: bool,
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
    let spec_id = *inst
        .ids_of_type(file, TYPE_SPEC)?
        .first()
        .context("no graphics spec in this file")?;
    let spec_res = inst.load(spec_id, Some(file))?;
    let spec = bp_model::GraphicsSpec::parse(&spec_res.main, &spec_res.imports)?;
    // Our 16 floats are row-major with row-vector convention (v * A); reading them as
    // glam columns yields A^T, which is the column-form transform.
    let mut parts: Vec<Placed> = spec
        .parts
        .iter()
        .map(|p| Placed {
            model: p.model,
            file,
            matrix: Mat4::from_cols_array(&p.matrix),
        })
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

/// The body paint and pearlescent colours: `--paint r,g,b` if given, else the `--paint-index` entry of the
/// game's palettes (`PlayerCarColours`), else the retail default red.
fn resolve_paint(inst: &Install, cli: &Cli) -> ([f32; 4], [f32; 4]) {
    let rgba = |c: [f32; 3]| [c[0], c[1], c[2], 1.0];
    if let Some(v) = cli
        .paint
        .as_ref()
        .map(|s| {
            s.split(',')
                .filter_map(|t| t.trim().parse::<u8>().ok())
                .collect::<Vec<_>>()
        })
        .filter(|v| v.len() == 3)
    {
        let c = rgba([
            v[0] as f32 / 255.0,
            v[1] as f32 / 255.0,
            v[2] as f32 / 255.0,
        ]);
        return (c, c);
    }
    let want: Vec<usize> = cli
        .paint_index
        .split(',')
        .filter_map(|t| t.trim().parse().ok())
        .collect();
    let (palette, colour) = if let [p, c] = want[..] {
        (p, c)
    } else {
        (0, 0)
    };
    let found = inst
        .file_index("VEHICLES/VEHICLELIST.BUNDLE")
        .and_then(|f| {
            let id = *inst.ids_of_type(f, 0x1001e).ok()?.first()?;
            let colours = bp_vehicle::parse_car_colours(&inst.load(id, Some(f)).ok()?.main)?;
            colours.get(palette)?.get(colour).copied()
        });
    match found {
        Some(c) => (rgba(c.paint), rgba(c.pearl)),
        None => {
            tracing::warn!(
                "paint palette {palette} colour {colour} not found; using the default red"
            );
            (rgba([0.784_313_7, 0.0, 0.0]), rgba([0.588_235_3, 0.0, 0.0]))
        }
    }
}

/// Wheel model, its bundle, and the four placements (vehicle list + attribute block).
fn wheel_info(
    inst: &Install,
    vehicle: &str,
) -> Result<(u64, Option<u64>, u32, [bp_vehicle::WheelPlacement; 4])> {
    let id = vehicle
        .strip_prefix("VEH_")
        .and_then(|v| v.strip_suffix("_GR.BIN"))
        .context("unexpected vehicle file name")?;
    let list_file = inst
        .file_index("VEHICLES/VEHICLELIST.BUNDLE")
        .context("VEHICLELIST.BUNDLE missing")?;
    let list_id = *inst
        .ids_of_type(list_file, 0x10005)?
        .first()
        .context("no vehicle list")?;
    let entries = bp_vehicle::parse_vehicle_list(&inst.load(list_id, Some(list_file))?.main);
    let entry = entries
        .iter()
        .find(|e| e.id == id)
        .with_context(|| format!("{id} not in the vehicle list"))?;
    let candidates = bp_vehicle::wheel_file_candidates(&entry.wheel);
    anyhow::ensure!(!candidates.is_empty(), "cannot map wheel {:?}", entry.wheel);
    let found = candidates.iter().find_map(|name| {
        inst.file_index(&format!("WHEELS/{name}"))
            .map(|f| (name.clone(), f))
    });
    let (wheel_name, wfile) = match found {
        Some(f) => f,
        None => {
            // the install has no file for this wheel (a 12-spoke the rival cars name): use another
            // design of the same diameter and width so the car still gets wheels
            let parts: Vec<String> = entry
                .wheel
                .to_ascii_lowercase()
                .split('_')
                .map(str::to_owned)
                .collect();
            let size: Vec<String> = parts
                .iter()
                .skip(2)
                .map(|p| p.chars().take_while(|c| c.is_ascii_digit()).collect())
                .collect();
            let spokes: String = parts
                .first()
                .map(|p| p.chars().take_while(|c| c.is_ascii_digit()).collect())
                .unwrap_or_default();
            let tail = size.concat();
            [spokes.as_str(), "10", "5", "8", "2", "3", "1", "4", "6", "7"]
                .iter()
                .flat_map(|sp| (1..=30u32).flat_map(move |d| [format!("WHE_{sp}{d}"), format!("WHE_{sp}{d:02}")]))
                .map(|prefix| format!("{prefix}{tail}_GR.BNDL"))
                .find_map(|name| inst.file_index(&format!("WHEELS/{name}")).map(|f| (name, f)))
                .with_context(|| format!("none of WHEELS/{candidates:?} exist for wheel {:?}, and no same-size substitute", entry.wheel))
                .inspect(|(name, _)| tracing::warn!("wheel {:?} has no file in the install; using {name} instead", entry.wheel))?
        }
    };
    tracing::info!("wheel {:?} -> {wheel_name}", entry.wheel);
    let at_file = inst
        .file_index(&format!("VEHICLES/VEH_{id}_AT.BIN"))
        .context("attribute file missing")?;
    let at_id = *inst
        .ids_of_type(at_file, 0x1001c)?
        .first()
        .context("no attribute block")?;
    let placements = bp_vehicle::wheel_placements(&inst.load(at_id, Some(at_file))?.main)
        .context("wheel placements implausible")?;
    let spec_id = *inst
        .ids_of_type(wfile, 0x1000a)?
        .first()
        .context("no wheel graphics spec")?;
    let spec = inst.load(spec_id, Some(wfile))?;
    let (model, caliper_model) = bp_vehicle::wheel_graphics_models(&spec.main, &spec.imports)
        .context("invalid wheel graphics spec")?;
    tracing::info!("wheel models: rim {model:#x}, optional caliper slot {caliper_model:?}");
    Ok((model, caliper_model, wfile, placements))
}

/// The vehicle's wheel model at its four hub positions, resting on the ground plane.
fn wheel_parts(inst: &Install, vehicle: &str) -> Result<Vec<Placed>> {
    let (model, _, wfile, placements) = wheel_info(inst, vehicle)?;
    Ok(placements
        .iter()
        .flat_map(|w| {
            let p = w.position;
            // The wheel model is authored for one side; the other side is turned around Y.
            let flip = if p[0] < 0.0 {
                Mat4::from_rotation_y(std::f32::consts::PI)
            } else {
                Mat4::IDENTITY
            };
            // AT hub y is in physics space (differs from model space by a per-car amount), so rest
            // the tyre on the ground instead: hub y = radius.
            let hub = Vec3::new(p[0], w.scale[1] * 0.5, p[2]);
            let matrix = Mat4::from_translation(hub) * flip * Mat4::from_scale(Vec3::from(w.scale));
            std::iter::once(Placed {
                model,
                file: wfile,
                matrix,
            })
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
fn faithful_car(
    inst: &Install,
    vehicle: &str,
    handling: Option<&bp_vehicle::Handling>,
    placements: &[bp_vehicle::WheelPlacement; 4],
) -> Result<vehicle_sim::car::Car> {
    use vehicle_sim::{car, engine, suspension};
    let id = vehicle
        .strip_prefix("VEH_")
        .and_then(|v| v.strip_suffix("_GR.BIN"))
        .context("unexpected vehicle file name")?;
    let at_file = inst
        .file_index(&format!("VEHICLES/VEH_{id}_AT.BIN"))
        .context("attribute file missing")?;
    let at_id = *inst
        .ids_of_type(at_file, 0x1001c)?
        .first()
        .context("no attribute block")?;
    let spec = bp_deform::DeformationSpec::parse(&inst.load(at_id, Some(at_file))?.main)
        .context("deformation spec")?;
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
                weight_transfer_decay: [
                    h.bodyroll.get("WeightTransferDecayX").unwrap_or(0.6),
                    h.bodyroll.get("WeightTransferDecayZ").unwrap_or(0.8),
                ],
                factor_of_weight: [
                    h.bodyroll.get("FactorOfWeightX").unwrap_or(0.15),
                    h.bodyroll.get("FactorOfWeightZ").unwrap_or(0.1),
                ],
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
            let curve = h
                .base
                .vec3("BrakeScaleToFactor")
                .unwrap_or([0.01, 5.5, 5.5]);
            let attribs = car::CarAttribs {
                max_speed_mph: b("MaxSpeed", 185.0),
                down_force: b("DownForce", 40.0),
                down_force_lift_co: h.drift.get("WheelSlip").unwrap_or(0.24),
                linear_drag: b("LinearDrag", 0.1),
                magic_brake_turning: b("MagicBrakeFactorTurning", 1.0),
                magic_brake_straight: b("MagicBrakeFactorStraightLine", 1.0),
                brake_curve: curve,
                time_for_full_brake_recip: 1.0 / b("TimeForFullBrake", 1.5),
                low_speed_tyre_friction_tc: b("LowSpeedTyreFrictionTractionControl", 25.0),
                low_speed_throttle_tc: b("LowSpeedThrottleTractionControl", 20.0),
                power_to_front: b("PowerToFront", 0.0),
                power_to_rear: b("PowerToRear", 1.0),
                yaw_damping_roll_take_off: b("RollDampingOnTakeOff", 0.25),
                pitch_damping_on_take_off: b("PitchDampingOnTakeOff", 0.7),
                wheel_long_force_height: h
                    .bodyroll
                    .get("WheelLongForceHeightOffset")
                    .unwrap_or(-0.2),
                wheel_lat_force_height: h
                    .bodyroll
                    .get("WheelLatForceHeightOffset")
                    .unwrap_or(-0.055),
                min_speed_for_drift_mph: h.drift.get("MinSpeedForDrift").unwrap_or(40.0),
                // base record +0x120..+0x12C, in record order (angular x, y, z, then linear)
                crash_extra_velocity: [0x120, 0x124, 0x128, 0x12c]
                    .map(|o| h.base.at_offset(o).unwrap_or(0.0)),
                car_angular_impulse_scale: h.collision.at_offset(4).unwrap_or(1.0),
            };
            let front = h
                .front_tyre()
                .map_or_else(vehicle_sim::TyreParams::placeholder_front, tyre_params);
            let rear = h
                .rear_tyre()
                .map_or_else(vehicle_sim::TyreParams::placeholder_rear, tyre_params);
            (susp, eng, attribs, front, rear)
        }
        None => (
            suspension::SuspensionAttribs::placeholder(),
            engine::EngineAttribs::placeholder(),
            car::CarAttribs::placeholder(),
            vehicle_sim::TyreParams::placeholder_front(),
            vehicle_sim::TyreParams::placeholder_rear(),
        ),
    };
    let mut c = car::Car::new(
        susp,
        positions,
        radii,
        half,
        com,
        Vec3::ZERO,
        eng,
        attribs,
        front,
        rear,
    );
    if let Some(h) = handling {
        // base attribs +0x5C (VehicleAttribs.cpp:172 default 1.0), read by UpdateInAirBehaviour's take-off roll clamp
        c.roll_limit_on_take_off = h.base.get("RollLimitOnTakeOff").unwrap_or(1.0);
        if let Some(sp) = h.steering_params() {
            c.steering_params = vehicle_sim::SteeringParams {
                max_angle: sp.max_angle.to_radians(),
                min_angle: sp.min_angle.to_radians(),
                speed_for_max: sp.speed_for_max_angle * 0.44704,
                speed_for_min: sp.speed_for_min_angle * 0.44704,
                rate: 5.0,
            };
            // VehiclePhysics::UpdateSteering's pad path reads the steering record directly (VehiclePhysics.cpp:9100-9265)
            c.steer_attribs = vehicle_sim::car::SteeringAttribs {
                time_for_lock: sp.time_for_lock,
                straight_reaction_bias: sp.straight_reaction_bias,
                speed_for_min_angle: sp.speed_for_min_angle,
                min_angle_deg: sp.min_angle,
                max_angle_deg: sp.max_angle,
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
    let id = vehicle
        .strip_prefix("VEH_")
        .and_then(|v| v.strip_suffix("_GR.BIN"))
        .context("unexpected vehicle file name")?;
    let file = inst
        .file_index(&format!("VEHICLES/VEH_{id}_AT.BIN"))
        .context("attribute file missing")?;
    let vault = *inst
        .ids_of_type(file, 0x1c)?
        .first()
        .context("no attribute vault")?;
    bp_vehicle::parse_handling(&inst.load(vault, Some(file))?.main)
        .context("incomplete handling set")
}

/// The exhaust smoke and boost flames at the car's four boost nozzles (`ETagPointType` 41..44), when the effect files are
/// readable.
fn car_fx(inst: &Install, deform: Option<&bp_deform::solve::DeformState>) -> Option<fx::CarFx> {
    let nozzles: Vec<(Vec3, glam::Mat3)> = deform?
        .spec
        .generic_locators
        .iter()
        .filter(|l| (41..=44).contains(&l.tag_type))
        .map(|l| {
            (
                Vec3::new(l.matrix[3][0], l.matrix[3][1], l.matrix[3][2]),
                glam::Mat3::from_cols(
                    Vec3::from_slice(&l.matrix[0][..3]),
                    Vec3::from_slice(&l.matrix[1][..3]),
                    Vec3::from_slice(&l.matrix[2][..3]),
                ),
            )
        })
        .collect();
    if nozzles.is_empty() {
        return None;
    }
    let smoke = match fx::load_effect(inst, fx::EXHAUST_SMOKE) {
        Ok(e) => e,
        Err(e) => {
            tracing::warn!("exhaust smoke unavailable: {e:#}");
            return None;
        }
    };
    let recharge = match fx::load_effect(inst, fx::BOOST_RECHARGE) {
        Ok(e) => e,
        Err(e) => {
            tracing::warn!("boost recharge effect unavailable: {e:#}");
            return None;
        }
    };
    let mut boosts = Vec::new();
    for path in fx::BOOST_EFFECTS {
        match fx::load_effect(inst, path) {
            Ok(e) => boosts.push(e),
            Err(e) => {
                tracing::warn!("boost flames unavailable: {e:#}");
                return None;
            }
        }
    }
    tracing::info!(
        "car effects: {} nozzles, smoke of {} emitter(s), boost flames of {} emitters",
        nozzles.len(),
        smoke.effect.descriptors.len(),
        boosts[0].effect.descriptors.len()
    );
    Some(fx::CarFx::new(&smoke, &boosts, &recharge, nozzles, 0xE5CA))
}

/// The tyre-mark settings of each surface id (`SURFACELIST.BIN`); the tarmac entry stands in for ids with no record.
fn load_mark_surfaces(inst: &Install) -> Vec<skids::MarkSurface> {
    let fx = inst
        .file_index("SURFACELIST.BIN")
        .and_then(|f| {
            inst.ids_of_type(f, 0x1c)
                .ok()
                .and_then(|ids| ids.first().copied())
                .and_then(|id| inst.load(id, Some(f)).ok())
        })
        .map(|l| bp_vehicle::parse_surface_fx(&l.main))
        .unwrap_or_default();
    let out: Vec<skids::MarkSurface> = fx
        .iter()
        .map(|s| {
            s.map_or(skids::MarkSurface::ROAD, |s| skids::MarkSurface {
                start: s.start,
                end: s.end,
                threshold: s.skid_threshold,
                enabled: s.skid_enabled,
                kind: s.skid_type.clamp(0, 7) as u8,
            })
        })
        .collect();
    tracing::info!(
        "tyre marks: {} surfaces, {} lay marks",
        out.len(),
        out.iter().filter(|s| s.enabled).count()
    );
    out
}

/// The tyre-grip / drag table per surface (`KAVF_SURFACE_*`, BrnVehicleManager.cpp:2170-2281, from `SURFACELIST.BIN`)
/// and the car's own blend factors (base attribs `Surface*Factor`), or None when either is missing.
fn load_surface_physics(
    inst: &Install,
    handling: Option<&bp_vehicle::Handling>,
) -> Option<(
    vehicle_sim::surface::SurfaceTable,
    vehicle_sim::surface::SurfaceBlend,
)> {
    use vehicle_sim::surface::{SurfaceBlend, SurfaceProps, SurfaceTable};
    let h = handling?;
    let file = inst.file_index("SURFACELIST.BIN")?;
    let id = *inst.ids_of_type(file, 0x1c).ok()?.first()?;
    let rows =
        bp_vehicle::surface_physics::parse_surface_physics(&inst.load(id, Some(file)).ok()?.main);
    let table = SurfaceTable::new(
        rows.into_iter()
            .map(|r| {
                r.map(|r| SurfaceProps {
                    roughness: r.roughness,
                    linear_drag: r.linear_drag,
                    grip: r.grip,
                })
            })
            .collect(),
    );
    let blend = SurfaceBlend {
        front_grip: h.base.get("SurfaceFrontGripFactor")?,
        rear_grip: h.base.get("SurfaceRearGripFactor")?,
        roughness: h.base.get("SurfaceRoughnessFactor")?,
        linear_drag: h.base.get("SurfaceDragFactor")?,
    };
    tracing::info!(
        "surface grip: blend front {:.3} rear {:.3} drag {:.3}",
        blend.front_grip,
        blend.rear_grip,
        blend.linear_drag
    );
    Some((table, blend))
}

/// `CollisionTag::GetAISectionIndex` (group tag & `KU_MAX_AI_SECTION_INDEX` 0x7FFF): the AI section a collision
/// record belongs to. The group tag is the LOW half of the props word here (the material tag is the high half, see
/// `surface_id`); 0x7FFF is no section (roofs, decks and other non-road geometry).
fn tag_ai_section(props: u32) -> Option<u16> {
    let section = (props & 0x7FFF) as u16;
    (section != 0x7FFF).then_some(section)
}

/// The first road surface below `from`: hits on geometry with no AI section (a structure over the road) are passed
/// through, as the reset must put the car on the road itself. Falls back to the first hit of any kind.
fn road_below(ground: &CollisionWorld, from: Vec3, max: f32) -> Option<(Vec3, Vec3)> {
    let mut origin = from;
    let mut first = None;
    for _ in 0..4 {
        let left = max - (from.y - origin.y);
        if left <= 0.0 {
            break;
        }
        let Some(h) = ground.raycast(origin.to_array(), [0.0, -1.0, 0.0], left) else {
            break;
        };
        let hit = (Vec3::from(h.point), Vec3::from(h.normal));
        first.get_or_insert(hit);
        if tag_ai_section(h.props).is_some() {
            return Some(hit);
        }
        origin = hit.0 - Vec3::Y * 0.05;
    }
    first
}

/// The surface id of a collision record (`(tag >> 4) & 0x3F` of the material tag in the high half of its first word).
fn surface_id(props: u32) -> usize {
    ((props >> 20) & 0x3F) as usize
}

/// The boost bar's rules and earning rates (`boostparamsasset` collection 576013, the one `BoostBurnout5` reads) from
/// `WORLDVAULT.BIN`, when present.
/// The car's VehicleListEntry boost stats: car type (+0xE8) and boost / loss levels (+0x98 / +0x9A), the arguments of
/// `RaceCarEntityModule::HandleCarStatsUpdate` (BrnRaceCarEntityModule.cpp:3336-3352).
fn load_car_boost_stats(
    inst: &Install,
    vehicle: &str,
) -> Option<bp_vehicle::car_boost::CarBoostStats> {
    let id = vehicle
        .strip_prefix("VEH_")
        .and_then(|v| v.strip_suffix("_GR.BIN"))?;
    let file = inst.file_index("VEHICLES/VEHICLELIST.BUNDLE")?;
    let list = *inst.ids_of_type(file, 0x10005).ok()?.first()?;
    let main = inst.load(list, Some(file)).ok()?.main;
    bp_vehicle::car_boost::vehicle_list_records(&main)
        .into_iter()
        .find(|r| {
            r.len() >= 8
                && bp_vehicle::decode_id(u64::from_le_bytes(r[..8].try_into().unwrap())) == id
        })
        .and_then(bp_vehicle::car_boost::car_boost_stats)
}

/// The boost bar for this car: its strategy from the car type (Danger B2 / Aggression B3 / Stunt B5,
/// `HandleCarStatsUpdate`), tuned from that strategy's own `boostparamsasset` collection, sized by the car's boost
/// stats. A car missing from the vehicle list keeps the Stunt bar of 10 segments.
fn load_car_boost_meter(
    inst: &Install,
    vehicle: &str,
) -> Option<vehicle_sim::boost_meter::BoostMeter> {
    use vehicle_sim::boost_meter::{BoostMeter, BoostType, BoostTypeParams};
    let stats = load_car_boost_stats(inst, vehicle);
    let car_type = stats.map_or(2, |s| s.car_type);
    let collection = bp_vehicle::car_boost::boost_params_collection(car_type).unwrap_or("576013");
    let (params, raw) = load_boost_meter(inst, collection)?;
    let kind = BoostType::from_car_type(car_type).unwrap_or(BoostType::Stunt);
    let (level, loss) = stats
        .filter(|s| s.boost_level > 0)
        .map_or((BOOST_BAR_SEGMENTS, 0), |s| (s.boost_level, s.loss_level));
    let mut meter = BoostMeter::new_for_type(kind, params, level, loss);
    meter.set_type_params(BoostTypeParams {
        chain_bonus: raw.boost_chain_bonus,
        stunt_jump: raw.stunt_jump_earning,
        stunt_billboard: raw.stunt_billboard_earning,
        stunt_smash: raw.stunt_smash_earning,
    });
    tracing::info!("boost bar: {kind:?} (car type {car_type}, collection {collection}), level {level}, loss level {loss}");
    Some(meter)
}

fn load_boost_meter(
    inst: &Install,
    collection: &str,
) -> Option<(
    vehicle_sim::boost_meter::BoostMeterParams,
    bp_vehicle::BoostMeterParams,
)> {
    let file = inst.file_index("WORLDVAULT.BIN")?;
    let vault = *inst.ids_of_type(file, 0x1c).ok()?.first()?;
    let p = bp_vehicle::parse_boost_meter_params(
        &inst.load(vault, Some(file)).ok()?.main,
        bp_ice::hash_key(collection),
    )?;
    tracing::info!("boost bar: air {:.1}/s, drift {:.1}/s, spin {:.1}/s, burn {:.1}/s, speed bonus {:.0}..{:.0} mph", p.air_earning, p.drift_earning, p.air_spin_earning, p.burn_rate_boost, p.speed_for_min_earning, p.speed_for_max_earning);
    Some((
        vehicle_sim::boost_meter::BoostMeterParams {
            near_miss_earning: p.near_miss_boost_earning,
            crash_escape_earning: p.crash_escape_boost_earning,
            traffic_check: p.traffic_check,
            takedown_earning: p.takedown_earning,
            trading_paint_earning: p.trading_paint_earning,
            slam_earning: p.slam_earning,
            shunt_earning: p.shunt_earning,
            grinding_earning: p.grinding_earning,
            rubbing_earning: p.rubbing_earning,
            oncoming_earning: p.on_coming,
            tailgating_earning: p.tailgating_earning,
            being_slammed: p.being_slammed,
            on_wrecked: p.on_wrecked,
            barrel_roll_earning: p.barrel_roll_earning,
            handbrake_180_earning: p.handbrake_180_earning,
            clean_landing: p.clean_landing,
            air_earning: p.air_earning,
            drift_earning: p.drift_earning,
            air_spin_earning: p.air_spin_earning,
            burn_rate_boost: p.burn_rate_boost,
            speed_for_min_earning: p.speed_for_min_earning,
            speed_for_max_earning: p.speed_for_max_earning,
        },
        p,
    ))
}

/// The car's chase-camera tuning from its attribute vault, when present.
fn load_camera(inst: &Install, vehicle: &str) -> Option<[f32; 17]> {
    let id = vehicle
        .strip_prefix("VEH_")
        .and_then(|v| v.strip_suffix("_GR.BIN"))?;
    let file = inst.file_index(&format!("VEHICLES/VEH_{id}_AT.BIN"))?;
    let vault = *inst.ids_of_type(file, 0x1c).ok()?.first()?;
    bp_vehicle::parse_camera_external(&inst.load(vault, Some(file)).ok()?.main)
}

/// Something to show or hear because of a crash.
enum Fx {
    Collision(audio::collision::CollisionInput),
    ResetAudio,
    /// A contact the car slid along (grinding or crash sparks, by the surface under it).
    Scrape(sparks::ScrapeFx),
    /// A step of a crashing car: the debris and smoke it sheds and the burst and dust of its contact.
    CrashStep(sparks::CrashStepFx),
    /// A wheel's tyre smoke for one step.
    Wheel(bp_spark::WheelSmoke),
    /// The jump-landing state machine's input for one step.
    Jump(bp_spark::JumpInput),
    /// A pane of a rival's glass smashed: the shards it throws.
    Glass(bp_deform::parts::GlassEvent),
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

/// The AI road sections (AI.DAT, `bp_events::data::streets::load_ai`) and their lookup: the data the
/// original's `ResetOnTrackManager` reads for every car's reset, the player's included. The sections
/// are loaded here rather than from the event catalog so free roam has them too. An empty set when
/// AI.DAT does not load, which leaves the host drop in charge.
fn load_reset_sections(
    inst: &Install,
) -> (
    std::sync::Arc<Vec<bp_ai::AiSection>>,
    std::sync::Arc<bp_ai::SectionLookup>,
) {
    match bp_events::data::streets::load_ai(inst) {
        Ok((sections, _speeds)) => {
            tracing::info!("crash reset: {} AI sections loaded", sections.len());
            let lookup = bp_ai::SectionLookup::new(&sections);
            (std::sync::Arc::new(sections), std::sync::Arc::new(lookup))
        }
        Err(e) => {
            tracing::warn!("crash reset: AI.DAT unavailable, the host drop is used: {e:#}");
            (
                std::sync::Arc::new(Vec::new()),
                std::sync::Arc::new(bp_ai::SectionLookup::new(&[])),
            )
        }
    }
}

/// The vehicle's deformation spec (sensors, tag points, driven points, parts).
fn load_deform_spec(
    inst: &Install,
    vehicle: &str,
) -> Option<std::sync::Arc<bp_deform::DeformationSpec>> {
    let id = vehicle
        .strip_prefix("VEH_")
        .and_then(|v| v.strip_suffix("_GR.BIN"))?;
    let file = inst.file_index(&format!("VEHICLES/VEH_{id}_AT.BIN"))?;
    let at = *inst.ids_of_type(file, 0x1001c).ok()?.first()?;
    bp_deform::DeformationSpec::parse(&inst.load(at, Some(file)).ok()?.main)
        .ok()
        .map(std::sync::Arc::new)
}

/// A vehicle simulated on the collision world.
/// Speed of the host's fallback drop, used only when no AI section pair is known (AI.DAT missing or
/// the car never on a usable section). HOST VALUE: the original's success arm places a crashed player
/// at `bp_ai::reset::PLAYER_CRASH_RESET_SPEED` (50 mph), its failure arm at the request speed capped
/// to 10 mph (`ProcessResetOnTrackResultQueue`, BrnRaceCarEntityModule_ResetPump.cpp:445-460).
const CRASH_RESET_SPEED: f32 = 0.0;
/// HOST fallback for a vehicle without `DriveTimeDeformLimit*` data (the four lanes; the decompilation's witness reads
/// {0.05, 0.2, 0.15, 0.4} for a retail car).
const DRIVE_TIME_LIMITS_FALLBACK: [f32; 4] = [0.05, 0.2, 0.15, 0.4];
/// How far back along the drive a crashed car is put back by the fallback drop. HOST VALUE: the
/// original does not walk a drive trail; it puts the car on its AI section pair (`reset_after_crash`).
const CRASH_RESET_LOOKBACK_STEPS: u64 = 120;
/// Driving positions remembered for the reset, one every this many steps.
const RESET_SAMPLE_EVERY: u64 = 15;
const RESET_SAMPLES: usize = 24;

/// The deformation sensors as the car's crumple zone (`vehicle_sim::contact::Crumple`).
struct SensorCrumple<'a> {
    def: &'a mut bp_deform::solve::DeformState,
    /// Sensor frame -> car body frame (relative to the centre of mass).
    origin: Vec3,
}

impl vehicle_sim::contact::Crumple for SensorCrumple<'_> {
    fn sensor_count(&self) -> usize {
        self.def.spec.sensors.len()
    }
    fn sensor_centre(&self, i: usize) -> Vec3 {
        Vec3::from(self.def.centres[i]) + self.origin
    }
    fn sensor_radius(&self, i: usize) -> f32 {
        self.def.spec.sensors[i].radius
    }
    fn absorb(
        &mut self,
        i: usize,
        local: Vec3,
        inv_inertia: f32,
        closing_speed: f32,
        dt: f32,
        crashing: bool,
    ) -> [f32; 6] {
        let imp = bp_deform::solve::Impulse {
            local: local.to_array(),
            inv_inertia,
            speed: closing_speed,
            dt,
            set: bp_deform::solve::AbsorptionSet::Normal,
            crashing,
        };
        self.def.apply_impulse(i, &imp)
    }
    fn scratch(
        &mut self,
        i: usize,
        sliding_speed: f32,
        scaled_impulse: f32,
        dt: f32,
        crashing: bool,
    ) {
        self.def
            .add_scratch(i, sliding_speed, scaled_impulse, dt, crashing);
    }
}

/// World-owned wreckage; repairs replace the car, not the bodies left on the road.
struct RoadDebris {
    body: bp_deform::parts::FreeBody,
    model: u64,
    file: u32,
    inverse: glam::Mat3,
    skin: Option<(Vec<Vec3>, Vec<f32>)>,
    glass_mask: u8,
    source: Option<Rc<GpuModel>>,
    meshes: Vec<usize>,
    /// A detached wheel (DetachedWheelManager slot) rather than a body panel (DetachedPartManager slot).
    wheel: bool,
}
/// `KU_MAX_DETACHED_PARTS` (BrnPhysicalBodyPartPool.h:154): the detached-part pool holds 50 bodies.
const MAX_ROAD_DEBRIS_PARTS: usize = 50;
/// `KI_MAX_DETACHED_WHEELS` (BrnDetachedWheelManager.h:128): the detached-wheel pool holds 20 wheels.
const MAX_ROAD_DEBRIS_WHEELS: usize = 20;
/// `ResetDeformation`'s `lbResetParts` (BrnDeformableObject_Lifecycle.cpp:600-612) is true when the reset
/// carries no damage or is reset type 1, and then RemovePhysicalPartsAndJoints releases every part. The
/// crash exit repairs the car (`vehicle_damage.reset()` in `reset_after_crash`), so the wreckage goes too.
/// UNCERTAIN: the original's crash-exit reset event carries zero damage; set false to keep the wreckage.
const CRASH_EXIT_RESETS_ROAD_PARTS: bool = true;

/// Whether a shed body may take a pool slot: the original's pools refuse a new body when full and evict
/// nothing (BrnPhysicalBodyPartPool.cpp:112-115; BrnDetachedWheelManager.cpp:219-222).
fn road_debris_has_room(held_parts: usize, held_wheels: usize, wheel: bool) -> bool {
    if wheel {
        held_wheels < MAX_ROAD_DEBRIS_WHEELS
    } else {
        held_parts < MAX_ROAD_DEBRIS_PARTS
    }
}

/// The live race cars for the convoy scan: the player in slot 0, then the rivals in RaceCar slots 1..=7
/// (`EntityId(RaceCar, slot + 1)`, traffic.rs `id`). Rivals are AI drivers (BrnAIDriverControls stamps
/// E_DRIVER_TYPE_AI, BrnVehicleDriverControls.h:249), which DriverIsTailgatable refuses
/// (BrnStuntOffencesManager.cpp:45-51), so no convoy forms against AI rivals. UNCERTAIN: whether retail
/// race rivals report another driver type.
fn convoy_cars(
    player_pos: Vec3,
    player_vel: Vec3,
    world: &bp_runtime::World,
) -> Vec<vehicle_sim::stunts::ConvoyCar> {
    use vehicle_sim::stunts::{ConvoyCar, ConvoyDriver};
    // speed_mph is GetSpeedMPH (+0x6C0) for the magnitude of the velocity; 0.447039992 is KF_MPH_TO_MPS.
    let car = |position: Vec3, velocity: Vec3, driver: ConvoyDriver| ConvoyCar {
        in_race: true,
        driver,
        position,
        velocity_dir: velocity.normalize_or_zero(),
        speed_mph: velocity.length() / 0.447039992,
    };
    let mut cars = vec![car(player_pos, player_vel, ConvoyDriver::Player)];
    for slot in 1..=7u16 {
        let id = bp_runtime::EntityId::new(bp_runtime::EntityType::RaceCar as u8, slot, 0);
        if let Some(state) = world.get(id) {
            cars.push(car(state.position, state.velocity, ConvoyDriver::Ai));
        }
    }
    cars
}

struct DropCar {
    /// Authored-world safety boundary; retail recovery remains owned by its existing systems.
    authored_spawn: Option<(Vec3, Vec3)>,
    authored_recoveries: u32,
    deform: Option<bp_deform::solve::DeformState>,
    fx: Vec<Fx>,
    /// Graphics part index -> deformation IK part index.
    ik_of_mesh: Vec<Option<usize>>,
    parts_configured: bool,
    /// (body part, mesh within it) -> glass pane it draws.
    glass_of: HashMap<(usize, usize), usize>,
    glass_strength: [f32; 8],
    fractured_glass: Vec<(usize, usize, Placed)>,
    /// Skin offsets and scratch amounts frozen when a part came off (it keeps its dents and its scuffs).
    frozen: HashMap<usize, (Vec<Vec3>, Vec<f32>)>,
    /// Seconds the car stays in the crashing state after a hard hit (full-strength deformation).
    crash_timer: f32,
    vehicle_damage: vehicle_sim::vehicle_damage::DamageState,
    pre_velocity: Vec3,
    /// Set when the wrecked car was put back on the road: the `Car_Reset` screen effect plays once.
    /// (step, position, heading) samples of normal driving, oldest first, for the crash reset.
    drive_trail: std::collections::VecDeque<(u64, Vec3, Vec3)>,
    /// Step at which the current crash began.
    crash_step: u64,
    /// AI road sections (AI.DAT) and their lookup, for the reset pair the crash exit places the car on
    /// (`ResetOnTrackManager`'s section data). Empty when AI.DAT did not load: the host drop is used.
    reset_sections: std::sync::Arc<Vec<bp_ai::AiSection>>,
    reset_lookup: std::sync::Arc<bp_ai::SectionLookup>,
    /// The section pair and last good point the player's reset reads (`AICar` reset fields).
    reset_track: bp_ai::reset::PlayerResetTrack,
    /// The AI section of the ground under the player at the last drive sample (`muCurrAISection`), for the rivals'
    /// behind-player resets.
    under_section: Option<u16>,
    /// Recent reset poses `AvoidObstacles` checks against (`ResetOnTrackManager::mRecentResets`).
    reset_manager: bp_ai::reset::ResetManager,
    /// The authored crash replay camera (None when CAMERAS.BUNDLE is missing).
    crash_dir: Option<bp_camera::crash::CrashDirector>,
    pending_hit: Option<bp_camera::crash::HitInfo>,
    /// The last car-vs-car contact the player had (other car, runtime tick): a crash that starts right after it is a
    /// crash into that car, not the world.
    car_contact: Option<(bp_runtime::EntityId, u64)>,
    /// The car the running crash replay was into (the take's car 2).
    crash_other: Option<bp_runtime::EntityId>,
    /// Who took the player down (the "taken down" camera films from there).
    killer: Option<bp_runtime::EntityId>,
    /// Cars that took the player down: taking one of them down is a revenge takedown (the shutdown camera).
    revenge_from: Vec<bp_runtime::EntityId>,
    crash_out: Option<bp_camera::crash::CrashOutput>,
    /// The takedown cam (ICE take from the takedown shot group) and what it produced this tick.
    takedown_dir: Option<bp_camera::takedown::TakedownDirector>,
    takedown_out: Option<bp_camera::takedown::TakedownOutput>,
    takedown_victim: Option<bp_runtime::EntityId>,
    /// Rivals shut down in free burn, waiting for the takedown cam to end (`EndTakedownCamera` posts
    /// `ShutdownFinished`), with the step they were shut down at.
    shutdown_pending: Vec<(bp_runtime::EntityId, u64)>,
    /// The hit-traffic helicam and its pose this frame.
    hit_traffic: bp_camera::hit_traffic::HitTrafficCam,
    hit_traffic_pose: Option<bp_camera::CameraPose>,
    /// The pursuit-start camera (MW `Director::PursuitStart`) and its pose this frame.
    pursuit_cam: Option<pursuit_cam::PursuitCam>,
    pursuit_out: Option<pursuit_cam::PursuitCamOutput>,
    /// The pursuit-start camera began this frame (play MW's spot-cop sting).
    pursuit_cam_started: bool,
    /// The last tick a police car was taken down (its Burnout takedown caption is not shown).
    cop_takedown_tick: Option<u64>,
    /// The vehicle's drive-time deform limits (`DriveTimeDeformLimit*`, the attribute's x, y, z, w lanes): crushed past
    /// them, a crashed car is wrecked and reset instead of driving away.
    drive_time_limits: [f32; 4],
    /// A screen-effect hook a camera asked for this frame (taken by the pfx driver).
    pending_hook: Option<&'static str>,
    /// The race-start cam and what it produced this tick.
    intro_dir: Option<bp_camera::intro::IntroDirector>,
    intro_out: Option<bp_camera::intro::IntroOutput>,
    /// Simulation speed the replay asks for (1 = real time).
    sim_scale: f32,
    max_speed_mph: f32,
    half_extents: Vec3,
    speed_before_mph: f32,
    deform_dirty: bool,
    /// The deformation state last written to the GPU in full (`deform_key`); while it holds, nothing is re-uploaded.
    deform_uploaded: Option<u64>,
    /// The dent offsets (and paint wear) before the last physics tick, so the drawn dent can be blended with the render
    /// fraction like the car's pose: in slow motion a tick spans several frames and the dent would otherwise step.
    prev_skin: Option<(Vec<Vec3>, Vec<f32>)>,
    /// The boost bar (None when the game's tuning is unreadable: the button then boosts freely).
    meter: Option<vehicle_sim::boost_meter::BoostMeter>,
    /// The boost gauge's state across frames: fire, flame, chunk gain and shatter (`hud::logic::BoostFx`).
    boost_fx: hud::logic::BoostFx,
    stunts: vehicle_sim::stunts::StuntDetector,
    /// The boost button is held.
    boost_button: bool,
    /// NFS Most Wanted's speedbreaker (`vehicle_sim::speedbreaker`): its charge, and the world clock it slows.
    speedbreaker: vehicle_sim::speedbreaker::SpeedBreaker,
    /// The speedbreaker button was held last frame (it toggles on the press).
    speedbreaker_held: bool,
    /// `--auto-speedbreaker`: switch it on whenever it can start.
    speedbreaker_auto: bool,
    /// The speedbreaker's screen look (MW `IVisualTreatment::PursuitBreaker`) and sound filter sweep.
    breaker_look: vehicle_sim::speedbreaker::look::Look,
    breaker_filter: vehicle_sim::speedbreaker::sound::FilterFade,
    /// The speedbreaker turned on (true) or off since the sound last looked.
    speedbreaker_cues: Vec<bool>,
    /// The tyre marks the wheels have laid, and the mesh they are drawn with.
    skids: skids::SkidMarks,
    /// Tyre-mark settings by surface id.
    mark_surfaces: Vec<skids::MarkSurface>,
    /// Tyre grip and drag per surface, with this car's blend (`GetSurfaceGrip`); None keeps plain road.
    surface_physics: Option<(
        vehicle_sim::surface::SurfaceTable,
        vehicle_sim::surface::SurfaceBlend,
    )>,
    spark_surfaces: Vec<sparks::SurfaceSpark>,
    skid_mesh: Option<usize>,
    skid_built_at: f32,
    /// The exhaust smoke and boost flames (None when the effect files are unreadable).
    car_fx: Option<fx::CarFx>,
    glass_fx: Option<fx::GlassFx>,
    /// The dust a landing wheel kicks up.
    dust_fx: Option<fx::DustFx>,
    /// The Showtime bounce explosion (`ExploShort`, three round-robin slots).
    bounce_fx: Option<fx::DustFx>,
    /// The car's centre and rotation at the previous physics step (the crash trail sweeps between them).
    fx_prev: Option<(Vec3, glam::Mat3)>,
    glass_debris: Option<glass::Debris>,
    lights: Option<lights::Lights>,
    /// Brake-disc heat and its glow (a presentation extra, see `brake_glow`).
    brake_glow: brake_glow::BrakeGlow,
    /// The engine's exhaust pops (gear changes and lifting off the throttle).
    pop_source: fx::PopSource,
    /// Source signed body-axis air rotation, retained until one second of stable traction.
    boost_rotations: vehicle_sim::boost_rotations::BoostRotations,
    /// Max absolute yaw/roll rotation in radians (`SetSpinAngle`).
    air_spin: f32,
    camera: bp_camera::ChaseCamera,
    cam_pose: Option<bp_camera::CameraPose>,
    cam_collision: bp_camera::CameraCollision,
    /// Width / height of the window, for the camera's collision box.
    aspect: f32,
    /// Camera pose one fixed step earlier, for blending between steps.
    cam_prev: Option<bp_camera::CameraPose>,
    prev_pos: Vec3,
    prev_rot: glam::Quat,
    /// Hub offset, steer angle and spin of each wheel before the last step, so the wheels are blended like the body.
    prev_wheels: [(Vec3, f32, f32); 4],
    /// Fraction of a fixed step the renderer is past the last simulated one.
    alpha: f32,
    look_stick: (f32, f32),
    look_back: bool,
    /// C held: the chase / bumper cycle control (`bp_camera::camera_cycle`, UpdateCameraCycleControl).
    camera_cycle_held: bool,
    camera_cycler: bp_camera::camera_cycle::CameraCycler,
    /// The bumper camera (`bp_camera::bumper`); the record is a placeholder until the car's camerabumperbehaviour loads.
    bumper: bp_camera::bumper::BumperCamera,
    bumper_rng: bp_camera::Rng,
    prev_look_back: bool,
    time_in_air: f32,
    seen_impact_step: u64,
    body: Vec<Placed>,
    wheel_model: u64,
    debris: std::collections::VecDeque<RoadDebris>,
    retired_debris_meshes: Vec<usize>,
    wheel_file: u32,
    placements: [bp_vehicle::WheelPlacement; 4],
    sim: vehicle_sim::any_car::AnyCar,
    /// Centre of mass height above the model origin (ground contact plane) at rest.
    com_h: f32,
    /// Where the physics frame (centre of mass) sits in the car's model space: the deformation spec's `mMeshOffset`
    /// (the original's physics position of a graphics point is `graphics - mMeshOffset`), or straight above the
    /// ground contact plane by `com_h` without a spec. The body, the wheel hubs and the sensors all go through it.
    model_offset: Vec3,
    /// Vault base `CoMOffset` (x = 0): physics position - this = the graphics transform.
    graphics_com_offset: Option<Vec3>,
    ground: CollisionWorld,
    trace: Vec<String>,
    /// CPU ms of the fixed steps since the profiler last took them: car physics, traffic, police, everything else
    step_ms: [f64; 4],
    /// "everything else" split by `REST_NAMES`
    rest_ms: [f64; REST_NAMES.len()],
    /// `deform_contacts` split by `DEFORM_NAMES`
    deform_ms: [f64; DEFORM_NAMES.len()],
    wheel_trace_diagnostics: bool,
    clock: platform::clock::FixedClock,
    /// The event framework host (`events`), ticked at the end of every fixed step; None outside --world --drop-car.
    events: Option<Box<events::EventHost>>,
    /// `--police`: the pursuit host, ticked after the traffic every fixed step.
    police: Option<Box<police::PoliceHost>>,
    world_interactions: Option<world_interactions::WorldInteractions>,
    prop_static_instances: HashSet<u32>,
    /// Set whenever `reset_after_crash` teleports the car back onto the road (so rewind clears pre-teleport history).
    reset_teleported: bool,
}

const SIM_HZ: u32 = 60;
/// Segments of the boost bar. The retail value is the car's boost stat from the player's progression (no counterpart
/// here); a full bar of 100 is the base class's own default (`BoostStrategy::Prepare`, `mfMaxBoost = 100`).
const BOOST_BAR_SEGMENTS: i32 = 10;
/// Set on the wheel model's id to ask the streamer for the copy drawn with the blurred (spinning) technique.
const WHEEL_BLURRED: u64 = 1 << 61;
/// A wheel turning faster than this (rad/s) is drawn blurred (`gvWheelBlurConstants`).
const WHEEL_BLUR_RAD_S: f32 = 30.0;

impl DropCar {
    /// Source RenderRaceCar excludes these bits as soon as a pane cracks.
    fn glass_damage_mask(&self) -> u8 {
        self.deform.as_ref().map_or(0, |def| {
            def.spec
                .glass
                .iter()
                .enumerate()
                .fold(0, |mask, (pane, spec)| {
                    if def.glass_state(pane) == bp_deform::parts::GlassState::Intact {
                        mask
                    } else {
                        mask | 1u8.checked_shl((spec.part_type - 16) as u32).unwrap_or(0)
                    }
                })
        })
    }
    fn hide_body_mesh(&self, part: usize, mesh: usize, flags: u8) -> bool {
        if flags & self.glass_damage_mask() != 0 {
            return true;
        }
        // Older assets also carry an unflagged transparent layer; the pane mapping covers it.
        self.glass_of.get(&(part, mesh)).is_some_and(|&pane| {
            self.deform.as_ref().is_some_and(|def| {
                def.glass_state(pane) == bp_deform::parts::GlassState::Smashed
                    || (def.glass_state(pane) == bp_deform::parts::GlassState::Cracked
                        && self.fractured_glass.iter().any(|(p, _, _)| *p == pane))
            })
        })
    }

    /// Advance the chase camera by one rendered frame.
    fn update_camera(&mut self, dt: f32, stick: (f32, f32), look_back: bool) {
        let sim = &self.sim;
        let rot = glam::Mat3::from_quat(sim.rot());
        // the original's eye target is the car's graphics transform: the physics position minus
        // the vault CoMOffset (base +0x20, x lane forced to 0; zero on CARBB1GT); without the
        // record, the road point below
        let origin = match self.graphics_com_offset {
            Some(c) => sim.pos() - rot * c,
            None => sim.pos() - rot.y_axis * self.com_h,
        };
        let v = sim.lin_vel();
        let mph = sim.forward_speed() / bp_camera::MPH_TO_MPS;
        let airborne = sim.airborne();
        self.time_in_air = sim.time_in_air();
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
        // tapping C flips chase <-> bumper (UpdateCameraCycleControl); the bumper replaces the chase pose
        let bumper_shown = self
            .camera_cycler
            .step(dt, self.camera_cycle_held, look_back)
            == bp_camera::camera_cycle::GameplayCamera::Bumper;
        if bumper_shown {
            let speed_ratio = (mph / view.max_boost_speed_mph.max(1.0)).clamp(0.0, 1.0);
            let input = bp_camera::bumper::BumperInput {
                dt,
                car: bp_camera::Frame {
                    r: view.eye_target.r,
                    t: view.eye_target.t,
                },
                // per-wheel contacts are not exposed here: all four share the airborne flag
                wheel_on_ground: [!airborne; 4],
                wheel_normal: [Vec3::Y; 4],
                speed_mph: mph,
                resetting: false,
                half_extent_z: view.look_extent.z,
                aabb_min_z: -view.look_extent.z,
                aabb_max_z: view.look_extent.z,
                time_in_air: self.time_in_air,
                above_ground: None,
                hardest_impact: hardest,
                temp_fov_boost: 0.0,
                speed_ratio,
                lookback: look_back,
                lookback_edge: look_back != self.prev_look_back,
            };
            pose = self.bumper.update(&input, &mut self.bumper_rng).pose;
        }
        self.prev_look_back = look_back;
        if !bumper_shown {
            // keep the camera out of walls (the original starts its line tests at the car)
            let ground = &self.ground;
            let ray = |from: Vec3, to: Vec3| -> Option<(Vec3, Vec3)> {
                let d = to - from;
                let len = d.length();
                if len < 1e-4 {
                    return None;
                }
                ground
                    .raycast(from.to_array(), (d / len).to_array(), len)
                    .map(|h| (Vec3::from(h.point), Vec3::from(h.normal)))
            };
            // the original starts the lines at the eye target (the car's graphics transform)
            let target = origin;
            self.cam_collision
                .resolve(&mut pose.frame, pose.fov_deg, self.aspect, target, &ray);
        }
        self.cam_pose = Some(pose);
        if self.cam_prev.is_none() {
            self.cam_prev = self.cam_pose;
        }
    }

    /// Body position and orientation as drawn: blended between the last two fixed steps.
    fn render_pose(&self) -> (Vec3, glam::Quat) {
        let a = self.alpha.clamp(0.0, 1.0);
        (
            self.prev_pos.lerp(self.sim.pos(), a),
            self.prev_rot.slerp(self.sim.rot(), a),
        )
    }

    /// The chase camera as drawn: blended between the last two fixed steps.
    fn render_camera(&self) -> Option<bp_camera::CameraPose> {
        let (cur, prev) = (self.cam_pose?, self.cam_prev?);
        let a = self.alpha.clamp(0.0, 1.0);
        let q = glam::Quat::from_mat3(&prev.frame.r).slerp(glam::Quat::from_mat3(&cur.frame.r), a);
        Some(bp_camera::CameraPose {
            frame: bp_camera::Frame {
                r: glam::Mat3::from_quat(q),
                t: prev.frame.t.lerp(cur.frame.t, a),
            },
            fov_deg: prev.fov_deg + (cur.fov_deg - prev.fov_deg) * a,
        })
    }

    fn damage_audio(&mut self, material: u64, action: u32, contact_id: u64) {
        let Some(car) = self.sim.faithful() else {
            return;
        };
        let Some((point, n, closing)) = car.crash.last_contacts.hardest else {
            return;
        };
        let r = point - car.body.pos;
        let denom =
            1. / car.body.mass + n.dot((car.body.world_inverse_inertia() * r.cross(n)).cross(r));
        self.fx
            .push(Fx::Collision(audio::collision::CollisionInput {
                contact_id,
                impulse_ns: closing.max(0.) / denom.max(1e-8),
                relative_speed: closing,
                physics_dt: 1. / SIM_HZ as f32,
                material_a: material,
                material_b: 2,
                action,
                fatal: car.crash.crashing,
                ..Default::default()
            }));
    }
    /// Feed this step's sensor-sphere contacts with the world to the deformation model. Uses the
    /// velocity before the step, at the pose the step is about to reach.
    fn deform_contacts(&mut self, dt: f32, runtime: &mut bp_runtime::World) {
        let wheel_mats = [0, 1, 2, 3].map(|i| self.wheel_matrix(i));
        let spin = [0, 1, 2, 3].map(|i| self.sim.wheel_omega(i));
        let Some(def) = &mut self.deform else { return };
        let Some((mass, inv_i)) = self.sim.mass_and_inverse_inertia() else {
            return;
        };
        let mut lap = Instant::now();
        let mut split = [0.0f64; DEFORM_NAMES.len()];
        macro_rules! lap {
            ($i:expr) => {{
                let now = Instant::now();
                split[$i] += (now - lap).as_secs_f64() * 1e3;
                lap = now;
            }};
        }
        let rot = glam::Mat3::from_quat(self.sim.rot());
        let pos = self.sim.pos();
        let (lin, ang) = (self.sim.lin_vel(), self.sim.ang_vel());
        let upright = rot.y_axis.y > 0.5;
        let origin = Vec3::from(def.spec.mesh_offset) - self.model_offset;
        self.crash_timer = (self.crash_timer - dt).max(0.0);
        let crash_speed = self.sim.crash_speed_mps();
        self.speed_before_mph = lin.length() / bp_camera::MPH_TO_MPS;
        let predicted = pos + lin * dt;
        // with the faithful car the sensors meet the world inside its own step (see step_once)
        let sensors_in_car = self.sim.is_faithful();
        for i in 0..if sensors_in_car {
            0
        } else {
            def.spec.sensors.len()
        } {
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
                    self.fx.push(Fx::Scrape(sparks::resolve_scrape(
                        &self.ground,
                        &self.spark_surfaces,
                        point,
                        n,
                        lin,
                        self.crash_timer > 0.0,
                        dt,
                    )));
                }
                if vn >= -0.05 {
                    continue;
                }
                let d = 1.0 / mass + n.dot((inv_i * r.cross(n)).cross(r));
                let j = -vn / d;
                self.fx
                    .push(Fx::Collision(audio::collision::CollisionInput {
                        contact_id: i as u64,
                        impulse_ns: j,
                        relative_speed: -vn,
                        physics_dt: dt,
                        ..Default::default()
                    }));
                if crash_speed.is_some_and(|s| -vn >= s) {
                    if self.crash_timer <= 0.0 {
                        self.pending_hit = Some(bp_camera::crash::HitInfo {
                            normal_out: -n,
                            speed_mph: lin.length() / bp_camera::MPH_TO_MPS,
                            vs_wall: true,
                        });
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
                let slide_len = slide.length();
                if slide_len * slide_len >= 1e-4 {
                    def.add_scratch(
                        i,
                        slide_len,
                        j * 0.5 * slide_len.min(1.0),
                        dt,
                        self.crash_timer > 0.0,
                    );
                }
                self.deform_dirty = true;
                self.deform_uploaded = None;
            }
        }
        lap!(0);
        def.update();
        lap!(1);
        let frame = bp_deform::parts::CarFrame { rot, pos, lin, ang };
        let ground = &self.ground;
        // Loose and torn-off panels probe the world with many small spheres (26 points, swept and corrected up to
        // thousands of times a tick for one panel resting on a wall). Each is answered from the triangles near it,
        // gathered once per region this tick, instead of scanning whole collision soups; the answers are identical
        // (`collision_bp::NearTriangles`).
        let regions = std::cell::RefCell::new(Vec::<collision_bp::NearTriangles>::new());
        let world = |p: Vec3, r: f32| -> Vec<(Vec3, Vec3, f32)> {
            let at = p.to_array();
            let mut regions = regions.borrow_mut();
            let i = match regions.iter().position(|n| n.covers(at, r)) {
                Some(i) => i,
                None => {
                    regions.push(ground.near(at, r.max(PART_QUERY_REGION)));
                    regions.len() - 1
                }
            };
            regions[i]
                .sphere_contacts(at, r, 2)
                .into_iter()
                .map(|c| (Vec3::from(c.point), Vec3::from(c.normal), c.depth))
                .collect()
        };
        let mut damage_events = [(0u64, 0u32, 0u64); 16];
        let mut damage_count = 0;
        if self.parts_configured {
            for e in def.step_parts(&frame, self.crash_timer > 0.0, dt, &world) {
                if !e.hinged {
                    runtime.emit(bp_runtime::Event::PartDetached {
                        vehicle: bp_runtime::PLAYER,
                        part: e.part as u16,
                        position: e.position,
                    });
                }
                tracing::info!(
                    "part {} (type {}) {} at {:.1?}",
                    e.part,
                    e.part_type,
                    if e.hinged { "hinged loose" } else { "torn off" },
                    e.position
                );
                if damage_count < 16 {
                    damage_events[damage_count] =
                        (64, if e.hinged { 4 } else { 2 }, 0x20000 + e.part as u64);
                    damage_count += 1;
                }
                self.deform_dirty = true;
                self.deform_uploaded = None;
            }
            lap!(2);
            for i in def.step_wheels(&frame, self.crash_timer > 0.0, false, wheel_mats, spin) {
                tracing::info!("wheel {i} torn off");
                self.sim.detach_wheel(i);
                runtime.emit(bp_runtime::Event::PartDetached {
                    vehicle: bp_runtime::PLAYER,
                    part: (512 + i) as u16,
                    position: wheel_mats[i].w_axis.truncate(),
                });
                if damage_count < 16 {
                    damage_events[damage_count] = (1024, 2, 0x30000 + i as u64);
                    damage_count += 1;
                }
                self.deform_dirty = true;
                self.deform_uploaded = None;
            }
            // a wheel being twisted off stops spinning (Wheel::Twist; mu8State 1 aliases the locked inertia test)
            for i in 0..4 {
                if def.wheel_twisting(i) {
                    self.sim.twist_wheel(i);
                }
            }
            lap!(3);
            def.step_free_parts(dt, None, &world);
            lap!(4);
        }
        // Glass events depend on the deformation spec, not streamed panel geometry.
        for event in def.update_glass_events(&frame, origin, false) {
            if event.state == bp_deform::parts::GlassState::Cracked && event.pane < 8 {
                let old = self.glass_strength[event.pane];
                glass::retain_fracture(&mut self.glass_strength[event.pane], event.crack_amount);
                if self.glass_strength[event.pane] - old > 0.02 {
                    tracing::info!(
                        "glass crack pane {}: {:.3} (physics tick {})",
                        event.pane,
                        self.glass_strength[event.pane],
                        runtime.tick()
                    );
                }
            }
            if event.state == bp_deform::parts::GlassState::Smashed {
                if let Some(fx) = &mut self.glass_fx {
                    fx.fire(&event);
                }
                if let Some(debris) = &mut self.glass_debris {
                    debris.fire(
                        &event,
                        self.crash_timer > 0.0
                            || self.sim.faithful().is_some_and(|c| c.crash.crashing),
                    );
                }
                // Glass InputCollision uses PlayerCar vs the exact pane material and
                // KF_MAX_IMPULSE=3, independent of the last physical contact's impulse.
                let material = if (16..=19).contains(&event.part_type) {
                    256
                } else {
                    512
                };
                self.fx
                    .push(Fx::Collision(audio::collision::CollisionInput {
                        contact_id: 0x40000 + event.pane as u64,
                        material_a: 2,
                        material_b: material,
                        impulse_ns: 3.0 * 320000.0 * dt,
                        physics_dt: dt,
                        relative_speed: 3.0,
                        action: 1,
                        ..Default::default()
                    }));
            }
            self.deform_dirty = true;
            self.deform_uploaded = None;
        }
        for (material, action, id) in damage_events.into_iter().take(damage_count) {
            self.damage_audio(material, action, id);
        }
        lap!(5);
        for (m, t) in self.deform_ms.iter_mut().zip(split) {
            *m += t;
        }
    }

    /// Debug aid: scuff the paint of the sensors on one side of the car to `amount`.
    fn debug_scratch(&mut self, amount: f32, side: &str) {
        let Some(d) = &mut self.deform else { return };
        let pick: fn(&[f32; 3]) -> f32 = match side {
            "rear" => |o| -o[2],
            "left" => |o| o[0],
            "right" => |o| -o[0],
            _ => |o| o[2],
        };
        let best = (0..d.spec.sensors.len())
            .map(|i| pick(&d.spec.sensors[i].offset))
            .fold(f32::MIN, f32::max);
        for i in 0..d.spec.sensors.len() {
            if pick(&d.spec.sensors[i].offset) > best - 0.9 {
                d.scratch[i] = amount;
            }
        }
        self.deform_dirty = true;
        self.deform_uploaded = None;
    }

    /// Debug aid: hit the car with a synthetic impact and let the part model settle.
    fn debug_dent(&mut self, speed: f32, side: &str) {
        let mut frame = self.car_frame();
        let wheel_mats = [0, 1, 2, 3].map(|i| self.wheel_matrix(i));
        let spin = [0, 1, 2, 3].map(|i| self.sim.wheel_omega(i));
        let mut gone: Vec<usize> = Vec::new();
        let ground = &self.ground;
        let world = |p: Vec3, r: f32| -> Vec<(Vec3, Vec3, f32)> {
            ground
                .sphere_contacts(p.to_array(), r, 2)
                .into_iter()
                .map(|c| (Vec3::from(c.point), Vec3::from(c.normal), c.depth))
                .collect()
        };
        let Some(d) = &mut self.deform else { return };
        let (axis, pick): (Vec3, fn(&[f32; 3]) -> f32) = match side {
            "rear" => (Vec3::Z, |o| -o[2]),
            "left" => (Vec3::NEG_X, |o| o[0]),
            "right" => (Vec3::X, |o| -o[0]),
            _ => (Vec3::NEG_Z, |o| o[2]),
        };
        let best = (0..d.spec.sensors.len())
            .map(|i| pick(&d.spec.sensors[i].offset))
            .fold(f32::MIN, f32::max);
        let hit: Vec<usize> = (0..d.spec.sensors.len())
            .filter(|&i| pick(&d.spec.sensors[i].offset) > best - 0.5)
            .collect();
        let mass = 1360.0f32;
        for _ in 0..(speed as u32 + 4) {
            frame.lin = frame.rot.z_axis * speed;
            for &i in &hit {
                let imp = bp_deform::solve::Impulse {
                    local: (axis * mass * speed * 0.6 / hit.len() as f32).to_array(),
                    inv_inertia: 1.5 / mass,
                    speed,
                    dt: 1.0 / 60.0,
                    set: bp_deform::solve::AbsorptionSet::Normal,
                    crashing: true,
                };
                d.apply_impulse(i, &imp);
            }
            d.update();
            for e in d.step_parts(&frame, true, 1.0 / 60.0, &world) {
                tracing::info!(
                    "part {} (type {}) {}",
                    e.part,
                    e.part_type,
                    if e.hinged { "hinged loose" } else { "torn off" }
                );
            }
            gone.extend(d.step_wheels(&frame, true, false, wheel_mats, spin));
            let origin = Vec3::from(d.spec.mesh_offset) - self.model_offset;
            for event in d.update_glass_events(&frame, origin, false) {
                if event.state == bp_deform::parts::GlassState::Cracked && event.pane < 8 {
                    glass::retain_fracture(
                        &mut self.glass_strength[event.pane],
                        event.crack_amount,
                    );
                }
                if let Some(fx) = &mut self.glass_fx {
                    fx.fire(&event);
                }
                if let Some(debris) = &mut self.glass_debris {
                    debris.fire(&event, true);
                }
            }
        }
        // --dent renders immediately: advance the effects one tick so the authored emitters fire.
        let vehicle = Mat4::from_mat3_translation(frame.rot, frame.pos);
        if let Some(fx) = &mut self.glass_fx {
            fx.update(1.0 / 60.0, vehicle);
        }
        if let Some(debris) = &mut self.glass_debris {
            debris.update(1.0 / 60.0, &|_, _, _| None);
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
        self.deform_uploaded = None;
    }

    /// Advance the crash replay camera by one rendered frame of `dt` real seconds in which the
    /// simulation ran `steps` fixed steps.
    fn update_crash_cam(&mut self, dt: f32, steps: u32, runtime: &bp_runtime::World) {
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
            ground
                .raycast(from.to_array(), (d / len).to_array(), len)
                .map(|h| (Vec3::from(h.point), Vec3::from(h.normal)))
        };
        let down_hit = ground.raycast(self.sim.pos().to_array(), [0.0, -1.0, 0.0], 3.0);
        let down = down_hit.as_ref().map(|h| Vec3::from(h.normal));
        // RaceCarState::mAboveGroundTestResult: no hit inside the 3 m ray is !mbValid (airborne)
        let ground_test =
            bp_camera::impact_slomo::GroundTest::from_distance(down_hit.as_ref().map(|h| h.t));
        // ApplySlomoAndShake skips the impact slow motion while meEventType is 0 (offline race) or 3 (road rage)
        // (BrnArbStateCrashing.cpp:400-405); free roam is E_MODE_NONE.
        let event_owns_timing = matches!(
            self.events.as_ref().and_then(|e| e.mode_kind()),
            Some(bp_events::ModeKind::Race | bp_events::ModeKind::RoadRage)
        );
        let gameplay = self.cam_pose.unwrap_or(bp_camera::CameraPose {
            frame: car,
            fov_deg: 90.0,
        });
        // a crash that starts within a third of a second of a car-vs-car contact is a crash into that car
        if let Some(hit) = self.pending_hit.as_mut() {
            match self.car_contact {
                Some((other, tick)) if runtime.tick().saturating_sub(tick) <= 20 => {
                    hit.vs_wall = false;
                    self.crash_other = Some(other);
                }
                _ => self.crash_other = None,
            }
        }
        let other_car = self
            .crash_other
            .filter(|_| self.crash_timer > 0.0)
            .and_then(|o| runtime.get(o))
            .map(|o| bp_camera::Frame {
                r: glam::Mat3::from_quat(o.rotation),
                t: o.position,
            });
        if self.crash_timer <= 0.0 && !dir.is_active() {
            self.killer = None;
        }
        let killer = self
            .killer
            .and_then(|k| runtime.get(k))
            .map(|o| bp_camera::Frame {
                r: glam::Mat3::from_quat(o.rotation),
                t: o.position,
            });
        let input = bp_camera::crash::CrashInput {
            dt_game: dt,
            dt_sim: steps as f32 / SIM_HZ as f32,
            crashing: self.crash_timer > 0.0,
            hit: self.pending_hit.take(),
            car,
            car_velocity: self.sim.lin_vel(),
            car_up_ground_normal: down,
            ground_test,
            event_owns_timing,
            other_car,
            killer,
            max_speed_mph: self.max_speed_mph,
            half_extents: self.half_extents,
            gameplay,
            ray: &ray,
            random: 0.0,
        };
        self.crash_out = dir.update(&input);
        // the impact slow motion (ArbStateCrashing::ApplySlomoAndShake) also applies with no crash picture up
        self.sim_scale = dir
            .impact_slomo_scale()
            .or(self.crash_out.map(|o| o.sim_time_scale))
            .unwrap_or(1.0);
        if std::env::var_os("BP_CAM_TRACE").is_some() {
            let (p, q, fov, sc) = match self.crash_out {
                Some(o) => (
                    o.pose.frame.t,
                    glam::Quat::from_mat3(&o.pose.frame.r),
                    o.pose.fov_deg,
                    o.sim_time_scale,
                ),
                None => (
                    gameplay.frame.t,
                    glam::Quat::from_mat3(&gameplay.frame.r),
                    gameplay.fov_deg,
                    1.0,
                ),
            };
            tracing::info!("camtrace replay {} active {} shot {:?} pos {:.2?} quat {:.3?} fov {:.1} scale {:.3} crashing {}", dir.is_replaying(), dir.is_active(), dir.current_shot().map(|s| s.1), p, q, fov, sc, input.crashing);
        }
    }

    fn camera_car_frame(&self) -> bp_camera::Frame {
        let rot = glam::Mat3::from_quat(self.sim.rot());
        bp_camera::Frame {
            r: rot,
            t: self.sim.pos() - rot.y_axis * self.com_h,
        }
    }

    fn gameplay_pose(&self) -> bp_camera::CameraPose {
        self.cam_pose.unwrap_or(bp_camera::CameraPose {
            frame: self.camera_car_frame(),
            fov_deg: 90.0,
        })
    }

    /// The player took `victim` down: start the takedown cam unless the player's own crash replay has the picture.
    /// `revenge` is the dispatched type's revenge flag (`StartTakedownCamera` posts `leType == E_TAKEDOWN_REVENGE`);
    /// an untyped takedown falls back to the host's record of who took the player down. `shutdown` (the free-burn
    /// rival shutdown) plays the ICE shot player, as ArbStateTakedown::Prepare does (BrnArbStateTakedown.cpp:1422).
    fn begin_takedown_cam(
        &mut self,
        victim: bp_runtime::EntityId,
        victim_pos: Vec3,
        revenge: Option<bool>,
        shutdown: bool,
    ) {
        let mode = self.events.as_ref().and_then(|e| e.mode_kind());
        if self.crash_dir.as_ref().is_some_and(|d| d.is_active()) || self.crash_timer > 0.0 {
            return;
        }
        let to_attacker = self.sim.pos() - victim_pos;
        let revenge = revenge.unwrap_or_else(|| self.revenge_from.contains(&victim));
        self.revenge_from.retain(|k| *k != victim);
        use bp_camera::takedown::selection as sel;
        use bp_events::ModeKind;
        // No running mode (free burn) is TimeInTakedownCamera's 1.9 s arm; every other mode but road rage is 1.425 s.
        let mode_type = mode.as_ref().map(|m| match m {
            ModeKind::RoadRage => sel::MODE_ROAD_RAGE,
            ModeKind::Showtime => sel::MODE_OFFLINE_SHOWTIME,
            ModeKind::MarkedMan => sel::MODE_MARKED_MAN,
            ModeKind::Pursuit => sel::MODE_PURSUIT,
            _ => sel::MODE_OFFLINE_RACE,
        });
        let plan = sel::plan(&sel::Facts {
            is_shutdown: shutdown,
            always_shutdown_cam: false,
            is_revenge: revenge,
            mode: mode_type,
            event_type: mode_type.unwrap_or(sel::MODE_NONE),
            enforce_soft_takedowns: false,
            online: false,
            aggressor_is_player: true,
        });
        let started = self.takedown_dir.as_mut().is_some_and(|d| {
            if d.is_active() {
                return false;
            }
            d.road_rage = plan.road_rage;
            d.camera_time = plan.camera_time;
            let style = match plan.player {
                sel::Player::SimpleIce => bp_camera::takedown::Style::SimpleIce,
                sel::Player::Shutdown => bp_camera::takedown::Style::Shutdown,
                sel::Player::B3Classic => bp_camera::takedown::Style::Classic,
            };
            d.begin_style(style, to_attacker)
        });
        if started {
            tracing::info!("takedown cam: started on {victim:?} (revenge {revenge}, shutdown {shutdown}, mode {mode:?}, {:.3} s)", plan.camera_time);
            self.takedown_victim = Some(victim);
        }
    }

    /// The hit-traffic moment: a high rig films the car while it is touching traffic.
    fn update_hit_traffic_cam(&mut self, dt: f32, runtime: &bp_runtime::World) {
        let hitting = self.car_contact.is_some_and(|(other, tick)| {
            other.owner() == 2 && runtime.tick().saturating_sub(tick) <= 3
        });
        let crashing = self.crash_timer > 0.0
            || self.crash_dir.as_ref().is_some_and(|d| d.is_active())
            || self.takedown_dir.as_ref().is_some_and(|d| d.is_active());
        let car = self.camera_car_frame();
        let gameplay = self.gameplay_pose();
        let (velocity, ground) = (self.sim.lin_vel(), &self.ground);
        let ray = |from: Vec3, to: Vec3| -> Option<(Vec3, Vec3)> {
            let d = to - from;
            let len = d.length();
            if len < 1e-4 {
                return None;
            }
            ground
                .raycast(from.to_array(), (d / len).to_array(), len)
                .map(|h| (Vec3::from(h.point), Vec3::from(h.normal)))
        };
        let was_active = self.hit_traffic.is_active();
        self.hit_traffic_pose = self
            .hit_traffic
            .update(&bp_camera::hit_traffic::HitTrafficInput {
                dt,
                car,
                velocity,
                hitting,
                crashing,
                gameplay,
                ray: &ray,
            });
        if !was_active && self.hit_traffic.is_active() {
            tracing::info!("hit-traffic cam: started");
        }
    }

    /// Advance the takedown cam by one frame; its time scale slows the simulation like the crash replay's.
    fn update_takedown_cam(&mut self, dt: f32, runtime: &bp_runtime::World) {
        let gameplay = self.gameplay_pose();
        let attacker = self.camera_car_frame();
        let player_crashing =
            self.crash_timer > 0.0 || self.crash_dir.as_ref().is_some_and(|d| d.is_active());
        let state = self.takedown_victim.and_then(|v| runtime.get(v));
        let victim_velocity = state.map_or(Vec3::ZERO, |v| v.velocity);
        let victim = state.map(|v| bp_camera::Frame {
            r: glam::Mat3::from_quat(v.rotation),
            t: v.position,
        });
        let ground = &self.ground;
        let ray = |from: Vec3, to: Vec3| -> Option<(Vec3, Vec3)> {
            let d = to - from;
            let len = d.length();
            if len < 1e-4 {
                return None;
            }
            ground
                .raycast(from.to_array(), (d / len).to_array(), len)
                .map(|h| (Vec3::from(h.point), Vec3::from(h.normal)))
        };
        let Some(dir) = self.takedown_dir.as_mut() else {
            return;
        };
        if player_crashing {
            dir.end();
        }
        let victim = victim.unwrap_or(attacker);
        self.takedown_out = dir.update(&bp_camera::takedown::TakedownInput {
            dt,
            attacker,
            victim,
            victim_velocity,
            gameplay,
            ray: &ray,
        });
        if let Some(out) = self.takedown_out {
            self.sim_scale = self.sim_scale.min(out.sim_time_scale);
            if out.hook.is_some() {
                self.pending_hook = out.hook;
            }
        }
    }

    /// The race-start cam: begins when the event asks for the intro, plays through the countdown.
    fn update_intro_cam(
        &mut self,
        dt: f32,
        begin: Option<(i32, Option<bp_camera::Frame>)>,
        countdown: bool,
        event_active: bool,
    ) {
        let gameplay = self.gameplay_pose();
        let car = self.camera_car_frame();
        let player_crashing =
            self.crash_timer > 0.0 || self.crash_dir.as_ref().is_some_and(|d| d.is_active());
        let Some(dir) = self.intro_dir.as_mut() else {
            return;
        };
        let mut rival = car;
        if let Some((mode, rival_frame)) = begin {
            rival = rival_frame.unwrap_or(car);
            let in_front = rival_frame.is_some_and(|r| bp_camera::intro::rival_in_front(&car, r.t));
            let ok = dir.begin(mode, in_front);
            tracing::info!(
                "intro cam: event mode {mode}, rival in front {in_front}, shot found {ok}"
            );
        }
        if player_crashing {
            dir.end();
        }
        self.intro_out = dir.update(&bp_camera::intro::IntroInput {
            dt,
            car,
            rival,
            countdown,
            event_active,
            gameplay,
        });
        if let Some(h) = self.intro_out.and_then(|o| o.hook) {
            self.pending_hook = Some(h);
        }
    }

    /// Debug aid: start a crash now and run the replay for `seconds` of real time.
    fn debug_crash(
        &mut self,
        speed_mph: f32,
        seconds: f32,
        roll_deg: f32,
        world: &mut bp_runtime::World,
    ) -> Result<()> {
        if roll_deg != 0.0 {
            let rolled = self.sim.rot() * glam::Quat::from_rotation_z(roll_deg.to_radians());
            self.sim.set_pose(self.sim.pos() + Vec3::Y * 0.5, rolled);
            // the car was sliding at the crash speed when it tipped over
            let heading = glam::Mat3::from_quat(self.sim.rot()).z_axis;
            if let Some(car) = self.sim.faithful_mut() {
                car.body.lin =
                    Vec3::new(heading.x, 0.0, heading.z).normalize_or_zero() * speed_mph * 0.447_04;
            }
            // the car was sliding at the crash speed when it tipped over
            let heading = glam::Mat3::from_quat(self.sim.rot()).z_axis;
            if let Some(car) = self.sim.faithful_mut() {
                car.body.lin =
                    Vec3::new(heading.x, 0.0, heading.z).normalize_or_zero() * speed_mph * 0.447_04;
            }
        }
        let rot = glam::Mat3::from_quat(self.sim.rot());
        self.pending_hit = Some(bp_camera::crash::HitInfo {
            normal_out: rot.z_axis,
            speed_mph,
            vs_wall: true,
        });
        self.crash_timer = 6.0;
        let frames = (seconds * 60.0) as u32;
        for _ in 0..frames {
            let n = self
                .clock
                .advance(Duration::from_secs_f32(self.sim_scale / 60.0));
            self.step(n, world, None)?;
            // the faithful car's step resets the timer from its own crash state; the debug crash stays alive
            self.crash_timer = 6.0;
            self.update_crash_cam(1.0 / 60.0, n, world);
        }
        Ok(())
    }

    fn car_frame(&self) -> bp_deform::parts::CarFrame {
        bp_deform::parts::CarFrame {
            rot: glam::Mat3::from_quat(self.sim.rot()),
            pos: self.sim.pos(),
            lin: self.sim.lin_vel(),
            ang: self.sim.ang_vel(),
        }
    }

    /// The boost bar for one physics tick: what the car is doing earns it, the button spends it, and the car boosts only
    /// while the bar says so.
    fn update_boost_meter(&mut self, dt: f32, world: &bp_runtime::World) {
        let Some(m) = self.meter.as_mut() else { return };
        let speed = self
            .sim
            .faithful()
            .map_or(self.sim.lin_vel().length(), |c| c.speed_mph * 0.44704);
        let in_air = self.sim.time_in_air() > 0.0 && speed.abs() > 2.0 * 0.44704;
        let stable_wheels = self
            .sim
            .faithful()
            .is_some_and(|c| c.susp.wheels.iter().all(|w| !w.detached && w.has_traction));
        self.boost_rotations.update(
            dt,
            glam::Mat3::from_quat(self.sim.rot()),
            self.sim.ang_vel(),
            self.sim.time_in_air(),
            stable_wheels,
        );
        self.air_spin = self.boost_rotations.angle_radians();
        let crashing = self.sim.faithful().is_some_and(|c| c.crash.crashing);
        // Burnout 2's drift drop-off: where the current boost run started (`UpdateChainExploits`)
        m.update_chain_exploits(self.sim.pos().to_array());
        let boosting = m.update(&vehicle_sim::boost_meter::BoostInputs {
            dt,
            button: self.boost_button && !crashing && speed >= 25.0 * 0.44704,
            speed,
            in_air,
            drifting: self.sim.drift_info().is_some(),
            spin_angle: self.air_spin,
            crashing,
            oncoming: world.oncoming(),
            tailgating: world.tailgating(),
        });
        while let Some(chain) = m.take_chain_notify() {
            tracing::info!("boost chain: burnout x{chain}");
        }
        self.sim.set_boost(boosting);
    }

    /// What the speedbreaker needs to know about the car: its speedometer and whether it can be driven.
    fn speedbreaker_status(&self) -> vehicle_sim::speedbreaker::CarStatus {
        let speed_mph = self
            .sim
            .faithful()
            .map_or(self.sim.lin_vel().length() / 0.44704, |c| c.speed_mph.abs());
        let crashing = self
            .sim
            .faithful()
            .is_some_and(|c| c.crash.crashing || c.freeze.frozen || c.on_start_line);
        let busted = self
            .police
            .as_ref()
            .is_some_and(|p| p.state() == bp_police::PursuitState::Busted);
        vehicle_sim::speedbreaker::CarStatus {
            speed_mph,
            busy: crashing || busted || self.crash_timer > 0.0,
        }
    }

    /// The speedbreaker for one physics tick: the car's handling blend, and a drift's charge (`DoDrifting`).
    fn update_speedbreaker_tick(&mut self, dt: f32) {
        let status = self.speedbreaker_status();
        // (with at least half a bar, so a drift's sliver of charge does not flick it on and off every frame)
        if self.speedbreaker_auto && !self.speedbreaker.active() && self.speedbreaker.charge >= 0.5
        {
            self.speedbreaker.toggle(status);
        }
        let handling = self.speedbreaker.handling();
        let (lin, rot) = (self.sim.lin_vel(), self.sim.rot());
        let drifting = self.sim.drift_info().is_some();
        if let Some(c) = self.sim.faithful_mut() {
            c.speedbreaker = handling;
        }
        // DESIGN: Burnout's drift latch stands in for MW's drift strength (full while drifting, else none)
        let local = rot.inverse() * lin;
        let slip = if local.z.abs() + local.x.abs() > 0.5 {
            local.x.atan2(local.z)
        } else {
            0.0
        };
        if self.sim.steps() % 30 == 0 && std::env::var_os("BP_SPEEDBREAKER_LOG").is_some() {
            let yaw = self.sim.ang_vel().dot(rot * Vec3::Y).to_degrees();
            let lat_g =
                (lin.dot(rot * Vec3::Z) * self.sim.ang_vel().dot(rot * Vec3::Y)).abs() / 9.81;
            tracing::info!("speedbreaker tick {}: {:.0} mph, on {}, charge {:.2}, steer {:.1} deg, yaw {:.0} deg/s, lateral {:.2} g, slip {:.0} deg, busy {}", self.sim.steps(), status.speed_mph, self.speedbreaker.active(), self.speedbreaker.charge, self.sim.steer_angle().to_degrees(), yaw, lat_g, slip.to_degrees(), status.busy);
        }
        self.speedbreaker.charge_drift(
            dt,
            status.speed_mph,
            slip,
            if drifting { 1.0 } else { 0.0 },
        );
    }

    /// The speedbreaker once a frame of `dt` real seconds, after the cameras have asked for their own slow motion
    /// (`sim_scale`): the charge drains or refills (`DoGameBreaker`) and the world clock follows it (`OnManageTime`).
    fn update_speedbreaker_frame(&mut self, dt: f32) {
        let status = self.speedbreaker_status();
        // the frame's game time ran at last frame's clock (or a camera's slower one)
        self.speedbreaker.update_charge(
            dt * self.speedbreaker.time_scale().min(self.sim_scale),
            dt,
            status,
        );
        self.speedbreaker.update_clock(dt, self.sim_scale);
        self.sim_scale = self.speedbreaker.time_scale();
        if let Some(on) = self.speedbreaker.take_toggled() {
            tracing::info!(
                "speedbreaker {} (charge {:.0}%)",
                if on { "on" } else { "off" },
                self.speedbreaker.charge * 100.0
            );
            self.speedbreaker_cues.push(on);
        }
        // the look follows the game state's breaker over world time (`IVisualTreatment::Update`)
        self.breaker_look
            .set_target(if self.speedbreaker.clock_in_breaker() {
                1.0
            } else {
                0.0
            });
        self.breaker_look.update(dt * self.sim_scale);
    }

    /// The exhaust smoke and boost flames for a frame of `dt` seconds of game time.
    fn update_car_fx(&mut self, dt: f32) {
        if let Some(dust) = &mut self.dust_fx {
            dust.update(dt);
        }
        if let Some(bounce) = &mut self.bounce_fx {
            bounce.update(dt);
        }
        let boosting = self
            .meter
            .as_ref()
            .map_or_else(|| self.sim.boost_pressed(), |m| m.boosting());
        let boost_amount = self.meter.as_ref().map_or(100.0, |m| m.amount());
        let lin = self.sim.lin_vel();
        let gas = self.sim.faithful().map_or(0.0, |c| c.controls.gas);
        let pop = self.pop_source.update(
            dt,
            lin.length() / bp_camera::MPH_TO_MPS,
            self.sim.gear(),
            gas,
        );
        if let (Some(i), true) = (pop, std::env::var_os("BP_FX_LOG").is_some()) {
            tracing::info!(
                "exhaust pop {:.2} at step {} (gear {}, {:.0} mph)",
                i,
                self.sim.steps(),
                self.sim.gear(),
                lin.length() / bp_camera::MPH_TO_MPS
            );
        }
        let Some(fx) = self.car_fx.as_mut() else {
            return;
        };
        let wheel_speed = (0..4)
            .map(|i| (self.sim.wheel_omega(i) * self.placements[i].scale[1] * 0.5).abs())
            .fold(0.0, f32::max);
        let crashing = self.sim.faithful().is_some_and(|c| c.crash.crashing);
        fx.update(
            dt,
            &fx::CarState {
                pos: self.sim.pos(),
                rot: glam::Mat3::from_quat(self.sim.rot()),
                lin,
                ang: self.sim.ang_vel(),
                speed_mph: lin.length() / bp_camera::MPH_TO_MPS,
                wheel_speed,
                crashing,
                boosting,
                boost_amount,
                boost_type: self
                    .meter
                    .as_ref()
                    .map_or_else(vehicle_sim::boost_meter::BoostType::default, |m| {
                        m.boost_type()
                    }) as usize,
                pop,
            },
        );
    }

    /// The surface under each wheel sets its grip (`GetSurfaceGrip`, VehiclePhysics.cpp:215-231) and the car's surface
    /// drag (:250-263) for the next step. The drag takes the first grounded wheel's surface (HOST VALUE: the console
    /// reads one above-ground contact tag).
    fn update_surface_grip(&mut self) {
        use vehicle_sim::surface::{linear_drag, wheel_grip};
        let Some((table, blend)) = &self.surface_physics else {
            return;
        };
        let showtime =
            self.events.as_ref().and_then(|e| e.mode_kind()) == Some(bp_events::ModeKind::Showtime);
        let mut grip = [1.0; 4];
        let mut drag_surface = None;
        for (i, g) in grip.iter_mut().enumerate() {
            let Some((p, _, _, true)) = self.sim.wheel_contact(i) else {
                continue;
            };
            let Some(hit) = self
                .ground
                .raycast([p.x, p.y + 0.3, p.z], [0.0, -1.0, 0.0], 1.0)
            else {
                continue;
            };
            let id = surface_id(hit.props);
            *g = wheel_grip(table, id, i < 2, blend, showtime).unwrap_or(1.0);
            drag_surface.get_or_insert(id);
        }
        let drag = drag_surface
            .and_then(|id| linear_drag(table, id, blend))
            .unwrap_or(0.0);
        if let Some(car) = self.sim.faithful_mut() {
            car.surface_grip = grip;
            car.surface_linear_drag = drag;
            // IsPlayerVehicleActuallyInShowtime: showtime keeps UpdateFreezing from parking the car
            car.actually_in_showtime = showtime;
        }
    }

    /// Lay tyre marks for one physics tick (`HandleWheels`).
    fn update_skids(&mut self, dt: f32) {
        let wheels: [Option<skids::WheelContact>; 4] = std::array::from_fn(|i| {
            self.sim
                .wheel_contact(i)
                .map(|(position, normal, skid, attached)| skids::WheelContact {
                    position,
                    normal,
                    on_ground: true,
                    attached,
                    skid,
                })
        });
        let (ground, table) = (&self.ground, &self.mark_surfaces);
        self.skids.step(dt, &wheels, |p| {
            // the surface under the contact: the collision record just below it
            ground
                .raycast([p.x, p.y + 0.3, p.z], [0.0, -1.0, 0.0], 1.0)
                .and_then(|h| table.get(surface_id(h.props)).copied())
                .unwrap_or(skids::MarkSurface::ROAD)
        });
        if std::env::var_os("BP_SKID_LOG").is_some() && self.sim.steps() % 30 == 0 {
            let f: Vec<String> = wheels
                .iter()
                .map(|w| w.map_or("-".into(), |w| format!("{:.2}", w.skid)))
                .collect();
            tracing::info!(
                "skid: step {} wheels {:?} speed {:.1} dirty {}",
                self.sim.steps(),
                f,
                self.sim.lin_vel().length(),
                self.skids.dirty
            );
        }
    }

    /// Repair only displacement introduced by dynamic contacts, after the normal world step.
    /// This closes the thin-wall gap without stepping suspension or controls twice.
    fn reconcile_dynamic_world(&mut self, origin: Vec3, world: &mut bp_runtime::World) {
        let Some(car) = self.sim.faithful_mut() else {
            return;
        };
        let delta = car.body.pos - origin;
        let distance = delta.length();
        if !distance.is_finite() || distance < 1e-5 {
            return;
        }
        let direction = delta / distance;
        let mut first: Option<(f32, Vec3, Vec3)> = None;
        for x in [-1.0, 1.0] {
            for y in [-1.0, 1.0] {
                for z in [-1.0, 1.0] {
                    let offset = car.body.rot * (self.half_extents * Vec3::new(x, y, z));
                    let Some(hit) = self.ground.raycast(
                        (origin + offset).to_array(),
                        direction.to_array(),
                        distance,
                    ) else {
                        continue;
                    };
                    let normal = Vec3::from(hit.normal).normalize_or_zero();
                    if normal.dot(direction) >= -1e-4 {
                        continue;
                    }
                    if first.is_none_or(|(t, _, _)| hit.t < t) {
                        first = Some((hit.t, Vec3::from(hit.point), normal));
                    }
                }
            }
        }
        let Some((travel, point, normal)) = first else {
            return;
        };
        car.body.pos = origin + direction * travel.max(0.0) + normal * 0.002;
        let before = car.body.lin;
        let relative = car
            .body
            .point_velocity(point, vehicle_sim::body::Space::World);
        let closing = (-relative.dot(normal)).max(0.0);
        let arm = point - car.body.pos;
        let inverse = 1.0 / car.body.mass
            + normal.dot((car.body.world_inverse_inertia() * arm.cross(normal)).cross(arm));
        let impulse = closing / inverse.max(1e-8);
        car.body.add_local_impulse(
            normal * impulse,
            vehicle_sim::body::Space::World,
            point,
            vehicle_sim::body::Space::World,
        );
        car.body.calculate_new_velocity(0.0);
        let mass = car.body.mass;
        let mut hit = vehicle_sim::collision_result::CollisionResult::new(
            bp_runtime::PLAYER.word(),
            None,
            world.tick(),
            point,
            normal,
            [before, Vec3::ZERO],
            impulse,
            vehicle_sim::collision_result::CollisionCategory::World,
        );
        hit.relative_velocity = relative;
        hit.impact_speed = closing;
        hit.impact_direction = relative.normalize_or_zero();
        let out = self.apply_vehicle_collision(&hit, 0);
        hit.damage[0] = out.damage;
        world.record_collision_with_masses(hit, [mass, 0.0]);
        if self
            .sim
            .faithful()
            .is_some_and(|c| c.crash.crashed_this_frame)
        {
            world.record_crash(
                bp_runtime::PLAYER,
                vehicle_sim::takedown::CrashCause::World,
                -normal,
            );
        }
        if out.became_wrecked {
            world.mark_wrecked(bp_runtime::PLAYER);
        }
    }

    fn for_each_debris_mut(&mut self, mut visit: impl FnMut(u16, &mut bp_deform::parts::FreeBody)) {
        if let Some(def) = &mut self.deform {
            def.for_each_free_body_mut(|source, body| {
                let part = match source {
                    bp_deform::parts::DetachedSource::Panel(i) => i as u16,
                    bp_deform::parts::DetachedSource::Wheel(i) => (512 + i) as u16,
                };
                visit(part, body);
            });
        }
        for (i, debris) in self.debris.iter_mut().enumerate() {
            visit((768 + i) as u16, &mut debris.body);
        }
    }

    fn resolve_debris(&mut self, world: &mut bp_runtime::World) {
        let Some(car) = self.sim.faithful_mut() else {
            return;
        };
        let mut hits = [None; 128];
        let mut count = 0;
        let previous = self.prev_pos;
        let half = self.half_extents;
        let tick = world.tick();
        let mut visit = |part: u16, free: &mut bp_deform::parts::FreeBody| {
            if free.age < 0.4 {
                return;
            } // owner-clearance grace, as in existing part physics
            let id = bp_runtime::EntityId::new(bp_runtime::EntityType::RaceCarPart as u8, 0, part)
                .word();
            if let Some(hit) = debris_contact::collide(
                free,
                &mut car.body,
                half,
                previous,
                bp_runtime::PLAYER.word(),
                id,
                tick,
            ) {
                if count < hits.len() {
                    hits[count] = Some(hit);
                    count += 1;
                }
            }
        };
        if let Some(def) = &mut self.deform {
            def.for_each_free_body_mut(|source, free| {
                let part = match source {
                    bp_deform::parts::DetachedSource::Panel(i) => i as u16,
                    bp_deform::parts::DetachedSource::Wheel(i) => (512 + i) as u16,
                };
                visit(part, free);
            });
        }
        for (i, debris) in self.debris.iter_mut().enumerate() {
            visit((768 + i) as u16, &mut debris.body);
        }
        for mut hit in hits.into_iter().take(count).flatten() {
            let out = self.apply_vehicle_collision(&hit, 0);
            hit.damage[0] = out.damage;
            world.record_collision(hit);
            if self
                .sim
                .faithful()
                .is_some_and(|c| c.crash.crashed_this_frame)
            {
                world.record_crash(
                    bp_runtime::PLAYER,
                    vehicle_sim::takedown::CrashCause::Vehicle(hit.b.unwrap()),
                    -hit.normal,
                );
            }
            if out.became_wrecked {
                world.mark_wrecked(bp_runtime::PLAYER);
            }
        }
    }

    /// Post-solver integration: deform through the existing world-contact sensor hooks.
    fn apply_vehicle_collision(
        &mut self,
        result: &vehicle_sim::collision_result::CollisionResult,
        side: usize,
    ) -> vehicle_sim::vehicle_damage::DamageOutcome {
        use vehicle_sim::vehicle_damage::{self, DamageConfig};
        let Some(car) = self.sim.faithful_mut() else {
            return Default::default();
        };
        let other = if side == 0 { result.b } else { Some(result.a) };
        // traffic and rival race cars: the race-car classifier (viewer::traffic) owns the crash decision, not the delta-v rule
        let source_traffic = other.is_some_and(|id| {
            let owner = bp_runtime::EntityId::from_word(id).owner();
            owner == bp_runtime::EntityType::TrafficVehicle as u8
                || owner == bp_runtime::EntityType::RaceCar as u8
        });
        let config = if source_traffic {
            DamageConfig {
                crash_delta_v: f32::INFINITY,
                ..Default::default()
            }
        } else {
            DamageConfig::default()
        };
        let out = vehicle_damage::apply_to_car(&mut self.vehicle_damage, car, result, side, config);
        if out.damage > 0.0 {
            if let Some(def) = &mut self.deform {
                let origin = Vec3::from(def.spec.mesh_offset) - self.model_offset;
                let mut crumple = SensorCrumple { def, origin };
                vehicle_damage::deform_impact(
                    &car.body,
                    &mut crumple,
                    result,
                    side,
                    1.0 / SIM_HZ as f32,
                    car.crash.crashing,
                );
            }
            self.deform_dirty = true;
            self.deform_uploaded = None;
        }
        out
    }

    fn step(
        &mut self,
        n: u32,
        world: &mut bp_runtime::World,
        mut traffic: Option<&mut traffic::Preview>,
    ) -> Result<()> {
        for _ in 0..n {
            let t_all = Instant::now();
            // the parts of the step outside car physics, traffic and police, for the profiler (`REST_NAMES`)
            let mut rest = [0.0f64; REST_NAMES.len()];
            let mut lap = t_all;
            macro_rules! lap {
                ($i:expr) => {{
                    let now = Instant::now();
                    rest[$i] += (now - lap).as_secs_f64() * 1e3;
                    lap = now;
                }};
            }
            world.next_tick();
            self.pre_velocity = self.sim.lin_vel();
            self.prev_pos = self.sim.pos();
            self.prev_rot = self.sim.rot();
            self.prev_wheels = self.wheel_state();
            self.update_boost_meter(1.0 / SIM_HZ as f32, world);
            self.update_speedbreaker_tick(1.0 / SIM_HZ as f32);
            self.prev_skin = self.deform.as_ref().map(|d| {
                (
                    d.skin_offsets().into_iter().map(Vec3::from).collect(),
                    d.skin_scratch(),
                )
            });
            lap!(0);
            self.deform_contacts(1.0 / SIM_HZ as f32, world);
            lap!(1);
            self.update_surface_grip();
            // a busted driver is held (`--police`)
            if self
                .police
                .as_ref()
                .is_some_and(|p| p.state() == bp_police::PursuitState::Busted)
            {
                if let Some(c) = self.sim.faithful_mut() {
                    c.controls = vehicle_sim::car::Controls {
                        brake: 1.0,
                        handbrake: true,
                        ..Default::default()
                    };
                }
            }
            lap!(2);
            let t_tick = Instant::now();
            self.step_once();
            let t_car = t_tick.elapsed().as_secs_f64() * 1e3;
            let (mut t_traffic, mut t_police) = (0.0, 0.0);
            let dynamic_origin = self.sim.pos();
            if let Some(traffic) = traffic.as_deref_mut() {
                traffic.set_player_reset_hints(self.under_section, false);
                let t = Instant::now();
                traffic.step_fixed(self, world)?;
                t_traffic = t.elapsed().as_secs_f64() * 1e3;
                let t = Instant::now();
                if let Some(mut host) = self.police.take() {
                    let camera = self.cam_pose.map(|p| (p.frame.t, p.frame.z()));
                    host.tick(
                        1.0 / SIM_HZ as f32,
                        &mut self.sim,
                        &self.ground,
                        camera,
                        world,
                        traffic,
                    );
                    if let Some((unit, p, f)) = host.pursuit_started.take() {
                        if self.pursuit_cam.is_none() && self.crash_timer <= 0.0 {
                            self.pursuit_cam =
                                Some(pursuit_cam::PursuitCam::new(unit, p, f, self.sim.pos()));
                            tracing::info!(
                                "pursuit cam: unit {unit} at {:.0} m",
                                p.distance(self.sim.pos())
                            );
                            self.pursuit_cam_started = true;
                        }
                    }
                    self.police = Some(host);
                }
                t_police = t.elapsed().as_secs_f64() * 1e3;
            }
            // car physics, traffic and police have their own timers
            lap = Instant::now();
            self.update_skids(1.0 / SIM_HZ as f32);
            self.update_car_fx(1.0 / SIM_HZ as f32);
            if let Some(fx) = &mut self.glass_fx {
                fx.update(
                    1.0 / SIM_HZ as f32,
                    Mat4::from_rotation_translation(self.sim.rot(), self.sim.pos()),
                );
            }
            if let Some(lights) = &mut self.lights {
                lights
                    .state
                    .update(1.0 / SIM_HZ as f32, self.sim.brake_input(), self.sim.gear());
            }
            {
                let rubbing = [0, 1, 2, 3]
                    .map(|i| self.sim.wheel_omega(i) * self.placements[i].scale[1] * 0.5);
                let brake = if self.sim.forward_speed() > 0.5 {
                    self.sim.brake_input()
                } else {
                    0.0
                };
                let handbrake = self.sim.faithful().is_some_and(|c| c.controls.handbrake);
                let speed = self.sim.lin_vel().length();
                self.brake_glow.update(
                    1.0 / SIM_HZ as f32,
                    brake,
                    handbrake,
                    self.sim.drift_info().is_some(),
                    rubbing,
                    speed,
                    [true, true, false, false],
                );
            }
            lap!(3);
            // Existing FreeBody world response stays in place; paired vehicle response follows it.
            let ground = &self.ground;
            let contacts = |p: Vec3, radius: f32| {
                ground
                    .sphere_contacts(p.to_array(), radius, 8)
                    .into_iter()
                    .map(|c| (Vec3::from(c.point), Vec3::from(c.normal), c.depth))
                    .collect()
            };
            if let Some(debris) = &mut self.glass_debris {
                debris.update(1.0 / SIM_HZ as f32, &|p, dir, len| {
                    ground
                        .raycast(p.to_array(), dir.to_array(), len)
                        .map(|h| (Vec3::from(h.point), Vec3::from(h.normal)))
                });
            }
            lap!(4);
            for debris in &mut self.debris {
                debris.body.step(1.0 / SIM_HZ as f32, &contacts, None);
            }
            lap!(5);
            self.resolve_debris(world);
            if let Some(traffic) = traffic.as_deref_mut() {
                traffic.collide_debris(self, world);
            }
            lap!(6);
            self.reconcile_dynamic_world(dynamic_origin, world);
            lap!(7);
            self.step_world_interactions(world);
            lap!(8);
            self.after_step(world);
            lap!(9);
            if let Some((spawn, forward)) = self.authored_spawn {
                let position = self.sim.pos();
                if position.y < -100.
                    || position.x < -100.
                    || position.x > 14100.
                    || position.z < -100.
                    || position.z > 12100.
                {
                    self.authored_recoveries += 1;
                    self.crash_step = self.sim.steps();
                    let remembered = !self.drive_trail.is_empty();
                    self.reset_after_crash(world);
                    if !remembered || self.sim.pos().y < -80. {
                        if let Some(car) = self.sim.faithful_mut() {
                            car.place_on_road(spawn, Vec3::Y, forward, 0.);
                        }
                    }
                    tracing::info!(
                        "Aster boundary recovery #{} from {:?}",
                        self.authored_recoveries,
                        position
                    );
                }
            }
            world.observe(
                bp_runtime::PLAYER,
                bp_runtime::EntityState {
                    position: self.sim.pos(),
                    rotation: self.sim.rot(),
                    velocity: self.sim.lin_vel(),
                    crashing: self.sim.faithful().is_some_and(|car| car.crash.crashing),
                },
            );
            // Consume current-tick collisions before exit-based near-miss detection and rewards.
            if let Some(car) = self.sim.faithful() {
                let input = vehicle_sim::stunts::StuntInputs {
                    dt: 1.0 / SIM_HZ as f32,
                    rotation: self.sim.rot(),
                    angular_velocity: self.sim.ang_vel(),
                    wheels_on_ground: car
                        .susp
                        .wheels
                        .iter()
                        .filter(|w| w.contact.on_ground)
                        .count() as u8,
                    has_air: car.land.has_air,
                    crashing: car.crash.crashing,
                    reset: false,
                    handbrake: if car.controls.handbrake { 1.0 } else { 0.0 },
                    all_wheels_have_traction: car.all_wheels_have_traction,
                };
                // CheckForDrift (BrnStuntOffencesManager.cpp:561-604) reads the drift clock
                let drift_time = car.drift.as_ref().map(|(_, s)| s.time_drifting);
                // CheckForConvoy (BrnStuntOffencesManager.cpp:103) reads the live race-car set.
                let convoy = convoy_cars(self.sim.pos(), self.sim.lin_vel(), world);
                if let Some(stunt) = self
                    .stunts
                    .update_with_convoy(&input, drift_time, &convoy, 0)
                {
                    world.record_stunt(stunt);
                }
            }
            lap!(10);
            world.update_gameplay(1.0 / SIM_HZ as f32);
            let material = self
                .ground
                .raycast(self.sim.pos().to_array(), [0.0, -1.0, 0.0], 10.0)
                .map(|hit| (hit.props >> 16) as u16);
            world.update_oncoming(1.0 / SIM_HZ as f32, material);
            let crashing = self.sim.faithful().is_some_and(|car| car.crash.crashing);
            world.set_driving_boost_state(
                !crashing
                    && self.sim.time_in_air() > 0.0
                    && self.sim.lin_vel().length() > 2.0 * 0.44704,
                !crashing && self.sim.drift_info().is_some(),
                !crashing && self.air_spin > 45.0,
                world.oncoming(),
                world.tailgating(),
            );
            if let Some(meter) = &mut self.meter {
                world.apply_boost_actions(meter);
            }
            lap!(11);
            self.record_trace();
            // the chase camera runs on the same fixed step as the car, as in the original
            self.update_camera(1.0 / SIM_HZ as f32, self.look_stick, self.look_back);
            lap!(12);
            // the event framework sees the finished tick (its events are still queued) and applies its requests
            if let Some(mut host) = self.events.take() {
                host.tick(self, world, traffic.as_deref_mut());
                self.events = Some(host);
            }
            lap!(13);
            for (m, t) in self.rest_ms.iter_mut().zip(rest) {
                *m += t;
            }
            let all = t_all.elapsed().as_secs_f64() * 1e3;
            for (m, t) in self.step_ms.iter_mut().zip([t_car, t_traffic, t_police, all - t_car - t_traffic - t_police]) {
                *m += t;
            }
        }
        Ok(())
    }

    /// The particle effects of the faithful car for one physics step: what a crashing wreck sheds, the tyre smoke and the
    /// jump landing.
    fn step_effects(&mut self) {
        let Some(car) = self.sim.faithful() else {
            return;
        };
        let dt = 1.0 / SIM_HZ as f32;
        let (pos, rot, lin, ang) = (car.body.pos, car.body.rot, car.body.lin, car.body.ang);
        let crashing = car.crash.crashing;
        let contacts = car.crash.last_contacts;
        if crashing {
            let prev = self.fx_prev.unwrap_or((pos, rot));
            let contact = contacts
                .hardest
                .map(|(p, n, _)| (p, n))
                .or(contacts.scrape.map(|s| (s.point, s.normal)));
            self.fx.push(Fx::CrashStep(sparks::CrashStepFx {
                step: bp_spark::CarStep {
                    dt,
                    prev_pos: prev.0,
                    prev_rot: prev.1,
                    pos,
                    half_extent: self.half_extents,
                    velocity: lin,
                    colour: [1.0; 4],
                },
                contact,
                owner: bp_spark::Owner::Player,
            }));
        }
        self.fx_prev = Some((pos, rot));
        let idle = bp_spark::JumpWheel {
            on_ground: false,
            position: pos,
            normal: Vec3::Y,
            velocity: lin,
            radius: 0.3,
            spark_scale: 0.0,
        };
        let mut wheels = [idle; 4];
        let mut lowest: Option<f32> = None;
        for i in 0..4 {
            let Some((position, normal, skid, attached)) = self.sim.wheel_contact(i) else {
                continue;
            };
            let velocity = lin + ang.cross(position - pos);
            let surface =
                sparks::surface_under(&self.ground, &self.spark_surfaces, position, normal);
            let radius = self.placements[i].scale[1] * 0.5;
            wheels[i] = bp_spark::JumpWheel {
                on_ground: true,
                position,
                normal,
                velocity,
                radius,
                spark_scale: surface.spark,
            };
            lowest = Some(lowest.map_or(position.y, |y| y.min(position.y)));
            if !crashing {
                self.fx.push(Fx::Wheel(bp_spark::WheelSmoke {
                    wheel: i,
                    dt,
                    position,
                    velocity,
                    forward: rot.z_axis,
                    skid,
                    lateral_speed: velocity.dot(rot.x_axis),
                    radius,
                    rad_per_s: self.sim.wheel_omega(i).abs(),
                    on_ground: true,
                    attached,
                    has_traction: true,
                    crashing,
                    surface: surface.smoke,
                }));
            }
        }
        self.fx.push(Fx::Jump(bp_spark::JumpInput {
            dt,
            crashing,
            jumping: !crashing && self.sim.time_in_air() > 0.0,
            velocity: lin,
            up: rot.y_axis,
            wheels,
            ground_y: lowest.unwrap_or(pos.y - 0.5),
        }));
    }

    /// Crash bookkeeping of the faithful car after a step: start the replay camera, keep the
    /// deformation in its crash strength, effects, and the reset once the crash is over.
    fn after_step(&mut self, world: &mut bp_runtime::World) {
        self.step_effects();
        let Some(car) = self.sim.faithful() else {
            return;
        };
        let crash = car.crash.clone();
        if let (Some(s), true) = (
            crash.last_contacts.scrape,
            std::env::var_os("BP_SPARK_LOG").is_some(),
        ) {
            tracing::info!(
                "scrape: step {} at {:.2?} normal {:.2?} speed {:.1} m/s, crashing {}",
                car.steps,
                s.point,
                s.normal,
                s.speed,
                crash.crashing
            );
        }
        if let Some(s) = crash.last_contacts.scrape {
            self.fx.push(Fx::Scrape(sparks::resolve_scrape(
                &self.ground,
                &self.spark_surfaces,
                s.point,
                s.normal,
                car.body.lin,
                crash.crashing,
                1.0 / SIM_HZ as f32,
            )));
        }
        if let Some((point, normal, closing)) = crash
            .last_contacts
            .hardest
            .filter(|(_, _, speed)| *speed > 0.0)
        {
            let mass = car.body.mass;
            let arm = point - car.body.pos;
            let inverse = 1.0 / mass
                + normal.dot((car.body.world_inverse_inertia() * arm.cross(normal)).cross(arm));
            let mut result = vehicle_sim::collision_result::CollisionResult::new(
                bp_runtime::PLAYER.word(),
                None,
                world.tick(),
                point,
                normal,
                [self.pre_velocity, Vec3::ZERO],
                closing / inverse.max(1e-8),
                vehicle_sim::collision_result::CollisionCategory::World,
            );
            result.impact_speed = closing;
            // World deformation/crash response was already applied by Car::step_with_contacts.
            // Publish evidence without applying its impulse or deformation a second time.
            world.record_collision_with_masses(result, [mass, f32::INFINITY]);
        }
        if crash.crashed_this_frame {
            world.record_crash(
                bp_runtime::PLAYER,
                vehicle_sim::takedown::CrashCause::World,
                -crash.normal,
            );
            world.emit(bp_runtime::Event::CarCrashed {
                entity: bp_runtime::PLAYER,
                normal: crash.normal,
                speed_mph: crash.speed_on_last_crash_mph,
            });
        }
        if self.deform.is_none() {
            return;
        }
        let step = car.steps;
        if !crash.crashing
            && car.susp.any_wheel_on_ground()
            && step % RESET_SAMPLE_EVERY == 0
            && car.body.y_axis().y > 0.8
        {
            let heading =
                Vec3::new(car.body.z_axis().x, 0.0, car.body.z_axis().z).normalize_or(Vec3::Z);
            let travel = Vec3::new(car.body.lin.x, 0.0, car.body.lin.z);
            let heading = if travel.length() > 2.0 {
                travel.normalize()
            } else {
                heading
            };
            self.drive_trail.push_back((step, car.body.pos, heading));
            // the section pair and last good point the crash exit's reset reads (`reset_after_crash`)
            // the section under the car comes from the ground's collision tag, as on the console; the 2D nearest
            // section is only the fallback for ground without one
            let under = self
                .ground
                .raycast((car.body.pos + Vec3::Y).to_array(), [0.0, -1.0, 0.0], 4.0)
                .and_then(|h| tag_ai_section(h.props));
            if under.is_some() {
                self.under_section = under;
            }
            match under {
                Some(section) => {
                    self.reset_track.observe_section(
                        &self.reset_sections,
                        section,
                        car.body.pos,
                        heading,
                    );
                }
                None => {
                    self.reset_track.observe(
                        &self.reset_sections,
                        &self.reset_lookup,
                        car.body.pos,
                        heading,
                    );
                }
            }
            if self.drive_trail.len() > RESET_SAMPLES {
                self.drive_trail.pop_front();
            }
        }
        if crash.crashed_this_frame {
            self.crash_step = step;
            tracing::info!(
                "crash: {:?} at {:.0} mph (crash #{})",
                crash.kind,
                crash.speed_on_last_crash_mph,
                crash.count
            );
            if self.pending_hit.is_none() {
                self.pending_hit = Some(bp_camera::crash::HitInfo {
                    normal_out: -crash.normal,
                    speed_mph: crash.speed_on_last_crash_mph,
                    vs_wall: true,
                });
            }
        }
        self.crash_timer = if crash.crashing {
            crash
                .clock
                .map_or(1.0, |k| k.seconds_before_cleanup.max(0.05))
        } else {
            0.0
        };
        if let Some((point, n, closing)) = crash.last_contacts.hardest {
            // Effective point mass includes rotational response, using the contact's pre-response velocity.
            let r = point - car.body.pos;
            let denom = 1. / car.body.mass
                + n.dot((car.body.world_inverse_inertia() * r.cross(n)).cross(r));
            let local = car.body.rot.transpose() * n;
            let orientation = if local.y.abs() > local.x.abs().max(local.z.abs()) {
                if local.y > 0. {
                    16
                } else {
                    8
                }
            } else if local.x.abs() > local.z.abs() {
                2
            } else if local.z < 0. {
                1
            } else {
                4
            };
            self.fx
                .push(Fx::Collision(audio::collision::CollisionInput {
                    orientation,
                    contact_id: 0,
                    impulse_ns: closing.max(0.) / denom.max(1e-8),
                    relative_speed: closing,
                    physics_dt: 1. / SIM_HZ as f32,
                    fatal: crash.crashing,
                    ..Default::default()
                }));
            self.deform_dirty = true;
            self.deform_uploaded = None;
        }
        if crash.finished {
            if self.drivable_after_crash() {
                self.drive_away(world);
            } else {
                self.reset_after_crash(world);
            }
        }
    }

    /// `ActiveRaceCar::IsDriveableAfterCrash` @0x822D48F8 in free burn: the player's car is not wrecked and is not
    /// upside down. Wrecked (`mbIsDriveable` false, BrnVehicleOutputInterface_UpdateRaceCarState.cpp:332) is crushed past
    /// the drive-time deform limits or a wheel twisted or torn off; the host adds its own damage model's wreck. (The
    /// front-ray test only applies inside a game mode.)
    fn drivable_after_crash(&self) -> bool {
        let Some(car) = self.sim.faithful() else {
            return false;
        };
        let upside_down = car.body.y_axis().y < 0.0;
        let wheel_lost = car.wheels.iter().any(|w| w.twisted)
            || car.susp.wheels.iter().any(|w| w.detached)
            || (0..4).any(|i| self.deform.as_ref().is_some_and(|d| d.wheel_detached(i)));
        let crushed = self
            .deform
            .as_ref()
            .is_some_and(|d| d.beyond_drive_time_limits(self.drive_time_limits));
        let wrecked = self.vehicle_damage.wrecked;
        tracing::info!("crash verdict: upside down {upside_down}, wheel twisted/lost {wheel_lost}, crushed past drive limits {crushed}, damage wreck {wrecked}");
        !(upside_down || wheel_lost || crushed || wrecked)
    }

    /// The crash exit for a drivable car (`ResetRaceCar` with no transform or deformation reset): the crash ends where
    /// the car lies, dents and all, and the player drives on.
    fn drive_away(&mut self, world: &mut bp_runtime::World) {
        if let Some(car) = self.sim.faithful_mut() {
            car.clear_crashing();
        }
        self.drive_trail.clear();
        self.crash_timer = 0.0;
        self.pending_hit = None;
        world.emit(bp_runtime::Event::CarReset {
            entity: bp_runtime::PLAYER,
        });
        tracing::info!("crash over: drive away at {:.1?}", self.sim.pos());
    }

    /// Put the wrecked car back on the road below it, repaired (LIKELY: the original's reset
    /// removes the damage), facing the way it was pointing.
    fn reset_after_crash(&mut self, world: &mut bp_runtime::World) {
        self.reset_teleported = true;
        if let Some(systems) = &mut self.world_interactions {
            systems.reset_transient();
        }
        self.fx.push(Fx::ResetAudio);
        self.vehicle_damage.reset();
        if let Some(fx) = &mut self.glass_fx {
            fx.reset();
        }
        if let Some(fx) = &mut self.dust_fx {
            fx.reset();
        }
        if let Some(fx) = &mut self.bounce_fx {
            fx.reset();
        }
        self.glass_strength = [0.0; 8];
        self.stunts = vehicle_sim::stunts::StuntDetector::default();
        self.boost_rotations = vehicle_sim::boost_rotations::BoostRotations::default();
        self.air_spin = 0.0;
        if let Some(lights) = &mut self.lights {
            lights.state = Default::default();
        }
        world.reset_vehicle(bp_runtime::PLAYER);
        world.emit(bp_runtime::Event::CarReset {
            entity: bp_runtime::PLAYER,
        });
        // The original's crash exit: a STANDARD reset (type 1) onto the AI section pair the car was last
        // validly on, at 50 mph (ProcessRaceCarCrashCompleteEvents @0x822F3FE0 -> RequestResetOnTrack(
        // KF_RESET_ON_TRACK_SPEED, E_RESET_TYPE_STANDARD, 0), BrnRaceCarEntityModule_CrashExit.cpp:571-576),
        // then the success arm's RequestPlaceOnTrack. The clock is the sim step count at SIM_HZ, as
        // crash_step is. UNCERTAIN: the original's lfTime base is not decoded.
        let time = self.crash_step as f32 / SIM_HZ as f32;
        self.reset_manager.age(time);
        let ai_pose = self.reset_track.standard_pose(
            &self.reset_sections,
            &self.reset_manager,
            bp_ai::reset::PLAYER_CRASH_RESET_SPEED,
        );
        // HOST fallback when no AI pair is known: back along the drive, the newest remembered spot at
        // least the look-back before the crash, at rest (CRASH_RESET_SPEED).
        let (pos, fwd, speed) = match ai_pose {
            Some(pose) => {
                self.reset_manager.push(pose.position, time);
                tracing::info!(
                    "crash reset: standard reset onto AI section {} at 50 mph",
                    pose.section
                );
                (
                    pose.position,
                    pose.direction,
                    bp_ai::reset::PLAYER_CRASH_RESET_SPEED,
                )
            }
            None => {
                tracing::info!("crash reset: no AI section pair known; host drive-trail fallback");
                let cutoff = self.crash_step.saturating_sub(CRASH_RESET_LOOKBACK_STEPS);
                let sample = self
                    .drive_trail
                    .iter()
                    .rev()
                    .find(|(s, _, _)| *s <= cutoff)
                    .or(self.drive_trail.front())
                    .copied();
                let (pos, fwd) = match sample {
                    Some((_, p, h)) => (p, h),
                    None => {
                        let rot = glam::Mat3::from_quat(self.sim.rot());
                        (
                            self.sim.pos(),
                            Vec3::new(rot.z_axis.x, 0.0, rot.z_axis.z).normalize_or(Vec3::Z),
                        )
                    }
                };
                (pos, fwd, CRASH_RESET_SPEED)
            }
        };
        self.drive_trail.clear();
        let road = road_below(&self.ground, pos + Vec3::Y * 3.0, 60.0);
        let (point, up) = road.unwrap_or((pos - Vec3::Y * self.com_h, Vec3::Y));
        if let Some(car) = self.sim.faithful_mut() {
            car.place_on_road(point, up, fwd, speed);
        }
        let glass_mask = self.glass_damage_mask();
        if let Some(d) = &mut self.deform {
            let skin = (
                d.skin_offsets()
                    .into_iter()
                    .map(Vec3::from)
                    .collect::<Vec<_>>(),
                d.skin_scratch(),
            );
            let shed = d.take_detached_bodies();
            d.reset();
            // ResetDeformation (BrnDeformableObject_Lifecycle.cpp:600-636), run by this reset: the car's
            // detached wheels are always removed (RemoveVehicleWheels, :636); the detached parts only when
            // lbResetParts (CRASH_EXIT_RESETS_ROAD_PARTS). Nothing ages out: no timer, distance or rest test
            // exists in the source, and a settled body only leaves the scene (BrnPhysicalWheel.cpp:221-228).
            let mut kept = std::collections::VecDeque::new();
            for old in self.debris.drain(..) {
                if old.wheel || CRASH_EXIT_RESETS_ROAD_PARTS {
                    self.retired_debris_meshes.extend(old.meshes);
                } else {
                    kept.push_back(old);
                }
            }
            self.debris = kept;
            for (source, body) in shed {
                let wheel = matches!(source, bp_deform::parts::DetachedSource::Wheel(_));
                if wheel || CRASH_EXIT_RESETS_ROAD_PARTS {
                    continue;
                }
                let (model, file, inverse, skin) = match source {
                    bp_deform::parts::DetachedSource::Panel(ip) => {
                        let Some(k) = self.ik_of_mesh.iter().position(|p| *p == Some(ip)) else {
                            continue;
                        };
                        let p = &self.body[k];
                        (
                            p.model,
                            p.file,
                            glam::Mat3::from_mat4(p.matrix).inverse(),
                            Some(self.frozen.get(&ip).unwrap_or(&skin).clone()),
                        )
                    }
                    bp_deform::parts::DetachedSource::Wheel(_) => (
                        self.wheel_model,
                        self.wheel_file,
                        glam::Mat3::IDENTITY,
                        None,
                    ),
                };
                // Full pool: the shed body is refused, not evicted (see road_debris_has_room).
                let held_wheels = self.debris.iter().filter(|d| d.wheel).count();
                if !road_debris_has_room(self.debris.len() - held_wheels, held_wheels, wheel) {
                    continue;
                }
                self.debris.push_back(RoadDebris {
                    body,
                    model,
                    file,
                    inverse,
                    skin,
                    glass_mask,
                    source: None,
                    meshes: Vec::new(),
                    wheel,
                });
            }
            tracing::info!(
                "road debris after reset: {} bodies retained",
                self.debris.len()
            );
        }
        self.frozen.clear();
        self.skids.reset_transform();
        self.prev_skin = None;
        self.deform_dirty = true;
        self.deform_uploaded = None;
        self.crash_timer = 0.0;
        self.pending_hit = None;
        self.prev_pos = self.sim.pos();
        self.prev_rot = self.sim.rot();
        self.prev_wheels = self.wheel_state();
        tracing::info!(
            "crash over: car reset on the road at {:.1?}",
            self.sim.pos()
        );
    }

    fn step_once(&mut self) {
        let DropCar {
            sim,
            ground,
            deform,
            model_offset,
            ..
        } = self;
        let g =
            |o: [f32; 3], d: [f32; 3], max: f32| ground.raycast(o, d, max).map(|h| (h.t, h.normal));
        for _ in 0..1 {
            let dt = 1.0 / SIM_HZ as f32;
            if let (Some(car), Some(def)) = (sim.faithful_mut(), deform.as_mut()) {
                let origin = Vec3::from(def.spec.mesh_offset) - *model_offset;
                let mut crumple = SensorCrumple { def, origin };
                let query = |c: Vec3, r: f32| -> Vec<vehicle_sim::contact::WorldTouch> {
                    ground
                        .sphere_contacts(c.to_array(), r, 64)
                        .into_iter()
                        .map(|t| vehicle_sim::contact::WorldTouch {
                            point: Vec3::from(t.point),
                            normal: Vec3::from(t.normal),
                            tri: Some(t.tri.map(Vec3::from)),
                        })
                        .collect()
                };
                car.step_with_contacts(dt, &g, Some((&mut crumple, &query)));
            } else {
                sim.step(dt, &g);
            }
            if let Some(c) = sim
                .faithful()
                .map(|c| &c.crash)
                .filter(|c| c.crashed_this_frame && std::env::var_os("BP_CRASH_LOG").is_some())
            {
                tracing::info!("step {}: wrecked by {:?}: normal {:.2?} at {:.2?}, car at {:.2?} moving {:.2?}", sim.steps(), c.kind, c.normal, c.point, sim.pos(), sim.lin_vel());
            }
        }
    }

    fn record_trace(&mut self) {
        if self.trace.len() < 200_000 {
            let (p, q, v, w) = (
                self.sim.pos(),
                self.sim.rot(),
                self.sim.lin_vel(),
                self.sim.ang_vel(),
            );
            let (hits, crashed) = self.sim.crash_counts();
            let (contacts, deliveries, hardest) = self.sim.faithful().map_or((0, 0, 0.0), |c| {
                let o = c.crash.last_contacts;
                (
                    o.contacts_applied,
                    o.world_collisions,
                    o.hardest.map_or(0.0, |h| h.2),
                )
            });
            self.trace.push(format!(
                    "{},{:.5},{:.5},{:.5},{:.6},{:.6},{:.6},{:.6},{:.5},{:.5},{:.5},{:.5},{:.5},{:.5},{:.4},{:.4},{:.4},{:.4},{:.4},{},{:.1},{:.4},{},{},{},{},{:.3}",
                    self.sim.steps(), p.x, p.y, p.z, q.x, q.y, q.z, q.w, v.x, v.y, v.z, w.x, w.y, w.z,
                    self.sim.wheel_compression(0), self.sim.wheel_compression(1), self.sim.wheel_compression(2), self.sim.wheel_compression(3),
                    self.sim.forward_speed(), self.sim.gear(), self.sim.rpm(), self.sim.steer_angle(),
                    hits, crashed as u8, contacts, deliveries, hardest
                ));
            // Extended fields are opt-in; keep ordinary gameplay trace cost unchanged.
            // Contacts are sampled at the start of the step; pose above is its final pose.
            if !self.wheel_trace_diagnostics {
                return;
            }
            if let Some(car) = self.sim.faithful() {
                let line = self.trace.last_mut().expect("trace row was just added");
                for wheel in &car.susp.wheels {
                    let c = &wheel.contact;
                    line.push_str(&format!(
                            ",{},{},{},{},{},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6}",
                            c.on_ground as u8, c.close_to_ground as u8, c.line_test_valid as u8,
                            wheel.has_traction as u8, wheel.detached as u8,
                            c.position.x, c.position.y, c.position.z, c.normal.x, c.normal.y, c.normal.z,
                            c.line_distance, wheel.pos.y, wheel.streamed.y, wheel.radius,
                            wheel.down_limit, wheel.up_limit
                        ));
                }
            } else {
                // Preserve one schema for legacy diagnostic traces; faithful fields unavailable.
                self.trace
                    .last_mut()
                    .expect("trace row was just added")
                    .push_str(
                        &",0,0,0,0,0,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN".repeat(4),
                    );
            }
        }
    }

    /// Model-to-world matrices of everything the car is made of right now.
    fn placed(&self) -> Vec<Placed> {
        let (rp, rr) = self.render_pose();
        let world =
            Mat4::from_rotation_translation(rr, rp) * Mat4::from_translation(-self.model_offset);
        // loose parts follow the car as drawn (between two steps), and are themselves blended between steps
        let alpha = self.alpha.clamp(0.0, 1.0);
        let frame = bp_deform::parts::CarFrame {
            rot: glam::Mat3::from_quat(rr),
            pos: rp,
            ..self.car_frame()
        };
        let mut out: Vec<Placed> = self
            .body
            .iter()
            .enumerate()
            .map(|(k, p)| {
                let loose = self
                    .deform
                    .as_ref()
                    .zip(self.ik_of_mesh.get(k).copied().flatten())
                    .and_then(|(d, ip)| d.part_world_matrix_at(ip, &frame, alpha));
                Placed {
                    model: p.model,
                    file: p.file,
                    matrix: loose.unwrap_or(world * p.matrix),
                }
            })
            .collect();
        // Replace damaged windows with their own authored fractured model. Smashed panes draw nothing.
        for (pane, parent, glass) in &self.fractured_glass {
            if self
                .deform
                .as_ref()
                .is_some_and(|d| d.glass_state(*pane) == bp_deform::parts::GlassState::Cracked)
            {
                let matrix = out.get(*parent).map_or(world * glass.matrix, |p| p.matrix);
                out.push(Placed {
                    model: glass.model,
                    file: glass.file,
                    matrix,
                });
            }
        }
        // retail picks one technique for the wheels' draw: blurred only while every wheel spins past the threshold
        let blurred = (0..4).all(|i| self.sim.wheel_omega(i).abs() > WHEEL_BLUR_RAD_S);
        let wheel_model = if blurred {
            self.wheel_model | WHEEL_BLURRED
        } else {
            self.wheel_model
        };
        for i in 0..4 {
            // Loose wheels choose their own blur state instead of the repaired car's wheel speed.
            let speed = self
                .deform
                .as_ref()
                .and_then(|d| d.free_wheel_speed(i))
                .unwrap_or(self.sim.wheel_omega(i).abs());
            let model = if self.deform.as_ref().is_some_and(|d| d.wheel_detached(i)) {
                self.wheel_model
                    | if speed > WHEEL_BLUR_RAD_S {
                        WHEEL_BLURRED
                    } else {
                        0
                    }
            } else {
                wheel_model
            };
            out.push(Placed {
                model,
                file: self.wheel_file,
                matrix: self.wheel_matrix_at(i, alpha),
            });
        }
        out
    }

    /// Each wheel's hub offset, steer angle and spin now.
    fn wheel_state(&self) -> [(Vec3, f32, f32); 4] {
        [0, 1, 2, 3].map(|i| {
            (
                self.sim.hub_now(i),
                self.sim.steer_angle(),
                self.sim.wheel_rotation(i),
            )
        })
    }

    /// Where wheel `i` is drawn: on its hub (spinning, steered, pushed around by a wreck) or,
    /// once torn off, wherever it has rolled to.
    fn wheel_matrix(&self, i: usize) -> Mat4 {
        self.wheel_matrix_at(i, 1.0)
    }

    /// As `wheel_matrix`, with a torn-off wheel drawn `alpha` of the way from where it was before the last step.
    fn wheel_matrix_at(&self, i: usize, alpha: f32) -> Mat4 {
        if let Some(m) = self
            .deform
            .as_ref()
            .and_then(|d| d.wheel_world_matrix_at(i, alpha))
        {
            return m;
        }
        let sim = &self.sim;
        let (rp, rr) = self.render_pose();
        let world =
            Mat4::from_rotation_translation(rr, rp) * Mat4::from_translation(-self.model_offset);
        let w = &self.placements[i];
        let vis = self
            .deform
            .as_ref()
            .map(|d| d.wheel_visual(i, self.crash_timer > 0.0))
            .unwrap_or_default();
        let (ph, ps, pr) = self.prev_wheels[i];
        let a = alpha.clamp(0.0, 1.0);
        let hub = ph.lerp(sim.hub_now(i), a) + self.model_offset + vis.shift;
        let flipped = w.position[0] < 0.0;
        let flip = if flipped {
            Mat4::from_rotation_y(std::f32::consts::PI)
        } else {
            Mat4::IDENTITY
        };
        let spin = interpolated_wheel_spin(pr, sim.wheel_rotation(i), sim.wheel_omega(i), a)
            * if flipped { -1.0 } else { 1.0 };
        let steer = if i < 2 && vis.twist == 0.0 && vis.buckle == 0.0 {
            ps + (sim.steer_angle() - ps) * a
        } else {
            0.0
        };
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

/// Close wheels use state 1, including the authored brakes; distant states remain available.
fn wheel_render_lod(requested: usize, count: Option<usize>) -> usize {
    let lod = requested.max(1);
    count.map_or(lod, |n| lod.min(n.saturating_sub(1)))
}

/// Unwrap using angular speed, including more than half a turn per fixed tick.
fn interpolated_wheel_spin(prev: f32, now: f32, omega: f32, alpha: f32) -> f32 {
    let raw = now - prev;
    let tau = std::f32::consts::TAU;
    let delta = raw + ((omega / SIM_HZ as f32 - raw) / tau).round() * tau;
    prev + delta * alpha.clamp(0.0, 1.0)
}

enum Content {
    Vehicle(Vec<Placed>),
    World(WorldIndex),
    Authored(aster_bay::AsterWorld),
}

// ---------------------------------------------------------------- GPU model cache

/// Rest vertices and skin bindings of a deformable vehicle mesh.
#[derive(Clone)]
struct SkinSource {
    vertices: Vec<Vertex>,
    skin: Vec<bp_model::SkinVertex>,
    is_glass: bool,
}

#[derive(Clone)]
struct GpuModel {
    mesh_flags: Vec<u8>,
    meshes: Vec<usize>,
    /// Same length as `meshes`: skin data of deformable vehicle meshes.
    skins: Vec<Option<SkinSource>>,
    data: Vec<MeshData>,
    /// Approximate GPU bytes of the meshes.
    bytes: usize,
    /// Texture keys this model's meshes reference.
    textures: Vec<u64>,
    last_used: std::cell::Cell<u64>,
}

struct Streamer {
    /// The loader thread, and the (key, LOD)s asked of it that have not arrived.
    worker: loading::Loader,
    requested: HashSet<(u64, usize)>,
    /// Finished models whose shader pipelines are still being built: (key, LOD asked, LOD loaded, model).
    waiting: Vec<(u64, usize, usize, Option<Rc<GpuModel>>)>,
    /// A finished model whose textures are being uploaded, and how many of them are up.
    staged: Option<(loading::Loaded, usize)>,
    gpu: FastMap<(u64, usize), Option<Rc<GpuModel>>>,
    lod_counts: FastMap<u64, usize>,
    /// Distances at which each model leaves its LODs, where the resource lists them (see `bp_world::PreparedModel`).
    lod_distances: FastMap<u64, Vec<f32>>,
    /// Bounding sphere (model space) of every model seen at any LOD, so culling knows its size before LOD 0 is resident.
    bounds: FastMap<u64, (Vec3, f32)>,
    tex_bytes: HashMap<u64, usize>,
    loaded_models: usize,
    skipped_meshes: usize,
    hidden_white: usize,
    frame: u64,
    /// texture key -> (meshes using it, bytes)
    tex_refs: HashMap<u64, (usize, usize)>,
    gpu_bytes: usize,
    evicted_models: usize,
    /// debug (BP_DUMP_MODEL): the dumped model's mesh 0 as world-space-free positions and indices
    dbg_mesh: Option<(Vec<[f32; 3]>, Vec<u32>)>,
    /// Bundles holding vehicle parts: their vertex colours are not tints, and body paint is
    /// applied from `paint`.
    vehicle_files: HashSet<u32>,
    /// Files of traffic and rival cars: their meshes keep skin weights and the retail damage technique (so a struck car
    /// can dent) but are not repainted in the player's colours like `vehicle_files`.
    damageable_files: HashSet<u32>,
    fracture_models: HashSet<u64>,
    /// Every bundle under VEHICLES/ (traffic as well as the player's car): their blended layers get no decal bias.
    vehicle_bundles: HashSet<u32>,
    /// The wheel bundle of the simulated car, if any.
    wheel_file: Option<u32>,
    /// Every bundle under WHEELS/: the rivals' wheels need the same wheel material setup as the player's (their tyre and
    /// rim textures keep other data in alpha, so drawn as ordinary cutout meshes they vanish).
    wheel_bundles: HashSet<u32>,
    paint: [u8; 4],
    /// The paint and pearlescent colours the body shader reads (`g_paintColour`, `g_pearlescentColour`).
    paint_colours: ([f32; 4], [f32; 4]),
    /// Milliseconds spent loading and uploading models since the profiler last took it.
    load_ms: f64,
}

/// Shader ids (from the material's shader import) of vehicle body paint: the variant with a
/// detail map first (AO in slot 2) and the one that starts with AO. LIKELY, seen on CARBB1GT.
const PAINT_SHADER_WITH_DETAIL: u64 = 1459396746;
/// Road-like shader: slot 1 is a grain layer that multiplies the base colour. LIKELY.
const DETAIL_SHADER: u64 = 1337901917;
const DETAIL_SHADER_2: u64 = 2393013115;
const PAINT_SHADER_AO_FIRST: u64 = 22891915;

/// Vehicle trim / shut-line strips. Sampler 0 is a NORMAL MAP (red/cyan, mean 0.5: read as colour it
/// drew as pale grey-teal seams), sampler 1 a dirt layer; the surface colour is the material's own
/// `materialDiffuse` constant (CARBB1GT: linear grey 0.451), which is what is drawn. LIKELY for the role.
const TRIM_SHADER: u64 = 1801200557;
/// How far behind the paint the trim strips (shut lines) are drawn, depth only: the paint covers them, as on the console.
const TRIM_PUSH_BACK_M: f32 = 0.1;
/// Vehicle window glass: sampler 0 is a grey layer with defroster lines and alpha about 0.9. Drawn as
/// a transmissive tint: what is behind it is multiplied by `mix(1, materialDiffuse, alpha)` (CARBB1GT
/// diffuse: linear (0.038, 0.352, 0.054)). APPROXIMATION: the game's reflection and Fresnel terms
/// (`g_fresnelRanges`, `g_reflectConstants`) live in a GPU shader program and are not emulated.
const GLASS_SHADER: u64 = 1587809075;
/// Colour used when a trim or glass material has no `materialDiffuse` constant.
const FALLBACK_DIFFUSE: [u8; 4] = [115, 115, 115, 255];

fn diffuse_rgba(d: Option<[f32; 4]>) -> [u8; 4] {
    d.map_or(FALLBACK_DIFFUSE, |c| {
        [0, 1, 2]
            .map(|i| (c[i].clamp(0.0, 1.0) * 255.0).round() as u8)
            .into_iter()
            .chain([255])
            .collect::<Vec<_>>()
            .try_into()
            .unwrap()
    })
}

fn is_paint_shader(s: u64) -> bool {
    s == PAINT_SHADER_WITH_DETAIL || s == PAINT_SHADER_AO_FIRST
}

/// What each retail shader technique does (read once from SHADERS.BNDL); empty when unavailable.
static TECHNIQUES: std::sync::OnceLock<HashMap<u64, techniques::Technique>> =
    std::sync::OnceLock::new();

/// The shading constants of a world mesh: its `materialDiffuse`, and the specular term when its technique
/// has a specular texture in slot 1 (the retail defaults of `Specularity` 1.5 and `SpecularPower` 12 apply
/// when the material does not override them). Vehicle techniques are different shaders and keep the plain path.
fn mesh_material(m: &bp_world::PreparedMesh, vehicle: bool) -> MeshMaterial {
    if vehicle {
        return MeshMaterial {
            receives_shadow: false,
            sort_transparency: m.shader == Some(GLASS_SHADER),
            ..MeshMaterial::default()
        };
    }
    let tech = m
        .shader
        .and_then(|s| TECHNIQUES.get().and_then(|t| t.get(&s)))
        .copied()
        .unwrap_or_default();
    let material = MeshMaterial {
        diffuse: m.diffuse.map_or([1.0; 3], |d| [d[0], d[1], d[2]]),
        specular: (tech.specular_sampler == Some(1) && m.slots[1].is_some())
            .then(|| m.specular.unwrap_or([1.5, 12.0])),
        receives_shadow: true,
        additive: false,
        fx: false,
        soft_particle: false,
        sort_transparency: false,
    };
    if std::env::var_os("BP_DUMP_MATERIALS").is_some() {
        eprintln!(
            "mesh material: shader {:?} technique {:?} -> {:?}",
            m.shader, tech, material
        );
    }
    material
}

/// Approximate GPU memory allowed for streamed meshes and textures.
fn gpu_budget() -> usize {
    std::env::var("BP_GPU_BUDGET_MB")
        .ok()
        .and_then(|v| v.parse::<usize>().ok())
        .unwrap_or(1536)
        << 20
}

impl Streamer {
    /// Rebuild cached vehicle material bindings after the authored paint-shop
    /// palette changes. Physics/deformation state and texture residency survive.
    fn repaint(
        &mut self,
        r: &Renderer,
        scene: &mut Scene,
        models: &HashSet<u64>,
        colours: ([f32; 4], [f32; 4]),
    ) {
        self.paint_colours = colours;
        self.paint = [
            (colours.0[0] * 255.).round().clamp(0., 255.) as u8,
            (colours.0[1] * 255.).round().clamp(0., 255.) as u8,
            (colours.0[2] * 255.).round().clamp(0., 255.) as u8,
            255,
        ];
        let mut resident: Vec<Rc<GpuModel>> = Vec::new();
        for ((model, _), g) in &self.gpu {
            if models.contains(model) {
                if let Some(g) = g {
                    if !resident.iter().any(|x| Rc::ptr_eq(x, g)) {
                        resident.push(g.clone());
                    }
                }
            }
        }
        for old in resident {
            let mut next = (*old).clone();
            next.meshes.clear();
            for data in &mut next.data {
                for (name, value) in &mut data.material_values {
                    if *name == renderer::scene::name_hash("g_paintColour") {
                        *value = colours.0;
                    }
                    if *name == renderer::scene::name_hash("g_pearlescentColour") {
                        *value = colours.1;
                    }
                }
                if data.technique.is_some_and(is_paint_shader) {
                    for vertex in &mut data.vertices {
                        vertex.color = self.paint;
                    }
                }
                next.meshes.push(scene.add_mesh(r, data));
            }
            for &mesh in &old.meshes {
                scene.remove_mesh(mesh);
            }
            let next = Rc::new(next);
            for g in self.gpu.values_mut() {
                if g.as_ref().is_some_and(|g| Rc::ptr_eq(g, &old)) {
                    *g = Some(next.clone());
                }
            }
            for (_, _, _, g) in &mut self.waiting {
                if g.as_ref().is_some_and(|g| Rc::ptr_eq(g, &old)) {
                    *g = Some(next.clone());
                }
            }
        }
    }
    fn to_mesh_data(m: &bp_world::PreparedMesh, vehicle: Option<[u8; 4]>) -> MeshData {
        let d = &m.mesh;
        let mut slots: [Option<u64>; renderer::scene::SLOTS] = std::array::from_fn(|i| m.slots[i]);
        // Vehicle vertex colours hold other data (they render as rainbow noise), so they are not
        // used as tints. Body-paint materials: slot 1 is a fine detail/normal-like map and the
        // ambient-occlusion map is next to it; draw paint colour x AO (paint colour itself is a
        // shader constant that is not decoded, hence the `--paint` option).
        let colour = |i: usize| match vehicle {
            None => d.colors[i],
            Some(paint) => {
                if m.shader.is_some_and(is_paint_shader) {
                    paint
                } else {
                    [255, 255, 255, 255]
                }
            }
        };
        if vehicle.is_some() && m.shader == Some(PAINT_SHADER_WITH_DETAIL) {
            slots[0] = slots[1];
        }
        let (mut cutout, mut blend, mut tint) = (m.cutout, m.blend, false);
        let mut flat = None;
        if vehicle.is_some() {
            match m.shader {
                Some(TRIM_SHADER) => {
                    slots[0] = Some(WHITE_TEXTURE);
                    cutout = false;
                    flat = Some(diffuse_rgba(m.diffuse));
                }
                Some(GLASS_SHADER) => {
                    cutout = false;
                    blend = false;
                    tint = true;
                    flat = Some(diffuse_rgba(m.diffuse));
                }
                _ => {}
            }
        }
        let colour = |i: usize| flat.unwrap_or_else(|| colour(i));
        let mut vertices: Vec<Vertex> = (0..d.positions.len())
            .map(|i| Vertex {
                pos: d.positions[i],
                nrm: d.normals[i],
                uv: d.uvs[i],
                color: colour(i),
                uv1: d.uvs1.get(i).copied().unwrap_or([0.0, 0.0]),
                tan: d.tangents.get(i).copied().unwrap_or([0.0; 3]),
                bone: d
                    .skin
                    .get(i)
                    .map_or([0; 4], |s| [s.index[0], s.index[1], s.index[2], 0]),
                bone_w: d
                    .skin
                    .get(i)
                    .map_or([0; 4], |s| [s.weight[0], s.weight[1], 0, 0]),
            })
            .collect();
        if std::env::var_os("BP_BIG_MESHES").is_some() && vehicle.is_none() {
            let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
            for p in &d.positions {
                lo = lo.min(Vec3::from(*p));
                hi = hi.max(Vec3::from(*p));
            }
            if (hi - lo).max_element() > 100.0 {
                eprintln!(
                    "bigmesh shader {:?} extent {:?} y {:.2}..{:.2} cutout={} blend={}",
                    m.shader,
                    (hi - lo).to_array(),
                    lo.y,
                    hi.y,
                    m.cutout,
                    m.blend
                );
            }
        }
        if let (Some(only), Some(_)) = (
            std::env::var("BP_ONLY_SHADER")
                .ok()
                .and_then(|v| v.parse::<u64>().ok()),
            vehicle,
        ) {
            // debug: draw only this shader's vehicle meshes textured, everything else flat black
            if m.shader != Some(only) {
                for v in &mut vertices {
                    v.color = [0, 0, 0, 255];
                }
                slots = [Some(WHITE_TEXTURE), None, None, None];
            }
        }
        if std::env::var_os("BP_SHADER_TINT").is_some() {
            // debug: flat colour per shader id; prints the table as shaders are first seen
            let sh = m.shader.unwrap_or(0);
            let c = hash_colour((sh ^ (sh >> 8) ^ (sh >> 16)) as u8);
            eprintln!(
                "shader {sh} -> rgb {:?} blend={} cutout={}",
                &c[..3],
                m.blend,
                m.cutout
            );
            for v in &mut vertices {
                v.color = c;
            }
            slots = [Some(WHITE_TEXTURE), None, None, None];
        }
        let material = mesh_material(m, vehicle.is_some());
        MeshData {
            vertices,
            indices: d.indices.clone(),
            slots,
            cutout,
            blend,
            tint,
            material,
            technique: None,
            material_values: Vec::new(),
            gpu_damage: false,
            tech_textures: [None; renderer::scene::TECH_TEXTURES],
            detail: m
                .shader
                .is_some_and(|s| s == DETAIL_SHADER || s == DETAIL_SHADER_2 || s == 3299356349)
                && m.slots[1].is_some()
                && vehicle.is_none(),
        }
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
            if Rc::strong_count(g) == 1
                && g.last_used.get() < self.frame
                && !candidates.iter().any(|(_, c)| Rc::ptr_eq(c, g))
            {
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
                        self.worker.forget_texture(*k);
                        self.tex_refs.remove(k);
                    }
                }
            }
            self.gpu
                .retain(|_, v| v.as_ref().is_none_or(|x| !Rc::ptr_eq(x, &g)));
            self.evicted_models += 1;
        }
    }

    /// A wheel bundle: the player's or any other car's.
    fn is_wheel_file(&self, file: u32) -> bool {
        self.wheel_file == Some(file) || self.wheel_bundles.contains(&file)
    }

    /// Get a model at the wanted LOD: the resident copy, or `None` while it loads. A miss asks the loader thread for it
    /// unless `deadline` has passed (so what only a shadow uses is drawn once loaded but does not load); with no
    /// deadline at all it waits for the model (screenshots, the player's car).
    fn get(
        &mut self,
        r: &Renderer,
        scene: &mut Scene,
        model: u64,
        file: u32,
        lod: usize,
        deadline: Option<Instant>,
    ) -> Option<Rc<GpuModel>> {
        let key = model;
        let model = model & !WHEEL_BLURRED;
        // Retail wheel states start at LOD 1. State 0 omits the authored brake
        // assembly; the LOD 1 renderable contains its disc/caliper mesh and atlas.
        let lod = if self.fracture_models.contains(&model) {
            0
        } else if self.is_wheel_file(file) {
            wheel_render_lod(lod, self.lod_counts.get(&model).copied())
        } else {
            self.lod_counts
                .get(&model)
                .map_or(lod, |&n| lod.min(n.saturating_sub(1)))
        };
        if let Some(g) = self.gpu.get(&(key, lod)) {
            if let Some(m) = g {
                m.last_used.set(self.frame);
            }
            return g.clone();
        }
        if deadline.is_some_and(|d| Instant::now() > d) {
            return None; // over budget: try again next frame
        }
        let request = loading::Request {
            key,
            model,
            file,
            lod,
        };
        if deadline.is_some() {
            if self.requested.insert((key, lod)) {
                self.worker.request(request);
            }
            return None;
        }
        // wanted now: ahead of the queue (asking twice is harmless: the second answer finds it resident)
        self.requested.insert((key, lod));
        self.worker.request_now(request);
        // wait for it, taking in whatever arrives meanwhile, with its pipelines built here
        let started = Instant::now();
        let background = scene.async_pipelines();
        scene.set_async_pipelines(false);
        while !self.gpu.contains_key(&(key, lod)) {
            if let Some(at) = self.waiting.iter().position(|w| (w.0, w.1) == (key, lod)) {
                // arrived earlier and waiting for background pipelines: build them now
                let (key, lod, effective, g) = self.waiting.swap_remove(at);
                if let Some(g) = &g {
                    for &m in &g.meshes {
                        scene.ensure_mesh_pipeline(r, m);
                    }
                }
                self.make_resident(key, lod, effective, g);
                break;
            }
            let Some(loaded) = self.worker.receive() else {
                break;
            };
            self.finish(r, scene, loaded);
        }
        scene.set_async_pipelines(background);
        self.load_ms += started.elapsed().as_secs_f64() * 1e3;
        let g = self.gpu.get(&(key, lod)).cloned().flatten();
        if let Some(m) = &g {
            m.last_used.set(self.frame);
        }
        g
    }

    /// Makes a finished model the answer for (`key`, `lod`) and for the LOD it really has.
    fn make_resident(
        &mut self,
        key: u64,
        lod: usize,
        effective: usize,
        model: Option<Rc<GpuModel>>,
    ) {
        if let Some(g) = &model {
            g.last_used.set(self.frame);
        }
        self.gpu.insert((key, effective), model.clone());
        if effective != lod {
            self.gpu.insert((key, lod), model);
        }
        self.requested.remove(&(key, lod));
    }

    /// Creates the GPU resources of the models the loader thread has finished, for up to `budget` of the frame (at
    /// least one model when any is waiting), and makes resident the ones whose shader pipelines have been built.
    fn receive(&mut self, r: &Renderer, scene: &mut Scene, budget: Duration) {
        let started = Instant::now();
        scene.poll_pipelines();
        let mut k = 0;
        while k < self.waiting.len() {
            let (_, _, _, g) = &self.waiting[k];
            if g.as_ref()
                .is_none_or(|g| g.meshes.iter().all(|&m| scene.mesh_ready(m)))
            {
                let (key, lod, effective, g) = self.waiting.swap_remove(k);
                self.make_resident(key, lod, effective, g);
            } else {
                k += 1;
            }
        }
        // A model's textures go up one at a time within the budget (a model can bring tens of megabytes of them); the
        // model itself is created once they are all resident. At least one texture or model per frame.
        let mut first = true;
        loop {
            let (loaded, mut next) = match self.staged.take() {
                Some(staged) => staged,
                None => match self.worker.try_receive() {
                    Some(loaded) => (loaded, 0),
                    None => break,
                },
            };
            while next < loaded.textures.len() {
                if !first && started.elapsed() >= budget {
                    break;
                }
                let t = &loaded.textures[next];
                if !scene.has_texture(t.key) {
                    scene.add_texture_levels(r, t.key, t.width, t.height, t.format, &t.mips, t.levels);
                }
                next += 1;
                first = false;
            }
            if next < loaded.textures.len() || (!first && started.elapsed() >= budget) {
                self.staged = Some((loaded, next));
                break;
            }
            self.finish(r, scene, loaded);
            first = false;
        }
        self.load_ms += started.elapsed().as_secs_f64() * 1e3;
    }

    /// Uploads a finished model and its new textures and makes it resident under the requested key and LOD.
    fn finish(&mut self, r: &Renderer, scene: &mut Scene, loaded: loading::Loaded) {
        let started = Instant::now();
        let (builds, build_ms) = (scene.pipeline_builds.get(), scene.pipeline_ms.get());
        let loading::Loaded {
            request,
            prepared,
            textures,
        } = loaded;
        let texture_bytes: usize = textures.iter().map(|t| t.mips.len()).sum();
        let texture_count = textures.len();
        let loading::Request {
            key,
            model,
            file,
            lod,
        } = request;
        let blurred = key & WHEEL_BLURRED != 0;
        // flat-coloured meshes (vehicle trim and glass) sample this
        if !scene.has_texture(WHITE_TEXTURE) {
            scene.add_texture(
                r,
                WHITE_TEXTURE,
                &TextureData {
                    width: 1,
                    height: 1,
                    rgba: vec![255; 4],
                },
            );
        }
        // The paint shader lerps the body colour towards its first sampler by that texture's alpha (a livery layer). The
        // shipped one is a UV-layout template at alpha 180/255 with the opaque plate logo; read literally it turns the
        // whole body into the template, so the loader clears the translucent texels (plain paint) and keeps the opaque ones.
        for t in &textures {
            self.tex_bytes.insert(t.key, t.bytes);
            if !scene.has_texture(t.key) {
                scene.add_texture_levels(r, t.key, t.width, t.height, t.format, &t.mips, t.levels);
            }
        }
        // asked for twice (queued, then wanted at once): the first answer made it resident
        if self.gpu.contains_key(&(key, lod))
            || self.waiting.iter().any(|w| (w.0, w.1) == (key, lod))
        {
            self.requested.remove(&(key, lod));
            return;
        }
        // A texture the renderer dropped after the loader last sent one: the loader thinks it is still resident.
        // Have it decode those again and ask for the model once more.
        if let Some(p) = &prepared {
            let mut stale: Vec<u64> = p
                .meshes
                .iter()
                .flat_map(|m| m.slots.iter().flatten().copied())
                .filter(|k| !scene.has_texture(*k))
                .collect();
            if !stale.is_empty() {
                stale.dedup();
                for k in stale {
                    self.worker.forget_texture(k);
                }
                self.worker.request(request);
                return;
            }
        }
        let result = prepared.map(|p| {
            self.lod_counts.insert(model, p.lod_count);
            self.lod_distances.insert(model, p.lod_distances.clone());
            self.bounds.entry(model).or_insert((Vec3::new(p.sphere[0], p.sphere[1], p.sphere[2]), p.sphere[3]));
            if std::env::var("BP_DUMP_MODEL").ok().and_then(|v| u64::from_str_radix(&v, 16).ok()) == Some(model) {
                tracing::info!("dump: model {model:#x} lod {lod} of {} distances {:?} sphere {:?}", p.lod_count, p.lod_distances, p.sphere);
            }
            self.skipped_meshes += p.skipped_meshes;
            self.hidden_white += p.hidden_white_meshes;
            self.loaded_models += 1;
            let mut bytes = 0;
            let mut textures: Vec<u64> = Vec::new();
            let mut skins: Vec<Option<SkinSource>> = Vec::new();
            let mut mesh_data = Vec::new();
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
                    if std::env::var_os("BP_MESH_DEBUG").is_some() && !m.mesh.skin.is_empty() {
                        let n = m.mesh.skin.len();
                        let partial = m.mesh.skin.iter().filter(|s| (s.weight[0] as u32 + s.weight[1] as u32) < 250).count();
                        let third = m.mesh.skin.iter().filter(|s| s.index[2] != s.index[1] && s.index[2] != s.index[0]).count();
                        eprintln!("skin stats: {n} verts, {partial} with w0+w1<250, {third} with a distinct third index; sample {:?}", &m.mesh.skin[..n.min(3)]);
                    }
                    let mut data = Self::to_mesh_data(m, self.vehicle_files.contains(&file).then_some(self.paint));
                    if let Some(h) = std::env::var("BP_HIDE_SHADER").ok().and_then(|v| v.parse::<u64>().ok()) {
                        if self.vehicle_files.contains(&file) && m.shader == Some(h) {
                            data.indices = vec![0, 0, 0];
                        }
                    }
                    let wheel = self.is_wheel_file(file);
                    if wheel {
                        data.cutout = false; // tyre and rim textures keep other data in alpha
                    }
                    // meshes use their retail technique when the shader cache has it
                    // a wheel turning faster than 30 rad/s is drawn with the effect's blurred technique
                    let tech = if self.fracture_models.contains(&model) && m.shader == Some(GLASS_SHADER) { techniques::ensure_glass(scene, m.shader) } else if blurred { techniques::ensure_blurred(scene, m.shader) } else { techniques::ensure(scene, m.shader) };
                    if let Some(t) = tech {
                        let vehicle = self.vehicle_files.contains(&file);
                        if vehicle && m.shader == Some(TRIM_SHADER) {
                            static PUSHED: std::sync::Once = std::sync::Once::new();
                            PUSHED.call_once(|| {
                                let metres = std::env::var("BP_TRIM_PUSH").ok().and_then(|v| v.parse::<f32>().ok()).unwrap_or(TRIM_PUSH_BACK_M);
                                scene.set_technique_push_back(t.id, metres);
                            });
                        }
                        scene.set_technique_decal_bias(t.id, !(self.vehicle_files.contains(&file) || wheel || self.vehicle_bundles.contains(&file)));
                        if wheel {
                            scene.set_wheel_technique_states(t.id, t.alpha_test, t.depth_write);
                            data.blend = t.alpha_blend;
                            data.material.sort_transparency = t.alpha_blend;
                        }
                        data.technique = Some(t.id);
                        data.gpu_damage = (vehicle || self.damageable_files.contains(&file)) && t.has_damaged && !m.mesh.skin.is_empty() && m.shader != Some(GLASS_SHADER);
                        data.material_values = m.constants.clone();
                        if wheel {
                            // The stationary technique interpolates diffuse maps by this value; keep it at zero for a sharp rim.
                            data.material_values.push((renderer::scene::name_hash("g_wheelConstants"), [if blurred { 1.0 } else { 0.0 }, 0.0, 0.0, 0.0]));
                        }
                        if std::env::var_os("BP_MESH_DEBUG").is_some() {
                            let names = ["materialDiffuse", "g_fresnelRanges", "g_reflectConstants", "g_specularConstants", "g_scratchFresnelRanges", "g_paintColour", "g_pearlescentColour", "g_damageConstants", "g_PerVehicleFog", "SpecularPower", "Specularity", "g_selfIlluminationMask"];
                            let found: Vec<_> = m.constants.iter().map(|(h, v)| (names.iter().find(|n| renderer::scene::name_hash(n) == *h).copied().unwrap_or("?"), *v)).collect();
                            eprintln!("technique {:#x} constants {:?}", t.id, found);
                        }
                        if t.alpha_blend {
                            data.blend = true;
                            data.cutout = false;
                        }
                        // the technique's samplers decide what each texture is: state k binds to the k-th material sampler
                        let mut by_register = [None; renderer::scene::TECH_TEXTURES];
                        for (k, reg) in t.registers.iter().enumerate() {
                            if let (Some(tex), true) = (m.slots.get(k).copied().flatten(), (*reg as usize) < renderer::scene::TECH_TEXTURES) {
                                by_register[*reg as usize] = Some(tex);
                            }
                        }
                        data.tech_textures = by_register;
                        if vehicle {
                            data.cutout = false;
                            data.tint = false;
                            // body paint: the technique reads it from `g_paintColour`
                            let (paint, pearl) = self.paint_colours;
                            data.material_values.insert(0, (renderer::scene::name_hash("g_paintColour"), paint));
                            data.material_values.insert(0, (renderer::scene::name_hash("g_pearlescentColour"), pearl));
                        }
                    }
                    if std::env::var("BP_DUMP_MODEL").ok().and_then(|v| u64::from_str_radix(&v, 16).ok()) == Some(model) {
                        let ys = data.vertices.iter().map(|v| v.pos[1]);
                        let (lo, hi) = ys.fold((f32::MAX, f32::MIN), |(a, b), y| (a.min(y), b.max(y)));
                        if skins.is_empty() {
                            self.dbg_mesh = Some((data.vertices.iter().map(|v| v.pos).collect(), data.indices.clone()));
                        }
                        tracing::info!("dump: mesh {} tech {:?} shader {:?} blend {} cutout {} detail {} slots {:?} tex {:?} verts {} y {:.2}..{:.2}", skins.len(), data.technique.map(|t| format!("{t:#x}")), m.shader, data.blend, data.cutout, data.detail, m.slots, data.tech_textures, data.vertices.len(), lo, hi);
                    }
                    let id = scene.add_mesh(r, &data);
                    skins.push((self.vehicle_files.contains(&file) || self.damageable_files.contains(&file)).then(|| SkinSource { vertices: data.vertices.clone(), skin: m.mesh.skin.clone(), is_glass: m.shader == Some(GLASS_SHADER) }));
                    if self.vehicle_files.contains(&file) || self.damageable_files.contains(&file) || self.wheel_file == Some(file) { mesh_data.push(data); }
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
            Rc::new(GpuModel { mesh_flags: p.meshes.iter().map(|m| m.flags).collect(),
                meshes,
                skins,
                data: mesh_data,
                bytes,
                textures,
                last_used: std::cell::Cell::new(self.frame),
            })
        });
        // Key under the LOD actually loaded so repeated requests share one copy.
        let effective = self
            .lod_counts
            .get(&model)
            .map_or(lod, |&n| lod.min(n.saturating_sub(1)));
        let ready = result
            .as_ref()
            .is_none_or(|g| g.meshes.iter().all(|&m| scene.mesh_ready(m)));
        if ready {
            self.make_resident(key, lod, effective, result.clone());
        } else {
            // drawn once its shader pipelines are built (see `receive`)
            self.waiting.push((key, lod, effective, result.clone()));
        }
        let ms = started.elapsed().as_secs_f64() * 1e3;
        if ms > 3.0 && std::env::var_os("BP_PROFILE").is_some() {
            tracing::info!("slow upload {ms:.1} ms: model {model:#x} lod {lod}, {} meshes, {texture_count} textures ({} KB), {} pipelines built ({:.1} ms)", result.as_ref().map_or(0, |g| g.meshes.len()), texture_bytes / 1024, scene.pipeline_builds.get() - builds, scene.pipeline_ms.get() - build_ms);
        }
    }
}

/// The meshes to draw for one part of a dented traffic or rival car. Its skinned meshes are the car's own copies of the
/// shared ones (usize::MAX in `cache` marks a mesh that stays shared), rewritten with the dent whenever it changes.
fn dented_meshes(
    r: &Renderer,
    scene: &mut Scene,
    g: &GpuModel,
    dent: &traffic::DentDraw,
    part: usize,
    cache: &mut (Vec<usize>, u32),
    panes: &[Option<usize>],
) -> Vec<usize> {
    let pane_of = |mi: usize| {
        panes
            .get(mi)
            .copied()
            .flatten()
            .filter(|&pi| pi < dent.panes.len())
    };
    let skinned = |mi: usize| {
        g.skins
            .get(mi)
            .and_then(|s| s.as_ref())
            .is_some_and(|s| (!s.skin.is_empty() && !s.is_glass) || pane_of(mi).is_some())
    };
    if g.data.len() != g.meshes.len() {
        return g.meshes.clone();
    }
    if cache.0.len() != g.meshes.len() {
        for &m in cache.0.iter().filter(|&&m| m != usize::MAX) {
            scene.remove_mesh(m);
        }
        cache.0 = (0..g.meshes.len())
            .map(|mi| {
                if skinned(mi) {
                    scene.add_mesh(r, &g.data[mi])
                } else {
                    usize::MAX
                }
            })
            .collect();
        cache.1 = u32::MAX;
    }
    // until the copies' pipelines are built the shared, undented meshes are drawn
    if !cache
        .0
        .iter()
        .all(|&m| m == usize::MAX || scene.mesh_ready(m))
    {
        return g.meshes.clone();
    }
    // a panel that has come off keeps the dent it left the car with
    if cache.1 != dent.version && !(cache.1 != u32::MAX && dent.frozen.contains(&(part as u16))) {
        cache.1 = dent.version;
        let inverse = dent
            .inverse
            .get(part)
            .copied()
            .unwrap_or(glam::Mat3::IDENTITY);
        let rows: Vec<[f32; 4]> = dent
            .offsets
            .iter()
            .enumerate()
            .map(|(k, o)| {
                let d = inverse * *o;
                [d.x, d.y, d.z, dent.scratch.get(k).copied().unwrap_or(0.0)]
            })
            .collect();
        let active = dent.offsets.iter().any(|o| o.length_squared() > 1e-8)
            || dent.scratch.iter().any(|&s| s > 1e-4);
        for (mi, &m) in cache.0.iter().enumerate() {
            if m == usize::MAX {
                continue;
            }
            let pane = pane_of(mi).map(|pi| &dent.panes[pi]);
            if pane.is_none() && scene.mesh_has_gpu_damage(m) {
                scene.set_mesh_damage(r, m, &rows, active);
                if active && !scene.mesh_damaged(m) {
                    cache.1 = u32::MAX; // the damaged pipeline is still building: write again next frame
                }
            } else if let Some(src) = &g.skins[mi] {
                // window glass is deformed here, on the CPU, even where the retail damage shader would do the rest
                if pane.is_some() && scene.mesh_has_gpu_damage(m) {
                    scene.set_mesh_damage(r, m, &rows, false);
                }
                // no retail damage technique: deform the copy's vertices on the CPU
                let mut verts = src.vertices.clone();
                for (v, s) in verts.iter_mut().zip(&src.skin) {
                    let w = s.weights();
                    let mut off = Vec3::ZERO;
                    for k in 0..3 {
                        if let Some(o) = dent.offsets.get(s.index[k] as usize) {
                            off += *o * w[k];
                        }
                    }
                    let d = inverse * off;
                    v.pos = [v.pos[0] + d.x, v.pos[1] + d.y, v.pos[2] + d.z];
                }
                match pane.map(|p| p.state) {
                    Some(bp_deform::parts::GlassState::Smashed) => {
                        // the pane is gone: collapse it to a point
                        let c = verts.iter().fold(Vec3::ZERO, |a, v| a + Vec3::from(v.pos))
                            / verts.len().max(1) as f32;
                        verts.iter_mut().for_each(|v| v.pos = c.to_array());
                    }
                    Some(bp_deform::parts::GlassState::Cracked) => {
                        // the retail glass shader draws the crack map
                        if let (Some(p), Some(pi)) = (pane, pane_of(mi)) {
                            if let (Some(corners), true) = (p.corners, pi < 8) {
                                scene.set_glass_fracture(
                                    r,
                                    m,
                                    &glass::fracture_constants(p.strength, pi, corners),
                                );
                            }
                        }
                    }
                    _ => {}
                }
                scene.update_mesh_vertices(r, m, &verts);
            }
        }
    }
    cache
        .0
        .iter()
        .zip(&g.meshes)
        .map(|(&c, &s)| if c == usize::MAX { s } else { c })
        .collect()
}

/// Which glass pane each mesh of one part of a dented car draws: the pane whose authored place and facing is nearest
/// to the window mesh (the way the player's car pairs them), none for the rest.
fn match_panes(g: &GpuModel, dent: &traffic::DentDraw, part: usize) -> Vec<Option<usize>> {
    let placement = dent.placement.get(part).copied().unwrap_or(Mat4::IDENTITY);
    g.skins
        .iter()
        .map(|src| {
            let src = src
                .as_ref()
                .filter(|s| s.is_glass && !s.vertices.is_empty())?;
            let n = src.vertices.len() as f32;
            let c = src
                .vertices
                .iter()
                .fold(Vec3::ZERO, |a, v| a + Vec3::from(v.pos))
                / n;
            let nrm = src
                .vertices
                .iter()
                .fold(Vec3::ZERO, |a, v| a + Vec3::from(v.nrm))
                .normalize_or_zero();
            let (lo, hi) = src.vertices.iter().fold(
                (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN)),
                |(l, h), v| (l.min(Vec3::from(v.pos)), h.max(Vec3::from(v.pos))),
            );
            if (hi - lo).length() > 2.0 {
                return None;
            }
            let cm = placement.transform_point3(c);
            let nm = (glam::Mat3::from_mat4(placement) * nrm).normalize_or_zero();
            dent.panes
                .iter()
                .enumerate()
                .map(|(pi, p)| {
                    (
                        pi,
                        (cm - p.centre).length() + 0.5 * (1.0 - nm.dot(p.normal).abs()),
                    )
                })
                .filter(|&(_, score)| score < 0.5)
                .min_by(|a, b| a.1.total_cmp(&b.1))
                .map(|(pi, _)| pi)
        })
        .collect()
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
    // clip depth runs 0..1 (wgpu), so the near plane is z >= 0
    let mut p = [
        r(3) + r(0),
        r(3) - r(0),
        r(3) + r(1),
        r(3) - r(1),
        r(2),
        r(3) - r(2),
    ];
    for pl in &mut p {
        *pl /= pl.truncate().length().max(1e-6);
    }
    p
}

fn sphere_visible(planes: &[Vec4; 6], c: Vec3, r: f32) -> bool {
    planes.iter().all(|p| p.truncate().dot(c) + p.w >= -r)
}

// ---------------------------------------------------------------- app

/// The console's clear colour (`mvBackgroundColour`): white level times (0.72, 0.83, 0.89), the pale blue that shows
/// wherever neither the world nor the sky dome covers a pixel.
const BACKGROUND: [f64; 3] = [0.5 * 0.72, 0.5 * 0.83, 0.5 * 0.89];

/// The zone list and the units resident for the player's current zone (`None` while the player is outside every zone,
/// where nothing is filtered).
struct PvsState {
    list: bp_world::pvs::ZoneList,
    visible: Option<bp_world::pvs::Visible>,
}

struct App {
    runtime: bp_runtime::World,
    presentation: collision_camera::CameraPresentation,
    presentation_pose: Option<bp_camera::CameraPose>,
    pending_reset_effect: bool,
    cli: Cli,
    content: Content,
    streamer: Streamer,
    inst: &'static Install,
    overlay: Overlay,
    drop: Option<DropCar>,
    traffic: Option<traffic::Preview>,
    window: Option<Arc<Window>>,
    renderer: Option<Renderer>,
    scene: Option<Scene>,
    orbit: Orbit,
    chase: bool,
    crash_cam_enabled: bool,
    audio: Option<audio::Audio>,
    /// The player's car was crashing last frame (`audio::Audio::on_wrecked` on the rising edge).
    was_crashing: bool,
    /// Forza-style time rewind recorder & playback controller.
    rewind: rewind::RewindController,
    /// Active cinematic camera override while time rewind is running.
    rewind_cam_pose: Option<bp_camera::CameraPose>,
    /// Last `(lo, hi)` rewind snapshot pair applied so discrete buffers aren't re-cloned 60x/s in bullet-time.
    rewind_last_pair: Option<(usize, usize)>,
    /// Gamepad Y/Triangle edge tracker for triggering rewind during crashes.
    rewind_pad_held: bool,
    audio_traffic: Vec<audio::TrafficVehicle>,
    audio_road_timer: f32,
    audio_road_surfaces: [Option<usize>; 2],
    sparks: sparks::SparkFx,
    fly: Option<Fly>,
    keys: HashSet<KeyCode>,
    /// The keyboard bindings (`bindings.json` in the working directory overrides the defaults).
    bindings: bindings::Bindings,
    /// The gamepad (gilrs on desktop; none on Android) and its rumble.
    pad: gamepad::Pad,
    last_frame: Instant,
    frame_times: Vec<f32>,
    prof: Prof,
    /// The screen effects (hooks) of POSTFX/, if the install has them.
    pfx: Option<pfx::Pfx>,
    /// The environment's colour cube, which a hook's cube is blended over.
    base_cube: Option<(u32, Vec<u8>)>,
    /// The (cube edge, weight in 1/256) last uploaded for a hook's 3D tint.
    cube_state: Option<(u32, u32)>,
    /// Whether a crash was being replayed last frame, and which shot (for the camera's post-fx id edges).
    pfx_replaying: bool,
    pfx_shot: Option<(usize, i32)>,
    /// The world's potentially-visible set and where the player stands in it (`--no-pvs` or no PVS.BNDL: none).
    pvs: Option<PvsState>,
    /// The reflection cube face refreshed last.
    env_face: usize,
    /// Whether the whole cube has been drawn once.
    env_primed: bool,
    candidates: CandidateCache,
    builders: DrawBuilders,
    started: Instant,
    all_frames: Vec<f32>,
    last_title: Instant,
    last_fps_log: Instant,
    /// When the frame cap lets the next frame start.
    next_frame: Instant,
    dynres: Option<dynres::DynRes>,
    perf: perf::Perf,
    /// the last frame's CPU work in seconds (frame time minus GPU/display waits), for the dynamic resolution
    last_cpu_work: f32,
    /// `--auto-quality`
    governor: Option<quality::Governor>,
    mode: Mode,
    lod: usize,
    dragging: bool,
    last_cursor: Option<PhysicalPosition<f64>>,
    touch: touch::TouchControls,
    /// The app is in the background (Android) and has no surface to draw to.
    paused: bool,
    /// Where the mouse pointer last was, dragging or not (to hit-test a click against the touch buttons).
    last_cursor_any: Option<PhysicalPosition<f64>>,
    error: Option<anyhow::Error>,
}

impl App {
    /// Feeds the frame statistics; at the end of each one-second window logs it (`--perf-log`), lets the quality
    /// governor see it (`--auto-quality`) and applies the governor's settings when its level changes.
    fn perf_frame(&mut self, f: perf::Frame) {
        let (scene, streamer, renderer, dynres, governor) =
            (&self.scene, &self.streamer, &self.renderer, &self.dynres, &self.governor);
        let fps_cap = self.cli.fps_cap;
        let Some(s) = self.perf.frame(f, || {
            let (bytes, textures, compressed) = scene.as_ref().map_or((0, 0, 0), |s| s.texture_stats());
            perf::Status {
                texture_mb: bytes as f32 / 1048576.0,
                textures,
                compressed_textures: compressed,
                streamer_mb: streamer.gpu_bytes as f32 / 1048576.0,
                render_scale: dynres
                    .as_ref()
                    .map(|d| d.scale())
                    .or(renderer.as_ref().map(|r| r.render_scale()))
                    .unwrap_or(1.0),
                fps_target: governor.as_ref().map_or(fps_cap, |g| g.knobs().fps_target),
                quality_step: governor.as_ref().map_or(0, |g| g.level() as u32),
            }
        }) else {
            return;
        };
        // every five minutes: cold start against sustained, in the log (a phone app is usually killed, not exited)
        if s.seconds as u64 % 300 == 0 && s.seconds > 1.0 {
            tracing::info!("sustained performance: {}", self.perf.report());
        }
        let Some(g) = &mut self.governor else { return };
        let window = quality::Window {
            seconds: 1.0,
            p95_ms: s.p95_ms,
            scale_at_floor: self.dynres.as_ref().is_none_or(|d| d.at_floor()),
            scale_at_top: self.dynres.as_ref().is_none_or(|d| d.at_top()),
            work_ms: s.work_ms,
            thermal_status: s.thermal_status,
            thermal_headroom: s.thermal_headroom,
        };
        if let Some(k) = g.window(window) {
            self.apply_knobs(k);
        }
    }

    /// The settings the quality governor changes while running (`quality::Knobs`).
    fn apply_knobs(&mut self, k: quality::Knobs) {
        renderer::lighting::set_active_cascades(k.shadow_cascades);
        self.cli.shadow_cascades = k.shadow_cascades;
        self.cli.env_faces = k.env_faces;
        self.cli.prop_distance = k.prop_distance;
        self.cli.traffic_distance = k.traffic_distance;
        self.cli.draw_distance = k.draw_distance;
        self.cli.lod_scale = k.lod_scale;
        self.cli.min_size = k.min_size;
        if self.cli.fps_cap > 0.0 || k.fps_target < 60.0 {
            self.cli.fps_cap = k.fps_target;
        }
        if let Some(d) = &mut self.dynres {
            d.set_fps(k.fps_target);
        }
        if let Some(w) = &self.window {
            perf::request_display_rate(w, self.cli.fps_cap);
        }
    }

    /// A window position in screen proportions, with the screen's aspect.
    fn screen_point(&self, p: PhysicalPosition<f64>) -> Option<(f32, f32, f32)> {
        let size = self.window.as_ref()?.inner_size();
        let (w, h) = (size.width.max(1) as f32, size.height.max(1) as f32);
        Some((p.x as f32 / w, p.y as f32 / h, w / h))
    }

    /// `PVSModule::Update`: finds the zone of the player (the car, else the camera) and the units it keeps resident.
    fn refresh_pvs(&mut self, cam: Vec3, kind: Collect) {
        let Some(p) = &mut self.pvs else { return };
        let pos = match &self.drop {
            Some(d) => d.render_pose().0,
            None if kind == Collect::Main => cam,
            None => return,
        };
        let hint = p.visible.as_ref().map(|v| v.centre_zone);
        let next = p
            .list
            .first_zone_for_point(pos.x, pos.z, hint)
            .map(|z| p.list.visible_from(z));
        if next.as_ref().map(|v| v.centre) != p.visible.as_ref().map(|v| v.centre) {
            match &next {
                Some(v) => tracing::info!(
                    "pvs: player in unit {} ({} units resident)",
                    v.centre,
                    v.units.len()
                ),
                None => tracing::info!("pvs: player outside every zone, nothing is filtered"),
            }
        }
        p.visible = next;
    }

    /// Near and far plane of the camera `camera()` is using (depth of field needs them).
    fn camera_planes(&self) -> (f32, f32) {
        if self.fly.is_none() && self.chase {
            if let Some(d) = self.drop.as_ref() {
                return (d.cam_collision.near.max(0.05), self.orbit.far);
            }
        }
        match &self.fly {
            Some(_) => (0.3, self.cli.draw_distance * 2.0 + 200.0),
            None => (self.orbit.near, self.orbit.far),
        }
    }

    /// Queues the reflection cube map faces around the car (or the camera) for the next `render`: all six faces, or the
    /// frame's share of them. The console renders three faces a frame, alternating faces 0-2 and 3-5 (`--env-faces 3`,
    /// the default); one face a frame (`1`) cycles through all six. The faces see what is already loaded unless
    /// `deadline` is `None`.
    fn update_env_cube(&mut self, cam: Vec3, all: bool, deadline: Option<Instant>) {
        let centre = self
            .drop
            .as_ref()
            .map_or(cam, |c| c.render_pose().0 + Vec3::Y * 0.5);
        let per_frame = self.cli.env_faces.clamp(1, 6);
        let faces: Vec<usize> = if all || per_frame == 6 {
            (0..6).collect()
        } else {
            let first = self.env_face;
            self.env_face = (self.env_face + per_frame) % 6;
            (0..per_frame).map(|k| (first + k) % 6).collect()
        };
        for face in faces {
            let vp = renderer::lighting::env_face_view_proj(face, centre);
            let draws = self.collect(vp, centre, deadline, Collect::Env);
            if let Some(s) = &mut self.scene {
                s.queue_env_face(face, centre, draws);
            }
        }
    }

    /// What the camera asks of the post-fx: the crash replay's take (its depth of field and motion blur), nothing while
    /// the chase camera is in charge.
    fn camera_fx(&self) -> bp_camera::fx::CameraFx {
        let Some(d) = self.drop.as_ref() else {
            return Default::default();
        };
        d.takedown_out
            .map(|o| o.fx)
            .or_else(|| d.intro_out.map(|o| o.fx))
            .or_else(|| d.crash_out.map(|o| o.fx))
            .unwrap_or_default()
    }

    /// The post-fx choices: the camera's requests, which the command line's `--dof` and `--motion-blur` replace.
    fn post_settings(&self) -> renderer::postfx::PostSettings {
        let (near, far) = self.camera_planes();
        let fx = self.camera_fx();
        let band = |focal_planes: [f32; 4], amount: f32| renderer::postfx::DepthOfField {
            focal_planes,
            proj_near: near,
            proj_far: far,
            amount,
            blur_radius: renderer::postfx::DEFAULT_DOF_BLUR_RADIUS,
        };
        let dof = self
            .cli
            .dof
            .as_ref()
            .and_then(|d| <[f32; 4]>::try_from(d.as_slice()).ok())
            .map(|planes| band(planes, self.cli.dof_amount))
            .or_else(|| {
                fx.dof
                    .active()
                    .then(|| band(fx.dof.planes(), fx.dof.blurriness))
            });
        let motion_blur = self
            .cli
            .motion_blur
            .map(|a| renderer::postfx::MotionBlurSettings {
                cars: a,
                world: a,
                expensive: self.cli.motion_blur_hq,
            })
            .or_else(|| {
                fx.blur
                    .active
                    .then(|| renderer::postfx::MotionBlurSettings {
                        cars: fx.blur.cars,
                        world: fx.blur.world,
                        expensive: fx.blur.expensive,
                    })
            });
        renderer::postfx::PostSettings {
            vignette: !self.cli.no_vignette,
            tint3d: !self.cli.no_tint,
            contrast: self.cli.contrast,
            brightness: self.cli.brightness,
            dof,
            motion_blur,
            gui: self.pfx.as_ref().map(|p| p.layer()).unwrap_or_default(),
            breaker: self
                .drop
                .as_ref()
                .filter(|_| !self.cli.no_speedbreaker_look)
                .map_or_else(Default::default, |c| renderer::postfx::BreakerLook {
                    radial_blur: c.breaker_look.radial_blur(),
                    grade: if self.cli.speedbreaker_gc_look {
                        0.0
                    } else {
                        c.breaker_look.blend()
                    },
                }),
            rewind: {
                let v = self.rewind.visuals();
                renderer::postfx::RewindLook {
                    intensity: v.intensity,
                    phase: v.phase,
                    flash: v.flash,
                    speed: v.speed_norm,
                }
            },
        }
    }

    /// The active gameplay/crash camera pose currently rendered on screen (recorded into rewind snapshots).
    fn current_rendered_camera_pose(&self) -> Option<bp_camera::CameraPose> {
        self.presentation_pose
            .or_else(|| {
                self.drop
                    .as_ref()
                    .and_then(|d| d.takedown_out)
                    .map(|o| o.pose)
            })
            .or_else(|| self.drop.as_ref().and_then(|d| d.intro_out).map(|o| o.pose))
            .or_else(|| self.drop.as_ref().and_then(|d| d.crash_out).map(|o| o.pose))
            .or_else(|| {
                self.drop
                    .as_ref()
                    .and_then(|d| d.pursuit_out)
                    .map(|o| o.pose)
            })
            .or_else(|| self.drop.as_ref().and_then(|d| d.hit_traffic_pose))
            .or_else(|| self.drop.as_ref().and_then(|d| d.render_camera()))
    }

    /// Snapshot the full simulation & presentation state for time rewind.
    fn capture_rewind_frame(&self) -> Option<rewind::RewindFrame> {
        let car = self.drop.as_ref()?;
        let crashing = car.crash_timer > 0.0
            || car.sim.faithful().is_some_and(|c| c.crash.crashing);
        let max_deformation = car
            .deform
            .as_ref()
            .map_or(0.0, |d| d.max_displacement());
        let (detached_wheels, detached_parts, smashed_glass, cracked_glass) = car
            .deform
            .as_ref()
            .map_or((0, 0, 0, 0), |d| d.damage_counts());
        let upright = (car.sim.rot() * Vec3::Y).y > 0.65;
        let grounded = car
            .sim
            .faithful()
            .map_or(true, |c| c.susp.any_wheel_on_ground());
        let (skin_offsets, skin_scratch) = car.deform.as_ref().map_or_else(
            || (Vec::new(), Vec::new()),
            |d| {
                (
                    d.skin_offsets().into_iter().map(Vec3::from).collect(),
                    d.skin_scratch(),
                )
            },
        );
        let debris = car
            .debris
            .iter()
            .map(|d| rewind::RoadDebrisSnapshot {
                body: d.body.clone(),
                model: d.model,
                file: d.file,
                inverse: d.inverse,
                skin: d.skin.clone(),
                glass_mask: d.glass_mask,
                wheel: d.wheel,
            })
            .collect();
        let player = rewind::PlayerSnapshot {
            sim: car.sim.clone(),
            prev_pos: car.prev_pos,
            prev_rot: car.prev_rot,
            prev_wheels: car.prev_wheels,
            wheels: car.wheel_state(),
            deform: car.deform.clone(),
            skin_offsets,
            skin_scratch,
            glass_strength: car.glass_strength,
            frozen: car.frozen.clone(),
            vehicle_damage: car.vehicle_damage.clone(),
            crash_timer: car.crash_timer,
            crash_step: car.crash_step,
            speed_before_mph: car.speed_before_mph,
            time_in_air: car.time_in_air,
            air_spin: car.air_spin,
            seen_impact_step: car.seen_impact_step,
            meter: car.meter.clone(),
            boost_fx: car.boost_fx.clone(),
            stunts: car.stunts.clone(),
            boost_rotations: car.boost_rotations.clone(),
            speedbreaker: car.speedbreaker,
            lights_state: car.lights.as_ref().map(|l| l.state.clone()),
            brake_glow_heat: car.brake_glow.heat,
            drive_trail: car.drive_trail.clone(),
            reset_track: car.reset_track,
            under_section: car.under_section,
            debris,
            fx_prev: car.fx_prev,
            car_contact: car.car_contact,
            crash_other: car.crash_other,
            killer: car.killer,
        };
        let camera = rewind::CameraSnapshot {
            rendered_pose: self.current_rendered_camera_pose(),
            cam_pose: car.cam_pose,
            cam_prev: car.cam_prev,
            chase: car.camera.clone(),
            bumper: car.bumper.clone(),
            cycler: car.camera_cycler.clone(),
        };
        Some(rewind::RewindFrame {
            sim_step: car.sim.steps(),
            sim_time: car.skids.now(),
            crashing,
            max_deformation,
            detached_wheels,
            detached_parts,
            smashed_glass,
            cracked_glass,
            upright,
            grounded,
            player,
            camera,
            skids: car.skids.clone(),
            glass_debris: car.glass_debris.as_ref().map(|g| g.snapshot()),
            glass_fx: car.glass_fx.as_ref().map(|f| f.snapshot()),
            dust_fx: car.dust_fx.as_ref().map(|f| f.snapshot()),
            bounce_fx: car.bounce_fx.as_ref().map(|f| f.snapshot()),
            car_fx: car.car_fx.as_ref().map(|f| f.snapshot()),
            sparks: self.sparks.snapshot(),
            props: car
                .world_interactions
                .as_ref()
                .map(|w| w.props.snapshot()),
            traffic: self.traffic.as_ref().map(|t| t.snapshot()),
            world: self.runtime.clone(),
        })
    }

    /// Start Forza-style time rewind cleanly (clears held touch buttons and stops Burnout's Crash screen tint).
    fn trigger_rewind(&mut self) -> bool {
        if !self.rewind.trigger() {
            return false;
        }
        self.rewind_last_pair = None;
        self.touch.release_all();
        if let Some(p) = &mut self.pfx {
            p.stop_effect();
        }
        self.pfx_replaying = false;
        true
    }

    /// Replace or smoothly interpolate detached `RoadDebris` pieces while reusing matching GPU mesh handles
    /// and retiring obsolete ones so no GPU meshes leak during rewind.
    fn sync_rewind_debris(
        car: &mut DropCar,
        snap_a: Option<&[rewind::RoadDebrisSnapshot]>,
        snap_b: &[rewind::RoadDebrisSnapshot],
        alpha: f32,
    ) {
        let mut existing: Vec<RoadDebris> = car.debris.drain(..).collect();
        let mut rebuilt = std::collections::VecDeque::with_capacity(snap_b.len());
        for item_b in snap_b {
            let body = snap_a
                .and_then(|sa| {
                    sa.iter().find(|item_a| {
                        item_a.model == item_b.model
                            && item_a.file == item_b.file
                            && item_a.wheel == item_b.wheel
                    })
                })
                .map_or_else(
                    || item_b.body.clone(),
                    |item_a| rewind::blend_free_body(&item_a.body, &item_b.body, alpha),
                );
            let (reused_source, reused_meshes) = existing
                .iter()
                .position(|old| {
                    old.model == item_b.model
                        && old.file == item_b.file
                        && old.wheel == item_b.wheel
                })
                .map(|idx| {
                    let old = existing.swap_remove(idx);
                    (old.source, old.meshes)
                })
                .unwrap_or_else(|| (None, Vec::new()));
            rebuilt.push_back(RoadDebris {
                body,
                model: item_b.model,
                file: item_b.file,
                inverse: item_b.inverse,
                skin: item_b.skin.clone(),
                glass_mask: item_b.glass_mask,
                source: reused_source,
                meshes: reused_meshes,
                wheel: item_b.wheel,
            });
        }
        for unused in existing {
            car.retired_debris_meshes.extend(unused.meshes);
        }
        car.debris = rebuilt;
    }

    /// Advance an active rewind sequence for one rendered frame (`dt` real seconds) with zero
    /// per-frame `RewindFrame` cloning so bullet-time stays locked at native 60/120 fps on Android.
    fn step_rewind(&mut self, dt: f32) {
        match self.rewind.update(dt) {
            rewind::RewindStep::Inactive => {
                self.rewind_cam_pose = None;
                self.rewind_last_pair = None;
            }
            rewind::RewindStep::Scrub {
                lo,
                hi,
                alpha,
                camera_pose,
            } => {
                self.rewind_cam_pose = camera_pose;
                let t = alpha.clamp(0.0, 1.0);
                let pair_changed = self.rewind_last_pair != Some((lo, hi));
                self.rewind_last_pair = Some((lo, hi));

                let (Some(a), Some(b)) = (self.rewind.frame(lo), self.rewind.frame(hi)) else {
                    return;
                };
                if pair_changed {
                    self.runtime = b.world.clone();
                    self.runtime.clear_events();
                    let _ = self.runtime.drain_haptics();
                }
                self.sparks
                    .restore_interpolated(&a.sparks, &b.sparks, t, pair_changed);
                if let (Some(traffic), Some(ta), Some(tb)) =
                    (&mut self.traffic, &a.traffic, &b.traffic)
                {
                    traffic.restore_interpolated(ta, tb, t, pair_changed, &mut self.runtime);
                }
                if let Some(car) = &mut self.drop {
                    if pair_changed {
                        // Only clone heavy car/particle/skid structs when stepping into a new snapshot interval!
                        car.sim = b.player.sim.clone();
                        car.prev_pos = a.player.sim.pos();
                        car.prev_rot = a.player.sim.rot();
                        car.prev_wheels = a.player.wheels;
                        car.frozen = b.player.frozen.clone();
                        car.vehicle_damage = b.player.vehicle_damage.clone();
                        car.meter = b.player.meter.clone();
                        car.boost_fx = b.player.boost_fx.clone();
                        car.speedbreaker = b.player.speedbreaker;
                        if let (Some(lights), Some(ls)) =
                            (&mut car.lights, &b.player.lights_state)
                        {
                            lights.state = ls.clone();
                        }
                        car.skids = b.skids.clone();
                        car.skids.dirty = true;
                        if let (Some(f), Some(sf)) = (&mut car.glass_fx, &b.glass_fx) {
                            f.restore(sf);
                        }
                        if let (Some(f), Some(sf)) = (&mut car.dust_fx, &b.dust_fx) {
                            f.restore(sf);
                        }
                        if let (Some(f), Some(sf)) = (&mut car.bounce_fx, &b.bounce_fx) {
                            f.restore(sf);
                        }
                        if let (Some(f), Some(sf)) = (&mut car.car_fx, &b.car_fx) {
                            f.restore(sf);
                        }
                    }
                    // Every rendered frame: ultra-fast, smooth 60/120 fps interpolation!
                    car.alpha = t;
                    match (&a.player.deform, &b.player.deform) {
                        (Some(da), Some(db)) => {
                            let (blended_def, blended_glass) =
                                bp_deform::solve::DeformState::blend_for_rewind(
                                    da,
                                    db,
                                    t,
                                    a.player.glass_strength,
                                    b.player.glass_strength,
                                );
                            car.deform = Some(blended_def);
                            car.glass_strength = blended_glass;
                        }
                        _ => {
                            if pair_changed {
                                car.deform = b.player.deform.clone();
                            }
                            for i in 0..8 {
                                car.glass_strength[i] = a.player.glass_strength[i]
                                    + (b.player.glass_strength[i] - a.player.glass_strength[i]) * t;
                            }
                        }
                    }
                    car.prev_skin = None;
                    let blended_timer = a.player.crash_timer
                        + (b.player.crash_timer - a.player.crash_timer) * t;
                    car.crash_timer = if (a.player.crash_timer > 0.0 || b.player.crash_timer > 0.0)
                        && t > 0.03
                    {
                        blended_timer.max(0.05)
                    } else {
                        blended_timer
                    };
                    car.deform_dirty = true;
                    car.deform_uploaded = None;
                    for i in 0..4 {
                        car.brake_glow.heat[i] = a.player.brake_glow_heat[i]
                            + (b.player.brake_glow_heat[i] - a.player.brake_glow_heat[i]) * t;
                    }
                    if let (Some(gd), Some(ga), Some(gb)) =
                        (&mut car.glass_debris, &a.glass_debris, &b.glass_debris)
                    {
                        gd.restore_interpolated(ga, gb, t);
                    }
                    if let (Some(wi), Some(pa), Some(pb)) =
                        (&mut car.world_interactions, &a.props, &b.props)
                    {
                        wi.props.restore_interpolated(pa, pb, t);
                    }
                    Self::sync_rewind_debris(
                        car,
                        Some(&a.player.debris),
                        &b.player.debris,
                        t,
                    );
                    car.fx.clear();
                    car.speedbreaker_cues.clear();
                    car.crash_out = None;
                    car.takedown_out = None;
                    car.hit_traffic_pose = None;
                    car.pursuit_out = None;
                    self.orbit.center = car.render_pose().0 + Vec3::Y * 0.8;
                }
                let audio_state = self.rewind.take_audio_state();
                if let Some(audio) = &mut self.audio {
                    audio.set_rewind(audio_state);
                }
            }
            rewind::RewindStep::Finished {
                target_idx,
                camera_pose,
            } => {
                self.rewind_cam_pose = None;
                self.rewind_last_pair = None;
                let Some(target) = self.rewind.finish_at(target_idx) else {
                    return;
                };
                let cam = camera_pose;
                self.presentation.reset();
                self.presentation_pose = None;
                self.pending_reset_effect = false;
                self.was_crashing = false;
                self.runtime = target.world;
                self.runtime.clear_events();
                let _ = self.runtime.drain_haptics();
                self.sparks.restore(&target.sparks);
                if let (Some(traffic), Some(ts)) = (&mut self.traffic, &target.traffic) {
                    traffic.restore(ts, &mut self.runtime);
                }
                if let Some(car) = &mut self.drop {
                    car.sim = target.player.sim;
                    car.sim.clear_crashed();
                    // Ensure the restored pre-crash vehicle has zero stale crash flag or impact artifacts.
                    if let Some(faithful) = car.sim.faithful_mut() {
                        if !target.crashing {
                            faithful.clear_crashing();
                        }
                        faithful.aftertouch = None;
                    }
                    car.prev_pos = target.player.prev_pos;
                    car.prev_rot = target.player.prev_rot;
                    car.prev_wheels = target.player.prev_wheels;
                    car.alpha = 1.0;
                    car.deform = target.player.deform;
                    car.prev_skin = None;
                    car.glass_strength = target.player.glass_strength;
                    car.frozen = target.player.frozen;
                    car.vehicle_damage = target.player.vehicle_damage;
                    car.crash_timer = target.player.crash_timer;
                    car.crash_step = target.player.crash_step;
                    car.speed_before_mph = target.player.speed_before_mph;
                    car.time_in_air = target.player.time_in_air;
                    car.air_spin = target.player.air_spin;
                    car.seen_impact_step = target.player.seen_impact_step;
                    car.meter = target.player.meter;
                    car.boost_fx = target.player.boost_fx;
                    car.stunts = target.player.stunts;
                    car.boost_rotations = target.player.boost_rotations;
                    car.speedbreaker = target.player.speedbreaker;
                    car.breaker_look = Default::default();
                    car.breaker_filter = Default::default();
                    car.speedbreaker_cues.clear();
                    if let (Some(lights), Some(ls)) = (&mut car.lights, target.player.lights_state)
                    {
                        lights.state = ls;
                    }
                    car.brake_glow.heat = target.player.brake_glow_heat;
                    car.drive_trail = target.player.drive_trail;
                    car.reset_track = target.player.reset_track;
                    car.under_section = target.player.under_section;
                    car.fx_prev = target.player.fx_prev;
                    car.car_contact = target.player.car_contact;
                    car.crash_other = target.player.crash_other;
                    car.killer = target.player.killer;
                    car.pending_hit = None;
                    car.pending_hook = None;
                    car.crash_out = None;
                    car.takedown_out = None;
                    car.hit_traffic_pose = None;
                    car.pursuit_out = None;
                    car.sim_scale = 1.0;
                    car.reset_teleported = false;
                    if let Some(dir) = &mut car.crash_dir {
                        dir.reset();
                    }
                    car.camera = target.camera.chase;
                    car.bumper = target.camera.bumper;
                    car.camera_cycler = target.camera.cycler;
                    car.cam_pose = target.camera.cam_pose.or(cam);
                    car.cam_prev = car.cam_pose;
                    car.skids = target.skids;
                    car.skids.dirty = true;
                    if let (Some(gd), Some(gs)) = (&mut car.glass_debris, &target.glass_debris) {
                        gd.restore(gs);
                    }
                    if let (Some(f), Some(sf)) = (&mut car.glass_fx, &target.glass_fx) {
                        f.restore(sf);
                    }
                    if let (Some(f), Some(sf)) = (&mut car.dust_fx, &target.dust_fx) {
                        f.restore(sf);
                    }
                    if let (Some(f), Some(sf)) = (&mut car.bounce_fx, &target.bounce_fx) {
                        f.restore(sf);
                    }
                    if let (Some(f), Some(sf)) = (&mut car.car_fx, &target.car_fx) {
                        f.restore(sf);
                    }
                    if let (Some(wi), Some(ps)) = (&mut car.world_interactions, &target.props) {
                        wi.props.restore(ps);
                    }
                    Self::sync_rewind_debris(car, None, &target.player.debris, 1.0);
                    car.fx.clear();
                    car.deform_dirty = true;
                    car.deform_uploaded = None;
                    car.clock = platform::clock::FixedClock::new(SIM_HZ);
                    self.orbit.center = car.sim.pos() + Vec3::Y * 0.8;
                }
                if let Some(p) = &mut self.pfx {
                    p.stop_effect();
                }
                self.pfx_replaying = false;
                self.pfx_shot = None;
                let audio_state = self.rewind.take_audio_state();
                if let Some(audio) = &mut self.audio {
                    audio.finish_rewind();
                    audio.set_rewind(audio_state);
                }
            }
        }
    }

    /// Runs the screen effects one frame: the crash replay starts the Crash effect and stops it when the picture
    /// goes back to the chase camera, a camera's own post-fx id starts its hook, then the hooks advance by `dt`.
    fn consume_collision_events(&mut self, dt: f32) {
        for event in self.runtime.events() {
            if !collision_feedback::recent(event, self.runtime.tick()) {
                continue;
            }
            // the authored takedown shots replace the host's placeholder moment when the camera bundle is present
            self.presentation.ice_takedown =
                self.drop.as_ref().is_some_and(|d| d.takedown_dir.is_some());
            if let (
                bp_runtime::Event::Takedown(c) | bp_runtime::Event::TrafficTakedown(c),
                Some(car),
            ) = (&event.event, self.drop.as_mut())
            {
                // ProcessTakedownEvent starts the camera only offline, outside soft-takedown modes
                // a cop taken out gets MW's HUD message, not the takedown cam (the user's call)
                let cop = self
                    .traffic
                    .as_ref()
                    .is_some_and(|t| t.is_police_entity(bp_runtime::EntityId::from_word(c.victim)));
                if cop {
                    car.cop_takedown_tick = Some(event.tick);
                }
                if !cop
                    && c.attacker == bp_runtime::PLAYER.word()
                    && c.victim != bp_runtime::PLAYER.word()
                    && c.dispatch.is_none_or(|d| d.takedown_camera)
                {
                    let victim = bp_runtime::EntityId::from_word(c.victim);
                    if let Some(v) = self.runtime.get(victim) {
                        car.begin_takedown_cam(
                            victim,
                            v.position,
                            c.dispatch
                                .map(|d| d.kind == bp_runtime::TakedownKind::Revenge),
                            c.dispatch.is_some_and(|d| d.shutdown),
                        );
                    }
                }
            }
            if let (bp_runtime::Event::RivalShutdown { victim, .. }, Some(car)) =
                (&event.event, self.drop.as_mut())
            {
                if !car.shutdown_pending.iter().any(|(v, _)| v == victim) {
                    car.shutdown_pending.push((*victim, event.tick));
                }
            }
            if let (
                bp_runtime::Event::Takedown(c) | bp_runtime::Event::TrafficTakedown(c),
                Some(car),
            ) = (&event.event, self.drop.as_mut())
            {
                if c.victim == bp_runtime::PLAYER.word() {
                    let attacker = bp_runtime::EntityId::from_word(c.attacker);
                    car.killer = Some(attacker);
                    if !car.revenge_from.contains(&attacker) {
                        car.revenge_from.push(attacker);
                    }
                }
            }
            // HUD takedown sting for the player's takedowns; repeats inside the 12-tick `recent` window are dropped by
            // the HUD retrigger rule (0.5 s, same message).
            if let bp_runtime::Event::Takedown(c) | bp_runtime::Event::TrafficTakedown(c) =
                &event.event
            {
                if let (attacker, Some(d)) = (c.attacker, c.dispatch) {
                    let cop = self.traffic.as_ref().is_some_and(|t| {
                        t.is_police_entity(bp_runtime::EntityId::from_word(c.victim))
                    });
                    if attacker == bp_runtime::PLAYER.word() && !cop {
                        if let Some(audio) = &mut self.audio {
                            audio.on_takedown(d);
                        }
                    }
                }
            }
            if let (bp_runtime::Event::VehicleCollision(r), Some(car)) =
                (&event.event, self.drop.as_mut())
            {
                use vehicle_sim::collision_result::CollisionCategory;
                let player = bp_runtime::PLAYER.word();
                let other = if r.a == player {
                    r.b
                } else if r.b == Some(player) {
                    Some(r.a)
                } else {
                    None
                };
                if let (CollisionCategory::Vehicle, Some(other)) = (r.category, other) {
                    car.car_contact = Some((bp_runtime::EntityId::from_word(other), event.tick));
                }
            }
            self.presentation.on_event(&event.event, &self.runtime);
            self.pending_reset_effect |= matches!(event.event, bp_runtime::Event::CarReset { .. });
            // World and detachment sounds already use the detailed material-aware adapters.
            let dynamic = matches!(&event.event, bp_runtime::Event::VehicleCollision(r) if r.category != vehicle_sim::collision_result::CollisionCategory::World)
                || matches!(
                    &event.event,
                    bp_runtime::Event::Prop(bp_runtime::props::PropEvent::Hit { .. })
                );
            if dynamic {
                let feedback = collision_feedback::CollisionFeedback::consume(event);
                if let (Some(audio), Some(input)) = (&mut self.audio, feedback.audio) {
                    audio.collision(input);
                }
                // against another car the console throws the vehicle-vehicle grinding sparks (the other car's velocity stands in
                // at half the player's against traffic)
                if let (Some((point, _, _)), Some(car)) = (feedback.spark, self.drop.as_ref()) {
                    let v = car.sim.lin_vel();
                    self.sparks
                        .vehicle_grinding(1.0 / 60.0, point, v, v * 0.5, point.y - 0.3);
                }
            }
        }
        self.runtime.clear_events();
        // EndTakedownCamera (BrnTakedownManager.cpp:463-480): with no game mode, the shut-down rival is removed
        // (ShutdownFinished -> RemoveRaceCar) when the takedown cam lets go. Without a camera the host waits the
        // classic camera time (HOST VALUE).
        if let (Some(car), Some(traffic)) = (self.drop.as_mut(), self.traffic.as_mut()) {
            let tick = self.runtime.tick();
            let cam_busy = car.takedown_dir.as_ref().is_some_and(|d| d.is_active());
            let wait = (bp_camera::takedown::NORMAL_CAMERA_TIME * SIM_HZ as f32) as u64;
            let runtime = &mut self.runtime;
            car.shutdown_pending.retain(|&(victim, at)| {
                if cam_busy || tick.saturating_sub(at) < wait {
                    return true;
                }
                if traffic.remove_race_car(victim, runtime) {
                    tracing::info!("shutdown: rival {victim:?} removed from free burn");
                }
                false
            });
        }
        if let Some(base) = self.drop.as_ref().and_then(|d| {
            d.takedown_out
                .map(|o| o.pose)
                .or_else(|| d.intro_out.map(|o| o.pose))
                .or_else(|| d.crash_out.map(|o| o.pose))
                .or_else(|| d.pursuit_out.map(|o| o.pose))
                .or(d.hit_traffic_pose)
                .or_else(|| d.render_camera())
        }) {
            self.presentation_pose = Some(self.presentation.update(dt, &self.runtime, base));
        } else {
            self.presentation_pose = None;
        }
    }

    fn drive_pfx(&mut self, dt: f32) {
        if self.rewind.is_active() {
            if let Some(p) = self.pfx.as_mut() {
                p.update(dt);
            }
            return;
        }
        self.consume_collision_events(0.0);
        let reset = std::mem::take(&mut self.pending_reset_effect);
        let Some(p) = self.pfx.as_mut() else { return };
        if let Some(car) = self.drop.as_mut().filter(|_| !self.cli.no_pfx) {
            let replaying = car.crash_dir.as_ref().is_some_and(|d| d.is_replaying());
            if replaying {
                p.ensure_effect("Crash", 1.0);
            } else if self.pfx_replaying {
                p.stop_effect();
            }
            self.pfx_replaying = replaying;
            if reset {
                p.ensure_effect("Car_Reset", 1.0);
            }
            if let Some(name) = car.pending_hook.take() {
                p.ensure_effect(name, 1.0);
            }
            let shot = car
                .crash_dir
                .as_ref()
                .and_then(|d| d.current_shot())
                .map(|(_, i, g)| (i, g));
            let new_camera = shot != self.pfx_shot;
            self.pfx_shot = shot;
            if let Some(o) = car.crash_out.filter(|_| replaying) {
                p.camera_hook(o.fx.hook, new_camera);
            }
        }
        p.update(dt);
    }

    /// Uploads the colour cube a hook tints with (its cube blended over the environment's) when the blend changes.
    fn apply_hook_cube(&mut self) {
        let (Some(p), Some(scene), Some(r)) = (&self.pfx, &mut self.scene, &self.renderer) else {
            return;
        };
        let want = p.tint3d().map(|(c, w)| (c, (w * 256.0).round() as u32));
        let key = want.map(|(c, w)| (c.n, w));
        if key == self.cube_state {
            return;
        }
        let had_hook_cube = self.cube_state.is_some();
        self.cube_state = key;
        match want {
            Some((c, w)) => {
                let base = match &self.base_cube {
                    Some((n, rgb)) if *n == c.n => bp_pfx::Cube {
                        n: *n,
                        rgb: rgb.clone(),
                    },
                    _ => pfx::identity_cube(c.n),
                };
                if let Some(b) = bp_pfx::blend_cubes(&base, c, w as f32 / 256.0) {
                    scene.set_colour_cube(r, b.n, &b.rgb);
                }
            }
            None if had_hook_cube => {
                if let Some((n, rgb)) = &self.base_cube {
                    scene.set_colour_cube(r, *n, rgb);
                } else if let Some(c) = p.any_cube() {
                    let id = pfx::identity_cube(c.n);
                    scene.set_colour_cube(r, id.n, &id.rgb);
                }
            }
            None => {}
        }
    }

    /// The player's car as (mesh, instances) for the motion-blur mask.
    fn car_draws(&mut self) -> DrawList {
        let mut b = DrawListBuilder::default();
        if let (Some(car), Some(r), Some(scene)) = (&self.drop, &self.renderer, &mut self.scene) {
            for (part_index, p) in car.placed().into_iter().enumerate() {
                if let Some(g) = self.streamer.get(r, scene, p.model, p.file, 0, None) {
                    for (mi, &m) in g.meshes.iter().enumerate() {
                        if part_index < car.body.len()
                            && car.hide_body_mesh(part_index, mi, g.mesh_flags[mi])
                        {
                            continue;
                        }
                        b.push(m, p.matrix.to_cols_array());
                    }
                }
            }
        }
        b.finish()
    }

    /// Lights the scene with the keyframe the timeline blends at `--tod`; falls back to the built-in midday keyframe.
    fn apply_environment(&self, scene: &mut Scene, r: &Renderer) {
        let tod = environment::parse_time_of_day(&self.cli.tod)
            .unwrap_or(renderer::lighting::DEFAULT_TIME_OF_DAY);
        if self.cli.no_env {
            scene.set_environment(renderer::lighting::default_keyframe(), tod);
            return;
        }
        let root = install::detect(self.cli.game_dir.as_deref());
        if let Some((n, rgb)) = root
            .as_ref()
            .and_then(|root| environment::load_colour_cube(root, &self.cli.env))
        {
            tracing::info!("colour cube {}^3 for {}", n, self.cli.env);
            scene.set_colour_cube(r, n, &rgb);
        }
        let loaded = root
            .context("no install")
            .and_then(|root| environment::load(&root, &self.cli.env));
        match loaded {
            Ok(timeline) => {
                tracing::info!(
                    "environment {} at {:.0} s ({} keyframes)",
                    self.cli.env,
                    tod,
                    timeline.frames.len()
                );
                let kf = timeline.at(tod);
                tracing::info!("keyframe vignette {:?} bloom {:?}", kf.vignette, kf.bloom);
                scene.set_environment(kf, tod);
            }
            Err(e) => {
                tracing::warn!(
                    "environment {}: {e:#}; using the built-in midday keyframe",
                    self.cli.env
                );
                scene.set_environment(renderer::lighting::default_keyframe(), tod);
            }
        }
    }

    fn camera(&self, aspect: f32) -> (Mat4, Vec3) {
        if self.cli.aster_render_tour {
            if let Content::Authored(world) = &self.content {
                let (eye, target) = world.tour_camera(self.started.elapsed().as_secs_f32());
                let view = Mat4::look_at_rh(eye, target, Vec3::Y);
                return (
                    Mat4::perspective_rh(
                        65.0_f32.to_radians(),
                        aspect,
                        0.25,
                        self.cli.draw_distance * 2.0 + 200.0,
                    ) * view,
                    eye,
                );
            }
        }
        if self.fly.is_none() && self.chase {
            // While Forza-style time rewind is active, its smooth cinematic camera takes priority.
            if let Some(pose) = self.rewind_cam_pose {
                let eye = pose.frame.t;
                let view = Mat4::look_to_rh(eye, pose.frame.z(), pose.frame.y());
                let vfov = 2.0 * ((pose.fov_deg.to_radians() * 0.5).tan() / aspect).atan();
                let near = self
                    .drop
                    .as_ref()
                    .map_or(self.orbit.near, |d| d.cam_collision.near)
                    .max(0.05);
                return (
                    Mat4::perspective_rh(vfov, aspect, near, self.orbit.far) * view,
                    eye,
                );
            }
            // the presentation pose is built on top of whichever camera is in charge (takedown, intro, crash, hit-traffic)
            let replay = self
                .presentation_pose
                .or_else(|| {
                    self.drop
                        .as_ref()
                        .and_then(|d| d.takedown_out)
                        .map(|o| o.pose)
                })
                .or_else(|| self.drop.as_ref().and_then(|d| d.intro_out).map(|o| o.pose))
                .or_else(|| self.drop.as_ref().and_then(|d| d.crash_out).map(|o| o.pose))
                .or_else(|| {
                    self.drop
                        .as_ref()
                        .and_then(|d| d.pursuit_out)
                        .map(|o| o.pose)
                })
                .or_else(|| self.drop.as_ref().and_then(|d| d.hit_traffic_pose));
            if let Some(pose) =
                replay.or_else(|| self.drop.as_ref().and_then(|d| d.render_camera()))
            {
                let eye = pose.frame.t;
                let view = Mat4::look_to_rh(eye, pose.frame.z(), pose.frame.y());
                // the authored field of view is horizontal
                let vfov = 2.0 * ((pose.fov_deg.to_radians() * 0.5).tan() / aspect).atan();
                let near = self
                    .drop
                    .as_ref()
                    .map_or(self.orbit.near, |d| d.cam_collision.near)
                    .max(0.05);
                return (
                    Mat4::perspective_rh(vfov, aspect, near, self.orbit.far) * view,
                    eye,
                );
            }
        }
        match &self.fly {
            Some(f) => (
                f.view_proj(aspect, self.cli.draw_distance * 2.0 + 200.0),
                f.eye,
            ),
            None => (self.orbit.view_proj(aspect), self.orbit.eye()),
        }
    }

    /// Skin the car's body meshes with the current deformation and upload them.
    fn upload_deformation(&mut self) {
        let (Some(r), Some(scene), Some(car)) = (&self.renderer, &mut self.scene, &mut self.drop)
        else {
            return;
        };
        let Some(def) = &mut car.deform else { return };
        if !car.parts_configured {
            // the part model needs each panel's placement and box, which come from its loaded mesh
            let mut geometry: Vec<Option<bp_deform::parts::PartGeometry>> =
                vec![None; def.spec.parts.len()];
            let mut all = true;
            for (k, p) in car.body.iter().enumerate() {
                let Some(ip) = car.ik_of_mesh.get(k).copied().flatten() else {
                    continue;
                };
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
                geometry[ip] = Some(bp_deform::parts::PartGeometry {
                    placement: p.matrix,
                    bounds: (lo.x <= hi.x).then_some((lo, hi)),
                });
            }
            if all {
                def.configure_parts(geometry, car.model_offset);
                car.parts_configured = true;
                // match each glass pane with the window mesh nearest to it (same place, same facing)
                for pi in 0..def.spec.glass.len() {
                    let centre = def.glass_centre(pi);
                    let pn = Vec3::from(def.spec.glass[pi].normal);
                    let mut best: Option<(f32, (usize, usize))> = None;
                    for (k, p) in car.body.iter().enumerate() {
                        let Some(g) = self.streamer.get(r, scene, p.model, p.file, self.lod, None)
                        else {
                            continue;
                        };
                        for (mi, src) in g.skins.iter().enumerate() {
                            let Some(src) = src else { continue };
                            if !src.is_glass
                                || src.vertices.is_empty()
                                || car.glass_of.contains_key(&(k, mi))
                            {
                                continue;
                            }
                            let n = src.vertices.len() as f32;
                            let c = src
                                .vertices
                                .iter()
                                .fold(Vec3::ZERO, |a, v| a + Vec3::from(v.pos))
                                / n;
                            let nrm = src
                                .vertices
                                .iter()
                                .fold(Vec3::ZERO, |a, v| a + Vec3::from(v.nrm))
                                .normalize_or_zero();
                            let (lo, hi) = src.vertices.iter().fold(
                                (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN)),
                                |(l, h), v| (l.min(Vec3::from(v.pos)), h.max(Vec3::from(v.pos))),
                            );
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
                        tracing::info!(
                            "glass pane {pi} -> body part {} mesh {} (score {score:.2})",
                            key.0,
                            key.1
                        );
                        car.glass_of.insert(key, pi);
                    }
                }
            }
        }
        let rewinding = self.rewind.is_active();
        let displaced = def.max_displacement() > 1e-4 || def.max_scratch() > 1e-4;
        if std::env::var_os("BP_CRASH_LOG").is_some() && displaced != car.deform_dirty {
            tracing::info!(
                "deformation drawn: {displaced} (max displacement {:.5}, max scratch {:.5})",
                def.max_displacement(),
                def.max_scratch()
            );
        }
        if !displaced && !car.deform_dirty && !rewinding {
            return;
        }
        car.deform_dirty = displaced || rewinding;
        let mut live: Vec<Vec3> = def.skin_offsets().into_iter().map(Vec3::from).collect();
        let mut live_scratch = def.skin_scratch();
        // between two physics ticks the dent runs from the last tick's state to the current one
        if let Some((po, ps)) = &car.prev_skin {
            let a = car.alpha.clamp(0.0, 1.0);
            if po.len() == live.len() {
                for (l, p) in live.iter_mut().zip(po) {
                    *l = p.lerp(*l, a);
                }
            }
            if ps.len() == live_scratch.len() {
                for (l, p) in live_scratch.iter_mut().zip(ps) {
                    *l = p + (*l - p) * a;
                }
            }
        }
        // A dented car at rest shows the same deformation frame after frame: once a state has been written in full
        // (every mesh loaded, every damaged pipeline built) it is not written again. Before this the body's CPU-deformed
        // meshes were rewritten every frame for the rest of the drive (about 10 MB a frame on CARBB1GT).
        let key = {
            use std::hash::{Hash, Hasher};
            let mut h = std::collections::hash_map::DefaultHasher::new();
            live.iter().for_each(|o| o.to_array().map(f32::to_bits).hash(&mut h));
            live_scratch.iter().for_each(|s| s.to_bits().hash(&mut h));
            car.glass_strength.map(f32::to_bits).hash(&mut h);
            for pane in 0..def.spec.glass.len() {
                (def.glass_state(pane) as u8).hash(&mut h);
                def.glass_crack_amount(pane).to_bits().hash(&mut h);
                def.glass_corners(pane).map(|c| c.map(|v| v.to_array().map(f32::to_bits))).hash(&mut h);
            }
            car.frozen.len().hash(&mut h);
            // the meshes themselves: a model the streamer dropped and loaded again starts undeformed
            for p in &car.body {
                match self.streamer.get(r, scene, p.model, p.file, self.lod, None) {
                    Some(g) => g.meshes.hash(&mut h),
                    None => usize::MAX.hash(&mut h),
                }
            }
            h.finish()
        };
        if car.deform_uploaded == Some(key) {
            return;
        }
        let mut settled = true;
        for (k, p) in car.body.iter().enumerate() {
            let Some(g) = self.streamer.get(r, scene, p.model, p.file, self.lod, None) else {
                settled = false;
                continue;
            };
            let ik = car.ik_of_mesh.get(k).copied().flatten();
            let (offsets, scratch) = match ik {
                Some(ip) if def.part_state(ip) == bp_deform::parts::PartState::Detached => {
                    let f = car
                        .frozen
                        .entry(ip)
                        .or_insert_with(|| (live.clone(), live_scratch.clone()));
                    (&f.0, &f.1)
                }
                _ => (&live, &live_scratch),
            };
            let inv = glam::Mat3::from_mat4(p.matrix).inverse();
            for (mi, (mesh, src)) in g.meshes.iter().zip(&g.skins).enumerate() {
                let Some(src) = src else { continue };
                let glass = car.glass_of.get(&(k, mi)).map(|&pi| def.glass_state(pi));
                if src.skin.is_empty() && glass.is_none() {
                    continue;
                }
                // Meshes the retail damage shader deforms get their offsets (in the mesh's own space) as `g_verletOffsets`
                // and are drawn with the `Damaged` technique while displaced, in the shadow passes too; nothing more is
                // needed for them. Everything else (window glass, cars without the retail shaders) is deformed here, on the CPU.
                let gpu = scene.mesh_has_gpu_damage(*mesh);
                if gpu {
                    let rows: Vec<[f32; 4]> = offsets
                        .iter()
                        .enumerate()
                        .map(|(k, o)| {
                            let d = inv * *o;
                            [d.x, d.y, d.z, scratch.get(k).copied().unwrap_or(0.0)]
                        })
                        .collect();
                    let active = glass.is_none()
                        && (offsets.iter().any(|o| o.length_squared() > 1e-8)
                            || scratch.iter().any(|&s| s > 1e-4));
                    scene.set_mesh_damage(r, *mesh, &rows, active);
                    // the damaged pipeline is still building: write again next frame
                    settled &= !active || scene.mesh_damaged(*mesh);
                    if glass.is_none() {
                        continue;
                    }
                }
                if let Some(&pane) = car.glass_of.get(&(k, mi)) {
                    if pane < 8 {
                        let strength = &mut car.glass_strength[pane];
                        if glass == Some(bp_deform::parts::GlassState::Intact) {
                            *strength = 0.0;
                        } else if !rewinding {
                            *strength = strength.max(def.glass_crack_amount(pane));
                        }
                        if let Some(corners) = def.glass_corners(pane) {
                            scene.set_glass_fracture(
                                r,
                                *mesh,
                                &glass::fracture_constants(*strength, pane, corners),
                            );
                        }
                    }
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
                        let c = verts.iter().fold(Vec3::ZERO, |a, v| a + Vec3::from(v.pos))
                            / verts.len().max(1) as f32;
                        verts.iter_mut().for_each(|v| v.pos = c.to_array());
                    }
                    Some(bp_deform::parts::GlassState::Cracked)
                        if car
                            .fractured_glass
                            .iter()
                            .any(|(pane, _, _)| Some(pane) == car.glass_of.get(&(k, mi))) =>
                    {
                        // The separate source model supplies the correct crack UVs; hide the intact layer beneath it.
                        let c = verts.iter().fold(Vec3::ZERO, |a, v| a + Vec3::from(v.pos))
                            / verts.len().max(1) as f32;
                        for v in &mut verts {
                            v.pos = c.to_array();
                        }
                    }
                    Some(bp_deform::parts::GlassState::Cracked) => {
                        let strength = def.glass_crack_amount(car.glass_of[&(k, mi)]);
                        // Only the built-in fallback needs a tint; the original shader draws the crack map.
                        if g.data.get(mi).is_some_and(|d| d.technique.is_some()) {
                            scene.update_mesh_vertices(r, *mesh, &verts);
                            continue;
                        }
                        for v in &mut verts {
                            v.color = [0, 1, 2, 3].map(|i| {
                                if i == 3 {
                                    255
                                } else {
                                    (v.color[i] as f32 * (1.0 - strength)
                                        + [165.0, 170.0, 180.0][i] * strength)
                                        as u8
                                }
                            });
                        }
                    }
                    _ => {}
                }
                scene.update_mesh_vertices(r, *mesh, &verts);
            }
        }
        // The fractured pane's own vertex stream carries the UV1 layout the Damaged glass shader samples.
        for (pane, _parent, glass) in &car.fractured_glass {
            if def.glass_state(*pane) != bp_deform::parts::GlassState::Cracked {
                continue;
            }
            let Some(g) = self
                .streamer
                .get(r, scene, glass.model, glass.file, 0, None)
            else {
                settled = false;
                continue;
            };
            let inv = glam::Mat3::from_mat4(glass.matrix).inverse();
            let Some(corners) = def.glass_corners(*pane) else {
                continue;
            };
            let values = glass::fracture_constants(car.glass_strength[*pane], *pane, corners);
            for (mesh, source) in g.meshes.iter().zip(&g.skins) {
                let Some(source) = source else { continue };
                let mut verts = source.vertices.clone();
                for (v, skin) in verts.iter_mut().zip(&source.skin) {
                    let offset = skin
                        .index
                        .iter()
                        .zip(skin.weights())
                        .fold(Vec3::ZERO, |a, (&i, w)| {
                            a + live.get(i as usize).copied().unwrap_or_default() * w
                        });
                    v.pos = (Vec3::from(v.pos) + inv * offset).to_array();
                }
                scene.update_mesh_vertices(r, *mesh, &verts);
                scene.set_glass_fracture(r, *mesh, &values);
            }
        }
        car.deform_uploaded = settled.then_some(key);
    }

    /// Work out what to draw this frame, loading models within `deadline`.
    /// `Collect::Main` gathers the camera's view and, in the same walk over the world, the shadow casters of each
    /// cascade (the world, traffic, debris and the car; not the base ground, the collision overlay, tyre marks,
    /// particles or sparks), which it hands to the scene. `Collect::Env` gathers a face of the reflection cube (the
    /// world only, to a shorter distance).
    fn collect(
        &mut self,
        vp: Mat4,
        cam: Vec3,
        deadline: Option<Instant>,
        kind: Collect,
    ) -> DrawList {
        let main = kind == Collect::Main;
        let env = kind == Collect::Env;
        let max_dist = if env {
            self.cli.draw_distance.min(ENV_DRAW_DISTANCE)
        } else {
            self.cli.draw_distance
        };
        self.refresh_pvs(cam, kind);
        if main {
            if let Some(traffic) = &mut self.traffic {
                let t = Instant::now();
                let centre = self.drop.as_ref().map_or(cam, |car| car.render_pose().0);
                traffic.render_alpha = self.drop.as_ref().map_or(1.0, |car| car.alpha);
                let result = traffic
                    .advance_to_tick(&mut self.runtime)
                    .and_then(|_| traffic.refresh(self.inst, centre, &mut self.runtime));
                self.prof.add(PROF_TRAFFIC, t.elapsed().as_secs_f64() * 1e3);
                if let Err(error) = result {
                    self.error = Some(error);
                    return DrawList::default();
                }
            }
        }
        let dbg = collect_debug();
        let (min_size, min_shadow_size) = match kind {
            Collect::Main => (self.cli.min_size, self.cli.min_shadow_size),
            Collect::Env => (self.cli.min_env_size, 0.0),
        };
        let visible = self.pvs.as_ref().and_then(|p| p.visible.as_ref());
        let (Some(r), Some(scene)) = (&self.renderer, &mut self.scene) else {
            return DrawList::default();
        };
        if main {
            if let Some(car) = &mut self.drop {
                if let Some(colours) = car
                    .world_interactions
                    .as_mut()
                    .and_then(|systems| systems.pending_paint.take())
                {
                    let models = car.body.iter().map(|p| p.model).collect();
                    self.streamer.repaint(r, scene, &models, colours);
                    car.deform_dirty = true;
                    car.deform_uploaded = None;
                }
            }
        }
        if main {
            // what the loader thread has finished since last frame becomes resident first
            self.streamer.receive(r, scene, UPLOAD_BUDGET);
        }
        let planes = frustum(vp);
        // the shadow cascades the scene will fit to this camera (`Scene::draw` fits the same ones)
        let cascade_planes: Option<[[Vec4; 6]; 3]> = main.then(|| {
            let c = renderer::lighting::fit_cascades(vp, cam, scene.key_light_direction());
            let keep = self.cli.shadow_cascades.clamp(1, 3);
            // a cascade left out gets planes nothing is inside of, so no list collects casters for it
            std::array::from_fn(|i| {
                if i < keep {
                    frustum(c[i].view_proj)
                } else {
                    [Vec4::new(0.0, 0.0, 0.0, -1.0e9); 6]
                }
            })
        });
        // models only a shadow needs are drawn when loaded but not loaded for it (except with no deadline at all)
        let shadow_deadline = deadline.map(|_| Instant::now());
        let mut b = std::mem::take(&mut self.builders);
        let overlay_only = self.overlay.enabled && self.overlay.only;
        match &mut self.content {
            _ if overlay_only => {}
            Content::Vehicle(parts) => {
                for p in parts {
                    if let Some(g) = self
                        .streamer
                        .get(r, scene, p.model, p.file, self.lod, deadline)
                    {
                        for &m in &g.meshes {
                            b.main.push(m, p.matrix.to_cols_array());
                        }
                    }
                }
            }
            Content::Authored(world) => {
                world.collect(
                    r,
                    scene,
                    cam,
                    max_dist,
                    &planes,
                    cascade_planes.as_ref(),
                    &mut b,
                    main,
                    deadline.is_none(),
                );
            }
            Content::World(world) => {
                let key = (
                    [cam.x.to_bits(), cam.y.to_bits(), cam.z.to_bits()],
                    max_dist.to_bits(),
                );
                if self.candidates.key != Some(key) {
                    let ids = &mut self.candidates.ids;
                    ids.clear();
                    // Query a little beyond the draw distance: big models start outside it.
                    world.query(cam.x, cam.z, max_dist + 250.0, ids);
                    // Nearest first, so the load budget goes to what is closest when many models are missing.
                    ids.sort_by_cached_key(|&i| {
                        Vec3::from(world.instances[i as usize].position)
                            .distance_squared(cam)
                            .to_bits()
                    });
                    self.candidates.key = Some(key);
                }
                let ids = std::mem::take(&mut self.candidates.ids);
                let bias = self.lod;
                let mut funnel = [0u64; 5];
                funnel[0] = ids.len() as u64;
                for &i in &ids {
                    if self
                        .drop
                        .as_ref()
                        .is_some_and(|car| car.prop_static_instances.contains(&i))
                    {
                        continue;
                    }
                    let ins = &world.instances[i as usize];
                    if visible.is_some_and(|v| !v.draws(ins.unit, ins.stand_in_for))
                        && !world.pvs_free.contains(&i)
                    {
                        continue;
                    }
                    funnel[1] += 1;
                    let pos = Vec3::from(ins.position);
                    // Radius is unknown until the model loads; assume a modest one.
                    let mut radius = UNKNOWN_MODEL_RADIUS * ins.scale.max(0.1);
                    let mut lod = 0;
                    let mut model_center = pos;
                    let dist0 = (pos - cam).length();
                    let known = self.streamer.bounds.get(&ins.model).copied();
                    if let Some((c, rad)) = known {
                        model_center = Mat4::from_cols_array(&ins.matrix).transform_point3(c);
                        radius = rad * ins.scale;
                    }
                    let centre_dist = (model_center - cam).length();
                    let d = (centre_dist - radius).max(0.0);
                    if d > max_dist {
                        continue;
                    }
                    funnel[2] += 1;
                    // sub-pixel clutter: a known model too small for its distance costs a draw and adds nothing
                    let small = |cut: f32| known.is_some() && radius < cut * centre_dist;
                    // A model not seen yet has no real size: test only its distance with a generous radius, so a big
                    // one whose origin is out of view still loads. Its true sphere culls it from the next frame on.
                    let in_view = (known.is_none()
                        || sphere_visible(&planes, model_center, radius))
                        && !small(min_size);
                    let mut casts = [false; 3];
                    if let (Some(cp), false) = (&cascade_planes, small(min_shadow_size)) {
                        for (c, p) in casts.iter_mut().zip(cp) {
                            *c = known.is_none() || sphere_visible(p, model_center, radius);
                        }
                    }
                    if small(self.cli.far_shadow_min_size) {
                        casts[2] = false;
                    }
                    if !in_view && casts == [false; 3] {
                        continue;
                    }
                    funnel[3] += in_view as u64;
                    funnel[4] += (casts != [false; 3]) as u64;
                    if env {
                        // the console draws the reflection cube with one fixed LOD of every model (`miEnvironmentMapLOD`):
                        // models without that LOD are left out, and the LOD is drawn only within its own range
                        if self
                            .streamer
                            .lod_counts
                            .get(&ins.model)
                            .is_some_and(|&n| n <= ENV_MAP_LOD)
                        {
                            continue;
                        }
                        let in_range = self
                            .streamer
                            .lod_distances
                            .get(&ins.model)
                            .and_then(|d| d.get(ENV_MAP_LOD))
                            .is_none_or(|&far| dist0 < far);
                        if !in_range {
                            continue;
                        }
                        lod = ENV_MAP_LOD;
                    } else {
                        let dl = d / self.cli.lod_scale.max(0.1);
                        if dl > 120.0 {
                            lod = 1;
                        }
                        if dl > 300.0 {
                            lod = 2;
                        }
                        if dl > 550.0 {
                            lod = 3;
                        }
                    }
                    let lod = if env { lod } else { lod + bias };
                    let load_by = if in_view { deadline } else { shadow_deadline };
                    if let Some(g) = self
                        .streamer
                        .get(r, scene, ins.model, ins.file, lod, load_by)
                    {
                        if env
                            && self
                                .streamer
                                .lod_counts
                                .get(&ins.model)
                                .is_some_and(|&n| n <= ENV_MAP_LOD)
                        {
                            continue;
                        }
                        if dbg.hide_models.contains(&ins.model) {
                            continue;
                        }
                        if main && in_view && dbg.near && centre_dist < radius.min(150.0) + 5.0 {
                            tracing::info!(
                                "near: model {:#x} meshes {} centre {:.1?} radius {:.0} lod {lod}",
                                ins.model,
                                g.meshes.len(),
                                model_center,
                                radius
                            );
                        }
                        if main && in_view && dbg.dump_model == Some(ins.model) {
                            if let Some((verts, idx)) = &self.streamer.dbg_mesh {
                                let m = Mat4::from_cols_array(&ins.matrix);
                                let w: Vec<Vec3> = verts
                                    .iter()
                                    .map(|p| m.transform_point3(Vec3::from(*p)))
                                    .collect();
                                for (dx, dz) in
                                    [(0.0, 0.0), (5.0, 0.0), (-5.0, 0.0), (0.0, 5.0), (0.0, -5.0)]
                                {
                                    let (px, pz) = (cam.x + dx, cam.z + dz);
                                    for t in idx.chunks_exact(3) {
                                        let (a, b, c) =
                                            (w[t[0] as usize], w[t[1] as usize], w[t[2] as usize]);
                                        let d =
                                            (b.z - c.z) * (a.x - c.x) + (c.x - b.x) * (a.z - c.z);
                                        if d.abs() < 1e-9 {
                                            continue;
                                        }
                                        let l1 = ((b.z - c.z) * (px - c.x)
                                            + (c.x - b.x) * (pz - c.z))
                                            / d;
                                        let l2 = ((c.z - a.z) * (px - c.x)
                                            + (a.x - c.x) * (pz - c.z))
                                            / d;
                                        let l3 = 1.0 - l1 - l2;
                                        if l1 >= 0.0 && l2 >= 0.0 && l3 >= 0.0 {
                                            tracing::info!("terrain y at cam+({dx},{dz}) = {:.3}; road y {:?}; tri {:.1?} {:.1?} {:.1?}", l1 * a.y + l2 * b.y + l3 * c.y, self.drop.as_ref().and_then(|d| d.ground.raycast([px, 30.0, pz], [0.0, -1.0, 0.0], 60.0)).map(|h| h.point[1]), a, b, c);
                                        }
                                    }
                                }
                            }
                        }
                        let hide_mesh = dbg
                            .hide_mesh
                            .filter(|&(model, _)| model == ins.model)
                            .map(|(_, k)| k);
                        for (k, &m) in g.meshes.iter().enumerate() {
                            if hide_mesh == Some(k) {
                                continue;
                            }
                            if in_view {
                                b.main.push(m, ins.matrix);
                            }
                            for (c, list) in casts.iter().zip(&mut b.shadow) {
                                if *c {
                                    list.push(m, ins.matrix);
                                }
                            }
                        }
                    }
                }
                self.candidates.ids = ids;
                let (mut prop_main, mut prop_shadow) = (0u64, 0u64);
                let prop_dist = if self.cli.prop_distance > 0.0 {
                    self.cli.prop_distance.min(max_dist)
                } else {
                    max_dist
                };
                if let Some(systems) = self
                    .drop
                    .as_ref()
                    .and_then(|car| car.world_interactions.as_ref())
                {
                    for prop in systems.props.draws() {
                        let pos = Vec3::new(prop.matrix[12], prop.matrix[13], prop.matrix[14]);
                        let dist = pos.distance(cam);
                        if dist > prop_dist {
                            continue;
                        }
                        let known = self.streamer.bounds.get(&prop.model).map(|(_, r)| *r);
                        let radius = known.unwrap_or(8.0);
                        // the world's cuts for small things, by the same measure (radius over distance)
                        let small = |cut: f32| known.is_some() && radius < cut * dist;
                        let in_view =
                            sphere_visible(&planes, pos, radius) && !small(self.cli.min_size);
                        let mut casts: [bool; 3] = std::array::from_fn(|i| {
                            cascade_planes
                                .as_ref()
                                .is_some_and(|p| sphere_visible(&p[i], pos, radius))
                        });
                        if small(self.cli.min_shadow_size) {
                            casts = [false; 3];
                        }
                        if small(self.cli.far_shadow_min_size) {
                            casts[2] = false;
                        }
                        if !in_view && !casts.iter().any(|v| *v) {
                            continue;
                        }
                        // distance LOD from the model's own switch distances, as for the world and traffic
                        let lod = match self.streamer.lod_distances.get(&prop.model) {
                            Some(far) => {
                                let d = dist / self.cli.lod_scale.max(0.1);
                                far.iter()
                                    .position(|&f| d < f)
                                    .unwrap_or(far.len())
                                    .max(self.lod)
                            }
                            None => self.lod,
                        };
                        if let Some(g) = self
                            .streamer
                            .get(r, scene, prop.model, prop.file, lod, deadline)
                        {
                            for &mesh in &g.meshes {
                                if in_view {
                                    b.main.push(mesh, prop.matrix);
                                    prop_main += 1;
                                }
                                for (cast, list) in casts.iter().zip(&mut b.shadow) {
                                    if *cast {
                                        list.push(mesh, prop.matrix);
                                        prop_shadow += 1;
                                    }
                                }
                            }
                        }
                    }
                }
                if main && self.prof.on {
                    for (t, f) in self.prof.funnel.iter_mut().zip(funnel.into_iter().chain([
                        0,
                        0,
                        0,
                        prop_main,
                        prop_shadow,
                    ])) {
                        *t += f;
                    }
                }
            }
        }
        let (mut tr_parts, mut tr_main, mut tr_shadow) = (0u64, 0u64, 0u64);
        let traffic_dist = if self.cli.traffic_distance > 0.0 {
            self.cli.traffic_distance.min(max_dist)
        } else {
            max_dist
        };
        if !env && !overlay_only {
            if let Some(traffic) = &mut self.traffic {
                // per-car copies of the meshes of cars that no longer exist
                let dents = &traffic.dents;
                traffic.dent_meshes.retain(|(dent, _), (meshes, _)| {
                    let live = dents.contains_key(dent);
                    if !live {
                        for &m in meshes.iter().filter(|&&m| m != usize::MAX) {
                            scene.remove_mesh(m);
                        }
                    }
                    live
                });
                for (pi, p) in traffic.parts.iter().enumerate() {
                    self.streamer.damageable_files.insert(p.file);
                    let centre = p.matrix.w_axis.truncate();
                    let dist = centre.distance(cam);
                    if dist > traffic_dist {
                        continue;
                    }
                    // the part's own bounds decide whether it is too small to see at this distance
                    let part_small = self
                        .streamer
                        .bounds
                        .get(&p.model)
                        .is_some_and(|(_, rad)| *rad < self.cli.traffic_min_size * dist);
                    let in_view = sphere_visible(&planes, centre, 15.0) && !part_small;
                    let mut casts = cascade_planes.as_ref().map_or([false; 3], |cp| {
                        std::array::from_fn(|i| sphere_visible(&cp[i], centre, 15.0))
                    });
                    if self.cli.traffic_shadow_distance > 0.0
                        && dist > self.cli.traffic_shadow_distance
                    {
                        casts = [false; 3];
                    }
                    // a car is about 2.5 m across: past the distance where that is under the far-cascade cut it casts
                    // no shadow in the far cascade (the same measure `--far-shadow-min-size` applies to the world)
                    if TRAFFIC_CAR_RADIUS < self.cli.far_shadow_min_size * dist {
                        casts[2] = false;
                    }
                    // the cascade boxes overlap, so a car inside several would be drawn into each; keep it to the
                    // cascades whose depth slab it is in or near (its shadow can fall a few metres into a neighbour)
                    if self.cli.traffic_cascade_margin >= 0.0 {
                        for (c, &(near, far)) in
                            casts.iter_mut().zip(&renderer::lighting::CASCADE_SLABS)
                        {
                            *c &= dist + self.cli.traffic_cascade_margin >= near
                                && dist - self.cli.traffic_cascade_margin <= far;
                        }
                    }
                    if !in_view && casts == [false; 3] {
                        continue;
                    }
                    let load_by = if in_view { deadline } else { shadow_deadline };
                    tr_parts += in_view as u64;
                    let dent = traffic
                        .part_keys
                        .get(pi)
                        .copied()
                        .flatten()
                        .and_then(|k| traffic.dents.get(&k.dent).map(|d| (k, d)));
                    // distance LOD; a dented part keeps the LOD its per-car mesh copy was made from
                    let lod = if dent.is_none() {
                        let d = dist / self.cli.lod_scale.max(0.1);
                        TRAFFIC_LOD_DISTANCES
                            .iter()
                            .filter(|&&t| d > t)
                            .count()
                            .max(self.lod)
                    } else {
                        self.lod
                    };
                    if let Some(g) = self.streamer.get(r, scene, p.model, p.file, lod, load_by) {
                        // the part model tears a panel off by the box of its mesh
                        traffic.part_bounds.entry(p.model).or_insert_with(|| {
                            let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
                            for s in g.skins.iter().flatten() {
                                for v in &s.vertices {
                                    lo = lo.min(Vec3::from(v.pos));
                                    hi = hi.max(Vec3::from(v.pos));
                                }
                            }
                            (lo.x <= hi.x).then_some((lo, hi))
                        });
                        let matrix = p.matrix.to_cols_array();
                        let meshes: std::borrow::Cow<[usize]> = match dent {
                            Some((key, dent)) => {
                                let cached =
                                    traffic.dent_meshes.entry((key.dent, key.part)).or_default();
                                // which glass pane each of this part's window meshes is (matched once per car model)
                                let panes = traffic
                                    .glass_of
                                    .entry((dent.asset, key.part))
                                    .or_insert_with(|| match_panes(&g, dent, key.part as usize));
                                std::borrow::Cow::Owned(dented_meshes(
                                    r,
                                    scene,
                                    &g,
                                    dent,
                                    key.part as usize,
                                    cached,
                                    panes,
                                ))
                            }
                            None => std::borrow::Cow::Borrowed(&g.meshes[..]),
                        };
                        for &mesh in meshes.iter() {
                            if in_view {
                                b.main.push(mesh, matrix);
                                tr_main += 1;
                            }
                            for (c, list) in casts.iter().zip(&mut b.shadow) {
                                if *c {
                                    list.push(mesh, matrix);
                                    tr_shadow += 1;
                                }
                            }
                        }
                    }
                }
            }
        }
        if main && self.prof.on {
            self.prof.funnel[5] += tr_parts;
            self.prof.funnel[6] += tr_main;
            self.prof.funnel[7] += tr_shadow;
        }
        if let (Some(car), false) = (&mut self.drop, env) {
            // the car and its debris: in the camera's view and in every cascade
            let push_all = |b: &mut DrawBuilders, mesh: usize, matrix: InstanceMatrix| {
                b.main.push(mesh, matrix);
                if main {
                    for list in &mut b.shadow {
                        list.push(mesh, matrix);
                    }
                }
            };
            for mesh in car.retired_debris_meshes.drain(..) {
                scene.remove_mesh(mesh);
            }
            for debris in &mut car.debris {
                if debris.source.is_none() {
                    if let Some(g) =
                        self.streamer
                            .get(r, scene, debris.model, debris.file, 0, deadline)
                    {
                        for (mi, original) in g.data.iter().enumerate() {
                            if g.mesh_flags[mi] & debris.glass_mask != 0 {
                                continue;
                            }
                            let mut data = original.clone();
                            if let (Some((offsets, scratch)), Some(src)) =
                                (&debris.skin, g.skins.get(mi).and_then(|s| s.as_ref()))
                            {
                                if !data.gpu_damage {
                                    for (v, s) in data.vertices.iter_mut().zip(&src.skin) {
                                        let offset = s.index.iter().zip(s.weights()).fold(
                                            Vec3::ZERO,
                                            |o, (&i, w)| {
                                                o + offsets
                                                    .get(i as usize)
                                                    .copied()
                                                    .unwrap_or_default()
                                                    * w
                                            },
                                        );
                                        let off = debris.inverse * offset;
                                        v.pos = (Vec3::from(v.pos) + off).to_array();
                                    }
                                }
                                let id = scene.add_mesh(r, &data);
                                let rows = offsets
                                    .iter()
                                    .enumerate()
                                    .map(|(i, o)| {
                                        let o = debris.inverse * *o;
                                        [o.x, o.y, o.z, scratch.get(i).copied().unwrap_or(0.0)]
                                    })
                                    .collect::<Vec<_>>();
                                scene.set_mesh_damage(r, id, &rows, true);
                                debris.meshes.push(id);
                            } else {
                                debris.meshes.push(scene.add_mesh(r, &data));
                            }
                        }
                        debris.source = Some(g);
                    }
                }
                let matrix = debris.body.matrix(car.alpha).to_cols_array();
                for &mesh in &debris.meshes {
                    push_all(&mut b, mesh, matrix);
                }
            }
            let hide = &dbg.hide_car_mesh;
            let list = dbg.list_car_meshes && main;
            let mut ordinal = 0;
            for (part_index, p) in car.placed().into_iter().enumerate() {
                if let Some(g) = self.streamer.get(r, scene, p.model, p.file, 0, deadline) {
                    for (mi, &m) in g.meshes.iter().enumerate() {
                        let hidden_glass = part_index < car.body.len()
                            && car.hide_body_mesh(part_index, mi, g.mesh_flags[mi]);
                        if list {
                            tracing::info!(
                                "car mesh {ordinal}: part {part_index} model {:#x} scene mesh {m}",
                                p.model
                            );
                        }
                        if !hide.contains(&ordinal) && !hidden_glass {
                            push_all(&mut b, m, p.matrix.to_cols_array());
                        }
                        ordinal += 1;
                    }
                }
            }
        }
        if main
            && self.cli.world
            && self.cli.aster_bay.is_none()
            && !self.cli.no_ground
            && !overlay_only
        {
            if self.overlay.world.is_none() {
                match load_collision(self.inst) {
                    Ok(w) => self.overlay.world = Some(w),
                    Err(e) => {
                        tracing::warn!("base ground unavailable: {e:#}");
                        self.cli.no_ground = true;
                    }
                }
            }
            if let Some(cw) = &self.overlay.world {
                if !self.overlay.white_uploaded {
                    scene.add_texture(
                        r,
                        WHITE_TEXTURE,
                        &TextureData {
                            width: 1,
                            height: 1,
                            rgba: vec![255; 4],
                        },
                    );
                    self.overlay.white_uploaded = true;
                }
                let radius = self.cli.draw_distance.min(600.0);
                let mut uploaded = 0;
                for (id, soup) in cw.soups_in(
                    [cam.x - radius, cam.z - radius],
                    [cam.x + radius, cam.z + radius],
                ) {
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
                            let (lo, hi) = gm.vertices.iter().fold(
                                (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN)),
                                |(l, h), v| (l.min(Vec3::from(v.pos)), h.max(Vec3::from(v.pos))),
                            );
                            self.overlay
                                .ground_bounds
                                .insert(id, ((lo + hi) * 0.5, (hi - lo).length() * 0.5));
                            let m = scene.add_mesh(r, &gm);
                            self.overlay.ground_meshes.insert(id, m);
                            m
                        }
                        None => continue,
                    };
                    if let Some((centre, rad)) = self.overlay.ground_bounds.get(&id) {
                        if !sphere_visible(&planes, *centre, *rad) {
                            continue;
                        }
                    }
                    b.main.push(mesh, IDENTITY);
                }
            }
        }
        if main && self.overlay.enabled && !cfg!(target_os = "android") {
            if self.overlay.world.is_none() {
                let collision = match &self.content {
                    Content::Authored(world) => Ok(world.collision_world()),
                    _ => load_collision(self.inst),
                };
                match collision {
                    Ok(w) => self.overlay.world = Some(w),
                    Err(e) => {
                        tracing::warn!("collision unavailable: {e:#}");
                        self.overlay.enabled = false;
                    }
                }
            }
            if let Some(cw) = &self.overlay.world {
                if !self.overlay.white_uploaded {
                    scene.add_texture(
                        r,
                        WHITE_TEXTURE,
                        &TextureData {
                            width: 1,
                            height: 1,
                            rgba: vec![255; 4],
                        },
                    );
                    self.overlay.white_uploaded = true;
                }
                let radius = 350.0;
                let mut uploaded = 0;
                for (id, soup) in cw.soups_in(
                    [cam.x - radius, cam.z - radius],
                    [cam.x + radius, cam.z + radius],
                ) {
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
                    b.main.push(mesh, IDENTITY);
                }
            }
        }
        if main {
            self.streamer.evict(scene);
            self.streamer.frame += 1;
        }
        if main {
            if let Some(car) = &mut self.drop {
                // rebuild the ribbons when a segment was laid, and now and then so they fade
                if car.skids.dirty
                    || (car.skid_mesh.is_some() && car.skids.now() - car.skid_built_at > 0.5)
                {
                    if let Some(m) = car.skid_mesh.take() {
                        scene.remove_mesh(m);
                    }
                    let (verts, idx) = car.skids.build();
                    if std::env::var_os("BP_SKID_LOG").is_some() {
                        tracing::info!(
                            "skid mesh: {} vertices, {} indices",
                            verts.len(),
                            idx.len()
                        );
                    }
                    if !idx.is_empty() {
                        if !scene.has_texture(WHITE_TEXTURE) {
                            scene.add_texture(
                                r,
                                WHITE_TEXTURE,
                                &TextureData {
                                    width: 1,
                                    height: 1,
                                    rgba: vec![255; 4],
                                },
                            );
                        }
                        let vertices = verts
                            .iter()
                            .map(|(p, c)| Vertex {
                                pos: *p,
                                nrm: [0.0, 1.0, 0.0],
                                uv: [0.0, 0.0],
                                color: *c,
                                uv1: [0.0, 0.0],
                                tan: [0.0; 3],
                                bone: [0; 4],
                                bone_w: [0; 4],
                            })
                            .collect();
                        car.skid_mesh = Some(scene.add_mesh(
                            r,
                            &MeshData {
                                vertices,
                                indices: idx,
                                slots: [Some(WHITE_TEXTURE), None, None, None],
                                cutout: false,
                                blend: true,
                                detail: false,
                                tint: false,
                                material: MeshMaterial {
                                    fx: true,
                                    ..MeshMaterial::default()
                                },
                                technique: None,
                                material_values: Vec::new(),
                                gpu_damage: false,
                                tech_textures: [None; renderer::scene::TECH_TEXTURES],
                            },
                        ));
                    }
                    car.skid_built_at = car.skids.now();
                    car.skids.dirty = false;
                }
                if let Some(m) = car.skid_mesh {
                    b.main.push(m, IDENTITY);
                }
                let now = car.skids.now();
                if let Some(m) = car.meter.as_ref() {
                    car.boost_fx.update(
                        now,
                        hud::logic::BoostSample {
                            amount: m.amount(),
                            max: m.max(),
                            boost_type: m.boost_type() as usize,
                            boosting: m.boosting(),
                            full: m.is_full(),
                        },
                    );
                }
                let aspect = r.aspect();
                let mut hud_shapes: Vec<renderer::hud::HudShape> = Vec::with_capacity(256);
                let max_rpm = car
                    .sim
                    .faithful()
                    .map_or(8000.0, |f| f.engine.attribs.max_rpm);
                let boost_params = car.meter.as_ref().map(|m| {
                    (
                        m.amount(),
                        m.max(),
                        m.boost_type() as usize,
                        m.boosting(),
                    )
                });
                hud::append_driving_cluster(
                    &mut hud_shapes,
                    &hud::DrivingHudParams {
                        speed_kmh: car.sim.forward_speed() * 3.6,
                        gear: car.sim.gear(),
                        rpm: car.sim.rpm(),
                        max_rpm,
                        boost: boost_params,
                        boost_fx: &car.boost_fx,
                        speedbreaker_charge: car.speedbreaker.charge,
                        speedbreaker_active: car.speedbreaker.active(),
                        time: now,
                    },
                    aspect,
                );
                hud::append_gameplay_shapes(
                    &mut hud_shapes,
                    &self.runtime,
                    car.cop_takedown_tick,
                    aspect,
                );
                if let Some(host) = &car.events {
                    host.append_hud_shapes(&mut hud_shapes, aspect, self.touch.visible);
                }
                if let Some(host) = &car.police {
                    host.append_hud_shapes(&mut hud_shapes, aspect, now);
                }
                // sat-nav (BrnSatNavComponent defaults: north-up map, trajectory on, near zoom)
                {
                    let forward = glam::Mat3::from_quat(car.sim.rot()).z_axis;
                    let orientation = satnav::orientation_of(forward);
                    let route = self
                        .traffic
                        .as_ref()
                        .map(|t| t.sat_nav_route())
                        .unwrap_or_default();
                    let mut markers: Vec<satnav::Marker> = self
                        .traffic
                        .as_ref()
                        .map(|t| t.opponent_snapshots())
                        .unwrap_or_default()
                        .iter()
                        .map(|s| satnav::Marker {
                            position: s.position,
                            kind: satnav::MarkerKind::Rival,
                        })
                        .collect();
                    if let Some(host) = &car.police {
                        for pos in host.active_cop_positions() {
                            markers.push(satnav::Marker {
                                position: pos,
                                kind: satnav::MarkerKind::Police,
                            });
                        }
                    }
                    let pursuit_time = car
                        .police
                        .as_ref()
                        .is_some_and(|h| h.is_pursuit_active())
                        .then_some(now);
                    let view = satnav::View {
                        car: car.sim.pos(),
                        orientation,
                        speed_mph: car.sim.lin_vel().length() / 0.447039992,
                        zoom_level: 0,
                        rotate_map: false,
                        use_trajectory: true,
                        route: &route,
                        markers: &markers,
                    };
                    hud_shapes.extend(satnav::minimap_shapes(&view, aspect, pursuit_time));
                    if let Some(dest) = car.events.as_ref().and_then(|h| h.sat_nav_destination()) {
                        hud_shapes.extend(satnav::compass_shapes(
                            &satnav::compass_readout(car.sim.pos(), orientation, Some(dest)),
                            aspect,
                        ));
                    }
                }
                if !self.rewind.is_active() || self.rewind.is_ready_hold() {
                    let blink = (now * 2.0).fract() < 0.5;
                    let ind = car
                        .lights
                        .as_ref()
                        .map_or(lights::Indicator::Off, |l| l.state.indicator);
                    let touch_state = touch::TouchHudState {
                        boost_fraction: car.meter.as_ref().map_or(0.0, |m| m.fraction()),
                        boost_type: car.meter.as_ref().map_or(0, |m| m.boost_type() as usize),
                        boosting: car.meter.as_ref().is_some_and(|m| m.boosting()),
                        boost_full: car.meter.as_ref().is_some_and(|m| m.is_full()),
                        speedbreaker_charge: car.speedbreaker.charge,
                        speedbreaker_active: car.speedbreaker.active(),
                        bumper_camera: car.camera_cycler.select.selected()
                            == bp_camera::camera_cycle::GameplayCamera::Bumper,
                        signal_left_lit: blink
                            && matches!(ind, lights::Indicator::Left | lights::Indicator::Hazard),
                        signal_right_lit: blink
                            && matches!(ind, lights::Indicator::Right | lights::Indicator::Hazard),
                        time: now,
                    };
                    hud_shapes.extend(self.touch.shapes(aspect, &touch_state));
                }
                hud::append_rewind_shapes(
                    &mut hud_shapes,
                    &self.rewind.hud_state(),
                    aspect,
                    self.touch.visible,
                );
                #[cfg(not(target_os = "android"))]
                {
                    let mut perf_quads = Vec::new();
                    for (i, line) in self.perf.overlay_lines().iter().enumerate() {
                        hud::append_text(
                            &mut perf_quads,
                            line,
                            0.012,
                            0.02 + i as f32 * 0.04,
                            0.0014,
                            [1.0, 1.0, 0.7, 1.0],
                            hud::Align::Left,
                            true,
                        );
                    }
                    hud_shapes.extend(perf_quads.into_iter().map(renderer::hud::HudShape::Quad));
                }
                if self
                    .cli
                    .hide_hud_after
                    .is_some_and(|secs| self.started.elapsed().as_secs_f32() >= secs)
                {
                    hud_shapes.clear();
                }
                scene.set_hud_shapes(hud_shapes);
                // Particles are not part of the reflection cube (it is centred on the car: they would fill the glass' reflection).
                let (rp, rr) = car.render_pose();
                if let (Some(lights), Some(def)) = (&mut car.lights, &car.deform) {
                    if !scene.has_texture(lights::ATLAS_KEY) {
                        scene.add_texture(r, lights::ATLAS_KEY, &lights.texture);
                    }
                    let m = match lights.mesh {
                        Some(m) => m,
                        None => {
                            let m =
                                scene.add_mesh(r, &lights.mesh_data(def.spec.light_locators.len()));
                            lights.mesh = Some(m);
                            m
                        }
                    };
                    let vertices = lights.vertices(
                        def,
                        Mat4::from_rotation_translation(rr, rp)
                            * Mat4::from_translation(-car.model_offset),
                        &bp_deform::parts::CarFrame {
                            rot: glam::Mat3::from_quat(rr),
                            pos: rp,
                            lin: car.sim.lin_vel(),
                            ang: car.sim.ang_vel(),
                        },
                        cam,
                        vp.row(0).truncate().normalize_or_zero(),
                        vp.row(1).truncate().normalize_or_zero(),
                        car.prev_skin.as_ref().map(|s| s.0.as_slice()),
                        car.alpha.clamp(0.0, 1.0),
                    );
                    scene.update_mesh_vertices(r, m, &vertices);
                    b.main.push(m, IDENTITY);
                }
                if car.brake_glow.glowing() {
                    if car.brake_glow.shape.is_none() {
                        // the wheel model's own brake mesh (state 1, as the wheels are drawn)
                        let model =
                            self.streamer
                                .get(r, scene, car.wheel_model, car.wheel_file, 1, None);
                        car.brake_glow.shape = Some(
                            model
                                .and_then(|g| brake_glow::Shape::from_meshes(g.data.iter()))
                                .unwrap_or_default(),
                        );
                    }
                    if !scene.has_texture(brake_glow::TEXTURE_KEY) {
                        scene.add_texture(
                            r,
                            brake_glow::TEXTURE_KEY,
                            &brake_glow::BrakeGlow::texture(),
                        );
                    }
                    let m = match car.brake_glow.mesh {
                        Some(m) => m,
                        None => {
                            let m = scene.add_mesh(r, &car.brake_glow.mesh_data());
                            car.brake_glow.mesh = Some(m);
                            m
                        }
                    };
                    let alpha = car.alpha;
                    let wheels = [0, 1, 2, 3].map(|i| {
                        (!car.deform.as_ref().is_some_and(|d| d.wheel_detached(i)))
                            .then(|| car.wheel_matrix_at(i, alpha))
                    });
                    scene.update_mesh_vertices(r, m, &car.brake_glow.vertices(wheels));
                    b.main.push(m, IDENTITY);
                }
                let attached_delta = Mat4::from_rotation_translation(rr, rp)
                    * Mat4::from_rotation_translation(car.sim.rot(), car.sim.pos()).inverse();
                let alpha = car.alpha;
                if let Some(debris) = &mut car.glass_debris {
                    if let Some((key, tex)) = debris.take_texture() {
                        if !scene.has_texture(key) {
                            scene.add_texture(r, key, &tex);
                        }
                    }
                    if debris.mesh.is_none() {
                        debris.mesh = Some(scene.add_mesh(r, debris.mesh_data()));
                    }
                    if debris.live() {
                        let mesh = debris.mesh.unwrap();
                        // only up to the last live shard goes up and is drawn
                        let (nv, ni) = debris.live_prefix();
                        scene.update_mesh_prefix(r, mesh, &debris.vertices(car.alpha)[..nv], ni as u32);
                        b.main.push(mesh, IDENTITY);
                    }
                }
                let instances = car
                    .car_fx
                    .iter_mut()
                    .flat_map(|f| f.instances_mut())
                    .chain(car.glass_fx.iter_mut().flat_map(|f| f.instances_mut()))
                    .chain(car.dust_fx.iter_mut().flat_map(|f| f.instances_mut()))
                    .chain(car.bounce_fx.iter_mut().flat_map(|f| f.instances_mut()));
                {
                    let right = vp.row(0).truncate().normalize_or_zero();
                    let up = vp.row(1).truncate().normalize_or_zero();
                    for inst in instances {
                        for (key, tex) in inst.take_textures() {
                            if !scene.has_texture(key) {
                                scene.add_texture(
                                    r,
                                    key,
                                    &TextureData {
                                        width: tex.width,
                                        height: tex.height,
                                        rgba: tex.rgba.clone(),
                                    },
                                );
                            }
                        }
                        for mut layer in inst.layers_mut() {
                            if layer.mesh().is_none() {
                                let id = scene.add_mesh(r, &layer.mesh_data());
                                layer.set_mesh(id);
                            }
                            if let (Some(m), true) = (layer.mesh(), layer.live()) {
                                // the live sprites only (six indices a sprite)
                                let vertices = layer.vertices(right, up, cam, alpha, attached_delta);
                                scene.update_mesh_prefix(r, m, &vertices, (vertices.len() / 4 * 6) as u32);
                                if !vertices.is_empty() {
                                    b.main.push(m, IDENTITY);
                                }
                            }
                        }
                    }
                }
            }
            self.sparks
                .render(scene, r, &mut |m| b.main.push(m, IDENTITY), vp, cam, main);
        }
        let list = b.main.finish();
        if main {
            scene.set_shadow_casters(std::array::from_fn(|i| b.shadow[i].finish()));
        }
        self.builders = b;
        list
    }

    fn title(&self, fps: f32) -> String {
        let m = match self.mode {
            Mode::Grey => "grey".to_string(),
            Mode::Normals => "normals".to_string(),
            Mode::Slot(s) => format!("texture slot {}", s + 1),
        };
        let (inst, draws) = self
            .scene
            .as_ref()
            .map_or((0, 0), |s| (s.last_instances, s.last_draws));
        let what = if self.cli.aster_bay.is_some() {
            "Aster Bay greybox".to_string()
        } else if self.cli.world {
            "world".to_string()
        } else {
            self.cli.vehicle.clone()
        };
        let telemetry = self.drop.as_ref().map_or(String::new(), |c| {
            let g = match c.sim.gear() {
                0 => "R".to_string(),
                n => n.to_string(),
            };
            {
                let bar = c.meter.as_ref().map_or(String::new(), |m| {
                    let filled = (m.fraction() * 10.0).round() as usize;
                    format!("{}[{}{}] {:.0}%  ", if m.boosting() { "BOOST " } else { "boost " }, "#".repeat(filled), ".".repeat(10 - filled.min(10)), m.fraction() * 100.0)
                });
                let boost = if c.meter.is_none() && c.sim.boost_pressed() { "BOOST  ".to_string() } else { bar };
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

/// The `--look` name and `--exposure` as a [`renderer::lighting::Look`] (unknown names are the enhanced look).
fn cli_look(name: &str, exposure: Option<f32>) -> renderer::lighting::Look {
    let mut look = match name {
        "classic" | "retail" => renderer::lighting::Look::classic(),
        _ => renderer::lighting::Look::platform_default(),
    };
    if let Some(e) = exposure {
        look.exposure = e;
    }
    look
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
        if let Some(w) = &self.window {
            // back from a pause (Android): the old native window is gone, present to the new one
            if self.paused {
                self.paused = false;
                el.set_control_flow(ControlFlow::Poll);
                audio::set_suspended(false);
                if let Some(r) = &mut self.renderer {
                    if let Err(e) = r.recreate_surface(w.clone()) {
                        self.error = Some(e);
                        el.exit();
                        return;
                    }
                }
                perf::request_display_rate(w, self.cli.fps_cap);
                self.last_frame = Instant::now();
                w.request_redraw();
            }
            return;
        }
        let shot = self.cli.screenshot.is_some();
        let attrs = Window::default_attributes()
            .with_title("bp-viewer")
            .with_visible(!shot)
            .with_inner_size(winit::dpi::LogicalSize::new(1280.0, 720.0));
        let res = el
            .create_window(attrs)
            .map_err(anyhow::Error::from)
            .and_then(|w| {
                let w = Arc::new(w);
                renderer::lighting::set_shadow_shift(self.cli.shadow_shift);
                renderer::lighting::set_active_cascades(self.cli.shadow_cascades);
                {
                let mut look = cli_look(&self.cli.look, self.cli.exposure);
                if let Some(m) = self.cli.linear_mask {
                    look.linear_mask = m;
                }
                if self.cli.no_linear_light {
                    look.linear_light = false;
                }
                renderer::lighting::set_look(look);
            }
            renderer::lighting::set_light_debug(
                renderer::lighting::LightDebug::ALL[self.cli.light_debug % renderer::lighting::LightDebug::ALL.len()],
            );
                let mut r = Renderer::new(w.clone())?;
                r.set_render_scale(self.cli.render_scale);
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
        let policy = loading::TexturePolicy {
            blocks: r.caps.bc && !self.cli.no_texture_blocks,
            skip_levels: self.cli.texture_quality,
        };
        tracing::info!("textures: {policy:?}");
        self.streamer.worker.set_policy(policy);
        let fracture_install =
            self.cli
                .glass_data_dir
                .as_ref()
                .and_then(|p| match Install::open(p) {
                    Ok(inst) => Some(inst),
                    Err(e) => {
                        tracing::warn!("fracture install: {e:#}");
                        None
                    }
                });
        match glass::load_fracture(fracture_install.as_ref().unwrap_or(self.inst)) {
            Ok(texture) => {
                scene.set_glass_fracture_texture(&r, &texture);
                tracing::info!(
                    "original glass fracture texture loaded: {}x{}",
                    texture.width,
                    texture.height
                );
            }
            Err(e) => tracing::warn!("glass fracture texture unavailable: {e:#}"),
        }
        // the frame loop builds new shader pipelines in the background; a screenshot wants them in its one frame
        scene.set_async_pipelines(self.cli.screenshot.is_none());
        scene.vertex_colors = !self.cli.no_vertex_colors;
        self.apply_environment(&mut scene, &r);
        if !self.cli.analytic_sky {
            match environment::load_cloud_textures(self.inst) {
                Some((density, lighting)) => {
                    match scene.set_sky_textures(&r, &density, &lighting) {
                        Ok(()) => tracing::info!(
                            "sky dome with clouds ({}x{} density, {}x{} lighting)",
                            density.width,
                            density.height,
                            lighting.width,
                            lighting.height
                        ),
                        Err(e) => tracing::warn!("sky dome: {e:#}; using the analytic sky"),
                    }
                }
                None => tracing::warn!(
                    "cloud textures not found in the install; using the analytic sky"
                ),
            }
        }
        self.scene = Some(scene);
        self.renderer = Some(r);
        if !self.cli.no_env {
            let root = install::detect(self.cli.game_dir.as_deref());
            self.base_cube = root
                .as_ref()
                .and_then(|root| environment::load_colour_cube(root, &self.cli.env));
            self.pfx = root.as_ref().and_then(|root| pfx::Pfx::load(root));
        }
        if self.cli.pfx_list {
            for n in self.pfx.iter().flat_map(|p| p.names()) {
                println!("{n}");
            }
            el.exit();
            return;
        }
        if let (Some(p), Some(name)) = (&mut self.pfx, &self.cli.pfx_hook) {
            p.ensure_effect(name, self.cli.pfx_weight);
            p.update(0.0);
        }
        if let Some(car) = &mut self.drop {
            if self.cli.sim_steps > 0 {
                if let Err(error) =
                    car.step(self.cli.sim_steps, &mut self.runtime, self.traffic.as_mut())
                {
                    self.error = Some(error);
                    el.exit();
                    return;
                }
                self.orbit.center = car.sim.pos();
                // a headless run never runs frames: show a running speedbreaker's look settled
                if car.speedbreaker.active() {
                    car.breaker_look.set_current(1.0);
                }
                for _ in 0..180 {
                    car.update_camera(1.0 / 60.0, (0.0, 0.0), false);
                }
                if let Some(pose) = car.cam_pose {
                    let rot = glam::Mat3::from_quat(car.sim.rot());
                    let rel =
                        rot.transpose() * (pose.frame.t - (car.sim.pos() - rot.y_axis * car.com_h));
                    tracing::info!("camera relative to car (x left, y up, z forward): {:.2?}, fov {:.1}, params {:?}", rel, pose.fov_deg, car.camera.params);
                }
                if let Some(d) = &car.deform {
                    tracing::info!("deformation after {} steps: max sensor displacement {:.3} m, max scratch {:.2}, chain overruns {}; crash timer {:.1}, hit {:?}", self.cli.sim_steps, d.max_displacement(), d.max_scratch(), d.chain_overruns, car.crash_timer, car.pending_hit);
                }
            }
        }
        if let Some(path) = self.cli.screenshot.clone() {
            let (pw, ph) = (1280u32, 720u32);
            let (vp, cam) = self.camera(pw as f32 / ph as f32);
            let _ = self.collect(vp, cam, None, Collect::Main);
            self.upload_deformation();
            if let (Some(speed), Some(car)) = (self.cli.dent, &mut self.drop) {
                car.debug_dent(speed, &self.cli.dent_side);
            }
            if let (Some(amount), Some(car)) = (self.cli.scratch, &mut self.drop) {
                car.debug_scratch(amount, &self.cli.dent_side);
            }
            self.upload_deformation();
            if let (Some(steps), Some(car)) = (self.cli.repair_after_dent, &mut self.drop) {
                car.reset_after_crash(&mut self.runtime);
                if let Err(error) = car.step(steps, &mut self.runtime, self.traffic.as_mut()) {
                    self.error = Some(error);
                    el.exit();
                    return;
                }
                tracing::info!(
                    "debris repair test: {} retained bodies after {steps} steps",
                    car.debris.len()
                );
            }
            if let (Some(mph), Some(car)) = (self.cli.crash_test, &mut self.drop) {
                if let Err(error) = car.debug_crash(
                    mph,
                    self.cli.crash_time,
                    self.cli.crash_roll,
                    &mut self.runtime,
                ) {
                    self.error = Some(error);
                    el.exit();
                    return;
                }
                if let Some(d) = &car.crash_dir {
                    tracing::info!("{}; max speed {:.0} mph; crash replay: shot {:?}, crash type {:?}, camera {:?}, post-fx {:?}", d.debug, car.max_speed_mph, d.current_shot(), d.crash_type(), car.crash_out.map(|o| (o.pose.frame.t, o.pose.fov_deg, o.sim_time_scale)), car.crash_out.map(|o| o.fx));
                }
            }
            self.upload_deformation();
            let (vp, cam) = self.camera(pw as f32 / ph as f32);
            if std::env::var_os("BP_SPARK_LOG").is_some() {
                // debug: replay the run's scrape events (one per physics step that had one) into the frame
                if let Some(car) = &mut self.drop {
                    // the jump input is the last of a physics step's effects: it ends the step
                    for fx in car.fx.drain(..) {
                        match fx {
                            Fx::Scrape(s) => self.sparks.scrape(&s),
                            Fx::CrashStep(mut c) => {
                                if matches!(c.owner, bp_spark::Owner::Player) {
                                    c.step.colour = self.streamer.paint_colours.0;
                                }
                                self.sparks.crash_step(&c);
                            }
                            Fx::Wheel(w) => self.sparks.wheel_smoke(&w),
                            Fx::Jump(j) => {
                                for d in self.sparks.jump(&j) {
                                    if let Some(dust) = &mut car.dust_fx {
                                        dust.start(d.wheel, d.point, d.normal, d.velocity);
                                    }
                                }
                                self.sparks.update(1.0 / 60.0, Some(&car.ground));
                                self.sparks.record_camera(cam, glam::Mat3::IDENTITY);
                            }
                            _ => {}
                        }
                    }
                    tracing::info!("spark replay: {} sparks alive", self.sparks.sys.live());
                    if let Some(c) = &self.sparks.crash {
                        tracing::info!(
                            "spark replay: {} puffs and {} debris pieces alive",
                            c.simple.live(c.time),
                            c.debris.live(c.time)
                        );
                    }
                }
            }
            if let (true, Some(car)) = (self.cli.spark_test, &self.drop) {
                // 50 steps of a scrape along the road, the camera recorded each frame; the scrape point travels with the
                // car, ends under it, and its surface is looked up in the collision data like in the game
                let rot = glam::Mat3::from_quat(car.sim.rot());
                let velocity =
                    Vec3::new(rot.z_axis.x, 0.0, rot.z_axis.z).normalize_or_zero() * 30.0;
                let at = car.sim.pos();
                let road_y = car
                    .ground
                    .raycast([at.x, at.y + 1.0, at.z], [0.0, -1.0, 0.0], 5.0)
                    .map_or(at.y - 0.5, |h| h.point[1]);
                let end = Vec3::new(at.x, road_y + 0.02, at.z);
                for step in 0..50 {
                    let point = end - velocity * ((49 - step) as f32 / 60.0);
                    self.sparks.update(1.0 / 60.0, Some(&car.ground));
                    self.sparks.record_camera(cam, glam::Mat3::IDENTITY);
                    if self.cli.spark_test_crash {
                        // the wreck slides on with its nose in a wall
                        let prev = end - velocity * ((50 - step) as f32 / 60.0) + Vec3::Y * 0.5;
                        let centre = point + Vec3::Y * 0.5;
                        let nose = rot.z_axis;
                        self.sparks.crash_step(&sparks::CrashStepFx {
                            step: bp_spark::CarStep {
                                dt: 1.0 / 60.0,
                                prev_pos: prev,
                                prev_rot: rot,
                                pos: centre,
                                half_extent: car.half_extents,
                                velocity,
                                colour: self.streamer.paint_colours.0,
                            },
                            contact: Some((centre + nose * 2.0, -nose)),
                            owner: bp_spark::Owner::Player,
                        });
                    }
                    let mut scrape = sparks::resolve_scrape(
                        &car.ground,
                        &car.spark_surfaces,
                        point,
                        Vec3::Y,
                        velocity,
                        self.cli.spark_test_crash,
                        1.0 / 60.0,
                    );
                    if step == 0 {
                        tracing::info!(
                            "spark test: road at {road_y:.3}, surface {:?}, ground {:.3}",
                            scrape.surface,
                            scrape.ground_y
                        );
                    }
                    scrape.ground_y = scrape.ground_y.min(point.y);
                    self.sparks.scrape(&scrape);
                }
                tracing::info!("spark test: {} sparks alive", self.sparks.sys.live());
                if let Some(c) = &self.sparks.crash {
                    tracing::info!(
                        "spark test: {} puffs and {} debris pieces alive",
                        c.simple.live(c.time),
                        c.debris.live(c.time)
                    );
                }
                {
                    let r = self.sparks.sys.ribbons(1.0, 1.0);
                    let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
                    for e in r.iter().flat_map(|r| r.edges.iter()) {
                        lo = lo.min(e.0).min(e.1);
                        hi = hi.max(e.0).max(e.1);
                    }
                    tracing::info!(
                        "spark test: {} ribbons, box {:?} .. {:?}, camera {:?}",
                        r.len(),
                        lo,
                        hi,
                        cam
                    );
                }
            }
            let draws = self.collect(vp, cam, None, Collect::Main);
            // a debug crash was replayed without screen effects running: start the Crash effect and run it as long
            // as the replay did
            self.drive_pfx(0.0);
            if let Some(p) = &mut self.pfx {
                p.advance(
                    if self.cli.crash_test.is_some() {
                        self.cli.crash_time
                    } else {
                        0.0
                    } + self.cli.pfx_time,
                );
            }
            self.apply_hook_cube();
            let ps = self.post_settings();
            let cars = if ps.motion_blur.is_some() {
                self.car_draws()
            } else {
                DrawList::default()
            };
            {
                // a warm-up frame: it records the shadow cascades the reflection cube is lit with, and (for motion
                // blur, which needs a previous frame) is drawn with the camera half a metre to the side
                let (r, scene) = (
                    self.renderer.as_ref().unwrap(),
                    self.scene.as_mut().unwrap(),
                );
                scene.set_eye(cam);
                scene.set_post_settings(ps);
                scene.set_blur_casters(cars.clone());
                let shift = if ps.motion_blur.is_some() {
                    Mat4::from_translation(Vec3::new(0.5, 0.0, 0.0))
                } else {
                    Mat4::IDENTITY
                };
                let _ = scene.capture(r, pw, ph, vp * shift, self.mode, BACKGROUND, &draws);
            }
            self.update_env_cube(cam, true, None);
            let (r, scene) = (
                self.renderer.as_ref().unwrap(),
                self.scene.as_mut().unwrap(),
            );
            scene.flush_env_faces(r);
            scene.set_blur_casters(cars);
            let rgba = scene.capture(r, pw, ph, vp, self.mode, BACKGROUND, &draws);
            if let Some(env_path) = &self.cli.dump_env {
                let (w, h, px) = scene.read_env_cube(r);
                let f = std::io::BufWriter::new(
                    std::fs::File::create(env_path).expect("create env png"),
                );
                let mut e = png::Encoder::new(f, w, h);
                e.set_color(png::ColorType::Rgba);
                e.set_depth(png::BitDepth::Eight);
                e.write_header()
                    .expect("png header")
                    .write_image_data(&px)
                    .expect("png data");
            }
            let f = std::io::BufWriter::new(std::fs::File::create(&path).expect("create png"));
            let mut e = png::Encoder::new(f, pw, ph);
            e.set_color(png::ColorType::Rgba);
            e.set_depth(png::BitDepth::Eight);
            e.write_header()
                .expect("png header")
                .write_image_data(&rgba)
                .expect("write png");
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
        perf::request_display_rate(&w, self.cli.fps_cap);
        self.window = Some(w);
    }

    fn suspended(&mut self, el: &ActiveEventLoop) {
        // Android destroys the window's surface while the app is in the background: stop drawing until resumed, and
        // sleep until an event comes (polling would spin a core in the background) with the sound off
        self.paused = true;
        el.set_control_flow(ControlFlow::Wait);
        audio::set_suspended(true);
        self.touch.release_all();
        self.keys.clear();
    }

    fn window_event(&mut self, el: &ActiveEventLoop, _id: WindowId, ev: WindowEvent) {
        if self.paused && matches!(ev, WindowEvent::RedrawRequested) {
            return;
        }
        match ev {
            WindowEvent::CloseRequested => el.exit(),
            WindowEvent::Resized(s) => {
                if let Some(r) = &mut self.renderer {
                    r.resize(s.width, s.height);
                }
            }
            WindowEvent::Touch(t) => {
                self.touch.visible = true;
                let phase = match t.phase {
                    TouchPhase::Started => touch::Phase::Down,
                    TouchPhase::Moved => touch::Phase::Move,
                    TouchPhase::Ended | TouchPhase::Cancelled => touch::Phase::Up,
                };
                if let Some((x, y, aspect)) = self.screen_point(t.location) {
                    if phase == touch::Phase::Down
                        && ((self.rewind.button_visible() && hud::rewind_button_hit(x, y, aspect))
                            || (self.rewind.more_button_visible()
                                && hud::rewind_more_button_hit(x, y, aspect)))
                    {
                        self.trigger_rewind();
                        return;
                    }
                    if !self.rewind.is_active() || self.rewind.is_ready_hold() {
                        self.touch.touch(t.id, phase, x, y, aspect);
                    }
                }
            }
            WindowEvent::Focused(false) => self.touch.release_all(),
            WindowEvent::MouseInput {
                button: MouseButton::Left,
                state,
                ..
            } => {
                let pressed = state == ElementState::Pressed;
                if pressed
                    && (self.rewind.button_visible() || self.rewind.more_button_visible())
                {
                    if let Some((x, y, aspect)) =
                        self.last_cursor_any.and_then(|p| self.screen_point(p))
                    {
                        if (self.rewind.button_visible() && hud::rewind_button_hit(x, y, aspect))
                            || (self.rewind.more_button_visible()
                                && hud::rewind_more_button_hit(x, y, aspect))
                        {
                            self.trigger_rewind();
                            return;
                        }
                    }
                }
                // with the touch buttons shown, the mouse presses them (desktop testing); elsewhere it drags the camera
                if self.touch.is_tracking(touch::MOUSE) {
                    self.touch
                        .touch(touch::MOUSE, touch::Phase::Up, 0.0, 0.0, 1.0);
                    return;
                }
                if self.touch.visible && pressed {
                    if let Some((x, y, aspect)) =
                        self.last_cursor_any.and_then(|p| self.screen_point(p))
                    {
                        if self
                            .touch
                            .touch(touch::MOUSE, touch::Phase::Down, x, y, aspect)
                        {
                            return;
                        }
                        // not on a button: stop tracking and drag the camera instead
                        self.touch
                            .touch(touch::MOUSE, touch::Phase::Up, x, y, aspect);
                    }
                }
                self.dragging = pressed;
                if !self.dragging {
                    self.last_cursor = None;
                }
            }
            WindowEvent::CursorMoved { position, .. } => {
                self.last_cursor_any = Some(position);
                if self.touch.is_tracking(touch::MOUSE) {
                    if let Some((x, y, aspect)) = self.screen_point(position) {
                        self.touch
                            .touch(touch::MOUSE, touch::Phase::Move, x, y, aspect);
                    }
                    return;
                }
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
                self.orbit.dist = (self.orbit.dist * (1.0 - d * 0.1))
                    .clamp(self.orbit.radius * 0.3, self.orbit.radius * 15.0);
            }
            WindowEvent::KeyboardInput { event, .. } => {
                if let PhysicalKey::Code(c) = event.physical_key {
                    if event.state == ElementState::Pressed {
                        self.keys.insert(c);
                        if !event.repeat {
                            let is_rewind_key = self
                                .bindings
                                .keys(bindings::Action::Rewind)
                                .contains(&c);
                            if is_rewind_key
                                && (self.rewind.button_visible()
                                    || self.rewind.more_button_visible()
                                    || (c != KeyCode::Backspace && self.rewind.can_trigger()))
                            {
                                self.trigger_rewind();
                            } else if let Some(host) =
                                self.drop.as_mut().and_then(|car| car.events.as_deref_mut())
                            {
                                host.key_pressed(c);
                            }
                        }
                    } else {
                        self.keys.remove(&c);
                    }
                }
                if event.state != ElementState::Pressed {
                    return;
                }
                match event.logical_key.as_ref() {
                    Key::Named(NamedKey::Escape) => el.exit(),
                    Key::Named(NamedKey::F9) if !event.repeat => {
                        if let Some(p) = self.drop.as_mut().and_then(|c| c.police.as_deref_mut()) {
                            p.overlay = !p.overlay;
                        }
                    }
                    Key::Named(NamedKey::F10) if !event.repeat => {
                        if let Some(p) = self.drop.as_mut().and_then(|c| c.police.as_deref_mut()) {
                            p.force_start();
                        }
                    }
                    Key::Named(NamedKey::F3) if !event.repeat => {
                        self.perf.overlay = !self.perf.overlay;
                    }
                    Key::Named(NamedKey::F6) if !event.repeat => {
                        let all = renderer::lighting::LightDebug::ALL;
                        let i = all.iter().position(|d| *d == renderer::lighting::light_debug()).unwrap_or(0);
                        let next = all[(i + 1) % all.len()];
                        renderer::lighting::set_light_debug(next);
                        tracing::info!("light debug: {next:?}");
                    }
                    Key::Named(NamedKey::F8) if !event.repeat => {
                        let classic =
                            renderer::lighting::look() == cli_look("classic", self.cli.exposure);
                        let next = if classic { "enhanced" } else { "classic" };
                        renderer::lighting::set_look(cli_look(next, self.cli.exposure));
                        tracing::info!("lighting look: {next}");
                    }
                    Key::Named(NamedKey::F7) => {
                        if !event.repeat {
                            if let Some(audio) = &mut self.audio {
                                audio.next_track();
                            }
                        }
                    }
                    Key::Character(c @ ("z" | "x" | "i")) if !event.repeat => {
                        if let Some(lights) = self.drop.as_mut().and_then(|car| car.lights.as_mut())
                        {
                            match c {
                                "z" => lights.state.toggle(lights::Indicator::Left),
                                "x" => lights.state.toggle(lights::Indicator::Right),
                                _ => lights.state.set_indicator(lights::Indicator::Off),
                            }
                        }
                    }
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
                        self.overlay.colour_mode =
                            (self.overlay.colour_mode + 1) % COLOUR_MODES.len();
                        if let Some(scene) = &mut self.scene {
                            for (_, m) in self.overlay.meshes.drain() {
                                scene.remove_mesh(m);
                            }
                        }
                        tracing::info!(
                            "collision colouring: {}",
                            COLOUR_MODES[self.overlay.colour_mode]
                        );
                    }
                    Key::Character("h") => self.chase = !self.chase,
                    Key::Character("x") => {
                        self.crash_cam_enabled = !self.crash_cam_enabled;
                    }
                    Key::Character("f") => {
                        self.fly = match self.fly.take() {
                            Some(_) => None,
                            None => Some(Fly {
                                eye: self.orbit.eye(),
                                yaw: self.orbit.yaw + 180.0,
                                pitch: -self.orbit.pitch,
                            }),
                        };
                    }
                    _ => {}
                }
            }
            WindowEvent::RedrawRequested => {
                let now = Instant::now();
                let handler_start = now;
                let interval_ms = (now - self.last_frame).as_secs_f32() * 1e3;
                let dt = (now - self.last_frame).as_secs_f32().min(0.1);
                self.last_frame = now;
                self.frame_times.push(dt);
                let cpu_work = self.last_cpu_work;
                if let Some(scale) = self.dynres.as_mut().and_then(|d| d.frame_with_cpu(dt, cpu_work)) {
                    if let Some(r) = &mut self.renderer {
                        r.set_render_scale(scale);
                        tracing::info!("dynamic resolution: render scale {scale:.2}");
                    }
                }
                self.all_frames.push(dt);
                if self
                    .cli
                    .frames
                    .is_some_and(|frames| self.all_frames.len() as u64 > frames)
                {
                    el.exit();
                    return;
                }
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
                // Gamepad Y/Triangle triggers Rewind when crashed or chains Rewind More during READY/post-rewind.
                if self.drop.is_some()
                    && (!self.rewind.is_active() || self.rewind.is_ready_hold())
                    && self.cli.screenshot.is_none()
                {
                    self.pad.poll();
                    let pad_y = self.pad.frame.held(gamepad::action::CHANGEVIEW);
                    if pad_y
                        && !self.rewind_pad_held
                        && (self.rewind.button_visible() || self.rewind.more_button_visible())
                    {
                        self.trigger_rewind();
                    }
                    self.rewind_pad_held = pad_y;
                }
                if self.rewind.is_active() {
                    self.step_rewind(dt);
                } else {
                let prev_crashing_for_rewind = self.drop.as_ref().is_some_and(|c| {
                    c.crash_timer > 0.0
                        || c.sim.faithful().is_some_and(|f| f.crash.crashing)
                });
                if let Some(car) = &mut self.drop {
                    if self.cli.screenshot.is_none() {
                        while let Some(button) = self.touch.take_signal_press() {
                            if let Some(lights) = &mut car.lights {
                                lights.state.toggle(match button {
                                    touch::Button::SignalLeft => lights::Indicator::Left,
                                    _ => lights::Indicator::Right,
                                });
                            }
                        }
                        let k = |a: bindings::Action| self.bindings.is_down(a, &self.keys);
                        let axis = |neg: bool, pos: bool| pos as i32 as f32 - neg as i32 as f32;
                        // --auto-throttle / --auto-steer / --auto-brake / --auto-boost hold their controls (a repeatable
                        // driving benchmark); the keys add to them. The pad merges as the console does: steering summed
                        // and clamped, every other action the max over devices (InputPads::FillRawData).
                        self.pad.poll();
                        let pad = &self.pad.frame;
                        let t = |b: touch::Button| self.touch.held(b);
                        let boost = k(bindings::Action::Boost)
                            || t(touch::Button::Boost)
                            || self.cli.auto_boost
                            || pad.boost();
                        // the speedbreaker: X, RB / R1 on a pad, or the touch Speedbreaker button
                        let breaker = k(bindings::Action::Speedbreaker)
                            || pad.held(gamepad::action::GUI_RSHOULDER)
                            || t(touch::Button::Speedbreaker);
                        let keys_steer = axis(
                            k(bindings::Action::SteerLeft) || t(touch::Button::Left),
                            k(bindings::Action::SteerRight) || t(touch::Button::Right),
                        );
                        let steer = gamepad::merge_steer(keys_steer, pad.steer);
                        car.sim.set_input(vehicle_sim::any_car::DriverInput {
                            throttle: gamepad::merge_level(
                                (k(bindings::Action::Accelerate) || t(touch::Button::Gas)) as u32
                                    as f32,
                                pad.throttle(),
                            )
                            .max(self.cli.auto_throttle),
                            brake: gamepad::merge_level(
                                (k(bindings::Action::Brake) || t(touch::Button::Brake)) as u32
                                    as f32,
                                pad.brake(),
                            )
                            .max(self.cli.auto_brake),
                            steer: if steer != 0.0 {
                                steer
                            } else {
                                self.cli.auto_steer
                            },
                            handbrake: k(bindings::Action::Handbrake)
                                || pad.handbrake()
                                || t(touch::Button::Handbrake),
                            boost: boost && car.meter.is_none(),
                        });
                        self.pad.rumble(self.runtime.drain_haptics(), dt, false);
                        car.boost_button = boost;
                        // MW speedbreaker: the press toggles it (`PInput` GAMEACTION_GAMEBREAKER -> ToggleGameBreaker)
                        if breaker && !car.speedbreaker_held {
                            let status = car.speedbreaker_status();
                            car.speedbreaker.toggle(status);
                        }
                        car.speedbreaker_held = breaker;
                        events::map_input(car, &self.keys, &self.touch);
                    }
                    // crash replay: slow the simulation and take over the camera
                    // aftertouch: while the player's car is wrecked, the sticks steer it (camera-relative)
                    {
                        let in_showtime = car.events.as_ref().and_then(|e| e.mode_kind())
                            == Some(bp_events::ModeKind::Showtime);
                        let pose = car.cam_pose;
                        let k = |c: KeyCode| self.keys.contains(&c);
                        let axis = |neg: bool, pos: bool| pos as i32 as f32 - neg as i32 as f32;
                        let t = |b: touch::Button| self.touch.held(b);
                        let steer = axis(
                            k(KeyCode::KeyA) || k(KeyCode::ArrowLeft) || t(touch::Button::Left),
                            k(KeyCode::KeyD) || k(KeyCode::ArrowRight) || t(touch::Button::Right),
                        );
                        let (gas, brake) = (
                            k(KeyCode::KeyW) || k(KeyCode::ArrowUp) || t(touch::Button::Gas),
                            k(KeyCode::KeyS) || k(KeyCode::ArrowDown) || t(touch::Button::Brake),
                        );
                        if let Some(faithful) = car.sim.faithful_mut() {
                            faithful.aftertouch = match (faithful.crash.crashing, pose) {
                                (true, Some(pose)) => {
                                    Some(vehicle_sim::aftertouch::AftertouchHost {
                                        controls: vehicle_sim::aftertouch::AftertouchControls {
                                            steering: steer,
                                            requested_gas: gas as u32 as f32,
                                            brake: brake as u32 as f32,
                                            is_steering_wheel: true,
                                            enable: 1.0,
                                            ..Default::default()
                                        },
                                        actually_in_showtime: true,
                                        player_in_showtime: in_showtime,
                                        bounce_boosting: false,
                                        force_additive: false,
                                        sixaxis_tilt: 0.0,
                                        camera_x: pose.frame.r.x_axis,
                                        camera_z: pose.frame.r.z_axis,
                                    })
                                }
                                _ => None,
                            };
                        }
                    }
                    let n = if self.cli.fixed_dt {
                        car.clock.advance(car.clock.step())
                    } else {
                        car.clock
                            .advance(Duration::from_secs_f32(dt * car.sim_scale))
                    };
                    let t_step = Instant::now();
                    if let Err(error) = car.step(n, &mut self.runtime, self.traffic.as_mut()) {
                        self.error = Some(error);
                        el.exit();
                        return;
                    }
                    self.prof
                        .add(PROF_CAR_STEP, t_step.elapsed().as_secs_f64() * 1e3);
                    for (i, ms) in std::mem::take(&mut car.step_ms).into_iter().enumerate() {
                        self.prof.add(PROF_STEP_PARTS + i, ms);
                    }
                    self.prof.add(PROF_STEPS, n as f64);
                    for (a, b) in self.prof.rest.iter_mut().zip(std::mem::take(&mut car.rest_ms)) {
                        *a += b;
                    }
                    for (a, b) in self.prof.deform.iter_mut().zip(std::mem::take(&mut car.deform_ms)) {
                        *a += b;
                    }
                    if self.crash_cam_enabled
                        && car.crash_timer <= 0.0
                        && car.pending_hit.is_none()
                        && car.sim.crash_counts().1
                    {
                        // the body box crashed without any sensor sphere noticing: start the replay anyway
                        if let Some(imp) = car.sim.last_impact() {
                            car.pending_hit = Some(bp_camera::crash::HitInfo {
                                normal_out: -imp.normal,
                                speed_mph: car
                                    .speed_before_mph
                                    .max(imp.closing_speed / bp_camera::MPH_TO_MPS),
                                vs_wall: true,
                            });
                            car.crash_timer = 6.0;
                        }
                    }
                    car.sim.clear_crashed();
                    if let Some(dir) = car.crash_dir.as_mut() {
                        dir.enabled = self.crash_cam_enabled;
                    }
                    let t_cam = Instant::now();
                    car.update_crash_cam(dt, n, &self.runtime);
                    car.update_takedown_cam(dt, &self.runtime);
                    car.update_hit_traffic_cam(dt, &self.runtime);
                    car.pursuit_out = None;
                    if let Some(cam) = car.pursuit_cam.as_mut() {
                        let cop = self.traffic.as_ref().and_then(|t| {
                            t.police_views()
                                .into_iter()
                                .find(|v| v.unit == cam.unit && !v.crashing)
                        });
                        // a crash (or the cop going down) ends the shot once MW's minimum has played
                        let cut = car.crash_timer > 0.0 && cam.can_end();
                        let ground = &car.ground;
                        let ray = |from: Vec3, to: Vec3| -> Option<Vec3> {
                            let d = to - from;
                            let len = d.length();
                            (len > 1e-3)
                                .then(|| {
                                    ground
                                        .raycast(from.to_array(), (d / len).to_array(), len)
                                        .map(|h| Vec3::from(h.point))
                                })
                                .flatten()
                        };
                        car.pursuit_out = match cop {
                            Some(v) if !cut => cam.update(dt, v.position, v.forward, &ray),
                            _ => None,
                        };
                        match car.pursuit_out {
                            Some(o) => car.sim_scale = car.sim_scale.min(o.sim_time_scale),
                            None => car.pursuit_cam = None,
                        }
                    }
                    car.update_speedbreaker_frame(dt);
                    self.prof
                        .add(PROF_CRASH_CAM, t_cam.elapsed().as_secs_f64() * 1e3);
                    for fx in car.fx.drain(..) {
                        match fx {
                            Fx::Collision(input) => {
                                if let Some(a) = &mut self.audio {
                                    a.collision(input);
                                }
                            }
                            Fx::ResetAudio => {
                                if let Some(a) = &mut self.audio {
                                    a.reset_vehicle();
                                }
                            }
                            Fx::Scrape(s) => self.sparks.scrape(&s),
                            Fx::CrashStep(mut c) => {
                                if matches!(c.owner, bp_spark::Owner::Player) {
                                    c.step.colour = self.streamer.paint_colours.0;
                                }
                                self.sparks.crash_step(&c);
                            }
                            Fx::Wheel(w) => self.sparks.wheel_smoke(&w),
                            Fx::Jump(j) => {
                                for d in self.sparks.jump(&j) {
                                    if let Some(dust) = &mut car.dust_fx {
                                        dust.start(d.wheel, d.point, d.normal, d.velocity);
                                    }
                                }
                            }
                            Fx::Glass(event) => {
                                if let Some(debris) = &mut car.glass_debris {
                                    debris.fire(&event, true);
                                }
                            }
                        }
                    }
                    self.sparks.update(dt, Some(&car.ground));
                    if car
                        .events
                        .as_deref_mut()
                        .is_some_and(|h| h.take_showtime_bounce())
                    {
                        // a bounce off a car: the debris, the glass, the sparks and the explosion
                        let (pos, vel) = (car.sim.pos(), car.sim.lin_vel());
                        let frame =
                            self.sparks
                                .showtime_bounce(pos, vel, self.streamer.paint_colours.0);
                        if let Some(bounce) = &mut car.bounce_fx {
                            bounce.start_next(frame, vel);
                        }
                    }
                    if let Some(host) = car.events.as_deref_mut() {
                        let mode = host.mode_kind();
                        for cue in host.take_cues() {
                            if let Some(audio) = &mut self.audio {
                                audio.on_event_cue(cue, mode);
                            }
                        }
                    }
                    self.orbit.center = car.sim.pos() + Vec3::Y * 0.8;
                    {
                        while let Some(button) = self.touch.take_signal_press() {
                            if let Some(lights) = &mut car.lights {
                                lights.state.toggle(match button {
                                    touch::Button::SignalLeft => lights::Indicator::Left,
                                    _ => lights::Indicator::Right,
                                });
                            }
                        }
                        let k = |c: KeyCode| self.keys.contains(&c);
                        let look = k(KeyCode::KeyE) as i32 as f32 - k(KeyCode::KeyQ) as i32 as f32;
                        car.look_stick = (look, 0.0);
                        car.look_back =
                            k(KeyCode::KeyB) || self.pad.frame.held(gamepad::action::LOOKBACK);
                        car.camera_cycle_held = k(KeyCode::KeyC)
                            || self.pad.frame.held(gamepad::action::CHANGEVIEW)
                            || self.touch.held(touch::Button::Camera);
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
                    if k(KeyCode::KeyW) {
                        v += fwd;
                    }
                    if k(KeyCode::KeyS) {
                        v -= fwd;
                    }
                    if k(KeyCode::KeyD) {
                        v += right;
                    }
                    if k(KeyCode::KeyA) {
                        v -= right;
                    }
                    if k(KeyCode::KeyE) {
                        v += Vec3::Y;
                    }
                    if k(KeyCode::KeyQ) {
                        v -= Vec3::Y;
                    }
                    let base = if self.cli.world {
                        80.0
                    } else {
                        self.orbit.radius * 0.5
                    };
                    let speed = if k(KeyCode::ShiftLeft) {
                        base * 5.0
                    } else {
                        base
                    };
                    f.eye += v.normalize_or_zero() * speed * dt;
                }
                self.consume_collision_events(dt);
                let mut radio_took = false;
                if let Some(car) = &self.drop {
                    let aspect = self.renderer.as_ref().map_or(16. / 9., |r| r.aspect());
                    let (view, listener) = self.camera(aspect);
                    let right = view.inverse().x_axis.truncate().normalize_or(Vec3::X);
                    let skid = (0..4)
                        .filter_map(|i| car.sim.wheel_contact(i))
                        .filter(|(_, _, _, attached)| *attached)
                        .map(|(_, _, skid, _)| skid.abs())
                        .fold(0.0f32, f32::max);
                    self.audio_road_timer += dt;
                    if self.audio_road_timer >= 0.05 {
                        self.audio_road_timer = 0.;
                        self.audio_road_surfaces = std::array::from_fn(|i| {
                            car.sim
                                .wheel_contact(i)
                                .filter(|(_, _, _, attached)| *attached)
                                .and_then(|(p, _, _, _)| {
                                    car.ground.raycast([p.x, p.y + 0.3, p.z], [0., -1., 0.], 1.)
                                })
                                .map(|hit| surface_id(hit.props))
                        });
                    }
                    let crashing = car.crash_timer > 0.;
                    if crashing && !self.was_crashing {
                        if let Some(audio) = &mut self.audio {
                            audio.on_wrecked();
                        }
                    }
                    self.was_crashing = crashing;
                    let faithful = car.sim.faithful();
                    let frame = audio::Frame {
                        road_surfaces: self.audio_road_surfaces,
                        rpm: car.sim.rpm(),
                        max_rpm: faithful.map_or(7000., |c| c.engine.attribs.max_rpm),
                        throttle: faithful.map_or(0., |c| c.controls.gas),
                        skid,
                        speed: car.sim.lin_vel().length(),
                        position: car.sim.pos().to_array(),
                        right: right.to_array(),
                        listener: listener.to_array(),
                        boosting: car
                            .meter
                            .as_ref()
                            .map_or_else(|| car.sim.boost_pressed(), |m| m.boosting()),
                        gear: car.sim.gear() as usize,
                        crashed: car.crash_timer > 0.,
                    };
                    if let Some(traffic) = &self.traffic {
                        traffic.audio_vehicles(listener, &mut self.audio_traffic);
                    } else {
                        self.audio_traffic.clear();
                    }
                    if let Some(audio) = &mut self.audio {
                        let started = Instant::now();
                        audio.tick(dt, frame);
                        audio.update_traffic(dt, frame.listener, frame.right, &self.audio_traffic);
                        let sirens: Vec<[f32; 3]> = match (&car.police, &self.traffic) {
                            (Some(_), Some(t)) => t
                                .police_views()
                                .iter()
                                .filter(|v| v.lights && !v.wrecked && !v.crashing)
                                .map(|v| v.position.to_array())
                                .collect(),
                            _ => Vec::new(),
                        };
                        audio.update_sirens(frame.listener, frame.right, &sirens);
                        // MW `Director::PursuitStart`: the spot-cop sting, and the game's sound slowed with the picture
                        audio.set_time_scale(
                            car.pursuit_out
                                .map_or(1.0, |o| o.sim_time_scale)
                                .min(car.speedbreaker.breaker_time_scale()),
                        );
                        if car.pursuit_cam_started {
                            audio.moment(
                                audio::mw_speech::moment::SOUND_FX_SELECT,
                                audio::mw_speech::moment::SPOT_COP_CAMERA.to_vec(),
                            );
                        }
                        if let Some(call) = car.police.as_ref().and_then(|h| h.radio.peek()) {
                            radio_took = audio.radio(call.event, call.params.clone());
                        }
                        self.prof.add(20, started.elapsed().as_secs_f64() * 1e3);
                    }
                }
                if radio_took {
                    if let Some(h) = self.drop.as_mut().and_then(|c| c.police.as_mut()) {
                        h.radio.pop();
                    }
                }
                // MW speedbreaker sound: the start moment and stingers, and the low-pass sweep over the game mix
                if let Some(car) = self.drop.as_mut() {
                    use vehicle_sim::speedbreaker::sound;
                    let hz = car
                        .breaker_filter
                        .update(dt, car.speedbreaker.clock_in_breaker());
                    let cues: Vec<bool> = car.speedbreaker_cues.drain(..).collect();
                    if let Some(audio) = &mut self.audio {
                        audio.set_breaker_filter(hz);
                        for on in cues {
                            audio.speedbreaker(
                                on,
                                sound::START_MOMENT,
                                if on {
                                    sound::UVES_START_SAMPLE
                                } else {
                                    sound::UVES_END_SAMPLE
                                } as u32,
                            );
                        }
                    }
                }
                if let Some(c) = self.drop.as_mut() {
                    c.pursuit_cam_started = false;
                }
                // Update rewind recorder (clear on hard crash teleport reset; record 30 Hz snapshots otherwise).
                if let Some(car) = self.drop.as_mut() {
                    if car.reset_teleported {
                        car.reset_teleported = false;
                        self.rewind.clear();
                    } else {
                        let now_crashing = car.crash_timer > 0.0
                            || car.sim.faithful().is_some_and(|f| f.crash.crashing);
                        if now_crashing {
                            self.rewind.notify_crash();
                        }
                        let _ = self.rewind.update(dt);
                        let high_res = now_crashing || prev_crashing_for_rewind || car.deform_dirty;
                        let step = car.sim.steps();
                        if self.rewind.should_record(step, high_res) {
                            if let Some(frame) = self.capture_rewind_frame() {
                                self.rewind.record(frame);
                            }
                        }
                    }
                }
                let rewind_audio = self.rewind.take_audio_state();
                if let Some(audio) = &mut self.audio {
                    audio.set_rewind(rewind_audio);
                }
                }
                let t_deform = Instant::now();
                self.upload_deformation();
                let t_collect = Instant::now();
                self.prof
                    .add(0, (t_deform - handler_start).as_secs_f64() * 1e3);
                self.prof.add(1, (t_collect - t_deform).as_secs_f64() * 1e3);
                if let Some(r) = &self.renderer {
                    let aspect = r.aspect();
                    let (vp, cam) = self.camera(aspect);
                    let draws =
                        self.collect(vp, cam, Some(Instant::now() + LOAD_BUDGET), Collect::Main);
                    // the reflection cube: all six faces the first time, then the frame's share; drawn by `render`,
                    // after the frame's own passes
                    let t_env = Instant::now();
                    let first = !self.env_primed;
                    self.env_primed = true;
                    self.update_env_cube(cam, first, Some(Instant::now()));
                    let t_render = Instant::now();
                    self.prof.add(2, (t_env - t_collect).as_secs_f64() * 1e3);
                    self.prof.add(3, (t_render - t_env).as_secs_f64() * 1e3);
                    self.drive_pfx(dt);
                    self.apply_hook_cube();
                    let ps = self.post_settings();
                    let cars = if ps.motion_blur.is_some() {
                        self.car_draws()
                    } else {
                        DrawList::default()
                    };
                    self.prof.add(15, t_render.elapsed().as_secs_f64() * 1e3);
                    if let (Some(r), Some(s)) = (&mut self.renderer, &mut self.scene) {
                        s.set_eye(cam);
                        s.set_post_settings(ps);
                        s.set_blur_casters(cars);
                        s.advance_clouds(dt);
                        s.render(r, vp, self.mode, BACKGROUND, &draws);
                        for (i, ms) in s.cpu_ms.iter().enumerate() {
                            self.prof.add(4 + i, *ms as f64);
                        }
                        for (i, ms) in s.draw_ms.iter().enumerate() {
                            self.prof.add(9 + i, *ms as f64);
                        }
                    }
                }
                let (mut uploads, mut triangles, mut instances) = (0, 0, 0);
                let (mut render_ms, mut draws, mut waits) = (0.0, 0, 0.0);
                if let Some(sc) = &self.scene {
                    self.prof.counts = sc.draw_counts;
                    (uploads, triangles, instances) = sc.take_frame_stats();
                    for (a, b) in self.prof.upload_split.iter_mut().zip(sc.take_upload_split()) {
                        *a += b;
                    }
                    render_ms = sc.cpu_ms.iter().sum::<f32>();
                    waits = sc.cpu_ms[0] + sc.cpu_ms[2];
                    draws = sc.draw_counts.iter().sum::<usize>() as u32;
                }
                let stream_ms = std::mem::take(&mut self.streamer.load_ms);
                if self.prof.on {
                    self.prof.add(PROF_STREAMING, stream_ms);
                    self.prof
                        .add(7, handler_start.elapsed().as_secs_f64() * 1e3);
                    self.prof.add(8, dt as f64 * 1e3);
                    self.prof.end_frame(uploads, triangles, instances);
                }
                let cpu_ms = handler_start.elapsed().as_secs_f32() * 1e3;
                self.last_cpu_work = (cpu_ms - waits).max(0.0) / 1e3;
                self.perf_frame(perf::Frame {
                    interval_ms,
                    cpu_ms,
                    work_ms: (cpu_ms - waits).max(0.0),
                    sim_ms: (t_deform - handler_start).as_secs_f32() * 1e3,
                    render_ms,
                    draws,
                    triangles,
                    instances,
                    stream_ms: stream_ms as f32,
                });
                if now - self.last_title > Duration::from_millis(500) {
                    self.last_title = now;
                    let avg =
                        self.frame_times.iter().sum::<f32>() / self.frame_times.len().max(1) as f32;
                    self.frame_times.clear();
                    let title = self.title(1.0 / avg.max(1e-4));
                    tracing::debug!("{title}");
                    // no title bar on Android: report the frame rate in the log every few seconds instead
                    if cfg!(target_os = "android")
                        && now - self.last_fps_log > Duration::from_secs(5)
                    {
                        self.last_fps_log = now;
                        tracing::info!("{title}");
                    }
                    if let Some(w) = &self.window {
                        w.set_title(&title);
                    }
                }
                if self.cli.fps_cap > 0.0 {
                    let period = Duration::from_secs_f32(1.0 / self.cli.fps_cap);
                    // keep the schedule, but never try to catch up after a slow frame
                    self.next_frame = (self.next_frame + period).max(handler_start);
                    let wait = self.next_frame.saturating_duration_since(Instant::now());
                    if !wait.is_zero() {
                        std::thread::sleep(wait);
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
const IDENTITY: InstanceMatrix = [
    1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
];

#[derive(Clone, Copy, PartialEq, Eq)]
enum Collect {
    Main,
    Env,
}

/// The builders `collect` fills (the camera's view and each shadow cascade's), kept so their buffers are reused.
#[derive(Default)]
struct DrawBuilders {
    main: DrawListBuilder,
    shadow: [DrawListBuilder; 3],
}

/// Bounding radius assumed for a traffic car when deciding whether it still casts a far shadow.
const TRAFFIC_CAR_RADIUS: f32 = 2.5;
/// Distances (metres, before `--lod-scale`) where traffic cars drop to the next LOD. The models' own switch distances
/// (200 and 400 m) are past the phone's traffic range, so cars would always draw at full detail.
const TRAFFIC_LOD_DISTANCES: [f32; 3] = [35.0, 80.0, 140.0];
/// The reflection cube shows the world no further than this (metres): it is 128 pixels a face.
const ENV_DRAW_DISTANCE: f32 = 450.0;
/// Culling radius (metres, before instance scale) for a world model that has not been loaded yet.
const UNKNOWN_MODEL_RADIUS: f32 = 150.0;
/// The level of detail the console draws the reflection cube with (`miEnvironmentMapLOD`).
const ENV_MAP_LOD: usize = 2;

/// A fast non-cryptographic hasher (the rustc one) for the per-instance lookups of `collect`, which run tens of
/// thousands of times a frame on keys that are already hashes or small integers: SipHash was a visible share of the frame.
#[derive(Default, Clone, Copy)]
struct FxHasher(u64);

impl std::hash::Hasher for FxHasher {
    fn write(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.write_u64(b as u64);
        }
    }
    fn write_u32(&mut self, v: u32) {
        self.write_u64(v as u64);
    }
    fn write_usize(&mut self, v: usize) {
        self.write_u64(v as u64);
    }
    fn write_u64(&mut self, v: u64) {
        self.0 = (self.0.rotate_left(5) ^ v).wrapping_mul(0x517c_c1b7_2722_0a95);
    }
    fn finish(&self) -> u64 {
        self.0
    }
}

type FastMap<K, V> = HashMap<K, V, std::hash::BuildHasherDefault<FxHasher>>;

/// The distance-sorted instance indices around a point, kept from one `collect` to the next: the camera pass and the
/// three shadow cascades of a frame all ask for the same list.
#[derive(Default)]
struct CandidateCache {
    key: Option<([u32; 3], u32)>,
    ids: Vec<u32>,
}

/// The debug environment switches `collect` consults, read once: it runs several times a frame and walks thousands of
/// instances, and an environment lookup per instance was a measurable share of the frame.
struct CollectDebug {
    hide_models: Vec<u64>,
    near: bool,
    dump_model: Option<u64>,
    hide_mesh: Option<(u64, usize)>,
    hide_car_mesh: Vec<usize>,
    list_car_meshes: bool,
}

fn collect_debug() -> &'static CollectDebug {
    static CELL: std::sync::OnceLock<CollectDebug> = std::sync::OnceLock::new();
    CELL.get_or_init(|| CollectDebug {
        hide_models: std::env::var("BP_HIDE")
            .map(|l| {
                l.split(',')
                    .filter_map(|h| u64::from_str_radix(h.trim(), 16).ok())
                    .collect()
            })
            .unwrap_or_default(),
        near: std::env::var_os("BP_NEAR").is_some(),
        dump_model: std::env::var("BP_DUMP_MODEL")
            .ok()
            .and_then(|v| u64::from_str_radix(&v, 16).ok()),
        hide_mesh: std::env::var("BP_HIDE_MESH").ok().and_then(|v| {
            let (a, b) = v.split_once(':')?;
            Some((u64::from_str_radix(a, 16).ok()?, b.parse().ok()?))
        }),
        hide_car_mesh: std::env::var("BP_HIDE_CAR_MESH")
            .ok()
            .map(|v| v.split(',').filter_map(|x| x.trim().parse().ok()).collect())
            .unwrap_or_default(),
        list_car_meshes: std::env::var_os("BP_LIST_CAR_MESHES").is_some(),
    })
}

/// Per-section CPU time of the frame loop, averaged over 120 frames and logged with each section's worst frame
/// (`BP_PROFILE=1`), along with the frame's counters: draw calls, triangles, heap allocations and GPU upload bytes.
struct Prof {
    on: bool,
    sums: [f64; PROF_NAMES.len()],
    /// The section's time in the frame being measured (several `add`s of a frame add up) and its worst frame.
    this: [f64; PROF_NAMES.len()],
    maxes: [f64; PROF_NAMES.len()],
    frames: u32,
    counts: [usize; 4],
    /// upload bytes by source over the window: textures, new meshes, rewritten vertices, instance matrices
    upload_split: [u64; 4],
    /// the fixed step's `REST_NAMES` parts over the window
    rest: [f64; REST_NAMES.len()],
    deform: [f64; DEFORM_NAMES.len()],
    /// world instances through each culling step of the camera collect, summed over the frames of the window:
    /// candidates, in a resident unit (PVS), within the draw distance, inside the view, casting a shadow
    funnel: [u64; 10],
    /// Per-frame counters (allocations, upload bytes, triangles, instances): sums and worst frame of the window.
    allocs_seen: u64,
    counter_sums: [u64; 4],
    counter_maxes: [u64; 4],
    total_frames: u64,
}

const PROF_NAMES: [&str; 26] = [
    "sim+camera",
    "deform upload",
    "collect (camera+shadows)",
    "env collect",
    "acquire",
    "encode+submit",
    "present",
    "handler total",
    "frame interval",
    "draw: pack+upload",
    "draw: shadow pass",
    "draw: scene pass",
    "draw: post+env faces",
    "draw: finish",
    "draw: submit",
    "pfx+post settings",
    "traffic",
    "streaming loads",
    "car step",
    "crash camera",
    "audio update",
    "step: car physics",
    "step: traffic sim",
    "step: police",
    "step: rest",
    "fixed steps",
];
const PROF_TRAFFIC: usize = 16;
const PROF_STREAMING: usize = 17;
const PROF_CAR_STEP: usize = 18;
const PROF_CRASH_CAM: usize = 19;
/// The four `DropCar::step_ms` parts, then the number of fixed steps run.
const PROF_STEP_PARTS: usize = 21;
const PROF_STEPS: usize = 25;
/// Radius (m) of the world regions loose-panel queries are answered from within a tick: a hinged panel's whole swing
/// (bonnet or door, about 2 m from its hinge) fits one region.
const PART_QUERY_REGION: f32 = 4.0;

/// `DropCar::deform_contacts` by part: sensor contacts (non-faithful car), the deformation solve, loose panels, wheels,
/// free (torn-off) parts, glass events and the rest.
const DEFORM_NAMES: [&str; 6] = ["sensors", "solve", "loose panels", "wheels", "free parts", "glass+audio"];

/// The fixed step's parts outside car physics, traffic and police (`DropCar::rest_ms`).
const REST_NAMES: [&str; 14] = [
    "boost+skin copy",
    "deform contacts",
    "grip",
    "skids+fx+lights+glow",
    "glass debris",
    "debris bodies",
    "resolve debris",
    "reconcile world",
    "world interactions",
    "after step",
    "stunts+observe",
    "gameplay+boost",
    "trace+camera",
    "events",
];
const COUNTER_NAMES: [&str; 4] = ["allocations", "upload KB", "triangles", "instances"];

impl Prof {
    fn new() -> Self {
        Self {
            on: std::env::var_os("BP_PROFILE").is_some(),
            sums: [0.0; PROF_NAMES.len()],
            this: [0.0; PROF_NAMES.len()],
            maxes: [0.0; PROF_NAMES.len()],
            frames: 0,
            counts: [0; 4],
            upload_split: [0; 4],
            rest: [0.0; REST_NAMES.len()],
            deform: [0.0; DEFORM_NAMES.len()],
            funnel: [0; 10],
            allocs_seen: platform::alloc_count::allocations(),
            counter_sums: [0; 4],
            counter_maxes: [0; 4],
            total_frames: 0,
        }
    }

    fn add(&mut self, i: usize, ms: f64) {
        self.sums[i] += ms;
        self.this[i] += ms;
    }

    /// Ends the frame; `upload_bytes`, `triangles` and `instances` are the renderer's counts for it.
    fn end_frame(&mut self, upload_bytes: u64, triangles: u64, instances: u64) {
        let allocs = platform::alloc_count::allocations();
        let counters = [
            allocs - self.allocs_seen,
            upload_bytes / 1024,
            triangles,
            instances,
        ];
        self.allocs_seen = allocs;
        for i in 0..4 {
            self.counter_sums[i] += counters[i];
            self.counter_maxes[i] = self.counter_maxes[i].max(counters[i]);
        }
        // a frame over twice the budget after start-up: say where its time went
        self.total_frames += 1;
        if self.total_frames > 240 && self.this[8] > 16.0 {
            let parts: Vec<String> = PROF_NAMES
                .iter()
                .zip(&self.this)
                .filter(|(_, t)| **t > 1.0)
                .map(|(l, t)| format!("{l} {t:.1}"))
                .collect();
            tracing::info!(
                "spike frame {}: {}; allocations {}, upload KB {}",
                self.total_frames,
                parts.join(", "),
                counters[0],
                counters[1]
            );
        }
        for (m, t) in self.maxes.iter_mut().zip(&mut self.this) {
            *m = m.max(*t);
            *t = 0.0;
        }
        self.frames += 1;
        if self.frames >= 120 {
            let n = self.frames as f64;
            let parts: Vec<String> = PROF_NAMES
                .iter()
                .zip(self.sums.iter().zip(&self.maxes))
                .map(|(l, (s, m))| format!("{l} {:.2}/{:.2}", s / n, m))
                .collect();
            let counters: Vec<String> = COUNTER_NAMES
                .iter()
                .zip(self.counter_sums.iter().zip(&self.counter_maxes))
                .map(|(l, (s, m))| format!("{l} {:.0}/{m}", *s as f64 / n))
                .collect();
            tracing::info!("cpu ms per frame avg/max (of {}): {}; per frame avg/max: {}; draw calls camera/shadow0/1/2 {:?}", self.frames, parts.join(", "), counters.join(", "), self.counts);
            let f: Vec<u64> = self.funnel.iter().map(|v| v / self.frames as u64).collect();
            tracing::info!("culling funnel per frame: candidates {}, resident (PVS) {}, within draw distance {}, in view {}, shadow casters {}; traffic parts in view {} / drawn meshes camera {} shadow {}; prop meshes camera {} shadow {}", f[0], f[1], f[2], f[3], f[4], f[5], f[6], f[7], f[8], f[9]);
            let u = self.upload_split.map(|b| b as f64 / n / 1024.0);
            tracing::info!("upload KB per frame: textures {:.0}, new meshes {:.0}, rewritten vertices {:.0}, instances {:.0}", u[0], u[1], u[2], u[3]);
            self.upload_split = [0; 4];
            let ticks = self.sums[PROF_STEPS].max(1.0);
            let parts: Vec<String> = REST_NAMES.iter().zip(&self.rest).map(|(l, ms)| format!("{l} {:.3}", ms / ticks)).collect();
            tracing::info!("fixed step rest per tick ms ({ticks:.0} ticks): {}", parts.join(", "));
            self.rest = [0.0; REST_NAMES.len()];
            let parts: Vec<String> = DEFORM_NAMES.iter().zip(&self.deform).map(|(l, ms)| format!("{l} {:.3}", ms / ticks)).collect();
            tracing::info!("deform contacts per tick ms: {}", parts.join(", "));
            self.deform = [0.0; DEFORM_NAMES.len()];
            self.funnel = [0; 10];
            self.sums = [0.0; PROF_NAMES.len()];
            self.maxes = [0.0; PROF_NAMES.len()];
            self.counter_sums = [0; 4];
            self.counter_maxes = [0; 4];
            self.frames = 0;
        }
    }
}

/// Frame pacing of a run: mean, median, 99th and 99.9th percentile and worst frame time, and the 1% and 0.1% lows
/// (the frame rate of the slowest 1% / 0.1% of frames). The first `skip` frames (start-up loading) are left out.
fn frame_summary(frames: &[f32], skip: usize) -> String {
    let mut t: Vec<f32> = frames.iter().skip(skip).map(|s| s * 1e3).collect();
    if t.is_empty() {
        return "no frames".into();
    }
    t.sort_by(|a, b| a.total_cmp(b));
    let n = t.len();
    let pct = |p: f64| t[((n as f64 * p) as usize).min(n - 1)];
    let low = |share: f64| {
        let k = ((n as f64 * share).ceil() as usize).max(1);
        1000.0 / (t[n - k..].iter().sum::<f32>() / k as f32)
    };
    let mean = t.iter().sum::<f32>() / n as f32;
    let over = t.iter().filter(|&&x| x > 1000.0 / 120.0).count();
    format!(
        "{n} frames: mean {mean:.2} ms ({:.0} fps), p50 {:.2}, p95 {:.2}, p99 {:.2}, p99.9 {:.2}, max {:.2} ms; 1% low {:.0} fps, 0.1% low {:.0} fps; {over} frames ({:.1}%) over 8.33 ms",
        1000.0 / mean,
        pct(0.5),
        pct(0.95),
        pct(0.99),
        pct(0.999),
        t[n - 1],
        low(0.01),
        low(0.001),
        over as f64 * 100.0 / n as f64
    )
}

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
    /// soup id -> bounding sphere of its ground mesh, for culling
    ground_bounds: HashMap<u32, (Vec3, f32)>,
}

const COLOUR_MODES: [&str; 6] = [
    "walkability",
    "props byte 0",
    "props byte 1",
    "props byte 2",
    "props byte 3",
    "tail byte 0",
];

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
    [
        (r * 220.0 + 30.0) as u8,
        (g * 220.0 + 30.0) as u8,
        (b * 220.0 + 30.0) as u8,
        255,
    ]
}

fn load_collision(inst: &Install) -> Result<CollisionWorld> {
    let file = inst
        .file_index("WORLDCOL.BIN")
        .context("WORLDCOL.BIN missing")?;
    let mut w = CollisionWorld::default();
    let mut lists = Vec::new();
    for id in inst.ids_of_type(file, 0x43)? {
        let l = inst.load(id, Some(file))?;
        match collision_bp::parse_soup_list(&l.main) {
            Ok(mut list) => {
                if bp_world::flip::enabled() {
                    list.rotate_y180();
                }
                lists.push(list)
            }
            // City overrides address polygons by list order, so a list that fails to parse would shift them.
            Err(e) if bp_world::city::active().is_some() => {
                bail!("collision list {id:#x}: {e} (needed by --city-overrides)")
            }
            Err(e) => tracing::warn!("collision list {id:#x}: {e}"),
        }
    }
    if let Some(ov) = bp_world::city::active() {
        let extra = bp_world::city::apply_collision(&mut lists, ov);
        lists.push(extra);
    }
    for list in lists {
        w.add_list(list);
    }
    tracing::info!(
        "collision: {} soups, {} triangles",
        w.soup_count(),
        w.triangle_count()
    );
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
            let (u, v) = (
                Vec3::from(t[1]) - Vec3::from(t[0]),
                Vec3::from(t[2]) - Vec3::from(t[0]),
            );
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
                vertices.push(Vertex {
                    pos: q,
                    nrm: n.to_array(),
                    uv: [0.0, 0.0],
                    color: col,
                    uv1: [0.0, 0.0],
                    tan: [0.0; 3],
                    bone: [0; 4],
                    bone_w: [0; 4],
                });
            }
            indices.extend([base, base + 1, base + 2]);
        }
    }
    MeshData {
        vertices,
        indices,
        slots: [Some(WHITE_TEXTURE), None, None, None],
        cutout: false,
        blend: false,
        detail: false,
        tint: false,
        material: MeshMaterial::default(),
        technique: None,
        material_values: Vec::new(),
        gpu_damage: false,
        tech_textures: [None; renderer::scene::TECH_TEXTURES],
    }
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
            let (u, v) = (
                Vec3::from(t[1]) - Vec3::from(t[0]),
                Vec3::from(t[2]) - Vec3::from(t[0]),
            );
            let mut n = u.cross(v).normalize_or_zero();
            if n.y < 0.0 {
                n = -n;
            }
            if n.y < 0.6 {
                continue; // walls and steep faces
            }
            let base = vertices.len() as u32;
            for q in t {
                vertices.push(Vertex {
                    pos: [q[0], q[1] - 0.06, q[2]],
                    nrm: n.to_array(),
                    uv: [0.0, 0.0],
                    color: [58, 58, 62, 255],
                    uv1: [0.0, 0.0],
                    tan: [0.0; 3],
                    bone: [0; 4],
                    bone_w: [0; 4],
                });
            }
            indices.extend([base, base + 1, base + 2]);
        }
    }
    MeshData {
        vertices,
        indices,
        slots: [Some(WHITE_TEXTURE), None, None, None],
        cutout: false,
        blend: false,
        detail: false,
        tint: false,
        material: MeshMaterial::default(),
        technique: None,
        material_values: Vec::new(),
        gpu_damage: false,
        tech_textures: [None; renderer::scene::TECH_TEXTURES],
    }
}

fn vehicle_trace_csv_header() -> String {
    let mut out = String::from("step,px,py,pz,qx,qy,qz,qw,vx,vy,vz,wx,wy,wz,comp0,comp1,comp2,comp3,fwd_speed,gear,rpm,steer,impacts,crashed,contacts,deliveries,hardest_closing");
    for i in 0..4 {
        for field in [
            "on_ground",
            "close",
            "line_valid",
            "traction",
            "detached",
            "hit_x",
            "hit_y",
            "hit_z",
            "normal_x",
            "normal_y",
            "normal_z",
            "line_distance",
            "hub_local_y",
            "rest_local_y",
            "radius",
            "down_limit",
            "up_limit",
        ] {
            out.push_str(&format!(",wheel{i}_{field}"));
        }
    }
    out.push('\n');
    out
}

fn parse_pair(s: &str) -> Option<(f32, f32)> {
    let v: Vec<f32> = s.split(',').filter_map(|t| t.trim().parse().ok()).collect();
    (v.len() == 2).then(|| (v[0], v[1]))
}

fn parse_aster_probe_at(s: &str) -> std::result::Result<[f32; 3], String> {
    let values: Vec<f32> = s
        .split(',')
        .map(|v| v.trim().parse::<f32>())
        .collect::<std::result::Result<_, _>>()
        .map_err(|_| "expected finite x,y,z surface coordinates".to_string())?;
    if values.len() != 3 || values.iter().any(|v| !v.is_finite()) {
        return Err("expected finite x,y,z surface coordinates".to_string());
    }
    Ok([values[0], values[1], values[2]])
}

pub fn run() -> Result<()> {
    // `--quality NAME` becomes its preset's switches, ahead of the rest (which still override them)
    let cli = Cli::parse_from(quality::expand_preset(std::env::args().collect()).map_err(anyhow::Error::msg)?);
    let config = platform::config::Config::load_default();
    let _log = platform::logging::init(
        cli.log_dir
            .as_deref()
            .or(config.log_dir.as_deref())
            .unwrap_or(std::path::Path::new("logs")),
        "bp_viewer",
    );
    let game_dir = cli.game_dir.clone().or(config.game_dir);
    run_cli(cli, game_dir, EventLoop::new)
}

/// Path of the Aster Bay variant `name` from the registry at `registry`:
/// `{"variants": {"<name>": {"package": "<road-network.json path or null>", "description": "..."}}}`.
fn resolve_aster_world(registry: &std::path::Path, name: &str) -> Result<PathBuf> {
    let text = std::fs::read(registry).with_context(|| {
        format!(
            "Aster world registry {} (write it with `python -m map_pipeline registry`)",
            registry.display()
        )
    })?;
    let v: serde_json::Value = serde_json::from_slice(&text)?;
    let entry = &v["variants"][name];
    anyhow::ensure!(
        !entry.is_null(),
        "unknown Aster world {name:?}; registry {} has {:?}",
        registry.display(),
        v["variants"]
            .as_object()
            .map(|o| o.keys().cloned().collect::<Vec<_>>())
            .unwrap_or_default()
    );
    let package = entry["package"].as_str().with_context(|| {
        format!(
            "Aster world {name:?} has no package: {}",
            entry["description"].as_str().unwrap_or("")
        )
    })?;
    let path = PathBuf::from(package);
    let path = if path.is_relative() {
        registry
            .parent()
            .unwrap_or(std::path::Path::new("."))
            .join(path)
    } else {
        path
    };
    anyhow::ensure!(
        path.exists(),
        "Aster world {name:?}: {} does not exist (generate it first)",
        path.display()
    );
    tracing::info!("Aster world {name}: {}", path.display());
    Ok(path)
}

/// Load what `cli` asks for, then run the window on the event loop `event_loop` makes (the platform's own builder on
/// Android).
fn run_cli(
    mut cli: Cli,
    game_dir: Option<PathBuf>,
    event_loop: impl FnOnce() -> Result<EventLoop<()>, winit::error::EventLoopError>,
) -> Result<()> {
    if let Some(name) = cli.aster_world.clone() {
        cli.aster_bay = Some(resolve_aster_world(&cli.aster_worlds, &name)?);
    }
    if cli.aster_bay.is_some() {
        anyhow::ensure!(
            cli.aster_probe_at.is_none() || cli.dump_vehicle.is_some() || cli.screenshot.is_some(),
            "--aster-probe-at is limited to --dump-vehicle or --screenshot diagnostics"
        );
        anyhow::ensure!(
            !cli.traffic
                && !cli.traffic_spawn_preview
                && !cli.traffic_motion_preview
                && !cli.static_traffic_preview
                && !cli.traffic_impact_test
                && cli.opponents == 0,
            "Aster Bay has no authored traffic adapter yet; remove retail traffic options"
        );
        anyhow::ensure!(
            cli.event.is_none() && !cli.event_test && !cli.list_events,
            "Aster Bay has no authored event catalog yet; remove retail event options"
        );
        anyhow::ensure!(
            cli.aster_chunk_size.is_finite()
                && (64.0..=2048.0).contains(&cli.aster_chunk_size)
                && cli.aster_terrain_step.is_finite()
                && (4.0..=128.0).contains(&cli.aster_terrain_step),
            "Aster Bay chunk size must be 64..2048 m and terrain step 4..128 m"
        );
        cli.world = true;
        cli.drop_car = true;
        cli.no_traffic = true;
        cli.no_pvs = true;
        // `--police` runs a police-only traffic fleet (no retail lanes are streamed in Aster Bay)
        if cli.drop_height == 8.0 {
            cli.drop_height = 0.15;
        }
    }
    if cli.flip_map {
        if cli.aster_bay.is_some() {
            tracing::warn!("--flip-map applies to the retail world only; ignored for Aster Bay");
        } else {
            bp_world::flip::set(true);
            // The default downtown start, carried into the turned map.
            if cli.at.is_none() {
                cli.at = Some("-2040,1060".into());
                cli.car_heading += 180.0;
                cli.yaw += 180.0;
            }
        }
    }
    if let Some(path) = &cli.city_overrides {
        anyhow::ensure!(
            cli.aster_bay.is_none(),
            "--city-overrides applies to the retail world only"
        );
        let ov = bp_world::city::activate(path).with_context(|| path.display().to_string())?;
        tracing::info!(
            "city overrides: {} ({} removed, {} moved, {} added)",
            path.display(),
            ov.removed.len(),
            ov.moved.len(),
            ov.added.len()
        );
        // Start in the kept area: the overrides carry a spawn when the retail one was cut away.
        if let (None, Some((p, d))) = (&cli.at, ov.spawn) {
            cli.at = Some(format!("{},{}", p[0], p[2]));
            cli.car_heading = d[0].atan2(d[2]).to_degrees();
            cli.yaw = cli.car_heading;
        }
    }
    let root = install::detect(game_dir.as_deref())
        .context("no Burnout Paradise install found (use --game-dir)")?;
    // The install index lives for the whole process; leaking it keeps the loader simple.
    let inst: &'static Install = Box::leak(Box::new(Install::open(&root)?));
    if cli.list_events {
        print!(
            "{}",
            events::list_events(&events::load_catalog_logged(inst))
        );
        return Ok(());
    }
    if !cli.legacy_shading {
        techniques::set_cache(&cli.shader_cache);
    }
    match techniques::load(&root) {
        Ok(t) => {
            let _ = TECHNIQUES.set(t);
        }
        Err(e) => tracing::warn!("shader techniques unavailable ({e:#}); no specular"),
    }
    let hide_white = !cli.show_white;
    if let Some(out) = &cli.bwe_retail_library {
        return retail_library::run(inst, out);
    }
    if let Some(out) = &cli.export_world {
        return world_export::run(
            inst,
            out,
            cli.at.as_deref().and_then(parse_pair),
            cli.export_radius,
            hide_white,
        );
    }

    let mut orbit = Orbit {
        yaw: cli.yaw,
        pitch: cli.pitch,
        dist: 10.0,
        center: Vec3::ZERO,
        radius: 5.0,
        near: 0.25,
        far: 100.0,
    };
    let mut fly = None;
    let content = if let Some(path) = &cli.aster_bay {
        if let Some(out) = &cli.bwe_export {
            world_editor::begin(out)?;
        }
        let mut world =
            aster_bay::AsterWorld::load(path, cli.aster_chunk_size, cli.aster_terrain_step, inst)?;
        if cli.bwe_export.is_some() {
            world_editor::finish(&world, path)?;
            return Ok(());
        }
        world.set_editor_quality(cli.lod_scale, cli.min_size);
        let spawn = cli
            .at
            .as_deref()
            .and_then(parse_pair)
            .map_or(world.spawn(), |at| world.spawn_at(at.0, at.1));
        let at = cli.aster_probe_at.unwrap_or(spawn.position);
        cli.at = Some(format!("{},{}", at[0], at[2]));
        if cli.car_heading == 0.0 {
            cli.car_heading = spawn.heading_radians.to_degrees();
        }
        orbit.radius = 200.0;
        Content::Authored(world)
    } else if cli.world {
        let world = WorldIndex::build(inst)?;
        let (x, z) = cli
            .at
            .as_deref()
            .and_then(parse_pair)
            .unwrap_or((2040.0, -1060.0));
        // Ground estimate: median y of instances near the start point.
        let mut ids = Vec::new();
        world.query(x, z, 120.0, &mut ids);
        let mut ys: Vec<f32> = ids
            .iter()
            .map(|&i| world.instances[i as usize].position[1])
            .collect();
        ys.sort_by(|a, b| a.total_cmp(b));
        let ground = ys.get(ys.len() / 2).copied().unwrap_or(0.0);
        tracing::info!(
            "start ({x}, {z}), ground estimate y={ground:.1}, {} instances nearby",
            ids.len()
        );
        fly = Some(Fly {
            eye: Vec3::new(x, ground + cli.height, z),
            yaw: cli.yaw,
            pitch: cli.pitch,
        });
        orbit.radius = 200.0;
        Content::World(world)
    } else {
        let parts = vehicle_parts(inst, &cli.vehicle, !cli.no_wheels)?;
        // Frame the vehicle: bounds from the parts' model spheres.
        let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
        let mut probe = ModelLoader::new(inst);
        for p in &parts {
            if let Some(m) = probe.load(p.model, p.file, 0) {
                let c = p
                    .matrix
                    .transform_point3(Vec3::new(m.sphere[0], m.sphere[1], m.sphere[2]));
                let s = p
                    .matrix
                    .x_axis
                    .truncate()
                    .length()
                    .max(p.matrix.y_axis.truncate().length())
                    .max(p.matrix.z_axis.truncate().length());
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
        let (x, z) = cli
            .at
            .as_deref()
            .and_then(parse_pair)
            .unwrap_or((2040.0, -1060.0));
        let (ground, ray_height) = match &content {
            Content::Authored(world) => (
                world.collision_world(),
                cli.aster_probe_at
                    .map_or_else(|| world.spawn_at(x, z).position[1] + 3.0, |p| p[1] + 0.8),
            ),
            _ => (load_collision(inst)?, 600.0),
        };
        tracing::info!(
            "world collision: {} soups, {} triangles",
            ground.soup_count(),
            ground.triangle_count()
        );
        let hit = ground
            .raycast([x, ray_height, z], [0.0, -1.0, 0.0], 2000.0)
            .with_context(|| format!("no ground under ({x}, {z})"))?;
        tracing::info!(
            "ground at ({x}, {z}): y={:.2}, normal={:?}",
            hit.point[1],
            hit.normal
        );
        let body = vehicle_parts(inst, &cli.vehicle, false)?;
        let glass_file = inst
            .file_index(&format!("VEHICLES/{}", cli.vehicle))
            .context("vehicle bundle missing")?;
        let glass_spec_id = *inst
            .ids_of_type(glass_file, TYPE_SPEC)?
            .first()
            .context("vehicle graphics spec missing")?;
        let glass_spec_raw = inst.load(glass_spec_id, Some(glass_file))?;
        let glass_spec =
            bp_model::GraphicsSpec::parse(&glass_spec_raw.main, &glass_spec_raw.imports)?;
        let fractured_glass = glass_spec
            .fractured_glass
            .into_iter()
            .map(|g| {
                (
                    (g.part_type - 16) as usize,
                    g.body_part,
                    Placed {
                        model: g.model,
                        file: glass_file,
                        matrix: Mat4::from_cols_array(&g.matrix),
                    },
                )
            })
            .collect();
        let (wheel_model, _, wheel_file, placements) = wheel_info(inst, &cli.vehicle)?;
        let wheels = placements
            .iter()
            .enumerate()
            .map(|(i, w)| vehicle_sim::WheelDef {
                hub: Vec3::from(w.position),
                radius: w.scale[1] * 0.5,
                steered: i < 2,
                driven: i >= 2,
            })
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
            params.long_force_height = h
                .bodyroll
                .get("WheelLongForceHeightOffset")
                .unwrap_or(params.long_force_height);
            params.lat_force_height = h
                .bodyroll
                .get("WheelLatForceHeightOffset")
                .unwrap_or(params.lat_force_height);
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
                steering: h.steering_params().map_or_else(
                    vehicle_sim::SteeringParams::placeholder,
                    |s| vehicle_sim::SteeringParams {
                        max_angle: s.max_angle.to_radians(),
                        min_angle: s.min_angle.to_radians(),
                        speed_for_max: s.speed_for_max_angle * 0.44704,
                        speed_for_min: s.speed_for_min_angle * 0.44704,
                        rate: 5.0,
                    },
                ),
                front_tyre: h
                    .front_tyre()
                    .map_or_else(vehicle_sim::TyreParams::placeholder_front, tyre_params),
                rear_tyre: h
                    .rear_tyre()
                    .map_or_else(vehicle_sim::TyreParams::placeholder_rear, tyre_params),
            });
            if let Some(dp) = h.drift_params() {
                let dp = drift_params(dp);
                sim.drift_model = Some(vehicle_sim::DriftModel {
                    state: vehicle_sim::drift::DriftState::new(&dp),
                    params: dp,
                });
            }
            if let Some(b) = h.boost_params() {
                let half_length =
                    sim.wheels.iter().map(|w| w.hub.z.abs()).fold(0.0, f32::max) + 0.5;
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
                sim.boost_model = Some(vehicle_sim::BoostModel {
                    params,
                    state: vehicle_sim::boost::BoostState::new(),
                });
            }
            tracing::info!(
                "handling: mass {} kg, engine {} Nm / {} rpm, gears {:?}, diff {}, steering {:?}",
                h.mass,
                e.max_torque,
                e.max_rpm,
                e.gear_ratios,
                e.differential,
                h.steering_params()
            );
        }
        let auto_input = vehicle_sim::any_car::DriverInput {
            throttle: cli.auto_throttle,
            brake: cli.auto_brake,
            steer: cli.auto_steer,
            handbrake: false,
            boost: cli.auto_boost,
        };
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
            // chassis bottom 0.3 m above the road and a roof about 1.3 m above it (placeholders: the
            // original's body box is not decoded; the faithful car takes its box from the sensors).
            let half_w = hubs.iter().map(|h| h.x.abs()).fold(0.0, f32::max) + 0.15;
            let half_l = hubs.iter().map(|h| h.z.abs()).fold(0.0, f32::max) + 0.75;
            let shape = vehicle_sim::crash::BodyShape {
                lo: Vec3::new(-half_w, 0.3 - com_h, -half_l),
                hi: Vec3::new(half_w, 1.3 - com_h, half_l),
            };
            // the car's own world-contact data (collision record: CrashSpeed; restitution 0 and mu 0.4
            // from the original's world material, see crash::CrashParams::from_collision_mph). The
            // 150 mph default applies when the vault has no collision record (VehicleAttribs.cpp:683).
            let params = handling.as_ref().ok().map_or_else(
                vehicle_sim::crash::CrashParams::placeholder,
                |h| {
                    vehicle_sim::crash::CrashParams::from_collision_mph(
                        h.crash_speed_mph()
                            .unwrap_or(vehicle_sim::crash::DEFAULT_CRASH_SPEED_MPH),
                    )
                },
            );
            let model = vehicle_sim::crash::CrashModel::new(shape, params);
            match &mut sim {
                vehicle_sim::any_car::AnyCar::Legacy(s) => s.crash_model = Some(model),
                vehicle_sim::any_car::AnyCar::Faithful(c) => c.crash_model = Some(model),
            }
        }
        sim.set_pose(
            Vec3::new(x, hit.point[1] + com_h + cli.drop_height, z),
            glam::Quat::from_rotation_y(cli.car_heading.to_radians()),
        );
        tracing::info!(
            "car dropped from {:.1} m above the road, rest CoM height {com_h:.3} m",
            cli.drop_height
        );
        if let Some(car) = sim.faithful_mut().filter(|_| cli.start_speed != 0.0) {
            car.body.lin = car.body.z_axis() * cli.start_speed;
            for (w, s) in car.wheels.iter_mut().zip(&car.susp.wheels) {
                w.omega = cli.start_speed / s.radius;
            }
        }
        orbit.center = sim.pos();
        orbit.dist = cli.dist.unwrap_or(9.0);
        orbit.near = 0.3;
        orbit.far = cli.draw_distance * 2.0 + 200.0;
        fly = cli.fly_at.map(|e| Fly {
            eye: Vec3::from(e),
            yaw: cli.yaw,
            pitch: cli.pitch,
        });
        let camera_params = load_camera(inst, &cli.vehicle).map_or_else(
            || {
                tracing::warn!(
                    "no chase-camera record for {}; using placeholder tuning",
                    cli.vehicle
                );
                bp_camera::ChaseParams::placeholder()
            },
            |v| bp_camera::ChaseParams::from_record(&v),
        );
        let deform_state = (!cli.legacy_physics)
            .then(|| load_deform_spec(inst, &cli.vehicle))
            .flatten()
            .map(bp_deform::solve::DeformState::new);
        let mut ik_of_mesh = vec![None; body.len()];
        if let Some(d) = &deform_state {
            if std::env::var_os("BP_LOCATOR_LOG").is_some() {
                for l in &d.spec.generic_locators {
                    tracing::info!(
                        "locator type {} at {:.3?} axes z {:.2?} y {:.2?}",
                        l.tag_type,
                        l.matrix[3],
                        &l.matrix[2][..3],
                        &l.matrix[1][..3]
                    );
                }
            }
            for (i, p) in d.spec.parts.iter().enumerate() {
                if p.mesh_id >= 0 && (p.mesh_id as usize) < ik_of_mesh.len() {
                    ik_of_mesh[p.mesh_id as usize] = Some(i);
                }
            }
        }
        let model_offset = deform_state
            .as_ref()
            .map_or(Vec3::new(0.0, com_h, 0.0), |d| {
                Vec3::from(d.spec.mesh_offset)
            });
        if let (Some(d), Some(car)) = (&deform_state, sim.faithful_mut()) {
            // body contacts and crashes now come from the deformation sensors
            car.crash_model = None;
            let origin = Vec3::from(d.spec.mesh_offset) - model_offset;
            let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
            for s in &d.spec.sensors {
                let c = Vec3::from(s.offset) + origin;
                lo = lo.min(c - Vec3::splat(s.radius));
                hi = hi.max(c + Vec3::splat(s.radius));
            }
            if lo.x < hi.x {
                car.crash_box = vehicle_sim::crash_state::CrashBox { min: lo, max: hi };
                tracing::info!("crash box from the sensors: {lo:.2?} .. {hi:.2?}");
            }
        }
        tracing::info!(
            "chase camera: pivot y {:.2} z {:.2} (+{:.2}), down angle {:.1} deg, fov {:.1}",
            camera_params.pivot_y,
            camera_params.pivot_z,
            camera_params.pivot_z_offset,
            camera_params.down_angle,
            camera_params.fov
        );
        let mut camera = bp_camera::ChaseCamera::new(camera_params);
        let camera_data = load_camera_data(inst);
        let car_fx = car_fx(inst, deform_state.as_ref());
        let glass_install = cli
            .glass_data_dir
            .as_ref()
            .map(|root| Install::open(root))
            .transpose()?;
        let glass_assets = glass_install.as_ref().unwrap_or(inst);
        let glass_debris = match glass::Debris::load(glass_assets) {
            Ok(debris) => Some(debris),
            Err(e) => {
                tracing::warn!("native glass debris unavailable: {e:#}");
                None
            }
        };
        let glass_fx = match fx::load_effect(glass_assets, fx::GLASS_SHATTER) {
            Ok(loaded) => Some(fx::GlassFx::new(&loaded)),
            Err(e) => {
                tracing::warn!("glass shatter unavailable: {e:#}");
                None
            }
        };
        let dust_fx = match fx::load_effect(glass_assets, fx::LANDING_DUST) {
            Ok(loaded) => Some(fx::DustFx::new(&loaded, 4)),
            Err(e) => {
                tracing::warn!("landing dust unavailable: {e:#}");
                None
            }
        };
        let bounce_fx = match fx::load_effect(glass_assets, fx::SHOWTIME_BOUNCE) {
            Ok(loaded) => Some(fx::DustFx::new(&loaded, 3)),
            Err(e) => {
                tracing::warn!("showtime bounce effect unavailable: {e:#}");
                None
            }
        };
        let deform_state_for_lights = deform_state
            .as_ref()
            .filter(|d| !d.spec.light_locators.is_empty())
            .and_then(|d| match lights::Lights::load(inst) {
                Ok(mut lights) => {
                    lights.state.set_indicator(cli.indicator);
                    tracing::info!(
                        "vehicle lights: {} authored locators; Z left, X right, I off",
                        d.spec.light_locators.len()
                    );
                    Some(lights)
                }
                Err(e) => {
                    tracing::warn!("vehicle lights unavailable: {e}");
                    None
                }
            });
        let deform_half = deform_state.as_ref().map_or(Vec3::new(0.9, 0.6, 2.3), |d| {
            Vec3::from(d.spec.handling_body_dimensions)
        });
        if let Some(shake) = camera_data
            .as_deref()
            .and_then(|d| bp_ice::shake_take(d, 2))
        {
            let keys = (0..shake.num_keys(11))
                .map(|k| {
                    [
                        shake.float(bp_ice::el::SHAKE_QUAT_X, k),
                        shake.float(bp_ice::el::SHAKE_QUAT_Y, k),
                        shake.float(bp_ice::el::SHAKE_QUAT_Z, k),
                    ]
                })
                .collect();
            camera.set_boost_shake(keys);
        }
        let (reset_sections, reset_lookup) = load_reset_sections(inst);
        drop = Some(DropCar {
            authored_spawn: match &content {
                Content::Authored(w) => {
                    let p = w.spawn_at(x, z);
                    Some((
                        Vec3::from(p.position),
                        Vec3::new(p.heading_radians.sin(), 0., p.heading_radians.cos()),
                    ))
                }
                _ => None,
            },
            authored_recoveries: 0,
            fx: Vec::with_capacity(128),
            ik_of_mesh,
            parts_configured: false,
            glass_of: HashMap::new(),
            glass_strength: [0.0; 8],
            fractured_glass,
            frozen: HashMap::new(),
            deform: deform_state,
            crash_timer: 0.0,
            vehicle_damage: Default::default(),
            pre_velocity: Vec3::ZERO,
            drive_trail: Default::default(),
            crash_step: 0,
            reset_sections,
            reset_lookup,
            reset_track: Default::default(),
            under_section: None,
            reset_manager: Default::default(),
            crash_dir: camera_data
                .clone()
                .map(bp_camera::crash::CrashDirector::new),
            pending_hit: None,
            car_contact: None,
            crash_other: None,
            killer: None,
            revenge_from: Vec::new(),
            crash_out: None,
            takedown_dir: camera_data
                .clone()
                .map(bp_camera::takedown::TakedownDirector::new),
            takedown_out: None,
            pursuit_cam: None,
            pursuit_out: None,
            pursuit_cam_started: false,
            cop_takedown_tick: None,
            drive_time_limits: handling
                .as_ref()
                .ok()
                .map_or(DRIVE_TIME_LIMITS_FALLBACK, |h| {
                    let l = |n: &str, d: f32| h.base.get(n).unwrap_or(d);
                    let f = DRIVE_TIME_LIMITS_FALLBACK;
                    [
                        l("DriveTimeDeformLimitX", f[0]),
                        l("DriveTimeDeformLimitPosZ", f[1]),
                        l("DriveTimeDeformLimitNegZ", f[2]),
                        l("DriveTimeDeformLimitNegY", f[3]),
                    ]
                }),
            takedown_victim: None,
            shutdown_pending: Vec::new(),
            pending_hook: None,
            hit_traffic: Default::default(),
            hit_traffic_pose: None,
            intro_dir: camera_data
                .clone()
                .map(bp_camera::intro::IntroDirector::new),
            intro_out: None,
            sim_scale: 1.0,
            max_speed_mph: handling.as_ref().ok().map_or(170.0, |h| h.max_speed),
            graphics_com_offset: handling.as_ref().ok().and_then(|h| {
                Some(Vec3::new(
                    0.0,
                    h.base.at_offset(0x24)?,
                    h.base.at_offset(0x28)?,
                ))
            }),
            half_extents: deform_half,
            speed_before_mph: 0.0,
            deform_dirty: false,
            deform_uploaded: None,
            prev_skin: None,
            stunts: vehicle_sim::stunts::StuntDetector::default(),
            meter: load_car_boost_meter(inst, &cli.vehicle)
                .filter(|_| std::env::var_os("BP_NO_METER").is_none()),
            boost_fx: hud::logic::BoostFx::default(),
            boost_button: cli.auto_boost,
            speedbreaker: Default::default(),
            speedbreaker_held: false,
            speedbreaker_auto: cli.auto_speedbreaker,
            breaker_look: Default::default(),
            breaker_filter: Default::default(),
            speedbreaker_cues: Vec::new(),
            skids: skids::SkidMarks::new(),
            mark_surfaces: load_mark_surfaces(inst),
            surface_physics: load_surface_physics(inst, handling.as_ref().ok()),
            spark_surfaces: sparks::load_surfaces(inst),
            skid_mesh: None,
            skid_built_at: -1.0,
            car_fx,
            glass_fx,
            dust_fx,
            bounce_fx,
            fx_prev: None,
            glass_debris,
            lights: deform_state_for_lights,
            brake_glow: Default::default(),
            pop_source: fx::PopSource::new(0xB0B5),
            boost_rotations: vehicle_sim::boost_rotations::BoostRotations::default(),
            air_spin: 0.0,
            camera,
            cam_pose: None,
            cam_collision: Default::default(),
            aspect: 16.0 / 9.0,
            cam_prev: None,
            prev_pos: Vec3::ZERO,
            prev_rot: glam::Quat::IDENTITY,
            prev_wheels: [(Vec3::ZERO, 0.0, 0.0); 4],
            alpha: 1.0,
            look_stick: (0.0, 0.0),
            look_back: false,
            camera_cycle_held: false,
            camera_cycler: Default::default(),
            bumper: bp_camera::bumper::BumperCamera::new(
                bp_camera::bumper::BumperParams::placeholder(),
            ),
            bumper_rng: bp_camera::Rng::new(0x5EED_B0BA),
            prev_look_back: false,
            time_in_air: 0.0,
            seen_impact_step: u64::MAX,
            body,
            wheel_model,
            debris: Default::default(),
            retired_debris_meshes: Vec::new(),
            wheel_file,
            placements,
            sim,
            com_h,
            model_offset,
            ground,
            trace: Vec::new(),
            step_ms: [0.0; 4],
            rest_ms: [0.0; REST_NAMES.len()],
            deform_ms: [0.0; DEFORM_NAMES.len()],
            wheel_trace_diagnostics: cli.dump_vehicle.is_some() || cli.aster_wheel_matrix.is_some(),
            clock: platform::clock::FixedClock::new(SIM_HZ),
            events: None,
            police: None,
            world_interactions: None,
            prop_static_instances: HashSet::new(),
            reset_teleported: false,
        });
    }

    let paint_colours = resolve_paint(&inst, &cli);
    let paint = {
        let q = |v: f32| (v * 255.0).round().clamp(0.0, 255.0) as u8;
        [
            q(paint_colours.0[0]),
            q(paint_colours.0[1]),
            q(paint_colours.0[2]),
            255,
        ]
    };
    let mut vehicle_files: HashSet<u32> = HashSet::new();
    let live_traffic = cli.world && cli.drop_car && !cli.no_traffic && !cli.static_traffic_preview;
    anyhow::ensure!(
        !live_traffic || !cli.legacy_physics,
        "live traffic requires the faithful car physics; use --no-traffic with --legacy-physics"
    );
    let police_only = cli.police && !live_traffic;
    let mut traffic = (live_traffic
        || police_only
        || cli.traffic_spawn_preview
        || cli.traffic_motion_preview
        || cli.static_traffic_preview)
        .then(|| {
            traffic::Preview::load(
                inst,
                live_traffic || police_only || cli.traffic_motion_preview,
                live_traffic || police_only,
                &cli.vehicle,
            )
        })
        .transpose()?;
    if let (Some(t), true) = (traffic.as_mut(), police_only) {
        t.set_police_only(true);
    }
    if let Content::Vehicle(parts) = &content {
        vehicle_files.extend(parts.iter().map(|p| p.file));
    }
    if let Some(d) = &drop {
        vehicle_files.extend(d.body.iter().map(|p| p.file));
        vehicle_files.insert(d.wheel_file);
    }
    let touch_visible = cli.touch || cfg!(target_os = "android");
    let cli_no_crash_cam = cli.no_crash_cam;
    let cli_no_chase = cli.no_chase;
    let (cli_world, cli_no_pvs) = (cli.world, cli.no_pvs);
    let want_audio = cli.screenshot.is_none() && cli.dump_vehicle.is_none() && !cli.no_audio;
    let has_drop = drop.is_some();
    let wheel_file = drop.as_ref().map(|d| d.wheel_file).or_else(|| {
        if cli.no_wheels {
            None
        } else {
            wheel_info(inst, &cli.vehicle)
                .ok()
                .map(|(_, _, file, _)| file)
        }
    });
    let event_loop = event_loop()?;
    event_loop.set_control_flow(ControlFlow::Poll);
    let retail_audio = (want_audio && has_drop).then(|| {
        audio::Audio::new(
            &root,
            &cli.vehicle,
            audio::Options {
                music: !cli.no_music,
                track: cli.music_track.clone(),
                voice: cli.voice.clone(),
                master_volume: cli.audio_volume.clamp(0.0, 1.0),
                music_volume: cli.music_volume.clamp(0.0, 1.0),
                ambience_volume: cli.ambience_volume.clamp(0.0, 1.0),
                crash_volume: cli.crash_volume.clamp(0.0, 1.0),
                police_radio: cli
                    .police_radio
                    .clone()
                    .or_else(|| cli.mw_sound.as_ref().map(|d| d.join("SPEECH"))),
                ..Default::default()
            },
        )
    });
    let spark_fx = sparks::SparkFx::load(&inst, 0xC0FFEE);
    let fracture_models = drop
        .as_ref()
        .map(|d| d.fractured_glass.iter().map(|(_, _, p)| p.model).collect())
        .unwrap_or_default();
    let perf = perf::Perf::new(cli.perf_log.as_deref(), cli.perf_overlay);
    let governor = cli.auto_quality.then(|| {
        quality::Governor::new(quality::Knobs {
            shadow_cascades: cli.shadow_cascades,
            env_faces: cli.env_faces,
            prop_distance: cli.prop_distance,
            traffic_distance: cli.traffic_distance,
            draw_distance: cli.draw_distance,
            lod_scale: cli.lod_scale,
            min_size: cli.min_size,
            fps_target: if cli.fps_cap > 0.0 { cli.fps_cap } else { 60.0 },
        })
    });
    let dynres = cli.dynamic_res.then(|| {
        dynres::DynRes::new(
            cli.render_scale_min,
            cli.render_scale,
            if cli.fps_cap > 0.0 { cli.fps_cap } else { 60.0 },
        )
    });
    let mut app = App {
        runtime: bp_runtime::World::default(),
        presentation: Default::default(),
        presentation_pose: None,
        pending_reset_effect: false,
        mode: parse_mode(&cli.mode),
        lod: cli.lod,
        drop,
        traffic,
        overlay: Overlay {
            enabled: cli.collision,
            only: cli.collision_only,
            colour_mode: cli.col_mode.min(5),
            ..Default::default()
        },
        streamer: Streamer {
            worker: {
                let vehicle_files = vehicle_files.clone();
                loading::Loader::spawn(inst, hide_white, move |file, p| {
                    if !vehicle_files.contains(&file) {
                        return Vec::new();
                    }
                    p.meshes
                        .iter()
                        .filter(|m| m.shader == Some(PAINT_SHADER_WITH_DETAIL))
                        .filter_map(|m| m.slots[0])
                        .collect()
                })
            },
            requested: HashSet::new(),
            waiting: Vec::new(),
            staged: None,
            gpu: Default::default(),
            lod_counts: Default::default(),
            lod_distances: Default::default(),
            bounds: Default::default(),
            tex_bytes: HashMap::new(),
            loaded_models: 0,
            skipped_meshes: 0,
            hidden_white: 0,
            frame: 0,
            tex_refs: HashMap::new(),
            gpu_bytes: 0,
            evicted_models: 0,
            dbg_mesh: None,
            vehicle_bundles: (0..inst.files.len() as u32)
                .filter(|&i| {
                    inst.files[i as usize]
                        .parent()
                        .and_then(|p| p.file_name())
                        .is_some_and(|n| n.eq_ignore_ascii_case("VEHICLES"))
                })
                .collect(),
            wheel_bundles: (0..inst.files.len() as u32)
                .filter(|&i| {
                    inst.files[i as usize]
                        .parent()
                        .and_then(|p| p.file_name())
                        .is_some_and(|n| n.eq_ignore_ascii_case("WHEELS"))
                })
                .collect(),
            vehicle_files,
            damageable_files: HashSet::new(),
            fracture_models,
            wheel_file,
            paint,
            paint_colours,
            load_ms: 0.0,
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
        audio: retail_audio,
        audio_traffic: Vec::with_capacity(8),
        audio_road_timer: 0.05,
        audio_road_surfaces: [None; 2],
        was_crashing: false,
        rewind: rewind::RewindController::new(),
        rewind_cam_pose: None,
        rewind_last_pair: None,
        rewind_pad_held: false,
        sparks: spark_fx,
        fly,
        keys: HashSet::new(),
        bindings: {
            let loaded = bindings::load(std::path::Path::new("bindings.json"));
            for w in &loaded.warnings {
                tracing::warn!("{w}");
            }
            loaded.bindings
        },
        pad: gamepad::Pad::new(),
        last_frame: Instant::now(),
        frame_times: Vec::new(),
        prof: Prof::new(),
        pfx: None,
        base_cube: None,
        cube_state: None,
        pfx_replaying: false,
        pfx_shot: None,
        pvs: (cli_world && !cli_no_pvs)
            .then(|| bp_world::pvs::ZoneList::load(inst))
            .flatten()
            .map(|list| PvsState {
                list,
                visible: None,
            }),
        env_face: 0,
        env_primed: false,
        candidates: CandidateCache::default(),
        builders: DrawBuilders::default(),
        started: Instant::now(),
        all_frames: Vec::new(),
        last_title: Instant::now(),
        last_fps_log: Instant::now(),
        next_frame: Instant::now(),
        dynres,
        perf,
        last_cpu_work: 0.0,
        governor,
        dragging: false,
        last_cursor: None,
        touch: touch::TouchControls::new(touch_visible),
        last_cursor_any: None,
        paused: false,
        error: None,
    };
    if let Some(meter) = app.drop.as_mut().and_then(|car| car.meter.as_mut()) {
        app.runtime.start_mode(app.cli.game_mode, meter);
    }
    let _ = app.inst;
    if let Some(car) = &app.drop {
        app.runtime.observe(
            bp_runtime::PLAYER,
            bp_runtime::EntityState {
                position: car.sim.pos(),
                rotation: car.sim.rot(),
                velocity: car.sim.lin_vel(),
                crashing: car.sim.faithful().is_some_and(|c| c.crash.crashing),
            },
        );
    }
    if let Some(traffic) = &mut app.traffic {
        let centre = app.drop.as_ref().map_or(Vec3::ZERO, |car| car.sim.pos());
        traffic.refresh(app.inst, centre, &mut app.runtime)?;
        anyhow::ensure!(app.cli.opponents <= 8, "--opponents must be at most 8");
        if app.cli.opponents > 0 {
            traffic.spawn_opponents(app.cli.opponents, &mut app.runtime)?;
        }
    }
    if app.cli.police {
        let (sections, lookup) = match &app.content {
            Content::Authored(w) => police::authored_sections(w.network()),
            _ => {
                let car = app.drop.as_ref().context("--police needs the driven car")?;
                (car.reset_sections.clone(), car.reset_lookup.clone())
            }
        };
        let cfg = police::PoliceConfig {
            start_heat: app.cli.police_heat,
            max_heat: app.cli.police_max_heat,
            seed: app.cli.police_seed,
            tuning_file: app.cli.police_tuning.clone(),
            vehicle: app.cli.police_car.clone(),
            overlay: app.cli.police_overlay,
            start_now: app.cli.police_start,
            career_bin: app.cli.police_career_bin,
            spikes: app.cli.police_spikes,
            opening_patrol: !app.cli.police_no_opening_patrol
                && !app.cli.police_start
                && app.cli.police_playtest.is_none(),
            // a headless playtest never touches the player's career
            career_path: if app.cli.police_no_career || app.cli.police_playtest.is_some() {
                None
            } else {
                app.cli
                    .police_career
                    .clone()
                    .or_else(police::default_career_path)
            },
        };
        let traffic = app
            .traffic
            .as_mut()
            .context("--police needs the traffic fleet")?;
        let host = police::PoliceHost::new(&cfg, sections, lookup, traffic)?;
        app.drop
            .as_mut()
            .context("--police needs the driven car")?
            .police = Some(Box::new(host));
    }
    if app.cli.event_test {
        let car = app.drop.as_mut().context("--event-test needs --drop-car")?;
        events::smoke_test(
            car,
            &mut app.runtime,
            app.traffic.as_mut(),
            app.inst,
            &app.cli.vehicle,
            app.cli.event,
        )?;
        tracing::info!("event test passed");
        return Ok(());
    }
    if let (Some(car), true) = (
        app.drop.as_mut(),
        app.cli.world && app.cli.aster_bay.is_none(),
    ) {
        let colour = app
            .cli
            .paint_index
            .split(',')
            .nth(1)
            .and_then(|c| c.trim().parse().ok())
            .unwrap_or(0);
        car.world_interactions = Some(world_interactions::WorldInteractions::load(
            app.inst,
            app.cli.world_profile.clone(),
            colour,
            &app.cli.vehicle,
        )?);
        if let (Content::World(static_world), Some(systems)) =
            (&app.content, &car.world_interactions)
        {
            // Suppress only placements attested by authored prop records. Ordinary
            // static scenery never becomes dynamic because it happens to be hit.
            let authored: HashSet<_> = systems
                .props
                .catalog()
                .placements
                .iter()
                .filter_map(|p| {
                    p.model.map(|m| {
                        (
                            m,
                            p.matrix[12].to_bits(),
                            p.matrix[13].to_bits(),
                            p.matrix[14].to_bits(),
                        )
                    })
                })
                .collect();
            car.prop_static_instances = static_world
                .instances
                .iter()
                .enumerate()
                .filter_map(|(i, p)| {
                    authored
                        .contains(&(
                            p.model,
                            p.position[0].to_bits(),
                            p.position[1].to_bits(),
                            p.position[2].to_bits(),
                        ))
                        .then_some(i as u32)
                })
                .collect();
        }
        let mut host = events::EventHost::load(app.inst, &app.cli.vehicle);
        if let Some(id) = app.cli.event {
            host.start_on_next_tick(id);
        }
        car.events = Some(Box::new(host));
    }
    if app.cli.traffic_impact_test {
        app.traffic
            .as_mut()
            .context("impact test needs live traffic")?
            .prepare_impact_test(app.drop.as_mut().unwrap(), app.cli.traffic_impact_speed)?;
    }
    if let Some(path) = app.cli.police_playtest.clone() {
        let seconds = app.cli.police_playtest_seconds;
        return police_playtest::run(&mut app, &path, seconds);
    }
    if let Some(path) = app.cli.aster_playtest.clone() {
        return aster_playtest::run(&mut app, &path);
    }
    if let Some(path) = app.cli.aster_wheel_matrix.clone() {
        return aster_wheel_audit::run(&mut app, &path);
    }
    // Headless trace: run the simulation, write the CSV, and exit without opening a window.
    if let Some(path) = app.cli.dump_vehicle.clone() {
        let Some(car) = &mut app.drop else {
            bail!("--dump-vehicle needs --drop-car")
        };
        let n = if app.cli.sim_steps > 0 {
            app.cli.sim_steps
        } else {
            600
        };
        car.step(n, &mut app.runtime, app.traffic.as_mut())?;
        if let Some(traffic) = &mut app.traffic {
            traffic.advance_to_tick(&mut app.runtime)?;
        }
        anyhow::ensure!(
            app.runtime.tick() == n as u64,
            "runtime/physics tick mismatch"
        );
        let state = app
            .runtime
            .get(bp_runtime::PLAYER)
            .context("player missing from shared runtime")?;
        anyhow::ensure!(
            state.position == car.sim.pos() && state.velocity == car.sim.lin_vel(),
            "runtime/physics state mismatch"
        );
        tracing::info!(
            "shared runtime: {} ticks, {} entities; collision stats {:?}",
            app.runtime.tick(),
            app.runtime.entity_count(),
            app.runtime.stats()
        );
        if let Some(traffic) = &app.traffic {
            tracing::info!("{}", traffic.summary());
            if app.cli.traffic_impact_test {
                anyhow::ensure!(
                    traffic.contacts > 0,
                    "impact fixture produced no collision impulse"
                );
            }
        }
        if std::env::var_os("BP_CRASH_LOG").is_some() {
            if let Some(d) = &car.deform {
                let worn: Vec<String> = d
                    .scratch
                    .iter()
                    .enumerate()
                    .filter(|(_, s)| **s > 1e-4)
                    .map(|(i, s)| format!("{i}:{s:.3}"))
                    .collect();
                tracing::info!(
                    "paint wear after {n} steps (sensor:amount): {}",
                    if worn.is_empty() {
                        "none".to_string()
                    } else {
                        worn.join(" ")
                    }
                );
            }
        }
        let mut out = vehicle_trace_csv_header();
        for l in &car.trace {
            out.push_str(l);
            out.push('\n');
        }
        std::fs::write(&path, out)?;
        let (p, v) = (car.sim.pos(), car.sim.lin_vel());
        tracing::info!(
            "wrote {} steps to {}; final pos ({:.3}, {:.3}, {:.3}) speed {:.4} m/s",
            n,
            path.display(),
            p.x,
            p.y,
            p.z,
            v.length()
        );
        return Ok(());
    }
    event_loop.run_app(&mut app)?;
    tracing::info!("frame pacing: {}", frame_summary(&app.all_frames, 120));
    tracing::info!("sustained performance: {}", app.perf.report());
    if let Content::Authored(world) = &app.content {
        tracing::info!("Aster Bay GPU: {} resident cells, {:.2} MiB, {} uploads, {} evictions, {:.1} ms total collection/upload", world.resident_count(), world.gpu_bytes as f64/1048576.0, world.uploads, world.evictions, world.upload_ms);
    }
    match app.error {
        Some(e) => Err(e),
        None => Ok(()),
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn wheel_trace_schema_preserves_original_columns() {
        let header = super::vehicle_trace_csv_header();
        assert_eq!(header.trim_end().split(',').count(), 95);
        assert!(header.starts_with("step,px,py,pz,qx,qy,qz,qw,vx,vy,vz,wx,wy,wz,comp0,comp1,comp2,comp3,fwd_speed,gear,rpm,steer,impacts,crashed,contacts,deliveries,hardest_closing,"));
        assert!(header.contains("wheel3_on_ground"));
    }

    #[test]
    fn exact_aster_probe_coordinates_are_strict_and_finite() {
        assert_eq!(
            super::parse_aster_probe_at("1, -2, 3.5").unwrap(),
            [1., -2., 3.5]
        );
        for bad in ["1,2", "1,2,3,4", "1,bad,3", "1,NaN,3", "inf,2,3"] {
            assert!(super::parse_aster_probe_at(bad).is_err(), "accepted {bad}");
        }
        use clap::Parser;
        assert!(super::Cli::try_parse_from(["viewer", "--aster-probe-at", "1,2,3"]).is_err());
    }
    #[test]
    fn installed_light_locator_positions() {
        let root = std::path::Path::new("D:/Games/Burnout Paradise");
        if !root.exists() {
            return;
        }
        let inst = Install::open(root).unwrap();
        let spec = load_deform_spec(&inst, "VEH_CARBB1GT_GR.BIN").unwrap();
        assert!(!spec.light_locators.is_empty());
        let def = bp_deform::solve::DeformState::new(spec.clone());
        let mut lights = lights::Lights::load(&inst).unwrap();
        lights.state.set_indicator(lights::Indicator::Left);
        lights.state.update(0.0, 1.0, 1);
        let frame = bp_deform::parts::CarFrame {
            rot: glam::Mat3::IDENTITY,
            pos: Vec3::ZERO,
            lin: Vec3::ZERO,
            ang: Vec3::ZERO,
        };
        let verts = lights.vertices(
            &def,
            Mat4::IDENTITY,
            &frame,
            Vec3::new(0.0, 1.0, -5.0),
            Vec3::X,
            Vec3::Y,
            None,
            1.0,
        );
        assert_eq!(verts.len(), spec.light_locators.len() * 4);
        for (l, quad) in spec.light_locators.iter().zip(verts.chunks_exact(4)) {
            let lit = quad[0].color[3] != 0;
            assert_eq!(lit, matches!(l.tag_type, 3 | 4 | 9 | 11 | 12));
            if lit {
                let centre = quad.iter().map(|v| Vec3::from(v.pos)).sum::<Vec3>() / 4.0;
                assert!(centre.is_finite());
                assert!(
                    centre.y > 0.5 && centre.y < 1.2,
                    "lamp outside the rear light cluster: {centre:?}"
                );
            }
        }
    }
    use super::*;

    /// Indicator tags 7 and 9 are the left lamps and 8 and 10 the right ones; in this right-handed world, with the
    /// car's nose along +z, its left side is +x. Against the retail install, when present.
    #[test]
    fn indicator_lamps_sit_on_the_side_their_tag_names() {
        let root = std::path::Path::new("D:/Games/Burnout Paradise");
        if !root.exists() {
            return;
        }
        let inst = Install::open(root).unwrap();
        let spec = load_deform_spec(&inst, "VEH_CARBB1GT_GR.BIN").unwrap();
        let to_car =
            glam::Affine3A::from_mat4(Mat4::from_cols_array_2d(&spec.car_to_handling)).inverse();
        let x_of = |tag: i32| -> Vec<f32> {
            spec.light_locators
                .iter()
                .filter(|l| l.tag_type == tag)
                .map(|l| {
                    to_car
                        .transform_point3(Vec3::from_slice(&l.matrix[3][..3]))
                        .x
                })
                .collect()
        };
        let (l7, l9, r8, r10) = (x_of(7), x_of(9), x_of(8), x_of(10));
        println!("lamp x: tag7 {l7:?} tag9 {l9:?} tag8 {r8:?} tag10 {r10:?}");
        assert!(
            l7.iter().chain(&l9).all(|&x| x > 0.0),
            "left lamps are not at +x: {l7:?} {l9:?}"
        );
        assert!(
            r8.iter().chain(&r10).all(|&x| x < 0.0),
            "right lamps are not at -x: {r8:?} {r10:?}"
        );
    }

    /// Against the retail install, when present: the hard-stop crash shots author a depth of field that keeps the car
    /// (about 8.5 m away) in focus and blurs the background, and being anchored to the frozen impact space they blur the
    /// cars as much as the world.
    #[test]
    fn retail_hard_stop_take_authors_a_depth_of_field() {
        let Ok(inst) = Install::open(std::path::Path::new("D:/Games/Burnout Paradise")) else {
            return;
        };
        let Some(data) = load_camera_data(&inst) else {
            return;
        };
        let take = data
            .takes
            .iter()
            .find(|t| t.name == "HardStopF(L)")
            .expect("the retail camera data has HardStopF(L)");
        let fx = bp_camera::fx::CameraFx::from_take(&data.takes.sample(take, 0.5));
        assert!(fx.dof.active(), "{fx:?}");
        let [near, perfect_start, perfect_end, far] = fx.dof.planes();
        assert!(
            near <= perfect_start && perfect_start < perfect_end && perfect_end < far,
            "{fx:?}"
        );
        assert!((perfect_end - 8.5).abs() < 0.3, "{fx:?}");
        assert!(
            fx.blur.active && fx.blur.cars == 1.0 && fx.blur.world == 1.0,
            "{fx:?}"
        );
    }

    /// A crash that starts with the car tipped past 55 degrees is not filmed by a hard-stop shot: the tumbling moment's
    /// gyro camera takes it (low, ahead of the car, the cars blurred a quarter and the world fully); an upright car
    /// still gets its authored shot.
    #[test]
    fn a_tipped_car_is_filmed_by_the_tumbling_moment_and_an_upright_one_by_a_hard_stop_shot() {
        let Ok(inst) = Install::open(std::path::Path::new("D:/Games/Burnout Paradise")) else {
            return;
        };
        let Some(data) = load_camera_data(&inst) else {
            return;
        };
        let ground = |a: Vec3, b: Vec3| {
            (a.y > 0.0 && b.y <= 0.0).then(|| (Vec3::new(a.x, 0.0, a.z), Vec3::Y))
        };
        let run = |roll_deg: f32| {
            let mut dir = bp_camera::crash::CrashDirector::new(data.clone());
            let r = glam::Mat3::from_rotation_z(roll_deg.to_radians());
            let car = bp_camera::Frame {
                r,
                t: Vec3::new(0.0, 0.5, 0.0),
            };
            let gameplay = bp_camera::CameraPose {
                frame: bp_camera::Frame {
                    r: glam::Mat3::IDENTITY,
                    t: Vec3::new(0.0, 2.0, -6.0),
                },
                fov_deg: 70.0,
            };
            let mut out = None;
            for i in 0..30 {
                let input = bp_camera::crash::CrashInput {
                    dt_game: 1.0 / 60.0,
                    dt_sim: 1.0 / 60.0,
                    crashing: true,
                    hit: (i == 0).then_some(bp_camera::crash::HitInfo {
                        normal_out: Vec3::Z,
                        speed_mph: 90.0,
                        vs_wall: true,
                    }),
                    car,
                    car_velocity: Vec3::new(0.0, 0.0, 25.0),
                    car_up_ground_normal: Some(Vec3::Y),
                    ground_test: bp_camera::impact_slomo::GroundTest::from_distance(Some(0.0)),
                    event_owns_timing: false,
                    other_car: None,
                    killer: None,
                    max_speed_mph: 170.0,
                    half_extents: Vec3::new(0.9, 0.6, 2.3),
                    gameplay,
                    ray: &ground,
                    random: 0.0,
                };
                out = dir.update(&input);
            }
            (dir.is_tumbling(), dir.current_shot().is_some(), out)
        };
        let (tumbling, shot, out) = run(70.0);
        assert!(
            tumbling && !shot,
            "tipped: tumbling {tumbling}, shot {shot}"
        );
        let fx = out.expect("a camera").fx;
        assert!(
            fx.blur.active && fx.blur.cars == 0.25 && fx.blur.world == 1.0,
            "{fx:?}"
        );
        let (tumbling, shot, _) = run(0.0);
        assert!(
            !tumbling && shot,
            "upright: tumbling {tumbling}, shot {shot}"
        );
    }
    #[test]
    fn wheel_spin_stays_continuous_across_wraps_and_at_high_speed() {
        let tau = std::f32::consts::TAU;
        for (prev, delta) in [
            (tau - 0.1, 0.3),
            (0.1, -0.3),
            (6.0, 4.5),
            (0.2, -4.5),
            (1.0, 8.0),
        ] {
            let now = (prev + delta).rem_euclid(tau);
            let omega = delta * SIM_HZ as f32;
            for alpha in [0.0, 0.25, 0.5, 0.75, 1.0] {
                let spin = interpolated_wheel_spin(prev, now, omega, alpha);
                assert!(
                    (spin - (prev + delta * alpha)).abs() < 1e-5,
                    "{prev} {delta} {alpha}: {spin}"
                );
            }
        }
    }

    #[test]
    fn close_wheels_select_the_state_with_authored_brakes() {
        assert_eq!(wheel_render_lod(0, None), 1);
        assert_eq!(wheel_render_lod(0, Some(5)), 1);
        assert_eq!(wheel_render_lod(1, Some(5)), 1);
        assert_eq!(wheel_render_lod(3, Some(5)), 3);
        assert_eq!(wheel_render_lod(9, Some(5)), 4);
        assert_eq!(wheel_render_lod(0, Some(1)), 0);
    }

    #[test]
    fn installed_wheel_state_one_loads_the_original_brake_atlas() {
        let root = std::path::Path::new("D:/Games/Burnout Paradise");
        if !root.exists() {
            return;
        }
        let inst = Install::open(root).unwrap();
        let (model, _, file, _) = wheel_info(&inst, "VEH_CARBB1GT_GR.BIN").unwrap();
        let mut loader = ModelLoader::new(&inst);
        let zero = loader.load(model, file, 0).unwrap();
        let one = loader.load(model, file, wheel_render_lod(0, None)).unwrap();
        let has_brakes = |m: &bp_world::PreparedModel| {
            m.meshes
                .iter()
                .any(|mesh| mesh.slots[0] == Some(0x930d081e))
        };
        assert!(
            !has_brakes(&zero),
            "state 0 should reproduce the missing-brake cause"
        );
        assert!(
            has_brakes(&one),
            "state 1 must load the original disc/caliper atlas"
        );
    }
}

#[cfg(test)]
mod road_debris_tests {
    use super::*;

    #[test]
    fn detached_parts_and_wheels_have_separate_pools_that_refuse_when_full() {
        // BrnPhysicalBodyPartPool.cpp:112-115 (50 slots) and BrnDetachedWheelManager.cpp:219-222 (20 slots).
        assert!(road_debris_has_room(49, 0, false));
        assert!(!road_debris_has_room(50, 0, false));
        assert!(road_debris_has_room(50, 19, true));
        assert!(!road_debris_has_room(0, 20, true));
        assert!(
            road_debris_has_room(50, 0, true),
            "a full part pool does not block a wheel"
        );
        assert_eq!(MAX_ROAD_DEBRIS_PARTS, 50);
        assert_eq!(MAX_ROAD_DEBRIS_WHEELS, 20);
    }
}
