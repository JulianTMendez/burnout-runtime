//! Tests of the crash producers (`crash.rs`).

use crate::crash::*;
use crate::debris::{COLOURED, GLASS};
use crate::params::{DebrisKind, DebrisParams, ParticleData, SimpleParams, CRASH_IMPACT_DUST, SIMPLE_ARRAYS};
use crate::sim::SparkSystem;
use crate::SparkParams;
use glam::{Mat3, Vec3};

fn data() -> ParticleData {
    let kind = DebrisKind { trail_rate: 4.0, trail_size: [0.05, 0.1], trail_threshold: 0.0, burst_count: 10, burst_size: [0.05, 0.1] };
    let p = DebrisParams {
        emitter_half_extents: Vec3::new(0.5, 0.5, 0.25),
        trail_velocity: [2.0, 5.0],
        trail_start_speed: 8.0,
        trail_max_speed: 50.0,
        smoke_rate: 7.0,
        smoke_size: [0.6, 1.0],
        kinds: [kind; 5],
        burst_velocity: [4.0, 9.0],
        burst_angle: 70.0,
        camera_probability: 0.1,
        burst_interval: 0.18,
        speed_ramp: [(0.0, 5.0), (0.6, 25.0), (1.0, 60.0)],
    };
    ParticleData {
        sparks: std::array::from_fn(|_| SparkParams::default()),
        simple: vec![SimpleParams::default(); SIMPLE_ARRAYS],
        crashing: p.clone(),
        road_rage: p.clone(),
        ai_trail: p,
    }
}

fn step(speed: f32) -> CarStep {
    CarStep {
        dt: 1.0 / 60.0,
        prev_pos: Vec3::ZERO,
        prev_rot: Mat3::IDENTITY,
        pos: Vec3::new(0.0, 0.0, speed / 60.0),
        half_extent: Vec3::new(0.9, 0.6, 2.3),
        velocity: Vec3::new(0.0, 0.0, speed),
        colour: [0.8, 0.1, 0.1, 1.0],
    }
}

#[test]
fn a_crashing_car_sheds_debris_and_smoke_along_its_path_but_a_slow_one_does_not() {
    let mut fx = CrashFx::new(&data(), 5);
    for _ in 0..30 {
        fx.crash_trail(&step(30.0), Owner::Player);
    }
    assert!(fx.debris.live(fx.time + 0.5) > 5, "debris {}", fx.debris.live(fx.time + 0.5));
    assert!(fx.simple.live(fx.time + 0.5) > 0, "smoke");
    let mut slow = CrashFx::new(&data(), 5);
    for _ in 0..30 {
        slow.crash_trail(&step(3.0), Owner::Player);
    }
    assert_eq!(slow.debris.live(slow.time + 0.5), 0, "below the start speed the emission rate is zero");
}

#[test]
fn the_burst_needs_speed_and_waits_out_its_interval() {
    let mut fx = CrashFx::new(&data(), 5);
    assert!(!fx.burst(Vec3::new(0.0, 0.0, 3.0), Vec3::ZERO, Vec3::Y, [1.0; 4], Vec3::ZERO, Owner::Player), "below the minimum speed");
    assert!(fx.burst(Vec3::new(0.0, 0.0, 30.0), Vec3::ZERO, Vec3::Y, [1.0; 4], Vec3::new(5.0, 2.0, 5.0), Owner::Player));
    // the contact handler throws one burst and re-arms its timer: a second contact straight away adds nothing
    fx.crash_contact(&step(30.0), Vec3::ZERO, Vec3::Y, false, Vec3::ZERO, Owner::Player);
    let after_first = fx.debris.live(fx.time + 0.1);
    fx.crash_contact(&step(30.0), Vec3::ZERO, Vec3::Y, false, Vec3::ZERO, Owner::Player);
    assert_eq!(after_first, fx.debris.live(fx.time + 0.1), "the interval holds the second back");
}

#[test]
fn a_crashing_car_against_the_world_raises_dust_above_five_metres_a_second() {
    let mut fx = CrashFx::new(&data(), 5);
    for _ in 0..30 {
        fx.crash_contact(&step(20.0), Vec3::ZERO, Vec3::Y, true, Vec3::ZERO, Owner::Player);
    }
    assert!(fx.simple.arrays[CRASH_IMPACT_DUST].live_count(fx.time + 0.1) > 5);
    let mut calm = CrashFx::new(&data(), 5);
    for _ in 0..30 {
        calm.crash_contact(&step(4.0), Vec3::ZERO, Vec3::Y, true, Vec3::ZERO, Owner::Player);
    }
    assert_eq!(calm.simple.arrays[CRASH_IMPACT_DUST].live_count(calm.time + 0.1), 0);
}

fn wheel(skid: f32) -> WheelSmoke {
    let layer = SmokeLayer { enabled: true, skid_start: 0.2, array: 3, per_metre: 6.0, backward: 0.5, angular_scale: 1.0 };
    WheelSmoke {
        wheel: 1,
        dt: 1.0 / 60.0,
        position: Vec3::ZERO,
        velocity: Vec3::new(0.0, 0.0, 20.0),
        forward: Vec3::Z,
        skid,
        lateral_speed: 0.0,
        radius: 0.33,
        rad_per_s: 70.0,
        on_ground: true,
        attached: true,
        has_traction: true,
        crashing: false,
        surface: SmokeSurface { layers: [layer, SmokeLayer::default()] },
    }
}

#[test]
fn a_skidding_wheel_smokes_and_a_gripping_or_crashing_one_does_not() {
    let mut fx = CrashFx::new(&data(), 5);
    for _ in 0..30 {
        fx.wheel_smoke(&wheel(0.9));
    }
    assert!(fx.simple.arrays[3].live_count(fx.time + 0.1) > 5);
    let mut grip = CrashFx::new(&data(), 5);
    let mut crashing = CrashFx::new(&data(), 5);
    for _ in 0..30 {
        grip.wheel_smoke(&wheel(0.05));
        crashing.wheel_smoke(&WheelSmoke { crashing: true, ..wheel(0.9) });
    }
    assert_eq!(grip.simple.arrays[3].live_count(grip.time + 0.1), 0);
    assert_eq!(crashing.simple.arrays[3].live_count(crashing.time + 0.1), 0);
}

fn landing(jumping: bool, on_ground: bool) -> JumpInput {
    let w = JumpWheel { on_ground, position: Vec3::ZERO, normal: Vec3::Y, velocity: Vec3::new(0.0, -2.0, 25.0), radius: 0.33, spark_scale: 1.0 };
    JumpInput { dt: 1.0 / 60.0, crashing: false, jumping, velocity: Vec3::new(0.0, -2.0, 25.0), up: Vec3::Y, wheels: [w; 4], ground_y: 0.0 }
}

#[test]
fn a_fast_landing_starts_dust_at_every_wheel_and_throws_sparks() {
    let mut fx = CrashFx::new(&data(), 5);
    let mut sparks = SparkSystem::new(std::array::from_fn(|_| SparkParams::default()), 3);
    let mut jump = JumpFx::default();
    for _ in 0..5 {
        jump.tick(&landing(true, false), &mut sparks, &mut fx);
    }
    assert_eq!(jump.state, JumpState::MovingDown);
    // the tick the car touches down enters Landed; the next one acts on it
    assert!(jump.tick(&landing(false, true), &mut sparks, &mut fx).is_empty());
    assert_eq!(jump.state, JumpState::Landed);
    let dust = jump.tick(&landing(false, true), &mut sparks, &mut fx);
    assert_eq!(dust.len(), 4, "one cloud per wheel on the ground");
    assert_eq!(jump.state, JumpState::FiringSparks);
    let mut most = 0;
    for _ in 0..8 {
        sparks.update(1.0 / 60.0);
        jump.tick(&landing(false, true), &mut sparks, &mut fx);
        most = most.max(sparks.live());
    }
    assert!(most > 0, "sparks off the rear axle");
    for _ in 0..400 {
        jump.tick(&landing(false, true), &mut sparks, &mut fx);
    }
    assert_eq!(jump.state, JumpState::AllOff, "the machine settles back to idle");
}

#[test]
fn a_slow_touchdown_throws_neither_dust_nor_sparks() {
    let mut fx = CrashFx::new(&data(), 5);
    let mut sparks = SparkSystem::new(std::array::from_fn(|_| SparkParams::default()), 3);
    let mut jump = JumpFx::default();
    let slow = |jumping, on_ground| {
        let mut i = landing(jumping, on_ground);
        i.velocity = Vec3::new(0.0, -1.0, 5.0);
        i
    };
    for _ in 0..5 {
        jump.tick(&slow(true, false), &mut sparks, &mut fx);
    }
    assert!(jump.tick(&slow(false, true), &mut sparks, &mut fx).is_empty());
    assert!(jump.tick(&slow(false, true), &mut sparks, &mut fx).is_empty(), "the Landed tick itself");
    assert_eq!(sparks.live(), 0);
}

#[test]
fn the_showtime_bounce_throws_glass_and_debris() {
    let mut fx = CrashFx::new(&data(), 5);
    fx.showtime_bounce(Vec3::new(0.0, 1.0, 0.0), Vec3::new(0.0, 0.0, 30.0), [0.8, 0.1, 0.1, 1.0], Vec3::new(0.0, 2.0, -8.0));
    let glass = fx.debris.arrays[GLASS].live(fx.time + 0.1);
    assert!(glass > 300, "a 2 x 2 pane at 100 a unit: {glass}");
    assert!(fx.debris.arrays[COLOURED].live(fx.time + 0.1) > 0);
}
