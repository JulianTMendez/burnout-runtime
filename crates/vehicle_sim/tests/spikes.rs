use glam::Vec3;
use vehicle_sim::car::{Car, CarAttribs};
use vehicle_sim::engine::EngineAttribs;
use vehicle_sim::spikes::{spike_strip_hits, TyreDamage};
use vehicle_sim::suspension::{SuspensionAttribs, FL, FR, RL, RR};
use vehicle_sim::TyreParams;

const DT: f32 = 1.0 / 60.0;

/// Flat ground at y = 0 (a ray query, no body contacts).
fn ground(o: [f32; 3], d: [f32; 3], max: f32) -> Option<(f32, [f32; 3])> {
    if d[1] >= -1e-6 {
        return None;
    }
    let t = -o[1] / d[1];
    (t >= 0.0 && t <= max).then_some((t, [0.0, 1.0, 0.0]))
}

fn coupe() -> Car {
    let wheels = [Vec3::new(-0.788, -0.434, 1.299), Vec3::new(0.788, -0.434, 1.299), Vec3::new(-0.78, -0.434, -1.38), Vec3::new(0.78, -0.434, -1.38)];
    Car::new(
        SuspensionAttribs::placeholder(),
        wheels,
        [0.325; 4],
        Vec3::new(0.925, 0.578, 2.322),
        Vec3::ZERO,
        Vec3::new(0.0, 0.72, 0.0),
        EngineAttribs::placeholder(),
        CarAttribs::placeholder(),
        TyreParams::placeholder_front(),
        TyreParams::placeholder_rear(),
    )
}

/// A coupe dropped on the ground and left to settle for four seconds.
fn settled() -> Car {
    let mut c = coupe();
    for _ in 0..240 {
        c.step(DT, &ground);
    }
    c
}

/// A settled coupe already rolling straight ahead at `speed`, coasting.
fn cruise(speed: f32) -> Car {
    let mut c = settled();
    c.body.lin = Vec3::new(0.0, 0.0, speed);
    for w in &mut c.wheels {
        w.omega = speed / 0.325;
    }
    c
}

fn full_throttle(c: &mut Car, secs: f32) {
    c.controls.gas = 1.0;
    for _ in 0..(secs / DT) as usize {
        c.step(DT, &ground);
    }
    c.controls.gas = 0.0;
}

fn all_finite(c: &Car) -> bool {
    c.body.pos.is_finite() && c.body.lin.is_finite() && c.body.ang.is_finite() && c.wheels.iter().all(|w| w.omega.is_finite())
}

#[test]
fn a_car_at_25_mps_over_a_strip_gets_its_front_tyres_punctured_before_its_rear() {
    let mut c = cruise(25.0);
    let strip = Vec3::new(0.0, 0.0, c.body.pos.z + 6.0);
    let mut first = [None; 4];
    for step in 0..240usize {
        for i in spike_strip_hits(&c, strip, Vec3::X, 4.0, DT) {
            if c.puncture_wheel(i) {
                first[i] = Some(step);
            }
        }
        c.step(DT, &ground);
    }
    let front = [first[FL].unwrap(), first[FR].unwrap()];
    let rear = [first[RL].unwrap(), first[RR].unwrap()];
    assert!(front.iter().max() < rear.iter().min(), "front {front:?} rear {rear:?}");
    assert_eq!(c.punctured_count(), 4);
    assert!(all_finite(&c));
}

#[test]
fn a_puncture_happens_once_and_only_to_a_tyre_that_is_intact() {
    let mut c = settled();
    assert!(c.puncture_wheel(FL));
    assert!(!c.puncture_wheel(FL));
    assert!(!c.puncture_wheel(4));
    assert_eq!(c.tyre_damage(FL), TyreDamage::Punctured { time: 0.0 });
    assert_eq!(c.tyre_damage(FR), TyreDamage::Intact);
    assert_eq!(c.punctured_count(), 1);
}

#[test]
fn a_strip_ahead_of_a_car_that_is_not_near_it_hits_nothing() {
    let c = cruise(25.0);
    let strip = Vec3::new(0.0, 0.0, c.body.pos.z + 60.0);
    assert!(spike_strip_hits(&c, strip, Vec3::X, 4.0, DT).is_empty());
}

#[test]
fn with_both_left_tyres_punctured_the_car_pulls_left_against_an_intact_control() {
    let mut punctured = cruise(25.0);
    let mut control = cruise(25.0);
    punctured.puncture_wheel(FL);
    punctured.puncture_wheel(RL);
    for _ in 0..180 {
        punctured.step(DT, &ground);
        control.step(DT, &ground);
    }
    assert!(all_finite(&punctured));
    let pull = punctured.body.pos.x - control.body.pos.x;
    eprintln!("left-side puncture pull over 3 s: {pull:.2} m");
    // the simulation's x axis points LEFT (drift.rs: x = left, y = up, z = forward): the car must
    // drift toward its flat left tyres, i.e. to +x
    assert!(pull > 0.1, "punctured car did not pull left: {pull}");
    assert!(control.body.pos.x.abs() < 0.05, "control drifted to {}", control.body.pos.x);
}

#[test]
fn four_flat_tyres_slow_the_acceleration_and_the_top_speed() {
    let mut intact = settled();
    let mut flat = settled();
    for i in 0..4 {
        flat.puncture_wheel(i);
    }
    // let the punctures blow out before driving
    for _ in 0..60 {
        flat.step(DT, &ground);
        intact.step(DT, &ground);
    }
    assert!(flat.tyre_damage(FL) == TyreDamage::Flat);
    full_throttle(&mut intact, 10.0);
    full_throttle(&mut flat, 10.0);
    let (v_intact, v_flat) = (intact.forward_speed(), flat.forward_speed());
    assert!(v_flat < 0.8 * v_intact, "flat {v_flat} vs intact {v_intact}");
    // a spiked car limps on: it is slowed, not locked in place (see `FLAT_TYRE_BRAKE`)
    assert!(v_flat > 5.0, "four flat tyres stalled the car: {v_flat} m/s");
    eprintln!("10 s full throttle: intact {v_intact:.1} m/s, four flat {v_flat:.1} m/s");
    assert!(all_finite(&flat));
}

#[test]
fn ten_seconds_of_hard_driving_on_four_flat_tyres_stays_finite_and_bounded() {
    let mut c = cruise(25.0);
    for i in 0..4 {
        c.puncture_wheel(i);
    }
    c.controls.gas = 1.0;
    for step in 0..600usize {
        c.controls.steering = if (step / 120) % 2 == 0 { 0.5 } else { -0.5 };
        c.step(DT, &ground);
        assert!(all_finite(&c), "non-finite at step {step}");
        assert!(c.forward_speed().abs() < 100.0, "speed {} at step {step}", c.forward_speed());
    }
}

#[test]
fn repairing_the_tyres_restores_the_grip_the_flat_car_lost() {
    let mut repaired = settled();
    let mut stays_flat = settled();
    for i in 0..4 {
        repaired.puncture_wheel(i);
        stays_flat.puncture_wheel(i);
    }
    full_throttle(&mut repaired, 2.0);
    full_throttle(&mut stays_flat, 2.0);
    repaired.repair_tyres();
    assert_eq!(repaired.punctured_count(), 0);
    assert_eq!(repaired.tyre_damage(RR), TyreDamage::Intact);
    full_throttle(&mut repaired, 6.0);
    full_throttle(&mut stays_flat, 6.0);
    assert!(all_finite(&repaired));
    let (v_repaired, v_flat) = (repaired.forward_speed(), stays_flat.forward_speed());
    assert!(v_repaired > v_flat + 1.0, "repaired {v_repaired} vs still flat {v_flat}");
}
