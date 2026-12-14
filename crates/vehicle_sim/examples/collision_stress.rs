//! Run with `cargo run -p vehicle_sim --release --example collision_stress`.
//! Reports workload and elapsed time; no hardware-dependent timing assertions.
use glam::Vec3;
use std::time::Instant;
use vehicle_sim::body::Body;
use vehicle_sim::dynamic_contact::{self, BoxShape};
use vehicle_sim::fleet;
fn shape(b: &Body) -> BoxShape {
    BoxShape {
        centre: b.pos,
        axes: b.rot,
        half: Vec3::ONE,
        velocity: b.lin,
    }
}
fn run(count: usize, dense: bool) {
    let mut bodies: Vec<_> = (0..count)
        .map(|i| {
            let mut b = Body::new(
                900. + (i % 5) as f32 * 500.,
                Vec3::ONE,
                Vec3::new(i as f32 * if dense { 1.98 } else { 30. }, 0., 0.),
            );
            b.lin = Vec3::X * (count - i) as f32 * 4.;
            b
        })
        .collect();
    // Allocated once; bounded reusable scratch, no per-tick candidate/event Vec.
    let mut starts: Vec<_> = bodies.iter().map(shape).collect();
    let mut pairs = 0_u64;
    let mut contacts = 0_u64;
    let mut tick_ms = [0_f64; 120];
    let started = Instant::now();
    let dt = 1. / 60.;
    for tick_cost in &mut tick_ms {
        let tick_started = Instant::now();
        for (b, start) in bodies.iter_mut().zip(&mut starts) {
            *start = shape(b);
            b.pos += b.lin * dt;
        }
        for i in 0..count {
            for j in i + 1..count {
                pairs += 1;
                let (left, right) = bodies.split_at_mut(j);
                let (a, b) = (&mut left[i], &mut right[0]);
                if let Some(c) = fleet::sweep_step(starts[i], a.pos, starts[j], b.pos, dt) {
                    if fleet::resolve_step(a, b, c, starts[i].centre, starts[j].centre, dt) > 0. {
                        contacts += 1;
                    }
                }
            }
        }
        for _ in 0..3 {
            for i in 0..count {
                for j in i + 1..count {
                    pairs += 1;
                    let (left, right) = bodies.split_at_mut(j);
                    let (a, b) = (&mut left[i], &mut right[0]);
                    if let Some(c) = dynamic_contact::sweep(shape(a), shape(b), 0.) {
                        dynamic_contact::resolve(a, b, c);
                    }
                }
            }
        }
        assert!(bodies
            .iter()
            .all(|b| b.pos.is_finite() && b.lin.is_finite() && b.ang.is_finite()));
        *tick_cost = tick_started.elapsed().as_secs_f64() * 1000.;
    }
    let elapsed = started.elapsed();
    tick_ms.sort_by(f64::total_cmp);
    println!("cars={count} dense={dense} ticks=120 pair_queries={pairs} impulse_contacts={contacts} elapsed_ms={:.3} mean_ms={:.5} median_ms={:.5} peak_ms={:.5}",
        elapsed.as_secs_f64()*1000.,elapsed.as_secs_f64()*1000./120.,tick_ms[60],tick_ms[119]);
}
fn attribution() {
    use vehicle_sim::takedown::{CausalTakedownTracker, ContactEvidence, VehicleRole};
    let mut tracker = CausalTakedownTracker::new(60, 256);
    for id in 0..256 {
        tracker.register_vehicle(id, VehicleRole::Opponent);
    }
    let started = Instant::now();
    let mut contacts = 0;
    for tick in 0..120 {
        for victim in 1..256 {
            contacts += usize::from(tracker.record_contact(ContactEvidence {
                attacker: 0,
                victim,
                tick,
                impulse: 12000.,
                closing_speed: 20.,
                delta_speed: 8.,
                direction: Vec3::X,
                attacker_velocity: Vec3::X * 25.,
            }));
        }
    }
    println!("attribution_registered=256 directed_contacts={contacts} elapsed_ms={:.3} mean_ms_per_tick={:.5}",
        started.elapsed().as_secs_f64()*1000.,started.elapsed().as_secs_f64()*1000./120.);
}
fn main() {
    for count in [10, 64] {
        for dense in [false, true] {
            run(count, dense);
        }
    }
    attribution();
}
