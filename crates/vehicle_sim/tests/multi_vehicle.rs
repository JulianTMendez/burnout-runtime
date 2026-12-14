use glam::{Mat3, Vec3};
use vehicle_sim::body::Body;
use vehicle_sim::dynamic_contact::{self, BoxShape};
use vehicle_sim::takedown::{
    CausalTakedownTracker, ContactEvidence, CrashCause, CrashEvidence, VehicleRole,
};

fn shape(b: &Body) -> BoxShape {
    BoxShape {
        centre: b.pos,
        axes: b.rot,
        half: Vec3::ONE,
        velocity: b.lin,
    }
}
fn energy(b: &Body) -> f32 {
    let angular = b.rot.transpose() * b.ang;
    0.5 * b.mass * b.lin.length_squared()
        + 0.5 * (angular * angular / b.local_inv_inertia).element_sum()
}
fn momentum(bodies: &[Body]) -> Vec3 {
    bodies.iter().map(|b| b.lin * b.mass).sum()
}
fn solve(bodies: &mut [Body], passes: usize) -> usize {
    let mut hits = 0;
    for _ in 0..passes {
        for i in 0..bodies.len() {
            for j in i + 1..bodies.len() {
                let (left, right) = bodies.split_at_mut(j);
                let (a, b) = (&mut left[i], &mut right[0]);
                if let Some(contact) = dynamic_contact::sweep(shape(a), shape(b), 0.) {
                    if dynamic_contact::resolve(a, b, contact) > 0. {
                        hits += 1;
                    }
                }
            }
        }
    }
    hits
}
#[test]
fn unequal_mass_headon_rear_side_and_glancing_conserve_momentum() {
    for (offset, va, vb) in [
        (Vec3::new(-1.95, 0., 0.), Vec3::X * 200., -Vec3::X * 160.),
        (Vec3::new(0., 0., -1.95), Vec3::Z * 80., Vec3::Z * 20.),
        (
            Vec3::new(-1.95, 0., 0.),
            Vec3::new(35., 0., 60.),
            Vec3::Z * 60.,
        ),
        (
            Vec3::new(-1.95, 0., 1.4),
            Vec3::new(10., 0., 100.),
            Vec3::ZERO,
        ),
    ] {
        let mut a = Body::new(900., Vec3::ONE, offset);
        let mut b = Body::new(4500., Vec3::ONE, Vec3::ZERO);
        a.lin = va;
        b.lin = vb;
        let before_p = a.lin * a.mass + b.lin * b.mass;
        let before_e = energy(&a) + energy(&b);
        let c = dynamic_contact::sweep(shape(&a), shape(&b), 0.).unwrap();
        assert!(c.normal.is_finite() && c.point.is_finite());
        assert!(dynamic_contact::resolve(&mut a, &mut b, c) > 0.);
        assert!(
            (a.lin * a.mass + b.lin * b.mass - before_p).length()
                < before_p.length().max(1.) * 1e-5
        );
        assert!(energy(&a) + energy(&b) <= before_e * 1.00001);
        assert!(a.lin.is_finite() && b.lin.is_finite() && a.ang.is_finite() && b.ang.is_finite());
        if va.z == 100. {
            assert!((a.lin.z - va.z).abs() < 1e-5);
        }
    }
}
#[test]
fn two_through_ten_car_pileups_are_deterministic_and_dissipative() {
    for count in 2..=10 {
        let mut bodies: Vec<_> = (0..count)
            .map(|i| {
                let mut b = Body::new(
                    900. + i as f32 * 180.,
                    Vec3::ONE,
                    Vec3::X * (i as f32 * 1.95),
                );
                b.lin = Vec3::X * (count - i) as f32 * 12.;
                b
            })
            .collect();
        let mut repeat = bodies.clone();
        let p = momentum(&bodies);
        let e: f32 = bodies.iter().map(energy).sum();
        let contacts = solve(&mut bodies, 12);
        assert!(contacts > 0);
        assert_eq!(contacts, solve(&mut repeat, 12));
        assert!((momentum(&bodies) - p).length() < p.length() * 2e-5);
        assert!(bodies.iter().map(energy).sum::<f32>() <= e * 1.00002);
        for (a, b) in bodies.iter().zip(repeat.iter()) {
            assert_eq!(a.pos, b.pos);
            assert_eq!(a.lin, b.lin);
            assert_eq!(a.ang, b.ang);
            assert!(a.pos.is_finite() && a.lin.is_finite() && a.ang.is_finite());
        }
    }
}
#[test]
fn highspeed_sweep_and_layer_separation_do_not_tunnel_or_false_hit() {
    let mut a = Body::new(1300., Vec3::ONE, Vec3::X * -9.);
    let mut b = Body::new(1300., Vec3::ONE, Vec3::X * 9.);
    a.lin = Vec3::X * 1000.;
    b.lin = Vec3::X * -1000.;
    let c = dynamic_contact::sweep(shape(&a), shape(&b), 1. / 60.).unwrap();
    assert!((c.time - 0.008).abs() < 1e-6);
    a.pos += a.lin * c.time;
    b.pos += b.lin * c.time;
    assert!(dynamic_contact::resolve(&mut a, &mut b, c) > 0.);
    assert!(a.lin.length() < 0.01 && b.lin.length() < 0.01);
    b.pos.y = 3.;
    assert!(dynamic_contact::sweep(shape(&a), shape(&b), 1. / 60.).is_none());
    let invalid = BoxShape {
        axes: Mat3::ZERO,
        ..shape(&a)
    };
    assert!(dynamic_contact::sweep(invalid, shape(&b), 1. / 60.).is_none());
}
/// Console rule (HandleRaceCarRaceCarContact, BrnVehicleManager.cpp:560-573): the last-contacted-car field is only
/// written when the player is in the pair, with no magnitude floor. A rival-on-rival touch records nothing.
#[test]
fn rival_only_touch_records_nothing_and_the_player_touch_stands() {
    let mut t = CausalTakedownTracker::new(60, 3);
    t.register_vehicle(1, VehicleRole::Player);
    t.register_vehicle(2, VehicleRole::Opponent);
    t.register_vehicle(3, VehicleRole::Opponent);
    let contact = |attacker, victim, delta_speed| ContactEvidence {
        attacker,
        victim,
        tick: 1,
        impulse: delta_speed * 1300.,
        delta_speed,
        closing_speed: 12.,
        direction: Vec3::X,
        attacker_velocity: Vec3::X * 30.,
    };
    assert!(t.record_contact(contact(1, 2, 1.6)));
    assert!(!t.record_contact(contact(2, 3, 12.)));
    assert!(t
        .record_crash(CrashEvidence {
            victim: 3,
            tick: 2,
            cause: CrashCause::World,
            direction: Vec3::X,
        })
        .is_none());
    let credit = t
        .record_crash(CrashEvidence {
            victim: 2,
            tick: 2,
            cause: CrashCause::World,
            direction: Vec3::X,
        })
        .unwrap();
    assert_eq!(credit.attacker, 1);
}

#[test]
fn integrated_handling_endpoints_receive_only_ccd_impulse_remainder() {
    let start_a = Vec3::X * -9.;
    let start_b = Vec3::X * 9.;
    let dt = 1. / 60.;
    let mut a = Body::new(900., Vec3::ONE, start_a);
    let mut b = Body::new(4500., Vec3::ONE, start_b);
    a.lin = Vec3::X * 1000.;
    b.lin = Vec3::X * -1000.;
    let start_shape_a = shape(&a);
    let start_shape_b = shape(&b);
    let p = a.lin * a.mass + b.lin * b.mass;
    a.pos += a.lin * dt;
    b.pos += b.lin * dt;
    let c = vehicle_sim::fleet::sweep_step(start_shape_a, a.pos, start_shape_b, b.pos, dt).unwrap();
    assert!(vehicle_sim::fleet::resolve_step(&mut a, &mut b, c, start_a, start_b, dt) > 0.);
    assert!(a.pos.is_finite() && b.pos.is_finite());
    assert!(b.pos.x - a.pos.x >= 1.9999);
    assert!((a.lin * a.mass + b.lin * b.mass - p).length() < p.length() * 1e-5);
}

/// Console rule: one last-contact slot per car, written only for player pairs, so in a pile-up the player's touch is
/// the one IsBeingAttacked names; the rivals' touches are never recorded.
#[test]
fn ten_vehicle_same_tick_pileup_credits_the_player_because_rival_touches_are_not_recorded() {
    let mut t = CausalTakedownTracker::new(60, 10);
    for id in 0..10 {
        assert!(t.register_vehicle(
            id,
            if id == 0 {
                VehicleRole::Player
            } else {
                VehicleRole::Opponent
            }
        ));
    }
    for attacker in 0..9 {
        let delta = if attacker == 0 { 20. } else { 2. };
        assert_eq!(attacker == 0, t.record_contact(ContactEvidence {
            attacker,
            victim: 9,
            tick: 10,
            impulse: delta * 1300.,
            delta_speed: delta,
            closing_speed: 40.,
            direction: Vec3::X,
            attacker_velocity: Vec3::X * 40.
        }));
    }
    let credit = t
        .record_crash(CrashEvidence {
            victim: 9,
            tick: 10,
            cause: CrashCause::World,
            direction: Vec3::X,
        })
        .unwrap();
    assert_eq!(credit.attacker, 0);
}
