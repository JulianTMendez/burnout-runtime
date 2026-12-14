use bp_runtime::{BoostAction, EntityId, EntityState, Event, World, PLAYER};
use glam::{Quat, Vec3};
use vehicle_sim::body::Body;
use vehicle_sim::collision_result::{CollisionCategory, CollisionResult};
use vehicle_sim::dynamic_contact::{self, BoxShape};
use vehicle_sim::takedown::{CrashCause, VehicleRole};
fn opponent(i: u16) -> EntityId {
    EntityId::new(1, i, 0)
}
fn traffic(i: u16) -> EntityId {
    EntityId::new(2, i, 0)
}
fn scene() -> World {
    let mut w = World::default();
    for (id, role) in [
        (PLAYER, VehicleRole::Player),
        (opponent(1), VehicleRole::Opponent),
        (opponent(2), VehicleRole::Opponent),
        (traffic(1), VehicleRole::Traffic),
    ] {
        w.register_vehicle(id, role);
        w.observe(
            id,
            EntityState {
                position: Vec3::ZERO,
                rotation: Quat::IDENTITY,
                // forward at 30 m/s: above KF_MIN_TAKEDOWN_SPEED when a takedown is confirmed
                velocity: Vec3::Z * 30.,
                crashing: false,
            },
        );
    }
    w
}
/// Past KF_TAKEDOWN_CONFIRMATION_TIME (0.1 s offline): ProcessQueuedTakedowns confirms what was armed.
fn confirm(w: &mut World) {
    for _ in 0..7 {
        w.next_tick();
    }
}
/// Evidence from actual touching boxes and the shared rigid-body impulse solver.
fn contact(w: &mut World, a: EntityId, b: EntityId, speed: f32) {
    let mut body_a = Body::new(1300., Vec3::ONE, Vec3::X * -1.99);
    let mut body_b = Body::new(1300., Vec3::ONE, Vec3::ZERO);
    body_a.lin = Vec3::X * speed;
    let box_shape = |b: &Body| BoxShape {
        centre: b.pos,
        axes: b.rot,
        half: Vec3::ONE,
        velocity: b.lin,
    };
    let hit = dynamic_contact::sweep(box_shape(&body_a), box_shape(&body_b), 0.).unwrap();
    let pre = [body_a.lin, body_b.lin];
    let impulse = dynamic_contact::resolve(&mut body_a, &mut body_b, hit);
    w.record_collision_with_masses(
        CollisionResult::new(
            a.word(),
            Some(b.word()),
            w.tick(),
            hit.point,
            hit.normal,
            pre,
            impulse,
            CollisionCategory::Vehicle,
        ),
        [1300.; 2],
    );
}
#[test]
fn causal_wall_slam_rear_shunt_into_traffic_and_ai_attack_connect_events() {
    for cause in [
        CrashCause::World,
        CrashCause::Vehicle(traffic(1).word()),
        CrashCause::OffRoad,
    ] {
        let mut w = scene();
        contact(&mut w, PLAYER, opponent(1), 30.);
        assert_eq!(
            w.record_crash(opponent(1), cause, Vec3::X)
                .unwrap()
                .attacker,
            PLAYER.word()
        );
        assert_eq!(w.stats().takedowns, 0);
        confirm(&mut w);
        assert_eq!(w.stats().takedowns, 1);
        assert_eq!(w.stats().score, 1000);
        assert_eq!(
            w.drain_boost_actions()
                .filter(|a| *a == BoostAction::Takedown)
                .count(),
            1
        );
        assert_eq!(w.drain_boost_actions().count(), 0);
        assert!(w
            .events()
            .iter()
            .any(|e| matches!(e.event, Event::VehicleCollision(_))));
        assert!(w
            .events()
            .iter()
            .any(|e| matches!(e.event, Event::HeavyCollision(_))));
        assert_eq!(
            w.stats().traffic_takedowns,
            u64::from(matches!(cause, CrashCause::Vehicle(_)))
        );
    }
    let mut w = scene();
    contact(&mut w, opponent(1), PLAYER, 30.);
    assert_eq!(
        w.record_crash(PLAYER, CrashCause::World, Vec3::X)
            .unwrap()
            .attacker,
        opponent(1).word()
    );
    confirm(&mut w);
    assert_eq!(w.stats().score, 0);
    assert_eq!(w.stats().takedowns, 0);
}
#[test]
fn traffic_touches_do_not_relay_and_simultaneous_victims_receive_one_reward_each() {
    let mut w = scene();
    contact(&mut w, PLAYER, traffic(1), 30.);
    contact(&mut w, traffic(1), opponent(1), 20.);
    // A traffic car never writes an opponent's last-contacted car (RaceCarTrafficContact has no such
    // write), so the player's touch of the traffic car does not reach this opponent.
    assert!(w
        .record_crash(opponent(1), CrashCause::Vehicle(traffic(1).word()), Vec3::X)
        .is_none());
    contact(&mut w, PLAYER, opponent(2), 30.);
    assert!(w
        .record_crash(opponent(2), CrashCause::World, Vec3::X)
        .is_some());
    confirm(&mut w);
    assert_eq!(w.stats().takedowns, 1);
    assert_eq!(w.stats().score, 1000);
    assert_eq!(
        w.drain_boost_actions()
            .filter(|a| *a == BoostAction::Takedown)
            .count(),
        1
    );
    // opponent(1) is already crashed, so later touches cannot reward again
    for _ in 0..10 {
        contact(&mut w, PLAYER, opponent(1), 30.);
        assert!(w
            .record_crash(opponent(1), CrashCause::World, Vec3::X)
            .is_none());
        w.mark_wrecked(opponent(1));
    }
    confirm(&mut w);
    assert_eq!(w.stats().takedowns, 1);
    assert_eq!(w.stats().wrecks, 1);
}
#[test]
fn slow_touches_follow_the_console_and_traffic_and_expired_contacts_do_not_reward() {
    // HandleRaceCarRaceCarContact records the player's touch with no speed gate: a 2 m/s touch still names
    // the player as the opponent's last contact.
    let mut w = scene();
    contact(&mut w, PLAYER, opponent(1), 2.);
    assert_eq!(
        w.record_crash(opponent(1), CrashCause::World, Vec3::X)
            .unwrap()
            .attacker,
        PLAYER.word()
    );
    let mut w = scene();
    contact(&mut w, traffic(1), opponent(1), 30.);
    assert!(w
        .record_crash(opponent(1), CrashCause::Vehicle(traffic(1).word()), Vec3::X)
        .is_none());
    contact(&mut w, PLAYER, traffic(1), 30.);
    assert!(w
        .record_crash(traffic(1), CrashCause::Direct(PLAYER.word()), Vec3::X)
        .is_none());
    assert_eq!(w.stats().score, 0);
    let mut w = scene();
    contact(&mut w, PLAYER, opponent(1), 30.);
    for _ in 0..120 {
        w.next_tick();
    }
    assert!(w
        .record_crash(opponent(1), CrashCause::World, Vec3::X)
        .is_none());
    // IsBeingAttacked does not read the cause, so a self-caused crash is still the struck car's contact.
    let mut w = scene();
    contact(&mut w, PLAYER, opponent(1), 30.);
    assert!(w
        .record_crash(opponent(1), CrashCause::Direct(opponent(1).word()), Vec3::X)
        .is_some());
}
#[test]
fn reset_and_retire_ids_close_old_history_and_allow_new_life() {
    let mut w = scene();
    contact(&mut w, PLAYER, opponent(1), 30.);
    assert!(w
        .record_crash(opponent(1), CrashCause::World, Vec3::X)
        .is_some());
    confirm(&mut w);
    w.reset_vehicle(opponent(1));
    assert!(w
        .record_crash(opponent(1), CrashCause::World, Vec3::X)
        .is_none());
    w.reset_vehicle(opponent(1));
    contact(&mut w, PLAYER, opponent(1), 30.);
    assert!(w
        .record_crash(opponent(1), CrashCause::World, Vec3::X)
        .is_some());
    confirm(&mut w);
    assert_eq!(w.stats().score, 2000);
    w.reset_vehicle(opponent(2));
    contact(&mut w, PLAYER, opponent(2), 30.);
    w.remove(PLAYER);
    w.register_vehicle(PLAYER, VehicleRole::Player);
    assert!(w
        .record_crash(opponent(2), CrashCause::World, Vec3::X)
        .is_none());
}
#[test]
fn presentation_overflow_does_not_drop_gameplay_or_allocate_unbounded_queue() {
    let mut w = scene();
    for _ in 0..600 {
        contact(&mut w, PLAYER, opponent(1), 30.);
    }
    assert!(w.events().len() <= 512);
    assert!(w.dropped_presentation_events > 0);
    assert!(w
        .record_crash(opponent(1), CrashCause::World, Vec3::X)
        .is_some());
    confirm(&mut w);
    assert_eq!(w.stats().takedowns, 1);
    assert_eq!(w.drain_haptics().count(), 16);
    w.clear_events();
    assert!(w.events().is_empty());
}
