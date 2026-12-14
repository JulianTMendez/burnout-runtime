//! Race-car/traffic outcome classifier, port of VehicleManager's ARTIST
//! ShouldRaceCarCrashOnCarImpact @0x825C6FF8 and DecideOutcomeOfRaceCarTrafficContact
//! @0x825C70A0 (BrnVehicleManager_RaceCarTrafficContact.cpp). No invented physics response.
use glam::Vec3;

pub const CRASH_RACECAR: u32 = 1;
pub const CRASH_TRAFFIC: u32 = 2;
pub const SLAM_TRAFFIC: u32 = 4;
pub const CHECK_TRAFFIC: u32 = 8;
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RaceCarKind {
    Player,
    Opponent,
    Network,
}
#[derive(Debug, Clone, Copy)]
pub struct RaceCar {
    pub index: u16,
    pub kind: RaceCarKind,
    pub crashing: bool,
    pub mass: f32,
    pub velocity: Vec3,
    pub up: Vec3,
    pub forward: Vec3,
    pub vulnerability: f32,
    pub crash_speed: f32,
}
#[derive(Debug, Clone, Copy)]
pub struct TrafficCar {
    pub crashing: bool,
    pub mass: f32,
    pub velocity: Vec3,
    pub forward: Vec3,
    pub trailer: bool,
    pub articulated_cab: bool,
    pub check_owner: Option<u16>,
}
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Outcome {
    pub flags: u32,
    pub slam_magnitude: f32,
}
pub fn should_crash(
    impact_speed: f32,
    other_mass: f32,
    victim_mass: f32,
    vulnerability: f32,
    crash_speed: f32,
    scale: f32,
) -> bool {
    impact_speed * other_mass.min(5000.) / victim_mass * vulnerability > crash_speed * scale
}
pub fn decide(race: RaceCar, traffic: TrafficCar, normal: Vec3) -> Outcome {
    // CGS_ASSERT in the console (BrnVehicleManager_RaceCarTrafficContact.cpp:421-448): checked in
    // debug builds, never fatal, so a bad input computes on as the shipped console code does.
    debug_assert!(race.mass > 0. && traffic.mass > 0.);
    debug_assert!((normal.length() - 1.).abs() <= 0.01);
    if race.crashing {
        return Outcome {
            flags: CRASH_TRAFFIC,
            ..Outcome::default()
        };
    }
    if let Some(owner) = traffic.check_owner {
        return Outcome {
            flags: if race.kind == RaceCarKind::Player
                || owner == race.index
                || race.kind == RaceCarKind::Network
            {
                0
            } else {
                CRASH_RACECAR | CRASH_TRAFFIC
            },
            ..Outcome::default()
        };
    }
    let can_check = !traffic.trailer && traffic.mass < 5000.;
    let flat = normal - race.up * normal.dot(race.up);
    let speed = (traffic.velocity - race.velocity).dot(flat).abs();
    let mut scale = 1.;
    if !traffic.crashing {
        let align = (race.forward.dot(traffic.forward) + 1.) * 0.25 + 0.5;
        let speed_blend = (traffic.velocity.length() * 0.25).clamp(0., 1.);
        let blend = (1. - align) * (1. - speed_blend) + align;
        scale = 1. - (1. - blend).powi(3);
    }
    let crash = race.kind != RaceCarKind::Network
        && should_crash(
            speed,
            traffic.mass,
            race.mass,
            race.vulnerability,
            race.crash_speed,
            scale,
        );
    if traffic.crashing && crash {
        return Outcome {
            flags: CRASH_RACECAR,
            ..Outcome::default()
        };
    }
    if traffic.trailer && crash {
        return Outcome {
            flags: CRASH_RACECAR | CRASH_TRAFFIC,
            ..Outcome::default()
        };
    }
    let mut out = if crash {
        Outcome {
            flags: CRASH_RACECAR | CRASH_TRAFFIC,
            ..Outcome::default()
        }
    } else {
        let magnitude = speed * race.mass / traffic.mass;
        Outcome {
            flags: if magnitude > 30. {
                CHECK_TRAFFIC
            } else {
                SLAM_TRAFFIC
            },
            slam_magnitude: magnitude,
        }
    };
    if traffic.trailer || traffic.articulated_cab || !can_check {
        out.flags &= !(SLAM_TRAFFIC | CHECK_TRAFFIC);
    }
    out
}

/// HandleRaceCarTrafficCarContact's traffic-check credit predicate.
/// Caller still commits InstantTakedown and its events; this only identifies the owner.
pub fn check_takedown_owner(
    victim: u16,
    traffic_owner: Option<u16>,
    seconds_since_notify: f32,
    checker: RaceCar,
    checker_position: Vec3,
    traffic_position: Vec3,
) -> Option<u16> {
    let owner = traffic_owner?;
    if seconds_since_notify < 1.
        && owner != victim
        && owner == checker.index
        && checker.kind == RaceCarKind::Player
        && (traffic_position - checker_position).dot(checker.forward) > -0.25
    {
        Some(owner)
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn pair() -> (RaceCar, TrafficCar) {
        (
            RaceCar {
                index: 0,
                kind: RaceCarKind::Player,
                crashing: false,
                mass: 1500.,
                velocity: Vec3::Z * 20.,
                up: Vec3::Y,
                forward: Vec3::Z,
                vulnerability: 1.,
                crash_speed: 40.5,
            },
            TrafficCar {
                crashing: false,
                mass: 1000.,
                velocity: Vec3::ZERO,
                forward: Vec3::Z,
                trailer: false,
                articulated_cab: false,
                check_owner: None,
            },
        )
    }
    #[test]
    fn thirty_is_a_slam_and_above_thirty_a_check() {
        let (mut r, t) = pair();
        assert_eq!(decide(r, t, Vec3::Z).flags, SLAM_TRAFFIC);
        r.velocity.z = 20.001;
        assert_eq!(decide(r, t, Vec3::Z).flags, CHECK_TRAFFIC);
    }
    #[test]
    fn checked_cars_protect_player_owner_and_network_but_crash_other_opponents() {
        let (mut r, mut t) = pair();
        t.check_owner = Some(3);
        assert_eq!(decide(r, t, Vec3::Z).flags, 0);
        r.kind = RaceCarKind::Opponent;
        assert_eq!(decide(r, t, Vec3::Z).flags, 3);
        r.index = 3;
        assert_eq!(decide(r, t, Vec3::Z).flags, 0);
        r.index = 2;
        r.kind = RaceCarKind::Network;
        assert_eq!(decide(r, t, Vec3::Z).flags, 0);
    }
    #[test]
    fn crash_arms_precede_checkability_and_already_crashing_traffic_is_not_recrashed() {
        let (mut r, mut t) = pair();
        r.crashing = true;
        t.trailer = true;
        assert_eq!(decide(r, t, Vec3::Z).flags, CRASH_TRAFFIC);
        r.crashing = false;
        r.velocity.z = 100.;
        t.crashing = true;
        assert_eq!(decide(r, t, Vec3::Z).flags, CRASH_RACECAR);
    }
    #[test]
    fn heavy_cars_cabs_and_trailers_cannot_be_checked() {
        let (mut r, mut t) = pair();
        r.velocity.z = 1.;
        t.mass = 5000.;
        assert_eq!(decide(r, t, Vec3::Z).flags, 0);
        t.mass = 1000.;
        t.articulated_cab = true;
        assert_eq!(decide(r, t, Vec3::Z).flags, 0);
        t.articulated_cab = false;
        t.trailer = true;
        assert_eq!(decide(r, t, Vec3::Z).flags, 0);
    }
    #[test]
    fn vertical_contacts_do_not_crash_and_network_skips_crash_test() {
        let (mut r, t) = pair();
        r.velocity.z = 200.;
        assert_eq!(decide(r, t, Vec3::Y).flags, SLAM_TRAFFIC);
        r.kind = RaceCarKind::Network;
        assert_eq!(decide(r, t, Vec3::Z).flags, CHECK_TRAFFIC);
    }
    #[test]
    fn impact_mass_is_clamped_and_threshold_is_strict() {
        assert!(!should_crash(40., 5000., 5000., 1., 40., 1.));
        assert!(!should_crash(40., 10000., 5000., 1., 40., 1.));
        assert!(should_crash(40.01, 10000., 5000., 1., 40., 1.));
    }
    #[test]
    fn check_credit_requires_recent_different_player_owner_and_front_position() {
        let (r, _) = pair();
        let credit = |victim, owner, age, z, checker| {
            check_takedown_owner(victim, owner, age, checker, Vec3::ZERO, Vec3::Z * z)
        };
        assert_eq!(credit(1, Some(0), 0.99, -0.249, r), Some(0));
        assert_eq!(credit(1, Some(0), 1., 0., r), None);
        assert_eq!(credit(1, Some(0), 0., -0.25, r), None);
        assert_eq!(credit(0, Some(0), 0., 1., r), None);
        assert_eq!(credit(1, None, 0., 1., r), None);
        assert_eq!(
            credit(
                1,
                Some(0),
                0.,
                1.,
                RaceCar {
                    kind: RaceCarKind::Opponent,
                    ..r
                }
            ),
            None
        );
    }
}
