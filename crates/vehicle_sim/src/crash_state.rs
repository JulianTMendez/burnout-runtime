//! When a car crashes, and for how long: re-implemented from the behaviour notes of the original
//! (research/vehicle/crash.md). Confidence STRONG for the rules and constants unless marked.
//!
//! **World crash test** (every world contact of a car that is not crashing yet, in order of
//! predicted impact time; the first that qualifies wrecks the car):
//! - ignored if the car point is moving away from the surface within the step;
//! - *head-on*: the world point lies on the front face of the car's deformable box (within its
//!   width, within 0.3 m of its front) and the normal points into the car's nose by more than a
//!   cone that widens with forward speed (`n . forward < -0.70 .. -0.53` over 0..200 m/s), and the
//!   closing speed of the car along the normal (times the vulnerability factor, normally 1) is at
//!   least **40.5 m/s** (90.6 mph);
//! - *side-on*: elsewhere on the car, the closing speed of the contact point is at least
//!   **50 m/s** and the world point is above the centre of mass (kerbs do not count);
//! - *rolled*: the car's up axis has tipped more than 80 degrees from world up and the surface faces
//!   upward (`n.y > 0.1`).
//! Contacts are ordered by `(car point - world point) . n / (v . -n)`, plus one second when the
//! normal is within ~26 degrees of the car's up axis (ground-like contacts go last).
//!
//! **Crash clock** (the crash module's per-crash timer): a player crash in free roam lasts 4 s.
//! When fewer than 0.25 s remain and the wreck moved in the last second (speed > 6.5 mph or spin
//! > 1.5 rad/s), the remaining time is set back to 1 s, at most 10 times. Then the crash is over
//! and the car is put back on the road. AI crashes last 4.5 s (2 s with fast AI crashes).

use crate::body::Body;
use glam::Vec3;

pub const HEAD_ON_WORLD_CRASH_THRESHOLD: f32 = 40.5;
pub const SIDE_ON_WORLD_CRASH_THRESHOLD: f32 = 50.0;
const HEAD_ON_COSINE_STOPPED: f32 = -0.70;
const HEAD_ON_COSINE_AT_SPEED: f32 = -0.53;
const HEAD_ON_SPEED_RANGE: f32 = 200.0;
const FRONT_FACE_DEPTH: f32 = 0.3;
/// cos(80 degrees)
const ROLLED_UP_COSINE: f32 = 0.173_648_18;
const ROLLED_MIN_NORMAL_Y: f32 = 0.1;
const GROUND_NORMAL_UP_COSINE: f32 = 0.9;

pub const PLAYER_CRASH_TIME_FREE_ROAM: f32 = 4.0;
pub const MAX_CRASH_EXTENSIONS_FREE_ROAM: u32 = 10;
pub const AI_CRASH_TIME: f32 = 4.5;
const CLEANUP_EDGE: f32 = 0.25;
const EXTENSION_SECONDS: f32 = 1.0;
const STATIONARY_SPEED_MPH: f32 = 6.5;
const STATIONARY_SPIN: f32 = 1.5;
const STATIONARY_TIME_FOR_NO_EXTENSION: f32 = 1.0;

/// Why a world contact wrecked the car.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WorldCrashKind {
    HeadOn,
    SideOn,
    Rolled,
}

/// A potential contact between the car and the world.
#[derive(Debug, Clone, Copy)]
pub struct WorldContact {
    pub point_on_car: Vec3,
    pub point_on_world: Vec3,
    /// Out of the world, towards the car.
    pub normal: Vec3,
}

/// The car's deformable box in its body frame (relative to the centre of mass).
#[derive(Debug, Clone, Copy)]
pub struct CrashBox {
    pub min: Vec3,
    pub max: Vec3,
}

/// Predicted time to impact used to order a car's world contacts (seconds; may be negative).
pub fn predicted_contact_time(body: &Body, c: &WorldContact) -> f32 {
    let separation = (c.point_on_car - c.point_on_world).dot(c.normal);
    let closing = body.lin.dot(-c.normal);
    let mut t = separation / closing;
    if c.normal.dot(body.y_axis()) > GROUND_NORMAL_UP_COSINE {
        t += 1.0;
    }
    t
}

/// Does this world contact wreck the car? `vulnerability` is normally 1.
pub fn classify_world_contact(body: &Body, b: &CrashBox, vulnerability: f32, c: &WorldContact, dt: f32) -> Option<WorldCrashKind> {
    let n = c.normal;
    let r = c.point_on_car - body.pos;
    let point_velocity = body.ang.cross(r) + body.lin;
    if (point_velocity * dt + c.point_on_car - c.point_on_world).dot(n) > 0.0 {
        return None;
    }
    let to_local = |p: Vec3| body.rot.transpose() * (p - body.pos);
    let world_local = to_local(c.point_on_world);

    let fwd_speed = body.lin.dot(body.z_axis()).clamp(0.0, HEAD_ON_SPEED_RANGE);
    let cone = fwd_speed / HEAD_ON_SPEED_RANGE * (HEAD_ON_COSINE_AT_SPEED - HEAD_ON_COSINE_STOPPED) + HEAD_ON_COSINE_STOPPED;
    let head_on_angle = cone > n.dot(body.z_axis());
    let on_front_face = world_local.x >= b.min.x && b.max.x >= world_local.x && world_local.z >= b.max.z - FRONT_FACE_DEPTH;

    if on_front_face && head_on_angle && (-n).dot(body.lin) * vulnerability >= HEAD_ON_WORLD_CRASH_THRESHOLD {
        return Some(WorldCrashKind::HeadOn);
    }
    if !on_front_face && (-n).dot(point_velocity) * vulnerability >= SIDE_ON_WORLD_CRASH_THRESHOLD && world_local.y > 0.0 {
        return Some(WorldCrashKind::SideOn);
    }
    if ROLLED_UP_COSINE > body.y_axis().y && n.y > ROLLED_MIN_NORMAL_Y {
        return Some(WorldCrashKind::Rolled);
    }
    None
}

/// The first contact (by predicted impact time) that wrecks the car.
pub fn first_world_crash(body: &Body, b: &CrashBox, vulnerability: f32, contacts: &[WorldContact], dt: f32) -> Option<(WorldCrashKind, WorldContact)> {
    let mut order: Vec<(f32, &WorldContact)> = contacts.iter().map(|c| (predicted_contact_time(body, c), c)).collect();
    order.sort_by(|a, b| a.0.total_cmp(&b.0));
    order.into_iter().find_map(|(_, c)| classify_world_contact(body, b, vulnerability, c, dt).map(|k| (k, *c)))
}

/// The crash module's timer for one crash.
#[derive(Debug, Clone, Copy)]
pub struct CrashClock {
    pub seconds_before_cleanup: f32,
    pub time_crashing: f32,
    pub time_stationary: f32,
    pub extensions: u32,
    pub max_extensions: u32,
}

impl CrashClock {
    pub fn new(seconds: f32, max_extensions: u32) -> Self {
        CrashClock { seconds_before_cleanup: seconds, time_crashing: 0.0, time_stationary: 0.0, extensions: 0, max_extensions }
    }

    pub fn player_free_roam() -> Self {
        Self::new(PLAYER_CRASH_TIME_FREE_ROAM, MAX_CRASH_EXTENSIONS_FREE_ROAM)
    }

    /// Advance; true once the crash is over (the car should be reset).
    pub fn tick(&mut self, dt: f32, speed_mph: f32, spin: f32) -> bool {
        let before = self.seconds_before_cleanup;
        self.seconds_before_cleanup -= dt;
        let crossed = self.seconds_before_cleanup < CLEANUP_EDGE && before >= CLEANUP_EDGE;
        self.time_stationary += dt;
        self.time_crashing += dt;
        if speed_mph.abs() > STATIONARY_SPEED_MPH || spin > STATIONARY_SPIN {
            self.time_stationary = 0.0;
        }
        if crossed && self.extensions < self.max_extensions && self.time_stationary < STATIONARY_TIME_FOR_NO_EXTENSION {
            self.seconds_before_cleanup = EXTENSION_SECONDS;
            self.extensions += 1;
            return false;
        }
        crossed
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn body(v: Vec3) -> Body {
        let mut b = Body::new(1500.0, Vec3::new(0.9, 0.6, 2.3), Vec3::ZERO);
        b.lin = v;
        b
    }

    const BOX: CrashBox = CrashBox { min: Vec3::new(-0.95, -0.6, -2.4), max: Vec3::new(0.95, 0.7, 2.4) };

    fn wall_ahead() -> WorldContact {
        WorldContact { point_on_car: Vec3::new(0.0, 0.0, 2.4), point_on_world: Vec3::new(0.0, 0.0, 2.38), normal: Vec3::NEG_Z }
    }

    #[test]
    fn head_on_needs_40_5_metres_per_second() {
        let dt = 1.0 / 60.0;
        assert_eq!(classify_world_contact(&body(Vec3::Z * 40.0), &BOX, 1.0, &wall_ahead(), dt), None);
        assert_eq!(classify_world_contact(&body(Vec3::Z * 41.0), &BOX, 1.0, &wall_ahead(), dt), Some(WorldCrashKind::HeadOn));
        // a more vulnerable car crashes sooner
        assert_eq!(classify_world_contact(&body(Vec3::Z * 30.0), &BOX, 1.5, &wall_ahead(), dt), Some(WorldCrashKind::HeadOn));
    }

    #[test]
    fn a_glancing_front_hit_is_not_head_on() {
        // normal 60 degrees off the nose: n . forward = -0.5, outside the cone at any speed
        let n = Vec3::new(0.866, 0.0, -0.5);
        let c = WorldContact { point_on_car: Vec3::new(0.5, 0.0, 2.4), point_on_world: Vec3::new(0.5, 0.0, 2.38), normal: n };
        assert_eq!(classify_world_contact(&body(Vec3::Z * 60.0), &BOX, 1.0, &c, 1.0 / 60.0), None);
    }

    #[test]
    fn side_hits_need_50_and_must_be_above_the_centre_of_mass() {
        let side = |y: f32| WorldContact { point_on_car: Vec3::new(-0.95, y, 0.0), point_on_world: Vec3::new(-0.97, y, 0.0), normal: Vec3::X };
        let b = body(Vec3::new(-55.0, 0.0, 0.0));
        assert_eq!(classify_world_contact(&b, &BOX, 1.0, &side(0.2), 1.0 / 60.0), Some(WorldCrashKind::SideOn));
        assert_eq!(classify_world_contact(&b, &BOX, 1.0, &side(-0.2), 1.0 / 60.0), None);
        assert_eq!(classify_world_contact(&body(Vec3::new(-45.0, 0.0, 0.0)), &BOX, 1.0, &side(0.2), 1.0 / 60.0), None);
    }

    #[test]
    fn landing_on_the_roof_is_a_crash() {
        let mut b = body(Vec3::new(0.0, -3.0, 0.0));
        b.rot = glam::Mat3::from_rotation_z(std::f32::consts::PI * 0.9);
        let c = WorldContact { point_on_car: Vec3::new(0.0, -0.1, 0.0), point_on_world: Vec3::new(0.0, -0.12, 0.0), normal: Vec3::Y };
        assert_eq!(classify_world_contact(&b, &BOX, 1.0, &c, 1.0 / 60.0), Some(WorldCrashKind::Rolled));
    }

    #[test]
    fn separating_contacts_never_crash() {
        let mut c = wall_ahead();
        c.point_on_world.z = 3.5;
        assert_eq!(classify_world_contact(&body(Vec3::Z * 60.0), &BOX, 1.0, &c, 1.0 / 60.0), None);
    }

    #[test]
    fn a_still_wreck_is_cleaned_up_after_3_75_seconds() {
        let mut k = CrashClock::player_free_roam();
        let mut t: f32 = 0.0;
        while !k.tick(1.0 / 60.0, 0.0, 0.0) {
            t += 1.0 / 60.0;
            assert!(t < 10.0);
        }
        assert!((t - 3.75).abs() < 0.03, "{t}");
    }

    #[test]
    fn a_sliding_wreck_gets_extensions_up_to_ten() {
        let mut k = CrashClock::player_free_roam();
        let mut t: f32 = 0.0;
        while !k.tick(1.0 / 60.0, 30.0, 0.0) {
            t += 1.0 / 60.0;
        }
        assert_eq!(k.extensions, 10);
        // each extension runs 1.0 -> 0.25 s, i.e. 0.75 s rounded up to whole steps
        assert!((t - (3.75 + 10.0 * 0.75)).abs() < 0.25, "{t}");
    }
}
