//! Which world contacts of a driving car count: `VehicleManager::ValidateRaceCarWorldContact` (0x825C6088),
//! read off the original. A contact the validator keeps is handed to the solver and the crash test; it may
//! be rewritten first. Constants are measured from the console image (see the decomp's comments), not tuned.
//!
//! Per contact (car sensor sphere against a world triangle), in the original's order:
//! 1. A normal that is mostly horizontal (`|y| < 0.5`) is flattened to a pure horizontal one.
//! 2. Below 10 mph every contact is kept as it is.
//! 3. The triangle is a **curb** when all three vertices are lower than 0.25 m above the road under the
//!    car's on-ground wheels, otherwise a **wall** when its own normal has `|y| < 0.3`. Anything else (a ramp,
//!    the road itself) is neither.
//! 4. The **cull height** is 0.4 m, scaled by `(mph - 10) / 15` between 10 and 25 mph. A contact that is not a
//!    wall and whose world point lies within the cull height of the wheels' plane (or of the plane under the
//!    car, when that is roughly level) is *culled to the plane*: its normal becomes the car's up axis and the
//!    car point is projected onto the wheel plane. The ground then pushes the car up instead of a wall
//!    stopping or spinning it. This is how kerbs, ramps and speed bumps are driven over.
//! 5. A contact whose world point lies outside the car's box (grown by the step's motion; the lower bounds all
//!    test local y, as in the console) is dropped unless the car is airborne or slower than 25 mph, and one
//!    outside a narrow band on the car's local x axis (grown towards the direction of travel) is always dropped.
//!    Deviation: with exactly zero lateral motion the console's band is empty; here it is the plain band.
//!
//! A crashing car is not validated at all (it keeps every contact).

use glam::Vec3;

/// A face is a curb when every vertex is lower than this above the road (metres).
pub const MAX_CURB_HEIGHT: f32 = 0.25;
/// A face that is not a curb is a wall when its normal's `|y|` is below this.
pub const WALL_NORMAL_MAX_Y: f32 = 0.3;
/// Contact normals with `|y|` below this are flattened to horizontal.
pub const WALL_NORMAL_FLATTEN_Y: f32 = 0.5;
/// The ground cull height (metres): `gfGroundContactCullHeight`.
pub const GROUND_CULL_HEIGHT: f32 = 0.4;
pub const CLEARANCE_MIN_MPH: f32 = 10.0;
pub const CLEARANCE_MAX_MPH: f32 = 25.0;
/// The plane under the car culls only when its normal is this close to the car's up axis (dot product).
pub const UP_DOT_GROUND_MIN: f32 = 0.8;
/// A wheel's road contact is a ground plane when its normal's dot with the car's up axis exceeds this.
pub const ROAD_UP_DOT_MIN: f32 = 0.5;
const AABB_MARGIN_XY: f32 = 0.1;
const LATERAL_MARGIN: f32 = 0.2;
/// Slower than this, a contact outside the car's box is still kept (unless the lateral band rejects it).
pub const FINAL_ACCEPT_MAX_MPH: f32 = 25.0;
const MPS_TO_MPH: f32 = 2.236_936_3;

/// What the validator reads of the car, all in world space except the box.
#[derive(Debug, Clone)]
pub struct CarFrame {
    /// Centre of mass and body axes.
    pub pos: Vec3,
    pub x: Vec3,
    pub y: Vec3,
    pub z: Vec3,
    pub lin: Vec3,
    pub dt: f32,
    /// The cached forward speed (mph), for the final acceptance gate.
    pub speed_mph: f32,
    /// Road planes (point, normal) of the wheels with a valid line test and `normal . up > 0.5`.
    pub road: Vec<(Vec3, Vec3)>,
    /// The wheels' plane: a point on the road and the height of the lowest wheel bottom above it (`>= 0`).
    pub wheel_plane: Option<(Vec3, f32)>,
    /// The ground under the car's centre: (point, normal), when the straight-down test hit.
    pub above_ground: Option<(Vec3, Vec3)>,
    /// The front left wheel's rest position in world space (anchor of the plane projection).
    pub anchor: Vec3,
    /// The car's box in the body frame (relative to the centre of mass).
    pub box_min: Vec3,
    pub box_max: Vec3,
    pub airborne: bool,
}

/// What the validator decided for one contact: the (possibly rewritten) car point and normal.
pub type Validated = (Vec3, Vec3);

impl CarFrame {
    /// `RaceCarPhysics::GetHeightAboveRoad`: the lowest height of `p` over the wheels' road planes.
    pub fn height_above_road(&self, p: Vec3) -> f32 {
        if self.road.is_empty() {
            return self.above_ground.filter(|(_, n)| n.dot(self.y) > ROAD_UP_DOT_MIN)
                .map_or(f32::MAX, |(at, n)| (p - at).dot(n));
        }
        self.road.iter().map(|(at, n)| (p - *at).dot(*n)).fold(f32::MAX, f32::min)
    }

    /// Validates one contact. `tri` is the world triangle's corners when known; `normal` points out of the
    /// world towards the car. `None` rejects the contact.
    pub fn validate(&self, tri: Option<[Vec3; 3]>, point_on_car: Vec3, point_on_world: Vec3, normal: Vec3) -> Option<Validated> {
        let mut n = normal;
        if WALL_NORMAL_FLATTEN_Y > n.y.abs() {
            let flat = Vec3::new(n.x, 0.0, n.z);
            if flat.length_squared() > 1e-12 {
                n = flat.normalize();
            }
        }
        let speed_mph = self.lin.length() * MPS_TO_MPH;
        if speed_mph < CLEARANCE_MIN_MPH {
            return Some((point_on_car, n));
        }

        // curb / wall (without the triangle, the contact's own normal stands in and nothing is a curb)
        let tri_normal_y = tri.map_or(normal.y, |[a, b, c]| (b - a).cross(c - a).normalize_or_zero().y);
        let is_curb = tri.is_some_and(|t| t.iter().all(|v| MAX_CURB_HEIGHT > self.height_above_road(*v)));
        let is_wall = !is_curb && WALL_NORMAL_MAX_Y > tri_normal_y.abs();

        let mut cull_height = GROUND_CULL_HEIGHT;
        if CLEARANCE_MAX_MPH > speed_mph {
            cull_height *= (speed_mph - CLEARANCE_MIN_MPH) / (CLEARANCE_MAX_MPH - CLEARANCE_MIN_MPH);
        }
        let mut cull = false;
        if let Some((plane_at, plane_height)) = self.wheel_plane {
            if plane_height + cull_height > (point_on_world - plane_at).dot(self.y) && !is_wall {
                cull = true;
            }
        }
        if let Some((at, ground_n)) = self.above_ground {
            if self.y.dot(ground_n) > UP_DOT_GROUND_MIN && cull_height > (point_on_world - at).dot(ground_n) && !is_wall {
                cull = true;
            }
        }
        let (mut a, mut n) = (point_on_car, n);
        if cull {
            n = self.y;
            a = point_on_car - self.y * (point_on_car - self.anchor).dot(self.y);
        }

        // the car's box, grown by this step's motion
        let d = point_on_world - self.pos;
        let local = Vec3::new(d.dot(self.x), d.dot(self.y), d.dot(self.z));
        let step = self.lin * self.dt;
        let disp = Vec3::new(step.dot(self.x), step.dot(self.y), step.dot(self.z));
        let upper = self.box_max + Vec3::new(AABB_MARGIN_XY, AABB_MARGIN_XY, 0.0) + disp.abs();
        let lower = self.box_min - Vec3::new(AABB_MARGIN_XY, AABB_MARGIN_XY, 0.0) - disp.abs();
        // the console compares every lower bound against local y
        let inside = upper.x > local.x && local.y > lower.x && upper.y > local.y && local.y > lower.y && upper.z > local.z && local.y > lower.z;
        let mut accept = inside || self.airborne || FINAL_ACCEPT_MAX_MPH > self.speed_mph;

        // the lateral band: local x only, grown towards the direction of travel; it can only reject
        // (exactly zero lateral motion collapses the console's band to nothing, which rejects every contact; that
        // is a measure-zero case on the console, so here it gets the plain band)
        let (band_hi, band_lo) = if disp.x < 0.0 {
            (self.box_max.x + LATERAL_MARGIN, self.box_min.x - LATERAL_MARGIN + disp.x)
        } else {
            (self.box_max.x + LATERAL_MARGIN + disp.x, self.box_min.x - LATERAL_MARGIN)
        };
        if local.x > band_hi || band_lo > local.x {
            accept = false;
        }
        accept.then_some((a, n))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A level road at y = 0, car 2 m wide and 4.7 m long, driving +z at `speed` m/s, nothing airborne.
    fn frame(speed: f32) -> CarFrame {
        let pos = Vec3::new(0.0, 0.6, 0.0);
        let wheels = [Vec3::new(-0.8, -0.3, 1.4), Vec3::new(0.8, -0.3, 1.4), Vec3::new(-0.8, -0.3, -1.4), Vec3::new(0.8, -0.3, -1.4)];
        CarFrame {
            pos,
            x: Vec3::X,
            y: Vec3::Y,
            z: Vec3::Z,
            lin: Vec3::Z * speed,
            dt: 1.0 / 60.0,
            speed_mph: speed * MPS_TO_MPH,
            road: wheels.iter().map(|w| (Vec3::new(w.x, 0.0, pos.z + w.z), Vec3::Y)).collect(),
            wheel_plane: Some((Vec3::new(-0.8, 0.0, 1.4), 0.0)),
            above_ground: Some((Vec3::new(0.0, 0.0, 0.0), Vec3::Y)),
            anchor: pos + wheels[0],
            box_min: Vec3::new(-1.0, -0.6, -2.35),
            box_max: Vec3::new(1.0, 0.7, 2.35),
            airborne: false,
        }
    }

    /// A kerb face across the road ahead of the car at z = 2.3, `height` metres tall, facing the car.
    fn kerb_face(height: f32) -> Option<[Vec3; 3]> {
        Some([Vec3::new(-1.0, 0.0, 2.3), Vec3::new(1.0, 0.0, 2.3), Vec3::new(1.0, height, 2.3)])
    }

    #[test]
    fn a_low_kerb_face_is_driven_over_not_hit() {
        let f = frame(20.0);
        // the sensor sphere rides the kerb's top edge: the contact normal arrives tilted
        let tilted = Vec3::new(0.0, 0.7, -0.7).normalize();
        let (a, n) = f.validate(kerb_face(0.15), Vec3::new(0.0, 0.2, 2.2), Vec3::new(0.0, 0.15, 2.3), tilted).expect("kept");
        assert_eq!(n, Vec3::Y, "re-pointed to the car's up axis");
        // the plane passes through the front left wheel's hub (0.3 m up): the world point under it is no penetration
        assert!((a - Vec3::new(0.0, 0.3, 2.2)).length() < 1e-6, "projected onto the wheel plane: {a:?}");
        assert!((a - Vec3::new(0.0, 0.15, 2.3)).dot(n) > 0.0);
    }

    #[test]
    fn a_step_taller_than_a_kerb_is_a_wall() {
        let f = frame(20.0);
        let (_, n) = f.validate(kerb_face(0.5), Vec3::new(0.0, 0.3, 2.2), Vec3::new(0.0, 0.3, 2.3), Vec3::NEG_Z).expect("kept");
        assert_eq!(n, Vec3::NEG_Z, "not culled: a face 0.5 m tall is a wall on the console too");
    }

    #[test]
    fn a_ramp_is_culled_near_the_wheels_and_real_higher_up() {
        let f = frame(20.0);
        let ramp = Some([Vec3::new(-1.0, 0.0, 2.3), Vec3::new(1.0, 0.0, 2.3), Vec3::new(1.0, 1.0, 5.0)]);
        let ramp_n = Vec3::new(0.0, 0.94, -0.34);
        let low = f.validate(ramp, Vec3::new(0.0, 0.15, 2.2), Vec3::new(0.0, 0.1, 2.3), ramp_n).unwrap();
        assert_eq!(low.1, Vec3::Y);
        let high = f.validate(ramp, Vec3::new(0.0, 0.9, 2.2), Vec3::new(0.0, 0.8, 2.3), ramp_n).unwrap();
        assert_eq!(high.1, ramp_n, "above the cull height the ramp surface is a real contact");
    }

    #[test]
    fn slow_cars_keep_everything_and_the_cull_height_ramps_up_with_speed() {
        let slow = frame(3.0); // 6.7 mph
        let (_, n) = slow.validate(kerb_face(0.15), Vec3::new(0.0, 0.2, 2.2), Vec3::new(0.0, 0.15, 2.3), Vec3::new(0.0, 0.7, -0.7).normalize()).unwrap();
        assert!((n - Vec3::new(0.0, 0.7, -0.7).normalize()).length() < 1e-5, "below 10 mph nothing is culled");
        // flattening happens even then
        let (_, flat) = slow.validate(None, Vec3::ZERO, Vec3::Z, Vec3::new(0.1, 0.3, -0.9).normalize()).unwrap();
        assert_eq!(flat.y, 0.0);
        // 17.5 mph: half the cull height (0.2 m): a point 0.3 m above the plane is not culled, 0.1 m is
        let mid = frame(7.8);
        let tri = Some([Vec3::new(-1.0, 0.0, 2.3), Vec3::new(1.0, 0.0, 2.3), Vec3::new(1.0, 1.0, 5.0)]);
        let ramp_n = Vec3::new(0.0, 0.94, -0.34);
        assert_eq!(mid.validate(tri, Vec3::new(0.0, 0.2, 2.2), Vec3::new(0.0, 0.1, 2.3), ramp_n).unwrap().1, Vec3::Y);
        assert_eq!(mid.validate(tri, Vec3::new(0.0, 0.4, 2.2), Vec3::new(0.0, 0.3, 2.3), ramp_n).unwrap().1, ramp_n);
    }

    #[test]
    fn a_contact_far_to_the_side_is_dropped() {
        let f = frame(20.0);
        assert!(f.validate(None, Vec3::new(3.0, 0.3, 0.0), Vec3::new(3.0, 0.3, 0.0), Vec3::NEG_X).is_none());
        assert!(f.validate(None, Vec3::new(1.05, 0.3, 0.0), Vec3::new(1.05, 0.3, 0.0), Vec3::NEG_X).is_some());
    }

    #[test]
    fn height_above_road_is_the_lowest_over_the_wheel_planes() {
        let mut f = frame(20.0);
        assert!((f.height_above_road(Vec3::new(0.0, 0.3, 0.0)) - 0.3).abs() < 1e-6);
        f.road[0] = (Vec3::new(0.0, -0.5, 0.0), Vec3::Y);
        assert!((f.height_above_road(Vec3::new(0.0, 0.3, 0.0)) - 0.3).abs() < 1e-6, "min of 0.8 and 0.3");
        f.road.clear();
        assert_eq!(f.height_above_road(Vec3::ZERO), 0.0, "uses the ground below the centre");
        f.above_ground = None;
        assert_eq!(f.height_above_road(Vec3::ZERO), f32::MAX);
    }
    #[test]
    fn fast_airborne_cars_still_recognise_curbs_from_the_ground_below() {
        let mut f = frame(90.0);
        f.road.clear();
        f.wheel_plane = None;
        f.airborne = true;
        let (a, n) = f.validate(kerb_face(0.15), Vec3::new(0.0, 0.2, 2.2), Vec3::new(0.0, 0.15, 2.3), Vec3::NEG_Z).unwrap();
        assert_eq!(n, Vec3::Y);
        let mut body = crate::body::Body::new(1500.0, Vec3::new(1.0, 0.6, 2.35), f.pos);
        body.lin = f.lin;
        let c = crate::crash_state::WorldContact { point_on_car: a, point_on_world: Vec3::new(0.0, 0.15, 2.3), normal: n };
        let b = crate::crash_state::CrashBox { min: f.box_min, max: f.box_max };
        assert_eq!(crate::crash_state::classify_world_contact(&body, &b, 1.0, &c, f.dt), None);
        assert_eq!(f.validate(kerb_face(0.8), Vec3::new(0.0, 0.5, 2.2), Vec3::new(0.0, 0.5, 2.3), Vec3::NEG_Z).unwrap().1, Vec3::NEG_Z);
    }

}
