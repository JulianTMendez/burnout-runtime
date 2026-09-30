//! The car as a whole, stepped in the order of the original's driving update. This is the
//! faithful model being built up stage by stage next to the older placeholder `Sim`; stages not
//! ported yet are simply absent from `step` (see research/vehicle/car_physics_port.md).
//!
//! Stage 1 (this file): road contact by traction lines, suspension, gravity, integration and the
//! post-simulation suspension pass.

use crate::body::Body;
use crate::suspension::{AboveGround, LandingState, Suspension, SuspensionAttribs, GRAVITY};
use glam::Vec3;

/// World query: nearest hit of a ray `(origin, direction, max distance)` as `(distance, normal)`.
pub type WorldRay<'a> = &'a dyn Fn([f32; 3], [f32; 3], f32) -> Option<(f32, [f32; 3])>;

/// Below this speed a car with no wheel on the road is not considered to be in the air.
const AIRBORNE_MIN_SPEED: f32 = 1.8;
/// Length of the straight-down probe used for the hard-landing logic.
const ABOVE_GROUND_RAY: f32 = 10.0;

#[derive(Debug, Clone)]
pub struct Car {
    pub body: Body,
    pub susp: Suspension,
    pub land: LandingState,
    pub steps: u64,
}

impl Car {
    /// `wheel_positions` are car-space (model) positions of FL, FR, RL, RR; `half_extent` is the
    /// handling body's half size (from the deformation spec); `com_offset` is the centre of mass.
    pub fn new(attribs: SuspensionAttribs, wheel_positions: [Vec3; 4], radii: [f32; 4], half_extent: Vec3, com_offset: Vec3, pos: Vec3) -> Self {
        let mass = attribs.body_mass;
        let susp = Suspension::new(attribs, wheel_positions, radii, com_offset);
        let land = LandingState { half_extent_y: half_extent.y, ..Default::default() };
        Car { body: Body::new(mass, half_extent, pos), susp, land, steps: 0 }
    }

    pub fn speed_mph(&self) -> f32 {
        self.body.lin.dot(self.body.z_axis()) * 2.236_936_3
    }

    /// Height of the centre of mass above flat ground when every wheel sits at its rest position.
    pub fn rest_height(&self) -> f32 {
        let w = &self.susp.wheels[0];
        w.radius - w.streamed.y
    }

    fn road_contacts(&mut self, world: WorldRay) {
        self.susp.reset_contacts();
        for i in 0..4 {
            let (a, b) = self.susp.traction_line(&self.body, i);
            let d = b - a;
            let len = d.length();
            if len < 1e-6 {
                continue;
            }
            let dir = d / len;
            if let Some((t, n)) = world(a.to_array(), dir.to_array(), len) {
                self.susp.add_traction_point(&self.body, i, Some((a + dir * t, Vec3::from(n))));
            }
        }
        self.land.above_ground = world(self.body.pos.to_array(), [0.0, -1.0, 0.0], ABOVE_GROUND_RAY).map(|(t, n)| AboveGround {
            position: self.body.pos - Vec3::Y * t,
            normal: Vec3::from(n),
            vertical_distance: t,
        });
    }

    fn update_in_air_stats(&mut self, dt: f32) {
        let any_on_ground = self.susp.any_wheel_on_ground();
        let mut airborne = false;
        if !any_on_ground {
            airborne = true;
            if self.land.num_world_collisions != 0 {
                if let Some(g) = self.land.above_ground {
                    if g.vertical_distance <= crate::suspension::ground_distance_check(&self.body, self.land.half_extent_y) {
                        airborne = false;
                    }
                }
            }
            if airborne && self.body.lin.length().abs() <= AIRBORNE_MIN_SPEED {
                airborne = false;
            }
        }
        if airborne {
            self.land.time_without_traction += dt;
            self.land.time_with_traction = 0.0;
        } else {
            self.land.time_without_traction = 0.0;
            self.land.time_with_traction += dt;
        }
        self.land.has_air = airborne;
    }

    /// Advance one fixed step.
    pub fn step(&mut self, dt: f32, world: WorldRay) {
        self.road_contacts(world);
        self.update_in_air_stats(dt);
        // -- driving update (stage 1: suspension only)
        self.susp.update(&mut self.body, &mut self.land, dt);
        // -- body update: gravity, then integrate the transform
        self.body.lin.y -= GRAVITY * dt;
        self.body.integrate_transform(dt);
        self.susp.post_simulation(&mut self.body, &mut self.land, dt);
        self.steps += 1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn flat(y: f32) -> impl Fn([f32; 3], [f32; 3], f32) -> Option<(f32, [f32; 3])> {
        move |o, d, max| {
            if d[1] >= -1e-6 {
                return None;
            }
            let t = (y - o[1]) / d[1];
            (t >= 0.0 && t <= max).then_some((t, [0.0, 1.0, 0.0]))
        }
    }

    fn coupe(start_y: f32) -> Car {
        let wheels = [Vec3::new(-0.788, -0.434, 1.299), Vec3::new(0.788, -0.434, 1.299), Vec3::new(-0.78, -0.434, -1.38), Vec3::new(0.78, -0.434, -1.38)];
        Car::new(SuspensionAttribs::placeholder(), wheels, [0.325; 4], Vec3::new(0.925, 0.578, 2.322), Vec3::ZERO, Vec3::new(0.0, start_y, 0.0))
    }

    #[test]
    fn dropped_car_settles_with_every_wheel_at_its_rest_position() {
        let mut c = coupe(1.6);
        let g = flat(0.0);
        for _ in 0..60 * 8 {
            c.step(1.0 / 60.0, &g);
            assert!(c.body.pos.is_finite());
        }
        let rest = c.rest_height();
        eprintln!("settled at y {:.4} (rest {:.4}), speed {:.4}, wheels {:?}", c.body.pos.y, rest, c.body.lin.length(), c.susp.wheels.iter().map(|w| w.pos.y - w.streamed.y).collect::<Vec<_>>());
        assert!((c.body.pos.y - rest).abs() < 0.02, "settled at {} not {}", c.body.pos.y, rest);
        assert!(c.body.lin.length() < 0.05, "still moving: {}", c.body.lin.length());
        assert!(c.susp.all_wheels_on_ground());
        for w in &c.susp.wheels {
            assert!((w.pos.y - w.streamed.y).abs() < 0.02, "wheel at {} vs rest {}", w.pos.y, w.streamed.y);
        }
        // level: the up axis is still vertical
        assert!(c.body.y_axis().y > 0.999);
    }

    #[test]
    fn deterministic() {
        let run = || {
            let mut c = coupe(1.4);
            let g = flat(0.0);
            for _ in 0..600 {
                c.step(1.0 / 60.0, &g);
            }
            (c.body.pos, c.body.rot, c.body.lin)
        };
        assert_eq!(run(), run());
    }

    #[test]
    fn a_fall_from_height_does_not_bounce_wildly_or_sink() {
        let mut c = coupe(3.0);
        let g = flat(0.0);
        let mut min_y = f32::MAX;
        let mut max_after_land: f32 = 0.0;
        let mut landed = false;
        for _ in 0..60 * 6 {
            c.step(1.0 / 60.0, &g);
            min_y = min_y.min(c.body.pos.y);
            if c.susp.any_wheel_on_ground() {
                landed = true;
            }
            if landed {
                max_after_land = max_after_land.max(c.body.pos.y);
            }
        }
        assert!(landed);
        assert!(min_y > c.rest_height() - 0.25, "bottomed out: min y {min_y}");
        assert!(max_after_land < 3.0, "gained energy: {max_after_land}");
    }

    #[test]
    fn on_a_slope_the_car_tilts_to_match_and_the_rear_loads_more_than_zero() {
        // a 10 degree ramp rising along +z
        let ang = 10f32.to_radians();
        let n = [0.0, ang.cos(), -ang.sin()];
        let ramp = move |o: [f32; 3], d: [f32; 3], max: f32| {
            // plane through the origin with normal n: n.(p) = 0
            let denom = n[0] * d[0] + n[1] * d[1] + n[2] * d[2];
            if denom.abs() < 1e-6 {
                return None;
            }
            let t = -(n[0] * o[0] + n[1] * o[1] + n[2] * o[2]) / denom;
            (t >= 0.0 && t <= max).then_some((t, n))
        };
        let mut c = coupe(1.0);
        for _ in 0..60 * 8 {
            c.step(1.0 / 60.0, &ramp);
            assert!(c.body.pos.is_finite());
        }
        let pitch = c.body.z_axis().y.asin().to_degrees();
        eprintln!("ramp pitch {pitch:.2} deg, slid {:.3} m/s", c.body.lin.length());
        assert!((pitch - 10.0).abs() < 1.5, "pitch {pitch}");
        assert!(c.susp.all_wheels_on_ground());
    }
}
