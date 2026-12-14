//! Fixed-tick contact evidence shared by physics consumers. No gameplay policy lives here.
use glam::Vec3;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CollisionCategory {
    Vehicle,
    World,
    Debris,
    Prop,
}

/// A contact normal points from B (or the world obstacle) toward A.
/// `damage` is filled by the damage consumer, in A/B order. World B velocity is zero.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CollisionResult {
    pub a: u32,
    pub b: Option<u32>,
    pub tick: u64,
    pub point: Vec3,
    /// Body-space contact offsets at TOI, A/B order. Geometry stays local even
    /// when remaining-tick impulse drift moves the body before deformation.
    pub contact_local: Option<[Vec3; 2]>,
    pub normal: Vec3,
    pub pre_velocities: [Vec3; 2],
    pub relative_velocity: Vec3,
    pub impact_speed: f32,
    pub impulse: f32,
    /// Direction of A's velocity relative to B before resolution.
    pub impact_direction: Vec3,
    pub category: CollisionCategory,
    pub damage: [f32; 2],
}
impl CollisionResult {
    pub fn with_contact_local(mut self, points: [Vec3; 2]) -> Self {
        if points.iter().all(|p| p.is_finite()) {
            self.contact_local = Some(points);
        }
        self
    }
    /// Include angular point velocity while retaining linear vehicle velocities
    /// for directed attacker attribution. Nonfinite evidence is ignored.
    pub fn with_relative_velocity(mut self, relative: Vec3) -> Self {
        if relative.is_finite() {
            self.relative_velocity = relative;
            self.impact_speed = (-relative.dot(self.normal)).max(0.);
            self.impact_direction = relative.normalize_or_zero();
        }
        self
    }
    pub fn new(
        a: u32,
        b: Option<u32>,
        tick: u64,
        point: Vec3,
        normal: Vec3,
        pre_velocities: [Vec3; 2],
        impulse: f32,
        category: CollisionCategory,
    ) -> Self {
        let normal = normal.normalize_or_zero();
        let relative_velocity = pre_velocities[0] - pre_velocities[1];
        Self {
            a,
            b,
            tick,
            point,
            contact_local: None,
            normal,
            pre_velocities,
            relative_velocity,
            impact_speed: (-relative_velocity.dot(normal)).max(0.),
            impulse,
            impact_direction: relative_velocity.normalize_or_zero(),
            category,
            damage: [0.; 2],
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn normal_closing_speed_ignores_tangential_scraping() {
        let result = CollisionResult::new(
            1,
            Some(2),
            9,
            Vec3::ZERO,
            Vec3::NEG_X,
            [Vec3::new(12., 0., 80.), Vec3::X * 2.],
            5000.,
            CollisionCategory::Vehicle,
        );
        assert_eq!(result.impact_speed, 10.);
        assert_eq!(result.relative_velocity, Vec3::new(10., 0., 80.));
        assert_eq!(result.damage, [0.; 2]);
    }
    #[test]
    fn separating_pair_has_no_impact_speed() {
        let result = CollisionResult::new(
            1,
            None,
            9,
            Vec3::ZERO,
            Vec3::X,
            [Vec3::X * 10., Vec3::ZERO],
            0.,
            CollisionCategory::World,
        );
        assert_eq!(result.impact_speed, 0.);
    }
}
