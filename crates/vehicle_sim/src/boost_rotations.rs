//! ActiveRaceCar::UpdateInAirRotations, BrnActiveRaceCar.cpp:2343-2403.
//! Signed local-space angular integration is independent of completed stunt detection.
use glam::{Mat3, Vec3};

#[derive(Debug, Default, Clone)]
pub struct BoostRotations {
    current: Vec3,
    rotating: bool,
    stable_time: f32,
}

impl BoostRotations {
    /// `stable_wheels` means every existing road wheel is attached and has traction.
    /// Missing wheels are ignored, exactly as the source's mabWheelExists predicate.
    pub fn update(&mut self, dt: f32, rotation: Mat3, world_angular_velocity: Vec3,
        time_in_air: f32, stable_wheels: bool) {
        if time_in_air > 0.0 {
            self.stable_time = 0.0;
            self.rotating = true;
        } else if self.rotating {
            if stable_wheels { self.stable_time += dt; } else { self.stable_time = 0.0; }
            // The console's unordered compare also retires a NaN stable timer.
            if !(self.stable_time < 1.0) {
                self.rotating = false;
                self.current = Vec3::ZERO;
            }
        }
        if self.rotating {
            self.current += rotation.transpose() * world_angular_velocity * dt;
        }
    }

    pub fn rotations(&self) -> Vec3 { self.current }

    /// The boost consumer ignores pitch and uses the larger current yaw/roll magnitude.
    pub fn angle_radians(&self) -> f32 { self.current.y.abs().max(self.current.z.abs()) }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn opposite_yaw_cancels_instead_of_accumulating_absolute_spin() {
        let mut r = BoostRotations::default();
        r.update(0.5, Mat3::IDENTITY, Vec3::Y * 4.0, 0.1, false);
        assert_eq!(r.angle_radians(), 2.0);
        r.update(0.5, Mat3::IDENTITY, Vec3::Y * -4.0, 0.2, false);
        assert_eq!(r.rotations(), Vec3::ZERO);
    }

    #[test]
    fn world_spin_is_transformed_to_body_roll_and_pitch_is_ignored() {
        let mut r = BoostRotations::default();
        let rotation = Mat3::from_rotation_y(std::f32::consts::FRAC_PI_2);
        r.update(0.5, rotation, rotation * Vec3::new(8.0, 2.0, -6.0), 0.1, false);
        assert!((r.rotations() - Vec3::new(4.0, 1.0, -3.0)).length() < 1e-5);
        assert!((r.angle_radians() - 3.0).abs() < 1e-5);
    }

    #[test]
    fn landing_keeps_integration_until_one_uninterrupted_second_stable() {
        let mut r = BoostRotations::default();
        r.update(0.25, Mat3::IDENTITY, Vec3::Y, 0.1, false);
        r.update(0.75, Mat3::IDENTITY, Vec3::Y, 0.0, true);
        assert_eq!(r.angle_radians(), 1.0);
        r.update(0.25, Mat3::IDENTITY, Vec3::Y, 0.0, false);
        assert_eq!(r.angle_radians(), 1.25);
        r.update(0.75, Mat3::IDENTITY, Vec3::Y, 0.0, true);
        assert_eq!(r.angle_radians(), 2.0);
        r.update(0.25, Mat3::IDENTITY, Vec3::Y * 100.0, 0.0, true);
        assert_eq!(r.rotations(), Vec3::ZERO);
        r.update(0.25, Mat3::IDENTITY, Vec3::Y, 0.0, false);
        assert_eq!(r.rotations(), Vec3::ZERO);
    }

    #[test]
    fn fresh_grounded_car_does_not_integrate_and_new_air_rearms_it() {
        let mut r = BoostRotations::default();
        r.update(1.0, Mat3::IDENTITY, Vec3::Y, 0.0, false);
        assert_eq!(r.rotations(), Vec3::ZERO);
        r.update(0.5, Mat3::IDENTITY, -Vec3::Z, 0.1, true);
        assert_eq!(r.angle_radians(), 0.5);
        r = BoostRotations::default();
        assert_eq!(r.rotations(), Vec3::ZERO);
    }
}
