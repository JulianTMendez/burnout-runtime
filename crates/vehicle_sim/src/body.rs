//! Rigid body with force / impulse accumulators, re-implemented from the documented behaviour of
//! the original's external physics body (clean-room; own code).
//!
//! - Forces and torques accumulate; impulses and angular impulses accumulate; `calculate_new_velocity`
//!   drains all four into the velocities (v += (F dt + J) / m, w += I^-1 (T dt + L)) and clears them.
//! - `add_local_*` take the vector and the application point in body or world space.
//! - `integrate_transform` is first-order: p += v dt; each axis a -= a x (w dt); then the axes are
//!   re-orthonormalised (Gram-Schmidt keeping the handedness of the basis) and the world inverse
//!   inertia refreshed.
//! - Inertia is a solid box derived from half extents (I_xx = m/12 (Y^2 + Z^2) with full extents).
//!
//! Frame: the basis columns of `rot` are the body x (right), y (up), z (forward) axes in world space.

use glam::{Mat3, Vec3};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Space {
    World,
    Body,
}

#[derive(Debug, Clone)]
pub struct Body {
    pub mass: f32,
    /// Diagonal of the local inverse inertia tensor.
    pub local_inv_inertia: Vec3,
    pub pos: Vec3,
    /// Columns: body x, y, z axes in world space.
    pub rot: Mat3,
    pub lin: Vec3,
    pub ang: Vec3,
    force: Vec3,
    torque: Vec3,
    impulse: Vec3,
    ang_impulse: Vec3,
    world_inv_inertia: Mat3,
}

/// Inverse inertia diagonal of a solid box with the given half extents.
pub fn box_inverse_inertia(mass: f32, half_extent: Vec3) -> Vec3 {
    let e = half_extent * 2.0;
    let k = mass / 12.0;
    Vec3::new(1.0 / (k * (e.y * e.y + e.z * e.z)), 1.0 / (k * (e.x * e.x + e.z * e.z)), 1.0 / (k * (e.x * e.x + e.y * e.y)))
}

impl Body {
    pub fn new(mass: f32, half_extent: Vec3, pos: Vec3) -> Self {
        let mut b = Body {
            mass,
            local_inv_inertia: box_inverse_inertia(mass, half_extent),
            pos,
            rot: Mat3::IDENTITY,
            lin: Vec3::ZERO,
            ang: Vec3::ZERO,
            force: Vec3::ZERO,
            torque: Vec3::ZERO,
            impulse: Vec3::ZERO,
            ang_impulse: Vec3::ZERO,
            world_inv_inertia: Mat3::IDENTITY,
        };
        b.update_world_inertia();
        b
    }

    pub fn x_axis(&self) -> Vec3 {
        self.rot.x_axis
    }
    pub fn y_axis(&self) -> Vec3 {
        self.rot.y_axis
    }
    pub fn z_axis(&self) -> Vec3 {
        self.rot.z_axis
    }

    pub fn to_world(&self, local: Vec3) -> Vec3 {
        self.rot * local
    }

    /// World inverse inertia: R * L * R^T.
    pub fn update_world_inertia(&mut self) {
        self.world_inv_inertia = self.rot * Mat3::from_diagonal(self.local_inv_inertia) * self.rot.transpose();
    }

    pub fn world_inverse_inertia(&self) -> Mat3 {
        self.world_inv_inertia
    }

    /// Pending (not yet drained) world torque: C++ `mTotalTorque` (ExternalPhysicsBody.h, +0xF0).
    pub(crate) fn pending_torque_mut(&mut self) -> &mut Vec3 {
        &mut self.torque
    }

    /// Pending (not yet drained) world angular impulse: C++ `mTotalAngularImpulse` (+0x110).
    pub(crate) fn pending_angular_impulse_mut(&mut self) -> &mut Vec3 {
        &mut self.ang_impulse
    }

    pub fn add_world_force(&mut self, f: Vec3) {
        self.force += f;
    }
    pub fn add_world_torque(&mut self, t: Vec3) {
        self.torque += t;
    }
    pub fn add_world_impulse(&mut self, j: Vec3) {
        self.impulse += j;
    }
    pub fn add_world_angular_impulse(&mut self, l: Vec3) {
        self.ang_impulse += l;
    }

    fn arm(&self, position: Vec3, space: Space) -> Vec3 {
        match space {
            Space::World => position - self.pos,
            Space::Body => self.rot * position,
        }
    }

    pub fn add_local_force(&mut self, force: Vec3, force_space: Space, position: Vec3, position_space: Space) {
        let f = if force_space == Space::Body { self.rot * force } else { force };
        let r = self.arm(position, position_space);
        self.force += f;
        self.torque += r.cross(f);
    }

    pub fn add_local_impulse(&mut self, impulse: Vec3, impulse_space: Space, position: Vec3, position_space: Space) {
        let j = if impulse_space == Space::Body { self.rot * impulse } else { impulse };
        let r = self.arm(position, position_space);
        self.impulse += j;
        self.ang_impulse += r.cross(j);
    }

    /// Linear and angular impulse a local impulse would produce, without applying it.
    pub fn impulses_from_local(&self, impulse: Vec3, impulse_space: Space, position: Vec3, position_space: Space) -> (Vec3, Vec3) {
        let j = if impulse_space == Space::Body { self.rot * impulse } else { impulse };
        (j, self.arm(position, position_space).cross(j))
    }

    /// Velocity of a point fixed to the body.
    pub fn point_velocity(&self, position: Vec3, space: Space) -> Vec3 {
        self.lin + self.ang.cross(self.arm(position, space))
    }

    /// Drain the accumulators into the velocities.
    pub fn calculate_new_velocity(&mut self, dt: f32) {
        self.lin += (self.force * dt + self.impulse) / self.mass;
        self.ang += self.world_inv_inertia * (self.torque * dt + self.ang_impulse);
        self.force = Vec3::ZERO;
        self.torque = Vec3::ZERO;
        self.impulse = Vec3::ZERO;
        self.ang_impulse = Vec3::ZERO;
    }

    pub fn integrate_transform(&mut self, dt: f32) {
        self.pos += self.lin * dt;
        let spin = self.ang * dt;
        let x = self.rot.x_axis - self.rot.x_axis.cross(spin);
        let y = self.rot.y_axis - self.rot.y_axis.cross(spin);
        let z = self.rot.z_axis - self.rot.z_axis.cross(spin);
        self.rot = orthonormalize(x, y, z);
        self.update_world_inertia();
    }

    /// Scale angular velocity by `factor^(dt*60)`.
    pub fn dampen_angular_velocity(&mut self, factor: f32, dt: f32) {
        self.ang *= factor.powf(dt * 60.0);
    }

    /// Remove fractions of the angular velocity about the body x (pitch), y (yaw) and z (roll)
    /// axes, each by `damping^(dt*60)`, one after the other (yaw sees the result of pitch, roll the
    /// result of both).
    pub fn damp_pitch_yaw_roll(&mut self, pitch: f32, yaw: f32, roll: f32, dt: f32) {
        if dt.abs() <= f32::EPSILON {
            return;
        }
        let k = dt * 60.0;
        let p = self.ang.dot(self.rot.x_axis);
        self.ang -= self.rot.x_axis * (p * pitch.powf(k));
        let y = self.ang.dot(self.rot.y_axis);
        self.ang -= self.rot.y_axis * (y * yaw.powf(k));
        let r = self.ang.dot(self.rot.z_axis);
        self.ang -= self.rot.z_axis * (r * roll.powf(k));
    }
}

/// Gram-Schmidt keeping the directions (and therefore the handedness) of the inputs: z first,
/// then y orthogonal to z, then x orthogonal to both.
pub fn orthonormalize(x: Vec3, y: Vec3, z: Vec3) -> Mat3 {
    let z = z.normalize_or_zero();
    let y = (y - z * y.dot(z)).normalize_or_zero();
    let x = (x - z * x.dot(z) - y * x.dot(y)).normalize_or_zero();
    Mat3::from_cols(x, y, z)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn box_inertia_matches_the_solid_box_formula() {
        let i = box_inverse_inertia(1200.0, Vec3::new(0.9, 0.6, 2.3));
        let (x, y, z) = (1.8f32, 1.2f32, 4.6f32);
        assert!((1.0 / i.x - 100.0 * (y * y + z * z)).abs() < 1e-2);
        assert!((1.0 / i.y - 100.0 * (x * x + z * z)).abs() < 1e-2);
        assert!((1.0 / i.z - 100.0 * (x * x + y * y)).abs() < 1e-2);
    }

    #[test]
    fn impulse_at_an_offset_spins_the_body_and_moves_it() {
        let mut b = Body::new(1000.0, Vec3::splat(1.0), Vec3::ZERO);
        b.add_local_impulse(Vec3::new(0.0, 0.0, 500.0), Space::World, Vec3::new(1.0, 0.0, 0.0), Space::Body);
        b.calculate_new_velocity(1.0 / 60.0);
        assert!((b.lin.z - 0.5).abs() < 1e-6);
        // r x J = (1,0,0) x (0,0,500) = (0,-500,0): yaw
        assert!(b.ang.y < 0.0 && b.ang.x.abs() < 1e-6);
        // accumulators were consumed
        let before = b.lin;
        b.calculate_new_velocity(1.0 / 60.0);
        assert_eq!(before, b.lin);
    }

    #[test]
    fn spinning_keeps_the_basis_orthonormal_and_right_handed() {
        let mut b = Body::new(1000.0, Vec3::new(1.0, 0.5, 2.0), Vec3::ZERO);
        b.ang = Vec3::new(0.7, 1.3, -0.4);
        let det0 = b.rot.determinant();
        for _ in 0..600 {
            b.integrate_transform(1.0 / 60.0);
        }
        let r = b.rot;
        assert!((r.x_axis.length() - 1.0).abs() < 1e-4 && (r.y_axis.length() - 1.0).abs() < 1e-4 && (r.z_axis.length() - 1.0).abs() < 1e-4);
        assert!(r.x_axis.dot(r.y_axis).abs() < 1e-4 && r.x_axis.dot(r.z_axis).abs() < 1e-4 && r.y_axis.dot(r.z_axis).abs() < 1e-4);
        assert!((r.determinant() - det0).abs() < 1e-3, "handedness changed");
    }

    #[test]
    fn pitch_yaw_roll_damping_acts_per_axis() {
        let mut b = Body::new(1000.0, Vec3::ONE, Vec3::ZERO);
        b.ang = Vec3::new(1.0, 2.0, 3.0);
        b.damp_pitch_yaw_roll(0.0, 1.0, 1.0, 1.0 / 60.0);
        // pitch damping 0: factor 0^1 = 0, nothing removed from the pitch axis; yaw/roll factor 1 removes it all
        assert!((b.ang.x - 1.0).abs() < 1e-6 && b.ang.y.abs() < 1e-6 && b.ang.z.abs() < 1e-6);
    }
}
