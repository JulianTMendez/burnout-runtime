//! Momentum bridge for the existing detached-part FreeBody simulation.
//! World response remains in bp_deform; this adds equal/opposite vehicle response.
use bp_deform::parts::FreeBody;
use glam::Vec3;
use vehicle_sim::{
    body::Body,
    collision_result::{CollisionCategory, CollisionResult},
    dynamic_contact::{self, BoxShape},
};

fn local_extent(free: &FreeBody) -> Vec3 {
    free.corners
        .iter()
        .fold(Vec3::splat(free.contact_radius.max(0.01)), |e, c| {
            e.max((free.rot0.transpose() * *c).abs())
        })
}

pub fn collide(
    free: &mut FreeBody,
    car: &mut Body,
    half: Vec3,
    previous: Vec3,
    vehicle: u32,
    part: u32,
    tick: u64,
) -> Option<CollisionResult> {
    let dt = 1.0 / 60.0;
    if !free.mass.is_finite() || free.mass <= 0.0 || free.corners.is_empty() {
        return None;
    }
    let extent = local_extent(free);
    // Cheap conservative swept bounds before the 15-axis test.
    let reach = half.length()
        + extent.length()
        + (car.pos - previous).length()
        + (free.pos - free.prev_pos).length();
    if car.pos.distance_squared(free.pos) > reach * reach {
        return None;
    }
    let end_a = car.pos;
    let end_b = free.pos;
    let va = car.lin;
    let vb = free.lin;
    let travel_a = (end_a - previous) / dt;
    let travel_b = (end_b - free.prev_pos) / dt;
    let contact = dynamic_contact::sweep(
        BoxShape {
            centre: previous,
            axes: car.rot,
            half,
            velocity: travel_a,
        },
        BoxShape {
            centre: free.prev_pos,
            axes: free.rot,
            half: extent,
            velocity: travel_b,
        },
        dt,
    )?;
    let mut part_body = Body::new(free.mass, extent, free.prev_pos + travel_b * contact.time);
    part_body.rot = free.rot;
    part_body.local_inv_inertia = free.inv_inertia;
    part_body.update_world_inertia();
    part_body.lin = free.lin;
    part_body.ang = free.ang;
    let at_a = previous + travel_a * contact.time;
    let at_b = part_body.pos;
    car.pos = at_a;
    let relative = car.point_velocity(contact.point, vehicle_sim::body::Space::World)
        - part_body.point_velocity(contact.point, vehicle_sim::body::Space::World);
    let local = [
        car.rot.transpose() * (contact.point - at_a),
        part_body.rot.transpose() * (contact.point - at_b),
    ];
    let impulse = dynamic_contact::resolve(car, &mut part_body, contact);
    car.pos = end_a + (car.pos - at_a) + (car.lin - va) * (dt - contact.time);
    free.pos = end_b + (part_body.pos - at_b) + (part_body.lin - vb) * (dt - contact.time);
    free.lin = part_body.lin;
    free.ang = part_body.ang;
    if impulse > 0.0 {
        free.resting = 0.0;
    }
    (impulse > 0.0).then(|| {
        let mut result = CollisionResult::new(
            vehicle,
            Some(part),
            tick,
            contact.point,
            contact.normal,
            [va, vb],
            impulse,
            CollisionCategory::Debris,
        );
        result.contact_local = Some(local);
        result.relative_velocity = relative;
        result.impact_speed = (-relative.dot(contact.normal)).max(0.0);
        result.impact_direction = relative.normalize_or_zero();
        result
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::{Mat3, Mat4};
    #[test]
    fn debris_transfers_momentum_back_to_vehicle() {
        let mut car = Body::new(1000.0, Vec3::ONE, Vec3::ZERO);
        let mut f = FreeBody {
            pos0: Vec3::ZERO,
            rot0: Mat3::IDENTITY,
            base: Mat4::IDENTITY,
            pos: Vec3::new(-1.4, 0.0, 0.0),
            rot: Mat3::IDENTITY,
            prev_pos: Vec3::new(-2.0, 0.0, 0.0),
            prev_rot: Mat3::IDENTITY,
            lin: Vec3::X * 36.0,
            ang: Vec3::ZERO,
            corners: vec![Vec3::splat(0.5), Vec3::splat(-0.5)],
            inv_inertia: Vec3::ONE,
            resting: 0.0,
            mass: 100.0,
            drag: 0.0,
            max_lin: 60.0,
            max_ang: 200.0,
            restitution: 0.0,
            contact_radius: 0.03,
            age: 1.0,
        };
        let rotated = Mat3::from_rotation_y(std::f32::consts::FRAC_PI_2);
        f.rot0 = rotated;
        f.corners = vec![
            rotated * Vec3::new(0.2, 0.3, 2.0),
            rotated * Vec3::new(-0.2, -0.3, -2.0),
        ];
        assert!((local_extent(&f) - Vec3::new(0.2, 0.3, 2.0)).length() < 1e-5);
        f.rot0 = Mat3::IDENTITY;
        f.corners = vec![Vec3::splat(0.5), Vec3::splat(-0.5)];
        let before = car.lin * car.mass + f.lin * f.mass;
        let r = collide(&mut f, &mut car, Vec3::ONE, Vec3::ZERO, 1, 2, 4).unwrap();
        assert!(r.impulse > 0.0 && car.lin.x > 0.0);
        assert!((car.lin * car.mass + f.lin * f.mass - before).length() < 0.01);
        assert!(car.pos.is_finite() && f.pos.is_finite());
    }
}
