//! Translational fixed-tick CCD adapter for already integrated vehicle bodies.
//! The handling/world step remains authoritative. Only the collision impulse's
//! remaining-time displacement is added to its predicted endpoint.
use crate::{
    body::Body,
    dynamic_contact::{self, BoxShape, Contact},
};
use glam::Vec3;

/// Swept AABB rejection followed by the shared OBB SAT, over the tick that just ran.
pub fn sweep_step(
    mut a: BoxShape,
    end_a: Vec3,
    mut b: BoxShape,
    end_b: Vec3,
    dt: f32,
) -> Option<Contact> {
    if !dt.is_finite() || dt <= 0. || !end_a.is_finite() || !end_b.is_finite() {
        return None;
    }
    let ra = Vec3::splat(a.half.length());
    let rb = Vec3::splat(b.half.length());
    let lo_a = a.centre.min(end_a) - ra;
    let hi_a = a.centre.max(end_a) + ra;
    let lo_b = b.centre.min(end_b) - rb;
    let hi_b = b.centre.max(end_b) + rb;
    if lo_a.cmpgt(hi_b).any() || lo_b.cmpgt(hi_a).any() {
        return None;
    }
    a.velocity = (end_a - a.centre) / dt;
    b.velocity = (end_b - b.centre) / dt;
    dynamic_contact::sweep(a, b, dt)
}

/// Pre-impulse contact velocity at the same TOI positions used by resolution.
/// Linear pre-velocities remain separate evidence for identifying an aggressor.
pub fn relative_velocity_at_contact(
    a: &Body,
    b: &Body,
    contact: Contact,
    start_a: Vec3,
    start_b: Vec3,
    dt: f32,
) -> Vec3 {
    let fraction = (contact.time / dt).clamp(0., 1.);
    let pa = start_a.lerp(a.pos, fraction);
    let pb = start_b.lerp(b.pos, fraction);
    a.lin + a.ang.cross(contact.point - pa) - b.lin - b.ang.cross(contact.point - pb)
}

/// Keep deformation geometry at TOI, separately from the world-space event point.
pub fn local_points_at_contact(
    a: &Body,
    b: &Body,
    contact: Contact,
    start_a: Vec3,
    start_b: Vec3,
    dt: f32,
) -> [Vec3; 2] {
    let fraction = (contact.time / dt).clamp(0., 1.);
    let pa = start_a.lerp(a.pos, fraction);
    let pb = start_b.lerp(b.pos, fraction);
    [
        a.rot.transpose() * (contact.point - pa),
        b.rot.transpose() * (contact.point - pb),
    ]
}

/// Resolve at TOI, then add only the new velocity's remaining-tick contribution.
/// This avoids re-running suspension, controls or world contacts during CCD.
pub fn resolve_step(
    a: &mut Body,
    b: &mut Body,
    contact: Contact,
    start_a: Vec3,
    start_b: Vec3,
    dt: f32,
) -> f32 {
    if !dt.is_finite()
        || dt <= 0.
        || !contact.time.is_finite()
        || contact.time < 0.
        || contact.time > dt
        || !start_a.is_finite()
        || !start_b.is_finite()
        || !a.pos.is_finite()
        || !b.pos.is_finite()
    {
        return 0.;
    }
    let remaining = dt - contact.time.clamp(0., dt);
    let travel_a = (a.pos - start_a) * (remaining / dt);
    let travel_b = (b.pos - start_b) * (remaining / dt);
    if !travel_a.is_finite() || !travel_b.is_finite() {
        return 0.;
    }
    let before_a = a.lin;
    let before_b = b.lin;
    a.pos -= travel_a;
    b.pos -= travel_b;
    let impulse = dynamic_contact::resolve(a, b, contact);
    a.pos += travel_a + (a.lin - before_a) * remaining;
    b.pos += travel_b + (b.lin - before_b) * remaining;
    impulse
}
#[cfg(test)]
mod tests {
    use super::*;
    use glam::Mat3;
    fn shape(pos: Vec3) -> BoxShape {
        BoxShape {
            centre: pos,
            axes: Mat3::IDENTITY,
            half: Vec3::ONE,
            velocity: Vec3::ZERO,
        }
    }
    #[test]
    fn actual_previous_tick_catches_crossing_and_integrates_impulse_remainder() {
        let start = Vec3::NEG_X * 6.;
        let end = Vec3::X * 4.;
        let dt = 1. / 60.;
        let c = sweep_step(shape(start), end, shape(Vec3::ZERO), Vec3::ZERO, dt).unwrap();
        let mut a = Body::new(1000., Vec3::ONE, end);
        let mut b = Body::new(1000., Vec3::ONE, Vec3::ZERO);
        a.lin = Vec3::X * 600.;
        assert!(resolve_step(&mut a, &mut b, c, start, Vec3::ZERO, dt) > 0.);
        assert!((b.pos.x - a.pos.x - 2.).abs() < 1e-5);
        assert!((a.lin.x - 300.).abs() < 1e-5 && (b.lin.x - 300.).abs() < 1e-5);
    }
    #[test]
    fn does_not_predict_a_contact_from_the_next_tick() {
        assert!(sweep_step(
            shape(Vec3::NEG_X * 6.),
            Vec3::NEG_X * 3.,
            shape(Vec3::ZERO),
            Vec3::ZERO,
            1. / 60.
        )
        .is_none());
    }
    #[test]
    fn swept_broadphase_accepts_both_fast_paths() {
        let c = sweep_step(
            shape(Vec3::NEG_X * 8.),
            Vec3::X * 8.,
            shape(Vec3::X * 8.),
            Vec3::NEG_X * 8.,
            1. / 60.,
        )
        .unwrap();
        assert!(c.time > 0. && c.time < 1. / 60.);
    }
    #[test]
    fn invalid_step_inputs_preserve_body_positions() {
        let mut a = Body::new(1000., Vec3::ONE, Vec3::X);
        let mut b = Body::new(1000., Vec3::ONE, Vec3::ZERO);
        let c = Contact {
            normal: Vec3::X,
            point: Vec3::ZERO,
            time: 0.,
            depth: 0.,
        };
        for (start, dt) in [
            (Vec3::X, 0.),
            (Vec3::X, f32::NAN),
            (Vec3::splat(f32::NAN), 1. / 60.),
        ] {
            assert_eq!(resolve_step(&mut a, &mut b, c, start, Vec3::ZERO, dt), 0.);
            assert_eq!(a.pos, Vec3::X);
            assert_eq!(b.pos, Vec3::ZERO);
        }
    }
    #[test]
    fn toi_local_offsets_survive_remaining_tick_drift() {
        let mut a = Body::new(1000., Vec3::ONE, Vec3::X * 4.);
        let mut b = Body::new(1000., Vec3::ONE, Vec3::ZERO);
        a.lin = Vec3::X * 600.;
        let start = Vec3::NEG_X * 6.;
        let dt = 1. / 60.;
        let contact = sweep_step(shape(start), a.pos, shape(Vec3::ZERO), b.pos, dt).unwrap();
        let local = local_points_at_contact(&a, &b, contact, start, Vec3::ZERO, dt);
        assert!((local[0] - Vec3::X).length() < 1e-5);
        assert!((local[1] - Vec3::NEG_X).length() < 1e-5);
        resolve_step(&mut a, &mut b, contact, start, Vec3::ZERO, dt);
        assert!((contact.point - a.pos - local[0]).length() > 1.);
        assert!((local[0] - Vec3::X).length() < 1e-5);
    }
}
