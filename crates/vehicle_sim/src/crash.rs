//! Body-vs-world contact and crash response.
//!
//! The car body is approximated by a grid of sample points on an oriented box. Each step, a ray
//! from the centre of mass to every sample point is cast against the world; a hit short of the
//! point means the point is inside geometry (penetration = the remaining length). Contacts are
//! resolved with sequential impulses (restitution + Coulomb friction) and a positional push-out.
//!
//! Evidence / confidence:
//! - The original tracks world contacts per car (a wall-contact flag and a world-collision
//!   counter) and reads `CrashSpeedMPS` (collision record, lane 0; the vault stores mph) to decide
//!   when a car crashes. `CarAngularImpulseScale` (lane 1) only scales car-vs-car impulses, so it
//!   is unused here. (STRONG, from the behaviour notes of the original.)
//! - Restitution, friction, the sample grid and the "closing speed >= crash speed" wall crash
//!   rule are this runtime's own placeholders (UNKNOWN for the original). No deformation yet.

use glam::{Quat, Vec3};

#[derive(Debug, Clone, Copy)]
pub struct BodyShape {
    /// Box corners in the car frame, relative to the centre of mass (x left, y up, z forward).
    pub lo: Vec3,
    pub hi: Vec3,
}

#[derive(Debug, Clone)]
pub struct CrashParams {
    pub restitution: f32,
    pub friction: f32,
    /// `CrashSpeedMPS` from the collision record (converted to m/s): impacts whose closing
    /// speed reaches it count as a crash. None disables crash detection.
    pub crash_speed_mps: Option<f32>,
    /// Largest positional correction applied per contact per step, metres.
    pub max_push: f32,
}

impl CrashParams {
    pub fn placeholder() -> Self {
        CrashParams { restitution: 0.25, friction: 0.35, crash_speed_mps: None, max_push: 0.35 }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct Impact {
    pub point: Vec3,
    pub normal: Vec3,
    /// Speed of the contact point into the surface before the response, m/s.
    pub closing_speed: f32,
    pub step: u64,
    pub crash: bool,
}

#[derive(Debug, Clone)]
pub struct CrashModel {
    pub shape: BodyShape,
    pub params: CrashParams,
    pub last_impact: Option<Impact>,
    pub impact_count: u32,
    pub crashed: bool,
    /// True on steps where any body point was touching the world.
    pub contacting: bool,
    points: Vec<Vec3>,
    lowest: f32,
}

struct Contact {
    point: Vec3,
    normal: Vec3,
    pen: f32,
}

impl CrashModel {
    pub fn new(shape: BodyShape, params: CrashParams) -> Self {
        let mut points = Vec::new();
        for ix in 0..3 {
            for iy in 0..3 {
                for iz in 0..3 {
                    if ix == 1 && iy == 1 && iz == 1 {
                        continue;
                    }
                    let f = Vec3::new(ix as f32 / 2.0, iy as f32 / 2.0, iz as f32 / 2.0);
                    points.push(shape.lo + (shape.hi - shape.lo) * f);
                }
            }
        }
        let lowest = shape.lo.y;
        CrashModel { shape, params, last_impact: None, impact_count: 0, crashed: false, contacting: false, points, lowest }
    }

    /// Resolve body contacts for one step. `ray(origin, dir, max) -> (t, normal)` is the world query.
    #[allow(clippy::too_many_arguments)]
    pub fn resolve(
        &mut self,
        mass: f32,
        inertia: Vec3,
        step: u64,
        pos: &mut Vec3,
        rot: Quat,
        lin: &mut Vec3,
        ang: &mut Vec3,
        ray: &dyn Fn([f32; 3], [f32; 3], f32) -> Option<(f32, [f32; 3])>,
    ) {
        self.contacting = false;
        let upright = (rot * Vec3::Y).y > 0.5;
        let mut contacts: Vec<Contact> = Vec::new();
        for p_l in &self.points {
            let p = *pos + rot * *p_l;
            let v = p - *pos;
            let len = v.length();
            if len < 1e-3 {
                continue;
            }
            let dir = v / len;
            let Some((t, n)) = ray(pos.to_array(), dir.to_array(), len) else { continue };
            if t >= len {
                continue;
            }
            let mut n = Vec3::from(n).normalize_or_zero();
            if n == Vec3::ZERO {
                continue;
            }
            if n.dot(dir) > 0.0 {
                n = -n; // make it face the centre of mass
            }
            // The suspension owns the ground while the car is upright: skip floor hits by the
            // lowest layer of points.
            if upright && n.y > 0.7 && (p_l.y - self.lowest) < 0.05 {
                continue;
            }
            contacts.push(Contact { point: *pos + dir * t, normal: n, pen: len - t });
        }
        if contacts.is_empty() {
            return;
        }
        self.contacting = true;

        let inv_i = |w: Vec3| rot * ((rot.inverse() * w) / inertia);
        let mut strongest: Option<Impact> = None;
        for _ in 0..6 {
            for c in &contacts {
                let r = c.point - *pos;
                let vp = *lin + ang.cross(r);
                let vn = vp.dot(c.normal);
                if vn >= 0.0 {
                    continue;
                }
                if strongest.is_none_or(|s| -vn > s.closing_speed) {
                    strongest = Some(Impact { point: c.point, normal: c.normal, closing_speed: -vn, step, crash: false });
                }
                let rn = r.cross(c.normal);
                let k = 1.0 / mass + c.normal.dot(inv_i(rn).cross(r));
                let e = if -vn > 1.5 { self.params.restitution } else { 0.0 };
                let j = -(1.0 + e) * vn / k;
                *lin += c.normal * (j / mass);
                *ang += inv_i(r.cross(c.normal * j));

                // Coulomb friction on the tangential contact velocity
                let vp = *lin + ang.cross(r);
                let vt = vp - c.normal * vp.dot(c.normal);
                let vt_len = vt.length();
                if vt_len > 1e-4 {
                    let t = vt / vt_len;
                    let rt = r.cross(t);
                    let kt = 1.0 / mass + t.dot(inv_i(rt).cross(r));
                    let jt = (vt_len / kt).min(self.params.friction * j);
                    *lin -= t * (jt / mass);
                    *ang -= inv_i(r.cross(t * jt));
                }
            }
        }

        // positional push-out
        let mut corr = Vec3::ZERO;
        for c in &contacts {
            let d = c.pen - corr.dot(c.normal);
            if d > 0.0 {
                corr += c.normal * (d * 0.8).min(self.params.max_push);
            }
        }
        *pos += corr;

        if let Some(mut imp) = strongest {
            if imp.closing_speed > 1.0 {
                imp.crash = self.params.crash_speed_mps.is_some_and(|c| imp.closing_speed >= c);
                self.impact_count += 1;
                self.crashed |= imp.crash;
                self.last_impact = Some(imp);
            }
        }
    }
}
