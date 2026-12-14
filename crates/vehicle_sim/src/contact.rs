//! Body-vs-world contact through the car's deformation sensors: the original's model, re-implemented
//! from behaviour notes (research/vehicle/crash.md). Replaces the sampled-box solver in
//! `crash.rs` whenever a deformation spec is available.
//!
//! What happens each step (STRONG unless marked):
//! 1. **Gather.** Every body sensor sphere (the four wheel spheres are not body sensors) is tested
//!    against the world. A contact is kept for the position solve, and the sensor *latches* the
//!    contact it reaches first this step: its motion over the step must carry it into the surface
//!    (`-motion . n > 0`) and the time of impact `separation / approach` must lie in [0, 1]
//!    (already touching counts as 0).
//! 2. **Order.** Latched contacts are applied in ascending `velocity_dir . n`: the surfaces the car
//!    drives most squarely into go first.
//! 3. **Impulse.** For each, if the contact point is closing (`v_point . n < 0`), the zero-restitution
//!    collision impulse `|v_n| / (1/m + n . ((I^-1 (r x n)) x r))` is formed and halved.
//! 4. **Crumple.** The impulse is split onto the car's six body axes. On each axis it pushes along,
//!    the sensor absorbs a speed-dependent fraction (the dent, see `bp_deform::solve`) and the
//!    rest reaches the car body:
//!    - not crashing ("wall" response): a quarter of it; for a surface that is not floor-like
//!      (impulse direction `y < 0.65`) the vertical part is dropped, the lever arm is flattened to
//!      the contact's height of the centre of mass and its forward component shortened to 70 %;
//!    - crashing: all of it at the contact point.
//! 5. **Scrape.** The sliding velocity at the contact wears the sensor's paint (the scratch ladder in
//!    `bp_deform::solve`, driving or crashing). While crashing it also feeds an extra impulse
//!    `-t_hat * |J| * min(|t|, 1) * 5 * dt` and a force `-t * m * 0.9`, both at the contact. While
//!    driving there is no friction from body contacts at all, which is why cars slide along walls.
//! 6. Velocities are updated after every contact.
//! 7. **Position.** After the transform is integrated, each kept contact pushes the car out along its
//!    normal by its remaining depth (two passes).
//!
//! A driving car's contacts first go through `validate` (the original's race-car contact validator, via
//! `gather_validated`); `ContactFilter`'s below-the-wheel-plane rule is the older stand-in and is off in the car.
//! UNKNOWN: the original's sphere-vs-triangle generator (swept); here a static sphere
//! enlarged by the step's motion is used.

use crate::body::{Body, Space};
use glam::Vec3;

pub const NUM_DIRECTIONS: usize = 6;
/// The six signed body axes impulses are split onto: +x, -x, +y, -y, +z, -z.
pub const AXES: [Vec3; NUM_DIRECTIONS] = [Vec3::X, Vec3::NEG_X, Vec3::Y, Vec3::NEG_Y, Vec3::Z, Vec3::NEG_Z];

/// Shape applied to every world impulse (the first and only solver iteration: `(0 + 1) / 2`).
pub const WORLD_IMPULSE_SHAPE: f32 = 0.5;
/// Fraction of the unabsorbed impulse a non-crashing car's body receives from a world contact.
pub const WALL_IMPULSE_PRESCALE: f32 = 0.25;
/// World impulse directions with `y` below this are walls: vertical part and lever height dropped.
pub const WALL_DIRECTION_Y: f32 = 0.65;
/// Forward lever scale for wall contacts.
pub const WALL_LEVER_Z_SCALE: f32 = 0.7;
/// Crashing: scale of the sliding-friction impulse at a world contact.
pub const CRASH_WORLD_SCRAPE_SCALE: f32 = 5.0;
/// Crashing: scale of the sliding-friction force at a world contact.
pub const CRASH_LOCAL_FORCE_SCALE: f32 = 0.9;
/// Sliding speeds below `sqrt` of this give no scrape.
pub const MIN_TANGENTIAL_SQ: f32 = 1e-4;
/// Most contacts a sensor keeps for the position solve (UNKNOWN in the original; nearest kept).
pub const MAX_STORED_PER_SENSOR: usize = 8;
/// `KF_MIN_SWEPT_SPHERE_SPEED` (BrnDeformableObject_BBox.cpp): forward speed (m/s) above which a driving car uses swept spheres.
pub const SWEPT_SPHERE_MIN_SPEED: f32 = 6.0;
/// `KVF_SWEPT_SPHERE_SPEED_SCALE` (0.44704): mph -> m/s.
const MPH_TO_MPS: f32 = 0.447_039_99;
/// LIKELY: margin above the tyres' contact plane below which body contacts are ignored.
pub const WHEEL_PLANE_MARGIN: f32 = 0.1;

/// The deformable side of the car, seen from the contact code.
pub trait Crumple {
    /// Number of body sensors (wheel sensors excluded).
    fn sensor_count(&self) -> usize;
    /// Sensor sphere centre in the car body frame (origin at the centre of mass), metres.
    fn sensor_centre(&self, i: usize) -> Vec3;
    fn sensor_radius(&self, i: usize) -> f32;
    /// Dent sensor `i` with a body-frame impulse; return per `AXES` direction the part of the
    /// impulse that reaches the car body (0 for directions the impulse does not push along).
    fn absorb(&mut self, i: usize, local_impulse: Vec3, inv_inertia: f32, closing_speed: f32, dt: f32, crashing: bool) -> [f32; NUM_DIRECTIONS];
    /// Wear sensor `i`'s paint for a contact that slides along the surface at `sliding_speed` (m/s) with the
    /// contact impulse magnitude `scaled_impulse` (already scaled by `min(sliding_speed, 1)`).
    fn scratch(&mut self, _i: usize, _sliding_speed: f32, _scaled_impulse: f32, _dt: f32, _crashing: bool) {}
}

/// A point of the world near a query sphere.
#[derive(Debug, Clone, Copy)]
pub struct WorldTouch {
    /// Closest point on the surface.
    pub point: Vec3,
    /// Unit surface normal facing the query centre; only used when the centre lies on the
    /// surface (otherwise the contact direction is closest point -> centre).
    pub normal: Vec3,
    /// The triangle's corners, when the world can tell (the contact validator needs them to tell kerbs from walls).
    pub tri: Option<[Vec3; 3]>,
}

/// `query(centre, radius)`: surfaces within `radius` of `centre`.
pub type SphereQuery<'a> = &'a dyn Fn(Vec3, f32) -> Vec<WorldTouch>;

/// The contact a sensor latched this step.
#[derive(Debug, Clone, Copy)]
pub struct SensorContact {
    pub sensor: usize,
    /// Deepest point of the sensor sphere along `-normal`, world space.
    pub point_on_car: Vec3,
    pub point_on_world: Vec3,
    /// Out of the world, towards the car.
    pub normal: Vec3,
    /// Fraction of the step at which the sphere reaches the surface (0 = already touching).
    pub impact_time: f32,
}

#[derive(Debug, Clone, Copy)]
struct Stored {
    /// Car point in the body frame (relative to the centre of mass) when gathered.
    local_a: Vec3,
    point_b: Vec3,
    normal: Vec3,
    /// Separation after this step's motion (smaller = deeper).
    projected: f32,
}

/// One step's contacts.
#[derive(Debug, Clone, Default)]
pub struct ContactPass {
    pub latched: Vec<SensorContact>,
    stored: Vec<Vec<Stored>>,
}

impl ContactPass {
    /// One line per kept contact (sensor, depth now, normal) and per latched contact.
    pub fn debug_summary(&self, body: &Body) -> String {
        let mut out = String::new();
        for (i, list) in self.stored.iter().enumerate() {
            for c in list {
                let a = body.pos + body.rot * c.local_a;
                out += &format!("  kept s{i} depth {:.3} n {:.2} proj {:.3}\n", (c.point_b - a).dot(c.normal), c.normal, c.projected);
            }
        }
        for c in &self.latched {
            out += &format!("  latched s{} t {:.2} n {:.2}\n", c.sensor, c.impact_time, c.normal);
        }
        out
    }
}

/// A contact the car is touching and sliding along (an underbody on the road, a body against a wall): where, the surface
/// normal and the speed along the surface. The effects turn it into grinding sparks.
#[derive(Debug, Clone, Copy)]
pub struct Scrape {
    pub point: Vec3,
    pub normal: Vec3,
    pub speed: f32,
}

/// What the contact response did this step.
#[derive(Debug, Clone, Copy, Default)]
pub struct ContactOutcome {
    /// The deepest contact the car is touching and sliding along this step, whether or not it is closing on it.
    pub scrape: Option<Scrape>,
    /// Impulse deliveries to the body (one per contact and body axis).
    pub world_collisions: u32,
    pub contacts_applied: u32,
    /// The hardest applied contact: (point, normal, closing speed).
    pub hardest: Option<(Vec3, Vec3, f32)>,
}

/// Height of the tyres' contact plane in the body frame and whether the filter applies.
#[derive(Debug, Clone, Copy)]
pub struct ContactFilter {
    pub wheel_plane_y: f32,
    pub ignore_below_wheel_plane: bool,
}

/// Step 1: find every sensor's contacts and its latched first contact.
pub fn gather(body: &Body, crumple: &dyn Crumple, query: SphereQuery, dt: f32, filter: ContactFilter) -> ContactPass {
    gather_validated(body, crumple, query, dt, filter, None)
}

/// `gather`, with the original's contact validation (`validate`) in front of every contact: kerbs and ramps
/// become upward pushes, walls stay walls. `frame` is `None` for a crashing car, which keeps every contact.
pub fn gather_validated(body: &Body, crumple: &dyn Crumple, query: SphereQuery, dt: f32, filter: ContactFilter, frame: Option<&crate::validate::CarFrame>) -> ContactPass {
    let n_sensors = crumple.sensor_count();
    let mut pass = ContactPass { latched: Vec::new(), stored: vec![Vec::new(); n_sensors] };
    let up = body.y_axis();
    let rot_t = body.rot.transpose();
    // `DeformableObject::IsUsingSweptSpheres @0x825B42A8`: a driving car (not crashing) faster than 6 m/s
    // forward is collided with swept spheres (`IntersectTriangle4SweptSphere`), whose world contacts carry the
    // triangle's FACE normal (`TriangleNormal`, the slot `AddContactResultsToQueue` reads on the world path) and
    // a car point brought back along the sweep (`P - D t`). Slower, the in-place kernel's closest-point
    // direction stands. With the closest-point direction at speed, the crease where a ramp's steeper face
    // rises out of its lead-in reported a normal tilted toward the car, and the head-on test wrecked it.
    let swept = frame.is_some_and(|f| f.speed_mph * MPH_TO_MPS > SWEPT_SPHERE_MIN_SPEED);
    for i in 0..n_sensors {
        let r = crumple.sensor_radius(i);
        let arm = body.rot * crumple.sensor_centre(i);
        let centre = body.pos + arm;
        let motion = (body.lin + body.ang.cross(arm)) * dt;
        let mut best: Option<SensorContact> = None;
        let touches = query(centre, r + motion.length());
        for touch in &touches {
            let mut t = *touch;
            let mut swept_car_point = None;
            let n = if let Some(tri) = t.tri {
                // The enlarged sphere is only a broad-phase query. Test the real sensor
                // along its motion before keeping any contact or pushing the body out.
                let Some((fraction, point, normal)) = sweep_triangle(centre, motion, r, tri, t.normal) else { continue };
                let hit_centre = centre + motion * fraction;
                if edge_covered_by_face(hit_centre, point, tri, &touches) { continue; }
                t.point = point;
                if swept {
                    // the face normal, on the side the sensor approaches from
                    let face = (tri[1] - tri[0]).cross(tri[2] - tri[0]).normalize_or_zero();
                    let face = if face.dot(hit_centre - point) < 0.0 { -face } else { face };
                    if face == Vec3::ZERO { normal } else {
                        swept_car_point = Some(point - motion * fraction);
                        face
                    }
                } else {
                    normal
                }
            } else {
                let towards = centre - t.point;
                let dist = towards.length();
                if dist > 1e-4 { towards / dist } else { t.normal }
            };
            if filter.ignore_below_wheel_plane && (t.point - body.pos).dot(up) < filter.wheel_plane_y + WHEEL_PLANE_MARGIN {
                continue;
            }
            let mut a = swept_car_point.unwrap_or(centre - n * r);
            let mut n = n;
            if let Some(f) = frame {
                match f.validate(t.tri, a, t.point, n) {
                    Some((va, vn)) => (a, n) = (va, vn),
                    None => continue,
                }
            }
            let separation = (a - t.point).dot(n);
            let approach = -motion.dot(n);
            let ratio = if approach != 0.0 { separation / approach } else { 0.0 };
            let impact_time = if ratio > 0.0 || ratio.is_nan() { ratio } else { 0.0 };
            let stored = Stored { local_a: rot_t * (a - body.pos), point_b: t.point, normal: n, projected: (a + motion - t.point).dot(n) };
            let list = &mut pass.stored[i];
            if list.len() < MAX_STORED_PER_SENSOR {
                list.push(stored);
            } else if let Some(worst) = list.iter_mut().max_by(|x, y| x.projected.total_cmp(&y.projected)) {
                if stored.projected < worst.projected {
                    *worst = stored;
                }
            }
            if approach > 0.0 && (0.0..=1.0).contains(&impact_time) && best.is_none_or(|b| impact_time < b.impact_time) {
                best = Some(SensorContact { sensor: i, point_on_car: a, point_on_world: t.point, normal: n, impact_time });
            }
        }
        pass.latched.extend(best);
    }
    pass
}

/// Closest point on a triangle, including its finite edges and vertices.
fn closest_triangle(p: Vec3, [a, b, c]: [Vec3; 3]) -> Vec3 {
    let (ab, ac, ap) = (b - a, c - a, p - a);
    let (d1, d2) = (ab.dot(ap), ac.dot(ap));
    if d1 <= 0.0 && d2 <= 0.0 { return a; }
    let bp = p - b;
    let (d3, d4) = (ab.dot(bp), ac.dot(bp));
    if d3 >= 0.0 && d4 <= d3 { return b; }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 { return a + ab * (d1 / (d1 - d3)); }
    let cp = p - c;
    let (d5, d6) = (ab.dot(cp), ac.dot(cp));
    if d6 >= 0.0 && d5 <= d6 { return c; }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 { return a + ac * (d2 / (d2 - d6)); }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && d4 >= d3 && d5 >= d6 { return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6))); }
    let inv = 1.0 / (va + vb + vc);
    a + ab * (vb * inv) + ac * (vc * inv)
}

/// Conservative advancement of a sphere against a convex triangle. Distance to the
/// triangle is convex along the sweep, so a non-closing tangent cannot hide a later hit.
fn sweep_triangle(centre: Vec3, motion: Vec3, radius: f32, tri: [Vec3; 3], fallback: Vec3) -> Option<(f32, Vec3, Vec3)> {
    if (tri[1] - tri[0]).cross(tri[2] - tri[0]).length_squared() < 1e-12 { return None; }
    let mut fraction = 0.0;
    for _ in 0..32 {
        let at = centre + motion * fraction;
        let point = closest_triangle(at, tri);
        let delta = at - point;
        let distance = delta.length();
        let normal = if distance > 1e-6 { delta / distance } else { fallback };
        let gap = distance - radius;
        if gap <= 1e-5 { return Some((fraction, point, normal)); }
        let closing = -motion.dot(normal);
        if closing <= 1e-8 { return None; }
        fraction += gap / closing;
        if fraction > 1.0 + 1e-5 { return None; }
        fraction = fraction.min(1.0);
    }
    None
}

/// Shared diagonals in a continuous wall/road are not physical edges. If another
/// coplanar triangle covers the sphere's face projection, its face contact takes over.
fn edge_covered_by_face(centre: Vec3, point: Vec3, tri: [Vec3; 3], touches: &[WorldTouch]) -> bool {
    let normal = (tri[1] - tri[0]).cross(tri[2] - tri[0]).normalize_or_zero();
    let projection = centre - normal * (centre - tri[0]).dot(normal);
    if projection.distance_squared(point) < 1e-8 { return false; }
    touches.iter().filter_map(|t| t.tri).any(|other| {
        let n = (other[1] - other[0]).cross(other[2] - other[0]).normalize_or_zero();
        n.dot(normal).abs() > 0.9999 && (other[0] - tri[0]).dot(normal).abs() < 1e-4
            && closest_triangle(projection, other).distance_squared(projection) < 1e-8
    })
}

/// Step 2: application order (stable insertion order on ties).
pub fn order(body: &Body, pass: &ContactPass) -> Vec<usize> {
    let dir = body.lin.normalize_or_zero();
    let mut idx: Vec<usize> = (0..pass.latched.len()).collect();
    idx.sort_by(|&a, &b| dir.dot(pass.latched[a].normal).total_cmp(&dir.dot(pass.latched[b].normal)));
    idx
}

/// `1/m + n . ((I^-1 (r x n)) x r)` at world point `p`.
pub fn contact_denominator(body: &Body, p: Vec3, n: Vec3) -> f32 {
    let r = p - body.pos;
    1.0 / body.mass + n.dot((body.world_inverse_inertia() * r.cross(n)).cross(r))
}

/// Non-crashing body response to a body-axis impulse from a world contact.
pub fn wall_contact_impulse(body: &mut Body, local_impulse: Vec3, world_dir: Vec3, contact: Vec3) {
    let mut j = local_impulse * WALL_IMPULSE_PRESCALE;
    let mut at = body.rot.transpose() * (contact - body.pos);
    if world_dir.y < WALL_DIRECTION_Y {
        j.y = 0.0;
        at.y = 0.0;
        at.z *= WALL_LEVER_Z_SCALE;
    }
    let (lin, ang) = body.impulses_from_local(j, Space::Body, at, Space::Body);
    body.add_world_impulse(lin);
    body.add_world_angular_impulse(ang);
}

/// Crashing body response to a body-axis impulse. World contacts apply the angular part raw;
/// car contacts scale it by the car's `CarAngularImpulseScale`.
pub fn crashed_contact_impulse(body: &mut Body, local_impulse: Vec3, contact: Vec3, world_contact: bool, car_angular_scale: f32) {
    let (lin, mut ang) = body.impulses_from_local(local_impulse, Space::Body, contact, Space::World);
    if !world_contact {
        ang *= car_angular_scale;
    }
    body.add_world_impulse(lin);
    body.add_world_angular_impulse(ang);
}

/// How far past touching a stored contact may still be (m) to count as a scrape.
const SCRAPE_MARGIN: f32 = 0.01;

/// The most deeply pressed contact still touching after this step's motion that the car slides along. Only contacts that
/// close on the surface during the step are latched, so a car skimming the road (an underbody grinding) is found here.
fn deepest_scrape(body: &Body, pass: &ContactPass) -> Option<Scrape> {
    let mut best: Option<(f32, Scrape)> = None;
    for s in pass.stored.iter().flatten() {
        if s.projected > SCRAPE_MARGIN {
            continue;
        }
        let point = body.pos + body.rot * s.local_a;
        let v = body.lin + body.ang.cross(point - body.pos);
        let slide_sq = (v - s.normal * v.dot(s.normal)).length_squared();
        if slide_sq < MIN_TANGENTIAL_SQ {
            continue;
        }
        if best.is_none_or(|(deepest, _)| s.projected < deepest) {
            best = Some((s.projected, Scrape { point, normal: s.normal, speed: slide_sq.sqrt() }));
        }
    }
    best.map(|(_, scrape)| scrape)
}

/// Steps 2-6 for world contacts.
pub fn apply_world(body: &mut Body, crumple: &mut dyn Crumple, pass: &ContactPass, dt: f32, crashing: bool) -> ContactOutcome {
    let mut out = ContactOutcome { scrape: deepest_scrape(body, pass), ..ContactOutcome::default() };
    for k in order(body, pass) {
        let c = pass.latched[k];
        let n = c.normal;
        let r = c.point_on_car - body.pos;
        let v = body.lin + body.ang.cross(r);
        let vn = v.dot(n);
        if vn >= 0.0 {
            continue;
        }
        let denom = contact_denominator(body, c.point_on_car, n);
        let impulse = n * (vn / denom).abs() * WORLD_IMPULSE_SHAPE;
        let mag = impulse.length();
        let dir = if mag > 0.0 { impulse / mag } else { n };
        let local = body.rot.transpose() * impulse;
        let to_body = crumple.absorb(c.sensor, local, denom, -vn, dt, crashing);
        for (d, share) in to_body.iter().enumerate() {
            if *share <= 0.0 {
                continue;
            }
            let j = AXES[d] * *share;
            if crashing {
                crashed_contact_impulse(body, j, c.point_on_car, true, 1.0);
            } else {
                wall_contact_impulse(body, j, dir, c.point_on_car);
            }
            out.world_collisions += 1;
        }
        // sliding along the surface: scrapes the paint (always) and drags the car (crashing only)
        let t = v - n * vn;
        let t2 = t.length_squared();
        if t2 >= MIN_TANGENTIAL_SQ {
            let tl = t2.sqrt();
            let scraped = mag * tl.clamp(0.0, 1.0);
            crumple.scratch(c.sensor, tl, scraped, dt, crashing);
            if crashing {
                let away = -t / tl;
                body.add_local_impulse(away * scraped * CRASH_WORLD_SCRAPE_SCALE * dt, Space::World, c.point_on_car, Space::World);
                body.add_local_force(away * tl * body.mass * CRASH_LOCAL_FORCE_SCALE, Space::World, c.point_on_car, Space::World);
            }
        }
        body.calculate_new_velocity(dt);
        out.contacts_applied += 1;
        if out.hardest.is_none_or(|(_, _, s)| -vn > s) {
            out.hardest = Some((c.point_on_car, n, -vn));
        }
    }
    out
}

/// A sensor's kept contacts, minus those another of its contacts already covers.
fn pruned(list: &[Stored]) -> Vec<Stored> {
    let mut v: Vec<Stored> = list.to_vec();
    let mut i = 0;
    'outer: while i < v.len() {
        let mut j = i + 1;
        while j < v.len() {
            let diff = v[i].point_b - v[j].point_b;
            if v[j].projected >= v[i].projected {
                if diff.dot(v[i].normal) >= 0.0 {
                    v.swap_remove(j);
                    continue;
                }
            } else if diff.dot(v[j].normal) < 0.0 {
                v.swap_remove(i);
                continue 'outer;
            }
            j += 1;
        }
        i += 1;
    }
    v
}

/// Step 7: push the car out of the world (two passes over every kept contact).
pub fn resolve_penetration(body: &mut Body, pass: &ContactPass) -> f32 {
    let contacts: Vec<Stored> = pass.stored.iter().flat_map(|l| pruned(l)).collect();
    let start = body.pos;
    for _ in 0..2 {
        for c in &contacts {
            let a = body.pos + body.rot * c.local_a;
            let depth = (c.point_b - a).dot(c.normal).max(0.0);
            body.pos += c.normal * depth;
        }
    }
    (body.pos - start).length()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A car-sized ring of sensors; absorbs a fixed fraction.
    struct Ring {
        centres: Vec<Vec3>,
        absorbed_fraction: f32,
        hits: Vec<usize>,
    }

    impl Crumple for Ring {
        fn sensor_count(&self) -> usize {
            self.centres.len()
        }
        fn sensor_centre(&self, i: usize) -> Vec3 {
            self.centres[i]
        }
        fn sensor_radius(&self, _: usize) -> f32 {
            0.45
        }
        fn absorb(&mut self, i: usize, local: Vec3, _: f32, _: f32, _: f32, _: bool) -> [f32; NUM_DIRECTIONS] {
            self.hits.push(i);
            let mut out = [0.0; NUM_DIRECTIONS];
            for d in 0..NUM_DIRECTIONS {
                let p = local.dot(AXES[d]);
                if p > 0.0 {
                    out[d] = p * (1.0 - self.absorbed_fraction);
                }
            }
            out
        }
    }

    fn ring() -> Ring {
        let mut centres = Vec::new();
        for z in [-1.8f32, 0.0, 1.8] {
            for x in [-0.6f32, 0.6] {
                centres.push(Vec3::new(x, 0.1, z));
            }
        }
        Ring { centres, absorbed_fraction: 0.2, hits: Vec::new() }
    }

    /// A wall `z = wall_z` facing -z (towards a car driving along +z).
    fn wall(wall_z: f32) -> impl Fn(Vec3, f32) -> Vec<WorldTouch> {
        move |c: Vec3, r: f32| {
            let d = wall_z - c.z;
            if d < r {
                vec![WorldTouch { point: Vec3::new(c.x, c.y, wall_z), normal: Vec3::NEG_Z, tri: None }]
            } else {
                vec![]
            }
        }
    }

    fn car(speed: f32) -> Body {
        let mut b = Body::new(1500.0, Vec3::new(0.9, 0.6, 2.3), Vec3::new(0.0, 0.7, 0.0));
        b.lin = Vec3::new(0.0, 0.0, speed);
        b
    }

    const NO_FILTER: ContactFilter = ContactFilter { wheel_plane_y: -10.0, ignore_below_wheel_plane: false };

    #[test]
    fn a_sensor_moving_into_a_wall_latches_its_first_contact() {
        let b = car(20.0);
        let mut r = ring();
        let w = wall(2.4);
        let pass = gather(&b, &r, &w, 1.0 / 60.0, NO_FILTER);
        // only the two front sensors (z = 1.8, reaching 2.25 + 0.33 of motion) touch
        assert_eq!(pass.latched.len(), 2);
        for c in &pass.latched {
            assert!(r.centres[c.sensor].z > 1.0);
            assert!((0.0..=1.0).contains(&c.impact_time), "{}", c.impact_time);
        }
        let out = apply_world(&mut b.clone(), &mut r, &pass, 1.0 / 60.0, false);
        assert_eq!(out.contacts_applied, 2);
    }

    #[test]
    fn a_driving_car_loses_speed_into_a_wall_without_bouncing_or_tunnelling() {
        let mut b = car(30.0);
        let mut r = ring();
        let w = wall(2.4);
        let dt = 1.0 / 60.0;
        let mut min_v: f32 = f32::MAX;
        for _ in 0..120 {
            let pass = gather(&b, &r, &w, dt, NO_FILTER);
            apply_world(&mut b, &mut r, &pass, dt, false);
            b.integrate_transform(dt);
            resolve_penetration(&mut b, &pass);
            min_v = min_v.min(b.lin.z);
            // front sensor surface never ends up past the wall
            assert!(b.pos.z + 1.8 + 0.45 <= 2.4 + 1e-3, "tunnelled: {}", b.pos.z);
        }
        assert!(b.lin.z < 1.0, "still driving into the wall at {}", b.lin.z);
        assert!(min_v > -3.0, "bounced back at {min_v}");
        assert!(b.ang.length() < 0.5, "a square hit should not spin the car: {}", b.ang);
    }

    #[test]
    fn crashing_hits_harder_than_driving_hits() {
        let run = |crashing: bool| {
            let mut b = car(25.0);
            let mut r = ring();
            let w = wall(2.3);
            let pass = gather(&b, &r, &w, 1.0 / 60.0, NO_FILTER);
            apply_world(&mut b, &mut r, &pass, 1.0 / 60.0, crashing);
            25.0 - b.lin.z
        };
        let (drive, crash) = (run(false), run(true));
        assert!(drive > 0.0);
        assert!(crash > drive * 2.0, "drive {drive} crash {crash}");
    }

    #[test]
    fn sliding_along_a_wall_has_no_friction_unless_crashing() {
        // wall beside the car (x = -1.0 face, normal +x), car moving along it
        let side = |c: Vec3, r: f32| {
            let d = c.x - -1.0;
            if d < r {
                vec![WorldTouch { point: Vec3::new(-1.0, c.y, c.z), normal: Vec3::X, tri: None }]
            } else {
                vec![]
            }
        };
        let run = |crashing: bool| {
            let mut b = car(20.0);
            b.lin.x = -2.0;
            let mut r = ring();
            let pass = gather(&b, &r, &side, 1.0 / 60.0, NO_FILTER);
            apply_world(&mut b, &mut r, &pass, 1.0 / 60.0, crashing);
            b.lin.z
        };
        assert!((run(false) - 20.0).abs() < 1e-3, "driving: {}", run(false));
        assert!(run(true) < 19.5, "crashing: {}", run(true));
    }

    #[test]
    fn an_underbody_sliding_along_the_road_reports_scrapes_without_closing_in() {
        let road = |c: Vec3, r: f32| {
            if c.y - r < 0.0 {
                vec![WorldTouch { point: Vec3::new(c.x, 0.0, c.z), normal: Vec3::Y, tri: None }]
            } else {
                vec![]
            }
        };
        // sensors dipping 5 cm into the road, moving along it at 20 m/s and not at all into it
        let mut low = car(20.0);
        low.pos = Vec3::new(0.0, 0.3, 0.0);
        let mut r = ring();
        let pass = gather(&low, &r, &road, 1.0 / 60.0, NO_FILTER);
        let out = apply_world(&mut low, &mut r, &pass, 1.0 / 60.0, false);
        let s = out.scrape.unwrap_or_else(|| panic!("no scrape reported ({} contacts latched)", pass.latched.len()));
        assert!(s.normal.y > 0.9, "{:?}", s.normal);
        assert!((s.speed - 20.0).abs() < 1.0, "{}", s.speed);
        assert!(pass.latched.is_empty(), "nothing closes on the road, so nothing is latched");
        // a car riding clear of the road reports none
        let mut high = car(20.0);
        let mut r = ring();
        let pass = gather(&high, &r, &road, 1.0 / 60.0, NO_FILTER);
        let out = apply_world(&mut high, &mut r, &pass, 1.0 / 60.0, false);
        assert!(out.scrape.is_none());
    }

    #[test]
    fn a_kerb_edge_below_a_sensor_is_not_a_wall() {
        // a kerb whose vertical face (normal -x) ends in an edge below and ahead of the sensor:
        // the face plane would put the sensor 0.2 m "inside", the edge itself is out of reach
        let kerb = |c: Vec3, r: f32| {
            let edge = c + Vec3::new(0.25, -0.45, 0.0);
            if (c - edge).length() < r {
                vec![WorldTouch { point: edge, normal: Vec3::NEG_X, tri: None }]
            } else {
                vec![]
            }
        };
        let mut b = car(5.0);
        b.lin = Vec3::new(5.0, 0.0, 0.0);
        let r = Ring { centres: vec![Vec3::ZERO], absorbed_fraction: 0.2, hits: Vec::new() };
        let pass = gather(&b, &r, &kerb, 1.0 / 60.0, NO_FILTER);
        assert!(pass.latched.is_empty(), "{:?}", pass.latched);
        assert_eq!(resolve_penetration(&mut b, &pass), 0.0);
    }

    #[test]
    fn the_road_under_the_tyres_is_ignored_while_driving() {
        let ground = |c: Vec3, r: f32| {
            if c.y < r {
                vec![WorldTouch { point: Vec3::new(c.x, 0.0, c.z), normal: Vec3::Y, tri: None }]
            } else {
                vec![]
            }
        };
        // car at ride height, sensors hanging low enough to brush the road
        let mut b = car(10.0);
        b.lin.y = -1.0;
        let mut r = ring();
        for c in &mut r.centres {
            c.y = -0.4;
        }
        let filter = ContactFilter { wheel_plane_y: -0.7, ignore_below_wheel_plane: true };
        assert!(gather(&b, &r, &ground, 1.0 / 60.0, filter).latched.is_empty());
        let filter = ContactFilter { ignore_below_wheel_plane: false, ..filter };
        assert!(!gather(&b, &r, &ground, 1.0 / 60.0, filter).latched.is_empty());
    }
    fn triangle_query(tris: Vec<[Vec3; 3]>) -> impl Fn(Vec3, f32) -> Vec<WorldTouch> {
        move |c, r| tris.iter().filter_map(|t| {
            let point = closest_triangle(c, *t);
            (c.distance(point) < r).then_some(WorldTouch { point, normal: (t[1]-t[0]).cross(t[2]-t[0]).normalize(), tri: Some(*t) })
        }).collect()
    }

    #[test]
    fn nearby_triangle_edges_outside_the_actual_sweep_do_not_wreck_or_push_the_car() {
        let mut b = car(100.0);
        let sensors = Ring { centres: vec![Vec3::new(0.0, 0.0, 1.8)], absorbed_fraction: 0.2, hits: vec![] };
        // A wall beside the path, with its edge ahead in the enlarged query sphere.
        let query = triangle_query(vec![[Vec3::new(1.0, -2.0, 3.0), Vec3::new(1.0, 2.0, 3.0), Vec3::new(1.0, 2.0, 6.0)]]);
        let pass = gather(&b, &sensors, &query, 1.0 / 60.0, NO_FILTER);
        assert!(pass.latched.is_empty(), "false edge hit: {:?}", pass.latched);
        b.integrate_transform(1.0 / 60.0);
        assert_eq!(resolve_penetration(&mut b, &pass), 0.0);
    }

    #[test]
    fn a_fast_wall_scrape_does_not_hit_the_shared_triangle_diagonal() {
        let mut b = car(100.0);
        let sensors = Ring { centres: vec![Vec3::ZERO], absorbed_fraction: 0.2, hits: vec![] };
        let (a, c, d, e) = (Vec3::new(-0.3,-2.0,-3.0),Vec3::new(-0.3,2.0,-3.0),Vec3::new(-0.3,2.0,3.0),Vec3::new(-0.3,-2.0,3.0));
        let query = triangle_query(vec![[a,c,d],[a,d,e]]);
        let pass = gather(&b, &sensors, &query, 1.0 / 60.0, NO_FILTER);
        assert!(pass.latched.is_empty(), "shared diagonal became a wall: {:?}", pass.latched);
        let before = b.lin;
        let mut sensors = sensors;
        apply_world(&mut b, &mut sensors, &pass, 1.0 / 60.0, false);
        assert_eq!(b.lin, before);
        b.integrate_transform(1.0 / 60.0);
        resolve_penetration(&mut b, &pass);
        assert!((b.pos.z - 100.0/60.0).abs() < 1e-5);
    }

    /// The bottom edge of a 30 degree ramp face 0.45 m above the road (just over the validator's 0.4 m cull
    /// height, like the crease where a ramp's steep face rises out of its lead-in), met by a front sensor at
    /// 65 m/s. The closest-point direction at that edge tilts toward the car and passes the head-on test;
    /// the swept contact's face normal (`IntersectTriangle4SweptSphere`'s TriangleNormal) does not.
    #[test]
    fn a_fast_car_meeting_a_ramp_edge_gets_the_face_normal_and_drives_up_it() {
        let speed = 65.0;
        let mut b = car(speed);
        b.pos = Vec3::new(0.0, 0.75, 1.635);
        let sensors = Ring { centres: vec![Vec3::new(0.0, 0.0, 1.6)], absorbed_fraction: 0.2, hits: vec![] };
        let rise = 30f32.to_radians().tan();
        let (e0, e1) = (Vec3::new(-3.0, 0.45, 4.0), Vec3::new(3.0, 0.45, 4.0));
        let (t0, t1) = (Vec3::new(-3.0, 0.45 + 3.0 * rise, 7.0), Vec3::new(3.0, 0.45 + 3.0 * rise, 7.0));
        let query = triangle_query(vec![[e0, t0, e1], [e1, t0, t1]]);
        let wheels = [Vec3::new(-0.8, -0.75, 1.4), Vec3::new(0.8, -0.75, 1.4), Vec3::new(-0.8, -0.75, -1.4), Vec3::new(0.8, -0.75, -1.4)];
        let frame = crate::validate::CarFrame {
            pos: b.pos,
            x: Vec3::X,
            y: Vec3::Y,
            z: Vec3::Z,
            lin: b.lin,
            dt: 1.0 / 60.0,
            speed_mph: speed / MPH_TO_MPS,
            road: wheels.iter().map(|w| (Vec3::new(w.x, 0.0, b.pos.z + w.z), Vec3::Y)).collect(),
            wheel_plane: Some((Vec3::new(-0.8, 0.0, b.pos.z + 1.4), 0.0)),
            above_ground: Some((Vec3::new(0.0, 0.0, b.pos.z), Vec3::Y)),
            anchor: b.pos + wheels[0],
            box_min: Vec3::new(-1.0, -0.75, -2.35),
            box_max: Vec3::new(1.0, 0.7, 2.35),
            airborne: false,
        };
        let crash_box = crate::crash_state::CrashBox { min: Vec3::new(-1.0, -0.6, -2.35), max: Vec3::new(1.0, 0.6, 2.35) };
        let wrecks = |pass: &ContactPass| {
            let contacts: Vec<_> = pass.latched.iter().map(|c| crate::crash_state::WorldContact { point_on_car: c.point_on_car, point_on_world: c.point_on_world, normal: c.normal }).collect();
            crate::crash_state::first_world_crash(&b, &crash_box, 1.0, &contacts, 1.0 / 60.0).map(|(k, _)| k)
        };
        // the closest-point direction (the in-place kernel's, what this port used at every speed)
        let unswept = gather(&b, &sensors, &query, 1.0 / 60.0, NO_FILTER);
        assert_eq!(wrecks(&unswept), Some(crate::crash_state::WorldCrashKind::HeadOn), "{:?}", unswept.latched);
        // a driving car above 6 m/s: swept contacts carry the face normal
        let swept = gather_validated(&b, &sensors, &query, 1.0 / 60.0, NO_FILTER, Some(&frame));
        assert!(!swept.latched.is_empty());
        let face = Vec3::new(0.0, 1.0, -rise).normalize();
        for c in &swept.latched {
            assert!(c.normal.dot(face) > 0.999, "normal {:?}", c.normal);
        }
        assert_eq!(wrecks(&swept), None, "{:?}", swept.latched);
    }

    #[test]
    fn an_actual_fast_head_on_triangle_hit_still_wrecks_the_car() {
        let b = car(100.0);
        let sensors = Ring { centres: vec![Vec3::new(0.0, 0.0, 1.8)], absorbed_fraction: 0.2, hits: vec![] };
        let query = triangle_query(vec![[Vec3::new(-4.0,-3.0,3.0),Vec3::new(4.0,-3.0,3.0),Vec3::new(0.0,5.0,3.0)]]);
        let pass = gather(&b, &sensors, &query, 1.0 / 60.0, NO_FILTER);
        assert_eq!(pass.latched.len(), 1);
        let c = pass.latched[0];
        assert!((c.impact_time - 0.45).abs() < 1e-4);
        let c = crate::crash_state::WorldContact { point_on_car: c.point_on_car, point_on_world: c.point_on_world, normal: c.normal };
        let box_ = crate::crash_state::CrashBox { min: Vec3::new(-1.0,-0.6,-2.35), max: Vec3::new(1.0,0.6,2.35) };
        assert_eq!(crate::crash_state::classify_world_contact(&b, &box_, 1.0, &c, 1.0/60.0), Some(crate::crash_state::WorldCrashKind::HeadOn));
    }

}
