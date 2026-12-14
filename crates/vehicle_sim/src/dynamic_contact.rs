//! CPU adapter for dynamic box contacts. Uses the runtime's existing rigid bodies.
//! Game crash/check/slam classification lives in traffic_contact; this narrow phase
//! and zero-restitution impulse solver replace the unavailable RenderWare backend.
use crate::body::{Body, Space};
use glam::{Mat3, Vec3};
#[derive(Debug, Clone, Copy)]
pub struct BoxShape {
    pub centre: Vec3,
    pub axes: Mat3,
    pub half: Vec3,
    pub velocity: Vec3,
}
#[derive(Debug, Clone, Copy)]
pub struct Contact {
    pub normal: Vec3,
    pub point: Vec3,
    pub depth: f32,
    pub time: f32,
}
fn radius(b: BoxShape, n: Vec3) -> f32 {
    b.half.x * n.dot(b.axes.x_axis).abs()
        + b.half.y * n.dot(b.axes.y_axis).abs()
        + b.half.z * n.dot(b.axes.z_axis).abs()
}
/// Translational sweep on all 15 OBB separating axes. No sphere-only hit approximation.
pub fn sweep(a: BoxShape, b: BoxShape, dt: f32) -> Option<Contact> {
    if !valid_shape(a) || !valid_shape(b) || !dt.is_finite() || dt < 0. {
        return None;
    }
    let mut axes = [Vec3::ZERO; 15];
    axes[..6].copy_from_slice(&[
        a.axes.x_axis,
        a.axes.y_axis,
        a.axes.z_axis,
        b.axes.x_axis,
        b.axes.y_axis,
        b.axes.z_axis,
    ]);
    let mut axis_count = 6;
    for x in [a.axes.x_axis, a.axes.y_axis, a.axes.z_axis] {
        for y in [b.axes.x_axis, b.axes.y_axis, b.axes.z_axis] {
            let n = x.cross(y);
            if n.length_squared() > 1e-10 {
                axes[axis_count] = n.normalize();
                axis_count += 1;
            }
        }
    }
    let difference = a.centre - b.centre;
    let velocity = a.velocity - b.velocity;
    let mut enter = 0_f32;
    let mut leave = dt;
    let mut entry_normal = Vec3::ZERO;
    let mut minimum = f32::MAX;
    let mut overlap_normal = Vec3::X;
    let mut touching = true;
    for &n in &axes[..axis_count] {
        let n = n.normalize_or_zero();
        if n == Vec3::ZERO {
            return None;
        }
        let reach = radius(a, n) + radius(b, n);
        let p = difference.dot(n);
        let v = velocity.dot(n);
        if !reach.is_finite() || !p.is_finite() || !v.is_finite() {
            return None;
        }
        let penetration = reach - p.abs();
        if penetration < 0. {
            touching = false;
        }
        if penetration < minimum {
            minimum = penetration;
            overlap_normal = n * if p < 0. || (p == 0. && v > 0.) {
                -1.
            } else {
                1.
            };
        }
        if v.abs() < 1e-7 {
            if p.abs() > reach {
                return None;
            }
            continue;
        }
        let mut lo = (-reach - p) / v;
        let mut hi = (reach - p) / v;
        if lo > hi {
            std::mem::swap(&mut lo, &mut hi);
        }
        if lo > enter {
            enter = lo;
            entry_normal = n * if p + v * lo < 0. { -1. } else { 1. };
        }
        leave = leave.min(hi);
        if enter > leave {
            return None;
        }
    }
    if leave < 0. || enter > dt {
        return None;
    }
    let normal = if touching {
        overlap_normal
    } else {
        entry_normal
    };
    if normal == Vec3::ZERO {
        return None;
    }
    let ca = a.centre + a.velocity * enter;
    let cb = b.centre + b.velocity * enter;
    // Midpoint projected onto the two contacting support planes, avoiding corner torques
    // chosen solely by a support-function tie at an exactly face-on collision.
    let midpoint = (ca + cb) * 0.5;
    let pa = midpoint + normal * ((ca - midpoint).dot(normal) - radius(a, normal));
    let pb = midpoint + normal * ((cb - midpoint).dot(normal) + radius(b, normal));
    Some(Contact {
        normal,
        point: (closest_on_box(a, ca, pa) + closest_on_box(b, cb, pb)) * 0.5,
        depth: if touching { minimum.max(0.) } else { 0. },
        time: enter,
    })
}
/// Resolve one zero-restitution contact using the existing rigid-body impulse path.
/// Contact geometry must be evaluated at the current body transforms (the caller owns
/// time-of-impact stepping). The returned magnitude is the normal impulse in N s.
pub fn resolve(a: &mut Body, b: &mut Body, c: Contact) -> f32 {
    if !valid_body(a)
        || !valid_body(b)
        || !c.point.is_finite()
        || !c.normal.is_finite()
        || !c.depth.is_finite()
        || c.depth < 0.
    {
        return 0.;
    }
    let normal = c.normal.normalize_or_zero();
    if normal == Vec3::ZERO {
        return 0.;
    }
    let closing = -(a.point_velocity(c.point, Space::World)
        - b.point_velocity(c.point, Space::World))
    .dot(normal);
    let ra = c.point - a.pos;
    let rb = c.point - b.pos;
    let inv_a = 1. / a.mass;
    let inv_b = 1. / b.mass;
    let inverse = inv_a
        + inv_b
        + normal.dot(
            (a.world_inverse_inertia() * ra.cross(normal)).cross(ra)
                + (b.world_inverse_inertia() * rb.cross(normal)).cross(rb),
        );
    if !closing.is_finite() || !inverse.is_finite() || inverse <= 0. {
        return 0.;
    }
    let magnitude = closing.max(0.) / inverse;
    if !magnitude.is_finite() {
        return 0.;
    }
    if magnitude > 0. {
        let impulse = normal * magnitude;
        // Validate the whole response before changing either body. Invalid contacts
        // must never leave one half of a momentum transfer applied.
        let da = a.world_inverse_inertia() * ra.cross(impulse);
        let db = b.world_inverse_inertia() * rb.cross(-impulse);
        if !(a.lin + impulse * inv_a).is_finite()
            || !(b.lin - impulse * inv_b).is_finite()
            || !(a.ang + da).is_finite()
            || !(b.ang + db).is_finite()
        {
            return 0.;
        }
        a.add_local_impulse(impulse, Space::World, c.point, Space::World);
        b.add_local_impulse(-impulse, Space::World, c.point, Space::World);
        a.calculate_new_velocity(0.);
        b.calculate_new_velocity(0.);
    }
    if c.depth > 0. {
        let total = inv_a + inv_b;
        // Position-only correction cannot inject kinetic energy. Bound pathological
        // deep overlaps; iterative pileup solving can drain the remainder safely.
        let depth = c.depth.min(2.);
        a.pos += normal * (depth * inv_a / total);
        b.pos -= normal * (depth * inv_b / total);
    }
    magnitude
}

fn valid_shape(b: BoxShape) -> bool {
    b.centre.is_finite()
        && b.velocity.is_finite()
        && b.half.is_finite()
        && b.half.min_element() > 0.
        && b.axes.is_finite()
        && (b.axes.x_axis.length_squared() - 1.).abs() < 0.01
        && (b.axes.y_axis.length_squared() - 1.).abs() < 0.01
        && (b.axes.z_axis.length_squared() - 1.).abs() < 0.01
        && b.axes.x_axis.dot(b.axes.y_axis).abs() < 0.01
        && b.axes.x_axis.dot(b.axes.z_axis).abs() < 0.01
        && b.axes.y_axis.dot(b.axes.z_axis).abs() < 0.01
}

fn valid_body(b: &Body) -> bool {
    b.mass.is_finite()
        && b.mass > 1e-6
        && b.pos.is_finite()
        && b.lin.is_finite()
        && b.ang.is_finite()
        && b.world_inverse_inertia().is_finite()
        && b.local_inv_inertia.is_finite()
        && b.local_inv_inertia.min_element() >= 0.
}

fn closest_on_box(b: BoxShape, centre: Vec3, p: Vec3) -> Vec3 {
    let delta = p - centre;
    centre
        + b.axes.x_axis * delta.dot(b.axes.x_axis).clamp(-b.half.x, b.half.x)
        + b.axes.y_axis * delta.dot(b.axes.y_axis).clamp(-b.half.y, b.half.y)
        + b.axes.z_axis * delta.dot(b.axes.z_axis).clamp(-b.half.z, b.half.z)
}
/// Exact segment-to-box distance followed by conservative advancement. Capsule
/// bounds are broad phase only: passing beside a thin pole cannot hit its AABB.
pub fn sweep_capsule(a: BoxShape, ends: [Vec3; 2], radius: f32, velocity: Vec3, dt: f32) -> Option<Contact> {
    if !valid_shape(a) || !ends.iter().all(|p|p.is_finite()) || !velocity.is_finite()
        || !radius.is_finite() || radius <= 0. || !dt.is_finite() || dt < 0. { return None; }
    let relative = a.velocity - velocity;
    let inv = a.axes.transpose();
    let mut time = 0.;
    for _ in 0..64 {
        let centre = a.centre + relative * time;
        let p = inv * (ends[0] - centre);
        let q = inv * (ends[1] - centre);
        let (on_segment, on_box) = segment_box(p,q,a.half);
        let delta = on_box - on_segment;
        let distance = delta.length();
        if distance <= radius + 1e-5 {
            let (local_normal, depth) = if distance > 1e-7 {
                (delta / distance, (radius-distance).max(0.))
            } else {
                // Segment penetrates the box. Find the least translation separating
                // the entire capsule from a box face, including both segment ends.
                let mut depth=f32::INFINITY;
                let mut normal=Vec3::X;
                for axis in 0..3 {
                    let positive=p[axis].max(q[axis])+radius+a.half[axis];
                    let negative=a.half[axis]-p[axis].min(q[axis])+radius;
                    if positive<depth {depth=positive;normal=Vec3::ZERO;normal[axis]=1.;}
                    if negative<depth {depth=negative;normal=Vec3::ZERO;normal[axis]=-1.;}
                }
                (normal,depth.max(0.))
            };
            let normal=a.axes*local_normal;
            let capsule_point=centre+a.axes*on_segment+normal*radius+velocity*time;
            let box_point=centre+a.axes*on_box+velocity*time;
            return Some(Contact{normal,point:(capsule_point+box_point)*0.5,depth,time});
        }
        let normal=a.axes*(delta/distance);
        let closing=-relative.dot(normal);
        if closing<=1e-7 {return None;}
        let advance=(distance-radius)/closing;
        if !advance.is_finite() || advance<=0. {return None;}
        time+=advance;
        if time>dt {return None;}
    }
    None
}
/// A box volume's authored fatness rounds its edges; it does not enlarge all
/// three half extents into another sharp box. Advance using exact core distance.
pub fn sweep_rounded_box(a:BoxShape,b:BoxShape,fatness:f32,dt:f32)->Option<Contact> {
    if !fatness.is_finite() || fatness<0. || !valid_shape(a) || !valid_shape(b)
        || !dt.is_finite() || dt<0. {return None;}
    if fatness==0. {return sweep(a,b,dt);}
    let relative=a.velocity-b.velocity;
    let mut time=0.;
    for _ in 0..64 {
        let aa=BoxShape{centre:a.centre+relative*time,velocity:Vec3::ZERO,..a};
        let bb=BoxShape{velocity:Vec3::ZERO,..b};
        if let Some(mut c)=sweep(aa,bb,0.) {
            c.depth+=fatness;c.time=time;c.point+=b.velocity*time;
            return Some(c);
        }
        let (pa,pb)=box_distance(aa,bb);
        let delta=pa-pb;let distance=delta.length();
        if distance<=1e-9 {return None;}
        let normal=delta/distance;
        if distance<=fatness+1e-5 {
            return Some(Contact{normal,point:(pa+pb+normal*fatness)*0.5+b.velocity*time,depth:(fatness-distance).max(0.),time});
        }
        let closing=-relative.dot(normal);
        if closing<=1e-7 {return None;}
        time+=(distance-fatness)/closing;
        if time>dt {return None;}
    }
    None
}
fn box_distance(a:BoxShape,b:BoxShape)->(Vec3,Vec3) {
    let corners=|s:BoxShape| std::array::from_fn::<_,8,_>(|i| s.centre+s.axes*(s.half*Vec3::new(
        if i&1==0 {-1.}else{1.},if i&2==0 {-1.}else{1.},if i&4==0 {-1.}else{1.})));
    let ac=corners(a);let bc=corners(b);
    let mut pair=(ac[0],closest_on_box(b,b.centre,ac[0]));
    let mut minimum=pair.0.distance_squared(pair.1);
    let mut consider=|pa:Vec3,pb:Vec3| {let d=pa.distance_squared(pb);if d<minimum{minimum=d;pair=(pa,pb);}};
    for p in ac {consider(p,closest_on_box(b,b.centre,p));}
    for p in bc {consider(closest_on_box(a,a.centre,p),p);}
    // Closest points of disjoint convex boxes are vertex/face or edge/edge.
    let edges:[(usize,usize);12]=[(0,1),(2,3),(4,5),(6,7),(0,2),(1,3),(4,6),(5,7),(0,4),(1,5),(2,6),(3,7)];
    for (a0,a1) in edges {for (b0,b1) in edges {
        let (pa,pb)=segment_pair(ac[a0],ac[a1],bc[b0],bc[b1]);consider(pa,pb);
    }}
    pair
}
fn segment_pair(p:Vec3,q:Vec3,r:Vec3,s:Vec3)->(Vec3,Vec3) {
    let d1=q-p;let d2=s-r;let delta=p-r;
    let a=d1.length_squared();let e=d2.length_squared();let f=d2.dot(delta);
    let (mut u,mut v);
    if a<=1e-12 && e<=1e-12 {return (p,r);}
    if a<=1e-12 {u=0.;v=(f/e).clamp(0.,1.);}
    else {
        let c=d1.dot(delta);
        if e<=1e-12 {v=0.;u=(-c/a).clamp(0.,1.);}
        else {
            let b=d1.dot(d2);let denominator=a*e-b*b;
            u=if denominator>1e-12 {((b*f-c*e)/denominator).clamp(0.,1.)}else{0.};
            v=(b*u+f)/e;
            if v<0. {v=0.;u=(-c/a).clamp(0.,1.);}
            else if v>1. {v=1.;u=((b-c)/a).clamp(0.,1.);}
        }
    }
    (p+d1*u,r+d2*v)
}
/// Minimise the piecewise quadratic squared distance of a line segment to AABB.
/// Slab crossings partition the interval; each interval has an analytic minimum.
fn segment_box(p:Vec3,q:Vec3,half:Vec3)->(Vec3,Vec3) {
    let direction=q-p;
    let mut cuts=vec![0.,1.];
    for axis in 0..3 {
        if direction[axis].abs()>1e-9 {
            for side in [-half[axis],half[axis]] {
                let t=(side-p[axis])/direction[axis];
                if t>0. && t<1. {cuts.push(t);}
            }
        }
    }
    cuts.sort_by(f32::total_cmp);
    let mut best=(p,p.clamp(-half,half));
    let mut minimum=best.0.distance_squared(best.1);
    for pair in cuts.windows(2) {
        let mid=p+direction*((pair[0]+pair[1])*0.5);
        let mut numerator=0.;let mut denominator=0.;
        for axis in 0..3 {
            let bound=if mid[axis] < -half[axis] {Some(-half[axis])}
                else if mid[axis]>half[axis] {Some(half[axis])} else {None};
            if let Some(bound)=bound {
                numerator+=direction[axis]*(p[axis]-bound);
                denominator+=direction[axis]*direction[axis];
            }
        }
        let t=if denominator>0. {(-numerator/denominator).clamp(pair[0],pair[1])} else {pair[0]};
        let at=p+direction*t;let closest=at.clamp(-half,half);
        let distance=at.distance_squared(closest);
        if distance<minimum {minimum=distance;best=(at,closest);}
    }
    best
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn rounded_box_corner_is_not_an_inflated_sharp_box() {
        let mut a=shape(0.,0.);a.half=Vec3::splat(0.5);
        let mut b=a;b.centre=Vec3::new(1.3,0.,1.3);
        assert!(sweep_rounded_box(a,b,0.4,0.).is_none());
        assert!(sweep_rounded_box(a,b,0.43,0.).is_some());
        a.velocity=Vec3::X*1000.;a.centre=Vec3::new(-10.,0.,0.);
        b.centre=Vec3::ZERO;
        assert!((sweep_rounded_box(a,b,0.1,0.02).unwrap().time-0.0089).abs()<1e-6);
    }
    #[test]
    fn capsule_corner_clearance_does_not_hit_bounding_box() {
        let mut car=shape(0.,0.);
        car.half=Vec3::splat(0.5);
        let ends=[Vec3::new(0.8,-3.,0.8),Vec3::new(0.8,3.,0.8)];
        assert!(sweep_capsule(car,ends,0.4,Vec3::ZERO,0.).is_none());
        assert!(sweep_capsule(car,ends,0.43,Vec3::ZERO,0.).is_some());
    }
    #[test]
    fn swept_capsule_catches_fast_pole_and_rejects_parallel_pass() {
        let mut car=shape(-10.,1000.);car.half=Vec3::splat(0.5);
        let ends=[Vec3::new(0.,-3.,0.),Vec3::new(0.,3.,0.)];
        let c=sweep_capsule(car,ends,0.1,Vec3::ZERO,0.02).unwrap();
        assert!((c.time-0.0094).abs()<1e-6);
        assert_eq!(c.normal,Vec3::NEG_X);
        car.centre.z=0.61;
        assert!(sweep_capsule(car,ends,0.1,Vec3::ZERO,0.02).is_none());
    }
    fn shape(x: f32, v: f32) -> BoxShape {
        BoxShape {
            centre: Vec3::new(x, 0., 0.),
            axes: Mat3::IDENTITY,
            half: Vec3::ONE,
            velocity: Vec3::new(v, 0., 0.),
        }
    }
    #[test]
    fn fast_sweep_catches_crossing_without_end_overlap() {
        let c = sweep(shape(-4., 600.), shape(0., 0.), 1. / 60.).unwrap();
        assert!((c.time - 2. / 600.).abs() < 1e-6);
        assert_eq!(c.normal, Vec3::NEG_X);
    }
    #[test]
    fn separating_and_different_elevations_are_not_hits() {
        assert!(sweep(shape(-4., -60.), shape(0., 0.), 1. / 60.).is_none());
        let mut b = shape(0., 0.);
        b.centre.y = 5.;
        assert!(sweep(shape(-4., 600.), b, 1. / 60.).is_none());
    }
    #[test]
    fn equal_mass_impact_conserves_momentum_and_resolves_penetration() {
        let mut a = Body::new(1000., Vec3::ONE, Vec3::new(-1.5, 0., 0.));
        let mut b = Body::new(1000., Vec3::ONE, Vec3::ZERO);
        a.lin = Vec3::X * 10.;
        let c = sweep(shape(-1.5, 10.), shape(0., 0.), 1. / 60.).unwrap();
        assert!(resolve(&mut a, &mut b, c) > 0.);
        assert!((a.lin.x + b.lin.x - 10.).abs() < 1e-5);
        assert!((a.pos.x - b.pos.x).abs() >= 1.9999);
        assert!(a.ang.length() < 1e-5 && b.ang.length() < 1e-5);
    }
    #[test]
    fn rotated_cross_axes_reject_corner_near_miss() {
        let mut a = shape(0., 0.);
        a.half = Vec3::new(2., 0.5, 0.2);
        a.axes = Mat3::from_rotation_y(0.7);
        let mut b = a;
        b.centre = Vec3::new(0., 0., 2.);
        assert!(sweep(a, b, 0.).is_none());
    }

    #[test]
    fn unequal_mass_transfer_conserves_momentum() {
        let mut a = Body::new(1000., Vec3::ONE, Vec3::new(-2., 0., 0.));
        let mut b = Body::new(3000., Vec3::ONE, Vec3::ZERO);
        a.lin = Vec3::X * 40.;
        let c = sweep(shape(-2., 40.), shape(0., 0.), 0.).unwrap();
        assert!((resolve(&mut a, &mut b, c) - 30000.).abs() < 0.01);
        assert!((a.lin.x - 10.).abs() < 1e-5 && (b.lin.x - 10.).abs() < 1e-5);
        assert!((a.lin * a.mass + b.lin * b.mass - Vec3::X * 40000.).length() < 0.01);
    }
    #[test]
    fn glancing_contact_preserves_tangential_velocity_and_loses_energy() {
        let mut a = Body::new(1000., Vec3::ONE, Vec3::new(-2., 0., 0.));
        let mut b = Body::new(1000., Vec3::ONE, Vec3::ZERO);
        a.lin = Vec3::new(30., 0., 70.);
        let before = a.lin.length_squared();
        let c = Contact {
            normal: Vec3::NEG_X,
            point: Vec3::new(-1., 0., 0.),
            depth: 0.,
            time: 0.,
        };
        resolve(&mut a, &mut b, c);
        assert_eq!(a.lin.z, 70.);
        assert_eq!(b.lin.z, 0.);
        assert!(a.lin.length_squared() + b.lin.length_squared() <= before);
    }
    #[test]
    fn fast_head_on_and_offset_hits_remain_finite() {
        let mut a = Body::new(800., Vec3::ONE, Vec3::new(-2., 0., 0.));
        let mut b = Body::new(4000., Vec3::ONE, Vec3::ZERO);
        a.lin = Vec3::X * 300.;
        b.lin = Vec3::NEG_X * 300.;
        let c = Contact {
            normal: Vec3::NEG_X,
            point: Vec3::new(-1., 0., 0.8),
            depth: 0.,
            time: 0.,
        };
        let momentum = a.lin * a.mass + b.lin * b.mass;
        assert!(resolve(&mut a, &mut b, c) > 0.);
        assert!(a.lin.is_finite() && b.lin.is_finite() && a.ang.is_finite() && b.ang.is_finite());
        assert!((a.lin * a.mass + b.lin * b.mass - momentum).length() < 0.1);
    }
    #[test]
    fn invalid_geometry_and_mass_do_not_poison_simulation() {
        let mut invalid = shape(0., 0.);
        invalid.centre.x = f32::NAN;
        assert!(sweep(invalid, shape(0., 0.), 0.).is_none());
        assert!(sweep(shape(0., 0.), shape(0., 0.), -1.).is_none());
        let mut a = Body::new(1000., Vec3::ONE, Vec3::ZERO);
        let mut b = a.clone();
        a.mass = 0.;
        let c = Contact {
            normal: Vec3::X,
            point: Vec3::ZERO,
            depth: 1.,
            time: 0.,
        };
        assert_eq!(resolve(&mut a, &mut b, c), 0.);
        assert_eq!(b.pos, Vec3::ZERO);
    }
    #[test]
    fn deep_overlap_correction_does_not_add_velocity() {
        let mut a = Body::new(1000., Vec3::ONE, Vec3::ZERO);
        let mut b = a.clone();
        let c = Contact {
            normal: Vec3::X,
            point: Vec3::ZERO,
            depth: 100.,
            time: 0.,
        };
        assert_eq!(resolve(&mut a, &mut b, c), 0.);
        assert_eq!(a.lin, Vec3::ZERO);
        assert_eq!(b.lin, Vec3::ZERO);
        assert!((a.pos - b.pos).length() <= 2.001);
    }
}
