//! Suspension: traction-line road contact, four mass-spring-dampers, wheel seating, the
//! post-simulation repair and the hard-landing stabiliser. Re-implemented from the documented
//! behaviour of the original's vehicle physics (clean-room; own code). Confidence is STRONG for
//! the structure and the constants named below (taken from notes that quote the original's image
//! data); the wheel-seating and mass-distribution order follow those notes step by step.
//!
//! Wheel order: 0 front-left, 1 front-right, 2 rear-left, 3 rear-right.
//! Frame: body axes are x (right), y (up), z (forward); wheel positions are relative to the
//! centre of mass.
//!
//! Known quirk reproduced on purpose: the original snapshots the body velocity immediately before
//! computing weight transfer, so the transfer acceleration is always zero and the load on each
//! wheel is exactly `mass * scaler`.

use crate::body::{Body, Space};
use glam::Vec3;

pub const GRAVITY: f32 = 9.810_000_4;
/// Suspension travel-down is never less than this.
pub const MIN_TRAVEL_DOWN: f32 = 0.025;
/// Unsprung mass of one wheel (kg).
pub const UNSPRUNG_MASS: f32 = 30.0;
/// Start of the traction line above the wheel centre (along body up), and the extra reach beyond
/// the suspension travel + tyre radius + `traction_line_length`.
pub const TRACTION_LINE_LIFT: f32 = 0.4;
pub const TRACTION_LINE_EXTRA: f32 = 1.0;
/// Wheels with the lowest layer of the suspension within this of the down stop and no traction
/// contribute their own weight to the body.
pub const BOTTOM_TOLERANCE: f32 = 0.05;
/// Restitution of the post-simulation recovery impulse (negative: it opposes the closing speed).
pub const RECOVERY_RESTITUTION: f32 = -0.7;

pub const FL: usize = 0;
pub const FR: usize = 1;
pub const RL: usize = 2;
pub const RR: usize = 3;

#[derive(Debug, Clone)]
pub struct SuspensionAttribs {
    /// `SpringLength`: static compression under the wheel's share of the weight.
    pub rest_displacement: f32,
    pub damping: f32,
    /// `UpwardMovement` / `DownwardMovement`: wheel travel above / below the rest position.
    pub upward_movement: f32,
    pub downward_movement: f32,
    pub front_height: f32,
    pub rear_height: f32,
    pub in_air_damping: f32,
    pub max_pitch_damping_on_landing: f32,
    pub max_roll_damping_on_landing: f32,
    pub max_vert_velocity_damping_on_landing: f32,
    pub time_to_damp_after_landing: f32,
    /// Base record `TractionLineLength`.
    pub traction_line_length: f32,
    /// Base record `DrivingMass`.
    pub body_mass: f32,
    /// Body-roll record: weight-transfer decay (x, z) and gains (x, z).
    pub weight_transfer_decay: [f32; 2],
    pub factor_of_weight: [f32; 2],
}

impl SuspensionAttribs {
    /// Values of a typical coupe (CARBB1GT-like), for tests.
    pub fn placeholder() -> Self {
        SuspensionAttribs {
            rest_displacement: 0.1,
            damping: 3.5,
            upward_movement: 0.0725,
            downward_movement: 0.125,
            front_height: 0.04,
            rear_height: 0.04,
            in_air_damping: 30.0,
            max_pitch_damping_on_landing: 0.6,
            max_roll_damping_on_landing: 1.0,
            max_vert_velocity_damping_on_landing: 0.1,
            time_to_damp_after_landing: 0.1,
            traction_line_length: 0.2,
            body_mass: 1360.0,
            weight_transfer_decay: [0.6, 0.8],
            factor_of_weight: [0.15, 0.1],
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct Spring {
    pub stiffness: f32,
    pub damping: f32,
    pub mass: f32,
    pub position: f32,
    pub velocity: f32,
    pub acceleration: f32,
    pub damping_force: f32,
    pub spring_force: f32,
    pub external_force: f32,
}

impl Spring {
    pub fn prepare(stiffness: f32, damping: f32, mass: f32) -> Self {
        Spring { stiffness, damping, mass, ..Default::default() }
    }
}

#[derive(Debug, Clone, Default)]
pub struct RoadContact {
    pub position: Vec3,
    pub normal: Vec3,
    pub line_distance: f32,
    pub on_ground: bool,
    pub close_to_ground: bool,
    pub line_test_valid: bool,
    pub was_on_ground: bool,
}

#[derive(Debug, Clone)]
pub struct Wheel {
    /// Rest position, relative to the centre of mass, including the front/rear height offset.
    pub streamed: Vec3,
    /// Current position (only `y` moves).
    pub pos: Vec3,
    pub radius: f32,
    /// Travel stops in body y: `streamed.y - travel_down`, `streamed.y + travel_up`.
    pub down_limit: f32,
    pub up_limit: f32,
    pub unsprung_mass: f32,
    pub detached: bool,
    pub contact: RoadContact,
    pub has_traction: bool,
    /// Sprung mass carried by this wheel this step (kg).
    pub mass_on_wheel: f32,
    pub spring: Spring,
}

impl Wheel {
    pub fn new(streamed: Vec3, radius: f32, travel_up: f32, travel_down: f32) -> Self {
        let down = travel_down.max(MIN_TRAVEL_DOWN);
        Wheel {
            streamed,
            pos: streamed,
            radius,
            down_limit: streamed.y - down,
            up_limit: streamed.y + travel_up,
            unsprung_mass: UNSPRUNG_MASS,
            detached: false,
            contact: RoadContact::default(),
            has_traction: false,
            mass_on_wheel: 0.0,
            spring: Spring::default(),
        }
    }

    pub fn set_road_contact(&mut self, on_ground: bool, close: bool, position: Vec3, normal: Vec3, line_distance: f32) {
        self.contact.line_distance = line_distance;
        self.contact.on_ground = on_ground;
        self.contact.close_to_ground = close;
        self.contact.line_test_valid = true;
        self.contact.position = position;
        self.contact.normal = normal;
        self.has_traction = on_ground && normal.y > 0.5;
    }
}

/// Timers and flags the landing logic needs, shared with the rest of the car.
#[derive(Debug, Clone)]
pub struct LandingState {
    pub time_since_hard_landing: f32,
    pub has_air: bool,
    pub time_without_traction: f32,
    pub time_with_traction: f32,
    pub num_world_collisions: u32,
    pub crashing: bool,
    /// Result of the straight-down line test from the body position (10 m), when it hit.
    pub above_ground: Option<AboveGround>,
    pub half_extent_y: f32,
}

#[derive(Debug, Clone, Copy)]
pub struct AboveGround {
    pub position: Vec3,
    pub normal: Vec3,
    /// Body height above the hit.
    pub vertical_distance: f32,
}

impl Default for LandingState {
    fn default() -> Self {
        LandingState {
            time_since_hard_landing: 1000.0,
            has_air: false,
            time_without_traction: 0.0,
            time_with_traction: 0.0,
            num_world_collisions: 0,
            crashing: false,
            above_ground: None,
            half_extent_y: 0.6,
        }
    }
}

#[derive(Debug, Clone)]
pub struct Suspension {
    pub attribs: SuspensionAttribs,
    pub wheels: [Wheel; 4],
    pub mass_scalers: [f32; 4],
    weight_transfer: [f32; 4],
    prev_velocity: Vec3,
    /// Wheels that were compressed past the upward travel in the last post-simulation pass.
    pub compressed: [bool; 4],
}

impl Suspension {
    /// `streamed` are the car-space wheel positions (model space); `com_offset` is subtracted and
    /// the front/rear ride-height offsets added.
    pub fn new(attribs: SuspensionAttribs, streamed: [Vec3; 4], radii: [f32; 4], com_offset: Vec3) -> Self {
        let mk = |i: usize| {
            let front = i < 2;
            let mut p = streamed[i] - com_offset;
            p.y += if front { attribs.front_height } else { attribs.rear_height };
            Wheel::new(p, radii[i], attribs.upward_movement, attribs.downward_movement)
        };
        let wheels = [mk(0), mk(1), mk(2), mk(3)];
        let mut s = Suspension {
            attribs,
            wheels,
            mass_scalers: [0.25; 4],
            weight_transfer: [0.0; 4],
            prev_velocity: Vec3::ZERO,
            compressed: [false; 4],
        };
        s.setup();
        s
    }

    /// Per-wheel share of the body mass (product of how far each wheel is from the far side on
    /// each axis), then the four springs: k = m g / rest displacement.
    pub fn setup(&mut self) {
        const OTHER_AXLE: [usize; 4] = [2, 3, 0, 1];
        const OTHER_SIDE: [usize; 4] = [1, 0, 3, 2];
        for i in 0..4 {
            let (x, z) = (self.wheels[i].streamed.x, self.wheels[i].streamed.z);
            let dz = self.wheels[OTHER_AXLE[i]].streamed.z - z;
            let dx = self.wheels[OTHER_SIDE[i]].streamed.x - x;
            self.mass_scalers[i] = (1.0 - (x / dx).abs()) * (1.0 - (z / dz).abs());
        }
        let m = self.attribs.body_mass;
        for i in 0..4 {
            let sm = self.mass_scalers[i] * m;
            self.wheels[i].spring = Spring::prepare(sm * GRAVITY / self.attribs.rest_displacement, self.attribs.damping, sm);
            self.wheels[i].mass_on_wheel = sm;
        }
    }

    /// World position of a wheel.
    pub fn wheel_world(&self, body: &Body, i: usize) -> Vec3 {
        body.pos + body.rot * self.wheels[i].pos
    }

    /// The downward probe of a wheel, in world space.
    pub fn traction_line(&self, body: &Body, i: usize) -> (Vec3, Vec3) {
        let w = &self.wheels[i];
        let world = self.wheel_world(body, i);
        let up = body.y_axis();
        let reach = (w.pos.y - w.down_limit + w.radius) + self.attribs.traction_line_length + TRACTION_LINE_EXTRA;
        (world + up * TRACTION_LINE_LIFT, world - up * reach)
    }

    /// Feed a traction line hit (or a miss) to wheel `i`.
    pub fn add_traction_point(&mut self, body: &Body, i: usize, hit: Option<(Vec3, Vec3)>) {
        if self.wheels[i].detached {
            return;
        }
        let Some((position, normal)) = hit else { return };
        let world = self.wheel_world(body, i);
        let line = (world - position).length();
        let w = &self.wheels[i];
        let reach = w.pos.y - w.down_limit + w.radius;
        let on = reach > line;
        let close = reach + self.attribs.traction_line_length > line;
        self.wheels[i].set_road_contact(on, close, position, normal, line);
    }

    /// Clear this step's contact flags (keeping last step's ground state).
    pub fn reset_contacts(&mut self) {
        for w in &mut self.wheels {
            w.contact.was_on_ground = w.contact.on_ground;
            w.contact.on_ground = false;
            w.contact.close_to_ground = false;
            w.contact.line_test_valid = false;
            w.has_traction = false;
        }
    }

    pub fn all_wheels_on_ground(&self) -> bool {
        self.wheels.iter().all(|w| w.contact.on_ground)
    }

    pub fn any_wheel_on_ground(&self) -> bool {
        self.wheels.iter().any(|w| w.contact.on_ground)
    }

    /// Raise each grounded wheel by how far it penetrates the road (body up axis), stopping at
    /// the down-travel bump stop.
    fn apply_wheel_weight(&mut self, body: &Body) {
        let up = body.y_axis();
        for i in 0..4 {
            if !self.wheels[i].contact.on_ground {
                continue;
            }
            let world = body.pos + body.rot * self.wheels[i].pos;
            let gap = up.dot(world - self.wheels[i].contact.position);
            let w = &mut self.wheels[i];
            let new_y = w.pos.y + (w.radius - gap);
            w.pos.y = new_y.max(w.down_limit);
        }
    }

    fn update_springs(&mut self, body: &Body, dt: f32) {
        let a = self.attribs.clone();
        let m = a.body_mass;
        // pass 1: where does the airborne wheels' share of the mass go?
        let mut grounded_scaler_sum = 0.0;
        let mut airborne_mass = 0.0;
        for i in 0..4 {
            if self.wheels[i].detached || self.wheels[i].contact.on_ground {
                grounded_scaler_sum += self.mass_scalers[i];
            } else {
                airborne_mass += m * self.mass_scalers[i];
            }
        }
        let recip = 1.0 / grounded_scaler_sum;
        // pass 2: seed and integrate each spring. The scaler lane only advances for serviced
        // (non-detached) wheels, as in the original.
        let mut lane = 0usize;
        for i in 0..4 {
            if self.wheels[i].detached {
                continue;
            }
            let scaler = self.mass_scalers[lane % 4];
            let sprung = m * scaler;
            let on_ground = self.wheels[i].contact.on_ground;
            self.wheels[i].spring.stiffness = (sprung * GRAVITY) / a.rest_displacement;
            if on_ground {
                self.wheels[i].spring.mass = recip * (airborne_mass * scaler) + sprung;
                self.wheels[i].spring.damping = a.damping;
                // velocity of the suspension point along the road normal
                let arm = body.rot * self.wheels[i].pos;
                let v = body.lin + body.ang.cross(arm);
                self.wheels[i].spring.velocity = v.dot(self.wheels[i].contact.normal);
                self.wheels[i].spring.position = -((self.wheels[i].pos.y - self.wheels[i].streamed.y) + a.rest_displacement);
            } else {
                self.wheels[i].spring.mass = self.wheels[i].unsprung_mass;
                self.wheels[i].spring.damping = a.in_air_damping;
            }
            let s = &mut self.wheels[i].spring;
            s.damping_force = -s.velocity * s.damping * s.mass;
            s.spring_force = -s.stiffness * s.position;
            s.acceleration = (s.damping_force + s.spring_force + s.external_force) / s.mass;
            s.velocity += s.acceleration * dt;
            s.position += s.velocity * dt;
            s.external_force = 0.0;
            lane += 1;
        }
        // pass 3: airborne wheels extend under their own spring and are clamped to the stops
        for i in 0..4 {
            if self.wheels[i].detached || self.wheels[i].contact.on_ground {
                continue;
            }
            let w = &mut self.wheels[i];
            let y = ((w.streamed.y - a.rest_displacement) + w.spring.position).clamp(w.down_limit, w.up_limit.max(w.down_limit));
            w.pos.y = y;
            w.spring.position = (y + a.rest_displacement) - w.streamed.y;
        }
    }

    /// Weight transfer and the per-wheel sprung mass. The body acceleration it differences is
    /// zero by construction (see the module notes), so this reduces to `mass * scaler` while the
    /// transfer state decays.
    fn calculate_weight_transfer(&mut self, body: &Body, dt: f32) {
        let a = &self.attribs;
        let m = a.body_mass;
        let mut wt = [self.weight_transfer[0] * a.weight_transfer_decay[0], 0.0, self.weight_transfer[2] * a.weight_transfer_decay[1]];
        // world acceleration from the velocity snapshot taken just before this call: zero.
        let acc = (body.lin - self.prev_velocity) / dt;
        let acc_x = body.x_axis().dot(acc);
        let acc_z = body.z_axis().dot(acc);
        let s = &self.wheels;
        let h_front = (s[FL].radius - s[FL].streamed.y).abs();
        let h_rear = (s[RL].radius - s[RL].streamed.y).abs();
        let wheelbase = (s[RL].streamed.z - s[FL].streamed.z).abs();
        let track = (s[RL].streamed.x - s[RR].streamed.x).abs();
        let com_h = (h_rear - h_front) * (s[FL].streamed.z / wheelbase) + h_front;
        wt[0] += (com_h / track) * m * (acc_x * a.factor_of_weight[0]);
        wt[2] += (com_h / wheelbase) * m * (acc_z * a.factor_of_weight[1]);
        let lim_x = a.factor_of_weight[0] * m;
        let lim_z = a.factor_of_weight[1] * m;
        wt[0] = wt[0].clamp(-lim_x, lim_x);
        wt[2] = wt[2].clamp(-lim_z, lim_z);
        self.weight_transfer = [wt[0], 0.0, wt[2], 0.0];
        let corner = [wt[0] - wt[2], -wt[0] - wt[2], wt[0] + wt[2], -wt[0] + wt[2]];
        for i in 0..4 {
            if !self.wheels[i].contact.on_ground {
                continue;
            }
            self.wheels[i].mass_on_wheel = m * self.mass_scalers[i] + 0.101_936_79 * corner[i];
            self.wheels[i].spring.external_force -= corner[i];
        }
        self.prev_velocity = body.lin;
    }

    fn apply_suspension_forces(&mut self, body: &mut Body, dt: f32) {
        let up = body.y_axis().normalize_or_zero();
        for i in 0..4 {
            let w = &self.wheels[i];
            if !w.has_traction || w.detached {
                continue;
            }
            let mag = w.spring.mass * w.spring.acceleration;
            if mag <= 0.0 {
                continue;
            }
            body.add_local_force(up * mag, Space::World, w.pos, Space::Body);
        }
        body.calculate_new_velocity(dt);
    }

    /// The suspension phase of the driving update.
    pub fn update(&mut self, body: &mut Body, land: &mut LandingState, dt: f32) {
        land.time_since_hard_landing += dt;
        self.apply_wheel_weight(body);
        self.update_springs(body, dt);
        // snapshot for the weight-transfer difference (makes it zero, as in the original)
        self.prev_velocity = body.lin;
        self.calculate_weight_transfer(body, dt);
        self.apply_suspension_forces(body, dt);
    }

    /// Body-space position of the suspension point used for recovery impulses.
    fn streamed_point(&self, i: usize) -> Vec3 {
        self.wheels[i].streamed
    }

    /// After the body has been integrated: repair wheels still above the road plane, push the body
    /// out of bump-stop penetration, latch hard landings, stabilise the landing, add the recovery
    /// impulse for compressed springs and the weight of loose wheels resting on their down stop.
    pub fn post_simulation(&mut self, body: &mut Body, land: &mut LandingState, dt: f32) {
        let a = self.attribs.clone();
        // -- repair wheels above the road plane along the body up axis
        for i in 0..4 {
            let w = &self.wheels[i];
            if !w.contact.on_ground || w.detached {
                continue;
            }
            let n = w.contact.normal;
            let plane_d = n.dot(w.contact.position);
            let start = body.pos + body.rot * w.pos;
            let dir = -n;
            let t = (plane_d - n.dot(start)) / n.dot(dir);
            let contact_pt = start + dir * t;
            let road_pt = start - n * w.radius;
            let within_reach = (w.pos.y - w.down_limit + w.radius) >= t;
            let faces_up = body.y_axis().dot(n) > 0.5;
            if within_reach && faces_up {
                let dist = body.y_axis().dot(contact_pt - road_pt);
                if dist > 0.0 {
                    let w = &mut self.wheels[i];
                    w.pos.y = (w.pos.y + dist).max(w.down_limit);
                }
            }
        }
        // -- springs compressed beyond the upward travel
        self.compressed = [false; 4];
        let mut max_pen = 0.0f32;
        let mut pen_normal = Vec3::ZERO;
        for i in 0..4 {
            let w = &self.wheels[i];
            if !w.contact.on_ground || w.detached {
                continue;
            }
            let disp = w.pos.y - w.streamed.y;
            if disp >= a.upward_movement {
                self.compressed[i] = true;
                let pen = disp - a.upward_movement;
                if pen > max_pen {
                    max_pen = pen;
                    pen_normal = w.contact.normal;
                }
            }
        }
        if max_pen > 0.0 {
            let translation = body.y_axis() * max_pen;
            let along = translation.dot(pen_normal);
            body.pos += pen_normal * along;
            for i in 0..4 {
                let w = &mut self.wheels[i];
                if !w.contact.on_ground || w.detached {
                    continue;
                }
                w.pos.y = (w.pos.y - along).max(w.down_limit);
            }
        }
        // -- hard-landing latch
        if land.has_air && land.time_without_traction > 0.5 && !land.crashing {
            let mut hard = self.any_wheel_on_ground();
            if !hard && land.num_world_collisions > 0 {
                if let Some(g) = land.above_ground {
                    hard = g.vertical_distance < ground_distance_check(body, land.half_extent_y);
                }
            }
            if hard {
                land.time_since_hard_landing = 0.0;
            }
        }
        self.stabilise_after_hard_landing(body, land, dt);
        body.calculate_new_velocity(dt);
        // -- recovery impulse for compressed springs when no world collision was handled
        if land.num_world_collisions == 0 {
            for i in 0..4 {
                if !self.wheels[i].has_traction || self.wheels[i].detached || !self.compressed[i] {
                    continue;
                }
                let local = self.streamed_point(i);
                let world = body.pos + body.rot * local;
                let pv = body.point_velocity(world, Space::World);
                let n = self.wheels[i].contact.normal;
                if pv.dot(n) < 0.0 {
                    // collision impulse against an immovable surface with the recovery restitution
                    let r = world - body.pos;
                    let rn = r.cross(n);
                    let k = 1.0 / body.mass + n.dot((body.world_inverse_inertia() * rn).cross(r));
                    let j = -(1.0 + RECOVERY_RESTITUTION) * pv.dot(n) / k;
                    body.add_local_impulse(n * j, Space::World, local, Space::Body);
                    body.calculate_new_velocity(dt);
                }
            }
        }
        // -- a loose wheel resting on its down stop contributes its own weight
        for i in 0..4 {
            let w = &self.wheels[i];
            if w.has_traction || (w.pos.y - w.down_limit) > BOTTOM_TOLERANCE || w.detached {
                continue;
            }
            body.add_local_force(Vec3::new(0.0, -w.unsprung_mass * GRAVITY, 0.0), Space::World, w.pos, Space::Body);
        }
        body.calculate_new_velocity(dt);
    }

    fn stabilise_after_hard_landing(&mut self, body: &mut Body, land: &LandingState, dt: f32) {
        body.calculate_new_velocity(dt);
        let a = &self.attribs;
        if !(land.time_since_hard_landing < a.time_to_damp_after_landing) {
            return;
        }
        let time_factor = 1.0 - land.time_since_hard_landing / a.time_to_damp_after_landing;
        let w = &self.wheels;
        let wheels_on_ground = (w[FL].contact.on_ground || w[FR].contact.on_ground) && (w[RL].contact.on_ground || w[RR].contact.on_ground);
        let mut front_on_ground = false;
        if let Some(g) = land.above_ground {
            front_on_ground = body.z_axis().dot(g.normal) < 0.0;
        }
        let pitch = if !front_on_ground || wheels_on_ground { time_factor.min(a.max_pitch_damping_on_landing) } else { 0.0 };
        let roll = time_factor.min(a.max_roll_damping_on_landing);
        body.damp_pitch_yaw_roll(pitch, 0.0, roll, dt);
        if let Some(g) = land.above_ground {
            let lin_damp = time_factor.min(a.max_vert_velocity_damping_on_landing);
            let f = lin_damp.powf(dt * 60.0);
            let vn = body.lin.dot(g.normal);
            body.lin -= g.normal * (vn * f);
        }
    }
}

/// How close to the ground (vertical distance) counts as "on the ground" for the hard-landing
/// latch: 0.5 m, plus twice the half height when the car is upside down.
pub fn ground_distance_check(body: &Body, half_extent_y: f32) -> f32 {
    if body.y_axis().y < 0.0 {
        half_extent_y * 2.0 + 0.5
    } else {
        0.5
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn coupe() -> Suspension {
        let streamed = [
            Vec3::new(-0.788, -0.434, 1.299),
            Vec3::new(0.788, -0.434, 1.299),
            Vec3::new(-0.78, -0.434, -1.38),
            Vec3::new(0.78, -0.434, -1.38),
        ];
        Suspension::new(SuspensionAttribs::placeholder(), streamed, [0.325; 4], Vec3::ZERO)
    }

    #[test]
    fn mass_scalers_sum_to_one_and_favour_the_heavier_end() {
        let s = coupe();
        let sum: f32 = s.mass_scalers.iter().sum();
        assert!((sum - 1.0).abs() < 1e-5, "sum {sum}");
        // CoM is at z = 0; the wheelbase midpoint is at z = -0.04, so the front carries slightly less
        assert!(s.mass_scalers[RL] > s.mass_scalers[FL] - 0.05);
        // symmetric left/right
        assert!((s.mass_scalers[FL] - s.mass_scalers[FR]).abs() < 1e-3);
    }

    #[test]
    fn springs_are_stiff_enough_to_settle_at_the_rest_displacement() {
        let s = coupe();
        for w in &s.wheels {
            // k * rest = m * g
            assert!((w.spring.stiffness * s.attribs.rest_displacement - w.spring.mass * GRAVITY).abs() < 1e-2);
        }
    }

    #[test]
    fn traction_line_starts_above_and_reaches_below_the_wheel() {
        let s = coupe();
        let body = Body::new(1360.0, Vec3::new(0.9, 0.6, 2.3), Vec3::new(0.0, 1.0, 0.0));
        let (a, b) = s.traction_line(&body, FL);
        let w = s.wheel_world(&body, FL);
        assert!((a.y - (w.y + TRACTION_LINE_LIFT)).abs() < 1e-5);
        // reach = (pos.y - down + radius) + line length + 1
        let expect = (s.wheels[FL].pos.y - s.wheels[FL].down_limit + 0.325) + 0.2 + 1.0;
        assert!(((w.y - b.y) - expect).abs() < 1e-4);
    }

    #[test]
    fn contact_only_counts_when_the_road_is_within_the_wheels_reach() {
        let mut s = coupe();
        let body = Body::new(1360.0, Vec3::new(0.9, 0.6, 2.3), Vec3::new(0.0, 1.0, 0.0));
        let w = s.wheel_world(&body, FL);
        // road directly under the wheel, 0.2 m below its centre -> inside the tyre radius reach
        s.add_traction_point(&body, FL, Some((w - Vec3::Y * 0.2, Vec3::Y)));
        assert!(s.wheels[FL].contact.on_ground && s.wheels[FL].has_traction);
        // road 1.0 m below -> beyond the reach (radius + travel down): close? no, not on ground
        s.reset_contacts();
        s.add_traction_point(&body, FL, Some((w - Vec3::Y * 1.0, Vec3::Y)));
        assert!(!s.wheels[FL].contact.on_ground);
        // a steep wall gives no traction
        s.reset_contacts();
        s.add_traction_point(&body, FL, Some((w - Vec3::Y * 0.2, Vec3::new(1.0, 0.3, 0.0).normalize())));
        assert!(s.wheels[FL].contact.on_ground && !s.wheels[FL].has_traction);
    }
}
