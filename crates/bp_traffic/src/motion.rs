//! Traffic kinematics: BrnTrafficVehicle.cpp and UpdateVehiclesJob_MoveToTarget.cpp.
//! Source function addresses are recorded below. No physical bodies or AI are created here.
use crate::{Error, LaneId, Reader, Result, Rung, TrafficData};
use glam::{Mat4, Vec3, Vec4};

/// Param::PushHistory @82706AC8 / GetHistoryEntry @8274FA08, six-entry ring.
#[derive(Debug, Clone)]
pub struct History {
    entries: [(usize, u16); 6],
    next: usize,
}
impl History {
    pub fn new(segment: usize, hull: u16) -> Self {
        Self {
            entries: [(segment, hull); 6],
            next: 0,
        }
    }
    pub fn push(&mut self, segment: usize, hull: u16) {
        if self.entries[(self.next + 5) % 6] != (segment, hull) {
            self.entries[self.next] = (segment, hull);
            self.next = (self.next + 1) % 6;
        }
    }
    pub fn get(&self, age: usize) -> (usize, u16) {
        assert!(age < 6);
        self.entries[(self.next + 11 - age) % 6]
    }
}
/// UpdateParams_IncrementParam @82738C80, longitudinal integration before the rung walk.
pub fn integrated_distance(last_speed: f32, acceleration: f32, dt: f32) -> f32 {
    let mut distance = ((dt * dt) * acceleration) * 0.5 + dt * last_speed;
    let stop_distance = -((last_speed * last_speed) / (acceleration * 2.));
    if acceleration < 0. && stop_distance >= 0. && distance - stop_distance >= 0. {
        distance = stop_distance;
    }
    distance.max(0.)
}

#[derive(Debug, Clone, Copy)]
pub struct Geometry {
    pub front_offset: f32,
    pub back_offset: f32,
    pub wheel_radius: f32,
    pub half_length: f32,
    pub front_distance: f32,
    pub half_extent: Vec3,
    pub collision_offset: Vec3,
}
impl Geometry {
    /// VehicleTypeRuntime::Prepare @82761B10, non-articulated geometry lanes only.
    pub fn from_spec(bytes: &[u8]) -> Result<Self> {
        let r = Reader(bytes);
        let radius = r.f32(96 + 4)? * 0.5;
        for i in 0..4 {
            if (r.f32(96 + 48 * i + 4)? * 0.5 - radius).abs() > 1.52588e-5 {
                return Err(Error::Invalid("traffic wheels have different radii".into()));
            }
        }
        let half_length = r.f32(64 + 8)?;
        let g = Self {
            front_offset: r.f32(80 + 48 + 8)?,
            back_offset: r.f32(80 + 48 * 3 + 8)?,
            wheel_radius: radius,
            half_length,
            front_distance: r.f32(1680 + 8)? + half_length,
            half_extent: r.vec3(64)?,
            collision_offset: r.vec3(1680)?,
        };
        if !(radius > 0.1 && radius < 2. && g.front_offset > g.back_offset && g.front_distance > 0.)
        {
            return Err(Error::Invalid("invalid traffic vehicle geometry".into()));
        }
        Ok(g)
    }
    pub fn load(inst: &assets::Install, asset: u64) -> Result<Self> {
        let name = bp_vehicle::decode_id(asset);
        let file = inst
            .file_index(&format!("VEHICLES/VEH_{name}_AT.BIN"))
            .ok_or_else(|| Error::Invalid(format!("{name} attributes missing")))?;
        let id = *inst
            .ids_of_type(file, 0x1001c)?
            .first()
            .ok_or_else(|| Error::Invalid(format!("{name} deformation spec missing")))?;
        Self::from_spec(&inst.load(id, Some(file))?.main)
    }
}

#[derive(Debug, Clone, Copy)]
pub struct Axle {
    pub position: Vec3,
    pub up: Vec3,
}
impl Axle {
    /// Axle::ForceIntersectWithLane @8275ED98. Infinite plane, along axle Up.
    pub fn force_lane(&mut self, a: Rung, b: Rung) -> Result<()> {
        let normal = (b.right - a.left)
            .cross(a.right - a.left)
            .normalize_or_zero();
        let denominator = normal.dot(self.up);
        if denominator.abs() <= 1e-6 {
            return Err(Error::Invalid("axle perpendicular to lane normal".into()));
        }
        self.position += self.up * ((normal.dot(a.left) - normal.dot(self.position)) / denominator);
        self.up = normal;
        Ok(())
    }
    /// Axle::TryIntersectWithLane: ordered, front-face-only triangles; +/-10 m line.
    pub fn try_lane(&mut self, a: Rung, b: Rung) -> bool {
        let top = self.position + self.up * 10.;
        let delta = self.up * -20.;
        for (v0, v1, v2) in [(a.left, b.right, a.right), (a.left, b.left, b.right)] {
            let e1 = v1 - v0;
            let e2 = v2 - v0;
            let p = delta.cross(e2);
            let det = e1.dot(p);
            if det <= 1e-8 {
                continue;
            }
            let low = -det * 1e-5;
            let high = det - low;
            let t = top - v0;
            let u = t.dot(p);
            if u < low || u > high {
                continue;
            }
            let q = t.cross(e1);
            let v = delta.dot(q);
            if v < low || u + v > high {
                continue;
            }
            let along = e2.dot(q);
            if along < low || along > high {
                continue;
            }
            let position = top + delta * (along / det);
            if position.distance_squared(self.position) > 2.5e-5 {
                self.position = position;
            }
            self.up = e1.cross(e2).normalize_or_zero();
            return true;
        }
        false
    }
}

#[derive(Debug, Clone)]
pub struct Vehicle {
    pub front: Axle,
    pub back: Axle,
    pub matrix: Mat4,
    pub speed: f32,
    pub velocity: Vec3,
    /// Pitch, roll, steering sine, wheel rotation. Render roll/pitch are separate.
    pub angles: Vec4,
    pub geometry: Geometry,
}
#[derive(Debug, Clone, Copy)]
pub struct MoveInput {
    pub target: Vec3,
    pub direction: Vec3,
    pub param_speed: f32,
    pub dt: f32,
    pub partial: bool,
    pub stop: bool,
}
impl Vehicle {
    /// InitialiseAsStandard @8275F3A0, geometry/axles/state; excludes entity-pool/effect setup.
    pub fn new(
        frame: crate::lane::LaneFrame,
        speed: f32,
        geometry: Geometry,
        a: Rung,
        b: Rung,
    ) -> Result<Self> {
        let front = frame.position - frame.forward * 3.;
        let mut v = Self {
            front: Axle {
                position: front,
                up: Vec3::Y,
            },
            back: Axle {
                position: front - frame.forward * (geometry.front_offset - geometry.back_offset),
                up: Vec3::Y,
            },
            matrix: Mat4::IDENTITY,
            speed,
            velocity: Vec3::ZERO,
            angles: Vec4::ZERO,
            geometry,
        };
        v.front.force_lane(a, b)?;
        v.back.force_lane(a, b)?;
        v.update_matrix(Vec3::Y)?;
        Ok(v)
    }
    /// Vehicle::UpdateMatrix: old-Up *20 plus axle-Up sum; source speed publishes velocity.
    pub fn update_matrix(&mut self, old_up: Vec3) -> Result<()> {
        let at = (self.front.position - self.back.position).normalize_or_zero();
        let up = (old_up * 20. + self.front.up + self.back.up).normalize_or_zero();
        let right = up.cross(at).normalize_or_zero();
        let up = at.cross(right).normalize_or_zero();
        if at == Vec3::ZERO || right == Vec3::ZERO {
            return Err(Error::Invalid("degenerate traffic axle frame".into()));
        }
        self.matrix = Mat4::from_cols(
            right.extend(0.),
            up.extend(0.),
            at.extend(0.),
            (self.front.position - at * self.geometry.front_offset).extend(1.),
        );
        self.velocity = at * self.speed;
        Ok(())
    }
    /// PlaceVehicleOnRoad @82918A20. History newest-first; first five entries only.
    pub fn place_on_road(&mut self, history: &[(Rung, Rung)]) {
        let history = &history[..history.len().min(5)];
        let Some(first) = history.iter().position(|&(a, b)| self.front.try_lane(a, b)) else {
            return;
        };
        for &(a, b) in &history[first..] {
            if self.back.try_lane(a, b) {
                return;
            }
        }
        self.back.up = self.front.up;
    }
    /// MoveToTarget @8291BEE0. Tuning from Initialise @82919AD0.
    pub fn move_to_target(&mut self, input: MoveInput, history: &[(Rung, Rung)]) -> Result<f32> {
        let MoveInput {
            target,
            direction,
            param_speed,
            dt,
            partial,
            stop,
        } = input;
        if !target.is_finite() || !direction.is_finite() || !dt.is_finite() || dt <= 0. {
            return Err(Error::Invalid("invalid traffic motion input".into()));
        }
        let old_up = self.matrix.y_axis.truncate();
        let at = self.matrix.z_axis.truncate();
        let movement = target - self.front.position;
        let modifier = movement.dot(at) - 2.;
        let new_speed = self.speed + ((modifier * modifier * modifier + modifier) * 2.) * dt;
        let stopped = new_speed < 0.15 && param_speed < 0.15;
        let ceiling = if stopped { 0. } else { movement.length() };
        let distance = if stop {
            0.
        } else {
            (new_speed * dt).clamp(0., ceiling)
        };
        let velocity =
            movement + direction * (distance * new_speed * 2.5 * direction.dot(at).abs());
        let mut heading = if velocity == Vec3::ZERO {
            direction
        } else {
            velocity.normalize()
        };
        let cross = heading.cross(at);
        let sign = if cross.y > 0. {
            1.
        } else if cross.y < 0. {
            -1.
        } else {
            0.
        };
        let raw = cross.length() * sign;
        let limit = 0.17453292_f32.sin()
            + (0.61086523_f32.sin() - 0.17453292_f32.sin()) * (self.geometry.half_length * 0.2);
        let steering =
            (self.angles.z + (raw - self.angles.z).clamp(-0.025, 0.025)).clamp(-limit, limit);
        self.angles.z = steering;
        let cosine = (1. - steering * steering).sqrt();
        heading.x = at.x * cosine - at.z * steering;
        heading.z = at.x * steering + at.z * cosine;
        let roll =
            ((steering * 2.).clamp(-1., 1.) * (new_speed / (0.44704 * 10.))).clamp(-1., 1.) * -0.1;
        self.angles.y += (roll - self.angles.y) * (dt * dt * 360.);
        let pitch_limit = 0.1 / self.geometry.front_distance;
        self.angles.x = self.angles.x.clamp(-pitch_limit, pitch_limit);
        if !stopped {
            self.front.position += heading * distance;
            self.back.position = self.matrix.w_axis.truncate() + at * self.geometry.back_offset;
        }
        if !partial {
            self.place_on_road(history);
        }
        self.angles.w += distance / self.geometry.wheel_radius;
        if self.angles.w > std::f32::consts::TAU {
            self.angles.w -= std::f32::consts::TAU;
        }
        // Source MoveToTarget does not store new_speed: UpdateVehicle supplies the parameter speed each tick.
        self.update_matrix(old_up)?;
        if !self.matrix.is_finite() || !self.angles.is_finite() {
            return Err(Error::Invalid("non-finite traffic motion".into()));
        }
        Ok(distance)
    }
}

/// Pressure_PickSplitToTake @8272BC68: recovered C++ scores and strict first-best ties.
/// The C++ occupancy contribution is unreconstructed; no invented pressure penalty here.
pub fn pick_split(section: &crate::Section, active: &[u16]) -> Option<LaneId> {
    let mut best = None;
    let mut score = f32::MAX;
    for (direction, next) in section.forward.iter().enumerate() {
        let Some(next) = *next else { continue };
        let candidate = if active.contains(&next.hull) {
            if (direction == 1 && section.change_left_probability == 0)
                || (direction == 2 && section.change_right_probability == 0)
            {
                100.
            } else {
                0.
            }
        } else {
            1.
        };
        if candidate < score {
            score = candidate;
            best = Some(next);
        }
    }
    best
}
/// Host diagnostic: exercise source motion within one lane, stopping at its end.
/// Constant authored speed; no guessed junction/traffic-light/fuzzy/plan behavior.
#[derive(Debug, Clone)]
pub struct LaneProbe {
    pub lane: LaneId,
    pub parameter: f32,
    pub vehicle: Vehicle,
    pub ended: bool,
    pub travelled: f32,
    pub transitions: u64,
    pub speed_state: crate::avoidance::Speed,
    /// Host race AI: free-flow target speed (m/s) replacing the lane's authored speed.
    pub speed_override: Option<f32>,
    history: History,
}
impl LaneProbe {
    pub fn new(
        data: &TrafficData,
        lane: LaneId,
        parameter: f32,
        geometry: Geometry,
    ) -> Result<Self> {
        let (h, s) = data
            .lane(lane)
            .ok_or_else(|| Error::Invalid("probe lane missing".into()))?;
        let rung = s.rung_offset + parameter as usize;
        Ok(Self {
            lane,
            parameter,
            vehicle: Vehicle::new(
                s.sample(h, parameter)?,
                s.speed,
                geometry,
                h.rungs[rung],
                h.rungs[rung + 1],
            )?,
            ended: false,
            travelled: 0.,
            transitions: 0,
            speed_state: crate::avoidance::Speed::new(s.speed),
            speed_override: None,
            history: History::new(rung, lane.hull),
        })
    }
    pub fn step(&mut self, data: &TrafficData, dt: f32) -> Result<()> {
        self.step_inner(data, dt, None, None)
    }
    pub fn step_live(
        &mut self,
        data: &TrafficData,
        dt: f32,
        decision: crate::avoidance::Decision,
        active: &[u16],
    ) -> Result<()> {
        self.step_inner(data, dt, Some(decision), Some(active))
    }
    fn step_inner(
        &mut self,
        data: &TrafficData,
        dt: f32,
        decision: Option<crate::avoidance::Decision>,
        active: Option<&[u16]>,
    ) -> Result<()> {
        if !dt.is_finite() || dt <= 0. {
            return Err(Error::Invalid("invalid traffic probe timestep".into()));
        }
        let (mut h, mut s) = data
            .lane(self.lane)
            .ok_or_else(|| Error::Invalid("probe lane missing".into()))?;
        if let Some(d) = decision {
            self.speed_state.update(d, self.speed_override.unwrap_or(s.speed), dt);
        }
        let mut remaining = if self.ended {
            0.
        } else {
            if decision.is_some() {
                integrated_distance(self.speed_state.last, self.speed_state.acceleration, dt)
            } else {
                integrated_distance(s.speed, 0., dt)
            }
        };
        // UpdateParams_IncrementParam @82738C80 uses .999 segment ceiling, not the
        // spawn helper's unusual forward walk. Live mode carries the remaining distance through recovered junction links.
        while remaining > 0. {
            let i = self.parameter as usize;
            let length = h.cumulative_lengths[s.rung_offset + i + 1]
                - h.cumulative_lengths[s.rung_offset + i];
            let to_end = (0.999 - self.parameter.fract()) * length;
            if to_end > remaining {
                self.parameter += remaining / length;
                break;
            }
            remaining -= to_end;
            if i + 1 >= s.segments() {
                self.parameter = i as f32 + 0.999;
                if let Some(active) = active {
                    if let Some(next) = pick_split(s, active).filter(|id| active.contains(&id.hull))
                    {
                        self.lane = next;
                        self.parameter = 0.;
                        self.transitions += 1;
                        (h, s) = data
                            .lane(next)
                            .ok_or_else(|| Error::Invalid("junction lane missing".into()))?;
                        self.history.push(s.rung_offset, next.hull);
                        continue;
                    }
                }
                self.ended = true;
                break;
            }
            self.parameter = (i + 1) as f32;
            self.history.push(s.rung_offset + i + 1, self.lane.hull);
        }
        let frame = s.sample(h, self.parameter)?;
        let history: Vec<_> = (0..6)
            .map(|age| {
                let (r, hi) = self.history.get(age);
                let h = &data.hulls[hi as usize];
                (h.rungs[r], h.rungs[r + 1])
            })
            .collect();
        self.vehicle.speed = if self.ended {
            0.
        } else if decision.is_some() {
            self.speed_state.current
        } else {
            s.speed
        };
        let target = crate::behaviour::target_position(
            frame,
            crate::behaviour::TargetInput {
                across_lane: 0.,
                swerve: 0.,
                random_fraction: 0.5,
                speed: self.vehicle.speed,
                left_neighbour: 0xfffe,
                right_neighbour: 0xfffe,
                partial_update: false,
            },
        );
        self.travelled += self.vehicle.move_to_target(
            MoveInput {
                target,
                direction: frame.forward,
                param_speed: self.vehicle.speed,
                dt,
                partial: false,
                stop: self.ended,
            },
            &history,
        )?;

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn quad() -> (Rung, Rung) {
        (
            Rung {
                left: Vec3::new(-2., 0., -20.),
                right: Vec3::new(2., 0., -20.),
            },
            Rung {
                left: Vec3::new(-2., 0., 20.),
                right: Vec3::new(2., 0., 20.),
            },
        )
    }
    fn car(speed: f32) -> Vehicle {
        let (a, b) = quad();
        Vehicle::new(
            crate::lane::LaneFrame {
                position: Vec3::ZERO,
                forward: Vec3::Z,
                right: Vec3::X,
            },
            speed,
            Geometry {
                front_offset: 1.5,
                back_offset: -1.5,
                wheel_radius: 0.3,
                half_length: 2.,
                front_distance: 2.,
                half_extent: Vec3::new(1., 0.6, 2.),
                collision_offset: Vec3::new(0., 0.6, 0.),
            },
            a,
            b,
        )
        .unwrap()
    }
    fn input() -> MoveInput {
        MoveInput {
            target: Vec3::ZERO,
            direction: Vec3::Z,
            param_speed: 10.,
            dt: 1. / 60.,
            partial: false,
            stop: false,
        }
    }
    #[test]
    fn history_deduplicates_and_wraps_newest_first() {
        let mut h = History::new(2, 4);
        h.push(2, 4);
        assert_eq!(h.next, 0);
        for s in 3..11 {
            h.push(s, 4);
        }
        for age in 0..6 {
            assert_eq!(h.get(age), (10 - age, 4));
        }
        h.push(10, 5);
        assert_eq!(h.get(0), (10, 5));
        assert_eq!(h.get(1), (10, 4));
    }
    #[test]
    fn longitudinal_integration_preserves_braking_and_nonnegative_distance() {
        assert_eq!(integrated_distance(10., 0., 2.), 20.);
        assert_eq!(integrated_distance(10., 2., 2.), 24.);
        assert_eq!(integrated_distance(10., -5., 2.), 10.);
        assert_eq!(integrated_distance(10., -5., 5.), 0.);
    }
    #[test]
    fn axle_intersection_rejects_backfaces_and_outside_edges() {
        let (a, b) = quad();
        let mut axle = Axle {
            position: Vec3::new(0., 2., 0.),
            up: Vec3::Y,
        };
        assert!(axle.try_lane(a, b));
        assert_eq!(axle.position, Vec3::ZERO);
        assert_eq!(axle.up, Vec3::Y);
        axle.position.x = 3.;
        assert!(!axle.try_lane(a, b));
        let reversed = |r: Rung| Rung {
            left: r.right,
            right: r.left,
        };
        assert!(!axle.try_lane(reversed(a), reversed(b)));
    }
    #[test]
    fn force_lane_is_an_unclamped_plane_projection() {
        let (a, b) = quad();
        let mut axle = Axle {
            position: Vec3::new(50., 100., 0.),
            up: Vec3::Y,
        };
        axle.force_lane(a, b).unwrap();
        assert_eq!(axle.position, Vec3::new(50., 0., 0.));
    }
    #[test]
    fn standard_initialisation_seats_front_three_metres_behind_target() {
        let c = car(10.);
        assert_eq!(c.front.position, Vec3::new(0., 0., -3.));
        assert_eq!(c.back.position, Vec3::new(0., 0., -6.));
        assert_eq!(c.matrix.w_axis.truncate(), Vec3::new(0., 0., -4.5));
    }
    #[test]
    fn movement_has_no_small_error_early_return_and_does_not_store_shaped_speed() {
        let mut c = car(10.);
        let mut i = input();
        i.target = c.front.position + Vec3::Z * 0.01;
        let distance = c.move_to_target(i, &[quad()]).unwrap();
        assert!(distance > 0.);
        assert!(distance <= 0.01 + 1e-6);
        assert_eq!(c.speed, 10.);
        assert!(c.angles.w > 0.);
    }
    #[test]
    fn stopped_pair_and_debug_stop_hold_axles() {
        let mut c = car(0.);
        let old = c.front.position;
        let mut i = input();
        i.target = old;
        i.param_speed = 0.;
        assert_eq!(c.move_to_target(i, &[quad()]).unwrap(), 0.);
        assert_eq!(c.front.position, old);
        let mut c = car(10.);
        let old = c.front.position;
        let mut i = input();
        i.stop = true;
        assert_eq!(c.move_to_target(i, &[quad()]).unwrap(), 0.);
        assert_eq!(c.front.position, old);
    }
    #[test]
    fn steering_delta_is_limited_and_pitch_only_reclamped() {
        let mut c = car(10.);
        c.angles.x = 1.;
        let mut i = input();
        i.target = Vec3::new(10., 0., 0.);
        c.move_to_target(i, &[quad()]).unwrap();
        assert!((c.angles.z + 0.025).abs() < 1e-6);
        assert_eq!(c.angles.x, 0.05);
    }
    #[test]
    fn wheel_rotation_wraps_once_and_partial_skips_road_seating() {
        let mut c = car(10.);
        c.angles.w = std::f32::consts::TAU * 3.;
        let mut i = input();
        i.partial = true;
        c.move_to_target(i, &[]).unwrap();
        assert!(c.angles.w > std::f32::consts::TAU);
    }
    fn junction_fixture() -> TrafficData {
        use crate::{Hull, Pvs, Section};
        let next = LaneId {
            hull: 1,
            section: 0,
        };
        let section = Section {
            rung_offset: 0,
            rung_count: 2,
            stop_line_offset: 0,
            stop_line_count: 0,
            span: 0,
            forward: [Some(next), None, None],
            backward: [None; 3],
            turn_left_probability: 0,
            turn_right_probability: 0,
            neighbour_offset: 0,
            left_neighbour_count: 0,
            right_neighbour_count: 0,
            change_left_probability: 0,
            change_right_probability: 0,
            speed: 10.,
            length: 10.,
        };
        let hulls = (0..2)
            .map(|hi| Hull {
                sections: vec![Section {
                    forward: if hi == 0 {
                        [Some(next), None, None]
                    } else {
                        [None; 3]
                    },
                    ..section.clone()
                }],
                rungs: (0..2)
                    .map(|i| Rung {
                        left: Vec3::new(-2., 0., (hi + i) as f32 * 10.),
                        right: Vec3::new(2., 0., (hi + i) as f32 * 10.),
                    })
                    .collect(),
                cumulative_lengths: vec![0., 10.],
                flows: vec![],
                neighbours: vec![],
                stop_lines: vec![],
                asset_ids: vec![],
                parked: vec![],
            })
            .collect();
        TrafficData {
            version: 45,
            hulls,
            flows: vec![],
            vehicle_types: vec![],
            assets: vec![],
            traits: vec![],
            paint: vec![],
            pvs: Pvs {
                min: Vec3::ZERO,
                cell_size: Vec3::ONE,
                reciprocal_size: Vec3::ONE,
                cells_x: 2,
                cells_z: 1,
                cells: vec![vec![0], vec![1]],
            },
        }
    }
    #[test]
    fn live_junction_keeps_remaining_distance_and_axle_history() {
        let data = junction_fixture();
        let mut p = LaneProbe::new(
            &data,
            LaneId {
                hull: 0,
                section: 0,
            },
            0.95,
            car(10.).geometry,
        )
        .unwrap();
        let before = p.vehicle.front.position;
        p.step_live(&data, 0.1, crate::avoidance::Decision::normal(10.), &[0, 1])
            .unwrap();
        assert_eq!(
            p.lane,
            LaneId {
                hull: 1,
                section: 0
            }
        );
        assert_eq!(p.transitions, 1);
        assert!((p.parameter - 0.051).abs() < 1e-5);
        assert!(!p.ended);
        assert!(p.vehicle.front.position.distance(before) < 2.);
        assert!(p.vehicle.matrix.is_finite());
        for _ in 0..5 {
            p.step_live(&data, 0.1, crate::avoidance::Decision::normal(10.), &[0, 1])
                .unwrap();
        }
        assert!(p.vehicle.front.position.z > before.z + 3.);
    }
    #[test]
    fn inactive_exit_retires_without_wrapping_or_teleporting() {
        let data = junction_fixture();
        let mut p = LaneProbe::new(
            &data,
            LaneId {
                hull: 0,
                section: 0,
            },
            0.95,
            car(10.).geometry,
        )
        .unwrap();
        p.step_live(&data, 0.1, crate::avoidance::Decision::normal(10.), &[0])
            .unwrap();
        assert!(p.ended);
        assert_eq!(p.transitions, 0);
        assert_eq!(p.lane.hull, 0);
        assert_eq!(p.vehicle.speed, 0.);
    }
}
