//! `BrnAI::SteeringFan` (RacingLine/BrnAISteeringFan*.cpp): the AI's steering decision.
//!
//! Seventeen rays fan out ahead of the car (the middle one along its travel direction, spreading
//! over a speed-dependent angle: 80 degrees at rest down to 0.5 rad at 100 mph). Each
//! *contributor* scores every ray (0..1 rows, e.g. "points along the road", "stays inside the
//! hard no-go map", "does not run into traffic"); the rows are scaled by the bias mode's weights
//! ([`bias`]) and summed, and the cumulative score is eased halfway toward each new sum. The
//! driving target is the best ray of the better half of the fan.
//!
//! Ported contributors: centre-line tracking, route-parallel tracking, hard no-go (3 rows),
//! constant-bearing traffic avoidance (2 rows), route-edge intersection, prefer-current-direction.
//! Not ported yet (all biased to zero in the plain Race mode): the aggression contributors (smash
//! into player / rivals, drive close to player, drift tracking) from `BrnAISteeringFan_Aggression`.
use crate::racing_line::{RacingLine, INVALID_SECTION};
use glam::{Vec2, Vec3};

/// `KI_FAN_STEPS`.
pub const FAN_STEPS: usize = 17;
pub const CONTRIBUTORS: usize = 14;

/// `EFan_Contributors`.
pub const STEER_TO_CENTRE: usize = 0;
pub const AVOID_HNG: usize = 1;
pub const EXIT_HNG: usize = 2;
pub const FAVOUR_HNG_DANGER: usize = 3;
pub const AVOID_TRAFFIC: usize = 4;
pub const AVOID_ONCOMING_TRAFFIC: usize = 5;
pub const AVOID_EDGES: usize = 6;
pub const DRIVE_PARALLEL: usize = 7;
pub const PREFER_CURRENT_DIRECTION: usize = 8;
pub const DRIFT_FINAL_DIRECTION: usize = 9;
pub const DRIFT_FINAL_LOCATION: usize = 10;
pub const SMASH_INTO_PLAYER: usize = 11;
pub const DRIVE_CLOSE_TO_PLAYER: usize = 12;
pub const SMASH_INTO_RIVALS: usize = 13;

/// `EBiasMode`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum BiasMode {
    #[default]
    Race = 0,
    RaceDangerous = 1,
    Slam = 2,
    RoadRage = 3,
    CloseToPlayer = 4,
    SlamRivals = 5,
    HitOncoming = 6,
    SlamDangerous = 7,
    DontCentreWithinHng = 8,
    VeerAwayFromPlayer = 9,
}

const CENTRE_TRACKING_MAX: f32 = 20.0;
const HARD_NO_GO_BAD_MAX: f32 = -300.0;
const HARD_NO_GO_GOOD_MAX: f32 = 50.0;
const TRAFFIC_MAX: f32 = -100.0;
const ONCOMING_TRAFFIC_MAX: f32 = -400.0;
const EDGE_INTERSECTION_MAX: f32 = -200.0;
const PARALLEL_MAX: f32 = -200.0;
const SLAM_PLAYER_MAX: f32 = 300.0;

/// `kfBias[mode][contributor]` (image 0x82F30468 plus the dynamic initialiser at 0x82C69380).
#[rustfmt::skip]
const BIAS: [[f32; CONTRIBUTORS]; 10] = [
    // Race
    [CENTRE_TRACKING_MAX, HARD_NO_GO_GOOD_MAX, HARD_NO_GO_BAD_MAX, 0.0, TRAFFIC_MAX, ONCOMING_TRAFFIC_MAX, EDGE_INTERSECTION_MAX, PARALLEL_MAX, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    // RaceDangerous
    [CENTRE_TRACKING_MAX, 1.0, HARD_NO_GO_BAD_MAX, 0.0, 5.0, 100.0, EDGE_INTERSECTION_MAX, PARALLEL_MAX, 0.0, 0.0, 0.0, 0.0, 0.0, 500.0],
    // Slam
    [0.0, HARD_NO_GO_GOOD_MAX, HARD_NO_GO_BAD_MAX, 0.0, 0.0, ONCOMING_TRAFFIC_MAX, 0.0, 0.0, 0.0, 0.0, 0.0, SLAM_PLAYER_MAX, 0.0, 0.0],
    // RoadRage
    [0.0, 0.0, 0.0, 50.0, TRAFFIC_MAX, ONCOMING_TRAFFIC_MAX, EDGE_INTERSECTION_MAX, PARALLEL_MAX, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    // CloseToPlayer
    [0.0, HARD_NO_GO_GOOD_MAX, HARD_NO_GO_BAD_MAX, 0.0, TRAFFIC_MAX, ONCOMING_TRAFFIC_MAX, EDGE_INTERSECTION_MAX, PARALLEL_MAX, 0.0, 0.0, 0.0, 0.0, 60.0, 0.0],
    // SlamRivals
    [CENTRE_TRACKING_MAX, HARD_NO_GO_GOOD_MAX, HARD_NO_GO_BAD_MAX, 0.0, TRAFFIC_MAX, ONCOMING_TRAFFIC_MAX, EDGE_INTERSECTION_MAX, PARALLEL_MAX, 0.0, 0.0, 0.0, 0.0, 0.0, 1000.0],
    // HitOncoming
    [CENTRE_TRACKING_MAX, HARD_NO_GO_GOOD_MAX, HARD_NO_GO_BAD_MAX, 0.0, 140.0, 140.0, EDGE_INTERSECTION_MAX, PARALLEL_MAX, 0.0, 0.0, 0.0, 0.0, 0.0, 90.0],
    // SlamDangerous
    [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, SLAM_PLAYER_MAX, 0.0, 0.0],
    // DontCentreWithinHNG
    [CENTRE_TRACKING_MAX, HARD_NO_GO_GOOD_MAX, HARD_NO_GO_BAD_MAX, 0.0, TRAFFIC_MAX, ONCOMING_TRAFFIC_MAX, EDGE_INTERSECTION_MAX, PARALLEL_MAX, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    // VeerAwayFromPlayer
    [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, EDGE_INTERSECTION_MAX, PARALLEL_MAX, 0.0, 0.0, 0.0, 0.0, 50.0, 0.0],
];

pub fn bias(mode: BiasMode, contributor: usize) -> f32 {
    BIAS[mode as usize][contributor]
}

/// Speed normaliser (`KF_GUESSED_MAX_SPEED`, 100 mph).
pub const GUESSED_MAX_SPEED: f32 = 44.703_999;
const STEER_AT_LOW_SPEED: f32 = 1.396_263_4;
const STEER_AT_HIGH_SPEED: f32 = 0.5;
const LOOK_AHEAD_BASE: f32 = 10.0;
const LOOK_AHEAD_GROWTH: f32 = 15.0;
const LOOK_AHEAD_HNG: f32 = 15.0;
const HNG_EDGE_MARGIN: f32 = 0.0625;
const HNG_DANGER_MARGIN: f32 = 0.125;
const ROUTE_EDGE_RANGE: f32 = 30.0;
const ROUTE_EDGE_SECTIONS: usize = 3;
const EDGE_PARALLEL_EPSILON: f32 = 1.192_092_9e-7;
const TINY: f32 = 1.192_092_9e-7;
const SPEED_RATIO_KNEE: f32 = 0.5;
/// `GetUsefulDirection`: the velocity is trusted above 20 mph, the facing above this length.
const USEFUL_DIRECTION_MIN_SPEED: f32 = 8.940_8;
const USEFUL_DIRECTION_MIN_LENGTH: f32 = 0.01;
// traffic avoidance (BrnAISteeringFan_TrafficConstants.h)
const SLOW_PASSING_SPACE: f32 = 4.0;
const TRAFFIC_IMPACT_TIME: f32 = 4.0;
const TRAFFIC_IMPACT_TIME_SQUARED: f32 = 16.0;
const CLOSENESS_TO_BRAKE: f32 = 0.95;
const MAX_TRAFFIC_RANGE: f32 = 80.0;
const RECIPROCAL_MAX_TRAFFIC_RANGE: f32 = 0.0125;
const NO_TRAFFIC_IMPACT_DISTANCE_SQUARED: f32 = 10000.0;
const TRAFFIC_BIAS_LERP: f32 = 0.2;

/// `ENearbyType` (the parts the fan reads).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NearbyKind {
    Traffic,
    Player,
    Ai,
}

/// `BrnAI::NearbyVehicle`: another vehicle close enough to avoid, on the ground plane.
#[derive(Debug, Clone, Copy)]
pub struct NearbyVehicle {
    pub velocity: Vec2,
    pub centre: Vec2,
    pub kind: NearbyKind,
}

/// What the fan reads of the `AICar`.
#[derive(Debug, Clone, Copy)]
pub struct FanCar {
    pub position: Vec3,
    pub velocity: Vec3,
    /// Facing (world), and right vector, for [`FanCar::useful_direction`].
    pub direction: Vec3,
    pub right: Vec3,
}

impl FanCar {
    /// `AICar::GetSpeed` = `mafSpeeds[i]` (BrnRaceCarAIInterfaces.cpp:304), which the host writes from the
    /// physics `mfSpeedMPH * 0.44704` (BrnRaceCarEntityModule_ResetPump.cpp:267). `mfSpeedMPH` is the
    /// forward-axis component `dot(zAxis, linearVelocity) * KF_MPS_TO_MPH` (BrnSimpleVehiclePhysics.cpp:1271),
    /// so this is SIGNED: negative when reversing. `direction` is the forward axis, so this is the same value
    /// as `DriverInput::speed`.
    pub fn speed(&self) -> f32 {
        self.velocity.dot(self.direction)
    }
    /// `AICar::GetUsefulDirection @0x82770028`: the velocity direction when moving, else the facing.
    pub fn useful_direction(&self) -> Vec3 {
        let flat = |v: Vec3| Vec3::new(v.x, 0.0, v.z).length();
        if flat(self.velocity) >= USEFUL_DIRECTION_MIN_SPEED {
            return self.velocity.normalize_or_zero();
        }
        if flat(self.direction) > USEFUL_DIRECTION_MIN_LENGTH {
            return self.direction;
        }
        let cross = self.direction.cross(self.right);
        if cross.length() > USEFUL_DIRECTION_MIN_LENGTH {
            return cross;
        }
        Vec3::X
    }
}

fn dot2(a: Vec2, b: Vec2) -> f32 {
    a.x * b.x + a.y * b.y
}
fn normalize2(v: Vec2) -> Vec2 {
    v * (1.0 / (v.x * v.x + v.y * v.y).sqrt())
}
fn sqrt_guard(v: f32) -> f32 {
    if v == 0.0 { 0.0 } else { v.sqrt() }
}
/// fsel-style clamp of a ratio into [0, 1] (a NaN ends up as 1).
fn clamp_unit(v: f32) -> f32 {
    let lo = if -v >= 0.0 { 0.0 } else { v };
    if 1.0 - lo >= 0.0 { lo } else { 1.0 }
}
fn max_fsel(a: f32, b: f32) -> f32 {
    if a - b >= 0.0 { a } else { b }
}

/// `DistancePosVelToOrigin @0x827651F0`: the signed distance from the origin to the line through
/// `position` along `velocity` (cross / |velocity|; |position| for a zero velocity).
pub fn distance_pos_vel_to_origin(position: Vec2, velocity: Vec2) -> f32 {
    let speed = sqrt_guard(velocity.x * velocity.x + velocity.y * velocity.y);
    if speed == 0.0 {
        return sqrt_guard(position.x * position.x + position.y * position.y);
    }
    (position.x * velocity.y - position.y * velocity.x) / speed
}

#[derive(Debug, Clone)]
pub struct SteeringFan {
    pub target: [Vec2; FAN_STEPS],
    pub hng_target: [Vec2; FAN_STEPS],
    pub unit_direction: [Vec2; FAN_STEPS],
    pub centre_target: Vec2,
    pub fan_origin: Vec3,
    pub fan_origin_2d: Vec2,
    pub centre_here: Vec2,
    pub centre_ahead: Vec2,
    pub bias_mode: BiasMode,
    pub weighting: [[f32; FAN_STEPS]; CONTRIBUTORS],
    pub cumulative_weighting: [f32; FAN_STEPS],
    pub travel_direction_bias: [f32; FAN_STEPS],
    pub reciprocal_steps: f32,
    pub look_ahead_radius: f32,
    pub look_ahead_hng_radius: f32,
    pub fan_angle: f32,
    pub state_counter: i32,
    pub centre_here_known: bool,
    /// `mbPointAheadKnown` / `mCentreFarAhead` / `mCentreAheadFarAhead`: the racing line 40 m ahead
    /// of the fan origin and its direction there (cached only when a drift row has a bias).
    pub point_ahead_known: bool,
    pub centre_far_ahead: Vec2,
    pub centre_ahead_far_ahead: Vec2,
}

impl Default for SteeringFan {
    fn default() -> Self {
        let mut f = Self {
            target: [Vec2::ZERO; FAN_STEPS],
            hng_target: [Vec2::ZERO; FAN_STEPS],
            unit_direction: [Vec2::ZERO; FAN_STEPS],
            centre_target: Vec2::ZERO,
            fan_origin: Vec3::ZERO,
            fan_origin_2d: Vec2::ZERO,
            centre_here: Vec2::ZERO,
            centre_ahead: Vec2::ZERO,
            bias_mode: BiasMode::Race,
            weighting: [[0.0; FAN_STEPS]; CONTRIBUTORS],
            cumulative_weighting: [0.0; FAN_STEPS],
            travel_direction_bias: [0.0; FAN_STEPS],
            reciprocal_steps: 0.0,
            look_ahead_radius: 0.0,
            look_ahead_hng_radius: 0.0,
            fan_angle: 0.0,
            state_counter: 0,
            centre_here_known: false,
            point_ahead_known: false,
            centre_far_ahead: Vec2::ZERO,
            centre_ahead_far_ahead: Vec2::ZERO,
        };
        f.prepare();
        f
    }
}

impl SteeringFan {
    pub fn new() -> Self {
        Self::default()
    }

    /// `Prepare @0x82778E40`.
    pub fn prepare(&mut self) {
        self.reciprocal_steps = 0.0625;
        self.state_counter = 0;
        self.look_ahead_radius = LOOK_AHEAD_BASE;
        self.fan_angle = STEER_AT_LOW_SPEED;
        self.cumulative_weighting = [0.0; FAN_STEPS];
        self.weighting = [[0.0; FAN_STEPS]; CONTRIBUTORS];
        if self.bias_mode != BiasMode::Race {
            self.state_counter += 1;
        }
        self.bias_mode = BiasMode::Race;
        let mut t = 0.0f32;
        for i in 0..FAN_STEPS {
            let interp = (t - 0.5) * 2.0;
            let angle = interp * interp * interp * self.fan_angle;
            self.travel_direction_bias[i] = angle.cos().abs();
            t += self.reciprocal_steps;
        }
    }

    /// `SetBiasMode @0x827693E8`.
    pub fn set_bias_mode(&mut self, mode: BiasMode) {
        if self.bias_mode != mode {
            self.state_counter += 1;
        }
        self.bias_mode = mode;
    }

    /// `CalculateFanAngle @0x82768CB0`: the fan narrows (80 deg -> 0.5 rad) and the look-ahead
    /// grows (10 -> 25 m) with speed.
    pub fn calculate_fan_angle(&mut self, speed: f32) {
        self.look_ahead_hng_radius = LOOK_AHEAD_HNG;
        let ratio = clamp_unit(speed / GUESSED_MAX_SPEED);
        self.fan_angle = (STEER_AT_HIGH_SPEED - STEER_AT_LOW_SPEED).mul_add(ratio, STEER_AT_LOW_SPEED);
        self.look_ahead_radius = ratio.mul_add(LOOK_AHEAD_GROWTH, LOOK_AHEAD_BASE);
    }

    /// `GenerateFanVectors @0x827792C0`: ray 8 follows the useful heading, ray 0 is to the left
    /// and ray 16 to the right, spaced as a cubic so the rays bunch near the heading.
    pub fn generate_fan_vectors(&mut self, car: &FanCar) {
        self.fan_origin = car.position;
        self.fan_origin_2d = Vec2::new(car.position.x, car.position.z);
        let useful = car.useful_direction();
        let direction = normalize2(Vec2::new(useful.x, useful.z));
        // FindSignedAngleBetween2DVectors(direction, (0, 1)): the angle whose (sin, cos) is the heading
        let base = direction.x.atan2(direction.y);
        let mut t = 0.0f32;
        for i in 0..FAN_STEPS {
            let interp = (t - 0.5) * 2.0;
            let angle = (interp * interp * interp).mul_add(self.fan_angle, base);
            let unit = Vec2::new(angle.sin(), angle.cos());
            self.unit_direction[i] = unit;
            self.target[i] = unit * self.look_ahead_radius + self.fan_origin_2d;
            self.hng_target[i] = unit * self.look_ahead_hng_radius + self.fan_origin_2d;
            t += self.reciprocal_steps;
        }
        self.centre_target = self.target[FAN_STEPS / 2];
    }

    /// `CachePointAhead @0x827913C8`: where the racing line's centre is under the middle ray.
    pub fn cache_point_ahead(&mut self, line: &mut RacingLine) {
        if !line.is_initialised {
            self.point_ahead_known = false;
            self.centre_here_known = false;
            return;
        }
        if bias(self.bias_mode, DRIFT_FINAL_LOCATION) != 0.0 || bias(self.bias_mode, DRIFT_FINAL_DIRECTION) != 0.0 {
            const FAN_POINT_AHEAD_DISTANCE: f32 = 40.0;
            match line.point_far_ahead(FAN_POINT_AHEAD_DISTANCE, self.fan_origin_2d) {
                Some((position, direction)) => {
                    self.point_ahead_known = true;
                    self.centre_far_ahead = position;
                    self.centre_ahead_far_ahead = direction;
                }
                None => self.point_ahead_known = false,
            }
        }
        let (known, here, ahead) = line.centre_line_here(self.centre_target, self.centre_target);
        self.centre_here_known = known;
        self.centre_here = here;
        self.centre_ahead = ahead;
    }

    /// `IncludeCentreLineTracking @0x82786BC8`: rays pointing more directly at the centre line than
    /// the line's own threshold are penalised (the contributor is negative; the bias is positive).
    pub fn include_centre_line_tracking(&mut self, line: &RacingLine) {
        let row = &mut self.weighting[STEER_TO_CENTRE];
        if !line.is_initialised || !self.centre_here_known {
            *row = [0.0; FAN_STEPS];
            return;
        }
        let delta = Vec2::new(self.centre_here.x - self.fan_origin.x, self.centre_here.y - self.fan_origin.z);
        if !(delta.x.abs() > TINY) && !(delta.y.abs() > TINY) {
            return;
        }
        let (ahead, recip) = (line.centre_line_ahead, line.centre_line_ahead_recip);
        let to_centre = normalize2(delta);
        for i in 0..FAN_STEPS {
            let dot = dot2(self.unit_direction[i], to_centre);
            row[i] = if dot > ahead { -((dot - ahead) * recip) } else { 0.0 };
        }
    }

    /// `IncludeRouteParallelTracking @0x82786DB8`: 1 for a ray straight back down the road, 0 for
    /// one along it.
    pub fn include_route_parallel_tracking(&mut self, line: &RacingLine) {
        let row = &mut self.weighting[DRIVE_PARALLEL];
        if !line.is_initialised || !self.centre_here_known {
            *row = [0.0; FAN_STEPS];
            return;
        }
        let delta = self.centre_here - self.centre_ahead;
        if !(delta.x.abs() > TINY) && !(delta.y.abs() > TINY) {
            *row = [0.0; FAN_STEPS];
            return;
        }
        let back = normalize2(delta);
        for i in 0..FAN_STEPS {
            let mut d = dot2(self.unit_direction[i], back);
            d = if -1.0 - d >= 0.0 { -1.0 } else { d };
            d = if 1.0 - d >= 0.0 { d } else { 1.0 };
            row[i] = (d + 1.0) * 0.5;
        }
    }

    /// `IncludePreferCurrentDirection @0x827694A8`: a squared tent peaking on the centre ray.
    pub fn include_prefer_current_direction(&mut self) {
        for i in 0..FAN_STEPS {
            let v = ((i as f32 * 0.0625 - 0.5) * 2.0).abs();
            let w = 1.0 - v;
            self.weighting[PREFER_CURRENT_DIRECTION][i] = w * w;
        }
    }

    /// `IncludeHardNoGo @0x82779D98`: per ray, the distance to the hard no-go map's edge at the
    /// ray's far end, written to the "avoid" row while outside the map and the "exit" row while
    /// inside it, plus a danger row for rays that end close to the edge.
    pub fn include_hard_no_go(&mut self, line: &mut RacingLine) {
        if !line.is_initialised {
            return;
        }
        let mut section = line.last_known_section;
        if section == INVALID_SECTION {
            section = line.local_section_id(self.fan_origin_2d, INVALID_SECTION);
            if section == INVALID_SECTION {
                for i in 0..FAN_STEPS {
                    self.weighting[AVOID_HNG][i] = 0.0;
                    self.weighting[EXIT_HNG][i] = 0.0;
                    self.weighting[FAVOUR_HNG_DANGER][i] = 0.0;
                }
                return;
            }
            line.last_known_section = section;
        }
        for i in 0..FAN_STEPS {
            section = line.near_section_id(self.hng_target[i], section);
            let unresolved = |w: &mut [[f32; FAN_STEPS]; CONTRIBUTORS]| {
                w[AVOID_HNG][i] = 0.0;
                w[EXIT_HNG][i] = 1.0;
                w[FAVOUR_HNG_DANGER][i] = 0.0;
            };
            if section == INVALID_SECTION {
                unresolved(&mut self.weighting);
                section = line.last_known_section;
                continue;
            }
            let hng = &line.section_data(section).hng;
            if !hng.is_ready() {
                unresolved(&mut self.weighting);
                continue;
            }
            let (mut inside, mut distance) = hng.distance_to_hard_no_go_edge(self.hng_target[i]);
            if !inside {
                distance -= HNG_EDGE_MARGIN;
                if distance < 0.0 {
                    distance = 0.0;
                    inside = true;
                }
            }
            if inside {
                self.weighting[FAVOUR_HNG_DANGER][i] = 0.0;
                self.weighting[EXIT_HNG][i] = distance;
                self.weighting[AVOID_HNG][i] = 0.0;
            } else {
                let over = distance - HNG_DANGER_MARGIN;
                self.weighting[FAVOUR_HNG_DANGER][i] = if over < 0.0 { 0.0 } else { 1.0 - over };
                self.weighting[AVOID_HNG][i] = distance;
                self.weighting[EXIT_HNG][i] = 0.0;
            }
        }
        // rescale the non-zero entries of the exit row into [0.5, 1]
        let (mut min, mut max) = (f32::MAX, -f32::MAX);
        for &v in self.weighting[EXIT_HNG].iter().filter(|&&v| v != 0.0) {
            min = if v - min >= 0.0 { min } else { v };
            max = if v - max >= 0.0 { v } else { max };
        }
        if min == max || min == f32::MAX {
            return;
        }
        let scale = (1.0 / (max - min)) * 0.5;
        for v in self.weighting[EXIT_HNG].iter_mut().filter(|v| **v != 0.0) {
            *v = (*v - min).mul_add(scale, 0.5);
        }
    }

    /// `FanIntersectsEdge @0x8277A208`: the distance from `a` along the ray to where it crosses
    /// edge `index` of the polyline at or beyond `b`, or -1.
    pub fn fan_intersects_edge(edge: &[Vec2], index: usize, a: Vec2, b: Vec2) -> f32 {
        let d = b - a;
        let e = edge[index + 1] - edge[index];
        let denominator = d.y * e.x - d.x * e.y;
        if !(denominator > EDGE_PARALLEL_EPSILON) && !(denominator < -EDGE_PARALLEL_EPSILON) {
            return -1.0;
        }
        let r = edge[index] - a;
        let reciprocal = 1.0 / denominator;
        let edge_param = (r.y * d.x - r.x * d.y) * reciprocal;
        if !(0.0..=1.0).contains(&edge_param) {
            return -1.0;
        }
        let ray_param = (r.y * e.x - r.x * e.y) * reciprocal;
        if ray_param < 1.0 {
            return -1.0;
        }
        ray_param * sqrt_guard(d.x * d.x + d.y * d.y)
    }

    /// `IncludeRouteEdgeIntersection @0x8277A378`: rays that would cross the road's side edges
    /// within 30 m (over the next three cached sections) are penalised by closeness squared.
    pub fn include_route_edge_intersection(&mut self, line: &mut RacingLine) {
        if !line.is_initialised {
            return;
        }
        let car = self.fan_origin_2d;
        let mut section = line.local_section_id(car, line.last_known_section);
        if section == INVALID_SECTION {
            self.weighting[AVOID_EDGES] = [0.0; FAN_STEPS];
            return;
        }
        line.last_known_section = section;
        let (mut left, mut right): (Vec<Vec2>, Vec<Vec2>) = (Vec::new(), Vec::new());
        let mut last: Option<i32> = None;
        while left.len() < ROUTE_EDGE_SECTIONS {
            if !line.cache_up_to_date(section) {
                break;
            }
            last = Some(section);
            let hng = &line.section_data(section).hng;
            if !hng.is_ready() {
                break;
            }
            left.push(hng.previous_left);
            right.push(hng.previous_right);
            section += 1;
        }
        // close the polyline with the last section's exit edge (also after a not-ready exit)
        if let Some(l) = last {
            let hng = &line.section_data(l).hng;
            left.push(hng.current_left);
            right.push(hng.current_right);
        }
        let segments = left.len().saturating_sub(1);
        for i in 0..FAN_STEPS {
            self.weighting[AVOID_EDGES][i] = 0.0;
            for s in 0..segments {
                let l = Self::fan_intersects_edge(&left, s, car, self.target[i]);
                let r = Self::fan_intersects_edge(&right, s, car, self.target[i]);
                let hit = [l, r].into_iter().filter(|&d| d >= 0.0).reduce(f32::min);
                let Some(distance) = hit else { continue };
                let mut range = distance / ROUTE_EDGE_RANGE;
                if range <= 0.0 {
                    range = 0.0;
                }
                range = if 1.0 - range >= 0.0 { range } else { 1.0 };
                let closeness = 1.0 - range;
                self.weighting[AVOID_EDGES][i] = closeness * closeness * self.travel_direction_bias[i];
                break;
            }
        }
    }

    /// `IncludeConstantBearing @0x827873A0`: pretend to drive along each ray at the current speed
    /// and ask, per nearby vehicle, whether the relative motion closes inside four seconds and
    /// passes closer than the allowed passing space. Rows ease 20 % per tick toward the new risk.
    /// Writes the racing line's traffic-impact distance and approach speed.
    pub fn include_constant_bearing(&mut self, line: &mut RacingLine, car: &FanCar, nearby: &[NearbyVehicle]) {
        let speed = car.speed();
        let allowed_passing_space = SLOW_PASSING_SPACE;
        let reciprocal_allowed = 1.0 / allowed_passing_space;
        let player_position = Vec2::new(car.position.x, car.position.z);
        let player_direction = Vec2::new(car.direction.x, car.direction.z);
        let mut closest = f32::MAX;
        let mut approach = Vec2::ZERO;
        line.immediate_distance_to_traffic_impact = NO_TRAFFIC_IMPACT_DISTANCE_SQUARED;
        // 16 -> 0: the first ray visited keeps the closest-collision record
        for i in (0..FAN_STEPS).rev() {
            let motion = self.unit_direction[i] * speed;
            let old_traffic = self.weighting[AVOID_TRAFFIC][i];
            let old_oncoming = self.weighting[AVOID_ONCOMING_TRAFFIC][i];
            let (mut traffic, mut oncoming) = (0.0f32, 0.0f32);
            for v in nearby {
                let relative_velocity = v.velocity - motion;
                let relative_position = v.centre - player_position;
                if dot2(relative_velocity, relative_position) > 0.0 {
                    continue;
                }
                if v.kind == NearbyKind::Player {
                    if self.bias_mode == BiasMode::Slam {
                        continue;
                    }
                    if dot2(player_direction, relative_position) < 0.0 {
                        continue;
                    }
                }
                let relative_speed_sq = dot2(relative_velocity, relative_velocity);
                let distance_sq = dot2(relative_position, relative_position);
                let time_sq = distance_sq / relative_speed_sq;
                if time_sq > TRAFFIC_IMPACT_TIME_SQUARED {
                    continue;
                }
                let risk = 1.0 - sqrt_guard(time_sq) / TRAFFIC_IMPACT_TIME;
                let closest_approach = distance_pos_vel_to_origin(relative_position, relative_velocity);
                let separation = sqrt_guard(distance_sq);
                if separation > MAX_TRAFFIC_RANGE {
                    continue;
                }
                let passing = separation * RECIPROCAL_MAX_TRAFFIC_RANGE * allowed_passing_space + closest_approach.abs();
                if passing > allowed_passing_space {
                    continue;
                }
                let closeness = 1.0 - clamp_unit(passing * reciprocal_allowed);
                let new_bias = closeness * risk;
                if dot2(v.velocity, motion) < 0.0 {
                    oncoming = max_fsel(oncoming, new_bias);
                } else {
                    traffic = max_fsel(traffic, new_bias);
                }
                if closeness > CLOSENESS_TO_BRAKE && distance_sq < closest {
                    line.immediate_distance_to_traffic_impact = distance_sq;
                    closest = distance_sq;
                    approach = relative_velocity;
                }
            }
            self.weighting[AVOID_TRAFFIC][i] = (traffic - old_traffic).mul_add(TRAFFIC_BIAS_LERP, old_traffic);
            self.weighting[AVOID_ONCOMING_TRAFFIC][i] = (oncoming - old_oncoming).mul_add(TRAFFIC_BIAS_LERP, old_oncoming);
        }
        line.immediate_approach_speed_of_traffic_ahead = approach.length();
        line.immediate_distance_to_traffic_impact = sqrt_guard(line.immediate_distance_to_traffic_impact);
    }

    /// `IncludeSmashIntoTarget @0x82787968`: weight the rays that point at `target`, scaled by how
    /// close it is (inside 20 m), when its aheadness is within `[min_ahead, max_ahead]`.
    fn include_smash_into_target(&mut self, car: &FanCar, target: &NearbyVehicle, row: usize, min_ahead: f32, max_ahead: f32) {
        const MAX_SEPARATION_FOR_SLAM: f32 = 20.0;
        let position = Vec2::new(car.position.x, car.position.z);
        let direction = Vec2::new(car.direction.x, car.direction.z);
        let relative = target.centre - position;
        let relative_direction = if relative.length_squared() == 0.0 { Vec2::ZERO } else { relative.normalize() };
        let separation = relative.length();
        let ahead = if direction.length_squared() == 0.0 { 0.0 } else { direction.normalize().dot(relative) };
        let proximity = 1.0 - (separation / MAX_SEPARATION_FOR_SLAM).clamp(0.0, 1.0);
        if proximity == 0.0 || ahead < min_ahead || ahead > max_ahead {
            self.weighting[row] = [0.0; FAN_STEPS];
            return;
        }
        for i in 0..FAN_STEPS {
            self.weighting[row][i] = ((relative_direction.dot(self.unit_direction[i]) + 1.0) * 0.5) * proximity;
        }
    }

    /// `IncludeSmashIntoPlayer @0x82791230`: aim at the aggression victim (the player) from 4.5 m
    /// behind to 20 m ahead.
    pub fn include_smash_into_player(&mut self, car: &FanCar, nearby: &[NearbyVehicle]) {
        match nearby.iter().find(|v| v.kind == NearbyKind::Player).copied() {
            Some(player) => self.include_smash_into_target(car, &player, SMASH_INTO_PLAYER, -4.5, 20.0),
            None => self.weighting[SMASH_INTO_PLAYER] = [0.0; FAN_STEPS],
        }
    }

    /// `FindNeabyAIInTraffic @0x82787BE8`: the nearest rival within 20 m that is ahead of the car's
    /// motion and either closing fast enough or not too far to the front.
    fn find_nearby_ai(car: &FanCar, nearby: &[NearbyVehicle]) -> Option<NearbyVehicle> {
        const AI_SMASH_SEPARATION: f32 = 20.0;
        const SLAM_FROM_BEHIND_RELATIVE_SPEED: f32 = 4.470_399_9;
        const SLAM_AHEADNESS: f32 = 0.5;
        let speed = car.speed();
        let position = Vec2::new(car.position.x, car.position.z);
        let motion = Vec2::new(car.useful_direction().x, car.useful_direction().z);
        let mut best: Option<(f32, NearbyVehicle)> = None;
        for rival in nearby.iter().filter(|v| v.kind == NearbyKind::Ai) {
            let relative = rival.centre - position;
            let separation = relative.length();
            if separation > AI_SMASH_SEPARATION || separation == 0.0 {
                continue;
            }
            let relative = relative.normalize();
            let ahead = relative.dot(motion);
            if ahead < 0.0 {
                continue;
            }
            let relative_speed = speed - rival.velocity.length();
            if !(relative_speed > SLAM_FROM_BEHIND_RELATIVE_SPEED) && ahead > SLAM_AHEADNESS {
                continue;
            }
            let proximity = relative.length_squared();
            if best.map_or(true, |(b, _)| proximity < b) {
                best = Some((proximity, *rival));
            }
        }
        best.map(|(_, v)| v)
    }

    /// `IncludeSmashIntoNearbyAI @0x82791338`.
    pub fn include_smash_into_nearby_ai(&mut self, car: &FanCar, nearby: &[NearbyVehicle]) {
        match Self::find_nearby_ai(car, nearby) {
            Some(rival) => self.include_smash_into_target(car, &rival, SMASH_INTO_RIVALS, -4.5, 4.5),
            None => self.weighting[SMASH_INTO_RIVALS] = [0.0; FAN_STEPS],
        }
    }

    /// `IncludeDriveCloseToPlayer @0x82787E58`: per ray, how well the car would pass the player at
    /// the desired close-passing separation (3.5 m, range 2 m), on the side it is already on.
    pub fn include_drive_close_to_player(&mut self, line: &mut RacingLine, car: &FanCar, nearby: &[NearbyVehicle]) {
        const PROJECT_AHEAD: f32 = 5.0;
        const DESIRED_CLOSE_PASSING_SEPARATION: f32 = 3.5;
        const CLOSE_PASSING_RANGE: f32 = 2.0;
        let speed = car.speed();
        let Some(player) = nearby.iter().find(|v| v.kind == NearbyKind::Player).copied() else {
            self.weighting[DRIVE_CLOSE_TO_PLAYER] = [0.0; FAN_STEPS];
            return;
        };
        let position = Vec2::new(car.position.x, car.position.z);
        line.immediate_approach_speed_of_traffic_ahead = 0.0;
        line.immediate_distance_to_traffic_impact = 100.0;
        if player.velocity.x.abs() <= 1.192_092_9e-7 && player.velocity.y.abs() <= 1.192_092_9e-7 {
            self.weighting[DRIVE_CLOSE_TO_PLAYER] = [0.0; FAN_STEPS];
            return;
        }
        let player_unit_velocity = player.velocity.normalize();
        let relative_position = position - player.centre;
        let to_b = player.centre - position;
        let to_c = (player.centre + player_unit_velocity) - position;
        let car_side = if to_c.perp_dot(to_b) >= 0.0 { 1.0 } else { -1.0 };
        for i in 0..FAN_STEPS {
            let unit = self.unit_direction[i];
            let relative_velocity = unit * speed - player.velocity;
            let ahead = relative_position.dot(unit);
            let project_here = ahead + PROJECT_AHEAD;
            let projected = relative_position - player_unit_velocity * project_here;
            let passing_space = distance_pos_vel_to_origin(projected, relative_velocity) * car_side - DESIRED_CLOSE_PASSING_SEPARATION;
            self.weighting[DRIVE_CLOSE_TO_PLAYER][i] = if !(passing_space < 0.0) {
                1.0 - (passing_space / CLOSE_PASSING_RANGE).clamp(0.0, 1.0)
            } else {
                -((-passing_space / CLOSE_PASSING_RANGE).clamp(0.0, 1.0))
            };
        }
    }

    /// `IncludeDriftDirectionTracking @0x82788180`: rays that point along the racing line's direction
    /// 40 m ahead score highest.
    pub fn include_drift_direction_tracking(&mut self, line: &RacingLine) {
        if !line.is_initialised || !self.point_ahead_known {
            return;
        }
        let to_centre = self.centre_ahead_far_ahead - self.centre_far_ahead;
        let line_vector = if to_centre.x.abs() > TINY || to_centre.y.abs() > TINY { normalize2(to_centre) } else { to_centre };
        for i in 0..FAN_STEPS {
            self.weighting[DRIFT_FINAL_DIRECTION][i] = (dot2(self.unit_direction[i], line_vector).clamp(-1.0, 1.0) + 1.0) * 0.5;
        }
    }

    /// `IncludeDriftLocationTracking @0x827886C0`: rays that point at the racing line 40 m ahead.
    pub fn include_drift_location_tracking(&mut self, line: &RacingLine) {
        if !line.is_initialised || !self.point_ahead_known {
            return;
        }
        let to_centre = self.centre_far_ahead - self.fan_origin_2d;
        if !(to_centre.x.abs() > TINY || to_centre.y.abs() > TINY) {
            return;
        }
        let line_vector = normalize2(to_centre);
        for i in 0..FAN_STEPS {
            self.weighting[DRIFT_FINAL_LOCATION][i] = (dot2(self.unit_direction[i], line_vector).clamp(-1.0, 1.0) + 1.0) * 0.5;
        }
    }

    /// `UpdateWeightings @0x82794600`: one weighting pass; a contributor runs only when its bias
    /// column is non-zero for the current mode.
    pub fn update_weightings(&mut self, car: &FanCar, line: &mut RacingLine, nearby: &[NearbyVehicle]) {
        let mode = self.bias_mode;
        let b = |c: usize| bias(mode, c);
        self.calculate_fan_angle(car.speed());
        self.generate_fan_vectors(car);
        line.car_pos = car.position;
        self.cache_point_ahead(line);
        if b(STEER_TO_CENTRE) != 0.0 {
            self.include_centre_line_tracking(line);
        }
        if b(DRIVE_PARALLEL) != 0.0 {
            self.include_route_parallel_tracking(line);
        }
        if b(AVOID_HNG) != 0.0 || b(EXIT_HNG) != 0.0 {
            self.include_hard_no_go(line);
        }
        if b(AVOID_TRAFFIC) != 0.0 || b(AVOID_ONCOMING_TRAFFIC) != 0.0 {
            self.include_constant_bearing(line, car, nearby);
        }
        if b(AVOID_EDGES) != 0.0 {
            self.include_route_edge_intersection(line);
        }
        if b(PREFER_CURRENT_DIRECTION) != 0.0 {
            self.include_prefer_current_direction();
        }
        if b(DRIFT_FINAL_DIRECTION) != 0.0 {
            self.include_drift_direction_tracking(line);
        }
        if b(DRIFT_FINAL_LOCATION) != 0.0 {
            self.include_drift_location_tracking(line);
        }
        if b(SMASH_INTO_PLAYER) != 0.0 {
            self.include_smash_into_player(car, nearby);
        }
        if b(SMASH_INTO_RIVALS) != 0.0 {
            self.include_smash_into_nearby_ai(car, nearby);
        }
        if b(DRIVE_CLOSE_TO_PLAYER) != 0.0 {
            self.include_drive_close_to_player(line, car, nearby);
        }
    }

    /// `AccumulateWeightings @0x82779088`: fold the rows by the bias, then ease the persistent
    /// cumulative score halfway toward the result.
    pub fn accumulate_weightings(&mut self) {
        let mut accumulated = [0.0f32; FAN_STEPS];
        for c in 0..CONTRIBUTORS {
            let bias = bias(self.bias_mode, c);
            if bias != 0.0 {
                for i in 0..FAN_STEPS {
                    accumulated[i] = self.weighting[c][i].mul_add(bias, accumulated[i]);
                }
            }
        }
        for i in 0..FAN_STEPS {
            let cumulative = self.cumulative_weighting[i];
            self.cumulative_weighting[i] = (accumulated[i] - cumulative).mul_add(0.5, cumulative);
        }
    }

    /// `GetBestIndex @0x82768D48`: the best cumulative ray (first wins ties).
    pub fn best_index(&self) -> usize {
        let (mut best, mut best_w) = (0, -f32::MAX);
        for (i, &w) in self.cumulative_weighting.iter().enumerate() {
            if w > best_w {
                best_w = w;
                best = i;
            }
        }
        best
    }

    /// `GetSpeedRatio @0x82779B90`: 1 for a straight ray, falling to 0 toward the fan edge.
    pub fn speed_ratio(&self) -> f32 {
        let v = (self.best_index() as f32 * 0.0625 - 0.5) * 2.0;
        let cube = (v * v * v).abs();
        if cube >= SPEED_RATIO_KNEE { 1.0 - (cube - SPEED_RATIO_KNEE) / (1.0 - SPEED_RATIO_KNEE) } else { 1.0 }
    }

    /// `BestTargetInArea @0x82768E50`: the best cumulative ray in `[from, to]` (low end on ties).
    pub fn best_target_in_area(&self, from: usize, to: usize) -> usize {
        let (mut best, mut best_w) = (from, -f32::MAX);
        for i in from..=to {
            if self.cumulative_weighting[i] > best_w {
                best_w = self.cumulative_weighting[i];
                best = i;
            }
        }
        best
    }
    /// `AccumulateInArea @0x82769000`: the mean cumulative weight over `[from, to]`.
    pub fn accumulate_in_area(&self, from: usize, to: usize) -> f32 {
        let (mut total, mut count) = (0.0f32, 0.0f32);
        for i in from..=to {
            total += self.cumulative_weighting[i];
            count += 1.0;
        }
        if count != 0.0 { total / count } else { total }
    }

    /// `GetDrivingTarget @0x82779C30`: accumulate, split the fan into its two halves, take the half
    /// with the better mean and its best ray.
    pub fn get_driving_target(&mut self) -> Vec2 {
        self.accumulate_weightings();
        let mid = FAN_STEPS / 2;
        let best_high = self.best_target_in_area(mid, FAN_STEPS - 1);
        let best_low = self.best_target_in_area(0, mid);
        let low_area = self.accumulate_in_area(best_low, mid);
        let high_area = self.accumulate_in_area(mid, best_high);
        self.target[if high_area > low_area { best_high } else { best_low }]
    }

    /// One full steering step: weightings then the driving target.
    pub fn steer(&mut self, car: &FanCar, line: &mut RacingLine, nearby: &[NearbyVehicle]) -> Vec2 {
        self.update_weightings(car, line, nearby);
        self.get_driving_target()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::data::tests::strip;
    use crate::data::AiSection;
    use crate::route::{Route, RouteNode, Status};
    use std::sync::Arc;

    fn car_at(x: f32, z: f32, speed: f32) -> FanCar {
        FanCar { position: Vec3::new(x, 0.0, z), velocity: Vec3::new(0.0, 0.0, speed), direction: Vec3::Z, right: Vec3::X }
    }

    /// A straight 10 m wide road along +Z with its racing line built from section 0.
    fn road(sections: usize) -> RacingLine {
        let data: Arc<Vec<AiSection>> = Arc::new(strip(sections, 0));
        let mut route = Route::default();
        for i in 0..sections - 1 {
            route.add_node(RouteNode { x: 0.0, y: (i + 1) as f32 * 20.0, distance_to_checkpoint: 0.0, section: i as u16, portal: if i == 0 { 0 } else { 1 } });
        }
        route.status = Status::Complete;
        route.prepare(0);
        let mut line = RacingLine::new(data);
        line.initialise(&route, 0, None);
        line.finish_hard_no_go_work();
        line
    }

    #[test]
    fn the_bias_table_matches_the_recovered_race_row() {
        assert_eq!(bias(BiasMode::Race, STEER_TO_CENTRE), 20.0);
        assert_eq!(bias(BiasMode::Race, EXIT_HNG), -300.0);
        assert_eq!(bias(BiasMode::Race, AVOID_ONCOMING_TRAFFIC), -400.0);
        assert_eq!(bias(BiasMode::Race, DRIVE_PARALLEL), -200.0);
        assert_eq!(bias(BiasMode::SlamRivals, SMASH_INTO_RIVALS), 1000.0);
        assert_eq!(bias(BiasMode::HitOncoming, AVOID_TRAFFIC), 140.0);
    }

    #[test]
    fn the_fan_narrows_and_reaches_further_with_speed() {
        let mut f = SteeringFan::new();
        f.calculate_fan_angle(0.0);
        let (slow_angle, slow_reach) = (f.fan_angle, f.look_ahead_radius);
        f.calculate_fan_angle(GUESSED_MAX_SPEED * 2.0);
        assert!((slow_angle - 1.396_263_4).abs() < 1e-5 && (slow_reach - 10.0).abs() < 1e-5);
        assert!((f.fan_angle - 0.5).abs() < 1e-5 && (f.look_ahead_radius - 25.0).abs() < 1e-5);
    }

    #[test]
    fn rays_spread_around_the_heading_with_the_middle_one_straight_on() {
        let mut f = SteeringFan::new();
        f.calculate_fan_angle(10.0);
        f.generate_fan_vectors(&car_at(0.0, 0.0, 10.0));
        let mid = f.unit_direction[8];
        assert!(mid.x.abs() < 1e-5 && (mid.y - 1.0).abs() < 1e-5);
        assert!(f.unit_direction[0].x < -0.3 && f.unit_direction[16].x > 0.3);
        assert!((f.target[8] - Vec2::new(0.0, f.look_ahead_radius)).length() < 1e-4);
        // a car heading +X: ray 8 points along +X
        let mut c = car_at(5.0, 5.0, 0.0);
        c.velocity = Vec3::new(20.0, 0.0, 0.0);
        f.generate_fan_vectors(&c);
        assert!((f.unit_direction[8] - Vec2::X).length() < 1e-4);
    }

    #[test]
    fn a_centred_car_on_a_straight_road_steers_straight() {
        let mut line = road(8);
        let mut fan = SteeringFan::new();
        let car = car_at(0.0, 5.0, 20.0);
        let mut target = Vec2::ZERO;
        for _ in 0..10 {
            target = fan.steer(&car, &mut line, &[]);
        }
        assert!(target.x.abs() < 3.0, "{target:?}");
        assert!(target.y > 5.0, "{target:?}");
        assert!(fan.speed_ratio() > 0.9, "{}", fan.speed_ratio());
    }

    #[test]
    fn a_car_off_to_the_side_steers_back_toward_the_road_centre() {
        let mut line = road(8);
        let mut fan = SteeringFan::new();
        let car = car_at(3.5, 5.0, 20.0);
        let mut target = Vec2::ZERO;
        for _ in 0..10 {
            target = fan.steer(&car, &mut line, &[]);
        }
        assert!(target.x < 3.5 - 0.5, "target {target:?} should be left of the car");
        let car = car_at(-3.5, 5.0, 20.0);
        let mut fan = SteeringFan::new();
        for _ in 0..10 {
            target = fan.steer(&car, &mut line, &[]);
        }
        assert!(target.x > -3.5 + 0.5, "target {target:?} should be right of the car");
    }

    #[test]
    fn a_stopped_car_ahead_penalises_the_rays_that_run_into_it() {
        let mut line = road(8);
        let mut fan = SteeringFan::new();
        let car = car_at(0.0, 5.0, 15.0);
        let blocker = NearbyVehicle { velocity: Vec2::ZERO, centre: Vec2::new(0.0, 25.0), kind: NearbyKind::Traffic };
        for _ in 0..10 {
            fan.update_weightings(&car, &mut line, &[blocker]);
        }
        let row = fan.weighting[AVOID_TRAFFIC];
        assert!(row[8] > 0.2, "centre ray {:?}", row);
        assert!(row[8] > row[0] && row[8] > row[16]);
        // and the cumulative score now prefers a ray away from the blocker
        let target = fan.get_driving_target();
        assert!(target.x.abs() > 0.3 || fan.best_index() != 8, "{target:?} best {}", fan.best_index());
    }

    #[test]
    fn a_vehicle_about_to_be_hit_reports_the_impact_distance() {
        let mut line = road(8);
        let mut fan = SteeringFan::new();
        let car = car_at(0.0, 5.0, 15.0);
        let blocker = NearbyVehicle { velocity: Vec2::ZERO, centre: Vec2::new(0.0, 8.5), kind: NearbyKind::Traffic };
        fan.update_weightings(&car, &mut line, &[blocker]);
        assert!((line.immediate_distance_to_traffic_impact - 3.5).abs() < 0.01, "{}", line.immediate_distance_to_traffic_impact);
        assert!(line.immediate_approach_speed_of_traffic_ahead > 10.0);
        // no traffic reports the 100 m default
        fan.update_weightings(&car, &mut line, &[]);
        assert_eq!(line.immediate_distance_to_traffic_impact, 100.0);
    }

    #[test]
    fn oncoming_traffic_lands_in_its_own_row() {
        let mut line = road(8);
        let mut fan = SteeringFan::new();
        let car = car_at(0.0, 5.0, 15.0);
        let oncoming = NearbyVehicle { velocity: Vec2::new(0.0, -15.0), centre: Vec2::new(0.0, 35.0), kind: NearbyKind::Traffic };
        for _ in 0..10 {
            fan.update_weightings(&car, &mut line, &[oncoming]);
        }
        assert!(fan.weighting[AVOID_ONCOMING_TRAFFIC][8] > 0.1);
        assert!(fan.weighting[AVOID_TRAFFIC][8] < 1e-3);
    }

    #[test]
    fn rays_that_leave_the_road_score_against_the_hard_no_go_rows() {
        let mut line = road(8);
        let mut fan = SteeringFan::new();
        // near the left edge heading left: the left-most rays end off the road
        let mut car = car_at(-4.0, 30.0, 10.0);
        car.velocity = Vec3::new(-3.0, 0.0, 9.0);
        fan.update_weightings(&car, &mut line, &[]);
        // hugging the left wall: the left and middle rays end off the road, the right-hand ones end inside it
        assert_eq!(fan.weighting[EXIT_HNG][0], 1.0);
        assert_eq!(fan.weighting[EXIT_HNG][8], 1.0);
        assert_eq!(fan.weighting[EXIT_HNG][14], 0.0);
        assert!(fan.weighting[AVOID_HNG][14] > 0.0 && fan.weighting[AVOID_HNG][0] == 0.0);
        // and a ray that would cross the far wall within range is penalised by the edge row
        assert!(fan.weighting[AVOID_EDGES][15] > 0.0, "{:?}", fan.weighting[AVOID_EDGES]);
        // the cumulative decision therefore leans right
        fan.accumulate_weightings();
        assert!(fan.best_index() >= 13, "best {}", fan.best_index());
    }

    #[test]
    fn edge_intersection_geometry() {
        let edge = [Vec2::new(-5.0, 20.0), Vec2::new(5.0, 20.0)];
        // a ray from the origin to (0, 10) crosses the edge at 20 m, beyond its target
        assert!((SteeringFan::fan_intersects_edge(&edge, 0, Vec2::ZERO, Vec2::new(0.0, 10.0)) - 20.0).abs() < 1e-4);
        // one that stops short of the edge's reach is a miss when the edge is before the target
        assert_eq!(SteeringFan::fan_intersects_edge(&edge, 0, Vec2::ZERO, Vec2::new(0.0, 30.0)), -1.0);
        // parallel
        assert_eq!(SteeringFan::fan_intersects_edge(&edge, 0, Vec2::new(0.0, 5.0), Vec2::new(10.0, 5.0)), -1.0);
    }

    #[test]
    fn the_cumulative_weights_ease_halfway_and_the_best_half_wins() {
        let mut f = SteeringFan::new();
        f.weighting[STEER_TO_CENTRE] = [0.0; FAN_STEPS];
        f.weighting[STEER_TO_CENTRE][12] = 1.0;
        f.accumulate_weightings();
        assert!((f.cumulative_weighting[12] - 10.0).abs() < 1e-4);
        f.accumulate_weightings();
        assert!((f.cumulative_weighting[12] - 15.0).abs() < 1e-4);
        assert_eq!(f.best_index(), 12);
        f.calculate_fan_angle(10.0);
        f.generate_fan_vectors(&car_at(0.0, 0.0, 10.0));
        assert_eq!(f.get_driving_target(), f.target[12]);
        // a flat fan resolves to ray 0
        let mut flat = SteeringFan::new();
        flat.calculate_fan_angle(10.0);
        flat.generate_fan_vectors(&car_at(0.0, 0.0, 10.0));
        assert_eq!(flat.get_driving_target(), flat.target[0]);
    }

    #[test]
    fn useful_direction_prefers_velocity_then_facing() {
        let mut c = car_at(0.0, 0.0, 15.0);
        assert!((c.useful_direction() - Vec3::Z).length() < 1e-5);
        c.velocity = Vec3::new(2.0, 0.0, 0.0);
        c.direction = Vec3::new(1.0, 0.0, 0.0);
        assert_eq!(c.useful_direction(), Vec3::X);
        c.direction = Vec3::new(0.0, 1.0, 0.0);
        c.right = Vec3::X;
        assert!((c.useful_direction().length() - 1.0).abs() < 1e-5);
    }

    #[test]
    fn the_smash_contributors_aim_the_fan_at_the_victim_and_zero_when_none() {
        let mut f = SteeringFan::new();
        let car = car_at(0.0, 0.0, 20.0);
        f.calculate_fan_angle(car.speed());
        f.generate_fan_vectors(&car);
        // a player 8 m ahead and 5 m to the right
        let player = NearbyVehicle { velocity: Vec2::new(0.0, 20.0), centre: Vec2::new(5.0, 8.0), kind: NearbyKind::Player };
        f.include_smash_into_player(&car, &[player]);
        let row = f.weighting[SMASH_INTO_PLAYER];
        let best = (0..FAN_STEPS).max_by(|&a, &b| row[a].total_cmp(&row[b])).unwrap();
        let to_player = (player.centre - Vec2::new(0.0, 0.0)).normalize();
        assert!(f.unit_direction[best].dot(to_player) > 0.97, "ray {best}");
        assert!(row.iter().all(|w| (0.0..=1.0).contains(w)));
        // too far (beyond 20 m) or behind the 4.5 m window: nothing
        let far = NearbyVehicle { centre: Vec2::new(0.0, 40.0), ..player };
        f.include_smash_into_player(&car, &[far]);
        assert!(f.weighting[SMASH_INTO_PLAYER].iter().all(|&w| w == 0.0));
        f.include_smash_into_player(&car, &[]);
        assert!(f.weighting[SMASH_INTO_PLAYER].iter().all(|&w| w == 0.0));
        // a rival almost alongside (within 4.5 m along the heading) that we are closing on is a smash
        // target; one we are not catching is skipped; one 10 m ahead is outside the window
        let rival = NearbyVehicle { velocity: Vec2::new(0.0, 10.0), centre: Vec2::new(2.0, 3.0), kind: NearbyKind::Ai };
        f.include_smash_into_nearby_ai(&car, &[rival]);
        assert!(f.weighting[SMASH_INTO_RIVALS].iter().any(|&w| w > 0.0));
        let slower_gap = NearbyVehicle { velocity: Vec2::new(0.0, 19.0), ..rival };
        f.include_smash_into_nearby_ai(&car, &[slower_gap]);
        assert!(f.weighting[SMASH_INTO_RIVALS].iter().all(|&w| w == 0.0));
        let too_far_ahead = NearbyVehicle { centre: Vec2::new(0.0, 10.0), ..rival };
        f.include_smash_into_nearby_ai(&car, &[too_far_ahead]);
        assert!(f.weighting[SMASH_INTO_RIVALS].iter().all(|&w| w == 0.0));
    }

    #[test]
    fn drift_contributors_track_the_line_direction_and_location_ahead() {
        let mut f = SteeringFan::new();
        let mut line = road(8);
        let car = car_at(0.0, 0.0, 30.0);
        f.calculate_fan_angle(car.speed());
        f.generate_fan_vectors(&car);
        // no mode's bias row has a drift column, so `cache_point_ahead` leaves the point unknown
        f.cache_point_ahead(&mut line);
        assert!(!f.point_ahead_known);
        // the 40 m point `cache_point_ahead` would cache if a drift row had a bias
        let (position, direction) = line.point_far_ahead(40.0, f.fan_origin_2d).expect("the line is known 40 m ahead");
        assert!(position.y > 30.0 && position.y <= 40.0 && position.x.abs() < 0.5, "{position:?}");
        f.point_ahead_known = true;
        f.centre_far_ahead = position;
        f.centre_ahead_far_ahead = position + direction;
        f.include_drift_direction_tracking(&line);
        f.include_drift_location_tracking(&line);
        for row in [DRIFT_FINAL_DIRECTION, DRIFT_FINAL_LOCATION] {
            let w = f.weighting[row];
            let best = (0..FAN_STEPS).max_by(|&a, &b| w[a].total_cmp(&w[b])).unwrap();
            assert!(f.unit_direction[best].dot(Vec2::Y) > 0.95, "row {row} peaks at ray {best}");
            assert!(w.iter().all(|x| (0.0..=1.0).contains(x)));
        }
    }

    #[test]
    fn drive_close_prefers_rays_that_pass_the_player_at_the_close_separation() {
        let mut f = SteeringFan::new();
        let mut line = road(8);
        let car = car_at(0.0, 0.0, 30.0);
        f.calculate_fan_angle(car.speed());
        f.generate_fan_vectors(&car);
        let player = NearbyVehicle { velocity: Vec2::new(0.0, 20.0), centre: Vec2::new(3.0, 10.0), kind: NearbyKind::Player };
        f.include_drive_close_to_player(&mut line, &car, &[player]);
        assert_eq!(line.immediate_distance_to_traffic_impact, 100.0);
        let row = f.weighting[DRIVE_CLOSE_TO_PLAYER];
        assert!(row.iter().all(|w| (-1.0..=1.0).contains(w)));
        assert!(row.iter().any(|&w| w != 0.0));
        // a stationary player (zero velocity) gives no contribution
        let still = NearbyVehicle { velocity: Vec2::ZERO, ..player };
        f.include_drive_close_to_player(&mut line, &car, &[still]);
        assert!(f.weighting[DRIVE_CLOSE_TO_PLAYER].iter().all(|&w| w == 0.0));
    }
}
