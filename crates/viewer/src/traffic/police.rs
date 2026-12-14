//! Police cars as traffic actors. A police unit is an ordinary `Actor` with role `Opponent` and its
//! own faithful physics car (`rival_car`), so it is drawn, dented, collided with the player and
//! traffic, damaged, crashed and credited for takedowns by exactly the code the race rivals use.
//! What differs is who drives it: not the race balancer but `bp_police`, whose `UnitOrder`s arrive
//! through [`Preview::set_police_order`] and are turned into controls here, with the retail
//! `bp_ai::driver::AiDriver` following an A* route over the AI sections (AI.DAT, or the sections
//! `bp_police::road_build` makes from an authored network) or, close in, direct pursuit steering.
use super::*;
use bp_ai::astar::{DistanceFunction, Quality};
use bp_ai::driver::{AiDriver, Behaviour, Controls};
use std::sync::Arc;

/// HOST VALUE: re-plan a unit's route when its order target moved this far from the planned one.
const REPLAN_DISTANCE: f32 = 25.0;
/// HOST VALUE: and at most this often while the target keeps moving.
const REPLAN_INTERVAL: f32 = 0.75;
/// HOST VALUE: within this ground distance of the target (or with `direct`) the car steers straight at it.
const DIRECT_RANGE: f32 = 30.0;
/// HOST VALUE: a route node counts as passed within this distance.
const NODE_REACHED: f32 = 18.0;
/// HOST VALUE: speed under which an asked-to-move unit counts as stuck (m/s).
const STUCK_SPEED: f32 = 1.0;
/// HOST VALUE: a unit asked to move and throttling, under this speed (m/s), is blocked (wall, stalled car).
const BLOCKED_SPEED: f32 = 1.5;
/// HOST VALUE: a unit within this ground distance (m) of its order target is pinning it, never blocked.
const PINNED_RANGE: f32 = 8.0;
/// HOST VALUE: and blocked this long (s) it backs out.
const BLOCKED_TIME: f32 = 0.8;
/// HOST VALUE: a reverse-out lasts at least this long (s), and until it has backed this far (m)...
const REVERSE_TIME: f32 = 1.5;
const REVERSE_DISTANCE: f32 = 5.0;
/// HOST VALUE: ...but never longer than this (s).
const REVERSE_MAX_TIME: f32 = 2.5;
/// HOST VALUE: then drive forward with full lock toward the target for this long (s) before the route resumes.
const FORWARD_TIME: f32 = 1.0;

/// HOST VALUES (lane patrol, DESIGN after MW's patrol cars, which cruise with the traffic): a patrolling unit joins
/// a traffic lane running its way within this distance (m)...
const LANE_JOIN_RANGE: f32 = 15.0;
/// ...and follows a lane probe kept this far ahead of it (m, at least; more at speed, `LANE_LEAD_TIME` s)...
const LANE_LEAD: f32 = 9.0;
const LANE_LEAD_TIME: f32 = 0.7;
/// ...leaving the lane when the probe is this far off (m: knocked aside, spun) and trying again after this long (s).
const LANE_LOST: f32 = 35.0;
const LANE_RETRY: f32 = 2.0;
/// HOST VALUES: a car this close beside the lane line (m) ahead of a lane-patrolling unit is queued behind, stopping
/// this far short of it (m).
const LANE_CORRIDOR: f32 = 2.2;
const QUEUE_GAP: f32 = 7.0;

/// The traffic lane nearest `pos` within `max` m whose direction of travel is within ~45 deg of `forward` and whose
/// hull is streamed in (`active`): (lane, parameter).
pub(crate) fn lane_along(
    data: &TrafficData,
    active: &[u16],
    pos: Vec3,
    forward: Vec3,
    max: f32,
) -> Option<(LaneId, f32)> {
    let heading = glam::Vec2::new(forward.x, forward.z).normalize_or_zero();
    let mut best = None;
    let mut min = max * max;
    for &hi in active {
        let Some(h) = data.hulls.get(hi as usize) else {
            continue;
        };
        for (si, s) in h.sections.iter().enumerate() {
            for i in 0..s.segments() {
                let a = h.rungs[s.rung_offset + i].centre();
                let b = h.rungs[s.rung_offset + i + 1].centre();
                let d = b - a;
                if d.length_squared() < 1e-4
                    || glam::Vec2::new(d.x, d.z).normalize_or_zero().dot(heading) < 0.7
                {
                    continue;
                }
                let fraction = ((pos - a).dot(d) / d.length_squared()).clamp(0.001, 0.999);
                let ds = pos.distance_squared(a + d * fraction);
                if ds < min {
                    min = ds;
                    best = Some((
                        LaneId {
                            hull: hi,
                            section: si as u8,
                        },
                        i as f32 + fraction,
                    ));
                }
            }
        }
    }
    best
}

/// The AI road sections police route over.
#[derive(Clone)]
pub(crate) struct PoliceRoads {
    pub sections: Arc<Vec<bp_ai::AiSection>>,
    pub lookup: Arc<bp_ai::SectionLookup>,
}

/// One live police unit's host state, by actor slot.
#[derive(Clone)]
pub(crate) struct PoliceSlot {
    pub unit: u32,
    pub order: bp_police::UnitOrder,
    pub in_roadblock: bool,
    pub stuck_time: f32,
    /// The unit crashed out (a takedown): it no longer drives and is reported wrecked.
    pub wrecked: bool,
    plan: Option<PolicePlan>,
    /// Seconds the unit has been asked to move, throttling, and not moving (see `BLOCKED_TIME`).
    blocked_time: f32,
    /// Reverse-outs started since the unit last moved freely; odd attempts swing the nose toward the target.
    attempts: u32,
    escape: Escape,
    /// Patrolling with the traffic: the actor's lane probe runs ahead in a lane and the car follows it.
    pub lane_follow: bool,
    /// A heavy support SUV (MW `copsuv` / `copsuvl`): heavier against the player.
    pub heavy: bool,
    /// How far (m) the probe is ahead of the car, so the traffic behind queues on the car, not the probe.
    pub lane_lead: f32,
    lane_retry_at: f32,
}

/// The host's reverse-out manoeuvre for a blocked unit.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Escape {
    None,
    /// Backing up since `started` from `origin`; `side` is the nose's swing (+1 counter-clockwise).
    Reverse {
        started: f32,
        origin: Vec3,
        side: f32,
    },
    /// Driving forward with full lock toward the target until clock `until`.
    Forward {
        until: f32,
    },
}

#[derive(Clone)]
struct PolicePlan {
    route: bp_ai::route::Route,
    driver: AiDriver,
    target: Vec3,
    planned_at: f32,
    next: usize,
}

/// What the police host reads back about a unit each tick.
#[derive(Debug, Clone, Copy)]
#[allow(dead_code)]
pub struct PoliceView {
    pub unit: u32,
    pub slot: usize,
    pub entity: bp_runtime::EntityId,
    pub position: Vec3,
    pub velocity: Vec3,
    pub forward: Vec3,
    pub speed: f32,
    pub crashing: bool,
    pub wrecked: bool,
    pub stuck_time: f32,
    pub lights: bool,
    pub in_roadblock: bool,
    pub section: Option<u16>,
    /// Damage taken so far (0..1 of the wreck threshold, `DamageState`).
    pub damage: f32,
}

/// Ground-plane signed angle from `forward` to `to` (positive = `to` counter-clockwise in (x, z)), the sign
/// `bp_ai::driver::Controls::steering` and the sim's steering share (see the rival controls in `step_fixed`).
fn signed_angle(forward: Vec3, to: Vec3) -> f32 {
    let (f, t) = (
        glam::Vec2::new(forward.x, forward.z),
        glam::Vec2::new(to.x, to.z),
    );
    f.perp_dot(t).atan2(f.dot(t))
}

/// Direct pursuit steering at a point: steer toward it, throttle/brake to the asked speed, and turn
/// around (full lock, handbrake at speed) when it is behind.
fn direct_controls(here: Vec3, forward: Vec3, speed: f32, target: Vec3, desired: f32) -> Controls {
    let to = target - here;
    let angle = signed_angle(forward, to);
    let behind = angle.abs() > 2.0;
    let steering = (angle / 0.5).clamp(-1.0, 1.0);
    // slow for the turn: the sharper the angle the lower the speed asked (HOST VALUE)
    let turn_limit = if angle.abs() > 0.6 {
        12.0 + 20.0 * (1.0 - (angle.abs() - 0.6) / 1.0).clamp(0.0, 1.0)
    } else {
        f32::MAX
    };
    let want = desired.min(turn_limit);
    let error = want - speed;
    let (accelerator, brake) = if want < 0.5 {
        // asked to stop (queued behind a car): no creeping forward into it
        (
            0.0,
            if speed > 0.5 {
                (speed * 0.15).clamp(0.3, 1.0)
            } else {
                0.3
            },
        )
    } else if error > 0.0 {
        ((error * 0.25 + 0.35).clamp(0.0, 1.0), 0.0)
    } else if error < -3.0 {
        (0.0, (-error * 0.12).clamp(0.0, 1.0))
    } else {
        (0.2, 0.0)
    };
    Controls {
        steering,
        accelerator,
        brake,
        hand_brake: if behind && speed > 10.0 { 1.0 } else { 0.0 },
        boost: false,
    }
}

/// DESIGN: roll-rate damping per second (grounded) and in the air.
const ROLL_DAMPING: f32 = 6.0;
const ROLL_DAMPING_AIR: f32 = 2.0;
/// DESIGN: pitch-rate damping per second while grounded (kerb strikes kick the nose up).
const PITCH_DAMPING: f32 = 3.0;
/// DESIGN: past this roll (sine of the angle, ~15 deg) the car is turned back upright at up to this rate (rad/s^2).
const ROLL_LIMIT: f32 = 0.26;
const RIGHTING: f32 = 14.0;

/// DESIGN (an assist, not from the games): keep a driven police car on its wheels. A kerb struck at speed or a
/// side-swipe rolls a car whose centre of mass is high above the contact; the cop's roll (and, on the ground, pitch)
/// rate is damped and a roll past ~15 deg is turned back toward upright. Yaw is untouched, so steering, spins and
/// PIT-style hits still play out; a crashed (taken-down) cop is not assisted.
pub(crate) fn keep_upright(body: &mut vehicle_sim::body::Body, grounded: bool, dt: f32) {
    let forward = body.rot.z_axis;
    let side = body.rot.x_axis;
    let up = body.rot.y_axis;
    let roll_rate = body.ang.dot(forward);
    let keep = (-(if grounded {
        ROLL_DAMPING
    } else {
        ROLL_DAMPING_AIR
    }) * dt)
        .exp();
    body.ang -= forward * roll_rate * (1.0 - keep);
    if grounded {
        let pitch_rate = body.ang.dot(side);
        body.ang -= side * pitch_rate * (1.0 - (-PITCH_DAMPING * dt).exp());
    }
    // rotating `up` about `up x Y` moves it toward Y; only its roll part is applied (pitch follows slopes)
    let roll = forward.dot(up.cross(Vec3::Y));
    if roll.abs() > ROLL_LIMIT || up.y < 0.0 {
        let excess = if up.y < 0.0 {
            1.0
        } else {
            (roll.abs() - ROLL_LIMIT) / (1.0 - ROLL_LIMIT)
        };
        let sign = if roll.abs() > 1e-3 {
            roll.signum()
        } else {
            1.0
        };
        body.ang += forward * sign * RIGHTING * excess.clamp(0.0, 1.0).max(0.25) * dt;
    }
}

/// DESIGN (the user found the cops easy to outrun): MW's pursuit cops plan a catch-up speed above the perp's
/// (`AIActionRace::GetPotentialSpeed`), but here they are physics cars and cannot reach it once the player is faster
/// than the car. A pursuing unit (lights on) at least `ASSIST_RANGE` m behind the player, on its wheels, with its foot
/// down and slower than the speed its order asks for, is pushed toward that speed at up to `ASSIST_ACCEL` m/s^2. The
/// order's speed is already capped by the bends ahead (`bp_police::trail`), so this does not carry cops into corners.
const ASSIST_ACCEL: f32 = 9.0;
const ASSIST_RANGE: f32 = 25.0;

pub(crate) fn catch_up_assist(
    body: &mut vehicle_sim::body::Body,
    order: &bp_police::UnitOrder,
    controls: &Controls,
    grounded: bool,
    player: Vec3,
    dt: f32,
) {
    if !order.lights
        || order.hold
        || !grounded
        || controls.accelerator < 0.5
        || controls.brake > 0.0
    {
        return;
    }
    let to_player = player - body.pos;
    let forward = Vec3::new(body.rot.z_axis.x, 0.0, body.rot.z_axis.z).normalize_or_zero();
    if to_player.length() < ASSIST_RANGE || to_player.dot(forward) < 0.0 {
        return;
    }
    let speed = body.lin.dot(forward);
    let short = order.desired_speed - speed;
    if speed < 5.0 || short <= 0.0 {
        return;
    }
    body.lin += forward * short.min(ASSIST_ACCEL * dt);
}

impl PoliceSlot {
    fn new(unit: u32, in_roadblock: bool) -> Self {
        Self {
            unit,
            order: bp_police::UnitOrder::default(),
            in_roadblock,
            stuck_time: 0.0,
            wrecked: false,
            plan: None,
            blocked_time: 0.0,
            attempts: 0,
            escape: Escape::None,
            lane_follow: false,
            heavy: false,
            lane_lead: 0.0,
            lane_retry_at: 0.0,
        }
    }

    /// A patrol with its lights off drives with the traffic.
    fn wants_lane(&self) -> bool {
        self.order.goal == bp_police::Goal::Patrol
            && self.order.desired_speed > 0.0
            && !self.order.lights
            && !self.order.hold
            && !self.wrecked
            && self.escape == Escape::None
    }

    /// Patrol with the traffic: keep `probe` (the actor's lane probe, stepped like a traffic car's, so it takes the
    /// lanes and junctions traffic takes and queues behind it) a short lead ahead and drive the car after it, queueing
    /// behind any car between the two. Returns the order to drive this tick (None: not lane-following; the unit's own
    /// order stands).
    #[allow(clippy::too_many_arguments)]
    pub(super) fn lane_order(
        &mut self,
        data: &TrafficData,
        active: &[u16],
        probe: &mut LaneProbe,
        decision: bp_traffic::avoidance::Decision,
        clock: f32,
        dt: f32,
        here: Vec3,
        velocity: Vec3,
        forward: Vec3,
        nearby: &[bp_ai::steering_fan::NearbyVehicle],
    ) -> Option<bp_police::UnitOrder> {
        if !self.wants_lane() || clock < self.lane_retry_at {
            self.lane_follow = false;
            return None;
        }
        let speed = velocity.dot(forward).max(0.0);
        if !self.lane_follow {
            let (lane, parameter) = lane_along(data, active, here, forward, LANE_JOIN_RANGE)?;
            let mut joined = LaneProbe::new(data, lane, parameter, probe.vehicle.geometry).ok()?;
            joined.speed_state = probe.speed_state;
            joined.speed_state.current = speed;
            joined.transitions = probe.transitions;
            joined.travelled = probe.travelled;
            *probe = joined;
            self.lane_follow = true;
            tracing::debug!(
                "police: unit {} patrols with the traffic from lane {lane:?}",
                self.unit
            );
        }
        let lead = LANE_LEAD.max(speed * LANE_LEAD_TIME);
        let lane_speed = data.lane(probe.lane).map_or(10.0, |(_, s)| s.speed);
        let ahead = |p: &LaneProbe| {
            let g = p.vehicle.matrix.w_axis.truncate();
            (g, (g - here).dot(forward))
        };
        let (_, gap) = ahead(probe);
        // the probe waits for the car when it is more than the lead ahead
        probe.speed_override = Some((speed + (lead - gap) * 0.5 + 2.0).clamp(0.0, lane_speed));
        let stepped = probe.step_live(data, dt, decision, active);
        let (ghost, gap) = ahead(probe);
        let lost =
            stepped.is_err() || probe.ended || ghost.distance(here) > LANE_LOST || gap < -3.0;
        if lost {
            probe.ended = false;
            self.lane_follow = false;
            self.lane_retry_at = clock + LANE_RETRY;
            return None;
        }
        self.lane_lead = gap.max(0.0);
        let mut desired =
            (probe.speed_state.current + (gap - lead) * 0.5).clamp(0.0, lane_speed + 5.0);
        // queue behind whatever is between the car and its probe (the probe's own traffic decision sees past it)
        let (here2, fwd2) = (
            glam::Vec2::new(here.x, here.z),
            glam::Vec2::new(forward.x, forward.z).normalize_or_zero(),
        );
        let right2 = glam::Vec2::new(-fwd2.y, fwd2.x);
        for v in nearby {
            let rel = v.centre - here2;
            let (along, side) = (rel.dot(fwd2), rel.dot(right2));
            if along > 0.0 && along < gap + 10.0 && side.abs() < LANE_CORRIDOR {
                desired =
                    desired.min(v.velocity.dot(fwd2).max(0.0) + (along - QUEUE_GAP).max(0.0) * 0.6);
            }
        }
        Some(bp_police::UnitOrder {
            target: ghost,
            desired_speed: desired,
            direct: true,
            aggression: 0.0,
            ..self.order
        })
    }

    /// This tick's controls for the unit (None: nothing to do, the car coasts to a stop).
    #[allow(clippy::too_many_arguments)]
    pub(super) fn controls(
        &mut self,
        roads: Option<&PoliceRoads>,
        clock: f32,
        dt: f32,
        here: Vec3,
        velocity: Vec3,
        forward: Vec3,
        right: Vec3,
        crashing: bool,
        in_air: bool,
        nearby: &[bp_ai::steering_fan::NearbyVehicle],
    ) -> Option<Controls> {
        let order = self.order;
        let speed = velocity.dot(forward);
        let moving_wanted = !order.hold && order.desired_speed > 3.0;
        self.stuck_time = if moving_wanted && speed.abs() < STUCK_SPEED && !crashing {
            self.stuck_time + dt
        } else {
            0.0
        };
        if crashing || self.wrecked {
            self.escape = Escape::None;
            self.blocked_time = 0.0;
            return None;
        }
        // the host's reverse-out manoeuvre takes priority over the order (a RECOVER hold included)
        if let Some(c) = self.escape_controls(clock, here, forward, order.target) {
            // backing out counts as recovering: the bp_police RECOVER goal must not start while it runs
            self.stuck_time = 0.0;
            return Some(c);
        }
        if order.hold {
            self.plan = None;
            self.blocked_time = 0.0;
            return Some(Controls {
                steering: 0.0,
                accelerator: 0.0,
                brake: 1.0,
                hand_brake: if speed.abs() < 2.0 { 1.0 } else { 0.0 },
                boost: false,
            });
        }
        let mut c = self.drive(
            roads, clock, dt, here, velocity, forward, right, crashing, in_air, nearby,
        );
        // catch-up boost along the player's line (set by the host's tailing, DESIGN)
        c.boost = order.boost && c.accelerator > 0.5;
        // blocked: asked to move, throttling, and going nowhere (a wall, a stalled car). A unit pressed against
        // its target (pinning the perp for a bust, pushing a box-in slot) is doing its job, not blocked.
        let at_target = glam::Vec2::new(order.target.x - here.x, order.target.z - here.z).length()
            < PINNED_RANGE;
        let blocked =
            moving_wanted && !at_target && speed.abs() < BLOCKED_SPEED && c.accelerator > 0.1;
        self.blocked_time = if blocked { self.blocked_time + dt } else { 0.0 };
        if speed.abs() > 3.0 {
            self.attempts = 0;
        }
        if self.blocked_time >= BLOCKED_TIME {
            self.blocked_time = 0.0;
            self.attempts += 1;
            // the nose swings toward the target while backing; every second failure takes the other side
            let toward = if signed_angle(forward, order.target - here) >= 0.0 {
                1.0
            } else {
                -1.0
            };
            let side = if self.attempts % 2 == 1 {
                toward
            } else {
                -toward
            };
            tracing::debug!(
                "police: unit {} blocked at {here:.0?}, reversing out (attempt {}, side {side})",
                self.unit,
                self.attempts
            );
            self.escape = Escape::Reverse {
                started: clock,
                origin: here,
                side,
            };
            self.plan = None;
            self.stuck_time = 0.0;
            return Some(reverse_controls(side));
        }
        Some(c)
    }

    /// The reverse-out manoeuvre in progress: back up with the nose swinging toward the target, then
    /// drive forward with full lock toward it. None when no manoeuvre is running.
    fn escape_controls(
        &mut self,
        clock: f32,
        here: Vec3,
        forward: Vec3,
        target: Vec3,
    ) -> Option<Controls> {
        if let Escape::Reverse {
            started,
            origin,
            side,
        } = self.escape
        {
            let elapsed = clock - started;
            let backed = glam::Vec2::new(here.x - origin.x, here.z - origin.z).length();
            if elapsed < REVERSE_TIME || (backed < REVERSE_DISTANCE && elapsed < REVERSE_MAX_TIME) {
                return Some(reverse_controls(side));
            }
            // the route is stale from the new position: replan after the forward escape
            self.escape = Escape::Forward {
                until: clock + FORWARD_TIME,
            };
            self.plan = None;
        }
        if let Escape::Forward { until } = self.escape {
            if clock < until {
                let side = if signed_angle(forward, target - here) >= 0.0 {
                    1.0
                } else {
                    -1.0
                };
                // throttle only: in reverse gear the sim swaps the pedals (brake would keep backing up), and gas
                // above the brake-lock threshold is what selects first gear again (engine.rs gear state machine)
                return Some(Controls {
                    steering: side,
                    accelerator: 0.7,
                    brake: 0.0,
                    hand_brake: 0.0,
                    boost: false,
                });
            }
            self.escape = Escape::None;
        }
        None
    }

    /// The unit's driving this tick: direct pursuit steering, or the A* route followed by the retail driver.
    #[allow(clippy::too_many_arguments)]
    fn drive(
        &mut self,
        roads: Option<&PoliceRoads>,
        clock: f32,
        dt: f32,
        here: Vec3,
        velocity: Vec3,
        forward: Vec3,
        right: Vec3,
        crashing: bool,
        in_air: bool,
        nearby: &[bp_ai::steering_fan::NearbyVehicle],
    ) -> Controls {
        let order = self.order;
        let speed = velocity.dot(forward);
        let target = Vec3::new(order.target.x, here.y, order.target.z);
        let ground_distance = glam::Vec2::new(here.x - target.x, here.z - target.z).length();
        if order.direct
            || ground_distance < DIRECT_RANGE
            || roads.is_none_or(|r| r.sections.is_empty())
        {
            return direct_controls(here, forward, speed, target, order.desired_speed);
        }
        let roads = roads.unwrap();
        let stale = self.plan.as_ref().is_none_or(|p| {
            let moved = p.target.distance(target);
            moved > REPLAN_DISTANCE * 2.0
                || (moved > REPLAN_DISTANCE && clock - p.planned_at > REPLAN_INTERVAL)
                || p.next + 1 >= p.route.node_count()
        });
        if stale {
            let route = bp_ai::router::find_route_between(
                &roads.sections,
                &roads.lookup,
                here,
                target,
                Quality::Low,
                DistanceFunction::from_index(0),
                &[],
            );
            self.plan = route.filter(|r| r.node_count() >= 2).map(|route| {
                let mut driver = AiDriver::with_centre_line_ahead(roads.sections.clone(), 0.99);
                driver.allow_drift = false;
                driver.set_behaviour(Behaviour::Cruising);
                PolicePlan {
                    route,
                    driver,
                    target,
                    planned_at: clock,
                    next: 0,
                }
            });
        }
        let Some(plan) = self.plan.as_mut() else {
            // no road route (A* open-set limit, off the network): steer at the target
            return direct_controls(here, forward, speed, target, order.desired_speed);
        };
        let here2 = glam::Vec2::new(here.x, here.z);
        let best = roads.lookup.nearest(here);
        // AICar::MoveToSectionOnRoute-style: the route node, from 4 behind to 32 ahead, on the car's section
        let last = (plan.next + 32).min(plan.route.node_count().saturating_sub(1));
        match best.and_then(|b| {
            (plan.next.saturating_sub(4)..=last)
                .find(|&k| plan.route.node(k).is_some_and(|n| n.section == b))
        }) {
            Some(k) => plan.next = k,
            None => {
                while plan.next + 1 < plan.route.node_count()
                    && plan
                        .route
                        .node(plan.next)
                        .is_some_and(|n| here2.distance(n.position()) < NODE_REACHED)
                {
                    plan.next += 1;
                }
            }
        }
        if plan.driver.behaviour == Behaviour::StartLine {
            plan.driver.set_behaviour(Behaviour::Cruising);
        }
        let input = bp_ai::driver::DriverInput {
            dt,
            car: bp_ai::steering_fan::FanCar {
                position: here,
                velocity,
                direction: forward,
                right,
            },
            speed,
            crashing,
            in_air,
            route: &plan.route,
            next_route_node: plan.next,
            best_section: best,
            desired_speed: order.desired_speed,
            race_timer: clock,
            nearby,
            schedule_offset: 0.0,
            distance_ahead_of_player: 0.0,
            opponent_index: self.unit as i32,
            relative_location: 2,
            aggression: None,
            is_drifting: false,
        };
        let mut c = plan.driver.update(&input);
        // the driver only knows the road; the order's aggression lets a cop keep its foot down into contact
        if order.aggression > 0.7 && c.brake > 0.0 && ground_distance < 60.0 {
            c.brake *= 1.0 - order.aggression;
            c.accelerator = c.accelerator.max(order.aggression * 0.8);
        }
        c
    }
}

/// Back up with the nose swinging toward `side` (+1 counter-clockwise, the `signed_angle` sign). Steering
/// is negated while reversing (the sim and `AiDriver::update_steering_angle` flip it when speed < 0).
fn reverse_controls(side: f32) -> Controls {
    Controls {
        steering: -side,
        accelerator: 0.0,
        brake: 1.0,
        hand_brake: 0.0,
        boost: false,
    }
}

/// `bp_vehicle::decode_id` in reverse: a vehicle name ("PUSCPI3") to its 64-bit id.
pub fn encode_vehicle_id(name: &str) -> Option<u64> {
    let chars: Vec<u8> = name.bytes().collect();
    if chars.is_empty() || chars.len() > 8 {
        return None;
    }
    let mut v: u64 = 0;
    for k in (0..12).rev() {
        let digit = if (4..=11).contains(&k) {
            match chars.get(11 - k) {
                Some(c @ b'0'..=b'9') => (c - b'0' + 3) as u64,
                Some(c @ b'A'..=b'Z') => (c - b'A' + 13) as u64,
                Some(_) => return None,
                None => 0,
            }
        } else {
            0
        };
        v = v * 40 + digit;
    }
    Some(v)
}

/// DESIGN (the user asked for faster, grippier cops; the factors are MW's own pursuit multipliers applied to the car
/// rather than to MW's speed planner): MW scales a pursuing cop's planned acceleration by 1.5 and its top speed by 1.2
/// (`AIActionRace::GetPotentialAcceleration` / `GetPotentialSpeed`, `GetIsAJerk`), gives it unlimited NOS, and helps
/// its rear grip when it oversteers (`SuspensionSimple`, `Tweak_OverSteerGripCorrection` 0.15). MW also caps the chase
/// at the cop class's `MAXIMUM_AI_SPEED` (200 km/h in the retail data), which would leave the cops far behind Burnout
/// speeds, so that cap is not used.
pub(crate) fn pursuit_spec(car: &mut vehicle_sim::car::Car) {
    const ACCELERATION: f32 = 1.5;
    const TOP_SPEED: f32 = 1.2;
    const GRIP: f32 = 1.15;
    const DOWN_FORCE: f32 = 1.5;
    car.engine.attribs.max_torque *= ACCELERATION;
    car.attribs.max_speed_mph *= TOP_SPEED;
    car.attribs.down_force *= DOWN_FORCE;
    if let Some((p, _)) = car.boost.as_mut() {
        p.max_speed_mph *= TOP_SPEED;
        p.acceleration *= ACCELERATION;
    }
    for t in [&mut car.front_tyre, &mut car.rear_tyre] {
        t.static_mu *= GRIP;
        t.dynamic_mu *= GRIP;
    }
}

impl Preview {
    /// The AI sections police route over (AI.DAT on the retail map, built sections in Aster Bay).
    pub fn set_police_roads(
        &mut self,
        sections: Arc<Vec<bp_ai::AiSection>>,
        lookup: Arc<bp_ai::SectionLookup>,
    ) {
        self.police_roads = Some(PoliceRoads { sections, lookup });
    }

    /// Police-only fleet: no traffic is generated or streamed (worlds without traffic lanes, e.g. Aster Bay).
    pub fn set_police_only(&mut self, on: bool) {
        self.police_only = on;
    }

    /// Load the police vehicle's template and the probe's traffic template, and build one throwaway
    /// physics car, so the first spawn in a pursuit does not stall a frame on file loads.
    pub fn prewarm_police(&mut self, asset: u64) -> Result<()> {
        let inst = self.inst;
        self.template(inst, asset)?;
        if !self
            .templates
            .keys()
            .any(|k| bp_traffic::graphics::parts(self.inst, *k).is_ok())
        {
            let candidates: Vec<u64> = self
                .data
                .vehicle_types
                .iter()
                .map(|t| self.data.assets[t.asset as usize])
                .collect();
            for a in candidates {
                if bp_traffic::graphics::parts(self.inst, a).is_ok()
                    && self.template(inst, a).is_ok()
                {
                    break;
                }
            }
        }
        let mut car = rival_car(inst, asset, Mat4::IDENTITY, Vec3::ZERO)?;
        pursuit_spec(&mut car);
        self.police_prototypes.insert(asset, car);
        Ok(())
    }

    /// Put a police car in the world: a faithful physics car of vehicle `asset` at `position`, heading
    /// `forward`, moving at `speed`. Returns its actor slot.
    pub fn spawn_police(
        &mut self,
        unit: u32,
        asset: u64,
        position: Vec3,
        forward: Vec3,
        speed: f32,
        in_roadblock: bool,
        world: &mut bp_runtime::World,
    ) -> Result<usize> {
        let inst = self.inst;
        self.template(inst, asset)?;
        // the probe needs a traffic vehicle's lane geometry (a race car has none); in a police-only
        // fleet no traffic car has been loaded, so load the first traffic vehicle type's template
        if !self
            .templates
            .keys()
            .any(|k| bp_traffic::graphics::parts(self.inst, *k).is_ok())
        {
            let candidates: Vec<u64> = self
                .data
                .vehicle_types
                .iter()
                .map(|t| self.data.assets[t.asset as usize])
                .collect();
            for a in candidates {
                if bp_traffic::graphics::parts(self.inst, a).is_ok()
                    && self.template(inst, a).is_ok()
                {
                    break;
                }
            }
        }
        // the actor's lane probe is only its fallback motion model (a driven car never uses it); any lane
        // gives it lane geometry, the nearest one when the world has lanes here
        let (lane, parameter, _) = bp_traffic::lane::nearest(&self.data, position, 60.)
            .or_else(|| bp_traffic::lane::nearest(&self.data, position, 1.0e7))
            .context("no traffic lane at all to anchor a police car's probe")?;
        let geometry = self
            .templates
            .iter()
            .filter(|(k, _)| bp_traffic::graphics::parts(self.inst, **k).is_ok())
            .map(|(_, t)| t.geometry)
            .next()
            .unwrap_or(self.templates[&asset].geometry);
        let mut probe = LaneProbe::new(&self.data, lane, parameter, geometry)?;
        let forward = Vec3::new(forward.x, 0., forward.z).normalize_or(Vec3::Z);
        let matrix = Mat4::from_rotation_translation(
            glam::Quat::from_rotation_y(forward.x.atan2(forward.z)),
            position,
        );
        probe.vehicle.matrix = matrix;
        probe.vehicle.velocity = forward * speed;
        probe.speed_state.current = speed;
        let car = match self.police_prototypes.get(&asset) {
            Some(proto) => {
                let mut car = proto.clone();
                place_rival_car(&mut car, matrix, forward * speed);
                car
            }
            None => {
                let mut car = rival_car(inst, asset, matrix, forward * speed)?;
                pursuit_spec(&mut car);
                car
            }
        };
        let actor = Actor {
            asset,
            born_hull: lane.hull,
            car: Some(car),
            car_failed: false,
            car_blind: 0,
            reset: RivalReset::default(),
            probe: Some(probe),
            matrix,
            body: None,
            crashing: false,
            check_owner: None,
            queue_time: 0.,
            physical_age: 0.,
            previous_matrix: matrix,
            predicted_matrix: matrix,
            draw_prev: None,
            role: VehicleRole::Opponent,
            damage: DamageState::default(),
            pending_crash: None,
            pending_wreck: false,
            dent: None,
            race: RaceLedger::default(),
            unsupported_fall: 0.,
        };
        let slot = self
            .actors
            .iter()
            .position(|a| a.is_none())
            .unwrap_or(self.actors.len());
        self.insert(actor)?;
        self.police
            .insert(slot, PoliceSlot::new(unit, in_roadblock));
        world.register_vehicle(id(slot, VehicleRole::Opponent), VehicleRole::Opponent);
        tracing::info!(
            "police: unit {unit} spawned in slot {slot} ({}) at {:.0?}{}",
            bp_vehicle::decode_id(asset),
            position,
            if in_roadblock { " (roadblock)" } else { "" }
        );
        Ok(slot)
    }

    /// Mark a unit as a heavy support SUV.
    pub fn set_police_heavy(&mut self, unit: u32, heavy: bool) {
        if let Some(p) = self.police.values_mut().find(|p| p.unit == unit) {
            p.heavy = heavy;
        }
    }

    pub fn set_police_order(&mut self, unit: u32, order: bp_police::UnitOrder) {
        if let Some(p) = self.police.values_mut().find(|p| p.unit == unit) {
            if p.in_roadblock && !order.hold {
                p.in_roadblock = false;
            }
            p.order = order;
        }
    }

    /// Remove a police unit from the world (the director only asks this out of the player's sight).
    pub fn remove_police(&mut self, unit: u32, world: &mut bp_runtime::World) -> bool {
        let Some(slot) = self
            .police
            .iter()
            .find(|(_, p)| p.unit == unit)
            .map(|(s, _)| *s)
        else {
            return false;
        };
        self.police.remove(&slot);
        if self.actors.get(slot).is_some_and(Option::is_some) {
            world.remove(id(slot, VehicleRole::Opponent));
            self.actors[slot] = None;
        }
        true
    }

    /// Is this runtime entity a police car?
    pub fn is_police_entity(&self, entity: bp_runtime::EntityId) -> bool {
        self.police
            .keys()
            .any(|&slot| id(slot, VehicleRole::Opponent) == entity)
    }

    pub fn police_views(&self) -> Vec<PoliceView> {
        let lookup = self.police_roads.as_ref().map(|r| r.lookup.clone());
        let mut out: Vec<PoliceView> = self
            .police
            .iter()
            .filter_map(|(&slot, p)| {
                let a = self.actors.get(slot)?.as_ref()?;
                let position = a.matrix.w_axis.truncate();
                let forward = a.matrix.z_axis.truncate().normalize_or(Vec3::Z);
                let velocity = a
                    .car
                    .as_ref()
                    .map(|c| c.body.lin)
                    .or(a.body.as_ref().map(|b| b.lin))
                    .unwrap_or(Vec3::ZERO);
                Some(PoliceView {
                    unit: p.unit,
                    slot,
                    entity: id(slot, VehicleRole::Opponent),
                    position,
                    velocity,
                    forward,
                    speed: velocity.dot(forward),
                    crashing: a.crashing,
                    wrecked: p.wrecked || a.damage.wrecked,
                    stuck_time: p.stuck_time,
                    lights: p.order.lights,
                    in_roadblock: p.in_roadblock,
                    section: lookup.as_ref().and_then(|l| l.nearest(position)),
                    damage: a.damage.total,
                })
            })
            .collect();
        out.sort_by_key(|v| v.unit);
        out
    }

    /// Puncture the tyres of a police car whose wheels cross a spike strip (the cops' own strips catch them too).
    pub fn police_spike_hits(&mut self, centre: Vec3, along: Vec3, length: f32, dt: f32) -> usize {
        let mut hits = 0;
        for &slot in self.police.keys() {
            if let Some(Some(a)) = self.actors.get_mut(slot) {
                if let Some(car) = a.car.as_mut() {
                    for w in vehicle_sim::spikes::spike_strip_hits(car, centre, along, length, dt) {
                        hits += car.puncture_wheel(w) as usize;
                    }
                }
            }
        }
        hits
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn vehicle_ids_round_trip() {
        for name in ["CARBB1GT", "PUSCPI3", "TUSSUV01", "A"] {
            let id = encode_vehicle_id(name).unwrap();
            assert_eq!(bp_vehicle::decode_id(id), name);
        }
        assert!(encode_vehicle_id("lower").is_none());
    }

    #[test]
    fn direct_steering_sign_matches_the_driver_convention() {
        // target counter-clockwise of +z in (x, z) is -x... check: forward (0,0,1), target at (+x)
        let f = Vec3::Z;
        let left = direct_controls(Vec3::ZERO, f, 10.0, Vec3::new(-20.0, 0.0, 20.0), 20.0);
        let right = direct_controls(Vec3::ZERO, f, 10.0, Vec3::new(20.0, 0.0, 20.0), 20.0);
        assert!(left.steering * right.steering < 0.0);
        // perp_dot((0,1),(-1,1)) = 0*1 - 1*(-1) = 1 > 0: a target at -x is counter-clockwise (positive)
        assert!(left.steering > 0.0);
        let behind = direct_controls(Vec3::ZERO, f, 20.0, Vec3::new(0.0, 0.0, -30.0), 20.0);
        assert_eq!(behind.hand_brake, 1.0);
    }

    fn cop(order: bp_police::UnitOrder) -> PoliceSlot {
        let mut s = PoliceSlot::new(7, false);
        s.order = order;
        s
    }

    /// One tick of a cop at `here` moving at `speed` along +z (the host's `controls` call, no road network).
    fn tick(s: &mut PoliceSlot, clock: f32, here: Vec3, speed: f32) -> Controls {
        s.controls(
            None,
            clock,
            0.1,
            here,
            Vec3::Z * speed,
            Vec3::Z,
            Vec3::X,
            false,
            false,
            &[],
        )
        .expect("controls")
    }

    fn is_reverse(c: &Controls) -> bool {
        c.accelerator == 0.0 && c.brake == 1.0
    }

    #[test]
    fn a_cop_pressed_into_a_wall_reverses_out() {
        let order = bp_police::UnitOrder {
            target: Vec3::new(0.0, 0.0, 40.0),
            desired_speed: 10.0,
            ..Default::default()
        };
        let mut s = cop(order);
        let here = Vec3::ZERO;
        // throttling into the wall at standstill: not reversing for the first moments, then for > 1 s it is
        let first = tick(&mut s, 0.0, here, 0.0);
        assert!(
            first.accelerator > 0.1,
            "a blocked cop throttles at first: {first:?}"
        );
        let mut reverse_at = None;
        for k in 1..20 {
            let c = tick(&mut s, k as f32 * 0.1, here, 0.0);
            if is_reverse(&c) && reverse_at.is_none() {
                reverse_at = Some(k);
            }
        }
        let k = reverse_at.expect("the blocked cop never reversed");
        assert!(
            (7..=10).contains(&k),
            "reverse should start after ~0.8 s blocked, started at tick {k}"
        );
        assert_eq!(s.attempts, 1);
        // still backing up well after the manoeuvre starts, and the steering is not the forward kind
        let c = tick(&mut s, 2.0, here, 0.0);
        assert!(is_reverse(&c), "still reversing: {c:?}");
        assert_eq!(c.hand_brake, 0.0);
    }

    #[test]
    fn reverse_steering_swings_the_nose_toward_the_target() {
        // target to the +x-negative side (positive signed angle from +z): the nose must swing that way backing up
        let order = bp_police::UnitOrder {
            target: Vec3::new(-40.0, 0.0, 0.0),
            desired_speed: 10.0,
            ..Default::default()
        };
        let mut s = cop(order);
        let here = Vec3::ZERO;
        let angle = signed_angle(Vec3::Z, Vec3::new(-40.0, 0.0, 0.0));
        assert!(angle > 0.0);
        let mut reverse_steer = None;
        for k in 0..30 {
            let c = tick(&mut s, k as f32 * 0.1, here, 0.0);
            if is_reverse(&c) {
                reverse_steer = Some(c.steering);
                break;
            }
        }
        let steer = reverse_steer.expect("never reversed");
        // reversing flips the wheel sense: a negative steering swings the nose the positive way
        assert!(
            steer < 0.0,
            "reverse steering {steer} would swing the nose away from the target"
        );
        // after the reverse, the forward escape steers full lock toward the target
        let mut forward = None;
        for k in 30..80 {
            // standing still (the sim's gear change is not modelled here): the forward escape throttles
            let c = tick(&mut s, k as f32 * 0.1, here, 0.0);
            if c.accelerator > 0.5 && c.brake == 0.0 {
                forward = Some(c);
                break;
            }
        }
        let f = forward.expect("no forward escape after the reverse");
        assert_eq!(
            f.steering, 1.0,
            "forward escape should steer full lock toward the target: {f:?}"
        );
    }

    #[test]
    fn a_parked_roadblock_unit_never_reverses() {
        let order = bp_police::UnitOrder {
            target: Vec3::new(0.0, 0.0, 40.0),
            desired_speed: 10.0,
            hold: true,
            ..Default::default()
        };
        let mut s = cop(order);
        for k in 0..60 {
            let c = tick(&mut s, k as f32 * 0.1, Vec3::ZERO, 0.0);
            assert_eq!(c.steering, 0.0, "a held unit steers nowhere: {c:?}");
            assert!(c.brake == 1.0 && c.accelerator == 0.0, "held: {c:?}");
        }
        assert_eq!(s.attempts, 0);
        assert_eq!(s.escape, Escape::None);
    }

    #[test]
    fn a_moving_cop_is_never_blocked() {
        let order = bp_police::UnitOrder {
            target: Vec3::new(0.0, 0.0, 40.0),
            desired_speed: 10.0,
            ..Default::default()
        };
        let mut s = cop(order);
        for k in 0..60 {
            let here = Vec3::new(0.0, 0.0, k as f32 * 0.5);
            let c = tick(&mut s, k as f32 * 0.1, here, 8.0);
            assert!(!is_reverse(&c), "a cop at 8 m/s reversed: {c:?}");
        }
        assert_eq!(s.attempts, 0);
    }

    #[test]
    fn keep_upright_rights_a_rolling_car_and_leaves_yaw_alone() {
        let mut body = vehicle_sim::body::Body::new(1500.0, Vec3::new(0.9, 0.7, 2.2), Vec3::ZERO);
        // rolled 40 deg about its forward axis, rolling further at 3 rad/s, and yawing at 1 rad/s
        body.rot = glam::Mat3::from_rotation_z(40f32.to_radians());
        body.update_world_inertia();
        let forward = body.rot.z_axis;
        body.ang = forward * 3.0 + Vec3::Y * 1.0;
        let roll0 = forward.dot(body.rot.y_axis.cross(Vec3::Y));
        for _ in 0..30 {
            keep_upright(&mut body, true, 1.0 / 60.0);
        }
        // the roll rate now turns the car back toward upright (opposite in sign to its roll... i.e. toward roll 0)
        let roll_rate = body.ang.dot(forward);
        assert!(
            roll_rate * roll0 > 0.0,
            "roll rate {roll_rate} does not right a roll of {roll0}"
        );
        assert!(
            (body.ang.dot(Vec3::Y) - 1.0).abs() < 0.25 || body.ang.y > 0.5,
            "yaw rate was eaten: {:?}",
            body.ang
        );
    }

    #[test]
    fn a_cop_pinning_the_perp_keeps_pushing() {
        // rammed up against a stopped perp 4 m away: shoving for a bust, not a wall to back away from
        let order = bp_police::UnitOrder {
            target: Vec3::new(0.0, 0.0, 4.0),
            desired_speed: 10.0,
            direct: true,
            ..Default::default()
        };
        let mut s = cop(order);
        for k in 0..40 {
            let c = tick(&mut s, k as f32 * 0.1, Vec3::ZERO, 0.0);
            assert!(!is_reverse(&c), "a pinning cop reversed at tick {k}: {c:?}");
        }
        assert_eq!(s.attempts, 0);
    }
}
