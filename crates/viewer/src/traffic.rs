//! Live traffic adapter: source spawning/routing/fuzzy speed rules and kinematic mover.
//! Physical contacts use the Rust CPU backend with the source impact classifier.
use super::{DropCar, Placed};
mod police;
use anyhow::{Context, Result};
use assets::Install;
use bp_ai::placement::{PlayerFrame, Request, ResetType};
use bp_ai::reset::{ResetPose, PLAYER_CRASH_RESET_SPEED, STUCK_RESET_DISTANCE_RACE};
use bp_traffic::{
    avoidance,
    motion::{Geometry, LaneProbe},
    random::Random,
    spawn::{ParkedPolicy, Policy},
    LaneId, TrafficData,
};
use glam::{Mat3, Mat4, Vec3, Vec4};
pub use police::{encode_vehicle_id, PoliceView};
use std::collections::{HashMap, VecDeque};
use vehicle_sim::{
    body::{Body, Space},
    collision_result::{CollisionCategory, CollisionResult},
    dynamic_contact::{self, BoxShape},
    fleet,
    race_car_contact::{
        self as race_car, PaintCar, PaintImpact, PaintOutcome, PaintTuning, PairContact,
        PairOutcome, PairStep,
    },
    takedown::{
        step_grind_arm, ContactClass, CrashCause, GrindArm, GrindStep, ShoveImpact, Side,
        TakedownKind, VehicleRole, KF_GRINDING_DURATION_FOR_GUI_SECONDS,
        KF_OTHER_GRINDING_TAKEDOWN_SECONDS,
    },
    traffic_contact as impact,
    vehicle_damage::{self, DamageConfig, DamageState},
};

struct Generator {
    lane: LaneId,
    timer: f32,
}
fn emission_interval(rate: u16, random: &mut Random) -> f32 {
    (60. / rate as f32) * random.float(0.80000001, 1.2)
}
struct Template {
    parts: Vec<bp_traffic::graphics::Part>,
    geometry: Geometry,
    mass: f32,
    /// The vehicle's deformation spec: what lets a struck car dent (`None` when it has none).
    spec: Option<std::sync::Arc<bp_deform::DeformationSpec>>,
    /// Graphics part index -> the deformation spec's part (what tears off or swings loose); the last four parts are
    /// the wheels and never map.
    ik_of_part: Vec<Option<usize>>,
}
/// Which deformation part each body graphics part is (`DeformationSpec::parts[..].mesh_id` indexes the body parts).
fn ik_map(
    part_count: usize,
    spec: &Option<std::sync::Arc<bp_deform::DeformationSpec>>,
) -> Vec<Option<usize>> {
    let mut map = vec![None; part_count];
    let body = part_count.saturating_sub(4);
    if let Some(spec) = spec {
        for (i, p) in spec.parts.iter().enumerate() {
            if p.mesh_id >= 0 && (p.mesh_id as usize) < body {
                map[p.mesh_id as usize] = Some(i);
            }
        }
    }
    map
}
/// The dent of one struck traffic or rival car: its own deformation model, driven by the same
/// `Crumple` hooks and `vehicle_damage::deform_impact` as the player's car.
#[derive(Clone)]
struct Dent {
    id: u32,
    def: bp_deform::solve::DeformState,
    dirty: bool,
    /// The part model has its panels' placements and boxes (`step_parts`), so panels can come off.
    configured: bool,
    /// Per pane, the worst crack it has had (a relaxing dent never mends a fracture): `glass::retain_fracture`.
    glass_strength: Vec<f32>,
}
static NEXT_DENT: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(1);
/// What the renderer needs to draw one car's dent (`Preview::dents`, keyed by `Dent::id`).
pub struct DentDraw {
    /// Bumped whenever the dent changes, so the renderer rewrites its per-car meshes only then.
    pub version: u32,
    /// Skin-row displacements (car frame) and paint wear.
    pub offsets: Vec<Vec3>,
    pub scratch: Vec<f32>,
    /// Per graphics part: its car-frame rotation inverted (car frame -> mesh space).
    pub inverse: Vec<Mat3>,
    /// Graphics parts that have come off: they keep the dent they left the car with.
    pub frozen: std::collections::HashSet<u16>,
    /// The vehicle asset (the key of the glass-pane matching cache) and each graphics part's placement.
    pub asset: u64,
    pub placement: Vec<Mat4>,
    /// The vehicle's glass panes now.
    pub panes: Vec<PaneDraw>,
}
/// One glass pane of a dented car, for the renderer.
#[derive(Clone)]
pub struct PaneDraw {
    /// Model-space centre and facing of the authored pane at rest (what the pane's window mesh is matched against).
    pub centre: Vec3,
    pub normal: Vec3,
    pub state: bp_deform::parts::GlassState,
    /// Retained crack amount, 0..1.
    pub strength: f32,
    pub corners: Option<[Vec3; 4]>,
}
/// Which dent a placed part belongs to (`Preview::part_keys`, parallel to `Preview::parts`).
#[derive(Clone, Copy)]
pub struct PartKey {
    pub dent: u32,
    pub part: u16,
}
/// Run the damage model for one side of a collision and, when it hurt, dent the car through its
/// deformation model (created on the first hit). Panels and wheels come off in `step_parts`.
fn hurt(
    damage: &mut DamageState,
    dent: &mut Option<Dent>,
    t: &Template,
    body: &Body,
    result: &CollisionResult,
    side: usize,
    config: DamageConfig,
    crashing: bool,
) -> vehicle_damage::DamageOutcome {
    let out = vehicle_damage::apply_impact(damage, body, result, side, config);
    if out.damage > 0. {
        if dent.is_none() {
            *dent = t.spec.as_ref().map(|spec| Dent {
                id: NEXT_DENT.fetch_add(1, std::sync::atomic::Ordering::Relaxed),
                def: bp_deform::solve::DeformState::new(spec.clone()),
                dirty: true,
                configured: false,
                glass_strength: vec![0.; spec.glass.len()],
            });
        }
        if let Some(d) = dent {
            if d.dirty && d.def.max_displacement() == 0. {
                tracing::info!(
                    "traffic: car {} dented for the first time (impact {:.1} m/s, impulse {:.0})",
                    d.id,
                    result.impact_speed,
                    result.impulse
                );
            }
            // sensor frame -> the box body's frame (its centre sits `collision_offset` above the car origin)
            let origin = Vec3::from(d.def.spec.mesh_offset) - t.geometry.collision_offset;
            let mut crumple = super::SensorCrumple {
                def: &mut d.def,
                origin,
            };
            vehicle_damage::deform_impact(
                body,
                &mut crumple,
                result,
                side,
                1. / super::SIM_HZ as f32,
                crashing,
            );
            d.def.update();
            d.dirty = true;
        }
    }
    out
}
/// The reset-on-track state `AICar` keeps: the section pair the car is reset across and its last
/// good (on the ground, not crashing) position.
#[derive(Default, Clone)]
struct RivalReset {
    section: Option<bp_ai::reset::ResetSection>,
    last_good: Vec3,
    count: u32,
    /// The rival was driven by the race AI before it wrecked: it is reset when its crash clock runs out.
    was_driven: bool,
    /// The crash module's timer for this wreck (`vehicle_sim::crash_state::CrashClock`): `AI_CRASH_TIME` seconds,
    /// put back by a second (at most ten times) while the wreck is still moving.
    clock: Option<vehicle_sim::crash_state::CrashClock>,
    /// `mPrevTransforms`: the car's last on-road transforms as (position, forward), oldest first. The failure arm
    /// of a reset answers with the oldest (`ActiveRaceCar::GetResetCoords`).
    ring: VecDeque<(Vec3, Vec3)>,
}
/// `mPrevTransforms` holds four transforms (`ActiveRaceCar`, `UpdateResetTransform`).
const RESET_TRANSFORMS: usize = 4;
/// A recorded reset transform is 15 m past the last one (`KF_RESET_TRANSFORM_MIN_DISTANCE_SQUARED` = 225).
const RESET_TRANSFORM_MIN_DISTANCE_SQUARED: f32 = 225.;

/// `ActiveRaceCar::UpdateResetTransform`'s record step: an on-road car keeps its transform once it is more than 15 m
/// past the last one kept, and the ring holds four (the oldest goes).
fn record_reset_transform(ring: &mut VecDeque<(Vec3, Vec3)>, position: Vec3, forward: Vec3) {
    if ring
        .back()
        .is_none_or(|(p, _)| p.distance_squared(position) > RESET_TRANSFORM_MIN_DISTANCE_SQUARED)
    {
        if ring.len() == RESET_TRANSFORMS {
            ring.pop_front();
        }
        ring.push_back((position, forward));
    }
}

/// `ActiveRaceCar::GetResetCoords`: the oldest recorded transform, or the live pose on an empty ring
/// (BrnActiveRaceCar.cpp:3116, both arms place position first and direction second).
fn reset_coords(ring: &VecDeque<(Vec3, Vec3)>, live: (Vec3, Vec3)) -> (Vec3, Vec3) {
    ring.front().copied().unwrap_or(live)
}

/// `ProcessResetOnTrackRequest`'s failure arm: the car's reset coordinates, with the request's own speed.
fn failure_pose(reset: &RivalReset, live: Mat4) -> ResetPose {
    let (position, direction) = reset_coords(
        &reset.ring,
        (live.w_axis.truncate(), live.z_axis.truncate()),
    );
    ResetPose {
        section: reset.section.map_or(0, |rs| rs.section),
        position,
        direction,
    }
}

/// `ResetOnTrackManager::ComputeResetOnTrack` + `AvoidObstacles` for a rival (`bp_ai::placement::resolve`), with the
/// race's AI sections and the host's random draws for the placement strategies. `None`: the request fails.
fn rival_request(
    balance: &RaceBalanceHost,
    random: &mut bp_traffic::random::Random,
    player: &PlayerFrame<'_>,
    request: &Request<'_>,
) -> Option<ResetPose> {
    let mut draw = || random.fraction();
    let mut placer = bp_ai::placement::Placer {
        sections: balance.sections.as_slice(),
        random: &mut draw,
    };
    bp_ai::placement::resolve(&mut placer, &balance.reset, player, request)
}

/// The cars a rival's reset sweep keeps clear of (`AIDriver::NearbyVehicles`, here: the other rivals and the player
/// within 80 m of `at`, the host's stand-in for the console's in-range list).
fn rival_neighbours(
    nearby_all: &[(usize, bp_ai::steering_fan::NearbyVehicle)],
    slot: usize,
    at: Vec3,
    player: Vec3,
    player_velocity: Vec3,
) -> Vec<bp_ai::steering_fan::NearbyVehicle> {
    let at = glam::Vec2::new(at.x, at.z);
    let mut near: Vec<_> = nearby_all
        .iter()
        .filter(|(s, v)| *s != slot && v.centre.distance(at) < 80.)
        .map(|(_, v)| *v)
        .collect();
    let centre = glam::Vec2::new(player.x, player.z);
    if centre.distance(at) < 80. {
        near.push(bp_ai::steering_fan::NearbyVehicle {
            velocity: glam::Vec2::new(player_velocity.x, player_velocity.z),
            centre,
            kind: bp_ai::steering_fan::NearbyKind::Player,
        });
    }
    near
}

#[cfg(test)]
mod reset_ring_tests {
    use super::*;

    #[test]
    fn the_ring_records_every_fifteen_metres_and_keeps_four() {
        let mut ring = VecDeque::new();
        let fwd = Vec3::Z;
        for z in [0., 5., 20., 40., 60.] {
            record_reset_transform(&mut ring, Vec3::new(0., 0., z), fwd);
        }
        // 5 m past the last record is not kept; the fifth kept one pushes the first out
        assert_eq!(
            ring.iter().map(|(p, _)| p.z).collect::<Vec<_>>(),
            vec![0., 20., 40., 60.]
        );
        record_reset_transform(&mut ring, Vec3::new(0., 0., 80.), fwd);
        assert_eq!(
            ring.iter().map(|(p, _)| p.z).collect::<Vec<_>>(),
            vec![20., 40., 60., 80.]
        );
    }

    #[test]
    fn the_reset_coords_are_the_oldest_entry_or_the_live_pose() {
        let live = (Vec3::new(1., 0., 2.), Vec3::X);
        let empty = VecDeque::new();
        assert_eq!(reset_coords(&empty, live), live);
        let mut ring = VecDeque::new();
        record_reset_transform(&mut ring, Vec3::new(0., 0., 0.), Vec3::Z);
        record_reset_transform(&mut ring, Vec3::new(0., 0., 30.), Vec3::Z);
        assert_eq!(reset_coords(&ring, live), (Vec3::ZERO, Vec3::Z));
    }
}

/// A struck car's torn-off panels and wheels are heard within this distance of the player, m.
const PART_SOUND_RANGE: f32 = 60.0;
/// Per-tick-at-60-Hz velocity and spin damping of a crashing car (`Car::update_crashing`).
const WRECK_DAMPING: f32 = 0.995;
/// Spin clamp of a crashing car about each body axis, rad/s (`Car::update_crashing`).
const WRECK_MAX_SPIN: f32 = 6.5;
/// HOST VALUE: friction coefficient between a free traffic/rival body and the road (the retail
/// wreck gets its friction from the tyre scrub of its wheels, which the box body lacks).
const ROAD_FRICTION: f32 = 0.8;
/// Forced-hinge budget a shut-down rival takes (`UpdateAbsorptionSet`'s SHUTDOWN arm:
/// `mi8NumPartsToForceHinging = 10`, BrnDeformableObject_Lifecycle.cpp:1640).
const SHUTDOWN_FORCED_HINGES: usize = 10;
/// What the race-car crash ladder reads from a rival's record (`race_car_contact::PairCar`): the car
/// that last attacked it, the car it last touched, the seconds since that touch and since it started
/// crashing. Defaults are the console's reset values (contact and attacker -1, time since contact 100).
/// `KAF_VULNERABILITY_FACTOR_BY_RACE_CAR_TYPE[E_RACE_CAR_TYPE_AI]` (flt_82F2A208 = {3, 6, 3, 0}).
const VULNERABILITY_AI: f32 = 6.0;
/// The contact-shunt vulnerable time (`KAF_SHUNT_VULNERABLE_TIME`, 2 s), x0.25 offline against the player.
const SHUNT_VULNERABLE_TIME: f32 = 2.0 * 0.25;

/// HOST VALUE: past `TRAFFIC_BUDGET` cars, traffic this far (m) from the player is removed (farthest first), even when
/// its lane's hull is still loaded. Without it a car that drove into a hull that stays loaded was never removed while its home
/// hull refilled on re-entry, so the fleet grew for as long as the player drove (79 -> 328 cars in 8 minutes).
const TRAFFIC_FAR_CULL: f32 = 260.;
/// HOST VALUE: a struck traffic car (a physics body, crashed or not) is cleared this long (s) after it became one once
/// it is beyond `CRASHED_TRAFFIC_RANGE` (m) of the player, and after `CRASHED_TRAFFIC_MAX_AGE` wherever it is. Bodies
/// never return to their lane, and their per-tick cost grew the traffic step twenty-fold over a five-minute pursuit.
const CRASHED_TRAFFIC_AGE: f32 = 20.;
const CRASHED_TRAFFIC_RANGE: f32 = 80.;
const CRASHED_TRAFFIC_MAX_AGE: f32 = 45.;
/// HOST VALUE: dented cars further than this (m) from the player do not step their part model. Every dented car ran it
/// each tick with world contact queries, and in a long pursuit nearly the whole fleet ends up dented (~100 cars:
/// the cost per simulated second rose ten-fold).
const PART_STEP_RANGE: f32 = 100.;
/// HOST VALUE: the traffic fleet size the far cull holds (a full set of loaded hulls settles at 60-85 cars).
const TRAFFIC_BUDGET: usize = 90;

/// DESIGN (not from the original games): while the player is boosting (nitro), its car weighs this many times more
/// against a police car. The heavier mass takes most of the impulse (the police car is pushed, the player barely
/// slows), and it is the mass the crash and takedown tests see. The player's inverse inertia is divided by the same
/// factor so the hit does not yaw it.
const BOOST_RAM_MASS_SCALE: f32 = 6.;
/// DESIGN (not from the original games): a police car the boosting player drives into at or above this closing speed
/// (m/s) is wrecked, parked roadblock cars included. A cop that runs into the boosting player, or a glancing scrape,
/// only gets the mass shove (the user found scrapes wrecking cops at 8 m/s).
const BOOST_RAM_PLOW_SPEED: f32 = 12.;

/// How a player-vs-police contact is judged (DESIGN, see `BOOST_RAM_MASS_SCALE`). `NONE` is the original rule set.
#[derive(Debug, Clone, Copy, PartialEq)]
struct PoliceRam {
    /// Multiplier on the player's mass in the contact solve (the shove).
    mass_scale: f32,
    /// Multiplier on the player's mass in the crash tests, damage and takedown ladder: the boost mass only counts for
    /// a plow; a scrape is judged at the cars' own masses.
    crash_mass_scale: f32,
    /// The player takes no damage, crash or takedown from this contact.
    player_immune: bool,
    /// The police car crashes from this contact whatever the host's damage and crash rules say.
    force_police_crash: bool,
}

impl PoliceRam {
    const NONE: PoliceRam = PoliceRam {
        mass_scale: 1.,
        crash_mass_scale: 1.,
        player_immune: false,
        force_police_crash: false,
    };
}

/// The player-vs-police rules for one contact (DESIGN). Without boost these are the original rules, unchanged.
/// DESIGN: a heavy support SUV (MW `copsuv`; the Burnout police car stands in for it) weighs this many times the player.
const HEAVY_COP_MASS_SCALE: f32 = 2.5;

/// `player_attacked`: the player is driving into the police car (not the police car into the player). `heavy`: the
/// police car is a heavy support SUV (the player's mass is divided by `HEAVY_COP_MASS_SCALE` against it).
fn police_ram_rules(boosting: bool, closing: f32, player_attacked: bool, heavy: bool) -> PoliceRam {
    let against = if heavy { 1. / HEAVY_COP_MASS_SCALE } else { 1. };
    if !boosting {
        return PoliceRam {
            mass_scale: against,
            crash_mass_scale: against,
            ..PoliceRam::NONE
        };
    }
    let plow = player_attacked && closing >= BOOST_RAM_PLOW_SPEED;
    let mass_scale = BOOST_RAM_MASS_SCALE * against;
    PoliceRam {
        mass_scale,
        crash_mass_scale: if plow { mass_scale } else { against },
        player_immune: true,
        force_police_crash: plow,
    }
}

/// `fleet::resolve_step` with the player's body `scale` times heavier (mass up, local inverse inertia down, world
/// inverse inertia recomputed). The player's own mass and inertia are restored exactly afterwards. A scale of 1
/// is the plain call.
fn resolve_step_scaled(
    player: &mut Body,
    police: &mut Body,
    contact: dynamic_contact::Contact,
    start_player: Vec3,
    start_police: Vec3,
    dt: f32,
    scale: f32,
) -> f32 {
    if scale == 1. {
        return fleet::resolve_step(player, police, contact, start_player, start_police, dt);
    }
    let (mass, local_inv) = (player.mass, player.local_inv_inertia);
    player.mass = mass * scale;
    player.local_inv_inertia = local_inv / scale;
    player.update_world_inertia();
    let impulse = fleet::resolve_step(player, police, contact, start_player, start_police, dt);
    player.mass = mass;
    player.local_inv_inertia = local_inv;
    player.update_world_inertia();
    impulse
}

/// DESIGN: a police car weighs this many times more than a traffic car it hits (it shoves traffic aside).
const POLICE_TRAFFIC_MASS_SCALE: f32 = 3.;

/// DESIGN: a police car's damage from a traffic car: never a crash, and a quarter of the damage (severity is the square
/// of delta-v over `damage_delta_v`, so doubling it quarters the damage).
fn police_traffic_damage() -> DamageConfig {
    let d = DamageConfig::default();
    DamageConfig {
        crash_delta_v: f32::INFINITY,
        damage_delta_v: d.damage_delta_v * 2.,
        ..d
    }
}

/// DESIGN: a police car's damage from the world: a scrape along a wall or a kerb strike does not end its chase; only a
/// hard hit (twice the ordinary crash delta-v) does.
fn police_damage() -> DamageConfig {
    let d = DamageConfig::default();
    DamageConfig {
        crash_delta_v: d.crash_delta_v * 2.,
        damage_delta_v: d.damage_delta_v * 1.5,
        ..d
    }
}

/// `fleet::resolve_step` with each body's mass (and inertia) scaled for the solve, restored exactly afterwards.
fn resolve_step_masses(
    a: &mut Body,
    b: &mut Body,
    scale_a: f32,
    scale_b: f32,
    contact: dynamic_contact::Contact,
    start_a: Vec3,
    start_b: Vec3,
    dt: f32,
) -> f32 {
    fn scale(body: &mut Body, k: f32) -> (f32, Vec3) {
        let saved = (body.mass, body.local_inv_inertia);
        if k != 1. {
            body.mass *= k;
            body.local_inv_inertia /= k;
            body.update_world_inertia();
        }
        saved
    }
    fn restore(body: &mut Body, k: f32, saved: (f32, Vec3)) {
        if k != 1. {
            (body.mass, body.local_inv_inertia) = saved;
            body.update_world_inertia();
        }
    }
    let (sa, sb) = (scale(a, scale_a), scale(b, scale_b));
    let impulse = fleet::resolve_step(a, b, contact, start_a, start_b, dt);
    restore(a, scale_a, sa);
    restore(b, scale_b, sb);
    impulse
}

#[derive(Clone, Copy)]
struct RaceLedger {
    last_attacker: Option<u16>,
    last_contacted: Option<u16>,
    time_since_contact: f32,
    time_crashing: f32,
    /// Crashing in free burn (`GameMode::None`): latched for the life of the actor.
    shut_down: bool,
    /// `mafVulnerableTimeSeconds`: seconds left of a shunt's vulnerability window; while it runs the car's crash
    /// stress is multiplied by `VULNERABILITY_AI` (`mafVulnerabilityFactor`).
    vulnerable_time: f32,
    /// The grind arm with the player as aggressor (`mafPlayerGrindingOtherDurationSeconds` / `mau8FramesSincePlayerGrindingOther`):
    /// the player grinds this rival, who is touching a wall.
    grind_player: GrindArm,
    /// The reverse arm (`mafOtherGrindingPlayerDurationSeconds` / `mau8FramesSinceOtherGrindingPlayer`): this rival grinds the player.
    grind_rival: GrindArm,
    /// The grind contact this tick's player/rival contact registered (`CheckForGrindingAndRubbing`); taken by the arm step.
    grind_touch: Option<GrindSide>,
}
impl Default for RaceLedger {
    fn default() -> Self {
        Self {
            last_attacker: None,
            last_contacted: None,
            time_since_contact: 100.,
            time_crashing: 0.,
            shut_down: false,
            vulnerable_time: 0.,
            // PrepareData (BrnVehicleManager_PrepareData.cpp:97-98): both frames-since counters start at 0x80, no grind yet.
            grind_player: GrindArm {
                duration: 0.,
                frames_since: 0x80,
            },
            grind_rival: GrindArm {
                duration: 0.,
                frames_since: 0x80,
            },
            grind_touch: None,
        }
    }
}

/// Which side of a player/rival pair is grinding (`CheckForGrindingAndRubbing`'s two arms).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum GrindSide {
    /// The player grinds the rival: the rival is the one touching the wall.
    PlayerGrinds,
    /// The rival grinds the player: the player is the one touching the wall.
    RivalGrinds,
}

/// `KF_MIN_GRIND_SPEED` (flt_8208FA0C): both cars must be doing at least this speed (m/s) for a grind.
const KF_MIN_GRIND_SPEED: f32 = 4.0;

/// The grind classification of one player/rival contact, `CheckForGrindingAndRubbing` @0x825B5450
/// (BrnVehicleManager_ImpactHelpers.cpp:139-180) behind the gates of `HandleRaceCarRaceCarContact`
/// (BrnVehicleManager.cpp:~370-385): not both crashing, not both network. A grind is one car touching a wall
/// (`mbContactingWall`) while the other is in the contact, both at >= `KF_MIN_GRIND_SPEED`, and not both on a wall.
/// HOST VALUE / UNCERTAIN: the wall latch is the car's `crash.contacting_wall` (a traffic-lane rival has no car model
/// and never latches it); the speed is the linear speed of the body, not `mfRaceCarASpeed`; rubbing is not ported.
fn grind_side(
    player_crashing: bool,
    player_wall: bool,
    player_speed: f32,
    rival_crashing: bool,
    rival_wall: bool,
    rival_speed: f32,
) -> Option<GrindSide> {
    if player_crashing && rival_crashing {
        return None;
    }
    if player_wall && rival_wall {
        return None;
    }
    if player_speed < KF_MIN_GRIND_SPEED || rival_speed < KF_MIN_GRIND_SPEED {
        return None;
    }
    if rival_wall {
        Some(GrindSide::PlayerGrinds)
    } else if player_wall {
        Some(GrindSide::RivalGrinds)
    } else {
        None
    }
}

/// One tick of a grind arm. A contact resets its frame count (`CheckForGrindingAndRubbing` zeroes
/// `mau8FramesSince*` before `UpdateAggressiveDriving` runs, BrnVehicleManager_CrashState.cpp:616-688). A takedown
/// is dropped when the victim is already crashing, so one sustained grind commits the takedown once.
fn grind_tick(
    arm: &mut GrindArm,
    contact: bool,
    dt: f32,
    takedown_after: f32,
    victim_crashing: bool,
) -> GrindStep {
    if contact {
        arm.frames_since = 0;
    }
    let mut step = step_grind_arm(arm, dt, takedown_after, true);
    step.takedown &= !victim_crashing;
    step
}
#[derive(Clone)]
struct Actor {
    asset: u64,
    born_hull: u16,
    /// The rival's physics car when the retail race AI (`bp_ai::driver`) drives it instead of a
    /// traffic lane; `matrix` and the probe's pose and velocity follow it.
    car: Option<Box<vehicle_sim::car::Car>>,
    /// Building the car failed once (no handling or wheel data for this vehicle): it stays on its lane.
    car_failed: bool,
    /// Ticks the driven car has had no AI controls (route lost); it brakes after a while.
    car_blind: u32,
    /// Where a stuck or wrecked rival is put back (`bp_ai::reset`).
    reset: RivalReset,
    probe: Option<LaneProbe>,
    matrix: Mat4,
    body: Option<Body>,
    crashing: bool,
    check_owner: Option<u16>,
    queue_time: f32,
    physical_age: f32,
    previous_matrix: Mat4,
    predicted_matrix: Mat4,
    /// The pose before the last physics tick, to draw the car between two ticks (None until it has had one).
    draw_prev: Option<Mat4>,
    role: VehicleRole,
    damage: DamageState,
    pending_crash: Option<(CrashCause, Vec3)>,
    pending_wreck: bool,
    dent: Option<Dent>,
    race: RaceLedger,
    unsupported_fall: f32,
}
/// Snapshot of live traffic, rival, and police actors for smooth time rewind.
#[derive(Clone)]
pub struct TrafficSnapshot {
    actor_len: usize,
    actors: Vec<(usize, Actor)>,
    random: Random,
    spawned: u64,
    last_tick: u64,
    player_crash_time: f32,
    police: HashMap<usize, police::PoliceSlot>,
    police_clock: f32,
}

pub struct Preview {
    inst: &'static Install,
    generators: Vec<Generator>,
    random: Random,
    spawned: u64,
    data: TrafficData,
    templates: HashMap<u64, Template>,
    hulls: Vec<u16>,
    actors: Vec<Option<Actor>>,
    pub parts: Vec<Placed>,
    /// Parallel to `parts`: the dent a part belongs to, for the cars that have one.
    pub part_keys: Vec<Option<PartKey>>,
    /// Dents to draw, by `Dent::id`; an entry goes when its car does.
    pub dents: HashMap<u32, DentDraw>,
    /// The renderer's per-car copies of dented meshes: (dent, part) -> (scene meshes, dent version drawn).
    pub dent_meshes: HashMap<(u32, u16), (Vec<usize>, u32)>,
    /// Box of each part model's mesh (None: it has no deformable mesh), noted by the renderer as it draws them; the
    /// part model needs it to tear a panel off.
    pub part_bounds: HashMap<u64, Option<(Vec3, Vec3)>>,
    /// How far the frame being drawn is from the last physics tick to the next (the player's `alpha`).
    pub render_alpha: f32,
    /// (vehicle asset, graphics part) -> the glass pane each of the part's meshes draws, matched by the renderer.
    pub glass_of: HashMap<(u64, u16), Vec<Option<usize>>>,
    motion: bool,
    live: bool,
    last_tick: u64,
    crash_speed: f32,
    /// How long the player has been crashing (`RaceCarPhysics`' time-crashing lane for the player).
    player_crash_time: f32,
    pub contacts: u64,
    pub checks: u64,
    pub crashes: u64,
    pub transitions: u64,
    opponent_target: usize,
    decisions_cache: Vec<avoidance::Decision>,
    spawn_requests: Vec<(LaneId, f32, u16)>,
    /// Event host state (`crate::events`): see `spawn_grid_opponents` and friends.
    event: EventTraffic,
    /// Cached player guidance route: ((lane, goal), lanes).
    guide: Option<((LaneId, [i32; 3]), Vec<LaneId>)>,
    /// The player's race guidance route over the AI sections (`guidance_route`).
    ai_guide: Option<AiGuide>,
    /// Police units (`police`), by actor slot.
    police: HashMap<usize, police::PoliceSlot>,
    police_roads: Option<police::PoliceRoads>,
    /// No traffic generated or streamed: only police cars (worlds without traffic lanes).
    police_only: bool,
    /// Seconds of police driving (the route planner's clock).
    police_clock: f32,
    /// A built physics car per police vehicle, cloned for each spawn (no file loads mid-pursuit).
    police_prototypes: HashMap<u64, Box<vehicle_sim::car::Car>>,
}
/// The AI-section route the player's turn signal follows, and when it was planned.
struct AiGuide {
    goal: [i32; 3],
    route: bp_ai::route::Route,
    planned_tick: u64,
    /// The player faces against the route; stays set until it faces along it again (hysteresis).
    turning_around: bool,
    /// Consecutive checks spent facing against the route (a U-turn is only called after a couple of seconds).
    wrong_way_checks: u32,
}
/// What the event framework asked of the fleet (`bp_events::Request`s routed by `crate::events`).
struct EventTraffic {
    /// Opponents hold still (countdown / results: `FreezeControls`).
    frozen: bool,
    /// Free-roam rivals are recruited from passing traffic each tick (`--opponents`); off while an
    /// event owns the grid.
    recruit: bool,
    /// The free-roam rival count to restore when the event releases its opponents.
    free_roam_target: usize,
    /// Bias lane choice at junctions toward this point (`OpponentDestination`).
    destination: Option<Vec3>,
    /// `SetTrafficDensity`: scales generator emission and hull fills (1 = authored rates).
    density: f32,
    /// Actor slot -> the entity the event gave the opponent, when its slot could not be made to
    /// match (`id(slot, Opponent)` is the runtime identity otherwise).
    entity: HashMap<usize, bp_runtime::EntityId>,
    /// `ShowtimeTraffic { active: true, .. }`: (density scale, big-vehicle percent, top-up scale).
    showtime: Option<(f32, i32, f32)>,
    /// `OpponentRoute` waypoints (the last is the finish) and each rival's next waypoint.
    route: Vec<Vec3>,
    route_next: HashMap<usize, usize>,
    /// Rivals Road Rage currently holds back (`OpponentAllowed { allowed: false }`), by slot.
    held_back: std::collections::HashSet<usize>,
    /// Road Rage rivals by slot, with their madness (0..=1) from `OpponentMadness`
    /// (`UpdateRoadRageMadnessAction`). A rival listed here runs the Road Rage attack.
    madness: HashMap<usize, f32>,
    /// Each Road Rage rival's aggression state machine (`bp_ai::aggression`), by slot.
    rage: HashMap<usize, bp_ai::aggression::Aggression>,
    /// The xorshift stream the Road Rage attack die draws from (`AIAggression::mRandom`).
    rage_rng: u32,
    /// The race rubber band and the host-built route plans it times (`RaceBalance`).
    balance: RaceBalanceHost,
}
/// Host side of `bp_events::balance`: retail builds each rival's route nodes with the AI A*; the
/// host derives them from its lane route.
#[derive(Default)]
struct RaceBalanceHost {
    balancer: bp_events::balance::RaceBalancer,
    /// AI.DAT sections, the nearest-section lookup and the route rules (`OpponentRoute`).
    sections: std::sync::Arc<Vec<bp_ai::AiSection>>,
    lookup: std::sync::Arc<bp_ai::SectionLookup>,
    block_sections: Vec<Vec<u32>>,
    distance_function: bp_ai::astar::DistanceFunction,
    /// Actor slot -> opponent index (grid order).
    opponent: HashMap<usize, usize>,
    plans: HashMap<usize, RivalPlan>,
    /// The player's next route waypoint (advanced like the rivals', within `ROUTE_REACHED`).
    player_next: usize,
    /// `ResetOnTrackManager`'s recent-reset ring and reset count (`bp_ai::reset`).
    reset: bp_ai::reset::ResetManager,
    /// The game-mode flags (`set_mode_flags`): `AI_RESET_ON_TRACK_BEHIND` picks the crash exit's Road Rage reset.
    mode_flags: u64,
    /// The AI section the player's car stands on (`muBestSectionIndex`), when the host tags it (`set_player_reset_hints`).
    player_section: Option<u16>,
    /// `PlayerIsLookingBackwards`: the camera looks against the car's heading (`set_player_reset_hints`). Host default: false.
    player_looking_backwards: bool,
    /// `BrnAI::BuzzBy`: pulls a far rival back near the player (`bp_ai::buzz_by`).
    buzz: bp_ai::buzz_by::BuzzBy,
}
/// A rival's lane route to its next waypoint, as balancer route nodes (one per lane end).
struct RivalPlan {
    lanes: Vec<LaneId>,
    nodes: Vec<bp_events::balance::RouteNode>,
    /// `nodes` come from the AI-section A* (`bp_ai`) rather than the lane route.
    ai: bool,
    /// `AICar::GetNextRouteNodeIndex` for AI-section nodes.
    next: usize,
    /// The AI-section route and the racing line cached over it (`bp_ai`), re-initialised when the
    /// rival moves on `RACING_LINE_REINIT` nodes.
    route: Option<bp_ai::route::Route>,
    /// The rival's `AIDriver` (`bp_ai::driver`): racing line, steering fan, PID, speed and controls.
    driver: Option<bp_ai::driver::AiDriver>,
    /// Seconds the driven car has crawled under `MAX_SPEED_FOR_BEING_STUCK` (host stuck watchdog).
    slow_time: f32,
}
/// The aggression state machine (`AIAggression`) runs for race rivals as retail does; `BP_AI_AGGRESSION=0`
/// turns it off for comparison runs.
fn ai_aggression_enabled() -> bool {
    use std::sync::OnceLock;
    static ON: OnceLock<bool> = OnceLock::new();
    *ON.get_or_init(|| std::env::var_os("BP_AI_AGGRESSION").is_none_or(|v| v != "0"))
}
/// HOST VALUE: `muNumAggressiveCars`, the cars the proximity index counts from (`AIModule`'s default; the
/// event params do not reach the viewer).
const AGGRESSIVE_CAR_COUNT: i32 = 3;
/// HOST VALUE: the attack die's seed (`AIAggression::mRandom` is seeded 0x8FE06DC2 on the console).
const RAGE_RNG_SEED: u32 = 0x8FE0_6DC2;
/// `AIModule::UpdateOneProximityIndex`: a rival's proximity index is `muNumAggressiveCars` less the active
/// cars nearer the player than it. The player is the nearest car, so it always counts once.
fn proximity_index(opponent_distances: &HashMap<usize, f32>, own_distance: f32) -> i32 {
    let closer = opponent_distances
        .values()
        .filter(|&&d| d < own_distance)
        .count() as i32;
    AGGRESSIVE_CAR_COUNT - (1 + closer)
}
/// `AICar::GetUsefulDirection` (`BrnAICar_Update.cpp`): the velocity's heading once the car moves at 8.94 m/s
/// on the ground plane, else its facing.
fn useful_direction(velocity: Vec3, forward: Vec3) -> Vec3 {
    if Vec3::new(velocity.x, 0., velocity.z).length() >= 8.940_8 {
        velocity.normalize()
    } else {
        forward
    }
}
/// The next value of the xorshift stream the attack die draws from, in [0, 1).
fn next_unit(state: &mut u32) -> f32 {
    *state ^= *state << 13;
    *state ^= *state >> 17;
    *state ^= *state << 5;
    (*state >> 8) as f32 / (1u32 << 24) as f32
}
/// One Road Rage rival's tick: `AIAggression::Update` against the player, the `CalcRoadRageSpeed` cruise speed,
/// and `CalcSpeedMatchSpeed` while the machine speed-matches. Returns the spot the rival aims for (its lineup
/// point beside the player, else the player) and the speed it asks for.
fn road_rage_step(
    aggression: &mut bp_ai::aggression::Aggression,
    rng: &mut u32,
    rival: &bp_ai::aggression::AggrCar,
    player: &bp_ai::aggression::AggrCar,
    dt: f32,
) -> (Vec3, f32) {
    let mut roll = || next_unit(rng);
    aggression.update(dt, rival, Some(player), &mut roll);
    let desired = bp_ai::aggression::road_rage_speed(rival, player);
    let speed = if aggression.is_speed_matching() {
        aggression.calc_speed_match_speed(rival, Some(player), desired, dt)
    } else {
        desired
    };
    (
        aggression.target_position().unwrap_or(player.position),
        speed,
    )
}
/// Race rivals drift unless `BP_AI_DRIFT=0`. Retail has no gate: `AIDriver::DoDrivingBehaviour` (BrnAIDriver_Update.cpp:620)
/// runs the drift state machine for every AI car in behaviours 1-4 and 10; `EstimateNeedForDrifting` (:693) needs 30 mph and |angle| > 0.9.
fn ai_drift_enabled() -> bool {
    use std::sync::OnceLock;
    static ON: OnceLock<bool> = OnceLock::new();
    *ON.get_or_init(|| std::env::var_os("BP_AI_DRIFT").is_none_or(|v| v != "0"))
}
/// HOST VALUES: the deceleration (m/s^2) a rival is assumed to brake with, and how far ahead (m) its
/// upcoming route nodes' target speeds limit it.
const AI_BRAKING_DECELERATION: f32 = 7.;
const AI_BRAKE_LOOKAHEAD: f32 = 250.;
/// HOST VALUES: the stuck watchdog (see its use): under 10 mph (`MAX_SPEED_FOR_BEING_STUCK`) for this long, not in the
/// first `RACE_STUCK_FREE_TIME` of the race.
const AI_WATCHDOG_SPEED: f32 = 4.4704;
const AI_WATCHDOG_TIME: f32 = 8.;
const AI_WATCHDOG_RACE_FREE_TIME: f32 = 10.;
/// HOST VALUE: an AI route node counts as reached within this distance (m), when none of the nodes around the
/// next one is in the car's section (`MoveToSectionOnRoute` decides otherwise).
const AI_NODE_REACHED: f32 = 20.;
/// HOST VALUE: a rival within this distance (m) of the player counts as `E_AI_CAR_STATE_IN_RANGE`.
const AI_IN_RANGE_DISTANCE: f32 = 250.;
/// HOST VALUE: speed class for a route node outside every AI section footprint (class 0 is the
/// fastest band, so an unknown node takes a middle one).
const UNKNOWN_SPEED_CLASS: u8 = 2;
/// HOST VALUE: `AICar::mfMaxPlayerSpeed` (boost top speed x 1.1) for the player's car, m/s.
const MAX_PLAYER_SPEED: f32 = 150. * 0.44704 * 1.1;
impl Default for EventTraffic {
    fn default() -> Self {
        Self {
            frozen: false,
            recruit: true,
            free_roam_target: 0,
            destination: None,
            density: TRAFFIC_DENSITY_SCALE,
            entity: HashMap::new(),
            showtime: None,
            route: Vec::new(),
            route_next: HashMap::new(),
            held_back: Default::default(),
            madness: HashMap::new(),
            rage: HashMap::new(),
            rage_rng: RAGE_RNG_SEED,
            balance: RaceBalanceHost::default(),
        }
    }
}
impl EventTraffic {
    /// The spawn policy under the event's rules: `SetTrafficDensity` scales the amount; Showtime
    /// (`ShowtimeTraffic`) multiplies its density scale in, sets `Policy::showtime` and the
    /// big-vehicle acceptance.
    fn policy(&self) -> Policy {
        let mut p = policy_scaled(self.density);
        if let Some((scale, big, _)) = self.showtime {
            p.amount_scale *= scale.max(0.);
            p.showtime = true;
            p.big_vehicle_percent = big;
        }
        p
    }
}
/// A rival counts a route waypoint as reached within this distance (metres). HOST VALUE: retail
/// rivals follow the A* route through the checkpoint landmarks; this only advances the lane hint.
const ROUTE_REACHED: f32 = 40.;
/// HOST VALUE: global thinning of traffic (authored rates x this), applied on top of whatever
/// density the event or free drive asks for.
const TRAFFIC_DENSITY_SCALE: f32 = 0.35;
fn id(slot: usize, role: VehicleRole) -> bp_runtime::EntityId {
    if role == VehicleRole::Opponent {
        bp_runtime::EntityId::new(bp_runtime::EntityType::RaceCar as u8, (slot + 1) as u16, 0)
    } else {
        bp_runtime::EntityId::new(bp_runtime::EntityType::TrafficVehicle as u8, slot as u16, 0)
    }
}
fn policy() -> Policy {
    Policy {
        amount_scale: 1.,
        big_vehicle_percent: 100,
        showtime: false,
        debug_flow_override: None,
    }
}
/// `policy()` with the event's traffic density as the spawn amount scale.
fn policy_scaled(scale: f32) -> Policy {
    Policy {
        amount_scale: if scale.is_finite() { scale.max(0.) } else { 1. },
        ..policy()
    }
}
impl Preview {
    pub fn audio_vehicles(&self, listener: Vec3, output: &mut Vec<super::audio::TrafficVehicle>) {
        output.clear();
        for (slot, actor) in self.actors.iter().enumerate() {
            let Some(actor) = actor else { continue };
            let position = actor.matrix.w_axis.truncate();
            let distance = position.distance_squared(listener);
            if distance > 100. * 100. {
                continue;
            }
            let speed = actor.body.as_ref().map_or_else(
                || actor.probe.as_ref().map_or(0., |p| p.speed_state.current),
                |b| b.lin.length(),
            );
            let value = super::audio::TrafficVehicle {
                id: slot as u64,
                asset: actor.asset,
                position: position.to_array(),
                speed,
                crashing: actor.crashing,
            };
            if output.len() < 8 {
                output.push(value);
            } else {
                let (index, farthest) = output
                    .iter()
                    .enumerate()
                    .map(|(i, v)| (i, Vec3::from(v.position).distance_squared(listener)))
                    .max_by(|a, b| a.1.total_cmp(&b.1))
                    .unwrap();
                if distance < farthest {
                    output[index] = value;
                }
            }
        }
    }
    pub fn load(inst: &'static Install, motion: bool, live: bool, player: &str) -> Result<Self> {
        let crash_speed = if live {
            super::load_handling(inst, player)?
                .crash_speed_mph()
                .context("player collision crash threshold missing")?
                * 0.44704
        } else {
            0.
        };
        Ok(Self {
            inst,
            generators: vec![],
            random: Random::new(0x5452414646494300),
            spawned: 0,
            data: TrafficData::load(inst)?,
            templates: HashMap::new(),
            hulls: vec![],
            actors: vec![],
            parts: vec![],
            part_keys: vec![],
            dents: HashMap::new(),
            dent_meshes: HashMap::new(),
            part_bounds: HashMap::new(),
            render_alpha: 1.,
            glass_of: HashMap::new(),
            motion,
            live,
            last_tick: 0,
            crash_speed,
            player_crash_time: 0.,
            contacts: 0,
            checks: 0,
            crashes: 0,
            transitions: 0,
            opponent_target: 0,
            decisions_cache: Vec::new(),
            spawn_requests: Vec::new(),
            event: EventTraffic::default(),
            guide: None,
            ai_guide: None,
            police: HashMap::new(),
            police_roads: None,
            police_only: false,
            police_clock: 0.,
            police_prototypes: HashMap::new(),
        })
    }
    fn template(&mut self, inst: &Install, asset: u64) -> Result<()> {
        if !self.templates.contains_key(&asset) {
            // a traffic vehicle has a traffic stub and lane geometry; a race car (an opponent's
            // `CarOpponentSet` car) has neither and is built from its own graphics and attribute files
            let parts = match bp_traffic::graphics::parts(inst, asset) {
                Ok(parts) => parts,
                Err(traffic_error) => {
                    return match race_template(inst, asset) {
                        Ok(t) => {
                            self.templates.insert(asset, t);
                            Ok(())
                        }
                        Err(race_error) => Err(anyhow::anyhow!(
                            "{traffic_error}; as a race car: {race_error:#}"
                        )),
                    };
                }
            };
            let geometry = Geometry::load(inst, asset)?;
            let vehicle = format!("VEH_{}_GR.BIN", bp_vehicle::decode_id(asset));
            let spec = super::load_deform_spec(inst, &vehicle);
            let mass = super::load_handling(inst, &vehicle)?.mass;
            anyhow::ensure!(mass > 0. && mass.is_finite(), "invalid traffic mass");
            let ik_of_part = ik_map(parts.len(), &spec);
            self.templates.insert(
                asset,
                Template {
                    parts,
                    geometry,
                    mass,
                    spec,
                    ik_of_part,
                },
            );
        }
        Ok(())
    }
    fn insert(&mut self, actor: Actor) -> Result<()> {
        if let Some(empty) = self.actors.iter_mut().find(|a| a.is_none()) {
            *empty = Some(actor);
        } else {
            anyhow::ensure!(
                self.actors.len() < 16383,
                "traffic exceeds entity identity range"
            );
            self.actors.push(Some(actor));
        }
        Ok(())
    }
    pub fn refresh(
        &mut self,
        inst: &Install,
        centre: Vec3,
        world: &mut bp_runtime::World,
    ) -> Result<()> {
        if self.police_only {
            return Ok(());
        }
        if self.live {
            // every tick, not only on a cell change: past the budget the farthest traffic beyond the cull range goes
            let mut far: Vec<(f32, usize)> = self
                .actors
                .iter()
                .enumerate()
                .filter_map(|(slot, a)| {
                    let a = a.as_ref().filter(|a| a.car.is_none())?;
                    let d = a.matrix.w_axis.truncate().distance_squared(centre);
                    (d > TRAFFIC_FAR_CULL * TRAFFIC_FAR_CULL).then_some((d, slot))
                })
                .collect();
            // a struck traffic car stays a full physics body for good (ground queries every tick, pair tests against every
            // other body): in a pursuit dozens get bumped, so clear them out once they have had their moment
            for (slot, actor) in self.actors.iter_mut().enumerate() {
                let spent = actor.as_ref().is_some_and(|a| {
                    a.role == VehicleRole::Traffic
                        && a.body.is_some()
                        && (a.physical_age > CRASHED_TRAFFIC_MAX_AGE
                            || (a.physical_age > CRASHED_TRAFFIC_AGE
                                && a.matrix.w_axis.truncate().distance_squared(centre)
                                    > CRASHED_TRAFFIC_RANGE * CRASHED_TRAFFIC_RANGE))
                });
                if spent {
                    let entity = id(slot, actor.as_ref().unwrap().role);
                    *actor = None;
                    world.remove(entity);
                }
            }
            let traffic = self
                .actors
                .iter()
                .flatten()
                .filter(|a| a.car.is_none())
                .count();
            if traffic > TRAFFIC_BUDGET && !far.is_empty() {
                far.sort_by(|a, b| b.0.total_cmp(&a.0));
                for &(_, slot) in far.iter().take(traffic - TRAFFIC_BUDGET) {
                    if let Some(a) = self.actors[slot].take() {
                        world.remove(id(slot, a.role));
                    }
                }
            }
        }
        let hulls = self.data.pvs.hulls_for_box(centre, 195.);
        if self.hulls == hulls {
            return Ok(());
        }
        if !self.live {
            for slot in 0..self.actors.len() {
                if let Some(a) = &self.actors[slot] {
                    world.remove(id(slot, a.role));
                }
            }
            self.actors.clear();
        } else {
            // Preserve surviving cars and their identities when the player crosses cells.
            for (slot, actor) in self.actors.iter_mut().enumerate() {
                if actor.as_ref().is_some_and(|a| {
                    // a rival driven by the race AI has left its lane (the probe's is stale) and is
                    // only removed when the event releases it
                    a.car.is_none()
                        && (!hulls.contains(&a.probe.as_ref().map_or(a.born_hull, |p| p.lane.hull))
                            // a reduced world (`--city-overrides`): traffic that drove out of the kept area goes
                            || !assets::area::kept(a.matrix.w_axis.x, a.matrix.w_axis.z))
                        && (a.body.is_none()
                            || a.matrix.w_axis.truncate().distance_squared(centre) > 195. * 195.)
                }) {
                    let entity = id(slot, actor.as_ref().unwrap().role);
                    *actor = None;
                    world.remove(entity);
                }
            }
        }
        let incoming: Vec<_> = hulls
            .iter()
            .copied()
            .filter(|h| !self.live || !self.hulls.contains(h))
            .collect();
        for hull in incoming {
            let mut random = Random::new(0x5452414646494300 | hull as u64);
            for spawn in self
                .data
                .fill_driving_hull(hull, &mut random, self.event.policy())?
            {
                let ty = self.data.vehicle_types[spawn.vehicle_type as usize];
                if ty.flags != 0 && ty.trailer_flow != 0xffff {
                    continue;
                }
                let asset = self.data.assets[ty.asset as usize];
                self.template(inst, asset)?;
                let probe = if self.motion {
                    Some(LaneProbe::new(
                        &self.data,
                        spawn.lane,
                        spawn.parameter,
                        self.templates[&asset].geometry,
                    )?)
                } else {
                    None
                };
                let (h, s) = self.data.lane(spawn.lane).unwrap();
                let matrix = probe
                    .as_ref()
                    .map_or(s.sample(h, spawn.parameter)?.matrix(), |p| p.vehicle.matrix);
                if !assets::area::kept(matrix.w_axis.x, matrix.w_axis.z) {
                    continue;
                }
                self.insert(Actor {
                    asset,
                    born_hull: hull,
                    car: None,
                    car_failed: false,
                    car_blind: 0,
                    reset: RivalReset::default(),
                    probe,
                    matrix,
                    body: None,
                    crashing: false,
                    check_owner: None,
                    queue_time: 0.,
                    physical_age: 0.,
                    previous_matrix: Mat4::IDENTITY,
                    predicted_matrix: Mat4::IDENTITY,
                    draw_prev: None,
                    role: VehicleRole::Traffic,
                    damage: DamageState::default(),
                    pending_crash: None,
                    pending_wreck: false,
                    dent: None,
                    race: RaceLedger::default(),
                    unsupported_fall: 0.,
                })?;
            }
            for spawn in self.data.fill_parked_hull(
                hull,
                &mut random,
                self.event.policy(),
                ParkedPolicy {
                    allow_divergent: false,
                    camera: centre,
                },
            )? {
                let ty = self.data.vehicle_types[spawn.vehicle_type as usize];
                if ty.flags != 0 && ty.trailer_flow != 0xffff {
                    continue;
                }
                let asset = self.data.assets[ty.asset as usize];
                let parked =
                    self.data.hulls[hull as usize].parked[spawn.record as usize].spawn_matrix();
                if !assets::area::kept(parked.w_axis.x, parked.w_axis.z) {
                    continue;
                }
                self.template(inst, asset)?;
                self.insert(Actor {
                    asset,
                    born_hull: hull,
                    car: None,
                    car_failed: false,
                    car_blind: 0,
                    reset: RivalReset::default(),
                    probe: None,
                    matrix: self.data.hulls[hull as usize].parked[spawn.record as usize]
                        .spawn_matrix(),
                    body: None,
                    crashing: false,
                    check_owner: None,
                    queue_time: 0.,
                    physical_age: 0.,
                    previous_matrix: Mat4::IDENTITY,
                    predicted_matrix: Mat4::IDENTITY,
                    draw_prev: None,
                    role: VehicleRole::Traffic,
                    damage: DamageState::default(),
                    pending_crash: None,
                    pending_wreck: false,
                    dent: None,
                    race: RaceLedger::default(),
                    unsupported_fall: 0.,
                })?;
            }
        }
        self.generators.retain(|g| hulls.contains(&g.lane.hull));
        let mut phase = 0.;
        for &hi in &hulls {
            let h = &self.data.hulls[hi as usize];
            for (si, (section, flow)) in h.sections.iter().zip(&h.flows).enumerate() {
                let lane = LaneId {
                    hull: hi,
                    section: si as u8,
                };
                if flow.vehicles_per_minute > 0
                    && section.backward[0].is_none_or(|b| !hulls.contains(&b.hull))
                    && !self.generators.iter().any(|g| g.lane == lane)
                {
                    let timer =
                        emission_interval(flow.vehicles_per_minute, &mut self.random) + phase;
                    self.generators.push(Generator { lane, timer });
                    phase = (phase + 0.69999999f32).fract();
                }
            }
        }
        self.hulls = hulls;
        self.last_tick = world.tick();
        self.publish(world);
        tracing::info!(
            "traffic {}: {} active hulls, {} vehicles",
            if self.live {
                "live"
            } else if self.motion {
                "motion preview"
            } else {
                "static preview"
            },
            self.hulls.len(),
            self.actors.iter().flatten().count()
        );
        Ok(())
    }
    fn decisions(
        &self,
        player: Vec3,
        player_velocity: Vec3,
        player_right: Vec3,
        out: &mut Vec<avoidance::Decision>,
    ) -> Result<()> {
        out.resize(self.actors.len(), avoidance::Decision::normal(0.));
        out.fill(avoidance::Decision::normal(0.));
        for (i, a) in self.actors.iter().enumerate() {
            let Some(a) = a else { continue };
            let Some(p) = &a.probe else { continue };
            if a.body.is_some() || self.police.get(&i).is_some_and(|ps| !ps.lane_follow) {
                continue;
            }
            let (h, s) = self.data.lane(p.lane).unwrap();
            let f = s.sample(h, p.parameter)?;
            let at = f.forward;
            let right = f.right;
            let up = at.cross(right).normalize_or_zero();
            let mut next_distance = f32::MAX;
            let mut next_speed = f32::MAX;
            let along = s.distance(h, p.parameter)?;
            // Recovered lookahead depth is nine sections. Merge occupancy is still missing.
            let mut route = [(p.lane, 0.); 10];
            route[0] = (p.lane, -along);
            let mut route_len = 1;
            let mut offset = s.length - along;
            let mut current = s;
            for _ in 0..9 {
                let Some(next) = bp_traffic::motion::pick_split(current, &self.hulls) else {
                    break;
                };
                if route[..route_len].iter().any(|(lane, _)| *lane == next) {
                    break;
                }
                let (_, next_section) = self.data.lane(next).context("lookahead lane missing")?;
                route[route_len] = (next, offset);
                route_len += 1;
                offset += next_section.length;
                current = next_section;
            }
            for (j, b) in self.actors.iter().enumerate() {
                if i == j {
                    continue;
                }
                let Some(b) = b else { continue };
                let Some(q) = &b.probe else { continue };
                // a police car's probe is only a lane occupant while it patrols with the traffic, and then it runs
                // `lane_lead` ahead of the car itself
                let police_lead = match self.police.get(&j) {
                    Some(ps) if !ps.lane_follow => continue,
                    Some(ps) => ps.lane_lead,
                    None => 0.,
                };
                if b.body.is_some() || q.ended {
                    continue;
                }
                let Some((_, offset)) = route[..route_len].iter().find(|(lane, _)| *lane == q.lane)
                else {
                    continue;
                };
                let (h2, s2) = self.data.lane(q.lane).unwrap();
                let distance = offset + s2.distance(h2, q.parameter)? - police_lead;
                if distance <= 0. {
                    continue;
                }
                let other_geometry = self.templates[&b.asset].geometry;
                // FindNearestParamInFront's rear-to-our-front clearance; adapter excludes merges.
                let gap = distance
                    + (other_geometry.collision_offset.z - other_geometry.half_length)
                    - p.vehicle.geometry.front_distance
                    - 3.
                    - 0.5 * 3.;
                if gap < next_distance {
                    next_distance = gap.max(0.);
                    next_speed = q.speed_state.current;
                }
            }
            let diff = player - f.position;
            let dist = diff.length();
            let alignment = right.dot(player_right).abs();
            let mut rc = if dist < 150. {
                Vec4::new(
                    diff.dot(at),
                    diff.dot(up),
                    diff.normalize_or_zero()
                        .dot(at * p.speed_state.current - player_velocity),
                    diff.dot(right) * (0.5 + 0.5 * alignment),
                )
            } else {
                Vec4::splat(f32::MAX)
            };
            // Nearby promoted traffic is also an avoidance obstacle. This is a host
            // candidate gather; the source fuzzy membership rules below are unchanged.
            let mut best = if rc.x > 0. && rc.y.abs() < 5. && rc.w.abs() < 2.5 {
                dist
            } else {
                f32::MAX
            };
            for (j, b) in self.actors.iter().enumerate() {
                if i == j {
                    continue;
                }
                let Some(b) = b else { continue };
                let Some(body) = &b.body else { continue };
                let diff = body.pos - f.position;
                let distance = diff.length();
                let forward = diff.dot(at);
                let height = diff.dot(up);
                let side = diff.dot(right);
                if forward > 0.
                    && height.abs() < 5.
                    && side.abs() < 2.5
                    && distance < best
                    && distance < 150.
                {
                    best = distance;
                    rc = Vec4::new(
                        forward,
                        height,
                        diff.normalize_or_zero()
                            .dot(at * p.speed_state.current - body.lin),
                        side,
                    );
                }
            }
            let np = Vec4::new(
                f32::MAX,
                next_distance,
                if next_speed < f32::MAX {
                    p.speed_state.current - next_speed
                } else {
                    f32::MAX
                },
                player_velocity.dot(at),
            );
            let obstructed = if p.speed_state.current < 0.1 && next_distance < 15. {
                1.
            } else {
                0.
            };
            out[i] = avoidance::decide(
                rc,
                np,
                Vec4::new(a.queue_time + 1.25, obstructed, 0., f32::MAX),
                p.speed_state.current,
                s.speed,
                next_speed,
                0.5,
            );
        }
        Ok(())
    }
    /// Host collision rivals use existing streamed vehicle/lane motion, not recovered
    /// racing AI. They have race-car identities and damage/takedown lifetimes.
    /// Requests made before refresh are filled from driving actors on the first tick.
    pub fn spawn_opponents(
        &mut self,
        count: usize,
        world: &mut bp_runtime::World,
    ) -> Result<usize> {
        self.opponent_target = count.min(8);
        let mut have = self
            .actors
            .iter()
            .enumerate()
            .filter(|(slot, a)| {
                a.as_ref().is_some_and(|a| a.role == VehicleRole::Opponent)
                    && !self.police.contains_key(slot)
            })
            .count();
        for (slot, a) in self.actors.iter_mut().enumerate() {
            if have >= self.opponent_target {
                break;
            }
            let Some(a) = a else { continue };
            if a.role != VehicleRole::Traffic || a.probe.is_none() || a.body.is_some() {
                continue;
            }
            world.remove(id(slot, a.role));
            a.role = VehicleRole::Opponent;
            world.register_vehicle(id(slot, a.role), a.role);
            have += 1;
        }
        Ok(have)
    }
    /// The game-mode flags the rivals' resets read (`crate::events` forwards the mode flags here, as `World::set_mode_flags`).
    pub fn set_mode_flags(&mut self, flags: u64) {
        self.event.balance.mode_flags = flags;
    }
    /// The player's side of the rivals' reset requests the host knows: the AI section its car stands on (the ground's
    /// collision tag, `tag_ai_section`) and whether the camera looks backwards. Unset, the section is the nearest-section
    /// lookup's and the camera looks forwards.
    pub fn set_player_reset_hints(&mut self, ai_section: Option<u16>, looking_backwards: bool) {
        self.event.balance.player_section = ai_section;
        self.event.balance.player_looking_backwards = looking_backwards;
    }
    pub fn step_fixed(&mut self, car: &mut DropCar, world: &mut bp_runtime::World) -> Result<()> {
        if !self.live {
            return self.advance_to_tick(world);
        }
        let dt = 1. / 60.;
        let inst = self.inst;
        for a in self.actors.iter_mut().flatten() {
            a.draw_prev = Some(a.matrix);
        }
        if !self.police_only {
            self.refresh(self.inst, car.sim.pos(), world)?;
            self.generate(dt)?;
        }
        self.police_clock += dt;
        if self.event.recruit {
            self.spawn_opponents(self.opponent_target, world)?;
        }
        let (opponents_frozen, destination) = (self.event.frozen, self.event.destination);
        let player_pos = car.sim.pos();
        let player_velocity = car.sim.lin_vel();
        // everything a rival could avoid: the other cars (traffic, rivals) and the player, on the ground plane
        // every car's footprint on the ground plane (slot, centre, unit forward, half width, half length), the
        // player's included: a rival joining the grid steps clear of all of them
        let mut footprints: Vec<(Option<usize>, glam::Vec2, glam::Vec2, f32, f32)> = self
            .actors
            .iter()
            .enumerate()
            .filter_map(|(slot, a)| {
                let a = a.as_ref()?;
                let t = self.templates.get(&a.asset)?;
                let c = a.matrix.transform_point3(t.geometry.collision_offset);
                let f = glam::Vec2::new(a.matrix.z_axis.x, a.matrix.z_axis.z)
                    .normalize_or(glam::Vec2::Y);
                Some((
                    Some(slot),
                    glam::Vec2::new(c.x, c.z),
                    f,
                    t.geometry.half_extent.x,
                    t.geometry.half_extent.z,
                ))
            })
            .collect();
        {
            let axes = Mat3::from_quat(car.sim.rot());
            let f = glam::Vec2::new(axes.z_axis.x, axes.z_axis.z).normalize_or(glam::Vec2::Y);
            footprints.push((
                None,
                glam::Vec2::new(player_pos.x, player_pos.z),
                f,
                car.half_extents.x,
                car.half_extents.z,
            ));
        }
        let nearby_all: Vec<(usize, bp_ai::steering_fan::NearbyVehicle)> = self
            .actors
            .iter()
            .enumerate()
            .filter_map(|(slot, a)| {
                let a = a.as_ref()?;
                let velocity = a
                    .car
                    .as_ref()
                    .map(|c| c.body.lin)
                    .or_else(|| a.probe.as_ref().map(|p| p.vehicle.velocity))
                    .unwrap_or(Vec3::ZERO);
                let position = a.matrix.w_axis.truncate();
                let kind = if a.role == VehicleRole::Opponent {
                    bp_ai::steering_fan::NearbyKind::Ai
                } else {
                    bp_ai::steering_fan::NearbyKind::Traffic
                };
                Some((
                    slot,
                    bp_ai::steering_fan::NearbyVehicle {
                        velocity: glam::Vec2::new(velocity.x, velocity.z),
                        centre: glam::Vec2::new(position.x, position.z),
                        kind,
                    },
                ))
            })
            .collect();
        // `AIModule::UpdateOneProximityIndex` reads every rival's distance to the player
        let opponent_distances: HashMap<usize, f32> = self
            .actors
            .iter()
            .enumerate()
            .filter_map(|(slot, a)| {
                let a = a.as_ref()?;
                (a.role == VehicleRole::Opponent)
                    .then(|| (slot, a.matrix.w_axis.truncate().distance(player_pos)))
            })
            .collect();
        // the player's aggression facts (`AICar` reads of the player car the rival's machine compares against)
        let player_forward = Mat3::from_quat(car.sim.rot()).z_axis;
        let player_aggr = bp_ai::aggression::AggrCar {
            position: player_pos,
            right: Mat3::from_quat(car.sim.rot()).x_axis,
            useful_direction: useful_direction(player_velocity, player_forward),
            direction: player_forward,
            speed: player_velocity.length(),
            style: bp_ai::aggression::STYLE_RACE,
            in_range: true,
            is_player: true,
            driven_by_player: true,
            crashing: car.sim.faithful().is_some_and(|c| c.crash.crashing),
            touching_player: false,
            on_start_line: false,
            proximity_index: 0,
            relative_location: 0,
            distance_to_checkpoint: f32::MAX,
            schedule_offset: 0.,
            decent_speed: MAX_PLAYER_SPEED * 0.55,
            aggressiveness: bp_ai::aggression::Aggressiveness::default(),
        };
        self.event
            .balance
            .balancer
            .update(car.sim.faithful().is_some_and(|c| c.crash.crashing), dt);
        self.event
            .balance
            .reset
            .age(self.event.balance.balancer.race_time());
        while self.event.balance.player_next + 1 < self.event.route.len()
            && player_pos.distance(self.event.route[self.event.balance.player_next]) < ROUTE_REACHED
        {
            self.event.balance.player_next += 1;
        }
        // Register/snapshot before recording contacts; retired identities are removed.
        self.publish(world);
        let player_right = Mat3::from_quat(car.sim.rot()).x_axis;
        let mut decisions = std::mem::take(&mut self.decisions_cache);
        self.decisions(
            car.sim.pos(),
            car.sim.lin_vel(),
            player_right,
            &mut decisions,
        )?;
        // the player's side of the rivals' reset requests (`AICar` of `mePlayerGlobalRaceCarIndex`): its position, heading,
        // AI section and camera direction (the host's stand-ins where it does not know them: see `set_player_reset_hints`)
        let reset_player = PlayerFrame {
            position: player_pos,
            direction: Mat3::from_quat(car.sim.rot()).z_axis,
            section: self
                .event
                .balance
                .player_section
                .or_else(|| self.event.balance.lookup.nearest(player_pos)),
            route: None,
            next_route_node: 0,
            reset_section: None,
            looking_backwards: self.event.balance.player_looking_backwards,
        };
        for (slot, actor) in self.actors.iter_mut().enumerate() {
            let Some(a) = actor else { continue };
            a.previous_matrix = a.matrix;
            let t = &self.templates[&a.asset];
            let is_police = self.police.contains_key(&slot);
            if a.crashing {
                if let Some(ps) = self.police.get_mut(&slot) {
                    if !ps.wrecked {
                        tracing::info!("police: unit {} in slot {slot} crashed out at {:.0?} ({:?}, {:.0} m/s, damage {:.2})", ps.unit, a.matrix.w_axis.truncate(), a.pending_crash.map(|(c, _)| c), a.car.as_ref().map_or(0., |c| c.body.lin.length()), a.damage.total);
                    }
                    ps.wrecked = true;
                }
            }
            if a.car.is_some() {
                if a.crashing && a.reset.clock.is_none() && !is_police {
                    // a wrecked rival stops driving but stays a physics car in its crash state (rolls, scrubs and
                    // tumbles like the player's wreck); the crash clock runs until the reset-on-track
                    tracing::info!("race ai: rival in slot {slot} is wrecked at {:.0?}; it crashes as a physics car", a.matrix.w_axis.truncate());
                    a.reset.was_driven = true;
                    a.reset.clock = Some(vehicle_sim::crash_state::CrashClock::new(
                        vehicle_sim::crash_state::AI_CRASH_TIME,
                        vehicle_sim::crash_state::MAX_CRASH_EXTENSIONS_FREE_ROAM,
                    ));
                }
                if let Some(c) = a.car.as_mut() {
                    if a.crashing && !c.crash.crashing {
                        let (at, normal) =
                            (c.body.pos, a.pending_crash.map_or(Vec3::Y, |(_, d)| -d));
                        c.set_crashing(None, normal, at);
                    }
                    if let Some(b) = a.body.take() {
                        // a contact (player, traffic) was resolved on a temporary body: keep its impulse
                        c.body.lin = b.lin;
                        c.body.ang = b.ang;
                    }
                }
            }
            if a.reset.was_driven && a.crashing && !is_police {
                // the crash exit's reset-on-track (`ComputeInitialCoordinatesStandard` at the section the
                // car was last on): back on the road, undamaged, at rest
                let (speed_mph, spin) = a
                    .car
                    .as_ref()
                    .map(|c| &c.body)
                    .or(a.body.as_ref())
                    .map_or((0., 0.), |b| (b.lin.length() / 0.44704, b.ang.length()));
                let over = a
                    .reset
                    .clock
                    .as_mut()
                    .is_none_or(|k| k.tick(dt, speed_mph, spin));
                if over {
                    let wreck = a.matrix.w_axis.truncate();
                    // the crash exit's request (BrnRaceCarEntityModule_CrashExit.cpp:550-576): type 1 standard at the crash
                    // reset speed (50 mph, engine running, offline: KF_RESET_ON_TRACK_SPEED); an AI car while the game mode
                    // carries AI_RESET_ON_TRACK_BEHIND goes back behind the player at -50 m instead (type 3, Road Rage)
                    let road_rage = self.event.balance.mode_flags
                        & bp_events::modes::road_rage::flags::AI_RESET_ON_TRACK_BEHIND
                        != 0;
                    let kind = if road_rage {
                        ResetType::BehindPlayerRoadRage
                    } else {
                        ResetType::Standard
                    };
                    let distance = if road_rage { -50. } else { 0. };
                    let near = rival_neighbours(
                        &nearby_all,
                        slot,
                        a.reset.last_good,
                        player_pos,
                        player_velocity,
                    );
                    let request = Request {
                        kind,
                        distance,
                        speed: PLAYER_CRASH_RESET_SPEED,
                        car_index: slot as i32,
                        standard: a.reset.section.map(|rs| (rs, a.reset.last_good)),
                        nearby: Some(near.as_slice()),
                    };
                    let resolved = rival_request(
                        &self.event.balance,
                        &mut self.random,
                        &reset_player,
                        &request,
                    );
                    let succeeded = resolved.is_some();
                    // a failed request answers with the car's own reset coordinates (`GetResetCoords`), not with nothing
                    let pose = resolved.unwrap_or_else(|| failure_pose(&a.reset, a.matrix));
                    {
                        if succeeded && kind != ResetType::Standard {
                            // ProcessResetOnTrackRequest's non-standard arm: the car's route is dropped and planned again
                            self.event.balance.plans.remove(&slot);
                        }
                        // ++miResetCount runs on both arms; only a placed request joins the recent-reset ring
                        if succeeded {
                            self.event
                                .balance
                                .reset
                                .push(pose.position, self.event.balance.balancer.race_time());
                        } else {
                            self.event.balance.reset.count_failed_request();
                        }
                        let yaw = pose.direction.x.atan2(pose.direction.z);
                        let placed = Mat4::from_rotation_translation(
                            glam::Quat::from_rotation_y(yaw),
                            pose.position,
                        );
                        match rival_car(
                            inst,
                            a.asset,
                            placed,
                            pose.direction * PLAYER_CRASH_RESET_SPEED,
                        ) {
                            Ok(fresh) => {
                                a.reset.count += 1;
                                a.reset.was_driven = false;
                                a.reset.clock = None;
                                tracing::info!("race ai: wrecked rival in slot {slot} at {wreck:.0?} reset on section {} at {:.0?} (reset {})", pose.section, pose.position, a.reset.count);
                                a.car = Some(fresh);
                                a.body = None;
                                a.crashing = false;
                                a.pending_crash = None;
                                a.pending_wreck = false;
                                a.damage = DamageState::default();
                                a.dent = None;
                                a.matrix = placed;
                                a.previous_matrix = placed;
                                if let Some(p) = a.probe.as_mut() {
                                    p.vehicle.matrix = placed;
                                    p.vehicle.velocity = Vec3::ZERO;
                                }
                            }
                            Err(e) => tracing::warn!(
                                "race ai: wrecked rival in slot {slot} reset failed: {e:#}"
                            ),
                        }
                    }
                }
            }
            if let Some(body) = &mut a.body {
                a.physical_age += dt;
                if let Some(mut result) = step_physical(
                    body,
                    t.geometry.half_extent,
                    dt,
                    a.crashing,
                    &car.ground,
                    id(slot, a.role).word(),
                    world.tick(),
                ) {
                    let out = hurt(
                        &mut a.damage,
                        &mut a.dent,
                        t,
                        body,
                        &result,
                        0,
                        DamageConfig::default(),
                        a.crashing,
                    );
                    result.damage[0] = out.damage;
                    world.record_collision_with_masses(result, [t.mass, 0.]);
                    if out.should_crash && !a.crashing {
                        a.crashing = true;
                        a.pending_crash = Some((CrashCause::World, -result.normal));
                    }
                    if out.became_wrecked {
                        a.pending_wreck = true;
                    }
                }
                // Conservative host off-road loss: a sustained falling rival with
                // no road within 12 m. Ordinary grounded contacts/jumps do not
                // close the life merely because a tyre briefly leaves the road.
                if a.role == VehicleRole::Opponent && !a.crashing {
                    let supported = car
                        .ground
                        .raycast(body.pos.to_array(), [0., -1., 0.], 12.)
                        .is_some();
                    a.unsupported_fall = if !supported && body.lin.y < -2. {
                        a.unsupported_fall + dt
                    } else {
                        0.
                    };
                    if a.unsupported_fall > 1.5 && body.lin.y < -15. {
                        a.crashing = true;
                        a.pending_crash = Some((
                            CrashCause::OffRoad,
                            Vec3::new(body.lin.x, 0., body.lin.z).normalize_or_zero(),
                        ));
                    }
                }
                if phase_log_enabled() {
                    phase_log(
                        world.tick(),
                        slot,
                        a.role,
                        "body",
                        a.crashing,
                        body.pos,
                        body.rot,
                        t.geometry.half_extent,
                        body.lin,
                        &car.ground,
                    );
                }
                update_matrix(a, t);
            } else if let Some(p) = &mut a.probe {
                if a.role == VehicleRole::Opponent
                    && !is_police
                    && (opponents_frozen || self.event.held_back.contains(&slot))
                {
                    // the event holds its grid (countdown / results), or Road Rage holds this rival
                    // back (`OpponentAllowed` false): it stays where it is
                    continue;
                }
                let before = p.transitions;
                let lane_before = p.lane;
                // a driven car's pose is its own (a lane-patrolling police car's probe runs ahead of it)
                let here = if a.car.is_some() {
                    a.matrix.w_axis.truncate()
                } else {
                    p.vehicle.matrix.w_axis.truncate()
                };
                // Road Rage (`UpdateRoadRageMadnessAction`): the rival's ROAD_RAGE aggression machine aims it at the
                // player (or its lineup point beside the player) and sets the speed it asks for
                let rage_aim = match self.event.madness.get(&slot).copied() {
                    Some(madness) if a.role == VehicleRole::Opponent => {
                        let forward = p.vehicle.matrix.z_axis.truncate();
                        let velocity = p.vehicle.velocity;
                        let rival = bp_ai::aggression::AggrCar {
                            position: here,
                            right: p.vehicle.matrix.x_axis.truncate(),
                            useful_direction: useful_direction(velocity, forward),
                            direction: forward,
                            speed: velocity.dot(forward),
                            style: bp_ai::aggression::STYLE_ROAD_RAGE,
                            in_range: here.distance(player_pos) < AI_IN_RANGE_DISTANCE,
                            is_player: false,
                            driven_by_player: false,
                            crashing: a.crashing,
                            touching_player: a.race.last_contacted == Some(0)
                                && a.race.time_since_contact < dt,
                            on_start_line: false,
                            proximity_index: proximity_index(
                                &opponent_distances,
                                here.distance(player_pos),
                            ),
                            relative_location: if (here - player_pos).dot(player_forward) > 0. {
                                3
                            } else {
                                2
                            },
                            distance_to_checkpoint: f32::MAX,
                            schedule_offset: 0.,
                            decent_speed: MAX_PLAYER_SPEED * 0.5,
                            aggressiveness: bp_ai::aggression::Aggressiveness::road_rage(madness),
                        };
                        let aggression = self.event.rage.entry(slot).or_default();
                        Some(road_rage_step(
                            aggression,
                            &mut self.event.rage_rng,
                            &rival,
                            &player_aggr,
                            dt,
                        ))
                    }
                    _ => None,
                };
                // the next route waypoint (OpponentRoute), else the destination (OpponentDestination)
                let opponent = if a.role == VehicleRole::Opponent {
                    self.event.balance.opponent.get(&slot).copied()
                } else {
                    None
                };
                let target = if let Some((aim, _)) = rage_aim {
                    Some(aim)
                } else if a.role == VehicleRole::Opponent && !self.event.route.is_empty() {
                    let next = self.event.route_next.entry(slot).or_insert(0);
                    while *next + 1 < self.event.route.len()
                        && here.distance(self.event.route[*next]) < ROUTE_REACHED
                    {
                        if let Some(i) = opponent {
                            self.event
                                .balance
                                .balancer
                                .on_opponent_reached_checkpoint(i, *next as i32);
                        }
                        self.event.balance.plans.remove(&slot);
                        *next += 1;
                    }
                    Some(self.event.route[*next])
                } else {
                    destination
                };
                // race AI: the rubber band's target speed along the lane route to the next waypoint
                p.speed_override = rage_aim.map(|(_, speed)| speed);
                // police units: `bp_police` orders, driven by the retail AIDriver over the AI sections (`traffic::police`)
                let mut controls: Option<bp_ai::driver::Controls> = None;
                if let Some(ps) = self.police.get_mut(&slot) {
                    let here2 = glam::Vec2::new(here.x, here.z);
                    let nearby: Vec<_> = nearby_all
                        .iter()
                        .filter(|(s, v)| *s != slot && v.centre.distance(here2) < 80.)
                        .map(|(_, v)| *v)
                        .chain(std::iter::once(bp_ai::steering_fan::NearbyVehicle {
                            velocity: glam::Vec2::new(player_velocity.x, player_velocity.z),
                            centre: glam::Vec2::new(player_pos.x, player_pos.z),
                            kind: bp_ai::steering_fan::NearbyKind::Player,
                        }))
                        .collect();
                    let m = a.matrix;
                    let velocity = a.car.as_ref().map_or(p.vehicle.velocity, |c| c.body.lin);
                    let in_air = a.car.as_ref().is_some_and(|c| {
                        c.susp.wheels.iter().all(|w| !w.contact.on_ground)
                            && c.body.lin.length() > 4.5
                    });
                    // a patrol with its lights off drives with the traffic: its order this tick follows its lane probe
                    let lane = if a.car.is_some() && !a.crashing {
                        ps.lane_order(
                            &self.data,
                            &self.hulls,
                            p,
                            decisions[slot],
                            self.police_clock,
                            dt,
                            here,
                            velocity,
                            m.z_axis.truncate(),
                            &nearby,
                        )
                    } else {
                        ps.lane_follow = false;
                        None
                    };
                    let given = ps.order;
                    if let Some(order) = lane {
                        ps.order = order;
                    }
                    controls = ps.controls(
                        self.police_roads.as_ref(),
                        self.police_clock,
                        dt,
                        here,
                        velocity,
                        m.z_axis.truncate(),
                        m.x_axis.truncate(),
                        a.crashing,
                        in_air,
                        &nearby,
                    );
                    ps.order = given;
                }
                // `Some(speed)`: the stuck sweep asks for a standard reset at this speed
                let mut stuck_reset: Option<f32> = None;
                if let (Some(i), Some(dest)) = (opponent, target) {
                    let bal = &mut self.event.balance;
                    if bal.balancer.in_race() {
                        if !bal.plans.contains_key(&slot) {
                            // a driven car has left the lane network: its route is the AI-section one alone
                            let found = bp_traffic::route::find_route(&self.data, p.lane, dest)
                                .or_else(|| a.car.is_some().then(Vec::new));
                            if found.is_none() && world.tick() % 120 == 0 {
                                tracing::debug!(
                                    "race ai: no lane route for rival {i} from {:?} to {dest:.0?}",
                                    p.lane
                                );
                            }
                            if let Some(lanes) = found {
                                let mut plan = build_plan(&self.data, lanes);
                                // retail route nodes: the AI-section A* from the car to the checkpoint
                                let checkpoint =
                                    self.event.route_next.get(&slot).copied().unwrap_or(0);
                                let blocks = bal
                                    .block_sections
                                    .get(checkpoint)
                                    .map(Vec::as_slice)
                                    .unwrap_or(&[]);
                                let quality = if blocks.is_empty() {
                                    bp_ai::astar::Quality::Low
                                } else {
                                    bp_ai::astar::Quality::Medium
                                };
                                if let Some(route) = bp_ai::router::find_route_between(
                                    &bal.sections,
                                    &bal.lookup,
                                    here,
                                    dest,
                                    quality,
                                    bal.distance_function,
                                    blocks,
                                ) {
                                    plan.nodes = route
                                        .nodes()
                                        .iter()
                                        .map(|n| bp_events::balance::RouteNode {
                                            position: n.position(),
                                            speed_class: bal
                                                .sections
                                                .get(n.section as usize)
                                                .map_or(UNKNOWN_SPEED_CLASS, |s| s.speed),
                                            distance_to_checkpoint: n.distance_to_checkpoint,
                                        })
                                        .collect();
                                    plan.ai = !plan.nodes.is_empty();
                                    let mut driver =
                                        bp_ai::driver::AiDriver::with_centre_line_ahead(
                                            bal.sections.clone(),
                                            0.99,
                                        );
                                    // rivals may drift unless `BP_AI_DRIFT=0` (see `ai_drift_enabled`)
                                    driver.allow_drift = ai_drift_enabled();
                                    plan.driver = Some(driver);
                                    plan.route = Some(route);
                                }
                                let first = plan
                                    .nodes
                                    .first()
                                    .map_or(glam::Vec2::new(here.x, here.z), |n| n.position);
                                let distance =
                                    plan.nodes.first().map_or(0., |n| n.distance_to_checkpoint)
                                        + glam::Vec2::new(here.x, here.z).distance(first);
                                bal.balancer.update_opponent_route(
                                    i,
                                    glam::Vec2::new(here.x, here.z),
                                    &plan.nodes,
                                    distance,
                                );
                                bal.plans.insert(slot, plan);
                            }
                        }
                        if let Some(plan) = bal.plans.get_mut(&slot) {
                            let node = if plan.ai {
                                let here2 = glam::Vec2::new(here.x, here.z);
                                // AICar::MoveToSectionOnRoute (BrnAICar_Update.cpp:485): the next node is the route node, from 4
                                // behind to 32 ahead, whose section is the car's best section. The host's 20 m radius alone left
                                // a car that passed a node wide on that node for good, and its racing line cache ran out ahead.
                                let on_route =
                                    plan.route.as_ref().zip(bal.lookup.nearest(here)).and_then(
                                        |(route, best)| {
                                            let last = (plan.next + 32)
                                                .min(route.node_count().saturating_sub(1));
                                            (plan.next.saturating_sub(4)..=last).find(|&k| {
                                                route.node(k).is_some_and(|n| n.section == best)
                                            })
                                        },
                                    );
                                match on_route {
                                    Some(k) => {
                                        plan.next = k.min(plan.nodes.len().saturating_sub(1))
                                    }
                                    None => {
                                        while plan.next + 1 < plan.nodes.len()
                                            && here2.distance(plan.nodes[plan.next].position)
                                                < AI_NODE_REACHED
                                        {
                                            plan.next += 1;
                                        }
                                    }
                                }
                                plan.next
                            } else {
                                plan.lanes.iter().position(|&l| l == p.lane).unwrap_or(0)
                            };
                            let route = &self.event.route;
                            let next = self
                                .event
                                .route_next
                                .get(&slot)
                                .copied()
                                .unwrap_or(0)
                                .min(route.len().saturating_sub(1));
                            // AICar::UpdateRaceDistance: same checkpoint -> the difference of the
                            // distances to it; otherwise a synthetic gap by checkpoint order
                            let ahead = if next == bal.player_next {
                                player_pos.distance(route[next]) - here.distance(route[next])
                            } else if next > bal.player_next {
                                bp_events::balance::RACE_DISTANCE_AHEAD_GAP
                            } else {
                                bp_events::balance::RACE_DISTANCE_BEHIND_GAP
                            };
                            let input = bp_events::balance::CarInput {
                                opponent_index: i,
                                next_node: node,
                                next_node_data: plan.nodes.get(node).copied(),
                                in_range: here.distance(player_pos) < AI_IN_RANGE_DISTANCE,
                                ahead_of_player: ahead > 0.,
                                distance_ahead_of_player: ahead,
                                max_player_speed: MAX_PLAYER_SPEED,
                            };
                            let mut speed = bal.balancer.target_speed(&input);
                            // HOST (not retail): retail race cars out-brake these traffic-vehicle cars, so the
                            // speed to carry past each upcoming node is limited by what the car can shed
                            // before reaching it (`AI_BRAKING_DECELERATION`), over the next `AI_BRAKE_LOOKAHEAD` m
                            let mut distance = glam::Vec2::new(here.x, here.z).distance(
                                plan.nodes
                                    .get(node)
                                    .map_or(glam::Vec2::new(here.x, here.z), |n| n.position),
                            );
                            for k in node + 1..plan.nodes.len() {
                                distance +=
                                    plan.nodes[k - 1].position.distance(plan.nodes[k].position);
                                if distance > AI_BRAKE_LOOKAHEAD {
                                    break;
                                }
                                let ahead = bp_events::balance::CarInput {
                                    next_node: k,
                                    next_node_data: plan.nodes.get(k).copied(),
                                    ..input
                                };
                                let allowed = (bal.balancer.target_speed(&ahead).powi(2)
                                    + 2. * AI_BRAKING_DECELERATION * distance)
                                    .sqrt();
                                speed = speed.min(allowed);
                            }
                            // the retail driver, run every tick over the rival's AI route; its controls drive
                            // the rival's physics car (below)
                            if let (Some(driver), Some(route)) =
                                (plan.driver.as_mut(), plan.route.as_ref())
                            {
                                let here2 = glam::Vec2::new(here.x, here.z);
                                let nearby: Vec<_> = nearby_all
                                    .iter()
                                    .filter(|(s, v)| *s != slot && v.centre.distance(here2) < 80.)
                                    .map(|(_, v)| *v)
                                    .chain(std::iter::once(bp_ai::steering_fan::NearbyVehicle {
                                        velocity: glam::Vec2::new(
                                            player_velocity.x,
                                            player_velocity.z,
                                        ),
                                        centre: glam::Vec2::new(player_pos.x, player_pos.z),
                                        kind: bp_ai::steering_fan::NearbyKind::Player,
                                    }))
                                    .collect();
                                let matrix = &p.vehicle.matrix;
                                let (forward, right) =
                                    (matrix.z_axis.truncate(), matrix.x_axis.truncate());
                                if bal.balancer.race_time() > 0.
                                    && driver.behaviour == bp_ai::driver::Behaviour::StartLine
                                {
                                    driver.set_behaviour(bp_ai::driver::Behaviour::Cruising);
                                }
                                let schedule = bal.balancer.schedule_offset(&input)[0];
                                let driver_input = bp_ai::driver::DriverInput {
                                    dt,
                                    car: bp_ai::steering_fan::FanCar {
                                        position: here,
                                        velocity: p.vehicle.velocity,
                                        direction: forward,
                                        right,
                                    },
                                    speed: p.vehicle.velocity.dot(forward),
                                    crashing: a.crashing,
                                    // no wheel on the road while still moving; a car at rest on its roof is stuck, not flying
                                    in_air: a.car.as_ref().is_some_and(|c| {
                                        c.susp.wheels.iter().all(|w| !w.contact.on_ground)
                                            && c.body.lin.length() > 4.5
                                    }),
                                    route,
                                    next_route_node: plan.next,
                                    best_section: bal.lookup.nearest(here),
                                    desired_speed: speed,
                                    race_timer: bal.balancer.race_time(),
                                    nearby: &nearby,
                                    schedule_offset: schedule,
                                    distance_ahead_of_player: ahead,
                                    opponent_index: i as i32,
                                    relative_location: if ahead > 0. { 3 } else { 2 },
                                    // HOST: a slide the car fell into (brake over 0.1 with steering over 0.1 starts a drift) is
                                    // not an AI drift unless the driver started one (`StartDrift`). Counted as one, the driver's drift
                                    // arm holds full throttle until the line ahead straightens, i.e. into the corner it was braking for.
                                    is_drifting: driver.drift_state
                                        != bp_ai::driver::DriftState::NormalDriving
                                        && a.car.as_ref().is_some_and(|c| {
                                            c.drift
                                                .as_ref()
                                                .is_some_and(|(_, state)| state.is_drifting())
                                        }),
                                    aggression: if ai_aggression_enabled() {
                                        let rival = bp_ai::aggression::AggrCar {
                                            position: here,
                                            right,
                                            useful_direction: useful_direction(
                                                p.vehicle.velocity,
                                                forward,
                                            ),
                                            direction: forward,
                                            speed: p.vehicle.velocity.dot(forward),
                                            style: bp_ai::aggression::STYLE_RACE,
                                            in_range: here.distance(player_pos)
                                                < AI_IN_RANGE_DISTANCE,
                                            is_player: false,
                                            driven_by_player: false,
                                            crashing: a.crashing,
                                            touching_player: a.race.last_contacted == Some(0)
                                                && a.race.time_since_contact < dt,
                                            on_start_line: driver.behaviour
                                                == bp_ai::driver::Behaviour::StartLine,
                                            proximity_index: proximity_index(
                                                &opponent_distances,
                                                here.distance(player_pos),
                                            ),
                                            relative_location: if ahead > 0. { 3 } else { 2 },
                                            distance_to_checkpoint: plan
                                                .nodes
                                                .get(node)
                                                .map_or(0., |n| n.distance_to_checkpoint),
                                            schedule_offset: schedule,
                                            decent_speed: MAX_PLAYER_SPEED * 0.55,
                                            // AICar::OnModeStart: the race rival's level follows its rank (HOST_RANK_NORMALISED)
                                            aggressiveness:
                                                bp_ai::aggression::Aggressiveness::race_rival(
                                                    bp_events::modes::race::HOST_RANK_NORMALISED,
                                                ),
                                        };
                                        Some(bp_ai::driver::AggressionInput {
                                            car: rival,
                                            player: Some(player_aggr),
                                        })
                                    } else {
                                        None
                                    },
                                };
                                let c = driver.update(&driver_input);
                                // `BP_AI_TICKLOG=1`: one line per rival per tick (pose, speed, controls, fan, behaviour, drift,
                                // look-ahead, racing-line cache) to stderr, for diagnosing the driving
                                if std::env::var_os("BP_AI_TICKLOG").is_some() {
                                    let fwd =
                                        Vec3::new(forward.x, 0., forward.z).normalize_or_zero();
                                    let vel =
                                        Vec3::new(p.vehicle.velocity.x, 0., p.vehicle.velocity.z);
                                    let slip = if vel.length() > 2. {
                                        fwd.cross(vel.normalize()).y.asin()
                                    } else {
                                        0.
                                    };
                                    eprintln!("TICK t{} r{i} pos {:.1} {:.1} spd {:.1} slip {:+.2} want {:.1} bal {:.1} st {:+.2} ang {:+.2} acc {:.2} brk {:.2} hb {} bst {} best {} mode {:?} beh {:?} node {}/{} road% {:.2} stk {:.1} air {} crash {} drift {:?} dang {:+.2} brkang {:.2} pfa74 {} cache {}..{} at {}",
                                        world.tick(), here.x, here.z, driver_input.speed, slip, driver.desired_speed, speed, c.steering, driver.calculated_steering_angle, c.accelerator, c.brake, c.hand_brake as u8, c.boost as u8, driver.fan.best_index(), driver.fan.bias_mode, driver.behaviour, plan.next, plan.nodes.len(), driver.line.road_position_as_percentage(glam::Vec2::new(here.x, here.z)), driver.stuck_time, driver_input.in_air as u8, driver_input.crashing as u8, driver.drift_state, driver.angle_for_drift, driver.angle_to_braking_target, driver.line.point_far_ahead(74., glam::Vec2::new(here.x, here.z)).is_some() as u8, driver.line.first_section_in_cache, driver.line.last_section_in_cache, driver.line.last_known_section);
                                }
                                controls = Some(c);
                                // AICar::UpdateResetOnTrackSection: refreshed while the car is on the road
                                if !a.crashing && !driver_input.in_air {
                                    let direction = Vec3::new(forward.x, 0., forward.y);
                                    let pair = bp_ai::reset::section_from_route(
                                        &bal.sections,
                                        route,
                                        plan.next,
                                    )
                                    .or_else(|| {
                                        bal.lookup.nearest(here).and_then(|s| {
                                            bp_ai::reset::section_from_current(
                                                &bal.sections,
                                                s,
                                                direction,
                                                false,
                                            )
                                        })
                                    });
                                    if pair.is_some() {
                                        a.reset.section = pair;
                                    }
                                    a.reset.last_good = here;
                                    if a.reset.section.is_some() {
                                        record_reset_transform(&mut a.reset.ring, here, forward);
                                    }
                                }
                                // AIModule::ProcessRequestInterface's stuck sweep: IsStuck -> standard reset request
                                // HOST watchdog: a car wedged nose-first while facing along its route loops CRUISING ->
                                // SLOW_TURN -> CRUISING every 2 s (`DoSlowTurnBehaviour` sees it facing the route and zeroes
                                // mfStuckTime), so IsStuck never passes 5 s. Measured: a rival sat at 0 m/s on full throttle
                                // for the last 25 s of a race on junction 481033.
                                plan.slow_time = if driver_input.speed.abs() < AI_WATCHDOG_SPEED
                                    && !a.crashing
                                {
                                    plan.slow_time + dt
                                } else {
                                    0.
                                };
                                let wedged = plan.slow_time > AI_WATCHDOG_TIME
                                    && bal.balancer.race_time() > AI_WATCHDOG_RACE_FREE_TIME;
                                if (wedged || driver.is_stuck(bal.balancer.race_time(), true))
                                    && !a.crashing
                                {
                                    driver.stuck_time = 0.;
                                    plan.slow_time = 0.;
                                    stuck_reset =
                                        Some(bp_ai::reset::STUCK_RESET_SPEED_RACE.min(speed));
                                }
                                if world.tick() % 120 == 0 {
                                    tracing::debug!(
                                        "race ai: rival {i} driver {:?} steer {:+.2} accel {:.2} brake {:.2} boost {} desired {:.1} (balancer {speed:.1}) m/s, speed {:.1}, fan mode {:?} best ray {}, line {}",
                                        driver.behaviour,
                                        c.steering,
                                        c.accelerator,
                                        c.brake,
                                        c.boost,
                                        driver.desired_speed,
                                        driver_input.speed,
                                        driver.fan.bias_mode,
                                        driver.fan.best_index(),
                                        driver.is_racing_line_initialised
                                    );
                                }
                            }
                            if world.tick() % 120 == 0 {
                                tracing::debug!("race ai: rival {i} slot {slot} node {node}/{} class {:?} target {speed:.1} m/s (current {:.1}), {:.0} m ahead of player, clock {:.1} s", plan.nodes.len(), plan.nodes.get(node).map(|n| n.speed_class), p.speed_state.current, ahead, bal.balancer.race_time());
                            }
                            p.speed_override = Some(speed);
                        }
                    }
                }
                if controls.is_some()
                    && a.car.is_none()
                    && !a.car_failed
                    && !a.crashing
                    && a.body.is_none()
                {
                    // the grid can put cars closer than their length: step clear of every other car first, or the
                    // collision code resolves the overlap as a violent shove
                    let placed = clear_of_others(
                        p.vehicle.matrix,
                        t.geometry.half_extent,
                        t.geometry.collision_offset,
                        &footprints,
                        slot,
                    );
                    if placed.w_axis != p.vehicle.matrix.w_axis {
                        tracing::info!("race ai: rival in slot {slot} moved {:.1} m along its heading to clear the cars around it", placed.w_axis.truncate().distance(p.vehicle.matrix.w_axis.truncate()));
                    }
                    match rival_car(inst, a.asset, placed, p.vehicle.velocity) {
                        Ok(built) => {
                            tracing::info!(
                                "race ai: rival in slot {slot} is now a physics car ({})",
                                bp_vehicle::decode_id(a.asset)
                            );
                            a.car = Some(built);
                            a.matrix = placed;
                            a.previous_matrix = placed;
                            p.vehicle.matrix = placed;
                        }
                        Err(e) => {
                            tracing::warn!("race ai: no physics car for rival in slot {slot} ({e:#}); it keeps its lane");
                            a.car_failed = true;
                        }
                    }
                }
                if let (Some(speed), true) = (stuck_reset, a.car.is_some()) {
                    // AIModule::ProcessRequestInterface's stuck sweep: a standard request with the race's stuck distance
                    // (`speed` is the rival's target capped at the stuck speed: a host choice, UNCERTAIN)
                    let near = rival_neighbours(
                        &nearby_all,
                        slot,
                        a.reset.last_good,
                        player_pos,
                        player_velocity,
                    );
                    let request = Request {
                        kind: ResetType::Standard,
                        distance: STUCK_RESET_DISTANCE_RACE,
                        speed,
                        car_index: slot as i32,
                        standard: a.reset.section.map(|rs| (rs, a.reset.last_good)),
                        nearby: Some(near.as_slice()),
                    };
                    let resolved = rival_request(
                        &self.event.balance,
                        &mut self.random,
                        &reset_player,
                        &request,
                    );
                    let succeeded = resolved.is_some();
                    let pose = resolved.unwrap_or_else(|| failure_pose(&a.reset, a.matrix));
                    if succeeded {
                        self.event
                            .balance
                            .reset
                            .push(pose.position, self.event.balance.balancer.race_time());
                    } else {
                        self.event.balance.reset.count_failed_request();
                    }
                    let yaw = pose.direction.x.atan2(pose.direction.z);
                    let placed = Mat4::from_rotation_translation(
                        glam::Quat::from_rotation_y(yaw),
                        pose.position,
                    );
                    match rival_car(inst, a.asset, placed, pose.direction * speed) {
                        Ok(fresh) => {
                            a.reset.count += 1;
                            tracing::info!("race ai: rival in slot {slot} stuck at {:.0?}: reset on section {} at {:.0?}, {speed:.1} m/s (reset {})", a.reset.last_good, pose.section, pose.position, a.reset.count);
                            a.car = Some(fresh);
                            a.matrix = placed;
                            a.previous_matrix = placed;
                            p.vehicle.matrix = placed;
                            p.vehicle.velocity = pose.direction * speed;
                        }
                        Err(e) => {
                            tracing::warn!("race ai: rival in slot {slot} reset failed: {e:#}")
                        }
                    }
                }
                if let Some(sim) = a.car.as_mut() {
                    // a wreck is not driven
                    let controls = controls.filter(|_| !a.crashing);
                    match controls {
                        Some(c) => {
                            a.car_blind = 0;
                            sim.controls = vehicle_sim::car::Controls {
                                gas: c.accelerator,
                                brake: c.brake,
                                // measured: a positive sim steer yaws the car so `cross(heading, target)`
                                // falls, which is what retail's positive angle (target counter-clockwise
                                // of the heading in (x, z)) asks for, so the sign carries over unchanged
                                steering: c.steering,
                                handbrake: c.hand_brake > 0.5,
                                boost: c.boost,
                            };
                        }
                        None => {
                            a.car_blind += 1;
                            if a.car_blind > 120 {
                                sim.controls = vehicle_sim::car::Controls {
                                    brake: 1.,
                                    ..Default::default()
                                };
                            }
                        }
                    }
                    let (previous, previous_rot) = (sim.body.pos, sim.body.rot);
                    sim.step(dt, &|o, d, m| {
                        car.ground.raycast(o, d, m).map(|h| (h.t, h.normal))
                    });
                    if is_police && !a.crashing {
                        let grounded = sim.land.time_without_traction < 0.2;
                        police::keep_upright(&mut sim.body, grounded, dt);
                        if let (Some(ps), Some(c)) = (self.police.get(&slot), controls) {
                            police::catch_up_assist(
                                &mut sim.body,
                                &ps.order,
                                &c,
                                grounded,
                                player_pos,
                                dt,
                            );
                        }
                    }
                    // walls and kerbs: the same corner sweeps the rigid-body path uses. A driving car's box is
                    // lifted so the road under the wheels is the suspension's business (its floor clears kerbs: a box
                    // corner low enough to catch a kerb's face is struck sideways far below the centre of mass and rolls
                    // the car over); a wrecked or flipped car meets the world with its whole body (the template box,
                    // `collision_offset` above the car origin, which sits `rest_height` below the body's centre), or a
                    // roll sinks the roof into the road.
                    let tumbling = a.crashing || sim.body.rot.y_axis.y < 0.5;
                    let (half, offset) = if tumbling {
                        let lift = WRECK_BOX_LIFT.min(t.geometry.half_extent.y * 0.5);
                        (
                            t.geometry.half_extent - Vec3::new(0., lift * 0.5, 0.),
                            t.geometry.collision_offset - Vec3::new(0., sim.rest_height(), 0.)
                                + Vec3::new(0., lift * 0.5, 0.),
                        )
                    } else {
                        // from DRIVING_BOX_FLOOR above the road (the car origin, `rest_height` below the centre) to the old
                        // box's top, `rest_height - 0.25` above the centre
                        let floor = DRIVING_BOX_FLOOR - sim.rest_height();
                        let top = (sim.rest_height() - 0.25).max(floor + 0.2);
                        (
                            Vec3::new(
                                t.geometry.half_extent.x,
                                (top - floor) * 0.5,
                                t.geometry.half_extent.z,
                            ),
                            Vec3::new(0., (top + floor) * 0.5, 0.),
                        )
                    };
                    if let Some(mut result) = reconcile_physical(
                        &mut sim.body,
                        previous,
                        previous_rot,
                        half,
                        offset,
                        &car.ground,
                        id(slot, a.role).word(),
                        world.tick(),
                    ) {
                        let out = vehicle_damage::apply_impact(
                            &mut a.damage,
                            &sim.body,
                            &result,
                            0,
                            if is_police {
                                police_damage()
                            } else {
                                DamageConfig::default()
                            },
                        );
                        result.damage[0] = out.damage;
                        world.record_collision_with_masses(result, [sim.body.mass, 0.]);
                        if out.should_crash && !a.crashing {
                            tracing::info!(
                                "race ai: rival in slot {slot} hit the world at {:.1} m/s (impact {:.1}, normal {:.2?}, point {:.0?}); controls steer {:+.2} gas {:.2} brake {:.2}, behaviour {:?}",
                                sim.body.lin.length(),
                                result.impact_speed,
                                result.normal,
                                result.point,
                                sim.controls.steering,
                                sim.controls.gas,
                                sim.controls.brake,
                                controls.map(|_| ()).map_or("none", |_| "driven")
                            );
                            a.crashing = true;
                            a.pending_crash = Some((CrashCause::World, -result.normal));
                        }
                        if out.became_wrecked {
                            a.pending_wreck = true;
                        }
                    }
                    if phase_log_enabled() {
                        let centre = sim.body.pos
                            + sim.body.rot
                                * (t.geometry.collision_offset
                                    - Vec3::new(0., sim.rest_height(), 0.));
                        phase_log(
                            world.tick(),
                            slot,
                            a.role,
                            "car",
                            a.crashing,
                            centre,
                            sim.body.rot,
                            t.geometry.half_extent,
                            sim.body.lin,
                            &car.ground,
                        );
                    }
                    let rot = glam::Quat::from_mat3(&sim.body.rot).normalize();
                    a.matrix = Mat4::from_rotation_translation(
                        rot,
                        sim.body.pos - rot * Vec3::new(0., sim.rest_height(), 0.),
                    );
                    if !self.police.get(&slot).is_some_and(|ps| ps.lane_follow) {
                        p.vehicle.matrix = a.matrix;
                        p.vehicle.velocity = sim.body.lin;
                        p.speed_state.current = sim.forward_speed().abs();
                    }
                }
                let driven = a.car.is_some();
                if !driven {
                    p.step_live(&self.data, dt, decisions[slot], &self.hulls)?;
                }
                self.transitions += p.transitions - before;
                if let (VehicleRole::Opponent, Some(dest), true) =
                    (a.role, target, p.transitions > before)
                {
                    // follow the planned lane route to the next checkpoint, else A*, else the
                    // straight-line exit heuristic (no route, or the exit is not loaded)
                    let plan = self.event.balance.plans.get(&slot);
                    let planned = plan
                        .and_then(|pl| {
                            pl.lanes
                                .iter()
                                .position(|&l| l == lane_before)
                                .and_then(|k| pl.lanes.get(k + 1).copied())
                        })
                        .or_else(|| {
                            bp_traffic::route::find_route(&self.data, lane_before, dest)
                                .and_then(|r| r.get(1).copied())
                        })
                        .filter(|l| self.hulls.contains(&l.hull));
                    let off_plan =
                        plan.is_some_and(|pl| planned.is_none_or(|l| !pl.lanes.contains(&l)));
                    match planned {
                        Some(lane) => take_lane(&self.data, p, lane, t.geometry)?,
                        None => {
                            steer_toward(&self.data, &self.hulls, p, lane_before, dest, t.geometry)?
                        }
                    }
                    if off_plan {
                        self.event.balance.plans.remove(&slot);
                    }
                }
                a.queue_time = if decisions[slot].behaviour != 6 {
                    a.queue_time + dt
                } else {
                    0.
                };
                if !driven {
                    a.matrix = p.vehicle.matrix;
                }
                if p.ended {
                    let entity = id(slot, a.role);
                    *actor = None;
                    world.remove(entity);
                }
            }
        }
        // AIModule::Update row 36 (BrnAIModule_ResetPump.cpp:439): BuzzBy::Update after the cars are driven.
        {
            let buzz_player = bp_ai::buzz_by::BuzzPlayer {
                position: player_pos,
                direction: reset_player.direction,
                speed: player_velocity.length(),
                in_shortcut: false,
                crashing: car.sim.faithful().is_some_and(|p| p.crash.crashing),
                driven_by_player: true,
            };
            let in_race = self.event.balance.balancer.in_race();
            self.event.balance.buzz.set_in_game_mode(in_race);
            let buzz_cars: Vec<bp_ai::buzz_by::BuzzCar> = self
                .actors
                .iter()
                .enumerate()
                .map(|(buzz_slot, a)| match a {
                    Some(a)
                        if a.role == VehicleRole::Opponent
                            && a.car.is_some()
                            && !self.police.contains_key(&buzz_slot) =>
                    {
                        bp_ai::buzz_by::BuzzCar {
                            active: true,
                            is_player: false,
                            position: a.matrix.w_axis.truncate(),
                            distance_to_player: (a.matrix.w_axis.truncate() - player_pos).length(),
                            frequency_ratio: 0.,
                        }
                    }
                    _ => bp_ai::buzz_by::BuzzCar {
                        active: false,
                        is_player: false,
                        position: Vec3::ZERO,
                        distance_to_player: f32::MAX,
                        frequency_ratio: 0.,
                    },
                })
                .collect();
            let buzz_car = bp_ai::buzz_by::closest_car(&buzz_cars);
            let random = &mut self.random;
            let mut roll = || random.fraction();
            let (request, _buzzed) =
                self.event
                    .balance
                    .buzz
                    .update(dt, &buzz_player, &buzz_cars, buzz_car, &mut roll);
            if let Some(req) = request {
                let target = req.car;
                if let Some(Some(a)) = self.actors.get_mut(target) {
                    let at = a.matrix.w_axis.truncate();
                    let near =
                        rival_neighbours(&nearby_all, target, at, player_pos, player_velocity);
                    let placing = Request {
                        kind: req.kind,
                        distance: req.distance,
                        speed: req.speed,
                        car_index: target as i32,
                        standard: None,
                        nearby: Some(near.as_slice()),
                    };
                    match rival_request(
                        &self.event.balance,
                        &mut self.random,
                        &reset_player,
                        &placing,
                    ) {
                        Some(pose) => {
                            self.event.balance.plans.remove(&target);
                            self.event
                                .balance
                                .reset
                                .push(pose.position, self.event.balance.balancer.race_time());
                            let yaw = pose.direction.x.atan2(pose.direction.z);
                            let placed = Mat4::from_rotation_translation(
                                glam::Quat::from_rotation_y(yaw),
                                pose.position,
                            );
                            match rival_car(inst, a.asset, placed, pose.direction * req.speed) {
                                Ok(fresh) => {
                                    a.car = Some(fresh);
                                    a.body = None;
                                    a.crashing = false;
                                    a.pending_crash = None;
                                    a.pending_wreck = false;
                                    a.damage = DamageState::default();
                                    a.dent = None;
                                    a.matrix = placed;
                                    a.previous_matrix = placed;
                                }
                                Err(e) => tracing::warn!(
                                    "race ai: buzzed rival in slot {target} reset failed: {e:#}"
                                ),
                            }
                        }
                        None => self.event.balance.reset.count_failed_request(),
                    }
                }
            }
        }
        for a in self.actors.iter_mut().flatten() {
            a.predicted_matrix = a.matrix;
        }
        self.decisions_cache = decisions;
        // The race-car bookkeeping the crash ladder reads, advanced once per tick before this tick's contacts.
        self.player_crash_time = if car.sim.faithful().is_some_and(|p| p.crash.crashing) {
            self.player_crash_time + dt
        } else {
            0.
        };
        for a in self.actors.iter_mut().flatten() {
            a.race.time_since_contact += dt;
            a.race.vulnerable_time = (a.race.vulnerable_time - dt).max(0.);
            a.race.time_crashing = if a.crashing {
                a.race.time_crashing + dt
            } else {
                0.
            };
        }
        let mut player_crash = None;
        let mut player_wreck = false;
        // DESIGN: the boost bar's own answer (the car is boosting this tick), not the raw button: an empty bar gives no ram rules.
        let player_boosting = car
            .meter
            .as_ref()
            .map_or_else(|| car.sim.boost_pressed(), |m| m.boosting());
        let breaker_mass = car.speedbreaker.collision_mass_scale();
        // Player contacts use its pre-step transform; car handling/world physics
        // has already run. Resolve at TOI and add only the impulse remainder.
        for (slot, actor) in self.actors.iter_mut().enumerate() {
            let Some(a) = actor else { continue };
            let t = &self.templates[&a.asset];
            let entity = id(slot, a.role);
            let shape = previous_shape(a, t);
            let end = actor_shape(a, t).centre;
            // The race-car pair rungs, when they decide this contact; and who hit whom (the approach
            // speed into the other car along the contact normal).
            let mut verdict = LadderVerdict::Nothing;
            let mut player_attacked = false;
            // The grind classification of this contact (`CheckForGrindingAndRubbing`), set in the rival block below.
            let mut grind: Option<GrindSide> = None;
            // The geometric verdict of the ladder for a player/rival contact (`ContactClass::None` unless a rung decided).
            let mut geo = ContactClass::None;
            // DESIGN: the player-vs-police rules for this contact, decided once the closing speed is known.
            let mut ram: PoliceRam;
            let evidence = {
                let Some(player) = car.sim.faithful_mut() else {
                    break;
                };
                let ps = BoxShape {
                    centre: car.prev_pos,
                    axes: Mat3::from_quat(car.prev_rot),
                    half: car.half_extents,
                    velocity: player.body.lin,
                };
                let Some(contact) = fleet::sweep_step(ps, player.body.pos, shape, end, dt) else {
                    continue;
                };
                let fraction = (contact.time / dt).clamp(0., 1.);
                let player_point = ps.centre.lerp(player.body.pos, fraction);
                let actor_point = shape.centre.lerp(end, fraction);
                let relative = player.body.lin
                    + player.body.ang.cross(contact.point - player_point)
                    - actor_shape(a, t).velocity
                    - a.body
                        .as_ref()
                        .map_or(Vec3::ZERO, |b| b.ang)
                        .cross(contact.point - actor_point);
                let closing = -relative.dot(contact.normal);
                if closing <= 0. && contact.depth < 1e-5 {
                    continue;
                }
                let police = a.role == VehicleRole::Opponent && self.police.contains_key(&slot);
                let attacking = player.body.lin.dot(-contact.normal)
                    > actor_shape(a, t).velocity.dot(contact.normal);
                let heavy = self.police.get(&slot).is_some_and(|p| p.heavy);
                ram = if police {
                    police_ram_rules(player_boosting, closing, attacking, heavy)
                } else {
                    PoliceRam::NONE
                };
                // MW speedbreaker: the player counts twice as heavy in every car contact (`EPursuitBreaker`,
                // Tweak_GameBreakerCollisionMass)
                ram.mass_scale *= breaker_mass;
                ram.crash_mass_scale *= breaker_mass;
                // The player's mass for this contact's crash tests (boosted against police).
                let contact_mass = player.body.mass * ram.crash_mass_scale;
                let flags = if a.role == VehicleRole::Traffic {
                    impact::decide(
                        impact::RaceCar {
                            index: 0,
                            kind: impact::RaceCarKind::Player,
                            crashing: player.crash.crashing,
                            mass: contact_mass,
                            velocity: player.body.lin,
                            up: player.body.y_axis(),
                            forward: player.body.z_axis(),
                            vulnerability: player.vulnerability,
                            crash_speed: self.crash_speed,
                        },
                        traffic_info(a, t),
                        contact.normal,
                    )
                    .flags
                } else {
                    0
                };
                if a.role == VehicleRole::Opponent {
                    let rival_velocity = actor_shape(a, t).velocity;
                    player_attacked =
                        player.body.lin.dot(-contact.normal) > rival_velocity.dot(contact.normal);
                    grind = grind_side(
                        player.crash.crashing,
                        player.crash.contacting_wall,
                        player.body.lin.length(),
                        a.crashing,
                        a.car.as_ref().is_some_and(|c| c.crash.contacting_wall),
                        rival_velocity.length(),
                    );
                }
                if a.role == VehicleRole::Opponent {
                    use vehicle_sim::takedown as td;
                    let rs = actor_shape(a, t);
                    let player_pair = race_car::PairCar {
                        is_ai: false,
                        is_network: false,
                        crashing: player.crash.crashing,
                        mass: contact_mass,
                        vulnerability: player.vulnerability,
                        crash_speed: self.crash_speed,
                        up: player.body.y_axis(),
                        last_attacker: None,
                        last_contacted: None,
                        time_since_contact: 100.,
                        time_crashing: self.player_crash_time,
                    };
                    let closing_velocity = player.body.lin - rs.velocity;
                    // The player is race index 0 here (the ledger's `Some(0)`), and the energy gate reads the pre-solve speeds.
                    let pair = race_car::pair_step(
                        player_pair,
                        rival_pair(a, t, self.crash_speed),
                        PairContact {
                            normal: contact.normal,
                            closing_speed: closing_velocity.length(),
                            closing_velocity,
                        },
                        Some(0),
                        player.body.lin.length(),
                        rs.velocity.length(),
                    );
                    let player_car = td::ImpactCar {
                        entity_id: bp_runtime::PLAYER.word(),
                        origin: player.body.pos,
                        right: player.body.x_axis(),
                        up: player.body.y_axis(),
                        forward: player.body.z_axis(),
                        aabb_min: -car.half_extents,
                        aabb_max: car.half_extents,
                        velocity: player.body.lin,
                        mass: contact_mass,
                        air_time: player.land.time_without_traction,
                        crashing: player.crash.crashing,
                        network: false,
                        player: true,
                        recently_impacted: false,
                        boosting: player.controls.boost,
                    };
                    let rival_car = rival_impact(a, t, slot);
                    let angle = player_car
                        .forward
                        .dot(rival_car.forward)
                        .clamp(-1., 1.)
                        .acos()
                        .abs();
                    let geometry = td::ContactGeometry {
                        normal: contact.normal,
                        point_a: contact.point,
                        point_b: contact.point,
                        angle_between_cars: angle,
                        closing_speed: (player.body.lin - rs.velocity).length(),
                        a_shunted_by_b: false,
                        b_shunted_by_a: false,
                    };
                    // CheckForSlamAndTradingPaint's inputs for the player. Its no-impact timer and being-slammed latch are
                    // not tracked by the host yet (0 and false). The grind counters only matter for a rival's side, so 0x80 (none).
                    let player_paint = PaintCar {
                        kind: impact::RaceCarKind::Player,
                        crashing: player.crash.crashing,
                        no_impact_time: 0.,
                        position: player.body.pos,
                        at: player.body.z_axis(),
                        right: player.body.x_axis(),
                        raw_slam_steering: player.controls.steering,
                        being_slammed_by_other: false,
                        boost: player.controls.boost,
                        frames_since_player_grinding_other: 0x80,
                        frames_since_other_grinding_player: 0x80,
                    };
                    verdict = run_ladder(
                        pair,
                        || {
                            td::classify_contact(
                                &player_car,
                                &rival_car,
                                &geometry,
                                false,
                                &td::TakedownTuning::default(),
                            )
                        },
                        || {
                            race_car::slam_and_trading_paint(
                                player_paint,
                                rival_paint(a, t),
                                closing_velocity.length(),
                                PaintTuning::default(),
                            )
                        },
                    );
                    geo = match verdict {
                        LadderVerdict::Geometric(c) => c,
                        _ => ContactClass::None,
                    };
                }
                promote(a, t);
                let pre = [player.body.lin, a.body.as_ref().unwrap().lin];
                let contact_local = fleet::local_points_at_contact(
                    &player.body,
                    a.body.as_ref().unwrap(),
                    contact,
                    ps.centre,
                    shape.centre,
                    dt,
                );
                let impulse = resolve_step_scaled(
                    &mut player.body,
                    a.body.as_mut().unwrap(),
                    contact,
                    ps.centre,
                    shape.centre,
                    dt,
                    ram.mass_scale,
                );
                if flags & (impact::CHECK_TRAFFIC | impact::SLAM_TRAFFIC) != 0 {
                    player.body.dampen_angular_velocity(0., dt);
                }
                (
                    CollisionResult::new(
                        bp_runtime::PLAYER.word(),
                        Some(entity.word()),
                        world.tick(),
                        contact.point,
                        contact.normal,
                        pre,
                        impulse,
                        CollisionCategory::Vehicle,
                    )
                    .with_relative_velocity(relative)
                    .with_contact_local(contact_local),
                    flags,
                )
            };
            let (mut result, flags) = evidence;
            a.race.grind_touch = grind;
            // Borrow the player only inside the adapter; never across this call.
            let was_player_crashing = car.sim.faithful().is_some_and(|p| p.crash.crashing);
            // DESIGN: a boosting player is not damaged by a police car, so the damage model is not run for that contact.
            let out_player = if ram.player_immune {
                Default::default()
            } else {
                car.apply_vehicle_collision(&result, 0)
            };
            result.damage[0] = out_player.damage;
            player_wreck |= out_player.became_wrecked;
            let mut config = DamageConfig::default();
            if a.role == VehicleRole::Traffic {
                config.crash_delta_v = f32::INFINITY;
            }
            let out = hurt(
                &mut a.damage,
                &mut a.dent,
                t,
                a.body.as_ref().unwrap(),
                &result,
                1,
                config,
                a.crashing,
            );
            result.damage[1] = out.damage;
            // Evidence precedes crash confirmation, including relay contacts this tick.
            let player_mass = car
                .sim
                .faithful()
                .map_or(1., |p| p.body.mass * ram.crash_mass_scale);
            world.record_collision_with_masses(result, [player_mass, t.mass]);
            if result.impulse > 0. {
                self.contacts += 1;
                if a.role == VehicleRole::Opponent {
                    tracing::debug!("race ai: rival in slot {slot} hit the player at tick {} (closing {:.1} m/s, impulse {:.0}, race clock {:.1} s); rival at {:.1?} half {:.2?} offset {:.2?}, player at {:.1?}", world.tick(), result.impact_speed, result.impulse, self.event.balance.balancer.race_time(), a.matrix.w_axis.truncate(), t.geometry.half_extent, t.geometry.collision_offset, car.sim.pos());
                }
            }
            if result.impulse > 0. && a.role == VehicleRole::Opponent {
                // The player touched this rival: its ledger now names the player, and the player (or the
                // rival, whichever pushed harder into the other) is the attacker.
                a.race.last_contacted = Some(0);
                a.race.time_since_contact = 0.;
                a.race.last_attacker = Some(if player_attacked {
                    0
                } else {
                    (slot + 1) as u16
                });
            }
            if flags & impact::CHECK_TRAFFIC != 0 && a.check_owner.is_none() {
                a.check_owner = Some(0);
                self.checks += 1;
                world.emit(bp_runtime::Event::PlayerCheckedTraffic {
                    traffic_global_index: slot as u16,
                });
            }
            // A decided race-car pair is authoritative; otherwise the host's damage-based crash stands.
            // ApplyShunt @0x8261A5B0 / CalculateShuntData @0x825C7880: a shunt pushes the victim along the horizontal
            // contact direction by a mass-independent magnitude (closing x mass ratio clamped [0.9, 1.1], x2 for a
            // non-AI boost shunt, x0.5 offline for the player, clamped [0.5, 5] m/s) and opens its vulnerability
            // window. (The retail push is a sustained desired-speed effect over ~2 s; this applies it at once.)
            if let ContactClass::Shove {
                impact,
                aggressor: Side::A,
                ..
            } = geo
            {
                if impact != ShoveImpact::Nudge && a.role == VehicleRole::Opponent {
                    if let Some(body) = a.body.as_mut() {
                        let aggressor_mass = car
                            .sim
                            .faithful()
                            .map_or(1., |p| p.body.mass * ram.crash_mass_scale);
                        let to_victim = body.pos - car.sim.pos();
                        let normal = if to_victim.dot(result.normal) >= 0. {
                            result.normal
                        } else {
                            -result.normal
                        };
                        let up = body.y_axis();
                        let direction = (normal - up * up.dot(normal)).normalize_or_zero();
                        let mut magnitude =
                            result.impact_speed * (aggressor_mass / t.mass).clamp(0.9, 1.1);
                        if impact == ShoveImpact::BoostShunt {
                            magnitude *= 2.;
                        }
                        magnitude = (magnitude * 0.5).clamp(0.5, 5.);
                        body.lin += direction * magnitude;
                        world.record_shunt(
                            bp_runtime::PLAYER,
                            id(slot, a.role),
                            direction,
                            magnitude,
                            car.sim.lin_vel(),
                        );
                        a.race.vulnerable_time = SHUNT_VULNERABLE_TIME;
                        tracing::info!("shunt: rival slot {slot} pushed {magnitude:.1} m/s, vulnerable for {SHUNT_VULNERABLE_TIME} s");
                    }
                }
            }
            let geo_rival_crash = matches!(
                geo,
                ContactClass::Crash
                    | ContactClass::Takedown {
                        victim: Side::B,
                        ..
                    }
            );
            let geo_player_crash = matches!(
                geo,
                ContactClass::Crash
                    | ContactClass::Takedown {
                        victim: Side::A,
                        ..
                    }
            );
            let mut takedown_tagged = false;
            if let ContactClass::Takedown {
                kind,
                aggressor,
                victim,
            } = geo
            {
                // DESIGN: a boosting player cannot be taken down by a police car (the police car can still be taken down).
                if !(ram.player_immune && victim == Side::A) {
                    if !a.crashing {
                        tracing::info!(
                            "takedown: {kind:?} by {} on rival slot {slot}",
                            if aggressor == Side::A {
                                "the player"
                            } else {
                                "the rival"
                            }
                        );
                    }
                    // InstantTakedown: the crash this contact causes carries its type (DetectInstantTakedown)
                    let rival = id(slot, a.role);
                    let (victim, attacker) = if aggressor == Side::A {
                        (rival, bp_runtime::PLAYER)
                    } else {
                        (bp_runtime::PLAYER, rival)
                    };
                    world.tag_instant_takedown(victim, attacker, kind);
                    takedown_tagged = true;
                }
            }
            // The pair rung's committed takedown: InstantTakedown(rival, player, STANDARD) (CheckForPlayerSlammingAIIntoAI
            // and CheckForHittingAlreadyCrashingCar both commit STANDARD, BrnVehicleManager.cpp:1868-1882, :1927-1930).
            // The player is never an AI car, so the pair cannot take the player down (`takedown_a` stays false here).
            if let LadderVerdict::Pair(v) = verdict {
                debug_assert!(
                    !v.takedown_a,
                    "a player-vs-rival pair cannot take the player down"
                );
                if v.takedown_b {
                    world.tag_instant_takedown(
                        id(slot, a.role),
                        bp_runtime::PLAYER,
                        TakedownKind::Standard,
                    );
                    takedown_tagged = true;
                }
            }
            // DESIGN: a boosting player plows a police car over the plow speed; credit it as a standard takedown unless a rung already did.
            if ram.force_police_crash && !a.crashing && !takedown_tagged {
                world.tag_instant_takedown(
                    id(slot, a.role),
                    bp_runtime::PLAYER,
                    TakedownKind::Standard,
                );
            }
            let rival_should_crash = ram.force_police_crash
                || match verdict {
                    LadderVerdict::Pair(v) => v.crash_b,
                    _ => {
                        geo_rival_crash
                        || out.should_crash
                        || flags & impact::CRASH_TRAFFIC != 0
                        // ShouldRaceCarCrashOnCarImpact @0x825C6FF8, mirrored for the rival: the player's mass over
                        // its own against the crash speed, as the player's own crash test uses
                        || (a.role == VehicleRole::Opponent
                            && result.impact_speed >= 2.
                            && vehicle_sim::traffic_contact::should_crash(
                                result.impact_speed,
                                car.sim.faithful().map_or(1., |p| p.body.mass * ram.crash_mass_scale),
                                t.mass,
                                if a.race.vulnerable_time > 0. { VULNERABILITY_AI } else { 1. },
                                self.crash_speed,
                                1.,
                            ))
                    }
                };
            if rival_should_crash && !a.crashing {
                a.crashing = true;
                a.pending_crash = Some((
                    CrashCause::Direct(bp_runtime::PLAYER.word()),
                    -result.normal,
                ));
                // `AIModule::OnPlayerTakedown`: the rubber band counts the taken-down rival
                if a.role == VehicleRole::Opponent {
                    if let Some(&opponent) = self.event.balance.opponent.get(&slot) {
                        bp_events::balance::RaceBalancer::on_opponent_taken_down(
                            &mut self.event.balance.balancer,
                            opponent,
                        );
                    }
                }
            }
            if out.became_wrecked {
                a.pending_wreck = true;
            }
            // DESIGN: a boosting player is never wrecked by a police car (`ram.player_immune`).
            let player_should_crash = !ram.player_immune
                && match verdict {
                    LadderVerdict::Pair(v) => v.crash_a,
                    _ => {
                        // the car doing the ramming is not wrecked by the host's fallback rules; only the
                        // takedown ladder (or the retail pair rungs above) can wreck an attacker
                        geo_player_crash
                            || (!(a.role == VehicleRole::Opponent && player_attacked)
                                && (out_player.should_crash
                                    || flags & impact::CRASH_RACECAR != 0
                                    || (a.role == VehicleRole::Opponent
                                        && result.impact_speed >= 2.
                                        && (result.impulse / player_mass)
                                            .min(result.impact_speed)
                                            >= DamageConfig::default().crash_delta_v)))
                    }
                };
            if player_should_crash {
                if let Some(player) = car.sim.faithful_mut() {
                    if !player.crash.crashing {
                        player.set_crashing(None, result.normal, result.point);
                    }
                }
            }
            if player_should_crash && !was_player_crashing && player_crash.is_none() {
                player_crash = Some((CrashCause::Direct(entity.word()), result.normal));
                car.pending_hit = Some(bp_camera::crash::HitInfo {
                    normal_out: -result.normal,
                    speed_mph: result.pre_velocities[0].length() / 0.44704,
                    vs_wall: false,
                });
                self.crashes += 1;
            }
            update_matrix(a, t);
        }
        // The grind arms, once per tick after this tick's contacts (UpdateAggressiveDriving @0x82640690,
        // BrnVehicleManager_CrashState.cpp:616-688). Each opponent steps both arms; a due takedown is applied below.
        let player_down = car.sim.faithful().is_some_and(|p| p.crash.crashing);
        let mut grind_takedowns: Vec<(usize, GrindSide)> = Vec::new();
        for (slot, actor) in self.actors.iter_mut().enumerate() {
            let Some(a) = actor else { continue };
            if a.role != VehicleRole::Opponent {
                continue;
            }
            // HOST: the rival is never a network car, so the takedown gate `maeRaceCarTypes != NETWORK` (:626) is always open.
            let touch = a.race.grind_touch.take();
            let player_arm = grind_tick(
                &mut a.race.grind_player,
                touch == Some(GrindSide::PlayerGrinds),
                dt,
                KF_GRINDING_DURATION_FOR_GUI_SECONDS,
                a.crashing,
            );
            let rival_arm = grind_tick(
                &mut a.race.grind_rival,
                touch == Some(GrindSide::RivalGrinds),
                dt,
                KF_OTHER_GRINDING_TAKEDOWN_SECONDS,
                player_down,
            );
            if player_arm.gui_edge {
                tracing::info!("grind: player grinding rival slot {slot} (1.0 s GUI edge, mbPlayerGrindingOther)");
            }
            if rival_arm.gui_edge {
                tracing::info!("grind: rival slot {slot} grinding the player (1.0 s GUI edge, mbOtherGrindingPlayer)");
            }
            if player_arm.takedown {
                grind_takedowns.push((slot, GrindSide::PlayerGrinds));
            }
            if rival_arm.takedown {
                grind_takedowns.push((slot, GrindSide::RivalGrinds));
            }
        }
        // InstantTakedown(GRINDING) @0x82640690 (BrnVehicleManager_CrashState.cpp:639-644, :672-678): the victim crashes,
        // the aggressor is credited. The contact normal is victim minus aggressor, as the console passes it.
        for (slot, side) in grind_takedowns {
            let rival = id(slot, VehicleRole::Opponent);
            let Some(Some(a)) = self.actors.get_mut(slot) else {
                continue;
            };
            match side {
                GrindSide::PlayerGrinds => {
                    let direction =
                        (a.matrix.w_axis.truncate() - car.sim.pos()).normalize_or_zero();
                    world.tag_instant_takedown(rival, bp_runtime::PLAYER, TakedownKind::Grinding);
                    if !a.crashing {
                        a.crashing = true;
                        a.pending_crash =
                            Some((CrashCause::Direct(bp_runtime::PLAYER.word()), direction));
                        tracing::info!("takedown: grinding by the player on rival slot {slot}");
                        if let Some(&opponent) = self.event.balance.opponent.get(&slot) {
                            bp_events::balance::RaceBalancer::on_opponent_taken_down(
                                &mut self.event.balance.balancer,
                                opponent,
                            );
                        }
                    }
                }
                // DESIGN: a boosting player is not ground down by a police car (see `police_ram_rules`).
                GrindSide::RivalGrinds if player_boosting && self.police.contains_key(&slot) => {}
                GrindSide::RivalGrinds => {
                    let direction =
                        (car.sim.pos() - a.matrix.w_axis.truncate()).normalize_or_zero();
                    world.tag_instant_takedown(bp_runtime::PLAYER, rival, TakedownKind::Grinding);
                    let point = car.sim.pos();
                    let was_player_crashing = car.sim.faithful().is_some_and(|p| p.crash.crashing);
                    if let Some(player) = car.sim.faithful_mut() {
                        if !player.crash.crashing {
                            player.set_crashing(None, direction, point);
                        }
                    }
                    if !was_player_crashing && player_crash.is_none() {
                        player_crash = Some((CrashCause::Direct(rival.word()), direction));
                        car.pending_hit = Some(bp_camera::crash::HitInfo {
                            normal_out: -direction,
                            speed_mph: car.sim.lin_vel().length() / 0.44704,
                            vs_wall: false,
                        });
                        self.crashes += 1;
                    }
                    tracing::info!("takedown: grinding by rival slot {slot} on the player");
                }
            }
        }
        // Actor pairs include physical hazards and host rivals, while undisturbed
        // traffic/traffic continues using the existing efficient lane avoidance.
        for i in 0..self.actors.len() {
            for j in i + 1..self.actors.len() {
                let (left, right) = self.actors.split_at_mut(j);
                let (Some(a), Some(b)) = (&mut left[i], &mut right[0]) else {
                    continue;
                };
                if a.body.is_none()
                    && b.body.is_none()
                    && a.role == VehicleRole::Traffic
                    && b.role == VehicleRole::Traffic
                {
                    continue;
                }
                let ta = &self.templates[&a.asset];
                let tb = &self.templates[&b.asset];
                let sa = previous_shape(a, ta);
                let sb = previous_shape(b, tb);
                let Some(contact) = fleet::sweep_step(
                    sa,
                    actor_shape(a, ta).centre,
                    sb,
                    actor_shape(b, tb).centre,
                    dt,
                ) else {
                    continue;
                };
                let pre = [actor_shape(a, ta).velocity, actor_shape(b, tb).velocity];
                let fraction = (contact.time / dt).clamp(0., 1.);
                let point_a = sa.centre.lerp(actor_shape(a, ta).centre, fraction);
                let point_b = sb.centre.lerp(actor_shape(b, tb).centre, fraction);
                let relative = pre[0]
                    + a.body
                        .as_ref()
                        .map_or(Vec3::ZERO, |b| b.ang)
                        .cross(contact.point - point_a)
                    - pre[1]
                    - b.body
                        .as_ref()
                        .map_or(Vec3::ZERO, |b| b.ang)
                        .cross(contact.point - point_b);
                if -relative.dot(contact.normal) <= 0. && contact.depth < 1e-5 {
                    continue;
                }
                let mut crash_a = false;
                let mut crash_b = false;
                let mut race_decided = false;
                // DESIGN: a police car is not stopped by traffic: it never crashes from a traffic hit, takes a quarter
                // of the damage, and weighs POLICE_TRAFFIC_MASS_SCALE times more so the traffic car is shoved aside
                let tough_a = self.police.contains_key(&i) && b.role == VehicleRole::Traffic;
                let tough_b = self.police.contains_key(&j) && a.role == VehicleRole::Traffic;
                // Use the recovered classifier for opponent vs traffic too.
                if a.role == VehicleRole::Opponent && b.role == VehicleRole::Traffic {
                    let flags = impact::decide(
                        race_info(a, ta, i, self.crash_speed),
                        traffic_info(b, tb),
                        contact.normal,
                    )
                    .flags;
                    crash_a = flags & impact::CRASH_RACECAR != 0;
                    crash_b = flags & impact::CRASH_TRAFFIC != 0;
                    if flags & impact::CHECK_TRAFFIC != 0 {
                        b.check_owner = Some((i + 1) as u16);
                    }
                } else if b.role == VehicleRole::Opponent && a.role == VehicleRole::Traffic {
                    let flags = impact::decide(
                        race_info(b, tb, j, self.crash_speed),
                        traffic_info(a, ta),
                        -contact.normal,
                    )
                    .flags;
                    crash_b = flags & impact::CRASH_RACECAR != 0;
                    crash_a = flags & impact::CRASH_TRAFFIC != 0;
                    if flags & impact::CHECK_TRAFFIC != 0 {
                        a.check_owner = Some((j + 1) as u16);
                    }
                } else if a.role == VehicleRole::Opponent && b.role == VehicleRole::Opponent {
                    // Race car against race car: the one ladder (`race_car_contact::pair_step`, then the geometric and paint
                    // rungs), as for the player. The player's race index is the ledger's `Some(0)`, present while the player's car is.
                    use vehicle_sim::takedown as td;
                    let closing_velocity = pre[0] - pre[1];
                    let player_index = car.sim.faithful().map(|_| 0u16);
                    let pair = race_car::pair_step(
                        rival_pair(a, ta, self.crash_speed),
                        rival_pair(b, tb, self.crash_speed),
                        PairContact {
                            normal: contact.normal,
                            closing_speed: closing_velocity.length(),
                            closing_velocity,
                        },
                        player_index,
                        pre[0].length(),
                        pre[1].length(),
                    );
                    let geometry = td::ContactGeometry {
                        normal: contact.normal,
                        point_a: contact.point,
                        point_b: contact.point,
                        angle_between_cars: rival_impact(a, ta, i)
                            .forward
                            .dot(rival_impact(b, tb, j).forward)
                            .clamp(-1., 1.)
                            .acos()
                            .abs(),
                        closing_speed: closing_velocity.length(),
                        a_shunted_by_b: false,
                        b_shunted_by_a: false,
                    };
                    let verdict = run_ladder(
                        pair,
                        || {
                            td::classify_contact(
                                &rival_impact(a, ta, i),
                                &rival_impact(b, tb, j),
                                &geometry,
                                false,
                                &td::TakedownTuning::default(),
                            )
                        },
                        || {
                            race_car::slam_and_trading_paint(
                                rival_paint(a, ta),
                                rival_paint(b, tb),
                                closing_velocity.length(),
                                PaintTuning::default(),
                            )
                        },
                    );
                    match verdict {
                        LadderVerdict::Pair(v) => {
                            crash_a = v.crash_a;
                            crash_b = v.crash_b;
                            race_decided = true;
                            // InstantTakedown(victim, player, STANDARD) for a committed pair takedown.
                            if v.takedown_a {
                                world.tag_instant_takedown(
                                    id(i, a.role),
                                    bp_runtime::PLAYER,
                                    TakedownKind::Standard,
                                );
                            }
                            if v.takedown_b {
                                world.tag_instant_takedown(
                                    id(j, b.role),
                                    bp_runtime::PLAYER,
                                    TakedownKind::Standard,
                                );
                            }
                        }
                        LadderVerdict::Geometric(c) => match c {
                            ContactClass::Crash => {
                                crash_a = true;
                                crash_b = true;
                            }
                            ContactClass::Takedown { kind, victim, .. } => {
                                // The victim crashes and the aggressor is credited (InstantTakedown, DetectInstantTakedown).
                                let (victim_id, attacker_id) = if victim == Side::A {
                                    (id(i, a.role), id(j, b.role))
                                } else {
                                    (id(j, b.role), id(i, a.role))
                                };
                                crash_a = victim == Side::A;
                                crash_b = victim == Side::B;
                                world.tag_instant_takedown(victim_id, attacker_id, kind);
                            }
                            // A force-only shove between two rivals has no host application yet (see the report): no crash.
                            ContactClass::Shove { .. } | ContactClass::None => {}
                        },
                        LadderVerdict::Nothing => {}
                    }
                }
                promote(a, ta);
                promote(b, tb);
                let contact_local = fleet::local_points_at_contact(
                    a.body.as_ref().unwrap(),
                    b.body.as_ref().unwrap(),
                    contact,
                    sa.centre,
                    sb.centre,
                    dt,
                );
                let impulse = resolve_step_masses(
                    a.body.as_mut().unwrap(),
                    b.body.as_mut().unwrap(),
                    if tough_a {
                        POLICE_TRAFFIC_MASS_SCALE
                    } else {
                        1.
                    },
                    if tough_b {
                        POLICE_TRAFFIC_MASS_SCALE
                    } else {
                        1.
                    },
                    contact,
                    sa.centre,
                    sb.centre,
                    dt,
                );
                let ida = id(i, a.role);
                let idb = id(j, b.role);
                let mut result = CollisionResult::new(
                    ida.word(),
                    Some(idb.word()),
                    world.tick(),
                    contact.point,
                    contact.normal,
                    pre,
                    impulse,
                    CollisionCategory::Vehicle,
                )
                .with_relative_velocity(relative)
                .with_contact_local(contact_local);
                let oa = hurt(
                    &mut a.damage,
                    &mut a.dent,
                    ta,
                    a.body.as_ref().unwrap(),
                    &result,
                    0,
                    if tough_a {
                        police_traffic_damage()
                    } else {
                        DamageConfig::default()
                    },
                    a.crashing,
                );
                let ob = hurt(
                    &mut b.damage,
                    &mut b.dent,
                    tb,
                    b.body.as_ref().unwrap(),
                    &result,
                    1,
                    if tough_b {
                        police_traffic_damage()
                    } else {
                        DamageConfig::default()
                    },
                    b.crashing,
                );
                if tough_a {
                    crash_a = false;
                }
                if tough_b {
                    crash_b = false;
                }
                result.damage = [oa.damage, ob.damage];
                world.record_collision_with_masses(result, [ta.mass, tb.mass]);
                if impulse > 0. {
                    self.contacts += 1;
                }
                // The damage-based crash only stands where the race-car pair rungs did not decide.
                let damage_crash = !race_decided;
                for (actor, other, forced, out, direction) in [
                    (&mut *a, idb, crash_a, oa, -result.normal),
                    (&mut *b, ida, crash_b, ob, result.normal),
                ] {
                    if (forced || (damage_crash && out.should_crash)) && !actor.crashing {
                        actor.crashing = true;
                        actor.pending_crash = Some((CrashCause::Vehicle(other.word()), direction));
                    }
                }
                if oa.became_wrecked {
                    a.pending_wreck = true;
                }
                if ob.became_wrecked {
                    b.pending_wreck = true;
                }
                update_matrix(a, ta);
                update_matrix(b, tb);
            }
        }
        // Overlap-only relaxation: no repeat damage/events. Three bounded passes
        // keep piles from sticking without rerunning sweeps against stale paths.
        for _ in 0..3 {
            for i in 0..self.actors.len() {
                for j in i + 1..self.actors.len() {
                    let (left, right) = self.actors.split_at_mut(j);
                    let (Some(a), Some(b)) = (&mut left[i], &mut right[0]) else {
                        continue;
                    };
                    if a.body.is_none() || b.body.is_none() {
                        continue;
                    }
                    let ta = &self.templates[&a.asset];
                    let tb = &self.templates[&b.asset];
                    let sa = actor_shape(a, ta);
                    let sb = actor_shape(b, tb);
                    if sa.centre.distance_squared(sb.centre)
                        > (sa.half.length() + sb.half.length()).powi(2)
                    {
                        continue;
                    }
                    if let Some(c) = dynamic_contact::sweep(sa, sb, 0.) {
                        dynamic_contact::resolve(
                            a.body.as_mut().unwrap(),
                            b.body.as_mut().unwrap(),
                            c,
                        );
                        update_matrix(a, ta);
                        update_matrix(b, tb);
                    }
                }
            }
        }
        self.reconcile_dynamic_world(&car.ground, world);
        let road = &car.ground;
        let road_contacts = |p: Vec3, r: f32| -> Vec<(Vec3, Vec3, f32)> {
            road.sphere_contacts(p.to_array(), r, 2)
                .into_iter()
                .map(|c| (Vec3::from(c.point), Vec3::from(c.normal), c.depth))
                .collect()
        };
        // All history has now arrived; never reward the same wreck repeatedly.
        for (slot, actor) in self.actors.iter_mut().enumerate() {
            let Some(a) = actor else { continue };
            // the part model (with world contact queries) only runs where it can be seen to matter: a dented car far
            // from the player, or a lane-driven one standing still, keeps its panels as they are
            let far = a.matrix.w_axis.truncate().distance_squared(player_pos)
                > PART_STEP_RANGE * PART_STEP_RANGE;
            let resting = a.body.is_none()
                && a.car.is_none()
                && !a.crashing
                && a.probe
                    .as_ref()
                    .is_some_and(|p| p.vehicle.velocity.length_squared() < 0.25);
            if a.dent.is_some() && !far && !resting {
                let step = step_parts(
                    a,
                    &self.templates[&a.asset],
                    &self.part_bounds,
                    dt,
                    &road_contacts,
                );
                for event in step.glass {
                    car.fx.push(super::Fx::Glass(event));
                }
                let near = a.matrix.w_axis.truncate().distance(player_pos) < PART_SOUND_RANGE;
                let shed = step
                    .parts
                    .iter()
                    .map(|e| (e.part as u16, e.hinged, e.position))
                    .chain(
                        step.wheels
                            .iter()
                            .map(|&i| (512 + i as u16, false, a.matrix.w_axis.truncate())),
                    );
                for (part, hinged, position) in shed {
                    tracing::info!(
                        "traffic: car in slot {slot}: part {part} {} at {position:.1?}",
                        if hinged { "hinged loose" } else { "torn off" }
                    );
                    if !hinged {
                        world.emit(bp_runtime::Event::PartDetached {
                            vehicle: id(slot, a.role),
                            part,
                            position,
                        });
                    }
                    if near {
                        car.fx.push(super::Fx::Collision(
                            super::audio::collision::CollisionInput {
                                contact_id: 0x3000_0000_0000_0000
                                    | ((slot as u64) << 16)
                                    | u64::from(part),
                                action: if hinged { 4 } else { 2 },
                                material_a: 768,
                                ..Default::default()
                            },
                        ));
                    }
                }
            }
            // Shut-down rivals (`UpdateAbsorptionSet`'s SHUTDOWN arm): a crashing race car in free burn
            // (E_MODE_NONE) keeps its forced-hinge budget on its deformation model.
            if a.crashing && world.mode() == bp_runtime::GameMode::None {
                a.race.shut_down = true;
            }
            if a.race.shut_down {
                if let Some(d) = a.dent.as_mut() {
                    d.def.set_force_hinging(SHUTDOWN_FORCED_HINGES);
                }
            }
            if let Some((cause, direction)) = a.pending_crash.take() {
                if a.role == VehicleRole::Opponent {
                    let speed = a.car.as_ref().map_or_else(
                        || a.body.as_ref().map_or(0., |b| b.lin.length()),
                        |c| c.body.lin.length(),
                    );
                    // a dented car with glass panes smashes them for real (`step_parts`)
                    let real_glass = a
                        .dent
                        .as_ref()
                        .is_some_and(|d| !d.def.spec.glass.is_empty());
                    if speed > 5. && !real_glass {
                        let velocity = a.car.as_ref().map_or_else(
                            || a.body.as_ref().map_or(Vec3::ZERO, |b| b.lin),
                            |c| c.body.lin,
                        );
                        for event in rival_glass(a, &self.templates[&a.asset], velocity) {
                            car.fx.push(super::Fx::Glass(event));
                        }
                    }
                }
                world.record_crash(id(slot, a.role), cause, direction);
            }
            if a.pending_wreck {
                a.pending_wreck = false;
                world.mark_wrecked(id(slot, a.role));
            }
            anyhow::ensure!(
                a.matrix.is_finite()
                    && a.body
                        .as_ref()
                        .is_none_or(|b| b.lin.is_finite() && b.ang.is_finite()),
                "nonfinite traffic state"
            );
        }
        if let Some((cause, direction)) = player_crash {
            world.record_crash(bp_runtime::PLAYER, cause, direction);
        }
        if player_wreck {
            world.mark_wrecked(bp_runtime::PLAYER);
        }
        // A wrecked rival sheds what the player's wreck sheds: its trail of debris and smoke, and the sparks and dust of
        // whatever it is scraping (`Owner::Ai` parameter set).
        for a in self.actors.iter().flatten() {
            if a.role != VehicleRole::Opponent || !a.crashing {
                continue;
            }
            let Some(rival) = a.car.as_ref() else {
                continue;
            };
            let t = &self.templates[&a.asset];
            let contacts = rival.crash.last_contacts;
            let contact = contacts
                .hardest
                .map(|(p, n, _)| (p, n))
                .or(contacts.scrape.map(|s| (s.point, s.normal)));
            let (previous, now) = (a.previous_matrix, a.matrix);
            car.fx
                .push(super::Fx::CrashStep(super::sparks::CrashStepFx {
                    step: bp_spark::CarStep {
                        dt,
                        prev_pos: previous.w_axis.truncate(),
                        prev_rot: Mat3::from_mat4(previous),
                        pos: now.w_axis.truncate(),
                        half_extent: t.geometry.half_extent,
                        velocity: rival.body.lin,
                        colour: [1.0; 4],
                    },
                    contact,
                    owner: bp_spark::Owner::Ai,
                }));
            if let Some((point, normal)) = contact {
                car.fx.push(super::Fx::Scrape(super::sparks::resolve_scrape(
                    &car.ground,
                    &car.spark_surfaces,
                    point,
                    normal,
                    rival.body.lin,
                    true,
                    dt,
                )));
            }
        }
        self.last_tick = world.tick();
        self.publish(world);
        Ok(())
    }
    /// Reuse detached FreeBody stepping and root's paired impulse bridge.
    /// Bodies remain in their existing ownership; no copied debris simulator.
    pub fn collide_debris(&mut self, car: &mut DropCar, world: &mut bp_runtime::World) {
        if !self.live {
            return;
        }
        for a in self.actors.iter_mut().flatten() {
            a.predicted_matrix = a.matrix;
        }
        car.for_each_debris_mut(|part, free| {
            let part_id =
                bp_runtime::EntityId::new(bp_runtime::EntityType::RaceCarPart as u8, 0, part)
                    .word();
            let reach = free.corners.iter().map(|p| p.length()).fold(0., f32::max);
            for (slot, actor) in self.actors.iter_mut().enumerate() {
                let Some(a) = actor else { continue };
                let t = &self.templates[&a.asset];
                let shape = actor_shape(a, t);
                let radius = reach
                    + shape.half.length()
                    + (free.pos - free.prev_pos).length()
                    + (shape.centre - previous_shape(a, t).centre).length();
                if shape.centre.distance_squared(free.pos) > radius * radius {
                    continue;
                }
                promote(a, t);
                let previous = previous_shape(a, t).centre;
                let entity = id(slot, a.role);
                let Some(mut result) = super::debris_contact::collide(
                    free,
                    a.body.as_mut().unwrap(),
                    t.geometry.half_extent,
                    previous,
                    entity.word(),
                    part_id,
                    world.tick(),
                ) else {
                    continue;
                };
                let out = hurt(
                    &mut a.damage,
                    &mut a.dent,
                    t,
                    a.body.as_ref().unwrap(),
                    &result,
                    0,
                    DamageConfig::default(),
                    a.crashing,
                );
                result.damage[0] = out.damage;
                world.record_collision_with_masses(result, [t.mass, free.mass]);
                if out.should_crash && !a.crashing {
                    a.crashing = true;
                    a.pending_crash = Some((CrashCause::World, -result.normal));
                }
                a.pending_wreck |= out.became_wrecked;
                update_matrix(a, t);
            }
        });
        self.reconcile_dynamic_world(&car.ground, world);
        // Complete all debris evidence before closing any additional actor lives.
        for (slot, actor) in self.actors.iter_mut().enumerate() {
            let Some(a) = actor else { continue };
            if let Some((cause, direction)) = a.pending_crash.take() {
                if a.role == VehicleRole::Opponent {
                    let speed = a.car.as_ref().map_or_else(
                        || a.body.as_ref().map_or(0., |b| b.lin.length()),
                        |c| c.body.lin.length(),
                    );
                    // a dented car with glass panes smashes them for real (`step_parts`)
                    let real_glass = a
                        .dent
                        .as_ref()
                        .is_some_and(|d| !d.def.spec.glass.is_empty());
                    if speed > 5. && !real_glass {
                        let velocity = a.car.as_ref().map_or_else(
                            || a.body.as_ref().map_or(Vec3::ZERO, |b| b.lin),
                            |c| c.body.lin,
                        );
                        for event in rival_glass(a, &self.templates[&a.asset], velocity) {
                            car.fx.push(super::Fx::Glass(event));
                        }
                    }
                }
                world.record_crash(id(slot, a.role), cause, direction);
            }
            if a.pending_wreck {
                a.pending_wreck = false;
                world.mark_wrecked(id(slot, a.role));
            }
        }
        self.publish(world);
    }
    /// Check only displacement introduced by paired vehicle/debris impulses.
    /// Re-running gravity/handling here would change the existing simulation.
    fn reconcile_dynamic_world(
        &mut self,
        ground: &collision_bp::CollisionWorld,
        world: &mut bp_runtime::World,
    ) {
        for (slot, actor) in self.actors.iter_mut().enumerate() {
            let Some(a) = actor else { continue };
            let Some(body) = &mut a.body else { continue };
            let t = &self.templates[&a.asset];
            let start = a
                .predicted_matrix
                .transform_point3(t.geometry.collision_offset);
            let axes = Mat3::from_mat4(a.predicted_matrix);
            if (body.pos - start).length_squared() < 1e-10 {
                continue;
            }
            if let Some(mut result) = reconcile_physical(
                body,
                start,
                axes,
                t.geometry.half_extent,
                Vec3::ZERO,
                ground,
                id(slot, a.role).word(),
                world.tick(),
            ) {
                let out = hurt(
                    &mut a.damage,
                    &mut a.dent,
                    t,
                    body,
                    &result,
                    0,
                    DamageConfig::default(),
                    a.crashing,
                );
                result.damage[0] = out.damage;
                world.record_collision_with_masses(result, [t.mass, 0.]);
                if out.should_crash && (!a.crashing || a.pending_crash.is_some()) {
                    a.crashing = true;
                    a.pending_crash = Some((CrashCause::World, -result.normal));
                }
                a.pending_wreck |= out.became_wrecked;
            }
            update_matrix(a, t);
        }
    }
    fn generate(&mut self, dt: f32) -> Result<()> {
        let mut requests = std::mem::take(&mut self.spawn_requests);
        requests.clear();
        let density = self.event.density;
        let event_policy = self.event.policy();
        for g in &mut self.generators {
            // SetTrafficDensity 0: the generators wait (no emissions) until the density returns
            g.timer -= dt * density.max(0.);
            if g.timer > 0. || density <= 0. {
                continue;
            }
            let (h, s) = self.data.lane(g.lane).context("generator lane missing")?;
            let flow = h.flows[g.lane.section as usize];
            let ty = self
                .data
                .pick_vehicle(flow.flow, &mut self.random, event_policy)?;
            let distance = -g.timer * s.speed;
            let parameter = s.advance_parameter(h, 0., distance)?;
            let mut clear = true;
            for a in self.actors.iter().flatten() {
                if let Some(p) = &a.probe {
                    if a.body.is_none() && p.lane == g.lane {
                        let t = &self.templates[&a.asset];
                        let rear = t.geometry.collision_offset.z - t.geometry.half_length;
                        if s.distance(h, p.parameter)? - rear - distance < s.speed * 2. {
                            clear = false;
                            break;
                        }
                    }
                }
            }
            if clear {
                requests.push((g.lane, parameter, ty));
            }
            g.timer += emission_interval(flow.vehicles_per_minute, &mut self.random);
        }
        for &(lane, parameter, ty) in &requests {
            let ty = self.data.vehicle_types[ty as usize];
            if ty.flags != 0 && ty.trailer_flow != 0xffff {
                continue;
            }
            let asset = self.data.assets[ty.asset as usize];
            self.template(self.inst, asset)?;
            let probe =
                LaneProbe::new(&self.data, lane, parameter, self.templates[&asset].geometry)?;
            let matrix = probe.vehicle.matrix;
            self.insert(Actor {
                asset,
                born_hull: lane.hull,
                car: None,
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
                previous_matrix: Mat4::IDENTITY,
                predicted_matrix: Mat4::IDENTITY,
                draw_prev: None,
                role: VehicleRole::Traffic,
                damage: DamageState::default(),
                pending_crash: None,
                pending_wreck: false,
                dent: None,
                race: RaceLedger::default(),
                unsupported_fall: 0.,
            })?;
            self.spawned += 1;
        }
        requests.clear();
        self.spawn_requests = requests;
        Ok(())
    }
    /// Repeatable host impact fixture; only used when explicitly selected on the CLI.
    pub fn prepare_impact_test(&mut self, car: &mut DropCar, speed: f32) -> Result<()> {
        anyhow::ensure!(
            speed.is_finite() && speed > 0.,
            "impact speed must be positive and finite"
        );
        let a = self
            .actors
            .iter()
            .flatten()
            .find(|a| a.probe.is_none())
            .context("impact fixture needs parked traffic")?;
        let t = &self.templates[&a.asset];
        let axes = Mat3::from_mat4(a.matrix);
        let at = axes.z_axis;
        let pos = a.matrix.w_axis.truncate()
            - at * (t.geometry.half_extent.z + car.half_extents.z + 2.)
            + axes.y_axis * car.com_h;
        car.sim.set_pose(pos, glam::Quat::from_mat3(&axes));
        let player = car
            .sim
            .faithful_mut()
            .context("impact test needs faithful car")?;
        player.body.lin = at * speed;
        player.body.ang = Vec3::ZERO;
        tracing::info!(
            "traffic impact fixture: parked asset {:016x}, player speed {speed} m/s",
            a.asset
        );
        Ok(())
    }
    pub fn advance_to_tick(&mut self, world: &mut bp_runtime::World) -> Result<()> {
        if self.live {
            self.publish(world);
            return Ok(());
        }
        let steps = world
            .tick()
            .checked_sub(self.last_tick)
            .context("traffic clock moved backwards")?;
        for _ in 0..steps {
            for a in self.actors.iter_mut().flatten() {
                if let Some(p) = &mut a.probe {
                    p.step(&self.data, 1. / 60.)?;
                    a.matrix = p.vehicle.matrix;
                }
            }
        }
        self.last_tick = world.tick();
        self.publish(world);
        Ok(())
    }

    /// Snapshot live traffic/rival/police actors for time rewind.
    pub fn snapshot(&self) -> TrafficSnapshot {
        let actors = self
            .actors
            .iter()
            .enumerate()
            .filter_map(|(slot, a)| a.as_ref().map(|a| (slot, a.clone())))
            .collect();
        TrafficSnapshot {
            actor_len: self.actors.len(),
            actors,
            random: self.random.clone(),
            spawned: self.spawned,
            last_tick: self.last_tick,
            player_crash_time: self.player_crash_time,
            police: self.police.clone(),
            police_clock: self.police_clock,
        }
    }

    /// Restore live traffic/rival/police actors to an exact snapshot (used when resuming control).
    pub fn restore(&mut self, snap: &TrafficSnapshot, world: &mut bp_runtime::World) {
        self.actors = vec![None; snap.actor_len];
        for (slot, a) in &snap.actors {
            if *slot < self.actors.len() {
                let mut cloned = a.clone();
                if let Some(d) = &mut cloned.dent {
                    d.dirty = true;
                }
                self.actors[*slot] = Some(cloned);
            }
        }
        self.random = snap.random.clone();
        self.spawned = snap.spawned;
        self.last_tick = snap.last_tick;
        self.player_crash_time = snap.player_crash_time;
        self.police = snap.police.clone();
        self.police_clock = snap.police_clock;
        self.render_alpha = 1.0;
        self.publish(world);
    }

    /// Restore traffic/rival/police actors with smooth pose interpolation between snapshots `a` and `b`.
    /// When `pair_changed` is false, reuses the already-loaded actors and only updates `render_alpha`,
    /// avoiding per-frame actor cloning and GPU dent mesh re-uploads during bullet-time rewind!
    pub fn restore_interpolated(
        &mut self,
        a: &TrafficSnapshot,
        b: &TrafficSnapshot,
        alpha: f32,
        pair_changed: bool,
        world: &mut bp_runtime::World,
    ) {
        let t = alpha.clamp(0.0, 1.0);
        if pair_changed {
            self.actors = vec![None; b.actor_len];
            for (slot, actor) in &b.actors {
                if *slot >= self.actors.len() {
                    continue;
                }
                let mut cloned = actor.clone();
                if let Some(d) = &mut cloned.dent {
                    d.dirty = true;
                }
                // If the same vehicle slot & asset exists in both snapshots, smoothly blend its matrix.
                let ma = a
                    .actors
                    .iter()
                    .find(|(s, x)| *s == *slot && x.asset == cloned.asset)
                    .map(|(_, x)| x.matrix);
                if let Some(ma) = ma {
                    if ma.w_axis.truncate().distance(cloned.matrix.w_axis.truncate()) < 15.0 {
                        cloned.draw_prev = Some(ma);
                    } else {
                        cloned.draw_prev = None;
                    }
                } else {
                    cloned.draw_prev = None;
                }
                self.actors[*slot] = Some(cloned);
            }
            self.random = b.random.clone();
            self.spawned = b.spawned;
            self.last_tick = b.last_tick;
            self.player_crash_time = b.player_crash_time;
            self.police = b.police.clone();
            self.police_clock = b.police_clock;
        }
        self.render_alpha = t;
        self.publish(world);
    }
    fn publish(&mut self, world: &mut bp_runtime::World) {
        self.parts.clear();
        self.part_keys.clear();
        let mut live_dents = std::collections::HashSet::new();
        for (slot, a) in self.actors.iter_mut().enumerate() {
            let Some(a) = a else { continue };
            let template = &self.templates[&a.asset];
            if let Some(d) = &mut a.dent {
                live_dents.insert(d.id);
                if d.dirty || !self.dents.contains_key(&d.id) {
                    d.dirty = false;
                    let version = self.dents.get(&d.id).map_or(0, |old| old.version + 1);
                    self.dents.insert(
                        d.id,
                        DentDraw {
                            version,
                            offsets: d.def.skin_offsets().into_iter().map(Vec3::from).collect(),
                            scratch: d.def.skin_scratch(),
                            inverse: template
                                .parts
                                .iter()
                                .map(|p| Mat3::from_mat4(p.matrix).inverse())
                                .collect(),
                            frozen: Default::default(),
                            asset: a.asset,
                            placement: template.parts.iter().map(|p| p.matrix).collect(),
                            panes: (0..d.def.spec.glass.len())
                                .map(|pi| {
                                    super::glass::retain_fracture(
                                        &mut d.glass_strength[pi],
                                        d.def.glass_crack_amount(pi),
                                    );
                                    PaneDraw {
                                        centre: d.def.glass_centre(pi),
                                        normal: Vec3::from(d.def.spec.glass[pi].normal),
                                        state: d.def.glass_state(pi),
                                        strength: d.glass_strength[pi],
                                        corners: d.def.glass_corners(pi),
                                    }
                                })
                                .collect(),
                        },
                    );
                }
                if let Some(draw) = self.dents.get_mut(&d.id) {
                    draw.frozen = template
                        .ik_of_part
                        .iter()
                        .enumerate()
                        .filter_map(|(k, ip)| {
                            (d.def.part_state((*ip)?) == bp_deform::parts::PartState::Detached)
                                .then_some(k as u16)
                        })
                        .collect();
                }
            }
            let velocity = a
                .body
                .as_ref()
                .or(a.car.as_ref().map(|c| &c.body))
                .map_or_else(
                    || a.probe.as_ref().map_or(Vec3::ZERO, |p| p.vehicle.velocity),
                    |b| b.lin,
                );
            world.register_vehicle(id(slot, a.role), a.role);
            if a.role == VehicleRole::Traffic {
                // the TrafficTypeResponse class the takedown manager reads for INTO_CAR / INTO_VAN / INTO_BUS
                let class = self
                    .data
                    .vehicle_types
                    .iter()
                    .find(|t| self.data.assets.get(t.asset as usize) == Some(&a.asset))
                    .map_or(0, |t| t.class);
                world.set_traffic_class(
                    id(slot, a.role),
                    match class {
                        1 => bp_runtime::TrafficClass::Van,
                        2 => bp_runtime::TrafficClass::Bus,
                        3 => bp_runtime::TrafficClass::BigRig,
                        _ => bp_runtime::TrafficClass::Car,
                    },
                );
            }
            world.observe(
                id(slot, a.role),
                bp_runtime::EntityState {
                    position: a.matrix.w_axis.truncate(),
                    rotation: glam::Quat::from_mat4(&a.matrix).normalize(),
                    velocity,
                    crashing: a.crashing,
                },
            );
            // drawn between the last two physics ticks, as the player's car is (slow motion shows each tick for many frames);
            // a car that jumped (a reset, a respawn) is not blended
            let alpha = self.render_alpha.clamp(0., 1.);
            let drawn = match a.draw_prev {
                Some(prev)
                    if alpha < 1.
                        && prev.w_axis.truncate().distance(a.matrix.w_axis.truncate()) < 5. =>
                {
                    Mat4::from_rotation_translation(
                        glam::Quat::from_mat4(&prev)
                            .normalize()
                            .slerp(glam::Quat::from_mat4(&a.matrix).normalize(), alpha),
                        prev.w_axis
                            .truncate()
                            .lerp(a.matrix.w_axis.truncate(), alpha),
                    )
                }
                _ => a.matrix,
            };
            let frame = bp_deform::parts::CarFrame {
                rot: Mat3::from_mat4(drawn),
                pos: drawn.w_axis.truncate(),
                lin: Vec3::ZERO,
                ang: Vec3::ZERO,
            };
            let body_parts = template.parts.len().saturating_sub(4);
            for (part, p) in template.parts.iter().enumerate() {
                let mut local = p.matrix;
                if let Some(probe) = &a.probe {
                    if part >= template.parts.len() - 4 && a.body.is_none() {
                        let spin =
                            probe.vehicle.angles.w * if p.matrix.x_axis.x < 0. { -1. } else { 1. };
                        local *= Mat4::from_rotation_x(spin);
                    }
                }
                let mut matrix = drawn * local;
                if let Some(d) = &a.dent {
                    if part < body_parts {
                        // a panel that swings on its hinge or has come off is drawn where the part model has it
                        if let Some(ip) = template.ik_of_part.get(part).copied().flatten() {
                            matrix = d
                                .def
                                .part_world_matrix_at(ip, &frame, alpha)
                                .unwrap_or(matrix);
                        }
                    } else {
                        let i = part - body_parts;
                        matrix = d.def.wheel_world_matrix_at(i, alpha).unwrap_or_else(|| {
                            // an attached wheel follows its hub as the wreck pushes it around
                            drawn
                                * Mat4::from_translation(d.def.wheel_visual(i, a.crashing).shift)
                                * local
                        });
                    }
                }
                self.parts.push(Placed {
                    model: p.model,
                    file: p.file,
                    matrix,
                });
                self.part_keys.push(a.dent.as_ref().map(|d| PartKey {
                    dent: d.id,
                    part: part as u16,
                }));
            }
        }
        self.dents.retain(|id, _| live_dents.contains(id));
    }
    pub fn summary(&self) -> String {
        format!("traffic: {} vehicles, {} generated, {} junction transitions, {} contact impulses, {} checks, {} player crashes",self.actors.iter().flatten().count(),self.spawned,self.transitions,self.contacts,self.checks,self.crashes)
    }

    // ------------------------------------------------------------ event host (crate::events)

    /// The race route the rivals drive, as map-plane points, for the sat-nav minimap (empty until a race has planned one).
    pub fn sat_nav_route(&self) -> Vec<glam::Vec2> {
        self.ai_guide.as_ref().map_or_else(Vec::new, |g| {
            g.route.nodes().iter().map(|n| n.position()).collect()
        })
    }

    /// The event's opponents as the event layer sees them (`Frame::opponents`).
    pub fn opponent_snapshots(&self) -> Vec<bp_events::CarSnapshot> {
        let mut out = Vec::new();
        for (slot, a) in self.actors.iter().enumerate() {
            let Some(a) = a else { continue };
            if a.role != VehicleRole::Opponent || self.police.contains_key(&slot) {
                continue;
            }
            let entity = self
                .event
                .entity
                .get(&slot)
                .copied()
                .unwrap_or(id(slot, a.role));
            let mut s = bp_events::CarSnapshot::at(entity, a.matrix.w_axis.truncate());
            s.rotation = glam::Quat::from_mat4(&a.matrix).normalize();
            s.velocity = if self.event.frozen && a.body.is_none() {
                Vec3::ZERO
            } else {
                a.body.as_ref().map_or_else(
                    || a.probe.as_ref().map_or(Vec3::ZERO, |p| p.vehicle.velocity),
                    |b| b.lin,
                )
            };
            s.angular_velocity = a.body.as_ref().map_or(Vec3::ZERO, |b| b.ang);
            s.crashing = a.crashing;
            s.wrecked = a.damage.wrecked;
            out.push(s);
        }
        out
    }

    /// Demote every rival back to an ordinary traffic car (`RemoveOpponents`).
    fn demote_opponents(&mut self, world: &mut bp_runtime::World) -> usize {
        let mut n = 0;
        for (slot, actor) in self.actors.iter_mut().enumerate() {
            let Some(a) = actor else { continue };
            if a.role != VehicleRole::Opponent || self.police.contains_key(&slot) {
                continue;
            }
            world.remove(id(slot, VehicleRole::Opponent));
            if a.car.is_some() {
                // a driven rival is off the lane network and cannot rejoin traffic: it is removed
                *actor = None;
                n += 1;
                continue;
            }
            a.role = VehicleRole::Traffic;
            world.register_vehicle(id(slot, a.role), a.role);
            n += 1;
        }
        self.event.held_back.clear();
        self.event.madness.clear();
        self.event.rage.clear();
        self.event.route_next.clear();
        self.event.entity.clear();
        self.event.balance.opponent.clear();
        self.event.balance.plans.clear();
        n
    }

    /// `ShutdownFinishedAction` (action 121) -> `RaceCarEntityModule::HandleGameActions` -> `RemoveRaceCar`
    /// (BrnRaceCarEntityModule.cpp:4293-4320): a rival the player shut down in free burn leaves the world.
    pub fn remove_race_car(
        &mut self,
        entity: bp_runtime::EntityId,
        world: &mut bp_runtime::World,
    ) -> bool {
        let Some(slot) = (0..self.actors.len()).find(|&s| {
            self.actors[s]
                .as_ref()
                .is_some_and(|a| a.role == VehicleRole::Opponent)
                && id(s, VehicleRole::Opponent) == entity
        }) else {
            return false;
        };
        world.remove(entity);
        self.actors[slot] = None;
        self.event.held_back.remove(&slot);
        self.event.madness.remove(&slot);
        self.event.rage.remove(&slot);
        self.event.entity.remove(&slot);
        self.event.route_next.remove(&slot);
        self.event.balance.opponent.remove(&slot);
        self.event.balance.plans.remove(&slot);
        true
    }

    /// `RemoveOpponents`: the event's rivals rejoin traffic; free-roam rivals (`--opponents`) resume.
    pub fn release_opponents(&mut self, world: &mut bp_runtime::World) -> usize {
        let n = self.demote_opponents(world);
        self.opponent_target = self.event.free_roam_target;
        self.event.recruit = true;
        self.event.destination = None;
        self.event.frozen = false;
        self.event.route.clear();
        self.event.route_next.clear();
        self.event.held_back.clear();
        self.event.balance.balancer.on_race_end();
        n
    }

    /// Make actor slot `slot` free, moving its occupant (with a new identity) to another slot.
    fn claim_slot(&mut self, slot: usize, world: &mut bp_runtime::World) {
        while self.actors.len() <= slot {
            self.actors.push(None);
        }
        let Some(occupant) = self.actors[slot].take() else {
            return;
        };
        world.remove(id(slot, occupant.role));
        let free = self
            .actors
            .iter()
            .enumerate()
            .position(|(i, a)| a.is_none() && i != slot);
        match free {
            Some(i) => self.actors[i] = Some(occupant),
            None => self.actors.push(Some(occupant)),
        }
    }

    /// `SpawnOpponents`: put a rival on each grid slot. A rival is a lane-following traffic car
    /// (this host has no race AI): the nearest traffic lane to the grid position is used, so the
    /// car starts on the lane centre nearest its slot, not on the slot's exact offset. The rival's
    /// runtime identity is the entity the event chose when that is a race-car id (index >= 1).
    /// Returns the number placed.
    pub fn spawn_grid_opponents(
        &mut self,
        spawns: &[bp_events::io::OpponentSpawn],
        world: &mut bp_runtime::World,
    ) -> Result<usize> {
        if self.event.recruit {
            // remember the free-roam rival count (`--opponents`) to restore afterwards
            self.event.free_roam_target = self.opponent_target;
        }
        self.demote_opponents(world);
        self.event.recruit = false;
        let mut placed = 0;
        for spawn in spawns.iter().take(8) {
            let Some((lane, parameter, distance)) =
                bp_traffic::lane::nearest(&self.data, spawn.position, 30.)
            else {
                tracing::warn!("event: no traffic lane within 30 m of grid slot {} at {:.1?}; opponent skipped", spawn.grid_slot, spawn.position);
                continue;
            };
            // a passing traffic car donates its model; otherwise any loaded template
            let donor = self
                .actors
                .iter()
                .enumerate()
                .filter_map(|(i, a)| a.as_ref().map(|a| (i, a)))
                .filter(|(_, a)| {
                    a.role == VehicleRole::Traffic && a.probe.is_some() && a.body.is_none()
                })
                .min_by(|(_, a), (_, b)| {
                    a.matrix
                        .w_axis
                        .truncate()
                        .distance_squared(spawn.position)
                        .total_cmp(&b.matrix.w_axis.truncate().distance_squared(spawn.position))
                })
                .map(|(i, _)| i);
            // the rival's own car from the player car's opponent set (retail `CarOpponentSet`), when it
            // loads as a vehicle template; else the donor / stand-in traffic car below
            let inst = self.inst;
            let own_asset = spawn.vehicle.and_then(|v| match self.template(inst, v) {
                Ok(()) => Some(v),
                Err(e) => {
                    tracing::warn!("event: opponent car {} cannot be used as a rival model ({e:#}); using a traffic car", bp_vehicle::decode_id(v));
                    None
                }
            });
            let asset = match (own_asset, donor) {
                (Some(own), _) => {
                    tracing::info!(
                        "event: opponent {} drives {}",
                        spawn.grid_slot,
                        bp_vehicle::decode_id(own)
                    );
                    own
                }
                (None, Some(i)) => {
                    let a = self.actors[i].take().unwrap();
                    world.remove(id(i, a.role));
                    a.asset
                }
                (None, None) => match self.templates.keys().next() {
                    Some(&asset) => asset,
                    None => {
                        tracing::warn!(
                            "event: no traffic vehicle loaded to stand in for opponent {}",
                            spawn.grid_slot
                        );
                        continue;
                    }
                },
            };
            // the shadow lane probe needs a traffic vehicle's lane geometry; a race car has none, so it
            // borrows a traffic template's (the actor keeps the race car's own model and handling)
            let geometry = self
                .templates
                .iter()
                .filter(|(k, _)| bp_traffic::graphics::parts(self.inst, **k).is_ok())
                .map(|(_, t)| t.geometry)
                .next()
                .unwrap_or(self.templates[&asset].geometry);
            let mut probe = LaneProbe::new(&self.data, lane, parameter, geometry)?;
            // the rival starts ON its grid slot, facing the slot's heading (the lane is only the
            // fallback motion model): the nearest lane can be 20 m off, across a barrier or facing
            // the other way
            let forward = glam::Vec3::new(spawn.forward.x, 0., spawn.forward.z).normalize_or_zero();
            let matrix = if forward == glam::Vec3::ZERO {
                probe.vehicle.matrix
            } else {
                Mat4::from_rotation_translation(
                    glam::Quat::from_rotation_y(forward.x.atan2(forward.z)),
                    spawn.position,
                )
            };
            probe.vehicle.matrix = matrix;
            // a lane probe starts at the lane's cruising speed (traffic is already moving when it spawns); a
            // rival on the grid is standing still, and its physics car is built from this velocity
            probe.vehicle.velocity = Vec3::ZERO;
            probe.speed_state.current = 0.;
            let actor = Actor {
                asset,
                born_hull: lane.hull,
                car: None,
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
            let wanted = spawn.entity;
            let slot = if wanted.owner() == bp_runtime::EntityType::RaceCar as u8
                && wanted.index() >= 1
                && wanted.part() == 0
            {
                let slot = wanted.index() as usize - 1;
                self.claim_slot(slot, world);
                self.actors[slot] = Some(actor);
                slot
            } else {
                // `insert` fills the first empty slot, else appends
                let slot = self
                    .actors
                    .iter()
                    .position(|a| a.is_none())
                    .unwrap_or(self.actors.len());
                self.insert(actor)?;
                self.event.entity.insert(slot, wanted);
                slot
            };
            self.event
                .balance
                .opponent
                .insert(slot, (wanted.index() as usize).saturating_sub(1));
            world.register_vehicle(id(slot, VehicleRole::Opponent), VehicleRole::Opponent);
            tracing::info!(
                "event: opponent {} (grid slot {}) on lane {:?} {:.1} m from its slot, entity {:?}",
                placed,
                spawn.grid_slot,
                lane,
                distance,
                id(slot, VehicleRole::Opponent)
            );
            placed += 1;
        }
        self.opponent_target = placed;
        self.publish(world);
        Ok(placed)
    }

    /// `OpponentRoute`: rivals aim for these waypoints in turn (lane choice at junctions).
    pub fn set_opponent_route(&mut self, waypoints: Vec<Vec3>) {
        self.event.route = waypoints;
        self.event.route_next.clear();
    }
    /// `OpponentRoute`'s route-finder rules: the AI section ids to avoid on the leg into each
    /// checkpoint and the A* heuristic (`RaceEventData::mu8AStarType`).
    pub fn set_opponent_route_rules(&mut self, block_sections: Vec<Vec<u32>>, astar_type: u8) {
        self.event.balance.block_sections = block_sections;
        self.event.balance.distance_function =
            bp_ai::astar::DistanceFunction::from_index(astar_type);
    }
    /// `RaceBalance` (`SetupRaceBalancingManager`): start the rubber band for this race.
    pub fn set_race_balance(&mut self, setup: bp_events::balance::RaceBalanceSetup) {
        let b = &mut self.event.balance;
        b.balancer.on_race_start(
            &setup.graphs,
            setup.speeds,
            setup.checkpoint_count,
            setup.high_taken_down_penalty,
        );
        b.sections = setup.sections;
        b.lookup = setup.lookup;
        b.plans.clear();
        b.player_next = 0;
    }
    /// The grid released (`AIModule::OnModeStartRacing`): the balancer's race clock runs.
    pub fn race_balance_playing(&mut self) {
        self.event.balance.balancer.on_race_start_playing();
    }
    /// `OpponentAllowed`: a disallowed rival (by its event entity) holds still.
    pub fn set_opponent_allowed(&mut self, entity: bp_runtime::EntityId, allowed: bool) -> bool {
        let Some(slot) = self.opponent_slot(entity) else {
            return false;
        };
        if allowed {
            self.event.held_back.remove(&slot);
        } else {
            self.event.held_back.insert(slot);
        }
        true
    }
    /// `UpdateRoadRageMadnessAction`: a Road Rage rival's madness (0..=1). From then on the rival runs the
    /// ROAD_RAGE attack (`road_rage_step`); `AICar::SetRoadRageMadness` sets its aggression from it.
    pub fn set_opponent_madness(&mut self, entity: bp_runtime::EntityId, madness: f32) -> bool {
        let Some(slot) = self.opponent_slot(entity) else {
            return false;
        };
        self.event.madness.insert(slot, madness.clamp(0., 1.));
        true
    }
    fn opponent_slot(&self, entity: bp_runtime::EntityId) -> Option<usize> {
        self.actors.iter().enumerate().find_map(|(slot, a)| {
            let a = a.as_ref()?;
            (a.role == VehicleRole::Opponent
                && self
                    .event
                    .entity
                    .get(&slot)
                    .copied()
                    .unwrap_or(id(slot, a.role))
                    == entity)
                .then_some(slot)
        })
    }
    /// `ShowtimeTraffic`: Showtime spawn rules on (density scale, big vehicles, top-up) or off.
    pub fn set_showtime_traffic(&mut self, rules: Option<(f32, i32, f32)>) {
        self.event.showtime = rules;
    }
    /// `QueryTrafficType`: (BrnTraffic::VehicleClass, asset CgsID) of traffic car `index` (its slot).
    pub fn traffic_type(&self, index: u16) -> Option<(u8, u64)> {
        let a = self.actors.get(index as usize)?.as_ref()?;
        let class = self
            .data
            .vehicle_types
            .iter()
            .find(|t| self.data.assets.get(t.asset as usize) == Some(&a.asset))
            .map_or(0, |t| t.class);
        Some((class, a.asset))
    }
    /// `FreezeControls` for the rivals.
    pub fn set_opponents_frozen(&mut self, frozen: bool) {
        self.event.frozen = frozen;
    }
    /// `OpponentDestination`.
    pub fn set_opponent_destination(&mut self, destination: Option<Vec3>) {
        self.event.destination = destination;
    }
    /// `SetTrafficDensity`.
    pub fn set_density(&mut self, density: f32) {
        self.event.density = TRAFFIC_DENSITY_SCALE
            * if density.is_finite() {
                density.max(0.)
            } else {
                1.
            };
    }
    pub fn density(&self) -> f32 {
        self.event.density
    }
    pub fn is_live(&self) -> bool {
        self.live
    }
    /// Turn-signal guidance for the player: the next turn on the lane route from `position` to
    /// `goal`, within `lookahead` metres. Re-plans only when the player's lane changes.
    /// Race guidance over the AI-section route (the one the rivals drive): the turn the player should
    /// take next, `Straight`, or `None` when the player has been driving against the route for a couple
    /// of seconds (the caller shows the hazard lights). The route is re-planned from the player's position whenever the goal
    /// changes, the player is more than `GUIDE_REPLAN_DISTANCE` from it (a missed turn) or it is
    /// `GUIDE_REPLAN_TICKS` old. The turn is read from the route's own geometry: the first place within
    /// the next junction ahead (within `GUIDE_LOOKAHEAD_SECONDS` of travel, 60-140 m) if the route
    /// leaves it turned by 40 degrees or more. `None` when no AI sections or
    /// route are available (the caller falls back to `guidance`).
    pub fn guidance_route(
        &mut self,
        position: Vec3,
        forward: Vec3,
        speed: f32,
        goal: Vec3,
        checkpoint: usize,
        tick: u64,
    ) -> Option<(Option<bp_traffic::route::Turn>, f32)> {
        const GUIDE_REPLAN_DISTANCE: f32 = 25.;
        const GUIDE_REPLAN_TICKS: u64 = 900;
        // the signal comes on only for the NEXT junction, and only when it is close: 3.5 s of travel,
        // kept between 60 and 140 m
        const GUIDE_MIN_LOOKAHEAD: f32 = 60.;
        const GUIDE_MAX_LOOKAHEAD: f32 = 140.;
        const GUIDE_LOOKAHEAD_SECONDS: f32 = 3.5;
        // route nodes within this distance behind the car are ignored
        const GUIDE_BEHIND_TRIM: f32 = 40.;
        // the guidance is asked 12 times a second: about 2 s facing the wrong way before it says turn around
        const WRONG_WAY_CHECKS: u32 = 24;
        let bal = &self.event.balance;
        if bal.sections.is_empty() || bal.lookup.is_empty() {
            return None;
        }
        let here = glam::Vec2::new(position.x, position.z);
        // the checkpoint's blocked sections and route quality, exactly as the rivals plan with them: the event
        // blocks shortcuts to force the intended road, and a route planned without them is not the race's route
        let key = [goal.x as i32, goal.z as i32, checkpoint as i32];
        let off_route = |route: &bp_ai::route::Route| {
            route
                .nodes()
                .windows(2)
                .map(|w| distance_to_segment(here, w[0].position(), w[1].position()))
                .fold(f32::MAX, f32::min)
                > GUIDE_REPLAN_DISTANCE
        };
        let stale = match &self.ai_guide {
            Some(g) => {
                g.goal != key
                    || tick.saturating_sub(g.planned_tick) > GUIDE_REPLAN_TICKS
                    || off_route(&g.route)
            }
            None => true,
        };
        if stale {
            let blocks = bal
                .block_sections
                .get(checkpoint)
                .map(Vec::as_slice)
                .unwrap_or(&[]);
            let quality = if blocks.is_empty() {
                bp_ai::astar::Quality::Low
            } else {
                bp_ai::astar::Quality::Medium
            };
            let route = bp_ai::router::find_route_between(
                &bal.sections,
                &bal.lookup,
                position,
                goal,
                quality,
                bal.distance_function,
                blocks,
            )?;
            let turning_around = self.ai_guide.as_ref().is_some_and(|g| g.turning_around);
            let wrong_way_checks = self.ai_guide.as_ref().map_or(0, |g| g.wrong_way_checks);
            self.ai_guide = Some(AiGuide {
                goal: key,
                route,
                planned_tick: tick,
                turning_around,
                wrong_way_checks,
            });
        }
        let mut nodes: Vec<(u16, glam::Vec2)> = self
            .ai_guide
            .as_ref()?
            .route
            .nodes()
            .iter()
            .map(|n| (n.section, n.position()))
            .collect();
        // A route planned from the player's position starts at the section whose centre is nearest, which in
        // a junction can be behind the car: the route then opens with a hop backwards. Nodes just behind the
        // car are not part of the way ahead, so they are dropped (a car really facing the wrong way on a
        // road still has the whole route behind it, so it is still seen).
        let heading_now = glam::Vec2::new(forward.x, forward.z).normalize_or_zero();
        if heading_now != glam::Vec2::ZERO {
            let mut skip = 0;
            while skip + 2 < nodes.len()
                && (nodes[skip].1 - here).dot(heading_now) < 0.
                && nodes[skip].1.distance(here) < GUIDE_BEHIND_TRIM
            {
                skip += 1;
            }
            nodes.drain(..skip);
        }
        let sections = &self.event.balance.sections;
        let route: Vec<(bool, glam::Vec2, u16)> = nodes
            .iter()
            .map(|&(section, position)| {
                (
                    sections
                        .get(section as usize)
                        .is_some_and(|sec| sec.portals.len() >= 3),
                    position,
                    section,
                )
            })
            .collect();
        let lookahead =
            (speed.abs() * GUIDE_LOOKAHEAD_SECONDS).clamp(GUIDE_MIN_LOOKAHEAD, GUIDE_MAX_LOOKAHEAD);
        let travel = glam::Vec2::new(forward.x, forward.z).normalize_or_zero();
        let ahead = route_ahead(&route, here, travel, lookahead)?;
        // facing against the route: turn around (shown as the hazard lights by the caller)
        let car = glam::Vec2::new(forward.x, forward.z).normalize_or_zero();
        if car != glam::Vec2::ZERO && ahead.heading != glam::Vec2::ZERO {
            let facing = car.dot(ahead.heading);
            if let Some(g) = self.ai_guide.as_mut() {
                g.wrong_way_checks = if facing < -0.5 {
                    g.wrong_way_checks + 1
                } else {
                    0
                };
                g.turning_around = if g.turning_around {
                    facing < 0.2
                } else {
                    g.wrong_way_checks >= WRONG_WAY_CHECKS
                };
                if g.turning_around {
                    // facing against the route: no turn, the caller shows the hazards
                    return Some((None, 0.));
                }
            }
        }
        Some((Some(ahead.turn), ahead.distance))
    }

    pub fn guidance(
        &mut self,
        position: Vec3,
        goal: Vec3,
        lookahead: f32,
    ) -> Option<bp_traffic::route::Turn> {
        let (lane, _, _) = bp_traffic::lane::nearest(&self.data, position, 25.)?;
        let key = (lane, goal.to_array().map(|v| v as i32));
        if self.guide.as_ref().map(|g| g.0) != Some(key) {
            let route = bp_traffic::route::find_route(&self.data, lane, goal).unwrap_or_default();
            self.guide = Some((key, route));
        }
        let route = &self.guide.as_ref()?.1;
        bp_traffic::route::next_turn(&self.data, route, position)
            .filter(|&(_, d)| d < lookahead)
            .map(|(t, _)| t)
    }
}

/// Host route hint for event rivals (`OpponentDestination`). APPROXIMATE: retail rivals follow
/// the race AI's A* route; here, when a rival has just crossed a junction, the junction's exits
/// (the previous lane's forward links into active hulls) are compared by the straight-line
/// distance from each exit lane's end to the destination, and the rival is moved onto the best
/// one at the same parameter. Lane speed state carries over.
/// Balancer route nodes for a lane route: one per lane end, with the AI section speed class under
/// it and the distance left along the route (`RouteNode::GetDistanceToCheckpoint`).
fn build_plan(data: &TrafficData, mut lanes: Vec<LaneId>) -> RivalPlan {
    lanes.truncate(bp_events::balance::MAX_TIMES);
    let lengths: Vec<f32> = lanes
        .iter()
        .map(|&l| data.lane(l).map_or(0., |(_, s)| s.length))
        .collect();
    let mut left: f32 = lengths.iter().sum();
    let nodes = lanes
        .iter()
        .zip(&lengths)
        .map(|(&l, len)| {
            left -= len;
            let end = data.lane(l).map_or(Vec3::ZERO, |(h, s)| {
                h.rungs[s.rung_offset + s.segments()].centre()
            });
            let position = glam::Vec2::new(end.x, end.z);
            bp_events::balance::RouteNode {
                position,
                speed_class: UNKNOWN_SPEED_CLASS,
                distance_to_checkpoint: left.max(0.),
            }
        })
        .collect();
    RivalPlan {
        lanes,
        nodes,
        ai: false,
        next: 0,
        route: None,
        driver: None,
        slow_time: 0.,
    }
}
/// A race car as a rival model: the player-style part list (body parts, then the four wheels last,
/// which is the order `publish` expects), the collision box from the deformation spec's handling
/// body dimensions and the mass from the handling record. The lane geometry fields are only read by
/// the fallback lane probe; they are derived from the wheel layout.
fn race_template(inst: &Install, asset: u64) -> Result<Template> {
    let name = bp_vehicle::decode_id(asset);
    let vehicle = format!("VEH_{name}_GR.BIN");
    let parts: Vec<bp_traffic::graphics::Part> = super::vehicle_parts(inst, &vehicle, true)?
        .into_iter()
        .map(|p| bp_traffic::graphics::Part {
            model: p.model,
            file: p.file,
            matrix: p.matrix,
        })
        .collect();
    anyhow::ensure!(parts.len() > 4, "{vehicle} has no body parts");
    let handling = super::load_handling(inst, &vehicle)?;
    anyhow::ensure!(
        handling.mass > 0. && handling.mass.is_finite(),
        "invalid mass for {name}"
    );
    let (_, _, _, placements) = super::wheel_info(inst, &vehicle)?;
    let at_file = inst
        .file_index(&format!("VEHICLES/VEH_{name}_AT.BIN"))
        .context("attribute file missing")?;
    let at_id = *inst
        .ids_of_type(at_file, 0x1001c)?
        .first()
        .context("no attribute block")?;
    let spec = bp_deform::DeformationSpec::parse(&inst.load(at_id, Some(at_file))?.main)
        .context("deformation spec")?;
    let half = Vec3::from(spec.handling_body_dimensions);
    let wheel_z = placements
        .iter()
        .map(|w| w.position[2].abs())
        .fold(0., f32::max);
    let radius = placements[0].scale[1] * 0.5;
    let geometry = Geometry {
        front_offset: wheel_z,
        back_offset: wheel_z,
        wheel_radius: radius,
        half_length: half.z,
        front_distance: wheel_z,
        half_extent: half,
        // the collision box sits on the road: its centre is half its height up
        collision_offset: Vec3::new(0., half.y + radius * 0.5, 0.),
    };
    let spec = super::load_deform_spec(inst, &vehicle);
    let ik_of_part = ik_map(parts.len(), &spec);
    Ok(Template {
        parts,
        geometry,
        mass: handling.mass,
        spec,
        ik_of_part,
    })
}
/// A rival's physics car from its vehicle's own handling and wheel data (the player's
/// `faithful_car`), standing on the road at the actor's pose with its speed.
fn rival_car(
    inst: &Install,
    asset: u64,
    matrix: Mat4,
    velocity: Vec3,
) -> Result<Box<vehicle_sim::car::Car>> {
    let name = format!("VEH_{}_GR.BIN", bp_vehicle::decode_id(asset));
    let handling = super::load_handling(inst, &name)?;
    let (_, _, _, placements) = super::wheel_info(inst, &name)?;
    let mut sim = super::faithful_car(inst, &name, Some(&handling), &placements)?;
    place_rival_car(&mut sim, matrix, velocity);
    Ok(Box::new(sim))
}
/// Pose a built rival car at `matrix` (car origin on the road) moving at `velocity`, wheels rolling.
fn place_rival_car(sim: &mut vehicle_sim::car::Car, matrix: Mat4, velocity: Vec3) {
    let rot = glam::Quat::from_mat3(&Mat3::from_mat4(matrix)).normalize();
    sim.body.rot = Mat3::from_quat(rot);
    sim.body.pos = matrix.w_axis.truncate() + rot * Vec3::new(0., sim.rest_height(), 0.);
    sim.body.update_world_inertia();
    sim.body.lin = velocity;
    let forward_speed = velocity.dot(sim.body.z_axis());
    for (w, s) in sim.wheels.iter_mut().zip(&sim.susp.wheels) {
        w.omega = forward_speed / s.radius;
    }
}
/// What lies ahead of the player on a guidance route (`route_ahead`).
struct RouteAhead {
    /// The route's direction at the player.
    heading: glam::Vec2,
    /// The turn at the first junction still ahead within the look-ahead (`Straight` when there is
    /// none, or the route carries straight through it) and its distance.
    turn: bp_traffic::route::Turn,
    distance: f32,
}

/// The geometry of race guidance. `route` is the route's nodes: (is a junction section, position,
/// section). A turn is the change of the road's direction measured over `CHORD` metres BEFORE the
/// junction and AFTER it, so the route zigzagging through the junction (it enters and leaves by
/// different edge portals, 10-20 m apart) is not read as a turn. Only the first junction ahead counts.
fn route_ahead(
    route: &[(bool, glam::Vec2, u16)],
    here: glam::Vec2,
    travel: glam::Vec2,
    lookahead: f32,
) -> Option<RouteAhead> {
    use bp_traffic::route::Turn;
    /// Metres of road either side of the junction that give the direction in and out.
    const CHORD: f32 = 60.;
    /// The route must turn by at least this much (degrees) through a junction to be a turn.
    const TURN_ANGLE: f32 = 40.;
    /// Metres of route needed before a junction to measure the road coming in from the route itself.
    const MIN_BEFORE: f32 = 40.;
    if route.len() < 2 {
        return None;
    }
    let nearest = (0..route.len() - 1).min_by(|&a, &b| {
        distance_to_segment(here, route[a].1, route[a + 1].1).total_cmp(&distance_to_segment(
            here,
            route[b].1,
            route[b + 1].1,
        ))
    })?;
    let mut cum = vec![0.0f32; route.len()];
    for i in 1..route.len() {
        cum[i] = cum[i - 1] + route[i - 1].1.distance(route[i].1);
    }
    let seg = route[nearest + 1].1 - route[nearest].1;
    let along = ((here - route[nearest].1).dot(seg) / seg.length_squared().max(1e-6)).clamp(0., 1.);
    let s_player = cum[nearest] + along * seg.length();
    // the route's point `s` metres from its start (clamped to its ends)
    let point_at = |s: f32| -> glam::Vec2 {
        let i = cum.partition_point(|&c| c <= s).clamp(1, route.len() - 1);
        let span = (cum[i] - cum[i - 1]).max(1e-6);
        route[i - 1]
            .1
            .lerp(route[i].1, ((s - cum[i - 1]) / span).clamp(0., 1.))
    };
    let heading = (point_at(s_player + 25.) - point_at(s_player)).normalize_or_zero();
    let mut i = 0;
    while i < route.len() {
        let section = route[i].2;
        let mut j = i;
        while j + 1 < route.len() && route[j + 1].2 == section {
            j += 1;
        }
        if route[i].0 {
            let (entry, exit) = (cum[i] - s_player, cum[j] - s_player);
            if exit >= -5. {
                if entry > lookahead {
                    break;
                }
                // the road in: the route's last CHORD metres before the junction; when the route starts closer than
                // MIN_BEFORE to it (a freshly planned route opens with a hop that is not the road), the
                // direction the player is travelling in stands in
                let before = if cum[i] >= MIN_BEFORE {
                    (point_at(cum[i]) - point_at(cum[i] - CHORD)).normalize_or_zero()
                } else {
                    travel
                };
                let after = (point_at(cum[j] + CHORD) - point_at(cum[j])).normalize_or_zero();
                let mut turn = Turn::Straight;
                if before != glam::Vec2::ZERO && after != glam::Vec2::ZERO {
                    let angle = before.perp_dot(after).atan2(before.dot(after)).to_degrees();
                    if angle.abs() >= TURN_ANGLE {
                        // the world is right-handed with a car's nose along +z, so its left is +x: perp_dot > 0 is
                        // counter-clockwise in (x, z), a turn toward -x, which is a right turn
                        turn = if angle > 0. { Turn::Right } else { Turn::Left };
                    }
                }
                return Some(RouteAhead {
                    heading,
                    turn,
                    distance: entry.max(0.),
                });
            }
        }
        i = j + 1;
    }
    Some(RouteAhead {
        heading,
        turn: Turn::Straight,
        distance: 0.,
    })
}

/// Do two ground-plane boxes (centre, unit forward, half width, half length) overlap, with `margin` to spare?
fn footprints_overlap(
    a: (glam::Vec2, glam::Vec2, f32, f32),
    b: (glam::Vec2, glam::Vec2, f32, f32),
    margin: f32,
) -> bool {
    let (ca, fa, wa, la) = a;
    let (cb, fb, wb, lb) = b;
    let (ra, rb) = (glam::Vec2::new(fa.y, -fa.x), glam::Vec2::new(fb.y, -fb.x));
    let d = cb - ca;
    [fa, ra, fb, rb].iter().all(|axis| {
        let radius = |f: glam::Vec2, r: glam::Vec2, w: f32, l: f32| {
            (f.dot(*axis)).abs() * l + (r.dot(*axis)).abs() * w
        };
        d.dot(*axis).abs() < radius(fa, ra, wa, la) + radius(fb, rb, wb, lb) + margin
    })
}

/// `matrix` moved along its own heading, away from whatever it overlaps, until its footprint is clear of every
/// other car in `footprints` (`skip`'s own entry excluded). Unchanged when it is already clear or cannot be cleared.
fn clear_of_others(
    matrix: Mat4,
    half: Vec3,
    offset: Vec3,
    footprints: &[(Option<usize>, glam::Vec2, glam::Vec2, f32, f32)],
    skip: usize,
) -> Mat4 {
    const MARGIN: f32 = 0.4;
    const STEP: f32 = 0.25;
    const MAX: f32 = 10.;
    let forward = glam::Vec2::new(matrix.z_axis.x, matrix.z_axis.z).normalize_or(glam::Vec2::Y);
    let centre = matrix.transform_point3(offset);
    let mine = |shift: f32| {
        (
            glam::Vec2::new(centre.x, centre.z) + forward * shift,
            forward,
            half.x,
            half.z,
        )
    };
    let blocked = |shift: f32| {
        footprints
            .iter()
            .filter(|f| f.0 != Some(skip))
            .any(|&(_, c, f, w, l)| footprints_overlap(mine(shift), (c, f, w, l), MARGIN))
    };
    if !blocked(0.) {
        return matrix;
    }
    // away from the nearest car that overlaps: ahead of it moves forward, behind it moves back
    let away = footprints
        .iter()
        .filter(|f| f.0 != Some(skip) && footprints_overlap(mine(0.), (f.1, f.2, f.3, f.4), MARGIN))
        .map(|f| (f.1 - glam::Vec2::new(centre.x, centre.z)).dot(forward))
        .next()
        .map_or(1., |along| if along > 0. { -1. } else { 1. });
    for direction in [away, -away] {
        let mut shift = STEP;
        while shift <= MAX {
            if !blocked(direction * shift) {
                return Mat4::from_translation(
                    Vec3::new(forward.x, 0., forward.y) * direction * shift,
                ) * matrix;
            }
            shift += STEP;
        }
    }
    matrix
}
/// Distance from `p` to the segment `a`-`b`.
fn distance_to_segment(p: glam::Vec2, a: glam::Vec2, b: glam::Vec2) -> f32 {
    let ab = b - a;
    let len2 = ab.length_squared();
    let t = if len2 > 0. {
        ((p - a).dot(ab) / len2).clamp(0., 1.)
    } else {
        0.
    };
    p.distance(a + ab * t)
}
fn take_lane(
    data: &TrafficData,
    p: &mut LaneProbe,
    best: LaneId,
    geometry: Geometry,
) -> Result<()> {
    if best == p.lane {
        return Ok(());
    }
    let (_, s) = data.lane(best).context("route lane missing")?;
    let parameter = p.parameter.min(s.segments() as f32 - 0.001).max(0.);
    let mut probe = LaneProbe::new(data, best, parameter, geometry)?;
    std::mem::swap(&mut probe.speed_state, &mut p.speed_state);
    probe.transitions = p.transitions;
    probe.travelled = p.travelled;
    *p = probe;
    Ok(())
}
fn steer_toward(
    data: &TrafficData,
    active: &[u16],
    p: &mut LaneProbe,
    previous: LaneId,
    destination: Vec3,
    geometry: Geometry,
) -> Result<()> {
    let Some((_, section)) = data.lane(previous) else {
        return Ok(());
    };
    let end_of = |lane: LaneId| -> Option<f32> {
        let (h, s) = data.lane(lane)?;
        Some(
            h.rungs[s.rung_offset + s.segments()]
                .centre()
                .distance_squared(destination),
        )
    };
    let best = section
        .forward
        .iter()
        .flatten()
        .copied()
        .filter(|l| active.contains(&l.hull))
        .filter_map(|l| end_of(l).map(|d| (l, d)))
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .map(|(l, _)| l);
    let Some(best) = best.filter(|&b| b != p.lane) else {
        return Ok(());
    };
    let (_, s) = data.lane(best).context("route hint lane missing")?;
    let parameter = p.parameter.min(s.segments() as f32 - 0.001).max(0.);
    let mut probe = LaneProbe::new(data, best, parameter, geometry)?;
    std::mem::swap(&mut probe.speed_state, &mut p.speed_state);
    probe.transitions = p.transitions;
    probe.travelled = p.travelled;
    *p = probe;
    Ok(())
}
fn actor_shape(a: &Actor, t: &Template) -> BoxShape {
    BoxShape {
        centre: a.matrix.transform_point3(t.geometry.collision_offset),
        axes: Mat3::from_mat4(a.matrix),
        half: t.geometry.half_extent,
        velocity: a.body.as_ref().map_or_else(
            || a.probe.as_ref().map_or(Vec3::ZERO, |p| p.vehicle.velocity),
            |b| b.lin,
        ),
    }
}
fn previous_shape(a: &Actor, t: &Template) -> BoxShape {
    let mut shape = actor_shape(a, t);
    shape.centre = a
        .previous_matrix
        .transform_point3(t.geometry.collision_offset);
    shape.axes = Mat3::from_mat4(a.previous_matrix);
    shape
}

/// The panes of a rival's glass, as world quads (windscreen, rear screen, both side windows), for the shards a smash
/// throws. Rivals carry no pane model, so the quads are laid out on the car's box.
fn rival_glass(a: &Actor, t: &Template, velocity: Vec3) -> Vec<bp_deform::parts::GlassEvent> {
    let s = actor_shape(a, t);
    let (hx, hy, hz) = (s.half.x, s.half.y, s.half.z);
    let at = |x: f32, y: f32, z: f32| s.centre + s.axes * Vec3::new(x * hx, y * hy, z * hz);
    let dir = |x: f32, y: f32, z: f32| (s.axes * Vec3::new(x, y, z)).normalize_or_zero();
    let panes = [
        // windscreen, rear screen, left and right windows
        (
            [
                at(-0.75, 0.35, 0.45),
                at(0.75, 0.35, 0.45),
                at(0.75, 0.95, 0.1),
                at(-0.75, 0.95, 0.1),
            ],
            dir(0., 0.6, 0.8),
        ),
        (
            [
                at(0.75, 0.35, -0.4),
                at(-0.75, 0.35, -0.4),
                at(-0.75, 0.95, -0.1),
                at(0.75, 0.95, -0.1),
            ],
            dir(0., 0.6, -0.8),
        ),
        (
            [
                at(-1., 0.3, -0.3),
                at(-1., 0.3, 0.25),
                at(-1., 0.85, 0.15),
                at(-1., 0.85, -0.25),
            ],
            dir(-1., 0., 0.),
        ),
        (
            [
                at(1., 0.3, 0.25),
                at(1., 0.3, -0.3),
                at(1., 0.85, -0.25),
                at(1., 0.85, 0.15),
            ],
            dir(1., 0., 0.),
        ),
    ];
    panes
        .into_iter()
        .enumerate()
        .map(|(pane, (corners, normal))| bp_deform::parts::GlassEvent {
            pane,
            part_type: 16,
            state: bp_deform::parts::GlassState::Smashed,
            crack_amount: 1.,
            corners,
            normal,
            vehicle: a.matrix,
            velocity,
            suppress_smash: false,
        })
        .collect()
}
fn promote(a: &mut Actor, t: &Template) {
    if a.body.is_some() {
        return;
    }
    let shape = actor_shape(a, t);
    let mut body = Body::new(t.mass, shape.half, shape.centre);
    body.rot = shape.axes;
    body.lin = shape.velocity;
    body.update_world_inertia();
    a.body = Some(body);
}
/// What one tick of a dented car's part model tore off or let swing loose.
#[derive(Default)]
struct PartsStep {
    parts: Vec<bp_deform::parts::PartEvent>,
    wheels: Vec<usize>,
    /// Panes that smashed this tick.
    glass: Vec<bp_deform::parts::GlassEvent>,
}
/// One tick of the part model of a struck car (`DeformState::step_parts` and friends, as the player's car runs them):
/// panels whose tag points were pulled too far swing loose or come off, shed panels and wheels fall and bounce, and a
/// wheel that was pulled off its hub at speed leaves the car. `world(centre, radius)` returns (point, normal, depth)
/// contacts with the road and scenery.
fn step_parts(
    a: &mut Actor,
    t: &Template,
    bounds: &HashMap<u64, Option<(Vec3, Vec3)>>,
    dt: f32,
    world: &dyn Fn(Vec3, f32) -> Vec<(Vec3, Vec3, f32)>,
) -> PartsStep {
    let n = t.parts.len();
    let Some(d) = a.dent.as_mut() else {
        return PartsStep::default();
    };
    if n < 4 {
        return PartsStep::default();
    }
    let rot = Mat3::from_mat4(a.matrix);
    let (lin, ang) = match (&a.body, &a.car) {
        (Some(b), _) => (b.lin, b.ang),
        (None, Some(c)) => (c.body.lin, c.body.ang),
        _ => (
            a.probe.as_ref().map_or(Vec3::ZERO, |p| p.vehicle.velocity),
            Vec3::ZERO,
        ),
    };
    let frame = bp_deform::parts::CarFrame {
        rot,
        pos: a.matrix.w_axis.truncate(),
        lin,
        ang,
    };
    // Glass depends on the deformation spec alone: a pane cracks, then smashes, as its four points are pulled away.
    // The model origin is the frame origin, so the pane corners are offset by the mesh offset.
    let panes_before: Vec<_> = (0..d.def.spec.glass.len())
        .map(|pi| d.def.glass_state(pi))
        .collect();
    let glass: Vec<_> = d
        .def
        .update_glass_events(&frame, Vec3::from(d.def.spec.mesh_offset), false)
        .into_iter()
        .filter(|e| e.state == bp_deform::parts::GlassState::Smashed)
        .collect();
    if (0..panes_before.len()).any(|pi| d.def.glass_state(pi) != panes_before[pi]) {
        d.dirty = true;
    }
    if !d.configured {
        // the part model needs each panel's placement and the box of its mesh; the meshes are known once drawn
        let mut geometry: Vec<Option<bp_deform::parts::PartGeometry>> =
            vec![None; d.def.spec.parts.len()];
        for (k, p) in t.parts[..n - 4].iter().enumerate() {
            let Some(ip) = t.ik_of_part.get(k).copied().flatten() else {
                continue;
            };
            let Some(b) = bounds.get(&p.model) else {
                return PartsStep {
                    glass,
                    ..PartsStep::default()
                };
            };
            geometry[ip] = Some(bp_deform::parts::PartGeometry {
                placement: p.matrix,
                bounds: *b,
            });
        }
        // the car's model origin is the part model's frame origin
        d.def.configure_parts(geometry, Vec3::ZERO);
        d.configured = true;
    }
    let parts = d.def.step_parts(&frame, a.crashing, dt, world);
    let wheel_mats: [Mat4; 4] = std::array::from_fn(|i| a.matrix * t.parts[n - 4 + i].matrix);
    let spin = [lin.dot(rot.z_axis) / t.geometry.wheel_radius.max(0.1); 4];
    let wheels = d
        .def
        .step_wheels(&frame, a.crashing, false, wheel_mats, spin);
    d.def.step_free_parts(dt, None, world);
    if !parts.is_empty() || !wheels.is_empty() {
        d.dirty = true;
    }
    if let Some(c) = a.car.as_mut() {
        for &i in &wheels {
            c.susp.wheels[i].detached = true;
        }
    }
    PartsStep {
        parts,
        wheels,
        glass,
    }
}
fn update_matrix(a: &mut Actor, t: &Template) {
    if let Some(body) = &a.body {
        a.matrix = Mat4::from_rotation_translation(
            glam::Quat::from_mat3(&body.rot),
            body.pos - body.rot * t.geometry.collision_offset,
        );
    }
}
fn traffic_info(a: &Actor, t: &Template) -> impact::TrafficCar {
    let shape = actor_shape(a, t);
    impact::TrafficCar {
        crashing: a.crashing,
        mass: t.mass,
        velocity: shape.velocity,
        forward: shape.axes.z_axis,
        trailer: false,
        articulated_cab: false,
        check_owner: a.check_owner,
    }
}
fn race_info(a: &Actor, t: &Template, slot: usize, crash_speed: f32) -> impact::RaceCar {
    let shape = actor_shape(a, t);
    impact::RaceCar {
        index: (slot + 1) as u16,
        kind: impact::RaceCarKind::Opponent,
        crashing: a.crashing,
        mass: t.mass,
        velocity: shape.velocity,
        up: shape.axes.y_axis,
        forward: shape.axes.z_axis,
        vulnerability: 1.,
        crash_speed,
    }
}
/// A rival's side of the race-car crash ladder (`race_car_contact`): its AI type, crash state, mass,
/// Up axis and ledger. Vulnerability is 1 for every rival, as in `race_info`.
fn rival_pair(a: &Actor, t: &Template, crash_speed: f32) -> race_car::PairCar {
    let shape = actor_shape(a, t);
    race_car::PairCar {
        is_ai: a.role == VehicleRole::Opponent,
        is_network: false,
        crashing: a.crashing,
        mass: t.mass,
        vulnerability: if a.race.vulnerable_time > 0. {
            VULNERABILITY_AI
        } else {
            1.
        },
        crash_speed,
        up: shape.axes.y_axis,
        last_attacker: a.race.last_attacker,
        last_contacted: a.race.last_contacted,
        time_since_contact: a.race.time_since_contact,
        time_crashing: a.race.time_crashing,
    }
}
/// The race-car crash ladder's verdict on one car-vs-car contact (CheckForAllTypesOfImpacts, BrnVehicleManager.cpp:595-900),
/// applied the same way at both call sites.
#[derive(Debug, Clone, Copy, PartialEq)]
enum LadderVerdict {
    /// HandleRaceCarRaceCarContact's early-outs or the energy gate (:382-383, :746): no rung ran.
    Nothing,
    /// A pair rung decided (`race_car_contact::decide`). Its crash flags are authoritative, even when they crash nothing.
    Pair(PairOutcome),
    /// The geometric rungs or the paint rung classified the contact. `ContactClass::None` when the ladder fell through.
    Geometric(ContactClass),
}

/// The one ordered contact ladder for a car-vs-car contact (research/vehicle/contact_ladder.md section 3):
/// `pair` is `race_car_contact::pair_step` (early-outs, energy gate, player slam, pile-on). Only on `Continue` do the
/// geometric rungs run (`geometric`, `takedown::classify_contact` with `online = false`), and only when those return
/// `ContactClass::None` does the paint rung run (`paint`, CheckForSlamAndTradingPaint). The closures are lazy so a
/// rung that the ladder stops before is never evaluated. The stationary-target rung is online only and is not run.
fn run_ladder(
    pair: PairStep,
    geometric: impl FnOnce() -> ContactClass,
    paint: impl FnOnce() -> Option<PaintOutcome>,
) -> LadderVerdict {
    match pair {
        PairStep::Skipped | PairStep::EnergyRejected => LadderVerdict::Nothing,
        PairStep::Decided(outcome) => LadderVerdict::Pair(outcome),
        PairStep::Continue => {
            let geo = geometric();
            if geo != ContactClass::None {
                return LadderVerdict::Geometric(geo);
            }
            LadderVerdict::Geometric(match paint() {
                Some(outcome) => paint_class(outcome),
                None => ContactClass::None,
            })
        }
    }
}

/// The contact-level result of CheckForSlamAndTradingPaint, as the host applies a geometric verdict. The fatal-speed arm
/// is a crash (`SetRaceCarCrashing` with no takedown credit). The arms that set an impact are force only, read as the
/// shove tiers: Slam -> Shunt, BoostSlam -> BoostShunt, TradingPaint -> Nudge. HOST MAPPING, UNCERTAIN: the console's
/// force for a paint slam was not read, so the shunt magnitude is the existing shunt's.
fn paint_class(outcome: PaintOutcome) -> ContactClass {
    if outcome.crash_a || outcome.crash_b {
        // The fatal arm crashes both cars; the only car it would spare is a network car, and this host has none here.
        return ContactClass::Crash;
    }
    match (outcome.impact, outcome.a_aggresses) {
        (Some(impact), Some(a_aggresses)) => {
            let impact = match impact {
                PaintImpact::Slam => ShoveImpact::Shunt,
                PaintImpact::BoostSlam => ShoveImpact::BoostShunt,
                PaintImpact::TradingPaint => ShoveImpact::Nudge,
            };
            let aggressor = if a_aggresses { Side::A } else { Side::B };
            ContactClass::Shove {
                impact,
                aggressor,
                victim: aggressor.other(),
            }
        }
        _ => ContactClass::None,
    }
}

/// A rival's side of the geometric rungs (`takedown::ImpactCar`), read from its pre-solve transform and velocity.
fn rival_impact(a: &Actor, t: &Template, slot: usize) -> vehicle_sim::takedown::ImpactCar {
    let rs = actor_shape(a, t);
    vehicle_sim::takedown::ImpactCar {
        entity_id: id(slot, a.role).word(),
        origin: rs.centre,
        right: rs.axes.x_axis,
        up: rs.axes.y_axis,
        forward: rs.axes.z_axis,
        aabb_min: -rs.half,
        aabb_max: rs.half,
        velocity: rs.velocity,
        mass: t.mass,
        air_time: 0.,
        crashing: a.crashing,
        network: false,
        player: false,
        recently_impacted: false,
        boosting: false,
    }
}

/// A rival's side of CheckForSlamAndTradingPaint. Its steering is the physics car's when the AI drives one (a lane
/// rival has none, so 0), and its grind counters are its own ledger's. UNCERTAIN: `no_impact_time` and
/// `being_slammed_by_other` are not tracked by the host yet, so they are 0 and false here.
fn rival_paint(a: &Actor, t: &Template) -> PaintCar {
    let rs = actor_shape(a, t);
    PaintCar {
        kind: impact::RaceCarKind::Opponent,
        crashing: a.crashing,
        no_impact_time: 0.,
        position: rs.centre,
        at: rs.axes.z_axis,
        right: rs.axes.x_axis,
        raw_slam_steering: a.car.as_ref().map_or(0., |c| c.controls.steering),
        being_slammed_by_other: false,
        boost: false,
        frames_since_player_grinding_other: a.race.grind_player.frames_since,
        frames_since_other_grinding_player: a.race.grind_rival.frames_since,
    }
}

/// Host actor/world response uses the player's triangle scene. Corner travel rays
/// prevent translational wall tunneling; endpoint sphere contacts retain grounding.
/// HOST VALUES (`reconcile_physical`): how far in front of a surface the box centre is put back when its
/// travel crosses one, and the most a single buried corner may move the body in one step (m).
const CENTRE_SKIN: f32 = 0.05;
/// HOST VALUE: a wrecked rival's body box keeps this much (m) clear of the road under it, so an upright wreck
/// still rests on its wheels rather than scraping its box along the road.
const WRECK_BOX_LIFT: f32 = 0.15;
/// HOST VALUE: the floor (m above the road) of a driving rival's body box. Kerbs and the lips of pavements are lower and
/// are met by the wheels; walls, barriers and other cars stand well above it.
const DRIVING_BOX_FLOOR: f32 = 0.45;
const MAX_CORNER_PUSH: f32 = 2.;
fn step_physical(
    body: &mut Body,
    half: Vec3,
    dt: f32,
    crashing: bool,
    ground: &collision_bp::CollisionWorld,
    entity: u32,
    tick: u64,
) -> Option<CollisionResult> {
    let previous = body.pos;
    let previous_rot = body.rot;
    body.lin.y -= 9.81 * dt;
    if crashing {
        // `Car::update_crashing` (research/vehicle/crash.md section 4): velocity and spin damped by
        // 0.995^(60 dt), spin clamped to +-6.5 rad/s about each body axis.
        let k = WRECK_DAMPING.powf(dt * 60.);
        body.lin *= k;
        body.ang *= k;
        for axis in [body.rot.x_axis, body.rot.y_axis, body.rot.z_axis] {
            let about = body.ang.dot(axis);
            body.ang += axis * (about.clamp(-WRECK_MAX_SPIN, WRECK_MAX_SPIN) - about);
        }
    }
    body.integrate_transform(dt);
    reconcile_physical(
        body,
        previous,
        previous_rot,
        half,
        Vec3::ZERO,
        ground,
        entity,
        tick,
    )
}
/// Endpoint world correction shared by normal actor stepping and CCD impulse drift. The box is `half` about
/// `body.pos + body.rot * offset`.
///
/// Besides the corner travel rays and the 0.1 m corner spheres, a ray from the box centre to each corner
/// catches a corner that is already behind a surface (a slow corner never casts a travel ray, and a sphere
/// whose centre has crossed a triangle reports the triangle's far side), and the centre's own travel is
/// swept at any speed. Contact normals face the box centre. Without these a wreck settling or rolling
/// slowly could sink a corner past the road and then be pushed on through it.
fn reconcile_physical(
    body: &mut Body,
    previous: Vec3,
    previous_rot: Mat3,
    half: Vec3,
    offset: Vec3,
    ground: &collision_bp::CollisionWorld,
    entity: u32,
    tick: u64,
) -> Option<CollisionResult> {
    let mut strongest: Option<CollisionResult> = None;
    // the centre's travel
    {
        let (from, to) = (
            previous + previous_rot * offset,
            body.pos + body.rot * offset,
        );
        let travel = to - from;
        let distance = travel.length();
        if distance > 1e-4 {
            if let Some(hit) =
                ground.raycast(from.to_array(), (travel / distance).to_array(), distance)
            {
                let normal = Vec3::from(hit.normal);
                let point = Vec3::from(hit.point);
                body.pos += normal * ((point - to).dot(normal) + CENTRE_SKIN);
                resolve_world(body, point, normal, entity, tick, &mut strongest);
            }
        }
    }
    for x in [-half.x, half.x] {
        for y in [-half.y, half.y] {
            for z in [-half.z, half.z] {
                let local = offset + Vec3::new(x, y, z);
                let point = body.pos + body.rot * local;
                let from = previous + previous_rot * local;
                let travel = point - from;
                let distance = travel.length();
                if distance > 0.1 {
                    if let Some(hit) =
                        ground.raycast(from.to_array(), (travel / distance).to_array(), distance)
                    {
                        let normal = Vec3::from(hit.normal);
                        let contact_point = Vec3::from(hit.point);
                        let overrun = (point - contact_point).dot(-normal).max(0.);
                        if body.lin.dot(normal) < -0.5 {
                            body.pos += normal * overrun;
                            resolve_world(
                                body,
                                contact_point,
                                normal,
                                entity,
                                tick,
                                &mut strongest,
                            );
                        }
                    }
                }
                // a corner behind a surface the box centre is in front of (the ray's normal faces the centre)
                let centre = body.pos + body.rot * offset;
                let point = body.pos + body.rot * local;
                let arm = point - centre;
                let length = arm.length();
                if length > 1e-4 {
                    if let Some(hit) =
                        ground.raycast(centre.to_array(), (arm / length).to_array(), length)
                    {
                        let normal = Vec3::from(hit.normal);
                        let contact_point = Vec3::from(hit.point);
                        let depth = (contact_point - point).dot(normal);
                        if depth > 0. {
                            body.pos += normal * depth.min(MAX_CORNER_PUSH);
                            resolve_world(
                                body,
                                contact_point,
                                normal,
                                entity,
                                tick,
                                &mut strongest,
                            );
                        }
                    }
                }
                let centre = body.pos + body.rot * offset;
                let point = body.pos + body.rot * local;
                for c in ground.sphere_contacts(point.to_array(), 0.1, 8) {
                    let contact_point = Vec3::from(c.point);
                    let mut normal = Vec3::from(c.normal);
                    if normal.dot(centre - contact_point) < 0. {
                        normal = -normal;
                    }
                    resolve_world(body, contact_point, normal, entity, tick, &mut strongest);
                    body.pos += normal * c.depth.max(0.).min(1.);
                }
            }
        }
    }
    strongest
}
/// `BP_PHASE_LOG`: how deep (m) the box's deepest corner sits behind world geometry, by a ray from the box
/// centre to each corner (0 when every corner is in the open).
fn buried_depth(centre: Vec3, rot: Mat3, half: Vec3, ground: &collision_bp::CollisionWorld) -> f32 {
    let mut deepest = 0f32;
    for x in [-half.x, half.x] {
        for y in [-half.y, half.y] {
            for z in [-half.z, half.z] {
                let arm = rot * Vec3::new(x, y, z);
                let length = arm.length();
                if let Some(hit) =
                    ground.raycast(centre.to_array(), (arm / length).to_array(), length)
                {
                    deepest = deepest.max(length - hit.t);
                }
            }
        }
    }
    deepest
}
/// `BP_PHASE_LOG`: report a box with a corner more than 0.2 m behind world geometry, or a box centre with no
/// surface within 6 m below it but one within 4 m above it (under the map).
#[allow(clippy::too_many_arguments)]
fn phase_log(
    tick: u64,
    slot: usize,
    role: VehicleRole,
    path: &str,
    crashing: bool,
    centre: Vec3,
    rot: Mat3,
    half: Vec3,
    lin: Vec3,
    ground: &collision_bp::CollisionWorld,
) {
    let depth = buried_depth(centre, rot, half, ground);
    let under = ground
        .raycast(centre.to_array(), [0., -1., 0.], 6.)
        .is_none()
        && ground
            .raycast(centre.to_array(), [0., 1., 0.], 4.)
            .is_some();
    if depth > 0.2 || under {
        eprintln!("PHASE t{tick} slot {slot} {role:?} {path} crashing {crashing} depth {depth:.2} under {under} centre {centre:.1?} lin {lin:.1?} up {:.2}", rot.y_axis.y);
    }
}
fn phase_log_enabled() -> bool {
    use std::sync::OnceLock;
    static ON: OnceLock<bool> = OnceLock::new();
    *ON.get_or_init(|| std::env::var_os("BP_PHASE_LOG").is_some())
}
fn resolve_world(
    body: &mut Body,
    point: Vec3,
    normal: Vec3,
    entity: u32,
    tick: u64,
    strongest: &mut Option<CollisionResult>,
) {
    let closing = -body.point_velocity(point, Space::World).dot(normal);
    if closing <= 0. {
        return;
    }
    let arm = point - body.pos;
    let inverse =
        1. / body.mass + normal.dot((body.world_inverse_inertia() * arm.cross(normal)).cross(arm));
    let impulse = closing / inverse.max(1e-8);
    let pre = body.lin;
    let relative = body.point_velocity(point, Space::World);
    body.add_local_impulse(normal * impulse, Space::World, point, Space::World);
    body.calculate_new_velocity(0.);
    if normal.y >= 0.7 {
        // Coulomb friction against the road: without it a free body slides and spins for ever.
        let slip = body.point_velocity(point, Space::World);
        let tangent = slip - normal * slip.dot(normal);
        let speed = tangent.length();
        if speed > 1e-4 {
            let dir = tangent / speed;
            let inverse = 1. / body.mass
                + dir.dot((body.world_inverse_inertia() * arm.cross(dir)).cross(arm));
            let stop = speed / inverse.max(1e-8);
            body.add_local_impulse(
                -dir * stop.min(ROAD_FRICTION * impulse),
                Space::World,
                point,
                Space::World,
            );
            body.calculate_new_velocity(0.);
        }
    }
    // Ground support is not a gameplay crash. Wall/roof impact evidence still
    // reaches damage and attribution through the same shared result.
    if normal.y < 0.7 && closing >= 2. && strongest.as_ref().is_none_or(|s| impulse > s.impulse) {
        *strongest = Some(
            CollisionResult::new(
                entity,
                None,
                tick,
                point,
                normal,
                [pre, Vec3::ZERO],
                impulse,
                CollisionCategory::World,
            )
            .with_relative_velocity(relative),
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use bp_traffic::route::Turn;
    use glam::Vec2;

    #[test]
    fn a_grind_is_one_car_on_a_wall_against_the_other_at_four_metres_a_second() {
        assert_eq!(
            grind_side(false, false, 20., false, true, 20.),
            Some(GrindSide::PlayerGrinds)
        );
        assert_eq!(
            grind_side(false, true, 20., false, false, 20.),
            Some(GrindSide::RivalGrinds)
        );
        assert_eq!(
            grind_side(false, true, 20., false, true, 20.),
            None,
            "both on a wall"
        );
        assert_eq!(
            grind_side(false, false, 20., false, false, 20.),
            None,
            "no wall"
        );
        assert_eq!(
            grind_side(false, false, 3.9, false, true, 20.),
            None,
            "player too slow"
        );
        assert_eq!(
            grind_side(false, false, 20., false, true, 3.9),
            None,
            "rival too slow"
        );
        assert_eq!(
            grind_side(true, false, 20., true, true, 20.),
            None,
            "both crashing"
        );
    }

    #[test]
    fn a_sustained_grind_takes_the_rival_down_once_after_one_second() {
        let dt = 1. / 60.;
        let mut arm = GrindArm {
            duration: 0.,
            frames_since: 0x80,
        };
        let (mut edges, mut takedowns, mut crashing) = (0, 0, false);
        for _ in 0..300 {
            let s = grind_tick(
                &mut arm,
                true,
                dt,
                KF_GRINDING_DURATION_FOR_GUI_SECONDS,
                crashing,
            );
            edges += s.gui_edge as u32;
            if s.takedown {
                takedowns += 1;
                crashing = true;
            }
        }
        assert_eq!(edges, 1);
        assert_eq!(takedowns, 1);
    }

    #[test]
    fn a_contact_gap_past_the_timeout_restarts_the_grind_clock_and_a_rival_grind_needs_two_seconds()
    {
        let dt = 1. / 60.;
        let mut arm = GrindArm {
            duration: 0.,
            frames_since: 0x80,
        };
        for _ in 0..36 {
            grind_tick(
                &mut arm,
                true,
                dt,
                KF_OTHER_GRINDING_TAKEDOWN_SECONDS,
                false,
            );
        }
        assert!(arm.duration > 0.5);
        // 31 frames without contact: past KU8_GRINDING_FRAMES_TIMEOUT (30), so the clock is reset.
        for _ in 0..31 {
            grind_tick(
                &mut arm,
                false,
                dt,
                KF_OTHER_GRINDING_TAKEDOWN_SECONDS,
                false,
            );
        }
        assert_eq!(arm.duration, 0.);
        // Another 0.6 s of contact is short of the 2.0 s rival-grind takedown.
        let mut any = false;
        for _ in 0..36 {
            any |= grind_tick(
                &mut arm,
                true,
                dt,
                KF_OTHER_GRINDING_TAKEDOWN_SECONDS,
                false,
            )
            .takedown;
        }
        assert!(!any);
    }

    /// Route nodes from `points` with the node-index ranges in `junctions` flagged as junction sections
    /// (one section per range; other nodes get their own section).
    fn route_with(points: &[(f32, f32)], junctions: &[(usize, usize)]) -> Vec<(bool, Vec2, u16)> {
        points
            .iter()
            .enumerate()
            .map(|(i, &(x, z))| {
                let j = junctions
                    .iter()
                    .position(|&(lo, hi)| (lo..=hi).contains(&i));
                (
                    j.is_some(),
                    Vec2::new(x, z),
                    j.map_or(1000 + i as u16, |k| k as u16),
                )
            })
            .collect()
    }

    #[test]
    fn a_straight_route_zigzagging_through_a_junction_is_not_a_turn() {
        // straight along z, but the nodes inside the junction (z 100..140) weave 9 m either way, as portal
        // positions on a wide junction's edges do
        let pts: Vec<(f32, f32)> = (0..30)
            .map(|i| {
                let z = i as f32 * 10.;
                let x = if (100. ..=140.).contains(&z) {
                    if i % 2 == 0 {
                        9.
                    } else {
                        -9.
                    }
                } else {
                    0.
                };
                (x, z)
            })
            .collect();
        let route = route_with(&pts, &[(10, 14)]);
        let ahead = route_ahead(&route, Vec2::new(0., 20.), Vec2::Y, 140.).unwrap();
        assert_eq!(
            ahead.turn,
            Turn::Straight,
            "a zigzag through a junction is not a turn"
        );
        assert!(
            (ahead.distance - 80.).abs() < 6.,
            "the junction is about 80 m ahead: {}",
            ahead.distance
        );
    }

    #[test]
    fn a_real_left_or_right_at_a_junction_is_signalled_with_the_right_side() {
        // 130 m north (+z), then toward -x: a right turn, as the car's left is +x in this right-handed world; the
        // junction is the corner. Mirrored (toward +x) it is a left turn.
        let right: Vec<(f32, f32)> = (0..14)
            .map(|i| (0., i as f32 * 10.))
            .chain((1..=14).map(|i| (-(i as f32) * 10., 130.)))
            .collect();
        let left: Vec<(f32, f32)> = right.iter().map(|&(x, z)| (-x, z)).collect();
        for (pts, want) in [(left, Turn::Left), (right, Turn::Right)] {
            let route = route_with(&pts, &[(12, 14)]);
            let ahead = route_ahead(&route, Vec2::new(0., 40.), Vec2::Y, 140.).unwrap();
            assert_eq!(ahead.turn, want);
            assert!(
                (60. ..=100.).contains(&ahead.distance),
                "{}",
                ahead.distance
            );
        }
    }

    #[test]
    fn only_the_first_junction_counts_and_a_junction_out_of_range_is_ignored() {
        // a straight-through junction at nodes 6..8 (z 60..80), then a right corner (toward -x) at nodes 14..16
        let pts: Vec<(f32, f32)> = (0..15)
            .map(|i| (0., i as f32 * 10.))
            .chain((1..=14).map(|i| (-(i as f32) * 10., 140.)))
            .collect();
        let route = route_with(&pts, &[(6, 8), (14, 16)]);
        let near = route_ahead(&route, Vec2::new(0., 30.), Vec2::Y, 140.).unwrap();
        assert_eq!(
            near.turn,
            Turn::Straight,
            "the first junction goes straight: nothing to signal yet"
        );
        // past it, the right junction is next
        let past = route_ahead(&route, Vec2::new(0., 100.), Vec2::Y, 140.).unwrap();
        assert_eq!(past.turn, Turn::Right);
        // a junction further than the look-ahead is not reported
        let far = route_ahead(&route, Vec2::new(0., 0.), Vec2::Y, 30.).unwrap();
        assert_eq!(far.turn, Turn::Straight);
        // a bend with no junction is never a turn
        let bend = route_with(&pts, &[]);
        assert_eq!(
            route_ahead(&bend, Vec2::new(0., 100.), Vec2::Y, 140.)
                .unwrap()
                .turn,
            Turn::Straight
        );
    }

    #[test]
    fn a_junction_right_at_the_start_of_a_fresh_route_uses_the_travel_direction() {
        // the planner's opening hop sideways (15 m) then a straight road through a junction at nodes 2..4: the
        // hop is not the road in, the player's heading is
        let mut pts = vec![(12., 0.), (0., 10.)];
        pts.extend((2..30).map(|i| (0., i as f32 * 10.)));
        let route = route_with(&pts, &[(2, 4)]);
        let ahead = route_ahead(&route, Vec2::new(0., 5.), Vec2::Y, 140.).unwrap();
        assert_eq!(ahead.turn, Turn::Straight);
    }

    #[test]
    fn the_route_heading_is_the_roads_direction_at_the_player() {
        let pts: Vec<(f32, f32)> = (0..20).map(|i| (0., i as f32 * 10.)).collect();
        let route = route_with(&pts, &[]);
        let ahead = route_ahead(&route, Vec2::new(0.5, 50.), Vec2::Y, 100.).unwrap();
        assert!((ahead.heading - Vec2::Y).length() < 1e-3);
    }

    #[test]
    fn opponent_identity_is_a_distinct_race_car_and_retirement_preserves_type() {
        let opponent = id(2, VehicleRole::Opponent);
        let traffic = id(2, VehicleRole::Traffic);
        assert_eq!(opponent.owner(), bp_runtime::EntityType::RaceCar as u8);
        assert_eq!(opponent.index(), 3);
        assert_ne!(opponent, bp_runtime::PLAYER);
        assert_ne!(opponent, traffic);
    }
    #[test]
    fn promotion_reuses_actor_transform_and_collision_centre() {
        let t = Template {
            parts: vec![],
            mass: 1200.,
            geometry: Geometry {
                front_offset: 1.,
                back_offset: -1.,
                wheel_radius: 0.3,
                half_length: 2.,
                front_distance: 2.,
                half_extent: Vec3::new(1., 0.6, 2.),
                collision_offset: Vec3::new(0., 0.6, 0.),
            },
            spec: None,
            ik_of_part: vec![],
        };
        let matrix = Mat4::from_rotation_translation(
            glam::Quat::from_rotation_y(0.4),
            Vec3::new(5., 2., -7.),
        );
        let mut a = Actor {
            asset: 0,
            born_hull: 0,
            car: None,
            car_failed: false,
            car_blind: 0,
            reset: RivalReset::default(),
            probe: None,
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
        promote(&mut a, &t);
        assert!(
            (a.body.as_ref().unwrap().pos - matrix.transform_point3(t.geometry.collision_offset))
                .length()
                < 1e-5
        );
        update_matrix(&mut a, &t);
        assert!((a.matrix.w_axis - matrix.w_axis).length() < 1e-5);
        assert_eq!(a.role, VehicleRole::Opponent);
    }
    #[test]
    fn world_support_does_not_emit_a_crash_but_wall_impulse_is_shared() {
        let mut body = Body::new(1000., Vec3::ONE, Vec3::ZERO);
        body.lin = Vec3::NEG_Y * 20.;
        let mut hit = None;
        resolve_world(&mut body, Vec3::NEG_Y, Vec3::Y, 12, 8, &mut hit);
        assert!(hit.is_none());
        assert!(body.lin.y.abs() < 1e-5);
        body.lin = Vec3::X * 30.;
        resolve_world(&mut body, Vec3::X, Vec3::NEG_X, 12, 8, &mut hit);
        let hit = hit.unwrap();
        assert_eq!(hit.category, CollisionCategory::World);
        assert_eq!(hit.a, 12);
        assert_eq!(hit.impact_speed, 30.);
        assert!(hit.impulse > 0.);
    }
    #[test]
    fn a_spinning_sliding_wreck_comes_to_rest_on_the_road() {
        use collision_bp::{CollisionWorld, Poly, Soup, SoupList};
        let mut ground = CollisionWorld::default();
        let vertices = vec![
            [-200., 0., -200.],
            [200., 0., -200.],
            [-200., 0., 200.],
            [200., 0., 200.],
        ];
        ground.add_list(SoupList {
            min: [-200., -1., -200.],
            max: [200., 1., 200.],
            soups: vec![Soup {
                min: [-200., -1., -200.],
                max: [200., 1., 200.],
                vertices,
                polys: vec![Poly {
                    v: [0, 2, 1],
                    v3: Some(3),
                    props: 1,
                    tail: [0; 4],
                }],
            }],
        });
        let half = Vec3::new(1., 0.6, 2.);
        let mut body = Body::new(1200., half, Vec3::new(0., 0.6, 0.));
        body.lin = Vec3::new(20., 0., 5.);
        body.ang = Vec3::new(0.5, 6., 0.5);
        for _ in 0..60 * 12 {
            step_physical(&mut body, half, 1. / 60., true, &ground, 1, 0);
        }
        assert!(
            body.pos.y > 0.2 && body.pos.y < 2.,
            "the wreck stays on the road: {:?}",
            body.pos
        );
        assert!(
            body.lin.length() < 0.5,
            "still sliding at {:.2} m/s",
            body.lin.length()
        );
        assert!(
            body.ang.length() < 0.5,
            "still spinning at {:.2} rad/s",
            body.ang.length()
        );
    }
    fn flat_road() -> collision_bp::CollisionWorld {
        use collision_bp::{CollisionWorld, Poly, Soup, SoupList};
        let mut ground = CollisionWorld::default();
        let vertices = vec![
            [-200., 0., -200.],
            [200., 0., -200.],
            [-200., 0., 200.],
            [200., 0., 200.],
        ];
        ground.add_list(SoupList {
            min: [-200., -1., -200.],
            max: [200., 1., 200.],
            soups: vec![Soup {
                min: [-200., -1., -200.],
                max: [200., 1., 200.],
                vertices,
                polys: vec![Poly {
                    v: [0, 2, 1],
                    v3: Some(3),
                    props: 1,
                    tail: [0; 4],
                }],
            }],
        });
        ground
    }
    /// The lowest corner of the box, world y.
    fn lowest_corner(body: &Body, half: Vec3) -> f32 {
        let mut low = f32::MAX;
        for x in [-half.x, half.x] {
            for y in [-half.y, half.y] {
                for z in [-half.z, half.z] {
                    low = low.min((body.pos + body.rot * Vec3::new(x, y, z)).y);
                }
            }
        }
        low
    }
    #[test]
    fn a_slow_wreck_with_a_corner_sunk_into_the_road_is_pushed_back_out() {
        // a corner 0.35 m under the road and the wreck settling too slowly for the corner travel rays
        let ground = flat_road();
        let half = Vec3::new(1., 0.6, 2.);
        let mut body = Body::new(1200., half, Vec3::new(0., 0.6, 0.));
        body.rot = Mat3::from_rotation_x(0.12);
        body.pos.y = 0.6 - 0.35;
        body.lin = Vec3::new(0.3, -1., 0.2);
        body.ang = Vec3::new(0.2, 0.3, 0.);
        for _ in 0..60 * 4 {
            step_physical(&mut body, half, 1. / 60., true, &ground, 1, 0);
        }
        assert!(
            lowest_corner(&body, half) > -0.12,
            "a corner stays {:.2} m under the road",
            -lowest_corner(&body, half)
        );
        assert!(body.pos.y > 0.3, "the wreck sank to {:.2}", body.pos.y);
    }
    #[test]
    fn a_car_on_its_roof_sunk_into_the_road_climbs_back_onto_it() {
        let ground = flat_road();
        let half = Vec3::new(0.93, 0.47, 2.11);
        let mut body = Body::new(1500., half, Vec3::new(0., 0.47, 0.));
        body.rot = Mat3::from_rotation_z(std::f32::consts::PI - 0.3);
        body.pos.y = 0.1;
        body.lin = Vec3::new(0., -0.5, 0.);
        for _ in 0..60 * 4 {
            step_physical(&mut body, half, 1. / 60., true, &ground, 1, 0);
        }
        assert!(
            lowest_corner(&body, half) > -0.12,
            "a corner stays {:.2} m under the road",
            -lowest_corner(&body, half)
        );
    }
    #[test]
    fn vehicle_impulse_into_thin_wall_is_reconciled_and_attributed() {
        use collision_bp::{CollisionWorld, Poly, Soup, SoupList};
        let mut ground = CollisionWorld::default();
        ground.add_list(SoupList {
            min: [0., -10., -10.],
            max: [0., 10., 10.],
            soups: vec![Soup {
                min: [0., -10., -10.],
                max: [0., 10., 10.],
                vertices: vec![
                    [0., -10., -10.],
                    [0., 10., -10.],
                    [0., -10., 10.],
                    [0., 10., 10.],
                ],
                polys: vec![Poly {
                    v: [0, 1, 2],
                    v3: Some(3),
                    props: 1,
                    tail: [0; 4],
                }],
            }],
        });
        let dt = 1. / 60.;
        let half = Vec3::splat(0.5);
        let player_start = Vec3::NEG_X * 6.;
        let victim_start = Vec3::NEG_X * 2.;
        let mut player = Body::new(2000., half, Vec3::ZERO);
        player.lin = Vec3::X * 360.;
        let mut victim = Body::new(1000., half, victim_start);
        let shape = |centre| BoxShape {
            centre,
            axes: Mat3::IDENTITY,
            half,
            velocity: Vec3::ZERO,
        };
        let contact = fleet::sweep_step(
            shape(player_start),
            player.pos,
            shape(victim_start),
            victim.pos,
            dt,
        )
        .unwrap();
        let pre = [player.lin, victim.lin];
        let impulse = fleet::resolve_step(
            &mut player,
            &mut victim,
            contact,
            player_start,
            victim_start,
            dt,
        );
        assert!(victim.pos.x + half.x > 0.);
        let world_hit = reconcile_physical(
            &mut victim,
            victim_start,
            Mat3::IDENTITY,
            half,
            Vec3::ZERO,
            &ground,
            id(1, VehicleRole::Opponent).word(),
            1,
        )
        .unwrap();
        assert!(victim.pos.x + half.x < 0.101);
        let out = vehicle_damage::apply_impact(
            &mut DamageState::default(),
            &victim,
            &world_hit,
            0,
            DamageConfig::default(),
        );
        assert!(out.should_crash);
        let mut world = bp_runtime::World::default();
        world.register_vehicle(bp_runtime::PLAYER, VehicleRole::Player);
        let opponent = id(1, VehicleRole::Opponent);
        world.register_vehicle(opponent, VehicleRole::Opponent);
        world.next_tick();
        world.record_collision_with_masses(
            CollisionResult::new(
                bp_runtime::PLAYER.word(),
                Some(opponent.word()),
                world.tick(),
                contact.point,
                contact.normal,
                pre,
                impulse,
                CollisionCategory::Vehicle,
            ),
            [2000., 1000.],
        );
        let credit = world
            .record_crash(opponent, CrashCause::World, -world_hit.normal)
            .unwrap();
        assert_eq!(credit.attacker, bp_runtime::PLAYER.word());
    }
    #[test]
    fn spinning_world_contact_keeps_angular_closing_speed_in_evidence() {
        let mut body = Body::new(1000., Vec3::ONE, Vec3::ZERO);
        body.ang = Vec3::Z * 30.;
        let mut result = None;
        resolve_world(&mut body, Vec3::X, Vec3::NEG_Y, 8, 5, &mut result);
        let result = result.unwrap();
        assert_eq!(result.pre_velocities[0], Vec3::ZERO);
        assert_eq!(result.impact_speed, 30.);
        assert_eq!(result.relative_velocity, Vec3::Y * 30.);
    }

    fn pair_outcome_into_b() -> PairOutcome {
        PairOutcome {
            rung: race_car::Rung::PlayerSlamAiIntoAi,
            crash_a: false,
            crash_b: true,
            takedown_a: false,
            takedown_b: true,
        }
    }

    fn trading_paint() -> PaintOutcome {
        PaintOutcome {
            crash_a: false,
            crash_b: false,
            impact: Some(PaintImpact::TradingPaint),
            a_aggresses: Some(true),
            magnitude: 0.2,
        }
    }

    #[test]
    fn the_ladder_stops_with_nothing_when_the_energy_gate_or_an_early_out_rejects_the_contact() {
        for pair in [PairStep::EnergyRejected, PairStep::Skipped] {
            let v = run_ladder(
                pair,
                || panic!("no geometric rung after the energy gate"),
                || panic!("no paint rung after the energy gate"),
            );
            assert_eq!(v, LadderVerdict::Nothing);
        }
    }

    #[test]
    fn a_decided_pair_stops_the_ladder_before_any_geometric_rung() {
        let v = run_ladder(
            PairStep::Decided(pair_outcome_into_b()),
            || panic!("geometry ran after a decided pair"),
            || panic!("paint ran after a decided pair"),
        );
        assert_eq!(v, LadderVerdict::Pair(pair_outcome_into_b()));
    }

    #[test]
    fn a_geometric_verdict_on_continue_stops_before_the_paint_rung() {
        let geo = ContactClass::Crash;
        let v = run_ladder(
            PairStep::Continue,
            || geo,
            || panic!("paint ran after geometry decided"),
        );
        assert_eq!(v, LadderVerdict::Geometric(ContactClass::Crash));
    }

    #[test]
    fn with_no_geometric_verdict_the_paint_rung_runs_and_a_fatal_arm_crashes() {
        let v = run_ladder(
            PairStep::Continue,
            || ContactClass::None,
            || Some(trading_paint()),
        );
        assert_eq!(
            v,
            LadderVerdict::Geometric(ContactClass::Shove {
                impact: ShoveImpact::Nudge,
                aggressor: Side::A,
                victim: Side::B
            })
        );
        let fatal = PaintOutcome {
            crash_a: true,
            crash_b: true,
            impact: None,
            a_aggresses: None,
            magnitude: 0.,
        };
        assert_eq!(
            run_ladder(PairStep::Continue, || ContactClass::None, || Some(fatal)),
            LadderVerdict::Geometric(ContactClass::Crash)
        );
    }

    #[test]
    fn with_no_rung_at_all_the_ladder_falls_through_to_none() {
        assert_eq!(
            run_ladder(PairStep::Continue, || ContactClass::None, || None),
            LadderVerdict::Geometric(ContactClass::None)
        );
    }

    #[test]
    fn a_slam_by_a_boosting_aggressor_is_a_boost_shunt_and_a_paint_slam_is_a_shunt() {
        let slam = PaintOutcome {
            crash_a: false,
            crash_b: false,
            impact: Some(PaintImpact::Slam),
            a_aggresses: Some(false),
            magnitude: 0.9,
        };
        assert_eq!(
            paint_class(slam),
            ContactClass::Shove {
                impact: ShoveImpact::Shunt,
                aggressor: Side::B,
                victim: Side::A
            }
        );
        let boost = PaintOutcome {
            impact: Some(PaintImpact::BoostSlam),
            ..slam
        };
        assert_eq!(
            paint_class(boost),
            ContactClass::Shove {
                impact: ShoveImpact::BoostShunt,
                aggressor: Side::B,
                victim: Side::A
            }
        );
    }

    #[test]
    fn police_ram_rules_only_change_while_the_player_boosts() {
        assert_eq!(
            police_ram_rules(false, 30., true, false),
            PoliceRam::NONE,
            "no boost: the original rules"
        );
        let scrape = police_ram_rules(true, 30., false, false);
        assert!(
            !scrape.force_police_crash && scrape.crash_mass_scale == 1.,
            "a cop running into the boosting player is not wrecked by it"
        );
        let slow = police_ram_rules(true, 3., true, false);
        assert_eq!(slow.mass_scale, BOOST_RAM_MASS_SCALE);
        assert!(
            slow.player_immune,
            "a boosting player is not wrecked by a police car"
        );
        assert!(
            !slow.force_police_crash,
            "below the plow speed the police car only takes the mass effect"
        );
        let plow = police_ram_rules(true, BOOST_RAM_PLOW_SPEED, true, false);
        assert!(
            plow.force_police_crash,
            "a hit at the plow speed wrecks the police car"
        );
        assert!(plow.player_immune);
    }

    #[test]
    fn a_boosted_ram_moves_the_police_car_far_more_than_the_player() {
        let dt = 1. / 60.;
        let half = Vec3::new(0.9, 0.7, 2.2);
        let mut player = Body::new(1500., half, Vec3::ZERO);
        let mut police = Body::new(1500., half, Vec3::new(0., 0., 4.));
        player.lin = Vec3::new(0., 0., 20.);
        let contact = dynamic_contact::Contact {
            normal: Vec3::new(0., 0., -1.),
            point: Vec3::new(0., 0., 2.),
            depth: 0.,
            time: 0.,
        };
        let (p0, q0) = (player.pos, police.pos);
        let impulse = resolve_step_scaled(
            &mut player,
            &mut police,
            contact,
            p0,
            q0,
            dt,
            BOOST_RAM_MASS_SCALE,
        );
        assert!(impulse > 0., "the contact must resolve");
        let player_change = (player.lin - Vec3::new(0., 0., 20.)).length();
        let police_change = police.lin.length();
        assert!(police_change > 0.);
        assert!(
            player_change * 3. < police_change,
            "boosted player dv {player_change:.2} vs police dv {police_change:.2}"
        );
    }

    #[test]
    fn the_player_inertia_is_restored_exactly_after_a_boosted_contact() {
        let half = Vec3::new(0.9, 0.7, 2.2);
        let mut player = Body::new(1500., half, Vec3::ZERO);
        let mut police = Body::new(1500., half, Vec3::new(0., 0., 4.));
        player.lin = Vec3::new(0., 0., 20.);
        let contact = dynamic_contact::Contact {
            normal: Vec3::new(0., 0., -1.),
            point: Vec3::new(0., 0., 2.),
            depth: 0.,
            time: 0.,
        };
        let (p0, q0) = (player.pos, police.pos);
        let (mass, inv, world) = (
            player.mass,
            player.local_inv_inertia,
            player.world_inverse_inertia(),
        );
        resolve_step_scaled(
            &mut player,
            &mut police,
            contact,
            p0,
            q0,
            1. / 60.,
            BOOST_RAM_MASS_SCALE,
        );
        assert_eq!(player.mass, mass);
        assert_eq!(player.local_inv_inertia, inv);
        assert_eq!(player.world_inverse_inertia(), world);
    }
}
