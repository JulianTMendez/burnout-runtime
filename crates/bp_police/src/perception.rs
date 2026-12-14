//! Which cops see the perp, and where the cops believe it is.
//!
//! Transcribed from Most Wanted:
//! - `SRC AI/Common/AIVehicleCopCar.cpp:91-160` (`CanSeeTarget`): cone/range rule, eye height,
//!   world ray test. Range is `frontLOSdistance` in front and `rearLOSdistance` behind.
//! - `SRC AI/Common/AIVehiclePursuit.cpp:140-166` (`Update`): per-cop time-since-seen, tested on a
//!   0.25 s cadence; a seeing cop sets it to -0.25.
//! - `SRC AI/Common/AIPursuit.cpp:1776-1815`: the pursuit-level value is the minimum over cops.
//! - `SRC AI/Common/AIPursuit.cpp:2000`: the perp is "in sight" while seen within 7 s.
use glam::Vec3;

use crate::tuning::HeatTuning;
use crate::{PerpSnapshot, UnitId, UnitSnapshot};

/// SRC `AI/Common/AIPursuit.cpp:2000`: `mIsPerpInSight = mTimeSinceAnyCopSawPerp < 7.0f`.
pub const IN_SIGHT_MEMORY: f32 = 7.0;
/// SRC `AI/Common/AIPursuit.cpp:2068`: the pursuit meter starts dropping after 0.29 s unseen.
/// Used here as the Active to Evading hysteresis.
pub const SIGHT_LOST_DELAY: f32 = 0.29;
/// DESIGN: the pursuit counts the perp as lost (Active to Evading, the radio's "lost visual") only after this long
/// unseen. MW's 0.29 s (`SIGHT_LOST_DELAY`) is when its pursuit meter starts to drop; as a state change it flipped
/// the chase to Evading every time a lamp post or a crest broke the line for a moment.
pub const LOST_VISUAL_DELAY: f32 = 2.0;
/// DESIGN: a cop this close (m) knows where the perp is whatever its line of sight (engine, siren, mirrors).
pub const CLOSE_AWARENESS: f32 = 30.0;
/// SRC `AI/Common/AIVehiclePursuit.cpp:145,154,160,164`: per-cop visibility test interval.
pub const VISIBILITY_TEST_INTERVAL: f32 = 0.25;
/// SRC `AI/Common/AIVehiclePursuit.cpp:35,53`: time-since-seen of a cop that has not seen the perp.
const NEVER_SEEN: f32 = 99.0;
/// SRC `AI/Common/AIVehicleCopCar.cpp:17`: `mLOSAngleFront(-0.3f)`. Directions with
/// `dot(forward, to_perp) > -0.3` use the front range; the rest use the rear range.
pub const LOS_CONE_FRONT: f32 = -0.3;
/// SRC `AI/Common/AIVehicleCopCar.cpp:149,152`: the ray runs from eye height (+0.5 m) at both ends.
pub const EYE_HEIGHT: f32 = 0.5;
/// DESIGN: height (m above the car origin) of the second sight line's end, the perp's roof.
pub const ROOF_HEIGHT: f32 = 1.3;
/// DESIGN: how long cops steer to the extrapolated last known position before giving up on it.
pub const BELIEF_EXTRAPOLATION_TIME: f32 = 2.0;

/// Host-supplied occlusion test (world raycast). Tests use `ClearSight`.
pub trait LineOfSight {
    /// True when nothing blocks the segment `from`..`to`.
    fn clear(&self, from: Vec3, to: Vec3) -> bool;
}

/// A line of sight that is never blocked.
pub struct ClearSight;

impl LineOfSight for ClearSight {
    fn clear(&self, _from: Vec3, _to: Vec3) -> bool {
        true
    }
}

/// Per-cop sight timer (MW `AIVehiclePursuit::mTimeSinceTargetSeen` and its test timer).
#[derive(Debug, Clone, Copy)]
struct CopSight {
    id: UnitId,
    visibility_timer: f32,
    since_seen: f32,
}

/// Tracks which cops see the perp and the last known position.
pub struct PursuitPerception {
    /// Perp position at the last tick any cop saw it. `None` until the first sighting.
    pub last_known_position: Option<Vec3>,
    /// Perp velocity at the last sighting.
    pub last_known_velocity: Vec3,
    /// Seconds since any cop last saw the perp (MW `mTimeSinceAnyCopSawPerp`). Negative just
    /// after a sighting.
    pub time_since_seen: f32,
    /// At least one cop saw the perp this tick (`seeing` is non-empty).
    pub seen: bool,
    /// Units whose visibility test passed this tick. MW runs the test every 0.25 s
    /// (`AIVehiclePursuit.cpp:160-164`), so this is non-empty only on those ticks.
    pub seeing: Vec<UnitId>,
    /// Units within `full_engagement_radius` of the perp (3D), not wrecked.
    /// SRC `AI/Common/AIPursuit.cpp:1800-1822` (`numVehiclesInRadius`).
    pub engaged: Vec<UnitId>,
    cops: Vec<CopSight>,
}

impl Default for PursuitPerception {
    fn default() -> Self {
        Self::new()
    }
}

impl PursuitPerception {
    /// No sighting yet. DESIGN: MW starts `mTimeSinceAnyCopSawPerp` at -5.0 (AIPursuit.cpp:564);
    /// this starts at 0 so the perp stays "in sight" for the 7 s memory only after a real
    /// sighting or the first seconds of the chase.
    pub fn new() -> Self {
        Self {
            last_known_position: None,
            last_known_velocity: Vec3::ZERO,
            time_since_seen: 0.0,
            seen: false,
            seeing: Vec::new(),
            engaged: Vec::new(),
            cops: Vec::new(),
        }
    }

    /// Advances the sight timers by `dt` and recomputes `seeing`, `seen`, `engaged`, and the last
    /// known position.
    pub fn update(
        &mut self,
        dt: f32,
        perp: &PerpSnapshot,
        units: &[UnitSnapshot],
        tuning: &HeatTuning,
        los: &dyn LineOfSight,
    ) {
        // Keep timers for units still present; new units start at MW's initial values
        // (SRC AIVehiclePursuit.cpp:53-54: time-since-seen 99, visibility timer 0.25 so the first
        // test runs immediately).
        let mut cops = Vec::with_capacity(units.len());
        for unit in units {
            let existing = self.cops.iter().copied().find(|c| c.id == unit.id);
            cops.push(existing.unwrap_or(CopSight {
                id: unit.id,
                visibility_timer: VISIBILITY_TEST_INTERVAL,
                since_seen: NEVER_SEEN,
            }));
        }
        self.cops = cops;

        self.seeing.clear();
        self.engaged.clear();

        // MW `AIVehiclePursuit::Update`: time += dT, then on the 0.25 s cadence test visibility.
        // Wrecked or crashing units cannot look (DESIGN, the brief's rule; MW skips destroyed
        // vehicles in the loop at AIPursuit.cpp:1796).
        for (sight, unit) in self.cops.iter_mut().zip(units) {
            sight.visibility_timer += dt;
            sight.since_seen += dt;
            if sight.visibility_timer >= VISIBILITY_TEST_INTERVAL {
                sight.visibility_timer -= VISIBILITY_TEST_INTERVAL;
                if can_see(unit, perp, tuning, los) {
                    sight.since_seen = -VISIBILITY_TEST_INTERVAL;
                    self.seeing.push(unit.id);
                }
            }
            if !unit.wrecked
                && unit.position.distance(perp.position) < tuning.full_engagement_radius
            {
                self.engaged.push(unit.id);
            }
        }

        // SRC AIPursuit.cpp:1779-1800: the pursuit's counter advances by dT, then takes the
        // minimum over the cops' counters.
        self.time_since_seen += dt;
        for sight in &self.cops {
            if sight.since_seen < self.time_since_seen {
                self.time_since_seen = sight.since_seen;
            }
        }

        self.seen = !self.seeing.is_empty();
        if self.seen {
            // DESIGN: MW updates mLastKnownLocation for the whole 7 s memory (AIPursuit.cpp:2023).
            // Here it is updated only on an actual sighting, so believed_position never reports the
            // live position while the perp is unseen.
            self.last_known_position = Some(perp.position);
            self.last_known_velocity = perp.velocity;
        }
    }

    /// True when `unit` saw the perp this tick.
    pub fn sees(&self, unit: UnitId) -> bool {
        self.seeing.contains(&unit)
    }

    /// Where cops believe the perp is: the true position while seen, else the last known
    /// position extrapolated by its last velocity for at most [`BELIEF_EXTRAPOLATION_TIME`].
    /// Never the live position while unseen. `None` before the first sighting.
    pub fn believed_position(&self) -> Option<Vec3> {
        let last = self.last_known_position?;
        if self.seen {
            return Some(last);
        }
        let t = self.time_since_seen.clamp(0.0, BELIEF_EXTRAPOLATION_TIME);
        Some(last + self.last_known_velocity * t)
    }
}

/// SRC `AI/Common/AIVehicleCopCar.cpp:91-157` (`CanSeeTarget`), without the hidden-zone and
/// pursuit-meter gates (DESIGN: hiding zones and `PursuitMeterCanShowBusted` are not modelled).
fn can_see(
    unit: &UnitSnapshot,
    perp: &PerpSnapshot,
    tuning: &HeatTuning,
    los: &dyn LineOfSight,
) -> bool {
    if unit.wrecked || unit.crashing {
        return false;
    }
    let to_perp = perp.position - unit.position;
    let distance = to_perp.length();
    let dot = unit
        .forward
        .normalize_or_zero()
        .dot(to_perp.normalize_or_zero());
    // SRC AIVehicleCopCar.cpp:136-139: out of sight at or beyond the front range, or beyond the
    // rear range when the perp is behind the cone.
    if distance < CLOSE_AWARENESS {
        return true;
    }
    if distance >= tuning.front_los_distance {
        return false;
    }
    if distance >= tuning.rear_los_distance && dot <= LOS_CONE_FRONT {
        return false;
    }
    // SRC AIVehicleCopCar.cpp:146-158: world ray test from eye height to eye height; DESIGN: a second ray to the
    // perp's roof, so a kerb, crest or low barrier between the bodies does not hide a car whose roof is in plain view
    let eye = Vec3::Y * EYE_HEIGHT;
    los.clear(unit.position + eye, perp.position + eye) || los.clear(unit.position + eye, perp.position + Vec3::Y * ROOF_HEIGHT)
}

#[cfg(test)]
pub(crate) mod test_support {
    use crate::tuning::HeatTuning;

    /// Heat-1-like tuning for unit tests (values from the brief; not retail).
    pub fn heat1_tuning() -> HeatTuning {
        HeatTuning {
            heat: 1,
            cops: Vec::new(),
            heli_los_distance: 300.0,
            roadblock_heli_chance: 0.0,
            roadblock_probability: 0.0,
            search_mode_roadblock_chance: 0.0,
            search_mode_roadblock_radius: 200.0,
            heli_fuel_time: 60.0,
            full_engagement_cop_count: 5,
            time_between_heli_active: 60.0,
            time_per_heat_level: 10.0,
            time_between_cop_spawn: 4.0,
            search_mode_city_mph: 30.0,
            evade_timeout: 20.0,
            search_mode_hwy_mph: 60.0,
            full_engagement_radius: 50.0,
            num_cops_to_trigger_backup: 2,
            backup_call_timer: 10.0,
            front_los_distance: 151.0,
            rear_los_distance: 151.0,
            time_to_hide_in_zone: 1.0,
            rep_points_per_minute: 0,
            bust_speed: 9.0,
            num_patrol_cars: 2,
            boxin_duration: 10.0,
            boxin_tightness: 0.5,
            rolling_block_duration: 10.0,
            rolling_block_tightness: 0.5,
            roadblock_spike_chance: 0.0,
            collapse_speed: 20.0,
            collapse_inner_radius: 10.0,
            collapse_outer_radius: 30.0,
            collapse_aggression: 0.5,
            max_cops_collapsing: 2,
            speed_reaction_time: 0.5,
            scale_escalation_per_bucket: vec![120.0; 15],
            time_between_first_four_spawn: 1.0,
            stagger_formation_time: 5.0,
            hidden_zone_time_multiplier: 4.0,
            search_mode_heli_spawn_chance: 0.0,
            destroy_cop_bonus_time: 0.0,
            meter_dead_zone_busted_distance: 35.0,
            meter_dead_zone_evade_dist: 50.0,
            formations: Vec::new(),
            minimum_support_delay: 0.0,
            heavy_support: Vec::new(),
        }
    }

    /// A unit at `pos` facing +Z.
    pub fn unit_at(id: u32, pos: glam::Vec3) -> crate::UnitSnapshot {
        crate::UnitSnapshot {
            id,
            position: pos,
            forward: glam::Vec3::Z,
            ..Default::default()
        }
    }

    /// A perp at `pos` moving at `speed` m/s along +Z.
    pub fn perp_at(pos: glam::Vec3, speed: f32) -> crate::PerpSnapshot {
        crate::PerpSnapshot {
            position: pos,
            velocity: glam::Vec3::Z * speed,
            forward: glam::Vec3::Z,
            speed,
            ..Default::default()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::test_support::{heat1_tuning, perp_at, unit_at};
    use super::*;
    use glam::Vec3;

    struct BlockAll;
    impl LineOfSight for BlockAll {
        fn clear(&self, _from: Vec3, _to: Vec3) -> bool {
            false
        }
    }

    #[test]
    fn detects_in_front_within_front_range() {
        let tuning = heat1_tuning();
        let mut p = PursuitPerception::new();
        let cop = unit_at(1, Vec3::ZERO);
        p.update(
            0.1,
            &perp_at(Vec3::new(0.0, 0.0, 100.0), 0.0),
            &[cop],
            &tuning,
            &ClearSight,
        );
        assert!(p.sees(1));
        assert!(p.seen);
    }

    #[test]
    fn rear_range_is_shorter_when_perp_is_behind() {
        let mut tuning = heat1_tuning();
        tuning.rear_los_distance = 50.0;
        let cop = unit_at(1, Vec3::ZERO);

        let mut behind = PursuitPerception::new();
        behind.update(
            0.1,
            &perp_at(Vec3::new(0.0, 0.0, -100.0), 0.0),
            &[cop],
            &tuning,
            &ClearSight,
        );
        assert!(
            !behind.sees(1),
            "100 m behind is beyond the 50 m rear range"
        );

        let mut close_behind = PursuitPerception::new();
        close_behind.update(
            0.1,
            &perp_at(Vec3::new(0.0, 0.0, -40.0), 0.0),
            &[cop],
            &tuning,
            &ClearSight,
        );
        assert!(close_behind.sees(1), "40 m behind is inside the rear range");

        let mut side = PursuitPerception::new();
        side.update(
            0.1,
            &perp_at(Vec3::new(100.0, 0.0, 0.0), 0.0),
            &[cop],
            &tuning,
            &ClearSight,
        );
        assert!(
            side.sees(1),
            "a side perp uses the front range (dot > -0.3)"
        );
    }

    #[test]
    fn front_range_limits_detection() {
        let tuning = heat1_tuning();
        let mut p = PursuitPerception::new();
        let cop = unit_at(1, Vec3::ZERO);
        p.update(
            0.1,
            &perp_at(Vec3::new(0.0, 0.0, 160.0), 0.0),
            &[cop],
            &tuning,
            &ClearSight,
        );
        assert!(!p.sees(1));
        assert!(!p.seen);
    }

    #[test]
    fn occlusion_blocks_sight() {
        let tuning = heat1_tuning();
        let mut p = PursuitPerception::new();
        let cop = unit_at(1, Vec3::ZERO);
        p.update(
            0.1,
            // beyond CLOSE_AWARENESS, where only the line of sight counts
            &perp_at(Vec3::new(0.0, 0.0, 60.0), 0.0),
            &[cop],
            &tuning,
            &BlockAll,
        );
        assert!(!p.sees(1));
        assert!(p.last_known_position.is_none());
        assert!(p.believed_position().is_none());
    }

    #[test]
    fn crashing_and_wrecked_units_do_not_see() {
        let tuning = heat1_tuning();
        let mut p = PursuitPerception::new();
        let mut crashing = unit_at(1, Vec3::ZERO);
        crashing.crashing = true;
        let mut wrecked = unit_at(2, Vec3::ZERO);
        wrecked.wrecked = true;
        p.update(
            0.1,
            &perp_at(Vec3::new(0.0, 0.0, 20.0), 0.0),
            &[crashing, wrecked],
            &tuning,
            &ClearSight,
        );
        assert!(p.seeing.is_empty());
    }

    #[test]
    fn last_known_stops_tracking_when_unseen() {
        let tuning = heat1_tuning();
        let mut p = PursuitPerception::new();
        let cop = unit_at(1, Vec3::ZERO);
        let mut perp = perp_at(Vec3::new(0.0, 0.0, 30.0), 10.0);
        p.update(0.1, &perp, &[cop], &tuning, &ClearSight);
        assert_eq!(p.believed_position(), Some(Vec3::new(0.0, 0.0, 30.0)));

        // The perp drives out of range (and keeps going); the cop no longer sees it.
        let far_cop = unit_at(1, Vec3::ZERO);
        for _ in 0..20 {
            perp.position += Vec3::Z * 1.0;
            p.update(0.1, &perp, &[far_cop], &tuning, &BlockAll);
        }
        assert!(!p.seen);
        assert_eq!(p.last_known_position, Some(Vec3::new(0.0, 0.0, 30.0)));
        // Believed = last known + velocity * min(time unseen, 2 s), never the live position (z = 50).
        let believed = p.believed_position().unwrap();
        let expected = 30.0 + 10.0 * p.time_since_seen.clamp(0.0, BELIEF_EXTRAPOLATION_TIME);
        assert!((believed.z - expected).abs() < 1e-3, "{believed:?}");
        assert!(believed.z < perp.position.z);
    }

    #[test]
    fn time_since_seen_grows_then_resets_on_sight() {
        let tuning = heat1_tuning();
        let mut p = PursuitPerception::new();
        let cop = unit_at(1, Vec3::ZERO);
        let perp = perp_at(Vec3::new(0.0, 0.0, 30.0), 0.0);
        p.update(0.1, &perp, &[cop], &tuning, &ClearSight);
        assert!(p.time_since_seen <= 0.0);
        for _ in 0..30 {
            p.update(0.1, &perp, &[cop], &tuning, &BlockAll);
        }
        assert!(p.time_since_seen > 2.5, "got {}", p.time_since_seen);
        p.update(0.3, &perp, &[cop], &tuning, &ClearSight);
        assert!(p.time_since_seen <= 0.0);
    }

    #[test]
    fn engaged_lists_units_inside_radius() {
        let tuning = heat1_tuning();
        let mut p = PursuitPerception::new();
        let near = unit_at(1, Vec3::new(0.0, 0.0, 10.0));
        let far = unit_at(2, Vec3::new(0.0, 0.0, 80.0));
        let perp = perp_at(Vec3::ZERO, 0.0);
        p.update(0.1, &perp, &[near, far], &tuning, &ClearSight);
        assert_eq!(p.engaged, vec![1]);
    }
}
