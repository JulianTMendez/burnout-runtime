//! The bust meter: MW's busted timer (`AIPursuit::OnTask`) and the HUD value `TimeUntilBusted`.
//!
//! SRC references are to `AI/Common/AIPursuit.cpp` in the NFS Most Wanted decompilation.
//! Constants: `kBustedTimeout` 5.0 (`:1607`), `kBustedCopDistance` 15.0 (`:1608`).
//!
//! Known difference from the brief: MW's x4 build and x6 distance apply when the PERP is
//! `INVULNERABLE_FROM_MANUAL_RESET` (a flashing perp car, `:1891-1909`), not when a cop's
//! lightbar is on. [`PerpSnapshot`] has no such flag, so the lights rule here is a DESIGN choice
//! that follows the brief. The perp-flag path is not implemented.
use crate::perception::{IN_SIGHT_MEMORY, SIGHT_LOST_DELAY};
use crate::tuning::constants::{BUSTED_COP_DISTANCE, BUSTED_TIMEOUT};
use crate::tuning::HeatTuning;
use crate::{PerpSnapshot, UnitSnapshot};

/// SRC `AI/Common/AIPursuit.cpp:1808`: a cop counts for the bust only when `|dy| < 1.5`.
const VERTICAL_TOLERANCE: f32 = 1.5;
/// SRC `AI/Common/AIPursuit.cpp:1905`: `mBustedIncrement = dT * 0.25f`.
const BUILD_RATE: f32 = 0.25;
/// SRC `AI/Common/AIPursuit.cpp:1911,1934`: `mBustedIncrement = dT * -0.5f`.
const DECAY_RATE: f32 = -0.5;
/// DESIGN (brief): build x4 while a cop within the bust distance has its lights on. MW's own x4
/// (`:1907-1909`) is the perp-flag path, see the module docs.
const LIGHTS_BUILD_MULTIPLIER: f32 = 4.0;
/// SRC `AI/Common/AIPursuit.cpp:1887`: `KPH2MPS(pursuitlevels.BustSpeed)`. The attribute is km/h.
const KPH_TO_MPS: f32 = 1.0 / 3.6;
/// SRC `AI/Common/AIPursuit.cpp:2082`: `MPH2MPS(70.0f)`.
const MPH_TO_MPS: f32 = 0.44704;
/// SRC `AI/Common/AIPursuit.cpp:2089`: the speed ramp runs from 100 km/h.
const METER_SPEED_CEILING_KPH: f32 = 100.0;
/// SRC `AI/Common/AIPursuit.cpp:2654`: the bust fraction shows above this timer value.
const METER_VISIBLE_TIMER: f32 = 0.03;
/// SRC `AI/Common/AIPursuit.cpp:2655`: the bust fraction is `min(1, timer * 0.2)`.
const METER_FULL_SCALE_PER_SECOND: f32 = 0.2;
/// SRC `AI/Common/AIPursuit.cpp:2052`: the evade meter floor used to hide the bust meter.
const EVADE_HIDES_METER: f32 = 0.05;

/// Bust timer state. One per pursuit.
#[derive(Debug, Clone)]
pub struct BustManager {
    /// Seconds of accumulated "busting". Busted when it exceeds `BUSTED_TIMEOUT` (5 s).
    pub timer: f32,
    pub busted: bool,
    /// MW `mPursuitMeter` from the last update (`-1` lost, `-0.5..-0.1` drifting, `0..0.5` close).
    pursuit_meter: f32,
}

impl Default for BustManager {
    fn default() -> Self {
        Self::new()
    }
}

impl BustManager {
    pub fn new() -> Self {
        Self {
            timer: 0.0,
            busted: false,
            pursuit_meter: 0.0,
        }
    }

    /// Like [`Self::update_sighted`] with `time_since_seen = 0`, i.e. a cop sees the perp this tick.
    /// The evade level is accepted for signature parity. MW's bust build does not read `mEvadeLevel`.
    /// The director should call `update_sighted` with the perception's `time_since_seen`.
    pub fn update(
        &mut self,
        dt: f32,
        perp: &PerpSnapshot,
        units: &[UnitSnapshot],
        tuning: &HeatTuning,
        _evade_level: f32,
    ) -> bool {
        self.update_sighted(dt, perp, units, tuning, 0.0)
    }

    /// One tick. `time_since_seen` is `PursuitPerception::time_since_seen`. MW only builds the
    /// bust while the perp is "in sight" (`mIsPerpInSight`, seen within 7 s; `AIPursuit.cpp:1890`).
    /// Returns true on the tick the perp becomes busted.
    pub fn update_sighted(
        &mut self,
        dt: f32,
        perp: &PerpSnapshot,
        units: &[UnitSnapshot],
        tuning: &HeatTuning,
        time_since_seen: f32,
    ) -> bool {
        if self.busted {
            return false;
        }
        let in_sight = time_since_seen < IN_SIGHT_MEMORY;
        let speed_limit = tuning.bust_speed * KPH_TO_MPS;

        // Distances. MW's `MinDistanceToTargetxz` counts only cops with |dy| < 1.5 (`:1808`).
        // The brief also excludes crashing cops from the bust. `MinDistanceToTarget3` is the 3D
        // minimum over all live cops and feeds the meter (`:1812`).
        let mut min_xz = f32::MAX;
        let mut min_3 = f32::MAX;
        let mut lights_close = false;
        for unit in units.iter().filter(|u| !u.wrecked) {
            min_3 = min_3.min(unit.position.distance(perp.position));
            if unit.crashing || (unit.position.y - perp.position.y).abs() >= VERTICAL_TOLERANCE {
                continue;
            }
            let dxz = unit.ground().distance(perp.ground());
            min_xz = min_xz.min(dxz);
            if dxz < BUSTED_COP_DISTANCE && unit.lights_on {
                lights_close = true;
            }
        }

        // SRC AIPursuit.cpp:1904: build while the perp is slow enough and a cop is within 15 m.
        let perp_speed = perp.speed.abs();
        let close = min_xz < BUSTED_COP_DISTANCE;
        let increment = if in_sight && close && perp_speed < speed_limit {
            let mut inc = dt * BUILD_RATE;
            if lights_close {
                inc *= LIGHTS_BUILD_MULTIPLIER;
            }
            inc
        } else {
            dt * DECAY_RATE
        };
        // SRC AIPursuit.cpp:1620-1624: the timer never goes below zero.
        self.timer = (self.timer + increment).max(0.0);

        self.pursuit_meter = pursuit_meter(time_since_seen, min_3, perp_speed, speed_limit, tuning);

        // SRC AIPursuit.cpp:1940: busted when the timer is strictly greater than the timeout.
        if self.timer > BUSTED_TIMEOUT {
            self.busted = true;
            return true;
        }
        false
    }

    /// MW `TimeUntilBusted`. A 0..1 bust fraction while building. Otherwise the pursuit meter,
    /// which is negative when the perp is lost. `-1` while evading (`evade_level >= 0.05`).
    pub fn meter(&self, evade_level: f32) -> f32 {
        if self.timer > METER_VISIBLE_TIMER {
            let rv = (self.timer * METER_FULL_SCALE_PER_SECOND).min(1.0);
            (1.0 - self.pursuit_meter) * rv + self.pursuit_meter
        } else if evade_level >= EVADE_HIDES_METER {
            -1.0
        } else {
            self.pursuit_meter
        }
    }
}

/// SRC `AI/Common/AIPursuit.cpp:2029-2092`: MW's `mPursuitMeter` for the unseen and close-range
/// cases. The HUD uses it to show how close the cops are. Its range is -1..0.5.
fn pursuit_meter(
    time_since_seen: f32,
    min_3: f32,
    speed: f32,
    speed_limit: f32,
    tuning: &HeatTuning,
) -> f32 {
    // SRC :2029-2030: unseen for more than 7 s.
    if time_since_seen > IN_SIGHT_MEMORY {
        return -1.0;
    }
    // SRC :2068-2069: unseen for more than 0.29 s.
    if time_since_seen > SIGHT_LOST_DELAY {
        return (-0.5 - time_since_seen / 14.0).clamp(-1.0, -0.5);
    }
    let dead_busted = tuning.meter_dead_zone_busted_distance;
    let dead_evade = tuning.meter_dead_zone_evade_dist;
    let los = tuning.front_los_distance;
    // SRC :2077-2079: far away, the meter drifts towards the evade side.
    if min_3 > dead_evade {
        let ratio = (min_3 - dead_evade) / (los - dead_evade).max(1e-3);
        return (-0.1 - ratio * 0.4).clamp(-0.5, -0.1);
    }
    // SRC :2081-2091: inside the busted dead zone.
    if min_3 < dead_busted {
        if speed > MPH_TO_MPS * 70.0 {
            return 0.0;
        }
        let d =
            ((dead_busted - min_3) / (dead_busted - BUSTED_COP_DISTANCE).max(1e-3)).clamp(0.0, 1.0);
        let ceiling = METER_SPEED_CEILING_KPH * KPH_TO_MPS;
        let s = ((ceiling - speed) / (ceiling - speed_limit).max(1e-3)).clamp(0.0, 1.0);
        return (d * 0.3 + s * 0.7) * 0.4 + 0.1;
    }
    0.0
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::perception::test_support::{heat1_tuning, perp_at, unit_at};
    use glam::Vec3;

    fn cop_at(id: u32, pos: Vec3, lights: bool) -> UnitSnapshot {
        let mut u = unit_at(id, pos);
        u.lights_on = lights;
        u
    }

    /// Runs `secs` of ticks at `dt` and returns the first tick at which the perp was busted.
    fn run_until_busted(
        bust: &mut BustManager,
        perp: &PerpSnapshot,
        units: &[UnitSnapshot],
        tuning: &HeatTuning,
        secs: f32,
    ) -> Option<f32> {
        let dt = 0.05;
        let steps = (secs / dt).round() as usize;
        for i in 0..steps {
            if bust.update_sighted(dt, perp, units, tuning, 0.0) {
                return Some((i + 1) as f32 * dt);
            }
        }
        None
    }

    #[test]
    fn stopped_perp_next_to_cop_busts_after_about_20_seconds() {
        // 0.25 per second, 5 s threshold: 20 s without lights.
        let tuning = heat1_tuning();
        let mut bust = BustManager::new();
        let perp = perp_at(Vec3::ZERO, 0.0);
        let cop = cop_at(1, Vec3::new(0.0, 0.0, 5.0), false);
        let t = run_until_busted(&mut bust, &perp, &[cop], &tuning, 40.0).expect("should bust");
        assert!((t - 20.0).abs() < 0.2, "busted at {t}");
        assert!(bust.busted);
    }

    #[test]
    fn lights_speed_up_the_bust() {
        // DESIGN: x4 with lights, so about 5 s.
        let tuning = heat1_tuning();
        let mut bust = BustManager::new();
        let perp = perp_at(Vec3::ZERO, 0.0);
        let cop = cop_at(1, Vec3::new(0.0, 0.0, 5.0), true);
        let t = run_until_busted(&mut bust, &perp, &[cop], &tuning, 40.0).expect("should bust");
        assert!(t > 4.9 && t < 5.4, "busted at {t}");
    }

    #[test]
    fn fast_perp_never_busts() {
        // bust_speed 9 km/h is 2.5 m/s. A perp at 20 m/s is not stopped.
        let tuning = heat1_tuning();
        let mut bust = BustManager::new();
        let perp = perp_at(Vec3::ZERO, 20.0);
        let cop = cop_at(1, Vec3::new(0.0, 0.0, 5.0), true);
        assert!(run_until_busted(&mut bust, &perp, &[cop], &tuning, 30.0).is_none());
        assert_eq!(bust.timer, 0.0);
    }

    #[test]
    fn passing_cop_does_not_bust_immediately() {
        // A cop drives past a fast perp for about 1 s. Nothing builds.
        let tuning = heat1_tuning();
        let mut bust = BustManager::new();
        let perp = perp_at(Vec3::ZERO, 20.0);
        let dt = 0.05;
        for i in 0..20 {
            let z = -15.0 + i as f32 * 1.5;
            let cop = cop_at(1, Vec3::new(3.0, 0.0, z), true);
            bust.update_sighted(dt, &perp, &[cop], &tuning, 0.0);
        }
        assert!(!bust.busted);
        assert_eq!(bust.timer, 0.0);
    }

    #[test]
    fn stopped_perp_with_passing_cop_builds_only_briefly() {
        // The perp is stopped and a cop passes at speed for about 1 s. The timer builds a little
        // and does not bust.
        let tuning = heat1_tuning();
        let mut bust = BustManager::new();
        let perp = perp_at(Vec3::ZERO, 0.0);
        let dt = 0.05;
        for i in 0..20 {
            let z = -15.0 + i as f32 * 1.5;
            let cop = cop_at(1, Vec3::new(3.0, 0.0, z), false);
            bust.update_sighted(dt, &perp, &[cop], &tuning, 0.0);
        }
        assert!(!bust.busted);
        assert!(bust.timer < 0.5, "timer {}", bust.timer);
    }

    #[test]
    fn cop_two_metres_above_is_ignored_for_the_bust() {
        let tuning = heat1_tuning();
        let mut bust = BustManager::new();
        let perp = perp_at(Vec3::ZERO, 0.0);
        let cop = cop_at(1, Vec3::new(0.0, 2.0, 5.0), true);
        assert!(run_until_busted(&mut bust, &perp, &[cop], &tuning, 10.0).is_none());
        assert_eq!(bust.timer, 0.0);
    }

    #[test]
    fn out_of_sight_decays_and_never_goes_negative() {
        let tuning = heat1_tuning();
        let mut bust = BustManager::new();
        let perp = perp_at(Vec3::ZERO, 0.0);
        let cop = cop_at(1, Vec3::new(0.0, 0.0, 5.0), false);
        for _ in 0..40 {
            bust.update_sighted(0.1, &perp, &[cop], &tuning, 0.0);
        }
        let built = bust.timer;
        assert!(built > 0.9);
        // Not in sight (8 s since any cop saw it): decay at 0.5 per second.
        bust.update_sighted(0.1, &perp, &[cop], &tuning, 8.0);
        assert!((bust.timer - (built - 0.05)).abs() < 1e-4);
        for _ in 0..100 {
            bust.update_sighted(0.1, &perp, &[cop], &tuning, 8.0);
        }
        assert_eq!(bust.timer, 0.0);
    }

    #[test]
    fn meter_shows_fraction_then_minus_one_when_evading() {
        let tuning = heat1_tuning();
        let mut bust = BustManager::new();
        let perp = perp_at(Vec3::ZERO, 0.0);
        let cop = cop_at(1, Vec3::new(0.0, 0.0, 5.0), false);
        // timer 1.0 => bust fraction min(1, 1.0 * 0.2) = 0.2. The pursuit meter at 5 m, stopped, is
        // (1 * 0.3 + 1 * 0.7) * 0.4 + 0.1 = 0.5, so meter = (1 - 0.5) * 0.2 + 0.5 = 0.6.
        for _ in 0..16 {
            bust.update_sighted(0.25, &perp, &[cop], &tuning, 0.0);
        }
        assert!((bust.timer - 1.0).abs() < 1e-4, "timer {}", bust.timer);
        assert!(
            (bust.meter(0.0) - 0.6).abs() < 1e-4,
            "meter {}",
            bust.meter(0.0)
        );
        // While evading, the bust bar is replaced by -1 once it is not building.
        let empty = BustManager::new();
        assert_eq!(empty.meter(0.5), -1.0);
        assert_eq!(empty.meter(0.0), 0.0);
    }

    #[test]
    fn pursuit_meter_is_lost_after_seven_seconds_unseen() {
        let tuning = heat1_tuning();
        let mut bust = BustManager::new();
        let perp = perp_at(Vec3::ZERO, 0.0);
        let far = cop_at(1, Vec3::new(0.0, 0.0, 100.0), false);
        bust.update_sighted(0.1, &perp, &[far], &tuning, 8.0);
        assert_eq!(bust.meter(0.0), -1.0);
    }
}
