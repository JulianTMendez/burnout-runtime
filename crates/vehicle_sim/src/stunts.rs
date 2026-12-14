//! Boost-relevant subset of BrnPhysics::StuntOffencesManager: ARTIST Update @0x82642408,
//! air rotations @0x825BB168, rolls/spins @0x8263B508, handbrake @0x825E3A38,
//! clean landing @0x82614580, drift @0x82613820 (`check_drift`, see below), convoy @0x82628EC8
//! (`check_convoy`, see below). The training events (air-spin training 0x800, RequestGameTrainingEvent)
//! remain outside this subset; progression is not ported.
use crate::boost_meter::CompletedStunt;
use glam::{Quat, Vec3};

const RAD_TO_DEG: f32 = 57.29578;

/// `E_STUNT_ACTION_COMPLETE_DRIFT` (BrnStuntOffencesManagerShared.h:47).
pub const COMPLETE_DRIFT: u32 = 32;
/// `E_STUNT_ACTION_COMPLETE_DRIFT_DISTANCE` (BrnStuntOffencesManagerShared.h:48).
pub const COMPLETE_DRIFT_DISTANCE: u32 = 64;
/// `E_STUNT_ACTION_COMPLETE_FAILED_DRIFT` (BrnStuntOffencesManagerShared.h:49).
pub const COMPLETE_FAILED_DRIFT: u32 = 128;
/// Convoy-complete bit OR'd into `muStuntActionComplete` (BrnStuntOffencesManager.cpp:798). Not in the
/// shared enum (BrnStuntOffencesManagerShared.h:52-54 notes it). Boost does not pay it: UpdateStuntBoost
/// (BrnBoostBurnout2.cpp:1623-1700) tests only bits 1/2/4/8.
pub const CONVOY_COMPLETE: u32 = 0x400;
/// Convoy-in-progress bit OR'd into `muStuntActionInProgress` (BrnStuntOffencesManager.cpp:818). Not in the
/// shared enum (BrnStuntOffencesManagerShared.h:34-35). Carried as [`StuntDetector::convoy_in_progress`].
pub const CONVOY_IN_PROGRESS: u32 = 0x80;
/// Successful-landing completion bit (`E_STUNT_ACTION_COMPLETE_SUCCESSFUL_LANDING`, BrnStuntOffencesManagerShared.h:46).
pub const SUCCESSFUL_LANDING: u32 = 16;
/// Jump-distance completion bit (`E_STUNT_ACTION_COMPLETE_JUMP_DISTANCE`, BrnStuntOffencesManagerShared.h:51).
pub const JUMP_DISTANCE: u32 = 512;
/// `KF_MIN_AMOUNT_AIR_TIME_FOR_SUCCESSFUL_LANDING` (BrnStuntOffencesManager.cpp:34): airtime that arms the check.
const MIN_AIR_TIME_SUCCESSFUL_LANDING: f32 = 0.38;
/// `KF_MAX_TIME_FOR_SUCCESSFUL_LANDING_CHECK` (BrnStuntOffencesManager.cpp:31): the countdown seeded at touchdown, s.
const SUCCESSFUL_LANDING_COUNTDOWN: f32 = 1.0;

/// `KU_MAX` active race-car slots (`E_ACTIVE_RACE_CAR_INDEX_COUNT`); the convoy chain holds at most this many.
pub const CONVOY_MAX_CARS: usize = 8;
/// Tailgate speed gate, `GetSpeedMPH().x >= 30.0f` (BrnStuntOffencesManager.cpp:647/:696 subject, :661/:713 candidate).
pub const CONVOY_MIN_SPEED_MPH: f32 = 30.0;
/// `GetSpeed()` MPH-to-m/s constant (BrnSimpleVehiclePhysics.h:438-446, `KF_MPH_TO_MPS`).
const MPH_TO_MPS: f32 = 0.447039992;
/// IsWithinTailgatingCone's gap limit along the candidate's forward axis (BrnStuntOffencesManager.cpp:614).
const CONVOY_MAX_GAP: f32 = 40.0;

/// The driver word the convoy gate reads, `GetDriverType()` (BrnVehicleDriverControls.h:25-29).
/// Only `Player` and `Network` pass `DriverIsTailgatable` (BrnStuntOffencesManager.cpp:45-51).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ConvoyDriver {
    Player,
    Ai,
    Network,
    Traffic,
}

impl ConvoyDriver {
    fn tailgatable(self) -> bool {
        matches!(self, ConvoyDriver::Player | ConvoyDriver::Network)
    }
}

/// One race car as the convoy scan reads it. `index` in the slice is the C++ `E_ACTIVE_RACE_CAR_INDEX`.
#[derive(Debug, Clone, Copy)]
pub struct ConvoyCar {
    /// Membership of the live-car bitset `lpUsedRaceCars` (BrnStuntOffencesManager.cpp:743, :750).
    pub in_race: bool,
    pub driver: ConvoyDriver,
    /// World position (`GetPosition`).
    pub position: Vec3,
    /// `GetLinearVelocityDirection()` (+0x1340), the normalised linear velocity.
    pub velocity_dir: Vec3,
    /// `GetSpeedMPH().x` (+0x6C0), the scalar speed in mph.
    pub speed_mph: f32,
}

/// Convoy state, the `StuntOffencesManager` fields it owns: chain length (+0x118), completed length
/// (+0x184), the per-link live and completed accumulators (+0xD8/+0xF8 and +0x13C/+0x15C/+0x17C),
/// the complete flag (+0x1A8). The C++ names are swapped against their operations: `+0xD8` takes the
/// distance increment and `+0xF8` the dt (BrnStuntOffencesManager.cpp:806-818); this port names them by
/// what they hold.
#[derive(Debug, Clone, Default)]
pub struct ConvoyState {
    len: usize,
    completed_len: usize,
    distance: [f32; CONVOY_MAX_CARS],
    time: [f32; CONVOY_MAX_CARS],
    completed_distance: [f32; CONVOY_MAX_CARS],
    completed_time: [f32; CONVOY_MAX_CARS],
    completed_flag: [bool; CONVOY_MAX_CARS],
    complete: bool,
    in_progress: bool,
}

#[derive(Debug, Clone, Copy)]
pub struct StuntInputs {
    pub dt: f32,
    pub rotation: Quat,
    /// World-space radians per second, transformed to car space by the detector.
    pub angular_velocity: Vec3,
    pub wheels_on_ground: u8,
    /// Physics HasAir gate, independent of wheel contacts.
    pub has_air: bool,
    pub crashing: bool,
    pub reset: bool,
    /// Previous physics controls' handbrake amount.
    pub handbrake: f32,
    pub all_wheels_have_traction: bool,
}

#[derive(Debug, Clone, Default)]
pub struct StuntDetector {
    was_in_air: bool,
    air_time: f32,
    last_air_time: f32,
    rotations: Vec3,
    peak_rotations: Vec3,
    handbrake_attempting: bool,
    handbrake_in_progress: bool,
    bearing_last_frame: f32,
    handbrake_angle: f32,
    handbrake_stable_time: f32,
    takeoff_forward: Vec3,
    checking_clean_landing: bool,
    clean_landing_time: f32,
    was_drifting: bool,
    convoy: ConvoyState,
    /// `mbKeepCheckingForSuccessfulLanding` (+0xAC).
    successful_armed: bool,
    /// `mfSuccesssfulLandingCheckTimeSoFar` (+0xA8). `None` is the C++ disarmed value (-1.0).
    successful_countdown: Option<f32>,
}

impl StuntDetector {
    /// As [`StuntDetector::update_with_drift`], plus the convoy scan (CheckForConvoy, run after
    /// CheckForDrift and before OutputStuntsCompleted, BrnStuntOffencesManager.cpp:98-104). `cars` is the
    /// live race-car set indexed by active-car slot; `player` is the player's slot. Its CONVOY_COMPLETE
    /// bit is ORed into the same frame's mask.
    pub fn update_with_convoy(
        &mut self,
        i: &StuntInputs,
        drift_time: Option<f32>,
        cars: &[ConvoyCar],
        player: usize,
    ) -> Option<CompletedStunt> {
        let mut out = self.update_with_drift(i, drift_time).unwrap_or_default();
        out.mask |= self.check_convoy(cars, player, i.dt);
        (out.mask != 0).then_some(out)
    }

    /// Whether the last convoy scan had two or more cars linked (the `CONVOY_IN_PROGRESS` bit, 0x80).
    pub fn convoy_in_progress(&self) -> bool {
        self.convoy.in_progress
    }

    /// CheckForConvoy (@0x82628EC8, BrnStuntOffencesManager.cpp:736-820). Builds the chain centred on the
    /// player: forward through cars the player tailgates (prepended), then backward through cars tailgating
    /// the player (appended). When the chain shrank since the last scan it finalises the dropped links into
    /// the completed slots and returns [`CONVOY_COMPLETE`]. With two or more cars it accumulates each
    /// linked car's distance and time, using the player's speed.
    pub fn check_convoy(&mut self, cars: &[ConvoyCar], player: usize, dt: f32) -> u32 {
        let n = cars.len().min(CONVOY_MAX_CARS);
        let c = &mut self.convoy;
        c.complete = false;
        c.in_progress = false;
        if player >= n {
            return 0;
        }
        // lWorkingSet = *lpUsedRaceCars (BrnStuntOffencesManager.cpp:743).
        let mut working = [false; CONVOY_MAX_CARS];
        for (li, car) in cars.iter().take(n).enumerate() {
            working[li] = car.in_race;
        }
        let mut chain = [0usize; CONVOY_MAX_CARS];
        let mut len = 1usize;
        chain[0] = player;

        // FORWARD: cars the player tailgates. The forward chain grows ahead of the player (prepend).
        if working[player] {
            let mut cur = player;
            while len < CONVOY_MAX_CARS {
                working[cur] = false;
                let Some(next) = tailgatee(cars, n, cur, &working) else { break };
                chain.copy_within(0..len, 1);
                chain[0] = next;
                len += 1;
                cur = next;
            }
        }
        // BACKWARD: cars tailgating the player, appended after the chain. The C++ gate here is the
        // unmodified used-set bit, and the working set is not updated (BrnStuntOffencesManager.cpp:765-783).
        if cars[player].in_race && len < CONVOY_MAX_CARS {
            let mut cur = player;
            while len < CONVOY_MAX_CARS {
                let Some(next) = tailgater(cars, n, cur, &working) else { break };
                chain[len] = next;
                len += 1;
                cur = next;
            }
        }

        // Chain shrank since the last scan: finalise the dropped links, flag CONVOY complete.
        let mut mask = 0;
        let prev = c.len;
        if len < prev {
            for li in (len..prev).rev() {
                c.completed_distance[li] = c.distance[li];
                c.completed_time[li] = c.time[li];
                c.completed_flag[li] = true;
                c.distance[li] = 0.0;
                c.time[li] = 0.0;
            }
            c.completed_len = prev;
            if len <= 1 {
                c.complete = true;
            }
            mask |= CONVOY_COMPLETE;
        }
        c.len = len;

        // Two or more cars: accumulate per-link distance (player speed x dt, GetSpeed() in m/s) and time.
        if len > 1 {
            let distance_step = cars[player].speed_mph * MPH_TO_MPS * dt;
            for li in 1..len {
                c.distance[li] += distance_step;
                c.time[li] += dt;
            }
            c.in_progress = true;
        }
        mask
    }

    /// Completed-convoy state, mirroring `mbConvoyComplete` (+0x1A8) for the last scan.
    pub fn convoy_complete(&self) -> bool {
        self.convoy.complete
    }

    /// Completed convoy length (`miCompletedConvoyCount`, +0x184) and its per-link (distance, time).
    pub fn completed_convoy(&self) -> (usize, [(f32, f32); CONVOY_MAX_CARS]) {
        let mut links = [(0.0, 0.0); CONVOY_MAX_CARS];
        for (li, link) in links.iter_mut().enumerate() {
            if self.convoy.completed_flag[li] {
                *link = (self.convoy.completed_distance[li], self.convoy.completed_time[li]);
            }
        }
        (self.convoy.completed_len, links)
    }

    /// Returns a single frame's completed mask; subsequent grounded frames cannot repeat rotations.
    /// Runs the detectors without drift input (the drift stunt stays idle). Hosts that have the car's
    /// drift model should call [`StuntDetector::update_with_drift`] instead.
    pub fn update(&mut self, i: &StuntInputs) -> Option<CompletedStunt> {
        self.update_with_drift(i, None)
    }

    /// As [`StuntDetector::update`], plus the drift stunt. `drift_time` is the car's drift time
    /// (`DriftState::time_drifting`, the C++ `GetTimeDrifting().x`, DriftState's counter that runs
    /// negative while not drifting); `None` means no drift model, which the C++ treats as "not drifting".
    pub fn update_with_drift(&mut self, i: &StuntInputs, drift_time: Option<f32>) -> Option<CompletedStunt> {
        let mut out = CompletedStunt::default();
        // OutputStuntsInProgress clears the source mask after each physics frame.
        self.handbrake_in_progress = false;
        // SetCurrentCarInAirStatus: partial contact after >1s is LANDING, not IN_AIR_NOW.
        if i.crashing || i.reset {
            self.air_time = 0.0;
        }
        let landing =
            i.wheels_on_ground > 0 && i.wheels_on_ground < 4 && self.air_time > 1.0 && !i.crashing;
        let in_air = i.wheels_on_ground == 0 && i.has_air && !i.crashing;
        if in_air {
            self.air_time += i.dt;
            self.last_air_time = self.air_time;
        } else {
            self.air_time = 0.0;
        }
        let took_off = !self.was_in_air && in_air;
        let landed = self.was_in_air && !in_air;

        // Integrate world angular velocity in body axes and retain the maximum absolute excursion.
        if in_air {
            self.rotations += (i.rotation.conjugate() * i.angular_velocity) * i.dt;
        } else {
            self.rotations = Vec3::ZERO;
        }
        if in_air && !i.crashing && !i.reset {
            self.peak_rotations = self.peak_rotations.max(self.rotations.abs());
            if self.peak_rotations.y * RAD_TO_DEG > 30.0 {
                self.handbrake_angle = 0.0;
                self.handbrake_attempting = false;
                self.handbrake_in_progress = false;
            }
        } else {
            if landed && !i.crashing && !i.reset {
                if self.peak_rotations.y * RAD_TO_DEG > 30.0 {
                    out.mask |= 2;
                    out.air_spin_angle = self.peak_rotations.y; // radians, copied unchanged by GameState
                }
                let roll_degrees = self.peak_rotations.z * RAD_TO_DEG;
                if roll_degrees > 200.0 {
                    out.mask |= 1;
                    out.barrel_rolls = (roll_degrees * 0.0027777778 + 0.5) as i32;
                }
            }
            self.peak_rotations = Vec3::ZERO;
        }

        let forward = i.rotation * Vec3::Z;
        // CheckForHandBreakTurns uses a zero-bearing sentinel and stable traction window.
        if !self.handbrake_attempting && i.handbrake > 0.0 {
            self.bearing_last_frame = 0.0;
            self.handbrake_angle = 0.0;
            self.handbrake_stable_time = 0.0;
            self.handbrake_attempting = true;
        }
        if self.handbrake_attempting {
            let bearing = forward.z.atan2(forward.x);
            let mut delta = if self.bearing_last_frame == 0.0 {
                0.0
            } else {
                bearing - self.bearing_last_frame
            };
            if delta > -3.1415927 {
                if delta >= 3.1415927 {
                    delta -= 6.2831855;
                }
            } else {
                delta += 6.2831855;
            }
            self.handbrake_angle += delta * RAD_TO_DEG;
            self.bearing_last_frame = bearing;
            if self.handbrake_angle.abs() > 90.0 {
                self.handbrake_in_progress = true;
            }
            if i.all_wheels_have_traction {
                self.handbrake_stable_time += i.dt;
                if self.handbrake_stable_time >= 1.0 {
                    self.handbrake_attempting = false;
                    if self.handbrake_in_progress {
                        out.mask |= 4;
                        out.handbrake_turn_angle = self.handbrake_angle.abs(); // degrees
                    }
                }
            } else {
                self.handbrake_stable_time = 0.0;
            }
        }

        // Clean landing is armed by partial-wheel LANDING, not every airborne->grounded edge.
        if !i.crashing {
            if took_off {
                self.checking_clean_landing = false;
                self.takeoff_forward = forward;
                self.clean_landing_time = 0.0;
            } else if landing || self.checking_clean_landing {
                if self.last_air_time > 0.75 {
                    self.checking_clean_landing = true;
                }
                if self.checking_clean_landing {
                    if !in_air {
                        let takeoff =
                            Vec3::new(self.takeoff_forward.x, 0.0, self.takeoff_forward.z)
                                .normalize();
                        let current = Vec3::new(forward.x, 0.0, forward.z).normalize();
                        if takeoff.dot(current) > 0.17453292_f32.cos() {
                            self.checking_clean_landing = false;
                            out.mask |= 8;
                            self.takeoff_forward = Vec3::ZERO;
                        }
                    }
                    if self.clean_landing_time > 0.2 {
                        self.checking_clean_landing = false;
                    }
                    self.clean_landing_time += i.dt;
                }
            }
        }
        // CheckForSuccessfulLanding (BrnStuntOffencesManager.cpp:101, after CheckForCleanLanding).
        out.mask |= self.check_successful_landing(i);
        // CheckForDrift (@0x82613820); its completion bits are OR'd into the same frame's mask
        // (OutputStuntsCompleted packs muStuntActionComplete once per physics frame).
        out.mask |= self.check_drift(i.crashing, drift_time);

        self.was_in_air = in_air;
        (out.mask != 0).then_some(out)
    }

    /// CheckForSuccessfulLanding (BrnStuntOffencesManager.cpp:499-545, @0x825BB320). Arms once the car has
    /// been airborne more than 0.38 s with no wheel down. The first touchdown seeds a 1 s countdown, and the
    /// stunt completes (SUCCESSFUL_LANDING | JUMP_DISTANCE) when it runs out. A crash or reset aborts it and
    /// ORs SUCCESSFUL_LANDING into the mask, as the C++ does (cpp:515-526). The jump-distance payload
    /// (`mfCompletedAirDistance`) is not carried: no output here exposes it.
    fn check_successful_landing(&mut self, i: &StuntInputs) -> u32 {
        if !i.crashing && self.air_time > MIN_AIR_TIME_SUCCESSFUL_LANDING && i.wheels_on_ground == 0 {
            self.successful_armed = true;
        }
        if !self.successful_armed {
            return 0;
        }
        if i.crashing || i.reset {
            self.successful_countdown = None;
            self.successful_armed = false;
            return SUCCESSFUL_LANDING;
        }
        if i.wheels_on_ground > 0 && self.successful_countdown.is_none() {
            self.successful_countdown = Some(SUCCESSFUL_LANDING_COUNTDOWN);
        }
        let c = match self.successful_countdown {
            Some(c) => c,
            None => return 0,
        };
        // lfPrev = countdown - dt; the countdown crosses below zero exactly when the completion fires.
        let next = c - i.dt;
        if next < 0.0 {
            self.successful_countdown = None;
            self.successful_armed = false;
            return SUCCESSFUL_LANDING | JUMP_DISTANCE;
        }
        self.successful_countdown = Some(next);
        0
    }

    /// CheckForDrift (BrnStuntOffencesManager.cpp:561-604). Returns the completion bits:
    /// - crashing while drifting: FAILED_DRIFT (128), and the live drift is dropped (C++ returns early);
    /// - drift ended cleanly (time no longer > 0 after a drifting frame): DRIFT (32) | DRIFT_DISTANCE (64).
    ///
    /// Not carried: the in-progress flags (8/16, HUD and scoring only) and the drift time/distance
    /// payloads (`mfCompletedDriftTime`/`mfCompletedDriftDistance`, the distance being `GetSpeed().x * dt`
    /// summed while drifting). `CompletedStunt` has no field for them and retail boost does not pay drift
    /// (BrnBoostBurnout2.cpp:1623-1700 pays only bits 1/2/4/8), so no consumer of them is ported.
    fn check_drift(&mut self, crashing: bool, drift_time: Option<f32>) -> u32 {
        if crashing {
            if self.was_drifting {
                self.was_drifting = false;
                return COMPLETE_FAILED_DRIFT;
            }
            return 0;
        }
        // C++ clamps GetTimeDrifting().x to >= 0 (vmaxfp) before testing it.
        let time = drift_time.unwrap_or(0.0).max(0.0);
        if time > 0.0 {
            self.was_drifting = true;
            0
        } else if self.was_drifting {
            self.was_drifting = false;
            COMPLETE_DRIFT | COMPLETE_DRIFT_DISTANCE
        } else {
            0
        }
    }
}

/// IsWithinTailgatingCone (@0x825BB290, BrnStuntOffencesManager.cpp:609-619): the candidate's forward
/// gap `forward . (to - from)` must not exceed 40, and the separation must not point against `forward`.
/// The alignment threshold is `lfAlign >= 0.0` in the source; its constant (flt_82FB9E78) is not exported
/// (BrnStuntOffencesManager.cpp:617-618 FLAG), so 0.0 is taken as read. A zero separation is NaN in the
/// original and compares false, which the `length_squared` guard reproduces.
fn within_tailgating_cone(forward: Vec3, from: Vec3, to: Vec3) -> bool {
    let delta = to - from;
    if forward.dot(delta) > CONVOY_MAX_GAP {
        return false;
    }
    delta.length_squared() > 0.0 && delta.dot(forward) >= 0.0
}

/// GetTailgateeIndex (@0x82613960, BrnStuntOffencesManager.cpp:630-678): the nearest candidate in the working
/// set, ahead of `cur` and facing away from it, with the candidate's own forward used for the cone.
fn tailgatee(cars: &[ConvoyCar], n: usize, cur: usize, working: &[bool; CONVOY_MAX_CARS]) -> Option<usize> {
    let subject = &cars[cur];
    if !(subject.speed_mph >= CONVOY_MIN_SPEED_MPH) {
        return None;
    }
    let mut best: Option<(usize, f32)> = None;
    for li in 0..n {
        if !working[li] || li == cur || !cars[li].driver.tailgatable() {
            continue;
        }
        let other = &cars[li];
        if !(other.speed_mph >= CONVOY_MIN_SPEED_MPH) {
            continue;
        }
        if within_tailgating_cone(other.velocity_dir, subject.position, other.position) {
            let d2 = (subject.position - other.position).length_squared();
            if best.map_or(true, |(_, b)| d2 < b) {
                best = Some((li, d2));
            }
        }
    }
    best.map(|(li, _)| li)
}

/// GetTailgaterIndex (@0x82613F68, BrnStuntOffencesManager.cpp:680-722): the nearest candidate in the working
/// set behind `cur`, with the subject's own forward used for the cone.
fn tailgater(cars: &[ConvoyCar], n: usize, cur: usize, working: &[bool; CONVOY_MAX_CARS]) -> Option<usize> {
    let subject = &cars[cur];
    if !(subject.speed_mph >= CONVOY_MIN_SPEED_MPH) {
        return None;
    }
    let mut best: Option<(usize, f32)> = None;
    for li in 0..n {
        if !working[li] || li == cur || !cars[li].driver.tailgatable() {
            continue;
        }
        let other = &cars[li];
        if !(other.speed_mph >= CONVOY_MIN_SPEED_MPH) {
            continue;
        }
        if within_tailgating_cone(subject.velocity_dir, other.position, subject.position) {
            let d2 = (other.position - subject.position).length_squared();
            if best.map_or(true, |(_, b)| d2 < b) {
                best = Some((li, d2));
            }
        }
    }
    best.map(|(li, _)| li)
}

#[cfg(test)]
mod tests {
    use super::*;
    fn sample() -> StuntInputs {
        StuntInputs {
            dt: 0.1,
            rotation: Quat::IDENTITY,
            angular_velocity: Vec3::ZERO,
            wheels_on_ground: 4,
            has_air: true,
            crashing: false,
            reset: false,
            handbrake: 0.0,
            all_wheels_have_traction: true,
        }
    }
    #[test]
    fn roll_and_spin_complete_once_on_landing_with_radian_spin_payload() {
        let mut d = StuntDetector::default();
        let mut i = sample();
        i.wheels_on_ground = 0;
        i.angular_velocity = Vec3::new(0.0, -1.0, 4.0);
        for _ in 0..10 {
            assert!(d.update(&i).is_none());
        }
        i.wheels_on_ground = 4;
        let done = d.update(&i).unwrap();
        assert_eq!(done.mask, 3);
        assert_eq!(done.barrel_rolls, 1);
        assert!((done.air_spin_angle - 1.0).abs() < 0.0001);
        assert!(d.update(&i).is_none());
    }
    #[test]
    fn crash_and_reset_abort_rotation_rewards() {
        for reset in [false, true] {
            let mut d = StuntDetector::default();
            let mut i = sample();
            i.wheels_on_ground = 0;
            i.angular_velocity = Vec3::new(0.0, 10.0, 10.0);
            d.update(&i);
            i.reset = reset;
            i.crashing = !reset;
            i.wheels_on_ground = 4;
            assert!(d.update(&i).is_none());
        }
    }
    #[test]
    fn clean_landing_needs_partial_touchdown_after_long_air() {
        for wheels in [2, 4] {
            let mut d = StuntDetector::default();
            let mut i = sample();
            i.wheels_on_ground = 0;
            for _ in 0..12 {
                d.update(&i);
            }
            i.wheels_on_ground = wheels;
            let done = d.update(&i);
            if wheels == 2 {
                assert_eq!(done.unwrap().mask, 8);
            } else {
                assert!(done.is_none());
            }
            assert!(d.update(&i).is_none());
        }
    }
    #[test]
    fn successful_landing_completes_about_one_second_after_a_touchdown_that_followed_a_long_jump() {
        let mut d = StuntDetector::default();
        let mut i = sample();
        i.wheels_on_ground = 0;
        // 0.5 s airborne arms the check (> 0.38 s); no rotation rewards fire.
        for _ in 0..5 {
            assert!(d.update(&i).is_none());
        }
        i.wheels_on_ground = 4;
        let mut done = None;
        for n in 1..=15 {
            if let Some(c) = d.update(&i) {
                done = Some((n, c));
                break;
            }
        }
        let (n, c) = done.expect("successful landing");
        assert!((10..=12).contains(&n), "fired on frame {n}");
        assert_eq!(c.mask, SUCCESSFUL_LANDING | JUMP_DISTANCE);
        assert!(d.update(&i).is_none());
    }

    #[test]
    fn a_crash_during_the_landing_countdown_aborts_it_with_the_successful_landing_bit() {
        // C++ CheckForSuccessfulLanding ORs SUCCESSFUL_LANDING into the complete mask on abort (cpp:522).
        let mut d = StuntDetector::default();
        let mut i = sample();
        i.wheels_on_ground = 0;
        for _ in 0..5 {
            d.update(&i);
        }
        i.wheels_on_ground = 4;
        d.update(&i); // touchdown seeds the countdown
        i.crashing = true;
        let c = d.update(&i).expect("abort reports the bit");
        assert_eq!(c.mask & SUCCESSFUL_LANDING, SUCCESSFUL_LANDING);
        assert_eq!(c.mask & JUMP_DISTANCE, 0);
        i.crashing = false;
        for _ in 0..15 {
            assert!(d.update(&i).is_none());
        }
    }

    #[test]
    fn handbrake_requires_more_than_ninety_degrees_and_stable_traction() {
        let mut d = StuntDetector::default();
        let mut i = sample();
        i.handbrake = 1.0;
        i.all_wheels_have_traction = false;
        d.update(&i);
        i.handbrake = 0.0;
        for angle in [0.6, 1.2, 1.8] {
            i.rotation = Quat::from_rotation_y(angle);
            assert!(d.update(&i).is_none());
        }
        i.all_wheels_have_traction = true;
        for _ in 0..9 {
            assert!(d.update(&i).is_none());
        }
        let done = d.update(&i).unwrap();
        assert_eq!(done.mask, 4);
        assert!((done.handbrake_turn_angle - 1.8 * RAD_TO_DEG).abs() < 0.001);
        assert!(d.update(&i).is_none());
    }

    #[test]
    fn drift_completes_with_the_drift_masks_when_the_drift_time_runs_out() {
        // CheckForDrift: time > 0 while drifting; the frame it falls to <= 0 completes DRIFT|DRIFT_DISTANCE.
        let mut d = StuntDetector::default();
        let i = sample();
        for _ in 0..5 {
            assert!(d.update_with_drift(&i, Some(0.4)).is_none());
        }
        let done = d.update_with_drift(&i, Some(-0.05)).unwrap();
        assert_eq!(done.mask, COMPLETE_DRIFT | COMPLETE_DRIFT_DISTANCE);
        assert_eq!(done.barrel_rolls, 0);
        assert_eq!(done.air_spin_angle, 0.0);
        assert_eq!(done.handbrake_turn_angle, 0.0);
        // completes once
        assert!(d.update_with_drift(&i, Some(-0.05)).is_none());
    }

    #[test]
    fn drift_that_never_started_completes_nothing_and_none_means_no_drift_model() {
        let mut d = StuntDetector::default();
        let i = sample();
        assert!(d.update_with_drift(&i, Some(-1.0)).is_none());
        assert!(d.update_with_drift(&i, None).is_none());
        // the plain update never reports drift bits
        assert!(d.update(&i).is_none());
    }

    #[test]
    fn crashing_mid_drift_fails_the_drift_once_and_drops_it() {
        let mut d = StuntDetector::default();
        let mut i = sample();
        d.update_with_drift(&i, Some(1.0));
        i.crashing = true;
        let done = d.update_with_drift(&i, Some(1.0)).unwrap();
        assert_eq!(done.mask, COMPLETE_FAILED_DRIFT);
        // the crash frame cleared the live drift: no DRIFT completion afterwards
        i.crashing = false;
        assert!(d.update_with_drift(&i, Some(-0.5)).is_none());
    }

    fn convoy_car(z: f32, mph: f32, driver: ConvoyDriver) -> ConvoyCar {
        ConvoyCar { in_race: true, driver, position: Vec3::Z * z, velocity_dir: Vec3::Z, speed_mph: mph }
    }

    #[test]
    fn convoy_links_a_car_ahead_accumulates_then_completes_when_it_drops_away() {
        let mut d = StuntDetector::default();
        let mut cars = [convoy_car(0.0, 40.0, ConvoyDriver::Player), convoy_car(10.0, 40.0, ConvoyDriver::Network)];
        // one link: no completion, in progress, distance = player speed * dt per scan (dt = 0.1)
        for _ in 0..3 {
            assert_eq!(d.check_convoy(&cars, 0, 0.1), 0);
        }
        assert!(d.convoy_in_progress());
        let (len, _) = d.completed_convoy();
        assert_eq!(len, 0);
        // the forward car stops (below 30 mph) -> chain breaks to the player alone
        cars[1].speed_mph = 0.0;
        assert_eq!(d.check_convoy(&cars, 0, 0.1), CONVOY_COMPLETE);
        assert!(d.convoy_complete());
        assert!(!d.convoy_in_progress());
        let (len, links) = d.completed_convoy();
        assert_eq!(len, 2);
        let step = 40.0 * MPH_TO_MPS * 0.1;
        // link 1 accumulated the three scans before the break
        assert!((links[1].0 - 3.0 * step).abs() < 1e-4, "distance {}", links[1].0);
        assert!((links[1].1 - 0.3).abs() < 1e-5, "time {}", links[1].1);
        // a second break-free scan does not re-flag completion
        assert_eq!(d.check_convoy(&cars, 0, 0.1), 0);
    }

    #[test]
    fn ai_and_traffic_drivers_never_link_and_cars_out_of_the_race_are_skipped() {
        for driver in [ConvoyDriver::Ai, ConvoyDriver::Traffic] {
            let mut d = StuntDetector::default();
            let cars = [convoy_car(0.0, 40.0, ConvoyDriver::Player), convoy_car(10.0, 40.0, driver)];
            assert_eq!(d.check_convoy(&cars, 0, 0.1), 0);
            assert!(!d.convoy_in_progress());
        }
        let mut d = StuntDetector::default();
        let mut cars = [convoy_car(0.0, 40.0, ConvoyDriver::Player), convoy_car(10.0, 40.0, ConvoyDriver::Network)];
        cars[1].in_race = false;
        d.check_convoy(&cars, 0, 0.1);
        assert!(!d.convoy_in_progress());
    }

    #[test]
    fn car_tailgating_the_player_links_behind_and_gap_over_forty_is_excluded() {
        let mut d = StuntDetector::default();
        let cars = [convoy_car(0.0, 40.0, ConvoyDriver::Player), convoy_car(-12.0, 40.0, ConvoyDriver::Network)];
        d.check_convoy(&cars, 0, 0.1);
        assert!(d.convoy_in_progress());
        // 41 m ahead along the candidate's heading: beyond the 40 m gap, so no forward link
        let far = [convoy_car(0.0, 40.0, ConvoyDriver::Player), convoy_car(41.0, 40.0, ConvoyDriver::Network)];
        let mut e = StuntDetector::default();
        e.check_convoy(&far, 0, 0.1);
        assert!(!e.convoy_in_progress());
    }

    #[test]
    fn update_with_convoy_ors_the_convoy_complete_bit_into_the_frame_mask() {
        let mut d = StuntDetector::default();
        let i = sample();
        let mut cars = [convoy_car(0.0, 40.0, ConvoyDriver::Player), convoy_car(10.0, 40.0, ConvoyDriver::Network)];
        assert!(d.update_with_convoy(&i, None, &cars, 0).is_none());
        cars[1].speed_mph = 0.0;
        let done = d.update_with_convoy(&i, None, &cars, 0).unwrap();
        assert_eq!(done.mask, CONVOY_COMPLETE);
        // convoy complete is not a boost-paying bit
        assert_eq!(done.barrel_rolls, 0);
    }
}
