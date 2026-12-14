//! Marked Man (`BrnGameState::SurvivorMode`, b5-decomp `GameSource/GameState/ModeManager/GameModes/BrnSurvivor.cpp`):
//! the pure attacker logic. How many rivals may come at the player (the threat ramp and the
//! near-finish term), which active slots are allowed to attack, the idle and reverse exit ladder,
//! and the finish outcome. The mode object in `bp_events::modes::marked_man` owns the scoring and
//! the host requests; nothing here touches a host type.
//!
//! Slot convention: active race-car index 0 is the player, rival `k` is slot `k + 1`.
//!
//! Host differences: the reverse gear is read by the mode (`bp_events`) from the car's speed; the
//! console reads `mi8Gear == 0`, and this crate takes the caller's `in_reverse` flag as given.

/// `SurvivorMode::Start` (BrnSurvivor.cpp:53): `(s32)fma(3.0f, rank ratio, 2.0f)`, capped at 4.
pub const MAX_OPPONENTS_BASE: f32 = 2.0;
/// The rank span of the opponent count (`fma(3, ratio, 2)`).
pub const MAX_OPPONENTS_RANK_SPAN: f32 = 3.0;
/// `if (miMaxOpponentCount >= 4) miMaxOpponentCount = 4;`.
pub const MAX_OPPONENTS_CAP: i32 = 4;
/// `mfMaxRampTimer = fma(5.0f - 5.0f, ratio, 5.0f)`: the span is zero, so the ramp is 5 s at
/// every rank. (BrnSurvivor.cpp Start, after the miMaxOpponentCount block.)
pub const RAMP_SECONDS: f32 = 5.0;
/// `PreWorldUpdate`'s near-finish term applies while the distance to finish is below 2000 m.
pub const NEAR_FINISH_DISTANCE: f32 = 2000.0;
/// `fma(-distance, 0.0005f, 1.0f)`: the near-finish weight falls off at 0.0005 per metre.
pub const NEAR_FINISH_SLOPE: f32 = 0.0005;
/// Speed below which a reversing car is still counted as moving forward (2 mph in m/s). The mode
/// uses this only to decide whether the reverse timer runs; see the module note.
pub const REVERSE_SPEED_MS: f32 = 2.0 * 0.44704;

// SurvivorMode::ShouldExit (BrnSurvivor.cpp, ARTIST 0x82316318): the ordered compare ladder.
/// `!(noInput < 3) && !(stationary < 3)`: idle for three seconds and stopped for three.
pub const EXIT_IDLE_NO_INPUT: f32 = 3.0;
pub const EXIT_IDLE_STATIONARY: f32 = 3.0;
/// `mfTimeInReverse > 7.0f`.
pub const EXIT_REVERSE_SECONDS: f32 = 7.0;
/// `!(noInput > 4) || !(stationary > 3)` -> stay: the soft exit needs both to be exceeded.
pub const EXIT_SOFT_NO_INPUT: f32 = 4.0;
pub const EXIT_SOFT_STATIONARY: f32 = 3.0;
/// `!mbVisibleCars || stationary > 10`: a visible rival keeps the mode alive for ten seconds.
pub const EXIT_HIDDEN_STATIONARY: f32 = 10.0;

/// Number of active race-car slots (`E_ACTIVE_RACE_CAR_INDEX_COUNT`); slot 0 is the player.
pub const ACTIVE_SLOTS: usize = 8;

/// Opponent slots available to a Marked Man run at `rank_ratio` (`SurvivorMode::Start`).
pub fn max_opponents(rank_ratio: f32) -> i32 {
    let n = MAX_OPPONENTS_RANK_SPAN.mul_add(rank_ratio, MAX_OPPONENTS_BASE) as i32;
    if n >= MAX_OPPONENTS_CAP {
        MAX_OPPONENTS_CAP
    } else {
        n
    }
}

/// The threat ramp's full length (`mfMaxRampTimer`). The rank span is zero, so it ignores the
/// rank ratio; the argument is kept so the call site matches the console's `fma`.
pub fn max_ramp_seconds(rank_ratio: f32) -> f32 {
    (RAMP_SECONDS - RAMP_SECONDS).mul_add(rank_ratio, RAMP_SECONDS)
}

/// `SurvivorMode::PreWorldUpdate`'s opponent count (BrnSurvivor.cpp, ARTIST 0x8234D188).
///
/// `ramp / max_ramp` scales the cap; a shortcut this tick forces zero; within 2000 m of the
/// finish a near-finish term adds `(fma(-d, 0.0005, 1) * (max + 1))` truncated. The result is
/// clamped to `max_opponents`. The near-finish test is written as `d < 2000`, so an unordered
/// (NaN) distance adds nothing, matching the console's `bge` past the add.
pub fn opponent_count(ramp: f32, max_ramp: f32, max_opponents: i32, distance_to_finish: f32, in_shortcut: bool) -> i32 {
    if in_shortcut {
        return 0;
    }
    let ratio = ramp / max_ramp;
    let mut count = (max_opponents as f32 * ratio) as i32;
    if distance_to_finish < NEAR_FINISH_DISTANCE {
        // The two fctiwz conversions happen before their integer sum.
        let near = (-distance_to_finish).mul_add(NEAR_FINISH_SLOPE, 1.0) * (max_opponents + 1) as f32;
        count += near as i32;
    }
    if count > max_opponents {
        count = max_opponents;
    }
    count
}

/// `UpdateOpponents` (BrnSurvivor.cpp, ARTIST 0x823451F8): active slot `slot` may attack while
/// `slot < count + 1`. The formula is also true for slot 0 (the player), which the console flags
/// too; the mode only sends the flag to rivals (slots 1..).
pub fn allowed_to_attack(slot: usize, count: i32) -> bool {
    (slot as i64) < count as i64 + 1
}

/// `SurvivorMode::ShouldExit` (BrnSurvivor.cpp, ARTIST 0x82316318): leave the event silently.
///
/// Written with the console's negated compares so an unordered (NaN) time answers the same way
/// the `ble`/`bge` ladder does.
#[allow(clippy::neg_cmp_op_on_partial_ord)]
pub fn should_exit(no_input_time: f32, stationary_time: f32, time_in_reverse: f32, rivals_visible: bool) -> bool {
    if !(no_input_time < EXIT_IDLE_NO_INPUT) && !(stationary_time < EXIT_IDLE_STATIONARY) {
        return true;
    }
    if time_in_reverse > EXIT_REVERSE_SECONDS {
        return true;
    }
    if !(no_input_time > EXIT_SOFT_NO_INPUT) || !(stationary_time > EXIT_SOFT_STATIONARY) {
        return false;
    }
    !rivals_visible || stationary_time > EXIT_HIDDEN_STATIONARY
}

/// `FillInGameModeSpecificResults`: finish position 2 if the player was totalled, else 1.
pub fn finish_position(totalled: bool) -> u8 {
    if totalled {
        2
    } else {
        1
    }
}

/// The Finish arm for Marked Man (BrnModeManager_Finish.cpp, jumptable case 8): a run fails when
/// it timed out or the player was totalled. Marked Man has no clock, so `timed_out` is always
/// false on the console; it is kept so the arm reads like the source.
pub fn passed(totalled: bool, timed_out: bool) -> bool {
    !(timed_out || totalled)
}

/// The threat state one Marked Man run carries (`SurvivorMode`'s members).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Threat {
    /// `mfRampTimer`: seconds of ramp built up since the last reset.
    pub ramp_timer: f32,
    /// `mfMaxRampTimer`.
    pub max_ramp: f32,
    /// `miMaxOpponentCount`.
    pub max_opponents: i32,
    /// `miBroadcastOpponentCount`: the count last sent to the AI (0 at start).
    pub broadcast_count: i32,
    /// `mbInShortcut`: set by `OnPlayerInShortCut`, consumed by the next update.
    pub in_shortcut: bool,
    /// `mfTimeInReverse`: how long the player has been reversing.
    pub time_in_reverse: f32,
}

impl Threat {
    /// `SurvivorMode::Start`'s state: ramp at zero, the rank's opponent cap and a 5 s ramp.
    pub fn new(rank_ratio: f32) -> Self {
        Self {
            ramp_timer: 0.0,
            max_ramp: max_ramp_seconds(rank_ratio),
            max_opponents: max_opponents(rank_ratio),
            broadcast_count: 0,
            in_shortcut: false,
            time_in_reverse: 0.0,
        }
    }

    /// `PreWorldUpdate`'s ramp step. The ramp builds only while the run is in progress and below
    /// its cap, and a crashing player resets it. Returns the new count when it changed, which is
    /// the only time the console calls `UpdateOpponents`.
    pub fn step(&mut self, dt: f32, in_progress: bool, player_crashing: bool, distance_to_finish: f32) -> Option<i32> {
        if in_progress && self.ramp_timer < self.max_ramp {
            self.ramp_timer += dt;
        }
        if player_crashing {
            self.ramp_timer = 0.0;
        }
        let count = opponent_count(self.ramp_timer, self.max_ramp, self.max_opponents, distance_to_finish, self.in_shortcut);
        self.in_shortcut = false;
        if count != self.broadcast_count {
            self.broadcast_count = count;
            Some(count)
        } else {
            None
        }
    }

    /// `mfTimeInReverse`: accumulates while the player reverses, resets otherwise.
    pub fn step_reverse(&mut self, dt: f32, in_reverse: bool) {
        if in_reverse {
            self.time_in_reverse += dt;
        } else {
            self.time_in_reverse = 0.0;
        }
    }

    /// `OnPlayerInShortCut`: forces the next tick's count to zero.
    pub fn on_player_in_shortcut(&mut self) {
        self.in_shortcut = true;
    }

    /// `OnPlayerUsesPaintShop`: the ramp starts over.
    pub fn on_player_uses_paint_shop(&mut self) {
        self.ramp_timer = 0.0;
    }

    /// The ramp as a fraction of its cap, 0..=1 (for presentation).
    pub fn ramp_fraction(&self) -> f32 {
        if self.max_ramp > 0.0 {
            (self.ramp_timer / self.max_ramp).clamp(0.0, 1.0)
        } else {
            0.0
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn opponent_cap_follows_rank_and_caps_at_four() {
        assert_eq!(max_opponents(0.0), 2);
        assert_eq!(max_opponents(0.5), 3);
        assert_eq!(max_opponents(1.0), 4);
    }

    #[test]
    fn ramp_is_five_seconds_at_every_rank() {
        assert_eq!(max_ramp_seconds(0.0), 5.0);
        assert_eq!(max_ramp_seconds(1.0), 5.0);
    }

    #[test]
    fn count_scales_with_the_ramp_and_is_clamped() {
        // Far from the finish: count = floor(max * ramp / 5).
        assert_eq!(opponent_count(0.0, 5.0, 4, 5000.0, false), 0);
        assert_eq!(opponent_count(2.5, 5.0, 4, 5000.0, false), 2);
        assert_eq!(opponent_count(5.0, 5.0, 4, 5000.0, false), 4);
    }

    #[test]
    fn near_finish_term_adds_opponents_and_fades_out() {
        // d = 1000: fma(-1000, 0.0005, 1) = 0.5, times (4 + 1) = 2.5, truncated to 2.
        assert_eq!(opponent_count(0.0, 5.0, 4, 1000.0, false), 2);
        // d = 0: weight 1.0 * 5 = 5, clamped to the cap of 4.
        assert_eq!(opponent_count(0.0, 5.0, 4, 0.0, false), 4);
        // d >= 2000: no near-finish term.
        assert_eq!(opponent_count(0.0, 5.0, 4, 2000.0, false), 0);
    }

    #[test]
    fn a_shortcut_zeroes_the_count_for_that_tick() {
        assert_eq!(opponent_count(5.0, 5.0, 4, 0.0, true), 0);
    }

    #[test]
    fn ramp_builds_only_in_progress_and_resets_on_a_crash() {
        let mut t = Threat::new(1.0);
        assert_eq!(t.step(1.0, false, false, 5000.0), None);
        assert_eq!(t.ramp_timer, 0.0);
        assert_eq!(t.step(2.5, true, false, 5000.0), Some(2));
        assert_eq!(t.broadcast_count, 2);
        // A second identical tick broadcasts nothing.
        assert_eq!(t.step(0.0, true, false, 5000.0), None);
        // A crash resets the ramp and the count drops back.
        assert_eq!(t.step(0.0, true, true, 5000.0), Some(0));
        assert_eq!(t.ramp_timer, 0.0);
    }

    #[test]
    fn the_ramp_stops_growing_once_it_reaches_its_cap() {
        // `if (ramp < max) ramp += dt` has no clamp: it can overshoot by one step, then stops.
        let mut t = Threat::new(0.0);
        for _ in 0..1000 {
            t.step(0.1, true, false, 5000.0);
        }
        assert!(t.ramp_timer >= 5.0 && t.ramp_timer < 5.1 + 1e-3);
        let settled = t.ramp_timer;
        t.step(0.1, true, false, 5000.0);
        assert_eq!(t.ramp_timer, settled);
    }

    #[test]
    fn a_shortcut_applies_once_and_paint_shop_resets_the_ramp() {
        let mut t = Threat::new(0.0);
        t.step(5.0, true, false, 5000.0);
        t.on_player_in_shortcut();
        assert_eq!(t.step(0.0, true, false, 5000.0), Some(0));
        // The shortcut flag was consumed: the next tick counts again.
        assert!(!t.in_shortcut);
        t.on_player_uses_paint_shop();
        assert_eq!(t.ramp_timer, 0.0);
    }

    #[test]
    fn slots_attack_while_below_count_plus_one() {
        assert!(allowed_to_attack(0, 0), "slot 0 passes the formula too; the mode never sends it to a rival");
        assert!(allowed_to_attack(1, 1));
        assert!(!allowed_to_attack(2, 1));
        assert!(allowed_to_attack(2, 2));
        assert!(!allowed_to_attack(3, 2));
    }

    #[test]
    fn idle_and_stationary_for_three_seconds_exits() {
        assert!(should_exit(3.0, 3.0, 0.0, true));
        assert!(!should_exit(3.0, 2.9, 0.0, true));
    }

    #[test]
    fn long_reverse_exits_regardless_of_idle() {
        assert!(should_exit(0.0, 0.0, 7.5, true));
        assert!(!should_exit(0.0, 0.0, 7.0, true));
    }

    #[test]
    fn the_soft_exit_clause_is_subsumed_by_the_idle_clause_for_ordered_times() {
        // The soft clause needs no-input > 4 and stationary > 3, which already satisfies the
        // idle clause (>= 3 and >= 3). So the visibility rule is unreachable for ordered times;
        // the console's ladder is equivalent to "idle clause or reverse".
        assert!(should_exit(4.5, 3.5, 0.0, true));
        assert!(should_exit(4.5, 3.5, 0.0, false));
        // Below the idle clause, nothing exits.
        assert!(!should_exit(2.0, 5.0, 0.0, false));
    }

    #[test]
    fn finish_is_second_when_totalled_and_failed_when_totalled() {
        assert_eq!(finish_position(false), 1);
        assert_eq!(finish_position(true), 2);
        assert!(passed(false, false));
        assert!(!passed(true, false));
        assert!(!passed(false, true));
    }

    #[test]
    fn reverse_timer_accumulates_and_resets() {
        let mut t = Threat::new(0.0);
        t.step_reverse(1.0, true);
        t.step_reverse(1.0, true);
        assert_eq!(t.time_in_reverse, 2.0);
        t.step_reverse(1.0, false);
        assert_eq!(t.time_in_reverse, 0.0);
    }
}
