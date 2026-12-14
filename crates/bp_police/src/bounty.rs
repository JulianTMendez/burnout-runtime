//! Pursuit bounty: what the chase cost the player (cost to state) and the rep points it earned.
//!
//! Cost to state: SRC `AI/Common/AIPursuit.cpp:733-746` (`AIPursuit::CalcTotalCostToState`), with the
//! constants in [`crate::tuning::constants`]. One term has no field in this struct: MW also adds
//! `mNumHeliSpikeStripsDeployed * 225` (`COST_HELI_SPIKES`), which is not modelled here.
//! SRC `Frontend/Database/RaceDB.cpp:53-63` (`HighScoresDatabase::CommitPursuitInfo`) reads
//! `CalcTotalCostToState()` when a pursuit ends; the per-category counts come from the same struct.
//!
//! Rep points: SRC `AI/Common/AIPursuit.cpp:1914-1922`. MW compares `int(t * 0.1)` before and after
//! each tick and, when that integer changes, adds `mRepPointsPerMinute` (from the current level's
//! `RepPointsPerMinute`) to the pending rep points. The factor 0.1 means the award fires every 10 s of
//! pursuit time, not once a minute as the attribute name suggests. This module follows the code.
//! The award is counted only while not in cooldown (`AIPursuit.cpp:1650-1652`), i.e. when
//! `accumulate` is true.
//!
//! DESIGN: MW does not expose a single "bounty" number in the code read so far. [`Bounty::total`]
//! is this crate's own sum of cost to state and rep points, used for the HUD and the escape
//! payout.
use serde::{Deserialize, Serialize};

use crate::tuning::{constants, HeatTuning};

/// Counters and totals for one pursuit (MW `AIPursuit` `mNum*` fields and `mRepPoints`).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Bounty {
    pub cops_destroyed: u32,
    pub cops_damaged: u32,
    pub heli_spawns: u32,
    pub roadblocks_deployed: u32,
    pub roadblocks_rammed: u32,
    pub traffic_hit: u32,
    pub spike_strips: u32,
    pub cop_cars_deployed: u32,
    pub support_vehicles: u32,
    /// Value of property damage (currency units, added as-is).
    pub property_damage: u32,
    /// Rep points accrued this pursuit (MW `mRepPointsPerMinute` awards).
    pub rep_points: f32,
    /// Seconds of pursuit counted while not in cooldown (MW `mTotalPursuitTime`).
    pub pursuit_time: f32,
}

/// Length of one rep-point award bucket in seconds (SRC `AIPursuit.cpp:1914-1921`: `int(t * 0.1)`).
const REP_BUCKET_SECONDS: f32 = 10.0;

impl Bounty {
    /// Cost to state (SRC `AIPursuit::CalcTotalCostToState`, `AIPursuit.cpp:733-746`), saturating.
    pub fn cost_to_state(&self) -> u32 {
        let terms = [
            self.cops_destroyed
                .saturating_mul(constants::COST_COP_DESTROYED),
            self.heli_spawns.saturating_mul(constants::COST_HELI_SPAWN),
            self.roadblocks_deployed
                .saturating_mul(constants::COST_ROADBLOCK),
            self.cops_damaged
                .saturating_mul(constants::COST_COP_DAMAGED),
            self.traffic_hit.saturating_mul(constants::COST_TRAFFIC_HIT),
            self.spike_strips
                .saturating_mul(constants::COST_SPIKE_STRIP),
            self.cop_cars_deployed
                .saturating_mul(constants::COST_COP_DEPLOYED),
            self.support_vehicles
                .saturating_mul(constants::COST_SUPPORT_VEHICLE),
            self.property_damage,
        ];
        terms.iter().fold(0u32, |acc, t| acc.saturating_add(*t))
    }

    /// DESIGN: cost to state plus rep points (see module docs). Rep points are floored at zero.
    pub fn total(&self) -> u32 {
        self.cost_to_state()
            .saturating_add(self.rep_points.max(0.0) as u32)
    }

    /// Advance the pursuit clock by `dt` seconds and award rep points for each bucket crossed.
    ///
    /// `heat` is the row for the current level (its `rep_points_per_minute` is the award). Nothing
    /// accrues when `accumulate` is false (cooldown). A tick that crosses several buckets awards once,
    /// as SRC `AIPursuit.cpp:1921` does (it compares the buckets before and after the tick).
    pub fn tick(&mut self, dt: f32, heat: &HeatTuning, accumulate: bool) {
        if !accumulate || dt <= 0.0 {
            return;
        }
        let before = self.pursuit_time;
        self.pursuit_time += dt;
        let bucket_before = (before / REP_BUCKET_SECONDS).floor() as i64;
        let bucket_now = (self.pursuit_time / REP_BUCKET_SECONDS).floor() as i64;
        if bucket_before != bucket_now {
            self.rep_points += heat.rep_points_per_minute as f32;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tuning::PursuitTuning;

    fn heat1() -> HeatTuning {
        PursuitTuning::design_default().heats.remove(0)
    }

    #[test]
    fn each_cost_term_matches_the_mw_constant() {
        let cases: [(fn(&mut Bounty), u32); 9] = [
            (|b| b.cops_destroyed = 1, 5000),
            (|b| b.heli_spawns = 1, 2000),
            (|b| b.roadblocks_deployed = 1, 500),
            (|b| b.cops_damaged = 1, 250),
            (|b| b.traffic_hit = 1, 500),
            (|b| b.spike_strips = 1, 250),
            (|b| b.cop_cars_deployed = 1, 250),
            (|b| b.support_vehicles = 1, 450),
            (|b| b.property_damage = 123, 123),
        ];
        for (set, expected) in cases {
            let mut b = Bounty::default();
            set(&mut b);
            assert_eq!(b.cost_to_state(), expected);
        }
    }

    #[test]
    fn roadblocks_rammed_and_pursuit_time_do_not_add_cost() {
        let b = Bounty {
            roadblocks_rammed: 4,
            pursuit_time: 90.0,
            ..Default::default()
        };
        assert_eq!(b.cost_to_state(), 0);
    }

    #[test]
    fn total_adds_rep_points_to_cost() {
        let b = Bounty {
            cops_destroyed: 2,
            rep_points: 300.0,
            ..Default::default()
        };
        assert_eq!(b.cost_to_state(), 10_000);
        assert_eq!(b.total(), 10_300);
    }

    #[test]
    fn tick_accumulates_time_and_rep_points_per_bucket() {
        let h = heat1();
        let mut b = Bounty::default();
        b.tick(4.0, &h, true);
        assert_eq!(b.rep_points, 0.0);
        b.tick(6.0, &h, true); // crosses 10 s
        assert_eq!(b.pursuit_time, 10.0);
        assert_eq!(b.rep_points, h.rep_points_per_minute as f32);
        b.tick(5.0, &h, true); // still bucket 1
        assert_eq!(b.rep_points, h.rep_points_per_minute as f32);
    }

    #[test]
    fn tick_is_silent_during_cooldown() {
        let h = heat1();
        let mut b = Bounty::default();
        b.tick(30.0, &h, false);
        assert_eq!(b.pursuit_time, 0.0);
        assert_eq!(b.rep_points, 0.0);
    }
}
