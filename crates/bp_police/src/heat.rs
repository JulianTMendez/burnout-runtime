//! Pursuit heat: the float that picks the heat row (`pursuitlevels`) for the chase.
//!
//! SRC `AI/Common/AIPursuit.cpp:1663-1696` (`AIPursuit::OnTask`): while the pursuit is not in
//! `PS_COOL_DOWN`, `heat += dT / tphl` where `tphl = TimePerHeatLevel * ScaleEscalationPerBucket(bin)`
//! (`:1660-1684`); heat is then clamped to `[mBaseHeat, mMaximumHeat]` (`:1687`); the level is
//! `static_cast<int>(heat)` and a change resets the formation timer (`:1692-1694`).
//! SRC `AI/Common/AIPursuit.cpp:627-628`: base heat 1.0 and maximum heat 5.0 for the default case
//! (race modes read other values, which this crate does not model).
//! SRC `AI/Activities/AICopManager.cpp:2098-2115` (`AICopManager::PursueAtHeatLevel`): raises the
//! player's heat to at least the requested level (`raise_to` below).
//!
//! `escalation_scale` is the career factor `ScaleEscalationPerBucket(bin)` (`AIPursuit.cpp:1680`). In
//! the retail file it is a per-bin table inherited by each heat row (its bin-0 entry is 120.0 in
//! heat 1 and 600.0 in heat 5, per `pursuit_tuning.json`), so heat 1's `TimePerHeatLevel` 1.0 gives
//! 120 s per level at bin 0. The caller passes the bucket value for the career bin here; the default
//! of 1.0 means "no career scaling".
use crate::tuning::PursuitTuning;

/// Pursuit heat state (MW `IPerpetrator::GetHeat` / `SetHeat`, `AIVehicle.cpp:2290-2308`).
#[derive(Debug, Clone, PartialEq)]
pub struct HeatManager {
    pub heat: f32,
    /// Lower clamp (MW `mBaseHeat`).
    pub base: f32,
    /// Upper clamp (MW `mMaximumHeat`).
    pub maximum: f32,
    /// Multiplier on `TimePerHeatLevel` (MW `ScaleEscalationPerBucket(bin)`). DESIGN default 1.0.
    pub escalation_scale: f32,
}

impl HeatManager {
    /// Heat starts at `base` (at least 1.0, SRC `AIPursuit.cpp:627`). `maximum` is at least `base`.
    pub fn new(base: f32, maximum: f32) -> Self {
        let base = base.max(1.0);
        Self {
            heat: base,
            base,
            maximum: maximum.max(base),
            escalation_scale: 1.0,
        }
    }

    /// The heat level: `static_cast<int>(heat)` clamped to `1..=MAX_HEAT` (`AIPursuit.cpp:1692`).
    pub fn level(&self) -> u32 {
        (self.heat.floor() as u32).clamp(1, PursuitTuning::MAX_HEAT)
    }

    /// One tick of heat accumulation (`AIPursuit::OnTask`, `AIPursuit.cpp:1663-1696`).
    ///
    /// `accumulate` is false during cooldown (`PS_COOL_DOWN`); heat then holds. The rate comes from the
    /// row for the current level (the row `GetPursuitLevelAttrib()` gives in MW). Returns
    /// `Some((old, new))` when the level changes.
    pub fn tick(
        &mut self,
        dt: f32,
        tuning: &PursuitTuning,
        accumulate: bool,
    ) -> Option<(u32, u32)> {
        let before = self.level();
        if accumulate {
            let tphl = tuning.heat(before).time_per_heat_level * self.escalation_scale;
            // A non-positive TimePerHeatLevel would divide by zero; heat is then left alone.
            if tphl > 0.0 {
                let rise = dt.max(0.0) / tphl;
                self.heat = (self.heat + rise).clamp(self.base, self.maximum);
            }
        }
        self.level_change(before)
    }

    /// MW `AICopManager::PursueAtHeatLevel` (`AICopManager.cpp:2098-2115`): raise heat to at least
    /// `min_level` (never lowers it). The result is capped at `maximum`, which MW does on the next
    /// tick instead. Returns `Some((old, new))` when the level changes.
    pub fn raise_to(&mut self, min_level: u32) -> Option<(u32, u32)> {
        let before = self.level();
        let floor = min_level.clamp(1, PursuitTuning::MAX_HEAT) as f32;
        if self.heat < floor {
            self.heat = floor.min(self.maximum);
        }
        self.level_change(before)
    }

    fn level_change(&self, before: u32) -> Option<(u32, u32)> {
        let after = self.level();
        (after != before).then_some((before, after))
    }
}

/// Career heat adjustment: MW multiplies the career `VehicleHeat` by one of the `pursuitlevels`
/// `default` factors (`EventWinHeatAdjust`, `MilestoneCompleteHeatAdjust`, `EvadeSuccessHeatAdjust`).
/// SRC `Frontend/Database/VehicleDB.cpp:1308-1324` (`FECareerRecord::AdjustHeatOn*`). These act on
/// the career heat between races, not on the live pursuit, so the host applies them to its own
/// career store with the factor it reads from the `default` row.
pub fn adjust_career_heat(career_heat: f32, factor: f32) -> f32 {
    career_heat * factor
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tuning_with_tphl(t: f32) -> PursuitTuning {
        let mut p = PursuitTuning::design_default();
        p.heats[0].time_per_heat_level = t;
        p
    }

    #[test]
    fn heat_one_reaches_level_two_after_tphl_seconds() {
        let p = tuning_with_tphl(10.0);
        let mut h = HeatManager::new(1.0, 5.0);
        assert_eq!(h.level(), 1);
        assert_eq!(h.tick(5.0, &p, true), None);
        assert_eq!(h.level(), 1);
        assert_eq!(h.tick(5.0, &p, true), Some((1, 2)));
        assert_eq!(h.heat, 2.0);
    }

    #[test]
    fn no_rise_while_accumulation_is_off() {
        let p = tuning_with_tphl(10.0);
        let mut h = HeatManager::new(1.0, 5.0);
        assert_eq!(h.tick(100.0, &p, false), None);
        assert_eq!(h.heat, 1.0);
        assert_eq!(h.level(), 1);
    }

    #[test]
    fn escalation_scale_stretches_the_rate() {
        let p = tuning_with_tphl(10.0);
        let mut h = HeatManager::new(1.0, 5.0);
        h.escalation_scale = 2.0;
        assert_eq!(h.tick(10.0, &p, true), None);
        assert_eq!(h.tick(10.0, &p, true), Some((1, 2)));
    }

    #[test]
    fn heat_is_clamped_to_maximum() {
        let p = tuning_with_tphl(1.0);
        let mut h = HeatManager::new(1.0, 3.0);
        assert_eq!(h.tick(1000.0, &p, true), Some((1, 3)));
        assert_eq!(h.heat, 3.0);
        assert_eq!(h.tick(1000.0, &p, true), None);
        assert_eq!(h.heat, 3.0);
    }

    #[test]
    fn raise_to_lifts_but_never_lowers() {
        let mut h = HeatManager::new(1.0, 5.0);
        assert_eq!(h.raise_to(3), Some((1, 3)));
        assert_eq!(h.heat, 3.0);
        assert_eq!(h.raise_to(2), None);
        assert_eq!(h.heat, 3.0);
    }

    #[test]
    fn raise_to_respects_maximum() {
        let mut h = HeatManager::new(1.0, 4.0);
        assert_eq!(h.raise_to(9), Some((1, 4)));
        assert_eq!(h.heat, 4.0);
    }

    #[test]
    fn career_adjust_multiplies() {
        assert!((adjust_career_heat(4.0, 0.9) - 3.6).abs() < 1e-6);
    }
}
