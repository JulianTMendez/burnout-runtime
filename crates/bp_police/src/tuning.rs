//! Per-heat pursuit parameters: MW `Attrib::Gen::pursuitlevels` (+ the `pursuitsupport` row and
//! the code constants the pursuit uses), indexed by heat level 1..=10 through
//! `pursuitescalation.heattable[heat - 1]` (`AI/Common/AIVehicle.cpp:2280-2286`).
//!
//! Two sources:
//! - [`PursuitTuning::load_attributes`]: the user's own `GLOBAL/ATTRIBUTES.BIN` (vault reader in
//!   [`vault`]). Values are then RETAIL DATA.
//! - [`PursuitTuning::design_default`]: a DESIGN fallback used when no file is configured. Its
//!   numbers are this project's tuning targets, not Most Wanted's.
use serde::{Deserialize, Serialize};

pub mod vault;

/// Where the numbers came from (shown in the debug overlay so nobody mistakes the fallback for retail).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum TuningSource {
    /// Read from the user's `ATTRIBUTES.BIN` (sha1 hex of the file).
    Retail { sha1: String },
    /// This project's own fallback values.
    Design,
}

/// MW `CopCountRecord` (`AI/aireflectedtypes.h`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CopCount {
    /// Cop vehicle class (`copmidsize`, `copghost`, `copgto`, `copheli`, …).
    pub kind: String,
    pub count: u32,
    /// 0..=100.
    pub chance: u32,
}

/// MW `CopFormationRecord`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FormationChoice {
    pub kind: crate::types::FormationKind,
    /// Seconds the formation runs.
    pub duration: f32,
    /// Relative weight (0..=100).
    pub frequency: f32,
}

/// MW `HeavySupport` (`HeavySupportStrategy`: 1 E_BRAKE, 2 COORDINATED_E_BRAKE, 3 RAM, 4 ROADBLOCK).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct HeavySupport {
    pub strategy: u32,
    pub chance: u32,
    pub duration: f32,
    pub chance_big_suv: u32,
}

/// One heat level's parameters. Field names follow MW's attribute names (snake_case).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct HeatTuning {
    pub heat: u32,
    // ---- pursuitlevels layout ----
    pub cops: Vec<CopCount>,
    pub heli_los_distance: f32,
    pub roadblock_heli_chance: f32,
    /// % chance per request while the perp is in sight (`RequestRoadBlock`).
    pub roadblock_probability: f32,
    pub search_mode_roadblock_chance: f32,
    pub search_mode_roadblock_radius: f32,
    pub heli_fuel_time: f32,
    /// Cops that must be engaged before the perp can evade (`mNumCopsRequiredToEvade`).
    pub full_engagement_cop_count: u32,
    pub time_between_heli_active: f32,
    /// Seconds for heat to rise by 1.0 (`heat += dT / TimePerHeatLevel`).
    pub time_per_heat_level: f32,
    pub time_between_cop_spawn: f32,
    pub search_mode_city_mph: f32,
    /// Cooldown seconds required to evade (`mCoolDownTimeRequired`).
    pub evade_timeout: f32,
    pub search_mode_hwy_mph: f32,
    pub full_engagement_radius: f32,
    pub num_cops_to_trigger_backup: u32,
    pub backup_call_timer: f32,
    pub front_los_distance: f32,
    pub rear_los_distance: f32,
    pub time_to_hide_in_zone: f32,
    pub rep_points_per_minute: i32,
    // ---- pursuitlevels entries (inherited from `default`) ----
    /// Perp below this speed can be busted. **km/h** (MW converts with `KPH2MPS`, SRC `AI/Common/AIPursuit.cpp:1887`).
    pub bust_speed: f32,
    pub num_patrol_cars: u32,
    pub boxin_duration: f32,
    pub boxin_tightness: f32,
    pub rolling_block_duration: f32,
    pub rolling_block_tightness: f32,
    /// % chance a roadblock carries spikes.
    pub roadblock_spike_chance: f32,
    pub collapse_speed: f32,
    pub collapse_inner_radius: f32,
    pub collapse_outer_radius: f32,
    pub collapse_aggression: f32,
    pub max_cops_collapsing: u32,
    /// MW `ScaleEscalationPerBucket`: multiplier on `time_per_heat_level` per career bin (0..=14,
    /// SRC `AIPursuit.cpp:1667-1680`).
    pub scale_escalation_per_bucket: Vec<f32>,
    /// Cop reaction delay to perp speed changes (`AIActionPursuitOffRoad`).
    pub speed_reaction_time: f32,
    pub time_between_first_four_spawn: f32,
    pub stagger_formation_time: f32,
    pub hidden_zone_time_multiplier: f32,
    pub search_mode_heli_spawn_chance: f32,
    pub destroy_cop_bonus_time: f32,
    pub meter_dead_zone_busted_distance: f32,
    pub meter_dead_zone_evade_dist: f32,
    pub formations: Vec<FormationChoice>,
    // ---- pursuitsupport ----
    pub minimum_support_delay: f32,
    pub heavy_support: Vec<HeavySupport>,
}

/// MW code constants (not in the attribute data). SRC = read in the decomp.
pub mod constants {
    /// SRC `AI/Common/AIPursuit.cpp:1607`.
    pub const BUSTED_TIMEOUT: f32 = 5.0;
    /// SRC `AI/Common/AIPursuit.cpp:1608`.
    pub const BUSTED_COP_DISTANCE: f32 = 15.0;
    /// SRC `AI/Activities/AICopManager.cpp:257-258`.
    pub const COP_MIN_SPAWN_DIST: f32 = 150.0;
    pub const COP_MAX_SPAWN_DIST: f32 = 400.0;
    /// SRC `AICopManager::CreateRoadBlock` (`AICopManager.cpp:1101`).
    pub const ROADBLOCK_AHEAD_DISTANCE: f32 = 250.0;
    /// SRC `CreateRoadBlock`: a segment shorter than this is rejected.
    pub const ROADBLOCK_MIN_SEGMENT: f32 = 40.0;
    /// SRC `AIPursuit::CalcTotalCostToState` (`AIPursuit.cpp:733`).
    pub const COST_COP_DESTROYED: u32 = 5000;
    pub const COST_HELI_SPAWN: u32 = 2000;
    pub const COST_ROADBLOCK: u32 = 500;
    pub const COST_COP_DAMAGED: u32 = 250;
    pub const COST_TRAFFIC_HIT: u32 = 500;
    pub const COST_SPIKE_STRIP: u32 = 250;
    pub const COST_HELI_SPIKES: u32 = 225;
    pub const COST_COP_DEPLOYED: u32 = 250;
    pub const COST_SUPPORT_VEHICLE: u32 = 450;
}

/// Heats 1..=10 (index 0 = heat 1).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PursuitTuning {
    pub source: TuningSource,
    pub heats: Vec<HeatTuning>,
}

impl PursuitTuning {
    pub const MAX_HEAT: u32 = 10;

    /// The row for a heat level (clamped to the available rows; heat 0 reads heat 1).
    pub fn heat(&self, heat: u32) -> &HeatTuning {
        let i = (heat.max(1) as usize - 1).min(self.heats.len() - 1);
        &self.heats[i]
    }
}

/// DESIGN (not a retail value): how desperate the police are at a heat level, 0 at heat 1 rising to 1 at heat 4 and
/// above. It widens ramming (range, number of rammers, boost), sends the cops ahead head-on at the perp, and makes the
/// tail chase close gaps harder, so high heat feels like MW's cops "doing anything" to stop the perp.
pub fn fury(heat: u32) -> f32 {
    ((heat as f32 - 1.0) / 3.0).clamp(0.0, 1.0)
}
