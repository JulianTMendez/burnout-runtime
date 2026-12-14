//! Checkpoint and finish-line tracking over landmarks (ModeManager checkpoint setup,
//! `CarCheckpointData`). One [`Route`] per event; racers advance through it independently.
//!
//! Retail model (all in `D:/recomp/b5-decomp/src/GameSource/GameState/ModeManager/`):
//! - The mode's landmark table is the event's `RaceEventData` checkpoint list, in order
//!   (`ModeManager::SetUpCheckPointsForGameMode @0x82328BC8`, BrnModeManager_CheckpointSetup.cpp;
//!   copied to `maLandmarkIndices` by `PrepareForMode`, BrnModeManager_Prepare.cpp). The LAST entry
//!   is the finish line (`PrepareForMode` broadcasts `maLandmarkIndices[muNumLandmarks - 1]` as the
//!   mode finish line). Offline events do NOT use the junction's `LightTriggerStartData`
//!   destinations: no offline code path reads `maDestinationIDs` (see [`finish_landmark`]).
//! - A car only scores the checkpoint it is expected to hit next: `HasRaceCarHitValidCheckpoint
//!   @0x82329910` (BrnModeManager.cpp) rejects any landmark whose index != the car's
//!   `GetNextCheckpointIndex()`. Skipping a checkpoint therefore blocks all later ones.
//! - A landmark is "triggered" when the car's motion segment previous -> current position hits the
//!   landmark box (line-vs-box query, `TriggerQueryManager::SubmitTriggerQueries @0x82392680` and its
//!   CPU fallback `PostWorldUpdateLandmarksBringUp`, BrnTriggerQueryManager.cpp); moves of 10 m or
//!   more in one tick (placements / resets) are excluded from the query.
//! - Standings distance: `ScoringSystem::UpdateRacePositions @0x8232A668` (BrnScoringSystem_UpdateA.cpp).
use crate::catalog::{Catalog, EventDef, Landmark};
use glam::Vec3;

/// The trigger query skips any tick whose motion is this long or longer (squared metres).
/// TriggerQueryManager::PostWorldUpdateLandmarksBringUp (BrnTriggerQueryManager.cpp):
/// "Original query gate: exclude placement jumps of ten metres or more" (`!(lfDistanceSq < 100.0f)`),
/// citing ARTIST SubmitTriggerQueries @0x82392680.
pub const KF_MAX_TRIGGER_STEP_SQUARED: f32 = 100.0;

/// Straight-line -> route-length fudge applied when the AI has no route distance for a car.
/// ScoringSystem::UpdateRacePositions @0x8232A668: `Length(checkpointPos - carPos) * 1.35f`
/// (flt_82020F7C).
pub const KF_CHECKPOINT_DISTANCE_FUDGE: f32 = 1.35;

/// The finish landmark of an offline event: the last `RaceEventData` checkpoint.
///
/// This is the replacement for `manager.rs`'s placeholder `choose_destination`. Retail evidence:
/// `ModeManager::SetUpCheckPointsForGameMode @0x82328BC8` builds the mode's landmark list from
/// `RaceEventData::GetCheckpointData(i)->GetLandmarkId()` only, and `ModeManager::PrepareForMode`
/// (BrnModeManager_Prepare.cpp) takes `maLandmarkIndices[muNumLandmarks - 1]` as the finish line.
/// `LightTriggerStartData::GetDestinationID` has no caller in the offline flow
/// (`GameStateModule` event start, BrnGameStateModule_gSR_00.cpp @0x82396F28..0x8239729C, never sets
/// a destination), so the junction destinations are NOT the finish of a progression event.
/// Returns `None` for an event with no checkpoints (retail: `muNumLandmarks == 0`, no finish line).
pub fn finish_landmark(event: &EventDef) -> Option<u64> {
    event.checkpoints.last().map(|c| c.landmark_id as u64)
}

#[derive(Debug, Clone, PartialEq)]
pub struct Route {
    /// Ordered checkpoint landmarks; the last one is the finish.
    pub gates: Vec<Landmark>,
}

/// What a racer's move this tick did.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Progress {
    None,
    Checkpoint(u32),
    Finished,
}

impl Route {
    /// Build from the event's checkpoints then the chosen destination (the finish).
    pub fn build(catalog: &Catalog, checkpoints: &[u32], destination: Option<u64>) -> Self {
        let mut gates: Vec<Landmark> = checkpoints.iter().filter_map(|&id| catalog.landmark(id as u64).cloned()).collect();
        if let Some(d) = destination.and_then(|d| catalog.landmark(d)) {
            if gates.last().map(|g| g.id) != Some(d.id) {
                gates.push(d.clone());
            }
        }
        Self { gates }
    }
    /// The retail route of an event: exactly its checkpoint landmarks, in order (the last is the
    /// finish; SetUpCheckPointsForGameMode @0x82328BC8). `fallback_destination` is only used for an
    /// event with no checkpoints (not a retail case: debug / host-built races).
    pub fn for_event(catalog: &Catalog, event: Option<&EventDef>, fallback_destination: Option<u64>) -> Self {
        let checkpoints: Vec<u32> = event.map(|e| e.checkpoints.iter().map(|c| c.landmark_id).collect()).unwrap_or_default();
        if checkpoints.is_empty() {
            Self::build(catalog, &[], fallback_destination)
        } else {
            Self::build(catalog, &checkpoints, None)
        }
    }
    pub fn len(&self) -> u32 {
        self.gates.len() as u32
    }
    pub fn is_empty(&self) -> bool {
        self.gates.is_empty()
    }
    pub fn finish(&self) -> Option<&Landmark> {
        self.gates.last()
    }
    /// A gate's reference point: the landmark box position (`GetBoxRegion()->GetPosition()`, the
    /// first region; ModeManager::GetCheckpointPosition, BrnModeManager.cpp).
    pub fn gate_position(&self, index: u32) -> Option<Vec3> {
        self.gates.get(index as usize).and_then(|g| g.regions.first()).map(|r| r.centre)
    }
    /// Advance `next` if the move `from -> to` triggers the next gate (in-order only; a skipped
    /// gate blocks the rest, HasRaceCarHitValidCheckpoint @0x82329910). Moves of 10 m or more are
    /// placements and trigger nothing ([`KF_MAX_TRIGGER_STEP_SQUARED`]).
    pub fn advance(&self, next: &mut u32, from: Vec3, to: Vec3) -> Progress {
        let Some(gate) = self.gates.get(*next as usize) else { return Progress::None };
        if from.distance_squared(to) >= KF_MAX_TRIGGER_STEP_SQUARED {
            return Progress::None;
        }
        // The segment test covers "ends inside the box" too (t = 1 lies in the slab interval).
        if !gate.crossed(from, to) {
            return Progress::None;
        }
        *next += 1;
        if *next as usize == self.gates.len() {
            Progress::Finished
        } else {
            Progress::Checkpoint(*next - 1)
        }
    }
    /// Route-distance estimate to the finish, for standings.
    ///
    /// Retail (`UpdateRacePositions @0x8232A668`): distance = AI route distance to the next
    /// checkpoint + `mafCheckpointDistancesToFinish[next]` (cumulative AI-route separations,
    /// `ProcessFinishDistances @0x823124F0`). When the AI has no distance it uses
    /// `1.35 * straight line to the next checkpoint`. The catalog has no AI route graph, so both
    /// terms use the 1.35 straight-line estimate. Ordering is unaffected inside one checkpoint
    /// bracket: `CompareRaceCarDistances @0x823125B8` sorts by checkpoint first, then distance to
    /// the NEXT checkpoint, and the per-checkpoint baseline is the same for every car there.
    pub fn distance_left(&self, next: u32, at: Vec3) -> f32 {
        let mut d = 0.0;
        let mut p = at;
        for i in next..self.len() {
            if let Some(g) = self.gate_position(i) {
                d += p.distance(g) * KF_CHECKPOINT_DISTANCE_FUDGE;
                p = g;
            }
        }
        d
    }
}
