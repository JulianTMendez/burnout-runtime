# Track 5: Road Rules

Files: `crates/bp_events/src/road_rules.rs`, `src/data/streets.rs`, `tests/road_rules.rs`,
`tests/road_rules_data.rs`. Additive edit to the shared `catalog.rs`: `Road` gained `limit_ids`,
`limits`, `reference_position`; `RoadSpan` gained `corners`, `street`; new `RoadLimit`.

## C++ used (D:/recomp/b5-decomp/src)

| Function | Where | Address |
|---|---|---|
| RoadRulesManager::Construct / Update / UpdateSwitchingRoadRulesOnOrOff / UpdateActiveRoadRule | GameState/RoadRules/BrnRoadRulesManager_wR_02.cpp | (file has no addresses) |
| OnStartRule / UpdateTimeRule / OnEndRule / OnScoreCompleted / SendActiveRuleState | BrnRoadRulesManager_wR_01.cpp | |
| OnRoadLimit / OnShowtimeStart / SetRoadRulesMode / QuitAnyActiveRules | BrnRoadRulesManager_wR_03.cpp | |
| OnEnterRoad / OnLeaveRoad | BrnRoadRulesManager.cpp | 0x823481E8 / 0x82348320 |
| GetCurrentRoadID / IsRoadLimitRegionValid | BrnRoadRulesManager.cpp | 0x82327438 / 0x82335268 |
| GameStateModule::UpdateRoadRulesManager | GameState/GameStateModule_RoadRules.cpp | 0x82381258 |
| StreetManager::UpdateUpcomingStreets (player section -> road) | StreetData/BrnGameStateStreetManager.cpp | 0x82350A88 |
| StreetManager::GetRoadIndexFromAISectionIndex | same | 0x82326478 |
| StreetManager::ProcessNewRoadScore | StreetData/BrnGameStateStreetManager_wC_00.cpp | 0x823496C8 |
| ModeManager::ProcessNewRoadScore (online / challenge only; not ported) | ModeManager/BrnModeManager_wN3_01.cpp | |
| ChallengeData::SetScore, CompareTimeScores, CompareCrashScores | SharedClasses/StreetData/BrnChallengeData.cpp | 0x82674CF8 / 0x82674D30 |
| StreetData::FixUp | SharedClasses/StreetData/BrnStreetData.cpp | 0x8267EE90 |
| StreetDataResourceType::GetTypeID (65560 = 0x10018) | BrnStreetDataResourceType.cpp | 0x82676798 |
| TriggerQueryManager road-limit dispatch | GameState/TriggerQueryManager/BrnTriggerQueryManager.cpp | |
| BoxRegion::ComputeDirection / ComputeTransform | SharedClasses/Trigger/BrnRegion.cpp | 0x821F2CA8 / 0x821F2FD0 |
| ScoringSystem::DetectPlayerStationary (no-input timer) | ModeManager/Scoring/BrnScoringSystem_UpdateB.cpp | 0x82320008 |
| ProgressionManager::AreRoadRulesAvailable (4 medals) | Progression/BrnProgressionManager.cpp | 0x82311520 |

## How Road Rules work (recovered)

- **Current road**: the player's AI section -> `AISection::miSpanIndex` -> `Street::miRoadIndex`.
  Junction sections (span >= 15000), shortcut / unnamed sections (span -1) have no road. Off every
  road for `KF_IN_ROAD_TIMEOUT` = 15 s, the last road is left (and a time attempt ends unscored).
  Entering a new road posts action 273 (port: `Notice::RoadEntered`).
- **Time rule start/finish**: road-limit regions (TRIGGERS.DAT generic regions, one or more at each
  end, ids `Road::miRoadLimitId0/1`). Crossing one with `velocity . ComputeDirection() > 0` (entry)
  while the Time rule is selected and not crashing starts an attempt (`mLastLimitId` = that id).
  Any limit crossing first ends the running attempt; it is **scored only if the crossed limit's
  "other end" id equals `mLastLimitId`**, i.e. the player drove from one end to the other. On the
  retail data both ends' directions point into the road, so the finish crossing is an exit.
- **Attempt ends unscored** when: the player's road changes; no input for
  `KF_ROAD_RULE_NO_INPUT_QUIT_TIME` = 5 s; clock > par x `KF_TIME_RULE_TIMEOUT_PROPORTION` (2.0);
  any other limit crossed; Showtime starts; an event starts.
- **Timing**: `mfTime += dt` per update; scored as `(s32)(mfTime * 1000)` ms (truncated).
- **Target** (HUD/warnings): `min(par, personal best or KI_DEFAULT_ONLINE_TIME=600)` ms * 0.001;
  warnings (action 283) from target - 5 s, 1 s apart, at most 6.
- **Showtime**: when Showtime starts on a road the selection switches to the Showtime rule and a
  crash attempt starts on `miLastRoadIndex`; when Showtime ends it is scored with the Showtime
  score `(yards*100 + base) * multiplier` (computed by GameStateModule; track 6). With no rule
  picked by the player, the Showtime selection drops back to none `KF_ROAD_RULE_RESET_TIME` = 32 s
  after the Showtime.
- **Records** (`ProcessNewRoadScore`): scores outside `[0, 600000]` ms / `[0, 1e9]` are dropped.
  A score that beats the stored personal best replaces it (time: lower, 0 beats all; showtime:
  higher, ties lose). The road is "ruled" (`E_ACTION_ROAD_RULES_NEW_HIGH_SCORE`) when the new score
  beats par and the previous best did not.
- **Rule selection**: start-event button cycles NONE -> Time -> (online Time) -> Showtime ->
  (online Showtime) -> NONE; a running Showtime attempt holds it. First time ever (training not
  seen), after 3 s in free burn with road rules available, the Time rule switches on by itself.
  Road rules are available after 4 medals (or a ruled road).

## Data layout (PC STREETDATA.DAT, version 6, 32-bit LE, measured)

See the header of `data/streets.rs`. Key differences from the decomp (X360 v5): version 6, Road
stride 72 (`+0x40` u32 always 1). 279 streets, 198 junctions, 64 roads, 64 par entries.
Par table is indexed by **road index** (`Road::mChallenge` is 0 for every PC road).
**Road span lists are unusable**: the FixUp over-run (challenge loop bounded by miJunctionCount)
is baked into the shipped file and overwrites 16 of every 40 bytes after the par table, where the
span lists live. Roads are rebuilt from AI.DAT instead (3623 road sections; every road has some).
AI.DAT: 7525 sections, 24-byte records, 4 corners (x,z) + 20-byte portals (x,y,z, link section);
span heights come from portal Y. TRIGGERS.DAT: generic regions at +0x44/+0x48, 56 bytes; the 128
limit ids all resolve (2 ids have 2 boxes) to regions of **type 12** (decomp enum says 11 = road
limit; PC enum is shifted). Matching is by id, not type. `maReferencePosition` does not look like a
ground position on PC (y 0..1049) and is only passed through.

Retail check (`tests/road_rules_data.rs`): 64 roads, e.g. #0 AngusWharf_3835 par 41.8 s /
showtime 1 500 000; limit boxes: 44 lie on their own road, 86 off-road (junction), 0 on another road.

## API

- `data::streets::load(&Install) -> Result<Vec<Road>>` (already called by track 7's `load_catalog`).
- `RoadRules::update(catalog, frame, out)` (free drive), `interrupt()` (event start / teleport),
  `showtime_finished(road: Option<u16>, score, out)` (None = road at the interrupt),
  `set_active_rule`, `on_road_limit`, `is_ruled`, `record`, `hud: RoadRulesHud`, `available`,
  `seen_rules_tip`; `road_rules::locate_road` for current-road lookup.
- Notices emitted: `RoadEntered`, `RoadTimeRecord` (personal best improved), `RoadShowtimeRecord`.

## Requests to other tracks

- **Track 1 / 6 (manager / showtime)**: when a free-drive Showtime ends (conclude), call
  `self.road_rules.showtime_finished(None, score, &mut out)` once. Nothing calls it yet.
- **Track 8 / coordinator**: I wanted to append Notices `RoadTimeStarted{road,target}`,
  `RoadTimeWarning{road,seconds_left}`, `RoadRuleEnded{road,showtime,score,valid}`,
  `RoadRuled{road,showtime}`, `RoadRuleSelected{rule}`, but `viewer/src/events.rs` matches `Notice`
  exhaustively, so appending would break the viewer build. The same data is in
  `RoadRules::hud` (`rule`, `time_road`, `time`, `target`, `last_warning`, `last_end`,
  `last_ruled`). If the viewer adds a `_ => {}` arm I can switch to notices.
- **Host**: set `road_rules.available = progression.wins >= MEDALS_FOR_ROAD_RULES` if progression
  gating is wanted; persist `records` / `seen_rules_tip` for saves. HUD should show road names via
  `streets::pretty_name(&road.name)` (the real names live in language tables by road id).

## Deviations / unsupported

- Online rule flavours, friend scores, rivals (`SetupParRivals`), the developer-challenge and
  achievement/trophy fan-out, the GUI score queries, the save-slot table
  (`KAA_SAVE_GAME_CHALLENGE_ROAD_IDS`, assumed to contain all 64 roads) are not ported.
- Selection cycle is offline only (NONE -> Time -> Showtime -> NONE).
- After an event the previous selection is restored (retail drops to NONE in
  `UpdateSwitchingRoadRulesOnOrOff`; the GUI re-selection event is not ported).
- Car select / junkyard / freeburn-challenge suspension is not modelled (the manager only calls
  `update` in free drive).
- BTTSTREETDATA.DAT (Big Surf) is not loaded.

## Uncertainties

- `SECTION_HEIGHT_TOLERANCE` = 8 m and the section tracker itself: the retail
  `RaceCarEntityModule` AI-section tracker is not in the decomp; the port keeps the previous section
  while inside, else picks the height-closest containing road section.
- `DEFAULT_ONLINE_TIME_MS` = 600 taken as recovered, giving a 0.6 s offline target with no personal
  best (only affects warnings/HUD target).
- Limit crossing detection = entering the box between ticks (segment test); retail uses the world
  trigger manager's enter events.
- Box rotation convention (RW row-vector `RotZ*(RotY*RotX)` -> glam `qx*qy*qz`) is standard RW
  but not verified against the binary's matrix code.

## Tests

`cmd /c ".\run.cmd test -p bp_events"`: `tests/road_rules.rs` 10/10 pass (whole-road timing and
record, slower/faster runs, turning back, no-input abandon, 2x par timeout, rule off, off-road
timeout, showtime records and range, first-tip + start cycling, point-in-quad);
`tests/road_rules_data.rs` passes on the retail install. `tests/lifecycle.rs`
(`restart goes back to the grid`) currently fails in the manager restart path (track 1, in
progress); road rules issues no requests.
