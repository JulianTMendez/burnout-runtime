# Track 2: Race + Burning Route + route/checkpoints

Files: `crates/bp_events/src/modes/race.rs`, `modes/burning_route.rs`, `route.rs`,
`tests/race.rs`. Additive shared edit: `io.rs` `Request::OpponentRoute { waypoints, block_sections, astar_type }`
(appended at the end of `Request`).

C++ reference root: `D:/recomp/b5-decomp/src/GameSource/GameState/` (abbrev. `GS/`).

## C++ functions used

| Function | Address | File |
|---|---|---|
| RaceMode::Start / GetOutroTimeout | 0x82330018 / 0x827E2498 | GS/ModeManager/GameModes/BrnRaceMode.cpp |
| BurningRouteMode::Start / GetOutroTimeout / RequiresStreaming | 0x82331A80 / 0x827E2518 / 0x827E2F38 | GameModes/BrnBurningRoute.cpp |
| GameMode::GetIntroDurationSeconds, ShouldFinish (base false), SendEvent, CalculateMaxPlayerWrecks | 0x82315A88, slot 14, 0x8232FDA0, 0x82315BD8 | GameModes/BrnGameMode.cpp |
| OfflineGameMode::SelectRandomDestinations (not used offline) | 0x82321E38 | GameModes/BrnOfflineGameMode.cpp |
| IntroState::OnEnter / Update | 0x823163C8 / 0x823164A0 | GameModeStates/BrnIntroState.cpp |
| ModeManager::SetUpCheckPointsForGameMode, SetupPathfinding, SetupOpponentData | 0x82328BC8, 0x823291B0, 0x82329348 | ModeManager/BrnModeManager_CheckpointSetup.cpp |
| ModeManager::PrepareForMode (landmark table, finish line = last) | — | BrnModeManager_Prepare.cpp |
| ModeManager::SetStartingGrid, GetStartDataForTrafficLight | 0x82328608, 0x82327310 | BrnModeManager_IntroPlay.cpp |
| ModeManager::RaceCarTriggersLandmark, RaceCarFinishes, HasRaceCarHitValidCheckpoint, HasPlayerWon | 0x82337258, 0x82327DF8, 0x82329910, 0x823283E8 | BrnModeManager.cpp |
| ModeManager::UpdateCurrentMode (timer start, time-up outro) | 0x82350EC8 | BrnModeManager_UpdateMode.cpp |
| ModeManager::PlayerFinishedMode | 0x823280D8 | BrnModeManager_UpdateMode.cpp |
| ModeManager::GetCountdownTimeForMode, GetPlayersFinishPosition, FinishCurrentMode, ShowModeResults | 0x82327D10, 0x823281E8, 0x8234B978, — | BrnModeManager_Finish.cpp |
| ModeManager::CheckForOutOfRangeCarsReachingFinish | 0x82340800 | BrnModeManager_TransmitCrash.cpp |
| ScoringSystem::UpdateRacePositions, CompareRaceCarDistances | 0x8232A668, 0x823125B8 | Scoring/BrnScoringSystem_UpdateA/B.cpp |
| ScoringSystem::RegisterFinishForCar, ProcessFinishDistances | 0x8231F198, 0x823124F0 | Scoring/BrnScoringSystem_Finish.cpp |
| ScoringSystem::SetMedalModeTimer, HasModeTimeExpired | 0x823108E0, 0x82310B20 | Scoring/BrnScoringSystem_Timer.cpp |
| TriggerQueryManager::SubmitTriggerQueries (+ CPU fallback PostWorldUpdateLandmarksBringUp) | 0x82392680 | TriggerQueryManager/BrnTriggerQueryManager.cpp |
| GameStateModule offline event start (special-car gate, params) | 0x82396F28..0x8239729C | GS/GameStateModule_gSR_00.cpp |
| RaceCarEntityModule::SetupOpponents / SetUpPlayerCarForMode / SetUpAIForMode | 0x82307DF0 / 0x823058F8 / 0x82301620 | World/EntityModules/RaceCarEntityModule/*ModeArming.cpp, *Rivals.cpp |
| ProgressionManager::OnEventFinishUpdateProfile (special-car unlock) | — | GS/Progression/BrnProgressionManager_EventFinish.cpp |

## Recovered rules / constants

- **Finish line** = last `RaceEventData` checkpoint (SetUpCheckPointsForGameMode builds the mode's
  landmark table only from the event checkpoints; PrepareForMode broadcasts index `n-1` as the
  finish). `LightTriggerStartData` destinations are never read by the offline flow.
  `route::finish_landmark(&EventDef) -> Option<u64>` implements it; `Route::for_event` builds the
  route from checkpoints only (the setup destination is used only for checkpoint-less events).
- **Checkpoint order**: only the car's next expected checkpoint counts (HasRaceCarHitValidCheckpoint);
  skipping one blocks the rest.
- **Crossing**: swept segment prev->current vs landmark box; moves >= 10 m in one tick ignored
  (`KF_MAX_TRIGGER_STEP_SQUARED = 100`).
- **Standings**: finished cars by finish place, then checkpoint count, then distance to next
  checkpoint (CompareRaceCarDistances). Distance-to-finish = AI route distance to next checkpoint +
  cumulative AI separations; fallback straight line x **1.35** (flt_82020F7C). Catalog has no AI
  route graph, so both terms use the 1.35 straight-line estimate (ordering-equivalent within a
  checkpoint bracket).
- **Grid**: SetStartingGrid seats `rivals + 1` slots from the junction's offline start data
  (`GetStartDataForTrafficLight(id, false)` = `EventStart::grid`), no push-forward. Player slot 0.
- **Rivals**: `min(StartRivalCount, rank RaceRivalsNumber)`; `miNumRivalsInRace = start + add`
  (cached only; AddRivalCount spawns nothing in recovered code). Max 7 (KI_MAX_RIVALS_IN_MODE).
  Burning Route: 0 rivals.
- **Flags**: Race `0x8_2080_E803`; Burning Route `0x20C02803` (sent as `Request::GameModeFlags`).
- **Countdown**: Race 2.5 s, Burning Route 5.0 s (KAF_COUNTDOWN_TIME_FOR_MODE[0]/[5]).
- **Intro**: GetIntroDurationSeconds = 6.0 offline, but IntroState is untimed offline
  (mbUseCountdown only online/Showtime): the pre-event GUI ends it (game event 25). Modes return
  `intro_seconds() = 6.0`, `has_timed_intro() = false`, so the manager goes straight to countdown.
- **Outro**: 0.0 s both (KF_OUTRO_TIME_SECONDS).
- **Race end**: the player crossing the finish ends the mode next update (RaceCarFinishes sets
  mbFinishCurrentModeNextUpdate for the player only). The race does not wait for rivals. No time
  limit, no wreck limit. **Win = 1st** (FinishCurrentMode race arm; `mbWinIfSecond` only cleared).
  Loss = any other place -> `Outcome::Fail(TargetNotReached)`. Results: place, time, standings order, wrecks.
- **Burning Route time**: profile download target (`miScore * 0.001`) else `time_limit_slow`;
  `time_limit_fast` is unused offline. Gold=silver=bronze=limit; timer starts at GO.
  Expiry when `limit - (elapsed - 0.99) <= 0`, then a **3.0 s** time-up outro (still in progress);
  crossing the finish in that outro does nothing; at its end -> `Fail(TimeUp)`.
  Success -> `Success{rank 0}` (E_FINISH_TYPE_1ST), result time = min(finish, limit).
- **Eligibility**: any event with `special_car != 0` needs `GetOriginalCarId(active) == special_car`
  (`burning_route::eligible`).
- **Reward**: first win of a special-car event unlocks the car family's pattern-livery sibling
  (`variants[1]`), deformation 0.85 (`burning_route::reward_car`, `KF_UNLOCK_DEFORM_AMOUNT`).

## Requests to other tracks / coordinator

1. **manager.rs (track 1)**: replace `choose_destination` with `route::finish_landmark(&event)`
   (the junction destination is not the finish). Race/BurningRoute already ignore
   `setup.destination` when the event has checkpoints.
2. **manager.rs special-car check**: retail applies it to every mode with `special_car != 0`, not
   only Burning Route, and compares the ORIGINAL car id (`GetOriginalCarId`). Use
   `burning_route::eligible(&event, original_car)`; `Frame::player_vehicle` should be the base car.
3. **tests/lifecycle.rs (track 1)**: its fixture has checkpoints `[100]` and relies on the
   placeholder appending destination 200, expecting one `CheckpointPassed`. With retail semantics
   the finish is landmark 100 and there is no intermediate checkpoint, so
   `full_race_loop_twice_and_a_restart` fails at line 109. Fix the fixture:
   `checkpoints: [100, 200]` (finish 200).
4. **Progression (track 1)**: on a first win of an event with `special_car`, unlock
   `reward_car(event)`'s livery sibling; Burning Route counts a loss only when timed out.

## Host requirements (track 8)

- `Request::SpawnOpponents`: create one AI race car per spawn at `position`/`forward` with exactly
  the given `entity` id (`race::rival_entity(i)` = RaceCar index i+1) and report them every tick in
  `Frame::opponents` with that entity. Cars stay held on the line until `FreezeControls(false)`.
- `Request::OpponentRoute { waypoints, block_sections, astar_type }`: rivals route through the
  waypoints in order (last = finish), avoiding `block_sections[i]` on the leg into waypoint i.
  `Request::OpponentDestination` (finish position) is also sent for hosts that only support one target.
- `Request::RemoveOpponents` on cleanup (KU_FLAG_REMOVE_RIVALS_FROM_WORLD).
- `Request::GameModeFlags`: CLEAR_NEARBY_TRAFFIC, DISABLE_CRASH_EXTENSIONS, USES_NAVIGATION etc.
- `CarSnapshot::wrecked` drives wreck counting (rising edge); resets are the host's.
- `Frame::player_vehicle` should be the original/base car id for the special-car gate.
- Out-of-range rivals: retail credits a streamed-out rival with the finish when its AI section
  equals the finish AI section (CheckForOutOfRangeCarsReachingFinish). The host must keep rivals
  simulated (or move their snapshots across the gates) for them to finish.

## Uncertainties (`// UNCERTAIN:` in code)

- Rival grid slot: SetUpAIForMode is transcribed as `GetStartPosition(liOpponentIndex)` (rival 0 on
  the player's slot 0). Implemented as slot `i + 1` because SetStartingGrid seats `rivals + 1`
  slots. Verify against ARTIST asm @0x82301620.
- Rank rival cap (`ProgressionRankData::GetRaceRivalsNumber`) not in the Catalog: cap = 7.
- Personality: retail uses the player car's `CarOpponentSet` (`opponent_index % count`); not in the
  Catalog, so `GridSlot::personality_index` indexes `Catalog::personalities`. AI balance graphs
  (slow/fast interpolated by rank ratio) are not forwarded.
- Burning Route profile target time not available -> always `time_limit_slow`.
- ShowModeResults caps the recorded time at `mfModeTimeLimit`; for a race that limit's value is
  not recovered, so race results report the raw finish time.

## Unsupported

Rank-scaled traffic density (`TrafficDensityRace`) and large-vehicle probability; AI race
balancing / rubber-banding; HUD checkpoint/rival messages (mHUDMessageLogic); sat-nav;
online variants; laps (offline total laps = 1); `mfNearestPlayerDistToFinish` consumers;
rivals finishing during outro/results (the manager stops ticking modes after the player finishes,
so results order is the standings at that moment).

## Tests

`tests/race.rs`: finish = last checkpoint (junction destination ignored); in-order checkpoints,
skip blocks, teleport ignored; rival spawn/grid/route requests; multi-racer finishing order with
player win; player loses to rivals (3rd of 4) + cleanup; wrong car blocked + eligibility/reward;
burning route success; time-up failure at limit + 0.99 + 3.0 s; finish during time-up outro
does not count. Results: see final report.
