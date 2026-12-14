# Track 3: Road Rage mode + takedown scoring

Files owned: `crates/bp_events/src/modes/road_rage.rs`, `crates/bp_events/tests/road_rage.rs`.
Additive shared edits: `catalog.rs` (`Catalog::ranks: Vec<ProgressionRank>` + `ProgressionRank`
struct), `io.rs` (`Request::OpponentAllowed`, `Request::OpponentMadness`, `Request::GameModeFlags`).
No other crate touched.

## C++ functions used (D:/recomp/b5-decomp/src/GameSource/GameState)

| Function | X360 | Use |
|---|---|---|
| RoadRageMode::Start (GameModes/BrnRoadRageMode.cpp) | 0x82330678 | rival count, flags, density, target, time limit, wreck allowance |
| RoadRageMode::PreWorldUpdate | 0x823448C0 | per-tick madness / hidden / broadcast |
| RoadRageMode::UpdateMaxActiveCars | 0x82315E58 | madness ratio, madness, allowed rivals |
| RoadRageMode::UpdateHiddenRivals | 0x82315DC0 | hidden timers |
| RoadRageMode::BroadcastEventsToRivals | 0x82344798 | actions 129 / 131 -> OpponentAllowed / OpponentMadness |
| RoadRageMode::ShouldFinish | 0x82315D60 | idle stop (no input >= 4 s and stationary >= 3 s) |
| RoadRageMode::HandleGameEvents / OnPlayerInShortCut | 0x82315FF8 / 0x823160A0 | hidden timers (pub fns, no host input yet) |
| RoadRageMode::FillInGameModeSpecificResults | 0x82315D40 | pass iff takedowns >= target |
| RoadRageModeScoring::IncrementPlayerNumTakedowns (Scoring/BrnRoadRageModeScoring.cpp) | 0x823445D0 | takedown count, extension |
| RoadRageModeScoring::Prepare (inlined in SetupGameMode) | 0x8234B588 | trigger extension = 1, extension time |
| ScoringSystem::OnRoadRagePlayerCrashed (BrnScoringSystem_RoadRage.cpp) | 0x823444B0 | crash allowance, totalled |
| ScoringSystem::HasModeTimeExpired / SetTimeLimitSeconds / IncreaseTimeLimit | 0x82310B20 / 0x82310838 / 0x823109E8 | timer |
| ScoringSystem::CheckRoadRageMedalAwarded | 0x82312840 | shown inert (see below) |
| ScoringSystem::DetectPlayerStationary | 0x82320008 | idle timers |
| GameMode::CalculateMaxPlayerWrecks | 0x82315BD8 | strength -> wrecks |
| ModeManager::SetupGameMode road-rage arm | 0x8234B544..0x8234B5D8 | scorer seed, medal scores |
| ModeManager::UpdateCurrentMode arms (13)/(14) | 0x82350EC8 | totalled grace, time-up outro |
| ModeManager::ProcessPlayerCrashes | 0x8231E638 | one primary player crash per frame |
| ModeManager::FinishCurrentMode / GetPlayersFinishPosition | 0x8234BBB4 / 0x823281E8 | outcome |
| ModeManager::GetRoadRageTakedownTarget | 0x82327518 | target interpolation |
| ModeManager::GetCountdownTimeForMode table | BrnModeManager_Finish.cpp | countdown 3.3 s |
| ProgressionManager::GetProgressionRankForGameMode / ...Normalised / GetRankThresholdForEvent | -/0x8237BE10/0x82370260 | rank, rank ratio |
| GameStateModule::ProcessTakedownEvents (GameStateModule_gRR_00.cpp) | 0x8238FC50 | which takedowns count |

## Recovered rules, constants, formulas

- Tuning is per career rank (`ProgressionRankData`), not per event. The only offline road-rage
  `RaceEventData` (0x86650, shared by 16 junctions) has `rank_scores`, `rank_times`,
  `extension_time` all zero; `EventDef.rank_scores` is not used.
- Rank `r` = climb from 1 while `wins >= ranks[r].wins_to_rank_up[RR]`, minus 1. Ratio =
  `((wins-low)*(100/maxRank)/(high-low) + 100/maxRank*r) * 0.01` (1.0 at the last rank).
- Target = `floor((next-this)*(wins-low)/(high-low) + this + 0.5)`; last rank flat.
- Time limit = `muRoadRageTime`; rivals = `min(min((s32)(ratio*3+5), 7), muRoadRageRivalsNumber)`;
  traffic density = event density * `mfTrafficDensityRoadRage`.
- Retail ranks (PROGRESSION.DAT dump, `RETAIL_RANKS` fallback): targets 3/6/10/15/20/30, time
  180..330 s, extension 5 s, RR wins thresholds 0/3/6/11/19/35, RR density .25/.30/.40/.45/.50/.60.
- Takedown counting: every TakedownEvent whose aggressor is the player (any ETakedownType,
  including traffic / vertical / revenge), only while the timer is active and not expired. Each
  takedown extends the clock by `extension_time + 3` s (KU_TAKEDOWN_COVER_TIME); HUD shows
  `extension_time`. Medal ratchet is inert: SetTimeLimitSeconds at timer start resets medal
  target/achieved to NONE, so the target never moves and extensions never stop.
- Expiry: `now - 0.99 >= deadline` (HasModeTimeExpired), then a 3.0 s time-up outro, then finish.
- Crash allowance: 2/3/4/5 for strength <=2/<=3/<=7/>7; -1 with unlock deformation. Each player
  primary crash (not in takedown camera) +1; at remaining == 0 totalled; finish after > 0.1 s.
- Idle stop: no input >= 4 s AND stationary >= 3 s ends the run (DetectPlayerStationary resets:
  crashing, airborne, boosting, brake/gas > 0.1 -> both; speed > 2 mph -> stationary; |steer| >
  0.1 -> no-input).
- Reaching the target does not end the event. Every ending (time-up, totalled, idle stop) is a
  pass iff `takedowns >= target` (Success{rank:0}); else Fail(TimeUp / TooManyWrecks /
  TargetNotReached). Results: takedowns, wrecks, no time.
- Madness: ratio += dt / lerp(30,10,rankRatio) (cap 1); max = lerp(0.1,1,rankRatio) +
  0.4 per takedown past target (cap 1); madness = ratio*max, broadcast when it moves > 0.0025.
  Allowed rivals = (s32)lerp(7, n+1, ratio); rival index i allowed iff hidden[i] <= 0 and i < allowed.
- Flags 0xC4314823: start grid, remove rivals, wrap AI when out of range, clear nearby traffic, AI
  drive-by start, starting AI control, no road signs, no aftertouch takedowns, rolling start,
  AI persistent damage, AI reset on track behind.

## Runtime mapping

- `Event::Takedown` / `Event::TrafficTakedown` with `attacker == PLAYER.word()`, victim a race car
  (owner RaceCar, part 0, not the player). Deduped by (victim, tick); the same rival taken down
  again later counts again (rivals respawn).
- Player crash: first of `VehicleCrash` / `CarCrashed` / `VehicleWrecked` for PLAYER per life;
  re-armed by `CarReset{PLAYER}` (the viewer emits both CarCrashed and record_crash for one crash).
- Notices: `Takedown{count,target}` per takedown, `TimeExtended{seconds: 5}`, `PlayerWrecked{count}`.
  HUD: `takedowns (count, target)`, label, `time_left` written into ScoringSystem.

## Host requirements (track 8)

- Apply `SpawnOpponents` (rivals at start grid 1..=n, entity `RaceCar` index 1..=n).
- Rivals must hunt the player and, per the flags, wrap / reset onto the road behind the player
  when out of range or wrecked (AI_RESET_ON_TRACK_BEHIND), keep damage, no aftertouch takedowns.
- `OpponentAllowed{entity, allowed}`: disallowed rivals hang back. `OpponentMadness`: aggression 0..1.
- `GameModeFlags(u64)`: bits in `modes::road_rage::flags`.
- Keep emitting `CarReset{PLAYER}` after each player crash.

## Requested changes to files I don't own

- Track 1 (`mode.rs`/`manager.rs`): thread a per-mode profile into `ModeSetup` (road-rage rank
  wins = `Profile::GetNumRankWinsForGameMode(ROAD_RAGE)`, player car strength, unlock-deformed),
  and construct `RoadRageMode::with_profile`. Today `mode::create` uses the default (rank 0).
  Consider moving the idle timers (DetectPlayerStationary) into `ScoringSystem` (stunt uses the
  same pair) and recording the profile's highest road-rage takedowns. Countdown 3.3 s shows 4 digits
  with the manager's ceil.
- Track 7 (`data/progression.rs`): fill `Catalog::ranks` from PROGRESSION.DAT (layout in the struct
  docs). Until then `RETAIL_RANKS` is used.
- A vehicle strength source (`VehicleListEntry` byte +0x9B) is needed for the wreck allowance.

## Uncertainties / unsupported

- UNCERTAIN `UNKNOWN_STRENGTH_WRECKS = 4` when the car strength is not supplied.
- The takedown-camera gate on crash counting (crashes during the player's takedown cam are ignored
  in retail) is not modelled: no camera state in Frame.
- Idle timers start at GO (retail accumulates from DetectPlayerStationary every frame).
- Hidden rivals (event 40 from the AI, shortcut detection) have no host inputs; the timers exist.
- The rival index -> entity mapping assumes active race-car index 0 is the player.
- Double HUD time-extension post reproduced as one notice. Damage-bar action 205 / training tips
  not emitted (only PlayerWrecked).

## Tests

`cargo test -p bp_events --test road_rage` (via run.cmd): tuning math, spawn/flags/cleanup,
takedowns once per credit + extension, opponent/traffic credits ignored, target does not end run
and time-up succeeds, time-up below target fails after 0.99 s + 3 s and late takedowns ignored,
wreck limit fails, totalled after target wins, idle stop ends, strength-based wreck limit with
duplicate crash events (direct mode). Results: see final report.
