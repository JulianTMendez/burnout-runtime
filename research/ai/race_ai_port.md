# Race AI port (`crates/bp_ai`, decomp `GameSource/World/AI/`)

The retail AI is ~36k lines. It is ported in layers; each layer is a faithful port of one retail
subsystem with tests, and the host (`crates/viewer/src/traffic.rs`) switches to it as it lands.
Rivals with an AI-section route are physics cars driven by the layer-4 controls (phase 5); rivals without one still ride traffic lanes.

| # | Layer | Decomp | State |
|---|-------|--------|-------|
| 1 | AI sections, nearest-section lookup, `Route`, `AStar` + node pool, race-route request | `Route/BrnAStar.*`, `BrnRoute.*`, `BrnRouteMapModule.cpp::ProcessRaceRoute`, `AISectionsData::FindNearestAISection` | done (`bp_ai::{data,route,astar,router}`) |
| 1b | Race balancing (rubber band) | `RaceBalancing/*` | done (`bp_events::balance`), fed by phase-1 route nodes |
| 2 | Hard no-go map + racing line (hermite centre line over the cached route sections, backwards extrapolation, far-ahead point, centre-line queries) | `RacingLine/BrnHardNoGoMap.*`, `BrnRacingLineGenerator*.cpp`, `Route/BrnRacingLine.h` | done (`bp_ai::{hng,racing_line}`); `ExtrapolateRouteForwards/Twisty` (player route extrapolation) and `GetForwardPortalIndex` not ported; HNG steering queries (`MoveTargetToLegalPosition`, `FindNearestSpaceForTarget`, `GetNearestEdges`) belong to the steering fan |
| 3 | Steering fan: fan geometry, centre/parallel/hard-no-go/edge/traffic contributors, bias table, accumulate, driving target, speed ratio | `RacingLine/BrnAISteeringFan*.cpp` | done except aggression contributors (`bp_ai::steering_fan`); `BrnAIAggression.*` (the aggression state machine) and the smash/drive-close/drift contributors are todo |
| 4 | Driver: PID steering, desired speed (hard shoulder / proximity / cornering / fan ratio), accelerator/brake/boost, behaviours (start line, cruising, quick/slow turn, crashing, post race), stuck detection, racing-line upkeep | `BrnAIDriver*.cpp`, `PID/` | done except drift state machine, aggression, forced speed (`bp_ai::driver`); `BrnAICar_Update.cpp` (car-side state: relative location, schedule offset, in-range) and `BrnAIModule_Drive.cpp` (the module loop) are host glue in phase 5/6 |
| 5 | Rivals as physics cars: `vehicle_sim` cars driven by the layer-4 controls instead of lane probes | host (`viewer::traffic`) | done; flipped or wedged cars are not recovered until phase 6 |
| 6 | Reset on track, buzz-by, events glue (`BrnAIModule_Events.cpp`, `BrnAIModule_ResetPump.cpp`, `ResetOnTrack/`) | `bp_ai::reset` + host | reset on track done (type 1: stuck sweep and wreck recovery); buzz-by, other reset types, `AvoidObstacles`, events glue todo |

## Phase 1 notes

- `Compute` goal test is `node.section == end_section`, where a node's `section` is the section the
  portal belongs to. The arrival portal is skipped by exact (x, z) equality, so the goal section
  needs a second portal for the search to finish (true in the shipped data; the unit strips test
  an interior goal).
- Retail runs one `Compute` pass per frame (twelve passes, growing budget); `router::find_route`
  runs them back to back.
- When the pool refuses a node (`PARTIAL`) the pass ends. The decomp's `goto next_iteration`
  label sits at the end of the while body; the port stops the pass instead of looping on.
- `FindNearestAISection` is the nearest middle among sections without flag 0x01/0x40; the port
  uses a cell-ring search over those middles (same answer, not the retail 100x100 grid).
- Host values (not retail): rank blend 0.5, in-range 250 m, player top speed 150 mph x 1.1,
  node-reached radius 20 m, unknown speed class 2.

## Phase 2 notes

- The AI.DAT parser (`bp_events::data::streets`) now also reads portal boundary lines (line 0 is the
  portal edge the hard no-go map and racing line use) and each section's no-go lines.
- Map orientation: "current" corners are the section's target (exit) portal, "previous" the
  entrance; interp Y runs entrance 0 -> exit 1. `FindMaximalEdges(1.0)` reads row 7, i.e. 7/8 of the
  way along, as retail does.
- The racing line is initialised ahead of the cache window as retail does: `initialise(route,
  node - 2, car)` fills sections behind the first node by walking the road backwards from the car's
  section.
- Host wiring so far is diagnostic: each rival's plan builds a racing line over its AI route and
  logs the point 20 m ahead (`RUST_LOG=viewer=debug`). Steering does not use it until phases 3-5.

## Phase 3 notes

- The fan reads the racing line (`centre_line_ahead` is the per-driver 0.985..0.9975 draw of
  `AIDriver::Prepare`), the hard no-go maps of the cached sections, and a list of nearby vehicles
  (ground plane, within 80 m; the host builds it from the other cars plus the player).
- Race bias row: centre +20, avoid-HNG +50, exit-HNG -300, traffic -100, oncoming -400, edges -200,
  parallel -200. The other nine bias modes' rows are in `bias()`; their aggression-only columns
  stay inert until the aggression contributors are ported.
- A flat fan resolves to ray 0 (retail behaviour); the cumulative score is eased halfway toward
  each pass, so the fan needs a few ticks to settle after `prepare`.
- Host wiring is diagnostic: each rival steps its fan on the log tick only
  (`RUST_LOG=viewer=debug`: "steering fan target"). Phase 4/5 will run it every tick.

## Phase 4 notes

- `AiDriver::update` is one retail `AIDriver::Update`: centre line, fan bias mode (Race / RaceDangerous /
  SlamRivals from the balancer's schedule offset and the rival's position vs the player),
  racing-line re-initialisation two nodes behind the car, behaviour update, four hard no-go slices,
  fan weightings, controls.
- Steering sign is retail's: positive when the fan target is counter-clockwise from the heading in
  (x, z). With x right and z forward a target to the car's right gives a negative angle; phase 5
  maps it to the sim's steer axis and checks the car turns toward the target.
- Desired speed in the host comes from the balancer (`AICar::GetDesiredSpeed`); the driver then
  applies hard-shoulder / proximity / cornering caps and the fan's speed ratio.
- Host wiring: every rival with an AI-section route runs its driver each tick and logs the
  controls (`RUST_LOG=viewer=debug`, "driver"). They are not applied: rivals still ride their
  traffic lane, and a lane that leaves the AI route (rival 2 in the junction 481033 smoke test)
  shows up as full steering lock and heavy braking. Phase 5 replaces the lane ride.
- Not ported: drift (needs the car's drift state), aggression (state machine + smash/drive-close
  contributors + speed matching), the player-car arms of the driver.

## Phase 5 notes

- A rival whose AI route and driver exist gets a `vehicle_sim::car::Car` built by the player's
  `faithful_car` from the rival vehicle's own handling and wheel data (`rival_car`), placed at the
  traffic actor's pose and speed. The accelerator, brake, hand brake and boost go straight to
  `Car.controls`; the car is stepped against the same collision world as the player.
- Steering sign (measured, `SIGNPROBE` during bring-up): a positive sim steer lowers
  `cross(heading, target)` in (x, z), which is what retail's positive angle asks for, so the driver's
  steering is passed through unchanged. Negating it gave positive feedback (full lock away from the target).
- The actor keeps its traffic probe as a shadow (its matrix and velocity follow the car) so the lane
  avoidance, audio and contact code that read it keep working; the lane step is skipped.
- Walls and kerbs: the rigid-body corner sweeps (`reconcile_physical`) run on the car's body with a box
  lifted 0.25 m off the road. Player and traffic contacts still promote the actor to a temporary body;
  the next tick keeps its linear and angular velocity and hands it back to the car. A crash
  (`a.crashing`) retires the car and the rigid-body wreck path takes over.
- Driven rivals are exempt from hull culling (their probe's lane is stale) and are removed, not
  returned to traffic, when the event releases them. A driven car whose route is lost brakes after 2 s.
- A rival whose vehicle has no wheel model file (slot 4 in junction 481033: `WHE_12216650`) logs a
  warning and keeps riding its lane.
- Verified in `--event-test --event 481033` with `BP_EVENT_TEST_HOLD_TICKS=3000` (new knob: race this many
  ticks before the first gate teleport): four rivals reach 40-50 m/s over the AI routes, through corners, to node 51 of 88 in 46 s.
- Known gaps: a flipped or wedged rival (rival 1 at clock 10 s) stays put because the driver releases the
  pedals in the air; it needs reset-on-track (phase 6). Rival models are the traffic vehicles' own
  handling, not retail race cars. Reverse for the turn-around behaviours has not been checked.

## Phase 6 notes (reset on track)

- `bp_ai::reset` ports `UpdateResetOnTrackSectionUsingRoute` / `...UsingCurrentSection` (no section reset pairs: the
  AI.DAT parser does not read them), `ComputeNearestPositionInSegment`, `ComputeAISectionWidth` and
  `ComputeInitialCoordinatesStandard` (reset type 1: last good position projected onto the reset section's portal
  segment, 0.3 x width shift on flag 0x08 sections, refused beyond 200 m).
- Host: each driven rival refreshes its reset section and last good position while on the road. The stuck sweep
  (`AIModule::ProcessRequestInterface`: `IsStuck` after 5 s, not in the first 10 s of a race) resolves a standard reset
  at 120 mph and re-seats the physics car. A wrecked rival (`a.crashing`) lies as a rigid body for
  `WRECK_RESET_DELAY` (3 s, HOST VALUE) and is then reset at rest with fresh damage.
- The driver's `in_air` is now "no wheel on the road and still moving", so a car resting on its roof reaches the
  stuck timer instead of freezing the driver forever.
- Verified on junction 481033 (`BP_EVENT_TEST_HOLD_TICKS=3600`): a flipped rival is reset after its stuck time and
  drives on at 50 m/s; wrecked rivals are put back on the road.
- Not ported: the six player-relative placement strategies, `AvoidObstacles`, the recent-reset ring, the
  request queue/`Update` pump (the host resolves one request directly), the reset speed-type switch (20 cases keyed
  on the car's section), buzz-by, `BrnAIModule_Events.cpp`.
- Observed: rival 1 wrecks about every 15 s (walls at 40-55 m/s); the driving is not yet clean (traffic-vehicle
  handling, no aggression/braking tuning).
- HOST braking lookahead (not retail; `AI_BRAKING_DECELERATION` 7 m/s^2, `AI_BRAKE_LOOKAHEAD` 250 m): the balancer target is capped by the speed each upcoming route node allows, given what the car can shed before reaching it. Retail race cars out-brake these traffic-vehicle cars, and without it rivals hit corner walls at 40-47 m/s. On junction 481033 wrecks fell from five in a minute to two.

## Phase 6b notes (placement strategies, AvoidObstacles, buzz-by)

- `bp_ai::reset` also ports `AvoidObstacles` with `TestCarHNG`, `TestSectionHNG`, `LineTestSectionHNG`,
  `LineTestTrafficHNG` and `TestRecentResets` (`ResetManager`: 8-deep ring aged at 3 s, reset count, the
  2/4/6 m two-sided sweep and the `((count % 8) - 4) * 6` m fallback shove for non-standard types). The host runs
  every stuck and wreck reset through it. Traffic legs build each nearby car's footprint from its velocity (the
  host's nearby set has no heading), not retail's four stored HNG lines.
- `bp_ai::placement` ports `ExtrapolateRouteForwards`, `ScanBackwards/ForwardsAlongExtrapolatedRoute`,
  `GetRoadSideForStartingLine`, `DeterminePositionBetweenNodes`, `ConvertNodesToPositionAndDirection`,
  `EnsureAIIsDrivingSameDirectionAsPlayer`, `ResetNearRoutelessPlayer`, `ResetAwayFromPlayer`,
  `ResetFixedDistanceBehindPlayer(AtStartOfRace)`, `ResetFixedDistanceAheadOfPlayer`,
  `InterpolatePositionFromAngle`, `ScanForwardsAndAlongJunction`, `ResetAheadFromSideTurnings` and the
  `ComputeResetOnTrack` dispatch for types 2-7 (the random source is a caller closure).
- `bp_ai::buzz_by` ports `BuzzBy::{Update, ChooseAheadOrBehind, MaintainAheadOrBehind, IsPlayerBuzzable,
  BuzzOccured, IsPositionInNoBuzzZone}` with the seven no-buzz zones.
- NOT wired into the host: placement and buzz-by need AI cars in free roam, and the host's free-roam rivals are
  still traffic lane probes (physics cars need an AI route, which free roam does not give them). The grid
  (`ResetFixedDistanceBehindPlayerAtStartOfRace`) is also not used: grid slots come from the event's spawn points.
- Still not ported: aggression (`BrnAIAggression.cpp`, `BrnAIAggressiveness.cpp`, and the smash / drive-close
  steering-fan contributors), the drift state machine, `BrnAIModule_Events.cpp`, section reset pairs, the 20-case
  reset speed-type switch.

## Phase 3b/4b notes (aggression)

- `bp_ai::aggression` ports `AIAggression` (all 15 states, `FindTarget`, `DecideToAttack`, `StopAttacking`, the
  veer / contact timers, `GetSpeedMatchSpeed` / `CalcSpeedMatchSpeed`, the slow-overtake / slow-fallback passing speeds,
  `CanSlam`, `OutOfSpeedMatchRange`, `GetPositionNextToTarget`, `CurveToKeepLarge`) and `Aggressiveness`, with the
  `BrnAICar_Constants.h` tunables. The target is only ever the player in retail, so it is a flag here.
  `CalcSpeedMatchSpeed` takes (desired speed, dt): the decomp's parameter names are swapped by the PPC float-argument skip.
- `bp_ai::steering_fan` gains `IncludeSmashIntoPlayer`, `IncludeSmashIntoNearbyAI` (+ `FindNeabyAIInTraffic`) and
  `IncludeDriveCloseToPlayer`, called from `update_weightings` when the bias mode's column is non-zero.
- `bp_ai::driver`: `AiDriver::aggression` runs each tick from `DriverInput::aggression`; `CheckForSpeedMatch` forces
  the matched speed (floored at the decent speed) and `CheckForBoosting` has its forced-speed and spurt-forward arms.
- Host: `BP_AI_AGGRESSION=1` supplies the aggression inputs for race rivals. It is OFF by default: with it on, the
  rivals wreck far more on junction 481033 (stand-in proximity list = within 60 m, default aggressiveness 0.5, no contact
  flag, decent speed 0.55 x player top speed, traffic-vehicle handling).
- Still not ported: `IncludeDriftDirectionTracking` / `IncludeDriftLocationTracking` and the drift state machine,
  `BrnAIModule_Events.cpp`, `AIAggression::{UpdateTargetData, UpdateTargetPosition, UpdateSlam, BoostWouldLookGood,
  CheckForStayingAhead}` (declared in the header, not defined in the decomp).

## Drift notes

- `bp_ai::driver` ports the drift state machine (`DoDrivingBehaviour`'s four `EDriftState` arms, `EstimateNeedForDrifting`
  at over 30 mph and a line angle above 0.9 rad, `DetermineDriftSteeringAngle` against the racing line `max(1.1 x speed, 10)` m
  ahead, `StartDrift` = brake + full lock toward the turn + throttle, `AttemptToDriveAtDesiredSpeedInDrift` by the fan's
  speed ratio at 0.75, the exit when the angle falls under 4 degrees).
- `bp_ai::steering_fan` ports `IncludeDriftDirectionTracking` / `IncludeDriftLocationTracking` and the 40 m far-ahead
  point `CachePointAhead` caches for them. No bias row has a drift column, so retail never runs them; they are inert here too.
- `AiDriver::allow_drift` (default true in the library) gates `EstimateNeedForDrifting` and the car's own `is_drifting`
  flag. The host sets it from `BP_AI_DRIFT=1` and leaves it OFF: with it on, rivals brake and lock the steering at the first
  corner over 0.9 rad and wreck sooner (traffic-vehicle physics cars); with the car's slides counted as drifts but
  drifting not allowed, the driver ignored its desired speed and wrecked more still.
- Not ported: `BrnAIModule_Events.cpp`.

## Module events notes (`BrnAIModule_Events.cpp`)

- `bp_ai::module::AiModule` ports the module's event handling over the 35 global race cars (`CarSlot`):
  the management events (attach AI control -> out of range, activate race car -> in range with a driver slot,
  deactivate, detach, player taken over, set up an out-of-range car, add / remove a car from the mode) and the game
  actions (`OnModeStart` with the mode params, `OnRollingStart`, `OnModeStartRacing`, `OnModeFinished`,
  `OnRaceCarReachedFinish`, `OnModeEnd`, `OnPlayerTakedown`, `OnRaceCarReachedCheckpoint`), plus the `AICar`
  entry points they call (`OnModeStart` with the 0.1..0.6 / 0.2..1.0 aggression-by-rank lerp and the speed-match
  tuning, `OnModeStartRacing`, `OnReachedCheckpoint`). Retail asserts return `EventError` and leave state alone.
- The balancer is behind `BalanceEvents` (implemented for `bp_events::balance::RaceBalancer`), the route request
  manager's A* function and block sections are fields, drivers are slot indices.
- Behaviour names: retail STOP / DONUT / POST_RACE_WIN / POST_RACE_LOSE are the driver's `StartLine` / `Launch` /
  `PostRace` / `Finished`.
- Host: the player-takedown action now reaches the rubber band (`on_opponent_taken_down`) when the player's contact
  wrecks a rival; checkpoints already did. The rest of the module (the car array, `AiModule` itself) is not driving
  the host: `traffic.rs` still creates rivals directly from the event's spawn requests.
- Not ported: `HandleGameActions`' queue plumbing, `UpdateOutOfRangeData`'s section lookup, the debug witnesses.

## Rival cars and grid spawn (why rivals crashed)

- Found by logging a rival's state before each wreck: rivals were spawned on the *nearest traffic lane within 30 m* of
  their grid slot, up to ~16 m off the racing line and not necessarily facing the slot's heading, so they ran along the
  wrong side of the road into barriers (one later hit a physics blow-up, 174 m/s, after losing the line). They now start
  on the slot's own position and heading.
- Rival cars are the retail ones: `ProgressionData` +0x48 `CarOpponentSet` (144 bytes: 8 x {car id, personality}, player
  car id, rank, count) is parsed into `Catalog::car_opponent_sets`; `bp_events::modes::race::car_opponent_set` is
  `FindCarOpponentSet` (exact rank, else the nearest lower one; HOST VALUE: the player's rank is not tracked, so the
  highest rank's set is used) and each `OpponentSpawn` carries its car id. For the player's default car on junction
  481033 the rivals are PASBCC01, PEUSR01, PUSBC01, PEUSC03 and PEUSC02.
- `viewer::traffic::race_template` builds a template for a car with no traffic stub: part list from `vehicle_parts`
  (body then four wheels), collision box from the deformation spec's handling body dimensions, mass from handling.
  Its shadow lane probe borrows a traffic template's lane geometry. If a car cannot load, the spawn falls back to a
  traffic car and logs why.
- `wheel_info` tries both wheel file spellings (`WHE_50220650` keeps the design's leading zero, `WHE_6220650` drops it)
  and, when the install has no file (the 12-spoke wheel of PEUSR01), a same-size substitute with a warning.
- Why wrecks remained with traffic cars: AI.DAT has 6,352 of 7,525 sections in speed class 2 (a 27-71 m/s band), so the
  balancer asks for ~110 mph almost everywhere; retail relies on race-car grip and brakes to take corners at that speed.
- Result on junction 481033 (60 s): wrecks 5+ -> 2 with the real cars on their grid slots.

## Wreck timing (2026-10-07)
A wrecked rival no longer uses the invented 3 s reset delay: it runs the crash module's clock (`vehicle_sim::crash_state::CrashClock`, `AI_CRASH_TIME` 4.5 s, put back by a second up to ten times while the wreck still moves faster than 6.5 mph or spins faster than 1.5 rad/s) and is reset on the road when the clock ends. The takedown camera slows the whole simulation (`Car::sim_scale`) for the victim. `InstantTakedown` (`BrnVehicleManager_InstantTakedown.cpp`) and the 13 `ETakedownType`s are not ported.

## Driving failures traced with `BP_AI_TICKLOG` (2026-10-09)
`BP_AI_TICKLOG=1` prints one stderr line per driven rival per tick (pose, speed, desired and balancer speed, controls, fan best ray, behaviour, drift state and angle, braking angle, whether the racing line reaches 74 m ahead, the line cache window and the car's section in it). Three host bugs found on junction 481033:
- **Route node never advanced.** The host moved a rival's next AI route node on only within 20 m (`AI_NODE_REACHED`). A rival that passed a node wider than that stayed on it; its racing-line cache (16 sections) stopped moving, the car drove off the end of the cached line (section 32767), the fan aimed straight ahead and the car hit the wall where the road turned. Ported `AICar::MoveToSectionOnRoute` (BrnAICar_Update.cpp:485): the next node is the one, from 4 behind to 32 ahead, whose section is the car's best section; the radius stays as the fallback. Fast ticks with no line 74 m ahead: 556 -> 38.
- **Wedged rival never reset.** A car stopped nose-first while facing along its route loops CRUISING -> SLOW_TURN -> CRUISING every 2 s: `DoSlowTurnBehaviour` sees it facing the route and zeroes `mfStuckTime`, so `IsStuck` (5 s) never fires. Retail does the same (decomp agrees); one rival sat at 0 m/s on full throttle for the last 25 s of the race. HOST watchdog: under 10 mph for 8 s (not in the first 10 s) requests the standard stuck reset.
- **Accidental drift held full throttle into corners.** Brake over 0.1 with steering over 0.1 starts a car drift (`check_for_entering_drift`, retail). Passed to the driver as `is_drifting`, that put it in `Drifting`, whose `AttemptToDriveAtDesiredSpeedInDrift` floors the throttle while the fan's speed ratio is >= 0.75 until the line ahead is within 4 degrees, i.e. through the corner it was braking for (49 m/s, wants 31, accelerator 1.0). The host now reports the car's drift only once the driver itself has left `NormalDriving` (`StartDrift`).

Looked at and left as retail:
- `IncludeCentreLineTracking`'s negated row (+20 bias penalises the rays aimed at the racing line). Flipping it was tried: no fewer wrecks, more edge-ray picks. The `fneg` at 0x82786D8C has not been checked against the console bytes.
- `UpdateBrakingAnticipationData`'s no-line fallback reads `position.y`/`useful.y` (height), as the decomp does; it gives a ~2.8 rad braking angle and a 75 % speed cap. Rare once the node advance is fixed.
- The pedal controller only brakes 20 mph over its target. A host "brake curve" (ask for a lower target so the controller brakes on the host braking curve) was tried and dropped: no measurable change in wrecks.
- Remaining wrecks are mostly contacts: oncoming traffic passed at the fan's allowed 4 m (`SLOW_PASSING_SPACE`) that then moves toward the rival at a 50 m/s closing speed, and rival-vs-rival contact in the opening pack.

## Wrecks sinking through the map (2026-10-09)
Rivals and crashed traffic meet the world through the host's `reconcile_physical` (`viewer::traffic`), not the player's sensor contacts. It had two holes:
- A corner only cast a travel ray when it moved over 0.1 m in a tick, and its 0.1 m contact sphere takes the triangle normal facing the sphere centre. A slow corner that slipped past the road therefore got the normal of the road's far side and was pushed further in; the wreck then fell through. Unit test: a corner starting 0.35 m in ended 1.10 m in. Now a ray from the box centre to each corner pushes a buried corner back out, the centre's own travel is swept at any speed, and contact normals are turned to face the box centre.
- A wrecked or flipped rival physics car kept the lifted driving box (+-0.34 m about the centre of mass), so a car on its roof sat 0.8-1.6 m inside the road. It now uses the template box (`collision_offset` above the car origin, 0.15 m kept clear of the road) while crashing or with its up axis under 0.5.
`BP_PHASE_LOG=1` prints any rival or traffic box with a corner over 0.2 m behind geometry, or with no surface 6 m under its centre but one 4 m above. Before: 216 and 1,273 flagged ticks on junctions 481033 and 481048; after: none. The wedged rival on 480999 whose speed climbed to +-200 m/s while it stayed put was the same bug and is gone.
