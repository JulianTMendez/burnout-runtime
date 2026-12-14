# Gameplay Parity Audit — Burnout Paradise Rust Runtime

Date: 2026-10-08 · Scope: offline gameplay systems only (not rendering) · Mode: audit only, no code changed.

- Rust: `D:/burnout-runtime` (paths below are relative to `crates/` unless stated)
- C++ reference: `D:/recomp/b5-decomp/src` (paths below are relative to it)
- Method: seven parallel read-only audit agents (vehicle, collisions/takedowns, events, world, AI, presentation, discovery) plus lead verification. Every cross-agent contradiction was resolved by reading the source; resolutions are listed in §H. Line numbers are accurate to within a few lines; symbol names are exact.

Evidence levels used throughout:

| Tag | Meaning |
|---|---|
| **RT** | Verified at runtime in this audit (headless run of the release `bp-viewer`) |
| **UT** | Covered by a unit/integration test that passed in this audit |
| **ST** | Static source trace only (caller and consumer found in the playable loop) |
| **UV** | Unverified — the original behaviour or the live wiring could not be established |

## Progress since the audit

**2026-10-08: E7 typed takedown dispatch is done** (UT + RT smoke).
- `bp_runtime::World` now runs the ported C++ pipeline. It does DetectInstantTakedown (`tag_instant_takedown`), then DetectStandardTakedown, which arms the aggressor after the causal tracker attributes the crash. ProcessQueuedTakedowns then confirms on `next_tick`: 0.1 s offline, the aggressor still active, not crashing and above 50 mph. ProcessTakedownEvent (`dispatch_takedown`) handles chain and multiple counters, DOUBLE in a mode, revenge debt and the takedown-camera gate.
- In free burn, a takedown emits the new `Event::RivalShutdown`. No progression consumer exists yet (E6).
- `TakedownCredit::dispatch` carries the kind, chain, multiple, camera and shutdown fields. Untyped credits remain only for race cars with no slot.
- Mode flags (`KU_FLAG_DISABLE_ALL_TDS`, `ENFORCE_SOFT_TAKEDOWNS`, `ALLOW_REVENGE_TAKEDOWNS`) flow from the event host through `World::set_mode_flags`.
- Traffic classes feed INTO_CAR, INTO_VAN and INTO_BUS.
- The viewer gates the takedown camera on the dispatch, and picks the revenge style from the REVENGE type.
- The HUD shows the per-type and chain messages from `ConstructTakedownMessage`.
- Behaviour change: the reward now arrives 0.1 s after the crash, and a takedown made at 50 mph or less is discarded, as on the console.
- Still open in this area: grinding (E27), rival elimination (E8), the free-burn shutdown consumer (E6).

**2026-10-08, phase 2: five parallel items done** (UT; RT where noted).
- **E8, rival elimination: N/A offline (audit corrected).** `ScoringSystem::SetPlayerEliminated` is called only from `ModeManager::HandleOnlineTeamTakedowns` (online Road Rage; BrnModeManager_UpdateMode.cpp:1095). The offline counterpart is the free-burn `ShutdownFinished` → `RemoveRaceCar`, now wired: the viewer removes a shut-down rival when the takedown cam ends (`traffic::Preview::remove_race_car`).
- **E27, grinding takedowns.** Ported `CheckForGrindingAndRubbing` (BrnVehicleManager_ImpactHelpers.cpp:139-180: exactly one car on a wall, both at 4 m/s or more) plus both grind arms (1.0 s player, 2.0 s rival) into `viewer/src/traffic.rs`. A committed grind goes through `tag_instant_takedown(Grinding)`. Rivals still on traffic lanes (no physics car) cannot be ground.
- **E18, airborne attitude.** `UpdateInAirBehaviour` (VehiclePhysics.cpp:2212+) is ported into `vehicle_sim/src/car.rs`: the take-off pitch/roll damp with the roll ramp and the roll-limit clamp, the landing assist, the roll-limit bleed, and the climb/dive restoring torque. The barrel-roll gate is 0.25. `RollLimitOnTakeOff` now comes from the base record. Not ported: the pending torque/impulse bleed of the dive branch (needs body accessors).
- **E17, surface grip.** `SURFACELIST.BIN` (20 surfaces) is decoded (`bp_vehicle::surface_physics`), with formulas in `vehicle_sim::surface`. The viewer sets per-wheel grip from the collision surface under each wheel, and the surface drag when every wheel has traction. Retail data: grip 1.0 on every surface except id 11 (0.5); roughness and drag are 0 everywhere. Roughness (road noise) is not consumed. See `research/vehicle/surface_grip.md`.
- **E16, crash reset (RT verified).** The player's crash exit now does the original's STANDARD reset (type 1) at 50 mph (`KF_RESET_ON_TRACK_SPEED`, CrashExit.cpp:571-576) onto the AI section pair the car was last on. The section under the car is taken from the ground collision tag (`TagAISectionIndex` = group tag & 0x7FFF, the low half of the Rust props word), as the console does. Placement skips non-road geometry (tag 0x7FFF). The drive-trail rule at rest is the fallback. In a headless drive, two head-on crashes (106 and 121 mph) were reset onto sections 3088 and 3078, on the road surface at 50 mph. The first version had landed the car on a deck above the road; fixed.

**2026-10-08, phase 3: vehicle and collision follow-ups** (UT; RT smoke where noted; 874 workspace tests pass).
- **Boost types and chains.** Per-car strategy: Danger B2 (chains, hidden bank, chain bonus, drift drop-off), Aggression B3 (level bar 1..3, takedown/billboard raise it, taken-down lowers it), Stunt B5. Each is tuned from its own `boostparamsasset` (576005 / 576011 / 576013), and the bar is sized by the car's boost stats (`vehicle_sim::boost_meter`, `bp_vehicle::car_boost`, viewer `load_car_boost_meter`).
  - Retail PC finding: the car-type byte is NOT at the decomp's X360 +0xE8 (0 for all 450 cars). It is the low nibble of +0xFC: identical across liveries, bikes read 0x13, traffic reads 0.
  - RT: the CARBB1GT loads as Aggression, level 3, and a burnout chain fired in a headless drive.
- **Airborne.** The dive branch now also bleeds the pending torque and angular impulse. UpdateInAirBehaviour is complete.
- **Drift stunt.** CheckForDrift is ported (`StuntDetector::update_with_drift`, wired in the viewer). Retail pays no boost for drift completions (UpdateStuntBoost pays bits 1/2/4/8 only); the masks feed scoring.
- **Crash parameters.** The fallback/legacy car uses the real collision CrashSpeed (90 mph for CARBB1GT), restitution 0 and friction 0.4. The faithful car's world thresholds 40.5 / 50 m/s were confirmed as VehicleManager constants (BrnVehicleManager_Construct.cpp:339-340).
- **Showtime start gate.** The C++ order is ported: progression term (4 medals or a ruled road), 2 s post-mode lockout, then hold. A fresh profile cannot start Showtime, as on the console (there is no career save yet).
- **Oncoming and tailgate.** Verified as continuous earning through the meter (already wired). Near-miss gates verified against the traffic module. Tailgating no longer drops out while crashing.
- **Rival reset.** Wreck reset: type 1 at 50 mph, or type 3 behind the player at -50 m under the Road Rage flag. Stuck reset uses 120 mph. Both run AvoidObstacles against the player and rivals within 80 m, with a GetResetCoords ring as the failure fallback (`bp_ai::placement::resolve`, traffic.rs).
- **Contact ladder.** One ordered car-vs-car ladder: pair rungs (incl. network pile-on fix and Option-equality player checks) → 50 mph energy gate → geometric rungs → slam/trading paint (new) → stationary (online only). It runs for player-vs-rival and rival-vs-rival contacts. Traffic contact was verified line by line. See `research/vehicle/contact_ladder.md`.

**2026-10-08, phase 4: constants, attribution, presentation checks** (896 workspace tests pass; RT smoke).
- **Engine/gearbox/brakes/steering.** Engine::Update, UpdateBrakesAndGetBrakingFactor and the engine-force paths were verified stage by stage. Fallback defaults are now the console Construct values (VehicleAttribs.cpp; e.g. max RPM 8000, torque 370, differential 4.11, full brake 1.5 s, pitch damp 0.7). Steering now runs the console pad path (UpdateSteering 9100-9265: speed blend, max-lock memory, pow 0.1 fall-off, exp rate-limited integrator, StraightReactionBias) from the car's steering record, replacing the flat rate of 5. RT: wheel lock falls with speed.
- **Drift.** Formulas were verified against UpdateDriftState / UpdateDriftScale / UpdateDrift. Fixed: the side force uses the pre-step drift scale (:4148/:4191). Only 4 drift words are unnamed and none is read by the shipped code. Inertia is already real (DrivingMass + body box, as SwitchAttribs computes).
- **Damage and handling.** The console has no damage input to steering, torque, top speed or grip. Ported: a wheel being twisted off is held at zero spin (Wheel::Twist sets mu8State 1, which aliases the eWheelInertiaTypeLocked test in UpdateVelocity / ApplyFrictionReaction). Reset clears steering and twist state. See research/vehicle/damage_handling.md.
- **Convoy.** CheckForConvoy is ported and wired. It is inert offline: the console only links PLAYER/NETWORK drivers and pays no boost for it.
- **Road debris.** Console pools of 50 parts and 20 wheels refuse when full; nothing expires by time. A standard (type 1) reset clears them (ResetDeformation).
- **Takedown attribution.** This now follows the console's own fields. Last contact is written only for player pairs, with no magnitude floor, from the non-rear half, and only when the striker is not being shunted by the victim (BrnVehicleManager.cpp:560-573). Last attacker comes from AddSlam/AddShunt with their gates, and IsBeingAttacked uses 2 s / 4 s. The host's impulse floors and traffic/opponent relay chains are gone; the console has none.
- **Crash replay camera.** Five fixes: the crash lasts while the car crashes (the 6 s window only stops cuts), the low-energy hold, per-frame shot stamping, the hard stop tries only shots A then B, and the ultra slow-mo counter counts only allocated hard stops. Not ported: the normal-crash ImpactSlomoController.
- **Showtime bus scores.** All 24 table rows and the CgsIDs are verified against K_VEHICLE_SCORE_LOOKUP_TABLE and the retail B5TRAFFIC.BNDL.

**2026-10-08, phase 5: remaining vehicle and camera partials** (947 workspace tests pass; RT smoke: event test, impact reset, drive, 10 s parked).
- **Freezing and reverse.** UpdateFreezing (VehiclePhysics.cpp:6761) is ported (`vehicle_sim/src/freezing.rs`) and runs first in the step, as at :9564. The standing-still and cool-down timers, keep-awake inputs, boost/showtime wake and force-frozen are included. Frozen runs the engine only (:9612-9622). Reverse engages after 0.25 s standing still or when rolling back faster than 0.2 mph (:6920). RT: a parked car settles in about 1 s and then holds exactly still. The viewer feeds the showtime flag; the start-line flag is not fed (the event layer freezes input instead).
- **Handbrake.** UpdateHandBrake (:3180) runs every step for every car: 0.1 input threshold, 0.275 s on-time release, release when drifting or stopped. Cars without drift parameters previously had no latch. The lock axle choice and drive split match. Deviation: the Rust handbrake input is digital.
- **Tyre friction.** UpdateVelocity, ApplyFrictionReaction, HandleWheelPairFriction and the grip curves were checked line by line. Fixed: the per-wheel enable now takes the crash test while crashing (:592-599); before, Rust always passed false.
- **Boost force.** UpdateBoost, the normal push and the kick were verified, and the unnamed lanes are named. Fixed: the wheelie limit uses the rear-left road contact normal (:2755) and also bleeds the pending torque and angular impulse (:2757-2769).
- **Landings.** Air stats, clean landing, hard-landing latch and StabiliseAfterHardLanding match. Added CheckForSuccessfulLanding (BrnStuntOffencesManager.cpp:499-545): it arms after 0.38 s with no wheels down and completes 1 s after touchdown. It pays no boost (UpdateStuntBoost pays bits 1/2/4/8 only).
- **Normal-crash slow motion.** ImpactSlomoController (BehaviourBystanderCamImpactControllers.cpp:109) is ported (`bp_camera/src/impact_slomo.rs`): over 30 mph, vertical velocity flipping downward, airborne (no ground or more than 1 m up), 2 s cool-down, so 0.2857 scale for 2 s with no ramp. It follows the ApplySlomoAndShake gates: suppressed in races and Road Rage (meEventType 0/3), on low-energy crashes, and by a non-normal hard stop. It reaches the sim even with no crash picture up. ImpactShakeController is not ported.
- **Takedown camera selection.** There is no vehicle-type check: ArbStateTakedown::Prepare (BrnArbStateTakedown.cpp:1422-1466) picks ICE for a shutdown, the shutdown player for revenge, else B3 classic. Fixed in the viewer: a free-burn rival shutdown now plays the ICE shot (it played classic), and Pursuit takedowns last 1.425 s (they used the no-mode 1.9 s). Ported as `bp_camera::takedown::selection`.

**2026-10-08, phase 6: AI opponents and cameras/HUD** (1068 workspace tests pass; RT smoke: event test, impact reset, 20k-tick drive).
- **Aggression (on by default).** BrnAIAggression's state machine was audited against the Rust; one fix (OutOfRange aheadness uses the player's facing). Race rivals now run it by default with OnModeStart's levels (lerp 0.1..0.6 on rank, others 0.7) and the C++ proximity index. `BP_AI_AGGRESSION=0` restores the old behaviour.
- **Road Rage attack.** SetRoadRageMadness (level = madness × 0.6) and CalcRoadRageSpeed are ported; the mode's OpponentMadness now reaches the rivals, which chase and speed-match the player. Road Rage rivals still lane-steer (the mode sends no AI route).
- **Marked Man.** SurvivorMode (BrnSurvivor.cpp) is a real mode: 2..4 attackers by rank, the 5 s ramp (reset by a crash or the paint shop), the near-finish boost, the wreck allowance and the exit ladder. The 15 catalog events can now start.
- **Free-roam rivals.** UpdateRivals / AddRivalToWorld / SetupRoamingSections are ported as pure logic (`bp_ai::rivals`). Not wired: it needs the career medal count (no save).
- **Navigation.** A*, racing line/HNG, steering fan and PID verified. Fixes: A* keeps running on pool exhaustion; two racing-line cache guards; drift steering uses the drift PID {2,0,1} and the useful direction; the start-line forced-speed latch.
- **Reset, module, buzz-by, drift.** Placer strategies verified (IsActive gate, failed-request count). AiModule game actions ported (not yet the live path). BuzzBy wired into the race loop. AI drift is on by default (retail has no gate; `BP_AI_DRIFT=0` turns it off).
- **Cameras.** Bumper camera ported (BrnBehaviourGameplayBumper.cpp) with the C tap/hold cycle (UpdateCameraCycleControl); its record is a placeholder until the car's camerabumperbehaviour loads. ImpactShakeController ported (not yet applied to the crash pose). Not in the C++: chase near/far variants, a results camera, a super-jump camera. Not ported: takedown DriveBy and DestructionPath.
- **HUD.** Race panel NEXT distance with the 1-mile flash and bar (BrnEventInfo.cpp); takedown captions no longer show a fake "+1000"; results page timeline (BrnOfflineInstantResults.cpp); boost gauge fire, flame, chunk gain and shatter (BrnBoostBarRenderer.cpp). Not in the C++: a speedometer. Partial: the Road Rage damage-critical banner (logic only).
- **SatNav.** Minimap (BrnSatNavComponent / BrnMapUtils: 375..630 view band by speed, north-up, route and rival markers) and the destination compass (BrnCompassComponent) are drawn. The map texture (GUI 199/201) is not loaded; the route is the AI race route.
- **Input.** Gamepad (gilrs, desktop only): the console pad mapping with the PC RESET override, the dead-zone curves, steering summed and actions max-merged with the keyboard (InputPads::FillRawData). Rumble from bp_runtime's haptics through the BrnRumbleManager jolt queue and envelopes. Keyboard rebinding from `bindings.json`.
- **Audio.** Takedown HUD stings from the presentation table (ConstructTakedownMessage → BrnHUDEffect: round robin, 0.5 s retrigger, choke groups), the wreck stream (Crash00..14), and event start/end stings by mode and placing (BrnMusicEffect). Not done: countdown beeps (sampletags index unrecovered), announcer VO, multiple-takedown and checkpoint stings.
- **HUD fixes.** The HUD quad cap is 8192 (text is a quad per glyph cell); the Android default no longer hides the HUD after 10 s.

---

## A. Executive summary

**Short answer.** The Rust build has a real, connected free-roam driving loop and a working event framework. Driving, world crashes, traffic, takedown credit, boost earning, props and collectibles, gas/repair/paint, and four of the five offline event types are wired into the player loop. What is missing is almost everything that turns this into a *game* rather than a sandbox: there is **no career save**, **no car acquisition chain** (event win → rival car roams free → take it down → junkyard → pick it), **no Marked Man**, **no rival aggression** (Road Rage rivals never attack), **no navigation HUD**, **no traffic lights**, **no gamepad**, and **no game shell** (everything runs behind `--world --drop-car`).

**Estimated overall gameplay coverage: ~44% (estimate, ±10%).** Weighted from a 145-item inventory (§B). Verified-complete coverage (tests passed or runtime) is lower, about 17%. The career layer is the outlier, at about 15%.

### Implemented and connected (ST, many UT)
- Faithful car model: engine/gearbox, brakes, steering, handbrake, drift state machine, per-car tyre curves, suspension, crash state (`vehicle_sim/src/car.rs`, `drift.rs`, `suspension.rs`, `crash_state.rs`).
- Boost bar with retail rates; takedown, near-miss, traffic-check, slam and stunt earnings flow `bp_runtime::World` → `apply_boost_actions` → `BoostMeter` every tick (`bp_runtime/src/lib.rs:666`, called at `viewer/src/lib.rs:1785`). `docs/STATUS.md:49` saying these are "not done" is stale.
- Causal takedown credit, takedown camera, crash replay camera with slow motion, player wreck/reset, rival wreck/reset.
- Live traffic with fuzzy-logic following and junction routing; player-vs-traffic dynamic contacts (**RT**).
- Breakable props, smashes, billboards, super jumps, persistent collectible profile; gas refill, in-place repair, paint cycle.
- Event framework: start triggers, countdown, checkpoints, finish, abort/restart/results for Race, Road Rage, Stunt Run, Burning Route; Showtime; Road Rules time logic (**RT** lifecycle, 60+ UT).
- Race rivals driven by `bp_ai` A* routes, racing line, steering fan, PID driver and the rubber band (`viewer/src/traffic.rs:1077-1105`).

### Partially implemented
Surface-independent tyre grip, reset placement (host rule, not PlaceOnTrack), airborne attitude, untyped takedowns, Showtime start gates, Road Rage (no attack AI), Stunt Run (rank fixed at 0), Burning Route (no reward), HUD (text quads, no nav), repair (no progression side-effects).

### Disconnected (code exists, not in the playable loop)
| Code | Where | Evidence |
|---|---|---|
| C++-ported takedown confirm/dispatch pipeline (`tick_pending`, `process_takedown`, `resolve_instant`, `classify_standard`, `step_grind_arm`) | `vehicle_sim/src/takedown.rs:1130-1400` | only test callers (lead grep) |
| Rival elimination `ScoringSystem::eliminate` | `bp_events/src/scoring.rs:176` | no production caller |
| Burning Route `reward_car` | `bp_events/src/modes/burning_route.rs:65` | only `tests/race.rs:242` |
| `RoadRulesHud` | `bp_events/src/road_rules.rs:93-120` | never read by the viewer |
| `bp_ai::module::AiModule`, `buzz_by`, `placement::Placer` | `bp_ai/src/module.rs`, `buzz_by.rs`, `placement.rs` | only tests / `balance.rs` test |
| Rival aggression and AI drift | `viewer/src/traffic.rs:331-343` | gated behind `BP_AI_AGGRESSION` / `BP_AI_DRIFT` env vars |
| Haptics `drain_haptics` | `bp_runtime/src/lib.rs:882` | no consumer outside `bp_runtime` |
| `aftertouch_out` | `vehicle_sim/src/car.rs:184,775` | written, never read |
| Game mode flags (rival wrap-around, reset-behind-player, persistent damage) | `viewer/src/events.rs:440-445` | "recorded; not acted on" (**RT** log line) |

### Completely absent
Career profile persistence, licence rank from medals, car ownership/unlocks, junkyard car select (log only), free-burn rival shutdown → `OnPursuitWon` → rival car unlock, Marked Man (`mode::create` → `None`), traffic lights, surface grip, navigation/SatNav/minimap, speedometer, damage HUD, gamepad and rebinding, front end/pause, training tips, mugshots, replays (recording), completion %.

### Major gameplay blockers (P0)
1. No career persistence — every win, medal, rank and record resets on restart.
2. No car acquisition loop (ownership, rival release + shutdown, junkyard).
3. Marked Man missing — 15 offline events show "EVENT AVAILABLE" then silently fail to start (`bp_events/src/manager.rs:414` swallows the error), and Marked Man wins count toward rank (`catalog.rs:342`).
4. Road Rage rivals do not attack (`opponent_madness` is a no-op, `viewer/src/events.rs:116`; aggression is env-gated) — the mode plays as a takedown-only time trial.

### Runtime validation results
| Check | Result |
|---|---|
| `cargo test --workspace --no-fail-fast` | **787 passed, 0 failed, 4 ignored** (2 trace tests, 2 that need local game data). Includes `bp_events` lifecycle/race/road_rage/road_rules/showtime/stunt suites, `bp_runtime/tests/collision_gameplay.rs`, `viewer/tests/multi_vehicle.rs`. |
| `bp-viewer --world --drop-car --event-test` (release build, 2026-10-08 17:22) | **Pass.** Catalog loaded 120 events, 443 starts. Race at junction 481084: 7/7 rivals on the grid, A* route, rubber band on, FreeDrive → Countdown (3,2,1,GO) → InProgress → Outro → Results → FreeDrive, `first_win: true`. **Caveat:** the harness teleports the car to the single gate, so this proves the lifecycle, not that a driven race completes. Results also logged `0 opponents returned to traffic` because the rivals had already despawned after the ~6 km teleport — **UV** risk that event rivals are not protected from distance despawn. |
| `bp-viewer --world --drop-car --traffic-impact-test` | **Pass.** A 55 m/s impact into a parked car dented 2 traffic cars, crashed the player (65 mph), and reset the player on the road at the end of the crash clock. |
| Not runtime-verified | Driving an event start by hand; live takedown of a race rival; Road Rage credit from a live rival; collectibles in a live drive; service stations in a live drive; persistence across relaunch (the world profile only). |

### Overall current playability
- **Free roam:** playable and fun-shaped with the dev flags (keyboard only).
- **Events:** Race, Burning Route and Stunt Run are completable; Road Rage completes without real opposition; Marked Man cannot start.
- **Career:** absent — nothing carries between sessions except collectibles and paint.

---

## B. Feature coverage

### Method
Each in-scope offline feature is one inventory row. Weights: Complete = 1.0, Partial = 0.5, Disconnected / Stubbed / Incorrect = 0.25, Missing = 0, Unverified = 0.5, Not applicable = excluded. "Verified" counts only Complete rows whose tests passed or which ran at runtime in this audit. These are **coverage estimates, not completion measurements**: a Partial row can be 10% or 90% done. Treat each figure as ±10 points.

| Subsystem | Items | C | P | D/S/I | M | UV | Estimated coverage | Verified complete |
|---|---|---|---|---|---|---|---|---|
| Vehicle physics & driving | 20 | 3 | 15 | 0 | 2 | 0 | **53%** | 15% (UT) |
| Collisions, damage, takedowns | 21 | 2 | 14 | 3 | 2 | 0 | **46%** | 10% (UT) |
| Events & race systems | 21 | 5 | 9 | 5 | 2 | 0 | **51%** | 24% (RT + UT) |
| World gameplay & interactions | 19 | 3 | 13 | 1 | 2 | 0 | **51%** | 16% (UT) |
| AI opponents & rules | 18 | 4 | 6 | 6 | 2 | 0 | **47%** | 22% (RT + UT) |
| Cameras, HUD, feedback, input | 28 | 7 | 9 | 3 | 9 | 0 | **44%** | 25% (UT) |
| Career, progression, save, shell | 18 | 1 | 3 | 1 | 13 | 0 | **15%** | 6% (UT) |
| **Total** | **145** | 25 | 69 | 19 | 32 | 0 | **~44%** | ~17% |

The full inventory is the master table in §G; each row there carries its status. Rows marked NA, P3-only (online, Freeburn challenges) or unresolved-scope (Face Off, Eliminator, Traffic Attack) are excluded from the counts.

---

## C. Critical missing dependencies

These shared systems each block several mechanics. They should be built before their consumers.

| # | Missing shared system | Blocks | Reusable existing code |
|---|---|---|---|
| D1 | **Career profile store + persistence** (versioned save) | licence rank, car unlocks, Burning Route reward, junkyard, rival unlocks, road-rule records, Road Rules medal gate, Showtime progression gate, Stunt Run/Race rank inputs, drive-thru completion, training-tip seen-flags | `bp_events::results::Progression` (`results.rs:140-233`), serde/atomic-save pattern of `bp_runtime/src/interactions.rs:205-219` + `viewer/src/world_interactions.rs:327-355` |
| D2 | **Car roster, ownership and live vehicle swap** | junkyard, Burning Route reward, rival unlock, paint eligibility, rank-up cars | vehicle loading behind `--vehicle`, `VEHICLELIST.BUNDLE` reader (`world_interactions.rs:361-377`), `bp_vehicle` |
| D3 | **Typed takedown dispatch** (route live credits through the ported C++ pipeline) | takedown kinds in HUD/scoring, DOUBLE/REVENGE, grinding, rival elimination, **free-burn shutdown → OnPursuitWon**, takedown-cam gating | `vehicle_sim/src/takedown.rs` (`tick_pending`, `process_takedown`, `classify_standard`, already tested), `bp_runtime::World::record_crash` |
| D4 | **Rival aggression layer** (enable aggression by default and implement `opponent_madness`) | Road Rage attackers, Marked Man attackers, free-roam rival behaviour, AI takedowns of the player | `bp_ai/src/aggression.rs` (7 tests), `driver.rs:384-392,682-710`, `STYLE_MARKED_MAN` constants |
| D5 | **Free-roam rival population** (unlocked event cars roaming the city) | the car acquisition loop (D3 + D2) | `traffic.rs` opponent fleet / `--opponents` hosting, `bp_ai` driver |
| D6 | **Road-section reset / PlaceOnTrack** | player crash reset, AI stuck reset, event restart placement | `bp_ai/src/reset.rs` (`compute_initial_coordinates`), `bp_ai/src/placement.rs` (`Placer`, disconnected) |
| D7 | **Gamepad input layer** | analogue start gesture (0.35 s hold), rumble/haptics, aftertouch feel, controller play | `platform` crate, `viewer::events::map_input`, `bp_runtime::drain_haptics` |
| D8 | **Textured HUD widgets + route/nav data feed** | SatNav compass, minimap, Road Rules HUD, speedometer, damage indicator, results pages | `renderer::hud::HudQuad`, `viewer/src/hud.rs`, gate positions in `viewer/src/events.rs:250`, `bp_events` route |
| D9 | **Traffic-light runtime state** | traffic stopping at red, light smash/restore, junction realism | `bp_traffic/src/junctions.rs:120-231` (data), `lane.rs:115` `next_stop_line` (test-only), `avoidance.rs` `tl_np` input |
| D10 | **Game shell** (launch into game, pause, menus) | any non-developer playable loop; events currently need `--world --drop-car` | `viewer::run()` |
| D11 | **Surface response table** | surface-dependent grip/drag, off-road handling | collision surface ids (decoded, used for audio/skids at `viewer/src/lib.rs:779,1609,4637`) |

### Dependency graph (missing systems)

```mermaid
graph TD
  D1[D1 Career profile + save] --> RANK[Licence rank from medals]
  D1 --> UNLOCK[Car ownership/unlocks]
  D2[D2 Car roster + vehicle swap] --> UNLOCK
  UNLOCK --> JY[Junkyard car select]
  D2 --> JY
  UNLOCK --> BRR[Burning Route car reward]
  D3[D3 Typed takedown dispatch] --> ELIM[Rival elimination]
  D3 --> TDTYPES[Typed takedown HUD/score]
  D3 --> SHUT[Free-burn rival shutdown]
  D5[D5 Free-roam rival population] --> SHUT
  D4[D4 Rival aggression] --> RR[Road Rage attackers]
  D4 --> MM[Marked Man mode]
  D4 --> D5
  SHUT --> PW[OnPursuitWon: rival car unlock]
  PW --> UNLOCK
  BRR --> D5
  RANK --> GATES[Road Rules / Showtime / rank-scaled events]
  D1 --> RECS[Road rule records + discovery persistence]
  D6[D6 PlaceOnTrack reset] --> RESET[Faithful player + AI reset]
  D7[D7 Gamepad] --> HAPT[Rumble]
  D7 --> GEST[Analogue start gesture]
  D8[D8 Textured HUD + nav feed] --> NAV[SatNav / minimap / RR HUD]
  D9[D9 Traffic lights] --> TAI[Faithful traffic AI]
  D10[D10 Game shell] --> PLAY[Non-dev playable game]
  D1 --> PLAY
  MM --> RANK
```

---

## D. Recommended implementation order

The order favours integrating existing ported-but-disconnected code before writing new systems, and foundations before their consumers.

**Phase 0 — cheap corrections (days).** These remove misleading behaviour and stale claims.
1. Make failed event starts visible and hide the prompt for modes that cannot start (`bp_events/src/manager.rs:414`, `viewer/src/events.rs:570-585`).
2. Draw `RoadRulesHud` (already filled by `sync_hud`) through `EventHud` → `viewer/src/events.rs::append_hud`.
3. Wire `aftertouch_out`, `drain_haptics` (to a log/no-op sink until D7), and replace the constant "TAKEDOWN +1000" with the awarded value.
4. Fix stale docs: `docs/STATUS.md:49` (boost earnings are wired) and the comment/log at `viewer/src/events.rs:446-449` (block sections and the A* type *are* used by `traffic.rs:1088-1092`).

**Phase 1 — Career foundation (D1, D2).**
5. Career profile store: serialize `Progression` + road records + discovered events into a versioned save beside `world-profile.json`.
6. Car roster, ownership set, and runtime vehicle swap.
7. Licence rank from medal total and rank-up handling (`BrnProgressionManager_Medals.cpp:140,351-388`).
8. Junkyard car select on top of (6). Burning Route `reward_car` → ownership.

**Phase 2 — Opponent behaviour (D3, D4).**
9. Turn rival aggression on by default behind tuning; implement `HostSim::opponent_madness` → aggression style/speed.
10. Route live takedowns through `tick_pending`/`process_takedown`; carry `TakedownKind` in `TakedownCredit`; call `ScoringSystem::eliminate`.
11. Marked Man (`BrnSurvivor.cpp`) on the Road Rage structure, with attackers using `STYLE_MARKED_MAN`.

**Phase 3 — Car acquisition loop (D5).**
12. Free-roam release of unlocked rival cars, free-burn shutdown → `OnPursuitWon` → `DefeatRivalAndUnlockCar` → junkyard.

**Phase 4 — Playability presentation and input (D7, D8, D10).**
13. Gamepad + rumble; analogue start-gesture hold.
14. SatNav compass/next-turn, minimap, speedometer, damage indicator, results pages.
15. Game shell: boot into the game, pause, options, save/load entry.

**Phase 5 — World and physics fidelity (D6, D9, D11).**
16. Traffic lights; PlaceOnTrack reset; surface table; airborne attitude; typed takedown kinds in the HUD; Showtime/Stunt Run gates; drive-thru completion unlock; collectible trophy hooks.

**Phase 6 — Secondary.** Training tips/DJ Atomika, mugshots, developer challenges, replays, completion %, bumper camera, stingers.

---

## E. Actionable implementation backlog

Ordered by priority, then by dependency. "Verify" names the cheapest check that proves the item.

### P0

**E1. Career profile persistence** · Missing
- **Implement:** a versioned save of `Progression` (wins, rank wins, medals, best times/scores, completed/finished), road-rule records and discovered events. Load on start, save after each result.
- **C++:** `GameState/Progression/BrnProfile.h:237`, `BrnProfile_SaveImage.cpp:267,598`, `Gui/SaveLoad/BrnGuiSaveLoadProfile.h` (version at +0, manifest at +0x7070).
- **Rust:** new `bp_events/src/profile.rs` (pure data + serde); host save/load in `viewer/src/world_interactions.rs:327-355` style; `bp_events/src/manager.rs:110` exposes progression; add `Serialize` to `road_rules.rs:84,110`.
- **Depends on:** none.
- **Behaviour:** a won event stays won after relaunch; rank-scaled events use the stored rank.
- **Accept:** round-trip test equality; a corrupt or wrong-version file yields a fresh profile and a warning, never a panic; relaunch keeps `rank_wins`.
- **Verify:** `cargo test -p bp_events`; manual: win, quit, relaunch, check `--list-events` progression output.

**E2. Car roster, ownership and vehicle swap** · Missing
- **Implement:** an owned-car set with unlock reason (gift, rank-up, rival, trophy, special); a host operation that swaps the player's car at runtime (graphics, attribs, boost type, tyres).
- **C++:** `Progression/BrnProgressionManager_Unlocks.cpp:77,123,437`, `Medals.cpp:263` (`UnlockDefaultPlayerCars`), `BrnDerivedCars.h`.
- **Rust:** new `bp_events/src/unlocks.rs` (or inside `results.rs`); `viewer/src/lib.rs` DropCar construction (vehicle load currently at startup only).
- **Depends on:** E1.
- **Accept:** a duplicate unlock is a no-op; swapping keeps the world position; the new car's attribs drive the physics (a trace differs from the old car).
- **Verify:** unit test for the set; headless swap plus `--dump-vehicle` trace.

**E3. Marked Man (Survivor) mode + visible start failures** · Missing / Incorrect
- **Implement:** `modes/marked_man.rs` with attackers, a wreck budget, finish-at-landmark and an outro of 0; `mode::create(MarkedMan)` returns `Some`. Show the reason when any start fails.
- **C++:** `GameState/ModeManager/GameModes/BrnSurvivor.h/.cpp`; `BrnModeManager_Finish.cpp:320,527`; `BrnModeManager_CheckpointSetup.cpp`.
- **Rust:** `bp_events/src/mode.rs:177`, `modes/mod.rs`; reuse `road_rage.rs` structure, `race::track_cars`, `mode::calculate_max_player_wrecks`; `manager.rs:414`.
- **Depends on:** E5 for real attackers (the mode can land first with passive rivals).
- **Behaviour:** all 15 Marked Man junctions start; win = reach the finish, fail = wrecks exhausted.
- **Accept:** `bp_events/tests` win and fail loops; `--event <MM junction> --event-test` reaches Results.
- **Verify:** tests + headless event test.

**E4. Junkyard car select** · Stubbed
- **Implement:** replace the log at `viewer/src/world_interactions.rs:314-317` with a select-from-owned-cars state that calls E2's swap.
- **C++:** `GameState/CarSelect/BrnCarSelectManager.cpp:143,231,269,277`, `BrnCarSelectManager_CarChange.cpp`.
- **Depends on:** E1, E2, and a minimal menu (E14 or a temporary list).
- **Accept:** entering a junkyard in free burn opens the list; picking changes the car; the selection persists; never inside an event.

**E5. Rival aggression and Road Rage madness** · Disconnected / Stubbed
- **Implement:** enable `bp_ai` aggression for race-car rivals by default; implement `HostSim::opponent_madness` in `viewer/src/events.rs` to set aggression style and target speed on `traffic.rs` rivals.
- **C++:** `SharedClasses/AI/BrnAIAggression.cpp`, `BrnAISteeringFan_Aggression.cpp`; `GameModes/BrnRoadRageMode.cpp` (madness).
- **Rust:** `viewer/src/traffic.rs:331-343` (env gates), `bp_ai/src/aggression.rs`, `driver.rs:384-392,682-710`, `viewer/src/events.rs:116`.
- **Accept:** with no env vars, a fixed-seed Road Rage trace shows rivals entering attack states and making contact with the player; madness > 0 changes rival speed.
- **Verify:** traffic test with a scripted player; headless Road Rage run counting `VehicleCrash` events caused by rivals.

**E6. Free-burn rival release and shutdown → car unlock** · Missing
- **Implement:** after an event unlocks a car, spawn it as a roaming rival in free burn; when the player takes it down, run the free-burn branch of `process_takedown` → `OnPursuitWon` → `DefeatRivalAndUnlockCar` → owned car → junkyard.
- **C++:** `GameState/TakedownManager/BrnTakedownManager_Detect.cpp:728-750`; `Progression/BrnProgressionManager_Rivals.cpp:118,179-202`; `SharedClasses/Progression/BrnRival.h`.
- **Rust:** `vehicle_sim/src/takedown.rs:1333-1351` (`free_burn_shutdown` flag), `viewer/src/traffic.rs` (rival fleet), new rival state in the E1 profile.
- **Depends on:** E1, E2, E5, E7.
- **Accept:** a rival car appears in free burn after the triggering win; taking it down once unlocks it; the junkyard lists it.

### P1

**E7. Typed takedown dispatch** · Disconnected
- **Implement:** call `tick_pending` per rival each step (confirm window 0.1 s offline, 50 mph aggressor floor); dispatch through `process_takedown` (chain/multiple, DOUBLE, revenge debt); add `kind` to `TakedownCredit` (`takedown.rs:169`); gate the takedown camera to offline/non-soft (`Detect.cpp:663-670`).
- **C++:** `BrnTakedownManager_Detect.cpp:159-170,330-520,580-757`; `GameState/BrnTakedownType.h:11-28`.
- **Rust:** `vehicle_sim/src/takedown.rs`, `bp_runtime/src/lib.rs:609-640`, `viewer/src/traffic.rs:1559`, `viewer/src/hud.rs:107`.
- **Accept:** a slow aggressor in the window gives no credit; a T-bone credits `TBone`; two takedowns in a mode give DOUBLE; existing `takedown.rs` tests remain green.

**E8. Rival elimination** · Disconnected — call `ScoringSystem::eliminate` (`bp_events/src/scoring.rs:176`) from rival wreck/shutdown handling; C++ `Scoring/BrnScoringSystem_RoadRage.cpp:60-106`. Accept: a wrecked or shut-down Road Rage rival leaves the standings. Depends on E7.

**E9. Burning Route car reward** · Disconnected — call `burning_route::reward_car` from `Progression::record` on the first win and add the car via E2. C++ `BrnProgressionManager_EventFinish.cpp:350-360`. Accept: the first win adds the car, a second win does not.

**E10. Licence rank from medal total + rank-up** · Missing — C++ `BrnProgressionManager_Medals.cpp:140,351-388`; Rust `bp_events/src/results.rs` (next to `progression_rank_for_mode` at 276-291), the medal threshold field in `data/progression.rs`. Accept: a golden test against the retail `PROGRESSION.DAT` thresholds. Depends on E1.

**E11. SatNav / navigation HUD** · Missing — compass to next checkpoint/finish, next-turn street name, route-aware blinker. C++ `Gui/SatNav/*`, `Game/GameBridgeWorldToGui.cpp:470`. Rust `viewer/src/hud.rs`, gate data `viewer/src/events.rs:250`, `bp_events/src/data/streets.rs`. Accept: in a race the arrow points at the next gate, and the street name matches the road. Depends on D8 textured quads.

**E12. Gamepad input + rumble** · Missing / Disconnected — add a gamepad backend in `platform`; map sticks and triggers in `viewer::events::map_input`; feed `drain_haptics` to rumble. C++ `GameSource/Input`, `GameState/RumbleManager/BrnRumbleManager.cpp:192,725,804,966`. Accept: drive, boost, start an event and aftertouch on a pad; a crash rumbles.

**E13. Analogue start gesture** · Partial — feed axes so `triggers.rs:128-141` sees a 0.35 s hold; remove the instant `start_event` at `viewer/src/events.rs:345-347`. Accept: under 0.35 s does not start, 0.35 s does.

**E14. Game shell** · Missing — boot into free burn without dev flags; pause; minimal menu (load/save, junkyard list). C++ `GameFlowController/TopLevel/*`, `Gui/Flow/*`. Accept: `bp-viewer` with no flags (or a game launcher) reaches a playable free burn with events.

**E15. Traffic lights** · Missing — a per-junction light state machine; feed `tl_np` from `lane::next_stop_line`; corona state. C++ `BrnTrafficLightManager.cpp:242,275`, `BrnTrafficLightRuntimeState.cpp:37,79`, `BrnTrafficSection.cpp:488`. Rust `bp_traffic/src/junctions.rs`, `lane.rs:115`, `viewer/src/traffic.rs:815-831`. Accept: a unit test where red at the stop line gives a stop decision; a live queue at a red light.

**E16. PlaceOnTrack reset** · Partial — replace the host rule (`viewer/src/lib.rs:869-874,1921-1940`, 120 steps back at speed 0) and AI reset with the nearest AI-section placement and the reset-type speed; wire `bp_ai::placement::Placer`. C++ `Physics/VehicleManager/BrnVehicleManager_WriteOutVehicleStats.cpp:336-469`, `World/BrnPlaceOnTrackManager.h`. Accept: a reset lands within 1 m of a section, facing along it.

**E17. Surface grip and drag** · Missing — surface table → `FrictionWheel::surface_grip` (hard-coded `1.0` at `vehicle_sim/src/car.rs:574-575`) and drag. C++ `VehiclePhysics.cpp:195-225,215,7730-7743`. Accept: a grip-0.5 test patch shortens braking and acceleration.

**E18. Airborne attitude** · Partial — roll and yaw take-off damp, landing assist, restoring torque. C++ `VehiclePhysics.cpp:2136-2212`. Rust `vehicle_sim/src/car.rs:922-927,1012`. Accept: a rolled take-off loses roll rate; a 90° take-off keeps it.

**E19. Repair-shop side effects + drive-thru completion** · Partial — on repair: road-rage crash reset, `RepairUnlockedVehicle`, autosave; track all drive-thrus; unlock the drive-thru car. C++ `Offences/BrnDriveThruManager.cpp:681-711,1131`, `Unlocks.cpp:437`, `BrnProfile.cpp:995,1153`. Depends on E1, E2.

**E20. Super-jump camera and jump name** · Disconnected consumer — consume `JumpStarted` / `JumpName` (`bp_runtime/src/interactions.rs:425-450`) in the camera director and the HUD. C++ `Offences/BrnStuntManager.cpp:877`.

**E21. Race intro presentation** · Incorrect — Race and Burning Route skip Intro (`modes/race.rs:331`, `burning_route.rs:117`), so the race-intro camera (`bp_camera/src/intro.rs`) never runs for them. Confirm against `IntroState::OnEnter` and enable it.

**E22. Rubber-band rank input** · Partial — replace `HOST_RANK_NORMALISED = 0.5` (`modes/race.rs:186-200`) with the stored rank (E1).

### P2

| ID | Item | Status | C++ | Rust | Accept |
|---|---|---|---|---|---|
| E23 | Stunt Run start-direction countdown gate + rank target | Missing/Partial | `BrnStuntAttackMode.cpp:145,344-356` | `modes/stunt_run.rs:75-78` | countdown holds while the car faces away; target scales with rank |
| E24 | Showtime progression gate + traffic top-up | Partial | `GameStateModule_Showtime.cpp:214-349`, `ShouldStartShowtimeMode` | `modes/showtime.rs:715-752`, `viewer/src/events.rs:1060` | locked until 4 medals or a ruled road; 20 vpm top-up |
| E25 | Road Rules medal gate | Partial (default-open) | `AreRoadRulesAvailable` | `road_rules.rs:116` | rules unavailable before 4 medals |
| E26 | Billboard repeat hits | Incorrect | `BrnPropEntityModule.cpp:4872-4895` | `viewer/src/world_interactions.rs:228` | repeat hit emits `Boost`, Stunt Run dedupes |
| E27 | Grinding takedown | Disconnected | `Detect.cpp` grind path | `takedown.rs:1130-1168` | a 2 s scrape gives one GRINDING credit |
| E28 | Revenge debt (replace viewer approximation) | Partial | `Detect.cpp:485-488,756` | `viewer/src/lib.rs:952,1425-1438,3072-3078` | REVENGE once per debt |
| E29 | Lane-change merge occupancy | Partial | `BrnTrafficFuzzyLogicBehaviours.cpp` | `bp_traffic/src/motion.rs:304-326` | an occupied target lane is not chosen |
| E30 | Speedometer, damage indicator, Showtime running score, results pages | Missing/Partial | `Gui/*`, `BrnOfflineInstantResults.cpp` | `viewer/src/hud.rs`, `events.rs:561,626-660` | each widget tracks sim state |
| E31 | Event audio stingers and takedown/wreck SFX | Stubbed/Missing | `GameSource/Sound` | `viewer/src/events.rs:77` (`voice_stream` → `None`) | countdown/GO/finish play |
| E32 | Collectible trophy hooks + completion % | Missing | `BrnStuntManager.h`, `BrnProgressionManager_Completion.cpp:255` | `bp_runtime/src/interactions.rs` | all-of-a-kind fires once |
| E33 | Training tips / DJ Atomika | Missing | `TrainingManager/BrnTrainingManager.cpp:104-163` | new `bp_events/src/training.rs` | each tip once per profile |
| E34 | Event-rival despawn protection | UV risk | — | `viewer/src/traffic.rs:527-560` | rivals survive a far teleport or long gap |
| E35 | Game mode flags (wrap-around, reset behind player, persistent damage) | Disconnected | mode flag consumers | `viewer/src/events.rs:440-445` | each flag changes host behaviour |
| E36 | Boost chains / burnouts chaining | Missing (UV rule) | `Boost/BrnBoostBurnout5.cpp` (read first) | `vehicle_sim/src/boost_meter.rs` | rule established before coding |
| E37 | Air ram in free roam, car-level slam/shunt physics | Partial/Missing | `VehiclePhysics.cpp:1897,6239,8635` | `viewer/src/events.rs:190-260` (Showtime host only) | — |
| E38 | Bumper camera, results camera | Missing | `Director/Camera/BrnBehaviourManager.h:165,188` | `bp_camera` | — |
| E39 | Mugshots, developer challenges, replays | Missing | `MugshotManager`, `DeveloperChallengeManager`, `Replays/` | — | — |

### P3
Online modes, Payback, Burnout Skillz, invites/rich presence, achievements, online flyby, attract mode, Freeburn online challenges (Agent 8 argues these may be offline; **UV**, see §H), Face Off / Eliminator / Traffic Attack (enum values only; check the `PROGRESSION.DAT` event modes first), oncoming-driving reward (C++ not located), road noise.

---

## F. Playability milestones

| # | Milestone | Status today | Exit criteria | Backlog |
|---|---|---|---|---|
| 1 | **Free-roam complete** | **~75%.** Driving, world crashes, traffic contacts (RT), props, collectibles, gas/repair/paint, boost earning and reset all work under `--world --drop-car`. | Traffic lights, surface grip, PlaceOnTrack reset, junkyard, gamepad, launch without dev flags | E12, E14, E15, E16, E17, E4 |
| 2 | **Events playable** | **~60%.** Race, Burning Route and Stunt Run are completable; the lifecycle is RT; Road Rage has no attackers; Marked Man cannot start; there is no nav HUD. | All 5 offline types start → play → win/fail → exit by real driving; rivals attack in Road Rage and Marked Man; SatNav guides routes | E3, E5, E11, E13, E21, E8 |
| 3 | **Career functional** | **~10%.** In-memory `Progression` only. | Save/load, licence rank, car unlocks via wins/rivals/drive-thrus, junkyard, records persist | E1, E2, E4, E6, E9, E10, E19 |
| 4 | **Gameplay parity** | ~45% estimated | Typed takedowns, airborne attitude, Showtime/Stunt gates, trophies, completion %, all P2 items | E7, E18, E23-E39 |
| 5 | **Extended parity** | 0% | Online modes, payback, achievements, Freeburn challenges | P3 |

---

## G. Master inventory (C++ ↔ Rust mapping)

Status: C Complete · P Partial · D Disconnected · S Stubbed · M Missing · I Incorrect · UV Unverified · NA Not applicable. Confidence: H/M/L. Evidence: RT/UT/ST.

### G1. Vehicle physics and driving

| System | Feature | Rust status | Conf | C++ reference | Rust evidence | Missing behavior | Pri |
|---|---|---|---|---|---|---|---|
| Engine | Throttle, torque, gearbox, rev limit | P (UT) | M | `Physics/VehicleManager/VehiclePhysics/Engine.cpp:393`; `VehiclePhysics.cpp:6838` | `vehicle_sim/src/car.rs:323`, `engine.rs` | no retail comparison | P1 |
| Brakes | Pedal ramp, magic brake, high-speed axle reduction | P (UT) | M | `VehiclePhysics.cpp:7294` | `car.rs:411` | constants placeholders | P1 |
| Steering | Speed-scaled, rate-limited | P (UT) | M | `VehiclePhysics.cpp:9100,9519` | `car.rs:598,977-1000` | low-speed shaping unverified | P1 |
| Reverse | Reverse gate | P (UT) | M | `VehiclePhysics.cpp:6761,8438` | `engine.rs` `allow_reverse` | `UpdateFreezing` not ported | P2 |
| Handbrake | Lock, latch | P (UT) | M | `VehiclePhysics.cpp:3180` | `car.rs:235-237,352-355`, `drift.rs` | latch timing unverified | P1 |
| Drift | Entry, scale, yaw torque, decay | P (UT) | M | `VehiclePhysics.cpp:3587,3739,4133` | `drift.rs`, `car.rs:939-993`, `viewer/src/lib.rs:690-693` | 17 drift fields unnamed, placeholder inertia | P1 |
| Tyres | Friction cone, per-car grip curves | P (UT) | M | `VehiclePhysics.cpp:7483`, `Wheel.cpp:400` | `wheels.rs:135-175` | no surface modifier | P1 |
| Surface | Per-surface grip/drag | **M** | H | `VehiclePhysics.cpp:195-225,215` | `car.rs:574-575` passes `1.0` (lead-verified) | whole feature | P1 |
| Suspension | Springs, stops, seating | C (UT) | M | `VehiclePhysics.cpp:4409,5266,5458` | `suspension.rs` | retail validation | — |
| Air | Air stats, landings | P (UT) | M | `VehiclePhysics.cpp:6699` | `car.rs:260`, `stunts.rs:214` | hard-landing constants | P1 |
| Air | Attitude control | P (UT) | H | `VehiclePhysics.cpp:2212` | `car.rs:922-927` (pitch only) | roll/yaw damp, landing assist, restoring torque | P1 |
| Boost | Force | P (UT) | M | `VehiclePhysics.cpp:2575` | `boost.rs`, `car.rs:950-969` | unnamed fields; no own test | P1 |
| Boost | Meter, burn rules, 1.25 s minimum, floor | P (UT) | M | `Boost/BrnBoostBurnout5.cpp` | `boost_meter.rs`, `viewer/src/lib.rs:1556-1577` | chunk-loss effect | P1 |
| Boost | Earnings (takedown, near miss, check, slam, stunt, drift, air) | C (ST+UT) | H | `BoostFoldedVirtualBodies.cpp:45-89` | `bp_runtime/src/lib.rs:391-470,666-690`; `viewer/src/lib.rs:1785` | STATUS.md stale | — |
| Boost | Stunt boost (roll, spin, landing, 180) | P (UT) | M | `StuntOffences/BrnStuntOffencesManager.cpp` | `stunts.rs`, `viewer/src/lib.rs:1764-1772` | drift/convoy masks | P1 |
| Boost | Chains | M | L | rule UV | — | establish rule first | P2 |
| Aftertouch | Wreck steering | P (UT) | H | `VehiclePhysics.cpp:1921` | `aftertouch.rs`, `car.rs:747-778` | `aftertouch_out` unread | P2 |
| Damage | Effect on handling | P | M | deformation detach | `any_car.rs:236`, `viewer/src/lib.rs:1236,1340` | steering degradation UV | P1 |
| Crash | Crash state machine | C (UT, RT) | M | `VehiclePhysics.cpp:8738` | `crash_state.rs`, `car.rs:709-745` | placeholder crash box (`viewer/src/lib.rs:5270-5280`) | — |
| Reset | Respawn on road | P (RT) | H | `BrnVehicleManager_WriteOutVehicleStats.cpp:336-469` | `viewer/src/lib.rs:869-874,1921-1940` | PlaceOnTrack sections and reset speeds | P1 |

### G2. Collisions, damage and takedowns

| System | Feature | Rust status | Conf | C++ reference | Rust evidence | Missing behavior | Pri |
|---|---|---|---|---|---|---|---|
| Collision | Player ↔ world crash | P (RT) | M | `Director/Arbitrator/States/BrnArbStateCrashing.cpp`, `Physics/ContactSpies` | `crash_state.rs:83,111`; `viewer/src/lib.rs:1644-1649,1873-1883` | thresholds UV | P1 |
| Collision | Player ↔ traffic | P (RT, UT) | M | `Detect.cpp:291-310` | `viewer/src/traffic.rs:1469-1493,1612,1653` | classifier parity UV | P2 |
| Collision | Player ↔ race car verdict | P (UT) | M | `BrnTakedownManager_Detect.cpp` | `race_car_contact.rs:105,133,172`; `traffic.rs:1493,1559` | geometric rungs split across two classifiers | P1 |
| Takedown | Causal attribution | P (UT) | H | `Detect.cpp:285-322,396` | `takedown.rs:210-596`; `bp_runtime/src/lib.rs:609-642` | floors have no cited source | P1 |
| Takedown | Confirm/dispatch pipeline | C (UT, RT smoke) — *done 2026-10-08* | H | `Detect.cpp:580-757` | `bp_runtime/src/lib.rs` `update_takedowns`, `instant_takedown`, `arm_standard_takedown`, `dispatch_takedown` | grinding arm not fed | — |
| Takedown | Typed kinds | C (UT) — *done 2026-10-08* | H | `BrnTakedownType.h:11-28`, `BrnGuiHudMessageAnalyzer.cpp:2568` | `TakedownCredit::dispatch`; `viewer/src/hud.rs` `takedown_label` | retail caption text (localisation ids only) | — |
| Takedown | Revenge | P | H | `Detect.cpp:485-488,756` | camera-only approximation `viewer/src/lib.rs:952,1425-1438` | real debt | P2 |
| Takedown | Grinding | D | H | `Detect.cpp` grind path | `takedown.rs:1130-1168` | no caller | P2 |
| Takedown | Free-burn shutdown → `OnPursuitWon` | **M** | H | `Detect.cpp:728-750`; `Rivals.cpp:179-202` (lead-verified) | flag only, `takedown.rs:1333-1348` | the main car-unlock path | P0 |
| Takedown | Boost award | C (UT) | H | `boostparamsasset.h:173` | `bp_runtime/src/lib.rs:406-418,681` | free-drive gating UV | — |
| Takedown | Takedown camera | P (UT) | M | `Detect.cpp:663-670` | `viewer/src/lib.rs:1417-1495,3058-3068` | no offline/soft gate | P2 |
| Checks | Traffic check credit | P (ST, UT) | M | `BrnBoostStrategy.cpp:153` | live producer `viewer/src/traffic.rs:1629` (lead-verified) | one-shot semantics | P2 |
| Risk | Near miss, tailgate | C (UT) | M | `BrnRaceCarEntityModule_NearMissTailgate.cpp` | `bp_runtime/src/gameplay.rs`, `lib.rs:724-790`; `viewer/src/lib.rs:1774` | gate distances UV | — |
| Risk | Oncoming | P (UT) | M | not located | `bp_runtime/src/oncoming.rs`, `lib.rs:799-830` | reward UV | P3 |
| Camera | Crash replay + slow motion | P (UT) | M | `Director/BrnCrashAnalyser.cpp` | `viewer/src/lib.rs:1382-1399,4537` | shot timing UV | P2 |
| Wreck | Player wreck → reset | P (RT) | M | `TakedownManager::UpdatePlayerResetStatus` | `viewer/src/lib.rs:1915-1940` | timing UV | P2 |
| Wreck | Rival wreck → reset on track | P | M | `AI/BrnAIModule_ResetPump.cpp:186` | `viewer/src/traffic.rs:942-1000` | — | P2 |
| Elimination | Rival elimination | **D** | H | `Scoring/BrnScoringSystem_RoadRage.cpp:60-106` | `bp_events/src/scoring.rs:176` (no caller) | — | P1 |
| Debris | Detached parts, debris momentum | P (UT) | M | `DeformationManager` | `viewer/src/lib.rs:1228,1954`, `debris_contact.rs` | lifetime and persistence | P2 |
| Showtime | Entry, timer, exit | P (UT) | M | `GameStateModule_Showtime.cpp:144,214-349` | `viewer/src/events.rs:337,424-432`; `modes/showtime.rs:1014` | gates, lockout | P2 |
| Showtime | Hit scoring, bus multipliers | P (UT) | M | `Scoring/BrnCrashModeScoring.cpp` | `modes/showtime.rs:263-425,1039-1076` | bus CgsID match UV | P2 |

### G3. Events and race systems

| System | Feature | Rust status | Conf | C++ reference | Rust evidence | Missing behavior | Pri |
|---|---|---|---|---|---|---|---|
| Discovery | Prompt in the light-trigger box | C (UT) | H | `GameStateModule_gSR_00.cpp` | `bp_events/src/triggers.rs:92-147` | — | — |
| Discovery | Start gesture | P | H | `ShouldStartSnapRaceMode` | `triggers.rs:128-141`; `viewer/src/events.rs:345-347` instant | 0.35 s hold on keyboard | P1 |
| Discovery | `E_FLAG_DISCOVERED`, rank-locked events | M / UV | M | `gSR_00.cpp:386-430` | — | — | P2 |
| Setup | Grid + rivals | P (RT) | M | `BrnRaceMode.cpp`, `SetUpAIForMode` | `modes/race.rs:124-143`; `viewer/src/events.rs:956-967` | rival slot index UNCERTAIN | P2 |
| Countdown | Digits, GO | C (RT, UT) | H | `GetCountdownTimeForMode` | `manager.rs:444-472`; `mode.rs:166-180` | stingers | — |
| Intro | Race/BR intro presentation | I | M | `IntroState::OnEnter` | `modes/race.rs:331`; `burning_route.rs:117` | skipped | P1 |
| Route | Checkpoints, finish | C (RT, UT) | H | `BrnModeManager_CheckpointSetup.cpp` | `route.rs:52-135` | — | — |
| Timers | Clock, idle exit | C (UT) | H | `BrnScoringSystem_Timer.cpp`, `GameMode::ShouldExit` | `scoring.rs:117-226`, `mode.rs:118-151` | — | — |
| Scoring | Standings | P (UT) | M | `UpdateRacePositions` | `scoring.rs:173-185` | straight-line distance estimate | P2 |
| Flow | Abort / restart / return to free drive | C (RT, UT) | H | `UserCancelCurrentMode` | `manager.rs:188-215,357-385` | — | — |
| Race | Lifecycle | P (RT, UT) | M | `BrnRaceMode.cpp` | `modes/race.rs` | rival fidelity | P1 |
| Road Rage | Lifecycle, win/fail | P (UT) | M | `BrnRoadRageMode.cpp` | `modes/road_rage.rs:515-683` | attackers (E5), elimination (E8) | P0 |
| Stunt Run | Scoring, win/fail | P (UT) | M | `BrnStuntAttackMode.cpp`, `Scoring/BrnStuntModeScoring*` | `modes/stunt_run.rs`, `stunt_scoring.rs` | direction gate, rank | P2 |
| Marked Man | Mode | **M** | H | `GameModes/BrnSurvivor.cpp` | `mode.rs:177` → `None` | whole mode | P0 |
| Marked Man | Start prompt | **I** | H | — | prompt shown, start fails silently (`manager.rs:414`) | — | P0 |
| Burning Route | Car gate, time limit, finish | P (UT) | M | `BrnBurningRoute.cpp` | `modes/burning_route.rs` | profile target time | P2 |
| Burning Route | Car reward | **D** | H | `EventFinish.cpp:350-360` | `burning_route.rs:65` (no caller) | — | P1 |
| Road Rules | Time-rule logic | P (UT) | H | `BrnRoadRulesManager.cpp:117,139` | `road_rules.rs:270-420` | — | P1 |
| Road Rules | HUD | **D** | H | road-rule HUD | `RoadRulesHud` unread | — | P1 |
| Results | Screen | P | M | `BrnOfflineInstantResults.cpp` | `viewer/src/events.rs:626-660` | medal/unlock pages | P2 |
| Audio | Cues | S | H | — | `viewer/src/events.rs:77` returns `None` | stream names | P2 |
| Pursuit / Face Off (junction events) | — | NA | H | no offline junctions in install data | — | (pursuit = free-burn shutdown, see G2) | — |

### G4. World gameplay and interactions

| System | Feature | Rust status | Conf | C++ reference | Rust evidence | Missing behavior | Pri |
|---|---|---|---|---|---|---|---|
| Traffic | Spawn | P (RT) | M | `TrafficEntityModule/BrnTrafficCarStreamer.cpp`, `BrnTrafficHullRuntime.cpp` | `viewer/src/traffic.rs:527-694,2137-2215`; `bp_traffic/src/spawn.rs` | type requests | P1 |
| Traffic | Despawn/persistence | P | M | `KillDyingVehicleEntities.cpp` | `traffic.rs:527-560` | dying handoff; save UV | P2 |
| Traffic | Following (fuzzy) | P (UT) | M | `BrnTrafficFuzzyLogicBehaviours.cpp` | `bp_traffic/src/avoidance.rs` | light input constant | P1 |
| Traffic | Junctions, lane change | P (UT, RT) | M | `BrnTrafficSection.cpp`, `BrnTrafficHull.cpp` | `bp_traffic/src/motion.rs:304-326` | merge occupancy | P1 |
| Lights | Signal cycle and stop at red | **M** | H | `BrnTrafficLightManager.cpp:242,275` | none (lead-verified) | whole feature | P1 |
| Lights | Smash/restore | M | H | `BrnTrafficLightManager.cpp:59,102` | — | — | P2 |
| Peds | Pedestrians | NA | H | none in reference | — | — | — |
| Props | State machine | C (UT) | H | `BrnPropEntityModule.cpp:1130-1197` | `bp_runtime/src/props.rs:19-45` | — | — |
| Props | Smash into fragments | P (UT) | H | `BrnPropEntityModule.cpp:4903-5074` | `props.rs:240,269` | fragment support | P2 |
| Props | Contact response | P (UT) | H | `BrnPropManager.cpp:1043,1188,2214` | `props.rs:716-735` | host OBB | P2 |
| Props | Progression persistence | C (UT) | H | `BrnPropZoneManager.cpp:1695-1794` | `props.rs:325-372,564-585` | JSON, not retail image | — |
| Jumps | Super-jump completion | P (UT) | H | `Offences/BrnStuntManager.cpp:877` | `bp_runtime/src/interactions.rs:410-464` | jump camera/name consumer | P1 |
| Smashes | Region completion | P (UT) | H | `BrnStuntManager.cpp:714` | `interactions.rs:255-335`; 400 regions | distinct totals UV | P1 |
| Billboards | Completion | P (UT) | H | `StuntManager_gUI_00.cpp:132` | 120 regions; repeat hits dropped `world_interactions.rs:228` | repeat hits | P2 |
| Collectibles | Persistence | P (UT) | H | `BrnProfile.cpp:935,1301` | `world_interactions.rs:327-355` | collection screen | P2 |
| Services | Gas station | C (UT) | H | `BrnDriveThruManager.cpp:449-668,833` | `interactions.rs:375-409`; `boost_meter.rs:219-222` | — | — |
| Services | Repair | P (UT) | H | `BrnDriveThruManager.cpp:681-711` | `world_interactions.rs:381-452` | unlock, road-rage reset, autosave | P1 |
| Services | Paint | P (UT) | H | `BrnDriveThruManager.cpp:725-760` | `world_interactions.rs:270-283` | `CannotPaint` unreachable | P2 |
| Services | Junkyard | **S** | H | `BrnDriveThruManager.cpp:631-651`; `CarSelect/` | log at `world_interactions.rs:314-317` | whole flow | P0 |
| Roads | Road records and street names | P | H/L | `RoadRules/*`, `StreetData/` | `road_rules.rs`; banner `ROAD {n}` | persistence, names | P2 |

### G5. AI opponents and rules

| System | Feature | Rust status | Conf | C++ reference | Rust evidence | Missing behavior | Pri |
|---|---|---|---|---|---|---|---|
| Spawn | Grid spawn and removal | C (RT) | H | `AI/BrnAIModule_Events.cpp:1091` | `viewer/src/traffic.rs:2400-2470` | despawn protection UV (E34) | — |
| Nav | A* over AI sections + block sections | P (RT) | M | `AI/Route/BrnAStar.cpp` | `traffic.rs:1077-1105`, `bp_ai/src/router.rs` | parity UV | P1 |
| Nav | Racing line, HNG | P (UT) | M | `AI/RacingLine/*` | `bp_ai/src/racing_line.rs`, `hng.rs` | — | P1 |
| Driving | Steering fan avoidance | P (UT) | M | `BrnAISteeringFan*.cpp` | `bp_ai/src/steering_fan.rs`; `traffic.rs:909-918` | radius UV | P1 |
| Driving | PID driver | P (UT) | M | `BrnAIDriver_Update.cpp` | `bp_ai/src/driver.rs` | — | P1 |
| Racing | Rubber band | P (RT, UT) | M | `RaceBalancing/BrnRaceBalancingManager.cpp` | `bp_events/src/balance.rs`; `traffic.rs:921,1072` | fixed host rank 0.5 | P1 |
| Racing | Checkpoints, finish, standings | C (UT) | M | `BrnAIModule_Events.cpp:1185,1474` | `modes/race.rs:205-254`; `scoring.rs` | — | — |
| Recovery | Wreck and stuck reset | P | M | `ResetOnTrack/*` | `driver.rs:497`; `traffic.rs:968-976,1288-1297` | strategies | P1 |
| Recovery | `Placer` strategies | D | H | `BrnResetOnTrackManager_Strategies.cpp` | `bp_ai/src/placement.rs` | no caller | P2 |
| Aggression | Takedown decisions | **D** | H | `BrnAIAggression.cpp` | env-gated `traffic.rs:331-336` | on by default | P0 |
| Road Rage | Madness / attack | **S** | H | `BrnRoadRageMode.cpp` | `viewer/src/events.rs:116` no-op | — | P0 |
| Road Rage | Hide/hold rivals | C | M | `UpdateHiddenRivals` | `road_rage.rs:460-483`; `traffic.rs:2601` | — | — |
| Marked Man | Attackers | M | H | `BrnSurvivor.cpp` | `aggression.rs` constants only | — | P0 |
| Free roam | Unlocked rival cars roaming | **M** | H | `Rivals.cpp`, `BrnRival.h` | `--opponents` is a dev flag | — | P0 |
| Module | `AiModule` lifecycle | D | H | `BrnAIModule_Events.cpp` | `bp_ai/src/module.rs` | live path duplicates a subset | P2 |
| Module | Buzz-by | D | H | `BrnAIBuzzBy.cpp` | `bp_ai/src/buzz_by.rs` | — | P2 |
| Drift | AI drift | D | M | `BrnAIDriver.cpp` | `BP_AI_DRIFT` | — | P2 |
| Sync | Opponent snapshots → events | C (RT) | M | — | `traffic.rs:2376-2397` | — | — |
| Payback | Dirty tricks (online) | NA | H | `PaybackManager` | — | — | P3 |

### G6. Cameras, HUD, feedback and input

| System | Feature | Rust status | Conf | C++ reference | Rust evidence | Missing behavior | Pri |
|---|---|---|---|---|---|---|---|
| Camera | Chase (per-car record) | P | M | `Director/Camera/BrnBehaviourManager.h:481` | `bp_camera/src/lib.rs:381-511` | near/far variants UV | P1 |
| Camera | Bumper | M | H | `BrnBehaviourManager.h:165,188` | — | — | P2 |
| Camera | Boost FOV/zoom | C (UT) | M | `BrnBoostShakeController.cpp` | `bp_camera/src/lib.rs:860-896` | — | — |
| Camera | Shake | P | M | `BrnCameraEffects.cpp` | `bp_camera/src/lib.rs:306-360` | — | P2 |
| Camera | Crash replay | C (UT) | M | `BrnArbStateCrashing.cpp` | `bp_camera/src/crash.rs` | — | — |
| Camera | Takedown (classic/shutdown) | P (UT) | M | `BrnArbStateTakedown.cpp` | `bp_camera/src/takedown.rs`; `viewer/src/lib.rs:1419-1443` | DriveBy, DestructionPath | P1 |
| Camera | Aftertouch | P | M | `BrnBehaviourAftertouchCrash.cpp` | `viewer/src/lib.rs:4506-4520` | framing | P2 |
| Camera | Results | M | H | — | `CameraHint::Results` unused | — | P2 |
| Camera | Super-jump | D | H | `BrnStuntManager.cpp` | `JumpStarted` unconsumed | — | P1 |
| HUD | Countdown | C (RT, UT) | M | — | `viewer/src/events.rs:589` | — | — |
| HUD | Event-available prompt | C (UT) | M | `GameBridgeGameStateToX_EventStartsGuiEvents.cpp` | `events.rs:580-586` | — | — |
| HUD | Race panel (position, time, checkpoint) | P | H | `Hud/BrnHUDMessageLogic.cpp` | `events.rs:570-620` | distance | P1 |
| HUD | Speedometer | M | M | — | speed computed, not drawn | — | P2 |
| HUD | SatNav compass/next turn | **M** | H | `Gui/SatNav/*` | none | — | P1 |
| HUD | Minimap/map | **M** | H | `Gui/SatNav/*` | none | — | P1 |
| HUD | Turn-signal guidance | C (UT) | M | — | `events.rs:735-790`, `lights.rs` | — | — |
| HUD | Boost gauge | P (UT) | H | `GameBridgeWorldToGui.cpp:315-382` | `viewer/src/hud.rs:27-70` | textured fire/shatter | P2 |
| HUD | Damage indicator | M | M | — | — | — | P2 |
| HUD | Stunt/Showtime/road-rule scores | P | M | `Offences/StuntManager_gUI_00.cpp` | `events.rs:528,561` | running score | P2 |
| HUD | Notifications | P (UT) | M | `BrnGuiHudMessageDirector.cpp` | `hud.rs:100-118` | constant "+1000" | P2 |
| HUD | Results | P | H | `BrnModeManager_Finish.cpp` | `events.rs:626-660` | pages | P2 |
| Audio | Collision/crash | C (UT) | M | `GameSource/Sound` | `viewer/src/collision_feedback.rs` | — | — |
| Audio | Boost | C | M | — | `viewer/src/audio.rs:1017-1049` | — | — |
| Audio | Event cues | S | H | — | `voice_stream` → `None` | — | P2 |
| Audio | Takedown/wreck SFX | M | M | — | — | — | P2 |
| Input | Haptics | **D** | H | `BrnRumbleManager.cpp:192,804,966` | `bp_runtime/src/lib.rs:882` unconsumed | — | P2 |
| Input | Gamepad | **M** | H | `GameSource/Input`, `Platform/XInput` | no backend in any crate (lead-verified) | — | P1 |
| Input | Rebinding | M | H | — | hard-coded `KeyCode`s | — | P2 |

### G7. Career, progression, save, shell

| System | Feature | Rust status | Conf | C++ reference | Rust evidence | Missing behavior | Pri |
|---|---|---|---|---|---|---|---|
| Progression | Event result record | P (UT, RT) | H | `OnEventFinishUpdateProfile` | `bp_events/src/results.rs:192-233` | in memory | P0 |
| Progression | Per-mode difficulty rank | C (UT) | H | `GetProgressionRankForGameMode` | `results.rs:276-291` | — | — |
| Progression | Licence rank from medals | M | H | `BrnProgressionManager_Medals.cpp:140,351-388` | — | — | P1 |
| Progression | Rank-up unlocks | M | H | `UnlockToProgressionRank` | — | — | P1 |
| Save | Profile persistence | **M** | H | `BrnProfile_SaveImage.cpp:267,598` | world profile only | — | P0 |
| Save | Versioning/validation | M | H | `BrnGuiSaveLoadProfile.h` | — | — | P1 |
| Cars | Ownership/unlocks | **M** | H | `Unlocks.cpp:77,123` | — | — | P0 |
| Cars | Junkyard select | **S** | H | `CarSelect/BrnCarSelectManager.cpp` | log only | — | P0 |
| Rivals | Rival unlock state | **M** | H | `Rivals.cpp:118,202` | — | — | P0 |
| Drive-thrus | Discovery → unlock | P | H | `Unlocks.cpp:437`, `BrnProfile.cpp:995,1153` | discovery persisted, no unlock | — | P1 |
| Collectibles | Trophy hooks | M | H | `BrnStuntManager.h` | — | — | P2 |
| Gates | Road Rules medal gate | P | H | `AreRoadRulesAvailable` | default-open (`road_rules.rs:116`) | — | P2 |
| Completion | Completion % | M | H | `Completion.cpp:255` | — | — | P2 |
| Shell | Front end, pause, options | M | M | `GameFlowController/TopLevel/*` | dev flags only | — | P1 |
| Training | Tips, DJ Atomika | M | H | `BrnTrainingManager.cpp:104-163` | — | — | P2 |
| Mugshots | Capture/show | M | M | `MugshotManager` | — | — | P2 |
| Dev challenges | Flags | M | M | `DeveloperChallengeManager` | — | — | P2 |
| Replays | Record/playback | M | M | `Replays/BrnReplayModule.h` | crash camera only | — | P2 |
| Freeburn challenges | List and completion | M | L | `BrnProfile.h:711-712,1085` | — | offline vs online UV | P3 |
| Online modes, Payback, Skillz, achievements | — | NA/M | H | `BrnOnline*`, `PaybackManager`, `AchievementManager` | — | — | P3 |
| Bikes / Island | — | NA | H | not in `GameSource` | — | — | — |
| Face Off / Eliminator / Traffic Attack | — | UV | L | `BrnGameStateSharedIO.h:63-71` | enum values only | check `PROGRESSION.DAT` | P3 |

---

## H. Contradictions resolved and caveats

| Contradiction | Resolution (lead-verified in source) |
|---|---|
| Events agent: "rivals are lane followers, A* ignored" vs AI agent: "A* + PID driver" | **AI agent correct.** `traffic.rs:1077-1105` builds `bp_ai::router::find_route_between` plans with an `AiDriver` whenever the balancer is in a race; `set_opponent_route_rules` stores block sections and the A* type (`traffic.rs:2583`). The log/comment at `viewer/src/events.rs:446-449` is stale. |
| World agent: "`PlayerCheckedTraffic` has no production producer" | **Wrong.** Emitted live at `viewer/src/traffic.rs:1629`. |
| World agent: "boost-action drain is test-only, so takedown/check rewards never reach the meter" | **Wrong.** `apply_boost_actions` drains the same queue every tick from `viewer/src/lib.rs:1785`; only the alternative `drain_boost_actions` is test-only. Collectible `StuntElement` actions reach `meter.on_stunt_completion`. |
| Vehicle agent: "no air-ram counterpart" | Partly wrong. An air-ram host exists for Showtime (`viewer/src/events.rs:190-260`); free-roam air ram is absent. |
| "Pursuit" mode absent vs core | No Pursuit junction events exist offline (install data), **but** the free-burn rival shutdown calls `OnPursuitWon` → `DefeatRivalAndUnlockCar` (`BrnTakedownManager_Detect.cpp:728-750`). That is the car-acquisition loop and is P0, implemented through takedown dispatch rather than a junction mode. |
| Freeburn challenges online (P3) vs offline (P2) | Unresolved (**UV**). The offline profile stores them, but no offline UI path was traced. Kept at P3 until confirmed. |

Caveats:
- Agent findings were spot-checked for the claims that drive priorities (≈20 claims re-read by the lead); unchecked line numbers may drift by a few lines.
- "Complete" for a feature means connected and tested in Rust; it does not mean numerically matched against retail. Almost no constant has been compared against a retail trace.
- Super-jump count: the retail data attests 68 raw jump regions; the "50" figure in the brief is not reproduced, and distinct group-key totals are **UV**.

## Top 20 issues blocking full gameplay parity

| # | Issue | Pri | Backlog |
|---|---|---|---|
| 1 | No career save/load — all progression is lost on exit | P0 | E1 |
| 2 | No car ownership, unlocks or runtime vehicle swap | P0 | E2 |
| 3 | Free-burn rival release + shutdown → `OnPursuitWon` missing (no way to earn cars) | P0 | E6 |
| 4 | Junkyard is a log line | P0 | E4 |
| 5 | Marked Man mode missing; its 15 events fail silently after showing a prompt | P0 | E3 |
| 6 | Road Rage rivals never attack (`opponent_madness` no-op, aggression env-gated) | P0 | E5 |
| 7 | Takedown confirm/dispatch pipeline disconnected (no types, DOUBLE, revenge, grinding) | P1 | E7 |
| 8 | Rival elimination never called | P1 | E8 |
| 9 | Burning Route car reward disconnected | P1 | E9 |
| 10 | Licence rank from medal total missing | P1 | E10 |
| 11 | No SatNav/compass/minimap — open-world routes unguided beyond blinkers | P1 | E11 |
| 12 | No gamepad support; haptics produced but unconsumed | P1 | E12 |
| 13 | No game shell — everything requires `--world --drop-car` dev flags | P1 | E14 |
| 14 | Road Rules HUD never drawn | P1 | Phase 0 #2 |
| 15 | Traffic lights missing (traffic drives through every junction) | P1 | E15 |
| 16 | Crash/AI reset uses a host rule, not PlaceOnTrack | P1 | E16 |
| 17 | Surface-dependent grip/drag missing | P1 | E17 |
| 18 | Airborne attitude control incomplete | P1 | E18 |
| 19 | Keyboard start gesture is instant (no 0.35 s hold); race intro skipped | P1 | E13, E21 |
| 20 | Repair/drive-thru progression side-effects and collectible trophies missing | P1/P2 | E19, E32 |
