# Track 6: Showtime (CrashMode, ModeManager slot 2 `E_MODE_OFFLINE_SHOWTIME`)

Files: `crates/bp_events/src/modes/showtime.rs`, `crates/bp_events/tests/showtime.rs`.
Shared additive edits: `io.rs` (7 `Request` variants), `mode.rs` (`ModeHud::meter`),
`bp_runtime/src/lib.rs` (`Event::TrafficTypeResponse`).

## C++ functions used (ARTIST X360 addresses)

| Source | Function | Address | Used for |
|---|---|---|---|
| BrnCrashMode.cpp | CrashMode::Start | 0x82322210 | density 2.5, large-vehicle prob 1.3, flags (rivals removed, player must be crashing, crash-play controls, showtime vehicle behaviour, no traffic reset) |
| | GetIntroDurationSeconds | 0x827E2600 | 0.0002 s intro (one mode update) |
| | SendEvent | 0x82330A58 | Intro->InProgress->Outro->Results->Quit, no countdown |
| | ShouldExit / RequiresStreaming | 0x827E2F38 | never idle-exits |
| GameStateModule_Showtime.cpp | ShouldStartShowtimeMode | 0x82356B18 | 0.01 s hold, 2 s lockout, gate stack (`ShowtimeStartGate`) |
| | StartCrashMode | 0x8236B580 | start at player position |
| | UpdateShowtimeMode | 0x82380EF8 | pending stack (8), request every 2 frames, LIFO, answer next frame |
| GameStateModule_gTD_00.cpp | OnModeEnd | ~0x82376808 | 2 s lockout re-armed |
| BrnGameStateModule.cpp | ProcessContacts (leg 2) | 0x8236BE74.. | traffic contacts -> DealWithHitTrafficCar |
| BrnCrashModeScoring.cpp | ClearData | 0x82320D10 | initial state (multiplier 1, crashing latch true) |
| | DealWithHitTrafficCar | 0x82338558 | player/traffic and traffic/traffic chain recording |
| | DealWithScoreForVehicleClass | 0x82338778 | base + chain bonus, multiplier, class tallies |
| | GetVehicleScoreData | 0x82312AB0 | 24-row table + class fallback |
| | IsActiveCrash | 0x82312A30 | 5 s chain window |
| | Update | 0x82320808 | clocks, combo break, moved test, distance, air time |
| | HasCrashModeEnded | 0x823129A0 | the ONLY end condition |
| | GetOverallScore | inlined | `(trunc(m*1.0936133)*100 + base) * mult` |
| BrnModeManager_UpdateMode.cpp | UpdateMode arm 12 | – | polls HasCrashModeEnded(0.0) in IN_PROGRESS |
| BrnModeManager_Start.cpp | SendModeStopMessages | – | final score (action 143) |
| GameStateModule_RoadRules.cpp | UpdateRoadRulesManager | – | per-frame showtime score to road rules; crash rule ends when showtime leaves IN_PROGRESS |
| BrnCrashPlayManager.cpp | Activate | 0x822C31A8 | meter 51, aftertouch 1 |
| | Update | 0x82306530 | per-frame spine, 10 s grace floor |
| | UpdateMomentum | 0x823020D0 | ground drain 20 %/s after 1 s, air-time award 40 %/s, aftertouch decay |
| | UpdateBounceBoost | 0x822A7CD0 | bounce arming (1.0 s, re-arm < 0.3 s) |
| | OnBounce | 0x822A7EF8 | cost 10 + 10*difficulty |
| | OnCarCrash | 0x822C3280 | aftertouch +0.5 per new car |
| | OnVehicleHitConfirmed | 0x822C3348 | +20..35 % per unchained hit, difficulty, every-10 award |
| | GetShowtimeTrafficDensityScale | 0x822A8088 | 0.4..1.0 |
| BrnRaceCarEntityModule.cpp | UpdateBoost (showtime arm) | 0x823046D8 | boost tank mirrors meter * 0.01 |
| | ProcessPlayerVehicleInput | 0x822FFE30 | aftertouch level, mbBoostBounce = IsBounceBoosting |
| RaceCarPhysics.cpp | SetPlayerVehicleInShowtime | 0x826000F8 | launch: velocity := flat heading * 20, AirRam 5130/3082, 0.4 s push delay |
| | UpdateAftertouch | 0x8262EBE8 | camera-relative force, lever impulses |
| | UpdateShowtimePhysics | 0x825FFBD8 | bounce latch, force-set bounce, AirRams, launch pop |
| | CapShowtimeVelocities | 0x825D7600 | caps 2/4 rad/s, 8/20 m/s, 9 m/s vertical |
| VehiclePhysics.cpp | AddAirRam / UpdateAirRam | 0x825FE118 / – | AirRam semantics (host) |
| BrnPlayerDriverControls.cpp | GetAftertouchValues | 0x825B2E88 | yaw = steer*0.25, pitch = (gas-brake)*-0.25 (wheel form) |
| BrnTrafficEntityModule.cpp | HandlePrepareForModeAction / PickVehicleToSpawn / SpawnShowtimeTraffic | 0x827480D8 / 0x827235F8 / 0x82743038 | showtime traffic policy |

## Recovered constants / formulas

- Score per car (CgsID decoded): TASS01 1150, TUSCC01 1000, TUSSL01 1200, TEUMPV01 1300, TUSPK01 1400,
  TUSSW01 1250, TUSSUV02 1450, TUSSUV01 1500; vans 1800..3350; TUSSMT01..04 trucks 3000..3400;
  TUSDTT01 taxi 1250; TUSLM01 limo 5000; **TUSB01 bus 6000 +1 multiplier, TUSB02 bus 6500 +1**.
  Fallback by class: car 750, van 2000, bus 5000, big rig 10000 (multiplier 0).
- Multiplier starts at 1, only buses raise it (+1 each). Chain bonus `1000 * chain` when chain >= 2
  (traffic hit by a car crashed < 5 s ago). Combo count resets after 0.3 s ground/wall + 0.5 s grace.
- Overall score `(trunc(distance_m * 1.0936133) * 100 + base) * multiplier`; distance is XZ, unwinds
  when moving back toward the 20 m anchor.
- Meter (0..100): start 51, floored at 51 and aftertouch held full for the first 10 s; +40 %/s while
  airborne until first touchdown; -20 %/s after 1 s continuously on the ground; per unchained scored
  car `+20 + 15*clamp01((score-1000)/4000)`; every 10th car `+50 + (20-50)*difficulty`;
  difficulty `clamp01(cars/100)`.
- Bounce: boost button arms a 1.0 s bounce-boost window if meter > 0 and window < 0.3 s; first bounce in
  the window costs `10 + 10*difficulty`. Force-set bounce (button active, near ground): vy floored to
  4 m/s, angular impulse `camX * 10000`, AirRam world dir `normalize(camZ + up)` factor 0.004 decay 0.2.
  Natural bounce while boosting: AirRam up factor 0.001; not boosting: none (factor ships 0.0).
- Aftertouch force `camX*yaw*-12000*e + camZ*pitch*-(pitch>=0 ? 8000 : 20000)*e`, x2.5 while
  bounce-boosting, else `e *= (air>0.5 s ? 0.4 : 0.1)`; e = 1 while aftertouch power > 0.001.
  Lever impulses `up*|yaw|*1400*dt*e` at `pos ± camX*4`, `up*|pitch|*1400*dt*e` at `pos ± camZ*4`.
  Yaw angular impulse is structurally zero in retail (scalar output 0.0).
- Launch: velocity := flat heading * 20 m/s, AirRam flags 5130 (ω.y>=0) / 3082, factor 0.02 decay 0.1;
  after 0.4 s pop AirRam `normalize(up + aim)` factor 0.01 decay 0.2 + spin `camX*500`, bounce
  boosting on. Skipped (0.001 s delay) if already airborne/crashing.
- Caps (after launch/bounce): |ω| <= 2 (4 boosting) rad/s, |v| <= 8 (20 boosting) m/s, vertical <= 9
  m/s, a falling car keeps its fall speed.
- Termination (HasCrashModeEnded): player car not crashing -> end now; else meter == 0 AND >3 s since
  moving (|v|>4 m/s or |ω|>6 rad/s) AND >3 s since last scorer event. No timeout exists (retail).
- Traffic: density scale 2.5, big-vehicle percent 100, `Policy::showtime` true (PickVehicleToSpawn only
  accepts asset TUSRV01 0xBF2EA6A46A160000 else the flow's first type; parked records flag 2 enabled),
  showtime top-up at 20 vpm * GetShowtimeTrafficDensityScale every 2 s, killzones off.
- Start gate: both bumpers held 0.01 s, 2 s lockout after any showtime, offline needs
  AreRoadRulesAvailable (>= 4 medals or a ruled road), not paused, no junkyard, no mode or mode
  IN_PROGRESS, not already showtime.

## Host requirements (track 8)

All vectors world space, metres / seconds / kg / newtons, Y up, on the player's physics body.
- `EnterShowtime`: make the player car a crashing body (the next Frame must report
  `crashing = true`, or the mode ends immediately), no crash cleanup / auto reset, controls go to
  aftertouch. `ExitShowtime` reverses it; it is followed by `ResetPlayer` (respawn onto the road).
- `QueryTrafficType { traffic_index }`: answer on the NEXT tick with
  `bp_runtime::Event::TrafficTypeResponse { traffic_index, class (0 car,1 van,2 bus,3 big rig), type_id
  (asset CgsID) }`. Unanswered queries score nothing (console asserts and drops).
- Runtime events required: `VehicleCollision`/`HeavyCollision` for player-vs-traffic AND
  traffic-vs-traffic contacts (entity words, owner 1 race car / 2 traffic), world contacts for the player
  (`b: None`) or `CarCrashed`.
- `PlayerAirRam { flags, factor, decay, impulse, position }`: VehiclePhysics::AddAirRam: if flags&1
  direction = `impulse` in world space, else body-space axis seeds (0x8 +Y, 0x10 +X, 0x20 +Z, normalised);
  magnitude = mass * factor * 50 N*s; position: flags&0x100 custom else half-extent seeds (0x200 +z,
  0x400 -z, 0x800 -x, 0x1000 +x) in body space. Every physics step apply the impulse at the position
  and scale it by `(1 - decay)`; drop the ram when |impulse|^2 <= 0.0100000007. Up to the console's
  slot count; evict the smallest.
- `ApplyPlayerForce { force }`: through the COM for this tick only (integrate F*dt).
- `ApplyPlayerImpulseAt { impulse, at }`: impulse at a world point.
- `ApplyPlayerAngularImpulse { impulse }`: world angular impulse (divide by world inertia).
- `SetPlayerVelocity { linear, angular }`: overwrite both velocities.
- `ShowtimeTraffic { active, density_scale, big_vehicle_percent, top_up_scale }`: map onto
  `bp_traffic::Policy { amount_scale *= density_scale, big_vehicle_percent, showtime: active }` and the
  showtime top-up spawner; `active: false` restores free-drive policy.
- `Camera(CameraHint::Showtime)` at start.
- `Controls.boost` is the bounce button in showtime; `Controls.showtime` the both-bumpers gesture.

## Requested changes to files I do not own

- **manager.rs (track 1)**: use `modes::showtime::ShowtimeStartGate` for the free-drive start
  (0.01 s hold, 2 s lockout after `quit` of a Showtime; call `.ended()` there) and pass the progression
  term (`AreRoadRulesAvailable`). Today holding the bumpers restarts Showtime the tick after results.
  Also: `Phase::Intro` always enters `Countdown` even when `countdown_seconds()` is None (I avoid it with
  `has_timed_intro() == false`).
- **Road Rules hand-off (track 1 + 5)**: in `begin()` capture `road_rules.current_road` BEFORE
  `interrupt()` when the kind is Showtime (RoadRulesManager::OnShowtimeStart uses the road the player was
  on), and in `conclude()` (and `abort()`) call
  `road_rules.showtime_finished(that_road, results.score.unwrap_or(0), out)`. Retail ends the crash rule
  (OnEndRule(E_SCORE_TYPE_CRASH, true)) the frame showtime leaves IN_PROGRESS, scoring
  GetOverallScore. No ProcessNewRoadScore call is needed offline (that is the online lobby path).
- **CarSnapshot (io.rs)**: an optional ground distance / body-contact flag would replace the airborne
  heuristic (see uncertainties). Not added to avoid breaking struct literals.

## Uncertainties (`// UNCERTAIN:` in code)

- Airborne / near-ground: no mfTimeInAir or above-ground ray in the Frame. Heuristic: no wheels, no
  player contact this tick, |vy| > 0.5 m/s. Affects ground drain, air-time award, force-set bounce
  height gate (2.5 m) and the wheelie gate (2.0 m).
- Camera axes: no camera in the Frame; basis = flattened player velocity (>1 m/s) else last basis,
  initially the car heading; X = up x Z.
- Aftertouch pitch: pad form reads stick Y (not in Controls); steering-wheel form (gas - brake) used.
- SetJustBounced trigger: retail comes from deformation contacts; here any player contact event.
- HandlePlayerToVehicleImpact's normal-stress >= 0.08 gate: not available; any player-vehicle contact.
- mbContactingWall: a player world contact this tick.
- mAimDirection (SetShowtimeAimDirection, action 146): producer not traced; zero.
- mbResetCarTransform distance zeroing: no input; a teleport would count as distance.

## Unsupported

Prop / billboard / overhead-sign scoring and boosts, car leaping, traffic stomp (dead in retail too),
target assist (needs stomp targets), crash-breaker, the debug infinite modes, online showtime, the
x10 achievement, HUD bounce prompt event (state kept internally), uncapped-speed window (no writer).

## Discrepancies from retail

Outcome is always `Success { rank: 0 }`; `Results.takedowns` carries cars crashed, `time` the session
length. Showtime physics runs at the event tick (one tick latency on velocity caps / floors instead of
inside the physics step).

## Tests

`cargo test -p bp_events --test showtime` and the module unit tests: score + bus multiplier + chain
bonus via the request/answer hand-off; unanswered query; bounce cost 10 and the boosted AirRam,
velocity floor and spin; no recharge inside the re-arm window; aftertouch force sign; termination
exactly once after ~12.6 s idle on the ground; clean return to free drive (one ExitShowtime, no racers,
traffic restored); immediate end when the car stops crashing; abort cleanup.
