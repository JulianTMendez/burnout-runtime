# Car-vs-car and car-vs-traffic contact ladder: reconciliation

Scope: the decisions that run for one contact, C++ order and Rust owner. Source: `D:/recomp/b5-decomp/src/GameSource/Physics/VehicleManager/`.
Owners: `crates/vehicle_sim/src/race_car_contact.rs`, `traffic_contact.rs`, `takedown.rs` (geometric rungs, lead-owned), host `crates/viewer/src/traffic.rs`.

## 1. Race car vs race car (HandleRaceCarRaceCarContact @0x82642F78, CheckForAllTypesOfImpacts @0x82642E58)

C++ order (BrnVehicleManager.cpp):

| # | Step | C++ | Rust |
|---|------|-----|------|
| 0 | Entry gates: `mbSlamsAndShuntsOn` (:330), both indices in `mUsedRaceCars` | :330-331 | host (not ported) |
| 1 | Early-out: both crashing, or both network | :382-383 | `race_car_contact::pair_step` -> `PairStep::Skipped` |
| 2 | Grind pre-pass (`CheckForGrindingAndRubbing`, player involved) | :387 | not ported |
| 3 | Energy gate: `\|speedB\|+\|speedA\| < 0.44704*50` rejects everything below | :746, const :158 | `race_car_contact::energy_gate_passes` -> `PairStep::EnergyRejected` |
| 4 | Player slams AI into AI | CheckForPlayerSlammingAIIntoAI @0x8263E000, :1843 | `race_car_contact::decide` (player_slam) |
| 5 | Hitting an already-crashing car (pile-on) | CheckForHittingAlreadyCrashingCar @0x8263DAC0, :1899 | `race_car_contact::decide` (pile_on) |
| 6 | REJECT already-crashing (both pair rungs missed) | :841 | `race_car_contact::blocks_fresh_classification` (and `takedown::classify_contact` head) |
| 7 | Vertical | CheckForVerticalTakedown @0x8263D728, :1759 | `takedown::classify_contact` (vertical) |
| 8 | T-bone | CheckForTBoneTakedown :1379 | `takedown::classify_contact` (t_bone) |
| 9 | Head-on | CheckForHeadToHead :1487 | `takedown::classify_contact` (head_on) |
| 10 | Shunt / nudge | CheckForShuntAndNudge @0x8261A3A0, :1634 | `takedown::classify_contact` (shunt_or_nudge) |
| 11 | Slam and trading paint (force only, ends ladder when it passes its gates) | CheckForSlamAndTradingPaint @0x82619F30, :1680-1748 | `race_car_contact::slam_and_trading_paint` |
| 12 | Stationary target | CheckForStationaryTargetTakedown :1547 | `takedown::classify_contact` with `online = true` (stationary_target) |

Notes on the pair rungs (fixed this pass):
- Network victim in pile-on: the rung returns true BEFORE setting the crash flag (:1920-1921). `decide` now returns `Some` with no crash and no takedown. Before, it crashed the network victim.
- Player-slam and pile-on compare `mi8Last*` against `mePlayerActiveRaceCarIndex` with the console's -1 as "none". `None == None` is therefore true. The old `player?` gate is removed. The pile-on takedown no longer needs `player.is_some()`.
- Pile-on takedown is dead code as written: it needs an AI obstacle with time crashing < 0.5 s, but an AI obstacle must be > 1.0 s. Ported literally and pinned by a test.

## 2. Race car vs traffic (HandleRaceCarTrafficCarPotentialContact @0x8263FA50, DecideOutcomeOfRaceCarTrafficContact @0x825C70A0, ShouldRaceCarCrashOnCarImpact @0x825C6FF8)

C++ order (BrnVehicleManager_RaceCarTrafficContact.cpp:413-585, 590-800):
1. Race car already crashing -> CRASH_TRAFFIC only (:470).
2. Traffic car already has a check owner: player / self / network -> nothing; else CRASH_RACECAR|CRASH_TRAFFIC.
3. Checkable = not trailer and mass < 5000.
4. Impact speed = |dot(trafficVel - raceVel, normal with race Up removed)|.
5. Crash test (skipped for network race car). Scale cascade only when traffic not crashing.
6. Traffic crashing and crash -> CRASH_RACECAR. Trailer and crash -> both. Crash -> both.
7. Else slam magnitude = speed * raceMass / trafficMass; > 30 -> CHECK, else SLAM.
8. Trailer / articulated cab / not checkable: clear SLAM and CHECK. Network race car: clear CRASH_RACECAR.
9. Host-side: PredictCarCarIntersection gate, near-miss, then the check-credit (below).

Rust: `traffic_contact::decide` implements steps 1-8. Verified line by line; no discrepancies. The only change is `assert!` to `debug_assert!` on mass and normal, matching CGS_ASSERT (non-fatal).

Check credit (HandleRaceCarTrafficCarPotentialContact, :793-830): only when CRASH_RACECAR is set. Rust `traffic_contact::check_takedown_owner`.

## 3. Ladder order the host must run (single ordered ladder)

```
pair = race_car_contact::pair_step(a, b, contact, Some(player), speed_a, speed_b)
match pair:
  Skipped | EnergyRejected -> no crash, no geometric rungs, stop
  Decided(o)               -> apply o.crash_a/o.crash_b (+ takedown_a/b); stop, even if no crash
  Continue ->
    g = takedown::classify_contact(a, b, geo, online=false, t)   // vertical..shunt, REJECT crashing
    if g != None -> apply g; stop
    p = race_car_contact::slam_and_trading_paint(pa, pb, closing, PaintTuning::default())
    if p is Some -> apply p.crash_a/crash_b and p.impact/aggressor; stop
    g2 = takedown::classify_contact(a, b, geo, online=true, t)   // re-runs the first four (same None), then stationary
    apply g2
```

Required host change in `crates/viewer/src/traffic.rs` (not edited here):
1. Race-vs-rival (about :1982): replace `race_car::decide(...)` with `race_car::pair_step(...)` (speeds = `|mLastLinearVelocity|` of each car). Implement the table above. Do not fall through when `Decided` or `EnergyRejected`.
2. Player-vs-rival (about :1580 for the pair rung, :1646 for geo): the same ladder. Today the geo call runs even when the pair rung decided, and it is not energy-gated. Replace with the ladder.
3. Energy gate is missing on BOTH paths (C++ :746 gates the geometric rungs too). Today the geo call has no speed gate.
4. Paint rung is missing on both paths. Add the `slam_and_trading_paint` call between the first `classify_contact` and the `online=true` call. Its inputs: per car `no_impact_time` (`mafNoImpactTimeSeconds`), `being_slammed_by_other`, `boost`, the grinding counters. Each needs a host field that is not yet in the `Actor` / `RaceCarPhysics` mirror.
5. Pass `Some(player_index)` (not `Some(0)` hardcoded) once the player index is known. Equality against `None` is the console's -1 case.
6. Traffic check credit (`check_takedown_owner`) is applied only when CRASH_RACECAR is set, as in C++ :793 and the return at the CRASH_RACECAR test.

## 4. Not ported / uncertain

- Grind pre-pass (`CheckForGrindingAndRubbing`), the stationary-target internals, and the geometric rung internals in `takedown.rs` were not re-verified here.
- `speed_blend`: C++ uses `GetSpeedMPH * 0.447 * 0.25`; Rust uses `|velocity| * 0.25`. Equal if `GetSpeedMPH` is `|linear velocity|` in MPH. Not verified.
- `PairCar.up` is `mTransform.Up()` (the victim's yAxis); confirm the host passes the yAxis, not the velocity.
- Absent player (`mePlayerActiveRaceCarIndex == -1`): the console compares -1 == -1. The host must pass `None` for "no player", not `Some(0)`.
- Player-vs-rival: the host sets `last_attacker: None` and `time_since_contact: 100` for the player. Those values are a guess; the console's player record was not read.
