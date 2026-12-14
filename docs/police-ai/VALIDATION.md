# Police AI — Validation Results

Two kinds of evidence:

1. **Logic tests** (`cargo test -p bp_police`, 99 tests, all passing). These are deterministic: units are
   moved by a kinematic stand-in, so they prove pursuit *decisions*, not driving.
2. **Real-physics playtests** on the **retail Paradise City map** (`bp-viewer --world --drop-car --police
   --police-tuning ATTRIBUTES.BIN --police-playtest <report>`). The player car is driven by a route
   autopilot over AI.DAT; every cop is a faithful `vehicle_sim` car driven by the retail `AIDriver`;
   live retail traffic is on. Nothing on the police side is scripted. Reports: `logs/police/retail-heat1.json`,
   `logs/police/retail-heat4.json` (retail tuning from the user's GC `ATTRIBUTES.BIN`, sha1 `1571492d…`).

## Brief §10 checklist

| # | Requirement | Evidence | Result |
|---|---|---|---|
| 1 | Police detect the player and initiate pursuit | retail heat 4: 2nd pursuit started by a cop **witnessing** speeding 9.2 s after the bust grace; heat 1/4: Detected → Active at 2.8 s; `tests/scenarios.rs::speeding_past_a_patrol_starts_a_pursuit_and_units_converge` | PASS |
| 2 | Police navigate multiple intersections | retail chases of 130–200 s across ~1.5 km legs with cops averaging 36–60 km/h and keeping within 50 m of the player for most of the chase (heat 4: 162 cop-seconds within 50 m); A* over AI.DAT through junctions | PASS (observed, not per-junction instrumented) |
| 3 | Coordinated interception | planner assigns distinct roles (`tests/tactics.rs`: ≥3 distinct goals, no two targets within 6 m); formations from retail `CopFormations` | PASS (logic); real-physics formation quality not separately measured |
| 4 | Police collide with the player using real physics | retail heat 4: 1,509 player–cop contact ticks from runtime `VehicleCollision` events; player crashed 4×; 11 cops taken down (crashed out by Burnout crash physics) | PASS |
| 5 | Heat escalation increases difficulty | retail heat 4 → 5 at 120 s (retail `TimePerHeatLevel × ScaleEscalationPerBucket[0]` = 120 s); units 2 at heat 1 vs 8 at heat 4; roadblocks only from heat 2 (retail probability 0 at heat 1) | PASS |
| 6 | Reinforcements without obvious pop-in | spawns only at points the chase camera cannot see (frustum + collision raycast), 150–400 m away; recycling only of unseen cars | PASS by construction; not verified visually |
| 7 | Roadblocks on valid connected roads | retail heat 4: 3–4 roadblocks per run, 250 m ahead along the predicted route, never on a junction, on ≥40 m segments; cars stand on the real road surface | PASS |
| 8 | Spike strips have gameplay effects | retail heat 4 (run 2): roadblock 3's strip punctured all 4 player tyres via `vehicle_sim::spikes`; `tests/spikes.rs`: 4 flat tyres cut 10 s top speed 49 → 26 m/s, a left-side puncture pulls the car 3.7 m left in 3 s | PASS |
| 9 | Police search the last known position | Evading → Searching transitions in every heat-4 run; SEARCH goals spread over distinct points around the last known position (`tests/tactics.rs`) | PASS |
| 10 | The player can escape | retail heat 1: escaped twice (20 s and 53 s pursuits, bounty 10,450 / 69,250); `tests/scenarios.rs::outrunning_the_cops_leads_to_search_then_escape` | PASS |
| 11 | The player can be busted | retail heat 1 and 4: busted (heat 4: 131 s pursuit, bounty 217,000); never instantly (`a_stopped_perp…_busted_but_not_instantly`, bust ≥ 5 s hold) | PASS |
| 12 | Recover from collisions / blocked routes | RECOVER goal on stuck > 2 s (`tests/tactics.rs`); AIDriver's own stuck/turn-around behaviours | PARTIAL: recovery events not counted in the playtest |
| 13 | Pursuits survive streaming boundaries | police actors own physics cars, which the traffic hull culling never removes; retail chases crossed many traffic cells over 1.5 km legs | PASS (observed) |
| 14 | Bounty updates and persists | bounty = MW cost-to-state + rep points every 10 s (`bounty.rs`); career save (`career.rs`, atomic JSON, `tests/career.rs` round-trip) | PASS (unit-tested; playtests run without a career so they never touch the player's save) |

## Performance (retail map, release build)

| Run | Max units | AI tick mean / max | Host tick incl. spawns mean / max |
|---|---|---|---|
| heat 1 | 2 | 0.010 / 1.99 ms | 0.020 / 9.1 ms |
| heat 4 | 8 | 0.17 / 29.5 ms | 0.21 / 38.8 ms |

The AI averages well under 1% of a 16.7 ms frame. Spikes come from route re-planning (A*) and car spawns
(the car is cloned from a prewarmed prototype; the remaining cost is actor/template set-up). Budget: MW's
8-car platform limit (`mPlatformBudgetCopCars`), enforced by recycling the lowest-priority unseen cop.

## Defects found by the playtests and fixed

| Found | Fix |
|---|---|
| no cop could spawn in a police-only fleet (lane probe borrowed a race car's empty axle frame) | probe uses a traffic vehicle template |
| a raised pursuit with no cop in sight was "escaped" | Detected waits for the first sighting (lapses after 90 s) |
| sightings made while idle counted toward evading a new pursuit | fresh sight timers on every new pursuit (MW starts at −5 s) |
| destroyed cops re-counted in later pursuits | wrecks are credited once |
| 61 ms spawn hitch | prewarmed, cloned police car prototype |
| no roadblocks ever (MW 40 m segment rule applied to one short section; pool exhausted by chasers) | segment = junction-to-junction run; MW recycling (`UpdateCopPriorities`) makes room |
| roadblock cleared the tick after placement | "far" cleanup only for passed / stale blocks |
| spike strips 4 m above the road never hit | strips and spawns snapped to the real road surface |
| 4 flat tyres locked the car for good | blown-tyre brake applied as drag (0.15), not full pedal |
| cops falling through Aster Bay geometry | removed as lost when falling with no surface below |
| frame cost grew with play time: per simulated second 0.17 s -> 2.0 s of CPU over an 8-minute heat-4 soak (`BP_POLICE_SOAK=1`); the phone lagged after a few minutes | three leaks: wrecked cops were never despawned (the director handed dispatch only live units, so its wreck rule never ran; 34 police cars after 8 min), traffic cars that drove into a hull that stays loaded were never removed (79 -> 328 cars), and every struck traffic car stayed a full physics body for good (per-tick ground queries and pair tests; the traffic step grew twenty-fold). Fixes: dispatch sees wrecks (removed 10 s out of sight, 45 s regardless), traffic past a 90-car budget is culled beyond 260 m, struck traffic bodies are cleared 20 s after they became bodies beyond 80 m (45 s regardless). After: flat 0.5-0.7 s per simulated second from 2 to 8 minutes, ~80 traffic cars, <= 8-12 cops, 10-20 bodies |
| cops pressed into a wall at low speed never reversed | host reverse-out manoeuvre (see IMPLEMENTATION.md, Unsticking): 73-79 back-outs per 8-minute soak, all first attempts (each unit drove off afterwards) |

## Known limitations

* Cops drive the Hunter Citizen (`PUSCCO01`, VEHICLELIST display name "Hunter CITIZEN"; configurable with `--police-car`). No siren audio or animated lightbar.
* Helicopters (retail heats 4+) are not implemented: no helicopter vehicle or flight model in the runtime.
* Hidden zones (MW `TimeToHideInZone`) are not modelled: there is no hiding-spot data.
* The pursuit meter flips Active ↔ Evading quickly in dense streets (MW's 0.29 s lost-sight threshold); behaviour is per source, HUD may want smoothing.
* Police start a pursuit on speeding (> 33 m/s seen) or contact; Burnout has no speed limits/infraction data, so this rule is DESIGN.
* Blacklist rival challenges are tracked by the career module but not yet wired to launching a Burnout race event.
* Aster Bay: works (sections generated from the authored network), but unbarriered edges let cars fall off; it was set aside in favour of the retail map for now.
