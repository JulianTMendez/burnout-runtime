# Police AI — Implementation Guide

Most Wanted (2005)-style pursuits in the Burnout Paradise runtime. Reverse-engineering evidence:
[REVERSE_ENGINEERING.md](REVERSE_ENGINEERING.md). Validation results: [VALIDATION.md](VALIDATION.md).

## Running it

```
bp-viewer --game-dir "D:\Games\Burnout Paradise" --world --drop-car --police \
          --police-tuning D:\mw-gc\extracted\ATTRIBUTES.BIN
```

(Aster Bay also works: replace `--world --drop-car` with `--aster-bay <road-network.json>`.)

| Flag | Meaning |
|---|---|
| `--police` | enable pursuits (needs `--drop-car`; Aster Bay and the retail map both work) |
| `--police-tuning <ATTRIBUTES.BIN>` | per-heat tuning from **your own** NFS Most Wanted copy (GC `GLOBAL/ATTRIBUTES.BIN`, PC v1.3 layout is the same class). Without it a labelled DESIGN fallback is used |
| `--police-heat N` / `--police-max-heat N` | starting / maximum heat (default 1 / 5) |
| `--police-career-bin N` | MW career bin for `ScaleEscalationPerBucket` (0 = 2 min per heat level) |
| `--police-car NAME` | vehicle the cops drive (default `PUSCCO01`, the Hunter Citizen police car; variants `PUSCCO0C`, `PUSCCO0G`, `PUSCCOA2`, `PUSCCOA3`) |
| `--police-start` | start a pursuit immediately |
| `--police-spikes` | let roadblocks carry spike strips (off by default) |
| `--police-radio <dir>` | MW police radio chatter from **your own** copy: the folder with `COPSPEECH_EN.EVT/.IDX/.BIG` (`SOUND/SPEECH` on the disc) |
| `--police-overlay` | debug overlay on from the start |
| `--police-seed N` | deterministic pursuit decisions |
| `--police-playtest <report.json>` | headless real-physics pursuit playtest (retail map or Aster Bay) |
| `--police-career <file>` / `--police-no-career` | Blacklist career save (default `%LOCALAPPDATA%\BurnoutRuntime\police-career.json`) |

Keys: **F9** toggles the AI debug overlay (state, heat, bounty, timers, every unit's goal and target,
roadblocks, CPU, and a top-down radar with each cop coloured by goal and a dotted line to its
navigation target), **F10** starts a pursuit.

A pursuit starts when a patrol car **sees** you (line of sight through the real collision world)
speeding above 33 m/s, or when you hit a police car.

## Architecture

```
crates/bp_police (pure logic, no rendering/physics)          crates/viewer
┌───────────────────────────────────────────────┐            ┌─────────────────────────────────────┐
│ PursuitDirector (director.rs)                 │  orders    │ police.rs  PoliceHost               │
│  ├ HeatManager (heat.rs)                      │──────────▶ │   samples player + cops each tick,  │
│  ├ PursuitPerception (perception.rs)          │            │   LOS = collision raycasts,         │
│  ├ BustManager (bust.rs)                      │  spawns    │   visibility = chase camera,        │
│  ├ PursuitStateMachine (state.rs)             │──────────▶ │   spike strips → tyre punctures,    │
│  ├ Bounty (bounty.rs)                         │            │   HUD + F9 overlay                  │
│  ├ PoliceDispatch (dispatch.rs)               │ snapshots  │ traffic/police.rs                   │
│  ├ RoadblockManager (roadblock.rs)            │◀────────── │   cops = traffic Actors (role       │
│  ├ PoliceGoalPlanner (planner.rs)             │            │   Opponent) with faithful physics   │
│  └ PoliceVehicleAI per unit (unit.rs)         │            │   cars; driven by bp_ai::AiDriver   │
│ tuning.rs + tuning/vault.rs (ATTRIBUTES.BIN)  │            │   over an A* route, or direct       │
│ road.rs (RoadGraph), road_build.rs            │            │   pursuit steering close in         │
└───────────────────────────────────────────────┘            └─────────────────────────────────────┘
```

* **Police cars are real vehicles.** Each is a `traffic::Preview` actor with its own
  `vehicle_sim::car::Car` (the same faithful model the player and race rivals use). Collisions,
  impulses, deformation, damage, glass, crashes and takedown credit all go through the existing
  rival code paths. Nothing is teleported in view: spawns and despawns are requested by dispatch only
  at points the chase camera cannot see; a crashed cop stays a wreck (no reset-on-track for police).
* **Driving** reuses the retail race AI: `bp_ai::router::find_route_between` (A* over AI sections),
  `AiDriver` (racing line, 17-ray steering fan with traffic avoidance, PID steering, braking, stuck
  behaviours). Within 30 m of its target, or when the order says `direct` (ram, box-in), a unit
  steers straight at the point.
* **Aster Bay** has no AI.DAT: `bp_police::road_build` converts the authored road network
  (1,178 nodes / 2,370 edges / 536 km) into ~22k retail-shaped AI sections (quads, portals,
  junction sections, no-go kerb lines), so the same A*/racing line/driver run there. In Aster Bay the
  traffic `Preview` runs in *police-only* mode (no retail lanes are streamed).

## Boost ramming (DESIGN, a deliberate change from both games)

While the player is boosting (the boost bar's own "boosting" state, so an empty bar gives nothing), a contact
with a police car is judged differently (`traffic.rs`, `police_ram_rules`):

* the player's body is 6x heavier for that contact's impulse solve (`BOOST_RAM_MASS_SCALE`, inverse inertia
  scaled to match and restored exactly), and that mass is what the crash and takedown tests see;
* the player takes no damage, crash or takedown from it (police grinding included);
* a police car hit at 8 m/s closing or more (`BOOST_RAM_PLOW_SPEED`) is wrecked, parked roadblock cars included,
  and the player is credited with the takedown.

Without boost the ordinary rules apply: a roadblock is a row of heavy parked cars.

## Tailing (DESIGN, a deliberate change from MW)

The host records the player's driven line (`bp_police::trail`, a point every 2.5 m, the last 600 m). While a
pursuit is live, a chasing unit (pursuit, intercept, ram, box-in, support, regroup, investigate) that is within
12 m of the line (25 m once it is following) and facing along it follows the line itself instead of the director's
target: it steers at a point 12-35 m further along, at the player's speed plus a catch-up term, capped so it can
brake for every bend the player took, and boosts to close a gap over 45 m on a straight. Within 18 m of the player
the director's own close-range orders (ram, box-in, bust) take over again. Searching cops do not use the line, so
the player can still escape by getting out of sight and away. Retail heat-1 playtest, evade phase: cops within
50 m for 108 cop-seconds (was 1), mean cop speed 88 km/h (was 65), the player busted at 97 s instead of escaping.

## High-heat fury and tough cop cars (DESIGN)

`tuning::fury(heat)` is 0 at heat 1 and rises to 1 at heat 4+. With it: the ram range grows from 25 m to 60 m and
up to 4 units ram at once (not just the closest); rammers ask for up to twice the speed bonus and boost in; units
ahead of the perp come straight at it head-on, flat out, boosting; the tail chase catches up harder and boosts at
gaps from ~16 m. Retail heat-5 playtest: cops crashed out 4 -> 0, the autopilot perp busted at 47 s (was never in
the 120 s chase phase).

Cop cars (`traffic.rs`): never crashed by traffic (3x mass against it, a quarter of the damage), a world hit needs
twice the ordinary crash delta-v to end the chase, and `traffic::police::keep_upright` damps roll and pitch and turns
a roll past ~15 deg back upright, so kerb strikes no longer flip them. A boosting player still wrecks them (see
Boost ramming).

## Reinforcements enter from behind (DESIGN) and sirens

MW (`AICopManager::SpawnPursuitIVehicle`, AICopManager.cpp:855-985) places a pursuit reinforcement at the perp's
seek-ahead distance rotated 60 deg to one side (a side road ahead), facing the perp, else in a 190 m circle centred
200 m ahead; only when no spot ahead works does `SpawnVehicleBehindTarget` drop one 15 m behind. Here a chase
reinforcement is instead placed on the player's own driven line 100-200 m behind them, out of the chase camera's view,
moving at up to 35 m/s, so cops run the player down from behind (the MW placement made the chase feel like an ambush
ahead). Roadblocks still go ahead. The head-on charge for intercepting units was removed. Retail heat-4 playtest: of
the cops within 100 m of the moving player, 77% are behind it.

Sirens (`audio.rs`, `update_sirens`): Burnout's own emergency-vehicle bank `SOUND/AEMS/BOOST_BANK_SIREN.BUNDLE`; its
authored loop (4th sample, 0.32 s at 44.1 kHz, a yelp sweeping ~440-880 Hz, found by its EAAC loop flag) plays on
three voices assigned to the nearest cops with lights on, panned and attenuated by distance. Android needs the decoded
loop in its audio cache: `bp-audio-check --game-dir <BP> --prepare-siren --output <dir>` and copy the new
`<hash>/decoded.wav` into `/sdcard/BurnoutRuntime/audio-v1/`.

## Police radio (MW speech)

`audio/mw_speech.rs` ports the parts of EA's SPCH chooser that MW links in (decompiled from NFSMWRELEASE.ELF with
Ghidra; layouts in the module docs): event database lookup, weighted sentence order (`multiple` = powers of 4, read
from .data 0x80451F08), sentence frequency, phrase bank / speaker sub-bank, sample-parameter matching against MW's
CSIS enum bit masks, and the per-bank repeat queue. Each sample is an EA SCHl MicroTalk stream in the BIG, decoded
through the same vgmstream/PCM-cache path as the Burnout audio. `police_radio.rs` maps the director's events to MW
speech events (DESIGN, after MW's PursuitFlow/RoadblockFlow): Spotted + InitPursuit + dispatch escalation at the
start, LostVisual / RegainVisual / LostSuspect, CallForBU + dispatch backup update, CallForRB, RBEngage (rammed or
spikes), UnitDisabled, IntentToRam, CollWorld_Civi (traffic hit), dispatch HeatJump, BullhornArrest + Arrest +
dispatch reply, and the dispatch time-out on escape; one call at a time, per-call cooldowns, stale calls dropped.
Voices follow MW's `SoundAI`: chasing cops 3-5, roadblock cops 6-8, dispatch 1. All 18 calls resolve against the
retail data (`mw_speech::tests::retail_cop_speech_resolves_the_radio_events`, ignored without the files). Not
modelled: sentence-rule callbacks (MW's return 0), cross-phrase match parms, cycle bits.

Android: `bp-audio-check --game-dir <BP> --prepare-police-radio <speech dir> --output <dir>` decodes the 1,321 lines
the radio can use; copy each `<hash>/decoded.wav` into `/sdcard/BurnoutRuntime/audio-v1/` and the three COPSPEECH files
to the phone, then pass `--police-radio <phone dir>`.

## Pursuit-spec cop cars (DESIGN, MW-derived factors)

`traffic::police::pursuit_spec`: every cop car gets x1.5 engine torque and boost acceleration and x1.2 top and boost
speed (MW's pursuit multipliers on planned acceleration / top speed, `GetIsAJerk`), x1.15 tyre grip (MW's
`Tweak_OverSteerGripCorrection`) and x1.5 down force. They boost freely while behind (MW cops have unlimited NOS) and
ask for MW's catch-up speed: the perp's plus 0.556 m/s per metre of gap (`GetPotentialSpeed`, `KPH2MPS(200) * 0.01`).
MW also caps a chasing cop at its class's `MAXIMUM_AI_SPEED` (200 km/h in the retail data; only 220 km/h for a "jerk",
which MW flags for a perp circling the cops, not for one fleeing fast), so in MW a fast enough player outruns them;
that cap is deliberately not used. Retail heat-4 playtest: top cop speed 167 -> 228 km/h, player contact 566 -> 887
ticks (the playtest autopilot drives at ~160 km/h without boost, so it does not exercise flat-out boosting).

## Pursuit-start camera and sight

`pursuit_cam.rs`: when a pursuit goes Active, the camera cuts to the cop that started it for MW's pursuit-start window
(`CameraAI::Director::PursuitStart`, 2.5 s; `EndPursuitStart` cannot cut it before 0.5 s; constants read from the ELF).
MW's cop-tracking mover and moment time scale are paired-single code Ghidra cannot decompile, so the shot is DESIGN: a
low camera ahead of and beside the cop's nose (on the player's side), dollying in while the field of view narrows 55 to
28 deg, the game at 0.35x easing back to real time over the last 0.7 s, ray-tested against walls. Crash and takedown
cameras take precedence.

Sight (DESIGN changes to MW's rules): the pursuit counts the perp as lost only after 2 s unseen
(`perception::LOST_VISUAL_DELAY`; MW's 0.29 s, kept for the bust rule, is when its meter starts dropping); a cop within
30 m always knows where the perp is; and a second sight line to the perp's roof counts, so a kerb or crest between the
bodies does not hide the car.

## Unsticking

A unit asked to move that is throttling under 1.5 m/s for 0.8 s (a wall, a stalled car) backs out
(`traffic/police.rs`, `Escape`): brake held (the sim engages reverse after 0.25 s standing still, and in reverse
gear brake drives backwards) with the steering that swings the nose toward its target, for 1.5-2.5 s or 5 m,
then 1 s of full-lock forward drive, then normal control on a fresh route. Repeated failures alternate the
side. Parked roadblock units and a unit within 8 m of its target (pinning the perp) never back out.

## MW parity pass (audit)

Checked against the MW decompilation; what was missing and is now in:

* **Heavy support** (`bp_police::support`, MW `RequestGroundSupport` / `UpdateSupportCops` / `GroundSupportRequest`):
  every 10 s after `MinimumSupportDelay`, with no roadblock up, one roll against `HeavySupportOptions`. `RAM` sends two
  SUVs from ahead (`AIGoalHeadOnRam`: 100 km/h at the perp, 60 mph start, 3 s acquire delay); `HEAVY_ROADBLOCK` asks
  for a four-SUV roadblock without spikes. The request's `Duration` runs from the request; when it ends the SUVs
  become ordinary cops; out of sight for 7 s or a collapse sends them away (`StartFlee`). SUVs are the police car
  with 2.5x mass against the player (DESIGN). Leader support (Cross) and E-brake strategies are not in the heats used.
* **Hit and run** (`kInfraction_HitAndRun`): a cop that sees the player hit traffic starts a pursuit.
* **Search speeds**: `SearchModeHwyMPH` on fast AI sections (speed band 3-4, DESIGN), `SearchModeCityMPH` elsewhere.
* **Cop taken out** (`PursuitBoard::SetNumCopsDestroyed`, `IncNumCopsDestroyed`): no takedown camera, sound or
  Burnout caption for a cop; the pursuit HUD shows "COP TAKEN OUT +bounty" with MW's destroy bonus multiplier (x2,
  x3 inside `DestroyCopBonusTime`). MW's points are the cop class's `RepPointsForDestroying` (not loaded): the
  displayed value is the cost to state of a destroyed cop (DESIGN).
* **Patrols drive with traffic**: a patrol (lights off) follows a traffic lane probe, queues behind cars.
* **Catch-up assist** (DESIGN): a pursuing cop more than 25 m behind is pushed toward its asked speed (9 m/s^2).
* **Boost scrapes**: a boosting player only wrecks a cop it drives into at 12 m/s or more; a cop scraping the player
  is judged at the cars' own masses.

Not done: the helicopter (no helicopter vehicle in the runtime), pursuit breakers, hiding spots (MW map zones).

## Crash drive-away (Burnout, not MW)

`ActiveRaceCar::IsDriveableAfterCrash` in free burn: when the crash ends, an upright car that is not wrecked keeps its
place and dents and drives on (`ResetRaceCar` with no transform or deformation reset). Wrecked: crushed past the
car's drive-time deform limits (`UpdateDeformedBBox` vs `CalculateDriveTimeLimits`), a wheel twisted or torn off, or the
host damage model's wreck. Everything else gets the standard reset.

## Pursuit state machine

`IDLE → DETECTED → ACTIVE → EVADING → SEARCHING ⇄ COOLDOWN → ESCAPED`, any live state `→ BUSTED`.

| State | MW phase | Enter | Leave |
|---|---|---|---|
| Idle | no pursuit | start / re-arm | a cop sees an infraction, or the player hits a cop |
| Detected | `PursueAtHeatLevel` | infraction | a cop sees the perp → Active; unseen → Evading |
| Active | `PS_INITIAL_CHASE`, perp in sight | seen within 0.29 s | unseen 0.29 s → Evading |
| Evading | pursuit meter lost | unseen | seen → Active; unseen 7 s + 2.5 s dwell → Searching/Cooldown |
| Searching | `PS_COOL_DOWN`, a unit near last known position | cooldown starts | no unit near → Cooldown; seen (after dwell) → Active |
| Cooldown | `PS_COOL_DOWN` | as above | evade meter (evadetimeout) full → Escaped |
| Escaped | `PS_EVADED` | | re-arm after 8 s |
| Busted | `mIsPerpBusted` | bust timer > 5 s | re-arm after 8 s |

## Unit goals

| Goal | Activation | Execution | Exit |
|---|---|---|---|
| PATROL | state Idle | wander the road graph at 14 m/s | pursuit starts |
| INVESTIGATE | Detected, perp unseen | drive to believed position | perp seen |
| PURSUIT | nearest unit behind the perp | trail a few m behind at perp speed (reaction delayed by `SpeedReactionTime`) + catch-up | another role applies |
| INTERCEPT | unit ahead or alongside | lead the perp (time-to-intercept ≤ cap) projected along the road | falls behind |
| RAM | nearest unit < 25 m with perp in sight; formation finisher; collapse; perp stopped/slow | aim at predicted perp position, perp speed + bonus, full aggression, direct steering | out of range / finisher ends |
| BOX_IN | formation slot (BOX_IN, ROLLING_BLOCK, PIT, HERD…) | hold the slot in the perp's frame, speed-matched (tightness scales gain) | formation ends |
| BLOCK_ROUTE | unit > 80 m ahead on the perp's route; roadblock cars | park across the predicted road, hold | perp passes / released |
| SUPPORT | extra trailing units | stagger behind the lead | role change |
| REGROUP | > 250 m away or facing wrong way behind | rejoin via road | close again |
| SEARCH | Searching / Cooldown | distinct search points per unit around the last known position | perp seen / pursuit over |
| DISENGAGE | Escaped / Busted / wrecked | drive away, lights off; dispatch despawns out of sight | — |
| RECOVER | crashing or stuck > 2 s | hold 1 s, then drive to nearest road centre at 6 m/s | moving again |

Anti-oscillation: 1.5 s minimum time in a goal (RECOVER/DISENGAGE and formation assignments
pre-empt); two units never share a target within 6 m; slower units ahead are overtaken with a 3.5 m
lateral offset.

## Heat (retail data when `--police-tuning` is given)

| Heat | Cops | Evade s | Roadblock % | Spike % | Formations |
|---|---|---|---|---|---|
| 1 | copmidsize ×4 | 20 | 0 | 0 | ROLLING_BLOCK |
| 2 | copghost ×5 | 45 | 10 | 0 | BOX_IN |
| 3 | copgto ×7 | 75 | 25 | 0 | BOX_IN, PIT, ROLLING, HERD |
| 4 | copgtoghost ×8 + heli | 90 | 30 | 70 | all |
| 5 | copsporthench ×10 + heli | 120 | 40 | 80 | all |

Heat level rises every `TimePerHeatLevel × ScaleEscalationPerBucket[bin]` seconds of pursuit (2 min at
bin 0). Helicopters are not implemented (no helicopter vehicle/physics in the runtime); the
heli rows are ignored.

## Tests

* `cargo test -p bp_police` — unit tests for every module, retail tuning comparison
  (`tests/tuning_retail.rs`, skips without the file), tactics, dispatch/roadblocks, state machine and
  `tests/scenarios.rs` (deterministic end-to-end pursuits: detection, bust, search → escape, heat
  escalation, roadblock placement, replay determinism).
* `cargo test -p vehicle_sim --test spikes` — spike strip sweep and puncture handling.
* `bp-viewer ... --police --police-playtest report.json` — headless real-physics playtest.
