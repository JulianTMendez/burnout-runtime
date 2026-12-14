# Police AI — Reverse-Engineering Findings (Phase 1)

Reference for an independent Rust implementation of NFS Most Wanted (2005)-style
pursuits in this runtime. No MW code or assets are imported; MW source is read for
*behaviour* only.

**Verification legend**

| Tag | Meaning |
|---|---|
| **SRC** | Read in the dbalatoni13/nfsmw decompilation source (path + line given). Reconstruction, not guaranteed byte-matched to retail. |
| **SRC✓** | As SRC, and re-checked by hand during write-up. |
| **HDR** | Declaration/accessor only — no body, no values. |
| **NOTE** | Claimed in MWEncyclopedia / nfsmw-re prose; not checked against source or binary. |
| **MISSING** | Not found anywhere; needs original game data or disassembly. |
| **DESIGN** | Our approximation (no verified source). |

MW source paths below are relative to `nfsmw/src/Speed/Indep/Src/`.

---

## 0. Reference repositories & target build

| Repo | Target | Police AI content |
|---|---|---|
| dbalatoni13/nfsmw | Decomp; primary target `GOWE69` (GameCube USA Rev 0, `main.dol` SHA1 `9619ba57c9919f95f7f2ac951a2166a3517f91e3`); also X360 Oct-2005 proto, PS2 Alpha 124, PS2 Black Ed., PC 1.3 | **Real C++ bodies**: `AIPursuit.cpp` (2853 l), `AICopManager.cpp` (2284 l), `AIVehicleCopCar.cpp`, `AIVehiclePursuit.cpp`, `AIRoadBlock*.cpp`, `AIGoal.cpp`, `Actions/*` |
| s-b-repo/nfsmw-re | PC `speed.exe` v1.3 | SDK headers + notes with PC addresses (NOTE) |
| TsyVM/MWEncyclopedia | PC v1.3 | Prose (C14, C46–C49 chapters) (NOTE) |
| madelrandel-blip/NFSMW-Recompiled | X360 PAL-Spain static recomp | No police source |
| victorgbd/NFSMW-Recompiled-Mobile | X360 recomp (Win/Android) | No police source |

**Needed from the user's copy:** `GLOBAL/attributes.bin` (tuning tables, see §5)
— GOWE69 preferred to match the decomp; PC v1.3 acceptable. Game files must stay
outside any git tree.

---

## 1. Individual cop AI (Agent A)

### 1.1 Goal → Action architecture — SRC
- Each AI vehicle holds one **goal**; a goal owns a list of **actions**; each tick
  `AIGoal::ChooseAction` scores actions (`AIACTION_SCORE_LOW 0.0` … `HIGH 1.0`,
  `AI/AIAction.h`) and runs the winner via `BeginAction/FinishAction`.
- Goal factories (`AI/Common/AIGoal.cpp`): `AIGoalPursuit` :151, `AIGoalRam` :209,
  `AIGoalPit` :232, `AIGoalPullOver` :255, `AIGoalHeadOnRam` :271,
  `AIGoalStaticRoadBlock` :298, `AIGoalFleePursuit` :318, `AIGoalHeliPursuit` :339,
  `AIGoalHeliExit` :360, `AIGoalRacer` :391, plus None/Traffic/Patrol/StopShort.
- `AIGoalPursuit` action stack: `PursuitOffRoad`, `Race`, `Traffic` (non-player),
  `TooDamaged`, `GetUnstuck`, `Airborne`.
  `AIGoalRam` = `Ram` + same fallbacks. `AIGoalHeadOnRam`: in-position offset
  (0,0,−3) + `HeadOnRam`. `AIGoalStaticRoadBlock`: only `StaticRoadBlock`.
- Actions present (`AI/Actions/`): Race, Ram, HeadOnRam, PursuitOffRoad,
  StaticRoadBlock, HeliPursuit, HeliExit, JackKnife, GetUnstuck, Airborne,
  TooDamaged, StopShort, Strafe, Spline, Traffic.
- **PIT and BOX_IN are formations, not actions** (no `AIActionPit/BoxIn` class).

### 1.2 Road positioning — SRC
- Cops navigate with `WRoadNav`, `SetPathType(kPathCop)`, `SetNavType(kTypeDirection)`
  (`AICopManager.cpp`, `GetSpawnPositionAheadOfTarget`).

### 1.3 Not yet read (gaps)
- Intercept/prediction maths in `AIActionRam`, `AIActionHeadOnRam`, `AIVehicleCopCar`.
- Bodies of `AIActionGetUnstuck`, `AIActionJackKnife`, `AIActionAirborne`.
- `AIGoalHeliRoadBlock` is string-only (`AIVehiclePursuit.cpp:89`) — MISSING body.
- nfsmw-re PC addresses (`SetAICopPursuitGoal @0x42ab80`, `CreateAIActionRam @0x43b9b0`,
  `CreateAIGoalPit @0x43fe90`) — NOTE.

---

## 2. Pursuit director & heat (Agent B)

| Finding | Value | Source |
|---|---|---|
| Pursuit update loop | `AICopManager::UpdatePursuits` walks pursuits → `ShouldEnd` / `UpdateSupportCops` / `CopRequest` under `mMaxActiveCopCars` / `RequestRoadBlock` | SRC `AICopManager.cpp:1824` |
| Cop spawn distance | min **150 m**, max **400 m** | SRC✓ `AICopManager.cpp:257-258` |
| Heat floor | `PursueAtHeatLevel(min)`: raises heat to ≥ min then `LockInPursuitAttribs()` | SRC `AICopManager.cpp:2098` |
| Lock-in | `mNumCopsRequiredToEvade = FullEngagementCopCount`, `mNumCopsToTriggerBackupTime = NumCopsToTriggerBackup`, `mCoolDownTimeRequired = evadetimeout` | SRC `AIPursuit.cpp:723` |
| End condition | target invalid, `mEvadeLevel >= 1.0`, or `PS_EVADED`; busted/bailed end only once `GetNumCops()==0` | SRC `AIPursuit.cpp:2139` |
| **Bust timer** | `kBustedTimeout = 5.0 s`, `kBustedCopDistance = 15 m`. Fill `dT*0.25` while a cop is in range, the perp is in sight (seen within 7 s) and slower than `BustSpeed` (**km/h**, `KPH2MPS` at `:1887`); decay `dT*-0.5` otherwise; busted when `mBustedTimer > 5.0`. **Correction:** the ×4 build / ×6 distance path applies when the perp is `INVULNERABLE_FROM_MANUAL_RESET` (`:1891-1909`), not when a lightbar flashes — our lights rule is DESIGN | SRC✓ `AIPursuit.cpp:1607-1608, 1887-1940` |
| Bust UI fraction | `TimeUntilBusted()`; −1 when evade level ≥ 0.05 | SRC `AIPursuit.cpp:2651` |
| ⚠ Conflict | Encyclopedia states bust radius 15/90 m, hold 3.0 s | NOTE — resolve against data |
| **Bounty (cost to state)** | copsDestroyed×5000, heliSpawns×2000, roadblocks×500, copsDamaged×250, trafficHit×500, spikeStrips×250, heliSpikes×225, copCarsDeployed×250, supportVehicles×450, + propertyDamage | SRC✓ `AIPursuit.cpp:733` |
| Backup / heli requests | `CopRequest()` gated by `SearchModeHeliSpawnChance`, `MinimumSupportDelay` | SRC `AIPursuit.cpp:2356` |
| Roadblock request | `roadblockprobability` when perp in sight, else `SearchModeRoadblockChance*(radius-d)/radius`; 8–12 s cooldown | SRC `AIPursuit.cpp:2459` |
| Search/cooldown internals | evadetimeout ↔ `mEvadeLevel`, `SearchModeCityMPH/HwyMPH` in `AIPursuit::OnTask` | SRC exists `:1619`, **not yet read** |

### 2.1 Formations — SRC
`enum FormationType { PIT=1, BOX_IN=2, ROLLING_BLOCK=3, FOLLOW=4, HELI_PURSUIT=5, HERD=6, STAGGER_FOLLOW=7 }`
(`AI/aireflectedtypes.h`). `AIPursuit::InitFormation` (:980) builds the formation
classes defined at `AIPursuit.cpp:160-417`.
- `PitFormation` (:384): offsets (±4, −2.7), goal `AIGoalPit`, `SetMaxCops(1)`,
  `SetHasFinisher(true)`, time-to-finisher 1.2 s.
- Goal assignment to cops: `AssignCopOffset`, `AssignClosestOffsets` (:1095),
  `EvenOutOffsets` (:1047), `UpdateFormation` (:1340) — exist, bodies not fully read.
  This is the mechanism by which **the director assigns distinct offsets/goals per
  cop** (so cops don't all target the same point).

### 2.2 Attribute schema — HDR (values MISSING)
`Generated/AttribSys/Classes/pursuitlevels.h`: `cops[3]` (CopCountRecord),
`heliLOSdistance`, `roadblockhelichance`, `roadblockprobability`, `SirenMaxYelpTime`,
`SearchModeRoadblockChance`, `SearchModeRoadblockRadius`, `HeliFuelTime`,
`FullEngagementCopCount`, `TimeBetweenHeliActive`, `TimePerHeatLevel`,
`TimeBetweenCopSpawn`, `NumCopsToTriggerBackup`, `BackupCallTimer`, `evadetimeout`,
`BoxinDuration`, `BoxinTightness`, `RollingBlockDuration`, `RollingBlockTightness`,
`CollapseSpeed`, `CTSFor911`, `MaxCopsCollapsing`, …
`pursuitsupport`: `AirSupportOptions`, `HeavySupportOptions`, `LeaderSupportOptions`,
`MinimumSupportDelay`. `pursuitescalation`: `heattable`, `racetable`,
`supportracetable`, `supporttable`. Cop vehicle classes (NOTE): copmidsize, copsport,
copsuv, copcross, copheli, cop1.

---

## 3. Roadblocks & spike strips (Agent C)

- `AIRoadBlock` (SRC `AI/Common/AIRoadBlock.cpp`): `AddVehicle`,
  `AddSmackable(IPlaceableScenery*, bool isSpikeStrip)`, `RemoveVehicle`,
  `ReleaseAllSmackables`, `GetMinDistanceToTarget`, `GetNumCops`.
  Layout tables in `AIRoadBlockSetups.cpp` (269 l, not yet transcribed).
- **Placement** (SRC✓ `AICopManager::CreateRoadBlock` :1100): nav forward
  `kRoadBlockAheadDistance = 250 m` along the perp's road with a cookie trail,
  `kPathCop`; reject segment if `!IsTrafficAllowed()`, `IsDecision()` (junction), or
  `GetLength() < 40 m`.
- **Spike strip** (SRC✓ `Physics/Behaviors/SpikeStrip.cpp`): `OnCollide` iterates
  wheels of any `ISpikeable`; grounded wheel with `TIRE_DAMAGE_NONE` is swept as a
  thin box (x 0.15, y=z=wheel radius) along velocity·dT; on hit → `Puncture(i)`.
- `AIPursuit::SpikesHit` (:2791) pulls up to 3 nearby roadblock cops into the chase.
- Roadblock despawn: `AICopManager::UpdateRoadBlocks` (:1970) — not yet read.
- Helicopter: `AIVehicleHelicopter.cpp` (514 l) — not read; out of initial scope.
- `ApplyBreakerZones` (PC 0x42E930) — NOTE; separate "breaker" mechanic.

---

## 4. Burnout runtime integration audit (Agent D)

Paths relative to `D:\burnout-runtime\crates`.

| Need | Existing implementation | Status |
|---|---|---|
| Vehicle control input | `vehicle_sim/src/car.rs:192` `Controls{gas,brake,steering,handbrake,boost}`; `Car::step` :1041 | Functional — reuse |
| Multi-car physics | Rivals each own a faithful `Car` (`viewer/src/traffic.rs`, `rival_car` :3430) | Functional — reuse |
| AI driver | `bp_ai/src/driver.rs` `AiDriver` :252, `update` :374, `is_stuck` :525; steering fan, racing line, aggression, reset | Functional — reuse for cop driving |
| Road graph | `bp_ai/src/data.rs` `AiSection` (AI.DAT, portals/links); `astar.rs` (`MAX_OPEN_NODES=128`), `router.rs` | Functional; open-set cap small for long reroutes |
| Traffic | `bp_traffic` kinematic lanes; viewer `Preview::refresh` keeps actors in 195 m hull window (`traffic.rs:748`) | Functional |
| Traffic → physics car | `spawn_opponents` (`traffic.rs:1060`) promotes Traffic→Opponent with lazy `Car` | Functional — **spawn path for cops (no pop-in: promote real traffic-like cars out of view)** |
| Car-car collision | `vehicle_sim` `dynamic_contact`, `race_car_contact`, `traffic_contact`; damage `vehicle_damage.rs` | Functional — reuse |
| Takedown attribution | `vehicle_sim/src/takedown.rs` `CausalTakedownTracker`, `VehicleRole{Player,Opponent,Traffic}` :142 | Functional — needs `Police` role |
| Game modes | `bp_events/src/mode.rs` `GameMode` trait :73; **`ModeKind::Pursuit => return None` (:178) stub**; `marked_man.rs` closest template | Pursuit mode to be built |
| Streaming | `bp_world` WorldIndex/PVS; AI exists only inside ~195 m hull window | **Constraint**: cops must be exempt from hull-window despawn |
| HUD | `viewer/src/hud.rs` 2D quads + bitmap text; no world-space lines | World markers need new instanced mesh path |
| Saves | `bp_runtime/src/interactions.rs` `save_profile/load_profile` unused | Need new persistence for bounty/blacklist |
| Tyre puncture | `TyreParams`, `wheels.rs` `handle_wheel_pair_friction` :147; no puncture state | Need per-wheel deflation flag/grip scale |
| Tests | `bp_events/tests/*` drive modes with synthetic `Frame`s; `vehicle_sim/tests/multi_vehicle.rs`; `viewer/src/aster_playtest.rs` headless route driver w/ JSON report | Reuse for deterministic pursuit scenarios |
| Frame loop | `DropCar::step` fixed 60 Hz (`viewer/src/lib.rs:2009`); `traffic.step_fixed` :2024, `events.tick` :2101 | Police tick slots after traffic step |

**Do not build:** a new physics engine, collision system or vehicle model.

---

## 4b. Retail tuning data — **DATA** (extracted from the user's GOWE69 disc)

Source: user-owned GC USA Rev 0 disc (`GOWE69`, rev 0). Files live in
`ZZDATA*.BIN` behind `ZDIR.BIN` (24-byte `bFileDirectoryEntry`, filename hash
`bStringHash(upper(name))`, `bFile.cpp:50`). Extracted (kept **outside git** at
`D:\mw-gc\extracted\`):
- `GLOBAL\ATTRIBUTES.BIN` sha1 `1571492dad5ab7493bd45639dfb38729925a52a1`
- `NFSMWRELEASE.ELF` sha1 `d3099103…f547` — all 7 loadable segments are
  byte-identical to the retail `Speed.dol`, so decomp symbols/DWARF apply to retail.
  (The decomp's `9619ba57…` hash is of dtk's elf2dol output; our layout differs only in padding.)

Format: `VPAK` (LE header, `AttribVaultPack.h`) → one vault `db`: VLT chunks
`DepN/StrN/DatN/ExpN/PtrN` (BE, `AttribLoadAndGo.cpp`) + BIN data.
`CollectionLoadData` (`AttribPrivate.h`) entries + class layout structs from
`Generated/AttribSys/Classes/*.h`. Heat N → `pursuitescalation.heattable[N-1]`
(`AIVehicle.cpp:2280-2286`; race events use `racetable`). Extractor scripts and
full dump: `D:\mw-gc\extracted\tools\`, `pursuit_tuning.json` (heats 1–10, all fields).

| Heat | Cop units (type ×count, %) | FullEngage | evade s | spawn gap s | RB prob % | search RB % / radius | spike % | BustSpeed | formations (freq) | heavy / heli |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | copmidsize ×4 | 5 | 20 | 10 | 0 | 0 / 1000 | 0 | 9 | ROLLING_BLOCK 100 | — |
| 2 | copghost ×5 | 10 | 45 | 10 | 10 | 3 / 1000 | 0 | 12 | BOX_IN 100 | RAM 0% |
| 3 | copgto ×7 | 15 | 75 | 5 | 25 | 5 / 2000 | 0 | 19 | BOX_IN 25, PIT 60, ROLLING 20, HERD 40 | heavy 5–10% |
| 4 | copgtoghost ×8, copheli ×1 (50) | 20 | 90 | 5 | 30 | 7 / 5000 | 70 | 20 | PIT 50, BOX_IN 50, HERD 30, ROLLING 50 | heavy 25%, heli 50% |
| 5 | copsporthench ×10 (50), copheli ×1 (60) | 25 | 120 | 2 | 40 | 10 / 10000 | 80 | 25 | ROLLING 50, BOX_IN 50, PIT 50, HERD 50 | heavy 25–40%, heli 60%, leader 5% |
| 6 | copsportghost ×8, heli, copsuvpatrol ×2 | 30 | 120 | 5 | 50 | 12 / 10000 | 85 | 25 | ROLLING 60, BOX_IN 50, HERD 50 | heli 100% |

Common to heats 1–6: `frontLOSdistance = rearLOSdistance = 151`, `FullEngagementRadius = 50`,
`SearchModeCityMPH 75`, `SearchModeHwyMPH 100`, `NumCopsToTriggerBackup 2`,
`MeterDeadZoneBustedDistance 35`, `MeterDeadZoneEvadeDist 50`. Per-heat
`BoxinDuration/RollingBlockDuration` 4→10 s, `BoxinTightness` 0.5→1.0,
`SpeedReactionTime` 1.75→0.1 s, `CollapseSpeed` 58→120, `MaxCopsCollapsing` 4→8.

**Bust-hold conflict resolved:** the 5.0 s `kBustedTimeout` / 15 m is a code
constant (SRC✓); the data adds the per-heat `BustSpeed` gate. The encyclopedia's
3.0 s figure is not supported by code or data.

**Use in the runtime:** these are numeric facts read from the user's own disc; the
runtime should *load them from the user's `ATTRIBUTES.BIN` at startup* (port the
extractor) with a clearly-labelled DESIGN fallback when the file is absent, rather
than committing the table.

## 4c. Further verified details (implementation agents, Phase 2)

| Topic | Finding | Source |
|---|---|---|
| Sight | visibility test every 0.25 s per cop; perp "in sight" while any cop saw it within 7 s; meter lost after 0.29 s | SRC `AIVehiclePursuit.cpp:53-54,160-164`, `AIPursuit.cpp:1890` |
| Cooldown | `PS_COOL_DOWN` entered after 7 s unseen + 2.5 s dwell; `mEvadeLevel` fills only in cooldown; escape when it reaches 1 (`evadetimeout`) | SRC `AIPursuit.cpp:2033-2114` |
| Heat timing | `heat += dT / (TimePerHeatLevel * ScaleEscalationPerBucket[bin])`; retail TimePerHeatLevel = 1.0 and buckets 120–600 → 2–10 min per level | SRC `AIPursuit.cpp:1663-1696` + DATA |
| Rep points | `RepPointsPerMinute` awarded whenever `int(t*0.1)` changes, i.e. every 10 s | SRC `AIPursuit.cpp:1921` |
| Chase budget | `min(nominal non-heli cops, FullEngagementCopCount)`; `Chance` weights the cop type, it is not a gate | SRC `AIPursuit.cpp:2189-2201` |
| First spawns | `TimeBetweenFirstFourSpawn` applies to the first three attaches (`< 3`) | SRC `AIPursuit.cpp:790` |
| Roadblocks | one active per pursuit; request every 8+rand(4) s with one latched roll; 15 car setups + 9 spike setups (min width, car count, elements at x/z/angle-in-turns), tightest fit | SRC `AIPursuit.cpp:2459-2505`, `AIRoadBlockSetups.cpp`, `AICopManager.cpp:1079` |
| Formations | offset tables for PIT/BOX_IN/ROLLING_BLOCK/FOLLOW/STAGGER_FOLLOW/HERD; picked by frequency with odd/even attempt rule; duration + rand(0,3); collapse ring (`SetupCollapse`/`AssignCopsInCircle`) | SRC `AIPursuit.cpp:160-460, 1239-1268, 1686-1772` |
| Spike strips | sweep box per wheel; `Puncture` → blown after 0.5 s; blown tyre: brake 1.0, e-brake 0, traction ×0.3 | SRC `SpikeStrip.cpp:37-60`, `DamageRacer.cpp:12,54-66`, `SuspensionRacer.cpp:1666-1670` |
| Heat adjust | `EvadeSuccessHeatAdjust` / `EventWinHeatAdjust` / `MilestoneCompleteHeatAdjust` read from the default row | SRC `VehicleDB.cpp:1308-1324` |

## 5. Missing dependencies (blocking exact parity)

1. ~~Per-heat tuning values~~ — **resolved** by §4b.
2. Intercept/ram prediction maths (`AIActionRam`, `AIActionHeadOnRam`) — readable in
   source, to transcribe behaviourally in Phase 3.
3. Box-in / rolling-block formation bodies (`AIPursuit.cpp:160-320`).
4. Search/cooldown logic in `AIPursuit::OnTask` (:1619).
5. Roadblock layout tables (`AIRoadBlockSetups.cpp`) and cleanup (`UpdateRoadBlocks`).
6. Bust-hold conflict (5.0 s source vs 3.0 s encyclopedia).
7. Whether the decomp matches retail for these TUs (not confirmed by splits).

## 6. Mapping to planned Rust components (DESIGN)

| Rust component | MW analogue |
|---|---|
| `PursuitDirector` | `AICopManager` + `AIPursuit` |
| `PoliceVehicleAI` | `AIVehicleCopCar`/`AIVehiclePursuit` + goal/action scoring, driven through `bp_ai::AiDriver` + `vehicle_sim::Controls` |
| `PoliceGoalPlanner` | Formations (`InitFormation`, `AssignClosestOffsets`) → per-cop goals |
| `PoliceDispatch` | `CopRequest`, `SpawnPursuitCar`, 150–400 m spawn ring |
| `HeatManager` | `pursuitlevels` / `pursuitescalation`, `PursueAtHeatLevel` |
| `RoadblockManager` | `CreateRoadBlock`, `AIRoadBlock`, `SpikeStrip` |
| `PursuitPerception` | LOS / evade level / search mode in `AIPursuit::OnTask` |
| `BustManager` | `mBustedTimer` logic |
