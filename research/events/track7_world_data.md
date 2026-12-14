# Track 7: event world data, triggers and starts

Owner files: `crates/bp_events/src/data/{mod,progression,triggers,starts}.rs`, `src/triggers.rs`,
`src/catalog.rs` (additive), `tests/data.rs`; additive `crates/bp_traffic/src/junctions.rs` (+ one
`pub mod junctions;` line in `bp_traffic/src/lib.rs`, CRLF preserved).

## Data sources and layouts (PC install, LE, 32-bit offsets; all verified against bytes)

### PROGRESSION.DAT (0x1000E, `ProgressionData`, **version 44**; decomp describes X360 v43)
- Header 0x50: {offset,count} pairs at +0x08 cars, +0x10 ranks(112 B), +0x18 junctions,
  +0x20 events(248 B), +0x38 personalities(16 B).
- **Mismatch:** `EventJunction` is **20 bytes** on PC (decomp: 16). Layout
  `{id, offline*, online*, alt*, shotGroup}`; 120 records tile 0x300..0xC60 exactly; +0x0C is 0 or
  an exact event offset. All alt events are mode BurningRoute with `muFlags == 3`
  (UNCERTAIN: probably Ultimate Box bike events). Exposed as `Catalog::alt_events`.
- `RaceEventData` 248 B as BrnRaceEventData.h (mode +0xEC, online +0xED, rivals +0xEE/+0xEF,
  A* +0xF5). `CheckpointData` 40 B, tables 16-byte aligned; block-id slots past the count contain
  uninitialised bytes (only `count` are read).
- Shot group comes from the junction (StartModeAtLights @0x82396CF8 `GetShotGroup`), set on EventDef.

### TRIGGERS.DAT (0x10003, `TriggerData`, **version 39**; decomp KI_VERSION_NUMBER 34)
Console offsets from BrnTriggerData.h / lane_transcode.py hold on PC. Landmark 52 B, GenericRegion
56 B, SignatureStunt 24 B, Killzone 16 B, StartingGrid 256 B. BoxRegion: pos, rot (radians,
column-vector `Rx*Ry*Rz`, BoxRegion::ComputeTransform @0x821F2FD0), FULL dims (halved).

### B5TRAFFIC.BNDL (0x10002, v45) -> `bp_traffic::junctions`
Hull +0x2C junctions (0x120 B), +0x34 light triggers (0x20 B, full dims + pos/yRot),
+0x38 start data (0x1A0 B), +0x3C trigger->junction lookup.

### DISTRICTS.DAT (0x30 binary file): data at `base + u32@4`; u16 w=384, h=256, byte grid.
Origin (-4208,-3846), size (8270,6101). **Mismatch:** values 18..20 occur (X360 enum has 18
districts); DistrictToCounty maps them to None (UNCERTAIN).

## Counts (installed data)
| table | count |
|---|---|
| RaceEventData records | 168 |
| junctions / offline events | 120 (Race 40, BurningRoute 35, RoadRage 16, Marked man 15, Stunt 14) |
| online events / alt events | 48 / 38 (distinct junction slots set) |
| personalities / ranks | 16 / 6 |
| light triggers = event starts | 443 (all pass the both-start-data filter), 120 junctions |
| start data destinations | 0 everywhere (8 grid slots each) |
| landmarks | 105 (97 online-flagged) |
| starts with a county | 153 of 443 (the rest sample district 18..20 or off-map) |
| signature stunts | **0** (super jumps / billboards are generic regions kind 7 / 8) |
| generic regions / killzones | 5119 / 632 |

All 16 road-rage junctions share one RaceEventData record (index 19).
Generic-region kinds: track 5 measured road limits as type 12 (decomp enum 11), so the PC enum
may be shifted; `GenericRegion::KIND_*` are the decomp's values (UNCERTAIN above 10).

## Event starts (SendSetUpAllEventStartsMessage @0x823759D0)
id = `(hull<<8)|0x39000000|trigger`; keep if `GetStartDataForTrafficLight(id,false)` and `(id,true)`
(@0x8231CC48 -> Hull::GetLightTriggerStartDataForJunction @0x82752900: online falls back to
offline on exactly -1, offline <= -1 = none); position = JunctionLogicBox+0x110; county = district
at trigger centre (x,z). Junction via GetJunctionLogicBoxForTrafficLight @0x82207F90.
Note: all triggers of a junction share that junction's single start-data index, although each
hull stores one start-data record per trigger (443); following the decomp.
Not reproduced: nearest AI section per start.

## Start detection (triggers.rs) -- GameStateModule_gSR_00.cpp
- Region: point test vs light-trigger boxes (TriggerQueryManager PC stand-in for PostWorldUpdate
  @0x82386BD8), first hit wins, recomputed every frame.
- Banner (CheckIfPlayerIsAtJunctionWithAnEvent @0x82390418): announce when in region and
  (!accel held || speed < 40 mph || in special car || already announced); departure once.
  canEnter: <= 30 mph and car OK.
- Gesture (ShouldStartSnapRaceMode @0x82363700 + SetButtonPressed @0x823BA240): accelerate > 0.25
  AND brake > 0.25, held 0.35 s, <= 30 mph, not crashing; every bail re-arms. No cooldown exists;
  a hold must restart after an event (re-armed on tick gaps).
- Wrong special car -> no start (StartModeAtLights, manager's `EventRequiresCar`).
- `Controls::start_event` = already-completed gesture (host/debug), still speed/region/crash gated.
- UNCERTAIN: `ACCELERATE_HELD_THRESHOLD` (digital held bit threshold not recovered; 0.25 used).

## Catalog changes (additive)
New Catalog fields `online_events`, `alt_events`, `generic_regions`, `killzones`; new types
`GenericRegion`, `Killzone`; methods `starts_for_junction`, `start_for_light_trigger`. No type
changes: landmark ids are s32 on disk and fit the existing u64; checkpoint ids u32 as is.
`ranks` (track 3's `ProgressionRank`) is now filled.

## Host requirements
Feed analogue accelerate/brake in `Controls`; reserve `start_event` for explicit starts.
`Frame::player_vehicle` should be the original (non-variant) car id (`GetOriginalCarId`).
