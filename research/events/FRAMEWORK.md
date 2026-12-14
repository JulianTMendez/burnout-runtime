# Event framework: coordination rules

Crate: `crates/bp_events` (decomp-derived, not clean-room). Reference C++:
`D:/recomp/b5-decomp/src/GameSource/GameState/` (ModeManager/, ModeManager/GameModes/,
ModeManager/GameModeStates/, ModeManager/Scoring/, RoadRules/, GameStateModule_Showtime.cpp,
Progression/, StreetData/, TakedownManager/, TriggerQueryManager/) and
`D:/recomp/b5-decomp/src/SharedClasses/` (Progression/, Trigger/, Traffic/, StreetData/).

## The one framework

There is exactly one lifecycle: `manager::EventManager` drives `mode::GameMode` objects.
Do not add a second manager, state machine, scoring board or event bus. If the shared
interface cannot express something, extend it additively (below) and say so in your note.

- `catalog.rs`: host data model (EventDef, EventStart, Landmark, Road, ...).
- `io.rs`: `Frame` in, `Output { requests, notices }` out. `Request` = simulation changes the
  host applies; `Notice` = presentation only.
- `mode.rs`: `GameMode` trait (BrnGameMode vtable subset), `ModeSetup`, `ModeHud`, `create()`.
- `manager.rs`: phases FreeDrive/Intro/Countdown/InProgress/Outro/Results; `conclude()` is the
  single finish path (results + progression + notices exactly once); `quit()` the single cleanup.
- `scoring.rs`: shared ScoringSystem (timer, racers, standings, finish order).
- `route.rs`: landmark gates, checkpoint/finish crossing.
- `triggers.rs`: event-start discovery. `road_rules.rs`: free-drive road records.
- `results.rs`: Results + Progression hooks.
- `data/`: parsers. `modes/`: one file per mode.

## Ownership (edit only your files)

| Track | Owns |
|---|---|
| 1 lifecycle | `manager.rs`, `scoring.rs`, `results.rs`, `mode.rs` (trait docs/defaults), `tests/lifecycle.rs` |
| 2 race + burning route | `modes/race.rs`, `modes/burning_route.rs`, `route.rs`, `tests/race*.rs` |
| 3 road rage | `modes/road_rage.rs`, `tests/road_rage*.rs` |
| 4 stunt run | `modes/stunt_run.rs`, `modes/stunt_scoring.rs`, `tests/stunt*.rs` |
| 5 road rules | `road_rules.rs`, `data/streets.rs`, `tests/road_rules*.rs` |
| 6 showtime | `modes/showtime.rs`, `tests/showtime*.rs` |
| 7 world data | `data/*.rs` (not streets.rs), `catalog.rs`, `triggers.rs`, `bp_traffic` (additive), `tests/data*.rs` |
| 8 host integration | everything under `crates/viewer/`, the `bp-*` tool bins if needed |

Shared files (`io.rs`, `mode.rs`, `catalog.rs`, `lib.rs`): any track may make ADDITIVE edits
(new enum variant appended at the end, new struct field with the struct's constructors updated,
new method). Never rename, reorder, remove or change the type of an existing item without the
coordinator. Re-read the file immediately before editing it; others edit concurrently.

Other crates (`bp_runtime`, `vehicle_sim`, `bp_traffic`, `bp_camera`, ...) contain the user's
uncommitted work. Only additive edits, only when necessary, and list them in your note.

## Behaviour rules

- Trace the C++ class, its callers and dependencies before implementing. Do not assume the
  named .cpp holds everything; grep the decomp for referenced classes and functions.
- Constants and formulas come from the decomp. Cite each one: `// BrnRaceMode.cpp RaceMode::X @0x8234....`.
  Never invent a value silently. If you cannot recover one, use a clearly named constant marked
  `// UNCERTAIN: <why, where you looked>` and list it in your note.
- Gameplay logic stays in `bp_events` (no rendering, no viewer types). The viewer only maps
  `Frame` in and `Output` out.
- A mode must not touch the host directly: it asks with `Request`s and reports with `Notice`s.
  If you need host behaviour that does not exist (e.g. aftertouch impulses, grid placement of
  opponents, race AI routing), add a Request variant and describe it under "Host requirements" in
  your note; track 8 implements it.
- Finish/fail must be reported exactly once (return `Some(outcome)` from `should_finish` once;
  the manager does the rest). Cleanup must leave no state behind for free drive.

## Build / test

- Build from PowerShell (the Bash tool has no MSVC linker):
  `cd D:\burnout-runtime; cmd /c ".\run.cmd test -p bp_events"` (stderr shows as NativeCommandError; ignore).
- Several tracks build concurrently: keep the crate compiling after every edit (stub first, fill
  in). If it fails in a file you do not own, wait and retry; do not fix other tracks' files.
- Files are LF, no BOM. Do not use PowerShell `Set-Content -Encoding utf8` or python text-mode
  writes that change line endings on existing files (viewer `lib.rs`/`main.rs` are CRLF).
- The user may have `bp-viewer.exe` running: never build the viewer into the default target
  dir for release; use `$env:CARGO_TARGET_DIR="D:\burnout-runtime\target-events"` (track 8 only).
- No git commits.

## Your note

Write `research/events/<track>.md`: C++ functions used (file + function + address), recovered
constants/formulas, data sources, host requirements, remaining unsupported behaviour,
uncertainties, discrepancies from retail, tests performed.
