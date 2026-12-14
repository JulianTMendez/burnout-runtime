# Track 8: host integration (viewer)

Files: `crates/viewer/src/events.rs` (new), small hooks in `lib.rs` (CRLF kept), `hud.rs`, `traffic.rs`,
`Cargo.toml` (+bp_events); additive `vehicle_sim::boost_meter::BoostMeter::set_fraction`.

## Loop
`DropCar.events: Option<Box<EventHost>>` (created in run_cli for `--world --drop-car`, catalog via
`bp_events::data::load_catalog`, problems logged). `DropCar::step` calls `EventHost::tick` at the end of
every 60 Hz tick (after physics, traffic, gameplay, camera), before the viewer clears `World::events()`;
the frame gets only events with `tick == world.tick()`. Player snapshot from the faithful car; opponents
from `traffic::Preview::opponent_snapshots`; `player_vehicle` = CgsID encoded from `--vehicle`
(inverse of `bp_vehicle::decode_id`).

## Requests (exhaustive match, `EventHost::apply` -> `HostSim`, real impl `RealSim`)
| Request | Host |
|---|---|
| PlacePlayer | `reset_after_crash` (repair, crash cleared, CarReset) then `place_on_road` at the grid (road raycast), speed 0, camera snapped |
| FreezeControls | player input replaced by FROZEN_INPUT (brake+handbrake) each frame; rivals' lane probes not stepped |
| SpawnOpponents | `spawn_grid_opponents`: nearest traffic lane to each slot (30 m), donor traffic model; runtime id = spawn.entity when it is a race-car id (slot claimed), else mapped |
| RemoveOpponents | rivals demoted back to traffic; `--opponents` free-roam rivals restored |
| OpponentDestination / OpponentRoute | APPROX: at each junction a rival just crossed, swap to the exit lane whose end is nearest the next waypoint (40 m reach radius, host value); block_sections/astar_type ignored |
| OpponentAllowed | disallowed rival holds still. OpponentMadness: no-op (no attack AI) |
| SetTrafficDensity | Policy::amount_scale for hull fills + generator emission rate scale (0 stops emission) |
| ShowtimeTraffic | Policy showtime flag, big-vehicle %, density x scale; the 20 vpm top-up spawner is NOT implemented |
| SetBoostFraction | `BoostMeter::set_fraction` |
| SetRuntimeMode | `World::start_mode(mode, meter)` (warn without meter) |
| EnterShowtime/ExitShowtime | `set_crashing` with crash clock removed (held every tick); exit = `reset_after_crash` |
| ApplyPlayerImpulse/ImpulseAt/AngularImpulse/Force, SetPlayerVelocity | queued on the faithful body (next step) |
| PlayerAirRam | host port of AddAirRam @0x825FE118 / UpdateAirRam @0x825FC8D8 (4 slots, mass*factor*50, half-extent positions, 0x3C23D70B epsilon), fired each tick |
| QueryTrafficType | answered next tick as `Event::TrafficTypeResponse` (slot -> class, asset) |
| GameModeFlags | recorded/logged only |
| ResetPlayer | `reset_after_crash` |
| Camera | remembered only: no race-intro/showtime/results camera in bp_camera |

## Notices
All logged at info with the tick; banners (2 s) on the HUD; unknown future variants go to a wildcard
debug arm. HUD (bitmap font, `hud::append_text`): start-box prompt, countdown digit, top-right panel
(mode, time / time left, position, checkpoint, score/target, multiplier, combo, takedowns, label),
results panel. Audio: `Cue::voice_stream` hook returns None (stinger names unrecovered).

## Controls
start: Gas+Brake held (keys/touch) or Enter; accept: Enter/Space; cancel: Backspace; restart: R;
showtime: T (all free; Space is also handbrake, harmless while frozen).

## CLI
`--event <junction>`, `--list-events`, `--event-test` (headless: settle, start, countdown, teleport through
gates, accept results, assert free drive / unfrozen / mode None / no rivals).

## Tests
`cargo test -p viewer`: 97 pass (synthetic-catalog full loop with a recording HostSim, abort path, HUD
bounds, air ram, key map, CgsID round trip). Install: `--list-events` 120 events / 443 starts /
105 landmarks; `--event 481033 --event-test` passed (5 rivals placed, countdown, GO, finish rank 1,
results, free drive).

## Gaps
No race AI (rivals are lane followers; teleporting far makes the fleet drop them, so RemoveOpponents
then finds 0), showtime top-up spawning, intro/results cameras, audio stingers, flags not acted on.
