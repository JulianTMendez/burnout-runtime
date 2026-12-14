# Architecture

The runtime reads user-supplied PC Ultimate Box assets. It includes Rust ports of
behavior documented in the C++ reconstruction at `D:/recomp/b5-decomp`; these ports
carry source references. Earlier clean-room-only descriptions do not describe the
current implementation. No game assets are bundled with the code.

## Entry point and ownership

`app` is the workspace's default package. Its `burnout_runtime` binary and the
`viewer` package's `bp-viewer` binary call the same `viewer::run()` function.
The shared implementation contains the existing renderer, city/vehicle loading,
driving simulation, damage, cameras, effects, audio and diagnostic commands.

`bp_runtime::World` provides source-compatible entity identities, snapshots and
ordered tick events independently of the renderer. It observes the player after
each fixed physics tick and live traffic after its mover/contact update. Dynamic contacts execute before player crash bookkeeping and snapshot publication. Physics bodies remain owned by their simulator. The core does not allocate
retail entity pool slots or reproduce the complete C++ module scheduler.

Crash and reset events carry their producing tick. Screen effects consume the reset
notification once. Host notifications are separate from numbered source game events;
only attested event numbers are attached to source game-event variants.

## Subsystems

| Crates | Role |
|---|---|
| `platform`, `assets`, `bundle` | Install/config/logging, fixed clock, resource indexing/cache and read-only bundle decoding. |
| `bp_world`, `bp_model`, `bp_material`, `bp_texture`, `bp_shader` | City/PVS/model/material/texture formats and shader translation. |
| `renderer` | wgpu scene rendering, shadows/reflections, sky/lighting, post-fx and HUD primitives. |
| `bp_vehicle`, `attrib_sys`, `collision_bp` | Vehicle/vault data and world collision. |
| `vehicle_sim`, `bp_deform` | Driving physics, crash/damage, deformation and detached parts. |
| `bp_camera`, `bp_ice`, `bp_pfx`, `bp_lion` | Cameras, authored camera/effect data, screen effects and particles. |
| `bp_runtime` | Shared identities, snapshots and tick events. |
| `bp_traffic` | Source-ported traffic data, lane math, random/spawning/target rules, axle/mover kinematics and graphics references. |
| `viewer`, `app`, `tools` | Shared runtime implementation, launcher alias and format/diagnostic tools. |

## Frame model and current limits

Variable-rate rendering interpolates the fixed 60 Hz driving simulation. Crash
cameras can slow simulation time; `--fixed-dt` runs one tick per rendered frame for
smoke tests. Physics, runtime snapshots and notifications advance together. Both
launchers share headless traces and screenshot rendering.

Driving now includes live traffic by default. Source spawn, axle/mover, junction and
fuzzy desired-speed rules run at 60 Hz. Boundary generation replenishes cars; active
hull changes preserve surviving actors and host identities. A CPU swept OBB/contact
solver connects the source player/traffic impact classifier to physical promotion,
impulses, check event 73 and the player's crash camera/reset pipeline. Checked cars
can collide with other traffic. Rendering consumes the resulting matrices and wheel spin.

`--no-traffic` disables the fleet; `--static-traffic-preview` freezes source placements.
Full lane-change/merge occupancy, traffic-light phases, retail physical pools/manoeuvres,
trailers, traffic deformation and opponent/takedown reward integration remain unfinished.
The portable CPU backend is distinct from source classifier parity and retail acceptance.

See [port progress](D:/recomp/docs/rust-gap-audit/PORT_PROGRESS.md) for verification,
source homes and the next integration work.
