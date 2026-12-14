# burnout-runtime

A Rust runtime for Burnout Paradise: The Ultimate Box (PC), including behavior ported from the recomp's C++ reconstruction with source references. It reads the user's installed game files; game assets are not bundled with the project.

Build/run (Windows, needs MSVC via `run.cmd`, or plain `cargo` on Linux):
```
cargo test --workspace
cargo run --release -p app -- --game-dir "<install>"
cargo run --release -- --world --drop-car --game-dir "<install>"
cargo run --release -- --world --traffic-spawn-preview --game-dir "<install>"
cargo run --release -- --world --drop-car --traffic-motion-preview --game-dir "<install>"
cargo run -p tools --bin bp-info -- "<install>"
cargo run -p tools --bin bp-bundle -- list <file.bundle>
```
Status: see `docs/STATUS.md`. Design: `docs/ARCHITECTURE.md`.

`burnout_runtime` and `bp-viewer` launch the same implementation. `--world --drop-car`
now includes moving traffic with junction routing, fuzzy braking/following, continuous
boundary generation, dynamic player/traffic contacts and physical traffic response.
Use `--no-traffic` for player-only comparisons or `--static-traffic-preview` for frozen
placements. The CPU contact backend and remaining lane-change/occupancy, traffic lights,
trailers, traffic damage and opponents are documented in
[port progress](D:/recomp/docs/rust-gap-audit/PORT_PROGRESS.md).

Player brake lights and indicators use the retail lamp atlas and authored locators.
Press Z/X to toggle left/right and I to switch off; S/Down or the touch brake
button drives the brake lamps. See [vehicle lights](docs/VEHICLE_LIGHTS.md).
