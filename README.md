# burnout-runtime

A clean-room Rust runtime for Burnout Paradise: The Ultimate Box (PC). It needs the user's own legally owned game files; no game assets or executables are distributed, and no original source is used.

Build/run (Windows, needs MSVC via `run.cmd`, or plain `cargo` on Linux):
```
cargo test --workspace
cargo run --release -p app -- --game-dir "<install>"
cargo run -p tools --bin bp-info -- "<install>"
cargo run -p tools --bin bp-bundle -- list <file.bundle>
```
Status: see `docs/STATUS.md`. Design: `docs/ARCHITECTURE.md`.
