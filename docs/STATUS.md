# Status

Last updated: 2026-09-30

## Working
- Cargo workspace (`platform`, `bundle`, `renderer`, `app`, `tools`); `cargo test --workspace` passes (9 tests).
- `burnout_runtime`: winit window + wgpu (Vulkan, RTX 2060 in the dev box) clear pass, CLI, config file, game-path detection, logs to `logs/burnout_runtime.log`.
- Fixed-step clock; `--fixed-dt` gives exactly one sim tick per frame (`--frames 120` -> 120 ticks, verified).
- `bp-info`: read-only install scanner (exe SHA-256, file/bundle counts, rejects Remastered and missing installs).
- `bp-bundle list|info|extract`: BundleV2 reader (header, entries, zlib blocks, imports, endian detection).

## Partially working
- `bp-bundle verify` passes on all 1951 bundles in `D:ecompuild\game_official` (see research/formats/bundlev2.md); container layout is STRONG on X360, retail PC still unseen.
- BundleV2 layout is LIKELY only. It comes from public docs plus a diagnostic script in the sibling decomp workspace, and has been tested against **synthetic** bundles we wrote ourselves. That proves parser self-consistency, not format correctness.
- Version detection: `KNOWN_EXES` is empty. Installs report `UNVERIFIED` until a real hash is recorded.

## Unknown
See `research/UNKNOWN.md`. Highlights: real bundle validation, the original's sim rate, which bundle holds Paradise City, mesh/material/texture layouts.

## Blocked
- **No PC Ultimate Box install on this machine** (searched default Steam/EA paths and D:\SteamLibrary). Everything needing real data (Phases 1 verification onward, 2 acceptance, 3+) is blocked on this.
- Not yet tried: whether `D:\recomp` holds usable PC-format bundles (its build output is a decomp-produced platform id 4, not retail).

## Next
1. Obtain the install; run `bp-info --list-bundles`, record exe hash in `KNOWN_EXES`.
2. Validate `bp-bundle` across every bundle; fix header/entry layout per real data; compare against a community tool (Bundle Manager).
3. Phase 3: classify resource type ids across bundles; find the bundle(s) for Paradise City.
4. Phase 4: texture viewer.
