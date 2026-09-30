# Status

Last updated: 2026-09-30

## Working
- Cargo workspace (`platform`, `bundle`, `renderer`, `app`, `tools`); `cargo test --workspace` passes (9 tests).
- `burnout_runtime`: winit window + wgpu (Vulkan, RTX 2060 in the dev box) clear pass, CLI, config file, game-path detection, logs to `logs/burnout_runtime.log`.
- Fixed-step clock; `--fixed-dt` gives exactly one sim tick per frame (`--frames 120` -> 120 ticks, verified).
- `bp-info`: read-only install scanner (exe SHA-256, file/bundle counts, rejects Remastered and missing installs).
- `bp-bundle list|info|extract`: BundleV2 reader (header, entries, zlib blocks, imports, endian detection).

## Partially working
- Tyre/drift records decoded: 155/172 vehicle-physics attribute names recovered by exact hash match against the game's attribute schema (`bp_vehicle::schema`, `research/vehicle/handling_fields.md`); the documented tyre model (slip, grip curves, friction cone) drives the car with each car's own tyre data. Drift behaviour (state machine, yaw torque, side force) is implemented in `vehicle_sim::drift` and wired into `--drop-car`; see `research/vehicle/drift.md` (unvalidated against the original).
- Crash physics (first slice): body-vs-world contact with impulse response and crash detection from the car's CrashSpeed data (`vehicle_sim::crash`, `research/vehicle/crash.md`); no deformation, car-vs-car or takedowns yet; constants are placeholders.
- Milestone H (partial): the car drives (`bp-viewer --world --drop-car`, WASD/Space, chase camera): real per-car engine/gearbox/mass/steering-angle data from the AttribSys vault (451/451 cars parse, `bp-veh survey`) drive a friction-limited tyre model with placeholder grip/drag. Not yet compared against the original; boost, drift and real tyre curves not implemented. See research/formats/attribsys.md, research/vehicle/sim_params.md.
- Milestone G reached (placeholder physics): `bp-viewer --world --drop-car` drops a car onto the real collision surface (`collision_bp`, 1.3M triangles from WORLDCOL.BIN) and it settles at the computed rest height with a deterministic 60 Hz trace. Physics constants are placeholders; surface types in the collision data are undecoded. See research/formats/collision.md, research/vehicle/sim_params.md.
- Milestone E (mostly): `bp-viewer --world` streams Paradise City (81k instances) with GPU instancing, frustum/distance culling, LOD by distance, lazy loading and an LRU-evicted GPU budget; ~144 fps at street level with ~7k mesh-instances, p99 frame <=10 ms while flying at 150 m/s. Missing: base terrain/asphalt under road decals, sky, water, mips, proper materials/lighting, fog, worker-thread loading (model loads stall a frame). See research/formats/world.md.
- Phase 6/model viewer: `bp-viewer` renders a whole vehicle (VEH_CARBB1GT: 173 meshes, 22 textures, none skipped) through wgpu with an orbit camera, switchable texture slots, LODs; verified by offscreen screenshots and a 10 s interactive launch. Wheels are placed from the vehicle list + attribute block (2 cars checked). No shader emulation, paint colour or mips yet. See research/formats/material.md.
- Phase 5: renderables (77,328) all parse and decode; fender part renders in a software preview. Vertex-stride selection is a heuristic. A whole vehicle body assembles from its graphics spec (0x10006) in a software preview; wheels and materials are missing. See research/formats/model.md.
- Phase 4: textures decode (6263/6263, verified visually on 2). `bp-tex` dumps PNGs. Interactive wgpu viewer and mip layout still to do. See research/formats/texture.md.
- Phase 3 started: type-id catalog and import-graph tools (`bp-bundle catalog|deps`); rendering chain Model->Renderable->Material->TextureState->Texture confirmed. See research/formats/resource_types.md.
- `bp-bundle verify` passes on all 1951 bundles in `D:/recomp/build/game_official` (see research/formats/bundlev2.md); container layout is STRONG on X360, retail PC still unseen.
- BundleV2 layout is LIKELY only. It comes from public docs plus a diagnostic script in the sibling decomp workspace, and has been tested against **synthetic** bundles we wrote ourselves. That proves parser self-consistency, not format correctness.
- Version detection: one exe hash recorded (dev install); its provenance is not independently established.

## Unknown
See `research/UNKNOWN.md`. Highlights: real bundle validation, the original's sim rate, which bundle holds Paradise City, mesh/material/texture layouts.

## Blocked
- (Resolved) Retail PC install at `D:\Games\Burnout Paradise`: 2693 bundles, platform 1, all parse (219,836 resources, 0 failures). Community-tool comparison (Phase 2 acceptance) still outstanding.
- Not yet tried: whether `D:\recomp` holds usable PC-format bundles (its build output is a decomp-produced platform id 4, not retail).

## Next
1. Obtain the install; run `bp-info --list-bundles`, record exe hash in `KNOWN_EXES`.
2. Validate `bp-bundle` across every bundle; fix header/entry layout per real data; compare against a community tool (Bundle Manager).
3. Phase 3: world = `TRK_UNIT*_GR.BNDL` (369 units) + `WORLDCOL.BIN`; decode their unknown types.
4. Milestone H/I: measure the original (0-100, turning radius, handbrake), decode the tyre/base/suspension/drift records, tune to measurements; decode collision property bits; world: mipmaps + worker-thread streaming, 0x10011/0x10010; paint colour source (unknown) (`TRK_UNIT*_GR.BNDL`) + mip layout. 

- Chase camera: original external-camera behaviour ported (`crates/bp_camera`, `research/camera.md`); the viewer drives it from the faithful car with per-car tuning from the vault.
