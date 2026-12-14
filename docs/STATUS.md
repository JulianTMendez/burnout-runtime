# Status

Last updated: 2026-10-05

Current runtime/traffic integration is recorded in [port progress](D:/recomp/docs/rust-gap-audit/PORT_PROGRESS.md). Older milestone notes below retain historical measurements and limitations.

## Working
- Full Cargo workspace tests pass: 323 passed, 0 failed, 2 ignored on 2026-10-05.
- `burnout_runtime` and `bp-viewer` share the city/vehicle renderer and driving implementation, with CLI, config, install discovery and logging.
- Driving uses the fixed 60 Hz clock; with `--world --drop-car`, `--fixed-dt` advances one simulation tick per rendered frame. Both launcher aliases produced identical 900-step headless traces.
- `bp-info`: read-only install scanner (exe SHA-256, file/bundle counts, rejects Remastered and missing installs).
- `bp-bundle list|info|extract`: BundleV2 reader (header, entries, zlib blocks, imports, endian detection).

## Partially working
- Live traffic: fixed-tick movers, junction links/history, source fuzzy braking/following, boundary generation, player/traffic impact classification, check ownership/event 73 and dynamic rigid-body response are integrated. All 2,517 installed motion probes crossed 4,523 junctions over 600 ticks. The playable loop passed 55 m/s crash/reset and 30 m/s traffic-check fixtures. Remaining: full lane-change/merge occupancy, lights, retail TrafficPhysics/pools, trailers, traffic damage and opponent/takedown reward integration. CPU contact/world solvers are host adapters; retail parity remains unverified.
- Tyre/drift records decoded: 155/172 vehicle-physics attribute names recovered by exact hash match against the game's attribute schema (`bp_vehicle::schema`, `research/vehicle/handling_fields.md`); the documented tyre model (slip, grip curves, friction cone) drives the car with each car's own tyre data. Drift behaviour (state machine, yaw torque, side force) is implemented in `vehicle_sim::drift` and wired into `--drop-car`; see `research/vehicle/drift.md` (unvalidated against the original).
- Crashes (faithful car): body-vs-world contact through the deformation sensors (dent, then the unabsorbed impulse reaches the body; wall vs crashed response; scrape; penetration solve), the original's world crash test (head-on 40.5 m/s, side-on 50 m/s, rolled), crash entry (crash-extra velocity), crash update (damping, spin clamp, half gas, tyre scrub that rolls wrecks), crash clock with extensions, and a reset back on the road (`vehicle_sim::contact`, `vehicle_sim::crash_state`, `research/vehicle/crash.md`). Verified in the city at five headings; no retail comparison. Not yet: opponent/race-car pairs and full takedowns, aftertouch/Showtime, the original's road-section reset.
- Milestone H (partial): the car drives (`bp-viewer --world --drop-car`, WASD/Space, chase camera): real per-car engine/gearbox/mass/steering-angle data from the AttribSys vault (451/451 cars parse, `bp-veh survey`) drive a friction-limited tyre model with placeholder grip/drag. Not yet compared against the original; boost, drift and real tyre curves not implemented. See research/formats/attribsys.md, research/vehicle/sim_params.md.
- Milestone G reached (placeholder physics): `bp-viewer --world --drop-car` drops a car onto the real collision surface (`collision_bp`, 1.3M triangles from WORLDCOL.BIN) and it settles at the computed rest height with a deterministic 60 Hz trace. Physics constants are placeholders; surface types in the collision data are undecoded. See research/formats/collision.md, research/vehicle/sim_params.md.
- Milestone E (mostly): `bp-viewer --world` streams Paradise City (81k instances) with GPU instancing, frustum/distance culling, LOD by distance, lazy loading and an LRU-evicted GPU budget; ~144 fps at street level with ~7k mesh-instances, p99 frame <=10 ms while flying at 150 m/s. Missing: base terrain/asphalt under road decals, sky, water, mips, proper materials/lighting, fog, worker-thread loading (model loads stall a frame). See research/formats/world.md.
- Retail shaders (`bp-shaders build`, then `bp-viewer`): every `SHADERS.BNDL` technique's effect source is compiled with fxc and translated to WGSL (`crates/bp_shader`, `renderer::technique`), so world meshes and vehicles are shaded by the original pixel programs: irradiance quadrics, key light, specular, three-cascade soft shadows (the decomp's shadow-camera and bounding-box fit), fog, per-vehicle fog, paint (palette colours from `VEHICLELIST.BUNDLE`), lightmaps (second UV set), detail layers, normal maps (vertex tangents), seven texture registers, and GPU vehicle damage (the `Damaged` techniques read `g_verletOffsets`: crumple, scratch amounts from sliding contacts, and the shadow casters deform on the GPU too). Dynamic reflection cube map (three 128x128 faces a frame around the car, alternating halves, the console's fixed LOD 2). Time-of-day environment from `ENVIRONMENTSETTINGS`, the retail sky dome programs with the scrolling cloud layer, mipmapped textures, HDR target with the retail post-fx chain: bloom, tone scale, keyframe vignette, colour cube, 2D tint/brightness/contrast, depth of field and motion blur (requested by the crash replay's ICE takes and by the tumbling moment's gyro camera, with the cars and the world streaked separately; `--dof` / `--motion-blur` override), and the screen-effect hooks of `POSTFX/` (`crates/bp_pfx`: the crash effect, the car-reset flash, a take's `POSTFX_HOOK`, `--pfx-hook NAME`; their bloom, vignette, depth of field, 2D tint and colour cube fold over the environment). Formulas and constants come from the decomp (not clean-room). Not done: camera effects of states the viewer has no counterpart for (bystander, aftertouch, takedown, deathcam, roaming, race intro), scratch from car-to-car contacts. About 13.7 ms per frame (CPU-bound, GPU under 1 ms) in a streaming fly-through of the default drop-car view; `BP_PROFILE=1` and `BP_GPU_PROFILE=1` print where the time goes. See research/rendering/lighting.md and research/camera.md.
- Vehicle materials: shader constants are decoded (`bp_material::constants`, hash = ~crc32(name), `research/formats/material.md`); trim draws in its own `materialDiffuse` instead of a normal map, glass is a transmissive tint. Paint colour still comes from `--paint` (the original uses the car's colour palette) and glass reflections are not emulated.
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
- World visibility: the console's PVS (`PVS.BNDL` zones, `crates/bp_world/src/pvs.rs`) and backdrop stand-in rule are ported; the viewer draws only the units resident around the car (`--no-pvs` to draw all). This replaced the landscape depth push-back workaround (`research/formats/world.md`).
- Car contacts: the console's contact validator (kerbs and ramps driven over, walls still walls) is ported (`crates/vehicle_sim/src/validate.rs`, `research/vehicle/crash.md`); `BP_CRASH_LOG=1` with `--dump-vehicle` prints what wrecked the car.
- Car paint seams: the viewer's blend depth bias no longer applies to vehicle techniques, which had drawn the hidden torn-edge layer as light jagged cracks along bumper seams (`research/formats/deformation.md`). Debug: `BP_LIST_CAR_MESHES=1`, `BP_HIDE_CAR_MESH=a,b` (mesh ordinals).
- Car look: paint is plain bright paint (the shipped livery-layer template no longer darkens it), the shut-line trim is covered by the paint, window glass is the retail dark tint, and `vFace` has the D3D sense (also lights grass tops and foliage correctly). Streaming no longer culls unseen models by an assumed size, which was the pop-in. Not done: exhaust smoke at idle (a Lion particle effect, `ExhaustSmoke.lef` in PARTICLES.BUNDLE; no particle system yet), the livery layer, the plate text. See research/formats/material.md.
- Boost: the boost bar (earning from drifts and air time, burn, the 1.25 s minimum run, one-chunk floor; rates from `WORLDVAULT.BIN`) gates the boost key, and boost force now acts at its body-frame point (it had flung the car; research/vehicle/boost_meter.md). Tyre marks (`viewer::skids`) and the exhaust smoke and boost flames (`bp_lion`, `viewer::fx`) are ported from the decomp (research/rendering/particles.md). Not done: HUD boost bar, takedown/near-miss/stunt boost earnings, surface-dependent marks, exhaust pop and boost recharge effects, car-select liveries.
- Boost follow-ups: the on-screen gauge, exhaust pop and boost recharge effects, boost type (stunt, from the strategy), surface-dependent tyre marks (collision surface ids decoded) and flames that no longer clip are ported (research/rendering/particles.md). Not done: the gauge's textured fire and chunk-loss effect, takedown/near-miss/stunt boost earnings.

## 2026-10-05 runtime foundation and traffic port batch

Both launchers share `viewer::run()`. Live traffic now runs with `--world --drop-car`
by default, with source route/fuzzy rules and a CPU dynamic contact adapter. Tests
verify movement, junction crossing, check attribution and player crash/reset integration.
See [port progress](D:/recomp/docs/rust-gap-audit/PORT_PROGRESS.md) for source boundaries,
remaining traffic work and retained verification evidence.

## 2026-10-05 retail audio

Retail player engine/loop samples, skid playback, spatial emitters, regional ambience, EA Trax and queued named speech are integrated into both launchers. See [retail audio](RETAIL_AUDIO.md) for installed-data verification and remaining sound-engine behavior.
