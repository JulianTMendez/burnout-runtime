# Glass breaking and shattering port

The driving Rust viewer now consumes deformation glass events and plays both the authored Lion shatter effect and native glass debris. The source implementation is in `crates/bp_deform/src/parts.rs`, `crates/viewer/src/fx.rs`, `crates/viewer/src/glass.rs`, and the viewer integration in `crates/viewer/src/lib.rs`. `bp_texture` also accepts the converted decomp's native x64 texture headers.

## Source basis

- `BrnDeformableObject_GlassState.cpp`: `UpdateGlassSmashedState` (ARTIST 0x825B9DB8), `SendGlassUpdateEvents` (0x82608950). Four control-point displacements, existing strict crack/smash thresholds, live corners plus authored corner offsets, rotated pane normal, and crack strength `1-(1-clamp((maxDisplacement-.001)/(.05-.001)))²`. Cracked output refreshes each tick; smashed output fires once until repair.
- `EffectsModule.cpp`: `HandleGlassSmashEventsForAllCars` (0x82297420), `BurstAreaEmitParticles` (0x82292160). Shatter count `floor(min(area*3,3)+.5)`, placements on the longer midline, rotation about the pane normal; native burst density 320/m² and sizes 1..1.75. Native debris for a race car requires a crash.
- `BrnEffectsGlassManager.cpp`: eight round-robin slots; one second of emission and vehicle-relative emitter transforms. glam's column-vector transforms use a homogeneous last lane of one; C++ affine row-vector conventions are converted, not copied as a singular 4x4 matrix.
- `BrnDebrisArray.cpp`, `BrnDebrisArrayLite.cpp`, `BrnDebrisRenderer.cpp`: source spawn velocities and bounce counts, gravity -9.8, drag .8, per-axis glass bounce damping, 95% contact placement, spin per distance travelled, and the 60 Hz lifetime/fade rules.
- `BrnCollisionStateManager.cpp`, `eMaterialType.h`: player material 2, small glass 256, large glass 512; crack events are silent; glass smash uses the source's maximum impulse parameter 3 through the existing collision-audio adapter.
- `particles_transcode.py::mesh_layout` and inspected retail resources: original `Glass_debris.rf3` meshes (32 baked variants, FLOAT4 position/instance + FLOAT3 normal + FLOAT2 UV); separate retail D3D9 and converted console buffer headers. Native collection/texture names use CgsResource CRC32; Lion effect paths use FNV-1a.
- `tex_transcode.py`: converted 48-byte renderengine::Texture header, format at 0x1c, dimensions at 0x20, mip count at 0x25. Pixel decoding remains the established BC1/BC3/BGRA path.

The C++ source carries assembly provenance. The raw IDA export directory was absent in this checkout, so this is a source-grounded behavioral port, not a fresh binary parity certification.

## Runtime behavior

Window matching considers intact glass materials only and includes authored corner offsets. GraphicsSpec now keeps ShatteredGlassPart records separate from ordinary body parts: the authored LOD-0 fractured model replaces its intact pane only while cracked; smashed panes draw neither layer. RenderableMesh pane flags at retail offset 0x5f now pass through the model loader. The source exclusion mask removes every authored pane layer from main, shadow and motion-blur draws when damaged; the unflagged transparent layer is also excluded by its pane mapping. Smashed panes stop drawing in the same state transition that fires the effect. Detached panels retained after repair keep the exclusion mask of the wreck. Cracked panes use the original retail Damaged glass shader and global glass_fracture texture (s14), with per-pane fracture strength, aspect-scaled UVs and the eight source UV offsets. Fracture strength accumulates until repair, and the underlying pane remains visible before smashing. The built-in shader fallback retains tint. Shatters use the original `Glass_shattering.lef` descriptors, `GLINTERGLASS` and `TWINKY` textures, and the native glass mesh and texture; no replacement shard geometry is generated.

Particle emission stops after its source window, and live Lion particles finish. Native shards are world-space and survive vehicle repair until their own lifetime ends. Repair stops attached emission and restores the pane state. Native debris uses a bounded 480-slot circular pool, matching the capacity of the source's five 96-piece buckets; its recycling granularity differs from the source bucket allocator. A finite-input guard handles panes facing straight up, where the console's unguarded `up × normal` calculation is singular.

## Validation

- `run.cmd test -p bp_deform -p bp_texture -p viewer --lib --locked --offline -- --include-ignored`: **122 passed, 0 failed** (25 deformation, 6 texture, 91 viewer).
- The explicit asset integration test loads, decodes and simulates Lion glass and native glass meshes/textures in both `D:/Games/Burnout Paradise` and `D:/recomp/build/game_official`.
- `run.cmd check --workspace --all-targets --locked --offline`: passed.
- `run.cmd build --release -p viewer --bin bp-viewer --locked --offline`: passed. The release viewer includes the new integration.
- Retail-data synthetic crash screenshot: `D:/recomp/build/glass-port/retail-shatter.png`. This exercises pane state transitions and rendered shards/glints, not a retail-game physics comparison.
- Final controlled comparison: `retail-front.png` and `decomp-glass-retail-world.png` under `D:/recomp/build/glass-port/` have identical SHA-256 `a659bc58bffdab68a25adafc65877e3213092b87abd233c396b4d2a110274439`. Each trace records panes 0/1/4 spawning 1/1/3 Lion effects and 62/60/273 native pieces (395 pieces total). This establishes equivalence for this asset/frame check, not whole-game retail parity. The separate `retail-logs/` and `decomp-glass-logs/` directories retain the event traces.

For a controlled comparison, use the retail world with `--glass-data-dir D:/recomp/build/game_official` to source only the glass effects/debris from converted decomp data:

```powershell
.\target\release\bp-viewer.exe --game-dir 'D:\Games\Burnout Paradise' --glass-data-dir D:\recomp\build\game_official --world --drop-car --no-chase --no-crash-cam --no-audio --dent 80 --dent-side front --dist 6 --yaw 35 --pitch 12 --screenshot D:\recomp\build\glass-port\decomp-glass-retail-world.png
```

## Remaining fidelity limits

The original GlassFracture shader is translated from the retail shader cache, including its two original fracture-map samples. Native shards use the existing textured FX renderer rather than the console's specular debris shader. Traffic/opponent actors currently have no pane deformation model, so this integration generates glass events for the player's deformable car. Full replay glass-event recording/playback is not present.

A full scene launched directly from `build/game_official` reaches the pre-existing collision-format incompatibility and fails to find ground at the spawn point. That limits full-scene acceptance for converted data; the isolated glass asset checks pass. Android ARM64 release was rebuilt and installed in place on CPH2767 (3C15CD003GQ00000). NativeActivity stayed running and loaded the original 512x512 fracture texture. The final controlled on-device GPU render shows the authored fractured windshield and side pane: D:/recomp/build/glass-port/phone-authored-window-cracks.png. Original eight-opponent launch settings were restored. Side-by-side retail timing/appearance acceptance remains unperformed.

Fracture follow-up: both new fracture tests passed, including original map decoding from retail and converted decomp installs. Desktop controlled crack renders cracked-front.png and cracked-decomp.png are identical (SHA-256 25AC73B2946651DAAF1F909728546448EE7764341731B921D49D81ED7086B735). The original Damaged glass shader is used with CPU-skinned geometry and zero GPU verlet offsets to avoid double deformation. Renderer s14 now samples the persistent fracture texture instead of a flat placeholder.

Live-impact correction: crack strengths accumulate from every fixed-tick GlassEvent, independent of panel streaming, rather than only at draw time. The short-peak retention regression passes. All 25 deformation and 27 renderer tests pass, including cached shader validation; all 4 model tests pass, including separation of replacement glass from ordinary body geometry. On-device real wall impacts at 20 m/s with steering 0.8 produce crack growth on multiple panes and subsequent shattering (phone-live-cracks.log). The real-physics 180-tick capture is phone-real-window-cracks.png; its runtime trace is phone-final-runtime.log. Final phone settings restored to --opponents 8. Traffic/opponent glass remains outside this integration. Desktop screenshots and hash comparisons above predate the final replacement-model fix.

### Immediate pane removal follow-up (2026-10-07)

- bp_model tests: 5 passed, including authored pane flag parsing; viewer compile passed.
- Android release built, aligned, signed and installed with adb install -r on CPH2767.
- Heavy front impact phone capture phone-window-gone.png logs pane 0/1/4 shatters and 395 native shards. Authored exclusion flags remove the remaining window layers; normal settings restored and NativeActivity relaunched.
- Repair snapshot confirmed reset in logs but the fixed orbit remained at the old car location, so that screenshot does not verify repaired window appearance.
