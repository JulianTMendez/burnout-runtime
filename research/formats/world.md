# World: track units and instances

Evidence: `TRK_UNIT*_GR.BNDL` (369 files), `bp-viewer --unit/--region`, and a top-down plot of every instance position (81,469 points) that traces the coastline, city grid and mountain roads of Paradise City.

## Track units (`TRK_UNIT<N>_GR.BNDL`) - not spatial cells
- Each file holds one instance list (type 0x23) plus local models (0x2a), renderables, materials and textures, and small resources of types 0x10010, 0x10011, 0x10016.
- **Instances inside one unit span the whole map** (x -4966..5750, z -4398..3457 across all units; a single unit typically spans > 2000 m). So a unit is a streaming/content group, not a region; locating the geometry near a point means scanning every unit's list. (How the original decides what to stream is UNKNOWN; possibly via PVS.BNDL / STREETDATA.)
- 18 tiny units (e.g. TRK_UNIT0) hold exactly one instance at (-898, ?, -629).

## Instance list (0x23) - LIKELY, verified by picture
```
word0 = offset of first record (16)   word1 = record count (== import count)
record (0x50 bytes) at first + i*0x50:
  +0x00 model import slot   +0x04 u16 0xffff-ish flags (undecoded)
  +0x10 rotation row 0 (3 floats + junk word)   +0x20 row 1   +0x30 row 2
  +0x40 translation (3 floats) + junk word
```
Row-vector convention (v * R + t). World-space metres, y up. The junk words in the 4th column are not a valid w (values like 0x0068a5d8); they are ignored. Models come from the unit itself or from shared bundles (about 60 % external, e.g. GLOBALPROPS).
Evidence: 81,469 instances plotted give a map-shaped point cloud; a 150 m region around (2000, -1100) renders skyscrapers, trees, an elevated road and a marked street with correct texturing.

## Not decoded yet
- 0x10011 (174 records of 0x50 bytes: a 3x4 transform plus `{6, 0x6e060, 0xc0ffff, 0}`), no model imports: probably instances referencing entries in 0x10010's model table by index.
- 0x10010 (49 imports: 13 local models, 36 external), 0x10016 (boxes / paths?), `WORLDCOL.BIN`, `PVS.BNDL`.
- Base ground (stopgap, implemented): the viewer draws the upward-facing WORLDCOL triangles (normal y > 0.6) as flat dark asphalt 6 cm below the collision surface, so there is a continuous ground under the road decals and between roads (`--no-ground` turns it off). This is the drivable/collision surface, NOT the original's visual terrain; canal beds and other collision floors are drawn too, and real materials/textures are still UNKNOWN.
- Base terrain / asphalt (original finding): with the white proxy slabs hidden, roads show only their decal layer (markings) over nothing, and there is no ground between roads; where the real ground comes from is UNKNOWN. A very large green plane appears in TRK_UNIT100 (a huge quad spanning hundreds of metres) - unexplained.
- Streaming rules, LOD switching, visibility.

## Streaming viewer (implemented)
`bp-viewer --world [--at x,z] [--height h] [--draw-distance m]`: `bp_world::WorldIndex` reads all 81,469 instances once (~2 s) into a 128 m xz grid; each frame the viewer queries the cells around the camera, culls by distance and view frustum (model bounding sphere x instance scale), picks a LOD by distance (0 <120 m, 1 <300, 2 <550, else 3), loads missing models on the main thread within a 12 ms per-frame budget, and draws one instanced draw call per mesh. GPU memory is budgeted (default 1.5 GiB, env `BP_GPU_BUDGET_MB`) with least-recently-used eviction of models and their textures; the bundle-file cache is capped at 768 MiB.
Measured (RTX 2060, release build, `--autofly`): flying 6 km across the city at 150 m/s in 40 s gives median frame 6.9 ms (vsync-capped), p99 8.5-10 ms, occasional single-frame hitches up to 100 ms when a large model loads; a 200 MB budget evicted 266 of 655 loaded models and held residency at 175 MB. A 40 s default-budget flight only ever needed ~200 MB.
Meshes whose first texture is a tiny pure-white swatch (308 meshes in a 150 m sample) are hidden by default: they are proxy slabs hiding the real road surface (`--show-white` to keep). Textures whose alpha is partly clear are alpha-tested (foliage, fences); HEURISTIC, since some textures store other data in alpha.

Controls: `F` toggles the fly camera (WASD, Q/E down/up, Shift fast, drag to look), `G`/`N`/`1-4` shading modes, `V` vertex colours, `[`/`]` LOD bias.

## Which track units are drawn (PVS and backdrop stand-ins)

Evidence: `PVSModule::Update` (0x822EE050), `ZoneList::GetFirstZoneForPoint` (0x822BADA8), `Zone::IsPointInZone` (0x822BAB60), `WorldEntityModule::UpdateStream` (0x822F9740), `LoadBackdropForZone` (0x822EDBC8), `UpdateBackdropSceneEntities` (0x822D8730), `CgsGraphics::Instance`.

- `PVS.BNDL` holds one `ZoneList` (type 0xB000): 369 convex four-corner polygons on the ground plane (x, z). A zone's 64-bit id has the track unit number in its low half. Each zone lists neighbours (all "unsafe" in the shipped data, flags 1 = render, 3 = render + immediate). The PC bundle keeps the console layout with 32-bit block-relative pointers (`bp_world::pvs`).
- Each frame the console finds the zone of the player's car and asks the world graphics streamer for that zone and all its neighbours (about 25 units). Units outside the set are not drawn at all.
- A unit's instance list (type 0x23; header: array offset, total entries, complete entries) has the complete instances first and then backdrop stand-ins: coarse copies of geometry that belongs to another unit (`Instance +0x04` = that unit, 0xFFFF = none). Only the stand-ins of the player's own unit are in the scene, and a stand-in is removed while the unit it represents is resident.
- 38,971 of the 81,469 instances in the install are stand-ins. The coarse landscape model 0x74cbd431 is one of them (a stand-in for unit 206, listed in 25 other units). Drawing stand-ins together with the real units was the "blotchy ground over the real road" artefact; no depth bias is involved.
- `Instance +0x0C` (`mfMaxDrawDistanceSq`) is zero throughout the shipped data, so it culls nothing.
- Viewer: the player is the car, else the camera; `--no-pvs` draws everything in range as before.
