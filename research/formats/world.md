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
- Road surface / terrain: large white slabs in the render are ground pieces whose sampler slot 1 is not the diffuse or whose texture is white; not investigated. Big quads with far-flung vertices also show up (a green plane in TRK_UNIT100 spans a large area).
- Streaming rules, LOD switching, visibility.

## Streaming viewer (implemented)
`bp-viewer --world [--at x,z] [--height h] [--draw-distance m]`: `bp_world::WorldIndex` reads all 81,469 instances once (~2 s) into a 128 m xz grid; each frame the viewer queries the cells around the camera, culls by distance and view frustum (model bounding sphere x instance scale), picks a LOD by distance (0 <120 m, 1 <300, 2 <550, else 3), loads missing models on the main thread within a 12 ms per-frame budget, and draws one instanced draw call per mesh. GPU memory is budgeted (default 1.5 GiB, env `BP_GPU_BUDGET_MB`) with least-recently-used eviction of models and their textures; the bundle-file cache is capped at 768 MiB.
Measured (RTX 2060, release build, `--autofly`): flying 6 km across the city at 150 m/s in 40 s gives median frame 6.9 ms (vsync-capped), p99 8.5-10 ms, occasional single-frame hitches up to 100 ms when a large model loads; a 200 MB budget evicted 266 of 655 loaded models and held residency at 175 MB. A 40 s default-budget flight only ever needed ~200 MB.
Meshes whose first texture is a tiny pure-white swatch (308 meshes in a 150 m sample) are hidden by default: they are proxy slabs hiding the real road surface (`--show-white` to keep). Textures whose alpha is partly clear are alpha-tested (foliage, fences); HEURISTIC, since some textures store other data in alpha.

## Older viewer note
`bp-viewer --region x,z,radius` (world metres) loads and draws all instances of all units in range (each instance's geometry is duplicated; fine for a few hundred instances, not for the whole city). `F` toggles a fly camera (WASD, Q/E down/up, Shift fast, drag to look). 
