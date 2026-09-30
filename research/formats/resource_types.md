# Resource type ids (retail PC, `D:/Games/Burnout Paradise`)

Source: `bp-bundle catalog` (full table: `type_catalog_raw.md`, 68 ids, 2687 bundles excluding the third-party `DLC Unlocker` folder) and `bp-bundle deps` (import edges resolved inside one bundle).

Confidence: CONFIRMED = structural evidence in our data; LIKELY = role inferred from file names/sizes; names in *italics* are conventional community names, recalled and not independently verified.

## Rendering chain (CONFIRMED by import edges)
Edges seen in `TRK_UNIT100_GR.BNDL` and `VEHICLES/VEH_CARBB1GT_GR.BIN`, identical in shape:
```
0x2a Model  -> 0x0c Renderable
0x0c Renderable -> 0x01 Material (257/477 edges), 0x0a VertexDescriptor (514/1828)
0x01 Material -> 0x0e TextureState, 0x0f MaterialState, external (shaders, SHADERS.BNDL)
0x0e TextureState -> 0x00 Texture (vehicle bundle) / external (shared textures)
0x10006 (vehicle graphics spec) -> 0x2a          0x10010 (per-unit world) -> 0x2a
0x23 (per-unit) -> 0x2a + external
```
| id | role | conf | evidence |
|---|---|---|---|
| 0x00 | *Texture / raster*: main block fixed 32 bytes, pixel data in gfx-sys block (128 B .. 5.6 MB) | CONFIRMED | size pattern; target of 0x0e |
| 0x01 | *Material*: 272-656 B, imports 0x0e/0x0f/external | CONFIRMED | edges |
| 0x0a | *Vertex descriptor*: 32-128 B, no imports | CONFIRMED | targeted by 0x0c only |
| 0x0c | *Renderable* (mesh part): main 304-12896 B, vertex/index data in gfx-sys block up to 1.7 MB | CONFIRMED | edges, sizes |
| 0x0e | *Texture state* (sampler binding): fixed 80 B, one import each | CONFIRMED | 48500 res / 48500 imports |
| 0x0f | *Material state*: fixed 240 B | CONFIRMED | targeted by 0x01 |
| 0x2a | *Model*: 48-160 B list of renderables | CONFIRMED | edges |
| 0x32 | Shader: 88 in SHADERS.BNDL only | LIKELY | file name; external target of materials |
| 0x21 | Font (54 .FONT files) | CONFIRMED | extension |

## World (per track unit `TRK_UNIT*_GR.BNDL`, 369 units)
| id | role | conf |
|---|---|---|
| 0x10010 | per-unit list referencing models (11569 imports, 0x2a and external); likely static instance list | LIKELY |
| 0x10011 | one per unit, 64 B-53 KB, no imports; unknown data | UNKNOWN |
| 0x10016 | two per unit, 80 B-3.7 KB | UNKNOWN |
| 0x23 | one per unit, up to 76 KB, 81k imports to models/external; likely placed props/scenery | LIKELY |
| 0x25 + 0x43 | in `WORLDCOL.BIN`, exactly one each per unit (369): collision (0x43 up to 281 KB is the bulk data, 0x25 32 B header) | LIKELY |
| 0xb000 | `PVS.BNDL`, 162 KB: visibility data | LIKELY |
| 0x10001 AI.DAT, 0x10002 B5TRAFFIC.BNDL, 0x10003 TRIGGERS.DAT, 0x10018 STREETDATA.DAT, 0x30 DISTRICTS.DAT | AI sections, traffic, triggers, street/road data, districts | LIKELY (file names) |

## Vehicles (`VEHICLES/VEH_*_{GR,AT,CD}.BIN`, 451 vehicles)
| id | where | role | conf |
|---|---|---|---|
| 0x10006 | `_GR` | graphics spec, imports models (13728 imports) | CONFIRMED (edges) |
| 0x1001c | `_AT`, 451 (one per vehicle), 6-31 KB | attribute/handling parameters ("AT") | LIKELY |
| 0x45 / 0x46 | `VEHICLEDEFS/*.BIN`, `_CD.BIN` | vehicle definition / per-vehicle data | LIKELY |
| 0x10005 | `VEHICLELIST.BUNDLE` | vehicle list | LIKELY |
| 0x10009 | `WHEELS/WHEELLIST.BUNDLE` | wheel list | LIKELY |
| 0x10023, 0x10024 | DLC `_AT` | extra per-vehicle attribute data | UNKNOWN |

## Other
Audio/engine banks: 0xa000, 0xa020-0xa029 (`ENGINES/*.BUNDLE`, `SOUND/AEMS/*`, Nicotine assets): LIKELY audio. UI: 0x1e (GUIAPT, 416 resources with imports: Apt UI components), 0x1f popups, 0x2c/0x2e/0x2f HUD messages. Environment: 0x10012-0x10014, 0x2b colour cubes. Scripts: 0x10025/0x10026 (`LUA/`). Progression 0x1000e, particles 0x10008/0x1000b/0x10019/0x1001b/0x1001d, cameras 0x41/0x1c, videos 0x42, language 0x27, post-fx 0x31: LIKELY (file names only).

## Other findings
- Bundle header flags across all 2687 retail files are only `0x7` (2318) or `0x6` (369): bit0 = compressed, bits 1-2 always set. Bit 3 (debug/name table) is never set, so **retail bundles carry no resource names**; ids are all we get.
- Uncompressed bundles are exactly the 369 `TRK_UNIT*_GR.BNDL` world files. Vehicles, engines, GUI are compressed.

## Next experiments
1. Decode type 0x00 main block (32 B) and pixel formats against gfx-sys sizes -> texture viewer (Phase 4).
2. Decode 0x0c + 0x0a to find vertex/index layout (Phase 5).
3. Determine what 0x10010 / 0x23 / 0x10011 / 0x10016 hold by diffing across units and checking import offsets for transform-like floats (Phase 7).
