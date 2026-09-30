# World collision (WORLDCOL.BIN, PolygonSoupList type 0x43)

Evidence: `bp-col stats` over all 369 lists, raycasts, and collision-overlay renders in `bp-viewer`.

Validation: 369/369 lists parse; 21,670 soups, 778,622 polygons (534,989 quads + 243,633 triangles = 1,313,611 triangles), 1,208,098 vertices; 0 vertices outside their list's world AABB (+0.5 m). World extent x -3961..5793, y -48..674, z -3765..2098.

## Layout (STRONG for geometry, UNKNOWN for property bits)
```
0x00 f32[3] AABB min   0x10 f32[3] AABB max     (world space)
0x20 u32 soup-offset table (0x30)  0x24 u32 AABB-group table (unused)  0x28 u32 soup count  0x2c u32 total size
soup: i32 ox,oy,oz  f32 scale (0.015)  u32 polygon offset  u32 vertex offset  u32 w6 (undecoded)  u32 vertex count
  vertex = 3 x u16 (x,y,z); world = (o + q) * scale
  polygon = 12 bytes: u32 props | u8 idx[4] | u8 tail[4];  idx[3]==0xFF -> triangle; props==0 ends the list
```
Quads are stored in **strip order** (0,1,2,3; diagonal is 1-2): triangles (0,1,2) and (1,3,2). Treating them as a loop leaves saw-tooth holes in flat roads (seen and fixed).

## Meaning of the property words - UNKNOWN
- props: 350k polygons have bytes 0-1 = ff ff and use bytes 2-3 as flags (byte3 top values 0x84, 0xa0, 0xc4, 0x8c); the rest have a variable byte 0 (256 distinct) and byte 1 in 0x80..0x8f. Tail bytes: 55 distinct (0x1a, 0x22, 0xa0, 0x21 dominate).
- Surface type / friction is not yet identified; `bp-viewer --collision --col-mode N` colours by each byte for study.

## What it shows
Flat ground and road surfaces (large polygons, sometimes tens of metres) plus vertical walls for buildings and road edges, with gaps over water/void. Raycasts in downtown: ground y = 0.14..0.77 m, normals near vertical.

Implementation: `crates/collision_bp` (parser, 128 m soup grid, Moller-Trumbore raycast, height_at), `bp-col stats|ray`, viewer overlay (`C`, `K`).
