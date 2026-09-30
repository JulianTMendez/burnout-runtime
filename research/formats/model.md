# Model / Renderable / VertexDescriptor

Evidence base: `bp-model "D:/Games/Burnout Paradise"` and manual dumps. All 77,328 renderables (type 0x0c) parse; every mesh in all of them resolves to a vertex layout. A decoded vehicle fender (VEH_CARBB1GT_GR.BIN) renders correctly in a software preview (wheel arch, smooth normals).

## Renderable (0x0c) - version 11, main block + gfx-sys block
```
0x00 f32[4] bounding sphere (x,y,z,radius)         STRONG (all vertices fall inside it)
0x10 u16 version = 11 | u16 mesh count             CONFIRMED (all 77,328 are v11)
0x14 u32 offset of mesh-pointer table
0x24 u32 offset of buffer-info: [+0] index-buffer bytes, [+8] vertex-buffer bytes   STRONG
     (0x20 -> struct whose word0 == 3*total triangles, all 294 checked)
mesh (0x80 bytes) at table[i]:
  +0x00 4x4 float matrix (LIKELY object transform; unused so far)
  +0x40 primitive type, always 4 (triangle list)   STRONG
  +0x48 start index   +0x4c vertex count   +0x50 base vertex (indices are absolute)   +0x54 triangle count   STRONG
  +0x58 import slot: material (type 0x01)
  +0x68,+0x6c,+0x70,+0x74 import slots: 4 vertex descriptors (type 0x0a)
gfx-sys block = [u16 indices (ib bytes)] [vertex data (vb bytes)] [padding]
```
## Vertex data layout - partly UNKNOWN
- A vertex's byte offset is `absolute_index * stride`, and **each mesh can have its own stride** (e.g. 52/40/60/60 in one renderable; regions contiguous, e.g. mesh starts at 46*60 = 2760, next at 483*60 = 28980 = exact end of previous).
- The stride is *declared* by the vertex descriptors, but the 4 slots of one mesh do not always agree with each other or with the data (renderable 0x?: slots all say 52, data is 48-byte). The runtime therefore **picks, per mesh, the declared stride whose decoded vertices are sane** (positions in the bounding sphere, unit normals >= 95 %). HEURISTIC, works for 100 % of retail meshes, but the true rule (likely: which slot is used for which render pass) is UNKNOWN.
- Because sanity is the selection criterion, "100 % pass" is not independent proof; only the visual check is.

## VertexDescriptor (0x0a)
`4 header words (word3 = element count)` then 16-byte elements: `w0 = offset<<16 | stride<<8`, `w1 = format`, `w2 >> 24 = semantic`.
Semantics: 1 position (float3), 3 normal (float3), 6 UV0 (float2), 0x15 probably tangent (float3), 0x0e/0x0f/... UNKNOWN. Formats: 2 = float3, 1 = float2 (STRONG); 5, 8 UNKNOWN.

## Model (0x2a)
Main block: word0 = offset of renderable-pointer array (imports patch each slot), byte 0x10 = renderable count; each renderable is one LOD, order LOD0..; a following float table holds switch distances (200/400/600 seen) - layout LIKELY only for 3-LOD models, garbage-prefixed for others.

## Not yet known
Skinning/skeleton, mesh matrix meaning, the two other vertex streams implied by the extra descriptors, semantic table completeness, per-part placement of a whole vehicle (type 0x10006), world instance placement.

Implementation: `crates/bp_model` (pure parsers), `bp-model` tool (`--obj`, `--preview`, directory check).
