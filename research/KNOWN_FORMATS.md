# Known formats

Confidence: CONFIRMED (validated on real data) / STRONG / LIKELY / UNKNOWN.

| format | confidence | notes |
|---|---|---|
| BundleV2 container (`bnd2`) | STRONG (retail PC, platform 1) | Layout in `formats/bundlev2.md`. Header, 0x40-byte entries, 3 memory blocks, zlib flag, import table. Validated on 2693 retail PC bundles. |
| Endianness | STRONG | Inferred from version word (== 2). PC little-endian; X360/PS3 big-endian per public docs. |
| Resource ids | LIKELY | 64-bit; believed to be a hash of the resource name (community docs). Unverified here. |
| Resource type table (68 ids) | STRONG for the rendering chain, LIKELY elsewhere | `formats/resource_types.md` |
| Texture (type 0x00): header, BC1/BC3/BGRA8, cube flag | STRONG | `formats/texture.md` |
| Renderable / Model / VertexDescriptor | STRONG structure, vertex stride rule UNKNOWN (heuristic) | `formats/model.md` |
| Material / TextureState import structure | STRONG; slot meaning and constants UNKNOWN | `formats/material.md` |
| Vehicle ids, vehicle list, wheels | STRONG (ids, wheel names), LIKELY (placement) | `formats/vehicle.md` |
| World instance list (0x23), track units | LIKELY, verified visually | `formats/world.md` |
| World collision (PolygonSoupList 0x43) | STRONG geometry, UNKNOWN property bits | `formats/collision.md` |
| AttribSys vault (0x1C), all eight vehicle-physics records | STRONG container; field names/offsets CONFIRMED for 155/172 fields (exact hashes); 17 names UNKNOWN (steering 8, drift 4, boost 4, collision 1) | `formats/attribsys.md` |
| Mip padding rule, vertex/index layouts, material params, world placement, collision, vehicle attributes | UNKNOWN | blocks located, contents not decoded |

Reference sources to consult (priority per brief): PC executable; existing community BundleV2 tools (Bundle Manager); public Burnout modding docs; runtime observation. Record evidence per item in `research/<area>/`.
