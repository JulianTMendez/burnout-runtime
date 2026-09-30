# Known formats

Confidence: CONFIRMED (validated on real data) / STRONG / LIKELY / UNKNOWN.

| format | confidence | notes |
|---|---|---|
| BundleV2 container (`bnd2`) | STRONG (retail PC, platform 1) | Layout in `formats/bundlev2.md`. Header, 0x40-byte entries, 3 memory blocks, zlib flag, import table. Not yet run on a retail PC file. |
| Endianness | STRONG | Inferred from version word (== 2). PC little-endian; X360/PS3 big-endian per public docs. |
| Resource ids | LIKELY | 64-bit; believed to be a hash of the resource name (community docs). Unverified here. |
| Resource type ids | LIKELY (few) | Only a handful seen in an existing diagnostic script: 0x0 Raster/Texture, 0xE TextureState, 0xF MaterialState, 0x21 Font. Those came from a decomp-built (non-retail) file. |
| Resource type table (68 ids) | STRONG for the rendering chain, LIKELY elsewhere | `formats/resource_types.md` |
| Texture pixel format, vertex/index layouts, material params, world placement, collision, vehicle attributes | UNKNOWN | blocks located, contents not decoded |

Reference sources to consult (priority per brief): PC executable; existing community BundleV2 tools (Bundle Manager); public Burnout modding docs; runtime observation. Record evidence per item in `research/<area>/`.
