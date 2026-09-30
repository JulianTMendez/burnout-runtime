# BundleV2

Confidence: STRONG (X360 and retail PC). Retail PC is platform id 1.

Retail PC validation 2026-09-30 (`D:/Games/Burnout Paradise`): 2693 bundles (2324 zlib-compressed, 369 not), 219,836 resources, 0 failures, 68 distinct type ids. Still outstanding: comparison with a community tool.

Validation 2026-09-30 (`bp-bundle verify D:/recomp/build/game_official`): 1951 bundles, 363,775 resources, 0 failures. Every block decoded to exactly its declared size and every import table stayed in bounds.
- 6 files are platform 2 (X360 originals, big-endian; 5 zlib-compressed, 1 not). This is the strongest evidence: real console data confirms header, entry offsets, size words, zlib blocks and BE detection.
- 1945 files are platform 4 (uncompressed, converted by the decomp tooling, not retail PC). They confirm only that the layout is self-consistent, not that retail PC matches.
- 65 distinct type ids seen (not yet catalogued).


Evidence:
- Public community documentation of the "bnd2" container (recalled, not re-verified this session).
- A diagnostic script in the sibling workspace (`D:\recomp\tools\diagnostics\dump_bundle.py`) parses the same layout; it targets a decomp-built file (platform id 4), so it supports the field offsets but not retail values.
- `crates/bundle` synthetic round-trip tests (self-consistency only).

Known (LIKELY):
```
0x00 "bnd2"   0x04 version=2   0x08 platform   0x0C debug off
0x10 count    0x14 entries off  0x18 data off[3]  0x24 flags (bit0 compressed)
entry (0x40): +0 u64 id, +8 u64 ?, +0x10 u32 size[3], +0x1C u32 disk[3],
              +0x28 u32 diskoff[3], +0x34 import off, +0x38 type, +0x3C u16 nimports, u8 flags, u8 stream
size word: low 28 bits = bytes, high 4 bits = log2(alignment)
import: 16 bytes = u64 id, u32 offset, u32 pad; located in the main block at import off
```

Unknown: entry +0x08, flag bits other than 0, debug block, per-platform data-offset semantics.

Experiments: run `bp-bundle info/list` over every bundle of a real install; check that entries tile the data region, sizes decompress exactly, and import ids resolve to resources in the same or sibling bundles.

Implementation status: `crates/bundle` (read-only).
