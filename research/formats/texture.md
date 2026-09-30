# Texture (bundle type 0x00)

Confidence: STRONG for header and mip-0 decode; UNKNOWN for mip layout details.

Evidence (`bp-tex "D:/Games/Burnout Paradise"`, retail PC):
- All 6263 textures in 2687 bundles parse and decode mip 0 with 0 failures.
- Stored pixel size >= block-exact mip chain size in every case, by 0..120 bytes (per-mip alignment padding, rule not yet derived). 7 cube maps store exactly 6 faces (128x128 BC1 = 49152 = 6 x 8192).
- Visual check: decoded a vehicle light atlas (BC3, 512x512) and an ambient-occlusion map (BC1, 1024x512); both correct, no channel swap or flip.

Layout: main block = 32 bytes (8 LE u32), pixel data = gfx-sys block (block 1).
```
w0..w2 zero   w3 unknown (0x1, 0x01010001, 0x10001, 0x01000001)
w4 format: 'DXT1' 2276+742+... | 'DXT5' | 0x15 = A8R8G8B8 (BGRA byte order)
w5 width (lo16) | height (hi16)
w6 byte1 = mip count, byte2 = 1 => cube map (6 faces), byte3 = 0x08 usually, byte0 = 1
w7 zero
```
Format counts: DXT1 and DXT5 dominate; 203 are A8R8G8B8.

Unknown: meaning of w3 and w6 byte3; inter-mip padding; cube face order; sRGB vs linear (not stated in header, likely per-material); whether alpha in DXT1 is used.

Implementation: `crates/bp_texture` (parse + BC1/BC3/BGRA -> RGBA8), `bp-tex` (list, dump PNG, whole-install check). A live wgpu viewer is still to do; wgpu can upload BC1/BC3 directly when the adapter has texture-compression-bc.
