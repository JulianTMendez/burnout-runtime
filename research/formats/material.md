# Material (0x01), TextureState (0x0e), MaterialState (0x0f)

Evidence: `bp-bundle deps` edges over the install, manual dumps of VEH_CARBB1GT_GR.BIN, and `bp-viewer` renders.

## Material (0x01) - 272..656 bytes
- Imports (STRONG): one external **shader** at patch offset 0x10 (id lives in SHADERS.BNDL / not in the same bundle), several **material states** (type 0x0f, slots 0x24, 0x44, 0x64, 0x84 - 0x20 apart) and 1-4 **texture states** (type 0x0e) in sampler order. In the common layout the texture-state slots are 0xb4, 0xc8, 0xdc, 0xf0 (0x14 apart); a shorter layout starts at 0x94.
- Material states and texture states are separate resources shared between materials; texture states are often in the material's own bundle while their textures live elsewhere (`VEHICLETEX.BIN`, `SHADERS.BNDL`, ...). Resource ids are install-wide, so a lookup must search all bundles (`assets::Install`).
- Tail of the block (LIKELY, not decoded): a list of shader constants - 3 float4 values behind pointers, with 32-bit hashes naming them (e.g. `3f800000 40000000 3f000000 3f800000`, and `3f6f96f9 3f800000 3f75a2b9 3f800000` which looks like a tint colour). Parameter names are hashes; retail bundles carry no names.

## TextureState (0x0e) - 80 bytes, exactly one import
Import 0 = the texture (type 0x00). Remaining words (filter/address modes, LOD bias `bf666666` = -0.9 seen) UNKNOWN.

## MaterialState (0x0f) - 240 bytes
Fixed-size render-state block (blend/depth/cull-like flags). UNKNOWN; not used by the viewer.

## What sampler slots mean - UNKNOWN
Depends on the shader. Observations on the Skyline-like coupe (VEH_CARBB1GT):
- Slot 1 of the body-paint material is a 1024x1024 DXT5 that is almost black with a small logo and a UV-layout pattern (a decal/dirt layer); **paint colour does not come from a texture** (it must be a shader constant chosen per vehicle colour).
- Slot 1 of lights/glass materials is a sensible diffuse (lit headlights, grille, glass gradient) - UVs and the material->state->texture chain are therefore correct.
- Slots 2-4 include ambient-occlusion style maps (e.g. 1024x512 DXT1 mostly white with dark shadow regions).

## Viewer
`bp-viewer --screenshot out.png --mode grey|normals|1|2|3|4` renders offscreen; interactive: drag to orbit, wheel to zoom, keys G N 1-4 [ ].
Known gaps: no wheels (`WHEELS/`), no shader emulation, mip 0 only, no alpha handling, paint colour not applied.
