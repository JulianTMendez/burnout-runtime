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

## Findings from the black-lane / car-paint pass (viewer)
- **Road decal layers are alpha-blended.** In the road material (shader id 1337901917, 5 sampler slots) slot 1 is a RGBA marking layer with a mean alpha of ~4/255 (e.g. `0xaf0521d1`: RGB ~ black, alpha ~ empty except lane lines); slot 2 is a grey grain texture, slot 3 a 1024x256 DXT5 wear/dirt layer, slots 4-5 the 8x8 dummy. Drawn opaque, the empty texels are black ("black lanes"). Fix: textures with mean alpha < 40/255 and > 50 % clear are drawn alpha-blended (depth-write off, small depth bias) over the base ground. STRONG for the marking layer, the grain/wear roles are UNKNOWN.
- **Vehicle vertex colours are not tints.** Multiplying them over the textures gives rainbow noise (per-vertex data of unknown meaning, maybe paint/damage masks). The viewer ignores them for vehicles.
- **Body paint.** Shader 1459396746 (slots: 1024^2 DXT5 detail/normal-like map with hatch pattern, 1024x512 AO, 256^2 DXT5, 1024x512 DXT1) and shader 22891915 (AO first). Paint colour is not in any texture; the viewer draws `--paint r,g,b` (default red) x the AO map. Shader ids are from CARBB1GT only (LIKELY for other cars).
- Debug: `BP_DUMP_MATERIALS=1` prints shader id and slot textures (format, size) for every material loaded; `bp-texid --out dir <hex ids>` dumps textures from anywhere in the install as PNG.

## Ground/road detail layer and the "blurry ground" (viewer)
- Road-like shaders 1337901917 and 2393013115 (5 slots) and the pavement shader 3299356349 (colour 512^2 + grain 256^2) carry a grain texture in slot 2; the viewer multiplies slot 1 by slot 2 (x2) with the grain UV scaled x12 (HEURISTIC: the real UV set / tiling constant is undecoded; only one UV set is read). Extra Bgra8 slots on the road shader (2048x512, 512x512) are two-channel normal-like maps, not used.
- The mottled light-grey ground around the start point is shader 3051074708: ONE 256^2 texture, no grain layer. It is drawn as authored here; if the original looks different there, the difference is a missing shader input (lightmap or constant) rather than a wrong texture.
- Debug env vars in `bp-viewer`: `BP_SHADER_TINT=1` flat-colours meshes by shader id (prints the table), `BP_BIG_MESHES=1` prints meshes over 100 m, `BP_DUMP_MATERIALS=1` prints materials.


## Material constants and what the vehicle slots are (2026-10-01; from the decomp + verified on CARBB1GT)
Source: the decomp's `CgsMaterialResourceType::FixUp`, `ShaderConstantsInternal` and `ShaderConstantHashTable`, checked against the car's real material blocks.

**Block layout (retail PC, offsets from the block start, 32-bit).** Header: `+0x00` technique table, `+0x09` sampler count (s8), `+0x0C` samplers (20 bytes each, first word a name pointer), `+0x10` / `+0x14` / `+0x18` pointers to shader-constant blocks. A constant block is `{count, sizes[], data[], name_hashes[], handles}`: `sizes[i]` in float4s, `data[i]` points at the values, `name_hashes[i]` is the constant's hash. `bp_material::constants` reads them (STRONG on all CARBB1GT materials seen).

**Constant name hash (CONFIRMED).** `hash = ~crc32(name)`. Names are not in the data (the shader resources' hash tables are filled with `0xCDCDCDCD`), but the shader programs keep their parameter names as strings; hashing every string in `SHADERS.BNDL` matched five constants exactly:

| hash | name | values on the CARBB1GT trim / glass |
|---|---|---|
| `f6e27caa` | `materialDiffuse` | trim (0.451, 0.451, 0.451, 1) / glass (0.038, 0.352, 0.054, 1) |
| `3859100b` | `g_fresnelRanges` | (1, 2, 0.25, 1.4) / (0, 0, 0.3, 1) |
| `aaed5004` | `g_reflectConstants` | (120, 2, 0.4, 2) / (300, 1, 1.4, 2) |
| `110943f5` | `g_specularConstants` | (0.95, 10, 1, 1) / - |
| `ffbbabe6` | `g_scratchFresnelRanges` | (1.8, 2, 0, 0.2) / - |

Engine-wide constants are set per frame by name from `BrnRendererModule` (e.g. slot 20 `g_paintColour`, 21 `g_pearlescentColour`, 24 `g_selfIlluminationMask`, 30-32 glass fracture); the paint colour is therefore NOT in the material but comes from the car's colour palette (`GetPaintColours()`), which the viewer still replaces with `--paint`.

**Vehicle materials, checked in the viewer by isolating each shader (`BP_ONLY_SHADER=<id>`):**
- Shader 1801200557 (trim, shut lines): sampler 0 is a **normal map** (red/cyan, mean 0.5), sampler 1 a dirt layer. Drawn as the flat `materialDiffuse` (silver-grey); read as a colour, the normal map drew the pale teal seams.
- Shader 1587809075 (window glass): sampler 0 is a grey layer with defroster lines, alpha about 0.9. Drawn as a transmissive tint (destination x `mix(1, materialDiffuse, alpha)`), which keeps the interior visible behind the glass. APPROXIMATION: reflection and Fresnel (`g_reflectConstants`, `g_fresnelRanges` and a reflection sampler) are GPU shader code and are not emulated, so the glass has no sky reflection.
- Shader 427607265 / 2578703556 (lights): sampler 0 is the lights atlas (diffuse in RGB, cut-out in alpha), sampler 1 a normal map, sampler 2 an emissive mask (R/G/B mark brake / always-on / reverse lamps, matching the `g_selfIlluminationMask` channels).
- Debug: `BP_ONLY_SHADER=<id>` draws only that shader's vehicle meshes textured and everything else black; `BP_SHADER_TINT=1` now also tints vehicles per shader.

**Paint, trim and glass as the console draws them (checked against a retail screenshot of the same car):**
- The paint shader (1459396746) takes its body colour as `lerp(paint mix, DiffuseTextureSampler.rgb, DiffuseTextureSampler.a)`. The shipped sampler-0 texture (`0x09a4bb9c`) is a UV-layout template at alpha 180/255 with the opaque plate logo, so read literally it turns the whole body into the template (dark, with a carbon-like weave). The viewer clears the translucent texels (plain paint) and keeps the opaque ones (the plate). The real livery layer, chosen per car in the livery screen, is not decoded (liveries are separate car ids, `BrnProgressionLiveryData`).
- Trim / shut-line strips (shader 1801200557, no texture in its pixel shader) lie in front of the paint; drawn as is they show as silver strips along every panel edge, which the console does not show. They are drawn `TRIM_PUSH_BACK_M` (0.1 m, `BP_TRIM_PUSH` overrides) further along the view ray, depth only. The cause on the console is not established; the push-back reproduces the look.
- `vFace` of the translated pixel shaders is now the D3D sense (clockwise front). It was inverted: the retail glass shader draws its front face as 30 % black and the back face with the reflection, which made the windows bright yellow-green, and double-sided world meshes (grass tops, foliage) were lit from the wrong side.
