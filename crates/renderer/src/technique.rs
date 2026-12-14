//! Retail shader techniques as WGSL modules: translates the vertex and pixel assembly of a technique
//! (`bp_shader`) with this renderer's meaning for each named constant and sampler.
//!
//! Conventions the translation relies on (all verified against the retail listings):
//! * `world` is read as `x*c20 + y*c21 + z*c22 + c23`, i.e. its registers are the columns of the
//!   instance matrix; `ViewProjectionModified` is read with `dp4`, i.e. its registers are the rows of
//!   the (column-vector) view-projection matrix; `ShadowMap_WorldToLight` is read like `world`.
//! * `IrradianceQuadricA/B` registers are the rows `lighting::quadric_irradiance` produces.
//! * Sampler registers s0-s3 are the material's texture slots 0-3, s15 is the shadow map, and cube
//!   samplers (reflections) read the sky model.
//! * Any other named constant is a material constant; it takes the next `mc[]` slot.

use crate::scene::FRAME_WGSL;
use anyhow::{bail, Result};
use bp_shader::asm::Program;
use bp_shader::emit::{self, Env};

/// Material constants one technique can read (a uniform array of this many float4).
pub const MAX_MATERIAL_CONSTANTS: usize = 16;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Variant {
    Opaque,
    /// Discards texels with alpha < 0.5 (foliage, fences).
    Cutout,
    /// Drawn with alpha blending (decals); no discard.
    Blend,
    /// The sky dome: its depth is pinned just in front of the far plane (the dome sits beyond the camera's far plane).
    Sky,
}

#[derive(Clone, Debug)]
pub struct TechniqueShader {
    vs: String,
    ps: String,
    /// Material-scope constants in `mc[]` slot order: (constant name, float4 element).
    pub material_constants: Vec<(String, u32)>,
    pub warnings: Vec<String>,
    /// Metres the geometry is moved away from the eye along the view ray, in depth only (0 = not).
    push_back: f32,
    alpha_test: Option<f32>,
}

const PROLOGUE: &str = r#"
struct TVsIn { pos: vec3<f32>, nrm: vec3<f32>, uv: vec2<f32>, uv1: vec2<f32>, col: vec4<f32>, tan: vec3<f32>, bone: vec4<f32>, bone_w: vec4<f32>, m: mat4x4<f32> };
@group(1) @binding(0) var t0: texture_2d<f32>;
@group(1) @binding(1) var t1: texture_2d<f32>;
@group(1) @binding(2) var t2: texture_2d<f32>;
@group(1) @binding(3) var t3: texture_2d<f32>;
@group(1) @binding(4) var t4: texture_2d<f32>;
@group(1) @binding(5) var t5: texture_2d<f32>;
@group(1) @binding(6) var t6: texture_2d<f32>;
@group(1) @binding(10) var glass_fracture: texture_2d<f32>;
@group(1) @binding(7) var tsamp: sampler;
@group(1) @binding(8) var<uniform> mc: array<vec4<f32>, 16>;
// `g_verletOffsets`: the displacement of each of the vehicle's 128 skin points (xyz, object space) and its scratch amount (w)
@group(1) @binding(9) var<uniform> verlet: array<vec4<f32>, 128>;
fn per_vehicle_fog(d: f32) -> vec4<f32> {
    let f = spow(clamp(d * lt.sc_coeffs.x - lt.sc_coeffs.y, 0.0, 1.0), lt.sc_coeffs.z) * lt.sc_coeffs.w;
    return vec4<f32>(lt.fog_col.xyz * f, 1.0 - f);
}
// the reflection cube map: the world and sky around the player's car (see `Scene::render_env_face`). The cube is
// addressed in a left-handed frame, so the world z axis is flipped for the lookup. The console's cube is A8R8G8B8
// (decomp PostFxRenderTargetPCLeaf.cpp, CreateEnvmapBuffer), ours is RGBA16F like the scene target: saturate so sky and
// sun texels above 1 do not turn the paint's glancing-angle reflection into a silver rim.
@group(0) @binding(4) var env_tex: texture_cube<f32>;
@group(0) @binding(5) var env_samp: sampler;
fn cube_env(dir: vec3<f32>) -> vec4<f32> {
    // lt.look.w: 1, or 0 for the `LightDebug::NoEnvReflection` view. The faces hold encoded technique output.
    return col_dec(saturate(textureSampleLevel(env_tex, env_samp, vec3<f32>(dir.x, dir.y, -dir.z), 0.0))) * lt.look.w;
}
"#;

struct RendererEnv {
    material: Vec<(String, u32)>,
    overflow: Vec<String>,
    /// Pixel sampler registers holding colours or colour multipliers, decoded by `col_dec` (see `is_colour_sampler`).
    colour_samplers: Vec<u32>,
    /// Pixel sampler registers of the grain layers (`detail_albedo` / `detail_normal` in `scene::FRAME_WGSL`).
    detail_albedo: Vec<u32>,
    detail_normal: Vec<u32>,
}

/// Samplers whose texels are colours or multipliers of a lit colour (albedo, emissive, lightmap, AO, specular mask):
/// decoded under `Look::linear_light` so their products with the light keep the retail values. Normal maps, 2x detail
/// maps, blend weights and damage masks are data and stay as stored.
fn is_colour_sampler(name: &str) -> bool {
    const COLOUR: [&str; 16] = [
        "DiffuseTextureSampler",
        "BlurDiffuseTextureSampler",
        "IllumTextureSampler",
        "EmissiveTextureSampler",
        "BlurEmissiveTextureSampler",
        "baseMapSampler",
        "OverlayTextureSampler",
        "AnimTextureSampler",
        "RiverFloorTextureSampler",
        "HorizontalFaceTextureSampler",
        "VerticalFaceTextureSampler",
        "SlantedFaceTextureSampler",
        "LightmapTextureSampler",
        "AoMapTextureSampler",
        "SpecularTextureSampler",
        "SpecularMapSampler",
    ];
    COLOUR.contains(&name)
}

fn sampler_regs(p: &Program, name: &str) -> Vec<u32> {
    p.regs.iter().filter(|e| e.file == bp_shader::asm::File::Sampler && e.name == name).map(|e| e.index).collect()
}

/// Material constants that are colours (multiplied with the light), decoded under `Look::linear_light`.
fn is_colour_constant(name: &str) -> bool {
    let n = name.to_ascii_lowercase();
    n == "materialdiffuse" || n.contains("colour") || n.contains("color")
}

fn row_of_view_proj(i: u32) -> String {
    format!("vec4<f32>(u.view_proj[0][{i}], u.view_proj[1][{i}], u.view_proj[2][{i}], u.view_proj[3][{i}])")
}

/// The engine-provided (non-material) constants.
fn global_constant(name: &str, e: u32) -> Option<String> {
    Some(match name {
        "world" => format!("vin.m[{e}]"),
        "worldViewProj" | "WorldViewProjection" => format!("(u.view_proj * vin.m)[{e}]"),
        // rows 0, 1: clip x, y; row 2: the clip w row; row 3: (A, B, 1, 0) with clip z = A*w + B
        "ViewProjectionModified" | "viewProjection" | "ViewProjection" => match e {
            0 | 1 => row_of_view_proj(e),
            2 => row_of_view_proj(3),
            _ => "lt.vp_zw".into(),
        },
        "ViewPosition" | "cameraposition" => "lt.eye".into(),
        "KeyLightDirection" => "lt.key_dir".into(),
        "KeyLightColour" => "lt.key_col".into(),
        "KeyLightSpecularColour" => "lt.key_spec".into(),
        "KeyLightClampedColour" => {
            "vec4<f32>(clamp(lt.key_col.xyz, vec3<f32>(0.0), vec3<f32>(lt.key_dir.w)), 0.0)".into()
        }
        "IrradianceQuadricA" => format!("lt.qa{e}"),
        "IrradianceQuadricB" => format!("lt.qb{e}"),
        "ScattCoeffs" => "lt.sc_coeffs".into(),
        "FogColourPlusWhiteLevel" => "lt.fog_col".into(),
        "ShadowMap_WorldToLight" => format!("lt.sm{}[{}]", e / 4, e % 4),
        "ShadowMap_Constants" => "lt.sh_c1".into(),
        "ShadowMap_Constants2" => "lt.sh_c2".into(),
        "ShadowMap_ObjectCsmSelect" => "vec4<f32>(0.0, 1.0, lt.sh_c1.x, 0.0)".into(),
        "HDRConstants" => "vec4<f32>(lt.key_dir.w, 1.0 / lt.key_dir.w, 0.0, 0.0)".into(),
        "SkyReflectionColour" => "vec4<f32>(lt.sky_hor.xyz * lt.key_dir.w, 0.0)".into(),
        // the sky dome programs (`sky.rs`): colours carry the white level, the exponents ride in `.w`
        "ViewPositionAndSkyScale" => format!("vec4<f32>(lt.eye.xyz, {:?})", crate::sky::DOME_SCALE),
        "KeyLightDirAndXZLength" => "vec4<f32>(-lt.key_dir.xyz, length(lt.key_dir.xz))".into(),
        "TopColourDrk" => "vec4<f32>(lt.sky_top.xyz * lt.key_dir.w, lt.sky_top.w)".into(),
        "HorColourPow" => "vec4<f32>(lt.sky_hor.xyz * lt.key_dir.w, lt.sky_hor.w)".into(),
        "SunColourPow" => "vec4<f32>(lt.sky_sun.xyz * lt.key_dir.w, lt.sky_sun.w)".into(),
        "HorBleedSclPow" => "vec4<f32>(lt.sky_bleed.xyz, 0.0)".into(),
        "g_domeRanges" => "lt.dome_ranges".into(),
        "g_textureScaleAndOffsets" => "lt.cloud_uv".into(),
        "g_scatteringCoefficients" => "lt.sc_coeffs".into(),
        "g_liteColour" => "lt.cloud_lite".into(),
        "g_darkColour" => "lt.cloud_dark".into(),
        "g_layerCloudiness" => "lt.cloud_density".into(),
        "g_layerInvFeather" => "lt.cloud_feather".into(),
        "g_layerAlphas" => "lt.cloud_opacity".into(),
        // per-vehicle fog: (fog colour * amount, 1 - amount), here from the fragment's view depth
        "g_PerVehicleFog" => "per_vehicle_fog(1.0 / frag_pos.w)".into(),
        // skinning matrices: identity rows
        "boneMatrices" => [
            "vec4<f32>(1.0, 0.0, 0.0, 0.0)",
            "vec4<f32>(0.0, 1.0, 0.0, 0.0)",
            "vec4<f32>(0.0, 0.0, 1.0, 0.0)",
            "vec4<f32>(0.0, 0.0, 0.0, 1.0)",
        ][(e % 4) as usize]
            .into(),
        _ => return None,
    })
}

impl Env for RendererEnv {
    fn constant(&mut self, name: &str, element: u32) -> String {
        if let Some(g) = global_constant(name, element) {
            return g;
        }
        let key = (name.to_string(), element);
        let slot = match self.material.iter().position(|k| *k == key) {
            Some(i) => i,
            None => {
                if self.material.len() >= MAX_MATERIAL_CONSTANTS {
                    self.overflow
                        .push(format!("too many material constants ({name}[{element}])"));
                    return "vec4<f32>(0.0)".into();
                }
                self.material.push(key);
                self.material.len() - 1
            }
        };
        if is_colour_constant(name) {
            format!("col_dec_k(mc[{slot}])")
        } else {
            format!("mc[{slot}]")
        }
    }

    fn sample_2d(&mut self, reg: u32, uv: &str) -> String {
        if reg == 14 {
            format!("textureSample(glass_fracture, tsamp, {uv})")
        } else if reg < 7 && self.detail_albedo.contains(&reg) {
            format!("detail_albedo(textureSample(t{reg}, tsamp, {uv}))")
        } else if reg < 7 && self.detail_normal.contains(&reg) {
            format!("detail_normal(textureSample(t{reg}, tsamp, {uv}))")
        } else if reg < 7 && self.colour_samplers.contains(&reg) {
            format!("col_dec_t(textureSample(t{reg}, tsamp, {uv}))")
        } else if reg < 7 {
            format!("textureSample(t{reg}, tsamp, {uv})")
        } else {
            "vec4<f32>(0.5, 0.5, 0.5, 1.0)".into()
        }
    }

    fn sample_cube(&mut self, _reg: u32, dir: &str) -> String {
        format!("cube_env({dir})")
    }

    fn sample_shadow(&mut self, uv: &str, depth: &str) -> String {
        format!("shadow_cmp({uv}, {depth})")
    }

    fn array(&mut self, name: &str, _size: u32) -> Option<String> {
        (name == "g_verletOffsets").then(|| "verlet".to_string())
    }
}

/// Translates one technique from its two assembly listings.
pub fn build(vs_asm: &str, ps_asm: &str) -> Result<TechniqueShader> {
    build_with(vs_asm, ps_asm, &[])
}

/// Like [`build`], but the material constants keep the `mc[]` slots of `base` (another technique of the same effect
/// that shares its meshes' constant buffer) and new ones are added after them.
pub fn build_with(vs_asm: &str, ps_asm: &str, base: &[(String, u32)]) -> Result<TechniqueShader> {
    let vp = Program::parse(vs_asm)?;
    let pp = Program::parse(ps_asm)?;
    let colour_samplers = pp
        .regs
        .iter()
        .filter(|e| e.file == bp_shader::asm::File::Sampler && is_colour_sampler(&e.name))
        .map(|e| e.index)
        .collect();
    let mut env = RendererEnv {
        material: base.to_vec(),
        overflow: vec![],
        colour_samplers,
        detail_albedo: sampler_regs(&pp, "detailMapSampler"),
        detail_normal: sampler_regs(&pp, "NormalDetailTextureSampler"),
    };
    let mut vs = emit::emit_vertex(&vp, &mut env, "tvs")?;
    // vertex colours are baked tints and occlusion (multipliers of the lit colour): decoded like colour textures
    vs.code = vs.code.replace("vin.col = col;", "vin.col = col_dec_v(col);");
    let ps = emit::emit_pixel(&pp, &mut env, "tfs")?;
    for v in &ps.varyings {
        if !vs.varyings.contains(v) {
            bail!(
                "the pixel shader reads varying {} that the vertex shader does not write",
                v.location
            );
        }
    }
    let mut warnings: Vec<String> = vs.warnings.iter().chain(&ps.warnings).cloned().collect();
    warnings.extend(env.overflow);
    if let Some(w) = warnings.iter().find(|w| {
        w.starts_with("unsupported") || w.starts_with("too many") || w.contains("no name")
    }) {
        bail!("{w}");
    }
    Ok(TechniqueShader {
        vs: vs.code,
        ps: ps.code,
        material_constants: env.material,
        warnings,
        push_back: 0.0,
        alpha_test: None,
    })
}

impl TechniqueShader {
    /// See `Scene::set_technique_push_back`.
    pub fn set_push_back(&mut self, metres: f32) {
        self.push_back = metres;
    }

    /// Retail GREATER alpha test, independent of alpha blending (wheel layers use both).
    pub fn set_alpha_test(&mut self, reference: Option<f32>) {
        self.alpha_test = reference;
    }

    /// The complete module for one pipeline variant.
    pub fn module_source(&self, variant: Variant) -> String {
        let post = if let Some(reference) = self.alpha_test {
            format!("if (c.a <= {reference:?}) {{ discard; }}\n    ")
        } else if variant == Variant::Cutout {
            "if (c.a < 0.5) { discard; }\n    ".into()
        } else {
            String::new()
        };
        // A point `d` metres further along its view ray keeps its screen position and gets the depth of view distance
        // w + d. The clip depth is z = A * w + B (lt.vp_zw), so the moved point has z = A * w + B * w / (w + d).
        let push;
        let pos = match variant {
            Variant::Sky => "return vec4<f32>(p.xy, p.w * 0.99999, p.w);",
            _ if self.push_back != 0.0 => {
                push = format!("return vec4<f32>(p.xy, lt.vp_zw.x * p.w + lt.vp_zw.y * p.w / (p.w + {:?}), p.w);", self.push_back);
                &push
            }
            _ => "return p;",
        };
        format!(
            "{FRAME_WGSL}{PROLOGUE}{}\nfn tfs_post(c: vec4<f32>) -> vec4<f32> {{\n    {post}return col_enc(c);\n}}\nfn tvs_pos(p: vec4<f32>) -> vec4<f32> {{\n    {pos}\n}}\n{}\n{}",
            emit::HELPERS,
            self.vs,
            self.ps
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn read(p: &str) -> Option<String> {
        std::fs::read_to_string(p).ok()
    }

    /// The retail sky dome programs translate without warnings and validate as WGSL.
    #[test]
    fn the_sky_dome_programs_translate() {
        let t = build(crate::sky::DOME_VS, crate::sky::DOME_PS).unwrap();
        assert!(t.warnings.is_empty(), "{:?}", t.warnings);
        assert!(
            t.material_constants.is_empty(),
            "the dome has no material constants: {:?}",
            t.material_constants
        );
        let src = t.module_source(Variant::Sky);
        let module = naga::front::wgsl::parse_str(&src)
            .unwrap_or_else(|e| panic!("{}", e.emit_to_string(&src)));
        naga::valid::Validator::new(
            naga::valid::ValidationFlags::all(),
            naga::valid::Capabilities::all(),
        )
        .validate(&module)
        .unwrap();
    }

    /// Every technique in the cache (built by `bp-shaders build`) translates and validates as WGSL, or
    /// is reported as unsupported with a reason. Skips when the cache is absent.
    #[test]
    fn cached_techniques_translate_and_validate() {
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../shader_cache");
        let Ok(rd) = std::fs::read_dir(&dir) else {
            return;
        };
        let (mut ok, mut skipped, mut failures) = (0, 0, Vec::new());
        let mut reasons = std::collections::BTreeMap::<String, usize>::new();
        for e in rd.flatten() {
            let name = e.file_name().to_string_lossy().to_string();
            let Some(stem) = name.strip_suffix(".vs.asm") else {
                continue;
            };
            let (Some(vs), Some(ps)) = (
                read(&e.path().to_string_lossy()),
                read(&dir.join(format!("{stem}.ps.asm")).to_string_lossy()),
            ) else {
                continue;
            };
            match build(&vs, &ps) {
                Err(err) => {
                    skipped += 1;
                    *reasons.entry(format!("{err:#}")).or_default() += 1;
                }
                Ok(t) => {
                    for v in [Variant::Opaque, Variant::Cutout, Variant::Blend] {
                        let src = t.module_source(v);
                        let module = naga::front::wgsl::parse_str(&src);
                        match module {
                            Err(err) => {
                                failures.push(format!("{stem} {v:?}: {}", err.emit_to_string(&src)))
                            }
                            Ok(m) => {
                                let mut val = naga::valid::Validator::new(
                                    naga::valid::ValidationFlags::all(),
                                    naga::valid::Capabilities::all(),
                                );
                                if let Err(err) = val.validate(&m) {
                                    failures.push(format!("{stem} {v:?}: validation: {err:?}"));
                                }
                            }
                        }
                    }
                    ok += 1;
                }
            }
        }
        eprintln!("translated {ok}, unsupported {skipped}: {reasons:#?}");
        let mut kinds = std::collections::BTreeMap::<String, usize>::new();
        for f in &failures {
            *kinds
                .entry(
                    f.split(": ")
                        .skip(1)
                        .collect::<Vec<_>>()
                        .join(": ")
                        .chars()
                        .take(140)
                        .collect(),
                )
                .or_default() += 1;
        }
        eprintln!("failure kinds: {kinds:#?}");
        assert!(
            failures.is_empty(),
            "{} failures, first: {}",
            failures.len(),
            failures.first().cloned().unwrap_or_default()
        );
    }
    #[test]
    fn blended_wheel_shaders_keep_their_alpha_test_and_validate() {
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../shader_cache");
        for (name, reference) in [("Default", 64.0 / 255.0), ("Blurred", 32.0 / 255.0)] {
            let (Ok(vs), Ok(ps)) = (
                std::fs::read_to_string(dir.join(format!("000000007a58e3c4.{name}.vs.asm"))),
                std::fs::read_to_string(dir.join(format!("000000007a58e3c4.{name}.ps.asm"))),
            ) else {
                return;
            }; // Retail shader fixtures are optional, as in the cache-wide test.
            let mut shader = build(&vs, &ps).unwrap();
            shader.set_alpha_test(Some(reference));
            let src = shader.module_source(Variant::Blend);
            assert!(src.contains(&format!("if (c.a <= {reference:?}) {{ discard; }}")));
            let module = naga::front::wgsl::parse_str(&src).unwrap();
            naga::valid::Validator::new(
                naga::valid::ValidationFlags::all(),
                naga::valid::Capabilities::all(),
            )
            .validate(&module)
            .unwrap();
        }
    }
}
