//! What the retail shader techniques do, read from the effect source each technique resource
//! (`SHADERS.BNDL`, type 0x32) carries as text. Used to decide, per mesh, which lighting terms its
//! technique has.

use anyhow::{Context, Result};
use bundle::Bundle;
use std::collections::HashMap;
use std::path::Path;

const TYPE_TECHNIQUE: u32 = 0x32;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Technique {
    /// Register of `SpecularTextureSampler` when the pixel shader has the Default family's specular
    /// term (reflection vector against the key light, texture `.g`).
    pub specular_sampler: Option<u32>,
    /// The Default family: `lerp(colour, FogColourPlusWhiteLevel, fog)` with the three-cascade shadow factor.
    pub default_family: bool,
}

/// Parses one technique's effect source (NUL-separated text pieces).
pub fn parse(source: &str) -> Technique {
    let default_family =
        source.contains("lerp( lFinalColour") && source.contains("CALC_SHADOW_FACTOR_3");
    let specular_sampler = if default_family
        && source.contains("lSpecularColour")
        && source.contains("ReflectionVectorAndFog")
    {
        source
            .find("sampler2D SpecularTextureSampler")
            .and_then(|at| {
                let rest = &source[at..];
                let reg = rest.find("register(s")? + "register(s".len();
                let digits: String = rest[reg..]
                    .chars()
                    .take_while(|c| c.is_ascii_digit())
                    .collect();
                digits.parse().ok()
            })
    } else {
        None
    };
    Technique {
        specular_sampler,
        default_family,
    }
}

/// Technique resource id -> what it does, for every technique in `<root>/SHADERS.BNDL`.
pub fn load(root: &Path) -> Result<HashMap<u64, Technique>> {
    let path = root.join("SHADERS.BNDL");
    let data = std::fs::read(&path).with_context(|| format!("read {}", path.display()))?;
    let b = Bundle::parse(&data).map_err(|e| anyhow::anyhow!("{}: {e}", path.display()))?;
    let mut out = HashMap::new();
    for e in b.entries.iter().filter(|e| e.type_id == TYPE_TECHNIQUE) {
        let block = b.block(e, 0).map_err(|e| anyhow::anyhow!("{e}"))?;
        let text: String = block
            .iter()
            .map(|&c| if c == 0 { '\n' } else { c as char })
            .collect();
        out.insert(e.id, parse(&text));
    }
    Ok(out)
}

// ---------------------------------------------------------------- translated techniques

static CACHE_DIR: std::sync::OnceLock<std::path::PathBuf> = std::sync::OnceLock::new();
static FAILED: std::sync::Mutex<Vec<u64>> = std::sync::Mutex::new(Vec::new());

/// Where `bp-shaders build` wrote the technique listings; without a directory every mesh uses the built-in lighting.
pub fn set_cache(dir: &Path) {
    if dir.is_dir() {
        let _ = CACHE_DIR.set(dir.to_path_buf());
    } else {
        tracing::warn!(
            "shader cache {} not found (run `bp-shaders build`); using the built-in lighting",
            dir.display()
        );
    }
}

/// A technique the scene can draw with.
#[derive(Clone, Debug)]
pub struct Drawable {
    pub id: u64,
    /// The technique's pass enables alpha blending (glass, decals).
    pub alpha_blend: bool,
    pub alpha_test: Option<f32>,
    pub depth_write: bool,
    /// Sampler register of each of the material's texture states, in state order.
    pub registers: Vec<u32>,
    /// The effect also has a `Damaged` technique (crumple and scratch shading driven by `g_verletOffsets`).
    pub has_damaged: bool,
}

static KNOWN: std::sync::Mutex<Vec<Drawable>> = std::sync::Mutex::new(Vec::new());

/// Registers technique `id` with the scene (translating it on first use). Returns it when the scene
/// can draw with it.
pub fn ensure(scene: &mut renderer::scene::Scene, id: Option<u64>) -> Option<Drawable> {
    ensure_as(scene, id?, "Default", 0)
}

/// Technique ids of the spinning-wheel shader carry this bit (the effect's own id with it set).
pub const BLURRED_BIT: u64 = 1 << 62;

/// The effect's `Blurred` technique, which retail draws a wheel with above 30 rad/s (`RenderRaceCar`); registered under
/// `id | BLURRED_BIT`.
pub fn ensure_blurred(scene: &mut renderer::scene::Scene, id: Option<u64>) -> Option<Drawable> {
    ensure_as(scene, id?, "Blurred", BLURRED_BIT)
}

/// The original glass crack shader; CPU-skinned glass binds zero verlet offsets.
pub fn ensure_glass(scene: &mut renderer::scene::Scene, id: Option<u64>) -> Option<Drawable> {
    ensure_as(scene, id?, "Damaged", 1 << 61)
}

fn ensure_as(
    scene: &mut renderer::scene::Scene,
    effect: u64,
    want: &str,
    bit: u64,
) -> Option<Drawable> {
    let id = effect | bit;
    if scene.has_technique(id) {
        return KNOWN.lock().ok()?.iter().find(|d| d.id == id).cloned();
    }
    let dir = CACHE_DIR.get()?;
    if FAILED.lock().ok()?.contains(&id) {
        return None;
    }
    let result = (|| -> Result<(bool, Vec<u32>, bool, Option<f32>, bool)> {
        let manifest: bp_shader::source::Manifest = serde_json::from_str(
            &std::fs::read_to_string(bp_shader::manifest_path(dir, effect))?,
        )?;
        // the undamaged colour technique ("Default"), else the first that is not a depth-only pass
        let named = manifest.techniques.iter().find(|t| t.name == want);
        let t = if bit != 0 {
            named
        } else {
            named.or_else(|| {
                manifest
                    .techniques
                    .iter()
                    .find(|t| !t.name.starts_with("ZOnly"))
            })
        }
        .context("no colour technique")?;
        let alpha_blend = t
            .states
            .get("AlphaBlendEnable")
            .is_some_and(|v| v.eq_ignore_ascii_case("true"));
        let vs = std::fs::read_to_string(bp_shader::asm_path(
            dir,
            effect,
            &t.name,
            bp_shader::asm::Stage::Vertex,
        ))?;
        let ps = std::fs::read_to_string(bp_shader::asm_path(
            dir,
            effect,
            &t.name,
            bp_shader::asm::Stage::Pixel,
        ))?;
        let shader = renderer::technique::build(&vs, &ps)?;
        for w in &shader.warnings {
            tracing::debug!("technique {id:#x}: {w}");
        }
        let registers = manifest.samplers.iter().map(|(_, r)| *r).collect();
        let base = shader.material_constants.clone();
        scene.register_technique(id, shader, manifest.defaults);
        // the damaged variant, when the effect has one and it translates
        let mut has_damaged = false;
        if bit == 0 && manifest.techniques.iter().any(|t| t.name == "Damaged") {
            let load =
                |stage| std::fs::read_to_string(bp_shader::asm_path(dir, effect, "Damaged", stage));
            match (
                load(bp_shader::asm::Stage::Vertex),
                load(bp_shader::asm::Stage::Pixel),
            ) {
                (Ok(vs), Ok(ps)) => match renderer::technique::build_with(&vs, &ps, &base) {
                    Ok(shader) => has_damaged = scene.register_damaged_technique(id, shader),
                    Err(e) => {
                        tracing::debug!("technique {id:#x}: Damaged variant unavailable: {e:#}")
                    }
                },
                _ => tracing::debug!("technique {id:#x}: Damaged variant has no listings"),
            }
        }
        let (alpha_test, depth_write) = wheel_pass_states(&t.states);
        Ok((alpha_blend, registers, has_damaged, alpha_test, depth_write))
    })();
    match result {
        Ok((alpha_blend, registers, has_damaged, alpha_test, depth_write)) => {
            let d = Drawable {
                id,
                alpha_blend,
                registers,
                has_damaged,
                alpha_test,
                depth_write,
            };
            if let Ok(mut k) = KNOWN.lock() {
                k.push(d.clone());
            }
            Some(d)
        }
        Err(e) => {
            tracing::warn!("technique {id:#x} unavailable: {e:#}");
            if let Ok(mut f) = FAILED.lock() {
                f.push(id);
            }
            None
        }
    }
}

fn wheel_pass_states(states: &std::collections::BTreeMap<String, String>) -> (Option<f32>, bool) {
    let enabled = |name: &str| {
        states
            .get(name)
            .is_some_and(|s| s.eq_ignore_ascii_case("true"))
    };
    let alpha_test = (enabled("AlphaTestEnable")
        && states
            .get("AlphaFunc")
            .is_some_and(|s| s.eq_ignore_ascii_case("greater")))
    .then(|| {
        states
            .get("AlphaRef")?
            .parse::<u8>()
            .ok()
            .map(|n| n as f32 / 255.0)
    })
    .flatten();
    // D3D9's default is TRUE. Blending does not implicitly disable depth writes.
    let depth_write = states
        .get("ZWriteEnable")
        .is_none_or(|s| s.eq_ignore_ascii_case("true"));
    (alpha_test, depth_write)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_the_specular_sampler_register() {
        let src = "float lShadowModulation = CALC_SHADOW_FACTOR_3( x );\nlFinalColour = lerp( lFinalColour.rgb, fog );\n\
                   float3 lSpecularColour = a;\nfloat4 ReflectionVectorAndFog : TEXCOORD1;\n\
                   sampler2D SpecularTextureSampler : register(s1) \n<";
        assert_eq!(
            parse(src),
            Technique {
                specular_sampler: Some(1),
                default_family: true
            }
        );
        assert_eq!(parse("nothing here"), Technique::default());
    }

    /// Against the retail install, when present: Specular_1Bit_Singlesided (0x019EA5B8) has a specular sampler at s1.
    #[test]
    fn retail_specular_technique_is_recognised() {
        let root = Path::new("D:/Games/Burnout Paradise");
        if !root.join("SHADERS.BNDL").exists() {
            return;
        }
        let t = load(root).unwrap();
        assert_eq!(
            t.get(&0x019E_A5B8),
            Some(&Technique {
                specular_sampler: Some(1),
                default_family: true
            })
        );
        assert!(t.values().filter(|x| x.default_family).count() > 40);
    }
    #[test]
    fn wheel_alpha_coverage_and_depth_states_match_the_retail_passes() {
        let states = |reference: &str| {
            std::collections::BTreeMap::from([
                ("AlphaTestEnable".into(), "True".into()),
                ("AlphaFunc".into(), "GREATER".into()),
                ("AlphaRef".into(), reference.into()),
                ("AlphaBlendEnable".into(), "True".into()),
            ])
        };
        assert_eq!(wheel_pass_states(&states("32")), (Some(32.0 / 255.0), true));
        assert_eq!(wheel_pass_states(&states("64")), (Some(64.0 / 255.0), true));
        let mut disabled = states("32");
        disabled.insert("ZWriteEnable".into(), "False".into());
        assert_eq!(wheel_pass_states(&disabled).1, false);
        assert_eq!(wheel_pass_states(&Default::default()), (None, true));
    }
}
