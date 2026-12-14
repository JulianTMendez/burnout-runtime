//! Reads the effect source embedded in a retail technique resource and drives `fxc` to compile it to
//! shader-model-3 assembly listings (the form [`crate::asm`] parses).

use crate::asm::Stage;
use anyhow::{bail, Context, Result};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::path::Path;
use std::process::Command;

/// One `technique Name { pass { ... VertexShader = compile vs_3_0 VS(); PixelShader = ... } }` block.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct TechniqueDecl {
    pub name: String,
    pub vs: String,
    pub ps: String,
    /// Render states of the pass, as written (`AlphaFunc` -> `GREATER`, `AlphaRef` -> `0`, ...).
    pub states: BTreeMap<String, String>,
}

/// What `bp-shaders build` writes per technique resource (`<id>.json`).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Manifest {
    pub id: u64,
    pub techniques: Vec<TechniqueDecl>,
    /// Initialisers written in the source (`float SpecularPower ... = 12.0;`).
    pub defaults: BTreeMap<String, [f32; 4]>,
    /// The 2D samplers declared `scope = "material"`, in declaration order, as (name, register). A material's
    /// k-th texture state binds to the k-th of these.
    #[serde(default)]
    pub samplers: Vec<(String, u32)>,
}

/// The effect source inside a technique resource's main block: the text from the preprocessor banner to the end.
pub fn extract_source(block0: &[u8]) -> Option<String> {
    let marker = b"// These defines were added";
    let at = block0.windows(marker.len()).position(|w| w == marker)?;
    let end = block0.iter().rposition(|&b| b != 0)? + 1;
    Some(block0[at..end].iter().map(|&b| b as char).collect())
}

fn strip_comments(src: &str) -> String {
    let mut out = String::with_capacity(src.len());
    for line in src.lines() {
        match line.find("//") {
            Some(i) => out.push_str(&line[..i]),
            None => out.push_str(line),
        }
        out.push('\n');
    }
    out
}

fn matching_brace(s: &str, open: usize) -> Option<usize> {
    let mut depth = 0i32;
    for (i, c) in s[open..].char_indices() {
        match c {
            '{' => depth += 1,
            '}' => {
                depth -= 1;
                if depth == 0 {
                    return Some(open + i);
                }
            }
            _ => {}
        }
    }
    None
}

pub fn parse_techniques(src: &str) -> Vec<TechniqueDecl> {
    let text = strip_comments(src);
    let mut out = Vec::new();
    let mut from = 0;
    while let Some(i) = text[from..].find("technique ") {
        let at = from + i;
        // `technique` must start a line (not appear inside another word)
        let line_start = text[..at].rfind('\n').map_or(0, |n| n + 1);
        from = at + "technique ".len();
        if !text[line_start..at].trim().is_empty() {
            continue;
        }
        let name: String = text[from..].trim_start().chars().take_while(|c| c.is_alphanumeric() || *c == '_').collect();
        let Some(open) = text[from..].find('{').map(|o| from + o) else { break };
        let Some(close) = matching_brace(&text, open) else { break };
        let block = &text[open..close];
        let mut decl = TechniqueDecl { name, ..Default::default() };
        let entry_of = |key: &str| -> Option<String> {
            let k = block.find(key)?;
            let after = &block[k..];
            let c = after.find("compile")?;
            let rest = after[c + "compile".len()..].trim_start();
            let rest = rest.split_once(char::is_whitespace)?.1.trim_start(); // skip the profile
            Some(rest.chars().take_while(|c| c.is_alphanumeric() || *c == '_').collect())
        };
        decl.vs = entry_of("VertexShader").unwrap_or_default();
        decl.ps = entry_of("PixelShader").unwrap_or_default();
        let mut in_if = 0;
        for line in block.lines() {
            let l = line.trim();
            if l.starts_with("#if") {
                in_if += 1;
            } else if l.starts_with("#endif") {
                in_if -= 1;
            } else if in_if == 0 && l.contains('=') && !l.contains("compile") {
                if let Some((k, v)) = l.trim_end_matches(';').split_once('=') {
                    decl.states.insert(k.trim().to_string(), v.trim().to_string());
                }
            }
        }
        if !decl.vs.is_empty() && !decl.ps.is_empty() {
            out.push(decl);
        }
        from = close;
    }
    out
}

fn parse_value(v: &str) -> Option<[f32; 4]> {
    let t = v.trim().trim_start_matches('{').trim_end_matches('}');
    let nums: Vec<f32> = t.split(',').filter_map(|s| s.trim().trim_end_matches(['f', 'F']).parse().ok()).collect();
    if nums.is_empty() {
        return None;
    }
    let mut r = [0.0; 4];
    for (i, n) in nums.iter().take(4).enumerate() {
        r[i] = *n;
    }
    Some(r)
}

/// Global initialisers: `float4 name < annotations > = {1.0f, ...};` and `float name < ... > = 12.0;`.
pub fn parse_defaults(src: &str) -> BTreeMap<String, [f32; 4]> {
    let text = strip_comments(src);
    let mut out = BTreeMap::new();
    for ty in ["float4", "float3", "float2", "float"] {
        let mut from = 0;
        while let Some(i) = text[from..].find(ty) {
            let at = from + i;
            from = at + ty.len();
            let line_start = text[..at].rfind('\n').map_or(0, |n| n + 1);
            if !text[line_start..at].trim().is_empty() {
                continue;
            }
            let rest = &text[from..];
            if !rest.starts_with(char::is_whitespace) {
                continue;
            }
            let rest = rest.trim_start();
            let name: String = rest.chars().take_while(|c| c.is_alphanumeric() || *c == '_').collect();
            if name.is_empty() {
                continue;
            }
            let mut tail = rest[name.len()..].trim_start();
            if let Some(t) = tail.strip_prefix('<') {
                // skip the annotation block (it may contain `;`)
                let Some(end) = t.find('>') else { continue };
                tail = t[end + 1..].trim_start();
            }
            if let Some(v) = tail.strip_prefix('=') {
                let Some(end) = v.find(';') else { continue };
                // only plain value initialisers, not `= compile ...` or expressions
                if let Some(val) = parse_value(&v[..end]) {
                    out.insert(name, val);
                }
            }
        }
    }
    out
}

/// The material-scoped 2D samplers in declaration order: `sampler2D Name : register(sN) < ... scope = "material" ... >`.
pub fn parse_material_samplers(src: &str) -> Vec<(String, u32)> {
    let text = strip_comments(src);
    let mut out = Vec::new();
    let mut from = 0;
    while let Some(i) = text[from..].find("sampler") {
        let at = from + i;
        from = at + "sampler".len();
        let line_start = text[..at].rfind('\n').map_or(0, |n| n + 1);
        if !text[line_start..at].trim().is_empty() {
            continue;
        }
        // `sampler2D` and plain `sampler` (not `samplerCUBE`)
        let word: String = text[at..].chars().take_while(|c| c.is_alphanumeric()).collect();
        if word != "sampler" && word != "sampler2D" {
            continue;
        }
        let rest = text[at + word.len()..].trim_start();
        let name: String = rest.chars().take_while(|c| c.is_alphanumeric() || *c == '_').collect();
        // a declaration continues with `: register(sN)`; a function parameter (`sampler2D s,`) does not
        if name.is_empty() || !rest[name.len()..].trim_start().starts_with(':') {
            continue;
        }
        let Some(reg_at) = rest.find("register(s") else { continue };
        let digits: String = rest[reg_at + "register(s".len()..].chars().take_while(|c| c.is_ascii_digit()).collect();
        let Ok(reg) = digits.parse::<u32>() else { continue };
        // the annotation block follows the register
        let after = &rest[reg_at..];
        let (Some(lt), Some(gt)) = (after.find('<'), after.find('>')) else { continue };
        if lt < gt && after[lt..gt].contains("\"material\"") {
            out.push((name, reg));
        }
    }
    out
}

/// Runs `fxc` on `src_file` for one entry point and writes the assembly listing to `out_asm`.
pub fn compile(fxc: &Path, src_file: &Path, entry: &str, stage: Stage, defines: &[&str], out_asm: &Path) -> Result<()> {
    let profile = if stage == Stage::Vertex { "vs_3_0" } else { "ps_3_0" };
    let mut cmd = Command::new(fxc);
    cmd.args(["/nologo", "/T", profile, "/E", entry, "/Zpr", "/O2"]);
    for d in defines {
        cmd.arg(format!("/D{d}"));
    }
    cmd.arg("/Fc").arg(out_asm).arg(src_file);
    let out = cmd.output().with_context(|| format!("run {}", fxc.display()))?;
    if !out.status.success() {
        bail!("fxc {profile} {entry}: {}{}", String::from_utf8_lossy(&out.stdout), String::from_utf8_lossy(&out.stderr));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    const SRC: &str = "// These defines were added by the ShaderPreProcessor\n#define PREPROCESSOR_DEFINE_TRUE\nfloat4 materialDiffuse\n<\n string scope = \"material\";\n    string UIWidget = \"rgba\";\n> = {1.0f, 0.5f, 1.0f, 1.0f};\nfloat SpecularPower\n<\n float UIMin = 1.0;\n> = 12.0;\nfloat3 KeyLightColour\n<\n string scope = \"global\";\n>;\ntechnique Default\n<\n>\n{\n    pass p0\n    {\n  AlphaRef = 0;\n  AlphaFunc = GREATER;\n  AlphaTestEnable = True;\n#if !defined(X)\n  AlphaToMaskEnable = True;\n#endif\n  VertexShader = compile vs_3_0 VS_Main();\n  PixelShader  = compile ps_3_0 PS_Main();\n    }\n}\ntechnique ZOnly\n{\n pass p0 {\n VertexShader = compile vs_3_0 VS_Z();\n PixelShader = compile ps_3_0 PS_Z();\n }\n}\n";

    #[test]
    fn extracts_techniques_and_states() {
        let t = parse_techniques(SRC);
        assert_eq!(t.len(), 2);
        assert_eq!((t[0].name.as_str(), t[0].vs.as_str(), t[0].ps.as_str()), ("Default", "VS_Main", "PS_Main"));
        assert_eq!(t[0].states.get("AlphaFunc").map(String::as_str), Some("GREATER"));
        assert_eq!(t[0].states.get("AlphaRef").map(String::as_str), Some("0"));
        assert!(!t[0].states.contains_key("AlphaToMaskEnable"), "states inside #if are skipped");
        assert_eq!(t[1].vs, "VS_Z");
    }

    #[test]
    fn reads_material_samplers_in_declaration_order() {
        let src = "sampler2D AoMapTextureSampler : register(s3)\n<\n string scope = \"material\";\n> = sampler_state { };\nsampler2D DiffuseTextureSampler : register(s0) \n<\n string scope = \"material\";\n>;\nsampler2D shadowMapSamplerHighDetail : register(s15)\n<\n string scope = \"persistent\";\n>;\n";
        assert_eq!(parse_material_samplers(src), vec![("AoMapTextureSampler".to_string(), 3), ("DiffuseTextureSampler".to_string(), 0)]);
    }

    #[test]
    fn reads_initialisers() {
        let d = parse_defaults(SRC);
        assert_eq!(d.get("materialDiffuse"), Some(&[1.0, 0.5, 1.0, 1.0]));
        assert_eq!(d.get("SpecularPower"), Some(&[12.0, 0.0, 0.0, 0.0]));
        assert!(!d.contains_key("KeyLightColour"));
    }

    #[test]
    fn finds_the_source_in_a_resource_block() {
        let mut b = b"binary\0header\0".to_vec();
        b.extend_from_slice(SRC.as_bytes());
        b.extend_from_slice(&[0, 0]);
        let s = extract_source(&b).unwrap();
        assert!(s.starts_with("// These defines"));
        assert!(s.ends_with("}\n"));
    }
}
