//! Parser for the Direct3D 9 shader-model 3 assembly listing `fxc /Fc` writes: the header comment
//! (parameters and the register table) followed by the instruction stream.

use anyhow::{bail, Context, Result};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stage {
    Vertex,
    Pixel,
}

/// Register files that appear in the listings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum File {
    /// Temporary `r#`.
    Temp,
    /// Input `v#` (vertex attribute or interpolated value).
    Input,
    /// Float constant `c#`.
    Const,
    /// Output `o#`, `oC#`, `oPos`, `oDepth`.
    Output,
    /// Sampler `s#`.
    Sampler,
    /// Integer constant `i#` (loop counts).
    IntConst,
    /// Address register `a0`.
    Addr,
    /// Pixel shader `vFace` / `vPos`.
    Misc,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reg {
    pub file: File,
    pub index: u32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Src {
    pub reg: Reg,
    /// `Some(component)` for relative addressing `c4[a0.x]`: the address register component.
    pub rel: Option<u8>,
    pub swz: [u8; 4],
    pub neg: bool,
    pub abs: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Dst {
    pub reg: Reg,
    pub mask: [bool; 4],
}

#[derive(Clone, Debug, PartialEq)]
pub struct Inst {
    pub op: String,
    pub sat: bool,
    pub dst: Option<Dst>,
    pub srcs: Vec<Src>,
}

/// `dcl_texcoord1 o2.xy` and friends.
#[derive(Clone, Debug, PartialEq)]
pub struct Dcl {
    /// "position", "normal", "texcoord", "color", "blendindices", "tangent", "2d", "cube" ...
    pub usage: String,
    pub usage_index: u32,
    pub reg: Reg,
    pub mask: [bool; 4],
}

/// One row of the register table: a named constant or sampler and the registers it occupies.
#[derive(Clone, Debug, PartialEq)]
pub struct RegEntry {
    pub name: String,
    pub file: File,
    pub index: u32,
    pub size: u32,
}

/// One declared parameter from the header: `float4 FogColourPlusWhiteLevel;`, `sampler2D s;`,
/// `row_major float4x4 world;`, `... ShadowMap_WorldToLight[3];`.
#[derive(Clone, Debug, PartialEq)]
pub struct Param {
    pub ty: String,
    pub name: String,
}

#[derive(Clone, Debug)]
pub struct Program {
    pub stage: Stage,
    pub params: Vec<Param>,
    pub regs: Vec<RegEntry>,
    /// `def c#, x, y, z, w` literal constants.
    pub defs: Vec<(u32, [f32; 4])>,
    /// `defi i#, count, start, step, 0` integer constants.
    pub idefs: Vec<(u32, [i32; 4])>,
    pub dcls: Vec<Dcl>,
    pub insts: Vec<Inst>,
}

impl Program {
    /// The named constant or sampler occupying register `index` of `file`, with the element index inside it.
    pub fn entry_at(&self, file: File, index: u32) -> Option<(&RegEntry, u32)> {
        self.regs.iter().find(|e| e.file == file && index >= e.index && index < e.index + e.size.max(1)).map(|e| (e, index - e.index))
    }
}

fn parse_swizzle(s: &str) -> Result<[u8; 4]> {
    let comp = |c: char| -> Result<u8> {
        Ok(match c {
            'x' | 'r' => 0,
            'y' | 'g' => 1,
            'z' | 'b' => 2,
            'w' | 'a' => 3,
            _ => bail!("bad swizzle component {c:?}"),
        })
    };
    let v: Vec<u8> = s.chars().map(comp).collect::<Result<_>>()?;
    Ok(match v.len() {
        1 => [v[0]; 4],
        2 => [v[0], v[1], v[1], v[1]],
        3 => [v[0], v[1], v[2], v[2]],
        4 => [v[0], v[1], v[2], v[3]],
        _ => bail!("bad swizzle {s:?}"),
    })
}

fn parse_mask(s: &str) -> Result<[bool; 4]> {
    let mut m = [false; 4];
    for c in s.chars() {
        let i = match c {
            'x' | 'r' => 0,
            'y' | 'g' => 1,
            'z' | 'b' => 2,
            'w' | 'a' => 3,
            _ => bail!("bad write mask {s:?}"),
        };
        m[i] = true;
    }
    Ok(m)
}

/// Parses a bare register name such as `r3`, `v0`, `c12`, `oC0`, `oPos`, `s15`, `a0`, `vFace`.
fn parse_reg(name: &str, stage: Stage) -> Result<Reg> {
    let num = |s: &str| s.parse::<u32>().with_context(|| format!("register {name:?}"));
    Ok(match name {
        "oPos" => Reg { file: File::Output, index: 0 },
        "oDepth" => Reg { file: File::Output, index: 100 },
        "vFace" => Reg { file: File::Misc, index: 0 },
        "vPos" => Reg { file: File::Misc, index: 1 },
        "a0" => Reg { file: File::Addr, index: 0 },
        _ if name.starts_with("oC") => Reg { file: File::Output, index: 200 + num(&name[2..])? },
        _ if name.starts_with('o') && stage == Stage::Vertex => Reg { file: File::Output, index: num(&name[1..])? },
        _ if name.starts_with('r') => Reg { file: File::Temp, index: num(&name[1..])? },
        _ if name.starts_with('v') => Reg { file: File::Input, index: num(&name[1..])? },
        _ if name.starts_with('c') => Reg { file: File::Const, index: num(&name[1..])? },
        _ if name.starts_with('s') => Reg { file: File::Sampler, index: num(&name[1..])? },
        _ if name.starts_with('i') => Reg { file: File::IntConst, index: num(&name[1..])? },
        _ => bail!("unknown register {name:?}"),
    })
}

/// Splits `name.swz` into the register name and the suffix (empty when absent).
fn split_suffix(s: &str) -> (&str, &str) {
    match s.rfind('.') {
        Some(i) => (&s[..i], &s[i + 1..]),
        None => (s, ""),
    }
}

fn parse_src(text: &str, stage: Stage) -> Result<Src> {
    let mut t = text.trim();
    let mut neg = false;
    let mut abs = false;
    if let Some(r) = t.strip_prefix('-') {
        neg = true;
        t = r.trim();
    }
    if let Some(inner) = t.strip_prefix("abs(").and_then(|r| r.strip_suffix(')')) {
        abs = true;
        t = inner.trim();
    }
    // relative addressing: c4[a0.x]  (swizzle after the bracket)
    let (base, rel, rest) = if let Some(open) = t.find('[') {
        let close = t.find(']').context("unterminated '['")?;
        let idx = &t[open + 1..close];
        let comp = idx.strip_prefix("a0.").context("only a0 relative addressing is supported")?;
        let rel = parse_swizzle(comp)?[0];
        (&t[..open], Some(rel), &t[close + 1..])
    } else {
        let (b, sfx) = split_suffix(t);
        (b, None, if sfx.is_empty() { "" } else { &t[b.len()..] })
    };
    let swz_text = rest.strip_prefix('.').unwrap_or("");
    let reg = parse_reg(base, stage)?;
    let swz = if swz_text.is_empty() { [0, 1, 2, 3] } else { parse_swizzle(swz_text)? };
    Ok(Src { reg, rel, swz, neg, abs })
}

fn parse_dst(text: &str, stage: Stage) -> Result<Dst> {
    let (base, mask) = split_suffix(text.trim());
    let reg = parse_reg(base, stage)?;
    let mask = if mask.is_empty() { [true; 4] } else { parse_mask(mask)? };
    Ok(Dst { reg, mask })
}

/// Splits an operand list at top-level commas (commas inside brackets do not occur, but be safe).
fn split_operands(s: &str) -> Vec<&str> {
    let mut out = Vec::new();
    let (mut depth, mut start) = (0i32, 0usize);
    for (i, c) in s.char_indices() {
        match c {
            '[' | '(' => depth += 1,
            ']' | ')' => depth -= 1,
            ',' if depth == 0 => {
                out.push(s[start..i].trim());
                start = i + 1;
            }
            _ => {}
        }
    }
    let last = s[start..].trim();
    if !last.is_empty() {
        out.push(last);
    }
    out
}

fn parse_file(f: char) -> Option<File> {
    match f {
        'c' => Some(File::Const),
        's' => Some(File::Sampler),
        _ => None,
    }
}

impl Program {
    pub fn parse(text: &str) -> Result<Program> {
        let mut params = Vec::new();
        let mut regs = Vec::new();
        let mut defs = Vec::new();
        let mut idefs = Vec::new();
        let mut dcls = Vec::new();
        let mut insts = Vec::new();
        let mut stage = None;
        let mut section = 0; // 1 = parameters, 2 = registers
        for (n, raw) in text.lines().enumerate() {
            let line = raw.trim();
            let at = || format!("line {}: {line:?}", n + 1);
            if let Some(c) = line.strip_prefix("//") {
                let c = c.trim();
                match c {
                    "Parameters:" => section = 1,
                    "Registers:" => section = 2,
                    _ if section == 1 && c.ends_with(';') => {
                        let decl = c.trim_end_matches(';').trim();
                        let decl = decl.strip_prefix("row_major ").or_else(|| decl.strip_prefix("column_major ")).unwrap_or(decl);
                        if let Some((ty, name)) = decl.split_once(' ') {
                            let name = name.split('[').next().unwrap_or(name).trim();
                            params.push(Param { ty: ty.to_string(), name: name.to_string() });
                        }
                    }
                    _ if section == 2 => {
                        let f: Vec<&str> = c.split_whitespace().collect();
                        if f.len() == 3 && f[1].len() > 1 {
                            let (file, idx, size) = (f[1].chars().next().and_then(parse_file), f[1][1..].parse::<u32>(), f[2].parse::<u32>());
                            if let (Some(file), Ok(index), Ok(size)) = (file, idx, size) {
                                regs.push(RegEntry { name: f[0].to_string(), file, index, size });
                            }
                        }
                    }
                    _ => {}
                }
                continue;
            }
            if line.is_empty() {
                continue;
            }
            if line == "vs_3_0" || line == "ps_3_0" {
                stage = Some(if line == "vs_3_0" { Stage::Vertex } else { Stage::Pixel });
                continue;
            }
            let stage = stage.with_context(|| format!("instruction before the version line ({})", at()))?;
            let (head, rest) = line.split_once(char::is_whitespace).map_or((line, ""), |(a, b)| (a, b.trim()));
            if head == "def" {
                let ops = split_operands(rest);
                if ops.len() != 5 {
                    bail!("bad def ({})", at());
                }
                let reg = parse_reg(ops[0], stage)?;
                let v: Vec<f32> = ops[1..].iter().map(|s| s.parse::<f32>().with_context(at)).collect::<Result<_>>()?;
                defs.push((reg.index, [v[0], v[1], v[2], v[3]]));
                continue;
            }
            if head == "defi" {
                let ops = split_operands(rest);
                if ops.len() != 5 {
                    bail!("bad defi ({})", at());
                }
                let reg = parse_reg(ops[0], stage)?;
                let v: Vec<i32> = ops[1..].iter().map(|s| s.parse::<i32>().with_context(at)).collect::<Result<_>>()?;
                idefs.push((reg.index, [v[0], v[1], v[2], v[3]]));
                continue;
            }
            if head == "dcl" {
                // `dcl vFace`, `dcl vPos.xy`
                let reg = parse_reg(split_suffix(rest).0, stage).with_context(at)?;
                dcls.push(Dcl { usage: "misc".into(), usage_index: 0, reg, mask: [true; 4] });
                continue;
            }
            if let Some(usage) = head.strip_prefix("dcl_") {
                let ops = split_operands(rest);
                let (reg_text, mask) = split_suffix(ops[0]);
                let reg = parse_reg(reg_text, stage).with_context(at)?;
                let mask = if mask.is_empty() { [true; 4] } else { parse_mask(mask)? };
                // `texcoord1` -> (texcoord, 1); sampler kinds such as `2d` have no index
                let digits = if usage.starts_with(|c: char| c.is_ascii_digit()) { "" } else { usage.trim_start_matches(|c: char| !c.is_ascii_digit()) };
                let name = &usage[..usage.len() - digits.len()];
                dcls.push(Dcl { usage: name.to_string(), usage_index: digits.parse().unwrap_or(0), reg, mask });
                continue;
            }
            let mut op = head.to_string();
            let mut sat = false;
            for m in ["_sat", "_pp", "_centroid"] {
                if let Some(p) = op.find(m) {
                    sat |= m == "_sat";
                    op.replace_range(p..p + m.len(), "");
                }
            }
            let ops = split_operands(rest);
            let has_dst = !matches!(op.as_str(), "texkill" | "endif" | "else" | "endrep" | "rep" | "ret" | "endloop") && !op.starts_with("if");
            let (dst, srcs) = if has_dst && !ops.is_empty() {
                (Some(parse_dst(ops[0], stage).with_context(at)?), ops[1..].iter().map(|s| parse_src(s, stage)).collect::<Result<Vec<_>>>().with_context(at)?)
            } else {
                (None, ops.iter().map(|s| parse_src(s, stage)).collect::<Result<Vec<_>>>().with_context(at)?)
            };
            insts.push(Inst { op, sat, dst, srcs });
        }
        let stage = stage.context("no ps_3_0 / vs_3_0 line")?;
        Ok(Program { stage, params, regs, defs, idefs, dcls, insts })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SAMPLE: &str = "//\n// Parameters:\n//\n//   sampler2D DiffuseTextureSampler;\n//   float3 KeyLightColour;\n//   row_major float4x4 ShadowMap_WorldToLight[3];\n//\n//\n// Registers:\n//\n//   Name                   Reg   Size\n//   ---------------------- ----- ----\n//   ShadowMap_WorldToLight c0      12\n//   DiffuseTextureSampler  s0       1\n//\n\n    ps_3_0\n    def c9, 1, -0.25, 20, 0\n    dcl_texcoord v0.xy\n    dcl_texcoord1 v1\n    dcl_2d s0\n    nrm r0.xyz, v1\n    dp3_sat r0.x, r0, -c3\n    mad r0.xyz, v0.x, c4[a0.y], -r1.wzyx\n    texld r2, v0, s0\n    texkill r1\n    mov oC0.w, r2.w\n";

    #[test]
    fn parses_header_declarations_and_instructions() {
        let p = Program::parse(SAMPLE).unwrap();
        assert_eq!(p.stage, Stage::Pixel);
        assert_eq!(p.params.len(), 3);
        assert_eq!(p.params[2].name, "ShadowMap_WorldToLight");
        assert_eq!(p.regs.len(), 2);
        assert_eq!(p.entry_at(File::Const, 5).unwrap().0.name, "ShadowMap_WorldToLight");
        assert_eq!(p.entry_at(File::Const, 5).unwrap().1, 5);
        assert_eq!(p.defs, vec![(9, [1.0, -0.25, 20.0, 0.0])]);
        assert_eq!(p.dcls.len(), 3);
        assert_eq!(p.dcls[1].usage, "texcoord");
        assert_eq!(p.dcls[1].usage_index, 1);
        assert_eq!(p.dcls[2].usage, "2d");
        assert_eq!(p.insts.len(), 6);
        let dp3 = &p.insts[1];
        assert!(dp3.sat);
        assert_eq!(dp3.op, "dp3");
        assert!(dp3.srcs[1].neg);
        let mad = &p.insts[2];
        assert_eq!(mad.srcs[1].rel, Some(1));
        assert_eq!(mad.srcs[2].swz, [3, 2, 1, 0]);
        assert!(mad.srcs[2].neg);
        assert_eq!(p.insts[4].dst, None);
        assert_eq!(p.insts[5].dst.unwrap().reg, Reg { file: File::Output, index: 200 });
    }
}
