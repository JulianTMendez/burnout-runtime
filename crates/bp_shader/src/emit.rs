//! Translates a parsed shader-model-3 program to WGSL.
//!
//! The emitted code is self-contained except for a prologue the renderer supplies: the `TVsIn` struct
//! (`pos`, `nrm`, `uv`, `uv1`, `col`, instance matrix `m`), the bindings, and a `tfs_post` hook for the
//! pixel shader's final colour. Everything that depends on the engine's data (what `world`,
//! `KeyLightDirection` or a material constant is, how a sampler register is sampled) is asked of the
//! [`Env`], which returns WGSL expressions. The vertex entry passes its position through a `tvs_pos` hook the
//! prologue defines (the identity for ordinary techniques; the sky dome pins its depth to the far plane).

use crate::asm::{Dcl, File, Inst, Program, Reg, Src, Stage};
use anyhow::{bail, Result};
use std::collections::BTreeSet;
use std::fmt::Write;

pub trait Env {
    /// `vec4<f32>` expression for float4 row `element` of the named constant.
    fn constant(&mut self, name: &str, element: u32) -> String;
    /// `vec4<f32>` expression sampling the 2D sampler register `reg` at the `vec2<f32>` expression `uv`.
    fn sample_2d(&mut self, reg: u32, uv: &str) -> String;
    /// `vec4<f32>` expression sampling the cube sampler register `reg` along the `vec3<f32>` expression `dir`.
    fn sample_cube(&mut self, reg: u32, dir: &str) -> String;
    /// `f32` expression: the shadow map comparison at `uv` (vec2) against `depth` (f32), 1 = lit.
    fn sample_shadow(&mut self, uv: &str, depth: &str) -> String;
    /// A module-scope `array<vec4<f32>, N>` that holds the named constant array, when the environment keeps it in
    /// one: relative reads then index it directly instead of copying `size` constants into a local array.
    fn array(&mut self, _name: &str, _size: u32) -> Option<String> {
        None
    }
}

/// A varying passed from the vertex to the pixel shader (`@location(N) tN: vec4<f32>`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct Varying {
    pub location: u32,
}

#[derive(Debug, Default)]
pub struct Emitted {
    /// Struct declarations and the entry point.
    pub code: String,
    pub varyings: Vec<Varying>,
    /// Things the translation could not honour (unsupported vertex attributes, ops).
    pub warnings: Vec<String>,
}

pub fn varying_location(usage: &str, index: u32) -> u32 {
    match usage {
        "texcoord" => index,
        "color" => 16 + index,
        "fog" => 18,
        _ => 24 + index,
    }
}

fn f32_lit(v: f32) -> String {
    if v.is_nan() {
        return "0.0".into();
    }
    if v.is_infinite() {
        return if v > 0.0 { "3.4e38".into() } else { "-3.4e38".into() };
    }
    let s = format!("{v:?}");
    if s.contains('.') || s.contains('e') {
        s
    } else {
        format!("{s}.0")
    }
}

fn vec4_lit(v: [f32; 4]) -> String {
    format!("vec4<f32>({}, {}, {}, {})", f32_lit(v[0]), f32_lit(v[1]), f32_lit(v[2]), f32_lit(v[3]))
}

const COMP: [char; 4] = ['x', 'y', 'z', 'w'];

struct Ctx<'a> {
    p: &'a Program,
    env: &'a mut dyn Env,
    warnings: Vec<String>,
    /// constant registers read directly (`c#` -> expression)
    consts: BTreeSet<u32>,
    /// named arrays read by relative addressing: (entry name, base register, size)
    arrays: BTreeSet<(String, u32, u32)>,
    max_temp: i64,
    uses_a0: bool,
    uses_vface: bool,
    uses_vpos: bool,
    /// open `rep` blocks (nesting depth), for unique loop variable names
    rep_depth: usize,
}

fn reg_name(r: Reg) -> String {
    match r.file {
        File::Temp => format!("r{}", r.index),
        File::Input => format!("v{}", r.index),
        File::Const => format!("c{}", r.index),
        File::Output => match r.index {
            200.. => format!("oc{}", r.index - 200),
            100 => "odepth".into(),
            i => format!("o{i}"),
        },
        File::Sampler => format!("s{}", r.index),
        File::IntConst => format!("i{}", r.index),
        File::Addr => "a0".into(),
        File::Misc => if r.index == 0 { "vface".into() } else { "vpos".into() },
    }
}

impl Ctx<'_> {
    fn src(&mut self, s: &Src) -> Result<String> {
        let base = match (s.reg.file, s.rel) {
            (File::Const, Some(comp)) => {
                self.uses_a0 = true;
                let Some((entry, _)) = self.p.entry_at(File::Const, s.reg.index) else {
                    bail!("relative read of an unnamed constant c{}", s.reg.index);
                };
                let (name, base, size) = (entry.name.clone(), entry.index, entry.size);
                let target = match self.env.array(&name, size) {
                    Some(global) => global,
                    None => {
                        self.arrays.insert((name.clone(), base, size));
                        format!("arr_{name}")
                    }
                };
                let off = s.reg.index as i64 - base as i64;
                format!("{target}[clamp(a0.{} + {off}, 0, {})]", COMP[comp as usize], size as i64 - 1)
            }
            (File::Const, None) => {
                self.consts.insert(s.reg.index);
                reg_name(s.reg)
            }
            (File::Temp, _) => {
                self.max_temp = self.max_temp.max(s.reg.index as i64);
                reg_name(s.reg)
            }
            (File::Misc, _) => {
                if s.reg.index == 0 {
                    self.uses_vface = true;
                } else {
                    self.uses_vpos = true;
                }
                reg_name(s.reg)
            }
            _ => reg_name(s.reg),
        };
        let mut e = if s.swz == [0, 1, 2, 3] { base } else { format!("{base}.{}", s.swz.iter().map(|&i| COMP[i as usize]).collect::<String>()) };
        if s.abs {
            e = format!("abs({e})");
        }
        if s.neg {
            e = format!("(-{e})");
        }
        Ok(e)
    }

    fn write(&mut self, out: &mut String, inst: &Inst, expr: String) {
        let Some(d) = inst.dst else { return };
        if d.reg.file == File::Temp {
            self.max_temp = self.max_temp.max(d.reg.index as i64);
        }
        let name = reg_name(d.reg);
        let e = if inst.sat { format!("saturate({expr})") } else { expr };
        if d.mask == [true; 4] {
            let _ = writeln!(out, "    {name} = {e};");
        } else {
            let _ = writeln!(out, "    {{ let t = {e};");
            for (i, on) in d.mask.iter().enumerate() {
                if *on {
                    let _ = writeln!(out, "      {name}.{c} = t.{c};", c = COMP[i]);
                }
            }
            let _ = writeln!(out, "    }}");
        }
    }

    fn inst(&mut self, out: &mut String, inst: &Inst) -> Result<()> {
        if inst.op == "rep" {
            let Some(c) = inst.srcs.first() else { bail!("rep needs a count register") };
            let Some((_, v)) = self.p.idefs.iter().find(|(i, _)| *i == c.reg.index) else { bail!("rep over undefined i{}", c.reg.index) };
            let k = self.rep_depth;
            self.rep_depth += 1;
            let _ = writeln!(out, "    for (var rep{k}: i32 = 0; rep{k} < {}; rep{k} = rep{k} + 1) {{", v[0]);
            return Ok(());
        }
        if inst.op == "endrep" {
            self.rep_depth = self.rep_depth.saturating_sub(1);
            let _ = writeln!(out, "    }}");
            return Ok(());
        }
        let mut a = Vec::with_capacity(inst.srcs.len());
        for s in &inst.srcs {
            // a sampler operand is not a value
            if s.reg.file == File::Sampler {
                a.push(String::new());
            } else {
                a.push(self.src(s)?);
            }
        }
        let arg = |i: usize| -> Result<&String> { a.get(i).ok_or_else(|| anyhow::anyhow!("{} needs operand {i}", inst.op)) };
        let expr = match inst.op.as_str() {
            "mov" => arg(0)?.clone(),
            "add" => format!("({} + {})", arg(0)?, arg(1)?),
            "mul" => format!("({} * {})", arg(0)?, arg(1)?),
            "mad" => format!("({} * {} + {})", arg(0)?, arg(1)?, arg(2)?),
            "dp3" => format!("vec4<f32>(dot({}.xyz, {}.xyz))", arg(0)?, arg(1)?),
            "dp4" => format!("vec4<f32>(dot({}, {}))", arg(0)?, arg(1)?),
            "dp2add" => format!("vec4<f32>(dot({}.xy, {}.xy) + {}.x)", arg(0)?, arg(1)?, arg(2)?),
            "rcp" => format!("(vec4<f32>(1.0) / {})", arg(0)?),
            "rsq" => format!("inverseSqrt(abs({}))", arg(0)?),
            "min" => format!("min({}, {})", arg(0)?, arg(1)?),
            "max" => format!("max({}, {})", arg(0)?, arg(1)?),
            "slt" => format!("vec4<f32>({} < {})", arg(0)?, arg(1)?),
            "sge" => format!("vec4<f32>({} >= {})", arg(0)?, arg(1)?),
            "cmp" => format!("select({}, {}, {} >= vec4<f32>(0.0))", arg(2)?, arg(1)?, arg(0)?),
            "lrp" => format!("mix({}, {}, {})", arg(2)?, arg(1)?, arg(0)?),
            "frc" => format!("fract({})", arg(0)?),
            "exp" => format!("exp2({})", arg(0)?),
            "log" => format!("log2(abs({}))", arg(0)?),
            "abs" => format!("abs({})", arg(0)?),
            "pow" => format!("t_pow({}, {})", arg(0)?, arg(1)?),
            "nrm" => format!("vec4<f32>(({0}).xyz * inverseSqrt(max(dot(({0}).xyz, ({0}).xyz), 1e-30)), 0.0)", arg(0)?),
            "sincos" => format!("vec4<f32>(cos({0}.x), sin({0}.x), 0.0, 0.0)", arg(0)?),
            "mova" => {
                let Some(d) = inst.dst else { bail!("mova without a destination") };
                self.uses_a0 = true;
                let _ = writeln!(out, "    {{ let t = vec4<i32>(floor({} + vec4<f32>(0.5)));", arg(0)?);
                for (i, on) in d.mask.iter().enumerate() {
                    if *on {
                        let _ = writeln!(out, "      a0.{c} = t.{c};", c = COMP[i]);
                    }
                }
                let _ = writeln!(out, "    }}");
                return Ok(());
            }
            "texkill" => {
                let _ = writeln!(out, "    if (any({}.xyz < vec3<f32>(0.0))) {{ discard; }}", arg(0)?);
                return Ok(());
            }
            "texld" | "texldp" | "texldl" => {
                let Some(samp) = inst.srcs.get(1) else { bail!("{} needs a sampler", inst.op) };
                let reg = samp.reg.index;
                let kind = self.p.dcls.iter().find(|d| d.reg == samp.reg).map(|d| d.usage.as_str()).unwrap_or("2d");
                let coord = arg(0)?.clone();
                let projective = inst.op == "texldp";
                if kind == "cube" {
                    self.env.sample_cube(reg, &format!("{coord}.xyz"))
                } else if reg == 15 && projective {
                    // the shadow map: hardware depth comparison, result in every channel
                    let f = self.env.sample_shadow(&format!("({coord}.xy / {coord}.w)"), &format!("({coord}.z / {coord}.w)"));
                    format!("vec4<f32>({f})")
                } else if projective {
                    self.env.sample_2d(reg, &format!("({coord}.xy / {coord}.w)"))
                } else {
                    self.env.sample_2d(reg, &format!("{coord}.xy"))
                }
            }
            op => {
                self.warnings.push(format!("unsupported instruction {op}"));
                return Ok(());
            }
        };
        self.write(out, inst, expr);
        Ok(())
    }

    /// Declarations of the registers the body used, to be placed before it.
    fn prologue(&mut self, extra_regs: &[String]) -> String {
        let mut s = String::new();
        let _ = writeln!(s, "    var r0: vec4<f32> = vec4<f32>(0.0);");
        for i in 1..=self.max_temp.max(0) {
            let _ = writeln!(s, "    var r{i}: vec4<f32> = vec4<f32>(0.0);");
        }
        if self.uses_a0 {
            let _ = writeln!(s, "    var a0: vec4<i32> = vec4<i32>(0);");
        }
        for r in extra_regs {
            let _ = writeln!(s, "    {r}");
        }
        for &c in &self.consts.clone() {
            let line = if let Some((_, v)) = self.p.defs.iter().find(|(i, _)| *i == c) {
                format!("    let c{c} = {};", vec4_lit(*v))
            } else if let Some((e, element)) = self.p.entry_at(File::Const, c).map(|(e, el)| (e.clone(), el)) {
                format!("    let c{c} = {};", self.env.constant(&e.name, element))
            } else {
                self.warnings.push(format!("constant c{c} has no name or def; reads as zero"));
                format!("    let c{c} = vec4<f32>(0.0);")
            };
            let _ = writeln!(s, "{line}");
        }
        for (name, base, size) in self.arrays.clone() {
            let items: Vec<String> = (0..size).map(|i| self.env.constant(&name, i)).collect();
            let _ = writeln!(s, "    var arr_{name}: array<vec4<f32>, {size}> = array<vec4<f32>, {size}>({});", items.join(", "));
            let _ = base;
        }
        s
    }
}

/// Helper functions the emitted code calls; declare once per module.
pub const HELPERS: &str = "fn t_pow(a: vec4<f32>, b: vec4<f32>) -> vec4<f32> {\n    return select(pow(max(abs(a), vec4<f32>(1e-30)), b), vec4<f32>(1.0), b == vec4<f32>(0.0));\n}\n";

fn dcl_inputs(p: &Program, vertex: bool, warnings: &mut Vec<String>) -> Vec<String> {
    let mut out = Vec::new();
    for d in p.dcls.iter().filter(|d| d.reg.file == File::Input) {
        let name = reg_name(d.reg);
        let init = if vertex {
            match (d.usage.as_str(), d.usage_index) {
                ("position", 0) => "vec4<f32>(vin.pos, 1.0)".to_string(),
                ("normal", 0) => "vec4<f32>(vin.nrm, 1.0)".to_string(),
                ("texcoord", 0) => "vec4<f32>(vin.uv, 0.0, 1.0)".to_string(),
                ("texcoord", 1) => "vec4<f32>(vin.uv1, 0.0, 1.0)".to_string(),
                ("tangent", 0) => "vec4<f32>(vin.tan, 1.0)".to_string(),
                ("blendindices", 0) => "vin.bone".to_string(),
                ("blendweight", 0) => "vin.bone_w".to_string(),
                ("color", 0) => "vin.col".to_string(),
                (u, i) => {
                    warnings.push(format!("vertex attribute {u}{i} is not available; reads as zero"));
                    "vec4<f32>(0.0, 0.0, 0.0, 1.0)".to_string()
                }
            }
        } else {
            match d.usage.as_str() {
                "misc" => continue,
                u => format!("pin.t{}", varying_location(u, d.usage_index)),
            }
        };
        out.push(format!("var {name}: vec4<f32> = {init};"));
    }
    out
}

fn varyings_of(dcls: &[Dcl], file: File) -> Vec<(u32, Reg)> {
    let mut v: Vec<(u32, Reg)> = dcls
        .iter()
        .filter(|d| d.reg.file == file && d.usage != "position" && d.usage != "misc" && d.usage != "2d" && d.usage != "cube")
        .map(|d| (varying_location(&d.usage, d.usage_index), d.reg))
        .collect();
    v.sort_by_key(|(l, _)| *l);
    v.dedup_by_key(|(l, _)| *l);
    v
}

pub fn emit_vertex(p: &Program, env: &mut dyn Env, entry: &str) -> Result<Emitted> {
    if p.stage != Stage::Vertex {
        bail!("not a vertex shader");
    }
    let mut cx = Ctx { p, env, warnings: vec![], consts: BTreeSet::new(), arrays: BTreeSet::new(), max_temp: 0, uses_a0: false, uses_vface: false, uses_vpos: false, rep_depth: 0 };
    let mut body = String::new();
    for i in &p.insts {
        cx.inst(&mut body, i)?;
    }
    let mut warnings = Vec::new();
    let mut regs = dcl_inputs(p, true, &mut warnings);
    // outputs
    let outs = varyings_of(&p.dcls, File::Output);
    let pos = p.dcls.iter().find(|d| d.reg.file == File::Output && d.usage == "position").map(|d| d.reg);
    for d in p.dcls.iter().filter(|d| d.reg.file == File::Output) {
        regs.push(format!("var {}: vec4<f32> = vec4<f32>(0.0);", reg_name(d.reg)));
    }
    let pre = cx.prologue(&regs);
    let mut code = String::new();
    let _ = writeln!(code, "struct TVsOut {{\n    @builtin(position) pos: vec4<f32>,");
    for (loc, _) in &outs {
        let _ = writeln!(code, "    @location({loc}) t{loc}: vec4<f32>,");
    }
    let _ = writeln!(code, "}};");
    let _ = writeln!(
        code,
        "@vertex fn {entry}(@location(0) pos: vec3<f32>, @location(1) nrm: vec3<f32>, @location(2) uv: vec2<f32>, @location(3) col: vec4<f32>,\n    @location(4) m0: vec4<f32>, @location(5) m1: vec4<f32>, @location(6) m2: vec4<f32>, @location(7) m3: vec4<f32>, @location(8) uv1: vec2<f32>,\n    @location(9) tan: vec3<f32>, @location(10) bone: vec4<u32>, @location(11) bone_w: vec4<f32>) -> TVsOut {{"
    );
    let _ = writeln!(code, "    var vin: TVsIn;\n    vin.pos = pos; vin.nrm = nrm; vin.uv = uv; vin.uv1 = uv1; vin.col = col;\n    vin.tan = tan; vin.bone = vec4<f32>(bone); vin.bone_w = bone_w;\n    vin.m = mat4x4<f32>(m0, m1, m2, m3);");
    code.push_str(&pre);
    code.push_str(&body);
    let _ = writeln!(code, "    var out: TVsOut;");
    match pos {
        Some(r) => {
            let _ = writeln!(code, "    out.pos = tvs_pos({});", reg_name(r));
        }
        None => bail!("vertex shader has no position output"),
    }
    for (loc, r) in &outs {
        let _ = writeln!(code, "    out.t{loc} = {};", reg_name(*r));
    }
    let _ = writeln!(code, "    return out;\n}}");
    warnings.extend(cx.warnings);
    Ok(Emitted { code, varyings: outs.iter().map(|(l, _)| Varying { location: *l }).collect(), warnings })
}

pub fn emit_pixel(p: &Program, env: &mut dyn Env, entry: &str) -> Result<Emitted> {
    if p.stage != Stage::Pixel {
        bail!("not a pixel shader");
    }
    let mut cx = Ctx { p, env, warnings: vec![], consts: BTreeSet::new(), arrays: BTreeSet::new(), max_temp: 0, uses_a0: false, uses_vface: false, uses_vpos: false, rep_depth: 0 };
    let mut body = String::new();
    for i in &p.insts {
        cx.inst(&mut body, i)?;
    }
    let mut warnings = Vec::new();
    let mut regs = dcl_inputs(p, false, &mut warnings);
    regs.push("var oc0: vec4<f32> = vec4<f32>(0.0);".into());
    if cx.uses_vface {
        // D3D draws clockwise triangles as the front, wgpu counter-clockwise ones, so `front_facing` is the D3D back face
        regs.push("var vface: vec4<f32> = vec4<f32>(select(1.0, -1.0, front));".into());
    }
    if cx.uses_vpos {
        // `vPos`: the pixel's integer coordinates (Direct3D 9 has no half-pixel offset here)
        regs.push("var vpos: vec4<f32> = vec4<f32>(floor(frag_pos.xy), 0.0, 0.0);".into());
    }
    let pre = cx.prologue(&regs);
    let ins = varyings_of(&p.dcls, File::Input);
    let mut code = String::new();
    if !ins.is_empty() {
        let _ = writeln!(code, "struct TPsIn {{");
        for (loc, _) in &ins {
            let _ = writeln!(code, "    @location({loc}) t{loc}: vec4<f32>,");
        }
        let _ = writeln!(code, "}};");
    }
    let pin = if ins.is_empty() { "" } else { "pin: TPsIn, " };
    let _ = writeln!(code, "@fragment fn {entry}({pin}@builtin(position) frag_pos: vec4<f32>, @builtin(front_facing) front: bool) -> @location(0) vec4<f32> {{");
    code.push_str(&pre);
    code.push_str(&body);
    let _ = writeln!(code, "    return tfs_post(oc0);\n}}");
    warnings.extend(cx.warnings);
    Ok(Emitted { code, varyings: ins.iter().map(|(l, _)| Varying { location: *l }).collect(), warnings })
}

#[cfg(test)]
mod tests {
    use super::*;

    struct TestEnv;
    impl Env for TestEnv {
        fn constant(&mut self, name: &str, element: u32) -> String {
            format!("K_{name}_{element}")
        }
        fn sample_2d(&mut self, reg: u32, uv: &str) -> String {
            format!("textureSample(t{reg}, samp, {uv})")
        }
        fn sample_cube(&mut self, reg: u32, dir: &str) -> String {
            format!("cube{reg}({dir})")
        }
        fn sample_shadow(&mut self, uv: &str, depth: &str) -> String {
            format!("shadow({uv}, {depth})")
        }
    }

    const PS: &str = "//\n// Parameters:\n//\n//   float3 KeyLightColour;\n//   sampler2D DiffuseTextureSampler;\n//\n//\n// Registers:\n//\n//   Name                  Reg   Size\n//   --------------------- ----- ----\n//   KeyLightColour        c5       1\n//   DiffuseTextureSampler s0       1\n//\n\n    ps_3_0\n    def c9, 1, -0.25, 20, 0\n    dcl_texcoord v0.xy\n    dcl_texcoord1 v1\n    dcl_2d s0\n    nrm r0.xyz, v1\n    dp3_sat r0.x, r0, -c5\n    mul r0.xyz, r0.x, c9\n    texld r2, v0, s0\n    mad oC0.xyz, v1.w, r2, r0\n    mov oC0.w, r2.w\n";

    #[test]
    fn emits_a_pixel_shader() {
        let p = Program::parse(PS).unwrap();
        let e = emit_pixel(&p, &mut TestEnv, "tfs").unwrap();
        assert!(e.warnings.is_empty(), "{:?}", e.warnings);
        assert_eq!(e.varyings, vec![Varying { location: 0 }, Varying { location: 1 }]);
        assert!(e.code.contains("let c5 = K_KeyLightColour_0;"));
        assert!(e.code.contains("let c9 = vec4<f32>(1.0, -0.25, 20.0, 0.0);"));
        assert!(e.code.contains("r2 = textureSample(t0, samp, v0.xy);"));
        assert!(e.code.contains("oc0.x = t.x;"));
        assert!(e.code.contains("saturate("));
    }
}
