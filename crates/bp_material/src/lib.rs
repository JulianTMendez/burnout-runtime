//! Burnout material resource (type 0x01). Evidence: research/formats/material.md.
//!
//! What is understood (STRONG, from import edges over the whole install):
//! a material imports one external shader (patch offset 0x10), several
//! material states (type 0x0f) and 1..4 texture states (type 0x0e). Texture
//! states are listed in sampler order (patch offsets 0xb4, 0xc8, 0xdc, 0xf0 in
//! the common layout, 0x14 apart). What each sampler slot *means* depends on
//! the shader and is UNKNOWN.

pub const TYPE_MATERIAL: u32 = 0x01;
pub const TYPE_TEXTURE_STATE: u32 = 0x0e;
pub const TYPE_MATERIAL_STATE: u32 = 0x0f;
pub const SHADER_SLOT: u32 = 0x10;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Material {
    pub shader: Option<u64>,
    pub material_states: Vec<u64>,
    /// Texture-state ids in sampler-slot order.
    pub texture_states: Vec<u64>,
}

impl Material {
    /// `imports` are (id, patch offset); `type_of` resolves an id to its type.
    pub fn parse(imports: &[(u64, u32)], type_of: impl Fn(u64) -> Option<u32>) -> Material {
        let mut sorted = imports.to_vec();
        sorted.sort_by_key(|(_, o)| *o);
        let mut m = Material { shader: None, material_states: vec![], texture_states: vec![] };
        for (id, off) in sorted {
            match type_of(id) {
                Some(TYPE_TEXTURE_STATE) => m.texture_states.push(id),
                Some(TYPE_MATERIAL_STATE) => m.material_states.push(id),
                _ if off == SHADER_SLOT => m.shader = Some(id),
                _ => {}
            }
        }
        m
    }
}

/// Hash of a shader-constant name: the bitwise NOT of the CRC-32 of the name's bytes. CONFIRMED:
/// reproduces `materialDiffuse` = 0xf6e27caa, `g_fresnelRanges` = 0x3859100b,
/// `g_reflectConstants` = 0xaaed5004, `g_specularConstants` = 0x110943f5 and
/// `g_scratchFresnelRanges` = 0xffbbabe6 (names found as strings in the shader resources, hashes
/// read from the car's materials). The shader resources' own name tables are blanked in the retail
/// data, so names have to be guessed and checked against this.
pub fn name_hash(name: &str) -> u32 {
    let mut crc = 0xffff_ffffu32;
    for &b in name.as_bytes() {
        crc ^= b as u32;
        for _ in 0..8 {
            crc = if crc & 1 != 0 { (crc >> 1) ^ 0xedb8_8320 } else { crc >> 1 };
        }
    }
    crc // = !crc32(name), because the CRC finalisation xor is not applied
}

/// The surface colour constant (`materialDiffuse`), linear RGBA as stored.
pub const MATERIAL_DIFFUSE: u32 = 0xf6e2_7caa;

fn u32_at(b: &[u8], o: usize) -> Option<u32> {
    b.get(o..o + 4).map(|s| u32::from_le_bytes([s[0], s[1], s[2], s[3]]))
}

/// The named float4 constants stored in a material block (hash, value). Layout (retail PC, 32-bit
/// offsets from the block start): header words at +0x10 / +0x14 / +0x18 point at constant blocks
/// `{count, sizes[], data[], name_hashes[], handles}` (the decomp's `ShaderConstantsInternal`); `sizes`
/// are in float4s, `data[i]` points at the values. A zero pointer or count means no constants. Only
/// single-float4 constants are returned. STRONG on CARBB1GT materials.
pub fn constants(main: &[u8]) -> Vec<(u32, [f32; 4])> {
    let mut out = Vec::new();
    for head in [0x10usize, 0x14, 0x18] {
        let Some(block) = u32_at(main, head).map(|v| v as usize).filter(|&v| v != 0) else { continue };
        let (Some(n), Some(sizes), Some(data), Some(names)) = (u32_at(main, block), u32_at(main, block + 4), u32_at(main, block + 8), u32_at(main, block + 12)) else { continue };
        let (n, sizes, data, names) = (n as usize, sizes as usize, data as usize, names as usize);
        if n == 0 || n > 64 || [sizes, data, names].iter().any(|&o| o == 0 || o + 4 * n > main.len()) {
            continue;
        }
        for i in 0..n {
            let (Some(size), Some(at), Some(hash)) = (u32_at(main, sizes + 4 * i), u32_at(main, data + 4 * i), u32_at(main, names + 4 * i)) else { continue };
            let at = at as usize;
            if size != 1 || at == 0 || at + 16 > main.len() {
                continue;
            }
            let f = |k: usize| f32::from_bits(u32_at(main, at + 4 * k).unwrap_or(0));
            if !out.iter().any(|(h, _)| *h == hash) {
                out.push((hash, [f(0), f(1), f(2), f(3)]));
            }
        }
    }
    out
}

/// A texture state binds one texture (its first import).
pub fn texture_of_state(imports: &[(u64, u32)]) -> Option<u64> {
    imports.iter().min_by_key(|(_, o)| *o).map(|(id, _)| *id)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn constant_names_hash_to_the_values_stored_in_the_materials() {
        for (name, h) in [("materialDiffuse", 0xf6e2_7caau32), ("g_fresnelRanges", 0x3859_100b), ("g_reflectConstants", 0xaaed_5004), ("g_specularConstants", 0x1109_43f5), ("g_scratchFresnelRanges", 0xffbb_abe6)] {
            assert_eq!(name_hash(name), h, "{name}");
        }
        assert_eq!(name_hash("materialDiffuse"), MATERIAL_DIFFUSE);
    }

    /// The window material of CARBB1GT (0x70efe552), trimmed to its constant block: three float4s.
    #[test]
    fn reads_the_constants_of_a_material_block() {
        let mut b = vec![0u8; 0x180];
        let put = |b: &mut Vec<u8>, o: usize, v: u32| b[o..o + 4].copy_from_slice(&v.to_le_bytes());
        put(&mut b, 0x18, 0xc4); // header: constant block at 0xc4
        for (o, v) in [(0xc4, 3), (0xc8, 0xd4), (0xcc, 0xe0), (0xd0, 0x120)] {
            put(&mut b, o, v);
        }
        for i in 0..3 {
            put(&mut b, 0xd4 + 4 * i, 1);
            put(&mut b, 0xe0 + 4 * i, 0xf0 + 0x10 * i as u32);
        }
        for (i, h) in [0x3859_100bu32, 0xaaed_5004, 0xf6e2_7caa].into_iter().enumerate() {
            put(&mut b, 0x120 + 4 * i, h);
        }
        for (i, v) in [[0.0f32, 0.0, 0.3, 1.0], [300.0, 1.0, 1.4, 2.0], [0.0382, 0.3515, 0.05448, 1.0]].into_iter().enumerate() {
            for (k, x) in v.into_iter().enumerate() {
                put(&mut b, 0xf0 + 0x10 * i + 4 * k, x.to_bits());
            }
        }
        let c = constants(&b);
        assert_eq!(c.len(), 3);
        let diffuse = c.iter().find(|(h, _)| *h == MATERIAL_DIFFUSE).map(|(_, v)| *v).unwrap();
        assert_eq!(diffuse, [0.0382, 0.3515, 0.05448, 1.0]);
        assert!(constants(&[0u8; 0x40]).is_empty());
    }

    #[test]
    fn orders_texture_states_by_slot() {
        let imports = [(9, 0xc8), (1, 0x10), (7, 0x24), (8, 0xb4)];
        let t = |id| match id {
            8 | 9 => Some(TYPE_TEXTURE_STATE),
            7 => Some(TYPE_MATERIAL_STATE),
            _ => None,
        };
        let m = Material::parse(&imports, t);
        assert_eq!(m.shader, Some(1));
        assert_eq!(m.material_states, vec![7]);
        assert_eq!(m.texture_states, vec![8, 9]);
    }
}
