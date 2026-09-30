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

/// A texture state binds one texture (its first import).
pub fn texture_of_state(imports: &[(u64, u32)]) -> Option<u64> {
    imports.iter().min_by_key(|(_, o)| *o).map(|(id, _)| *id)
}

#[cfg(test)]
mod tests {
    use super::*;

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
