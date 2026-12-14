//! Per-surface tyre physics (`physicssurface`): roughness, linear drag and grip for every surface id of
//! `SURFACELIST.BIN`. Decoded from the vault the way `VehicleManager::ReadSurfaceProperties`
//! (BrnVehicleManager.cpp:2170) reads it: `surfacelist.Surfaces[i]` -> `surface` collection -> its
//! PhysicsSurface RefSpec at layout +0x40 (key at +0x48) -> `physicssurface` layout
//! { f32 roughness +0, f32 linear drag +4, f32 grip +8 }.

use attrib_sys::Vault;

/// Class key of `physicssurface` as stored in the vault (`Attrib::ClassName::physicssurface`, 0x2C485337 low word).
pub const CLASS_PHYSICS_SURFACE: u64 = 0xFD61_B26B_2C48_5337;
/// The `surface` layout's PhysicsSurface RefSpec (+0x40); its key sits at RefSpec +8.
const SURFACE_PHYSICS_REF: usize = 0x40;
/// Size of the `physicssurface` layout (roughness, linear drag, grip).
const PHYSICS_SURFACE_SIZE: usize = 0x0C;

/// The three per-surface values the vehicle physics reads (`KAVF_SURFACE_ROUGHNESS` / `_LINEAR_DRAG` / `_GRIP`, lane x).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfacePhysics {
    pub roughness: f32,
    pub linear_drag: f32,
    pub grip: f32,
}

/// The per-surface table, index = surface id (`(collision_tag >> 4) & 0x3F`). `None` for an id with no record.
pub fn parse_surface_physics(vault_main: &[u8]) -> Vec<Option<SurfacePhysics>> {
    let Ok(v) = Vault::parse(vault_main) else { return Vec::new() };
    let Some(list) = v.find_class(crate::CLASS_SURFACE_LIST) else { return Vec::new() };
    let Some(e) = list.entries.iter().find(|e| e.key == crate::SURFACES_ATTRIBUTE) else { return Vec::new() };
    let Some(at) = e.bin.map(|b| b as usize) else { return Vec::new() };
    let Some(head) = v.bin(at, 8) else { return Vec::new() };
    let count = u16::from_le_bytes([head[2], head[3]]) as usize;
    let size = u32::from_le_bytes(head[4..8].try_into().unwrap()) as usize;
    if size < 16 {
        return Vec::new();
    }
    let f = |d: &[u8], o: usize| f32::from_le_bytes(d[o..o + 4].try_into().unwrap());
    (0..count)
        .map(|i| {
            let r = v.bin(at + 8 + i * size, 16)?;
            let surface = v.find(u64::from_le_bytes(r[8..16].try_into().ok()?))?;
            let layout = v.layout(surface, SURFACE_PHYSICS_REF + 0x18)?;
            let phys_key = u64::from_le_bytes(layout[SURFACE_PHYSICS_REF + 8..SURFACE_PHYSICS_REF + 16].try_into().ok()?);
            let phys = v.find(phys_key)?;
            if phys.class != CLASS_PHYSICS_SURFACE {
                return None;
            }
            let d = v.layout(phys, PHYSICS_SURFACE_SIZE)?;
            Some(SurfacePhysics { roughness: f(d, 0), linear_drag: f(d, 4), grip: f(d, 8) })
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unreadable_vault_gives_an_empty_table() {
        assert!(parse_surface_physics(&[]).is_empty());
        assert!(parse_surface_physics(&[0u8; 64]).is_empty());
    }
}
