//! Surface-dependent tyre grip, road roughness and linear drag (VehiclePhysics.cpp:195-263).
//!
//! Pure formulas. The per-surface table is decoded by `bp_vehicle::surface_physics` from
//! `SURFACELIST.BIN`; the car-level blend factors are the four lanes of the base attribs
//! (`SurfaceFrontGripFactor` @0x54, `SurfaceRearGripFactor` @0x50, `SurfaceRoughnessFactor` @0x4C,
//! `SurfaceDragFactor` @0x58 of the `physicsvehiclebaseattribs` record).

/// `KI_MAX_NUM_SURFACES` (BrnVehicleConstants.h:16): the per-surface banks are this long.
pub const KI_MAX_NUM_SURFACES: usize = 32;
/// `KF_SHOWTIME_GRIP_SCALE` (VehiclePhysics.cpp:42), applied to grip while in showtime.
pub const KF_SHOWTIME_GRIP_SCALE: f32 = 0.4;
/// `KF_GLOBAL_ROUGHNESS_SCALE` (VehiclePhysics.cpp:243), a static 0.2.
pub const KF_GLOBAL_ROUGHNESS_SCALE: f32 = 0.2;

/// One surface's values: `KAVF_SURFACE_ROUGHNESS` / `_LINEAR_DRAG` / `_GRIP` lane x.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfaceProps {
    pub roughness: f32,
    pub linear_drag: f32,
    pub grip: f32,
}

/// The car's blend factors (`mvFrontSurfaceGripFactor_RearSurfaceGripFactor_SurfaceRoughnessFactor_SurfaceLinearDragFactor`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfaceBlend {
    /// Lane x: front-wheel grip blend.
    pub front_grip: f32,
    /// Lane y: rear-wheel grip blend.
    pub rear_grip: f32,
    /// Lane z: roughness blend.
    pub roughness: f32,
    /// Lane w: linear-drag blend.
    pub linear_drag: f32,
}

/// The per-surface table, indexed by surface id. A `None` entry is an id with no record.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct SurfaceTable {
    entries: Vec<Option<SurfaceProps>>,
}

impl SurfaceTable {
    /// Build a table from decoded entries; anything past `KI_MAX_NUM_SURFACES` is dropped.
    pub fn new(mut entries: Vec<Option<SurfaceProps>>) -> Self {
        entries.truncate(KI_MAX_NUM_SURFACES);
        Self { entries }
    }

    /// The record for a surface id, if the table has one.
    pub fn get(&self, id: usize) -> Option<SurfaceProps> {
        self.entries.get(id).copied().flatten()
    }
}

/// The surface id of a collision material word as the runtime reads it: bits 20..25 of the
/// polygon's `props` word as `collision_bp` reads it (`(props >> 20) & 0x3F`). Checked on
/// WORLDCOL.BIN: this field takes exactly the values 0..19, the 20 surfaces of SURFACELIST.BIN.
pub fn surface_id(props: u32) -> usize {
    ((props >> 20) & 0x3F) as usize
}

/// `GetSurfaceGrip` before the showtime scale: `1 - (1 - grip) * blend` (VehiclePhysics.cpp:227).
/// A lerp toward 1.0 by the blend: blend 0 gives full grip, blend 1 gives the table grip.
pub fn grip_factor(table_grip: f32, blend: f32) -> f32 {
    1.0 - (1.0 - table_grip) * blend
}

/// `GetSurfaceGrip(wheel)` (VehiclePhysics.cpp:215-231). `front` selects lane x (front wheels,
/// index < eRearLeftWheel) or lane y (rear wheels). The showtime scale multiplies the result.
/// `None` when the surface has no record (the caller keeps its own default).
pub fn wheel_grip(table: &SurfaceTable, id: usize, front: bool, blend: &SurfaceBlend, in_showtime: bool) -> Option<f32> {
    let props = table.get(id)?;
    let lane = if front { blend.front_grip } else { blend.rear_grip };
    let mut result = grip_factor(props.grip, lane);
    if in_showtime {
        result *= KF_SHOWTIME_GRIP_SCALE;
    }
    Some(result)
}

/// `GetSurfaceRoughness(wheel)` = roughness * 0.2 * blend.z (VehiclePhysics.cpp:241-245). Feeds the road noise.
pub fn wheel_roughness(table: &SurfaceTable, id: usize, blend: &SurfaceBlend) -> Option<f32> {
    Some(table.get(id)?.roughness * KF_GLOBAL_ROUGHNESS_SCALE * blend.roughness)
}

/// `GetSurfaceLinearDrag()` = linear_drag * blend.w (VehiclePhysics.cpp:250-261). Taken from the
/// car's single representative (above-ground) contact, not per wheel, and added to the car's drag
/// only while all wheels have traction (VehiclePhysics.cpp:8528).
pub fn linear_drag(table: &SurfaceTable, id: usize, blend: &SurfaceBlend) -> Option<f32> {
    Some(table.get(id)?.linear_drag * blend.linear_drag)
}

#[cfg(test)]
mod tests {
    use super::*;

    const BLEND: SurfaceBlend = SurfaceBlend { front_grip: 0.231, rear_grip: 0.75, roughness: 0.8, linear_drag: 0.1 };

    fn table() -> SurfaceTable {
        SurfaceTable::new(vec![
            Some(SurfaceProps { roughness: 0.0, linear_drag: 0.0, grip: 1.0 }),
            Some(SurfaceProps { roughness: 1.0, linear_drag: 0.5, grip: 0.5 }),
            None,
        ])
    }

    #[test]
    fn grip_is_a_lerp_toward_one() {
        assert_eq!(grip_factor(0.5, 0.0), 1.0);
        assert_eq!(grip_factor(0.5, 1.0), 0.5);
        assert!((grip_factor(0.5, 0.231) - 0.8845).abs() < 1e-6);
        // A full-grip surface stays at 1 whatever the blend.
        assert_eq!(grip_factor(1.0, 0.75), 1.0);
    }

    #[test]
    fn wheel_grip_picks_the_axle_lane_and_applies_showtime() {
        let t = table();
        let front = wheel_grip(&t, 1, true, &BLEND, false).unwrap();
        let rear = wheel_grip(&t, 1, false, &BLEND, false).unwrap();
        assert!((front - (1.0 - 0.5 * 0.231)).abs() < 1e-6);
        assert!((rear - (1.0 - 0.5 * 0.75)).abs() < 1e-6);
        let show = wheel_grip(&t, 1, true, &BLEND, true).unwrap();
        assert!((show - front * 0.4).abs() < 1e-6);
    }

    #[test]
    fn missing_records_give_none() {
        let t = table();
        assert_eq!(wheel_grip(&t, 2, true, &BLEND, false), None);
        assert_eq!(wheel_grip(&t, 9, true, &BLEND, false), None);
        assert_eq!(wheel_roughness(&t, 2, &BLEND), None);
        assert_eq!(linear_drag(&t, 2, &BLEND), None);
    }

    #[test]
    fn roughness_and_drag_scale_by_their_lanes() {
        let t = table();
        assert!((wheel_roughness(&t, 1, &BLEND).unwrap() - 0.2 * 0.8).abs() < 1e-6);
        assert!((linear_drag(&t, 1, &BLEND).unwrap() - 0.05).abs() < 1e-6);
        assert_eq!(linear_drag(&t, 0, &BLEND), Some(0.0));
    }

    #[test]
    fn surface_id_reads_bits_twenty_to_twenty_five() {
        assert_eq!(surface_id(11 << 20), 11);
        assert_eq!(surface_id((19 << 20) | 0x000F_FFFF), 19);
        // Bits outside the field do not matter.
        assert_eq!(surface_id(0xFFFF_FFFF), 63);
        assert_eq!(surface_id(0), 0);
    }

    #[test]
    fn table_truncates_to_the_bank_size_and_gets_are_bounded() {
        let t = SurfaceTable::new(vec![Some(SurfaceProps { roughness: 0.0, linear_drag: 0.0, grip: 1.0 }); 40]);
        assert!(t.get(KI_MAX_NUM_SURFACES - 1).is_some());
        assert_eq!(t.get(KI_MAX_NUM_SURFACES), None);
        assert_eq!(SurfaceTable::default().get(0), None);
    }
}
