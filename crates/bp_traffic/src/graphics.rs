//! GraphicsStub's two import slots (body +0, wheels +4).
//! Source: BrnTrafficGraphicsStub.h; TrafficCarStreamer getters @8271D440/@8271D678.
//! PC bundle import tables carry resource ids, never host pointers.
use crate::{Error, Result};
use assets::Install;
use glam::{Mat4, Vec3};

#[derive(Debug, Clone, Copy)]
pub struct Part {
    pub model: u64,
    pub file: u32,
    pub matrix: Mat4,
}

pub fn stub_references(bytes: &[u8], imports: &[(u64, u32)]) -> Result<(u64, u64)> {
    if bytes.len() < 8 {
        return Err(Error::Invalid("short traffic graphics stub".into()));
    }
    let at = |offset| {
        imports
            .iter()
            .find(|(_, o)| *o == offset)
            .map(|(id, _)| *id)
            .ok_or_else(|| Error::Invalid(format!("traffic graphics import +{offset} absent")))
    };
    Ok((at(0)?, at(4)?))
}

/// Body and four wheel placements for the source-ported spawn inspector.
/// Does not allocate an engine entity or substitute for VehicleAxles' road seating.
pub fn parts(inst: &Install, asset: u64) -> Result<Vec<Part>> {
    let name = bp_vehicle::decode_id(asset);
    let file = inst
        .file_index(&format!("VEHICLES/VEH_{name}_GR.BIN"))
        .ok_or_else(|| Error::Invalid(format!("traffic graphics {name} missing")))?;
    let id = *inst
        .ids_of_type(file, 0x10015)?
        .first()
        .ok_or_else(|| Error::Invalid(format!("traffic stub {name} missing")))?;
    let stub = inst.load(id, Some(file))?;
    let (body_id, wheel_id) = stub_references(&stub.main, &stub.imports)?;
    let body = inst.load(body_id, Some(file))?;
    if body.type_id != 0x10006 {
        return Err(Error::Invalid(format!(
            "{name} body reference has wrong type"
        )));
    }
    let spec = bp_model::GraphicsSpec::parse(&body.main, &body.imports)
        .map_err(|e| Error::Invalid(e.to_string()))?;
    let mut parts: Vec<_> = spec
        .parts
        .iter()
        .map(|p| Part {
            model: p.model,
            file: body.file,
            matrix: Mat4::from_cols_array(&p.matrix),
        })
        .collect();
    let wheels = inst.load(wheel_id, Some(file))?;
    if wheels.type_id != 0x1000a {
        return Err(Error::Invalid(format!(
            "{name} wheel reference has wrong type"
        )));
    }
    let (model, _caliper) = bp_vehicle::wheel_graphics_models(&wheels.main, &wheels.imports)
        .ok_or_else(|| Error::Invalid(format!("{name} wheel graphics invalid")))?;
    let af = inst
        .file_index(&format!("VEHICLES/VEH_{name}_AT.BIN"))
        .ok_or_else(|| Error::Invalid(format!("{name} attributes missing")))?;
    let aid = *inst
        .ids_of_type(af, 0x1001c)?
        .first()
        .ok_or_else(|| Error::Invalid(format!("{name} attribute block missing")))?;
    let placements = bp_vehicle::wheel_placements(&inst.load(aid, Some(af))?.main)
        .ok_or_else(|| Error::Invalid(format!("{name} wheel placements invalid")))?;
    for w in placements {
        let flip = if w.position[0] < 0. {
            Mat4::from_rotation_y(std::f32::consts::PI)
        } else {
            Mat4::IDENTITY
        };
        // Static inspector follows the existing viewer's resting-wheel placement convention.
        let hub = Vec3::new(w.position[0], w.scale[1] * 0.5, w.position[2]);
        parts.push(Part {
            model,
            file: wheels.file,
            matrix: Mat4::from_translation(hub) * flip * Mat4::from_scale(Vec3::from(w.scale)),
        });
    }
    for p in &parts {
        if inst.type_of(p.model, Some(p.file)) != Some(0x2a) {
            return Err(Error::Invalid(format!(
                "{name} model {:#x} absent/wrong type",
                p.model
            )));
        }
    }
    Ok(parts)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn import_offset_seats_win_over_order_and_pointer_bytes() {
        assert_eq!(
            stub_references(&[0xff; 48], &[(77, 4), (88, 0)]).unwrap(),
            (88, 77)
        );
        assert!(stub_references(&[0; 7], &[(88, 0), (77, 4)]).is_err());
        assert!(stub_references(&[0; 8], &[(88, 0), (77, 8)]).is_err());
    }
}
