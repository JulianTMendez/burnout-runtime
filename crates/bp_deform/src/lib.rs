//! Streamed vehicle deformation spec (resource type 0x1001C, in `VEH_*_AT.BIN`).
//!
//! The record is the game's rig for a deformable car: 20 deformation sensors (collision spheres
//! with compression limits and neighbour links), tag points skinned to pairs of sensors, IK
//! driven points constrained between two tag points, IK body parts (panels) that own windows of
//! those points plus joints, glass panes, locator lists and a few body dimensions.
//! Layout evidence: offsets below all decode the retail CARBB1GT record coherently (indices in
//! range, strides tile the file exactly). See research/formats/deformation.md. Little endian;
//! pointer slots are file offsets from the start of the record.

use thiserror::Error;

#[derive(Debug, Error, PartialEq)]
pub enum DeformError {
    #[error("record too short: need {need} bytes at {at}, have {have}")]
    Short { at: usize, need: usize, have: usize },
    #[error("{what}: table at {at} with {count} entries of {stride} bytes runs past the record ({len})")]
    Table { what: &'static str, at: usize, count: usize, stride: usize, len: usize },
    #[error("{what}: index {index} out of range (limit {limit})")]
    Index { what: &'static str, index: i64, limit: usize },
}

pub const MAX_SENSORS: usize = 20;
pub const NUM_WHEELS: usize = 4;
/// Skin points available to the mesh skinning (`mu8SkinPoint < 128`).
pub const MAX_SKIN_POINTS: usize = 128;

pub type Vec3 = [f32; 3];
/// Four rows of a row-vector affine matrix (rotation rows 0-2, translation row 3); the 4th lane is padding.
pub mod parts;
pub mod solve;

pub type Affine = [[f32; 4]; 4];

/// The six signed body axes used for sensor neighbours and per-direction limits.
/// Order follows the record's arrays: index 0..6. (Axis meaning per index is UNKNOWN; the limit
/// pattern of the data suggests +x/-x on the car's two sides, see the research notes.)
pub const NUM_DIRECTIONS: usize = 6;

#[derive(Debug, Clone, PartialEq)]
pub struct Sensor {
    /// Rest position in the handling-body frame.
    pub offset: Vec3,
    /// Compression limit per direction (metres).
    pub limits: [f32; NUM_DIRECTIONS],
    pub radius: f32,
    /// Neighbour sensor index per direction (0 = none / self, as authored).
    pub next: [u8; NUM_DIRECTIONS],
    pub scene_index: u8,
    pub absorption_level: u8,
    pub next_boundary: [u8; 2],
}

#[derive(Debug, Clone, PartialEq)]
pub struct TagPoint {
    pub offset_a: Vec3,
    pub weight_a_lane: f32,
    pub offset_b: Vec3,
    pub weight_b_lane: f32,
    pub initial_position: Vec3,
    pub detach_threshold_lane: f32,
    pub weight_a: f32,
    pub weight_b: f32,
    pub detach_threshold_sq: f32,
    pub sensor_a: i16,
    pub sensor_b: i16,
    /// Joint index within the owning part, or -1.
    pub joint_index: i8,
    pub skinned: bool,
}

#[derive(Debug, Clone, PartialEq)]
pub struct DrivenPoint {
    pub initial_position: Vec3,
    pub distance_a: f32,
    pub distance_b: f32,
    pub tag_a: i16,
    pub tag_b: i16,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum JointType {
    None,
    Hinge,
    BallAndSocket,
    Other(u32),
}

#[derive(Debug, Clone, PartialEq)]
pub struct Joint {
    pub position: Vec3,
    pub axis: Vec3,
    pub default_direction: Vec3,
    pub max_angle: f32,
    pub detach_threshold: f32,
    pub kind: JointType,
}

#[derive(Debug, Clone, PartialEq)]
pub struct SkinPoint {
    pub vertex: Vec3,
    pub weights: [f32; 3],
    pub bones: [u8; 3],
}

#[derive(Debug, Clone, PartialEq)]
pub struct BBoxSpec {
    pub orientation: Affine,
    /// 8 corners, then centre, then joint point.
    pub points: Vec<SkinPoint>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct IkPart {
    pub graphics_transform: Affine,
    pub bbox: BBoxSpec,
    pub joints: Vec<Joint>,
    /// Renderable mesh id this panel drives.
    pub mesh_id: i32,
    pub first_driven: i32,
    pub num_driven: i32,
    pub first_tag: i32,
    pub num_tags: i32,
    /// `EBodyParts` value (1 = bonnet, 2 = ... see research notes).
    pub part_type: i32,
}

#[derive(Debug, Clone, PartialEq)]
pub struct GlassPane {
    pub normal: Vec3,
    pub corner_offsets: [Vec3; 4],
    pub point_index: [i16; 4],
    pub skin_to_control_point: [bool; 4],
    pub parent_part: i16,
    pub crack_sensor: i16,
    pub smash_sensor: i16,
    pub part_type: i32,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Locator {
    pub matrix: Affine,
    /// `ETagPointType` value (0 = centre of mass ... 56 = payload).
    pub tag_type: i32,
    pub ik_part: i16,
    pub skin_point: u8,
}

#[derive(Debug, Clone, PartialEq)]
pub struct WheelSpec {
    pub position: Vec3,
    pub scale: Vec3,
    pub tag_point_index: i32,
}

#[derive(Debug, Clone, PartialEq)]
pub struct DeformationSpec {
    pub version: i32,
    pub sensors: Vec<Sensor>,
    pub tags: Vec<TagPoint>,
    pub driven: Vec<DrivenPoint>,
    pub parts: Vec<IkPart>,
    pub glass: Vec<GlassPane>,
    pub generic_locators: Vec<Locator>,
    pub camera_locators: Vec<Locator>,
    pub light_locators: Vec<Locator>,
    pub handling_body_dimensions: Vec3,
    pub wheels: [WheelSpec; NUM_WHEELS],
    pub car_to_handling: Affine,
    pub spec_id: u8,
    pub num_vehicle_bodies: u8,
    pub num_graphics_parts: u8,
    pub com_offset: Vec3,
    pub mesh_offset: Vec3,
    pub rigid_body_offset: Vec3,
    pub collision_offset: Vec3,
    pub inertia_tensor: Vec3,
}

struct R<'a>(&'a [u8]);

impl R<'_> {
    fn bytes(&self, at: usize, n: usize) -> Result<&[u8], DeformError> {
        self.0.get(at..at + n).ok_or(DeformError::Short { at, need: n, have: self.0.len() })
    }
    fn u8(&self, at: usize) -> Result<u8, DeformError> {
        Ok(self.bytes(at, 1)?[0])
    }
    fn i16(&self, at: usize) -> Result<i16, DeformError> {
        Ok(i16::from_le_bytes(self.bytes(at, 2)?.try_into().unwrap()))
    }
    fn u32(&self, at: usize) -> Result<u32, DeformError> {
        Ok(u32::from_le_bytes(self.bytes(at, 4)?.try_into().unwrap()))
    }
    fn i32(&self, at: usize) -> Result<i32, DeformError> {
        Ok(self.u32(at)? as i32)
    }
    fn f32(&self, at: usize) -> Result<f32, DeformError> {
        Ok(f32::from_bits(self.u32(at)?))
    }
    fn v3(&self, at: usize) -> Result<Vec3, DeformError> {
        Ok([self.f32(at)?, self.f32(at + 4)?, self.f32(at + 8)?])
    }
    fn affine(&self, at: usize) -> Result<Affine, DeformError> {
        let mut m = [[0.0; 4]; 4];
        for (r, row) in m.iter_mut().enumerate() {
            for (c, v) in row.iter_mut().enumerate() {
                *v = self.f32(at + r * 16 + c * 4)?;
            }
        }
        Ok(m)
    }
    fn table(&self, what: &'static str, at: usize, count: usize, stride: usize) -> Result<(), DeformError> {
        if count == 0 {
            return Ok(()); // empty tables carry meaningless pointer values in some records
        }
        let end = count.checked_mul(stride).and_then(|b| b.checked_add(at));
        match end {
            Some(e) if e <= self.0.len() => Ok(()),
            _ => Err(DeformError::Table { what, at, count, stride, len: self.0.len() }),
        }
    }
}

const SENSOR_STRIDE: usize = 64;
const TAG_STRIDE: usize = 80;
const DRIVEN_STRIDE: usize = 32;
const PART_STRIDE: usize = 480;
const JOINT_STRIDE: usize = 64;
const GLASS_STRIDE: usize = 112;
const LOCATOR_STRIDE: usize = 80;
const SKIN_POINT_STRIDE: usize = 32;

const OFF_SENSORS: usize = 272;
const OFF_CAR_TO_HANDLING: usize = 1552;
const OFF_SPEC_ID: usize = 1616;

fn checked_count(what: &'static str, n: i32, limit: usize) -> Result<usize, DeformError> {
    if n < 0 || n as usize > limit {
        Err(DeformError::Index { what, index: n as i64, limit })
    } else {
        Ok(n as usize)
    }
}

fn parse_locators(r: &R, what: &'static str, at: usize) -> Result<Vec<Locator>, DeformError> {
    let n = checked_count(what, r.i32(at)?, 4096)?;
    let base = r.u32(at + 4)? as usize;
    r.table(what, base, n, LOCATOR_STRIDE)?;
    (0..n)
        .map(|i| {
            let o = base + i * LOCATOR_STRIDE;
            Ok(Locator { matrix: r.affine(o)?, tag_type: r.i32(o + 64)?, ik_part: r.i16(o + 68)?, skin_point: r.u8(o + 70)? })
        })
        .collect()
}

fn parse_skin_point(r: &R, o: usize) -> Result<SkinPoint, DeformError> {
    Ok(SkinPoint {
        vertex: r.v3(o)?,
        weights: [r.f32(o + 16)?, r.f32(o + 20)?, r.f32(o + 24)?],
        bones: [r.u8(o + 28)?, r.u8(o + 29)?, r.u8(o + 30)?],
    })
}

impl DeformationSpec {
    pub fn parse(d: &[u8]) -> Result<Self, DeformError> {
        let r = R(d);
        let version = r.i32(0)?;
        let tag_at = r.u32(4)? as usize;
        let n_tags = checked_count("tag points", r.i32(8)?, 4096)?;
        let drv_at = r.u32(12)? as usize;
        let n_drv = checked_count("driven points", r.i32(16)?, 4096)?;
        let ik_at = r.u32(20)? as usize;
        let n_ik = checked_count("ik parts", r.i32(24)?, 256)?;
        let gl_at = r.u32(28)? as usize;
        let n_gl = checked_count("glass panes", r.i32(32)?, 256)?;

        r.table("tag points", tag_at, n_tags, TAG_STRIDE)?;
        r.table("driven points", drv_at, n_drv, DRIVEN_STRIDE)?;
        r.table("ik parts", ik_at, n_ik, PART_STRIDE)?;
        r.table("glass panes", gl_at, n_gl, GLASS_STRIDE)?;

        let n_sensors = r.u8(OFF_SPEC_ID + 2)? as usize;
        if n_sensors > MAX_SENSORS {
            return Err(DeformError::Index { what: "sensors", index: n_sensors as i64, limit: MAX_SENSORS });
        }

        let sensors = (0..n_sensors)
            .map(|i| {
                let o = OFF_SENSORS + i * SENSOR_STRIDE;
                let mut limits = [0.0; NUM_DIRECTIONS];
                for (k, l) in limits.iter_mut().enumerate() {
                    *l = r.f32(o + 16 + k * 4)?;
                }
                let mut next = [0u8; NUM_DIRECTIONS];
                next.copy_from_slice(r.bytes(o + 44, NUM_DIRECTIONS)?);
                Ok(Sensor {
                    offset: r.v3(o)?,
                    limits,
                    radius: r.f32(o + 40)?,
                    next,
                    scene_index: r.u8(o + 50)?,
                    absorption_level: r.u8(o + 51)?,
                    next_boundary: [r.u8(o + 52)?, r.u8(o + 53)?],
                })
            })
            .collect::<Result<Vec<_>, DeformError>>()?;

        let tags = (0..n_tags)
            .map(|i| {
                let o = tag_at + i * TAG_STRIDE;
                let t = TagPoint {
                    offset_a: r.v3(o)?,
                    weight_a_lane: r.f32(o + 12)?,
                    offset_b: r.v3(o + 16)?,
                    weight_b_lane: r.f32(o + 28)?,
                    initial_position: r.v3(o + 32)?,
                    detach_threshold_lane: r.f32(o + 44)?,
                    weight_a: r.f32(o + 48)?,
                    weight_b: r.f32(o + 52)?,
                    detach_threshold_sq: r.f32(o + 56)?,
                    sensor_a: r.i16(o + 60)?,
                    sensor_b: r.i16(o + 62)?,
                    joint_index: r.u8(o + 64)? as i8,
                    skinned: r.u8(o + 65)? != 0,
                };
                for (what, s) in [("tag sensor a", t.sensor_a), ("tag sensor b", t.sensor_b)] {
                    if s < 0 || s as usize >= n_sensors.max(1) {
                        return Err(DeformError::Index { what, index: s as i64, limit: n_sensors });
                    }
                }
                Ok(t)
            })
            .collect::<Result<Vec<_>, DeformError>>()?;

        let driven = (0..n_drv)
            .map(|i| {
                let o = drv_at + i * DRIVEN_STRIDE;
                let p = DrivenPoint {
                    initial_position: r.v3(o)?,
                    distance_a: r.f32(o + 16)?,
                    distance_b: r.f32(o + 20)?,
                    tag_a: r.i16(o + 24)?,
                    tag_b: r.i16(o + 26)?,
                };
                for (what, t) in [("driven tag a", p.tag_a), ("driven tag b", p.tag_b)] {
                    if t < 0 || t as usize >= n_tags {
                        return Err(DeformError::Index { what, index: t as i64, limit: n_tags });
                    }
                }
                Ok(p)
            })
            .collect::<Result<Vec<_>, DeformError>>()?;

        let parts = (0..n_ik)
            .map(|i| {
                let o = ik_at + i * PART_STRIDE;
                let n_joints = checked_count("joints", r.i32(o + 452)?, 64)?;
                let joint_at = r.u32(o + 448)? as usize;
                if n_joints > 0 {
                    r.table("joints", joint_at, n_joints, JOINT_STRIDE)?;
                }
                let joints = (0..n_joints)
                    .map(|j| {
                        let jo = joint_at + j * JOINT_STRIDE;
                        Ok(Joint {
                            position: r.v3(jo)?,
                            axis: r.v3(jo + 16)?,
                            default_direction: r.v3(jo + 32)?,
                            max_angle: r.f32(jo + 48)?,
                            detach_threshold: r.f32(jo + 52)?,
                            kind: match r.u32(jo + 56)? {
                                0 => JointType::None,
                                1 => JointType::Hinge,
                                2 => JointType::BallAndSocket,
                                k => JointType::Other(k),
                            },
                        })
                    })
                    .collect::<Result<Vec<_>, DeformError>>()?;
                let bbox = BBoxSpec {
                    orientation: r.affine(o + 64)?,
                    points: (0..10).map(|k| parse_skin_point(&r, o + 128 + k * SKIN_POINT_STRIDE)).collect::<Result<_, _>>()?,
                };
                let part = IkPart {
                    graphics_transform: r.affine(o)?,
                    bbox,
                    joints,
                    mesh_id: r.i32(o + 456)?,
                    first_driven: r.i32(o + 460)?,
                    num_driven: r.i32(o + 464)?,
                    first_tag: r.i32(o + 468)?,
                    num_tags: r.i32(o + 472)?,
                    part_type: r.i32(o + 476)?,
                };
                if part.first_driven < 0 || part.num_driven < 0 || (part.first_driven + part.num_driven) as usize > n_drv {
                    return Err(DeformError::Index { what: "part driven window", index: (part.first_driven + part.num_driven) as i64, limit: n_drv });
                }
                if part.first_tag < 0 || part.num_tags < 0 || (part.first_tag + part.num_tags) as usize > n_tags {
                    return Err(DeformError::Index { what: "part tag window", index: (part.first_tag + part.num_tags) as i64, limit: n_tags });
                }
                Ok(part)
            })
            .collect::<Result<Vec<_>, DeformError>>()?;

        let glass = (0..n_gl)
            .map(|i| {
                let o = gl_at + i * GLASS_STRIDE;
                Ok(GlassPane {
                    normal: r.v3(o)?,
                    corner_offsets: [r.v3(o + 16)?, r.v3(o + 32)?, r.v3(o + 48)?, r.v3(o + 64)?],
                    point_index: [r.i16(o + 80)?, r.i16(o + 82)?, r.i16(o + 84)?, r.i16(o + 86)?],
                    skin_to_control_point: [r.u8(o + 88)? != 0, r.u8(o + 89)? != 0, r.u8(o + 90)? != 0, r.u8(o + 91)? != 0],
                    parent_part: r.i16(o + 92)?,
                    crack_sensor: r.i16(o + 94)?,
                    smash_sensor: r.i16(o + 96)?,
                    part_type: r.i32(o + 100)?,
                })
            })
            .collect::<Result<Vec<_>, DeformError>>()?;

        let wheels = {
            let w = |i: usize| -> Result<WheelSpec, DeformError> {
                let o = 80 + i * 48;
                Ok(WheelSpec { position: r.v3(o)?, scale: r.v3(o + 16)?, tag_point_index: r.i32(o + 32)? })
            };
            [w(0)?, w(1)?, w(2)?, w(3)?]
        };

        Ok(DeformationSpec {
            version,
            sensors,
            tags,
            driven,
            parts,
            glass,
            generic_locators: parse_locators(&r, "generic locators", 36)?,
            camera_locators: parse_locators(&r, "camera locators", 44)?,
            light_locators: parse_locators(&r, "light locators", 52)?,
            handling_body_dimensions: r.v3(64)?,
            wheels,
            car_to_handling: r.affine(OFF_CAR_TO_HANDLING)?,
            spec_id: r.u8(OFF_SPEC_ID)?,
            num_vehicle_bodies: r.u8(OFF_SPEC_ID + 1)?,
            num_graphics_parts: r.u8(OFF_SPEC_ID + 3)?,
            com_offset: r.v3(1632)?,
            mesh_offset: r.v3(1648)?,
            rigid_body_offset: r.v3(1664)?,
            collision_offset: r.v3(1680)?,
            inertia_tensor: r.v3(1696)?,
        })
    }

    /// A spec with no content, for tests of code that builds its own tables.
    #[doc(hidden)]
    pub fn empty_for_tests() -> Self {
        DeformationSpec {
            version: 1,
            sensors: vec![],
            tags: vec![],
            driven: vec![],
            parts: vec![],
            glass: vec![],
            generic_locators: vec![],
            camera_locators: vec![],
            light_locators: vec![],
            handling_body_dimensions: [1.0; 3],
            wheels: std::array::from_fn(|_| WheelSpec { position: [0.0; 3], scale: [1.0; 3], tag_point_index: -1 }),
            car_to_handling: [[0.0; 4]; 4],
            spec_id: 0,
            num_vehicle_bodies: 0,
            num_graphics_parts: 0,
            com_offset: [0.0; 3],
            mesh_offset: [0.0; 3],
            rigid_body_offset: [0.0; 3],
            collision_offset: [0.0; 3],
            inertia_tensor: [0.0; 3],
        }
    }

    /// Tag points owned by a part.
    pub fn part_tags(&self, part: usize) -> &[TagPoint] {
        let p = &self.parts[part];
        &self.tags[p.first_tag as usize..(p.first_tag + p.num_tags) as usize]
    }

    /// Driven points owned by a part.
    pub fn part_driven(&self, part: usize) -> &[DrivenPoint] {
        let p = &self.parts[part];
        &self.driven[p.first_driven as usize..(p.first_driven + p.num_driven) as usize]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn put_f32(d: &mut [u8], at: usize, v: f32) {
        d[at..at + 4].copy_from_slice(&v.to_le_bytes());
    }
    fn put_u32(d: &mut [u8], at: usize, v: u32) {
        d[at..at + 4].copy_from_slice(&v.to_le_bytes());
    }

    /// A small synthetic record: 2 sensors, 1 tag point, 1 driven point, 1 part with 1 joint.
    fn synthetic() -> Vec<u8> {
        let tag_at = 1712;
        let drv_at = tag_at + TAG_STRIDE;
        let ik_at = drv_at + DRIVEN_STRIDE;
        let joint_at = ik_at + PART_STRIDE;
        let gl_at = joint_at + JOINT_STRIDE;
        let loc_at = gl_at;
        let mut d = vec![0u8; loc_at + 16];
        put_u32(&mut d, 0, 1);
        put_u32(&mut d, 4, tag_at as u32);
        put_u32(&mut d, 8, 1);
        put_u32(&mut d, 12, drv_at as u32);
        put_u32(&mut d, 16, 1);
        put_u32(&mut d, 20, ik_at as u32);
        put_u32(&mut d, 24, 1);
        put_u32(&mut d, 28, gl_at as u32);
        put_u32(&mut d, 32, 0);
        for k in 0..3 {
            put_u32(&mut d, 36 + k * 8, 0);
            put_u32(&mut d, 40 + k * 8, loc_at as u32);
        }
        d[OFF_SPEC_ID + 2] = 2;
        // sensor 1
        let s1 = OFF_SENSORS + SENSOR_STRIDE;
        put_f32(&mut d, s1, -0.33);
        put_f32(&mut d, s1 + 16, 0.2);
        put_f32(&mut d, s1 + 40, 0.5);
        d[s1 + 44] = 1;
        d[s1 + 51] = 2;
        // tag point bound to sensors 0 and 1
        put_f32(&mut d, tag_at + 48, 0.5);
        put_f32(&mut d, tag_at + 52, 0.5);
        d[tag_at + 62] = 1;
        // driven point between tag 0 and tag 0
        put_f32(&mut d, drv_at + 16, 0.25);
        // part with one tag, one driven point and one hinge joint
        put_u32(&mut d, ik_at + 448, joint_at as u32);
        put_u32(&mut d, ik_at + 452, 1);
        put_u32(&mut d, ik_at + 464, 1);
        put_u32(&mut d, ik_at + 472, 1);
        put_u32(&mut d, ik_at + 476, 3);
        put_u32(&mut d, joint_at + 56, 1);
        put_f32(&mut d, joint_at + 48, 0.7);
        d
    }

    #[test]
    fn parses_a_synthetic_record() {
        let s = DeformationSpec::parse(&synthetic()).unwrap();
        assert_eq!(s.sensors.len(), 2);
        assert_eq!(s.sensors[1].offset[0], -0.33);
        assert_eq!(s.sensors[1].limits[0], 0.2);
        assert_eq!(s.sensors[1].next[0], 1);
        assert_eq!(s.sensors[1].absorption_level, 2);
        assert_eq!(s.tags.len(), 1);
        assert_eq!((s.tags[0].sensor_a, s.tags[0].sensor_b), (0, 1));
        assert_eq!(s.tags[0].weight_a + s.tags[0].weight_b, 1.0);
        assert_eq!(s.driven[0].distance_a, 0.25);
        assert_eq!(s.parts[0].part_type, 3);
        assert_eq!(s.parts[0].joints[0].kind, JointType::Hinge);
        assert_eq!(s.parts[0].joints[0].max_angle, 0.7);
        assert_eq!(s.part_tags(0).len(), 1);
        assert_eq!(s.part_driven(0).len(), 1);
    }

    #[test]
    fn rejects_truncated_and_out_of_range_data() {
        let d = synthetic();
        assert!(matches!(DeformationSpec::parse(&d[..100]), Err(DeformError::Table { .. } | DeformError::Short { .. })));
        let mut bad = d.clone();
        bad[1712 + 60] = 9; // tag sensor a = 9 with only 2 sensors
        assert!(matches!(DeformationSpec::parse(&bad), Err(DeformError::Index { what: "tag sensor a", .. })));
        let mut bad = d;
        put_u32(&mut bad, 24, 50_000);
        assert!(DeformationSpec::parse(&bad).is_err());
    }
}
