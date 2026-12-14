//! Traffic lane data and geometry, ported from the recomp's SharedClasses/Traffic.
//! Reads the retail PC 32-bit, little-endian offset format, without modifying the asset.
//! Resource version 44 is ARTIST; version 45 is the installed Ultimate Box payload.
//! Native C++ pointers are represented as checked offsets only during decoding.

pub mod behaviour;
pub mod avoidance;
pub mod graphics;
pub mod junctions;
pub mod lane;
pub mod motion;
pub mod random;
pub mod route;
pub mod spawn;
use glam::{Vec3, Vec4};

pub const TYPE_TRAFFIC: u32 = 0x10002;
pub const INVALID_HULL: u16 = 0xffff;
pub const INVALID_SECTION: u8 = 0xff;

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error("invalid traffic data: {0}")]
    Invalid(String),
    #[error(transparent)]
    Asset(#[from] assets::AssetError),
}
type Result<T> = std::result::Result<T, Error>;

struct Reader<'a>(&'a [u8]);
impl Reader<'_> {
    fn bytes(&self, o: usize, n: usize) -> Result<&[u8]> {
        let end = o
            .checked_add(n)
            .ok_or_else(|| Error::Invalid("offset overflow".into()))?;
        self.0.get(o..end).ok_or_else(|| {
            Error::Invalid(format!(
                "range {o:#x}..{end:#x} exceeds {} bytes",
                self.0.len()
            ))
        })
    }
    fn u8(&self, o: usize) -> Result<u8> {
        Ok(self.bytes(o, 1)?[0])
    }
    fn u16(&self, o: usize) -> Result<u16> {
        Ok(u16::from_le_bytes(self.bytes(o, 2)?.try_into().unwrap()))
    }
    fn u32(&self, o: usize) -> Result<u32> {
        Ok(u32::from_le_bytes(self.bytes(o, 4)?.try_into().unwrap()))
    }
    fn u64(&self, o: usize) -> Result<u64> {
        Ok(u64::from_le_bytes(self.bytes(o, 8)?.try_into().unwrap()))
    }
    fn f32(&self, o: usize) -> Result<f32> {
        let f = f32::from_bits(self.u32(o)?);
        if !f.is_finite() {
            return Err(Error::Invalid(format!("non-finite float at {o:#x}")));
        }
        Ok(f)
    }
    fn vec3(&self, o: usize) -> Result<Vec3> {
        Ok(Vec3::new(self.f32(o)?, self.f32(o + 4)?, self.f32(o + 8)?))
    }
    fn affine(&self, o: usize) -> Result<glam::Mat4> {
        // SIMD Vector3 lane padding is not a float, including NaN words in retail data.
        Ok(glam::Mat4::from_cols(
            self.vec3(o)?.extend(0.),
            self.vec3(o + 16)?.extend(0.),
            self.vec3(o + 32)?.extend(0.),
            self.vec3(o + 48)?.extend(1.),
        ))
    }
    fn array(&self, o: usize, n: usize, stride: usize) -> Result<()> {
        self.bytes(
            o,
            n.checked_mul(stride)
                .ok_or_else(|| Error::Invalid("array overflow".into()))?,
        )?;
        Ok(())
    }
    fn pointer(&self, o: usize) -> Result<usize> {
        Ok(self.u32(o)? as usize)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct LaneId {
    pub hull: u16,
    pub section: u8,
}
#[derive(Debug, Clone, Copy)]
pub struct Rung {
    pub left: Vec3,
    pub right: Vec3,
}
impl Rung {
    /// LaneRung::GetCentrePos / GetRightVector, BrnTrafficSection.cpp.
    pub fn centre(self) -> Vec3 {
        (self.right - self.left) * 0.5 + self.left
    }
    pub fn right(self) -> Vec3 {
        (self.right - self.left).normalize_or_zero()
    }
}
#[derive(Debug, Clone)]
pub struct Section {
    pub rung_offset: usize,
    pub rung_count: usize,
    pub stop_line_offset: u8,
    pub stop_line_count: u8,
    pub span: u8,
    pub forward: [Option<LaneId>; 3],
    pub backward: [Option<LaneId>; 3],
    pub turn_left_probability: u8,
    pub turn_right_probability: u8,
    pub neighbour_offset: u16,
    pub left_neighbour_count: u8,
    pub right_neighbour_count: u8,
    pub change_left_probability: u8,
    pub change_right_probability: u8,
    pub speed: f32,
    pub length: f32,
}
#[derive(Debug, Clone, Copy)]
pub struct SectionFlow {
    pub flow: u16,
    pub vehicles_per_minute: u16,
}
#[derive(Debug, Clone, Copy)]
pub struct Neighbour {
    pub section: u8,
    pub shared_length: u8,
    pub our_start: u8,
    pub their_start: u8,
}
impl Neighbour {
    pub fn convert_parameter(self, parameter: f32) -> f32 {
        parameter - self.our_start as f32 + self.their_start as f32
    }
}
#[derive(Debug, Clone)]
pub struct Hull {
    pub sections: Vec<Section>,
    pub rungs: Vec<Rung>,
    pub cumulative_lengths: Vec<f32>,
    pub flows: Vec<SectionFlow>,
    pub neighbours: Vec<Neighbour>,
    pub stop_lines: Vec<u16>,
    pub asset_ids: Vec<u8>,
    pub parked: Vec<StaticVehicle>,
}
#[derive(Debug, Clone, Copy)]
pub struct StaticVehicle {
    pub matrix: glam::Mat4,
    pub flow: u16,
    pub exists_chance: u8,
    pub flags: u8,
}
impl StaticVehicle {
    /// StaticVehicles_CreateNewVehicles @82722CD4..82722D20: authored records
    /// are raised one metre. Lower along the car's own up axis before spawning.
    /// Keep the raw record unchanged for FillNewHull's source proximity tests.
    pub fn spawn_matrix(&self) -> glam::Mat4 {
        let mut matrix=self.matrix;
        matrix.w_axis-=matrix.y_axis;
        matrix
    }
}
#[derive(Debug, Clone)]
pub struct Flow {
    pub types: Vec<u16>,
    pub cumulative_probability: Vec<u8>,
}
impl Flow {
    /// PickVehicleToSpawn @0x827235F8's byte-roll selection. An uncovered roll returns
    /// literal type zero (distinct from its unacceptable-vehicle fallback).
    pub fn pick(&self, roll: u8) -> u16 {
        self.cumulative_probability
            .iter()
            .position(|&p| roll <= p)
            .map_or(0, |i| self.types[i])
    }
}
#[derive(Debug, Clone, Copy)]
pub struct VehicleType {
    pub trailer_flow: u16,
    pub flags: u8,
    pub class: u8,
    pub dirt: u8,
    pub asset: u8,
    pub traits: u8,
    pub wheel_radius: f32,
    pub suspension_roll: f32,
    pub suspension_pitch: f32,
    pub suspension_travel: f32,
    pub mass: f32,
}
#[derive(Debug, Clone, Copy)]
pub struct Traits {
    pub swerving: f32,
    pub acceleration: f32,
    pub cutting_up: u8,
    pub tailgating: u8,
    pub patience: u8,
    pub tantrum_attack: u8,
    pub tantrum_stop: u8,
}
#[derive(Debug, Clone)]
pub struct Pvs {
    pub min: Vec3,
    pub cell_size: Vec3,
    pub reciprocal_size: Vec3,
    pub cells_x: usize,
    pub cells_z: usize,
    pub cells: Vec<Vec<u16>>,
}
impl Pvs {
    /// The cell grid stays in file coordinates; a turned world (`assets::flip`) is looked up unturned.
    pub fn indices_for_point(&self, pos: Vec3) -> (usize, usize) {
        self.file_indices(assets::flip::vec3(pos))
    }
    fn file_indices(&self, pos: Vec3) -> (usize, usize) {
        let q = (pos - self.min) * self.reciprocal_size;
        (
            (q.x as isize).clamp(0, self.cells_x as isize - 1) as usize,
            (q.z as isize).clamp(0, self.cells_z as isize - 1) as usize,
        )
    }
    /// UpdateRaceCarHulls @0x82721460's offline sim-box rectangle, then the
    /// ascending set order used by RecalculateActiveHulls. Default radius is 195 m.
    /// These are the cell hulls themselves; GetHullPvs lists their neighbouring hulls.
    pub fn hulls_for_box(&self, centre: Vec3, radius: f32) -> Vec<u16> {
        assert!(radius.is_finite() && radius >= 0.);
        let centre = assets::flip::vec3(centre);
        let (min_x, min_z) = self.file_indices(centre - Vec3::splat(radius));
        let (max_x, max_z) = self.file_indices(centre + Vec3::splat(radius));
        let mut hulls = Vec::new();
        for x in min_x..=max_x {
            for z in min_z..=max_z {
                hulls.push((z * self.cells_x + x) as u16);
            }
        }
        hulls.sort_unstable();
        hulls
    }
    /// Traffic PVS cells are sets of eight u16 hulls, not the world graphics PVS.
    pub fn hulls_at(&self, pos: Vec3) -> &[u16] {
        // Pvs::GetHullIndexForPoint @0x827106B8: truncate then clamp both axes.
        let (x, z) = self.indices_for_point(pos);
        &self.cells[z * self.cells_x + x]
    }
}
#[derive(Debug, Clone)]
pub struct TrafficData {
    pub version: u8,
    pub hulls: Vec<Hull>,
    pub flows: Vec<Flow>,
    pub vehicle_types: Vec<VehicleType>,
    pub assets: Vec<u64>,
    pub traits: Vec<Traits>,
    pub paint: Vec<Vec4>,
    pub pvs: Pvs,
}

impl TrafficData {
    pub fn load(inst: &assets::Install) -> Result<Self> {
        let file = inst
            .file_index("B5TRAFFIC.BNDL")
            .ok_or_else(|| Error::Invalid("B5TRAFFIC.BNDL missing".into()))?;
        let id = inst
            .ids_of_type(file, TYPE_TRAFFIC)?
            .first()
            .copied()
            .ok_or_else(|| Error::Invalid("traffic resource missing".into()))?;
        Self::parse(&inst.load(id, Some(file))?.main)
    }
    pub fn lane(&self, id: LaneId) -> Option<(&Hull, &Section)> {
        let h = self.hulls.get(id.hull as usize)?;
        Some((h, h.sections.get(id.section as usize)?))
    }
    pub fn parse(data: &[u8]) -> Result<Self> {
        let r = Reader(data);
        r.bytes(0, 0x170)?;
        let version = r.u8(0)?;
        if !matches!(version, 44 | 45) {
            return Err(Error::Invalid(format!(
                "unsupported traffic version {version}"
            )));
        }
        if r.u32(4)? as usize != data.len() {
            return Err(Error::Invalid(
                "declared size differs from resource block".into(),
            ));
        }
        let nh = r.u16(2)? as usize;
        let nf = r.u16(0x14)? as usize;
        let nv = r.u16(0x16)? as usize;
        let na = r.u8(0x18)? as usize;
        let nt = r.u8(0x19)? as usize;
        let (ht, ft, vt, vu, at, tt) = (
            r.pointer(0xc)?,
            r.pointer(0x10)?,
            r.pointer(0x2c)?,
            r.pointer(0x30)?,
            r.pointer(0x34)?,
            r.pointer(0x38)?,
        );
        r.array(ht, nh, 4)?;
        r.array(ft, nf, 4)?;
        r.array(vt, nv, 8)?;
        r.array(vu, nv, 20)?;
        r.array(at, na, 8)?;
        r.array(tt, nt, 16)?;
        let assets = (0..na).map(|i| r.u64(at + i * 8)).collect::<Result<_>>()?;
        let mut traits = Vec::with_capacity(nt);
        for i in 0..nt {
            let o = tt + i * 16;
            traits.push(Traits {
                swerving: r.f32(o)?,
                acceleration: r.f32(o + 4)?,
                cutting_up: r.u8(o + 8)?,
                tailgating: r.u8(o + 9)?,
                patience: r.u8(o + 10)?,
                tantrum_attack: r.u8(o + 11)?,
                tantrum_stop: r.u8(o + 12)?,
            });
        }
        let mut vehicle_types = Vec::with_capacity(nv);
        for i in 0..nv {
            let (o, u) = (vt + i * 8, vu + i * 20);
            let v = VehicleType {
                trailer_flow: r.u16(o)?,
                flags: r.u8(o + 2)?,
                class: r.u8(o + 3)?,
                dirt: r.u8(o + 4)?,
                asset: r.u8(o + 5)?,
                traits: r.u8(o + 6)?,
                wheel_radius: r.f32(u)?,
                suspension_roll: r.f32(u + 4)?,
                suspension_pitch: r.f32(u + 8)?,
                suspension_travel: r.f32(u + 12)?,
                mass: r.f32(u + 16)?,
            };
            if v.asset as usize >= na
                || v.traits as usize >= nt
                || v.mass <= 0.0
                || v.wheel_radius <= 0.0
            {
                return Err(Error::Invalid(format!("invalid vehicle type {i}")));
            }
            vehicle_types.push(v);
        }
        let mut flows = Vec::with_capacity(nf);
        for i in 0..nf {
            let o = r.pointer(ft + i * 4)?;
            r.bytes(o, 12)?;
            let n = r.u8(o + 8)? as usize;
            let (ids, probs) = (r.pointer(o)?, r.pointer(o + 4)?);
            r.array(ids, n, 2)?;
            r.array(probs, n, 1)?;
            let types = (0..n)
                .map(|j| r.u16(ids + j * 2))
                .collect::<Result<Vec<_>>>()?;
            let cumulative_probability = r.bytes(probs, n)?.to_vec();
            if types.is_empty()
                || types.iter().any(|&v| v as usize >= nv)
                || cumulative_probability.windows(2).any(|w| w[0] > w[1])
            {
                return Err(Error::Invalid(format!("invalid flow {i}")));
            }
            flows.push(Flow {
                types,
                cumulative_probability,
            });
        }
        let mut hulls = Vec::with_capacity(nh);
        for i in 0..nh {
            let h = r.pointer(ht + i * 4)?;
            r.bytes(h, 0x50)?;
            let ns = r.u8(h)? as usize;
            let nr = r.u16(h + 8)? as usize;
            let (st, rt, lt, nb, fl, sl) = (
                r.pointer(h + 0x10)?,
                r.pointer(h + 0x14)?,
                r.pointer(h + 0x18)?,
                r.pointer(h + 0x1c)?,
                r.pointer(h + 0x28)?,
                r.pointer(h + 0x30)?,
            );
            let nn = r.u8(h + 4)? as usize;
            let nstop = r.u8(h + 3)? as usize;
            r.array(st, ns, 48)?;
            r.array(rt, nr, 32)?;
            r.array(lt, nr, 4)?;
            r.array(fl, ns, 4)?;
            r.array(nb, nn, 4)?;
            r.array(sl, nstop, 2)?;
            let mut rungs = Vec::with_capacity(nr);
            for j in 0..nr {
                rungs.push(Rung {
                    left: assets::flip::vec3(r.vec3(rt + j * 32)?),
                    right: assets::flip::vec3(r.vec3(rt + j * 32 + 16)?),
                });
            }
            let cumulative_lengths = (0..nr)
                .map(|j| r.f32(lt + j * 4))
                .collect::<Result<Vec<_>>>()?;
            let mut sections = Vec::with_capacity(ns);
            let mut section_flows = Vec::with_capacity(ns);
            for j in 0..ns {
                let o = st + j * 48;
                let links = |ho, so| -> Result<[Option<LaneId>; 3]> {
                    let mut a = [None; 3];
                    for (k, v) in a.iter_mut().enumerate() {
                        let hull = r.u16(o + ho + k * 2)?;
                        let section = r.u8(o + so + k)?;
                        if section != INVALID_SECTION {
                            if hull as usize >= nh {
                                return Err(Error::Invalid("lane link hull out of range".into()));
                            }
                            *v = Some(LaneId { hull, section });
                        }
                    }
                    Ok(a)
                };
                let s = Section {
                    rung_offset: r.u32(o)? as usize,
                    rung_count: r.u8(o + 4)? as usize,
                    stop_line_offset: r.u8(o + 5)?,
                    stop_line_count: r.u8(o + 6)?,
                    span: r.u8(o + 7)?,
                    forward: links(8, 0x14)?,
                    backward: links(0xe, 0x17)?,
                    turn_left_probability: r.u8(o + 0x1a)?,
                    turn_right_probability: r.u8(o + 0x1b)?,
                    neighbour_offset: r.u16(o + 0x1c)?,
                    left_neighbour_count: r.u8(o + 0x1e)?,
                    right_neighbour_count: r.u8(o + 0x1f)?,
                    change_left_probability: r.u8(o + 0x20)?,
                    change_right_probability: r.u8(o + 0x21)?,
                    speed: r.f32(o + 0x24)?,
                    length: r.f32(o + 0x28)?,
                };
                if s.rung_count < 2
                    || s.rung_offset
                        .checked_add(s.rung_count)
                        .is_none_or(|end| end > nr)
                    || s.length <= 0.0
                    || s.speed < 0.0
                {
                    return Err(Error::Invalid(format!("invalid lane {i}:{j}")));
                }
                let lengths = &cumulative_lengths[s.rung_offset..s.rung_offset + s.rung_count];
                if lengths.windows(2).any(|w| w[1] <= w[0])
                    || (lengths[s.rung_count - 1] - s.length).abs() > 0.01
                {
                    return Err(Error::Invalid(format!("invalid rung lengths {i}:{j}")));
                }
                let neighbour_count =
                    s.left_neighbour_count as usize + s.right_neighbour_count as usize;
                if (neighbour_count > 0 && s.neighbour_offset as usize + neighbour_count > nn)
                    || (s.stop_line_count > 0
                        && s.stop_line_offset as usize + s.stop_line_count as usize > nstop)
                {
                    return Err(Error::Invalid(format!("lane tables out of range {i}:{j}")));
                }
                sections.push(s);
                let flow = r.u16(fl + j * 4)?;
                if flow != 0xffff && flow as usize >= nf {
                    return Err(Error::Invalid("section flow out of range".into()));
                }
                section_flows.push(SectionFlow {
                    flow,
                    vehicles_per_minute: r.u16(fl + j * 4 + 2)?,
                });
            }
            let neighbours = (0..nn)
                .map(|j| {
                    let o = nb + j * 4;
                    Ok(Neighbour {
                        section: r.u8(o)?,
                        shared_length: r.u8(o + 1)?,
                        our_start: r.u8(o + 2)?,
                        their_start: r.u8(o + 3)?,
                    })
                })
                .collect::<Result<Vec<_>>>()?;
            let stop_lines = (0..nstop)
                .map(|j| r.u16(sl + j * 2))
                .collect::<Result<Vec<_>>>()?;
            let asset_ids = r.bytes(h + 0x40, r.u8(h + 6)? as usize)?.to_vec();
            if asset_ids.len() > 16 || asset_ids.iter().any(|&a| a as usize >= na) {
                return Err(Error::Invalid("hull asset table invalid".into()));
            }
            let np = r.u8(h + 5)? as usize;
            let parked_at = r.pointer(h + 0x24)?;
            r.array(parked_at, np, 80)?;
            let mut parked = Vec::with_capacity(np);
            for j in 0..np {
                let o = parked_at + j * 80;
                // Matrix44Affine stores Vector3 axes in 16-byte lanes. Their fourth
                // words are padding (including 0xffffffff in real PC records), not floats.
                let matrix = assets::flip::mat4(r.affine(o)?);
                let flow = r.u16(o + 0x40)?;
                if flow as usize >= nf {
                    return Err(Error::Invalid("parked traffic flow out of range".into()));
                }
                parked.push(StaticVehicle {
                    matrix,
                    flow,
                    exists_chance: r.u8(o + 0x42)?,
                    flags: r.u8(o + 0x43)?,
                });
            }
            hulls.push(Hull {
                sections,
                rungs,
                cumulative_lengths,
                flows: section_flows,
                neighbours,
                stop_lines,
                asset_ids,
                parked,
            });
        }
        for (i, h) in hulls.iter().enumerate() {
            for (j, s) in h.sections.iter().enumerate() {
                for l in s.forward.iter().chain(&s.backward).flatten() {
                    if l.section as usize >= hulls[l.hull as usize].sections.len() {
                        return Err(Error::Invalid(format!("bad link from lane {i}:{j}")));
                    }
                }
            }
        }
        let p = r.pointer(8)?;
        r.bytes(p, 0x40)?;
        let (nx, nz, nc, cells) = (
            r.u32(p + 0x30)? as usize,
            r.u32(p + 0x34)? as usize,
            r.u32(p + 0x38)? as usize,
            r.pointer(p + 0x3c)?,
        );
        if nx == 0 || nz == 0 || nx.checked_mul(nz) != Some(nc) || nc != nh {
            return Err(Error::Invalid("invalid PVS dimensions".into()));
        }
        r.array(cells, nc, 20)?;
        let mut sets = Vec::with_capacity(nc);
        for i in 0..nc {
            let o = cells + i * 20;
            let n = r.u32(o + 16)? as usize;
            if n > 8 {
                return Err(Error::Invalid("PVS set exceeds eight hulls".into()));
            }
            let set = (0..n)
                .map(|j| r.u16(o + j * 2))
                .collect::<Result<Vec<_>>>()?;
            if set.iter().any(|&h| h as usize >= nh) {
                return Err(Error::Invalid("PVS hull out of range".into()));
            }
            sets.push(set);
        }
        let pvs = Pvs {
            min: r.vec3(p)?,
            cell_size: r.vec3(p + 16)?,
            reciprocal_size: r.vec3(p + 32)?,
            cells_x: nx,
            cells_z: nz,
            cells: sets,
        };
        let np = r.u8(0x168)? as usize;
        let colors = r.pointer(0x16c)?;
        r.array(colors, np, 16)?;
        let paint = (0..np)
            .map(|i| {
                let o = colors + i * 16;
                Ok(r.vec3(o)?.extend(r.f32(o + 12)?))
            })
            .collect::<Result<_>>()?;
        Ok(Self {
            version,
            hulls,
            flows,
            vehicle_types,
            assets,
            traits,
            paint,
            pvs,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn active_rectangle_includes_current_hull_even_when_neighbour_set_does_not() {
        let p = Pvs {
            min: Vec3::ZERO,
            cell_size: Vec3::splat(100.),
            reciprocal_size: Vec3::splat(0.01),
            cells_x: 3,
            cells_z: 3,
            cells: vec![vec![]; 9],
        };
        assert_eq!(p.hulls_for_box(Vec3::new(150., 0., 150.), 0.), vec![4]);
        assert_eq!(
            p.hulls_for_box(Vec3::new(150., 0., 150.), 60.),
            vec![0, 1, 2, 3, 4, 5, 6, 7, 8]
        );
        assert_eq!(p.indices_for_point(Vec3::new(-100., 0., 999.)), (0, 2));
    }
    #[test]
    fn affine_padding_can_be_nan_without_corrupting_xyz() {
        let mut b = vec![0xff; 64];
        for (row, values) in [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.], [12., 34., 56.]]
            .iter()
            .enumerate()
        {
            for (axis, value) in values.iter().enumerate() {
                b[row * 16 + axis * 4..row * 16 + axis * 4 + 4]
                    .copy_from_slice(&f32::to_le_bytes(*value));
            }
        }
        let matrix = Reader(&b).affine(0).unwrap();
        assert!(matrix.is_finite());
        assert_eq!(
            matrix.transform_point3(Vec3::ZERO),
            Vec3::new(12., 34., 56.)
        );
        assert_eq!(matrix.transform_vector3(Vec3::Z), Vec3::Z);
        b[0..4].copy_from_slice(&f32::NAN.to_le_bytes());
        assert!(Reader(&b).affine(0).is_err());
    }
    #[test]
    fn arbitrary_short_data_is_an_error_not_a_panic() {
        for n in 0..0x170 {
            assert!(TrafficData::parse(&vec![0; n]).is_err());
        }
    }
    #[test]
    fn flow_boundaries_are_inclusive_and_uncovered_roll_is_zero() {
        let f = Flow {
            types: vec![4, 7],
            cumulative_probability: vec![100, 200],
        };
        assert_eq!(f.pick(100), 4);
        assert_eq!(f.pick(101), 7);
        assert_eq!(f.pick(200), 7);
        assert_eq!(f.pick(201), 0);
    }
    #[test]
    fn malformed_size_and_unknown_version_are_rejected() {
        let mut b = vec![0; 0x170];
        b[0] = 44;
        assert!(TrafficData::parse(&b).is_err());
        b[0] = 46;
        assert!(TrafficData::parse(&b).is_err());
    }
}

