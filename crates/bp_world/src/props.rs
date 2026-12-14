//! Authored prop data, independent of visibility and graphics residency.
use anyhow::{ensure, Context, Result};
use assets::{Install, Loaded};
use glam::{Mat3, Vec3};
use std::collections::BTreeMap;

pub const TYPE_PHYSICS: u32 = 0x1000f;
pub const TYPE_GRAPHICS: u32 = 0x10010;
pub const TYPE_PLACEMENTS: u32 = 0x10011;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Respawn {
    Ordinary,
    Never,
    Changed,
}
/// rwcollision Volume's type-specific union. `radius` is sphere/capsule radius;
/// for box/cylinder it is Minkowski fatness, not an extra box half-extent.
#[derive(Debug, Clone, PartialEq)]
pub enum PropShape {
    Sphere {
        radius: f32,
    },
    Capsule {
        half_height: f32,
        radius: f32,
    },
    Box {
        half_extents: [f32; 3],
        fatness: f32,
    },
    Cylinder {
        half_height: f32,
        inner_radius: f32,
        fatness: f32,
    },
}
/// One authored primitive, in the parent prop/fragment's local frame. The
/// matrix's x/y/z rows are basis vectors; its fourth row is translation.
#[derive(Debug, Clone, PartialEq)]
pub struct PropVolume {
    pub transform: [f32; 16],
    pub shape: PropShape,
    pub flags: u32,
    pub group_id: u32,
    pub surface_id: u32,
}
impl PropVolume {
    /// VOLUMEFLAG_ISENABLED is bit0; other flags are retained for primitive dispatch.
    pub fn enabled(&self) -> bool {
        self.flags & 1 != 0
    }
}
#[derive(Debug, Clone)]
pub struct PropPartType {
    pub offset: [f32; 3],
    pub inertia: [f32; 3],
    pub mass: f32,
    pub radius: f32,
    pub bounds_center: [f32; 3],
    pub half_extents: [f32; 3],
    pub volumes: Vec<PropVolume>,
}
#[derive(Debug, Clone)]
pub struct PropType {
    pub id: u32,
    pub resource: u64,
    pub graphics_id: u32,
    pub joint_locator: [f32; 3],
    pub com: [f32; 3],
    pub inertia: [f32; 3],
    pub mass: f32,
    pub radius: f32,
    pub max_angle_cos: f32,
    pub lean_threshold: f32,
    pub move_threshold: f32,
    pub smash_threshold: f32,
    pub max_state: u8,
    pub joint_type: u8,
    pub extra_info: u8,
    pub bounds_center: [f32; 3],
    pub half_extents: [f32; 3],
    pub volumes: Vec<PropVolume>,
    pub parts: Vec<PropPartType>,
}
#[derive(Debug, Clone, PartialEq)]
pub struct PropPlacement {
    pub zone: u16,
    pub index: u32,
    pub instance: u32,
    pub type_id: u32,
    pub flags: u8,
    pub alternative_type: u16,
    pub respawn: Respawn,
    pub matrix: [f32; 16],
    pub file: u32,
    pub model: Option<u64>,
    pub part_models: Vec<Option<u64>>,
    pub alternative_model: Option<u64>,
    pub alternative_part_models: Vec<Option<u64>>,
    pub rotation: u8,
    pub min_angle: u8,
    pub max_angle: u8,
}
#[derive(Debug, Clone, Default)]
pub struct PropCatalog {
    pub types: BTreeMap<u32, PropType>,
    pub placements: Vec<PropPlacement>,
    pub unsupported_volumes: usize,
}

struct Read<'a>(&'a [u8]);
impl Read<'_> {
    fn bytes(&self, o: usize, n: usize) -> Result<&[u8]> {
        self.0
            .get(o..o.checked_add(n).context("prop range overflow")?)
            .context("truncated prop resource")
    }
    fn u32(&self, o: usize) -> Result<u32> {
        Ok(u32::from_le_bytes(self.bytes(o, 4)?.try_into()?))
    }
    fn u16(&self, o: usize) -> Result<u16> {
        Ok(u16::from_le_bytes(self.bytes(o, 2)?.try_into()?))
    }
    fn u8(&self, o: usize) -> Result<u8> {
        Ok(self.bytes(o, 1)?[0])
    }
    fn u64(&self, o: usize) -> Result<u64> {
        Ok(u64::from_le_bytes(self.bytes(o, 8)?.try_into()?))
    }
    fn float(&self, o: usize) -> Result<f32> {
        let f = f32::from_bits(self.u32(o)?);
        ensure!(f.is_finite(), "nonfinite prop float @{o:#x}");
        Ok(f)
    }
    fn vec(&self, o: usize) -> Result<[f32; 3]> {
        Ok([self.float(o)?, self.float(o + 4)?, self.float(o + 8)?])
    }
    fn matrix(&self, o: usize) -> Result<[f32; 16]> {
        let mut m = [0.; 16];
        for i in 0..16 {
            m[i] = self.float(o + i * 4)?;
        }
        Ok(m)
    }
}

/// Broadphase envelope only. Final contacts must use `PropVolume` primitives.
fn bounds(r: &Read, at: usize, count: u8, unsupported: &mut usize) -> Result<([f32; 3], [f32; 3])> {
    let mut lo = Vec3::splat(f32::INFINITY);
    let mut hi = Vec3::splat(f32::NEG_INFINITY);
    for i in 0..count as usize {
        let o = at + i * 96;
        r.bytes(o, 96)?;
        if r.u32(o + 92)? & 1 == 0 {
            continue;
        }
        let kind = r.u32(o + 64)?;
        let radius = r.float(o + 80)?.abs();
        let rot = Mat3::from_cols(
            Vec3::from(r.vec(o)?),
            Vec3::from(r.vec(o + 16)?),
            Vec3::from(r.vec(o + 32)?),
        );
        let extent = match kind {
            1 => Vec3::splat(radius),
            2 => rot.z_axis.abs() * r.float(o + 68)?.abs() + Vec3::splat(radius),
            4 => {
                let h = Vec3::from(r.vec(o + 68)?).abs();
                rot.x_axis.abs() * h.x
                    + rot.y_axis.abs() * h.y
                    + rot.z_axis.abs() * h.z
                    + Vec3::splat(radius)
            }
            5 => {
                let axis = rot.z_axis.normalize_or_zero();
                let a = axis.to_array();
                let radial = Vec3::from_array(a.map(|x| (1. - x * x).max(0.).sqrt()));
                axis.abs() * r.float(o + 68)?.abs()
                    + radial * r.float(o + 72)?.abs()
                    + Vec3::splat(radius)
            }
            _ => {
                *unsupported += 1;
                continue;
            }
        };
        let centre = Vec3::from(r.vec(o + 48)?);
        lo = lo.min(centre - extent);
        hi = hi.max(centre + extent);
    }
    if !lo.is_finite() {
        return Ok(([0.; 3], [0.; 3]));
    }
    Ok((((lo + hi) * 0.5).to_array(), ((hi - lo) * 0.5).to_array()))
}

/// PropTypeData/PropPartTypeData store a contiguous 96-byte rwcollision volume
/// array. The on-disk +0x40 descriptor slot holds the primitive enum. Source:
/// CollisionVolume.hpp union and Capsule/CylinderVolume::CreateGPInstance.
fn volumes(r: &Read, at: usize, count: u8) -> Result<Vec<PropVolume>> {
    let mut out = Vec::with_capacity(count as usize);
    for i in 0..count as usize {
        let o = at
            .checked_add(i * 96)
            .context("prop volume offset overflow")?;
        r.bytes(o, 96)?;
        let kind = r.u32(o + 64)?;
        if !matches!(kind, 1 | 2 | 4 | 5) {
            continue;
        }
        let radius = r.float(o + 80)?;
        ensure!(radius >= 0.0, "negative authored volume radius @{o:#x}");
        let shape = match kind {
            1 => PropShape::Sphere { radius },
            2 => {
                let half_height = r.float(o + 68)?;
                ensure!(half_height >= 0.0, "negative capsule half-height @{o:#x}");
                PropShape::Capsule {
                    half_height,
                    radius,
                }
            }
            4 => {
                let half_extents = r.vec(o + 68)?;
                ensure!(
                    half_extents.iter().all(|v| *v >= 0.0),
                    "negative box half-extent @{o:#x}"
                );
                PropShape::Box {
                    half_extents,
                    fatness: radius,
                }
            }
            5 => {
                let half_height = r.float(o + 68)?;
                let inner_radius = r.float(o + 72)?;
                ensure!(
                    half_height >= 0.0 && inner_radius >= 0.0,
                    "negative cylinder dimensions @{o:#x}"
                );
                PropShape::Cylinder {
                    half_height,
                    inner_radius,
                    fatness: radius,
                }
            }
            _ => unreachable!(),
        };
        out.push(PropVolume {
            transform: r.matrix(o)?,
            shape,
            group_id: r.u32(o + 84)?,
            surface_id: r.u32(o + 88)?,
            flags: r.u32(o + 92)?,
        });
    }
    Ok(out)
}

/// Retail Ultimate Box PC uses 32-bit offset slots, even on this 64-bit host.
/// This is deliberately separate from the decomp porter's widened resource layout.
pub fn parse_physics(data: &[u8]) -> Result<PropCatalog> {
    let r = Read(data);
    r.bytes(0, 0x2c94)?;
    let nt = r.u32(0)? as usize;
    let nv = r.u32(4)? as usize;
    let np = r.u32(8)? as usize;
    ensure!(
        nt <= 500 && np <= 300 && nv <= 2048,
        "invalid prop physics table counts"
    );
    let mut out = PropCatalog::default();
    // Arena starts at 0x2ca0 in the original PC32 resource. A widened blob cannot
    // be interpreted with these offsets and must fail clearly.
    if nt > 0 {
        ensure!(
            r.u32(16)? as usize >= 0x2ca0 && r.u32(20)? as usize >= 0x2ca0,
            "unsupported widened prop physics layout"
        );
    }
    for i in 0..nt {
        let o = r.u32(16 + i * 4)? as usize;
        r.bytes(o, 0x61)?;
        let num_parts = r.u8(o + 93)?;
        let part_at = r.u32(o + 64)? as usize;
        let type_volumes = volumes(&r, r.u32(o + 60)? as usize, r.u8(o + 94)?)?;
        let (bounds_center, half_extents) = bounds(
            &r,
            r.u32(o + 60)? as usize,
            r.u8(o + 94)?,
            &mut out.unsupported_volumes,
        )?;
        let mut parts = Vec::new();
        for j in 0..num_parts as usize {
            let p = part_at + j * 48;
            r.bytes(p, 48)?;
            let (c, h) = bounds(
                &r,
                r.u32(p + 36)? as usize,
                r.u8(p + 44)?,
                &mut out.unsupported_volumes,
            )?;
            parts.push(PropPartType {
                offset: r.vec(p)?,
                inertia: r.vec(p + 16)?,
                mass: r.float(p + 32)?,
                radius: r.float(p + 40)?,
                bounds_center: c,
                half_extents: h,
                volumes: volumes(&r, r.u32(p + 36)? as usize, r.u8(p + 44)?)?,
            });
        }
        out.types.insert(
            i as u32,
            PropType {
                id: i as u32,
                resource: r.u64(o + 48)?,
                graphics_id: r.u32(o + 88)?,
                joint_locator: r.vec(o)?,
                com: r.vec(o + 16)?,
                inertia: r.vec(o + 32)?,
                mass: r.float(o + 56)?,
                radius: r.float(o + 68)?,
                max_angle_cos: r.float(o + 72)?,
                lean_threshold: r.float(o + 76)?,
                move_threshold: r.float(o + 80)?,
                smash_threshold: r.float(o + 84)?,
                max_state: r.u8(o + 92)?,
                joint_type: r.u8(o + 95)?,
                extra_info: r.u8(o + 96)?,
                bounds_center,
                half_extents,
                volumes: type_volumes,
                parts,
            },
        );
    }
    Ok(out)
}

#[derive(Default)]
struct Graphics {
    models: BTreeMap<u32, u64>,
    parts: BTreeMap<u32, BTreeMap<u32, u64>>,
}
fn graphics(l: &Loaded) -> Result<Graphics> {
    let r = Read(&l.main);
    r.bytes(0, 24)?;
    let mut out = Graphics::default();
    let (n, p) = (r.u32(8)? as usize, r.u32(16)? as usize);
    let (np, pp) = (r.u32(12)? as usize, r.u32(20)? as usize);
    ensure!(n <= 500 && np <= 300, "invalid graphics counts");
    for i in 0..n {
        let o = p + i * 12;
        r.bytes(o, 12)?;
        if let Some((model, _)) = l.imports.iter().find(|(_, off)| *off as usize == o + 4) {
            out.models.insert(r.u32(o)?, *model);
        }
    }
    for i in 0..np {
        let o = pp + i * 12;
        r.bytes(o, 12)?;
        if let Some((model, _)) = l.imports.iter().find(|(_, off)| *off as usize == o + 8) {
            out.parts
                .entry(r.u32(o)?)
                .or_default()
                .insert(r.u32(o + 4)?, *model);
        }
    }
    Ok(out)
}

fn placements(l: &Loaded, g: &Graphics) -> Result<Vec<PropPlacement>> {
    let r = Read(&l.main);
    r.bytes(0, 28)?;
    let cells = r.u32(0)? as usize;
    let nc = r.u8(4)? as usize;
    let at = r.u32(8)? as usize;
    let count = r.u32(20)? as usize;
    let zone = r.u16(24)?;
    ensure!(count <= 16384, "prop zone exceeds entity ID capacity");
    r.bytes(
        at,
        count.checked_mul(80).context("placement count overflow")?,
    )?;
    let mut respawn = vec![Respawn::Ordinary; count];
    let mut covered = vec![false; count];
    for i in 0..nc {
        let o = cells + i * 12;
        r.bytes(o, 12)?;
        let start = r.u16(o + 4)? as usize;
        let n = r.u16(o + 6)? as usize;
        let changed = r.u16(o + 8)? as usize;
        let never = r.u16(o + 10)? as usize;
        ensure!(
            changed + never <= n && start + n <= count,
            "invalid prop cell range"
        );
        for j in 0..n {
            ensure!(!covered[start + j], "overlapping prop cell ranges");
            covered[start + j] = true;
            respawn[start + j] = if j < changed {
                Respawn::Changed
            } else if j < changed + never {
                Respawn::Never
            } else {
                Respawn::Ordinary
            };
        }
    }
    ensure!(covered.iter().all(|v| *v), "unclassified prop placements");
    (0..count)
        .map(|i| {
            let o = at + i * 80;
            let packed = r.u32(o + 64)?;
            let type_id = packed & 0x03ff_ffff;
            let pm = g.parts.get(&type_id);
            let part_models = (0..pm.and_then(|m| m.keys().max()).map_or(0, |p| p + 1))
                .map(|p| pm.and_then(|m| m.get(&p)).copied())
                .collect();
            let alt = r.u16(o + 72)?;
            let am = g.parts.get(&(alt as u32));
            let alternative_part_models = (0..am.and_then(|m| m.keys().max()).map_or(0, |p| p + 1))
                .map(|p| am.and_then(|m| m.get(&p)).copied())
                .collect();
            Ok(PropPlacement {
                zone,
                index: i as u32,
                instance: r.u32(o + 68)?,
                type_id,
                flags: (packed >> 26) as u8,
                alternative_type: alt,
                respawn: respawn[i],
                matrix: {
                    let mut m = r.matrix(o)?;
                    crate::flip::matrix(&mut m);
                    m
                },
                file: l.file,
                model: g.models.get(&type_id).copied(),
                part_models,
                alternative_model: g.models.get(&(alt as u32)).copied(),
                alternative_part_models,
                rotation: r.u8(o + 74)?,
                max_angle: r.u8(o + 75)?,
                min_angle: r.u8(o + 76)?,
            })
        })
        .collect()
}

impl PropCatalog {
    pub fn load(inst: &Install) -> Result<Self> {
        let f = inst
            .file_index("PROPS/PROPPHYSICS.BUNDLE")
            .context("PROPPHYSICS.BUNDLE missing")?;
        let id = *inst
            .ids_of_type(f, TYPE_PHYSICS)?
            .first()
            .context("prop physics resource missing")?;
        let mut out = parse_physics(&inst.load(id, Some(f))?.main)?;
        for file in 0..inst.files.len() as u32 {
            let name = inst.files[file as usize]
                .file_name()
                .and_then(|s| s.to_str())
                .unwrap_or("");
            if !name.starts_with("TRK_UNIT") || !name.ends_with("_GR.BNDL") {
                continue;
            }
            let mut g = Graphics::default();
            for id in inst.ids_of_type(file, TYPE_GRAPHICS)? {
                let parsed = graphics(&inst.load(id, Some(file))?)?;
                g.models.extend(parsed.models);
                g.parts.extend(parsed.parts);
            }
            for id in inst.ids_of_type(file, TYPE_PLACEMENTS)? {
                out.placements.extend(
                    placements(&inst.load(id, Some(file))?, &g)
                        .with_context(|| format!("prop placements in {name}"))?,
                );
            }
        }
        let mut unique = Vec::<PropPlacement>::new();
        let mut identities = BTreeMap::<(u16, u32), usize>::new();
        for p in std::mem::take(&mut out.placements) {
            let key = (p.zone, p.index);
            if let Some(&i) = identities.get(&key) {
                let previous = &unique[i];
                let mut a = previous.clone();
                let mut b = p.clone();
                a.file = 0;
                b.file = 0;
                ensure!(
                    a == b,
                    "conflicting authored prop zone{} index{}: {} vs {}",
                    p.zone,
                    p.index,
                    inst.files[previous.file as usize].display(),
                    inst.files[p.file as usize].display()
                );
                ensure!(
                    previous.file != p.file,
                    "repeated authored prop within one bundle: zone{} index{}",
                    p.zone,
                    p.index
                );
                // Core files have fewer relative path components than downloaded or
                // copied subdirectories. File order breaks equal-depth ties stably.
                let preference = |file: u32| {
                    (
                        inst.files[file as usize]
                            .strip_prefix(&inst.root)
                            .unwrap_or(&inst.files[file as usize])
                            .components()
                            .count(),
                        file,
                    )
                };
                if preference(p.file) < preference(previous.file) {
                    unique[i] = p;
                }
            } else {
                identities.insert(key, unique.len());
                unique.push(p);
            }
        }
        out.placements = unique;
        ensure!(
            out.placements
                .iter()
                .all(|p| out.types.contains_key(&p.type_id)),
            "placement references missing prop type"
        );
        tracing::info!(
            types = out.types.len(),
            placements = out.placements.len(),
            unsupported_volumes = out.unsupported_volumes,
            "authored prop catalog loaded"
        );
        if let Some(ov) = crate::city::active() {
            crate::city::apply_props(&mut out, ov);
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn volume_union_preserves_primitives_transforms_and_disabled_flags() {
        let mut bytes = vec![0u8; 4 * 96];
        for (i, kind) in [1u32, 2, 4, 5].into_iter().enumerate() {
            let o = i * 96;
            for j in 0..4 {
                bytes[o + j * 20..o + j * 20 + 4].copy_from_slice(&1f32.to_le_bytes());
            }
            bytes[o + 48..o + 52].copy_from_slice(&(10f32 + i as f32).to_le_bytes());
            bytes[o + 64..o + 68].copy_from_slice(&kind.to_le_bytes());
            for (delta, value) in [(68, 2f32), (72, 3f32), (76, 4f32), (80, 0.25f32)] {
                bytes[o + delta..o + delta + 4].copy_from_slice(&value.to_le_bytes());
            }
            bytes[o + 84..o + 88].copy_from_slice(&19u32.to_le_bytes());
            bytes[o + 88..o + 92].copy_from_slice(&27u32.to_le_bytes());
            bytes[o + 92..o + 96]
                .copy_from_slice(&(if i == 1 { 0x100u32 } else { 1u32 }).to_le_bytes());
        }
        let decoded = volumes(&Read(&bytes), 0, 4).unwrap();
        assert_eq!(decoded.len(), 4);
        assert_eq!(decoded[0].shape, PropShape::Sphere { radius: 0.25 });
        assert_eq!(
            decoded[1].shape,
            PropShape::Capsule {
                half_height: 2.0,
                radius: 0.25
            }
        );
        assert_eq!(
            decoded[2].shape,
            PropShape::Box {
                half_extents: [2.0, 3.0, 4.0],
                fatness: 0.25
            }
        );
        assert_eq!(
            decoded[3].shape,
            PropShape::Cylinder {
                half_height: 2.0,
                inner_radius: 3.0,
                fatness: 0.25
            }
        );
        assert!(!decoded[1].enabled());
        assert_eq!(decoded[1].flags, 0x100);
        assert_eq!(decoded[3].transform[12], 13.0);
        assert_eq!((decoded[3].group_id, decoded[3].surface_id), (19, 27));
    }
    #[test]
    fn installed_prop_catalog() {
        let root = std::path::Path::new("D:/Games/Burnout Paradise");
        if !root.join("PROPS/PROPPHYSICS.BUNDLE").exists() {
            return;
        }
        let inst = Install::open(root).unwrap();
        let catalog = PropCatalog::load(&inst).expect("retail PC32 prop resources");
        let file = inst.file_index("PROPS/PROPPHYSICS.BUNDLE").unwrap();
        let id = inst.ids_of_type(file, TYPE_PHYSICS).unwrap()[0];
        let raw = inst.load(id, Some(file)).unwrap();
        let r = Read(&raw.main);
        assert_eq!(r.u32(16).unwrap(), 0x2ca0, "original32-bit arena pointer");
        let mut kinds = BTreeMap::<u32, usize>::new();
        for i in 0..r.u32(4).unwrap() as usize {
            let o = r.u32(0xc90 + i * 4).unwrap() as usize;
            *kinds.entry(r.u32(o + 64).unwrap()).or_default() += 1;
        }
        println!("raw authored volume kinds: {kinds:?}");
        let mut fatness_min = f32::INFINITY;
        let mut fatness_max = 0.0f32;
        let mut fatness_nonzero = 0usize;
        let mut box_count = 0usize;
        for i in 0..r.u32(4).unwrap() as usize {
            let v = r.u32(0xc90 + i * 4).unwrap() as usize;
            if r.u32(v + 64).unwrap() == 4 {
                let f = r.float(v + 80).unwrap();
                box_count += 1;
                fatness_min = fatness_min.min(f);
                fatness_max = fatness_max.max(f);
                fatness_nonzero += usize::from(f != 0.0);
            }
        }
        println!("installed boxes: count={box_count} fatness_min={fatness_min} fatness_max={fatness_max} fatness_nonzero={fatness_nonzero}");
        for t in catalog.types.values().filter(|t| t.joint_type != 0) {
            println!("joint prop type={} graphics={} resource={:#x} mass={} joint={} max_state={} lean={} move={} smash={} radius={} parts={}",t.id,t.graphics_id,t.resource,t.mass,t.joint_type,t.max_state,t.lean_threshold,t.move_threshold,t.smash_threshold,t.radius,t.parts.len());
        }
        let identities: std::collections::BTreeSet<_> = catalog
            .placements
            .iter()
            .map(|p| (p.zone, p.index, p.instance))
            .collect();
        println!(
            "unique(zone,index,instance) prop identities: {} of {}",
            identities.len(),
            catalog.placements.len()
        );
        for (&id, t) in &catalog.types {
            let at = r.u32(16 + id as usize * 4).unwrap() as usize;
            assert_eq!(t.mass, r.float(at + 56).unwrap());
            assert_eq!(t.smash_threshold, r.float(at + 84).unwrap());
            assert_eq!(t.parts.len(), r.u8(at + 93).unwrap() as usize);
            assert_eq!(
                t.volumes.len(),
                r.u8(at + 94).unwrap() as usize,
                "all installed primitive kinds supported"
            );
            let volumes_at = r.u32(at + 60).unwrap() as usize;
            for (index, volume) in t.volumes.iter().enumerate() {
                let v = volumes_at + index * 96;
                assert_eq!(volume.transform, r.matrix(v).unwrap());
                assert_eq!(volume.flags, r.u32(v + 92).unwrap());
                assert_eq!(volume.group_id, r.u32(v + 84).unwrap());
                assert_eq!(volume.surface_id, r.u32(v + 88).unwrap());
            }
        }
        let missing = catalog
            .placements
            .iter()
            .filter(|p| p.model.is_none())
            .count();
        let smash_types = catalog
            .types
            .values()
            .filter(|t| !t.parts.is_empty())
            .count();
        let lean_types = catalog.types.values().filter(|t| t.joint_type != 0).count();
        let moved_types = catalog
            .types
            .values()
            .filter(|t| t.move_threshold < 1.)
            .count();
        println!("installed props: types={} placements={} models={} smash_types={} joint_types={} unconditional_move={} unsupported_volumes={}",catalog.types.len(),catalog.placements.len(),catalog.placements.len()-missing,smash_types,lean_types,moved_types,catalog.unsupported_volumes);
        assert!(!catalog.types.is_empty());
        assert!(catalog.placements.len() > 10000);
        assert_eq!(missing, 0, "authored placements without graphics binding");
        assert!(smash_types > 0 && lean_types > 0 && moved_types > 0);
        assert!(catalog.types.values().all(|t| t.lean_threshold.is_finite()
            && t.move_threshold.is_finite()
            && t.smash_threshold.is_finite()));
        assert!(catalog.placements.iter().all(|p| p
            .model
            .is_some_and(|m| inst.type_of(m, Some(p.file)) == Some(0x2a))));
        for p in &catalog.placements {
            let t = &catalog.types[&p.type_id];
            assert!(
                p.part_models.len() >= t.parts.len(),
                "zone{} type{} missing fragment bindings",
                p.zone,
                p.type_id
            );
            assert!(p
                .part_models
                .iter()
                .take(t.parts.len())
                .all(Option::is_some));
            if p.respawn == Respawn::Changed {
                assert!(catalog.types.contains_key(&(p.alternative_type as u32)));
                assert!(p.alternative_model.is_some());
            }
        }
    }
    #[test]
    fn corrupt_tables_fail_without_panicking() {
        assert!(parse_physics(&[]).is_err());
        let mut b = vec![0; 0x2c94];
        b[0..4].copy_from_slice(&501u32.to_le_bytes());
        assert!(parse_physics(&b).is_err());
        b[0..4].copy_from_slice(&1u32.to_le_bytes());
        b[16..20].copy_from_slice(&0xfffffff0u32.to_le_bytes());
        assert!(parse_physics(&b).is_err());
    }
    #[test]
    fn respawn_ranges_are_authored_not_guessed() {
        let mut b = vec![0; 28 + 3 * 80 + 12];
        let at = 28u32;
        let c = 28 + 3 * 80;
        b[0..4].copy_from_slice(&(c as u32).to_le_bytes());
        b[4] = 1;
        b[8..12].copy_from_slice(&at.to_le_bytes());
        b[20..24].copy_from_slice(&3u32.to_le_bytes());
        b[c + 6..c + 8].copy_from_slice(&3u16.to_le_bytes());
        b[c + 8..c + 10].copy_from_slice(&1u16.to_le_bytes());
        b[c + 10..c + 12].copy_from_slice(&1u16.to_le_bytes());
        let l = Loaded {
            id: 0,
            type_id: TYPE_PLACEMENTS,
            file: 0,
            main: b,
            gfx: vec![],
            imports: vec![],
        };
        let p = placements(&l, &Graphics::default()).unwrap();
        assert_eq!(
            p.iter().map(|p| p.respawn).collect::<Vec<_>>(),
            [Respawn::Changed, Respawn::Never, Respawn::Ordinary]
        );
    }
}
