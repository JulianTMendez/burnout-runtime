//! TRIGGERS.DAT (resource type 0x10003, `BrnTrigger::TriggerData`) -> landmarks, signature
//! stunts, generic regions, killzones and the player start. Owner: world-data track (agent 7).
//!
//! PC layout (32-bit offsets, little-endian; console pins from BrnTriggerData.h and
//! tools/assets/bundles/lane_transcode.py CONSOLE_PIN, verified on the installed v39 file):
//! ```text
//! TriggerData    +0 miVersionNumber +4 muSize +0x10 mPlayerStartPosition +0x20 ...Direction
//!                +0x30 mpLandmarks +0x34 miLandmarkCount +0x38 miOnlineLandmarkCount
//!                +0x3C/+0x40 signature stunts  +0x44/+0x48 generic regions  +0x4C/+0x50 killzones
//!                +0x54 blackspots +0x5C VFX boxes +0x64 roaming +0x6C spawn +0x74 mppRegions
//! TriggerRegion  44: BoxRegion(9 f32: pos, rot radians, FULL dims) +0x24 mId(s32)
//!                +0x28 miRegionIndex(s16) +0x2A meType(u8)
//! Landmark       52: TriggerRegion +0x2C mpaStartingGrids +0x30 miStartingGridCount(s8)
//!                +0x31 muDesignIndex +0x32 muDistrict +0x33 mu8Flags (KI_FLAG_ONLINE = 1)
//! StartingGrid   256: 8 x Vector3 positions, 8 x Vector3 directions
//! SignatureStunt 24: +0 mId(CgsID) +8 miCamera(s64) +0x10 mppStuntElements +0x14 count
//! GenericRegion  56: TriggerRegion +0x2C miGroupID +0x30/32 camera cuts +0x34/35 camera types
//!                +0x36 meType +0x37 miIsOneWay
//! Killzone       16: +0 mppTriggers(GenericRegion**) +4 count +8 mpRegionIds(CgsID*) +0xC count
//! ```
use super::Rd;
use crate::catalog::{BoxRegion, GenericRegion, Killzone, Landmark, SignatureStunt};
use anyhow::{ensure, Context, Result};
use glam::{Quat, Vec3};

/// TriggerResourceType (research/formats/resource_types.md).
pub const TYPE_TRIGGERS: u32 = 0x10003;
const LANDMARK_SIZE: usize = 52;
const GENERIC_REGION_SIZE: usize = 56;
const SIGNATURE_STUNT_SIZE: usize = 24;
const KILLZONE_SIZE: usize = 16;
const STARTING_GRID_SIZE: usize = 256;
/// `StartingGrid::KI_STARTING_POINT_COUNT` (BrnLandmark.h).
const STARTING_POINTS: usize = 8;
/// `Landmark::KI_FLAG_ONLINE` (BrnLandmark.h).
const LANDMARK_FLAG_ONLINE: u8 = 1;

#[derive(Debug, Clone, Default)]
pub struct Triggers {
    pub version: i32,
    pub player_start: (Vec3, Vec3),
    pub landmarks: Vec<Landmark>,
    /// Parallel to `landmarks`: `Landmark::muDistrict`.
    pub landmark_districts: Vec<u8>,
    /// `miOnlineLandmarkCount` as stored.
    pub online_landmark_count: i32,
    pub signature_stunts: Vec<SignatureStunt>,
    pub generic_regions: Vec<GenericRegion>,
    pub killzones: Vec<Killzone>,
}

pub fn load(inst: &assets::Install) -> Result<Triggers> {
    let file = inst.file_index("TRIGGERS.DAT").context("TRIGGERS.DAT missing")?;
    let id = *inst.ids_of_type(file, TYPE_TRIGGERS)?.first().context("no TriggerData resource")?;
    parse(&inst.load(id, Some(file))?.main)
}

/// `BrnTrigger::BoxRegion` -> host box. `ComputeTransform` @0x821F2FD0 is `RotZ * (RotY * RotX)`
/// in RenderWare's row-vector convention (BrnRegion.cpp), i.e. column-vector `Rx * Ry * Rz`;
/// angles are radians. Dimensions are FULL sizes: TriggerQueryManager halves them for its own
/// box test (`GetDimensions() * 0.5f`, BrnTriggerQueryManager.cpp:291/:944).
pub(crate) fn box_region(r: &Rd, o: usize) -> Result<BoxRegion> {
    let pos = r.vec3(o)?;
    let rot = r.vec3(o + 12)?;
    let dims = r.vec3(o + 24)?;
    Ok(BoxRegion {
        centre: assets::flip::vec3(pos),
        half_extents: dims.abs() * 0.5,
        rotation: assets::flip::quat(Quat::from_rotation_x(rot.x) * Quat::from_rotation_y(rot.y) * Quat::from_rotation_z(rot.z)),
    })
}

pub fn parse(data: &[u8]) -> Result<Triggers> {
    let r = Rd(data);
    r.bytes(0, 0x7C)?;
    let version = r.i32(0)?;
    // X360 KI_VERSION_NUMBER is 34 (BrnTriggerData.h:60); the installed PC file is 39. The record
    // layouts below are verified against the PC bytes (table extents tile exactly).
    ensure!((34..=39).contains(&version), "unsupported TriggerData version {version}");
    let player_start = (assets::flip::vec3(r.vec3(0x10)?), assets::flip::vec3(r.vec3(0x20)?));
    let table = |o: usize| -> Result<(usize, usize)> {
        let n = r.i32(o + 4)?;
        ensure!(n >= 0, "negative count at {o:#x}");
        Ok((r.u32(o)? as usize, n as usize))
    };

    // Generic regions first: signature stunts and killzones point into this array.
    let (gr_at, ngr) = table(0x44)?;
    r.array(gr_at, ngr, GENERIC_REGION_SIZE)?;
    let mut generic_regions = Vec::with_capacity(ngr);
    for i in 0..ngr {
        let o = gr_at + i * GENERIC_REGION_SIZE;
        generic_regions.push(GenericRegion {
            id: r.i32(o + 0x24)? as i64 as u64,
            group_id: r.i32(o + 0x2C)? as i64 as u64,
            kind: r.u8(o + 0x36)?,
            region: box_region(&r, o)?,
            camera_cut: [r.i16(o + 0x30)?, r.i16(o + 0x32)?],
            camera_type: [r.i8(o + 0x34)?, r.i8(o + 0x35)?],
            one_way: r.i8(o + 0x37)? != 0,
        });
    }
    // A GenericRegion* -> index into `generic_regions`.
    let region_index = |p: u32| -> Result<usize> {
        let p = p as usize;
        ensure!(
            p >= gr_at && (p - gr_at) % GENERIC_REGION_SIZE == 0 && (p - gr_at) / GENERIC_REGION_SIZE < ngr,
            "pointer {p:#x} is not a GenericRegion"
        );
        Ok((p - gr_at) / GENERIC_REGION_SIZE)
    };

    let (lm_at, nlm) = table(0x30)?;
    r.array(lm_at, nlm, LANDMARK_SIZE)?;
    let mut landmarks = Vec::with_capacity(nlm);
    let mut landmark_districts = Vec::with_capacity(nlm);
    for i in 0..nlm {
        let o = lm_at + i * LANDMARK_SIZE;
        let ngrids = r.i8(o + 0x30)?.max(0) as usize;
        let grids_at = r.u32(o + 0x2C)? as usize;
        let mut grid = Vec::new();
        if ngrids > 0 {
            r.array(grids_at, ngrids, STARTING_GRID_SIZE)?;
        }
        for g in 0..ngrids {
            let b = grids_at + g * STARTING_GRID_SIZE;
            for k in 0..STARTING_POINTS {
                grid.push((assets::flip::vec3(r.vec3(b + k * 16)?), assets::flip::vec3(r.vec3(b + 0x80 + k * 16)?)));
            }
        }
        let flags = r.u8(o + 0x33)?;
        landmarks.push(Landmark {
            // TriggerRegion::mId is an int32 on disk (BrnTriggerBase.h); ids are positive.
            id: r.u32(o + 0x24)? as u64,
            design_index: r.u8(o + 0x31)?,
            online: flags & LANDMARK_FLAG_ONLINE != 0,
            regions: vec![box_region(&r, o)?],
            grid,
            flags: flags as u32,
        });
        landmark_districts.push(r.u8(o + 0x32)?);
    }

    let (ss_at, nss) = table(0x3C)?;
    r.array(ss_at, nss, SIGNATURE_STUNT_SIZE)?;
    let mut signature_stunts = Vec::with_capacity(nss);
    for i in 0..nss {
        let o = ss_at + i * SIGNATURE_STUNT_SIZE;
        let (elems_at, n) = (r.u32(o + 0x10)? as usize, r.i32(o + 0x14)?.max(0) as usize);
        r.array(elems_at, n, 4)?;
        let regions = (0..n)
            .map(|k| Ok(generic_regions[region_index(r.u32(elems_at + k * 4)?)?].region))
            .collect::<Result<_>>()?;
        signature_stunts.push(SignatureStunt { id: r.u64(o)?, camera: r.u64(o + 8)? as i64, regions });
    }

    let (kz_at, nkz) = table(0x4C)?;
    r.array(kz_at, nkz, KILLZONE_SIZE)?;
    let mut killzones = Vec::with_capacity(nkz);
    for i in 0..nkz {
        let o = kz_at + i * KILLZONE_SIZE;
        let (tr_at, ntr) = (r.u32(o)? as usize, r.i32(o + 4)?.max(0) as usize);
        let (id_at, nid) = (r.u32(o + 8)? as usize, r.i32(o + 0xC)?.max(0) as usize);
        r.array(tr_at, ntr, 4)?;
        r.array(id_at, nid, 8)?;
        killzones.push(Killzone {
            triggers: (0..ntr).map(|k| region_index(r.u32(tr_at + k * 4)?)).collect::<Result<_>>()?,
            region_ids: (0..nid).map(|k| r.u64(id_at + k * 8)).collect::<Result<_>>()?,
        });
    }

    Ok(Triggers {
        version,
        player_start,
        landmarks,
        landmark_districts,
        online_landmark_count: r.i32(0x38)?,
        signature_stunts,
        generic_regions,
        killzones,
    })
}
