//! STREETDATA.DAT (`BrnStreetData::StreetData`, resource type 0x10018) plus the two resources a
//! road needs to be found in the world: AI.DAT (`BrnAI::AISectionsData`, 0x10001; the player's
//! AI section -> street -> road) and the road-limit regions of TRIGGERS.DAT
//! (`BrnTrigger::GenericRegion`, 0x10003; the time rule's start/finish lines).
//! Owner: road-rules track (agent 5).
//!
//! References (D:/recomp/b5-decomp/src):
//! - SharedClasses/StreetData/BrnStreetData.h/.cpp (layout; FixUp @0x8267EE90)
//! - SharedClasses/StreetData/BrnChallengeData.h/.cpp (ChallengeParScoresEntry, 40 bytes)
//! - SharedClasses/AI/AISectionsResourceType.h (AISection, AISectionsData), GameSource/World/AI/BrnAIPortal.h
//! - SharedClasses/Trigger/BrnTriggerData.h, BrnTriggerBase.h, BrnGenericRegion.h, BrnRegion.cpp
//! - GameSource/GameState/StreetData/BrnGameStateStreetManager.cpp
//!   `StreetManager::GetRoadIndexFromAISectionIndex` @0x82326478
//!
//! All three files on the retail PC install are 32-bit little-endian images loaded in place, so
//! pointers are 4-byte offsets from the start of the resource's main block. The PC street data is
//! version 6 (the decomp header describes the X360 version 5): the Road record is 72 bytes, not 64.
//!
//! Layout, PC version 6 (measured on D:/Games/Burnout Paradise/STREETDATA.DAT, 26160-byte block):
//! ```text
//! StreetData  +0 miVersion(6) +4 miSize +8 mpaStreets +0xC mpaJunctions +0x10 mpaRoads
//!             +0x14 mpaChallengeParScores +0x18 miStreetCount +0x1C miJunctionCount +0x20 miRoadCount
//! Street (16) +0 miRoadIndex i32 +4 miSpanIndex i16 +8 meSpanType i32 +0xC AIInfo{max,min u8}
//! Junction(36)+0 SpanBase(12) +0xC mpaExits +0x10 miExitCount +0x14 macName[16]
//! Road (72)   +0 maReferencePosition f32x3 +0xC mpaSpans +0x10 mId u64 +0x18 miRoadLimitId0 u64
//!             +0x20 miRoadLimitId1 u64 +0x28 macDebugName[16] +0x38 mChallenge i32
//!             +0x3C miSpanCount i32 +0x40 u32 (always 1, unnamed) +0x44 pad
//! ChallengeParScoresEntry (40): +0 mDirty[8] +8 mValidScores[8] +0x10 maScores[2] i32
//!             (time ms, showtime) +0x18 mRivals[2] u64 (0 on disk; SetupParRivals fills them)
//! ```
//! The road span lists (`Road::mpaSpans`) are NOT used: StreetData::FixUp's challenge loop runs to
//! miJunctionCount instead of miRoadCount (BrnStreetData.cpp, asm 0x8267F06C), and the shipped
//! file carries the result baked in: 16 of every 40 bytes from the end of the 64-entry challenge
//! table onward (exactly where the span lists live) hold the `0 x8, 0xFF x8` pattern. Road
//! membership is instead rebuilt the way the game resolves the current road at run time:
//! AI section `miSpanIndex` -> `Street::miRoadIndex` (GetRoadIndexFromAISectionIndex).
use crate::catalog::{BoxRegion, Road, RoadLimit, RoadSpan};
use anyhow::{anyhow, bail, Context, Result};
use glam::{Quat, Vec2, Vec3};

/// `BrnStreetData::StreetDataResourceType::GetTypeID` @0x82676798 (65560).
pub const STREET_DATA_TYPE: u32 = 0x10018;
/// AI.DAT resource type (research/formats/resource_types.md; AISectionsResourceType).
pub const AI_SECTIONS_TYPE: u32 = 0x10001;
/// TRIGGERS.DAT resource type (research/formats/resource_types.md; TriggerResourceType).
pub const TRIGGER_DATA_TYPE: u32 = 0x10003;
/// PC street data version (measured; the X360 / DWARF build is `StreetData::KI_VERSION` = 5).
pub const STREET_DATA_VERSION_PC: i32 = 6;
/// `KI_DESIGN_ROAD_CONST` (BrnStreetData.cpp, asm `cmpwi r7, 0x40`).
pub const DESIGN_ROAD_COUNT: usize = 64;
/// `BrnStreetData::KI_JUNCTION_START_INDEX` (BrnStreetData.cpp): span indices >= this are junctions.
pub const JUNCTION_START_INDEX: i16 = 15000;
/// `GetRoadIndexFromAISectionIndex` @0x82326478: section 0x7FFF is "no section".
pub const INVALID_AI_SECTION: u16 = 0x7FFF;
/// `KF_SECONDS_TO_MILLISECONDS` (BrnRoadRulesManager_wR_01.cpp): par times are milliseconds.
pub const SECONDS_TO_MILLISECONDS: f32 = 1000.0;
/// `BrnTrigger::GenericRegion` type of road-limit regions in the PC TRIGGERS.DAT. The decomp's
/// enum (BrnGenericRegion.h) says `E_TYPE_ROAD_LIMIT = 11`, but every one of the 128 limit ids the
/// PC STREETDATA.DAT names resolves to a region whose type byte (+0x36) is 12, and no region has
/// type 11 (measured). The parser therefore matches regions by id, and only reports the type.
pub const ROAD_LIMIT_REGION_TYPE_PC: u8 = 12;

const STREET_STRIDE: usize = 16;
const JUNCTION_STRIDE: usize = 36;
const ROAD_STRIDE_V6: usize = 72;
const CHALLENGE_STRIDE: usize = 40;
const AI_SECTION_STRIDE: usize = 24;
const PORTAL_STRIDE: usize = 20;
const GENERIC_REGION_STRIDE: usize = 56;

struct Rd<'a>(&'a [u8]);
impl Rd<'_> {
    fn get<const N: usize>(&self, at: usize) -> Result<[u8; N]> {
        self.0
            .get(at..at + N)
            .and_then(|s| s.try_into().ok())
            .ok_or_else(|| anyhow!("read of {N} bytes at {at:#x} past end ({:#x})", self.0.len()))
    }
    fn u8(&self, at: usize) -> Result<u8> {
        Ok(self.get::<1>(at)?[0])
    }
    fn i16(&self, at: usize) -> Result<i16> {
        Ok(i16::from_le_bytes(self.get(at)?))
    }
    fn u16(&self, at: usize) -> Result<u16> {
        Ok(u16::from_le_bytes(self.get(at)?))
    }
    fn i32(&self, at: usize) -> Result<i32> {
        Ok(i32::from_le_bytes(self.get(at)?))
    }
    fn u32(&self, at: usize) -> Result<u32> {
        Ok(u32::from_le_bytes(self.get(at)?))
    }
    fn u64(&self, at: usize) -> Result<u64> {
        Ok(u64::from_le_bytes(self.get(at)?))
    }
    fn f32(&self, at: usize) -> Result<f32> {
        Ok(f32::from_le_bytes(self.get(at)?))
    }
    fn ptr(&self, at: usize) -> Result<usize> {
        let p = self.u32(at)? as usize;
        if p > self.0.len() {
            bail!("pointer {p:#x} at {at:#x} outside the block ({:#x})", self.0.len());
        }
        Ok(p)
    }
    fn cstr(&self, at: usize, n: usize) -> Result<String> {
        let b = self.0.get(at..at + n).ok_or_else(|| anyhow!("string at {at:#x} past end"))?;
        let end = b.iter().position(|&c| c == 0).unwrap_or(n);
        Ok(String::from_utf8_lossy(&b[..end]).into_owned())
    }
}

/// `BrnStreetData::Street` (a SpanBase of type STREET plus its AIInfo).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Street {
    /// `SpanBase::miRoadIndex` (-1 == none).
    pub road_index: i32,
    pub span_index: i16,
    /// `AIInfo::muMaxSpeedMPS`, `muMinSpeedMPS`.
    pub max_speed: u8,
    pub min_speed: u8,
}

/// `BrnStreetData::Junction`.
#[derive(Debug, Clone, PartialEq)]
pub struct Junction {
    pub span_index: i16,
    /// `Junction::Exit { mSpan, mrAngle }`.
    pub exits: Vec<(i16, f32)>,
    pub name: String,
}

/// `BrnStreetData::Road` as stored.
#[derive(Debug, Clone, PartialEq)]
pub struct RawRoad {
    pub reference_position: Vec3,
    pub id: u64,
    pub limit_ids: [u64; 2],
    pub debug_name: String,
    pub challenge: i32,
    pub span_count: i32,
}

/// `BrnStreetData::ChallengeParScoresEntry`: the retail targets ("par") of a road.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ParScores {
    /// `mValidScores` bits 0 (time) and 1 (showtime). FixUp sets them all on load.
    pub valid: [bool; 2],
    /// `E_SCORE_TYPE_TIME`, milliseconds.
    pub time_ms: i32,
    /// `E_SCORE_TYPE_CRASH` (Showtime).
    pub showtime: i32,
}

/// The whole street-data resource.
#[derive(Debug, Clone, PartialEq)]
pub struct StreetData {
    pub version: i32,
    pub streets: Vec<Street>,
    pub junctions: Vec<Junction>,
    pub roads: Vec<RawRoad>,
    /// One per road (`StreetData::GetChallengeParScore` bounds-checks against miRoadCount).
    pub pars: Vec<ParScores>,
}

impl StreetData {
    /// `StreetManager::GetRoadIndexFromAISectionIndex` @0x82326478, minus the AI lookup: a span
    /// index that is -1, a junction or past the street table has no road.
    pub fn road_of_span(&self, span: i16) -> Option<u16> {
        if span < 0 || span as usize >= self.streets.len() {
            return None;
        }
        let r = self.streets[span as usize].road_index;
        (r >= 0 && (r as usize) < self.roads.len()).then_some(r as u16)
    }
}

/// Parse the STREETDATA.DAT main block (PC version 6, little-endian, 32-bit offsets).
pub fn parse_street_data(data: &[u8]) -> Result<StreetData> {
    let r = Rd(data);
    let version = r.i32(0)?;
    if version != STREET_DATA_VERSION_PC {
        bail!("unsupported street data version {version} (PC retail is {STREET_DATA_VERSION_PC})");
    }
    let (sp, jp, rp, cp) = (r.ptr(8)?, r.ptr(0xC)?, r.ptr(0x10)?, r.ptr(0x14)?);
    let (ns, nj, nr) = (r.i32(0x18)?, r.i32(0x1C)?, r.i32(0x20)?);
    if ns < 0 || nj < 0 || nr < 0 || nr > 4096 || ns > 32768 || nj > 32768 {
        bail!("implausible street data counts {ns}/{nj}/{nr}");
    }
    let mut streets = Vec::with_capacity(ns as usize);
    for i in 0..ns as usize {
        let b = sp + i * STREET_STRIDE;
        streets.push(Street {
            road_index: r.i32(b)?,
            span_index: r.i16(b + 4)?,
            max_speed: r.u8(b + 12)?,
            min_speed: r.u8(b + 13)?,
        });
    }
    let mut junctions = Vec::with_capacity(nj as usize);
    for i in 0..nj as usize {
        let b = jp + i * JUNCTION_STRIDE;
        let ep = r.ptr(b + 0xC)?;
        let ne = r.i32(b + 0x10)?.clamp(0, 64) as usize;
        let mut exits = Vec::with_capacity(ne);
        for e in 0..ne {
            exits.push((r.i16(ep + e * 8)?, r.f32(ep + e * 8 + 4)?));
        }
        junctions.push(Junction { span_index: r.i16(b + 4)?, exits, name: r.cstr(b + 0x14, 16)? });
    }
    let mut roads = Vec::with_capacity(nr as usize);
    let mut pars = Vec::with_capacity(nr as usize);
    for i in 0..nr as usize {
        let b = rp + i * ROAD_STRIDE_V6;
        roads.push(RawRoad {
            reference_position: assets::flip::vec3(Vec3::new(r.f32(b)?, r.f32(b + 4)?, r.f32(b + 8)?)),
            id: r.u64(b + 0x10)?,
            limit_ids: [r.u64(b + 0x18)?, r.u64(b + 0x20)?],
            debug_name: r.cstr(b + 0x28, 16)?,
            challenge: r.i32(b + 0x38)?,
            span_count: r.i32(b + 0x3C)?,
        });
        let c = cp + i * CHALLENGE_STRIDE;
        let bits = r.u32(c + 8)?;
        pars.push(ParScores {
            valid: [bits & 1 != 0, bits & 2 != 0],
            time_ms: r.i32(c + 0x10)?,
            showtime: r.i32(c + 0x14)?,
        });
    }
    Ok(StreetData { version, streets, junctions, roads, pars })
}

pub use bp_ai::{AiSection, BoundaryLine, Portal};

/// `BoundaryLine`s: four floats each (start x, start z, end x, end z).
fn read_lines(r: &Rd, at: usize, n: usize) -> Result<Vec<BoundaryLine>> {
    (0..n)
        .map(|i| {
            let o = at + i * 16;
            Ok(BoundaryLine { start: assets::flip::vec2_xz(Vec2::new(r.f32(o)?, r.f32(o + 4)?)), end: assets::flip::vec2_xz(Vec2::new(r.f32(o + 8)?, r.f32(o + 12)?)) })
        })
        .collect()
}

/// Parse the AI.DAT main block (`AISectionsData`, PC 32-bit layout: X360 offsets of
/// AISectionsResourceType.h; 24-byte sections, 20-byte portals).
pub fn parse_ai_sections(data: &[u8]) -> Result<Vec<AiSection>> {
    let r = Rd(data);
    let sp = r.ptr(0)?;
    let n = r.u32(0x30)? as usize;
    // KU_AI_SECTIONS_DATA_VERSION = 12 (DWARF); the console does not check it, neither do we
    // beyond a sanity bound.
    if n > 0x7FFF {
        bail!("implausible AI section count {n}");
    }
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let b = sp + i * AI_SECTION_STRIDE;
        let pp = r.ptr(b)?;
        let cp = r.ptr(b + 8)?;
        let mut corners = [Vec2::ZERO; 4];
        for (k, c) in corners.iter_mut().enumerate() {
            *c = assets::flip::vec2_xz(Vec2::new(r.f32(cp + k * 8)?, r.f32(cp + k * 8 + 4)?));
        }
        let np = r.u8(b + 20)? as usize;
        let mut portals = Vec::with_capacity(np);
        for k in 0..np {
            let p = pp + k * PORTAL_STRIDE;
            // Portal: position +0, mpaBoundaryLines +0x0C, link section +0x10, line count +0x12
            let nlines = r.u8(p + 0x12)? as usize;
            let lines_at = if nlines > 0 { r.ptr(p + 0x0C)? } else { 0 };
            portals.push(Portal {
                position: assets::flip::vec3(Vec3::new(r.f32(p)?, r.f32(p + 4)?, r.f32(p + 8)?)),
                link_section: r.u16(p + 16)?,
                boundary_lines: read_lines(&r, lines_at, nlines)?,
            });
        }
        // AISection: mpaNoGoLines +4, muNumNoGoLines +0x12
        let nno = r.u16(b + 0x12)? as usize;
        let no_go_lines = if nno > 0 { read_lines(&r, r.ptr(b + 4)?, nno)? } else { Vec::new() };
        out.push(AiSection {
            id: r.u32(b + 12)?,
            span_index: r.i16(b + 16)?,
            corners,
            portals,
            no_go_lines,
            speed: r.u8(b + 21)?,
            district: r.u8(b + 22)?,
            flags: r.u8(b + 23)?,
        });
    }
    Ok(out)
}

/// A `BrnTrigger::GenericRegion` (only what road limits need).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GenericRegion {
    pub id: i32,
    pub group_id: i32,
    pub kind: u8,
    pub region: BoxRegion,
    pub direction: Vec3,
}
impl GenericRegion {
    /// TriggerQueryManager road-limit dispatch: "the region's group id, else its own id", each a
    /// sign-extended 32-bit word.
    pub fn limit_id(&self) -> u64 {
        (if self.group_id != 0 { self.group_id } else { self.id }) as i64 as u64
    }
}

/// `BoxRegion` (9 floats: position, rotation in radians, full dimensions) -> host box + the
/// `ComputeDirection` vector.
///
/// `ComputeTransform` @0x821F2FD0 is `RotZ * (RotY * RotX)` in RenderWare's row-vector convention,
/// i.e. column-vector `Rx * Ry * Rz`; `ComputeDirection` @0x821F2CA8 is the At row of
/// `RotY * RotX`, i.e. `Rx * Ry * (0,0,1)`. Dimensions are full sizes (TriggerQueryManager
/// halves `GetDimensionX()` for its own box test, BrnTriggerQueryManager.cpp:291).
pub fn box_from_floats(f: [f32; 9]) -> (BoxRegion, Vec3) {
    let (qx, qy, qz) = (Quat::from_rotation_x(f[3]), Quat::from_rotation_y(f[4]), Quat::from_rotation_z(f[5]));
    let region = BoxRegion {
        centre: Vec3::new(f[0], f[1], f[2]),
        half_extents: Vec3::new(f[6], f[7], f[8]).abs() * 0.5,
        rotation: qx * qy * qz,
    };
    (region, (qx * qy) * Vec3::Z)
}

/// Parse every generic region of the TRIGGERS.DAT main block (PC 32-bit `TriggerData`:
/// mpGenericRegions +0x44, miGenericRegionCount +0x48; 56-byte GenericRegion records:
/// BoxRegion(36) mId +0x24 miRegionIndex +0x28 meType +0x2A, miGroupID +0x2C, ... meType +0x36).
pub fn parse_generic_regions(data: &[u8]) -> Result<Vec<GenericRegion>> {
    let r = Rd(data);
    let gp = r.ptr(0x44)?;
    let n = r.i32(0x48)?;
    if !(0..=0x10000).contains(&n) {
        bail!("implausible generic region count {n}");
    }
    let mut out = Vec::with_capacity(n as usize);
    for i in 0..n as usize {
        let b = gp + i * GENERIC_REGION_STRIDE;
        let mut f = [0.0f32; 9];
        for (k, v) in f.iter_mut().enumerate() {
            *v = r.f32(b + k * 4)?;
        }
        let (mut region, direction) = box_from_floats(f);
        region.centre = assets::flip::vec3(region.centre);
        region.rotation = assets::flip::quat(region.rotation);
        let direction = assets::flip::vec3(direction);
        out.push(GenericRegion { id: r.i32(b + 0x24)?, group_id: r.i32(b + 0x2C)?, kind: r.u8(b + 0x36)?, region, direction });
    }
    Ok(out)
}

/// Join the three resources into host roads. Roads keep their STREETDATA index in
/// [`Road::index`]; `spans` lists every AI section whose street belongs to the road.
pub fn build_roads(street: &StreetData, sections: &[AiSection], regions: &[GenericRegion]) -> Vec<Road> {
    let mut roads: Vec<Road> = street
        .roads
        .iter()
        .enumerate()
        .map(|(i, raw)| {
            // OnEnterRoad / OnStartRule index the par table with the ROAD index
            // (`GetChallengeParScore(road)`), not Road::mChallenge (0 for every PC road).
            let par = street.pars.get(i).copied();
            let limits = regions
                .iter()
                .filter_map(|g| {
                    let id = g.limit_id();
                    let end = raw.limit_ids.iter().position(|&l| l == id)? as u8;
                    Some(RoadLimit { id, end, region: g.region, direction: g.direction })
                })
                .collect();
            Road {
                index: i as u16,
                id: raw.id,
                name: raw.debug_name.clone(),
                time_target: par.filter(|p| p.valid[0]).map_or(0.0, |p| p.time_ms as f32 * (1.0 / SECONDS_TO_MILLISECONDS)),
                showtime_target: par.filter(|p| p.valid[1]).map_or(0, |p| p.showtime.max(0) as u32),
                spans: Vec::new(),
                limit_ids: raw.limit_ids,
                limits,
                reference_position: raw.reference_position,
            }
        })
        .collect();
    for (si, s) in sections.iter().enumerate() {
        let Some(road) = street.road_of_span(s.span_index) else { continue };
        let y = s.height().unwrap_or(0.0);
        let c = s.corners;
        let mid = |a: Vec2, b: Vec2| {
            let m = (a + b) * 0.5;
            Vec3::new(m.x, y, m.y)
        };
        roads[road as usize].spans.push(RoadSpan {
            start: mid(c[0], c[1]),
            end: mid(c[2], c[3]),
            ai_section: si as u16,
            corners: c,
            street: s.span_index as u16,
        });
    }
    roads
}

/// Readable form of a debug name: "AngusWharf_3835" -> "Angus Wharf". The GUI's real names come
/// from the language tables by road id; the debug names are truncated to 15 characters.
pub fn pretty_name(debug: &str) -> String {
    let base = match debug.rfind('_') {
        Some(i) if debug[i + 1..].chars().all(|c| c.is_ascii_digit()) => &debug[..i],
        _ => debug,
    };
    let mut out = String::new();
    let mut prev: Option<char> = None;
    for c in base.chars() {
        if c.is_ascii_uppercase() && prev.is_some_and(|p| p.is_ascii_lowercase() || p.is_ascii_digit()) {
            out.push(' ');
        }
        out.push(c);
        prev = Some(c);
    }
    out
}

fn main_block(inst: &assets::Install, file: &str, type_id: u32) -> Result<Vec<u8>> {
    let fi = inst.file_index(file).ok_or_else(|| anyhow!("{file} missing"))?;
    let id = *inst.ids_of_type(fi, type_id)?.first().ok_or_else(|| anyhow!("{file}: no resource of type {type_id:#x}"))?;
    Ok(inst.load(id, Some(fi))?.main)
}

/// Load the roads from the install: STREETDATA.DAT + AI.DAT + TRIGGERS.DAT. AI.DAT and
/// TRIGGERS.DAT are optional (roads then have no spans / no limits); STREETDATA.DAT is required.
pub fn load(inst: &assets::Install) -> Result<Vec<Road>> {
    let street = parse_street_data(&main_block(inst, "STREETDATA.DAT", STREET_DATA_TYPE)?).context("STREETDATA.DAT")?;
    let sections = match main_block(inst, "AI.DAT", AI_SECTIONS_TYPE) {
        Ok(b) => parse_ai_sections(&b).context("AI.DAT")?,
        Err(e) => {
            tracing_warn(&format!("road rules: AI.DAT unavailable ({e}); roads have no spans"));
            Vec::new()
        }
    };
    let regions = match main_block(inst, "TRIGGERS.DAT", TRIGGER_DATA_TYPE) {
        Ok(b) => parse_generic_regions(&b).context("TRIGGERS.DAT")?,
        Err(e) => {
            tracing_warn(&format!("road rules: TRIGGERS.DAT unavailable ({e}); roads have no limits"));
            Vec::new()
        }
    };
    Ok(build_roads(&street, &sections, &regions))
}

/// AI.DAT's sections and speed-class bands (`mafSectionMinSpeeds` X360 +8, `mafSectionMaxSpeeds`
/// +0x1C, five floats each, m/s), for the race balancer.
pub fn load_ai(inst: &assets::Install) -> Result<(Vec<AiSection>, crate::balance::SectionSpeeds)> {
    let block = main_block(inst, "AI.DAT", AI_SECTIONS_TYPE)?;
    let r = Rd(&block);
    let mut speeds = crate::balance::SectionSpeeds::default();
    for k in 0..5 {
        speeds.min[k] = r.f32(0x08 + k * 4)?;
        speeds.max[k] = r.f32(0x1C + k * 4)?;
    }
    Ok((parse_ai_sections(&block)?, speeds))
}

fn tracing_warn(msg: &str) {
    eprintln!("{msg}");
}
