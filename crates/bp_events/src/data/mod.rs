//! Parsers for the event world data. Owner: world-data track (agent 7).
//! Each parser is pure over resource bytes so it can be unit-tested; [`load_catalog`] wires them
//! to the install. All retail PC resources are 32-bit little-endian images whose "pointers" are
//! offsets from the start of the resource's main block.
pub mod progression;
pub mod starts;
pub mod streets;
pub mod triggers;

use crate::catalog::Catalog;
use anyhow::{anyhow, Result};
use glam::Vec3;

/// Bounds-checked little-endian reads over a resource main block.
#[derive(Clone, Copy)]
pub(crate) struct Rd<'a>(pub &'a [u8]);
impl Rd<'_> {
    pub fn bytes(&self, o: usize, n: usize) -> Result<&[u8]> {
        let end = o.checked_add(n).ok_or_else(|| anyhow!("offset overflow"))?;
        self.0.get(o..end).ok_or_else(|| anyhow!("range {o:#x}..{end:#x} exceeds {} bytes", self.0.len()))
    }
    pub fn u8(&self, o: usize) -> Result<u8> {
        Ok(self.bytes(o, 1)?[0])
    }
    pub fn i8(&self, o: usize) -> Result<i8> {
        Ok(self.u8(o)? as i8)
    }
    pub fn u16(&self, o: usize) -> Result<u16> {
        Ok(u16::from_le_bytes(self.bytes(o, 2)?.try_into().unwrap()))
    }
    pub fn i16(&self, o: usize) -> Result<i16> {
        Ok(self.u16(o)? as i16)
    }
    pub fn u32(&self, o: usize) -> Result<u32> {
        Ok(u32::from_le_bytes(self.bytes(o, 4)?.try_into().unwrap()))
    }
    pub fn i32(&self, o: usize) -> Result<i32> {
        Ok(self.u32(o)? as i32)
    }
    pub fn u64(&self, o: usize) -> Result<u64> {
        Ok(u64::from_le_bytes(self.bytes(o, 8)?.try_into().unwrap()))
    }
    pub fn f32(&self, o: usize) -> Result<f32> {
        let f = f32::from_bits(self.u32(o)?);
        if !f.is_finite() {
            return Err(anyhow!("non-finite float at {o:#x}"));
        }
        Ok(f)
    }
    pub fn vec3(&self, o: usize) -> Result<Vec3> {
        Ok(Vec3::new(self.f32(o)?, self.f32(o + 4)?, self.f32(o + 8)?))
    }
    pub fn array(&self, o: usize, n: usize, stride: usize) -> Result<()> {
        self.bytes(o, n.checked_mul(stride).ok_or_else(|| anyhow!("array overflow"))?)?;
        Ok(())
    }
}

/// Build the full catalog from the install (PROGRESSION.DAT, TRIGGERS.DAT, B5TRAFFIC.BNDL,
/// DISTRICTS.DAT, STREETDATA.DAT + AI.DAT). Missing pieces leave their tables empty and are
/// reported in the returned list (never fatal: a host can still free-drive).
pub fn load_catalog(inst: &assets::Install) -> Result<(Catalog, Vec<String>)> {
    let mut cat = Catalog::default();
    let mut problems = Vec::new();

    match progression::load(inst) {
        Ok(p) => {
            cat.events = p.offline_events();
            cat.online_events = p.online_events();
            cat.alt_events = p.alt_events();
            cat.personalities = p.personalities;
            cat.ranks = p.ranks;
            cat.ai_balances = p.ai_balances;
            cat.car_opponent_sets = p.car_opponent_sets;
        }
        Err(e) => problems.push(format!("PROGRESSION.DAT: {e:#}")),
    }
    match triggers::load(inst) {
        Ok(t) => {
            cat.landmarks = t.landmarks;
            cat.signature_stunts = t.signature_stunts;
            cat.generic_regions = t.generic_regions;
            cat.killzones = t.killzones;
            cat.player_start = Some(t.player_start);
        }
        Err(e) => problems.push(format!("TRIGGERS.DAT: {e:#}")),
    }
    let districts = match starts::DistrictMap::load(inst) {
        Ok(d) => Some(d),
        Err(e) => {
            problems.push(format!("DISTRICTS.DAT (counties left None): {e:#}"));
            None
        }
    };
    match bp_traffic::junctions::Junctions::load(inst) {
        Ok(j) => cat.starts = starts::build_event_starts(&j, districts.as_ref()),
        Err(e) => problems.push(format!("B5TRAFFIC.BNDL junctions: {e}")),
    }
    // Road data: track 5's parser (STREETDATA.DAT + AI.DAT + road-limit regions).
    match streets::load(inst) {
        Ok(roads) => cat.roads = roads,
        Err(e) => problems.push(format!("STREETDATA.DAT: {e:#}")),
    }
    match streets::load_ai(inst) {
        Ok((sections, speeds)) => {
            cat.ai_lookup = std::sync::Arc::new(bp_ai::SectionLookup::new(&sections));
            cat.ai_sections = std::sync::Arc::new(sections);
            cat.ai_section_speeds = speeds;
        }
        Err(e) => problems.push(format!("AI.DAT (race balancing speeds): {e:#}")),
    }
    if assets::area::active() {
        keep_area(&mut cat);
    }
    Ok((cat, problems))
}

/// A reduced world (`assets::area`): event starts and landmarks outside the kept area go, and with them
/// every event that starts at a dropped junction or passes a dropped landmark.
fn keep_area(cat: &mut Catalog) {
    let kept = |p: Vec3| assets::area::kept(p.x, p.z);
    cat.landmarks.retain(|l| l.regions.iter().all(|r| kept(r.centre)));
    let landmarks: std::collections::HashSet<u64> = cat.landmarks.iter().map(|l| l.id).collect();
    cat.starts.retain(|s| kept(s.position));
    for s in &mut cat.starts {
        s.destinations.retain(|d| landmarks.contains(&d.landmark_id));
    }
    let junctions: std::collections::HashSet<u32> = cat.starts.iter().map(|s| s.event_junction_id).collect();
    let ok = |e: &crate::catalog::EventDef| junctions.contains(&e.junction_id) && e.checkpoints.iter().all(|c| landmarks.contains(&(c.landmark_id as u64)));
    let before = cat.events.len();
    cat.events.retain(|e| ok(e));
    cat.online_events.retain(|e| ok(e));
    cat.alt_events.retain(|e| ok(e));
    cat.signature_stunts.retain(|s| s.regions.iter().any(|r| kept(r.centre)));
    eprintln!("city overrides: {} of {} events, {} event starts and {} landmarks remain in the kept area", cat.events.len(), before, cat.starts.len(), cat.landmarks.len());
}
