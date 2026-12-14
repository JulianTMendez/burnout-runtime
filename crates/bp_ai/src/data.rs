//! `BrnAI::AISectionsData` contents the AI layers read (SharedClasses/AI/AISectionsResourceType.h).
//! The AI.DAT parser lives with the other world-data parsers in `bp_events::data::streets`.
use glam::{Vec2, Vec3};
use std::collections::HashMap;

/// `BrnAI::BoundaryLine`: a 2D segment in the (world X, world Z) plane.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct BoundaryLine {
    pub start: Vec2,
    pub end: Vec2,
}

/// `BrnAI::Portal` (position, the section it leads to, and its boundary lines: line 0 is the
/// portal edge itself).
#[derive(Debug, Clone, PartialEq)]
pub struct Portal {
    pub position: Vec3,
    pub link_section: u16,
    pub boundary_lines: Vec<BoundaryLine>,
}

/// `BrnAI::AISection`.
#[derive(Debug, Clone, PartialEq)]
pub struct AiSection {
    pub id: u32,
    pub span_index: i16,
    /// The convex footprint in the (world X, world Z) plane.
    pub corners: [Vec2; 4],
    pub portals: Vec<Portal>,
    /// `mpaNoGoLines`: the lines the hard no-go map rasterises (walls, kerbs, obstacles).
    pub no_go_lines: Vec<BoundaryLine>,
    /// `muSpeed`: index into the section speed bands.
    pub speed: u8,
    pub district: u8,
    /// `mx8Flags`: 0x01 no-go, 0x10 junction, 0x40 AI shortcut.
    pub flags: u8,
}

impl AiSection {
    pub const FLAG_NO_GO: u8 = 0x01;
    pub const FLAG_JUNCTION: u8 = 0x10;
    pub const FLAG_AI_SHORTCUT: u8 = 0x40;

    /// Mean portal height; the footprint itself is 2D.
    pub fn height(&self) -> Option<f32> {
        (!self.portals.is_empty()).then(|| self.portals.iter().map(|p| p.position.y).sum::<f32>() / self.portals.len() as f32)
    }
    /// `AISection::GetMiddle @0x826771D0`: the mean of the four corners (height from the portals).
    pub fn middle(&self) -> Vec3 {
        let c = self.corners.iter().copied().sum::<Vec2>() * 0.25;
        Vec3::new(c.x, self.height().unwrap_or(0.0), c.y)
    }
    /// `AISection::IsInside @0x82677058`: convex point-in-footprint on the ground plane.
    pub fn is_inside(&self, p: Vec2) -> bool {
        let mut sign = 0.0f32;
        for i in 0..4 {
            let (a, b) = (self.corners[i], self.corners[(i + 1) % 4]);
            let side = (b - a).perp_dot(p - a);
            if side != 0.0 {
                if sign != 0.0 && side.signum() != sign {
                    return false;
                }
                sign = side.signum();
            }
        }
        true
    }
    /// `IsUnsuitableForResetOnTrackLink @0x8276AC18`: no-go or AI-shortcut.
    pub fn unsuitable_for_lookup(&self) -> bool {
        self.flags & (Self::FLAG_NO_GO | Self::FLAG_AI_SHORTCUT) != 0
    }
}

/// `AISectionsData::FindNearestAISection @0x82676CC0` over `BuildAISectionPointMap @0x8267A688`:
/// the section whose middle is nearest a position, among sections not flagged unsuitable. The
/// retail point map buckets the middles into a 100 x 100 grid and searches in growing rings; this
/// buckets them into fixed cells and searches rings of cells, which finds the same nearest middle
/// (the ring seed radius quirk only matters for positions very far from every section).
#[derive(Debug, Clone, Default)]
pub struct SectionLookup {
    points: Vec<(Vec2, u16)>,
    cells: HashMap<(i32, i32), Vec<u32>>,
}

impl SectionLookup {
    const CELL: f32 = 100.0;

    pub fn new(sections: &[AiSection]) -> Self {
        let mut s = Self::default();
        for (i, sec) in sections.iter().enumerate() {
            if sec.unsuitable_for_lookup() {
                continue;
            }
            let m = sec.middle();
            let p = Vec2::new(m.x, m.z);
            if !p.is_finite() {
                continue;
            }
            let id = s.points.len() as u32;
            s.points.push((p, i as u16));
            s.cells.entry(Self::cell(p)).or_default().push(id);
        }
        s
    }
    fn cell(p: Vec2) -> (i32, i32) {
        ((p.x / Self::CELL).floor() as i32, (p.y / Self::CELL).floor() as i32)
    }
    pub fn is_empty(&self) -> bool {
        self.points.is_empty()
    }
    /// The nearest section index to `position` (world X, Z), if there are any sections.
    pub fn nearest(&self, position: Vec3) -> Option<u16> {
        if self.points.is_empty() {
            return None;
        }
        let q = Vec2::new(position.x, position.z);
        let (cx, cy) = Self::cell(q);
        let mut best: Option<(f32, u16)> = None;
        // grow rings until the best hit is closer than the ring's inner edge
        for ring in 0..4000i32 {
            for x in (cx - ring)..=(cx + ring) {
                for y in (cy - ring)..=(cy + ring) {
                    if (x - cx).abs() != ring && (y - cy).abs() != ring {
                        continue;
                    }
                    for &i in self.cells.get(&(x, y)).into_iter().flatten() {
                        let (p, section) = self.points[i as usize];
                        let d = p.distance_squared(q);
                        if best.is_none_or(|(b, _)| d < b) {
                            best = Some((d, section));
                        }
                    }
                }
            }
            if let Some((d, section)) = best {
                let reach = ring as f32 * Self::CELL;
                if d.sqrt() <= reach {
                    return Some(section);
                }
            }
        }
        best.map(|(_, s)| s)
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// A straight strip of `n` sections along +Z, 20 m long and 10 m wide each, every section's
    /// two portals leading to its neighbours (`flags` applies to all).
    pub fn strip(n: usize, flags: u8) -> Vec<AiSection> {
        (0..n)
            .map(|i| {
                let z0 = i as f32 * 20.0;
                let mut portals = Vec::new();
                if i > 0 {
                    portals.push(Portal { position: Vec3::new(0.0, 0.0, z0), link_section: (i - 1) as u16, boundary_lines: vec![BoundaryLine { start: Vec2::new(5.0, z0), end: Vec2::new(-5.0, z0) }] });
                }
                if i + 1 < n {
                    portals.push(Portal { position: Vec3::new(0.0, 0.0, z0 + 20.0), link_section: (i + 1) as u16, boundary_lines: vec![BoundaryLine { start: Vec2::new(-5.0, z0 + 20.0), end: Vec2::new(5.0, z0 + 20.0) }] });
                }
                AiSection {
                    id: 1000 + i as u32,
                    span_index: 0,
                    corners: [Vec2::new(-5.0, z0), Vec2::new(5.0, z0), Vec2::new(5.0, z0 + 20.0), Vec2::new(-5.0, z0 + 20.0)],
                    portals,
                    no_go_lines: Vec::new(),
                    speed: 0,
                    district: 0,
                    flags,
                }
            })
            .collect()
    }

    #[test]
    fn middle_and_inside() {
        let s = strip(3, 0);
        assert_eq!(s[1].middle().x, 0.0);
        assert_eq!(s[1].middle().z, 30.0);
        assert!(s[1].is_inside(Vec2::new(1.0, 30.0)));
        assert!(!s[1].is_inside(Vec2::new(7.0, 30.0)));
        assert!(!s[1].is_inside(Vec2::new(0.0, 45.0)));
    }

    #[test]
    fn nearest_picks_the_closest_middle_and_skips_unsuitable_sections() {
        let mut s = strip(5, 0);
        let lookup = SectionLookup::new(&s);
        assert_eq!(lookup.nearest(Vec3::new(0.0, 0.0, 41.0)), Some(2));
        assert_eq!(lookup.nearest(Vec3::new(500.0, 0.0, 1000.0)), Some(4));
        s[2].flags = AiSection::FLAG_NO_GO;
        let lookup = SectionLookup::new(&s);
        assert_ne!(lookup.nearest(Vec3::new(0.0, 0.0, 50.0)), Some(2));
        assert!(SectionLookup::new(&[]).nearest(Vec3::ZERO).is_none());
    }
}
