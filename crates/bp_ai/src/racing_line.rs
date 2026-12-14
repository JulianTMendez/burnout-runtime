//! `BrnAI::RacingLine` + `RacingLineGenerator` (RacingLine/BrnRacingLineGenerator*.cpp,
//! Route/BrnRacingLine.h). The racing line is a cubic Hermite centre line through the sections of
//! the car's route: each cached section has an entrance and an exit point (the middle of the free
//! span of its hard no-go map at the entrance / exit end), and the Hermite tangents come from the
//! neighbouring sections' points. A car steers at a point a few metres along that line.
//!
//! A 16-slot cache holds the sections around the car (`index & 15`). Per section it stores the AI
//! section, its target portal (the portal the route leaves through) and the hard no-go map.
//!
//! A cache that starts before the route's first node (negative indices) is filled by walking the
//! road backwards from the car's section (`ExtrapolateRouteBackwards`); a section with no cached
//! predecessor guesses its entrance edge (`GuessInwardsSectionPortal`) as retail does.
use crate::data::AiSection;
use crate::hng::{HardNoGoMap, MAP_WIDTH, NO_SECTION};
use crate::route::Route;
use glam::{Vec2, Vec3};
use std::sync::Arc;

/// `KI_RACING_LINE_MAX_AVAILABLE_SECTIONS`.
pub const CACHE_SLOTS: usize = 16;
const CACHE_MASK: i32 = CACHE_SLOTS as i32 - 1;
/// `KI_INVALID_SECTION_INDEX`.
pub const INVALID_SECTION: i32 = 0x7FFF;
/// `RacingLine::KU_COST_EMPTY`: an empty slot's cached index.
const EMPTY_SLOT: i32 = 999;
/// Per-call budget: at most this many ordinary sections get their target set up (`> 7` breaks).
const MAX_NON_JUNCTION_SETUPS: i32 = 7;
/// `KI_MAX_HNG_LINES_TO_PLACE_PER_FRAME`.
const MAX_HNG_LINES_PER_FRAME: i32 = 60;
const ZERO_EPSILON: f32 = 1.192_092_9e-7;
/// `rw::math::vpu::IsSimilar` epsilon (2^-16).
const SIMILAR_EPSILON: f32 = 1.525_878_9e-5;
const IN_OUT_VECTOR_MAX_LENGTH: f32 = 16.0;
const CENTRE_LINE_AHEAD_STEP: f32 = 0.1;
const CURVE_NORMAL_STEP: f32 = 0.1;
const HALF_ROAD_WIDTH_FALLBACK: f32 = 10.0;
const HALF_ROAD_WIDTH_MIN: f32 = 3.0;
const HALF_ROAD_WIDTH_INSET: f32 = 1.5;
const ROUTE_EDGE_INSET: f32 = 0.05;
const HERMITE_MIN_CHORD_SQ: f32 = 0.01;
const HERMITE_ITERATIONS: usize = 5;
const SECTION_LENGTH_HEIGHT: f32 = 0.5;

/// The car a racing line is built for (`AICar`): the section it is in and its heading, both
/// needed to extend the cache backwards behind the first route node.
#[derive(Debug, Clone, Copy)]
pub struct CarContext {
    pub best_section: u16,
    pub direction: Vec2,
}

/// `ExtrapolateRouteBackwards @0x82782580`: up to `count` (section, portal) pairs walking the road
/// backwards from `start_section` (`car_direction` is the way the car faces; each step takes the
/// portal best aligned with the opposite way). Dead ends walk back to the last junction and block
/// the section taken out of it; the third dead end ends the walk.
pub fn extrapolate_route_backwards(count: usize, start_section: u16, car_direction: Vec2, sections: &[AiSection]) -> Vec<(u16, u8)> {
    const NO_PORTAL: u8 = 0xFF;
    const MAX_STUCK: i32 = 2;
    let Some(start) = sections.get(start_section as usize) else { return Vec::new() };
    if count == 0 {
        return Vec::new();
    }
    let use_shortcuts = start.flags & AiSection::FLAG_NO_GO != 0;
    let use_ai_shortcuts = start.flags & AiSection::FLAG_AI_SHORTCUT != 0;
    let backwards = -car_direction;
    let (mut blocked, mut previous, mut stuck) = (-1i32, -1i32, 0);
    let mut current = start_section as i32;
    let mut generated = 0usize;
    // entries [0, generated) are final; slot `generated` is being built
    let mut slots: Vec<(u16, u8)> = vec![(0, NO_PORTAL); count + 1];
    loop {
        let mut section = &sections[current as usize];
        if section.portals.len() == 1 {
            slots[generated].1 = 0;
            stuck += 1;
            if stuck > MAX_STUCK {
                break;
            }
            // walk back to the last generated section carrying the junction bit
            let mut resumed = false;
            for back in (0..generated).rev() {
                current = slots[back].0 as i32;
                section = &sections[current as usize];
                if section.flags & AiSection::FLAG_JUNCTION != 0 {
                    blocked = slots[back + 1].0 as i32;
                    generated = back;
                    resumed = true;
                    break;
                }
            }
            if !resumed {
                break;
            }
        }
        let (mut exit_to, mut best_ahead, mut best_portal): (i32, f32, Option<&crate::data::Portal>) = (-1, -f32::MAX, None);
        for portal in &section.portals {
            let linked = portal.link_section as i32;
            if linked == blocked || linked == previous {
                continue;
            }
            let Some(next) = sections.get(linked as usize) else { continue };
            if !use_shortcuts && next.flags & AiSection::FLAG_NO_GO != 0 {
                continue;
            }
            if !use_ai_shortcuts && next.flags & AiSection::FLAG_AI_SHORTCUT != 0 {
                continue;
            }
            let middle = next.middle();
            let leads_to = Vec2::new(middle.x - portal.position.x, middle.z - portal.position.z);
            if is_zero(leads_to) {
                continue;
            }
            let ahead = normalise(leads_to).dot(backwards);
            if ahead > best_ahead {
                best_ahead = ahead;
                exit_to = linked;
                best_portal = Some(portal);
            }
        }
        let (Some(best_portal), true) = (best_portal, exit_to >= 0) else { break };
        slots[generated].0 = exit_to as u16;
        slots[generated].1 = NO_PORTAL;
        // the exit section's own portal at the same 3D position
        let exit_section = &sections[exit_to as usize];
        let same = |a: Vec3, b: Vec3| !((a.x - b.x).abs() > SIMILAR_EPSILON) && !((a.y - b.y).abs() > SIMILAR_EPSILON) && !((a.z - b.z).abs() > SIMILAR_EPSILON);
        if let Some(i) = exit_section.portals.iter().position(|p| same(p.position, best_portal.position)) {
            slots[generated].1 = i as u8;
        }
        if slots[generated].1 == NO_PORTAL {
            generated = generated.saturating_sub(1);
            break;
        }
        generated += 1;
        previous = current;
        current = exit_to;
        if generated >= count {
            break;
        }
    }
    slots.truncate(generated.min(count));
    slots
}

fn is_zero(v: Vec2) -> bool {
    !(v.x.abs() > ZERO_EPSILON) && !(v.y.abs() > ZERO_EPSILON)
}
fn is_similar(a: Vec2, b: Vec2) -> bool {
    !((a.x - b.x).abs() > SIMILAR_EPSILON) && !((a.y - b.y).abs() > SIMILAR_EPSILON)
}
fn valid(v: Vec2) -> bool {
    v.x == v.x && v.y == v.y
}
/// The shared 2D normalise: zero stays zero.
fn normalise(v: Vec2) -> Vec2 {
    let l2 = v.x * v.x + v.y * v.y;
    if l2 == 0.0 { Vec2::ZERO } else { v / l2.sqrt() }
}
fn magnitude(v: Vec2) -> f32 {
    let l2 = v.x * v.x + v.y * v.y;
    if l2 == 0.0 { 0.0 } else { l2.sqrt() }
}

/// `GetSimpleHermite @0x827767F0`: the cubic Hermite through A and B with tangents `in`/`out`.
pub fn hermite(a: Vec2, b: Vec2, tangent_in: Vec2, tangent_out: Vec2, t: f32) -> Vec2 {
    let (t2, t3) = (t * t, t * t * t);
    let h1 = 2.0 * t3 - 3.0 * t2 + 1.0;
    let h2 = 1.0 - h1;
    let h3 = t3 - 2.0 * t2 + t;
    let h4 = t3 - t2;
    a * h1 + b * h2 + tangent_in * h3 + tangent_out * h4
}

/// `GetIterativeHermite @0x82776D70`: the curve parameter whose point projects onto `interp` along
/// the chord A -> B, by five relaxation steps. Returns (parameter, point).
pub fn hermite_iterative(a: Vec2, b: Vec2, tangent_in: Vec2, tangent_out: Vec2, interp: f32) -> (f32, Vec2) {
    let delta = b - a;
    let length_sq = delta.x * delta.x + delta.y * delta.y;
    if HERMITE_MIN_CHORD_SQ > length_sq || !(length_sq.abs() > ZERO_EPSILON) {
        return (0.0, a);
    }
    let line = delta / length_sq;
    let mut guess = interp;
    for _ in 0..HERMITE_ITERATIONS {
        let point = hermite(a, b, tangent_in, tangent_out, guess);
        let new_interp = line.dot(point - a);
        let error = new_interp - interp;
        guess -= error * 0.5;
        guess = guess.max(0.0).min(1.0);
    }
    if guess.is_nan() {
        return (0.0, a);
    }
    (guess, hermite(a, b, tangent_in, tangent_out, guess))
}

/// `Calc2DIntersectionEquationData`: where line P1->P2 meets Q1->Q2 as parameters (along P, along Q).
pub fn intersection_parameters(p1: Vec2, p2: Vec2, q1: Vec2, q2: Vec2) -> Option<(f32, f32)> {
    let (dq, dp) = (q2 - q1, p2 - p1);
    let denom = dp.x * dq.y - dp.y * dq.x;
    if denom == 0.0 {
        return None;
    }
    let r = p1 - q1;
    let inv = 1.0 / denom;
    Some(((r.y * dq.x - r.x * dq.y) * inv, (r.y * dp.x - r.x * dp.y) * inv))
}

/// `DistancePointToLine @0x8276DDB8`: the signed perpendicular distance from a point to a line.
pub fn distance_point_to_line(point: Vec2, start: Vec2, end: Vec2) -> f32 {
    let line = end - start;
    let to_point = point - start;
    let len = magnitude(line);
    if len == 0.0 {
        return magnitude(to_point);
    }
    (line.x * to_point.y - line.y * to_point.x) / len
}

/// `SectionData` (Route/BrnRacingLine.h): one cached section.
#[derive(Debug, Clone)]
pub struct SectionData {
    pub entrance: Vec2,
    pub exit: Vec2,
    /// Index into the AI sections.
    pub section: usize,
    /// Index of the target portal in that section.
    pub target_portal: usize,
    pub hng: HardNoGoMap,
    pub cached_index: i32,
    pub target_up_to_date: bool,
}

impl SectionData {
    fn empty() -> Self {
        let hng = HardNoGoMap::default();
        Self { entrance: Vec2::ZERO, exit: Vec2::ZERO, section: 0, target_portal: 0, hng, cached_index: EMPTY_SLOT, target_up_to_date: false }
    }
}

/// `RacingLine` plus the generator's functions.
#[derive(Debug, Clone)]
pub struct RacingLine {
    sections: Arc<Vec<AiSection>>,
    cache: Vec<SectionData>,
    pub first_section_in_cache: i32,
    pub last_section_in_cache: i32,
    pub default_perpendicular_offset: f32,
    pub definite_destination: bool,
    pub road_placement: f32,
    pub stretch_distance_for_hng: [f32; MAP_WIDTH],
    pub section_to_spread: i32,
    pub backwards_step: i32,
    pub hng_line_start: i32,
    pub spread_distance: f32,
    pub is_initialised: bool,
    pub centre_line_here_known: bool,
    pub centre_here: Vec2,
    pub centre_ahead: Vec2,
    pub last_known_section: i32,
    /// `mfCentreLineAhead` / `mfCentreLineAheadRecip`: how far toward the centre line the fan may
    /// point before being penalised (random 0.985..0.9975 per driver, set in `AIDriver::Prepare`).
    pub centre_line_ahead: f32,
    pub centre_line_ahead_recip: f32,
    /// `mCarPos`, and what the traffic contributor reports for braking.
    pub car_pos: Vec3,
    pub immediate_distance_to_traffic_impact: f32,
    pub immediate_approach_speed_of_traffic_ahead: f32,
}

impl RacingLine {
    pub fn new(sections: Arc<Vec<AiSection>>) -> Self {
        let mut r = Self {
            sections,
            cache: vec![SectionData::empty(); CACHE_SLOTS],
            first_section_in_cache: 0,
            last_section_in_cache: 0,
            default_perpendicular_offset: 0.0,
            definite_destination: false,
            road_placement: 0.0,
            stretch_distance_for_hng: [0.0; MAP_WIDTH],
            section_to_spread: 0,
            backwards_step: -1,
            hng_line_start: 0,
            spread_distance: 0.0,
            is_initialised: false,
            centre_line_here_known: false,
            centre_here: Vec2::ZERO,
            centre_ahead: Vec2::ZERO,
            last_known_section: INVALID_SECTION,
            centre_line_ahead: 0.9975,
            centre_line_ahead_recip: 1.0 / (1.0 - 0.9975),
            car_pos: Vec3::ZERO,
            immediate_distance_to_traffic_impact: 100.0,
            immediate_approach_speed_of_traffic_ahead: 0.0,
        };
        r.clear_section_cache();
        r
    }

    /// `AIDriver::Prepare`'s draw: set how far toward the centre line the fan may point.
    pub fn set_centre_line_ahead(&mut self, ahead: f32) {
        self.centre_line_ahead = ahead;
        self.centre_line_ahead_recip = 1.0 / (1.0 - ahead);
    }

    /// `ClearSectionCache @0x8276E090`.
    pub fn clear_section_cache(&mut self) {
        for s in &mut self.cache {
            s.hng.section_index = NO_SECTION;
            s.hng = HardNoGoMap::default();
            s.cached_index = EMPTY_SLOT;
            s.target_up_to_date = false;
        }
        self.section_to_spread = 0;
        self.backwards_step = -1;
        self.hng_line_start = 0;
    }

    fn slot(index: i32) -> usize {
        (index & CACHE_MASK) as usize
    }
    /// `GetSectionPointer`.
    pub fn section_data(&self, index: i32) -> &SectionData {
        &self.cache[Self::slot(index)]
    }
    fn section_data_mut(&mut self, index: i32) -> &mut SectionData {
        &mut self.cache[Self::slot(index)]
    }
    /// `CacheUpToDate`.
    pub fn cache_up_to_date(&self, index: i32) -> bool {
        self.section_data(index).cached_index == index
    }
    fn ai_section(&self, index: i32) -> &AiSection {
        &self.sections[self.section_data(index).section]
    }

    // ---------------------------------------------------------------- section lookup

    /// `GetLocalSectionID @0x82776280`: the cached section containing `pos`, trying the seed, its
    /// neighbours, then the rest of the window.
    pub fn local_section_id(&self, pos: Vec2, section_id: i32) -> i32 {
        if !self.is_initialised {
            return INVALID_SECTION;
        }
        // C++ GetLocalSectionID: only the +1 / -1 probes are guarded by CacheUpToDate; the seed
        // and the two walks test IsInsideSectionFast directly.
        let inside = |i: i32| self.ai_section(i).is_inside(pos);
        let cached_inside = |i: i32| self.cache_up_to_date(i) && inside(i);
        if section_id == INVALID_SECTION {
            return (self.first_section_in_cache..=self.last_section_in_cache).find(|&i| inside(i)).unwrap_or(INVALID_SECTION);
        }
        if inside(section_id) {
            return section_id;
        }
        for i in [section_id + 1, section_id - 1] {
            if cached_inside(i) {
                return i;
            }
        }
        for i in (section_id + 2)..=self.last_section_in_cache {
            if inside(i) {
                return i;
            }
        }
        for i in (self.first_section_in_cache..=(section_id - 2)).rev() {
            if inside(i) {
                return i;
            }
        }
        INVALID_SECTION
    }

    /// `GetNearSectionID @0x827765A8`: the seed and its two neighbours only.
    pub fn near_section_id(&self, pos: Vec2, section_id: i32) -> i32 {
        if !self.is_initialised {
            return INVALID_SECTION;
        }
        // C++ GetNearSectionID: the seed is tested directly; +1 and -1 need CacheUpToDate.
        if self.ai_section(section_id).is_inside(pos) {
            return section_id;
        }
        [section_id + 1, section_id - 1].into_iter().find(|&i| self.cache_up_to_date(i) && self.ai_section(i).is_inside(pos)).unwrap_or(INVALID_SECTION)
    }

    /// `GetSectionPortal @0x827685B8`: the target portal's two ends (boundary line 0).
    fn section_portal(&self, index: i32) -> Option<(Vec2, Vec2)> {
        let d = self.section_data(index);
        let line = self.sections[d.section].portals.get(d.target_portal)?.boundary_lines.first()?;
        Some((line.start, line.end))
    }

    /// `GuessInwardsSectionPortal @0x82775E50`: when the previous section is not cached, assume the
    /// section is a quad and take the edge opposite its target portal's.
    fn guess_inwards_section_portal(&self, index: i32) -> (Vec2, Vec2) {
        let (left, right) = self.section_portal(index).unwrap_or((Vec2::ZERO, Vec2::ZERO));
        let c = &self.ai_section(index).corners;
        let matched = (0..4).find(|&edge| is_similar(c[(edge + 3) % 4], left) && is_similar(c[edge], right));
        match matched {
            Some(e) => (c[(e + 2) % 4], c[(e + 1) % 4]),
            // "Failed to match portal with section edge": retail reports it and carries on with -1
            None => (c[(4 - 1 + 2) % 4], c[0]),
        }
    }

    /// `LookForStraightSectionAhead @0x82775C10`.
    pub fn look_for_straight_section_ahead(&self, index: i32) -> i32 {
        let mut i = index + 1;
        while i < self.last_section_in_cache {
            if self.ai_section(i).flags & AiSection::FLAG_JUNCTION == 0 {
                return i - 1;
            }
            i += 1;
        }
        self.last_section_in_cache
    }
    /// `LookForStraightSectionBehind @0x82775D30` (returns the section itself, not +1).
    pub fn look_for_straight_section_behind(&self, index: i32) -> i32 {
        let mut i = index - 1;
        while i > self.first_section_in_cache {
            if self.ai_section(i).flags & AiSection::FLAG_JUNCTION == 0 {
                return i;
            }
            i -= 1;
        }
        self.first_section_in_cache
    }
    /// `IsAJunction`.
    pub fn is_a_junction(&self, index: i32) -> bool {
        self.ai_section(index).flags & AiSection::FLAG_JUNCTION != 0
    }

    // ---------------------------------------------------------------- geometry

    /// `GetSectionInterpPosition @0x827815F8`: how far along the section's entrance -> exit chord
    /// a position projects.
    pub fn section_interp_position(&self, index: i32, pos: Vec2) -> f32 {
        let d = self.section_data(index);
        let axis = d.exit - d.entrance;
        if is_zero(axis) {
            return 0.0;
        }
        axis.dot(pos - d.entrance) / axis.dot(axis)
    }

    /// `GetHalfRoadWidthHere @0x8278EC08`.
    pub fn half_road_width_here(&mut self, pos: Vec2) -> f32 {
        let section = self.local_section_id(pos, self.last_known_section);
        if section == INVALID_SECTION || section - 1 < self.first_section_in_cache {
            return HALF_ROAD_WIDTH_FALLBACK;
        }
        self.last_known_section = section;
        let interp = self.section_interp_position(section, pos);
        let width = self.section_data(section).hng.estimated_road_width(interp);
        (width * 0.5 - HALF_ROAD_WIDTH_INSET).max(HALF_ROAD_WIDTH_MIN)
    }

    /// `GetRouteCentre @0x8278F408`: the middle of the section's maximal span at its exit end.
    pub fn route_centre(&self, index: i32) -> Vec2 {
        let (l, r) = self.section_data(index).hng.find_maximal_edges(1.0);
        (l + r) * 0.5
    }

    /// `CalculateIntersectionWithProjectedRoute @0x8278F188`: a junction's exit is where the
    /// projected straight route crosses the section's maximal span (clamped 5 % in from an edge,
    /// or the span's middle if it misses).
    pub fn calculate_intersection_with_projected_route(&mut self, index: i32, from: Vec2, to: Vec2) {
        let (left, right) = self.section_data(index).hng.find_maximal_edges(1.0);
        let hit = intersection_parameters(from, to, left, right);
        let point = match hit {
            Some((a, _)) if !(0.0..=1.0).contains(&a) => (left + right) * 0.5,
            None => (left + right) * 0.5,
            Some((_, b)) if b < 0.0 => left + (right - left) * ROUTE_EDGE_INSET,
            Some((_, b)) if b > 1.0 => right + (left - right) * ROUTE_EDGE_INSET,
            Some((a, _)) => from + (to - from) * a,
        };
        let d = self.section_data_mut(index);
        d.cached_index = index;
        d.target_up_to_date = false;
        d.exit = point;
    }

    /// `SetupSectionExit @0x8278F548`.
    pub fn setup_section_exit(&mut self, index: i32) {
        let centre = self.route_centre(index);
        self.section_data_mut(index).exit = centre;
    }

    /// `SetUpIncomingPortalTarget @0x8278F878`: the entrance is the previous section's exit, or
    /// the middle of this map's span at the entrance end.
    pub fn set_up_incoming_portal_target(&mut self, index: i32) {
        let entrance = if self.is_target_up_to_date(index - 1) {
            self.section_data(index - 1).exit
        } else {
            let (l, r) = self.section_data(index).hng.find_maximal_edges(0.0);
            (l + r) * 0.5
        };
        self.section_data_mut(index).entrance = entrance;
    }

    pub fn is_target_up_to_date(&self, index: i32) -> bool {
        self.cache_up_to_date(index) && self.section_data(index).target_up_to_date
    }
    /// `SetTargetUpToDate`.
    pub fn set_target_up_to_date(&mut self, index: i32) {
        if self.cache_up_to_date(index) {
            self.section_data_mut(index).target_up_to_date = true;
        }
    }

    /// `GenerateInOutVectors @0x82780638`: the Hermite tangents of the section's centre line.
    pub fn in_out_vectors(&self, index: i32) -> (Vec2, Vec2) {
        let d = self.section_data(index);
        let (entrance, exit) = (d.entrance, d.exit);
        if is_similar(entrance, exit) {
            return (Vec2::ZERO, Vec2::ZERO);
        }
        let scale = magnitude(entrance - exit).min(IN_OUT_VECTOR_MAX_LENGTH);
        let tangent_in = if self.cache_up_to_date(index - 1) {
            let prev_entrance = self.section_data(index - 1).entrance;
            if is_similar(entrance, prev_entrance) { exit - entrance } else { entrance - prev_entrance }
        } else {
            exit - entrance
        };
        let tangent_out = if self.cache_up_to_date(index + 1) {
            let next_exit = self.section_data(index + 1).exit;
            if is_similar(exit, next_exit) { exit - entrance } else { next_exit - exit }
        } else {
            exit - entrance
        };
        (normalise(tangent_in) * scale, normalise(tangent_out) * scale)
    }

    /// `GetCentreCentreLineHere @0x8278E930`: the closest point on the centre line to `target`
    /// and one a little further along it. False when no section's curve could be sampled.
    pub fn centre_line_here(&mut self, car_pos: Vec2, target: Vec2) -> (bool, Vec2, Vec2) {
        let local = self.local_section_id(car_pos, self.last_known_section);
        let (first, last) = if local == INVALID_SECTION {
            (self.first_section_in_cache, self.last_section_in_cache)
        } else {
            self.last_known_section = local;
            ((local - 1).max(self.first_section_in_cache), (local + 1).min(self.last_section_in_cache))
        };
        let mut best = f32::MAX;
        let (mut here, mut ahead) = (target, target);
        // C++ GetCentreCentreLineHere (BrnRacingLineGenerator.cpp:1210-1310) reads every section in
        // the window with no CacheUpToDate test; a stale slot is used as it stands.
        for index in first..=last {
            let raw = self.section_interp_position(index, target);
            // the console's fsel clamps: NaN ends up as 1.0
            let interp = if -raw >= 0.0 { 0.0 } else { raw };
            let d = self.section_data(index);
            let (entrance, exit) = (d.entrance, d.exit);
            if is_similar(entrance, exit) {
                continue;
            }
            let (tin, tout) = self.in_out_vectors(index);
            let clamped = if 1.0 - interp >= 0.0 { interp } else { 1.0 };
            let (param, point) = hermite_iterative(entrance, exit, tin, tout, clamped);
            let distance = magnitude(point - target);
            if distance > best {
                continue;
            }
            best = distance;
            here = point;
            let (mut ahead_param, mut mirror) = (param + CENTRE_LINE_AHEAD_STEP, false);
            if ahead_param > 1.0 {
                ahead_param = param - CENTRE_LINE_AHEAD_STEP;
                mirror = true;
            }
            ahead = hermite(entrance, exit, tin, tout, ahead_param);
            if mirror {
                ahead = here - (ahead - here);
            }
        }
        if best != f32::MAX {
            (true, here, ahead)
        } else {
            (false, target, target)
        }
    }

    /// The `AIDriver::Update` step around `GetCentreCentreLineHere`: latch the here/ahead pair the
    /// perpendicular-distance queries read.
    pub fn update_centre_line(&mut self, car_pos: Vec2, target: Vec2) {
        let (known, here, ahead) = self.centre_line_here(car_pos, target);
        self.centre_line_here_known = known;
        self.centre_here = here;
        self.centre_ahead = ahead;
    }

    /// `GetPointAndNormalOnCurve @0x82780B18`: the centre line at `interp` along a section and the
    /// unit normal there (`(-t.y, t.x)` of the tangent).
    pub fn point_and_normal_on_curve(&self, index: i32, interp: f32) -> (Vec2, Vec2) {
        let (tin, tout) = self.in_out_vectors(index);
        let d = self.section_data(index);
        let (start, mut end) = (d.entrance, d.exit);
        let mut point = start;
        if is_similar(start, end) {
            if index >= self.last_section_in_cache {
                return (point, Vec2::X);
            }
            end = self.section_data(index + 1).exit;
            if is_similar(start, end) {
                return (point, Vec2::X);
            }
        }
        let (param, p) = hermite_iterative(start, end, tin, tout, interp);
        point = p;
        let (mut ahead_param, mut backwards) = (param + CURVE_NORMAL_STEP, false);
        if ahead_param > 1.0 {
            ahead_param = param - CURVE_NORMAL_STEP;
            backwards = true;
        }
        let ahead = hermite(start, end, tin, tout, ahead_param);
        let mut normal = if backwards { Vec2::new(ahead.y - point.y, point.x - ahead.x) } else { Vec2::new(point.y - ahead.y, ahead.x - point.x) };
        if is_zero(normal) {
            // the degenerate chord arm, with the console's opposite sign
            normal = Vec2::new(end.y - start.y, start.x - end.x);
        }
        normal = normal / (normal.x * normal.x + normal.y * normal.y).sqrt();
        debug_assert!(valid(point));
        (point, normal)
    }

    /// `GetPointFarAhead @0x827900A0`: walk `distance_ahead` metres along the cached sections from
    /// the one containing `from`, then return the centre-line point there (pushed sideways by the
    /// road placement) and the line's direction. None when the walk leaves the cache.
    pub fn point_far_ahead(&mut self, distance_ahead: f32, from: Vec2) -> Option<(Vec2, Vec2)> {
        let mut index = self.local_section_id(from, self.last_known_section);
        if index == INVALID_SECTION || !self.section_data(index).hng.is_ready() {
            return None;
        }
        let interp_in_section = self.section_interp_position(index, from);
        let mut remaining = self.section_data(index).hng.section_length(SECTION_LENGTH_HEIGHT) * interp_in_section + distance_ahead;
        let mut section_length = 0.0;
        let mut found = false;
        while index <= self.last_section_in_cache {
            let d = self.section_data(index);
            if !d.hng.is_ready() {
                break;
            }
            section_length = d.hng.section_length(SECTION_LENGTH_HEIGHT);
            if section_length > remaining {
                found = true;
                break;
            }
            remaining -= section_length;
            index += 1;
        }
        if !found {
            return None;
        }
        let raw = remaining / section_length;
        let interp = if -raw >= 0.0 { 0.0 } else { raw };
        let interp = if 1.0 - interp >= 0.0 { interp } else { 1.0 };
        let (point, normal) = self.point_and_normal_on_curve(index, interp);
        Some((normal * self.road_placement + point, Vec2::new(normal.y, -normal.x)))
    }

    /// `GetPerpendicularDistanceToCentreLine`: signed distance to the here -> ahead line.
    pub fn perpendicular_distance_to_centre_line(&self, pos: Vec2, default: f32) -> f32 {
        if !self.centre_line_here_known {
            return default;
        }
        distance_point_to_line(pos, self.centre_here, self.centre_ahead)
    }

    /// `GetRoadPositionAsPercentage @0x8278FFB0`: how far off the centre line, as a fraction of the
    /// half road width.
    pub fn road_position_as_percentage(&mut self, car_pos: Vec2) -> f32 {
        if !self.is_initialised {
            return 0.0;
        }
        let perpendicular = self.perpendicular_distance_to_centre_line(car_pos, 0.0);
        let half = self.half_road_width_here(car_pos);
        if half == 0.0 {
            return 0.0;
        }
        (perpendicular / half).abs()
    }

    /// `RaceLineDefaultsToSlamPlayer @0x82777730`.
    pub fn race_line_defaults_to_slam_player(&mut self, target: Vec3) {
        self.default_perpendicular_offset = self.perpendicular_distance_to_centre_line(Vec2::new(target.x, target.z), self.road_placement);
        self.definite_destination = true;
    }

    // ---------------------------------------------------------------- caching

    /// `SetUpHardNoGoMap @0x82780518`: bind the section's map to its portal edge and the previous
    /// section's (or the guessed opposite edge), and clear it.
    pub fn set_up_hard_no_go_map(&mut self, index: i32) {
        if !self.cache_up_to_date(index) || self.section_data(index).hng.section_index == index {
            return;
        }
        let (cl, cr) = self.section_portal(index).unwrap_or((Vec2::ZERO, Vec2::ZERO));
        let (pl, pr) = if self.cache_up_to_date(index - 1) { self.section_portal(index - 1).unwrap_or((Vec2::ZERO, Vec2::ZERO)) } else { self.guess_inwards_section_portal(index) };
        let hng = &mut self.section_data_mut(index).hng;
        hng.prepare(index);
        hng.set_corners(cl, cr, pl, pr);
        hng.clear_map();
    }

    /// `CacheLocalSections @0x8278ECE8`: refill every stale slot from the route's nodes; negative
    /// indices (behind the first node) are filled by walking the road backwards from the car's
    /// section. Returns the first cached section index (0 when the car has no section to walk
    /// back from).
    pub fn cache_local_sections(&mut self, route: &Route, car: Option<&CarContext>) -> i32 {
        let mut needs_extrapolation = false;
        for index in self.first_section_in_cache..=self.last_section_in_cache {
            if self.cache_up_to_date(index) {
                continue;
            }
            if index < 0 {
                needs_extrapolation = true;
                continue;
            }
            let Some(node) = route.node(index as usize) else { continue };
            let d = self.section_data_mut(index);
            d.cached_index = index;
            d.target_up_to_date = false;
            d.section = node.section as usize;
            d.target_portal = node.portal as usize;
        }
        if !needs_extrapolation {
            return self.first_section_in_cache;
        }
        let Some(car) = car else { return 0 };
        let wanted = (-self.first_section_in_cache) as usize;
        let direction = match route.nodes() {
            [a, b, ..] => normalise(b.position() - a.position()),
            _ => car.direction,
        };
        let generated = extrapolate_route_backwards(wanted.min(CACHE_SLOTS), car.best_section, direction, &self.sections);
        let mut slot_index = -1;
        for (section, portal) in generated {
            let d = self.section_data_mut(slot_index);
            d.cached_index = slot_index;
            d.target_up_to_date = false;
            d.section = section as usize;
            d.target_portal = portal as usize;
            slot_index -= 1;
        }
        slot_index + 1
    }

    /// `InitialiseRacingLine @0x8278FB20`: cache up to 16 sections of `route` from node
    /// `section_index`, build their maps and set up their entrance/exit targets (junctions project
    /// the straights either side; ordinary sections stop after eight).
    pub fn initialise(&mut self, route: &Route, section_index: i32, car: Option<&CarContext>) {
        self.is_initialised = false;
        let to_cache = (route.node_count() as i32 - section_index).min(CACHE_SLOTS as i32);
        self.first_section_in_cache = section_index;
        self.last_section_in_cache = section_index + to_cache - 1;
        self.first_section_in_cache = self.cache_local_sections(route, car);
        for index in self.first_section_in_cache..=self.last_section_in_cache {
            self.set_up_hard_no_go_map(index);
        }
        for index in self.first_section_in_cache..=self.last_section_in_cache {
            if self.is_target_up_to_date(index) {
                continue;
            }
            if self.is_a_junction(index) {
                let ahead = self.look_for_straight_section_ahead(index);
                let behind = self.look_for_straight_section_behind(index);
                let centre_ahead = self.route_centre(ahead);
                let centre_behind = self.route_centre(behind);
                if index == ahead || index == behind {
                    self.setup_section_exit(index);
                } else {
                    self.calculate_intersection_with_projected_route(index, centre_behind, centre_ahead);
                }
                self.set_target_up_to_date(index);
                self.set_up_incoming_portal_target(index);
            } else {
                self.setup_section_exit(index);
                self.set_target_up_to_date(index);
                self.set_up_incoming_portal_target(index);
                if index - self.first_section_in_cache > MAX_NON_JUNCTION_SETUPS {
                    break;
                }
            }
        }
        self.is_initialised = true;
    }

    // ---------------------------------------------------------------- hard no-go work

    /// `DropHardNoGoLinesIntoMap @0x8278F600`: place the next batch of the section's no-go lines.
    fn drop_hard_no_go_lines_into_map(&mut self) {
        let index = self.section_to_spread;
        let start = self.hng_line_start;
        let section = self.section_data(index).section;
        let sections = Arc::clone(&self.sections);
        let done = self.section_data_mut(index).hng.make_map(&sections[section].no_go_lines, start, start + MAX_HNG_LINES_PER_FRAME);
        if done {
            self.backwards_step += 1;
        } else {
            self.hng_line_start += MAX_HNG_LINES_PER_FRAME;
        }
    }
    fn finished_spreading_back(&mut self) {
        self.section_to_spread += 1;
        self.backwards_step = -1;
        self.hng_line_start = 0;
    }
    fn has_spread_finished(&self) -> bool {
        self.stretch_distance_for_hng.iter().all(|&s| s < 0.0)
    }

    /// `SpreadHNGBackOneStep @0x8278F680`: one slice of the round-robin hard-no-go work. True when
    /// there is nothing left to do.
    pub fn spread_hng_back_one_step(&mut self) -> bool {
        if !self.is_initialised || self.section_to_spread > self.last_section_in_cache {
            return true;
        }
        if self.section_to_spread < self.first_section_in_cache {
            self.section_to_spread = self.first_section_in_cache;
        }
        match self.backwards_step {
            -1 => {
                self.drop_hard_no_go_lines_into_map();
                false
            }
            0 => {
                let (index, spread) = (self.section_to_spread, self.spread_distance);
                let mut stretch = self.stretch_distance_for_hng;
                self.section_data_mut(index).hng.spread_along_track(&mut stretch, spread);
                self.stretch_distance_for_hng = stretch;
                self.backwards_step += 1;
                false
            }
            step => {
                let previous = self.section_to_spread - step;
                if previous < self.first_section_in_cache || !self.section_data(previous).hng.is_ready() {
                    self.finished_spreading_back();
                    return false;
                }
                let mut stretch = self.stretch_distance_for_hng;
                self.section_data_mut(previous).hng.spread_into_previous(&mut stretch);
                self.stretch_distance_for_hng = stretch;
                if self.has_spread_finished() {
                    self.finished_spreading_back();
                } else {
                    self.backwards_step += 1;
                }
                false
            }
        }
    }

    /// Run the hard-no-go work to completion (retail spreads it over frames, four slices each).
    pub fn finish_hard_no_go_work(&mut self) {
        // every section's own lines, then the back-spread, bounded so a bad state cannot loop
        for _ in 0..100_000 {
            if self.spread_hng_back_one_step() {
                return;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::data::tests::strip;
    use crate::route::{RouteNode, Status};

    /// A route down a strip of `n` sections (20 m long, 10 m wide, along +Z): each node is the
    /// section's exit portal.
    fn straight(n: usize) -> (Arc<Vec<AiSection>>, Route) {
        let sections = Arc::new(strip(n, 0));
        let mut route = Route::default();
        for i in 0..n - 1 {
            let portal = if i == 0 { 0 } else { 1 };
            route.add_node(RouteNode { x: 0.0, y: (i + 1) as f32 * 20.0, distance_to_checkpoint: 0.0, section: i as u16, portal });
        }
        route.status = Status::Complete;
        route.prepare(0);
        (sections, route)
    }

    #[test]
    fn hermite_hits_its_endpoints_and_runs_straight_on_a_straight_chord() {
        let (a, b) = (Vec2::new(0.0, 0.0), Vec2::new(0.0, 20.0));
        let t = Vec2::new(0.0, 10.0);
        assert!((hermite(a, b, t, t, 0.0) - a).length() < 1e-5);
        assert!((hermite(a, b, t, t, 1.0) - b).length() < 1e-5);
        let (param, p) = hermite_iterative(a, b, t, t, 0.25);
        assert!((p.y - 5.0).abs() < 0.05 && p.x.abs() < 1e-5, "{p:?} {param}");
        // a degenerate chord answers the start
        assert_eq!(hermite_iterative(a, a, t, t, 0.5), (0.0, a));
    }

    #[test]
    fn initialise_puts_entrances_and_exits_on_the_road_middle() {
        let (sections, route) = straight(6);
        let mut line = RacingLine::new(sections);
        line.initialise(&route, 0, None);
        assert!(line.is_initialised);
        assert_eq!((line.first_section_in_cache, line.last_section_in_cache), (0, 4));
        for i in 0..=4 {
            let d = line.section_data(i);
            assert!(d.target_up_to_date, "section {i}");
            assert!(d.exit.x.abs() < 1e-3, "exit {:?}", d.exit);
            assert!((d.exit.y - (i + 1) as f32 * 20.0 * 0.875 - i as f32 * 20.0 * 0.125).abs() < 2.6, "{:?}", d.exit);
            if i > 0 {
                assert_eq!(d.entrance, line.section_data(i - 1).exit);
            }
        }
    }

    #[test]
    fn point_far_ahead_runs_down_the_middle_of_a_straight_road() {
        let (sections, route) = straight(8);
        let mut line = RacingLine::new(sections);
        line.initialise(&route, 0, None);
        line.finish_hard_no_go_work();
        let (p, dir) = line.point_far_ahead(15.0, Vec2::new(0.5, 3.0)).expect("a point ahead");
        assert!(p.x.abs() < 0.2, "{p:?}");
        assert!(p.y > 10.0, "{p:?}");
        assert!(dir.y.abs() > 0.99 && dir.x.abs() < 0.05, "{dir:?}");
        // road placement pushes the point sideways along the normal
        line.road_placement = 2.0;
        let (q, _) = line.point_far_ahead(15.0, Vec2::new(0.5, 3.0)).unwrap();
        assert!((q.x - p.x).abs() > 1.5, "{q:?} vs {p:?}");
        // asking past the cache fails
        assert!(line.point_far_ahead(5000.0, Vec2::new(0.0, 3.0)).is_none());
    }

    #[test]
    fn centre_line_query_reports_the_perpendicular_offset() {
        let (sections, route) = straight(8);
        let mut line = RacingLine::new(sections);
        line.initialise(&route, 0, None);
        line.finish_hard_no_go_work();
        let car = Vec2::new(3.0, 30.0);
        line.update_centre_line(car, car);
        assert!(line.centre_line_here_known);
        assert!(line.centre_here.x.abs() < 0.1);
        let d = line.perpendicular_distance_to_centre_line(car, 0.0);
        assert!((d.abs() - 3.0).abs() < 0.3, "{d}");
        // 3 m off a 10 m road: half width is 5 - ... clamped >= 3, so the fraction is about 1
        let pct = line.road_position_as_percentage(car);
        assert!(pct > 0.5 && pct < 1.5, "{pct}");
    }

    #[test]
    fn a_no_go_line_pulls_the_exit_off_the_wall() {
        let (sections, route) = straight(6);
        let mut sections = (*sections).clone();
        // a wall across the right 4 m of section 2's exit end
        sections[2].no_go_lines.push(crate::data::BoundaryLine { start: glam::Vec2::new(1.0, 59.5), end: glam::Vec2::new(5.0, 59.5) });
        let mut line = RacingLine::new(Arc::new(sections));
        line.initialise(&route, 0, None);
        let before = line.section_data(2).exit;
        // exits are set at initialise (before lines are dropped), so a later re-target sees the wall
        line.finish_hard_no_go_work();
        line.setup_section_exit(2);
        let after = line.section_data(2).exit;
        assert!(after.x != before.x || after.y != before.y, "{before:?} {after:?}");
    }

    #[test]
    fn extrapolation_walks_the_road_backwards_behind_the_first_node() {
        let sections = strip(10, 0);
        let back = extrapolate_route_backwards(3, 5, Vec2::new(0.0, 1.0), &sections);
        assert_eq!(back.iter().map(|b| b.0).collect::<Vec<_>>(), vec![4, 3, 2]);
        // the portal chosen in each is the one facing the section we came from
        assert!(back.iter().all(|b| b.1 == 1));
        assert!(extrapolate_route_backwards(0, 5, Vec2::Y, &sections).is_empty());
        // facing the other way walks the other way
        let fwd = extrapolate_route_backwards(2, 5, Vec2::new(0.0, -1.0), &sections);
        assert_eq!(fwd.iter().map(|b| b.0).collect::<Vec<_>>(), vec![6, 7]);
    }

    #[test]
    fn a_cache_started_before_the_route_covers_the_sections_behind_the_car() {
        let sections = Arc::new(strip(10, 0));
        let mut route = Route::default();
        // the route starts in section 3 and runs to the end
        for i in 3..9 {
            route.add_node(RouteNode { x: 0.0, y: (i + 1) as f32 * 20.0, distance_to_checkpoint: 0.0, section: i as u16, portal: 1 });
        }
        route.status = Status::Complete;
        route.prepare(0);
        let car = CarContext { best_section: 3, direction: Vec2::Y };
        let mut line = RacingLine::new(sections);
        line.initialise(&route, -2, Some(&car));
        assert_eq!(line.first_section_in_cache, -2);
        assert!(line.is_initialised);
        // a car in section 2's footprint (z 40..60), behind the route's first node, is found
        assert_eq!(line.local_section_id(Vec2::new(0.0, 50.0), INVALID_SECTION), -1);
        line.finish_hard_no_go_work();
        let (p, _) = line.point_far_ahead(15.0, Vec2::new(0.0, 50.0)).expect("a point ahead of a car behind the route");
        assert!(p.y > 60.0 && p.x.abs() < 0.5, "{p:?}");
    }

    #[test]
    fn local_section_lookup_finds_the_cached_section() {
        let (sections, route) = straight(8);
        let mut line = RacingLine::new(sections);
        assert_eq!(line.local_section_id(Vec2::new(0.0, 50.0), INVALID_SECTION), INVALID_SECTION);
        line.initialise(&route, 0, None);
        assert_eq!(line.local_section_id(Vec2::new(0.0, 50.0), INVALID_SECTION), 2);
        assert_eq!(line.local_section_id(Vec2::new(0.0, 50.0), 0), 2);
        assert_eq!(line.near_section_id(Vec2::new(0.0, 50.0), 2), 2);
        assert_eq!(line.near_section_id(Vec2::new(0.0, 50.0), 0), INVALID_SECTION);
    }
}
