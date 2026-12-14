//! `BrnAI::HardNoGoMap` (RacingLine/BrnHardNoGoMap.h/.cpp): a 32 x 8 occupancy grid laid over one
//! AI section. Columns run across the road between the section's left and right portal edges,
//! rows run along it from the previous (entrance) portal to the current (exit) portal. The
//! section's no-go lines are rasterised into it; the racing line reads the free span back as the
//! road's usable width. A row is one `i32`, bit n = column n occupied.
use crate::data::BoundaryLine;
use glam::Vec2;

pub const MAP_WIDTH: usize = 32;
pub const MAP_HEIGHT: usize = 8;
/// `KI_NO_SECTION`.
pub const NO_SECTION: i32 = 9999;
/// A cleared row: the two outer columns are solid (`0x80000001`).
const OUTER_COLUMNS: i32 = 0x8000_0001u32 as i32;
const SQUARE_WIDTH: f32 = 0.03125;
const SQUARE_HEIGHT: f32 = 0.125;
const ROW_STEP: f32 = 0.142_857_15;
const COLUMN_STEP: f32 = 0.032_258_064;
const EPSILON: f32 = 1.192_092_9e-7;
const INTERP_ITERATIONS: usize = 5;

#[derive(Debug, Clone)]
pub struct HardNoGoMap {
    pub current_left: Vec2,
    pub current_right: Vec2,
    pub previous_left: Vec2,
    pub previous_right: Vec2,
    map: [i32; MAP_HEIGHT],
    pub section_index: i32,
    pub average_width: f32,
    ready: bool,
}

impl Default for HardNoGoMap {
    fn default() -> Self {
        Self { current_left: Vec2::ZERO, current_right: Vec2::ZERO, previous_left: Vec2::ZERO, previous_right: Vec2::ZERO, map: [0; MAP_HEIGHT], section_index: NO_SECTION, average_width: 0.0, ready: false }
    }
}

impl HardNoGoMap {
    pub fn is_ready(&self) -> bool {
        self.ready
    }
    /// `Prepare`: bind to a section index, not ready until [`Self::clear_map`].
    pub fn prepare(&mut self, section_index: i32) {
        self.section_index = section_index;
        self.ready = false;
    }
    /// `SetCorners @0x82777840`.
    pub fn set_corners(&mut self, current_left: Vec2, current_right: Vec2, previous_left: Vec2, previous_right: Vec2) {
        self.current_left = current_left;
        self.current_right = current_right;
        self.previous_left = previous_left;
        self.previous_right = previous_right;
        self.average_width = (current_left.distance(current_right) + previous_left.distance(previous_right)) * 0.5;
    }
    /// `ClearMap`: every row to the two solid outer columns, and ready.
    pub fn clear_map(&mut self) {
        self.map = [OUTER_COLUMNS; MAP_HEIGHT];
        self.ready = true;
    }
    /// `MakeMap @0x82782F80`: rasterise lines `[start, end)`. True once the whole list is placed.
    pub fn make_map(&mut self, lines: &[BoundaryLine], start: i32, end: i32) -> bool {
        let count = lines.len() as i32;
        let end = end.min(count);
        for i in start.max(0)..end {
            let l = lines[i as usize];
            self.write_into_map(l.start, l.end);
        }
        end == count
    }

    fn row_bit(width: i32) -> i32 {
        (1u32 << width) as i32
    }
    /// `MapSquareOccupiedFast`: the caller guarantees the indices.
    pub fn occupied_fast(&self, width: i32, height: i32) -> bool {
        debug_assert!(self.ready && (0..MAP_WIDTH as i32).contains(&width) && (0..MAP_HEIGHT as i32).contains(&height));
        let m = Self::row_bit(width);
        self.map[height as usize] & m == m
    }
    /// `MapSquareOccupied @0x82768858`: out of range reads as occupied.
    pub fn occupied(&self, width: i32, height: i32) -> bool {
        if !(0..MAP_WIDTH as i32).contains(&width) || !(0..MAP_HEIGHT as i32).contains(&height) {
            return true;
        }
        let m = Self::row_bit(width);
        self.map[height as usize] & m == m
    }
    pub fn set_square(&mut self, width: i32, height: i32) {
        debug_assert!((0..MAP_WIDTH as i32).contains(&width) && (0..MAP_HEIGHT as i32).contains(&height));
        self.map[height as usize] |= Self::row_bit(width);
    }

    /// `SectionLength @0x82777E58`: the left edge's length at interp 0, the right edge's at 1.
    pub fn section_length(&self, interp: f32) -> f32 {
        let left = self.current_left.distance(self.previous_left);
        let right = self.current_right.distance(self.previous_right);
        (right - left) * interp + left
    }

    /// The world point at (`width_interp` across, `height_interp` along): the two side edges are
    /// lerped to the row, then across between them.
    fn square_point(&self, width_interp: f32, height_interp: f32) -> Vec2 {
        let left = (self.current_left - self.previous_left) * height_interp + self.previous_left;
        let right = (self.current_right - self.previous_right) * height_interp + self.previous_right;
        (right - left) * width_interp + left
    }
    /// `GetSquareTopLeft @0x82783088`.
    pub fn square_top_left(&self, width: u32, height: u32) -> Vec2 {
        self.square_point(width as f32 * SQUARE_WIDTH, height as f32 * SQUARE_HEIGHT)
    }
    /// `GetSquareTopRight @0x82783228`.
    pub fn square_top_right(&self, width: u32, height: u32) -> Vec2 {
        self.square_point((width + 1) as f32 * SQUARE_WIDTH, height as f32 * SQUARE_HEIGHT)
    }
    /// `GetSquareCentre @0x827833D0`.
    pub fn square_centre(&self, width: u32, height: u32) -> Vec2 {
        self.square_point((width as f32 + 0.5) * SQUARE_WIDTH, (height as f32 + 0.5) * SQUARE_HEIGHT)
    }

    /// `ConvertInterpToIndex @0x827687D0`.
    pub fn convert_interp_to_index(interp_x: f32, interp_y: f32) -> (i32, i32) {
        let w = ((interp_x * MAP_WIDTH as f32) as i32).clamp(0, MAP_WIDTH as i32 - 1);
        let h = ((interp_y * MAP_HEIGHT as f32) as i32).clamp(0, MAP_HEIGHT as i32 - 1);
        (w, h)
    }

    /// `GetHNGInterpXY @0x82777BA0`: world position -> (across, along) interpolants. Across is a
    /// five-step binary search on which side of the lerped entry/exit chord the point lies.
    pub fn hng_interp_xy(&self, pos: Vec2) -> (f32, f32) {
        let mut interp = 0.5f32;
        let mut step = 0.25f32;
        let (mut cur, mut prev) = (Vec2::ZERO, Vec2::ZERO);
        for _ in 0..INTERP_ITERATIONS {
            cur = (self.current_right - self.current_left) * interp + self.current_left;
            prev = (self.previous_right - self.previous_left) * interp + self.previous_left;
            let up = interp + step;
            let down = interp - step;
            step *= 0.5;
            let a = pos - cur;
            let b = prev - cur;
            let cross = b.x * a.y - b.y * a.x;
            interp = if cross > 0.0 { up } else { down };
        }
        let length = (prev - cur).length();
        let along = if length.abs() > EPSILON { (pos - prev).length() / length } else { 0.0 };
        (interp, along)
    }

    /// `WriteIntoMap @0x82782BC0`: a DDA over the grid between the line's endpoints.
    pub fn write_into_map(&mut self, start: Vec2, end: Vec2) {
        let (sx, sy) = self.hng_interp_xy(start);
        let (ex, ey) = self.hng_interp_xy(end);
        // the console's fsel clamps send a NaN to the maximum
        let clamp = |v: f32, max: f32| {
            let v = if -v >= 0.0 { 0.0 } else { v };
            if max - v >= 0.0 { v } else { max }
        };
        let (mw, mh) = (MAP_WIDTH as f32 - 1.0, MAP_HEIGHT as f32 - 1.0);
        let (sx, sy) = (clamp(sx * MAP_WIDTH as f32, mw), clamp(sy * MAP_HEIGHT as f32, mh));
        let (ex, ey) = (clamp(ex * MAP_WIDTH as f32, mw), clamp(ey * MAP_HEIGHT as f32, mh));
        let (dx, dy) = (ex - sx, ey - sy);
        let (mut steps, mut scale) = (1i32, 0.0f32);
        if dx.abs() > dy.abs() {
            steps = dx.abs() as i32 + 1;
            scale = 1.0 / dx.abs();
        } else if dy != 0.0 {
            steps = dy.abs() as i32 + 1;
            scale = 1.0 / dy.abs();
        }
        let (step_x, step_y) = (dx * scale, dy * scale);
        let (mut x, mut y) = (sx, sy);
        for _ in 0..steps {
            self.set_square(x as i32, y as i32);
            x += step_x;
            y += step_y;
        }
    }

    /// `FindMaximalEdges @0x82783AA8`: the free span of the row at `height_interp`, as
    /// (left edge, right edge). Scanning up from column 0 the first free square's top-right is
    /// the right edge; scanning down from column 31 the first free square's top-left is the left
    /// edge; a side with no free square falls back to its extreme column.
    pub fn find_maximal_edges(&self, height_interp: f32) -> (Vec2, Vec2) {
        let (_, h) = Self::convert_interp_to_index(0.0, height_interp);
        let right = (0..MAP_WIDTH as i32).find(|&w| !self.occupied(w, h)).unwrap_or(0);
        let left = (0..MAP_WIDTH as i32).rev().find(|&w| !self.occupied(w, h)).unwrap_or(MAP_WIDTH as i32 - 1);
        (self.square_top_left(left as u32, h as u32), self.square_top_right(right as u32, h as u32))
    }
    /// `GetEstimatedRoadWidth @0x82783C28`.
    pub fn estimated_road_width(&self, height_interp: f32) -> f32 {
        let (left, right) = self.find_maximal_edges(height_interp);
        right.distance(left)
    }

    /// `DistanceToHardNoGoEdge @0x82777D60`: whether `pos`'s square is occupied, and how far (in
    /// map-width units) the nearest square of the opposite occupancy is. The mask grows with an
    /// arithmetic shift, as on the console.
    pub fn distance_to_hard_no_go_edge(&self, pos: Vec2) -> (bool, f32) {
        let (ix, iy) = self.hng_interp_xy(pos);
        let (w, h) = Self::convert_interp_to_index(ix, iy);
        let bit = Self::row_bit(w);
        let mut row = self.map[h as usize];
        let occupied = row & bit == bit;
        if occupied {
            row = !row;
        }
        if row == -1 {
            return (occupied, 1.0);
        }
        let grow = |m: i32| (m >> 1) | ((m as u32) << 1) as i32;
        let mut rings = 1.0f32;
        let mut mask = grow(bit);
        while mask & row == 0 {
            if mask == -1 {
                break;
            }
            rings += 1.0;
            mask |= grow(mask);
        }
        (occupied, rings * SQUARE_WIDTH)
    }

    /// Carry the stretch budget into a free column below an exhausted one (shared tail of both
    /// spread passes).
    fn inherit_neighbour(stretch: &mut [f32; MAP_WIDTH], w: usize) {
        if w == 0 {
            if stretch[1] > 0.0 {
                stretch[0] = stretch[1];
            }
        } else if w == MAP_WIDTH - 1 {
            if stretch[MAP_WIDTH - 2] > 0.0 {
                stretch[MAP_WIDTH - 1] = stretch[MAP_WIDTH - 2];
            }
        } else {
            let (below, above) = (stretch[w - 1], stretch[w + 1]);
            if below > 0.0 && above > 0.0 {
                stretch[w] = if below >= above { above } else { below };
            }
        }
    }

    /// `SpreadHNGAlongTrack @0x82782E08`: flood the spread budget down the grid so the no-go
    /// region widens as it runs back along the track.
    pub fn spread_along_track(&mut self, stretch: &mut [f32; MAP_WIDTH], spread_distance: f32) {
        *stretch = [0.0; MAP_WIDTH];
        let left_step = self.section_length(0.0) * ROW_STEP;
        let right_step = self.section_length(1.0) * ROW_STEP;
        let delta = (right_step - left_step) * COLUMN_STEP;
        for h in (0..MAP_HEIGHT as i32).rev() {
            let mut row_step = left_step;
            for w in 0..MAP_WIDTH {
                if self.occupied_fast(w as i32, h) {
                    stretch[w] = spread_distance;
                } else if stretch[w] > 0.0 {
                    self.set_square(w as i32, h);
                    stretch[w] -= row_step;
                    if !(stretch[w] > 0.0) {
                        Self::inherit_neighbour(stretch, w);
                    }
                }
                row_step += delta;
            }
        }
    }

    /// `SpreadHNGIntoPreviousSection @0x82777958`: the mirror for the section behind; an occupied
    /// square kills its column's budget and a dead column does not advance the row step.
    pub fn spread_into_previous(&mut self, stretch: &mut [f32; MAP_WIDTH]) {
        let left_step = self.current_left.distance(self.previous_left) * ROW_STEP;
        let right_step = self.current_right.distance(self.previous_right) * ROW_STEP;
        let delta = (right_step - left_step) * COLUMN_STEP;
        for h in (0..MAP_HEIGHT as i32).rev() {
            let mut row_step = left_step;
            for w in 0..MAP_WIDTH {
                if !(stretch[w] > 0.0) {
                    continue;
                }
                if self.occupied_fast(w as i32, h) {
                    stretch[w] = 0.0;
                } else {
                    self.set_square(w as i32, h);
                    stretch[w] -= row_step;
                    if !(stretch[w] > 0.0) {
                        Self::inherit_neighbour(stretch, w);
                    }
                }
                row_step += delta;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A 10 m wide, 20 m long section along +Z: exit edge at z = 20, entrance edge at z = 0.
    fn road() -> HardNoGoMap {
        let mut m = HardNoGoMap::default();
        m.prepare(1);
        m.set_corners(Vec2::new(-5.0, 20.0), Vec2::new(5.0, 20.0), Vec2::new(-5.0, 0.0), Vec2::new(5.0, 0.0));
        m.clear_map();
        m
    }

    #[test]
    fn cleared_map_has_solid_outer_columns_and_a_free_middle() {
        let m = road();
        assert!(m.occupied(0, 3) && m.occupied(31, 3));
        assert!(!m.occupied(1, 3) && !m.occupied(30, 3));
        assert!(m.occupied(-1, 0) && m.occupied(0, 8));
        assert!((m.average_width - 10.0).abs() < 1e-5);
        assert!((m.section_length(0.5) - 20.0).abs() < 1e-5);
    }

    #[test]
    fn maximal_edges_span_columns_one_to_thirty() {
        let m = road();
        let (left, right) = m.find_maximal_edges(0.0);
        // the free columns 1..=30 span 28/32 of the 10 m road
        assert!((left.distance(right) - 8.75).abs() < 1e-3, "{}", left.distance(right));
        assert!(((left + right) * 0.5).x.abs() < 1e-4);
        assert!((m.estimated_road_width(0.0) - 8.75).abs() < 1e-3);
    }

    #[test]
    fn a_no_go_line_narrows_the_free_span() {
        let mut m = road();
        let before = m.estimated_road_width(0.5);
        // a kerb running in from the road's side at mid-length
        let lines = [BoundaryLine { start: Vec2::new(3.0, 10.0), end: Vec2::new(5.0, 10.0) }];
        assert!(m.make_map(&lines, 0, 60));
        assert!(m.estimated_road_width(0.5) < before - 1.0, "{} vs {before}", m.estimated_road_width(0.5));
        // other rows are untouched
        assert!((m.estimated_road_width(0.0) - before).abs() < 1e-3);
    }

    #[test]
    fn interp_inverts_the_patch() {
        let m = road();
        let (x, y) = m.hng_interp_xy(Vec2::new(0.0, 10.0));
        assert!((x - 0.5).abs() < 0.04, "{x}");
        assert!((y - 0.5).abs() < 0.01, "{y}");
        let (x, _) = m.hng_interp_xy(Vec2::new(-4.0, 10.0));
        assert!(x < 0.2 && x > 0.0 || x > 0.8 && x < 1.0, "{x}");
    }

    #[test]
    fn spreading_widens_the_no_go_region_back_along_the_track() {
        let mut ahead = road();
        let mut behind = road();
        ahead.write_into_map(Vec2::new(0.0, 19.0), Vec2::new(0.0, 19.5));
        let mut stretch = [0.0; MAP_WIDTH];
        ahead.spread_along_track(&mut stretch, 30.0);
        assert!(stretch.iter().any(|&s| s > 0.0));
        behind.spread_into_previous(&mut stretch);
        let blocked = |m: &HardNoGoMap| (0..32).filter(|&w| m.occupied(w, 7)).count();
        assert!(blocked(&behind) > 2);
    }

    #[test]
    fn distance_to_edge_reports_occupancy() {
        let m = road();
        let (occupied, d) = m.distance_to_hard_no_go_edge(Vec2::new(0.0, 10.0));
        assert!(!occupied);
        assert!(d > 0.3, "{d}");
        let (occupied, _) = m.distance_to_hard_no_go_edge(Vec2::new(4.9, 10.0));
        assert!(occupied);
    }
}
