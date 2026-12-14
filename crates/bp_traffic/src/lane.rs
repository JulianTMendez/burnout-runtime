//! BrnTraffic::Section's lane sampling and arc-length operations.
//! Source: SharedClasses/Traffic/BrnTrafficSection.cpp (ARTIST addresses below).

use crate::{Error, Hull, LaneId, Result, Section, TrafficData};
use glam::{Mat4, Vec3};

#[derive(Debug, Clone, Copy)]
pub struct LaneFrame {
    pub position: Vec3,
    pub forward: Vec3,
    pub right: Vec3,
}
impl LaneFrame {
    pub fn matrix(self) -> Mat4 {
        // Vehicle convention: x right, y up, z forwards.
        let up = self.forward.cross(self.right).normalize_or_zero();
        let right = up.cross(self.forward).normalize_or_zero();
        Mat4::from_cols(
            right.extend(0.),
            up.extend(0.),
            self.forward.extend(0.),
            self.position.extend(1.),
        )
    }
}
impl Section {
    pub fn segments(&self) -> usize {
        self.rung_count - 1
    }
    fn segment(&self, parameter: f32) -> Result<(usize, f32)> {
        if !parameter.is_finite() || parameter < 0.0 || parameter >= self.segments() as f32 {
            return Err(Error::Invalid(format!(
                "lane parameter {parameter} outside [0,{})",
                self.segments()
            )));
        }
        Ok((parameter as usize, parameter - parameter.floor()))
    }
    /// CalcPositionAtParameter @0x821F4BD8, CalcDirectionAtParameter @0x821F4DB8,
    /// CalcTransformAtParameter sub_82219030/sub_82207998. Linear rung interpolation.
    pub fn sample(&self, hull: &Hull, parameter: f32) -> Result<LaneFrame> {
        let (i, f) = self.segment(parameter)?;
        let a = hull.rungs[self.rung_offset + i];
        let b = hull.rungs[self.rung_offset + i + 1];
        let ca = a.centre();
        let cb = b.centre();
        let forward = (cb - ca).normalize_or_zero();
        let ar = a.right();
        let right = (ar + (b.right() - ar) * f).normalize_or_zero();
        if forward == Vec3::ZERO || right == Vec3::ZERO {
            return Err(Error::Invalid("degenerate lane frame".into()));
        }
        Ok(LaneFrame {
            position: ca + (cb - ca) * f,
            forward,
            right,
        })
    }
    /// CalcDistanceAlongSection @0x82705900. Length table is section-local.
    pub fn distance(&self, hull: &Hull, parameter: f32) -> Result<f32> {
        let (i, f) = self.segment(parameter)?;
        let l = &hull.cumulative_lengths[self.rung_offset..self.rung_offset + self.rung_count];
        Ok(f * (l[i + 1] - l[i]) + l[i])
    }
    pub fn signed_distance(&self, hull: &Hull, a: f32, b: f32) -> Result<f32> {
        Ok(self.distance(hull, b)? - self.distance(hull, a)?)
    }
    /// CalcParamFromStartParamAndDistanceAlongSection @0x8270FF58.
    /// Preserve the shipped forward-loop bound and [0.001,0.999] fraction clamp.
    pub fn advance_parameter(&self, hull: &Hull, start: f32, distance: f32) -> Result<f32> {
        let (i, f) = self.segment(start)?;
        if !distance.is_finite() {
            return Err(Error::Invalid("non-finite lane distance".into()));
        }
        let l = &hull.cumulative_lengths[self.rung_offset..self.rung_offset + self.rung_count];
        let mut segment_length = l[i + 1] - l[i];
        let result;
        if distance > 0.0 {
            let mut rung = i + 1;
            let mut length = (1.0 - f) * segment_length;
            while length < distance {
                if rung + 1 >= self.segments() {
                    break;
                }
                segment_length = l[rung + 1] - l[rung];
                length += segment_length;
                rung += 1;
            }
            result = if length > distance {
                rung as f32 - ((length - distance) / segment_length).clamp(0.001, 0.999)
            } else {
                rung as f32 - 0.001
            };
        } else {
            let mut rung = i as isize - 1;
            let mut length = f * segment_length;
            while length < -distance {
                if rung < 0 {
                    break;
                }
                segment_length = l[rung as usize + 1] - l[rung as usize];
                length += segment_length;
                rung -= 1;
            }
            result = if length > -distance {
                (rung + 1) as f32 + ((length + distance) / segment_length).clamp(0.001, 0.999)
            } else {
                (rung + 1) as f32 + 0.001
            };
        }
        self.segment(result)?;
        Ok(result)
    }
    /// FindNextStopLineIndex @0x82752A38; fixed parameter units 1/256.
    pub fn next_stop_line(&self, hull: &Hull, parameter: f32) -> Option<usize> {
        assert!(parameter >= 0.0 && parameter < 256.0);
        let fixed = (parameter * 256.0) as u16;
        let range = self.stop_line_offset as usize
            ..self.stop_line_offset as usize + self.stop_line_count as usize;
        let first = range.clone().find(|&i| hull.stop_lines[i] > fixed)?;
        if first == 255 {
            return None;
        }
        range
            .filter(|&i| hull.stop_lines[i] > fixed && hull.stop_lines[i] < u16::MAX)
            .min_by_key(|&i| hull.stop_lines[i])
    }
}

/// Host-side nearest-lane query for inspecting decoded lanes. This does not replace
/// the original WorldMap/traffic PVS routing or spawn-policy logic.
pub fn nearest(data: &TrafficData, p: Vec3, max_distance: f32) -> Option<(LaneId, f32, f32)> {
    let mut best = None;
    let mut min = max_distance * max_distance;
    for (hi, h) in data.hulls.iter().enumerate() {
        for (si, s) in h.sections.iter().enumerate() {
            for i in 0..s.segments() {
                let a = h.rungs[s.rung_offset + i].centre();
                let b = h.rungs[s.rung_offset + i + 1].centre();
                let d = b - a;
                let fraction = ((p - a).dot(d) / d.length_squared()).clamp(0.001, 0.999);
                let q = a + d * fraction;
                let ds = p.distance_squared(q);
                if ds < min {
                    min = ds;
                    best = Some((
                        LaneId {
                            hull: hi as u16,
                            section: si as u8,
                        },
                        i as f32 + fraction,
                        ds.sqrt(),
                    ));
                }
            }
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Rung;
    fn straight() -> (Hull, Section) {
        let h = Hull {
            sections: vec![],
            rungs: (0..4)
                .map(|i| Rung {
                    left: Vec3::new(-2., 0., i as f32 * 10.),
                    right: Vec3::new(2., 0., i as f32 * 10.),
                })
                .collect(),
            cumulative_lengths: vec![0., 10., 20., 30.],
            flows: vec![],
            neighbours: vec![],
            stop_lines: vec![256, 512],
            asset_ids: vec![],
            parked: vec![],
        };
        let s = Section {
            rung_offset: 0,
            rung_count: 4,
            stop_line_offset: 0,
            stop_line_count: 2,
            span: 0,
            forward: [None; 3],
            backward: [None; 3],
            turn_left_probability: 0,
            turn_right_probability: 0,
            neighbour_offset: 0,
            left_neighbour_count: 0,
            right_neighbour_count: 0,
            change_left_probability: 0,
            change_right_probability: 0,
            speed: 10.,
            length: 30.,
        };
        (h, s)
    }
    #[test]
    fn lane_frame_interpolates_positions_without_multiplying_them() {
        let (h, s) = straight();
        let f = s.sample(&h, 1.25).unwrap();
        assert_eq!(f.position, Vec3::new(0., 0., 12.5));
        assert_eq!(f.forward, Vec3::Z);
        assert_eq!(f.right, Vec3::X);
        assert_eq!(f.matrix().transform_vector3(Vec3::Y), Vec3::Y);
    }
    #[test]
    fn distance_is_signed_and_uses_section_local_rungs() {
        let (h, s) = straight();
        assert_eq!(s.signed_distance(&h, 1.5, 0.5).unwrap(), -10.);
        assert_eq!(s.advance_parameter(&h, 0.5, 10.).unwrap(), 1.5);
        assert_eq!(s.advance_parameter(&h, 1.5, -10.).unwrap(), 0.5);
    }
    #[test]
    fn ship_forward_bound_is_preserved_and_endpoints_are_interior() {
        let (h, s) = straight();
        assert_eq!(s.advance_parameter(&h, 0.5, 100.).unwrap(), 1.999);
        assert_eq!(s.advance_parameter(&h, 2.5, -100.).unwrap(), 0.001);
        assert!(s.sample(&h, 3.).is_err());
        assert!(s.sample(&h, f32::NAN).is_err());
    }
    #[test]
    fn stop_line_search_is_strictly_ahead() {
        let (h, s) = straight();
        assert_eq!(s.next_stop_line(&h, 1.), Some(1));
        assert_eq!(s.next_stop_line(&h, 2.), None);
    }
    #[test]
    fn unsorted_stop_lines_return_the_nearest_parameter() {
        let (mut h, s) = straight();
        h.stop_lines = vec![512, 256];
        assert_eq!(s.next_stop_line(&h, 0.5), Some(1));
    }
}
