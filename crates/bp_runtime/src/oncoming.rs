//! Road-tag oncoming detection from CollisionTag::GetTrafficInfo @0x826763B0,
//! RaceCarEntityModule::UpdateCurrentAISection and BoostStrategy::SetOncomingState.
//! Accept the material halfword, so console blob endianness stays at the adapter boundary.

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum TrafficDirection {
    NoLanes,
    Unknown,
    Valid(f32),
}

pub fn traffic_direction(material: u16) -> TrafficDirection {
    match material & 15 {
        0 => TrafficDirection::NoLanes,
        1 => TrafficDirection::Unknown,
        code => TrafficDirection::Valid((code - 2) as f32 * (1.0 / 14.0) * 6.2831855),
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
enum State {
    #[default]
    False,
    True,
    Previous,
}

#[derive(Debug, Default, Clone)]
pub struct OncomingDetector {
    previous: State,
    active: bool,
    fade: f32,
    no_clue_active: bool,
    no_clue_time: f32,
}

impl OncomingDetector {
    /// `None` means the above-ground ray was invalid, preserving the prior tag state.
    /// `heading` is atan2(car_forward.z, car_forward.x); speed is in m/s.
    pub fn update(
        &mut self,
        dt: f32,
        material: Option<u16>,
        heading: f32,
        speed: f32,
        crashing: bool,
    ) -> bool {
        // BoostStrategy::Update decrements fade once per simulation tick even if the
        // road query returns early. ApplyUpdate's earning predicate sees the latched flag.
        self.fade -= dt;
        let Some(material) = material else {
            return self.active;
        };
        let mut state = State::False;
        match traffic_direction(material) {
            TrafficDirection::Valid(angle) => {
                let heading = if heading < 0.0 {
                    heading + 6.2831855
                } else {
                    heading
                };
                let ratio = (angle - heading).abs() * 0.15915494;
                if ratio > 0.4 && ratio < 0.6 {
                    state = State::True;
                }
                self.no_clue_active = false;
                self.no_clue_time = 0.0;
            }
            TrafficDirection::Unknown => {
                self.no_clue_active = false;
                self.no_clue_time = 0.0;
                state = State::Previous;
            }
            TrafficDirection::NoLanes if self.previous != State::False => {
                self.no_clue_time += dt;
                if !self.no_clue_active {
                    self.no_clue_active = true;
                    state = State::Previous;
                } else if self.no_clue_time <= 0.75 {
                    state = State::Previous;
                } else {
                    self.no_clue_active = false;
                    self.no_clue_time = 0.0;
                }
            }
            TrafficDirection::NoLanes => {}
        }
        if crashing {
            self.previous = state;
            self.active = false;
            return false;
        }
        // The completed decomp defines KF_ONCOMING_MINSPEED as 0.0, not 20 mph.
        if (state == State::True && speed > 0.0) || (self.active && state == State::Previous) {
            self.fade = 0.5;
            self.active = true;
        } else {
            self.active = self.fade > 0.0;
        }
        self.previous = state;
        self.active
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn material_nibble_decodes_all_fourteen_directions() {
        assert_eq!(traffic_direction(0x2000), TrafficDirection::NoLanes);
        assert_eq!(traffic_direction(0x2001), TrafficDirection::Unknown);
        for code in 2..=15 {
            let TrafficDirection::Valid(angle) = traffic_direction(0x2000 | code) else {
                panic!()
            };
            assert_eq!(angle, (code - 2) as f32 * (1.0 / 14.0) * 6.2831855);
        }
    }
    #[test]
    fn direction_uses_heading_and_source_speed_gate() {
        let mut d = OncomingDetector::default();
        assert!(!d.update(0.01, Some(2), 0.0, 30.0, false));
        assert!(!d.update(0.01, Some(2), std::f32::consts::PI, 0.0, false));
        assert!(d.update(0.01, Some(2), -std::f32::consts::PI, 0.01, false));
    }
    #[test]
    fn unknown_keeps_direction_and_invalid_ground_preserves_latch() {
        let mut d = OncomingDetector::default();
        assert!(d.update(0.01, Some(2), std::f32::consts::PI, 10.0, false));
        assert!(d.update(0.6, Some(1), 0.0, 0.0, false));
        assert!(d.update(1.0, None, 0.0, 0.0, false));
        assert!(!d.update(0.01, Some(2), 0.0, 10.0, false));
    }
    #[test]
    fn leaving_known_road_fades_and_crashing_clears() {
        let mut d = OncomingDetector::default();
        assert!(d.update(0.01, Some(2), std::f32::consts::PI, 10.0, false));
        assert!(d.update(0.25, Some(2), 0.0, 10.0, false));
        assert!(!d.update(0.26, Some(2), 0.0, 10.0, false));
        assert!(d.update(0.01, Some(2), std::f32::consts::PI, 10.0, false));
        assert!(!d.update(0.01, Some(2), std::f32::consts::PI, 10.0, true));
    }
    #[test]
    fn no_lanes_has_point_seven_five_seconds_then_half_second_fade() {
        let mut d = OncomingDetector::default();
        assert!(d.update(0.01, Some(2), std::f32::consts::PI, 10.0, false));
        for _ in 0..3 {
            assert!(d.update(0.25, Some(0), 0.0, 10.0, false));
        }
        assert!(d.update(0.25, Some(0), 0.0, 10.0, false));
        assert!(!d.update(0.26, Some(0), 0.0, 10.0, false));
    }
}
