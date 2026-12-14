//! UpdateVehiclesJob::CalcTargetPos @0x8291A5E0.
//! This is the target calculation only, not the MoveToTarget or fuzzy decision job.
use crate::lane::LaneFrame;
use glam::Vec3;

#[derive(Debug, Clone, Copy)]
pub struct TargetInput {
    pub across_lane: f32,
    pub swerve: f32,
    pub random_fraction: f32,
    pub speed: f32,
    pub left_neighbour: u16,
    pub right_neighbour: u16,
    pub partial_update: bool,
}
pub fn target_position(frame: LaneFrame, input: TargetInput) -> Vec3 {
    // Initialise @0x82919AD0 supplies the tuning lanes: lane width 4.5;
    // maximum across 0.7; side space 0.9; variation 0.25; max from centre 1.3;
    // reciprocal centring speed 0.125. These are the ship's values, not the leak's.
    let across = input.across_lane + input.swerve * 4.5;
    let distance = if input.partial_update {
        across
    } else {
        let across = across.clamp(-0.7, 0.7);
        let centre = if input.left_neighbour < 0xfffe {
            -0.9
        } else if input.right_neighbour < 0xfffe {
            0.9
        } else {
            0.
        };
        let centre = centre + (input.random_fraction * 0.25 * 2.) - 0.25;
        let speed = (input.speed * 0.125).clamp(0., 1.);
        (centre + (across - centre) * (speed * speed)).clamp(-1.3, 1.3)
    };
    frame.position + frame.right * distance
}
#[cfg(test)]
mod tests {
    use super::*;
    fn input() -> TargetInput {
        TargetInput {
            across_lane: 0.,
            swerve: 0.,
            random_fraction: 0.5,
            speed: 0.,
            left_neighbour: 0xffff,
            right_neighbour: 0xffff,
            partial_update: false,
        }
    }
    fn frame() -> LaneFrame {
        LaneFrame {
            position: Vec3::new(100., 20., 300.),
            forward: Vec3::Z,
            right: Vec3::X,
        }
    }
    #[test]
    fn neighbour_band_sign_and_left_precedence_are_preserved() {
        let mut i = input();
        i.left_neighbour = 2;
        i.right_neighbour = 1;
        assert!((target_position(frame(), i).x - 99.1).abs() < 0.0001);
        i.left_neighbour = 0xfffe;
        assert!((target_position(frame(), i).x - 100.9).abs() < 0.0001);
        i.right_neighbour = 0xfffe;
        assert_eq!(target_position(frame(), i), frame().position);
    }
    #[test]
    fn speed_uses_squared_weight_and_partial_mode_bypasses_clamps() {
        let mut i = input();
        i.speed = 4.;
        i.across_lane = 0.4;
        assert!((target_position(frame(), i).x - 100.1).abs() < 0.0001);
        i.partial_update = true;
        i.swerve = 1.;
        assert!((target_position(frame(), i).x - 104.9).abs() < 0.0001);
        i.partial_update = false;
        i.speed = 8.;
        assert!((target_position(frame(), i).x - 100.7).abs() < 0.0001);
    }
}
