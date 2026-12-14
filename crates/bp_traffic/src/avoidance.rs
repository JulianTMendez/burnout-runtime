//! FuzzyBehaviourLogic::ProcessParamRules @82750C28 and normal/slowing acceleration
//! from UpdateParams_CalcAcceleration @827172B8 / CalcDesiredSpeed @82717928.
//! Inputs come from the runtime adapter; traffic-light and divergent mode policy are separate.
use glam::Vec4;
fn envelope(x: f32, a: f32, b: f32, c: f32, d: f32) -> f32 {
    ((x - a) / (b - a)).min((x - d) / (c - d)).clamp(0., 1.)
}
pub fn scores(rc: Vec4, tl_np: Vec4, queue: Vec4) -> [f32; 6] {
    let dist = [
        envelope(rc.x, -3.5, -1.5, 7., 11.),
        envelope(rc.x, 6., 12., 14., 16.),
        envelope(rc.x, 15., 18., 20., 30.),
    ];
    let height = envelope(rc.y, -2., -1., 3., 5.);
    let lane = envelope(rc.w, -2.5, -1.5, 1.5, 2.5);
    let closing_negative = |x| envelope(x, -1000.1, -1000., -4., -3.);
    let closing_positive = envelope(rc.z, 0., 3., 1000., 1000.1);
    let follow = height.min(
        lane.min((dist[1].min(closing_positive)).max(dist[0].min(1. - closing_negative(rc.z)))),
    );
    let around = height.min(dist[1].max(dist[2]).min(lane.min(1. - closing_positive)));
    let maximum = follow.max(around);
    let time = envelope(queue.x, 2., 8., 1000., 1000.1);
    let sticky = if maximum > 0. && queue.z > 0. {
        1.
    } else {
        queue.y.max(maximum).min(time) + queue.z
    };
    [
        sticky,
        follow,
        around,
        envelope(tl_np.x, -0.1, 0.01, 3., 30.),
        envelope(tl_np.y, -0.1, 0., 15., 35.).min(1. - closing_negative(tl_np.z)),
        0.2,
    ]
}
#[derive(Debug, Clone, Copy)]
pub struct Decision {
    pub behaviour: u8,
    pub stop_distance: f32,
    pub target_speed: f32,
}
impl Decision {
    pub fn normal(lane_speed: f32) -> Self {
        Self {
            behaviour: 6,
            stop_distance: f32::MAX,
            target_speed: lane_speed,
        }
    }
}
/// PrecalcBehaviourParams @82717C48. Highest score wins with +.05 tie hysteresis.
pub fn decide(
    rc: Vec4,
    tl_np: Vec4,
    queue: Vec4,
    speed: f32,
    lane_speed: f32,
    next_speed: f32,
    random: f32,
) -> Decision {
    let scores = scores(rc, tl_np, queue);
    let mut action = 0;
    let mut best = 0.;
    for (i, &score) in scores.iter().enumerate() {
        if score > best {
            action = i;
            best = score + 0.05;
        }
    }
    match action {
        0 => Decision {
            behaviour: 2,
            stop_distance: 2.,
            target_speed: (random + 1.) * 4.,
        },
        1 => Decision {
            behaviour: 1,
            stop_distance: (rc.x - 10.).max(0.),
            target_speed: 0.,
        },
        2 => Decision {
            behaviour: 3,
            stop_distance: (rc.x - 10.).max(0.),
            target_speed: (tl_np.y * 0.65).max(speed.min(tl_np.w)).min(lane_speed),
        },
        3 => Decision {
            behaviour: 4,
            stop_distance: tl_np.x - random,
            target_speed: 0.,
        },
        4 => Decision {
            behaviour: 5,
            stop_distance: tl_np.y,
            target_speed: (tl_np.y * 0.65).max(speed.min(next_speed)).min(lane_speed),
        },
        _ => Decision::normal(lane_speed),
    }
}
#[derive(Debug, Clone, Copy)]
pub struct Speed {
    pub current: f32,
    pub last: f32,
    pub acceleration: f32,
    pub braking: bool,
}
impl Speed {
    pub fn new(speed: f32) -> Self {
        Self {
            current: speed,
            last: speed,
            acceleration: 0.,
            braking: false,
        }
    }
    pub fn update(&mut self, decision: Decision, lane_speed: f32, dt: f32) {
        self.last = self.current;
        self.acceleration = match decision.behaviour {
            0 => 0., // Source's recovered static initializer-order bug, not a guessed crash ramp.
            1..=5 => {
                if decision.stop_distance < 0.05 {
                    -20.
                } else {
                    let target = decision.target_speed.clamp(0., f32::MAX);
                    ((target * target - self.current * self.current)
                        / (decision.stop_distance * 2.))
                        .clamp(-20., 8.)
                }
            }
            _ => (lane_speed - self.current).clamp(-8., 8.),
        };
        self.current = (self.current + dt * self.acceleration).max(0.);
        if self.acceleration <= 0. && self.current < 0.05 {
            self.current = 0.;
        }
        self.braking = self.acceleration < -0.6 || (self.current < 2.5 && self.acceleration <= 0.);
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn close_slow_traffic_selects_queue_and_brakes() {
        let d = decide(
            Vec4::splat(f32::MAX),
            Vec4::new(f32::MAX, 3., 8., f32::MAX),
            Vec4::ZERO,
            10.,
            15.,
            2.,
            0.5,
        );
        assert_eq!(d.behaviour, 5);
        let mut s = Speed::new(10.);
        s.update(d, 15., 1. / 60.);
        assert!(s.current < 10. && s.braking);
        assert_eq!(s.acceleration, -16.);
    }
    #[test]
    fn stationary_player_in_front_selects_stop() {
        let d = decide(
            Vec4::new(8., 0., 10., 0.),
            Vec4::splat(f32::MAX),
            Vec4::ZERO,
            10.,
            15.,
            15.,
            0.5,
        );
        assert_eq!(d.behaviour, 1);
        assert_eq!(d.stop_distance, 0.);
    }
    #[test]
    fn missing_obstacles_select_normal_and_stopped_cars_restart() {
        let d = decide(
            Vec4::splat(f32::MAX),
            Vec4::splat(f32::MAX),
            Vec4::ZERO,
            0.,
            15.,
            15.,
            0.5,
        );
        assert_eq!(d.behaviour, 6);
        let mut s = Speed::new(0.);
        s.update(d, 15., 1. / 60.);
        assert!(s.current > 0.);
    }
    #[test]
    fn negative_speed_clamps_and_cutoff_is_only_for_nonpositive_acceleration() {
        let mut s = Speed::new(0.01);
        s.update(
            Decision {
                behaviour: 1,
                stop_distance: 0.,
                target_speed: 0.,
            },
            10.,
            1.,
        );
        assert_eq!(s.current, 0.);
        s.update(Decision::normal(10.), 10., 0.001);
        assert!(s.current > 0. && s.current < 0.05);
    }
}
