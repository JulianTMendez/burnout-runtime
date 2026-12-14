//! Spawn selection and both halves of FillNewHull @0x82743600.
//! Produces requests; entity/physical pool allocation remains the caller's responsibility.
use crate::{random::Random, Error, LaneId, Result, TrafficData};
#[derive(Debug, Clone, Copy)]
pub struct Spawn {
    pub lane: LaneId,
    pub parameter: f32,
    pub vehicle_type: u16,
}
#[derive(Debug, Clone, Copy)]
pub struct Policy {
    pub amount_scale: f32,
    pub big_vehicle_percent: i32,
    pub showtime: bool,
    pub debug_flow_override: Option<u16>,
}
#[derive(Debug, Clone, Copy)]
pub struct ParkedPolicy {
    pub allow_divergent: bool,
    pub camera: glam::Vec3,
}
#[derive(Debug, Clone, Copy)]
pub struct ParkedSpawn {
    pub hull: u16,
    pub record: u8,
    pub vehicle_type: u16,
}
impl TrafficData {
    /// PickVehicleToSpawn: inclusive byte probability, big-car filter, then Showtime override.
    pub fn pick_vehicle(&self, flow: u16, random: &mut Random, policy: Policy) -> Result<u16> {
        let flow = policy
            .debug_flow_override
            .filter(|&f| (f as usize) < self.flows.len())
            .unwrap_or(flow);
        let f = self
            .flows
            .get(flow as usize)
            .ok_or_else(|| Error::Invalid("flow out of range".into()))?;
        let roll = random.uint() as u8;
        let Some(i) = f.cumulative_probability.iter().position(|&p| roll <= p) else {
            return Ok(0);
        };
        let ty = f.types[i] as u8 as u16;
        let t = self.vehicle_types[ty as usize];
        let mut acceptable = true;
        if t.class == 2 || t.class == 3 {
            acceptable = (random.uint() % 100 + 1) as i32 <= policy.big_vehicle_percent;
        }
        if policy.showtime {
            acceptable = self.assets[t.asset as usize] == 0xbf2ea6a46a160000;
        }
        Ok(if acceptable {
            ty
        } else {
            f.types[0] as u8 as u16
        })
    }
    pub fn fill_driving_hull(
        &self,
        hull: u16,
        random: &mut Random,
        policy: Policy,
    ) -> Result<Vec<Spawn>> {
        if !policy.amount_scale.is_finite() || policy.amount_scale < 0.0 {
            return Err(Error::Invalid("invalid traffic amount scale".into()));
        }
        let h = self
            .hulls
            .get(hull as usize)
            .ok_or_else(|| Error::Invalid("hull out of range".into()))?;
        if policy.amount_scale == 0.0 {
            return Ok(Vec::new());
        }
        let mut carry = random.float(0., 0.99000001);
        let mut requests = Vec::new();
        for (si, (s, flow)) in h.sections.iter().zip(&h.flows).enumerate() {
            if flow.vehicles_per_minute == 0 {
                continue;
            }
            if s.speed <= 0. || flow.flow == 0xffff {
                return Err(Error::Invalid(
                    "generating section has no speed/flow".into(),
                ));
            }
            let rate = flow.vehicles_per_minute as f32;
            let scaled = (policy.amount_scale * rate).max(rate.min(1.));
            carry += (s.length / s.speed) / (60. / scaled);
            let whole = carry.floor();
            let leftover = carry - whole;
            // When whole==0 the console forms infinite spacing, but issues no spawn requests.
            if whole > 0.0 {
                if whole > 100_000.0 {
                    return Err(Error::Invalid(
                        "spawn request count exceeds host budget".into(),
                    ));
                }
                let spacing = s.length / whole;
                let mut parameter = s.advance_parameter(h, 0., spacing * leftover)?;
                for _ in 0..whole as usize {
                    let jitter = random.float(0., spacing * 0.30000001);
                    let at = s.advance_parameter(h, parameter, jitter)?;
                    requests.push(Spawn {
                        lane: LaneId {
                            hull,
                            section: si as u8,
                        },
                        parameter: at,
                        vehicle_type: self.pick_vehicle(flow.flow, random, policy)?,
                    });
                    parameter = s.advance_parameter(h, parameter, spacing)?;
                }
            }
            carry = leftover;
        }
        Ok(requests)
    }
    /// Call after fill_driving_hull on the same Random to preserve FillNewHull's draw order.
    pub fn fill_parked_hull(
        &self,
        hull: u16,
        random: &mut Random,
        policy: Policy,
        parked_policy: ParkedPolicy,
    ) -> Result<Vec<ParkedSpawn>> {
        if !policy.amount_scale.is_finite() || policy.amount_scale < 0.0 {
            return Err(Error::Invalid("invalid traffic amount scale".into()));
        }
        let h = self
            .hulls
            .get(hull as usize)
            .ok_or_else(|| Error::Invalid("hull out of range".into()))?;
        let mut requests = Vec::new();
        if policy.amount_scale == 0.0 {
            return Ok(requests);
        }
        for (i, record) in h.parked.iter().enumerate() {
            if random.uint() % 100 + 1 > record.exists_chance as u32 {
                continue;
            }
            if record.flags & 2 != 0 && !policy.showtime {
                continue;
            }
            if !parked_policy.allow_divergent {
                if record.flags & 1 != 0 {
                    continue;
                }
            } else if record
                .matrix
                .w_axis
                .truncate()
                .distance_squared(parked_policy.camera)
                < 1600.
            {
                continue;
            }
            requests.push(ParkedSpawn {
                hull,
                record: i as u8,
                vehicle_type: self.pick_vehicle(record.flow, random, policy)?,
            });
        }
        Ok(requests)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Flow, Hull, Pvs, StaticVehicle, VehicleType};
    use glam::{Mat4, Vec3};
    fn fixture() -> TrafficData {
        let ty = VehicleType {
            trailer_flow: 0xffff,
            flags: 0,
            class: 0,
            dirt: 0,
            asset: 0,
            traits: 0,
            wheel_radius: 0.3,
            suspension_roll: 0.,
            suspension_pitch: 0.,
            suspension_travel: 0.,
            mass: 1000.,
        };
        TrafficData {
            version: 44,
            hulls: vec![Hull {
                sections: vec![],
                rungs: vec![],
                cumulative_lengths: vec![],
                flows: vec![],
                neighbours: vec![],
                stop_lines: vec![],
                asset_ids: vec![],
                parked: vec![],
            }],
            flows: vec![
                Flow {
                    types: vec![1, 2],
                    cumulative_probability: vec![0, 255],
                },
                Flow {
                    types: vec![0],
                    cumulative_probability: vec![255],
                },
            ],
            vehicle_types: vec![
                ty,
                ty,
                VehicleType {
                    class: 2,
                    asset: 1,
                    ..ty
                },
            ],
            assets: vec![0, 0xbf2ea6a46a160000],
            traits: vec![],
            paint: vec![],
            pvs: Pvs {
                min: Vec3::ZERO,
                cell_size: Vec3::ONE,
                reciprocal_size: Vec3::ONE,
                cells_x: 1,
                cells_z: 1,
                cells: vec![vec![0]],
            },
        }
    }
    fn policy() -> Policy {
        Policy {
            amount_scale: 1.,
            big_vehicle_percent: 0,
            showtime: false,
            debug_flow_override: None,
        }
    }
    #[test]
    fn unacceptable_fallback_and_uncovered_roll_are_distinct() {
        let mut d = fixture();
        let r = Random::new(10);
        let mut a = r.clone();
        let mut probe = r.clone();
        let roll = probe.uint() as u8;
        d.flows[0].cumulative_probability[0] = roll.saturating_sub(1);
        assert!(roll > 0);
        assert_eq!(d.pick_vehicle(0, &mut a, policy()).unwrap(), 1);
        d.flows[0].cumulative_probability[1] = roll - 1;
        assert_eq!(d.pick_vehicle(0, &mut r.clone(), policy()).unwrap(), 0);
    }
    #[test]
    fn showtime_overrides_big_vehicle_rejection_and_valid_debug_override_wins() {
        let d = fixture();
        let mut p = policy();
        p.showtime = true;
        assert_eq!(d.pick_vehicle(0, &mut Random::new(10), p).unwrap(), 2);
        p.debug_flow_override = Some(1);
        assert_eq!(d.pick_vehicle(0, &mut Random::new(10), p).unwrap(), 0);
        p.debug_flow_override = Some(65535);
        assert_eq!(d.pick_vehicle(0, &mut Random::new(10), p).unwrap(), 2);
    }
    #[test]
    fn parked_flags_and_strict_forty_metre_cull_are_preserved() {
        let mut d = fixture();
        let make = |x, flags| StaticVehicle {
            matrix: Mat4::from_translation(Vec3::X * x),
            flow: 1,
            exists_chance: 100,
            flags,
        };
        d.hulls[0].parked = vec![
            make(39.999, 0),
            make(40., 0),
            make(50., 1),
            make(50., 2),
            StaticVehicle {
                exists_chance: 0,
                ..make(50., 0)
            },
        ];
        let p = policy();
        let get = |divergent| {
            d.fill_parked_hull(
                0,
                &mut Random::new(10),
                p,
                ParkedPolicy {
                    allow_divergent: divergent,
                    camera: Vec3::ZERO,
                },
            )
            .unwrap()
            .into_iter()
            .map(|s| s.record)
            .collect::<Vec<_>>()
        };
        assert_eq!(get(false), vec![0, 1]);
        assert_eq!(get(true), vec![1, 2]);
    }
    #[test]
    fn zero_amount_does_not_consume_random_draws() {
        let d = fixture();
        let mut p = policy();
        p.amount_scale = 0.;
        let mut a = Random::new(10);
        let mut b = a.clone();
        assert!(d.fill_driving_hull(0, &mut a, p).unwrap().is_empty());
        assert!(d
            .fill_parked_hull(
                0,
                &mut a,
                p,
                ParkedPolicy {
                    allow_divergent: false,
                    camera: Vec3::ZERO
                }
            )
            .unwrap()
            .is_empty());
        assert_eq!(a.uint(), b.uint());
        assert_eq!(a.fraction(), b.fraction());
    }
}
