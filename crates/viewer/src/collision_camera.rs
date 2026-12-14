//! Render-only collision presentation. Host policy: brief player takedown shots
//! and bounded impact shake. Reuses CameraPose/frame interpolation; neither the
//! simulation clock nor vehicle controls are changed by this controller.
use bp_camera::{slerp_frame, CameraPose, Frame};
use bp_runtime::{EntityId, Event, World, PLAYER};
use glam::{Mat3, Vec3};

const MOMENT_SECONDS: f32 = 0.65;
const RETURN_SECONDS: f32 = 0.18;
#[derive(Debug, Clone, Copy)]
struct Moment {
    attacker: EntityId,
    victim: EntityId,
    elapsed: f32,
    last_pose: Option<CameraPose>,
    return_left: Option<f32>,
    return_weight: f32,
}
#[derive(Debug, Default)]
pub struct CameraPresentation {
    moment: Option<Moment>,
    cooldown: f32,
    last_trigger: Option<(u32, u64)>,
    shake: f32,
    shake_phase: f32,
    /// The ICE takedown cam (`bp_camera::takedown`) is in charge of takedown shots; only the shake stays here.
    pub ice_takedown: bool,
}
impl CameraPresentation {
    pub fn reset(&mut self) {
        let ice_takedown = self.ice_takedown;
        *self = Self::default();
        self.ice_takedown = ice_takedown;
    }
    pub fn on_event(&mut self, event: &Event, world: &World) {
        match event {
            Event::Takedown(c) | Event::TrafficTakedown(c) => {
                if self.ice_takedown
                    || c.attacker != PLAYER.word()
                    || c.victim == PLAYER.word()
                    || self.cooldown > 0.
                    || self.moment.is_some()
                    || self.last_trigger == Some((c.victim, c.tick))
                {
                    return;
                }
                let attacker = EntityId::from_word(c.attacker);
                let victim = EntityId::from_word(c.victim);
                let (Some(a), Some(v)) = (world.get(attacker), world.get(victim)) else {
                    return;
                };
                if a.crashing || !a.position.is_finite() || !v.position.is_finite() {
                    return;
                }
                self.last_trigger = Some((c.victim, c.tick));
                self.cooldown = 1.;
                self.moment = Some(Moment {
                    attacker,
                    victim,
                    elapsed: 0.,
                    last_pose: None,
                    return_left: None,
                    return_weight: 0.,
                });
            }
            Event::HeavyCollision(c) => {
                if c.a == PLAYER.word() || c.b == Some(PLAYER.word()) {
                    let intensity = (c.impact_speed / 70.).clamp(0., 1.);
                    if intensity.is_finite() {
                        self.shake = self.shake.max(intensity * 0.18);
                    }
                }
            }
            Event::CarReset { entity } if *entity == PLAYER => self.reset(),
            _ => {}
        }
    }
    /// Use real render seconds. `base` is the currently selected gameplay/crash
    /// camera; player crash director wins and this never changes sim time scale.
    pub fn update(&mut self, render_dt: f32, world: &World, base: CameraPose) -> CameraPose {
        let dt = if render_dt.is_finite() {
            render_dt.clamp(0., 0.25)
        } else {
            0.
        };
        self.cooldown = (self.cooldown - dt).max(0.);
        if world.get(PLAYER).is_some_and(|p| p.crashing) {
            self.moment = None;
            self.shake = 0.;
            return base;
        }
        let mut output = base;
        if let Some(mut moment) = self.moment {
            moment.elapsed += dt;
            let a = world.get(moment.attacker);
            let v = world.get(moment.victim);
            let tracking = match (a, v) {
                (Some(a), Some(v))
                    if a.position.is_finite()
                        && v.position.is_finite()
                        && a.velocity.is_finite()
                        && v.velocity.is_finite() =>
                {
                    let forward = Vec3::new(v.velocity.x, 0., v.velocity.z).normalize_or_zero();
                    let forward = if forward == Vec3::ZERO {
                        Vec3::Z
                    } else {
                        forward
                    };
                    let right = Vec3::Y.cross(forward);
                    // Keep the victim central while retaining attacker context.
                    let target = v.position.lerp(a.position, 0.15) + Vec3::Y * 0.8;
                    let eye = v.position - forward * 6. + right * 4. + Vec3::Y * 2.8;
                    let z = (target - eye).normalize_or_zero();
                    let x = Vec3::Y.cross(z).normalize_or_zero();
                    let y = z.cross(x).normalize_or_zero();
                    Some(CameraPose {
                        frame: Frame {
                            r: Mat3::from_cols(x, y, z),
                            t: eye,
                        },
                        fov_deg: base.fov_deg.clamp(55., 80.),
                    })
                }
                _ => None,
            };
            let age = moment.elapsed;
            let weight = smooth((age / 0.10).clamp(0., 1.))
                * smooth(((MOMENT_SECONDS - age) / RETURN_SECONDS).clamp(0., 1.));
            let (pose, blend) = if let Some(left) = moment.return_left {
                let left = (left - dt).max(0.);
                moment.return_left = Some(left);
                (
                    moment.last_pose,
                    moment.return_weight * smooth(left / RETURN_SECONDS),
                )
            } else if let Some(pose) = tracking {
                moment.last_pose = Some(pose);
                moment.return_weight = weight;
                (Some(pose), weight)
            } else {
                // Freeze the last valid action shot then ease out, instead of
                // snapping if a pooled victim disappears or is reset.
                moment.return_left = Some(RETURN_SECONDS);
                (moment.last_pose, moment.return_weight)
            };
            if let Some(pose) = pose {
                output.frame = slerp_frame(&base.frame, &pose.frame, blend);
                output.fov_deg = base.fov_deg + (pose.fov_deg - base.fov_deg) * blend;
            }
            let finished = moment.return_left.is_some_and(|left| left <= 0.)
                || (moment.return_left.is_none() && age >= MOMENT_SECONDS);
            self.moment = if finished { None } else { Some(moment) };
        }
        self.shake_phase = (self.shake_phase + dt * 42.) % std::f32::consts::TAU;
        self.shake *= (-dt * 14.).exp();
        if self.shake > 0.0001 {
            output.frame.t += output.frame.x() * (self.shake_phase.sin() * self.shake)
                + output.frame.y() * ((self.shake_phase * 1.7).sin() * self.shake * 0.5);
        } else {
            self.shake = 0.;
        }
        output
    }
}
fn smooth(t: f32) -> f32 {
    t * t * (3. - 2. * t)
}

#[cfg(test)]
mod tests {
    use super::*;
    use bp_runtime::EntityState;
    use vehicle_sim::takedown::{CrashCause, TakedownCredit};
    fn scene() -> (World, EntityId, CameraPose) {
        let mut w = World::default();
        let victim = EntityId::new(1, 1, 0);
        for (id, position) in [(PLAYER, Vec3::ZERO), (victim, Vec3::Z * 8.)] {
            w.observe(
                id,
                EntityState {
                    position,
                    rotation: glam::Quat::IDENTITY,
                    velocity: Vec3::Z * 20.,
                    crashing: false,
                },
            );
        }
        (
            w,
            victim,
            CameraPose {
                frame: Frame {
                    r: Mat3::IDENTITY,
                    t: Vec3::new(0., 2., -6.),
                },
                fov_deg: 90.,
            },
        )
    }
    fn td(victim: EntityId) -> Event {
        Event::Takedown(TakedownCredit {
            attacker: PLAYER.word(),
            victim: victim.word(),
            tick: 10,
            cause: CrashCause::World,
            impulse: 10000.,
            chain_depth: 0,
            dispatch: None,
        })
    }
    #[test]
    fn tracks_finite_shot_and_returns_to_live_base_without_changing_world() {
        let (world, victim, base) = scene();
        let mut cam = CameraPresentation::default();
        cam.on_event(&td(victim), &world);
        let shot = cam.update(0.12, &world, base);
        assert!(shot.frame.t.is_finite() && shot.frame.r.is_finite());
        assert_ne!(shot.frame.t, base.frame.t);
        for _ in 0..60 {
            cam.update(1. / 60., &world, base);
        }
        let result = cam.update(0., &world, base);
        assert_eq!(result.frame, base.frame);
        assert_eq!(world.tick(), 0);
        assert_eq!(world.get(victim).unwrap().position, Vec3::Z * 8.);
    }
    #[test]
    fn disappearing_victim_blends_out_and_duplicate_events_do_not_restart() {
        let (mut world, victim, base) = scene();
        let mut cam = CameraPresentation::default();
        cam.on_event(&td(victim), &world);
        cam.update(0.1, &world, base);
        let age = cam.moment.unwrap().elapsed;
        cam.on_event(&td(victim), &world);
        assert_eq!(cam.moment.unwrap().elapsed, age);
        world.remove(victim);
        assert_ne!(cam.update(0.02, &world, base).frame.t, base.frame.t);
        for _ in 0..20 {
            cam.update(0.02, &world, base);
        }
        assert_eq!(cam.update(0., &world, base).frame, base.frame);
    }
    #[test]
    fn player_crash_has_priority_and_opponent_attack_does_not_take_camera() {
        let (mut world, victim, base) = scene();
        let mut cam = CameraPresentation::default();
        cam.on_event(&td(victim), &world);
        let mut player = *world.get(PLAYER).unwrap();
        player.crashing = true;
        world.observe(PLAYER, player);
        assert_eq!(cam.update(0.1, &world, base).frame, base.frame);
        assert!(cam.moment.is_none());
        cam.reset();
        player.crashing = false;
        world.observe(PLAYER, player);
        let Event::Takedown(mut credit) = td(victim) else {
            unreachable!()
        };
        credit.attacker = victim.word();
        credit.victim = PLAYER.word();
        cam.on_event(&Event::Takedown(credit), &world);
        assert!(cam.moment.is_none());
        assert_eq!(cam.update(f32::NAN, &world, base).frame, base.frame);
    }
}
