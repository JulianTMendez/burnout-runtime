//! Stateless presentation adapter. Gameplay policy and rewards live in bp_runtime;
//! physics never dispatches sound, particles, HUD or camera effects.
use super::audio::collision::CollisionInput;
use bp_runtime::{Event, TickEvent, PLAYER};
use glam::Vec3;

#[derive(Debug, Clone, Copy, Default)]
pub struct Feedback {
    pub audio: Option<CollisionInput>,
    pub spark: Option<(Vec3, Vec3, f32)>,
}
/// Avoid replaying accumulated headless/pre-simulation effects as fresh camera/audio flashes.
/// Core rewards were already committed synchronously by World::emit.
pub fn recent(event: &TickEvent, current_tick: u64) -> bool {
    event.tick <= current_tick && current_tick - event.tick <= 12
}
pub struct CollisionFeedback;
impl CollisionFeedback {
    /// Only the player receives collision sound/shake here; spatial traffic sound
    /// can independently consume the original event and entity snapshots.
    pub fn consume(event: &TickEvent) -> Feedback {
        match &event.event {
            Event::Prop(bp_runtime::props::PropEvent::Hit {
                id,
                resource,
                sound_impulse,
                collision,
                ..
            }) => Feedback {
                // InputPropSpy selects its own material via the authored type
                // resource, then the contacted player material (2). Its stress
                // remains the prop-side solver impulse, not the filtered response
                // the dummy-car adapter sends back into vehicle gameplay.
                audio: Some(CollisionInput {
                    prop_resource: Some(*resource),
                    contact_id: 0x5000000000000000 | u64::from(*id),
                    impulse_ns: *sound_impulse,
                    relative_speed: collision.impact_speed,
                    material_a: 0,
                    material_b: 2,
                    ..Default::default()
                }),
                // Props can be wood, plastic or glass. Metal sparks require an
                // authored effects mapping, rather than a vehicle-impact proxy.
                spark: None,
            },
            Event::VehicleCollision(r)
                if r.category != vehicle_sim::collision_result::CollisionCategory::Prop
                    && (r.a == PLAYER.word() || r.b == Some(PLAYER.word())) =>
            {
                let intensity = (r.impact_speed / 40.0).clamp(0.0, 1.0);
                Feedback {
                    audio: Some(CollisionInput {
                        contact_id: ((r.a.min(r.b.unwrap_or(u32::MAX)) as u64) << 32)
                            | r.a.max(r.b.unwrap_or(u32::MAX)) as u64,
                        impulse_ns: r.impulse,
                        relative_speed: r.impact_speed,
                        material_a: 2,
                        material_b: 2,
                        physics_dt: 1.0 / 60.0,
                        ..Default::default()
                    }),
                    spark: (r.impact_speed > 3.0).then_some((r.point, r.normal, intensity)),
                }
            }
            Event::PartDetached {
                vehicle,
                part,
                position,
            } if *vehicle == PLAYER => Feedback {
                audio: Some(CollisionInput {
                    contact_id: 0x3000000000000000 | u64::from(*part),
                    action: 2,
                    material_a: 768,
                    ..Default::default()
                }),
                spark: Some((*position, Vec3::Y, 0.25)),
            },
            _ => Feedback::default(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use vehicle_sim::collision_result::{CollisionCategory, CollisionResult};
    #[test]
    fn presentation_rejects_old_or_future_events() {
        let e = TickEvent {
            tick: 10,
            event: Event::CarReset { entity: PLAYER },
        };
        assert!(recent(&e, 10) && recent(&e, 22));
        assert!(!recent(&e, 23) && !recent(&e, 9));
    }
    #[test]
    fn only_player_contact_generates_local_presentation_and_preserves_impulse() {
        let mut r = CollisionResult::new(
            PLAYER.word(),
            Some(2),
            1,
            Vec3::ZERO,
            Vec3::NEG_X,
            [Vec3::X * 20.0, Vec3::ZERO],
            12000.0,
            CollisionCategory::Vehicle,
        );
        let feedback = CollisionFeedback::consume(&TickEvent {
            tick: 1,
            event: Event::VehicleCollision(r),
        });
        assert_eq!(feedback.audio.unwrap().impulse_ns, 12000.0);
        assert!(feedback.spark.is_some());
        r.a = 3;
        let feedback = CollisionFeedback::consume(&TickEvent {
            tick: 1,
            event: Event::VehicleCollision(r),
        });
        assert!(feedback.audio.is_none() && feedback.spark.is_none());
    }
    #[test]
    fn prop_audio_uses_authored_resource_and_solver_stress_without_vehicle_proxy() {
        let collision = CollisionResult::new(
            PLAYER.word(),
            Some(0x03000000),
            1,
            Vec3::ZERO,
            Vec3::NEG_X,
            [Vec3::X * 20., Vec3::ZERO],
            30.,
            CollisionCategory::Prop,
        );
        let generic = CollisionFeedback::consume(&TickEvent {
            tick: 1,
            event: Event::VehicleCollision(collision),
        });
        assert!(generic.audio.is_none() && generic.spark.is_none());
        let prop = CollisionFeedback::consume(&TickEvent {
            tick: 1,
            event: Event::Prop(bp_runtime::props::PropEvent::Hit {
                id: 4,
                zone: 1,
                instance: 2,
                position: Vec3::ZERO,
                collision,
                progression: false,
                hit_before: false,
                resource: 42,
                surface_id: 7,
                sound_impulse: 1800.,
            }),
        });
        let audio = prop.audio.unwrap();
        assert_eq!(audio.prop_resource, Some(42));
        assert_eq!(audio.impulse_ns, 1800.);
        assert_eq!(audio.material_b, 2);
        assert!(prop.spark.is_none());
    }
}
