//! Shared post-solver damage bridge. The rigid-body solver owns momentum; this
//! module feeds its delivered impulse into the existing deformable sensor model.
//! Damage/crash thresholds here are configurable PC gameplay integration values,
//! not recovered console constants. Traffic's recovered classifier remains authoritative.
use crate::{
    body::Body,
    car::Car,
    collision_result::CollisionResult,
    contact::{self, Crumple},
};
use glam::Vec3;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(usize)]
pub enum DamageZone {
    Front,
    Rear,
    Left,
    Right,
    Roof,
    Underbody,
}

#[derive(Debug, Clone, Copy)]
pub struct DamageConfig {
    /// Impacts below this normal closing speed cannot damage or crash a vehicle.
    pub minimum_speed: f32,
    pub heavy_delta_v: f32,
    pub crash_delta_v: f32,
    /// Delta-v whose squared severity consumes the whole damage budget.
    pub damage_delta_v: f32,
    pub side_scale: f32,
    pub rear_scale: f32,
}
impl Default for DamageConfig {
    fn default() -> Self {
        Self {
            minimum_speed: 2.0,
            heavy_delta_v: 10.0,
            crash_delta_v: 18.0,
            damage_delta_v: 40.0,
            side_scale: 1.2,
            rear_scale: 0.85,
        }
    }
}

#[derive(Debug, Clone)]
pub struct DamageState {
    pub total: f32,
    pub localized: [f32; 6],
    pub wrecked: bool,
    /// Changes only at repair/reset, allowing reward consumers to distinguish lives.
    pub generation: u32,
    recent: [(u64, u32, bool, f32, f32); 16],
    next: usize,
}
impl Default for DamageState {
    fn default() -> Self {
        Self {
            total: 0.0,
            localized: [0.0; 6],
            wrecked: false,
            generation: 0,
            recent: [(0, 0, false, 0.0, 0.0); 16],
            next: 0,
        }
    }
}
impl DamageState {
    pub fn reset(&mut self) {
        let generation = self.generation.wrapping_add(1);
        *self = Self {
            generation,
            ..Self::default()
        };
    }
    fn accept(&mut self, tick: u64, other: u32, damage: f32, delta_v: f32) -> Option<f32> {
        if let Some((_, _, _, old_damage, old_delta)) = self
            .recent
            .iter_mut()
            .find(|(t, o, used, _, _)| *used && *t == tick && *o == other)
        {
            if damage <= *old_damage && delta_v <= *old_delta {
                return None;
            }
            let incremental = (damage - *old_damage).max(0.0);
            *old_damage = old_damage.max(damage);
            *old_delta = old_delta.max(delta_v);
            return Some(incremental);
        }
        self.recent[self.next] = (tick, other, true, damage, delta_v);
        self.next = (self.next + 1) % self.recent.len();
        Some(damage)
    }
}

#[derive(Debug, Clone, Copy)]
pub struct DamageOutcome {
    pub damage: f32,
    pub delta_v: f32,
    pub zone: DamageZone,
    pub heavy: bool,
    pub should_crash: bool,
    pub became_wrecked: bool,
}
impl Default for DamageOutcome {
    fn default() -> Self {
        Self {
            damage: 0.0,
            delta_v: 0.0,
            zone: DamageZone::Front,
            heavy: false,
            should_crash: false,
            became_wrecked: false,
        }
    }
}

/// `side=0` is A; `side=1` is B. The collision normal always points B -> A.
pub fn outward_normal(result: &CollisionResult, side: usize) -> Vec3 {
    if side == 0 {
        result.normal
    } else {
        -result.normal
    }
}
fn zone(body: &Body, normal: Vec3, _point: Vec3) -> DamageZone {
    let n = body.rot.transpose() * normal;
    if n.y.abs() > n.x.abs().max(n.z.abs()) {
        if n.y < 0.0 {
            DamageZone::Roof
        } else {
            DamageZone::Underbody
        }
    } else if n.x.abs() > n.z.abs() {
        if n.x > 0.0 {
            DamageZone::Left
        } else {
            DamageZone::Right
        }
    } else if n.z < 0.0 {
        DamageZone::Front
    } else {
        DamageZone::Rear
    }
}
fn valid(body: &Body, result: &CollisionResult, side: usize) -> bool {
    side < 2
        && (side == 0 || result.b.is_some())
        && body.mass.is_finite()
        && body.mass > 0.0
        && result.impulse.is_finite()
        && result.impulse > 0.0
        && result.impact_speed.is_finite()
        && result.impact_speed > 0.0
        && result.normal.is_finite()
        && result.normal.length_squared() > 0.5
        && result.point.is_finite()
}

/// Apply scalar and localized damage after a collision has resolved. Equal impulses
/// hurt light vehicles more; only normal closing speed contributes, so a fast scrape
/// cannot become a head-on crash merely because total relative speed is high.
/// Repeated pair/tick reports contribute only their maximum severity. A stronger
/// post-dynamic world hit can upgrade an earlier scrape without double damage.
pub fn apply_impact(
    state: &mut DamageState,
    body: &Body,
    result: &CollisionResult,
    side: usize,
    config: DamageConfig,
) -> DamageOutcome {
    if !valid(body, result, side) || result.impact_speed < config.minimum_speed {
        return DamageOutcome::default();
    }
    let other = if side == 0 {
        result.b.unwrap_or(u32::MAX)
    } else {
        result.a
    };
    let normal = outward_normal(result, side).normalize();
    let zone = zone(body, normal, result.point);
    // Clamp to the speed available to remove; large solver lever arms/invalid telemetry
    // cannot create unbounded damage from a small closing speed.
    let delta_v = (result.impulse / body.mass).min(result.impact_speed);
    let location_scale = match zone {
        DamageZone::Left | DamageZone::Right => config.side_scale,
        DamageZone::Rear => config.rear_scale,
        _ => 1.0,
    }
    .max(0.0);
    let damage =
        ((delta_v / config.damage_delta_v.max(1.0)).powi(2) * location_scale).clamp(0.0, 1.0);
    let Some(damage) = state.accept(result.tick, other, damage, delta_v) else {
        return DamageOutcome::default();
    };
    let was_wrecked = state.wrecked;
    state.total = (state.total + damage).min(1.0);
    state.localized[zone as usize] = (state.localized[zone as usize] + damage).min(1.0);
    state.wrecked |= state.total >= 1.0;
    DamageOutcome {
        damage,
        delta_v,
        zone,
        heavy: delta_v >= config.heavy_delta_v,
        should_crash: delta_v >= config.crash_delta_v || state.wrecked,
        became_wrecked: !was_wrecked && state.wrecked,
    }
}

/// Reuse Car's existing crash latch, crash clock, driving-disable path and reset.
/// Pass crash_delta_v=INFINITY when an external recovered outcome classifier owns
/// crash decisions. Already crashing cars never restart their clock.
pub fn apply_to_car(
    state: &mut DamageState,
    car: &mut Car,
    result: &CollisionResult,
    side: usize,
    config: DamageConfig,
) -> DamageOutcome {
    let out = apply_impact(state, &car.body, result, side, config);
    if out.should_crash {
        car.set_crashing(None, outward_normal(result, side), result.point);
    }
    out
}

/// Deliver localized deformation through the SAME Crumple::absorb/scratch hooks
/// used by world contacts. DeformState's existing next part/glass/wheel step then
/// detaches parts according to decoded attachment thresholds. No duplicate part
/// physics and no second impulse on the rigid body. Call once per accepted hit.
pub fn deform_impact(
    body: &Body,
    crumple: &mut dyn Crumple,
    result: &CollisionResult,
    side: usize,
    dt: f32,
    crashing: bool,
) -> Option<usize> {
    if !valid(body, result, side) || !dt.is_finite() || dt <= 0.0 || result.impact_speed < 2.0 {
        return None;
    }
    // Local TOI coordinates remain valid after remaining-tick displacement.
    let local_point = result
        .contact_local
        .map(|points| points[side])
        .unwrap_or_else(|| body.rot.transpose() * (result.point - body.pos));
    let sensor = (0..crumple.sensor_count()).min_by(|&a, &b| {
        let distance =
            |i| (local_point.distance(crumple.sensor_centre(i)) - crumple.sensor_radius(i)).abs();
        distance(a).total_cmp(&distance(b))
    })?;
    let normal = outward_normal(result, side).normalize();
    let magnitude = result.impulse.min(body.mass * result.impact_speed);
    let local_impulse = body.rot.transpose() * normal * magnitude;
    let denominator = contact::contact_denominator(body, result.point, normal);
    let _unabsorbed = crumple.absorb(
        sensor,
        local_impulse,
        denominator,
        result.impact_speed,
        dt,
        crashing,
    );
    let relative = if side == 0 {
        result.relative_velocity
    } else {
        -result.relative_velocity
    };
    let tangent = relative - normal * relative.dot(normal);
    let sliding = tangent.length();
    if sliding > 0.01 && sliding.is_finite() {
        crumple.scratch(sensor, sliding, magnitude * sliding.min(1.0), dt, crashing);
    }
    Some(sensor)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::collision_result::CollisionCategory;
    fn body(mass: f32) -> Body {
        Body::new(mass, Vec3::new(1.0, 0.6, 2.0), Vec3::ZERO)
    }
    fn hit(speed: f32, impulse: f32) -> CollisionResult {
        CollisionResult {
            a: 1,
            b: Some(2),
            tick: 1,
            point: Vec3::Z * 2.0,
            normal: Vec3::NEG_Z,
            pre_velocities: [Vec3::Z * speed, Vec3::ZERO],
            contact_local: None,
            relative_velocity: Vec3::Z * speed,
            impact_speed: speed,
            impulse,
            impact_direction: Vec3::NEG_Z,
            category: CollisionCategory::Vehicle,
            damage: [0.0; 2],
        }
    }
    #[test]
    fn meaningful_head_on_impact_crashes_and_light_vehicle_takes_more_damage() {
        let h = hit(60.0, 36000.0);
        let light = apply_impact(
            &mut DamageState::default(),
            &body(1000.0),
            &h,
            0,
            DamageConfig::default(),
        );
        let heavy = apply_impact(
            &mut DamageState::default(),
            &body(4000.0),
            &h,
            0,
            DamageConfig::default(),
        );
        assert!(light.should_crash && light.heavy);
        assert!(!heavy.should_crash && light.damage > heavy.damage);
        assert_eq!(light.zone, DamageZone::Front);
    }
    #[test]
    fn low_speed_and_fast_glancing_contact_do_not_crash() {
        let mut h = hit(1.0, 1000.0);
        assert_eq!(
            apply_impact(
                &mut DamageState::default(),
                &body(1000.0),
                &h,
                0,
                DamageConfig::default()
            )
            .damage,
            0.0
        );
        h.impact_speed = 3.0;
        h.relative_velocity = Vec3::new(100.0, 0.0, 3.0);
        let out = apply_impact(
            &mut DamageState::default(),
            &body(1000.0),
            &h,
            0,
            DamageConfig::default(),
        );
        assert!(!out.should_crash && !out.heavy);
    }
    #[test]
    fn side_rear_and_opposite_vehicle_have_correct_local_damage() {
        let mut h = hit(30.0, 15000.0);
        h.normal = Vec3::NEG_X;
        h.point = Vec3::X;
        assert_eq!(
            apply_impact(
                &mut DamageState::default(),
                &body(1000.0),
                &h,
                0,
                DamageConfig::default()
            )
            .zone,
            DamageZone::Right
        );
        h.normal = Vec3::Z;
        h.point = Vec3::NEG_Z * 2.0;
        let a = apply_impact(
            &mut DamageState::default(),
            &body(1000.0),
            &h,
            0,
            DamageConfig::default(),
        );
        assert_eq!(a.zone, DamageZone::Rear);
        let mut b = body(1000.0);
        b.pos = Vec3::NEG_Z * 4.0;
        assert_eq!(
            apply_impact(
                &mut DamageState::default(),
                &b,
                &h,
                1,
                DamageConfig::default()
            )
            .zone,
            DamageZone::Front
        );
    }
    #[test]
    fn pair_reports_do_not_repeat_damage_but_simultaneous_pairs_do() {
        let mut s = DamageState::default();
        let mut h = hit(30.0, 15000.0);
        let a = apply_impact(&mut s, &body(1000.0), &h, 0, DamageConfig::default());
        assert!(a.damage > 0.0);
        assert_eq!(
            apply_impact(&mut s, &body(1000.0), &h, 0, DamageConfig::default()).damage,
            0.0
        );
        h.b = Some(3);
        assert!(apply_impact(&mut s, &body(1000.0), &h, 0, DamageConfig::default()).damage > 0.0);
    }
    #[test]
    fn wreck_is_latched_once_and_repair_starts_new_life() {
        let mut s = DamageState::default();
        let mut h = hit(60.0, 60000.0);
        assert!(apply_impact(&mut s, &body(1000.0), &h, 0, DamageConfig::default()).became_wrecked);
        h.tick += 1;
        assert!(
            !apply_impact(&mut s, &body(1000.0), &h, 0, DamageConfig::default()).became_wrecked
        );
        s.reset();
        assert_eq!(s.generation, 1);
        assert!(!s.wrecked);
        assert_eq!(s.total, 0.0);
        assert!(apply_impact(&mut s, &body(1000.0), &h, 0, DamageConfig::default()).became_wrecked);
    }
    #[test]
    fn localized_crumple_reuses_sensor_hook_without_adding_body_impulse() {
        struct Sensors {
            hit: Option<usize>,
            local: Vec3,
        }
        impl Crumple for Sensors {
            fn sensor_count(&self) -> usize {
                2
            }
            fn sensor_centre(&self, i: usize) -> Vec3 {
                if i == 0 {
                    Vec3::NEG_Z * 2.0
                } else {
                    Vec3::Z * 2.0
                }
            }
            fn sensor_radius(&self, _: usize) -> f32 {
                0.2
            }
            fn absorb(
                &mut self,
                i: usize,
                local: Vec3,
                _: f32,
                _: f32,
                _: f32,
                _: bool,
            ) -> [f32; 6] {
                self.hit = Some(i);
                self.local = local;
                [0.0; 6]
            }
        }
        let b = body(1000.0);
        let mut sensors = Sensors {
            hit: None,
            local: Vec3::ZERO,
        };
        assert_eq!(
            deform_impact(&b, &mut sensors, &hit(30.0, 15000.0), 0, 1.0 / 60.0, false),
            Some(1)
        );
        assert_eq!(sensors.hit, Some(1));
        assert!(sensors.local.z < 0.0);
        assert_eq!(b.lin, Vec3::ZERO);
    }
    #[test]
    fn invalid_telemetry_does_not_poison_state() {
        let mut h = hit(30.0, f32::NAN);
        let mut s = DamageState::default();
        assert_eq!(
            apply_impact(&mut s, &body(1000.0), &h, 0, DamageConfig::default()).damage,
            0.0
        );
        h.impulse = 30000.0;
        h.normal = Vec3::ZERO;
        assert_eq!(
            apply_impact(&mut s, &body(1000.0), &h, 0, DamageConfig::default()).damage,
            0.0
        );
        assert!(s.total.is_finite());
    }
}

#[cfg(test)]
mod ccd_damage_tests {
    use super::*;
    use crate::collision_result::CollisionCategory;
    #[test]
    fn remainder_motion_cannot_turn_a_front_contact_into_rear_damage() {
        let body = Body::new(1000.0, Vec3::ONE, Vec3::Z * 5.0);
        let hit = CollisionResult::new(
            1,
            Some(2),
            0,
            Vec3::Z,
            Vec3::NEG_Z,
            [Vec3::Z * 60.0, Vec3::ZERO],
            30000.0,
            CollisionCategory::Vehicle,
        );
        let out = apply_impact(
            &mut DamageState::default(),
            &body,
            &hit,
            0,
            DamageConfig::default(),
        );
        assert_eq!(out.zone, DamageZone::Front);
    }
}

#[cfg(test)]
mod stronger_same_tick_tests {
    use super::*;
    use crate::collision_result::CollisionCategory;
    #[test]
    fn post_dynamic_wall_hit_upgrades_scrape_without_duplicate_damage() {
        let b = Body::new(1000.0, Vec3::ONE, Vec3::ZERO);
        let mut state = DamageState::default();
        let mut hit = CollisionResult::new(
            1,
            None,
            0,
            Vec3::Z,
            Vec3::NEG_Z,
            [Vec3::Z * 3.0, Vec3::ZERO],
            3000.0,
            CollisionCategory::World,
        );
        let first = apply_impact(&mut state, &b, &hit, 0, DamageConfig::default());
        assert!(!first.should_crash);
        hit.impulse = 24000.0;
        hit.impact_speed = 24.0;
        let stronger = apply_impact(&mut state, &b, &hit, 0, DamageConfig::default());
        assert!(stronger.should_crash && stronger.heavy && stronger.damage > 0.0);
        assert!((state.total - (24.0f32 / 40.0).powi(2)).abs() < 1e-6);
        assert_eq!(
            apply_impact(&mut state, &b, &hit, 0, DamageConfig::default()).damage,
            0.0
        );
    }
}

#[cfg(test)]
mod local_sensor_ccd_tests {
    use super::*;
    use crate::collision_result::CollisionCategory;
    #[test]
    fn local_toi_point_keeps_crumple_on_front_after_remainder_displacement() {
        struct Sensors(usize);
        impl Crumple for Sensors {
            fn sensor_count(&self) -> usize {
                2
            }
            fn sensor_centre(&self, i: usize) -> Vec3 {
                if i == 0 {
                    Vec3::Z
                } else {
                    Vec3::NEG_Z
                }
            }
            fn sensor_radius(&self, _: usize) -> f32 {
                0.2
            }
            fn absorb(&mut self, i: usize, _: Vec3, _: f32, _: f32, _: f32, _: bool) -> [f32; 6] {
                self.0 = i;
                [0.0; 6]
            }
        }
        let b = Body::new(1000.0, Vec3::ONE, Vec3::Z * 5.0);
        let mut hit = CollisionResult::new(
            1,
            Some(2),
            0,
            Vec3::Z,
            Vec3::NEG_Z,
            [Vec3::Z * 60.0, Vec3::ZERO],
            30000.0,
            CollisionCategory::Vehicle,
        );
        hit.contact_local = Some([Vec3::Z, Vec3::NEG_Z]);
        let mut sensors = Sensors(usize::MAX);
        deform_impact(&b, &mut sensors, &hit, 0, 1.0 / 60.0, false);
        assert_eq!(sensors.0, 0);
    }
}
