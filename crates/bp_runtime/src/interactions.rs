//! Authored world interactions, ported from TriggerQueryManager, StuntManager and
//! DriveThruManager. Physics contacts and service effects belong to the caller.
use glam::{Quat, Vec3};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;

/// Host copy of the authored trigger fields. Kept here to avoid a dependency
/// cycle: bp_events already uses bp_runtime. Categories are X360-normalized.
#[derive(Debug, Clone, PartialEq)]
pub struct InteractionRegion {
    pub id: u64,
    pub group_id: u64,
    pub kind: u8,
    pub region: InteractionBox,
    pub camera_cut: [i16; 2],
    pub camera_type: [i8; 2],
    pub one_way: bool,
}
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct InteractionBox {
    pub centre: Vec3,
    pub half_extents: Vec3,
    pub rotation: Quat,
}
impl InteractionBox {
    pub fn contains(&self, p: Vec3) -> bool {
        (self.rotation.inverse() * (p - self.centre))
            .abs()
            .cmple(self.half_extents)
            .all()
    }
    pub fn segment_hits(&self, a: Vec3, b: Vec3) -> bool {
        let inv = self.rotation.inverse();
        let a = inv * (a - self.centre);
        let b = inv * (b - self.centre);
        let d = b - a;
        let (mut near, mut far) = (0.0f32, 1.0f32);
        for i in 0..3 {
            let extent = self.half_extents[i];
            if d[i].abs() < 1e-9 {
                if a[i].abs() > extent {
                    return false;
                }
                continue;
            }
            let (mut n, mut f) = ((-extent - a[i]) / d[i], (extent - a[i]) / d[i]);
            if n > f {
                std::mem::swap(&mut n, &mut f);
            }
            near = near.max(n);
            far = far.min(f);
            if near > far {
                return false;
            }
        }
        true
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum CollectibleKind {
    Jump,
    Smash,
    Billboard,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum ServiceKind {
    Junkyard,
    Gas,
    Repair,
    Paint,
    CarPark,
}
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct InteractionProfile {
    #[serde(default)]
    pub collected: BTreeMap<CollectibleKind, BTreeSet<u64>>,
    #[serde(default)]
    pub discovered: BTreeMap<ServiceKind, BTreeSet<u64>>,
    #[serde(default)]
    pub prop_hits: BTreeSet<(u16, u32)>,
}

#[derive(Debug, Clone, Copy)]
pub struct InteractionInput {
    pub previous: Vec3,
    pub position: Vec3,
    pub rotation: Quat,
    pub velocity: Vec3,
    pub crashing: bool,
    pub gear: i32,
    pub wheels_grounded: u8,
    pub showtime: bool,
    pub freeburn: bool,
    pub online: bool,
    pub paused: bool,
    pub invite: bool,
    pub paint_eligible: bool,
    pub base_deformation: f32,
}

#[derive(Debug, Clone, PartialEq)]
pub enum InteractionEvent {
    Collectible {
        key: u64,
        kind: CollectibleKind,
        first: bool,
        count: usize,
        total: usize,
        zone: Option<u16>,
        instance: Option<u32>,
    },
    Boost {
        kind: CollectibleKind,
    },
    Service {
        id: u64,
        kind: ServiceKind,
    },
    Discovered {
        id: u64,
        kind: ServiceKind,
        count: usize,
        total: usize,
    },
    JumpStarted {
        key: u64,
        camera_type: i8,
        camera_cut: i16,
        first: bool,
    },
    JumpName {
        key: u64,
    },
    ServiceFinished {
        id: u64,
        kind: ServiceKind,
    },
    CannotPaint {
        id: u64,
    },
    MustRepair {
        id: u64,
    },
}
impl InteractionEvent {
    /// Console producer action, for diagnostics and integration with the HUD/scorer.
    pub fn source_action_id(&self) -> u32 {
        match self {
            Self::Collectible { first: true, .. } => 58,
            Self::Collectible { .. } => 127,
            Self::Boost { .. } => 61,
            Self::Service { kind, .. } => match kind {
                ServiceKind::Gas => 100,
                ServiceKind::Repair => 97,
                ServiceKind::Paint => 98,
                ServiceKind::Junkyard => 0,
                ServiceKind::CarPark => 0,
            },
            Self::Discovered { .. } => 104,
            Self::JumpStarted { .. } => 56,
            Self::JumpName { .. } => 57,
            Self::ServiceFinished { .. } => 102,
            Self::CannotPaint { .. } => 263,
            Self::MustRepair { .. } => 264,
        }
    }
}

#[derive(Debug, Clone)]
struct Jump {
    region: usize,
    airborne: bool,
    landing_time: f32,
    show_name: bool,
}
#[derive(Debug, Clone)]
pub struct Interactions {
    regions: Vec<InteractionRegion>,
    pub profile: InteractionProfile,
    inside: BTreeSet<usize>,
    timers: Vec<f32>,
    jump: Option<Jump>,
    prop_latch: Option<(usize, u16, u32)>,
}
impl Interactions {
    pub fn new(regions: Vec<InteractionRegion>) -> Self {
        let timers = vec![-1.0; regions.len()];
        Self {
            regions,
            profile: InteractionProfile::default(),
            inside: BTreeSet::new(),
            timers,
            jump: None,
            prop_latch: None,
        }
    }
    pub fn reset_transient(&mut self) {
        self.inside.clear();
        self.timers.fill(-1.0);
        self.jump = None;
        self.prop_latch = None;
    }
    pub fn to_json(&self) -> serde_json::Result<String> {
        serde_json::to_string_pretty(&self.profile)
    }
    pub fn from_json(&mut self, json: &str) -> serde_json::Result<()> {
        self.profile = serde_json::from_str(json)?;
        self.reset_transient();
        Ok(())
    }
    pub fn save_profile(&self, path: impl AsRef<Path>) -> std::io::Result<()> {
        let bytes = self.to_json().map_err(std::io::Error::other)?;
        std::fs::write(path, bytes)
    }
    pub fn load_profile(&mut self, path: impl AsRef<Path>) -> std::io::Result<()> {
        self.from_json(&std::fs::read_to_string(path)?)
            .map_err(std::io::Error::other)
    }
    pub fn regions(&self) -> &[InteractionRegion] {
        &self.regions
    }
    fn key(region: &InteractionRegion) -> u64 {
        if region.group_id != 0 {
            region.group_id
        } else {
            region.id
        }
    }
    fn collectible(region: &InteractionRegion) -> Option<CollectibleKind> {
        match region.kind {
            7 => Some(CollectibleKind::Jump),
            8 => Some(CollectibleKind::Smash),
            12 => Some(CollectibleKind::Billboard),
            _ => None,
        }
    }
    fn service(region: &InteractionRegion) -> Option<ServiceKind> {
        match region.kind {
            0 => Some(ServiceKind::Junkyard),
            1 => Some(ServiceKind::Gas),
            2 => Some(ServiceKind::Repair),
            3 => Some(ServiceKind::Paint),
            4 => Some(ServiceKind::CarPark),
            _ => None,
        }
    }
    fn collected(&self, kind: CollectibleKind, key: u64) -> bool {
        self.profile
            .collected
            .get(&kind)
            .is_some_and(|set| set.contains(&key))
    }
    fn complete(
        &mut self,
        index: usize,
        prop: Option<(u16, u32)>,
        out: &mut Vec<InteractionEvent>,
    ) {
        let r = &self.regions[index];
        let Some(kind) = Self::collectible(r) else {
            return;
        };
        let key = Self::key(r);
        let total = self
            .regions
            .iter()
            .filter(|r| Self::collectible(r) == Some(kind))
            .map(Self::key)
            .collect::<BTreeSet<_>>()
            .len();
        let set = self.profile.collected.entry(kind).or_default();
        let first = set.insert(key);
        let count = set.len();
        if let Some(hit) = prop {
            self.profile.prop_hits.insert(hit);
        }
        out.push(InteractionEvent::Collectible {
            key,
            kind,
            first,
            count,
            total,
            zone: prop.map(|p| p.0),
            instance: prop.map(|p| p.1),
        });
        if first || kind == CollectibleKind::Billboard {
            out.push(InteractionEvent::Boost { kind });
        }
    }
    fn discover(&mut self, index: usize, out: &mut Vec<InteractionEvent>) {
        let r = &self.regions[index];
        let Some(kind) = Self::service(r) else { return };
        let id = r.id;
        let total = self
            .regions
            .iter()
            .filter(|r| Self::service(r) == Some(kind))
            .map(|r| r.id)
            .collect::<BTreeSet<_>>()
            .len();
        let set = self.profile.discovered.entry(kind).or_default();
        if set.insert(id) {
            out.push(InteractionEvent::Discovered {
                id,
                kind,
                count: set.len(),
                total,
            });
        }
    }
    /// The caller must supply an actual player prop impact. Region proximity alone
    /// cannot collect a gate or billboard. Last hit per tick matches the console latch.
    pub fn on_prop_hit(&mut self, zone: u16, instance: u32, position: Vec3, player_crashing: bool) {
        if player_crashing {
            return;
        }
        for (index, r) in self.regions.iter().enumerate() {
            if !matches!(
                Self::collectible(r),
                Some(CollectibleKind::Smash | CollectibleKind::Billboard)
            ) {
                continue;
            }
            // The catalogue already stores half extents (original authored dimensions / 2).
            let radius = r.region.half_extents.max_element();
            if position.distance_squared(r.region.centre) < radius * radius
                && r.region.contains(position)
            {
                self.prop_latch = Some((index, zone, instance));
                break;
            }
        }
    }
    pub fn update(&mut self, dt: f32, input: InteractionInput) -> Vec<InteractionEvent> {
        let mut out = Vec::new();
        if !(dt > 0.0 && dt.is_finite()) {
            return out;
        }
        if let Some((index, zone, instance)) = self.prop_latch.take() {
            if !input.crashing {
                self.complete(index, Some((zone, instance)), &mut out);
            }
        }
        // Timer advances after an entry is processed; release only on the 2.1s crossing.
        for (index, timer) in self.timers.iter_mut().enumerate() {
            if *timer < 0.0 {
                continue;
            }
            let before = *timer;
            *timer -= dt;
            if before > 2.1 && *timer <= 2.1 {
                if let Some(kind) = Self::service(&self.regions[index]) {
                    out.push(InteractionEvent::ServiceFinished {
                        id: self.regions[index].id,
                        kind,
                    });
                }
            }
        }
        let mut inside = BTreeSet::new();
        let mut started_jump = false;
        // Console trigger queries skip placement jumps >=10m; swept tests preserve fast crossings.
        let movement_valid = input.position.distance_squared(input.previous) < 100.0;
        for index in 0..self.regions.len() {
            let r = &self.regions[index];
            let contains = r.region.contains(input.position);
            if contains {
                inside.insert(index);
            }
            let entered = movement_valid
                && !self.inside.contains(&index)
                && r.region.segment_hits(input.previous, input.position);
            if let Some(kind) = Self::service(r) {
                if input.online && kind != ServiceKind::CarPark {
                    let delta = r.region.centre - input.position;
                    if delta.x * delta.x + delta.z * delta.z < 5625.0 && delta.y.abs() < 5.0 {
                        self.discover(index, &mut out);
                    }
                }
                if !entered || input.showtime || input.crashing || input.gear == 0 {
                    continue;
                }
                self.discover(index, &mut out);
                if kind == ServiceKind::Junkyard
                    && (!input.freeburn || input.invite || (input.paused && input.online))
                {
                    continue;
                }
                let id = self.regions[index].id;
                if kind == ServiceKind::Paint {
                    if !input.paint_eligible {
                        out.push(InteractionEvent::CannotPaint { id });
                        continue;
                    }
                    if input.base_deformation > 0.0 {
                        out.push(InteractionEvent::MustRepair { id });
                        continue;
                    }
                }
                if self.timers[index] < 0.0 {
                    out.push(InteractionEvent::Service { id, kind });
                    if !matches!(kind, ServiceKind::Junkyard | ServiceKind::CarPark) {
                        self.timers[index] = 3.0;
                    }
                } else if self.timers[index] < 1.0 {
                    self.timers[index] = 1.0;
                }
            } else if Self::collectible(r) == Some(CollectibleKind::Jump)
                && entered
                && self.jump.is_none()
                && !input.crashing
            {
                let key = Self::key(r);
                let done = self.collected(CollectibleKind::Jump, key);
                let forward = r.region.rotation * Vec3::Z;
                let direction = input.rotation * Vec3::Z;
                let dot = forward.dot(direction);
                if input.velocity.length() * 2.2369363 < 40.0 || done || (r.one_way && dot < 0.0) {
                    continue;
                }
                if input.freeburn {
                    let camera = usize::from(dot < 0.0);
                    out.push(InteractionEvent::JumpStarted {
                        key,
                        camera_type: r.camera_type[camera],
                        camera_cut: r.camera_cut[camera],
                        first: !done,
                    });
                }
                self.jump = Some(Jump {
                    region: index,
                    airborne: false,
                    landing_time: 0.0,
                    show_name: input.freeburn,
                });
                started_jump = true;
            }
        }
        self.inside = inside;
        if input.crashing {
            self.jump = None;
        }
        if let Some(mut jump) = self.jump.take() {
            if jump.show_name && !started_jump {
                out.push(InteractionEvent::JumpName {
                    key: Self::key(&self.regions[jump.region]),
                });
                jump.show_name = false;
            }
            if input.wheels_grounded == 0 {
                jump.airborne = true;
                jump.landing_time = 0.0;
            } else {
                jump.landing_time += dt;
            }
            if jump.airborne && jump.landing_time > 0.5 {
                self.complete(jump.region, None, &mut out);
            } else {
                self.jump = Some(jump);
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn region(kind: u8, id: u64, group_id: u64) -> InteractionRegion {
        InteractionRegion {
            kind,
            id,
            group_id,
            region: InteractionBox {
                centre: Vec3::ZERO,
                half_extents: Vec3::splat(2.0),
                rotation: Quat::IDENTITY,
            },
            camera_cut: [1, 2],
            camera_type: [1, 1],
            one_way: false,
        }
    }
    fn input() -> InteractionInput {
        InteractionInput {
            previous: Vec3::new(0.0, 0.0, -3.0),
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
            velocity: Vec3::Z * 30.0,
            crashing: false,
            gear: 1,
            wheels_grounded: 15,
            showtime: false,
            freeburn: true,
            online: false,
            paused: false,
            invite: false,
            paint_eligible: true,
            base_deformation: 0.0,
        }
    }
    #[test]
    fn impact_required_groups_deduplicate_and_billboards_reaward_boost() {
        let mut system =
            Interactions::new(vec![region(8, 1, 9), region(8, 2, 9), region(12, 3, 0)]);
        assert!(system.update(0.1, input()).is_empty());
        system.on_prop_hit(3, 4, Vec3::ZERO, false);
        let first = system.update(0.1, input());
        assert!(matches!(
            first[0],
            InteractionEvent::Collectible {
                first: true,
                count: 1,
                total: 1,
                ..
            }
        ));
        system.on_prop_hit(3, 4, Vec3::ZERO, false);
        assert_eq!(system.update(0.1, input()).len(), 1);
        let mut bill = Interactions::new(vec![region(12, 3, 0)]);
        for _ in 0..2 {
            bill.on_prop_hit(3, 4, Vec3::ZERO, false);
            assert_eq!(bill.update(0.1, input()).len(), 2);
        }
    }
    #[test]
    fn jump_requires_air_and_any_wheel_landing_settle_and_cancels_on_crash() {
        let mut system = Interactions::new(vec![region(7, 1, 0)]);
        system.update(0.1, input());
        let mut tick = input();
        tick.previous = tick.position;
        assert!(!system
            .update(0.6, tick)
            .iter()
            .any(|e| matches!(e, InteractionEvent::Collectible { .. })));
        tick.wheels_grounded = 0;
        system.update(0.1, tick);
        tick.wheels_grounded = 1;
        assert!(system.update(0.5, tick).is_empty());
        assert!(system.update(0.01, tick).iter().any(|e| matches!(
            e,
            InteractionEvent::Collectible {
                kind: CollectibleKind::Jump,
                ..
            }
        )));
        system.reset_transient();
        tick = input();
        tick.crashing = true;
        assert!(system.update(0.1, tick).is_empty());
    }
    #[test]
    fn service_reentry_cooldown_and_profile_roundtrip() {
        let mut system = Interactions::new(vec![region(1, 42, 0)]);
        let events = system.update(0.1, input());
        assert!(events.iter().any(|e| matches!(
            e,
            InteractionEvent::Service {
                kind: ServiceKind::Gas,
                ..
            }
        )));
        system.update(0.1, input());
        let mut away = input();
        away.position = Vec3::Z * 3.0;
        away.previous = away.position;
        system.update(0.1, away);
        assert!(!system
            .update(0.1, input())
            .iter()
            .any(|e| matches!(e, InteractionEvent::Service { .. })));
        let json = system.to_json().unwrap();
        let mut restored = Interactions::new(vec![region(1, 42, 0)]);
        restored.from_json(&json).unwrap();
        assert!(restored
            .update(0.1, input())
            .iter()
            .all(|e| !matches!(e, InteractionEvent::Discovered { .. })));
        assert!(restored.profile.discovered[&ServiceKind::Gas].contains(&42));
    }
    #[test]
    fn paint_restrictions_and_swept_entries_skip_teleports() {
        let mut system = Interactions::new(vec![region(3, 42, 0)]);
        let mut tick = input();
        tick.paint_eligible = false;
        assert!(system
            .update(0.1, tick)
            .iter()
            .any(|e| matches!(e, InteractionEvent::CannotPaint { .. })));
        system.reset_transient();
        tick.paint_eligible = true;
        tick.base_deformation = 0.1;
        assert!(system
            .update(0.1, tick)
            .iter()
            .any(|e| matches!(e, InteractionEvent::MustRepair { .. })));
        system.reset_transient();
        tick.base_deformation = 0.0;
        tick.previous = Vec3::Z * -4.0;
        tick.position = Vec3::Z * 4.0;
        assert!(system.update(0.1, tick).iter().any(|e| matches!(
            e,
            InteractionEvent::Service {
                kind: ServiceKind::Paint,
                ..
            }
        )));
        system.reset_transient();
        tick.previous = Vec3::Z * -20.0;
        assert!(!system
            .update(0.1, tick)
            .iter()
            .any(|e| matches!(e, InteractionEvent::Service { .. })));
    }
    #[test]
    fn typed_keys_and_prop_identity_survive_reload() {
        let mut system = Interactions::new(vec![region(8, 1, 8)]);
        system.on_prop_hit(12, 70000, Vec3::ZERO, false);
        system.update(0.1, input());
        let mut restored = Interactions::new(vec![region(8, 1, 8)]);
        restored.from_json(&system.to_json().unwrap()).unwrap();
        assert!(restored.profile.prop_hits.contains(&(12, 70000)));
        restored.on_prop_hit(12, 70000, Vec3::ZERO, false);
        assert!(matches!(
            restored.update(0.1, input())[0],
            InteractionEvent::Collectible {
                first: false,
                count: 1,
                ..
            }
        ));
    }
}
