//! Authored prop lifecycle port. State thresholds, budgets and first-move policy
//! follow BrnPropEntityModule/PropZoneManager. The host OBB contact solver and
//! ground support replace RenderWare; leaning joints are an explicit approximation.
use bp_world::props::{PropCatalog, PropShape, PropType, PropVolume, Respawn};
use glam::{Mat3, Mat4, Vec3};
use vehicle_sim::{
    body::{Body, Space},
    collision_result::{CollisionCategory, CollisionResult},
    dynamic_contact::{self, BoxShape},
};

const MPH: f32 = 2.2369363;
const PROP_BUDGET: usize = 15;
const PART_BUDGET: usize = 30;
const LOADED_BUDGET: usize = 5400;

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
#[repr(u8)]
pub enum PropState {
    NonPhysical = 0,
    Static = 1,
    Leaning = 2,
    ExtraComPhysical = 3,
    Physical = 4,
    Moved = 5,
    Smashed = 6,
}

/// Speed thresholds are MPH; the smash gate uses the normal component, not speed.
pub fn desired_state(speed_mph: f32, lean: f32, move_threshold: f32, joint: u8) -> PropState {
    if move_threshold < 1.0 {
        return PropState::Physical;
    }
    if speed_mph > move_threshold {
        PropState::Physical
    } else if speed_mph > lean && joint != 0 {
        PropState::Leaning
    } else {
        PropState::Static
    }
}
pub fn should_smash(impact_mph: f32, smash: f32, move_threshold: f32, parts: usize) -> bool {
    parts != 0 && (impact_mph > smash || smash < move_threshold + 0.1)
}

#[derive(Debug, Clone, PartialEq)]
pub enum PropEvent {
    Hit {
        id: u32,
        zone: u16,
        instance: u32,
        position: Vec3,
        collision: CollisionResult,
        progression: bool,
        hit_before: bool,
        resource: u64,
        surface_id: u32,
        sound_impulse: f32,
    },
    StateChanged {
        id: u32,
        old: PropState,
        new: PropState,
    },
    FirstMoved {
        id: u32,
        position: Vec3,
    },
    Broken {
        id: u32,
        position: Vec3,
    },
    Removed {
        id: u32,
    },
}
#[derive(Debug, Clone)]
pub struct PropDraw {
    pub id: u32,
    pub model: u64,
    pub file: u32,
    pub matrix: [f32; 16],
    pub part: Option<u16>,
}

#[derive(Clone)]
struct LiveProp {
    body: Body,
    state: PropState,
    age: f32,
    quiet: f32,
    moved: bool,
    contacted: bool,
    loaded: bool,
    hit: bool,
    type_id: u32,
    scene_index: Option<u16>,
}
#[derive(Clone)]
struct Fragment {
    owner: usize,
    part: usize,
    body: Body,
    half: Vec3,
    com: Vec3,
    center: Vec3,
    age: f32,
    quiet: f32,
    physical: bool,
}
pub struct PropSystem {
    catalog: PropCatalog,
    props: Vec<LiveProp>,
    fragments: Vec<Fragment>,
    tick: u64,
    scene_slots: Vec<bool>,
    pub allow_progression: bool,
    pub player_crashing: bool,
    /// RaceCarPhysics::ApplyPropCollisionImpulseSum requires all wheels traction.
    pub all_wheels_have_traction: bool,
    /// Host residency radius; infinity disables distance streaming.
    pub stream_distance: f32,
}
fn body_for(ty: &PropType, m: [f32; 16]) -> Body {
    let (pos, rot) = pose(m);
    let mut b = Body::new(
        ty.mass.max(0.001),
        Vec3::from_array(ty.half_extents).max(Vec3::splat(0.01)),
        pos + rot * Vec3::from_array(ty.com),
    );
    b.rot = rot;
    let i = Vec3::from_array(ty.inertia) * 3.;
    if i.is_finite() && i.min_element() > 0. {
        b.local_inv_inertia = i.recip();
    }
    b.update_world_inertia();
    b
}
fn physical(state: PropState) -> bool {
    matches!(
        state,
        PropState::Static | PropState::Leaning | PropState::Physical | PropState::ExtraComPhysical
    )
}
impl PropSystem {
    pub fn new(catalog: PropCatalog) -> Self {
        let props = catalog
            .placements
            .iter()
            .map(|p| {
                let body = catalog
                    .types
                    .get(&p.type_id)
                    .map(|ty| body_for(ty, p.matrix))
                    .unwrap_or_else(|| Body::new(1., Vec3::ONE, pose(p.matrix).0));
                LiveProp {
                    body,
                    state: PropState::NonPhysical,
                    age: 0.,
                    quiet: 0.,
                    moved: false,
                    contacted: false,
                    loaded: false,
                    hit: false,
                    type_id: p.type_id,
                    scene_index: None,
                }
            })
            .collect();
        Self {
            catalog,
            props,
            fragments: Vec::new(),
            tick: 0,
            scene_slots: vec![false; LOADED_BUDGET],
            allow_progression: true,
            player_crashing: false,
            all_wheels_have_traction: true,
            stream_distance: 500.,
        }
    }
    pub fn catalog(&self) -> &PropCatalog {
        &self.catalog
    }
    pub fn state(&self, id: u32) -> Option<PropState> {
        self.props.get(id as usize).map(|p| p.state)
    }
    /// Saved progression uses the source's authored zone + index-within-zone.
    pub fn restore_collected(&mut self, zone: u16, index: u32) {
        for (p, placement) in self.props.iter_mut().zip(&self.catalog.placements) {
            if placement.zone == zone
                && placement.index == index
                && placement.respawn != Respawn::Ordinary
            {
                p.hit = true;
                if let Some(slot) = p.scene_index.take() {
                    self.scene_slots[slot as usize] = false;
                }
                p.loaded = false;
                p.state = PropState::NonPhysical;
            }
        }
        self.fragments.retain(|f| self.props[f.owner].loaded);
    }
    pub fn restore_hits(&mut self, hits: &std::collections::BTreeSet<(u16, u32)>) {
        for &(zone, index) in hits {
            self.restore_collected(zone, index);
        }
    }
    /// Explicit session reset clears persisted hit bookkeeping and authored poses.
    pub fn reset(&mut self) {
        self.fragments.clear();
        self.tick = 0;
        self.scene_slots.fill(false);
        for (p, placement) in self.props.iter_mut().zip(&self.catalog.placements) {
            if let Some(t) = self.catalog.types.get(&placement.type_id) {
                p.body = body_for(t, placement.matrix);
            }
            p.type_id = placement.type_id;
            p.state = PropState::NonPhysical;
            p.age = 0.;
            p.quiet = 0.;
            p.moved = false;
            p.contacted = false;
            p.loaded = false;
            p.hit = false;
            p.scene_index = None;
        }
    }
    fn set_state(&mut self, i: usize, next: PropState, events: &mut Vec<PropEvent>) {
        let old = self.props[i].state;
        if old != next {
            self.props[i].state = next;
            events.push(PropEvent::StateChanged {
                id: i as u32,
                old,
                new: next,
            });
        }
    }
    fn allocate(&mut self, i: usize, events: &mut Vec<PropEvent>) -> bool {
        if physical(self.props[i].state) {
            return true;
        }
        let residents: Vec<usize> = self
            .props
            .iter()
            .enumerate()
            .filter(|(_, p)| p.loaded && physical(p.state))
            .map(|(i, _)| i)
            .collect();
        if residents.len() >= PROP_BUDGET {
            let candidate = residents
                .into_iter()
                .filter(|&j| self.props[j].age >= 0.01)
                .max_by(|&a, &b| {
                    self.props[a]
                        .age
                        .total_cmp(&self.props[b].age)
                        .then(a.cmp(&b))
                });
            let Some(j) = candidate else { return false };
            self.set_state(j, PropState::Moved, events);
            self.props[j].body.lin = Vec3::ZERO;
            self.props[j].body.ang = Vec3::ZERO;
        }
        self.props[i].age = 0.;
        true
    }
    fn break_prop(&mut self, i: usize, events: &mut Vec<PropEvent>) {
        let Some(ty) = self.catalog.types.get(&self.props[i].type_id).cloned() else {
            return;
        };
        let prop = &self.props[i];
        let origin = prop.body.pos;
        let pose = prop.body.clone();
        self.set_state(i, PropState::Smashed, events);
        events.push(PropEvent::Broken {
            id: i as u32,
            position: origin,
        });
        for (part, t) in ty.parts.iter().enumerate() {
            let mut body = Body::new(
                t.mass.max(0.001),
                Vec3::from_array(t.half_extents).max(Vec3::splat(0.01)),
                origin + pose.rot * Vec3::from_array(t.offset),
            );
            body.rot = pose.rot;
            body.lin = pose.lin + pose.ang.cross(body.pos - pose.pos);
            body.ang = pose.ang;
            let inertia = Vec3::from_array(t.inertia) * 3.;
            if inertia.is_finite() && inertia.min_element() > 0. {
                body.local_inv_inertia = inertia.recip();
            }
            body.update_world_inertia();
            // Like the source broker, only bodies resident for >=0.01s can be evicted.
            let active = self.fragments.iter().filter(|f| f.physical).count();
            let mut enabled = true;
            if active >= PART_BUDGET {
                if let Some(j) = self
                    .fragments
                    .iter()
                    .enumerate()
                    .filter(|(_, f)| f.physical && f.age >= 0.01)
                    .max_by(|a, b| a.1.age.total_cmp(&b.1.age).then(a.0.cmp(&b.0)))
                    .map(|(j, _)| j)
                {
                    self.fragments[j].physical = false;
                } else {
                    enabled = false;
                }
            }
            self.fragments.push(Fragment {
                owner: i,
                part,
                body,
                half: Vec3::from_array(t.half_extents).max(Vec3::splat(0.01)),
                com: Vec3::ZERO,
                center: Vec3::from_array(t.bounds_center),
                age: 0.,
                quiet: 0.,
                physical: enabled,
            });
        }
    }
    fn stream(&mut self, player: Vec3, events: &mut Vec<PropEvent>) {
        for i in 0..self.props.len() {
            let placement = &self.catalog.placements[i];
            let origin = Vec3::new(
                placement.matrix[12],
                placement.matrix[13],
                placement.matrix[14],
            );
            let nearby =
                origin.distance_squared(player) <= self.stream_distance * self.stream_distance;
            if !nearby && self.props[i].loaded {
                if let Some(slot) = self.props[i].scene_index.take() {
                    self.scene_slots[slot as usize] = false;
                }
                self.props[i].loaded = false;
                self.props[i].contacted = false;
                self.fragments.retain(|f| f.owner != i);
                self.set_state(i, PropState::NonPhysical, events);
                events.push(PropEvent::Removed { id: i as u32 });
            } else if nearby && !self.props[i].loaded {
                let p = &mut self.props[i];
                // Persistent never-respawn props remain absent. Changed props use the
                // authored alternate type; its graphics require a matching resolved model.
                if p.hit && placement.respawn == Respawn::Never {
                    continue;
                }
                p.type_id = if p.hit && placement.respawn == Respawn::Changed {
                    placement.alternative_type as u32
                } else {
                    placement.type_id
                };
                let Some(t) = self.catalog.types.get(&p.type_id) else {
                    continue;
                };
                let Some(slot) = self.scene_slots.iter().position(|used| !used) else {
                    continue;
                };
                self.scene_slots[slot] = true;
                p.scene_index = Some(slot as u16);
                p.body = body_for(t, placement.matrix);
                p.state = PropState::NonPhysical;
                p.age = 0.;
                p.quiet = 0.;
                p.moved = false;
                p.loaded = true;
            }
        }
    }
    pub fn update(
        &mut self,
        dt: f32,
        player: &mut Body,
        player_half: Vec3,
        previous: Vec3,
        ground: &collision_bp::CollisionWorld,
    ) -> Vec<PropEvent> {
        let mut events = Vec::new();
        if !dt.is_finite() || dt <= 0. || !player.pos.is_finite() {
            return events;
        }
        self.tick += 1;
        self.stream(player.pos, &mut events);
        let speed_mph = player.lin.length() * MPH;
        let mut prop_impulse_sum = Vec3::ZERO;
        // The car has already integrated this tick. Sweep its actual previous->current
        // translation, preserving high-speed crossings instead of testing the final pose.
        for i in 0..self.props.len() {
            if !self.props[i].loaded || self.props[i].state == PropState::Smashed {
                continue;
            }
            let (zone, instance, flags, respawn) = {
                let placement = &self.catalog.placements[i];
                (
                    placement.zone,
                    placement.instance,
                    placement.flags,
                    placement.respawn,
                )
            };
            if flags & 1 != 0 {
                continue;
            }
            let Some(descriptor) = self.catalog.types.get(&self.props[i].type_id) else {
                continue;
            };
            // Conservative translational sphere rejection before cloning descriptors or
            // running the 15-axis OBB sweep. Geometry is still resolved by the sweep.
            let bounds_center = self.props[i].body.pos
                + self.props[i].body.rot * Vec3::from_array(descriptor.bounds_center);
            let reach = Vec3::from_array(descriptor.half_extents).length()
                + player_half.length()
                + player.pos.distance(previous)
                + self.props[i].body.lin.length() * dt;
            if bounds_center.distance_squared(previous) > reach * reach {
                self.props[i].contacted = false;
                continue;
            }
            let ty = descriptor.clone();
            let com = Vec3::from_array(ty.com);
            let half = Vec3::from_array(ty.half_extents);
            if !half.is_finite() || half.min_element() <= 0. {
                continue;
            }
            let prop = &self.props[i];
            let pre_prop_origin = prop.body.pos;
            let prop_velocity = if matches!(
                prop.state,
                PropState::Physical | PropState::ExtraComPhysical
            ) {
                prop.body.lin
            } else {
                Vec3::ZERO
            };
            let travel = (player.pos - previous) / dt;
            let car = BoxShape {
                centre: previous,
                axes: player.rot,
                half: player_half,
                velocity: travel,
            };
            let Some((mut contact, surface_id)) =
                volume_contact(car, &prop.body, &ty.volumes, prop_velocity, dt)
            else {
                self.props[i].contacted = false;
                continue;
            };
            let impact = player.lin.dot(contact.normal).abs() * MPH;
            let desired = if self.props[i].state == PropState::Moved {
                PropState::Physical
            } else {
                desired_state(
                    speed_mph,
                    ty.lean_threshold,
                    ty.move_threshold,
                    ty.joint_type,
                )
            };
            if (desired > self.props[i].state
                || self.props[i].state == PropState::Moved && desired == PropState::Physical)
                && self.allocate(i, &mut events)
            {
                self.set_state(i, desired, &mut events);
            }
            // FindPropIndex returns no body when the broker refuses a slot. The
            // console drops that contact; it never substitutes an immovable wall.
            if !physical(self.props[i].state) {
                self.props[i].contacted = false;
                continue;
            }
            let movable = matches!(
                self.props[i].state,
                PropState::Physical | PropState::ExtraComPhysical
            );
            let pre = [player.lin, self.props[i].body.lin];
            // Evaluate the response at TOI without integrating the car a second time.
            let mut car_body = player.clone();
            car_body.pos = previous + travel * contact.time;
            let mut target_body = self.props[i].body.clone();
            target_body.pos += target_body.lin * contact.time;
            let contact_local = [
                car_body.rot.transpose() * (contact.point - car_body.pos),
                target_body.rot.transpose() * (contact.point - target_body.pos),
            ];
            let relative_velocity = car_body.point_velocity(contact.point, Space::World)
                - target_body.point_velocity(contact.point, Space::World);
            if !movable {
                target_body.mass = 1e12;
                target_body.local_inv_inertia = Vec3::ZERO;
                target_body.lin = Vec3::ZERO;
                target_body.ang = Vec3::ZERO;
                target_body.update_world_inertia();
            }
            contact.depth = contact.depth.max(0.);
            let dummy_impulse = dynamic_contact::resolve(&mut car_body, &mut target_body, contact);
            // ARTIST ProcessPotentialContact routes free and jointed props to a
            // dummy race-car body (owner11). Its full solver response MUST NOT be
            // written back to the real player as though the prop were a vehicle.
            let jointed = self.props[i].state == PropState::Leaning;
            let impulse;
            if !movable && !jointed {
                impulse = dummy_impulse;
                player.lin = car_body.lin;
                player.ang = car_body.ang;
                if impulse > 0. {
                    player.pos = car_body.pos + car_body.lin * (dt - contact.time);
                }
            } else if jointed {
                // Lean/Tilt each use a world-space impulse of half the approaching
                // linear momentum, plus half penetration translation. No angular
                // collision impulse is applied to the real car here.
                impulse = (-player.lin.dot(contact.normal)).max(0.) * player.mass * 0.5;
                player.lin += contact.normal * (impulse / player.mass);
                player.pos += contact.normal * (contact.depth * 0.5);
            } else {
                let raw = prop_collision_impulse(
                    player,
                    &self.props[i].body,
                    ty.mass,
                    contact.point,
                    contact.normal,
                );
                prop_impulse_sum += raw;
                impulse = filter_prop_impulse(raw, player, self.all_wheels_have_traction).length();
            }
            if movable {
                self.props[i].body.lin = target_body.lin;
                self.props[i].body.ang = target_body.ang;
            } else if impact > 0. && self.props[i].state == PropState::Leaning {
                // Host joint approximation: rotate about authored joint locator, clamp
                // to authored max angle; the complete RenderWare Lean/Tilt solver is absent.
                let (origin, base_rot) = pose(self.catalog.placements[i].matrix);
                let prop = &mut self.props[i];
                let pivot = origin + base_rot * (com + Vec3::from_array(ty.joint_locator));
                let axis = Vec3::Y.cross(-contact.normal).normalize_or_zero();
                if axis != Vec3::ZERO {
                    let angle = (impact / 80.).min(ty.max_angle_cos.clamp(-1., 1.).acos());
                    let r = Mat3::from_axis_angle(axis, angle);
                    prop.body.rot = r * base_rot;
                    prop.body.pos = pivot + r * (origin + base_rot * com - pivot);
                    prop.body.update_world_inertia();
                }
            }
            if !self.props[i].contacted {
                let collision = CollisionResult::new(
                    0,
                    Some(
                        0x03000000
                            | ((self.props[i].scene_index.expect("loaded scene slot") as u32)
                                << 10),
                    ),
                    self.tick,
                    contact.point,
                    contact.normal,
                    pre,
                    impulse,
                    CollisionCategory::Prop,
                )
                .with_contact_local(contact_local)
                .with_relative_velocity(relative_velocity);
                let progression = self.allow_progression
                    && !self.player_crashing
                    && !self.props[i].moved
                    && respawn != Respawn::Ordinary;
                let hit_before = self.props[i].hit;
                events.push(PropEvent::Hit {
                    id: i as u32,
                    zone,
                    instance,
                    position: pre_prop_origin,
                    collision,
                    progression,
                    hit_before,
                    resource: ty.resource,
                    surface_id,
                    sound_impulse: dummy_impulse,
                });
                if progression {
                    self.props[i].hit = true;
                }
            }
            self.props[i].contacted = true;
            if physical(self.props[i].state)
                && should_smash(
                    impact,
                    ty.smash_threshold,
                    ty.move_threshold,
                    ty.parts.len(),
                )
            {
                self.break_prop(i, &mut events);
            }
        }
        let real_prop_impulse =
            filter_prop_impulse(prop_impulse_sum, player, self.all_wheels_have_traction);
        if real_prop_impulse != Vec3::ZERO {
            player.add_world_impulse(real_prop_impulse);
            player.calculate_new_velocity(0.);
        }
        for i in 0..self.props.len() {
            let prop = &mut self.props[i];
            if !prop.loaded || !physical(prop.state) {
                continue;
            }
            prop.age += dt;
            if !matches!(
                prop.state,
                PropState::Physical | PropState::ExtraComPhysical
            ) {
                continue;
            }
            let Some(ty) = self.catalog.types.get(&prop.type_id) else {
                continue;
            };
            if !prop.moved && prop.body.lin.abs().max_element() > 0.5 {
                prop.moved = true;
                events.push(PropEvent::FirstMoved {
                    id: i as u32,
                    position: prop.body.pos,
                });
            }
            integrate(
                &mut prop.body,
                Vec3::from_array(ty.half_extents),
                Vec3::from_array(ty.bounds_center),
                dt,
                ground,
            );
            if prop.body.lin.length_squared() < 0.04 && prop.body.ang.length_squared() < 0.04 {
                prop.quiet += dt
            } else {
                prop.quiet = 0.;
            }
            // RenderWare frozen notification replaced by one second at rest.
            if prop.quiet >= 1. || prop.body.pos.y < -1000. {
                prop.body.lin = Vec3::ZERO;
                prop.body.ang = Vec3::ZERO;
                self.set_state(i, PropState::Moved, &mut events);
            }
        }
        for f in &mut self.fragments {
            if !f.physical {
                continue;
            }
            f.age += dt;
            integrate(&mut f.body, f.half, f.center, dt, ground);
            if f.body.lin.length_squared() < 0.04 && f.body.ang.length_squared() < 0.04 {
                f.quiet += dt
            } else {
                f.quiet = 0.;
            }
            if f.quiet >= 1. || f.body.pos.y < -1000. {
                f.physical = false;
            }
        }
        events
    }
    pub fn draws(&self) -> Vec<PropDraw> {
        let mut draws = Vec::new();
        for (i, prop) in self.props.iter().enumerate() {
            if !prop.loaded || prop.state == PropState::Smashed || prop.body.pos.y < -1000. {
                continue;
            }
            let p = &self.catalog.placements[i];
            if !self.catalog.types.contains_key(&prop.type_id) {
                continue;
            }
            let model = if prop.type_id != p.type_id {
                p.alternative_model
            } else {
                p.model
            };
            if let Some(model) = model {
                // RenderModel receives the entity's COM-shifted transform verbatim.
                // Prop mesh vertices and collision volumes already use that local frame.
                let body = prop.body.clone();
                draws.push(PropDraw {
                    id: i as u32,
                    model,
                    file: p.file,
                    matrix: matrix(&body),
                    part: None,
                });
            }
        }
        for f in &self.fragments {
            if !self.props[f.owner].loaded || f.body.pos.y < -1000. {
                continue;
            }
            let p = &self.catalog.placements[f.owner];
            let models = if self.props[f.owner].type_id != p.type_id {
                &p.alternative_part_models
            } else {
                &p.part_models
            };
            if let Some(Some(model)) = models.get(f.part) {
                let mut b = f.body.clone();
                b.pos -= b.rot * f.com;
                draws.push(PropDraw {
                    id: f.owner as u32,
                    model: *model,
                    file: p.file,
                    matrix: matrix(&b),
                    part: Some(f.part as u16),
                });
            }
        }
        draws
    }
}
/// Sparse snapshot of displaced/broken world props and flying fragments for time rewind.
#[derive(Clone)]
pub struct PropSnapshot {
    changed: Vec<(usize, LiveProp)>,
    fragments: Vec<Fragment>,
    tick: u64,
    scene_slots: Vec<bool>,
}

fn lerp_body_pose(a: &Body, b: &Body, alpha: f32) -> (Vec3, Mat3) {
    let t = alpha.clamp(0.0, 1.0);
    let pos = a.pos.lerp(b.pos, t);
    let qa = glam::Quat::from_mat3(&a.rot).normalize();
    let qb = glam::Quat::from_mat3(&b.rot).normalize();
    let rot = Mat3::from_quat(qa.slerp(qb, t));
    (pos, rot)
}

impl PropSystem {
    /// Capture only props that have moved, leaned, been hit, or smashed, plus flying fragments.
    pub fn snapshot(&self) -> PropSnapshot {
        let mut changed = Vec::new();
        for (i, (p, placement)) in self.props.iter().zip(&self.catalog.placements).enumerate() {
            let dirty = p.moved
                || p.hit
                || p.contacted
                || p.type_id != placement.type_id
                || !matches!(p.state, PropState::NonPhysical | PropState::Static);
            if dirty {
                changed.push((i, p.clone()));
            }
        }
        PropSnapshot {
            changed,
            fragments: self.fragments.clone(),
            tick: self.tick,
            scene_slots: self.scene_slots.clone(),
        }
    }

    fn reset_prop_to_rest(&mut self, i: usize) {
        let placement = &self.catalog.placements[i];
        let p = &mut self.props[i];
        let was_loaded = p.loaded;
        if let Some(t) = self.catalog.types.get(&placement.type_id) {
            p.body = body_for(t, placement.matrix);
        }
        p.type_id = placement.type_id;
        p.state = if was_loaded {
            PropState::Static
        } else {
            PropState::NonPhysical
        };
        p.age = 0.;
        p.quiet = 0.;
        p.moved = false;
        p.contacted = false;
        p.hit = false;
        p.scene_index = None;
    }

    /// Restore displaced/broken props and fragments back to an earlier snapshot.
    pub fn restore(&mut self, snap: &PropSnapshot) {
        self.tick = snap.tick;
        self.scene_slots = snap.scene_slots.clone();
        self.fragments = snap.fragments.clone();
        for i in 0..self.props.len() {
            let p = &self.props[i];
            let placement = &self.catalog.placements[i];
            let dirty = p.moved
                || p.hit
                || p.contacted
                || p.type_id != placement.type_id
                || !matches!(p.state, PropState::NonPhysical | PropState::Static);
            if dirty {
                self.reset_prop_to_rest(i);
            }
        }
        for (i, saved) in &snap.changed {
            if let Some(dst) = self.props.get_mut(*i) {
                let was_loaded = dst.loaded;
                *dst = saved.clone();
                dst.loaded = saved.loaded || was_loaded;
            }
        }
    }

    /// Restore with smooth pose interpolation between snapshots `a` and `b` (`alpha` in 0..1).
    pub fn restore_interpolated(&mut self, a: &PropSnapshot, b: &PropSnapshot, alpha: f32) {
        let t = alpha.clamp(0.0, 1.0);
        let base = if t < 0.5 { a } else { b };
        self.restore(base);
        // Smoothly interpolate prop body transforms between a and b (including transitions to/from rest).
        for (i, sb) in &b.changed {
            if let Some(dst) = self.props.get_mut(*i) {
                if dst.state == PropState::Smashed {
                    continue;
                }
                if let Some((_, sa)) = a.changed.iter().find(|(idx, _)| idx == i) {
                    if sa.state != PropState::Smashed {
                        let (pos, rot) = lerp_body_pose(&sa.body, &sb.body, t);
                        dst.body.pos = pos;
                        dst.body.rot = rot;
                        dst.body.update_world_inertia();
                    }
                } else if let Some(ty) = self.catalog.types.get(&self.catalog.placements[*i].type_id) {
                    let rest = body_for(ty, self.catalog.placements[*i].matrix);
                    let (pos, rot) = lerp_body_pose(&rest, &sb.body, t);
                    dst.body.pos = pos;
                    dst.body.rot = rot;
                    dst.body.update_world_inertia();
                }
            }
        }
        // Smoothly interpolate flying prop fragments present in both snapshots.
        for frag in &mut self.fragments {
            let fa = a
                .fragments
                .iter()
                .find(|f| f.owner == frag.owner && f.part == frag.part);
            let fb = b
                .fragments
                .iter()
                .find(|f| f.owner == frag.owner && f.part == frag.part);
            if let (Some(fa), Some(fb)) = (fa, fb) {
                let (pos, rot) = lerp_body_pose(&fa.body, &fb.body, t);
                frag.body.pos = pos;
                frag.body.rot = rot;
                frag.body.update_world_inertia();
            }
        }
    }
}

/// BrnPropManager::ApplyPropRaceCarCollisionImpulse @0x825E3560. The
/// speed modifier subtracts squared speed from10 exactly, despite its name.
fn prop_collision_impulse(car: &Body, prop: &Body, mass: f32, point: Vec3, normal: Vec3) -> Vec3 {
    let closing = (prop.lin - car.point_velocity(point, Space::World))
        .dot(normal)
        .max(0.);
    normal * closing * mass * (10. - prop.lin.length_squared()).clamp(0., 1.)
}
/// RaceCarPhysics::ApplyPropCollisionImpulseSum @0x82600780. These are
/// recovered game constants, not a general reduction of solver impulses.
fn filter_prop_impulse(sum: Vec3, car: &Body, traction: bool) -> Vec3 {
    if !traction || car.lin.length_squared() <= 0.5 {
        return Vec3::ZERO;
    }
    let mut impulse = sum * 0.05;
    let up = car.rot.y_axis;
    impulse -= up * impulse.dot(up).max(0.);
    let limit = car.lin.length() * car.mass * 0.2;
    impulse = impulse.clamp(Vec3::splat(-limit), Vec3::splat(limit));
    impulse * (1. - ((car.lin.length() * MPH - 30.) / 55.).clamp(0., 1.))
}
fn volume_contact(
    car: BoxShape,
    body: &Body,
    volumes: &[PropVolume],
    velocity: Vec3,
    dt: f32,
) -> Option<(dynamic_contact::Contact, u32)> {
    let mut best: Option<(dynamic_contact::Contact, u32)> = None;
    for volume in volumes.iter().filter(|v| v.enabled()) {
        let (local_position, local_axes) = pose(volume.transform);
        let centre = body.pos + body.rot * local_position;
        let axes = body.rot * local_axes;
        let contact = match volume.shape {
            PropShape::Box {
                half_extents,
                fatness,
            } => dynamic_contact::sweep_rounded_box(
                car,
                BoxShape {
                    centre,
                    axes,
                    half: Vec3::from_array(half_extents),
                    velocity,
                },
                fatness,
                dt,
            ),
            PropShape::Sphere { radius } => {
                dynamic_contact::sweep_capsule(car, [centre, centre], radius, velocity, dt)
            }
            PropShape::Capsule {
                half_height,
                radius,
            } => dynamic_contact::sweep_capsule(
                car,
                [
                    centre - axes.z_axis * half_height,
                    centre + axes.z_axis * half_height,
                ],
                radius,
                velocity,
                dt,
            ),
            // No installed prop uses cylinders. Keep this unsupported rather than
            // reporting the conservative bounds envelope as an actual contact.
            PropShape::Cylinder { .. } => None,
        };
        if let Some(c) = contact {
            if best.as_ref().is_none_or(|(old, _)| {
                c.time < old.time || (c.time == old.time && c.depth > old.depth)
            }) {
                best = Some((c, volume.surface_id));
            }
        }
    }
    best
}
fn integrate(
    body: &mut Body,
    half: Vec3,
    center: Vec3,
    dt: f32,
    ground: &collision_bp::CollisionWorld,
) {
    body.add_world_force(Vec3::new(0., -9.81 * body.mass, 0.));
    body.calculate_new_velocity(dt);
    body.lin = body.lin.clamp_length_max(27.) * (-0.004 * dt).exp();
    body.ang = body.ang.clamp_length_max(30.) * (-0.005 * dt).exp();
    body.integrate_transform(dt);
    // Eight authored-bounds corner rays provide triangle support. They are a host
    // collision adapter, not the original convex RenderWare manifold.
    let mut lift = 0_f32;
    let mut normal = Vec3::Y;
    for x in [-1., 1.] {
        for y in [-1., 1.] {
            for z in [-1., 1.] {
                let point = body.pos + body.rot * (center + half * Vec3::new(x, y, z));
                if let Some(hit) =
                    ground.raycast((point + Vec3::Y * 0.5).to_array(), [0., -1., 0.], 0.55)
                {
                    let penetration = 0.5 - hit.t;
                    if penetration > lift {
                        lift = penetration;
                        normal = Vec3::from_array(hit.normal);
                    }
                }
            }
        }
    }
    if lift > 0. {
        body.pos.y += lift;
        let speed = body.lin.dot(normal);
        if speed < 0. {
            body.lin -= normal * speed;
        }
        body.lin *= (-4. * dt).exp();
        body.ang *= (-4. * dt).exp();
    }
}

fn pose(matrix: [f32; 16]) -> (Vec3, Mat3) {
    let m = Mat4::from_cols_array(&matrix);
    (
        m.w_axis.truncate(),
        Mat3::from_cols(
            m.x_axis.truncate().normalize_or_zero(),
            m.y_axis.truncate().normalize_or_zero(),
            m.z_axis.truncate().normalize_or_zero(),
        ),
    )
}
fn matrix(body: &Body) -> [f32; 16] {
    Mat4::from_cols(
        body.rot.x_axis.extend(0.),
        body.rot.y_axis.extend(0.),
        body.rot.z_axis.extend(0.),
        body.pos.extend(1.),
    )
    .to_cols_array()
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn authored_thresholds_are_strict_and_smash_uses_normal_speed() {
        assert_eq!(desired_state(10., 10., 20., 1), PropState::Static);
        assert_eq!(desired_state(20., 10., 20., 1), PropState::Leaning);
        assert_eq!(desired_state(20.01, 10., 20., 1), PropState::Physical);
        assert_eq!(desired_state(0., 10., 0.5, 0), PropState::Physical);
        assert!(!should_smash(30., 30., 10., 1));
        assert!(should_smash(30.01, 30., 10., 1));
        assert!(should_smash(0., 10., 10., 1));
        assert!(!should_smash(100., 10., 10., 0));
    }
    fn fixture(respawn: Respawn, smashable: bool) -> PropCatalog {
        use bp_world::props::{PropPartType, PropPlacement};
        let ty = PropType {
            id: 0,
            resource: 10,
            graphics_id: 10,
            joint_locator: [0.; 3],
            com: [0.; 3],
            inertia: [1.; 3],
            mass: 20.,
            radius: 1.,
            max_angle_cos: 0.8,
            lean_threshold: 10.,
            move_threshold: 20.,
            smash_threshold: 30.,
            max_state: 6,
            joint_type: 0,
            extra_info: 0,
            bounds_center: [0.; 3],
            half_extents: [0.5; 3],
            volumes: vec![PropVolume {
                transform: Mat4::IDENTITY.to_cols_array(),
                shape: PropShape::Box {
                    half_extents: [0.5; 3],
                    fatness: 0.,
                },
                flags: 1,
                group_id: 0,
                surface_id: 0,
            }],
            parts: if smashable {
                vec![PropPartType {
                    offset: [0., 0., 0.],
                    inertia: [1.; 3],
                    mass: 10.,
                    radius: 0.3,
                    bounds_center: [0.; 3],
                    half_extents: [0.3; 3],
                    volumes: vec![PropVolume {
                        transform: Mat4::IDENTITY.to_cols_array(),
                        shape: PropShape::Box {
                            half_extents: [0.3; 3],
                            fatness: 0.,
                        },
                        flags: 1,
                        group_id: 0,
                        surface_id: 0,
                    }],
                }]
            } else {
                vec![]
            },
        };
        PropCatalog {
            types: [(0, ty)].into_iter().collect(),
            placements: vec![PropPlacement {
                zone: 4,
                index: 0,
                instance: 77,
                type_id: 0,
                flags: 0,
                alternative_type: 0,
                respawn,
                matrix: Mat4::IDENTITY.to_cols_array(),
                file: 2,
                model: Some(10),
                part_models: vec![Some(11)],
                alternative_model: Some(12),
                alternative_part_models: vec![Some(13)],
                rotation: 192,
                min_angle: 0,
                max_angle: 255,
            }],
            unsupported_volumes: 0,
        }
    }
    #[test]
    fn authored_com_frame_is_shared_by_whole_draw_collision_and_fragments() {
        let mut catalog = fixture(Respawn::Ordinary, true);
        catalog.types.get_mut(&0).unwrap().com = [1., 3., -2.];
        catalog.types.get_mut(&0).unwrap().parts[0].offset = [2., 0., 1.];
        let rot = Mat3::from_rotation_y(0.7);
        let authored = Vec3::new(20., 5., -40.);
        catalog.placements[0].matrix = Mat4::from_cols(
            rot.x_axis.extend(0.),
            rot.y_axis.extend(0.),
            rot.z_axis.extend(0.),
            authored.extend(1.),
        )
        .to_cols_array();
        let expected = authored + rot * Vec3::new(1., 3., -2.);
        let mut system = PropSystem::new(catalog);
        system.stream(expected, &mut vec![]);
        let draw = system.draws().remove(0);
        assert!(
            (Vec3::new(draw.matrix[12], draw.matrix[13], draw.matrix[14]) - expected).length()
                < 1e-5
        );
        assert!((system.props[0].body.pos - expected).length() < 1e-5);
        system.break_prop(0, &mut vec![]);
        let part = system.draws().remove(0);
        let expected_part = expected + rot * Vec3::new(2., 0., 1.);
        assert!(
            (Vec3::new(part.matrix[12], part.matrix[13], part.matrix[14]) - expected_part).length()
                < 1e-5
        );
        assert!((system.fragments[0].body.pos - expected_part).length() < 1e-5);
    }
    #[test]
    fn high_speed_sweep_breaks_and_disables_whole_prop_collision() {
        let mut system = PropSystem::new(fixture(Respawn::Never, true));
        let mut car = Body::new(1000., Vec3::splat(0.5), Vec3::new(0., 0., 2.));
        car.lin = Vec3::Z * 100.;
        let ground = collision_bp::CollisionWorld::default();
        let events = system.update(
            0.04,
            &mut car,
            Vec3::splat(0.5),
            Vec3::new(0., 0., -2.),
            &ground,
        );
        assert!(events.iter().any(|e| matches!(e, PropEvent::Broken { .. })));
        assert!(events.iter().any(|e|matches!(e,PropEvent::Hit{position,collision,..} if *position==Vec3::ZERO && collision.category==CollisionCategory::Prop)));
        assert_eq!(system.state(0), Some(PropState::Smashed));
        assert!(system.draws().iter().all(|d| d.part.is_some()));
        let previous = car.pos;
        let second = system.update(0.01, &mut car, Vec3::splat(0.5), previous, &ground);
        assert!(!second
            .iter()
            .any(|e| matches!(e, PropEvent::Hit { .. } | PropEvent::Broken { .. })));
    }
    #[test]
    fn persisted_never_prop_stays_absent_but_ordinary_streams_back() {
        let ground = collision_bp::CollisionWorld::default();
        let mut car = Body::new(1000., Vec3::ONE, Vec3::ZERO);
        let mut persistent = PropSystem::new(fixture(Respawn::Never, false));
        persistent.restore_collected(4, 0);
        persistent.update(0.01, &mut car, Vec3::splat(0.1), Vec3::ZERO, &ground);
        assert!(persistent.draws().is_empty());
        let mut ordinary = PropSystem::new(fixture(Respawn::Ordinary, false));
        car.pos = Vec3::Z * 1000.;
        let previous = car.pos;
        ordinary.update(0.01, &mut car, Vec3::ONE, previous, &ground);
        car.pos = Vec3::Z * 10.;
        let previous = car.pos;
        ordinary.update(0.01, &mut car, Vec3::ONE, previous, &ground);
        assert_eq!(ordinary.draws().len(), 1);
    }
    #[test]
    fn pool_refuses_newborn_eviction_and_recycles_oldest() {
        let mut catalog = fixture(Respawn::Ordinary, false);
        let p = catalog.placements[0].clone();
        catalog.placements = vec![p; 16];
        let mut system = PropSystem::new(catalog);
        let mut events = Vec::new();
        for i in 0..15 {
            system.props[i].loaded = true;
            system.props[i].state = PropState::Physical;
        }
        assert!(!system.allocate(15, &mut events));
        system.props[2].age = 1.;
        system.props[8].age = 2.;
        assert!(system.allocate(15, &mut events));
        assert_eq!(system.state(8), Some(PropState::Moved));
        assert_eq!(system.state(2), Some(PropState::Physical));
    }
    #[test]
    fn movable_prop_transfers_momentum_and_first_move_fires_once() {
        let mut system = PropSystem::new(fixture(Respawn::Ordinary, false));
        let ground = collision_bp::CollisionWorld::default();
        let mut car = Body::new(1000., Vec3::splat(0.5), Vec3::Z * 2.);
        car.lin = Vec3::Z * 10.;
        let events = system.update(0.4, &mut car, Vec3::splat(0.5), -Vec3::Z * 2., &ground);
        assert!(car.lin.z > 9.9 && car.lin.z < 10.);
        assert!(system.props[0].body.lin.z > 0.);
        assert!(system.props[0].body.pos.z > 0.);
        assert_eq!(
            events
                .iter()
                .filter(|e| matches!(e, PropEvent::FirstMoved { .. }))
                .count(),
            1
        );
        let previous = car.pos;
        let events = system.update(0.01, &mut car, Vec3::splat(0.5), previous, &ground);
        assert!(!events
            .iter()
            .any(|e| matches!(e, PropEvent::FirstMoved { .. })));
        assert!(system.props[0].body.pos.is_finite());
        assert!(system.props[0].body.lin.is_finite());
    }
    #[test]
    fn disable_physics_placement_never_collides_or_moves() {
        let mut catalog = fixture(Respawn::Ordinary, true);
        catalog.placements[0].flags = 1;
        let mut system = PropSystem::new(catalog);
        let ground = collision_bp::CollisionWorld::default();
        let mut car = Body::new(1000., Vec3::splat(0.5), Vec3::Z * 2.);
        car.lin = Vec3::Z * 100.;
        let events = system.update(0.04, &mut car, Vec3::splat(0.5), -Vec3::Z * 2., &ground);
        assert!(events.is_empty());
        assert_eq!(car.lin, Vec3::Z * 100.);
        assert_eq!(system.props[0].body.pos, Vec3::ZERO);
        assert_eq!(system.draws().len(), 1);
    }
    #[test]
    fn changed_respawn_uses_authored_alternative_physics_and_graphics() {
        let mut catalog = fixture(Respawn::Changed, false);
        let mut alternate = catalog.types[&0].clone();
        alternate.id = 1;
        alternate.mass = 35.;
        catalog.types.insert(1, alternate);
        catalog.placements[0].alternative_type = 1;
        let mut system = PropSystem::new(catalog);
        system.restore_collected(4, 0);
        let ground = collision_bp::CollisionWorld::default();
        let mut car = Body::new(1000., Vec3::ONE, Vec3::Z * 10.);
        system.update(0.01, &mut car, Vec3::ONE, Vec3::Z * 10., &ground);
        assert_eq!(system.props[0].type_id, 1);
        assert_eq!(system.props[0].body.mass, 35.);
        assert_eq!(system.draws()[0].model, 12);
    }
    #[test]
    fn union_bounds_gap_is_not_a_contact() {
        let mut catalog = fixture(Respawn::Ordinary, false);
        let ty = catalog.types.get_mut(&0).unwrap();
        ty.half_extents = [2.5, 0.5, 0.5];
        ty.volumes = [-2., 2.]
            .map(|x| PropVolume {
                transform: Mat4::from_translation(Vec3::X * x).to_cols_array(),
                shape: PropShape::Box {
                    half_extents: [0.25, 0.5, 0.5],
                    fatness: 0.,
                },
                flags: 1,
                group_id: 0,
                surface_id: 0,
            })
            .to_vec();
        let mut system = PropSystem::new(catalog);
        let ground = collision_bp::CollisionWorld::default();
        let mut car = Body::new(1000., Vec3::splat(0.2), Vec3::Z * 2.);
        car.lin = Vec3::Z * 100.;
        let events = system.update(0.04, &mut car, Vec3::splat(0.2), -Vec3::Z * 2., &ground);
        assert!(!events
            .iter()
            .any(|e| matches!(e, PropEvent::Hit { .. } | PropEvent::Broken { .. })));
        assert_eq!(car.lin, Vec3::Z * 100.);
    }
    #[test]
    fn disabled_authored_volume_does_not_use_bounds_as_fallback() {
        let mut catalog = fixture(Respawn::Ordinary, true);
        catalog.types.get_mut(&0).unwrap().volumes[0].flags = 0;
        let mut system = PropSystem::new(catalog);
        let ground = collision_bp::CollisionWorld::default();
        let mut car = Body::new(1000., Vec3::splat(0.5), Vec3::Z * 2.);
        car.lin = Vec3::Z * 100.;
        let events = system.update(0.04, &mut car, Vec3::splat(0.5), -Vec3::Z * 2., &ground);
        assert!(!events
            .iter()
            .any(|e| matches!(e, PropEvent::Hit { .. } | PropEvent::Broken { .. })));
        assert_eq!(car.lin, Vec3::Z * 100.);
    }
    #[test]
    fn refused_physical_slot_drops_contact_instead_of_creating_a_wall() {
        let mut catalog = fixture(Respawn::Ordinary, false);
        let p = catalog.placements[0].clone();
        catalog.placements = (0..16)
            .map(|i| {
                let mut p = p.clone();
                p.index = i;
                if i < 15 {
                    p.matrix[12] = 20. + i as f32;
                }
                p
            })
            .collect();
        let mut system = PropSystem::new(catalog);
        system.stream(Vec3::ZERO, &mut vec![]);
        for p in &mut system.props[..15] {
            p.state = PropState::Physical;
        }
        let ground = collision_bp::CollisionWorld::default();
        let mut car = Body::new(1000., Vec3::splat(0.5), Vec3::Z * 2.);
        car.lin = Vec3::Z * 100.;
        let events = system.update(0.04, &mut car, Vec3::splat(0.5), -Vec3::Z * 2., &ground);
        assert_eq!(system.props[15].state, PropState::NonPhysical);
        assert!(!events
            .iter()
            .any(|e| matches!(e, PropEvent::Hit { id: 15, .. })));
        assert_eq!(car.lin, Vec3::Z * 100.);
        assert_eq!(car.pos, Vec3::Z * 2.);
    }
    #[test]
    fn rotated_capsule_envelope_corner_is_not_a_contact() {
        let mut catalog = fixture(Respawn::Ordinary, false);
        let ty = catalog.types.get_mut(&0).unwrap();
        ty.half_extents = [1.6, 0.1, 1.6];
        ty.bounds_center = [0.; 3];
        ty.volumes = vec![PropVolume {
            transform: Mat4::from_rotation_y(std::f32::consts::FRAC_PI_4).to_cols_array(),
            shape: PropShape::Capsule {
                half_height: 2.,
                radius: 0.1,
            },
            flags: 1,
            group_id: 0,
            surface_id: 0,
        }];
        let mut system = PropSystem::new(catalog);
        let ground = collision_bp::CollisionWorld::default();
        let previous = Vec3::new(1.4, 0., -1.5);
        let mut car = Body::new(1000., Vec3::splat(0.1), Vec3::new(1.4, 0., -1.3));
        car.lin = Vec3::Z * 10.;
        let events = system.update(0.02, &mut car, Vec3::splat(0.1), previous, &ground);
        assert!(!events.iter().any(|e| matches!(e, PropEvent::Hit { .. })));
        assert_eq!(car.lin, Vec3::Z * 10.);
    }
    #[test]
    fn movable_breakable_prop_uses_dummy_car_and_speed_faded_real_impulse() {
        let ground = collision_bp::CollisionWorld::default();
        for speed in [50., 100.] {
            let mut system = PropSystem::new(fixture(Respawn::Never, true));
            let mut car = Body::new(1000., Vec3::splat(0.5), Vec3::Z * 2.);
            car.lin = Vec3::Z * speed;
            car.ang = Vec3::new(0.2, 0.3, 0.4);
            let initial = car.clone();
            let events = system.update(
                4. / speed,
                &mut car,
                Vec3::splat(0.5),
                -Vec3::Z * 2.,
                &ground,
            );
            assert_eq!(car.lin, initial.lin);
            assert_eq!(car.ang, initial.ang);
            assert_eq!(car.pos, initial.pos);
            assert!(events.iter().any(|e| matches!(e, PropEvent::Broken { .. })));
            assert!(events.iter().any(|e|matches!(e,PropEvent::Hit{collision,sound_impulse,..} if collision.impulse==0. && *sound_impulse>0. && collision.contact_local.is_some())));
        }
    }
    #[test]
    fn dedicated_prop_response_uses_source_limits_and_traction_gate() {
        let mut car = Body::new(1000., Vec3::ONE, Vec3::ZERO);
        car.lin = Vec3::Z * 10.;
        assert_eq!(
            filter_prop_impulse(Vec3::new(-10000., 1000., -200000.), &car, true),
            Vec3::new(-500., 0., -2000.)
        );
        assert_eq!(
            filter_prop_impulse(-Vec3::Z * 200000., &car, false),
            Vec3::ZERO
        );
        car.lin = Vec3::Z * (85. / MPH);
        assert!(filter_prop_impulse(-Vec3::Z * 200000., &car, true).length() < 0.001);
        car.lin = Vec3::Z * 0.1;
        assert_eq!(
            filter_prop_impulse(-Vec3::Z * 200000., &car, true),
            Vec3::ZERO
        );
    }
    #[test]
    fn no_prop_contact_preserves_other_pending_body_forces() {
        let mut system = PropSystem::new(PropCatalog::default());
        let ground = collision_bp::CollisionWorld::default();
        let mut car = Body::new(1000., Vec3::ONE, Vec3::ZERO);
        car.add_world_force(Vec3::Y * 1000.);
        assert!(system
            .update(0.01, &mut car, Vec3::ONE, Vec3::ZERO, &ground)
            .is_empty());
        car.calculate_new_velocity(1.);
        assert_eq!(car.lin, Vec3::Y);
    }
    #[test]
    fn benchmark_1000_ticks_with_11897_authored_placements() {
        let mut catalog = fixture(Respawn::Ordinary, false);
        let original = catalog.placements[0].clone();
        catalog.placements = (0..11897)
            .map(|i| {
                let mut p = original.clone();
                p.index = i;
                p.matrix[12] = (i % 110) as f32 * 30. - 1600.;
                p.matrix[14] = (i / 110) as f32 * 30. - 1600.;
                p
            })
            .collect();
        let mut system = PropSystem::new(catalog);
        let mut car = Body::new(1000., Vec3::new(1., 0.6, 2.), Vec3::new(15., 1., 15.));
        let ground = collision_bp::CollisionWorld::default();
        let start = std::time::Instant::now();
        for _ in 0..1000 {
            let previous = car.pos;
            system.update(
                1. / 60.,
                &mut car,
                Vec3::new(1., 0.6, 2.),
                previous,
                &ground,
            );
        }
        println!("11897 prop placements,1000 ticks: {:?}", start.elapsed());
        assert!(car.pos.is_finite());
        assert!(system.props.iter().filter(|p| p.loaded).count() < 1000);
    }
    #[test]
    fn streamed_scene_slots_do_not_alias_large_catalog_indices() {
        let mut catalog = fixture(Respawn::Never, false);
        let original = catalog.placements[0].clone();
        catalog.placements = (0..18001)
            .map(|i| {
                let mut p = original.clone();
                p.index = i;
                p.matrix[12] = 100000.;
                p
            })
            .collect();
        catalog.placements[17000].matrix[12] = 0.;
        catalog.placements[18000].matrix[12] = 3.;
        let mut system = PropSystem::new(catalog);
        let mut events = vec![];
        system.stream(Vec3::ZERO, &mut events);
        assert_eq!(system.props[17000].scene_index, Some(0));
        assert_eq!(system.props[18000].scene_index, Some(1));
        system.restore_collected(4, 17000);
        assert!(!system.scene_slots[0]);
        assert!(system.scene_slots[1]);
        system.stream(Vec3::X * 100000., &mut events);
        system.stream(Vec3::X * 100000., &mut events);
        assert_eq!(
            system.props.iter().filter(|p| p.loaded).count(),
            LOADED_BUDGET
        );
        assert_eq!(
            system.scene_slots.iter().filter(|&&used| used).count(),
            LOADED_BUDGET
        );
        assert!(system.props.iter().filter(|p| p.loaded).all(|p| p
            .scene_index
            .is_some_and(|slot| (slot as usize) < LOADED_BUDGET)));
    }
}
