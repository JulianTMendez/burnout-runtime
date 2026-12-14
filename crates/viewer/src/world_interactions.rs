//! Host adapter for authored world interactions. Simulation and profile state
//! stay independent of model residency, camera position and draw distance.
use anyhow::{Context, Result};
use bp_runtime::{
    interactions::{
        InteractionBox, InteractionEvent, InteractionInput, InteractionRegion, Interactions,
        ServiceKind,
    },
    props::{PropEvent, PropSystem},
    World,
};
use glam::Vec3;
use std::{collections::BTreeMap, path::PathBuf};

impl super::DropCar {
    pub(super) fn step_world_interactions(&mut self, world: &mut World) {
        let Some(mut systems) = self.world_interactions.take() else {
            return;
        };
        let dt = 1.0 / super::SIM_HZ as f32;
        let input = InteractionInput {
            previous: self.prev_pos,
            position: self.sim.pos(),
            rotation: self.sim.rot(),
            velocity: self.sim.lin_vel(),
            crashing: self.sim.faithful().is_some_and(|c| c.crash.crashing),
            gear: self.sim.gear() as i32,
            wheels_grounded: self.sim.faithful().map_or(0, |c| {
                c.susp.wheels.iter().filter(|w| w.contact.on_ground).count() as u8
            }),
            showtime: world.mode() == bp_runtime::GameMode::Showtime,
            freeburn: world.mode() == bp_runtime::GameMode::None,
            online: false,
            paused: false,
            invite: false,
            // Current host exposes no car-selection restrictions or base-damage
            // profile. Use its active player's palette and current deformation.
            paint_eligible: !systems.palette.is_empty(),
            base_deformation: self.deform.as_ref().map_or(0., |d| d.max_displacement()),
        };
        let start = world.events().len();
        if let Some(car) = self.sim.faithful_mut() {
            systems.props.all_wheels_have_traction = car
                .susp
                .wheels
                .iter()
                .all(|wheel| wheel.has_traction && !wheel.detached);
            systems.step(
                dt,
                &mut car.body,
                car.half_extent,
                self.prev_pos,
                &self.ground,
                input,
                world,
            );
        } else {
            systems.update_triggers(dt, input, world);
        }
        let impacts = world.events()[start..]
            .iter()
            .filter_map(|e| match &e.event {
                bp_runtime::Event::VehicleCollision(c)
                    if c.category == vehicle_sim::collision_result::CollisionCategory::Prop =>
                {
                    Some(*c)
                }
                _ => None,
            })
            .collect::<Vec<_>>();
        for hit in impacts {
            let outcome = self.apply_vehicle_collision(&hit, 0);
            if self
                .sim
                .faithful()
                .is_some_and(|c| c.crash.crashed_this_frame)
            {
                world.record_crash(
                    bp_runtime::PLAYER,
                    vehicle_sim::takedown::CrashCause::Vehicle(hit.b.unwrap_or(0)),
                    -hit.normal,
                );
            }
            if outcome.became_wrecked {
                world.mark_wrecked(bp_runtime::PLAYER);
            }
        }
        systems.apply_services(self, world);
        self.world_interactions = Some(systems);
    }
}

pub struct WorldInteractions {
    pub props: PropSystem,
    pub interactions: Interactions,
    profile_path: Option<PathBuf>,
    colours: BTreeMap<String, u32>,
    current_colour: u32,
    vehicle: String,
    palette: Vec<bp_vehicle::CarColour>,
    pending_services: Vec<ServiceKind>,
    pub pending_paint: Option<([f32; 4], [f32; 4])>,
}

impl WorldInteractions {
    pub fn load(
        inst: &assets::Install,
        profile_path: Option<PathBuf>,
        initial_colour: u32,
        vehicle: &str,
    ) -> Result<Self> {
        let catalog = bp_world::props::PropCatalog::load(inst)?;
        tracing::info!(
            types = catalog.types.len(),
            placements = catalog.placements.len(),
            unsupported_volumes = catalog.unsupported_volumes,
            "authored prop catalogue"
        );
        for (id, ty) in &catalog.types {
            tracing::debug!(
                id,
                mass = ty.mass,
                lean_mph = ty.lean_threshold,
                move_mph = ty.move_threshold,
                smash_mph = ty.smash_threshold,
                parts = ty.parts.len(),
                "authored prop type"
            );
        }
        let triggers = bp_events::data::triggers::load(inst)?;
        let mut regions = triggers.generic_regions;
        // Retail v39 inserted a category at 1; preserve the source enum inside
        // the interaction port. Other consumers keep their original PC records.
        if triggers.version == 39 {
            regions.retain(|r| r.kind != 1);
            for region in &mut regions {
                if region.kind >= 2 {
                    region.kind -= 1;
                }
            }
        }
        let regions = regions
            .into_iter()
            .map(|r| InteractionRegion {
                id: r.id,
                group_id: r.group_id,
                kind: r.kind,
                region: InteractionBox {
                    centre: r.region.centre,
                    half_extents: r.region.half_extents,
                    rotation: r.region.rotation,
                },
                camera_cut: r.camera_cut,
                camera_type: r.camera_type,
                one_way: r.one_way,
            })
            .collect();
        let mut interactions = Interactions::new(regions);
        for region in interactions.regions() {
            tracing::debug!(id = region.id, group = region.group_id, kind = region.kind, centre = ?region.region.centre, half_extents = ?region.region.half_extents, rotation = ?region.region.rotation, "world interaction volume");
        }
        let profile_path = profile_path.or_else(default_profile_path);
        let mut colours = BTreeMap::new();
        if let Some(path) = &profile_path {
            match std::fs::read_to_string(path) {
                Ok(json) => {
                    let saved: serde_json::Value = serde_json::from_str(&json)
                        .with_context(|| format!("invalid world profile {}", path.display()))?;
                    if let Some(state) = saved.get("interactions") {
                        interactions.from_json(&state.to_string())?;
                        if let Some(value) = saved.get("paint_colours") {
                            colours = serde_json::from_value(value.clone())?;
                        }
                    } else {
                        interactions.from_json(&json)?;
                    }
                }
                Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
                Err(e) => {
                    return Err(e)
                        .with_context(|| format!("reading world profile {}", path.display()))
                }
            }
        } else {
            tracing::warn!(
                "world profile persistence unavailable: supply --world-profile or BP_WORLD_PROFILE"
            );
        }
        let restored_colour = colours.get(vehicle).copied();
        let palette = load_paint_palette(inst).unwrap_or_else(|error| {
            tracing::warn!("paint shop palette unavailable: {error:#}");
            Vec::new()
        });
        let pending_paint = restored_colour
            .and_then(|i| palette.get(i as usize))
            .map(|c| {
                (
                    [c.paint[0], c.paint[1], c.paint[2], 1.],
                    [c.pearl[0], c.pearl[1], c.pearl[2], 1.],
                )
            });
        let mut props = PropSystem::new(catalog);
        for &(zone, instance) in &interactions.profile.prop_hits {
            props.restore_collected(zone, instance);
        }
        tracing::info!("world interactions loaded independently of visibility: {} trigger regions, profile {:?}", interactions.regions().len(), profile_path);
        Ok(Self {
            props,
            interactions,
            profile_path,
            colours,
            current_colour: restored_colour.unwrap_or(initial_colour),
            vehicle: vehicle.into(),
            palette,
            pending_services: Vec::new(),
            pending_paint,
        })
    }

    pub fn step(
        &mut self,
        dt: f32,
        player: &mut vehicle_sim::body::Body,
        half: Vec3,
        previous: Vec3,
        ground: &collision_bp::CollisionWorld,
        mut input: InteractionInput,
        world: &mut World,
    ) {
        self.props.player_crashing = input.crashing;
        self.props.allow_progression = !input.showtime;
        let mut progress_changed = false;
        for event in self.props.update(dt, player, half, previous, ground) {
            if let PropEvent::Hit {
                zone,
                id,
                position,
                collision,
                progression,
                hit_before,
                ..
            } = &event
            {
                if *progression && !*hit_before {
                    if let Some(placement) = self.props.catalog().placements.get(*id as usize) {
                        progress_changed |= self
                            .interactions
                            .profile
                            .prop_hits
                            .insert((*zone, placement.index));
                        self.interactions.on_prop_hit(
                            *zone,
                            placement.index,
                            *position,
                            input.crashing,
                        );
                    }
                }
                // Existing sound/spark consumers need the physical contact evidence.
                // Prop contacts do not enter vehicle-only causal takedown tracking.
                let mut collision = *collision;
                collision.a = bp_runtime::PLAYER.word();
                collision.tick = world.tick();
                world.emit(bp_runtime::Event::VehicleCollision(collision));
            }
            tracing::debug!(?event, "prop event");
            world.emit(bp_runtime::Event::Prop(event));
        }
        input.position = player.pos;
        input.velocity = player.lin;
        self.update_triggers(dt, input, world);
        if progress_changed {
            if let Err(error) = self.save() {
                tracing::error!("saving prop progression: {error:#}");
            }
        }
    }

    pub fn update_triggers(&mut self, dt: f32, input: InteractionInput, world: &mut World) {
        let events = self.interactions.update(dt, input);
        let mut save = false;
        for event in events {
            match event {
                InteractionEvent::Service { kind, .. } => {
                    self.pending_services.push(kind);
                    if kind == ServiceKind::Paint && !self.palette.is_empty() {
                        // DriveThruManager @0x8239BCFC: palette 2, next colour
                        // modulo its authored count. Never generate arbitrary RGB.
                        self.current_colour =
                            self.current_colour.wrapping_add(1) % self.palette.len() as u32;
                        self.colours
                            .insert(self.vehicle.clone(), self.current_colour);
                        let c = self.palette[self.current_colour as usize];
                        self.pending_paint = Some((
                            [c.paint[0], c.paint[1], c.paint[2], 1.],
                            [c.pearl[0], c.pearl[1], c.pearl[2], 1.],
                        ));
                        save = true;
                    }
                }
                InteractionEvent::Collectible { first, zone, .. } => {
                    save |= first || zone.is_some()
                }
                InteractionEvent::Discovered { .. } => save = true,
                _ => {}
            }
            tracing::info!(
                action = event.source_action_id(),
                ?event,
                "world interaction"
            );
            world.emit(bp_runtime::Event::Interaction(event));
        }
        if save {
            if let Err(error) = self.save() {
                tracing::error!("saving world interaction profile: {error:#}");
            }
        }
    }

    pub fn apply_services(&mut self, car: &mut super::DropCar, world: &mut World) {
        for kind in self.pending_services.drain(..) {
            match kind {
                ServiceKind::Gas => {
                    if let Some(meter) = &mut car.meter {
                        meter.on_drive_thru();
                    }
                }
                ServiceKind::Repair => repair_in_place(car, world),
                ServiceKind::Junkyard => tracing::info!(
                    "junkyard car-selection request emitted; host selection menu unavailable"
                ),
                _ => {}
            }
        }
    }

    pub fn reset_transient(&mut self) {
        self.interactions.reset_transient();
        self.pending_services.clear();
    }

    pub fn save(&self) -> Result<()> {
        let Some(path) = &self.profile_path else {
            return Ok(());
        };
        if let Some(parent) = path.parent().filter(|p| !p.as_os_str().is_empty()) {
            std::fs::create_dir_all(parent)?;
        }
        let value = serde_json::json!({"version":1, "interactions": serde_json::from_str::<serde_json::Value>(&self.interactions.to_json()?)?, "paint_colours": self.colours});
        let temporary = path.with_extension("json.tmp");
        std::fs::write(&temporary, serde_json::to_vec_pretty(&value)?)?;
        // Keep the previous complete image if an interrupted write occurs.
        if path.exists() {
            std::fs::copy(path, path.with_extension("json.bak"))?;
        }
        std::fs::rename(&temporary, path)
            .with_context(|| format!("replacing world profile {}", path.display()))?;
        Ok(())
    }
}

fn default_profile_path() -> Option<PathBuf> {
    if let Some(path) = std::env::var_os("BP_WORLD_PROFILE") {
        return Some(path.into());
    }
    if cfg!(target_os = "windows") {
        return std::env::var_os("LOCALAPPDATA")
            .map(|p| PathBuf::from(p).join("BurnoutRuntime/world-profile.json"));
    }
    std::env::var_os("XDG_DATA_HOME")
        .map(PathBuf::from)
        .or_else(|| std::env::var_os("HOME").map(|p| PathBuf::from(p).join(".local/share")))
        .map(|p| p.join("burnout-runtime/world-profile.json"))
}

fn load_paint_palette(inst: &assets::Install) -> Result<Vec<bp_vehicle::CarColour>> {
    let file = inst
        .file_index("VEHICLES/VEHICLELIST.BUNDLE")
        .context("vehicle list missing")?;
    let id = *inst
        .ids_of_type(file, 0x1001e)?
        .first()
        .context("PlayerCarColours missing")?;
    let palettes = bp_vehicle::parse_car_colours(&inst.load(id, Some(file))?.main)
        .context("invalid PlayerCarColours")?;
    let palette = palettes
        .get(2)
        .context("paint shop palette 2 missing")?
        .clone();
    anyhow::ensure!(!palette.is_empty(), "paint shop palette 2 has zero colours");
    Ok(palette)
}

/// Action 97 resets deformation, not the player's transform or velocity. The
/// crash-respawn helper changes both, so services must use a separate adapter.
fn repair_in_place(car: &mut super::DropCar, world: &mut World) {
    let pose = (
        car.sim.pos(),
        car.sim.rot(),
        car.sim.lin_vel(),
        car.sim.ang_vel(),
    );
    car.vehicle_damage.reset();
    if let Some(fx) = &mut car.glass_fx {
        fx.reset();
    }
    let glass_mask = car.glass_damage_mask();
    if let Some(d) = &mut car.deform {
        let skin = (
            d.skin_offsets()
                .into_iter()
                .map(Vec3::from)
                .collect::<Vec<_>>(),
            d.skin_scratch(),
        );
        for (source, body) in d.take_detached_bodies() {
            // the detached-part (50) and detached-wheel (20) pools refuse when full (BrnPhysicalBodyPartPool.cpp:112-115,
            // BrnDetachedWheelManager.cpp:219-222)
            let wheel = matches!(source, bp_deform::parts::DetachedSource::Wheel(_));
            let held_wheels = car.debris.iter().filter(|d| d.wheel).count();
            if !super::road_debris_has_room(car.debris.len() - held_wheels, held_wheels, wheel) {
                continue;
            }
            let (model, file, inverse, skin) = match source {
                bp_deform::parts::DetachedSource::Panel(ip) => {
                    let Some(k) = car.ik_of_mesh.iter().position(|p| *p == Some(ip)) else {
                        continue;
                    };
                    let p = &car.body[k];
                    (
                        p.model,
                        p.file,
                        glam::Mat3::from_mat4(p.matrix).inverse(),
                        Some(car.frozen.get(&ip).unwrap_or(&skin).clone()),
                    )
                }
                bp_deform::parts::DetachedSource::Wheel(_) => {
                    (car.wheel_model, car.wheel_file, glam::Mat3::IDENTITY, None)
                }
            };
            car.debris.push_back(super::RoadDebris {
                body,
                model,
                file,
                inverse,
                skin,
                glass_mask,
                source: None,
                meshes: Vec::new(),
                wheel,
            });
        }
        d.reset();
    }
    car.frozen.clear();
    car.prev_skin = None;
    car.deform_dirty = true;
    world.reset_vehicle(bp_runtime::PLAYER);
    debug_assert_eq!(
        pose,
        (
            car.sim.pos(),
            car.sim.rot(),
            car.sim.lin_vel(),
            car.sim.ang_vel()
        ),
        "body shop must preserve pose and momentum"
    );
    tracing::info!("body shop repaired player in place; road debris retained");
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn installed_world_interactions_profile_roundtrip() {
        let root = std::env::var_os("BP_TEST_INSTALL")
            .map(PathBuf::from)
            .unwrap_or_else(|| PathBuf::from("D:/Games/Burnout Paradise"));
        if !root.join("TRIGGERS.DAT").exists() {
            return;
        }
        let inst = assets::Install::open(&root).expect("retail install");
        let path = std::env::temp_dir().join(format!(
            "burnout-world-interactions-test-{}-{}.json",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        let mut host = WorldInteractions::load(&inst, Some(path.clone()), 0, "VEH_CARBB1GT")
            .expect("authored interactions");
        let count = |kind: u8| {
            host.interactions
                .regions()
                .iter()
                .filter(|r| r.kind == kind)
                .count()
        };
        assert_eq!(count(1), 14, "retail gas regions");
        assert_eq!(count(2), 11, "retail body shops");
        assert_eq!(count(3), 5, "retail paint shops");
        assert_eq!(count(8), 400, "retail smash regions");
        assert_eq!(count(12), 120, "retail billboard regions");
        let saved = host
            .props
            .catalog()
            .placements
            .iter()
            .find(|p| p.respawn == bp_world::props::Respawn::Never && p.model.is_some())
            .map(|p| (p.zone, p.index))
            .expect("authored persistent collectible prop");
        host.interactions.profile.prop_hits.insert(saved);
        host.interactions
            .profile
            .collected
            .entry(bp_runtime::interactions::CollectibleKind::Smash)
            .or_default()
            .insert(42);
        host.save().unwrap();
        host.save().expect("replace existing image");
        let mut reloaded =
            WorldInteractions::load(&inst, Some(path.clone()), 0, "VEH_CARBB1GT").unwrap();
        assert!(reloaded.interactions.profile.prop_hits.contains(&saved));
        assert!(reloaded.interactions.profile.collected
            [&bp_runtime::interactions::CollectibleKind::Smash]
            .contains(&42));
        let placement = reloaded
            .props
            .catalog()
            .placements
            .iter()
            .position(|p| (p.zone, p.index) == saved)
            .unwrap();
        let m = reloaded.props.catalog().placements[placement].matrix;
        let pos = Vec3::new(m[12], m[13] + 20., m[14]);
        let mut player = vehicle_sim::body::Body::new(1500., Vec3::ONE, pos);
        reloaded.props.update(
            1. / 60.,
            &mut player,
            Vec3::ONE,
            pos,
            &collision_bp::CollisionWorld::default(),
        );
        assert!(!reloaded.props.draws().iter().any(|p| p.id==placement as u32),"never-respawn collectible must stay absent when its authored zone activates after reload");
        let draws = reloaded.props.draws();
        assert!(!draws.is_empty());
        let mut checked_nonzero_com = 0;
        for draw in draws.iter().filter(|d| d.part.is_none()) {
            let p = &reloaded.props.catalog().placements[draw.id as usize];
            let ty = &reloaded.props.catalog().types[&p.type_id];
            // InitialiseFromData transforms COM through the authored placement;
            // GenerateDispatchLists submits this entity transform directly.
            let expected =
                glam::Mat4::from_cols_array(&p.matrix).transform_point3(Vec3::from_array(ty.com));
            let actual = Vec3::new(draw.matrix[12], draw.matrix[13], draw.matrix[14]);
            assert!(
                actual.distance(expected) < 0.002,
                "prop type{} zone{} draw frame shifted: {actual:?} vs {expected:?}",
                p.type_id,
                p.zone
            );
            checked_nonzero_com += usize::from(Vec3::from_array(ty.com).length_squared() > 0.01);
        }
        assert!(
            checked_nonzero_com > 0,
            "installed fixture must exercise authored COM offsets"
        );
        std::fs::remove_file(&path).unwrap();
        let _ = std::fs::remove_file(path.with_extension("json.bak"));
    }
}
