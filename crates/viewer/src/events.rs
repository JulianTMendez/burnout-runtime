//! Host integration of the event framework (`bp_events`): the viewer maps its simulation into a
//! [`bp_events::Frame`] every fixed tick and applies the returned [`bp_events::Output`]. Gameplay
//! rules stay in `bp_events`; this module only translates.
//!
//! - Frame in: the faithful car's body (pose, motion, crash latch, wheels, boost bar), the event's
//!   rivals from [`traffic::Preview::opponent_snapshots`], this tick's `bp_runtime` events, and the
//!   buttons ([`EventHost::key_pressed`] / [`map_input`]).
//! - Requests out: [`HostSim`] (implemented for the real car + runtime + traffic by [`RealSim`],
//!   and by a recorder in the tests). The match over `Request` is exhaustive on purpose: a new
//!   variant breaks the build here until it is handled.
//! - Notices out: logged at info with the tick, turned into HUD banners ([`EventHost::append_hud`])
//!   and audio cues ([`EventHost::take_cues`]).
//!
//! Controls (keyboard; touch in brackets):
//! - start event: Gas + Brake held while stopped in a start box (retail gesture) [Gas + Brake], or Enter
//! - accept / continue: Enter or Space
//! - cancel / abort: Backspace
//! - restart: R
//! - Showtime: T (retail: both bumpers)
use super::{traffic, DropCar, SIM_HZ};
use crate::hud::logic;
use crate::hud::{self, Align};
use bp_events::catalog::{
    BoxRegion, Catalog, Checkpoint, Destination, EventDef, EventMode, EventStart, GridSlot,
    Landmark, Personality,
};
use bp_events::io::{CameraHint, FailReason, OpponentSpawn};
use bp_events::{
    CarSnapshot, Controls, EventManager, Frame, ModeKind, Notice, Output, Phase, Request,
};
use bp_runtime::TickEvent;
use glam::{Quat, Vec3};
use renderer::hud::{HudQuad, HudShape};
use std::collections::HashSet;
use std::sync::Arc;
use winit::keyboard::KeyCode;

/// Seconds a HUD banner (GO, checkpoint, takedown, failure ...) stays up.
const BANNER_SECONDS: f32 = 2.0;

/// The 64-bit CgsID of a vehicle graphics file (`VEH_CARBB1GT_GR.BIN` -> id of `CARBB1GT`): the
/// inverse of `bp_vehicle::decode_id` (base 40, digits 4..=11 hold the name, first character in the
/// highest digit). Burning Routes compare it to `RaceEventData::mSpecialEventCarId`.
pub fn vehicle_cgs_id(file: &str) -> u64 {
    let upper = file.to_ascii_uppercase();
    let stem = upper.strip_prefix("VEH_").unwrap_or(&upper);
    let stem = stem
        .split('_')
        .next()
        .unwrap_or(stem)
        .trim_end_matches(".BIN");
    let mut v = 0u64;
    for k in 0..8 {
        let d = match stem.as_bytes().get(k) {
            Some(c @ b'0'..=b'9') => (c - b'0' + 3) as u64,
            Some(c @ b'A'..=b'Z') => (c - b'A' + 13) as u64,
            _ => 0,
        };
        v += d * 40u64.pow(11 - k as u32);
    }
    v
}

/// One-shot buttons pressed since the last tick.
#[derive(Debug, Clone, Copy, Default)]
struct Pulses {
    start: bool,
    accept: bool,
    cancel: bool,
    restart: bool,
    showtime: bool,
}

/// Presentation cues for the audio module.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Cue {
    Countdown(u8),
    Go,
    Checkpoint,
    Finished {
        won: bool,
    },
    Failed,
    /// The event is starting: its countdown begins with the start sting (`Audio::on_event_start`).
    Start(ModeKind),
}

/// What the host must do for the event layer. One method per [`Request`] that touches the
/// simulation (camera hints are presentation and stay in [`EventHost`]).
pub trait HostSim {
    fn place_player(&mut self, position: Vec3, forward: Vec3);
    fn freeze_controls(&mut self, frozen: bool);
    fn spawn_opponents(&mut self, spawns: &[OpponentSpawn]) -> usize;
    fn remove_opponents(&mut self);
    fn opponent_destination(&mut self, position: Vec3);
    fn traffic_density(&mut self, density: f32);
    fn boost_fraction(&mut self, fraction: f32);
    fn runtime_mode(&mut self, mode: bp_runtime::GameMode);
    fn enter_showtime(&mut self);
    /// World-space impulse (N*s) through the centre of mass, applied on the next physics step.
    fn player_impulse(&mut self, impulse: Vec3);
    /// `AddLocalImpulse(impulse, impulse space, position, position space)`; `true` = world space.
    fn player_impulse_at(
        &mut self,
        impulse: Vec3,
        impulse_world: bool,
        position: Vec3,
        position_world: bool,
    );
    /// World-space force (N) for the next physics step only.
    fn player_force(&mut self, force: Vec3);
    /// World-space angular impulse (N*m*s).
    fn player_angular_impulse(&mut self, impulse: Vec3);
    fn set_player_velocity(&mut self, linear: Vec3, angular: Vec3);
    /// The player's physics mass (kg) and body half extent (`mHalfExtent`), for air rams.
    fn player_mass_and_half_extent(&self) -> Option<(f32, Vec3)>;
    fn exit_showtime(&mut self);
    fn reset_player(&mut self);
    /// Race AI route: rivals aim for the waypoints in turn.
    fn opponent_route(&mut self, waypoints: &[Vec3]);
    /// The route finder's rules for the rivals: blocked AI sections per checkpoint, A* heuristic.
    fn opponent_route_rules(&mut self, _block_sections: &[Vec<u32>], _astar_type: u8) {}
    /// Race rubber band setup (rival catch-up curves). No-op for hosts without race AI.
    fn race_balance(&mut self, _setup: bp_events::balance::RaceBalanceSetup) {}
    /// Road Rage: whether a rival may drive at the player now.
    fn opponent_allowed(&mut self, entity: bp_runtime::EntityId, allowed: bool);
    /// Road Rage rival aggression 0..=1. No-op by default: the host's rivals have no attack AI.
    fn opponent_madness(&mut self, _entity: bp_runtime::EntityId, _madness: f32) {}
    /// Showtime traffic spawn rules: Some((density scale, big-vehicle percent, top-up scale)) or None.
    fn showtime_traffic(&mut self, rules: Option<(f32, i32, f32)>);
    /// Every tick while in Showtime: keep the car in its crash state (the crash clock must not
    /// reset it onto the road).
    fn hold_crash(&mut self) {}
    /// `GameModeParams::muFlags` of the running mode: the takedown manager reads its takedown bits.
    fn mode_flags(&mut self, _flags: u64) {}
}

/// `VehiclePhysics::KU_MAX_AIR_RAMS` (VehiclePhysics.h:229).
const MAX_AIR_RAMS: usize = 4;
/// `KF_AIR_RAM_SCALE` (AddAirRam @0x825FE118 inline literal 50.0).
const AIR_RAM_SCALE: f32 = 50.0;
/// `flt_82F2A430` = 0x3C23D70B: below this |impulse|^2 a ram is spent (UpdateAirRam @0x825FC8D8).
const AIR_RAM_ALIVE_EPSILON_SQ: f32 = f32::from_bits(0x3C23_D70B);

/// One `VehiclePhysics::AirRamEffect`.
#[derive(Debug, Clone, Copy, PartialEq)]
struct AirRam {
    impulse: Vec3,
    /// The impulse is world space (`meImpulseSpace`); else body space.
    world: bool,
    /// Body-space application point.
    position: Vec3,
    decay: f32,
    timer: f32,
}

impl AirRam {
    /// `VehiclePhysics::AddAirRam` @0x825FE118: direction by flags (bit0 custom world, bit2 custom
    /// body, else body axes 0x8 +Y / 0x10 +X / 0x20 +Z normalised), magnitude
    /// `mass * factor * 50`, position custom (0x100) or from the half extent (0x200 +z, 0x400 -z,
    /// 0x800 -x, 0x1000 +x). The timer is 0 (the request carries none), so it fires on the next
    /// update. None when the flags name no direction (the retail assert).
    fn new(
        flags: u32,
        factor: f32,
        decay: f32,
        custom_impulse: Vec3,
        custom_position: Vec3,
        mass: f32,
        half: Vec3,
    ) -> Option<Self> {
        let (dir, world) = if flags & 0x1 != 0 {
            (custom_impulse, true)
        } else if flags & 0x4 != 0 {
            (custom_impulse, false)
        } else {
            let mut d = Vec3::ZERO;
            if flags & 0x8 != 0 {
                d.y += 1.0;
            }
            if flags & 0x10 != 0 {
                d.x += 1.0;
            }
            if flags & 0x20 != 0 {
                d.z += 1.0;
            }
            if d == Vec3::ZERO {
                return None;
            }
            (d / d.length(), false)
        };
        let mut position = Vec3::ZERO;
        if flags & 0x100 != 0 {
            position = custom_position;
        } else {
            if flags & 0x200 != 0 {
                position.z = half.z;
            } else if flags & 0x400 != 0 {
                position.z = -half.z;
            }
            if flags & 0x800 != 0 {
                position.x = -half.x;
            } else if flags & 0x1000 != 0 {
                position.x = half.x;
            }
        }
        Some(Self {
            impulse: dir * (mass * factor * AIR_RAM_SCALE),
            world,
            position,
            decay,
            timer: 0.0,
        })
    }
}

/// The AddAirRam slot choice: the first free slot, else the one with the smallest |impulse|^2.
fn add_air_ram(slots: &mut [Option<AirRam>; MAX_AIR_RAMS], ram: AirRam) {
    let slot = slots.iter().position(Option::is_none).unwrap_or_else(|| {
        (0..MAX_AIR_RAMS)
            .min_by(|&a, &b| {
                slots[a]
                    .map_or(0.0, |r| r.impulse.length_squared())
                    .total_cmp(&slots[b].map_or(0.0, |r| r.impulse.length_squared()))
            })
            .unwrap()
    });
    slots[slot] = Some(ram);
}

/// `VehiclePhysics::UpdateAirRam` @0x825FC8D8: tick each ram; a due ram fires
/// `AddLocalImpulse(impulse, its space, position, BODY)` and decays by `1 - decay`, or is released
/// once its |impulse|^2 is at or below the alive epsilon.
fn update_air_rams(slots: &mut [Option<AirRam>; MAX_AIR_RAMS], dt: f32, sim: &mut dyn HostSim) {
    for slot in slots.iter_mut() {
        let Some(ram) = slot else { continue };
        ram.timer -= dt;
        if ram.timer > 0.0 {
            continue;
        }
        if ram.impulse.length_squared() > AIR_RAM_ALIVE_EPSILON_SQ {
            sim.player_impulse_at(ram.impulse, ram.world, ram.position, false);
            ram.impulse *= 1.0 - ram.decay;
        } else {
            *slot = None;
        }
    }
}

/// The event manager plus everything the viewer keeps for it.
pub struct EventHost {
    pub manager: EventManager,
    /// Held buttons, refreshed every rendered frame by [`map_input`] (or a test driver).
    held: Controls,
    pulses: Pulses,
    /// `FreezeControls`: the player's driving input is replaced by [`FROZEN_INPUT`].
    frozen: bool,
    showtime: bool,
    player_vehicle: u64,
    /// `--event <junction>`: started on the first tick.
    pending_start: Option<u32>,
    camera: CameraHint,
    /// The race-start cam: asked for by the intro hint, running until its take ends.
    intro_pending: Option<i32>,
    intro_running: bool,
    intro_countdown: bool,
    /// The intro mode id (`GameState::meEventType`) of the event that is starting.
    intro_mode: i32,
    /// The start box the player is in and its mode (free drive prompt).
    prompt: Option<(u32, EventMode)>,
    banner: Option<(String, u64, [f32; 4])>,
    /// A Showtime bounce off a car happened since the effects last asked.
    bounce: bool,
    cues: Vec<Cue>,
    last_tick: u64,
    /// The last turn the race guidance reported (to log changes only).
    last_guided_turn: Option<Option<bp_traffic::route::Turn>>,
    /// The signal the guidance last showed and the tick it started.
    guide_shown: (crate::lights::Indicator, u64),
    /// `VehiclePhysics::mAirRamEffect[KU_MAX_AIR_RAMS]` for the player (`PlayerAirRam`).
    air_rams: [Option<AirRam>; MAX_AIR_RAMS],
    /// `QueryTrafficType` indices to answer at the start of the next tick.
    traffic_queries: Vec<u16>,
    /// The race route's gate positions (`OpponentRoute`), for turn-signal guidance.
    route: Vec<Vec3>,
    /// The player's position at the last tick: the race panel's distance to the next gate.
    player_pos: Vec3,
    /// The signal is currently driven by race guidance.
    guided: bool,
    /// The running event's `GameModeFlags` (KU_FLAG_*), kept for diagnostics.
    pub mode_flags: u64,
    /// Notices seen (diagnostics / smoke test).
    pub notices: u64,
    pub requests: u64,
}

/// The driving input while the event holds the car (countdown, results).
pub const FROZEN_INPUT: vehicle_sim::any_car::DriverInput = vehicle_sim::any_car::DriverInput {
    throttle: 0.0,
    brake: 1.0,
    steer: 0.0,
    handbrake: true,
    boost: false,
};

impl EventHost {
    pub fn new(catalog: Arc<Catalog>, vehicle_file: &str) -> Self {
        Self {
            manager: EventManager::new(catalog),
            held: Controls::default(),
            pulses: Pulses::default(),
            frozen: false,
            showtime: false,
            player_vehicle: vehicle_cgs_id(vehicle_file),
            pending_start: None,
            camera: CameraHint::Chase,
            intro_pending: None,
            intro_running: false,
            intro_countdown: false,
            intro_mode: 0,
            prompt: None,
            banner: None,
            bounce: false,
            cues: Vec::new(),
            last_tick: 0,
            last_guided_turn: None,
            guide_shown: (crate::lights::Indicator::Off, 0),
            air_rams: [None; MAX_AIR_RAMS],
            traffic_queries: Vec::new(),
            route: Vec::new(),
            player_pos: Vec3::ZERO,
            guided: false,
            mode_flags: 0,
            notices: 0,
            requests: 0,
        }
    }

    /// Load the catalog from the install (errors are logged, an empty catalog still works).
    pub fn load(inst: &assets::Install, vehicle_file: &str) -> Self {
        let catalog = load_catalog_logged(inst);
        Self::new(Arc::new(catalog), vehicle_file)
    }

    /// `--event <junction>`: start that event on the next tick.
    pub fn start_on_next_tick(&mut self, junction_id: u32) {
        self.pending_start = Some(junction_id);
    }
    pub fn frozen(&self) -> bool {
        self.frozen
    }
    #[allow(dead_code)]
    pub fn camera_hint(&self) -> CameraHint {
        self.camera
    }
    /// The running event's mode, if one is on.
    pub fn mode_kind(&self) -> Option<ModeKind> {
        self.manager.hud().mode
    }
    pub fn take_cues(&mut self) -> Vec<Cue> {
        std::mem::take(&mut self.cues)
    }

    /// Whether a Showtime bounce off a car happened since the last call.
    pub fn take_showtime_bounce(&mut self) -> bool {
        std::mem::take(&mut self.bounce)
    }

    /// A key went down (not a repeat). Returns true if the event layer used it.
    pub fn key_pressed(&mut self, key: KeyCode) -> bool {
        let p = &mut self.pulses;
        match key {
            KeyCode::Enter | KeyCode::NumpadEnter => {
                p.start = true;
                p.accept = true;
            }
            KeyCode::Space => p.accept = true,
            KeyCode::Backspace => p.cancel = true,
            KeyCode::KeyR => p.restart = true,
            KeyCode::KeyT => p.showtime = true,
            _ => return false,
        }
        true
    }

    /// Held driving buttons (0..1 pedals, -1..1 steer). Gas + brake together is the retail
    /// event-start gesture.
    pub fn set_held(
        &mut self,
        accelerate: f32,
        brake: f32,
        steer: f32,
        boost: bool,
        handbrake: bool,
    ) {
        self.held = Controls {
            accelerate,
            brake,
            steer,
            boost,
            handbrake,
            start_event: accelerate > 0.5 && brake > 0.5,
            ..Controls::default()
        };
    }

    fn controls(&self) -> Controls {
        let mut c = self.held;
        c.start_event |= self.pulses.start;
        c.accept |= self.pulses.accept;
        c.cancel |= self.pulses.cancel;
        c.restart |= self.pulses.restart;
        c.showtime |= self.pulses.showtime;
        c
    }

    /// One fixed tick of the event layer: build the frame, run the manager, apply its output.
    /// Returns the output (tests and the smoke run inspect it).
    #[allow(clippy::too_many_arguments)]
    pub fn update(
        &mut self,
        tick: u64,
        dt: f32,
        player: CarSnapshot,
        opponents: &[CarSnapshot],
        events: &[TickEvent],
        sim: &mut dyn HostSim,
    ) -> Output {
        self.last_tick = tick;
        self.player_pos = player.position;
        let frame = Frame {
            tick,
            dt,
            player,
            player_vehicle: self.player_vehicle,
            opponents,
            events,
            controls: self.controls(),
        };
        let mut out = Output::default();
        if let Some(id) = self.pending_start.take() {
            match self.manager.start_event(id, &frame, &mut out) {
                Ok(()) => {
                    tracing::info!("event tick {tick}: started event at junction {id} (--event)")
                }
                Err(e) => tracing::warn!("event tick {tick}: could not start event {id}: {e}"),
            }
        }
        out.append(self.manager.update(&frame));
        self.pulses = Pulses::default();
        for r in &out.requests {
            self.apply(r, sim);
        }
        if self.showtime {
            sim.hold_crash();
        }
        update_air_rams(&mut self.air_rams, dt, sim);
        for n in &out.notices {
            self.on_notice(n, tick);
        }
        for event in events {
            use bp_runtime::interactions::{InteractionEvent, ServiceKind};
            let bp_runtime::Event::Interaction(interaction) = &event.event else {
                continue;
            };
            let text = match interaction {
                InteractionEvent::Collectible {
                    kind,
                    first: true,
                    count,
                    total,
                    ..
                } => Some(format!("{kind:?} {count}/{total}")),
                InteractionEvent::Discovered {
                    kind, count, total, ..
                } => Some(format!("{kind:?} DISCOVERED {count}/{total}")),
                InteractionEvent::Service { kind, .. } => Some(
                    match kind {
                        ServiceKind::Gas => "BOOST REFILLED",
                        ServiceKind::Repair => "CAR REPAIRED",
                        ServiceKind::Paint => "NEW PAINT",
                        ServiceKind::Junkyard => "JUNKYARD",
                        ServiceKind::CarPark => "CAR PARK",
                    }
                    .to_owned(),
                ),
                InteractionEvent::CannotPaint { .. } => {
                    Some("THIS CAR CANNOT BE PAINTED".to_owned())
                }
                InteractionEvent::MustRepair { .. } => Some("REPAIR YOUR CAR FIRST".to_owned()),
                _ => None,
            };
            if let Some(text) = text {
                self.banner(text, [1.0, 0.7, 0.15, 1.0]);
            }
        }
        out
    }

    fn apply(&mut self, request: &Request, sim: &mut dyn HostSim) {
        self.requests += 1;
        tracing::debug!("event request: {request:?}");
        match request {
            Request::PlacePlayer { position, forward } => sim.place_player(*position, *forward),
            Request::SpawnOpponents(spawns) => {
                let n = sim.spawn_opponents(spawns);
                tracing::info!(
                    "event: {n} of {} opponents placed on the grid",
                    spawns.len()
                );
            }
            Request::RemoveOpponents => sim.remove_opponents(),
            Request::OpponentDestination { position } => sim.opponent_destination(*position),
            Request::FreezeControls(frozen) => {
                self.frozen = *frozen;
                sim.freeze_controls(*frozen);
            }
            Request::SetTrafficDensity(d) => sim.traffic_density(*d),
            Request::SetBoostFraction(f) => sim.boost_fraction(*f),
            Request::SetRuntimeMode(m) => sim.runtime_mode(*m),
            Request::EnterShowtime => {
                self.showtime = true;
                sim.enter_showtime();
            }
            Request::ApplyPlayerImpulse { impulse } => sim.player_impulse(*impulse),
            Request::ExitShowtime => {
                self.showtime = false;
                self.air_rams = [None; MAX_AIR_RAMS];
                sim.exit_showtime();
            }
            Request::ResetPlayer => {
                self.air_rams = [None; MAX_AIR_RAMS];
                sim.reset_player();
            }
            Request::OpponentAllowed { entity, allowed } => sim.opponent_allowed(*entity, *allowed),
            Request::OpponentMadness { entity, madness } => sim.opponent_madness(*entity, *madness),
            Request::GameModeFlags(flags) => {
                // AI / world rules (rival wrap-around, reset behind the player, persistent damage
                // ...): the host has no race AI or rule switches yet, so they are recorded only.
                self.mode_flags = *flags;
                sim.mode_flags(*flags);
                tracing::info!("event: game mode flags {flags:#x} (takedown bits applied; AI and world rules not acted on by this host)");
            }
            Request::OpponentRoute {
                waypoints,
                block_sections,
                astar_type,
            } => {
                // block_sections / astar_type steer the retail A* route finder; the host's rivals
                // follow traffic lanes, so only the waypoint order is used (see traffic::steer_toward).
                tracing::info!("event: opponent route of {} waypoints (A* type {astar_type}, {} blocked legs ignored)", waypoints.len(), block_sections.iter().filter(|b| !b.is_empty()).count());
                self.route = waypoints.clone();
                sim.opponent_route(waypoints);
                sim.opponent_route_rules(block_sections, *astar_type);
            }
            Request::RaceBalance(setup) => {
                tracing::info!(
                    "event: race balancing for {} rivals (rubber band on)",
                    setup.graphs.len()
                );
                sim.race_balance(setup.clone());
            }
            Request::QueryTrafficType { traffic_index } => {
                self.traffic_queries.push(*traffic_index)
            }
            Request::PlayerAirRam {
                flags,
                factor,
                decay,
                impulse,
                position,
            } => match sim.player_mass_and_half_extent() {
                Some((mass, half)) => {
                    match AirRam::new(*flags, *factor, *decay, *impulse, *position, mass, half) {
                        Some(ram) => add_air_ram(&mut self.air_rams, ram),
                        None => tracing::warn!(
                            "event: air ram flags {flags:#x} name no direction; ignored"
                        ),
                    }
                }
                None => tracing::warn!("event: air ram needs the faithful car physics"),
            },
            Request::ApplyPlayerForce { force } => sim.player_force(*force),
            Request::ApplyPlayerImpulseAt { impulse, at } => {
                sim.player_impulse_at(*impulse, true, *at, true)
            }
            Request::ApplyPlayerAngularImpulse { impulse } => sim.player_angular_impulse(*impulse),
            Request::SetPlayerVelocity { linear, angular } => {
                sim.set_player_velocity(*linear, *angular)
            }
            Request::ShowtimeTraffic {
                active,
                density_scale,
                big_vehicle_percent,
                top_up_scale,
            } => sim.showtime_traffic(active.then_some((
                *density_scale,
                *big_vehicle_percent,
                *top_up_scale,
            ))),
            // The viewer has the chase camera and the crash replay only: race-intro, showtime and
            // results cameras have no bp_camera counterpart yet, so a hint is remembered (HUD /
            // future camera work) and the chase camera stays in charge.
            Request::Camera(hint) => {
                match hint {
                    CameraHint::RaceIntro => {
                        self.intro_pending = Some(self.intro_mode);
                        self.intro_countdown = false;
                    }
                    // the countdown phase asks for the chase camera: the intro take is let go (see bp_camera::intro)
                    CameraHint::Chase if self.intro_pending.is_some() || self.intro_running => {
                        self.intro_countdown = true
                    }
                    CameraHint::Results => {
                        self.intro_pending = None;
                        self.intro_running = false;
                    }
                    _ => {}
                }
                self.camera = *hint;
            }
        }
    }

    fn banner(&mut self, text: impl Into<String>, colour: [f32; 4]) {
        self.banner = Some((text.into(), self.last_tick, colour));
    }

    fn on_notice(&mut self, notice: &Notice, tick: u64) {
        self.notices += 1;
        tracing::info!("event tick {tick}: {notice:?}");
        const WHITE: [f32; 4] = [1.0, 1.0, 1.0, 1.0];
        const GOLD: [f32; 4] = [1.0, 0.7, 0.15, 1.0];
        const RED: [f32; 4] = [1.0, 0.25, 0.2, 1.0];
        const GREEN: [f32; 4] = [0.4, 1.0, 0.4, 1.0];
        match notice {
            Notice::EventAvailable { junction_id, mode } => {
                self.prompt = Some((*junction_id, *mode))
            }
            Notice::EventUnavailable => self.prompt = None,
            Notice::EventRequiresCar { car, .. } => {
                self.banner(format!("NEEDS THE {}", bp_vehicle::decode_id(*car)), RED)
            }
            Notice::EventStarting { mode, .. } => {
                self.prompt = None;
                self.cues.push(Cue::Start(*mode));
                self.intro_mode = intro_mode_id(*mode);
                self.banner(mode_name(*mode), GOLD);
            }
            Notice::Countdown(d) => self.cues.push(Cue::Countdown(*d)),
            Notice::Go => {
                self.cues.push(Cue::Go);
                self.banner("GO!", GREEN);
            }
            Notice::CheckpointPassed { index, total } => {
                self.cues.push(Cue::Checkpoint);
                self.banner(format!("CHECKPOINT {}/{}", index + 1, total), WHITE);
            }
            Notice::PositionChanged { position, racers } => {
                self.banner(format!("POSITION {position}/{racers}"), WHITE)
            }
            Notice::TimeExtended { seconds } => self.banner(format!("+{seconds:.1} S"), GREEN),
            Notice::Takedown { count, target } => {
                self.banner(format!("TAKEDOWN {count}/{target}"), GOLD)
            }
            Notice::PlayerWrecked { count } => self.banner(format!("WRECKED ({count})"), RED),
            Notice::StuntScored {
                kind,
                points,
                multiplier,
            } => self.banner(format!("{kind:?} +{points} X{multiplier}"), GOLD),
            Notice::ComboEnded { points, banked } => self.banner(
                if *banked {
                    format!("BANKED {points}")
                } else {
                    format!("COMBO LOST {points}")
                },
                if *banked { GREEN } else { RED },
            ),
            Notice::Finished(r) => {
                let won = r.won();
                self.cues.push(Cue::Finished { won });
                self.banner(
                    if won { "EVENT WON" } else { "EVENT OVER" },
                    if won { GREEN } else { RED },
                );
            }
            Notice::Failed(reason) => {
                self.cues.push(Cue::Failed);
                self.banner(format!("FAILED: {}", fail_text(*reason)), RED);
            }
            Notice::ReturnedToFreeDrive => {
                self.route.clear();
                self.showtime = false;
                self.air_rams = [None; MAX_AIR_RAMS];
                self.banner = None;
            }
            Notice::RoadEntered { road } => self.banner(format!("ROAD {road}"), WHITE),
            Notice::RoadTimeRecord {
                road,
                seconds,
                previous,
            } => self.banner(
                match previous {
                    Some(p) => format!("ROAD {road} TIME RECORD {seconds:.2} S (WAS {p:.2})"),
                    None => format!("ROAD {road} TIME RECORD {seconds:.2} S"),
                },
                GOLD,
            ),
            Notice::RoadShowtimeRecord {
                road,
                score,
                previous,
            } => self.banner(
                match previous {
                    Some(p) => format!("ROAD {road} SHOWTIME RECORD {score} (WAS {p})"),
                    None => format!("ROAD {road} SHOWTIME RECORD {score}"),
                },
                GOLD,
            ),
            Notice::ShowtimeStarted => self.banner("SHOWTIME", GOLD),
            Notice::ShowtimeScore { .. } => {}
            Notice::ShowtimeBounce => self.bounce = true,
            Notice::ShowtimeEnded { score } => self.banner(format!("SHOWTIME {score}"), GOLD),
            #[allow(unreachable_patterns)]
            other => tracing::debug!("event: notice without HUD presentation: {other:?}"),
        }
    }

    /// The event HUD as flat quads in screen proportions (drawn with the boost bar).
    /// The sat-nav destination: the gate the car heads for next, in world space (None outside a checkpointed event).
    pub fn sat_nav_destination(&self) -> Option<Vec3> {
        let (c, _) = self.manager.hud().mode_hud.checkpoint?;
        self.route.get(c as usize).copied()
    }

    /// Sleek frosted-glass event HUD (start prompt, countdown, top-right event telemetry, results & banners).
    pub fn append_hud_shapes(&self, out: &mut Vec<HudShape>, aspect: f32, touch_mode: bool) {
        let hud = self.manager.hud();
        let tick = self.last_tick;
        let a = aspect.max(0.5);
        const WHITE: [f32; 4] = [0.96, 0.98, 1.0, 1.0];
        const GOLD: [f32; 4] = [1.0, 0.78, 0.24, 1.0];
        let phase = hud.phase.unwrap_or(Phase::FreeDrive);

        // Start box prompt (positioned cleanly above the bottom-center speedometer cluster)
        if phase == Phase::FreeDrive {
            let available = hud.available.or(self.prompt.map(|p| p.0));
            if let Some(id) = available {
                let mode = self
                    .manager
                    .catalog()
                    .event_for_junction(id)
                    .map(|e| e.mode)
                    .or(self.prompt.map(|p| p.1));
                let name = mode.map_or("EVENT".to_string(), |m| mode_name(ModeKind::for_event(m)));
                let title = format!("EVENT: {name}");
                let sub = if touch_mode {
                    "HOLD GAS + BRAKE TO START"
                } else {
                    "HOLD GAS + BRAKE (OR ENTER) TO START"
                };
                let w = hud::shapes_text_width(&title, 0.025, a)
                    .max(hud::shapes_text_width(sub, 0.017, a))
                    + 0.060 / a;
                let x0 = 0.5 - w * 0.5;
                let x1 = 0.5 + w * 0.5;
                let y0 = 0.655;
                let y1 = 0.742;
                out.push(HudShape::RoundedRect {
                    x0,
                    y0,
                    x1,
                    y1,
                    radius: 0.020,
                    aspect: a,
                    top: [0.05, 0.08, 0.13, 0.80],
                    bottom: [0.02, 0.03, 0.06, 0.90],
                });
                out.push(HudShape::RoundedStroke {
                    x0,
                    y0,
                    x1,
                    y1,
                    radius: 0.020,
                    thickness: 0.0036,
                    aspect: a,
                    top: [1.0, 0.78, 0.24, 0.75],
                    bottom: [1.0, 0.65, 0.14, 0.35],
                });
                hud::append_shapes_text(out, &title, 0.5, y0 + 0.016, 0.025, a, GOLD, Align::Centre, true);
                hud::append_shapes_text(
                    out,
                    sub,
                    0.5,
                    y0 + 0.052,
                    0.017,
                    a,
                    [0.86, 0.92, 0.98, 0.92],
                    Align::Centre,
                    false,
                );
            }
        }

        // Countdown digits
        if let Some(d) = hud.countdown {
            let cy = 0.35;
            out.push(HudShape::Circle {
                cx: 0.5,
                cy,
                r: 0.095,
                inner_r: 0.0,
                aspect: a,
                top: [0.05, 0.08, 0.14, 0.82],
                bottom: [0.02, 0.03, 0.06, 0.90],
            });
            out.push(HudShape::Circle {
                cx: 0.5,
                cy,
                r: 0.095,
                inner_r: 0.089,
                aspect: a,
                top: [1.0, 0.78, 0.24, 0.92],
                bottom: [1.0, 0.52, 0.14, 0.72],
            });
            hud::append_vector_digits(
                out,
                &d.to_string(),
                0.5,
                cy - 0.048,
                0.096,
                a,
                WHITE,
                Align::Centre,
            );
        }

        // Running event telemetry card (top right, neatly left of Camera/Speedbreaker touch controls)
        if matches!(
            phase,
            Phase::Intro | Phase::Countdown | Phase::InProgress | Phase::Outro
        ) {
            let mut lines: Vec<String> = Vec::new();
            if let Some(m) = hud.mode {
                lines.push(mode_name(m));
            }
            match hud.time_left {
                Some(t) => lines.push(format!("TIME LEFT {}", clock(t))),
                None => lines.push(format!("TIME {}", clock(hud.elapsed))),
            }
            let m = &hud.mode_hud;
            if let Some((p, n)) = m.position {
                lines.push(format!("POS {p}/{n}"));
            }
            if let Some((c, n)) = m.checkpoint {
                lines.push(format!("CP {c}/{n}"));
            }
            let mut next: Option<(f32, bool)> = None;
            if hud.mode == Some(ModeKind::Race) {
                if let Some(gate) = m.checkpoint.and_then(|(c, _)| self.route.get(c as usize)) {
                    let d = logic::distance_to_next_checkpoint(self.player_pos, *gate);
                    lines.push(format!(
                        "NEXT {}",
                        logic::large_distance_text(d, logic::METRIC_UNITS)
                    ));
                    next = Some((d, logic::is_near_finish(d, logic::METRIC_UNITS)));
                }
            }
            match (m.score, m.target_score) {
                (Some(s), Some(t)) => lines.push(format!("SCORE {s}/{t}")),
                (Some(s), None) => lines.push(format!("SCORE {s}")),
                (None, Some(t)) => lines.push(format!("TARGET {t}")),
                _ => {}
            }
            if let Some(x) = m.multiplier {
                lines.push(format!("X{x}"));
            }
            if let Some(c) = m.combo_points {
                lines.push(match m.combo_seconds_left {
                    Some(s) => format!("COMBO {c} ({s:.1})"),
                    None => format!("COMBO {c}"),
                });
            }
            if let Some((t, n)) = m.takedowns {
                lines.push(format!("TAKEDOWNS {t}/{n}"));
            }
            if let Some(l) = m.label {
                lines.push(l.to_string());
            }
            let text_h = 0.019;
            let row_h = 0.028;
            let width = lines
                .iter()
                .map(|l| hud::shapes_text_width(l, text_h, a))
                .fold(0.0, f32::max);
            let right_anchor = if touch_mode {
                1.0 - 0.235 / a
            } else {
                1.0 - 0.055 / a
            };
            let pad_x = 0.020 / a;
            let x0 = right_anchor - width - pad_x * 2.0;
            let x1 = right_anchor;
            let y0 = 0.032;
            let y1 = y0 + lines.len() as f32 * row_h + 0.022;
            out.push(HudShape::RoundedRect {
                x0,
                y0,
                x1,
                y1,
                radius: 0.016,
                aspect: a,
                top: [0.05, 0.08, 0.13, 0.74],
                bottom: [0.02, 0.03, 0.06, 0.86],
            });
            out.push(HudShape::RoundedStroke {
                x0,
                y0,
                x1,
                y1,
                radius: 0.016,
                thickness: 0.003,
                aspect: a,
                top: [0.70, 0.86, 1.0, 0.34],
                bottom: [0.45, 0.65, 0.85, 0.18],
            });
            let mut y = y0 + 0.014;
            for (idx, l) in lines.iter().enumerate() {
                let is_next = l.starts_with("NEXT");
                let flashing = is_next && matches!(next, Some((_, true))) && (tick / 15) % 2 == 0;
                let col = if idx == 0 || flashing { GOLD } else { WHITE };
                hud::append_shapes_text(out, l, x1 - pad_x, y, text_h, a, col, Align::Right, true);
                if let (true, Some((d, true))) = (is_next, next) {
                    let bw = (width).max(0.10 / a);
                    let fill = logic::near_finish_fill(d, logic::METRIC_UNITS);
                    out.push(HudShape::RoundedRect {
                        x0: x1 - pad_x - bw,
                        y0: y + 0.021,
                        x1: x1 - pad_x,
                        y1: y + 0.026,
                        radius: 0.0025,
                        aspect: a,
                        top: [0.18, 0.22, 0.28, 0.70],
                        bottom: [0.12, 0.15, 0.20, 0.70],
                    });
                    out.push(HudShape::RoundedRect {
                        x0: x1 - pad_x - bw,
                        y0: y + 0.021,
                        x1: x1 - pad_x - bw + bw * fill,
                        y1: y + 0.026,
                        radius: 0.0025,
                        aspect: a,
                        top: GOLD,
                        bottom: GOLD,
                    });
                }
                y += row_h;
            }
        }

        // Results modal card
        if let Some(r) = hud.results.as_ref().filter(|_| phase == Phase::Results) {
            let mut lines = vec![format!("{} RESULTS", mode_name(r.mode))];
            lines.push(match r.outcome {
                bp_events::Outcome::Success { rank } => format!("WON - RANK {}", rank + 1),
                bp_events::Outcome::Fail(reason) => format!("FAILED: {}", fail_text(reason)),
            });
            if let Some((p, n)) = r.position {
                lines.push(format!("POSITION {p}/{n}"));
            }
            if let Some(t) = r.time {
                lines.push(format!("TIME {}", clock(t)));
            }
            if let Some(s) = r.score {
                lines.push(format!("SCORE {s}"));
            }
            if let Some(t) = r.takedowns {
                lines.push(format!("TAKEDOWNS {t}"));
            }
            lines.push(format!("WRECKS {}", r.wrecks));
            if !touch_mode {
                lines.push("ENTER: CONTINUE   R: RESTART".to_string());
            }
            let elapsed = hud
                .results_seconds_left
                .map_or(0.0, |left| bp_events::manager::results_duration(r) - left);
            let page = logic::results_page_at(&logic::results_timeline(results_flags(r)), elapsed);
            if !matches!(
                page,
                Some(logic::ResultsPage::Results | logic::ResultsPage::ResultsTwo)
            ) && !touch_mode
            {
                lines.drain(..lines.len() - 1);
            }
            let text_h = 0.025;
            let row_h = 0.042;
            let top = 0.24;
            let width = lines
                .iter()
                .map(|l| hud::shapes_text_width(l, text_h, a))
                .fold(0.0, f32::max);
            let pad_x = 0.050 / a;
            let x0 = 0.5 - width * 0.5 - pad_x;
            let x1 = 0.5 + width * 0.5 + pad_x;
            let y0 = top - 0.028;
            let y1 = top + lines.len() as f32 * row_h + 0.020;
            out.push(HudShape::RoundedRect {
                x0,
                y0,
                x1,
                y1,
                radius: 0.026,
                aspect: a,
                top: [0.05, 0.08, 0.13, 0.86],
                bottom: [0.02, 0.03, 0.06, 0.94],
            });
            out.push(HudShape::RoundedStroke {
                x0,
                y0,
                x1,
                y1,
                radius: 0.026,
                thickness: 0.0042,
                aspect: a,
                top: [1.0, 0.78, 0.24, 0.80],
                bottom: [0.40, 0.72, 1.0, 0.35],
            });
            for (i, l) in lines.iter().enumerate() {
                hud::append_shapes_text(
                    out,
                    l,
                    0.5,
                    top + i as f32 * row_h,
                    if i == 0 { 0.030 } else { text_h },
                    a,
                    if i == 0 { GOLD } else { WHITE },
                    Align::Centre,
                    true,
                );
            }
        }

        // Latest event banner
        if let Some((text, at, colour)) = &self.banner {
            if tick.saturating_sub(*at) < (BANNER_SECONDS * SIM_HZ as f32) as u64 {
                let text_h = 0.032;
                let tw = hud::shapes_text_width(text, text_h, a);
                let pad_x = 0.044 / a;
                let x0 = 0.5 - tw * 0.5 - pad_x;
                let x1 = 0.5 + tw * 0.5 + pad_x;
                let y0 = 0.190;
                let y1 = 0.252;
                out.push(HudShape::RoundedRect {
                    x0,
                    y0,
                    x1,
                    y1,
                    radius: 0.018,
                    aspect: a,
                    top: [0.05, 0.08, 0.13, 0.82],
                    bottom: [0.02, 0.03, 0.06, 0.90],
                });
                out.push(HudShape::RoundedStroke {
                    x0,
                    y0,
                    x1,
                    y1,
                    radius: 0.018,
                    thickness: 0.0036,
                    aspect: a,
                    top: *colour,
                    bottom: [colour[0], colour[1], colour[2], 0.35],
                });
                hud::append_shapes_text(
                    out,
                    text,
                    0.5,
                    y0 + (y1 - y0 - text_h) * 0.5,
                    text_h,
                    a,
                    *colour,
                    Align::Centre,
                    true,
                );
            }
        }
    }

    pub fn append_hud(&self, quads: &mut Vec<HudQuad>) {
        let hud = self.manager.hud();
        let tick = self.last_tick;
        const CELL: f32 = 0.0022;
        const WHITE: [f32; 4] = [1.0, 1.0, 1.0, 1.0];
        const GOLD: [f32; 4] = [1.0, 0.7, 0.15, 1.0];
        let phase = hud.phase.unwrap_or(Phase::FreeDrive);
        // the start box prompt
        if phase == Phase::FreeDrive {
            let available = hud.available.or(self.prompt.map(|p| p.0));
            if let Some(id) = available {
                let mode = self
                    .manager
                    .catalog()
                    .event_for_junction(id)
                    .map(|e| e.mode)
                    .or(self.prompt.map(|p| p.1));
                let name = mode.map_or("EVENT".to_string(), |m| mode_name(ModeKind::for_event(m)));
                hud::append_text(
                    quads,
                    &format!("EVENT AVAILABLE: {name}"),
                    0.5,
                    0.70,
                    CELL * 1.3,
                    GOLD,
                    Align::Centre,
                    true,
                );
                hud::append_text(
                    quads,
                    "HOLD GAS + BRAKE (OR ENTER) TO START",
                    0.5,
                    0.745,
                    CELL,
                    WHITE,
                    Align::Centre,
                    false,
                );
            }
        }
        // countdown digits
        if let Some(d) = hud.countdown {
            hud::append_text(
                quads,
                &d.to_string(),
                0.5,
                0.30,
                CELL * 6.0,
                WHITE,
                Align::Centre,
                true,
            );
        }
        // the running event's panel, top right
        if matches!(
            phase,
            Phase::Intro | Phase::Countdown | Phase::InProgress | Phase::Outro
        ) {
            let mut lines: Vec<String> = Vec::new();
            if let Some(m) = hud.mode {
                lines.push(mode_name(m));
            }
            match hud.time_left {
                Some(t) => lines.push(format!("TIME LEFT {}", clock(t))),
                None => lines.push(format!("TIME {}", clock(hud.elapsed))),
            }
            let m = &hud.mode_hud;
            if let Some((p, n)) = m.position {
                lines.push(format!("POS {p}/{n}"));
            }
            if let Some((c, n)) = m.checkpoint {
                lines.push(format!("CHECKPOINT {c}/{n}"));
            }
            // the distance to the next checkpoint, as the race event panel shows it (BrnEventInfo.cpp UpdateRace):
            // inside the warning band it flashes and a bar fills with the approach
            let mut next: Option<(f32, bool)> = None;
            if hud.mode == Some(ModeKind::Race) {
                if let Some(gate) = m.checkpoint.and_then(|(c, _)| self.route.get(c as usize)) {
                    let d = logic::distance_to_next_checkpoint(self.player_pos, *gate);
                    lines.push(format!(
                        "NEXT {}",
                        logic::large_distance_text(d, logic::METRIC_UNITS)
                    ));
                    next = Some((d, logic::is_near_finish(d, logic::METRIC_UNITS)));
                }
            }
            match (m.score, m.target_score) {
                (Some(s), Some(t)) => lines.push(format!("SCORE {s}/{t}")),
                (Some(s), None) => lines.push(format!("SCORE {s}")),
                (None, Some(t)) => lines.push(format!("TARGET {t}")),
                _ => {}
            }
            if let Some(x) = m.multiplier {
                lines.push(format!("MULTIPLIER X{x}"));
            }
            if let Some(c) = m.combo_points {
                lines.push(match m.combo_seconds_left {
                    Some(s) => format!("COMBO {c} ({s:.1})"),
                    None => format!("COMBO {c}"),
                });
            }
            if let Some((t, n)) = m.takedowns {
                lines.push(format!("TAKEDOWNS {t}/{n}"));
            }
            if let Some(l) = m.label {
                lines.push(l.to_string());
            }
            let (x, mut y) = (0.97, 0.05);
            let width = lines
                .iter()
                .map(|l| hud::text_width(l, CELL))
                .fold(0.0, f32::max);
            quads.push(HudQuad::flat(
                x - width - 0.012,
                y - 0.01,
                x + 0.008,
                y + lines.len() as f32 * 0.03 + 0.002,
                [0.0, 0.0, 0.0, 0.6],
            ));
            for l in &lines {
                let is_next = l.starts_with("NEXT");
                let flashing = is_next && matches!(next, Some((_, true))) && (tick / 15) % 2 == 0;
                hud::append_text(
                    quads,
                    l,
                    x,
                    y,
                    CELL,
                    if flashing { GOLD } else { WHITE },
                    Align::Right,
                    false,
                );
                if let (true, Some((d, true))) = (is_next, next) {
                    quads.push(HudQuad::flat(
                        x - 0.12,
                        y + 0.022,
                        x,
                        y + 0.027,
                        [0.3, 0.3, 0.3, 0.6],
                    ));
                    let fill = logic::near_finish_fill(d, logic::METRIC_UNITS);
                    quads.push(HudQuad::flat(
                        x - 0.12,
                        y + 0.022,
                        x - 0.12 + 0.12 * fill,
                        y + 0.027,
                        GOLD,
                    ));
                }
                y += 0.03;
            }
        }
        // results
        if let Some(r) = hud.results.as_ref().filter(|_| phase == Phase::Results) {
            let mut lines = vec![format!("{} RESULTS", mode_name(r.mode))];
            lines.push(match r.outcome {
                bp_events::Outcome::Success { rank } => format!("WON - RANK {}", rank + 1),
                bp_events::Outcome::Fail(reason) => format!("FAILED: {}", fail_text(reason)),
            });
            if let Some((p, n)) = r.position {
                lines.push(format!("POSITION {p}/{n}"));
            }
            if let Some(t) = r.time {
                lines.push(format!("TIME {}", clock(t)));
            }
            if let Some(s) = r.score {
                lines.push(format!("SCORE {s}"));
            }
            if let Some(t) = r.takedowns {
                lines.push(format!("TAKEDOWNS {t}"));
            }
            lines.push(format!("WRECKS {}", r.wrecks));
            lines.push("ENTER: CONTINUE   R: RESTART".to_string());
            // the console's pages (BrnOfflineInstantResults.cpp): the stats are up on the results pages only; the
            // rest of the time just the prompt shows
            let elapsed = hud
                .results_seconds_left
                .map_or(0.0, |left| bp_events::manager::results_duration(r) - left);
            let page = logic::results_page_at(&logic::results_timeline(results_flags(r)), elapsed);
            if !matches!(
                page,
                Some(logic::ResultsPage::Results | logic::ResultsPage::ResultsTwo)
            ) {
                lines.drain(..lines.len() - 1);
            }
            let top = 0.28;
            let width = lines
                .iter()
                .map(|l| hud::text_width(l, CELL * 1.3))
                .fold(0.0, f32::max);
            quads.push(HudQuad::flat(
                0.5 - width * 0.5 - 0.02,
                top - 0.02,
                0.5 + width * 0.5 + 0.02,
                top + lines.len() as f32 * 0.04 + 0.01,
                [0.0, 0.0, 0.0, 0.7],
            ));
            for (i, l) in lines.iter().enumerate() {
                hud::append_text(
                    quads,
                    l,
                    0.5,
                    top + i as f32 * 0.04,
                    CELL * 1.3,
                    if i == 0 { GOLD } else { WHITE },
                    Align::Centre,
                    false,
                );
            }
        }
        // the latest banner
        if let Some((text, at, colour)) = &self.banner {
            if tick.saturating_sub(*at) < (BANNER_SECONDS * SIM_HZ as f32) as u64 {
                hud::append_text(
                    quads,
                    text,
                    0.5,
                    0.20,
                    CELL * 1.6,
                    *colour,
                    Align::Centre,
                    true,
                );
            }
        }
    }

    /// Fixed-tick entry from `DropCar::step`: snapshot the car, run the manager, apply.
    pub fn tick(
        &mut self,
        car: &mut DropCar,
        world: &mut bp_runtime::World,
        mut traffic: Option<&mut traffic::Preview>,
    ) {
        let tick = world.tick();
        // last tick's QueryTrafficType requests are answered now, so they are in this tick's events
        for traffic_index in std::mem::take(&mut self.traffic_queries) {
            match traffic
                .as_deref()
                .and_then(|t| t.traffic_type(traffic_index))
            {
                Some((class, type_id)) => world.emit(bp_runtime::Event::TrafficTypeResponse {
                    traffic_index,
                    class,
                    type_id,
                }),
                None => tracing::debug!(
                    "event: traffic car {traffic_index} unknown; type query unanswered"
                ),
            }
        }
        let player = player_snapshot(car);
        let opponents = traffic
            .as_deref()
            .map(|t| t.opponent_snapshots())
            .unwrap_or_default();
        // this tick's events (the queue holds the whole rendered frame until the viewer clears it)
        let events: Vec<TickEvent> = world
            .events()
            .iter()
            .filter(|e| e.tick == tick)
            .cloned()
            .collect();
        let mut sim = RealSim {
            car: &mut *car,
            world,
            traffic: traffic.as_deref_mut(),
        };
        self.update(
            tick,
            1.0 / SIM_HZ as f32,
            player,
            &opponents,
            &events,
            &mut sim,
        );
        self.drive_intro(car, &opponents);
        self.guide_indicators(car, traffic);
    }

    /// Feed the race-start cam (`bp_camera::intro`): it starts when the event asks for the intro and the take
    /// plays on through the countdown.
    fn drive_intro(&mut self, car: &mut DropCar, opponents: &[CarSnapshot]) {
        let begin = self.intro_pending.take().map(|mode| {
            self.intro_running = true;
            let player = car.sim.pos();
            let nearest = opponents.iter().min_by(|a, b| {
                a.position
                    .distance_squared(player)
                    .total_cmp(&b.position.distance_squared(player))
            });
            (
                mode,
                nearest.map(|o| bp_camera::Frame {
                    r: glam::Mat3::from_quat(o.rotation),
                    t: o.position,
                }),
            )
        });
        let active = self.manager.hud().phase == Some(Phase::InProgress);
        car.update_intro_cam(1.0 / SIM_HZ as f32, begin, self.intro_countdown, active);
        if self.intro_running && !car.intro_dir.as_ref().is_some_and(|d| d.is_active()) {
            self.intro_running = false;
        }
    }

    /// Race guidance: while a race is running, the player's turn signal shows the turn to take at
    /// the next junction on the lane route to the next checkpoint (off when the way is straight).
    /// Checked a few times a second; the manual signal keys are overridden only during the race.
    fn guide_indicators(&mut self, car: &mut DropCar, traffic: Option<&mut traffic::Preview>) {
        use crate::lights::Indicator;
        /// Metres before the junction at which the signal turns on.
        const LOOKAHEAD: f32 = 150.0;
        let hud = self.manager.hud();
        let racing = hud.phase == Some(Phase::InProgress)
            && hud.mode == Some(ModeKind::Race)
            && !self.route.is_empty();
        if racing && self.last_tick % 5 != 0 {
            return;
        }
        let want = match (racing, traffic) {
            (true, Some(t)) if t.is_live() => {
                let next = hud
                    .mode_hud
                    .checkpoint
                    .map_or(0, |(c, _)| c as usize)
                    .min(self.route.len() - 1);
                let goal = self.route[next];
                // the direction the car is MOVING when it is moving (its nose can be sideways in a turn or a
                // slide), else the way it faces
                let velocity = car.sim.lin_vel();
                let forward = if velocity.length() > 5. {
                    velocity.normalize()
                } else {
                    glam::Mat3::from_quat(car.sim.rot()).z_axis
                };
                // the AI-section route (what the rivals drive), else the traffic lane graph
                let turn = match t.guidance_route(
                    car.sim.pos(),
                    forward,
                    car.sim.lin_vel().length(),
                    goal,
                    next,
                    self.last_tick,
                ) {
                    Some((turn, distance)) => {
                        if self.last_guided_turn != Some(turn) {
                            tracing::debug!("race guidance: {turn:?} in {distance:.0} m (player at {:.0?}, next checkpoint {next})", car.sim.pos());
                            self.last_guided_turn = Some(turn);
                        }
                        // None: facing against the route
                        Some(turn)
                    }
                    None => t.guidance(car.sim.pos(), goal, LOOKAHEAD).map(Some),
                };
                let wanted = match turn {
                    // wrong way: both indicators flash
                    Some(None) => Indicator::Hazard,
                    Some(Some(bp_traffic::route::Turn::Left)) => Indicator::Left,
                    Some(Some(bp_traffic::route::Turn::Right)) => Indicator::Right,
                    _ => Indicator::Off,
                };
                // a signal stays on (or off) for at least GUIDE_MIN_HOLD ticks so route re-plans while
                // the player is off the road cannot make it twitch
                const GUIDE_MIN_HOLD: u64 = 45;
                if wanted != self.guide_shown.0
                    && self.last_tick.saturating_sub(self.guide_shown.1) >= GUIDE_MIN_HOLD
                {
                    self.guide_shown = (wanted, self.last_tick);
                }
                Some(self.guide_shown.0)
            }
            _ => None,
        };
        let was = std::mem::replace(&mut self.guided, want.is_some());
        if let (Some(lights), Some(side)) = (car.lights.as_mut(), want) {
            if lights.state.indicator != side {
                lights.state.set_indicator(side);
            }
        } else if was {
            if let Some(lights) = car.lights.as_mut() {
                lights.state.set_indicator(Indicator::Off);
            }
        }
    }
}

/// The intro mode id of `GameState::meEventType` for an event mode (`bp_camera::intro::mode`).
fn intro_mode_id(mode: ModeKind) -> i32 {
    use bp_camera::intro::mode as m;
    match mode {
        ModeKind::Race => m::OFFLINE_RACE,
        ModeKind::Showtime => m::OFFLINE_SHOWTIME,
        ModeKind::RoadRage => m::ROAD_RAGE,
        ModeKind::Pursuit => m::PURSUIT,
        ModeKind::BurningRoute => m::BURNING_ROUTE,
        ModeKind::StuntRun => m::STUNT_ATTACK,
        ModeKind::MarkedMan => m::MARKED_MAN,
    }
}

/// `bp_events::data::load_catalog`, with its problems logged.
pub fn load_catalog_logged(inst: &assets::Install) -> Catalog {
    match bp_events::data::load_catalog(inst) {
        Ok((catalog, errors)) => {
            for e in &errors {
                tracing::warn!("event data: {e}");
            }
            tracing::info!(
                "event catalog: {} events, {} starts, {} landmarks, {} signature stunts, {} roads ({} problems)",
                catalog.events.len(),
                catalog.starts.len(),
                catalog.landmarks.len(),
                catalog.signature_stunts.len(),
                catalog.roads.len(),
                errors.len()
            );
            let mut classes = [0usize; 8];
            for s in catalog.ai_sections.iter() {
                classes[(s.speed as usize).min(7)] += 1;
            }
            tracing::info!("AI section speed classes (count per class 0..7): {classes:?}");
            tracing::info!("race balancing data:{} balance graphs, {} AI sections, speed bands min {:?} max {:?} m/s; graph 0 ahead {:?} behind {:?}", catalog.ai_balances.len(), catalog.ai_sections.len(), catalog.ai_section_speeds.min, catalog.ai_section_speeds.max, catalog.ai_balances.first().map(|g| g.ahead), catalog.ai_balances.first().map(|g| g.behind));
            catalog
        }
        Err(e) => {
            tracing::warn!("event data unavailable: {e:#}");
            Catalog::default()
        }
    }
}

/// `--list-events`: one line per event (junction id, event id, mode, start position).
pub fn list_events(catalog: &Catalog) -> String {
    let mut s = format!(
        "{} events, {} starts, {} landmarks, {} roads\n",
        catalog.events.len(),
        catalog.starts.len(),
        catalog.landmarks.len(),
        catalog.roads.len()
    );
    s.push_str("junction    event       mode          start (x, y, z)              grid dests checkpoints special-car\n");
    for e in &catalog.events {
        let start = catalog.start_for_junction(e.junction_id);
        let pos = start.map_or("-".to_string(), |s| {
            format!(
                "({:.1}, {:.1}, {:.1})",
                s.position.x, s.position.y, s.position.z
            )
        });
        s.push_str(&format!(
            "{:<11} {:<11} {:<13} {:<28} {:<4} {:<5} {:<11} {}\n",
            e.junction_id,
            e.id,
            format!("{:?}", e.mode),
            pos,
            start.map_or(0, |s| s.grid.len()),
            start.map_or(0, |s| s.destinations.len()),
            e.checkpoints.len(),
            if e.special_car != 0 {
                bp_vehicle::decode_id(e.special_car)
            } else {
                "-".into()
            }
        ));
    }
    s
}

fn mode_name(m: ModeKind) -> String {
    match m {
        ModeKind::Race => "RACE",
        ModeKind::Showtime => "SHOWTIME",
        ModeKind::RoadRage => "ROAD RAGE",
        ModeKind::Pursuit => "PURSUIT",
        ModeKind::BurningRoute => "BURNING ROUTE",
        ModeKind::StuntRun => "STUNT RUN",
        ModeKind::MarkedMan => "MARKED MAN",
    }
    .to_string()
}

/// What the results record says about the pages the console shows (`SelectSubstates`). The record does not carry
/// the rank-up, unlock or second-page flags yet, so those pages stay off.
fn results_flags(r: &bp_events::results::Results) -> logic::ResultsFlags {
    logic::ResultsFlags {
        presentation: true,
        lost: !r.won(),
        ..Default::default()
    }
}

fn fail_text(r: FailReason) -> &'static str {
    match r {
        FailReason::TimeUp => "TIME UP",
        FailReason::TooManyWrecks => "TOO MANY WRECKS",
        FailReason::WrongCar => "WRONG CAR",
        FailReason::Abandoned => "ABANDONED",
        FailReason::Wrecked => "WRECKED",
        FailReason::TargetNotReached => "TARGET NOT REACHED",
    }
}

/// mm:ss.cc
fn clock(seconds: f32) -> String {
    let s = seconds.max(0.0);
    let m = (s / 60.0).floor();
    format!("{:02}:{:05.2}", m as u32, s - m * 60.0)
}

/// The player car as the event layer sees it.
fn player_snapshot(car: &DropCar) -> CarSnapshot {
    let faithful = car.sim.faithful();
    let mut s = CarSnapshot::at(bp_runtime::PLAYER, car.sim.pos());
    s.rotation = car.sim.rot();
    s.velocity = car.sim.lin_vel();
    s.angular_velocity = car.sim.ang_vel();
    s.crashing = faithful.is_some_and(|c| c.crash.crashing);
    s.wrecked = car.vehicle_damage.wrecked;
    s.wheels_on_ground = faithful.map_or(if car.sim.airborne() { 0 } else { 4 }, |c| {
        c.susp.wheels.iter().filter(|w| w.contact.on_ground).count() as u8
    });
    s.boosting = car
        .meter
        .as_ref()
        .map_or_else(|| car.sim.boost_pressed(), |m| m.boosting());
    s.boost_fraction = car.meter.as_ref().map_or(0.0, |m| m.fraction());
    s
}

/// Every rendered frame: the held buttons for the event layer, and the freeze. Called after the
/// viewer has set the car's driving input from the same keys.
pub fn map_input(car: &mut DropCar, keys: &HashSet<KeyCode>, touch: &crate::touch::TouchControls) {
    let k = |c: KeyCode| keys.contains(&c);
    let t = |b: crate::touch::Button| touch.held(b);
    let gas =
        (k(KeyCode::KeyW) || k(KeyCode::ArrowUp) || t(crate::touch::Button::Gas)) as u32 as f32;
    let brake =
        (k(KeyCode::KeyS) || k(KeyCode::ArrowDown) || t(crate::touch::Button::Brake)) as u32 as f32;
    let steer = (k(KeyCode::KeyD) || k(KeyCode::ArrowRight) || t(crate::touch::Button::Right))
        as i32 as f32
        - (k(KeyCode::KeyA) || k(KeyCode::ArrowLeft) || t(crate::touch::Button::Left)) as i32
            as f32;
    let boost = k(KeyCode::ShiftLeft) || t(crate::touch::Button::Boost);
    let Some(host) = car.events.as_deref_mut() else {
        return;
    };
    let handbrake = k(KeyCode::Space) || t(crate::touch::Button::Handbrake);
    host.set_held(gas, brake, steer, boost, handbrake);
    if host.frozen() {
        car.sim.set_input(FROZEN_INPUT);
        car.boost_button = false;
    }
}

/// The real simulation behind [`HostSim`].
pub struct RealSim<'a> {
    pub car: &'a mut DropCar,
    pub world: &'a mut bp_runtime::World,
    pub traffic: Option<&'a mut traffic::Preview>,
}

impl RealSim<'_> {
    fn live_traffic(&mut self) -> Option<&mut traffic::Preview> {
        self.traffic.as_deref_mut().filter(|t| t.is_live())
    }
    /// Re-seat the car at `point` (on the road below it when there is one) facing `forward`,
    /// repaired and out of any crash, moving at `speed`.
    fn put_on_road(&mut self, position: Vec3, forward: Vec3, speed: f32) {
        let car = &mut *self.car;
        let fwd = Vec3::new(forward.x, 0.0, forward.z).normalize_or(Vec3::Z);
        let road = car
            .ground
            .raycast(
                (position + Vec3::Y * 3.0).to_array(),
                [0.0, -1.0, 0.0],
                60.0,
            )
            .map(|h| (Vec3::from(h.point), Vec3::from(h.normal)));
        let (point, up) = road.unwrap_or((position, Vec3::Y));
        match car.sim.faithful_mut() {
            Some(c) => c.place_on_road(point, up, fwd, speed),
            None => {
                let h = car.sim.rest_com_height();
                car.sim
                    .set_pose(point + up * h, Quat::from_rotation_arc(Vec3::Z, fwd));
            }
        }
        car.drive_trail.clear();
        car.prev_pos = car.sim.pos();
        car.prev_rot = car.sim.rot();
        car.prev_wheels = car.wheel_state();
        car.camera.snap_to_car();
        car.cam_prev = None;
        self.world.observe(
            bp_runtime::PLAYER,
            bp_runtime::EntityState {
                position: car.sim.pos(),
                rotation: car.sim.rot(),
                velocity: car.sim.lin_vel(),
                crashing: false,
            },
        );
    }
}

impl HostSim for RealSim<'_> {
    /// Repaired and un-crashed like the post-crash reset (`reset_after_crash`: damage, glass,
    /// stunts, lights, runtime vehicle reset), then placed on the grid at rest.
    fn place_player(&mut self, position: Vec3, forward: Vec3) {
        self.car.reset_after_crash(self.world);
        self.put_on_road(position, forward, 0.0);
        tracing::info!(
            "event: player placed at {:.1?} facing {:.2?}",
            self.car.sim.pos(),
            forward
        );
    }
    fn freeze_controls(&mut self, frozen: bool) {
        if let Some(t) = self.traffic.as_deref_mut() {
            t.set_opponents_frozen(frozen);
            if !frozen {
                t.race_balance_playing();
            }
        }
        if frozen {
            self.car.sim.set_input(FROZEN_INPUT);
            self.car.boost_button = false;
        }
    }
    fn spawn_opponents(&mut self, spawns: &[OpponentSpawn]) -> usize {
        let world = &mut *self.world;
        match self.traffic.as_deref_mut().filter(|t| t.is_live()) {
            Some(t) => t.spawn_grid_opponents(spawns, world).unwrap_or_else(|e| {
                tracing::warn!("event: opponents not placed: {e:#}");
                0
            }),
            None => {
                tracing::warn!("event: {} opponents requested but live traffic is off (they are drawn from the traffic fleet; drop --no-traffic)", spawns.len());
                0
            }
        }
    }
    fn remove_opponents(&mut self) {
        let world = &mut *self.world;
        if let Some(t) = self.traffic.as_deref_mut() {
            let n = t.release_opponents(world);
            tracing::info!("event: {n} opponents returned to traffic");
        }
    }
    fn opponent_destination(&mut self, position: Vec3) {
        if let Some(t) = self.live_traffic() {
            t.set_opponent_destination(Some(position));
        }
    }
    fn traffic_density(&mut self, density: f32) {
        if let Some(t) = self.traffic.as_deref_mut() {
            t.set_density(density);
        }
    }
    fn boost_fraction(&mut self, fraction: f32) {
        if let Some(m) = self.car.meter.as_mut() {
            m.set_fraction(fraction);
        }
    }
    fn mode_flags(&mut self, flags: u64) {
        self.world.set_mode_flags(flags);
        // the rivals' crash exit reads the Road Rage behind-player reset flag (0x80000000)
        if let Some(t) = self.live_traffic() {
            t.set_mode_flags(flags);
        }
    }
    fn runtime_mode(&mut self, mode: bp_runtime::GameMode) {
        match self.car.meter.as_mut() {
            Some(meter) => self.world.start_mode(mode, meter),
            None => tracing::warn!("event: runtime mode {mode:?} not started (no boost meter: BP_NO_METER or tuning unreadable)"),
        }
    }
    fn enter_showtime(&mut self) {
        if let Some(c) = self.car.sim.faithful_mut() {
            let (n, p) = (Vec3::Y, c.body.pos);
            c.set_crashing(None, n, p);
            // the crash body bounces until the mode ends it, not until the crash clock runs out
            c.crash.clock = None;
        } else {
            tracing::warn!("event: Showtime needs the faithful car physics");
        }
    }
    fn player_impulse(&mut self, impulse: Vec3) {
        if let Some(c) = self.car.sim.faithful_mut().filter(|_| impulse.is_finite()) {
            c.body.add_world_impulse(impulse);
        }
    }
    fn player_impulse_at(
        &mut self,
        impulse: Vec3,
        impulse_world: bool,
        position: Vec3,
        position_world: bool,
    ) {
        use vehicle_sim::body::Space;
        let space = |w: bool| if w { Space::World } else { Space::Body };
        if let Some(c) = self
            .car
            .sim
            .faithful_mut()
            .filter(|_| impulse.is_finite() && position.is_finite())
        {
            c.body.add_local_impulse(
                impulse,
                space(impulse_world),
                position,
                space(position_world),
            );
        }
    }
    fn player_force(&mut self, force: Vec3) {
        if let Some(c) = self.car.sim.faithful_mut().filter(|_| force.is_finite()) {
            c.body.add_world_force(force);
        }
    }
    fn player_angular_impulse(&mut self, impulse: Vec3) {
        if let Some(c) = self.car.sim.faithful_mut().filter(|_| impulse.is_finite()) {
            c.body.add_world_angular_impulse(impulse);
        }
    }
    fn set_player_velocity(&mut self, linear: Vec3, angular: Vec3) {
        if let Some(c) = self
            .car
            .sim
            .faithful_mut()
            .filter(|_| linear.is_finite() && angular.is_finite())
        {
            c.body.lin = linear;
            c.body.ang = angular;
        }
    }
    fn player_mass_and_half_extent(&self) -> Option<(f32, Vec3)> {
        self.car
            .sim
            .faithful()
            .map(|c| (c.body.mass, c.half_extent))
    }
    fn race_balance(&mut self, setup: bp_events::balance::RaceBalanceSetup) {
        if let Some(t) = self.live_traffic() {
            t.set_race_balance(setup);
        }
    }
    fn opponent_route_rules(&mut self, block_sections: &[Vec<u32>], astar_type: u8) {
        if let Some(t) = self.live_traffic() {
            t.set_opponent_route_rules(block_sections.to_vec(), astar_type);
        }
    }
    fn opponent_route(&mut self, waypoints: &[Vec3]) {
        if let Some(t) = self.live_traffic() {
            t.set_opponent_route(waypoints.to_vec());
        }
    }
    fn opponent_allowed(&mut self, entity: bp_runtime::EntityId, allowed: bool) {
        if let Some(t) = self.live_traffic() {
            if !t.set_opponent_allowed(entity, allowed) {
                tracing::debug!("event: OpponentAllowed for unknown rival {entity:?}");
            }
        }
    }
    fn opponent_madness(&mut self, entity: bp_runtime::EntityId, madness: f32) {
        if let Some(t) = self.live_traffic() {
            if !t.set_opponent_madness(entity, madness) {
                tracing::debug!("event: OpponentMadness for unknown rival {entity:?}");
            }
        }
    }
    fn showtime_traffic(&mut self, rules: Option<(f32, i32, f32)>) {
        if let Some(t) = self.traffic.as_deref_mut() {
            t.set_showtime_traffic(rules);
        }
    }
    fn exit_showtime(&mut self) {
        // the retail Showtime exit resets the car onto the road (the drive trail before the crash)
        self.car.reset_after_crash(self.world);
    }
    fn reset_player(&mut self) {
        self.car.reset_after_crash(self.world);
    }
    fn hold_crash(&mut self) {
        if let Some(c) = self.car.sim.faithful_mut() {
            if c.crash.crashing {
                c.crash.clock = None;
                c.crash.finished = false;
            }
        }
    }
}

/// A one-event catalog around a point, for tests and `--event-test` when the install's event data
/// is not available: a Race whose start box is at `origin` (grid facing `forward`, three rival
/// slots behind the player), passing `gates` in order (the last is the finish).
pub fn synthetic_catalog(origin: Vec3, forward: Vec3, gates: &[Vec3]) -> Catalog {
    let fwd = Vec3::new(forward.x, 0.0, forward.z).normalize_or(Vec3::Z);
    let right = Vec3::Y.cross(fwd);
    let rot = Quat::from_rotation_arc(Vec3::Z, fwd);
    let junction_id = 0x5EED;
    let landmarks: Vec<Landmark> = gates
        .iter()
        .enumerate()
        .map(|(i, &g)| Landmark {
            id: 1000 + i as u64,
            design_index: 0,
            online: false,
            regions: vec![BoxRegion {
                centre: g,
                half_extents: Vec3::new(20.0, 12.0, 20.0),
                rotation: rot,
            }],
            grid: Vec::new(),
            flags: 0,
        })
        .collect();
    let checkpoints = landmarks
        .iter()
        .take(landmarks.len().saturating_sub(1))
        .map(|l| Checkpoint {
            landmark_id: l.id as u32,
            block_sections: Vec::new(),
        })
        .collect();
    let grid: Vec<(Vec3, Vec3)> = [(0.0, 0.0), (-3.5, -8.0), (3.5, -8.0), (0.0, -16.0)]
        .iter()
        .map(|&(x, z)| (origin + right * x + fwd * z, fwd))
        .collect();
    let event = EventDef {
        junction_id,
        id: 1,
        flags: 0,
        mode: EventMode::Race,
        online_mode: 0,
        traffic_density: 0.5,
        boost_earning: 1.0,
        special_car: 0,
        checkpoints,
        time_limit_fast: 0.0,
        time_limit_slow: 0.0,
        rank_scores: [0; 6],
        rank_times: [0.0; 6],
        extension_time: 0.0,
        grid: (0..3)
            .map(|i| GridSlot {
                opponent_index: i,
                ..GridSlot::default()
            })
            .collect(),
        start_rival_count: 3,
        add_rival_count: 0,
        astar_type: 0,
        shot_group: 0,
    };
    let start = EventStart {
        light_trigger_id: 0x3900_0000,
        junction_box_id: 1,
        event_junction_id: junction_id,
        position: origin,
        trigger: BoxRegion {
            centre: origin,
            half_extents: Vec3::new(6.0, 4.0, 6.0),
            rotation: rot,
        },
        grid: grid.clone(),
        online_grid: grid,
        destinations: landmarks
            .last()
            .map(|l| Destination {
                landmark_id: l.id,
                difficulty: 0,
            })
            .into_iter()
            .collect(),
        lanes: 2,
        county: None,
    };
    Catalog {
        events: vec![event],
        personalities: vec![Personality {
            min_aggression: 0.5,
            max_aggression: 0.8,
            skill: 0.5,
            speed: 0.5,
        }],
        starts: vec![start],
        landmarks,
        ..Catalog::default()
    }
}

/// The finish/checkpoint points of an event, in order (`--event-test` teleports through them).
fn gate_points(catalog: &Catalog, junction_id: u32) -> Vec<Vec3> {
    let Some(e) = catalog.event_for_junction(junction_id) else {
        return Vec::new();
    };
    let mut ids: Vec<u64> = e.checkpoints.iter().map(|c| c.landmark_id as u64).collect();
    if let Some(d) = catalog
        .start_for_junction(junction_id)
        .and_then(|s| s.destinations.first())
    {
        if ids.last() != Some(&d.landmark_id) {
            ids.push(d.landmark_id);
        }
    }
    ids.iter()
        .filter_map(|&id| catalog.landmark(id))
        .filter_map(|l| l.regions.first().map(|r| r.centre))
        .collect()
}

/// `--event-test`: drive one event headlessly through the real car, runtime and traffic: start it,
/// wait out the countdown, teleport through its gates (or abandon modes without gates after a
/// while), accept the results and check the player is back in free drive with the event's
/// requests undone. Uses the install's catalog when it has `junction` (or any event), else a
/// synthetic race ahead of the car.
pub fn smoke_test(
    car: &mut DropCar,
    world: &mut bp_runtime::World,
    mut traffic: Option<&mut traffic::Preview>,
    inst: &assets::Install,
    vehicle: &str,
    junction: Option<u32>,
) -> anyhow::Result<()> {
    // let the dropped car settle on the road first
    car.step(90, world, traffic.as_deref_mut())?;
    world.clear_events();
    let installed = load_catalog_logged(inst);
    let chosen = match junction {
        Some(j) if installed.event_for_junction(j).is_some() => Some(j),
        Some(j) => {
            tracing::warn!("event test: junction {j} is not in the install's catalog");
            None
        }
        None => installed
            .events
            .iter()
            .find(|e| installed.start_for_junction(e.junction_id).is_some())
            .map(|e| e.junction_id),
    };
    let (catalog, id) = match chosen {
        Some(j) => (installed, j),
        None => {
            let fwd = glam::Mat3::from_quat(car.sim.rot()).z_axis;
            let fwd = Vec3::new(fwd.x, 0.0, fwd.z).normalize_or(Vec3::Z);
            let o = car.sim.pos();
            tracing::info!("event test: using a synthetic race at {o:.1?} (the install's catalog has no usable event)");
            (
                synthetic_catalog(o, fwd, &[o + fwd * 120.0, o + fwd * 240.0]),
                0x5EED,
            )
        }
    };
    let gates = gate_points(&catalog, id);
    tracing::info!("event test: junction {id}, {} gates", gates.len());
    let mut host = EventHost::new(Arc::new(catalog), vehicle);
    host.start_on_next_tick(id);
    car.events = Some(Box::new(host));
    let mut left_free_drive = false;
    let mut phases = vec![Phase::FreeDrive];
    let (mut gate, mut phase_ticks, mut free_after) = (0usize, 0u32, 0u32);
    let mut last_gate_tick = 0u32;
    let hold_ticks: u32 = std::env::var("BP_EVENT_TEST_HOLD_TICKS")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(0);
    for step in 0..(SIM_HZ * 240) {
        let phase = car.events.as_ref().unwrap().manager.phase();
        if *phases.last().unwrap() != phase {
            tracing::info!(
                "event test: tick {} phase {:?} -> {:?}",
                world.tick(),
                phases.last().unwrap(),
                phase
            );
            phases.push(phase);
            phase_ticks = 0;
        }
        phase_ticks += 1;
        left_free_drive |= phase != Phase::FreeDrive;
        match phase {
            Phase::InProgress => {
                car.events
                    .as_deref_mut()
                    .unwrap()
                    .set_held(1.0, 0.0, 0.0, false, false);
                if !gates.is_empty() {
                    // `BP_EVENT_TEST_HOLD_TICKS`: race this long before the first teleport (lets the rivals drive)
                    let ready = if gate == 0 {
                        phase_ticks >= hold_ticks
                    } else {
                        step - last_gate_tick >= 45
                    };
                    if gate < gates.len() && ready {
                        // teleport just short of the gate, moving through it
                        let from = if gate == 0 {
                            car.sim.pos()
                        } else {
                            gates[gate - 1]
                        };
                        let dir = (gates[gate] - from).normalize_or(Vec3::Z);
                        RealSim {
                            car: &mut *car,
                            world: &mut *world,
                            traffic: traffic.as_deref_mut(),
                        }
                        .put_on_road(gates[gate] - dir * 4.0, dir, 20.0);
                        tracing::info!(
                            "event test: teleported to gate {gate} at {:.1?}",
                            gates[gate]
                        );
                        gate += 1;
                        last_gate_tick = step;
                    }
                } else if phase_ticks > SIM_HZ * 15 {
                    car.events
                        .as_deref_mut()
                        .unwrap()
                        .key_pressed(KeyCode::Backspace);
                }
                if phase_ticks > SIM_HZ * 60 {
                    tracing::warn!("event test: the event did not finish after 60 s with every gate passed; abandoning");
                    car.events
                        .as_deref_mut()
                        .unwrap()
                        .key_pressed(KeyCode::Backspace);
                }
            }
            Phase::Results if phase_ticks == SIM_HZ => {
                car.events
                    .as_deref_mut()
                    .unwrap()
                    .key_pressed(KeyCode::Enter);
            }
            Phase::FreeDrive if left_free_drive => free_after += 1,
            _ => car
                .events
                .as_deref_mut()
                .unwrap()
                .set_held(0.0, 0.0, 0.0, false, false),
        }
        if free_after > SIM_HZ {
            break;
        }
        let input = if car.events.as_ref().unwrap().frozen() {
            FROZEN_INPUT
        } else {
            vehicle_sim::any_car::DriverInput {
                throttle: 1.0,
                brake: 0.0,
                steer: 0.0,
                handbrake: false,
                boost: false,
            }
        };
        car.sim.set_input(input);
        car.step(1, world, traffic.as_deref_mut())?;
        world.clear_events();
    }
    let host = car.events.take().unwrap();
    let results = host.manager.last_results().cloned();
    tracing::info!(
        "event test: phases {:?}; {} notices, {} requests; results {:?}; runtime mode {:?}; traffic density {:?}; frozen {}",
        phases,
        host.notices,
        host.requests,
        results,
        world.mode(),
        traffic.as_deref().map(|t| t.density()),
        host.frozen()
    );
    anyhow::ensure!(left_free_drive, "the event never started");
    anyhow::ensure!(
        host.manager.phase() == Phase::FreeDrive,
        "the event did not return to free drive"
    );
    anyhow::ensure!(!host.frozen(), "controls still frozen after the event");
    anyhow::ensure!(
        world.mode() == bp_runtime::GameMode::None,
        "runtime mode not reset"
    );
    anyhow::ensure!(
        traffic
            .as_deref()
            .map_or(0, |t| t.opponent_snapshots().len())
            == 0,
        "opponents left behind after the event"
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Records what the host was asked to do.
    #[derive(Default)]
    struct Recorder {
        placed: Vec<(Vec3, Vec3)>,
        frozen: bool,
        opponents: usize,
        removed: u32,
        destination: Option<Vec3>,
        density: f32,
        boost: Option<f32>,
        mode: Option<bp_runtime::GameMode>,
        showtime: bool,
        impulses: u32,
        resets: u32,
        route: usize,
        showtime_traffic: bool,
    }
    impl HostSim for Recorder {
        fn place_player(&mut self, position: Vec3, forward: Vec3) {
            self.placed.push((position, forward));
        }
        fn freeze_controls(&mut self, frozen: bool) {
            self.frozen = frozen;
        }
        fn spawn_opponents(&mut self, spawns: &[OpponentSpawn]) -> usize {
            self.opponents = spawns.len();
            spawns.len()
        }
        fn remove_opponents(&mut self) {
            self.opponents = 0;
            self.removed += 1;
        }
        fn opponent_destination(&mut self, position: Vec3) {
            self.destination = Some(position);
        }
        fn traffic_density(&mut self, density: f32) {
            self.density = density;
        }
        fn boost_fraction(&mut self, fraction: f32) {
            self.boost = Some(fraction);
        }
        fn runtime_mode(&mut self, mode: bp_runtime::GameMode) {
            self.mode = Some(mode);
        }
        fn enter_showtime(&mut self) {
            self.showtime = true;
        }
        fn player_impulse(&mut self, _impulse: Vec3) {
            self.impulses += 1;
        }
        fn player_impulse_at(&mut self, _i: Vec3, _iw: bool, _p: Vec3, _pw: bool) {
            self.impulses += 1;
        }
        fn player_force(&mut self, _force: Vec3) {}
        fn player_angular_impulse(&mut self, _impulse: Vec3) {}
        fn set_player_velocity(&mut self, _linear: Vec3, _angular: Vec3) {}
        fn player_mass_and_half_extent(&self) -> Option<(f32, Vec3)> {
            Some((1500.0, Vec3::new(0.9, 0.6, 2.3)))
        }
        fn opponent_route(&mut self, waypoints: &[Vec3]) {
            self.route = waypoints.len();
        }
        fn opponent_allowed(&mut self, _entity: bp_runtime::EntityId, _allowed: bool) {}
        fn showtime_traffic(&mut self, rules: Option<(f32, i32, f32)>) {
            self.showtime_traffic = rules.is_some();
        }
        fn exit_showtime(&mut self) {
            self.showtime = false;
        }
        fn reset_player(&mut self) {
            self.resets += 1;
        }
    }

    fn quads_in_screen(q: &[HudQuad]) -> bool {
        q.iter().all(|q| {
            q.x0 >= -0.05
                && q.x1 <= 1.05
                && q.y0 >= -0.05
                && q.y1 <= 1.05
                && q.x0 <= q.x1
                && q.y0 <= q.y1
        })
    }

    /// The whole loop against a synthetic catalog: start gesture in the box, countdown, drive
    /// through the gates, results, accept, free drive; every request reaches the host and the
    /// event's changes are undone afterwards.
    #[test]
    fn synthetic_race_runs_start_to_free_drive() {
        let origin = Vec3::new(100.0, 5.0, -50.0);
        let gates = [origin + Vec3::Z * 120.0, origin + Vec3::Z * 240.0];
        let catalog = Arc::new(synthetic_catalog(origin, Vec3::Z, &gates));
        let mut host = EventHost::new(catalog, "VEH_CARBB1GT_GR.BIN");
        let mut sim = Recorder {
            density: 1.0,
            ..Default::default()
        };
        let mut player = CarSnapshot::at(bp_runtime::PLAYER, origin);
        let mut seen: Vec<Notice> = Vec::new();
        let mut phases = vec![Phase::FreeDrive];
        let mut quads = Vec::new();
        let mut gate = 0;
        let mut results_ticks = 0;
        for tick in 1..(60 * 120) {
            let phase = host.manager.phase();
            if *phases.last().unwrap() != phase {
                phases.push(phase);
            }
            // the gesture: gas + brake held while stopped in the box (first second only)
            if tick < 60 {
                host.set_held(1.0, 1.0, 0.0, false, false);
            } else {
                host.set_held(0.0, 0.0, 0.0, false, false);
            }
            if phase == Phase::InProgress && gate < gates.len() && tick % 30 == 0 {
                player.position = gates[gate];
                gate += 1;
            }
            if phase == Phase::Results {
                results_ticks += 1;
                if results_ticks == 30 {
                    host.key_pressed(KeyCode::Enter);
                }
            }
            if let Some((p, _)) = sim
                .placed
                .last()
                .copied()
                .filter(|_| phase != Phase::InProgress && gate == 0)
            {
                player.position = p;
            }
            let out = host.update(tick, 1.0 / 60.0, player, &[], &[], &mut sim);
            seen.extend(out.notices);
            quads.clear();
            host.append_hud(&mut quads);
            assert!(
                quads_in_screen(&quads),
                "HUD out of the screen in {phase:?}"
            );
            if phases.len() > 1 && host.manager.phase() == Phase::FreeDrive {
                break;
            }
        }
        // (the prompt notice depends on the trigger rules of track 7; the gesture may start the event on the entry tick)
        assert!(
            seen.iter()
                .any(|n| matches!(n, Notice::EventStarting { .. })),
            "{seen:?}"
        );
        assert!(seen.iter().any(|n| matches!(n, Notice::Go)), "{seen:?}");
        assert!(
            seen.iter().any(|n| matches!(n, Notice::Finished(_))),
            "never finished: {phases:?} {seen:?}"
        );
        assert!(
            seen.iter()
                .any(|n| matches!(n, Notice::ReturnedToFreeDrive)),
            "{seen:?}"
        );
        assert!(
            phases.contains(&Phase::InProgress) && phases.contains(&Phase::Results),
            "{phases:?}"
        );
        assert_eq!(host.manager.phase(), Phase::FreeDrive);
        assert!(!sim.frozen && !host.frozen(), "controls left frozen");
        assert_eq!(
            sim.mode,
            Some(bp_runtime::GameMode::None),
            "runtime mode not restored"
        );
        assert_eq!(sim.density, 1.0, "traffic density not restored");
        assert_eq!(sim.opponents, 0, "opponents left behind");
        assert!(host.requests > 0 && host.notices > 0);
    }

    #[test]
    fn countdown_and_results_hud_fit_and_cancel_aborts() {
        let origin = Vec3::ZERO;
        let catalog = Arc::new(synthetic_catalog(origin, Vec3::X, &[Vec3::X * 100.0]));
        let mut host = EventHost::new(catalog, "VEH_CARBB1GT_GR.BIN");
        let mut sim = Recorder::default();
        let player = CarSnapshot::at(bp_runtime::PLAYER, origin);
        host.start_on_next_tick(0x5EED);
        let mut quads = Vec::new();
        let mut aborted = false;
        for tick in 1..600 {
            if host.manager.phase() == Phase::InProgress && !aborted {
                host.key_pressed(KeyCode::Backspace);
                aborted = true;
            }
            let out = host.update(tick, 1.0 / 60.0, player, &[], &[], &mut sim);
            if aborted {
                assert!(!out
                    .requests
                    .iter()
                    .any(|r| matches!(r, Request::PlacePlayer { .. })));
            }
            quads.clear();
            host.append_hud(&mut quads);
            assert!(quads_in_screen(&quads));
            if aborted && host.manager.phase() == Phase::FreeDrive {
                break;
            }
        }
        assert!(aborted, "never reached GO");
        assert_eq!(host.manager.phase(), Phase::FreeDrive);
        assert!(!host.frozen());
    }

    #[test]
    fn air_ram_follows_add_and_update_air_ram() {
        let half = Vec3::new(0.9, 0.6, 2.3);
        // SetPlayerVehicleInShowtime's 5130 = 0x140A: body +Y at (-z, +x)
        let r = AirRam::new(5130, 0.02, 0.5, Vec3::ZERO, Vec3::ZERO, 1500.0, half).unwrap();
        assert!(!r.world);
        assert!((r.impulse - Vec3::Y * 1500.0 * 0.02 * 50.0).length() < 1e-3);
        assert_eq!(r.position, Vec3::new(0.9, 0.0, -2.3));
        let w = AirRam::new(1, 1.0, 0.0, Vec3::X, Vec3::ZERO, 2.0, half).unwrap();
        assert!(w.world && w.impulse == Vec3::X * 100.0 && w.position == Vec3::ZERO);
        assert!(AirRam::new(0x400, 1.0, 0.0, Vec3::ZERO, Vec3::ZERO, 1.0, half).is_none());
        let mut slots = [None; MAX_AIR_RAMS];
        add_air_ram(&mut slots, r);
        let mut sim = Recorder::default();
        for _ in 0..100 {
            update_air_rams(&mut slots, 1.0 / 60.0, &mut sim);
        }
        // 1500 halving each fire: fires while |j|^2 > 0.01 (j > 0.1): 1500/2^k > 0.1 -> k <= 13
        assert_eq!(sim.impulses, 14);
        assert!(slots[0].is_none(), "spent ram released");
        // eviction: the weakest of four full slots goes
        for k in 1..=5 {
            add_air_ram(
                &mut slots,
                AirRam::new(1, k as f32, 0.0, Vec3::X, Vec3::ZERO, 1.0, half).unwrap(),
            );
        }
        let mags: Vec<f32> = slots.iter().map(|s| s.unwrap().impulse.x).collect();
        assert!(!mags.contains(&50.0) && mags.contains(&250.0), "{mags:?}");
    }

    #[test]
    fn key_mapping_and_start_gesture() {
        let mut host = EventHost::new(Arc::new(Catalog::default()), "VEH_CARBB1GT_GR.BIN");
        assert!(host.key_pressed(KeyCode::Enter));
        assert!(host.key_pressed(KeyCode::KeyR));
        assert!(!host.key_pressed(KeyCode::KeyW));
        let c = host.controls();
        assert!(c.start_event && c.accept && c.restart && !c.cancel && !c.showtime);
        host.set_held(1.0, 1.0, 0.0, false, false);
        host.pulses = Pulses::default();
        assert!(
            host.controls().start_event,
            "gas + brake is the start gesture"
        );
        host.set_held(1.0, 0.0, 0.0, false, false);
        assert!(!host.controls().start_event);
    }

    #[test]
    fn vehicle_ids_round_trip_with_the_decoder() {
        for name in ["CARBB1GT", "PASBS01", "A1", "XUSNW1"] {
            let id = vehicle_cgs_id(&format!("VEH_{name}_GR.BIN"));
            assert_eq!(bp_vehicle::decode_id(id), name);
        }
        assert_eq!(
            vehicle_cgs_id("veh_carbb1gt_gr.bin"),
            vehicle_cgs_id("VEH_CARBB1GT_GR.BIN")
        );
    }

    #[test]
    fn clock_and_listing_format() {
        assert_eq!(clock(83.456), "01:23.46");
        let origin = Vec3::new(1.0, 2.0, 3.0);
        let list = list_events(&synthetic_catalog(origin, Vec3::Z, &[Vec3::Z * 50.0]));
        assert!(
            list.contains("24301") && list.contains("Race") && list.contains("(1.0, 2.0, 3.0)"),
            "{list}"
        );
    }
}
