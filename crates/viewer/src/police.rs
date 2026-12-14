//! `--police`: Most Wanted-style pursuits in the running game. The host side of `bp_police`:
//! each fixed tick it samples the player and the police cars (`traffic::Preview` actors driven by
//! the retail AI stack), runs the `PursuitDirector`, places the cars and spike strips it asks
//! for, and forwards its orders. Line of sight and "is this point on screen" come from the real
//! collision world and chase camera, so cops cannot see through buildings and never pop in
//! where the player is looking.
use crate::traffic::{encode_vehicle_id, PoliceView, Preview};
use anyhow::{Context, Result};
use bp_police::director::{DebugView, DirectorConfig, DirectorInput, PursuitDirector};
use bp_police::perception::LineOfSight;
use bp_police::road::AiSectionGraph;
use bp_police::tuning::PursuitTuning;
use bp_police::{PerpSnapshot, PursuitEvent, PursuitState, SpikeStripPlacement, UnitSnapshot};
use glam::{Mat3, Vec3};
use std::sync::Arc;
use std::time::Instant;

/// Command-line settings.
#[derive(Debug, Clone)]
pub struct PoliceConfig {
    pub start_heat: f32,
    pub max_heat: f32,
    pub seed: u64,
    /// `ATTRIBUTES.BIN` from the user's own Most Wanted copy (None: DESIGN tuning).
    pub tuning_file: Option<std::path::PathBuf>,
    /// Vehicle (VEH_<name>_GR.BIN stem) the cops drive.
    pub vehicle: String,
    pub overlay: bool,
    /// Start a pursuit right away instead of waiting for a witnessed infraction.
    pub start_now: bool,
    pub career_bin: usize,
    /// Blacklist career save (None: no career; playtests run without one).
    pub career_path: Option<std::path::PathBuf>,
    /// Roadblocks may carry spike strips.
    pub spikes: bool,
    /// Place a patrol car on the road ahead of the player at the start.
    pub opening_patrol: bool,
}

/// Where the career is kept by default (beside the world profile).
pub fn default_career_path() -> Option<std::path::PathBuf> {
    if let Some(path) = std::env::var_os("BP_POLICE_CAREER") {
        return Some(path.into());
    }
    if cfg!(target_os = "windows") {
        return std::env::var_os("LOCALAPPDATA")
            .map(|p| std::path::PathBuf::from(p).join("BurnoutRuntime/police-career.json"));
    }
    std::env::var_os("XDG_DATA_HOME")
        .map(std::path::PathBuf::from)
        .or_else(|| {
            std::env::var_os("HOME").map(|p| std::path::PathBuf::from(p).join(".local/share"))
        })
        .map(|p| p.join("burnout-runtime/police-career.json"))
}

/// A placed spike strip and how long it has lain.
struct Strip {
    placement: SpikeStripPlacement,
    age: f32,
}

/// HOST VALUE: a spike strip is removed after this many seconds.
const STRIP_LIFETIME: f32 = 60.0;
/// HOST VALUE: eye heights for line of sight (cop driver, perp roof).
const EYE: f32 = 1.2;

struct GroundSight<'a>(&'a collision_bp::CollisionWorld);

impl LineOfSight for GroundSight<'_> {
    fn clear(&self, from: Vec3, to: Vec3) -> bool {
        let (a, b) = (from + Vec3::Y * EYE, to + Vec3::Y * EYE);
        let d = b - a;
        let len = d.length();
        if len < 1.0 {
            return true;
        }
        self.0
            .raycast(a.to_array(), (d / len).to_array(), len - 1.0)
            .is_none()
    }
}

/// Running counts for playtests and the overlay.
#[derive(Debug, Clone, Default)]
pub struct PoliceStats {
    pub spawned: u32,
    pub failed_spawns: u32,
    pub despawned: u32,
    pub contact_ticks: u32,
    pub punctures: u32,
    pub max_units: usize,
    pub roadblocks: u32,
    pub spike_strips: u32,
    pub destroyed: u32,
    /// Police cars removed because they fell out of the world.
    pub lost_units: u32,
    /// Police car samples above 110 m/s (physics anomalies; should stay 0).
    pub speed_anomalies: u32,
    /// (tick, what happened): state, heat, roadblock and outcome changes.
    pub timeline: Vec<(u64, String)>,
}

pub(crate) struct PoliceHost {
    pub stats: PoliceStats,
    career: Option<(bp_police::career::Career, std::path::PathBuf)>,
    results_banked: usize,
    director: PursuitDirector,
    graph: AiSectionGraph,
    asset: u64,
    strips: Vec<Strip>,
    pub overlay: bool,
    /// Rolling mean / max of the AI (director) tick, milliseconds.
    pub tick_ms: (f32, f32),
    /// Rolling mean / max of the whole host tick including car spawns, milliseconds.
    pub host_ms: (f32, f32),
    last: Option<DebugView>,
    banner: Option<(String, f32)>,
    /// MW's "cop taken out" HUD message and how long it stays up.
    takeout: Option<(String, f32)>,
    /// Seconds since a cop was last taken out (the Burnout takedown caption is hidden for it).
    pub since_cop_takeout: f32,
    /// Last tick's player pose and units (position, crashed/wrecked), for the overlay radar.
    radar_player: (Vec3, Vec3),
    radar_units: Vec<(bp_police::UnitId, Vec3, bool)>,
    log_tick: u64,
    /// DESIGN: the player's driven line, and the units tailing along it (see `bp_police::trail`).
    trail: bp_police::trail::Trail,
    tailing: std::collections::HashSet<bp_police::UnitId>,
    /// Police radio chatter (MW speech events) to play.
    pub radio: crate::police_radio::PoliceRadio,
    /// A pursuit just began: the cop that started it (unit, position, forward), for the pursuit-start camera.
    pub pursuit_started: Option<(bp_police::UnitId, Vec3, Vec3)>,
    /// Ticks left to place the opening patrol car ahead of the player (0: placed or given up).
    opening_patrol_tries: u32,
}

impl PoliceHost {
    pub fn new(
        cfg: &PoliceConfig,
        sections: Arc<Vec<bp_ai::AiSection>>,
        lookup: Arc<bp_ai::SectionLookup>,
        traffic: &mut Preview,
    ) -> Result<Self> {
        anyhow::ensure!(
            !sections.is_empty(),
            "police need AI road sections (AI.DAT or an authored network)"
        );
        let tuning = match &cfg.tuning_file {
            Some(p) => {
                let t = PursuitTuning::load_attributes(p)
                    .with_context(|| format!("reading pursuit tuning from {}", p.display()))?;
                tracing::info!(
                    "police: retail pursuit tuning from {} ({:?})",
                    p.display(),
                    t.source
                );
                t
            }
            None => {
                tracing::warn!("police: no --police-tuning ATTRIBUTES.BIN given; using DESIGN fallback tuning (not Most Wanted values)");
                PursuitTuning::design_default()
            }
        };
        let career = match &cfg.career_path {
            Some(p) => match bp_police::career::Career::load(p) {
                Ok(c) => {
                    tracing::info!(
                        "police: career {} (bounty {}, rival #{}, {} escapes)",
                        p.display(),
                        c.bounty,
                        c.current_rival().map_or(0, |r| r.rank),
                        c.pursuits_escaped
                    );
                    Some((c, p.clone()))
                }
                Err(e) => {
                    tracing::warn!("police: career save {} unreadable ({e:#}); not overwriting it, career disabled", p.display());
                    None
                }
            },
            None => None,
        };
        // the career sets the starting heat and MW's escalation bin unless given on the command line
        let (start_heat, career_bin) = match &career {
            Some((c, _)) if cfg.start_heat <= 1.0 && cfg.career_bin == 0 => {
                (c.base_heat(), c.career_bin())
            }
            _ => (cfg.start_heat, cfg.career_bin),
        };
        let asset = encode_vehicle_id(
            &cfg.vehicle
                .trim_start_matches("VEH_")
                .trim_end_matches("_GR.BIN")
                .to_ascii_uppercase(),
        )
        .context("bad --police-car name")?;
        traffic.set_police_roads(sections.clone(), lookup.clone());
        let warm = Instant::now();
        traffic
            .prewarm_police(asset)
            .with_context(|| format!("police car {} cannot be built", cfg.vehicle))?;
        tracing::info!(
            "police: {} prewarmed in {:.1} ms",
            cfg.vehicle,
            warm.elapsed().as_secs_f64() * 1000.0
        );
        let mut director = PursuitDirector::new(
            tuning,
            DirectorConfig {
                start_heat: start_heat.max(1.0),
                max_heat: cfg.max_heat.max(start_heat).max(1.0),
                seed: cfg.seed,
                career_bin,
                spikes: cfg.spikes,
                ..Default::default()
            },
        );
        if cfg.start_now {
            director.force_start();
        }
        Ok(Self {
            stats: PoliceStats::default(),
            career,
            results_banked: 0,
            director,
            graph: AiSectionGraph::new(sections, lookup),
            asset,
            strips: Vec::new(),
            overlay: cfg.overlay,
            tick_ms: (0.0, 0.0),
            host_ms: (0.0, 0.0),
            radar_player: (Vec3::ZERO, Vec3::Z),
            radar_units: Vec::new(),
            last: None,
            banner: None,
            takeout: None,
            since_cop_takeout: f32::MAX,
            log_tick: 0,
            trail: bp_police::trail::Trail::new(),
            tailing: Default::default(),
            radio: Default::default(),
            pursuit_started: None,
            opening_patrol_tries: if cfg.opening_patrol {
                OPENING_PATROL_TRIES
            } else {
                0
            },
        })
    }

    pub fn force_start(&mut self) {
        self.director.force_start();
    }

    pub fn rearm(&mut self) {
        self.director.rearm();
    }

    pub fn results(&self) -> &[bp_police::director::PursuitResult] {
        &self.director.results
    }

    pub fn state(&self) -> PursuitState {
        self.director.state.state
    }

    /// One fixed tick, after the traffic (and police cars) have been stepped.
    #[allow(clippy::too_many_arguments)]
    pub fn tick(
        &mut self,
        dt: f32,
        player: &mut vehicle_sim::any_car::AnyCar,
        ground: &collision_bp::CollisionWorld,
        camera: Option<(Vec3, Vec3)>,
        world: &mut bp_runtime::World,
        traffic: &mut Preview,
    ) {
        let started = Instant::now();
        let mut views = traffic.police_views();
        // a cop that left the world (fell off an unbarriered edge or through a gap: falling fast with no
        // surface below) is lost: removed without bounty, as MW's cop manager drops cars that leave the
        // drivable world. The existing off-road-loss rule only covers rigid-body rivals, not driven cars.
        views.retain(|v| {
            let falling = v.velocity.y < -15.0
                && ground
                    .raycast((v.position + Vec3::Y).to_array(), [0., -1., 0.], 40.0)
                    .is_none();
            if falling || v.position.y < -500.0 {
                tracing::warn!(
                    "police: unit {} left the world at {:.0?} (falling {:.0} m/s); removed",
                    v.unit,
                    v.position,
                    -v.velocity.y
                );
                self.stats.lost_units += 1;
                traffic.remove_police(v.unit, world);
                self.director.spawn_failed(v.unit);
                false
            } else {
                true
            }
        });
        let pos = player.pos();
        let vel = player.lin_vel();
        if self.opening_patrol_tries > 0 && self.director.state.state == PursuitState::Idle {
            self.opening_patrol_tries -= 1;
            if self.place_opening_patrol(
                pos,
                Mat3::from_quat(player.rot()).z_axis,
                ground,
                world,
                traffic,
            ) {
                self.opening_patrol_tries = 0;
            }
        }
        let forward = Mat3::from_quat(player.rot()).z_axis;
        let crashing = player.faithful().is_some_and(|c| c.crash.crashing);
        let perp = PerpSnapshot {
            position: pos,
            velocity: vel,
            forward,
            speed: vel.dot(forward),
            crashing,
            section: self.graph.lookup.nearest(pos),
        };
        let units: Vec<UnitSnapshot> = views.iter().map(snapshot).collect();
        for v in views.iter().filter(|v| v.velocity.length() > 110.0) {
            self.stats.speed_anomalies += 1;
            if self.stats.speed_anomalies <= 20 {
                tracing::warn!("police: unit {} at {:.0?} moving {:.0} m/s (crashing {}, wrecked {}) - physics anomaly", v.unit, v.position, v.velocity.length(), v.crashing, v.wrecked);
            }
        }

        // this tick's player contacts with police cars, and traffic the player hit (runtime collision events)
        let tick = world.tick();
        let player_word = bp_runtime::PLAYER.word();
        let mut contacts = Vec::new();
        let mut traffic_hits = 0;
        for ev in world.events().iter().filter(|e| e.tick == tick) {
            if let bp_runtime::Event::VehicleCollision(c) | bp_runtime::Event::HeavyCollision(c) =
                &ev.event
            {
                let other = if c.a == player_word {
                    c.b
                } else if c.b == Some(player_word) {
                    Some(c.a)
                } else {
                    None
                };
                if let Some(other) = other {
                    if let Some(v) = views.iter().find(|v| v.entity.word() == other) {
                        contacts.push(v.unit);
                    } else if bp_runtime::EntityId::from_word(other).owner()
                        == bp_runtime::EntityType::TrafficVehicle as u8
                    {
                        traffic_hits += 1;
                    }
                }
            }
        }
        contacts.sort_unstable();
        contacts.dedup();

        // spike strips: the player's tyres (and any cop's) over a strip are punctured
        let mut spikes_hit = false;
        for s in &mut self.strips {
            s.age += dt;
            let p = &s.placement;
            if let Some(car) = player.faithful_mut() {
                for w in vehicle_sim::spikes::spike_strip_hits(car, p.centre, p.along, p.length, dt)
                {
                    if car.puncture_wheel(w) {
                        spikes_hit = true;
                        self.stats.punctures += 1;
                        tracing::info!(
                            "police: player tyre {w} punctured by the roadblock {} spike strip",
                            p.roadblock
                        );
                    }
                }
            }
            traffic.police_spike_hits(p.centre, p.along, p.length, dt);
        }
        self.strips.retain(|s| s.age < STRIP_LIFETIME);

        let sight = GroundSight(ground);
        let visible = |p: Vec3| -> bool {
            let Some((eye, look)) = camera else {
                return p.distance(pos) < 150.0;
            };
            let to = p - eye;
            let d = to.length();
            if d < 40.0 {
                return true;
            }
            if d > 600.0 || to.dot(look) < d * 0.5 {
                return false;
            }
            ground
                .raycast((eye).to_array(), (to / d).to_array(), d - 2.0)
                .is_none()
        };
        let ai_started = Instant::now();
        // MW `GInfractionManager::kInfraction_HitAndRun`: hitting a civilian car is an infraction a cop who sees it acts on
        let out = self.director.tick(DirectorInput {
            dt,
            perp,
            units: &units,
            road: &self.graph,
            los: &sight,
            visible: &visible,
            infraction: traffic_hits > 0,
            contacts: &contacts,
            traffic_hits,
            spikes_hit,
        });

        let ai_ms = ai_started.elapsed().as_secs_f32() * 1000.0;
        self.tick_ms = (
            self.tick_ms.0 * 0.98 + ai_ms * 0.02,
            self.tick_ms.1.max(ai_ms),
        );
        let live_now = self.director.state.state.is_live();
        for (unit, mut req) in out.spawns {
            // DESIGN: a chase reinforcement enters on the player's own line behind them, out of the chase camera's
            // view, and runs them down from behind (MW places it ahead and to the side; the chase felt like an ambush)
            if live_now && req.roadblock.is_none() && req.goal != bp_police::Goal::HeadOnRam {
                if let Some((at, dir)) = CHASE_SPAWN_BEHIND
                    .iter()
                    .find_map(|&d| self.trail.behind(pos, d).filter(|(p, _)| !visible(*p)))
                {
                    req.position = at;
                    req.forward = dir;
                    req.speed = vel.length().min(90.0);
                }
            }
            // stand the car on the road surface under the requested point; the section height is the
            // road's own, so search just above it (from high up the ray would land on a bridge overhead)
            let mut at = req.position;
            match road_surface(ground, at) {
                Some(p) => at = p + Vec3::Y * 0.05,
                None => {
                    tracing::warn!("police: no road surface under unit {unit}'s spawn point {at:.0?}; not placed");
                    self.stats.failed_spawns += 1;
                    self.director.spawn_failed(unit);
                    continue;
                }
            }
            match traffic.spawn_police(
                unit,
                self.asset,
                at,
                req.forward,
                req.speed,
                req.roadblock.is_some(),
                world,
            ) {
                Ok(_) => {
                    self.stats.spawned += 1;
                    if bp_police::support::is_heavy_kind(&req.kind) {
                        traffic.set_police_heavy(unit, true);
                        tracing::info!(
                            "police: unit {unit} is heavy support ({}, {:?})",
                            req.kind,
                            req.goal
                        );
                    }
                }
                Err(e) => {
                    self.stats.failed_spawns += 1;
                    tracing::warn!(
                        "police: unit {unit} ({}) could not be placed at {at:.0?}: {e:#}",
                        req.kind
                    );
                    self.director.spawn_failed(unit);
                }
            }
        }
        for unit in &out.despawns {
            if traffic.remove_police(*unit, world) {
                self.stats.despawned += 1;
                tracing::info!("police: unit {unit} despawned (out of sight)");
            }
        }
        // only a line the player drove: not a crash tumble or a fall
        if !crashing {
            self.trail.push(pos);
        }
        let live = self.director.state.state.is_live();
        let fury = bp_police::tuning::fury(self.last.as_ref().map_or(1, |d| d.heat_level));
        for (unit, order) in &out.orders {
            let mut order = *order;
            if live && tails(order.goal) {
                if let Some(v) = views
                    .iter()
                    .find(|v| v.unit == *unit && !v.wrecked && !v.crashing)
                {
                    let reach = if self.tailing.contains(unit) {
                        bp_police::trail::KEEP
                    } else {
                        bp_police::trail::JOIN
                    };
                    match self.trail.follow(
                        v.position,
                        v.forward,
                        v.speed,
                        pos,
                        vel.dot(forward),
                        reach,
                        fury,
                    ) {
                        Some(f) => {
                            self.tailing.insert(*unit);
                            order.target = f.target;
                            order.desired_speed = f.desired_speed;
                            order.boost = f.boost;
                            order.direct = true;
                            order.aggression = order.aggression.max(0.6);
                        }
                        None => {
                            self.tailing.remove(unit);
                        }
                    }
                }
            } else {
                self.tailing.remove(unit);
            }
            traffic.set_police_order(*unit, order);
        }
        for mut p in out.spike_strips {
            // the strip lies on the road surface (the section height is only approximate)
            if let Some(surface) = road_surface(ground, p.centre) {
                p.centre = surface;
            }
            tracing::info!(
                "police: spike strip for roadblock {} at {:.0?}",
                p.roadblock,
                p.centre
            );
            self.strips.push(Strip {
                placement: p,
                age: 0.0,
            });
            self.stats.spike_strips += 1;
        }
        self.stats.contact_ticks += u32::from(!contacts.is_empty());
        self.stats.max_units = self
            .stats
            .max_units
            .max(units.iter().filter(|u| !u.wrecked).count());
        for e in &out.events {
            match e {
                PursuitEvent::StateChanged { .. }
                | PursuitEvent::HeatChanged { .. }
                | PursuitEvent::RoadblockRammed { .. }
                | PursuitEvent::Busted
                | PursuitEvent::Escaped { .. }
                | PursuitEvent::SpikesHit => {
                    self.stats.timeline.push((tick, format!("{e:?}")));
                }
                PursuitEvent::RoadblockPlaced { .. } => {
                    self.stats.roadblocks += 1;
                    self.stats.timeline.push((tick, format!("{e:?}")));
                }
                PursuitEvent::UnitDestroyed { .. } => self.stats.destroyed += 1,
                PursuitEvent::CopTakenOut {
                    bounty, multiplier, ..
                } => {
                    let bonus = if *multiplier > 1 {
                        format!("  X{multiplier}")
                    } else {
                        String::new()
                    };
                    self.takeout =
                        Some((format!("COP TAKEN OUT  +{bounty}{bonus}"), TAKEOUT_SHOWN));
                    self.since_cop_takeout = 0.0;
                }
                _ => {}
            }
            match e {
                PursuitEvent::StateChanged {
                    to: PursuitState::Busted,
                    ..
                } => self.banner = Some(("BUSTED".into(), 5.0)),
                PursuitEvent::Escaped { bounty, .. } => {
                    self.banner = Some((format!("EVADED  BOUNTY {bounty}"), 5.0))
                }
                PursuitEvent::StateChanged {
                    to: PursuitState::Detected,
                    ..
                } => self.banner = Some(("PURSUIT".into(), 2.5)),
                PursuitEvent::Dispatched {
                    kind,
                    count,
                    reason,
                } => tracing::info!("police: dispatch {count} x {kind} ({reason})"),
                PursuitEvent::BackupCalled => tracing::info!("police: backup called"),
                PursuitEvent::FormationStarted { kind, units } => {
                    tracing::info!("police: formation {kind:?} with units {units:?}")
                }
                _ => {}
            }
        }
        // finished pursuits go into the career save
        while self.results_banked < self.director.results.len() {
            let r = self.director.results[self.results_banked].clone();
            self.results_banked += 1;
            if let Some((career, path)) = &mut self.career {
                for ev in career.record_pursuit(&r) {
                    tracing::info!("police career: {ev:?}");
                    self.stats.timeline.push((tick, format!("career {ev:?}")));
                }
                if let Err(e) = career.save(path) {
                    tracing::warn!("police: career save failed: {e:#}");
                }
            }
        }
        if let Some((_, t)) = &mut self.banner {
            *t -= dt;
            if *t <= 0.0 {
                self.banner = None;
            }
        }
        self.since_cop_takeout += dt;
        if let Some((_, t)) = &mut self.takeout {
            *t -= dt;
            if *t <= 0.0 {
                self.takeout = None;
            }
        }
        // a busted player is held still while the banner shows
        if self.director.state.state == PursuitState::Busted {
            if let Some(car) = player.faithful_mut() {
                car.controls = vehicle_sim::car::Controls {
                    brake: 1.0,
                    handbrake: true,
                    ..Default::default()
                };
            }
        }
        let ms = started.elapsed().as_secs_f32() * 1000.0;
        self.host_ms = (self.host_ms.0 * 0.98 + ms * 0.02, self.host_ms.1.max(ms));
        self.last = Some(self.director.debug_view());
        let heat = self.last.as_ref().map_or(1, |d| d.heat_level);
        let radio_units: Vec<(bp_police::UnitId, bool)> = views
            .iter()
            .filter(|v| !v.wrecked)
            .map(|v| (v.unit, v.in_roadblock))
            .collect();
        self.radio.tick(
            dt,
            &out.events,
            heat,
            &radio_units,
            traffic_hits,
            self.director.state.state,
        );
        let started = out.events.iter().any(|e| {
            matches!(
                e,
                bp_police::PursuitEvent::StateChanged {
                    from: PursuitState::Idle | PursuitState::Detected,
                    to: PursuitState::Active
                }
            )
        });
        if started {
            // the spotter: the nearest cop still in the chase
            self.pursuit_started = views
                .iter()
                .filter(|v| !v.wrecked && !v.crashing)
                .min_by(|a, b| {
                    a.position
                        .distance_squared(pos)
                        .total_cmp(&b.position.distance_squared(pos))
                })
                .map(|v| (v.unit, v.position, v.forward));
        }
        self.radar_player = (pos, forward);
        self.radar_units = units
            .iter()
            .map(|u| (u.id, u.position, u.wrecked || u.crashing))
            .collect();
        self.log_tick += 1;
        if self.log_tick % 600 == 0 {
            let d = self.last.as_ref().unwrap();
            tracing::info!("police: {:?} heat {:.2} bounty {} units {} seeing {} bust {:.1} cpu {:.3} ms (max {:.3})", d.state, d.heat, d.bounty, units.len(), d.seeing, d.bust_timer, self.tick_ms.0, self.tick_ms.1);
        }
    }

    /// Whether a police pursuit (or cooldown/evasion) is currently active.
    pub fn is_pursuit_active(&self) -> bool {
        self.last
            .as_ref()
            .is_some_and(|d| d.state != PursuitState::Idle)
    }

    /// World positions of live (non-wrecked) police cruisers for display on the circular minimap.
    pub fn active_cop_positions(&self) -> Vec<Vec3> {
        self.radar_units
            .iter()
            .filter(|(_, _, dead)| !*dead)
            .map(|(_, pos, _)| *pos)
            .collect()
    }

    /// Sleek frosted-glass pursuit HUD (top-center Heat / Bounty / status bar + pursuit banners).
    /// On Android all developer debug overlays are suppressed; on desktop F9 still toggles the AI debug overlay.
    pub fn append_hud_shapes(
        &self,
        out: &mut Vec<renderer::hud::HudShape>,
        aspect: f32,
        time: f32,
    ) {
        use crate::hud::{append_shapes_text, shapes_text_width, Align};
        use renderer::hud::HudShape;

        let Some(d) = &self.last else { return };
        let a = aspect.max(0.5);

        // Big pursuit outcome banner (BUSTED / ESCAPED)
        if let Some((text, _)) = &self.banner {
            let busted = text == "BUSTED";
            let accent = if busted {
                [1.0, 0.24, 0.20, 0.96]
            } else {
                [0.28, 0.82, 1.0, 0.96]
            };
            let text_h = 0.056;
            let tw = shapes_text_width(text, text_h, a);
            let pad_x = 0.060 / a;
            let x0 = 0.5 - tw * 0.5 - pad_x;
            let x1 = 0.5 + tw * 0.5 + pad_x;
            let y0 = 0.285;
            let y1 = 0.395;
            out.push(HudShape::RoundedRect {
                x0,
                y0,
                x1,
                y1,
                radius: 0.024,
                aspect: a,
                top: [0.04, 0.06, 0.10, 0.84],
                bottom: [0.015, 0.022, 0.04, 0.92],
            });
            out.push(HudShape::RoundedStroke {
                x0,
                y0,
                x1,
                y1,
                radius: 0.024,
                thickness: 0.005,
                aspect: a,
                top: accent,
                bottom: [accent[0], accent[1], accent[2], 0.45],
            });
            append_shapes_text(
                out,
                text,
                0.5,
                y0 + (y1 - y0 - text_h) * 0.5,
                text_h,
                a,
                accent,
                Align::Centre,
                true,
            );
        }

        // Cop takeout caption pill
        if let Some((text, _)) = &self.takeout {
            let text_h = 0.027;
            let tw = shapes_text_width(text, text_h, a);
            let pad_x = 0.036 / a;
            let x0 = 0.5 - tw * 0.5 - pad_x;
            let x1 = 0.5 + tw * 0.5 + pad_x;
            let y0 = 0.195;
            let y1 = 0.248;
            out.push(HudShape::RoundedRect {
                x0,
                y0,
                x1,
                y1,
                radius: 0.016,
                aspect: a,
                top: [0.05, 0.09, 0.16, 0.80],
                bottom: [0.02, 0.04, 0.08, 0.88],
            });
            out.push(HudShape::RoundedStroke {
                x0,
                y0,
                x1,
                y1,
                radius: 0.016,
                thickness: 0.0034,
                aspect: a,
                top: [0.40, 0.78, 1.0, 0.75],
                bottom: [0.24, 0.55, 0.96, 0.40],
            });
            append_shapes_text(
                out,
                text,
                0.5,
                y0 + (y1 - y0 - text_h) * 0.5,
                text_h,
                a,
                [0.96, 0.98, 1.0, 1.0],
                Align::Centre,
                true,
            );
        }

        // Active pursuit top-center bar
        if d.state != PursuitState::Idle {
            let pw = (0.64 / a).clamp(0.27, 0.46);
            let x0 = 0.5 - pw * 0.5;
            let x1 = 0.5 + pw * 0.5;
            let y0 = 0.026;
            let y1 = 0.104;
            let busting = d.bust_timer > 0.05;
            let cooldown = matches!(d.state, PursuitState::Searching | PursuitState::Cooldown);
            let evading = d.state == PursuitState::Evading;

            let (accent_top, status_col) = if busting {
                let p = 0.65 + 0.35 * (time * 12.0).sin();
                ([1.0, 0.20 * p, 0.18 * p, 0.96], [1.0, 0.34, 0.28, 1.0])
            } else if cooldown {
                ([1.0, 0.76, 0.22, 0.90], [1.0, 0.84, 0.36, 1.0])
            } else if evading {
                ([0.28, 0.90, 1.0, 0.92], [0.45, 0.94, 1.0, 1.0])
            } else {
                let flash = (time * 6.5).sin() >= 0.0;
                if flash {
                    ([1.0, 0.26, 0.22, 0.92], [1.0, 0.42, 0.38, 1.0])
                } else {
                    ([0.24, 0.60, 1.0, 0.92], [0.48, 0.76, 1.0, 1.0])
                }
            };

            // Frosted dark glass pill
            out.push(HudShape::RoundedRect {
                x0: x0 - 0.002 / a,
                y0: y0 + 0.003,
                x1: x1 + 0.002 / a,
                y1: y1 + 0.007,
                radius: 0.022,
                aspect: a,
                top: [0.0, 0.0, 0.0, 0.28],
                bottom: [0.0, 0.0, 0.0, 0.40],
            });
            out.push(HudShape::RoundedRect {
                x0,
                y0,
                x1,
                y1,
                radius: 0.019,
                aspect: a,
                top: [0.05, 0.075, 0.12, 0.76],
                bottom: [0.02, 0.03, 0.055, 0.86],
            });
            // Top accent glow line
            out.push(HudShape::RoundedRect {
                x0: x0 + 0.018 / a,
                y0: y0 + 0.002,
                x1: x1 - 0.018 / a,
                y1: y0 + 0.0065,
                radius: 0.0025,
                aspect: a,
                top: accent_top,
                bottom: accent_top,
            });
            out.push(HudShape::RoundedStroke {
                x0,
                y0,
                x1,
                y1,
                radius: 0.019,
                thickness: 0.0034,
                aspect: a,
                top: [accent_top[0], accent_top[1], accent_top[2], 0.55],
                bottom: [accent_top[0], accent_top[1], accent_top[2], 0.22],
            });

            // Heat badge (left)
            let pad_x = 0.022 / a;
            let heat_text = format!("HEAT {}", d.heat_level);
            let hbw = shapes_text_width(&heat_text, 0.019, a) + 0.026 / a;
            let hbx0 = x0 + pad_x;
            let hbx1 = hbx0 + hbw;
            out.push(HudShape::RoundedRect {
                x0: hbx0,
                y0: y0 + 0.015,
                x1: hbx1,
                y1: y0 + 0.049,
                radius: 0.010,
                aspect: a,
                top: [0.88, 0.22, 0.14, 0.85],
                bottom: [0.58, 0.10, 0.08, 0.90],
            });
            append_shapes_text(
                out,
                &heat_text,
                (hbx0 + hbx1) * 0.5,
                y0 + 0.023,
                0.019,
                a,
                [1.0, 0.96, 0.92, 1.0],
                Align::Centre,
                false,
            );

            // Bounty readout (center)
            let bounty_str = format!("${}", format_thousands(d.bounty as u64));
            append_shapes_text(
                out,
                &bounty_str,
                0.5,
                y0 + 0.021,
                0.023,
                a,
                [0.98, 0.96, 0.88, 1.0],
                Align::Centre,
                true,
            );

            // Status label (right)
            let status_text = if busting {
                format!("BUST {:.0}%", d.bust_meter.clamp(0.0, 1.0) * 100.0)
            } else if cooldown {
                format!("COOL {:.0}S", d.cooldown_remaining.max(0.0))
            } else if evading {
                "EVADING".to_string()
            } else {
                format!("{} COPS", d.engaged.max(d.units.len()))
            };
            append_shapes_text(
                out,
                &status_text,
                x1 - pad_x,
                y0 + 0.023,
                0.0185,
                a,
                status_col,
                Align::Right,
                true,
            );

            // Bottom progress strip (bust meter / evade meter / cooldown bar / active siren sweep)
            let bx0 = x0 + pad_x;
            let bx1 = x1 - pad_x;
            let by0 = y1 - 0.020;
            let by1 = y1 - 0.011;
            let bw = bx1 - bx0;
            out.push(HudShape::RoundedRect {
                x0: bx0,
                y0: by0,
                x1: bx1,
                y1: by1,
                radius: 0.0045,
                aspect: a,
                top: [0.10, 0.13, 0.18, 0.86],
                bottom: [0.05, 0.07, 0.10, 0.88],
            });
            let (fill_frac, fill_col) = if busting {
                (d.bust_meter.clamp(0.0, 1.0), [1.0, 0.26, 0.20, 0.96])
            } else if evading {
                (d.evade_level.clamp(0.0, 1.0), [0.30, 0.92, 1.0, 0.95])
            } else if cooldown {
                (
                    (1.0 - (d.cooldown_remaining / 20.0).clamp(0.0, 1.0)),
                    [1.0, 0.78, 0.22, 0.94],
                )
            } else {
                // Active pursuit: red/blue heat bar proportional to heat fraction
                (((d.heat - 1.0) / 4.0).clamp(0.15, 1.0), accent_top)
            };
            if fill_frac > 0.01 {
                out.push(HudShape::RoundedRect {
                    x0: bx0,
                    y0: by0,
                    x1: bx0 + bw * fill_frac,
                    y1: by1,
                    radius: 0.0045,
                    aspect: a,
                    top: fill_col,
                    bottom: [fill_col[0] * 0.75, fill_col[1] * 0.75, fill_col[2] * 0.75, fill_col[3]],
                });
            }
        }

        // Desktop-only developer overlay (F9); completely stripped on Android
        #[cfg(not(target_os = "android"))]
        if self.overlay {
            let mut quads = Vec::new();
            self.append_debug_overlay(&mut quads, d);
            out.extend(quads.into_iter().map(HudShape::Quad));
        }
    }

    #[cfg(not(target_os = "android"))]
    fn append_debug_overlay(&self, quads: &mut Vec<renderer::hud::HudQuad>, d: &DebugView) {
        use crate::hud::{append_text, Align};
        const CELL: f32 = 0.0019;
        const WHITE: [f32; 4] = [1.0, 1.0, 1.0, 1.0];
        let mut lines = vec![
            format!("POLICE AI  TUNING {}", d.tuning_source),
            format!(
                "STATE {:?} {:.1}S  HEAT {:.2}  BOUNTY {}",
                d.state, d.time_in_state, d.heat, d.bounty
            ),
            format!(
                "SEEN {:.1}S AGO  SEEING {}  ENGAGED {}",
                d.time_since_seen.max(0.0),
                d.seeing,
                d.engaged
            ),
            format!(
                "BUST {:.2}S  EVADE {:.2}  COOLDOWN {:.1}",
                d.bust_timer, d.evade_level, d.cooldown_remaining
            ),
            format!(
                "LAST KNOWN {}",
                d.last_known
                    .map_or("-".to_string(), |p| format!("{:.0} {:.0}", p.x, p.z))
            ),
            format!(
                "SPAWN {:.1}S  BACKUP {:.1}S  BUDGET {}",
                d.spawn_timer, d.backup_timer, d.budget
            ),
            format!(
                "FORMATION {}",
                d.formation
                    .map_or("-".to_string(), |(k, t)| format!("{k:?} {t:.0}S"))
            ),
            format!(
                "AI CPU {:.3} MS (MAX {:.3})  HOST {:.3} (MAX {:.3})",
                self.tick_ms.0, self.tick_ms.1, self.host_ms.0, self.host_ms.1
            ),
        ];
        for (id, goal, target, speed) in d.units.iter().take(12) {
            lines.push(format!(
                "U{id} {goal:?} -> {:.0} {:.0} @ {:.0}",
                target.x, target.z, speed
            ));
        }
        for (id, centre, n, spikes) in &d.roadblocks {
            lines.push(format!(
                "ROADBLOCK {id} AT {:.0} {:.0}  CARS {n}{}",
                centre.x,
                centre.z,
                if *spikes { " SPIKES" } else { "" }
            ));
        }
        for (i, l) in lines.iter().enumerate() {
            append_text(
                quads,
                l,
                0.015,
                0.16 + i as f32 * CELL * 22.0,
                CELL,
                WHITE,
                Align::Left,
                i == 0,
            );
        }
        self.append_radar(quads, d);
    }

    /// Debug overlay and pursuit HUD.
    pub fn append_hud(&self, quads: &mut Vec<renderer::hud::HudQuad>) {
        use crate::hud::{append_text, Align};
        const CELL: f32 = 0.0019;
        const WHITE: [f32; 4] = [1.0, 1.0, 1.0, 1.0];
        const RED: [f32; 4] = [1.0, 0.25, 0.2, 1.0];
        const BLUE: [f32; 4] = [0.4, 0.6, 1.0, 1.0];
        let Some(d) = &self.last else { return };
        if let Some((text, _)) = &self.banner {
            append_text(
                quads,
                text,
                0.5,
                0.32,
                CELL * 4.0,
                if text == "BUSTED" { RED } else { BLUE },
                Align::Centre,
                true,
            );
        }
        if let Some((text, _)) = &self.takeout {
            append_text(
                quads,
                text,
                0.5,
                0.22,
                CELL * 2.2,
                WHITE,
                Align::Centre,
                true,
            );
        }
        if d.state != PursuitState::Idle {
            append_text(
                quads,
                &format!("HEAT {}   BOUNTY {}", d.heat_level, d.bounty),
                0.5,
                0.06,
                CELL * 1.6,
                WHITE,
                Align::Centre,
                true,
            );
            let meter = match d.state {
                PursuitState::Searching | PursuitState::Cooldown => {
                    format!("COOLDOWN {:.0}", d.cooldown_remaining)
                }
                PursuitState::Evading => "EVADING".to_string(),
                _ if d.bust_timer > 0.05 => {
                    format!("BUSTING {:.0}%", d.bust_meter.max(0.0) * 100.0)
                }
                s => format!("{s:?}").to_uppercase(),
            };
            append_text(
                quads,
                &meter,
                0.5,
                0.10,
                CELL * 1.3,
                if d.bust_timer > 0.05 { RED } else { BLUE },
                Align::Centre,
                false,
            );
        }
        #[cfg(target_os = "android")]
        {
            let _ = d;
            return;
        }
        #[cfg(not(target_os = "android"))]
        if !self.overlay {
            return;
        }
        #[cfg(not(target_os = "android"))]
        self.append_debug_overlay(quads, d);
    }

    #[cfg(not(target_os = "android"))]
    /// Top-down AI radar (player-heading up, 500 m across): each cop coloured by goal with a trail of
    /// dots to its navigation target, the last known position (red) and roadblocks (orange).
    fn append_radar(&self, quads: &mut Vec<renderer::hud::HudQuad>, d: &DebugView) {
        use renderer::hud::HudQuad;
        const CX: f32 = 0.88;
        const CY: f32 = 0.70;
        const HALF: f32 = 0.10;
        const RANGE: f32 = 250.0;
        let (pos, fwd) = self.radar_player;
        let f = glam::Vec2::new(fwd.x, fwd.z).normalize_or(glam::Vec2::Y);
        let r = glam::Vec2::new(f.y, -f.x);
        // screen aspect: y spans less of the picture than x for the same proportion
        let project = |p: Vec3| -> Option<(f32, f32)> {
            let d2 = glam::Vec2::new(p.x - pos.x, p.z - pos.z);
            let (x, y) = (d2.dot(r) / RANGE, d2.dot(f) / RANGE);
            (x.abs() <= 1.0 && y.abs() <= 1.0).then(|| (CX + x * HALF * 0.5625, CY - y * HALF))
        };
        let dot = |quads: &mut Vec<HudQuad>, p: Vec3, size: f32, c: [f32; 4]| {
            if let Some((x, y)) = project(p) {
                quads.push(HudQuad::flat(
                    x - size * 0.5625,
                    y - size,
                    x + size * 0.5625,
                    y + size,
                    c,
                ));
            }
        };
        quads.push(HudQuad::flat(
            CX - HALF * 0.5625,
            CY - HALF,
            CX + HALF * 0.5625,
            CY + HALF,
            [0.0, 0.0, 0.0, 0.55],
        ));
        let colour = |g: bp_police::Goal| -> [f32; 4] {
            use bp_police::Goal::*;
            match g {
                Pursuit => [0.3, 0.5, 1.0, 1.0],
                Intercept => [0.2, 0.9, 0.9, 1.0],
                Ram => [1.0, 0.2, 0.2, 1.0],
                BoxIn => [1.0, 0.4, 1.0, 1.0],
                BlockRoute => [1.0, 0.6, 0.1, 1.0],
                Search | Investigate => [1.0, 1.0, 0.3, 1.0],
                Recover | Regroup => [0.6, 0.6, 0.6, 1.0],
                _ => [0.8, 0.8, 0.8, 1.0],
            }
        };
        for (_, centre, _, _) in &d.roadblocks {
            dot(quads, *centre, 0.006, [1.0, 0.55, 0.0, 1.0]);
        }
        if let Some(lk) = d.last_known {
            dot(quads, lk, 0.005, [1.0, 0.1, 0.1, 1.0]);
        }
        for (id, at, dead) in &self.radar_units {
            let goal = d.units.iter().find(|u| u.0 == *id);
            let c = if *dead {
                [0.35, 0.35, 0.35, 1.0]
            } else {
                goal.map_or([0.8, 0.8, 0.8, 1.0], |g| colour(g.1))
            };
            if let Some((_, _, target, _)) = goal.filter(|_| !*dead) {
                for k in 1..8 {
                    dot(
                        quads,
                        at.lerp(*target, k as f32 / 8.0),
                        0.0012,
                        [c[0], c[1], c[2], 0.6],
                    );
                }
            }
            dot(quads, *at, 0.004, c);
        }
        dot(quads, pos, 0.005, [1.0, 1.0, 1.0, 1.0]);
    }
}

/// The drivable surface at a point whose height is only approximately known (AI section heights): the
/// upward-facing hit nearest `p.y` among rays cast from 3, 8 and 15 m above it.
fn road_surface(ground: &collision_bp::CollisionWorld, p: Vec3) -> Option<Vec3> {
    [3.0f32, 8.0, 15.0]
        .iter()
        .filter_map(|&up| ground.raycast((p + Vec3::Y * up).to_array(), [0., -1., 0.], up + 10.0))
        .filter(|h| h.normal[1] > 0.7)
        .map(|h| Vec3::from(h.point))
        .min_by(|a, b| (a.y - p.y).abs().total_cmp(&(b.y - p.y).abs()))
}

fn snapshot(v: &PoliceView) -> UnitSnapshot {
    UnitSnapshot {
        id: v.unit,
        position: v.position,
        velocity: v.velocity,
        forward: v.forward,
        speed: v.speed,
        crashing: v.crashing,
        wrecked: v.wrecked,
        stuck_time: v.stuck_time,
        section: v.section,
        lights_on: v.lights,
        in_roadblock: v.in_roadblock,
    }
}

/// AI sections for an authored world (Aster Bay): `bp_police::road_build` over its road network.
pub(crate) fn authored_sections(
    net: &bp_world::authored::RoadNetwork,
) -> (Arc<Vec<bp_ai::AiSection>>, Arc<bp_ai::SectionLookup>) {
    let nodes: Vec<Vec3> = net.nodes.iter().map(|n| Vec3::from(n.position_m)).collect();
    let edges: Vec<bp_police::road_build::PolyEdge> = net
        .edges
        .iter()
        .map(|e| bp_police::road_build::PolyEdge {
            from: e.from_node,
            to: e.to_node,
            points: e.polyline_m.iter().copied().map(Vec3::from).collect(),
            width: e.width_m.max(6.0),
            shortcut: e.shortcut,
            speed_class: (e.design_speed_kmh / 20.0).clamp(0.0, 15.0) as u8,
        })
        .collect();
    let built = bp_police::road_build::sections_from_network(&nodes, &edges, 20.0);
    tracing::info!(
        "police: {} AI sections built from the authored network ({} nodes, {} edges)",
        built.sections.len(),
        nodes.len(),
        edges.len()
    );
    let lookup = bp_ai::SectionLookup::new(&built.sections);
    (Arc::new(built.sections), Arc::new(lookup))
}

/// DESIGN: how far back along the player's line (m) a chase reinforcement is placed, tried in order.
/// DESIGN: how long the "cop taken out" message stays on screen (s).
const TAKEOUT_SHOWN: f32 = 2.5;
const CHASE_SPAWN_BEHIND: [f32; 4] = [160.0, 130.0, 200.0, 100.0];

/// DESIGN: the opening patrol car stands this far (m) along the road ahead of the player, facing them; placing it is
/// retried for this many ticks (the road under a just-dropped car may not be known yet).
const OPENING_PATROL_AHEAD: f32 = 100.0;
const OPENING_PATROL_TRIES: u32 = 300;

impl PoliceHost {
    /// Put one patrol car on the road `OPENING_PATROL_AHEAD` ahead of the player, facing them, so the first thing the
    /// player meets is a cop that can spot them (the pursuit then starts the MW way, from a sighting).
    fn place_opening_patrol(
        &mut self,
        pos: Vec3,
        forward: Vec3,
        ground: &collision_bp::CollisionWorld,
        world: &mut bp_runtime::World,
        traffic: &mut Preview,
    ) -> bool {
        use bp_police::road::RoadGraph;
        let heading = glam::Vec2::new(forward.x, forward.z);
        let Some(start) = self.graph.nearest(pos) else {
            return false;
        };
        let path = bp_police::road::walk_forward(&self.graph, start, heading, OPENING_PATROL_AHEAD);
        let Some(&end) = path.last() else {
            return false;
        };
        let centre = self.graph.centre(end);
        if centre.distance(pos) < OPENING_PATROL_AHEAD * 0.6 {
            return false;
        }
        let Some(at) = road_surface(ground, centre) else {
            return false;
        };
        let facing = Vec3::new(pos.x - at.x, 0.0, pos.z - at.z).normalize_or(-forward);
        let unit = self.director.new_unit_id();
        match traffic.spawn_police(
            unit,
            self.asset,
            at + Vec3::Y * 0.05,
            facing,
            0.0,
            false,
            world,
        ) {
            Ok(_) => {
                self.stats.spawned += 1;
                tracing::info!(
                    "police: opening patrol unit {unit} placed {:.0} m ahead at {at:.0?}",
                    at.distance(pos)
                );
                true
            }
            Err(e) => {
                tracing::warn!("police: opening patrol could not be placed: {e:#}");
                false
            }
        }
    }
}

/// Goals whose unit tails along the player's driven line when it is on it (DESIGN): every chasing goal. Search,
/// patrol, roadblock duty, recovery and disengaging keep the director's own orders.
fn tails(goal: bp_police::Goal) -> bool {
    use bp_police::Goal::*;
    matches!(
        goal,
        Pursuit | Intercept | Ram | BoxIn | Support | Regroup | Investigate
    )
}

fn format_thousands(n: u64) -> String {
    let s = n.to_string();
    let mut out = String::with_capacity(s.len() + s.len() / 3);
    for (i, ch) in s.chars().enumerate() {
        let rem = s.len() - i;
        if i > 0 && rem % 3 == 0 {
            out.push(',');
        }
        out.push(ch);
    }
    out
}
