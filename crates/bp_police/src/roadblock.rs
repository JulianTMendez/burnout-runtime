//! `RoadblockManager`: MW's roadblock request, placement, passing and cleanup.
//!
//! SRC paths are relative to `nfsmw/src/Speed/Indep/Src/`.
//! - Request cadence: `AI/Common/AIPursuit.cpp:2459-2505` (`RequestRoadBlock`): 8 + rand(4) s
//!   cooldown (2482), probability (2486-2495), one-cycle latch (2484, 2500-2502), one roadblock per
//!   pursuit (2460, 2508-2510), support delay gate (2473).
//! - Latch and retry: `AI/Activities/AICopManager.cpp:1901-1918`: the request stays latched and
//!   `CreateRoadBlock` is retried every tick until it succeeds.
//! - Placement: `AICopManager.cpp:1100-1307` (`CreateRoadBlock`): 250 m ahead along the cookie trail
//!   (1101, 1128), rejected when not traffic-allowed, a junction, or shorter than 40 m (1135),
//!   `MinCopsForWidth` (1151-1152), spike roll (1196-1200), tightest setup that fits (1079-1096),
//!   layout (1208-1260), spike and barrier placement (1267-1297).
//! - Setups: `AI/Common/AIRoadBlockSetups.cpp` and `AI/AIRoadBlock.h:109-138`. Element x is across
//!   the road (scaled by `xScale`), z along it, angle in turns (`UMath.h:37, 43-49, 333-339`).
//! - Passing: `AICopManager.cpp:1977-1992`: the perp is past the block when the vector from the perp
//!   to the block centre has a negative dot with the block direction ("dodged").
//! - Cleanup: `AICopManager.cpp:1975-1976, 2014-2022` (detach when no cops remain).
//!
//! DESIGN: MW's roadblock direction (`mRoadBlockDir`) is the perp's direction of travel at the block,
//! so `facing` here follows that, not "toward the oncoming perp". MW's "dodged" event is a pass, not
//! a ram; a ram is detected here from contact (crashing units or perp near the block).
use crate::dispatch::{adjusted_cop_counts, nominal_cops, pick_weighted_kind, start_section, travel_dir, MAX_ACTIVE_COP_CARS};
use crate::rng::Rng;
use crate::road::{ground_dir, walk_forward, RoadGraph, SectionId};
use crate::tuning::{constants, HeatTuning};
use crate::types::{Goal, PerpSnapshot, PursuitEvent, PursuitState, SpawnRequest, SpikeStripPlacement, UnitId, UnitSnapshot};
use glam::{Vec2, Vec3};
use std::f32::consts::TAU;

/// SRC AIPursuit.cpp:2482: `mRoadBlockTimer = rand(4) + 8`.
const REQUEST_COOLDOWN_MIN: f32 = 8.0;
const REQUEST_COOLDOWN_JITTER: f32 = 4.0;
/// SRC AICopManager.cpp:1151 (`MinCopsForWidth`), indexed by `min(int(cr_width * 0.25), 6)`.
const MIN_COPS_FOR_WIDTH: [u32; 7] = [2, 2, 3, 3, 4, 4, 5];
/// DESIGN: a latched request that cannot be placed is dropped after this long.
const LATCH_TIMEOUT: f32 = 30.0;
/// DESIGN: a roadblock with no cars left (after this grace) is cleared.
const EMPTY_GRACE: f32 = 2.0;
/// DESIGN: a roadblock is cleared once the perp is this far (xz) from its centre.
/// DESIGN: an unpassed roadblock this old is cleared once the perp is far from it.
const STALE_AGE: f32 = 30.0;
const CLEANUP_DIST: f32 = 300.0;
/// DESIGN: contact radius for a ram (perp to block car, or perp to block centre).
const CONTACT_DIST: f32 = 15.0;
/// DESIGN: spike strip length (the host places it across the lane).
const SPIKE_STRIP_LENGTH: f32 = 6.0;

/// MW `RBElementType` (`AIRoadBlock.h:109-114`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ElementKind {
    Car,
    Barrier,
    SpikeStrip,
}

/// MW `RoadblockElement` (`AIRoadBlock.h:119-126`): `x` across, `z` along, `angle` in turns.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Element {
    pub kind: ElementKind,
    pub x: f32,
    pub z: f32,
    pub angle: f32,
}

/// MW `RoadblockSetup` (`AIRoadBlock.h:133-138`): the width it covers and the cars it needs.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Setup {
    pub min_width: f32,
    pub required_cars: u32,
    pub elements: &'static [Element],
}

const fn el(kind: ElementKind, x: f32, z: f32, angle: f32) -> Element {
    Element { kind, x, z, angle }
}

use ElementKind::{Barrier as B, Car as C, SpikeStrip as S};

/// SRC `RoadblockCandidateList` (AIRoadBlockSetups.cpp:4-165), terminator dropped.
pub static CAR_SETUPS: &[Setup] = &[
    Setup { min_width: 8.0, required_cars: 2, elements: &[el(C, -3.0, 0.0, 0.75), el(C, 2.0, -0.35, 0.27)] },
    Setup {
        min_width: 12.0,
        required_cars: 3,
        elements: &[el(C, -5.2, -2.0, 0.875), el(C, 0.0, -2.0, 0.12), el(C, 4.5, -1.0, 0.87), el(B, -2.9, 0.2, 0.48)],
    },
    Setup { min_width: 5.5, required_cars: 2, elements: &[el(C, -2.0, 0.0, 0.26), el(C, 2.0, 5.0, 0.48), el(B, 1.5, 1.7, 0.61)] },
    Setup { min_width: 6.5, required_cars: 2, elements: &[el(C, -2.0, 0.0, 0.75), el(C, 3.0, 4.0, 0.25), el(B, 1.5, 1.7, 0.61)] },
    Setup { min_width: 8.5, required_cars: 2, elements: &[el(C, -0.9, 0.0, 0.72), el(C, 4.0, -0.0, 0.32), el(B, -4.8, -0.8, 0.54)] },
    Setup {
        min_width: 15.0,
        required_cars: 4,
        elements: &[
            el(C, -5.0, 0.0, 0.71),
            el(C, 1.0, 0.0, 0.29),
            el(C, 5.0, 6.0, 0.24),
            el(C, 8.0, 2.0, 0.5),
            el(B, 4.1, -1.4, 0.57),
            el(B, 6.1, -1.4, 0.43),
        ],
    },
    Setup {
        min_width: 13.0,
        required_cars: 3,
        elements: &[el(C, -4.0, 1.0, 0.26), el(C, -0.9, -4.2, 0.75), el(C, 5.0, -4.0, 0.26), el(B, -3.3, -2.2, 0.4), el(B, -5.0, -4.0, 0.46)],
    },
    Setup {
        min_width: 11.4,
        required_cars: 3,
        elements: &[
            el(C, -4.4, -1.2, 0.65),
            el(C, 0.0, 2.4, 0.24),
            el(C, 4.4, -1.2, 0.35),
            el(B, 0.0, -2.7, 0.49),
            el(B, 2.1, 0.0, 0.35),
            el(B, -2.1, 0.0, 0.65),
        ],
    },
    Setup {
        min_width: 12.1,
        required_cars: 3,
        elements: &[el(C, -4.5, 0.0, 0.75), el(C, 1.0, 0.0, 0.25), el(C, 4.0, 4.5, 0.72), el(B, 4.3, -1.2, 0.48), el(B, 4.9, 0.3, 0.04)],
    },
    Setup {
        min_width: 10.0,
        required_cars: 4,
        elements: &[
            el(C, -4.5, 0.0, 0.27),
            el(C, -0.3, -4.0, 0.75),
            el(C, 4.2, -4.0, 0.24),
            el(C, 4.0, 0.0, 0.26),
            el(B, -4.9, -5.0, 0.51),
            el(B, -4.2, -3.3, 0.53),
        ],
    },
    Setup {
        min_width: 14.0,
        required_cars: 4,
        elements: &[
            el(C, -4.5, 0.0, 0.25),
            el(C, 1.0, 0.0, 0.75),
            el(C, 0.0, 5.4, 0.25),
            el(C, 5.3, 5.4, 0.22),
            el(B, -2.0, 2.2, 0.37),
            el(B, 5.4, -0.2, 0.53),
        ],
    },
    Setup {
        min_width: 12.0,
        required_cars: 4,
        elements: &[el(C, -4.3, 0.0, 0.74), el(C, -5.0, 4.0, 0.75), el(C, 0.2, 4.0, 0.27), el(C, 4.0, 0.0, 0.25), el(B, -0.7, -1.0, 0.355), el(B, 0.7, -1.0, 0.635)],
    },
    Setup {
        min_width: 22.0,
        required_cars: 4,
        elements: &[el(C, -9.0, 0.0, 0.74), el(C, -3.0, 0.0, 0.25), el(C, 3.0, 0.0, 0.75), el(C, 9.0, 0.0, 0.25), el(B, 0.0, -3.0, 0.5)],
    },
    Setup {
        min_width: 15.0,
        required_cars: 3,
        elements: &[el(C, -5.9, 0.0, 0.74), el(C, 0.0, 0.0, 0.25), el(C, 5.9, 0.0, 0.75), el(B, 3.0, -2.0, 0.51)],
    },
    Setup {
        min_width: 28.0,
        required_cars: 5,
        elements: &[el(C, -12.0, 0.0, 0.74), el(C, -6.0, 0.0, 0.25), el(C, 0.0, 0.0, 0.75), el(C, 6.0, 0.0, 0.75), el(C, 12.0, 0.0, 0.25), el(B, -3.0, -3.4, 0.5)],
    },
];

/// SRC `SPIKES_RoadblockCandidateList` (AIRoadBlockSetups.cpp:168-269), terminator dropped.
pub static SPIKE_SETUPS: &[Setup] = &[
    Setup { min_width: 8.0, required_cars: 1, elements: &[el(C, -3.0, 0.0, 0.75), el(S, 2.0, -0.35, 0.52)] },
    Setup {
        min_width: 15.0,
        required_cars: 3,
        elements: &[
            el(S, -5.0, 0.0, 0.51),
            el(C, 1.0, 0.0, 0.29),
            el(C, 5.0, 6.0, 0.24),
            el(C, 8.0, 2.0, 0.5),
            el(B, 4.1, -1.4, 0.57),
            el(B, 6.1, -1.4, 0.43),
        ],
    },
    Setup {
        min_width: 15.0,
        required_cars: 2,
        elements: &[el(C, -4.0, 1.0, 0.26), el(C, -0.9, -4.2, 0.75), el(S, 5.0, -4.0, 0.52), el(B, -3.3, -2.2, 0.4), el(B, -5.0, -4.0, 0.46)],
    },
    Setup {
        min_width: 14.1,
        required_cars: 2,
        elements: &[el(S, -4.8, 0.0, 0.5), el(C, 1.0, 0.0, 0.25), el(C, 4.0, 4.5, 0.72), el(B, 4.3, -1.2, 0.48), el(B, 4.9, 0.3, 0.04)],
    },
    Setup {
        min_width: 12.0,
        required_cars: 3,
        elements: &[el(C, -4.0, 0.0, 0.27), el(S, -0.3, -4.4, 0.5), el(C, 4.8, -4.0, 0.24), el(C, 4.0, 0.0, 0.26), el(B, -4.9, -5.0, 0.51), el(B, -4.2, -3.3, 0.53)],
    },
    Setup {
        min_width: 13.0,
        required_cars: 3,
        elements: &[el(S, -4.0, 0.0, 0.51), el(C, -5.0, 4.0, 0.75), el(C, 0.2, 4.0, 0.27), el(C, 4.0, 0.0, 0.25), el(B, -0.7, -1.0, 0.355), el(B, 0.7, -1.0, 0.635)],
    },
    Setup {
        min_width: 21.0,
        required_cars: 2,
        elements: &[el(S, -9.0, 0.0, 0.48), el(C, -3.0, 0.0, 0.25), el(C, 3.0, 0.0, 0.75), el(S, 9.0, 0.0, 0.52), el(B, 0.0, -3.0, 0.5)],
    },
    Setup {
        min_width: 15.0,
        required_cars: 2,
        elements: &[el(S, -5.2, 0.0, 0.51), el(C, 0.0, 0.0, 0.25), el(C, 5.9, 0.0, 0.75), el(B, 3.0, -2.0, 0.51)],
    },
    Setup {
        min_width: 28.0,
        required_cars: 4,
        elements: &[el(C, -12.0, 0.0, 0.74), el(C, -6.0, 0.0, 0.25), el(S, -1.0, 0.0, 0.51), el(C, 5.0, 0.0, 0.75), el(C, 11.0, 0.0, 0.25)],
    },
];

/// One roadblock. `facing` is the perp's direction of travel at the block (MW `mRoadBlockDir`).
#[derive(Debug, Clone, PartialEq)]
pub struct Roadblock {
    pub id: u32,
    pub centre: Vec3,
    /// Unit vector across the road (right of `facing`).
    pub across: Vec3,
    /// Unit vector: the perp's direction of travel at the block (MW `mRoadBlockDir`).
    pub facing: Vec3,
    pub section: SectionId,
    /// Cars attached by the host (`attach_unit`) and not yet released.
    pub units: Vec<UnitId>,
    /// Spike strips were planned.
    pub spikes: bool,
    /// Contact with the perp (ram).
    pub rammed: bool,
    /// The perp has passed the block line (MW "dodged").
    pub passed: bool,
    pub age: f32,
    /// Planned car positions and headings (set at placement).
    pub planned_cars: Vec<(Vec3, Vec3)>,
    /// Planned barrier positions (sawhorses). The host may place these as scenery.
    pub barriers: Vec<Vec3>,
}

#[derive(Debug, Clone, Default)]
pub struct RoadblockOutput {
    pub spawns: Vec<SpawnRequest>,
    pub spikes: Vec<SpikeStripPlacement>,
    pub despawns: Vec<UnitId>,
    pub events: Vec<PursuitEvent>,
    /// Units released from a passed or rammed roadblock. The host should clear their `in_roadblock`
    /// flag; the director turns them into chasers.
    pub released: Vec<UnitId>,
}

pub struct RoadblockInput<'a> {
    pub dt: f32,
    pub state: PursuitState,
    pub perp: &'a PerpSnapshot,
    pub believed: Option<Vec3>,
    pub perp_seen: bool,
    pub units: &'a [UnitSnapshot],
    pub tuning: &'a HeatTuning,
    pub road: &'a dyn RoadGraph,
    pub rng: &'a mut Rng,
    /// Host: is this world point visible to the player's camera?
    pub visible: &'a dyn Fn(Vec3) -> bool,
}

#[derive(Debug, Clone)]
pub struct RoadblockManager {
    pub roadblocks: Vec<Roadblock>,
    /// Seconds until the next roadblock request roll (MW `mRoadBlockTimer`).
    pub request_cooldown: f32,
    /// Seconds of live pursuit (MW `mTotalPursuitTime`), gated by `minimum_support_delay`.
    pub pursuit_time: f32,
    /// MW `mNextRoadblockRequest`: last roll succeeded; it is used on the next request.
    pub next_request: bool,
    /// MW `mIPursuitWithLatchedRoadblockReq`: seconds since the latch was set.
    pub latched: Option<f32>,
    pub next_id: u32,
    /// Units cleared from a roadblock that the perp can still see; despawned once they are not.
    pub pending_despawn: Vec<UnitId>,
    /// Heavy support asked for a heavy roadblock (MW `CreateRoadBlock(ipursuit, 4, nullptr, suvs)`).
    /// `Some(ChanceBigSUV)` while asked.
    pub heavy_request: Option<u32>,
    /// The id of the last heavy roadblock placed (taken by the support manager).
    pub heavy_placed: Option<u32>,
}

impl Default for RoadblockManager {
    fn default() -> Self {
        Self::new()
    }
}

impl RoadblockManager {
    pub fn new() -> Self {
        Self {
            roadblocks: Vec::new(),
            request_cooldown: 0.0,
            pursuit_time: 0.0,
            next_request: false,
            latched: None,
            next_id: 1,
            pending_despawn: Vec::new(),
            heavy_request: None,
            heavy_placed: None,
        }
    }

    /// Host reports a spawned roadblock car so it is tracked.
    pub fn attach_unit(&mut self, roadblock: u32, unit: UnitId) {
        if let Some(rb) = self.roadblocks.iter_mut().find(|r| r.id == roadblock) {
            if !rb.units.contains(&unit) {
                rb.units.push(unit);
            }
        }
    }

    pub fn update(&mut self, input: RoadblockInput) -> RoadblockOutput {
        let RoadblockInput { dt, state, perp, believed, perp_seen, units, tuning, road, rng, visible } = input;
        let mut out = RoadblockOutput::default();
        let live = state.is_live();
        if live {
            self.pursuit_time += dt;
        } else {
            self.pursuit_time = 0.0;
            self.request_cooldown = 0.0;
            self.next_request = false;
            self.latched = None;
            self.heavy_request = None;
        }

        // Units cleared earlier that the perp could see: despawn once out of sight.
        let mut keep = Vec::new();
        for id in std::mem::take(&mut self.pending_despawn) {
            if let Some(u) = units.iter().find(|u| u.id == id && !u.wrecked) {
                if visible(u.position) {
                    keep.push(id);
                } else {
                    out.despawns.push(id);
                }
            }
        }
        self.pending_despawn = keep;

        // Existing roadblocks: contact, passing, bookkeeping and cleanup.
        let perp_xz = Vec2::new(perp.position.x, perp.position.z);
        let mut kept = Vec::with_capacity(self.roadblocks.len());
        for mut rb in std::mem::take(&mut self.roadblocks) {
            rb.age += dt;

            let car_contact = rb
                .units
                .iter()
                .filter_map(|id| units.iter().find(|u| u.id == *id))
                .any(|u| (u.crashing || u.wrecked) && u.position.distance(perp.position) <= CONTACT_DIST);
            let perp_contact = perp.crashing && perp.position.distance(rb.centre) <= CONTACT_DIST;
            if (car_contact || perp_contact) && !rb.rammed {
                rb.rammed = true;
                out.events.push(PursuitEvent::RoadblockRammed { id: rb.id });
            }

            // MW AICopManager.cpp:1989-1991: block centre behind the perp along its direction of travel.
            if !rb.passed && Vec2::new(rb.centre.x - perp.position.x, rb.centre.z - perp.position.z).dot(Vec2::new(rb.facing.x, rb.facing.z)) < 0.0 {
                rb.passed = true;
            }

            rb.units.retain(|id| units.iter().any(|u| u.id == *id && !u.wrecked));
            if rb.passed || rb.rammed {
                out.released.extend(rb.units.drain(..));
            }

            let centre_xz = Vec2::new(rb.centre.x, rb.centre.z);
            // a block is placed ~250 m ahead along the route, whose sections can be long: "far" only clears
            // a block the perp has passed or that has stood unused for a while (DESIGN)
            let far = centre_xz.distance(perp_xz) > CLEANUP_DIST && (rb.passed || rb.age > STALE_AGE);
            let orphaned = rb.units.is_empty() && !rb.passed && !rb.rammed && rb.age > EMPTY_GRACE;
            if far || orphaned || !live {
                for id in rb.units.drain(..) {
                    if let Some(u) = units.iter().find(|u| u.id == id) {
                        if visible(u.position) {
                            self.pending_despawn.push(id);
                        } else {
                            out.despawns.push(id);
                        }
                    }
                }
                out.events.push(PursuitEvent::RoadblockCleared { id: rb.id });
            } else {
                kept.push(rb);
            }
        }
        self.roadblocks = kept;

        if live {
            self.request_cooldown -= dt;
            // MW AIPursuit::RequestRoadBlock: only with no roadblock, after the support delay, once the
            // cooldown has run out. The previous roll is used now; a new roll is made for the next cycle.
            if self.latched.is_none() && self.roadblocks.is_empty() && self.request_cooldown <= 0.0 && self.pursuit_time >= tuning.minimum_support_delay {
                let flagged = self.next_request;
                self.request_cooldown = REQUEST_COOLDOWN_MIN + rng.range(0.0, REQUEST_COOLDOWN_JITTER);
                let probability = request_probability(tuning, perp_seen, perp, believed);
                self.next_request = rng.chance(probability);
                if flagged {
                    self.latched = Some(0.0);
                }
            }

            // MW AICopManager::UpdateSupportCops: a heavy roadblock request is placed as soon as there is no roadblock
            if let (Some(big), true) = (self.heavy_request, self.roadblocks.is_empty()) {
                if let Some(p) = plan(self.next_id, state, perp, tuning, road, crate::support::HEAVY_ROADBLOCK_CARS, visible, rng, Some(big)) {
                    self.next_id += 1;
                    self.heavy_request = None;
                    self.heavy_placed = Some(p.roadblock.id);
                    out.events.push(PursuitEvent::RoadblockPlaced { id: p.roadblock.id, units: p.roadblock.planned_cars.len(), spikes: false });
                    out.spawns.extend(p.spawns);
                    self.roadblocks.push(p.roadblock);
                }
            }
            // MW AICopManager::UpdatePursuits (1909-1918): retry the latched request every tick.
            if let Some(age) = self.latched {
                let age = age + dt;
                if self.roadblocks.is_empty() {
                    // MW CreateRoadBlock does not check the active-car cap: the cop manager makes room by
                    // recycling the lowest-priority cop (`UpdateCopPriorities`, AICopManager.cpp:2035), done
                    // by the director. A roadblock may use the whole platform budget.
                    let _ = units;
                    let pool = MAX_ACTIVE_COP_CARS;
                    match plan(self.next_id, state, perp, tuning, road, pool, visible, rng, None) {
                        Some(p) => {
                            self.next_id += 1;
                            self.latched = None;
                            out.events.push(PursuitEvent::RoadblockPlaced {
                                id: p.roadblock.id,
                                units: p.roadblock.planned_cars.len(),
                                spikes: p.roadblock.spikes,
                            });
                            out.spawns.extend(p.spawns);
                            out.spikes.extend(p.spikes);
                            self.roadblocks.push(p.roadblock);
                        }
                        None => {
                            self.latched = if age > LATCH_TIMEOUT { None } else { Some(age) };
                        }
                    }
                } else {
                    self.latched = Some(age);
                }
            }
        }
        out
    }
}

/// MW `RequestRoadBlock` probability (AIPursuit.cpp:2486-2495): `roadblockprobability` when the perp is
/// in sight, else `SearchModeRoadblockChance * (radius - d) / radius` with `d` from the last known position.
fn request_probability(tuning: &HeatTuning, perp_seen: bool, perp: &PerpSnapshot, believed: Option<Vec3>) -> f32 {
    if perp_seen {
        return tuning.roadblock_probability.max(0.0);
    }
    let Some(last) = believed else { return 0.0 };
    let radius = tuning.search_mode_roadblock_radius;
    if radius <= 0.0 {
        return 0.0;
    }
    let d = last.distance(perp.position);
    (tuning.search_mode_roadblock_chance * (radius - d) / radius).max(0.0)
}

/// A roadblock ready to be applied, with the spawns and spikes it asks for.
pub(crate) struct Plan {
    pub roadblock: Roadblock,
    pub spawns: Vec<SpawnRequest>,
    pub spikes: Vec<SpikeStripPlacement>,
}

/// Tightest setup that covers `width` with the cars available (MW `PickRoadblockSetup`,
/// AICopManager.cpp:1079-1096: the smallest positive `width - min_width`).
fn pick_setup(width: f32, cars: u32, spikes: bool) -> Option<&'static Setup> {
    let table = if spikes { SPIKE_SETUPS } else { CAR_SETUPS };
    let mut best: Option<&'static Setup> = None;
    let mut best_score = f32::MAX;
    for s in table {
        let score = width - s.min_width;
        if score > 0.0 && cars >= s.required_cars && score < best_score {
            best = Some(s);
            best_score = score;
        }
    }
    best
}

/// Rotate a ground vector (x, z) by `a` radians (MW `RotateInXZ`, UMath.h:333-339).
fn rotate_xz(v: Vec2, a: f32) -> Vec2 {
    let (s, c) = a.sin_cos();
    Vec2::new(v.x * c - v.y * s, v.x * s + v.y * c)
}

/// MW `CreateRoadBlock` (AICopManager.cpp:1100-1307) for the predicted perp route.
#[allow(clippy::too_many_arguments)]
fn plan(
    id: u32,
    state: PursuitState,
    perp: &PerpSnapshot,
    tuning: &HeatTuning,
    road: &dyn RoadGraph,
    pool: usize,
    visible: &dyn Fn(Vec3) -> bool,
    rng: &mut Rng,
    heavy: Option<u32>,
) -> Option<Plan> {
    let s0 = start_section(road, perp)?;
    let heading = travel_dir(perp);
    if heading == Vec2::ZERO {
        return None;
    }
    // Predicted route: the section where the run from the perp first reaches the look-ahead distance.
    let path = walk_forward(road, s0, heading, constants::ROADBLOCK_AHEAD_DISTANCE);
    let mut run = 0.0;
    let mut hit = None;
    for k in 1..path.len() {
        run += Vec2::new(road.centre(path[k - 1]).x, road.centre(path[k - 1]).z).distance(Vec2::new(road.centre(path[k]).x, road.centre(path[k]).z));
        if run >= constants::ROADBLOCK_AHEAD_DISTANCE {
            hit = Some(k);
            break;
        }
    }
    let k = hit?;
    let sec = path[k];
    let prev = path[k - 1];
    if road.is_blocked(sec) || road.is_junction(sec) {
        return None;
    }
    let facing2 = ground_dir(road.centre(prev), road.centre(sec));
    if facing2 == Vec2::ZERO {
        return None;
    }
    // MW `GetLength() < 40` is the junction-to-junction segment (`road::segment_length`)
    if crate::road::segment_length(road, sec, facing2) < constants::ROADBLOCK_MIN_SEGMENT {
        return None;
    }
    let road_w = road.width(sec, facing2);
    if road_w <= 0.0 {
        return None;
    }
    // MW: crW is the distance between the road edges, cr_width adds 1 m (AICopManager.cpp:1146-1147).
    let cr_width = road_w + 1.0;
    let widx = ((cr_width * 0.25) as usize).min(6);
    let ask = MIN_COPS_FOR_WIDTH[widx] as usize + 1;
    let available = pool.min(ask);
    if available + 1 < ask {
        return None;
    }

    // MW draws the spike roll whatever the state, then forces it off in cooldown (AICopManager.cpp:1196-1200).
    let spike_roll = rng.chance(tuning.roadblock_spike_chance);
    // a heavy roadblock is SUVs only (no spike strip is passed to `CreateRoadBlock`)
    let spikes = spike_roll && state != PursuitState::Cooldown && heavy.is_none();
    let setup = pick_setup(cr_width, available as u32, spikes)?;

    // Road frame. DESIGN: right = (fz, 0, -fx); the handedness of MW's orientation matrix is not verified.
    let facing3 = Vec3::new(facing2.x, 0.0, facing2.y);
    let across = Vec3::new(facing2.y, 0.0, -facing2.x);
    let c = road.centre(sec);
    let half = road_w * 0.5;
    let right = c + across * half;
    let left = c - across * half;
    let cover = setup.min_width * 0.5;
    // MW AICopManager.cpp:1208-1224: the layout is anchored on the road edge nearer the perp.
    let centre = if left.distance_squared(perp.position) > right.distance_squared(perp.position) {
        right - across * cover
    } else {
        left + across * cover
    };
    let x_scale = (cr_width / setup.min_width).clamp(1.0, 1.14);

    let mut car_slots: Vec<(Vec3, Vec3)> = Vec::new();
    let mut barriers: Vec<Vec3> = Vec::new();
    let mut spike_slots: Vec<Vec3> = Vec::new();
    for e in setup.elements {
        let pos = centre + across * (e.x * x_scale) + facing3 * e.z;
        match e.kind {
            ElementKind::Car => {
                let f = rotate_xz(facing2, e.angle * TAU);
                car_slots.push((pos, Vec3::new(f.x, 0.0, f.y)));
            }
            ElementKind::Barrier => barriers.push(pos),
            ElementKind::SpikeStrip => spike_slots.push(pos),
        }
    }

    // No pop-in: nothing may be placed where the player can see it.
    if visible(centre) || car_slots.iter().any(|(p, _)| visible(*p)) || barriers.iter().any(|p| visible(*p)) || spike_slots.iter().any(|p| visible(*p)) {
        return None;
    }

    let entries = adjusted_cop_counts(&tuning.cops, nominal_cops(&tuning.cops));
    let mut spawns = Vec::with_capacity(car_slots.len());
    for (pos, fwd) in &car_slots {
        let kind = if let Some(big) = heavy { crate::support::heavy_kind(big, rng) } else { pick_weighted_kind(&entries, rng)? };
        spawns.push(SpawnRequest {
            kind,
            position: *pos,
            forward: *fwd,
            speed: 0.0,
            section: Some(sec),
            roadblock: Some(id),
            goal: Goal::BlockRoute,
        });
    }
    let spikes_out: Vec<SpikeStripPlacement> = spike_slots
        .iter()
        .map(|p| SpikeStripPlacement { roadblock: id, centre: *p, along: across, length: SPIKE_STRIP_LENGTH })
        .collect();

    let roadblock = Roadblock {
        id,
        centre,
        across,
        facing: facing3,
        section: sec,
        units: Vec::new(),
        spikes: !spikes_out.is_empty(),
        rammed: false,
        passed: false,
        age: 0.0,
        planned_cars: car_slots,
        barriers,
    };
    Some(Plan { roadblock, spawns, spikes: spikes_out })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn setup_tables_match_source_counts() {
        // SRC RoadblockCandidateList has 15 setups, SPIKES_RoadblockCandidateList has 9.
        assert_eq!(CAR_SETUPS.len(), 15);
        assert_eq!(SPIKE_SETUPS.len(), 9);
        for s in CAR_SETUPS.iter().chain(SPIKE_SETUPS.iter()) {
            let cars = s.elements.iter().filter(|e| e.kind == ElementKind::Car).count() as u32;
            assert!(cars >= s.required_cars, "{s:?}");
        }
    }

    #[test]
    fn tightest_setup_wins() {
        let s = pick_setup(13.0, 8, false).unwrap();
        assert!((s.min_width - 12.1).abs() < 1e-6);
        assert!(pick_setup(13.0, 1, false).is_none());
    }
}
