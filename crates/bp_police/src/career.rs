//! Lightweight pursuit career: a "blacklist" of rivals to beat, bounty banked from escapes, and
//! per-rival milestones. This is a progression framework around the existing Burnout events and
//! police pursuits. It has no vehicle performance upgrades.
//!
//! Everything here is DESIGN, this project's own tuning. Rival names are generic ("Rival 15" to
//! "Rival 1"); no bounty numbers, names or milestone tables are taken from any commercial game.
//!
//! Progress model (DESIGN): the requirement values are cumulative career totals (bounty banked,
//! pursuits escaped, distinct events won) compared with each rival's requirement. Milestones are
//! per rival: they are checked against the pursuit that is currently running for the rival being
//! challenged, and a bust resets them (see [`Career::record_pursuit`]). Requirements increase with
//! rank, so cumulative totals are the natural measure.
//!
//! The host runs a challenge as an existing Burnout race event. It calls
//! [`Career::challenge_won`] only after [`Career::can_challenge`] is true.
use std::fs;
use std::path::{Path, PathBuf};

use anyhow::{anyhow, bail};
use serde::{Deserialize, Serialize};

use crate::director::PursuitResult;
use crate::types::PursuitState;

/// Save-file version written and accepted by this build.
const SAVE_VERSION: u32 = 1;
/// DESIGN: busted pursuits allowed before the current rival's milestones are reset.
const STRIKES_PER_LIFE: u32 = 3;
/// DESIGN: number of rivals on the blacklist (#15 to #1).
const RIVAL_COUNT: u32 = 15;
/// DESIGN: highest career bin (MW `ScaleEscalationPerBucket` has 15 buckets, 0..=14).
const MAX_CAREER_BIN: usize = 14;
/// DESIGN: highest heat a career can suggest as a starting point.
const MAX_BASE_HEAT: f32 = 5.0;

/// Pursuit career, persisted between sessions.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Career {
    pub version: u32,
    /// Total bounty banked from ESCAPED pursuits (a bust banks nothing).
    pub bounty: u64,
    pub pursuits_escaped: u32,
    pub pursuits_busted: u32,
    pub cops_destroyed: u32,
    pub roadblocks_rammed: u32,
    /// Spike strips deployed in an escaped pursuit.
    pub spike_strips_dodged: u32,
    pub longest_pursuit: f32,
    pub highest_heat: u32,
    /// Burnout events won (the host reports these; event ids are opaque u32s).
    pub events_won: Vec<u32>,
    /// Index into `blacklist` of the next rival to challenge (blacklist runs from #15 up to #1).
    pub rival_index: usize,
    pub blacklist: Vec<Rival>,
    pub milestones: Vec<MilestoneProgress>,
    /// Busts left before the penalty (DESIGN: 3 strikes reset the current rival's milestones).
    pub strikes: u32,
}

/// One rival on the blacklist.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Rival {
    /// 15..=1; 1 is the last rival.
    pub rank: u32,
    pub name: String,
    pub bounty_required: u64,
    pub escapes_required: u32,
    pub events_required: u32,
    /// Milestones of this rival that must be done before the challenge unlocks.
    pub milestones_required: u32,
    pub beaten: bool,
}

/// A goal to hit within a single pursuit.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Milestone {
    pub id: u32,
    pub kind: MilestoneKind,
    pub target: f32,
}

/// What a milestone measures, from one [`PursuitResult`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum MilestoneKind {
    CopsDestroyedInOnePursuit,
    RoadblocksRammedInOnePursuit,
    PursuitDurationSeconds,
    BountyInOnePursuit,
    ReachHeat,
    /// Counts only in an escaped pursuit.
    SpikeStripsDodged,
}

/// A milestone attached to one rival.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MilestoneProgress {
    pub milestone: Milestone,
    pub rival_rank: u32,
    pub done: bool,
}

/// One requirement: the current value and what is needed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Requirement {
    pub have: u64,
    pub need: u64,
}

impl Requirement {
    pub fn met(&self) -> bool {
        self.have >= self.need
    }
}

/// Have/need for every requirement of the current rival.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Requirements {
    pub bounty: Requirement,
    pub escapes: Requirement,
    pub events: Requirement,
    pub milestones: Requirement,
}

impl Requirements {
    pub fn met(&self) -> bool {
        self.bounty.met() && self.escapes.met() && self.events.met() && self.milestones.met()
    }
}

/// Something the host should show or log after a career update.
#[derive(Debug, Clone, PartialEq)]
pub enum CareerEvent {
    BountyBanked(u64),
    MilestoneDone {
        rank: u32,
        id: u32,
    },
    RivalUnlocked {
        rank: u32,
    },
    RivalBeaten {
        rank: u32,
    },
    /// A bust cost a strike. `left` is 0 on the penalty strike; the strikes are then restored.
    Strike {
        left: u32,
    },
    CareerComplete,
}

impl Default for Career {
    fn default() -> Self {
        Self::new()
    }
}

impl Career {
    /// A fresh career: 15 rivals (#15 first), each with 3 milestones.
    ///
    /// DESIGN curve. `t` runs from 0 at #15 to 1 at #1:
    /// - bounty required: 10_000 * 200^t (rounded to 1_000), so 10_000 to 2_000_000;
    /// - escapes required: 2 + 18t, so 2 to 20;
    /// - events required: 1 + 9t, so 1 to 10;
    /// - milestones required: 2 for #15 to #8, 3 for #7 to #1 (each rival has 3 milestones);
    /// - milestone targets: cops destroyed in one pursuit 2 to 12, roadblocks rammed 1 to 4,
    ///   pursuit duration 60 s to 600 s.
    pub fn new() -> Self {
        let mut blacklist = Vec::with_capacity(RIVAL_COUNT as usize);
        let mut milestones = Vec::with_capacity(RIVAL_COUNT as usize * 3);
        let last_step = f64::from(RIVAL_COUNT - 1);
        for step in 0..RIVAL_COUNT {
            let rank = RIVAL_COUNT - step;
            let t = f64::from(step) / last_step;
            let bounty = (10_000.0 * 200f64.powf(t) / 1_000.0).round() as u64 * 1_000;
            let escapes = (2.0 + 18.0 * t).round() as u32;
            let events = (1.0 + 9.0 * t).round() as u32;
            let milestones_required = if step < 8 { 2 } else { 3 };
            blacklist.push(Rival {
                rank,
                name: format!("Rival {rank}"),
                bounty_required: bounty,
                escapes_required: escapes,
                events_required: events,
                milestones_required,
                beaten: false,
            });
            let targets = [
                (MilestoneKind::CopsDestroyedInOnePursuit, lerp(2.0, 12.0, t)),
                (
                    MilestoneKind::RoadblocksRammedInOnePursuit,
                    lerp(1.0, 4.0, t),
                ),
                (MilestoneKind::PursuitDurationSeconds, lerp(60.0, 600.0, t)),
            ];
            for (k, (kind, target)) in targets.into_iter().enumerate() {
                milestones.push(MilestoneProgress {
                    milestone: Milestone {
                        id: rank * 10 + k as u32,
                        kind,
                        target: target.round() as f32,
                    },
                    rival_rank: rank,
                    done: false,
                });
            }
        }
        Self {
            version: SAVE_VERSION,
            bounty: 0,
            pursuits_escaped: 0,
            pursuits_busted: 0,
            cops_destroyed: 0,
            roadblocks_rammed: 0,
            spike_strips_dodged: 0,
            longest_pursuit: 0.0,
            highest_heat: 0,
            events_won: Vec::new(),
            rival_index: 0,
            blacklist,
            milestones,
            strikes: STRIKES_PER_LIFE,
        }
    }

    /// Fold one finished pursuit into the career. Pursuits that are not over are ignored.
    ///
    /// - Escaped: banks `bounty`, counts escapes and spike strips dodged.
    /// - Busted: counts the bust and costs a strike. Bounty is not banked.
    /// - Both: count cops destroyed, roadblocks rammed, longest pursuit and highest heat, and check
    ///   the current rival's milestones (`SpikeStripsDodged` needs an escape).
    /// - Three busts (the third costs the last strike) reset the current rival's milestones.
    pub fn record_pursuit(&mut self, r: &PursuitResult) -> Vec<CareerEvent> {
        let mut events = Vec::new();
        if !r.outcome.is_over() {
            return events;
        }
        self.cops_destroyed = self.cops_destroyed.saturating_add(r.cops_destroyed);
        self.roadblocks_rammed = self.roadblocks_rammed.saturating_add(r.roadblocks_rammed);
        self.longest_pursuit = self.longest_pursuit.max(r.duration);
        self.highest_heat = self.highest_heat.max(r.heat);

        if let Some(rank) = self.current_rank() {
            for mp in self
                .milestones
                .iter_mut()
                .filter(|mp| mp.rival_rank == rank && !mp.done)
            {
                if milestone_met(mp.milestone.kind, mp.milestone.target, r) {
                    mp.done = true;
                    events.push(CareerEvent::MilestoneDone {
                        rank,
                        id: mp.milestone.id,
                    });
                }
            }
        }

        match r.outcome {
            PursuitState::Escaped => {
                self.pursuits_escaped = self.pursuits_escaped.saturating_add(1);
                self.spike_strips_dodged = self.spike_strips_dodged.saturating_add(r.spike_strips);
                let banked = u64::from(r.bounty);
                self.bounty = self.bounty.saturating_add(banked);
                if banked > 0 {
                    events.push(CareerEvent::BountyBanked(banked));
                }
            }
            PursuitState::Busted => {
                self.pursuits_busted = self.pursuits_busted.saturating_add(1);
                self.strikes = self.strikes.saturating_sub(1);
                events.push(CareerEvent::Strike { left: self.strikes });
                if self.strikes == 0 {
                    if let Some(rank) = self.current_rank() {
                        for mp in self
                            .milestones
                            .iter_mut()
                            .filter(|mp| mp.rival_rank == rank)
                        {
                            mp.done = false;
                        }
                    }
                    self.strikes = STRIKES_PER_LIFE;
                }
            }
            _ => {}
        }
        events
    }

    /// Record a Burnout event win. Each event id counts once. No events are emitted yet.
    pub fn record_event_win(&mut self, event_id: u32) -> Vec<CareerEvent> {
        if !self.events_won.contains(&event_id) {
            self.events_won.push(event_id);
        }
        Vec::new()
    }

    /// The rival the player is working towards, or `None` once the blacklist is complete.
    pub fn current_rival(&self) -> Option<&Rival> {
        self.blacklist.get(self.rival_index)
    }

    /// Have/need for the current rival, or `None` once the blacklist is complete.
    pub fn requirements(&self) -> Option<Requirements> {
        let rival = self.current_rival()?;
        let done_milestones = self
            .milestones
            .iter()
            .filter(|mp| mp.rival_rank == rival.rank && mp.done)
            .count() as u64;
        Some(Requirements {
            bounty: Requirement {
                have: self.bounty,
                need: rival.bounty_required,
            },
            escapes: Requirement {
                have: u64::from(self.pursuits_escaped),
                need: u64::from(rival.escapes_required),
            },
            events: Requirement {
                have: self.events_won.len() as u64,
                need: u64::from(rival.events_required),
            },
            milestones: Requirement {
                have: done_milestones,
                need: u64::from(rival.milestones_required),
            },
        })
    }

    /// True when every requirement for the current rival is met.
    pub fn can_challenge(&self) -> bool {
        self.requirements().is_some_and(|r| r.met())
    }

    /// The host reports that the challenge was won. This is a no-op unless [`Self::can_challenge`]
    /// is true. Otherwise the rival is marked beaten and the career advances. The next rival is
    /// unlocked, or `CareerComplete` is returned after #1.
    pub fn challenge_won(&mut self) -> Vec<CareerEvent> {
        if !self.can_challenge() {
            return Vec::new();
        }
        let beaten_rank = self.blacklist[self.rival_index].rank;
        self.blacklist[self.rival_index].beaten = true;
        self.rival_index += 1;
        let mut events = vec![CareerEvent::RivalBeaten { rank: beaten_rank }];
        match self.blacklist.get(self.rival_index) {
            Some(next) => events.push(CareerEvent::RivalUnlocked { rank: next.rank }),
            None => events.push(CareerEvent::CareerComplete),
        }
        events
    }

    /// Suggested starting heat for the next pursuit (DESIGN: `1 + beaten / 3`, at most 5).
    pub fn base_heat(&self) -> f32 {
        (1.0 + (self.beaten_count() / 3) as f32).min(MAX_BASE_HEAT)
    }

    /// Career bin for MW's `ScaleEscalationPerBucket`: rivals beaten, 0..=14.
    pub fn career_bin(&self) -> usize {
        self.beaten_count().min(MAX_CAREER_BIN)
    }

    /// Load a career. A missing file gives [`Career::new`]. A corrupt file, or a version other than
    /// the one this build writes, is an error.
    pub fn load(path: &Path) -> anyhow::Result<Self> {
        let text = match fs::read_to_string(path) {
            Ok(text) => text,
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(Self::new()),
            Err(e) => return Err(e.into()),
        };
        let value: serde_json::Value = serde_json::from_str(&text)
            .map_err(|e| anyhow!("career file {} is corrupt: {e}", path.display()))?;
        let version = value.get("version").and_then(serde_json::Value::as_u64);
        if version != Some(u64::from(SAVE_VERSION)) {
            bail!(
                "career file {} has unsupported version {:?} (expected {SAVE_VERSION})",
                path.display(),
                version
            );
        }
        serde_json::from_value(value)
            .map_err(|e| anyhow!("career file {} is corrupt: {e}", path.display()))
    }

    /// Save atomically: write `<path>.tmp`, then rename it over `path`. Parent directories are
    /// created as needed.
    pub fn save(&self, path: &Path) -> anyhow::Result<()> {
        if let Some(parent) = path.parent().filter(|p| !p.as_os_str().is_empty()) {
            fs::create_dir_all(parent)?;
        }
        let text = serde_json::to_string_pretty(self)?;
        let mut tmp_name = path.as_os_str().to_owned();
        tmp_name.push(".tmp");
        let tmp = PathBuf::from(tmp_name);
        fs::write(&tmp, text)?;
        fs::rename(&tmp, path)?;
        Ok(())
    }

    fn current_rank(&self) -> Option<u32> {
        self.current_rival().map(|r| r.rank)
    }

    fn beaten_count(&self) -> usize {
        self.blacklist.iter().filter(|r| r.beaten).count()
    }
}

fn lerp(a: f64, b: f64, t: f64) -> f64 {
    a + (b - a) * t
}

fn milestone_met(kind: MilestoneKind, target: f32, r: &PursuitResult) -> bool {
    match kind {
        MilestoneKind::CopsDestroyedInOnePursuit => r.cops_destroyed as f32 >= target,
        MilestoneKind::RoadblocksRammedInOnePursuit => r.roadblocks_rammed as f32 >= target,
        MilestoneKind::PursuitDurationSeconds => r.duration >= target,
        MilestoneKind::BountyInOnePursuit => r.bounty as f32 >= target,
        MilestoneKind::ReachHeat => r.heat as f32 >= target,
        MilestoneKind::SpikeStripsDodged => {
            r.outcome == PursuitState::Escaped && r.spike_strips as f32 >= target
        }
    }
}
