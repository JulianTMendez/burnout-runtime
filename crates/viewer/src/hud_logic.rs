//! Pure HUD logic ported from the decomp: the race panel's distance, the results page sequence,
//! the Road Rage damage state and the boost gauge's fire and shatter state machine. Nothing here
//! draws; `hud.rs` and `events.rs` turn these values into quads and text. Each item cites the C++
//! it follows (paths under `b5-decomp/src/GameSource`).

use glam::Vec3;

/// `IsUsingMetricUnits()` for the viewer. The viewer has no unit option yet; miles, to match the mph readouts.
pub const METRIC_UNITS: bool = false;

// ---- race panel: the distance to the next checkpoint (Gui/Flow/HUD/Components/BrnEventInfo.cpp) ----

/// `KF_DISTANCE_WARNING_THRESHOLD_METRIC` (BrnEventInfo.cpp:54): the near-finish band.
const WARNING_METRIC_M: f32 = 1000.0;
/// `KF_DISTANCE_WARNING_THRESHOLD_IMPERIAL` (BrnEventInfo.cpp:55): one mile.
const WARNING_IMPERIAL_M: f32 = 1609.344;
/// The large-distance conversions from metres (`UpdateRace`'s proximity, BrnEventInfo.cpp:1900-1901).
const KM_PER_METRE: f32 = 0.001;
const MILES_PER_METRE: f32 = 0.000_621_370_97;
/// `KF_CHECKPOINT_DISTANCE_FUDGE` (bp_events `route.rs`): a straight line to the gate, times 1.35.
const CHECKPOINT_FUDGE: f32 = 1.35;

/// The race's distance to the next checkpoint gate. The console reads the AI route here; the viewer
/// has no AI route graph, so it takes the same straight-line estimate the decomp uses without one.
pub fn distance_to_next_checkpoint(player: Vec3, gate: Vec3) -> f32 {
    player.distance(gate) * CHECKPOINT_FUDGE
}

/// The near-finish band in metres for the unit system.
pub fn warning_threshold_m(metric: bool) -> f32 {
    if metric {
        WARNING_METRIC_M
    } else {
        WARNING_IMPERIAL_M
    }
}

/// `LanguageManager::FormatLargeDistanceString` (CgsLanguageManager.cpp:918): scaled to km or miles and
/// printed with one decimal. The unit words are host captions; the console takes them from its string table.
pub fn large_distance_text(metres: f32, metric: bool) -> String {
    let (scale, unit) = if metric {
        (KM_PER_METRE, "KM")
    } else {
        (MILES_PER_METRE, "MI")
    };
    format!("{:.1} {unit}", metres.max(0.0) * scale)
}

/// The panel flashes once the distance is inside the warning band (`!(distance > threshold)`, BrnEventInfo.cpp:1886).
pub fn is_near_finish(metres: f32, metric: bool) -> bool {
    metres <= warning_threshold_m(metric)
}

/// The proportion bar that fills as the car closes on the checkpoint (`mDistanceInterpolator`,
/// BrnEventInfo.cpp:1901-1903): `1 - distance * factor`, clamped to 0..=1.
pub fn near_finish_fill(metres: f32, metric: bool) -> f32 {
    let scale = if metric {
        KM_PER_METRE
    } else {
        MILES_PER_METRE
    };
    (1.0 - metres.max(0.0) * scale).clamp(0.0, 1.0)
}

// ---- results pages (Gui/Flow/PostEvent/States/Offline/BrnOfflineInstantResults.cpp) ----

/// The presentation sub-states of the offline instant results, in the order `GetNextSubstate` visits them
/// (`EResultsActiveSubStates`). `RankUpText` is never selected by `SelectSubstates`, so it has no variant.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ResultsPage {
    Results,
    ResultsTwo,
    TakePhoto,
    RankUpLicense,
    CarUnlock,
    FreeCarUnlock,
    RankUpRivals,
    Leaving,
}

/// What `SelectSubstates` (BrnOfflineInstantResults.cpp, @0x824D59B0) reads from the results record.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ResultsFlags {
    /// The ordinary pages run (the cache's presentation-suppressed flag is clear).
    pub presentation: bool,
    /// `meFinishedGameModeType == 4`: the second results page.
    pub second_page: bool,
    /// `mbHasRankedUp`: the licence rank-up page.
    pub ranked_up: bool,
    /// `WillShowCredits()`: suppresses the unlock pages.
    pub credits: bool,
    /// An extra-large car was unlocked (`IsXSCarInUnlockedArray`).
    pub car_unlock: bool,
    /// `mbHasUnlockedFreeCar`.
    pub free_car: bool,
    /// `mNewlyUnlockedRivalID != 0`.
    pub new_rival: bool,
    /// The run was lost: `ResetStateTimer` gives the leaving page 1.5 s instead of 0.5 s.
    pub lost: bool,
}

/// The pages the state machine visits, in order, with their dwell seconds (`ResetStateTimer`). `None` is a
/// page with no timer of its own (the C++ default of 0 s): the page ends on its own update.
pub fn results_timeline(f: ResultsFlags) -> Vec<(ResultsPage, Option<f32>)> {
    let mut v = Vec::new();
    if f.presentation {
        v.push((ResultsPage::Results, Some(4.5)));
        if f.second_page {
            v.push((ResultsPage::ResultsTwo, Some(3.0)));
        }
        v.push((ResultsPage::TakePhoto, Some(2.0)));
        if f.ranked_up {
            v.push((ResultsPage::RankUpLicense, Some(9.0)));
        }
    }
    if !f.credits {
        if f.car_unlock {
            v.push((ResultsPage::CarUnlock, Some(7.4)));
        }
        if f.free_car {
            v.push((ResultsPage::FreeCarUnlock, None));
        }
        if f.new_rival {
            v.push((ResultsPage::RankUpRivals, None));
        }
    }
    v.push((ResultsPage::Leaving, Some(if f.lost { 1.5 } else { 0.5 })));
    v
}

/// The page showing `elapsed` seconds into the timeline. Untimed pages take no time. `None` once the timed pages are over.
pub fn results_page_at(
    timeline: &[(ResultsPage, Option<f32>)],
    elapsed: f32,
) -> Option<ResultsPage> {
    let mut start = 0.0;
    for &(page, dwell) in timeline {
        let Some(d) = dwell else { continue };
        if elapsed < start + d {
            return Some(page);
        }
        start += d;
    }
    None
}

// ---- Road Rage damage (Gui/BrnGuiHudMessageAnalyzer.cpp, GameState/ModeManager/Scoring) ----

/// How close the player's car is to being totalled in Road Rage.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DamageState {
    Sound,
    /// `mbOneMoreCrashToTotalled` (GuiEventRoadRagePlayerDamage byte +4): the next crash totals the car.
    OneMoreToTotalled,
    Totalled,
}

/// Road Rage's crash allowance (`OnRoadRagePlayerCrashed`: the car is totalled at the last allowed crash).
pub fn damage_state(wrecks: u32, max_wrecks: u32) -> DamageState {
    if wrecks >= max_wrecks {
        DamageState::Totalled
    } else if wrecks.saturating_add(1) == max_wrecks {
        DamageState::OneMoreToTotalled
    } else {
        DamageState::Sound
    }
}

// ---- boost gauge fire and shatter (Gui/CustomRenderer/Renderers/BrnBoostBarRenderer.cpp) ----

/// One frame of the boost payload (`GuiEventBoostInfo`) that the gauge's state machine reads.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BoostSample {
    pub amount: f32,
    pub max: f32,
    /// The boost type index: 0 danger, 1 aggression, 2 stunt (the colour table order).
    pub boost_type: usize,
    pub boosting: bool,
    /// `mbBoostIsFull`: the chained-boost (fire) ramp is keyed while this holds.
    pub full: bool,
}

/// A max-boost change beyond this moves a chunk (`lfMaxDelta` > 15 gain, < -15 loss).
pub const CHUNK_JUMP: f32 = 15.0;
/// `KF_CHUNK_GAIN_TRANSITION_TIME`: the gained chunk flies in over 0.5 s.
pub const CHUNK_GAIN_SECONDS: f32 = 0.5;
/// The jolt after a gained chunk lands: a damped 7 Hz shake for 0.75 s (RenderComponent, step (b)).
pub const CHUNK_GAIN_SHAKE_SECONDS: f32 = 0.75;
/// `KF_CHUNK_LOSS_DELAY`: the lost chunk waits 0.25 s after the pre-shake.
pub const CHUNK_LOSS_DELAY_SECONDS: f32 = 0.25;
/// `KF_CHUNK_LOSS_TRANSITION_TIME`: the shatter runs for 1.25 s.
pub const CHUNK_LOSS_SECONDS: f32 = 1.25;
/// `KI_CHUNK_LOSS_MAX_NUM_SHARDS` (BrnBoostBarRenderer.h:213).
pub const SHARDS: usize = 48;
/// The chained-boost ramp: `mChainedBoostInterpolator` runs 0 to 1 over 0.8 s (Update, step 7).
pub const CHAINED_RAMP_SECONDS: f32 = 0.8;
/// `mBoostFlameInterpolator` rates: +6 per second while boosting, -1 otherwise.
const FLAME_RISE: f32 = 6.0;
const FLAME_FALL: f32 = 1.0;
/// Shard k starts 1/192 s after shard k+1 (`CalculateBoostShardLifetime`).
const SHARD_STAGGER_SECONDS: f32 = 0.005_208_333_5;

/// One shard of a shattered chunk: its velocity in bar proportions per second.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Shard {
    pub vx: f32,
    pub vy: f32,
}

/// A chunk lost from the bar: the shatter window and its shards.
#[derive(Debug, Clone, PartialEq)]
pub struct ChunkLoss {
    /// When the shards start to leave (the loss time plus the pre-shake delay).
    pub start: f32,
    pub end: f32,
    /// The max boost before the loss; the lost width is `prev_max - max`.
    pub prev_max: f32,
    pub shards: [Shard; SHARDS],
}

/// The gauge's state that spans frames: the chained (fire) ramp, the boost flame, the flying chunk after a gain
/// and the shatter after a loss. Keep one per car and call [`BoostFx::update`] once a frame before drawing.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct BoostFx {
    prev: Option<BoostSample>,
    last_time: Option<f32>,
    /// The start of the chained ramp, keyed when the bar first reads full. Cleared when the bar falls
    /// below max - 0.5 while not boosting (`mChainedBoostInterpolator.Invalidate`).
    pub chained_start: Option<f32>,
    /// The chunk gained most recently: its start time, and the max it grew from.
    pub chunk_gain_start: Option<f32>,
    pub chunk_gain_prev_max: f32,
    /// When the last gained chunk landed (the start of its jolt).
    pub shake_start: Option<f32>,
    pub chunk_loss: Option<ChunkLoss>,
    /// `mfIsBoostingProp`: the boost flame, 0..=1.
    pub flame: f32,
}

/// A deterministic value in 0..1 from the shard index and a salt. The console draws these from its LCG;
/// the port keeps the shape without reproducing the sequence.
fn unit(index: usize, salt: u32) -> f32 {
    let mut s = (index as u32)
        .wrapping_mul(2_654_435_761)
        .wrapping_add(salt.wrapping_mul(40_503));
    s ^= s >> 15;
    s = s.wrapping_mul(0x2c1b_3c6d);
    s ^= s >> 12;
    (s >> 8) as f32 / 16_777_216.0
}

impl BoostFx {
    /// Advance one frame at clock `now` (seconds) with this frame's payload.
    pub fn update(&mut self, now: f32, s: BoostSample) {
        let dt = self.last_time.map_or(0.0, |t| (now - t).max(0.0));
        self.last_time = Some(now);
        let rate = if s.boosting { FLAME_RISE } else { -FLAME_FALL };
        self.flame = (self.flame + rate * dt).clamp(0.0, 1.0);

        // a gained chunk that has landed starts its jolt (the console does this when the ramp finishes)
        if let Some(start) = self.chunk_gain_start {
            if now - start >= CHUNK_GAIN_SECONDS {
                self.shake_start = Some(now);
                self.chunk_gain_start = None;
            }
        }
        if self.chunk_loss.as_ref().is_some_and(|c| now >= c.end) {
            self.chunk_loss = None;
        }

        if let Some(p) = self.prev {
            let max_delta = s.max - p.max;
            if max_delta > CHUNK_JUMP && p.max > 0.0 {
                self.chunk_gain_start = Some(now);
                self.chunk_gain_prev_max = p.max;
            } else if max_delta < -CHUNK_JUMP {
                let start = now + CHUNK_LOSS_DELAY_SECONDS;
                let mut shards = [Shard { vx: 0.0, vy: 0.0 }; SHARDS];
                for (i, shard) in shards.iter_mut().enumerate() {
                    *shard = Shard {
                        vx: unit(i, 1) * 0.2,
                        vy: -unit(i, 2) * 0.6,
                    };
                }
                self.chunk_loss = Some(ChunkLoss {
                    start,
                    end: start + CHUNK_LOSS_SECONDS,
                    prev_max: p.max,
                    shards,
                });
            }
        }

        if s.full {
            if self.chained_start.is_none() {
                self.chained_start = Some(now);
            }
        } else if !s.boosting && s.amount < s.max - 0.5 {
            self.chained_start = None;
        }
        self.prev = Some(s);
    }

    /// The chained ramp's progress, or `None` when the ramp is not keyed (the danger bar is then "inactive").
    pub fn chained_progress(&self, now: f32) -> Option<f32> {
        self.chained_start
            .map(|s| ((now - s) / CHAINED_RAMP_SECONDS).clamp(0.0, 1.0))
    }

    /// Whether a gained chunk is still flying in (`mChainedBoostInterpolator.IsActive`-style window).
    pub fn chunk_gain_active(&self, now: f32) -> bool {
        self.chunk_gain_start
            .is_some_and(|s| now >= s && now - s < CHUNK_GAIN_SECONDS)
    }

    /// The flying chunk's progress 0..=1 while [`BoostFx::chunk_gain_active`].
    pub fn chunk_gain_progress(&self, now: f32) -> f32 {
        self.chunk_gain_start
            .map_or(0.0, |s| ((now - s) / CHUNK_GAIN_SECONDS).clamp(0.0, 1.0))
    }

    /// The horizontal jolt after a gained chunk lands, in bar proportions (RenderComponent, step (b)).
    pub fn shake_offset(&self, now: f32) -> f32 {
        match self.shake_start {
            Some(s) if now >= s && now - s < CHUNK_GAIN_SHAKE_SECONDS => {
                let e = now - s;
                (1.0 - e / CHUNK_GAIN_SHAKE_SECONDS) * -0.012 * (e * 43.9823).sin()
            }
            _ => 0.0,
        }
    }

    /// The lead-in shake before a chunk tears off: ramps up over the 0.25 s delay (RenderComponent, step (c)).
    pub fn pre_shake_offset(&self, now: f32) -> f32 {
        match &self.chunk_loss {
            Some(c) if now < c.start => {
                let ramp = 1.0 - ((c.start - now) * 4.0).min(1.0);
                ramp * 0.008 * (now * 97.0).sin()
            }
            _ => 0.0,
        }
    }

    /// Whether the shatter is on screen at `now`.
    pub fn shattering(&self, now: f32) -> bool {
        self.chunk_loss.as_ref().is_some_and(|c| now < c.end)
    }
}

/// `CalculateBoostShardLifetime`: the time since shard `index` started to leave; zero before it does.
pub fn shard_lifetime(loss: &ChunkLoss, index: usize, now: f32) -> f32 {
    let start = (SHARDS - index) as f32 * SHARD_STAGGER_SECONDS + loss.start;
    if start <= now {
        now - start
    } else {
        0.0
    }
}

/// `CalculateBoostShardAlpha`: full for the first three quarters of a shard's life, a linear fade over the
/// last quarter, nothing past one second. Returns 0..=1.
pub fn shard_alpha(lifetime: f32) -> f32 {
    if lifetime > 1.0 {
        0.0
    } else if lifetime <= 0.75 {
        1.0
    } else {
        1.0 - (lifetime - 0.75) * 4.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(amount: f32, max: f32, boosting: bool, full: bool) -> BoostSample {
        BoostSample {
            amount,
            max,
            boost_type: 2,
            boosting,
            full,
        }
    }

    #[test]
    fn distance_to_the_checkpoint_is_the_fudged_straight_line() {
        let d = distance_to_next_checkpoint(Vec3::ZERO, Vec3::new(300.0, 0.0, 400.0));
        assert!((d - 500.0 * 1.35).abs() < 1e-3, "{d}");
    }

    #[test]
    fn large_distance_reads_one_decimal_in_miles_or_km() {
        assert_eq!(large_distance_text(1609.344, false), "1.0 MI");
        assert_eq!(large_distance_text(2500.0, true), "2.5 KM");
        assert_eq!(large_distance_text(-5.0, true), "0.0 KM");
    }

    #[test]
    fn near_finish_is_the_warning_band_and_the_bar_fills_across_it() {
        assert!(!is_near_finish(1609.5, false));
        assert!(is_near_finish(1609.344, false));
        assert!(is_near_finish(1000.0, true) && !is_near_finish(1000.5, true));
        assert!(near_finish_fill(1609.344, false) < 1e-4);
        assert!((near_finish_fill(804.672, false) - 0.5).abs() < 1e-3);
        assert_eq!(near_finish_fill(0.0, false), 1.0);
    }

    #[test]
    fn results_run_in_console_order_with_the_console_dwells() {
        let win = ResultsFlags {
            presentation: true,
            ..Default::default()
        };
        let tl = results_timeline(win);
        let pages: Vec<ResultsPage> = tl.iter().map(|p| p.0).collect();
        assert_eq!(
            pages,
            [
                ResultsPage::Results,
                ResultsPage::TakePhoto,
                ResultsPage::Leaving
            ]
        );
        assert_eq!(tl[0].1, Some(4.5));
        assert_eq!(tl[2].1, Some(0.5));
        assert_eq!(results_page_at(&tl, 0.0), Some(ResultsPage::Results));
        assert_eq!(results_page_at(&tl, 4.5), Some(ResultsPage::TakePhoto));
        assert_eq!(results_page_at(&tl, 6.5), Some(ResultsPage::Leaving));
        assert_eq!(results_page_at(&tl, 7.0), None);
    }

    #[test]
    fn every_optional_page_is_selected_in_enum_order_and_a_loss_leaves_longer() {
        let all = ResultsFlags {
            presentation: true,
            second_page: true,
            ranked_up: true,
            car_unlock: true,
            free_car: true,
            new_rival: true,
            lost: true,
            ..Default::default()
        };
        let pages: Vec<ResultsPage> = results_timeline(all).iter().map(|p| p.0).collect();
        assert_eq!(
            pages,
            [
                ResultsPage::Results,
                ResultsPage::ResultsTwo,
                ResultsPage::TakePhoto,
                ResultsPage::RankUpLicense,
                ResultsPage::CarUnlock,
                ResultsPage::FreeCarUnlock,
                ResultsPage::RankUpRivals,
                ResultsPage::Leaving,
            ]
        );
        assert_eq!(results_timeline(all).last().unwrap().1, Some(1.5));
    }

    #[test]
    fn credits_suppress_the_unlock_pages_but_not_the_leaving_page() {
        let f = ResultsFlags {
            presentation: false,
            credits: true,
            car_unlock: true,
            free_car: true,
            new_rival: true,
            ..Default::default()
        };
        let pages: Vec<ResultsPage> = results_timeline(f).iter().map(|p| p.0).collect();
        assert_eq!(pages, [ResultsPage::Leaving]);
    }

    #[test]
    fn road_rage_warns_one_crash_before_the_totalled_car() {
        assert_eq!(damage_state(0, 4), DamageState::Sound);
        assert_eq!(damage_state(2, 4), DamageState::Sound);
        assert_eq!(damage_state(3, 4), DamageState::OneMoreToTotalled);
        assert_eq!(damage_state(4, 4), DamageState::Totalled);
        assert_eq!(damage_state(9, 4), DamageState::Totalled);
    }

    #[test]
    fn the_chained_ramp_keys_once_and_clears_when_the_bar_drops_away() {
        let mut fx = BoostFx::default();
        fx.update(0.0, sample(100.0, 100.0, false, true));
        assert_eq!(fx.chained_progress(0.0), Some(0.0));
        assert!((fx.chained_progress(0.4).unwrap() - 0.5).abs() < 1e-5);
        assert_eq!(fx.chained_progress(2.0), Some(1.0));
        // a later full frame does not restart the ramp
        fx.update(1.0, sample(100.0, 100.0, false, true));
        assert_eq!(fx.chained_progress(1.0), Some(1.0));
        // not boosting and below max - 0.5: the ramp is invalidated
        fx.update(1.1, sample(40.0, 100.0, false, false));
        assert_eq!(fx.chained_progress(1.1), None);
        // while boosting it stays keyed even though the bar is down
        fx.update(1.2, sample(100.0, 100.0, false, true));
        fx.update(1.3, sample(60.0, 100.0, true, false));
        assert!(fx.chained_progress(1.3).is_some());
    }

    #[test]
    fn the_flame_rises_while_boosting_and_falls_slowly_after() {
        let mut fx = BoostFx::default();
        fx.update(0.0, sample(50.0, 100.0, true, false));
        fx.update(0.1, sample(50.0, 100.0, true, false));
        assert!((fx.flame - 0.6).abs() < 1e-5, "{}", fx.flame);
        fx.update(1.0, sample(50.0, 100.0, false, false));
        assert!((fx.flame - 0.0).abs() < 1e-5, "{}", fx.flame);
    }

    #[test]
    fn a_big_gain_flies_a_chunk_then_shakes() {
        let mut fx = BoostFx::default();
        fx.update(0.0, sample(50.0, 60.0, false, false));
        fx.update(0.1, sample(50.0, 100.0, false, false));
        assert!(fx.chunk_gain_active(0.1));
        assert_eq!(fx.chunk_gain_prev_max, 60.0);
        assert!((fx.chunk_gain_progress(0.35) - 0.5).abs() < 1e-5);
        fx.update(0.7, sample(50.0, 100.0, false, false));
        assert!(!fx.chunk_gain_active(0.7));
        assert!(fx.shake_offset(0.8).abs() > 0.0 && fx.shake_offset(0.7 + 0.8) == 0.0);
    }

    #[test]
    fn a_big_loss_shatters_48_shards_on_the_console_timing_and_then_clears() {
        let mut fx = BoostFx::default();
        fx.update(0.0, sample(100.0, 100.0, false, false));
        fx.update(1.0, sample(50.0, 70.0, false, false));
        let loss = fx.chunk_loss.clone().expect("a shatter");
        assert_eq!(loss.shards.len(), 48);
        assert_eq!(loss.prev_max, 100.0);
        assert!((loss.start - 1.25).abs() < 1e-5 && (loss.end - 2.5).abs() < 1e-5);
        assert!(fx.shattering(2.4) && !fx.shattering(2.6));
        // shard 47 leaves first, one 1/192 s after the chunk's start; shard 0 leaves last (48 staggers)
        assert_eq!(shard_lifetime(&loss, 47, 1.25), 0.0);
        assert!((shard_lifetime(&loss, 47, 1.26) - (0.01 - 0.0052083335)).abs() < 1e-4);
        assert!((shard_lifetime(&loss, 0, 1.25 + 0.25) - 0.0).abs() < 1e-5);
        // the lead-in shake ramps in before the start and is gone after it
        assert!(fx.pre_shake_offset(1.2).abs() <= 0.008);
        assert_eq!(fx.pre_shake_offset(1.3), 0.0);
        fx.update(2.6, sample(50.0, 70.0, false, false));
        assert!(fx.chunk_loss.is_none());
    }

    #[test]
    fn shard_alpha_is_full_then_fades_then_is_gone() {
        assert_eq!(shard_alpha(0.0), 1.0);
        assert_eq!(shard_alpha(0.75), 1.0);
        assert!((shard_alpha(0.875) - 0.5).abs() < 1e-5);
        assert_eq!(shard_alpha(1.01), 0.0);
    }

    #[test]
    fn unit_values_are_deterministic_and_in_range() {
        for i in 0..SHARDS {
            let u = unit(i, 1);
            assert!((0.0..1.0).contains(&u));
            assert_eq!(u, unit(i, 1));
        }
    }
}
