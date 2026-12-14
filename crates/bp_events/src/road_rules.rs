//! Road Rules (`BrnGameState::RoadRulesManager` + the record half of `StreetManager`): per-road
//! Time and Showtime records kept while free driving. Owner: road-rules track (agent 5).
//!
//! References (D:/recomp/b5-decomp/src/GameSource/GameState):
//! - RoadRules/BrnRoadRulesManager_wR_02.cpp: `Construct`, `Update`, `UpdateSwitchingRoadRulesOnOrOff`,
//!   `UpdateActiveRoadRule`
//! - RoadRules/BrnRoadRulesManager_wR_01.cpp: `OnStartRule`, `UpdateTimeRule`, `OnEndRule`, `OnScoreCompleted`
//! - RoadRules/BrnRoadRulesManager_wR_03.cpp: `OnRoadLimit`, `OnShowtimeStart`
//! - RoadRules/BrnRoadRulesManager.cpp: `OnEnterRoad` @0x823481E8, `OnLeaveRoad` @0x82348320
//! - GameStateModule_RoadRules.cpp: `GameStateModule::UpdateRoadRulesManager` @0x82381258
//! - StreetData/BrnGameStateStreetManager.cpp: `UpdateUpcomingStreets` @0x82350A88 (player AI
//!   section -> road), `GetRoadIndexFromAISectionIndex` @0x82326478
//! - StreetData/BrnGameStateStreetManager_wC_00.cpp: `StreetManager::ProcessNewRoadScore` @0x823496C8
//! - SharedClasses/StreetData/BrnChallengeData.cpp: score ranges and `CompareTimeScores` @0x82674CF8 /
//!   `CompareCrashScores` @0x82674D30
//! - ModeManager/Scoring/BrnScoringSystem_UpdateB.cpp: `ScoringSystem::DetectPlayerStationary`
//!   @0x82320008 (the no-input timer)
//! - TriggerQueryManager/BrnTriggerQueryManager.cpp: road-limit dispatch (entry = v . dir > 0)
//!
//! How it works (retail):
//! - The current road is the road of the player's AI section (section -> street -> road). Off
//!   every road (junctions, shortcuts, unnamed roads) for [`IN_ROAD_TIMEOUT`] seconds, the last
//!   road is left.
//! - A Time Road Rule attempt starts when the player crosses one of the road's two road-limit
//!   regions in the entry direction (not crashing, Time rule selected). It is scored when the
//!   player next crosses the limit region at the road's OTHER end: the whole length must be
//!   driven. It ends unscored when the player's road changes, input stops for
//!   [`NO_INPUT_QUIT_TIME`] s, the clock passes 2 x par, or any other limit is crossed.
//! - A Showtime started on a road scores that road's Showtime record when it ends.
//! - Personal bests: any valid score better than the stored one replaces it. The road is "ruled"
//!   (the new-high-score notification) the first time the personal best beats par.
use crate::catalog::{Catalog, Road};
use crate::io::{Frame, Notice, Output};
use glam::{Vec2, Vec3};

/// `KF_SECONDS_TO_MILLISECONDS` (BrnRoadRulesManager_wR_01.cpp).
pub const SECONDS_TO_MILLISECONDS: f32 = 1000.0;
/// `KF_TIME_RULE_TIMEOUT_PROPORTION`: an attempt is abandoned past par x 2.
pub const TIME_RULE_TIMEOUT_PROPORTION: f32 = 2.0;
/// `KF_WARNING_TIME_BEFORE_END`.
pub const WARNING_TIME_BEFORE_END: f32 = 5.0;
/// `KF_WARNING_SPACING`.
pub const WARNING_SPACING: f32 = 1.0;
/// `KI_NUM_TIME_WARNINGS` (writable data, value 6).
pub const NUM_TIME_WARNINGS: i32 = 6;
/// `KI_DEFAULT_ONLINE_TIME`: the "best" used when there is no personal best. OnStartRule then takes
/// min(par, this) offline, i.e. a 0.6 s target. UNCERTAIN: transcribed as recovered (the value is
/// 600 and the code scales it by 0.001 like every other score); it only drives the warnings/HUD.
pub const DEFAULT_ONLINE_TIME_MS: i32 = 600;
/// `KF_ROAD_RULE_RESET_TIME` (mutable global, 32.0f): a Showtime-selected rule drops back to none
/// this long after the Showtime, unless the player picked a rule.
pub const ROAD_RULE_RESET_TIME: f32 = 32.0;
/// `KF_IN_ROAD_TIMEOUT` (15.0f).
pub const IN_ROAD_TIMEOUT: f32 = 15.0;
/// `KF_ROAD_RULE_NO_INPUT_QUIT_TIME` (5.0f).
pub const NO_INPUT_QUIT_TIME: f32 = 5.0;
/// `OnRoadLimit`: an attempt finishing within 2.5 s asserts in retail (impossible by design).
pub const MIN_POSSIBLE_TIME: f32 = 2.5;
/// `RoadRulesManager::Update`: the first-time Road Rules tip (and automatic Time rule) comes after
/// this long in free burn.
pub const FIRST_RULE_DELAY: f32 = 3.0;
/// `ProgressionManager::AreRoadRulesAvailable` @0x82311520: 4 medals (or a ruled road).
pub const MEDALS_FOR_ROAD_RULES: u32 = 4;
/// `ScoreList::KAI_MAX_SCORES` = { 600000, 1000000000 }, minimums 0 (BrnChallengeData.cpp).
pub const MAX_TIME_MS: i32 = 600_000;
pub const MAX_SHOWTIME_SCORE: i64 = 1_000_000_000;
/// `DetectPlayerStationary` thresholds: gas / brake / |steer| > 0.1 is input.
pub const INPUT_THRESHOLD: f32 = 0.1;
/// Height window (m) between the player and an AI section's portal height for the section to
/// count. UNCERTAIN: the retail section tracker (RaceCarEntityModule::UpdateCurrentAISection) is
/// not in the decomp; AI sections are 2D footprints, so overpasses need a height test.
pub const SECTION_HEIGHT_TOLERANCE: f32 = 8.0;

/// `EActiveRoadRule`, offline half (the online flavours are not ported).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ActiveRule {
    #[default]
    None,
    Time,
    Showtime,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RoadRecord {
    pub road: u16,
    /// Personal best time in seconds (stored as whole milliseconds, like the profile).
    pub best_time: Option<f32>,
    pub best_showtime: Option<u64>,
}

/// What the HUD shows for Road Rules.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct RoadRulesHud {
    pub rule: ActiveRule,
    pub current_road: Option<u16>,
    /// The road of the running Time attempt, its clock and target (seconds).
    pub time_road: Option<u16>,
    pub time: f32,
    pub target: f32,
    /// Seconds to the target at the last countdown warning (action 283), if any this attempt.
    pub last_warning: Option<f32>,
    /// The result of the last attempt that ended: (road, showtime?, score, valid).
    pub last_end: Option<(u16, bool, f64, bool)>,
    /// The last road ruled for the first time: (road, showtime?).
    pub last_ruled: Option<(u16, bool)>,
}

#[derive(Debug, Clone)]
pub struct RoadRules {
    pub records: Vec<RoadRecord>,
    /// `miLastRoadIndex`: the road the player is on (STREETDATA road index).
    pub current_road: Option<u16>,
    /// `meActiveRoadRule`.
    pub active_rule: ActiveRule,
    /// `ProgressionManager::AreRoadRulesAvailable`. The host should set it from progression
    /// (`wins >= MEDALS_FOR_ROAD_RULES`); defaults to true so a save-less runtime has the rules.
    pub available: bool,
    /// `Profile::HasPlayerSeenTrainingType(E_TRAINING_TYPE_ROAD_RULES_ON)`.
    pub seen_rules_tip: bool,
    pub hud: RoadRulesHud,
    /// `maiChallengeRoadIndex[E_SCORE_TYPE_TIME]`.
    time_road: Option<u16>,
    /// `mLastLimitId`.
    last_limit_id: u64,
    time: f32,
    time_timeout: f32,
    time_target: f32,
    next_warning: f32,
    warnings_done: i32,
    in_road_timeout: f32,
    allow_exit_after_timeout: bool,
    exit_time: f32,
    no_input_time: f32,
    free_drive_time: f32,
    start_was_down: bool,
    prev_pos: Option<Vec3>,
    /// Index into `Catalog::roads` and span of the section the player was last found in.
    section: Option<(usize, usize)>,
    /// The road and rule when an event interrupted free drive (Showtime scores against it).
    road_at_interrupt: Option<u16>,
    rule_at_interrupt: Option<ActiveRule>,
    /// Par targets per road (index, time s, showtime), cached from the catalog on update so a
    /// Showtime can be scored without it.
    targets: Vec<(u16, f32, u32)>,
}

impl Default for RoadRules {
    /// `RoadRulesManager::Construct`.
    fn default() -> Self {
        Self {
            records: Vec::new(),
            current_road: None,
            active_rule: ActiveRule::None,
            available: true,
            seen_rules_tip: false,
            hud: RoadRulesHud::default(),
            time_road: None,
            last_limit_id: 0,
            time: 0.0,
            time_timeout: 0.0,
            time_target: 0.0,
            next_warning: 0.0,
            warnings_done: 0,
            in_road_timeout: 0.0,
            allow_exit_after_timeout: true,
            exit_time: 0.0,
            no_input_time: 0.0,
            free_drive_time: 0.0,
            start_was_down: false,
            prev_pos: None,
            section: None,
            road_at_interrupt: None,
            rule_at_interrupt: None,
            targets: Vec::new(),
        }
    }
}

/// `AISection::IsInside` @0x82677058: convex point-in-quad on the (x, z) plane.
pub fn inside_quad(c: &[Vec2; 4], p: Vec2) -> bool {
    let mut sign = 0.0f32;
    for i in 0..4 {
        let (a, b) = (c[i], c[(i + 1) % 4]);
        let cross = (b - a).perp_dot(p - a);
        if cross != 0.0 {
            if sign != 0.0 && cross.signum() != sign {
                return false;
            }
            sign = cross.signum();
        }
    }
    true
}

fn span_matches(road: &Road, span: usize, p: Vec3) -> Option<f32> {
    let s = road.spans.get(span)?;
    if !inside_quad(&s.corners, Vec2::new(p.x, p.z)) {
        return None;
    }
    let dy = (p.y - (s.start.y + s.end.y) * 0.5).abs();
    (dy <= SECTION_HEIGHT_TOLERANCE).then_some(dy)
}

/// The player's road: `GetRoadIndexFromAISectionIndex(GetRaceCarAISection(player))`. Keeps the
/// previous section while the player is still in it, else the best (height-closest) road section
/// containing the point. Returns (index into `Catalog::roads`, span index).
pub fn locate_road(catalog: &Catalog, p: Vec3, hint: Option<(usize, usize)>) -> Option<(usize, usize)> {
    if let Some((r, s)) = hint {
        if catalog.roads.get(r).and_then(|road| span_matches(road, s, p)).is_some() {
            return Some((r, s));
        }
    }
    let mut best: Option<(f32, usize, usize)> = None;
    for (ri, road) in catalog.roads.iter().enumerate() {
        for (si, s) in road.spans.iter().enumerate() {
            let c = &s.corners;
            let (min, max) = (c[0].min(c[1]).min(c[2]).min(c[3]), c[0].max(c[1]).max(c[2]).max(c[3]));
            if p.x < min.x || p.x > max.x || p.z < min.y || p.z > max.y {
                continue;
            }
            if let Some(dy) = span_matches(road, si, p) {
                if best.map_or(true, |b| dy < b.0) {
                    best = Some((dy, ri, si));
                }
            }
        }
    }
    best.map(|(_, r, s)| (r, s))
}

/// `CompareTimeScores` @0x82674CF8: true when `a` beats `b` (a 0 time beats everything).
fn time_beats(a: i32, b: i32) -> bool {
    if a == 0 {
        return true;
    }
    if b == 0 {
        return false;
    }
    a < b
}

impl RoadRules {
    pub fn record(&self, road: u16) -> Option<&RoadRecord> {
        self.records.iter().find(|r| r.road == road)
    }
    fn record_mut(&mut self, road: u16) -> &mut RoadRecord {
        if let Some(i) = self.records.iter().position(|r| r.road == road) {
            return &mut self.records[i];
        }
        self.records.push(RoadRecord { road, best_time: None, best_showtime: None });
        self.records.last_mut().unwrap()
    }
    fn road<'a>(catalog: &'a Catalog, index: u16) -> Option<&'a Road> {
        catalog.roads.iter().find(|r| r.index == index)
    }
    /// Whether the player's personal best beats par (`HasPlayerBeatenParScore`).
    pub fn is_ruled(&self, catalog: &Catalog, road: u16, showtime: bool) -> bool {
        let (Some(rec), Some(r)) = (self.record(road), Self::road(catalog, road)) else { return false };
        if showtime {
            rec.best_showtime.is_some_and(|s| s > r.showtime_target as u64)
        } else {
            rec.best_time.is_some_and(|t| time_beats((t * SECONDS_TO_MILLISECONDS).round() as i32, (r.time_target * SECONDS_TO_MILLISECONDS).round() as i32))
        }
    }
    pub fn time_rule_active(&self) -> bool {
        self.time_road.is_some()
    }

    /// The start-event button / programmatic rule choice (`SetActiveRoadRule`).
    pub fn set_active_rule(&mut self, rule: ActiveRule) {
        if rule != ActiveRule::Time {
            self.end_time(false);
        }
        self.active_rule = rule;
        self.allow_exit_after_timeout = false;
        self.sync_hud();
    }

    /// `UpdateActiveRoadRule`, offline: NONE -> Time -> Showtime -> NONE. DEVIATION: retail also
    /// steps through the online Time / online Showtime selections.
    fn cycle_rule(&mut self, out: &mut Output) {
        match self.active_rule {
            ActiveRule::None => {
                if self.available {
                    self.active_rule = ActiveRule::Time;
                    self.allow_exit_after_timeout = false;
                }
            }
            ActiveRule::Time => {
                self.end_rule_time(out, false);
                self.allow_exit_after_timeout = false;
                self.active_rule = ActiveRule::Showtime;
            }
            ActiveRule::Showtime => self.active_rule = ActiveRule::None,
        }
        if self.active_rule == ActiveRule::None {
            self.allow_exit_after_timeout = true;
        }
    }

    /// `OnEnterRoad` / `OnLeaveRoad` pair (actions 274 / 273).
    fn change_road(&mut self, road: u16, out: &mut Output) {
        out.notice(Notice::RoadEntered { road });
        self.current_road = Some(road);
    }

    /// `OnStartRule(road, E_SCORE_TYPE_TIME, false)` (offline arm).
    fn start_time(&mut self, catalog: &Catalog, road: u16) {
        let Some(r) = Self::road(catalog, road) else { return };
        self.time_road = Some(road);
        self.time = 0.0;
        let par_ms = (r.time_target * SECONDS_TO_MILLISECONDS).round() as i32;
        self.time_timeout = par_ms as f32 * (1.0 / SECONDS_TO_MILLISECONDS) * TIME_RULE_TIMEOUT_PROPORTION;
        let best_ms = self.record(road).and_then(|x| x.best_time).map_or(DEFAULT_ONLINE_TIME_MS, |t| (t * SECONDS_TO_MILLISECONDS).round() as i32);
        let best = par_ms.min(best_ms);
        self.warnings_done = 0;
        self.time_target = best as f32 * (1.0 / SECONDS_TO_MILLISECONDS);
        self.next_warning = self.time_target - WARNING_TIME_BEFORE_END;
        // mbAllowExitRoadRulesAfterTimeout &= lbAllowTimeout (false here).
        self.allow_exit_after_timeout = false;
        self.hud.last_warning = None;
    }

    /// `OnEndRule(E_SCORE_TYPE_TIME, scoring)`. Returns the road it ended on.
    fn end_time(&mut self, scoring: bool) -> Option<u16> {
        let road = self.time_road.take()?;
        self.hud.last_end = Some((road, false, self.time as f64, scoring));
        Some(road)
    }
    fn end_rule_time(&mut self, out: &mut Output, scoring: bool) {
        let Some(road) = self.time_road else { return };
        if scoring {
            // OnScoreCompleted: the time in whole (truncated) milliseconds.
            let ms = (self.time * SECONDS_TO_MILLISECONDS) as i32;
            self.process_new_score(road, false, ms as i64, out);
        }
        self.end_time(scoring);
    }

    /// `StreetManager::ProcessNewRoadScore` @0x823496C8 (offline: no friend scores).
    fn process_new_score(&mut self, road: u16, showtime: bool, score: i64, out: &mut Output) {
        // ChallengeData::SetScore drops scores outside [KAI_MIN_SCORES, KAI_MAX_SCORES].
        let max = if showtime { MAX_SHOWTIME_SCORE } else { MAX_TIME_MS as i64 };
        if !(0..=max).contains(&score) {
            return;
        }
        let Some(&(_, par_time, par_show)) = self.targets.iter().find(|t| t.0 == road) else { return };
        let par_ms = (par_time * SECONDS_TO_MILLISECONDS).round() as i32;
        let par_crash = par_show as i64;
        let rec = *self.record_mut(road);
        let (beats_stored, stored_beat_par, beats_par);
        if showtime {
            // CompareCrashScores @0x82674D30: higher wins, ties do not.
            beats_stored = rec.best_showtime.map_or(true, |b| score > b as i64);
            stored_beat_par = rec.best_showtime.is_some_and(|b| b as i64 > par_crash);
            beats_par = score > par_crash;
        } else {
            let stored = rec.best_time.map(|t| (t * SECONDS_TO_MILLISECONDS).round() as i32);
            beats_stored = stored.map_or(true, |b| time_beats(score as i32, b));
            stored_beat_par = stored.is_some_and(|b| time_beats(b, par_ms));
            beats_par = time_beats(score as i32, par_ms);
        }
        if !beats_stored {
            return;
        }
        let rec = self.record_mut(road);
        if showtime {
            let previous = rec.best_showtime;
            rec.best_showtime = Some(score as u64);
            out.notice(Notice::RoadShowtimeRecord { road, score: score as u64, previous });
        } else {
            let previous = rec.best_time;
            let seconds = score as f32 / SECONDS_TO_MILLISECONDS;
            rec.best_time = Some(seconds);
            out.notice(Notice::RoadTimeRecord { road, seconds, previous });
        }
        // lbNewHighScore = beats par && the stored score did not already beat par.
        if beats_par && !stored_beat_par {
            self.hud.last_ruled = Some((road, showtime));
        }
    }

    /// `RoadRulesManager::OnRoadLimit`.
    pub fn on_road_limit(&mut self, catalog: &Catalog, limit_id: u64, entry: bool, crashing: bool, out: &mut Output) {
        let Some((road, other)) = catalog.roads.iter().find_map(|r| {
            if r.limit_ids[0] == limit_id {
                Some((r.index, r.limit_ids[1]))
            } else if r.limit_ids[1] == limit_id {
                Some((r.index, r.limit_ids[0]))
            } else {
                None
            }
        }) else {
            return;
        };
        let mut scoring = false;
        if other == self.last_limit_id && self.time_rule_active() {
            // Retail asserts when !(mfTime > 2.5f); the attempt is still scored.
            scoring = true;
        }
        self.end_rule_time(out, scoring);
        if entry {
            if self.active_rule == ActiveRule::Time && !crashing {
                self.start_time(catalog, road);
                self.last_limit_id = limit_id;
            }
            if self.current_road != Some(road) {
                self.change_road(road, out);
            }
        } else {
            self.last_limit_id = 0;
        }
    }

    /// Free-drive update (`GameStateModule::UpdateRoadRulesManager` -> `RoadRulesManager::Update`
    /// with no Showtime running). The manager only calls this in free drive.
    pub fn update(&mut self, catalog: &Catalog, frame: &Frame, out: &mut Output) {
        let dt = frame.dt;
        let p = frame.player.position;
        if self.targets.len() != catalog.roads.len() {
            self.targets = catalog.roads.iter().map(|r| (r.index, r.time_target, r.showtime_target)).collect();
        }
        if let Some(rule) = self.rule_at_interrupt.take() {
            // DEVIATION/UNCERTAIN: retail drops the selection to NONE when an event suspends the
            // rules (UpdateSwitchingRoadRulesOnOrOff); the GUI re-selection path
            // (E_EVENT_GUI_SWITCHES_ROAD_RULE_STATE) is not ported, so the selection is restored.
            if self.active_rule == ActiveRule::None {
                self.active_rule = rule;
            }
        }
        self.free_drive_time += dt;

        // ScoringSystem::DetectPlayerStationary: the no-input timer.
        self.no_input_time += dt;
        let c = frame.controls;
        if frame.player.crashing
            || frame.player.wheels_on_ground == 0
            || frame.player.boosting
            || c.brake > INPUT_THRESHOLD
            || c.accelerate > INPUT_THRESHOLD
            || c.steer.abs() > INPUT_THRESHOLD
        {
            self.no_input_time = 0.0;
        }

        // TriggerQueryManager: road-limit regions entered this tick.
        if let Some(prev) = self.prev_pos {
            let mut hits = Vec::new();
            for road in &catalog.roads {
                for l in &road.limits {
                    if !l.region.contains(prev) && l.region.segment_hits(prev, p) {
                        hits.push((l.id, frame.player.velocity.dot(l.direction) > 0.0));
                    }
                }
            }
            hits.dedup_by_key(|h| h.0);
            for (id, entry) in hits {
                self.on_road_limit(catalog, id, entry, frame.player.crashing, out);
            }
        }
        self.prev_pos = Some(p);

        // StreetManager::UpdateUpcomingStreets: the player's section -> road.
        self.section = locate_road(catalog, p, self.section);
        let road_now = self.section.map(|(r, _)| catalog.roads[r].index);

        if let Some(road) = road_now {
            if self.current_road != Some(road) {
                self.change_road(road, out);
            }
            if self.time_road.is_some_and(|t| t != road) || self.no_input_time > NO_INPUT_QUIT_TIME {
                self.end_rule_time(out, false);
            }
        }

        // UpdateSwitchingRoadRulesOnOrOff: a Showtime-selected rule times out back to none.
        if self.active_rule == ActiveRule::Showtime {
            self.exit_time -= dt;
            if self.allow_exit_after_timeout && self.exit_time < 0.0 {
                self.active_rule = ActiveRule::None;
            }
        }

        // First-time tip: switch the time rule on as if start had been pressed.
        let down = c.start_event;
        let in_start_box = catalog.starts.iter().any(|s| s.trigger.contains(p));
        let mut pressed = down && !self.start_was_down && !in_start_box;
        self.start_was_down = down;
        if !self.seen_rules_tip && self.available && self.free_drive_time > FIRST_RULE_DELAY {
            self.seen_rules_tip = true;
            pressed = true;
            self.active_rule = ActiveRule::None;
        }
        if pressed {
            self.cycle_rule(out);
        }

        // UpdateTimeRule.
        if self.active_rule == ActiveRule::Time && self.time_rule_active() {
            self.time += dt;
            if self.time > self.time_timeout {
                self.end_rule_time(out, false);
            }
            // The console does not re-test the rule after the timeout end on the same frame.
            if self.warnings_done < NUM_TIME_WARNINGS && self.time > self.next_warning {
                self.hud.last_warning = Some(self.time_target - self.time);
                self.warnings_done += 1;
                self.next_warning += WARNING_SPACING;
            }
        }

        // Off every road: leave the last road after KF_IN_ROAD_TIMEOUT.
        if self.current_road.is_some() && road_now.is_none() {
            self.in_road_timeout -= dt;
            if !(self.in_road_timeout > 0.0) {
                self.current_road = None;
                self.end_rule_time(out, false);
            }
        } else {
            self.in_road_timeout = IN_ROAD_TIMEOUT;
        }
        self.sync_hud();
    }

    fn sync_hud(&mut self) {
        self.hud.rule = self.active_rule;
        self.hud.current_road = self.current_road;
        self.hud.time_road = self.time_road;
        self.hud.time = self.time;
        self.hud.target = self.time_target;
    }

    /// Abandon any in-flight timing (an event starting, a teleport). The Time attempt ends
    /// unscored (`UpdateSwitchingRoadRulesOnOrOff` / `OnShowtimeStart`); the road is remembered so
    /// a Showtime started here can score against it.
    pub fn interrupt(&mut self) {
        self.end_time(false);
        self.road_at_interrupt = self.current_road;
        if self.active_rule != ActiveRule::None {
            self.rule_at_interrupt = Some(self.active_rule);
        }
        self.current_road = None;
        self.section = None;
        self.prev_pos = None;
        self.last_limit_id = 0;
        self.no_input_time = 0.0;
        self.free_drive_time = 0.0;
        self.sync_hud();
    }

    /// A Showtime run ended with `score` (`OnEndRule(E_SCORE_TYPE_CRASH, true)` when Showtime is
    /// no longer active). `road` is the road it started on; `None` uses the road the player was on
    /// when the Showtime interrupted free drive (`OnShowtimeStart` uses `miLastRoadIndex`).
    /// Starting Showtime switches the selection to the Showtime rule (RoadRulesManager::Update),
    /// arming the [`ROAD_RULE_RESET_TIME`] drop-back when the player had not picked a rule.
    pub fn showtime_finished(&mut self, road: Option<u16>, score: u64, out: &mut Output) {
        let prior = self.rule_at_interrupt.take().unwrap_or(self.active_rule);
        if prior != ActiveRule::Showtime {
            self.active_rule = ActiveRule::Showtime;
        }
        if self.allow_exit_after_timeout {
            self.exit_time = ROAD_RULE_RESET_TIME;
        }
        let road = road.or(self.road_at_interrupt.take());
        if let Some(road) = road {
            self.process_new_score(road, true, score.min(i64::MAX as u64) as i64, out);
            self.hud.last_end = Some((road, true, score as f64, true));
        }
        self.sync_hud();
    }
}
