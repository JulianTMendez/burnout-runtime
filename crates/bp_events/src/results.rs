//! Post-event results and progression hooks: `ModeManager::FinishCurrentMode` @0x8234B978
//! (finish type + attempt tally), `ModeManager::GetPlayersFinishPosition` @0x823281E8,
//! `ModeManager::ShowModeResults` @0x823436D0 (the progression gate) and
//! `ProgressionManager::OnEventFinishUpdateProfile` @0x823A0040 (medals / wins), plus the
//! difficulty-rank helpers the modes use to pick their `RaceEventData` rank targets
//! (`GetProgressionRankForGameMode` @0x8237B4E8, `GetRankThresholdForEvent` @0x82370260,
//! `GetStuntRunScoreTarget` @0x8237B6B0, `RaceEventData::GetRankTime` @0x8230F748 /
//! `GetRankScore` @0x823543D0).
use crate::catalog::{EventDef, ProgressionRank};
use crate::io::FailReason;
use crate::mode::{ModeKind, Outcome};

/// `RaceEventData::KU_NUM_RANKS` (BrnRaceEventData.h:263): rank_scores / rank_times length.
pub const KU_NUM_RANKS: usize = 6;

/// `BrnGui::EFinishType` as FinishCurrentMode @0x8234B978 classifies a run.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FinishType {
    /// `E_FINISH_TYPE_1ST..8TH` (race bucket): the 1-based race position.
    Position(u8),
    /// `E_FINISH_TYPE_TIMED_OUT` (8): `mbPlayerFinishedTimedOut` was set.
    TimedOut,
    /// `E_FINISH_TYPE_WON` (9): target met.
    Won,
    /// `E_FINISH_TYPE_LOST` (10): target missed.
    Lost,
    /// `E_FINISH_TYPE_COUNT` (11): the "unknown mode" default arm.
    Unknown,
}

/// What the results screen shows and progression consumes.
#[derive(Debug, Clone, PartialEq)]
pub struct Results {
    pub mode: ModeKind,
    pub junction_id: Option<u32>,
    pub outcome: Outcome,
    /// Race finishing position (1-based) and field size.
    pub position: Option<(u8, u8)>,
    pub time: Option<f32>,
    pub score: Option<u64>,
    pub takedowns: Option<u32>,
    pub wrecks: u32,
    /// Finishing order of entity words (races).
    pub order: Vec<u32>,
    // ---- filled by the manager after `GameMode::results` (see [`Results::finalize`]) ----
    /// The run ended on the time-up outro (`mbPlayerFinishedTimedOut`).
    pub timed_out: bool,
    /// `FinishCurrentMode`'s EFinishType.
    pub finish_type: FinishType,
    /// `GetPlayersFinishPosition` (1 == win for progression; 4 == failed target).
    pub finish_position: u8,
    /// FinishCurrentMode's `lbAttemptSucceeded` (drives the unsuccessful-attempt streak).
    pub attempt_succeeded: bool,
    /// ShowModeResults' progression gate: an offline event mode with an event behind it, and not
    /// timed out (road rage exempt).
    pub counts_towards_progression: bool,
    /// `ShowModeResultsAction +0xDA`: first RANK win of this event.
    pub first_win: bool,
}
impl Results {
    pub fn new(mode: ModeKind, outcome: Outcome) -> Self {
        Self {
            mode,
            junction_id: None,
            outcome,
            position: None,
            time: None,
            score: None,
            takedowns: None,
            wrecks: 0,
            order: Vec::new(),
            timed_out: false,
            finish_type: FinishType::Unknown,
            finish_position: 0,
            attempt_succeeded: false,
            counts_towards_progression: false,
            first_win: false,
        }
    }
    pub fn won(&self) -> bool {
        matches!(self.outcome, Outcome::Success { .. })
    }
    /// Fill the derived fields from mode + outcome, exactly once, at conclusion.
    /// - finish type / attempt success: FinishCurrentMode @0x8234B978 per-mode arms.
    /// - finish position: GetPlayersFinishPosition @0x823281E8 (KI_FINISH_POSITION_PASSED = 1,
    ///   KI_FINISH_POSITION_FAILED = 4; Burning Route = medal + 1; Marked Man = destroyed ? 2 : 1).
    /// - progression gate: ShowModeResults @0x823436D0 (`!timedOut || mode == ROAD_RAGE`, modes
    ///   {0 race, 3 road rage, 5 burning route, 7 stunt, 8 marked man}).
    pub fn finalize(&mut self, timed_out: bool) {
        self.timed_out = timed_out;
        let won = self.won();
        let pass_fail = |w: bool| if w { 1 } else { 4 };
        let (ft, pos, ok) = match self.mode {
            ModeKind::Race => {
                if timed_out {
                    (FinishType::TimedOut, 4, false)
                } else {
                    let p = self.position.map(|p| p.0).unwrap_or(if won { 1 } else { 4 }).max(1);
                    (FinishType::Position(p), p, p == 1)
                }
            }
            // Showtime: `(timedOut == 0) + 8`; the attempt is never marked failed; position 1.
            ModeKind::Showtime => (if timed_out { FinishType::TimedOut } else { FinishType::Won }, 1, true),
            ModeKind::RoadRage | ModeKind::StuntRun => {
                (if won { FinishType::Won } else { FinishType::Lost }, pass_fail(won), won)
            }
            ModeKind::BurningRoute => {
                // GetPlayersFinishPosition: meCurrentMedalTarget + 1 (gold 0 -> 1st).
                let p = match self.outcome {
                    Outcome::Success { rank } => rank + 1,
                    // UNCERTAIN: a failed (non-timed-out) burning route has no medal target in
                    // our model; 4 (KI_FINISH_POSITION_FAILED) is used so it never counts as a win.
                    Outcome::Fail(_) => 4,
                };
                if timed_out {
                    (FinishType::TimedOut, p, false)
                } else {
                    (FinishType::Position(1), p, true)
                }
            }
            ModeKind::MarkedMan => {
                let ok = won && !timed_out;
                (if ok { FinishType::Won } else { FinishType::Lost }, if ok { 1 } else { 2 }, ok)
            }
            // FACE_OFF / PURSUIT hit the "Unknown or unsupported game mode type" default arm.
            ModeKind::Pursuit => (FinishType::Unknown, pass_fail(won), won),
        };
        self.finish_type = ft;
        self.finish_position = pos;
        self.attempt_succeeded = ok;
        let progression_mode = matches!(
            self.mode,
            ModeKind::Race | ModeKind::RoadRage | ModeKind::BurningRoute | ModeKind::StuntRun | ModeKind::MarkedMan
        );
        self.counts_towards_progression =
            progression_mode && self.junction_id.is_some() && (!timed_out || self.mode == ModeKind::RoadRage);
    }
}

/// Progression record (ProgressionManager / Profile). Hosts may persist it.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Progression {
    /// Junctions with `E_FLAG_RANK_WIN` (won at least once).
    pub completed: Vec<u32>,
    /// Every recorded win (finish position 1), re-wins included. Host statistic.
    pub wins: u32,
    /// Every recorded finish. Host statistic.
    pub attempts: u32,
    pub best_times: Vec<(u32, f32)>,
    pub best_scores: Vec<(u32, u64)>,
    /// Junctions with `E_FLAG_FINISHED`.
    pub finished: Vec<u32>,
    /// `Profile::muMedalCountFromTheStart`: +1 on each event's first rank win.
    pub medals: u32,
    /// `Profile::maiRankWinsPerOfflineGameMode` (AddWinForGameMode, first wins only), indexed by
    /// [`rank_mode_index`] (race, stunt, road rage, marked man) -- burning route is slot 4.
    pub rank_wins: [u32; 5],
    /// `ModeManager::miNumUnsucessfulGameModeAttempts` / `meLastAttemptedGameModeType`.
    pub unsuccessful_attempts: u32,
    pub last_attempted_mode: Option<ModeKind>,
}
impl Progression {
    /// The unsuccessful-attempt streak (FinishCurrentMode tail, and the ShouldExit arm of
    /// ModeManager::PreWorldUpdate which always counts as unsuccessful).
    pub fn note_attempt(&mut self, mode: ModeKind, succeeded: bool) {
        if self.last_attempted_mode != Some(mode) {
            self.unsuccessful_attempts = 0;
        }
        if succeeded {
            self.unsuccessful_attempts = 0;
        } else {
            self.unsuccessful_attempts += 1;
        }
        self.last_attempted_mode = Some(mode);
    }
    /// `HasEventBeenWonPreviously` @0x82366B30 (E_FLAG_RANK_WIN).
    pub fn has_won(&self, junction_id: u32) -> bool {
        self.completed.contains(&junction_id)
    }
    /// Rank wins for a mode (`Profile::GetNumRankWinsForGameMode`).
    pub fn rank_wins_for(&self, mode: ModeKind) -> u32 {
        rank_mode_slot(mode).map_or(0, |i| self.rank_wins[i])
    }
    /// The player's difficulty rank for `mode` (`GetProgressionRankForGameMode`), using the
    /// catalog's rank table (falls back to the retail one).
    pub fn difficulty_rank(&self, mode: ModeKind, ranks: &[ProgressionRank]) -> usize {
        progression_rank_for_mode(mode, self.rank_wins_for(mode), ranks)
    }
    /// ShowModeResults' payoff for an offline event: OnEventFinishUpdateProfile @0x823A0040.
    /// Sets `r.first_win`; returns true if this was the event's first rank win. Does nothing
    /// unless `r.counts_towards_progression` (call [`Results::finalize`] first).
    pub fn record(&mut self, r: &mut Results) -> bool {
        let Some(id) = r.junction_id else { return false };
        r.first_win = !self.has_won(id);
        if !r.counts_towards_progression || r.finish_position < 1 {
            r.first_win = false;
            return false;
        }
        self.attempts += 1;
        if !self.finished.contains(&id) {
            self.finished.push(id);
        }
        if let Some(t) = r.time.filter(|_| r.won()) {
            match self.best_times.iter_mut().find(|(j, _)| *j == id) {
                Some((_, best)) => *best = best.min(t),
                None => self.best_times.push((id, t)),
            }
        }
        if let Some(s) = r.score {
            match self.best_scores.iter_mut().find(|(j, _)| *j == id) {
                Some((_, best)) => *best = (*best).max(s),
                None => self.best_scores.push((id, s)),
            }
        }
        // The win path runs only for finish position exactly 1.
        if r.finish_position != 1 {
            r.first_win = false;
            return false;
        }
        self.wins += 1;
        if self.completed.contains(&id) {
            // Already rank-won: `cmplwi r21, 4 / beq` skips the medal and win tallies.
            return false;
        }
        self.completed.push(id);
        self.medals += 1;
        if let Some(i) = rank_mode_slot(r.mode) {
            self.rank_wins[i] += 1;
        }
        true
    }
}

fn rank_mode_slot(mode: ModeKind) -> Option<usize> {
    rank_mode_index(mode).or(match mode {
        ModeKind::BurningRoute => Some(4),
        _ => None,
    })
}

/// Index into `ProgressionRank::wins_to_rank_up` (`GetRankThresholdForEvent` @0x82370260 jump
/// table: race +0x60, stunt +0x61, road rage +0x62, marked man +0x63). None for modes without
/// separate difficulty scaling (their threshold is 0).
pub fn rank_mode_index(mode: ModeKind) -> Option<usize> {
    match mode {
        ModeKind::Race => Some(0),
        ModeKind::StuntRun => Some(1),
        ModeKind::RoadRage => Some(2),
        ModeKind::MarkedMan => Some(3),
        _ => None,
    }
}

/// `muNumWinsToRankUp{Race,Stunt,RoadRage,MarkedMan}` of the six retail rank records, read from
/// build/game_official/PROGRESSION.DAT (records at file +0xD0, stride 0x70, bytes +0x60..+0x63).
/// Used when the catalog has no rank table.
pub const RETAIL_WINS_TO_RANK_UP: [[u8; 4]; KU_NUM_RANKS] =
    [[0, 0, 0, 0], [4, 4, 3, 3], [10, 8, 6, 6], [18, 12, 11, 11], [35, 17, 19, 17], [70, 22, 35, 35]];

fn threshold(rank: usize, mode: ModeKind, ranks: &[ProgressionRank]) -> u32 {
    let Some(i) = rank_mode_index(mode) else { return 0 };
    if ranks.is_empty() {
        RETAIL_WINS_TO_RANK_UP.get(rank).map_or(0, |w| w[i] as u32)
    } else {
        ranks.get(rank).map_or(0, |r| r.wins_to_rank_up[i] as u32)
    }
}
fn rank_count(ranks: &[ProgressionRank]) -> usize {
    if ranks.is_empty() {
        KU_NUM_RANKS
    } else {
        ranks.len()
    }
}

/// `ProgressionManager::GetProgressionRankForGameMode` @0x8237B4E8: start at 1 and climb while
/// `rank_wins >= threshold(rank)` and `rank < count`, then step back one. 0-based.
pub fn progression_rank_for_mode(mode: ModeKind, rank_wins: u32, ranks: &[ProgressionRank]) -> usize {
    let n = rank_count(ranks);
    let mut r = 1;
    while r < n {
        if rank_wins < threshold(r, mode, ranks) {
            break;
        }
        r += 1;
    }
    r - 1
}

/// `RaceEventData::GetRankTime` @0x8230F748 with StuntAttackMode::Start's zero test
/// (@0x82332234: |t| <= FLT_EPSILON means "no authored time"). None == use the mode default
/// (stunt: KF_DEFAULT_STUNT_TIME_LIMIT_SECONDS = 120.0).
pub fn rank_time(event: &EventDef, rank: usize) -> Option<f32> {
    let t = *event.rank_times.get(rank.min(KU_NUM_RANKS - 1))?;
    (t.abs() > f32::EPSILON).then_some(t)
}
/// `RaceEventData::GetRankScore` @0x823543D0.
pub fn rank_score(event: &EventDef, rank: usize) -> i32 {
    event.rank_scores[rank.min(KU_NUM_RANKS - 1)]
}

/// `BrnMath::RoundWithNumSignificantFigures` @0x82361600: scale |v| below 10^figures by tenths,
/// round half up, rescale, restore sign, truncate to s32.
pub fn round_significant(value: f32, figures: f32) -> i32 {
    let threshold = 10f64.powf(figures as f64) as f32;
    let mut m = value.abs();
    let mut scale = 1.0f32;
    while m >= threshold {
        m *= 0.1;
        scale *= 10.0;
    }
    let rounded = (m + 0.5).floor();
    let sign = if value == 0.0 {
        0.0
    } else if value >= 0.0 {
        1.0
    } else {
        -1.0
    };
    (sign * rounded * scale) as i32
}

/// `ProgressionManager::GetStuntRunScoreTarget` @0x8237B6B0 (used when the profile has no
/// per-event TargetEventScore): at the last rank, the rank's own score; otherwise the event's
/// two neighbouring rank scores interpolated by how far the player's stunt rank wins sit between
/// the two rank thresholds, rounded to 2 significant figures (flt_82001D9C == 2.0).
pub fn stunt_score_target(event: &EventDef, rank_wins: u32, ranks: &[ProgressionRank]) -> i32 {
    let mode = ModeKind::StuntRun;
    let last = rank_count(ranks) as i32 - 1;
    let rank = progression_rank_for_mode(mode, rank_wins, ranks);
    if rank as i32 >= last {
        return rank_score(event, rank);
    }
    let this_t = threshold(rank, mode, ranks) as f32;
    let next_t = threshold(rank + 1, mode, ranks) as f32;
    let ratio = (rank_wins as f32 - this_t) / (next_t - this_t);
    let cur = rank_score(event, rank) as f32;
    let next = rank_score(event, rank + 1) as f32;
    round_significant((next - cur) * ratio + cur, 2.0)
}

/// Convenience: the default fail reason a time-up conclusion carries.
pub const TIME_UP: Outcome = Outcome::Fail(FailReason::TimeUp);
