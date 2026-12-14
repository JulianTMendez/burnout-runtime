# Track 1: lifecycle, ScoringSystem, results / progression

Files: `src/manager.rs`, `src/scoring.rs`, `src/results.rs`, `src/mode.rs` (additive defaults + free fns), `tests/lifecycle.rs`.
Shared-file edits: none outside mode.rs (io.rs variants were tried and reverted because the viewer matches `Notice`/`FailReason` exhaustively).

## C++ used (b5-decomp/src/GameSource/GameState/...)
- GameMode::SendEvent @0x8232FDA0: the state machine (RESTART->INTRO, ABORT->QUIT, INTRO+NEXT/ACCEPT->COUNTDOWN, COUNTDOWN+NEXT->IN_PROGRESS, IN_PROGRESS+NEXT->OUTRO, OUTRO+NEXT->RESULTS, RESULTS+USER_ACCEPT->QUIT).
- IntroState @0x823163C8/0x823164A0: timed only online or for offline Showtime. CountdownState @0x82316518: GO needs time <= 0 && ShouldCountdownEnd. OutroState @0x82316610/0x82316650. ResultsState @0x82316690 -> ShowModeResults. QuitState @0x823166A0.
- GameMode::GetIntroDurationSeconds @0x82315A88 (6.0 offline), CrashMode @0x827E2600 (0.0002), GetOutroTimeout base 0.1 @0x827DFBC8; Race @0x827E2498, BurningRoute, StuntAttack @0x827E2548 and Survivor override it to 0.0.
- ModeManager::GetCountdownTimeForMode @0x82327D10, table flt_82020E98: race 2.5, showtime 0, road rage 3.3, pursuit 3.0, burning route 5.0, stunt 2.5, marked man 3.3.
- UpdateCurrentMode @0x82350EC8: timer-start latch at GO; time-up outro KF_TIME_UP_OUTRO_SECONDS = 3.0 (road rage and burning route).
- PlayerFinishedMode @0x823280D8. FinishCurrentMode @0x8234B978 (finish type, unsuccessful-attempt streak). GetPlayersFinishPosition @0x823281E8 (pass 1 / fail 4, burning route medal+1, marked man 2/1). ShowModeResults @0x823436D0 (progression gate: !timedOut || road rage; modes 0/3/5/7/8).
- ExitCurrentMode @0x8234FFE0, SendModeStopMessages @0x8234BEC0, UserCancelCurrentMode (BrnModeManager_wN3_01.cpp): cancel posts no results and no progression. On stop, TrafficEntityModule::HandleStopModeAction resets event traffic and RaceCarEntityModule::HandleStopModeAction removes the rivals.
- GameMode::ShouldExit @0x82315B80: no input > 4 s and stationary > 3 s (> 10 s if a rival is visible). SurvivorMode::ShouldExit. GameMode::PreWorldUpdate @0x8232FB20 checks rival visibility at 150 m ahead / 10 m behind.
- ScoringSystem: SetTimeLimitSeconds @0x82310838, IncreaseTimeLimit @0x823109E8, HasModeTimeExpired @0x82310B20 (0.99 s grace), RegisterFinishForCar @0x8231F198, UpdateRacePositions @0x8232A668 + CompareRaceCarDistances @0x823125B8, DetectPlayerStationary @0x82320008 (0.1 input, 2 mph).
- GameMode::CalculateMaxPlayerWrecks @0x82315BD8 (2/3/4/5 by strength).
- ProgressionManager::OnEventFinishUpdateProfile @0x823A0040 (win only at finish position 1; medal and AddWinForGameMode only on the first rank win), HasEventBeenWonPreviously @0x82366B30, GetProgressionRankForGameMode @0x8237B4E8, GetRankThresholdForEvent @0x82370260, GetStuntRunScoreTarget @0x8237B6B0, RoundWithNumSignificantFigures @0x82361600, RaceEventData::GetRankTime/GetRankScore, StuntAttackMode::Start (rank time is 0 -> 120 s default).
- Results GUI timing, BrnOfflineInstantResults.cpp ResetStateTimer @0x824B38C0 / UpdateEventResults @0x824BE228: 4.5 s results page (+4.0 on a win that counts), 2.0 s photo, then leaving 0.5 s on a win / 1.5 s on a loss. Then TriggerExitResults -> ResultsAccept @0x82311858.
- Retail rank wins-to-rank-up thresholds were read from build/game_official/PROGRESSION.DAT (records at +0xD0, stride 0x70, +0x60..0x63): race 0 4 10 18 35 70, stunt 0 4 8 12 17 22, road rage 0 3 6 11 19 35, marked man 0 3 6 11 17 35.

## API for other tracks
- GameMode new defaults: `should_countdown_end`, `should_exit`, `time_up_outro_seconds` (opt-in, use `manager::TIME_UP_OUTRO_SECONDS`), `time_up_outcome`. `intro/countdown/outro` defaults now follow the console tables per kind.
- Free functions in `mode::`: `intro_seconds_for`, `countdown_seconds_for`, `outro_seconds_for`, `base_should_exit`, `calculate_max_player_wrecks`.
- ScoringSystem additions: `set_time_limit`, `increase_time_limit`, `clear_time_limit`, `time_expired` (0.99 s grace), `tick_timer` (now returns true on expiry, not at zero), `eliminate`, `cars_finished`, idle timers, `rivals_visible`, `detect_player_stationary`, `update_rivals_visible`. `Racer` gained `eliminated`.
- Rank helpers in `results::`: `progression_rank_for_mode(kind, rank_wins, &catalog.ranks)`, `rank_time`, `rank_score`, `stunt_score_target`, `round_significant`, `RETAIL_WINS_TO_RANK_UP`, `KU_NUM_RANKS`.
- Results gained `timed_out`, `finish_type`, `finish_position`, `attempt_succeeded`, `counts_towards_progression`, `first_win`; the manager fills them via `finalize`. Progression gained `finished`, `medals`, `rank_wins`, `unsuccessful_attempts`, `last_attempted_mode`, `difficulty_rank()`, and `record(&mut Results)` (called on entering Results).
- EventManager: `start_custom(factory, setup, out)`, `phase_time()`, `active_setup()`, `pub showtime_gate`. EventHud gained `time_up` and `results_seconds_left`.

## Behaviour changes to note
- Race and Burning Route (base ShouldExit) quit without results after about 4 s stopped with no input. Tests that sit still in progress must keep moving.
- An intro runs only when `has_timed_intro()` or the mode is Showtime; otherwise begin and restart go straight to the countdown.
- Results accept themselves after the page run; accept/cancel dismiss early, restart retries.
- Quit always requests RemoveOpponents, FreezeControls(false), runtime mode None, traffic 1.0 and the chase camera. Showtime quit calls `showtime_gate.ended()` and `road_rules.showtime_finished`.
- Coordinator items done: `finish_landmark` destination, `burning_route::eligible` for every mode, ShowtimeStartGate, no RaceIntro camera for Showtime, Road Rage built through `with_profile` (rank wins from progression).

## UNCERTAIN / unsupported
- Free-roam traffic density after quit uses 1.0 (the rank-based scale action is not modelled).
- Pursuit intro length was not read (6.0 used).
- Showtime results dwell is not traced (offline run used).
- A failed, non-timed-out Burning Route gets finish position 4.
- Rank-up, car-unlock and rival pages, trophies, autosave and unlocks are not modelled.
- Idle detection treats `wheels_on_ground == 0` as airborne.
- The finish time is not clamped to mfModeTimeLimit.
- PositionChanged notices are left to the race mode.

## Tests
`run.cmd test -p bp_events`: every suite passes. lifecycle.rs has 10 tests: full loop with results timing and medals, quit requests, restart in progress and from results, abort in countdown and in progress, a second different event, idle exit, the time-up outro with a custom mode (5 s limit, expiry at 5.99 s, finish at 8.99 s, exactly once), timer and standings units, console-table defaults, rank helpers.
