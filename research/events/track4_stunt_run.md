# Track 4: Stunt Run

Files: `crates/bp_events/src/modes/stunt_scoring.rs` (pure `StuntScoring`),
`crates/bp_events/src/modes/stunt_run.rs` (`StuntRunMode`), `tests/stunt_scoring.rs`,
`tests/stunt_run.rs`. No shared files and no other crates were edited.

## Model (what the decomp actually does)

The offline stunt scorer is not a "points per completed stunt" table. It runs every frame:

1. **Detectors** (`UpdateStunts` @0x82338908) run air, drift, boost and driving checks. Each one
   calls `RegisterStunt` (@0x82313370), which opens a combo if none is running, then `UpdateScore`
   (@0x823212D8), which adds points to one of two **pending pots**:
   - *non-guaranteed*: air, spin, roll, super jump, smash, billboard. This pot only banks if the
     stunt is still valid (it was not a repeated jump), it is rounded down to a multiple of 100,
     and it contributes a multiplier.
   - *guaranteed*: drift, boost, burnout chain, reverse driving, handbrake turn, power park and
     convoy. This pot always banks and contributes no multiplier.
2. **Banking** (`UpdateBufferedScore` @0x8232C118): once no "bankable" category (mask 0x11EF7) is
   active, a 0.5 s pending timer runs. When it expires, spin and roll points are added
   (15/deg spin, 20/deg roll), the non-guaranteed pot is rounded to 100s, and the stunt's
   multiplier is added to the combo multiplier. Both pots then go into `mfComboScore`, which is
   truncated to a whole number.
3. **Combo** (`UpdateCombo` @0x82320FF0): the combo stays alive while a stunt is in progress or
   score is pending. Otherwise `time_since_last_stunt` counts up, and once it passes 5 s,
   `EndCombo` (@0x823215D8) runs: `current_score += combo_multiplier * combo_score`.
4. **Crash**: `UpdateStunts` runs `valid = false; EndCombo()` while the car is crashing (and on
   the first frame afterwards, through the latched `mbPlayerCarCrashing`). EndCombo zeroes the
   pending pots, so **the stunt being rated is lost, but whatever the combo already holds is
   banked** at its multiplier. `RegisterStunt` refuses new stunts while crashing.
5. **End**: `HasStuntModeEnded` (@0x82313518) returns true only when time is up, no stunt or combo
   is running, the car is not crashing and the 3 s `mfTimeDelayBeforeModeEnd` has elapsed. That
   delay is armed when a combo ends after the deadline. So a combo that is running at the deadline
   is allowed to finish. Time is up at `elapsed >= limit + 0.99` (`HasModeTimeExpired`
   @0x82310B20). Pass or fail is decided by `current >= target`
   (ModeManager::GetPlayersFinishPosition, mode 7).
6. **Idle finish**: `StuntAttackMode::ShouldFinish` (@0x823162B8) ends the event if the player has
   given no input for more than 4 s and been stationary for more than 3 s, while no combo is
   running. The timers come from `DetectPlayerStationary` (@0x82320008).

## Recovered constants (all X360 rodata, cited in code)

| Constant | Value | Source |
|---|---|---|
| Air gate / takeoff catch-up seconds | 0.4 | flt_82CDB76C, UpdateAirStunts @0x8232C640 |
| Air points per second | 1000 | flt_82CDB730 |
| Takeoff catch-up award | 1000 * 0.4 = 400 (x2 if reverse takeoff) | UpdateAirStunts |
| Air rating good / awesome | 0.7 s / 1.0 s | flt_82CDB74C / 758 |
| Spin gate / good / awesome | 45 / 80 / 160 deg | flt_82CDB764 / 750 / 75C |
| Roll gate / good / awesome | 180 / 160 / 320 deg | flt_82CDB768 / 754 / 760 |
| Spin points | 15 per degree (banked) | flt_82CDB744, UpdateBufferedScore |
| Roll points | 20 per degree (banked) | flt_82CDB748 |
| Spin count / roll count | floor(deg/180 + 0.5) / floor(deg/360 + 0.5), only when that type was rated awesome | flt_8202616C, flt_82004920, flt_82001DA0 |
| Reverse-takeoff multiplier | x2 on air, spin and roll; reverse means \|v\| >= 1 m/s and dot(v_hat, fwd) <= -0.3 | flt_82CDB780, KVF_REVERSE_TAKEOFF_* |
| Jump repetition radius | 4 m (ring of 256 takeoffs, cleared at EndCombo) | flt_82CDB77C |
| Drift gate | 1.0 s in-progress drift time | flt_82CDB770, UpdateDriftStunts @0x8232CAE0 |
| Drift points | 300 catch-up, then 300/s | flt_82CDB734 |
| Boost gate | 0.01 s of mfTimeBoosting | flt_82CDB774, UpdateBoostStunts @0x8232CC18 |
| Boost points | 120 * 0.01 catch-up, then 120/s | flt_82CDB738 |
| Burnout (boost chain) points | 1000 * chain length | flt_82CDB724 |
| Reverse driving | speed < -25 mph; 200/s | flt_82CDB7A4 / 740, UpdateDrivingStunts @0x8232CD70 |
| Handbrake turn | angle >= 160 deg; 200 once | flt_82CDB7A8 / 72C |
| Super jump / smash / billboard | 2000 / 100 / 1000; jump and billboard once per element per combo (repeats invalidate the stunt) | flt_82CDB718 / 71C / 720, DealWithStunt @0x8232CEB0 |
| Prop hit (flags & 1) | 0 points, keeps the stunt alive | DealWithHitProp @0x823214C8 |
| Power park | rating * 100 (guaranteed), then EndCombo | flt_82CDB728, DealWithPowerPark @0x82321530 |
| Convoy | slot * 100 * dt (guaranteed), only if a convoy leg distance >= 1.0 | flt_82CDB73C / 778, DealWithInProgressStunt @0x82321710 |
| Falloff (types 3, 8, 9, 17) | award * max(1 - active_seconds * 0.25, 0.01); boost uses 0.15 | flt_82CDB794 / 798 / 79C |
| Falloff reset | 10 s without that category | flt_82CDB7A0, UpdateStuntRepetition @0x82312F38 |
| Pending window | 0.5 s | flt_82CDB788 |
| Stunt multiplier | popcount(awesome types) + max(rolls-1, 0) + max(spins-1, 0) + rolls | CalculateMultiplier @0x82312DE8 |
| Combo multiplier | starts at 1; += stunt multiplier for each bank with score > 0; **no cap found** | BeginCombo @0x82313428, UpdateBufferedScore |
| Combo loss | 5 s with no stunt in progress and nothing pending | flt_82CDB790 |
| Combo warning | starts at 0.01 s; HUD span 5 s | flt_82CDB78C |
| Combo end | current += multiplier * (s32)combo_score | EndCombo @0x823215D8 |
| Mode-end delay | 3 s after the last combo ends past the deadline; zeroed by a crash | flt_82CDB7B0 |
| Time-up grace | 0.99 s | HasModeTimeExpired @0x82310B20 |
| Time limit | RaceEventData rank_times[rank], or 120 s if zero | StuntAttackMode::Start @0x82331E98, flt_82004A28 |
| Target | rank_scores[rank] at the top rank; otherwise interpolated by the player's wins between rank thresholds and rounded to 2 significant figures | GetStuntRunScoreTarget @0x8237B6B0, RoundWithNumSignificantFigures @0x82361600 |
| Intro / outro | 6 s / 0 s | @0x827E2538 / @0x827E2548 |
| Traffic density scale | 0.25 | flt_82021138 |
| Start boost | full bar (SetBoostAction 1.0) | PreWorldUpdate @0x82344EE0 |
| Idle finish | no input > 4 s and stationary > 3 s; input means gas/brake/\|steer\| > 0.1; stationary means speed <= 2 mph | flt_820211D4 / 82020F90, @0x82320008 |

## Host requirements (track 8 / coordinator)

The scorer reads `RaceCarState` fields that the host does not expose. `StuntRunMode` derives
them from `Frame` instead:
- Time in air and in-air rotations: integrated from `wheels_on_ground == 0` and body-frame
  `angular_velocity`, in degrees. **The host must fill `CarSnapshot::angular_velocity`.** As a
  fallback, `Event::CompletedStunt` (barrel_rolls * 360, air_spin_angle) is folded in on the
  landing tick.
- Drift time: accumulated while the last `DrivingBoostStateChanged.drifting` was true.
- Time boosting: `player.boosting && !in_air`.
- Reverse gear: brake held with negative forward speed (UNCERTAIN).
- Handbrake angle: bearing integrated from the handbrake press; the attempt closes 1 s after
  release (UNCERTAIN); `CompletedStunt` mask 4 is used too.
- Crash: `player.crashing`, `VehicleCrash` / `CarCrashed` for the player. Fatal crash:
  `player.wrecked`.

These need host data the framework cannot carry today. Each is ready in `StuntScoring` but has no
feed into the mode:
- **World stunt elements** (super jumps, billboards, smashes; StuntManager::ProcessStuntElement
  posts WorldStuntAction): `deal_with_stunt(StuntElement, id)`. Requested: a runtime
  `Event::WorldStuntPerformed { id: u64, kind: u8 }` (bp_runtime, additive) that
  `handle_event` would forward.
- **Prop hits with flags**: `deal_with_hit_prop(flags)`.
- **Boost chain completed** (`BoostOutputInfo::mbWasChainJustCompleted / muNumChained`):
  `StuntFrame::chain_completed`.
- **Power park**: `deal_with_power_park`. **Convoy**: `deal_with_convoy`.
- **Progression rank**: `StuntRunMode::rank` / `rank_ladder` (defaults to rank 0, raw
  `rank_scores[0]`); `Profile::GetTargetEvent` stored targets are not supported.

## Unsupported / discrepancies

- Near misses, oncoming and tailgating score **nothing** in the offline scorer: there is no
  EStuntType for them and no DealWith path. Those runtime events are ignored. If retail Stunt Run
  does count them, the X360 categories 15 to 17 that the build iterates (the enum says 15
  categories, the asm loops 18) are the only possible home. That is not provable from the decomp.
- `StuntKind::Corkscrew/NearMiss/Oncoming/Tailgate` are never emitted.
- Countdown hold until the car faces the start direction (`ShouldCountdownEnd`: within 5 deg,
  above 20 mph, or after 6 s) is not supported: the manager's countdown is fixed and the
  trait has no hook.
- The hard-coded start direction for junction 423176 is not used; placement uses `grid[0]`.
- `WasTimeRecentlyUp` (the "time up, finish your combo" HUD) and the achievement call in EndCombo
  have no notice variant.
- Notices: `StuntScored` is emitted per bank, with points = rounded non-guaranteed + guaranteed
  and multiplier = that stunt's multiplier. A guaranteed-only bank (drift, boost) is reported with
  multiplier 0; in the C++ such a bank sets no `mbRecentStunt`. `ComboEnded.banked` means
  points > 0.
- Success outcome rank is always 0.

## Uncertainties

- `TidyStuntScore` rounding (0x82312CD0): truncation, from the decomp's best effort.
- `HasTargetScoreBeenExceeded`: body not recovered; `>=` is used, the same comparison as finish
  position.
- Reverse gear, handbrake-attempt closing and boost-time-on-ground are approximations of host
  physics flags.
- Traffic density 0.25 is sent as an absolute density. In the C++ it is a "scale" param.

## Tests

`tests/stunt_scoring.rs` (12): multiplier formula; jump banks after the 0.5 s window and the combo
banks after 5 s; a sub-0.4 s hop scores nothing; chained multipliers have no cap; roll+spin
rating and multiplier (4); a repeated jump is not scored; crash drops the pending stunt and banks
the combo; drift falloff and initial drift ignored; boost keeps the combo alive; billboard
de-duplication; time-up waits for the combo plus 3 s; target interpolation and rounding; time
limit default.
`tests/stunt_run.rs` (6, through EventManager): start requests and HUD; success at target with
the 0.99 s grace; failure below target; a combo at the deadline extends the event; crash resets
the combo HUD; idle finish at about 4 s.
