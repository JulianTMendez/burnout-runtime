//! The boost bar: what earns it, what drains it and when a boost may start. Port of the retail
//! `BrnWorld::BoostStrategy` base and the `BoostBurnout5` rules the game runs (the "Burnout 5" strategy is the one
//! `BoostManager::Prepare` selects; its blue mode is never entered in the shipped code, so only the red rules exist).
//!
//! Sources (decomp, `World/EntityModules/RaceCarEntityModule/Boost/`): `BoostStrategy::Update` @0x822F8130,
//! `BoostBurnout5::ApplyUpdate` @0x822C1FC8, `AddBoost` @0x822C0E10, `UpdateMaxBoost` @0x822C0EB0,
//! `SetCarStatBoostLevel` @0x822D5290, `SetBoostRequested` @0x822A6090, `AreWeAllowedToBoost` @0x822A6BD8.
//! The earning rates are read from the game's `boostparamsasset` collection 576013 (`bp_vehicle::BoostMeterParams`).
//!
//! Discrete awards use the completed decomp's B5 virtual callbacks (including folded bodies in
//! `BoostFoldedVirtualBodies.cpp`). Detection belongs to gameplay; this module owns rewards.

/// The tuning values the bar's own rules use (from the `boostparamsasset` collection, `bp_vehicle::BoostMeterParams`).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct BoostMeterParams {
    pub near_miss_earning: f32,
    pub crash_escape_earning: f32,
    pub traffic_check: f32,
    pub takedown_earning: f32,
    pub trading_paint_earning: f32,
    pub slam_earning: f32,
    pub shunt_earning: f32,
    pub grinding_earning: f32,
    pub rubbing_earning: f32,
    pub oncoming_earning: f32,
    pub tailgating_earning: f32,
    pub being_slammed: f32,
    pub on_wrecked: f32,
    pub barrel_roll_earning: f32,
    pub handbrake_180_earning: f32,
    pub clean_landing: f32,
    /// Boost per second while airborne / drifting / spinning in the air.
    pub air_earning: f32,
    pub drift_earning: f32,
    pub air_spin_earning: f32,
    /// Boost per second burnt while boosting.
    pub burn_rate_boost: f32,
    /// Raw asset thresholds compared directly to SetSpeed's m/s value in ARTIST.
    pub speed_for_min_earning: f32,
    pub speed_for_max_earning: f32,
}

/// B5 callback awards. Nudge and stunt-element awards intentionally have no entry:
/// the shipped B5 attack switch has no nudge case and Prepare zeros the element rates.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BoostReward {
    NearMiss,
    CrashEscape,
    TrafficCheck,
    Takedown,
    TradingPaint,
    Slam,
    Shunt,
    Grinding,
    Rubbing,
    Shortcut,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StuntElement { Jump, Smash, Billboard }

/// Boost output ABI from BrnBoostType.h (`BrnWorld::EBoostType`): the HUD bar colour and the strategy behind it.
/// Danger is BoostBurnout2 (the chain/burnout rules), Aggression is BoostBurnout3 (the level bar), Stunt is BoostBurnout5.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(i32)]
pub enum BoostType {
    None = -1,
    Danger = 0,
    Aggression = 1,
    Stunt = 2,
}

impl Default for BoostType {
    /// The meter's default is the Burnout 5 rules (`BoostManager::Prepare` selects B5 before any car is known).
    fn default() -> Self {
        Self::Stunt
    }
}

impl BoostType {
    /// A car's car-type byte (`VehicleListEntry` +0xE8, `GetCarType`) to its boost type: 0 Danger (BoostBurnout2),
    /// 1 Aggression (BoostBurnout3), 2 Stunt (BoostBurnout5). `None` for any other byte, which retail asserts on and
    /// answers by keeping the current strategy (BrnRaceCarEntityModule.cpp:3336-3352 HandleCarStatsUpdate,
    /// BrnRaceCarEntityModule_ModeArming.cpp:1074-1087).
    pub fn from_car_type(car_type: u8) -> Option<Self> {
        match car_type {
            0 => Some(Self::Danger),
            1 => Some(Self::Aggression),
            2 => Some(Self::Stunt),
            _ => None,
        }
    }

    /// The car-type byte of this boost type; `None` for `BoostType::None`.
    pub fn car_type(self) -> Option<u8> {
        match self {
            Self::Danger => Some(0),
            Self::Aggression => Some(1),
            Self::Stunt => Some(2),
            Self::None => None,
        }
    }
}

/// Tuning the Burnout 2 and Burnout 3 rules read beyond `BoostMeterParams`, from the same per-type collection
/// (576005 for Danger, 576011 for Aggression). Zero when the host does not set it (`BoostMeter::set_type_params`).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct BoostTypeParams {
    /// `BoostChainBonus` (rec+0x74): paid into the bar when a Danger run empties and was not interrupted
    /// (BoostBurnout2::ApplyUpdate @0x822C1128, the payout `AddBoost(mfHiddenBoost + mfBoostChainBonus)`).
    pub chain_bonus: f32,
    /// `StuntJumpEarning` (rec+0x14), `StuntBillBoardEarning` (rec+0x18), `StuntSmashEarning` (rec+0x10).
    pub stunt_jump: f32,
    pub stunt_billboard: f32,
    pub stunt_smash: f32,
}

/// Physics completion mask from UpdateStuntBoost @0x822A6F98; bits are independent.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct CompletedStunt {
    pub mask: u32,
    pub barrel_rolls: i32,
    /// Radians; GameState forwards physics' accumulated angle unchanged to B5.
    pub air_spin_angle: f32,
    /// Degrees, unlike the air-spin lane.
    pub handbrake_turn_angle: f32,
}

/// A boost run that began less than this long ago keeps going after the button is released (`KF_MIN_BOOST_TIME`).
const MIN_BOOST_TIME: f32 = 1.25;
/// One segment of the bar holds this much boost (`UpdateMaxBoost`).
const BOOST_PER_LEVEL: f32 = 10.0;
/// A new boost may start once the bar is above this fraction of its maximum (`SetCarStatBoostLevel`).
const MIN_BOOST_BEFORE_USE: f32 = 0.15;
/// The bar starts at this fraction of its maximum (`SetCarStatBoostLevel`).
const START_FRACTION: f32 = 0.5;
/// Air spin above this angle (degrees) counts as a spin (`BoostStrategy::IsSpinning`).
const MIN_SPIN_ANGLE: f32 = 45.0;
/// Burnout 2 drop-off: a drift earns less once the run has been chained this long (`KF_MIN_TIME_TILL_DROP_OFF`)
/// while the run is still within this distance of its start (`KF_MIN_DISTANCE_TILL_DROP_OFF`), BrnBoostBurnout2.cpp.
const MIN_TIME_TILL_DROP_OFF: f32 = 20.0;
const MIN_DISTANCE_TILL_DROP_OFF: f32 = 200.0;
/// Burnout 2 drop-off per second of chain time over the minimum (`flt_8201497C`).
const DROP_OFF_RATE: f32 = 0.05;
/// Burnout 2 earns extra above this speed (`flt_82014808`, `flt_82004A1C`), in SetSpeed's units.
const HIGH_SPEED_THRESHOLD: f32 = 100.0;
const HIGH_SPEED_EARNING: f32 = 1.1;
/// Burnout 3 bar: one level is this much boost, and it has at most `KI_BOOST_LEVELS` (BrnBoostBurnout3.cpp:782, 876).
const BOOST_CHUNK_AMOUNT: f32 = 26.666666;
const BOOST_LEVELS: i32 = 3;
/// Burnout 3 `Prepare` sets its bar to level 2 (BrnBoostBurnout3.cpp:1459-1462, `miBoostLevel = 2`).
const BOOST_START_LEVEL: i32 = 2;
/// Burnout 2 `OnCrash` removes `mfCrashDecrease` (+0x130). Retail never stores that member (BrnBoostBurnout2.cpp:1533),
/// so its value is not known from the code. UNCERTAIN: taken as zero.
const BURNOUT2_CRASH_DECREASE: f32 = 0.0;

/// What the car is doing this step, as the boost strategy is told.
#[derive(Debug, Clone, Copy, Default)]
pub struct BoostInputs {
    pub dt: f32,
    /// The boost button is held.
    pub button: bool,
    /// Speed, m/s (`SetSpeed`).
    pub speed: f32,
    pub in_air: bool,
    pub drifting: bool,
    pub oncoming: bool,
    pub tailgating: bool,
    /// Degrees turned about the vertical since take-off (`SetSpinAngle`).
    pub spin_angle: f32,
    pub crashing: bool,
}

#[derive(Debug, Clone)]
pub struct BoostMeter {
    p: BoostMeterParams,
    amount: f32,
    max: f32,
    min_allowed: f32,
    level: i32,
    /// The per-car boost loss stat; zero uses the tuned burn rate.
    car_loss: f32,
    boosting: bool,
    requested: bool,
    time_boosting: f32,
    earning_enabled: bool,
    infinite: bool,
    speed: f32,
    crashing: bool,
    interrupted: bool,
    just_lost_chunk: bool,
    oncoming: bool,
    /// Which strategy's rules the bar follows (`BoostManager::SetBoostStrategy`). Never `None`.
    kind: BoostType,
    type_params: BoostTypeParams,
    /// Burnout 3's own level (`miBoostLevel`, +0x134). It sets the bar's maximum and is moved by takedowns and stunts.
    bar_level: i32,
    /// Burnout 2 `mfHiddenBoost`: earnings banked while a run is under way, paid out when the run empties.
    hidden: f32,
    /// Burnout 2 `miChainSize`, and `mbChainNotifyPending` (cleared by `take_chain_notify`).
    chain_size: i32,
    chain_pending: bool,
    /// Burnout 2 `mbBoostInterrupted`: set by a crash, cleared when a run starts from a full bar.
    chain_interrupted: bool,
    /// Burnout 2 `mbInChainMode`: the last step was a chain step.
    in_chain: bool,
    /// Burnout 2 `mfTimeSpentCheating`: the drop-off clock.
    cheat_time: f32,
    /// Burnout 2 `mStartPosition` / `mbBoostingLastUpdate` / `mfTotalDistanceTraveled` (BoostStrategy::UpdateChainExploits).
    run_start: [f32; 3],
    boosting_last: bool,
    run_distance: f32,
}

impl BoostMeter {
    /// BoostBurnout5::OnStuntCompletion @0x822A6C90 calls AddBoost for
    /// jumps/billboards; Prepare @0x822C1F8C zeros both rates. Smash has no
    /// completion arm. Preserve that callback flow without awarding the raw asset rates.
    /// Per-type: Burnout 2 (`BoostBurnout2::OnStuntCompletion`) banks jump and billboard while boosting; Burnout 3 adds the
    /// jump, and a billboard raises its level first (BrnBoostBurnout3.cpp `OnStuntCompletion`). Smash has no completion arm.
    pub fn on_stunt_completion(&mut self, element:StuntElement) -> f32 {
        let before=self.amount;
        match self.kind {
            BoostType::Danger => match element {
                StuntElement::Jump => self.bank_or_add(self.type_params.stunt_jump),
                StuntElement::Billboard => self.bank_or_add(self.type_params.stunt_billboard),
                StuntElement::Smash => {}
            },
            BoostType::Aggression => match element {
                StuntElement::Jump => self.add(self.type_params.stunt_jump),
                StuntElement::Billboard => {
                    self.raise_bar_level();
                    self.add(self.type_params.stunt_billboard);
                    self.update_max(false);
                }
                StuntElement::Smash => {}
            },
            _ => {
                if matches!(element,StuntElement::Jump|StuntElement::Billboard){self.add(0.0);}
            }
        }
        self.amount-before
    }

    /// `OnPropHit` (vtable slot 16): the smash earning. Burnout 2 banks it while boosting, Burnout 3 adds it, and
    /// Burnout 5 has no body (BoostBurnout3.cpp:0x822A6620, BoostBurnout2.cpp `OnPropHit`).
    pub fn on_prop_hit(&mut self) -> f32 {
        let before = self.amount;
        match self.kind {
            BoostType::Danger => self.bank_or_add(self.type_params.stunt_smash),
            BoostType::Aggression => self.add(self.type_params.stunt_smash),
            _ => {}
        }
        self.amount - before
    }

    /// Burnout 2 banks an award in `hidden` while a run is under way and adds it to the bar otherwise.
    fn bank_or_add(&mut self, amount: f32) {
        if self.boosting {
            self.hidden += amount;
        } else {
            self.add(amount);
        }
    }

    /// Burnout 3's level goes up by one, to at most `BOOST_LEVELS`.
    fn raise_bar_level(&mut self) {
        if self.bar_level < BOOST_LEVELS {
            self.bar_level += 1;
        }
    }
    /// The bar's boost type: the strategy the car selected (`BoostType::default()` Stunt until a car type is applied).
    /// The HUD colour uses the same id ladder (BrnRaceCarEntityModule.cpp:5672-5681).
    pub fn boost_type(&self) -> BoostType {
        self.kind
    }

    /// Host hook: the per-type tuning (chain bonus, stunt rewards) read beyond `BoostMeterParams`.
    pub fn set_type_params(&mut self, params: BoostTypeParams) {
        self.type_params = params;
    }

    /// `BoostManager::SetBoostStrategy` followed by `ApplyCarStats` (`HandleCarStatsUpdate`): switch the bar to `kind`,
    /// run that strategy's `Prepare` (the run state is cleared, Burnout 3 returns to level 2), then apply the car's
    /// boost level and loss level. `BoostType::None` is retail's rejected id and changes nothing.
    pub fn set_boost_type(&mut self, kind: BoostType, level: i32, loss_level: i32) {
        if kind == BoostType::None {
            return;
        }
        self.kind = kind;
        self.boosting = false;
        self.requested = false;
        self.time_boosting = 0.0;
        self.interrupted = false;
        self.just_lost_chunk = false;
        self.hidden = 0.0;
        self.chain_size = 0;
        self.chain_pending = false;
        self.chain_interrupted = false;
        self.in_chain = false;
        self.cheat_time = 0.0;
        self.run_start = [0.0; 3];
        self.boosting_last = false;
        self.run_distance = 0.0;
        if kind == BoostType::Aggression {
            self.bar_level = BOOST_START_LEVEL;
        }
        self.set_car_stat_boost_level(level, loss_level);
    }

    /// Builds a meter for a known boost type (`set_boost_type` on a new bar).
    pub fn new_for_type(kind: BoostType, p: BoostMeterParams, level: i32, loss_level: i32) -> Self {
        let mut m = Self::new(p, level, loss_level);
        m.set_boost_type(kind, level, loss_level);
        m
    }

    /// Burnout 2 chain notification (`GetIsChainNotifyPending`, BrnBoostBurnout2.cpp:176): once per chain payout,
    /// returns the chain size; `None` when no payout is waiting. Reading it clears the notification.
    pub fn take_chain_notify(&mut self) -> Option<u32> {
        if std::mem::take(&mut self.chain_pending) {
            Some(self.chain_size.max(0) as u32)
        } else {
            None
        }
    }

    /// The Burnout 2 chain size (`miChainSize`): payouts since the chain began.
    pub fn chain_size(&self) -> i32 {
        self.chain_size
    }

    /// `UpdateChainExploits` (BoostStrategy::UpdateChainExploits): the distance travelled since the current boost run began.
    /// A run starts when boosting turns on, and again after a chain payout. Call once per step, before `update`.
    /// Only the Burnout 2 drop-off reads it; without this call the distance stays zero and no drop-off applies.
    pub fn update_chain_exploits(&mut self, position: [f32; 3]) {
        if (!self.boosting_last && self.boosting) || self.chain_pending {
            self.run_start = position;
            self.run_distance = 0.0;
        }
        self.boosting_last = self.boosting;
        if self.boosting {
            let d = [
                position[0] - self.run_start[0],
                position[1] - self.run_start[1],
                position[2] - self.run_start[2],
            ];
            self.run_distance = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        }
    }
    /// `BoostBurnout5::OnTakedown` @0x822A6F60 (vtable slot 3): a five-instruction tail call, `AddBoost(mfTakedownEarning)`.
    /// `mfTakedownEarning` is `boostparamsasset` 576013 rec+0x08 (`TakedownEarning`, `BoostStrategy` +0x28). The caller is
    /// `RaceCarEntityModule`'s takedown sweep (BrnRaceCarEntityModule.cpp:8417), which calls it once per queued takedown whose
    /// aggressor is the player; there is no per-victim dedupe in that loop. Each call goes through `add`, so the
    /// speed multiplier (1x to 2x) and the earning gate (`mbBoostEarningEnabled`, `mbCrashing`) apply. The Burnout 2
    /// `mbBoosting`/`mfHiddenBoost` branch is not in B5 and is not ported. Returns the bar change.
    /// Per-type: Burnout 2's `OnTakedown` banks the award while boosting; Burnout 3's `OnTakedown` raises its level
    /// (to at most 3), refreshes the maximum and then adds the award (BrnBoostBurnout3.cpp `OnTakedown`).
    pub fn on_takedown(&mut self) -> f32 {
        let before = self.amount;
        match self.kind {
            BoostType::Danger => self.bank_or_add(self.p.takedown_earning),
            BoostType::Aggression => {
                self.raise_bar_level();
                self.update_max(false);
                self.add(self.p.takedown_earning);
            }
            _ => self.add(self.p.takedown_earning),
        }
        self.amount - before
    }

    /// `OnTakenDownByAIOrPlayer`: Burnout 3 drops a level (never below 1) and reports a lost chunk. Burnout 2 and
    /// Burnout 5 have empty bodies (BoostFoldedVirtualBodies.cpp), so this does nothing for them. Returns the bar change.
    pub fn on_taken_down(&mut self) -> f32 {
        let before = self.amount;
        if self.kind == BoostType::Aggression {
            if self.bar_level > 1 {
                self.bar_level -= 1;
                self.just_lost_chunk = true;
            }
            self.update_max(false);
        }
        self.amount - before
    }

    /// Apply one detected callback and return the actual bar change after speed scaling/clamping.
    /// Per-type: Burnout 2 banks near-miss and crash-escape awards while boosting and has no shortcut; Burnout 3 has
    /// no shortcut either. Trading paint, slam, shunt, grinding, rubbing and traffic checks add to the bar in every type.
    pub fn award(&mut self, reward: BoostReward) -> f32 {
        if reward == BoostReward::Takedown {
            return self.on_takedown();
        }
        let amount = match reward {
            BoostReward::NearMiss => self.p.near_miss_earning,
            BoostReward::CrashEscape => self.p.crash_escape_earning,
            BoostReward::TrafficCheck => self.p.traffic_check,
            BoostReward::Takedown => self.p.takedown_earning,
            BoostReward::TradingPaint => self.p.trading_paint_earning,
            BoostReward::Slam => self.p.slam_earning,
            BoostReward::Shunt => self.p.shunt_earning,
            BoostReward::Grinding => self.p.grinding_earning,
            BoostReward::Rubbing => self.p.rubbing_earning,
            BoostReward::Shortcut => 30.0,
        };
        let before = self.amount;
        match self.kind {
            BoostType::Danger if matches!(reward, BoostReward::NearMiss | BoostReward::CrashEscape) => {
                self.bank_or_add(amount)
            }
            BoostType::Danger | BoostType::Aggression if reward == BoostReward::Shortcut => {}
            _ => self.add(amount),
        }
        self.amount - before
    }

    pub fn award_stunt(&mut self, stunt: CompletedStunt) -> f32 {
        let before = self.amount;
        if stunt.mask & 1 != 0 {
            self.add(stunt.barrel_rolls as f32 * self.p.barrel_roll_earning);
        }
        if stunt.mask & 2 != 0 {
            self.add(self.p.air_spin_earning * stunt.air_spin_angle);
        }
        if stunt.mask & 4 != 0 {
            self.add(self.p.handbrake_180_earning * stunt.handbrake_turn_angle);
        }
        if stunt.mask & 8 != 0 {
            self.add(self.p.clean_landing);
        }
        self.amount - before
    }

    /// OnSlammed removes boost regardless of the earning or infinite-boost flags.
    /// Burnout 2's `OnSlammed` is an empty body (BoostFoldedVirtualBodies.cpp), so only the other two types remove boost.
    pub fn on_slammed(&mut self) -> f32 {
        let before = self.amount;
        if self.kind != BoostType::Danger {
            self.remove(self.p.being_slammed);
        }
        self.amount - before
    }

    /// Burnout 5's folded OnWrecked restores a minimum usable bar only in online modes. Burnout 3's OnWrecked is the
    /// same. Burnout 2 instead drops a boost under way (its hidden boost is forfeited) and removes no minimum.
    pub fn on_wrecked(&mut self, online: bool) {
        if self.kind == BoostType::Danger {
            if self.boosting {
                self.hidden = 0.0;
                self.chain_interrupted = false;
                self.amount = 0.0;
            }
            self.remove(self.p.on_wrecked);
            self.amount = self.amount.clamp(0.0, self.max);
            return;
        }
        self.remove(self.p.on_wrecked);
        self.amount = self.amount.clamp(0.0, self.max);
        if online && self.amount < self.min_allowed {
            self.amount = (self.min_allowed + 1.0).clamp(0.0, self.max);
        }
    }

    /// OnDriveThru @0x822C1FC0 bypasses earnings gates and refills the bar. Burnout 2 banks the refill while boosting
    /// and Burnout 3 raises its level first (BrnBoostBurnout2.cpp / BrnBoostBurnout3.cpp `OnDriveThru`).
    pub fn on_drive_thru(&mut self) {
        match self.kind {
            BoostType::Danger => {
                if self.boosting {
                    self.hidden = self.max;
                } else {
                    self.update_max(true);
                }
            }
            BoostType::Aggression => {
                self.raise_bar_level();
                self.update_max(true);
            }
            _ => self.update_max(true),
        }
    }

    /// Retail game-mode ids from BoostStrategy::OnModeStart @0x822A5FC8.
    /// Mode changes seed the bar; they do not select a car's boost colour/type.
    pub fn on_mode_start(&mut self, mode: u32, burnout2: bool) {
        match mode {
            0 | 3 | 7 | 8 => self.add(self.max * 0.25),
            5 => self.add(self.max),
            10 | 11 | 13 => self.amount = self.max * if burnout2 { 0.9 } else { 0.5 },
            _ => (),
        }
    }

    /// Synchronize callback context before processing awards for the current simulation step.
    pub fn set_gameplay_context(&mut self, speed: f32, crashing: bool) {
        self.speed = speed;
        if crashing && !self.crashing {
            self.on_crash();
        }
        self.crashing = crashing;
    }
    /// `BoostStrategy::Prepare` then `SetCarStatBoostLevel(level, loss)`: `level` segments of 10, half full.
    pub fn new(p: BoostMeterParams, level: i32, loss_level: i32) -> Self {
        let mut m = BoostMeter {
            p,
            amount: 0.0,
            max: 100.0,
            min_allowed: 0.0,
            level: 0,
            car_loss: 0.0,
            boosting: false,
            requested: false,
            time_boosting: 0.0,
            earning_enabled: true,
            infinite: false,
            speed: 0.0,
            crashing: false,
            interrupted: false,
            just_lost_chunk: false,
            oncoming: false,
            kind: BoostType::Stunt,
            type_params: BoostTypeParams::default(),
            bar_level: 0,
            hidden: 0.0,
            chain_size: 0,
            chain_pending: false,
            chain_interrupted: false,
            in_chain: false,
            cheat_time: 0.0,
            run_start: [0.0; 3],
            boosting_last: false,
            run_distance: 0.0,
        };
        m.set_car_stat_boost_level(level, loss_level);
        m
    }

    pub fn amount(&self) -> f32 {
        self.amount
    }

    pub fn max(&self) -> f32 {
        self.max
    }

    /// The bar's fill, 0..1 (`mfBoostAmount / mfMaxBoost`).
    pub fn fraction(&self) -> f32 {
        if self.max.abs() > f32::EPSILON {
            self.amount / self.max
        } else {
            0.0
        }
    }

    /// Host hook (event framework `SetBoostFraction`): set the bar to `fraction` of its maximum,
    /// bypassing the earning gates. Not a retail entry point.
    pub fn set_fraction(&mut self, fraction: f32) {
        if fraction.is_finite() {
            self.amount = (fraction.clamp(0.0, 1.0) * self.max).clamp(0.0, self.max);
        }
    }

    /// Segments of the bar: the car's boost level (`miCombinedBoostLevel`), or Burnout 3's own level when that is the bar.
    pub fn level(&self) -> i32 {
        if self.kind == BoostType::Aggression {
            self.bar_level
        } else {
            self.level
        }
    }

    pub fn boosting(&self) -> bool {
        self.boosting
    }

    pub fn oncoming(&self) -> bool {
        self.oncoming
    }

    pub fn is_full(&self) -> bool {
        self.amount >= self.max
    }

    pub fn set_infinite(&mut self, on: bool) {
        self.infinite = on;
    }

    pub fn set_earning_enabled(&mut self, on: bool) {
        self.earning_enabled = on;
    }

    /// `SetCarStatBoostLevel`: the car's boost stat sets the segment count and the burn rate.
    pub fn set_car_stat_boost_level(&mut self, level: i32, loss_level: i32) {
        // Burnout 3 ignores the car's level here: its bar is its own level (BrnBoostBurnout3.cpp:712).
        if self.kind != BoostType::Aggression {
            self.level = level;
        }
        self.car_loss = (loss_level as f32).clamp(0.0, 100.0);
        self.update_max(false);
        self.min_allowed = self.max * MIN_BOOST_BEFORE_USE;
        self.amount = (self.max * START_FRACTION).clamp(0.0, self.max);
    }

    /// `UpdateMaxBoost`: the base uses the car's level times 10 (BoostStrategy::UpdateMaxBoost @0x822C0EB0);
    /// Burnout 3 uses its own level times 26.67 (BrnBoostBurnout3.cpp:876).
    fn update_max(&mut self, fill: bool) {
        self.max = match self.kind {
            BoostType::Aggression => self.bar_level as f32 * BOOST_CHUNK_AMOUNT,
            _ => self.level as f32 * BOOST_PER_LEVEL,
        };
        if self.max == 0.0 {
            self.max = 1.0;
        }
        self.amount = self.amount.clamp(0.0, self.max);
        if fill {
            self.amount = self.max;
        }
    }

    /// `AddBoost`: earnings are worth up to double at speed. UpdateBoost converts
    /// physics mph to m/s before SetSpeed; AddBoost performs no further unit conversion.
    pub fn add(&mut self, amount: f32) {
        if !self.earning_enabled || self.crashing {
            return;
        }
        let mut mult = 1.0;
        if self.speed >= self.p.speed_for_min_earning {
            let t = (self.speed - self.p.speed_for_min_earning)
                / (self.p.speed_for_max_earning - self.p.speed_for_min_earning);
            mult = 1.0 + t.clamp(0.0, 1.0);
        }
        self.amount = (self.amount + mult * amount).clamp(0.0, self.max);
    }

    fn remove(&mut self, amount: f32) {
        self.amount = (self.amount - amount).max(0.0);
    }

    /// `AreWeAllowedToBoost`, red rules: a boost under way runs while there is any bar, a new one needs one chunk.
    /// Burnout 2 (`BoostBurnout2::AreWeAllowedToBoost` @0x822A6408) also keeps a chain step going on any boost at all.
    fn allowed(&self) -> bool {
        if self.boosting || (self.kind == BoostType::Danger && self.in_chain) {
            self.amount > 0.0
        } else {
            self.amount > self.min_allowed
        }
    }

    /// Whether the boost button would start (or continue) a boost right now.
    pub fn can_boost(&self) -> bool {
        self.allowed()
    }

    /// Crash entry (`OnCrash`): a boost under way ends. Burnout 2 also loses `mfCrashDecrease` and marks the run
    /// interrupted, so it pays no chain bonus (BrnBoostBurnout2.cpp `OnCrash`). Burnout 3 refreshes its maximum.
    pub fn on_crash(&mut self) {
        match self.kind {
            BoostType::Danger => {
                self.remove(BURNOUT2_CRASH_DECREASE);
                self.chain_interrupted = true;
                self.boosting = false;
            }
            BoostType::Aggression => {
                self.update_max(false);
                self.boosting = false;
            }
            _ => self.boosting = false,
        }
    }

    /// One step: `BoostStrategy::Update` with `BoostBurnout5::ApplyUpdate`. Returns whether the car boosts this step.
    pub fn update(&mut self, i: &BoostInputs) -> bool {
        let dt = i.dt;
        self.speed = i.speed;
        if i.crashing && !self.crashing {
            self.on_crash();
        }
        self.crashing = i.crashing;
        // Gameplay's OncomingDetector owns SetOncomingState's speed gate, PREVIOUS
        // state and 0.5s fade. This input is its resolved state, not a raw lane query.
        self.oncoming = i.oncoming && !i.crashing;
        // SetBoostRequested
        self.requested = self.allowed() && i.button && !i.crashing;

        match self.kind {
            BoostType::Danger => {
                self.apply_danger(i);
                return self.boosting;
            }
            BoostType::Aggression => {
                self.apply_aggression(i);
                return self.boosting;
            }
            _ => {}
        }

        // earning (Stunt: BoostBurnout5::ApplyUpdate)
        if i.in_air {
            self.add(self.p.air_earning * dt);
        }
        if i.drifting {
            self.add(self.p.drift_earning * dt);
        }
        if i.spin_angle > MIN_SPIN_ANGLE {
            self.add(self.p.air_spin_earning * dt);
        }
        if self.oncoming {
            self.add(self.p.oncoming_earning * dt);
        }
        if i.tailgating {
            self.add(self.p.tailgating_earning * dt);
        }

        // burn
        if self.boosting && !self.infinite {
            let rate = if self.car_loss == 0.0 {
                self.p.burn_rate_boost
            } else {
                self.car_loss
            };
            let before = self.amount;
            self.remove(rate * dt);
            // dropping below a whole segment loses a chunk (HasJustLostBoostChunk feeds the HUD)
            if (before / BOOST_PER_LEVEL).floor() > (self.amount / BOOST_PER_LEVEL).floor() {
                self.just_lost_chunk = true;
            }
        }

        // the request gate: a run younger than 1.25 s keeps being served after the button is released
        let inside_minimum_run = self.boosting && self.time_boosting < MIN_BOOST_TIME;
        if self.requested || inside_minimum_run {
            if self.amount > 0.0 {
                if !self.boosting {
                    if self.amount > self.min_allowed {
                        self.boosting = true;
                    }
                    self.time_boosting = 0.0;
                }
                self.time_boosting += dt;
            } else {
                self.boosting = false;
            }
        } else {
            self.interrupted = true;
            self.boosting = false;
        }
        if i.crashing {
            self.boosting = false;
        }
        self.boosting
    }

    /// `BoostBurnout2::ApplyUpdate` @0x822C1128: the Danger bar. Earnings bank in `hidden` while a run is under way and go
    /// straight to the bar otherwise. A run starts only from a full bar (`lbBoostFull`); a request or a run younger than
    /// 1.25 s keeps a boost going while the bar has any boost left. When a run empties the bar and was not interrupted,
    /// the hidden boost plus the chain bonus is paid back into the bar, and `chain_size` counts the payout. If that
    /// payout (or a boost under way) refills the bar to full, the chain continues. Otherwise the chain ends.
    /// The drop-off and high-speed earnings follow the same function; the continuous-boost bonus is written there but
    /// never read, so it has no effect and is not kept.
    fn apply_danger(&mut self, i: &BoostInputs) {
        let dt = i.dt;
        let mut inc = 0.0;
        if i.in_air {
            inc += self.p.air_earning * dt;
        }
        if i.drifting {
            if self.boosting && self.chain_size > 1 {
                if self.run_distance < MIN_DISTANCE_TILL_DROP_OFF {
                    // The clock runs from the chain's start and is clamped to [0, 20] (the fsel pair at 0x822C11D4..0x822C11F8).
                    let cheat = (self.cheat_time + dt).clamp(0.0, MIN_TIME_TILL_DROP_OFF);
                    self.cheat_time = cheat;
                    // The drift earning fades to nothing over the last 20 s; the factor is clamped to [0, 1].
                    let drop = ((MIN_TIME_TILL_DROP_OFF - cheat) * DROP_OFF_RATE).clamp(0.0, 1.0);
                    inc += drop * self.p.drift_earning * dt;
                } else {
                    self.cheat_time = 0.0;
                }
            } else {
                inc += self.p.drift_earning * dt;
            }
        }
        if self.oncoming {
            inc += self.p.oncoming_earning * dt;
        }
        if i.tailgating {
            self.add(self.p.tailgating_earning * dt);
        }
        if self.speed > HIGH_SPEED_THRESHOLD {
            inc += dt * HIGH_SPEED_EARNING;
        }

        self.in_chain = false;
        if self.boosting {
            self.hidden += inc;
        } else {
            self.add(inc);
        }

        let young = self.boosting && self.time_boosting < MIN_BOOST_TIME;
        let full = self.amount == self.max;
        if (self.requested || young) && self.amount > 0.0 && (self.boosting || full) {
            self.in_chain = true;
            if full {
                self.hidden = 0.0;
                self.boosting = true;
                self.time_boosting = 0.0;
                self.chain_interrupted = false;
            }
            self.time_boosting += dt;
            let rate = if self.car_loss == 0.0 { self.p.burn_rate_boost } else { self.car_loss };
            self.remove(rate * dt);
            if !(self.amount > 0.0) {
                self.boosting = false;
                if !self.chain_interrupted {
                    self.add(self.hidden + self.type_params.chain_bonus);
                    self.chain_pending = true;
                    self.chain_size += 1;
                }
            }
        } else {
            self.boosting = false;
            self.chain_size = 0;
        }
    }

    /// `BoostBurnout3::ApplyUpdate` @0x822C1880: the Aggression bar. Every earning goes straight to the bar. A request
    /// (`AreWeAllowedToBoost` already checked the start) runs the boost until the bar is empty, and a run younger than
    /// 1.25 s keeps going after the button is released. There is no chain and no hidden boost.
    fn apply_aggression(&mut self, i: &BoostInputs) {
        let dt = i.dt;
        if i.in_air {
            self.add(self.p.air_earning * dt);
        }
        if i.drifting {
            self.add(self.p.drift_earning * dt);
        }
        if self.oncoming {
            self.add(self.p.oncoming_earning * dt);
        }
        if i.tailgating {
            self.add(self.p.tailgating_earning * dt);
        }

        let was_boosting = self.boosting;
        let young = was_boosting && self.time_boosting < MIN_BOOST_TIME;
        if self.requested || young {
            if self.infinite {
                self.boosting = true;
            } else if self.amount > 0.0 {
                if !was_boosting {
                    self.time_boosting = 0.0;
                }
                self.boosting = true;
                self.time_boosting += dt;
                let rate = if self.car_loss == 0.0 { self.p.burn_rate_boost } else { self.car_loss };
                self.remove(rate * dt);
            } else {
                self.boosting = false;
            }
        } else {
            self.boosting = false;
        }
    }

    /// `HasJustLostBoostChunk`: reads and clears the flag.
    pub fn take_lost_chunk(&mut self) -> bool {
        std::mem::take(&mut self.just_lost_chunk)
    }

    /// Whether a boost was cut short since the last call (the button released after the minimum run).
    pub fn take_interrupted(&mut self) -> bool {
        std::mem::take(&mut self.interrupted)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn params() -> BoostMeterParams {
        BoostMeterParams {
            air_earning: 8.0,
            drift_earning: 5.0,
            air_spin_earning: 4.0,
            burn_rate_boost: 10.0,
            speed_for_min_earning: 40.0,
            speed_for_max_earning: 120.0,
            ..Default::default()
        }
    }

    fn step(m: &mut BoostMeter, button: bool, secs: f32) {
        let n = (secs * 60.0) as usize;
        for _ in 0..n {
            m.update(&BoostInputs {
                dt: 1.0 / 60.0,
                button,
                ..Default::default()
            });
        }
    }

    #[test]
    fn the_bar_starts_half_full_with_ten_per_segment() {
        let m = BoostMeter::new(params(), 8, 0);
        assert_eq!(m.max(), 80.0);
        assert_eq!(m.amount(), 40.0);
        assert!((m.fraction() - 0.5).abs() < 1e-6);
    }

    #[test]
    fn boosting_burns_the_bar_at_the_tuned_rate_and_stops_when_empty() {
        let mut m = BoostMeter::new(params(), 10, 0);
        step(&mut m, true, 1.0);
        assert!(m.boosting());
        assert!((m.amount() - 40.0).abs() < 0.5, "{}", m.amount());
        step(&mut m, true, 6.0);
        assert!(!m.boosting());
        assert_eq!(m.amount(), 0.0);
    }

    #[test]
    fn a_run_under_1_25_seconds_continues_after_the_button_is_released() {
        let mut m = BoostMeter::new(params(), 10, 0);
        step(&mut m, true, 0.2);
        step(&mut m, false, 0.5);
        assert!(m.boosting());
        step(&mut m, false, 1.0);
        assert!(!m.boosting());
    }

    #[test]
    fn a_new_boost_needs_one_chunk_but_a_running_one_does_not() {
        let mut m = BoostMeter::new(params(), 10, 0);
        m.amount = 10.0; // below 15 % of 100
        step(&mut m, true, 0.5);
        assert!(
            !m.boosting(),
            "below the one-chunk floor a boost cannot start"
        );
        m.amount = 20.0;
        step(&mut m, true, 0.2);
        assert!(m.boosting());
        m.amount = 5.0;
        step(&mut m, true, 0.1);
        assert!(m.boosting(), "a boost under way runs on to empty");
    }

    #[test]
    fn drifting_and_air_time_earn_more_at_speed() {
        let earn = |speed: f32| {
            let mut m = BoostMeter::new(params(), 10, 0);
            let start = m.amount();
            for _ in 0..60 {
                m.update(&BoostInputs {
                    dt: 1.0 / 60.0,
                    speed,
                    drifting: true,
                    ..Default::default()
                });
            }
            m.amount() - start
        };
        let slow = earn(5.0);
        let fast = earn(130.0);
        assert!((slow - 5.0).abs() < 0.2, "{slow}");
        assert!(fast > 1.9 * slow, "{fast} vs {slow}");
    }

    #[test]
    fn nothing_is_earned_while_crashing_and_a_crash_ends_the_boost() {
        let mut m = BoostMeter::new(params(), 10, 0);
        step(&mut m, true, 0.1);
        assert!(m.boosting());
        let a = m.amount();
        m.update(&BoostInputs {
            dt: 1.0 / 60.0,
            button: true,
            crashing: true,
            drifting: true,
            ..Default::default()
        });
        assert!(!m.boosting());
        assert!(m.amount() <= a);
    }

    #[test]
    fn the_car_loss_stat_overrides_the_tuned_burn_rate() {
        let mut m = BoostMeter::new(params(), 10, 20);
        step(&mut m, true, 1.0);
        assert!((m.amount() - 30.0).abs() < 0.5, "{}", m.amount());
    }

    #[test]
    fn a_takedown_earns_the_tuned_amount_scaled_by_speed() {
        let mut p = params();
        p.takedown_earning = 5.0;
        let mut m = BoostMeter::new(p, 20, 0);
        // Below speed_for_min_earning (40 m/s) the multiplier is 1.
        m.set_gameplay_context(10.0, false);
        assert!((m.on_takedown() - 5.0).abs() < 1e-4);
        // At speed_for_max_earning (120 m/s) it is 2.
        m.set_gameplay_context(120.0, false);
        assert!((m.on_takedown() - 10.0).abs() < 1e-4);
    }

    #[test]
    fn each_takedown_stacks_and_the_bar_clamps_at_full() {
        let mut p = params();
        p.takedown_earning = 25.0;
        let mut m = BoostMeter::new(p, 10, 0); // max 100, starts at 50
        m.set_gameplay_context(0.0, false);
        assert!((m.on_takedown() - 25.0).abs() < 1e-4);
        assert!((m.on_takedown() - 25.0).abs() < 1e-4);
        // 50 + 25 + 25 reaches the 100 maximum exactly; a further takedown has no room left.
        assert!((m.amount() - 100.0).abs() < 1e-4);
        assert!(m.is_full());
        assert_eq!(m.on_takedown(), 0.0);
    }

    #[test]
    fn a_takedown_is_refused_while_crashing_or_when_earning_is_off() {
        let mut p = params();
        p.takedown_earning = 5.0;
        let mut m = BoostMeter::new(p, 20, 0);
        let start = m.amount();
        m.set_gameplay_context(60.0, true);
        assert_eq!(m.on_takedown(), 0.0);
        m.set_gameplay_context(60.0, false);
        m.set_earning_enabled(false);
        assert_eq!(m.on_takedown(), 0.0);
        assert_eq!(m.amount(), start);
    }

    #[test]
    fn callback_rewards_use_asset_rates_and_the_shared_earning_gate() {
        let mut p = params();
        p.near_miss_earning = 2.0;
        p.crash_escape_earning = 3.0;
        p.traffic_check = 4.0;
        p.takedown_earning = 5.0;
        p.slam_earning = 6.0;
        let mut m = BoostMeter::new(p, 20, 0);
        for (reward, expected) in [
            (BoostReward::NearMiss, 2.0),
            (BoostReward::CrashEscape, 3.0),
            (BoostReward::TrafficCheck, 4.0),
            (BoostReward::Takedown, 5.0),
            (BoostReward::Slam, 6.0),
            (BoostReward::Shortcut, 30.0),
        ] {
            assert_eq!(m.award(reward), expected);
        }
        m.set_gameplay_context(130.0, false);
        assert_eq!(m.award(BoostReward::NearMiss), 4.0);
        m.set_earning_enabled(false);
        assert_eq!(m.award(BoostReward::Takedown), 0.0);
        m.set_earning_enabled(true);
        m.set_gameplay_context(130.0, true);
        assert_eq!(m.award(BoostReward::Takedown), 0.0);
    }

    #[test]
    fn earning_thresholds_compare_raw_mps_without_reconverting_to_mph() {
        let earn = |speed: f32| {
            let mut m = BoostMeter::new(params(), 20, 0);
            m.set_gameplay_context(speed, false);
            let before = m.amount();
            m.add(10.0);
            m.amount() - before
        };
        // Source: minimum40, maximum120 raw asset ints against speed in m/s.
        for (speed, expected) in [(20.0, 10.0), (40.0, 10.0), (80.0, 15.0), (120.0, 20.0)] {
            assert!((earn(speed) - expected).abs() < 0.0001);
        }
    }

    #[test]
    fn completed_stunt_mask_pays_each_independent_field_once() {
        let mut p = params();
        p.air_spin_earning = 0.01;
        p.barrel_roll_earning = 3.0;
        p.handbrake_180_earning = 0.02;
        p.clean_landing = 2.0;
        let mut m = BoostMeter::new(p, 10, 0);
        let stunt = CompletedStunt {
            mask: 15,
            barrel_rolls: 2,
            air_spin_angle: 360.0,
            handbrake_turn_angle: 180.0,
        };
        assert!((m.award_stunt(stunt) - 15.2).abs() < 0.0001);
        assert_eq!(m.award_stunt(CompletedStunt { mask: 16, ..stunt }), 0.0);
    }

    #[test]
    fn continuous_tailgating_oncoming_earn_by_elapsed_time() {
        let mut p = params();
        p.oncoming_earning = 3.0;
        p.tailgating_earning = 2.0;
        let run = |dt: f32, count: usize| {
            let mut m = BoostMeter::new(p.clone(), 10, 0);
            for _ in 0..count {
                m.update(&BoostInputs {
                    dt,
                    speed: 10.0,
                    oncoming: true,
                    tailgating: true,
                    ..Default::default()
                });
            }
            m.amount()
        };
        assert!((run(0.1, 10) - run(0.01, 100)).abs() < 0.001);
        assert!((run(0.1, 10) - 55.0).abs() < 0.001);
    }

    #[test]
    fn resolved_oncoming_stops_earning_immediately_when_upstream_fade_ends() {
        let mut p = params();
        p.oncoming_earning = 1.0;
        let mut m = BoostMeter::new(p, 10, 0);
        m.update(&BoostInputs {
            dt: 0.1,
            oncoming: true,
            ..Default::default()
        });
        assert!(m.oncoming());
        assert!((m.amount() - 50.1).abs() < 0.001);
        let amount = m.amount();
        m.update(&BoostInputs {
            dt: 0.2,
            speed: 10.0,
            ..Default::default()
        });
        assert!(!m.oncoming());
        assert_eq!(m.amount(), amount);
    }

    #[test]
    fn mode_seed_gates_and_penalties_follow_retail_operations() {
        let mut p = params();
        p.being_slammed = 8.0;
        p.on_wrecked = 100.0;
        let mut m = BoostMeter::new(p, 10, 0);
        m.on_mode_start(0, false);
        assert_eq!(m.amount(), 75.0);
        m.on_mode_start(5, false);
        assert_eq!(m.amount(), 100.0);
        m.set_earning_enabled(false);
        m.amount = 0.0;
        m.on_mode_start(0, false);
        assert_eq!(m.amount(), 0.0);
        m.on_mode_start(10, false);
        assert_eq!(m.amount(), 50.0); // direct store bypasses earning gate
        m.set_infinite(true);
        assert_eq!(m.on_slammed(), -8.0);
        m.on_wrecked(true);
        assert_eq!(m.amount(), 16.0);
        m.on_drive_thru();
        assert_eq!(m.amount(), 100.0);
        m.on_mode_start(14, true);
        assert_eq!(m.amount(), 100.0);
        assert_eq!(m.boost_type(), BoostType::Stunt);
    }
}

#[cfg(test)]
mod per_type_tests {
    use super::*;

    fn step(dt: f32, button: bool) -> BoostInputs {
        BoostInputs { dt, button, ..Default::default() }
    }

    fn params() -> BoostMeterParams {
        BoostMeterParams {
            air_earning: 8.0,
            drift_earning: 5.0,
            burn_rate_boost: 100.0,
            takedown_earning: 40.0,
            trading_paint_earning: 10.0,
            near_miss_earning: 7.0,
            traffic_check: 3.0,
            // Without a speed range the earning multiplier divides by zero (the bar would become NaN).
            speed_for_min_earning: 40.0,
            speed_for_max_earning: 120.0,
            ..Default::default()
        }
    }

    #[test]
    fn car_type_byte_maps_to_the_three_retail_strategies() {
        assert_eq!(BoostType::from_car_type(0), Some(BoostType::Danger));
        assert_eq!(BoostType::from_car_type(1), Some(BoostType::Aggression));
        assert_eq!(BoostType::from_car_type(2), Some(BoostType::Stunt));
        assert_eq!(BoostType::from_car_type(3), None);
        assert_eq!(BoostType::from_car_type(255), None);
        assert_eq!(BoostType::Danger.car_type(), Some(0));
        assert_eq!(BoostType::Aggression.car_type(), Some(1));
        assert_eq!(BoostType::Stunt.car_type(), Some(2));
        assert_eq!(BoostType::None.car_type(), None);
    }

    #[test]
    fn set_boost_type_switches_the_bar_and_rejects_none() {
        let mut m = BoostMeter::new(params(), 10, 0);
        assert_eq!(m.boost_type(), BoostType::Stunt);
        m.set_boost_type(BoostType::Danger, 10, 0);
        assert_eq!(m.boost_type(), BoostType::Danger);
        m.set_boost_type(BoostType::None, 10, 0);
        assert_eq!(m.boost_type(), BoostType::Danger);
        let m = BoostMeter::new_for_type(BoostType::Aggression, params(), 10, 0);
        assert_eq!(m.boost_type(), BoostType::Aggression);
    }

    #[test]
    fn danger_run_starts_only_from_a_full_bar() {
        // Half a bar (50 of 100) is enough to be allowed to boost, but a Burnout 2 run does not start from it.
        let mut m = BoostMeter::new_for_type(BoostType::Danger, params(), 10, 0);
        assert!(m.can_boost());
        assert!(!m.update(&step(0.1, true)));
        assert!((m.amount() - 50.0).abs() < 1e-4);
        m.set_fraction(1.0);
        assert!(m.update(&step(0.1, true)));
    }

    #[test]
    fn danger_chain_pays_the_bonus_and_continues_when_the_bar_refills() {
        let mut p = params();
        p.burn_rate_boost = 100.0;
        let mut m = BoostMeter::new_for_type(BoostType::Danger, p, 10, 0);
        m.set_type_params(BoostTypeParams { chain_bonus: 100.0, ..Default::default() });
        m.set_fraction(1.0);
        assert!(m.update(&step(0.5, true))); // full: run starts, 100 -> 50
        assert!((m.amount() - 50.0).abs() < 1e-4);
        // The bar empties during the run: the payout (hidden 0 + bonus 100) refills it to full, one chain notified.
        assert!(!m.update(&step(0.5, true)));
        assert!((m.amount() - 100.0).abs() < 1e-4);
        assert_eq!(m.take_chain_notify(), Some(1));
        assert_eq!(m.take_chain_notify(), None);
        assert_eq!(m.chain_size(), 1);
        // The refilled bar is full, so the next step keeps the chain alive.
        assert!(m.update(&step(0.5, true)));
        assert!((m.amount() - 50.0).abs() < 1e-4);
    }

    #[test]
    fn danger_chain_ends_when_the_payout_does_not_refill_the_bar() {
        let mut p = params();
        p.burn_rate_boost = 100.0;
        let mut m = BoostMeter::new_for_type(BoostType::Danger, p, 10, 0);
        m.set_type_params(BoostTypeParams { chain_bonus: 20.0, ..Default::default() });
        m.set_fraction(1.0);
        m.update(&step(0.5, true));
        m.update(&step(0.5, true)); // empties; payout 20 is not full
        assert_eq!(m.take_chain_notify(), Some(1));
        assert!(!m.update(&step(0.5, true)));
        assert_eq!(m.chain_size(), 0);
    }

    #[test]
    fn danger_crash_ends_the_run_and_forfeits_the_payout() {
        let mut m = BoostMeter::new_for_type(BoostType::Danger, params(), 10, 0);
        m.set_type_params(BoostTypeParams { chain_bonus: 100.0, ..Default::default() });
        m.set_fraction(1.0);
        assert!(m.update(&step(0.1, true)));
        m.on_crash();
        assert!(!m.boosting());
        assert!(!m.update(&step(0.1, true)));
        assert_eq!(m.take_chain_notify(), None);
    }

    #[test]
    fn danger_drift_drop_off_fades_the_drift_earning_late_in_a_long_chain() {
        let mut m = BoostMeter::new_for_type(BoostType::Danger, params(), 10, 0);
        m.set_fraction(0.5);
        m.boosting = true;
        m.time_boosting = 0.5;
        m.chain_size = 2;
        m.cheat_time = 19.95;
        // 19.95 + 0.1 clamps to 20 s, so the drop-off factor is zero and the drift adds nothing to the hidden boost.
        m.update(&BoostInputs { dt: 0.1, button: true, drifting: true, ..Default::default() });
        assert!(m.hidden.abs() < 1e-5);
        assert!((m.cheat_time - 20.0).abs() < 1e-5);
    }

    #[test]
    fn danger_drift_is_full_on_a_short_chain_and_after_200_metres() {
        // A chain of one is never dropped off.
        let mut m = BoostMeter::new_for_type(BoostType::Danger, params(), 10, 0);
        m.set_fraction(0.5);
        m.boosting = true;
        m.time_boosting = 0.5;
        m.chain_size = 1;
        m.cheat_time = 19.95;
        m.update(&BoostInputs { dt: 0.1, button: true, drifting: true, ..Default::default() });
        assert!((m.hidden - 0.5).abs() < 1e-4);
        // Past 200 m from the run's start, a long chain earns no drift at all and its clock is reset
        // (the else arm of the distance test in BrnBoostBurnout2::ApplyUpdate adds nothing to the boost).
        let mut m = BoostMeter::new_for_type(BoostType::Danger, params(), 10, 0);
        m.set_fraction(0.5);
        m.boosting = true;
        m.time_boosting = 0.5;
        m.chain_size = 2;
        m.cheat_time = 19.95;
        m.run_distance = 250.0;
        m.update(&BoostInputs { dt: 0.1, button: true, drifting: true, ..Default::default() });
        assert!(m.hidden.abs() < 1e-5);
        assert_eq!(m.cheat_time, 0.0);
    }

    #[test]
    fn update_chain_exploits_measures_the_run_from_its_start() {
        let mut m = BoostMeter::new_for_type(BoostType::Danger, params(), 10, 0);
        m.update_chain_exploits([0.0, 0.0, 0.0]);
        m.boosting = true;
        m.update_chain_exploits([0.0, 0.0, 0.0]);
        m.update_chain_exploits([3.0, 4.0, 0.0]);
        assert!((m.run_distance - 5.0).abs() < 1e-5);
    }

    #[test]
    fn danger_banks_takedowns_and_near_misses_while_boosting_but_adds_trading_paint() {
        let mut m = BoostMeter::new_for_type(BoostType::Danger, params(), 10, 0);
        m.set_fraction(0.5);
        m.boosting = true;
        assert_eq!(m.on_takedown(), 0.0);
        assert!((m.hidden - 40.0).abs() < 1e-4);
        assert_eq!(m.award(BoostReward::NearMiss), 0.0);
        assert!((m.hidden - 47.0).abs() < 1e-4);
        // Trading paint is added to the bar at once in Burnout 2.
        assert!((m.award(BoostReward::TradingPaint) - 10.0).abs() < 1e-4);
        m.boosting = false;
        // Off a run a takedown adds to the bar directly.
        assert!((m.on_takedown() - 40.0).abs() < 1e-4);
    }

    #[test]
    fn danger_drive_thru_banks_the_refill_while_boosting() {
        let mut m = BoostMeter::new_for_type(BoostType::Danger, params(), 10, 0);
        m.set_fraction(0.5);
        m.boosting = true;
        m.on_drive_thru();
        assert!((m.hidden - 100.0).abs() < 1e-4);
        assert!((m.amount() - 50.0).abs() < 1e-4);
    }

    #[test]
    fn aggression_bar_follows_its_own_level_not_the_car_stat() {
        let mut m = BoostMeter::new_for_type(BoostType::Aggression, params(), 10, 0);
        assert_eq!(m.level(), 2);
        assert!((m.max() - 2.0 * 26.666666).abs() < 1e-3);
        assert!((m.amount() - m.max() * 0.5).abs() < 1e-3);
        // The car's stat does not move the maximum.
        m.set_car_stat_boost_level(3, 0);
        assert!((m.max() - 2.0 * 26.666666).abs() < 1e-3);
    }

    #[test]
    fn aggression_takedowns_raise_and_being_taken_down_lowers_the_level() {
        let mut m = BoostMeter::new_for_type(BoostType::Aggression, params(), 10, 0);
        m.on_takedown();
        assert_eq!(m.level(), 3);
        assert!((m.max() - 3.0 * 26.666666).abs() < 1e-3);
        m.on_takedown(); // capped at three levels
        assert_eq!(m.level(), 3);
        m.on_taken_down();
        assert_eq!(m.level(), 2);
        assert!(m.take_lost_chunk());
        m.on_taken_down();
        m.on_taken_down(); // never below one level
        assert_eq!(m.level(), 1);
    }

    #[test]
    fn aggression_starts_from_any_part_full_bar_and_burns() {
        let mut m = BoostMeter::new_for_type(BoostType::Aggression, params(), 10, 0);
        let before = m.amount();
        assert!(m.update(&step(0.1, true)));
        assert!(m.amount() < before);
    }

    #[test]
    fn aggression_stunts_raise_level_on_billboards_only() {
        let mut m = BoostMeter::new_for_type(BoostType::Aggression, params(), 10, 0);
        m.set_type_params(BoostTypeParams { stunt_jump: 5.0, stunt_billboard: 9.0, stunt_smash: 2.0, ..Default::default() });
        assert!((m.on_stunt_completion(StuntElement::Jump) - 5.0).abs() < 1e-4);
        assert_eq!(m.level(), 2);
        assert_eq!(m.on_stunt_completion(StuntElement::Smash), 0.0);
        assert_eq!(m.level(), 2);
        m.on_stunt_completion(StuntElement::Billboard);
        assert_eq!(m.level(), 3);
        assert!((m.on_prop_hit() - 2.0).abs() < 1e-4);
    }

    #[test]
    fn aggression_drive_thru_adds_a_level_and_refills() {
        let mut m = BoostMeter::new_for_type(BoostType::Aggression, params(), 10, 0);
        m.on_drive_thru();
        assert_eq!(m.level(), 3);
        assert!((m.amount() - m.max()).abs() < 1e-4);
    }

    #[test]
    fn shortcuts_are_empty_bodies_for_danger_and_aggression() {
        let mut d = BoostMeter::new_for_type(BoostType::Danger, params(), 10, 0);
        let mut a = BoostMeter::new_for_type(BoostType::Aggression, params(), 10, 0);
        assert_eq!(d.award(BoostReward::Shortcut), 0.0);
        assert_eq!(a.award(BoostReward::Shortcut), 0.0);
    }

    #[test]
    fn switching_type_resets_the_run_state() {
        let mut m = BoostMeter::new_for_type(BoostType::Danger, params(), 10, 0);
        m.set_fraction(1.0);
        m.update(&step(0.1, true));
        assert!(m.boosting());
        m.set_boost_type(BoostType::Aggression, 10, 0);
        assert!(!m.boosting());
        assert_eq!(m.chain_size(), 0);
        assert_eq!(m.level(), 2);
    }
}
