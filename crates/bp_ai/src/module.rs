//! `BrnAI::AIModule` event handling (`BrnAIModule_Events.cpp`) and the `AICar` entry points it
//! calls (`BrnAICar_Update.cpp`: `OnModeStart`, `OnModeStartRacing`, `OnReachedCheckpoint`).
//!
//! The module owns the 35 global race cars' AI state. The race-car module posts *management
//! events* (attach AI control, activate / deactivate a race car, detach, player taken over, set up
//! an out-of-range car, add / remove a car from the current mode) and the game state module posts
//! *game actions* (rolling start, race started, finished, a car reached the finish or a checkpoint,
//! a player takedown, mode start / end). [`AiModule`] applies them to [`CarSlot`]s with the same
//! state transitions and field writes; the retail asserts become [`EventError`]s and leave the
//! state untouched.
//!
//! Host differences: the race balancer is behind [`BalanceEvents`] (it lives in `bp_events`, which
//! depends on this crate); the route request manager's A* distance function and block sections are
//! plain fields on [`AiModule`]; routes and drivers are the host's (`CarSlot::route_valid`,
//! `CarSlot::driver`).
use crate::buzz_by::BuzzBy;
use crate::driver::Behaviour;
use glam::Vec3;

pub const GLOBAL_RACE_CARS: usize = 35;
/// `KI_MAX_ACTIVE_RACE_CARS`: AI driver slots.
pub const ACTIVE_RACE_CARS: usize = 8;
pub const INVALID_SECTION: u16 = 0x7FFF;

/// `ERouteFindingStyle`.
pub mod style {
    pub const FREE_ROAM: i32 = 0;
    pub const RACE: i32 = 1;
    pub const ROAD_RAGE: i32 = 2;
    pub const PURSUIT: i32 = 3;
    pub const AVOID_PLAYER: i32 = 4;
    pub const ALWAYS_STRAIGHT: i32 = 5;
    pub const MARKED_MAN: i32 = 6;
}

/// `EAISpeedSelectionMethod::FREE_ROAM`.
pub const SPEED_SELECTION_FREE_ROAM: i32 = 0;

/// `KAF_PERSONALITY_BASE_AGGRESSION[personality]` (BrnAICar_Update.cpp, `flt_820C41A0`), the aggression
/// `AICar::Reset` seeds a car with.
const PERSONALITY_BASE_AGGRESSION: [f32; 2] = [0.0, 0.5];
/// `KF_SECTION_SPEED_TO_BUZZ_RATIO` (BrnAICar_Update.cpp, `flt_820C5E94`, 1/130): the buzz frequency ratio
/// `AICar::UpdateOutOfRangeData` derives from the record's speed byte.
const SECTION_SPEED_TO_BUZZ_RATIO: f32 = 0.0076923077;

/// `EAICarState`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CarState {
    #[default]
    Inactive,
    OutOfRange,
    InRange,
}

/// The `AICar` fields the event handlers read and write.
#[derive(Debug, Clone)]
pub struct CarSlot {
    pub state: CarState,
    pub is_player: bool,
    pub is_driven_by_player: bool,
    pub is_in_game_mode: bool,
    pub behaviour: Behaviour,
    pub previous_behaviour: Behaviour,
    pub behaviour_timer: f32,
    pub route_style: i32,
    pub speed_selection_method: i32,
    pub wrong_way_time: f32,
    /// `Route::miNodeCount > 0` (`InvalidateRoute` empties it).
    pub route_valid: bool,
    pub route_time_stamp: i32,
    pub destination_section: u16,
    pub use_ai_shortcuts: bool,
    pub wants_alternative_route: bool,
    pub opponent_index: i32,
    pub personality: i32,
    pub aggression_level: f32,
    pub proximity_to_speed_match: f32,
    pub time_for_speed_match: f32,
    pub relative_speed_for_match: f32,
    pub acceleration_rate_for_speed_match: f32,
    pub asset_key: u64,
    pub position: Vec3,
    pub direction: Vec3,
    pub best_section: u16,
    pub default_section: u16,
    pub current_checkpoint: i32,
    pub distance_to_checkpoint: f32,
    pub has_block_checkpoints: bool,
    pub force_standard_route: bool,
    pub race_timer: f32,
    pub alternative_route_timer: f32,
    /// The AI driver slot driving this car, while in range.
    pub driver: Option<usize>,
    /// `AICar::mfBuzzFrequencyRatio` (0..1): `UpdateOutOfRangeData` sets it; `Reset` leaves it alone.
    pub buzz_frequency_ratio: f32,
}

impl Default for CarSlot {
    fn default() -> Self {
        Self {
            state: CarState::Inactive,
            is_player: false,
            is_driven_by_player: false,
            is_in_game_mode: false,
            behaviour: Behaviour::Cruising,
            previous_behaviour: Behaviour::Cruising,
            behaviour_timer: 0.0,
            route_style: style::FREE_ROAM,
            speed_selection_method: SPEED_SELECTION_FREE_ROAM,
            wrong_way_time: 0.0,
            route_valid: false,
            route_time_stamp: 0,
            destination_section: INVALID_SECTION,
            use_ai_shortcuts: false,
            wants_alternative_route: false,
            opponent_index: -1,
            personality: 0,
            aggression_level: 0.0,
            proximity_to_speed_match: 0.0,
            time_for_speed_match: 0.0,
            relative_speed_for_match: 0.0,
            acceleration_rate_for_speed_match: 0.0,
            asset_key: 0,
            position: Vec3::ZERO,
            direction: Vec3::Z,
            best_section: INVALID_SECTION,
            default_section: INVALID_SECTION,
            current_checkpoint: 0,
            distance_to_checkpoint: f32::MAX,
            has_block_checkpoints: false,
            force_standard_route: false,
            race_timer: 0.0,
            alternative_route_timer: 0.0,
            driver: None,
            buzz_frequency_ratio: 0.0,
        }
    }
}

impl CarSlot {
    /// `IsActive`: in range or out of range.
    pub fn is_active(&self) -> bool {
        matches!(self.state, CarState::InRange | CarState::OutOfRange)
    }
    /// `IsOpponent`.
    pub fn is_opponent(&self) -> bool {
        self.opponent_index != -1 && !self.is_player
    }
    fn invalidate_route(&mut self) {
        self.route_valid = false;
    }
    fn set_behaviour(&mut self, behaviour: Behaviour) {
        self.behaviour_timer = 0.0;
        self.previous_behaviour = self.behaviour;
        self.behaviour = behaviour;
    }
    fn set_aggression(&mut self, level: f32) {
        self.aggression_level = level;
    }

    /// `AICar::OnModeStart`: join the mode with a route-finding style, speed selection and
    /// aggressiveness from the rank ratio.
    #[allow(clippy::too_many_arguments)]
    fn on_mode_start(&mut self, speed_selection: i32, opponent_index: i32, route_style: i32, can_deviate: bool, can_use_ai_shortcuts: bool, destination_section: u16, rank_ratio: f32) -> Result<(), EventError> {
        if !self.is_active() {
            return Err(EventError::NotActive);
        }
        if !(0..8).contains(&opponent_index) {
            return Err(EventError::BadOpponentIndex(opponent_index));
        }
        if !(0.0..=1.0).contains(&rank_ratio) {
            return Err(EventError::BadRankRatio(rank_ratio));
        }
        self.race_timer = 0.0;
        self.alternative_route_timer = 0.0;
        self.wrong_way_time = 0.0;
        self.behaviour_timer = 0.0;
        self.route_style = route_style;
        self.wants_alternative_route = can_deviate;
        self.route_time_stamp += 1;
        self.distance_to_checkpoint = f32::MAX;
        self.use_ai_shortcuts = can_use_ai_shortcuts;
        self.route_valid = false;
        self.is_in_game_mode = true;
        self.default_section = INVALID_SECTION;
        self.has_block_checkpoints = route_style == style::RACE;
        self.current_checkpoint = 0;
        self.force_standard_route = true;
        self.previous_behaviour = self.behaviour;
        self.behaviour = Behaviour::StartLine;
        self.speed_selection_method = speed_selection;
        self.destination_section = destination_section;
        self.opponent_index = opponent_index;
        if route_style == style::ROAD_RAGE {
            return Ok(());
        }
        let (relative_speed, acceleration, proximity, time) = if route_style == style::MARKED_MAN {
            self.set_aggression((1.0 - 0.2) * rank_ratio + 0.2);
            (0.5, 1.0, 1.0, 1.0)
        } else {
            // KAF_RANK_AGGRESSION_LO / HI: 0.1 .. 0.6 for both personalities
            self.set_aggression((0.6 - 0.1) * rank_ratio + 0.1);
            (0.7, 0.7, 0.7, 0.7)
        };
        self.proximity_to_speed_match = proximity;
        self.time_for_speed_match = time;
        self.relative_speed_for_match = relative_speed;
        self.acceleration_rate_for_speed_match = acceleration;
        Ok(())
    }

    /// `AICar::OnModeStartRacing`: the countdown is over, cruise.
    fn on_mode_start_racing(&mut self) {
        self.set_behaviour(Behaviour::Cruising);
        self.force_standard_route = false;
    }

    /// `AICar::OnReachedCheckpoint`.
    fn on_reached_checkpoint(&mut self, checkpoint: i32, destination_section: u16) {
        self.invalidate_route();
        self.destination_section = destination_section;
        self.current_checkpoint = checkpoint + 1;
        self.distance_to_checkpoint = f32::MAX;
        self.has_block_checkpoints = self.route_style == style::RACE;
    }
}

/// Why an event was refused (the retail assert it would have fired).
#[derive(Debug, Clone, PartialEq)]
pub enum EventError {
    BadCar(usize),
    BadDriverSlot(usize),
    NotActive,
    AlreadyActive,
    WrongState(CarState),
    DriverBusy,
    BadOpponentIndex(i32),
    BadRankRatio(f32),
    BadPosition,
    NoMode,
}

/// `AIModuleIO` management events (`RaceCarAIInterface::mManagementQueue`).
#[derive(Debug, Clone, PartialEq)]
pub enum ManagementEvent {
    AttachAiControl { car: usize, personality: i32, keep_reset_section: bool, asset_key: u64 },
    ActivateRaceCar { car: usize, driver_slot: usize },
    DeactivateRaceCar { car: usize },
    DetachAiControl { car: usize },
    PlayerTakenOver { player_is_in_control: bool },
    /// `section_speed` is the record's `muNumberOfMedalsToUnlock` byte, which `HandleManagementEvents`
    /// passes on as `AICar::UpdateOutOfRangeData`'s `luSectionSpeed` (BrnAIModule_Events.cpp:1925).
    SetUpOutOfRangeRaceCar { car: usize, position: Vec3, direction: Vec3, section: u16, section_speed: u8 },
    AddCarToMode { car: usize, opponent_index: i32, deviate_from_route: bool, destination_section: u16, progression_rank_ratio: f32 },
    RemoveCarFromMode { car: usize },
}

/// The `HandleGameActions` arms that touch the AI module's state (BrnAIModule_Events.cpp:686-1060). Each
/// variant carries what the console reads from its action record; the host computes the two flags the
/// console derives from record bytes (`STOP_MODE`'s hold test, `SET_PLAYER_CAR_DRIVER`'s control).
/// `REQUEST_ROUTE_INFO` (action 50, a route request into the host's A*) and `UPDATE_ROAD_RAGE_MADNESS`
/// (action 131, `AICar::SetRoadRageMadness`, whose body is not in this port) are not modelled here.
#[derive(Debug, Clone)]
pub enum GameAction {
    /// action 7 `SET_PLAYER_CAR_DRIVER`: only a drive-through changes the player's car. `ai_module_control`
    /// is `meCarControl == E_CAR_CONTROL_AI_MODULE`.
    SetPlayerCarDriver { drive_thru: bool, ai_module_control: bool },
    /// action 14 `ON_PLAYER_TAKEDOWN`.
    PlayerTakedown { victim: usize },
    /// action 23 `PREPARE_FOR_MODE`: `OnModeStart`.
    PrepareForMode(Box<ModeParams>),
    /// action 30 `STOP_MODE_INTRO`: rolling start, or the full-rolling-start race start.
    StopModeIntro,
    /// action 34 `START_PLAYING_MODE`: `OnModeStartRacing(false)`.
    StartPlayingMode,
    /// action 35 `FINISHED_MODE_NOTIFY`: `OnModeFinished`, with the player's result.
    FinishedMode { player_won: bool },
    /// action 39 `STOP_MODE`: `OnModeEnd(!hold)`; `hold_mode_state` is the record's four-byte test.
    StopMode { hold_mode_state: bool },
    /// action 99 `DRIVE_THRU_JUNK_YARD`.
    DriveThruJunkYard { in_junkyard: bool },
    /// action 106 `DRIVE_THRU_JUNK_YARD_ON_GAME_START`.
    JunkYardOnGameStart,
    /// action 113 `RACE_CAR_REACHED_CHECKPOINT`.
    RaceCarReachedCheckpoint { car: usize, checkpoint: i32, next_section: u16 },
    /// action 114 `RACE_CAR_REACHED_FINISH`.
    RaceCarReachedFinish { car: usize },
    /// action 120 `SHUTDOWN`: the player stops and joins the awaited collection.
    Shutdown,
    /// action 122 `AWARD_SEQUENCE_START`.
    AwardSequenceStart,
    /// action 123 `AWARD_SEQUENCE_END`.
    AwardSequenceEnd,
}

/// `GameModeParams`: what `OnModeStart` reads.
#[derive(Debug, Clone, Default)]
pub struct ModeParams {
    pub is_online: bool,
    pub progression_rank_as_ratio: f32,
    /// `GetAStarDistanceFunction`.
    pub astar_distance_function: u8,
    /// `GetCheckpointData(i)->GetBlockSectionIds()` per checkpoint.
    pub block_sections: Vec<Vec<u32>>,
    pub aggressive_car_count: u8,
    pub default_player_route_style: i32,
    pub default_ai_route_style: i32,
    pub ai_speed_selection_method: i32,
    /// Flag 0x04000000 / 0x08000000.
    pub full_rolling_start: bool,
    pub donut_start: bool,
    /// Flag 0x8000: race balancing is on for this mode.
    pub race_balancing: bool,
    pub checkpoint_count: usize,
    pub opponent_count: usize,
}

/// The race balancing manager as the module drives it (`RaceBalancingManager`).
pub trait BalanceEvents {
    fn on_race_start_playing(&mut self);
    fn on_race_end(&mut self);
    fn is_in_race(&self) -> bool;
    fn on_opponent_taken_down(&mut self, opponent: usize);
    fn on_opponent_reached_checkpoint(&mut self, opponent: usize, checkpoint: i32);
    /// `SetupRaceBalancingManager`'s `OnRaceStart`: the host builds the graphs from the opponents'
    /// progression data.
    fn on_race_start(&mut self, params: &ModeParams);
}

/// `AIModule`'s mode state and the 35 cars.
#[derive(Debug, Clone)]
pub struct AiModule {
    pub cars: Vec<CarSlot>,
    pub player_global_index: Option<usize>,
    pub enable_driving_input: bool,
    pub is_in_online_game_mode: bool,
    pub is_in_game_mode: bool,
    pub progression_rank_as_ratio: f32,
    pub num_aggressive_cars: u8,
    pub default_player_route_style: i32,
    pub default_ai_route_style: i32,
    pub speed_selection_method: i32,
    pub full_rolling_start: bool,
    pub donut_start: bool,
    /// `mMasterRoute` (the player's route copied at race start): whether it holds nodes.
    pub master_route_valid: bool,
    /// `mRouteRequestManager`: default A* distance function and the per-checkpoint block sections.
    pub astar_distance_function: u8,
    pub block_sections: Vec<Vec<u32>>,
    pub buzz_by: BuzzBy,
    /// Driver slots: the global car index each drives.
    pub drivers: [Option<usize>; ACTIVE_RACE_CARS],
}

impl Default for AiModule {
    fn default() -> Self {
        Self::new()
    }
}

impl AiModule {
    pub fn new() -> Self {
        Self {
            cars: vec![CarSlot::default(); GLOBAL_RACE_CARS],
            player_global_index: None,
            enable_driving_input: true,
            is_in_online_game_mode: false,
            is_in_game_mode: false,
            progression_rank_as_ratio: 0.0,
            num_aggressive_cars: 3,
            default_player_route_style: style::FREE_ROAM,
            default_ai_route_style: style::FREE_ROAM,
            speed_selection_method: SPEED_SELECTION_FREE_ROAM,
            full_rolling_start: false,
            donut_start: false,
            master_route_valid: false,
            astar_distance_function: 0,
            block_sections: Vec::new(),
            buzz_by: BuzzBy::new(),
            drivers: [None; ACTIVE_RACE_CARS],
        }
    }

    fn car(&mut self, index: usize) -> Result<&mut CarSlot, EventError> {
        self.cars.get_mut(index).ok_or(EventError::BadCar(index))
    }

    /// `HandleManagementEvents`: one event.
    pub fn handle_management_event(&mut self, event: &ManagementEvent) -> Result<(), EventError> {
        match *event {
            ManagementEvent::AttachAiControl { car, personality, keep_reset_section, asset_key } => {
                let slot = self.car(car)?;
                if slot.is_active() {
                    return Err(EventError::AlreadyActive);
                }
                // `AICar::Reset(personality, lbKeepTransform)` (BrnAICar_Update.cpp): the state is cleared, the
                // aggression and speed-match values are the personality's seeds, the position is zeroed unless
                // the transform is kept, and the player flag and the buzz frequency ratio are not touched.
                // The reset-on-track section pair is not modelled in `CarSlot` (it lives with the host's rival).
                let is_player = slot.is_player;
                let buzz_frequency_ratio = slot.buzz_frequency_ratio;
                let position = if keep_reset_section { slot.position } else { Vec3::ZERO };
                *slot = CarSlot {
                    is_player,
                    personality,
                    asset_key,
                    state: CarState::OutOfRange,
                    position,
                    buzz_frequency_ratio,
                    aggression_level: PERSONALITY_BASE_AGGRESSION.get(personality as usize).copied().unwrap_or(0.0),
                    proximity_to_speed_match: 1.0,
                    time_for_speed_match: 1.0,
                    relative_speed_for_match: 0.5,
                    acceleration_rate_for_speed_match: 1.0,
                    ..CarSlot::default()
                };
                self.buzz_by.request_reset_buzz_timers();
            }
            ManagementEvent::ActivateRaceCar { car, driver_slot } => {
                if driver_slot >= ACTIVE_RACE_CARS {
                    return Err(EventError::BadDriverSlot(driver_slot));
                }
                let state = self.car(car)?.state;
                if state != CarState::OutOfRange {
                    return Err(EventError::WrongState(state));
                }
                if self.drivers[driver_slot].is_some() {
                    return Err(EventError::DriverBusy);
                }
                self.drivers[driver_slot] = Some(car);
                let slot = self.car(car)?;
                slot.driver = Some(driver_slot);
                slot.state = CarState::InRange;
            }
            ManagementEvent::DeactivateRaceCar { car } => {
                let slot = self.car(car)?;
                match slot.state {
                    CarState::OutOfRange => return Ok(()),
                    CarState::InRange => {}
                    other => return Err(EventError::WrongState(other)),
                }
                let Some(driver) = slot.driver.take() else { return Err(EventError::DriverBusy) };
                slot.state = CarState::OutOfRange;
                self.drivers[driver] = None;
            }
            ManagementEvent::DetachAiControl { car } => {
                let slot = self.car(car)?;
                if slot.state != CarState::OutOfRange {
                    return Err(EventError::WrongState(slot.state));
                }
                slot.state = CarState::Inactive;
                self.buzz_by.request_reset_buzz_timers();
            }
            ManagementEvent::PlayerTakenOver { player_is_in_control } => {
                let Some(player) = self.player_global_index else { return Ok(()) };
                let driver_active = self.drivers.iter().any(|d| *d == Some(player));
                if !driver_active {
                    return Ok(());
                }
                self.car(player)?.is_driven_by_player = player_is_in_control;
            }
            ManagementEvent::SetUpOutOfRangeRaceCar { car, position, direction, section, section_speed } => {
                if !(position.x.is_finite() && position.y.is_finite() && position.z.is_finite()) {
                    return Err(EventError::BadPosition);
                }
                let slot = self.car(car)?;
                if slot.state != CarState::OutOfRange {
                    return Err(EventError::WrongState(slot.state));
                }
                // `AICar::UpdateOutOfRangeData` (BrnAICar_Update.cpp): position, heading, both section indices,
                // and the buzz frequency ratio, `min(1, speed * 1/130)`.
                let ratio = section_speed as f32 * SECTION_SPEED_TO_BUZZ_RATIO;
                slot.position = position;
                slot.direction = direction;
                slot.best_section = section;
                slot.default_section = section;
                slot.buzz_frequency_ratio = if ratio - 1.0 >= 0.0 { 1.0 } else { ratio };
                self.buzz_by.request_reset_buzz_timers();
            }
            ManagementEvent::AddCarToMode { car, opponent_index, deviate_from_route, destination_section, progression_rank_ratio } => {
                let (default_player, default_ai, speed_selection) = (self.default_player_route_style, self.default_ai_route_style, self.speed_selection_method);
                let (full_rolling_start, donut_start) = (self.full_rolling_start, self.donut_start);
                let slot = self.car(car)?;
                let can_deviate = deviate_from_route && default_ai == style::RACE;
                let route_style = if slot.is_player { default_player } else { default_ai };
                slot.on_mode_start(speed_selection, opponent_index, route_style, can_deviate, false, destination_section, progression_rank_ratio)?;
                if full_rolling_start {
                    slot.set_behaviour(Behaviour::RollingStart);
                }
                if donut_start {
                    slot.set_behaviour(Behaviour::Launch);
                }
            }
            ManagementEvent::RemoveCarFromMode { car } => {
                let slot = self.car(car)?;
                slot.wrong_way_time = 0.0;
                slot.invalidate_route();
                slot.route_style = style::FREE_ROAM;
                slot.destination_section = INVALID_SECTION;
                slot.route_time_stamp += 1;
                slot.speed_selection_method = SPEED_SELECTION_FREE_ROAM;
                slot.set_behaviour(Behaviour::Cruising);
                slot.is_in_game_mode = false;
                slot.use_ai_shortcuts = false;
                slot.wants_alternative_route = false;
                slot.set_aggression(0.0);
            }
        }
        Ok(())
    }

    /// `OnModeStart`: take the mode's parameters.
    pub fn on_mode_start(&mut self, params: &ModeParams, balance: &mut dyn BalanceEvents) {
        self.enable_driving_input = !params.is_online;
        self.is_in_online_game_mode = params.is_online;
        self.is_in_game_mode = true;
        self.progression_rank_as_ratio = params.progression_rank_as_ratio;
        if params.race_balancing {
            balance.on_race_start(params);
        }
        self.astar_distance_function = params.astar_distance_function;
        self.block_sections = params.block_sections.clone();
        self.num_aggressive_cars = params.aggressive_car_count;
        self.default_player_route_style = params.default_player_route_style;
        self.default_ai_route_style = params.default_ai_route_style;
        self.speed_selection_method = params.ai_speed_selection_method;
        self.full_rolling_start = params.full_rolling_start;
        self.donut_start = params.donut_start;
        self.master_route_valid = false;
        self.buzz_by.set_in_game_mode(true);
    }

    /// `OnRollingStart`: every car in the mode rolls.
    pub fn on_rolling_start(&mut self) {
        for car in self.cars.iter_mut().filter(|c| c.is_in_game_mode) {
            car.set_behaviour(Behaviour::RollingStart);
        }
    }

    /// `OnModeStartRacing`: the race clock starts; active cars in the mode cruise.
    pub fn on_mode_start_racing(&mut self, skip_player_car: bool, balance: &mut dyn BalanceEvents) {
        balance.on_race_start_playing();
        for car in self.cars.iter_mut() {
            if skip_player_car && car.is_player {
                continue;
            }
            if car.is_active() && car.is_in_game_mode {
                car.on_mode_start_racing();
            }
        }
        if !self.is_in_online_game_mode {
            // the player's route becomes the master route
            self.master_route_valid = self.player_global_index.and_then(|p| self.cars.get(p)).is_some_and(|c| c.route_valid);
        }
        self.full_rolling_start = false;
        self.donut_start = false;
    }

    /// `OnModeFinished`: active cars drop their routes; the player takes its post-race behaviour
    /// and goes to free roam.
    pub fn on_mode_finished(&mut self, player_won: bool) {
        for car in self.cars.iter_mut().filter(|c| c.is_active()) {
            car.wrong_way_time = 0.0;
            car.invalidate_route();
            if !car.is_player {
                continue;
            }
            car.set_behaviour(if player_won { Behaviour::PostRace } else { Behaviour::Finished });
            car.wrong_way_time = 0.0;
            car.invalidate_route();
            car.route_style = style::FREE_ROAM;
            car.speed_selection_method = SPEED_SELECTION_FREE_ROAM;
            car.route_time_stamp += 1;
        }
    }

    /// `OnRaceCarReachedFinish`: a rival that finished stops racing: it avoids the player while the
    /// player is still racing, else drives straight on.
    pub fn on_race_car_reached_finish(&mut self, car: usize) {
        let player_racing = self.player_global_index.and_then(|p| self.cars.get(p)).is_some_and(|p| p.route_style == style::RACE);
        let Some(slot) = self.cars.get_mut(car) else { return };
        slot.wrong_way_time = 0.0;
        slot.invalidate_route();
        if slot.is_player {
            return;
        }
        if slot.route_style == style::RACE {
            slot.wrong_way_time = 0.0;
            slot.invalidate_route();
            slot.route_time_stamp += 1;
            slot.route_style = if player_racing { style::AVOID_PLAYER } else { style::ALWAYS_STRAIGHT };
        }
        slot.speed_selection_method = SPEED_SELECTION_FREE_ROAM;
    }

    /// `OnModeEnd`.
    pub fn on_mode_end(&mut self, restore_driving_input: bool, balance: &mut dyn BalanceEvents) {
        self.astar_distance_function = 0;
        if restore_driving_input {
            self.enable_driving_input = true;
            self.is_in_online_game_mode = false;
        }
        self.num_aggressive_cars = 3;
        for car in self.cars.iter_mut().filter(|c| c.is_in_game_mode) {
            car.wrong_way_time = 0.0;
            car.destination_section = INVALID_SECTION;
            car.invalidate_route();
            car.route_style = style::FREE_ROAM;
            car.speed_selection_method = SPEED_SELECTION_FREE_ROAM;
            car.route_time_stamp += 1;
            car.set_behaviour(Behaviour::Cruising);
            car.is_in_game_mode = false;
            car.use_ai_shortcuts = false;
            car.wants_alternative_route = false;
            car.set_aggression(0.0);
        }
        self.speed_selection_method = SPEED_SELECTION_FREE_ROAM;
        balance.on_race_end();
        self.block_sections.clear();
        self.master_route_valid = false;
        self.buzz_by.set_in_game_mode(false);
        self.is_in_game_mode = false;
    }

    /// `OnPlayerTakedown`: a taken-down rival's balancing route counts the takedown.
    pub fn on_player_takedown(&mut self, victim: usize, balance: &mut dyn BalanceEvents) {
        let Some(car) = self.cars.get(victim) else { return };
        if car.opponent_index == -1 || car.is_player || !balance.is_in_race() {
            return;
        }
        balance.on_opponent_taken_down(car.opponent_index as usize);
    }

    /// `OnRaceCarReachedCheckpoint`: the car routes to the next checkpoint; an opponent tells the
    /// rubber band.
    pub fn on_race_car_reached_checkpoint(&mut self, car: usize, checkpoint: i32, next_section: u16, balance: &mut dyn BalanceEvents) {
        let Some(slot) = self.cars.get_mut(car) else { return };
        slot.on_reached_checkpoint(checkpoint, next_section);
        if slot.is_opponent() {
            balance.on_opponent_reached_checkpoint(slot.opponent_index as usize, checkpoint);
        }
    }

    /// `HandleGameActions`' per-action arms for the state this module owns (BrnAIModule_Events.cpp:686-1060).
    /// Actions the console ignores (its jump table's default, 109 of 125 slots) are no-ops here too.
    pub fn handle_game_action(&mut self, action: GameAction, balance: &mut dyn BalanceEvents) {
        match action {
            GameAction::SetPlayerCarDriver { drive_thru, ai_module_control } => {
                // `if (!lpSetDriver->mbIsDriveThru) break;`
                if !drive_thru {
                    return;
                }
                let Some(player) = self.player_global_index else { return };
                let (in_game, default_player_style) = (self.is_in_game_mode, self.default_player_route_style);
                let Some(car) = self.cars.get_mut(player) else { return };
                car.behaviour_timer = 0.0;
                let style = if ai_module_control {
                    car.previous_behaviour = car.behaviour;
                    car.route_time_stamp += 1;
                    car.behaviour = Behaviour::DriveThru;
                    style::ALWAYS_STRAIGHT
                } else {
                    car.previous_behaviour = car.behaviour;
                    car.behaviour = Behaviour::Cruising;
                    // no mode running: the console leaves the rest alone
                    if !in_game {
                        return;
                    }
                    car.wrong_way_time = 0.0;
                    car.invalidate_route();
                    car.route_time_stamp += 1;
                    default_player_style
                };
                car.wrong_way_time = 0.0;
                car.route_style = style;
                car.invalidate_route();
            }
            GameAction::PlayerTakedown { victim } => self.on_player_takedown(victim, balance),
            GameAction::PrepareForMode(params) => self.on_mode_start(&params, balance),
            GameAction::StopModeIntro => {
                if !self.donut_start {
                    if self.full_rolling_start {
                        self.on_mode_start_racing(true, balance);
                    } else {
                        self.on_rolling_start();
                    }
                }
            }
            GameAction::StartPlayingMode => self.on_mode_start_racing(false, balance),
            GameAction::FinishedMode { player_won } => self.on_mode_finished(player_won),
            GameAction::StopMode { hold_mode_state } => self.on_mode_end(!hold_mode_state, balance),
            GameAction::DriveThruJunkYard { in_junkyard } => {
                self.buzz_by.set_in_junkyard(in_junkyard);
                self.buzz_by.clear_cars_awaiting_collection();
            }
            GameAction::JunkYardOnGameStart => {
                self.buzz_by.clear_cars_awaiting_collection();
                self.buzz_by.set_in_junkyard(true);
            }
            GameAction::RaceCarReachedCheckpoint { car, checkpoint, next_section } => {
                self.on_race_car_reached_checkpoint(car, checkpoint, next_section, balance)
            }
            GameAction::RaceCarReachedFinish { car } => self.on_race_car_reached_finish(car),
            GameAction::Shutdown => {
                let Some(player) = self.player_global_index else { return };
                if let Some(car) = self.cars.get_mut(player) {
                    car.set_behaviour(Behaviour::StartLine);
                }
                self.buzz_by.add_car_awaiting_collection();
            }
            GameAction::AwardSequenceStart => {
                let Some(player) = self.player_global_index else { return };
                if let Some(car) = self.cars.get_mut(player) {
                    car.set_behaviour(Behaviour::StartLine);
                }
            }
            GameAction::AwardSequenceEnd => {
                let Some(player) = self.player_global_index else { return };
                if let Some(car) = self.cars.get_mut(player) {
                    car.set_behaviour(Behaviour::Cruising);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Default)]
    struct Recorder {
        in_race: bool,
        started: bool,
        ended: bool,
        takedowns: Vec<usize>,
        checkpoints: Vec<(usize, i32)>,
        race_start: bool,
    }
    impl BalanceEvents for Recorder {
        fn on_race_start_playing(&mut self) {
            self.started = true;
            self.in_race = true;
        }
        fn on_race_end(&mut self) {
            self.ended = true;
            self.in_race = false;
        }
        fn is_in_race(&self) -> bool {
            self.in_race
        }
        fn on_opponent_taken_down(&mut self, opponent: usize) {
            self.takedowns.push(opponent);
        }
        fn on_opponent_reached_checkpoint(&mut self, opponent: usize, checkpoint: i32) {
            self.checkpoints.push((opponent, checkpoint));
        }
        fn on_race_start(&mut self, _: &ModeParams) {
            self.race_start = true;
        }
    }

    fn race_params() -> ModeParams {
        ModeParams { race_balancing: true, default_ai_route_style: style::RACE, default_player_route_style: style::RACE, ai_speed_selection_method: 1, aggressive_car_count: 2, astar_distance_function: 2, block_sections: vec![vec![5, 6], vec![]], checkpoint_count: 2, opponent_count: 3, ..Default::default() }
    }

    fn attach_and_activate(m: &mut AiModule, car: usize, driver: usize) {
        m.handle_management_event(&ManagementEvent::AttachAiControl { car, personality: 0, keep_reset_section: false, asset_key: 7 }).unwrap();
        m.handle_management_event(&ManagementEvent::ActivateRaceCar { car, driver_slot: driver }).unwrap();
    }

    #[test]
    fn a_car_walks_inactive_out_of_range_in_range_and_back() {
        let mut m = AiModule::new();
        assert_eq!(m.cars[3].state, CarState::Inactive);
        m.handle_management_event(&ManagementEvent::AttachAiControl { car: 3, personality: 1, keep_reset_section: false, asset_key: 99 }).unwrap();
        assert_eq!(m.cars[3].state, CarState::OutOfRange);
        assert_eq!((m.cars[3].personality, m.cars[3].asset_key), (1, 99));
        m.handle_management_event(&ManagementEvent::ActivateRaceCar { car: 3, driver_slot: 2 }).unwrap();
        assert_eq!((m.cars[3].state, m.cars[3].driver, m.drivers[2]), (CarState::InRange, Some(2), Some(3)));
        // the driver slot is taken; the car cannot be attached again while active
        assert_eq!(m.handle_management_event(&ManagementEvent::ActivateRaceCar { car: 4, driver_slot: 2 }), Err(EventError::WrongState(CarState::Inactive)));
        assert_eq!(m.handle_management_event(&ManagementEvent::AttachAiControl { car: 3, personality: 0, keep_reset_section: false, asset_key: 0 }), Err(EventError::AlreadyActive));
        m.handle_management_event(&ManagementEvent::DeactivateRaceCar { car: 3 }).unwrap();
        assert_eq!((m.cars[3].state, m.cars[3].driver, m.drivers[2]), (CarState::OutOfRange, None, None));
        // deactivating an out-of-range car is a no-op (a warning in retail)
        m.handle_management_event(&ManagementEvent::DeactivateRaceCar { car: 3 }).unwrap();
        m.handle_management_event(&ManagementEvent::DetachAiControl { car: 3 }).unwrap();
        assert_eq!(m.cars[3].state, CarState::Inactive);
        assert_eq!(m.handle_management_event(&ManagementEvent::DetachAiControl { car: 3 }), Err(EventError::WrongState(CarState::Inactive)));
        assert_eq!(m.handle_management_event(&ManagementEvent::AttachAiControl { car: 99, personality: 0, keep_reset_section: false, asset_key: 0 }), Err(EventError::BadCar(99)));
        assert_eq!(m.handle_management_event(&ManagementEvent::ActivateRaceCar { car: 3, driver_slot: 9 }), Err(EventError::BadDriverSlot(9)));
    }

    #[test]
    fn mode_start_takes_the_params_and_adding_cars_applies_the_styles() {
        let mut m = AiModule::new();
        let mut b = Recorder::default();
        m.on_mode_start(&race_params(), &mut b);
        assert!(b.race_start && m.is_in_game_mode && m.enable_driving_input);
        assert_eq!((m.astar_distance_function, m.num_aggressive_cars, m.speed_selection_method), (2, 2, 1));
        assert_eq!(m.block_sections, vec![vec![5, 6], vec![]]);
        m.player_global_index = Some(0);
        m.cars[0].is_player = true;
        attach_and_activate(&mut m, 0, 0);
        attach_and_activate(&mut m, 4, 1);
        let add = |car, opp| ManagementEvent::AddCarToMode { car, opponent_index: opp, deviate_from_route: true, destination_section: 321, progression_rank_ratio: 0.5 };
        m.handle_management_event(&add(0, 0)).unwrap();
        m.handle_management_event(&add(4, 1)).unwrap();
        let rival = &m.cars[4];
        assert!(rival.is_in_game_mode && rival.is_opponent());
        assert_eq!((rival.route_style, rival.destination_section, rival.behaviour), (style::RACE, 321, Behaviour::StartLine));
        assert!(rival.wants_alternative_route, "an AI race car may deviate");
        assert!(rival.has_block_checkpoints && rival.force_standard_route);
        // rank 0.5: aggression lerps 0.1 .. 0.6, speed matching 0.7
        assert!((rival.aggression_level - 0.35).abs() < 1e-6);
        assert_eq!((rival.proximity_to_speed_match, rival.relative_speed_for_match), (0.7, 0.7));
        // the player is not an opponent
        assert!(!m.cars[0].is_opponent());
        // bad arguments are refused
        let bad = ManagementEvent::AddCarToMode { car: 4, opponent_index: 9, deviate_from_route: false, destination_section: 0, progression_rank_ratio: 0.5 };
        assert_eq!(m.handle_management_event(&bad), Err(EventError::BadOpponentIndex(9)));
        // road rage cars take no aggression levels
        let mut rr = AiModule::new();
        rr.default_ai_route_style = style::ROAD_RAGE;
        attach_and_activate(&mut rr, 2, 0);
        rr.handle_management_event(&add(2, 0)).unwrap();
        assert_eq!(rr.cars[2].aggression_level, 0.0);
        let mut mm = AiModule::new();
        mm.default_ai_route_style = style::MARKED_MAN;
        attach_and_activate(&mut mm, 2, 0);
        mm.handle_management_event(&add(2, 0)).unwrap();
        assert!((mm.cars[2].aggression_level - 0.6).abs() < 1e-6);
        assert_eq!(mm.cars[2].time_for_speed_match, 1.0);
    }

    #[test]
    fn rolling_donut_starts_and_the_race_clock() {
        let mut m = AiModule::new();
        let mut b = Recorder::default();
        let mut params = race_params();
        params.full_rolling_start = true;
        m.on_mode_start(&params, &mut b);
        attach_and_activate(&mut m, 5, 0);
        m.handle_management_event(&ManagementEvent::AddCarToMode { car: 5, opponent_index: 0, deviate_from_route: false, destination_section: 1, progression_rank_ratio: 0.0 }).unwrap();
        assert_eq!(m.cars[5].behaviour, Behaviour::RollingStart);
        let mut d = AiModule::new();
        let mut dp = race_params();
        dp.donut_start = true;
        d.on_mode_start(&dp, &mut b);
        attach_and_activate(&mut d, 5, 0);
        d.handle_management_event(&ManagementEvent::AddCarToMode { car: 5, opponent_index: 0, deviate_from_route: false, destination_section: 1, progression_rank_ratio: 0.0 }).unwrap();
        assert_eq!(d.cars[5].behaviour, Behaviour::Launch);
        // OnRollingStart puts every in-mode car in rolling start
        m.cars[5].behaviour = Behaviour::StartLine;
        m.on_rolling_start();
        assert_eq!(m.cars[5].behaviour, Behaviour::RollingStart);
        // the countdown ends: balancing starts, cars cruise, the start flags clear
        m.cars[5].route_valid = true;
        m.on_mode_start_racing(false, &mut b);
        assert!(b.started);
        assert_eq!(m.cars[5].behaviour, Behaviour::Cruising);
        assert!(!m.cars[5].force_standard_route);
        assert!(!m.full_rolling_start && !m.donut_start);
    }

    #[test]
    fn checkpoints_reroute_and_tell_the_rubber_band_only_for_opponents() {
        let mut m = AiModule::new();
        let mut b = Recorder::default();
        m.on_mode_start(&race_params(), &mut b);
        m.player_global_index = Some(0);
        m.cars[0].is_player = true;
        for (car, slot) in [(0usize, 0usize), (4, 1)] {
            attach_and_activate(&mut m, car, slot);
            m.handle_management_event(&ManagementEvent::AddCarToMode { car, opponent_index: slot as i32, deviate_from_route: false, destination_section: 10, progression_rank_ratio: 0.2 }).unwrap();
        }
        m.cars[4].route_valid = true;
        m.cars[4].distance_to_checkpoint = 12.0;
        m.on_race_car_reached_checkpoint(4, 2, 777, &mut b);
        let r = &m.cars[4];
        assert!(!r.route_valid && r.distance_to_checkpoint == f32::MAX);
        assert_eq!((r.destination_section, r.current_checkpoint), (777, 3));
        assert_eq!(b.checkpoints, vec![(1, 2)]);
        m.on_race_car_reached_checkpoint(0, 0, 5, &mut b);
        assert_eq!(b.checkpoints.len(), 1, "the player is not an opponent");
        // takedowns count only for opponents while the race is on
        b.in_race = true;
        m.on_player_takedown(4, &mut b);
        m.on_player_takedown(0, &mut b);
        m.on_player_takedown(20, &mut b);
        assert_eq!(b.takedowns, vec![1]);
        b.in_race = false;
        m.on_player_takedown(4, &mut b);
        assert_eq!(b.takedowns, vec![1]);
    }

    #[test]
    fn finishing_ends_a_race_for_the_car_and_the_mode() {
        let mut m = AiModule::new();
        let mut b = Recorder::default();
        m.on_mode_start(&race_params(), &mut b);
        m.player_global_index = Some(0);
        m.cars[0].is_player = true;
        for (car, slot) in [(0usize, 0usize), (4, 1), (5, 2)] {
            attach_and_activate(&mut m, car, slot);
            m.handle_management_event(&ManagementEvent::AddCarToMode { car, opponent_index: slot as i32, deviate_from_route: false, destination_section: 10, progression_rank_ratio: 0.2 }).unwrap();
            m.cars[car].route_valid = true;
        }
        // a rival finishes while the player is still racing: it avoids the player
        m.on_race_car_reached_finish(4);
        assert_eq!(m.cars[4].route_style, style::AVOID_PLAYER);
        assert_eq!(m.cars[4].speed_selection_method, SPEED_SELECTION_FREE_ROAM);
        assert!(!m.cars[4].route_valid);
        // the player finishing changes nothing about its style, but invalidates its route
        m.on_race_car_reached_finish(0);
        assert_eq!(m.cars[0].route_style, style::RACE);
        // once the player is no longer racing, a rival that finishes drives straight on
        m.cars[0].route_style = style::FREE_ROAM;
        m.on_race_car_reached_finish(5);
        assert_eq!(m.cars[5].route_style, style::ALWAYS_STRAIGHT);
        // the mode finishes: the player gets its post-race behaviour
        m.on_mode_finished(true);
        assert_eq!(m.cars[0].behaviour, Behaviour::PostRace);
        m.on_mode_finished(false);
        assert_eq!(m.cars[0].behaviour, Behaviour::Finished);
        // and ending the mode resets every car in it
        m.on_mode_end(true, &mut b);
        assert!(b.ended && !m.is_in_game_mode);
        for c in [0usize, 4, 5] {
            let car = &m.cars[c];
            assert!(!car.is_in_game_mode && car.route_style == style::FREE_ROAM && car.aggression_level == 0.0);
            assert_eq!((car.behaviour, car.destination_section), (Behaviour::Cruising, INVALID_SECTION));
        }
        assert!(m.block_sections.is_empty() && m.num_aggressive_cars == 3 && m.enable_driving_input);
    }

    #[test]
    fn removing_a_car_from_the_mode_puts_it_back_to_free_roam_and_set_up_checks_state() {
        let mut m = AiModule::new();
        let mut b = Recorder::default();
        m.on_mode_start(&race_params(), &mut b);
        attach_and_activate(&mut m, 6, 0);
        m.handle_management_event(&ManagementEvent::AddCarToMode { car: 6, opponent_index: 3, deviate_from_route: false, destination_section: 4, progression_rank_ratio: 1.0 }).unwrap();
        m.handle_management_event(&ManagementEvent::RemoveCarFromMode { car: 6 }).unwrap();
        let c = &m.cars[6];
        assert!(!c.is_in_game_mode && c.route_style == style::FREE_ROAM && c.behaviour == Behaviour::Cruising && c.aggression_level == 0.0);
        // set-up needs an out-of-range car and a finite position
        let mut o = AiModule::new();
        o.handle_management_event(&ManagementEvent::AttachAiControl { car: 1, personality: 0, keep_reset_section: false, asset_key: 0 }).unwrap();
        let ok = ManagementEvent::SetUpOutOfRangeRaceCar { car: 1, position: Vec3::new(1.0, 2.0, 3.0), direction: Vec3::X, section: 42, section_speed: 65 };
        o.handle_management_event(&ok).unwrap();
        assert_eq!((o.cars[1].best_section, o.cars[1].default_section, o.cars[1].position), (42, 42, Vec3::new(1.0, 2.0, 3.0)));
        // 65 * 1/130 = 0.5 of the buzz frequency range; 200 saturates at 1
        assert!((o.cars[1].buzz_frequency_ratio - 0.5).abs() < 1e-6);
        o.handle_management_event(&ManagementEvent::SetUpOutOfRangeRaceCar { car: 1, position: Vec3::ZERO, direction: Vec3::X, section: 42, section_speed: 200 }).unwrap();
        assert_eq!(o.cars[1].buzz_frequency_ratio, 1.0);
        let nan = ManagementEvent::SetUpOutOfRangeRaceCar { car: 1, position: Vec3::new(f32::NAN, 0.0, 0.0), direction: Vec3::X, section: 1, section_speed: 0 };
        assert_eq!(o.handle_management_event(&nan), Err(EventError::BadPosition));
        assert_eq!(o.handle_management_event(&ManagementEvent::SetUpOutOfRangeRaceCar { car: 2, position: Vec3::ZERO, direction: Vec3::X, section: 1, section_speed: 0 }), Err(EventError::WrongState(CarState::Inactive)));
    }

    #[test]
    fn attaching_seeds_the_personality_and_keeps_the_buzz_ratio_and_the_position_only_on_request() {
        let mut m = AiModule::new();
        m.handle_management_event(&ManagementEvent::AttachAiControl { car: 1, personality: 1, keep_reset_section: false, asset_key: 0 }).unwrap();
        // the personality's base aggression and the speed-match seeds of `AICar::Reset`
        let c = &m.cars[1];
        assert_eq!(c.aggression_level, 0.5);
        assert_eq!((c.proximity_to_speed_match, c.time_for_speed_match, c.relative_speed_for_match, c.acceleration_rate_for_speed_match), (1.0, 1.0, 0.5, 1.0));
        m.handle_management_event(&ManagementEvent::SetUpOutOfRangeRaceCar { car: 1, position: Vec3::new(4.0, 0.0, 9.0), direction: Vec3::Z, section: 3, section_speed: 130 }).unwrap();
        m.handle_management_event(&ManagementEvent::DetachAiControl { car: 1 }).unwrap();
        // a re-attach without keeping the transform zeroes the position but keeps the buzz ratio
        m.handle_management_event(&ManagementEvent::AttachAiControl { car: 1, personality: 0, keep_reset_section: false, asset_key: 0 }).unwrap();
        assert_eq!(m.cars[1].position, Vec3::ZERO);
        assert!((m.cars[1].buzz_frequency_ratio - 1.0).abs() < 1e-6, "130 * 1/130 is 1 to within f32 rounding");
        assert_eq!(m.cars[1].aggression_level, 0.0);
        m.handle_management_event(&ManagementEvent::SetUpOutOfRangeRaceCar { car: 1, position: Vec3::new(4.0, 0.0, 9.0), direction: Vec3::Z, section: 3, section_speed: 0 }).unwrap();
        m.handle_management_event(&ManagementEvent::DetachAiControl { car: 1 }).unwrap();
        m.handle_management_event(&ManagementEvent::AttachAiControl { car: 1, personality: 0, keep_reset_section: true, asset_key: 0 }).unwrap();
        assert_eq!(m.cars[1].position, Vec3::new(4.0, 0.0, 9.0));
    }

    #[test]
    fn the_drive_through_and_junkyard_actions_change_the_player_car_and_the_buzz_state() {
        let mut m = AiModule::new();
        let mut b = Recorder::default();
        m.player_global_index = Some(0);
        m.cars[0].is_player = true;
        m.cars[0].behaviour = Behaviour::Cruising;
        m.cars[0].route_time_stamp = 5;
        // a drive-through with the AI module in control: the player drives through, straight on
        m.handle_game_action(GameAction::SetPlayerCarDriver { drive_thru: true, ai_module_control: true }, &mut b);
        assert_eq!((m.cars[0].behaviour, m.cars[0].previous_behaviour, m.cars[0].route_style, m.cars[0].route_time_stamp), (Behaviour::DriveThru, Behaviour::Cruising, style::ALWAYS_STRAIGHT, 6));
        // not a drive-through: nothing happens
        m.handle_game_action(GameAction::SetPlayerCarDriver { drive_thru: false, ai_module_control: false }, &mut b);
        assert_eq!(m.cars[0].behaviour, Behaviour::DriveThru);
        // outside a mode a player's own drive-through only cruises
        m.handle_game_action(GameAction::SetPlayerCarDriver { drive_thru: true, ai_module_control: false }, &mut b);
        assert_eq!(m.cars[0].behaviour, Behaviour::Cruising);
        m.handle_game_action(GameAction::Shutdown, &mut b);
        assert_eq!(m.cars[0].behaviour, Behaviour::StartLine);
        assert_eq!(m.buzz_by.cars_awaiting_collection(), 1);
        m.handle_game_action(GameAction::DriveThruJunkYard { in_junkyard: true }, &mut b);
        assert!(m.buzz_by.in_junkyard());
        assert_eq!(m.buzz_by.cars_awaiting_collection(), 0);
        m.handle_game_action(GameAction::AwardSequenceEnd, &mut b);
        assert_eq!(m.cars[0].behaviour, Behaviour::Cruising);
    }

    #[test]
    fn the_start_and_stop_actions_run_the_mode_transitions() {
        let mut m = AiModule::new();
        let mut b = Recorder::default();
        m.handle_game_action(GameAction::PrepareForMode(Box::new(race_params())), &mut b);
        assert!(b.race_start && m.is_in_game_mode);
        m.handle_game_action(GameAction::StopModeIntro, &mut b);
        assert!(m.enable_driving_input);
        m.handle_game_action(GameAction::StartPlayingMode, &mut b);
        assert!(b.started);
        m.handle_game_action(GameAction::StopMode { hold_mode_state: false }, &mut b);
        assert!(b.ended && !m.is_in_game_mode);
    }

    #[test]
    fn the_player_taking_over_only_matters_with_an_active_driver() {
        let mut m = AiModule::new();
        m.player_global_index = Some(0);
        m.cars[0].is_player = true;
        m.handle_management_event(&ManagementEvent::PlayerTakenOver { player_is_in_control: true }).unwrap();
        assert!(!m.cars[0].is_driven_by_player, "no AI driver on the player's car yet");
        attach_and_activate(&mut m, 0, 0);
        m.handle_management_event(&ManagementEvent::PlayerTakenOver { player_is_in_control: true }).unwrap();
        assert!(m.cars[0].is_driven_by_player);
    }
}
