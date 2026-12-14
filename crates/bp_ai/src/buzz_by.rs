//! Buzz-by (`BrnAIBuzzBy.cpp`): in free roam an AI car is teleported ahead of or behind the player
//! so it passes close by.
//!
//! `BuzzBy::Update` decides when (the player must be buzzable and an active car's buzz timer has
//! run out), `ChooseAheadOrBehind` picks the reset request (behind the player, or on-coming /
//! from a side turning ahead), `BuzzOccured` reports a pass. The request is resolved by the
//! player-relative placement strategies (`placement`) and `AvoidObstacles` (`reset`).
//!
//! Host differences: the random source is the caller's (retail's `CgsNumeric::Random` is not
//! reproduced bit for bit); cars are described by [`BuzzCar`].
use crate::placement::ResetType;
use glam::Vec3;

const FASTER_THAN_PLAYER: f32 = 25.0 * 0.44704;
const ON_COMING_RESET_SPEED: f32 = 80.0 * 0.44704;
const MIN_SPEED_FOR_BUZZING: f32 = 7.5 * 0.44704;
const START_BEHIND_PROBABILITY: f32 = 0.5;
const SIDE_TURNING_PROBABILITY: f32 = 0.8;
const BEHIND_DISTANCE: f32 = -60.0;
const AHEAD_DISTANCE: f32 = 200.0;
const MAX_CARS_AWAITING_COLLECTION: i32 = 3;
const BUZZ_FREQUENCY_MIN: f32 = 10.0;
const BUZZ_FREQUENCY_MAX: f32 = 180.0;
const NEARBY_BUZZ_CAR_DISTANCE_SQUARED: f32 = 40_000.0;
const CAN_BUZZ_MIN_DISTANCE: f32 = 200.0;
const BUZZ_OCCURRED_MAX_DISTANCE: f32 = 30.0;
const BUZZ_OCCURRED_PROJECTION: f32 = -0.7;

/// The seven no-buzz zones (`unk_8300DB30` / `unk_820C4334`): centre and radius.
const NO_BUZZ_ZONES: [(Vec3, f32); 7] = [
    (Vec3::new(-2430.8, 60.0, 1906.6), 230.0),
    (Vec3::new(-2604.8, 82.0, 1900.6), 210.0),
    (Vec3::new(-2229.8, 19.5, 625.4), 260.0),
    (Vec3::new(-2205.8, 19.5, 808.4), 240.0),
    (Vec3::new(-1981.8, 96.5, 698.4), 35.0),
    (Vec3::new(-1059.7, 105.2, -1509.3), 185.0),
    (Vec3::new(-1054.7, 105.2, -1270.3), 175.0),
];

/// `BuzzBy::IsPositionInNoBuzzZone`.
pub fn in_no_buzz_zone(position: Vec3) -> bool {
    NO_BUZZ_ZONES.iter().any(|&(centre, radius)| (position - centre).length_squared() < radius * radius)
}

/// `AIModule::UpdateOneProximityIndex`'s closest-car search (`mpClosestCar`, BrnAIModule_Drive.cpp:503-524),
/// the car `BuzzBy::Update` is handed as `lpBuzzCar` (BrnAIModule_ResetPump.cpp:439): the active car
/// (in or out of range) with the smallest `mfBuzzDistanceToPlayer` that is not the player. The compare is
/// strict against FLT_MAX, so a car at FLT_MAX is never chosen, and the first car in index order wins a tie.
pub fn closest_car(cars: &[BuzzCar]) -> Option<usize> {
    let mut best = f32::MAX;
    let mut found = None;
    for (i, car) in cars.iter().enumerate() {
        if car.active && !car.is_player && car.distance_to_player < best {
            best = car.distance_to_player;
            found = Some(i);
        }
    }
    found
}

/// What buzz-by reads of an AI car.
#[derive(Debug, Clone, Copy)]
pub struct BuzzCar {
    /// `E_AI_CAR_STATE_IN_RANGE` or `OUT_OF_RANGE`.
    pub active: bool,
    pub is_player: bool,
    pub position: Vec3,
    /// `mfBuzzDistanceToPlayer`.
    pub distance_to_player: f32,
    /// `GetBuzzFrequencyRatio`, 0..1.
    pub frequency_ratio: f32,
}

/// The player's `AICar` facts `IsPlayerBuzzable` and `BuzzOccured` read.
#[derive(Debug, Clone, Copy)]
pub struct BuzzPlayer {
    pub position: Vec3,
    pub direction: Vec3,
    pub speed: f32,
    pub in_shortcut: bool,
    pub crashing: bool,
    pub driven_by_player: bool,
}

/// A reset request `StartABuzzBy` / `MaintainAheadOrBehind` pushes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BuzzRequest {
    pub car: usize,
    pub kind: ResetType,
    pub speed: f32,
    pub distance: f32,
}

/// `BrnAI::BuzzBy`.
#[derive(Debug, Clone)]
pub struct BuzzBy {
    time_in_free_roam: f32,
    in_game_mode: bool,
    in_junkyard: bool,
    reset_buzz_timers: bool,
    active: Vec<usize>,
    buzz_times: Vec<f32>,
    cars_awaiting_collection: i32,
}

fn frequency(car: &BuzzCar) -> f32 {
    BUZZ_FREQUENCY_MIN + (BUZZ_FREQUENCY_MAX - BUZZ_FREQUENCY_MIN) * car.frequency_ratio
}

impl Default for BuzzBy {
    fn default() -> Self {
        Self::new()
    }
}

impl BuzzBy {
    /// `Prepare` (BrnAIBuzzBy.cpp:`mbResetBuzzTimers = true`). `Default` is the same state, so a host
    /// struct that derives `Default` still starts with the active list to be rebuilt.
    pub fn new() -> Self {
        Self {
            time_in_free_roam: 0.0,
            in_game_mode: false,
            in_junkyard: false,
            reset_buzz_timers: true,
            active: Vec::new(),
            buzz_times: Vec::new(),
            cars_awaiting_collection: 0,
        }
    }
    pub fn set_in_game_mode(&mut self, on: bool) {
        self.in_game_mode = on;
    }
    pub fn set_in_junkyard(&mut self, on: bool) {
        self.in_junkyard = on;
    }
    pub fn add_car_awaiting_collection(&mut self) {
        self.cars_awaiting_collection += 1;
    }
    pub fn clear_cars_awaiting_collection(&mut self) {
        self.cars_awaiting_collection = 0;
    }
    pub fn request_reset_buzz_timers(&mut self) {
        self.reset_buzz_timers = true;
    }
    pub fn cars_awaiting_collection(&self) -> i32 {
        self.cars_awaiting_collection
    }
    pub fn in_junkyard(&self) -> bool {
        self.in_junkyard
    }

    /// `ChooseAheadOrBehind`: half the time a car comes from behind the player at `player speed +
    /// 25 mph`; otherwise it is placed 200 m ahead, from a side turning four times in five and
    /// on-coming otherwise. `roll` supplies two uniform draws in [0, 1).
    pub fn choose_ahead_or_behind(car: usize, player_speed: f32, roll: &mut dyn FnMut() -> f32) -> BuzzRequest {
        if roll() <= START_BEHIND_PROBABILITY {
            BuzzRequest { car, kind: ResetType::BehindPlayerRoadRage, speed: FASTER_THAN_PLAYER + player_speed, distance: BEHIND_DISTANCE }
        } else {
            let kind = if roll() >= SIDE_TURNING_PROBABILITY { ResetType::AheadPlayerOnComing } else { ResetType::FromTurningsRoadRage };
            BuzzRequest { car, kind, speed: ON_COMING_RESET_SPEED, distance: AHEAD_DISTANCE }
        }
    }

    /// `MaintainAheadOrBehind`: the request that keeps a given car ahead of or behind the player,
    /// by where it already is relative to the player's heading.
    pub fn maintain_ahead_or_behind(car: usize, position: Vec3, direction: Vec3, player_position: Vec3, player_velocity: Vec3, player_direction: Vec3) -> BuzzRequest {
        let relative = position - player_position;
        let relative_direction = if relative.abs().max_element() > 1.192_092_9e-7 { relative.normalize() } else { relative };
        if relative_direction.dot(player_direction) > 0.0 {
            let kind = if direction.dot(player_direction) > 0.0 { ResetType::FromTurningsRoadRage } else { ResetType::AheadPlayerOnComing };
            BuzzRequest { car, kind, speed: ON_COMING_RESET_SPEED, distance: AHEAD_DISTANCE }
        } else {
            BuzzRequest { car, kind: ResetType::BehindPlayerRoadRage, speed: player_velocity.length() + FASTER_THAN_PLAYER, distance: BEHIND_DISTANCE }
        }
    }

    /// `IsPlayerBuzzable`.
    fn player_buzzable(&self, player: &BuzzPlayer, cars: &[BuzzCar]) -> bool {
        if player.in_shortcut || player.crashing || player.speed < MIN_SPEED_FOR_BUZZING || !player.driven_by_player {
            return false;
        }
        if self.cars_awaiting_collection >= MAX_CARS_AWAITING_COLLECTION || in_no_buzz_zone(player.position) {
            return false;
        }
        let nearby = self.active.iter().filter_map(|&i| cars.get(i)).filter(|c| c.active && !c.is_player && NEARBY_BUZZ_CAR_DISTANCE_SQUARED > (player.position - c.position).length_squared()).count();
        nearby < 1
    }

    /// `BuzzOccured`: the car is within 30 m and is now ahead of the player (it has passed it).
    pub fn buzz_occured(player: &BuzzPlayer, car: Option<&BuzzCar>) -> bool {
        let Some(car) = car else { return false };
        if car.distance_to_player > BUZZ_OCCURRED_MAX_DISTANCE {
            return false;
        }
        BUZZ_OCCURRED_PROJECTION > (player.position - car.position).dot(player.direction)
    }

    fn reset_active_list(&mut self, cars: &[BuzzCar]) {
        self.active.clear();
        self.buzz_times.clear();
        for (i, c) in cars.iter().enumerate() {
            if c.active && !c.is_player {
                self.active.push(i);
                self.buzz_times.push(frequency(c));
            }
        }
    }

    /// `Update`: returns (a request to push on the reset manager when a buzz starts, whether a buzz
    /// just occurred for `buzz_car`). `roll` supplies uniform draws in [0, 1).
    pub fn update(&mut self, dt: f32, player: &BuzzPlayer, cars: &[BuzzCar], buzz_car: Option<usize>, roll: &mut dyn FnMut() -> f32) -> (Option<BuzzRequest>, bool) {
        if self.in_game_mode || self.in_junkyard {
            self.time_in_free_roam = 0.0;
            self.reset_buzz_timers = true;
            return (None, false);
        }
        if self.reset_buzz_timers {
            self.time_in_free_roam = 0.0;
            self.reset_active_list(cars);
            self.reset_buzz_timers = false;
        }
        let occurred = Self::buzz_occured(player, buzz_car.and_then(|i| cars.get(i)));
        if !self.player_buzzable(player, cars) {
            return (None, occurred);
        }
        self.time_in_free_roam += dt;
        // the last eligible car in the list wins, as the retail loop keeps overwriting its choice
        let mut chosen: Option<(usize, usize)> = None;
        for (slot, &index) in self.active.iter().enumerate() {
            if self.time_in_free_roam > self.buzz_times[slot] {
                if let Some(car) = cars.get(index) {
                    if car.active && !(car.distance_to_player < CAN_BUZZ_MIN_DISTANCE) {
                        chosen = Some((slot, index));
                    }
                }
            }
        }
        let Some((slot, index)) = chosen else { return (None, occurred) };
        let request = Self::choose_ahead_or_behind(index, player.speed, roll);
        self.buzz_times[slot] = self.time_in_free_roam + frequency(&cars[index]);
        (Some(request), occurred)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn car(distance: f32, ratio: f32) -> BuzzCar {
        BuzzCar { active: true, is_player: false, position: Vec3::new(0.0, 0.0, distance), distance_to_player: distance, frequency_ratio: ratio }
    }
    fn player(speed: f32) -> BuzzPlayer {
        BuzzPlayer { position: Vec3::ZERO, direction: Vec3::Z, speed, in_shortcut: false, crashing: false, driven_by_player: true }
    }

    #[test]
    fn a_buzz_starts_once_the_cars_timer_runs_out_and_the_player_is_buzzable() {
        let mut b = BuzzBy::new();
        let cars = [car(500.0, 0.0), car(900.0, 1.0)];
        let mut roll = || 0.25;
        // car 0 buzzes every 10 s of free roam, car 1 every 180 s
        let mut started = None;
        for tick in 0..(12 * 60) {
            let (r, _) = b.update(1.0 / 60.0, &player(30.0), &cars, None, &mut roll);
            if r.is_some() {
                started = Some((tick, r.unwrap()));
                break;
            }
        }
        let (tick, request) = started.expect("a buzz within 12 s");
        assert!(tick > 9 * 60, "not before the 10 s timer: {tick}");
        assert_eq!(request.car, 0);
        assert_eq!(request.kind, ResetType::BehindPlayerRoadRage);
        assert!((request.speed - (30.0 + 25.0 * 0.44704)).abs() < 1e-4);
        assert_eq!(request.distance, -60.0);
        // the timer restarts for that car: no second buzz for another 10 s
        let (again, _) = b.update(1.0 / 60.0, &player(30.0), &cars, None, &mut roll);
        assert!(again.is_none());
    }

    #[test]
    fn an_unbuzzable_player_stops_the_clock() {
        let cars = [car(500.0, 0.0)];
        let mut roll = || 0.25;
        for p in [
            BuzzPlayer { speed: 1.0, ..player(1.0) },
            BuzzPlayer { crashing: true, ..player(30.0) },
            BuzzPlayer { in_shortcut: true, ..player(30.0) },
            BuzzPlayer { driven_by_player: false, ..player(30.0) },
            BuzzPlayer { position: Vec3::new(-2430.8, 60.0, 1906.6), ..player(30.0) },
        ] {
            let mut b = BuzzBy::new();
            for _ in 0..(20 * 60) {
                assert!(b.update(1.0 / 60.0, &p, &cars, None, &mut roll).0.is_none());
            }
        }
        // a car already within 200 m (40000 m^2) blocks it too, and cars awaiting collection
        let mut b = BuzzBy::new();
        let near = [car(150.0, 0.0)];
        for _ in 0..(20 * 60) {
            assert!(b.update(1.0 / 60.0, &player(30.0), &near, None, &mut roll).0.is_none());
        }
        let mut b = BuzzBy::new();
        for _ in 0..3 {
            b.add_car_awaiting_collection();
        }
        for _ in 0..(20 * 60) {
            assert!(b.update(1.0 / 60.0, &player(30.0), &cars, None, &mut roll).0.is_none());
        }
        // game mode and the junkyard suppress it and reset the clock
        let mut b = BuzzBy::new();
        b.set_in_game_mode(true);
        assert!(b.update(100.0, &player(30.0), &cars, None, &mut roll).0.is_none());
    }

    #[test]
    fn ahead_buzzes_split_between_side_turnings_and_on_coming() {
        let mut draws = [0.9, 0.5].into_iter();
        let mut roll = move || draws.next().unwrap();
        let r = BuzzBy::choose_ahead_or_behind(3, 20.0, &mut roll);
        assert_eq!((r.kind, r.distance), (ResetType::FromTurningsRoadRage, 200.0));
        assert!((r.speed - 80.0 * 0.44704).abs() < 1e-4);
        let mut draws = [0.9, 0.85].into_iter();
        let mut roll = move || draws.next().unwrap();
        assert_eq!(BuzzBy::choose_ahead_or_behind(3, 20.0, &mut roll).kind, ResetType::AheadPlayerOnComing);
    }

    #[test]
    fn a_pass_is_a_car_within_thirty_metres_that_has_gone_ahead() {
        let p = player(30.0);
        let behind = BuzzCar { position: Vec3::new(0.0, 0.0, -10.0), distance_to_player: 10.0, ..car(10.0, 0.0) };
        let ahead = BuzzCar { position: Vec3::new(0.0, 0.0, 10.0), distance_to_player: 10.0, ..car(10.0, 0.0) };
        let far = BuzzCar { distance_to_player: 50.0, ..behind };
        let far_ahead = BuzzCar { distance_to_player: 50.0, ..ahead };
        assert!(BuzzBy::buzz_occured(&p, Some(&ahead)));
        assert!(!BuzzBy::buzz_occured(&p, Some(&behind)));
        assert!(!BuzzBy::buzz_occured(&p, Some(&far_ahead)));
        let _ = far;
        assert!(!BuzzBy::buzz_occured(&p, None));
    }

    #[test]
    fn the_closest_car_is_the_nearest_active_non_player() {
        let far = BuzzCar { distance_to_player: 50.0, ..car(50.0, 0.0) };
        let near_inactive = BuzzCar { active: false, distance_to_player: 5.0, ..car(5.0, 0.0) };
        let player = BuzzCar { is_player: true, distance_to_player: 0.0, ..car(0.0, 0.0) };
        let near = car(20.0, 0.0);
        assert_eq!(closest_car(&[far, near_inactive, player, near]), Some(3));
        // a tie keeps the first in index order
        assert_eq!(closest_car(&[car(20.0, 0.0), car(20.0, 0.0)]), Some(0));
        assert_eq!(closest_car(&[player]), None);
        assert_eq!(closest_car(&[]), None);
    }

    #[test]
    fn maintain_keeps_a_car_on_its_side_of_the_player() {
        let r = BuzzBy::maintain_ahead_or_behind(1, Vec3::new(0.0, 0.0, 100.0), Vec3::Z, Vec3::ZERO, Vec3::new(0.0, 0.0, 20.0), Vec3::Z);
        assert_eq!(r.kind, ResetType::FromTurningsRoadRage);
        let r = BuzzBy::maintain_ahead_or_behind(1, Vec3::new(0.0, 0.0, 100.0), -Vec3::Z, Vec3::ZERO, Vec3::ZERO, Vec3::Z);
        assert_eq!(r.kind, ResetType::AheadPlayerOnComing);
        let r = BuzzBy::maintain_ahead_or_behind(1, Vec3::new(0.0, 0.0, -100.0), Vec3::Z, Vec3::ZERO, Vec3::new(0.0, 0.0, 20.0), Vec3::Z);
        assert_eq!(r.kind, ResetType::BehindPlayerRoadRage);
        assert!((r.speed - (20.0 + 25.0 * 0.44704)).abs() < 1e-4);
    }
}
