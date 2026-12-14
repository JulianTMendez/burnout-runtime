//! Source ports of BrnNearMissData.h / BrnNearMissManager.cpp and the race-car tailgate predicate.
use crate::{EntityId, Event};
use vehicle_sim::boost_meter::CompletedStunt;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum NearMissType {
    Traffic = 0,
    RaceCar = 1,
    CrashEscapeTraffic = 2,
    CrashEscapeRaceCar = 3,
}
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum BoostAction {
    NearMiss(NearMissType),
    TrafficCheck,
    Takedown,
    /// The player was taken down (`OnTakenDown`: an Aggression bar loses a level).
    TakenDown,
    Slam,
    Slammed,
    Stunt(CompletedStunt),
    StuntElement(vehicle_sim::boost_meter::StuntElement),
    Wrecked,
}
/// Source EGameModeType values; this does not implement mode rules or event scoring.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(i32)]
pub enum GameMode {
    None = -1,
    Race = 0,
    FaceOff = 1,
    Showtime = 2,
    RoadRage = 3,
    Pursuit = 4,
    BurningRoute = 5,
    Eliminator = 6,
    StuntAttack = 7,
    MarkedMan = 8,
    TrafficAttack = 9,
    OnlineRace = 10,
    OnlineRoadRage = 11,
    OnlineFugitive = 12,
    OnlineBurningHomeRun = 13,
    OnlineFreeBurn = 14,
    OnlineFreeBurnLobby = 15,
    OnlineShowtime = 16,
}

#[derive(Default, Clone)]
struct Remembered {
    records: Vec<(EntityId, f32)>,
}
impl Remembered {
    fn add(&mut self, id: EntityId, seconds: f32, cap: usize) {
        self.records.retain(|&(other, _)| other != id);
        if self.records.len() == cap {
            self.records.remove(0);
        }
        self.records.push((id, seconds));
    }
    fn contains(&self, id: EntityId) -> bool {
        self.records.iter().any(|&(other, _)| other == id)
    }
    fn age(&mut self, dt: f32) {
        for (_, time) in &mut self.records {
            *time -= dt;
        }
        self.records.retain(|&(_, time)| time >= 0.0);
    }
    fn retire(&mut self, id: EntityId) {
        self.records.retain(|&(other, _)| other != id);
    }
}
#[derive(Default, Clone)]
struct NearData {
    previous: [Option<EntityId>; 4],
    missed: Remembered,
    contacted: Remembered,
    crashed: Remembered,
    taken_down: Remembered,
    checked: Remembered,
}
impl NearData {
    fn retire(&mut self, id: EntityId) {
        for other in &mut self.previous {
            if *other == Some(id) {
                *other = None;
            }
        }
        for data in [
            &mut self.missed,
            &mut self.contacted,
            &mut self.crashed,
            &mut self.taken_down,
            &mut self.checked,
        ] {
            data.retire(id);
        }
    }
    fn age(&mut self, dt: f32) {
        for data in [
            &mut self.missed,
            &mut self.contacted,
            &mut self.crashed,
            &mut self.taken_down,
            &mut self.checked,
        ] {
            data.age(dt);
        }
    }
}
#[derive(Default, Clone)]
pub(crate) struct NearMissManager {
    traffic: NearData,
    race: NearData,
    timeout: f32,
    count: u32,
    failed: bool,
}
impl NearMissManager {
    fn data(&mut self, id: EntityId) -> &mut NearData {
        if id.owner() == 2 {
            &mut self.traffic
        } else {
            &mut self.race
        }
    }
    pub fn contact(&mut self, id: EntityId) {
        self.data(id).contacted.add(id, 0.5, 4);
    }
    pub fn check(&mut self, id: EntityId) {
        self.traffic.checked.add(id, 0.5, 8);
    }
    pub fn crash(&mut self, id: EntityId) {
        let cap = if id.owner() == 2 { 8 } else { 7 };
        self.data(id).crashed.add(id, 0.5, cap);
    }
    pub fn takedown(&mut self, id: EntityId) {
        self.race.taken_down.add(id, 10.0, 7);
    }
    pub fn retire(&mut self, id: EntityId) {
        self.traffic.retire(id);
        self.race.retire(id);
    }
    pub fn update(
        &mut self,
        dt: f32,
        traffic: &[EntityId],
        race: &[EntityId],
        crashing: bool,
    ) -> [Option<Event>; 9] {
        if crashing {
            self.timeout = 0.0;
            self.failed = true;
        }
        let mut events = std::array::from_fn(|_| None);
        let mut event_count = 0;
        let mut push = |event| {
            events[event_count] = Some(event);
            event_count += 1;
        };
        if self.timeout > 0.0 {
            if self.count > 0 {
                push(Event::NearMissChainInProgress { count: self.count });
            }
            self.timeout -= dt;
        } else {
            if self.count > 0 {
                push(Event::NearMissChainComplete {
                    count: self.count,
                    succeeded: !self.failed,
                });
            }
            self.count = 0;
            self.failed = false;
        }
        for (data, current, is_traffic) in [
            (&mut self.traffic, traffic, true),
            (&mut self.race, race, false),
        ] {
            // Current list has the source's four-element capacity. Input adapters may give duplicates.
            let mut near = [None; 4];
            let mut count = 0;
            for &id in current {
                if !near.contains(&Some(id)) && count < 4 {
                    near[count] = Some(id);
                    count += 1;
                }
            }
            if !crashing {
                for &id in data.previous.iter().flatten() {
                    if !near.contains(&Some(id))
                        && !data.missed.contains(id)
                        && !data.contacted.contains(id)
                        && !(is_traffic && data.checked.contains(id))
                        && !(!is_traffic && data.taken_down.contains(id))
                    {
                        let kind = match (is_traffic, data.crashed.contains(id)) {
                            (true, false) => NearMissType::Traffic,
                            (false, false) => NearMissType::RaceCar,
                            (true, true) => NearMissType::CrashEscapeTraffic,
                            (false, true) => NearMissType::CrashEscapeRaceCar,
                        };
                        self.timeout = 5.0;
                        self.count += 1;
                        push(Event::NearMiss {
                            entity: id,
                            kind,
                            count: self.count,
                        });
                        data.missed.add(id, 0.5, 4);
                    }
                }
            }
            data.age(dt);
            data.previous = near;
        }
        events
    }
}

/// BrnRaceCarEntityModule_NearMissTailgate.cpp: reference offset/cone/velocity predicate.
pub fn is_tailgating(player: crate::EntityState, other: crate::EntityState) -> bool {
    let direction = other.rotation * glam::Vec3::Z;
    let separation = player.position - (other.position + direction * 2.0);
    let along = (-direction).dot(separation);
    along * along <= 400.0
        && separation.normalize_or_zero().dot(-direction) >= 0.346_f32.cos()
        && other.forward_speed() >= 30.0 * 0.44704
        && (other.velocity - player.velocity).length_squared() <= 40.2336_f32.powi(2)
}

#[cfg(test)]
mod tests {
    use super::*;
    fn traffic() -> EntityId {
        EntityId::new(2, 1, 0)
    }
    fn fired(events: &[Option<Event>]) -> usize {
        events
            .iter()
            .flatten()
            .filter(|e| matches!(e, Event::NearMiss { .. }))
            .count()
    }
    #[test]
    fn exit_once_and_contact_excluded() {
        let mut m = NearMissManager::default();
        let id = traffic();
        assert_eq!(fired(&m.update(0.016, &[id], &[], false)), 0);
        assert_eq!(fired(&m.update(0.016, &[], &[], false)), 1);
        assert_eq!(fired(&m.update(0.016, &[], &[], false)), 0);
        m.update(0.016, &[id], &[], false);
        m.contact(id);
        assert_eq!(fired(&m.update(0.016, &[], &[], false)), 0);
    }
    #[test]
    fn crash_breaks_chain_and_reset_removes_history() {
        let mut m = NearMissManager::default();
        let id = traffic();
        m.update(0.016, &[id], &[], false);
        m.update(0.016, &[], &[], false);
        assert!(m
            .update(0.016, &[], &[], true)
            .iter()
            .flatten()
            .any(|e| matches!(
                e,
                Event::NearMissChainComplete {
                    succeeded: false,
                    ..
                }
            )));
        m.update(0.016, &[id], &[], false);
        m.retire(id);
        assert_eq!(fired(&m.update(0.016, &[], &[], false)), 0);
    }
    #[test]
    fn checked_traffic_and_taken_down_race_car_never_score() {
        let mut m = NearMissManager::default();
        let id = traffic();
        let rival = EntityId::new(1, 1, 0);
        m.update(0.016, &[id], &[rival], false);
        m.check(id);
        m.takedown(rival);
        assert_eq!(fired(&m.update(0.016, &[], &[], false)), 0);
    }
}

impl std::str::FromStr for GameMode {
    type Err = &'static str;
    fn from_str(name: &str) -> Result<Self, Self::Err> {
        match name {
            "free-burn" => Ok(Self::None),
            "race" => Ok(Self::Race),
            "road-rage" => Ok(Self::RoadRage),
            "stunt" => Ok(Self::StuntAttack),
            "marked-man" => Ok(Self::MarkedMan),
            "burning-route" => Ok(Self::BurningRoute),
            _ => Err("unknown game mode"),
        }
    }
}
impl std::fmt::Display for GameMode {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "{}",
            match self {
                Self::None => "free-burn",
                Self::Race => "race",
                Self::RoadRage => "road-rage",
                Self::StuntAttack => "stunt",
                Self::MarkedMan => "marked-man",
                Self::BurningRoute => "burning-route",
                _ => "other",
            }
        )
    }
}

#[cfg(test)]
mod tailgate_source_tests {
    use super::is_tailgating;
    use crate::{EntityId, EntityState, World, PLAYER};
    use glam::{Quat, Vec3};
    fn car(position: Vec3, velocity: Vec3, crashing: bool) -> EntityState {
        EntityState { position, rotation: Quat::IDENTITY, velocity, crashing }
    }
    #[test]
    fn five_term_predicate_thresholds() {
        // Other car 8 m ahead of the player, both moving forward at 20 m/s.
        let player = car(Vec3::ZERO, Vec3::Z * 20.0, false);
        let other = car(Vec3::Z * 8.0, Vec3::Z * 20.0, false);
        assert!(is_tailgating(player, other));
        // 30 mph = 13.4112 m/s: the other car must be at least that fast.
        assert!(!is_tailgating(player, car(Vec3::Z * 8.0, Vec3::Z * 13.0, false)));
        assert!(is_tailgating(player, car(Vec3::Z * 8.0, Vec3::Z * 14.0, false)));
        // Relative velocity bound 90 mph = 40.2336 m/s (squared compare).
        assert!(is_tailgating(car(Vec3::ZERO, Vec3::Z * -20.0, false), car(Vec3::Z * 8.0, Vec3::Z * 20.0, false)));
        assert!(!is_tailgating(car(Vec3::ZERO, Vec3::Z * -21.0, false), car(Vec3::Z * 8.0, Vec3::Z * 20.0, false)));
        // Along-heading range 20 m: the reference point sits 2 m ahead of the other car.
        assert!(!is_tailgating(player, car(Vec3::Z * 40.0, Vec3::Z * 20.0, false)));
        // Cone 0.346 rad about the reversed heading: 45 degrees off-axis fails.
        assert!(!is_tailgating(car(Vec3::X * 10.0, Vec3::Z * 20.0, false), other));
    }
    #[test]
    fn crashing_player_keeps_the_tailgate_timer_running() {
        // BrnRaceCarEntityModule::UpdateTailgateTimer has no crash exclusion: the duration keeps
        // accumulating; BoostMeter::add is what withholds the earning while crashing.
        let mut w = World::default();
        let rival = EntityId::new(1, 1, 0);
        w.observe(PLAYER, car(Vec3::ZERO, Vec3::Z * 20.0, true));
        w.observe(rival, car(Vec3::Z * 8.0, Vec3::Z * 20.0, false));
        assert_eq!(w.tailgating_target(), Some(rival));
        w.update_gameplay(1.1);
        assert!(w.tailgating());
    }
}
