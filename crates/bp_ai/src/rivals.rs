//! Free-roam roaming rivals (b5-decomp `GameSource/GameState/Progression/BrnProgressionManager_Rivals.cpp`
//! and `BrnProgressionManager_Lifecycle.cpp`): which authored rivals drive the free-roam streets,
//! the one-spawn-per-call drain that puts them in the world, the per-district roaming sections
//! they are seeded on, and the beaten counters.
//!
//! The car unlock on takedown (`DefeatRivalAndUnlockCar`'s `AddCar`) is out of scope: there is no
//! career save here, so [`Roster::defeat`] only moves the rival's state to BEATEN.
//!
//! Retail has no distance gate or timer on roaming spawns. The drain is paced by the caller: one
//! [`Drain::call`] per tick while a pass is requested, one rival added per call.
//!
//! Host inputs: the authored rival table (`ProgressionData`'s 56-byte records), the profile's
//! per-rival state (kept here as a parallel array, one state per rival, all LOCKED to start, as
//! `Profile::AddRival` builds them), the medal count, the roaming sections resolved to AI section
//! indices by the caller, and the AI section middles (`AISectionsData::GetAISection(i)->GetMiddle()`).
use glam::Vec3;

/// `KI_DISTRICT_COUNT` (BrnProgressionManager.h:949): the district space roaming sections span.
pub const DISTRICT_COUNT: usize = 18;
/// The most roaming sections a district holds: `Too many roaming locations in district` fires at
/// count >= 8 (BrnProgressionManager_Lifecycle.cpp, SetupRoamingSections).
pub const MAX_ROAMING_SECTIONS_PER_DISTRICT: usize = 8;
/// The spawn heading every roaming rival is dropped in with (`unk_82181520` == (0, 0, 1, 0),
/// BrnProgressionManager_Rivals.cpp AddRivalToWorld).
pub const SPAWN_HEADING: Vec3 = Vec3::new(0.0, 0.0, 1.0);

/// `RivalData::E_STATE_*` (BrnProgressionRivalData.h:24-27).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RivalState {
    #[default]
    Locked = 0,
    Unlocked = 1,
    /// `E_STATE_FLEEING`: set when the player beats a pursuit rival. Still roams.
    Fleeing = 2,
    Beaten = 3,
}

/// One authored rival: `BrnProgression::Rival` (BrnRival.h). Only the fields the roaming legs read.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Rival {
    /// `mId` (CgsID).
    pub id: u64,
    /// `mCarId` (CgsID): the car the rival drives.
    pub car_id: u64,
    /// `miPersonalityIndex` (s16, sign-extended load).
    pub personality_index: i16,
    /// `miDistrictIndex` (s8, `lbz` + `extsb`).
    pub district: i8,
    /// `mu8NumMedalsToUnlock` (u8 at +0x16).
    pub medals_to_unlock: u8,
    /// `mbIsUsedForRankUpGiftCar` (bool at +0x17): the entry only carries a rank-up gift car.
    pub used_for_rank_up_gift_car: bool,
}

/// What one roaming rival's spawn needs: `AddRivalCarAction` (176-byte record, game action 196).
#[derive(Debug, Clone, PartialEq)]
pub struct Spawn {
    /// Index into the authored table. The console posts this as `miOpponentIndex == -1`: a
    /// roaming rival is not a grid opponent.
    pub index: usize,
    pub id: u64,
    pub car_id: u64,
    pub personality_index: i16,
    pub district: i8,
    pub medals_to_unlock: u8,
    /// The AI section the rival is seeded on (`mi16AISectionIndex`).
    pub ai_section: u16,
    /// The AI section's middle: the spawn position (`mSpawnPosition`).
    pub position: Vec3,
    /// `mSpawnHeading`: always [`SPAWN_HEADING`].
    pub heading: Vec3,
}

/// The authored rivals with their current state, in table order.
#[derive(Debug, Clone, PartialEq)]
pub struct Roster {
    rivals: Vec<Rival>,
    states: Vec<RivalState>,
}

impl Roster {
    /// A roster with every rival LOCKED (a fresh profile).
    pub fn new(rivals: Vec<Rival>) -> Self {
        let states = vec![RivalState::Locked; rivals.len()];
        Self { rivals, states }
    }

    pub fn len(&self) -> usize {
        self.rivals.len()
    }

    pub fn is_empty(&self) -> bool {
        self.rivals.is_empty()
    }

    pub fn rival(&self, index: usize) -> Option<&Rival> {
        self.rivals.get(index)
    }

    pub fn state(&self, index: usize) -> Option<RivalState> {
        self.states.get(index).copied()
    }

    /// `UnlockRivals` (BrnProgressionManager_Rivals.cpp:345). Walks the table in order, skipping a
    /// rival the medal count does not yet cover (`medals > count`), a gift-car rival, and any rival
    /// that is not LOCKED. The first one found becomes UNLOCKED and its index is returned; the
    /// console returns that rival's car id, which the caller can read from [`Roster::rival`].
    pub fn unlock_next(&mut self, medal_count: u8) -> Option<usize> {
        for index in 0..self.rivals.len() {
            let rival = self.rivals[index];
            if rival.medals_to_unlock > medal_count || rival.used_for_rank_up_gift_car {
                continue;
            }
            if self.states[index] != RivalState::Locked {
                continue;
            }
            self.states[index] = RivalState::Unlocked;
            return Some(index);
        }
        None
    }

    /// The state write of `DefeatRivalAndUnlockCar` (BrnProgressionManager_Rivals.cpp:118): the
    /// rival becomes BEATEN. Out of range does nothing. (The car unlock is out of scope.)
    pub fn defeat(&mut self, index: usize) -> bool {
        match self.states.get_mut(index) {
            Some(state) => {
                *state = RivalState::Beaten;
                true
            }
            None => false,
        }
    }

    /// Whether `UpdateRivals` may put rival `index` in the world: any state except LOCKED and
    /// BEATEN (`cmpwi 0` / `cmpwi 3`, BrnProgressionManager_Rivals.cpp:472). FLEEING roams.
    pub fn roams(&self, index: usize) -> bool {
        matches!(self.state(index), Some(s) if s != RivalState::Locked && s != RivalState::Beaten)
    }

    /// How many rivals are in the roaming pool right now.
    pub fn roaming_count(&self) -> usize {
        (0..self.rivals.len()).filter(|&i| self.roams(i)).count()
    }

    /// `GetTrueNumberOfRivals` (BrnProgressionManager_Completion.cpp, @0x8236FB10): the authored
    /// rivals that are real opponents, i.e. not a rank-up gift-car entry.
    pub fn true_number_of_rivals(&self) -> usize {
        self.rivals.iter().filter(|r| !r.used_for_rank_up_gift_car).count()
    }

    /// `GetNumberOfBeatenRivals` (@0x8236FBC8): of the real rivals, how many are BEATEN.
    pub fn number_beaten(&self) -> usize {
        self.rivals
            .iter()
            .zip(&self.states)
            .filter(|(r, s)| !r.used_for_rank_up_gift_car && **s == RivalState::Beaten)
            .count()
    }

    /// `CheckForAllRivalsUnlocked` (BrnProgressionManager_Rivals.cpp:88): every real rival beaten.
    pub fn all_beaten(&self) -> bool {
        self.number_beaten() >= self.true_number_of_rivals()
    }
}

/// The roaming sections: per district, the AI section indices a roaming rival is seeded on
/// (`ProgressionManager::maRoamingSections`, built by `SetupRoamingSections`).
#[derive(Debug, Clone, PartialEq)]
pub struct RoamingSections {
    districts: Vec<Vec<u16>>,
}

impl Default for RoamingSections {
    fn default() -> Self {
        Self { districts: vec![Vec::new(); DISTRICT_COUNT] }
    }
}

impl RoamingSections {
    /// `SetupRoamingSections` (BrnProgressionManager_Lifecycle.cpp:672). Takes each roaming
    /// location as `(district, nearest AI section)` in authored order. A location outside the
    /// district space is ignored, and one past [`MAX_ROAMING_SECTIONS_PER_DISTRICT`] is dropped
    /// (the console asserts and carries on).
    pub fn build<I: IntoIterator<Item = (i32, u16)>>(locations: I) -> Self {
        let mut sections = Self::default();
        for (district, section) in locations {
            let Some(list) = usize::try_from(district).ok().and_then(|d| sections.districts.get_mut(d)) else {
                continue;
            };
            if list.len() < MAX_ROAMING_SECTIONS_PER_DISTRICT {
                list.push(section);
            }
        }
        sections
    }

    /// The sections of one district (empty for an out-of-range district).
    pub fn district(&self, district: i32) -> &[u16] {
        match usize::try_from(district).ok().and_then(|d| self.districts.get(d)) {
            Some(list) => list.as_slice(),
            None => &[],
        }
    }
}

/// What one [`Drain::call`] posts.
#[derive(Debug, Clone, PartialEq)]
pub struct DrainCall {
    /// `E_ACTION_REMOVE_ALL_RIVALS` (195): posted on the first call of a pass, before any add.
    pub remove_all: bool,
    /// `E_ACTION_ADD_RIVAL` (196): the one rival added this call, if it had a spawn point.
    pub spawn: Option<Spawn>,
    /// The pass reached the end of the table: the request is cleared.
    pub finished: bool,
}

/// `ProgressionManager::UpdateRivals` (BrnProgressionManager_Rivals.cpp:441): the drain of the
/// roaming request. `cursor` is `miLastUpdatedRival`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Drain {
    cursor: usize,
    requested: bool,
}

impl Drain {
    /// Raise the update request (`mbUpdateRivalsRequested`).
    pub fn request(&mut self) {
        self.requested = true;
    }

    pub fn is_requested(&self) -> bool {
        self.requested
    }

    /// `miLastUpdatedRival`: the next rival the pass will look at.
    pub fn cursor(&self) -> usize {
        self.cursor
    }

    /// One `UpdateRivals` call, gated on the request. Posts the remove-all on the first call of a
    /// pass, then scans from the cursor for the next roaming rival and adds it (one add per call).
    /// Rivals that do not roam are skipped in the same call, costing nothing. When the cursor
    /// reaches the end, the pass resets and the request clears. `section_position` maps an AI
    /// section index to its middle; `None` means the section is unknown and nothing is added.
    pub fn call(
        &mut self,
        roster: &Roster,
        sections: &RoamingSections,
        section_position: impl Fn(u16) -> Option<Vec3>,
    ) -> Option<DrainCall> {
        if !self.requested {
            return None;
        }
        let mut out = DrainCall { remove_all: self.cursor == 0, spawn: None, finished: false };
        let n = roster.len();
        while self.cursor < n {
            let index = self.cursor;
            let roams = roster.roams(index);
            self.cursor += 1;
            if roams {
                out.spawn = spawn_for(roster, index, sections, &section_position);
                break;
            }
        }
        if self.cursor == n {
            self.cursor = 0;
            self.requested = false;
            out.finished = true;
        }
        Some(out)
    }
}

/// `AddRivalToWorld` (BrnProgressionManager_Rivals.cpp:589): the rival's district picks its
/// section list, the rival's index modulo that list picks the section (`index % len`, unsigned),
/// and the section's middle is the spawn. Returns None when the district has no sections, the
/// district is out of range, or the section has no position.
fn spawn_for(
    roster: &Roster,
    index: usize,
    sections: &RoamingSections,
    section_position: &impl Fn(u16) -> Option<Vec3>,
) -> Option<Spawn> {
    let rival = *roster.rival(index)?;
    let list = sections.district(i32::from(rival.district));
    if list.is_empty() {
        return None;
    }
    let ai_section = list[index % list.len()];
    let position = section_position(ai_section)?;
    Some(Spawn {
        index,
        id: rival.id,
        car_id: rival.car_id,
        personality_index: rival.personality_index,
        district: rival.district,
        medals_to_unlock: rival.medals_to_unlock,
        ai_section,
        position,
        heading: SPAWN_HEADING,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rival(id: u64, district: i8, medals: u8, gift: bool) -> Rival {
        Rival { id, car_id: id + 100, personality_index: 0, district, medals_to_unlock: medals, used_for_rank_up_gift_car: gift }
    }

    fn at(section: u16) -> Option<Vec3> {
        Some(Vec3::new(section as f32, 0.0, 0.0))
    }

    #[test]
    fn only_locked_and_beaten_rivals_are_kept_off_the_road() {
        let mut roster = Roster::new(vec![rival(1, 0, 0, false), rival(2, 0, 0, false), rival(3, 0, 0, false), rival(4, 0, 0, false)]);
        assert!(!roster.roams(0), "locked does not roam");
        roster.set_state_for_test(0, RivalState::Unlocked);
        roster.set_state_for_test(1, RivalState::Fleeing);
        roster.set_state_for_test(2, RivalState::Beaten);
        assert!(roster.roams(0));
        assert!(roster.roams(1), "fleeing still roams");
        assert!(!roster.roams(2), "beaten does not roam");
        assert_eq!(roster.roaming_count(), 2);
    }

    #[test]
    fn unlock_takes_the_first_affordable_non_gift_locked_rival() {
        let mut roster = Roster::new(vec![rival(1, 0, 2, false), rival(2, 0, 0, true), rival(3, 0, 1, false)]);
        // Medals 1: rival 1 needs 2 (skipped), rival 2 is a gift car (skipped), rival 3 unlocks.
        assert_eq!(roster.unlock_next(1), Some(2));
        assert_eq!(roster.state(2), Some(RivalState::Unlocked));
        // Already unlocked: nothing else is eligible.
        assert_eq!(roster.unlock_next(1), None);
        // Enough medals for rival 1.
        assert_eq!(roster.unlock_next(2), Some(0));
    }

    #[test]
    fn defeat_marks_beaten_and_all_beaten_counts_only_real_rivals() {
        let mut roster = Roster::new(vec![rival(1, 0, 0, false), rival(2, 0, 0, true)]);
        assert_eq!(roster.true_number_of_rivals(), 1);
        assert!(!roster.all_beaten());
        assert!(roster.defeat(0));
        assert!(roster.all_beaten(), "the gift-car entry is not an opponent to beat");
        assert!(!roster.defeat(9));
    }

    #[test]
    fn drain_removes_all_then_adds_one_roaming_rival_per_call() {
        let mut roster = Roster::new(vec![rival(1, 5, 0, false), rival(2, 5, 0, false), rival(3, 5, 0, false)]);
        roster.set_state_for_test(0, RivalState::Unlocked);
        roster.set_state_for_test(2, RivalState::Fleeing);
        let sections = RoamingSections::build([(5, 10u16), (5, 11u16)]);
        let mut drain = Drain::default();
        assert_eq!(drain.call(&roster, &sections, at), None, "no request, no call");
        drain.request();

        let first = drain.call(&roster, &sections, at).unwrap();
        assert!(first.remove_all);
        let spawn = first.spawn.unwrap();
        assert_eq!(spawn.index, 0);
        assert_eq!(spawn.ai_section, 10);
        assert_eq!(spawn.position, Vec3::new(10.0, 0.0, 0.0));
        assert_eq!(spawn.heading, SPAWN_HEADING);
        assert!(!first.finished);
        assert_eq!(drain.cursor(), 1);

        // Rival 1 is locked: skipped in the same call. Rival 2 (fleeing) spawns on section
        // list[2 % 2] == list[0] == 10.
        let second = drain.call(&roster, &sections, at).unwrap();
        assert!(!second.remove_all);
        let spawn = second.spawn.unwrap();
        assert_eq!(spawn.index, 2);
        assert_eq!(spawn.ai_section, 10);
        assert!(second.finished);
        assert!(!drain.is_requested());
        assert_eq!(drain.cursor(), 0);
        assert_eq!(drain.call(&roster, &sections, at), None);
    }

    #[test]
    fn section_is_picked_by_index_modulo_the_district_list() {
        let mut roster = Roster::new((0..3).map(|i| rival(i, 2, 0, false)).collect());
        for i in 0..3 {
            roster.set_state_for_test(i, RivalState::Unlocked);
        }
        let sections = RoamingSections::build([(2, 40u16), (2, 41u16)]);
        let mut drain = Drain::default();
        drain.request();
        let mut picks = Vec::new();
        while let Some(call) = drain.call(&roster, &sections, at) {
            if let Some(s) = call.spawn {
                picks.push((s.index, s.ai_section));
            }
            if call.finished {
                break;
            }
        }
        assert_eq!(picks, vec![(0, 40), (1, 41), (2, 40)]);
    }

    #[test]
    fn a_district_with_no_sections_advances_without_a_spawn() {
        let mut roster = Roster::new(vec![rival(1, 7, 0, false)]);
        roster.set_state_for_test(0, RivalState::Unlocked);
        let sections = RoamingSections::build([(3, 9u16)]);
        let mut drain = Drain::default();
        drain.request();
        let call = drain.call(&roster, &sections, at).unwrap();
        assert!(call.remove_all);
        assert!(call.spawn.is_none());
        assert!(call.finished, "the pass still ends");
    }

    #[test]
    fn an_unknown_section_position_posts_nothing() {
        let mut roster = Roster::new(vec![rival(1, 0, 0, false)]);
        roster.set_state_for_test(0, RivalState::Unlocked);
        let sections = RoamingSections::build([(0, 4u16)]);
        let mut drain = Drain::default();
        drain.request();
        let call = drain.call(&roster, &sections, |_| None).unwrap();
        assert!(call.spawn.is_none());
    }

    #[test]
    fn an_out_of_range_district_never_spawns() {
        let mut roster = Roster::new(vec![rival(1, -1, 0, false)]);
        roster.set_state_for_test(0, RivalState::Unlocked);
        let sections = RoamingSections::build([(0, 4u16)]);
        assert!(sections.district(-1).is_empty());
        let mut drain = Drain::default();
        drain.request();
        assert!(drain.call(&roster, &sections, at).unwrap().spawn.is_none());
    }

    #[test]
    fn roaming_sections_cap_at_eight_and_drop_bad_districts() {
        let sections = RoamingSections::build((0..10).map(|s| (4, s as u16)).chain([(99, 1), (-2, 1)]));
        assert_eq!(sections.district(4).len(), MAX_ROAMING_SECTIONS_PER_DISTRICT);
        assert_eq!(sections.district(4)[0], 0);
        assert_eq!(sections.district(4)[7], 7);
        assert!(sections.district(18).is_empty());
    }

    impl Roster {
        /// Test helper: set a rival's state directly.
        fn set_state_for_test(&mut self, index: usize, state: RivalState) {
            self.states[index] = state;
        }
    }
}
