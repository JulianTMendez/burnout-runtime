//! Per-car boost type. A car's boost type is the car-type of its `VehicleListEntry` (X360 +0xE8 `GetCarType`; retail PC
//! +0xFC low nibble, see `CAR_TYPE_OFFSET`).
//! Retail maps it to a boost strategy in `HandleCarStatsUpdate` (BrnRaceCarEntityModule.cpp:3336-3352) and in the
//! online arm of `HandlePrepareForModeAction` (BrnRaceCarEntityModule_ModeArming.cpp:1074-1087), both the same 0/1/2 ladder:
//!   0 E_CARTYPE_DANGER     -> BoostBurnout2 -> HUD E_BOOST_TYPE_DANGER     -> boostparamsasset 576005
//!   1 E_CARTYPE_AGGRESSION -> BoostBurnout3 -> HUD E_BOOST_TYPE_AGGRESSION -> boostparamsasset 576011
//!   2 E_CARTYPE_STUNTS     -> BoostBurnout5 -> HUD E_BOOST_TYPE_STUNT      -> boostparamsasset 576013
//! The HUD ladder is BrnRaceCarEntityModule.cpp:5672-5681 (strategy id 3 -> aggression, 5 -> stunt, else danger).
//! Any other byte asserts in retail and leaves the strategy as it was.
//! The GUID texts come from BrnBoostBurnout2.cpp (KI_DEFAULT_DANGER_BOOST_PARAMS_GUID = 576005), BoostBurnout3.cpp
//! ApplyUpdate (ConvertI64ToA(576011)) and BrnBoostBurnout5 (576013, as the viewer already loads).
//! The stats bytes are the same record: +0x98 is the boost level (segments), +0x9A the boost loss level
//! (BrnRaceCarEntityModule.cpp:4133-4135 and BrnRaceCarEntityModule_ModeArming.cpp:1094-1096).

/// The car-type byte. The decomp's X360 ARTIST layout reads it at +0xE8 (`GetCarType`, `lbz r11,0xE8(entry)`), but the
/// retail PC VEHICLELIST records are laid out differently: there the byte at +0xFC packs the vehicle type in its high
/// nibble and the boost class in its low nibble (verified on the installed list: 0/1/2 across the cars, identical on
/// every livery of a car; the bikes read 0x13 = bike, no class; traffic reads 0). The gameplay block (+0x98 boost level,
/// +0x99 unlock rank, +0x9A loss level) matches the ARTIST layout (+0x99 reproduces GetUnlockRank: the starter cars are 0).
pub const CAR_TYPE_OFFSET: usize = 0xFC;
/// The car's boost level (segments of the bar), read as a byte.
pub const BOOST_LEVEL_OFFSET: usize = 0x98;
/// The car's boost loss level (the burn rate override), read as a byte.
pub const BOOST_LOSS_OFFSET: usize = 0x9A;
/// Record size of a vehicle-list entry (the same stride `parse_vehicle_list` uses).
const LIST_ENTRY_LEN: usize = 264;

/// The car type and boost stats of one vehicle-list record.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CarBoostStats {
    /// 0 Danger (BoostBurnout2), 1 Aggression (BoostBurnout3), 2 Stunt (BoostBurnout5).
    pub car_type: u8,
    pub boost_level: i32,
    pub loss_level: i32,
}

/// The car type and boost stats of a raw vehicle-list record. `None` when the record is too short to hold them.
pub fn car_boost_stats(entry: &[u8]) -> Option<CarBoostStats> {
    Some(CarBoostStats {
        car_type: *entry.get(CAR_TYPE_OFFSET)? & 0x0F,
        boost_level: *entry.get(BOOST_LEVEL_OFFSET)? as i32,
        loss_level: *entry.get(BOOST_LOSS_OFFSET)? as i32,
    })
}

/// The raw 264-byte records of the vehicle list, in list order (same header as `parse_vehicle_list`: word 0 is the
/// count, word 1 the offset of the first record). A record cut short by the end of the block is left out.
pub fn vehicle_list_records(main: &[u8]) -> Vec<&[u8]> {
    let word = |o: usize| main.get(o..o + 4).map(|b| u32::from_le_bytes(b.try_into().unwrap()) as usize);
    let (Some(n), Some(off)) = (word(0), word(4)) else { return vec![] };
    (0..n).filter_map(|i| main.get(off + i * LIST_ENTRY_LEN..off + (i + 1) * LIST_ENTRY_LEN)).collect()
}

/// The `boostparamsasset` collection (its decimal GUID text, to be hashed with `bp_ice::hash_key`) that a car type's
/// boost strategy tunes itself from. `None` for a car type retail rejects.
pub fn boost_params_collection(car_type: u8) -> Option<&'static str> {
    match car_type {
        0 => Some("576005"),
        1 => Some("576011"),
        2 => Some("576013"),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn car_type_byte_and_stats_are_read_from_their_offsets() {
        let mut rec = vec![0u8; LIST_ENTRY_LEN];
        rec[CAR_TYPE_OFFSET] = 1;
        rec[BOOST_LEVEL_OFFSET] = 7;
        rec[BOOST_LOSS_OFFSET] = 35;
        assert_eq!(car_boost_stats(&rec), Some(CarBoostStats { car_type: 1, boost_level: 7, loss_level: 35 }));
        // A record that stops before the car-type byte carries no stats.
        assert_eq!(car_boost_stats(&rec[..CAR_TYPE_OFFSET]), None);
        // The loss byte is the last one read: a record ending right before it has no stats either.
        assert_eq!(car_boost_stats(&rec[..BOOST_LOSS_OFFSET]), None);
    }

    #[test]
    fn collections_follow_the_three_retail_strategies() {
        assert_eq!(boost_params_collection(0), Some("576005"));
        assert_eq!(boost_params_collection(1), Some("576011"));
        assert_eq!(boost_params_collection(2), Some("576013"));
        assert_eq!(boost_params_collection(3), None);
        assert_eq!(boost_params_collection(255), None);
    }

    #[test]
    fn vehicle_list_records_follow_the_header() {
        // Two records at offset 8: word 0 = count, word 1 = offset.
        let mut main = vec![0u8; 8 + 2 * LIST_ENTRY_LEN];
        main[0..4].copy_from_slice(&2u32.to_le_bytes());
        main[4..8].copy_from_slice(&8u32.to_le_bytes());
        main[8 + CAR_TYPE_OFFSET] = 2;
        main[8 + LIST_ENTRY_LEN + CAR_TYPE_OFFSET] = 0;
        let recs = vehicle_list_records(&main);
        assert_eq!(recs.len(), 2);
        assert_eq!(car_boost_stats(recs[0]).unwrap().car_type, 2);
        assert_eq!(car_boost_stats(recs[1]).unwrap().car_type, 0);
        // A truncated trailing record is dropped.
        assert_eq!(vehicle_list_records(&main[..main.len() - 1]).len(), 1);
        assert!(vehicle_list_records(&[]).is_empty());
    }
}
