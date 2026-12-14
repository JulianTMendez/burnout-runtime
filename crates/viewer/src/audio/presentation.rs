//! HUD and game-mode presentation stings: the retail `HUDEffect` GUI-sting lane.
//!
//! C++ (`D:/recomp/b5-decomp/src/GameSource/Sound/Global/BrnHUDEffect.cpp`):
//! - `Notify` (:1215) takes a GUI audio event of type 1 (HUD message) and action 0, resolves it through
//!   `FindEventMapping` (:1087) against the HUD message table, and plays the next splice of the row's
//!   round-robin range.
//! - `IsReTrigger` (:1041): the same message within 0.5 s of its last play is not replayed.
//! - `GetFreeVoice` (:1142): three voices; a non-zero choke group steals a busy voice of that group.
//!
//! Data: the table is the `presentationcomponent` collection of `SOUND/BURNOUTGLOBALDATA.BIN`
//! (`catalog::hud_rows`, layout in `GameSource/AttribSys/Generated/classes/presentationcomponent.h`); the
//! splices are `SOUND/SPLICER/PRESENTATIONASSET.BUNDLE`, which uses the same 0xa025 layout as the collision bank.
//! Message ids are `CgsIDCompress` values (`GameShared/GameClasses/Core/CgsID.cpp:18`); the texts are
//! `BrnGuiHudMessageAnalyzer.cpp` (`KAPC_TAKEDOWN_TYPES` :2568, `KAPC_TAKEDOWN_CHAIN` :2587,
//! `ConstructTakedownMessage` :687).
//!
//! Not modelled: the dynamic mixer output of each row (`MixerOutputs`); every voice plays at the host volume.
use super::{
    catalog::{self, HudRow},
    codec::Decoder,
    collision::{self, CollisionSource, Splice},
};
use anyhow::{Context, Result};
use std::{collections::HashMap, path::Path};

/// `IsReTrigger`: a message is not replayed within this many seconds of its last play (`< 0.5`).
pub const RETRIGGER_SECONDS: f32 = 0.5;
/// `HUDEffect::E_NUM_VOICES`: simultaneous HUD stings.
pub const VOICES: usize = 3;

/// `CgsIDCompress` (CgsID.cpp:18): twelve base-40 digits, most significant first, left-justified. The
/// alphabet is case-insensitive: `'a'..='z'` fold onto `'A'..='Z'` (slots 13..=38), `'0'..='9'` are slots
/// 3..=12, `'-'` 1, `'/'` 2, `'_'` 39, and anything else (space, other punctuation) slot 0.
pub fn cgs_id(text: &str) -> u64 {
    let mut id = 0u64;
    let mut written = 0;
    for &c in text.as_bytes().iter().take(12) {
        id = id * 40 + u64::from(digit(c));
        written += 1;
    }
    for _ in written..12 {
        id *= 40;
    }
    id
}

fn digit(c: u8) -> u8 {
    match c {
        b'_' => 39,
        b'/' => 2,
        b'-' => 1,
        b'0'..=b'9' => c - b'0' + 3,
        b'A'..=b'Z' => c - b'A' + 13,
        b'a'..=b'z' => c - b'a' + 13,
        _ => 0,
    }
}

/// `ConstructTakedownMessage` (BrnGuiHudMessageAnalyzer.cpp:687): the HUD message a takedown shows.
/// A multiple takedown (`miMultipleTakedownCount > 1`) gets a dedicated message this table does not carry,
/// and a double (`E_TAKEDOWN_DOUBLE`) indexes an empty string, so both are silent.
pub fn takedown_message(d: bp_runtime::TakedownDispatch) -> Option<&'static str> {
    use bp_runtime::TakedownKind as K;
    const CHAIN: [&str; 9] = [
        "TDGdRow2",
        "TDGdRow3",
        "TDGdRow4",
        "TDGdRow5",
        "TDGdRow6",
        "TDGdRow7",
        "TDGdRow8",
        "TDGdRow9",
        "TDGdRow10",
    ];
    if d.multiple_count > 1 {
        return None;
    }
    if d.chain_count >= 2 && d.kind == K::Standard {
        return Some(CHAIN[(d.chain_count - 2).min(8) as usize]);
    }
    Some(match d.kind {
        K::Standard | K::HeadOn => "TDGdGeneral",
        K::Grinding => "TDGdGrind",
        K::TBone => "TDGdTBone",
        K::Vertical => "TDGdVert",
        K::TrafficCheck => "TDGdTraffCh",
        K::Revenge => "TDGdRevenge",
        K::IntoCar => "TDGdCar",
        K::IntoVan => "TDGdVan",
        K::IntoBus => "TDGdBus",
        K::Double => return None,
    })
}

/// `HUDEffect::IsReTrigger` for a message type-1 event.
pub fn is_retrigger(since_last: f32, last: Option<u64>, message: u64) -> bool {
    since_last < RETRIGGER_SECONDS && last == Some(message)
}

/// `HUDEffect::GetFreeVoice`. `busy[i]` says voice `i` is still sounding and `choke[i]` is its group.
/// Returns the voice to use (the last idle one, else the first busy voice of the group, which is stolen)
/// and every busy voice of the group that must be released.
pub fn choose_voice(busy: &[bool], choke: &[u8], group: u8) -> (Option<usize>, Vec<usize>) {
    let mut free = None;
    let mut release = Vec::new();
    for (i, &is_busy) in busy.iter().enumerate() {
        if !is_busy {
            free = Some(i);
            continue;
        }
        if group != 0 && choke[i] == group {
            release.push(i);
            if free.is_none() {
                free = Some(i);
            }
        }
    }
    (free, release)
}

/// What `FindEventMapping` yields for one message: the splice to play and its choke group.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Hit {
    pub splice: u16,
    pub choke: u8,
}

struct Row {
    row: HudRow,
    round: u8,
}

/// The HUD message table with its splices.
pub struct Bank {
    rows: Vec<Row>,
    splices: HashMap<u16, Splice>,
}

impl Bank {
    /// Reads the table and decodes the presentation bank. Runs on the asset worker.
    pub fn prepare(root: &Path, decoder: &Decoder) -> Result<Self> {
        let global = catalog::resources(&root.join("SOUND/BURNOUTGLOBALDATA.BIN"), &[0x1c])?
            .into_iter()
            .next()
            .context("HUD global vault missing")?;
        let rows = catalog::hud_rows(&global.data)?;
        let bank = catalog::resources(
            &root.join("SOUND/SPLICER/PRESENTATIONASSET.BUNDLE"),
            &[0xa025],
        )?
        .into_iter()
        .next()
        .context("HUD presentation bank missing")?;
        let (splices, samples) = collision::decode_splices(catalog::body(&bank.data)?, decoder)?;
        tracing::info!(
            "retail HUD sounds: {} messages, {} splices, {} shared samples",
            rows.len(),
            splices.len(),
            samples
        );
        Ok(Self::new(rows, splices))
    }

    fn new(rows: Vec<HudRow>, splices: HashMap<u16, Splice>) -> Self {
        Self {
            rows: rows.into_iter().map(|row| Row { row, round: 0 }).collect(),
            splices,
        }
    }

    /// `FindEventMapping`: the first row carrying `message`, its next round-robin splice, and its choke group.
    /// A row with an empty range is a bad table entry and plays nothing.
    pub fn find(&mut self, message: u64) -> Option<Hit> {
        let row = self.rows.iter_mut().find(|r| r.row.message == message)?;
        let range = i32::from(row.row.last) - i32::from(row.row.first) + 1;
        if range <= 0 {
            return None;
        }
        let offset = i32::from(row.round) % range;
        row.round = row.round.wrapping_add(1);
        Some(Hit {
            splice: (i32::from(row.row.first) + offset) as u16,
            choke: row.row.choke,
        })
    }

    /// The playable source for a splice the table selected.
    pub fn source(&self, splice: u16) -> Option<CollisionSource> {
        self.splices.get(&splice).map(collision::splice_source)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use bp_runtime::TakedownKind as K;

    fn dispatch(kind: K, chain_count: i32, multiple_count: i32) -> bp_runtime::TakedownDispatch {
        bp_runtime::TakedownDispatch {
            kind,
            chain_count,
            multiple_count,
            takedown_camera: true,
            shutdown: false,
            instant: false,
        }
    }

    #[test]
    fn cgs_ids_match_the_retail_table() {
        // Values read from the BURNOUTGLOBALDATA HUD table (rows "TDGDGENERAL", "CRASHED", "POWPKWIN").
        assert_eq!(cgs_id("TDGdGeneral"), 0xbca9_d75b_aaaa_b100);
        assert_eq!(cgs_id("tdgdgeneral"), cgs_id("TDGDGENERAL"));
        assert_eq!(cgs_id("CRASHED"), 0x5bba_2b74_4f8c_0000);
        assert_eq!(cgs_id("POWPKWIN"), 0xa70a_5783_1a70_2000);
    }

    #[test]
    fn cgs_id_is_left_justified_and_truncates_at_twelve() {
        assert_eq!(cgs_id(""), 0);
        assert_eq!(cgs_id("A"), 13 * 40u64.pow(11));
        assert_eq!(cgs_id("ABCDEFGHIJKLMNOP"), cgs_id("ABCDEFGHIJKL"));
        assert_eq!(cgs_id("_"), 39 * 40u64.pow(11));
    }

    #[test]
    fn takedown_messages_follow_the_console_type_and_chain_rules() {
        assert_eq!(
            takedown_message(dispatch(K::Standard, 1, 1)),
            Some("TDGdGeneral")
        );
        assert_eq!(
            takedown_message(dispatch(K::HeadOn, 1, 1)),
            Some("TDGdGeneral")
        );
        assert_eq!(
            takedown_message(dispatch(K::TBone, 3, 1)),
            Some("TDGdTBone")
        );
        assert_eq!(
            takedown_message(dispatch(K::Grinding, 1, 1)),
            Some("TDGdGrind")
        );
        assert_eq!(
            takedown_message(dispatch(K::Vertical, 1, 1)),
            Some("TDGdVert")
        );
        assert_eq!(
            takedown_message(dispatch(K::TrafficCheck, 1, 1)),
            Some("TDGdTraffCh")
        );
        assert_eq!(
            takedown_message(dispatch(K::Revenge, 1, 1)),
            Some("TDGdRevenge")
        );
        assert_eq!(
            takedown_message(dispatch(K::IntoCar, 1, 1)),
            Some("TDGdCar")
        );
        assert_eq!(
            takedown_message(dispatch(K::IntoVan, 1, 1)),
            Some("TDGdVan")
        );
        assert_eq!(
            takedown_message(dispatch(K::IntoBus, 1, 1)),
            Some("TDGdBus")
        );
        // A standard chain uses its row; the row is clamped at ten (TDGdRow10).
        assert_eq!(
            takedown_message(dispatch(K::Standard, 2, 1)),
            Some("TDGdRow2")
        );
        assert_eq!(
            takedown_message(dispatch(K::Standard, 4, 1)),
            Some("TDGdRow4")
        );
        assert_eq!(
            takedown_message(dispatch(K::Standard, 40, 1)),
            Some("TDGdRow10")
        );
        // A chained non-standard takedown falls back to its type.
        assert_eq!(
            takedown_message(dispatch(K::TBone, 3, 1)),
            Some("TDGdTBone")
        );
        // Multiples and doubles have no sound in this table.
        assert_eq!(takedown_message(dispatch(K::Standard, 1, 2)), None);
        assert_eq!(takedown_message(dispatch(K::Double, 1, 1)), None);
    }

    #[test]
    fn retrigger_window_is_half_a_second_for_the_same_message_only() {
        let a = cgs_id("TDGdGeneral");
        let b = cgs_id("TDGdBus");
        assert!(is_retrigger(0.2, Some(a), a));
        assert!(!is_retrigger(0.5, Some(a), a));
        assert!(!is_retrigger(0.2, Some(a), b));
        assert!(!is_retrigger(0.0, None, a));
    }

    #[test]
    fn voices_steal_within_a_choke_group_and_prefer_idle_ones() {
        // Idle voice wins over a stolen one.
        assert_eq!(
            choose_voice(&[true, false, true], &[3, 0, 3], 3),
            (Some(1), vec![0, 2])
        );
        // Everything busy: the first voice of the group is stolen (and released).
        assert_eq!(
            choose_voice(&[true, true, true], &[0, 3, 3], 3),
            (Some(1), vec![1, 2])
        );
        // Everything busy with no matching group: nothing plays.
        assert_eq!(
            choose_voice(&[true, true, true], &[0, 0, 0], 0),
            (None, vec![])
        );
        // No group: an idle voice is used without releasing anything.
        assert_eq!(
            choose_voice(&[true, false, true], &[3, 3, 3], 0),
            (Some(1), vec![])
        );
        assert_eq!(choose_voice(&[], &[], 3), (None, vec![]));
    }

    #[test]
    fn round_robin_cycles_the_authored_splice_range() {
        let row = |message, first, last| HudRow {
            message,
            first,
            last,
            mixer: 3,
            choke: 2,
        };
        let mut bank = Bank::new(vec![row(7, 56, 58), row(8, 9, 8)], HashMap::new());
        let picks: Vec<u16> = (0..4).map(|_| bank.find(7).unwrap().splice).collect();
        assert_eq!(picks, vec![56, 57, 58, 56]);
        assert_eq!(bank.find(7).unwrap().choke, 2);
        // An empty range is a bad entry: silent.
        assert_eq!(bank.find(8), None);
        // Unknown messages are silent.
        assert_eq!(bank.find(42), None);
    }

    #[test]
    fn splice_round_robin_counter_wraps_at_a_byte_like_the_console() {
        // mau8RoundRobins is a u8: after 256 plays the modulo restarts from a zero counter.
        let rows = vec![HudRow {
            message: 1,
            first: 10,
            last: 12,
            mixer: 3,
            choke: 0,
        }];
        let mut bank = Bank::new(rows, HashMap::new());
        for n in 0..300usize {
            assert_eq!(
                bank.find(1).unwrap().splice as usize,
                10 + (n % 256) % 3,
                "play {n}"
            );
        }
    }

    /// Reads the real table when a retail install is present (`BP_TEST_INSTALL`, default the local copy).
    #[test]
    fn installed_hud_table_resolves_takedowns() {
        let root = std::env::var_os("BP_TEST_INSTALL")
            .map(std::path::PathBuf::from)
            .unwrap_or_else(|| "D:/Games/Burnout Paradise".into());
        let Ok(global) = catalog::resources(&root.join("SOUND/BURNOUTGLOBALDATA.BIN"), &[0x1c])
        else {
            eprintln!("no retail install at {}; skipping", root.display());
            return;
        };
        let rows = catalog::hud_rows(&global[0].data).unwrap();
        assert_eq!(rows.len(), 229);
        let general = rows
            .iter()
            .find(|r| r.message == cgs_id("TDGdGeneral"))
            .expect("takedown row");
        assert_eq!((general.first, general.last, general.choke), (56, 58, 3));
        assert!(rows.iter().any(|r| r.message == cgs_id("TDGdBus")));
        assert_eq!(
            rows.iter()
                .find(|r| r.message == cgs_id("CRASHED"))
                .map(|r| (r.first, r.last)),
            Some((4, 4))
        );
        let mut bank = Bank::new(rows, HashMap::new());
        assert_eq!(
            bank.find(cgs_id("TDGdGeneral")),
            Some(Hit {
                splice: 56,
                choke: 3
            })
        );
    }

    /// Decodes the real presentation bank when the decoder is available: every takedown row must resolve to a splice.
    #[test]
    fn installed_hud_bank_decodes_takedown_splices() {
        let root = std::env::var_os("BP_TEST_INSTALL")
            .map(std::path::PathBuf::from)
            .unwrap_or_else(|| "D:/Games/Burnout Paradise".into());
        if !root
            .join("SOUND/SPLICER/PRESENTATIONASSET.BUNDLE")
            .is_file()
        {
            eprintln!("no retail install at {}; skipping", root.display());
            return;
        }
        let decoder = Decoder::new(std::env::temp_dir().join("bp-hud-sound-test"));
        if !decoder.available() {
            eprintln!("no EA decoder; skipping HUD bank decode");
            return;
        }
        let mut bank = Bank::prepare(&root, &decoder).unwrap();
        for message in [
            "TDGdGeneral",
            "TDGdTBone",
            "TDGdRow2",
            "TDGdBus",
            "TDGdRevenge",
        ] {
            let hit = bank
                .find(cgs_id(message))
                .unwrap_or_else(|| panic!("{message} has no row"));
            let source = bank
                .source(hit.splice)
                .unwrap_or_else(|| panic!("{message} splice {} missing", hit.splice));
            let peak = source.take(4 * 44100).fold(0f32, |m, s| m.max(s.abs()));
            assert!(
                peak > 0.01,
                "{message} splice {} decodes silent",
                hit.splice
            );
        }
    }
}
