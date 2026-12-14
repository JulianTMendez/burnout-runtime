//! Keyboard rebinding. The keys the viewer reads were hard-coded (`lib.rs` driving block, `events.rs` header);
//! they are now the defaults of a table, and an optional JSON file replaces any of them.
//!
//! The action names follow the decomp's keyboard rows in `GameShared/GameClasses/System/Input/PC/CgsInputPadsPC.cpp`
//! (KA_BINDINGS :676, the KAI_KEYS_* rows :619-670 and :813-814), where the keyboard reaches the same EGameInputActions
//! ids as the pad. The viewer's extra keys (T for showtime, R for restart) keep the viewer's own names.
//!
//! File format: a JSON object mapping action names to a key name or a list of key names. Key names are winit
//! `KeyCode` variant names (`KeyW`, `ArrowUp`, `ShiftLeft`, `Space`, `Enter`, ...), matched case-insensitively. An action
//! given an empty list is unbound. Actions not in the file keep their defaults. Anything unreadable is reported in
//! `Loaded::warnings` and the default is kept, so a bad file never leaves the player without controls.
//!
//! Example:
//! `{ "accelerate": ["ArrowUp", "KeyW", "KeyI"], "handbrake": "ControlLeft", "boost": [] }`

use std::{
    collections::{HashMap, HashSet},
    path::Path,
};
use winit::keyboard::KeyCode;

/// A keyboard-driven control.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Action {
    Accelerate,
    Brake,
    SteerLeft,
    SteerRight,
    Handbrake,
    Boost,
    LookLeft,
    LookRight,
    LookBack,
    Reset,
    Restart,
    Accept,
    Cancel,
    Showtime,
    Speedbreaker,
    Rewind,
}

/// The table: action, file name, default keys. The order is the order a written template lists them in.
const DEFAULTS: &[(Action, &str, &[KeyCode])] = &[
    // driving: W/Up, S/Down, A/D or Left/Right, Space handbrake, LShift boost (CgsInputPadsPC.cpp:654-657, lib.rs:4812-4817)
    (
        Action::Accelerate,
        "accelerate",
        &[KeyCode::ArrowUp, KeyCode::KeyW],
    ),
    (Action::Brake, "brake", &[KeyCode::ArrowDown, KeyCode::KeyS]),
    (
        Action::SteerLeft,
        "steer_left",
        &[KeyCode::ArrowLeft, KeyCode::KeyA],
    ),
    (
        Action::SteerRight,
        "steer_right",
        &[KeyCode::ArrowRight, KeyCode::KeyD],
    ),
    (Action::Handbrake, "handbrake", &[KeyCode::Space]),
    (Action::Boost, "boost", &[KeyCode::ShiftLeft]),
    // camera: Q/E look, B look back (lib.rs:4918-4920; C++ 54/55 at CgsInputPadsPC.cpp:713-714 are the pad shoulders)
    (Action::LookLeft, "look_left", &[KeyCode::KeyQ]),
    (Action::LookRight, "look_right", &[KeyCode::KeyE]),
    (Action::LookBack, "look_back", &[KeyCode::KeyB]),
    // reset / restart: R (CgsInputPadsPC.cpp:723 RESET; events.rs header "restart: R")
    (Action::Reset, "reset", &[KeyCode::KeyR]),
    (Action::Restart, "restart", &[KeyCode::KeyR]),
    // menus and events: Enter/Space accept, Backspace cancel (events.rs header; CgsInputPadsPC.cpp:619-620)
    (
        Action::Accept,
        "accept",
        &[KeyCode::Enter, KeyCode::NumpadEnter, KeyCode::Space],
    ),
    (Action::Cancel, "cancel", &[KeyCode::Backspace]),
    // showtime: T (events.rs header)
    (Action::Showtime, "showtime", &[KeyCode::KeyT]),
    // NFS Most Wanted's speedbreaker (vehicle_sim::speedbreaker): P (the user's choice; X is the turn signal)
    (Action::Speedbreaker, "speedbreaker", &[KeyCode::KeyP]),
    // Forza-style time rewind: Y or Backspace (in addition to the on-screen Rewind button)
    (Action::Rewind, "rewind", &[KeyCode::KeyY, KeyCode::Backspace]),
];

impl Action {
    /// The name used in the bindings file.
    pub fn name(self) -> &'static str {
        DEFAULTS
            .iter()
            .find(|(a, _, _)| *a == self)
            .map_or("", |(_, n, _)| n)
    }

    /// Parse a file name (case-insensitive).
    pub fn from_name(name: &str) -> Option<Action> {
        DEFAULTS
            .iter()
            .find(|(_, n, _)| n.eq_ignore_ascii_case(name))
            .map(|(a, _, _)| *a)
    }
}

/// Every key name the bindings file accepts, one entry per winit `KeyCode` variant that a keyboard binding uses.
macro_rules! key_names {
    ($($key:ident),* $(,)?) => {
        &[ $( (stringify!($key), KeyCode::$key) ),* ]
    };
}

const KEY_NAMES: &[(&str, KeyCode)] = key_names!(
    KeyA,
    KeyB,
    KeyC,
    KeyD,
    KeyE,
    KeyF,
    KeyG,
    KeyH,
    KeyI,
    KeyJ,
    KeyK,
    KeyL,
    KeyM,
    KeyN,
    KeyO,
    KeyP,
    KeyQ,
    KeyR,
    KeyS,
    KeyT,
    KeyU,
    KeyV,
    KeyW,
    KeyX,
    KeyY,
    KeyZ,
    Digit0,
    Digit1,
    Digit2,
    Digit3,
    Digit4,
    Digit5,
    Digit6,
    Digit7,
    Digit8,
    Digit9,
    ArrowUp,
    ArrowDown,
    ArrowLeft,
    ArrowRight,
    Space,
    Enter,
    NumpadEnter,
    Backspace,
    Escape,
    Tab,
    ShiftLeft,
    ShiftRight,
    ControlLeft,
    ControlRight,
    AltLeft,
    AltRight,
    PageUp,
    PageDown,
    Home,
    End,
    Insert,
    Delete,
    Comma,
    Period,
    Slash,
    Semicolon,
    Quote,
    BracketLeft,
    BracketRight,
    Backslash,
    Minus,
    Equal,
    Backquote,
    F1,
    F2,
    F3,
    F4,
    F5,
    F6,
    F7,
    F8,
    F9,
    F10,
    F11,
    F12,
    Numpad0,
    Numpad1,
    Numpad2,
    Numpad3,
    Numpad4,
    Numpad5,
    Numpad6,
    Numpad7,
    Numpad8,
    Numpad9,
    NumpadAdd,
    NumpadSubtract,
    NumpadMultiply,
    NumpadDivide,
    NumpadDecimal,
);

/// The winit key for a file name (case-insensitive).
pub fn key_from_name(name: &str) -> Option<KeyCode> {
    KEY_NAMES
        .iter()
        .find(|(n, _)| n.eq_ignore_ascii_case(name))
        .map(|(_, k)| *k)
}

/// The file name of a key, if the bindings file can name it.
pub fn key_name(key: KeyCode) -> Option<&'static str> {
    KEY_NAMES.iter().find(|(_, k)| *k == key).map(|(n, _)| *n)
}

/// The keys bound to each action.
#[derive(Clone, Debug, PartialEq)]
pub struct Bindings {
    keys: HashMap<Action, Vec<KeyCode>>,
}

impl Default for Bindings {
    fn default() -> Self {
        Self {
            keys: DEFAULTS.iter().map(|(a, _, k)| (*a, k.to_vec())).collect(),
        }
    }
}

impl Bindings {
    /// The keys bound to `action`, in file order. Empty when unbound.
    pub fn keys(&self, action: Action) -> &[KeyCode] {
        self.keys.get(&action).map_or(&[], Vec::as_slice)
    }

    /// Whether any key bound to `action` is held.
    pub fn is_down(&self, action: Action, held: &HashSet<KeyCode>) -> bool {
        self.keys(action).iter().any(|k| held.contains(k))
    }

    /// Replace the keys bound to `action`.
    pub fn set(&mut self, action: Action, keys: Vec<KeyCode>) {
        self.keys.insert(action, keys);
    }

    /// The bindings as a JSON object with one entry per action, for writing a template the player can edit.
    pub fn to_json(&self) -> String {
        let mut map = serde_json::Map::new();
        for (action, name, _) in DEFAULTS {
            let names: Vec<serde_json::Value> = self
                .keys(*action)
                .iter()
                .filter_map(|k| key_name(*k))
                .map(|n| serde_json::Value::String(n.to_owned()))
                .collect();
            map.insert((*name).to_owned(), serde_json::Value::Array(names));
        }
        serde_json::to_string_pretty(&serde_json::Value::Object(map)).unwrap_or_default()
    }
}

/// The result of reading a bindings file: the bindings to use and what was wrong with the file.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Loaded {
    pub bindings: Bindings,
    pub warnings: Vec<String>,
}

/// Parse a bindings file's text. Errors keep the default for the affected action or, for a file that is not JSON
/// at all, the whole default set.
pub fn parse(text: &str) -> Loaded {
    let mut out = Loaded::default();
    let value: serde_json::Value = match serde_json::from_str(text) {
        Ok(v) => v,
        Err(e) => {
            out.warnings.push(format!(
                "bindings: not valid JSON ({e}); using the default keys"
            ));
            return out;
        }
    };
    let Some(object) = value.as_object() else {
        out.warnings.push(
            "bindings: the top level must be a JSON object; using the default keys".to_owned(),
        );
        return out;
    };
    for (name, entry) in object {
        let Some(action) = Action::from_name(name) else {
            out.warnings
                .push(format!("bindings: unknown action \"{name}\" ignored"));
            continue;
        };
        let items: Vec<&serde_json::Value> = match entry {
            serde_json::Value::Array(items) => items.iter().collect(),
            other => vec![other],
        };
        let mut keys = Vec::new();
        for item in items {
            let Some(key_text) = item.as_str() else {
                out.warnings
                    .push(format!("bindings: \"{name}\" expects key names as strings"));
                continue;
            };
            match key_from_name(key_text) {
                Some(key) => {
                    if !keys.contains(&key) {
                        keys.push(key);
                    }
                }
                None => out.warnings.push(format!(
                    "bindings: unknown key \"{key_text}\" for \"{name}\" ignored"
                )),
            }
        }
        out.bindings.set(action, keys);
    }
    out
}

/// Read a bindings file. A missing file is not an error: the defaults are used silently.
pub fn load(path: &Path) -> Loaded {
    match std::fs::read_to_string(path) {
        Ok(text) => parse(&text),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Loaded::default(),
        Err(e) => Loaded {
            bindings: Bindings::default(),
            warnings: vec![format!(
                "bindings: cannot read {}: {e}; using the default keys",
                path.display()
            )],
        },
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn defaults_are_the_keys_the_viewer_read_before() {
        let b = Bindings::default();
        assert_eq!(
            b.keys(Action::Accelerate),
            &[KeyCode::ArrowUp, KeyCode::KeyW]
        );
        assert_eq!(b.keys(Action::Brake), &[KeyCode::ArrowDown, KeyCode::KeyS]);
        assert_eq!(
            b.keys(Action::SteerLeft),
            &[KeyCode::ArrowLeft, KeyCode::KeyA]
        );
        assert_eq!(
            b.keys(Action::SteerRight),
            &[KeyCode::ArrowRight, KeyCode::KeyD]
        );
        assert_eq!(b.keys(Action::Handbrake), &[KeyCode::Space]);
        assert_eq!(b.keys(Action::Boost), &[KeyCode::ShiftLeft]);
        assert_eq!(b.keys(Action::LookLeft), &[KeyCode::KeyQ]);
        assert_eq!(b.keys(Action::LookRight), &[KeyCode::KeyE]);
        assert_eq!(b.keys(Action::LookBack), &[KeyCode::KeyB]);
        assert_eq!(b.keys(Action::Reset), &[KeyCode::KeyR]);
        assert_eq!(
            b.keys(Action::Accept),
            &[KeyCode::Enter, KeyCode::NumpadEnter, KeyCode::Space]
        );
        assert_eq!(b.keys(Action::Cancel), &[KeyCode::Backspace]);
        assert_eq!(b.keys(Action::Showtime), &[KeyCode::KeyT]);
    }

    #[test]
    fn every_action_has_a_unique_name_and_round_trips() {
        for (action, name, _) in DEFAULTS {
            assert_eq!(Action::from_name(name), Some(*action));
            assert_eq!(action.name(), *name);
        }
        let names: HashSet<&str> = DEFAULTS.iter().map(|(_, n, _)| *n).collect();
        assert_eq!(names.len(), DEFAULTS.len());
        assert_eq!(Action::from_name("ACCELERATE"), Some(Action::Accelerate));
        assert_eq!(Action::from_name("nope"), None);
    }

    #[test]
    fn key_names_parse_and_print() {
        assert_eq!(key_from_name("KeyW"), Some(KeyCode::KeyW));
        assert_eq!(key_from_name("arrowup"), Some(KeyCode::ArrowUp));
        assert_eq!(key_from_name("ShiftLeft"), Some(KeyCode::ShiftLeft));
        assert_eq!(key_from_name("NotAKey"), None);
        assert_eq!(key_name(KeyCode::Space), Some("Space"));
        assert_eq!(key_name(KeyCode::KeyR), Some("KeyR"));
    }

    #[test]
    fn override_replaces_only_named_actions() {
        let l = parse(r#"{ "accelerate": ["KeyI", "ArrowUp"], "handbrake": "ControlLeft" }"#);
        assert!(l.warnings.is_empty(), "{:?}", l.warnings);
        assert_eq!(
            l.bindings.keys(Action::Accelerate),
            &[KeyCode::KeyI, KeyCode::ArrowUp]
        );
        assert_eq!(l.bindings.keys(Action::Handbrake), &[KeyCode::ControlLeft]);
        assert_eq!(
            l.bindings.keys(Action::Brake),
            Bindings::default().keys(Action::Brake)
        );
    }

    #[test]
    fn empty_list_unbinds_an_action() {
        let l = parse(r#"{ "boost": [] }"#);
        assert!(l.bindings.keys(Action::Boost).is_empty());
        let mut held = HashSet::new();
        held.insert(KeyCode::ShiftLeft);
        assert!(!l.bindings.is_down(Action::Boost, &held));
    }

    #[test]
    fn bad_entries_warn_and_keep_going() {
        let l = parse(r#"{ "bogus": "KeyW", "brake": ["NotAKey", "KeyS"], "reset": 7 }"#);
        assert_eq!(l.warnings.len(), 3, "{:?}", l.warnings);
        assert_eq!(l.bindings.keys(Action::Brake), &[KeyCode::KeyS]);
        assert!(l.bindings.keys(Action::Reset).is_empty());
    }

    #[test]
    fn not_json_or_wrong_shape_falls_back_to_defaults() {
        let bad = parse("{ not json");
        assert_eq!(bad.bindings, Bindings::default());
        assert_eq!(bad.warnings.len(), 1);
        let shape = parse("[1, 2]");
        assert_eq!(shape.bindings, Bindings::default());
        assert_eq!(shape.warnings.len(), 1);
    }

    #[test]
    fn written_template_parses_back_to_the_same_bindings() {
        let defaults = Bindings::default();
        let back = parse(&defaults.to_json());
        assert!(back.warnings.is_empty(), "{:?}", back.warnings);
        assert_eq!(back.bindings, defaults);
    }

    #[test]
    fn missing_file_is_silent_defaults() {
        let path = std::env::temp_dir().join("bp_viewer_bindings_missing_test.json");
        let _ = std::fs::remove_file(&path);
        let l = load(&path);
        assert!(l.warnings.is_empty());
        assert_eq!(l.bindings, Bindings::default());
    }

    #[test]
    fn is_down_checks_any_bound_key() {
        let b = Bindings::default();
        let mut held = HashSet::new();
        assert!(!b.is_down(Action::Accelerate, &held));
        held.insert(KeyCode::KeyW);
        assert!(b.is_down(Action::Accelerate, &held));
    }
}
