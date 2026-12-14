//! Gamepad input and controller rumble, ported from the decomp's pad path.
//!
//! Input. The XInput record is turned into the 28 raw controls the console publishes
//! (`GameShared/GameClasses/System/Input/PC/CgsInputPadsPC.cpp` FillPadRawControls, :569), walked through
//! the console mapping table with the PC RESET override (KA_DEFAULT_GAME_INPUT_MAPPING :427,
//! KA_PC_PAD_OVERRIDES :492, GetPcPadMapping :502). Every action takes the MAX of the controls bound to it,
//! as the InputPads::Update walk does. Dead zones are the device curves in the same file (:218-222, ApplyStickDeadzone
//! :227, NormaliseThumb :250, NormaliseTrigger :260). The action held test is `!(value < 0.1)`
//! (KF_ACTION_DOWN_THRESHOLD, :218; the status pass is around :1395-1400).
//!
//! Rumble. `GameState/RumbleManager/BrnRumbleManager.cpp` queues jolts: OnVehicleAggressorImpact (:725) builds
//! the impact envelope, BridgeRumbleToInput (:804) drains the queue once per update step, and PlayJolt (:966)
//! appends with AddEventSafe into a 4-entry queue (a full queue drops the request, as on the console).
//! `GameShared/GameClasses/System/Input/CgsInputPads.cpp` plays those requests into two jolt slots per pad
//! (PlayJoltEvent :261), evaluates the ADSR envelope (UpdateJoltEnvelope :221) and mixes the two motors
//! (UpdatePadRumble :487). The motor levels are then what the pad is told to do; here they drive gilrs
//! force feedback (`backend` below). Rumble surfaces (the per-wheel road rumble) are not ported.
//!
//! Android: the pure part compiles everywhere. The `backend` module (gilrs) is excluded on Android, so
//! Android gets no gamepad or force feedback from this module (see the report for the vibrator route).

use bp_runtime::HapticFeedback;

/// EGameInputActions ids (`GameSource/Input/GameInputActions.h`). Only the ids the viewer reads are named.
pub mod action {
    pub const ACCELERATE: usize = 0;
    pub const BRAKE: usize = 1;
    pub const HANDBRAKE: usize = 2;
    pub const BOOST: usize = 3;
    pub const CRASHBREAKER: usize = 4;
    pub const CHANGEVIEW: usize = 5;
    pub const LOOKBACK: usize = 6;
    pub const RESET: usize = 7;
    pub const START: usize = 8;
    pub const DIRTY_TRICK: usize = 11;
    pub const SCREENSHOT: usize = 12;
    pub const HORN: usize = 13;
    pub const GUI_DPAD_UP: usize = 37;
    pub const GUI_DPAD_DOWN: usize = 38;
    pub const GUI_DPAD_LEFT: usize = 39;
    pub const GUI_DPAD_RIGHT: usize = 40;
    pub const GUI_UP: usize = 41;
    pub const GUI_DOWN: usize = 42;
    pub const GUI_LEFT: usize = 43;
    pub const GUI_RIGHT: usize = 44;
    pub const GUI_START: usize = 45;
    pub const GUI_BACK: usize = 46;
    pub const GUI_SELECT: usize = 49;
    pub const GUI_CANCEL: usize = 50;
    pub const GUI_LSHOULDER: usize = 54;
    pub const GUI_RSHOULDER: usize = 55;
    pub const GUI_LTRIGGER: usize = 56;
    pub const GUI_RTRIGGER: usize = 57;
    /// E_GAMEINPUTACTIONS_COUNT
    pub const COUNT: usize = 61;
}

/// EPadButton controls (`KU_NUM_PAD_CONTROLS`, CgsInputPadsPC.cpp:424).
pub const NUM_PAD_CONTROLS: usize = 28;
/// Action slots per control (`KU_MAPPING_SLOTS`, CgsInputPadsPC.cpp:425).
pub const MAPPING_SLOTS: usize = 4;
/// control -> up to four action ids, -1 = empty.
pub type PadMapping = [[i8; MAPPING_SLOTS]; NUM_PAD_CONTROLS];

/// KA_DEFAULT_GAME_INPUT_MAPPING (CgsInputPadsPC.cpp:427-455): the console table, transcribed verbatim.
/// Rows 24..27 are wheel-only and always read 0 on a pad, so they never fire.
pub const CONSOLE_MAPPING: PadMapping = [
    [37, 41, 58, 14], // 0 UP
    [38, 42, 60, 15], // 1 DOWN
    [39, 43, 59, 16], // 2 LEFT
    [40, 44, -1, 17], // 3 RIGHT
    [8, 45, -1, -1],  // 4 START
    [50, 46, -1, 36], // 5 SELECT (Back)
    [13, 47, -1, 34], // 6 LTHUMB (L3)
    [12, 48, -1, 35], // 7 RTHUMB (R3)
    [3, 49, -1, 19],  // 8 CROSS (A)
    [11, 53, 50, 21], // 9 CIRCLE (B)
    [2, 51, -1, 20],  // 10 SQUARE (X)
    [5, 52, -1, 18],  // 11 TRIANGLE (Y)
    [6, 54, -1, 24],  // 12 L1
    [7, 55, -1, 25],  // 13 R1
    [1, 56, -1, 22],  // 14 L2 (left trigger)
    [0, 57, -1, 23],  // 15 R2 (right trigger)
    [-1, 41, -1, 26], // 16 left stick up
    [-1, 42, -1, 27], // 17 left stick down
    [-1, 43, -1, 28], // 18 left stick left
    [-1, 44, -1, 29], // 19 left stick right
    [-1, -1, -1, 30], // 20 right stick up
    [-1, -1, -1, 31], // 21 right stick down
    [-1, -1, -1, 32], // 22 right stick left
    [-1, -1, -1, 33], // 23 right stick right
    [0, 41, -1, 30],  // 24 wheel accelerator (pad writes 0)
    [1, 42, -1, 31],  // 25 wheel brake (pad writes 0)
    [-1, 43, -1, 32], // 26 wheel left paddle (pad writes 0)
    [-1, 44, -1, 33], // 27 wheel right paddle (pad writes 0)
];

/// KA_PC_PAD_OVERRIDES (CgsInputPadsPC.cpp:492): (control, action to unbind, action to bind in first free slot).
/// RESET leaves R1 and joins L3 beside HORN, so the pad's reset is L3 (the keyboard's R key is unchanged).
const PC_OVERRIDES: [(usize, i8, i8); 2] = [(13, 7, -1), (6, -1, 7)];

/// CONSOLE_MAPPING with PC_OVERRIDES applied (GetPcPadMapping, CgsInputPadsPC.cpp:502).
pub fn pc_mapping() -> PadMapping {
    let mut m = CONSOLE_MAPPING;
    for (control, remove, add) in PC_OVERRIDES {
        let row = &mut m[control];
        if remove >= 0 {
            for slot in row.iter_mut() {
                if *slot == remove {
                    *slot = -1;
                }
            }
        }
        if add >= 0 {
            for slot in row.iter_mut() {
                if *slot == add {
                    break;
                }
                if *slot == -1 {
                    *slot = add;
                    break;
                }
            }
        }
    }
    m
}

/// KF_ACTION_DOWN_THRESHOLD (CgsInputPadsPC.cpp:218): an action is held unless its level is below 0.1.
pub fn action_held(level: f32) -> bool {
    !(level < 0.1)
}

/// ApplyStickDeadzone (CgsInputPadsPC.cpp:227): saturation 0.9 (:221), deadzone 0.2 (:222). Sign preserving.
/// `raw` is the stick deflection in [-1, 1] (XInput thumb / 32767, or gilrs' axis value).
pub fn stick_deadzone(raw: f32) -> f32 {
    const SATURATION: f32 = 0.9;
    const DEADZONE: f32 = 0.2;
    if raw.is_nan() {
        return 0.0;
    }
    if raw <= 0.0 {
        let r = raw.max(-SATURATION);
        let over = DEADZONE + r;
        if over <= 0.0 {
            over / (SATURATION - DEADZONE)
        } else {
            0.0
        }
    } else {
        let r = raw.min(SATURATION);
        let over = r - DEADZONE;
        if over >= 0.0 {
            over / (SATURATION - DEADZONE)
        } else {
            0.0
        }
    }
}

/// NormaliseTrigger (CgsInputPadsPC.cpp:260): saturation 0.9 (:219), deadzone 0.1 (:220). `raw` in [0, 1].
pub fn trigger_deadzone(raw: f32) -> f32 {
    const SATURATION: f32 = 0.9;
    const DEADZONE: f32 = 0.1;
    if raw.is_nan() {
        return 0.0;
    }
    let v = raw.min(SATURATION);
    let over = v - DEADZONE;
    if over >= 0.0 {
        over / (SATURATION - DEADZONE)
    } else {
        0.0
    }
}

/// A pad as the console reads it: the 14 wButtons controls in control order (0 UP, 1 DOWN, 2 LEFT, 3 RIGHT,
/// 4 START, 5 SELECT, 6 LTHUMB, 7 RTHUMB, 8 A, 9 B, 10 X, 11 Y, 12 LB, 13 RB), triggers in [0, 1], sticks in
/// [-1, 1] with +y up.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PadState {
    pub buttons: [bool; 14],
    pub left_trigger: f32,
    pub right_trigger: f32,
    pub left_stick: [f32; 2],
    pub right_stick: [f32; 2],
}

/// FillPadRawControls (CgsInputPadsPC.cpp:569): the 28 raw control levels for one pad.
pub fn raw_controls(p: &PadState) -> [f32; NUM_PAD_CONTROLS] {
    let mut c = [0.0f32; NUM_PAD_CONTROLS];
    for (i, down) in p.buttons.iter().enumerate() {
        if *down {
            c[i] = 1.0;
        }
    }
    c[14] = trigger_deadzone(p.left_trigger);
    c[15] = trigger_deadzone(p.right_trigger);

    // The sticks are one-sided controls: the sign test is on the raw deflection and the curve magnitude is kept
    // on that half (CgsInputPadsPC.cpp:598-604).
    let (lx, ly) = (p.left_stick[0], p.left_stick[1]);
    let (rx, ry) = (p.right_stick[0], p.right_stick[1]);
    let (lxc, lyc) = (stick_deadzone(lx), stick_deadzone(ly));
    let (rxc, ryc) = (stick_deadzone(rx), stick_deadzone(ry));
    if ly > 0.0 {
        c[16] = lyc;
    } else {
        c[17] = -lyc;
    }
    if lx > 0.0 {
        c[19] = lxc;
    } else {
        c[18] = -lxc;
    }
    if ry > 0.0 {
        c[20] = ryc;
    } else {
        c[21] = -ryc;
    }
    if rx > 0.0 {
        c[23] = rxc;
    } else {
        c[22] = -rxc;
    }
    c
}

/// The InputPads::Update walk (CgsInputPadsPC.cpp, the nested control/slot loops): each action takes the MAX of
/// the controls bound to it. Actions outside `0..ACTION_COUNT` (the -1 empty slots) are skipped.
pub fn resolve_actions(
    raw: &[f32; NUM_PAD_CONTROLS],
    mapping: &PadMapping,
) -> [f32; action::COUNT] {
    let mut levels = [0.0f32; action::COUNT];
    for (control, row) in mapping.iter().enumerate() {
        let v = raw[control];
        for &slot in row {
            if slot < 0 || slot as usize >= action::COUNT {
                continue;
            }
            let a = slot as usize;
            if v > levels[a] {
                levels[a] = v;
            }
        }
    }
    levels
}

/// One frame of pad input, already through the console mapping and dead zones.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PadFrame {
    /// A gamepad is connected and was read this frame.
    pub connected: bool,
    /// Level of every action (index = EGameInputActions id). Analogue for the triggers.
    pub actions: [f32; action::COUNT],
    /// Left stick X after the console curve, -1 left .. 1 right. Sum with keyboard steering and clamp.
    pub steer: f32,
}

impl Default for PadFrame {
    fn default() -> Self {
        Self {
            connected: false,
            actions: [0.0; action::COUNT],
            steer: 0.0,
        }
    }
}

impl PadFrame {
    /// Throttle: the right trigger (ACCELERATE), 0..1 after the dead zone.
    pub fn throttle(&self) -> f32 {
        self.actions[action::ACCELERATE]
    }
    /// Brake / reverse: the left trigger (BRAKE), 0..1 after the dead zone.
    pub fn brake(&self) -> f32 {
        self.actions[action::BRAKE]
    }
    pub fn handbrake(&self) -> bool {
        action_held(self.actions[action::HANDBRAKE])
    }
    pub fn boost(&self) -> bool {
        action_held(self.actions[action::BOOST])
    }
    /// Whether an action is held by the pad.
    pub fn held(&self, a: usize) -> bool {
        action_held(self.actions[a])
    }
}

/// The steering the console sums onto one stick: keyboard and pad are added, then clamped (InputPads::FillRawData).
pub fn merge_steer(keyboard: f32, pad: f32) -> f32 {
    (keyboard + pad).clamp(-1.0, 1.0)
}

/// Every action level is the MAX over the devices bound to it (the keyboard is a device of its own).
pub fn merge_level(keyboard: f32, pad: f32) -> f32 {
    keyboard.max(pad)
}

/// Build the frame for one pad state with a given mapping.
pub fn pad_frame(state: &PadState, mapping: &PadMapping) -> PadFrame {
    let raw = raw_controls(state);
    PadFrame {
        connected: true,
        actions: resolve_actions(&raw, mapping),
        steer: stick_deadzone(state.left_stick[0]),
    }
}

// ---------------------------------------------------------------------------------------------------------------
// Rumble
// ---------------------------------------------------------------------------------------------------------------

/// JoltEnvelope (CgsInputModuleIO.h): ADSR in seconds and two levels.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct JoltEnvelope {
    pub attack: f32,
    pub decay: f32,
    pub sustain: f32,
    pub release: f32,
    /// mfPeakSpeedValue: the level through the attack.
    pub peak: f32,
    /// mfSustainSpeedValue: the level through the sustain.
    pub sustain_level: f32,
}

/// JoltEffect: the low-frequency (left, strong) and high-frequency (right, weak) motor envelopes.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct JoltEffect {
    pub low: JoltEnvelope,
    pub high: JoltEnvelope,
}

/// Priorities of the producers (BrnRumbleManager.cpp:69-72).
pub const KN_RUMBLE_IMPACT_PRIORITY: i32 = 1000;
pub const KN_RUMBLE_VEHICLE_IMPACT_PRIORITY: i32 = 1001;
pub const KN_LANDING_RUMBLE_PRIORITY: i32 = 1002;
pub const KN_CRASH_RUMBLE_PRIORITY: i32 = 1010;

/// Queue capacity of mPlayJoltEffectEventQueue (BrnRumbleManager.h:142, EventQueue<..., 4>).
pub const JOLT_QUEUE_CAPACITY: usize = 4;
/// Jolt slots per pad (CgsInputPads.h:35, KU_MAX_NUMBER_OF_JOLT_EFFECTS).
pub const JOLT_SLOTS: usize = 2;

/// GetTotalJoltEnvelopeDuration (CgsInputPads.cpp:25): attack + decay + sustain + release, summed in that order.
pub fn envelope_duration(e: &JoltEnvelope) -> f32 {
    ((e.release + e.sustain) + e.decay) + e.attack
}

/// GetTotalJoltDuration (CgsInputPads.cpp:36): the longer of the two envelopes.
pub fn effect_duration(effect: &JoltEffect) -> f32 {
    let low = envelope_duration(&effect.low);
    let high = envelope_duration(&effect.high);
    if low > high {
        low
    } else {
        high
    }
}

/// UpdateJoltEnvelope (CgsInputPads.cpp:221): the envelope level at time `t`. The two lerps are single fused
/// multiply-adds on the console (`std::fmaf` there, `mul_add` here).
pub fn envelope_at(e: &JoltEnvelope, t: f32) -> f32 {
    let (attack, decay, sustain, release) = (e.attack, e.decay, e.sustain, e.release);
    let (peak, level) = (e.peak, e.sustain_level);
    if t < attack {
        return peak;
    }
    if t < decay + attack {
        return ((t - attack) / decay).mul_add(level - peak, peak);
    }
    let sustain_end = (sustain + decay) + attack;
    if t < sustain_end {
        return level;
    }
    if !(t < ((release + sustain) + decay) + attack) {
        return 0.0;
    }
    ((t - sustain_end) / release).mul_add(-level, level)
}

/// A jolt request as BrnRumbleManager queues it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JoltRequest {
    pub priority: i32,
    pub effect: JoltEffect,
}

/// mPlayJoltEffectEventQueue. `play` is PlayJolt (AddEventSafe: a full queue drops the request); `drain` is the
/// queue hand-off of BridgeRumbleToInput (:804), which empties it once per update step.
#[derive(Debug, Default)]
pub struct JoltQueue {
    items: Vec<JoltRequest>,
}

impl JoltQueue {
    pub fn play(&mut self, req: JoltRequest) -> bool {
        if self.items.len() >= JOLT_QUEUE_CAPACITY {
            return false;
        }
        self.items.push(req);
        true
    }
    pub fn drain(&mut self) -> Vec<JoltRequest> {
        std::mem::take(&mut self.items)
    }
    pub fn len(&self) -> usize {
        self.items.len()
    }
    pub fn is_empty(&self) -> bool {
        self.items.is_empty()
    }
}

/// One jolt slot. An empty slot has priority -1 on the console.
#[derive(Clone, Copy, Debug)]
struct JoltSlot {
    priority: i32,
    time: f32,
    effect: JoltEffect,
}

/// The pad-side jolt table and motor mix: PlayJoltEvent (CgsInputPads.cpp:261) and UpdatePadRumble (:487), jolts only.
#[derive(Debug)]
pub struct PadRumble {
    slots: [Option<JoltSlot>; JOLT_SLOTS],
    /// mbRumblePaused (+0x10D0): the motors stay stopped and no effect advances.
    pub paused: bool,
}

impl Default for PadRumble {
    fn default() -> Self {
        Self {
            slots: [None; JOLT_SLOTS],
            paused: false,
        }
    }
}

impl PadRumble {
    /// Store a request in the first slot whose priority it outranks (`while (new <= slot) ++i`). When no slot
    /// qualifies the request is dropped, as on the console.
    pub fn play(&mut self, req: JoltRequest) -> bool {
        let index = self
            .slots
            .iter()
            .position(|s| req.priority > s.map_or(-1, |s| s.priority));
        match index {
            Some(i) => {
                self.slots[i] = Some(JoltSlot {
                    priority: req.priority,
                    time: 0.0,
                    effect: req.effect,
                });
                true
            }
            None => false,
        }
    }

    /// Advance one frame by `dt` seconds and return the (low, high) motor levels in [0, 1].
    /// Each slot contributes the larger of its current envelope values; a slot whose time passes the total
    /// duration is cleared (UpdatePadRumble's expiry).
    pub fn update(&mut self, dt: f32) -> (f32, f32) {
        let mut left = 0.0f32;
        let mut right = 0.0f32;
        if self.paused {
            return (0.0, 0.0);
        }
        for slot in self.slots.iter_mut() {
            let Some(s) = slot else { continue };
            if s.priority <= 0 {
                continue;
            }
            let low = envelope_at(&s.effect.low, s.time);
            let high = envelope_at(&s.effect.high, s.time);
            if left < low {
                left = low;
            }
            if right < high {
                right = high;
            }
            s.time += dt;
            if s.time > effect_duration(&s.effect) {
                *slot = None;
            }
        }
        (left.clamp(0.0, 1.0), right.clamp(0.0, 1.0))
    }
}

/// The impact jolt of OnVehicleAggressorImpact (BrnRumbleManager.cpp:735-760): kJoltEffect with the low lane
/// `{0, 0, 0.5, 0.2, 0.1, 0.2}` and the high lane zero, the low lanes sustain time, peak and sustain level scaled
/// by the impact volume (the tail at :~790). Volume is clamped to [0, 1].
pub fn impact_jolt(volume: f32) -> JoltEffect {
    let v = volume.clamp(0.0, 1.0);
    JoltEffect {
        low: JoltEnvelope {
            attack: 0.0,
            decay: 0.0,
            sustain: 0.5 * v,
            release: 0.2,
            peak: 0.1 * v,
            sustain_level: 0.2 * v,
        },
        high: JoltEnvelope::default(),
    }
}

/// Map one bp_runtime haptic request to a jolt request, or None when it has no volume (the console queues nothing
/// at zero volume, BrnRumbleManager.cpp:759). The haptic's `intensity` is the impact volume; its `seconds` is not
/// used, because the retail duration is owned by the envelope. Priority is the vehicle-impact producer (1001).
pub fn haptic_request(h: &HapticFeedback) -> Option<JoltRequest> {
    if !(h.intensity > 0.0) {
        return None;
    }
    Some(JoltRequest {
        priority: KN_RUMBLE_VEHICLE_IMPACT_PRIORITY,
        effect: impact_jolt(h.intensity),
    })
}

/// XInput motor word: a level in [0, 1] as 0..=65535.
pub fn motor_word(level: f32) -> u16 {
    (level.clamp(0.0, 1.0) * 65535.0).round() as u16
}

/// The viewer's pad: the gilrs backend on desktop, nothing on Android (no backend there).
#[derive(Default)]
pub struct Pad {
    #[cfg(not(target_os = "android"))]
    backend: Option<backend::PadBackend>,
    /// This frame's read.
    pub frame: PadFrame,
}

impl Pad {
    pub fn new() -> Self {
        #[cfg(not(target_os = "android"))]
        {
            let backend = backend::PadBackend::new()
                .map_err(|e| tracing::warn!("gamepad unavailable: {e:#}"))
                .ok();
            Self {
                backend,
                frame: PadFrame::default(),
            }
        }
        #[cfg(target_os = "android")]
        Self::default()
    }

    /// Read the pad for this frame.
    pub fn poll(&mut self) {
        #[cfg(not(target_os = "android"))]
        if let Some(b) = self.backend.as_mut() {
            self.frame = b.poll();
        }
    }

    /// Feed the game's haptic requests (`World::drain_haptics`) and advance the rumble envelopes by `dt`.
    pub fn rumble(&mut self, haptics: impl Iterator<Item = HapticFeedback>, dt: f32, paused: bool) {
        #[cfg(not(target_os = "android"))]
        if let Some(b) = self.backend.as_mut() {
            for h in haptics {
                b.queue_haptic(&h);
            }
            b.update_rumble(dt, paused);
            return;
        }
        let _ = (haptics.count(), dt, paused);
    }
}

#[cfg(not(target_os = "android"))]
pub mod backend {
    //! gilrs: polls the first connected gamepad and drives its force feedback. Desktop only.

    use super::*;
    use gilrs::ff::{
        BaseEffect, BaseEffectType, Effect, EffectBuilder, Envelope, Repeat, Replay, Ticks,
    };
    use gilrs::{Axis, Button, GamepadId, Gilrs};

    pub struct PadBackend {
        gilrs: Gilrs,
        mapping: PadMapping,
        pad: Option<GamepadId>,
        queue: JoltQueue,
        rumble: PadRumble,
        effect: Option<Effect>,
        last_motors: (u16, u16),
    }

    impl PadBackend {
        pub fn new() -> anyhow::Result<Self> {
            let gilrs = Gilrs::new().map_err(|e| anyhow::anyhow!("gilrs: {e}"))?;
            Ok(Self {
                gilrs,
                mapping: pc_mapping(),
                pad: None,
                queue: JoltQueue::default(),
                rumble: PadRumble::default(),
                effect: None,
                last_motors: (0, 0),
            })
        }

        /// Read the first connected gamepad. Call once per frame; returns an idle frame when none is connected.
        pub fn poll(&mut self) -> PadFrame {
            while self.gilrs.next_event().is_some() {}
            let found = self
                .gilrs
                .gamepads()
                .next()
                .map(|(id, pad)| (id, read_state(&pad)));
            match found {
                Some((id, state)) => {
                    self.pad = Some(id);
                    pad_frame(&state, &self.mapping)
                }
                None => {
                    self.pad = None;
                    PadFrame::default()
                }
            }
        }

        /// Queue a haptic request from the game (`bp_runtime` drain_haptics), as PlayJolt does.
        pub fn queue_haptic(&mut self, h: &HapticFeedback) {
            if let Some(req) = haptic_request(h) {
                self.queue.play(req);
            }
        }

        /// One update step: hand the queue to the pad (BridgeRumbleToInput, then PlayJoltEvent), advance the
        /// envelopes by `dt`, and push the motor levels to force feedback.
        pub fn update_rumble(&mut self, dt: f32, paused: bool) {
            self.rumble.paused = paused;
            for req in self.queue.drain() {
                self.rumble.play(req);
            }
            let (left, right) = self.rumble.update(dt);
            self.set_motors(motor_word(left), motor_word(right));
        }

        fn set_motors(&mut self, left: u16, right: u16) {
            if (left, right) == self.last_motors {
                return;
            }
            self.last_motors = (left, right);
            if let Some(old) = self.effect.take() {
                let _ = old.stop();
            }
            if left == 0 && right == 0 {
                return;
            }
            let Some(id) = self.pad else { return };
            let replay = Replay {
                after: Ticks::from_ms(0),
                play_for: Ticks::from_ms(100),
                with_delay: Ticks::from_ms(0),
            };
            let envelope = Envelope {
                attack_length: Ticks::from_ms(0),
                attack_level: 1.0,
                fade_length: Ticks::from_ms(0),
                fade_level: 1.0,
            };
            let mut builder = EffectBuilder::new();
            if left > 0 {
                builder.add_effect(BaseEffect {
                    kind: BaseEffectType::Strong { magnitude: left },
                    scheduling: replay,
                    envelope,
                });
            }
            if right > 0 {
                builder.add_effect(BaseEffect {
                    kind: BaseEffectType::Weak { magnitude: right },
                    scheduling: replay,
                    envelope,
                });
            }
            match builder
                .gamepads(&[id])
                .repeat(Repeat::Infinitely)
                .finish(&mut self.gilrs)
            {
                Ok(effect) => {
                    if effect.play().is_ok() {
                        self.effect = Some(effect);
                    }
                }
                Err(e) => tracing::debug!("gamepad force feedback unavailable: {e}"),
            }
        }
    }

    impl Drop for PadBackend {
        fn drop(&mut self) {
            if let Some(effect) = self.effect.take() {
                let _ = effect.stop();
            }
        }
    }

    fn read_state(pad: &gilrs::Gamepad<'_>) -> PadState {
        let b = |button: Button| pad.is_pressed(button);
        PadState {
            buttons: [
                b(Button::DPadUp),
                b(Button::DPadDown),
                b(Button::DPadLeft),
                b(Button::DPadRight),
                b(Button::Start),
                b(Button::Select),
                b(Button::LeftThumb),
                b(Button::RightThumb),
                b(Button::South),
                b(Button::East),
                b(Button::West),
                b(Button::North),
                b(Button::LeftTrigger),
                b(Button::RightTrigger),
            ],
            left_trigger: pad
                .button_data(Button::LeftTrigger2)
                .map_or(0.0, |d| d.value()),
            right_trigger: pad
                .button_data(Button::RightTrigger2)
                .map_or(0.0, |d| d.value()),
            left_stick: [pad.value(Axis::LeftStickX), pad.value(Axis::LeftStickY)],
            right_stick: [pad.value(Axis::RightStickX), pad.value(Axis::RightStickY)],
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f32, b: f32) -> bool {
        (a - b).abs() < 1e-5
    }

    #[test]
    fn stick_deadzone_matches_console_curve() {
        assert_eq!(stick_deadzone(0.0), 0.0);
        assert_eq!(stick_deadzone(0.2), 0.0);
        assert_eq!(stick_deadzone(-0.2), 0.0);
        assert!(close(stick_deadzone(0.55), 0.5));
        assert!(close(stick_deadzone(-0.55), -0.5));
        assert!(close(stick_deadzone(0.9), 1.0));
        assert!(close(stick_deadzone(1.0), 1.0));
        assert!(close(stick_deadzone(-1.0), -1.0));
        assert_eq!(stick_deadzone(f32::NAN), 0.0);
    }

    #[test]
    fn trigger_deadzone_matches_console_curve() {
        assert_eq!(trigger_deadzone(0.0), 0.0);
        assert_eq!(trigger_deadzone(0.1), 0.0);
        assert!(close(trigger_deadzone(0.5), 0.5));
        assert!(close(trigger_deadzone(0.9), 1.0));
        assert!(close(trigger_deadzone(1.0), 1.0));
    }

    #[test]
    fn held_threshold_is_not_below_point_one() {
        assert!(action_held(0.1));
        assert!(!action_held(0.099));
        assert!(action_held(1.0));
        assert!(!action_held(0.0));
    }

    #[test]
    fn sticks_split_into_one_sided_controls() {
        let mut p = PadState::default();
        p.left_stick = [0.55, -0.55];
        let c = raw_controls(&p);
        assert!(close(c[19], 0.5)); // left stick right
        assert_eq!(c[18], 0.0);
        assert!(close(c[17], 0.5)); // left stick down
        assert_eq!(c[16], 0.0);
        p.left_stick = [-0.55, 0.0];
        let c = raw_controls(&p);
        assert!(close(c[18], 0.5)); // left stick left
        assert_eq!(c[19], 0.0);
    }

    #[test]
    fn pc_mapping_moves_reset_from_r1_to_l3() {
        let console = CONSOLE_MAPPING;
        let pc = pc_mapping();
        assert!(console[13].contains(&(action::RESET as i8)));
        assert!(!pc[13].contains(&(action::RESET as i8)));
        assert!(pc[6].contains(&(action::RESET as i8)));
        assert!(pc[6].contains(&(action::HORN as i8)));
        assert!(pc[13].contains(&55)); // R1 keeps the next-trax button
    }

    #[test]
    fn default_layout_buttons_drive_the_right_actions() {
        let mapping = pc_mapping();
        let mut p = PadState::default();
        p.right_trigger = 1.0;
        let f = pad_frame(&p, &mapping);
        assert!(close(f.throttle(), 1.0));
        assert!(f.connected);

        let mut p = PadState::default();
        p.left_trigger = 0.5;
        assert!(close(pad_frame(&p, &mapping).brake(), 0.5));

        // A: boost and GUI select
        let mut p = PadState::default();
        p.buttons[8] = true;
        let f = pad_frame(&p, &mapping);
        assert!(f.boost());
        assert!(f.held(action::GUI_SELECT));
        assert!(!f.handbrake());

        // X: handbrake
        let mut p = PadState::default();
        p.buttons[10] = true;
        assert!(pad_frame(&p, &mapping).handbrake());

        // L3: reset and horn
        let mut p = PadState::default();
        p.buttons[6] = true;
        let f = pad_frame(&p, &mapping);
        assert!(f.held(action::RESET));
        assert!(f.held(action::HORN));

        // R1 does not reset any more, it is the next-trax button
        let mut p = PadState::default();
        p.buttons[13] = true;
        let f = pad_frame(&p, &mapping);
        assert!(!f.held(action::RESET));
        assert!(f.held(action::GUI_RSHOULDER));

        // Start and L1 (lookback)
        let mut p = PadState::default();
        p.buttons[4] = true;
        p.buttons[12] = true;
        let f = pad_frame(&p, &mapping);
        assert!(f.held(action::START));
        assert!(f.held(action::GUI_START));
        assert!(f.held(action::LOOKBACK));
    }

    #[test]
    fn idle_pad_resolves_to_zero() {
        let f = pad_frame(&PadState::default(), &pc_mapping());
        assert!(f.actions.iter().all(|&v| v == 0.0));
        assert_eq!(f.steer, 0.0);
        assert_eq!(PadFrame::default().connected, false);
    }

    #[test]
    fn steer_merges_with_keyboard_and_clamps() {
        assert_eq!(merge_steer(1.0, 0.5), 1.0);
        assert_eq!(merge_steer(-1.0, 0.25), -0.75);
        assert_eq!(merge_level(0.0, 0.7), 0.7);
    }

    #[test]
    fn envelope_follows_adsr_segments() {
        let e = JoltEnvelope {
            attack: 0.1,
            decay: 0.2,
            sustain: 0.3,
            release: 0.4,
            peak: 0.5,
            sustain_level: 0.25,
        };
        assert!(close(envelope_at(&e, 0.0), 0.5)); // attack
        assert!(close(envelope_at(&e, 0.2), 0.375)); // decay half way
        assert!(close(envelope_at(&e, 0.45), 0.25)); // sustain
        assert!(close(envelope_at(&e, 0.8), 0.125)); // release half way
        assert_eq!(envelope_at(&e, 1.0), 0.0); // done
        assert!(close(envelope_duration(&e), 1.0));
    }

    #[test]
    fn effect_duration_is_the_longer_lane() {
        let short = JoltEnvelope {
            sustain: 0.1,
            ..Default::default()
        };
        let long = JoltEnvelope {
            sustain: 0.6,
            release: 0.2,
            ..Default::default()
        };
        assert!(close(
            effect_duration(&JoltEffect {
                low: short,
                high: long
            }),
            0.8
        ));
    }

    #[test]
    fn jolt_queue_drops_the_fifth_request() {
        let mut q = JoltQueue::default();
        let req = JoltRequest {
            priority: 1000,
            effect: impact_jolt(0.5),
        };
        for _ in 0..JOLT_QUEUE_CAPACITY {
            assert!(q.play(req));
        }
        assert!(!q.play(req));
        assert_eq!(q.len(), JOLT_QUEUE_CAPACITY);
        assert_eq!(q.drain().len(), JOLT_QUEUE_CAPACITY);
        assert!(q.is_empty());
    }

    #[test]
    fn pad_slots_keep_outranking_requests_only() {
        let mut r = PadRumble::default();
        let e = impact_jolt(1.0);
        assert!(r.play(JoltRequest {
            priority: 1001,
            effect: e
        }));
        assert!(r.play(JoltRequest {
            priority: 1000,
            effect: e
        })); // second slot, empty
             // full, and 1000 does not outrank 1000 or 1001: dropped
        assert!(!r.play(JoltRequest {
            priority: 1000,
            effect: e
        }));
        // 1002 outranks the first slot and takes it over
        assert!(r.play(JoltRequest {
            priority: 1002,
            effect: e
        }));
    }

    #[test]
    fn pad_motors_follow_the_envelope_and_expire() {
        let mut r = PadRumble::default();
        let e = impact_jolt(1.0);
        r.play(JoltRequest {
            priority: 1001,
            effect: e,
        });
        let (l0, h0) = r.update(0.0);
        assert!(close(l0, 0.2)); // attack 0 and decay 0 start in the sustain: the low lane sustain level at volume 1
        assert_eq!(h0, 0.0);
        // total duration is 0.5 + 0.2 = 0.7 s: well past it, the slot is free and the motors are off
        let mut t = 0.0;
        while t < 1.0 {
            r.update(0.1);
            t += 0.1;
        }
        assert_eq!(r.update(0.1), (0.0, 0.0));
        assert!(r.play(JoltRequest {
            priority: 1000,
            effect: e
        }));
    }

    #[test]
    fn paused_rumble_stops_the_motors() {
        let mut r = PadRumble::default();
        r.play(JoltRequest {
            priority: 1001,
            effect: impact_jolt(1.0),
        });
        r.paused = true;
        assert_eq!(r.update(0.0), (0.0, 0.0));
    }

    #[test]
    fn haptic_maps_to_vehicle_impact_jolt() {
        let h = HapticFeedback {
            tick: 0,
            intensity: 0.8,
            seconds: 0.2,
        };
        let req = haptic_request(&h).expect("nonzero haptic queues a jolt");
        assert_eq!(req.priority, KN_RUMBLE_VEHICLE_IMPACT_PRIORITY);
        assert!(close(req.effect.low.peak, 0.08));
        assert!(close(req.effect.low.sustain, 0.4));
        assert!(haptic_request(&HapticFeedback {
            tick: 0,
            intensity: 0.0,
            seconds: 0.2
        })
        .is_none());
    }

    #[test]
    fn motor_words_clamp_to_xinput_range() {
        assert_eq!(motor_word(0.0), 0);
        assert_eq!(motor_word(1.0), 65535);
        assert_eq!(motor_word(2.0), 65535);
        assert_eq!(motor_word(-1.0), 0);
    }
}
