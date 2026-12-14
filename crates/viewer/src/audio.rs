//! Retail engine, tyre, spatial ambience, music and queued voice playback.
//! Ginsu is decoded natively. EA compressed assets use a background vgmstream
//! worker and a content-addressed PCM cache. No placeholder sounds are synthesized.
pub mod catalog;
pub mod codec;
pub mod collision;
pub mod engine_diagnostics;
pub mod ginsu;
pub mod mw_speech;
pub mod presentation;
pub mod road;
pub mod vehicle_effects;
use bp_events::ModeKind;
use catalog::{Catalog, Engine};
use codec::{Decoder, Pcm};
use rodio::Source;
use std::{
    collections::{HashMap, HashSet, VecDeque},
    num::NonZero,
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicBool, AtomicU32, Ordering},
        mpsc, Arc,
    },
    time::Duration,
};

#[derive(Clone)]
pub struct Options {
    pub cache: PathBuf,
    pub music: bool,
    pub track: Option<String>,
    pub voice: Option<String>,
    pub master_volume: f32,
    /// Music level against the master, 0..1; ducked to a third under speech and stings.
    pub music_volume: f32,
    /// World emitters and region beds against the master, 0..1.
    pub ambience_volume: f32,
    /// Collision one-shots and the player's crash takes against the master, 0..1.
    pub crash_volume: f32,
    /// NFS Most Wanted police radio: the folder holding the user's own `COPSPEECH_EN.{EVT,IDX,BIG}`.
    pub police_radio: Option<PathBuf>,
}
impl Default for Options {
    fn default() -> Self {
        Self {
            cache: std::env::var_os("BP_AUDIO_CACHE")
                .map(PathBuf::from)
                .unwrap_or_else(|| {
                    std::env::var_os("LOCALAPPDATA")
                        .map(PathBuf::from)
                        .unwrap_or_else(std::env::temp_dir)
                        .join("burnout-runtime/audio-v1")
                }),
            music: true,
            track: None,
            voice: None,
            master_volume: 0.7,
            music_volume: 0.4,
            ambience_volume: 0.35,
            crash_volume: 0.3,
            police_radio: None,
        }
    }
}
#[derive(Clone, Copy)]
pub struct Frame {
    pub rpm: f32,
    pub max_rpm: f32,
    pub throttle: f32,
    pub skid: f32,
    pub speed: f32,
    pub position: [f32; 3],
    pub right: [f32; 3],
    pub crashed: bool,
    pub listener: [f32; 3],
    pub boosting: bool,
    pub gear: usize,
    pub road_surfaces: [Option<usize>; 2],
}
impl Default for Frame {
    fn default() -> Self {
        Self {
            rpm: 1000.,
            max_rpm: 7000.,
            throttle: 0.,
            skid: 0.,
            speed: 0.,
            position: [0.; 3],
            right: [1., 0., 0.],
            crashed: false,
            listener: [0.; 3],
            boosting: false,
            gear: 0,
            road_surfaces: [None; 2],
        }
    }
}
#[derive(Default, Clone, Copy)]
struct Mix {
    rpm: f32,
    accel: f32,
    decel: f32,
    tyre: f32,
    loop_gain: f32,
    throttle: f32,
}
/// Lock-free latest-value controls; the device callback never waits for the game thread.
struct Parameters<const N: usize>([AtomicU32; N]);
impl<const N: usize> Parameters<N> {
    fn new(values: [f32; N]) -> Self {
        Self(values.map(|v| AtomicU32::new(v.to_bits())))
    }
    fn load(&self) -> [f32; N] {
        std::array::from_fn(|i| f32::from_bits(self.0[i].load(Ordering::Relaxed)))
    }
    fn store(&self, values: [f32; N]) {
        for (atom, value) in self.0.iter().zip(values) {
            atom.store(value.to_bits(), Ordering::Relaxed);
        }
    }
}
struct MixState(Parameters<6>);
impl MixState {
    fn new(m: Mix) -> Self {
        Self(Parameters::new([
            m.rpm,
            m.accel,
            m.decel,
            m.tyre,
            m.loop_gain,
            m.throttle,
        ]))
    }
    fn load(&self) -> Mix {
        let [rpm, accel, decel, tyre, loop_gain, throttle] = self.0.load();
        Mix {
            rpm,
            accel,
            decel,
            tyre,
            loop_gain,
            throttle,
        }
    }
    fn store(&self, m: Mix) {
        self.0
            .store([m.rpm, m.accel, m.decel, m.tyre, m.loop_gain, m.throttle]);
    }
}
type StereoGain = Parameters<2>;
fn cubic(c: [f32; 4], x: f32) -> f32 {
    ((c[0] * x + c[1]) * x + c[2]) * x + c[3]
}
/// CgsSound::Utils::Curve E_ONE_MINUS_EQPWR: authored quarter-sine table,
/// quantized to five decimal places (513 entries, including both end samples).
fn distance_gain(fraction: f32) -> f32 {
    let index = fraction
        .clamp(0., 1.)
        .mul_add(511., -511.)
        .trunc()
        .abs()
        .min(512.);
    let sine = (index * 3.14159 / 1024.).sin();
    1. - (sine * 100000.).round() / 100000.
}
fn engine_mix(e: &Engine, f: Frame, delta: f32) -> Mix {
    let unity = ((f.rpm - 1000.) / (f.max_rpm - 1000.).max(1.)).clamp(0., 1.);
    let x = cubic(e.rpm_map, unity).clamp(0., 1.);
    let rpm = e.idle + (e.max - e.idle) * x;
    let lerp = |a: f32, b: f32, t: f32| a + (b - a) * t;
    let ad = if e.mix[7] > 0. {
        ((delta + 6.).abs() / e.mix[7]).clamp(0., 1.)
    } else {
        0.
    };
    let dd = if e.mix[6] > 0. {
        ((delta + 6.).abs() / e.mix[6]).clamp(0., 1.)
    } else {
        0.
    };
    let throttle = f.throttle.clamp(0., 1.);
    let idle = if f.gear == 1 {
        lerp(e.idle_gain, 1., (x * 9.).clamp(0., 1.))
    } else {
        1.
    };
    let master = (e.master * cubic(e.volume, x) * idle).max(0.) * if f.crashed { 0.25 } else { 1. };
    let decel_fade = ((rpm - e.idle) / 200.).clamp(0., 1.)
        * ((e.decel_max - rpm) / ((e.decel_max - e.decel_min) * 0.05).max(1.)).clamp(0., 1.);
    let l = e.loop_mix;
    let loop_gain = master
        * lerp(
            1. + (lerp(l[0], l[1], dd) - 1.) * decel_fade,
            lerp(l[3], l[4], ad),
            throttle,
        )
        * lerp(l[2], l[5], throttle);
    Mix {
        rpm,
        accel: master
            * e.accel_gain
            * lerp(
                lerp(e.mix[2], e.mix[3], dd),
                lerp(e.mix[0], e.mix[1], ad),
                throttle,
            ),
        decel: master * e.decel_gain * lerp(e.mix[4], e.mix[5], dd) * (1. - throttle) * decel_fade,
        tyre: f.skid.clamp(0., 1.) * (f.speed / 4.).clamp(0., 1.) * 0.5,
        loop_gain,
        throttle,
    }
}
struct PartialSource {
    pcm: Pcm,
    partial: catalog::Partial,
    shared: Arc<MixState>,
    pos: f32,
    gain: f32,
    pitch: f32,
    target_gain: f32,
    target_pitch: f32,
    count: u32,
}
impl Iterator for PartialSource {
    type Item = f32;
    fn next(&mut self) -> Option<f32> {
        if self.count % 128 == 0 {
            let m = self.shared.load();
            self.target_gain = self.partial.rpm_gain.value(m.rpm)
                * self.partial.throttle_gain.value(m.throttle)
                * m.loop_gain;
            self.target_pitch = self.partial.pitch.value(m.rpm).clamp(0., 4.);
        }
        self.count = self.count.wrapping_add(1);
        self.gain += (self.target_gain - self.gain) * 0.002;
        self.pitch += (self.target_pitch - self.pitch) * 0.002;
        if self.target_gain == 0. && self.gain.abs() < 1e-7 {
            self.gain = 0.;
            self.pos = 0.;
            return Some(0.);
        }
        let frames = self.pcm.samples.len() / self.pcm.channels as usize;
        let i = self.pos as usize % frames;
        let j = (i + 1) % frames;
        let mono = |frame: usize| {
            self.pcm.samples
                [frame * self.pcm.channels as usize..(frame + 1) * self.pcm.channels as usize]
                .iter()
                .sum::<f32>()
                / self.pcm.channels as f32
        };
        let a = mono(i);
        let s = a + (mono(j) - a) * self.pos.fract();
        self.pos = (self.pos + self.pitch * self.pcm.rate as f32 / 44100.) % frames as f32;
        Some(s * self.gain)
    }
}
impl Source for PartialSource {
    fn current_span_len(&self) -> Option<usize> {
        None
    }
    fn channels(&self) -> NonZero<u16> {
        NonZero::new(1).unwrap()
    }
    fn sample_rate(&self) -> NonZero<u32> {
        NonZero::new(44100).unwrap()
    }
    fn total_duration(&self) -> Option<Duration> {
        None
    }
}
struct EngineSource {
    accel: ginsu::Player,
    decel: ginsu::Player,
    shared: Arc<MixState>,
    mix: Mix,
    count: u32,
}
impl Iterator for EngineSource {
    type Item = f32;
    fn next(&mut self) -> Option<f32> {
        if self.count % 128 == 0 {
            self.mix = self.shared.load();
        }
        self.count = self.count.wrapping_add(1);
        Some(
            (self.accel.next(self.mix.rpm, 44100) * self.mix.accel
                + self.decel.next(self.mix.rpm, 44100) * self.mix.decel)
                .clamp(-1., 1.),
        )
    }
}
impl Source for EngineSource {
    fn current_span_len(&self) -> Option<usize> {
        None
    }
    fn channels(&self) -> NonZero<u16> {
        NonZero::new(1).unwrap()
    }
    fn sample_rate(&self) -> NonZero<u32> {
        NonZero::new(44100).unwrap()
    }
    fn total_duration(&self) -> Option<Duration> {
        None
    }
}
struct LoopSource {
    pcm: Pcm,
    at: usize,
    gain: Arc<StereoGain>,
    target: [f32; 2],
    smooth: [f32; 2],
}
impl Iterator for LoopSource {
    type Item = f32;
    fn next(&mut self) -> Option<f32> {
        let frame = self.at / 2;
        let ch = self.at % 2;
        if ch == 0 && frame % 128 == 0 {
            self.target = self.gain.load();
        }
        self.smooth[ch] += (self.target[ch] - self.smooth[ch]) * 0.002;
        let input = (frame * self.pcm.channels as usize + ch.min(self.pcm.channels as usize - 1))
            % self.pcm.samples.len();
        let value = self.pcm.samples[input] * self.smooth[ch];
        self.at = (self.at + 1) % ((self.pcm.samples.len() / self.pcm.channels as usize) * 2);
        Some(value)
    }
}
impl Source for LoopSource {
    fn current_span_len(&self) -> Option<usize> {
        None
    }
    fn channels(&self) -> NonZero<u16> {
        NonZero::new(2).unwrap()
    }
    fn sample_rate(&self) -> NonZero<u32> {
        NonZero::new(self.pcm.rate).unwrap()
    }
    fn total_duration(&self) -> Option<Duration> {
        None
    }
}

fn limit_sample(sample: f32) -> f32 {
    if !sample.is_finite() {
        return 0.;
    }
    let magnitude = sample.abs();
    if magnitude <= 0.8 {
        sample
    } else {
        sample.signum() * (0.8 + 0.2 * (magnitude - 0.8) / (magnitude - 0.6))
    }
}
/// Silences the output while the app is in the background (Android pauses it): the mix is not pulled meanwhile, so
/// sounds hold where they were and resume with the app, and the mixer costs no CPU.
static SUSPENDED: AtomicBool = AtomicBool::new(false);

/// Stops (true) or restarts (false) the audio output along with the app.
pub fn set_suspended(on: bool) {
    SUSPENDED.store(on, Ordering::Relaxed);
}

struct LimitedMixer(rodio::mixer::MixerSource);
impl Iterator for LimitedMixer {
    type Item = f32;
    fn next(&mut self) -> Option<f32> {
        if SUSPENDED.load(Ordering::Relaxed) {
            return Some(0.);
        }
        Some(limit_sample(self.0.next().unwrap_or(0.)))
    }
}
impl Source for LimitedMixer {
    fn current_span_len(&self) -> Option<usize> {
        None
    }
    fn channels(&self) -> NonZero<u16> {
        self.0.channels()
    }
    fn sample_rate(&self) -> NonZero<u32> {
        self.0.sample_rate()
    }
    fn total_duration(&self) -> Option<Duration> {
        None
    }
}
/// Lock-free rewind DSP parameters shared between the game thread and the audio callback.
struct RewindAudioCtl {
    active: AtomicBool,
    speed: AtomicU32,
    progress: AtomicU32,
    engage_seq: AtomicU32,
    resume_seq: AtomicU32,
    master: AtomicU32,
}

impl RewindAudioCtl {
    fn new(master: f32) -> Self {
        Self {
            active: AtomicBool::new(false),
            speed: AtomicU32::new(0.0f32.to_bits()),
            progress: AtomicU32::new(0.0f32.to_bits()),
            engage_seq: AtomicU32::new(0),
            resume_seq: AtomicU32::new(0),
            master: AtomicU32::new(master.clamp(0.0, 1.0).to_bits()),
        }
    }
}

/// 10 seconds of stereo 44.1 kHz game mix history for real backwards crash & glass playback.
const REWIND_HISTORY_FRAMES: usize = 44100 * 10;

/// Rewind tape/time-warp synthesizer & circular reverse-playback engine running inside `Varispeed`.
struct RewindDsp {
    ctl: Arc<RewindAudioCtl>,
    history: Vec<[f32; 2]>,
    write_pos: usize,
    recorded: usize,
    read_pos: f64,
    frames_rewound: f64,
    was_active: bool,
    blend: f32,
    flutter_phase: f32,
    motor_phase: f32,
    whoosh_lp: [f32; 2],
    rev_hp_x: [f32; 2],
    rev_hp_y: [f32; 2],
    noise_state: u32,
    last_engage: u32,
    last_resume: u32,
    engage_t: f32,
    engage_phase: f32,
    resume_t: f32,
    resume_phase: f32,
    sub_phase: f32,
}

impl RewindDsp {
    fn new(ctl: Arc<RewindAudioCtl>) -> Self {
        Self {
            ctl,
            history: vec![[0.0; 2]; REWIND_HISTORY_FRAMES],
            write_pos: 0,
            recorded: 0,
            read_pos: 0.0,
            frames_rewound: 0.0,
            was_active: false,
            blend: 0.0,
            flutter_phase: 0.0,
            motor_phase: 0.0,
            whoosh_lp: [0.0; 2],
            rev_hp_x: [0.0; 2],
            rev_hp_y: [0.0; 2],
            noise_state: 0x1357_9BDF,
            last_engage: 0,
            last_resume: 0,
            engage_t: 1.0,
            engage_phase: 0.0,
            resume_t: 1.0,
            resume_phase: 0.0,
            sub_phase: 0.0,
        }
    }

    #[inline]
    fn next_noise(&mut self) -> f32 {
        let mut x = self.noise_state;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.noise_state = x;
        (x as i32 as f32) * (1.0 / i32::MAX as f32)
    }

    fn process(&mut self, live: [f32; 2], rate: f32) -> [f32; 2] {
        let dt = 1.0 / rate.max(1.0);
        let active = self.ctl.active.load(Ordering::Relaxed);
        let rev_speed = f32::from_bits(self.ctl.speed.load(Ordering::Relaxed)).clamp(0.0, 3.0);
        let progress = f32::from_bits(self.ctl.progress.load(Ordering::Relaxed)).clamp(0.0, 1.0);
        let master = f32::from_bits(self.ctl.master.load(Ordering::Relaxed)).clamp(0.0, 1.0);

        // Detect rising-edge one-shot cues.
        let eng = self.ctl.engage_seq.load(Ordering::Relaxed);
        if eng != self.last_engage {
            self.last_engage = eng;
            self.engage_t = 0.0;
            self.engage_phase = 0.0;
        }
        let res = self.ctl.resume_seq.load(Ordering::Relaxed);
        if res != self.last_resume {
            self.last_resume = res;
            self.resume_t = 0.0;
            self.resume_phase = 0.0;
            self.sub_phase = 0.0;
        }

        let cap = self.history.len();
        if active && !self.was_active {
            // Start reading backwards from the most recently written frame.
            self.read_pos = ((self.write_pos + cap - 1) % cap) as f64;
            self.frames_rewound = 0.0;
        } else if !active && self.was_active {
            // Rewind finished: snap write cursor back so future rewinds don't replay the undone crash!
            let back = (self.frames_rewound.round() as usize).min(self.recorded);
            self.write_pos = (self.write_pos + cap - (back % cap)) % cap;
            self.recorded = self.recorded.saturating_sub(back);
        }
        self.was_active = active;

        // Smooth 22 ms crossfade between live and reversed streams (zero clicks).
        let target_blend = if active { 1.0 } else { 0.0 };
        let step_blend = dt / 0.022;
        if self.blend < target_blend {
            self.blend = (self.blend + step_blend).min(1.0);
        } else if self.blend > target_blend {
            self.blend = (self.blend - step_blend).max(0.0);
        }

        if !active {
            self.history[self.write_pos] = live;
            self.write_pos = (self.write_pos + 1) % cap;
            if self.recorded < cap {
                self.recorded += 1;
            }
        }

        // Compute reversed game audio sample (actual breaking glass + crash impacts played backwards!).
        let mut rev = [0.0f32; 2];
        if self.blend > 1e-4 && self.recorded > 2 {
            // Analog tape wow-and-flutter (~7.5 Hz) gives it unmistakable Forza rewind character.
            self.flutter_phase = (self.flutter_phase + std::f32::consts::TAU * 7.5 * dt) % std::f32::consts::TAU;
            let flutter = 1.0 + 0.032 * self.flutter_phase.sin() + 0.014 * (self.flutter_phase * 2.13).sin();
            let adv = (rev_speed * flutter).clamp(0.0, 3.0) as f64;
            if self.frames_rewound + adv < (self.recorded.saturating_sub(2)) as f64 {
                self.read_pos -= adv;
                if self.read_pos < 0.0 {
                    self.read_pos += cap as f64;
                }
                self.frames_rewound += adv;
                let i0 = (self.read_pos.floor() as usize) % cap;
                let i1 = (i0 + 1) % cap;
                let f = (self.read_pos - self.read_pos.floor()) as f32;
                let s0 = self.history[i0];
                let s1 = self.history[i1];
                let raw = [s0[0] + (s1[0] - s0[0]) * f, s0[1] + (s1[1] - s0[1]) * f];
                // Subtle high-pass + presence lift so reversed glass & impacts sparkle cleanly.
                let hp_a = 0.965;
                for ch in 0..2 {
                    let y = hp_a * (self.rev_hp_y[ch] + raw[ch] - self.rev_hp_x[ch]);
                    self.rev_hp_x[ch] = raw[ch];
                    self.rev_hp_y[ch] = y;
                    // Blend tight low-end with crisp high-passed detail and boost slightly for cinematic punch.
                    rev[ch] = (raw[ch] * 0.45 + y * 0.85) * 1.15;
                }
            }

            // Continuous Forza-style rewind motor whir + resonant air-suction bed while moving backwards.
            let motion = (rev_speed / 1.1).clamp(0.0, 1.3);
            let motor_hz = 135.0 + 215.0 * motion + 45.0 * (1.0 - progress);
            self.motor_phase = (self.motor_phase + std::f32::consts::TAU * motor_hz * dt) % std::f32::consts::TAU;
            let whir = (self.motor_phase.sin() * 0.65 + (self.motor_phase * 2.0).sin() * 0.25 + (self.motor_phase * 3.0).sin() * 0.1)
                * 0.055
                * motion
                * master;
            let n_l = self.next_noise();
            let n_r = self.next_noise();
            let lp_k = (0.04 + 0.16 * motion).clamp(0.02, 0.35);
            self.whoosh_lp[0] += (n_l - self.whoosh_lp[0]) * lp_k;
            self.whoosh_lp[1] += (n_r - self.whoosh_lp[1]) * lp_k;
            let bed_gain = 0.085 * motion * master;
            rev[0] += whir + self.whoosh_lp[0] * bed_gain;
            rev[1] += whir * 0.95 + self.whoosh_lp[1] * bed_gain;
        }

        // Layer crisp one-shot Engage (tape-brake suction) & Resume (time-lock snap) cues.
        let mut cue = [0.0f32; 2];
        if self.engage_t < 0.28 {
            let t = self.engage_t / 0.28;
            let env = (1.0 - t).powi(2) * (t * 28.0).min(1.0);
            let hz = 460.0 * (1.0 - 0.78 * t);
            self.engage_phase = (self.engage_phase + std::f32::consts::TAU * hz * dt) % std::f32::consts::TAU;
            let tone = (self.engage_phase.sin() + 0.35 * (self.engage_phase * 2.0).sin()) * 0.16;
            let hiss = self.next_noise() * 0.12 * (1.0 - t);
            let v = (tone + hiss) * env * master;
            cue[0] += v;
            cue[1] += v;
            self.engage_t += dt;
        }
        if self.resume_t < 0.24 {
            let t = self.resume_t / 0.24;
            let env = (1.0 - t).powi(2) * (t * 40.0).min(1.0);
            // Upward time-lock chime + warm low thump
            let hz = 190.0 + 390.0 * t * t;
            self.resume_phase = (self.resume_phase + std::f32::consts::TAU * hz * dt) % std::f32::consts::TAU;
            let sub_hz = 84.0 * (1.0 - 0.52 * t);
            self.sub_phase = (self.sub_phase + std::f32::consts::TAU * sub_hz * dt) % std::f32::consts::TAU;
            let v = (self.resume_phase.sin() * 0.14 + self.sub_phase.sin() * 0.22) * env * master;
            cue[0] += v;
            cue[1] += v;
            self.resume_t += dt;
        }

        let b = self.blend;
        [
            live[0] * (1.0 - b) + rev[0] * b + cue[0],
            live[1] * (1.0 - b) + rev[1] * b + cue[1],
        ]
    }
}

#[cfg(test)]
mod rewind_audio_tests {
    use super::*;

    #[test]
    fn rewind_dsp_records_and_reverses_crash_audio_without_nan() {
        let ctl = Arc::new(RewindAudioCtl::new(0.7));
        let mut dsp = RewindDsp::new(ctl.clone());
        let rate = 44100.0;
        // Feed 0.25 s of quiet driving followed by a sharp loud crash burst at the end.
        for i in 0..11025 {
            let s = if i > 9500 {
                ((i as f32) * 0.25).sin() * 0.9
            } else {
                0.02
            };
            let out = dsp.process([s, -s], rate);
            assert!(out[0].is_finite() && out[1].is_finite());
        }
        assert_eq!(dsp.recorded, 11025);

        // Engage rewind at 1.0x speed.
        ctl.engage_seq.fetch_add(1, Ordering::Relaxed);
        ctl.speed.store(1.0f32.to_bits(), Ordering::Relaxed);
        ctl.active.store(true, Ordering::Relaxed);

        let mut early_energy = 0.0f32;
        let mut late_energy = 0.0f32;
        for i in 0..5000 {
            let out = dsp.process([0.0, 0.0], rate);
            assert!(out[0].is_finite() && out[1].is_finite());
            let e = out[0] * out[0] + out[1] * out[1];
            if (1000..2200).contains(&i) {
                early_energy += e;
            } else if i >= 3800 {
                late_energy += e;
            }
        }
        // Because playback is reversed, the crash burst recorded at the end appears EARLY in rewind!
        assert!(
            early_energy > late_energy,
            "reversed crash energy ({early_energy}) should precede quiet pre-crash ({late_energy})"
        );

        // Resume normal driving: audio ring trims back past the undone crash.
        ctl.resume_seq.fetch_add(1, Ordering::Relaxed);
        ctl.active.store(false, Ordering::Relaxed);
        let out = dsp.process([0.0, 0.0], rate);
        assert!(out[0].is_finite() && out[1].is_finite());
        assert!(dsp.recorded < 11025, "undone crash audio should be trimmed from history");
    }
}

/// The game mix read at a variable rate (linear interpolation per stereo frame): during the pursuit-start slow motion
/// the whole game slows and drops in pitch. `speed` is an f32 in an atomic (1 = normal).
struct Varispeed {
    source: rodio::mixer::MixerSource,
    speed: Arc<AtomicU32>,
    prev: [f32; 2],
    next: [f32; 2],
    frac: f32,
    channel: usize,
    out: [f32; 2],
    /// The speedbreaker's low-pass over the game mix (Hz in an atomic; at or above `LOWPASS_OFF_HZ` it is bypassed).
    cutoff: Arc<AtomicU32>,
    lowpass: Lowpass,
    rewind: RewindDsp,
}
/// At or above this cutoff (Hz) the game mix is not filtered.
const LOWPASS_OFF_HZ: f32 = 20000.;
/// A two-pole low-pass (RBJ biquad, Q = 1/sqrt 2) per stereo channel, its coefficients rebuilt when the cutoff moves.
#[derive(Default)]
struct Lowpass {
    hz: f32,
    b: [f32; 3],
    a: [f32; 2],
    x: [[f32; 2]; 2],
    y: [[f32; 2]; 2],
}
impl Lowpass {
    fn set(&mut self, hz: f32, rate: f32) {
        if hz == self.hz {
            return;
        }
        self.hz = hz;
        let w = std::f32::consts::TAU * hz.min(rate * 0.45) / rate;
        let alpha = w.sin() / std::f32::consts::SQRT_2;
        let cos = w.cos();
        let a0 = 1. + alpha;
        self.b = [(1. - cos) / 2. / a0, (1. - cos) / a0, (1. - cos) / 2. / a0];
        self.a = [-2. * cos / a0, (1. - alpha) / a0];
    }
    fn run(&mut self, ch: usize, v: f32) -> f32 {
        let [x1, x2] = self.x[ch];
        let [y1, y2] = self.y[ch];
        let y = self.b[0] * v + self.b[1] * x1 + self.b[2] * x2 - self.a[0] * y1 - self.a[1] * y2;
        self.x[ch] = [v, x1];
        self.y[ch] = [y, y1];
        y
    }
}
impl Iterator for Varispeed {
    type Item = f32;
    fn next(&mut self) -> Option<f32> {
        if self.channel == 0 {
            let speed = f32::from_bits(self.speed.load(Ordering::Relaxed)).clamp(0.05, 4.0);
            self.frac += speed;
            while self.frac >= 1.0 {
                self.frac -= 1.0;
                self.prev = self.next;
                self.next = [
                    self.source.next().unwrap_or(0.),
                    self.source.next().unwrap_or(0.),
                ];
            }
            let t = self.frac;
            self.out = [
                self.prev[0] + (self.next[0] - self.prev[0]) * t,
                self.prev[1] + (self.next[1] - self.prev[1]) * t,
            ];
            let hz = f32::from_bits(self.cutoff.load(Ordering::Relaxed));
            let rate = self.source.sample_rate().get() as f32;
            if hz < LOWPASS_OFF_HZ {
                self.lowpass.set(hz, rate);
                self.out = [
                    self.lowpass.run(0, self.out[0]),
                    self.lowpass.run(1, self.out[1]),
                ];
            } else if self.lowpass.hz != 0. {
                self.lowpass = Lowpass::default();
            }
            self.out = self.rewind.process(self.out, rate);
        }
        let v = self.out[self.channel];
        self.channel ^= 1;
        Some(v)
    }
}
impl Source for Varispeed {
    fn current_span_len(&self) -> Option<usize> {
        None
    }
    fn channels(&self) -> NonZero<u16> {
        NonZero::new(2).unwrap()
    }
    fn sample_rate(&self) -> NonZero<u32> {
        self.source.sample_rate()
    }
    fn total_duration(&self) -> Option<Duration> {
        None
    }
}
struct Device {
    /// The final mix: the (slowable) game mix plus the moment stings, through the limiter.
    output_mixer: rodio::mixer::Mixer,
    _output: rodio::MixerDeviceSink,
    mixer: rodio::mixer::Mixer,
    speed: Arc<AtomicU32>,
    cutoff: Arc<AtomicU32>,
    rewind: Arc<RewindAudioCtl>,
}
impl Device {
    fn mixer(&self) -> &rodio::mixer::Mixer {
        &self.mixer
    }
    fn open() -> anyhow::Result<Self> {
        let mut output = rodio::DeviceSinkBuilder::open_default_sink()?;
        output.log_on_drop(false);
        let (mixer, source) =
            rodio::mixer::mixer(NonZero::new(2).unwrap(), NonZero::new(44100).unwrap());
        // the game mix runs through the varispeed (slow motion); the moment stings join after it, then the limiter
        let (output_mixer, final_source) =
            rodio::mixer::mixer(NonZero::new(2).unwrap(), NonZero::new(44100).unwrap());
        let speed = Arc::new(AtomicU32::new(1.0f32.to_bits()));
        let cutoff = Arc::new(AtomicU32::new(LOWPASS_OFF_HZ.to_bits()));
        let rewind = Arc::new(RewindAudioCtl::new(0.7));
        output_mixer.add(Varispeed {
            source,
            speed: speed.clone(),
            prev: [0.; 2],
            next: [0.; 2],
            frac: 0.,
            channel: 0,
            out: [0.; 2],
            cutoff: cutoff.clone(),
            lowpass: Lowpass::default(),
            rewind: RewindDsp::new(rewind.clone()),
        });
        output.mixer().add(LimitedMixer(final_source));
        tracing::info!("audio output initialized: stereo 44100 Hz, shared peak limiter");
        Ok(Self {
            output_mixer,
            _output: output,
            mixer,
            speed,
            cutoff,
            rewind,
        })
    }
}
#[derive(Clone, Copy)]
pub struct TrafficVehicle {
    pub id: u64,
    pub asset: u64,
    pub position: [f32; 3],
    pub speed: f32,
    pub crashing: bool,
}
struct Remote {
    id: u64,
    asset: u64,
    catalog: Arc<Catalog>,
    shared: Arc<MixState>,
    gain: Arc<StereoGain>,
    alive: Arc<AtomicBool>,
    previous_rpm: f32,
}
struct RemoteSource<S> {
    source: S,
    gain: Arc<StereoGain>,
    alive: Arc<AtomicBool>,
    channel: usize,
    sample: f32,
    smooth: [f32; 2],
    target: [f32; 2],
    samples: u32,
}
impl<S: Source<Item = f32>> Iterator for RemoteSource<S> {
    type Item = f32;
    fn next(&mut self) -> Option<f32> {
        if !self.alive.load(Ordering::Relaxed) {
            return None;
        }
        if self.channel == 0 {
            self.sample = self.source.next()?;
            if self.samples % 128 == 0 {
                self.target = self.gain.load();
            }
            self.samples = self.samples.wrapping_add(1);
        }
        self.smooth[self.channel] +=
            (self.target[self.channel] - self.smooth[self.channel]) * 0.002;
        let value = self.sample * self.smooth[self.channel];
        self.channel ^= 1;
        Some(value)
    }
}
impl<S: Source<Item = f32>> Source for RemoteSource<S> {
    fn current_span_len(&self) -> Option<usize> {
        None
    }
    fn channels(&self) -> NonZero<u16> {
        NonZero::new(2).unwrap()
    }
    fn sample_rate(&self) -> NonZero<u32> {
        self.source.sample_rate()
    }
    fn total_duration(&self) -> Option<Duration> {
        None
    }
}
/// Event stings and the player's crash take: one-shot streams, each with its own player.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Channel {
    Sting,
    Crash,
}
/// A decoded stream ready to append (in memory when small, from its file otherwise).
enum Clip {
    Pcm(Pcm),
    File(codec::WavStream),
}
/// A fresh player on the output mixer; `None` without an output device.
/// A player outside the slowable game mix: MW's moment stings.
fn connect_direct(sink: &Option<Device>) -> Option<rodio::Player> {
    sink.as_ref()
        .map(|s| rodio::Player::connect_new(&s.output_mixer))
}
fn connect(sink: &Option<Device>) -> Option<rodio::Player> {
    sink.as_ref().map(|s| rodio::Player::connect_new(s.mixer()))
}
/// `MusicEffect::GetEventStartContentSpec` (BrnMusicEffect.cpp:726): the sting that opens an event.
/// Modes are `EGameModeType` values: race 0 and pursuit 4 roll, road rage 3, burning route 5, stunt 7, marked man 8.
pub fn event_start_clip(mode: Option<ModeKind>) -> &'static str {
    match mode {
        Some(ModeKind::Race) | Some(ModeKind::Pursuit) => "RaceStartRolling",
        Some(ModeKind::RoadRage) => "RoadRageStart",
        Some(ModeKind::BurningRoute) => "car_chal_start",
        Some(ModeKind::StuntRun) => "StuntStart",
        Some(ModeKind::MarkedMan) => "marked_man",
        _ => "RaceStart0",
    }
}
/// `MusicEffect::GetEventEndContentSpec` (BrnMusicEffect.cpp:752), preceded by the rank stings that
/// `UpdateParams` uses for a placing of 1..=4 (`KA_EVENT_END_RANK_NAMES`, :96).
pub fn event_end_clip(mode: Option<ModeKind>, won: bool, rank: Option<u8>) -> String {
    if let Some(r @ 1..=4) = rank {
        return format!("00Race_End_RANK_0{r}");
    }
    let name = match (won, mode) {
        (true, Some(ModeKind::RoadRage)) => "RR_win",
        (true, Some(ModeKind::BurningRoute)) => "car_chal_win",
        (true, _) => "Race_Win",
        (false, Some(ModeKind::RoadRage)) => "RR_lose",
        (false, _) => "Race_Lose",
    };
    name.to_owned()
}
/// `CrashStreamEffect::GetContentSpecToPlay` (BrnCrashStreamEffect.cpp): "Crash%02u" for take `n`, modulo 15.
pub fn crash_clip(take: u16) -> String {
    format!("Crash{:02}", take % 15)
}
enum Request {
    /// A police radio call: MW speech event id and its parameters (speaker first).
    Radio(u16, Vec<u32>),
    /// An MW moment sound (NISAUDIO event and parameters).
    Moment(u16, Vec<u32>),
    /// An MW `FX_UVES` sample (1-based subsong of `SOUND\IG_GLOBAL\FX_Misc_MB.abk`): the speedbreaker stingers.
    Uves(u32, bool),
    Remote(u64, u64),
    Stream(String, bool),
    Bed(String),
    Clip(Channel, String),
}
enum Loaded {
    Environment(Arc<Catalog>),
    Effects(vehicle_effects::LoadedVehicleEffects),
    Road(road::Road),
    Collisions(collision::CollisionBank),
    Remote(u64, u64, Arc<Catalog>, Vec<Pcm>),
    RemoteFailed(u64),
    /// The retail siren loop (police pursuits).
    Siren(Pcm),
    /// A police radio call, decoded and joined.
    Radio(Pcm),
    Moment(Pcm),
    Uves(Pcm, bool),
    RadioFailed,
    Ready(Arc<Catalog>),
    Tyre(Pcm),
    Partial(usize, Pcm),
    Ambient(String, Pcm),
    Bed(String, Pcm),
    Stream(String, bool, Pcm),
    /// A music or voice stream played from its WAV file instead of held in memory
    StreamFile(String, bool, codec::WavStream),
    BedFile(String, codec::WavStream),
    Failed(String),
    StreamFailed(String, bool),
    BedFailed(String),
    Hud(presentation::Bank),
    Clip(Channel, String, Clip),
    ClipFailed(String),
}
pub struct Audio {
    sink: Option<Device>,
    remotes: Vec<Remote>,
    remote_pending: Vec<u64>,
    remote_desired: Vec<(u64, u64)>,
    remote_failed: HashSet<u64>,
    rx: mpsc::Receiver<Loaded>,
    tx: mpsc::Sender<Request>,
    catalog: Option<Arc<Catalog>>,
    shared: Arc<MixState>,
    tyre_gain: Arc<StereoGain>,
    ambient: HashMap<String, Arc<StereoGain>>,
    emitter_gains: HashMap<String, [f32; 2]>,
    spatial_timer: f32,
    music: Option<rodio::Player>,
    speech: Option<rodio::Player>,
    music_pending: bool,
    voice_pending: bool,
    playlist: usize,
    voice_queue: VecDeque<String>,
    options: Options,
    previous_rpm: f32,
    rpm_deltas: [f32; 3],
    rpm_delta_index: usize,
    effect_controller: vehicle_effects::VehicleEffectsController,
    effect_gains: [Arc<StereoGain>; 4],
    /// One stereo gain per siren voice (`update_sirens`).
    siren_gains: [Arc<StereoGain>; SIREN_VOICES],
    effect_levels: [f32; 4],
    road: Option<road::Controller>,
    road_gains: [Arc<StereoGain>; 9],
    collision_controller: Option<collision::CollisionController>,
    one_shots: Vec<rodio::Player>,
    beds: Vec<(String, rodio::Player, f32)>,
    region_timer: f32,
    region_name: Option<String>,
    bed_pending: bool,
    music_name: Option<String>,
    sting: Option<rodio::Player>,
    /// The police radio voice (one call at a time) and the calls requested but not yet decoded.
    radio: Option<rodio::Player>,
    radio_pending: usize,
    moment: Option<rodio::Player>,
    /// The speedbreaker's own moment was asked for last (MW stops only that one when the breaker ends).
    breaker_moment: bool,
    /// A moment still being decoded was cancelled: drop it when it arrives.
    drop_moment: bool,
    /// The speedbreaker's `FX_UVES` sounds: the start loop and the end stinger.
    uves: Option<rodio::Player>,
    uves_loop: Option<rodio::Player>,
    /// The speedbreaker is running (a start loop decoded after it ended is dropped).
    breaker_on: bool,
    crash: Option<rodio::Player>,
    crash_takes: u16,
    hud: Option<presentation::Bank>,
    hud_voices: Vec<rodio::Player>,
    hud_choke: [u8; presentation::VOICES],
    hud_last: Option<u64>,
    /// Seconds since the last HUD sting; starts armed, as `HUDEffect::Attach` leaves it (0.5).
    hud_since: f32,
}
impl Audio {
    pub fn new(root: &Path, vehicle: &str, options: Options) -> Self {
        let sink = match Device::open() {
            Ok(s) => Some(s),
            Err(e) => {
                tracing::warn!("no audio output ({e})");
                None
            }
        };
        let (tx, requests) = mpsc::channel();
        let (loaded, rx) = mpsc::channel();
        let music = sink.as_ref().map(|s| rodio::Player::connect_new(s.mixer()));
        let speech = sink.as_ref().map(|s| rodio::Player::connect_new(s.mixer()));
        let one_shots = sink
            .as_ref()
            .map(|s| {
                (0..8)
                    .map(|_| rodio::Player::connect_new(s.mixer()))
                    .collect()
            })
            .unwrap_or_default();
        let sting = connect(&sink);
        let crash = connect(&sink);
        let hud_voices: Vec<rodio::Player> = (0..presentation::VOICES)
            .filter_map(|_| connect(&sink))
            .collect();
        let root = root.to_owned();
        let vehicle = vehicle.to_owned();
        let opts = options.clone();
        if sink.is_some() {
            std::thread::Builder::new().name("retail-audio-loader".into()).spawn(move|| {
                let work=||->anyhow::Result<()> {
                    let mut c=Catalog::load_engine(&root,&vehicle)?;
                    if loaded.send(Loaded::Ready(Arc::new(c.clone()))).is_err(){return Ok(());}
                    let decoder=Decoder::new(opts.cache);
                    for (i,p) in c.partials.iter().enumerate(){match decoder.decode(&p.bytes,"snr",0,None){Ok(p)=>{if loaded.send(Loaded::Partial(i,p)).is_err(){return Ok(());}},Err(e)=>tracing::warn!("engine loop {i}: {e:#}")}}
                    if let Err(e)=c.load_environment().and_then(|_|c.load_maps()) { tracing::warn!("optional audio environment: {e:#}"); }

                    tracing::info!("retail audio: {} songs, {} streams, {} spatial emitters, {} emitter waves",c.songs.len(),c.streams.len(),c.emitters.len(),c.emitter_waves.len());
                    let c=Arc::new(c);if loaded.send(Loaded::Environment(c.clone())).is_err(){return Ok(());}
                    if !decoder.available(){tracing::info!("EA decoder unavailable: using prepared PCM cache");}
                    let stream=|name:String,category:u8| {
                        if let Some(w)=c.streams.get(&name.to_ascii_lowercase()).and_then(|s|decoder.open_stream(&s.header,"snr",0,Some(&s.sns))){return loaded.send(if category==2{Loaded::BedFile(name,w)}else{Loaded::StreamFile(name,category==1,w)}).is_ok();}
                        let result= c.streams.get(&name.to_ascii_lowercase()).with_context(||format!("unknown retail stream {name}")).and_then(|s|decoder.decode(&s.header,"snr",0,Some(&s.sns)));
                        let msg=match result{Ok(p)=>if category==2{Loaded::Bed(name,p)}else{Loaded::Stream(name,category==1,p)},Err(e)=>if category==2{Loaded::BedFailed(format!("{name}: {e:#}"))}else{Loaded::StreamFailed(format!("{name}: {e:#}"),category==1)}};loaded.send(msg).is_ok()
                    };
                    let clip=|ch:Channel,name:String|{
                        let found=c.streams.get(&name.to_ascii_lowercase());
                        if let Some(w)=found.and_then(|s|decoder.open_stream(&s.header,"snr",0,Some(&s.sns))){return loaded.send(Loaded::Clip(ch,name,Clip::File(w))).is_ok();}
                        let msg=match found.with_context(||format!("unknown retail stream {name}")).and_then(|s|decoder.decode(&s.header,"snr",0,Some(&s.sns))){Ok(p)=>Loaded::Clip(ch,name,Clip::Pcm(p)),Err(e)=>Loaded::ClipFailed(format!("{e:#}"))};
                        loaded.send(msg).is_ok()
                    };
                    let mut remote_cache=HashMap::<u64,(Arc<Catalog>,Vec<Pcm>)>::new();
                    let mut speech:Option<mw_speech::SpeechDb>=None;let mut speech_failed=false;let mut moments:Option<mw_speech::SpeechDb>=None;let mut moments_failed=false;
                    let mut request=|r:Request|match r{
                        Request::Stream(n,v)=>stream(n,if v{1}else{0}),Request::Bed(n)=>stream(n,2),
                        Request::Clip(ch,n)=>clip(ch,n),
                        Request::Moment(ev,params)=>{
                            if moments.is_none()&&!moments_failed{match opts.police_radio.as_deref().map(|d|mw_speech::SpeechDb::load_named(d,"NISAUDIO")){Some(Ok(db))=>moments=Some(db),Some(Err(e))=>{tracing::warn!("MW moment sounds: {e:#}");moments_failed=true;},None=>moments_failed=true}}
                            match moments.as_mut().map(|db|moment_sound(db,&decoder,ev,&params)){Some(Ok(Some(p)))=>loaded.send(Loaded::Moment(p)).is_ok(),Some(Err(e))=>{tracing::warn!("MW moment {ev}: {e:#}");true},_=>true}
                        },
                        Request::Uves(sample,looped)=>{
                            let bank=opts.police_radio.as_deref().and_then(|d|d.parent()).map(|s|s.join("IG_GLOBAL").join("FX_Misc_MB.abk"));
                            match bank.as_deref().map(|b|std::fs::read(b).map_err(anyhow::Error::from).and_then(|bytes|decoder.decode(&bytes,"abk",sample,None))){Some(Ok(p))=>loaded.send(Loaded::Uves(p,looped)).is_ok(),Some(Err(e))=>{tracing::warn!("MW speedbreaker sound {sample} ({}): {e:#}",bank.as_deref().unwrap_or(Path::new("")).display());true},None=>true}
                        },
                        Request::Radio(ev,params)=>{
                            if speech.is_none()&&!speech_failed{match opts.police_radio.as_deref().map(mw_speech::SpeechDb::load){Some(Ok(db))=>speech=Some(db),Some(Err(e))=>{tracing::warn!("police radio: {e:#}");speech_failed=true;},None=>speech_failed=true}}
                            let pcm=speech.as_mut().and_then(|db|radio_call(db,&decoder,ev,&params).inspect_err(|e|tracing::warn!("police radio event {ev}: {e:#}")).ok().flatten());
                            loaded.send(match pcm{Some(p)=>Loaded::Radio(p),None=>Loaded::RadioFailed}).is_ok()
                        },
                        Request::Remote(id,asset)=>{
                            let result=if let Some(cached)=remote_cache.get(&asset){Ok(cached.clone())}else{Catalog::load_engine(&root,&format!("VEH_{}_GR.BIN",bp_vehicle::decode_id(asset))).and_then(|catalog|{
                                let partials=catalog.partials.iter().map(|p|decoder.decode(&p.bytes,"snr",0,None)).collect::<anyhow::Result<Vec<_>>>()?;
                                Ok((Arc::new(catalog),partials))
                            })};
                            if let Ok(cached)=&result {if remote_cache.len()<32{remote_cache.insert(asset,cached.clone());}}

                            let msg=match result {Ok((c,p))=>Loaded::Remote(id,asset,c,p),Err(e)=>{tracing::warn!("traffic engine {asset:x}: {e:#}");Loaded::RemoteFailed(id)}};
                            loaded.send(msg).is_ok()
                        }
                    };
                    for r in catalog::resources(&root.join("SOUND/AEMS/SKIDS.BUNDLE"),&[0xa022])? {
                        match decoder.decode(catalog::body(&r.data)?,"abk",1,None){Ok(p)=>{if loaded.send(Loaded::Tyre(p)).is_err(){return Ok(());}},Err(e)=>tracing::warn!("retail tyre decode: {e:#}")}
                    }
                    match vehicle_effects::LoadedVehicleEffects::load(&c,&decoder){Ok(e)=>{let _=loaded.send(Loaded::Effects(e));},Err(e)=>tracing::warn!("vehicle effects: {e:#}")}
                    match road::Road::load(&root,&decoder){Ok(r)=>{let _=loaded.send(Loaded::Road(r));},Err(e)=>tracing::warn!("road audio: {e:#}")}
                    match collision::CollisionBank::prepare(&root,&decoder){Ok(b)=>{let _=loaded.send(Loaded::Collisions(b));},Err(e)=>tracing::warn!("collision bank: {e:#}")}
                    match vehicle_effects::bank_authored_loop(&root,SIREN_BANK,&decoder){Ok(p)=>{let _=loaded.send(Loaded::Siren(p));},Err(e)=>tracing::warn!("siren bank: {e:#}")}
                    match presentation::Bank::prepare(&root,&decoder){Ok(b)=>{let _=loaded.send(Loaded::Hud(b));},Err(e)=>tracing::warn!("HUD sound bank: {e:#}")}
                    // Music/voice requests outrank background ambience decoding.
                    for (name,bytes) in &c.emitter_waves {
                        while let Ok(r)=requests.try_recv(){if !request(r){return Ok(());}}
                        match decoder.decode(bytes,"snr",0,None){Ok(p)=>{if loaded.send(Loaded::Ambient(name.clone(),p)).is_err(){return Ok(());}},Err(e)=>tracing::warn!("emitter {name}: {e:#}")}
                    }
                    while let Ok(r)=requests.recv(){if !request(r){break;}}
                    Ok(())
                };
                if let Err(e)=work(){let _=loaded.send(Loaded::Failed(format!("retail audio initialization: {e:#}")));}
            }).unwrap_or_else(|e|{tracing::warn!("audio worker unavailable: {e}"); std::thread::spawn(||{})});
        }
        Self {
            sink,
            remotes: Vec::with_capacity(8),
            remote_pending: Vec::with_capacity(8),
            remote_desired: Vec::with_capacity(8),
            remote_failed: HashSet::new(),
            rx,
            tx,
            catalog: None,
            shared: Arc::new(MixState::new(Mix::default())),
            tyre_gain: Arc::new(StereoGain::new([0.; 2])),
            ambient: HashMap::new(),
            emitter_gains: HashMap::new(),
            spatial_timer: 0.05,
            music,
            speech,
            music_pending: false,
            voice_pending: false,
            playlist: 0,
            voice_queue: options.voice.iter().cloned().collect(),
            options,
            previous_rpm: 1000.,
            rpm_deltas: [0.; 3],
            rpm_delta_index: 0,
            effect_controller: Default::default(),
            effect_gains: std::array::from_fn(|_| Arc::new(StereoGain::new([0.; 2]))),
            siren_gains: std::array::from_fn(|_| Arc::new(StereoGain::new([0.; 2]))),
            effect_levels: [0.; 4],
            collision_controller: None,
            one_shots,
            road: None,
            road_gains: std::array::from_fn(|_| Arc::new(StereoGain::new([0.; 2]))),
            beds: Vec::new(),
            region_timer: 5.,
            region_name: None,
            bed_pending: false,
            music_name: None,
            sting,
            radio: None,
            radio_pending: 0,
            moment: None,
            breaker_moment: false,
            drop_moment: false,
            uves: None,
            uves_loop: None,
            breaker_on: false,
            crash,
            crash_takes: 0,
            hud: None,
            hud_voices,
            hud_choke: [0; presentation::VOICES],
            hud_last: None,
            hud_since: presentation::RETRIGGER_SECONDS,
        }
    }
    fn add_loop(&self, pcm: Pcm, gain: Arc<StereoGain>) {
        if let Some(s) = &self.sink {
            s.mixer().add(LoopSource {
                pcm,
                at: 0,
                gain,
                target: [0.; 2],
                smooth: [0.; 2],
            });
        }
    }
    pub fn update_traffic(
        &mut self,
        dt: f32,
        listener: [f32; 3],
        right: [f32; 3],
        vehicles: &[TrafficVehicle],
    ) {
        self.remote_desired.clear();
        self.remote_desired
            .extend(vehicles.iter().take(8).map(|v| (v.id, v.asset)));
        self.remotes.retain(|remote| {
            let keep = vehicles
                .iter()
                .any(|v| v.id == remote.id && v.asset == remote.asset);
            if !keep {
                remote.alive.store(false, Ordering::Relaxed);
            }
            keep
        });
        for vehicle in vehicles.iter().take(8) {
            if let Some(remote) = self
                .remotes
                .iter_mut()
                .find(|r| r.id == vehicle.id && r.asset == vehicle.asset)
            {
                // Kinematic traffic has no simulated drivetrain: use a bounded speed/load adapter.
                let rpm = 1000. + vehicle.speed.clamp(0., 45.) / 45. * 5000.;
                let frame = Frame {
                    rpm,
                    max_rpm: 6000.,
                    throttle: if vehicle.speed > 1. { 0.4 } else { 0. },
                    speed: vehicle.speed,
                    crashed: vehicle.crashing,
                    ..Default::default()
                };
                let normalized = 1000.
                    + 9000.
                        * cubic(
                            remote.catalog.engine.rpm_map,
                            ((rpm - 1000.) / 5000.).clamp(0., 1.),
                        )
                        .clamp(0., 1.);
                let mut mix = engine_mix(
                    &remote.catalog.engine,
                    frame,
                    (normalized - remote.previous_rpm) / (dt * 60.).max(0.001),
                );
                remote.previous_rpm = normalized;
                mix.accel *= self.options.master_volume;
                mix.decel *= self.options.master_volume;
                mix.loop_gain *= self.options.master_volume;
                remote.shared.store(mix);
                let d = std::array::from_fn::<_, 3, _>(|i| vehicle.position[i] - listener[i]);
                let distance = d.iter().map(|v| v * v).sum::<f32>().sqrt();
                let pan = (d.iter().zip(right).map(|(v, r)| v * r).sum::<f32>()
                    / distance.max(0.01))
                .clamp(-1., 1.);
                let level = 0.7 / (1. + distance * distance / 100.);
                let level = level / (vehicles.len().max(1) as f32).sqrt();
                remote.gain.store([
                    level * ((1. - pan) * 0.5).sqrt(),
                    level * ((1. + pan) * 0.5).sqrt(),
                ]);
            } else if self.remotes.len() + self.remote_pending.len() < 8
                && !self.remote_pending.contains(&vehicle.id)
                && !self.remote_failed.contains(&vehicle.asset)
            {
                if self
                    .tx
                    .send(Request::Remote(vehicle.id, vehicle.asset))
                    .is_ok()
                {
                    self.remote_pending.push(vehicle.id);
                }
            }
        }
    }
    /// Play an MW moment sound (NISAUDIO `event`, `params`), outside the slowable game mix.
    pub fn moment(&mut self, event: u16, params: Vec<u32>) {
        self.breaker_moment = false;
        if self.options.police_radio.is_some()
            && self.tx.send(Request::Moment(event, params)).is_err()
        {
            tracing::debug!("audio worker gone; moment dropped");
        }
    }
    /// NFS Most Wanted's speedbreaker starting (`start`) or ending: MW's start moment and `FX_UVES` sounds
    /// (`SFXObj_MomentStrm::ReceivePursuitBreaker`, `SFX_Common::MsgPlayMiscSound` 3 / 4). The start sound is an
    /// authored loop (the bank's loop points), played until the breaker ends (DESIGN: the module's own stop is not
    /// decoded). Ending stops the start moment if it is still the one playing. Needs the MW sound files
    /// (`--mw-sound` or `--police-radio`).
    pub fn speedbreaker(&mut self, start: bool, moment: [u32; 2], uves_sample: u32) {
        if self.options.police_radio.is_none() {
            return;
        }
        if start {
            self.moment(mw_speech::moment::SOUND_FX_SELECT, moment.to_vec());
            self.breaker_moment = true;
        } else if std::mem::take(&mut self.breaker_moment) {
            match self.moment.take() {
                Some(p) if !p.empty() => p.stop(),
                Some(_) => {}
                // still being decoded
                None => self.drop_moment = true,
            }
        }
        self.breaker_on = start;
        if !start {
            if let Some(p) = self.uves_loop.take() {
                p.stop();
            }
        }
        if self.tx.send(Request::Uves(uves_sample, start)).is_err() {
            tracing::debug!("audio worker gone; speedbreaker sound dropped");
        }
    }
    /// The speedbreaker's low-pass over the game mix (Hz; 65535 or anything at or above 20 kHz is no filter).
    pub fn set_breaker_filter(&mut self, hz: f32) {
        if let Some(s) = &self.sink {
            s.cutoff.store(hz.max(20.).to_bits(), Ordering::Relaxed);
        }
    }
    /// Slow (or restore) the whole game mix: 1 is normal speed. The moment stings are not affected.
    pub fn set_time_scale(&mut self, scale: f32) {
        if let Some(s) = &self.sink {
            s.speed
                .store(scale.clamp(0.05, 1.0).to_bits(), Ordering::Relaxed);
        }
    }
    /// Drive the Forza-style backwards audio & tape-rewind DSP from the rewind controller.
    pub fn set_rewind(&mut self, state: crate::rewind::RewindAudioState) {
        if let Some(s) = &self.sink {
            s.rewind
                .master
                .store(self.options.master_volume.clamp(0.0, 1.0).to_bits(), Ordering::Relaxed);
            s.rewind
                .speed
                .store(state.speed.clamp(0.0, 3.0).to_bits(), Ordering::Relaxed);
            s.rewind
                .progress
                .store(state.progress.clamp(0.0, 1.0).to_bits(), Ordering::Relaxed);
            if state.engaged_edge {
                s.rewind.engage_seq.fetch_add(1, Ordering::Relaxed);
            }
            if state.resumed_edge {
                s.rewind.resume_seq.fetch_add(1, Ordering::Relaxed);
            }
            s.rewind.active.store(state.active, Ordering::Relaxed);
        }
        // Duck music cleanly while rewinding so the reversed crash/glass & rewind effect take center stage.
        if let Some(music) = &self.music {
            let vol = if state.active {
                self.options.master_volume * self.options.music_volume * 0.15
            } else {
                self.options.master_volume * self.options.music_volume
            };
            music.set_volume(vol);
        }
    }
    /// Clean up any lingering crash takes and collision one-shots when returning to normal play after rewind.
    pub fn finish_rewind(&mut self) {
        if let Some(p) = self.crash.take() {
            p.stop();
        }
        self.reset_vehicle();
    }
    /// Ask for a police radio call (MW speech `event`, `params` speaker first). Dropped while a call is playing or
    /// being prepared: the radio is one voice, as MW's cop speech channel is.
    pub fn radio(&mut self, event: u16, params: Vec<u32>) -> bool {
        if self.options.police_radio.is_none()
            || self.radio_pending > 0
            || self.radio.as_ref().is_some_and(|p| !p.empty())
        {
            return false;
        }
        if self.tx.send(Request::Radio(event, params)).is_ok() {
            self.radio_pending += 1;
            return true;
        }
        false
    }
    /// Sirens: the nearest lit police cars (positions) each drive one siren voice, panned and attenuated like the
    /// traffic engines but carrying further. Fewer cars than voices silence the rest.
    pub fn update_sirens(&mut self, listener: [f32; 3], right: [f32; 3], sirens: &[[f32; 3]]) {
        let mut near: Vec<(f32, f32)> = sirens
            .iter()
            .map(|p| {
                let d = std::array::from_fn::<_, 3, _>(|i| p[i] - listener[i]);
                let distance = d.iter().map(|v| v * v).sum::<f32>().sqrt();
                let pan = (d.iter().zip(right).map(|(v, r)| v * r).sum::<f32>()
                    / distance.max(0.01))
                .clamp(-1., 1.);
                (distance, pan)
            })
            .collect();
        near.sort_by(|a, b| a.0.total_cmp(&b.0));
        for (k, gain) in self.siren_gains.iter().enumerate() {
            let [l, r] = match near.get(k) {
                Some(&(distance, pan)) => {
                    let level = SIREN_LEVEL * self.options.master_volume
                        / (1. + distance * distance / (SIREN_REACH * SIREN_REACH));
                    [
                        level * ((1. - pan) * 0.5).sqrt(),
                        level * ((1. + pan) * 0.5).sqrt(),
                    ]
                }
                None => [0.; 2],
            };
            gain.store([l, r]);
        }
    }
    pub fn collision(&mut self, input: collision::CollisionInput) {
        let Some(controller) = &mut self.collision_controller else {
            return;
        };
        if let Some(cue) = controller.update(&input, 0.) {
            if let Some(player) = self.one_shots.iter().find(|p| p.empty()) {
                tracing::debug!(
                    "collision audio {:?}: impulse {}, splice {}",
                    cue.size,
                    input.impulse_ns,
                    cue.splice_id
                );
                player.set_volume(self.options.master_volume * self.options.crash_volume);
                player.append(cue.source());
            }
        }
    }
    pub fn reset_vehicle(&mut self) {
        if let Some(road) = &mut self.road {
            road.reset();
        }
        for g in &self.road_gains {
            g.store([0.; 2]);
        }
        self.effect_controller.reset();
        self.effect_levels = [0.; 4];
        for g in &self.effect_gains {
            g.store([0.; 2]);
        }
        if let Some(c) = &mut self.collision_controller {
            c.reset();
        }
        self.one_shots = self
            .sink
            .as_ref()
            .map(|s| {
                (0..8)
                    .map(|_| rodio::Player::connect_new(s.mixer()))
                    .collect()
            })
            .unwrap_or_default();
        self.rpm_deltas = [0.; 3];
        self.previous_rpm = 1000.;
    }
    pub fn queue_voice(&mut self, name: &str) {
        if self.voice_queue.len() < 16 {
            self.voice_queue.push_back(name.into());
        }
    }
    /// `CrashStreamEffect::UpdateParams` (BrnCrashStreamEffect.cpp): the player's fatal crash starts the next
    /// crash take. The taken-down case also crashes the player's car fatally, so it uses the same takes.
    pub fn on_wrecked(&mut self) {
        let name = crash_clip(self.crash_takes);
        self.crash_takes = self.crash_takes.wrapping_add(1);
        self.request_clip(Channel::Crash, name);
    }
    /// The HUD sound of a takedown the player made (`presentation::takedown_message`). A takedown with no
    /// message in the table is silent.
    pub fn on_takedown(&mut self, dispatch: bp_runtime::TakedownDispatch) {
        if let Some(message) = presentation::takedown_message(dispatch) {
            self.on_hud_message(message);
        }
    }
    /// A HUD message by its retail name, such as "TDGdGeneral" (`HUDEffect::Notify` with its FindEventMapping,
    /// IsReTrigger and GetFreeVoice rules).
    pub fn on_hud_message(&mut self, message: &str) {
        let id = presentation::cgs_id(message);
        if presentation::is_retrigger(self.hud_since, self.hud_last, id) {
            return;
        }
        let Some(bank) = self.hud.as_mut() else {
            return;
        };
        let Some(hit) = bank.find(id) else {
            return;
        };
        let Some(source) = bank.source(hit.splice) else {
            return;
        };
        let busy: Vec<bool> = self.hud_voices.iter().map(|p| !p.empty()).collect();
        let (free, release) =
            presentation::choose_voice(&busy, &self.hud_choke[..busy.len()], hit.choke);
        for i in release {
            if let Some(p) = connect(&self.sink) {
                self.hud_voices[i] = p;
            }
        }
        let Some(i) = free else {
            return;
        };
        self.hud_voices[i].set_volume(self.options.master_volume * 0.8);
        self.hud_voices[i].append(source);
        self.hud_choke[i] = hit.choke;
        self.hud_last = Some(id);
        self.hud_since = 0.;
    }
    /// The event's opening sting, at the start of its countdown (`event_start_clip`).
    pub fn on_event_start(&mut self, mode: Option<ModeKind>) {
        self.request_clip(Channel::Sting, event_start_clip(mode).to_owned());
    }
    /// The event's finish sting (`event_end_clip`): a rank sting for a placing of 1..=4, else the mode's win or lose.
    pub fn on_event_end(&mut self, mode: Option<ModeKind>, won: bool, rank: Option<u8>) {
        self.request_clip(Channel::Sting, event_end_clip(mode, won, rank));
    }
    /// Event-layer cues (`EventHost::take_cues`). Countdown ticks, GO and checkpoints have no verified retail
    /// stream yet (the start sting already carries the count-in), so they stay silent.
    pub fn on_event_cue(&mut self, cue: crate::events::Cue, mode: Option<ModeKind>) {
        use crate::events::Cue;
        match cue {
            Cue::Finished { won } => self.on_event_end(mode, won, None),
            Cue::Failed => self.on_event_end(mode, false, None),
            Cue::Start(mode) => self.on_event_start(Some(mode)),
            Cue::Countdown(_) | Cue::Go | Cue::Checkpoint => {}
        }
    }
    fn request_clip(&mut self, channel: Channel, name: String) {
        if self.tx.send(Request::Clip(channel, name)).is_err() {
            tracing::debug!("audio worker gone; {channel:?} clip dropped");
        }
    }
    pub fn next_track(&mut self) {
        self.music = self
            .sink
            .as_ref()
            .map(|s| rodio::Player::connect_new(s.mixer()));
        self.music_pending = false;
        self.music_name = None;
    }
    pub fn tick(&mut self, dt: f32, frame: Frame) {
        if let Some(c) = &mut self.collision_controller {
            c.advance(dt);
        }
        self.hud_since += dt;
        for _ in 0..8 {
            let Ok(msg) = self.rx.try_recv() else {
                break;
            };
            match msg {
                Loaded::Road(r) => {
                    for (i, pcm) in r.loops.into_iter().enumerate() {
                        self.add_loop(pcm, self.road_gains[i].clone());
                    }
                    self.road = Some(road::Controller::new(r.surfaces));
                }
                Loaded::Effects(e) => {
                    for (i, pcm) in [e.boost_loop, e.boost_stream, e.speed_stream, e.gear_whine]
                        .into_iter()
                        .enumerate()
                    {
                        if let Some(pcm) = pcm {
                            self.add_loop(pcm, self.effect_gains[i].clone());
                            tracing::info!("retail vehicle layer {i} ready");
                        }
                    }
                }
                Loaded::Radio(pcm) => {
                    self.radio_pending = self.radio_pending.saturating_sub(1);
                    tracing::info!(
                        "police radio: playing a {:.1} s call",
                        pcm.samples.len() as f32 / pcm.rate.max(1) as f32
                    );
                    if self.radio.is_none() {
                        self.radio = connect(&self.sink);
                    }
                    if let Some(p) = &self.radio {
                        p.set_volume(self.options.master_volume * RADIO_LEVEL);
                        p.append(pcm.buffer());
                    }
                }
                Loaded::Moment(_) if std::mem::take(&mut self.drop_moment) => {}
                Loaded::Uves(_, true) if !self.breaker_on => {}
                Loaded::Uves(pcm, looped) => {
                    let player = connect_direct(&self.sink);
                    if let Some(p) = &player {
                        p.set_volume(self.options.master_volume * UVES_LEVEL);
                        p.append(if looped { pcm.looped() } else { pcm.buffer() });
                        tracing::info!(
                            "MW speedbreaker sound: {:.1} s{}",
                            pcm.samples.len() as f32
                                / pcm.channels.max(1) as f32
                                / pcm.rate.max(1) as f32,
                            if looped { ", looped" } else { "" }
                        );
                    }
                    if looped {
                        self.uves_loop = player;
                    } else {
                        self.uves = player;
                    }
                }
                Loaded::Moment(pcm) => {
                    self.moment = connect_direct(&self.sink);
                    if let Some(p) = &self.moment {
                        p.set_volume(self.options.master_volume * MOMENT_LEVEL);
                        p.append(pcm.buffer());
                        tracing::info!(
                            "MW moment sound: {:.1} s",
                            pcm.samples.len() as f32
                                / pcm.channels.max(1) as f32
                                / pcm.rate.max(1) as f32
                        );
                    }
                }
                Loaded::RadioFailed => {
                    self.radio_pending = self.radio_pending.saturating_sub(1);
                    tracing::info!("police radio: no line for that call");
                }
                Loaded::Siren(pcm) => {
                    // the voices start a third of the loop apart so several sirens do not wail in unison
                    let frames = pcm.samples.len() / pcm.channels.max(1) as usize;
                    for (k, gain) in self.siren_gains.iter().enumerate() {
                        if let Some(s) = &self.sink {
                            s.mixer().add(LoopSource {
                                pcm: pcm.clone(),
                                at: (frames * k / SIREN_VOICES) * 2,
                                gain: gain.clone(),
                                target: [0.; 2],
                                smooth: [0.; 2],
                            });
                        }
                    }
                    tracing::info!(
                        "retail siren ready ({SIREN_BANK}, {} s loop)",
                        frames as f32 / pcm.rate as f32
                    );
                }
                Loaded::Collisions(bank) => {
                    self.collision_controller = Some(collision::CollisionController::new(bank));
                }
                Loaded::Environment(c) => {
                    let requested = self.options.track.as_deref().unwrap_or("Guns_And_Roses");
                    self.playlist = c
                        .songs
                        .iter()
                        .position(|s| s.stream.eq_ignore_ascii_case(requested))
                        .unwrap_or(0);
                    self.catalog = Some(c);
                }
                Loaded::RemoteFailed(id) => {
                    self.remote_pending.retain(|&v| v != id);
                    if let Some(&(_, asset)) = self.remote_desired.iter().find(|v| v.0 == id) {
                        self.remote_failed.insert(asset);
                    }
                }
                Loaded::Remote(id, asset, c, partials) => {
                    self.remote_pending.retain(|&v| v != id);
                    if self.remotes.len() >= 8
                        || !self.remote_desired.contains(&(id, asset))
                        || self.remotes.iter().any(|r| r.id == id)
                    {
                        continue;
                    }
                    let shared = Arc::new(MixState::new(Mix::default()));
                    let gain = Arc::new(StereoGain::new([0.; 2]));
                    let alive = Arc::new(AtomicBool::new(true));
                    if let Some(s) = &self.sink {
                        s.mixer().add(RemoteSource {
                            source: EngineSource {
                                accel: ginsu::Player::new(c.engine.accel.clone()),
                                decel: ginsu::Player::new(c.engine.decel.clone()),
                                shared: shared.clone(),
                                mix: Mix::default(),
                                count: 0,
                            },
                            gain: gain.clone(),
                            alive: alive.clone(),
                            channel: 0,
                            sample: 0.,
                            smooth: [0.; 2],
                            target: [0.; 2],
                            samples: 0,
                        });
                        for (i, pcm) in partials.into_iter().enumerate() {
                            s.mixer().add(RemoteSource {
                                source: PartialSource {
                                    pcm,
                                    partial: c.partials[i].clone(),
                                    shared: shared.clone(),
                                    pos: 0.,
                                    gain: 0.,
                                    pitch: 1.,
                                    target_gain: 0.,
                                    target_pitch: 1.,
                                    count: 0,
                                },
                                gain: gain.clone(),
                                alive: alive.clone(),
                                channel: 0,
                                sample: 0.,
                                smooth: [0.; 2],
                                target: [0.; 2],
                                samples: 0,
                            });
                        }
                    }
                    tracing::info!("traffic engine loop started {id}/{asset:x}");
                    self.remotes.push(Remote {
                        id,
                        asset,
                        catalog: c,
                        shared,
                        gain,
                        alive,
                        previous_rpm: 1000.,
                    });
                }

                Loaded::Ready(c) => {
                    if let Some(s) = &self.sink {
                        s.mixer().add(EngineSource {
                            accel: ginsu::Player::new(c.engine.accel.clone()),
                            decel: ginsu::Player::new(c.engine.decel.clone()),
                            shared: self.shared.clone(),
                            mix: Mix::default(),
                            count: 0,
                        });
                    }
                    let requested = self.options.track.as_deref().unwrap_or("Guns_And_Roses");
                    self.playlist = c
                        .songs
                        .iter()
                        .position(|s| s.stream.eq_ignore_ascii_case(requested))
                        .unwrap_or(0);
                    if self.options.track.is_some()
                        && !c
                            .songs
                            .iter()
                            .any(|s| s.stream.eq_ignore_ascii_case(requested))
                    {
                        tracing::warn!("unknown music track {requested}; using retail playlist");
                    }
                    self.catalog = Some(c);
                }
                Loaded::Tyre(p) => {
                    self.add_loop(p, self.tyre_gain.clone());
                    tracing::info!("retail tyre bank ready");
                }
                Loaded::Partial(i, p) => {
                    if let (Some(c), Some(s)) = (&self.catalog, &self.sink) {
                        s.mixer().add(PartialSource {
                            pcm: p,
                            partial: c.partials[i].clone(),
                            shared: self.shared.clone(),
                            pos: 0.,
                            gain: 0.,
                            pitch: 1.,
                            target_gain: 0.,
                            target_pitch: 1.,
                            count: 0,
                        });
                    }
                }
                Loaded::Ambient(name, p) => {
                    let gain = Arc::new(StereoGain::new([0.; 2]));
                    self.add_loop(p, gain.clone());
                    self.emitter_gains.insert(name.clone(), [0.; 2]);
                    self.ambient.insert(name, gain);
                }
                Loaded::Bed(name, p) => {
                    self.bed_pending = false;
                    if self.region_name.as_deref() == Some(&name) {
                        if let Some(s) = &self.sink {
                            let player = rodio::Player::connect_new(s.mixer());
                            player.set_volume(0.);
                            player.append(p.looped());
                            self.beds.push((name.clone(), player, 0.));
                            tracing::info!("retail regional ambience {name}");
                        }
                    }
                }
                Loaded::BedFile(name, p) => {
                    self.bed_pending = false;
                    if self.region_name.as_deref() == Some(&name) {
                        if let Some(s) = &self.sink {
                            let player = rodio::Player::connect_new(s.mixer());
                            player.set_volume(0.);
                            player.append(p.looped());
                            self.beds.push((name.clone(), player, 0.));
                            tracing::info!("retail regional ambience {name}");
                        }
                    }
                }
                Loaded::Stream(name, true, p) => {
                    self.voice_pending = false;
                    if let Some(s) = &self.speech {
                        s.set_volume(self.options.master_volume * 0.8);
                        s.append(p.buffer());
                        tracing::info!("retail voice {name}");
                    }
                }
                Loaded::Stream(name, false, p) => {
                    if self.music_name.as_deref() == Some(&name) {
                        self.music_pending = false;
                        if let Some(s) = &self.music {
                            s.set_volume(self.options.master_volume * self.options.music_volume);
                            s.append(p.buffer());
                            tracing::info!("retail music {name}");
                        }
                    }
                }
                Loaded::StreamFile(name, true, p) => {
                    self.voice_pending = false;
                    if let Some(s) = &self.speech {
                        s.set_volume(self.options.master_volume * 0.8);
                        s.append(p);
                        tracing::info!("retail voice {name}");
                    }
                }
                Loaded::StreamFile(name, false, p) => {
                    if self.music_name.as_deref() == Some(&name) {
                        self.music_pending = false;
                        if let Some(s) = &self.music {
                            s.set_volume(self.options.master_volume * self.options.music_volume);
                            s.append(p);
                            tracing::info!("retail music {name}");
                        }
                    }
                }
                Loaded::Failed(e) => {
                    tracing::warn!("{e}");
                    self.music_pending = false;
                    self.voice_pending = false;
                    self.options.music = false;
                }
                Loaded::StreamFailed(e, voice) => {
                    tracing::warn!("{e}");
                    if voice {
                        self.voice_pending = false;
                    } else {
                        self.music_pending = false;
                        self.options.music = false;
                    }
                }
                Loaded::Hud(bank) => {
                    tracing::info!("retail HUD sound table ready");
                    self.hud = Some(bank);
                }
                Loaded::Clip(channel, name, clip) => {
                    let gain = self.options.master_volume
                        * match channel {
                            Channel::Crash => self.options.crash_volume,
                            Channel::Sting => 0.8,
                        };
                    let player = match channel {
                        Channel::Sting => {
                            self.sting = connect(&self.sink);
                            self.sting.as_ref()
                        }
                        Channel::Crash => {
                            self.crash = connect(&self.sink);
                            self.crash.as_ref()
                        }
                    };
                    if let Some(p) = player {
                        p.set_volume(gain);
                        match clip {
                            Clip::Pcm(pcm) => p.append(pcm.buffer()),
                            Clip::File(w) => p.append(w),
                        }
                        tracing::info!("retail {channel:?} {name}");
                    }
                }
                Loaded::ClipFailed(e) => tracing::warn!("{e}"),
                Loaded::BedFailed(e) => {
                    tracing::warn!("{e}");
                    self.bed_pending = false;
                }
            }
        }
        let Some(c) = &self.catalog else {
            return;
        };
        let unity = ((frame.rpm - 1000.) / (frame.max_rpm - 1000.).max(1.)).clamp(0., 1.);
        let normalized_rpm = 1000. + 9000. * cubic(c.engine.rpm_map, unity).clamp(0., 1.);
        self.rpm_deltas[self.rpm_delta_index] =
            (normalized_rpm - self.previous_rpm) / (dt * 60.).max(0.001);
        self.rpm_delta_index = (self.rpm_delta_index + 1) % 3;
        let delta = self.rpm_deltas.iter().sum::<f32>() / 3.;
        self.previous_rpm = normalized_rpm;
        let mut mix = engine_mix(&c.engine, frame, delta);
        if let Some(road) = &mut self.road {
            for (i, gain) in road
                .update(
                    dt,
                    frame.road_surfaces,
                    if frame.crashed { 0. } else { frame.speed },
                )
                .into_iter()
                .enumerate()
            {
                self.road_gains[i].store(gain.map(|g| g * self.options.master_volume));
            }
        }
        let effects = self
            .effect_controller
            .update(dt, frame.boosting, frame.crashed, frame.speed);
        if let Some(edge) = effects.boost_edge {
            tracing::debug!("boost audio {edge:?}");
        }
        let targets = [
            if effects.boost_active { 0.4 } else { 0. },
            if effects.boost_stream { 0.35 } else { 0. },
            if effects.speed_stream {
                effects.high_speed_mix * 0.25
            } else {
                0.
            },
            if frame.crashed {
                0.
            } else {
                (frame.speed / 45.).clamp(0., 1.) * 0.12
            },
        ];
        for i in 0..4 {
            let fade = if targets[i] > self.effect_levels[i] {
                0.015
            } else {
                vehicle_effects::BOOST_RELEASE_SECONDS
            };
            if targets[i] >= self.effect_levels[i] {
                self.effect_levels[i] +=
                    (targets[i] - self.effect_levels[i]) * (dt / fade).clamp(0., 1.);
            } else {
                self.effect_levels[i] = (self.effect_levels[i] - dt * 0.4 / fade).max(targets[i]);
            }
            self.effect_gains[i].store([self.effect_levels[i] * self.options.master_volume; 2]);
        }

        mix.accel *= self.options.master_volume;
        mix.decel *= self.options.master_volume;
        mix.loop_gain *= self.options.master_volume;
        self.shared.store(mix);
        self.tyre_gain
            .store([mix.tyre * self.options.master_volume; 2]);
        self.spatial_timer += dt;
        if self.spatial_timer >= 0.05 {
            self.spatial_timer = 0.;
            for gain in self.emitter_gains.values_mut() {
                *gain = [0.; 2];
            }

            for e in &c.emitters {
                let d = [
                    e.position[0] - frame.listener[0],
                    e.position[1] - frame.listener[1],
                    e.position[2] - frame.listener[2],
                ];
                let distance = (d.iter().map(|x| x * x).sum::<f32>()).sqrt();
                if e.radius <= 0. || distance >= e.radius {
                    continue;
                }
                let gain = distance_gain(1. - distance / e.radius)
                    * self.options.master_volume
                    * self.options.ambience_volume
                    * 0.3;
                let pan = if distance > 0.01 {
                    (d.iter().zip(frame.right).map(|(a, b)| a * b).sum::<f32>() / distance)
                        .clamp(-1., 1.)
                } else {
                    0.
                };
                let stereo = [
                    gain * ((1. - pan) * 0.5).sqrt(),
                    gain * ((1. + pan) * 0.5).sqrt(),
                ];
                let Some(entry) = self.emitter_gains.get_mut(&e.name) else {
                    continue;
                };
                for i in 0..2 {
                    entry[i] = entry[i].max(stereo[i]);
                }
            }
            for (name, g) in &self.ambient {
                g.store(self.emitter_gains.get(name).copied().unwrap_or([0.; 2]));
            }
        }
        self.region_timer += dt;
        if self.region_timer >= 5. && !self.bed_pending {
            self.region_timer = 0.;
            let region = c.regions.at(frame.position) as usize;
            if let Some(name) = catalog::BED_NAMES.get(region) {
                if self.region_name.as_deref() != Some(name) {
                    self.region_name = Some((*name).into());
                    self.bed_pending = self.tx.send(Request::Bed((*name).into())).is_ok();
                }
            }
        }
        for (name, p, gain) in &mut self.beds {
            let active = self.region_name.as_deref() == Some(name);
            *gain = (*gain + if active { dt / 2. } else { -dt / 2. }).clamp(0., 1.);
            p.set_volume(*gain * self.options.master_volume * self.options.ambience_volume * 0.2);
        }
        self.beds
            .retain(|(name, _, gain)| *gain > 0. || self.region_name.as_deref() == Some(name));
        let speaking = self.voice_pending
            || self.speech.as_ref().is_some_and(|s| !s.empty())
            || self.sting.as_ref().is_some_and(|s| !s.empty());
        if let Some(p) = &self.music {
            let music = self.options.master_volume * self.options.music_volume;
            p.set_volume(if speaking { music / 3. } else { music });
        }
        if self.options.music
            && !self.music_pending
            && self.music.as_ref().is_some_and(rodio::Player::empty)
            && !c.songs.is_empty()
        {
            let song = &c.songs[self.playlist];
            tracing::info!("EA Trax: {} — {}", song.artist, song.title);
            if self
                .tx
                .send(Request::Stream(song.stream.clone(), false))
                .is_ok()
            {
                self.music_name = Some(song.stream.clone());
                self.music_pending = true;
                self.playlist = (self.playlist + 1) % c.songs.len();
            } else {
                self.options.music = false;
            }
        }
        if !self.voice_pending && self.speech.as_ref().is_some_and(rodio::Player::empty) {
            if let Some(name) = self.voice_queue.pop_front() {
                self.voice_pending = self.tx.send(Request::Stream(name, true)).is_ok();
            }
        }
    }
}
use anyhow::Context;

/// Headless asset/decoder proof. Does not assert that the device produced sound.
pub fn audit(root: &Path, vehicle: &str, out: &Path, stream: Option<&str>) -> anyhow::Result<()> {
    std::fs::create_dir_all(out)?;
    let mut c = Catalog::load(root, vehicle)?;
    c.load_maps()?;
    anyhow::ensure!(
        !c.emitters.is_empty() && c.emitter_waves.len() == c.emitter_names.len(),
        "world emitter catalog incomplete"
    );
    let decoder = Decoder::new(out.join("cache"));
    let shared = Arc::new(MixState::new(Mix::default()));
    let mut partials = Vec::new();
    for partial in &c.partials {
        let pcm = decoder.decode(&partial.bytes, "snr", 0, None)?;
        partials.push(PartialSource {
            pcm,
            partial: partial.clone(),
            shared: shared.clone(),
            pos: 0.,
            gain: 0.,
            pitch: 1.,
            target_gain: 0.,
            target_pitch: 1.,
            count: 0,
        });
    }
    let mut a = ginsu::Player::new(c.engine.accel.clone());
    let mut d = ginsu::Player::new(c.engine.decel.clone());
    let rate = 44100;
    let mut samples = Vec::with_capacity(rate as usize * 12);
    for i in 0..rate * 12 {
        let t = i as f32 / rate as f32;
        let x = if t < 6. { t / 6. } else { (12. - t) / 6. };
        let f = Frame {
            rpm: 1000. + x * 6000.,
            throttle: if t < 6. { 1. } else { 0. },
            ..Default::default()
        };
        let m = engine_mix(&c.engine, f, if t < 6. { 10. } else { -10. });
        shared.store(m);
        samples.push(
            (a.next(m.rpm, rate) * m.accel + d.next(m.rpm, rate) * m.decel) * 0.35
                + partials.iter_mut().map(|s| s.next().unwrap()).sum::<f32>(),
        );
    }
    anyhow::ensure!(
        samples.iter().all(|s| s.is_finite()) && samples.iter().any(|s| s.abs() > 0.001),
        "engine output is silent or nonfinite (master {})",
        c.engine.master
    );
    codec::write_wav(
        &out.join("engine-rpm-sweep.wav"),
        &Pcm {
            rate,
            channels: 1,
            samples: Arc::new(samples),
        },
    )?;
    let skid = catalog::resources(&root.join("SOUND/AEMS/SKIDS.BUNDLE"), &[0xa022])?
        .into_iter()
        .next()
        .context("missing skid bank")?;
    let tyre = decoder.decode(catalog::body(&skid.data)?, "abk", 1, None)?;
    codec::write_wav(&out.join("tyre.wav"), &tyre)?;
    let mut emitter_names = c.emitter_waves.keys().collect::<Vec<_>>();
    emitter_names.sort();
    if let Some(name) = emitter_names.first() {
        let p = decoder.decode(&c.emitter_waves[*name], "snr", 0, None)?;
        codec::write_wav(&out.join("ambient.wav"), &p)?;
    }
    if let Some(name) = stream {
        let s = c
            .streams
            .get(&name.to_ascii_lowercase())
            .context("unknown stream (see catalog.txt)")?;
        let p = decoder.decode(&s.header, "snr", 0, Some(&s.sns))?;
        codec::write_wav(&out.join("stream.wav"), &p)?;
    }
    let region = c.regions.at([2040., 0., -1060.]) as usize;
    if let Some(name) = catalog::BED_NAMES.get(region) {
        let s = c
            .streams
            .get(&name.to_ascii_lowercase())
            .context("ambience bed missing")?;
        let p = decoder.decode(&s.header, "snr", 0, Some(&s.sns))?;
        codec::write_wav(&out.join("regional-ambience.wav"), &p)?;
    }
    let report=format!("vehicle={vehicle}\nengine_rpm={}..{}\nengine_master={}\nsongs={}\nstreams={}\nworld_emitters={}\nemitter_waves={}\n\nSONGS\n{}\n\nSTREAMS\n{}\n\nEMITTERS\n{}\n",c.engine.idle,c.engine.max,c.engine.master,c.songs.len(),c.streams.len(),c.emitters.len(),c.emitter_waves.len(),c.songs.iter().map(|s|format!("{}: {} — {}",s.stream,s.artist,s.title)).collect::<Vec<_>>().join("\n"),{let mut names=c.streams.values().map(|s|format!("{} | {}",s.name,s.path)).collect::<Vec<_>>();names.sort();names.join("\n")},c.emitter_names.join("\n"));
    std::fs::write(out.join("catalog.txt"), report)?;
    println!("retail audio verified: {} songs, {} streams, {} emitter positions, {} emitter waves; output {}",c.songs.len(),c.streams.len(),c.emitters.len(),c.emitter_waves.len(),out.display());
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn loop_preserves_stereo_and_wraps_by_frames() {
        let p = Pcm {
            rate: 44100,
            channels: 2,
            samples: Arc::new(vec![0.2, -0.4, 0.6, -0.8]),
        };
        let mut l = LoopSource {
            pcm: p,
            at: 0,
            gain: Arc::new(StereoGain::new([1.; 2])),
            target: [1.; 2],
            smooth: [1.; 2],
        };
        assert_eq!(
            (0..6).map(|_| l.next().unwrap()).collect::<Vec<_>>(),
            vec![0.2, -0.4, 0.6, -0.8, 0.2, -0.4]
        );
    }
    #[test]
    fn authored_emitter_distance_curve() {
        assert_eq!(distance_gain(0.), 0.);
        assert_eq!(distance_gain(1.), 1.);
        assert!((distance_gain(0.5) - 0.2929).abs() < 0.003);
    }
}

/// Prepare portable PCM for Android, where the Windows codec executable cannot run.
/// Uses the same content hashes and validation as the runtime cache reader.
/// HOST VALUE: MW moment sound level against the master.
const MOMENT_LEVEL: f32 = 1.0;
/// HOST VALUE: the speedbreaker stingers' level against the master.
const UVES_LEVEL: f32 = 1.0;

/// Choose, read and decode an MW moment sound (kept in stereo).
fn moment_sound(
    db: &mut mw_speech::SpeechDb,
    decoder: &Decoder,
    event: u16,
    params: &[u32],
) -> anyhow::Result<Option<Pcm>> {
    let Some(spans) = db.choose(event, params)? else {
        return Ok(None);
    };
    let Some(bytes) = db.read(&spans)?.into_iter().next() else {
        return Ok(None);
    };
    Ok(Some(decoder.decode(&bytes, "asf", 0, None)?))
}

/// HOST VALUES: police radio level against the master, and the pause between the phrases of one call (s).
const RADIO_LEVEL: f32 = 0.9;
const RADIO_GAP: f32 = 0.12;

/// Choose, read and decode one police radio call; the phrases are joined with a short pause.
fn radio_call(
    db: &mut mw_speech::SpeechDb,
    decoder: &Decoder,
    event: u16,
    params: &[u32],
) -> anyhow::Result<Option<Pcm>> {
    // a cop whose voice never recorded this line hands it to another cop voice (3-8), as MW's voice pool would
    let mut spans = db.choose(event, params)?;
    if spans.is_none() && params.first().is_some_and(|&s| s >= 3) {
        for v in 3..=8u32 {
            let mut p = params.to_vec();
            p[0] = v;
            if let Some(s) = db.choose(event, &p)? {
                spans = Some(s);
                break;
            }
        }
    }
    let Some(spans) = spans else { return Ok(None) };
    let mut rate = 0;
    let mut out: Vec<f32> = Vec::new();
    for bytes in db.read(&spans)? {
        let pcm = decoder.decode(&bytes, "asf", 0, None)?;
        anyhow::ensure!(rate == 0 || pcm.rate == rate, "mixed speech sample rates");
        rate = pcm.rate;
        if !out.is_empty() {
            out.extend(std::iter::repeat_n(0.0, (RADIO_GAP * rate as f32) as usize));
        }
        // mono: take the first channel of each frame
        out.extend(
            pcm.samples
                .chunks(pcm.channels.max(1) as usize)
                .map(|f| f[0]),
        );
    }
    if out.is_empty() {
        return Ok(None);
    }
    Ok(Some(Pcm {
        rate,
        channels: 1,
        samples: Arc::new(out),
    }))
}

/// The retail siren: Burnout's emergency-vehicle boost bank (`SOUND/AEMS/BOOST_BANK_SIREN.BUNDLE`). Its authored
/// loop (the 4th sample, 0.32 s at 44.1 kHz) is a yelp sweeping ~440-880 Hz; the other three are one-shots.
const SIREN_BANK: &str = "BOOST_BANK_SIREN";
/// HOST VALUES: siren voices, level and the distance (m) at which a siren is at half level.
const SIREN_VOICES: usize = 3;
const SIREN_LEVEL: f32 = 0.55;
const SIREN_REACH: f32 = 45.;

/// Decode every police radio line the radio can call into `cache` (an Android audio cache). Returns the count.
pub fn prepare_police_radio(speech: &Path, cache: &Path) -> anyhow::Result<usize> {
    let db = mw_speech::SpeechDb::load(speech)?;
    let decoder = Decoder::new(cache.to_owned());
    let mut spans = db.all_spans_for(&mw_speech::event::RADIO)?;
    // the pursuit-start sting (NISAUDIO), when its files are beside the cop speech
    if let Ok(mut moments) = mw_speech::SpeechDb::load_named(speech, "NISAUDIO") {
        if let Some(s) = moments.choose(
            mw_speech::moment::SOUND_FX_SELECT,
            &mw_speech::moment::SPOT_COP_CAMERA,
        )? {
            for bytes in moments.read(&s)? {
                decoder.decode(&bytes, "asf", 0, None)?;
            }
            tracing::info!("pursuit-start sting cached");
        }
    }
    for (i, chunk) in spans.chunks(64).enumerate() {
        for bytes in db.read(chunk)? {
            decoder.decode(&bytes, "asf", 0, None)?;
        }
        tracing::info!(
            "police radio cache: {}/{}",
            (i * 64 + chunk.len()).min(spans.len()),
            spans.len()
        );
    }
    Ok(spans.len())
}

/// Decode only the siren loop into `cache` (an Android audio cache can take the one new entry).
pub fn prepare_siren(root: &Path, cache: &Path) -> anyhow::Result<()> {
    let pcm =
        vehicle_effects::bank_authored_loop(root, SIREN_BANK, &Decoder::new(cache.to_owned()))?;
    tracing::info!(
        "siren: {} Hz, {} ch, {:.2} s",
        pcm.rate,
        pcm.channels,
        pcm.samples.len() as f32 / pcm.channels.max(1) as f32 / pcm.rate as f32
    );
    Ok(())
}

pub fn prepare_mobile_cache(root: &Path, vehicle: &str, cache: &Path) -> anyhow::Result<()> {
    let mut catalog = Catalog::load(root, vehicle)?;
    catalog.load_maps()?;
    let decoder = Decoder::new(cache.to_owned());
    for partial in &catalog.partials {
        decoder.decode(&partial.bytes, "snr", 0, None)?;
    }
    for resource in catalog::resources(&root.join("SOUND/AEMS/SKIDS.BUNDLE"), &[0xa022])? {
        decoder.decode(catalog::body(&resource.data)?, "abk", 1, None)?;
    }
    for bytes in catalog.emitter_waves.values() {
        decoder.decode(bytes, "snr", 0, None)?;
    }
    road::Road::load(root, &decoder)?;
    catalog::prepare_engine_loops(root, &decoder)?;
    vehicle_effects::LoadedVehicleEffects::load(&catalog, &decoder)?;
    collision::CollisionBank::prepare(root, &decoder)?;
    presentation::Bank::prepare(root, &decoder)?;
    if let Err(e) = vehicle_effects::bank_authored_loop(root, SIREN_BANK, &decoder) {
        tracing::warn!("siren bank: {e:#}");
    }
    let mut streams = catalog.streams.values().collect::<Vec<_>>();
    streams.sort_by(|a, b| a.name.cmp(&b.name));
    for (index, stream) in streams.iter().enumerate() {
        decoder
            .decode(&stream.header, "snr", 0, Some(&stream.sns))
            .with_context(|| format!("prepare mobile stream {}", stream.name))?;
        if index % 25 == 0 || index + 1 == streams.len() {
            tracing::info!("mobile PCM cache: {}/{} streams", index + 1, streams.len());
        }
    }
    Ok(())
}

#[cfg(test)]
mod realtime_tests {
    use super::*;
    #[test]
    fn limiter_is_bounded_finite_and_preserves_quiet_samples() {
        for v in [-1000., -2., -1., -0.8, -0.5, 0., 0.5, 0.8, 1., 2., 1000.] {
            let out = limit_sample(v);
            assert!(out.is_finite() && out.abs() <= 1.);
            if v.abs() <= 0.8 {
                assert_eq!(v, out);
            }
        }
        assert_eq!(limit_sample(f32::NAN), 0.);
        assert_eq!(limit_sample(f32::INFINITY), 0.);
    }
    #[test]
    fn controls_update_without_waiting_and_stopped_remote_terminates() {
        let state = MixState::new(Mix::default());
        state.store(Mix {
            rpm: 4000.,
            throttle: 0.5,
            ..Default::default()
        });
        assert_eq!(state.load().rpm, 4000.);
        let alive = Arc::new(AtomicBool::new(true));
        let mut source = RemoteSource {
            source: Pcm {
                rate: 44100,
                channels: 1,
                samples: Arc::new(vec![1.; 128]),
            }
            .looped(),
            gain: Arc::new(StereoGain::new([1., 0.])),
            alive: alive.clone(),
            channel: 0,
            sample: 0.,
            smooth: [0.; 2],
            target: [0.; 2],
            samples: 0,
        };
        assert!(source.next().unwrap() > 0.);
        assert_eq!(source.next(), Some(0.));
        alive.store(false, Ordering::Relaxed);
        assert_eq!(source.next(), None);
    }
}

#[cfg(test)]
mod cue_tests {
    use super::*;
    #[test]
    fn event_stings_follow_the_console_mode_table() {
        assert_eq!(event_start_clip(Some(ModeKind::Race)), "RaceStartRolling");
        assert_eq!(
            event_start_clip(Some(ModeKind::Pursuit)),
            "RaceStartRolling"
        );
        assert_eq!(event_start_clip(Some(ModeKind::RoadRage)), "RoadRageStart");
        assert_eq!(
            event_start_clip(Some(ModeKind::BurningRoute)),
            "car_chal_start"
        );
        assert_eq!(event_start_clip(Some(ModeKind::StuntRun)), "StuntStart");
        assert_eq!(event_start_clip(Some(ModeKind::MarkedMan)), "marked_man");
        assert_eq!(event_start_clip(None), "RaceStart0");
        assert_eq!(event_end_clip(Some(ModeKind::Race), true, None), "Race_Win");
        assert_eq!(
            event_end_clip(Some(ModeKind::Race), false, None),
            "Race_Lose"
        );
        assert_eq!(
            event_end_clip(Some(ModeKind::RoadRage), true, None),
            "RR_win"
        );
        assert_eq!(
            event_end_clip(Some(ModeKind::RoadRage), false, None),
            "RR_lose"
        );
        assert_eq!(
            event_end_clip(Some(ModeKind::BurningRoute), true, None),
            "car_chal_win"
        );
        assert_eq!(
            event_end_clip(Some(ModeKind::BurningRoute), false, None),
            "Race_Lose"
        );
    }
    #[test]
    fn placings_one_to_four_use_rank_stings() {
        assert_eq!(
            event_end_clip(Some(ModeKind::Race), true, Some(1)),
            "00Race_End_RANK_01"
        );
        assert_eq!(
            event_end_clip(Some(ModeKind::Race), false, Some(4)),
            "00Race_End_RANK_04"
        );
        assert_eq!(
            event_end_clip(Some(ModeKind::Race), true, Some(5)),
            "Race_Win"
        );
        assert_eq!(
            event_end_clip(Some(ModeKind::Race), true, Some(0)),
            "Race_Win"
        );
    }
    #[test]
    fn crash_takes_cycle_through_fifteen_streams() {
        assert_eq!(crash_clip(0), "Crash00");
        assert_eq!(crash_clip(14), "Crash14");
        assert_eq!(crash_clip(15), "Crash00");
        assert_eq!(crash_clip(16), "Crash01");
    }
}
