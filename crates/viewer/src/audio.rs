//! Synthesised crash sounds (impact thud, crunch, glass, clang, wheel rip). The original's sound
//! banks are not decoded, so these are generated; they only mark the events. Playback through
//! `rodio`; the viewer runs silently when no output device is available.

use rodio::buffer::SamplesBuffer;
use std::num::NonZero;

const RATE: u32 = 44_100;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Sound {
    Impact,
    Crunch,
    GlassCrack,
    GlassSmash,
    Clang,
    WheelRip,
}

struct Noise(u32);

impl Noise {
    fn next(&mut self) -> f32 {
        self.0 = self.0.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        (self.0 >> 8) as f32 / (1u32 << 23) as f32 - 1.0
    }
}

fn env(t: f32, decay: f32) -> f32 {
    (-t / decay).exp()
}

fn render(sound: Sound) -> Vec<f32> {
    let secs = match sound {
        Sound::Impact => 0.6,
        Sound::Crunch => 0.5,
        Sound::GlassCrack => 0.15,
        Sound::GlassSmash => 0.9,
        Sound::Clang => 0.8,
        Sound::WheelRip => 0.7,
    };
    let n = (secs * RATE as f32) as usize;
    let mut noise = Noise(0x1234_5678 ^ sound as u32 * 7919);
    let mut out = vec![0.0f32; n];
    let mut lp = 0.0f32;
    let mut lp2 = 0.0f32;
    let tau = std::f32::consts::TAU;
    for (i, o) in out.iter_mut().enumerate() {
        let t = i as f32 / RATE as f32;
        let w = noise.next();
        *o = match sound {
            Sound::Impact => {
                lp += 0.08 * (w - lp);
                (tau * (70.0 - 30.0 * t) * t).sin() * env(t, 0.18) * 0.8 + lp * env(t, 0.12) * 1.6
            }
            Sound::Crunch => {
                lp += 0.35 * (w - lp);
                lp2 += 0.05 * (lp - lp2);
                let gate = 0.5 + 0.5 * (tau * 37.0 * t).sin().signum();
                (lp - lp2) * 2.5 * env(t, 0.22) * (0.6 + 0.4 * gate)
            }
            Sound::GlassCrack => {
                let hp = w - lp;
                lp += 0.4 * (w - lp);
                hp * env(t, 0.02) + (tau * 5200.0 * t).sin() * env(t, 0.03) * 0.3
            }
            Sound::GlassSmash => {
                let hp = w - lp;
                lp += 0.5 * (w - lp);
                // a burst of shards: short decaying tones at pseudo-random offsets
                let mut shards = 0.0;
                for k in 0..14u32 {
                    let start = (k as f32 * 0.053 + (k * k % 7) as f32 * 0.011) % 0.6;
                    if t >= start {
                        let f = 2800.0 + ((k * 977) % 4200) as f32;
                        shards += (tau * f * (t - start)).sin() * env(t - start, 0.04) * 0.18;
                    }
                }
                hp * env(t, 0.12) * 0.7 + shards
            }
            Sound::Clang => {
                let s = (tau * 420.0 * t).sin() + 0.7 * (tau * 1130.0 * t).sin() + 0.5 * (tau * 1970.0 * t).sin() + 0.3 * (tau * 3120.0 * t).sin();
                s * env(t, 0.25) * 0.35 + w * env(t, 0.01) * 0.6
            }
            Sound::WheelRip => {
                lp += 0.12 * (w - lp);
                lp * env(t, 0.3) * 2.0 + (tau * 55.0 * t).sin() * env(t, 0.2) * 0.6
            }
        };
    }
    out
}

pub struct Audio {
    sink: Option<rodio::MixerDeviceSink>,
    buffers: Vec<(Sound, Vec<f32>)>,
    last: std::collections::HashMap<Sound, f32>,
    clock: f32,
}

impl Audio {
    /// Open the default output; silent if there is none.
    pub fn new() -> Self {
        let sink = match rodio::DeviceSinkBuilder::open_default_sink() {
            Ok(mut s) => {
                s.log_on_drop(false);
                Some(s)
            }
            Err(e) => {
                tracing::warn!("no audio output ({e}); crash sounds are off");
                None
            }
        };
        let buffers = [Sound::Impact, Sound::Crunch, Sound::GlassCrack, Sound::GlassSmash, Sound::Clang, Sound::WheelRip].into_iter().map(|s| (s, render(s))).collect();
        Audio { sink, buffers, last: Default::default(), clock: 0.0 }
    }

    pub fn tick(&mut self, dt: f32) {
        self.clock += dt;
    }

    /// Play a sound at `volume` (0..1); the same sound is not retriggered within 60 ms.
    pub fn play(&mut self, sound: Sound, volume: f32) {
        let Some(sink) = &self.sink else { return };
        if self.last.get(&sound).is_some_and(|&t| self.clock - t < 0.06) {
            return;
        }
        self.last.insert(sound, self.clock);
        let Some((_, data)) = self.buffers.iter().find(|(s, _)| *s == sound) else { return };
        let v = volume.clamp(0.0, 1.0) * 0.6;
        let samples: Vec<f32> = data.iter().map(|x| (x * v).clamp(-1.0, 1.0)).collect();
        sink.mixer().add(SamplesBuffer::new(NonZero::new(1).unwrap(), NonZero::new(RATE).unwrap(), samples));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_sound_renders_audible_and_bounded() {
        for s in [Sound::Impact, Sound::Crunch, Sound::GlassCrack, Sound::GlassSmash, Sound::Clang, Sound::WheelRip] {
            let d = render(s);
            let peak = d.iter().fold(0.0f32, |m, x| m.max(x.abs()));
            assert!(peak > 0.05 && peak < 4.0, "{s:?} peak {peak}");
            assert!(d.iter().all(|x| x.is_finite()));
        }
    }
}
