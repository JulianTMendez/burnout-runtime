//! Retail Ginsu2 decoder and cycle-aligned granular player.
//! Codec/tables: GinsuSynthData::{Bind,DecodeBlock,FrequencyToSample,CyclePeriod}.
use anyhow::{ensure, Result};
use std::sync::Arc;

#[derive(Debug)]
pub struct Ginsu {
    pub rate: u32,
    pub min: f32,
    pub max: f32,
    frequency: Vec<f32>,
    cycles: Vec<f32>,
    samples: Vec<f32>,
}
fn word(d: &[u8], at: usize) -> Result<u32> {
    Ok(u32::from_le_bytes(
        d.get(at..at + 4)
            .ok_or_else(|| anyhow::anyhow!("truncated Ginsu @ {at}"))?
            .try_into()?,
    ))
}
impl Ginsu {
    pub fn parse(d: &[u8]) -> Result<Self> {
        ensure!(d.starts_with(b"Gnsu2"), "not Ginsu2");
        let min = f32::from_bits(word(d, 8)?);
        let max = f32::from_bits(word(d, 12)?);
        let nf = word(d, 16)? as usize;
        let nc = word(d, 20)? as usize;
        let ns = word(d, 24)? as usize;
        let rate = word(d, 28)?;
        ensure!(
            min.is_finite() && max.is_finite() && min > 0. && max > min,
            "invalid Ginsu RPM range"
        );
        ensure!(
            nf > 0 && nc > 1 && ns >= 32 && rate > 0 && rate <= 192000,
            "invalid Ginsu counts/rate"
        );
        let table_end = 32usize
            .checked_add(
                (nf.checked_add(nc)
                    .and_then(|n| n.checked_add(2))
                    .ok_or_else(|| anyhow::anyhow!("table overflow"))?)
                .checked_mul(4)
                .ok_or_else(|| anyhow::anyhow!("table overflow"))?,
            )
            .ok_or_else(|| anyhow::anyhow!("table overflow"))?;
        let blocks = ns.div_ceil(32);
        ensure!(
            table_end <= d.len() && blocks <= (d.len() - table_end) / 19,
            "truncated Ginsu samples"
        );
        let table = |at: usize, n: usize, monotone: bool| -> Result<Vec<f32>> {
            let v = (0..n)
                .map(|i| word(d, at + 4 * i).map(|s| s as f32))
                .collect::<Result<Vec<_>>>()?;
            ensure!(
                (!monotone || v.windows(2).all(|x| x[0] < x[1]))
                    && v.iter().all(|&s| s < ns as f32),
                "invalid Ginsu table"
            );
            Ok(v)
        };
        // Deceleration recordings have a descending frequency-to-sample table.
        let frequency = table(32, nf + 1, false)?;
        let cycles = table(32 + 4 * (nf + 1), nc + 1, true)?;
        let mut samples = Vec::with_capacity(blocks * 32);
        for b in d[table_end..table_end + blocks * 19].chunks_exact(19) {
            samples.extend(decode_block(b).map(|s| s / 32768.));
        }
        samples.truncate(ns);
        Ok(Self {
            min,
            max,
            rate,
            frequency,
            cycles,
            samples,
        })
    }
    fn lookup(table: &[f32], x: f32) -> f32 {
        let x = x.clamp(0., (table.len() - 1) as f32);
        let i = (x as usize).min(table.len() - 2);
        table[i] + (table[i + 1] - table[i]) * (x - i as f32)
    }
    fn cycle(&self, sample: f32) -> f32 {
        let i = self
            .cycles
            .partition_point(|&s| s <= sample)
            .saturating_sub(1)
            .min(self.cycles.len() - 2);
        i as f32 + ((sample - self.cycles[i]) / (self.cycles[i + 1] - self.cycles[i])).clamp(0., 1.)
    }
    fn period(&self, c: f32) -> f32 {
        let i = (c as usize).min(self.cycles.len() - 2);
        let here = self.cycles[i + 1] - self.cycles[i];
        let left = if i == 0 {
            here
        } else {
            0.5 * (here + self.cycles[i] - self.cycles[i - 1])
        };
        let right = if i + 2 == self.cycles.len() {
            here
        } else {
            0.5 * (here + self.cycles[i + 2] - self.cycles[i + 1])
        };
        left + (right - left) * (c - i as f32).clamp(0., 1.)
    }
    fn at(&self, pos: f32) -> f32 {
        let i = pos.max(0.) as usize;
        if i + 1 >= self.samples.len() {
            return 0.;
        }
        self.samples[i] + (self.samples[i + 1] - self.samples[i]) * pos.fract()
    }
}
/// Signed seeds and floating predictor recurrence are essential (no intermediate clamp).
fn decode_block(b: &[u8]) -> [f32; 32] {
    let mut out = [0.; 32];
    out[0] = i16::from_le_bytes([b[0] & 0xf0, b[1]]) as f32;
    out[1] = i16::from_le_bytes([b[2] & 0xf0, b[3]]) as f32;
    let a = [0., 0.9375, 1.796875, 1.53125][(b[0] & 3) as usize];
    let c = [0., 0., -0.8125, -0.859375][(b[0] & 3) as usize];
    let shift = b[2] & 15;
    let scale = if shift <= 12 {
        (1u32 << (12 - shift)) as f32
    } else {
        0.
    };
    for i in 2..32 {
        let v = b[4 + (i - 2) / 2];
        let nibble = if i % 2 == 0 { v >> 4 } else { v & 15 };
        let signed = ((nibble << 4) as i8 >> 4) as f32;
        out[i] = out[i - 1] * a + out[i - 2] * c + signed * scale;
    }
    out
}

pub struct Player {
    pub data: Arc<Ginsu>,
    pos: f32,
    old: f32,
    cross: u32,
    tick: u32,
    seed: u32,
    step: f32,
    old_step: f32,
}
impl Player {
    pub fn new(data: Arc<Ginsu>) -> Self {
        Self {
            pos: data.cycles[0],
            data,
            old: 0.,
            cross: 0,
            tick: 0,
            seed: 0x12345678,
            step: 1.,
            old_step: 1.,
        }
    }
    pub fn next(&mut self, rpm: f32, output_rate: u32) -> f32 {
        // FrequencyToSample clamps only the recording selection. ARTIST Process
        // uses the requested frequency for output samples/cycle, including values
        // below/above the recorded band; clamping pitch here freezes low revs.
        if output_rate == 0 {
            return 0.;
        }
        let rpm = if rpm.is_finite() {
            rpm.max(1.)
        } else {
            self.data.min
        };
        if self.tick == 0 || self.pos + 64. >= self.data.samples.len() as f32 {
            let sample = Ginsu::lookup(
                &self.data.frequency,
                (rpm - self.data.min) / (self.data.max - self.data.min)
                    * (self.data.frequency.len() - 1) as f32,
            )
            .round();
            let target = self.data.cycle(sample);
            let current = self.data.cycle(self.pos);
            let old_seed = self.seed;
            let x = old_seed ^ 0x1d872b41;
            let y = x ^ (x >> 5);
            self.seed = (y << 27) ^ y ^ x;
            let r = (old_seed % 0x7fffffff) as f32 / 2147483648.;
            let random = (target - 0.5).clamp(0., (self.data.cycles.len() - 4) as f32) + r;
            // Preserve waveform phase when changing grains, as GinsuPlayer::GetSamples does.
            let aligned = random + (current - random).fract();
            self.old = self.pos;
            self.old_step = self.step;
            self.pos = Ginsu::lookup(&self.data.cycles, aligned);
            self.cross = (output_rate as f32 * 0.0005).max(1.) as u32;
            self.step =
                self.data.period(self.data.cycle(self.pos)) * rpm / (120. * output_rate as f32);
            self.tick = (output_rate as f32 * 0.01).max(1.) as u32;
        }
        let mut value = self.data.at(self.pos);
        if self.cross > 0 {
            let fraction =
                (self.cross as f32 / (output_rate as f32 * 0.0005).max(1.)).clamp(0., 1.);
            value = value * (1. - fraction) + self.data.at(self.old) * fraction;
            self.old += self.old_step;
            self.cross -= 1;
        }
        self.pos += self.step;
        self.tick -= 1;
        value
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn signed_seeds_and_residuals() {
        let mut b = [0; 19];
        b[1] = 0xff;
        b[3] = 0x80;
        b[4] = 0x78;
        let s = decode_block(&b);
        assert_eq!(&s[..4], &[-256., -32768., 28672., -32768.]);
    }
    #[test]
    fn requested_frequency_changes_pitch_outside_recording_band() {
        let data = Arc::new(Ginsu {
            rate: 24000,
            min: 2000.,
            max: 6000.,
            frequency: vec![0., 96.],
            cycles: vec![0., 32., 64., 96., 127.],
            samples: (0..128)
                .map(|i| (i as f32 * std::f32::consts::TAU / 32.).sin())
                .collect(),
        });
        let mut below = Player::new(data.clone());
        let mut at_min = Player::new(data.clone());
        below.next(1000., 44100);
        at_min.next(2000., 44100);
        assert!((below.step * 2. - at_min.step).abs() < 0.000001);
        let mut above = Player::new(data.clone());
        let mut at_max = Player::new(data);
        above.next(9000., 44100);
        at_max.next(6000., 44100);
        assert!((above.step / 1.5 - at_max.step).abs() < 0.000001);
        assert!(below.next(f32::NAN, 44100).is_finite());
        assert_eq!(below.next(2000., 0), 0.);
    }
    #[test]
    fn rejects_bad_or_truncated_data_without_panicking() {
        for n in 0..100 {
            let mut d = vec![0; n];
            if n >= 5 {
                d[..5].copy_from_slice(b"Gnsu2");
            }
            assert!(Ginsu::parse(&d).is_err());
        }
    }
    #[test]
    fn descending_frequency_table_is_valid_and_player_changes_pitch() {
        let mut d = b"Gnsu20\0\0".to_vec();
        d.extend(1000f32.to_le_bytes());
        d.extend(6000f32.to_le_bytes());
        for n in [1u32, 3, 128, 24000] {
            d.extend(n.to_le_bytes());
        }
        for n in [120u32, 5, 0, 32, 64, 127] {
            d.extend(n.to_le_bytes());
        }
        for _ in 0..4 {
            let mut b = [0; 19];
            b[1] = 10;
            b[3] = 10;
            b[4..].fill(0x17);
            d.extend(b);
        }
        let data = Arc::new(Ginsu::parse(&d).unwrap());
        let mut a = Player::new(data.clone());
        let mut b = Player::new(data);
        let low = (0..1000).map(|_| a.next(1000., 44100)).collect::<Vec<_>>();
        let high = (0..1000).map(|_| b.next(6000., 44100)).collect::<Vec<_>>();
        assert_ne!(low, high);
        assert!(low.iter().chain(&high).all(|s| s.is_finite()));
    }
}
