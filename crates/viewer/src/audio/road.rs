//! Authored surface routing and loop samples; host speed/crossfade adapter replaces AEMS graph execution.
use super::{
    catalog::{body, resources, u32_at},
    codec::{Decoder, Pcm},
};
use anyhow::{ensure, Context, Result};
use std::path::Path;
#[derive(Clone, Copy, Debug)]
pub struct Surface {
    pub loop_index: usize,
    pub volume: f32,
    pub attack: f32,
    pub decay: f32,
    pub envelope: f32,
}
pub struct Road {
    pub surfaces: Vec<Option<Surface>>,
    pub loops: Vec<Pcm>,
}
impl Road {
    pub fn load(root: &Path, decoder: &Decoder) -> Result<Self> {
        let resource = resources(&root.join("SURFACELIST.BIN"), &[28])?
            .into_iter()
            .next()
            .context("surface list vault missing")?;
        let surfaces = bp_vehicle::parse_surface_audio(&resource.data)
            .into_iter()
            .map(|s| {
                s.and_then(|s| {
                    let index = usize::try_from(s.road_loop).ok()?;
                    (index < 9
                        && s.volume.is_finite()
                        && s.attack.is_finite()
                        && s.decay.is_finite()
                        && s.envelope.is_finite())
                    .then_some(Surface {
                        loop_index: index,
                        volume: s.volume.max(0.),
                        attack: s.attack.max(0.01),
                        decay: s.decay.max(0.01),
                        envelope: s.envelope.max(0.),
                    })
                })
            })
            .collect::<Vec<_>>();
        ensure!(
            surfaces.iter().any(Option::is_some),
            "no authored road surfaces"
        );
        let bank = resources(
            &root.join("SOUND/AEMS/SURFACE_PATCH_BANK.BUNDLE"),
            &[0xa022],
        )?
        .into_iter()
        .next()
        .context("road bank missing")?;
        let bytes = body(&bank.data)?;
        ensure!(bytes.starts_with(b"ABKC"), "not a road AEMS bank");
        let table = bytes
            .get(u32_at(bytes, 32)? as usize..)
            .context("road sample table")?;
        ensure!(table.starts_with(b"S10A"), "unsupported road sample table");
        let word = |at: usize| -> Result<u32> {
            Ok(u32::from_be_bytes(
                table
                    .get(at..at + 4)
                    .context("road sample entry")?
                    .try_into()?,
            ))
        };
        ensure!(word(8)? >= 16, "road bank loop table truncated");
        let mut loops = Vec::with_capacity(9);
        for index in 0..9 {
            let offset = word(12 + (index + 7) * 4)? as usize;
            let snr = table
                .get(offset..offset + 8)
                .context("road sample header")?;
            ensure!(snr[4] & 0x20 != 0, "road sample is not authored as looping");
            loops.push(decoder.decode(bytes, "abk", index as u32 + 8, None)?);
        }
        tracing::info!(
            "retail road audio: {} surfaces, {} loops",
            surfaces.len(),
            loops.len()
        );
        Ok(Self { surfaces, loops })
    }
}
pub struct Controller {
    surfaces: Vec<Option<Surface>>,
    last: [Option<usize>; 2],
    elapsed: [f32; 2],
    gains: [[f32; 2]; 9],
}
impl Controller {
    pub fn new(surfaces: Vec<Option<Surface>>) -> Self {
        Self {
            surfaces,
            last: [None; 2],
            elapsed: [0.; 2],
            gains: [[0.; 2]; 9],
        }
    }
    pub fn reset(&mut self) {
        self.last = [None; 2];
        self.elapsed = [0.; 2];
        self.gains = [[0.; 2]; 9];
    }
    pub fn update(&mut self, dt: f32, ids: [Option<usize>; 2], speed: f32) -> [[f32; 2]; 9] {
        let dt = if dt.is_finite() {
            dt.clamp(0., 0.1)
        } else {
            0.
        };
        for side in 0..2 {
            if ids[side] != self.last[side] {
                self.elapsed[side] = 0.;
                self.last[side] = ids[side];
            } else {
                self.elapsed[side] += dt;
            }
            let surface = ids[side].and_then(|i| self.surfaces.get(i).copied().flatten());
            for i in 0..9 {
                let target = surface.filter(|s| s.loop_index == i).map_or(0., |s| {
                    let t = self.elapsed[side];
                    let envelope = if t < s.attack {
                        1. + s.envelope * (t / s.attack)
                    } else {
                        1. + s.envelope * (1. - (t - s.attack) / s.decay).clamp(0., 1.)
                    };
                    s.volume
                        * envelope
                        * (speed.abs() / 30.).clamp(0., 1.)
                        * 0.1
                        * std::f32::consts::FRAC_1_SQRT_2
                });
                let transition = surface.map_or(0.15, |s| s.attack.min(0.4));
                self.gains[i][side] +=
                    (target - self.gains[i][side]) * (dt / transition.max(0.01)).clamp(0., 1.);
                if self.gains[i][side].abs() < 1e-7 {
                    self.gains[i][side] = 0.;
                }
            }
        }
        self.gains
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn surface_switch_airborne_idle_and_reset() {
        let s = |loop_index| {
            Some(Surface {
                loop_index,
                volume: 1.,
                attack: 0.1,
                decay: 0.2,
                envelope: 1.,
            })
        };
        let mut c = Controller::new(vec![s(0), s(3)]);
        assert_eq!(c.update(0.1, [Some(0), Some(1)], 0.), [[0.; 2]; 9]);
        let g = c.update(0.1, [Some(0), Some(1)], 30.);
        assert!(g[0][0] > 0. && g[3][1] > 0.);
        assert_eq!(g[0][1], 0.);
        for _ in 0..80 {
            c.update(0.1, [None; 2], 30.);
        }
        assert_eq!(c.gains, [[0.; 2]; 9]);
        c.update(0.1, [Some(1); 2], 30.);
        c.reset();
        assert_eq!(c.gains, [[0.; 2]; 9]);
    }
}
