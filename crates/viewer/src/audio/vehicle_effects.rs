//! Authored secondary vehicle layers and the retail boost/speed stream controls.
//!
//! The bank's first loop is a host playback adapter, not an interpretation of its
//! compiled AEMS program. Start/out one-shot identities and the full program remain
//! separate work: no guessed bank ordinals and no generated noise are used here.
use super::{
    catalog::{body, resources, u32_at, Catalog},
    codec::{Decoder, Pcm},
};
use anyhow::{ensure, Context, Result};
use std::path::Path;

pub const BOOST_RELEASE_SECONDS: f32 = 0.4;
pub const DETACH_RELEASE_SECONDS: f32 = 0.25;
pub const STREAM_HOLD_SECONDS: f32 = 0.5;
const MPH_PER_MPS: f32 = 2.236_936_3;

#[derive(Default)]
pub struct LoadedVehicleEffects {
    pub boost_loop: Option<Pcm>,
    pub boost_stream: Option<Pcm>,
    pub speed_stream: Option<Pcm>,
    pub gear_whine: Option<Pcm>,
}
impl LoadedVehicleEffects {
    /// Loader-thread only. Failures remain independent so one missing layer cannot
    /// remove all other authored audio. Android consumes the same prepared PCM cache.
    pub fn load(catalog: &Catalog, decoder: &Decoder) -> Result<Self> {
        let stream = |name: &str| {
            let result = (|| -> Result<Pcm> {
                let s = catalog
                    .streams
                    .get(&name.to_ascii_lowercase())
                    .with_context(|| format!("missing {name} content"))?;
                decoder.decode(&s.header, "snr", 0, Some(&s.sns))
            })();
            match result {
                Ok(pcm) => Some(pcm),
                Err(e) => {
                    tracing::warn!("retail vehicle stream {name}: {e:#}");
                    None
                }
            }
        };
        let bank = |name: &str| {
            if name.is_empty() {
                return None;
            }
            match bank_loop(&catalog.root, name, decoder) {
                Ok(pcm) => Some(pcm),
                Err(e) => {
                    tracing::warn!("retail vehicle bank {name}: {e:#}");
                    None
                }
            }
        };
        // ARTIST requests SpeedUrban. Ultimate Box's registry instead authors
        // SlipStream in the SenseOfSpeed collection; this explicit PC host adapter
        // is selected only after checking that registry provenance, not by filename.
        let speed_name = if catalog.streams.contains_key("speedurban") {
            Some("SpeedUrban")
        } else if catalog.streams.get("slipstream").is_some_and(|s| {
            s.path
                .to_ascii_lowercase()
                .contains("/streams/senseofspeed/")
        }) {
            Some("SlipStream")
        } else {
            None
        };
        Ok(Self {
            boost_loop: bank(&catalog.engine.boost_bank),
            boost_stream: stream("BoostUrban"),
            speed_stream: speed_name.and_then(stream),
            gear_whine: bank(&catalog.engine.whine_bank),
        })
    }
}

/// Select only a bank sample that its EAAC header explicitly marks as looping.
/// The host chooses sample zero; its purpose is not inferred from an ordinal.
pub fn bank_loop(root: &Path, name: &str, decoder: &Decoder) -> Result<Pcm> {
    ensure!(
        !name.is_empty() && name.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_'),
        "unsafe bank name"
    );
    let banks = resources(
        &root.join(format!("SOUND/AEMS/{}.BUNDLE", name.to_ascii_uppercase())),
        &[0xa022],
    )?;
    ensure!(banks.len() == 1, "expected one authored AEMS bank");
    let data = body(&banks[0].data)?;
    verify_first_loop(data)?;
    decoder.decode(data, "abk", 1, None)
}

/// The bank's sample that its EAAC header marks as an authored loop, decoded. The siren bank's loop is its last
/// sample (the first three are one-shots), so the loop is found by its flag, not by an ordinal.
pub fn bank_authored_loop(root: &Path, name: &str, decoder: &Decoder) -> Result<Pcm> {
    ensure!(
        !name.is_empty() && name.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_'),
        "unsafe bank name"
    );
    let banks = resources(
        &root.join(format!("SOUND/AEMS/{}.BUNDLE", name.to_ascii_uppercase())),
        &[0xa022],
    )?;
    ensure!(banks.len() == 1, "expected one authored AEMS bank");
    let data = body(&banks[0].data)?;
    let index = loop_samples(data)?
        .into_iter()
        .next()
        .context("bank has no authored loop")?;
    // vgmstream subsongs count from 1
    decoder.decode(data, "abk", index as u32 + 1, None)
}

/// Indices of the bank's samples whose EAAC header marks an authored loop.
fn loop_samples(data: &[u8]) -> Result<Vec<usize>> {
    ensure!(data.starts_with(b"ABKC"), "not an AEMS bank");
    let sample_at = u32_at(data, 0x20)? as usize;
    let bank = data
        .get(sample_at..)
        .context("truncated AEMS sample bank")?;
    ensure!(bank.starts_with(b"S10A"), "unsupported AEMS sample bank");
    let be = |at: usize| -> Result<u32> {
        Ok(u32::from_be_bytes(
            bank.get(at..at + 4)
                .context("truncated sample table")?
                .try_into()?,
        ))
    };
    let count = be(8)? as usize;
    ensure!(count > 0 && count <= 1024, "invalid sample count");
    let mut out = Vec::new();
    for i in 0..count {
        let off = be(12 + i * 4)? as usize;
        let snr = bank.get(off..off + 8).context("truncated EAAC sample")?;
        if snr[4] & 0x20 != 0 {
            out.push(i);
        }
    }
    Ok(out)
}

fn verify_first_loop(data: &[u8]) -> Result<()> {
    ensure!(data.starts_with(b"ABKC"), "not an AEMS bank");
    let sample_at = u32_at(data, 0x20)? as usize;
    let sample_bank = data
        .get(sample_at..)
        .context("truncated AEMS sample bank")?;
    ensure!(
        sample_bank.starts_with(b"S10A"),
        "unsupported AEMS sample bank"
    );
    let be = |at| -> Result<u32> {
        Ok(u32::from_be_bytes(
            sample_bank
                .get(at..at + 4)
                .context("truncated sample table")?
                .try_into()?,
        ))
    };
    let count = be(8)?;
    ensure!(count > 0 && count <= 1024, "invalid sample count");
    let off = be(12)? as usize;
    ensure!(off >= 12 + count as usize * 4, "sample overlaps table");
    let snr = sample_bank
        .get(off..off + 8)
        .context("truncated EAAC sample")?;
    // EAAC four-byte sample count/control word: bit29 denotes an authored loop.
    ensure!(snr[4] & 0x20 != 0, "first authored sample has no loop");
    Ok(())
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BoostEdge {
    Start,
    Stop,
}
#[derive(Clone, Copy, Debug, Default)]
pub struct EffectState {
    pub boost_active: bool,
    pub boost_stream: bool,
    pub speed_stream: bool,
    pub boost_edge: Option<BoostEdge>,
    pub boost_elapsed: f32,
    pub high_speed_mix: f32,
    pub low_speed_mix: f32,
}
#[derive(Default)]
pub struct VehicleEffectsController {
    boost_active: bool,
    boost_high_time: f32,
    speed_high_time: f32,
}
impl VehicleEffectsController {
    /// Caller supplies actual physics boosting, never the boost-button state.
    /// ARTIST SpeedStreamControl: boost/speed must hold >0.5s; speed threshold75MPH.
    /// Crash and reset immediately clear both eligibility timers.
    pub fn update(
        &mut self,
        dt: f32,
        boosting: bool,
        crashing: bool,
        speed_mps: f32,
    ) -> EffectState {
        let dt = if dt.is_finite() {
            dt.clamp(0., 0.1)
        } else {
            0.
        };
        let speed = if speed_mps.is_finite() {
            speed_mps.abs() * MPH_PER_MPS
        } else {
            0.
        };
        let active = boosting && !crashing;
        let edge = if active != self.boost_active {
            Some(if active {
                BoostEdge::Start
            } else {
                BoostEdge::Stop
            })
        } else {
            None
        };
        self.boost_active = active;
        self.boost_high_time = if active {
            (self.boost_high_time + dt).min(327.67)
        } else {
            0.
        };
        self.speed_high_time = if !crashing && speed > 75. {
            (self.speed_high_time + dt).min(327.67)
        } else {
            0.
        };
        EffectState {
            boost_active: active,
            boost_stream: self.boost_high_time > STREAM_HOLD_SECONDS,
            speed_stream: self.speed_high_time > STREAM_HOLD_SECONDS,
            boost_edge: edge,
            boost_elapsed: self.boost_high_time,
            high_speed_mix: if crashing {
                0.
            } else {
                ((speed - 85.) / 40.).clamp(0., 1.)
            },
            low_speed_mix: if crashing {
                1.
            } else {
                ((125. - speed) / 40.).clamp(0., 1.)
            },
        }
    }
    pub fn reset(&mut self) -> EffectState {
        let stop = self.boost_active.then_some(BoostEdge::Stop);
        *self = Self::default();
        EffectState {
            boost_edge: stop,
            low_speed_mix: 1.,
            ..Default::default()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn actual_boost_edges_do_not_repeat_during_hold_or_idle() {
        let mut c = VehicleEffectsController::default();
        assert_eq!(c.update(0.1, false, false, 0.).boost_edge, None);
        assert_eq!(
            c.update(0.1, true, false, 40.).boost_edge,
            Some(BoostEdge::Start)
        );
        for _ in 0..5 {
            assert_eq!(c.update(0.1, true, false, 40.).boost_edge, None);
        }
        assert!(c.update(0.1, true, false, 40.).boost_stream);
        let out = c.update(0.1, false, false, 40.);
        assert_eq!(out.boost_edge, Some(BoostEdge::Stop));
        assert!(!out.boost_active && !out.boost_stream);
        assert_eq!(c.update(0.1, false, false, 40.).boost_edge, None);
    }
    #[test]
    fn crash_and_reset_drop_stream_eligibility_without_orphaned_hold() {
        let mut c = VehicleEffectsController::default();
        for _ in 0..7 {
            c.update(0.1, true, false, 50.);
        }
        let crash = c.update(0.1, true, true, 50.);
        assert!(!crash.boost_active && !crash.boost_stream && !crash.speed_stream);
        assert_eq!(crash.boost_edge, Some(BoostEdge::Stop));
        assert!(!c.update(0.1, true, false, 50.).boost_stream);
        let reset = c.reset();
        assert_eq!(reset.boost_edge, Some(BoostEdge::Stop));
        assert_eq!(c.reset().boost_edge, None);
        assert!(!c.update(0.1, true, false, 50.).speed_stream);
    }
    #[test]
    fn speed_threshold_and_half_second_gate_follow_reference() {
        let mut c = VehicleEffectsController::default();
        for _ in 0..20 {
            assert!(!c.update(0.1, false, false, 75. / MPH_PER_MPS).speed_stream);
        }
        for _ in 0..5 {
            assert!(!c.update(0.1, false, false, 80. / MPH_PER_MPS).speed_stream);
        }
        assert!(c.update(0.1, false, false, 80. / MPH_PER_MPS).speed_stream);
        assert!(!c.update(0.1, false, false, 70. / MPH_PER_MPS).speed_stream);
    }
    #[test]
    fn malformed_and_unlooped_samples_are_rejected() {
        let mut data = vec![0; 80];
        data[..4].copy_from_slice(b"ABKC");
        data[32..36].copy_from_slice(&48u32.to_le_bytes());
        data[48..52].copy_from_slice(b"S10A");
        data[56..60].copy_from_slice(&1u32.to_be_bytes());
        data[60..64].copy_from_slice(&16u32.to_be_bytes());
        assert!(verify_first_loop(&data).is_err());
        data[68] = 0x20;
        assert!(verify_first_loop(&data).is_ok());
        data[60..64].copy_from_slice(&0xffff_ffffu32.to_be_bytes());
        assert!(verify_first_loop(&data).is_err());
    }
    #[test]
    fn control_stress_stays_bounded_and_uses_no_frame_storage() {
        let mut c = VehicleEffectsController::default();
        let start = std::time::Instant::now();
        let mut changes = 0;
        for i in 0..120_000 {
            let state = c.update(1. / 120., i % 240 < 120, false, 50.);
            changes += usize::from(state.boost_edge.is_some());
            assert!(state.boost_elapsed.is_finite() && state.boost_elapsed <= 327.67);
            std::hint::black_box(state);
        }
        assert_eq!(changes, 1_000);
        assert!(std::mem::size_of::<VehicleEffectsController>() <= 16);
        eprintln!("120000 vehicle effect updates: {:?}", start.elapsed());
    }
}
