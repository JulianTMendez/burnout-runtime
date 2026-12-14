//! EA SNR/SNS and ABK decoding through vgmstream; native PCM cache afterwards.
//! No codec subprocess, filesystem access or decompression runs in the audio callback.
use super::catalog::u32_at;
use anyhow::{ensure, Context, Result};
use sha2::{Digest, Sha256};
use std::{
    io::Read,
    path::{Path, PathBuf},
    process::Command,
    sync::Arc,
};

#[derive(Clone)]
pub struct Pcm {
    pub rate: u32,
    pub channels: u16,
    pub samples: Arc<Vec<f32>>,
}
impl Pcm {
    pub fn wav(d: &[u8]) -> Result<Self> {
        ensure!(
            d.len() >= 12 && &d[..4] == b"RIFF" && &d[8..12] == b"WAVE",
            "not a RIFF WAV"
        );
        let mut at = 12;
        let mut format = None;
        let mut data = None;
        while at + 8 <= d.len() {
            let n = u32_at(d, at + 4)? as usize;
            let end = (at + 8).checked_add(n).context("WAV chunk overflow")?;
            let b = d.get(at + 8..end).context("truncated WAV chunk")?;
            match &d[at..at + 4] {
                b"fmt " => format = Some(b),
                b"data" => data = Some(b),
                _ => {}
            }
            at = end + (n & 1);
        }
        let fmt = format.context("missing WAV format")?;
        let data = data.context("missing WAV data")?;
        ensure!(fmt.len() >= 16, "truncated WAV format");
        let w = |i| u16::from_le_bytes(fmt[i..i + 2].try_into().unwrap());
        let (mut tag, channels, bits) = (w(0), w(2), w(14));
        let rate = u32_at(fmt, 4)?;
        if tag == 0xfffe {
            ensure!(fmt.len() >= 40, "truncated extensible WAV format");
            tag = w(24);
        }
        ensure!(
            (1..=8).contains(&channels) && rate > 0 && rate <= 192000,
            "invalid WAV channels/rate"
        );
        let bytes = usize::from(bits / 8);
        ensure!(
            matches!((tag, bits), (1, 16) | (1, 24) | (1, 32) | (3, 32)),
            "unsupported WAV format {tag}/{bits}"
        );
        ensure!(
            data.len() % (bytes * channels as usize) == 0
                && w(12) as usize == bytes * channels as usize,
            "partial WAV frame"
        );
        let samples = data
            .chunks_exact(bytes)
            .map(|s| match (tag, bits) {
                (1, 16) => i16::from_le_bytes(s.try_into().unwrap()) as f32 / 32768.,
                (1, 24) => ((i32::from_le_bytes([0, s[0], s[1], s[2]])) >> 8) as f32 / 8388608.,
                (1, 32) => i32::from_le_bytes(s.try_into().unwrap()) as f32 / 2147483648.,
                (3, 32) => f32::from_le_bytes(s.try_into().unwrap()),
                _ => unreachable!(),
            })
            .collect::<Vec<_>>();
        ensure!(
            !samples.is_empty() && samples.iter().all(|s| s.is_finite()),
            "empty/nonfinite PCM"
        );
        Ok(Self {
            channels,
            rate,
            samples: Arc::new(samples),
        })
    }
    pub fn buffer(&self) -> PcmSource {
        PcmSource {
            pcm: self.clone(),
            at: 0,
            looped: false,
        }
    }
    pub fn looped(&self) -> PcmSource {
        PcmSource {
            pcm: self.clone(),
            at: 0,
            looped: true,
        }
    }
}
/// Share decoded PCM with the playback queue instead of copying a whole music/ambience stream.
pub struct PcmSource {
    pcm: Pcm,
    at: usize,
    looped: bool,
}
impl Iterator for PcmSource {
    type Item = f32;
    fn next(&mut self) -> Option<f32> {
        if self.looped && self.at == self.pcm.samples.len() {
            self.at = 0;
        }
        let s = self.pcm.samples.get(self.at).copied()?;
        self.at += 1;
        Some(s)
    }
}
impl rodio::Source for PcmSource {
    fn current_span_len(&self) -> Option<usize> {
        Some(self.pcm.samples.len() - self.at)
    }
    fn channels(&self) -> std::num::NonZero<u16> {
        std::num::NonZero::new(self.pcm.channels).unwrap()
    }
    fn sample_rate(&self) -> std::num::NonZero<u32> {
        std::num::NonZero::new(self.pcm.rate).unwrap()
    }
    fn total_duration(&self) -> Option<std::time::Duration> {
        if self.looped {
            None
        } else {
            Some(std::time::Duration::from_secs_f64(
                self.pcm.samples.len() as f64 / (self.pcm.channels as f64 * self.pcm.rate as f64),
            ))
        }
    }
}

/// 16-bit PCM read from a WAV file as it plays.
pub struct WavStream {
    file: std::io::BufReader<std::fs::File>,
    channels: u16,
    rate: u32,
    /// samples (not frames) still to read
    left: usize,
    total: usize,
    /// file offset of the first sample, and whether to start over at the end
    start: u64,
    looped: bool,
}
impl WavStream {
    fn open(path: &Path) -> Option<Self> {
        use std::io::{Seek, SeekFrom};
        let mut f = std::fs::File::open(path).ok()?;
        let mut head = [0u8; 12];
        f.read_exact(&mut head).ok()?;
        if &head[..4] != b"RIFF" || &head[8..12] != b"WAVE" {
            return None;
        }
        let mut format = None;
        loop {
            let mut ch = [0u8; 8];
            f.read_exact(&mut ch).ok()?;
            let n = u32::from_le_bytes(ch[4..8].try_into().unwrap()) as u64;
            match &ch[..4] {
                b"fmt " => {
                    let mut fmt = vec![0u8; n.min(64) as usize];
                    f.read_exact(&mut fmt).ok()?;
                    f.seek(SeekFrom::Current((n + (n & 1)) as i64 - fmt.len() as i64))
                        .ok()?;
                    let w = |i: usize| u16::from_le_bytes(fmt[i..i + 2].try_into().unwrap());
                    let rate = u32::from_le_bytes(fmt[4..8].try_into().unwrap());
                    format = Some((w(0), w(2), rate, w(14)));
                }
                b"data" => {
                    let (tag, channels, rate, bits) = format?;
                    if tag != 1 || bits != 16 || !(1..=8).contains(&channels) || rate == 0 || n == 0
                    {
                        return None;
                    }
                    let total = (n / 2) as usize;
                    let start = f.stream_position().ok()?;
                    let file = std::io::BufReader::with_capacity(1 << 16, f);
                    return Some(Self {
                        file,
                        channels,
                        rate,
                        left: total,
                        total,
                        start,
                        looped: false,
                    });
                }
                _ => {
                    f.seek(SeekFrom::Current((n + (n & 1)) as i64)).ok()?;
                }
            }
        }
    }
}
impl WavStream {
    /// Plays over and over.
    pub fn looped(mut self) -> Self {
        self.looped = true;
        self
    }
}
impl Iterator for WavStream {
    type Item = f32;
    fn next(&mut self) -> Option<f32> {
        use std::io::{Seek, SeekFrom};
        if self.left == 0 {
            if !self.looped || self.file.seek(SeekFrom::Start(self.start)).is_err() {
                return None;
            }
            self.left = self.total;
        }
        let mut b = [0u8; 2];
        if self.file.read_exact(&mut b).is_err() {
            self.left = 0;
            return None;
        }
        self.left -= 1;
        Some(i16::from_le_bytes(b) as f32 / 32768.)
    }
}
impl rodio::Source for WavStream {
    fn current_span_len(&self) -> Option<usize> {
        Some(self.left)
    }
    fn channels(&self) -> std::num::NonZero<u16> {
        std::num::NonZero::new(self.channels).unwrap()
    }
    fn sample_rate(&self) -> std::num::NonZero<u32> {
        std::num::NonZero::new(self.rate).unwrap()
    }
    fn total_duration(&self) -> Option<std::time::Duration> {
        if self.looped {
            return None;
        }
        Some(std::time::Duration::from_secs_f64(
            self.total as f64 / (self.channels as f64 * self.rate as f64),
        ))
    }
}

pub struct Decoder {
    exe: Option<PathBuf>,
    cache: PathBuf,
}
impl Decoder {
    pub fn new(cache: PathBuf) -> Self {
        let name = if cfg!(windows) {
            "vgmstream-cli.exe"
        } else {
            "vgmstream-cli"
        };
        let exe = std::env::var_os("BP_AUDIO_DECODER")
            .map(PathBuf::from)
            .or_else(|| {
                let candidates = [
                    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
                        .join("../../tools/audio/vgmstream")
                        .join(name),
                    std::env::current_exe()
                        .ok()
                        .and_then(|p| p.parent().map(|p| p.join(name)))
                        .unwrap_or_default(),
                ];
                candidates.into_iter().find(|p| p.is_file()).or_else(|| {
                    std::env::var_os("PATH").and_then(|p| {
                        std::env::split_paths(&p)
                            .map(|p| p.join(name))
                            .find(|p| p.is_file())
                    })
                })
            });
        Self { exe, cache }
    }
    pub fn available(&self) -> bool {
        self.exe.as_ref().is_some_and(|p| p.is_file())
    }
    /// A long stream (music, a voice line) played straight from its prepared 16-bit WAV, so only a small read buffer is
    /// in memory instead of the whole track as `f32` (about 130 MB for a song). `None` when there is no such file
    /// yet or it is another sample format: use `decode`.
    pub fn open_stream(
        &self,
        bytes: &[u8],
        extension: &str,
        subsong: u32,
        sns: Option<&Path>,
    ) -> Option<WavStream> {
        let wav = self
            .cache
            .join(Self::cache_key(bytes, extension, subsong, sns).ok()?)
            .join("decoded.wav");
        WavStream::open(&wav)
    }
    fn cache_key(
        bytes: &[u8],
        extension: &str,
        subsong: u32,
        sns: Option<&Path>,
    ) -> Result<String> {
        let mut hash = Sha256::new();
        hash.update(b"bp-audio-v1");
        hash.update(bytes);
        hash.update(extension.as_bytes());
        hash.update(subsong.to_le_bytes());
        // Include actual SNS bytes: changing the game install cannot reuse stale decoded audio.
        if let Some(sns) = sns {
            let mut f = std::fs::File::open(sns)?;
            let mut b = [0; 65536];
            loop {
                let n = f.read(&mut b)?;
                if n == 0 {
                    break;
                }
                hash.update(&b[..n]);
            }
        }
        Ok(format!("{:x}", hash.finalize()))
    }
    pub fn decode(
        &self,
        bytes: &[u8],
        extension: &str,
        subsong: u32,
        sns: Option<&Path>,
    ) -> Result<Pcm> {
        let key = Self::cache_key(bytes, extension, subsong, sns)?;
        let dir = self.cache.join(key);
        std::fs::create_dir_all(&dir)?;
        let wav = dir.join("decoded.wav");
        if let Ok(d) = std::fs::read(&wav) {
            if let Ok(p) = Pcm::wav(&d) {
                return Ok(p);
            }
        }
        let exe = self.exe.as_ref().with_context(|| {
            if cfg!(target_os = "android") {
                format!("prepared retail audio missing at {}; run the desktop mobile-cache preparation and copy it to the phone", wav.display())
            } else {
                "retail EA decoder missing; run tools/audio/setup-decoder.ps1 or set BP_AUDIO_DECODER".to_owned()
            }
        })?;
        ensure!(
            matches!(extension, "snr" | "abk" | "asf"),
            "unsupported cache extension"
        );
        let input = dir.join(format!("source.{extension}"));
        std::fs::write(&input, bytes)?;
        if let Some(sns) = sns {
            std::fs::copy(sns, dir.join("source.sns"))?;
        }
        let temp = dir.join("decoding.wav");
        let mut cmd = Command::new(exe);
        cmd.arg("-i").arg("-o").arg(&temp);
        if subsong > 0 {
            cmd.arg("-s").arg(subsong.to_string());
        }
        cmd.arg(&input);
        #[cfg(windows)]
        {
            use std::os::windows::process::CommandExt;
            cmd.creation_flags(0x08000000);
        }
        let result = cmd.output().context("launch retail EA decoder")?;
        ensure!(
            result.status.success(),
            "vgmstream failed: {}",
            String::from_utf8_lossy(&result.stderr)
        );
        let pcm = Pcm::wav(&std::fs::read(&temp).context("decoder produced no WAV")?)?;
        std::fs::rename(&temp, &wav)?;
        // Compressed working copies are expendable; keep only PCM, outside the retail install.
        let _ = std::fs::remove_file(input);
        let _ = std::fs::remove_file(dir.join("source.sns"));
        Ok(pcm)
    }
}

pub fn write_wav(path: &Path, pcm: &Pcm) -> Result<()> {
    let n = u32::try_from(pcm.samples.len() * 2)?;
    let mut d = Vec::with_capacity(n as usize + 44);
    d.extend(b"RIFF");
    d.extend((36 + n).to_le_bytes());
    d.extend(b"WAVEfmt ");
    d.extend(16u32.to_le_bytes());
    d.extend(1u16.to_le_bytes());
    d.extend(pcm.channels.to_le_bytes());
    d.extend(pcm.rate.to_le_bytes());
    d.extend((pcm.rate * pcm.channels as u32 * 2).to_le_bytes());
    d.extend((pcm.channels * 2).to_le_bytes());
    d.extend(16u16.to_le_bytes());
    d.extend(b"data");
    d.extend(n.to_le_bytes());
    for &s in pcm.samples.iter() {
        d.extend(((s.clamp(-1., 1.) * 32767.).round() as i16).to_le_bytes());
    }
    std::fs::write(path, d)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn portable_cache_plays_without_decoder_or_original_sns_path() {
        let nonce = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let base =
            std::env::temp_dir().join(format!("bp-audio-test-{}-{nonce}", std::process::id()));
        let cache = base.join("cache");
        let sns = base.join("relocated.sns");
        std::fs::create_dir_all(&cache).unwrap();
        std::fs::write(&sns, b"same retail stream bytes").unwrap();
        let header = b"retail header";
        let mut hash = Sha256::new();
        hash.update(b"bp-audio-v1");
        hash.update(header);
        hash.update(b"snr");
        hash.update(0u32.to_le_bytes());
        hash.update(b"same retail stream bytes");
        let directory = cache.join(format!("{:x}", hash.finalize()));
        std::fs::create_dir_all(&directory).unwrap();
        write_wav(
            &directory.join("decoded.wav"),
            &Pcm {
                rate: 48000,
                channels: 2,
                samples: Arc::new(vec![0.25, -0.25, 0.5, -0.5]),
            },
        )
        .unwrap();
        let decoder = Decoder { exe: None, cache };
        assert!(!decoder.available());
        let decoded = decoder.decode(header, "snr", 0, Some(&sns)).unwrap();
        assert_eq!(
            (decoded.rate, decoded.channels, decoded.samples.len()),
            (48000, 2, 4)
        );
        assert!((decoded.samples[0] - 0.25).abs() < 0.0001);
        std::fs::remove_dir_all(base).unwrap();
    }
    #[test]
    fn truncated_and_partial_wavs_fail() {
        for n in 0..44 {
            assert!(Pcm::wav(&vec![0; n]).is_err());
        }
    }
    #[test]
    fn signed_24bit() {
        let s = [0, 0, 128];
        let v = (i32::from_le_bytes([0, s[0], s[1], s[2]]) >> 8) as f32 / 8388608.;
        assert_eq!(v, -1.);
    }
    #[test]
    fn pcm_playback_shares_storage_and_repeats_without_buffering() {
        let pcm = Pcm {
            rate: 48000,
            channels: 2,
            samples: Arc::new(vec![0.2, -0.2]),
        };
        let source = pcm.looped();
        assert!(Arc::ptr_eq(&pcm.samples, &source.pcm.samples));
        assert_eq!(
            source.take(5).collect::<Vec<_>>(),
            vec![0.2, -0.2, 0.2, -0.2, 0.2]
        );
        assert_eq!(pcm.buffer().count(), 2);
    }
}
