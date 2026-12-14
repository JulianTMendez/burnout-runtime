//! NFS Most Wanted police radio from the user's own copy: `SOUND/SPEECH/COPSPEECH_EN.{EVT,IDX,BIG}` (GameCube disc,
//! paths from the `audiosystem` attributes). This ports the parts of EA's SPCH sentence chooser MW links in
//! (NFSMWRELEASE.ELF symbols; decompiled with Ghidra) that turn an event and its parameters into recorded samples:
//!
//! * event database (`iSPCH_SearchEventDat`): `+0x10` u16 event count, `+0x18` u16 offsets (x4) to `VoxEvent`s;
//! * `VoxEvent`: `+0` u16 id, `+6` sentence count, `+9` play chance (0..100), `+0xb` parameter count, `+0xc` u16
//!   sentence offsets (x4, from the event);
//! * `VoxSentence`: `+0` weight (`iSPCH_DecodeWeight`: `(w & 0x1f) * 4^(w >> 5)`), `+1` frequency (0..100), `+2` phrase
//!   count `<< 2`, `+8` u8 phrase offsets (x4, from the sentence); sentences are tried in weighted random order
//!   (`iSPCH_OrderSentences`), zero-weight ones last;
//! * `VoxPhrase`: `+0` u16 bank, `+2` parameter index, `+3` bank kind (0 the bank, 1 the sub-bank named by that event
//!   parameter, i.e. the speaker's voice, 2 a bank whose template is that parameter), `+4` sample-parameter count, `+8`
//!   per parameter `{u32 allowed mask, u8 kind, _, u8 match parm}` (`iSPCH_MatchSample`: kind 0/0xfe any value in the
//!   mask, 0xff a sentence/global match parm, else an event parameter index whose value is a bit mask: MW's CSIS enums
//!   are powers of two);
//! * banks (`CLUMP_IDX_FILE` + `VOXBANKHDR`, `iSPCH_GetSampleSizeData`): `+0` bank, `+2` sub-bank, `+4` flags/parameter
//!   count, `+5` sample count, `+6` repeat-queue length, `+7` unit scale, `+8` u16 total length, `+0xc` per sample
//!   `{u16 start, parameter bytes}`; a sample is one EA SCHl (MicroTalk) stream in the BIG at the bank's data offset.
//!
//! Not modelled (documented simplifications): the sentence rule callbacks (MW's `TestSentenceRuleCallback` returns 0,
//! so only rule-free sentences pass, as here), cross-phrase match parms (kind 0xff accepts any value), cycle bits and
//! template sub-bank bounds, and the event queue/priorities (the host plays one call at a time).
use anyhow::{ensure, Context, Result};
use std::collections::{HashMap, VecDeque};
use std::io::{Read, Seek, SeekFrom};
use std::path::{Path, PathBuf};

/// MW speech events used by the police radio (`SPCHType_1_EventID`, P2temp.h).
pub mod event {
    pub const INIT_PURSUIT: u16 = 61;
    pub const CALL_FOR_BU: u16 = 67;
    pub const DISP_BACKUP_UPDATE: u16 = 74;
    pub const CALL_FOR_RB: u16 = 76;
    pub const RB_ENGAGE: u16 = 80;
    pub const ARREST: u16 = 95;
    pub const DISP_ARREST_REPLY: u16 = 96;
    pub const SUSPECT_OUTRUN: u16 = 105;
    pub const LOST_VISUAL: u16 = 106;
    pub const REGAIN_VISUAL: u16 = 107;
    pub const LOST_SUSPECT: u16 = 108;
    pub const INTENT_TO_RAM: u16 = 113;
    pub const UNIT_DISABLED: u16 = 164;
    pub const DISP_TIME_EXPIRED: u16 = 180;
    pub const DISP_PURS_ESC_GEN: u16 = 181;
    pub const COLL_WORLD_CIVI: u16 = 210;
    pub const SPOTTED: u16 = 214;
    pub const HEAT_JUMP: u16 = 220;
    pub const BULLHORN_ARREST: u16 = 222;
    /// Every event the police radio calls (`police_radio`).
    pub const RADIO: [u16; 19] = [
        INIT_PURSUIT,
        CALL_FOR_BU,
        DISP_BACKUP_UPDATE,
        CALL_FOR_RB,
        RB_ENGAGE,
        ARREST,
        DISP_ARREST_REPLY,
        SUSPECT_OUTRUN,
        LOST_VISUAL,
        REGAIN_VISUAL,
        LOST_SUSPECT,
        INTENT_TO_RAM,
        UNIT_DISABLED,
        DISP_TIME_EXPIRED,
        DISP_PURS_ESC_GEN,
        COLL_WORLD_CIVI,
        SPOTTED,
        HEAT_JUMP,
        BULLHORN_ARREST,
    ];
}

/// MW moment sounds (`NISAUDIO`): `Csis::SoundFX_Select(type, param)` is event 16398; MW's `spot_cop_camera` moment
/// (`aud_moment_strm` 0x88BFF834, played by `CameraAI::Director::PursuitStart`) selects type 128 (`game`) and param
/// `1 << 27` (retail ATTRIBUTES.BIN).
pub mod moment {
    pub const SOUND_FX_SELECT: u16 = 16398;
    pub const SPOT_COP_CAMERA: [u32; 2] = [128, 1 << 27];
}

/// MW speaker ids (`SoundAI`: dispatch 1, helicopter 2, cops 3..9: primary 3-5, secondary 6-8, cross 9).
pub mod speaker {
    pub const DISPATCH: u32 = 1;
    pub const PRIMARY: [u32; 3] = [3, 4, 5];
    pub const SECONDARY: [u32; 3] = [6, 7, 8];
}

/// The `multiple` table of `iSPCH_DecodeWeight` (.data 0x80451F08 in NFSMWRELEASE.ELF).
const WEIGHT_MULTIPLE: [u32; 8] = [1, 4, 16, 64, 256, 1024, 4096, 16384];

#[derive(Clone, Copy, Debug)]
struct Bank {
    id: u16,
    sub: u16,
    /// The `VOXBANKHDR` offset in the IDX.
    header: usize,
    /// Its sample data offset in the BIG.
    data: u64,
}

/// One recorded sample: where its SCHl stream is in the BIG.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Span {
    pub offset: u64,
    pub size: u32,
}

pub struct SpeechDb {
    evt: Vec<u8>,
    idx: Vec<u8>,
    banks: Vec<Bank>,
    events: HashMap<u16, usize>,
    big: PathBuf,
    /// `iSPCHBank_AddToQueue`: each bank's recently played samples (avoided while others match).
    recent: HashMap<(u16, u16), VecDeque<u8>>,
    seed: u64,
}

fn u16_at(d: &[u8], o: usize) -> Result<u16> {
    Ok(u16::from_be_bytes(
        d.get(o..o + 2)
            .context("truncated speech data")?
            .try_into()?,
    ))
}
fn u32_at(d: &[u8], o: usize) -> Result<u32> {
    Ok(u32::from_be_bytes(
        d.get(o..o + 4)
            .context("truncated speech data")?
            .try_into()?,
    ))
}
fn u8_at(d: &[u8], o: usize) -> Result<u8> {
    d.get(o).copied().context("truncated speech data")
}

impl SpeechDb {
    /// `dir` holds `COPSPEECH_EN.EVT`, `.IDX` and `.BIG` (any case).
    pub fn load(dir: &Path) -> Result<Self> {
        Self::load_named(dir, "COPSPEECH_EN")
    }

    /// `dir` holds `<stem>.EVT`, `.IDX` and `.BIG` (any case): `COPSPEECH_EN` (cop speech) or `NISAUDIO` (MW's moment
    /// and cut-scene sounds, `sound/streams/nisaudio.*`); both are SPCH databases.
    pub fn load_named(dir: &Path, stem: &str) -> Result<Self> {
        let find = |ext: &str| -> Result<PathBuf> {
            for name in [
                format!("{stem}.{ext}"),
                format!("{}.{}", stem.to_ascii_lowercase(), ext.to_ascii_lowercase()),
            ] {
                let p = dir.join(&name);
                if p.exists() {
                    return Ok(p);
                }
            }
            anyhow::bail!("{stem}.{ext} not found in {}", dir.display())
        };
        let evt = std::fs::read(find("EVT")?)?;
        let idx = std::fs::read(find("IDX")?)?;
        Self::parse(evt, idx, find("BIG")?)
    }

    pub fn parse(evt: Vec<u8>, idx: Vec<u8>, big: PathBuf) -> Result<Self> {
        ensure!(
            u32_at(&evt, 0)? & 0xffff_0000 == 0x0312_0000,
            "not an SPCH event database (iSPCH_BindData magic)"
        );
        let count = u32_at(&idx, 0x54)? as usize;
        ensure!(count < 100_000, "implausible clump index");
        let mut banks = Vec::with_capacity(count);
        for i in 0..count {
            let at = 0x58 + 16 * i;
            let (size, header, sample) = (
                u32_at(&idx, at + 4)?,
                u32_at(&idx, at + 8)? as usize,
                u32_at(&idx, at + 12)?,
            );
            if size == 0 {
                continue;
            }
            // `LoadSpeechBank`: mem = &numbanks + header - 4 (numbanks is at +4)
            let h = header;
            banks.push(Bank {
                id: u16_at(&idx, h)?,
                sub: u16_at(&idx, h + 2)?,
                header: h,
                data: sample as u64,
            });
        }
        banks.sort_by_key(|b| (b.id, b.sub));
        let mut events = HashMap::new();
        for i in 0..u16_at(&evt, 0x10)? as usize {
            let off = u16_at(&evt, 0x18 + 2 * i)? as usize * 4;
            events.insert(u16_at(&evt, off)?, off);
        }
        Ok(Self {
            evt,
            idx,
            banks,
            events,
            big,
            recent: HashMap::new(),
            seed: 0x5EED_5EED,
        })
    }

    pub fn has_event(&self, id: u16) -> bool {
        self.events.contains_key(&id)
    }

    fn rand(&mut self, n: u32) -> u32 {
        // xorshift64*: the choice need not reproduce EA's generator
        self.seed ^= self.seed >> 12;
        self.seed ^= self.seed << 25;
        self.seed ^= self.seed >> 27;
        ((self.seed.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 33) % n.max(1) as u64) as u32
    }

    fn bank(&self, id: u16, sub: Option<u16>) -> Option<Bank> {
        self.banks
            .iter()
            .copied()
            .find(|b| b.id == id && sub.is_none_or(|s| b.sub == s))
    }

    fn bank_shape(&self, b: Bank) -> Result<(usize, usize)> {
        Ok((
            (u8_at(&self.idx, b.header + 4)? & 0x7f) as usize,
            u8_at(&self.idx, b.header + 5)? as usize,
        ))
    }

    fn sample_parms(&self, b: Bank, i: usize) -> Result<&[u8]> {
        let (parms, _) = self.bank_shape(b)?;
        let at = b.header + 0xe + i * (parms + 2);
        self.idx
            .get(at..at + parms)
            .context("truncated sample table")
    }

    /// `iSPCH_GetSampleSizeData`.
    pub fn span(&self, b: Bank, i: usize) -> Result<Span> {
        let (parms, n) = self.bank_shape(b)?;
        let stride = parms + 2;
        let unit = (u8_at(&self.idx, b.header + 7)? as u64 + 1) * 0x100;
        let entry = b.header + 0xc + i * stride;
        let start = u16_at(&self.idx, entry)? as u64 * unit;
        let end = if i + 1 < n {
            u16_at(&self.idx, entry + stride)?
        } else {
            u16_at(&self.idx, b.header + 8)?
        } as u64
            * unit;
        ensure!(end > start, "empty speech sample");
        Ok(Span {
            offset: b.data + start,
            size: (end - start) as u32,
        })
    }

    fn sentences(&self, event: usize) -> Result<Vec<usize>> {
        let n = u8_at(&self.evt, event + 6)? as usize;
        (0..n)
            .map(|k| Ok(event + u16_at(&self.evt, event + 0xc + 2 * k)? as usize * 4))
            .collect()
    }

    fn phrases(&self, sentence: usize) -> Result<Vec<usize>> {
        let n = (u8_at(&self.evt, sentence + 2)? >> 2) as usize;
        (0..n)
            .map(|k| Ok(sentence + u8_at(&self.evt, sentence + 8 + k)? as usize * 4))
            .collect()
    }

    /// `iSPCH_MatchSample` (kind 0xff accepted, see the module notes). `params[k]` is event parameter `k` (index 0
    /// is the event spec word, 1 the speaker).
    fn matches(&self, phrase: usize, params: &[u32], sample: &[u8]) -> Result<bool> {
        let n = (u8_at(&self.evt, phrase + 4)? as i8).max(0) as usize;
        for (i, &v) in sample.iter().enumerate().take(n) {
            if v > 0x1f {
                return Ok(false);
            }
            let bit = 1u32 << v;
            let spec = phrase + 8 + i * 8;
            if bit & u32_at(&self.evt, spec)? == 0 {
                return Ok(false);
            }
            match u8_at(&self.evt, spec + 4)? {
                0 | 0xfe | 0xff => {}
                k => {
                    if bit & params.get(k as usize).copied().unwrap_or(u32::MAX) == 0 {
                        return Ok(false);
                    }
                }
            }
        }
        Ok(true)
    }

    /// `iSPCH_GetPhraseBank`.
    fn phrase_bank(&self, phrase: usize, params: &[u32]) -> Result<Option<Bank>> {
        let id = u16_at(&self.evt, phrase)?;
        let index = u8_at(&self.evt, phrase + 2)? as usize;
        Ok(match u8_at(&self.evt, phrase + 3)? {
            0 | 2 => self.bank(id, None),
            1 => params
                .get(index)
                .and_then(|&p| self.bank(id, Some(p as u16))),
            _ => None,
        })
    }

    /// Choose the samples MW would play for `event` with `params` (`params[0]` the speaker id, then the event's
    /// parameters in its CSIS struct order). None: the event is unknown, its chance roll failed, or no sentence has
    /// samples for these parameters (e.g. that voice never recorded it).
    pub fn choose(&mut self, event: u16, params: &[u32]) -> Result<Option<Vec<Span>>> {
        let Some(&e) = self.events.get(&event) else {
            return Ok(None);
        };
        if self.rand(100) as u8 > u8_at(&self.evt, e + 9)? {
            return Ok(None);
        }
        // event parameter array as SPCH sees it: [spec, speaker, ...]
        let mut p = vec![0u32];
        p.extend_from_slice(params);
        let sentences = self.sentences(e)?;
        let weights: Vec<u32> = sentences
            .iter()
            .map(|&s| {
                u8_at(&self.evt, s).map(|w| (w & 0x1f) as u32 * WEIGHT_MULTIPLE[(w >> 5) as usize])
            })
            .collect::<Result<_>>()?;
        // iSPCH_OrderSentences: weighted draw without replacement, zero weights last
        let mut order = Vec::with_capacity(sentences.len());
        let mut pool: Vec<(usize, u32)> = weights
            .iter()
            .copied()
            .enumerate()
            .filter(|(_, w)| *w > 0)
            .collect();
        while !pool.is_empty() {
            let total: u32 = pool.iter().map(|(_, w)| w).sum();
            let mut r = self.rand(total) as i64;
            let k = pool.iter().position(|(_, w)| {
                r -= *w as i64;
                r < 0
            });
            let k = k.unwrap_or(pool.len() - 1);
            order.push(pool.remove(k).0);
        }
        order.extend(
            weights
                .iter()
                .enumerate()
                .filter(|(_, w)| **w == 0)
                .map(|(i, _)| i),
        );
        'sentence: for si in order {
            let s = sentences[si];
            if self.rand(100) as u8 >= u8_at(&self.evt, s + 1)? {
                continue;
            }
            let mut picks = Vec::new();
            for phrase in self.phrases(s)? {
                let Some(b) = self.phrase_bank(phrase, &p)? else {
                    continue 'sentence;
                };
                let (_, n) = self.bank_shape(b)?;
                let mut fresh = Vec::new();
                let mut stale = Vec::new();
                let recent = self.recent.get(&(b.id, b.sub)).cloned().unwrap_or_default();
                for i in 0..n {
                    if self.matches(phrase, &p, self.sample_parms(b, i)?)? {
                        if recent.contains(&(i as u8)) {
                            stale.push(i)
                        } else {
                            fresh.push(i)
                        }
                    }
                }
                // iSPCH_ChooseSamples: a sample played recently only when nothing else matches (the oldest)
                let pick = if !fresh.is_empty() {
                    fresh[self.rand(fresh.len() as u32) as usize]
                } else if let Some(&oldest) =
                    recent.iter().find(|r| stale.contains(&(**r as usize)))
                {
                    oldest as usize
                } else {
                    continue 'sentence;
                };
                picks.push((b, pick));
            }
            if picks.is_empty() {
                continue;
            }
            let mut spans = Vec::with_capacity(picks.len());
            for (b, i) in picks {
                spans.push(self.span(b, i)?);
                let queue = u8_at(&self.idx, b.header + 6)? as usize;
                let q = self.recent.entry((b.id, b.sub)).or_default();
                q.push_back(i as u8);
                while q.len() > queue.max(1) {
                    q.pop_front();
                }
            }
            return Ok(Some(spans));
        }
        Ok(None)
    }

    /// Read the SCHl streams of `spans` from the BIG.
    pub fn read(&self, spans: &[Span]) -> Result<Vec<Vec<u8>>> {
        let mut f = std::fs::File::open(&self.big)
            .with_context(|| format!("open {}", self.big.display()))?;
        spans
            .iter()
            .map(|s| {
                f.seek(SeekFrom::Start(s.offset))?;
                let mut b = vec![0; s.size as usize];
                f.read_exact(&mut b)?;
                ensure!(
                    b.starts_with(b"SCHl"),
                    "speech sample is not an EA SCHl stream"
                );
                Ok(b)
            })
            .collect()
    }

    /// Every sample of every bank (and sub-bank) the given events can use: what a phone's audio cache needs.
    pub fn all_spans_for(&self, events: &[u16]) -> Result<Vec<Span>> {
        let mut ids = std::collections::BTreeSet::new();
        for &ev in events {
            let Some(&e) = self.events.get(&ev) else {
                continue;
            };
            for s in self.sentences(e)? {
                for ph in self.phrases(s)? {
                    ids.insert(u16_at(&self.evt, ph)?);
                }
            }
        }
        let mut out = Vec::new();
        for b in self.banks.iter().copied().filter(|b| ids.contains(&b.id)) {
            for i in 0..self.bank_shape(b)?.1 {
                out.push(self.span(b, i)?);
            }
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A one-event database: event 214 (Spotted), one sentence, one phrase on bank 0x1a0 by speaker sub-bank, one
    /// sample parameter tied to event parameter 2 (intensity); bank sub 3 has 4 samples, intensities 0,0,1,1.
    fn tiny() -> SpeechDb {
        let mut evt = vec![0u8; 0x40];
        evt[0..4].copy_from_slice(&0x0312_0000u32.to_be_bytes());
        evt[0x10..0x12].copy_from_slice(&1u16.to_be_bytes());
        evt[0x18..0x1a].copy_from_slice(&(0x20u16 / 4).to_be_bytes());
        // event at 0x20
        let e = 0x20;
        evt[e..e + 2].copy_from_slice(&214u16.to_be_bytes());
        evt[e + 6] = 1; // sentences
        evt[e + 9] = 100; // chance
        evt[e + 0xb] = 2;
        evt[e + 0xc..e + 0xe].copy_from_slice(&(4u16).to_be_bytes()); // sentence at e+16
        let s = e + 16;
        evt.resize(0x80, 0);
        evt[s] = 0x39;
        evt[s + 1] = 100;
        evt[s + 2] = 1 << 2;
        evt[s + 8] = 4; // phrase at s+16
        let ph = s + 16;
        evt[ph..ph + 2].copy_from_slice(&0x1a0u16.to_be_bytes());
        evt[ph + 2] = 1; // speaker param index
        evt[ph + 3] = 1; // sub-bank by param
        evt[ph + 4] = 1; // one sample parameter
        evt[ph + 8..ph + 12].copy_from_slice(&3u32.to_be_bytes());
        evt[ph + 12] = 2; // event parameter 2
                          // idx: one bank item, header right after the table
        let mut idx = vec![0u8; 0x58 + 16];
        idx[0..4].copy_from_slice(&1u32.to_be_bytes());
        idx[0x54..0x58].copy_from_slice(&1u32.to_be_bytes());
        let h = idx.len();
        idx[0x58..0x5c].copy_from_slice(&0x0100_0000u32.to_be_bytes());
        idx[0x5c..0x60].copy_from_slice(&0x20u32.to_be_bytes());
        idx[0x60..0x64].copy_from_slice(&(h as u32).to_be_bytes());
        idx[0x64..0x68].copy_from_slice(&0x1000u32.to_be_bytes());
        let mut hdr = vec![0u8; 0x20];
        hdr[0..2].copy_from_slice(&0x1a0u16.to_be_bytes());
        hdr[2..4].copy_from_slice(&3u16.to_be_bytes());
        hdr[4] = 1;
        hdr[5] = 4;
        hdr[6] = 2;
        hdr[8..10].copy_from_slice(&8u16.to_be_bytes());
        for (i, (start, parm)) in [(0u16, 0u8), (2, 0), (4, 1), (6, 1)].iter().enumerate() {
            let at = 0xc + i * 3;
            hdr[at..at + 2].copy_from_slice(&start.to_be_bytes());
            hdr[at + 2] = *parm;
        }
        idx.extend_from_slice(&hdr);
        SpeechDb::parse(evt, idx, PathBuf::from("unused.big")).unwrap()
    }

    #[test]
    fn a_high_intensity_spotted_call_picks_only_high_samples_and_avoids_repeats() {
        let mut db = tiny();
        // intensity High = 2 (Type_intensity), so samples with parameter value 1
        let a = db.choose(214, &[3, 2]).unwrap().unwrap();
        let b = db.choose(214, &[3, 2]).unwrap().unwrap();
        for s in [a[0], b[0]] {
            assert!(
                s.offset == 0x1000 + 4 * 256 || s.offset == 0x1000 + 6 * 256,
                "{s:?} is a Normal sample"
            );
            assert_eq!(s.size, 512);
        }
        assert_ne!(
            a, b,
            "the repeat queue should alternate the two High samples"
        );
    }

    #[test]
    fn an_unrecorded_voice_or_unknown_event_yields_nothing() {
        let mut db = tiny();
        assert!(
            db.choose(214, &[5, 1]).unwrap().is_none(),
            "voice 5 has no sub-bank"
        );
        assert!(db.choose(999, &[3, 1]).unwrap().is_none());
    }

    /// The user's own MW data, when present (D:/mw-gc/extracted/speech/SOUND/SPEECH).
    #[test]
    #[ignore]
    fn retail_cop_speech_resolves_the_radio_events() {
        let mut db = SpeechDb::load(Path::new("D:/mw-gc/extracted/speech/SOUND/SPEECH")).unwrap();
        let spotted = db.choose(event::SPOTTED, &[3, 2]).unwrap().unwrap();
        assert_eq!(spotted.len(), 1);
        let bytes = db.read(&spotted).unwrap();
        assert!(bytes[0].starts_with(b"SCHl"));
        assert!(db.choose(event::CALL_FOR_BU, &[3, 2, 1]).unwrap().is_some());
        assert!(db
            .choose(event::HEAT_JUMP, &[speaker::DISPATCH, 4])
            .unwrap()
            .is_some());
        // every call the police radio makes resolves for some voice of its class
        let calls: [(u16, &[u32], &[u32]); 18] = [
            (event::SPOTTED, &speaker::PRIMARY, &[1]),
            (event::INIT_PURSUIT, &speaker::PRIMARY, &[1]),
            (event::DISP_PURS_ESC_GEN, &[speaker::DISPATCH], &[1]),
            (event::LOST_VISUAL, &speaker::PRIMARY, &[2]),
            (event::REGAIN_VISUAL, &speaker::PRIMARY, &[2]),
            (event::LOST_SUSPECT, &speaker::PRIMARY, &[1]),
            (event::HEAT_JUMP, &[speaker::DISPATCH], &[8]),
            (event::CALL_FOR_BU, &speaker::PRIMARY, &[2, 1]),
            (event::DISP_BACKUP_UPDATE, &[speaker::DISPATCH], &[1]),
            (event::CALL_FOR_RB, &speaker::PRIMARY, &[2, 1]),
            (event::RB_ENGAGE, &speaker::SECONDARY, &[1]),
            (event::UNIT_DISABLED, &speaker::PRIMARY, &[2, 2]),
            (event::INTENT_TO_RAM, &speaker::PRIMARY, &[2]),
            (event::BULLHORN_ARREST, &speaker::PRIMARY, &[1]),
            (event::ARREST, &speaker::PRIMARY, &[1]),
            (event::DISP_ARREST_REPLY, &[speaker::DISPATCH], &[]),
            (event::DISP_TIME_EXPIRED, &[speaker::DISPATCH], &[]),
            (event::COLL_WORLD_CIVI, &speaker::PRIMARY, &[1]),
        ];
        let mut missing = Vec::new();
        for (ev, voices, rest) in calls {
            let any = (0..8).any(|_| {
                (3..=8u32).chain(voices.iter().copied()).any(|v| {
                    let mut p = vec![v];
                    p.extend_from_slice(rest);
                    db.choose(ev, &p).unwrap().is_some()
                })
            });
            if !any {
                missing.push(ev);
            }
        }
        assert!(missing.is_empty(), "no samples for events {missing:?}");
    }
}
