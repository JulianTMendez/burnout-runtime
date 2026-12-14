//! Read-only retail audio catalog. References come from VehicleList, AttribSys
//! BIN/VLT fixups and ContentSpec registry paths, never filename guesses.
use super::ginsu::Ginsu;
use anyhow::{ensure, Context, Result};
use std::{
    collections::{HashMap, HashSet},
    fs::File,
    io::{Read, Seek, SeekFrom},
    path::{Path, PathBuf},
    sync::Arc,
};

pub fn u32_at(d: &[u8], at: usize) -> Result<u32> {
    Ok(u32::from_le_bytes(
        d.get(at..at.checked_add(4).context("offset overflow")?)
            .context("truncated audio data")?
            .try_into()?,
    ))
}
fn u64_at(d: &[u8], at: usize) -> Result<u64> {
    Ok(u64::from_le_bytes(
        d.get(at..at.checked_add(8).context("offset overflow")?)
            .context("truncated audio data")?
            .try_into()?,
    ))
}
pub fn hash(s: &str) -> u32 {
    crc32fast::hash(s.to_ascii_lowercase().as_bytes())
}
fn cgs_id(mut id: u64) -> String {
    let mut digits = [0; 12];
    for d in digits.iter_mut().rev() {
        *d = (id % 40) as u8;
        id /= 40;
    }
    digits
        .into_iter()
        .map(|d| match d {
            3..=12 => (b'0' + d - 3) as char,
            13..=38 => (b'A' + d - 13) as char,
            39 => '_',
            1 => '-',
            2 => '/',
            _ => ' ',
        })
        .collect::<String>()
        .trim_end()
        .to_owned()
}

#[derive(Clone)]
pub struct Resource {
    pub id: u64,
    pub kind: u32,
    pub data: Vec<u8>,
}
/// Only read/decompress the requested main blocks (world bundles have large graphics blocks).
pub fn resources(path: &Path, kinds: &[u32]) -> Result<Vec<Resource>> {
    let mut f = File::open(path).with_context(|| format!("open {}", path.display()))?;
    let mut head = vec![0; bundle::HEADER_LEN];
    f.read_exact(&mut head)?;
    ensure!(
        head.starts_with(b"bnd2") && u32_at(&head, 4)? == 2,
        "audio needs a little endian BundleV2"
    );
    let n = u32_at(&head, 16)? as usize;
    let off = u32_at(&head, 20)? as usize;
    ensure!(n <= 100000 && off >= head.len(), "invalid bundle table");
    let end = off
        .checked_add(n * bundle::ENTRY_LEN)
        .context("table overflow")?;
    ensure!(end as u64 <= f.metadata()?.len(), "truncated bundle table");
    head.resize(end, 0);
    f.seek(SeekFrom::Start(bundle::HEADER_LEN as u64))?;
    f.read_exact(&mut head[bundle::HEADER_LEN..])?;
    let b = bundle::Bundle::parse(&head)?;
    let mut out = Vec::new();
    for e in &b.entries {
        if !kinds.contains(&e.type_id) {
            continue;
        }
        let size = e.on_disk[0].size();
        let want = e.uncompressed[0].size();
        ensure!(
            size <= 256 << 20 && want <= 256 << 20,
            "oversized audio resource"
        );
        f.seek(SeekFrom::Start(
            b.header.data_offsets[0] as u64 + e.disk_offset[0] as u64,
        ))?;
        let mut raw = vec![0; size];
        f.read_exact(&mut raw)?;
        let data = if b.header.compressed() && !raw.is_empty() {
            let mut decoded = Vec::with_capacity(want);
            flate2::read::ZlibDecoder::new(&raw[..])
                .take(want as u64 + 1)
                .read_to_end(&mut decoded)?;
            ensure!(decoded.len() == want, "audio resource size mismatch");
            decoded
        } else {
            raw
        };
        out.push(Resource {
            id: e.id,
            kind: e.type_id,
            data,
        });
    }
    Ok(out)
}
pub fn body(d: &[u8]) -> Result<&[u8]> {
    let n = u32_at(d, 0)? as usize;
    let off = u32_at(d, 4)? as usize;
    ensure!(off == 16, "unexpected BinaryFileResource envelope");
    let b = d
        .get(off..off.checked_add(n).context("envelope overflow")?)
        .context("truncated BinaryFileResource")?;
    Ok(b.strip_prefix(b"domain=E").unwrap_or(b))
}

struct Vault<'a> {
    bin: &'a [u8],
    texts: HashMap<usize, usize>,
    collections: Vec<(u64, u64, usize)>,
}
impl<'a> Vault<'a> {
    fn parse(d: &'a [u8]) -> Result<Self> {
        let slice = |o, n| -> Result<&[u8]> {
            let at = u32_at(d, o)? as usize;
            let len = u32_at(d, n)? as usize;
            d.get(at..at.checked_add(len).context("vault overflow")?)
                .context("truncated vault")
        };
        let vlt = slice(0, 4)?;
        let bin = slice(8, 12)?;
        let mut p = 0;
        let mut exp = None;
        let mut ptr = None;
        while p < vlt.len() {
            let len = u32_at(vlt, p + 4)? as usize;
            ensure!(len >= 8, "invalid vault chunk");
            let chunk = vlt
                .get(p + 8..p.checked_add(len).context("chunk overflow")?)
                .context("truncated vault chunk")?;
            match &vlt[p..p + 4] {
                b"Np x" => {}
                b"NpxE" => exp = Some(chunk),
                b"NrtP" => ptr = Some(chunk),
                _ => {}
            }
            p += len;
        }
        let mut fix = HashMap::new();
        let mut texts = HashMap::new();
        let mut context = 0;
        for r in ptr.context("missing PtrN")?.chunks_exact(16) {
            let slot = u32_at(r, 0)? as usize;
            let kind = u16::from_le_bytes(r[4..6].try_into()?);
            let flag = u16::from_le_bytes(r[6..8].try_into()?);
            let target = usize::try_from(u64_at(r, 8)?)?;
            match kind {
                0 => break,
                2 => context = flag,
                3 if context == 0 => {
                    fix.insert(slot, target);
                }
                3 if context == 1 => {
                    texts.insert(slot, target);
                }
                _ => {}
            }
        }
        let exp = exp.context("missing ExpN")?;
        let n = u32_at(exp, 0)? as usize;
        ensure!(
            n <= exp.len().saturating_sub(8) / 24,
            "truncated vault exports"
        );
        let mut collections = Vec::new();
        for i in 0..n {
            let at = u32_at(exp, 8 + i * 24 + 20)? as usize;
            if let Some(&layout) = fix.get(&(at + 40)) {
                collections.push((u64_at(vlt, at)?, u64_at(vlt, at + 8)?, layout));
            }
        }
        Ok(Self {
            bin,
            texts,
            collections,
        })
    }
    fn text(&self, at: usize) -> Option<String> {
        let d = self.bin.get(*self.texts.get(&at)?..)?;
        std::str::from_utf8(&d[..d.iter().position(|&c| c == 0)?])
            .ok()
            .map(str::to_owned)
    }
    fn float(&self, at: usize) -> Result<f32> {
        let v = f32::from_bits(u32_at(self.bin, at)?);
        ensure!(v.is_finite(), "nonfinite engine attribute");
        Ok(v)
    }
}

#[derive(Debug, Clone)]
pub struct Stream {
    pub name: String,
    pub path: String,
    pub sns: PathBuf,
    pub header: Vec<u8>,
}
#[derive(Debug, Clone)]
pub struct Song {
    pub title: String,
    pub artist: String,
    pub stream: String,
}
#[derive(Clone)]
pub struct Emitter {
    pub position: [f32; 3],
    pub radius: f32,
    pub name: String,
}
#[derive(Clone)]
pub struct Engine {
    pub accel: Arc<Ginsu>,
    pub decel: Arc<Ginsu>,
    pub idle: f32,
    pub max: f32,
    pub master: f32,
    pub idle_gain: f32,
    pub accel_gain: f32,
    pub decel_gain: f32,
    pub volume: [f32; 4],
    pub rpm_map: [f32; 4],
    pub mix: [f32; 8],
    pub loop_mix: [f32; 6],
    pub decel_min: f32,
    pub decel_max: f32,
    pub boost_bank: String,
    pub whine_bank: String,
    pub turbo_bank: String,
}
#[derive(Clone)]
pub struct Graph {
    pub points: Vec<[f32; 2]>,
}
impl Graph {
    pub fn value(&self, x: f32) -> f32 {
        let x = x.clamp(self.points[0][0], self.points.last().unwrap()[0]);
        let i = self
            .points
            .partition_point(|p| p[0] <= x)
            .saturating_sub(1)
            .min(self.points.len() - 2);
        let a = self.points[i];
        let b = self.points[i + 1];
        a[1] + (b[1] - a[1]) * (x - a[0]) / (b[0] - a[0])
    }
}
#[derive(Clone)]
pub struct Partial {
    pub bytes: Vec<u8>,
    pub pitch: Graph,
    pub rpm_gain: Graph,
    pub throttle_gain: Graph,
}
#[derive(Clone)]
pub struct RegionMap {
    width: usize,
    height: usize,
    values: Vec<u8>,
}
impl RegionMap {
    fn parse(d: &[u8]) -> Result<Self> {
        ensure!(d.len() >= 4, "truncated region map");
        let width = u16::from_le_bytes(d[..2].try_into()?) as usize;
        let height = u16::from_le_bytes(d[2..4].try_into()?) as usize;
        ensure!(width > 0 && height > 0, "empty region map");
        let values = d
            .get(4..4 + width * height)
            .context("truncated region cells")?
            .to_vec();
        Ok(Self {
            width,
            height,
            values,
        })
    }
    pub fn at(&self, pos: [f32; 3]) -> u8 {
        let x = ((pos[0] + 4208.) / 8270. * self.width as f32) as i32;
        let y = ((pos[2] + 3846.) / 6101. * self.height as f32) as i32;
        if x < 0 || y < 0 || x >= self.width as i32 || y >= self.height as i32 {
            255
        } else {
            self.values[y as usize * self.width + x as usize]
        }
    }
}
pub const BED_NAMES: [&str; 21] = [
    "OceanView",
    "WestAcres",
    "TwinBridges",
    "BigSurfBeach",
    "EasternShore",
    "HillsidePass",
    "HeartbreakHills",
    "RockridgeCliffs",
    "SouthBay",
    "ParkVale",
    "ParadiseWharf",
    "CrystalSummit",
    "LonePeaks",
    "SunsetValley",
    "Downtown",
    "RiverCity",
    "MotorCity",
    "Waterfront",
    "DowntownTraffic",
    "DowntownTrafficHv",
    "tunnel_amb",
];
#[derive(Clone)]
pub struct Catalog {
    pub root: PathBuf,
    pub engine: Engine,
    pub streams: HashMap<String, Stream>,
    pub songs: Vec<Song>,
    pub emitter_names: Vec<String>,
    pub emitters: Vec<Emitter>,
    pub emitter_waves: HashMap<String, Vec<u8>>,
    pub partials: Vec<Partial>,
    pub regions: RegionMap,
}

pub fn registry(d: &[u8]) -> Result<Vec<(String, u32)>> {
    let cap = u32_at(d, 4)? as usize;
    let arena_end = u32_at(d, 12)? as usize;
    ensure!(
        cap <= d.len().saturating_sub(28) / 4 && arena_end <= d.len(),
        "invalid audio registry"
    );
    let mut seen = HashSet::new();
    let mut out = Vec::new();
    for i in 0..cap {
        let at = u32_at(d, 28 + 4 * i)? as usize;
        if at == 0 || !seen.insert(at) {
            continue;
        }
        ensure!(
            at >= 28 + 4 * cap && at + 16 <= arena_end,
            "registry slot outside arena"
        );
        if u32_at(d, at + 4)? != 0x511a448b {
            continue;
        }
        let len = u16::from_le_bytes(d[at + 12..at + 14].try_into()?) as usize;
        let path = std::str::from_utf8(
            d.get(at + 16..at + 16 + len)
                .context("truncated content path")?,
        )?
        .trim_end_matches('\0')
        .to_owned();
        out.push((path, u32_at(d, at)?));
    }
    Ok(out)
}
fn one(root: &Path, name: &str, kind: u32) -> Result<Vec<u8>> {
    Ok(resources(&root.join(name), &[kind])?
        .into_iter()
        .next()
        .with_context(|| format!("missing type {kind:x} in {name}"))?
        .data)
}
impl Catalog {
    pub fn load(root: &Path, vehicle: &str) -> Result<Self> {
        let mut catalog = Self::load_engine(root, vehicle)?;
        catalog.load_environment()?;
        Ok(catalog)
    }
    /// Load only the vehicle engine and its authored loop partials. Playback can
    /// start before music registries, ambience data or map scanning completes.
    pub fn load_engine(root: &Path, vehicle: &str) -> Result<Self> {
        let list = one(root, "VEHICLES/VEHICLELIST.BUNDLE", 0x10005)?;
        let n = u32_at(&list, 0)? as usize;
        let off = u32_at(&list, 4)? as usize;
        ensure!(
            n <= list.len().saturating_sub(off) / 264,
            "truncated VehicleList"
        );
        let id = vehicle
            .strip_prefix("VEH_")
            .unwrap_or(vehicle)
            .strip_suffix("_GR.BIN")
            .unwrap_or(vehicle.strip_prefix("VEH_").unwrap_or(vehicle));
        let e = list[off..off + n * 264]
            .chunks_exact(264)
            .find(|e| {
                bp_vehicle::decode_id(u64::from_le_bytes(e[..8].try_into().unwrap()))
                    .eq_ignore_ascii_case(id)
            })
            .context("vehicle missing from retail audio list")?;
        let engine_name = cgs_id(u64_at(e, 0xc0)?);
        // VehicleList stores the numeric AssetGuid; GetHashKey hashes its decimal text.
        let key = bp_ice::hash_key(&u64_at(e, 0xb8)?.to_string());
        let engine_resources = resources(
            &root.join(format!("ENGINES/{:08X}.BUNDLE", hash(&engine_name))),
            &[0x1c, 0xa021, 0xa020, 0xa000, 0x10000],
        )?;
        let vault = Vault::parse(
            &engine_resources
                .iter()
                .find(|r| r.kind == 0x1c)
                .context("missing engine vault")?
                .data,
        )?;
        let (_, _, at) = vault
            .collections
            .iter()
            .find(|&&(k, c, _)| k == key && c == 0x7f161d94482cb3bf)
            .context("engine collection not found")?;
        let at = *at;
        let ginsu = |offset| -> Result<Arc<Ginsu>> {
            let name = vault
                .text(at + offset)
                .context("unresolved Ginsu filename")?;
            let rid = hash(&name) as u64;
            let r = engine_resources
                .iter()
                .find(|r| r.kind == 0xa021 && r.id == rid)
                .with_context(|| format!("missing Ginsu {name} ({rid:x})"))?;
            Ok(Arc::new(Ginsu::parse(body(&r.data)?)?))
        };
        let curve = |o| -> Result<[f32; 4]> {
            Ok([
                vault.float(at + o + 4)?,
                vault.float(at + o + 20)?,
                vault.float(at + o + 36)?,
                vault.float(at + o + 52)?,
            ])
        };
        let engine = Engine {
            accel: ginsu(0x164)?,
            decel: ginsu(0x160)?,
            idle: vault.float(at + 0x1b0)?,
            max: vault.float(at + 0x18c)?,
            master: vault.float(at + 0x190)? * vault.float(at + 0x194)?,
            idle_gain: vault.float(at + 0x1b4)?,
            accel_gain: vault.float(at + 0x1d8)?,
            decel_gain: vault.float(at + 0x1c4)?,
            volume: curve(0)?,
            rpm_map: curve(0x40)?,
            mix: [
                vault.float(at + 0x1c8)?,
                vault.float(at + 0x1d4)?,
                vault.float(at + 0x1cc)?,
                vault.float(at + 0x1d0)?,
                vault.float(at + 0x1bc)?,
                vault.float(at + 0x1c0)?,
                vault.float(at + 0x21c)?,
                vault.float(at + 0x220)?,
            ],
            loop_mix: [0.; 6],
            decel_min: vault.float(at + 0x210)?,
            decel_max: vault.float(at + 0x214)?,
            boost_bank: vault.text(at + 0x158).unwrap_or_default(),
            whine_bank: vault.text(at + 0x150).unwrap_or_default(),
            turbo_bank: vault.text(at + 0x154).unwrap_or_default(),
        };
        ensure!(
            engine.max > engine.idle && engine.idle > 0.,
            "invalid engine tuning"
        );
        let mut engine = engine;
        engine.loop_mix = [
            vault.float(at + 0x198)?,
            vault.float(at + 0x19c)?,
            vault.float(at + 0x1a0)?,
            vault.float(at + 0x1a4)?,
            vault.float(at + 0x1a8)?,
            vault.float(at + 0x1ac)?,
        ];
        let loop_path = vault.text(at + 0x15c).context("missing LoopModel path")?;
        let model = &engine_resources
            .iter()
            .find(|r| r.kind == 0x10000 && r.id == hash(&loop_path) as u64)
            .context("missing LoopModel")?
            .data;
        ensure!(
            u32_at(model, 0)? == 7 && u32_at(model, 4)? == 1497648705,
            "unsupported LoopModel"
        );
        let partial_at = u32_at(model, 8)? as usize;
        let partial_count = u32_at(model, 12)? as usize;
        ensure!(partial_count <= 10, "too many loop partials");
        let reg = registry(
            &engine_resources
                .iter()
                .find(|r| r.kind == 0xa000)
                .context("missing engine ContentSpec registry")?
                .data,
        )?;
        let mut partials = Vec::new();
        for i in 0..partial_count {
            let p = partial_at + i * 12;
            let name = u32_at(model, p)?;
            let graphs = u32_at(model, p + 4)? as usize;
            ensure!(
                *model.get(p + 8).context("truncated loop partial")? == 3,
                "unexpected loop graph count"
            );
            let graph = |index: usize, x: u8, y: u8| -> Result<Graph> {
                let at = graphs + index * 8;
                let points = u32_at(model, at)? as usize;
                let num = *model.get(at + 4).context("truncated graph")? as usize;
                ensure!(
                    num >= 2 && model.get(at + 5) == Some(&x) && model.get(at + 6) == Some(&y),
                    "invalid loop graph axes"
                );
                let mut out = Vec::new();
                for j in 0..num {
                    let v = [
                        f32::from_bits(u32_at(model, points + j * 8)?),
                        f32::from_bits(u32_at(model, points + j * 8 + 4)?),
                    ];
                    ensure!(v.iter().all(|x| x.is_finite()), "nonfinite loop graph");
                    out.push(v);
                }
                ensure!(
                    out.windows(2).all(|p| p[0][0] < p[1][0]),
                    "unordered loop graph"
                );
                Ok(Graph { points: out })
            };
            let (path, _) = reg
                .iter()
                .find(|(_, key)| *key == name)
                .context("loop wave reference unresolved")?;
            let wave = engine_resources
                .iter()
                .find(|r| r.kind == 0xa020 && r.id == hash(path) as u64)
                .context("missing loop wave")?;
            partials.push(Partial {
                bytes: body(&wave.data)?.to_vec(),
                pitch: graph(0, 1, 2)?,
                rpm_gain: graph(1, 1, 1)?,
                throttle_gain: graph(2, 3, 1)?,
            });
        }
        Ok(Self {
            root: root.to_owned(),
            engine,
            partials,
            streams: HashMap::new(),
            songs: Vec::new(),
            emitter_names: Vec::new(),
            emitters: Vec::new(),
            emitter_waves: HashMap::new(),
            regions: RegionMap {
                width: 1,
                height: 1,
                values: vec![255],
            },
        })
    }
    /// Resolve optional environment and streaming subsystems independently of
    /// engine startup. On failure the caller retains its engine-only catalog.
    pub fn load_environment(&mut self) -> Result<()> {
        let root = &self.root;
        let headers: HashMap<_, _> =
            resources(&root.join("SOUND/STREAMS/STREAMHEADERS.BUNDLE"), &[0xa020])?
                .into_iter()
                .map(|r| (r.id, r.data))
                .collect();
        let reg = one(root, "SOUND/STREAMS/STREAMSREGISTRY.BUNDLE", 0xa000)?;
        let mut streams = HashMap::new();
        for (path, _) in registry(&reg)? {
            let Some((content, filename)) = path.split_once('|') else {
                continue;
            };
            let filename = filename.split('|').next().unwrap_or(filename);
            let relative = filename.replace('\\', "/");
            ensure!(
                !relative.is_empty()
                    && relative.split('/').all(|part| !part.is_empty()
                        && part != ".."
                        && part != "."
                        && !part.contains(':')),
                "unsafe stream filename"
            );
            let sns = root.join("SOUND/STREAMS").join(&relative);
            let Some(header) = headers.get(&(hash(content) as u64)) else {
                continue;
            };
            if !sns.is_file() {
                continue;
            }
            let basename = relative.rsplit('/').next().unwrap_or(&relative);
            let name = basename.strip_suffix(".SNS").unwrap_or(basename).to_owned();
            streams.insert(
                name.to_ascii_lowercase(),
                Stream {
                    name,
                    path: content.to_owned(),
                    sns,
                    header: body(header)?.to_vec(),
                },
            );
        }
        let global = one(root, "SOUND/BURNOUTGLOBALDATA.BIN", 0x1c)?;
        let v = Vault::parse(&global)?;
        let mut songs = Vec::new();
        for &(_, c, at) in &v.collections {
            if c == 0x858461ecf9654b4c {
                if let (Some(title), Some(stream), Some(artist)) =
                    (v.text(at), v.text(at + 4), v.text(at + 8))
                {
                    if streams.contains_key(&stream.to_ascii_lowercase()) {
                        songs.push(Song {
                            title,
                            artist,
                            stream,
                        });
                    }
                }
            }
        }
        songs.sort_by(|a, b| a.title.cmp(&b.title));
        let mut emitter_names = Vec::new();
        let (_, _, list_at) = v
            .collections
            .iter()
            .find(|&&(k, _, _)| k == 0x23d8be2c59cfebb0)
            .context("missing world emitter list")?;
        let count = u32_at(v.bin, list_at + 0x4b8)? as usize;
        ensure!(count <= 50, "invalid emitter count");
        for i in 0..count {
            let k = u64_at(v.bin, list_at + 8 + i * 24 + 8)?;
            let (_, _, at) = v
                .collections
                .iter()
                .find(|&&(key, _, _)| key == k)
                .context("missing world emitter")?;
            emitter_names.push(v.text(*at).context("missing emitter name")?);
        }
        // worldemitter.EmitterName is the full WaveFile ContentSpec path.
        let waves: HashMap<_, _> = resources(&root.join("SOUND/WORLD/EMITTERS.BUNDLE"), &[0xa020])?
            .into_iter()
            .map(|r| (r.id, r.data))
            .collect();
        let mut emitter_waves = HashMap::new();
        for name in &emitter_names {
            if let Some(d) = waves.get(&(hash(name) as u64)) {
                emitter_waves.insert(name.clone(), body(d)?.to_vec());
            }
        }
        let regions = RegionMap::parse(body(&one(root, "SOUND/REGIONS/AMBIENCES.DAT", 0x30)?)?)?;
        self.streams = streams;
        self.songs = songs;
        self.emitter_names = emitter_names;
        self.emitter_waves = emitter_waves;
        self.regions = regions;
        Ok(())
    }
    pub fn load_maps(&mut self) -> Result<()> {
        let mut files = std::fs::read_dir(&self.root)?
            .filter_map(|e| e.ok().map(|e| e.path()))
            .filter(|p| {
                p.file_name().is_some_and(|n| {
                    let s = n.to_string_lossy();
                    s.starts_with("TRK_UNIT") && s.ends_with("_GR.BNDL")
                })
            })
            .collect::<Vec<_>>();
        files.sort();
        for file in files {
            let stem = file
                .file_name()
                .context("missing map filename")?
                .to_string_lossy();
            let expected = hash(&format!(
                "{}_Emitter",
                stem.strip_suffix("_GR.BNDL")
                    .context("bad track filename")?
            )) as u64;
            for r in resources(&file, &[0x10016])? {
                // Retail PC leaves the root-type word zero for both maps. The loader
                // selects TRK_UNIT{n}_Emitter by resource ID, not the unfilled word.
                if r.id != expected {
                    continue;
                }
                let d = r.data;
                // Original PC is 32-bit: StaticSoundMap header 0x40, entities @+0x30.
                let at = u32_at(&d, 0x30)? as usize;
                let n = u32_at(&d, 0x34)? as usize;
                ensure!(
                    n <= d.len().saturating_sub(at) / 16,
                    "truncated static sound map"
                );
                for e in d[at..at + 16 * n].chunks_exact(16) {
                    let packed = u32_at(e, 12)?;
                    let kind = (packed >> 16) as usize;
                    if let Some(name) = self.emitter_names.get(kind) {
                        let position = [
                            f32::from_bits(u32_at(e, 0)?),
                            f32::from_bits(u32_at(e, 4)?),
                            f32::from_bits(u32_at(e, 8)?),
                        ];
                        ensure!(
                            position.iter().all(|x| x.is_finite()),
                            "nonfinite emitter position"
                        );
                        self.emitters.push(Emitter {
                            position,
                            radius: (packed & 65535) as f32,
                            name: name.clone(),
                        });
                    }
                }
            }
        }
        Ok(())
    }
}

/// One row of the HUD sound table: `Attrib::Gen::presentationcomponent` `MessageIds` /
/// `SpliceIndices` / `LastSpliceIndices` / `MixerOutputs` / `ChokeGroups` (presentationcomponent.h).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HudRow {
    /// CgsID of the HUD message (`CgsIDCompress`, see `hud::cgs_id`).
    pub message: u64,
    /// Inclusive splice range; playback cycles through it round-robin.
    pub first: u16,
    pub last: u16,
    pub mixer: u8,
    pub choke: u8,
}
/// `Attrib::ClassName::presentationcomponent` as stored in the vault's collection header.
const PRESENTATION_COMPONENT_CLASS: u64 = 0xb8ae_7988_d028_a974;
/// The HUD message table of `SOUND/BURNOUTGLOBALDATA.BIN`: the single presentationcomponent collection,
/// which `BurnoutGlobalData` exposes as `mHudMessages` (+0x500, read by `HUDEffect::Attach`).
pub fn hud_rows(global: &[u8]) -> Result<Vec<HudRow>> {
    let v = Vault::parse(global)?;
    let mut found = v
        .collections
        .iter()
        .filter(|c| c.1 == PRESENTATION_COMPONENT_CLASS);
    let &(_, _, at) = found.next().context("missing HUD message table")?;
    ensure!(found.next().is_none(), "ambiguous HUD message table");
    let count = u32_at(v.bin, at + 0x808)? as usize;
    ensure!(count <= 256, "invalid HUD mapping count {count}");
    (0..count)
        .map(|i| {
            Ok(HudRow {
                message: u64_at(v.bin, at + 0x8 + i * 8)?,
                first: u16::from_le_bytes(
                    v.bin
                        .get(at + 0x814 + i * 2..at + 0x816 + i * 2)
                        .context("HUD splice")?
                        .try_into()?,
                ),
                last: u16::from_le_bytes(
                    v.bin
                        .get(at + 0xA1C + i * 2..at + 0xA1E + i * 2)
                        .context("HUD splice end")?
                        .try_into()?,
                ),
                mixer: *v.bin.get(at + 0xC24 + i).context("HUD mixer")?,
                choke: *v.bin.get(at + 0xD2C + i).context("HUD choke")?,
            })
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn content_hash_is_case_insensitive_crc32() {
        assert_eq!(hash("Adam_Ant"), hash("ADAM_ANT"));
        assert_eq!(hash("123456789"), 0xcbf43926);
    }
    #[test]
    fn rejects_truncated_envelope_and_registry() {
        assert!(body(&[0; 16]).is_err());
        assert!(registry(&[0; 4]).is_err());
    }
    #[test]
    fn engine_ids_keep_nine_characters_and_underscores() {
        let mut packed = 0u64;
        for c in "WHITE_ENG   ".bytes() {
            let d = match c {
                b' ' => 0,
                b'_' => 39,
                b'A'..=b'Z' => c - b'A' + 13,
                _ => unreachable!(),
            };
            packed = packed * 40 + d as u64;
        }
        assert_eq!(cgs_id(packed), "WHITE_ENG");
        assert_eq!(hash(&cgs_id(packed)), 0x5b501b8d);
        assert_eq!(bp_ice::hash_key("346766"), 0x014598c4bd81a2fc);
    }
    #[test]
    fn region_cells_and_off_map_sentinel() {
        let m = RegionMap::parse(&[2, 0, 2, 0, 0, 1, 2, 3]).unwrap();
        assert_eq!(m.at([-4208., 0., -3846.]), 0);
        assert_eq!(m.at([1000., 0., 1000.]), 3);
        assert_eq!(m.at([9000., 0., 0.]), 255);
        assert!(RegionMap::parse(&[255, 255, 255, 255]).is_err());
    }
    #[test]
    fn loop_gain_graph_clamps_and_interpolates() {
        let g = Graph {
            points: vec![[1000., 0.], [2000., 1.], [3000., 0.]],
        };
        assert_eq!(g.value(0.), 0.);
        assert_eq!(g.value(1500.), 0.5);
        assert_eq!(g.value(3000.), 0.);
    }
}

/// Prepare every authored engine wave, including loop partials for vehicles
/// other than the initially selected car. Android cannot invoke the PC decoder.
pub fn prepare_engine_loops(root: &Path, decoder: &super::codec::Decoder) -> Result<usize> {
    let mut files = std::fs::read_dir(root.join("ENGINES"))?
        .filter_map(|entry| entry.ok().map(|e| e.path()))
        .filter(|p| {
            p.extension()
                .is_some_and(|e| e.eq_ignore_ascii_case("BUNDLE"))
        })
        .collect::<Vec<_>>();
    files.sort();
    let mut count = 0;
    for file in files {
        for resource in resources(&file, &[0xa020])? {
            decoder
                .decode(body(&resource.data)?, "snr", 0, None)
                .with_context(|| {
                    format!(
                        "prepare engine wave {:x} in {}",
                        resource.id,
                        file.display()
                    )
                })?;
            count += 1;
        }
    }
    Ok(count)
}
