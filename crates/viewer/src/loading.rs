//! Model loading on a worker thread. Reading bundles, decoding meshes and textures and building the textures' mip
//! chains happen off the frame; the main thread only creates the GPU resources of what has arrived (see
//! `Streamer::receive`), a bounded amount per frame, so streaming no longer stalls the frame it is asked for in.

use assets::Install;
use bp_world::{DecodedTexture, ModelLoader, PreparedModel};
use renderer::scene::TexelFormat;
use std::sync::{mpsc, Arc, OnceLock};

/// How the worker prepares textures for the GPU, set once the renderer knows what the device supports
/// (`Loader::set_policy`); until then textures go up as decoded RGBA8 with every level.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct TexturePolicy {
    /// Upload the stored DXT1/DXT5 blocks of the textures that have them (the device samples BC).
    pub blocks: bool,
    /// Leave out up to this many of the largest mip levels of textures whose side is over `KEEP_SIDE` (the texture
    /// quality setting: 0 high, 1 medium, 2 low). The lower levels are the stored or built mips, so nothing is resized.
    pub skip_levels: u32,
}

/// Textures this size or smaller always keep their top level (text, signs and small decals stay sharp).
const KEEP_SIDE: u32 = 256;

/// The levels of a `width` x `height` chain of `levels` that `skip_levels` drops, keeping block-compressed levels whole
/// blocks.
fn levels_to_skip(policy: TexturePolicy, width: u32, height: u32, levels: u32, blocks: bool) -> u32 {
    let mut k = 0;
    while k < policy.skip_levels && k + 1 < levels && (width >> k).max(height >> k) > KEEP_SIDE {
        let (w, h) = (width >> (k + 1), height >> (k + 1));
        if blocks && (w % 4 != 0 || h % 4 != 0) {
            break;
        }
        k += 1;
    }
    k
}

/// The upload-ready form of a decoded texture: its stored blocks when the policy allows and it has them (`livery`
/// textures are edited as RGBA8 first, so they never do), else RGBA8 with built mips; minus the skipped top levels.
fn prepare_texture(key: u64, t: DecodedTexture, livery: bool, policy: TexturePolicy) -> LoadedTexture {
    let (width, height) = (t.width, t.height);
    if let Some(b) = t.blocks.filter(|_| policy.blocks && !livery) {
        let k = levels_to_skip(policy, width, height, b.levels, true);
        let start: usize = (0..k).map(|i| b.format.level_size(width >> i, height >> i)).sum();
        let mut data = b.data;
        data.drain(..start);
        return LoadedTexture {
            key,
            width: width >> k,
            height: height >> k,
            format: match b.format {
                bp_texture::Format::Bc1 => TexelFormat::Bc1,
                _ => TexelFormat::Bc3,
            },
            bytes: data.len(),
            mips: data,
            levels: b.levels - k,
        };
    }
    let mut rgba = t.rgba;
    if livery {
        for px in rgba.chunks_exact_mut(4) {
            px[3] = if px[3] >= 250 { 255 } else { 0 };
        }
    }
    let (mut mips, levels) = renderer::scene::texture_mips(width, height, rgba);
    let k = levels_to_skip(policy, width, height, levels, false);
    let start: usize = (0..k).map(|i| (width >> i).max(1) as usize * (height >> i).max(1) as usize * 4).sum();
    mips.drain(..start);
    LoadedTexture {
        key,
        width: (width >> k).max(1),
        height: (height >> k).max(1),
        format: TexelFormat::Rgba8,
        bytes: mips.len(),
        mips,
        levels: levels - k,
    }
}

/// A model wanted at a LOD. `key` is the streamer's cache key (the model id with its state bits), `model` the id to
/// load.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request {
    pub key: u64,
    pub model: u64,
    pub file: u32,
    pub lod: usize,
}

/// A texture decoded for the first time, with its mip chain (level 0 first) ready to upload.
pub struct LoadedTexture {
    pub key: u64,
    pub width: u32,
    pub height: u32,
    pub format: TexelFormat,
    /// GPU bytes of all its levels (what the streamer accounts for).
    pub bytes: usize,
    pub mips: Vec<u8>,
    pub levels: u32,
}

/// The answer to a `Request`: the model (`None`: missing or undecodable) and the textures decoded for it that no
/// earlier answer carried.
pub struct Loaded {
    pub request: Request,
    pub prepared: Option<PreparedModel>,
    pub textures: Vec<LoadedTexture>,
}

enum Msg {
    Load(Request),
    /// Wanted right now (the main thread waits for it): goes before every queued Load.
    LoadNow(Request),
    /// The renderer dropped this texture: decode it again when a model needs it.
    Forget(u64),
}

pub struct Loader {
    tx: mpsc::Sender<Msg>,
    rx: mpsc::Receiver<Loaded>,
    policy: Arc<OnceLock<TexturePolicy>>,
}

impl Loader {
    /// Starts the worker. `livery` lists, for a model loaded from a file, the textures whose alpha is a livery
    /// template to clear (see `Streamer::get`); it runs on the worker.
    pub fn spawn(
        inst: &'static Install,
        hide_white: bool,
        livery: impl Fn(u32, &PreparedModel) -> Vec<u64> + Send + 'static,
    ) -> Self {
        let (tx, worker_rx) = mpsc::channel::<Msg>();
        let (worker_tx, rx) = mpsc::channel::<Loaded>();
        let policy = Arc::new(OnceLock::<TexturePolicy>::new());
        let worker_policy = policy.clone();
        std::thread::Builder::new()
            .name("model-loader".into())
            .spawn(move || {
                let mut loader = ModelLoader::new(inst);
                loader.hide_white = hide_white;
                let mut queue: std::collections::VecDeque<Request> =
                    std::collections::VecDeque::new();
                loop {
                    // take in everything sent so far, waiting only when there is nothing to do
                    let mut take =
                        |msg: Msg, queue: &mut std::collections::VecDeque<Request>| match msg {
                            Msg::Forget(key) => loader.forget_texture(key),
                            Msg::Load(r) => queue.push_back(r),
                            Msg::LoadNow(r) => queue.push_front(r),
                        };
                    if queue.is_empty() {
                        match worker_rx.recv() {
                            Ok(msg) => take(msg, &mut queue),
                            Err(_) => break,
                        }
                    }
                    while let Ok(msg) = worker_rx.try_recv() {
                        take(msg, &mut queue);
                    }
                    let Some(request) = queue.pop_front() else {
                        continue;
                    };
                    let policy = worker_policy.get().copied().unwrap_or_default();
                    loader.keep_blocks = policy.blocks;
                    let prepared = loader.load(request.model, request.file, request.lod);
                    let livery = prepared
                        .as_ref()
                        .map(|p| livery(request.file, p))
                        .unwrap_or_default();
                    let textures = loader
                        .take_new_textures()
                        .into_iter()
                        .map(|(key, t)| prepare_texture(key, t, livery.contains(&key), policy))
                        .collect();
                    if worker_tx
                        .send(Loaded {
                            request,
                            prepared,
                            textures,
                        })
                        .is_err()
                    {
                        break;
                    }
                }
            })
            .expect("start the model loader thread");
        Self { tx, rx, policy }
    }

    /// Fixes how textures are prepared from now on; only the first call counts (textures already resident stay as
    /// they are, so the policy must not change while running).
    pub fn set_policy(&self, policy: TexturePolicy) {
        let _ = self.policy.set(policy);
    }

    pub fn request(&self, r: Request) {
        let _ = self.tx.send(Msg::Load(r));
    }

    /// Asks for `r` ahead of everything queued.
    pub fn request_now(&self, r: Request) {
        let _ = self.tx.send(Msg::LoadNow(r));
    }

    pub fn forget_texture(&self, key: u64) {
        let _ = self.tx.send(Msg::Forget(key));
    }

    /// An answer, if one is waiting.
    pub fn try_receive(&self) -> Option<Loaded> {
        self.rx.try_recv().ok()
    }

    /// The next answer, waiting for it (`None` only if the worker is gone).
    pub fn receive(&self) -> Option<Loaded> {
        self.rx.recv().ok()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn policy(skip: u32) -> TexturePolicy {
        TexturePolicy { blocks: true, skip_levels: skip }
    }

    #[test]
    fn texture_quality_drops_top_levels_of_large_textures_only() {
        assert_eq!(levels_to_skip(policy(2), 1024, 1024, 11, true), 2);
        assert_eq!(levels_to_skip(policy(2), 512, 512, 10, false), 1, "stops once the side is 256");
        assert_eq!(levels_to_skip(policy(2), 256, 256, 9, false), 0);
        assert_eq!(levels_to_skip(policy(0), 2048, 2048, 12, true), 0);
        // a block-compressed level must stay whole 4x4 blocks: 1024x8 -> 512x4 is fine, 256x2 is not
        assert_eq!(levels_to_skip(policy(2), 1024, 8, 4, true), 1);
        // never the last level
        assert_eq!(levels_to_skip(policy(2), 1024, 1024, 1, false), 0);
    }

    #[test]
    fn stored_blocks_are_uploaded_minus_the_skipped_levels() {
        let level = |w: u32, h: u32| bp_texture::Format::Bc1.level_size(w, h);
        let total = level(512, 512) + level(256, 256) + level(128, 128);
        let t = DecodedTexture {
            width: 512,
            height: 512,
            rgba: vec![0; 512 * 512 * 4],
            blocks: Some(bp_world::StoredBlocks { format: bp_texture::Format::Bc1, data: (0..total).map(|i| i as u8).collect(), levels: 3 }),
        };
        let out = prepare_texture(1, t, false, policy(1));
        assert_eq!((out.width, out.height, out.levels, out.format), (256, 256, 2, TexelFormat::Bc1));
        assert_eq!(out.mips.len(), total - level(512, 512));
        assert_eq!(out.mips[0], (level(512, 512) % 256) as u8);
    }

    #[test]
    fn livery_textures_and_devices_without_bc_get_rgba() {
        let make = || DecodedTexture {
            width: 4,
            height: 4,
            rgba: vec![200; 64],
            blocks: Some(bp_world::StoredBlocks { format: bp_texture::Format::Bc3, data: vec![0; 16 * 3], levels: 3 }),
        };
        let livery = prepare_texture(1, make(), true, policy(0));
        assert_eq!(livery.format, TexelFormat::Rgba8);
        assert!(livery.mips[..64].chunks_exact(4).all(|p| p[3] == 0), "translucent livery texels cleared");
        let no_bc = prepare_texture(1, make(), false, TexturePolicy::default());
        assert_eq!((no_bc.format, no_bc.levels), (TexelFormat::Rgba8, 3));
    }
}
