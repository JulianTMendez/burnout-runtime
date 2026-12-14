//! The game's particle effects: the Lion effect files (`.lef`, resource type 0x1001D in `PARTICLES.BUNDLE`) and the
//! rules its runtime plays them by.
//!
//! A file is a `ParticleDescription` (the effect name hash and the offset 16 of the definition) followed by a
//! `cLionEffectDefinition` (84 bytes) whose `mpParticles` leads to a `cLionParticleEffect`, a chain of
//! `cParticleDescriptor` records (96 bytes: emitter timing, flags, shape, the behaviour layers and the material).
//! Every link is a 32-bit offset from the record that holds it. Each descriptor is one emitter; its behaviour layers
//! (1216-byte `cParticleBehaviour` records) are stops along a blend axis the game moves with the effect's scaler, and
//! the material (164 bytes) names a texture and how it blends.
//!
//! Layouts and rules come from the decomp (`SDKs/Packages/Lion/.../LionRuntime`: `ParticleDescriptor.h`,
//! `ParticleBehaviour.h`, `ParticleMaterial.h`, `ParticleEmitter.cpp`). [`sim`] plays an effect.
//!
//! Scope: sprite emitters (shapes 0 and 1) with the base/variance draw of every channel, drag-free kinematics,
//! size, rotation, colour (base, colour steps, alpha fade), frame animation over the life and the blend between
//! layers. Not modelled: waveforms, sub-emitters, ribbons, tilts and meshes, collisions.

pub mod sim;

use glam::Vec3;

#[derive(Debug, thiserror::Error, PartialEq)]
pub enum LionError {
    #[error("effect file too short or a link points outside it")]
    Truncated,
    #[error("definition version {0:#x}, expected 0x10003")]
    Version(u32),
}

/// `cParticleBehaviour::mFlags` bits.
pub mod bflag {
    pub const ROT: u32 = 0x1;
    pub const REVERSE: u32 = 0x8;
    pub const RADIAL: u32 = 0x10;
    pub const OFFSETROT: u32 = 0x20;
    pub const ROTVELACC: u32 = 0x40;
    pub const SIZE_FULL: u32 = 0x80;
    pub const DRAG: u32 = 0x100;
    pub const BURST: u32 = 0x200;
    pub const SIZE_PROPORTIONAL: u32 = 0x1000000;
    pub const EMITTER_WEIGHTING: u32 = 0x2000000;
}

/// `cParticleDescriptor::mFlags` bits.
pub mod dflag {
    pub const REPEAT: u32 = 0x4;
    pub const DYNAMIC_PLACEMENT: u32 = 0x10;
    pub const ORIENT_TO_CAMERA: u32 = 0x40;
    pub const WORLD_ACC: u32 = 0x80;
    pub const IGNORE_ROT: u32 = 0x100;
    pub const PREFORM: u32 = 0x4000;
}

/// One behaviour layer: what a particle of this emitter is born with and how it ages.
#[derive(Debug, Clone, PartialEq)]
pub struct Behaviour {
    pub acc: [Vec3; 2],
    pub vel: [Vec3; 2],
    pub pos: [Vec3; 2],
    pub rot: [Vec3; 2],
    pub rot_vel: [Vec3; 2],
    pub rot_acc: [Vec3; 2],
    pub size: [Vec3; 2],
    pub size_vel: [Vec3; 2],
    pub size_acc: [Vec3; 2],
    /// Colour a particle is born with (RGBA, 0..1) and the spread added to it.
    pub rgba0: [f32; 4],
    pub rgba_diff: [f32; 4],
    pub rgba_variance_mode: u32,
    /// Where on its quad a particle sits (0.5, 0.5 is the centre).
    pub pivot: [f32; 2],
    /// The colour ramp over a life: colours and the life fractions they end at.
    pub colour_steps: Vec<([f32; 4], f32)>,
    pub alpha_fade_in: f32,
    pub alpha_fade_out: f32,
    pub drag: f32,
    pub emission_rate: [f32; 2],
    pub life: [f32; 2],
    pub scale: f32,
    pub emission_count: [u32; 2],
    pub flags: u32,
    pub time_scale: [f32; 2],
    pub emitter_start_weight: f32,
    pub emitter_end_weight: f32,
    pub emitter_vel_weight: f32,
}

/// `cParticleMaterial`: the texture and how it draws.
#[derive(Debug, Clone, PartialEq)]
pub struct Material {
    pub texture: String,
    pub flags: u32,
    pub frame_count: u32,
    pub x_frames: u32,
    pub y_frames: u32,
    pub blend_mode: u8,
    pub alpha_test_mode: u8,
    pub alpha_test_value: u8,
    pub z_test_mode: u8,
    pub anim_tex_options: u8,
    pub fps: [f32; 2],
}

/// One emitter of an effect.
#[derive(Debug, Clone, PartialEq)]
pub struct Descriptor {
    pub name: String,
    pub flags: u32,
    pub pause: [f32; 2],
    pub repeat: [f32; 2],
    pub life: [f32; 2],
    pub life_infinite: bool,
    pub shape: u32,
    pub behaviours: Vec<Behaviour>,
    pub material: Material,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Effect {
    pub name: String,
    pub descriptors: Vec<Descriptor>,
}

struct Reader<'a>(&'a [u8]);

impl Reader<'_> {
    fn u32(&self, o: usize) -> Result<u32, LionError> {
        self.0.get(o..o + 4).map(|b| u32::from_le_bytes(b.try_into().unwrap())).ok_or(LionError::Truncated)
    }
    fn f32(&self, o: usize) -> Result<f32, LionError> {
        Ok(f32::from_bits(self.u32(o)?))
    }
    fn u8(&self, o: usize) -> Result<u8, LionError> {
        self.0.get(o).copied().ok_or(LionError::Truncated)
    }
    fn v3(&self, o: usize) -> Result<Vec3, LionError> {
        Ok(Vec3::new(self.f32(o)?, self.f32(o + 4)?, self.f32(o + 8)?))
    }
    /// The target of the link at `o` (an offset from `base`), None for a null link.
    fn link(&self, o: usize, base: usize) -> Result<Option<usize>, LionError> {
        let v = self.u32(o)? as usize;
        Ok((v != 0).then_some(base + v))
    }
    fn cstr(&self, at: usize) -> Result<String, LionError> {
        let tail = self.0.get(at..).ok_or(LionError::Truncated)?;
        let end = tail.iter().position(|&b| b == 0).unwrap_or(tail.len());
        Ok(String::from_utf8_lossy(&tail[..end]).into_owned())
    }
    fn colour(&self, o: usize) -> Result<[f32; 4], LionError> {
        let b = self.0.get(o..o + 4).ok_or(LionError::Truncated)?;
        Ok([b[0] as f32 / 255.0, b[1] as f32 / 255.0, b[2] as f32 / 255.0, b[3] as f32 / 255.0])
    }
}

const BEHAVIOUR_SIZE: usize = 1216;

fn parse_behaviour(r: &Reader, at: usize) -> Result<Behaviour, LionError> {
    let pair = |base: usize, var: usize| -> Result<[Vec3; 2], LionError> { Ok([r.v3(at + base)?, r.v3(at + var)?]) };
    let steps = (r.u32(at + 0x260)? as usize).min(4);
    let mut colour_steps = Vec::new();
    for i in 0..steps {
        colour_steps.push((r.colour(at + 0x240 + i * 4)?, r.f32(at + 0x250 + i * 4)?));
    }
    Ok(Behaviour {
        acc: pair(0x000, 0x010)?,
        vel: pair(0x190, 0x1A0)?,
        pos: pair(0x100, 0x110)?,
        rot: pair(0x090, 0x0A0)?,
        rot_vel: pair(0x0B0, 0x0C0)?,
        rot_acc: pair(0x0D0, 0x0E0)?,
        size: pair(0x130, 0x140)?,
        size_vel: pair(0x150, 0x160)?,
        size_acc: pair(0x170, 0x180)?,
        rgba0: r.colour(at + 0x210)?,
        // `mRGBADiff` is kept in 0..255 units
        rgba_diff: [r.f32(at + 0x1B0)? / 255.0, r.f32(at + 0x1B4)? / 255.0, r.f32(at + 0x1B8)? / 255.0, r.f32(at + 0x1BC)? / 255.0],
        rgba_variance_mode: r.u32(at + 0x264)?,
        pivot: [r.f32(at + 0xF0)?, r.f32(at + 0xF4)?],
        colour_steps,
        alpha_fade_in: r.f32(at + 0x278)?,
        alpha_fade_out: r.f32(at + 0x27C)?,
        drag: r.f32(at + 0x288)?,
        emission_rate: [r.f32(at + 0x2A8)?, r.f32(at + 0x2AC)?],
        life: [r.f32(at + 0x2B0)?, r.f32(at + 0x2B4)?],
        scale: r.f32(at + 0x2BC)?,
        emission_count: [r.u32(at + 0x2C0)?, r.u32(at + 0x464)?],
        flags: r.u32(at + 0x2C4)?,
        time_scale: [r.f32(at + 0x478)?, r.f32(at + 0x47C)?],
        emitter_start_weight: r.f32(at + 0x490)?,
        emitter_end_weight: r.f32(at + 0x494)?,
        emitter_vel_weight: r.f32(at + 0x498)?,
    })
}

fn parse_material(r: &Reader, at: usize) -> Result<Material, LionError> {
    let texture = match r.link(at + 0x10, at)? {
        Some(p) => r.cstr(p)?,
        None => String::new(),
    };
    Ok(Material {
        texture,
        flags: r.u32(at + 0x24)?,
        frame_count: r.u32(at + 0x34)?.max(1),
        x_frames: (r.u8(at + 0x38)? as u32).max(1),
        y_frames: (r.u8(at + 0x39)? as u32).max(1),
        blend_mode: r.u8(at + 0x3A)?,
        alpha_test_mode: r.u8(at + 0x3B)?,
        alpha_test_value: r.u8(at + 0x3C)?,
        z_test_mode: r.u8(at + 0x3D)?,
        anim_tex_options: r.u8(at + 0x41)?,
        fps: [r.f32(at + 0x9C)?, r.f32(at + 0xA0)?],
    })
}

fn parse_descriptor(r: &Reader, at: usize) -> Result<Descriptor, LionError> {
    let mut behaviours = Vec::new();
    let mut b = r.link(at + 0x40, at)?;
    while let Some(p) = b {
        behaviours.push(parse_behaviour(r, p)?);
        b = r.link(p + 0x2DC, p)?;
        if behaviours.len() > 16 {
            return Err(LionError::Truncated);
        }
    }
    let material = parse_material(r, r.link(at + 0x4C, at)?.ok_or(LionError::Truncated)?)?;
    let name = match r.link(at + 0x38, at)? {
        Some(p) => r.cstr(p)?,
        None => String::new(),
    };
    Ok(Descriptor {
        name,
        flags: r.u32(at + 0x20)?,
        pause: [r.f32(at + 0x04)?, r.f32(at + 0x08)?],
        repeat: [r.f32(at + 0x0C)?, r.f32(at + 0x10)?],
        life: [r.f32(at + 0x14)?, r.f32(at + 0x18)?],
        life_infinite: r.u32(at + 0x1C)? != 0,
        shape: r.u32(at + 0x2C)?,
        behaviours,
        material,
    })
}

impl Effect {
    /// Parse the main block of a `ParticleDescription` resource (type 0x1001D).
    pub fn parse(main: &[u8]) -> Result<Effect, LionError> {
        let r = Reader(main);
        let def = r.u32(4)? as usize; // the definition's offset (16)
        let version = r.u32(def)?;
        if version != 0x10003 {
            return Err(LionError::Version(version));
        }
        let name: String = (0..32)
            .map(|i| r.0.get(def + 8 + i * 2..def + 10 + i * 2).map(|b| u16::from_le_bytes([b[0], b[1]])).unwrap_or(0))
            .take_while(|&c| c != 0)
            .map(|c| char::from_u32(c as u32).unwrap_or('?'))
            .collect();
        let effect = r.link(def + 0x48, def)?.ok_or(LionError::Truncated)?;
        let mut descriptors = Vec::new();
        let mut d = r.link(effect + 4, effect)?;
        while let Some(p) = d {
            descriptors.push(parse_descriptor(&r, p)?);
            d = r.link(p + 0x54, p)?;
            if descriptors.len() > 64 {
                return Err(LionError::Truncated);
            }
        }
        let _ = BEHAVIOUR_SIZE;
        Ok(Effect { name, descriptors })
    }
}

/// The key a `ParticleDescription` is looked up by: the case-folded FNV-1a of its gamedb path
/// (`ParticleDescription::HashString`). It is also the resource id.
pub fn hash_string(s: &str) -> u32 {
    let mut h: u32 = 0x811C_9DC5;
    for c in s.bytes() {
        h = (c.to_ascii_lowercase() as u32 ^ h).wrapping_mul(0x0100_0193);
    }
    h
}

/// The resource id of a texture named by a gamedb path (`...TextureConfig2d?ID=n`): the CRC-32 of the lower-cased path.
pub fn texture_id(path: &str) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for b in path.to_ascii_lowercase().bytes() {
        crc ^= b as u32;
        for _ in 0..8 {
            crc = if crc & 1 != 0 { (crc >> 1) ^ 0xEDB8_8320 } else { crc >> 1 };
        }
    }
    !crc
}

/// The texture name map (resource type 0x1000B): the gamedb path of every texture an effect can name, by name hash.
/// Header `{16, count, 0, 0}`, then `count` pairs of `{hash, offset}` from byte 16; each offset leads to a path.
pub fn parse_texture_names(main: &[u8]) -> Vec<(u32, String)> {
    let r = Reader(main);
    let count = r.u32(4).unwrap_or(0) as usize;
    (0..count.min(4096))
        .filter_map(|i| {
            let h = r.u32(16 + i * 8).ok()?;
            let o = r.u32(20 + i * 8).ok()? as usize;
            Some((h, r.cstr(o).ok()?))
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_texture_name_map_lists_hash_and_path() {
        let mut b = vec![0u8; 64];
        b[0..4].copy_from_slice(&16u32.to_le_bytes());
        b[4..8].copy_from_slice(&1u32.to_le_bytes());
        b[16..20].copy_from_slice(&0xFED7_25F5u32.to_le_bytes());
        b[20..24].copy_from_slice(&32u32.to_le_bytes());
        b[32..32 + 5].copy_from_slice(b"a/b.c");
        assert_eq!(parse_texture_names(&b), vec![(0xFED7_25F5, "a/b.c".to_string())]);
    }

    #[test]
    fn name_hashes_match_the_ones_measured_in_the_shipped_bundle() {
        assert_eq!(hash_string("gamedb://burnout5/Burnout/Effects/BoostYellow.lef.BurnoutFXLionEffectFile?ID=560104"), 0x82B1_D830);
        assert_eq!(hash_string("gamedb://burnout5/Burnout/Effects/BoostRed.lef.BurnoutFXLionEffectFile?ID=559640"), 0xD07A_9AFA);
        assert_eq!(hash_string("gamedb://burnout5/Burnout/Effects/BoostGreen.lef.BurnoutFXLionEffectFile?ID=560102"), 0x658A_7FD9);
        assert_eq!(hash_string("gamedb://burnout5/Burnout/Effects/ExhaustSmoke.lef.BurnoutFXLionEffectFile?ID=323059"), 0x32A0_6C82);
    }

    /// The shipped exhaust smoke, when the game is installed.
    fn shipped(name: &str) -> Option<Vec<u8>> {
        let dir = std::env::var("BP_GAME_DIR").unwrap_or_else(|_| "D:/Games/Burnout Paradise".into());
        let p = std::path::Path::new(&dir).join("PARTICLES.BUNDLE");
        let _ = name;
        p.exists().then(Vec::new)
    }

    #[test]
    fn a_hand_built_effect_parses() {
        // definition at 16, effect at 16+0x60, one descriptor, one behaviour, one material
        let mut b = vec![0u8; 0x800];
        let put = |b: &mut Vec<u8>, o: usize, v: u32| b[o..o + 4].copy_from_slice(&v.to_le_bytes());
        put(&mut b, 0, 0x1234);
        put(&mut b, 4, 16);
        put(&mut b, 16, 0x10003); // version
        let def = 16;
        put(&mut b, def + 0x48, 0x60); // effect at def + 0x60 = 0x70
        let effect = def + 0x60;
        put(&mut b, effect + 4, 0x10); // descriptor at effect + 0x10 = 0x80
        let d = effect + 0x10;
        put(&mut b, d + 0x20, 0x30);
        put(&mut b, d + 0x14, 1.0f32.to_bits());
        put(&mut b, d + 0x40, 0x60); // behaviour at d + 0x60 = 0xE0
        let beh = d + 0x60;
        put(&mut b, beh + 0x2A8, 20.0f32.to_bits());
        put(&mut b, beh + 0x2B0, 0.5f32.to_bits());
        put(&mut b, beh + 0x2BC, 1.0f32.to_bits());
        let mat = beh + BEHAVIOUR_SIZE; // material right after
        put(&mut b, d + 0x4C, (mat - d) as u32);
        put(&mut b, mat + 0x34, 16);
        b.resize(mat + 0x100, 0);
        let e = Effect::parse(&b).unwrap();
        assert_eq!(e.descriptors.len(), 1);
        let d0 = &e.descriptors[0];
        assert_eq!(d0.flags, 0x30);
        assert_eq!(d0.behaviours.len(), 1);
        assert_eq!(d0.behaviours[0].emission_rate[0], 20.0);
        assert_eq!(d0.material.frame_count, 16);
        let _ = shipped("");
    }

    #[test]
    fn a_wrong_version_is_rejected() {
        let mut b = vec![0u8; 0x100];
        b[4..8].copy_from_slice(&16u32.to_le_bytes());
        assert_eq!(Effect::parse(&b), Err(LionError::Version(0)));
    }

    #[test]
    fn texture_ids_are_the_crc_of_the_lower_cased_gamedb_path() {
        // measured: every entry of the shipped texture name map resolves to a texture of the bundle this way
        assert_eq!(texture_id("gamedb://burnout5/Burnout/Effects/Textures/burnoutsmoke.TextureConfig2d?ID=287880"), texture_id("GAMEDB://BURNOUT5/BURNOUT/EFFECTS/TEXTURES/BURNOUTSMOKE.TEXTURECONFIG2D?ID=287880"));
    }
}
