//! Loads a time-of-day environment (`ENVIRONMENTSETTINGS/*.BUNDLE`): a timeline resource (0x10013)
//! that names its keyframes (0x10012) through imports, plus the second of day each applies at.

use anyhow::{bail, Context, Result};
use bundle::Bundle;
use renderer::lighting::{Keyframe, Timeline};
use std::path::Path;

const TYPE_KEYFRAME: u32 = 0x10012;
const TYPE_TIMELINE: u32 = 0x10013;
const TYPE_COLOUR_CUBE: u32 = 0x2B;

fn u32_at(b: &[u8], at: usize) -> Result<u32> {
    let s = b
        .get(at..at + 4)
        .context("timeline resource is truncated")?;
    Ok(u32::from_le_bytes(s.try_into().unwrap()))
}

/// Reads `name` (with or without `.BUNDLE`) from the install's `ENVIRONMENTSETTINGS` folder.
pub fn load(root: &Path, name: &str) -> Result<Timeline> {
    let file = if name.to_ascii_uppercase().ends_with(".BUNDLE") {
        name.to_string()
    } else {
        format!("{name}.BUNDLE")
    };
    let path = root.join("ENVIRONMENTSETTINGS").join(file);
    let data = std::fs::read(&path).with_context(|| format!("read {}", path.display()))?;
    let b = Bundle::parse(&data).map_err(|e| anyhow::anyhow!("{}: {e}", path.display()))?;

    let timeline = b
        .entries
        .iter()
        .find(|e| e.type_id == TYPE_TIMELINE)
        .context("no environment timeline (0x10013) in the bundle")?;
    let main = b.block(timeline, 0).map_err(|e| anyhow::anyhow!("{e}"))?;
    // header: +0x10 keyframe count, +0x14 offset of the time array, +0x18 offset of the keyframe
    // pointer slots (one import per slot)
    let count = u32_at(&main, 0x10)? as usize;
    let times_at = u32_at(&main, 0x14)? as usize;
    let slots_at = u32_at(&main, 0x18)?;
    if count == 0 || count > 256 {
        bail!("implausible keyframe count {count}");
    }
    let imports = b.imports(timeline).map_err(|e| anyhow::anyhow!("{e}"))?;

    let mut times = Vec::with_capacity(count);
    let mut frames = Vec::with_capacity(count);
    for k in 0..count {
        times.push(f32::from_bits(u32_at(&main, times_at + 4 * k)?));
        let slot = slots_at + 4 * k as u32;
        let id = imports
            .iter()
            .find(|i| i.offset == slot)
            .with_context(|| format!("keyframe {k} has no import"))?
            .id;
        let entry = b
            .entries
            .iter()
            .find(|e| e.id == id && e.type_id == TYPE_KEYFRAME)
            .with_context(|| format!("keyframe {id:#x} missing"))?;
        let bytes = b.block(entry, 0).map_err(|e| anyhow::anyhow!("{e}"))?;
        frames.push(
            Keyframe::parse(&bytes)
                .with_context(|| format!("keyframe {id:#x} is not a version-8 record"))?,
        );
    }
    Timeline::new(times, frames).context("empty timeline")
}

/// The environment's colour-grading cube (`ENVIRONMENTSETTINGS/COLOURCUBES/<name>.BUNDLE`, one resource of
/// type 0x2B): a 16-byte header whose first word is the edge length N, then N^3 RGB cells, red fastest.
pub fn load_colour_cube(root: &Path, name: &str) -> Option<(u32, Vec<u8>)> {
    let file = if name.to_ascii_uppercase().ends_with(".BUNDLE") {
        name.to_string()
    } else {
        format!("{name}.BUNDLE")
    };
    let data = std::fs::read(
        root.join("ENVIRONMENTSETTINGS")
            .join("COLOURCUBES")
            .join(file),
    )
    .ok()?;
    let b = Bundle::parse(&data).ok()?;
    let e = b.entries.iter().find(|e| e.type_id == TYPE_COLOUR_CUBE)?;
    let block = b.block(e, 0).ok()?;
    let n = u32_at(&block, 0).ok()?;
    let cells = (n as usize).checked_pow(3)?;
    (n > 0 && n <= 64 && block.len() >= 16 + cells * 3)
        .then(|| (n, block[16..16 + cells * 3].to_vec()))
}

/// A texture from the install by resource id, decoded to RGBA8 (mip 0).
fn load_texture(inst: &assets::Install, id: u64) -> Option<renderer::scene::TextureData> {
    let t = inst.load(id, None).ok()?;
    let h = bp_texture::TextureHeader::parse(&t.main).ok()?;
    let rgba = h.decode_mip0(&t.gfx).ok()?;
    Some(renderer::scene::TextureData {
        width: h.width,
        height: h.height,
        rgba,
    })
}

/// The sky dome's two cloud textures from the global texture dictionary: the density map and the four-quadrant
/// lighting map (`renderer::sky::CLOUD_DENSITY_ID` / `CLOUD_LIGHTING_ID`).
pub fn load_cloud_textures(
    inst: &assets::Install,
) -> Option<(renderer::scene::TextureData, renderer::scene::TextureData)> {
    Some((
        load_texture(inst, renderer::sky::CLOUD_DENSITY_ID)?,
        load_texture(inst, renderer::sky::CLOUD_LIGHTING_ID)?,
    ))
}

/// "13:00", "13:30:15" or plain seconds of day.
pub fn parse_time_of_day(s: &str) -> Option<f32> {
    if s.contains(':') {
        let mut p = s.split(':').map(|t| t.trim().parse::<f32>().ok());
        let h = p.next()??;
        let m = p.next().unwrap_or(Some(0.0))?;
        let sec = p.next().unwrap_or(Some(0.0))?;
        Some(h * 3600.0 + m * 60.0 + sec)
    } else {
        s.trim().parse().ok()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn time_of_day_formats() {
        assert_eq!(parse_time_of_day("13:00"), Some(46800.0));
        assert_eq!(parse_time_of_day("06:30:30"), Some(23430.0));
        assert_eq!(parse_time_of_day("46800"), Some(46800.0));
        assert_eq!(parse_time_of_day("abc"), None);
    }

    #[test]
    fn retail_colour_cube_loads() {
        let root = Path::new("D:/Games/Burnout Paradise");
        if !root.join("ENVIRONMENTSETTINGS").exists() {
            return;
        }
        let (n, rgb) = load_colour_cube(root, "000_DLC24HR_SUN_A").unwrap();
        assert_eq!((n, rgb.len()), (32, 3 * 32 * 32 * 32));
        // cell (31, 0, 0) is pure red: the cube is near-identity and red runs fastest
        assert_eq!(&rgb[3 * 31..3 * 31 + 3], &[255, 0, 0]);
    }

    /// Against the retail install, when present: the two cloud textures resolve in the global texture dictionary.
    #[test]
    fn retail_cloud_textures_load() {
        let root = Path::new("D:/Games/Burnout Paradise");
        let Ok(inst) = assets::Install::open(root) else {
            return;
        };
        let (density, lighting) = load_cloud_textures(&inst).unwrap();
        assert_eq!((density.width, density.height), (512, 512));
        assert_eq!((lighting.width, lighting.height), (128, 128));
        assert_eq!(density.rgba.len(), 512 * 512 * 4);
    }

    /// Against the retail install, when present: the sunny DLC timeline has 17 keyframes from 00:00 to 22:00.
    #[test]
    fn retail_timeline_loads() {
        let root = Path::new("D:/Games/Burnout Paradise");
        if !root.join("ENVIRONMENTSETTINGS").exists() {
            return;
        }
        let t = load(root, "000_DLC24HR_SUN_A").unwrap();
        assert_eq!(t.frames.len(), 17);
        assert_eq!(t.times[0], 0.0);
        assert_eq!(*t.times.last().unwrap(), 79200.0);
        let noon = t.at(46800.0);
        assert!(noon.lighting.key_light[0] > 0.5);
        // layer 0 of the sunny noon keyframe: pale lit side, warm shadowed side, half opaque, drifting along +x
        assert!(
            (noon.clouds.lite[0][0] - 0.75282).abs() < 1e-4
                && (noon.clouds.dark[0][1] - 0.98524).abs() < 1e-4
        );
        assert_eq!(
            (
                noon.clouds.opacity[0],
                noon.clouds.speed[0],
                noon.clouds.scale[0],
                noon.clouds.direction_angle
            ),
            (0.5, 3.0, 1.0, 0.0)
        );
    }
}
