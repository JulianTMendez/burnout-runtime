//! Vehicle coronas ported from ActiveRaceCar::{SetIndicatorState,UpdateIndicators},
//! SubmitCoronasForRaceCar and BrnCoronaManager::AddCorona. The retail atlas supplies
//! the lamp colours; no guessed lamp geometry or procedural glow texture is used.
use anyhow::Result;
use assets::Install;
use bp_deform::solve::DeformState;
use glam::{Mat4, Vec3};
use renderer::scene::{MeshData, MeshMaterial, TextureData, Vertex};

const ATLAS_PATH: &str =
    "gamedb://burnout5/Playground/GlobalTextures/corona_atlas.TextureConfig2d?ID=297312";
pub const ATLAS_KEY: u64 = (1 << 42) | 297312;

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, clap::ValueEnum)]
pub enum Indicator {
    #[default]
    Off,
    Left,
    Right,
    /// Both sides flash together (race guidance: you are driving the wrong way).
    Hazard,
}

#[derive(Debug, Default, Clone)]
pub struct State {
    pub indicator: Indicator,
    time: f32,
    pub braking: bool,
    pub reversing: bool,
}
impl State {
    pub fn set_indicator(&mut self, side: Indicator) {
        if side != self.indicator || side == Indicator::Off {
            self.time = 0.0;
        }
        self.indicator = side;
    }
    pub fn toggle(&mut self, side: Indicator) {
        self.set_indicator(if self.indicator == side {
            Indicator::Off
        } else {
            side
        });
    }
    pub fn update(&mut self, dt: f32, brake: f32, gear: usize) {
        // X360 UpdateIndicators resets rather than retaining overshoot, and uses strict >0.5.
        if self.indicator != Indicator::Off {
            self.time += dt;
            if self.time > 0.5 {
                self.time = 0.0;
            }
        }
        self.reversing = gear == 0;
        self.braking = brake > 0.0 && !self.reversing;
    }
    fn page(&self, tag: i32) -> Option<(usize, bool)> {
        match tag {
            1 | 2 => Some((0, true)),
            3 | 4 => Some((1, false)),
            7 | 9
                if matches!(self.indicator, Indicator::Left | Indicator::Hazard)
                    && self.time < 0.25 =>
            {
                Some((10, tag == 7))
            }
            8 | 10
                if matches!(self.indicator, Indicator::Right | Indicator::Hazard)
                    && self.time < 0.25 =>
            {
                Some((10, tag == 8))
            }
            11..=13 | 31 if self.braking => Some((7, false)),
            14 | 15 if self.reversing => Some((2, false)),
            _ => None,
        }
    }
}

pub struct Lights {
    pub state: State,
    pub texture: TextureData,
    pub mesh: Option<usize>,
}
impl Lights {
    pub fn load(inst: &Install) -> Result<Self> {
        let resource = inst.load(bp_lion::texture_id(ATLAS_PATH) as u64, None)?;
        let h = bp_texture::TextureHeader::parse(&resource.main)?;
        let rgba = h.decode_mip0(&resource.gfx)?;
        tracing::info!(
            "vehicle lights: retail corona atlas {}x{}",
            h.width,
            h.height
        );
        Ok(Self {
            state: State::default(),
            texture: TextureData {
                width: h.width,
                height: h.height,
                rgba,
            },
            mesh: None,
        })
    }
    pub fn mesh_data(&self, count: usize) -> MeshData {
        let mut indices = Vec::with_capacity(count * 6);
        for i in 0..count as u32 {
            let b = i * 4;
            indices.extend([b, b + 1, b + 2, b, b + 2, b + 3]);
        }
        MeshData {
            vertices: vec![blank(); count * 4],
            indices,
            slots: [Some(ATLAS_KEY), None, None, None],
            cutout: false,
            blend: true,
            detail: false,
            tint: false,
            material: MeshMaterial {
                additive: true,
                fx: true,
                receives_shadow: false,
                ..Default::default()
            },
            technique: None,
            material_values: Vec::new(),
            gpu_damage: false,
            tech_textures: [None; renderer::scene::TECH_TEXTURES],
        }
    }
    pub fn vertices(
        &self,
        def: &DeformState,
        body: Mat4,
        frame: &bp_deform::parts::CarFrame,
        eye: Vec3,
        right: Vec3,
        up: Vec3,
        previous_skin: Option<&[Vec3]>,
        alpha: f32,
    ) -> Vec<Vertex> {
        let skin = def.skin_offsets();
        // Console locator submission: inverse(spec.car_to_handling) followed by the body pose.
        let locator_to_world = body * affine(def.spec.car_to_handling).inverse();
        let mut out = Vec::with_capacity(def.spec.light_locators.len() * 4);
        for l in &def.spec.light_locators {
            let part = usize::try_from(l.ik_part)
                .ok()
                .filter(|&i| i < def.spec.parts.len());
            if part.is_some_and(|i| def.part_state(i) == bp_deform::parts::PartState::Detached) {
                out.extend([blank(); 4]);
                continue;
            }
            let Some((page, front)) = self.state.page(l.tag_type) else {
                out.extend([blank(); 4]);
                continue;
            };
            let offset = skin.get(l.skin_point as usize).map_or(Vec3::ZERO, |s| {
                let now = Vec3::from(*s);
                previous_skin
                    .and_then(|p| p.get(l.skin_point as usize))
                    .map_or(now, |p| p.lerp(now, alpha))
            });
            let mut position =
                locator_to_world.transform_point3(Vec3::from_slice(&l.matrix[3][..3]) + offset);
            if let Some(i) =
                part.filter(|&i| def.part_state(i) == bp_deform::parts::PartState::Hinged)
            {
                if let Some(hinged) = def.part_world_matrix_at(i, frame, alpha) {
                    let rest = body * affine(def.spec.parts[i].graphics_transform);
                    position = hinged.transform_point3(rest.inverse().transform_point3(position));
                }
            }
            let direction = body.z_axis.truncate() * if front { 1.0 } else { -1.0 };
            let delta = position - eye;
            if delta.dot(direction) >= 0.0 {
                out.extend([blank(); 4]);
                continue;
            }
            let distance_sq = delta.length_squared();
            let opacity =
                (1.0 - (distance_sq - 48400.0).max(0.0) / (62500.0 - 48400.0)).clamp(0.0, 1.0);
            let min_scale = if page == 0 { 0.3 } else { 0.75 };
            let scale = size_curve(distance_sq, min_scale);
            let size = match page {
                0 => 0.525,
                10 => 0.15,
                2 => 0.125,
                _ => 0.3,
            } * scale;
            // Retail vertex shader pulls toward the eye by mfBiasDistance (0.5 metres).
            let centre = position - delta.normalize_or_zero() * 0.5;
            let uv = atlas_uv(page);
            let corners = [
                centre - right * size + up * size,
                centre + right * size + up * size,
                centre + right * size - up * size,
                centre - right * size - up * size,
            ];
            for (pos, uv) in corners.into_iter().zip(uv) {
                let mut v = blank();
                v.pos = pos.to_array();
                v.uv = uv;
                v.color = [255, 255, 255, (opacity * 255.0) as u8];
                out.push(v);
            }
        }
        out
    }
}
fn blank() -> Vertex {
    Vertex {
        pos: [0.0; 3],
        nrm: [0.0, 1.0, 0.0],
        uv: [0.0; 2],
        color: [0; 4],
        uv1: [0.0; 2],
        tan: [0.0; 3],
        bone: [0; 4],
        bone_w: [0; 4],
    }
}
fn affine(m: bp_deform::Affine) -> Mat4 {
    Mat4::from_cols(
        Vec3::from_slice(&m[0][..3]).extend(0.0),
        Vec3::from_slice(&m[1][..3]).extend(0.0),
        Vec3::from_slice(&m[2][..3]).extend(0.0),
        Vec3::from_slice(&m[3][..3]).extend(1.0),
    )
}
fn atlas_uv(page: usize) -> [[f32; 2]; 4] {
    let (u, v, step) = if page < 8 {
        ((page % 3) as f32 / 3.0, (page / 3) as f32 / 3.0, 1.0 / 3.0)
    } else {
        (
            2.0 / 3.0 + ((page - 8) % 2) as f32 / 6.0,
            2.0 / 3.0 + ((page - 8) / 2) as f32 / 6.0,
            1.0 / 6.0,
        )
    };
    [[u, v], [u + step, v], [u + step, v + step], [u, v + step]]
}
// BrnEffects::Curves::SmoothStep is piecewise LINEAR about the middle threshold.
fn size_curve(d: f32, min: f32) -> f32 {
    let t = if d <= 1400.0 {
        0.5 * ((d - 400.0) / 1000.0).clamp(0.0, 1.0)
    } else {
        0.5 + 0.5 * ((d - 1400.0) / 21100.0).clamp(0.0, 1.0)
    };
    min + t * (2.25 - min)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn blink_boundaries_and_side_switch_match_console() {
        let mut s = State::default();
        s.set_indicator(Indicator::Left);
        assert!(s.page(7).is_some());
        assert!(s.page(8).is_none());
        s.update(0.25, 0.0, 1);
        assert!(s.page(7).is_none());
        s.set_indicator(Indicator::Left);
        assert!(s.page(7).is_none()); // no repeat restart
        s.update(0.25, 0.0, 1);
        assert!(s.page(7).is_none()); // exactly .5 stays dark
        s.update(0.001, 0.0, 1);
        assert!(s.page(7).is_some());
        s.set_indicator(Indicator::Right);
        assert!(s.page(8).is_some());
        assert!(s.page(9).is_none());
        s.toggle(Indicator::Right);
        assert_eq!(s.indicator, Indicator::Off);
    }
    #[test]
    fn hazards_flash_both_sides_in_phase() {
        let mut s = State::default();
        s.set_indicator(Indicator::Hazard);
        assert!(
            s.page(7).is_some()
                && s.page(8).is_some()
                && s.page(9).is_some()
                && s.page(10).is_some()
        );
        s.update(0.3, 0.0, 1);
        assert!(s.page(7).is_none() && s.page(8).is_none());
        s.update(0.25, 0.0, 1);
        assert!(s.page(7).is_some() && s.page(8).is_some());
    }
    #[test]
    fn brake_reverse_and_running_lamps_are_independent() {
        let mut s = State::default();
        s.update(0.0, 0.01, 1);
        for tag in [11, 12, 13, 31] {
            assert_eq!(s.page(tag), Some((7, false)));
        }
        assert_eq!(s.page(3), Some((1, false)));
        assert_eq!(s.page(1), Some((0, true)));
        s.update(0.0, 1.0, 0);
        assert!(s.page(11).is_none());
        assert_eq!(s.page(14), Some((2, false)));
        s.update(0.0, 0.0, 1);
        assert!(s.page(11).is_none());
        assert!(s.page(14).is_none());
    }
    #[test]
    fn retail_uv_pages_and_distance_curve() {
        assert_eq!(atlas_uv(7)[0], [1.0 / 3.0, 2.0 / 3.0]);
        assert_eq!(atlas_uv(10)[0], [2.0 / 3.0, 2.0 / 3.0 + 1.0 / 6.0]);
        assert_eq!(size_curve(0.0, 0.75), 0.75);
        assert_eq!(size_curve(1400.0, 0.75), 1.5);
        assert_eq!(size_curve(62500.0, 0.75), 2.25);
    }
    #[test]
    fn installed_atlas_is_decodable() {
        let root = std::path::Path::new("D:/Games/Burnout Paradise");
        if !root.exists() {
            return;
        }
        let inst = Install::open(root).unwrap();
        let lights = Lights::load(&inst).unwrap();
        assert_eq!(
            lights.texture.rgba.len(),
            (lights.texture.width * lights.texture.height * 4) as usize
        );
        assert!(lights
            .texture
            .rgba
            .chunks_exact(4)
            .any(|c| c[0] > c[1] && c[0] > c[2]));
    }
}
