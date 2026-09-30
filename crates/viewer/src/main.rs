//! bp-viewer: orbit-camera viewer for a vehicle from the user's install.
//!
//! Keys: G grey, N normals, 1-4 show that texture slot (magenta = mesh has no
//! texture in the slot), [ / ] previous / next LOD. Left-drag orbits, wheel zooms.
//! `--screenshot out.png` renders one frame offscreen and exits.

use anyhow::{bail, Context, Result};
use assets::Install;
use bp_material::{texture_of_state, Material};
use bp_model::{Model, Renderable, VertexDescriptor};
use bp_texture::TextureHeader;
use clap::Parser;
use glam::{Mat4, Vec3};
use platform::install;
use renderer::scene::{MeshData, Mode, Scene, TextureData, Vertex, SLOTS};
use renderer::Renderer;
use std::{collections::HashMap, path::PathBuf, sync::Arc};
use winit::{
    application::ApplicationHandler,
    dpi::PhysicalPosition,
    event::{ElementState, MouseButton, MouseScrollDelta, WindowEvent},
    event_loop::{ActiveEventLoop, ControlFlow, EventLoop},
    keyboard::{Key, NamedKey},
    window::{Window, WindowId},
};

const TYPE_MODEL: u32 = 0x2a;
const TYPE_SPEC: u32 = 0x10006;
const TYPE_VDESC: u32 = 0x0a;

#[derive(Parser)]
struct Cli {
    /// Game install directory (default: auto-detect)
    #[arg(long)]
    game_dir: Option<PathBuf>,
    /// Vehicle graphics file under VEHICLES/, e.g. VEH_CARBB1GT_GR.BIN
    #[arg(long, default_value = "VEH_CARBB1GT_GR.BIN")]
    vehicle: String,
    #[arg(long, default_value_t = 0)]
    lod: usize,
    /// Render one frame offscreen to this PNG and exit
    #[arg(long)]
    screenshot: Option<PathBuf>,
    /// With --screenshot: grey | normals | 1..4
    #[arg(long, default_value = "grey")]
    mode: String,
    #[arg(long, default_value_t = 35.0)]
    yaw: f32,
    #[arg(long, default_value_t = 15.0)]
    pitch: f32,
}

struct Built {
    meshes: Vec<MeshData>,
    textures: HashMap<u64, TextureData>,
    center: Vec3,
    radius: f32,
    skipped_meshes: usize,
    untextured_meshes: usize,
}

fn build(inst: &Install, vehicle: &str, lod: usize) -> Result<Built> {
    let file = inst
        .file_index(&format!("VEHICLES/{vehicle}"))
        .with_context(|| format!("VEHICLES/{vehicle} not found in the install"))?;
    let spec_id = *inst.ids_of_type(file, TYPE_SPEC)?.first().context("no graphics spec in this file")?;
    let spec_res = inst.load(spec_id, Some(file))?;
    let spec = bp_model::GraphicsSpec::parse(&spec_res.main, &spec_res.imports)?;

    let mut b = Built {
        meshes: vec![],
        textures: HashMap::new(),
        center: Vec3::ZERO,
        radius: 1.0,
        skipped_meshes: 0,
        untextured_meshes: 0,
    };
    let descriptor_of = |id: u64| {
        let l = inst.load(id, Some(file)).ok().filter(|l| l.type_id == TYPE_VDESC)?;
        VertexDescriptor::parse(&l.main).ok()
    };
    let mut material_cache: HashMap<u64, [Option<u64>; SLOTS]> = HashMap::new();
    let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));

    for part in &spec.parts {
        let Ok(model_res) = inst.load(part.model, Some(file)) else { continue };
        if model_res.type_id != TYPE_MODEL {
            continue;
        }
        let model = Model::parse(&model_res.main, &model_res.imports)?;
        let Some(&rid) = model.lods.get(lod).or(model.lods.last()) else { continue };
        let rres = inst.load(rid, Some(file))?;
        let rend = Renderable::parse(&rres.main, &rres.gfx, &rres.imports)?;
        let m = glam::Mat4::from_cols_array(&part.matrix);
        for mesh in &rend.meshes {
            let Some(dm) = bp_model::decode_mesh(&rend, mesh, descriptor_of) else {
                b.skipped_meshes += 1;
                continue;
            };
            let vertices: Vec<Vertex> = dm
                .positions
                .iter()
                .zip(&dm.normals)
                .zip(&dm.uvs)
                .map(|((p, n), uv)| {
                    // Our 16 floats are row-major with row-vector convention (v * A); reading them as glam columns yields A^T, the column-form transform.
                    let pos = m.transform_point3(Vec3::from(*p));
                    let nrm = m.transform_vector3(Vec3::from(*n)).normalize_or_zero();
                    lo = lo.min(pos);
                    hi = hi.max(pos);
                    Vertex { pos: pos.to_array(), nrm: nrm.to_array(), uv: *uv }
                })
                .collect();
            let slots = match mesh.material {
                Some(mid) => *material_cache.entry(mid).or_insert_with(|| resolve_slots(inst, file, mid, &mut b.textures)),
                None => [None; SLOTS],
            };
            if slots.iter().all(Option::is_none) {
                b.untextured_meshes += 1;
            }
            b.meshes.push(MeshData { vertices, indices: dm.indices, slots });
        }
    }
    if b.meshes.is_empty() {
        bail!("nothing to draw");
    }
    b.center = (lo + hi) * 0.5;
    b.radius = ((hi - lo).length() * 0.5).max(0.1);
    Ok(b)
}

/// material -> texture states (sampler order) -> textures, decoded to RGBA8.
fn resolve_slots(inst: &Install, file: u32, material: u64, textures: &mut HashMap<u64, TextureData>) -> [Option<u64>; SLOTS] {
    let mut out = [None; SLOTS];
    let Ok(mat) = inst.load(material, Some(file)) else { return out };
    let parsed = Material::parse(&mat.imports, |id| inst.type_of(id, Some(file)));
    for (slot, ts_id) in parsed.texture_states.iter().take(SLOTS).enumerate() {
        let Ok(ts) = inst.load(*ts_id, Some(file)) else { continue };
        let Some(tex_id) = texture_of_state(&ts.imports) else { continue };
        if !textures.contains_key(&tex_id) {
            let decoded = inst.load(tex_id, Some(ts.file)).ok().and_then(|t| {
                let h = TextureHeader::parse(&t.main).ok()?;
                let rgba = h.decode_mip0(&t.gfx).ok()?;
                Some(TextureData { width: h.width, height: h.height, rgba })
            });
            match decoded {
                Some(d) => {
                    textures.insert(tex_id, d);
                }
                None => continue,
            }
        }
        out[slot] = Some(tex_id);
    }
    out
}

struct Orbit {
    yaw: f32,
    pitch: f32,
    dist: f32,
}

impl Orbit {
    fn view_proj(&self, center: Vec3, aspect: f32, radius: f32) -> Mat4 {
        let dir = Vec3::new(
            self.pitch.to_radians().cos() * self.yaw.to_radians().sin(),
            self.pitch.to_radians().sin(),
            self.pitch.to_radians().cos() * self.yaw.to_radians().cos(),
        );
        let eye = center + dir * self.dist;
        let view = Mat4::look_at_rh(eye, center, Vec3::Y);
        let proj = Mat4::perspective_rh(45f32.to_radians(), aspect, radius * 0.05, radius * 20.0);
        proj * view
    }
}

fn parse_mode(s: &str) -> Mode {
    match s {
        "normals" => Mode::Normals,
        "1" | "2" | "3" | "4" => Mode::Slot(s.parse::<usize>().unwrap() - 1),
        _ => Mode::Grey,
    }
}

struct App {
    cli: Cli,
    inst: Install,
    built: Built,
    lod: usize,
    window: Option<Arc<Window>>,
    renderer: Option<Renderer>,
    scene: Option<Scene>,
    orbit: Orbit,
    mode: Mode,
    dragging: bool,
    last_cursor: Option<PhysicalPosition<f64>>,
    error: Option<anyhow::Error>,
}

impl App {
    fn title(&self) -> String {
        let m = match self.mode {
            Mode::Grey => "grey".to_string(),
            Mode::Normals => "normals".to_string(),
            Mode::Slot(s) => format!("texture slot {}", s + 1),
        };
        format!("bp-viewer  {}  LOD {}  [{m}]  {} meshes", self.cli.vehicle, self.lod, self.built.meshes.len())
    }

    fn rebuild(&mut self) {
        match build(&self.inst, &self.cli.vehicle, self.lod) {
            Ok(b) => {
                self.built = b;
                if let Some(r) = &self.renderer {
                    self.scene = Some(Scene::new(r, &self.built.meshes, &self.built.textures));
                }
            }
            Err(e) => tracing::warn!("rebuild failed: {e}"),
        }
    }
}

impl ApplicationHandler for App {
    fn resumed(&mut self, el: &ActiveEventLoop) {
        if self.window.is_some() {
            return;
        }
        let shot = self.cli.screenshot.is_some();
        let attrs = Window::default_attributes()
            .with_title("bp-viewer")
            .with_visible(!shot)
            .with_inner_size(winit::dpi::LogicalSize::new(1280.0, 720.0));
        let res = el.create_window(attrs).map_err(anyhow::Error::from).and_then(|w| {
            let w = Arc::new(w);
            let r = Renderer::new(w.clone())?;
            Ok((w, r))
        });
        match res {
            Ok((w, r)) => {
                self.scene = Some(Scene::new(&r, &self.built.meshes, &self.built.textures));
                if let Some(path) = self.cli.screenshot.clone() {
                    let (pw, ph) = (1280u32, 720u32);
                    let vp = self.orbit.view_proj(self.built.center, pw as f32 / ph as f32, self.built.radius);
                    let rgba = self.scene.as_ref().unwrap().capture(&r, pw, ph, vp, self.mode, [0.08, 0.10, 0.14]);
                    let f = std::io::BufWriter::new(std::fs::File::create(&path).expect("create png"));
                    let mut enc = png_encoder(f, pw, ph);
                    enc.write_image_data(&rgba).expect("write png");
                    tracing::info!("wrote {}", path.display());
                    el.exit();
                    return;
                }
                w.set_title(&self.title());
                self.window = Some(w);
                self.renderer = Some(r);
            }
            Err(e) => {
                self.error = Some(e);
                el.exit();
            }
        }
    }

    fn window_event(&mut self, el: &ActiveEventLoop, _id: WindowId, ev: WindowEvent) {
        match ev {
            WindowEvent::CloseRequested => el.exit(),
            WindowEvent::Resized(s) => {
                if let Some(r) = &mut self.renderer {
                    r.resize(s.width, s.height);
                }
            }
            WindowEvent::MouseInput { button: MouseButton::Left, state, .. } => {
                self.dragging = state == ElementState::Pressed;
                if !self.dragging {
                    self.last_cursor = None;
                }
            }
            WindowEvent::CursorMoved { position, .. } => {
                if self.dragging {
                    if let Some(last) = self.last_cursor {
                        self.orbit.yaw -= (position.x - last.x) as f32 * 0.4;
                        self.orbit.pitch = (self.orbit.pitch + (position.y - last.y) as f32 * 0.4).clamp(-89.0, 89.0);
                    }
                    self.last_cursor = Some(position);
                }
            }
            WindowEvent::MouseWheel { delta, .. } => {
                let d = match delta {
                    MouseScrollDelta::LineDelta(_, y) => y,
                    MouseScrollDelta::PixelDelta(p) => p.y as f32 / 40.0,
                };
                self.orbit.dist = (self.orbit.dist * (1.0 - d * 0.1)).clamp(self.built.radius * 0.3, self.built.radius * 15.0);
            }
            WindowEvent::KeyboardInput { event, .. } if event.state == ElementState::Pressed => {
                match event.logical_key.as_ref() {
                    Key::Named(NamedKey::Escape) => el.exit(),
                    Key::Character("g") => self.mode = Mode::Grey,
                    Key::Character("n") => self.mode = Mode::Normals,
                    Key::Character(c @ ("1" | "2" | "3" | "4")) => self.mode = parse_mode(c),
                    Key::Character("]") => {
                        self.lod += 1;
                        self.rebuild();
                    }
                    Key::Character("[") => {
                        self.lod = self.lod.saturating_sub(1);
                        self.rebuild();
                    }
                    _ => {}
                }
                if let Some(w) = &self.window {
                    w.set_title(&self.title());
                }
            }
            WindowEvent::RedrawRequested => {
                if let (Some(r), Some(s)) = (&mut self.renderer, &self.scene) {
                    let vp = self.orbit.view_proj(self.built.center, r.aspect(), self.built.radius);
                    s.render(r, vp, self.mode, [0.08, 0.10, 0.14]);
                }
                if let Some(w) = &self.window {
                    w.request_redraw();
                }
            }
            _ => {}
        }
    }
}

fn png_encoder(
    f: std::io::BufWriter<std::fs::File>,
    w: u32,
    h: u32,
) -> png::Writer<std::io::BufWriter<std::fs::File>> {
    let mut e = png::Encoder::new(f, w, h);
    e.set_color(png::ColorType::Rgba);
    e.set_depth(png::BitDepth::Eight);
    e.write_header().expect("png header")
}

fn main() -> Result<()> {
    let cli = Cli::parse();
    let _log = platform::logging::init(std::path::Path::new("logs"), "bp_viewer");
    let root = install::detect(cli.game_dir.as_deref()).context("no Burnout Paradise install found (use --game-dir)")?;
    let inst = Install::open(&root)?;
    let built = build(&inst, &cli.vehicle, cli.lod)?;
    tracing::info!(
        "{} meshes, {} textures, {} meshes skipped (unresolved layout), {} without textures",
        built.meshes.len(),
        built.textures.len(),
        built.skipped_meshes,
        built.untextured_meshes
    );
    let event_loop = EventLoop::new()?;
    event_loop.set_control_flow(ControlFlow::Poll);
    let mut app = App {
        orbit: Orbit { yaw: cli.yaw, pitch: cli.pitch, dist: built.radius * 2.6 },
        mode: parse_mode(&cli.mode),
        lod: cli.lod,
        cli,
        inst,
        built,
        window: None,
        renderer: None,
        scene: None,
        dragging: false,
        last_cursor: None,
        error: None,
    };
    event_loop.run_app(&mut app)?;
    match app.error {
        Some(e) => Err(e),
        None => Ok(()),
    }
}
