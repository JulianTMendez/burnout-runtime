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
    keyboard::{Key, KeyCode, NamedKey, PhysicalKey},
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
    /// Show a track unit instead of a vehicle, e.g. TRK_UNIT100_GR.BNDL
    #[arg(long)]
    unit: Option<String>,
    /// Show all instances within radius of a point, "x,z,radius" in world metres
    #[arg(long, allow_hyphen_values = true)]
    region: Option<String>,
    /// Do not add the wheels
    #[arg(long)]
    no_wheels: bool,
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

fn build(inst: &Install, vehicle: &str, lod: usize, wheels: bool) -> Result<Built> {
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
    let mut cx = Acc::new();
    for part in &spec.parts {
        // Our 16 floats are row-major with row-vector convention (v * A); reading them as
        // glam columns yields A^T, which is the column-form transform.
        add_model(&mut b, &mut cx, inst, file, part.model, Mat4::from_cols_array(&part.matrix), lod)?;
    }
    tracing::info!("body bounds min {:?} max {:?}", cx.lo, cx.hi);
    if wheels {
        match add_wheels(&mut b, &mut cx, inst, file, vehicle, lod) {
            Ok(n) => tracing::info!("added {n} wheels"),
            Err(e) => tracing::warn!("wheels not added: {e:#}"),
        }
    }
    let (lo, hi) = (cx.lo, cx.hi);
    if b.meshes.is_empty() {
        bail!("nothing to draw");
    }
    b.center = (lo + hi) * 0.5;
    b.radius = ((hi - lo).length() * 0.5).max(0.1);
    Ok(b)
}

/// A model decoded once, ready to be instanced with different transforms.
struct Prepared {
    meshes: Vec<(bp_model::DecodedMesh, [Option<u64>; SLOTS])>,
    skipped: usize,
}

/// Running state while accumulating parts.
struct Acc {
    material_cache: HashMap<u64, [Option<u64>; SLOTS]>,
    prepared: HashMap<(u64, usize), Option<std::rc::Rc<Prepared>>>,
    lo: Vec3,
    hi: Vec3,
}

impl Acc {
    fn new() -> Self {
        Acc { material_cache: HashMap::new(), prepared: HashMap::new(), lo: Vec3::splat(f32::MAX), hi: Vec3::splat(f32::MIN) }
    }
}

/// Decode LOD `lod` of a model. Everything it references (renderable, materials,
/// textures) is resolved preferring the bundle the model itself lives in.
fn prepare_model(b: &mut Built, cx: &mut Acc, inst: &Install, prefer: u32, model_id: u64, lod: usize) -> Option<std::rc::Rc<Prepared>> {
    if let Some(p) = cx.prepared.get(&(model_id, lod)) {
        return p.clone();
    }
    let result = (|| -> Result<Option<Prepared>> {
        let Ok(model_res) = inst.load(model_id, Some(prefer)) else { return Ok(None) };
        if model_res.type_id != TYPE_MODEL {
            return Ok(None);
        }
        let file = model_res.file;
        let descriptor_of = |id: u64| {
            let l = inst.load(id, Some(file)).ok().filter(|l| l.type_id == TYPE_VDESC)?;
            VertexDescriptor::parse(&l.main).ok()
        };
        let model = Model::parse(&model_res.main, &model_res.imports)?;
        let Some(&rid) = model.lods.get(lod).or(model.lods.last()) else { return Ok(None) };
        let rres = inst.load(rid, Some(file))?;
        let rend = Renderable::parse(&rres.main, &rres.gfx, &rres.imports)?;
        let mut out = Prepared { meshes: vec![], skipped: 0 };
        for mesh in &rend.meshes {
            let Some(dm) = bp_model::decode_mesh(&rend, mesh, descriptor_of) else {
                out.skipped += 1;
                continue;
            };
            let slots = match mesh.material {
                Some(mid) => *cx.material_cache.entry(mid).or_insert_with(|| resolve_slots(inst, file, mid, &mut b.textures)),
                None => [None; SLOTS],
            };
            out.meshes.push((dm, slots));
        }
        Ok(Some(out))
    })();
    let p = match result {
        Ok(p) => p.map(std::rc::Rc::new),
        Err(e) => {
            tracing::debug!("model {model_id:#x}: {e:#}");
            None
        }
    };
    cx.prepared.insert((model_id, lod), p.clone());
    p
}

/// Add LOD `lod` of one model transformed by `m`. Returns false when the model
/// could not be loaded.
fn add_model(b: &mut Built, cx: &mut Acc, inst: &Install, prefer: u32, model_id: u64, m: Mat4, lod: usize) -> Result<bool> {
    let Some(prep) = prepare_model(b, cx, inst, prefer, model_id, lod) else { return Ok(false) };
    b.skipped_meshes += prep.skipped;
    for (dm, slots) in &prep.meshes {
        let vertices: Vec<Vertex> = dm
            .positions
            .iter()
            .zip(&dm.normals)
            .zip(&dm.uvs)
            .map(|((p, n), uv)| {
                let pos = m.transform_point3(Vec3::from(*p));
                let nrm = m.transform_vector3(Vec3::from(*n)).normalize_or_zero();
                cx.lo = cx.lo.min(pos);
                cx.hi = cx.hi.max(pos);
                Vertex { pos: pos.to_array(), nrm: nrm.to_array(), uv: *uv }
            })
            .collect();
        if slots.iter().all(Option::is_none) {
            b.untextured_meshes += 1;
        }
        b.meshes.push(MeshData { vertices, indices: dm.indices.clone(), slots: *slots });
    }
    Ok(true)
}

/// Track unit: instance list (type 0x23). Records are 0x50 bytes from the offset
/// in word 0: `+0 model import slot`, `+0x10/+0x20/+0x30` rotation rows (3 floats
/// each), `+0x40` translation; world-space, row-vector convention. LIKELY.
fn build_unit(inst: &Install, unit: &str, lod: usize) -> Result<Built> {
    let file = inst.file_index(unit).with_context(|| format!("{unit} not found"))?;
    let mut b = Built { meshes: vec![], textures: HashMap::new(), center: Vec3::ZERO, radius: 1.0, skipped_meshes: 0, untextured_meshes: 0 };
    let mut cx = Acc::new();
    let mut placed = 0;
    let mut missing = 0;
    for id in inst.ids_of_type(file, 0x23)? {
        let l = inst.load(id, Some(file))?;
        let first = u32::from_le_bytes(l.main[0..4].try_into()?) as usize;
        for (model, off) in &l.imports {
            let r = *off as usize;
            if r < first || r + 0x50 > l.main.len() {
                continue;
            }
            let f = |o: usize| f32::from_le_bytes(l.main[r + o..r + o + 4].try_into().unwrap());
            let m = Mat4::from_cols_array(&[
                f(0x10), f(0x14), f(0x18), 0.0, //
                f(0x20), f(0x24), f(0x28), 0.0, //
                f(0x30), f(0x34), f(0x38), 0.0, //
                f(0x40), f(0x44), f(0x48), 1.0,
            ]);
            if add_model(&mut b, &mut cx, inst, file, *model, m, lod)? {
                placed += 1;
            } else {
                missing += 1;
            }
        }
    }
    tracing::info!("unit {unit}: {placed} instances placed, {missing} not loadable");
    if b.meshes.is_empty() {
        bail!("nothing to draw");
    }
    b.center = (cx.lo + cx.hi) * 0.5;
    b.radius = ((cx.hi - cx.lo).length() * 0.5).max(0.1);
    Ok(b)
}

/// Place the vehicle's wheel model at its four hub positions.
/// Wheel choice comes from the vehicle list; positions from the attribute block.
fn add_wheels(b: &mut Built, cx: &mut Acc, inst: &Install, file: u32, vehicle: &str, lod: usize) -> Result<usize> {
    let id = vehicle.strip_prefix("VEH_").and_then(|v| v.strip_suffix("_GR.BIN")).context("unexpected vehicle file name")?;
    let list_file = inst.file_index("VEHICLES/VEHICLELIST.BUNDLE").context("VEHICLELIST.BUNDLE missing")?;
    let list_id = *inst.ids_of_type(list_file, 0x10005)?.first().context("no vehicle list")?;
    let entries = bp_vehicle::parse_vehicle_list(&inst.load(list_id, Some(list_file))?.main);
    let entry = entries.iter().find(|e| e.id == id).with_context(|| format!("{id} not in the vehicle list"))?;
    let wheel_name = bp_vehicle::wheel_file_name(&entry.wheel).with_context(|| format!("cannot map wheel {:?}", entry.wheel))?;
    let wfile = inst.file_index(&format!("WHEELS/{wheel_name}")).with_context(|| format!("WHEELS/{wheel_name} missing"))?;
    tracing::info!("wheel {:?} -> {wheel_name}", entry.wheel);

    let at_file = inst.file_index(&format!("VEHICLES/VEH_{id}_AT.BIN")).context("attribute file missing")?;
    let at_id = *inst.ids_of_type(at_file, 0x1001c)?.first().context("no attribute block")?;
    let placements = bp_vehicle::wheel_placements(&inst.load(at_id, Some(at_file))?.main).context("wheel placements implausible")?;

    let model = *inst.ids_of_type(wfile, TYPE_MODEL)?.first().context("no model in wheel bundle")?;
    let _ = file;
    let mut n = 0;
    for w in placements {
        let p = w.position;
        // The wheel model is authored for one side; the other side is turned around Y.
        let flip = if p[0] < 0.0 { Mat4::from_rotation_y(std::f32::consts::PI) } else { Mat4::IDENTITY };
        // AT hub y is relative to the physics origin (~0.76 m above the model's ground plane on
        // this car, differing per car), so instead rest the tyre on the ground: hub y = radius.
        let hub = Vec3::new(p[0], w.scale[1] * 0.5, p[2]);
        let m = Mat4::from_translation(hub) * flip * Mat4::from_scale(Vec3::from(w.scale));
        if add_model(b, cx, inst, wfile, model, m, lod)? {
            n += 1;
        }
    }
    Ok(n)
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

fn dir_from(yaw: f32, pitch: f32) -> Vec3 {
    Vec3::new(
        pitch.to_radians().cos() * yaw.to_radians().sin(),
        pitch.to_radians().sin(),
        pitch.to_radians().cos() * yaw.to_radians().cos(),
    )
}

/// Free-fly camera: `forward = dir_from(yaw, pitch)`.
struct Fly {
    eye: Vec3,
    yaw: f32,
    pitch: f32,
}

impl Fly {
    fn view_proj(&self, aspect: f32, radius: f32) -> Mat4 {
        let view = Mat4::look_at_rh(self.eye, self.eye + dir_from(self.yaw, self.pitch), Vec3::Y);
        Mat4::perspective_rh(60f32.to_radians(), aspect, 0.3, radius * 20.0) * view
    }
}

impl Orbit {
    fn eye(&self, center: Vec3) -> Vec3 {
        center + dir_from(self.yaw, self.pitch) * self.dist
    }

    fn view_proj(&self, center: Vec3, aspect: f32, radius: f32) -> Mat4 {
        let eye = self.eye(center);
        let view = Mat4::look_at_rh(eye, center, Vec3::Y);
        let proj = Mat4::perspective_rh(45f32.to_radians(), aspect, radius * 0.05, radius * 20.0);
        proj * view
    }
}

/// Every track unit file, sorted by name.
fn unit_files(inst: &Install) -> Vec<u32> {
    (0..inst.files.len() as u32)
        .filter(|&i| {
            let n = inst.files[i as usize].file_name().and_then(|n| n.to_str()).unwrap_or("");
            n.starts_with("TRK_UNIT") && n.ends_with("_GR.BNDL")
        })
        .collect()
}

/// Instances of type-0x23 lists from all units within `radius` (xz plane) of `(cx, cz)`.
fn build_region(inst: &Install, cx_: f32, cz_: f32, radius: f32, lod: usize) -> Result<Built> {
    let mut b = Built { meshes: vec![], textures: HashMap::new(), center: Vec3::ZERO, radius: 1.0, skipped_meshes: 0, untextured_meshes: 0 };
    let mut cx = Acc::new();
    let (mut placed, mut missing) = (0, 0);
    for file in unit_files(inst) {
        for id in inst.ids_of_type(file, 0x23)? {
            let l = inst.load(id, Some(file))?;
            let first = u32::from_le_bytes(l.main[0..4].try_into()?) as usize;
            for (model, off) in &l.imports {
                let r = *off as usize;
                if r < first || r + 0x50 > l.main.len() {
                    continue;
                }
                let f = |o: usize| f32::from_le_bytes(l.main[r + o..r + o + 4].try_into().unwrap());
                let (px, pz) = (f(0x40), f(0x48));
                if (px - cx_).hypot(pz - cz_) > radius {
                    continue;
                }
                let m = Mat4::from_cols_array(&[
                    f(0x10), f(0x14), f(0x18), 0.0, //
                    f(0x20), f(0x24), f(0x28), 0.0, //
                    f(0x30), f(0x34), f(0x38), 0.0, //
                    f(0x40), f(0x44), f(0x48), 1.0,
                ]);
                if add_model(&mut b, &mut cx, inst, file, *model, m, lod)? {
                    placed += 1;
                } else {
                    missing += 1;
                }
            }
        }
    }
    tracing::info!("region ({cx_}, {cz_}) r={radius}: {placed} instances placed, {missing} not loadable");
    if b.meshes.is_empty() {
        bail!("nothing in that region");
    }
    b.center = (cx.lo + cx.hi) * 0.5;
    b.radius = ((cx.hi - cx.lo).length() * 0.5).max(0.1);
    Ok(b)
}

fn build_any(inst: &Install, cli: &Cli) -> Result<Built> {
    build_any_lod(inst, cli, cli.lod)
}

fn build_any_lod(inst: &Install, cli: &Cli, lod: usize) -> Result<Built> {
    if let Some(r) = &cli.region {
        let v: Vec<f32> = r.split(',').filter_map(|t| t.trim().parse().ok()).collect();
        if v.len() != 3 {
            bail!("--region expects x,z,radius");
        }
        return build_region(inst, v[0], v[1], v[2], lod);
    }
    match &cli.unit {
        Some(u) => build_unit(inst, u, lod),
        None => build(inst, &cli.vehicle, lod, !cli.no_wheels),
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
    fly: Option<Fly>,
    keys: std::collections::HashSet<KeyCode>,
    last_frame: std::time::Instant,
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
        format!("bp-viewer  {}  LOD {}  [{m}]  {} meshes  {}", self.cli.vehicle, self.lod, self.built.meshes.len(), if self.fly.is_some() { "fly: WASD QE, shift = fast" } else { "F = fly" })
    }

    fn rebuild(&mut self) {
        match build_any_lod(&self.inst, &self.cli, self.lod) {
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
                        let (dx, dy) = ((position.x - last.x) as f32, (position.y - last.y) as f32);
                        if let Some(f) = &mut self.fly {
                            f.yaw -= dx * 0.2;
                            f.pitch = (f.pitch - dy * 0.2).clamp(-89.0, 89.0);
                        } else {
                            self.orbit.yaw -= dx * 0.4;
                            self.orbit.pitch = (self.orbit.pitch + dy * 0.4).clamp(-89.0, 89.0);
                        }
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
            WindowEvent::KeyboardInput { event, .. } => {
                if let PhysicalKey::Code(c) = event.physical_key {
                    if event.state == ElementState::Pressed {
                        self.keys.insert(c);
                    } else {
                        self.keys.remove(&c);
                    }
                }
                if event.state != ElementState::Pressed {
                    return;
                }
                match event.logical_key.as_ref() {
                    Key::Character("f") => {
                        self.fly = match self.fly.take() {
                            Some(_) => None,
                            None => {
                                let eye = self.orbit.eye(self.built.center);
                                Some(Fly { eye, yaw: self.orbit.yaw + 180.0, pitch: -self.orbit.pitch })
                            }
                        };
                    }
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
                let now = std::time::Instant::now();
                let dt = (now - self.last_frame).as_secs_f32().min(0.1);
                self.last_frame = now;
                if let Some(f) = &mut self.fly {
                    let fwd = dir_from(f.yaw, f.pitch);
                    let right = fwd.cross(Vec3::Y).normalize_or_zero();
                    let mut v = Vec3::ZERO;
                    let k = |c: KeyCode| self.keys.contains(&c);
                    if k(KeyCode::KeyW) { v += fwd; }
                    if k(KeyCode::KeyS) { v -= fwd; }
                    if k(KeyCode::KeyD) { v += right; }
                    if k(KeyCode::KeyA) { v -= right; }
                    if k(KeyCode::KeyE) { v += Vec3::Y; }
                    if k(KeyCode::KeyQ) { v -= Vec3::Y; }
                    let speed = if k(KeyCode::ShiftLeft) { 120.0 } else { 25.0 };
                    f.eye += v.normalize_or_zero() * speed * dt;
                }
                if let (Some(r), Some(s)) = (&mut self.renderer, &self.scene) {
                    let vp = match &self.fly {
                        Some(f) => f.view_proj(r.aspect(), self.built.radius),
                        None => self.orbit.view_proj(self.built.center, r.aspect(), self.built.radius),
                    };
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
    let built = build_any(&inst, &cli)?;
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
        fly: None,
        keys: Default::default(),
        last_frame: std::time::Instant::now(),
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
