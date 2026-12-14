//! Instanced textured-mesh drawing used by the viewer. Deliberately basic:
//! one pipeline, up to `SLOTS` texture slots per mesh, headlight-style shading.
//! Meshes and textures are added incrementally (streaming); each frame the caller
//! passes, per mesh, the model matrices of its visible instances.
//! Empty slots bind a magenta 1x1 texture so they are obvious in Slot mode.

use crate::lighting::{self, Keyframe, LightFrame};
use crate::postfx::{Effects, MotionBlur, PostFx, PostSettings, HDR_FORMAT};
use crate::technique::{TechniqueShader, Variant, MAX_MATERIAL_CONSTANTS};
use crate::{Renderer, DEPTH_FORMAT};
use bytemuck::{Pod, Zeroable};
use std::collections::{BTreeMap, HashMap};
use wgpu::util::DeviceExt;

pub const SLOTS: usize = 4;
/// Texture registers (s0-s6) a technique's bind group carries.
pub const TECH_TEXTURES: usize = 7;
/// Instance transforms are 4x4 column-major matrices.
pub type InstanceMatrix = [f32; 16];

/// What a pass draws: per mesh, the range of `instances` holding its instance matrices (one flat array, so a frame's
/// lists cost a handful of allocations and are uploaded with one copy each).
#[derive(Default, Clone)]
pub struct DrawList {
    pub draws: Vec<(usize, std::ops::Range<u32>)>,
    pub instances: Vec<InstanceMatrix>,
}

impl DrawList {
    pub fn is_empty(&self) -> bool {
        self.draws.is_empty()
    }

    /// The instance matrices of the `k`-th draw.
    pub fn instances_of(&self, k: usize) -> &[InstanceMatrix] {
        let r = &self.draws[k].1;
        &self.instances[r.start as usize..r.end as usize]
    }
}

/// Gathers (mesh, matrix) pairs in any order and turns them into a `DrawList` sorted by mesh; each mesh keeps its
/// instances in the order they were pushed. Kept from frame to frame, so its buffers are reused.
#[derive(Default)]
pub struct DrawListBuilder {
    /// mesh id in the high half, push order in the low half
    keys: Vec<u64>,
    raw: Vec<InstanceMatrix>,
}

impl DrawListBuilder {
    pub fn push(&mut self, mesh: usize, matrix: InstanceMatrix) {
        self.keys
            .push(((mesh as u64) << 32) | self.raw.len() as u64);
        self.raw.push(matrix);
    }

    pub fn len(&self) -> usize {
        self.raw.len()
    }

    pub fn is_empty(&self) -> bool {
        self.raw.is_empty()
    }

    /// The list of everything pushed since the last `finish`, which empties the builder.
    pub fn finish(&mut self) -> DrawList {
        self.keys.sort_unstable();
        let mut out = DrawList {
            draws: Vec::new(),
            instances: Vec::with_capacity(self.raw.len()),
        };
        for &key in &self.keys {
            let mesh = (key >> 32) as usize;
            let at = out.instances.len() as u32;
            match out.draws.last_mut() {
                Some((m, r)) if *m == mesh => r.end = at + 1,
                _ => out.draws.push((mesh, at..at + 1)),
            }
            out.instances.push(self.raw[(key & 0xffff_ffff) as usize]);
        }
        self.keys.clear();
        self.raw.clear();
        out
    }
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct Vertex {
    pub pos: [f32; 3],
    pub nrm: [f32; 3],
    pub uv: [f32; 2],
    /// Baked vertex colour, RGBA8.
    pub color: [u8; 4],
    /// Second texture coordinate set (lightmap UVs).
    pub uv1: [f32; 2],
    /// Surface tangent (normal-mapped techniques read it).
    pub tan: [f32; 3],
    /// Skin point indices of deformable vehicle parts (the retail damage shaders use the first two).
    pub bone: [u8; 4],
    /// Skin weights, normalised bytes (the first two add up to 255).
    pub bone_w: [u8; 4],
}

/// How a texture's levels are stored for upload: decoded RGBA8, or the retail DXT1/DXT5 blocks as they are (only on
/// devices with BC support, `Renderer::caps`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum TexelFormat {
    #[default]
    Rgba8,
    Bc1,
    Bc3,
}

impl TexelFormat {
    fn wgpu(self) -> wgpu::TextureFormat {
        match self {
            TexelFormat::Rgba8 => wgpu::TextureFormat::Rgba8Unorm,
            TexelFormat::Bc1 => wgpu::TextureFormat::Bc1RgbaUnorm,
            TexelFormat::Bc3 => wgpu::TextureFormat::Bc3RgbaUnorm,
        }
    }
}

const UPLOAD_TEXTURES: usize = 0;
const UPLOAD_MESHES: usize = 1;
const UPLOAD_VERTICES: usize = 2;
const UPLOAD_INSTANCES: usize = 3;

/// CPU-side texture (RGBA8).
pub struct TextureData {
    pub width: u32,
    pub height: u32,
    pub rgba: Vec<u8>,
}

#[derive(Clone)]
pub struct MeshData {
    pub vertices: Vec<Vertex>,
    pub indices: Vec<u32>,
    /// Keys into the texture map, per sampler slot.
    pub slots: [Option<u64>; SLOTS],
    /// Discard texels with alpha < 0.5 (foliage, fences, ...).
    pub cutout: bool,
    /// Alpha-blend over what is already drawn (road markings and other decal layers).
    pub blend: bool,
    /// Multiply the slot-0 texture by the slot-1 texture x2 (grain layer of road-like shaders).
    pub detail: bool,
    /// Transmissive tint (window glass): multiplies what is already drawn behind the mesh by
    /// `mix(1, vertex colour, texture alpha)` instead of drawing a colour over it.
    pub tint: bool,
    pub material: MeshMaterial,
    /// Retail technique to draw this mesh with (registered with `Scene::register_technique`); `None`
    /// draws with the built-in lighting.
    pub technique: Option<u64>,
    /// All constants of the mesh's material as (name hash, value); the technique picks the ones it reads.
    pub material_values: Vec<(u32, [f32; 4])>,
    /// Deformed on the GPU, as the retail damage shaders do: the mesh gets a `g_verletOffsets` buffer (see
    /// `Scene::set_mesh_damage`) and, while damaged, its technique's `Damaged` variant, in the camera passes and in the
    /// shadow passes alike. Its vertex buffer must hold the undeformed shape and is never rewritten.
    pub gpu_damage: bool,
    /// The textures a technique samples, by sampler register (s0-s6); only read when `technique` is set.
    pub tech_textures: [Option<u64>; TECH_TEXTURES],
}

/// Hash of a shader-constant name: the bitwise NOT of the CRC-32 of its bytes (as the materials store it).
pub fn name_hash(name: &str) -> u32 {
    let mut crc = 0xffff_ffffu32;
    for &b in name.as_bytes() {
        crc ^= b as u32;
        for _ in 0..8 {
            crc = if crc & 1 != 0 {
                (crc >> 1) ^ 0xedb8_8320
            } else {
                crc >> 1
            };
        }
    }
    crc
}

/// Per-material shading constants of the retail world shaders (`materialDiffuse`, `Specularity`,
/// `SpecularPower`) and whether the mesh takes part in the cascaded shadow map.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeshMaterial {
    pub diffuse: [f32; 3],
    /// (Specularity, SpecularPower) when the mesh's technique has a specular texture in slot 1.
    pub specular: Option<[f32; 2]>,
    /// Receives the cascaded shadow map (world techniques; the vehicle techniques differ).
    pub receives_shadow: bool,
    /// With `MeshData::blend`: add the colour (times its alpha) to what is behind instead of blending over it (fire, glow).
    pub additive: bool,
    /// Effect shading (tyre marks, particles): the vertex colour and its alpha times the texture, unlit.
    pub fx: bool,
    /// Fade particle intersections against the opaque scene depth in a separate pass.
    pub soft_particle: bool,
    /// Sort each glass instance separately; world decals retain GPU instancing.
    pub sort_transparency: bool,
}

impl Default for MeshMaterial {
    fn default() -> Self {
        Self {
            diffuse: [1.0; 3],
            specular: None,
            receives_shadow: true,
            additive: false,
            fx: false,
            soft_particle: false,
            sort_transparency: false,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct MatUniform {
    diffuse: [f32; 4],
    /// x = Specularity, y = SpecularPower, z = specular on, w = receives shadows
    spec: [f32; 4],
}

/// How the fragment shader colours a mesh.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Mode {
    Grey,
    Normals,
    /// Show the texture in this sampler slot (magenta when the mesh has none).
    Slot(usize),
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct Uniforms {
    view_proj: [[f32; 4]; 4],
    /// x = mode (0 grey, 1 normals, 2 slot texture), y = use vertex colours
    params: [f32; 4],
}

/// Vertices a mesh page holds (64-byte vertices: 64 MB) and indices (16 MB). A mesh bigger than a page gets a page of
/// its own, sized to fit.
const PAGE_VERTICES: u32 = 1 << 20;
const PAGE_INDICES: u32 = 4 << 20;
const VERTEX_BYTES: u64 = std::mem::size_of::<Vertex>() as u64;

/// First-fit allocator of ranges in a page: the free ranges as (start, length), sorted by start and never adjacent.
struct RangeAlloc {
    free: Vec<(u32, u32)>,
}

impl RangeAlloc {
    fn new(capacity: u32) -> Self {
        Self {
            free: vec![(0, capacity)],
        }
    }

    fn alloc(&mut self, n: u32) -> Option<u32> {
        if n == 0 {
            return Some(0);
        }
        let i = self.free.iter().position(|&(_, len)| len >= n)?;
        let (start, len) = self.free[i];
        if len == n {
            self.free.remove(i);
        } else {
            self.free[i] = (start + n, len - n);
        }
        Some(start)
    }

    fn release(&mut self, start: u32, n: u32) {
        if n == 0 {
            return;
        }
        let i = self.free.partition_point(|&(s, _)| s < start);
        let joins_prev = i > 0 && self.free[i - 1].0 + self.free[i - 1].1 == start;
        let joins_next = i < self.free.len() && start + n == self.free[i].0;
        match (joins_prev, joins_next) {
            (true, true) => {
                self.free[i - 1].1 += n + self.free[i].1;
                self.free.remove(i);
            }
            (true, false) => self.free[i - 1].1 += n,
            (false, true) => self.free[i] = (start, n + self.free[i].1),
            (false, false) => self.free.insert(i, (start, n)),
        }
    }
}

/// One shared vertex buffer and index buffer that meshes are sub-allocated from, so a pass binds them once per page
/// instead of once per draw (wgpu validates and tracks every bind: per-mesh buffers made each draw cost four commands).
struct MeshPage {
    vb: wgpu::Buffer,
    ib: wgpu::Buffer,
    vertices: RangeAlloc,
    indices: RangeAlloc,
}

/// What a shared texture bind group holds: the layout's texture views by key (`None`: the layout's placeholder), and
/// the material constants (bit patterns) of its uniform buffer.
#[derive(Clone, PartialEq, Eq, Hash)]
enum BindKey {
    /// Built-in path: the slot's texture, the detail texture, `MatUniform`.
    Legacy(Option<u64>, Option<u64>, [u32; 8]),
    /// Retail technique: its id, the textures by register, the constants.
    Technique(u64, [Option<u64>; TECH_TEXTURES], Vec<u32>),
}

/// A texture bind group shared by every mesh with the same textures and constants, so consecutive draws of one
/// material skip rebinding it. `id` tells entries apart (sorting, and releasing after a purge); `users` counts meshes.
struct SharedBind {
    group: wgpu::BindGroup,
    id: u32,
    users: usize,
}

struct GpuMesh {
    /// The mesh page holding the vertices and indices, and where they start in it.
    page: u32,
    base_vertex: u32,
    vertex_count: u32,
    first_index: u32,
    /// Indices drawn: all of them, or the live prefix `update_mesh_prefix` set.
    index_count: u32,
    /// Indices allocated in the page (what `remove_mesh` releases).
    index_capacity: u32,
    bind_groups: Vec<wgpu::BindGroup>,
    /// The shared bind groups' keys and ids (same order as `bind_groups`), for releasing them and for sorting draws.
    bind_keys: Vec<(BindKey, u32)>,
    cutout: bool,
    blend: bool,
    additive: bool,
    fx: bool,
    detail: bool,
    tint: bool,
    soft_particle: bool,
    sort_transparency: bool,
    centre: glam::Vec3,
    tech: Option<TechMesh>,
}

/// A mesh drawn with a retail technique: its pipeline variant and textures + constants.
struct TechMesh {
    id: u64,
    variant: Variant,
    bg: wgpu::BindGroup,
    /// The shared bind group's key and id; `None` for a mesh with its own `damage` buffer (its group is its own).
    bind: Option<(BindKey, u32)>,
    /// Distinguishes bind groups for sorting and redundant-bind checks (a shared group's id, or a unique one).
    bg_id: u32,
    /// Drawn with the technique's `Damaged` variant (it reads the offsets in `damage`).
    damaged: bool,
    /// Its decal bias (blended variant only): part of its pipeline's key.
    decal_bias: bool,
    /// The mesh's own `g_verletOffsets`, 128 float4s; `None` binds the shared zero buffer.
    damage: Option<wgpu::Buffer>,
    constants: Option<wgpu::Buffer>,
}

struct TechEntry {
    shader: TechniqueShader,
    /// The `Damaged` technique of the same effect, when it has one.
    damaged: Option<TechniqueShader>,
    defaults: BTreeMap<String, [f32; 4]>,
    /// The decal bias the next meshes of this technique are drawn with (`set_technique_decal_bias`).
    decal_bias: bool,
    depth_write: Option<bool>,
    pipelines: HashMap<PipeKey, wgpu::RenderPipeline>,
    /// Bumped when a state change drops the pipelines (a background build from before is then stale).
    generation: u32,
    /// Pipelines built at least once: a rebuild after a state change is done at once, so nothing drawn disappears.
    built: std::collections::HashSet<PipeKey>,
}

/// A technique pipeline's key: variant, `Damaged` shader, decal bias (which only the blended variant has).
type PipeKey = (Variant, bool, bool);

fn pipe_key(variant: Variant, damaged: bool, decal_bias: bool) -> PipeKey {
    (variant, damaged, decal_bias && variant == Variant::Blend)
}

impl TechMesh {
    fn pipe_key(&self) -> PipeKey {
        pipe_key(self.variant, self.damaged, self.decal_bias)
    }
}

impl TechEntry {
    fn reset_pipelines(&mut self) {
        self.pipelines.clear();
        self.generation += 1;
    }
}

/// Skin points in a vehicle's `g_verletOffsets` array.
pub const DAMAGE_POINTS: usize = 128;

/// One dome mesh on the GPU: 16-bit vertex and index buffers of a triangle strip.
struct DomeBuffers {
    vb: wgpu::Buffer,
    ib: wgpu::Buffer,
    count: u32,
}

/// The sky dome's pipeline, its two meshes (the frame's dense dome and the reflection faces' coarse one), the
/// identity instance it is drawn with, and its textures (cloud density in s0, cloud lighting in s1).
struct SkyDome {
    pipeline: wgpu::RenderPipeline,
    main: DomeBuffers,
    cube: DomeBuffers,
    instance: wgpu::Buffer,
    bg: wgpu::BindGroup,
}

pub struct Scene {
    /// Multiply textures by baked vertex colours.
    pub vertex_colors: bool,
    pipeline: wgpu::RenderPipeline,
    pipeline_cutout: wgpu::RenderPipeline,
    pipeline_blend: wgpu::RenderPipeline,
    pipeline_add: wgpu::RenderPipeline,
    pipeline_fx: wgpu::RenderPipeline,
    pipeline_particle_add: wgpu::RenderPipeline,
    pipeline_particle_alpha: wgpu::RenderPipeline,
    particle_depth_layout: wgpu::BindGroupLayout,
    pipeline_tint: wgpu::RenderPipeline,
    pipeline_detail: wgpu::RenderPipeline,
    pipeline_detail_cutout: wgpu::RenderPipeline,
    pipeline_sky: wgpu::RenderPipeline,
    /// The retail sky dome, once the cloud textures are known (`set_sky_textures`); until then `pipeline_sky` paints the
    /// analytic sky over the whole screen.
    dome: Option<SkyDome>,
    cloud_scroll: crate::sky::CloudScroll,
    post: PostFx,
    hud: crate::hud::Hud,
    hud_shapes: Vec<crate::hud::HudShape>,
    ubl: wgpu::BindGroupLayout,
    ttex_layout: wgpu::BindGroupLayout,
    techniques: HashMap<u64, TechEntry>,
    tech_black: wgpu::TextureView,
    glass_fracture: Option<wgpu::TextureView>,
    /// `g_verletOffsets` of meshes that are not deformed.
    zero_damage: wgpu::Buffer,
    pipeline_shadow: wgpu::RenderPipeline,
    pipeline_shadow_cutout: wgpu::RenderPipeline,
    /// The same for meshes deformed on the GPU while damaged (they bind their technique group, which carries the offsets).
    pipeline_shadow_skinned: wgpu::RenderPipeline,
    pipeline_shadow_skinned_cutout: wgpu::RenderPipeline,
    shadow_view: wgpu::TextureView,
    shadow_bgs: Vec<wgpu::BindGroup>,
    shadow_ubufs: Vec<wgpu::Buffer>,
    /// Shadow casters per cascade for the next frame (see `set_shadow_casters`).
    shadow_draws: Option<[DrawList; 3]>,
    /// Reflection-cube faces to draw after the next frame's passes, in the same submission (see `queue_env_face`).
    env_pending: Vec<(usize, glam::Vec3, DrawList)>,
    /// Per reflection face: its own uniforms, light block and frame bind group, so several faces fit in one submission.
    env_frames: Vec<(wgpu::Buffer, wgpu::Buffer, wgpu::BindGroup)>,
    mask: MaskPass,
    /// The cars, for the next frame's motion-blur mask (see `set_blur_casters`).
    blur_draws: Option<DrawList>,
    uniform_buf: wgpu::Buffer,
    light_buf: wgpu::Buffer,
    uniform_bg: wgpu::BindGroup,
    env_cube: EnvCube,
    /// The shadow cascades of the last camera frame (the shadow map in memory belongs to them).
    last_cascades: [lighting::ShadowCascade; 3],
    /// Time-of-day environment the world is lit by (see `lighting`).
    env: Keyframe,
    time_of_day: f32,
    eye: glam::Vec3,
    post_settings: PostSettings,
    prev_view_proj: Option<glam::Mat4>,
    gpu_timer: Option<crate::gpu_timer::GpuTimer>,
    /// CPU milliseconds the last `render` spent acquiring the frame, encoding and submitting it, and presenting it.
    pub cpu_ms: [f32; 3],
    /// CPU milliseconds of the last `draw`: packing and uploads, shadow pass, scene pass, post-fx, finish, submit.
    pub draw_ms: [f32; 6],
    /// Draw calls of the last `draw`: the camera's, then each shadow cascade's.
    pub draw_counts: [usize; 4],
    tex_layout: wgpu::BindGroupLayout,
    sampler: wgpu::Sampler,
    missing: wgpu::TextureView,
    textures: HashMap<u64, wgpu::TextureView>,
    /// Format and GPU bytes of each texture from `add_texture_levels`, and their sum.
    texture_sizes: HashMap<u64, (TexelFormat, u64)>,
    texture_bytes: u64,
    meshes: Vec<Option<GpuMesh>>,
    free_meshes: Vec<usize>,
    pages: Vec<MeshPage>,
    bind_cache: HashMap<BindKey, SharedBind>,
    next_bind_id: u32,
    /// Bytes written to the GPU (buffer writes and new buffers and textures), triangles and instances drawn, since the
    /// profiler last took them (`take_frame_stats`).
    stat_upload_bytes: std::cell::Cell<u64>,
    /// the same bytes by source: textures, new meshes, rewritten vertices, instance matrices (`UPLOAD_*`)
    stat_upload_split: std::cell::Cell<[u64; 4]>,
    stat_triangles: std::cell::Cell<u64>,
    stat_instances: std::cell::Cell<u64>,
    /// Technique pipelines built so far, and the milliseconds spent building them (shader compilation).
    pub pipeline_builds: std::cell::Cell<u32>,
    pub pipeline_ms: std::cell::Cell<f64>,
    compiler: PipelineCompiler,
    async_pipelines: bool,
    instance_buf: wgpu::Buffer,
    instance_capacity: u64,
    /// Instances drawn in the last frame (for statistics).
    pub last_instances: usize,
    pub last_draws: usize,
}

/// Bindings, the `Light` block and the sky model: shared by the legacy scene shader and every technique module.
pub(crate) const FRAME_WGSL: &str = r#"
struct U { view_proj: mat4x4<f32>, params: vec4<f32> };
@group(0) @binding(0) var<uniform> u: U;
// Per-frame time-of-day lighting; mirrors `lighting::LightFrame`.
struct Light {
    inv_vp: mat4x4<f32>, eye: vec4<f32>, key_dir: vec4<f32>, key_col: vec4<f32>, key_spec: vec4<f32>,
    qa0: vec4<f32>, qa1: vec4<f32>, qa2: vec4<f32>, qa3: vec4<f32>,
    qb0: vec4<f32>, qb1: vec4<f32>, qb2: vec4<f32>, qb3: vec4<f32>,
    fog_col: vec4<f32>, sc_coeffs: vec4<f32>,
    sky_top: vec4<f32>, sky_hor: vec4<f32>, sky_sun: vec4<f32>, sky_bleed: vec4<f32>,
    sm0: mat4x4<f32>, sm1: mat4x4<f32>, sm2: mat4x4<f32>, sh_c1: vec4<f32>, sh_c2: vec4<f32>, vp_zw: vec4<f32>,
    cloud_lite: vec4<f32>, cloud_dark: vec4<f32>, cloud_density: vec4<f32>, cloud_feather: vec4<f32>, cloud_opacity: vec4<f32>,
    cloud_uv: vec4<f32>, dome_ranges: vec4<f32>, look: vec4<f32>, look2: vec4<f32>, look3: vec4<f32>,
};
@group(0) @binding(1) var<uniform> lt: Light;
@group(0) @binding(2) var shadow_tex: texture_depth_2d;
@group(0) @binding(3) var shadow_samp: sampler_comparison;
// pow with the console CRT's x^0 = 1 and no undefined cases
fn spow(x: f32, y: f32) -> f32 { if (y == 0.0) { return 1.0; } return pow(max(x, 1e-12), y); }
// `lighting::Look::linear_light` (lt.look2.x): decode a stored (gamma) colour to linear, and encode a lit linear colour
// back. Lit colours carry the white level w (lt.key_dir.w), so the encode is w * (x / w)^(1/2.2): one light times one
// texel gives back exactly the retail value. Alpha is never converted. Both are the identity when the flag is off.
// col_dec_t / _v / _k: textures, vertex colours, constants; each is also gated by its lt.look2 lane
fn col_dec_t(c: vec4<f32>) -> vec4<f32> { if (lt.look2.y < 0.5) { return c; } return col_dec(c); }
fn col_dec_v(c: vec4<f32>) -> vec4<f32> { if (lt.look2.z < 0.5) { return c; } return col_dec(c); }
fn col_dec_k(c: vec4<f32>) -> vec4<f32> { if (lt.look2.w < 0.5) { return c; } return col_dec(c); }
fn col_dec(c: vec4<f32>) -> vec4<f32> {
    if (lt.look2.x < 0.5) { return c; }
    return vec4<f32>(pow(max(c.rgb, vec3<f32>(0.0)), vec3<f32>(2.2)), c.a);
}
fn col_enc(c: vec4<f32>) -> vec4<f32> {
    if (lt.look2.x < 0.5) { return c; }
    let w = lt.key_dir.w;
    return vec4<f32>(w * pow(max(c.rgb, vec3<f32>(0.0)) / w, vec3<f32>(1.0 / 2.2)), c.a);
}
fn col_enc_unit(c: vec3<f32>) -> vec3<f32> {
    if (lt.look2.x < 0.5) { return c; }
    return pow(max(c, vec3<f32>(0.0)), vec3<f32>(1.0 / 2.2));
}
// `lighting::Look::detail_albedo` / `detail_normal`: the grain layers pulled towards neutral (0.5). For a normal map
// only the tilt lanes move (r, g, a; b is z in the RGB layout), as scaling all three would be renormalized away.
fn detail_albedo(c: vec4<f32>) -> vec4<f32> { return mix(vec4<f32>(0.5), c, lt.look3.x); }
fn detail_normal(c: vec4<f32>) -> vec4<f32> {
    let k = lt.look3.y;
    return vec4<f32>(mix(0.5, c.r, k), mix(0.5, c.g, k), c.b, mix(0.5, c.a, k));
}
// Every shadow-map lookup (`lighting::Look`): 2x2 PCF of the linear-filtered compare when look.xy is set, which spans
// about 3x3 texels and softens the hard retail edge, then the floor (look.z) the key light keeps in shadow.
fn shadow_cmp(uv: vec2<f32>, depth: f32) -> f32 {
    var f: f32;
    if (lt.look.x > 0.0) {
        let o = lt.look.xy;
        f = 0.25 * (textureSampleCompareLevel(shadow_tex, shadow_samp, uv + vec2<f32>(-o.x, -o.y), depth)
            + textureSampleCompareLevel(shadow_tex, shadow_samp, uv + vec2<f32>(o.x, -o.y), depth)
            + textureSampleCompareLevel(shadow_tex, shadow_samp, uv + vec2<f32>(-o.x, o.y), depth)
            + textureSampleCompareLevel(shadow_tex, shadow_samp, uv + vec2<f32>(o.x, o.y), depth));
    } else {
        f = textureSampleCompareLevel(shadow_tex, shadow_samp, uv, depth);
    }
    return mix(lt.look.z, 1.0, f);
}
// ComputeSkyColour: the analytic sky for one direction; sun_dir points towards the sun.
fn sky_col(top: vec4<f32>, hor: vec4<f32>, sun: vec4<f32>, bleed: vec4<f32>, sun_dir: vec3<f32>, dir: vec3<f32>) -> vec3<f32> {
    let prod = length(sun_dir.xz) * length(dir.xz);
    var cos_az = 0.0;
    if (prod >= 0.001) { cos_az = dot(dir.xz, sun_dir.xz) / prod; }
    let hor_bleed = spow((cos_az + 1.0) * 0.5, bleed.y);
    let hor_pow = hor.w * (1.0 + bleed.x * (1.0 - sun_dir.y) * hor_bleed);
    let top_blend = spow(max(dir.y, 0.0), hor_pow);
    let d = dot(sun_dir, dir);
    let ds = max(d, 0.0);
    let dark = top.w * ((d + 1.0) * 0.5) + (1.0 - top.w);
    var c = mix(hor.xyz, sun.xyz, spow(ds, bleed.z));
    c = mix(c, top.xyz, top_blend);
    c = mix(c, sun.xyz, spow(ds, sun.w));
    return c * dark;
}
"#;

const SHADER_BODY: &str = r#"
// ComputeIrradianceFast (retail world shaders): quadric form of the irradiance matrices, saturated.
fn compute_irradiance(n: vec3<f32>) -> vec3<f32> {
    let nx = vec4<f32>(n, n.x * n.x);
    let ny = vec4<f32>(n.x * n.y, n.y * n.z, n.z * n.x, n.y * n.y);
    var r = lt.qa0.xyz;
    r += vec3<f32>(dot(lt.qa1, nx), dot(lt.qa2, nx), dot(lt.qa3, nx));
    r += vec3<f32>(dot(lt.qb0, ny), dot(lt.qb1, ny), dot(lt.qb2, ny));
    return saturate(r);
}
// CalculateScattering: pow(saturate(d * x - y), z) * w
fn calc_scattering(d: f32) -> f32 {
    let f = clamp(d * lt.sc_coeffs.x - lt.sc_coeffs.y, 0.0, 1.0);
    return spow(f, lt.sc_coeffs.z) * lt.sc_coeffs.w;
}
// CalcShadowFactor3CSM (retail): pick the cascade by eye depth, compare, fade with distance.
fn calc_shadow_factor(sp0: vec4<f32>, sp1: vec4<f32>, ndl: f32) -> f32 {
    let p0 = sp0.xyz;
    let p1 = vec3<f32>(sp1.xy, sp0.z);
    let p2 = vec3<f32>(sp1.zw, sp0.z);
    var p12 = p2;
    if (sp0.w < lt.sh_c1.y) { p12 = p1; }
    var tc = p12;
    if (sp0.w < lt.sh_c1.x) { tc = p0; }
    let factor = shadow_cmp(tc.xy, tc.z);
    let cutoff = saturate((ndl - 0.25) * 20.0);
    let fade = saturate(lt.sh_c1.w - sp0.w * lt.sh_c2.w);
    return (factor * cutoff) * fade + 1.0 - fade;
}
// The retail Default technique's lighting: (indirect + key * saturate(N.L) * shadow) * materialDiffuse,
// plus the specular term (reflection vector against the key light, specular texture .g) when the
// material has one.
fn surface(i: VOut, albedo_stored: vec3<f32>) -> vec3<f32> {
    let albedo = col_dec(vec4<f32>(albedo_stored, 1.0)).rgb;
    var shadow = 1.0;
    if (mt.spec.w > 0.5) { shadow = calc_shadow_factor(i.sp0, i.sp1, i.ind.w); }
    let direct = saturate(i.ind.w) * shadow;
    let light = (i.ind.xyz + lt.key_col.xyz * direct) * mt.diffuse.xyz;
    var colour = albedo * light;
    if (mt.spec.z > 0.5) {
        let spec_tex = textureSample(tex2, samp, i.uv).g;
        let r = normalize(i.rf.xyz);
        let rdl = saturate(dot(r, -lt.key_dir.xyz));
        colour += lt.key_spec.xyz * (mt.spec.x * spow(rdl, mt.spec.y)) * spec_tex * shadow;
    }
    return col_enc(vec4<f32>(colour, 1.0)).rgb;
}
fn apply_fog(c: vec3<f32>, fog: f32) -> vec3<f32> {
    return mix(c, col_enc(vec4<f32>(lt.fog_col.xyz, 1.0)).rgb, fog);
}
@group(1) @binding(0) var tex: texture_2d<f32>;
@group(1) @binding(1) var samp: sampler;
@group(1) @binding(2) var tex2: texture_2d<f32>;
struct Mat { diffuse: vec4<f32>, spec: vec4<f32> };
@group(1) @binding(3) var<uniform> mt: Mat;
struct VOut { @builtin(position) p: vec4<f32>, @location(0) n: vec3<f32>, @location(1) uv: vec2<f32>, @location(2) col: vec4<f32>, @location(3) ind: vec4<f32>, @location(4) rf: vec4<f32>, @location(5) sp0: vec4<f32>, @location(6) sp1: vec4<f32> };
@vertex fn vs(
    @location(0) pos: vec3<f32>, @location(1) n: vec3<f32>, @location(2) uv: vec2<f32>, @location(3) col: vec4<f32>,
    @location(4) m0: vec4<f32>, @location(5) m1: vec4<f32>, @location(6) m2: vec4<f32>, @location(7) m3: vec4<f32>,
) -> VOut {
    let model = mat4x4<f32>(m0, m1, m2, m3);
    var o: VOut;
    let world = model * vec4<f32>(pos, 1.0);
    o.p = u.view_proj * world;
    o.n = (model * vec4<f32>(n, 0.0)).xyz;
    o.uv = uv;
    o.col = col;
    let wn = normalize(o.n);
    o.n = wn;
    // retail VS_Main: indirect colour + N.L per vertex, fog from the eye distance
    o.ind = vec4<f32>(compute_irradiance(wn), dot(wn, -lt.key_dir.xyz));
    let e2v = lt.eye.xyz - world.xyz;
    o.rf = vec4<f32>(wn * (2.0 * dot(e2v, wn)) - e2v, calc_scattering(length(e2v)));
    // shadow-map positions of all three cascades; the cascade is chosen per pixel from the eye depth in .w
    let p3 = vec4<f32>(world.xyz, 1.0);
    let a0 = (lt.sm0 * p3).xyz;
    let a1 = (lt.sm1 * p3).xyz;
    let a2 = (lt.sm2 * p3).xyz;
    o.sp0 = vec4<f32>(a0, o.p.w);
    o.sp1 = vec4<f32>(a1.xy, a2.xy);
    return o;
}
fn shade(i: VOut, cutout: bool) -> vec4<f32> {
    let n = normalize(i.n);
    if (u.params.x < 0.5) { return vec4<f32>(apply_fog(surface(i, vec3<f32>(0.75)), i.rf.w), 1.0); }
    if (u.params.x < 1.5) { return vec4<f32>(n * 0.5 + 0.5, 1.0); }
    let c = textureSample(tex, samp, i.uv);
    if (cutout && c.a < 0.5) { discard; }
    var tint = vec3<f32>(1.0);
    if (u.params.y > 0.5) { tint = i.col.rgb; }
    return vec4<f32>(apply_fog(surface(i, c.rgb * tint), i.rf.w), 1.0);
}
fn shade_blend(i: VOut) -> vec4<f32> {
    let n = normalize(i.n);
    let c = textureSample(tex, samp, i.uv);
    if (u.params.x < 1.5) { discard; }
    if (c.a < 0.01) { discard; }
    var tint = vec3<f32>(1.0);
    if (u.params.y > 0.5) { tint = i.col.rgb; }
    return vec4<f32>(apply_fog(surface(i, c.rgb * tint), i.rf.w), c.a);
}
@group(2) @binding(0) var particle_scene_depth: texture_depth_2d;
// Soft intersections in view-space metres, without moving the particle away from its emitter.
@fragment fn fs_particle(i: VOut) -> @location(0) vec4<f32> {
    let c = textureSample(tex, samp, i.uv);
    let scene_z = textureLoad(particle_scene_depth, vec2<i32>(i.p.xy), 0);
    let scene_distance = lt.vp_zw.y / (scene_z - lt.vp_zw.x);
    let particle_distance = lt.vp_zw.y / (i.p.z - lt.vp_zw.x);
    let fade = clamp((scene_distance - particle_distance) / 0.15, 0.0, 1.0);
    let alpha = c.a * i.col.a * fade;
    if (alpha < 0.002) { discard; }
    return vec4<f32>(c.rgb * i.col.rgb, alpha);
}
// Effect shading (tyre marks, particles): vertex colour and alpha times the texture, no lighting.
@fragment fn fs_fx(i: VOut) -> @location(0) vec4<f32> {
    let c = textureSample(tex, samp, i.uv);
    let a = c.a * i.col.a;
    if (a < 0.002) { discard; }
    return vec4<f32>(c.rgb * i.col.rgb, a);
}
fn shade_detail(i: VOut, cutout: bool) -> vec4<f32> {
    if (u.params.x < 1.5) { return shade(i, cutout); }
    let n = normalize(i.n);
    let c = textureSample(tex, samp, i.uv);
    if (cutout && c.a < 0.5) { discard; }
    var rgb = c.rgb;
    if (u.params.x < 2.5) { rgb = rgb * textureSample(tex2, samp, i.uv * 12.0).rgb * 2.0; }
    var tint = vec3<f32>(1.0);
    if (u.params.y > 0.5) { tint = i.col.rgb; }
    return vec4<f32>(apply_fog(surface(i, rgb * tint), i.rf.w), 1.0);
}
@fragment fn fs_detail(i: VOut) -> @location(0) vec4<f32> { return shade_detail(i, false); }
@fragment fn fs_detail_cutout(i: VOut) -> @location(0) vec4<f32> { return shade_detail(i, true); }
fn shade_tint(i: VOut) -> vec4<f32> {
    let c = textureSample(tex, samp, i.uv);
    return vec4<f32>(mix(vec3<f32>(1.0), i.col.rgb, c.a), 1.0);
}
@fragment fn fs_blend(i: VOut) -> @location(0) vec4<f32> { return shade_blend(i); }
@fragment fn fs_tint(i: VOut) -> @location(0) vec4<f32> { return shade_tint(i); }
@fragment fn fs(i: VOut) -> @location(0) vec4<f32> { return shade(i, false); }
@fragment fn fs_cutout(i: VOut) -> @location(0) vec4<f32> { return shade(i, true); }

// Sky: one full-screen triangle on the far plane; the view ray comes from the inverse view-projection.
struct SkyOut { @builtin(position) p: vec4<f32>, @location(0) ndc: vec2<f32> };
@vertex fn vs_sky(@builtin(vertex_index) vi: u32) -> SkyOut {
    var o: SkyOut;
    let xy = vec2<f32>(f32((vi << 1u) & 2u), f32(vi & 2u));
    o.p = vec4<f32>(xy * 2.0 - 1.0, 1.0, 1.0);
    o.ndc = xy * 2.0 - 1.0;
    return o;
}
@fragment fn fs_sky(i: SkyOut) -> @location(0) vec4<f32> {
    let far = lt.inv_vp * vec4<f32>(i.ndc, 1.0, 1.0);
    let dir = normalize(far.xyz / far.w - lt.eye.xyz);
    return vec4<f32>(col_enc_unit(sky_col(lt.sky_top, lt.sky_hor, lt.sky_sun, lt.sky_bleed, -lt.key_dir.xyz, dir)) * lt.key_dir.w, 1.0);
}
"#;

const SHADOW_SHADER: &str = r#"
struct S { vp: mat4x4<f32> };
@group(0) @binding(0) var<uniform> sh: S;
@group(1) @binding(0) var tex: texture_2d<f32>;
@group(1) @binding(1) var samp: sampler;
struct VO { @builtin(position) p: vec4<f32>, @location(0) uv: vec2<f32> };
@vertex fn vs(
    @location(0) pos: vec3<f32>, @location(2) uv: vec2<f32>,
    @location(4) m0: vec4<f32>, @location(5) m1: vec4<f32>, @location(6) m2: vec4<f32>, @location(7) m3: vec4<f32>,
) -> VO {
    var o: VO;
    o.p = sh.vp * (mat4x4<f32>(m0, m1, m2, m3) * vec4<f32>(pos, 1.0));
    o.uv = uv;
    return o;
}
@fragment fn fs_cutout(i: VO) {
    if (textureSample(tex, samp, i.uv).a < 0.5) { discard; }
}
// the motion-blur mask: only the alpha lane is written, through a blend that takes it from the blend constant
@fragment fn fs_mask() -> @location(0) vec4<f32> { return vec4<f32>(1.0); }
"#;

/// The shadow depth pass for meshes deformed on the GPU: the retail `ZOnlyVehicleSkinned` vertex program moves each
/// vertex by its two skin points' offsets (`g_verletOffsets`, the mesh's `Damaged` bind group) before projecting it.
const SHADOW_SKINNED_SHADER: &str = r#"
struct S { vp: mat4x4<f32> };
@group(0) @binding(0) var<uniform> sh: S;
@group(1) @binding(0) var t0: texture_2d<f32>;
@group(1) @binding(7) var tsamp: sampler;
@group(1) @binding(9) var<uniform> verlet: array<vec4<f32>, 128>;
struct VO { @builtin(position) p: vec4<f32>, @location(0) uv: vec2<f32> };
@vertex fn vs(
    @location(0) pos: vec3<f32>, @location(2) uv: vec2<f32>,
    @location(4) m0: vec4<f32>, @location(5) m1: vec4<f32>, @location(6) m2: vec4<f32>, @location(7) m3: vec4<f32>,
    @location(10) bone: vec4<u32>, @location(11) bone_w: vec4<f32>,
) -> VO {
    var o: VO;
    let moved = pos + verlet[min(bone.x, 127u)].xyz * bone_w.x + verlet[min(bone.y, 127u)].xyz * bone_w.y;
    o.p = sh.vp * (mat4x4<f32>(m0, m1, m2, m3) * vec4<f32>(moved, 1.0));
    o.uv = uv;
    return o;
}
@fragment fn fs_cutout(i: VO) {
    if (textureSample(t0, tsamp, i.uv).a < 0.5) { discard; }
}
@fragment fn fs_mask() -> @location(0) vec4<f32> { return vec4<f32>(1.0); }
"#;

/// A full-screen triangle that the mask pass writes the world's blur amount with.
const MASK_FULLSCREEN_SHADER: &str = r#"
@vertex fn vs(@builtin(vertex_index) vi: u32) -> @builtin(position) vec4<f32> {
    let xy = vec2<f32>(f32((vi << 1u) & 2u), f32(vi & 2u));
    return vec4<f32>(xy * 2.0 - 1.0, 0.0, 1.0);
}
@fragment fn fs_mask() -> @location(0) vec4<f32> { return vec4<f32>(1.0); }
"#;

/// The motion-blur mask pass: before the post-fx, the scene target's alpha lane is stamped with how strongly each
/// pixel is streaked, the world's amount everywhere and the cars' amount on the cars (as the console does with the
/// stencil buffer). The cars are drawn again position-only against the scene's depth, with the camera's matrix.
struct MaskPass {
    all: wgpu::RenderPipeline,
    cars: wgpu::RenderPipeline,
    cars_skinned: wgpu::RenderPipeline,
    vp_buf: wgpu::Buffer,
    vp_bg: wgpu::BindGroup,
}

impl Scene {
    pub fn new(r: &Renderer) -> Self {
        let d = &r.device;
        let uniform_buf = d.create_buffer(&wgpu::BufferDescriptor {
            label: Some("uniforms"),
            size: std::mem::size_of::<Uniforms>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let ubl = d.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("u_layout"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::VERTEX | wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::VERTEX | wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 2,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Depth,
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 3,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Comparison),
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 4,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::Cube,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 5,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
            ],
        });
        let (env_cube, env_cube_view, env_dummy_view) = create_env_cube(d);
        let env_sampler = d.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("env_cube_sampler"),
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            address_mode_w: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            ..Default::default()
        });
        let shadow_view = d
            .create_texture(&wgpu::TextureDescriptor {
                label: Some("shadow_map"),
                size: wgpu::Extent3d {
                    width: lighting::shadow_dims().0,
                    height: lighting::shadow_dims().1 * 3,
                    depth_or_array_layers: 1,
                },
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format: DEPTH_FORMAT,
                usage: wgpu::TextureUsages::RENDER_ATTACHMENT
                    | wgpu::TextureUsages::TEXTURE_BINDING,
                view_formats: &[],
            })
            .create_view(&Default::default());
        let shadow_sampler = d.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("shadow_cmp"),
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            compare: Some(wgpu::CompareFunction::LessEqual),
            ..Default::default()
        });
        let light_buf = d.create_buffer(&wgpu::BufferDescriptor {
            label: Some("light"),
            size: std::mem::size_of::<LightFrame>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let frame_group_of = |uniforms: &wgpu::Buffer,
                              light: &wgpu::Buffer,
                              cube: &wgpu::TextureView,
                              label: &str| {
            d.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some(label),
                layout: &ubl,
                entries: &[
                    wgpu::BindGroupEntry {
                        binding: 0,
                        resource: uniforms.as_entire_binding(),
                    },
                    wgpu::BindGroupEntry {
                        binding: 1,
                        resource: light.as_entire_binding(),
                    },
                    wgpu::BindGroupEntry {
                        binding: 2,
                        resource: wgpu::BindingResource::TextureView(&shadow_view),
                    },
                    wgpu::BindGroupEntry {
                        binding: 3,
                        resource: wgpu::BindingResource::Sampler(&shadow_sampler),
                    },
                    wgpu::BindGroupEntry {
                        binding: 4,
                        resource: wgpu::BindingResource::TextureView(cube),
                    },
                    wgpu::BindGroupEntry {
                        binding: 5,
                        resource: wgpu::BindingResource::Sampler(&env_sampler),
                    },
                ],
            })
        };
        let uniform_bg = frame_group_of(&uniform_buf, &light_buf, &env_cube_view, "u_bg");
        // while a cube face is rendered into, the cube itself cannot also be bound for reading: those passes read a black one
        let env_frames = (0..6)
            .map(|_| {
                let buffer = |label: &str, size: usize| {
                    d.create_buffer(&wgpu::BufferDescriptor {
                        label: Some(label),
                        size: size as u64,
                        usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
                        mapped_at_creation: false,
                    })
                };
                let u = buffer("env_uniforms", std::mem::size_of::<Uniforms>());
                let l = buffer("env_light", std::mem::size_of::<LightFrame>());
                let g = frame_group_of(&u, &l, &env_dummy_view, "u_bg_env_face");
                (u, l, g)
            })
            .collect();
        let tex_layout = d.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("tex_layout"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 2,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 3,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
            ],
        });
        let ttex_layout = d.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("technique_tex_layout"),
            entries: &[
                (0..TECH_TEXTURES as u32)
                    .map(|b| wgpu::BindGroupLayoutEntry {
                        binding: b,
                        visibility: wgpu::ShaderStages::FRAGMENT,
                        ty: wgpu::BindingType::Texture {
                            sample_type: wgpu::TextureSampleType::Float { filterable: true },
                            view_dimension: wgpu::TextureViewDimension::D2,
                            multisampled: false,
                        },
                        count: None,
                    })
                    .collect::<Vec<_>>(),
                vec![
                    wgpu::BindGroupLayoutEntry {
                        binding: TECH_TEXTURES as u32,
                        visibility: wgpu::ShaderStages::FRAGMENT,
                        ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                        count: None,
                    },
                    wgpu::BindGroupLayoutEntry {
                        binding: TECH_TEXTURES as u32 + 1,
                        visibility: wgpu::ShaderStages::VERTEX | wgpu::ShaderStages::FRAGMENT,
                        ty: wgpu::BindingType::Buffer {
                            ty: wgpu::BufferBindingType::Uniform,
                            has_dynamic_offset: false,
                            min_binding_size: None,
                        },
                        count: None,
                    },
                    wgpu::BindGroupLayoutEntry {
                        binding: 10,
                        visibility: wgpu::ShaderStages::FRAGMENT,
                        ty: wgpu::BindingType::Texture {
                            sample_type: wgpu::TextureSampleType::Float { filterable: true },
                            view_dimension: wgpu::TextureViewDimension::D2,
                            multisampled: false,
                        },
                        count: None,
                    },
                    wgpu::BindGroupLayoutEntry {
                        binding: TECH_TEXTURES as u32 + 2,
                        visibility: wgpu::ShaderStages::VERTEX,
                        ty: wgpu::BindingType::Buffer {
                            ty: wgpu::BufferBindingType::Uniform,
                            has_dynamic_offset: false,
                            min_binding_size: None,
                        },
                        count: None,
                    },
                ],
            ]
            .concat(),
        });
        let module = d.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("scene"),
            source: wgpu::ShaderSource::Wgsl(format!("{FRAME_WGSL}{SHADER_BODY}").into()),
        });
        let pl = d.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("scene_pl"),
            bind_group_layouts: &[&ubl, &tex_layout],
            push_constant_ranges: &[],
        });
        let particle_depth_layout = d.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("particle_depth_layout"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Texture {
                    sample_type: wgpu::TextureSampleType::Depth,
                    view_dimension: wgpu::TextureViewDimension::D2,
                    multisampled: false,
                },
                count: None,
            }],
        });
        let particle_pl = d.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("particle_pl"),
            bind_group_layouts: &[&ubl, &tex_layout, &particle_depth_layout],
            push_constant_ranges: &[],
        });
        let vattrs = wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Float32x2, 3 => Unorm8x4, 8 => Float32x2, 9 => Float32x3, 10 => Uint8x4, 11 => Unorm8x4];
        let iattrs = wgpu::vertex_attr_array![4 => Float32x4, 5 => Float32x4, 6 => Float32x4, 7 => Float32x4];
        let make_pipeline_over =
            |fs_entry: &str, blend: bool, state: Option<wgpu::BlendState>, over: bool| {
                d.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                    label: Some("scene"),
                    layout: Some(if fs_entry == "fs_particle" {
                        &particle_pl
                    } else {
                        &pl
                    }),
                    vertex: wgpu::VertexState {
                        module: &module,
                        entry_point: Some("vs"),
                        compilation_options: Default::default(),
                        buffers: &[
                            wgpu::VertexBufferLayout {
                                array_stride: std::mem::size_of::<Vertex>() as u64,
                                step_mode: wgpu::VertexStepMode::Vertex,
                                attributes: &vattrs,
                            },
                            wgpu::VertexBufferLayout {
                                array_stride: 64,
                                step_mode: wgpu::VertexStepMode::Instance,
                                attributes: &iattrs,
                            },
                        ],
                    },
                    fragment: Some(wgpu::FragmentState {
                        module: &module,
                        entry_point: Some(fs_entry),
                        compilation_options: Default::default(),
                        targets: &[Some(wgpu::ColorTargetState {
                            format: HDR_FORMAT,
                            blend: state,
                            write_mask: wgpu::ColorWrites::ALL,
                        })],
                    }),
                    // Winding is not established yet, so draw both sides.
                    primitive: wgpu::PrimitiveState {
                        cull_mode: None,
                        ..Default::default()
                    },
                    depth_stencil: (fs_entry != "fs_particle").then_some(wgpu::DepthStencilState {
                        format: DEPTH_FORMAT,
                        depth_write_enabled: !blend,
                        depth_compare: if over {
                            wgpu::CompareFunction::Always
                        } else {
                            wgpu::CompareFunction::Less
                        },
                        stencil: Default::default(),
                        bias: if blend && fs_entry != "fs_tint" {
                            wgpu::DepthBiasState {
                                constant: -8,
                                slope_scale: -2.0,
                                clamp: 0.0,
                            }
                        } else {
                            Default::default()
                        },
                    }),
                    multisample: Default::default(),
                    multiview: None,
                    cache: None,
                })
            };
        let make_pipeline_with = |fs_entry: &str, blend: bool, state: Option<wgpu::BlendState>| {
            make_pipeline_over(fs_entry, blend, state, false)
        };
        let make_pipeline = |fs_entry: &str, blend: bool| {
            make_pipeline_with(
                fs_entry,
                blend,
                if blend {
                    Some(wgpu::BlendState::ALPHA_BLENDING)
                } else {
                    None
                },
            )
        };
        // result = destination x source colour
        let multiply = wgpu::BlendState {
            color: wgpu::BlendComponent {
                src_factor: wgpu::BlendFactor::Zero,
                dst_factor: wgpu::BlendFactor::Src,
                operation: wgpu::BlendOperation::Add,
            },
            alpha: wgpu::BlendComponent {
                src_factor: wgpu::BlendFactor::Zero,
                dst_factor: wgpu::BlendFactor::One,
                operation: wgpu::BlendOperation::Add,
            },
        };
        let pipeline_tint = make_pipeline_with("fs_tint", true, Some(multiply));
        let pipeline = make_pipeline("fs", false);
        let pipeline_cutout = make_pipeline("fs_cutout", false);
        let pipeline_blend = make_pipeline("fs_blend", true);
        let add = wgpu::BlendState {
            color: wgpu::BlendComponent {
                src_factor: wgpu::BlendFactor::SrcAlpha,
                dst_factor: wgpu::BlendFactor::One,
                operation: wgpu::BlendOperation::Add,
            },
            alpha: wgpu::BlendComponent {
                src_factor: wgpu::BlendFactor::Zero,
                dst_factor: wgpu::BlendFactor::One,
                operation: wgpu::BlendOperation::Add,
            },
        };
        let pipeline_add = make_pipeline_with("fs_fx", true, Some(add));
        let pipeline_fx = make_pipeline_with("fs_fx", true, Some(wgpu::BlendState::ALPHA_BLENDING));
        let pipeline_particle_add = make_pipeline_with("fs_particle", true, Some(add));
        let pipeline_particle_alpha =
            make_pipeline_with("fs_particle", true, Some(wgpu::BlendState::ALPHA_BLENDING));
        let pipeline_detail = make_pipeline("fs_detail", false);
        let pipeline_detail_cutout = make_pipeline("fs_detail_cutout", false);
        let sky_pl = d.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("sky_pl"),
            bind_group_layouts: &[&ubl],
            push_constant_ranges: &[],
        });
        let pipeline_sky = d.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("sky"),
            layout: Some(&sky_pl),
            vertex: wgpu::VertexState {
                module: &module,
                entry_point: Some("vs_sky"),
                compilation_options: Default::default(),
                buffers: &[],
            },
            fragment: Some(wgpu::FragmentState {
                module: &module,
                entry_point: Some("fs_sky"),
                compilation_options: Default::default(),
                targets: &[Some(wgpu::ColorTargetState {
                    format: HDR_FORMAT,
                    blend: None,
                    write_mask: wgpu::ColorWrites::ALL,
                })],
            }),
            primitive: Default::default(),
            depth_stencil: Some(wgpu::DepthStencilState {
                format: DEPTH_FORMAT,
                depth_write_enabled: false,
                depth_compare: wgpu::CompareFunction::Always,
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: Default::default(),
            multiview: None,
            cache: None,
        });
        // ---- shadow depth pass: one pipeline for opaque casters, one that alpha-tests foliage and fences
        let shadow_module = d.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("shadow"),
            source: wgpu::ShaderSource::Wgsl(SHADOW_SHADER.into()),
        });
        let shadow_ubl = d.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("shadow_u_layout"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            }],
        });
        let shadow_ubufs: Vec<wgpu::Buffer> = (0..3)
            .map(|_| {
                d.create_buffer(&wgpu::BufferDescriptor {
                    label: Some("shadow_vp"),
                    size: 64,
                    usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
                    mapped_at_creation: false,
                })
            })
            .collect();
        let shadow_bgs: Vec<wgpu::BindGroup> = shadow_ubufs
            .iter()
            .map(|b| {
                d.create_bind_group(&wgpu::BindGroupDescriptor {
                    label: Some("shadow_bg"),
                    layout: &shadow_ubl,
                    entries: &[wgpu::BindGroupEntry {
                        binding: 0,
                        resource: b.as_entire_binding(),
                    }],
                })
            })
            .collect();
        let shadow_pl = d.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("shadow_pl"),
            bind_group_layouts: &[&shadow_ubl],
            push_constant_ranges: &[],
        });
        let shadow_cutout_pl = d.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("shadow_cutout_pl"),
            bind_group_layouts: &[&shadow_ubl, &tex_layout],
            push_constant_ranges: &[],
        });
        let shadow_skinned_module = d.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("shadow_skinned"),
            source: wgpu::ShaderSource::Wgsl(SHADOW_SKINNED_SHADER.into()),
        });
        let shadow_skinned_pl = d.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("shadow_skinned_pl"),
            bind_group_layouts: &[&shadow_ubl, &ttex_layout],
            push_constant_ranges: &[],
        });
        let make_shadow =
            |layout: &wgpu::PipelineLayout, module: &wgpu::ShaderModule, fragment: bool| {
                d.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                    label: Some("shadow"),
                    layout: Some(layout),
                    vertex: wgpu::VertexState {
                        module,
                        entry_point: Some("vs"),
                        compilation_options: Default::default(),
                        buffers: &[
                            wgpu::VertexBufferLayout {
                                array_stride: std::mem::size_of::<Vertex>() as u64,
                                step_mode: wgpu::VertexStepMode::Vertex,
                                attributes: &vattrs,
                            },
                            wgpu::VertexBufferLayout {
                                array_stride: 64,
                                step_mode: wgpu::VertexStepMode::Instance,
                                attributes: &iattrs,
                            },
                        ],
                    },
                    fragment: fragment.then(|| wgpu::FragmentState {
                        module,
                        entry_point: Some("fs_cutout"),
                        compilation_options: Default::default(),
                        targets: &[],
                    }),
                    primitive: wgpu::PrimitiveState {
                        cull_mode: None,
                        ..Default::default()
                    },
                    depth_stencil: Some(wgpu::DepthStencilState {
                        format: DEPTH_FORMAT,
                        depth_write_enabled: true,
                        depth_compare: wgpu::CompareFunction::Less,
                        stencil: Default::default(),
                        // pushes stored depth away from the light to avoid self-shadowing acne
                        bias: wgpu::DepthBiasState {
                            constant: 2,
                            slope_scale: 2.0,
                            clamp: 0.0,
                        },
                    }),
                    multisample: Default::default(),
                    multiview: None,
                    cache: None,
                })
            };
        let pipeline_shadow = make_shadow(&shadow_pl, &shadow_module, false);
        let pipeline_shadow_cutout = make_shadow(&shadow_cutout_pl, &shadow_module, true);
        let pipeline_shadow_skinned =
            make_shadow(&shadow_skinned_pl, &shadow_skinned_module, false);
        let pipeline_shadow_skinned_cutout =
            make_shadow(&shadow_skinned_pl, &shadow_skinned_module, true);
        // ---- the motion-blur mask: alpha-only writes whose value comes from the blend constant
        let mask_target = [Some(wgpu::ColorTargetState {
            format: HDR_FORMAT,
            blend: Some(wgpu::BlendState {
                color: wgpu::BlendComponent::REPLACE,
                alpha: wgpu::BlendComponent {
                    src_factor: wgpu::BlendFactor::Constant,
                    dst_factor: wgpu::BlendFactor::Zero,
                    operation: wgpu::BlendOperation::Add,
                },
            }),
            write_mask: wgpu::ColorWrites::ALPHA,
        })];
        let mask_depth =
            |compare: wgpu::CompareFunction, bias: wgpu::DepthBiasState| wgpu::DepthStencilState {
                format: DEPTH_FORMAT,
                depth_write_enabled: false,
                depth_compare: compare,
                stencil: Default::default(),
                bias,
            };
        let mask_full_module = d.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("mask_fullscreen"),
            source: wgpu::ShaderSource::Wgsl(MASK_FULLSCREEN_SHADER.into()),
        });
        let mask_full_pl = d.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("mask_fullscreen_pl"),
            bind_group_layouts: &[],
            push_constant_ranges: &[],
        });
        let mask_all = d.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("mask_all"),
            layout: Some(&mask_full_pl),
            vertex: wgpu::VertexState {
                module: &mask_full_module,
                entry_point: Some("vs"),
                compilation_options: Default::default(),
                buffers: &[],
            },
            fragment: Some(wgpu::FragmentState {
                module: &mask_full_module,
                entry_point: Some("fs_mask"),
                compilation_options: Default::default(),
                targets: &mask_target,
            }),
            primitive: Default::default(),
            depth_stencil: Some(mask_depth(
                wgpu::CompareFunction::Always,
                Default::default(),
            )),
            multisample: Default::default(),
            multiview: None,
            cache: None,
        });
        let make_mask_cars = |layout: &wgpu::PipelineLayout, module: &wgpu::ShaderModule| {
            d.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some("mask_cars"),
                layout: Some(layout),
                vertex: wgpu::VertexState {
                    module,
                    entry_point: Some("vs"),
                    compilation_options: Default::default(),
                    buffers: &[
                        wgpu::VertexBufferLayout {
                            array_stride: std::mem::size_of::<Vertex>() as u64,
                            step_mode: wgpu::VertexStepMode::Vertex,
                            attributes: &vattrs,
                        },
                        wgpu::VertexBufferLayout {
                            array_stride: 64,
                            step_mode: wgpu::VertexStepMode::Instance,
                            attributes: &iattrs,
                        },
                    ],
                },
                fragment: Some(wgpu::FragmentState {
                    module,
                    entry_point: Some("fs_mask"),
                    compilation_options: Default::default(),
                    targets: &mask_target,
                }),
                primitive: wgpu::PrimitiveState {
                    cull_mode: None,
                    ..Default::default()
                },
                // the car is drawn with a different vertex program than the scene's, so its depth may differ by a few ulps
                depth_stencil: Some(mask_depth(
                    wgpu::CompareFunction::LessEqual,
                    wgpu::DepthBiasState {
                        constant: -16,
                        slope_scale: -2.0,
                        clamp: 0.0,
                    },
                )),
                multisample: Default::default(),
                multiview: None,
                cache: None,
            })
        };
        let mask_vp_buf = d.create_buffer(&wgpu::BufferDescriptor {
            label: Some("mask_vp"),
            size: 64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let mask = MaskPass {
            all: mask_all,
            cars: make_mask_cars(&shadow_pl, &shadow_module),
            cars_skinned: make_mask_cars(&shadow_skinned_pl, &shadow_skinned_module),
            vp_bg: d.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("mask_vp_bg"),
                layout: &shadow_ubl,
                entries: &[wgpu::BindGroupEntry {
                    binding: 0,
                    resource: mask_vp_buf.as_entire_binding(),
                }],
            }),
            vp_buf: mask_vp_buf,
        };
        let sampler = d.create_sampler(&wgpu::SamplerDescriptor {
            address_mode_u: wgpu::AddressMode::Repeat,
            address_mode_v: wgpu::AddressMode::Repeat,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::FilterMode::Linear,
            anisotropy_clamp: 8,
            ..Default::default()
        });
        let missing = upload_texture(
            r,
            &TextureData {
                width: 1,
                height: 1,
                rgba: vec![255, 0, 255, 255],
            },
        );
        let tech_black = upload_texture(
            r,
            &TextureData {
                width: 1,
                height: 1,
                rgba: vec![0, 0, 0, 255],
            },
        );
        let instance_capacity = 1 << 16;
        let instance_buf = new_instance_buffer(d, instance_capacity);
        Scene {
            vertex_colors: true,
            pipeline,
            pipeline_cutout,
            pipeline_blend,
            pipeline_add,
            pipeline_fx,
            pipeline_particle_add,
            pipeline_particle_alpha,
            particle_depth_layout,
            pipeline_tint,
            pipeline_detail,
            pipeline_detail_cutout,
            pipeline_sky,
            dome: None,
            cloud_scroll: Default::default(),
            post: PostFx::new(d, &r.queue, r.config.format),
            hud: crate::hud::Hud::new(d, r.config.format),
            hud_shapes: Vec::new(),
            compiler: PipelineCompiler::spawn(d, &ubl, &ttex_layout, 2),
            async_pipelines: false,
            ubl,
            ttex_layout,
            techniques: HashMap::new(),
            tech_black,
            glass_fracture: None,
            zero_damage: d.create_buffer(&wgpu::BufferDescriptor {
                label: Some("zero_damage"),
                size: (DAMAGE_POINTS * 16) as u64,
                usage: wgpu::BufferUsages::UNIFORM,
                mapped_at_creation: false,
            }),
            pipeline_shadow,
            pipeline_shadow_cutout,
            pipeline_shadow_skinned,
            pipeline_shadow_skinned_cutout,
            shadow_view,
            shadow_bgs,
            shadow_ubufs,
            shadow_draws: None,
            env_pending: Vec::new(),
            env_frames,
            mask,
            blur_draws: None,
            uniform_buf,
            light_buf,
            uniform_bg,
            env_cube,
            last_cascades: [lighting::ShadowCascade {
                view_proj: glam::Mat4::IDENTITY,
                far: 1.0,
            }; 3],
            env: lighting::default_keyframe(),
            time_of_day: lighting::DEFAULT_TIME_OF_DAY,
            eye: glam::Vec3::ZERO,
            post_settings: PostSettings::default(),
            prev_view_proj: None,
            cpu_ms: [0.0; 3],
            draw_ms: [0.0; 6],
            draw_counts: [0; 4],
            gpu_timer: (crate::gpu_timer::requested()
                && d.features().contains(wgpu::Features::TIMESTAMP_QUERY))
            .then(|| crate::gpu_timer::GpuTimer::new(d, &r.queue)),
            tex_layout,
            sampler,
            missing,
            textures: HashMap::new(),
            texture_sizes: HashMap::new(),
            texture_bytes: 0,
            meshes: Vec::new(),
            free_meshes: Vec::new(),
            pages: Vec::new(),
            bind_cache: HashMap::new(),
            next_bind_id: 0,
            stat_upload_bytes: Default::default(),
            stat_upload_split: Default::default(),
            stat_triangles: Default::default(),
            stat_instances: Default::default(),
            pipeline_builds: Default::default(),
            pipeline_ms: Default::default(),
            instance_buf,
            instance_capacity,
            last_instances: 0,
            last_draws: 0,
        }
    }

    /// Sets the time-of-day environment (a blended keyframe and the second of day it is for,
    /// which fixes the sun direction).
    pub fn set_environment(&mut self, env: Keyframe, time_of_day: f32) {
        self.env = env;
        self.time_of_day = time_of_day;
    }

    /// Chooses the post-fx extras (vignette, colour cube, depth of field, motion blur, contrast/brightness).
    pub fn set_post_settings(&mut self, s: PostSettings) {
        self.post_settings = s;
    }

    /// Loads the environment's colour cube (`n`^3 RGB cells, red fastest, then green, then blue).
    pub fn set_colour_cube(&mut self, r: &Renderer, n: u32, rgb: &[u8]) {
        self.post.set_colour_cube(&r.device, &r.queue, n, rgb);
    }

    /// Camera position for the sky and the distance fog; call before drawing each frame.
    pub fn set_eye(&mut self, eye: glam::Vec3) {
        self.eye = eye;
    }

    /// Moves the clouds along the keyframe's wind for a frame of `dt` seconds.
    pub fn advance_clouds(&mut self, dt: f32) {
        self.cloud_scroll.advance(&self.env.clouds, dt);
    }

    /// Switches the sky from the analytic full-screen gradient to the retail dome (`sky`): its programs, both dome
    /// meshes and the two cloud textures (density, then four-quadrant lighting). Fails when the programs do not
    /// translate, in which case the analytic sky stays.
    pub fn set_sky_textures(
        &mut self,
        r: &Renderer,
        density: &TextureData,
        lighting: &TextureData,
    ) -> anyhow::Result<()> {
        let d = &r.device;
        let shader = crate::technique::build(crate::sky::DOME_VS, crate::sky::DOME_PS)?;
        let module = d.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("sky_dome"),
            source: wgpu::ShaderSource::Wgsl(shader.module_source(Variant::Sky).into()),
        });
        let layout = d.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("sky_dome_pl"),
            bind_group_layouts: &[&self.ubl, &self.ttex_layout],
            push_constant_ranges: &[],
        });
        let vattrs = wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Float32x2, 3 => Unorm8x4, 8 => Float32x2, 9 => Float32x3, 10 => Uint8x4, 11 => Unorm8x4];
        let iattrs = wgpu::vertex_attr_array![4 => Float32x4, 5 => Float32x4, 6 => Float32x4, 7 => Float32x4];
        let pipeline = d.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("sky_dome"),
            layout: Some(&layout),
            vertex: wgpu::VertexState {
                module: &module,
                entry_point: Some("tvs"),
                compilation_options: Default::default(),
                buffers: &[
                    wgpu::VertexBufferLayout {
                        array_stride: std::mem::size_of::<Vertex>() as u64,
                        step_mode: wgpu::VertexStepMode::Vertex,
                        attributes: &vattrs,
                    },
                    wgpu::VertexBufferLayout {
                        array_stride: 64,
                        step_mode: wgpu::VertexStepMode::Instance,
                        attributes: &iattrs,
                    },
                ],
            },
            fragment: Some(wgpu::FragmentState {
                module: &module,
                entry_point: Some("tfs"),
                compilation_options: Default::default(),
                targets: &[Some(wgpu::ColorTargetState {
                    format: HDR_FORMAT,
                    blend: None,
                    write_mask: wgpu::ColorWrites::ALL,
                })],
            }),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleStrip,
                strip_index_format: Some(wgpu::IndexFormat::Uint16),
                cull_mode: None,
                ..Default::default()
            },
            // the console's sky pass tests against the opaque scene and writes no depth
            depth_stencil: Some(wgpu::DepthStencilState {
                format: DEPTH_FORMAT,
                depth_write_enabled: false,
                depth_compare: wgpu::CompareFunction::Less,
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: Default::default(),
            multiview: None,
            cache: None,
        });
        let buffers = |(slices, sectors): (usize, usize)| {
            let dome = crate::sky::dome(slices, sectors);
            DomeBuffers {
                vb: d.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                    label: Some("dome_vertices"),
                    contents: bytemuck::cast_slice(&dome.mesh_vertices()),
                    usage: wgpu::BufferUsages::VERTEX,
                }),
                ib: d.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                    label: Some("dome_indices"),
                    contents: bytemuck::cast_slice(&dome.indices),
                    usage: wgpu::BufferUsages::INDEX,
                }),
                count: dome.indices.len() as u32,
            }
        };
        let (density_view, lighting_view) =
            (upload_texture(r, density), upload_texture(r, lighting));
        let mc = d.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("sky_dome_constants"),
            contents: bytemuck::cast_slice(&[[0.0f32; 4]; MAX_MATERIAL_CONSTANTS]),
            usage: wgpu::BufferUsages::UNIFORM,
        });
        let view = |reg: usize| match reg {
            0 => &density_view,
            1 => &lighting_view,
            _ => &self.tech_black,
        };
        let bg = d.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("sky_dome_bg"),
            layout: &self.ttex_layout,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(view(0)),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::TextureView(view(1)),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: wgpu::BindingResource::TextureView(view(2)),
                },
                wgpu::BindGroupEntry {
                    binding: 3,
                    resource: wgpu::BindingResource::TextureView(view(3)),
                },
                wgpu::BindGroupEntry {
                    binding: 4,
                    resource: wgpu::BindingResource::TextureView(view(4)),
                },
                wgpu::BindGroupEntry {
                    binding: 5,
                    resource: wgpu::BindingResource::TextureView(view(5)),
                },
                wgpu::BindGroupEntry {
                    binding: 6,
                    resource: wgpu::BindingResource::TextureView(view(6)),
                },
                wgpu::BindGroupEntry {
                    binding: 7,
                    resource: wgpu::BindingResource::Sampler(&self.sampler),
                },
                wgpu::BindGroupEntry {
                    binding: 8,
                    resource: mc.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 9,
                    resource: self.zero_damage.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 10,
                    resource: wgpu::BindingResource::TextureView(
                        self.glass_fracture.as_ref().unwrap_or(&self.tech_black),
                    ),
                },
            ],
        });
        let identity = glam::Mat4::IDENTITY.to_cols_array();
        let instance = d.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("dome_instance"),
            contents: bytemuck::cast_slice(&identity),
            usage: wgpu::BufferUsages::VERTEX,
        });
        self.dome = Some(SkyDome {
            pipeline,
            main: buffers(crate::sky::MAIN_DOME),
            cube: buffers(crate::sky::CUBE_DOME),
            instance,
            bg,
        });
        Ok(())
    }

    /// Makes a translated retail technique available to meshes (`MeshData::technique == Some(id)`).
    /// `defaults` are the initialisers from the technique's source (used for constants a material lacks).
    pub fn register_technique(
        &mut self,
        id: u64,
        shader: TechniqueShader,
        defaults: BTreeMap<String, [f32; 4]>,
    ) {
        self.techniques.insert(
            id,
            TechEntry {
                shader,
                damaged: None,
                defaults,
                decal_bias: true,
                depth_write: None,
                pipelines: HashMap::new(),
                generation: 0,
                built: Default::default(),
            },
        );
    }

    /// Makes the `Damaged` variant of an already registered technique available: meshes with a `g_verletOffsets` buffer
    /// switch to it while they are damaged (`set_mesh_damage`).
    ///
    /// The damaged shader must have been built with `technique::build_with` from the registered one's constants: both
    /// read one constant buffer per mesh, which then holds the damaged shader's (a superset) in the same slots.
    /// Returns whether it was taken (the technique is registered and the constants line up).
    pub fn register_damaged_technique(&mut self, id: u64, shader: TechniqueShader) -> bool {
        let Some(e) = self.techniques.get_mut(&id) else {
            return false;
        };
        if !shader
            .material_constants
            .starts_with(&e.shader.material_constants)
        {
            return false;
        }
        e.shader.material_constants = shader.material_constants.clone();
        e.damaged = Some(shader);
        true
    }

    /// Draws a registered technique's meshes `metres` further from the eye along the view ray (depth only, so they look
    /// the same): the landscape under the roads, which the roads and sidewalks on top of it must win over.
    pub fn set_technique_push_back(&mut self, id: u64, metres: f32) {
        if let Some(e) = self.techniques.get_mut(&id) {
            e.shader.set_push_back(metres);
            if let Some(d) = &mut e.damaged {
                d.set_push_back(metres);
            }
            e.reset_pipelines();
        }
    }

    /// The 2D overlay drawn over the finished picture each frame (replaces the last one).
    pub fn set_hud(&mut self, quads: Vec<crate::hud::HudQuad>) {
        self.hud_shapes = quads.into_iter().map(crate::hud::HudShape::Quad).collect();
    }

    /// Vector + quad 2D HUD overlay drawn over the finished picture each frame.
    pub fn set_hud_shapes(&mut self, shapes: Vec<crate::hud::HudShape>) {
        self.hud_shapes = shapes;
    }

    pub fn has_technique(&self, id: u64) -> bool {
        self.techniques.contains_key(&id)
    }

    /// Decal bias is for road overlays, never for vehicle glass or spinning wheels.
    /// It applies to the meshes of the technique added from now on: each mesh keeps the bias it was added with (its
    /// pipeline is keyed by it), so world decals and a car sharing a technique no longer rebuild its pipelines back and
    /// forth whenever one of each is loaded.
    pub fn set_technique_decal_bias(&mut self, id: u64, enabled: bool) {
        if let Some(e) = self.techniques.get_mut(&id) {
            e.decal_bias = enabled;
        }
    }

    /// Physical wheel layers keep retail depth writes and alpha-test coverage even when blended.
    pub fn set_wheel_technique_states(
        &mut self,
        id: u64,
        alpha_test: Option<f32>,
        depth_write: bool,
    ) {
        if let Some(entry) = self.techniques.get_mut(&id) {
            if entry.depth_write == Some(depth_write) {
                return;
            }
            entry.shader.set_alpha_test(alpha_test);
            if let Some(damaged) = &mut entry.damaged {
                damaged.set_alpha_test(alpha_test);
            }
            entry.depth_write = Some(depth_write);
            entry.reset_pipelines();
        }
    }

    /// Makes the technique's pipeline for `variant` (its `Damaged` shader when `damaged`) exist. With background
    /// pipelines on (`set_async_pipelines`) a first build is handed to the compile threads and lands with
    /// `poll_pipelines` a few frames later (meshes needing it are not ready until then, see `mesh_ready`); rebuilds after
    /// a state change, and every build with background pipelines off, happen here and now.
    fn ensure_technique_pipeline(
        &mut self,
        r: &Renderer,
        id: u64,
        variant: Variant,
        damaged: bool,
        decal_bias: bool,
    ) {
        let Some(entry) = self.techniques.get(&id) else {
            return;
        };
        let key = pipe_key(variant, damaged, decal_bias);
        if entry.pipelines.contains_key(&key) {
            return;
        }
        let shader = match (&entry.damaged, damaged) {
            (Some(d), true) => d,
            _ => &entry.shader,
        };
        let job = PipelineJob {
            id,
            variant,
            damaged,
            generation: entry.generation,
            source: shader.module_source(variant),
            depth_write: entry.depth_write.unwrap_or(variant != Variant::Blend),
            decal_bias: key.2,
        };
        if self.async_pipelines && !entry.built.contains(&key) {
            if self.compiler.pending.insert((id, key)) {
                let _ = self.compiler.tx.send(job);
            }
            return;
        }
        let started = std::time::Instant::now();
        let pipeline = build_technique_pipeline(&r.device, &self.ubl, &self.ttex_layout, &job);
        if let Some(entry) = self.techniques.get_mut(&id) {
            entry.pipelines.insert(key, pipeline);
            entry.built.insert(key);
        }
        self.pipeline_builds.set(self.pipeline_builds.get() + 1);
        self.pipeline_ms
            .set(self.pipeline_ms.get() + started.elapsed().as_secs_f64() * 1e3);
    }

    /// Builds technique pipelines the first time on background threads (`true`, for the interactive frame loop) or
    /// where they are first needed (`false`, the default: screenshots want everything in their one frame).
    pub fn set_async_pipelines(&mut self, on: bool) {
        self.async_pipelines = on;
    }

    pub fn async_pipelines(&self) -> bool {
        self.async_pipelines
    }

    /// Builds the pipeline a mesh is drawn with, if it is missing (here and now unless background pipelines are on).
    pub fn ensure_mesh_pipeline(&mut self, r: &Renderer, id: usize) {
        let Some(Some(m)) = self.meshes.get(id) else {
            return;
        };
        let Some(t) = &m.tech else { return };
        let (tid, variant, decal_bias) = (t.id, t.variant, t.decal_bias);
        self.ensure_technique_pipeline(r, tid, variant, false, decal_bias);
    }

    /// Takes in the pipelines the compile threads have finished. A pipeline whose technique changed state meanwhile is
    /// dropped (the next mesh that needs it builds it again).
    pub fn poll_pipelines(&mut self) {
        while let Ok(done) = self.compiler.rx.try_recv() {
            let key = pipe_key(done.variant, done.damaged, done.decal_bias);
            self.compiler.pending.remove(&(done.id, key));
            if let Some(e) = self.techniques.get_mut(&done.id) {
                if e.generation == done.generation {
                    e.pipelines.entry(key).or_insert(done.pipeline);
                    e.built.insert(key);
                }
            }
        }
    }

    /// Whether a mesh can be drawn as it should: its technique's pipeline exists (always, for built-in shading).
    pub fn mesh_ready(&self, id: usize) -> bool {
        let Some(Some(m)) = self.meshes.get(id) else {
            return true;
        };
        let Some(t) = &m.tech else { return true };
        self.techniques
            .get(&t.id)
            .is_none_or(|e| e.pipelines.contains_key(&t.pipe_key()))
    }

    /// Sets a GPU-deformed mesh's `g_verletOffsets` (xyz offsets in the mesh's own space, w the scratch amount; at
    /// most `DAMAGE_POINTS` rows, the rest read as zero) and whether it is drawn with its technique's `Damaged`
    /// variant. Meshes created without `MeshData::gpu_damage` ignore it.
    /// Install the game's global s14 fracture map before creating technique bind groups.
    pub fn set_glass_fracture_texture(&mut self, r: &Renderer, texture: &TextureData) {
        self.glass_fracture = Some(upload_texture(r, texture));
    }

    /// Update only the per-pane fracture constants, retaining material defaults.
    pub fn set_glass_fracture(&self, r: &Renderer, id: usize, values: &[[f32; 4]; 3]) {
        let Some(Some(m)) = self.meshes.get(id) else {
            return;
        };
        let Some(t) = &m.tech else { return };
        let Some(buf) = &t.constants else { return };
        let Some(entry) = self.techniques.get(&t.id) else {
            return;
        };
        for (slot, (name, element)) in entry.shader.material_constants.iter().enumerate() {
            if *element != 0 {
                continue;
            }
            let value = match name.as_str() {
                "g_glassFractureStrength" => values[0],
                "g_glassFractureUVOffsets" => values[1],
                "g_glassFractureFresnelRanges" => values[2],
                _ => continue,
            };
            r.queue
                .write_buffer(buf, slot as u64 * 16, bytemuck::cast_slice(&value));
        }
    }

    pub fn set_mesh_damage(
        &mut self,
        r: &Renderer,
        id: usize,
        offsets: &[[f32; 4]],
        damaged: bool,
    ) {
        let Some(Some(m)) = self.meshes.get(id) else {
            return;
        };
        let Some(t) = &m.tech else { return };
        let Some(buf) = &t.damage else { return };
        let mut rows = [[0.0f32; 4]; DAMAGE_POINTS];
        for (dst, src) in rows.iter_mut().zip(offsets) {
            *dst = *src;
        }
        r.queue.write_buffer(buf, 0, bytemuck::cast_slice(&rows));
        let (tid, variant, decal_bias) = (t.id, t.variant, t.decal_bias);
        let mut can = damaged
            && self
                .techniques
                .get(&tid)
                .is_some_and(|e| e.damaged.is_some());
        if can {
            self.ensure_technique_pipeline(r, tid, variant, true, decal_bias);
            // until a background build lands, the mesh stays drawn undamaged rather than not at all
            can = self.techniques.get(&tid).is_some_and(|e| {
                e.pipelines
                    .contains_key(&pipe_key(variant, true, decal_bias))
            });
        }
        if let Some(Some(m)) = self.meshes.get_mut(id) {
            if let Some(t) = &mut m.tech {
                t.damaged = can;
            }
        }
    }

    /// Whether a mesh is currently drawn with its damaged technique variant.
    pub fn mesh_damaged(&self, id: usize) -> bool {
        matches!(self.meshes.get(id), Some(Some(m)) if m.tech.as_ref().is_some_and(|t| t.damaged))
    }

    /// Whether a mesh is deformed on the GPU (`MeshData::gpu_damage`).
    pub fn mesh_has_gpu_damage(&self, id: usize) -> bool {
        matches!(self.meshes.get(id), Some(Some(m)) if m.tech.as_ref().is_some_and(|t| t.damage.is_some()))
    }

    /// The direction the key light travels at the current time of day.
    pub fn key_light_direction(&self) -> glam::Vec3 {
        lighting::world_key_light_direction(self.time_of_day)
    }

    /// Shadow casters for the next frame, one list per cascade (cull them against
    /// `lighting::fit_cascades(view_proj, eye, key_light_direction)[i].view_proj`).
    pub fn set_shadow_casters(&mut self, lists: [DrawList; 3]) {
        self.shadow_draws = Some(lists);
    }

    /// The cars of the next frame, for the motion-blur mask (they are streaked by the camera's cars amount instead of
    /// its world amount), as for `render`. Only used while motion blur is on.
    pub fn set_blur_casters(&mut self, draws: DrawList) {
        self.blur_draws = Some(draws);
    }

    pub fn has_texture(&self, key: u64) -> bool {
        self.textures.contains_key(&key)
    }

    pub fn texture_count(&self) -> usize {
        self.textures.len()
    }

    /// Upload a texture under `key`. Must be called before meshes referencing it are added.
    pub fn add_texture(&mut self, r: &Renderer, key: u64, t: &TextureData) {
        // the mip chain adds about a third
        self.note_upload(UPLOAD_TEXTURES, t.rgba.len() as u64 * 4 / 3);
        if self.textures.insert(key, upload_texture(r, t)).is_some() {
            // replaced: meshes added from now on must not share a group that holds the old texture
            self.forget_bindings_of(key);
        }
    }

    /// Upload a texture whose mip chain is already built (	exture_mips).
    pub fn add_texture_mips(
        &mut self,
        r: &Renderer,
        key: u64,
        width: u32,
        height: u32,
        mips: &[u8],
        levels: u32,
    ) {
        self.add_texture_levels(r, key, width, height, TexelFormat::Rgba8, mips, levels);
    }

    /// Upload a texture whose `levels` mip levels are packed one after another in `data`, in `format` (block rows for
    /// the compressed formats, as the retail files store them).
    #[allow(clippy::too_many_arguments)]
    pub fn add_texture_levels(
        &mut self,
        r: &Renderer,
        key: u64,
        width: u32,
        height: u32,
        format: TexelFormat,
        data: &[u8],
        levels: u32,
    ) {
        self.note_upload(UPLOAD_TEXTURES, data.len() as u64);
        self.texture_bytes += data.len() as u64;
        if let Some((_, old)) = self.texture_sizes.insert(key, (format, data.len() as u64)) {
            self.texture_bytes -= old;
        }
        if self
            .textures
            .insert(key, upload_texture_mips(r, width, height, format, data, levels))
            .is_some()
        {
            self.forget_bindings_of(key);
        }
    }

    /// GPU bytes of the resident textures uploaded through `add_texture_levels` and how many of them are block
    /// compressed, for the profiler.
    pub fn texture_stats(&self) -> (u64, usize, usize) {
        let compressed = self.texture_sizes.values().filter(|(f, _)| *f != TexelFormat::Rgba8).count();
        (self.texture_bytes, self.texture_sizes.len(), compressed)
    }

    fn note_upload(&self, source: usize, bytes: u64) {
        self.stat_upload_bytes
            .set(self.stat_upload_bytes.get() + bytes);
        let mut split = self.stat_upload_split.get();
        split[source] += bytes;
        self.stat_upload_split.set(split);
    }

    /// Bytes uploaded to the GPU, and triangles and instances drawn, since the last call (the profiler takes them once
    /// a frame).
    /// Upload bytes by source since the last call: textures, new meshes, rewritten vertices, instance matrices.
    pub fn take_upload_split(&self) -> [u64; 4] {
        self.stat_upload_split.take()
    }

    pub fn take_frame_stats(&self) -> (u64, u64, u64) {
        (
            self.stat_upload_bytes.take(),
            self.stat_triangles.take(),
            self.stat_instances.take(),
        )
    }

    /// The texture key a bind group will really hold: `None` when the texture is not loaded (the placeholder is bound).
    fn resolved(&self, key: Option<u64>) -> Option<u64> {
        key.filter(|k| self.textures.contains_key(k))
    }

    /// Stops sharing the bind groups that hold texture `key` (the meshes using them keep their copies).
    fn forget_bindings_of(&mut self, key: u64) {
        self.bind_cache.retain(|k, _| match k {
            BindKey::Legacy(a, b, _) => *a != Some(key) && *b != Some(key),
            BindKey::Technique(_, t, _) => !t.contains(&Some(key)),
        });
    }

    /// The bind group shared under `key`, made by `make` when no mesh holds one yet; returns it and its id.
    fn share_bind(
        &mut self,
        key: BindKey,
        make: impl FnOnce(&Self) -> wgpu::BindGroup,
    ) -> (wgpu::BindGroup, u32) {
        if let Some(e) = self.bind_cache.get_mut(&key) {
            e.users += 1;
            return (e.group.clone(), e.id);
        }
        let group = make(self);
        let id = self.next_bind_id;
        self.next_bind_id += 1;
        self.bind_cache.insert(
            key,
            SharedBind {
                group: group.clone(),
                id,
                users: 1,
            },
        );
        (group, id)
    }

    fn release_bind(&mut self, key: &BindKey, id: u32) {
        if let Some(e) = self.bind_cache.get_mut(key) {
            if e.id == id {
                e.users -= 1;
                if e.users == 0 {
                    self.bind_cache.remove(key);
                }
            }
        }
    }

    /// Room for `nv` vertices and `ni` indices in one page (a new page when none has it): (page, first vertex, first index).
    fn alloc_mesh_space(&mut self, d: &wgpu::Device, nv: u32, ni: u32) -> (u32, u32, u32) {
        for (pi, p) in self.pages.iter_mut().enumerate() {
            if let Some(v) = p.vertices.alloc(nv) {
                if let Some(i) = p.indices.alloc(ni) {
                    return (pi as u32, v, i);
                }
                p.vertices.release(v, nv);
            }
        }
        let (cv, ci) = (PAGE_VERTICES.max(nv), PAGE_INDICES.max(ni));
        let buffer = |label: &str, size: u64, usage: wgpu::BufferUsages| {
            d.create_buffer(&wgpu::BufferDescriptor {
                label: Some(label),
                size,
                usage: usage | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            })
        };
        let mut page = MeshPage {
            vb: buffer(
                "mesh_page_vertices",
                cv as u64 * VERTEX_BYTES,
                wgpu::BufferUsages::VERTEX,
            ),
            ib: buffer(
                "mesh_page_indices",
                ci as u64 * 4,
                wgpu::BufferUsages::INDEX,
            ),
            vertices: RangeAlloc::new(cv),
            indices: RangeAlloc::new(ci),
        };
        let v = page.vertices.alloc(nv).expect("a new page fits the mesh");
        let i = page.indices.alloc(ni).expect("a new page fits the mesh");
        self.pages.push(page);
        ((self.pages.len() - 1) as u32, v, i)
    }

    /// Upload a mesh; returns its id for `render`.
    pub fn add_mesh(&mut self, r: &Renderer, m: &MeshData) -> usize {
        let d = &r.device;
        let mat = MatUniform {
            diffuse: [
                m.material.diffuse[0],
                m.material.diffuse[1],
                m.material.diffuse[2],
                1.0,
            ],
            spec: match m.material.specular {
                Some([specularity, power]) => [
                    specularity,
                    power,
                    1.0,
                    m.material.receives_shadow as u32 as f32,
                ],
                None => [0.0, 1.0, 0.0, m.material.receives_shadow as u32 as f32],
            },
        };
        let mat_bits: [u32; 8] = bytemuck::cast(mat);
        let detail = self.resolved(m.slots[1]);
        let mut bind_groups = Vec::with_capacity(SLOTS);
        let mut bind_keys = Vec::with_capacity(SLOTS);
        for s in 0..SLOTS {
            let slot = self.resolved(m.slots[s]);
            let key = BindKey::Legacy(slot, detail, mat_bits);
            let (group, id) = self.share_bind(key.clone(), |sc| {
                let view =
                    |k: Option<u64>| k.and_then(|k| sc.textures.get(&k)).unwrap_or(&sc.missing);
                let mat_buf = d.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                    label: Some("mesh_material"),
                    contents: bytemuck::bytes_of(&mat),
                    usage: wgpu::BufferUsages::UNIFORM,
                });
                d.create_bind_group(&wgpu::BindGroupDescriptor {
                    label: None,
                    layout: &sc.tex_layout,
                    entries: &[
                        wgpu::BindGroupEntry {
                            binding: 0,
                            resource: wgpu::BindingResource::TextureView(view(slot)),
                        },
                        wgpu::BindGroupEntry {
                            binding: 1,
                            resource: wgpu::BindingResource::Sampler(&sc.sampler),
                        },
                        wgpu::BindGroupEntry {
                            binding: 2,
                            resource: wgpu::BindingResource::TextureView(view(detail)),
                        },
                        wgpu::BindGroupEntry {
                            binding: 3,
                            resource: mat_buf.as_entire_binding(),
                        },
                    ],
                })
            });
            bind_groups.push(group);
            bind_keys.push((key, id));
        }
        let tech = match m.technique.filter(|id| self.techniques.contains_key(id)) {
            Some(id) => {
                let variant = if m.blend {
                    Variant::Blend
                } else if m.cutout {
                    Variant::Cutout
                } else {
                    Variant::Opaque
                };
                let decal_bias = self.techniques[&id].decal_bias;
                self.ensure_technique_pipeline(r, id, variant, false, decal_bias);
                let entry = &self.techniques[&id];
                let mut mc = [[0.0f32; 4]; MAX_MATERIAL_CONSTANTS];
                for (i, (name, element)) in entry.shader.material_constants.iter().enumerate() {
                    let h = name_hash(name);
                    mc[i] = (*element == 0)
                        .then(|| {
                            m.material_values
                                .iter()
                                .find(|(k, _)| *k == h)
                                .map(|(_, v)| *v)
                        })
                        .flatten()
                        .or_else(|| entry.defaults.get(name).copied())
                        .unwrap_or([0.0; 4]);
                }
                let regs: [Option<u64>; TECH_TEXTURES] =
                    std::array::from_fn(|reg| self.resolved(m.tech_textures[reg]));
                let mc_buf = d.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                    label: Some("technique_constants"),
                    contents: bytemuck::cast_slice(&mc),
                    usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
                });
                let fracture = entry
                    .shader
                    .material_constants
                    .iter()
                    .any(|(n, _)| n == "g_glassFractureStrength");
                let make = |sc: &Self, damage: Option<&wgpu::Buffer>| {
                    let view = |reg: usize| {
                        regs[reg]
                            .and_then(|k| sc.textures.get(&k))
                            .unwrap_or(if reg == 0 {
                                &sc.missing
                            } else {
                                &sc.tech_black
                            })
                    };
                    d.create_bind_group(&wgpu::BindGroupDescriptor {
                        label: None,
                        layout: &sc.ttex_layout,
                        entries: &[
                            wgpu::BindGroupEntry {
                                binding: 0,
                                resource: wgpu::BindingResource::TextureView(view(0)),
                            },
                            wgpu::BindGroupEntry {
                                binding: 1,
                                resource: wgpu::BindingResource::TextureView(view(1)),
                            },
                            wgpu::BindGroupEntry {
                                binding: 2,
                                resource: wgpu::BindingResource::TextureView(view(2)),
                            },
                            wgpu::BindGroupEntry {
                                binding: 3,
                                resource: wgpu::BindingResource::TextureView(view(3)),
                            },
                            wgpu::BindGroupEntry {
                                binding: 4,
                                resource: wgpu::BindingResource::TextureView(view(4)),
                            },
                            wgpu::BindGroupEntry {
                                binding: 5,
                                resource: wgpu::BindingResource::TextureView(view(5)),
                            },
                            wgpu::BindGroupEntry {
                                binding: 6,
                                resource: wgpu::BindingResource::TextureView(view(6)),
                            },
                            wgpu::BindGroupEntry {
                                binding: 7,
                                resource: wgpu::BindingResource::Sampler(&sc.sampler),
                            },
                            wgpu::BindGroupEntry {
                                binding: 8,
                                resource: mc_buf.as_entire_binding(),
                            },
                            wgpu::BindGroupEntry {
                                binding: 9,
                                resource: damage.unwrap_or(&sc.zero_damage).as_entire_binding(),
                            },
                            wgpu::BindGroupEntry {
                                binding: 10,
                                resource: wgpu::BindingResource::TextureView(
                                    sc.glass_fracture.as_ref().unwrap_or(&sc.tech_black),
                                ),
                            },
                        ],
                    })
                };
                if m.gpu_damage {
                    // build the damaged pipeline now, in the background when that is on, so it is ready by the first dent
                    if self
                        .techniques
                        .get(&id)
                        .is_some_and(|e| e.damaged.is_some())
                    {
                        self.ensure_technique_pipeline(r, id, variant, true, decal_bias);
                    }
                    // the mesh's own `g_verletOffsets`: its group is its own
                    let damage = d.create_buffer(&wgpu::BufferDescriptor {
                        label: Some("g_verletOffsets"),
                        size: (DAMAGE_POINTS * 16) as u64,
                        usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
                        mapped_at_creation: false,
                    });
                    let bg = make(self, Some(&damage));
                    let bg_id = self.next_bind_id;
                    self.next_bind_id += 1;
                    Some(TechMesh {
                        id,
                        variant,
                        bg,
                        bind: None,
                        bg_id,
                        damaged: false,
                        decal_bias,
                        damage: Some(damage),
                        constants: None,
                    })
                } else if fracture {
                    let bg = make(self, None);
                    let bg_id = self.next_bind_id;
                    self.next_bind_id += 1;
                    Some(TechMesh {
                        id,
                        variant,
                        bg,
                        bind: None,
                        bg_id,
                        damaged: false,
                        decal_bias,
                        damage: None,
                        constants: Some(mc_buf),
                    })
                } else {
                    let key = BindKey::Technique(id, regs, bytemuck::cast_slice(&mc).to_vec());
                    let (bg, bg_id) = self.share_bind(key.clone(), |sc| make(sc, None));
                    Some(TechMesh {
                        id,
                        variant,
                        bg,
                        bind: Some((key, bg_id)),
                        bg_id,
                        damaged: false,
                        decal_bias,
                        damage: None,
                        constants: None,
                    })
                }
            }
            None => None,
        };
        let (nv, ni) = (m.vertices.len() as u32, m.indices.len() as u32);
        let (page, base_vertex, first_index) = self.alloc_mesh_space(d, nv, ni);
        let p = &self.pages[page as usize];
        if nv > 0 {
            r.queue.write_buffer(
                &p.vb,
                base_vertex as u64 * VERTEX_BYTES,
                bytemuck::cast_slice(&m.vertices),
            );
        }
        if ni > 0 {
            r.queue.write_buffer(
                &p.ib,
                first_index as u64 * 4,
                bytemuck::cast_slice(&m.indices),
            );
        }
        self.note_upload(UPLOAD_MESHES, nv as u64 * VERTEX_BYTES + ni as u64 * 4);
        let gpu = GpuMesh {
            page,
            base_vertex,
            vertex_count: nv,
            first_index,
            index_count: ni,
            index_capacity: ni,
            bind_groups,
            bind_keys,
            cutout: m.cutout,
            blend: m.blend,
            additive: m.blend && m.material.fx && m.material.additive,
            fx: m.blend && m.material.fx,
            detail: m.detail,
            tint: m.tint,
            soft_particle: m.material.soft_particle,
            sort_transparency: m.tint || m.material.sort_transparency,
            centre: if m.vertices.is_empty() {
                glam::Vec3::ZERO
            } else {
                m.vertices
                    .iter()
                    .map(|v| glam::Vec3::from(v.pos))
                    .sum::<glam::Vec3>()
                    / m.vertices.len() as f32
            },
            tech,
        };
        match self.free_meshes.pop() {
            Some(id) => {
                self.meshes[id] = Some(gpu);
                id
            }
            None => {
                self.meshes.push(Some(gpu));
                self.meshes.len() - 1
            }
        }
    }

    /// Replace a mesh's vertices (at most as many as were uploaded), e.g. after deformation done on the CPU. Meshes
    /// deformed on the GPU (`MeshData::gpu_damage`) are not rewritten: they stay undeformed and `set_mesh_damage` moves them.
    pub fn update_mesh_vertices(&self, r: &Renderer, id: usize, vertices: &[Vertex]) {
        if let Some(Some(m)) = self.meshes.get(id) {
            // the page holds other meshes right after this one: never write past its own vertices
            let n = vertices.len().min(m.vertex_count as usize);
            if n > 0 {
                r.queue.write_buffer(
                    &self.pages[m.page as usize].vb,
                    m.base_vertex as u64 * VERTEX_BYTES,
                    bytemuck::cast_slice(&vertices[..n]),
                );
                self.note_upload(UPLOAD_VERTICES, n as u64 * VERTEX_BYTES);
            }
        }
    }

    /// For meshes sized for a worst case whose live part is a prefix (particle quads, debris slots): writes `vertices`,
    /// the live vertices only, and draws the first `indices` indices until the next call (0 draws nothing). A frame
    /// then uploads and draws what is alive instead of the whole capacity padded with degenerate quads.
    pub fn update_mesh_prefix(&mut self, r: &Renderer, id: usize, vertices: &[Vertex], indices: u32) {
        self.update_mesh_vertices(r, id, vertices);
        if let Some(Some(m)) = self.meshes.get_mut(id) {
            m.index_count = indices.min(m.index_capacity);
        }
    }

    /// Free a mesh's GPU space (its id may be reused by a later `add_mesh`). Writes for a later mesh in the same space
    /// reach the GPU only after every frame already submitted, so frames in flight still draw the old one.
    pub fn remove_mesh(&mut self, id: usize) {
        let Some(slot) = self.meshes.get_mut(id) else {
            return;
        };
        let Some(m) = slot.take() else { return };
        self.free_meshes.push(id);
        if let Some(p) = self.pages.get_mut(m.page as usize) {
            p.vertices.release(m.base_vertex, m.vertex_count);
            p.indices.release(m.first_index, m.index_capacity);
        }
        for (key, bid) in &m.bind_keys {
            self.release_bind(key, *bid);
        }
        if let Some((key, bid)) = m.tech.as_ref().and_then(|t| t.bind.as_ref()) {
            self.release_bind(key, *bid);
        }
    }

    /// Drop a texture; meshes already holding a bind group keep it alive until removed.
    pub fn remove_texture(&mut self, key: u64) {
        if let Some((_, bytes)) = self.texture_sizes.remove(&key) {
            self.texture_bytes -= bytes;
        }
        if self.textures.remove(&key).is_some() {
            self.forget_bindings_of(key);
        }
    }

    pub fn mesh_count(&self) -> usize {
        self.meshes.len() - self.free_meshes.len()
    }

    /// Draw into the window surface and present (with the reflection faces queued by `queue_env_face`).
    pub fn render(
        &mut self,
        r: &mut Renderer,
        view_proj: glam::Mat4,
        mode: Mode,
        clear: [f64; 3],
        draws: &DrawList,
    ) {
        let t0 = std::time::Instant::now();
        let frame = match r.surface.get_current_texture() {
            Ok(f) => f,
            Err(_) => {
                r.surface.configure(&r.device, &r.config);
                return;
            }
        };
        let t1 = std::time::Instant::now();
        let view = frame.texture.create_view(&Default::default());
        self.draw(
            r,
            &view,
            &r.depth,
            r.render_size(),
            view_proj,
            mode,
            clear,
            draws,
        );
        let t2 = std::time::Instant::now();
        frame.present();
        let t3 = std::time::Instant::now();
        self.cpu_ms = [
            (t1 - t0).as_secs_f32() * 1e3,
            (t2 - t1).as_secs_f32() * 1e3,
            (t3 - t2).as_secs_f32() * 1e3,
        ];
    }

    /// Queues one face of the reflection cube map, seen from `centre`: the sky and the meshes in `draws` (collected for
    /// `lighting::env_face_view_proj(face, centre)`), lit as the camera frame is, without shadows or post-fx. Queued
    /// faces are drawn by the next `render` or `capture` after its own passes, in the same submission (so that frame
    /// still reads the cube as it was), or right away by `flush_env_faces`. The retail game draws three faces a frame.
    pub fn queue_env_face(&mut self, face: usize, centre: glam::Vec3, draws: DrawList) {
        let face = face % 6;
        self.env_pending.retain(|(f, _, _)| *f != face);
        self.env_pending.push((face, centre, draws));
    }

    /// Draws the queued reflection faces now, in a submission of their own.
    pub fn flush_env_faces(&mut self, r: &Renderer) {
        if self.env_pending.is_empty() {
            return;
        }
        let pending = std::mem::take(&mut self.env_pending);
        let total = pending.iter().map(|(_, _, l)| l.instances.len()).sum();
        self.ensure_instance_capacity(r, total);
        let mut enc = r.device.create_command_encoder(&Default::default());
        self.record_env_faces(r, &mut enc, &pending, 0);
        if let Some(t) = &self.gpu_timer {
            t.resolve(&mut enc);
        }
        r.queue.submit([enc.finish()]);
        if let Some(t) = &mut self.gpu_timer {
            t.collect(&r.device);
        }
    }

    /// Uploads each face's uniforms and instances (placed from instance `base` on) and records its pass.
    fn record_env_faces(
        &self,
        r: &Renderer,
        enc: &mut wgpu::CommandEncoder,
        faces: &[(usize, glam::Vec3, DrawList)],
        mut base: u32,
    ) {
        for (i, (face, centre, list)) in faces.iter().enumerate() {
            let vp = lighting::env_face_view_proj(*face, *centre);
            let (uniforms, light, frame_bg) = &self.env_frames[*face];
            r.queue.write_buffer(
                uniforms,
                0,
                bytemuck::bytes_of(&Uniforms {
                    view_proj: vp.to_cols_array_2d(),
                    params: [2.0, self.vertex_colors as u32 as f32, 0.0, 0.0],
                }),
            );
            r.queue.write_buffer(
                light,
                0,
                bytemuck::bytes_of(&LightFrame::new(
                    &self.env,
                    self.time_of_day,
                    vp,
                    *centre,
                    &self.last_cascades,
                    self.cloud_scroll.offset,
                )),
            );
            self.write_instances(r, base, &list.instances);
            let mut pass = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("env_face"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &self.env_cube.faces[*face],
                    resolve_target: None,
                    depth_slice: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &self.env_cube.depth,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(1.0),
                        store: wgpu::StoreOp::Discard,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: self
                    .gpu_timer
                    .as_ref()
                    .and_then(|t| t.part(crate::gpu_timer::ENVMAP, i, faces.len())),
                ..Default::default()
            });
            self.record_scene(&mut pass, frame_bg, list, base, 2.0, 0, true, vp);
            drop(pass);
            base += list.instances.len() as u32;
        }
    }

    /// Grows the instance buffer to hold `total` matrices (before any pass of the submission uses it).
    fn ensure_instance_capacity(&mut self, r: &Renderer, total: usize) {
        if total as u64 > self.instance_capacity {
            self.instance_capacity = (total as u64).next_power_of_two();
            self.instance_buf = new_instance_buffer(&r.device, self.instance_capacity);
        }
    }

    /// Uploads instance matrices to the instance buffer from instance `base` on.
    fn write_instances(&self, r: &Renderer, base: u32, instances: &[InstanceMatrix]) {
        if !instances.is_empty() {
            r.queue.write_buffer(
                &self.instance_buf,
                base as u64 * 64,
                bytemuck::cast_slice(instances),
            );
            self.note_upload(UPLOAD_INSTANCES, instances.len() as u64 * 64);
        }
    }

    /// Reads the reflection cube back as one RGBA8 strip, the six faces side by side (+x -x +y -y +z -z of the cube's
    /// frame), tone-scaled by the white level: a debugging aid.
    pub fn read_env_cube(&self, r: &Renderer) -> (u32, u32, Vec<u8>) {
        let n = lighting::ENV_FACE_SIZE;
        let row = n * 8; // RGBA16F, a multiple of 256 for the 128-pixel faces
        let buf = r.device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("env_read"),
            size: (row * n * 6) as u64,
            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });
        let mut enc = r.device.create_command_encoder(&Default::default());
        for k in 0..6u32 {
            enc.copy_texture_to_buffer(
                wgpu::TexelCopyTextureInfo {
                    texture: &self.env_cube._texture,
                    mip_level: 0,
                    origin: wgpu::Origin3d { x: 0, y: 0, z: k },
                    aspect: wgpu::TextureAspect::All,
                },
                wgpu::TexelCopyBufferInfo {
                    buffer: &buf,
                    layout: wgpu::TexelCopyBufferLayout {
                        offset: (k * row * n) as u64,
                        bytes_per_row: Some(row),
                        rows_per_image: Some(n),
                    },
                },
                wgpu::Extent3d {
                    width: n,
                    height: n,
                    depth_or_array_layers: 1,
                },
            );
        }
        r.queue.submit([enc.finish()]);
        let (tx, rx) = std::sync::mpsc::channel();
        buf.slice(..).map_async(wgpu::MapMode::Read, move |res| {
            let _ = tx.send(res);
        });
        let _ = r.device.poll(wgpu::PollType::Wait);
        let _ = rx.recv();
        let data = buf.slice(..).get_mapped_range();
        let half = |b: &[u8]| -> f32 {
            let h = u16::from_le_bytes([b[0], b[1]]) as u32;
            let (sign, exp, man) = ((h >> 15) & 1, (h >> 10) & 31, h & 1023);
            let v = match exp {
                0 => (man as f32) * 2f32.powi(-24),
                31 => f32::MAX,
                _ => (1.0 + man as f32 / 1024.0) * 2f32.powi(exp as i32 - 15),
            };
            if sign == 1 {
                -v
            } else {
                v
            }
        };
        let white = lighting::DEFAULT_WHITE_LEVEL;
        let mut out = vec![255u8; (n * 6 * n * 4) as usize];
        for k in 0..6u32 {
            for y in 0..n {
                for x in 0..n {
                    let at = ((k * n + y) * row + x * 8) as usize;
                    let dst = ((y * n * 6 + k * n + x) * 4) as usize;
                    for c in 0..3 {
                        let v = (half(&data[at + c * 2..]) / white).clamp(0.0, 1.0);
                        out[dst + c] = (v * 255.0 + 0.5) as u8;
                    }
                }
            }
        }
        drop(data);
        buf.unmap();
        (n * 6, n, out)
    }

    /// Draw offscreen at `w` x `h` and return tightly packed RGBA8 pixels.
    pub fn capture(
        &mut self,
        r: &Renderer,
        w: u32,
        h: u32,
        view_proj: glam::Mat4,
        mode: Mode,
        clear: [f64; 3],
        draws: &DrawList,
    ) -> Vec<u8> {
        let fmt = r.config.format;
        let tex = r.device.create_texture(&wgpu::TextureDescriptor {
            label: Some("capture"),
            size: wgpu::Extent3d {
                width: w,
                height: h,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: fmt,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
            view_formats: &[],
        });
        let view = tex.create_view(&Default::default());
        let depth = crate::make_depth(&r.device, w, h);
        self.draw(r, &view, &depth, (w, h), view_proj, mode, clear, draws);
        let row = (w * 4).div_ceil(256) * 256;
        let buf = r.device.create_buffer(&wgpu::BufferDescriptor {
            label: None,
            size: (row * h) as u64,
            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });
        let mut enc = r.device.create_command_encoder(&Default::default());
        enc.copy_texture_to_buffer(
            wgpu::TexelCopyTextureInfo {
                texture: &tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            wgpu::TexelCopyBufferInfo {
                buffer: &buf,
                layout: wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(row),
                    rows_per_image: Some(h),
                },
            },
            wgpu::Extent3d {
                width: w,
                height: h,
                depth_or_array_layers: 1,
            },
        );
        r.queue.submit([enc.finish()]);
        buf.slice(..).map_async(wgpu::MapMode::Read, |_| {});
        let _ = r.device.poll(wgpu::PollType::Wait);
        let data = buf.slice(..).get_mapped_range();
        let bgra = matches!(
            fmt,
            wgpu::TextureFormat::Bgra8Unorm | wgpu::TextureFormat::Bgra8UnormSrgb
        );
        let mut out = Vec::with_capacity((w * h * 4) as usize);
        for y in 0..h as usize {
            for px in data[y * row as usize..][..w as usize * 4].chunks_exact(4) {
                out.extend_from_slice(&if bgra {
                    [px[2], px[1], px[0], px[3]]
                } else {
                    [px[0], px[1], px[2], px[3]]
                });
            }
        }
        out
    }

    #[allow(clippy::too_many_arguments)]
    fn draw(
        &mut self,
        r: &Renderer,
        view: &wgpu::TextureView,
        depth: &wgpu::TextureView,
        size: (u32, u32),
        view_proj: glam::Mat4,
        mode: Mode,
        clear: [f64; 3],
        draws: &DrawList,
    ) {
        let tp0 = std::time::Instant::now();
        let hdr = self.post.scene_target(&r.device, size.0, size.1);
        let (m, slot) = match mode {
            Mode::Grey => (0.0, 0),
            Mode::Normals => (1.0, 0),
            Mode::Slot(s) => (2.0, s.min(SLOTS - 1)),
        };
        r.queue.write_buffer(
            &self.uniform_buf,
            0,
            bytemuck::bytes_of(&Uniforms {
                view_proj: view_proj.to_cols_array_2d(),
                params: [m, self.vertex_colors as u32 as f32, 0.0, 0.0],
            }),
        );
        let cascades = lighting::fit_cascades(
            view_proj,
            self.eye,
            lighting::world_key_light_direction(self.time_of_day),
        );
        self.last_cascades = cascades;
        r.queue.write_buffer(
            &self.light_buf,
            0,
            bytemuck::bytes_of(&LightFrame::new(
                &self.env,
                self.time_of_day,
                view_proj,
                self.eye,
                &cascades,
                self.cloud_scroll.offset,
            )),
        );
        for (c, buf) in cascades.iter().zip(&self.shadow_ubufs) {
            r.queue
                .write_buffer(buf, 0, bytemuck::bytes_of(&c.view_proj.to_cols_array_2d()));
        }
        let shadow_lists = self.shadow_draws.take();
        let blur_list = self
            .blur_draws
            .take()
            .filter(|_| self.post_settings.motion_blur.is_some());
        let env_faces = std::mem::take(&mut self.env_pending);
        // All instance matrices go in one buffer, list after list: the camera's, each cascade's, the cars', then the
        // queued reflection faces'. Each list is uploaded as it is (no repacking); its draws offset by its start.
        let total: usize = draws.instances.len()
            + shadow_lists
                .as_ref()
                .map_or(0, |l| l.iter().map(|l| l.instances.len()).sum())
            + blur_list.as_ref().map_or(0, |l| l.instances.len())
            + env_faces
                .iter()
                .map(|(_, _, l)| l.instances.len())
                .sum::<usize>();
        self.ensure_instance_capacity(r, total);
        self.write_instances(r, 0, &draws.instances);
        let mut next = draws.instances.len() as u32;
        let mut shadow_bases = [0u32; 3];
        if let Some(lists) = &shadow_lists {
            for (base, list) in shadow_bases.iter_mut().zip(lists) {
                *base = next;
                self.write_instances(r, next, &list.instances);
                next += list.instances.len() as u32;
            }
        }
        let blur_base = next;
        if let Some(list) = &blur_list {
            self.write_instances(r, next, &list.instances);
            next += list.instances.len() as u32;
        }
        let env_base = next;
        self.last_instances = total;
        self.last_draws = draws.draws.len();
        self.draw_counts = [draws.draws.len(), 0, 0, 0];
        if let Some(l) = &shadow_lists {
            for (i, list) in l.iter().enumerate() {
                self.draw_counts[1 + i] = list.draws.len();
            }
        }

        let tp1 = std::time::Instant::now();
        let mut enc = r.device.create_command_encoder(&Default::default());
        {
            // shadow depth: the cleared map reads as "fully lit" when there are no casters
            let mut pass = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("shadow"),
                color_attachments: &[],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &self.shadow_view,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(1.0),
                        store: wgpu::StoreOp::Store,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: self
                    .gpu_timer
                    .as_ref()
                    .map(|t| t.whole(crate::gpu_timer::SHADOW)),
                ..Default::default()
            });
            if let Some(lists) = &shadow_lists {
                pass.set_vertex_buffer(1, self.instance_buf.slice(..));
                let mut order: Vec<(u8, u32, u32, u32)> = Vec::new();
                for (ci, list) in lists.iter().enumerate() {
                    let (map_w, band) = lighting::shadow_dims();
                    pass.set_viewport(
                        0.0,
                        (ci as u32 * band) as f32,
                        map_w as f32,
                        band as f32,
                        0.0,
                        1.0,
                    );
                    pass.set_scissor_rect(0, ci as u32 * band, map_w, band);
                    pass.set_bind_group(0, &self.shadow_bgs[ci], &[]);
                    // opaque then alpha-tested casters, each first as drawn and then those deformed on the GPU while
                    // damaged; within a kind, by bind group and page so neither is bound twice in a row
                    order.clear();
                    for (k, (mesh, range)) in list.draws.iter().enumerate() {
                        let Some(Some(g)) = self.meshes.get(*mesh) else {
                            continue;
                        };
                        if g.blend || g.tint || range.is_empty() {
                            continue;
                        }
                        let damaged = g.tech.as_ref().filter(|t| t.damaged);
                        let kind = g.cutout as u8 + 2 * damaged.is_some() as u8;
                        let bg = match damaged {
                            Some(t) => t.bg_id,
                            None if g.cutout => g.bind_keys[0].1,
                            None => 0,
                        };
                        order.push((kind, bg, g.page, k as u32));
                    }
                    order.sort_unstable();
                    let (mut kind_bound, mut bg_bound, mut page_bound) = (None, None, None);
                    for &(kind, bg, _, k) in &order {
                        let (mesh, range) = &list.draws[k as usize];
                        let Some(Some(g)) = self.meshes.get(*mesh) else {
                            continue;
                        };
                        if kind_bound != Some(kind) {
                            pass.set_pipeline(match kind {
                                0 => &self.pipeline_shadow,
                                1 => &self.pipeline_shadow_cutout,
                                2 => &self.pipeline_shadow_skinned,
                                _ => &self.pipeline_shadow_skinned_cutout,
                            });
                            kind_bound = Some(kind);
                            bg_bound = None;
                        }
                        if kind != 0 && bg_bound != Some(bg) {
                            match g.tech.as_ref().filter(|t| t.damaged) {
                                Some(t) => pass.set_bind_group(1, &t.bg, &[]),
                                None => pass.set_bind_group(1, &g.bind_groups[0], &[]),
                            }
                            bg_bound = Some(bg);
                        }
                        self.bind_page(&mut pass, &mut page_bound, g);
                        let base = shadow_bases[ci];
                        self.draw_mesh(&mut pass, g, range.start + base..range.end + base);
                    }
                }
            }
        }
        let tp2 = std::time::Instant::now();
        {
            let mut pass = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("scene"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &hdr,
                    resolve_target: None,
                    depth_slice: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color {
                            r: clear[0],
                            g: clear[1],
                            b: clear[2],
                            a: 1.0,
                        }),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: depth,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(1.0),
                        store: wgpu::StoreOp::Store,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: self
                    .gpu_timer
                    .as_ref()
                    .map(|t| t.whole(crate::gpu_timer::SCENE)),
                ..Default::default()
            });
            self.record_scene(
                &mut pass,
                &self.uniform_bg,
                draws,
                0,
                m,
                slot,
                false,
                view_proj,
            );
        }
        if draws.draws.iter().any(|(id, _)| {
            self.meshes
                .get(*id)
                .and_then(|g| g.as_ref())
                .is_some_and(|g| g.soft_particle)
        }) {
            let bg = r.device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("particle_scene_depth"),
                layout: &self.particle_depth_layout,
                entries: &[wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(depth),
                }],
            });
            let mut pass = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("soft_particles"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &hdr,
                    resolve_target: None,
                    depth_slice: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Load,
                        store: wgpu::StoreOp::Store,
                    },
                })],
                ..Default::default()
            });
            pass.set_bind_group(0, &self.uniform_bg, &[]);
            pass.set_bind_group(2, &bg, &[]);
            pass.set_vertex_buffer(1, self.instance_buf.slice(..));
            let mut page_bound = None;
            for (mesh, range) in &draws.draws {
                let Some(Some(g)) = self.meshes.get(*mesh) else {
                    continue;
                };
                if !g.soft_particle || range.is_empty() {
                    continue;
                }
                pass.set_pipeline(if g.additive {
                    &self.pipeline_particle_add
                } else {
                    &self.pipeline_particle_alpha
                });
                pass.set_bind_group(1, &g.bind_groups[slot], &[]);
                self.bind_page(&mut pass, &mut page_bound, g);
                self.draw_mesh(&mut pass, g, range.clone());
            }
        }
        let ps = self.post_settings;
        if let Some(m) = ps.motion_blur {
            // stamp each pixel's streak amount into the scene target's alpha lane (the post-fx reads it back)
            r.queue.write_buffer(
                &self.mask.vp_buf,
                0,
                bytemuck::bytes_of(&view_proj.to_cols_array_2d()),
            );
            let mut pass = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("blur_mask"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &hdr,
                    resolve_target: None,
                    depth_slice: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Load,
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: depth,
                    depth_ops: None,
                    stencil_ops: None,
                }),
                ..Default::default()
            });
            let constant = |a: f32| wgpu::Color {
                r: 0.0,
                g: 0.0,
                b: 0.0,
                a: a.clamp(0.0, 1.0) as f64,
            };
            pass.set_pipeline(&self.mask.all);
            pass.set_blend_constant(constant(m.world));
            pass.draw(0..3, 0..1);
            if let Some(list) = &blur_list {
                pass.set_bind_group(0, &self.mask.vp_bg, &[]);
                pass.set_vertex_buffer(1, self.instance_buf.slice(..));
                pass.set_blend_constant(constant(m.cars));
                let mut page_bound = None;
                for skinned in [false, true] {
                    pass.set_pipeline(if skinned {
                        &self.mask.cars_skinned
                    } else {
                        &self.mask.cars
                    });
                    for (mesh, range) in &list.draws {
                        let range = range.start + blur_base..range.end + blur_base;
                        let Some(Some(g)) = self.meshes.get(*mesh) else {
                            continue;
                        };
                        let damaged = g.tech.as_ref().filter(|t| t.damaged);
                        if range.is_empty() || damaged.is_some() != skinned {
                            continue;
                        }
                        if let Some(t) = damaged {
                            pass.set_bind_group(1, &t.bg, &[]);
                        }
                        self.bind_page(&mut pass, &mut page_bound, g);
                        self.draw_mesh(&mut pass, g, range.clone());
                    }
                }
            }
        }
        let tp3 = std::time::Instant::now();
        // bloom, tone scale and the composite onto the screen (or the capture target)
        let fx = Effects {
            white: lighting::DEFAULT_WHITE_LEVEL,
            bloom: ps.gui.bloom(self.env.bloom),
            vignette: ps.vignette.then(|| ps.gui.vignette(self.env.vignette)),
            tint3d: ps.tint3d,
            contrast: ps.contrast,
            brightness: ps.brightness,
            dof: ps.dof.map(|d| ps.gui.dof(d)),
            tint2d: ps.gui.tint2d(),
            breaker: ps.breaker,
            rewind: ps.rewind,
            blur: ps.motion_blur.map(|m| MotionBlur {
                inv_view_proj: view_proj.inverse(),
                prev_view_proj: self.prev_view_proj.unwrap_or(view_proj),
                expensive: m.expensive,
            }),
        };
        self.prev_view_proj = Some(view_proj);
        self.post.run(
            &r.device,
            &r.queue,
            &mut enc,
            view,
            depth,
            &fx,
            self.gpu_timer.as_ref(),
        );
        self.hud.draw_shapes(&r.queue, &mut enc, view, &self.hud_shapes);
        // the reflection faces last: this frame has read the cube as the faces left it last frame
        self.record_env_faces(r, &mut enc, &env_faces, env_base);
        if let Some(t) = &self.gpu_timer {
            t.resolve(&mut enc);
        }
        let tp4 = std::time::Instant::now();
        let cb = enc.finish();
        let tp5 = std::time::Instant::now();
        r.queue.submit([cb]);
        let tp6 = std::time::Instant::now();
        let ms = |a: std::time::Instant, b: std::time::Instant| (b - a).as_secs_f32() * 1e3;
        self.draw_ms = [
            ms(tp0, tp1),
            ms(tp1, tp2),
            ms(tp2, tp3),
            ms(tp3, tp4),
            ms(tp4, tp5),
            ms(tp5, tp6),
        ];
        // kept until replaced: a capture that follows (the screenshot path) casts the same shadows
        if self.shadow_draws.is_none() {
            self.shadow_draws = shadow_lists;
        }
        if let Some(t) = &mut self.gpu_timer {
            t.collect(&r.device);
        }
    }

    /// Binds the page holding `g` unless it is the one bound already.
    fn bind_page(&self, pass: &mut wgpu::RenderPass<'_>, bound: &mut Option<u32>, g: &GpuMesh) {
        if *bound != Some(g.page) {
            let p = &self.pages[g.page as usize];
            pass.set_vertex_buffer(0, p.vb.slice(..));
            pass.set_index_buffer(p.ib.slice(..), wgpu::IndexFormat::Uint32);
            *bound = Some(g.page);
        }
    }

    /// Draws `instances` of `g` (its page bound) and counts them for the profiler.
    fn draw_mesh(
        &self,
        pass: &mut wgpu::RenderPass<'_>,
        g: &GpuMesh,
        instances: std::ops::Range<u32>,
    ) {
        if g.index_count == 0 {
            return;
        }
        let n = instances.len() as u64;
        self.stat_triangles
            .set(self.stat_triangles.get() + (g.index_count / 3) as u64 * n);
        self.stat_instances.set(self.stat_instances.get() + n);
        pass.draw_indexed(
            g.first_index..g.first_index + g.index_count,
            g.base_vertex as i32,
            instances,
        );
    }

    /// The built-in pipeline of a mesh drawn without its technique: 0-3 opaque and alpha-tested (plain, cutout,
    /// detail, detail cutout), 4 blended, 5 tint, 6 additive effect, 7 effect.
    fn legacy_kind(g: &GpuMesh) -> u8 {
        if g.tint {
            5
        } else if g.blend && g.fx && g.additive {
            6
        } else if g.blend && g.fx {
            7
        } else if g.blend {
            4
        } else if g.detail {
            2 + g.cutout as u8
        } else {
            g.cutout as u8
        }
    }

    fn legacy_pipeline(&self, kind: u8) -> &wgpu::RenderPipeline {
        match kind {
            0 => &self.pipeline,
            1 => &self.pipeline_cutout,
            2 => &self.pipeline_detail,
            3 => &self.pipeline_detail_cutout,
            4 => &self.pipeline_blend,
            6 => &self.pipeline_add,
            7 => &self.pipeline_fx,
            _ => &self.pipeline_tint,
        }
    }

    /// Records the scene pass: the opaque meshes (retail techniques first, then the built-in shading path), the sky
    /// dome, then the blended decals, as the console orders them. Without the retail dome (`set_sky_textures`) the
    /// analytic sky is painted first instead. `m` is the debug-view mode (2 = shaded), `slot` the texture slot of the
    /// grey views, `cube` selects the coarse dome the reflection faces use.
    ///
    /// Draws that share a pipeline, bind group or mesh page are recorded next to each other where the order is free
    /// (opaque and alpha-tested), and nothing is bound again that is bound already.
    #[allow(clippy::too_many_arguments)]
    fn record_scene(
        &self,
        pass: &mut wgpu::RenderPass<'_>,
        frame_bg: &wgpu::BindGroup,
        list: &DrawList,
        base: u32,
        m: f32,
        slot: usize,
        cube: bool,
        view_proj: glam::Mat4,
    ) {
        let draws = &list.draws;
        // where a draw's instances are in the instance buffer (the list starts there at `base`)
        let range_of = |di: usize| draws[di].1.start + base..draws[di].1.end + base;
        pass.set_bind_group(0, frame_bg, &[]);
        if self.dome.is_none() {
            pass.set_pipeline(&self.pipeline_sky);
            pass.draw(0..3, 0..1);
        }
        pass.set_vertex_buffer(1, self.instance_buf.slice(..));
        let mut page_bound = None;
        // Meshes drawn with a retail technique (unless a debug view is showing): opaque and alpha-tested first.
        let use_tech = m >= 1.5;
        if use_tech {
            self.draw_technique_meshes(pass, list, base, &mut page_bound);
        }
        // The built-in path: opaque meshes first, then alpha-tested ones (kinds 0-3); the blended ones go with the
        // transparent surfaces below.
        let mut legacy: Vec<(u8, u32, u32, u32)> = Vec::new();
        for (di, (mesh, _)) in draws.iter().enumerate() {
            let Some(Some(g)) = self.meshes.get(*mesh) else {
                continue;
            };
            if g.soft_particle || (use_tech && g.tech.is_some()) || draws[di].1.is_empty() {
                continue;
            }
            let kind = Self::legacy_kind(g);
            if kind < 4 {
                legacy.push((kind, g.bind_keys[slot].1, g.page, di as u32));
            }
        }
        legacy.sort_unstable();
        let (mut kind_bound, mut bg_bound) = (None, None);
        for &(kind, bg, _, di) in &legacy {
            let Some(Some(g)) = self.meshes.get(draws[di as usize].0) else {
                continue;
            };
            if kind_bound != Some(kind) {
                pass.set_pipeline(self.legacy_pipeline(kind));
                kind_bound = Some(kind);
                bg_bound = None;
            }
            if bg_bound != Some(bg) {
                pass.set_bind_group(1, &g.bind_groups[slot], &[]);
                bg_bound = Some(bg);
            }
            self.bind_page(pass, &mut page_bound, g);
            self.draw_mesh(pass, g, range_of(di as usize));
        }
        if let Some(dome) = &self.dome {
            let mesh = if cube { &dome.cube } else { &dome.main };
            pass.set_pipeline(&dome.pipeline);
            pass.set_bind_group(1, &dome.bg, &[]);
            pass.set_vertex_buffer(0, mesh.vb.slice(..));
            pass.set_vertex_buffer(1, dome.instance.slice(..));
            pass.set_index_buffer(mesh.ib.slice(..), wgpu::IndexFormat::Uint16);
            pass.draw_indexed(0..mesh.count, 0, 0..1);
            pass.set_vertex_buffer(1, self.instance_buf.slice(..));
            page_bound = None;
        }
        // Transparent surfaces share one stable back-to-front order, including glass seen through glass.
        let mut order = Vec::new();
        for (di, (mesh, _)) in draws.iter().enumerate() {
            let instances = list.instances_of(di);
            let Some(Some(g)) = self.meshes.get(*mesh) else {
                continue;
            };
            if g.soft_particle {
                continue;
            }
            let transparent = if use_tech && g.tech.is_some() {
                g.tech.as_ref().is_some_and(|t| t.variant == Variant::Blend)
            } else {
                g.blend || g.tint
            };
            if !transparent {
                continue;
            }
            if instances.is_empty() {
                continue;
            }
            let depth = |matrix: &InstanceMatrix| {
                let centre = glam::Mat4::from_cols_array(matrix).transform_point3(g.centre);
                let clip = view_proj * centre.extend(1.0);
                clip.z / clip.w.max(1e-6)
            };
            if g.sort_transparency {
                for (ii, matrix) in instances.iter().enumerate() {
                    let instance = range_of(di).start + ii as u32;
                    order.push((depth(matrix), *mesh, di, instance..instance + 1));
                }
            } else {
                // Road/decal batches may contain thousands of instances: keep one GPU draw per mesh.
                order.push((depth(&instances[0]), *mesh, di, range_of(di)));
            }
        }
        order.sort_by(|a, b| {
            b.0.total_cmp(&a.0)
                .then(a.1.cmp(&b.1))
                .then(a.3.start.cmp(&b.3.start))
        });
        // the pipeline bound: a technique's (id, variant, damaged), or a built-in kind under id `u64::MAX`
        let (mut pipeline_bound, mut bg_bound): (Option<(u64, u8, bool)>, Option<u32>) =
            (None, None);
        for (_, _, di, range) in order {
            let Some(Some(g)) = self.meshes.get(draws[di].0) else {
                continue;
            };
            if let Some(t) = g.tech.as_ref().filter(|_| use_tech) {
                let want = (t.id, t.variant as u8 | (t.decal_bias as u8) << 4, t.damaged);
                if pipeline_bound != Some(want) {
                    let Some(pipeline) = self
                        .techniques
                        .get(&t.id)
                        .and_then(|e| e.pipelines.get(&t.pipe_key()))
                    else {
                        continue;
                    };
                    pass.set_pipeline(pipeline);
                    pipeline_bound = Some(want);
                    bg_bound = None;
                }
                if bg_bound != Some(t.bg_id) {
                    pass.set_bind_group(1, &t.bg, &[]);
                    bg_bound = Some(t.bg_id);
                }
            } else {
                let kind = Self::legacy_kind(g);
                let kind = if kind < 4 { 4 } else { kind };
                if pipeline_bound != Some((u64::MAX, kind, false)) {
                    pass.set_pipeline(self.legacy_pipeline(kind));
                    pipeline_bound = Some((u64::MAX, kind, false));
                    bg_bound = None;
                }
                let bg = g.bind_keys[slot].1;
                if bg_bound != Some(bg) {
                    pass.set_bind_group(1, &g.bind_groups[slot], &[]);
                    bg_bound = Some(bg);
                }
            }
            self.bind_page(pass, &mut page_bound, g);
            self.draw_mesh(pass, g, range);
        }
    }

    /// Draws the opaque and alpha-tested meshes that have a retail technique, grouped by technique, then by bind group
    /// and page (the blended ones are drawn with the transparent surfaces, in depth order).
    fn draw_technique_meshes(
        &self,
        pass: &mut wgpu::RenderPass<'_>,
        list: &DrawList,
        base: u32,
        page_bound: &mut Option<u32>,
    ) {
        let draws = &list.draws;
        let mut order: Vec<(u8, u64, bool, u32, u32, u32)> = Vec::new();
        for (di, (mesh, range)) in draws.iter().enumerate() {
            let Some(Some(g)) = self.meshes.get(*mesh) else {
                continue;
            };
            let Some(t) = &g.tech else { continue };
            if t.variant == Variant::Blend || range.is_empty() {
                continue;
            }
            order.push((
                t.variant as u8 | (t.decal_bias as u8) << 4,
                t.id,
                t.damaged,
                t.bg_id,
                g.page,
                di as u32,
            ));
        }
        order.sort_unstable();
        let mut current: Option<(u64, PipeKey)> = None;
        let mut bg_bound = None;
        for &(_, _, _, bg, _, di) in &order {
            let Some(Some(g)) = self.meshes.get(draws[di as usize].0) else {
                continue;
            };
            let Some(t) = &g.tech else { continue };
            if current != Some((t.id, t.pipe_key())) {
                let Some(pipeline) = self
                    .techniques
                    .get(&t.id)
                    .and_then(|e| e.pipelines.get(&t.pipe_key()))
                else {
                    continue;
                };
                pass.set_pipeline(pipeline);
                current = Some((t.id, t.pipe_key()));
                bg_bound = None;
            }
            if bg_bound != Some(bg) {
                pass.set_bind_group(1, &t.bg, &[]);
                bg_bound = Some(bg);
            }
            self.bind_page(pass, page_bound, g);
            let r = &draws[di as usize].1;
            self.draw_mesh(pass, g, r.start + base..r.end + base);
        }
    }
}

/// What a technique pipeline is built from, besides the device and the layouts: everything a compile thread needs.
struct PipelineJob {
    id: u64,
    variant: Variant,
    damaged: bool,
    /// The technique's state generation when asked (a result from an older one is stale).
    generation: u32,
    source: String,
    depth_write: bool,
    decal_bias: bool,
}

struct PipelineDone {
    id: u64,
    variant: Variant,
    damaged: bool,
    decal_bias: bool,
    generation: u32,
    pipeline: wgpu::RenderPipeline,
}

/// Threads that build technique pipelines (WGSL translation and the driver's compile: 5-10 ms each, which used to land
/// in whichever frame first drew a technique).
struct PipelineCompiler {
    tx: std::sync::mpsc::Sender<PipelineJob>,
    rx: std::sync::mpsc::Receiver<PipelineDone>,
    pending: std::collections::HashSet<(u64, PipeKey)>,
}

impl PipelineCompiler {
    fn spawn(
        d: &wgpu::Device,
        ubl: &wgpu::BindGroupLayout,
        ttex_layout: &wgpu::BindGroupLayout,
        threads: usize,
    ) -> Self {
        let (tx, jobs) = std::sync::mpsc::channel::<PipelineJob>();
        let (done_tx, rx) = std::sync::mpsc::channel();
        let jobs = std::sync::Arc::new(std::sync::Mutex::new(jobs));
        for k in 0..threads {
            let (d, ubl, ttex, jobs, done_tx) = (
                d.clone(),
                ubl.clone(),
                ttex_layout.clone(),
                jobs.clone(),
                done_tx.clone(),
            );
            let _ = std::thread::Builder::new()
                .name(format!("pipeline-compiler-{k}"))
                .spawn(move || loop {
                    // the lock is held only to take the next job
                    let job = match jobs.lock().map(|j| j.recv()) {
                        Ok(Ok(job)) => job,
                        _ => break,
                    };
                    let pipeline = build_technique_pipeline(&d, &ubl, &ttex, &job);
                    if done_tx
                        .send(PipelineDone {
                            id: job.id,
                            variant: job.variant,
                            damaged: job.damaged,
                            decal_bias: job.decal_bias,
                            generation: job.generation,
                            pipeline,
                        })
                        .is_err()
                    {
                        break;
                    }
                });
        }
        Self {
            tx,
            rx,
            pending: Default::default(),
        }
    }
}

fn build_technique_pipeline(
    d: &wgpu::Device,
    ubl: &wgpu::BindGroupLayout,
    ttex_layout: &wgpu::BindGroupLayout,
    job: &PipelineJob,
) -> wgpu::RenderPipeline {
    let module = d.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some(if job.damaged {
            "technique_damaged"
        } else {
            "technique"
        }),
        source: wgpu::ShaderSource::Wgsl(job.source.as_str().into()),
    });
    let layout = d.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("technique_pl"),
        bind_group_layouts: &[ubl, ttex_layout],
        push_constant_ranges: &[],
    });
    let vattrs = wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Float32x2, 3 => Unorm8x4, 8 => Float32x2, 9 => Float32x3, 10 => Uint8x4, 11 => Unorm8x4];
    let iattrs =
        wgpu::vertex_attr_array![4 => Float32x4, 5 => Float32x4, 6 => Float32x4, 7 => Float32x4];
    let blend = job.variant == Variant::Blend;
    d.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some("technique"),
        layout: Some(&layout),
        vertex: wgpu::VertexState {
            module: &module,
            entry_point: Some("tvs"),
            compilation_options: Default::default(),
            buffers: &[
                wgpu::VertexBufferLayout {
                    array_stride: std::mem::size_of::<Vertex>() as u64,
                    step_mode: wgpu::VertexStepMode::Vertex,
                    attributes: &vattrs,
                },
                wgpu::VertexBufferLayout {
                    array_stride: 64,
                    step_mode: wgpu::VertexStepMode::Instance,
                    attributes: &iattrs,
                },
            ],
        },
        fragment: Some(wgpu::FragmentState {
            module: &module,
            entry_point: Some("tfs"),
            compilation_options: Default::default(),
            targets: &[Some(wgpu::ColorTargetState {
                format: HDR_FORMAT,
                blend: blend.then_some(wgpu::BlendState::ALPHA_BLENDING),
                write_mask: wgpu::ColorWrites::ALL,
            })],
        }),
        primitive: wgpu::PrimitiveState {
            cull_mode: None,
            ..Default::default()
        },
        depth_stencil: Some(wgpu::DepthStencilState {
            format: DEPTH_FORMAT,
            depth_write_enabled: job.depth_write,
            depth_compare: wgpu::CompareFunction::Less,
            stencil: Default::default(),
            // road markings and the like are pulled towards the eye so they win over the surface under them; a vehicle's
            // blended meshes (the torn-edge layer under the paint) must stay behind it
            bias: if blend && job.decal_bias {
                wgpu::DepthBiasState {
                    constant: -8,
                    slope_scale: -2.0,
                    clamp: 0.0,
                }
            } else {
                Default::default()
            },
        }),
        multisample: Default::default(),
        multiview: None,
        cache: None,
    })
}

/// The reflection cube map: six render-target faces, their depth buffer, and the textures keeping them alive.
struct EnvCube {
    faces: [wgpu::TextureView; 6],
    depth: wgpu::TextureView,
    _texture: wgpu::Texture,
    _dummy: wgpu::Texture,
}

/// Creates the reflection cube (RGBA16F, like the scene target, `ENV_FACE_SIZE` square), a one-texel black cube for
/// the passes that draw into it, and the views: the per-face render targets, the cube, and the dummy cube.
fn create_env_cube(d: &wgpu::Device) -> (EnvCube, wgpu::TextureView, wgpu::TextureView) {
    let cube = |label: &str, size: u32, usage: wgpu::TextureUsages| {
        d.create_texture(&wgpu::TextureDescriptor {
            label: Some(label),
            size: wgpu::Extent3d {
                width: size,
                height: size,
                depth_or_array_layers: 6,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: HDR_FORMAT,
            usage,
            view_formats: &[],
        })
    };
    let texture = cube(
        "env_cube",
        lighting::ENV_FACE_SIZE,
        wgpu::TextureUsages::RENDER_ATTACHMENT
            | wgpu::TextureUsages::TEXTURE_BINDING
            | wgpu::TextureUsages::COPY_SRC,
    );
    let dummy = cube("env_cube_dummy", 1, wgpu::TextureUsages::TEXTURE_BINDING);
    let as_cube = |t: &wgpu::Texture| {
        t.create_view(&wgpu::TextureViewDescriptor {
            dimension: Some(wgpu::TextureViewDimension::Cube),
            ..Default::default()
        })
    };
    let faces = std::array::from_fn(|k| {
        texture.create_view(&wgpu::TextureViewDescriptor {
            label: Some("env_face"),
            dimension: Some(wgpu::TextureViewDimension::D2),
            base_array_layer: k as u32,
            array_layer_count: Some(1),
            ..Default::default()
        })
    });
    let depth = d
        .create_texture(&wgpu::TextureDescriptor {
            label: Some("env_depth"),
            size: wgpu::Extent3d {
                width: lighting::ENV_FACE_SIZE,
                height: lighting::ENV_FACE_SIZE,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: DEPTH_FORMAT,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            view_formats: &[],
        })
        .create_view(&Default::default());
    let (cube_view, dummy_view) = (as_cube(&texture), as_cube(&dummy));
    (
        EnvCube {
            faces,
            depth,
            _texture: texture,
            _dummy: dummy,
        },
        cube_view,
        dummy_view,
    )
}

fn new_instance_buffer(d: &wgpu::Device, capacity: u64) -> wgpu::Buffer {
    d.create_buffer(&wgpu::BufferDescriptor {
        label: Some("instances"),
        size: capacity * 64,
        usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    })
}

/// Box-filtered mip chain of an RGBA8 image, level 0 first (all levels concatenated, as `LayerMajor` expects).
/// The texture's mip chain, level 0 first, and its level count (a 1x1 or malformed texture is its only level). Pure
/// CPU work: the model-loading worker builds it off the frame.
pub fn texture_mips(width: u32, height: u32, rgba: Vec<u8>) -> (Vec<u8>, u32) {
    if width * height <= 1 || rgba.len() != (width * height * 4) as usize {
        return (rgba, 1);
    }
    let mut data = rgba;
    let (mut w, mut h) = (width as usize, height as usize);
    let mut start = 0;
    let mut levels = 1;
    while w > 1 || h > 1 {
        let (nw, nh) = ((w / 2).max(1), (h / 2).max(1));
        let next_start = data.len();
        data.resize(next_start + nw * nh * 4, 0);
        let (prev, next) = data.split_at_mut(next_start);
        let prev = &prev[start..];
        for y in 0..nh {
            for x in 0..nw {
                let mut acc = [0u32; 4];
                for (dx, dy) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                    let (sx, sy) = ((x * 2 + dx).min(w - 1), (y * 2 + dy).min(h - 1));
                    for c in 0..4 {
                        acc[c] += prev[(sy * w + sx) * 4 + c] as u32;
                    }
                }
                for c in 0..4 {
                    next[(y * nw + x) * 4 + c] = ((acc[c] + 2) / 4) as u8;
                }
            }
        }
        start = next_start;
        (w, h) = (nw, nh);
        levels += 1;
    }
    (data, levels)
}

fn upload_texture(r: &Renderer, t: &TextureData) -> wgpu::TextureView {
    let (data, levels) = texture_mips(t.width, t.height, t.rgba.clone());
    upload_texture_mips(r, t.width, t.height, TexelFormat::Rgba8, &data, levels)
}

fn upload_texture_mips(
    r: &Renderer,
    width: u32,
    height: u32,
    format: TexelFormat,
    data: &[u8],
    levels: u32,
) -> wgpu::TextureView {
    r.device
        .create_texture_with_data(
            &r.queue,
            &wgpu::TextureDescriptor {
                label: None,
                size: wgpu::Extent3d {
                    width,
                    height,
                    depth_or_array_layers: 1,
                },
                mip_level_count: levels,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format: format.wgpu(),
                usage: wgpu::TextureUsages::TEXTURE_BINDING,
                view_formats: &[],
            },
            wgpu::util::TextureDataOrder::LayerMajor,
            data,
        )
        .create_view(&Default::default())
}

#[cfg(test)]
mod visual_tests {
    use super::*;
    #[test]
    fn soft_particle_shader_validates_with_sampled_scene_depth() {
        let src = format!("{FRAME_WGSL}{SHADER_BODY}");
        let module = naga::front::wgsl::parse_str(&src)
            .unwrap_or_else(|e| panic!("{}", e.emit_to_string(&src)));
        naga::valid::Validator::new(
            naga::valid::ValidationFlags::all(),
            naga::valid::Capabilities::all(),
        )
        .validate(&module)
        .unwrap();
    }

    #[test]
    fn particle_depth_fade_hides_occluded_fragments_and_softens_road_intersections() {
        let projection = glam::Mat4::perspective_rh(1.0, 1.0, 0.3, 1600.0);
        let a = -projection.z_axis.z;
        let b = projection.w_axis.z;
        let depth = |metres: f32| a + b / metres;
        let fade = |scene: f32, particle: f32| {
            ((b / (depth(scene) - a) - b / (depth(particle) - a)) / 0.15).clamp(0.0, 1.0)
        };
        assert_eq!(fade(5.0, 6.0), 0.0, "behind the bumper or road");
        assert_eq!(fade(5.0, 5.0), 0.0);
        assert!((fade(5.075, 5.0) - 0.5).abs() < 1e-3);
        assert_eq!(fade(6.0, 5.0), 1.0);
    }
}
