//! Instanced textured-mesh drawing used by the viewer. Deliberately basic:
//! one pipeline, up to `SLOTS` texture slots per mesh, headlight-style shading.
//! Meshes and textures are added incrementally (streaming); each frame the caller
//! passes, per mesh, the model matrices of its visible instances.
//! Empty slots bind a magenta 1x1 texture so they are obvious in Slot mode.

use crate::{Renderer, DEPTH_FORMAT};
use bytemuck::{Pod, Zeroable};
use std::collections::HashMap;
use wgpu::util::DeviceExt;

pub const SLOTS: usize = 4;
/// Instance transforms are 4x4 column-major matrices.
pub type InstanceMatrix = [f32; 16];

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct Vertex {
    pub pos: [f32; 3],
    pub nrm: [f32; 3],
    pub uv: [f32; 2],
    /// Baked vertex colour, RGBA8.
    pub color: [u8; 4],
}

/// CPU-side texture (RGBA8).
pub struct TextureData {
    pub width: u32,
    pub height: u32,
    pub rgba: Vec<u8>,
}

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

struct GpuMesh {
    vb: wgpu::Buffer,
    ib: wgpu::Buffer,
    index_count: u32,
    bind_groups: Vec<wgpu::BindGroup>,
    cutout: bool,
    blend: bool,
    detail: bool,
}

pub struct Scene {
    /// Multiply textures by baked vertex colours.
    pub vertex_colors: bool,
    pipeline: wgpu::RenderPipeline,
    pipeline_cutout: wgpu::RenderPipeline,
    pipeline_blend: wgpu::RenderPipeline,
    pipeline_detail: wgpu::RenderPipeline,
    pipeline_detail_cutout: wgpu::RenderPipeline,
    uniform_buf: wgpu::Buffer,
    uniform_bg: wgpu::BindGroup,
    tex_layout: wgpu::BindGroupLayout,
    sampler: wgpu::Sampler,
    missing: wgpu::TextureView,
    textures: HashMap<u64, wgpu::TextureView>,
    meshes: Vec<Option<GpuMesh>>,
    free_meshes: Vec<usize>,
    instance_buf: wgpu::Buffer,
    instance_capacity: u64,
    /// Instances drawn in the last frame (for statistics).
    pub last_instances: usize,
    pub last_draws: usize,
}

const SHADER: &str = r#"
struct U { view_proj: mat4x4<f32>, params: vec4<f32> };
@group(0) @binding(0) var<uniform> u: U;
@group(1) @binding(0) var tex: texture_2d<f32>;
@group(1) @binding(1) var samp: sampler;
@group(1) @binding(2) var tex2: texture_2d<f32>;
struct VOut { @builtin(position) p: vec4<f32>, @location(0) n: vec3<f32>, @location(1) uv: vec2<f32>, @location(2) col: vec4<f32> };
@vertex fn vs(
    @location(0) pos: vec3<f32>, @location(1) n: vec3<f32>, @location(2) uv: vec2<f32>, @location(3) col: vec4<f32>,
    @location(4) m0: vec4<f32>, @location(5) m1: vec4<f32>, @location(6) m2: vec4<f32>, @location(7) m3: vec4<f32>,
) -> VOut {
    let model = mat4x4<f32>(m0, m1, m2, m3);
    var o: VOut;
    o.p = u.view_proj * (model * vec4<f32>(pos, 1.0));
    o.n = (model * vec4<f32>(n, 0.0)).xyz;
    o.uv = uv;
    o.col = col;
    return o;
}
fn shade(i: VOut, cutout: bool) -> vec4<f32> {
    let n = normalize(i.n);
    let l = normalize(vec3<f32>(0.4, 0.8, 0.5));
    let diff = 0.25 + 0.75 * max(dot(n, l), 0.0);
    if (u.params.x < 0.5) { return vec4<f32>(vec3<f32>(0.75) * diff, 1.0); }
    if (u.params.x < 1.5) { return vec4<f32>(n * 0.5 + 0.5, 1.0); }
    let c = textureSample(tex, samp, i.uv);
    if (cutout && c.a < 0.5) { discard; }
    var tint = vec3<f32>(1.0);
    if (u.params.y > 0.5) { tint = i.col.rgb; }
    return vec4<f32>(c.rgb * tint * diff, 1.0);
}
fn shade_blend(i: VOut) -> vec4<f32> {
    let n = normalize(i.n);
    let l = normalize(vec3<f32>(0.4, 0.8, 0.5));
    let diff = 0.25 + 0.75 * max(dot(n, l), 0.0);
    let c = textureSample(tex, samp, i.uv);
    if (u.params.x < 1.5) { discard; }
    if (c.a < 0.01) { discard; }
    var tint = vec3<f32>(1.0);
    if (u.params.y > 0.5) { tint = i.col.rgb; }
    return vec4<f32>(c.rgb * tint * diff, c.a);
}
fn shade_detail(i: VOut, cutout: bool) -> vec4<f32> {
    if (u.params.x < 1.5) { return shade(i, cutout); }
    let n = normalize(i.n);
    let l = normalize(vec3<f32>(0.4, 0.8, 0.5));
    let diff = 0.25 + 0.75 * max(dot(n, l), 0.0);
    let c = textureSample(tex, samp, i.uv);
    if (cutout && c.a < 0.5) { discard; }
    var rgb = c.rgb;
    if (u.params.x < 2.5) { rgb = rgb * textureSample(tex2, samp, i.uv * 12.0).rgb * 2.0; }
    var tint = vec3<f32>(1.0);
    if (u.params.y > 0.5) { tint = i.col.rgb; }
    return vec4<f32>(rgb * tint * diff, 1.0);
}
@fragment fn fs_detail(i: VOut) -> @location(0) vec4<f32> { return shade_detail(i, false); }
@fragment fn fs_detail_cutout(i: VOut) -> @location(0) vec4<f32> { return shade_detail(i, true); }
@fragment fn fs_blend(i: VOut) -> @location(0) vec4<f32> { return shade_blend(i); }
@fragment fn fs(i: VOut) -> @location(0) vec4<f32> { return shade(i, false); }
@fragment fn fs_cutout(i: VOut) -> @location(0) vec4<f32> { return shade(i, true); }
"#;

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
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX | wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            }],
        });
        let uniform_bg = d.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("u_bg"),
            layout: &ubl,
            entries: &[wgpu::BindGroupEntry { binding: 0, resource: uniform_buf.as_entire_binding() }],
        });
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
            ],
        });
        let module = d.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("scene"),
            source: wgpu::ShaderSource::Wgsl(SHADER.into()),
        });
        let pl = d.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("scene_pl"),
            bind_group_layouts: &[&ubl, &tex_layout],
            push_constant_ranges: &[],
        });
        let vattrs = wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Float32x2, 3 => Unorm8x4];
        let iattrs = wgpu::vertex_attr_array![4 => Float32x4, 5 => Float32x4, 6 => Float32x4, 7 => Float32x4];
        let make_pipeline = |fs_entry: &str, blend: bool| d.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("scene"),
            layout: Some(&pl),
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
                    format: r.config.format,
                    blend: if blend { Some(wgpu::BlendState::ALPHA_BLENDING) } else { None },
                    write_mask: wgpu::ColorWrites::ALL,
                })],
            }),
            // Winding is not established yet, so draw both sides.
            primitive: wgpu::PrimitiveState { cull_mode: None, ..Default::default() },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: DEPTH_FORMAT,
                depth_write_enabled: !blend,
                depth_compare: wgpu::CompareFunction::Less,
                stencil: Default::default(),
                bias: if blend { wgpu::DepthBiasState { constant: -8, slope_scale: -2.0, clamp: 0.0 } } else { Default::default() },
            }),
            multisample: Default::default(),
            multiview: None,
            cache: None,
        });
        let pipeline = make_pipeline("fs", false);
        let pipeline_cutout = make_pipeline("fs_cutout", false);
        let pipeline_blend = make_pipeline("fs_blend", true);
        let pipeline_detail = make_pipeline("fs_detail", false);
        let pipeline_detail_cutout = make_pipeline("fs_detail_cutout", false);
        let sampler = d.create_sampler(&wgpu::SamplerDescriptor {
            address_mode_u: wgpu::AddressMode::Repeat,
            address_mode_v: wgpu::AddressMode::Repeat,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            ..Default::default()
        });
        let missing = upload_texture(r, &TextureData { width: 1, height: 1, rgba: vec![255, 0, 255, 255] });
        let instance_capacity = 1 << 16;
        let instance_buf = new_instance_buffer(d, instance_capacity);
        Scene {
            vertex_colors: true,
            pipeline,
            pipeline_cutout,
            pipeline_blend,
            pipeline_detail,
            pipeline_detail_cutout,
            uniform_buf,
            uniform_bg,
            tex_layout,
            sampler,
            missing,
            textures: HashMap::new(),
            meshes: Vec::new(),
            free_meshes: Vec::new(),
            instance_buf,
            instance_capacity,
            last_instances: 0,
            last_draws: 0,
        }
    }

    pub fn has_texture(&self, key: u64) -> bool {
        self.textures.contains_key(&key)
    }

    pub fn texture_count(&self) -> usize {
        self.textures.len()
    }

    /// Upload a texture under `key`. Must be called before meshes referencing it are added.
    pub fn add_texture(&mut self, r: &Renderer, key: u64, t: &TextureData) {
        self.textures.insert(key, upload_texture(r, t));
    }

    /// Upload a mesh; returns its id for `render`.
    pub fn add_mesh(&mut self, r: &Renderer, m: &MeshData) -> usize {
        let d = &r.device;
        let detail_view = m.slots[1].and_then(|k| self.textures.get(&k)).unwrap_or(&self.missing);
        let bind_groups = (0..SLOTS)
            .map(|s| {
                let v = m.slots[s].and_then(|k| self.textures.get(&k)).unwrap_or(&self.missing);
                d.create_bind_group(&wgpu::BindGroupDescriptor {
                    label: None,
                    layout: &self.tex_layout,
                    entries: &[
                        wgpu::BindGroupEntry { binding: 0, resource: wgpu::BindingResource::TextureView(v) },
                        wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::Sampler(&self.sampler) },
                        wgpu::BindGroupEntry { binding: 2, resource: wgpu::BindingResource::TextureView(detail_view) },
                    ],
                })
            })
            .collect();
        let gpu = GpuMesh {
            vb: d.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: None,
                contents: bytemuck::cast_slice(&m.vertices),
                usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            }),
            ib: d.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: None,
                contents: bytemuck::cast_slice(&m.indices),
                usage: wgpu::BufferUsages::INDEX,
            }),
            index_count: m.indices.len() as u32,
            bind_groups,
            cutout: m.cutout,
            blend: m.blend,
            detail: m.detail,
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

    /// Replace a mesh's vertices (same count as the uploaded mesh), e.g. after deformation.
    pub fn update_mesh_vertices(&self, r: &Renderer, id: usize, vertices: &[Vertex]) {
        if let Some(Some(m)) = self.meshes.get(id) {
            r.queue.write_buffer(&m.vb, 0, bytemuck::cast_slice(vertices));
        }
    }

    /// Free a mesh's GPU buffers (its id may be reused by a later `add_mesh`).
    pub fn remove_mesh(&mut self, id: usize) {
        if let Some(slot) = self.meshes.get_mut(id) {
            if slot.take().is_some() {
                self.free_meshes.push(id);
            }
        }
    }

    /// Drop a texture; meshes already holding a bind group keep it alive until removed.
    pub fn remove_texture(&mut self, key: u64) {
        self.textures.remove(&key);
    }

    pub fn mesh_count(&self) -> usize {
        self.meshes.len() - self.free_meshes.len()
    }

    /// Draw into the window surface and present. `draws` = (mesh id, instance matrices).
    pub fn render(
        &mut self,
        r: &mut Renderer,
        view_proj: glam::Mat4,
        mode: Mode,
        clear: [f64; 3],
        draws: &[(usize, Vec<InstanceMatrix>)],
    ) {
        let frame = match r.surface.get_current_texture() {
            Ok(f) => f,
            Err(_) => {
                r.surface.configure(&r.device, &r.config);
                return;
            }
        };
        let view = frame.texture.create_view(&Default::default());
        self.draw(r, &view, &r.depth, view_proj, mode, clear, draws);
        frame.present();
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
        draws: &[(usize, Vec<InstanceMatrix>)],
    ) -> Vec<u8> {
        let fmt = r.config.format;
        let tex = r.device.create_texture(&wgpu::TextureDescriptor {
            label: Some("capture"),
            size: wgpu::Extent3d { width: w, height: h, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: fmt,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
            view_formats: &[],
        });
        let view = tex.create_view(&Default::default());
        let depth = crate::make_depth(&r.device, w, h);
        self.draw(r, &view, &depth, view_proj, mode, clear, draws);
        let row = (w * 4).div_ceil(256) * 256;
        let buf = r.device.create_buffer(&wgpu::BufferDescriptor {
            label: None,
            size: (row * h) as u64,
            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });
        let mut enc = r.device.create_command_encoder(&Default::default());
        enc.copy_texture_to_buffer(
            wgpu::TexelCopyTextureInfo { texture: &tex, mip_level: 0, origin: wgpu::Origin3d::ZERO, aspect: wgpu::TextureAspect::All },
            wgpu::TexelCopyBufferInfo {
                buffer: &buf,
                layout: wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(row), rows_per_image: Some(h) },
            },
            wgpu::Extent3d { width: w, height: h, depth_or_array_layers: 1 },
        );
        r.queue.submit([enc.finish()]);
        buf.slice(..).map_async(wgpu::MapMode::Read, |_| {});
        let _ = r.device.poll(wgpu::PollType::Wait);
        let data = buf.slice(..).get_mapped_range();
        let bgra = matches!(fmt, wgpu::TextureFormat::Bgra8Unorm | wgpu::TextureFormat::Bgra8UnormSrgb);
        let mut out = Vec::with_capacity((w * h * 4) as usize);
        for y in 0..h as usize {
            for px in data[y * row as usize..][..w as usize * 4].chunks_exact(4) {
                out.extend_from_slice(&if bgra { [px[2], px[1], px[0], px[3]] } else { [px[0], px[1], px[2], px[3]] });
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
        view_proj: glam::Mat4,
        mode: Mode,
        clear: [f64; 3],
        draws: &[(usize, Vec<InstanceMatrix>)],
    ) {
        let (m, slot) = match mode {
            Mode::Grey => (0.0, 0),
            Mode::Normals => (1.0, 0),
            Mode::Slot(s) => (2.0, s.min(SLOTS - 1)),
        };
        r.queue.write_buffer(
            &self.uniform_buf,
            0,
            bytemuck::bytes_of(&Uniforms { view_proj: view_proj.to_cols_array_2d(), params: [m, self.vertex_colors as u32 as f32, 0.0, 0.0] }),
        );
        // Pack all instance matrices into one buffer; remember each draw's range.
        let total: usize = draws.iter().map(|(_, v)| v.len()).sum();
        if total as u64 > self.instance_capacity {
            self.instance_capacity = (total as u64).next_power_of_two();
            self.instance_buf = new_instance_buffer(&r.device, self.instance_capacity);
        }
        let mut packed: Vec<InstanceMatrix> = Vec::with_capacity(total);
        let mut ranges = Vec::with_capacity(draws.len());
        for (_, v) in draws {
            let start = packed.len() as u32;
            packed.extend_from_slice(v);
            ranges.push(start..packed.len() as u32);
        }
        if !packed.is_empty() {
            r.queue.write_buffer(&self.instance_buf, 0, bytemuck::cast_slice(&packed));
        }
        self.last_instances = total;
        self.last_draws = draws.len();

        let mut enc = r.device.create_command_encoder(&Default::default());
        {
            let mut pass = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("scene"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view,
                    resolve_target: None,
                    depth_slice: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color { r: clear[0], g: clear[1], b: clear[2], a: 1.0 }),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: depth,
                    depth_ops: Some(wgpu::Operations { load: wgpu::LoadOp::Clear(1.0), store: wgpu::StoreOp::Store }),
                    stencil_ops: None,
                }),
                ..Default::default()
            });
            pass.set_bind_group(0, &self.uniform_bg, &[]);
            pass.set_vertex_buffer(1, self.instance_buf.slice(..));
            // Opaque meshes first, then alpha-tested ones.
            for kind in 0..5 {
                pass.set_pipeline(match kind {
                    0 => &self.pipeline,
                    1 => &self.pipeline_cutout,
                    2 => &self.pipeline_detail,
                    3 => &self.pipeline_detail_cutout,
                    _ => &self.pipeline_blend,
                });
                for ((mesh, _), range) in draws.iter().zip(&ranges) {
                    let Some(Some(g)) = self.meshes.get(*mesh) else { continue };
                    let this = if g.blend { 4 } else if g.detail { 2 + g.cutout as i32 } else { g.cutout as i32 };
                    if this != kind {
                        continue;
                    }
                    pass.set_bind_group(1, &g.bind_groups[slot], &[]);
                    pass.set_vertex_buffer(0, g.vb.slice(..));
                    pass.set_index_buffer(g.ib.slice(..), wgpu::IndexFormat::Uint32);
                    pass.draw_indexed(0..g.index_count, 0, range.clone());
                }
            }
        }
        r.queue.submit([enc.finish()]);
    }
}

fn new_instance_buffer(d: &wgpu::Device, capacity: u64) -> wgpu::Buffer {
    d.create_buffer(&wgpu::BufferDescriptor {
        label: Some("instances"),
        size: capacity * 64,
        usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    })
}

fn upload_texture(r: &Renderer, t: &TextureData) -> wgpu::TextureView {
    r.device
        .create_texture_with_data(
            &r.queue,
            &wgpu::TextureDescriptor {
                label: None,
                size: wgpu::Extent3d { width: t.width, height: t.height, depth_or_array_layers: 1 },
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format: wgpu::TextureFormat::Rgba8Unorm,
                usage: wgpu::TextureUsages::TEXTURE_BINDING,
                view_formats: &[],
            },
            wgpu::util::TextureDataOrder::LayerMajor,
            &t.rgba,
        )
        .create_view(&Default::default())
}
