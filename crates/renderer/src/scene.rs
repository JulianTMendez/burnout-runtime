//! Simple textured-mesh drawing used by the model viewer. Deliberately basic:
//! one pipeline, up to `SLOTS` texture slots per mesh, headlight-style shading.
//! Empty slots bind a magenta 1x1 texture so they are obvious in Slot mode.

use crate::{Renderer, DEPTH_FORMAT};
use bytemuck::{Pod, Zeroable};
use std::collections::HashMap;
use wgpu::util::DeviceExt;

pub const SLOTS: usize = 4;

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct Vertex {
    pub pos: [f32; 3],
    pub nrm: [f32; 3],
    pub uv: [f32; 2],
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
    /// x = mode (0 grey, 1 normals, 2 slot texture)
    params: [f32; 4],
}

struct GpuMesh {
    vb: wgpu::Buffer,
    ib: wgpu::Buffer,
    index_count: u32,
    bind_groups: Vec<wgpu::BindGroup>,
}

pub struct Scene {
    pipeline: wgpu::RenderPipeline,
    uniform_buf: wgpu::Buffer,
    uniform_bg: wgpu::BindGroup,
    meshes: Vec<GpuMesh>,
}

const SHADER: &str = r#"
struct U { view_proj: mat4x4<f32>, params: vec4<f32> };
@group(0) @binding(0) var<uniform> u: U;
@group(1) @binding(0) var tex: texture_2d<f32>;
@group(1) @binding(1) var samp: sampler;
struct VOut { @builtin(position) p: vec4<f32>, @location(0) n: vec3<f32>, @location(1) uv: vec2<f32> };
@vertex fn vs(@location(0) pos: vec3<f32>, @location(1) n: vec3<f32>, @location(2) uv: vec2<f32>) -> VOut {
    var o: VOut;
    o.p = u.view_proj * vec4<f32>(pos, 1.0);
    o.n = n;
    o.uv = uv;
    return o;
}
@fragment fn fs(i: VOut) -> @location(0) vec4<f32> {
    let n = normalize(i.n);
    let l = normalize(vec3<f32>(0.4, 0.8, 0.5));
    let diff = 0.25 + 0.75 * max(dot(n, l), 0.0);
    if (u.params.x < 0.5) { return vec4<f32>(vec3<f32>(0.75) * diff, 1.0); }
    if (u.params.x < 1.5) { return vec4<f32>(n * 0.5 + 0.5, 1.0); }
    let c = textureSample(tex, samp, i.uv);
    return vec4<f32>(c.rgb * diff, 1.0);
}
"#;

impl Scene {
    pub fn new(r: &Renderer, meshes: &[MeshData], textures: &HashMap<u64, TextureData>) -> Self {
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
        let tbl = d.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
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
            bind_group_layouts: &[&ubl, &tbl],
            push_constant_ranges: &[],
        });
        let attrs = wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Float32x2];
        let pipeline = d.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("scene"),
            layout: Some(&pl),
            vertex: wgpu::VertexState {
                module: &module,
                entry_point: Some("vs"),
                compilation_options: Default::default(),
                buffers: &[wgpu::VertexBufferLayout {
                    array_stride: std::mem::size_of::<Vertex>() as u64,
                    step_mode: wgpu::VertexStepMode::Vertex,
                    attributes: &attrs,
                }],
            },
            fragment: Some(wgpu::FragmentState {
                module: &module,
                entry_point: Some("fs"),
                compilation_options: Default::default(),
                targets: &[Some(wgpu::ColorTargetState {
                    format: r.config.format,
                    blend: None,
                    write_mask: wgpu::ColorWrites::ALL,
                })],
            }),
            // Winding is not established yet, so draw both sides.
            primitive: wgpu::PrimitiveState { cull_mode: None, ..Default::default() },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: DEPTH_FORMAT,
                depth_write_enabled: true,
                depth_compare: wgpu::CompareFunction::Less,
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: Default::default(),
            multiview: None,
            cache: None,
        });
        let sampler = d.create_sampler(&wgpu::SamplerDescriptor {
            address_mode_u: wgpu::AddressMode::Repeat,
            address_mode_v: wgpu::AddressMode::Repeat,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            ..Default::default()
        });
        let make_tex = |t: &TextureData| {
            d.create_texture_with_data(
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
        };
        let missing = make_tex(&TextureData { width: 1, height: 1, rgba: vec![255, 0, 255, 255] });
        let views: HashMap<u64, wgpu::TextureView> = textures.iter().map(|(k, t)| (*k, make_tex(t))).collect();
        let gpu = meshes
            .iter()
            .map(|m| {
                let bind_groups = (0..SLOTS)
                    .map(|s| {
                        let v = m.slots[s].and_then(|k| views.get(&k)).unwrap_or(&missing);
                        d.create_bind_group(&wgpu::BindGroupDescriptor {
                            label: None,
                            layout: &tbl,
                            entries: &[
                                wgpu::BindGroupEntry { binding: 0, resource: wgpu::BindingResource::TextureView(v) },
                                wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::Sampler(&sampler) },
                            ],
                        })
                    })
                    .collect();
                GpuMesh {
                    vb: d.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                        label: None,
                        contents: bytemuck::cast_slice(&m.vertices),
                        usage: wgpu::BufferUsages::VERTEX,
                    }),
                    ib: d.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                        label: None,
                        contents: bytemuck::cast_slice(&m.indices),
                        usage: wgpu::BufferUsages::INDEX,
                    }),
                    index_count: m.indices.len() as u32,
                    bind_groups,
                }
            })
            .collect();
        Scene { pipeline, uniform_buf, uniform_bg, meshes: gpu }
    }

    /// Draw into the window surface and present.
    pub fn render(&self, r: &mut Renderer, view_proj: glam::Mat4, mode: Mode, clear: [f64; 3]) {
        let frame = match r.surface.get_current_texture() {
            Ok(f) => f,
            Err(_) => {
                r.surface.configure(&r.device, &r.config);
                return;
            }
        };
        let view = frame.texture.create_view(&Default::default());
        self.draw(r, &view, &r.depth, view_proj, mode, clear);
        frame.present();
    }

    /// Draw offscreen at `w` x `h` and return tightly packed RGBA8 pixels.
    pub fn capture(&self, r: &Renderer, w: u32, h: u32, view_proj: glam::Mat4, mode: Mode, clear: [f64; 3]) -> Vec<u8> {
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
        self.draw(r, &view, &depth, view_proj, mode, clear);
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

    fn draw(
        &self,
        r: &Renderer,
        view: &wgpu::TextureView,
        depth: &wgpu::TextureView,
        view_proj: glam::Mat4,
        mode: Mode,
        clear: [f64; 3],
    ) {
        let (m, slot) = match mode {
            Mode::Grey => (0.0, 0),
            Mode::Normals => (1.0, 0),
            Mode::Slot(s) => (2.0, s.min(SLOTS - 1)),
        };
        r.queue.write_buffer(
            &self.uniform_buf,
            0,
            bytemuck::bytes_of(&Uniforms { view_proj: view_proj.to_cols_array_2d(), params: [m, 0.0, 0.0, 0.0] }),
        );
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
            pass.set_pipeline(&self.pipeline);
            pass.set_bind_group(0, &self.uniform_bg, &[]);
            for g in &self.meshes {
                pass.set_bind_group(1, &g.bind_groups[slot], &[]);
                pass.set_vertex_buffer(0, g.vb.slice(..));
                pass.set_index_buffer(g.ib.slice(..), wgpu::IndexFormat::Uint32);
                pass.draw_indexed(0..g.index_count, 0, 0..1);
            }
        }
        r.queue.submit([enc.finish()]);
    }
}
