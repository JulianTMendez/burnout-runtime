//! wgpu backend. Phase 0: surface + clear pass only.

use anyhow::{Context, Result};
use std::sync::Arc;
use winit::window::Window;

pub mod gpu_timer;
pub mod hud;
pub mod lighting;
pub mod postfx;
pub mod scene;
pub mod sky;
pub mod technique;

const DEPTH_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;

/// The optional GPU features the renderer found and turned on (see `Renderer::new`); everything here has a fallback.
#[derive(Clone, Copy, Debug, Default)]
pub struct GpuCaps {
    /// BC1/BC3 (DXT1/DXT5) textures can be sampled: the retail texture blocks are uploaded as stored.
    pub bc: bool,
    pub etc2: bool,
    pub astc: bool,
    /// Timestamp queries are on (only when `BP_GPU_PROFILE` asked for them).
    pub timestamps: bool,
    pub max_texture_2d: u32,
}

/// The backends to try, in order: `BP_BACKEND` = vulkan | gl | dx12 | metal picks one; otherwise the primary backend
/// of the platform (Vulkan on Android and Linux) and then OpenGL ES / GL as the fallback where that is missing.
fn backend_order() -> Vec<wgpu::Backends> {
    match std::env::var("BP_BACKEND").ok().as_deref() {
        Some("vulkan") => vec![wgpu::Backends::VULKAN],
        Some("gl") | Some("gles") => vec![wgpu::Backends::GL],
        Some("dx12") => vec![wgpu::Backends::DX12],
        Some("metal") => vec![wgpu::Backends::METAL],
        _ => vec![wgpu::Backends::PRIMARY, wgpu::Backends::GL],
    }
}

/// Logs what the adapter offers that matters to this renderer: limits, optional features, the formats of the render
/// targets and textures it uses (renderable, blendable, filterable, sample counts) and the surface's present modes.
fn log_adapter(adapter: &wgpu::Adapter, surface: &wgpu::Surface<'_>) {
    let info = adapter.get_info();
    let l = adapter.limits();
    let f = adapter.features();
    let dl = adapter.get_downlevel_capabilities();
    tracing::info!(
        "gpu: {} ({:?}, {:?}), driver {} {}, vendor {:#x} device {:#x}",
        info.name,
        info.backend,
        info.device_type,
        info.driver,
        info.driver_info,
        info.vendor,
        info.device
    );
    tracing::info!(
        "gpu limits: texture 2d {}, bind groups {}, sampled textures/stage {}, samplers/stage {}, storage buffers/stage {}, uniform binding {} B, vertex buffers {}, color attachments {}; downlevel webgpu-compliant {}, shader model {:?}",
        l.max_texture_dimension_2d,
        l.max_bind_groups,
        l.max_sampled_textures_per_shader_stage,
        l.max_samplers_per_shader_stage,
        l.max_storage_buffers_per_shader_stage,
        l.max_uniform_buffer_binding_size,
        l.max_vertex_buffers,
        l.max_color_attachments,
        dl.is_webgpu_compliant(),
        dl.shader_model
    );
    let has = |x: wgpu::Features| f.contains(x);
    tracing::info!(
        "gpu features: BC {}, ETC2 {}, ASTC {}, ASTC HDR {}, timestamps {} (in passes {}), float32 filterable {}, shader f16 {}, RG11B10 renderable {}, depth32+stencil8 {}",
        has(wgpu::Features::TEXTURE_COMPRESSION_BC),
        has(wgpu::Features::TEXTURE_COMPRESSION_ETC2),
        has(wgpu::Features::TEXTURE_COMPRESSION_ASTC),
        has(wgpu::Features::TEXTURE_COMPRESSION_ASTC_HDR),
        has(wgpu::Features::TIMESTAMP_QUERY),
        has(wgpu::Features::TIMESTAMP_QUERY_INSIDE_PASSES),
        has(wgpu::Features::FLOAT32_FILTERABLE),
        has(wgpu::Features::SHADER_F16),
        has(wgpu::Features::RG11B10UFLOAT_RENDERABLE),
        has(wgpu::Features::DEPTH32FLOAT_STENCIL8)
    );
    use wgpu::TextureFormat as T;
    for format in [T::Rgba16Float, T::Rgba8Unorm, T::Rg11b10Ufloat, T::Depth32Float, T::Bc1RgbaUnorm, T::Etc2Rgba8Unorm] {
        let ff = adapter.get_texture_format_features(format);
        tracing::info!(
            "gpu format {format:?}: usages {:?}, filterable {}, blendable {}, sample counts {:?}",
            ff.allowed_usages,
            ff.flags.contains(wgpu::TextureFormatFeatureFlags::FILTERABLE),
            ff.flags.contains(wgpu::TextureFormatFeatureFlags::BLENDABLE),
            [1, 2, 4, 8].into_iter().filter(|&n| ff.flags.sample_count_supported(n)).collect::<Vec<_>>()
        );
    }
    let caps = surface.get_capabilities(adapter);
    tracing::info!("surface: formats {:?}, present modes {:?}, alpha modes {:?}", caps.formats, caps.present_modes, caps.alpha_modes);
}

pub struct Renderer {
    instance: wgpu::Instance,
    surface: wgpu::Surface<'static>,
    device: wgpu::Device,
    queue: wgpu::Queue,
    config: wgpu::SurfaceConfiguration,
    depth: wgpu::TextureView,
    /// Fraction of the surface size the 3D scene is rendered at (the composite pass upscales it).
    render_scale: f32,
    pub adapter_info: wgpu::AdapterInfo,
    pub caps: GpuCaps,
}

impl Renderer {
    pub fn new(window: Arc<Window>) -> Result<Self> {
        let size = window.inner_size();
        // the first backend in `backend_order` with an adapter that can present to the window
        let mut found = None;
        for backends in backend_order() {
            let instance = wgpu::Instance::new(&wgpu::InstanceDescriptor {
                backends,
                ..wgpu::InstanceDescriptor::from_env_or_default()
            });
            let Ok(surface) = instance.create_surface(window.clone()) else {
                tracing::warn!("no surface on {backends:?}");
                continue;
            };
            match pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
                compatible_surface: Some(&surface),
                ..Default::default()
            })) {
                Ok(adapter) => {
                    found = Some((instance, surface, adapter));
                    break;
                }
                Err(e) => tracing::warn!("no adapter on {backends:?}: {e}"),
            }
        }
        let (instance, surface, adapter) = found.context("no suitable GPU adapter")?;
        let adapter_info = adapter.get_info();
        log_adapter(&adapter, &surface);
        // Optional features, each only where the adapter has it: GPU pass timing is opt-in (BP_GPU_PROFILE) and needs
        // timestamp queries; block-compressed textures (BP_NO_BC turns BC off to compare against decoded RGBA8).
        let available = adapter.features();
        let mut features = wgpu::Features::TEXTURE_COMPRESSION_ETC2 | wgpu::Features::TEXTURE_COMPRESSION_ASTC;
        if std::env::var_os("BP_NO_BC").is_none() {
            features |= wgpu::Features::TEXTURE_COMPRESSION_BC;
        }
        if gpu_timer::requested() {
            features |= wgpu::Features::TIMESTAMP_QUERY;
        }
        let features = features & available;
        // the adapter's own limits: never more than it has (a GLES device would refuse the WebGPU defaults it is
        // below), and its full texture size and binding counts where it has more
        let limits = adapter.limits();
        let (device, queue) = pollster::block_on(adapter.request_device(&wgpu::DeviceDescriptor {
            required_features: features,
            required_limits: limits.clone(),
            ..Default::default()
        }))
        .context("request device")?;
        let gpu_caps = GpuCaps {
            bc: features.contains(wgpu::Features::TEXTURE_COMPRESSION_BC),
            etc2: features.contains(wgpu::Features::TEXTURE_COMPRESSION_ETC2),
            astc: features.contains(wgpu::Features::TEXTURE_COMPRESSION_ASTC),
            timestamps: features.contains(wgpu::Features::TIMESTAMP_QUERY),
            max_texture_2d: limits.max_texture_dimension_2d,
        };
        tracing::info!("gpu features in use: {gpu_caps:?}");
        let mut config = surface
            .get_default_config(&adapter, size.width.max(1), size.height.max(1))
            .context("surface unsupported by adapter")?;
        // The game works in gamma space throughout (its samplers are not sRGB and its back buffer is not
        // sRGB-written), so colours must reach the screen unconverted: use a non-sRGB surface format.
        let caps = surface.get_capabilities(&adapter);
        let linear = config.format.remove_srgb_suffix();
        if caps.formats.contains(&linear) {
            config.format = linear;
        }
        // BP_NO_VSYNC: present without waiting for the display, so frame times can be measured past its refresh rate
        if std::env::var_os("BP_NO_VSYNC").is_some() {
            if let Some(mode) = [wgpu::PresentMode::Immediate, wgpu::PresentMode::Mailbox]
                .into_iter()
                .find(|m| caps.present_modes.contains(m))
            {
                config.present_mode = mode;
            }
        }
        tracing::info!(
            "surface format {:?}, present mode {:?}",
            config.format,
            config.present_mode
        );
        surface.configure(&device, &config);
        tracing::info!(
            "wgpu adapter: {} ({:?}, {:?})",
            adapter_info.name,
            adapter_info.backend,
            adapter_info.device_type
        );
        let depth = make_depth(&device, config.width, config.height);
        Ok(Self {
            instance,
            surface,
            device,
            queue,
            config,
            depth,
            render_scale: 1.0,
            adapter_info,
            caps: gpu_caps,
        })
    }

    /// Present to a new native window: on Android the window's surface is destroyed when the app is paused and a
    /// new one is handed over when it resumes. The device and everything uploaded to it are kept.
    pub fn recreate_surface(&mut self, window: Arc<Window>) -> Result<()> {
        let size = window.inner_size();
        self.surface = self
            .instance
            .create_surface(window)
            .context("create surface")?;
        self.config.width = size.width.max(1);
        self.config.height = size.height.max(1);
        self.surface.configure(&self.device, &self.config);
        self.depth = make_depth(&self.device, self.render_size().0, self.render_size().1);
        Ok(())
    }

    pub fn resize(&mut self, width: u32, height: u32) {
        if width == 0 || height == 0 {
            return;
        }
        self.config.width = width;
        self.config.height = height;
        self.surface.configure(&self.device, &self.config);
        self.depth = make_depth(&self.device, self.render_size().0, self.render_size().1);
    }

    /// Size of the 3D scene targets: the surface size times the render scale.
    pub fn render_size(&self) -> (u32, u32) {
        let s = |v: u32| ((v as f32 * self.render_scale).round() as u32).max(1);
        (s(self.config.width), s(self.config.height))
    }

    /// Renders the 3D scene at `scale` (0.25..=1) of the surface size; the composite pass scales it up.
    pub fn set_render_scale(&mut self, scale: f32) {
        self.render_scale = scale.clamp(0.25, 1.0);
        let (w, h) = self.render_size();
        self.depth = make_depth(&self.device, w, h);
    }

    pub fn render_scale(&self) -> f32 {
        self.render_scale
    }

    pub fn aspect(&self) -> f32 {
        self.config.width as f32 / self.config.height.max(1) as f32
    }

    /// Clears the frame to `rgb` and presents.
    pub fn render_clear(&mut self, rgb: [f64; 3]) {
        let frame = match self.surface.get_current_texture() {
            Ok(f) => f,
            Err(e) => {
                tracing::warn!("surface error: {e}; reconfiguring");
                self.surface.configure(&self.device, &self.config);
                return;
            }
        };
        let view = frame
            .texture
            .create_view(&wgpu::TextureViewDescriptor::default());
        let mut enc = self.device.create_command_encoder(&Default::default());
        {
            let _pass = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("clear"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &view,
                    resolve_target: None,
                    depth_slice: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color {
                            r: rgb[0],
                            g: rgb[1],
                            b: rgb[2],
                            a: 1.0,
                        }),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                ..Default::default()
            });
        }
        self.queue.submit([enc.finish()]);
        frame.present();
    }
}

fn make_depth(device: &wgpu::Device, w: u32, h: u32) -> wgpu::TextureView {
    device
        .create_texture(&wgpu::TextureDescriptor {
            label: Some("depth"),
            size: wgpu::Extent3d {
                width: w.max(1),
                height: h.max(1),
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: DEPTH_FORMAT,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        })
        .create_view(&Default::default())
}
