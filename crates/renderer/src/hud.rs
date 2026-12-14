//! A lightweight 2D HUD overlay drawn over the finished picture (after post-fx), supporting both
//! legacy flat/graded quads (`HudQuad`) and GPU anti-aliased analytic SDF vector primitives
//! (`HudShape`: rounded rects, crisp borders, circles, arcs, capsules/lines, and vector triangles)
//! in a single draw call.

use bytemuck::{Pod, Zeroable};

/// A rectangle in screen proportions (0..1 across and down, y down), with a colour at its top and at its bottom edge.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HudQuad {
    pub x0: f32,
    pub y0: f32,
    pub x1: f32,
    pub y1: f32,
    pub top: [f32; 4],
    pub bottom: [f32; 4],
}

impl HudQuad {
    pub fn flat(x0: f32, y0: f32, x1: f32, y1: f32, colour: [f32; 4]) -> Self {
        HudQuad {
            x0,
            y0,
            x1,
            y1,
            top: colour,
            bottom: colour,
        }
    }
}

/// A 2D vector primitive rendered in the HUD pass with crisp GPU anti-aliasing.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum HudShape {
    /// Axis-aligned quad with vertical colour gradient (backwards-compatible with [`HudQuad`]).
    Quad(HudQuad),
    /// Crisp vector triangle in screen proportions (`0..1`, y down).
    Triangle {
        pts: [[f32; 2]; 3],
        colour: [f32; 4],
    },
    /// Anti-aliased rounded rectangle with vertical gradient. `radius` is in screen-height units.
    RoundedRect {
        x0: f32,
        y0: f32,
        x1: f32,
        y1: f32,
        radius: f32,
        aspect: f32,
        top: [f32; 4],
        bottom: [f32; 4],
    },
    /// Anti-aliased hollow rounded-rectangle border inset from the outer edge. `radius` and `thickness`
    /// are in screen-height units.
    RoundedStroke {
        x0: f32,
        y0: f32,
        x1: f32,
        y1: f32,
        radius: f32,
        thickness: f32,
        aspect: f32,
        top: [f32; 4],
        bottom: [f32; 4],
    },
    /// Anti-aliased disc (`inner_r <= 0`) or ring (`inner_r > 0`) centred at `(cx, cy)`.
    /// Radii are in screen-height units.
    Circle {
        cx: f32,
        cy: f32,
        r: f32,
        inner_r: f32,
        aspect: f32,
        top: [f32; 4],
        bottom: [f32; 4],
    },
    /// Anti-aliased circular arc gauge centred at `(cx, cy)`. Angles are in radians in screen space
    /// (`0` = +X right, `+PI/2` = +Y down). `sweep_rad` must be positive (0..2*PI).
    Arc {
        cx: f32,
        cy: f32,
        r: f32,
        inner_r: f32,
        start_rad: f32,
        sweep_rad: f32,
        aspect: f32,
        top: [f32; 4],
        bottom: [f32; 4],
    },
    /// Anti-aliased line segment with rounded caps from `a` to `b` in screen proportions.
    /// `thickness` is the full stroke width in screen-height units.
    Capsule {
        a: [f32; 2],
        b: [f32; 2],
        thickness: f32,
        aspect: f32,
        colour: [f32; 4],
    },
}

impl From<HudQuad> for HudShape {
    fn from(q: HudQuad) -> Self {
        HudShape::Quad(q)
    }
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct HudVertex {
    pos: [f32; 2],
    uv: [f32; 2],
    colour: [f32; 4],
    params: [f32; 4],
    extra: [f32; 2],
}

/// Vertex capacity of one HUD draw (12288 quads = 73728 vertices).
const MAX_VERTS: usize = 12288 * 6;

const SHADER: &str = "
struct VIn {
    @location(0) pos: vec2<f32>,
    @location(1) uv: vec2<f32>,
    @location(2) col: vec4<f32>,
    @location(3) params: vec4<f32>,
    @location(4) extra: vec2<f32>,
};
struct VOut {
    @builtin(position) p: vec4<f32>,
    @location(0) uv: vec2<f32>,
    @location(1) col: vec4<f32>,
    @location(2) params: vec4<f32>,
    @location(3) extra: vec2<f32>,
};
@vertex fn vs(v: VIn) -> VOut {
    var o: VOut;
    o.p = vec4<f32>(v.pos, 0.0, 1.0);
    o.uv = v.uv;
    o.col = v.col;
    o.params = v.params;
    o.extra = v.extra;
    return o;
}
@fragment fn fs(i: VOut) -> @location(0) vec4<f32> {
    let kind = i.params.x;
    if kind < 0.5 {
        return i.col;
    }
    if kind < 2.5 {
        let hx = i.params.y;
        let hy = i.params.z;
        let r = min(i.params.w, min(hx, hy));
        let q = abs(i.uv) - vec2<f32>(hx - r, hy - r);
        let d = length(max(q, vec2<f32>(0.0))) + min(max(q.x, q.y), 0.0) - r;
        var sd = d;
        if kind >= 1.5 {
            let ht = max(i.extra.x * 0.5, 0.0004);
            sd = abs(d + ht) - ht;
        }
        let aa = max(fwidth(sd), 0.0005);
        let a = 1.0 - smoothstep(-aa, aa, sd);
        if a <= 0.001 { discard; }
        return vec4<f32>(i.col.rgb, i.col.a * a);
    }
    if kind < 4.5 {
        let outer_r = i.params.y;
        let inner_r = i.params.z;
        let dist = length(i.uv);
        var d = dist - outer_r;
        if inner_r > 0.0 {
            d = max(d, inner_r - dist);
        }
        if kind >= 3.5 {
            let start = i.params.w;
            let sweep = clamp(i.extra.x, 0.0, 6.2831853);
            if sweep < 6.283 {
                let ang = atan2(i.uv.y, i.uv.x);
                var rel = ang - start;
                rel = rel - 6.2831853 * floor(rel / 6.2831853);
                let half_span = sweep * 0.5;
                var diff = rel - half_span;
                if diff > 3.14159265 { diff = diff - 6.2831853; }
                if diff < -3.14159265 { diff = diff + 6.2831853; }
                let d_ang = (abs(diff) - half_span) * max(dist, 0.001);
                d = max(d, d_ang);
            }
        }
        let aa = max(fwidth(dist), 0.0006);
        let a = 1.0 - smoothstep(-aa, aa, d);
        if a <= 0.001 { discard; }
        return vec4<f32>(i.col.rgb, i.col.a * a);
    }
    // kind == 5: capsule segment from -v to +v
    let v = vec2<f32>(i.params.y, i.params.z);
    let half_t = i.params.w;
    let pa = i.uv + v;
    let ba = v * 2.0;
    let h = clamp(dot(pa, ba) / max(dot(ba, ba), 1e-8), 0.0, 1.0);
    let d = length(pa - ba * h) - half_t;
    let aa = max(fwidth(d), 0.0005);
    let a = 1.0 - smoothstep(-aa, aa, d);
    if a <= 0.001 { discard; }
    return vec4<f32>(i.col.rgb, i.col.a * a);
}
";

pub struct Hud {
    pipeline: wgpu::RenderPipeline,
    vb: wgpu::Buffer,
}

impl Hud {
    pub fn new(d: &wgpu::Device, format: wgpu::TextureFormat) -> Self {
        let module = d.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("hud"),
            source: wgpu::ShaderSource::Wgsl(SHADER.into()),
        });
        let layout = d.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("hud_pl"),
            bind_group_layouts: &[],
            push_constant_ranges: &[],
        });
        let attrs = wgpu::vertex_attr_array![
            0 => Float32x2,
            1 => Float32x2,
            2 => Float32x4,
            3 => Float32x4,
            4 => Float32x2
        ];
        let pipeline = d.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("hud"),
            layout: Some(&layout),
            vertex: wgpu::VertexState {
                module: &module,
                entry_point: Some("vs"),
                compilation_options: Default::default(),
                buffers: &[wgpu::VertexBufferLayout {
                    array_stride: std::mem::size_of::<HudVertex>() as u64,
                    step_mode: wgpu::VertexStepMode::Vertex,
                    attributes: &attrs,
                }],
            },
            fragment: Some(wgpu::FragmentState {
                module: &module,
                entry_point: Some("fs"),
                compilation_options: Default::default(),
                targets: &[Some(wgpu::ColorTargetState {
                    format,
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
            }),
            primitive: Default::default(),
            depth_stencil: None,
            multisample: Default::default(),
            multiview: None,
            cache: None,
        });
        let vb = d.create_buffer(&wgpu::BufferDescriptor {
            label: Some("hud_vb"),
            size: (MAX_VERTS * std::mem::size_of::<HudVertex>()) as u64,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        Hud { pipeline, vb }
    }

    /// Draw `quads` over `view`, which already holds the finished picture.
    pub fn draw(
        &self,
        q: &wgpu::Queue,
        enc: &mut wgpu::CommandEncoder,
        view: &wgpu::TextureView,
        quads: &[HudQuad],
    ) {
        if quads.is_empty() {
            return;
        }
        let shapes: Vec<HudShape> = quads.iter().copied().map(HudShape::Quad).collect();
        self.draw_shapes(q, enc, view, &shapes);
    }

    /// Draw vector and quad `shapes` over `view` in a single pass.
    pub fn draw_shapes(
        &self,
        q: &wgpu::Queue,
        enc: &mut wgpu::CommandEncoder,
        view: &wgpu::TextureView,
        shapes: &[HudShape],
    ) {
        if shapes.is_empty() {
            return;
        }
        let ndc = |x: f32, y: f32| [x * 2.0 - 1.0, 1.0 - y * 2.0];
        let mut verts: Vec<HudVertex> = Vec::with_capacity((shapes.len() * 6).min(MAX_VERTS));
        let push_quad = |verts: &mut Vec<HudVertex>,
                         x0: f32,
                         y0: f32,
                         x1: f32,
                         y1: f32,
                         cx: f32,
                         cy: f32,
                         aspect: f32,
                         top: [f32; 4],
                         bottom: [f32; 4],
                         params: [f32; 4],
                         extra: [f32; 2]| {
            if verts.len() + 6 > MAX_VERTS {
                return;
            }
            let uv = |x: f32, y: f32| [(x - cx) * aspect, y - cy];
            let v = |x: f32, y: f32, colour: [f32; 4]| HudVertex {
                pos: ndc(x, y),
                uv: uv(x, y),
                colour,
                params,
                extra,
            };
            verts.extend_from_slice(&[
                v(x0, y0, top),
                v(x1, y0, top),
                v(x1, y1, bottom),
                v(x0, y0, top),
                v(x1, y1, bottom),
                v(x0, y1, bottom),
            ]);
        };

        const AA_PAD: f32 = 0.003;
        for &shape in shapes {
            match shape {
                HudShape::Quad(h) => {
                    push_quad(
                        &mut verts,
                        h.x0,
                        h.y0,
                        h.x1,
                        h.y1,
                        0.0,
                        0.0,
                        1.0,
                        h.top,
                        h.bottom,
                        [0.0; 4],
                        [0.0; 2],
                    );
                }
                HudShape::Triangle { pts, colour } => {
                    if verts.len() + 3 <= MAX_VERTS {
                        for p in pts {
                            verts.push(HudVertex {
                                pos: ndc(p[0], p[1]),
                                uv: [0.0; 2],
                                colour,
                                params: [0.0; 4],
                                extra: [0.0; 2],
                            });
                        }
                    }
                }
                HudShape::RoundedRect {
                    x0,
                    y0,
                    x1,
                    y1,
                    radius,
                    aspect,
                    top,
                    bottom,
                } => {
                    let a = aspect.max(0.25);
                    let cx = (x0 + x1) * 0.5;
                    let cy = (y0 + y1) * 0.5;
                    let hx = (x1 - x0).abs() * 0.5 * a;
                    let hy = (y1 - y0).abs() * 0.5;
                    let px = AA_PAD / a;
                    push_quad(
                        &mut verts,
                        x0 - px,
                        y0 - AA_PAD,
                        x1 + px,
                        y1 + AA_PAD,
                        cx,
                        cy,
                        a,
                        top,
                        bottom,
                        [1.0, hx, hy, radius.max(0.0)],
                        [0.0; 2],
                    );
                }
                HudShape::RoundedStroke {
                    x0,
                    y0,
                    x1,
                    y1,
                    radius,
                    thickness,
                    aspect,
                    top,
                    bottom,
                } => {
                    let a = aspect.max(0.25);
                    let cx = (x0 + x1) * 0.5;
                    let cy = (y0 + y1) * 0.5;
                    let hx = (x1 - x0).abs() * 0.5 * a;
                    let hy = (y1 - y0).abs() * 0.5;
                    let px = AA_PAD / a;
                    push_quad(
                        &mut verts,
                        x0 - px,
                        y0 - AA_PAD,
                        x1 + px,
                        y1 + AA_PAD,
                        cx,
                        cy,
                        a,
                        top,
                        bottom,
                        [2.0, hx, hy, radius.max(0.0)],
                        [thickness.max(0.001), 0.0],
                    );
                }
                HudShape::Circle {
                    cx,
                    cy,
                    r,
                    inner_r,
                    aspect,
                    top,
                    bottom,
                } => {
                    let a = aspect.max(0.25);
                    let pad = r + AA_PAD;
                    let rx = pad / a;
                    push_quad(
                        &mut verts,
                        cx - rx,
                        cy - pad,
                        cx + rx,
                        cy + pad,
                        cx,
                        cy,
                        a,
                        top,
                        bottom,
                        [3.0, r.max(0.0), inner_r.max(0.0), 0.0],
                        [0.0; 2],
                    );
                }
                HudShape::Arc {
                    cx,
                    cy,
                    r,
                    inner_r,
                    start_rad,
                    sweep_rad,
                    aspect,
                    top,
                    bottom,
                } => {
                    if sweep_rad <= 1e-4 {
                        continue;
                    }
                    let a = aspect.max(0.25);
                    let pad = r + AA_PAD;
                    let rx = pad / a;
                    push_quad(
                        &mut verts,
                        cx - rx,
                        cy - pad,
                        cx + rx,
                        cy + pad,
                        cx,
                        cy,
                        a,
                        top,
                        bottom,
                        [4.0, r.max(0.0), inner_r.max(0.0), start_rad],
                        [sweep_rad, 0.0],
                    );
                }
                HudShape::Capsule {
                    a: p0,
                    b: p1,
                    thickness,
                    aspect,
                    colour,
                } => {
                    let a = aspect.max(0.25);
                    let cx = (p0[0] + p1[0]) * 0.5;
                    let cy = (p0[1] + p1[1]) * 0.5;
                    let half_dx = (p1[0] - p0[0]) * 0.5 * a;
                    let half_dy = (p1[1] - p0[1]) * 0.5;
                    let half_t = (thickness * 0.5).max(0.0005);
                    let pad = half_t + AA_PAD;
                    let min_x = p0[0].min(p1[0]) - pad / a;
                    let max_x = p0[0].max(p1[0]) + pad / a;
                    let min_y = p0[1].min(p1[1]) - pad;
                    let max_y = p0[1].max(p1[1]) + pad;
                    push_quad(
                        &mut verts,
                        min_x,
                        min_y,
                        max_x,
                        max_y,
                        cx,
                        cy,
                        a,
                        colour,
                        colour,
                        [5.0, half_dx, half_dy, half_t],
                        [0.0; 2],
                    );
                }
            }
        }
        if verts.is_empty() {
            return;
        }
        q.write_buffer(&self.vb, 0, bytemuck::cast_slice(&verts));
        let mut pass = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("hud"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view,
                resolve_target: None,
                depth_slice: None,
                ops: wgpu::Operations {
                    load: wgpu::LoadOp::Load,
                    store: wgpu::StoreOp::Store,
                },
            })],
            ..Default::default()
        });
        pass.set_pipeline(&self.pipeline);
        pass.set_vertex_buffer(0, self.vb.slice(..));
        pass.draw(0..verts.len() as u32, 0..1);
    }
}
