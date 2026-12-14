//! Optional GPU pass timing, for finding out what a frame costs: timestamp queries around the shadow, scene
//! and post-fx passes, read back after every frame and printed as a running average. It stalls the CPU on
//! the read-back, so it is a measuring tool: it exists only when `BP_GPU_PROFILE` is set and the adapter
//! supports timestamp queries.

use std::cell::Cell;
use std::sync::{
    atomic::{AtomicBool, Ordering},
    Arc,
};

/// The timed passes, in query order (two queries each: start and end).
pub const LABELS: [&str; 4] = ["shadow", "scene", "post", "envmap"];
const QUERIES: u32 = (LABELS.len() * 2) as u32;
const REPORT_EVERY: u32 = 120;
/// Query results must be resolved to 256-byte aligned offsets: each label gets one such slot.
const SLOT: u64 = 256;

pub const SHADOW: usize = 0;
pub const SCENE: usize = 1;
pub const POST: usize = 2;
pub const ENVMAP: usize = 3;

/// Whether the environment asks for GPU timing.
pub fn requested() -> bool {
    std::env::var_os("BP_GPU_PROFILE").is_some()
}

pub struct GpuTimer {
    set: wgpu::QuerySet,
    resolve: wgpu::Buffer,
    read: wgpu::Buffer,
    period_ns: f32,
    sums_ms: [f64; LABELS.len()],
    frames: u32,
    /// Which labels were written this frame (a pass that did not run leaves stale queries).
    used: Cell<[bool; LABELS.len()]>,
}

impl GpuTimer {
    pub fn new(d: &wgpu::Device, q: &wgpu::Queue) -> Self {
        let size = SLOT * LABELS.len() as u64;
        Self {
            set: d.create_query_set(&wgpu::QuerySetDescriptor {
                label: Some("gpu_timer"),
                ty: wgpu::QueryType::Timestamp,
                count: QUERIES,
            }),
            resolve: d.create_buffer(&wgpu::BufferDescriptor {
                label: Some("gpu_timer_resolve"),
                size,
                usage: wgpu::BufferUsages::QUERY_RESOLVE | wgpu::BufferUsages::COPY_SRC,
                mapped_at_creation: false,
            }),
            read: d.create_buffer(&wgpu::BufferDescriptor {
                label: Some("gpu_timer_read"),
                size,
                usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
                mapped_at_creation: false,
            }),
            period_ns: q.get_timestamp_period(),
            sums_ms: [0.0; LABELS.len()],
            frames: 0,
            used: Cell::new([false; LABELS.len()]),
        }
    }

    fn mark(&self, label: usize) {
        let mut u = self.used.get();
        u[label] = true;
        self.used.set(u);
    }

    /// Timestamp writes for a pass that is the whole of `label`.
    pub fn whole(&self, label: usize) -> wgpu::RenderPassTimestampWrites<'_> {
        self.mark(label);
        wgpu::RenderPassTimestampWrites {
            query_set: &self.set,
            beginning_of_pass_write_index: Some(2 * label as u32),
            end_of_pass_write_index: Some(2 * label as u32 + 1),
        }
    }

    /// Timestamp writes for the `index`-th of `count` passes that together make up `label`: the first writes the
    /// start, the last the end.
    pub fn part(
        &self,
        label: usize,
        index: usize,
        count: usize,
    ) -> Option<wgpu::RenderPassTimestampWrites<'_>> {
        let (first, last) = (index == 0, index + 1 == count);
        if !first && !last {
            return None;
        }
        self.mark(label);
        Some(wgpu::RenderPassTimestampWrites {
            query_set: &self.set,
            beginning_of_pass_write_index: first.then_some(2 * label as u32),
            end_of_pass_write_index: last.then_some(2 * label as u32 + 1),
        })
    }

    /// Resolves the queries into the read-back buffer; call once at the end of the frame's encoder.
    pub fn resolve(&self, enc: &mut wgpu::CommandEncoder) {
        // only queries that were written this frame: resolving one that never was waits for it forever
        for (i, used) in self.used.get().iter().enumerate() {
            if *used {
                enc.resolve_query_set(
                    &self.set,
                    2 * i as u32..2 * i as u32 + 2,
                    &self.resolve,
                    SLOT * i as u64,
                );
            }
        }
        enc.copy_buffer_to_buffer(&self.resolve, 0, &self.read, 0, SLOT * LABELS.len() as u64);
    }

    /// After the frame is submitted: waits for it, adds its pass times to the running averages and reports them.
    pub fn collect(&mut self, d: &wgpu::Device) {
        let done = Arc::new(AtomicBool::new(false));
        let flag = done.clone();
        self.read
            .slice(..)
            .map_async(wgpu::MapMode::Read, move |r| {
                if r.is_ok() {
                    flag.store(true, Ordering::SeqCst);
                }
            });
        let _ = d.poll(wgpu::PollType::Wait);
        if !done.load(Ordering::SeqCst) {
            return;
        }
        {
            let data = self.read.slice(..).get_mapped_range();
            let ticks: &[u64] = bytemuck::cast_slice(&data);
            for (i, used) in self.used.get().iter().enumerate() {
                if *used {
                    let at = i * (SLOT as usize / 8);
                    let (a, b) = (ticks[at], ticks[at + 1]);
                    self.sums_ms[i] += b.saturating_sub(a) as f64 * self.period_ns as f64 * 1e-6;
                }
            }
        }
        self.read.unmap();
        self.used.set([false; LABELS.len()]);
        self.frames += 1;
        if self.frames >= REPORT_EVERY {
            let n = self.frames as f64;
            let parts: Vec<String> = LABELS
                .iter()
                .zip(&self.sums_ms)
                .filter(|(_, s)| **s > 0.0)
                .map(|(l, s)| format!("{l} {:.2} ms", s / n))
                .collect();
            tracing::info!(
                "gpu time per frame (avg of {}): {}",
                self.frames,
                parts.join(", ")
            );
            self.sums_ms = [0.0; LABELS.len()];
            self.frames = 0;
        }
    }
}
