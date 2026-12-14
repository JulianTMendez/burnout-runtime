//! Frame statistics for tuning on a phone: a one-second window of frame times reduced to fps, mean, median, 95th and
//! 99th percentile and worst frame, the CPU split of the frame, the renderer's counters, memory and (on Android) the
//! thermal state. Each window can go to a CSV file (`--perf-log`, on by default on Android) and to a small text
//! overlay (`--perf-overlay`, F3 toggles it on the desktop, a three-finger tap on a phone).
//!
//! Measured: frame interval, CPU section times, draw calls, triangles, instances, GPU texture bytes, process resident
//! memory, thermal status and headroom (Android 11+ / 12+). Not measured here: GPU time (that is `BP_GPU_PROFILE`,
//! which stalls the CPU on its read-back, so it is not mixed into these numbers).

use std::io::Write;
use std::time::{Duration, Instant};

/// One frame's numbers, from the frame loop.
#[derive(Clone, Copy, Default)]
pub struct Frame {
    /// time since the previous frame started (what the player sees)
    pub interval_ms: f32,
    /// CPU time of the frame handler, of the fixed simulation steps (car, traffic, events) and of the render call
    /// (acquire, encode, submit, present)
    pub cpu_ms: f32,
    pub sim_ms: f32,
    pub render_ms: f32,
    /// CPU work: `cpu_ms` minus the waits for a swapchain image and for presenting (time the GPU or display held it)
    pub work_ms: f32,
    pub draws: u32,
    pub triangles: u64,
    pub instances: u64,
    /// a model or texture upload ran over the frame's streaming budget
    pub stream_ms: f32,
}

/// The state that is not per frame: what is resident and what the quality controls are set to.
#[derive(Clone, Copy, Default)]
pub struct Status {
    pub texture_mb: f32,
    pub textures: usize,
    pub compressed_textures: usize,
    pub streamer_mb: f32,
    pub render_scale: f32,
    pub fps_target: f32,
    pub quality_step: u32,
}

/// A finished window.
#[derive(Clone, Copy, Default)]
pub struct Summary {
    pub seconds: f32,
    pub frames: usize,
    pub fps: f32,
    pub mean_ms: f32,
    pub p50_ms: f32,
    pub p95_ms: f32,
    pub p99_ms: f32,
    pub max_ms: f32,
    /// frames over 50 ms: loading stalls or hitches the player notices
    pub stalls: usize,
    pub cpu_ms: f32,
    pub sim_ms: f32,
    pub render_ms: f32,
    pub work_ms: f32,
    pub stream_ms: f32,
    pub draws: f32,
    pub triangles: f32,
    pub instances: f32,
    pub rss_mb: Option<f32>,
    pub thermal_status: Option<i32>,
    pub thermal_headroom: Option<f32>,
    pub status: Status,
}

const WINDOW: Duration = Duration::from_secs(1);
const STALL_MS: f32 = 50.0;
/// Seconds after start that `report` leaves out (the world and the car are still loading).
const LOADING: f32 = 10.0;

pub struct Perf {
    frames: Vec<Frame>,
    sorted: Vec<f32>,
    window_start: Instant,
    started: Instant,
    csv: Option<std::io::BufWriter<std::fs::File>>,
    pub last: Option<Summary>,
    pub overlay: bool,
    thermal: Thermal,
    /// every summary of the run, for the end-of-run report (one a second: a 30 minute run keeps 1800)
    history: Vec<Summary>,
}

impl Perf {
    pub fn new(csv: Option<&std::path::Path>, overlay: bool) -> Self {
        let csv = csv.and_then(|p| {
            if let Some(dir) = p.parent() {
                let _ = std::fs::create_dir_all(dir);
            }
            match std::fs::File::create(p) {
                Ok(f) => {
                    tracing::info!("perf log: {}", p.display());
                    let mut w = std::io::BufWriter::new(f);
                    let _ = writeln!(w, "t_s,frames,fps,mean_ms,p50_ms,p95_ms,p99_ms,max_ms,stalls,cpu_ms,sim_ms,render_ms,stream_ms,work_ms,draws,triangles,instances,texture_mb,textures,compressed,streamer_mb,rss_mb,render_scale,fps_target,quality_step,thermal_status,thermal_headroom");
                    Some(w)
                }
                Err(e) => {
                    tracing::warn!("perf log {}: {e}", p.display());
                    None
                }
            }
        });
        Self {
            frames: Vec::with_capacity(256),
            sorted: Vec::with_capacity(256),
            window_start: Instant::now(),
            started: Instant::now(),
            csv,
            last: None,
            overlay,
            thermal: Thermal::new(),
            history: Vec::new(),
        }
    }

    /// Adds a frame; returns the window's summary when one has just closed.
    pub fn frame(&mut self, f: Frame, status: impl FnOnce() -> Status) -> Option<Summary> {
        self.frames.push(f);
        let elapsed = self.window_start.elapsed();
        if elapsed < WINDOW {
            return None;
        }
        self.window_start = Instant::now();
        let n = self.frames.len();
        self.sorted.clear();
        self.sorted.extend(self.frames.iter().map(|f| f.interval_ms));
        self.sorted.sort_by(|a, b| a.total_cmp(b));
        let pct = |p: f32| self.sorted[((n as f32 * p) as usize).min(n - 1)];
        let mean = |g: fn(&Frame) -> f32| self.frames.iter().map(g).sum::<f32>() / n as f32;
        let (thermal_status, thermal_headroom) = self.thermal.poll();
        let s = Summary {
            seconds: self.started.elapsed().as_secs_f32(),
            frames: n,
            fps: n as f32 / elapsed.as_secs_f32(),
            mean_ms: mean(|f| f.interval_ms),
            p50_ms: pct(0.5),
            p95_ms: pct(0.95),
            p99_ms: pct(0.99),
            max_ms: self.sorted[n - 1],
            stalls: self.frames.iter().filter(|f| f.interval_ms > STALL_MS).count(),
            cpu_ms: mean(|f| f.cpu_ms),
            sim_ms: mean(|f| f.sim_ms),
            render_ms: mean(|f| f.render_ms),
            work_ms: mean(|f| f.work_ms),
            stream_ms: mean(|f| f.stream_ms),
            draws: mean(|f| f.draws as f32),
            triangles: mean(|f| f.triangles as f32),
            instances: mean(|f| f.instances as f32),
            rss_mb: resident_bytes().map(|b| b as f32 / 1048576.0),
            thermal_status,
            thermal_headroom,
            status: status(),
        };
        self.frames.clear();
        if let Some(w) = &mut self.csv {
            let opt = |v: Option<f32>| v.map_or(String::new(), |v| format!("{v:.3}"));
            let st = &s.status;
            let _ = writeln!(
                w,
                "{:.1},{},{:.1},{:.2},{:.2},{:.2},{:.2},{:.2},{},{:.2},{:.2},{:.2},{:.2},{:.2},{:.0},{:.0},{:.0},{:.1},{},{},{:.1},{},{:.2},{:.0},{},{},{}",
                s.seconds, s.frames, s.fps, s.mean_ms, s.p50_ms, s.p95_ms, s.p99_ms, s.max_ms, s.stalls, s.cpu_ms, s.sim_ms,
                s.render_ms, s.stream_ms, s.work_ms, s.draws, s.triangles, s.instances, st.texture_mb, st.textures, st.compressed_textures,
                st.streamer_mb, opt(s.rss_mb), st.render_scale, st.fps_target, st.quality_step,
                s.thermal_status.map_or(String::new(), |v| v.to_string()), opt(s.thermal_headroom)
            );
            let _ = w.flush();
        }
        self.last = Some(s);
        self.history.push(s);
        Some(s)
    }

    /// The overlay's lines (empty while it is off or before the first window).
    pub fn overlay_lines(&self) -> Vec<String> {
        let Some(s) = self.last.filter(|_| self.overlay) else {
            return Vec::new();
        };
        let mut lines = vec![
            format!("{:.0} FPS  {:.1} MS  P95 {:.1}  P99 {:.1}", s.fps, s.mean_ms, s.p95_ms, s.p99_ms),
            format!("CPU {:.1} (WORK {:.1})  SIM {:.1}  RENDER {:.1}  STREAM {:.1}", s.cpu_ms, s.work_ms, s.sim_ms, s.render_ms, s.stream_ms),
            format!("DRAWS {:.0}  TRIS {:.0}K  INST {:.0}", s.draws, s.triangles / 1000.0, s.instances),
            format!(
                "TEX {:.0} MB ({}/{} BC)  STREAM {:.0} MB  RAM {}",
                s.status.texture_mb,
                s.status.compressed_textures,
                s.status.textures,
                s.status.streamer_mb,
                s.rss_mb.map_or("-".into(), |m| format!("{m:.0} MB"))
            ),
            format!(
                "SCALE {:.0}%  TARGET {:.0}  STEP {}",
                s.status.render_scale * 100.0,
                s.status.fps_target,
                s.status.quality_step
            ),
        ];
        if s.thermal_status.is_some() || s.thermal_headroom.is_some() {
            lines.push(format!(
                "THERMAL {}  HEADROOM {}",
                s.thermal_status.map_or("-".into(), |v| v.to_string()),
                s.thermal_headroom.map_or("-".into(), |v| format!("{v:.2}"))
            ));
        }
        lines
    }

    /// Cold-start versus sustained numbers of the whole run: the first minute against everything after it, and the
    /// last five minutes, for the end-of-run log. The first `LOADING` seconds (start-up loading) are left out.
    pub fn report(&self) -> String {
        let part = |label: &str, w: &[Summary]| -> String {
            if w.is_empty() {
                return format!("{label}: no data");
            }
            let n = w.len() as f32;
            let avg = |g: fn(&Summary) -> f32| w.iter().map(g).sum::<f32>() / n;
            let worst = |g: fn(&Summary) -> f32| w.iter().map(g).fold(0.0f32, f32::max);
            format!(
                "{label} ({:.0} s): {:.1} fps, p95 {:.1} ms (worst second {:.1}), p99 {:.1} ms, {} stalls, RAM {} MB, scale {:.2}, thermal status max {}",
                n,
                avg(|s| s.fps),
                avg(|s| s.p95_ms),
                worst(|s| s.p95_ms),
                avg(|s| s.p99_ms),
                w.iter().map(|s| s.stalls).sum::<usize>(),
                w.iter().filter_map(|s| s.rss_mb).fold(None, |m: Option<f32>, v| Some(m.map_or(v, |m| m.max(v)))).map_or("-".into(), |v| format!("{v:.0}")),
                avg(|s| s.status.render_scale),
                w.iter().filter_map(|s| s.thermal_status).max().map_or("-".into(), |v| v.to_string()),
            )
        };
        let skip = self.history.iter().take_while(|s| s.seconds < LOADING).count();
        let h = &self.history[skip..];
        let cold = &h[..h.len().min(60)];
        let sustained = &h[h.len().min(60)..];
        let last5 = &h[h.len().saturating_sub(300)..];
        format!("{}; {}; {}", part("first minute", cold), part("after the first minute", sustained), part("last 5 minutes", last5))
    }
}

/// Resident memory of the process in bytes, where the platform reports it.
pub fn resident_bytes() -> Option<u64> {
    #[cfg(any(target_os = "linux", target_os = "android"))]
    {
        let statm = std::fs::read_to_string("/proc/self/statm").ok()?;
        let pages: u64 = statm.split_whitespace().nth(1)?.parse().ok()?;
        return Some(pages * 4096);
    }
    #[cfg(windows)]
    {
        #[repr(C)]
        #[derive(Default)]
        struct Counters {
            cb: u32,
            page_faults: u32,
            peak_working_set: usize,
            working_set: usize,
            quota_peak_paged: usize,
            quota_paged: usize,
            quota_peak_nonpaged: usize,
            quota_nonpaged: usize,
            pagefile: usize,
            peak_pagefile: usize,
        }
        #[link(name = "kernel32")]
        unsafe extern "system" {
            fn GetCurrentProcess() -> isize;
            fn K32GetProcessMemoryInfo(process: isize, counters: *mut Counters, cb: u32) -> i32;
        }
        let mut c = Counters { cb: std::mem::size_of::<Counters>() as u32, ..Default::default() };
        // SAFETY: `c` is a correctly sized PROCESS_MEMORY_COUNTERS that outlives the call; the pseudo handle of the
        // current process needs no closing.
        let ok = unsafe { K32GetProcessMemoryInfo(GetCurrentProcess(), &mut c, c.cb) };
        return (ok != 0).then_some(c.working_set as u64);
    }
    #[allow(unreachable_code)]
    None
}

/// Android's thermal API (`AThermal_*` in libandroid, looked up at run time so older Android versions still load the
/// library): the device's thermal status (0 none .. 6 shutdown, API 30) and headroom (1.0 = throttling starts, API 31).
/// Read at most every two seconds; the headroom call is rate limited by the system and costs a binder call.
pub struct Thermal {
    #[cfg(target_os = "android")]
    api: Option<android_thermal::Api>,
    last: Option<Instant>,
    cached: (Option<i32>, Option<f32>),
}

const THERMAL_PERIOD: Duration = Duration::from_secs(2);

impl Thermal {
    pub fn new() -> Self {
        Self {
            #[cfg(target_os = "android")]
            api: android_thermal::Api::load(),
            last: None,
            cached: (None, None),
        }
    }

    pub fn poll(&mut self) -> (Option<i32>, Option<f32>) {
        if self.last.is_some_and(|t| t.elapsed() < THERMAL_PERIOD) {
            return self.cached;
        }
        self.last = Some(Instant::now());
        #[cfg(target_os = "android")]
        if let Some(api) = &self.api {
            self.cached = api.read();
        }
        self.cached
    }
}

impl Default for Thermal {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(target_os = "android")]
mod android_thermal {
    use std::ffi::{c_void, CStr};

    type Acquire = unsafe extern "C" fn() -> *mut c_void;
    type Status = unsafe extern "C" fn(*mut c_void) -> i32;
    type Headroom = unsafe extern "C" fn(*mut c_void, i32) -> f32;

    pub struct Api {
        manager: *mut c_void,
        status: Option<Status>,
        headroom: Option<Headroom>,
    }

    // SAFETY: the thermal manager handle is thread safe per the NDK documentation; we only use it from one thread.
    unsafe impl Send for Api {}

    unsafe fn sym<T>(lib: *mut c_void, name: &CStr) -> Option<T> {
        // SAFETY: the caller passes a handle from dlopen; the symbol's type is the NDK's declared signature.
        let p = unsafe { libc::dlsym(lib, name.as_ptr()) };
        (!p.is_null()).then(|| unsafe { std::mem::transmute_copy::<*mut c_void, T>(&p) })
    }

    impl Api {
        pub fn load() -> Option<Self> {
            // SAFETY: libandroid is part of every Android system image; dlopen of it has no side effects.
            let lib = unsafe { libc::dlopen(c"libandroid.so".as_ptr(), libc::RTLD_NOW) };
            if lib.is_null() {
                return None;
            }
            // SAFETY: symbols looked up by their NDK names with their NDK signatures (android/thermal.h).
            let acquire: Acquire = unsafe { sym(lib, c"AThermal_acquireManager") }?;
            let status: Option<Status> = unsafe { sym(lib, c"AThermal_getCurrentThermalStatus") };
            let headroom: Option<Headroom> = unsafe { sym(lib, c"AThermal_getThermalHeadroom") };
            // SAFETY: AThermal_acquireManager takes no arguments and returns an owned manager (never released: it
            // lives as long as the app).
            let manager = unsafe { acquire() };
            if manager.is_null() {
                return None;
            }
            tracing::info!("thermal API: status {}, headroom {}", status.is_some(), headroom.is_some());
            Some(Self { manager, status, headroom })
        }

        pub fn read(&self) -> (Option<i32>, Option<f32>) {
            // SAFETY: valid manager from AThermal_acquireManager; the functions take it and plain values.
            let status = self.status.map(|f| unsafe { f(self.manager) }).filter(|&s| s >= 0);
            // forecast 0 s: the current headroom; NaN when called too often or unsupported
            let headroom = self.headroom.map(|f| unsafe { f(self.manager, 0) }).filter(|h| h.is_finite());
            (status, headroom)
        }
    }
}

/// Asks Android to run the display at `fps` (`ANativeWindow_setFrameRate`, Android 11+, looked up at run time): a
/// 120 Hz panel showing a 60 fps cap then refreshes at 60, which paces the frames evenly and saves power. A hint the
/// system may ignore; nothing happens elsewhere or for `fps` 0 (uncapped).
#[allow(unused_variables)]
pub fn request_display_rate(window: &winit::window::Window, fps: f32) {
    #[cfg(target_os = "android")]
    {
        use winit::raw_window_handle::{HasWindowHandle, RawWindowHandle};
        if fps <= 0.0 {
            return;
        }
        let Ok(handle) = window.window_handle() else { return };
        let RawWindowHandle::AndroidNdk(h) = handle.as_raw() else { return };
        type SetFrameRate = unsafe extern "C" fn(*mut std::ffi::c_void, f32, i8) -> i32;
        // SAFETY: libandroid is always present; the symbol has the NDK signature (android/native_window.h)
        let f: Option<SetFrameRate> = unsafe {
            let lib = libc::dlopen(c"libandroid.so".as_ptr(), libc::RTLD_NOW);
            let p = if lib.is_null() { std::ptr::null_mut() } else { libc::dlsym(lib, c"ANativeWindow_setFrameRate".as_ptr()) };
            (!p.is_null()).then(|| std::mem::transmute::<*mut std::ffi::c_void, SetFrameRate>(p))
        };
        let Some(f) = f else {
            tracing::info!("display rate: ANativeWindow_setFrameRate unavailable (Android 10 or older)");
            return;
        };
        // SAFETY: the window handle is the live native window of `window`; compatibility 0 = DEFAULT (a game)
        let r = unsafe { f(h.a_native_window.as_ptr(), fps, 0) };
        tracing::info!("display rate: asked for {fps:.0} Hz ({})", if r == 0 { "ok" } else { "refused" });
    }
}
