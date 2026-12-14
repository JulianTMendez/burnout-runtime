//! Graphics presets and the adaptive quality governor.
//!
//! A preset (`--quality low|medium|high|ultra`) is a set of the existing command-line switches, inserted ahead of
//! the user's own arguments so any of them can still be set one by one (a later value wins). `custom` (the desktop
//! default) inserts nothing. The Android build starts from `medium`; `args.txt` can name another preset or override
//! single settings, and is where a choice persists.
//!
//! The governor (`--auto-quality`, on by default on Android) works above the dynamic resolution: when frames stay late
//! with the render scale already at its floor, or the device reports thermal pressure, it takes one step down a
//! fixed ladder (fewer shadow cascades, reflection faces, a shorter prop and traffic range, a shorter draw distance and
//! earlier LODs, and finally a lower frame rate target); after a long calm spell it takes one step back up. Steps are
//! at least `DOWN_COOLDOWN` apart, and a step up that has to be undone doubles the wait before the next one.

use std::time::Duration;

/// The switches of each preset. Values are first tunings for phones (measured on the desktop and on an Adreno 8xx
/// phone; see docs/ANDROID_PERFORMANCE.md), not guarantees for every device.
pub fn preset_args(name: &str) -> Option<&'static [&'static str]> {
    Some(match name {
        "custom" => &[],
        "low" => &[
            "--fps-cap", "30", "--render-scale", "0.7", "--render-scale-min", "0.5", "--dynamic-res",
            "--texture-quality", "1", "--shadow-shift", "2", "--shadow-cascades", "2", "--env-faces", "1",
            "--draw-distance", "350", "--prop-distance", "150", "--traffic-distance", "160", "--traffic-min-size", "0.008",
            "--traffic-shadow-distance", "40", "--traffic-cascade-margin", "8", "--lod-scale", "0.6", "--min-size", "0.006",
            "--min-shadow-size", "0.016", "--far-shadow-min-size", "0.04",
        ],
        // the Android defaults this build shipped with before presets existed
        "medium" => &[
            "--fps-cap", "60", "--render-scale", "0.75", "--render-scale-min", "0.5", "--dynamic-res",
            "--texture-quality", "0", "--shadow-shift", "1", "--shadow-cascades", "3", "--env-faces", "1",
            "--draw-distance", "450", "--prop-distance", "220", "--traffic-distance", "220", "--traffic-min-size", "0.006",
            "--traffic-shadow-distance", "60", "--traffic-cascade-margin", "12", "--lod-scale", "0.75", "--min-size", "0.004",
            "--min-shadow-size", "0.012", "--far-shadow-min-size", "0.03",
        ],
        "high" => &[
            "--fps-cap", "60", "--render-scale", "0.9", "--render-scale-min", "0.6", "--dynamic-res",
            "--texture-quality", "0", "--shadow-shift", "1", "--shadow-cascades", "3", "--env-faces", "3",
            "--draw-distance", "600", "--prop-distance", "300", "--traffic-distance", "260", "--traffic-min-size", "0.004",
            "--traffic-shadow-distance", "90", "--traffic-cascade-margin", "12", "--lod-scale", "0.9", "--min-size", "0.003",
            "--min-shadow-size", "0.008", "--far-shadow-min-size", "0.02",
        ],
        "ultra" => &[
            "--fps-cap", "90", "--render-scale", "1.0", "--render-scale-min", "0.7", "--dynamic-res",
            "--texture-quality", "0", "--shadow-shift", "0", "--shadow-cascades", "3", "--env-faces", "3",
            "--draw-distance", "700", "--lod-scale", "1.0",
        ],
        _ => return None,
    })
}

/// Expands `--quality NAME` (or `--quality=NAME`) in `args` (program name first) into its preset's switches, placed
/// right after the program name so everything the user gave still overrides them. Unknown names are an error.
pub fn expand_preset(args: Vec<String>) -> Result<Vec<String>, String> {
    let mut name = None;
    let mut rest = Vec::with_capacity(args.len());
    let mut it = args.into_iter();
    rest.extend(it.next());
    while let Some(a) = it.next() {
        if a == "--quality" {
            name = Some(it.next().ok_or("--quality needs a value: low, medium, high, ultra or custom")?);
        } else if let Some(v) = a.strip_prefix("--quality=") {
            name = Some(v.to_string());
        } else {
            rest.push(a);
        }
    }
    let Some(name) = name else { return Ok(rest) };
    let preset = preset_args(&name).ok_or_else(|| format!("unknown --quality {name:?}: low, medium, high, ultra or custom"))?;
    let mut out = Vec::with_capacity(rest.len() + preset.len());
    out.extend(rest.drain(..1));
    out.extend(preset.iter().map(|s| s.to_string()));
    out.extend(rest);
    Ok(out)
}

/// The settings the governor may change while running.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Knobs {
    pub shadow_cascades: usize,
    pub env_faces: usize,
    pub prop_distance: f32,
    pub traffic_distance: f32,
    pub draw_distance: f32,
    pub lod_scale: f32,
    pub min_size: f32,
    pub fps_target: f32,
}

/// Frame rate targets, highest first; a lower target is the next one down that the display can pace evenly on
/// 60/90/120 Hz panels.
const FPS_STEPS: [f32; 5] = [120.0, 90.0, 60.0, 40.0, 30.0];

/// The ladder: each level applies one more of these to the configured settings.
const LADDER: usize = 6;

impl Knobs {
    /// The settings `steps` levels down from `base`.
    pub fn at_level(base: Knobs, steps: usize) -> Knobs {
        let mut k = base;
        let prop = if base.prop_distance > 0.0 { base.prop_distance } else { base.draw_distance };
        let traffic = if base.traffic_distance > 0.0 { base.traffic_distance } else { base.draw_distance };
        for level in 1..=steps.min(LADDER) {
            match level {
                // the farthest cascade only covers where shadows have mostly faded out
                1 => k.shadow_cascades = base.shadow_cascades.min(2),
                // one reflection face a frame instead of three
                2 => k.env_faces = base.env_faces.min(1),
                // small props and traffic stop sooner and sub-pixel clutter goes earlier
                3 => {
                    k.prop_distance = prop * 0.7;
                    k.traffic_distance = traffic * 0.8;
                    k.min_size = base.min_size.max(0.004) * 1.5;
                }
                // a shorter view and earlier LODs (the PVS backdrop keeps the skyline)
                4 => {
                    k.draw_distance = base.draw_distance * 0.85;
                    k.lod_scale = base.lod_scale * 0.8;
                }
                // a lower frame rate the device can hold, then the one below that
                5 | 6 => {
                    k.fps_target = FPS_STEPS.iter().copied().find(|&f| f < k.fps_target - 0.5).unwrap_or(k.fps_target).max(30.0);
                }
                _ => {}
            }
        }
        k
    }
}

/// Seconds of late windows (with the scale at its floor) before a step down.
const LATE_WINDOWS: u32 = 3;
const DOWN_COOLDOWN: Duration = Duration::from_secs(6);
/// Thermal pressure alone steps down more slowly: the heat builds over minutes, and each step needs time to show.
const HOT_COOLDOWN: Duration = Duration::from_secs(20);
/// Calm seconds before the first step back up; doubles (to `MAX_HOLD`) when a step up is undone.
const MIN_HOLD: u32 = 30;
const MAX_HOLD: u32 = 240;
/// A window is late when its 95th percentile frame is over this many target frame times, calm under the second.
const LATE: f32 = 1.2;
const CALM: f32 = 0.85;
/// Android thermal status at and over which the governor steps down on its own (2 moderate, 3 severe), and the
/// headroom over which it treats the device as about to throttle.
const THERMAL_STATUS: i32 = 2;
const THERMAL_HEADROOM: f32 = 0.95;
const THERMAL_SEVERE: i32 = 3;

pub struct Governor {
    base: Knobs,
    level: usize,
    late: u32,
    calm: u32,
    hold: u32,
    since_change: Duration,
    /// the last change was a step up
    stepped_up: bool,
}

/// What a window looked like to the governor.
#[derive(Clone, Copy, Debug, Default)]
pub struct Window {
    pub seconds: f32,
    pub p95_ms: f32,
    /// the dynamic resolution is at its lowest scale (or there is none)
    pub scale_at_floor: bool,
    /// ... and at its highest (or there is none)
    pub scale_at_top: bool,
    /// mean CPU work of the window's frames (ms): the frame is CPU-bound when it takes most of the budget, and then
    /// the dynamic resolution cannot help, so late windows count without the scale at its floor
    pub work_ms: f32,
    pub thermal_status: Option<i32>,
    pub thermal_headroom: Option<f32>,
}

impl Governor {
    pub fn new(base: Knobs) -> Self {
        Self { base, level: 0, late: 0, calm: 0, hold: MIN_HOLD, since_change: Duration::ZERO, stepped_up: false }
    }

    pub fn level(&self) -> usize {
        self.level
    }

    pub fn knobs(&self) -> Knobs {
        Knobs::at_level(self.base, self.level)
    }

    /// Feeds a one-second window; returns the new settings when the level changed.
    pub fn window(&mut self, w: Window) -> Option<Knobs> {
        self.since_change += Duration::from_secs_f32(w.seconds.clamp(0.0, 5.0));
        let target_ms = 1000.0 / self.knobs().fps_target.max(1.0);
        // the headroom is the better signal where the device reports it: a OnePlus CPH2767 reports "moderate" (2) at
        // a headroom of 0.75, well before it throttles; the status alone decides only without a headroom, or when severe
        let hot = match w.thermal_headroom {
            Some(h) => h >= THERMAL_HEADROOM || w.thermal_status.is_some_and(|s| s >= THERMAL_SEVERE),
            None => w.thermal_status.is_some_and(|s| s >= THERMAL_STATUS),
        };
        let late = w.p95_ms > target_ms * LATE;
        let cpu_bound = w.work_ms > target_ms * 0.85;
        if late && (w.scale_at_floor || cpu_bound) {
            self.late += 1;
        } else if !late {
            self.late = 0;
        }
        // under a frame cap every frame takes the target time, so on-time frames with CPU work to spare also count
        let spare = w.p95_ms <= target_ms * 1.05 && w.work_ms > 0.0 && w.work_ms < target_ms * CALM;
        if !late && !hot && (w.p95_ms < target_ms * CALM || spare) && w.scale_at_top {
            self.calm += 1;
        } else {
            self.calm = 0;
        }
        let before = self.level;
        let down = (self.late >= LATE_WINDOWS && self.since_change >= DOWN_COOLDOWN) || (hot && self.since_change >= HOT_COOLDOWN);
        if down && self.level < LADDER {
            if self.stepped_up {
                // the last step up did not hold
                self.hold = (self.hold * 2).min(MAX_HOLD);
            }
            self.level += 1;
            self.stepped_up = false;
        } else if self.calm >= self.hold && self.level > 0 {
            self.level -= 1;
            self.stepped_up = true;
        }
        if self.level == before {
            return None;
        }
        (self.late, self.calm, self.since_change) = (0, 0, Duration::ZERO);
        let k = self.knobs();
        tracing::info!("quality governor: level {before} -> {} (p95 {:.1} ms, thermal {:?}/{:?}): {k:?}", self.level, w.p95_ms, w.thermal_status, w.thermal_headroom);
        Some(k)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn base() -> Knobs {
        Knobs {
            shadow_cascades: 3,
            env_faces: 3,
            prop_distance: 0.0,
            traffic_distance: 220.0,
            draw_distance: 450.0,
            lod_scale: 0.75,
            min_size: 0.004,
            fps_target: 60.0,
        }
    }

    fn win(p95: f32, floor: bool) -> Window {
        Window { seconds: 1.0, p95_ms: p95, scale_at_floor: floor, scale_at_top: !floor, ..Default::default() }
    }

    #[test]
    fn presets_expand_ahead_of_the_users_switches() {
        let args: Vec<String> = ["bp", "--world", "--quality", "low", "--fps-cap", "60"].map(String::from).to_vec();
        let out = expand_preset(args).unwrap();
        assert_eq!(out[0], "bp");
        assert_eq!(out[1], "--fps-cap");
        assert_eq!(out[2], "30");
        assert_eq!(&out[out.len() - 3..], ["--world", "--fps-cap", "60"]);
        assert!(expand_preset(vec!["bp".into(), "--quality=nope".into()]).is_err());
        for name in ["low", "medium", "high", "ultra", "custom"] {
            assert!(preset_args(name).is_some());
        }
    }

    #[test]
    fn late_frames_only_count_once_the_scale_is_at_its_floor() {
        let mut g = Governor::new(base());
        for _ in 0..20 {
            assert!(g.window(win(30.0, false)).is_none());
        }
        let changes: Vec<_> = (0..20).filter_map(|_| g.window(win(30.0, true))).collect();
        assert!(!changes.is_empty());
        assert_eq!(changes[0].shadow_cascades, 2);
        assert_eq!(changes[0].fps_target, 60.0);
    }

    #[test]
    fn the_ladder_ends_at_a_lower_frame_rate_and_comes_back_after_a_calm_spell() {
        let mut g = Governor::new(base());
        for _ in 0..200 {
            g.window(win(40.0, true));
        }
        assert_eq!(g.level(), LADDER);
        assert_eq!(g.knobs().fps_target, 30.0);
        for _ in 0..2000 {
            g.window(win(5.0, false));
        }
        assert_eq!(g.level(), 0);
        assert_eq!(g.knobs(), base());
    }

    #[test]
    fn cpu_bound_late_windows_step_down_above_the_floor() {
        let mut g = Governor::new(base());
        let w = Window { work_ms: 20.0, ..win(25.0, false) };
        assert!((0..20).any(|_| g.window(w).is_some()));
    }

    #[test]
    fn thermal_pressure_steps_down_without_late_frames() {
        let mut g = Governor::new(base());
        let hot = Window { thermal_status: Some(3), ..win(10.0, false) };
        let n = (0..30).filter(|_| g.window(hot).is_some()).count();
        assert_eq!(n, 1, "one step per {HOT_COOLDOWN:?} of heat");
    }

    #[test]
    fn moderate_status_with_headroom_left_is_not_pressure() {
        let mut g = Governor::new(base());
        let warm = Window { thermal_status: Some(2), thermal_headroom: Some(0.75), ..win(10.0, false) };
        assert!((0..120).all(|_| g.window(warm).is_none()));
        let hot = Window { thermal_headroom: Some(0.97), ..warm };
        assert!((0..30).any(|_| g.window(hot).is_some()));
    }

    #[test]
    fn capped_frames_with_cpu_to_spare_recover() {
        let mut g = Governor::new(base());
        for _ in 0..20 {
            g.window(Window { work_ms: 20.0, ..win(25.0, false) });
        }
        assert!(g.level() > 0);
        let capped = Window { work_ms: 12.0, ..win(16.7, false) };
        for _ in 0..600 {
            g.window(capped);
        }
        assert_eq!(g.level(), 0);
    }

    #[test]
    fn on_time_frames_change_nothing() {
        let mut g = Governor::new(base());
        assert!((0..600).all(|_| g.window(win(15.0, false)).is_none()));
    }
}
