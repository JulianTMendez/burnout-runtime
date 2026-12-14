//! Dynamic render resolution: lowers the 3D render scale when frames run late and raises it again, slowly, when
//! they have been on time for a while, so a phone holds its frame rate in busy scenes without always paying for the
//! lowest resolution. A step back up that fails (late frames follow) doubles how long the next one waits.

const STEP: f32 = 0.05;
/// A frame is late when it takes more than this many target frame times.
const LATE: f32 = 1.25;
/// Frames are judged in windows of this many seconds.
const WINDOW: f32 = 1.0;
/// Seconds of on-time frames before the first step up.
const MIN_HOLD: f32 = 5.0;
const MAX_HOLD: f32 = 40.0;
/// A frame whose CPU work is over this many target frame times is CPU-bound.
const CPU_BOUND: f32 = 0.9;
/// Frame times above this are loading stalls or a pause, not rendering cost.
const STALL: f32 = 0.25;

pub struct DynRes {
    min: f32,
    max: f32,
    scale: f32,
    target: f32,
    window: f32,
    frames: u32,
    late: u32,
    /// seconds of on-time windows since the last change
    calm: f32,
    hold: f32,
}

impl DynRes {
    /// `max` is the scale to start at and never exceed; `fps` the frame rate to hold.
    pub fn new(min: f32, max: f32, fps: f32) -> Self {
        let max = max.clamp(0.25, 1.0);
        Self {
            min: min.clamp(0.25, max),
            max,
            scale: max,
            target: 1.0 / fps.max(1.0),
            window: 0.0,
            frames: 0,
            late: 0,
            calm: 0.0,
            hold: MIN_HOLD,
        }
    }

    pub fn scale(&self) -> f32 {
        self.scale
    }

    /// The scale is as low as it may go (the quality governor takes over from here).
    pub fn at_floor(&self) -> bool {
        self.scale <= self.min + 1e-4
    }

    pub fn at_top(&self) -> bool {
        self.scale >= self.max - 1e-4
    }

    /// Holds a new frame rate from now on (the quality governor lowered or restored the target).
    pub fn set_fps(&mut self, fps: f32) {
        self.target = 1.0 / fps.max(1.0);
        (self.window, self.frames, self.late, self.calm) = (0.0, 0, 0, 0.0);
    }

    /// Feeds one frame's duration in seconds; returns the new scale when it changed.
    pub fn frame(&mut self, dt: f32) -> Option<f32> {
        self.frame_with_cpu(dt, 0.0)
    }

    /// As `frame`, with the frame's CPU work in seconds (its time minus waiting for the GPU and the display). A late
    /// frame whose CPU work alone took most of the budget is CPU-bound: fewer pixels would not help it, so it does
    /// not count (on a phone a crash's physics otherwise dropped the scale for the rest of the drive).
    pub fn frame_with_cpu(&mut self, dt: f32, cpu: f32) -> Option<f32> {
        if dt > STALL {
            return None;
        }
        self.window += dt;
        self.frames += 1;
        self.late += (dt > self.target * LATE && cpu < self.target * CPU_BOUND) as u32;
        if self.window < WINDOW {
            return None;
        }
        let late_share = self.late as f32 / self.frames.max(1) as f32;
        let secs = self.window;
        (self.window, self.frames, self.late) = (0.0, 0, 0);
        let before = self.scale;
        if late_share > 0.2 {
            self.scale = (self.scale - STEP).max(self.min);
            self.calm = 0.0;
            if self.scale < before {
                self.hold = (self.hold * 2.0).min(MAX_HOLD);
            }
        } else if late_share == 0.0 {
            self.calm += secs;
            if self.calm >= self.hold && self.scale < self.max {
                self.scale = (self.scale + STEP).min(self.max);
                self.calm = 0.0;
                // it held at the lower scale: a bit less patience next time
                self.hold = (self.hold * 0.75).max(MIN_HOLD);
            }
        }
        ((self.scale - before).abs() > 1e-4).then_some(self.scale)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(d: &mut DynRes, dt: f32, seconds: f32) -> Vec<f32> {
        (0..(seconds / dt) as u32)
            .filter_map(|_| d.frame(dt))
            .collect()
    }

    #[test]
    fn late_frames_lower_the_scale_to_the_floor() {
        let mut d = DynRes::new(0.5, 0.75, 60.0);
        let steps = run(&mut d, 0.03, 20.0);
        assert_eq!(*steps.first().unwrap(), 0.70);
        assert!((d.scale() - 0.5).abs() < 1e-4);
    }

    #[test]
    fn on_time_frames_never_change_it() {
        let mut d = DynRes::new(0.5, 0.75, 60.0);
        assert!(run(&mut d, 1.0 / 60.0, 60.0).is_empty());
    }

    #[test]
    fn it_recovers_after_a_calm_spell_but_not_above_the_maximum() {
        let mut d = DynRes::new(0.5, 0.75, 60.0);
        run(&mut d, 0.03, 2.0);
        assert!(d.scale() < 0.75);
        run(&mut d, 1.0 / 60.0, 120.0);
        assert!((d.scale() - 0.75).abs() < 1e-4);
    }

    #[test]
    fn cpu_bound_late_frames_keep_the_scale() {
        let mut d = DynRes::new(0.5, 0.75, 60.0);
        assert!((0..2000).all(|_| d.frame_with_cpu(0.03, 0.025).is_none()));
        // the same late frames with little CPU work are GPU- or fill-bound: those lower it
        for _ in 0..100 {
            d.frame_with_cpu(0.03, 0.005);
        }
        assert!(d.scale() < 0.75);
    }

    #[test]
    fn stalls_are_ignored() {
        let mut d = DynRes::new(0.5, 0.75, 60.0);
        assert!(run(&mut d, 1.0, 30.0).is_empty());
    }
}
