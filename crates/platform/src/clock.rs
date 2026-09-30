//! Fixed-step simulation clock. Render runs at a variable rate; simulation ticks
//! at `sim_hz`. The original's real simulation rate is UNKNOWN and must be
//! measured (see research/UNKNOWN.md); 60 Hz is a placeholder.

use std::time::Duration;

pub const DEFAULT_SIM_HZ: u32 = 60;
/// Cap on catch-up ticks per frame so a stall cannot spiral.
const MAX_TICKS_PER_FRAME: u32 = 8;

#[derive(Debug, Clone)]
pub struct FixedClock {
    step: Duration,
    accumulator: Duration,
    tick: u64,
}

impl FixedClock {
    pub fn new(sim_hz: u32) -> Self {
        assert!(sim_hz > 0);
        Self {
            step: Duration::from_secs_f64(1.0 / sim_hz as f64),
            accumulator: Duration::ZERO,
            tick: 0,
        }
    }

    pub fn step(&self) -> Duration {
        self.step
    }

    pub fn tick_count(&self) -> u64 {
        self.tick
    }

    /// Feed real elapsed time; returns how many fixed ticks to run now.
    pub fn advance(&mut self, real_dt: Duration) -> u32 {
        self.accumulator += real_dt;
        let mut n = 0;
        while self.accumulator >= self.step && n < MAX_TICKS_PER_FRAME {
            self.accumulator -= self.step;
            self.tick += 1;
            n += 1;
        }
        if n == MAX_TICKS_PER_FRAME {
            self.accumulator = Duration::ZERO;
        }
        n
    }

    /// Interpolation factor in [0,1) for rendering between ticks.
    pub fn alpha(&self) -> f32 {
        (self.accumulator.as_secs_f64() / self.step.as_secs_f64()) as f32
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ticks_match_elapsed_time() {
        let mut c = FixedClock::new(60);
        let mut total = 0;
        for _ in 0..1000 {
            total += c.advance(Duration::from_millis(10));
        }
        // 10 s at 60 Hz = 600 ticks (allow one for rounding of the step).
        assert!((599..=601).contains(&total), "got {total}");
        assert_eq!(c.tick_count() as u32, total);
    }

    #[test]
    fn stall_is_capped() {
        let mut c = FixedClock::new(60);
        assert_eq!(c.advance(Duration::from_secs(5)), 8);
        assert_eq!(c.advance(Duration::ZERO), 0);
    }
}
