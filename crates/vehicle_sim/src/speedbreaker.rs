//! Speedbreaker: NFS Most Wanted (2005)'s slow-motion driving aid, which the game's code calls the "game breaker".
//! Pressing the button slows the world to a quarter speed while the car keeps sharper handling; a charge bar
//! drains while it runs and refills from fast driving and drifting.
//!
//! Transcribed from the NFS Most Wanted decompilation (dbalatoni13/nfsmw, GC `GOWE69`; paths relative to
//! `src/Speed/Indep/Src/`) and the user's own GC `NFSMWRELEASE.ELF` for the parts the decomp leaves unsolved.
//! No MW code or data is shipped. Tags as in `docs/police-ai/REVERSE_ENGINEERING.md`: SRC = read in the decomp
//! source, ELF = read in the disassembly of the user's executable, DESIGN = this runtime's own choice.
//!
//! - Charge, toggle and drain: `Sim/Entities/LocalPlayer.cpp` `ToggleGameBreaker`, `CanDoGameBreaker`,
//!   `DoGameBreaker` (SRC; the tweak values are confirmed in the ELF's `.data` at 0x80435884..0x80435890).
//! - Drift recharge: `Physics/Behaviors/SuspensionRacer.cpp` `DoDrifting` (SRC).
//! - Handling: `SuspensionRacer::OnTaskSimulate` and the steering tail of `DoSteering` (SRC). The 1/3 s
//!   physics ramp-out there is dead code (`mGameBreaker` is zeroed just before it is tested), so the handling
//!   switches on and off at once; this port keeps that.
//! - World speed: `QuickGame::OnManageTime` @0x80281F1C (ELF; the decomp has only the declaration).
//! - Collision mass: `EPursuitBreaker::EPursuitBreaker` @0x801E0DFC (ELF) scales the player's collision mass by
//!   `Tweak_GameBreakerCollisionMass` (2.0) while the breaker runs.

/// `Tweak_GameBreakerRechargeTime` (SRC, ELF 0x80435884): seconds of fast driving that fill an empty bar.
pub const RECHARGE_TIME: f32 = 25.0;
/// `Tweak_GameBreakerRechargeSpeed` (SRC, ELF 0x80435888): the bar refills only above this speed (mph).
pub const RECHARGE_SPEED_MPH: f32 = 100.0;
/// `DoGameBreaker`: charge spent per real second while running (a full bar lasts 10 s of real time) (SRC).
pub const DRAIN_PER_REAL_SECOND: f32 = 0.1;
/// `CanDoGameBreaker`: the breaker needs at least this speedometer reading (mph) to start or to keep running (SRC).
pub const MIN_SPEED_MPH: f32 = 30.0;
/// `Tweak_GameBreakerCollisionMass` (SRC, ELF 0x80435890): the player's collision mass multiplier while running.
pub const COLLISION_MASS_SCALE: f32 = 2.0;

/// `Tweak_GameBreakerDriftRechargePerSec` (SRC): charge per second of a full drift.
pub const DRIFT_RECHARGE_PER_SEC: f32 = 0.5;
/// `Tweak_GameBreakerDriftRechargeMinSpeed` (SRC): drifts charge the bar only above this speed (mph).
pub const DRIFT_RECHARGE_MIN_SPEED_MPH: f32 = 35.0;
/// `Tweak_GameBreakerDriftRechargeYaw` (SRC): ...and only past this slip angle (degrees).
pub const DRIFT_RECHARGE_YAW_DEG: f32 = 30.0;

/// `Tweak_GameBreakerExtraGs` (SRC): extra weight along the body's up axis, in g (negative = pressed down).
pub const EXTRA_GS: f32 = -2.0;
/// `OnTaskSimulate` `drag_pct = 1 - breaker * 0.75` (SRC): the aerodynamic drag kept while running.
pub const DRAG_KEPT: f32 = 0.25;
/// `Tweak_GameBreakerMaxSteer` (SRC): the steering angle (degrees) at full lock while running.
pub const MAX_STEER_DEG: f32 = 60.0;
/// `Tweak_GameBreakerGripIncrease` (SRC, `SuspensionRacer::TuneWheelParams`): the front tyres' extra friction at full
/// steering input while running (1.75x at full lock).
pub const GRIP_INCREASE: f32 = 0.75;

/// `OnManageTime` (ELF, .rodata 0x80404870): the world speed the breaker slows to.
pub const SLOW_SPEED: f32 = 0.25;
/// `OnManageTime` (ELF 0x80404874): how fast the world slows on entry, in speed per real second.
pub const SLOW_RATE: f32 = 2.0;
/// `OnManageTime` (ELF 0x80404878): how fast the world returns to full speed on exit, in speed per real second.
pub const RECOVER_RATE: f32 = 0.5;

/// The player's breaker (`LocalPlayer::mGameBreakerCharge` / `mInGameBreaker`) and the world clock it drives
/// (`QuickGame::mInGameBreaker` and the sim speed `OnManageTime` returns).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SpeedBreaker {
    /// 0..1. A new player starts full (`LocalPlayer` constructor: `mGameBreakerCharge(1.0f)`).
    pub charge: f32,
    active: bool,
    /// The world's speed, 1 = normal (`Sim::mSpeed`).
    time_scale: f32,
    /// `QuickGame::mInGameBreaker`: the clock is in (or recovering from) a breaker.
    clock_in_breaker: bool,
    /// Turned on and off this frame (for the host's sounds), consumed by [`SpeedBreaker::take_toggled`].
    toggled: Option<bool>,
}

impl Default for SpeedBreaker {
    fn default() -> Self {
        Self { charge: 1.0, active: false, time_scale: 1.0, clock_in_breaker: false, toggled: None }
    }
}

/// What the player's car is doing, for one update.
#[derive(Debug, Clone, Copy, Default)]
pub struct CarStatus {
    /// Speedometer reading (mph, unsigned).
    pub speed_mph: f32,
    /// The car cannot be driven (wrecked, frozen, on a start line, in a cutscene). DESIGN: MW's
    /// `IsAnimating() / IsStaging() / IsLoading()` stand-ins; a Burnout wreck counts too.
    pub busy: bool,
}

impl SpeedBreaker {
    pub fn active(&self) -> bool {
        self.active
    }

    /// The world speed this frame (1 = normal).
    pub fn time_scale(&self) -> f32 {
        self.time_scale
    }

    /// `IGameState::InGameBreaker` (`QuickGame::mInGameBreaker`): the clock is slowed or recovering from a breaker.
    /// The look and the sound mode follow this, not the button.
    pub fn clock_in_breaker(&self) -> bool {
        self.clock_in_breaker
    }

    /// The world speed while the breaker owns the clock (slowing, slowed or recovering), else 1: what the sound
    /// follows (MW's `SND_PURSUITBREAKER` mode), without picking up a crash replay's slow motion.
    pub fn breaker_time_scale(&self) -> f32 {
        if self.clock_in_breaker { self.time_scale } else { 1.0 }
    }

    /// The handling blend the physics uses (`SuspensionRacer::mGameBreaker`): 1 while running, else 0.
    pub fn handling(&self) -> f32 {
        if self.active { 1.0 } else { 0.0 }
    }

    /// The player's collision mass multiplier.
    pub fn collision_mass_scale(&self) -> f32 {
        if self.active { COLLISION_MASS_SCALE } else { 1.0 }
    }

    /// The last on/off change since the previous call.
    pub fn take_toggled(&mut self) -> Option<bool> {
        self.toggled.take()
    }

    /// `CanDoGameBreaker` (single-player only and an existing NIS are the host's business).
    pub fn can_start(car: CarStatus) -> bool {
        car.speed_mph >= MIN_SPEED_MPH && !car.busy
    }

    fn set(&mut self, on: bool) {
        if on != self.active {
            self.active = on;
            self.toggled = Some(on);
        }
    }

    /// `ToggleGameBreaker`: the button was pressed. Returns whether anything changed.
    pub fn toggle(&mut self, car: CarStatus) -> bool {
        if !Self::can_start(car) && !self.active {
            return false;
        }
        if self.active {
            self.set(false);
        } else if self.charge > 0.0 {
            self.set(true);
        } else {
            return false;
        }
        true
    }

    /// `ResetGameBreaker`: a full or empty bar, and the breaker off.
    pub fn reset(&mut self, full: bool) {
        self.charge = if full { 1.0 } else { 0.0 };
        self.set(false);
    }

    /// `DoGameBreaker`, once a frame: `sim_dt` is the frame's game time, `real_dt` its real time.
    pub fn update_charge(&mut self, sim_dt: f32, real_dt: f32, car: CarStatus) {
        if !Self::can_start(car) {
            self.set(false);
            return;
        }
        if self.active {
            self.charge = (self.charge - real_dt * DRAIN_PER_REAL_SECOND).max(0.0);
        } else if car.speed_mph > RECHARGE_SPEED_MPH {
            self.charge = (self.charge + sim_dt / RECHARGE_TIME).min(1.0);
        }
        if self.charge <= 0.0 {
            self.set(false);
        }
    }

    /// The drift leg of `SuspensionRacer::DoDrifting`, once a physics step of `dt` game seconds: a drift past
    /// 30 degrees of slip above 35 mph charges the bar by `drift` (0..1, the drift's strength) half a bar a second.
    /// (`ChargeGameBreaker` clamps the charge to 0..1.)
    pub fn charge_drift(&mut self, dt: f32, speed_mph: f32, slip_rad: f32, drift: f32) {
        if !self.active && speed_mph > DRIFT_RECHARGE_MIN_SPEED_MPH && slip_rad.abs() > DRIFT_RECHARGE_YAW_DEG.to_radians() {
            self.charge = (self.charge + dt * DRIFT_RECHARGE_PER_SEC * drift.clamp(0.0, 1.0)).clamp(0.0, 1.0);
        }
    }

    /// `QuickGame::OnManageTime`, once a frame of `real_dt` seconds. `camera_scale` is a slow motion something else
    /// asked for (a crash replay, a takedown cam): below 1 it wins at once and ends the clock's breaker, as the
    /// camera's requested speed does in MW.
    pub fn update_clock(&mut self, real_dt: f32, camera_scale: f32) {
        let (target, rate) = if camera_scale < 1.0 {
            self.clock_in_breaker = false;
            (camera_scale.max(0.01), 0.0)
        } else if self.active {
            self.clock_in_breaker = true;
            (SLOW_SPEED, SLOW_RATE)
        } else if self.clock_in_breaker && self.time_scale < 1.0 {
            (1.0, RECOVER_RATE)
        } else {
            self.clock_in_breaker = false;
            (1.0, 0.0)
        };
        self.time_scale = if rate <= 0.0 {
            target
        } else if self.time_scale >= target {
            (self.time_scale - rate * real_dt).max(target)
        } else {
            (self.time_scale + rate * real_dt).min(target)
        };
    }
}

/// The breaker's effect on one physics step of a car (`SuspensionRacer::OnTaskSimulate`).
pub mod handling {
    use super::*;
    use glam::Vec3;

    /// The extra force (N, world space) pressing the car along its up axis: `ExtraGs * breaker * mass * 9.81`.
    pub fn downforce(breaker: f32, mass: f32, up: Vec3) -> Vec3 {
        up * (EXTRA_GS * breaker * mass * 9.81)
    }

    /// The front tyres' friction multiplier (`TuneWheelParams`: `breaker * |steer_input| * 0.75 + 1`, applied to both
    /// the traction and the lateral boost of the front wheels). The rears are unchanged.
    pub fn front_grip(breaker: f32, steer_input: f32) -> f32 {
        breaker * steer_input.abs().min(1.0) * GRIP_INCREASE + 1.0
    }

    /// The share of the aerodynamic drag kept (`drag_pct`).
    pub fn drag_scale(breaker: f32) -> f32 {
        1.0 - breaker * (1.0 - DRAG_KEPT)
    }

    /// The steering angle blended toward the breaker's wide lock: `Lerp(steer, input * 60 deg, breaker)`, in the
    /// caller's radians and sign (`sign` maps a +1 input to the caller's angle sign).
    pub fn steer_angle(angle: f32, input: f32, breaker: f32, sign: f32) -> f32 {
        let wide = input.clamp(-1.0, 1.0) * MAX_STEER_DEG.to_radians() * sign;
        angle + (wide - angle) * breaker
    }
}

/// The breaker's screen look: `IVisualTreatment`'s `PursuitBreaker` target (`VisualLookEffectTarget`, SRC
/// `World/VisualTreatment.cpp`) over the `visuallookeffect` collection `pursuitbreaker` (0x90D06C71, read from the
/// user's ATTRIBUTES.BIN). On the GameCube the blend only drives the radial blur (`UpdateHeat`: the blend times
/// `radialblur_scale`, clamped to 0..1; ELF: nothing else reads `PursuitBreakerBlend`).
pub mod look {
    /// `graph` (the y of the four spline control points, ATTRIBUTES.BIN): a near-linear rise.
    pub const GRAPH_Y: [f32; 4] = [0.0, 0.3947, 0.7632, 1.0];
    /// `length` (ATTRIBUTES.BIN): seconds of world time the blend takes to move.
    pub const LENGTH: f32 = 0.8;
    /// `radialblur_scale` (ATTRIBUTES.BIN).
    pub const RADIAL_BLUR_SCALE: f32 = 1.5;

    /// `GetValueFromSpline`: the cubic Bezier of the graph's y values at `t`.
    pub fn spline(t: f32) -> f32 {
        let [a, b, c, d] = GRAPH_Y;
        let u = 1.0 - t;
        u * u * u * a + 3.0 * t * u * u * b + 3.0 * t * t * u * c + t * t * t * d
    }

    /// `VisualLookEffectTarget`: the blend chases its target along the graph over `LENGTH` world seconds.
    #[derive(Debug, Clone, Copy, Default, PartialEq)]
    pub struct Look {
        target: f32,
        current: f32,
        /// World seconds since the target last changed; None once the move has finished (`StartWorldTime == 0`).
        elapsed: Option<f32>,
    }

    impl Look {
        /// `SetTarget`.
        pub fn set_target(&mut self, target: f32) {
            if self.target != target {
                self.target = target;
                self.elapsed = Some(0.0);
            }
        }

        /// `SetCurrent` (a cutscene snaps the look off).
        pub fn set_current(&mut self, value: f32) {
            *self = Look { target: value, current: value, elapsed: None };
        }

        /// `Update`, `dt` world seconds later: the blend (`PursuitBreakerBlend`).
        pub fn update(&mut self, dt: f32) -> f32 {
            if let Some(e) = self.elapsed.as_mut() {
                *e += dt;
                if *e > LENGTH {
                    self.elapsed = None;
                    self.current = self.target;
                } else {
                    let mut v = *e / LENGTH;
                    if self.current > self.target {
                        v = 1.0 - v;
                    }
                    self.current = spline(v);
                }
            }
            self.current
        }

        pub fn blend(&self) -> f32 {
            self.current
        }

        /// The radial blur the blend asks for (`UpdateHeat`).
        pub fn radial_blur(&self) -> f32 {
            if self.current > 0.0 { (self.current * RADIAL_BLUR_SCALE).clamp(0.0, 1.0) } else { 0.0 }
        }
    }
}

/// The breaker's sound (SRC: `SFXObj_MomentStrm::ReceivePursuitBreaker`, `SFX_Common::MsgPlayMiscSound`,
/// `SFXObj_PFEATrax::UpdatePursuitBreaker`, `cInterpLine`/`cPathLine` in `EAXSndUtil.cpp`).
pub mod sound {
    /// `Csis::SoundFX_Select(stream, param)` of the `aud_moment_strm` collection `purs_break_start_fx` (0x14D32C41,
    /// ATTRIBUTES.BIN): the moment stream the breaker starts (the `_music` variant is for MW's interactive music,
    /// which this runtime does not have). It is stopped when the breaker ends.
    pub const START_MOMENT: [u32; 2] = [1, 0x40000];
    /// `FX_UVES` ids: `MMiscSound(3)` plays `FX_UVES(2)` as the breaker starts, `MMiscSound(4)` plays `FX_UVES(1)` as
    /// it ends. In the GC bank `SOUND\IG_GLOBAL\FX_Misc_MB.abk` the UVES module's sample group is samples 2, 3, 4 (the
    /// bank's group table), so id n is sample 2 + n (1-based, as vgmstream counts subsongs).
    pub const UVES_START_SAMPLE: usize = 4;
    pub const UVES_END_SAMPLE: usize = 3;

    /// The filter cutoff (Hz) that means "no filter".
    pub const OPEN_HZ: f32 = 65535.0;

    /// `EQ_PWR_SQ` (`NFSMixShape` `SHAPE_UP_EQPWR_SQ` = 1 - cos^2 of the quarter wave) at `t` in 0..1.
    pub fn eq_pwr_sq(t: f32) -> f32 {
        let s = (t.clamp(0.0, 1.0) * std::f32::consts::FRAC_PI_2).sin();
        s * s
    }

    #[derive(Debug, Clone, Copy, PartialEq)]
    struct Stage {
        from: f32,
        to: f32,
    }

    /// `SFXObj_PFEATrax::m_FilterFade`: the low-pass sweep MW lays over its music. Entering: 65535 -> 630 Hz over
    /// 1 s, then (linked) up to 1800 Hz over 1 s. Leaving: from wherever it is back to 65535 Hz over 1 s.
    #[derive(Debug, Clone, Default, PartialEq)]
    pub struct FilterFade {
        stages: Vec<Stage>,
        stage: usize,
        elapsed: f32,
        value: Option<f32>,
        was_in: bool,
    }

    const STAGE_SECONDS: f32 = 1.0;

    impl FilterFade {
        /// One sound update of `dt` real seconds while the breaker owns the sound mode (`in_breaker`): the cutoff.
        pub fn update(&mut self, dt: f32, in_breaker: bool) -> f32 {
            if in_breaker && !self.was_in {
                if self.stages.is_empty() {
                    self.stages = vec![Stage { from: OPEN_HZ, to: 630.0 }, Stage { from: 630.0, to: 1800.0 }];
                    self.stage = 0;
                    self.elapsed = 0.0;
                    self.value = Some(OPEN_HZ);
                }
            } else if !in_breaker && self.was_in {
                let from = self.value.unwrap_or(1800.0);
                self.stages = vec![Stage { from, to: OPEN_HZ }];
                self.stage = 0;
                self.elapsed = 0.0;
                self.value = Some(from);
            }
            self.was_in = in_breaker;
            if self.stages.is_empty() {
                return OPEN_HZ;
            }
            self.elapsed += dt;
            while self.stage < self.stages.len() && self.elapsed > STAGE_SECONDS {
                self.value = Some(self.stages[self.stage].to);
                if self.stage + 1 < self.stages.len() {
                    self.elapsed -= STAGE_SECONDS;
                    self.stage += 1;
                } else {
                    self.stage = self.stages.len();
                }
            }
            if let Some(s) = self.stages.get(self.stage) {
                self.value = Some(s.from + (s.to - s.from) * eq_pwr_sq(self.elapsed / STAGE_SECONDS));
            } else if !in_breaker {
                // finished and out of the breaker: the fader is deleted
                self.stages.clear();
                self.value = None;
                return OPEN_HZ;
            }
            self.value.unwrap_or(OPEN_HZ)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FAST: CarStatus = CarStatus { speed_mph: 80.0, busy: false };

    #[test]
    fn needs_thirty_mph_and_charge_to_start() {
        let mut b = SpeedBreaker::default();
        assert!(!b.toggle(CarStatus { speed_mph: 29.0, busy: false }));
        assert!(b.toggle(FAST) && b.active());
        assert!(b.toggle(CarStatus { speed_mph: 10.0, busy: false }) && !b.active(), "turning off works at any speed");
        b.reset(false);
        assert!(!b.toggle(FAST) && !b.active(), "an empty bar cannot start");
    }

    #[test]
    fn full_bar_lasts_ten_real_seconds() {
        let mut b = SpeedBreaker::default();
        b.toggle(FAST);
        for _ in 0..599 {
            b.update_charge(0.25 / 60.0, 1.0 / 60.0, FAST);
        }
        assert!(b.active());
        b.update_charge(0.25 / 60.0, 2.0 / 60.0, FAST);
        assert!(!b.active() && b.charge == 0.0);
        assert_eq!(b.take_toggled(), Some(false));
    }

    #[test]
    fn recharges_over_100_mph_in_25_game_seconds() {
        let mut b = SpeedBreaker::default();
        b.reset(false);
        b.update_charge(10.0, 10.0, FAST);
        assert_eq!(b.charge, 0.0, "80 mph does not charge");
        b.update_charge(12.5, 12.5, CarStatus { speed_mph: 120.0, busy: false });
        assert!((b.charge - 0.5).abs() < 1e-6);
    }

    #[test]
    fn slowing_down_or_wrecking_ends_it() {
        let mut b = SpeedBreaker::default();
        b.toggle(FAST);
        b.update_charge(0.01, 0.01, CarStatus { speed_mph: 20.0, busy: false });
        assert!(!b.active());
        b.toggle(FAST);
        b.update_charge(0.01, 0.01, CarStatus { speed_mph: 90.0, busy: true });
        assert!(!b.active());
    }

    #[test]
    fn drifts_charge_only_past_30_degrees_and_35_mph() {
        let mut b = SpeedBreaker::default();
        b.reset(false);
        b.charge_drift(1.0, 50.0, 20f32.to_radians(), 1.0);
        b.charge_drift(1.0, 30.0, 40f32.to_radians(), 1.0);
        assert_eq!(b.charge, 0.0);
        b.charge_drift(1.0, 50.0, -40f32.to_radians(), 1.0);
        assert!((b.charge - 0.5).abs() < 1e-6);
    }

    #[test]
    fn clock_slows_in_three_eighths_of_a_second_and_recovers_in_one_and_a_half() {
        let mut b = SpeedBreaker::default();
        b.toggle(FAST);
        b.update_clock(0.2, 1.0);
        assert!((b.time_scale() - 0.6).abs() < 1e-6);
        b.update_clock(0.2, 1.0);
        assert_eq!(b.time_scale(), SLOW_SPEED);
        b.toggle(FAST);
        b.update_clock(1.0, 1.0);
        assert!((b.time_scale() - 0.75).abs() < 1e-6);
        b.update_clock(1.0, 1.0);
        assert_eq!(b.time_scale(), 1.0);
    }

    #[test]
    fn a_camera_slow_motion_wins_at_once() {
        let mut b = SpeedBreaker::default();
        b.toggle(FAST);
        b.update_clock(1.0, 1.0);
        b.update_clock(0.016, 0.1);
        assert_eq!(b.time_scale(), 0.1);
        b.update_clock(0.05, 1.0);
        assert!((b.time_scale() - 0.2).abs() < 1e-6, "the breaker takes the clock back at its own rate");
        b.update_clock(0.05, 1.0);
        assert_eq!(b.time_scale(), SLOW_SPEED);
    }

    #[test]
    fn look_rises_over_point_eight_world_seconds_and_blurs_at_one_and_a_half() {
        let mut l = look::Look::default();
        l.set_target(1.0);
        l.update(0.4);
        assert!((l.blend() - look::spline(0.5)).abs() < 1e-6);
        assert!((l.radial_blur() - (look::spline(0.5) * 1.5).min(1.0)).abs() < 1e-6);
        l.update(0.5);
        assert_eq!(l.blend(), 1.0);
        assert_eq!(l.radial_blur(), 1.0);
        l.set_target(0.0);
        l.update(0.2);
        assert!((l.blend() - look::spline(0.75)).abs() < 1e-6, "falling runs the graph backwards");
        l.update(1.0);
        assert_eq!(l.blend(), 0.0);
        assert_eq!(l.radial_blur(), 0.0);
    }

    #[test]
    fn filter_sweeps_down_to_630_then_up_to_1800_and_opens_on_exit() {
        let mut f = sound::FilterFade::default();
        assert_eq!(f.update(0.1, false), sound::OPEN_HZ);
        let mid = f.update(0.5, true);
        assert!((mid - (sound::OPEN_HZ + (630.0 - sound::OPEN_HZ) * 0.5)).abs() < 1.0, "{mid}");
        let low = f.update(0.5, true);
        assert!((low - 630.0).abs() < 1.0, "{low}");
        let up = f.update(1.0, true);
        assert!((up - 1800.0).abs() < 1.0, "{up}");
        assert!((f.update(5.0, true) - 1800.0).abs() < 1.0, "holds at 1800 while running");
        let opening = f.update(0.5, false);
        assert!(opening > 1800.0 && opening < sound::OPEN_HZ);
        assert_eq!(f.update(1.0, false), sound::OPEN_HZ);
        assert_eq!(f.update(0.1, false), sound::OPEN_HZ);
    }

    #[test]
    fn handling_terms() {
        use glam::Vec3;
        assert_eq!(handling::downforce(1.0, 1000.0, Vec3::Y), Vec3::new(0.0, -2.0 * 1000.0 * 9.81, 0.0));
        assert_eq!(handling::drag_scale(1.0), 0.25);
        assert_eq!(handling::front_grip(1.0, -1.0), 1.75);
        assert_eq!(handling::front_grip(1.0, 0.5), 1.375);
        assert_eq!(handling::front_grip(0.0, 1.0), 1.0, "no breaker, no extra grip");
        assert_eq!(handling::drag_scale(0.0), 1.0);
        let a = handling::steer_angle(0.1, 1.0, 1.0, -1.0);
        assert!((a + 60f32.to_radians()).abs() < 1e-6);
        assert_eq!(handling::steer_angle(0.1, 1.0, 0.0, -1.0), 0.1);
    }
}
