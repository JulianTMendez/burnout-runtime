//! Tyre punctures from police spike strips, on the faithful `Car`.
//!
//! Reference (Most Wanted decomp; `SRC` is `Speed/Indep/Src/`):
//! - `Physics/Behaviors/SpikeStrip.cpp:37-60` `SpikeStrip::OnCollide`: a wheel that is on the ground and
//!   has no tyre damage is swept as a box, x 0.15 m, y = z = wheel radius, moved by velocity * dT. Where
//!   that box meets the strip, `Puncture(i)` is called.
//! - `Physics/Behaviors/DamageRacer.cpp:54-66` `Puncture`: NONE -> PUNCTURED, with a blow-out timer of
//!   0.5 s for spiked tyres (`Tweak_SpikedTireBlowTime`, :12) or 180 s for run-flats (:13).
//! - `DamageRacer.cpp:92-104` `OnTaskSimulate`: when the timer runs out, PUNCTURED -> BLOWN.
//! - `Physics/Behaviors/SuspensionRacer.cpp:1666-1670`: a BLOWN tyre gets brake 1.0, e-brake 0 and its
//!   traction boost scaled by 0.3. In the decomp a PUNCTURED tyre changes nothing in the tyre model.
//!
//! The Burnout transcription hooks the existing per-wheel friction path (`Car::friction_pair`, which
//! calls `wheels::handle_wheel_pair_friction`) and the per-wheel brake (`Car::update_wheels`). Nothing
//! here is a new tyre model. The MW tyre model has no radius change, so none is made here. Items marked
//! DESIGN are approximations of our own.

use crate::car::Car;
use crate::{GripCurve, TyreParams};
use glam::Vec3;

/// Seconds from puncture to blow-out (`Tweak_SpikedTireBlowTime`, DamageRacer.cpp:12).
pub const PUNCTURE_TO_FLAT_SECS: f32 = 0.5;
/// Traction scale of a blown tyre (`SetTractionBoost` x0.3, SuspensionRacer.cpp:1669).
pub const FLAT_TRACTION_SCALE: f32 = 0.3;
/// Minimum brake factor (rolling drag) of a blown tyre. MW calls `SetBrake(1.0)` on a blown tyre
/// (SuspensionRacer.cpp:1667), which sets the tyre's brake coefficient in MW's tyre model. Applied as
/// this model's brake *pedal* factor (as first transcribed) it locks the wheel at full force and a
/// car with flat tyres cannot move at all; measured in the police playtest, the player stalled for
/// good after a spike strip. DESIGN: a flat tyre drags like a light, constant brake instead, so a
/// spiked car limps and pulls toward the flat side but can still be driven (as in Most Wanted).
pub const FLAT_TYRE_BRAKE: f32 = 0.15;
/// Half-length of the tyre contact box across the axle (SpikeStrip.cpp:55, `dim.x = 0.15`).
pub const TYRE_BOX_HALF_WIDTH: f32 = 0.15;
/// Strip half-width along the driving direction (DESIGN: 0.5 m strip).
pub const STRIP_HALF_WIDTH: f32 = 0.25;
/// Strip half-height above the road (DESIGN: 0.1 m strip).
pub const STRIP_HALF_HEIGHT: f32 = 0.05;

/// The damage state of one tyre.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum TyreDamage {
    /// No damage.
    Intact,
    /// Punctured `time` seconds ago. The tyre deflates (DESIGN: traction eases down over the window)
    /// until the blow-out at `PUNCTURE_TO_FLAT_SECS`.
    Punctured { time: f32 },
    /// Blown: the tyre is flat, braked, and on reduced traction.
    Flat,
}

/// Scale a tyre's friction by `s`: both friction coefficients, the cone cap and the grip-curve peaks
/// and fall levels. `s == 1.0` returns the tyre unchanged.
pub(crate) fn scaled_traction(tyre: &TyreParams, s: f32) -> TyreParams {
    if s == 1.0 {
        return *tyre;
    }
    let scale_curve = |g: GripCurve| GripCurve { peak: g.peak * s, fall: g.fall * s, ..g };
    TyreParams {
        static_mu: tyre.static_mu * s,
        dynamic_mu: tyre.dynamic_mu * s,
        adhesive_limit: tyre.adhesive_limit * s,
        long: scale_curve(tyre.long),
        lat: scale_curve(tyre.lat),
        ..*tyre
    }
}

impl Car {
    /// Puncture tyre `index` (FL, FR, RL, RR). Returns false when there is no such wheel or it is
    /// already punctured or blown (`DamageRacer::Puncture` only acts on NONE, DamageRacer.cpp:55).
    pub fn puncture_wheel(&mut self, index: usize) -> bool {
        match self.tyre_damage.get_mut(index) {
            Some(d) if *d == TyreDamage::Intact => {
                *d = TyreDamage::Punctured { time: 0.0 };
                true
            }
            _ => false,
        }
    }

    /// The damage state of tyre `index`. An index with no tyre reports `Intact`.
    pub fn tyre_damage(&self, index: usize) -> TyreDamage {
        self.tyre_damage.get(index).copied().unwrap_or(TyreDamage::Intact)
    }

    /// How many tyres are damaged, whether punctured or flat.
    pub fn punctured_count(&self) -> usize {
        self.tyre_damage.iter().filter(|d| **d != TyreDamage::Intact).count()
    }

    /// Restore all four tyres to intact (a reset or a repair).
    pub fn repair_tyres(&mut self) {
        self.tyre_damage = [TyreDamage::Intact; 4];
    }

    /// Advance the deflation of punctured tyres to a blow-out (DamageRacer.cpp:92-104).
    pub(crate) fn update_tyre_damage(&mut self, dt: f32) {
        for d in &mut self.tyre_damage {
            if let TyreDamage::Punctured { time } = *d {
                let t = time + dt;
                *d = if t >= PUNCTURE_TO_FLAT_SECS { TyreDamage::Flat } else { TyreDamage::Punctured { time: t } };
            }
        }
    }

    /// Traction scale of wheel `i` (1.0 intact, `FLAT_TRACTION_SCALE` when flat).
    pub(crate) fn tyre_traction_scale(&self, i: usize) -> f32 {
        match self.tyre_damage[i] {
            TyreDamage::Intact => 1.0,
            TyreDamage::Punctured { time } => 1.0 + (FLAT_TRACTION_SCALE - 1.0) * (time / PUNCTURE_TO_FLAT_SECS).clamp(0.0, 1.0),
            TyreDamage::Flat => FLAT_TRACTION_SCALE,
        }
    }

    /// The axle's tyre parameters for wheel `i`, scaled by its damage.
    pub(crate) fn wheel_tyre(&self, i: usize, axle: &TyreParams) -> TyreParams {
        scaled_traction(axle, self.tyre_traction_scale(i))
    }

    /// The brake factor for wheel `i`: a blown tyre is braked fully, others keep the axle's factor.
    pub(crate) fn tyre_brake(&self, i: usize, axle_factor: f32) -> f32 {
        if self.tyre_damage[i] == TyreDamage::Flat { axle_factor.max(FLAT_TYRE_BRAKE) } else { axle_factor }
    }
}

/// Wheel indices whose swept contact box crosses a spike strip lying on the road.
///
/// The strip is a box centred on `strip_centre`, `strip_length` long along the horizontal part of
/// `strip_along`, `STRIP_HALF_WIDTH` * 2 wide across it, and `STRIP_HALF_HEIGHT` * 2 tall. Each wheel
/// that is on the ground, attached and intact is a box of half-sizes (0.15, radius, radius) on the
/// body axes, swept along `car.body.lin * dt` (SpikeStrip.cpp:37-60). The test is a separating-axis
/// test on the swept box, which is exact for the swept shape (DESIGN for the strip size only).
pub fn spike_strip_hits(car: &Car, strip_centre: Vec3, strip_along: Vec3, strip_length: f32, dt: f32) -> Vec<usize> {
    let along = Vec3::new(strip_along.x, 0.0, strip_along.z).normalize_or_zero();
    if along == Vec3::ZERO || strip_length <= 0.0 {
        return Vec::new();
    }
    let across = Vec3::Y.cross(along).normalize_or_zero();
    let strip_axes = [along, Vec3::Y, across];
    let strip_half = [strip_length * 0.5, STRIP_HALF_HEIGHT, STRIP_HALF_WIDTH];
    let motion = car.body.lin * dt;
    let (bx, by, bz) = (car.body.x_axis(), car.body.y_axis(), car.body.z_axis());
    let mut hits = Vec::new();
    for i in 0..4 {
        let w = &car.susp.wheels[i];
        if !w.contact.on_ground || w.detached || car.tyre_damage[i] != TyreDamage::Intact {
            continue;
        }
        let centre = car.body.pos + car.body.rot * w.pos;
        let tyre_axes = [bx, by, bz];
        let tyre_half = [TYRE_BOX_HALF_WIDTH, w.radius, w.radius];
        if swept_boxes_meet(centre, &tyre_axes, &tyre_half, motion, strip_centre, &strip_axes, &strip_half) {
            hits.push(i);
        }
    }
    hits
}

/// Separating-axis test of box A swept along `motion` against box B. The candidate axes are the box
/// face normals, the cross products of the box edges, and the motion with each edge direction, which
/// covers the Minkowski sum of A and the motion segment.
fn swept_boxes_meet(ca: Vec3, aa: &[Vec3; 3], ha: &[f32; 3], motion: Vec3, cb: Vec3, ab: &[Vec3; 3], hb: &[f32; 3]) -> bool {
    let mut axes: Vec<Vec3> = Vec::with_capacity(22);
    axes.extend_from_slice(aa);
    axes.extend_from_slice(ab);
    for x in aa.iter().chain(ab.iter()) {
        for y in aa.iter().chain(ab.iter()) {
            axes.push(x.cross(*y));
        }
    }
    axes.push(motion);
    for x in aa {
        axes.push(motion.cross(*x));
    }
    for y in ab {
        axes.push(motion.cross(*y));
    }
    let radius = |axes3: &[Vec3; 3], half: &[f32; 3], l: Vec3| -> f32 { (0..3).map(|k| half[k] * axes3[k].dot(l).abs()).sum() };
    for l in axes {
        let n = l.normalize_or_zero();
        if n == Vec3::ZERO {
            continue;
        }
        let ma = motion.dot(n);
        let (a_lo, a_hi) = (ca.dot(n) - radius(aa, ha, n) + ma.min(0.0), ca.dot(n) + radius(aa, ha, n) + ma.max(0.0));
        let (b_lo, b_hi) = (cb.dot(n) - radius(ab, hb, n), cb.dot(n) + radius(ab, hb, n));
        if a_hi < b_lo || b_hi < a_lo {
            return false;
        }
    }
    true
}
