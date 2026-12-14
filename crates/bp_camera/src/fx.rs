//! What a camera asks of the post-fx, carried with its pose: the depth-of-field band an ICE take authors and the
//! motion-blur request an ICE shot makes, blended the way the camera interpolation controller blends them.
//!
//! Follows the original's director camera (`KeyAnimController::UpdateFocus`, `BehaviourIceAnim::Update`,
//! `Camera::RequestMotionBlur`, `MotionBlurData::Set` / `Interpolate`, the five `DepthOfField` floats of
//! `CameraInterpolationController`); these formulas come from the decompiled game, not from clean-room notes.
//! The renderer's base effects layer turns the two blocks into its depth-of-field and motion-blur effects: depth of
//! field is on while the blurriness is above zero, motion blur while the request is active, with the world amount
//! applied to the whole picture and the cars amount to the car's pixels.

use bp_ice::{el, Sample};

/// `KI_DEPTH_OF_FIELD_MAX_FALLOFF_DISTANCE`: the authored falloff (0..1) in metres either side of the focused band.
pub const DOF_MAX_FALLOFF_DISTANCE: f32 = 50.0;
/// `KI_DEPTH_OF_FIELD_MIN_FALLOFF_DISTANCE`: the least separation kept between neighbouring band edges.
pub const DOF_MIN_FALLOFF_DISTANCE: f32 = 0.001;

/// The camera's depth-of-field block: the focus band (metres from the eye) and how blurred what is outside it gets.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FocusBand {
    /// Near blur ends (sharp from here).
    pub focus_start: f32,
    /// Perfect focus starts.
    pub perfect_start: f32,
    /// Perfect focus ends.
    pub perfect_end: f32,
    /// Far blur starts (fully blurred from here).
    pub focus_end: f32,
    /// 0 switches the effect off.
    pub blurriness: f32,
}

impl Default for FocusBand {
    /// `DepthOfField::Construct`: the camera defaults (0.1, 0.2, 0.3, 0.4 m, blurriness 0).
    fn default() -> Self {
        Self { focus_start: 0.1, perfect_start: 0.2, perfect_end: 0.3, focus_end: 0.4, blurriness: 0.0 }
    }
}

impl FocusBand {
    pub fn active(&self) -> bool {
        self.blurriness > 0.0
    }

    /// The four distances in the order the renderer's depth-of-field takes them.
    pub fn planes(&self) -> [f32; 4] {
        [self.focus_start, self.perfect_start, self.perfect_end, self.focus_end]
    }

    /// Each of the five floats a plain lerp.
    pub fn lerp(a: &Self, b: &Self, t: f32) -> Self {
        let l = |x: f32, y: f32| x + (y - x) * t;
        Self {
            focus_start: l(a.focus_start, b.focus_start),
            perfect_start: l(a.perfect_start, b.perfect_start),
            perfect_end: l(a.perfect_end, b.perfect_end),
            focus_end: l(a.focus_end, b.focus_end),
            blurriness: l(a.blurriness, b.blurriness),
        }
    }
}

/// `KeyAnimController::UpdateFocus`: the band a take's raw-focus channels describe. Nothing unless the take overrides
/// the focus and asks for some blur; then the authored near and far focus distances with the falloff either side,
/// forced into a strictly increasing order.
pub fn focus_from_take(s: &Sample) -> FocusBand {
    let off = FocusBand { focus_start: 0.0, perfect_start: 0.0, perfect_end: 0.0, focus_end: 0.0, blurriness: 0.0 };
    let intensity = s.f(el::BLUR_INTENSITY);
    if s.i(el::RAWFOCUS_OVERRIDE) == 0 || intensity <= 0.0 {
        return off;
    }
    let falloff = s.f(el::BLUR_FALLOFF) * DOF_MAX_FALLOFF_DISTANCE;
    let (near, far) = (s.f(el::NEAR_FOCUS), s.f(el::FAR_FOCUS));
    let focus_start = (near - falloff).max(0.0);
    let perfect_start = (focus_start + DOF_MIN_FALLOFF_DISTANCE).max(near);
    let perfect_end = perfect_start.max(far);
    let focus_end = (perfect_end + DOF_MIN_FALLOFF_DISTANCE).max(far + falloff);
    FocusBand { focus_start, perfect_start, perfect_end, focus_end, blurriness: intensity.min(1.0) }
}

/// The camera's motion-blur block (`MotionBlurData`): whether it is requested, at which quality, and how strongly
/// the cars and the rest of the world are streaked.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MotionBlur {
    pub active: bool,
    pub expensive: bool,
    pub cars: f32,
    pub world: f32,
}

impl MotionBlur {
    /// `Camera::RequestMotionBlur` followed by the clamp of `MotionBlurData::Set`: active, expensive quality.
    pub fn request(cars: f32, world: f32) -> Self {
        Self { active: true, expensive: true, cars: cars.clamp(0.0, 1.0), world: world.clamp(0.0, 1.0) }
    }

    /// `MotionBlurData::Interpolate`: nothing between two inactive blocks; a block that appears or disappears is
    /// scaled in or out; two active ones lerp (taking the target's quality).
    pub fn interpolate(a: &Self, b: &Self, t: f32) -> Self {
        let l = |x: f32, y: f32| x + (y - x) * t;
        match (a.active, b.active) {
            (false, false) => *a,
            (false, true) => Self { cars: b.cars * t, world: b.world * t, ..*b },
            (true, false) => Self { cars: l(a.cars, 0.0), world: l(a.world, 0.0), ..*a },
            (true, true) => Self { cars: l(a.cars, b.cars), world: l(a.world, b.world), expensive: b.expensive, ..*a },
        }
    }
}

/// The ICE spaces (`eICESpace`) a take can be anchored in.
mod space {
    pub const CAR: i32 = 0;
    pub const HYBRID: i32 = 2;
    pub const CAR2: i32 = 4;
    pub const TAKEDOWN: i32 = 6;
    pub const REVERSE_TAKEDOWN: i32 = 8;
    pub const GAMEPLAY: i32 = 9;
    pub const HEADING: i32 = 10;
    pub const HEADING2: i32 = 12;
    pub const LOOSE_HEADING: i32 = 13;
}

/// The spaces that follow the player's car, and those that follow the second (look-at) car.
fn anchored_to_a_car(space: i32) -> bool {
    matches!(
        space,
        space::CAR | space::HEADING | space::LOOSE_HEADING | space::HYBRID | space::TAKEDOWN | space::GAMEPLAY | space::CAR2 | space::REVERSE_TAKEDOWN | space::HEADING2
    )
}

/// `BehaviourIceAnim::Update`: a take anchored to a car (by its eye or its look target) gets no extra blur on the cars
/// and full blur on the world; a free or world take gets both.
pub fn motion_blur_for_take(eye_space: i32, look_space: i32) -> MotionBlur {
    if anchored_to_a_car(eye_space) || anchored_to_a_car(look_space) {
        MotionBlur::request(0.0, 1.0)
    } else {
        MotionBlur::request(1.0, 1.0)
    }
}

/// Everything a camera asks of the post-fx.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CameraFx {
    pub dof: FocusBand,
    pub blur: MotionBlur,
    /// The take's authored post-fx hook id (`POSTFX_HOOK`, 0 for none): the GUI layer starts that screen effect.
    pub hook: u32,
}

impl CameraFx {
    /// What an ICE take at sample `s` asks for.
    pub fn from_take(s: &Sample) -> Self {
        Self { dof: focus_from_take(s), blur: motion_blur_for_take(s.i(el::SPACE_EYE), s.i(el::SPACE_LOOK)), hook: s.i(el::POSTFX_HOOK) as u32 }
    }

    /// `CameraEffects::Interpolate` and the depth-of-field lerp of the camera interpolation controller.
    pub fn lerp(a: &Self, b: &Self, t: f32) -> Self {
        Self { dof: FocusBand::lerp(&a.dof, &b.dof, t), blur: MotionBlur::interpolate(&a.blur, &b.blur, t), hook: if t < 0.5 { a.hook } else { b.hook } }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(f: impl Fn(usize) -> f32) -> Sample {
        let mut s = Sample::default();
        for e in [el::BLUR_INTENSITY, el::BLUR_FALLOFF, el::NEAR_FOCUS, el::FAR_FOCUS, el::RAWFOCUS_OVERRIDE, el::SPACE_EYE, el::SPACE_LOOK] {
            s.set(e, f(e));
        }
        s
    }

    #[test]
    fn a_take_without_a_focus_override_has_no_depth_of_field() {
        let s = sample(|e| if e == el::BLUR_INTENSITY { 0.5 } else { 0.0 });
        assert!(!focus_from_take(&s).active());
        let s = sample(|e| if e == el::RAWFOCUS_OVERRIDE { 1.0 } else { 0.0 });
        assert!(!focus_from_take(&s).active());
    }

    #[test]
    fn the_authored_focus_becomes_an_ordered_band() {
        // focused from 10 m to 30 m, falloff 20 % (10 m either side), blur 0.4
        let s = sample(|e| match e {
            el::RAWFOCUS_OVERRIDE => 1.0,
            el::BLUR_INTENSITY => 0.4,
            el::BLUR_FALLOFF => 0.2,
            el::NEAR_FOCUS => 10.0,
            el::FAR_FOCUS => 30.0,
            _ => 0.0,
        });
        let b = focus_from_take(&s);
        assert_eq!(b.planes(), [0.0, 10.0, 30.0, 40.0]);
        assert!((b.blurriness - 0.4).abs() < 1e-6);
        // a band authored backwards is forced into order, keeping the minimum separation
        let s = sample(|e| match e {
            el::RAWFOCUS_OVERRIDE => 1.0,
            el::BLUR_INTENSITY => 3.0,
            el::NEAR_FOCUS => 30.0,
            el::FAR_FOCUS => 10.0,
            _ => 0.0,
        });
        let b = focus_from_take(&s);
        assert_eq!(b.blurriness, 1.0);
        assert!(b.focus_start <= b.perfect_start && b.perfect_start <= b.perfect_end && b.perfect_end < b.focus_end, "{b:?}");
    }

    #[test]
    fn takes_anchored_to_a_car_blur_only_the_world() {
        assert_eq!(motion_blur_for_take(space::CAR, 1), MotionBlur::request(0.0, 1.0));
        assert_eq!(motion_blur_for_take(1, space::CAR2), MotionBlur::request(0.0, 1.0));
        assert_eq!(motion_blur_for_take(1, 1), MotionBlur::request(1.0, 1.0));
    }

    #[test]
    fn motion_blur_fades_in_and_out_with_the_blend() {
        let on = MotionBlur::request(0.0, 1.0);
        let off = MotionBlur::default();
        assert_eq!(MotionBlur::interpolate(&off, &off, 0.5), off);
        assert_eq!(MotionBlur::interpolate(&off, &on, 0.25).world, 0.25);
        assert_eq!(MotionBlur::interpolate(&on, &off, 0.25).world, 0.75);
        assert!(MotionBlur::interpolate(&on, &off, 1.0).active, "stays requested while it fades");
        let both = MotionBlur::interpolate(&MotionBlur::request(1.0, 0.5), &MotionBlur::request(0.0, 1.0), 0.5);
        assert_eq!((both.cars, both.world), (0.5, 0.75));
    }

    #[test]
    fn the_depth_of_field_lerp_runs_to_the_camera_default() {
        let a = FocusBand { focus_start: 0.0, perfect_start: 10.0, perfect_end: 30.0, focus_end: 40.0, blurriness: 1.0 };
        let b = FocusBand::lerp(&a, &FocusBand::default(), 1.0);
        let d = FocusBand::default();
        assert!(b.planes().iter().zip(d.planes()).all(|(x, y)| (x - y).abs() < 1e-5) && b.blurriness.abs() < 1e-6, "{b:?}");
        assert!(FocusBand::lerp(&a, &FocusBand::default(), 0.5).active());
    }
}
