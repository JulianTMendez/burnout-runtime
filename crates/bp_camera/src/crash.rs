//! The crash replay camera: after a hard hit the game plays an authored ICE camera take
//! ("HardStopF(L)", "Crash_SpringTop", ...) chosen from the crash's direction and energy, anchored
//! to the car and to the frozen *impact space*, slows the simulation to a crawl as the take asks,
//! and eases back to the chase camera when the car stops crashing.
//!
//! Follows the behaviour of the original's crash arbitrator state, hard-stop moment, shot
//! selector, key-animation controller, inertia and shake stages. Confidence: STRONG for take
//! evaluation, shot selection and the slow-motion/blend/lag/shake data (all read from the retail
//! `CAMERAS.BUNDLE`); LIKELY where marked (shot validity test, crash-window length handling).

use crate::fx::CameraFx;
use crate::gyro::{TumbleInput, TumbleSubType, Tumbling};
use crate::impact_slomo::{GroundTest, ImpactSlomoController, SlomoFrame};
use crate::{mult, orthonormalize, slerp_frame, sine_lerp, CameraPose, Frame, DEG_TO_RAD, RAD_TO_DEG};
use bp_ice::{el, CameraData, Sample, ShotRef};
use glam::{Mat3, Quat, Vec3};
use std::sync::Arc;

/// Crash event bits (the shot's "suitable for" mask uses the same bits).
pub mod ev {
    pub const HARD_STOP: u32 = 1;
    pub const LEFT_IMPACT: u32 = 2;
    pub const RIGHT_IMPACT: u32 = 4;
    pub const WORLD_IMPACT: u32 = 8;
    pub const CAR_IMPACT: u32 = 16;
    pub const CRASH_START: u32 = 32;
    pub const FRONT_IMPACT: u32 = 64;
    pub const REAR_IMPACT: u32 = 128;
}

/// Shot property bits.
pub mod prop {
    pub const LEFT_OF_ACTION_LINE: u32 = 1;
    pub const RIGHT_OF_ACTION_LINE: u32 = 2;
    pub const TOP_DOWN: u32 = 4;
}

/// How much energy the crash had, from the speed against the car's top speed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CrashType {
    Low,
    Normal,
    High,
}

pub fn classify_crash(speed_mph: f32, max_speed_mph: f32) -> CrashType {
    if speed_mph < max_speed_mph - 50.0 {
        CrashType::Low
    } else if speed_mph < max_speed_mph - 20.0 {
        CrashType::Normal
    } else {
        CrashType::High
    }
}

/// What the physics reported at the moment the crash began.
#[derive(Debug, Clone, Copy)]
pub struct HitInfo {
    /// Direction from the car towards what it hit.
    pub normal_out: Vec3,
    pub speed_mph: f32,
    pub vs_wall: bool,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct Analysis {
    pub flags: u32,
    pub suggest_left_of_line: bool,
}

/// Work out which side of the car took the hit and which side of the line of action the camera
/// should favour. `car` is the car's graphics transform, `half` its body half extents.
pub fn analyse(hit: &HitInfo, car: &Frame, half: Vec3) -> Analysis {
    let mut flags = ev::CRASH_START;
    flags |= if hit.vs_wall { ev::WORLD_IMPACT | ev::HARD_STOP } else { ev::CAR_IMPACT | ev::HARD_STOP };
    let n = hit.normal_out;
    if n.abs().max_element() <= 1.192_092_9e-7 {
        return Analysis::default();
    }
    let no_y = n - car.y() * n.dot(car.y());
    let scaled = no_y / half.max(Vec3::splat(1e-3));
    let adj = scaled.normalize_or_zero();
    let (x_angle, z_angle) = (adj.dot(car.x()), adj.dot(car.z()));
    let cos_overlap = 1.178_097_2f32.cos();
    let mut left_of_line = Vec3::ZERO;
    if x_angle > cos_overlap {
        flags |= ev::LEFT_IMPACT;
        left_of_line += Vec3::Z;
    }
    if x_angle < -cos_overlap {
        flags |= ev::RIGHT_IMPACT;
        left_of_line -= Vec3::Z;
    }
    if z_angle > cos_overlap {
        flags |= ev::FRONT_IMPACT;
        left_of_line -= Vec3::X;
    }
    if z_angle < -cos_overlap {
        flags |= ev::REAR_IMPACT;
        left_of_line += Vec3::X;
    }
    // (the original dots a car-space vector with a world-space normal; reproduced as it is)
    Analysis { flags, suggest_left_of_line: !(left_of_line.dot(adj) > 0.0) }
}

// ------------------------------------------------------------------------------ shot selection

const SHOT_LIST_SIZE: usize = 50;

/// Remembers when each shot was last used so the least recently used suitable shot wins.
#[derive(Debug, Clone)]
pub struct ShotSelector {
    time_id: i32,
    last_used: [[i32; SHOT_LIST_SIZE]; 3],
}

impl Default for ShotSelector {
    fn default() -> Self {
        ShotSelector { time_id: 0, last_used: [[0; SHOT_LIST_SIZE]; 3] }
    }
}

/// The three crash shot groups by energy.
pub fn crash_group_name(t: CrashType) -> &'static str {
    match t {
        CrashType::Low => "542963",
        CrashType::Normal => "543590",
        CrashType::High => "494628",
    }
}

fn group_index(t: CrashType) -> usize {
    match t {
        CrashType::Low => 0,
        CrashType::Normal => 1,
        CrashType::High => 2,
    }
}

fn bits(x: u32) -> i32 {
    x.count_ones() as i32
}

impl ShotSelector {
    pub fn tick(&mut self) {
        self.time_id += 1;
    }

    pub fn mark_used(&mut self, group: CrashType, index: usize) {
        if index < SHOT_LIST_SIZE {
            self.last_used[group_index(group)][index] = self.time_id;
        }
    }

    /// The best shot of `group` for the crash events, honouring property preferences / exclusions.
    pub fn crash_shot(&self, data: &CameraData, event_flags: u32, group: CrashType, preferred: u32, excluded: u32, required: u32) -> Option<(usize, ShotRef)> {
        let shots = data.group(crash_group_name(group));
        let mut least_recent = self.time_id;
        let mut best_prop = -1;
        let mut best_event = -1;
        let mut best: Option<(usize, ShotRef)> = None;
        for (i, shot) in shots.iter().enumerate() {
            if shot.class != bp_ice::CLASS_ICEANIM {
                continue;
            }
            let Some(layout) = data.layout_of(shot.key, 16) else { continue };
            let word = |k: usize| u32::from_le_bytes(layout[k * 4..k * 4 + 4].try_into().unwrap());
            let (suitable, props) = (word(0), word(1));
            if props & excluded != 0 || props & required != required {
                continue;
            }
            let prop_suit = bits(props & preferred);
            let event_suit = bits(suitable & event_flags);
            let last = self.last_used[group_index(group)].get(i).copied().unwrap_or(0);
            let less_recent = last < least_recent;
            let best_event_match = event_suit > best_event;
            let good_event = event_suit >= best_event;
            let best_prop_match = prop_suit > best_prop;
            let good_prop = prop_suit >= best_prop;
            if best_event_match || (good_event && best_prop_match) || (good_event && good_prop && less_recent) {
                best = Some((i, *shot));
                best_prop = prop_suit;
                best_event = event_suit;
                least_recent = last;
            }
        }
        best
    }
}

// ------------------------------------------------------------------------------ spaces

/// The coordinate spaces an ICE take is authored in.
#[derive(Debug, Clone)]
pub struct Spaces {
    pub car: Frame,
    pub car2: Frame,
    pub impact: Frame,
    pub heading: Frame,
    pub gameplay: Frame,
}

/// Look-at basis as the original builds it: z towards the target, x = up x z.
pub fn create_look_at(eye: Vec3, target: Vec3) -> Frame {
    let dir = target - eye;
    let z = if dir.length_squared() > 1e-12 { dir.normalize() } else { Vec3::Z };
    let mut x = Vec3::Y.cross(z);
    x = if x.length_squared() < 1e-12 { Vec3::X } else { x.normalize() };
    let y = z.cross(x);
    Frame::new(x, y, z, eye)
}

impl Spaces {
    pub fn to_world(&self, p: Vec3, space: i32) -> Vec3 {
        let m = match space {
            0 | 11 => self.car,
            1 | 3 => Frame::IDENTITY,
            2 => Frame { r: Mat3::IDENTITY, t: self.car.t },
            4 => self.car2,
            6 => create_look_at(self.car.t, self.car2.t),
            7 => self.impact,
            8 => create_look_at(self.car2.t, self.car.t),
            9 => self.gameplay,
            10 | 13 => self.heading,
            12 => self.heading,
            _ => Frame::IDENTITY,
        };
        m.r * p + m.t
    }
}

/// Eye / look / lens of a sampled take as a camera pose in the world.
pub fn pose_from_sample(s: &Sample, spaces: &Spaces) -> CameraPose {
    let eye = Vec3::new(s.f(el::EYE_X), s.f(el::EYE_Y), s.f(el::EYE_Z));
    let look = Vec3::new(s.f(el::LOOK_X), s.f(el::LOOK_Y), s.f(el::LOOK_Z));
    let eye_w = spaces.to_world(eye, s.i(el::SPACE_EYE));
    let look_w = spaces.to_world(look, s.i(el::SPACE_LOOK));
    let la = create_look_at(eye_w, look_w);
    let dutch = s.f(el::DUTCH) * std::f32::consts::TAU;
    let (sn, cs) = dutch.sin_cos();
    let x = la.x() * cs + la.y() * sn;
    let y = la.y() * cs - la.x() * sn;
    // the take's "lens length" is turned into the angle the game's camera takes as its field of view
    let fov = (15.96f32).atan2(s.f(el::LENS_LENGTH)) * RAD_TO_DEG;
    CameraPose { frame: Frame::new(x, y, la.z(), eye_w), fov_deg: fov }
}

// ------------------------------------------------------------------------------ shake

/// The authored camera shake: a 30 Hz rotation + translation take applied about the camera.
#[derive(Debug, Clone)]
pub struct ShakePlayer {
    running: f32,
    active: u8,
}

impl ShakePlayer {
    pub fn new() -> Self {
        ShakePlayer { running: 0.0, active: 0 }
    }

    /// Apply the shake `kind` (1-based index into the shake group) to `cam`.
    pub fn apply(&mut self, data: &CameraData, cam: &mut Frame, kind: u8, amplitude: f32, frequency: f32, dt: f32, cut: bool) {
        if amplitude == 0.0 || kind == 0 {
            return;
        }
        let Some(take) = bp_ice::shake_take(data, kind) else { return };
        if cut {
            self.running = 0.0;
        } else {
            self.running += dt;
        }
        self.active = kind;
        let n = take.num_keys(11);
        let frame = (frequency * self.running * bp_ice::ICE_FPS) as i64;
        let key = if n == 0 { 0 } else { frame.rem_euclid(n as i64) as usize };
        let q = Vec3::new(take.float(el::SHAKE_QUAT_X, key), take.float(el::SHAKE_QUAT_Y, key), take.float(el::SHAKE_QUAT_Z, key)) * amplitude;
        let rem = 1.0 - q.length();
        let w = if rem > 0.0 { rem.sqrt() } else { 0.0 };
        let rot = Mat3::from_quat(Quat::from_xyzw(q.x, q.y, q.z, w).normalize());
        let pos = Vec3::new(take.float(el::SHAKE_POS_X, key), take.float(el::SHAKE_POS_Y, key), take.float(el::SHAKE_POS_Z, key)) * amplitude;
        *cam = mult(&Frame { r: rot, t: pos }, cam);
    }
}

impl Default for ShakePlayer {
    fn default() -> Self {
        Self::new()
    }
}

// ------------------------------------------------------------------------------ the director

#[derive(Debug, Clone, Copy, PartialEq)]
enum State {
    Idle,
    /// A crash is going on; a shot may be playing.
    Active,
    /// The crash is over: the chase camera for half a second, then a blend.
    AfterCrash(f32),
    /// A low-energy hard stop after the crash ended: its take keeps the picture until the take ends
    /// (`ArbStateCrashing` E_STATE_AFTERCRASH_SLOW, "hold the moment's camera a moment longer").
    AfterSlow,
    Returning(f32),
}

struct Playing {
    guid: i32,
    group: CrashType,
    index: usize,
    timer: f32,
    length: f32,
    ultra_slomo: Option<f32>,
    inertia_frame: u32,
    prev_actual: Frame,
    shake: ShakePlayer,
}

/// Everything the crash director reads each frame.
pub struct CrashInput<'a> {
    /// Real time step (the game clock, not slowed by slow motion).
    pub dt_game: f32,
    /// Simulated time step (slowed), used for the crash window.
    pub dt_sim: f32,
    pub crashing: bool,
    /// Set on the first frame of a crash.
    pub hit: Option<HitInfo>,
    pub car: Frame,
    /// The car's linear velocity (m/s).
    pub car_velocity: Vec3,
    pub car_up_ground_normal: Option<Vec3>,
    /// The car's above-ground test this frame (`RaceCarState::mAboveGroundTestResult`): the impact slow motion's
    /// airborne test (`ImpactSlomoController::Update`, BehaviourBystanderCamImpactControllers.cpp:109).
    pub ground_test: GroundTest,
    /// The event mode owns the sim clock (`meEventType` 0 or 3, or `mbImpactTimeActive`): the impact slow motion stays off
    /// (BrnArbStateCrashing.cpp:400-404).
    pub event_owns_timing: bool,
    /// The other car of a car-vs-car crash (the take's car 2); None against the world.
    pub other_car: Option<Frame>,
    /// The car that took the player down (its frame) while the player is the victim of a takedown; the "taken down"
    /// ICE camera (`mTakenDownCam`, group "575796") films the player from it.
    pub killer: Option<Frame>,
    pub max_speed_mph: f32,
    pub half_extents: Vec3,
    pub gameplay: CameraPose,
    /// Nearest hit between two world points: (point, normal).
    pub ray: &'a dyn Fn(Vec3, Vec3) -> Option<(Vec3, Vec3)>,
    pub random: f32,
}

#[derive(Debug, Clone, Copy)]
pub struct CrashOutput {
    pub pose: CameraPose,
    /// Requested simulation speed (1 = real time).
    pub sim_time_scale: f32,
    /// What the camera asks of the post-fx: the take's depth of field and motion blur, blended away as the chase
    /// camera takes over again.
    pub fx: CameraFx,
}

/// `DirectorResourceManager::GetTakendown()`.
pub const TAKENDOWN_GROUP: &str = "575796";
/// `KF_CRASH_TIME_WINDOW` (BrnMainDirector.cpp:174): GameState::mfCrashTimeRemaining, counted down by the sim
/// step while crashing. At 1 s or less the director stops cutting (BrnArbStateCrashing.cpp:977); it does not end the
/// crash, which lasts while the car is crashing (BrnMainDirector.cpp:2906 mbCrashActive).
const CRASH_TIME_WINDOW: f32 = 6.0;
const KF_NO_CUT_CRASH_TIME_REMAINING: f32 = 1.0;
const AFTERCRASH_TIME: f32 = 0.5;
const RETURN_TIME: f32 = 1.0;
const MIN_SIM_TIME_SCALE: f32 = 0.005;
/// `KF_MAX_DOT_PRODUCT_FOR_HARD_STOP`: cos(55 degrees), the least the car's up axis may point up for the hard-stop moment.
const HARD_STOP_MIN_UP: f32 = 0.573_576_45;
const CRASHES_BEFORE_ULTRA_SLOMO: u32 = 3;

pub struct CrashDirector {
    data: Arc<CameraData>,
    selector: ShotSelector,
    state: State,
    impact: Frame,
    crash_time: f32,
    analysis: Analysis,
    crash_type: CrashType,
    playing: Option<Playing>,
    high_energy_world_crashes: u32,
    rng: crate::Rng,
    last_pose: Option<CameraPose>,
    last_fx: CameraFx,
    /// The tumbling moments the crash state registers: lead (running) and trucking side (inhibited until the first
    /// cannot be switched to), and which one runs.
    tumble: [Tumbling; 2],
    tumble_active: usize,
    /// The bystander moment (weight 0.1 like the tumbling ones): it films every third crash once the hard-stop shot is over.
    bystander: Option<crate::bystander::BystanderCam>,
    taken_down_cam: Option<crate::shot_player::ShotPlayer>,
    crash_count: u32,
    was_crashing: bool,
    impact_seeded: bool,
    /// The impact slow motion (`ArbStateCrashing::mImpactSlomoController`), fed every frame by `update`.
    slomo: ImpactSlomoController,
    /// The crash's selected moment is the hard stop: a hard-stop shot was allocated when the crash began.
    hard_stop_selected: bool,
    /// The sim time scale the impact slow motion wrote this frame, or None if it left the scale alone.
    slomo_scale: Option<f32>,
    pub enabled: bool,
    /// What the last shot selection did (for logs and tests).
    pub debug: String,
}

impl CrashDirector {
    pub fn new(data: Arc<CameraData>) -> Self {
        CrashDirector {
            data,
            selector: ShotSelector::default(),
            state: State::Idle,
            impact: Frame::IDENTITY,
            crash_time: CRASH_TIME_WINDOW,
            analysis: Analysis::default(),
            crash_type: CrashType::Normal,
            playing: None,
            high_energy_world_crashes: 0,
            rng: crate::Rng::new(0x0123_4567_89AB),
            last_pose: None,
            last_fx: CameraFx::default(),
            tumble: [Tumbling::new(TumbleSubType::Lead, 0x7E57), Tumbling::new(TumbleSubType::TruckingSide, 0xBEEF)],
            tumble_active: 0,
            bystander: None,
            taken_down_cam: None,
            crash_count: 0,
            was_crashing: false,
            impact_seeded: false,
            slomo: ImpactSlomoController::new(),
            hard_stop_selected: false,
            slomo_scale: None,
            enabled: true,
            debug: String::new(),
        }
    }

    /// Return the director immediately to idle (used after time rewind restores a pre-crash state).
    pub fn reset(&mut self) {
        let enabled = self.enabled;
        let data = self.data.clone();
        *self = Self::new(data);
        self.enabled = enabled;
    }

    /// The frozen frame the take's "impact space" refers to: the car's heading on the ground,
    /// followed until the crash begins.
    fn update_impact_space(&mut self, car: &Frame, ground_normal: Option<Vec3>, crashing: bool) {
        if crashing && self.impact_seeded {
            return;
        }
        self.impact_seeded = true;
        match ground_normal {
            Some(n) if n.length_squared() > 0.5 => {
                let y = n;
                let z = car.z();
                let x = y.cross(z).normalize_or_zero();
                let z = x.cross(y);
                self.impact = if x == Vec3::ZERO { *car } else { Frame::new(x, y, z, car.t) };
            }
            _ => self.impact.t = car.t,
        }
    }

    fn spaces(&self, inp: &CrashInput) -> Spaces {
        let fwd = inp.car.z();
        let flat = Vec3::new(inp.car.t.x + fwd.x, inp.car.t.y, inp.car.t.z + fwd.z);
        Spaces { car: inp.car, car2: inp.other_car.unwrap_or(inp.car), impact: self.impact, heading: create_look_at(inp.car.t, flat), gameplay: inp.gameplay.frame }
    }

    /// Does the shot's first frame see the car? (The original fails shots whose camera is inside
    /// geometry or has no view of the player; LIKELY the same test.)
    fn shot_is_valid(&self, take: &bp_ice::Take, inp: &CrashInput, spaces: &Spaces) -> bool {
        let s = self.data.takes.sample(take, 0.0);
        let pose = pose_from_sample(&s, spaces);
        let target = inp.car.t + inp.car.y() * 0.6;
        match (inp.ray)(pose.frame.t, target) {
            None => true,
            Some((p, n)) => {
                let _ = (p, n);
                false
            }
        }
    }

    /// For diagnostics: where the line from a shot's first camera position to the car is blocked.
    pub fn debug_block(&self, take: &bp_ice::Take, inp: &CrashInput) -> String {
        let spaces = self.spaces(inp);
        let s = self.data.takes.sample(take, 0.0);
        let pose = pose_from_sample(&s, &spaces);
        let target = inp.car.t + inp.car.y() * 0.6;
        format!("eye {:.1?} target {:.1?} hit {:?}", pose.frame.t, target, (inp.ray)(pose.frame.t, target))
    }

    fn begin_crash(&mut self, hit: HitInfo, inp: &CrashInput) {
        self.analysis = analyse(&hit, &inp.car, inp.half_extents);
        self.crash_type = classify_crash(hit.speed_mph, inp.max_speed_mph);
        self.crash_time = CRASH_TIME_WINDOW;
        self.state = State::Active;
        self.crash_count += 1;
        self.bystander = (self.crash_count % 3 == 0).then(|| {
            let params = if hit.vs_wall { crate::bystander::BystanderParams::far() } else { crate::bystander::BystanderParams::close() };
            crate::bystander::BystanderCam::new(params, 0xB157_A4D0 + self.crash_count as u64)
        });
        // the hard-stop moment only takes a crash that starts with the car upright (within 55 degrees of level); a car
        // already tipped over is left to the tumbling moments
        // ArbStateCrashing PREPARING arm: both impact controllers start clean (BrnArbStateCrashing.cpp:787)
        self.slomo.construct();
        self.hard_stop_selected = false;
        self.playing = None;
        if inp.car.y().y > HARD_STOP_MIN_UP {
            self.start_shot(inp);
            // every third high-energy world hard stop rolls the ultra slow-motion scale. The counter only moves on
            // allocated hard stops (BrnMomentHardStop.cpp:336-352, SEARCHING); the console's event-mode word (-1) is
            // not in CrashInput, so that test is not made here (UNCERTAIN).
            if self.crash_type == CrashType::High && self.analysis.flags & ev::WORLD_IMPACT != 0 {
                if self.high_energy_world_crashes % CRASHES_BEFORE_ULTRA_SLOMO == 0 {
                    let scale = self.rng.float(0.005, 0.01);
                    if let Some(p) = self.playing.as_mut() {
                        p.ultra_slomo = Some(scale);
                    }
                }
                self.high_energy_world_crashes += 1;
            }
        }
    }

    fn start_shot(&mut self, inp: &CrashInput) {
        let spaces = self.spaces(inp);
        let (preferred_a, required_a) = (if self.analysis.suggest_left_of_line { prop::LEFT_OF_ACTION_LINE } else { prop::RIGHT_OF_ACTION_LINE }, 0);
        let a = self.selector.crash_shot(&self.data, self.analysis.flags, self.crash_type, preferred_a, 0, required_a);
        let b = self.selector.crash_shot(&self.data, self.analysis.flags, self.crash_type, 0, 0, prop::TOP_DOWN);
        self.playing = None;
        self.debug = format!("flags {:#x} type {:?} left {} a {:?} b {:?}", self.analysis.flags, self.crash_type, self.analysis.suggest_left_of_line, a.map(|x| x.0), b.map(|x| x.0));
        // BrnMomentHardStop FOUND_PREPARING: A is taken when it can switch to, else B. When both have
        // failed the moment releases (no third shot is tried); the tumbling moments then fill the crash.
        let candidates: Vec<(usize, ShotRef)> = [a, b].into_iter().flatten().collect();
        for (idx, shot) in candidates {
            let Some(take) = self.data.take_of(shot) else { continue };
            if !self.shot_is_valid(take, inp, &spaces) {
                let why = self.debug_block(take, inp);
                self.debug += &format!(" | shot {idx} ({}) blocked: {why}", take.name);
                continue;
            }
            self.debug += &format!(" | playing {idx} ({})", take.name);
            self.hard_stop_selected = true;
            self.playing = Some(Playing {
                guid: take.guid,
                group: self.crash_type,
                index: idx,
                timer: 0.0,
                length: take.length.max(0.01),
                ultra_slomo: None,
                inertia_frame: 0,
                prev_actual: Frame::IDENTITY,
                shake: ShakePlayer::new(),
            });
            break;
        }
    }

    /// Advance one rendered frame. Returns the crash camera, or None while the chase camera is
    /// in charge.
    pub fn update(&mut self, inp: &CrashInput) -> Option<CrashOutput> {
        self.selector.tick();
        self.update_impact_space(&inp.car, inp.car_up_ground_normal, inp.crashing);
        let rising = inp.crashing && !self.was_crashing;
        self.was_crashing = inp.crashing;
        if !self.enabled {
            self.state = State::Idle;
            self.playing = None;
            self.slomo_scale = None;
            return None;
        }
        if rising && self.state == State::Idle {
            if let Some(hit) = inp.hit {
                self.begin_crash(hit, inp);
            }
        }
        // the crash lasts while the car is crashing (BrnMainDirector.cpp:2906 mbCrashActive); the 6 s window only
        // stops the director cutting (see CRASH_TIME_WINDOW)
        if self.state == State::Active && !inp.crashing {
            self.end_crash();
        }
        // ArbStateCrashing::ApplySlomoAndShake (BrnArbStateCrashing.cpp:379-416), run from the ACTIVE arm (:797, :1008).
        // The velocity journal is fed every frame (VehicleTracker::Update, BrnDirectorVehicleTracker.cpp:169-181).
        let slomo = self.slomo.update(&SlomoFrame {
            velocity: inp.car_velocity,
            dt: inp.dt_game,
            ground: inp.ground_test,
            active: self.state == State::Active,
            crash_type: self.crash_type,
            hard_stop: self.hard_stop_selected,
            event_owns_timing: inp.event_owns_timing,
        });
        self.slomo_scale = slomo.time_scale;
        match self.state {
            State::Idle => None,
            State::Active => {
                self.crash_time -= inp.dt_sim;
                // a finished take hands the picture back to the chase camera: the hard-stop shots are
                // only chosen on the first frame of a crash
                if self.playing.as_ref().is_some_and(|p| p.timer >= p.length) {
                    self.playing = None;
                    self.last_pose = None;
                }
                let out = if self.playing.is_some() { self.play(inp) } else { self.tumble(inp) };
                // a live taken-down camera wins over whatever the moments produced
                let out = self.taken_down(inp).or(out);
                // the slow motion's write lands after the take has set its own scale (BrnArbStateCrashing.cpp:1008)
                let out = match (out, self.slomo_scale) {
                    (Some(o), Some(s)) => Some(CrashOutput { sim_time_scale: s, ..o }),
                    (o, _) => o,
                };
                match out {
                    Some(o) => {
                        self.last_pose = Some(o.pose);
                        self.last_fx = o.fx;
                        Some(o)
                    }
                    // no usable shot: the chase camera keeps the picture
                    None => None,
                }
            }
            State::AfterCrash(t) => {
                let t = t + inp.dt_game;
                self.state = if t > AFTERCRASH_TIME { State::Returning(0.0) } else { State::AfterCrash(t) };
                Some(CrashOutput { pose: inp.gameplay, sim_time_scale: 1.0, fx: CameraFx::default() })
            }
            State::AfterSlow => {
                if self.playing.as_ref().is_some_and(|p| p.timer >= p.length) {
                    self.playing = None;
                }
                match self.play(inp) {
                    Some(o) => {
                        self.last_pose = Some(o.pose);
                        self.last_fx = o.fx;
                        Some(o)
                    }
                    // the take has ended: blend back to the chase camera
                    None => {
                        self.state = State::Returning(0.0);
                        self.returning(inp, 0.0)
                    }
                }
            }
            State::Returning(t) => self.returning(inp, t),
        }
    }

    /// The crash has stopped: a low-energy hard stop keeps its take on screen until the take ends
    /// (`ArbStateCrashing` E_STATE_AFTERCRASH_SLOW); anything else hands over to the chase camera.
    fn end_crash(&mut self) {
        self.bystander = None;
        self.taken_down_cam = None;
        if self.crash_type == CrashType::Low && self.playing.is_some() {
            self.state = State::AfterSlow;
        } else {
            self.playing = None;
            self.state = State::AfterCrash(0.0);
        }
    }

    /// The blend from the last crash pose to the chase camera, one `RETURN_TIME` long.
    fn returning(&mut self, inp: &CrashInput, t: f32) -> Option<CrashOutput> {
        let t = t + inp.dt_game;
        if t >= RETURN_TIME || self.last_pose.is_none() {
            self.state = State::Idle;
            self.last_pose = None;
            return None;
        }
        self.state = State::Returning(t);
        let from = self.last_pose?;
        let k = sine_lerp(0.0, 1.0, t / RETURN_TIME);
        // the take's blur and depth of field ease out with the same blend as the pose
        Some(CrashOutput { pose: blend_poses(&from, &inp.gameplay, k), sim_time_scale: 1.0, fx: CameraFx::lerp(&self.last_fx, &CameraFx::default(), k) })
    }

    /// Whether the crash is within its last `KF_NO_CUT_CRASH_TIME_REMAINING` seconds, when the director stops cutting
    /// to a different camera (BrnArbStateCrashing.cpp:977).
    pub fn too_late_to_cut(&self) -> bool {
        self.crash_time <= KF_NO_CUT_CRASH_TIME_REMAINING
    }

    /// The tumbling moments take the picture when no hard-stop shot is playing: the running one films the car from its
    /// gyro rig, and when it cannot be switched to the other takes over.
    fn tumble(&mut self, inp: &CrashInput) -> Option<CrashOutput> {
        if let Some(b) = self.bystander.as_mut() {
            b.update(&crate::bystander::BystanderInput { dt: inp.dt_game, car: inp.car, velocity: inp.car_velocity, ray: inp.ray });
            if !b.has_failed() {
                // `MomentBystanderSeesAction`: cars blur 0.25, world 1.0
                let fx = CameraFx { blur: crate::fx::MotionBlur::request(0.25, 1.0), ..Default::default() };
                return Some(CrashOutput { pose: b.pose(), sim_time_scale: 1.0, fx });
            }
            self.bystander = None;
        }
        let ti = TumbleInput { dt: inp.dt_game, dt_world: inp.dt_game, crashing: inp.crashing, car: inp.car, velocity: inp.car_velocity, ray: inp.ray };
        for _ in 0..2 {
            let a = self.tumble_active;
            if let Some(o) = self.tumble[a].update(&ti) {
                return Some(CrashOutput { pose: o.pose, sim_time_scale: 1.0, fx: o.fx });
            }
            if !self.tumble[a].take_blocked() {
                return None;
            }
            self.tumble_active = 1 - a;
        }
        None
    }

    /// `ArbStateCrashing`'s taken-down camera: when the player was taken down, shot 0 of the "Takendown" group is
    /// played with the killer as the take's second car.
    fn taken_down(&mut self, inp: &CrashInput) -> Option<CrashOutput> {
        let killer = inp.killer?;
        if self.taken_down_cam.is_none() {
            self.taken_down_cam = crate::shot_player::ShotPlayer::from_group(&self.data, TAKENDOWN_GROUP, 0);
        }
        let spaces = Spaces { car2: killer, ..self.spaces(inp) };
        let out = self.taken_down_cam.as_mut()?.update(inp.dt_game, &spaces, &inp.gameplay)?;
        Some(CrashOutput { pose: out.pose, sim_time_scale: out.sim_time_scale, fx: out.fx })
    }

    /// Whether a tumbling moment is filming the crash.
    pub fn is_tumbling(&self) -> bool {
        self.state == State::Active && self.playing.is_none() && self.tumble.iter().any(|t| t.is_valid())
    }

    fn play(&mut self, inp: &CrashInput) -> Option<CrashOutput> {
        let spaces = self.spaces(inp);
        let p = self.playing.as_mut()?;
        let take = self.data.takes.get(p.guid)?;
        p.timer = (p.timer + inp.dt_game).min(p.length);
        // ShotSelector::Update (BrnShotSelector.cpp:~89): the shot the published camera came from is stamped
        // every frame it is on screen, not only when it is chosen
        self.selector.mark_used(p.group, p.index);
        let param = (p.timer / p.length).min(1.0);
        let s = self.data.takes.sample(take, param);
        let mut pose = pose_from_sample(&s, &spaces);
        // camera lag (inertia): the first frame snaps, later frames follow the take with a delay
        p.inertia_frame += 1;
        let cut = p.inertia_frame == 1;
        if cut {
            p.prev_actual = pose.frame;
        } else {
            let blend = 1.0 - s.f(el::CAMERA_LAG_AMOUNT) * 0.01;
            if blend < 1.0 {
                let f = slerp_frame(&p.prev_actual, &pose.frame, blend.clamp(0.0, 1.0));
                p.prev_actual = f;
                pose.frame = f;
            } else {
                p.prev_actual = pose.frame;
            }
        }
        // authored shake
        p.shake.apply(&self.data, &mut pose.frame, s.i(el::SHAKE_TYPE) as u8, s.f(el::SHAKE_AMPLITUDE), s.f(el::SHAKE_FREQUENCY), inp.dt_game, cut);
        let mut sim_scale = (s.f(el::TIME_SCALE) * 0.01).max(MIN_SIM_TIME_SCALE);
        if let Some(u) = p.ultra_slomo {
            sim_scale = u;
        }
        // what the take asks of the post-fx
        let mut fx = CameraFx::from_take(&s);
        // optional blend towards the chase camera
        let raw = s.f(el::CAMERA_BLEND_AMOUNT) * 0.01;
        if raw > 0.0 {
            let t = blend_curve(s.i(el::BLEND_CURVE), raw);
            pose = blend_poses(&pose, &inp.gameplay, t);
            fx = CameraFx::lerp(&fx, &CameraFx::default(), t);
        }
        pose.frame = orthonormalize(&pose.frame);
        Some(CrashOutput { pose, sim_time_scale: sim_scale.min(1.0), fx })
    }

    /// The sim time scale the impact slow motion wrote this frame, or None when it left the scale alone. It applies
    /// even when `update` returns no picture (no shot and no tumbling moment), so the viewer reads it here.
    pub fn impact_slomo_scale(&self) -> Option<f32> {
        self.slomo_scale
    }

    /// Whether a crash is being replayed (not yet handing the picture back): what the crash screen effect follows.
    pub fn is_replaying(&self) -> bool {
        self.state == State::Active
    }

    pub fn is_active(&self) -> bool {
        self.state != State::Idle
    }

    pub fn current_shot(&self) -> Option<(CrashType, usize, i32)> {
        self.playing.as_ref().map(|p| (p.group, p.index, p.guid))
    }

    pub fn crash_type(&self) -> CrashType {
        self.crash_type
    }
}

pub(crate) fn blend_poses(a: &CameraPose, b: &CameraPose, t: f32) -> CameraPose {
    CameraPose { frame: slerp_frame(&a.frame, &b.frame, t), fov_deg: a.fov_deg + (b.fov_deg - a.fov_deg) * t }
}

/// The take's blend-curve mapping (0 linear, 1 sine, 2 exponential, 3 cubic power).
pub(crate) fn blend_curve(kind: i32, raw: f32) -> f32 {
    match kind {
        1 => sine_lerp(0.0, 1.0, raw),
        2 => {
            if raw > 0.5 {
                1.0 - (0.8f64).powf((raw * 100.0 - 50.0) as f64) as f32 * 0.5
            } else {
                (0.8f64).powf((50.0 - raw * 100.0) as f64) as f32 * 0.5
            }
        }
        3 => 1.0 - (0.9f64).powf(((raw * raw * raw) as f64) * 100.0) as f32,
        _ => raw,
    }
}

#[allow(dead_code)]
const _UNUSED: f32 = DEG_TO_RAD;

#[cfg(test)]
mod tests {
    use super::*;

    fn car_at_origin() -> Frame {
        Frame::new(Vec3::X, Vec3::Y, Vec3::Z, Vec3::ZERO)
    }

    #[test]
    fn crash_type_comes_from_speed_below_top_speed() {
        assert_eq!(classify_crash(60.0, 180.0), CrashType::Low);
        assert_eq!(classify_crash(140.0, 180.0), CrashType::Normal);
        assert_eq!(classify_crash(170.0, 180.0), CrashType::High);
    }

    #[test]
    fn a_frontal_hit_is_flagged_front_and_world() {
        let hit = HitInfo { normal_out: Vec3::Z, speed_mph: 120.0, vs_wall: true };
        let a = analyse(&hit, &car_at_origin(), Vec3::new(0.9, 0.6, 2.3));
        assert!(a.flags & ev::FRONT_IMPACT != 0 && a.flags & ev::WORLD_IMPACT != 0 && a.flags & ev::HARD_STOP != 0);
        assert!(a.flags & (ev::LEFT_IMPACT | ev::RIGHT_IMPACT | ev::REAR_IMPACT) == 0);
        // the car's left (+x) hitting a wall
        let side = analyse(&HitInfo { normal_out: Vec3::X, speed_mph: 80.0, vs_wall: true }, &car_at_origin(), Vec3::new(0.9, 0.6, 2.3));
        assert!(side.flags & ev::LEFT_IMPACT != 0);
        let rear = analyse(&HitInfo { normal_out: -Vec3::Z, speed_mph: 80.0, vs_wall: true }, &car_at_origin(), Vec3::new(0.9, 0.6, 2.3));
        assert!(rear.flags & ev::REAR_IMPACT != 0);
    }

    #[test]
    fn look_at_points_the_camera_at_the_target_with_y_up() {
        let f = create_look_at(Vec3::new(0.0, 1.0, -5.0), Vec3::new(0.0, 1.0, 0.0));
        assert!((f.z() - Vec3::Z).length() < 1e-5);
        assert!((f.y() - Vec3::Y).length() < 1e-5);
        assert!((f.x() - Vec3::X).length() < 1e-5, "x = up cross z");
    }

    #[test]
    fn spaces_move_points_to_the_world() {
        let car = Frame::new(Vec3::NEG_X, Vec3::Y, Vec3::NEG_Z, Vec3::new(10.0, 0.0, 5.0));
        let sp = Spaces { car, car2: car, impact: Frame::IDENTITY, heading: car, gameplay: Frame::IDENTITY };
        let p = sp.to_world(Vec3::new(1.0, 2.0, 3.0), 0);
        assert!((p - Vec3::new(9.0, 2.0, 2.0)).length() < 1e-5);
        assert_eq!(sp.to_world(Vec3::new(1.0, 2.0, 3.0), 1), Vec3::new(1.0, 2.0, 3.0));
    }

    #[test]
    fn blend_curves_run_from_zero_to_one() {
        for kind in 0..4 {
            assert!(blend_curve(kind, 0.0) < 0.05, "curve {kind}");
            assert!(blend_curve(kind, 1.0) > 0.95, "curve {kind}");
        }
    }

    fn no_shots() -> CrashDirector {
        // an empty take table and an empty vault: no shot group has any shot
        CrashDirector::new(Arc::new(CameraData::new(&[0, 0, 0, 0], Vec::new()).unwrap()))
    }

    fn crash_input<'a>(ray: &'a dyn Fn(Vec3, Vec3) -> Option<(Vec3, Vec3)>, crashing: bool, hit: Option<HitInfo>, car: Frame) -> CrashInput<'a> {
        CrashInput {
            dt_game: 1.0 / 60.0,
            dt_sim: 1.0 / 60.0,
            crashing,
            hit,
            car,
            car_velocity: Vec3::ZERO,
            car_up_ground_normal: None,
            ground_test: GroundTest::from_distance(None),
            event_owns_timing: false,
            other_car: None,
            killer: None,
            max_speed_mph: 180.0,
            half_extents: Vec3::new(0.9, 0.6, 2.3),
            gameplay: CameraPose { frame: Frame::IDENTITY, fov_deg: 60.0 },
            ray,
            random: 0.5,
        }
    }

    fn frontal_wall_hit(speed_mph: f32) -> Option<HitInfo> {
        Some(HitInfo { normal_out: Vec3::Z, speed_mph, vs_wall: true })
    }

    #[test]
    fn the_crash_lasts_while_the_car_is_crashing_not_only_six_seconds() {
        // GameState::mfCrashTimeRemaining is a 6 s window that only stops the director cutting (last second);
        // the arbitrator leaves the crash state when mbCrashActive drops (BrnMainDirector.cpp:2906).
        let ray = |_: Vec3, _: Vec3| -> Option<(Vec3, Vec3)> { None };
        let mut d = no_shots();
        d.update(&crash_input(&ray, true, frontal_wall_hit(170.0), car_at_origin()));
        for _ in 0..(8 * 60) {
            d.update(&crash_input(&ray, true, None, car_at_origin()));
        }
        assert!(d.is_active(), "still crashing after 8 s");
        assert!(d.too_late_to_cut());
        d.update(&crash_input(&ray, false, None, car_at_origin()));
        assert!(matches!(d.state, State::AfterCrash(_)), "crash over: chase camera hold");
        for _ in 0..(2 * 60) {
            d.update(&crash_input(&ray, false, None, car_at_origin()));
        }
        assert!(!d.is_active(), "the 0.5 s hold and 1 s blend have run out");
    }

    #[test]
    fn a_low_energy_hard_stop_keeps_its_take_after_the_crash_and_others_hand_over() {
        // ArbStateCrashing: a LOW-energy crash whose selected moment is the hard stop stays on that moment's camera
        // (E_STATE_AFTERCRASH_SLOW); any other crash goes to the chase camera for 0.5 s (E_STATE_AFTERCRASH).
        let playing = || Playing {
            guid: 0,
            group: CrashType::Low,
            index: 0,
            timer: 0.0,
            length: 1.0,
            ultra_slomo: None,
            inertia_frame: 0,
            prev_actual: Frame::IDENTITY,
            shake: ShakePlayer::new(),
        };
        let mut d = no_shots();
        d.crash_type = CrashType::Low;
        d.playing = Some(playing());
        d.end_crash();
        assert_eq!(d.state, State::AfterSlow);
        assert!(d.playing.is_some());

        let mut d = no_shots();
        d.crash_type = CrashType::Normal;
        d.playing = Some(Playing { group: CrashType::Normal, ..playing() });
        d.end_crash();
        assert_eq!(d.state, State::AfterCrash(0.0));
        assert!(d.playing.is_none());
    }

    #[test]
    fn ultra_slow_motion_counts_only_allocated_hard_stops() {
        // BrnMomentHardStop.cpp:336-352 counts the high-energy world crashes it allocates (SEARCHING needs an
        // upright car, GameState's cpp:496 gate); a crash on a tipped car is left to the tumbling moments.
        let ray = |_: Vec3, _: Vec3| -> Option<(Vec3, Vec3)> { None };
        let tipped = Frame::new(Vec3::X, Vec3::X, Vec3::Z, Vec3::ZERO);
        let mut d = no_shots();
        d.update(&crash_input(&ray, true, frontal_wall_hit(170.0), tipped));
        assert_eq!(d.crash_type(), CrashType::High);
        assert_eq!(d.high_energy_world_crashes, 0);
        for _ in 0..(3 * 60) {
            d.update(&crash_input(&ray, false, None, tipped));
        }
        d.update(&crash_input(&ray, true, frontal_wall_hit(170.0), car_at_origin()));
        assert_eq!(d.high_energy_world_crashes, 1);
    }

    #[test]
    fn the_impact_slow_motion_reaches_the_sim_even_with_no_picture_up() {
        // An upright car hits a wall at 170 mph with no shots to film it, so update() has no picture. The car then
        // flips downward at 13.5 m/s (over 30 MPH) in the air: ApplySlomoAndShake still writes the burst scale.
        let ray = |_: Vec3, _: Vec3| -> Option<(Vec3, Vec3)> { None };
        let mut d = no_shots();
        let mut first = crash_input(&ray, true, frontal_wall_hit(170.0), car_at_origin());
        first.car_velocity = Vec3::new(0.0, 20.0, 0.0);
        d.update(&first);
        let mut flip = crash_input(&ray, true, None, car_at_origin());
        flip.car_velocity = Vec3::new(0.0, -13.5, 0.0);
        assert!(d.update(&flip).is_none(), "no picture: the chase camera keeps it");
        assert_eq!(d.impact_slomo_scale(), Some(crate::impact_slomo::SLOMO_TIME_SCALE));
    }

    #[test]
    fn the_shot_selector_stamps_the_shot_on_every_frame_it_is_shown() {
        let mut s = ShotSelector::default();
        s.tick();
        s.tick();
        s.mark_used(CrashType::Normal, 3);
        assert_eq!(s.last_used[1][3], 2);
        s.tick();
        s.mark_used(CrashType::Normal, 3);
        assert_eq!(s.last_used[1][3], 3, "a later frame restamps the same shot");
    }
}
