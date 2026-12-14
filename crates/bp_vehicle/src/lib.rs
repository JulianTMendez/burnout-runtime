//! Vehicle-level data: vehicle ids, the vehicle list (type 0x10005), wheel
//! selection and placement, and per-vehicle handling records. Evidence:
//! research/formats/vehicle.md and research/formats/attribsys.md.

pub mod car_boost;
pub mod schema;

/// Decode a 64-bit vehicle id. STRONG: 450/450 vehicle-list ids decode to the
/// name of an existing `VEH_<name>_GR.BIN`.
///
/// Encoding: base 40, 12 digits, least-significant digit first; digits 0-3 are
/// always zero, digits 4..=11 hold up to 8 characters with the first character
/// in the highest digit. Digit 0 = padding, 3-12 = '0'-'9', 13-38 = 'A'-'Z'
/// (1, 2 and 39 unseen).
pub fn decode_id(mut v: u64) -> String {
    let mut digits = [0u8; 13];
    for d in digits.iter_mut() {
        *d = (v % 40) as u8;
        v /= 40;
    }
    (0..8)
        .map(|k| digits[11 - k])
        .filter_map(|d| match d {
            3..=12 => Some((b'0' + d - 3) as char),
            13..=38 => Some((b'A' + d - 13) as char),
            _ => None,
        })
        .collect()
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct VehicleEntry {
    /// e.g. "CARBB1GT" (file stem of VEH_<id>_GR.BIN)
    pub id: String,
    /// e.g. "6spoke_02_20_650B"
    pub wheel: String,
}

const LIST_ENTRY_LEN: usize = 264;

/// Vehicle list main block: word0 = entry count, word1 = offset of the first
/// entry; entries are 264 bytes: +0 u64 id, +0x10 wheel name (32 bytes, NUL-padded).
/// Other fields (display names at +0x30/+0x70, colours...) are not decoded.
pub fn parse_vehicle_list(main: &[u8]) -> Vec<VehicleEntry> {
    let word = |o: usize| main.get(o..o + 4).map(|b| u32::from_le_bytes(b.try_into().unwrap()) as usize);
    let (Some(n), Some(off)) = (word(0), word(4)) else { return vec![] };
    (0..n)
        .filter_map(|i| {
            let e = main.get(off + i * LIST_ENTRY_LEN..off + (i + 1) * LIST_ENTRY_LEN)?;
            let id = decode_id(u64::from_le_bytes(e[..8].try_into().unwrap()));
            let name = &e[0x10..0x30];
            let wheel = String::from_utf8_lossy(&name[..name.iter().position(|&b| b == 0).unwrap_or(name.len())]).into_owned();
            Some(VehicleEntry { id, wheel })
        })
        .collect()
}

/// One body-paint choice: the paint colour and the pearlescent colour the paint shifts to at glancing angles.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CarColour {
    pub paint: [f32; 3],
    pub pearl: [f32; 3],
}

/// The `PlayerCarColours` resource (type 0x1001E, in `VEHICLELIST.BUNDLE`): four palettes of three words
/// each (offset of the paint colours, offset of the pearl colours, colour count), the colours being RGBA
/// f32. Palette 0 colour 0 is the default red.
pub fn parse_car_colours(main: &[u8]) -> Option<Vec<Vec<CarColour>>> {
    let word = |o: usize| main.get(o..o + 4).map(|b| u32::from_le_bytes(b.try_into().unwrap()) as usize);
    let rgb = |o: usize| -> Option<[f32; 3]> {
        let f = |k: usize| main.get(o + 4 * k..o + 4 * k + 4).map(|b| f32::from_le_bytes(b.try_into().unwrap()));
        Some([f(0)?, f(1)?, f(2)?])
    };
    (0..4)
        .map(|p| {
            let (paint, pearl, n) = (word(12 * p)?, word(12 * p + 4)?, word(12 * p + 8)?);
            if n > 64 {
                return None;
            }
            (0..n).map(|c| Some(CarColour { paint: rgb(paint + 16 * c)?, pearl: rgb(pearl + 16 * c)? })).collect()
        })
        .collect()
}

/// "6spoke_02_20_650B" -> "WHE_6220650_GR.BNDL": spoke count, design number
/// (leading zero dropped), diameter, width; a trailing letter variant is ignored.
/// Confirmed by existence for the wheels checked (6spoke_02_20_650B, 70Spoke_01_18_650).
pub fn wheel_file_name(wheel: &str) -> Option<String> {
    let lower = wheel.to_ascii_lowercase();
    let parts: Vec<&str> = lower.split('_').collect();
    if parts.len() != 4 {
        return None;
    }
    let spokes: String = parts[0].chars().take_while(|c| c.is_ascii_digit()).collect();
    let design: u32 = parts[1].parse().ok()?;
    let diameter: u32 = parts[2].parse().ok()?;
    let width: String = parts[3].chars().take_while(|c| c.is_ascii_digit()).collect();
    if spokes.is_empty() || width.is_empty() || !parts[0].ends_with("spoke") {
        return None;
    }
    Some(format!("WHE_{spokes}{design}{diameter}{width}_GR.BNDL"))
}

/// Every file name a wheel string can map to: the install keeps the design number's leading zero
/// for some wheels (`5spoke_02_20_650` -> `WHE_50220650`) and drops it for others
/// (`6spoke_02_20_650` -> `WHE_6220650`), so the caller tries each against the install.
pub fn wheel_file_candidates(wheel: &str) -> Vec<String> {
    let lower = wheel.to_ascii_lowercase();
    let parts: Vec<&str> = lower.split('_').collect();
    if parts.len() != 4 {
        return Vec::new();
    }
    let spokes: String = parts[0].chars().take_while(|c| c.is_ascii_digit()).collect();
    let diameter: String = parts[2].chars().take_while(|c| c.is_ascii_digit()).collect();
    let width: String = parts[3].chars().take_while(|c| c.is_ascii_digit()).collect();
    let Ok(design) = parts[1].parse::<u32>() else { return Vec::new() };
    if spokes.is_empty() || diameter.is_empty() || width.is_empty() || !parts[0].ends_with("spoke") {
        return Vec::new();
    }
    let mut names = vec![
        format!("WHE_{spokes}{design}{diameter}{width}_GR.BNDL"),
        format!("WHE_{spokes}{design:02}{diameter}{width}_GR.BNDL"),
    ];
    names.dedup();
    names
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WheelPlacement {
    /// Hub position in vehicle space (x negative = left, z positive = front).
    pub position: [f32; 3],
    /// Scale applied to the unit-size wheel model: (width along the axle x,
    /// diameter y, diameter z), metres. E.g. (0.255, 0.65, 0.65).
    pub scale: [f32; 3],
}

/// Wheel placements from the vehicle's StreamedDeformationSpec (`VEH_*_AT.BIN`, type 0x1001c):
/// four 48-byte records starting at offset 80, each `{ float3 position, pad,
/// float3 scale, pad, id, pad... }`, ordered left-front, right-front, left-rear,
/// right-rear. Verified pattern (mirrored x, equal z per axle, front z > rear z)
/// on 403/451 vehicles; the rest are near-symmetric. Scale semantics are
/// STRONG on one vehicle (0.65 m diameter tyre, wheel model is a unit cylinder
/// along x). LIKELY overall.
pub fn wheel_placements(at_main: &[u8]) -> Option<[WheelPlacement; 4]> {
    let f3 = |o: usize| -> Option<[f32; 3]> {
        let b = at_main.get(o..o + 12)?;
        Some([0, 1, 2].map(|k| f32::from_le_bytes(b[k * 4..k * 4 + 4].try_into().unwrap())))
    };
    let mut out = [WheelPlacement { position: [0.0; 3], scale: [1.0; 3] }; 4];
    for (i, w) in out.iter_mut().enumerate() {
        w.position = f3(80 + 48 * i)?;
        w.scale = f3(80 + 48 * i + 16)?;
    }
    let pos = |i: usize| out[i].position;
    let layout = pos(0)[0] < 0.0 && pos(1)[0] > 0.0 && pos(2)[0] < 0.0 && pos(3)[0] > 0.0 && pos(0)[2] > pos(2)[2];
    let sizes = out.iter().all(|w| w.scale.iter().all(|s| (0.05..2.0).contains(s)));
    (layout && sizes).then_some(out)
}

/// WheelGraphicsSpec (0x1000A): version 1, rim import at +4, optional caliper import at +8.
/// Resolve import slots rather than resource-table order (which is sorted by resource id).
pub fn wheel_graphics_models(main: &[u8], imports: &[(u64, u32)]) -> Option<(u64, Option<u64>)> {
    if u32::from_le_bytes(main.get(..4)?.try_into().ok()?) != 1 { return None; }
    let at = |offset| imports.iter().find(|(_, o)| *o == offset).map(|(id, _)| *id);
    Some((at(4)?, at(8)))
}

// ---------------------------------------------------------------- handling (AttribSys)

/// Class key of the per-vehicle handling hub (hash of "physicsvehiclehandling").
pub const CLASS_HANDLING: u64 = 0x9661_2139_7B50_2EED;

/// One packed attribute record with named float fields (names and offsets from `schema`).
#[derive(Debug, Clone)]
pub struct Record {
    fields: &'static [schema::Field],
    data: Vec<u8>,
}

impl Record {
    fn new(fields: &'static [schema::Field], data: &[u8]) -> Record {
        Record { fields, data: data.to_vec() }
    }

    fn at(&self, off: usize) -> Option<f32> {
        self.data.get(off..off + 4).map(|b| f32::from_le_bytes(b.try_into().unwrap()))
    }

    /// The float at a raw byte offset (for fields whose schema name does not match their use).
    pub fn at_offset(&self, off: usize) -> Option<f32> {
        self.at(off)
    }

    /// A single float field by name, e.g. `"DrivingMass"`.
    pub fn get(&self, name: &str) -> Option<f32> {
        let (_, off, size) = self.fields.iter().find(|(n, ..)| *n == name)?;
        (*size == 4).then(|| self.at(*off)).flatten()
    }

    /// A 16-byte vector field (x, y, z; the fourth lane is ignored).
    pub fn vec3(&self, name: &str) -> Option<[f32; 3]> {
        let (_, off, size) = self.fields.iter().find(|(n, ..)| *n == name)?;
        (*size == 16).then(|| Some([self.at(*off)?, self.at(off + 4)?, self.at(off + 8)?])).flatten()
    }

    /// Every field as (name, values) in offset order; names starting with `UNKNOWN_` are unrecovered.
    pub fn iter(&self) -> impl Iterator<Item = (&'static str, Vec<f32>)> + '_ {
        self.fields.iter().map(|(n, off, size)| (*n, (0..size / 4).filter_map(|k| self.at(off + k * 4)).collect()))
    }

    pub fn raw(&self) -> &[u8] {
        &self.data
    }
}

/// Engine and gearbox tuning. Layout CONFIRMED: byte offsets are documented for the game's
/// own loader and match the schema; decoded values are physically consistent on all 451 cars.
/// Gear slot 0 is REVERSE, slots 1..5 are first..fifth.
#[derive(Debug, Clone, PartialEq)]
pub struct Engine {
    pub gear_ratios: [f32; 6],
    pub gear_up_rpm: [f32; 6],
    pub torque_scales: [f32; 6],
    pub transmission_efficiency: f32,
    pub torque_fall_off_rpm: f32,
    pub max_torque: f32,
    pub max_rpm: f32,
    pub lsdm_gear_up_speed: f32,
    pub gear_change_time: f32,
    pub fly_wheel_inertia: f32,
    pub fly_wheel_friction: f32,
    pub engine_resistance: f32,
    pub low_end_torque_factor: f32,
    pub engine_braking: f32,
    pub differential: f32,
}

impl Engine {
    pub const LEN: usize = 0x90;

    pub fn from_layout(b: &[u8]) -> Option<Engine> {
        let f = |o: usize| -> Option<f32> { b.get(o..o + 4).map(|x| f32::from_le_bytes(x.try_into().unwrap())) };
        let six = |lo: usize, hi: usize| -> Option<[f32; 6]> {
            // gears 0..2 come from the block at `hi`, gears 3..5 from `lo`
            Some([f(hi)?, f(hi + 4)?, f(hi + 8)?, f(lo)?, f(lo + 4)?, f(lo + 8)?])
        };
        Some(Engine {
            torque_scales: six(0x00, 0x10)?,
            gear_up_rpm: six(0x20, 0x30)?,
            gear_ratios: six(0x40, 0x50)?,
            transmission_efficiency: f(0x60)?,
            torque_fall_off_rpm: f(0x64)?,
            max_torque: f(0x68)?,
            max_rpm: f(0x6C)?,
            lsdm_gear_up_speed: f(0x70)?,
            gear_change_time: f(0x74)?,
            fly_wheel_inertia: f(0x78)?,
            fly_wheel_friction: f(0x7C)?,
            engine_resistance: f(0x80)?,
            low_end_torque_factor: f(0x84)?,
            engine_braking: f(0x88)?,
            differential: f(0x8C)?,
        })
    }

    /// Engine torque at `rpm`. The game builds a quadratic Bezier through
    /// A = MaxTorque * LowEndTorqueFactor (t = 0), control point
    /// B = 2 * MaxTorque - LowEndTorqueFactor / 2, and C = 0 (t = 1), sampled at
    /// t = rpm / (2 * TorqueFallOffRPM). LIKELY (from the loader's documented construction).
    pub fn torque_at(&self, rpm: f32) -> f32 {
        let a = self.max_torque * self.low_end_torque_factor;
        let b = self.max_torque * 2.0 - self.low_end_torque_factor * 0.5;
        let t = (rpm / (2.0 * self.torque_fall_off_rpm)).clamp(0.0, 1.0);
        let u = 1.0 - t;
        (u * u * a + 2.0 * u * t * b).max(0.0)
    }
}

/// Tyre grip curve: the friction coefficient as a function of slip. Piecewise linear:
/// rises from 0 to `peak_coefficient` at |slip| = `peak_slip`, falls linearly to
/// `fall_coefficient` at |slip| = `floor_slip`, then stays there; odd in the slip.
/// (Behaviour documented for the game's evaluator; STRONG.)
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GripCurve {
    pub peak_slip: f32,
    pub floor_slip: f32,
    pub peak_coefficient: f32,
    pub fall_coefficient: f32,
}

impl GripCurve {
    pub fn coefficient(&self, slip: f32) -> f32 {
        let a = slip.abs();
        let c = if a <= self.peak_slip {
            if self.peak_slip != 0.0 { self.peak_coefficient * a / self.peak_slip } else { self.peak_coefficient }
        } else if a <= self.floor_slip {
            let span = self.floor_slip - self.peak_slip;
            let t = if span != 0.0 { (a - self.peak_slip) / span } else { 0.0 };
            self.peak_coefficient + (self.fall_coefficient - self.peak_coefficient) * t
        } else {
            self.fall_coefficient
        };
        if slip >= 0.0 { c } else { -c }
    }
}

/// One axle's tyre tuning (from the `Front*` / `Rear*` fields of the base record).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Tyre {
    pub static_friction: f32,
    pub dynamic_friction: f32,
    pub adhesive_limit: f32,
    pub long_force_bias: f32,
    pub long: GripCurve,
    pub lat: GripCurve,
    /// Drift peak slip ratio: the lateral curve used while drifting has this peak slip and
    /// shares the rest of `lat`.
    pub drift_peak_slip: f32,
    pub wheel_mass: f32,
}

impl Tyre {
    pub fn drift_lat(&self) -> GripCurve {
        GripCurve { peak_slip: self.drift_peak_slip, ..self.lat }
    }
}

/// Steering tuning: the wheel angle is `max_angle` up to `speed_for_max_angle`, falling to
/// `min_angle` at `speed_for_min_angle` (speeds in mph and angles in degrees: units LIKELY,
/// not verified).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Steering {
    pub time_for_lock: f32,
    pub straight_reaction_bias: f32,
    pub speed_for_max_angle: f32,
    pub speed_for_min_angle: f32,
    pub max_angle: f32,
    pub min_angle: f32,
}

/// Per-vehicle handling record: every sub-record with named fields, plus typed views.
#[derive(Debug, Clone)]
pub struct Handling {
    pub engine: Engine,
    pub steering: Record,
    pub suspension: Record,
    pub drift: Record,
    pub collision: Record,
    pub boost: Record,
    pub bodyroll: Record,
    /// Wheel positions, mass, drag, downforce, and the front / rear tyre blocks.
    pub base: Record,
    /// `DrivingMass` (kg). CONFIRMED by name: it sits at base byte 0x104.
    pub mass: f32,
    /// `MaxSpeed` (base byte 0xA8), unit unknown (mph is plausible: 70..201).
    pub max_speed: f32,
}

impl Handling {
    fn tyre(&self, prefix: &str) -> Option<Tyre> {
        let g = |n: &str| self.base.get(&format!("{prefix}{n}"));
        Some(Tyre {
            static_friction: g("TireStaticFrictionCoefficient")?,
            dynamic_friction: g("TireDynamicFrictionCoefficient")?,
            adhesive_limit: g("TireAdhesiveLimit")?,
            long_force_bias: g("TireLongForceBias")?,
            long: GripCurve {
                peak_slip: g("LongGripCurvePeakSlipRatio")?,
                floor_slip: g("LongGripCurveFloorSlipRatio")?,
                peak_coefficient: g("LongGripCurvePeakCoefficient")?,
                fall_coefficient: g("LongGripCurveFallCoefficient")?,
            },
            lat: GripCurve {
                peak_slip: g("LatGripCurvePeakSlipRatio")?,
                floor_slip: g("LatGripCurveFloorSlipRatio")?,
                peak_coefficient: g("LatGripCurvePeakCoefficient")?,
                fall_coefficient: g("LatGripCurveFallCoefficient")?,
            },
            drift_peak_slip: g("LatGripCurveDriftPeakSlipRatio")?,
            wheel_mass: g("WheelMass")?,
        })
    }

    pub fn front_tyre(&self) -> Option<Tyre> {
        self.tyre("Front")
    }

    pub fn rear_tyre(&self) -> Option<Tyre> {
        self.tyre("Rear")
    }

    pub fn steering_params(&self) -> Option<Steering> {
        let g = |n: &str| self.steering.get(n);
        Some(Steering {
            time_for_lock: g("TimeForLock")?,
            straight_reaction_bias: g("StraightReactionBias")?,
            speed_for_max_angle: g("SpeedForMaxAngle")?,
            speed_for_min_angle: g("SpeedForMinAngle")?,
            max_angle: g("MaxAngle")?,
            min_angle: g("MinAngle")?,
        })
    }
}

/// Everything the drift, steering and speed-dependent-damping code reads, by name.
/// Source fields are given per member. Units: speeds in mph, angles in degrees,
/// torques in N m, times in seconds (as authored).
#[derive(Debug, Clone, PartialEq)]
pub struct DriftHandling {
    // ---- drift record
    pub min_speed_for_drift: f32,
    pub steering_drift_scale_factor: f32,
    pub counter_steering_drift_scale_factor: f32,
    pub base_counter_steering_drift_scale_factor: f32,
    pub braking_drift_scale_factor: f32,
    pub gas_drift_scale_factor: f32,
    pub time_to_cap_scale: f32,
    pub capped_scale: f32,
    pub drift_torque_fall_off: f32,
    pub neutral_time_to_reduce_drift: f32,
    pub side_force_scale_cutoff: f32,
    pub side_force_angle_cutoff: f32,
    pub side_force_speed_cutoff: f32,
    pub side_force_peak_angle: f32,
    pub side_force_magnitude: f32,
    pub natural_drift_decay: f32,
    pub natural_yaw_torque: f32,
    pub natural_yaw_torque_cutoff_angle: f32,
    pub drift_sideways_damping: f32,
    pub drift_angular_damping: f32,
    pub max_drift_angle: f32,
    /// Field `ForcedDriftStartSlip`; the game loads it into the counter-steer torque scale lane.
    pub counter_steer_torque_scale: f32,
    pub initial_drift_push_time: f32,
    /// Field `InitialDriftPushDynamicInc`; the game loads it into the max power-slide factor lane.
    pub max_power_slide_factor: f32,
    /// `DriftScaleToYawTorque`: Bezier control points A, B, C.
    pub yaw_torque_curve: [f32; 3],
    // ---- base record
    /// `TorqueKickFromGasLetOff` is streamed from the base record's word at 0x20.
    pub torque_kick_from_gas_let_off: f32,
    pub max_speed: f32,
    pub low_speed_driving_speed: f32,
    pub high_speed_angular_damping: f32,
    // ---- steering record
    pub time_for_lock: f32,
    pub straight_reaction_bias: f32,
    pub steer_min_angle: f32,
    pub steer_max_angle: f32,
}

impl Handling {
    /// Drift-related parameters, or None if a required field is missing.
    pub fn drift_params(&self) -> Option<DriftHandling> {
        let d = |n: &str| self.drift.get(n);
        let b = |n: &str| self.base.get(n);
        let c = self.drift.vec3("DriftScaleToYawTorque")?;
        Some(DriftHandling {
            min_speed_for_drift: d("MinSpeedForDrift")?,
            steering_drift_scale_factor: d("SteeringDriftScaleFactor")?,
            counter_steering_drift_scale_factor: d("CounterSteeringDriftScaleFactor")?,
            base_counter_steering_drift_scale_factor: d("BaseCounterSteeringDriftScaleFactor")?,
            braking_drift_scale_factor: d("BrakingDriftScaleFactor")?,
            gas_drift_scale_factor: d("GasDriftScaleFactor")?,
            time_to_cap_scale: d("TimeToCapScale")?,
            capped_scale: d("CappedScale")?,
            drift_torque_fall_off: d("DriftTorqueFallOff")?,
            neutral_time_to_reduce_drift: d("NeutralTimeToReduceDrift")?,
            side_force_scale_cutoff: d("SideForceDirftScaleCutOff")?,
            side_force_angle_cutoff: d("SideForceDriftAngleCutOff")?,
            side_force_speed_cutoff: d("SideForceDriftSpeedCutOff")?,
            side_force_peak_angle: d("SideForcePeakDriftAngle")?,
            side_force_magnitude: d("SideForceMagnitude")?,
            natural_drift_decay: d("NaturalDriftScaleDecay")?,
            natural_yaw_torque: d("NaturalYawTorque")?,
            natural_yaw_torque_cutoff_angle: d("NaturalYawTorqueCutOffAngle")?,
            drift_sideways_damping: d("DriftSidewaysDamping")?,
            drift_angular_damping: d("DriftAngularDamping")?,
            max_drift_angle: d("DriftMaxAngle")?,
            // The hash-confirmed names below are misleading for these three lanes; the shipped code
            // reads them under the roles given here (checked against VehicleAttribs.cpp:1087/1092/852).
            // Counter-steer torque scale is the 0x74 word (named ForcedDriftStartSlip); used at
            // VehiclePhysics.cpp:3948-3949.
            counter_steer_torque_scale: d("ForcedDriftStartSlip")?,
            initial_drift_push_time: d("InitialDriftPushTime")?,
            // Max power-slide factor is the 0x58 word (named InitialDriftPushDynamicInc); used at
            // VehiclePhysics.cpp:4036-4037.
            max_power_slide_factor: d("InitialDriftPushDynamicInc")?,
            yaw_torque_curve: c,
            // AS SHIPPED the gas-let-off torque kick is the BASE record word at 0x20 (schema name
            // CoMOffset.x); VehicleAttribs.cpp:851-852 streams it into the drift lane. Not a drift field.
            torque_kick_from_gas_let_off: self.base.at_offset(0x20)?,
            max_speed: b("MaxSpeed")?,
            low_speed_driving_speed: b("LowSpeedDrivingSpeed")?,
            high_speed_angular_damping: b("HighSpeedAngularDamping")?,
            time_for_lock: self.steering.get("TimeForLock")?,
            straight_reaction_bias: self.steering.get("StraightReactionBias")?,
            steer_min_angle: self.steering.get("MinAngle")?,
            steer_max_angle: self.steering.get("MaxAngle")?,
        })
    }
}

/// Boost record. Speeds in mph, accelerations in m/s^2 (force = mass x acceleration), times in s.
#[derive(Debug, Clone, PartialEq)]
pub struct BoostHandling {
    pub max_boost_speed: f32,
    pub acceleration: f32,
    pub kick_acceleration: f32,
    pub kick_max_start_speed: f32,
    pub kick_min_time: f32,
    pub kick_max_time: f32,
    pub height_offset: f32,
    pub kick_height_offset: f32,
}

impl Handling {
    /// `CrashSpeedMPS` from the collision record (lane 0; the data holds mph despite the name).
    pub fn crash_speed_mph(&self) -> Option<f32> {
        self.collision.at_offset(0)
    }

    /// Boost parameters, or None if a field is missing.
    pub fn boost_params(&self) -> Option<BoostHandling> {
        let d = |n: &str| self.boost.get(n);
        Some(BoostHandling {
            max_boost_speed: d("MaxBoostSpeed")?,
            acceleration: d("BoostAcceleration")?,
            kick_acceleration: d("BoostKickAcceleration")?,
            kick_max_start_speed: d("BoostKickMaxStartSpeed")?,
            kick_min_time: d("BoostKickMinTime")?,
            kick_max_time: d("BoostKickMaxTime")?,
            height_offset: d("BoostHeightOffset")?,
            kick_height_offset: d("BoostKickHeightOffset")?,
        })
    }
}

/// Class key of the chase-camera tuning record ("cameraexternalbehaviour").
pub const CLASS_CAMERA_EXTERNAL: u64 = 0xE9ED_A3B8_C4EA_3C84;

/// The seventeen chase-camera floats (byte offsets 0x00..0x40 in steps of four), or None when the
/// vault has no such record or the values are implausible.
pub fn parse_camera_external(vault_main: &[u8]) -> Option<[f32; 17]> {
    let v = attrib_sys::Vault::parse(vault_main).ok()?;
    let c = v.find_class(CLASS_CAMERA_EXTERNAL)?;
    let d = v.layout(c, 0x44)?;
    let mut out = [0.0f32; 17];
    for (i, o) in out.iter_mut().enumerate() {
        *o = f32::from_le_bytes(d.get(i * 4..i * 4 + 4)?.try_into().ok()?);
    }
    // pivot length and FOV must be sane
    ((0.5..30.0).contains(&out[0x24 / 4]) && (20.0..170.0).contains(&out[0x30 / 4])).then_some(out)
}

/// Read a vehicle's handling from its attribute vault (resource type 0x1C in `VEH_*_AT.BIN`).
pub fn parse_handling(vault_main: &[u8]) -> Option<Handling> {
    let v = attrib_sys::Vault::parse(vault_main).ok()?;
    let hub = v.find_class(CLASS_HANDLING)?;
    let hub_data = v.layout(hub, 0xC0)?;
    // RefSpec { u64 class, u64 collection key, u32 ptr, u32 pad } x 8, in class order:
    // suspension, steering, engine, drift, collision, boost, bodyroll, base.
    let sizes = [
        schema::SUSPENSION_SIZE,
        schema::STEERING_SIZE,
        schema::ENGINE_SIZE,
        schema::DRIFT_SIZE,
        schema::COLLISION_SIZE,
        schema::BOOST_SIZE,
        schema::BODYROLL_SIZE,
        schema::BASE_SIZE,
    ];
    let tables = [schema::SUSPENSION, schema::STEERING, schema::ENGINE, schema::DRIFT, schema::COLLISION, schema::BOOST, schema::BODYROLL, schema::BASE];
    let mut recs: Vec<Record> = Vec::new();
    for i in 0..8 {
        let key = u64::from_le_bytes(hub_data.get(i * 24 + 8..i * 24 + 16)?.try_into().ok()?);
        let c = v.find(key)?;
        recs.push(Record::new(tables[i], v.layout(c, sizes[i])?));
    }
    let mut it = recs.into_iter();
    let (suspension, steering, engine_rec, drift, collision, boost, bodyroll, base) =
        (it.next()?, it.next()?, it.next()?, it.next()?, it.next()?, it.next()?, it.next()?, it.next()?);
    Some(Handling {
        engine: Engine::from_layout(engine_rec.raw())?,
        mass: base.get("DrivingMass")?,
        max_speed: base.get("MaxSpeed")?,
        steering,
        suspension,
        drift,
        collision,
        boost,
        bodyroll,
        base,
    })
}

#[cfg(test)]
mod tests {
    #[test]
    fn car_colours_parse() {
        let mut b = vec![0u8; 0x80];
        // palette 0: 2 colours, paint at 0x40, pearl at 0x60
        for (i, v) in [0x40u32, 0x60, 2].iter().enumerate() {
            b[4 * i..4 * i + 4].copy_from_slice(&v.to_le_bytes());
        }
        for (i, v) in [0.75f32, 0.0, 0.0, 1.0, 0.1, 0.2, 0.3, 1.0].iter().enumerate() {
            b[0x40 + 4 * i..0x40 + 4 * i + 4].copy_from_slice(&v.to_le_bytes());
        }
        for (i, v) in [0.5f32, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0].iter().enumerate() {
            b[0x60 + 4 * i..0x60 + 4 * i + 4].copy_from_slice(&v.to_le_bytes());
        }
        // palettes 1-3 are empty
        let c = parse_car_colours(&b).unwrap();
        assert_eq!(c.len(), 4);
        assert_eq!(c[0][0], CarColour { paint: [0.75, 0.0, 0.0], pearl: [0.5, 0.0, 0.0] });
        assert_eq!(c[0][1].paint, [0.1, 0.2, 0.3]);
        assert!(c[1].is_empty());
    }

    use super::*;

    #[test]
    fn decodes_first_retail_id() {
        assert_eq!(decode_id(0xa7e60f1a3a360000), "PUSMC01");
    }

    #[test]
    fn wheel_names() {
        assert_eq!(wheel_file_name("6spoke_02_20_650B").as_deref(), Some("WHE_6220650_GR.BNDL"));
        assert_eq!(wheel_file_name("70Spoke_01_18_650").as_deref(), Some("WHE_70118650_GR.BNDL"));
        assert_eq!(wheel_file_name("5Spoke_04_20_650").as_deref(), Some("WHE_5420650_GR.BNDL"));
        assert_eq!(wheel_file_name("garbage"), None);
    }

    #[test]
    fn placements_need_plausible_layout() {
        let mut b = vec![0u8; 80 + 48 * 4];
        let pts = [[-0.8f32, -0.4, 1.3], [0.8, -0.4, 1.3], [-0.8, -0.4, -1.4], [0.8, -0.4, -1.4]];
        for (i, p) in pts.iter().enumerate() {
            for k in 0..3 {
                b[80 + 48 * i + k * 4..][..4].copy_from_slice(&p[k].to_le_bytes());
                let sc = [0.25f32, 0.65, 0.65][k];
                b[80 + 48 * i + 16 + k * 4..][..4].copy_from_slice(&sc.to_le_bytes());
            }
        }
        let w = wheel_placements(&b).unwrap();
        assert_eq!(w[2].position, pts[2]);
        assert_eq!(w[0].scale, [0.25, 0.65, 0.65]);
        b[80..84].copy_from_slice(&0.5f32.to_le_bytes());
        assert_eq!(wheel_placements(&b), None);
    }

    #[test]
    fn engine_layout_and_torque_curve() {
        let mut b = vec![0u8; Engine::LEN];
        let put = |b: &mut Vec<u8>, o: usize, v: f32| b[o..o + 4].copy_from_slice(&v.to_le_bytes());
        // gear ratios: block at 0x50 = gears 0..2 (reverse, 1st, 2nd), 0x40 = gears 3..5
        for (i, v) in [-1.4f32, 3.21, 1.93].iter().enumerate() {
            put(&mut b, 0x50 + i * 4, *v);
        }
        for (i, v) in [1.3f32, 1.0, 0.75].iter().enumerate() {
            put(&mut b, 0x40 + i * 4, *v);
        }
        put(&mut b, 0x64, 4400.0);
        put(&mut b, 0x68, 400.0);
        put(&mut b, 0x6C, 7000.0);
        put(&mut b, 0x84, 0.5);
        put(&mut b, 0x8C, 2.9);
        let e = Engine::from_layout(&b).unwrap();
        assert_eq!(e.gear_ratios, [-1.4, 3.21, 1.93, 1.3, 1.0, 0.75]);
        assert_eq!((e.max_rpm, e.differential), (7000.0, 2.9));
        // torque: 200 at idle-ish, peaks near MaxTorque around the fall-off RPM, zero at 2x
        assert!((e.torque_at(0.0) - 200.0).abs() < 1e-3);
        let peak = e.torque_at(4400.0);
        assert!(peak > 400.0 && peak < 500.0, "{peak}");
        assert_eq!(e.torque_at(8800.0), 0.0);
        assert!(Engine::from_layout(&b[..0x80]).is_none());
    }

    #[test]
    fn grip_curve_is_piecewise_linear_and_odd() {
        // CARBB1GT rear lateral curve: peak slip 0.4 -> coefficient 1.8, floor slip 3 -> 1.3
        let c = GripCurve { peak_slip: 0.4, floor_slip: 3.0, peak_coefficient: 1.8, fall_coefficient: 1.3 };
        assert_eq!(c.coefficient(0.0), 0.0);
        assert!((c.coefficient(0.2) - 0.9).abs() < 1e-6); // halfway up the rise
        assert!((c.coefficient(0.4) - 1.8).abs() < 1e-6);
        assert!((c.coefficient(1.7) - 1.55).abs() < 1e-5); // halfway down the fall
        assert!((c.coefficient(3.0) - 1.3).abs() < 1e-6);
        assert_eq!(c.coefficient(10.0), 1.3);
        assert_eq!(c.coefficient(-0.2), -c.coefficient(0.2));
    }

    #[test]
    fn record_named_access() {
        let mut data = vec![0u8; schema::STEERING_SIZE];
        let put = |d: &mut Vec<u8>, o: usize, v: f32| d[o..o + 4].copy_from_slice(&v.to_le_bytes());
        put(&mut data, 0x14, 12.0); // MaxAngle
        put(&mut data, 0x10, 1.2); // MinAngle
        let r = Record::new(schema::STEERING, &data);
        assert_eq!(r.get("MaxAngle"), Some(12.0));
        assert_eq!(r.get("MinAngle"), Some(1.2));
        assert_eq!(r.get("NoSuchField"), None);
        assert!(r.iter().any(|(n, _)| n == "SpeedForMaxAngle"));
        // vectors are not floats and vice versa
        let e = Record::new(schema::ENGINE, &vec![0u8; schema::ENGINE_SIZE]);
        assert!(e.get("GearRatios1").is_none() && e.vec3("GearRatios1").is_some());
    }
}

/// The 34 boost tuning values of a `boostparamsasset` collection (BoostBurnout2/3/5 each read their own: the
/// collection keyed by the hash of "576005", "576011" and "576013"). Offsets are the generated class's.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct BoostMeterParams {
    pub traffic_check: f32,
    pub trading_paint_earning: f32,
    pub takedown_earning: f32,
    pub tailgating_earning: f32,
    pub stunt_smash_earning: f32,
    pub stunt_jump_earning: f32,
    pub stunt_billboard_earning: f32,
    pub speed_for_min_earning: f32,
    pub speed_for_max_earning: f32,
    pub slam_earning: f32,
    pub shunt_earning: f32,
    pub rubbing_earning: f32,
    pub on_wrecked: f32,
    pub on_coming: f32,
    pub nudge_earning: f32,
    pub near_miss_boost_earning: f32,
    pub max_speed_boost_modifier: f32,
    pub handbrake_360_earning: f32,
    pub handbrake_180_earning: f32,
    pub grinding_earning: f32,
    pub fakie_landing: f32,
    pub drift_earning: f32,
    pub crash_escape_boost_earning: f32,
    pub combo_modifier: f32,
    pub clean_landing: f32,
    pub burn_rate_boost: f32,
    pub boost_spin_increase: f32,
    pub boost_slam_strength: f32,
    pub boost_chain_min: f32,
    pub boost_chain_bonus: f32,
    pub being_slammed: f32,
    pub barrel_roll_earning: f32,
    pub air_spin_earning: f32,
    pub air_earning: f32,
}

/// Class key of `boostparamsasset`.
pub const CLASS_BOOST_PARAMS: u64 = 0xDA21_657C_4894_3FAC;

/// Read the boost tuning collection with `collection_key` from a vault (the game ships three in `WORLDVAULT.BIN`).
pub fn parse_boost_meter_params(vault_main: &[u8], collection_key: u64) -> Option<BoostMeterParams> {
    let v = attrib_sys::Vault::parse(vault_main).ok()?;
    let c = v.find(collection_key).filter(|c| c.class == CLASS_BOOST_PARAMS)?;
    let d = v.layout(c, 0x88)?;
    let f = |o: usize| d.get(o..o + 4).map(|b| f32::from_le_bytes(b.try_into().unwrap()));
    let int = |o: usize| d.get(o..o + 4).map(|b| i32::from_le_bytes(b.try_into().unwrap()) as f32);
    Some(BoostMeterParams {
        traffic_check: f(0x00)?,
        trading_paint_earning: f(0x04)?,
        takedown_earning: f(0x08)?,
        tailgating_earning: f(0x0C)?,
        stunt_smash_earning: f(0x10)?,
        stunt_jump_earning: f(0x14)?,
        stunt_billboard_earning: f(0x18)?,
        speed_for_min_earning: int(0x1C)?,
        speed_for_max_earning: int(0x20)?,
        slam_earning: f(0x24)?,
        shunt_earning: f(0x28)?,
        rubbing_earning: f(0x2C)?,
        on_wrecked: f(0x30)?,
        on_coming: f(0x34)?,
        nudge_earning: f(0x38)?,
        near_miss_boost_earning: f(0x3C)?,
        max_speed_boost_modifier: f(0x40)?,
        handbrake_360_earning: f(0x44)?,
        handbrake_180_earning: f(0x48)?,
        grinding_earning: f(0x4C)?,
        fakie_landing: f(0x50)?,
        drift_earning: f(0x54)?,
        crash_escape_boost_earning: f(0x58)?,
        combo_modifier: f(0x5C)?,
        clean_landing: f(0x60)?,
        burn_rate_boost: f(0x64)?,
        boost_spin_increase: f(0x68)?,
        boost_slam_strength: f(0x6C)?,
        boost_chain_min: f(0x70)?,
        boost_chain_bonus: f(0x74)?,
        being_slammed: f(0x78)?,
        barrel_roll_earning: f(0x7C)?,
        air_spin_earning: f(0x80)?,
        air_earning: f(0x84)?,
    })
}

/// One of a surface's two tyre-smoke layers (`visualfxsurface` +0x20.. and +0x34..): the skid factor it starts at, the
/// simple-particle array it throws, how many puffs a metre, and the backward and spin scales.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct SmokeLayerFx {
    pub enabled: bool,
    pub skid_start: f32,
    pub particle_type: u32,
    pub per_metre: f32,
    pub backward: f32,
    pub angular_scale: f32,
}

/// What a surface does to the tyre marks that cross it (`visualfxsurface`): the colour a mark starts and ends with
/// (RGBA, alpha 1 to 0 over its life), the skid factor needed to leave one, whether marks are laid at all and the mark
/// type.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfaceFx {
    pub start: [f32; 4],
    pub end: [f32; 4],
    pub skid_threshold: f32,
    pub skid_enabled: bool,
    pub skid_type: i16,
    /// Whether crash sparks fly off this surface (`visualfxsurface` +0x4F).
    pub sparks_enabled: bool,
    /// How much a scraping car grinds sparks off it (+0x50); 0 for none.
    pub grinding_scale: f32,
    /// How many sparks a landing or hit throws (+0x54).
    pub spark_scale: f32,
    /// The two tyre-smoke layers (enabled by +0x4C and +0x4D).
    pub smoke: [SmokeLayerFx; 2],
}

/// Class key of `surfacelist` (the list a collision tag's surface id indexes) and of its `Surfaces` attribute.
pub mod surface_physics;

pub const CLASS_SURFACE_LIST: u64 = 0x42C2_5F49_85B5_C4F4;
pub const SURFACES_ATTRIBUTE: u64 = 0x0ADC_E56E_F3DA_7F1F;

/// The mark settings of every surface id of the game's surface list (`SURFACELIST.BIN`): the list names a surface
/// collection per id, each of which refers to a `visualfxsurface` collection (at +0x10 of its layout: class, key).
/// `None` for an id whose records are missing.
pub fn parse_surface_fx(vault_main: &[u8]) -> Vec<Option<SurfaceFx>> {
    let Ok(v) = attrib_sys::Vault::parse(vault_main) else { return Vec::new() };
    let Some(list) = v.find_class(CLASS_SURFACE_LIST) else { return Vec::new() };
    let Some(e) = list.entries.iter().find(|e| e.key == SURFACES_ATTRIBUTE) else { return Vec::new() };
    let Some(at) = e.bin.map(|b| b as usize) else { return Vec::new() };
    let Some(head) = v.bin(at, 8) else { return Vec::new() };
    let count = u16::from_le_bytes([head[2], head[3]]) as usize;
    let size = u32::from_le_bytes(head[4..8].try_into().unwrap()) as usize;
    if size < 16 {
        return Vec::new();
    }
    let f = |d: &[u8], o: usize| f32::from_le_bytes(d[o..o + 4].try_into().unwrap());
    (0..count)
        .map(|i| {
            let r = v.bin(at + 8 + i * size, 16)?;
            let surface = v.find(u64::from_le_bytes(r[8..16].try_into().ok()?))?;
            let layout = v.layout(surface, 0x20)?;
            let vfx = v.find(u64::from_le_bytes(layout[0x18..0x20].try_into().ok()?))?;
            let d = v.layout(vfx, 0x60)?;
            Some(SurfaceFx {
                start: [f(d, 0), f(d, 4), f(d, 8), f(d, 12)],
                end: [f(d, 16), f(d, 20), f(d, 24), f(d, 28)],
                skid_threshold: f(d, 0x48),
                skid_enabled: d[0x4E] != 0,
                skid_type: i16::from_le_bytes([d[0x58], d[0x59]]),
                sparks_enabled: d[0x4F] != 0,
                grinding_scale: f(d, 0x50),
                spark_scale: f(d, 0x54),
                smoke: [
                    SmokeLayerFx { enabled: d[0x4C] != 0, skid_start: f(d, 0x20), particle_type: u32::from_le_bytes(d[0x24..0x28].try_into().unwrap()), per_metre: f(d, 0x28), backward: f(d, 0x2C), angular_scale: f(d, 0x30) },
                    SmokeLayerFx { enabled: d[0x4D] != 0, skid_start: f(d, 0x34), particle_type: u32::from_le_bytes(d[0x38..0x3C].try_into().unwrap()), per_metre: f(d, 0x3C), backward: f(d, 0x40), angular_scale: f(d, 0x44) },
                ],
            })
        })
        .collect()
}


#[cfg(test)]
mod wheel_graphics_tests {
    use super::*;
    #[test]
    fn model_import_slots_choose_the_rim_and_optional_caliper_not_resource_id_order() {
        let main = [1u8, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0];
        assert_eq!(wheel_graphics_models(&main, &[(0x10, 8), (0x20, 4)]), Some((0x20, Some(0x10))));
        assert_eq!(wheel_graphics_models(&main, &[(0x20, 4)]), Some((0x20, None)));
        assert_eq!(wheel_graphics_models(&main, &[(0x10, 8)]), None);
        assert_eq!(wheel_graphics_models(&[], &[(0x20, 4)]), None);
    }
}

#[derive(Clone,Copy,Debug)]
pub struct SurfaceAudio {pub road_loop:i16,pub volume:f32,pub envelope:f32,pub decay:f32,pub attack:f32}
/// PC serialized surface AudioSurface RefSpec at0x70, key at0x78 (checked installed data).
pub fn parse_surface_audio(data:&[u8])->Vec<Option<SurfaceAudio>>{
    let Ok(v)=attrib_sys::Vault::parse(data)else{return Vec::new()};
    let Some(list)=v.find_class(CLASS_SURFACE_LIST)else{return Vec::new()};
    let Some(entry)=list.entries.iter().find(|e|e.key==SURFACES_ATTRIBUTE)else{return Vec::new()};
    let Some(at)=entry.bin.map(|i|i as usize)else{return Vec::new()};let Some(head)=v.bin(at,8)else{return Vec::new()};
    let count=u16::from_le_bytes([head[2],head[3]])as usize;let size=u32::from_le_bytes(head[4..8].try_into().unwrap())as usize;
    if size<16||count>256{return Vec::new()};
    (0..count).map(|i|{let reference=v.bin(at+8+i*size,16)?;let surface=v.find(u64::from_le_bytes(reference[8..16].try_into().ok()?))?;
        let layout=v.layout(surface,0x80)?;let audio=v.find(u64::from_le_bytes(layout[0x78..0x80].try_into().ok()?))?;
        if audio.class!=0x64F8A2D1237050D1{return None;}let layout=v.layout(audio,32)?;
        let f=|at|f32::from_le_bytes(layout[at..at+4].try_into().unwrap());
        Some(SurfaceAudio{road_loop:i16::from_le_bytes(layout[30..32].try_into().ok()?),volume:f(0),envelope:f(8),decay:f(12),attack:f(16)})
    }).collect()
}
