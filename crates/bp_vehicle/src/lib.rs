//! Vehicle-level data: vehicle ids, the vehicle list (type 0x10005), wheel
//! selection and wheel hub positions. Evidence: research/formats/vehicle.md.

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

// ---------------------------------------------------------------- handling (AttribSys)

/// Class key of the per-vehicle handling hub (hash of "physicsvehiclehandling").
pub const CLASS_HANDLING: u64 = 0x9661_2139_7B50_2EED;

/// Sizes in bytes of the packed layout of each sub-record (from the class definitions).
const SIZES: [(&str, usize); 8] = [
    ("suspension", 0x34),
    ("steering", 0x38),
    ("engine", 0x90),
    ("drift", 0xA0),
    ("collision", 0x10),
    ("boost", 0x40),
    ("bodyroll", 0x28),
    ("base", 0x140),
];

/// Engine and gearbox tuning. Layout CONFIRMED: byte offsets are documented for the game's
/// own loader and the decoded values are physically consistent on all 451 cars (max RPM
/// 3450..12000, differential 2.1..6.0, reverse ratio negative then decreasing forward ratios).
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

/// Per-vehicle handling record. Only `engine` and `mass` are decoded with confidence;
/// everything else is exposed as raw floats in class-layout order (field names UNKNOWN).
#[derive(Debug, Clone)]
pub struct Handling {
    pub engine: Engine,
    /// Base-record byte 0x104. LIKELY: 380..15000 across the roster, median 1587.
    pub mass: f32,
    /// Base-record byte 0xA8. UNCONFIRMED guess for the top speed (70..201, unit unknown).
    pub top_speed_guess: f32,
    pub suspension: Vec<f32>,
    pub steering: Vec<f32>,
    pub drift: Vec<f32>,
    pub collision: Vec<f32>,
    pub boost: Vec<f32>,
    pub bodyroll: Vec<f32>,
    /// Base record: wheel/tyre/grip/drag tuning. Front tyre block bytes 0x64..0x9C and
    /// rear tyre block 0xCC..0x104 (14 floats each) by inspection.
    pub base: Vec<f32>,
}

fn floats(b: &[u8]) -> Vec<f32> {
    b.chunks_exact(4).map(|c| f32::from_le_bytes(c.try_into().unwrap())).collect()
}

/// Read a vehicle's handling from its attribute vault (resource type 0x1C in `VEH_*_AT.BIN`).
pub fn parse_handling(vault_main: &[u8]) -> Option<Handling> {
    let v = attrib_sys::Vault::parse(vault_main).ok()?;
    let hub = v.find_class(CLASS_HANDLING)?;
    let hub_data = v.layout(hub, 0xC0)?;
    // RefSpec { u64 class, u64 collection key, u32 ptr, u32 pad } x 8, in class order:
    // suspension, steering, engine, drift, collision, boost, bodyroll, base.
    let mut recs: Vec<Vec<u8>> = Vec::new();
    for (i, (_, size)) in SIZES.iter().enumerate() {
        let key = u64::from_le_bytes(hub_data.get(i * 24 + 8..i * 24 + 16)?.try_into().ok()?);
        let c = v.find(key)?;
        recs.push(v.layout(c, *size)?.to_vec());
    }
    let base = floats(&recs[7]);
    Some(Handling {
        engine: Engine::from_layout(&recs[2])?,
        mass: *base.get(0x104 / 4)?,
        top_speed_guess: *base.get(0xA8 / 4)?,
        suspension: floats(&recs[0]),
        steering: floats(&recs[1]),
        drift: floats(&recs[3]),
        collision: floats(&recs[4]),
        boost: floats(&recs[5]),
        bodyroll: floats(&recs[6]),
        base,
    })
}

#[cfg(test)]
mod tests {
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
}
