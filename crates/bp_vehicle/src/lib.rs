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

/// Wheel placements from the vehicle attribute block (`_AT.BIN`, type 0x1001c):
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
}
