//! Evaluation of an ICE take at a playback parameter (0..1 over the take's length).
//!
//! Per channel the take is cut into intervals between keys. Key elements (eye, look, lens, ...)
//! follow a cubic Hermite curve across the current interval whose end slopes come from the
//! neighbouring intervals (weighted by interval size) and are scaled by the tangent elements;
//! elements flagged linear use the plain difference. Interval elements (spaces, cubic flags,
//! shake type, assembly data ...) are simply the value of the current interval. A take may be an
//! *assembly* that plays a sub-take for part of its length; the sub-take then supplies every
//! channel the assembly itself has no data for. Behaviour follows the original runtime.

use crate::{el, Kind, Take, TakeTable, DESCS, FIRST_INTERVAL_ELEMENT, NUM_CHANNELS, NUM_ELEMENTS};

/// The assembly channel and the elements it carries.
const ASSEMBLY_CHANNEL: usize = 10;
const EPS: f32 = 1.0e-5;

/// (cubic/linear selector element, tangent scale element) per key element; -1 = always cubic /
/// unscaled, -2 = always linear.
const fn curve_flags(element: usize) -> (i32, i32) {
    match element {
        0..=2 | 6 | 9 => (28, 7),
        3..=5 => (29, 8),
        12..=15 => (38, 16),
        10 | 11 | 19 | 20 => (-2, -1),
        _ => (-1, -1),
    }
}

/// All element values at one instant.
#[derive(Debug, Clone)]
pub struct Sample {
    vals: [f32; NUM_ELEMENTS],
    /// The sub-take (if any) changed this step.
    pub new_sub_take: bool,
}

impl Default for Sample {
    fn default() -> Self {
        Sample { vals: [0.0; NUM_ELEMENTS], new_sub_take: false }
    }
}

impl Sample {
    pub fn f(&self, element: usize) -> f32 {
        self.vals[element]
    }
    pub fn i(&self, element: usize) -> i32 {
        self.vals[element] as i32
    }
    /// Overwrites one element (for tools and tests that build a sample by hand).
    pub fn set(&mut self, element: usize, value: f32) {
        self.vals[element] = value;
    }
}

fn round_half_up(v: f32) -> f32 {
    (v + 0.5).floor()
}

/// The first key of `interval` (interval 0 starts at key 0; the last at the second-to-last key).
fn bracket_key(t: &Take, ch: usize, interval: usize) -> usize {
    if interval == 0 {
        0
    } else if interval + 1 < t.num_intervals(ch) {
        t.key_indices(ch).get(interval - 1).copied().unwrap_or(0) as usize
    } else {
        t.num_keys(ch).saturating_sub(2)
    }
}

/// Parameter at the start of an interval boundary: boundary 0 is 0.0, past the last is 1.0.
fn boundary(params: &[f32], intervals: usize, i: usize) -> f32 {
    if i == 0 {
        0.0
    } else if i >= intervals {
        1.0
    } else {
        params.get(i - 1).copied().unwrap_or(1.0)
    }
}

/// Slope at one end of `interval` for `element`, for the Hermite curve.
fn slope(t: &Take, params: &[f32], keys: &[u16], element: usize, ch: usize, interval: usize, side: usize, delta: f32) -> f32 {
    let (cubic_sel, tangent_el) = curve_flags(element);
    let mut gate = cubic_sel != -2;
    if gate && (0..=0x2f).contains(&cubic_sel) {
        gate = t.int(cubic_sel as usize, interval) != 0;
    }
    if !gate {
        return delta;
    }
    let n_int = t.num_intervals(ch);
    let n_keys = t.num_keys(ch);
    let key_of = |i: i64| -> i64 {
        if i == 0 {
            0
        } else if (i + 1) < n_int as i64 {
            keys.get((i - 1) as usize).copied().unwrap_or(0) as i64
        } else {
            n_keys as i64 - 2
        }
    };
    let step: i64 = if side == 0 { -1 } else { 1 };
    let key_here = key_of(interval as i64);
    let sample_key = key_here + side as i64;
    let neighbour = interval as i64 + step;
    let key_neighbour = key_of(neighbour);
    let last_interval = n_int as i64 - 1;
    let mut in_range = true;
    if last_interval >= 0 {
        let clamped = neighbour.clamp(0, last_interval);
        if neighbour != clamped || (sample_key as u16) != (((side as i64 ^ 1) + key_neighbour) as u16) {
            in_range = false;
        }
    }
    let mut s = delta;
    if in_range {
        let val_next = t.float(element, (key_neighbour + 1) as usize);
        let val_prev = t.float(element, key_neighbour as usize);
        let size = |i: i64| boundary(params, n_int, (i + 1) as usize) - boundary(params, n_int, i as usize);
        let size_this = size(interval as i64);
        let size_other = size(neighbour);
        let mut weight = 1.0;
        let mut ratio = 0.0;
        let sum = size_this + size_other;
        if sum > EPS {
            ratio = size_other / sum;
            weight = 1.0 - ratio;
        }
        if size_other > EPS {
            weight *= size_this / size_other;
        }
        s = (val_next - val_prev) * weight + ratio * delta;
    }
    let mut scale = 1.0;
    if (0..=0x2f).contains(&tangent_el) {
        scale = t.float(tangent_el as usize, sample_key.max(0) as usize);
    }
    s * scale
}

/// Evaluate one channel of `data` at `param` into `out`.
fn eval_channel(data: &Take, ch: usize, param: f32, out: &mut Sample) {
    let n_int = data.num_intervals(ch);
    let params = data.parameters(ch);
    let keys = data.key_indices(ch);
    if n_int == 0 {
        for e in 0..FIRST_INTERVAL_ELEMENT {
            if DESCS[e].channel == ch {
                out.vals[e] = DESCS[e].default;
            }
        }
        return;
    }
    // the interval holding `param`
    let mut interval = 0usize;
    while interval + 1 < n_int && param >= boundary(&params, n_int, interval + 1) {
        interval += 1;
    }
    let start = boundary(&params, n_int, interval);
    let end = boundary(&params, n_int, interval + 1);
    let pos = if end - start > 0.0 { (param - start) / (end - start) } else { 0.0 };
    let key0 = bracket_key(data, ch, interval);
    for e in 0..NUM_ELEMENTS {
        if DESCS[e].channel != ch {
            continue;
        }
        if e >= FIRST_INTERVAL_ELEMENT {
            out.vals[e] = data.value(e, interval).map_or(0.0, |v| v.f32());
            continue;
        }
        let v0 = data.float(e, key0);
        let v1 = data.float(e, key0 + 1);
        let delta = v1 - v0;
        let s_in = slope(data, &params, &keys, e, ch, interval, 0, delta);
        let s_out = slope(data, &params, &keys, e, ch, interval, 1, delta);
        let c0 = -((delta * 2.0) - (s_in + s_out));
        let c1 = -((s_in * 2.0) - ((delta * 3.0) - s_out));
        let value = ((c0 * pos + c1) * pos + s_in) * pos + v0;
        out.vals[e] = match DESCS[e].kind {
            Kind::Fixed | Kind::Float => value,
            _ => round_half_up(value),
        };
    }
}

impl TakeTable {
    /// All element values of `take` at playback parameter `param` (0..1).
    pub fn sample(&self, take: &Take, param: f32) -> Sample {
        let param = param.clamp(0.0, 1.0);
        let mut out = Sample::default();
        if take.num_intervals(ASSEMBLY_CHANNEL) == 0 {
            for ch in 0..NUM_CHANNELS {
                eval_channel(take, ch, param, &mut out);
            }
            return out;
        }
        // assembly: pick the segment, then the sub-take that fills the channels the assembly lacks
        eval_channel(take, ASSEMBLY_CHANNEL, param, &mut out);
        if out.i(el::CONTAINS_SUBTAKE) == 0 {
            out.vals[el::SHAKE_AMPLITUDE] = 0.0;
            out.vals[el::SHAKE_FREQUENCY] = 0.0;
            return out;
        }
        let sub = self.get(out.i(el::TAKE_NUMBER));
        let mut sub_param = param;
        if let Some(sub) = sub {
            let params = take.parameters(ASSEMBLY_CHANNEL);
            let n = take.num_intervals(ASSEMBLY_CHANNEL);
            let mut interval = 0;
            while interval + 1 < n && param >= boundary(&params, n, interval + 1) {
                interval += 1;
            }
            let segment_start = boundary(&params, n, interval);
            let scale = if sub.length > 0.0 { take.length / sub.length } else { 1.0 };
            sub_param = (param - segment_start) * scale + out.f(el::TAKE_START);
        }
        let sub_param = sub_param.clamp(0.0, 1.0);
        for ch in 0..NUM_CHANNELS {
            if ch == ASSEMBLY_CHANNEL {
                continue;
            }
            match sub {
                Some(sub) if take.num_intervals(ch) == 0 => eval_channel(sub, ch, sub_param, &mut out),
                _ => eval_channel(take, ch, param, &mut out),
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn curve_flags_follow_the_element_table() {
        assert_eq!(curve_flags(el::EYE_X), (28, 7));
        assert_eq!(curve_flags(el::LOOK_Z), (29, 8));
        assert_eq!(curve_flags(el::LENS_LENGTH), (28, 7));
        assert_eq!(curve_flags(el::TIME_SCALE), (-2, -1));
        assert_eq!(curve_flags(el::SHAKE_QUAT_X), (-1, -1));
    }

    #[test]
    fn boundaries_clamp_to_zero_and_one() {
        let p = [0.25, 0.5];
        assert_eq!(boundary(&p, 3, 0), 0.0);
        assert_eq!(boundary(&p, 3, 1), 0.25);
        assert_eq!(boundary(&p, 3, 2), 0.5);
        assert_eq!(boundary(&p, 3, 3), 1.0);
    }
}
