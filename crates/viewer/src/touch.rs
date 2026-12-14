//! On-screen driving controls for touch screens: steering left/right and compact turn-signal pills
//! on the left; gas, brake/reverse, handbrake, boost, speedbreaker, and camera toggle on the right.
//! Each finger is tracked independently and may slide smoothly between driving pads (e.g. rolling
//! from left to right steering without lifting). Rendered as crisp anti-aliased smoked-glass vector
//! HUD shapes over the finished picture.

use renderer::hud::{HudQuad, HudShape};
use std::collections::{HashMap, VecDeque};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Button {
    Left,
    Right,
    Gas,
    Brake,
    Boost,
    Handbrake,
    Speedbreaker,
    Camera,
    SignalLeft,
    SignalRight,
}

const BUTTONS: [Button; 10] = [
    Button::Left,
    Button::Right,
    Button::Gas,
    Button::Brake,
    Button::Boost,
    Button::Handbrake,
    Button::Speedbreaker,
    Button::Camera,
    Button::SignalLeft,
    Button::SignalRight,
];

/// The pointer id a held left mouse button is tracked under (desktop testing with `--touch`).
pub const MOUSE: u64 = u64::MAX;

/// Phase of one touch point, as the window reports it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Phase {
    Down,
    Move,
    Up,
}

/// Live vehicle state reflected on the touch controls (charge rings, blinking turn signals, etc.).
#[derive(Debug, Clone, Copy, Default)]
pub struct TouchHudState {
    /// Boost fraction in `0..=1`.
    pub boost_fraction: f32,
    /// Active boost colour family: 0 speed/danger (orange), 1 aggression (red), 2 stunt (green).
    pub boost_type: usize,
    /// True while the player is actively boosting.
    pub boosting: bool,
    /// True when the boost bar is full / chained.
    pub boost_full: bool,
    /// Speedbreaker charge in `0..=1`.
    pub speedbreaker_charge: f32,
    /// True while speedbreaker slow-motion is active.
    pub speedbreaker_active: bool,
    /// True when the bumper camera is currently selected.
    pub bumper_camera: bool,
    /// Active turn signal highlight (left, right).
    pub signal_left_lit: bool,
    pub signal_right_lit: bool,
    /// Animation clock in seconds.
    pub time: f32,
}

#[derive(Default)]
pub struct TouchControls {
    /// Draw the buttons (set by `--touch`, on Android, or by the first touch the window sees).
    pub visible: bool,
    /// The button under each finger that is down (None: on the screen but outside every button).
    fingers: HashMap<u64, Option<Button>>,
    signal_presses: VecDeque<Button>,
}

/// Whether `b` is a continuous driving hold control (fingers may slide onto/between these).
fn is_slideable(b: Button) -> bool {
    matches!(
        b,
        Button::Left
            | Button::Right
            | Button::Gas
            | Button::Brake
            | Button::Boost
            | Button::Handbrake
    )
}

/// The button's rectangle in screen proportions (x0, y0, x1, y1; y down). Horizontal sizes are in
/// units of the screen height so buttons keep crisp, consistent proportions across 4:3, 16:9 and
/// ultra-wide phone displays (`aspect` is width over height).
fn rect(b: Button, aspect: f32) -> [f32; 4] {
    let a = aspect.max(0.5);
    // (from_right, near_edge_h, width_h, y0, y1)
    let (from_right, near, w, y0, y1) = match b {
        // Left thumb cluster: wide ergonomic steering pads + compact turn-signal pills tucked above
        Button::SignalLeft => (false, 0.055, 0.125, 0.575, 0.640),
        Button::SignalRight => (false, 0.205, 0.125, 0.575, 0.640),
        Button::Left => (false, 0.055, 0.270, 0.680, 0.910),
        Button::Right => (false, 0.365, 0.270, 0.680, 0.910),
        // Right thumb cluster: pedals along the bottom, circular Boost & Handbrake above,
        // compact Speedbreaker & Camera pills up the right edge
        Button::Gas => (true, 0.055, 0.250, 0.590, 0.910),
        Button::Brake => (true, 0.345, 0.220, 0.700, 0.910),
        Button::Boost => (true, 0.080, 0.200, 0.345, 0.545),
        Button::Handbrake => (true, 0.375, 0.155, 0.505, 0.660),
        Button::Speedbreaker => (true, 0.065, 0.130, 0.165, 0.295),
        Button::Camera => (true, 0.055, 0.145, 0.032, 0.112),
    };
    let (lo, hi) = (near / a, (near + w) / a);
    if from_right {
        [1.0 - hi, y0, 1.0 - lo, y1]
    } else {
        [lo, y0, hi, y1]
    }
}

/// The button at a point in screen proportions; a small forgiving margin makes thumb presses reliable.
fn hit(x: f32, y: f32, aspect: f32) -> Option<Button> {
    let a = aspect.max(0.5);
    let m = 0.015;
    BUTTONS.into_iter().find(|&b| {
        let [x0, y0, x1, y1] = rect(b, a);
        x >= x0 - m / a && x <= x1 + m / a && y >= y0 - m && y <= y1 + m
    })
}

impl TouchControls {
    pub fn new(visible: bool) -> Self {
        TouchControls {
            visible,
            fingers: HashMap::new(),
            signal_presses: VecDeque::new(),
        }
    }

    /// A finger at `(x, y)` in screen proportions. Returns whether it is on a button (so the caller
    /// does not also treat it as a camera drag).
    pub fn touch(&mut self, id: u64, phase: Phase, x: f32, y: f32, aspect: f32) -> bool {
        match phase {
            Phase::Down | Phase::Move => {
                if phase == Phase::Move && !self.fingers.contains_key(&id) {
                    return false;
                }
                let prev = self.fingers.get(&id).copied().flatten();
                let mut b = hit(x, y, aspect);
                // On Move, avoid accidentally sliding off a driving pad onto a utility toggle.
                if phase == Phase::Move && b != prev && b.is_some_and(|btn| !is_slideable(btn)) {
                    b = None;
                }
                if matches!(b, Some(Button::SignalLeft | Button::SignalRight))
                    && prev != b
                    && !self.fingers.values().any(|&held| held == b)
                    && self.signal_presses.len() < 16
                {
                    self.signal_presses.push_back(b.unwrap());
                }
                self.fingers.insert(id, b);
                b.is_some()
            }
            Phase::Up => self.fingers.remove(&id).flatten().is_some(),
        }
    }

    /// Consume tap edges for turn-signal pills, including a quick press/release between frames.
    pub fn take_signal_press(&mut self) -> Option<Button> {
        self.signal_presses.pop_front()
    }

    pub fn is_tracking(&self, id: u64) -> bool {
        self.fingers.contains_key(&id)
    }

    pub fn held(&self, b: Button) -> bool {
        self.fingers.values().any(|&f| f == Some(b))
    }

    /// Lift every finger (the window lost focus or the app was paused).
    pub fn release_all(&mut self) {
        self.fingers.clear();
        self.signal_presses.clear();
    }

    /// Legacy flat-quad representation (delegates to minimal rectangles for callers that only use `HudQuad`).
    pub fn quads(&self, aspect: f32) -> Vec<HudQuad> {
        if !self.visible {
            return Vec::new();
        }
        BUTTONS
            .into_iter()
            .map(|b| {
                let [x0, y0, x1, y1] = rect(b, aspect);
                HudQuad::flat(x0, y0, x1, y1, [0.05, 0.08, 0.12, 0.45])
            })
            .collect()
    }

    /// Crisp anti-aliased smoked-glass touch controls for the vector HUD pass.
    pub fn shapes(&self, aspect: f32, state: &TouchHudState) -> Vec<HudShape> {
        if !self.visible {
            return Vec::new();
        }
        let a = aspect.max(0.5);
        let mut out = Vec::with_capacity(96);

        for b in BUTTONS {
            let r = rect(b, a);
            let [x0, y0, x1, y1] = r;
            let cx = (x0 + x1) * 0.5;
            let cy = (y0 + y1) * 0.5;
            let h = y1 - y0;
            let down = self.held(b);

            match b {
                Button::Left | Button::Right => {
                    let accent = if down {
                        [0.35, 0.90, 1.0, 0.96]
                    } else {
                        [0.78, 0.87, 0.96, 0.34]
                    };
                    draw_glass_pill(
                        &mut out,
                        r,
                        0.042,
                        a,
                        down,
                        [0.24, 0.78, 0.98],
                        accent,
                        0.0055,
                    );
                    let dir = if b == Button::Left { -1.0 } else { 1.0 };
                    let s = h * 0.23;
                    let icon_col = if down {
                        [1.0, 1.0, 1.0, 1.0]
                    } else {
                        [0.92, 0.96, 1.0, 0.86]
                    };
                    draw_chevron_horiz(&mut out, cx + dir * 0.006 / a, cy, s, dir, 0.015, a, icon_col);
                }
                Button::SignalLeft | Button::SignalRight => {
                    let lit = if b == Button::SignalLeft {
                        state.signal_left_lit
                    } else {
                        state.signal_right_lit
                    };
                    let active = down || lit;
                    let accent = if active {
                        [1.0, 0.72, 0.16, 0.94]
                    } else {
                        [0.72, 0.80, 0.88, 0.22]
                    };
                    draw_glass_pill(
                        &mut out,
                        r,
                        h * 0.48,
                        a,
                        active,
                        [1.0, 0.65, 0.12],
                        accent,
                        0.0042,
                    );
                    let dir = if b == Button::SignalLeft { -1.0 } else { 1.0 };
                    let icon_col = if active {
                        [1.0, 0.88, 0.45, 1.0]
                    } else {
                        [0.78, 0.84, 0.90, 0.48]
                    };
                    draw_chevron_horiz(&mut out, cx + dir * 0.003 / a, cy, h * 0.24, dir, 0.0075, a, icon_col);
                }
                Button::Gas => {
                    let accent = if down {
                        [0.32, 0.98, 0.66, 0.98]
                    } else {
                        [0.28, 0.88, 0.58, 0.46]
                    };
                    draw_glass_pill(
                        &mut out,
                        r,
                        0.046,
                        a,
                        down,
                        [0.18, 0.85, 0.52],
                        accent,
                        0.006,
                    );
                    // Subtle pedal grip accents + crisp upward throttle chevron
                    let bar_w = (x1 - x0) * 0.44;
                    let bar_col = if down {
                        [0.55, 1.0, 0.80, 0.85]
                    } else {
                        [0.35, 0.92, 0.64, 0.35]
                    };
                    out.push(HudShape::RoundedRect {
                        x0: cx - bar_w * 0.5,
                        y0: y1 - 0.024,
                        x1: cx + bar_w * 0.5,
                        y1: y1 - 0.015,
                        radius: 0.0045,
                        aspect: a,
                        top: bar_col,
                        bottom: bar_col,
                    });
                    let icon_col = if down {
                        [1.0, 1.0, 1.0, 1.0]
                    } else {
                        [0.92, 0.98, 0.95, 0.88]
                    };
                    draw_chevron_vert(&mut out, cx, cy - 0.022, 0.044, -1.0, 0.014, a, icon_col);
                    draw_chevron_vert(
                        &mut out,
                        cx,
                        cy + 0.036,
                        0.036,
                        -1.0,
                        0.011,
                        a,
                        [icon_col[0], icon_col[1], icon_col[2], icon_col[3] * 0.62],
                    );
                }
                Button::Brake => {
                    let accent = if down {
                        [1.0, 0.34, 0.28, 0.98]
                    } else {
                        [0.95, 0.32, 0.28, 0.46]
                    };
                    draw_glass_pill(
                        &mut out,
                        r,
                        0.042,
                        a,
                        down,
                        [0.92, 0.22, 0.20],
                        accent,
                        0.0055,
                    );
                    let icon_col = if down {
                        [1.0, 1.0, 1.0, 1.0]
                    } else {
                        [0.98, 0.90, 0.90, 0.86]
                    };
                    draw_chevron_vert(&mut out, cx, cy - 0.010, 0.036, 1.0, 0.013, a, icon_col);
                    let sw = 0.042 / a;
                    out.push(HudShape::Capsule {
                        a: [cx - sw, cy + 0.044],
                        b: [cx + sw, cy + 0.044],
                        thickness: 0.011,
                        aspect: a,
                        colour: if down {
                            [1.0, 0.55, 0.48, 1.0]
                        } else {
                            [0.96, 0.38, 0.34, 0.72]
                        },
                    });
                }
                Button::Boost => {
                    let radius = h * 0.5;
                    let boost_rgb = match state.boost_type.min(2) {
                        0 => [1.0, 0.56, 0.14],
                        1 => [1.0, 0.24, 0.18],
                        _ => [0.30, 0.95, 0.42],
                    };
                    let pulse = if state.boost_full || state.boosting {
                        0.5 + 0.5 * (state.time * 8.0).sin()
                    } else {
                        0.0
                    };
                    // Soft ambient halo when full or boosting
                    if state.boost_full || state.boosting || down {
                        out.push(HudShape::Circle {
                            cx,
                            cy,
                            r: radius + 0.010 + 0.005 * pulse,
                            inner_r: radius * 0.84,
                            aspect: a,
                            top: [boost_rgb[0], boost_rgb[1], boost_rgb[2], 0.22 + 0.24 * pulse],
                            bottom: [boost_rgb[0], boost_rgb[1], boost_rgb[2], 0.12 + 0.16 * pulse],
                        });
                    }
                    // Smoked glass disc
                    let fill_top = if down || state.boosting {
                        [boost_rgb[0] * 0.55, boost_rgb[1] * 0.45, boost_rgb[2] * 0.35, 0.78]
                    } else {
                        [0.07, 0.09, 0.13, 0.54]
                    };
                    let fill_bot = if down || state.boosting {
                        [boost_rgb[0] * 0.32, boost_rgb[1] * 0.22, boost_rgb[2] * 0.16, 0.86]
                    } else {
                        [0.02, 0.03, 0.05, 0.68]
                    };
                    out.push(HudShape::Circle {
                        cx,
                        cy,
                        r: radius,
                        inner_r: 0.0,
                        aspect: a,
                        top: fill_top,
                        bottom: fill_bot,
                    });
                    // Track ring + live boost charge arc
                    out.push(HudShape::Circle {
                        cx,
                        cy,
                        r: radius,
                        inner_r: radius - 0.0085,
                        aspect: a,
                        top: [1.0, 1.0, 1.0, 0.14],
                        bottom: [1.0, 1.0, 1.0, 0.10],
                    });
                    let frac = state.boost_fraction.clamp(0.0, 1.0);
                    if frac > 0.01 {
                        out.push(HudShape::Arc {
                            cx,
                            cy,
                            r: radius,
                            inner_r: radius - 0.0095,
                            start_rad: -std::f32::consts::FRAC_PI_2,
                            sweep_rad: frac * std::f32::consts::TAU,
                            aspect: a,
                            top: [
                                (boost_rgb[0] * 1.15).min(1.0),
                                (boost_rgb[1] * 1.15).min(1.0),
                                (boost_rgb[2] * 1.15).min(1.0),
                                0.95,
                            ],
                            bottom: [boost_rgb[0], boost_rgb[1], boost_rgb[2], 0.85],
                        });
                    }
                    // Double upward boost chevrons
                    let icon_col = if down || state.boosting {
                        [1.0, 1.0, 1.0, 1.0]
                    } else if frac > 0.05 {
                        [1.0, 0.93, 0.84, 0.92]
                    } else {
                        [0.72, 0.76, 0.82, 0.45]
                    };
                    draw_chevron_vert(&mut out, cx, cy - 0.021, 0.030, -1.0, 0.0115, a, icon_col);
                    draw_chevron_vert(&mut out, cx, cy + 0.018, 0.030, -1.0, 0.0115, a, icon_col);
                }
                Button::Handbrake => {
                    let radius = h * 0.5;
                    let fill_top = if down {
                        [0.62, 0.22, 0.16, 0.76]
                    } else {
                        [0.07, 0.09, 0.13, 0.48]
                    };
                    let fill_bot = if down {
                        [0.38, 0.10, 0.08, 0.84]
                    } else {
                        [0.02, 0.03, 0.05, 0.62]
                    };
                    out.push(HudShape::Circle {
                        cx,
                        cy,
                        r: radius,
                        inner_r: 0.0,
                        aspect: a,
                        top: fill_top,
                        bottom: fill_bot,
                    });
                    out.push(HudShape::Circle {
                        cx,
                        cy,
                        r: radius,
                        inner_r: radius - 0.006,
                        aspect: a,
                        top: if down {
                            [1.0, 0.50, 0.32, 0.95]
                        } else {
                            [0.82, 0.86, 0.92, 0.34]
                        },
                        bottom: if down {
                            [1.0, 0.36, 0.22, 0.90]
                        } else {
                            [0.68, 0.74, 0.82, 0.26]
                        },
                    });
                    // Brake-drum + shoes icon: inner circle + left/right arcs + vertical drift bar
                    let icon_col = if down {
                        [1.0, 1.0, 1.0, 1.0]
                    } else {
                        [0.90, 0.94, 0.98, 0.80]
                    };
                    let ir = radius * 0.40;
                    out.push(HudShape::Circle {
                        cx,
                        cy,
                        r: ir,
                        inner_r: ir - 0.007,
                        aspect: a,
                        top: icon_col,
                        bottom: icon_col,
                    });
                    // Brake shoe arcs left & right
                    let shoe_r = radius * 0.60;
                    out.push(HudShape::Arc {
                        cx,
                        cy,
                        r: shoe_r,
                        inner_r: shoe_r - 0.0065,
                        start_rad: -0.75,
                        sweep_rad: 1.50,
                        aspect: a,
                        top: icon_col,
                        bottom: icon_col,
                    });
                    out.push(HudShape::Arc {
                        cx,
                        cy,
                        r: shoe_r,
                        inner_r: shoe_r - 0.0065,
                        start_rad: std::f32::consts::PI - 0.75,
                        sweep_rad: 1.50,
                        aspect: a,
                        top: icon_col,
                        bottom: icon_col,
                    });
                    // Center exclamation dot/stem inside the brake ring
                    out.push(HudShape::Capsule {
                        a: [cx, cy - ir * 0.42],
                        b: [cx, cy + ir * 0.14],
                        thickness: 0.007,
                        aspect: a,
                        colour: icon_col,
                    });
                    out.push(HudShape::Circle {
                        cx,
                        cy: cy + ir * 0.46,
                        r: 0.0042,
                        inner_r: 0.0,
                        aspect: a,
                        top: icon_col,
                        bottom: icon_col,
                    });
                }
                Button::Speedbreaker => {
                    let radius = h * 0.5;
                    let active = down || state.speedbreaker_active;
                    let pulse = if state.speedbreaker_active {
                        0.5 + 0.5 * (state.time * 10.0).sin()
                    } else {
                        0.0
                    };
                    if active {
                        out.push(HudShape::Circle {
                            cx,
                            cy,
                            r: radius + 0.008 + 0.004 * pulse,
                            inner_r: radius * 0.82,
                            aspect: a,
                            top: [0.28, 0.82, 1.0, 0.30 + 0.25 * pulse],
                            bottom: [0.16, 0.58, 1.0, 0.16 + 0.18 * pulse],
                        });
                    }
                    out.push(HudShape::Circle {
                        cx,
                        cy,
                        r: radius,
                        inner_r: 0.0,
                        aspect: a,
                        top: if active {
                            [0.14, 0.46, 0.68, 0.78]
                        } else {
                            [0.06, 0.09, 0.14, 0.46]
                        },
                        bottom: if active {
                            [0.06, 0.24, 0.42, 0.86]
                        } else {
                            [0.02, 0.04, 0.07, 0.60]
                        },
                    });
                    out.push(HudShape::Circle {
                        cx,
                        cy,
                        r: radius,
                        inner_r: radius - 0.0065,
                        aspect: a,
                        top: [0.55, 0.85, 1.0, 0.20],
                        bottom: [0.55, 0.85, 1.0, 0.14],
                    });
                    let ch = state.speedbreaker_charge.clamp(0.0, 1.0);
                    if ch > 0.01 {
                        out.push(HudShape::Arc {
                            cx,
                            cy,
                            r: radius,
                            inner_r: radius - 0.007,
                            start_rad: -std::f32::consts::FRAC_PI_2,
                            sweep_rad: ch * std::f32::consts::TAU,
                            aspect: a,
                            top: [0.45, 0.92, 1.0, 0.95],
                            bottom: [0.18, 0.65, 1.0, 0.85],
                        });
                    }
                    // Stylized slow-motion / speedbreaker dial hands icon
                    let icon_col = if active {
                        [1.0, 1.0, 1.0, 1.0]
                    } else if ch > 0.15 {
                        [0.72, 0.94, 1.0, 0.88]
                    } else {
                        [0.65, 0.72, 0.80, 0.42]
                    };
                    let s = radius * 0.42;
                    // Lightning / time-warp chevron bolt
                    out.push(HudShape::Capsule {
                        a: [cx + 0.004 / a, cy - s],
                        b: [cx - 0.010 / a, cy + 0.002],
                        thickness: 0.008,
                        aspect: a,
                        colour: icon_col,
                    });
                    out.push(HudShape::Capsule {
                        a: [cx - 0.010 / a, cy + 0.002],
                        b: [cx + 0.010 / a, cy + 0.002],
                        thickness: 0.008,
                        aspect: a,
                        colour: icon_col,
                    });
                    out.push(HudShape::Capsule {
                        a: [cx + 0.010 / a, cy + 0.002],
                        b: [cx - 0.004 / a, cy + s],
                        thickness: 0.008,
                        aspect: a,
                        colour: icon_col,
                    });
                }
                Button::Camera => {
                    let active = down || state.bumper_camera;
                    let accent = if down {
                        [0.40, 0.92, 1.0, 0.95]
                    } else if state.bumper_camera {
                        [0.35, 0.88, 1.0, 0.60]
                    } else {
                        [0.78, 0.86, 0.94, 0.28]
                    };
                    draw_glass_pill(
                        &mut out,
                        r,
                        h * 0.42,
                        a,
                        down,
                        [0.24, 0.76, 0.96],
                        accent,
                        0.0045,
                    );
                    // Minimal vector camera icon (body + top viewfinder hump + lens ring)
                    let icon_col = if active {
                        [0.95, 0.99, 1.0, 0.96]
                    } else {
                        [0.86, 0.91, 0.96, 0.76]
                    };
                    let bw = 0.025 / a;
                    let bh = 0.015;
                    out.push(HudShape::RoundedStroke {
                        x0: cx - bw,
                        y0: cy - bh + 0.003,
                        x1: cx + bw,
                        y1: cy + bh + 0.003,
                        radius: 0.006,
                        thickness: 0.005,
                        aspect: a,
                        top: icon_col,
                        bottom: icon_col,
                    });
                    // Viewfinder bump
                    out.push(HudShape::Capsule {
                        a: [cx - 0.008 / a, cy - bh - 0.001],
                        b: [cx + 0.008 / a, cy - bh - 0.001],
                        thickness: 0.0055,
                        aspect: a,
                        colour: icon_col,
                    });
                    // Lens circle
                    out.push(HudShape::Circle {
                        cx,
                        cy: cy + 0.003,
                        r: 0.0075,
                        inner_r: 0.0032,
                        aspect: a,
                        top: icon_col,
                        bottom: icon_col,
                    });
                }
            }
        }
        out
    }
}

/// Smoked-glass rounded button with subtle drop shadow, top sheen highlight, and crisp AA border.
#[allow(clippy::too_many_arguments)]
fn draw_glass_pill(
    out: &mut Vec<HudShape>,
    r: [f32; 4],
    radius: f32,
    aspect: f32,
    lit: bool,
    lit_rgb: [f32; 3],
    border_col: [f32; 4],
    border_thick: f32,
) {
    let [x0, y0, x1, y1] = r;
    let h = y1 - y0;
    // Soft shadow beneath the glass
    out.push(HudShape::RoundedRect {
        x0: x0 - 0.002 / aspect,
        y0: y0 + 0.004,
        x1: x1 + 0.002 / aspect,
        y1: y1 + 0.008,
        radius: radius + 0.004,
        aspect,
        top: [0.0, 0.0, 0.0, 0.24],
        bottom: [0.0, 0.0, 0.0, 0.34],
    });
    // Frosted dark glass body (lights up with semantic tint when held/active)
    let (top, bottom) = if lit {
        (
            [lit_rgb[0] * 0.46, lit_rgb[1] * 0.46, lit_rgb[2] * 0.46, 0.72],
            [lit_rgb[0] * 0.24, lit_rgb[1] * 0.24, lit_rgb[2] * 0.24, 0.80],
        )
    } else {
        ([0.07, 0.10, 0.14, 0.42], [0.02, 0.03, 0.06, 0.56])
    };
    out.push(HudShape::RoundedRect {
        x0,
        y0,
        x1,
        y1,
        radius,
        aspect,
        top,
        bottom,
    });
    // Subtle specular top glass reflection
    let inset_x = 0.009 / aspect;
    if x1 - x0 > inset_x * 2.5 && h > 0.05 {
        out.push(HudShape::RoundedRect {
            x0: x0 + inset_x,
            y0: y0 + 0.006,
            x1: x1 - inset_x,
            y1: y0 + h * 0.24,
            radius: (radius * 0.6).min(h * 0.12),
            aspect,
            top: [1.0, 1.0, 1.0, if lit { 0.16 } else { 0.075 }],
            bottom: [1.0, 1.0, 1.0, 0.0],
        });
    }
    // Crisp anti-aliased glass rim
    out.push(HudShape::RoundedStroke {
        x0,
        y0,
        x1,
        y1,
        radius,
        thickness: border_thick,
        aspect,
        top: border_col,
        bottom: [
            border_col[0],
            border_col[1],
            border_col[2],
            border_col[3] * 0.72,
        ],
    });
}

/// Crisp vector chevron pointing left (`dir < 0`) or right (`dir > 0`) built from two capsules.
#[allow(clippy::too_many_arguments)]
fn draw_chevron_horiz(
    out: &mut Vec<HudShape>,
    cx: f32,
    cy: f32,
    size: f32,
    dir: f32,
    thickness: f32,
    aspect: f32,
    colour: [f32; 4],
) {
    let tip = [cx + dir * size * 0.45 / aspect, cy];
    let back_x = cx - dir * size * 0.45 / aspect;
    out.push(HudShape::Capsule {
        a: [back_x, cy - size * 0.85],
        b: tip,
        thickness,
        aspect,
        colour,
    });
    out.push(HudShape::Capsule {
        a: [back_x, cy + size * 0.85],
        b: tip,
        thickness,
        aspect,
        colour,
    });
}

/// Crisp vector chevron pointing up (`dir < 0`) or down (`dir > 0`) built from two capsules.
#[allow(clippy::too_many_arguments)]
fn draw_chevron_vert(
    out: &mut Vec<HudShape>,
    cx: f32,
    cy: f32,
    size: f32,
    dir: f32,
    thickness: f32,
    aspect: f32,
    colour: [f32; 4],
) {
    let tip = [cx, cy + dir * size * 0.45];
    let back_y = cy - dir * size * 0.45;
    let dx = size * 0.85 / aspect;
    out.push(HudShape::Capsule {
        a: [cx - dx, back_y],
        b: tip,
        thickness,
        aspect,
        colour,
    });
    out.push(HudShape::Capsule {
        a: [cx + dx, back_y],
        b: tip,
        thickness,
        aspect,
        colour,
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn signal_taps_survive_release_and_do_not_repeat_while_held() {
        let mut t = TouchControls::default();
        let a = 16.0 / 9.0;
        let [x0, y0, x1, y1] = rect(Button::SignalLeft, a);
        let (x, y) = ((x0 + x1) * 0.5, (y0 + y1) * 0.5);
        t.touch(1, Phase::Down, x, y, a);
        t.touch(1, Phase::Move, x, y, a);
        t.touch(2, Phase::Down, x, y, a);
        t.touch(1, Phase::Up, x, y, a);
        assert_eq!(t.take_signal_press(), Some(Button::SignalLeft));
        assert_eq!(t.take_signal_press(), None);
        t.touch(2, Phase::Up, x, y, a);
        t.touch(3, Phase::Down, x, y, a);
        t.touch(3, Phase::Up, x, y, a);
        assert_eq!(t.take_signal_press(), Some(Button::SignalLeft));
        assert_eq!(t.take_signal_press(), None);
    }

    #[test]
    fn buttons_stay_on_screen_and_apart() {
        for aspect in [16.0 / 9.0, 2800.0 / 1272.0, 4.0 / 3.0] {
            for b in BUTTONS {
                let [x0, y0, x1, y1] = rect(b, aspect);
                assert!(
                    x0 >= 0.0 && x1 <= 1.0 && y0 >= 0.0 && y1 <= 1.0 && x0 < x1 && y0 < y1,
                    "{b:?} {aspect}"
                );
                let (cx, cy) = ((x0 + x1) * 0.5, (y0 + y1) * 0.5);
                assert_eq!(hit(cx, cy, aspect), Some(b), "{b:?} {aspect}");
            }
        }
    }

    #[test]
    fn fingers_are_tracked_separately_and_can_slide_between_buttons() {
        let a = 16.0 / 9.0;
        let centre = |b| {
            let [x0, y0, x1, y1] = rect(b, a);
            ((x0 + x1) * 0.5, (y0 + y1) * 0.5)
        };
        let mut t = TouchControls::default();
        let (lx, ly) = centre(Button::Left);
        let (gx, gy) = centre(Button::Gas);
        assert!(t.touch(1, Phase::Down, lx, ly, a));
        assert!(t.touch(2, Phase::Down, gx, gy, a));
        assert!(t.held(Button::Left) && t.held(Button::Gas));
        let (rx, ry) = centre(Button::Right);
        t.touch(1, Phase::Move, rx, ry, a);
        assert!(!t.held(Button::Left) && t.held(Button::Right) && t.held(Button::Gas));
        t.touch(2, Phase::Up, gx, gy, a);
        assert!(!t.held(Button::Gas));
        // a finger put down off the buttons presses one it slides onto
        assert!(!t.touch(3, Phase::Down, 0.5, 0.1, a));
        assert!(t.touch(3, Phase::Move, gx, gy, a));
        // a move for a finger never put down is ignored
        assert!(!t.touch(9, Phase::Move, gx, gy, a));
    }

    #[test]
    fn shapes_render_cleanly_when_visible() {
        let t = TouchControls::new(true);
        let shapes = t.shapes(
            2800.0 / 1272.0,
            &TouchHudState {
                boost_fraction: 0.75,
                boost_type: 1,
                boosting: true,
                boost_full: false,
                speedbreaker_charge: 0.6,
                speedbreaker_active: false,
                bumper_camera: false,
                signal_left_lit: true,
                signal_right_lit: false,
                time: 1.2,
            },
        );
        assert!(shapes.len() > 40);
    }
}
