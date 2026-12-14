//! The in-game boost gauge: the rectangle, scaling and colours of `BrnGui::BoostBarRenderer`, drawn as flat coloured
//! quads. The game draws it from twelve GUI textures; here the fire (chained boost), the boost flame, the flying chunk
//! after a gain and the shatter after a loss are flat quads driven by the state machine in [`logic::BoostFx`].

use renderer::hud::{HudQuad, HudShape};

#[path = "hud_logic.rs"]
pub mod logic;
pub use logic::BoostFx;
use logic::{shard_alpha, shard_lifetime, SHARDS};

/// The bar's rectangle in screen proportions (`KV4_BOOSTBAR_RECT`: left, top, right, bottom).
const RECT: [f32; 4] = [0.082, 0.86, 0.5, 0.925];
/// One unit of boost is this fraction of the bar's width (`0.0099999998`: a bar of 100 spans the whole rectangle).
const UNIT: f32 = 0.01;
/// Boost per segment of the bar (`UpdateMaxBoost`).
const SEGMENT: f32 = 10.0;

/// The inner and outer colours of each boost type (danger, aggression, stunt), HDR as the game keeps them.
const COLOURS: [([f32; 3], [f32; 3]); 3] = [
    ([1.125, 0.25, 0.0], [2.0, 1.625, 1.2]),
    ([2.0, 0.125, 0.15], [2.0, 0.55, 0.025]),
    ([0.375, 0.95, 0.3], [0.925, 0.575, 0.575]),
];

/// An HDR colour as a display colour.
fn display(c: [f32; 3], scale: f32) -> [f32; 3] {
    [
        (c[0] * 0.8 * scale).clamp(0.0, 1.0),
        (c[1] * 0.8 * scale).clamp(0.0, 1.0),
        (c[2] * 0.8 * scale).clamp(0.0, 1.0),
    ]
}

/// The gauge for `amount` of `max` boost of kind `boost_type`, with no fire, flame or shatter state: [`boost_bar_fx`]
/// with an idle [`BoostFx`]. `boosting` makes it pulse with `time`.
pub fn boost_bar(
    amount: f32,
    max: f32,
    boost_type: usize,
    boosting: bool,
    time: f32,
) -> Vec<HudQuad> {
    boost_bar_fx(&BoostFx::default(), amount, max, boost_type, boosting, time)
}

/// NFS Most Wanted's speedbreaker charge (`vehicle_sim::speedbreaker`), a slim bar above the boost gauge: `charge`
/// 0..1, pulsing while `active`. DESIGN: MW draws a round dial (`FESpeedBreakerMeter`); this is a flat stand-in in its
/// blue.
pub fn speedbreaker_bar(charge: f32, active: bool, time: f32) -> Vec<HudQuad> {
    const BAR: [f32; 4] = [0.082, 0.835, 0.29, 0.85];
    let [x0, y0, x1, y1] = BAR;
    let fill_x1 = x0 + (x1 - x0) * charge.clamp(0.0, 1.0);
    let pulse = if active {
        0.85 + 0.15 * (time * 12.0).sin()
    } else {
        0.75
    };
    let m = 0.003;
    let mut q = vec![
        HudQuad::flat(
            x0 - m,
            y0 - m * 1.6,
            x1 + m,
            y1 + m * 1.6,
            [0.0, 0.0, 0.0, 0.7],
        ),
        HudQuad {
            x0,
            y0,
            x1,
            y1,
            top: [0.12, 0.14, 0.18, 0.85],
            bottom: [0.05, 0.06, 0.08, 0.85],
        },
    ];
    if fill_x1 > x0 {
        let c = [0.35 * pulse, 0.75 * pulse, 1.0 * pulse];
        q.push(HudQuad {
            x0,
            y0,
            x1: fill_x1,
            y1,
            top: [(c[0] + 0.3).min(1.0), (c[1] + 0.2).min(1.0), 1.0, 1.0],
            bottom: [c[0] * 0.7, c[1] * 0.7, c[2] * 0.8, 1.0],
        });
    }
    q
}

/// The gauge with the state that spans frames (`fx`, updated once a frame with [`BoostFx::update`]).
///
/// - The background holds the pre-gain max while a chunk flies in, and the gained chunk is drawn sliding from the
///   right edge (`RenderComponent`: chunk-gain bar).
/// - The gauge jolts with the post-gain shake and the pre-loss shake (`RenderComponent` (b), (c)).
/// - A lost chunk is drawn as 48 shards, each leaving in turn and fading out (`RenderShatteredBar`,
///   `CalculateBoostShardLifetime`, `CalculateBoostShardAlpha`).
/// - The chained (full) bar shows fire tongues along the fill, lit up to the sweep edge while the 0.8 s ramp runs
///   (`RenderFire`, the chained transition). A danger bar that is not chained dims its fill (`E_STATUS_DANGER_BOOST_INACTIVE`).
/// - The boost flame and its glow grow at the tip of the fill while boosting (`mBoostFlameInterpolator`).
pub fn boost_bar_fx(
    fx: &BoostFx,
    amount: f32,
    max: f32,
    boost_type: usize,
    boosting: bool,
    time: f32,
) -> Vec<HudQuad> {
    let [rx0, y0, rx1, y1] = RECT;
    let width = rx1 - rx0;
    let kind = boost_type.min(2);
    let (inner, outer) = COLOURS[kind];
    let pulse = if boosting {
        1.0 + 0.15 * (time * 28.0).sin()
    } else {
        1.0
    };
    // the jolts after a gain and before a loss move the whole gauge sideways
    let x0 = rx0 + fx.shake_offset(time) + fx.pre_shake_offset(time);
    // while a chunk flies in, the background holds the pre-gain max
    let bg_max = if fx.chunk_gain_active(time) {
        fx.chunk_gain_prev_max
    } else {
        max
    };
    let bg_x1 = x0 + UNIT * width * bg_max;
    let fill_x1 = x0 + UNIT * width * amount.clamp(0.0, max);
    let chained = fx.chained_progress(time);
    // a danger bar that is not chained is inactive: its fill dims
    let dimmed = kind == 0 && chained.is_none();
    let mut q = Vec::new();
    // a frame and the empty part of the bar
    let m = 0.003;
    q.push(HudQuad::flat(
        x0 - m,
        y0 - m * 1.6,
        bg_x1 + m,
        y1 + m * 1.6,
        [0.0, 0.0, 0.0, 0.7],
    ));
    q.push(HudQuad {
        x0,
        y0,
        x1: bg_x1,
        y1,
        top: [0.16, 0.16, 0.16, 0.85],
        bottom: [0.06, 0.06, 0.06, 0.85],
    });
    // the chunk flying in from the right edge towards the background's end
    if fx.chunk_gain_active(time) {
        let w = UNIT * width * fx.chunk_gain_prev_max;
        let cx = 1.0 + (bg_x1 - 1.0) * fx.chunk_gain_progress(time);
        q.push(HudQuad {
            x0: cx,
            y0,
            x1: cx + w,
            y1,
            top: [0.9, 0.9, 0.9, 0.9],
            bottom: [0.6, 0.6, 0.6, 0.9],
        });
    }
    // the chunk being shattered off the end of the background: each shard leaves in turn and fades
    if let Some(loss) = fx.chunk_loss.as_ref().filter(|_| fx.shattering(time)) {
        let lost = UNIT * width * (loss.prev_max - max);
        if lost > 0.0 {
            let piece = lost / SHARDS as f32;
            let c = display(inner, 1.0);
            for (i, shard) in loss.shards.iter().enumerate() {
                let life = shard_lifetime(loss, i, time);
                let alpha = shard_alpha(life);
                if alpha <= 0.0 {
                    continue;
                }
                let px = bg_x1 + i as f32 * piece + shard.vx * life;
                let py = shard.vy * life;
                q.push(HudQuad {
                    x0: px,
                    y0: y0 + py,
                    x1: px + piece,
                    y1: y1 + py,
                    top: [c[0], c[1], c[2], alpha],
                    bottom: [c[0] * 0.8, c[1] * 0.8, c[2] * 0.8, alpha],
                });
            }
        }
    }
    let mut i = display(inner, pulse);
    let o = display(outer, pulse);
    if dimmed {
        i[1] *= 0.4;
        i[2] *= 0.4;
    }
    if fill_x1 > x0 {
        // the body is the inner colour, lighter at its top edge; the outer colour is kept for the tip
        let top = [
            (i[0] * 1.3 + 0.1).min(1.0),
            (i[1] * 1.3 + 0.1).min(1.0),
            (i[2] * 1.3 + 0.1).min(1.0),
            1.0,
        ];
        q.push(HudQuad {
            x0,
            y0,
            x1: fill_x1,
            y1,
            top,
            bottom: [i[0] * 0.8, i[1] * 0.8, i[2] * 0.8, 1.0],
        });
        // the tip of the fill shines in the outer colour
        let tip = (UNIT * width * 2.0).min(fill_x1 - x0);
        q.push(HudQuad {
            x0: fill_x1 - tip,
            y0,
            x1: fill_x1,
            y1,
            top: [o[0], o[1], o[2], 0.9],
            bottom: [o[0], o[1], o[2], 0.35],
        });
    }
    // the fire of the chained bar: tongues along the fill, lit up to the sweep edge while the ramp runs
    if let Some(p) = chained {
        if fill_x1 > x0 {
            let lit_x1 = x0 + (fill_x1 - x0) * p;
            const TONGUES: usize = 10;
            let step = (fill_x1 - x0) / TONGUES as f32;
            for k in 0..TONGUES {
                let fx0 = x0 + step * k as f32;
                if fx0 >= lit_x1 {
                    break;
                }
                let h = 0.035 * (0.7 + 0.3 * (time * 13.0 + k as f32 * 1.7).sin());
                q.push(HudQuad {
                    x0: fx0,
                    y0: y0 - h,
                    x1: fx0 + step * 0.8,
                    y1: y0 + 0.01,
                    top: [o[0], o[1], o[2], 0.85],
                    bottom: [o[0], o[1], o[2], 0.3],
                });
            }
        }
    }
    // the boost flame at the tip and its glow over the fill, while boosting
    let flame = fx.flame;
    if flame > 0.0 {
        let alpha = (flame * 2.0 - 0.5).clamp(0.0, 1.0);
        q.push(HudQuad {
            x0: fill_x1 - 0.01,
            y0: y0 - 0.02 * flame,
            x1: fill_x1 + 0.04 * flame,
            y1: y1 + 0.01 * flame,
            top: [o[0], o[1], o[2], alpha],
            bottom: [o[0], o[1], o[2], alpha * 0.3],
        });
        if fill_x1 > x0 {
            q.push(HudQuad::flat(
                x0,
                y0,
                fill_x1,
                y1,
                [o[0] * 0.5, o[1] * 0.5, o[2] * 0.5, 0.25 * flame],
            ));
        }
    }
    // a divider between segments
    let mut k = 1.0;
    while k * SEGMENT < max - 1e-3 {
        let x = x0 + UNIT * width * k * SEGMENT;
        q.push(HudQuad::flat(
            x - 0.0008,
            y0,
            x + 0.0008,
            y1,
            [0.0, 0.0, 0.0, 0.8],
        ));
        k += 1.0;
    }
    q
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_bar_of_100_spans_the_games_rectangle_and_the_fill_follows_the_boost() {
        let q = boost_bar(50.0, 100.0, 2, false, 0.0);
        // [frame, empty bar, fill, tip, dividers..]
        let bar = &q[1];
        assert!(
            (bar.x0 - 0.082).abs() < 1e-6 && (bar.x1 - 0.5).abs() < 1e-6,
            "{} {}",
            bar.x0,
            bar.x1
        );
        let fill = &q[2];
        assert!((fill.x1 - (0.082 + 0.418 * 0.5)).abs() < 1e-5);
        assert_eq!((fill.y0, fill.y1), (0.86, 0.925));
        // nine dividers between the ten segments
        assert_eq!(q.len() - 4, 9);
    }

    #[test]
    fn a_shorter_bar_is_narrower_and_an_empty_one_has_no_fill() {
        let q = boost_bar(0.0, 60.0, 0, false, 0.0);
        assert!((q[1].x1 - (0.082 + 0.418 * 0.6)).abs() < 1e-5);
        assert_eq!(q.len(), 2 + 5);
    }

    #[test]
    fn colours_come_from_the_boost_type_and_stay_displayable() {
        for t in 0..3 {
            for quad in boost_bar(70.0, 100.0, t, true, 0.3) {
                for c in [quad.top, quad.bottom] {
                    assert!(c.iter().all(|v| (0.0..=1.0).contains(v)), "{c:?}");
                }
            }
        }
        let green = boost_bar(50.0, 100.0, 2, false, 0.0)[2].bottom;
        assert!(
            green[1] > green[0] && green[1] > green[2],
            "the stunt bar is green: {green:?}"
        );
    }
}

/// Small bitmap notification overlay; presentation reads fixed-tick state only.
/// `cop_takedown_tick`: a police car was taken down then; its takedown caption is left to the pursuit HUD.
pub fn append_gameplay(
    quads: &mut Vec<HudQuad>,
    world: &bp_runtime::World,
    cop_takedown_tick: Option<u64>,
) {
    let Some(note) = world
        .latest_notification()
        .filter(|n| world.tick().saturating_sub(n.tick) < 180)
    else {
        return;
    };
    let cop = cop_takedown_tick.is_some_and(|t| note.tick.abs_diff(t) <= 12);
    if cop
        && matches!(
            note.kind,
            bp_runtime::Notification::Takedown | bp_runtime::Notification::TrafficTakedown
        )
    {
        return;
    }
    let label = note
        .takedown
        .map_or_else(|| notification_label(note.kind), takedown_label);
    append_label(quads, label);
}

/// `HudMessageAnalyzer::ConstructTakedownMessage` @0x824F9C28: a multiple gets its own (DOUBLE) message; a chain of
/// standard takedowns shows its row (`KAPC_TAKEDOWN_CHAIN`, clamped at ten); anything else shows its type
/// (`KAPC_TAKEDOWN_TYPES`). The console's strings are localisation ids (TDGdGeneral, TDGdTBone, TDGdRow2, ...) whose
/// text is not recovered: these are host captions for them.
fn takedown_label(d: bp_runtime::TakedownDispatch) -> &'static str {
    use bp_runtime::TakedownKind as K;
    const CHAIN: [&str; 9] = [
        "TAKEDOWN X2",
        "TAKEDOWN X3",
        "TAKEDOWN X4",
        "TAKEDOWN X5",
        "TAKEDOWN X6",
        "TAKEDOWN X7",
        "TAKEDOWN X8",
        "TAKEDOWN X9",
        "TAKEDOWN X10",
    ];
    if d.multiple_count > 1 || d.kind == K::Double {
        return "DOUBLE TAKEDOWN";
    }
    if d.chain_count >= 2 && d.kind == K::Standard {
        return CHAIN[(d.chain_count - 2).min(8) as usize];
    }
    match d.kind {
        K::Standard | K::HeadOn | K::Double => "TAKEDOWN", // TDGdGeneral (HEAD_ON aliases it)
        K::Grinding => "GRIND TAKEDOWN",                   // TDGdGrind
        K::TBone => "T-BONE TAKEDOWN",                     // TDGdTBone
        K::Vertical => "VERTICAL TAKEDOWN",                // TDGdVert
        K::TrafficCheck => "TRAFFIC CHECK TAKEDOWN",       // TDGdTraffCh
        K::Revenge => "REVENGE TAKEDOWN",                  // TDGdRevenge
        K::IntoCar => "CAR TAKEDOWN",                      // TDGdCar
        K::IntoVan => "VAN TAKEDOWN",                      // TDGdVan
        K::IntoBus => "BUS TAKEDOWN",                      // TDGdBus
    }
}

fn notification_label(kind: bp_runtime::Notification) -> &'static str {
    match kind {
        // The takedown messages carry no points on the console (`ConstructTakedownMessage` takes its text from the
        // type alone, BrnGuiHudMessageAnalyzer.cpp:687); the +1000 this stood for is the runtime's own stat.
        bp_runtime::Notification::Takedown => "TAKEDOWN",
        bp_runtime::Notification::TrafficTakedown => "TRAFFIC TAKEDOWN",
        bp_runtime::Notification::Slam => "SLAM",
        bp_runtime::Notification::Wrecked => "WRECKED",
        bp_runtime::Notification::NearMiss => "NEAR MISS",
        bp_runtime::Notification::CrashEscape => "CRASH ESCAPE",
        bp_runtime::Notification::TrafficCheck => "TRAFFIC CHECK",
        bp_runtime::Notification::BarrelRoll => "BARREL ROLL",
        bp_runtime::Notification::AirSpin => "AIR SPIN",
        bp_runtime::Notification::HandbrakeTurn => "E BRAKE TURN",
        bp_runtime::Notification::CleanLanding => "CLEAN LANDING",
        bp_runtime::Notification::Oncoming => "ONCOMING",
        bp_runtime::Notification::Tailgating => "TAILGATING",
        bp_runtime::Notification::InAir => "AIR",
        bp_runtime::Notification::Drifting => "DRIFT",
        bp_runtime::Notification::AirSpinning => "FLAT SPIN",
    }
}

fn append_label(quads: &mut Vec<HudQuad>, label: &str) {
    let cell = 0.0022;
    let left = 0.5 - label.len() as f32 * cell * 3.0;
    quads.push(HudQuad::flat(
        left - 0.01,
        0.12,
        left + label.len() as f32 * cell * 6.0 + 0.01,
        0.161,
        [0.0, 0.0, 0.0, 0.65],
    ));
    for (i, ch) in label.chars().enumerate() {
        let rows = glyph(ch);
        for (y, row) in rows.into_iter().enumerate() {
            for x in 0..5 {
                if row & (1 << (4 - x)) != 0 {
                    let px = left + (i * 6 + x) as f32 * cell;
                    let py = 0.128 + y as f32 * cell * 1.5;
                    quads.push(HudQuad::flat(
                        px,
                        py,
                        px + cell * 0.85,
                        py + cell * 1.3,
                        [1.0, 0.7, 0.15, 1.0],
                    ));
                }
            }
        }
    }
}
/// Where `append_text` anchors its string horizontally.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(dead_code)]
pub enum Align {
    Left,
    Centre,
    Right,
}

/// Width of `text` in screen proportions at glyph cell `cell` (6 cells per character).
pub fn text_width(text: &str, cell: f32) -> f32 {
    text.chars().count() as f32 * cell * 6.0
}

/// Bitmap text with the notification font: `x` is the anchor (by `align`), `y` the top, `cell` one
/// font pixel's width (height is 1.5x, as `append_label`). Lower case is drawn as upper case;
/// characters without a glyph are blanks. `backdrop` draws a dark box behind the text.
pub fn append_text(
    quads: &mut Vec<HudQuad>,
    text: &str,
    x: f32,
    y: f32,
    cell: f32,
    colour: [f32; 4],
    align: Align,
    backdrop: bool,
) {
    let width = text_width(text, cell);
    let left = match align {
        Align::Left => x,
        Align::Centre => x - width * 0.5,
        Align::Right => x - width,
    };
    if backdrop {
        quads.push(HudQuad::flat(
            left - cell * 4.0,
            y - cell * 3.0,
            left + width + cell * 3.0,
            y + cell * 13.5,
            [0.0, 0.0, 0.0, 0.65],
        ));
    }
    for (i, ch) in text.chars().enumerate() {
        for (row, bits) in glyph(ch.to_ascii_uppercase()).into_iter().enumerate() {
            for col in 0..5 {
                if bits & (1 << (4 - col)) != 0 {
                    let px = left + (i * 6 + col) as f32 * cell;
                    let py = y + row as f32 * cell * 1.5;
                    quads.push(HudQuad::flat(
                        px,
                        py,
                        px + cell * 0.85,
                        py + cell * 1.3,
                        colour,
                    ));
                }
            }
        }
    }
}

fn glyph(c: char) -> [u8; 7] {
    match c {
        'A' => [14, 17, 17, 31, 17, 17, 17],
        'B' => [30, 17, 17, 30, 17, 17, 30],
        'C' => [14, 17, 16, 16, 16, 17, 14],
        'G' => [14, 17, 16, 23, 17, 17, 15],
        'H' => [17, 17, 17, 31, 17, 17, 17],
        'P' => [30, 17, 17, 30, 16, 16, 16],
        'U' => [17, 17, 17, 17, 17, 17, 14],
        'D' => [30, 17, 17, 17, 17, 17, 30],
        'E' => [31, 16, 16, 30, 16, 16, 31],
        'F' => [31, 16, 16, 30, 16, 16, 16],
        'I' => [31, 4, 4, 4, 4, 4, 31],
        'K' => [17, 18, 20, 24, 20, 18, 17],
        'L' => [16, 16, 16, 16, 16, 16, 31],
        'M' => [17, 27, 21, 21, 17, 17, 17],
        'N' => [17, 25, 21, 19, 17, 17, 17],
        'O' => [14, 17, 17, 17, 17, 17, 14],
        'R' => [30, 17, 17, 30, 20, 18, 17],
        'S' => [15, 16, 16, 14, 1, 1, 30],
        'T' => [31, 4, 4, 4, 4, 4, 4],
        'W' => [17, 17, 17, 21, 21, 21, 10],
        '0' => [14, 17, 19, 21, 25, 17, 14],
        '1' => [4, 12, 4, 4, 4, 4, 14],
        '+' => [0, 4, 4, 31, 4, 4, 0],
        // the rest of the alphabet, digits and punctuation for the event HUD (crate::events)
        'J' => [7, 2, 2, 2, 2, 18, 12],
        'Q' => [14, 17, 17, 17, 21, 18, 13],
        'V' => [17, 17, 17, 17, 17, 10, 4],
        'X' => [17, 17, 10, 4, 10, 17, 17],
        'Y' => [17, 17, 10, 4, 4, 4, 4],
        'Z' => [31, 1, 2, 4, 8, 16, 31],
        '2' => [14, 17, 1, 2, 4, 8, 31],
        '3' => [31, 2, 4, 2, 1, 17, 14],
        '4' => [2, 6, 10, 18, 31, 2, 2],
        '5' => [31, 16, 30, 1, 1, 17, 14],
        '6' => [6, 8, 16, 30, 17, 17, 14],
        '7' => [31, 1, 2, 4, 8, 8, 8],
        '8' => [14, 17, 17, 14, 17, 17, 14],
        '9' => [14, 17, 17, 15, 1, 2, 12],
        ':' => [0, 12, 12, 0, 12, 12, 0],
        '.' => [0, 0, 0, 0, 0, 12, 12],
        '/' => [1, 1, 2, 4, 8, 16, 16],
        '-' => [0, 0, 0, 31, 0, 0, 0],
        '!' => [4, 4, 4, 4, 4, 0, 4],
        '?' => [14, 17, 1, 2, 4, 0, 4],
        '(' => [2, 4, 8, 8, 8, 4, 2],
        ')' => [8, 4, 2, 2, 2, 4, 8],
        '<' => [2, 4, 8, 16, 8, 4, 2],
        '>' => [8, 4, 2, 1, 2, 4, 8],
        '#' => [10, 10, 31, 10, 31, 10, 10],
        '%' => [24, 25, 2, 4, 8, 19, 3],
        ',' => [0, 0, 0, 0, 12, 4, 8],
        '$' => [4, 15, 20, 14, 5, 30, 4],
        _ => [0; 7],
    }
}

/// Screen-space rectangle `(x0, y0, x1, y1)` of the on-screen Forza-style Rewind button.
/// Centred horizontally above the boost gauge and well clear of the touch steering/pedal pads.
pub fn rewind_button_rect(aspect: f32) -> [f32; 4] {
    let a = aspect.max(0.5);
    let half_w = (0.28 / a).clamp(0.11, 0.24);
    [0.5 - half_w, 0.58, 0.5 + half_w, 0.70]
}

/// Hit-test a normalised screen coordinate `(x, y)` against the on-screen Rewind button.
pub fn rewind_button_hit(x: f32, y: f32, aspect: f32) -> bool {
    let [x0, y0, x1, y1] = rewind_button_rect(aspect);
    let m = 0.018;
    let mx = m / aspect.max(0.5);
    x >= x0 - mx && x <= x1 + mx && y >= y0 - m && y <= y1 + m
}

/// Screen-space rectangle of the compact "<< REWIND MORE" button shown during the READY lock-in
/// and briefly after resuming so the player can immediately scrub further back for more dodge runway.
pub fn rewind_more_button_rect(aspect: f32) -> [f32; 4] {
    let a = aspect.max(0.5);
    let half_w = (0.26 / a).clamp(0.10, 0.22);
    [0.5 - half_w, 0.195, 0.5 + half_w, 0.275]
}

/// Hit-test a normalised screen coordinate `(x, y)` against the "<< REWIND MORE" button.
pub fn rewind_more_button_hit(x: f32, y: f32, aspect: f32) -> bool {
    let [x0, y0, x1, y1] = rewind_more_button_rect(aspect);
    let m = 0.018;
    let mx = m / aspect.max(0.5);
    x >= x0 - mx && x <= x1 + mx && y >= y0 - m && y <= y1 + m
}

/// Draw a filled left-pointing chevron triangle centred at `(cx, cy)` with half-size `s` (in screen heights).
fn rewind_chevron(
    quads: &mut Vec<HudQuad>,
    cx: f32,
    cy: f32,
    s: f32,
    aspect: f32,
    colour: [f32; 4],
) {
    const STRIPS: usize = 10;
    let a = aspect.max(0.5);
    for i in 0..STRIPS {
        let t0 = i as f32 / STRIPS as f32;
        let t1 = (i + 1) as f32 / STRIPS as f32;
        let half = s * (1.0 - (t0 + t1) * 0.5);
        let x0 = cx - (-s + 2.0 * s * t1) / a;
        let x1 = cx - (-s + 2.0 * s * t0) / a;
        quads.push(HudQuad::flat(x0, cy - half, x1, cy + half, colour));
    }
}

/// Render the Forza-style Rewind prompt button (when crashed) or the active cinematic
/// rewind timeline HUD (while scrubbing backwards / locking back in).
pub fn append_rewind_hud(
    quads: &mut Vec<HudQuad>,
    state: &crate::rewind::RewindHudState,
    aspect: f32,
    touch_mode: bool,
) {
    let a = aspect.max(0.5);
    if state.show_button {
        let [x0, y0, x1, y1] = rewind_button_rect(a);
        let pulse = 0.5 + 0.5 * (state.pulse * 5.2).sin();
        let glow_pad = (0.008 + 0.004 * pulse) / a;
        let glow_pad_y = 0.008 + 0.004 * pulse;
        // Outer animated cyan halo
        quads.push(HudQuad::flat(
            x0 - glow_pad,
            y0 - glow_pad_y,
            x1 + glow_pad,
            y1 + glow_pad_y,
            [0.12, 0.85, 1.0, 0.22 + 0.24 * pulse],
        ));
        // Crisp bright border
        let border_x = 0.005 / a;
        let border_y = 0.005;
        quads.push(HudQuad::flat(
            x0,
            y0,
            x1,
            y1,
            [0.25 + 0.25 * pulse, 0.92, 1.0, 0.92],
        ));
        // Deep translucent gradient body
        quads.push(HudQuad {
            x0: x0 + border_x,
            y0: y0 + border_y,
            x1: x1 - border_x,
            y1: y1 - border_y,
            top: [0.05, 0.16, 0.24, 0.90],
            bottom: [0.02, 0.07, 0.12, 0.94],
        });
        // Subtle top sheen highlight
        quads.push(HudQuad::flat(
            x0 + border_x,
            y0 + border_y,
            x1 - border_x,
            y0 + (y1 - y0) * 0.26,
            [0.45, 0.95, 1.0, 0.10 + 0.08 * pulse],
        ));
        // Animated double left-pointing rewind chevrons (`<<`)
        let cy = y0 + (y1 - y0) * 0.42;
        let icon_x = x0 + (x1 - x0) * 0.18;
        let shift = ((state.pulse * 2.8).fract() * 0.008) / a;
        let s = (y1 - y0) * 0.18;
        let c1 = [0.45, 0.96, 1.0, 0.95];
        let c2 = [0.25, 0.85, 1.0, 0.55 + 0.4 * pulse];
        rewind_chevron(quads, icon_x - shift, cy, s, a, c1);
        rewind_chevron(quads, icon_x + (s * 1.45) / a - shift, cy, s, a, c2);

        // Bold "REWIND" label
        let text_x = x0 + (x1 - x0) * 0.58;
        append_text(
            quads,
            "REWIND",
            text_x,
            y0 + (y1 - y0) * 0.24,
            0.0028,
            [0.95, 0.99, 1.0, 1.0],
            Align::Centre,
            false,
        );
        // Subtitle hint
        let hint = if touch_mode {
            "TAP TO UNDO CRASH"
        } else {
            "CLICK OR PRESS Y"
        };
        append_text(
            quads,
            hint,
            0.5,
            y0 + (y1 - y0) * 0.67,
            0.00135,
            [0.65, 0.92, 1.0, 0.88],
            Align::Centre,
            false,
        );
        return;
    }

    if state.show_more_button {
        let [x0, y0, x1, y1] = rewind_more_button_rect(a);
        let pulse = 0.5 + 0.5 * (state.pulse * 6.0).sin();
        let bx = 0.004 / a;
        let by = 0.004;
        quads.push(HudQuad::flat(
            x0,
            y0,
            x1,
            y1,
            [0.25 + 0.25 * pulse, 0.92, 1.0, 0.9],
        ));
        quads.push(HudQuad {
            x0: x0 + bx,
            y0: y0 + by,
            x1: x1 - bx,
            y1: y1 - by,
            top: [0.04, 0.14, 0.22, 0.88],
            bottom: [0.02, 0.06, 0.11, 0.92],
        });
        let cy = (y0 + y1) * 0.5;
        let s = (y1 - y0) * 0.20;
        let icon_x = x0 + (x1 - x0) * 0.13;
        rewind_chevron(quads, icon_x, cy, s, a, [0.45, 0.96, 1.0, 0.95]);
        rewind_chevron(
            quads,
            icon_x + (s * 1.45) / a,
            cy,
            s,
            a,
            [0.25, 0.85, 1.0, 0.75],
        );
        append_text(
            quads,
            "REWIND MORE",
            x0 + (x1 - x0) * 0.56,
            y0 + (y1 - y0) * 0.30,
            0.00185,
            [0.95, 0.99, 1.0, 1.0],
            Align::Centre,
            false,
        );
    }

    if !state.active {
        return;
    }

    // Subtle cinematic letterbox bars at very top & bottom edges
    let bar_h = 0.024;
    quads.push(HudQuad::flat(0.0, 0.0, 1.0, bar_h, [0.0, 0.03, 0.06, 0.72]));
    quads.push(HudQuad::flat(
        0.0,
        1.0 - bar_h,
        1.0,
        1.0,
        [0.0, 0.03, 0.06, 0.72],
    ));

    // Top-center Forza-style REWINDING banner + timeline scrubber
    let panel_x0 = 0.26;
    let panel_x1 = 0.74;
    let panel_y0 = 0.068;
    let panel_y1 = 0.172;
    quads.push(HudQuad {
        x0: panel_x0,
        y0: panel_y0,
        x1: panel_x1,
        y1: panel_y1,
        top: [0.02, 0.08, 0.13, 0.78],
        bottom: [0.01, 0.04, 0.08, 0.84],
    });
    // Accent cyan top rule
    quads.push(HudQuad::flat(
        panel_x0,
        panel_y0,
        panel_x1,
        panel_y0 + 0.004,
        if state.ready_hold {
            [0.35, 1.0, 0.65, 0.95]
        } else {
            [0.2, 0.9, 1.0, 0.9]
        },
    ));

    let pulse = 0.5 + 0.5 * (state.pulse * 8.0).sin();
    let title = if state.ready_hold { "READY" } else { "REWINDING" };
    let title_col = if state.ready_hold {
        [0.45, 1.0, 0.72, 1.0]
    } else {
        [0.92, 0.98, 1.0, 1.0]
    };
    append_text(
        quads,
        title,
        0.5,
        panel_y0 + 0.016,
        0.0024,
        title_col,
        Align::Centre,
        false,
    );

    if !state.ready_hold {
        // Animated `<<` chevrons flanking the left of the title
        let cy = panel_y0 + 0.029;
        let shift = ((state.pulse * 4.2).fract() * 0.010) / a;
        let s = 0.013;
        rewind_chevron(
            quads,
            0.37 - shift,
            cy,
            s,
            a,
            [0.3, 0.95, 1.0, 0.5 + 0.5 * pulse],
        );
        rewind_chevron(
            quads,
            0.37 + (s * 1.55) / a - shift,
            cy,
            s,
            a,
            [0.5, 0.98, 1.0, 0.95],
        );
    }

    // Timeline track: left = safe pre-crash restore target (0.0), right = crash end (1.0)
    let tx0 = 0.30;
    let tx1 = 0.70;
    let ty0 = panel_y0 + 0.058;
    let ty1 = panel_y0 + 0.072;
    let tw = tx1 - tx0;
    quads.push(HudQuad::flat(
        tx0 - 0.002,
        ty0 - 0.002,
        tx1 + 0.002,
        ty1 + 0.002,
        [0.0, 0.0, 0.0, 0.85],
    ));
    // Unswept track background
    quads.push(HudQuad::flat(tx0, ty0, tx1, ty1, [0.12, 0.18, 0.24, 0.9]));
    // Already-rewound tail (from playhead to right end) lit in electric cyan
    let head_x = tx0 + tw * state.playhead.clamp(0.0, 1.0);
    quads.push(HudQuad {
        x0: head_x,
        y0: ty0,
        x1: tx1,
        y1: ty1,
        top: [0.30, 0.95, 1.0, 0.92],
        bottom: [0.08, 0.58, 0.82, 0.92],
    });
    // Safe restore point marker on the left edge (bright green)
    quads.push(HudQuad::flat(
        tx0 - 0.003,
        ty0 - 0.005,
        tx0 + 0.004,
        ty1 + 0.005,
        [0.35, 1.0, 0.55, 0.95],
    ));
    // Crash impact notch (bright red-orange)
    let crash_x = tx0 + tw * state.crash_marker.clamp(0.0, 1.0);
    quads.push(HudQuad::flat(
        crash_x - 0.003,
        ty0 - 0.005,
        crash_x + 0.003,
        ty1 + 0.005,
        [1.0, 0.28, 0.18, 0.95],
    ));
    // Glowing moving playhead
    quads.push(HudQuad::flat(
        head_x - 0.005,
        ty0 - 0.007,
        head_x + 0.005,
        ty1 + 0.007,
        [1.0, 1.0, 1.0, 1.0],
    ));

    // Elapsed time rewound readout (`-2.4S`)
    let time_label = format!("-{:.1}S", state.sim_seconds_back.max(0.0));
    append_text(
        quads,
        &time_label,
        0.5,
        ty1 + 0.011,
        0.0014,
        [0.72, 0.94, 1.0, 0.9],
        Align::Centre,
        false,
    );
}

// ============================================================================================================
// Vector / Smoked-Glass HUD (anti-aliased SDF primitives, aspect-corrected typography & driving telemetry)
// ============================================================================================================

/// Width of `text` in screen proportions when rendered by [`append_shapes_text`] at `height` (screen heights).
pub fn shapes_text_width(text: &str, height: f32, aspect: f32) -> f32 {
    let a = aspect.max(0.5);
    let cell = height / 7.0;
    let count = text.chars().count();
    if count == 0 {
        return 0.0;
    }
    ((count * 6 - 1) as f32 * cell) / a
}

/// Crisp aspect-corrected bitmap text rendered as `HudShape` quads with an optional subtle drop shadow.
#[allow(clippy::too_many_arguments)]
pub fn append_shapes_text(
    out: &mut Vec<HudShape>,
    text: &str,
    x: f32,
    y: f32,
    height: f32,
    aspect: f32,
    colour: [f32; 4],
    align: Align,
    shadow: bool,
) {
    let a = aspect.max(0.5);
    let cell = height / 7.0;
    let cw = cell / a;
    let width = shapes_text_width(text, height, a);
    let left = match align {
        Align::Left => x,
        Align::Centre => x - width * 0.5,
        Align::Right => x - width,
    };
    let sdx = cw * 0.55;
    let sdy = cell * 0.55;
    let shadow_col = [0.0, 0.0, 0.0, colour[3] * 0.62];

    for (i, ch) in text.chars().enumerate() {
        let rows = glyph(ch.to_ascii_uppercase());
        if rows == [0; 7] {
            continue;
        }
        let gx = left + (i * 6) as f32 * cw;
        for (row, bits) in rows.into_iter().enumerate() {
            if bits == 0 {
                continue;
            }
            // Merge horizontal runs inside each glyph row for fewer quads and cleaner strokes
            let mut col = 0;
            while col < 5 {
                if bits & (1 << (4 - col)) == 0 {
                    col += 1;
                    continue;
                }
                let start = col;
                while col < 5 && (bits & (1 << (4 - col)) != 0) {
                    col += 1;
                }
                let x0 = gx + start as f32 * cw;
                let x1 = gx + col as f32 * cw - cw * 0.08;
                let y0 = y + row as f32 * cell;
                let y1 = y0 + cell * 0.92;
                if shadow {
                    out.push(HudShape::Quad(HudQuad::flat(
                        x0 + sdx,
                        y0 + sdy,
                        x1 + sdx,
                        y1 + sdy,
                        shadow_col,
                    )));
                }
                out.push(HudShape::Quad(HudQuad::flat(x0, y0, x1, y1, colour)));
            }
        }
    }
}

/// Width of `text` in screen proportions when drawn with [`append_vector_digits`].
pub fn vector_digits_width(text: &str, height: f32, aspect: f32) -> f32 {
    let a = aspect.max(0.5);
    let count = text.chars().count();
    if count == 0 {
        return 0.0;
    }
    let char_w = height * 0.56;
    let step = height * 0.72;
    ((count - 1) as f32 * step + char_w) / a
}

/// Sleek italicised racing numerals (`0-9`, `R`, `N`, `-`) drawn as anti-aliased `HudShape::Capsule` strokes.
#[allow(clippy::too_many_arguments)]
pub fn append_vector_digits(
    out: &mut Vec<HudShape>,
    text: &str,
    x: f32,
    y: f32,
    height: f32,
    aspect: f32,
    colour: [f32; 4],
    align: Align,
) {
    let a = aspect.max(0.5);
    let w = height * 0.56;
    let step = height * 0.72;
    let shear = height * 0.12;
    let thick = (height * 0.135).max(0.004);
    let total_w = vector_digits_width(text, height, a);
    let left = match align {
        Align::Left => x,
        Align::Centre => x - total_w * 0.5,
        Align::Right => x - total_w,
    };

    // 7-segment bitmask: 0=top, 1=top-right, 2=bot-right, 3=bottom, 4=bot-left, 5=top-left, 6=mid
    let seg_mask = |c: char| -> Option<u8> {
        match c {
            '0' => Some(0b0111111),
            '1' => Some(0b0000110),
            '2' => Some(0b1011011),
            '3' => Some(0b1001111),
            '4' => Some(0b1100110),
            '5' => Some(0b1101101),
            '6' => Some(0b1111101),
            '7' => Some(0b0000111),
            '8' => Some(0b1111111),
            '9' => Some(0b1101111),
            '-' => Some(0b1000000),
            _ => None,
        }
    };

    let shadow_col = [0.0, 0.0, 0.0, colour[3] * 0.55];
    let sdx = 0.0022 / a;
    let sdy = 0.0026;

    for (i, ch) in text.chars().enumerate() {
        let cu = ch.to_ascii_uppercase();
        let ox = left + (i as f32 * step) / a;
        // Map local (u in 0..1, v in 0..1) into slanted screen coords
        let pt = |u: f32, v: f32| -> [f32; 2] {
            let slant = (1.0 - v) * shear;
            [ox + (u * w + slant) / a, y + v * height]
        };
        let mut stroke = |p0: [f32; 2], p1: [f32; 2]| {
            out.push(HudShape::Capsule {
                a: [p0[0] + sdx, p0[1] + sdy],
                b: [p1[0] + sdx, p1[1] + sdy],
                thickness: thick,
                aspect: a,
                colour: shadow_col,
            });
            out.push(HudShape::Capsule {
                a: p0,
                b: p1,
                thickness: thick,
                aspect: a,
                colour,
            });
        };

        if let Some(mask) = seg_mask(cu) {
            let pad = 0.06;
            let segs: [([f32; 2], [f32; 2]); 7] = [
                (pt(pad, 0.0), pt(1.0 - pad, 0.0)),           // 0 top
                (pt(1.0, pad), pt(1.0, 0.5 - pad)),           // 1 top-right
                (pt(1.0, 0.5 + pad), pt(1.0, 1.0 - pad)),     // 2 bot-right
                (pt(pad, 1.0), pt(1.0 - pad, 1.0)),           // 3 bottom
                (pt(0.0, 0.5 + pad), pt(0.0, 1.0 - pad)),     // 4 bot-left
                (pt(0.0, pad), pt(0.0, 0.5 - pad)),           // 5 top-left
                (pt(pad, 0.5), pt(1.0 - pad, 0.5)),           // 6 middle
            ];
            for (bit, (p0, p1)) in segs.into_iter().enumerate() {
                if mask & (1 << bit) != 0 {
                    stroke(p0, p1);
                }
            }
        } else if cu == 'R' {
            stroke(pt(0.0, 0.0), pt(0.0, 1.0));
            stroke(pt(0.0, 0.0), pt(0.88, 0.0));
            stroke(pt(0.88, 0.0), pt(1.0, 0.25));
            stroke(pt(1.0, 0.25), pt(0.85, 0.5));
            stroke(pt(0.0, 0.5), pt(0.85, 0.5));
            stroke(pt(0.45, 0.5), pt(1.0, 1.0));
        } else if cu == 'N' {
            stroke(pt(0.0, 1.0), pt(0.0, 0.0));
            stroke(pt(0.0, 0.0), pt(1.0, 1.0));
            stroke(pt(1.0, 1.0), pt(1.0, 0.0));
        }
    }
}

/// Live telemetry fed into the sleek bottom-center driving cluster.
pub struct DrivingHudParams<'a> {
    pub speed_kmh: f32,
    pub gear: usize,
    pub rpm: f32,
    pub max_rpm: f32,
    pub boost: Option<(f32, f32, usize, bool)>,
    pub boost_fx: &'a BoostFx,
    pub speedbreaker_charge: f32,
    pub speedbreaker_active: bool,
    pub time: f32,
}

/// Bottom-center smoked-glass racing cluster: Gear pill, sleek vector Speedometer, RPM bar,
/// and integrated Burnout Paradise Boost bar (with full `BoostFx` colours, segments, fire & shatter).
pub fn append_driving_cluster(out: &mut Vec<HudShape>, p: &DrivingHudParams<'_>, aspect: f32) {
    let a = aspect.max(0.5);
    let panel_w = (0.58 / a).clamp(0.24, 0.42);
    let x0 = 0.5 - panel_w * 0.5;
    let x1 = 0.5 + panel_w * 0.5;
    let y0 = 0.772;
    let y1 = 0.928;
    let radius = 0.026;

    // Outer shadow + frosted dark glass housing
    out.push(HudShape::RoundedRect {
        x0: x0 - 0.003 / a,
        y0: y0 + 0.004,
        x1: x1 + 0.003 / a,
        y1: y1 + 0.009,
        radius: radius + 0.004,
        aspect: a,
        top: [0.0, 0.0, 0.0, 0.30],
        bottom: [0.0, 0.0, 0.0, 0.44],
    });
    out.push(HudShape::RoundedRect {
        x0,
        y0,
        x1,
        y1,
        radius,
        aspect: a,
        top: [0.05, 0.075, 0.115, 0.68],
        bottom: [0.018, 0.028, 0.048, 0.82],
    });
    // Subtle specular glass highlight along the top edge
    out.push(HudShape::RoundedRect {
        x0: x0 + 0.012 / a,
        y0: y0 + 0.005,
        x1: x1 - 0.012 / a,
        y1: y0 + 0.028,
        radius: 0.012,
        aspect: a,
        top: [1.0, 1.0, 1.0, 0.08],
        bottom: [1.0, 1.0, 1.0, 0.0],
    });

    // Rim colour reflects active speedbreaker or boost energy
    let rim_col = if p.speedbreaker_active {
        let pulse = 0.7 + 0.3 * (p.time * 10.0).sin();
        [0.35 * pulse, 0.88 * pulse, 1.0, 0.90]
    } else if let Some((_, _, kind, boosting)) = p.boost {
        if boosting {
            let (inner, _) = COLOURS[kind.min(2)];
            let c = display(inner, 1.15);
            [c[0], c[1], c[2], 0.80]
        } else {
            [0.72, 0.84, 0.96, 0.28]
        }
    } else {
        [0.72, 0.84, 0.96, 0.28]
    };
    out.push(HudShape::RoundedStroke {
        x0,
        y0,
        x1,
        y1,
        radius,
        thickness: 0.0042,
        aspect: a,
        top: rim_col,
        bottom: [rim_col[0], rim_col[1], rim_col[2], rim_col[3] * 0.55],
    });

    // Subtle speedbreaker charge micro-stripe along top center when charged/active
    let sb = p.speedbreaker_charge.clamp(0.0, 1.0);
    if sb > 0.02 || p.speedbreaker_active {
        let sbx0 = x0 + 0.030 / a;
        let sbx1 = x1 - 0.030 / a;
        let sb_fill = sbx0 + (sbx1 - sbx0) * sb;
        let sb_col = if p.speedbreaker_active {
            [0.48, 0.95, 1.0, 0.95]
        } else {
            [0.30, 0.78, 1.0, 0.55]
        };
        out.push(HudShape::RoundedRect {
            x0: sbx0,
            y0: y0 + 0.003,
            x1: sb_fill,
            y1: y0 + 0.0075,
            radius: 0.002,
            aspect: a,
            top: sb_col,
            bottom: sb_col,
        });
    }

    let pad_x = 0.026 / a;
    let inner_x0 = x0 + pad_x;
    let inner_x1 = x1 - pad_x;

    // --- Top Row: Gear Badge (left) + Digital Speedometer (center) + KM/H label (right) ---
    let rpm_frac = (p.rpm / p.max_rpm.max(1000.0)).clamp(0.0, 1.0);
    let redline = rpm_frac > 0.86;
    let gear_w = 0.068 / a;
    let gx0 = inner_x0;
    let gx1 = gx0 + gear_w;
    let gy0 = y0 + 0.017;
    let gy1 = y0 + 0.078;
    let gear_border = if redline {
        [1.0, 0.28, 0.20, 0.95]
    } else if p.gear == 0 {
        [1.0, 0.68, 0.22, 0.85]
    } else {
        [0.45, 0.84, 1.0, 0.50]
    };
    out.push(HudShape::RoundedRect {
        x0: gx0,
        y0: gy0,
        x1: gx1,
        y1: gy1,
        radius: 0.014,
        aspect: a,
        top: if redline {
            [0.45, 0.08, 0.06, 0.82]
        } else {
            [0.10, 0.15, 0.22, 0.75]
        },
        bottom: [0.03, 0.05, 0.08, 0.85],
    });
    out.push(HudShape::RoundedStroke {
        x0: gx0,
        y0: gy0,
        x1: gx1,
        y1: gy1,
        radius: 0.014,
        thickness: 0.0038,
        aspect: a,
        top: gear_border,
        bottom: gear_border,
    });
    let gear_label = match p.gear {
        0 => "R".to_string(),
        n => n.to_string(),
    };
    append_vector_digits(
        out,
        &gear_label,
        (gx0 + gx1) * 0.5,
        gy0 + 0.012,
        0.038,
        a,
        if redline {
            [1.0, 0.45, 0.35, 1.0]
        } else {
            [0.95, 0.98, 1.0, 1.0]
        },
        Align::Centre,
    );

    // Speedometer digits centred nicely in the remaining upper row
    let speed = p.speed_kmh.abs().round().clamp(0.0, 999.0) as u32;
    let speed_str = format!("{speed}");
    let speed_right = inner_x1 - 0.082 / a;
    append_vector_digits(
        out,
        &speed_str,
        speed_right,
        y0 + 0.018,
        0.056,
        a,
        [0.96, 0.98, 1.0, 1.0],
        Align::Right,
    );
    append_shapes_text(
        out,
        "KM/H",
        speed_right + 0.016 / a,
        y0 + 0.052,
        0.019,
        a,
        [0.64, 0.76, 0.88, 0.85],
        Align::Left,
        true,
    );

    // --- Middle Strip: Smooth Segmented RPM Bar ---
    let ry0 = y0 + 0.089;
    let ry1 = y0 + 0.098;
    let rw = inner_x1 - inner_x0;
    out.push(HudShape::RoundedRect {
        x0: inner_x0,
        y0: ry0,
        x1: inner_x1,
        y1: ry1,
        radius: 0.0045,
        aspect: a,
        top: [0.10, 0.14, 0.20, 0.82],
        bottom: [0.05, 0.07, 0.11, 0.86],
    });
    // Subtle redline zone tint on the right 16% of the RPM track
    out.push(HudShape::RoundedRect {
        x0: inner_x0 + rw * 0.84,
        y0: ry0,
        x1: inner_x1,
        y1: ry1,
        radius: 0.004,
        aspect: a,
        top: [0.95, 0.18, 0.14, 0.26],
        bottom: [0.75, 0.10, 0.08, 0.26],
    });
    if rpm_frac > 0.01 {
        let rpm_x1 = inner_x0 + rw * rpm_frac;
        let (rtop, rbot) = if redline {
            ([1.0, 0.34, 0.24, 0.98], [0.90, 0.12, 0.10, 0.96])
        } else if rpm_frac > 0.68 {
            ([1.0, 0.82, 0.30, 0.96], [0.95, 0.56, 0.12, 0.94])
        } else {
            ([0.62, 0.94, 1.0, 0.95], [0.24, 0.72, 0.95, 0.92])
        };
        out.push(HudShape::RoundedRect {
            x0: inner_x0,
            y0: ry0,
            x1: rpm_x1,
            y1: ry1,
            radius: 0.0045,
            aspect: a,
            top: rtop,
            bottom: rbot,
        });
    }

    // --- Bottom Strip: Integrated Burnout Paradise Boost Bar ---
    let Some((amount, max, boost_type, boosting)) = p.boost else {
        return;
    };
    let by0 = y0 + 0.108;
    let by1 = y1 - 0.015;
    let bx0 = inner_x0 + p.boost_fx.shake_offset(p.time) + p.boost_fx.pre_shake_offset(p.time);
    let bw = inner_x1 - inner_x0;
    let max_norm = (max / 100.0).clamp(0.1, 1.0);
    let bg_max = if p.boost_fx.chunk_gain_active(p.time) {
        p.boost_fx.chunk_gain_prev_max
    } else {
        max
    };
    let bg_x1 = bx0 + bw * (bg_max / 100.0).clamp(0.1, 1.0);
    let fill_x1 = bx0 + bw * (amount.clamp(0.0, max) / 100.0);
    let kind = boost_type.min(2);
    let (inner, outer) = COLOURS[kind];
    let pulse = if boosting {
        1.0 + 0.15 * (p.time * 28.0).sin()
    } else {
        1.0
    };
    let chained = p.boost_fx.chained_progress(p.time);
    let dimmed = kind == 0 && chained.is_none();

    // Empty boost trough
    out.push(HudShape::RoundedRect {
        x0: bx0,
        y0: by0,
        x1: bg_x1,
        y1: by1,
        radius: 0.008,
        aspect: a,
        top: [0.12, 0.14, 0.18, 0.90],
        bottom: [0.05, 0.06, 0.09, 0.92],
    });
    // Flying gained chunk
    if p.boost_fx.chunk_gain_active(p.time) {
        let cw = bw * (p.boost_fx.chunk_gain_prev_max / 100.0);
        let cx = inner_x1 + (bg_x1 - inner_x1) * p.boost_fx.chunk_gain_progress(p.time);
        out.push(HudShape::RoundedRect {
            x0: cx,
            y0: by0,
            x1: (cx + cw).min(inner_x1 + 0.05),
            y1: by1,
            radius: 0.006,
            aspect: a,
            top: [0.92, 0.95, 1.0, 0.92],
            bottom: [0.60, 0.66, 0.74, 0.90],
        });
    }
    // Shatter shards on boost chunk loss
    if let Some(loss) = p.boost_fx.chunk_loss.as_ref().filter(|_| p.boost_fx.shattering(p.time)) {
        let lost = bw * ((loss.prev_max - max) / 100.0);
        if lost > 0.0 {
            let piece = lost / SHARDS as f32;
            let c = display(inner, 1.0);
            for (idx, shard) in loss.shards.iter().enumerate() {
                let life = shard_lifetime(loss, idx, p.time);
                let alpha = shard_alpha(life);
                if alpha <= 0.0 {
                    continue;
                }
                let px = bg_x1 + idx as f32 * piece + shard.vx * life;
                let py = shard.vy * life;
                out.push(HudShape::Quad(HudQuad {
                    x0: px,
                    y0: by0 + py,
                    x1: px + piece,
                    y1: by1 + py,
                    top: [c[0], c[1], c[2], alpha],
                    bottom: [c[0] * 0.8, c[1] * 0.8, c[2] * 0.8, alpha],
                }));
            }
        }
    }
    // Boost fill + glowing tip
    let mut col_i = display(inner, pulse);
    let col_o = display(outer, pulse);
    if dimmed {
        col_i[1] *= 0.4;
        col_i[2] *= 0.4;
    }
    if fill_x1 > bx0 + 0.001 {
        let top = [
            (col_i[0] * 1.32 + 0.10).min(1.0),
            (col_i[1] * 1.32 + 0.10).min(1.0),
            (col_i[2] * 1.32 + 0.10).min(1.0),
            1.0,
        ];
        out.push(HudShape::RoundedRect {
            x0: bx0,
            y0: by0,
            x1: fill_x1,
            y1: by1,
            radius: 0.008,
            aspect: a,
            top,
            bottom: [col_i[0] * 0.78, col_i[1] * 0.78, col_i[2] * 0.78, 1.0],
        });
        let tip = (bw * 0.035).min(fill_x1 - bx0);
        out.push(HudShape::RoundedRect {
            x0: fill_x1 - tip,
            y0: by0,
            x1: fill_x1,
            y1: by1,
            radius: 0.006,
            aspect: a,
            top: [col_o[0], col_o[1], col_o[2], 0.95],
            bottom: [col_o[0], col_o[1], col_o[2], 0.45],
        });
    }
    // Chained-bar fire glow along fill
    if let Some(prog) = chained {
        if fill_x1 > bx0 + 0.002 {
            let lit_x1 = bx0 + (fill_x1 - bx0) * prog;
            let glow = 0.55 + 0.45 * (p.time * 12.0).sin();
            out.push(HudShape::RoundedRect {
                x0: bx0,
                y0: by0 - 0.005,
                x1: lit_x1,
                y1: by0 + 0.005,
                radius: 0.004,
                aspect: a,
                top: [col_o[0], col_o[1], col_o[2], 0.55 * glow],
                bottom: [col_o[0], col_o[1], col_o[2], 0.0],
            });
        }
    }
    // Boost flame flare at the fill tip while boosting
    if p.boost_fx.flame > 0.0 && fill_x1 > bx0 {
        let fl = p.boost_fx.flame;
        let alpha = (fl * 1.8 - 0.35).clamp(0.0, 0.95);
        out.push(HudShape::Circle {
            cx: fill_x1,
            cy: (by0 + by1) * 0.5,
            r: 0.018 * fl,
            inner_r: 0.0,
            aspect: a,
            top: [col_o[0], col_o[1], col_o[2], alpha * 0.75],
            bottom: [col_o[0], col_o[1], col_o[2], alpha * 0.15],
        });
    }
    // Clean segment dividers every 10 boost units
    let mut k = 1.0;
    while k * SEGMENT < max - 1e-3 {
        let sx = bx0 + bw * (k * SEGMENT / 100.0);
        out.push(HudShape::Quad(HudQuad::flat(
            sx - 0.0009 / a,
            by0 + 0.002,
            sx + 0.0009 / a,
            by1 - 0.002,
            [0.0, 0.0, 0.0, 0.65],
        )));
        k += 1.0;
    }
    // Subtle outer border on the active boost bar
    out.push(HudShape::RoundedStroke {
        x0: bx0,
        y0: by0,
        x1: bx0 + bw * max_norm,
        y1: by1,
        radius: 0.008,
        thickness: 0.0026,
        aspect: a,
        top: [1.0, 1.0, 1.0, 0.22],
        bottom: [1.0, 1.0, 1.0, 0.10],
    });
}

/// Sleek frosted-glass gameplay notification banner (Takedown, Near Miss, Drift, Barrel Roll, etc.).
pub fn append_gameplay_shapes(
    out: &mut Vec<HudShape>,
    world: &bp_runtime::World,
    cop_takedown_tick: Option<u64>,
    aspect: f32,
) {
    let Some(note) = world
        .latest_notification()
        .filter(|n| world.tick().saturating_sub(n.tick) < 180)
    else {
        return;
    };
    let cop = cop_takedown_tick.is_some_and(|t| note.tick.abs_diff(t) <= 12);
    if cop
        && matches!(
            note.kind,
            bp_runtime::Notification::Takedown | bp_runtime::Notification::TrafficTakedown
        )
    {
        return;
    }
    let label = note
        .takedown
        .map_or_else(|| notification_label(note.kind), takedown_label);
    let age = world.tick().saturating_sub(note.tick) as f32;
    let alpha = if age > 150.0 {
        ((180.0 - age) / 30.0).clamp(0.0, 1.0)
    } else {
        (age / 8.0).clamp(0.25, 1.0)
    };
    let a = aspect.max(0.5);
    let text_h = 0.025;
    let tw = shapes_text_width(label, text_h, a);
    let pad_x = 0.036 / a;
    let x0 = 0.5 - tw * 0.5 - pad_x;
    let x1 = 0.5 + tw * 0.5 + pad_x;
    let y0 = 0.125;
    let y1 = 0.175;
    out.push(HudShape::RoundedRect {
        x0,
        y0,
        x1,
        y1,
        radius: 0.016,
        aspect: a,
        top: [0.05, 0.07, 0.11, 0.78 * alpha],
        bottom: [0.02, 0.03, 0.05, 0.88 * alpha],
    });
    // Burnout amber-gold accent bars on left & right edges
    let accent = [1.0, 0.72, 0.16, 0.95 * alpha];
    out.push(HudShape::RoundedRect {
        x0: x0 + 0.005 / a,
        y0: y0 + 0.008,
        x1: x0 + 0.012 / a,
        y1: y1 - 0.008,
        radius: 0.003,
        aspect: a,
        top: accent,
        bottom: accent,
    });
    out.push(HudShape::RoundedRect {
        x0: x1 - 0.012 / a,
        y0: y0 + 0.008,
        x1: x1 - 0.005 / a,
        y1: y1 - 0.008,
        radius: 0.003,
        aspect: a,
        top: accent,
        bottom: accent,
    });
    out.push(HudShape::RoundedStroke {
        x0,
        y0,
        x1,
        y1,
        radius: 0.016,
        thickness: 0.0032,
        aspect: a,
        top: [1.0, 0.78, 0.28, 0.55 * alpha],
        bottom: [1.0, 0.65, 0.15, 0.28 * alpha],
    });
    append_shapes_text(
        out,
        label,
        0.5,
        y0 + (y1 - y0 - text_h) * 0.5,
        text_h,
        a,
        [1.0, 0.88, 0.42, alpha],
        Align::Centre,
        true,
    );
}

/// Crisp vector left chevron (`<`) for the Forza-style Rewind HUD.
fn rewind_chevron_shape(
    out: &mut Vec<HudShape>,
    cx: f32,
    cy: f32,
    s: f32,
    aspect: f32,
    colour: [f32; 4],
) {
    let a = aspect.max(0.5);
    let tip = [cx - s * 0.45 / a, cy];
    let back_x = cx + s * 0.45 / a;
    let thick = (s * 0.34).max(0.0045);
    out.push(HudShape::Capsule {
        a: [back_x, cy - s * 0.85],
        b: tip,
        thickness: thick,
        aspect: a,
        colour,
    });
    out.push(HudShape::Capsule {
        a: [back_x, cy + s * 0.85],
        b: tip,
        thickness: thick,
        aspect: a,
        colour,
    });
}

/// Anti-aliased glass version of the Forza-style Rewind prompt & scrubbing timeline HUD.
pub fn append_rewind_shapes(
    out: &mut Vec<HudShape>,
    state: &crate::rewind::RewindHudState,
    aspect: f32,
    touch_mode: bool,
) {
    let a = aspect.max(0.5);
    if state.show_button {
        let [x0, y0, x1, y1] = rewind_button_rect(a);
        let h = y1 - y0;
        let pulse = 0.5 + 0.5 * (state.pulse * 5.2).sin();
        let pad_x = (0.008 + 0.004 * pulse) / a;
        let pad_y = 0.008 + 0.004 * pulse;
        // Soft animated cyan halo
        out.push(HudShape::RoundedRect {
            x0: x0 - pad_x,
            y0: y0 - pad_y,
            x1: x1 + pad_x,
            y1: y1 + pad_y,
            radius: 0.032,
            aspect: a,
            top: [0.16, 0.86, 1.0, 0.20 + 0.20 * pulse],
            bottom: [0.08, 0.62, 0.92, 0.14 + 0.14 * pulse],
        });
        // Deep glass body
        out.push(HudShape::RoundedRect {
            x0,
            y0,
            x1,
            y1,
            radius: 0.026,
            aspect: a,
            top: [0.05, 0.16, 0.25, 0.88],
            bottom: [0.02, 0.07, 0.12, 0.94],
        });
        out.push(HudShape::RoundedStroke {
            x0,
            y0,
            x1,
            y1,
            radius: 0.026,
            thickness: 0.005,
            aspect: a,
            top: [0.32 + 0.22 * pulse, 0.94, 1.0, 0.95],
            bottom: [0.18, 0.72, 0.96, 0.82],
        });
        // Animated `<<` vector chevrons
        let cy = y0 + h * 0.42;
        let icon_x = x0 + (x1 - x0) * 0.20;
        let shift = ((state.pulse * 2.8).fract() * 0.008) / a;
        let s = h * 0.17;
        rewind_chevron_shape(out, icon_x - shift, cy, s, a, [0.50, 0.96, 1.0, 0.96]);
        rewind_chevron_shape(
            out,
            icon_x + (s * 1.4) / a - shift,
            cy,
            s,
            a,
            [0.25, 0.85, 1.0, 0.55 + 0.40 * pulse],
        );
        append_shapes_text(
            out,
            "REWIND",
            x0 + (x1 - x0) * 0.58,
            y0 + h * 0.22,
            0.032,
            a,
            [0.96, 0.99, 1.0, 1.0],
            Align::Centre,
            true,
        );
        let hint = if touch_mode {
            "TAP TO UNDO CRASH"
        } else {
            "CLICK OR PRESS Y"
        };
        append_shapes_text(
            out,
            hint,
            0.5,
            y0 + h * 0.66,
            0.0155,
            a,
            [0.68, 0.93, 1.0, 0.90],
            Align::Centre,
            false,
        );
        return;
    }

    if state.show_more_button {
        let [x0, y0, x1, y1] = rewind_more_button_rect(a);
        let h = y1 - y0;
        let pulse = 0.5 + 0.5 * (state.pulse * 6.0).sin();
        out.push(HudShape::RoundedRect {
            x0,
            y0,
            x1,
            y1,
            radius: h * 0.46,
            aspect: a,
            top: [0.04, 0.15, 0.24, 0.86],
            bottom: [0.02, 0.06, 0.11, 0.92],
        });
        out.push(HudShape::RoundedStroke {
            x0,
            y0,
            x1,
            y1,
            radius: h * 0.46,
            thickness: 0.0042,
            aspect: a,
            top: [0.30 + 0.22 * pulse, 0.93, 1.0, 0.92],
            bottom: [0.16, 0.70, 0.94, 0.78],
        });
        let cy = (y0 + y1) * 0.5;
        let s = h * 0.19;
        let icon_x = x0 + (x1 - x0) * 0.14;
        rewind_chevron_shape(out, icon_x, cy, s, a, [0.50, 0.96, 1.0, 0.95]);
        rewind_chevron_shape(
            out,
            icon_x + (s * 1.4) / a,
            cy,
            s,
            a,
            [0.25, 0.85, 1.0, 0.75],
        );
        append_shapes_text(
            out,
            "REWIND MORE",
            x0 + (x1 - x0) * 0.56,
            y0 + (h - 0.021) * 0.5,
            0.021,
            a,
            [0.95, 0.99, 1.0, 1.0],
            Align::Centre,
            true,
        );
    }

    if !state.active {
        return;
    }

    // Subtle cinematic letterbox bars
    let bar_h = 0.022;
    out.push(HudShape::Quad(HudQuad::flat(
        0.0,
        0.0,
        1.0,
        bar_h,
        [0.0, 0.025, 0.055, 0.72],
    )));
    out.push(HudShape::Quad(HudQuad::flat(
        0.0,
        1.0 - bar_h,
        1.0,
        1.0,
        [0.0, 0.025, 0.055, 0.72],
    )));

    let pw = (0.76 / a).clamp(0.32, 0.54);
    let panel_x0 = 0.5 - pw * 0.5;
    let panel_x1 = 0.5 + pw * 0.5;
    let panel_y0 = 0.062;
    let panel_y1 = 0.168;
    out.push(HudShape::RoundedRect {
        x0: panel_x0,
        y0: panel_y0,
        x1: panel_x1,
        y1: panel_y1,
        radius: 0.022,
        aspect: a,
        top: [0.02, 0.08, 0.14, 0.80],
        bottom: [0.01, 0.04, 0.08, 0.88],
    });
    let accent = if state.ready_hold {
        [0.35, 1.0, 0.65, 0.95]
    } else {
        [0.24, 0.90, 1.0, 0.90]
    };
    out.push(HudShape::RoundedStroke {
        x0: panel_x0,
        y0: panel_y0,
        x1: panel_x1,
        y1: panel_y1,
        radius: 0.022,
        thickness: 0.0038,
        aspect: a,
        top: accent,
        bottom: [accent[0], accent[1], accent[2], 0.35],
    });

    let pulse = 0.5 + 0.5 * (state.pulse * 8.0).sin();
    let title = if state.ready_hold { "READY" } else { "REWINDING" };
    let title_col = if state.ready_hold {
        [0.45, 1.0, 0.72, 1.0]
    } else {
        [0.94, 0.99, 1.0, 1.0]
    };
    append_shapes_text(
        out,
        title,
        0.5,
        panel_y0 + 0.016,
        0.026,
        a,
        title_col,
        Align::Centre,
        true,
    );

    if !state.ready_hold {
        let cy = panel_y0 + 0.029;
        let shift = ((state.pulse * 4.2).fract() * 0.010) / a;
        let s = 0.012;
        let lx = 0.5 - 0.17 / a;
        rewind_chevron_shape(out, lx - shift, cy, s, a, [0.3, 0.95, 1.0, 0.5 + 0.5 * pulse]);
        rewind_chevron_shape(
            out,
            lx + (s * 1.5) / a - shift,
            cy,
            s,
            a,
            [0.5, 0.98, 1.0, 0.95],
        );
    }

    let tx0 = panel_x0 + 0.045 / a;
    let tx1 = panel_x1 - 0.045 / a;
    let ty0 = panel_y0 + 0.056;
    let ty1 = panel_y0 + 0.070;
    let tw = tx1 - tx0;
    out.push(HudShape::RoundedRect {
        x0: tx0,
        y0: ty0,
        x1: tx1,
        y1: ty1,
        radius: 0.007,
        aspect: a,
        top: [0.10, 0.16, 0.22, 0.92],
        bottom: [0.06, 0.10, 0.15, 0.92],
    });
    let head_x = tx0 + tw * state.playhead.clamp(0.0, 1.0);
    if tx1 - head_x > 0.002 {
        out.push(HudShape::RoundedRect {
            x0: head_x,
            y0: ty0,
            x1: tx1,
            y1: ty1,
            radius: 0.007,
            aspect: a,
            top: [0.32, 0.95, 1.0, 0.94],
            bottom: [0.10, 0.60, 0.85, 0.94],
        });
    }
    // Safe restore marker (green) & crash impact marker (red-orange)
    out.push(HudShape::Circle {
        cx: tx0,
        cy: (ty0 + ty1) * 0.5,
        r: 0.0085,
        inner_r: 0.0,
        aspect: a,
        top: [0.35, 1.0, 0.55, 0.98],
        bottom: [0.20, 0.85, 0.40, 0.95],
    });
    let crash_x = tx0 + tw * state.crash_marker.clamp(0.0, 1.0);
    out.push(HudShape::Circle {
        cx: crash_x,
        cy: (ty0 + ty1) * 0.5,
        r: 0.0075,
        inner_r: 0.0,
        aspect: a,
        top: [1.0, 0.30, 0.18, 0.96],
        bottom: [0.90, 0.16, 0.10, 0.96],
    });
    // Glowing white playhead dot
    out.push(HudShape::Circle {
        cx: head_x,
        cy: (ty0 + ty1) * 0.5,
        r: 0.011,
        inner_r: 0.0,
        aspect: a,
        top: [1.0, 1.0, 1.0, 1.0],
        bottom: [0.80, 0.96, 1.0, 1.0],
    });

    let time_label = format!("-{:.1}S", state.sim_seconds_back.max(0.0));
    append_shapes_text(
        out,
        &time_label,
        0.5,
        ty1 + 0.012,
        0.017,
        a,
        [0.74, 0.95, 1.0, 0.92],
        Align::Centre,
        false,
    );
}

#[cfg(test)]
mod rewind_hud_tests {
    use super::*;
    use crate::rewind::RewindHudState;

    #[test]
    fn rewind_button_fits_all_aspects_and_hit_tests_cleanly() {
        for aspect in [4.0 / 3.0, 16.0 / 9.0, 2800.0 / 1272.0] {
            let [x0, y0, x1, y1] = rewind_button_rect(aspect);
            assert!(x0 > 0.1 && x1 < 0.9 && y0 > 0.5 && y1 < 0.85, "{aspect}");
            assert!(rewind_button_hit((x0 + x1) * 0.5, (y0 + y1) * 0.5, aspect));
            assert!(!rewind_button_hit(0.02, 0.02, aspect));
            let mut quads = Vec::new();
            append_rewind_hud(
                &mut quads,
                &RewindHudState {
                    show_button: true,
                    show_more_button: false,
                    pulse: 0.4,
                    active: false,
                    ready_hold: false,
                    progress: 0.0,
                    crash_marker: 0.5,
                    playhead: 1.0,
                    sim_seconds_back: 0.0,
                },
                aspect,
                true,
            );
            assert!(quads.len() > 20);
        }
    }

    #[test]
    fn active_rewind_timeline_renders_scrubber_and_ready_state() {
        let mut scrubbing = Vec::new();
        append_rewind_hud(
            &mut scrubbing,
            &RewindHudState {
                show_button: false,
                show_more_button: false,
                pulse: 1.2,
                active: true,
                ready_hold: false,
                progress: 0.45,
                crash_marker: 0.6,
                playhead: 0.55,
                sim_seconds_back: 2.3,
            },
            16.0 / 9.0,
            false,
        );
        assert!(scrubbing.len() > 20);

        let mut ready = Vec::new();
        append_rewind_hud(
            &mut ready,
            &RewindHudState {
                show_button: false,
                show_more_button: true,
                pulse: 2.0,
                active: true,
                ready_hold: true,
                progress: 1.0,
                crash_marker: 0.6,
                playhead: 0.0,
                sim_seconds_back: 4.1,
            },
            16.0 / 9.0,
            false,
        );
        assert!(ready.len() > 15);
    }
}

#[cfg(test)]
mod notification_tests {
    use super::*;
    use bp_runtime::Notification::*;

    #[test]
    fn gameplay_messages_are_distinct_complete_and_bounded() {
        let kinds = [
            Takedown,
            TrafficTakedown,
            Slam,
            Wrecked,
            NearMiss,
            CrashEscape,
            TrafficCheck,
            BarrelRoll,
            AirSpin,
            HandbrakeTurn,
            CleanLanding,
            Oncoming,
            Tailgating,
            InAir,
            Drifting,
            AirSpinning,
        ];
        let mut labels = std::collections::BTreeSet::new();
        for kind in kinds {
            let label = notification_label(kind);
            assert!(labels.insert(label), "duplicate label: {label}");
            for c in label.chars().filter(|c| *c != ' ') {
                assert_ne!(glyph(c), [0; 7], "missing glyph: {c}");
            }
            let mut quads = Vec::new();
            append_label(&mut quads, label);
            assert!(quads.len() <= 1 + label.len() * 35);
            assert!(quads
                .iter()
                .all(|q| q.x0 >= 0.0 && q.x1 <= 1.0 && q.y0 >= 0.0 && q.y1 <= 1.0));
        }
        assert_eq!(notification_label(NearMiss), "NEAR MISS");
        assert_eq!(notification_label(CrashEscape), "CRASH ESCAPE");
    }

    #[test]
    fn takedown_message_follows_the_console_type_chain_and_multiple_rules() {
        use bp_runtime::{TakedownDispatch, TakedownKind as K};
        let d = |kind, chain_count, multiple_count| TakedownDispatch {
            kind,
            chain_count,
            multiple_count,
            takedown_camera: true,
            shutdown: false,
            instant: false,
        };
        assert_eq!(takedown_label(d(K::Standard, 1, 1)), "TAKEDOWN");
        assert_eq!(takedown_label(d(K::HeadOn, 1, 1)), "TAKEDOWN");
        assert_eq!(takedown_label(d(K::TBone, 3, 1)), "T-BONE TAKEDOWN");
        assert_eq!(takedown_label(d(K::Standard, 3, 1)), "TAKEDOWN X3");
        assert_eq!(takedown_label(d(K::Standard, 40, 1)), "TAKEDOWN X10");
        assert_eq!(takedown_label(d(K::Revenge, 2, 2)), "DOUBLE TAKEDOWN");
        for kind in [
            K::Standard,
            K::Grinding,
            K::TBone,
            K::Vertical,
            K::TrafficCheck,
            K::HeadOn,
            K::Double,
            K::Revenge,
            K::IntoCar,
            K::IntoVan,
            K::IntoBus,
        ] {
            let label = takedown_label(d(kind, 1, 1));
            assert!(
                label
                    .chars()
                    .filter(|c| *c != ' ')
                    .all(|c| glyph(c) != [0; 7]),
                "missing glyph in {label}"
            );
        }
    }

    #[test]
    fn notifications_carry_no_invented_points() {
        assert_eq!(
            notification_label(bp_runtime::Notification::Takedown),
            "TAKEDOWN"
        );
        assert_eq!(
            notification_label(bp_runtime::Notification::TrafficTakedown),
            "TRAFFIC TAKEDOWN"
        );
    }
}

#[cfg(test)]
mod fx_tests {
    use super::logic::BoostSample;
    use super::*;

    fn sample(amount: f32, max: f32, boosting: bool, full: bool) -> BoostSample {
        BoostSample {
            amount,
            max,
            boost_type: 2,
            boosting,
            full,
        }
    }

    fn in_screen(q: &[HudQuad]) -> bool {
        q.iter().all(|q| {
            q.x0 >= -0.01
                && q.x1 <= 1.01
                && q.y0 >= -0.01
                && q.y1 <= 1.01
                && q.x0 <= q.x1
                && q.y0 <= q.y1
        })
    }

    #[test]
    fn an_idle_state_draws_exactly_the_plain_gauge() {
        let plain = boost_bar(70.0, 100.0, 2, false, 0.4);
        let fx = boost_bar_fx(&BoostFx::default(), 70.0, 100.0, 2, false, 0.4);
        assert_eq!(plain.len(), fx.len());
    }

    #[test]
    fn a_full_bar_draws_fire_tongues_lit_up_to_the_sweep_edge() {
        let base = boost_bar(100.0, 100.0, 2, false, 0.4).len();
        let mut fx = BoostFx::default();
        fx.update(0.0, sample(100.0, 100.0, false, true));
        let early = boost_bar_fx(&fx, 100.0, 100.0, 2, false, 0.4);
        let late = boost_bar_fx(&fx, 100.0, 100.0, 2, false, 2.0);
        assert!(
            early.len() > base && late.len() > early.len(),
            "{} {} {}",
            base,
            early.len(),
            late.len()
        );
        assert!(in_screen(&early) && in_screen(&late));
    }

    #[test]
    fn a_dangerous_bar_that_is_not_chained_dims_its_fill() {
        // the fill is the third quad (after the frame and the empty bar)
        let idle = boost_bar_fx(&BoostFx::default(), 50.0, 100.0, 0, false, 0.0);
        let mut fx = BoostFx::default();
        fx.update(0.0, sample(50.0, 100.0, false, true));
        let chained = boost_bar_fx(&fx, 50.0, 100.0, 0, false, 0.0);
        assert!(
            idle[2].bottom[1] < chained[2].bottom[1],
            "{:?} {:?}",
            idle[2].bottom,
            chained[2].bottom
        );
        // green of the danger inner colour is 0.25: display 0.2, bottom 0.16; dimmed to 0.4 it is 0.064
        assert!(
            (chained[2].bottom[1] - 0.16).abs() < 1e-4,
            "{}",
            chained[2].bottom[1]
        );
        assert!(
            (idle[2].bottom[1] - 0.064).abs() < 1e-4,
            "{}",
            idle[2].bottom[1]
        );
    }

    #[test]
    fn a_big_loss_shatters_forty_eight_shards_that_fade_out_and_stay_on_screen() {
        let mut fx = BoostFx::default();
        fx.update(0.0, sample(100.0, 100.0, false, false));
        fx.update(1.0, sample(70.0, 70.0, false, false));
        // at 1.5 s every shard has started (the last at 1.25 s + 1/192 s) and none has faded
        let q = boost_bar_fx(&fx, 70.0, 70.0, 2, false, 1.5);
        // frame, empty bar, fill body, fill tip, 6 dividers (at 10..60), 48 shards
        assert_eq!(q.len(), 4 + 6 + 48);
        assert!(in_screen(&q));
        // once the shatter has run out, the chunk is gone
        let later = boost_bar_fx(&fx, 70.0, 70.0, 2, false, 2.6);
        assert_eq!(later.len(), 4 + 6);
    }

    #[test]
    fn the_flame_appears_while_boosting() {
        let mut fx = BoostFx::default();
        fx.update(0.0, sample(50.0, 100.0, true, false));
        fx.update(0.2, sample(50.0, 100.0, true, false));
        assert_eq!(fx.flame, 1.0);
        let boosting = boost_bar_fx(&fx, 50.0, 100.0, 2, true, 0.2);
        assert!(boosting.len() > boost_bar(50.0, 100.0, 2, true, 0.2).len());
        assert!(in_screen(&boosting));
    }
}
