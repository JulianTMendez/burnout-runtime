//! The GUI screen effects ("hooks") the viewer plays: the retail hook bundle run by `bp_pfx`, driven the way the
//! director drives it (`BridgeDirectorToGui`, `EnsureEffectIsPlaying`, `StopCurrentEffect`) and handed to the renderer
//! as a `GuiFx` layer plus a blended colour cube.

use bp_pfx::{Arbitrator, Assets, Cube, HookBundle};
use renderer::lighting::Bloom;
use renderer::postfx::{GuiFx, GuiSlot};
use std::collections::HashMap;
use std::path::Path;

/// The ICE post-fx id of the `Event_Win(50)` hook, which the director plays at `EVENT_WIN_BLEND` instead.
const EVENT_WIN_ID: u32 = 578_869;
const EVENT_WIN_BLEND: f32 = 0.75;
/// The "Null" hook: starting it ends the effect on screen (`StopCurrentEffect`).
const NULL_HOOK: &str = "Null";

pub struct Pfx {
    arb: Arbitrator,
    cubes: HashMap<u64, Cube>,
    /// The hook the director believes it is playing (`EffectInterface`'s current effect), with its blend.
    requested: Option<(String, f32)>,
    /// The last post-fx id a camera published (ids travel on change only).
    last_id: u32,
}

impl Pfx {
    /// Reads `POSTFX/` of the install; `None` when the files are missing.
    pub fn load(root: &Path) -> Option<Self> {
        let dir = root.join("POSTFX");
        let bundle = HookBundle::from_file(&std::fs::read(dir.join("PFXHOOKS.PFX")).ok()?).ok()?;
        let assets = Assets::from_file(&std::fs::read(dir.join("POSTFXVAULT.BIN")).ok()?).ok()?;
        let cubes =
            bp_pfx::load_cubes(&std::fs::read(dir.join("COLOURCUBEDICTIONARY.BIN")).ok()?).ok()?;
        tracing::info!(
            "screen effects: {} hooks, {} groups, {} colour cubes",
            bundle.hooks.len(),
            bundle.groups.len(),
            cubes.len()
        );
        Some(Self {
            arb: Arbitrator::new(bundle, assets),
            cubes,
            requested: None,
            last_id: 0,
        })
    }

    /// Every hook name, for `--pfx-list`.
    pub fn names(&self) -> Vec<&str> {
        self.arb
            .bundle()
            .hooks
            .iter()
            .map(|h| h.name.as_str())
            .collect()
    }

    /// `Camera::EnsureEffectIsPlaying`: start `name` at `blend` unless it is already the requested effect.
    pub fn ensure_effect(&mut self, name: &str, blend: f32) {
        if self
            .requested
            .as_ref()
            .is_some_and(|(n, b)| n.eq_ignore_ascii_case(name) && *b == blend)
        {
            return;
        }
        self.arb.start_hook(0, name, [blend; 6]);
        self.requested = Some((name.to_string(), blend));
    }

    /// `Camera::StopCurrentEffect`: ask for the null effect, once, if one was started.
    pub fn stop_effect(&mut self) {
        if self.requested.take().is_some() {
            self.arb.start_hook(0, NULL_HOOK, [1.0; 6]);
        }
    }

    /// The post-fx id a camera publishes each frame. It acts on the frame the id changes (or the camera is new);
    /// the event-win id is replaced by that hook at its fixed blend.
    pub fn camera_hook(&mut self, id: u32, new_camera: bool) {
        if id == EVENT_WIN_ID {
            self.ensure_effect("Event_Win(50)", EVENT_WIN_BLEND);
        } else if id != 0 && (id != self.last_id || new_camera) {
            self.arb.start_hook(id, "", [1.0; 6]);
            self.requested = Some((format!("#{id}"), 1.0));
        }
        self.last_id = id;
    }

    /// One step of `dt` real seconds.
    pub fn update(&mut self, dt: f32) {
        self.arb.update(dt);
    }

    /// Runs the hooks forward `seconds` in 1/60 s steps (screenshots).
    pub fn advance(&mut self, seconds: f32) {
        for _ in 0..(seconds * 60.0).round() as u32 {
            self.arb.update(1.0 / 60.0);
        }
    }

    #[cfg(test)]
    pub fn is_playing(&self) -> bool {
        self.arb.is_playing()
    }

    /// The two frames of weighted effect data, as the renderer takes them.
    pub fn layer(&self) -> GuiFx {
        let f = self.arb.frames();
        let slot = |f: &bp_pfx::Frame| GuiSlot {
            bloom: (f.bloom.1 > 0.0).then(|| {
                (
                    Bloom {
                        luminance: f.bloom.0.luminance,
                        threshold: f.bloom.0.threshold,
                        colour: [f.bloom.0.scale[0], f.bloom.0.scale[1], f.bloom.0.scale[2]],
                    },
                    f.bloom.1,
                )
            }),
            vignette: (f.vignette.1 > 0.0).then(|| {
                let v = f.vignette.0;
                (
                    renderer::lighting::Vignette {
                        angle: v.angle,
                        sharpness: v.sharpness,
                        amount: v.amount,
                        centre: v.centre,
                        inner: v.inner,
                        outer: v.outer,
                    },
                    f.vignette.1,
                )
            }),
            dof: (f.dof.1 > 0.0).then(|| (f.dof.0.planes, f.dof.1)),
            tint2d: (f.tint2d.1 > 0.0).then(|| {
                (
                    [
                        f.tint2d.0.colour[0],
                        f.tint2d.0.colour[1],
                        f.tint2d.0.colour[2],
                    ],
                    f.tint2d.1,
                )
            }),
        };
        GuiFx {
            slots: [slot(&f[0]), slot(&f[1])],
        }
    }

    /// Any one of the hook cubes (they share an edge length), to size an identity cube.
    pub fn any_cube(&self) -> Option<&Cube> {
        self.cubes.values().next()
    }

    /// The colour cube the current hook tints with and its weight (the renderer's cube-weight arithmetic: the
    /// environment's cube keeps the rest).
    pub fn tint3d(&self) -> Option<(&Cube, f32)> {
        let (id, w) = self.arb.frames()[0].tint3d?;
        (w > 0.0)
            .then(|| self.cubes.get(&id).map(|c| (c, w.min(1.0))))
            .flatten()
    }
}

/// The cube that changes nothing: `n^3` cells, red fastest.
pub fn identity_cube(n: u32) -> Cube {
    let k = (n.max(2) - 1) as f32;
    let mut rgb = Vec::with_capacity((n * n * n * 3) as usize);
    for b in 0..n {
        for g in 0..n {
            for r in 0..n {
                rgb.extend([r, g, b].map(|c| (c as f32 / k * 255.0).round() as u8));
            }
        }
    }
    Cube { n, rgb }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn retail() -> Option<Pfx> {
        let root = platform::install::detect(None)?;
        Pfx::load(&root)
    }

    #[test]
    fn a_camera_post_fx_id_acts_on_change_only_and_stop_plays_the_null_hook() {
        let Some(mut p) = retail() else { return };
        p.camera_hook(377_862, true);
        assert!(p.is_playing(), "the 2dFlash id starts its hook");
        p.update(0.0);
        p.update(0.02);
        let w = p.layer().slots[0].tint2d.map_or(0.0, |t| t.1);
        assert!(w > 0.0, "the flash is visible while it runs: {w}");
        p.stop_effect();
        p.update(0.0);
        assert!(
            !p.is_playing(),
            "the null hook replaces the effect with nothing"
        );
        // the same id published again is not a request
        p.camera_hook(377_862, false);
        assert!(!p.is_playing());
    }

    #[test]
    fn the_identity_cube_has_red_running_fastest() {
        let c = identity_cube(4);
        assert_eq!(c.rgb.len(), 4 * 4 * 4 * 3);
        assert_eq!(&c.rgb[3..6], &[85, 0, 0]);
        assert_eq!(&c.rgb[4 * 3..4 * 3 + 3], &[0, 85, 0]);
        assert_eq!(&c.rgb[63 * 3..], &[255, 255, 255]);
    }

    #[test]
    fn the_crash_hook_tints_the_scene() {
        let Some(mut p) = retail() else { return };
        p.ensure_effect("Crash", 1.0);
        p.update(0.0);
        let mut seen = false;
        for _ in 0..180 {
            p.update(1.0 / 60.0);
            let l = p.layer();
            seen |= l.slots[0].bloom.is_some()
                || l.slots[0].vignette.is_some()
                || l.slots[0].tint2d.is_some()
                || p.tint3d().is_some();
        }
        assert!(seen, "the Crash hook changes something on screen");
    }
}
