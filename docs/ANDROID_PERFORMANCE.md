# Android performance pass (2026-10-18)

What was measured, what changed, and how to build, run and profile the phone build. Desktop numbers are from an
RTX 2060 (Vulkan) with the same routes and settings before and after; **no phone was attached during this pass, so
nothing here is a phone measurement yet** (the last phone numbers are from 2026-10-05: 80-108 fps on an Adreno 829 at
native 2800x1272).

## Phone results (OnePlus CPH2767, Adreno 829, Vulkan, Android 16; 2026-10-18)

Capabilities: BC, ETC2 and ASTC (and ASTC HDR) all exposed; Rgba16Float renderable/blendable/filterable; present
modes Mailbox and Fifo; thermal status and headroom available; `ANativeWindow_setFrameRate(60)` accepted. So the
phone uploads the retail DXT blocks (639-717 of 668-746 resident textures, 109-117 MB).

| Run (drive route unless noted) | fps | p95 / p99 ms | CPU work ms | RAM MB | thermal |
| --- | --- | --- | --- | --- | --- |
| Parked, police args, 60 cap | 60.0 | 16.75 / 16.8 | 11.8 frame (render 5.2, sim 2.5) | 730 | status 0, headroom 0.61 |
| 60 cap, 87 s | 59.1 | 20.0 / 25.1 | 13.1 (sim 3.9, render 5.2) | 834 | status 2, headroom 0.77 |
| uncapped (120 cap), scale pinned 0.75 | 67.0 | 22.7 / 29.6 | 13.4 | 823 | headroom 0.82-0.86 |
| 5 min, 60 cap: first minute | 57.2 | 26.7 / 33.6 | 15-18 | 839 | headroom ~0.8 |
| 5 min, 60 cap: after the first minute | 36.4 | 32.3 / 35.7 | 16-35 | 894 | headroom 0.72-0.82 |

* The phone is **CPU-bound** in the drive scene: 90/120 fps are not reachable there; 60 holds while the scene is fresh.
* A 146 km/h crash costs 18-30 ms of simulation a frame for about 2 s (deformation solve, glass, loose parts).
* The 5-minute degradation is **not thermal and not a leak** (profiler run, `BP_PROFILE` + `BP_GPU_PROFILE`): after
  its third crash the auto-throttle car was reset next to an obstacle and stayed pinned there at ~9 km/h for 3.5
  minutes with 7 panels hinged loose. The fixed step's "rest" bucket (everything but car physics, traffic and police:
  deformation contacts, loose parts, debris, glass, world interactions, events) went from 1.5-2.5 ms to 6-7 ms per
  60 Hz tick and stayed flat; when 4 of those panels tore off it fell to 3.9 ms. Because ticks are caught up to real
  time, a 7 ms tick needs ~42% of every second and costs more per frame the longer frames get. The correlation points at
  loose-panel contact (~0.5-0.8 ms per loose panel per tick on the phone); the bucket has no finer timer yet to prove it.
* GPU time on the phone (timestamps, 0.75 scale = 2100x954): scene 10.6-11.5 ms, post 3.1-3.3, shadow 1.5-1.6,
  reflection 0.6-0.7 = **~16 ms**, about 19 ms in the denser start of the route. So at 60 fps the drive scene is at the
  GPU budget as well as the CPU one; the uncapped 67 fps is roughly where the two meet, not CPU alone.
* Fixed during phone testing: dynamic resolution no longer drops the scale for CPU-bound late frames (a crash had left
  it at 0.55 for the rest of the drive); the governor counts CPU-bound late windows without waiting for the scale
  floor, trusts the thermal headroom over the status (the phone reports "moderate" at headroom 0.75), and can recover
  under a frame cap.
* Pause/resume (Home, return) and lock/unlock both keep the same process, re-request 60 Hz and return to 60 fps;
  backgrounded or locked, the app idles at 1% CPU.

## Loose panels (follow-up, PC)

`BP_PROFILE` now splits the fixed step's "rest" (`fixed step rest per tick`) and `deform_contacts`
(`deform contacts per tick`). Reproduced on PC (auto-throttle route, car pinned with hinged panels): the deformation
solve is ~0.002 ms; the cost is `step_parts` (hinged panels) and `step_free_parts` (torn-off panels). Each hinged
panel sweeps its swing in up to 128 sub-steps with up to 16 correction passes, each pass 26 world sphere queries, and
`CollisionWorld::sphere_contacts` scanned every polygon of every soup in range for each one.

Fix: `CollisionWorld::near` gathers the triangles within 4 m once per tick and region, and the small queries are
answered from that list (`NearTriangles`). The answers are exactly the same (pure distance test, same soup/polygon
order; unit test compares them), and a deterministic `--fixed-dt` A/B run gave the identical sequence of 73
crash/panel events.

| per 60 Hz tick (PC, 150 s deterministic route) | before | after |
| --- | --- | --- |
| loose panels, mean / worst 2 s window | 2.21 / 8.35 ms | 0.48 / 1.26 ms |
| free parts, mean / worst | 0.24 / 3.18 ms | 0.06 / 0.83 ms |

Not re-measured on the phone (testing there was stopped); at the PC-to-phone ratio seen elsewhere (~3.5x) the pinned
case should fall from ~6-7 ms to ~2.5-3 ms a tick.

## Audit: state of the Android build

Already working before this pass: ARM64 APK through `cargo apk` (`crates/android`, NativeActivity, min SDK 28),
data in `/sdcard/BurnoutRuntime`, surface re-creation on resume, touch controls, render scale and dynamic resolution
(`dynres.rs`), frame cap, CPU/GPU section profilers (`BP_PROFILE`, `BP_GPU_PROFILE`), streaming on a loader thread
with a per-frame upload budget and an LRU GPU budget, anisotropic filtering, PVS.

Problems found:

| Problem | Effect | Fix |
| --- | --- | --- |
| `args.txt` could not override any phone default | clap rejected the repeated switch (`--fps-cap 30` etc.) and the app logged "bad arguments" and quit | `args_override_self`: the last value wins |
| Event loop kept polling while backgrounded | a core spun with the app in the background | `ControlFlow::Wait` while suspended |
| Audio kept mixing while backgrounded | sound and CPU in the background | output muted and the mix not pulled while suspended |
| Every texture decoded from DXT to RGBA8 and re-mipped on the CPU | 4-8x the GPU memory and upload of the stored data | stored DXT1/DXT5 mip chains uploaded as is where the GPU samples BC |
| Particle, debris and fx meshes rewritten at full capacity every frame | ~10 MB/frame of vertex uploads during and after crashes | only the live prefix is written and drawn |
| Default device limits / no backend fallback | a GLES-only device would fail `request_device` | adapter's own limits; Vulkan first, then GL |
| Adapter capabilities not logged | could not tell what a phone supports | full capability report at start-up |

## Bottlenecks (measured, desktop)

* **CPU-bound everywhere; GPU time is small** (1.2-2.9 ms per frame for all passes).
* **Draw submission** is the largest CPU cost: ~1,100-2,000 camera draws plus 1,500-2,000 shadow draws per frame;
  wgpu encode+submit 3-6 ms. The renderer already sorts by pipeline, bind group and page and instances repeated
  meshes, so there was no cheap state-change win left.
* **Upload bandwidth**: 5.5 MB/frame average in the driving route (8-10 MB/frame after a crash), almost all from
  particle/debris/fx meshes written at full capacity.
* **Texture memory**: 3,599 unique textures, 97% DXT1/DXT5; all-resident cost 5,273 MiB as RGBA8+mips against
  1,237 MiB as stored blocks (`bp-tex <install dir>` audit).
* `BP_GPU_PROFILE` itself stalls the CPU ~4 ms a frame on its read-back: measure CPU with it off.

## Results (desktop, same routes)

| Metric | Before | After |
| --- | --- | --- |
| Drive route, mean frame | 29.0 ms (34 fps) | 21.8 ms (46 fps) |
| Drive route, p99 | 100 ms (clamped) | 46.8 ms |
| Drive route, GPU uploads | 5,478 KB/frame | 1,194 KB/frame |
| Crash phase, vertex rewrites | 9,700-10,000 KB/frame | 1,000-1,170 KB/frame |
| Downtown, mean / p99 | 7.81 / 21.1 ms | 6.84 / 10.1 ms |
| Fly route, streamer GPU memory | 285 MB | 96 MB |
| Draw calls, downtown (camera/shadow 0/1/2) | 1101/317/428/578 | 1146/323/434/597 (unchanged work) |
| GPU time (timestamps) | 2.89 / 1.24 ms | 2.63 / 1.26 ms |

Picture with BC blocks vs decoded RGBA8: mean difference 1.3/255; 0.15% of pixels differ by more than 24/255, at
alpha-tested trees and railings where the retail mips replace box-filtered ones.

## What was added

* `crates/viewer/src/perf.rs`: one-second windows reduced to fps, mean, p50, p95, p99, max, stalls (>50 ms), CPU
  split (frame, simulation, render), draws, triangles, instances, texture MB (and how many are BC), streamer MB,
  process RSS, render scale, fps target, governor step, Android thermal status and headroom. Written to CSV with
  `--perf-log FILE` (on by default on Android: `perf.csv` next to `bp_viewer.log`) and drawn with `--perf-overlay`
  (F3, or a three-finger tap). An end-of-run / every-5-minutes "sustained performance" line separates the first
  minute (cold) from the rest and the last 5 minutes.
* `BP_PROFILE` now also splits the fixed step (car physics, traffic, police, rest) and GPU uploads by source.
* `crates/viewer/src/quality.rs`: presets and the governor (below).
* Android thermal API (`AThermal_*`, Android 11/12+) and display rate (`ANativeWindow_setFrameRate`, Android 11+),
  both looked up with `dlsym` so the APK still loads on Android 9/10.
* `bp-tex <dir>` texture audit (formats, sizes, single-mip textures, opaque-with-alpha, duplicates, memory, mip
  layout check).

## Presets (`--quality`)

| Switch | low | medium (Android default) | high | ultra |
| --- | --- | --- | --- | --- |
| fps cap | 30 | 60 | 60 | 90 |
| render scale (min) | 0.7 (0.5) | 0.75 (0.5) | 0.9 (0.6) | 1.0 (0.7) |
| texture quality (top mips dropped over 256 px) | 1 | 0 | 0 | 0 |
| shadow map (shift) / cascades | 1024x768 / 2 | 2048x1536 / 3 | 2048x1536 / 3 | 4096x3072 / 3 |
| reflection faces a frame | 1 | 1 | 3 | 3 |
| draw / prop / traffic distance | 350 / 150 / 160 | 450 / 220 / 220 | 600 / 300 / 260 | 700 / all / all |
| LOD scale | 0.6 | 0.75 | 0.9 | 1.0 |

`medium` is exactly the phone defaults that shipped before presets. These are first tunings; tune with phone
measurements. Any single switch after `--quality` overrides it; `custom` (desktop default) applies nothing.

**Governor** (`--auto-quality`, Android default): dynamic resolution moves first; when the 95th percentile stays over
1.2x the target for 3 s with the scale at its floor (or thermal status >= moderate / headroom >= 0.95, then at most a
step per 20 s), it steps down: 2 shadow cascades, 1 reflection face, shorter prop/traffic range, shorter draw distance
and earlier LODs, then the next lower fps target (120/90/60/40/30) twice. After 30 calm seconds at full scale it
steps back up; a step up that fails doubles the wait (to 240 s).

## Build, install, run, profile

```bat
tools\android\build-apk.cmd
adb install -r target\release\apk\burnout_runtime.apk
adb shell am start -n dev.burnout.runtime/android.app.NativeActivity
adb logcat -s burnout
adb pull /sdcard/Android/data/dev.burnout.runtime/files/logs/perf.csv
```

Settings persist in `/sdcard/BurnoutRuntime/args.txt` (e.g. `--quality high --perf-overlay`). An empty
`/sdcard/BurnoutRuntime/profile` file turns on `BP_PROFILE` and `BP_GPU_PROFILE`. `BP_NO_BC=1` (desktop) uploads RGBA8
for comparison; `BP_BACKEND=vulkan|gl` forces a backend.

Desktop benchmark routes used here:

```bat
set BP_PROFILE=1& set BP_NO_VSYNC=1
bp-viewer --world --drop-car --at 2040,-1060 --drop-height 0.3 --auto-throttle 1 --auto-boost --frames 2400
bp-viewer --world --at 2364.8,23.2 --frames 900
bp-viewer --world --at 2364.8,23.2 --autofly 20
```

## Not done / next

* `world interactions` (breakable props, `props.update`) costs ~1 ms per tick on PC all the time, damaged or not:
  the largest remaining constant in the fixed step. A benchmark route that cannot pin the car against a wall would
  give cleaner sustained numbers. 15/30-minute runs and rotation were not done.
* GPU: the scene pass (~11 ms at 0.75 scale) is the largest GPU cost on the phone.
* Crash-time physics (18-30 ms for ~2 s) is the worst single frame cost on the phone.
* Draw-call count is unchanged: merging static world meshes per cell, or a coarser shadow cascade 2, are the next
  levers; occlusion culling was not attempted (no measurement yet that it would pay on a phone).
* 528 textures over 64 px ship with a single mip level and still get CPU-built mips as RGBA8.
* GPU timing on the phone is opt-in and stalls; a non-stalling ring of query sets would let the governor use GPU time.
* Device-loss recovery is not handled.
