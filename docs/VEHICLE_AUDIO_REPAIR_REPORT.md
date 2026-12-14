# Vehicle audio repair and port

## Cause

The device/output path works. The default retail engine deliberately has zero
off-throttle Ginsu acceleration gain and zero deceleration contribution at idle.
Its ten authored loop partials supply idle sound. Engine initialization previously
depended on unrelated stream/ambience/map loading, and partial decoding came after
that work. A further unexplained 0.35 multiplier reduced the engine and loop mix,
while music used a substantially louder bus setting.

Traffic had no audio source. Boost and collision audio paths were absent after
the synthesized crash placeholders were removed.

## Implementation

- Separate engine loading from optional world/music data; decode idle partials first.
- Restore authored idle gear and deceleration-band rules; normalize RPM deltas to
  audio RPM at the reference update rate and average three samples.
- Correct Ginsu requested pitch outside the recorded band and old-grain crossfade rate.
- Remove extra engine attenuation; lower music and retain speech ducking.
- Add vehicle-selected authored boost/gear-whine loops, BoostUrban and the PC
  SenseOfSpeed SlipStream layer. Persistent loops use real boosting, hold gates,
  bounded release fades, crash and reset controls.
- Parse the authored 38-bin collision list, 359 layered splices and 368 shared
  samples. Select by actual contact impulse, material, orientation, fatality and
  game/camera context. Debounce repeated contacts and bound one-shots to eight.
- Feed world and traffic impulses plus glass/panel/wheel damage transitions to
  retail collision playback. Reset clears cooldowns and active effects.
- Resolve the 20 authored surface records and nine road loops from actual wheel
  contacts, including left/right routing, surface envelopes and airborne fade.
- Keep player sound centered; use the active camera listener for world/traffic.
  Maintain at most eight nearby traffic engine instances with distance/pan control,
  shared asset caching, stale-load rejection and failed-asset suppression.
- Reuse the rodio output with a finite soft clipping knee. This is a memoryless
  output guard, not the original DSP graph or a lookahead compressor.

## Performance

Own callback controls use atomics, not mutexes. Loaded-message processing is bounded,
spatial emitter calculations run at 20 Hz with reused storage, and source PCM is
shared. Inactive partials skip PCM interpolation. Collision queues reserve storage;
there is no file loading or decompression in the game or device callback. Rodio's
Player wrappers still have library-internal synchronization.

The initial desktop component benchmark rendered eight engines and all ten
partials per engine for two seconds in 0.397173 seconds (19.859% of a CPU core in
real time). It excludes the complete device/renderer path and is not 120 FPS proof.
After skipping interpolation for inactive partials, the final release benchmark
rendered the same workload in 0.207110 seconds (10.355% of one desktop CPU core).

## Files

`D:/burnout-runtime/crates/viewer/src/audio.rs`, `audio/catalog.rs`,
`audio/ginsu.rs`, `audio/vehicle_effects.rs`, `audio/collision.rs`, `audio/road.rs`,
`audio/engine_diagnostics.rs`, `audio_check.rs`, `lib.rs`, `traffic.rs`, and
`D:/burnout-runtime/crates/bp_vehicle/src/lib.rs`.

## Verification

The final workspace run passed 355 tests, with zero failures and two existing
ignored tests. The final viewer suite passed 68 tests. Real-source
rendering verified idle/load/throttle/coast/deceleration and a continuous
launch/shift/deceleration sequence. At master 0.7, idle RMS was 0.0229159
(-32.80 dBFS), full-throttle RMS 0.0531453 (-25.49 dBFS).

Actual authored collision selection returned small at 600 N s, medium at
2,500/5,000 N s and heavy at 12,000 N s. Boost edges, hold/release/crash/reset,
collision contact spam/reset, stereo controls, limiter bounds and source termination
have tests. Evidence is in `D:/recomp/build/vehicle-audio-validation/` and build logs.

## Final builds, live profile and phone installation

Both desktop release binaries and the signed ARM64 Android APK built successfully.
The CPH2767 phone received the new APK and 1,272 additional PCM files; 878 cache
files were reused. The cache now contains 2,150 files (6,203,031,606 bytes).
The app is running with the normal touch controls. Its new startup session loaded
all nine road loops, 38 collision bins/359 splices/368 shared samples, three
vehicle effect layers, multiple traffic engine assets, music and regional ambience.
There were no audio decode errors or panics in that session. Android AudioFlinger
confirmed an active stereo 44,100 Hz track for the app. This establishes playback
execution, not subjective listening acceptance.

An unthrottled desktop driving/camera profile with graphics, traffic and audio
enabled recorded mean 7.29 ms (137 FPS), median 6.64 ms, p99 16.18 ms,
p99.9 31.89 ms and worst 39.98 ms over 2,339 measured frames. 20.6% of frames
exceeded the 8.33 ms budget, so stable 120 FPS has not been achieved. The log
reported audio-update block averages of 0.01 ms and a maximum of 0.28 ms.
The run also exercised actual glass damage, detached parts and changing traffic sources.
Logs: `D:/recomp/build/vehicle-audio-live-profile.log`,
`vehicle-audio-phone.log`, `vehicle-audio-phone-audio-flinger.txt`, and
`vehicle-audio-workspace-tests-final.log`.

## Remaining fidelity and validation limits

Full AEMS/CSIS execution, EQ/reverb/occlusion, scrape granulation, exhaust/backfire
and exact boost-in/out one-shot identities are not yet recovered. Traffic uses a
documented per-vehicle Ginsu speed/load adapter; the original uses its traffic
AEMS bank. Road speed/crossfade control is a host adapter around authored surface
data and samples, rather than complete AEMS program execution. Full clutch/rev
limiter/shift-transmission sound graphs and some collision distance/phase filters
remain. No fabricated audio replaces these missing layers.

Engine component timing cannot establish stable 120 FPS for the complete game.
Listening acceptance, every requested real driving scenario, and level/race reload
acceptance must be kept distinct from source tests and rendered PCM proof.
