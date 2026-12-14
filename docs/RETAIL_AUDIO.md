# Retail audio in the Rust runtime

Implemented 2026-10-05 in `D:/burnout-runtime/crates/viewer/src/audio/`.
Both Rust launchers share the player through `viewer::run()`.

## Available now

- Player-car engine: the selected VehicleList engine, numeric AssetGuid-to-AttribSys hash,
  native Ginsu2 acceleration/deceleration decoding, RPM/cycle tables, grain crossfades,
  authored RPM/volume curves and LoopModel partials with RPM/throttle gain and pitch graphs.
- Tyres: the first retail SKIDS ABK subsong, looped and controlled by attached wheels'
  grounded skid amount and vehicle speed. Sound fades when the wheels leave the road.
- World sound: 221 emitter placements loaded by the source's `TRK_UNIT{n}_Emitter`
  resource name, 38 referenced waves, packed radii, the authored distance curve and stereo panning.
- Ambience beds: the retail 256x256 region map, source world rectangle and region-name table,
  five-second selection interval, two-second fade between beds, looping stream playback.
- EA Trax: 91 available song records, registry-resolved SNR/SNS pairs, automatic track advance,
  F7 to skip, master/music controls and music ducking while speech plays.
- Voice: queued named retail speech streams through `Audio::queue_voice()`, plus `--voice`
  for startup playback. No speech is synthesized.
- Background codec worker and SHA-256 cache; file access and decoding stay outside the audio callback.
  Large PCM music/ambience buffers are shared with playback, including loops.

The retail install remains read-only. Generated PCM goes in
`%LOCALAPPDATA%/burnout-runtime/audio-v1/` by default. First decoding of a long stream
can take several seconds; later playback uses the cache.

## Run

From `D:/burnout-runtime`:

```powershell
.\run.cmd run -p app --release -- --world --drop-car --drop-height 0
.\run.cmd run -p app --release -- --world --drop-car --music-track Adam_Ant --voice AFB_12_GEN
.\run.cmd run -p app --release -- --world --drop-car --no-music
```

`--audio-volume 0.7` is the default; `--no-audio` disables output and decoding.
`--music-track` and `--voice` take stream identifiers, without `.SNS`.
F7 skips to the next EA Trax track. Screenshots and vehicle CSV runs remain silent.

The Windows EA decoder was installed locally in `tools/audio/vgmstream/`.
The binaries are git-ignored; `tools/audio/setup-decoder.ps1` installs official
vgmstream r2117 and checks the pinned archive SHA-256. It preserves the package's
COPYING file. Alternatively set `BP_AUDIO_DECODER` to a vgmstream CLI executable.
Native Ginsu needs no external decoder; the remaining compressed formats do.
Android uses native Ginsu plus a prepared PCM cache at `/sdcard/BurnoutRuntime/audio-v1`.
Prepare it on Windows with `bp-audio-check --game-dir <install> --output <cache> --prepare-mobile-cache`
and copy that directory and the retail `SOUND` folder to the phone. Cache keys hash the compressed
bytes, not their platform-specific paths. The Android APK does not run the Windows decoder;
missing cache entries report an error instead of silently substituting synthesized audio.
`BP_AUDIO_CACHE` can override the desktop cache location.

## Verification

```powershell
.\run.cmd check --workspace --all-targets --locked --offline
.\run.cmd test --workspace --locked --offline
.\run.cmd build --release -p viewer -p app --locked --offline
.\run.cmd run -p viewer --bin bp-audio-check --offline -- --game-dir "D:\Games\Burnout Paradise" --output "build/audio-check" --stream AFB_12_GEN
```

Headless installed-data output is retained in `D:/recomp/build/audio-validation-final/`:

| Artifact | Channels / rate | Duration | Peak PCM16 |
|---|---|---|---|
| engine-rpm-sweep.wav | mono / 44100 Hz | 12 s | 2900 |
| tyre.wav | mono / 44100 Hz | 2.489 s | 32767 |
| ambient.wav | mono / 22050 Hz | 2.514 s | 26778 |
| regional-ambience.wav | stereo / 48000 Hz | 382.496 s | 32767 |
| stream.wav (AFB_12_GEN) | mono / 48000 Hz | 19.602 s | 32767 |

The 20-second live audio smoke run opened the output device and logged the retail tyre bank,
TwinBridges region bed, Guns_And_Roses music and AFB_12_GEN speech. This establishes
decode and output-path execution; it is not a listening comparison against retail.

## Remaining retail behavior

This is an asset-backed playback integration. Engine idle/load/deceleration,
vehicle boost/speed layers, impulse-driven collision samples, nine road loops and
up to eight spatial traffic engines are now connected to the game.
Full AEMS/CSIS execution, EQ/reverb/occlusion, scrape granulation, exhaust/backfire,
exact boost-in/out one-shots and clutch/shift graphs remain unrecovered. Traffic
speed/load and road controls use documented host adapters. Skid-bank selection,
special ambience overrides and progression/race/DJ speech scheduling remain partial.
No synthetic placeholder effects are used.

See [Vehicle audio repair report](VEHICLE_AUDIO_REPAIR_REPORT.md) for implementation,
measured performance, verification evidence and remaining fidelity limitations.
Source references used: `CgsID`, `VehicleListEntry::GetEngineKey`,
`GinsuSynthData`/`GinsuPlayer`, `HybridExhaustControl`, `DualGinsuEffect::LoopOutputs`,
`SoundWorldScene`/`EmitterStateManager`, `EmitterEffect::ProcessUpdate`,
`WorldMap2D`, `AmbienceControl` and `AmbienceEffect` in `D:/recomp/b5-decomp/src/`.
Actual PC asset layouts were checked before reading these records; the C++ reference
targets X360, while this player reads PC Ultimate Box data.

## Android phone verification, 2026-10-05

Built and signed the ARM64 APK with `cargo apk build -p burnout-android --release`
using Android NDK 27.3.13750724, then installed it on the connected CPH2767 phone.
All 15 focused audio tests passed, including cache-only playback with no decoder
and a relocated SNS path. Prepared all 834 registered streams plus the engine
partials, tyre bank and emitter waves: 878 PCM files, 6,006,430,366 bytes.
Copied `SOUND` and this cache to `/sdcard/BurnoutRuntime`, then launched the app.
The phone session logged the retail tyre bank, TwinBridges ambience,
Guns_And_Roses music and AFB_12_GEN voice with no audio decode errors. This is
startup/output-path verification; a listening comparison remains a user check.
The temporary startup-voice argument was removed after verification.

To prepare another phone, build `bp-audio-check` and use:

```powershell
.\tools\audio\setup-android-audio.ps1 -GameDir 'D:\Games\Burnout Paradise' -Device <adb-serial>
```

Cache preparation now includes loop waves for all engine bundles, nine road loops,
vehicle effects, collision samples and all 834 streams. Ginsu grains remain native.

## Placeholder removal, 2026-10-05

Removed the synthesized impact/scraping/glass/metal/wheel-detachment generator,
its buffers and playback API, and all seven event submission sites. Retail
engine, tyre, emitter, region, music and voice playback remains enabled.
The workspace all-target check passed. The signed Android release APK was
installed and launched on CPH2767; its session logged the retail tyre bank,
Guns_And_Roses music and TwinBridges/Downtown region beds without audio errors.

## Vehicle audio update, 2026-10-06

Rebuilt and installed the signed ARM64 APK on CPH2767. Its 2,150-file PCM cache
includes all engine loop waves and the new road/boost/collision layers. Startup
loaded these banks and nearby traffic engines without audio decode errors.
AudioFlinger confirmed active stereo output. The complete workspace passed 355
tests with two existing ignored tests. Detailed measurements and fidelity limits
are in the repair report; full-game stable 120 FPS is not established.
