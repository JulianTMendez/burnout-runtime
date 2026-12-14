# Vehicle brake lights and indicators

The shared Rust driving viewer (`bp-viewer` and the app launcher) renders the
player car's lamps from the installed `corona_atlas` texture and the vehicle
deformation spec's `light_locators`. It uses the authored brake/indicator atlas
pages, sizes, distance scaling/fade, camera-facing quads, directional culling and
0.5 m depth bias. Running lights and reverse lamps use the same path.

Controls while driving:

- Service brake: **S / Down arrow**, or the touch brake button. Handbrake alone
  does not switch on the brake lamps. Gear 0 shows reverse lamps instead.
- **Z** toggles the left indicator; **X** toggles the right indicator. Selecting
  the other side switches sides. Key repeats do not restart the blink.
- **I** switches indicators off. Crash reset clears the indicator state.
- On phones, the two small amber arrow buttons above the steering buttons toggle
  left/right indicators. Tap the selected side again to switch it off.
- `--indicator left|right|off` sets the initial signal, including screenshot runs.

Indicators use the original exclusive left/right latch and timer: on below
0.25 seconds, off through 0.5 seconds, reset to zero only above 0.5 seconds.
The timer advances at fixed simulation steps, so slow motion and pause follow
game time. Lamps follow interpolated body/damage poses and hinged parts; fully
detached panels lose their powered lamps. The additive effect pass tests scene
depth and does not write depth or cast shadows.

Source references in `D:/recomp/b5-decomp/src`:

- `GameSource/World/EntityModules/RaceCarEntityModule/BrnActiveRaceCar.cpp`:
  `SetIndicatorState` (ARTIST 0x822A52B0), `UpdateIndicators` (0x822A5340),
  `UpdateFromRaceCarState` brake/reverse selection.
- `BrnRaceCarEntityModule_Render.cpp`: `SubmitCoronasForRaceCar` (0x822D1600).
- `GameSource/Graphics/BrnCoronaManager.cpp`: `AddCorona` (0x823FD270).
- `BrnCoronaTypeParams.cpp` and `rwgcoronaatlasuvs.inl`: player archetypes and UVs.
- `GameSource/Effects/Curves.cpp`: the piecewise linear `SmoothStep` size curve.
- `BrnDeformableObject_IKSkinning.cpp`: `UpdateLocator` (0x825E0EC8).

The reconstruction's cited assembly and data evidence were available for this
port; raw `.ida-exports` were absent on this checkout. This is source-port
evidence, not a retail frame-for-frame comparison. Player route guidance is not
yet wired into the Rust runtime, so indicators are manually controlled. Traffic
vehicle lamps and police strobes are outside this implementation.

Repeatable render check (use the built viewer):

```powershell
target/release/bp-viewer.exe --world --drop-car --no-traffic --drop-height 0.5 --start-speed 10 --auto-brake 1 --sim-steps 1 --no-chase --yaw 180 --pitch 8 --dist 5 --indicator left --screenshot lights.png
```

Tests cover exact blink boundaries, repeat/switch behavior, brake/reverse/running
selection, retail UVs and distance scaling, decoding the installed atlas and real
CARBB1GT locator placement. Asset-backed tests skip when the install is absent.

Validated on 2026-10-06: 215 viewer/vehicle unit tests passed, 2 ignored;
workspace all-target check passed. Release screenshots confirmed brake lamps,
left/right selection and the indicator off phase using the installed assets.
Both bp-viewer and burnout_runtime release executables were rebuilt.

Android update, 2026-10-06: built and signed the ARM64 APK with NDK
27.3.13750724, installed over dev.burnout.runtime on CPH2767, and verified
startup and the new touch controls in a device screenshot. Three focused
touch tests passed. Existing game data, audio cache and args.txt were retained.
