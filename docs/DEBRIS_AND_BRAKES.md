# Road debris and original wheel brakes

## Brakes

The user supplied a retail screenshot showing drilled discs. Checking the decomp wheel
render block (BrnRaceCarEntityModule_Render.cpp:1393-1400) identified the actual omission:
wheel states are clamped to LOD 1 even when body LOD is 0. Rust was selecting wheel state 0.
In WHE_6220650_GR.BNDL, state 1 adds a 40-vertex mesh with material 0x94952969 and brake
atlas 0x930d081e, loaded from VEHICLES/VEHICLETEX.BIN. The atlas includes the drilled disc
and Nakamura caliper. State 0 does not include this mesh.

The viewer now selects at least wheel state 1, preserves distant LOD selection and bounds
requests to available states. All procedural disc/caliper submissions and their mesh module
have been removed. Detached wheels and post-repair debris use the corrected wheel selection.
Stationary wheel shaders receive zero blur interpolation; fast wheels retain the blurred pass.

WheelGraphicsSpec imports resolve by slot (+4 wheel, +8 optional model), rather than resource
id order. The decomp/DWARF names +8 mpCaliperModel, but its RenderRaceCar wheel block submits
only +4. The drilled brakes are part of that wheel's state-1 renderable. The earlier claims
that a procedural replacement was necessary or that +8 was confirmed as a damaged tyre
were incorrect. This correction replaces the earlier generic discs and red calipers.

Validation on 2026-10-05: 36 viewer tests passed, including a resource-backed regression
showing the brake atlas absent from state 0 and present in state 1. Release viewer built.
Offscreen Vulkan renders covered the Ikusa driving view and CARBEAGT static preview.
Evidence, before/after snapshots and build/test logs: D:/recomp/build/brake-reference.
No exact lighting match or complete retail gameplay parity is claimed.

## Debris and hinged panels

- Free wheels and fully detached panels transfer into a world debris pool before repair.
  Hinged panels remain with the car. Up to 96 bodies are retained; repair does not clear them.
- Debris keeps meshes, frozen dents/scratches, transform, and linear/angular velocity.
  Independent mesh copies prevent car repair from repairing road debris. Source GPU models
  remain pinned while their textures are in use; retired copies are freed.
- Free-body contact substeps include linear and rotational travel (up to 128 per tick).
  Drag is normalized to elapsed time. Settled debris sleeps and wakes near the player car.
  Contacts cover static collision geometry and an approximate player-car box; interactions
  between debris and contacts with traffic are not implemented.
- Detached wheels retain the steered/twisted axle and correct spin direction on both sides.
  Their angular cap is 200 rad/s, replacing the old 10 rad/s limit.
- Hinged panels include road contacts and sweep their predicted angular travel in contact
  steps of at most 0.02 metres (capped at 128). Surface samples include corners, edge midpoints
  and face centres. Normal constraints project onto the hinge's contact lever arm, respect
  authored angle limits and oppose inward velocity. Penetration stress feeds joint breaking.
  This fixes the previous upward-normal exclusion and rest-direction-only projection.
  The vehicle solver still owns car translation/rotation: this is an angular hinge constraint,
  not a fully coupled rigid-body joint solver.

Previous targeted validation: 67 bp_deform/bp_vehicle/viewer tests passed, including an
upside-down hood at the road, a fast hinge over a two-sided thin road and wall contact.
A synthetic crash retained two loose wheels across repair and another 120 simulation steps.
Physics evidence: D:/recomp/build/brakes-hinge-fix. These checks are separate from interactive
crash acceptance; the native-brake correction does not alter those physics routines.

To reproduce the repair/debris diagnostic using the user-owned game install:

```powershell
.\run.cmd run --release -p viewer -- --game-dir "<install>" --world --drop-car --sim-steps 60 --dent 80 --dent-side front --repair-after-dent 120 --screenshot debris.png --no-crash-cam --no-pfx --draw-distance 200 --env-faces 1
```

--repair-after-dent N requires --dent, --drop-car and --screenshot. It repairs after the
synthetic impact and advances N more physics steps.
