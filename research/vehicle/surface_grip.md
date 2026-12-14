# Surface-dependent tyre grip, roughness and linear drag (E17)

Status: the formulas and the data path are decoded and implemented. The table values were read from the retail
install. The per-car blend factors come from the existing base-record schema. Integration into `car.rs` and the
viewer is NOT done here (owned by other agents).

## Chain (C++ -> data)

1. Surface id. A wheel's road contact carries a collision material word. The surface id is
   `(tag >> 4) & 0x3F` in the C++ source (`VehiclePhysics.cpp:209-212`, `SurfaceIdFromTag`). Checked on data
   (see "Surface-id bit field" below), the id that the runtime uses is bits 20..25 of the polygon `props` word as
   `collision_bp` reads it: `(props >> 20) & 0x3F`. Same as `viewer::surface_id` (`viewer/src/lib.rs:783`).
2. Table index. `KAVF_SURFACE_GRIP[id]`, `KAVF_SURFACE_ROUGHNESS[id]`, `KAVF_SURFACE_LINEAR_DRAG[id]`
   (`BrnVehicleConstants.h:19-21`, `KI_MAX_NUM_SURFACES = 32`, `BrnVehicleConstants.h:16`). Each entry is a
   VecFloat with the scalar splatted to all lanes; only lane x is read.
3. Population. `VehicleManager::ReadSurfaceProperties` (`BrnVehicleManager.cpp:2170-2281`):
   - `surfacelist` (class key `0x42C25F4985B5C4F4`, `Surfaces` attribute `0x0ADCE56EF3DA7F1F`) gives
     `KI_NUM_USED_SURFACES = Num_Surfaces()`. Element `i` is a RefSpec to a `surface` collection.
   - `surface` layout: `PhysicsSurface` RefSpec at +0x40, `GameplaySurface` at +0x58 (`surface.h:89,93`).
   - `physicssurface` layout (`physicssurface.h:19-23`): `+0x00 f32 mfRoughness`, `+0x04 f32 mfLinearDrag`,
     `+0x08 f32 mfGrip`. Read at `BrnVehicleManager.cpp:2251-2257`.
   - `gbReadSurfaceProperties` is set true at the end (`:2281`). Before that, the consumers assert.
4. Lookup and blend, from `VehiclePhysics.cpp`:
   - `GetSurfaceGrip(wheel)` (`:215-231`): `g = KAVF_SURFACE_GRIP[id].x`,
     `blend = mvFront..._Factor.x` if the wheel is front (`leWheel < eRearLeftWheel`), else `.y`,
     `result = 1 - (1 - g) * blend` (`:227`), then `result *= KF_SHOWTIME_GRIP_SCALE.x` (0.4, `:42`) if
     `msbInShowtime` (`:228-229`). The comment at `VehiclePhysics.h:1030` confirms the lerp toward 1.0.
   - `GetSurfaceRoughness(wheel)` (`:234-247`): `rough[id].x * KF_GLOBAL_ROUGHNESS_SCALE (0.2, :243) * blend.z`.
     Feeds `UpdateRoadNoise` (`:285-310`).
   - `GetSurfaceLinearDrag()` (`:250-263`): `drag[id].x * blend.w`. It uses ONE representative contact (the
     above-ground tag, `GetAboveGroundTagLo`), not a per-wheel tag. Used at `:8528`: added to the car drag
     only when `mbAllWheelsHaveTraction`; the drag is then applied as `-drag * |v| * v` (`:8415`).
5. Use in friction. `HandleWheelPairFriction(...)` takes `GetSurfaceGrip(A)`/`(B)` as `lvfSurfaceGripA/B`
   (`VehiclePhysics.cpp:7729-7743`; declaration `VehiclePhysics.h:1081-1085`). The friction cap is
   `adhesiveLimit * surfaceGrip` (`VehiclePhysics.cpp:558`, `:404`). That matches `wheels.rs:169` in Rust.
   Front pair uses the front blend, rear pair uses the rear blend.

## Car-level blend (lanes of `mvFront..._SurfaceLinearDragFactor`)

`VehicleAttribs.cpp:826-832` (and the copy at `:1312-1319`): lanes are loaded from the record:
- `.x` FrontGripFactor = `BP_VA_SRC_F(0x54)` ("SurfaceFrontGripFactor")
- `.y` RearGripFactor = `BP_VA_SRC_F(0x50)`
- `.z` RoughnessFactor = `BP_VA_SRC_F(0x4C)`
- `.w` DragFactor = `BP_VA_SRC_F(0x58)`
Defaults in `VehicleAttribs.cpp:580-583` are `KF_SURFACE_FACTOR = 0.0` (`:173`). With blend 0 the grip is 1.
These are base-record fields of `physicsvehiclebaseattribs` (`bp_vehicle/src/schema.rs:153-156`).
Per car, from `research/vehicle/handling_fields.md`, CARBB1GT: front 0.231, rear 0.75, roughness 0.8, drag 0.1.
The table's min/median/max are 0 / 0.264 / 0.33 (front), 0 / 0.8 / 1 (rear), 0 / 0.8 / 1 (roughness), 0 / 0.2 / 1
(drag). Those are not the same per-car value; the CARBB1GT value is the one used here.

## Data source (retail)

`D:/Games/Burnout Paradise/SURFACELIST.BIN` (type 0x1c vault, 61 collections, decoded with
`attrib_sys::Vault`).
- `surfacelist`: one collection, class `0x42C25F4985B5C4F4`, 20 surfaces.
- `physicssurface`: 8 collections, class `0xFD61B26B2C485337`, layout size 12 each.
- Decoded per surface id (`bp_vehicle::surface_physics::parse_surface_physics`):

| id | roughness | linear drag | grip |
|---|---|---|---|
| 0-10, 12-19 | 0 | 0 | 1.0 |
| 11 | 0 | 0 | 0.5 |

  All 8 raw physicssurface records were dumped with `bp-vault`; the values are (0, 0, 1) for seven and (0, 0, 0.5)
  for one.

## Surface-id bit field (checked)

`collision_bp` reads the polygon word as LE u32. Histogram over all 778,622 WORLDCOL polygons:
- `(props >> 20) & 0x3F`: exactly 20 distinct values, 0..19. Matches the 20 surfaces.
- `(props >> 4) & 0x3F`: all 64 values.
- Byte-swapped variants: 13 and 9 values, not 0..19.
So the shipped id field is bits 20..25 of the Rust `props`. The C++ comments at `VehiclePhysics.cpp:204-208` and
`BrnVehicleManager_TractionLineTests.cpp:358-362` describe the same field through the big-endian halfword view.
Their muValue halfword order (SetAboveGroundTestResult swaps the halves, `BrnSimpleVehiclePhysics.cpp:262-266`)
produces the same id. Use `(props >> 20) & 0x3F` on the Rust side.

## Implemented

- `crates/bp_vehicle/src/surface_physics.rs` (new): `SurfacePhysics {roughness, linear_drag, grip}` and
  `parse_surface_physics(vault_main) -> Vec<Option<SurfacePhysics>>`. Registered with `pub mod surface_physics;`
  in `crates/bp_vehicle/src/lib.rs`. Uses the same surfacelist walk as `parse_surface_fx`.
- `crates/vehicle_sim/src/surface.rs` (new): `SurfaceProps`, `SurfaceBlend`, `SurfaceTable`, `surface_id`,
  `grip_factor`, `wheel_grip(table, id, front, blend, showtime) -> Option<f32>`, `wheel_roughness`, `linear_drag`.
  Pure, 6 tests. `pub mod surface;` in `crates/vehicle_sim/src/lib.rs`.

## UNKNOWN / open

- Roughness and linear drag are zero in every shipped physicssurface record. Only grip 0.5 (surface id 11)
  differs from 1.0. Either the data really is this flat, or the layout beyond +0x08 is read at the wrong place.
  The layout matches the decompiled reader, so the first reading is the working assumption.
- Surface id 11 has grip 0.5. Its name and in-game meaning are not decoded (the `surface` collection carries no
  name in the layout).
- `GameplaySurface.IsWater` (KAB_SURFACE_IS_WATER) is not decoded here. The `gameplaysurface` class key and layout
  were not checked.
- Wet-weather global multiplier: the header comment at `VehiclePhysics.h:1031` mentions one, but the body
  (`VehiclePhysics.cpp:215-231`) has only the showtime scale. Not implemented.
- The car's per-wheel surface id source is not verified for the Rust sim. C++ reads the wheel's own road contact
  tag, filled by AddTractionPoint. The viewer currently raycasts under each wheel (`viewer/src/lib.rs:4647`).
  That is an approximation.
