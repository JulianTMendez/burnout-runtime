# Damage and handling: does damage degrade the player car?

Scope: C++ decomp at `D:/recomp/b5-decomp/src`, Rust at `D:/burnout-runtime`.

## Verdict

The original degrades handling only through the four wheel states, and only while
`mbCrashing` is set (the wheel ladder in `DeformableObject::UpdateWheels` runs its
twist/detach branches only when crashing). There is no damage input to steering,
engine torque, top speed, tyre grip coefficients, or stability/anti-roll terms. The
damage that does exist is:

1. Wheel detached (`mu8State == 2`): the wheel is removed from suspension, tyre
   friction, drive, traction lines and the wheel-plane fit. The load is redistributed
   to the grounded wheels (mass is conserved).
2. Wheel twisting (`mu8State == 1`, "being twisted"): the wheel's spin is forced to
   zero. This is an aliasing effect, see finding A below.
3. Wheel tag-point displacement: each frame `UpdateWheels` copies the body's deformed
   tag point x/z into `Wheel::mPosition`. Suspension spring position and penetration
   and the friction lever arms read `mPosition`, so a bent or pushed-in body changes
   spring compression and lever arms (not grip, steering or power).

Nothing else was found. The only "damage" value in the RaceCar/showtime code is the
strength budget (`mfDamageBudget`), which is a showtime resource, not handling.

## What was searched

- `grep -i damage|deform|bent|misalign|detach` over `GameSource/Physics` (100 files,
  mostly SharedIO and deformation glue).
- `grep damage|bent|mbWheelDetached|Toe|Camber|DamageScale` over
  `VehiclePhysics/` (Engine.cpp, VehiclePhysics.cpp, RaceCarPhysics.cpp,
  BrnSimpleVehiclePhysics.cpp, Wheel.cpp): only `mfDamageBudget` hits.
- `grep mu8State`, `Twist(`, `Detach(`, `Attach(`, `mStreamedPositionPlusTwistAmount`,
  `miNumBrokenWheels`, `mbForceWheelsToDetach` over the whole tree: writers are only
  in `DeformableObject` (`BrnDeformableObject_Update.cpp`, `..._Lifecycle.cpp`).
- Steering: `GetSteeringAngle` has no damage input; `ModifyControlsForSteeringWheelInput`
  is input-only.
- Engine: `Engine.cpp` has no wheel or damage input (`lvfRearWheelRadius` is dead, Engine.h:99).

## C++ mechanics (with citations)

Wheel state (`Wheel.h:50-54`, `:170-175`, `:318`): `eWheelInertiaTypeDriven = 0`,
`eWheelInertiaTypeLocked = 1`, `eWheelInertiaTypeDriven_Burnout = 2`. The state byte
`mu8State` at `+0xD7` is written only by `Attach()` (0, `Wheel.h:173`), `Twist()` (1,
`Wheel.h:174`, also zeroes `mIntegrationVariables.x`) and `Detach()` (2, `Wheel.h:175`).
Nothing writes the "Locked" value to the byte.

Detach/twist ladder, `DeformableObject::UpdateWheels` (`BrnDeformableObject_Update.cpp`
~2770-2950):
- Skip if `IsDetached()` (~2804). Set wheel position to tag x/z and wheel own y (~2798).
- Only when `IsCrashing()` (`lbz 0x710`): attached arm calls `Twist()` when
  `ShouldDetachWheel(tag) || mbForceWheelsToDetach` (~2854), with a random twist limit
  `RandomVecFloat * KVF_MAX_TWIST_ANGLE` (~2857).
- Twisting arm (~2841-2911): twist amount `= (|offset|^2 - thresholdSq) * 2*2*2` (~2809),
  clamped to `[0, limit]` (`SetTwistAmount`, ~2896). Detach if amount > limit and speed >
  `KVF_MIN_SPEED_FOR_WHEEL_DETACH` (~2925 region), or in showtime with `ShouldDetachWheel`,
  or `mbForceWheelsToDetach`. On detach: `Detach()` (~2934) and a `DetachedWheelManager::DetachWheel`
  debris part.
- `mbForceWheelsToDetach` is set randomly by the deformation event path
  (`BrnDeformableObject.cpp:225`).

Physics gates on `mu8State == 2` (detached skip), all in `VehiclePhysics.cpp`:
- drive push (4891), suspension pass 2 (5314, "skip the wheel entirely"), pass 3 (5414),
  penetration (5296), grounded-wheel lists (5479, 5558, 5615), traction/friction (5664, 5717),
  `CalculateNewWheelPlane` early-out (`BrnSimpleVehiclePhysics.cpp:881-884`, one detached
  wheel voids the wheel-plane fit), `AddTractionPoint` (`BrnSimpleVehiclePhysics.cpp:399`).
- Load conservation (`VehiclePhysics.cpp:5193-5240` comment, pass 1): detached wheels'
  scalers count as grounded, so the remaining wheels carry the full body mass.

Wheel position from deformation (`BrnDeformableObject_Update.cpp` ~2798): `mPosition.xz`
= tag point, `mPosition.y` = wheel's own y. Used by:
- spring position `-((mPosition.y - streamed.y) + restDisplacement)` (`VehiclePhysics.cpp:5357`);
- compression/penetration `mPosition.y - streamed.y` (`VehiclePhysics.cpp:5562`);
- friction lever arm `omega x (R * mPosition)` (`VehiclePhysics.cpp:1235` region, crash path).
Friction application points use the streamed x/z (`VehiclePhysics.cpp:705`), not mPosition.

Twist angle (`mStreamedPositionPlusTwistAmount.w`) is used only in the render transform
`GetWheelsWorldTransfrom` (`BrnSimpleVehiclePhysics.cpp:677`, twist about Y at ~718). It
does not feed forces.

### Finding A: twisting wheels have spin forced to zero (console alias)

The inertia/friction code tests `mu8State == eWheelInertiaTypeLocked` (value 1):
- `Wheel::UpdateVelocity`: `if (mu8State == eWheelInertiaTypeLocked) lfResult = 0`
  (`Wheel.cpp:450`, the spin result is zeroed).
- `Wheel::ApplyFrictionReaction`: `if (mu8State == eWheelInertiaTypeLocked) lfNewOmega = 0`
  (`Wheel.cpp:565`). The asm comment (`Wheel.cpp:530-540`) says the console compares the
  byte to 1 (`vsel` against `unk_8327F240[(mu8State==1) ? 0x10 : 0]`).
So a wheel in state 1 (twisting, set by `Twist()`) has its spin forced to 0 on every
integration step while it is twisting. Detached (state 2) wheels are skipped earlier.
`VehiclePhysics.cpp:1087` (the active-contact gate) tests only `!= Burnout (2)`, so a
twisting wheel is still "active" for friction; it just does not spin. Caveat: the
handbrake lock is not written through `mu8State` (no writer found), so the alias is
only the twist case. This is a faithful reading of the asm comments, but I have not
confirmed it against a running console trace.

### Damage budget (not handling)
`RaceCarPhysics.cpp:328` `KF_DAMAGE_BUDGET_SCALE = 0.06`, `:431` seed,
`:1313` `mfDamageBudget = 0.06 * lfPlayerCarDamageLimit`, `RaceCarPhysics.h:442-510`.
Showtime strength budget only; no reference from any handling path.

## Rust state

- `crates/vehicle_sim/src/any_car.rs:236-240` `detach_wheel(i)`: sets
  `susp.wheels[i].detached = true`. Nothing else: no load removal beyond the suspension
  skip, no spin change.
- `suspension.rs:269, 324, 335, 365, 414, 450, 476, 495, 518, 539`: detached skips in
  suspension compression, load, friction and traction (mirror the C++ state-2 gates).
- `car.rs:945-947`: wheel-plane fit voided by any detached wheel (matches
  `CalculateNewWheelPlane`). `car.rs:753-754`: reset clears `detached`.
- `crates/bp_deform/src/parts.rs:163` `WheelRuntime.twisted`, `:868-919` `step_wheels`:
  replicates the crash-only twist/detach ladder (`excess * 8.0` matches `2*2*2`,
  limit `rand * MAX_TWIST_ANGLE`, showtime detach, speed gate). It produces the detach
  events (returns indices) and the free debris body.
- Viewer: `crates/viewer/src/lib.rs:1359-1361`, `:1443`, `:1465` call
  `sim.detach_wheel(i)` for each event. No call writes twist state into the car.

### Gaps against the original
1. Twist (state 1) is not transferred to `vehicle_sim`. The twisting wheel keeps full
   spin, unlike the console (Finding A). `wheels.rs` `locked` is handbrake-only, and
   `car.rs:455` resets it every frame.
2. Tag-point displacement of a non-detached wheel is not written to `vehicle_sim`:
   I found no writer of `WheelState.pos` from `bp_deform`. The console's bent-wheel
   spring compression and lever arms (`VehiclePhysics.cpp:5357`, `:5562`) therefore
   have no Rust counterpart. (Search: grep for `detach_wheel`, `.detached`, `streamed`,
   `wheel_detached`, `twisted` across the workspace.)
3. Detached driven wheels: the console skips them in the drive push (4891). Rust
   `detach_wheel` only sets the flag; I did not verify that engine torque to a detached
   wheel is zeroed in `car.rs`. Check before relying on it.
4. Random `mbForceWheelsToDetach` (`BrnDeformableObject.cpp:225`) is not in Rust.

## Implementation status

Nothing changed in code. The Rust fix for Finding A touches `wheels.rs` and `car.rs`,
which are outside the files this task owns (`any_car.rs`, `vehicle_damage.rs`,
`suspension.rs`).

## Exact patch for the lead (Finding A)

1. `crates/vehicle_sim/src/wheels.rs`, struct `WheelDyn`: add
   `/// Twisting after a crash (console mu8State == 1): spin forced to zero.`
   `pub twisted: bool,`
2. `wheels.rs` in `update_velocity` (the block at ~line 91) change
   `if self.locked {` to `if self.locked || self.twisted {`.
3. `wheels.rs` in `apply_friction_reaction` (~line 108) change
   `if self.locked {` to `if self.locked || self.twisted {`.
4. `wheels.rs` or `any_car.rs`: add `AnyCar::twist_wheel(&mut self, i: usize)` that sets
   `c.wheels[i].twisted = true` and `c.wheels[i].omega = 0.0` (C++ `Twist()` zeroes the
   spin, `Wheel.h:174`). Clear `twisted` in `car.rs:753` alongside `w.detached = false`.
5. Viewer (lib.rs ~1359): when `bp_deform` reports wheel `i` twisted (expose
   `WheelRuntime.twisted` via a `wheel_twisted(i)` accessor in `parts.rs`), call
   `sim.twist_wheel(i)`. This is a viewer change, not a vehicle_sim one.

Not yet tested: no test was written because no code changed. A test for the patch would
drive a `WheelDyn` with `twisted = true` and assert `omega == 0` after
`update_velocity` and `apply_friction_reaction`.
