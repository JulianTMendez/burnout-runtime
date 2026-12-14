# Drift behaviour (vehicle_sim::drift)

Implemented from the behaviour documented in the decomp reference (own code, no verbatim port).
Parameters come from each car's vault via `bp_vehicle::Handling::drift_params()` (drift, base and
steering records; names CONFIRMED by exact hash). Four drift words are still unnamed (0x40, 0x5C, 0x64, 0x70);
the shipped code never reads them, so they do not affect the physics (`research/vehicle/handling_fields.md`).

Checked against the decomp (VehiclePhysics.cpp: CheckForEnteringDrift 3410, UpdateDriftState 3587,
UpdateDriftScale 3739, ApplyNaturalDriftForces 3241, ApplyDriftYaw 3862, ApplyDriftLatForce 3974,
MaintainDriftSpeed 3289, ApplyDriftForces 4086, UpdateDrift 4133). Matches: the exit guard order and thresholds (handbrake 0.15 s,
static friction 0.0625, speed 10 mph, min-speed and the 1 s no-traction guard, steering-centre test at 0.5 s),
entry (brake and steer > 0.1, handbrake off > 2 s, natural entry cos 0.76..0.985 and yaw < 2), the
counter-steer/normal drift-scale branches with their clamp, the decay and natural yaw torque, the InterpedParam3
quadratic Bezier for yaw torque, the low-steer fall-off, the gas-let-off kick, side-force shape, speed maintenance,
and the angular/sideways damping with pow(damp, 60 dt).

Fixed to match the decomp: the lateral force now uses |DriftScale| from before the step (UpdateDrift
VehiclePhysics.cpp:4148 passes that snapshot to ApplyDriftLatForce via ApplyDriftForces :4191 and :4115). The
old code used the post-step scale, so natural decay could zero the side force in the same step.

Not in the port (C++ has them): collision guard 5 (VehiclePhysics.cpp:3679), world-collision entry gate (:3441),
AI forced drift (`mbForceDrift`), the DoMaintainSpeed/DoApplyTorque flags, and the above-ground validity flag,
which the port approximates with `any_wheel_on_ground`.

Mass and inertia: the side force scales with DrivingMass (base 0x104, VehiclePhysics.cpp:4058). Torque is
converted with the body's world inverse inertia. The C++ body uses a solid-box diagonal (SimpleVehiclePhysics::
SwitchAttribs phase 2, BrnSimpleVehiclePhysics.cpp:975-992; I_xx = m/12 (Y^2+Z^2) with full extents = 2 x
half-extent), and `body::box_inverse_inertia` in this crate computes the same formula. The host must pass the
car's real body half-extents (C++ mHalfExtent, from the model's bounding box; PUSMC01 1.05/0.58/2.41 in the
decomp comments) and the DrivingMass. The earlier "placeholder inertia" note applied to the host's car.rs and
is superseded. No inertia value remains inside drift.rs.

Model: state machine (None / FacingLeft / FacingRight) entered when brake + steering at speed above
`MinSpeedForDrift` and the handbrake latch is not held; a drift scale that grows with steering,
braking and gas and decays naturally; yaw torque = `DriftScaleToYawTorque` Bezier(scale); side force
that peaks at `SideForcePeakDriftAngle` and fades to zero at the angle/speed cutoffs; speed-maintaining
push at entry; sideways/angular damping; a steering pad with speed falloff; the tyres' lateral curve
uses the drift peak slip while drifting.

Measured behaviour (CARBB1GT, 30 m/s, flat ground, tests in `vehicle_sim`):
- brake + full right steer for 0.4 s, then easing to -0.3 steer: drift enters immediately, slip angle
  peaks ~15-19 deg, yaw peaks ~-1.7 rad/s, speed retained (~30 m/s), car straightens after ~1.0 s.
- holding full steer + brake for >1 s **spins the car** (slip angle passes 45 deg, side force fades).
  Whether the original also spins is UNKNOWN; counter-steer input is needed to hold a long drift.
- These numbers come from the code before the lateral-force snapshot fix and before the inertia audit. Re-measure
  after the fix. Nothing has been validated against the running game.

# Boost (vehicle_sim::boost)

Fields (boost record, names CONFIRMED by hash): `MaxBoostSpeed` (mph), `BoostAcceleration`,
`BoostKickAcceleration`, `BoostKickMaxStartSpeed` (mph), `BoostKickMinTime`/`MaxTime`, `BoostHeightOffset`,
`BoostKickHeightOffset`. Units of the accelerations (m/s^2 => force = mass x value) are LIKELY.
Behaviour (from the documented update logic): active while the button is held, speed >= 5 mph and both
rear wheels are grounded; no force at/above `MaxBoostSpeed`. A fresh boost after a 2 s cooldown from a
speed below `KickMaxStartSpeed` gets a kick lasting `clamp(MaxTime*(1 - v/StartSpeed)^2, MinTime, MaxTime)`
at kick acceleration (with a wheelie limiter above 11 deg pitch); afterwards normal acceleration.
Force acts along the forward axis at (0, height, -half length), giving a nose-up torque.
Measured (CARBB1GT from 15 m/s, full throttle, 1.5 s): +5.2 m/s plain vs +17.6 m/s boosted.
Not implemented: the boost meter/rules (`BoostRule`), linear drag while boosting (fields 0x30.. still unnamed),
speed-match. Half length is taken from wheel placement + 0.5 m (placeholder).
