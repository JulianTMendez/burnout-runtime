# Drift behaviour (vehicle_sim::drift)

Implemented from the behaviour documented in the decomp reference (own code, no verbatim port).
Parameters come from each car's vault via `bp_vehicle::Handling::drift_params()` (drift, base and
steering records; names CONFIRMED by exact hash, 17 fields still unnamed).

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
- Torque/inertia and damping scales are a placeholder body inertia; NOT validated against the game.
