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
