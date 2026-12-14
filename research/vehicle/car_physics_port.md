# Car physics port (faithful model) - progress

Goal: make the simulated car behave like the original. Method: read the behaviour notes of the original's vehicle physics, re-implement each routine in own code (no verbatim port), and check the result with tests that the routine's own maths predicts (equilibria, conservation, limits). No original game is available to compare against, so "measured" here means measured against the model's own analytic expectations, not against the retail game.

The faithful model is `vehicle_sim::car::Car` (+ `body`, `suspension`, later `wheel`, `engine`, ...). The older placeholder `vehicle_sim::Sim` stays in use by the viewer until the new car reaches parity, then it is replaced.

Update order of the original's driving step (Car::step follows it as stages land):
contacts (traction lines, above-ground ray) -> air stats -> slam/shunt -> road noise -> world inertia -> speed match -> downforce -> boost -> engine -> velocity drain -> steering -> drift -> **suspension** -> wheels (tyre friction) -> air behaviour -> water -> velocity drain -> linear drag -> velocity drain -> wheel effects ... then, outside the vehicle update: gravity + transform integration, contact resolution, **post-simulation suspension**.

## Stage checklist
| # | stage | state |
|---|---|---|
| 1 | rigid body (forces, impulses, integration, box inertia) | done (`body.rs`) |
| 1 | road contact by traction lines; suspension springs, wheel seating, mass distribution, post-simulation repair, hard-landing stabiliser | done (`suspension.rs`), tested |
| 2 | wheels: spin integration, brakes, handbrake lock, differential limiting, wheel inertia | done (`wheels.rs`, `Car::update_wheels`) |
| 3 | tyre friction (`HandleWheelPairFriction`, grip curves, friction cone) | done; surface tables assumed plain asphalt (UNKNOWN) |
| 4 | engine + gearbox + flywheel + clutch + forces onto the wheels | done (`engine.rs`) |
| 5 | steering angle and control shaping | simple rate model when no drift model; drift steering via `drift.rs` |
| 6 | downforce, linear drag | done; surface drag/roughness tables UNKNOWN (treated as zero) |
| 7 | air behaviour (take-off damping, air ram), water | todo |
| 8 | connect drift, boost, crash response to the new car | done: drift + boost in `Car::step`; body contacts through the deformation sensors, world crash test, crash update, crash clock and reset (`contact.rs`, `crash_state.rs`, see `crash.md`) |
| 9 | viewer switch-over | done: `bp-viewer --world --drop-car` now drives the faithful `Car` by default (`--legacy-physics` selects the old placeholder `Sim`); the old `Sim` stays until air behaviour and crash-state physics are ported |

## Stage 1 notes (STRONG unless marked)
- Wheel data: position relative to the centre of mass = streamed wheel position - COM offset, `y += FrontHeight / RearHeight`. Travel stops: `y - max(DownwardMovement, 0.025)` and `y + UpwardMovement`. Radius from the wheel spec scale. Unsprung mass 30 kg.
- Attribute lanes: rest displacement = `SpringLength`, damping = `Dampening`, `UpwardMovement`, `DownwardMovement`, `FrontHeight`, `RearHeight`, `InAirDamping`, landing damping limits, `TimeToDampAfterLanding` (suspension record); `TractionLineLength`, `DrivingMass` (base record).
- Body inertia: solid box from the handling body half extents (deformation spec "handling body dimensions"): `I_xx = m/12 (Y^2+Z^2)` with full extents.
- Road contact: one probe per wheel along the body down axis, from 0.4 m above the wheel centre to `(y - downStop + radius) + TractionLineLength + 1` below it. On ground when `(y - downStop + radius) > |wheelCentre - hit|`; traction when additionally the hit normal's world y > 0.5.
- Mass distribution: scaler_i = (1 - |x_i / dx|)(1 - |z_i / dz|) with dx / dz the distance to the wheel on the other side / other axle (sum = 1); springs k = scaler m g / rest displacement. Grounded springs carry their scaler plus a share of the airborne wheels' mass. Load transfer under braking/cornering is computed but its input is structurally zero in the original (velocity snapshot taken just before), so each wheel's load is `m * scaler` (reproduced).
- Spring step: a = (-c v m - k p + external) / m; v += a dt; p += v dt; force on the body = m a along the body up axis at the wheel position, only while the wheel has traction and a > 0.
- Wheel seating: each grounded wheel is raised by its penetration along body up, stopping at the down stop; a post-simulation pass repeats it, moves the body out of bump-stop penetration, latches hard landings (>0.5 s in the air), damps pitch/roll/vertical speed for `TimeToDampAfterLanding`, adds a restitution -0.7 recovery impulse for springs compressed past the upward travel, and lets an untouched wheel resting on its down stop add its own weight.
- Gravity is applied outside the vehicle update: `v.y -= 9.81 dt` then the transform is integrated (first order, Gram-Schmidt).

## Tests (analytic expectations)
- Dropped coupe settles at rest height 0.7190 m with every wheel exactly at its streamed position (spring equilibrium k p = m g) and level.
- A 10 degree ramp tilts the car by 10.00 degrees.
- Fall from 3 m does not bottom out or gain energy; runs are bit-for-bit deterministic.

## Stage 2-4 notes
- Wheels: spin integrates the torque accumulator through an inertia of 30 (200 in a burnout, 0 when locked by the handbrake); brake deceleration 1000 x factor, freewheel 500 when the gas is released; a brake with enough capacity (factor x 100 >= angular momentum) stops the wheel dead; rev limit from the engine's rev limiter mapped through the current gear (10000 for undriven axles); rear differential clamps both spins to +-10 % of their mean.
- Braking factor: running brake scale ramps up with the pedal (`TimeForFullBrake`), then the `BrakeScaleToFactor` Bezier; the "magic brake" force `-factor * mass * blend * sign(speed) * clamp01(|v_fwd|)` along the body z axis is applied directly; the driven axle gets a reduced factor above 60 mph.
- Tyre friction per wheel: contact frame from the road normal and the pair's roll direction; slip `(wheelSurfaceSpeed - vLong) / max(|vLong|, 1)`; load `m_wheel g n_y`; grip curves (drift curve while drifting); friction cone `min(mu (N + downforce), adhesive limit)` with a static -> dynamic latch; reaction on the body is applied at the wheel's rest x/z with the body-roll height offsets. Wheel pairs are solved rear, drain, front, drain.
- Engine: measured against the model's own expectations only (shape of the torque curve, gear selection, rev limiter). The gear-hunting at launch (1 <-> 2) comes straight from the documented rules (flywheel is dragged to the wheel speed by `TransmissionEfficiency x clutch` every step, then the gear-down hysteresis fires); whether the retail game hunts the same way is UNKNOWN.
- Headline numbers of the coupe test car (placeholder engine, tyres with the retail static mu of 3.1): 0-60 mph 3.3 s, reaches the 170 mph speed cap (the engine drive is cut above `MaxSpeed`), stops from 30 m/s in 4.75 s, settles level on flat ground and on an 8 degree ramp. These are NOT validated against the retail game.

## Viewer comparison (real city, same start, full throttle, CARBB1GT data)
Faithful car: 7.0 m/s after 1 s, 16.9 m/s after 2 s (about 0-100 km/h in 2.8 s), shifts 1 -> 2 at 2.5 s, 3rd by 5 s, 4th by 12 s. Old placeholder: 5.4 m/s after 2 s, first gear for 6 s. The faithful numbers come from the retail static friction (3.1) and the documented drive-torque path; there is no retail reference run to compare against.

## Still to port
Air behaviour (take-off damping, air ram), water, slam/shunt/showtime, car-vs-car contacts and takedowns, the real surface tables (grip/roughness/drag per surface id), traffic physics.
