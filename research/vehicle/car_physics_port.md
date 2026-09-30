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
| 2 | wheels: spin integration, brakes, handbrake lock, differential limiting, wheel inertia | todo |
| 3 | tyre friction (`HandleWheelPairFriction`, grip curves, friction cone, surface grip) | todo |
| 4 | engine + gearbox + forces onto the wheels | todo |
| 5 | steering angle and control shaping | todo |
| 6 | downforce, linear drag, surface drag/roughness | todo |
| 7 | air behaviour (take-off damping, air ram), water | todo |
| 8 | connect drift, boost, crash response to the new car | todo (they currently drive the old `Sim`) |
| 9 | viewer switch-over, delete placeholder `Sim` | todo |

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
