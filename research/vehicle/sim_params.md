# Vehicle simulation parameters (Milestone G)

STATUS: drivetrain values now come from the game's data; **everything else is still a placeholder, none of it measured from the original game.**

From game data (vault type 0x1C, see formats/attribsys.md and vehicle/handling_fields.md): mass (`DrivingMass`), engine torque curve, gear ratios and shift RPMs, differential, transmission efficiency, flywheel inertia, steering angles/speeds (units assumed), the front and rear tyre records (grip curves, static/dynamic friction, adhesive limit, force bias, wheel mass) and the tyre-force heights (`WheelLongForceHeightOffset`/`WheelLatForceHeightOffset`). Placeholders: springs/dampers and travel, drag (0.42 v^2; the `LinearDrag`/`AngularDrag`/`DownForce` fields exist but their use is undecoded), rolling resistance, brake torque (1.1 g), steering rate, front-steer / rear-drive layout (`PowerToFront`/`PowerToRear` exist in the base record, unused), body inertia, the parked-car hold. `vehicle_sim::Params::placeholder()`: mass 1300 kg, box inertia (4.5 x 1.8 x 1.3 m), spring 32 kN/m, damper 2.5 kN s/m, travel 0.3 m, bump stop 30x spring, tyre friction mu = 1.0, gravity 9.81.

Facts taken from the game data (LIKELY):
- Wheel hub positions in the vehicle attribute block are relative to the centre of mass (hub y = -0.434 for CARBB1GT); the model origin is on the ground plane, so the CoM sits ~0.76-0.81 m above it at rest. This explains the earlier "physics vs model space" offset.
- Wheel scale (width, diameter) comes from the same records.

Still to measure against the original (Phase 11-12): real mass/inertia/suspension from the attribute block (0x1001c), the simulation rate, grip and steering behaviour. Do not tune by feel; record measurements first.

Regression trace: `bp-viewer --world --drop-car --at 2040,-1060 --dump-vehicle out.csv --sim-steps 600` (deterministic, 60 Hz fixed step). Reference result on this install: rests at y = 1.560 (ground 0.76 + rest CoM height 0.809), residual speed 0.002 m/s, wheel compressions ~0.10/0.10/0.096/0.095 m.

## Drive test history (Milestone H, unverified against the original)
- Placeholder tyres (mu 1): 0-100 km/h 7.9 s.
- Real tyre records, bare wheel inertia: 2.8 s (wrong: engine torque applied to a tiny inertia let tyre force sit at its cap).
- Real tyre records + reflected flywheel inertia (`FlyWheelInertia * ratio^2`): **0-100 km/h 8.7 s**, 0-60 mph 8.3 s, shifts 1->2 at ~4.5k rpm, 3rd by 8 s. Still an unvalidated number: `TransmissionEfficiency` (0.5) is applied as documented but its real role is unconfirmed, and the launch keeps the engine at idle while the wheels spin up (no free-revving clutch model).

Original first version of this test:
`bp-viewer --world --drop-car --at 2040,-1060 --drop-height 0.3 --auto-throttle 1 --sim-steps 1500 --dump-vehicle out.csv` on CARBB1GT (1360 kg, 400 Nm, 7000 rpm): 0-100 km/h in 7.9 s, shifts 1->2->3->4 with RPM staying below the limiter, stays straight. This number comes from placeholder tyres/drag and must NOT be read as the original's acceleration; the comparison run against the real game (same car, flat road, 0-100) is still to do.
