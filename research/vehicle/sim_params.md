# Vehicle simulation parameters (Milestone G)

STATUS: **all placeholders, none measured from the original game.** `vehicle_sim::Params::placeholder()`: mass 1300 kg, box inertia (4.5 x 1.8 x 1.3 m), spring 32 kN/m, damper 2.5 kN s/m, travel 0.3 m, bump stop 30x spring, tyre friction mu = 1.0, gravity 9.81.

Facts taken from the game data (LIKELY):
- Wheel hub positions in the vehicle attribute block are relative to the centre of mass (hub y = -0.434 for CARBB1GT); the model origin is on the ground plane, so the CoM sits ~0.76-0.81 m above it at rest. This explains the earlier "physics vs model space" offset.
- Wheel scale (width, diameter) comes from the same records.

Still to measure against the original (Phase 11-12): real mass/inertia/suspension from the attribute block (0x1001c), the simulation rate, grip and steering behaviour. Do not tune by feel; record measurements first.

Regression trace: `bp-viewer --world --drop-car --at 2040,-1060 --dump-vehicle out.csv --sim-steps 600` (deterministic, 60 Hz fixed step). Reference result on this install: rests at y = 1.560 (ground 0.76 + rest CoM height 0.809), residual speed 0.002 m/s, wheel compressions ~0.10/0.10/0.096/0.095 m.
