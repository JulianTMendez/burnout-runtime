# Crash physics (vehicle_sim::crash) - first slice: body vs world

## What the original does (from behaviour notes of the decomp reference; STRONG unless stated)
- Collision record (vault type 0x1C, 16 bytes): lane 0 `CrashSpeedMPS` (the vault value is in **mph**, e.g. 90 on CARBB1GT; the game converts), lane 1 `CarAngularImpulseScale`, two spare lanes. `CarAngularImpulseScale` scales impulses only for **car-vs-car** contacts; world contacts apply the angular impulse raw.
- A car is "crashing" when an impact's relative speed reaches `CrashSpeedMPS` (car-vs-traffic and car-vs-car compare against it, scaled). What exactly triggers a wall crash is UNKNOWN.
- While crashing, contact response is amplified (world contacts x5, crashing car-vs-car x20, local-force factor 0.9), a wall-contact flag and a world-collision counter are kept per car, and tangential motion at the contact is converted to an extra impulse/force. Deformation of the body (deformable AABB, body parts) and the takedown "shunt"/"slam" car-vs-car responses are separate systems, not implemented.

## What is implemented (own design)
- `BodyShape` box (lo/hi in the car frame, relative to the centre of mass) sampled on a 3x3x3 grid (26 points). Each step a ray from the centre of mass to each point is cast against the world (the same query the wheels use, WORLDCOL); a hit short of the point gives the penetration, the normal is flipped to face the centre.
- Resolution: 6 sequential-impulse passes (restitution 0.25 above 1.5 m/s closing speed, Coulomb friction 0.35, real body mass and inertia), then a positional push-out (80 %, max 0.35 m per contact). Floor hits by the lowest point layer are ignored while the car is upright (the suspension owns the ground).
- Events: `CrashModel::last_impact` (point, normal, closing speed), `impact_count`, `contacting`, and `crashed` when an impact's closing speed >= `CrashSpeedMPS` (LIKELY reading of the data; UNKNOWN for walls).
- Viewer: body box from the wheel layout (half width = track + 0.15, half length = wheelbase + 0.75, chassis bottom 0.3 m, roof 1.3 m; placeholders), `bp_vehicle::Handling::crash_speed_mph()`, HUD shows `CRASHED` and hit count, the trace CSV has `impacts,crashed` columns.

## Measured (synthetic world, CARBB1GT, deterministic)
- Head-on into a wall at 30 m/s: nose penetration < 6 mm after settling, 1 impact recorded at closing speed 30.4 m/s (crashed), car ends at ~6.7 m/s (rebound + slide), no tunnelling.
- 12 m/s: registered as an impact, not a crash (threshold 25 m/s in the test).
- Offset hit (wall on half the width) rotates the car. Same inputs give identical results.
- Real city walls (`--world --drop-car --car-heading=90`): impacts at 11 and 8.5 m/s, car stops, stays finite and upright.

## Not done / next
- Body shape from the real model bounds (and later deformable mesh), roof/side landings, rolling, proper tyre-vs-wall scraping.
- Crash amplification factors while crashing, tangential-impulse term, sounds/events, takedown (car-vs-car) responses, traffic.
- Real restitution/friction per surface (`SURFACELIST.BIN` is not decoded).

## Crash replay camera (viewer, own design)
When a crash is flagged the viewer slows the simulation to 15 % for 3 s, eases back to real time over the next 1.5 s, and takes over the camera: it starts wide (12 m) and low (8 deg) about 60 degrees to one side of the surface normal of the impact, then sweeps 70 degrees round the car while dollying in to 6.5 m and rising to 22 deg. The side alternates with the impact step. `X` toggles it, `--no-crash-cam` disables it. The shape (slow motion, orbiting camera) follows the general idea of the original's crash view; its actual timings, cuts and camera paths are not known. Only the time-scale and pose curves are unit-tested; the live behaviour has not been watched.
