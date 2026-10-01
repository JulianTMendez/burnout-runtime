# Gameplay chase camera

Implemented in `crates/bp_camera` (pure math, deterministic), fed by `crates/viewer` from the faithful car. Tuning comes from the car's attribute vault record `cameraexternalbehaviour` (class key 0xE9EDA3B8C4EA3C84, 17 floats; `bp_vehicle::parse_camera_external`). Confidence: STRONG for structure, order and constants taken from the notes of the original's external camera behaviour; the retail game was not run for comparison.

## Pipeline per frame
1. Velocity frame from the linear velocity (up reference blends to the car's -z with the vertical velocity component); blended from the car frame by speed `clamp((speed-1)*0.1)`, then towards the car frame by the drift scale. Origin trails by `velocity * timeDelta` (only non-zero in the air).
2. A lagged "last player" frame follows it with an angle-rate-limited slerp (`speed-3` squared, per-frame turn clamped to 0.01..0.05 rad).
3. Target pitch/yaw/roll (Euler ZXY) are clamped (pitch pi/8, roll pi/8, roll scaled 0) and sprung: per-axis spring = 1 - inverse, inverse grows with speed (`min(|mph|*0.02,1)`) for pitch, constant for yaw; the camera rotates by the remaining delta.
4. Camera matrix: rotate by DownAngle, place at pivot (0, PivotY, -PivotZ), rotate by the spring remainder, add the car-space offset, rotate by the target angles, add the velocity-frame origin; distance compensation for the field of view.
5. Free look (yaw/pitch stick, look back = 180 degrees) re-centres the pivot, shortens it, lowers the camera and widens the field of view when looking to the side or behind.
6. Slide effects: velocity in car space, saturating responses (`TendToLimits`), acceleration-based z pull, cut-off speed, smoothing with a sine lerp.
7. Jump effects while all wheels are off the road: random dutch roll and yaw drift, pitch/yaw springs relax, air shake; landing adds an impact shake scaled by time in the air.
8. Impact shake from the hardest collision impulse; boost widens the field of view (`BoostFOV`, temp-boost ramp).
9. Final field of view = 2*atan(tan(fov/2)*1.2), clamped 1..160 degrees, treated as horizontal on a 16:9 picture (UNKNOWN whether retail is vertical).

## Later additions
- **Fixed step**: the chase camera runs on the simulation's 60 Hz step, the viewer blends the last two poses (and the car's pose) for the frame.
- **Boost shake**: the authored shake take "type 2" (30 Hz rotation keys, `CAMERAS.BUNDLE`) played at `amplitude = grounded * (speedRatio + boostFovAmount) * speedRatio * 9`, plus a rate-limited random pitch vibration (`bump += clamp(r^3 - bump, +-0.07)`; angle `bump * 0.01 / 10 * amplitude`), applied about the camera's own axes with a focal compensation of `tan(pitch) * 10` on y.
- **World collision**: four line tests from the car to the corners of a box two near-clip distances (0.3 m) ahead of the camera (half extents from the field of view, capped 0.6 x 0.5); a corner inside a surface moves the camera along the car direction (or along the hit-to-corner vector when that is shorter). The allowed car-to-camera distance snaps in when a wall pulls the camera closer and eases back by 10 % per step. Deviation: the lines start 0.6 m above the car's origin (the original starts at the origin, which is on the road).
- **FOV** is the horizontal field of view (kept constant across window shapes).

## Crash replay camera (`bp_camera::crash`, `bp_ice`)
- The retail `CAMERAS.BUNDLE` holds 565 ICE takes (resource 0x41; layout in `bp_ice`) and the attribute vault that names them (shot groups by decimal string key: crash shots 542963 low energy, 543590 normal, 494628 high; shakes 428114).
- **Crash type** from the speed against the car's top speed: below `max - 50 mph` low, below `max - 20` normal, otherwise high. **Analysis**: front/rear/left/right from the car-to-obstacle normal against the car axes (67.5 degrees each way), plus the "left of line of action" hint.
- **Shot selection**: two shots from the group, A preferring the hinted side, B required top-down; each ranked by matching crash-event bits, then preferred properties, then least recently used. Both first frames are checked for a clear view of the car; if both are blocked the next best suitable shots are tried (the original falls back to other camera kinds).
- **Playback** (real time, not slowed): `param = t / length`; eye and look are taken in the take's spaces (car, impact = the car's heading frame on the ground, frozen when the crash starts), look-at with y up, dutch roll in turns, field of view `atan(15.96 / lens)` degrees (horizontal), camera lag (a slerp towards the take with `1 - lag`), the authored shake take, and an optional blend towards the chase camera along the take's blend curve.
- **Slow motion**: the take's TIME_SCALE (percent) is the simulation speed, floored at 0.005. Every third high-energy wall crash plays the whole shot at a random 0.5-1 % speed.
- **Window**: the crash lasts 6 s of simulated time. A finished shot hands back to the chase camera; after the crash the chase camera shows for 0.5 s, then a 1 s blend from the last crash pose.
- Not ported: tumbling / bystander / stationary moments, car-vs-car shots, the airborne slow-motion burst and the random impact shake, depth of field, letterbox, post-effect hooks, the collision policy of ICE cameras.

Keys: Q/E look, B look back, H toggles the chase camera, X toggles the crash replay.
