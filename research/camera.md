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

## Simplifications (todo)
- The pitch mover of the look controller is a simple exponential follower, not the original's.
- Boost screen shake (ICE) and the camera-vs-world collision/push-out are not ported.
- `crashing` is never set; crash replay still uses the separate slow-motion orbit (X key).
- Keys: Q/E look, B look back, H toggles the chase camera.
