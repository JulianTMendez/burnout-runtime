# Crashes: body contacts, the crash state, and the reset

Behaviour notes of the original (taken from the reconstructed decomp workspace's documentation of
the console build, not copied), what is implemented, and what is still open. STRONG unless marked.

## 1. Body vs world: through the deformation sensors (`vehicle_sim::contact`)
The car body never touches the world as a box. Each of the body's deformation sensors (20 on
CARBB1GT; the four wheel spheres are not included) is a sphere that collides with the world:
- **Latch.** A sensor keeps every contact for the position solve and latches the one it reaches
  first in the step: its motion over the step must carry it into the surface (`-motion . n > 0`) and
  the time of impact `separation / approach` must lie in [0, 1] (already touching = 0).
- **Order.** Latched contacts are applied in ascending `velocity_dir . n`.
- **Impulse.** Skipped when the contact point is separating. Otherwise the zero-restitution impulse
  `|v_n| / (1/m + n . ((I^-1 (r x n)) x r))` along the normal, multiplied by 0.5 (the first and only
  solver iteration's shape `(0 + 1) / 2`). Restitution is only non-zero in Showtime.
- **Crumple.** The impulse is split onto the six body axes. On each axis it pushes along, the sensor
  absorbs `proj * min(allowed, absorption curve)^(60 dt)` (dent travel, chain pass-on: see
  `formats/deformation.md`) and **the remainder `proj - absorbed` is delivered to the car body**
  when the neighbour chain reaches slot 0. Allowed = 0.2 while driving (drive-time deformation on),
  1 while crashing.
- **Body response, not crashing ("wall")**: a quarter of the delivered impulse. If the impulse
  direction is not floor-like (`dir.y < 0.65`): the body-frame vertical part is dropped, the lever
  arm's height is set to the centre of mass and its forward component scaled by 0.7. Counts as a
  world collision and restarts the "seconds since wall contact" timer.
- **Body response, crashing**: the whole delivered impulse at the contact point; the angular part
  is applied raw for world contacts (car contacts scale it by `CarAngularImpulseScale`).
- **Scrape, crashing only**: tangential velocity `t` at the contact adds an impulse
  `-t_hat * |J| * min(|t|, 1) * 5 * dt` and a force `-t * m * 0.9` at the contact. While driving
  there is no friction from body contacts at all, so cars slide along walls.
- Velocities are updated after every contact.
- **Penetration.** After integration, every kept contact (minus the ones another contact of the
  same sensor covers) pushes the car out along its normal by its remaining depth; two passes.

- **Contact validation** (`vehicle_sim::validate`, from `ValidateRaceCarWorldContact` 0x825C6088, constants measured
  from the console image; a crashing car is not validated). A mostly horizontal normal (`|y| < 0.5`) is flattened;
  below 10 mph everything is kept. A face is a *curb* when all three vertices are under 0.25 m above the road under
  the on-ground wheels, else a *wall* when its normal has `|y| < 0.3`. A contact that is not a wall and whose world
  point is within 0.4 m (scaled by `(mph - 10) / 15` up to 25 mph) of the wheels' plane, or of the level ground
  under the car, is re-pointed to the car's up axis with the car point projected onto the plane through the front
  left wheel's hub: kerbs, ramps and speed bumps are driven over instead of hit. A face over 0.25 m is a wall
  (the console stops the car there too). Contacts outside the car's box (grown by the step's motion; lower bounds
  all test local y) are dropped unless airborne or under 25 mph, and a lateral band on local x always applies.
  Before this the sim ignored contacts below the wheel plane and treated curb and ramp edges as walls: a bump at
  41 m/s spun the car over and wrecked it ("Rolled").

Own / LIKELY:
- With exactly zero lateral motion the console's lateral band is empty (it would reject everything); here it is the
  plain band. The sphere query returns up to 8 triangles per sensor (was 4) so the kerb face is not dropped.
- The original generates swept sphere-vs-triangle contacts. Here a static sphere enlarged by the
  step's motion is used.
- The contact direction is closest point -> sphere centre only for the in-place kernel (`IntersectTriangle4Sphere_HackyBurnoutVersion`),
  i.e. a car at or under 6 m/s forward or crashing. A driving car faster than that is collided with swept spheres
  (`DeformableObject::IsUsingSweptSpheres`, `KF_MIN_SWEPT_SPHERE_SPEED` 6 m/s), whose world contacts carry the triangle's
  FACE normal (`IntersectTriangle4SweptSphere`'s TriangleNormal is the `mPrimitive0Normal` slot `AddContactResultsToQueue`
  reads on the world path) and the car point `P - D t`; `contact::gather_validated` now does the same (the face normal is
  turned to the sensor's side). With the closest-point direction at speed, the crease where a ramp's steep face rises out
  of its lead-in (about 0.45 m up, above the 0.4 m cull) gave a normal tilted toward the car that passed the head-on test:
  flip ramps and road ramps wrecked the car at 55-75 m/s (2026-10-09; 16 of 16 runs on the barrel-roll ramps near
  (-1050, 105, -1400) wrecked, none after). The in-place kernel's per-edge cosine gate (`LoadEdgeCosines`, the polygon's 4 tail
  bytes: cos = 1 - 9.8696 / (8 << min(b & 0x1F, 28))) is still not ported. Using the face normal at low speed invented a wall
  above a kerb and pinned the car (found in the city, regression-tested), which is why the low-speed path keeps the direction.
- Stored contacts per sensor are capped at 8 (UNKNOWN).

## 2. When a car crashes (`vehicle_sim::crash_state`)
Every world contact of a car that is not crashing yet is tested in order of predicted impact time
`(car point - world point) . n / (v . -n)`, plus 1 s when `n . up > 0.9`. The first one that
qualifies wrecks the car. Contacts already separating within the step never qualify.
- **Head-on.**
  - The world point is on the front face of the car's deformable box (within its width, within
    0.3 m of its front).
  - `n . forward` is below a cone that widens with forward speed: -0.70 at rest to -0.53 at 200 m/s.
  - The car's closing speed along the normal, times the vulnerability factor (1, raised for a while
    after some takedowns), is at least **40.5 m/s**.
- **Side-on.** Elsewhere on the car, the closing speed of the contact point is at least
  **50 m/s** and the world point is above the centre of mass (kerbs do not count).
- **Rolled.** The car's up axis is more than 80 degrees from world up and the surface faces up
  (`n.y > 0.1`).

The deformable box is reset to the undeformed box when a crash starts. Here the box comes from the
sensors' rest spheres (LIKELY: the original box source is not decoded).

## 3. Entering the crash (`Car::set_crashing`)
- Drift and boost end.
- Every wheel's torque is cleared and its spin set to `forward speed / radius`.
- The speed in mph is recorded.
- The crash-extra factors from base record +0x120..+0x12C are applied: world angular velocity
  x, y, z grow by lanes 0..2 and horizontal linear velocity by lane 3. CARBB1GT-class data reads
  (0, 0.3, 0.3, 0.3), i.e. **the car speeds up by 30 % horizontally on the step it crashes**. The
  angular lanes multiply an already tiny spin, so they are not a barrel-roll seed.

## 4. The crash update (`Car::update_crashing`, replaces the driving update)
- Velocity and spin damped by `0.995^(60 dt)` (0.9999 / 0.992 in a Showtime launch).
- Spin clamped to +-6.5 rad/s about each body axis.
- Air stats, then gas halved for the engine. The wheels still see the player's own pedals.
- Downforce along body -y at the centre of mass, engine, steering (no drift forces), suspension,
  wheels with normal tyre friction.
- **Tyre scrub** (cars under 3500 kg), for each grounded wheel of a sliding wreck: a sideways force
  against the slide (lateral component times wheel weight times 0.95) applied at a point up to 3 m
  below the contact (full depth at 30 m/s). This is the torque that rolls a sideways wreck.
  Ungrounded wheels lose 5 % of their spin per step.
- The wall-contact window (0.4 s) and the crashing timer advance.

## 5. How long a crash lasts, and the reset
Crash clock, free roam:
- A player crash lasts 4 s.
- When fewer than 0.25 s remain and the wreck moved in the last second (speed > 6.5 mph or spin
  > 1.5 rad/s), the remaining time is set back to 1 s, at most 10 times.
- So a still wreck is over after 3.75 s and a sliding one after up to about 11.4 s.
- AI crashes last 4.5 s (2 s with fast AI crashes), network ones 20 s, Showtime 15 s.

Then the car is put back on the road:
- Upright, 0.035 m low (tyre compression allowance), crash state cleared.
- The original picks the nearest AI road section and its reset speed type (stop, 60 or 140 mph,
  fixed compass facings).

Own / UNKNOWN:
- AI sections are not decoded. The viewer resets the car to where it was driving about 2 s before
  the crash, facing its direction of travel then, at speed 0.
- The car is repaired on reset (LIKELY).

## 6. Measured (city, CARBB1GT, deterministic, `bp-viewer --world --drop-car --dump-vehicle`)
- Driving into a building at 14 m/s: stops in about 0.3 s with no bounce, then slides along the
  wall at full throttle.
- `--start-speed 50 --car-heading 90`: head-on crash at 96 mph. The wreck stops within 5 steps and
  stays upright with yaw spin; it is over after 3.77 s and reset on the road.
- 55 m/s at headings 0/45/90/180/270 with light steering: all head-on crashes at 120-125 mph.
  Spin peaks at 3.5-7.9 rad/s, four of five wrecks end up on their roofs, fast wrecks slide 67-109 m
  and earn clock extensions (crash lengths 3.8-7.6 s). Every value stays finite and the car drives
  on after the reset.
- Unit tests:
  - a 30 m/s wall hit stops the car without a crash; a 45 m/s one is a head-on crash that ends and
    resets;
  - a 25 m/s sideways wreck rolls over;
  - the crash-extra factor gives exactly 1.3x horizontal speed;
  - the crash clock gives 3.75 s still and 10 extensions while moving.

No retail reference run exists to compare against.

## 7. Not ported yet
- Car-vs-car contacts and takedowns (slam, shunt, T-bone, vertical, grinding), traffic physics and
  traffic crashes.
- Aftertouch. In this build it only acts in Showtime.
- Showtime.
- Air behaviour (air ram, spin effects).
- The penetration solver's car-vs-car contacts.
- The vulnerability timer.
- The drive-time deformation limits (`DriveTimeDeformLimitX/PosZ/NegZ/NegY`, base +0x108..+0x114:
  in the schema, not used yet; the sensors still stop at the hull box).
- The scratch amount per sensor.
- The old sampled-box solver (`crash.rs`) is still used by the legacy car and when no deformation
  spec is loaded.
