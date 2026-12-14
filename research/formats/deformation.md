# Vehicle deformation spec (resource type 0x1001C, `VEH_*_AT.BIN`)

Parsed by `crates/bp_deform`, dumped by `bp-def <VEH_x_AT.BIN> [--full]`. Every retail `VEH_*_AT.BIN` in the install parses (bounds and index checks pass). Little endian, pointer slots are offsets from the start of the record. Confidence: layout STRONG (strides tile the file exactly and all indices are in range on every car); the meaning of individual fields is taken from the behaviour notes of the original and is marked per item.

## Layout
| offset | content |
|---|---|
| 0 | version (1) |
| 4 / 8, 12 / 16, 20 / 24, 28 / 32 | pointer + count: tag points (80 B each), driven points (32 B), IK parts (480 B), glass panes (112 B) |
| 36, 44, 52 | locator lists (count, pointer; 80 B each): generic, camera, light |
| 64 | handling body dimensions (half extents) |
| 80 | 4 wheel specs (48 B: position, scale, tag point index) |
| 272 | 20 sensor specs (64 B) |
| 1552 | car-model-space to handling-body-space transform (4 rows) |
| 1616 | spec id, number of vehicle bodies, number of sensors, number of graphics parts |
| 1632.. | COM offset, mesh offset, rigid body offset, collision offset, inertia tensor |

Sensor (64 B): rest offset (3 floats), 6 compression limits (floats, one per direction), radius @40, 6 neighbour indices @44, scene index @50, absorption level @51, 2 boundary-neighbour indices @52. On CARBB1GT: 20 sensors, radii 0.4-0.5 m, absorption levels 2-5, front sensors 4-9 have 0.5-0.95 m of crush travel towards the front, rear 14-19 0.35-0.55 m, sides 0.25 m.

Tag point (80 B): offset from sensor A and B (xyz + weight lane), rest position, weights, squared detach threshold, sensor A / B index (i16), joint index (i8), skinned flag. A tag point follows a weighted blend of two sensors' displacements.

Driven point (32 B): rest position, rest distance to tag A and to tag B, tag A / B index. An IK constraint keeps it at those distances from the two tag points.

IK part (480 B): graphics transform (64), bounding-box spec @64 (orientation + 10 skinned control points with 3 weights and 3 bone indices each, 0x180 bytes), joint array pointer @448 and count @452, mesh id @456, first/count of its driven points @460/@464 and tag points @468/@472, part type @476. Joint (64 B): position, axis, default direction, max angle, detach threshold, type (hinge/ball-and-socket). CARBB1GT: 31 parts (bonnet 1, boot 2, doors, bumpers, mirrors, wings, ...), 103 tag points, 29 driven points, 6 glass panes.

## How the original uses it (behaviour notes; to be reimplemented and measured)
- Each car owns a `DeformableObject`: 20 sensors (+4 wheel spheres) collide with the world and other cars, receive impulses, and move along their per-direction compression limits.
- Tag points are driven by two sensors, driven points are solved by IK from two tag points, parts gather those points; the mesh vertices are skinned to "skin points" (up to 128, `mu8SkinPoint < 128`), a Verlet-offset array refreshed every step.
- Parts are in one of five states: unused, non-detachable, attached (IK), hinged, detached; hinged parts swing on their joint, detached parts become separate physical bodies. Glass panes crack/smash based on their sensors.
- Sensor impulses accumulate and are compared against per-part detach thresholds (tougher bands for structural parts).

## Next steps
1. Sensor model (displacement along limits, neighbour propagation, absorption levels) and feed it from the body contacts.
2. Tag/driven point solve and skin offsets; decode the per-vertex skinning (the car meshes' 4-byte vertex element that renders as rainbow noise when read as a colour is the prime suspect) and draw the deformed body.
3. Joints, hinged and detached parts, wheels, glass.


## Runtime model (implemented in `bp_deform::solve`, used by the viewer)
Confidence STRONG unless marked. Everything is in the handling-body frame (origin = COM; the model frame is handling + `mesh_offset`, rotation identity on CARBB1GT).
- **Sensor**: a sphere whose centre starts at its rest offset. A contact impulse is projected on the six body axes (+x -x +y -y +z -z); each positive projection calls the sensor's apply step: room = min(limit[dir] x setScale x allowedFactor - used, distance to the hull box), `absorbed = proj * base^(60 dt)` with `base = min(allowedFactor, absorption*(1-p) + absorption*p*min(v / (speedForMax*dirScale), 1))`, travel = `min(absorbed * invInertia * dt, room)`. Half of `absorbed` is handed to the neighbour named by `next[dir]` (slot = sensor scene index, 0 = vehicle body, ends the chain); each neighbour moves by `passed * absorption * invInertia * dt` up to its own limit and forwards the same amount. `invInertia` is the contact denominator `1/m + n.((I^-1 (r x n)) x r)`.
- **What reaches the car body**: per axis, `proj - absorbed` (the head sensor's absorption is the only reduction; the chain carries the impulse on unchanged and delivers it to the body when it reaches slot 0). `DeformState::apply_impulse` returns these six shares; `vehicle_sim::contact` turns them into the body response (see `research/vehicle/crash.md`).
- Tables (from the original's image): absorption curves for sets Normal / AI crashing / Player extreme crash / Shutdown / Invincible x level 0..9; limit scale per set 1, 1, 1.5, 1.25, 1; speed-for-max scale per direction 0.5, 0.5, 1, 0.2, 1, 1; normal driving allows 20 % of the limits and absorption, a crash 100 %.
- **Tag point** = weighted blend of (sensor A centre + offset A) and (sensor B centre + offset B). Rest pose reproduces the authored rest positions exactly (max error 0 on CARBB1GT).
- **Driven point**: two-pass distance constraint (distance A from tag A, then distance B from tag B), each pass discarding the component of the offset that points against the stored "outward" side vector. Tag indices are global.
- **Skin-offset array** (128 rows on CARBB1GT): skinned tag points in tag order (99), then every part's driven points (29) = exactly 128. Row = position - rest position.
- **Vertex skinning**: vertex element semantic 0x0e (format 5) holds three row indices, semantic 0x0f (format 8) the first two weights as bytes (third = 255 - sum). Vertex offset = sum(weight * row offset), added in part space through the inverse of the part's placement.
- LIKELY / UNKNOWN: the hull box that stops sensors (the original uses a drive-time limit attribute that is not decoded); scratch marks; box-clamped part types; wheel tag points; joints, detachment and glass are not ported yet.
- Viewer: sensor spheres are tested against the world triangles each sim step (pre-step velocity, predicted pose), road contacts are ignored while upright, a hit at or above the car's crash speed switches deformation to full strength for 3 s.


## Parts and joints (implemented in `bp_deform::parts`)
Confidence STRONG for the tests and constants taken from the original's behaviour, LIKELY where marked.
- **Detaching an attached part**: over the part's tag points compute `excess = |tag displacement|^2 - detachThresholdSq`. Nothing happens unless some excess is positive. The candidate hinge tag is the one with the *smallest* excess among tags that have a joint. For part types 1-3 (and any part without a candidate) the largest sensor impulse of the step must lie in [500, 5000] (toughened types 1, 2, 26-29, 108-115: [500, 1200]).
- **Hinged**: a part with a candidate hangs from its joint (one angle in `[-maxAngle, 0]`; negative opens). Per step: `accel = clamp(anchorSpeedAlongPanel, +-0.5)^2 + 9.81 * panelDir.y + (anchorSpeed - lastAnchorSpeed) / dt`; `vel += accel dt`; if out of range `vel = -0.1 vel`; `angle += vel dt`; `vel *= 0.975`; then clamped into the range. `panelDir` = the joint's default direction rotated by car and angle; the anchor is the joint position plus the hanging tag's displacement. The panel is drawn rotated about that pivot (handling position + `mesh_offset` = model space).
- **Breaking the hinge** (hinged -> free): needs rotation >= 30 % of the max angle, part type != 3 (bonnet stays on), joint stress limit `detach_threshold` above -0.9, the step's sensor impulse inside the same bands, and either `|anchor velocity . world axis| * 0.4 > stress` while the panel penetrates the world, or `penetration * 2 * 1.5 > stress`. Penetration here is sampled from the panel's box corners against the world (the original uses its rigid-body contacts): LIKELY.
- **Random shake-off while crashing**: a decaying sum of `|omega|_1 dt` (decay 0.99 per 1/60 s); above 8 a random jointed attached panel (one of the first 20) hinges loose.
- **Free part**: 100 kg rigid body, drag 0.005, speed caps 30 m/s and 30 rad/s, inertia of its box x1.2 + 0.2, at most 20 physical parts. Collision with the world against the box corners with restitution 0.3 and friction 0.4 (UNKNOWN in the original). It keeps the dents it had when it came off.
- Not yet: wheels (their detachment and tag points), exhaust-count gating of structural parts, forced hinging for shut-down rivals, glass panes, joint sounds, part-vs-car collisions, box-clamped skinning.


## Wheels, glass, effects (implemented; same crate and viewer)
- **Wheels**: each wheel spec names a tag point. While drawing, the hub x/z follow that tag (y stays the suspension's). While crashing, a wheel is *twisted* once its tag is stretched past the detach threshold (random twist limit up to 1.57 rad); twist = `clamp((|offset|^2 - thresholdSq) * 8, 0, limit)` (drawn as a rotation about the vertical, sign +-+- per wheel); buckle = `min((2 |dz|)^2, 0.2)` about the forward axis. When `amount > limit` and speed > 8.94 m/s (20 mph) the wheel leaves as a 10 kg cylinder (inertia from outer radius and 0.98 x inner radius, drag 0.001, caps 60 m/s and 10 rad/s), keeping its spin; the car's wheel is marked detached so it no longer carries load or drives. Wheel physics position (the suspension hub) is *not* moved by the tag: visual only (simplification).
- **Glass**: state from the summed squared displacement of the pane's four points: cracked above `4e-6`, smashed above `0.01`. The viewer matches each pane to the window mesh of the body nearest to its centre with the same facing (a geometric match, LIKELY; the pane-to-mesh link is not in the spec). Cracked panes are tinted, smashed panes vanish.
- **Structural parts** (exhausts, types 84 and 85): the last one is never shed; a hinged exhaust breaks only while another is attached.
- **Forced hinging** (`set_force_hinging(n)`): keeps n panels loose, as for rivals that were shut down; nothing in the viewer uses it yet.
- **Parts vs the car**: loose panels and wheels bounce off the car's hull box after a 0.4 s grace.
- **Effects (not from the original)**: sparks are simple CPU particles (scrape >6 m/s along a wall, hard hits, parts and wheels coming off). Sounds are synthesised placeholders (thud, crunch, glass crack/smash, clang, wheel rip) played through `rodio`; the original's sound banks are not decoded.

## The torn-edge layer under the paint (seam cracks on an intact car)

Each detachable panel (bumper corners, ...) carries an alpha-blended mesh of shader 2654703153 (technique 0x9e3b8e31, texture 0x2659a59: an atlas of wire harnesses, torn metal and fibres) along the jagged line where it meets the neighbouring panel: the exposed internals shown once the panel is dented or comes off. Its vertices lie in the seam between the two panels, so with the paint intact it is covered. The viewer gave every blended mesh a depth bias towards the eye (for road markings), which pulled this layer in front of the paint and drew it as thin light jagged lines along the seams of an undamaged car. The bias now applies only to techniques without a `Damaged` variant (the world's); vehicle techniques draw it with no bias. The seam vertices of neighbouring panels coincide to 0.1 mm (checked on the bumper skin and corner piece), so the panels themselves are placed correctly. The colour pass has no culling in the material state (all 738 states of the start area carry the same rasterizer words), so culling was not the cause.

**Dent in slow motion.** The console runs its sim timer with a scaled step every frame (`CgsTimer`, `[slomo] simStep 0.016667 -> 0.004762`), so the crumple advances a little every frame. The viewer keeps the fixed 60 Hz tick and runs fewer ticks per frame in slow motion; the car's pose was blended between ticks but the dent was not, so it stepped. The drawn sensor offsets and paint wear are now blended between the last two ticks by the same fraction (`DropCar::prev_skin`). Loose parts are blended the same way: a hinged panel is placed on the car as drawn (the pose between two ticks, not the latest tick) with its hinge angle blended, and a torn-off panel or wheel is drawn between its last two positions and orientations (`PartRuntime::prev_angle`, `FreeBody::prev_pos/prev_rot`, `part_world_matrix_at`). Before, a hinged panel was placed on the latest tick's pose while the body was drawn between ticks, so at speed it ran ahead of the car and jumped back each tick. Glass cracking still changes per tick.
