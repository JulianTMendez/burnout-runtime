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
