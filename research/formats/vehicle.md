# Vehicle data (ids, vehicle list, wheels)

Evidence: `VEHICLES/VEHICLELIST.BUNDLE`, `VEH_*_AT.BIN`, `WHEELS/*`, renders of VEH_CARBB1GT and VEH_CARBEAGT.

## Ids
- **Resource ids** are CRC-32 of the lowercase name for at least the `_CD` resource: `crc32("carbb1gt") = 0x7acd4fed` = the id of the resource in `VEH_CARBB1GT_CD.BIN`. (STRONG, one match; not yet checked for other resource kinds.)
- **Vehicle ids** in the vehicle list are 64-bit "CgsID" values: base 40, digits 0-3 always zero, digits 4..=11 = up to 8 characters (first char in the highest digit); digit 0 = padding, 3-12 = '0'-'9', 13-38 = 'A'-'Z'. STRONG: all 450 entries decode to the name of an existing `VEH_<name>_GR.BIN`.

## Vehicle list (type 0x10005)
word0 = entry count (450), word1 = offset (16), entries 264 bytes: `+0 u64 id`, `+0x10` wheel name (NUL-padded, e.g. `6spoke_02_20_650B`), `+0x30/+0x70` display strings (`Hunter`, `CAVALRY`...). Rest undecoded (colours? unlock data?).

## Wheel selection
`"6spoke_02_20_650B"` -> `WHEELS/WHE_6220650_GR.BNDL` = spokes, design (leading zero dropped), diameter, width; trailing letter ignored. Confirmed for the three cars tried (also `70Spoke_01_18_650` -> WHE_70118650, `10Spoke_03_18_650D` -> WHE_10318650). The wheel bundle holds one model (type 0x2a) with 5 LODs.

## Wheel model space
NOTE (corrected): the placement data below sits in the *StreamedDeformationSpec* (type 0x1001C) of `VEH_<id>_AT.BIN`, not in an attribute vault; the real attribute vault is type 0x1C (see attribsys.md).

Wheel models are a **unit cylinder**: extent ~1.0 in x (axle) and ~1.0 in y/z (diameter). Placement comes from the vehicle attribute block (`_AT.BIN`, type 0x1001c), 4 records of 48 bytes from offset 80: `{float3 hub position, pad, float3 scale (width, diameter, diameter), pad, id...}` in the order left-front, right-front, left-rear, right-rear (x<0 = left, z>0 = front). Layout sanity (mirrored x, front z > rear z) holds for 403/451 vehicles; the other 48 are slightly asymmetric but plausible.
- Hub **y in this block is relative to the centre of mass**, not the model origin: CARBB1GT hub y = -0.434 but the arch centre is ~+0.325 (body bbox y 0.12..1.33). No constant relating them was found (CARBEAGT hub y = -0.225). The viewer therefore rests the tyre on the model's ground plane (hub y = scale.y/2). LIKELY; verified visually on two cars. The true value (centre-of-mass offset?) is UNKNOWN.
- Left-side wheels are rotated 180 degrees about Y (wheel model authored for one side). Not verified against wheel-face asymmetry yet.

## Paint colour - UNKNOWN
The body-paint material's constants are shader tuning values (spec power etc.), not a colour, and its slot-1 texture is a near-black decal layer. The paint colour must come from a per-vehicle colour table applied at runtime (possibly in the vehicle list or the `0x1001e` resource); not located yet.

Implementation: `crates/bp_vehicle` (decode_id, parse_vehicle_list, wheel_file_name, wheel_placements), `bp-viewer` (wheels on by default; `--no-wheels`).
