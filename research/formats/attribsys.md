# AttribSys vaults and vehicle handling data

Evidence: all 451 `VEHICLES/VEH_*_AT.BIN` files (`bp-veh survey`), the sibling decomp workspace's documentation of the vault container and of the engine loader (used only for layout facts), and value plausibility across the whole roster.

## Resource types in `VEH_<id>_AT.BIN` (CORRECTION)
- **0x1C (3504 bytes, identical size for all 451 cars)** = AttribSys vault: the per-vehicle attribute data (engine, gearbox, tyres, mass...). This is where handling lives.
- **0x1001C (~29 KB)** = StreamedDeformationSpec (per community/decomp resource-type tables), NOT an attribute block. Earlier notes called it "the attribute block": the wheel hub positions and scales I use for placing wheels come from this deformation spec (`bp_vehicle::wheel_placements`).

## Vault container (STRONG, 451/451 parse; see `crates/attrib_sys`)
Header {vltOff, vltSize, binOff, binSize}; VLT = chunks Vers/DepN/StrN/DatN/ExpN/PtrN (fourCC byte-reversed, chunk size includes its 8-byte head); ExpN lists 13 collections per car; each collection has key, class hash, entries and a layout pointer; PtrN fixups map pointer slots to BIN offsets. Names are not stored: keys are 64-bit hashes.

## Per-car collections
A `physicsvehiclehandling` hub (class 0x966121397B502EED, 192 bytes = 8 RefSpecs of 24 bytes {u64 class, u64 collection key, u32 ptr, u32 pad}) references, in order at offsets 0/0x18/0x30/0x48/0x60/0x78/0x90/0xA8: suspension (0x34 bytes), steering (0x38), engine (0x90), drift (0xA0), collision (0x10), boost (0x40), bodyroll (0x28), base (0x140). Sub-records are packed float arrays.

## Engine record (CONFIRMED layout; documented for the game's own loader, verified on all 451 cars)
```
0x00 TorqueScales gears 3-5   0x10 TorqueScales gears 0-2   0x20 GearUpRPMs 3-5   0x30 GearUpRPMs 0-2
0x40 GearRatios 3-5           0x50 GearRatios 0-2  (slot 0 = REVERSE, negative)
0x60 TransmissionEfficiency 0x64 TorqueFallOffRPM 0x68 MaxTorque 0x6C MaxRPM 0x70 LSDMGearUpSpeed
0x74 GearChangeTime (0 on every car) 0x78 FlyWheelInertia 0x7C FlyWheelFriction 0x80 EngineResistance
0x84 EngineLowEndTorqueFactor 0x88 EngineBraking 0x8C Differential
```
Torque curve (LIKELY, from the loader's construction): quadratic Bezier through A = MaxTorque*lowEnd, control B = 2*MaxTorque - lowEnd/2, C = 0, sampled at rpm / (2*TorqueFallOffRPM).
Roster check: max RPM 3450..12000 (median 7000), max torque 150..1750 Nm-ish (median 400), differential 2.1..6.0, first gear 2.0..6.0, top gear 0.63..1.2, reverse negative and forward ratios descending on all 451 cars. Transmission efficiency is 0.5 on the median car (unit/meaning as documented: a multiplier).

## Field names and offsets (STRONG: exact 64-bit hash matches)
The game's attribute *schema* (class definitions: attribute-name hash -> byte offset, size, type) is not shipped as a file in the retail PC install, but the sibling decomp workspace's converted data contains one (`schema.vlt` + `schema.bin`, same vault container; 66 classes; each definition is 24 bytes {u64 name hash, u64 type hash, u16 offset, u16 size, ...}). Attribute names are hashed with Bob Jenkins' `lookup8` (64-bit) seeded with `0xABCDEF0011223344`; verified on three known class keys (`physicsvehiclehandling` 0x966121397B502EED, `physicsvehiclebaseattribs` 0xF79C545E141DFFA6, `surface` 0x68428A3C7836CF50). Candidate names harvested from identifiers in the decomp reference, plus short word-combination searches, matched **155 of 172** attribute keys of the eight vehicle-physics classes; a hash match is exact, so those names/offsets are certain. The result is baked into `crates/bp_vehicle/src/schema.rs` so the runtime needs no schema file. Full per-field tables with CARBB1GT values and roster ranges: `research/vehicle/handling_fields.md`.

Type hashes seen: float (`0xE22228FBB3C209D8`) and a 16-byte vector (`0xCB7B1768F538EDB2`). Integer fields (e.g. `BoostRule`) share the 4-byte slot.

Still unnamed (offset known): steering 8 fields (0x18-0x34; values 4, 0.2, 1, 0.1, 1, 1, 20, 0.5 on the reference car), drift 5 (0x40, 0x5C, 0x64, 0x70 and one more; e.g. 0.3, 0.05, 0.05, 0.3), boost 4 (0x30-0x3C), collision 1 (16-byte vector at 0x0). Roles for these can be guessed from the lane names in the decomp's packed structs (e.g. `TorqueKickFromGasLetOff`, `DriftPushTime`, `MaxPowerSlideFactor`) but are not proven.

### Corrections made possible by the schema
- `DrivingMass` = base 0x104 and `MaxSpeed` = 0xA8 (both earlier statistical guesses, now confirmed by name).
- **Steering:** `MaxAngle` = 12 (0x14) and `MinAngle` = 1.2 (0x10), `SpeedForMaxAngle` = 30 (0x0C, identical on every car), `SpeedForMinAngle` = 180 (0x08), `TimeForLock` = 0.45, `StraightReactionBias` = 2. My earlier reading "30 = max angle, 12 = reduced angle" was wrong. Units (degrees for the angles, mph for the speeds) are still assumed.
- **Wheel positions in the base record** are named `RearRightWheelPosition` (0x00, z = -1.5) and `FrontRightWheelPosition` (0x10, z = +1.1): the physics frame has forward = +z like the model space, so the earlier "mirrored forward axis" worry was a mislabel of the lane order.
- The tyre blocks are at rear 0x68-0x98 and front 0xD0-0x100 (names in the table), not 0x64/0xCC as first guessed.
- Anomaly: the 16-byte field named `CoMOffset` (0x20) reads (5000, 0, 0) on the reference car and its first lane ranges 0..150000 across cars, which is not a plausible centre-of-mass offset; lanes 1-2 (-0.25..1, -0.15..0.1) look like one. Semantics of that field unresolved.

## Tyre model (behaviour documented for the game's own evaluator; STRONG)
Per wheel: contact frame `lat = normalize(n x rollDir)`, `lng = normalize(lat x n)`; `slip = (wheelSurfaceSpeed - v.lng) / max(|v.lng|, 1)`; load `N` = wheel mass x g x normal.y (weight transfer included); `longCoef = LongCurve(slip)`, `latCoef = LatCurve(-latSpeed)` (drift curve while drifting); `longForce = longCoef * N * |longSpeed - wheelSurfaceSpeed|`, `latForce = latCoef * N * |latSpeed|`; friction cone `cap = min(mu * (N + downForce), adhesiveLimit * surfaceGrip)` with `mu` = static coefficient until the limit has been broken, then dynamic; if `longForce^2 + latForce^2 > cap^2` the force is rebuilt as `lng*longForce + lat*latForce*(1 - longForceBias)`, renormalised and scaled to the dynamic cap. The wheel's spin is then updated with torque `-longForce * radius` and clamped at the free-rolling speed. Forces act on the body at x/z of the wheel and at the heights `WheelLongForceHeightOffset` / `WheelLatForceHeightOffset` (body-roll record). Grip curve: `coef(|s|) = peak * |s| / peakSlip` up to `peakSlip`, then linearly to `fall` at `floorSlip`, then `fall`; odd in `s`.
Implemented in `vehicle_sim` (own code, from this description). Not implemented: drift state, surface grip factors, downforce, weight-transfer decay, engine-to-wheel clutch dynamics beyond reflected flywheel inertia.
