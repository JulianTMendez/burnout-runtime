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

## Base record (0x140 bytes) - partly identified
- Byte 0x104 = **mass** (LIKELY): 380..15000, median 1587; CARBB1GT = 1360.
- Bytes 0xA8: 70..201 (median 154), 55 distinct values: probably max speed, unit unknown (UNCONFIRMED).
- Two 14-float tyre blocks: front 0x64..0x9C and rear 0xCC..0x104 (same structure; 27,000..100,000 at +0x10 of each is probably the adhesive limit). Field names/order UNKNOWN.
- Bytes 0x00..0x1C hold wheel positions in the PHYSICS frame, whose forward axis appears mirrored relative to model space (front wheels at z = -1.5 there, +1.3 in model space). Reconcile before using them.

## Steering record (14 floats) - LIKELY for three fields
[3] = 30 on every car (max wheel angle, degrees); [2] = 50..180 (speed at which the angle has reduced; mph assumed); [5] = 9..20 (reduced angle in degrees). The other fields (reaction speed, straight bias...) are unidentified.
Suspension (13 floats), bodyroll (10), drift (40), boost (16), collision (4): raw values only, layouts unresolved.
