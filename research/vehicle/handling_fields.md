# Vehicle handling fields (decoded)

Generated 2026-09-30 from the 451 per-car attribute vaults with the field names/offsets in `crates/bp_vehicle/src/schema.rs`.
Columns: byte offset, size, name, CARBB1GT value, then min / median / max over all 451 cars.
Names marked `UNKNOWN_<hash>` have a known offset but no recovered name. Integer fields (e.g. `BoostRule`) print as denormal floats here.

## engine

| off | size | field | CARBB1GT | min | median | max |
|---|---|---|---|---|---|---|
| 0x000 | 16 | TorqueScales2 | (1, 1, 1) | | | |
| 0x010 | 16 | TorqueScales1 | (3, 1, 1) | | | |
| 0x020 | 16 | GearUpRPMs2 | (5945, 6000, 6000) | | | |
| 0x030 | 16 | GearUpRPMs1 | (6000, 6000, 6000) | | | |
| 0x040 | 16 | GearRatios2 | (1.3, 1, 0.75) | | | |
| 0x050 | 16 | GearRatios1 | (-1.4, 3.21, 1.93) | | | |
| 0x060 | 4 | TransmissionEfficiency | 0.5 | 0.5 | 0.5 | 1 |
| 0x064 | 4 | TorqueFallOffRPM | 4400 | 2400 | 4250 | 7000 |
| 0x068 | 4 | MaxTorque | 400 | 150 | 400 | 1750 |
| 0x06c | 4 | MaxRPM | 7000 | 3450 | 7000 | 1.2e+04 |
| 0x070 | 4 | LSDMGearUpSpeed | 20 | 20 | 20 | 45 |
| 0x074 | 4 | GearChangeTime | 0 | 0 | 0 | 0.5 |
| 0x078 | 4 | FlyWheelInertia | 0.2 | 0.2 | 0.2 | 0.2 |
| 0x07c | 4 | FlyWheelFriction | 250 | 250 | 250 | 250 |
| 0x080 | 4 | EngineResistance | 0 | 0 | 0 | 1 |
| 0x084 | 4 | EngineLowEndTorqueFactor | 0.5 | 0.1 | 0.5 | 2 |
| 0x088 | 4 | EngineBraking | 500 | 125 | 500 | 500 |
| 0x08c | 4 | Differential | 2.9 | 2.1 | 3.6 | 6 |

## base

| off | size | field | CARBB1GT | min | median | max |
|---|---|---|---|---|---|---|
| 0x000 | 16 | RearRightWheelPosition | (0.85, -0.2, -1.5) | | | |
| 0x010 | 16 | FrontRightWheelPosition | (0.85, -0.2, 1.1) | | | |
| 0x020 | 16 | CoMOffset | (5000, 0, 0) | | | |
| 0x030 | 16 | BrakeScaleToFactor | (5, 3, 5) | | | |
| 0x040 | 4 | YawDampingOnTakeOff | 0.04 | 0 | 0.04 | 0.2 |
| 0x044 | 4 | TractionLineLength | 0.2 | 0.1 | 0.2 | 0.2 |
| 0x048 | 4 | TimeForFullBrake | 4 | 1.5 | 3 | 5 |
| 0x04c | 4 | SurfaceRoughnessFactor | 0.8 | 0 | 0.8 | 1 |
| 0x050 | 4 | SurfaceRearGripFactor | 0.75 | 0 | 0.8 | 1 |
| 0x054 | 4 | SurfaceFrontGripFactor | 0.231 | 0 | 0.264 | 0.33 |
| 0x058 | 4 | SurfaceDragFactor | 0.1 | 0 | 0.2 | 1 |
| 0x05c | 4 | RollLimitOnTakeOff | 0.8 | 0.575 | 0.66 | 100 |
| 0x060 | 4 | RollDampingOnTakeOff | 0.0025 | 0 | 0.0035 | 0.4 |
| 0x064 | 4 | RearWheelMass | 30 | 20 | 30 | 120 |
| 0x068 | 4 | RearTireStaticFrictionCoefficient | 3.1 | 1.5 | 2.75 | 20 |
| 0x06c | 4 | RearTireLongForceBias | 0 | -0.2 | 0 | 0.4 |
| 0x070 | 4 | RearTireDynamicFrictionCoefficient | 3.1 | 1.5 | 2.75 | 5.1 |
| 0x074 | 4 | RearTireAdhesiveLimit | 2.7e+04 | 1.5e+04 | 2.5e+04 | 1e+05 |
| 0x078 | 4 | RearLongGripCurvePeakSlipRatio | 0.3 | 0.15 | 0.3 | 0.5 |
| 0x07c | 4 | RearLongGripCurvePeakCoefficient | 1.5 | 0.6 | 1.3 | 4 |
| 0x080 | 4 | RearLongGripCurveFloorSlipRatio | 1 | 0.5 | 1 | 2 |
| 0x084 | 4 | RearLongGripCurveFallCoefficient | 0.8 | 0.2 | 0.8 | 3 |
| 0x088 | 4 | RearLatGripCurvePeakSlipRatio | 0.4 | 0.2 | 0.5 | 1 |
| 0x08c | 4 | RearLatGripCurvePeakCoefficient | 1.8 | 0.5 | 2 | 4 |
| 0x090 | 4 | RearLatGripCurveFloorSlipRatio | 3 | 0.8 | 3 | 3.5 |
| 0x094 | 4 | RearLatGripCurveFallCoefficient | 1.3 | 0.5 | 1.3 | 2.5 |
| 0x098 | 4 | RearLatGripCurveDriftPeakSlipRatio | 0.75 | 0.4 | 1 | 1 |
| 0x09c | 4 | PowerToRear | 1 | 0 | 1 | 1 |
| 0x0a0 | 4 | PowerToFront | 0 | 0 | 0 | 1 |
| 0x0a4 | 4 | PitchDampingOnTakeOff | 0.75 | 0 | 0.9 | 0.95 |
| 0x0a8 | 4 | MaxSpeed | 170 | 70 | 154 | 201 |
| 0x0ac | 4 | MagicBrakeFactorTurning | 1 | 0 | 0.5 | 3 |
| 0x0b0 | 4 | MagicBrakeFactorStraightLine | 1 | 0 | 4.886 | 10 |
| 0x0b4 | 4 | LowSpeedTyreFrictionTractionControl | 13 | 0 | 12 | 75 |
| 0x0b8 | 4 | LowSpeedThrottleTractionControl | 13 | 0 | 15 | 80 |
| 0x0bc | 4 | LowSpeedDrivingSpeed | 70 | 50 | 50 | 100 |
| 0x0c0 | 4 | LockBrakeScale | 1 | 0.3 | 1 | 1 |
| 0x0c4 | 4 | LinearDrag | 0.1 | 0 | 0.25 | 1 |
| 0x0c8 | 4 | HighSpeedAngularDamping | 0.125 | 0.02 | 0.15 | 0.15 |
| 0x0cc | 4 | FrontWheelMass | 30 | 20 | 30 | 120 |
| 0x0d0 | 4 | FrontTireStaticFrictionCoefficient | 3.1 | 1.5 | 2.75 | 20 |
| 0x0d4 | 4 | FrontTireLongForceBias | 0 | -0.2 | 0 | 0.5 |
| 0x0d8 | 4 | FrontTireDynamicFrictionCoefficient | 3.1 | 1.5 | 2.75 | 5.1 |
| 0x0dc | 4 | FrontTireAdhesiveLimit | 2.7e+04 | 1.5e+04 | 2.5e+04 | 1e+05 |
| 0x0e0 | 4 | FrontLongGripCurvePeakSlipRatio | 0.3 | 0.2 | 0.3 | 1 |
| 0x0e4 | 4 | FrontLongGripCurvePeakCoefficient | 2 | 0.4 | 1.5 | 3.6 |
| 0x0e8 | 4 | FrontLongGripCurveFloorSlipRatio | 1.5 | 1 | 1.5 | 2 |
| 0x0ec | 4 | FrontLongGripCurveFallCoefficient | 1 | 0.1 | 1 | 2 |
| 0x0f0 | 4 | FrontLatGripCurvePeakSlipRatio | 0.4 | 0.2 | 0.4 | 1 |
| 0x0f4 | 4 | FrontLatGripCurvePeakCoefficient | 2.2 | 1 | 2 | 4 |
| 0x0f8 | 4 | FrontLatGripCurveFloorSlipRatio | 3 | 1 | 3 | 3.5 |
| 0x0fc | 4 | FrontLatGripCurveFallCoefficient | 1.7 | 0.625 | 1.5 | 2.5 |
| 0x100 | 4 | FrontLatGripCurveDriftPeakSlipRatio | 0.75 | 0.4 | 1 | 1 |
| 0x104 | 4 | DrivingMass | 1360 | 380 | 1587 | 1.5e+04 |
| 0x108 | 4 | DriveTimeDeformLimitX | 0.05 | 0.0001 | 0.05 | 0.3 |
| 0x10c | 4 | DriveTimeDeformLimitPosZ | 0.125 | 0.0001 | 0.2 | 0.4 |
| 0x110 | 4 | DriveTimeDeformLimitNegZ | 0.3 | 0.0001 | 0.35 | 0.5 |
| 0x114 | 4 | DriveTimeDeformLimitNegY | 0.25 | 0 | 0.2 | 0.4 |
| 0x118 | 4 | DownForceZOffset | 0.07 | 0 | 0 | 1 |
| 0x11c | 4 | DownForce | 17 | 6 | 17.5 | 32 |
| 0x120 | 4 | CrashExtraYawVelocityFactor | 0.3 | 0.3 | 0.3 | 0.3 |
| 0x124 | 4 | CrashExtraRollVelocityFactor | 0.3 | 0.3 | 0.3 | 0.3 |
| 0x128 | 4 | CrashExtraPitchVelocityFactor | 0 | 0 | 0 | 0 |
| 0x12c | 4 | CrashExtraLinearVelocityFactor | 0.3 | 0.3 | 0.3 | 0.3 |
| 0x130 | 4 | AngularDrag | 0 | 0 | 0.05 | 0.75 |

## steering

| off | size | field | CARBB1GT | min | median | max |
|---|---|---|---|---|---|---|
| 0x000 | 4 | TimeForLock | 0.45 | 0.1 | 0.4 | 1.5 |
| 0x004 | 4 | StraightReactionBias | 2 | 1 | 2 | 5 |
| 0x008 | 4 | SpeedForMinAngle | 180 | 50 | 150 | 180 |
| 0x00c | 4 | SpeedForMaxAngle | 30 | 30 | 30 | 30 |
| 0x010 | 4 | MinAngle | 1.2 | 0.1 | 1.5 | 5 |
| 0x014 | 4 | MaxAngle | 12 | 9 | 13 | 20 |
| 0x018 | 4 | UNKNOWN_b67118b71c8c4ea4 | 4 | 2.5 | 4 | 8 |
| 0x01c | 4 | UNKNOWN_76de01df6c64f9eb | 0.2 | 0 | 0 | 0.2 |
| 0x020 | 4 | UNKNOWN_5886593ed8da9bdb | 1 | 0.5 | 0.5 | 1 |
| 0x024 | 4 | UNKNOWN_d947a0ffcc1156e9 | 0.1 | 0 | 0 | 0.1 |
| 0x028 | 4 | UNKNOWN_7710ce30cf708ca3 | 1 | 1 | 3 | 3 |
| 0x02c | 4 | UNKNOWN_699252806e7dc85b | 1 | 1 | 2.5 | 2.5 |
| 0x030 | 4 | UNKNOWN_541b1da96e903ae2 | 20 | 0 | 0 | 20 |
| 0x034 | 4 | UNKNOWN_6e74085d7677b27c | 0.5 | 0.5 | 0.5 | 0.5 |

## suspension

| off | size | field | CARBB1GT | min | median | max |
|---|---|---|---|---|---|---|
| 0x000 | 4 | UpwardMovement | 0.0725 | 0.055 | 0.09 | 0.3 |
| 0x004 | 4 | TimeToDampAfterLanding | 0.1 | 0 | 0.1 | 0.1 |
| 0x008 | 4 | Strength | 0.1 | 0.1 | 0.1 | 0.2 |
| 0x00c | 4 | SpringLength | 0.1 | 0.05 | 0.11 | 0.35 |
| 0x010 | 4 | RearHeight | 0.04 | -0.15 | -0.01 | 0.075 |
| 0x014 | 4 | MaxYawDampingOnLanding | 1 | 0 | 1 | 1 |
| 0x018 | 4 | MaxVertVelocityDampingOnLanding | 0.1 | 0 | 0.1 | 0.1 |
| 0x01c | 4 | MaxRollDampingOnLanding | 1 | 0 | 1 | 1 |
| 0x020 | 4 | MaxPitchDampingOnLanding | 0.6 | 0 | 0.6 | 0.6 |
| 0x024 | 4 | InAirDamping | 30 | 30 | 30 | 30 |
| 0x028 | 4 | FrontHeight | 0.04 | -0.075 | 0 | 0.1 |
| 0x02c | 4 | DownwardMovement | 0.125 | 0.065 | 0.12 | 0.3 |
| 0x030 | 4 | Dampening | 3.5 | 1.5 | 3.5 | 20 |

## bodyroll

| off | size | field | CARBB1GT | min | median | max |
|---|---|---|---|---|---|---|
| 0x000 | 4 | WheelLongForceHeightOffset | -0.2 | -1.25 | -0.3 | 0.1 |
| 0x004 | 4 | WheelLatForceHeightOffset | -0.055 | -0.2 | -0.05 | 0.1 |
| 0x008 | 4 | WeightTransferDecayZ | 0.8 | 0 | 0.6 | 0.99 |
| 0x00c | 4 | WeightTransferDecayX | 0.6 | 0 | 0.8 | 0.9 |
| 0x010 | 4 | RollSpringStiffness | 0.3 | 0.04 | 0.3 | 0.3 |
| 0x014 | 4 | RollSpringDampening | 0.8 | 0 | 0.8 | 0.8 |
| 0x018 | 4 | PitchSpringStiffness | 0.3 | 0.08 | 0.3 | 0.3 |
| 0x01c | 4 | PitchSpringDampening | 0.1 | 0 | 0.1 | 0.1 |
| 0x020 | 4 | FactorOfWeightZ | 0.1 | 0 | 0.1 | 1 |
| 0x024 | 4 | FactorOfWeightX | 0.15 | 0 | 0.1 | 1 |

## drift

| off | size | field | CARBB1GT | min | median | max |
|---|---|---|---|---|---|---|
| 0x000 | 16 | DriftScaleToYawTorque | (1.25e+04, 2.5e+04, 3.75e+04) | | | |
| 0x010 | 4 | WheelSlip | 0.25 | 0.05 | 0.24 | 0.95 |
| 0x014 | 4 | TimeToCapScale | 0.85 | 0.25 | 0.85 | 1 |
| 0x018 | 4 | TimeForNaturalDrift | 10 | 0 | 10 | 10 |
| 0x01c | 4 | SteeringDriftScaleFactor | 0.3 | 0.05 | 0.4 | 0.9 |
| 0x020 | 4 | SideForcePeakDriftAngle | 22.5 | 10 | 20 | 35 |
| 0x024 | 4 | SideForceMagnitude | 20 | 0 | 22 | 45 |
| 0x028 | 4 | SideForceDriftSpeedCutOff | 100 | 1 | 100 | 100 |
| 0x02c | 4 | SideForceDriftAngleCutOff | 45 | 30 | 50 | 65 |
| 0x030 | 4 | SideForceDirftScaleCutOff | 0.1 | 0.001 | 0.2 | 0.75 |
| 0x034 | 4 | NeutralTimeToReduceDrift | 0 | 0 | 0 | 0.5 |
| 0x038 | 4 | NaturalYawTorqueCutOffAngle | 11.25 | 0 | 11.25 | 25 |
| 0x03c | 4 | NaturalYawTorque | 1.1e+04 | 0 | 9000 | 2.2e+04 |
| 0x040 | 4 | UNKNOWN_5802178848566e13 | 0.3 | 0 | 0.3 | 0.3 |
| 0x044 | 4 | NaturalDriftStartSlip | 0.92 | 0 | 0.92 | 0.92 |
| 0x048 | 4 | NaturalDriftScaleDecay | 0.4 | 0.05 | 0.55 | 1.1 |
| 0x04c | 4 | MinSpeedForDrift | 40 | 30 | 40 | 70 |
| 0x050 | 4 | InitialDriftPushTime | 3 | 0.3 | 2 | 10 |
| 0x054 | 4 | InitialDriftPushScaleLimit | 0.3 | 0 | 0.2 | 0.5 |
| 0x058 | 4 | InitialDriftPushDynamicInc | 6 | 0 | 5 | 8.5 |
| 0x05c | 4 | UNKNOWN_e894f15c3a33f756 | 0.05 | 0 | 0.05 | 0.2 |
| 0x060 | 4 | GripFromSteering | 0 | 0 | 0 | 0 |
| 0x064 | 4 | UNKNOWN_f72126f1df26ff84 | 0.05 | 0.05 | 0.05 | 0.05 |
| 0x068 | 4 | GripFromBrake | 0 | 0 | 0 | 0 |
| 0x06c | 4 | GasDriftScaleFactor | 0.1 | 0.05 | 0.125 | 1.5 |
| 0x070 | 4 | UNKNOWN_a3ff081c2c8afe79 | 0.3 | 0 | 0.3 | 0.3 |
| 0x074 | 4 | ForcedDriftStartSlip | 0.45 | 0.1 | 0.45 | 1 |
| 0x078 | 4 | DriftTorqueFallOff | 0.1 | 0.1 | 0.1 | 0.2 |
| 0x07c | 4 | DriftSidewaysDamping | 0.02 | 0.01125 | 0.02 | 0.02 |
| 0x080 | 4 | DriftMaxAngle | 90 | 45 | 60 | 90 |
| 0x084 | 4 | DriftAngularDamping | 0.1 | 0.05 | 0.125 | 0.2 |
| 0x088 | 4 | CounterSteeringDriftScaleFactor | 2.5 | 0.75 | 1.8 | 5 |
| 0x08c | 4 | CappedScale | 0.75 | 0 | 0.75 | 1 |
| 0x090 | 4 | BrakingDriftScaleFactor | 0.6 | 0.25 | 0.45 | 2 |
| 0x094 | 4 | BaseCounterSteeringDriftScaleFactor | 0.45 | 0.2 | 0.45 | 0.6 |

## boost

| off | size | field | CARBB1GT | min | median | max |
|---|---|---|---|---|---|---|
| 0x000 | 4 | MaxBoostSpeed | 185 | 120 | 175 | 200 |
| 0x004 | 4 | BoostRule | 1.401e-45 | 1.401e-45 | 1.401e-45 | 1.401e-45 |
| 0x008 | 4 | BoostKickTime | 0.1 | 0.1 | 0.1 | 0.1 |
| 0x00c | 4 | BoostKickMinTime | 0.75 | 0 | 0.5 | 1.5 |
| 0x010 | 4 | BoostKickMaxTime | 1 | 0 | 1 | 2 |
| 0x014 | 4 | BoostKickMaxStartSpeed | 100 | 100 | 100 | 180 |
| 0x018 | 4 | BoostKickHeightOffset | 0 | -0.5 | 0 | 0 |
| 0x01c | 4 | BoostKickAcceleration | 15 | 0 | 15 | 50 |
| 0x020 | 4 | BoostKick | 5 | 0 | 0 | 5 |
| 0x024 | 4 | BoostHeightOffset | 0 | 0 | 0 | 0 |
| 0x028 | 4 | BoostBase | 1 | 0.2 | 1 | 1.5 |
| 0x02c | 4 | BoostAcceleration | 5 | 0 | 7 | 12 |
| 0x030 | 4 | UNKNOWN_d8b1ff614f668e99 | 170 | 170 | 175 | 180 |
| 0x034 | 4 | UNKNOWN_19fce0dd51c89e9e | 0.1 | 0.1 | 0.1 | 0.1 |
| 0x038 | 4 | UNKNOWN_a01dce0998508bbd | 5 | 5 | 5 | 7.5 |
| 0x03c | 4 | UNKNOWN_c65a22b9e6bec80a | 1 | 1 | 1 | 1 |

## collision

| off | size | field | CARBB1GT | min | median | max |
|---|---|---|---|---|---|---|
| 0x000 | 16 | UNKNOWN_9106817ebf35feae | (90, 0, 0) | | | |

## Drift unknowns and two shipped-code readings (analysis)

Name recovery method: the 64-bit name hash is lookup8 with seed 0xABCDEF0011223344 (`bp_ice::hash_key`,
ported to Python and checked against the three known class keys). Candidates were tested against the four
drift hashes, so an exact match would name the field:
- every identifier under `GameSource/Physics` and `GameSource/AttribSys` plus `Vehicle*` (about 37.8k);
- every contiguous token run of those identifiers, CamelCase-joined with the `KF_`/`m`/`mv` prefixes stripped
  (about 159k);
- 1-3 word combinations from 107 drift/physics words (about 1.24M).
No match. The generated class `physicsvehicledriftattribs.h` has no member names (constructor only), so the
C++ side gives only offsets. The four words are therefore left as `UNKNOWN_<hash>`.

Drift record offsets that the shipped code reads (VehicleAttribs.cpp:1017-1100) cover every named drift field
except the four unknowns and `NaturalDriftStartSlip` (0x44) and `InitialDriftPushScaleLimit` (0x54). No reader
of the drift record exists outside VehicleAttribs.cpp. So 0x40/0x5C/0x64/0x70 do not affect the physics as shipped.

Other fields the shipped code streams but never reads (checked with grep over VehiclePhysics.cpp):
`GripFromSteering` (0x60), `GripFromBrake` (0x68), `TimeForNaturalDrift` (0x18); only `DriftTorqueFallOff` (0x78)
is read, at VehiclePhysics.cpp:3922.

Misleading names in the drift and base records (the hash names are right; the code uses the word for another role):
- drift 0x74 `ForcedDriftStartSlip` is read as the counter-steer torque scale (VehicleAttribs.cpp:1087, VehiclePhysics.cpp:3948).
- drift 0x58 `InitialDriftPushDynamicInc` is read as the max power-slide factor (VehicleAttribs.cpp:1092, VehiclePhysics.cpp:4036).
- base 0x20 `CoMOffset.x` is read as the drift gas-let-off torque kick (VehicleAttribs.cpp:851-852, "AS SHIPPED").
  This explains the CoMOffset.x anomaly in `research/formats/attribsys.md`: on CARBB1GT it is 5000, which is the kick torque, not a centre-of-mass offset.
