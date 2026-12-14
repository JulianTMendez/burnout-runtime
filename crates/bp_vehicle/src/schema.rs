// GENERATED from the class definitions of the game's attribute schema (field name hash -> byte offset).
// Names were recovered by hashing candidate identifiers with the engine's 64-bit text hash and matching the
// schema's stored keys; a match is exact (64-bit). Fields marked UNKNOWN_* have a known offset/size but no
// recovered name. See research/formats/attribsys.md.

/// (name, byte offset, size in bytes); size 16 = a Vector3/Vector4 lane group, 4 = one float.
pub type Field = (&'static str, usize, usize);

pub const SUSPENSION_SIZE: usize = 0x34;
pub const SUSPENSION: &[Field] = &[
    ("UpwardMovement", 0x0, 4),
    ("TimeToDampAfterLanding", 0x4, 4),
    ("Strength", 0x8, 4),
    ("SpringLength", 0xc, 4),
    ("RearHeight", 0x10, 4),
    ("MaxYawDampingOnLanding", 0x14, 4),
    ("MaxVertVelocityDampingOnLanding", 0x18, 4),
    ("MaxRollDampingOnLanding", 0x1c, 4),
    ("MaxPitchDampingOnLanding", 0x20, 4),
    ("InAirDamping", 0x24, 4),
    ("FrontHeight", 0x28, 4),
    ("DownwardMovement", 0x2c, 4),
    ("Dampening", 0x30, 4),
];

pub const STEERING_SIZE: usize = 0x38;
pub const STEERING: &[Field] = &[
    ("TimeForLock", 0x0, 4),
    ("StraightReactionBias", 0x4, 4),
    ("SpeedForMinAngle", 0x8, 4),
    ("SpeedForMaxAngle", 0xc, 4),
    ("MinAngle", 0x10, 4),
    ("MaxAngle", 0x14, 4),
    ("UNKNOWN_b67118b71c8c4ea4", 0x18, 4),
    ("UNKNOWN_76de01df6c64f9eb", 0x1c, 4),
    ("UNKNOWN_5886593ed8da9bdb", 0x20, 4),
    ("UNKNOWN_d947a0ffcc1156e9", 0x24, 4),
    ("UNKNOWN_7710ce30cf708ca3", 0x28, 4),
    ("UNKNOWN_699252806e7dc85b", 0x2c, 4),
    ("UNKNOWN_541b1da96e903ae2", 0x30, 4),
    ("UNKNOWN_6e74085d7677b27c", 0x34, 4),
];

pub const ENGINE_SIZE: usize = 0x90;
pub const ENGINE: &[Field] = &[
    ("TorqueScales2", 0x0, 16),
    ("TorqueScales1", 0x10, 16),
    ("GearUpRPMs2", 0x20, 16),
    ("GearUpRPMs1", 0x30, 16),
    ("GearRatios2", 0x40, 16),
    ("GearRatios1", 0x50, 16),
    ("TransmissionEfficiency", 0x60, 4),
    ("TorqueFallOffRPM", 0x64, 4),
    ("MaxTorque", 0x68, 4),
    ("MaxRPM", 0x6c, 4),
    ("LSDMGearUpSpeed", 0x70, 4),
    ("GearChangeTime", 0x74, 4),
    ("FlyWheelInertia", 0x78, 4),
    ("FlyWheelFriction", 0x7c, 4),
    ("EngineResistance", 0x80, 4),
    ("EngineLowEndTorqueFactor", 0x84, 4),
    ("EngineBraking", 0x88, 4),
    ("Differential", 0x8c, 4),
];

// The four UNKNOWN_* drift words (0x40, 0x5C, 0x64, 0x70) are never read by the shipped code: no
// VehicleAttribs.cpp drift-block read touches them. Their hashes were tested against about 37k decomp
// identifiers and about 158k token-run/word-combination candidates with no match (see
// research/vehicle/handling_fields.md), so they stay unnamed.
pub const DRIFT_SIZE: usize = 0xa0;
pub const DRIFT: &[Field] = &[
    ("DriftScaleToYawTorque", 0x0, 16),
    ("WheelSlip", 0x10, 4),
    ("TimeToCapScale", 0x14, 4),
    ("TimeForNaturalDrift", 0x18, 4),
    ("SteeringDriftScaleFactor", 0x1c, 4),
    ("SideForcePeakDriftAngle", 0x20, 4),
    ("SideForceMagnitude", 0x24, 4),
    ("SideForceDriftSpeedCutOff", 0x28, 4),
    ("SideForceDriftAngleCutOff", 0x2c, 4),
    ("SideForceDirftScaleCutOff", 0x30, 4),
    ("NeutralTimeToReduceDrift", 0x34, 4),
    ("NaturalYawTorqueCutOffAngle", 0x38, 4),
    ("NaturalYawTorque", 0x3c, 4),
    ("UNKNOWN_5802178848566e13", 0x40, 4),
    ("NaturalDriftStartSlip", 0x44, 4),
    ("NaturalDriftScaleDecay", 0x48, 4),
    ("MinSpeedForDrift", 0x4c, 4),
    ("InitialDriftPushTime", 0x50, 4),
    ("InitialDriftPushScaleLimit", 0x54, 4),
    ("InitialDriftPushDynamicInc", 0x58, 4),
    ("UNKNOWN_e894f15c3a33f756", 0x5c, 4),
    ("GripFromSteering", 0x60, 4),
    ("UNKNOWN_f72126f1df26ff84", 0x64, 4),
    ("GripFromBrake", 0x68, 4),
    ("GasDriftScaleFactor", 0x6c, 4),
    ("UNKNOWN_a3ff081c2c8afe79", 0x70, 4),
    ("ForcedDriftStartSlip", 0x74, 4),
    ("DriftTorqueFallOff", 0x78, 4),
    ("DriftSidewaysDamping", 0x7c, 4),
    ("DriftMaxAngle", 0x80, 4),
    ("DriftAngularDamping", 0x84, 4),
    ("CounterSteeringDriftScaleFactor", 0x88, 4),
    ("CappedScale", 0x8c, 4),
    ("BrakingDriftScaleFactor", 0x90, 4),
    ("BaseCounterSteeringDriftScaleFactor", 0x94, 4),
];

pub const COLLISION_SIZE: usize = 0x10;
pub const COLLISION: &[Field] = &[
    ("UNKNOWN_9106817ebf35feae", 0x0, 16),
];

pub const BOOST_SIZE: usize = 0x40;
pub const BOOST: &[Field] = &[
    ("MaxBoostSpeed", 0x0, 4),
    ("BoostRule", 0x4, 4),
    ("BoostKickTime", 0x8, 4),
    ("BoostKickMinTime", 0xc, 4),
    ("BoostKickMaxTime", 0x10, 4),
    ("BoostKickMaxStartSpeed", 0x14, 4),
    ("BoostKickHeightOffset", 0x18, 4),
    ("BoostKickAcceleration", 0x1c, 4),
    ("BoostKick", 0x20, 4),
    ("BoostHeightOffset", 0x24, 4),
    ("BoostBase", 0x28, 4),
    ("BoostAcceleration", 0x2c, 4),
    ("UNKNOWN_d8b1ff614f668e99", 0x30, 4),
    ("UNKNOWN_19fce0dd51c89e9e", 0x34, 4),
    ("UNKNOWN_a01dce0998508bbd", 0x38, 4),
    ("UNKNOWN_c65a22b9e6bec80a", 0x3c, 4),
];

pub const BODYROLL_SIZE: usize = 0x28;
pub const BODYROLL: &[Field] = &[
    ("WheelLongForceHeightOffset", 0x0, 4),
    ("WheelLatForceHeightOffset", 0x4, 4),
    ("WeightTransferDecayZ", 0x8, 4),
    ("WeightTransferDecayX", 0xc, 4),
    ("RollSpringStiffness", 0x10, 4),
    ("RollSpringDampening", 0x14, 4),
    ("PitchSpringStiffness", 0x18, 4),
    ("PitchSpringDampening", 0x1c, 4),
    ("FactorOfWeightZ", 0x20, 4),
    ("FactorOfWeightX", 0x24, 4),
];

pub const BASE_SIZE: usize = 0x140;
pub const BASE: &[Field] = &[
    ("RearRightWheelPosition", 0x0, 16),
    ("FrontRightWheelPosition", 0x10, 16),
    ("CoMOffset", 0x20, 16),
    ("BrakeScaleToFactor", 0x30, 16),
    ("YawDampingOnTakeOff", 0x40, 4),
    ("TractionLineLength", 0x44, 4),
    ("TimeForFullBrake", 0x48, 4),
    ("SurfaceRoughnessFactor", 0x4c, 4),
    ("SurfaceRearGripFactor", 0x50, 4),
    ("SurfaceFrontGripFactor", 0x54, 4),
    ("SurfaceDragFactor", 0x58, 4),
    ("RollLimitOnTakeOff", 0x5c, 4),
    ("RollDampingOnTakeOff", 0x60, 4),
    ("RearWheelMass", 0x64, 4),
    ("RearTireStaticFrictionCoefficient", 0x68, 4),
    ("RearTireLongForceBias", 0x6c, 4),
    ("RearTireDynamicFrictionCoefficient", 0x70, 4),
    ("RearTireAdhesiveLimit", 0x74, 4),
    ("RearLongGripCurvePeakSlipRatio", 0x78, 4),
    ("RearLongGripCurvePeakCoefficient", 0x7c, 4),
    ("RearLongGripCurveFloorSlipRatio", 0x80, 4),
    ("RearLongGripCurveFallCoefficient", 0x84, 4),
    ("RearLatGripCurvePeakSlipRatio", 0x88, 4),
    ("RearLatGripCurvePeakCoefficient", 0x8c, 4),
    ("RearLatGripCurveFloorSlipRatio", 0x90, 4),
    ("RearLatGripCurveFallCoefficient", 0x94, 4),
    ("RearLatGripCurveDriftPeakSlipRatio", 0x98, 4),
    ("PowerToRear", 0x9c, 4),
    ("PowerToFront", 0xa0, 4),
    ("PitchDampingOnTakeOff", 0xa4, 4),
    ("MaxSpeed", 0xa8, 4),
    ("MagicBrakeFactorTurning", 0xac, 4),
    ("MagicBrakeFactorStraightLine", 0xb0, 4),
    ("LowSpeedTyreFrictionTractionControl", 0xb4, 4),
    ("LowSpeedThrottleTractionControl", 0xb8, 4),
    ("LowSpeedDrivingSpeed", 0xbc, 4),
    ("LockBrakeScale", 0xc0, 4),
    ("LinearDrag", 0xc4, 4),
    ("HighSpeedAngularDamping", 0xc8, 4),
    ("FrontWheelMass", 0xcc, 4),
    ("FrontTireStaticFrictionCoefficient", 0xd0, 4),
    ("FrontTireLongForceBias", 0xd4, 4),
    ("FrontTireDynamicFrictionCoefficient", 0xd8, 4),
    ("FrontTireAdhesiveLimit", 0xdc, 4),
    ("FrontLongGripCurvePeakSlipRatio", 0xe0, 4),
    ("FrontLongGripCurvePeakCoefficient", 0xe4, 4),
    ("FrontLongGripCurveFloorSlipRatio", 0xe8, 4),
    ("FrontLongGripCurveFallCoefficient", 0xec, 4),
    ("FrontLatGripCurvePeakSlipRatio", 0xf0, 4),
    ("FrontLatGripCurvePeakCoefficient", 0xf4, 4),
    ("FrontLatGripCurveFloorSlipRatio", 0xf8, 4),
    ("FrontLatGripCurveFallCoefficient", 0xfc, 4),
    ("FrontLatGripCurveDriftPeakSlipRatio", 0x100, 4),
    ("DrivingMass", 0x104, 4),
    ("DriveTimeDeformLimitX", 0x108, 4),
    ("DriveTimeDeformLimitPosZ", 0x10c, 4),
    ("DriveTimeDeformLimitNegZ", 0x110, 4),
    ("DriveTimeDeformLimitNegY", 0x114, 4),
    ("DownForceZOffset", 0x118, 4),
    ("DownForce", 0x11c, 4),
    ("CrashExtraYawVelocityFactor", 0x120, 4),
    ("CrashExtraRollVelocityFactor", 0x124, 4),
    ("CrashExtraPitchVelocityFactor", 0x128, 4),
    ("CrashExtraLinearVelocityFactor", 0x12c, 4),
    ("AngularDrag", 0x130, 4),
];
