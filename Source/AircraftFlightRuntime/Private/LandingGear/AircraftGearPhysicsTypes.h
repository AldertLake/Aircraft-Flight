// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "LandingGear/AircraftGearSystem.h"
#include "Chaos/ParticleHandleFwd.h"

// Internal value-owned gear configuration, commands, and transient PT state.
// No reflected gameplay API or UObject access is required by these records.

// =============================================================================
//  RUNTIME STATE — per-wheel physics-thread transient data
// =============================================================================

struct FAircraftWheelPhysicsConfig
{
    float WheelRadius = 32.0f;
    float CorneringStiffness = 1000.0f;
    float FrictionForceMultiplier = 2.0f;
    float SideSlipModifier = 0.8f;
    float SlipThreshold = 20.0f;
    float SkidThreshold = 20.0f;
    float MaxSteeringAngleDegrees = 50.0f;
    bool bAffectedBySteering = false;
    float SteeringRateDegreesPerSecond = 120.0f;
    float MaxBrakeTorque = 1500.0f;
    bool bAffectedByBrake = true;
    EGearBrakeSide BrakeSide = EGearBrakeSide::Both;
    bool bAntiSkidEnabled = false;
    float AntiSkidMinimumSpeedKnots = 10.0f;
    FVector SuspensionAxis = FVector(0.0f, 0.0f, -1.0f);
    FVector SuspensionForceOffset = FVector::ZeroVector;
    float SuspensionMaxRaise = 10.0f;
    float SuspensionMaxDrop = 10.0f;
    float SpringRate = 500.0f;
    float SuspensionDampingRatio = 0.5f;
    float WheelLoadRatio = 0.5f;
    float RaycastSafetyMargin = 25.0f;
    EAircraftSuspensionMode SuspensionMode = EAircraftSuspensionMode::NativeChaosConstraint;
    EGearSweepShape SweepShape = EGearSweepShape::Spherecast;
    EGearSweepType SweepType = EGearSweepType::SimpleSweep;
    float SuspensionSmoothing = 0.0f;
};

// Numeric contact plus a solver-scoped handle, cleared after each substep.
struct FAircraftNativeGroundHit
{
    FVector Location=FVector::ZeroVector, ImpactPoint=FVector::ZeroVector;
    FVector Normal=FVector::ZeroVector, ImpactNormal=FVector::ZeroVector;
    float PenetrationDepth=0, Friction=1;
    bool bBlockingHit=false, bStartPenetrating=false;
    Chaos::FGeometryParticleHandle* Support=nullptr;
};

enum class EAircraftSuspensionFallback : uint8
{
    None, ConfiguredDirect, MissingTravel, MissingSpring, RejectedSpring, InvalidGeometry, InvalidReaction, Retired
};

struct FGearSuspensionReactionState
{
    FVector PointCm = FVector::ZeroVector;
    double Projection = 0, NormalForceN = 0;
    EAircraftSuspensionFallback Reason = EAircraftSuspensionFallback::None;
    bool bNativeSpringPrepared = false, bNativeHardstopPrepared = false, bDirectSpring = false, bDirectHardstop = false;
};

struct FGearWheelRuntimeState
{
    // Simulation state
    double AngularPositionRadians = 0.0;       // radians — wrapped after integration to preserve precision
    float AngularVelocityRadPerSecond = 0.0f;  // rad/s
    float SteeringAngle = 0.0f;         // degrees
    float SteeringTargetAngle = 0.0f;   // degrees
    float SteeringSpeedScale = 0.0f;    // [0, 1]
    float SuspensionOffset = 0.0f;      // cm — how far wheel has moved from rest
    float SmoothedSuspensionOffset = 0.0f; // cm — low-pass filtered offset for visual animation (matches Chaos)
    float WheelLoadForce = 0.0f;        // N — axial analytic/rest-load blend
    float SurfaceFriction = 1.0f;       // from PhysMaterial
#if WITH_DEV_AUTOMATION_TESTS
    float CapturedGripN=0;
#endif

    FGearSuspensionReactionState SuspensionReaction;

    // Contact
    bool bInContact = false;
    bool bWasInContact = false;
    bool bWasContactFromPenetration = false;
    // An overlap retained after the bounded retry is recovery-only in both
    // suspension modes. Native targets use the axial MTD; tire/bar reactions
    // wait for a clean hit because its impact point is not reliable.
    bool bContactFromPenetration = false;
    float ContactPenetration = 0.0f; // cm, when supplied by the overlap query
    FVector WorldLocation = FVector::ZeroVector;
    FVector LocalLocation = FVector::ZeroVector;
    FVector WorldVelocity = FVector::ZeroVector;
    FVector LocalVelocity = FVector::ZeroVector;

    // Friction output
    bool bIsSlipping = false;
    float SlipMagnitude = 0.0f;
    bool bIsSkidding = false;
    float SkidMagnitude = 0.0f;
    float SlipAngle = 0.0f;
    bool bAntiSkidActive = false;
    bool bBrakeFallbackActive = false, bBrakeSolveFailed = false;
    bool bIsLocked = false;

    // Animation & Telemetry
    float RotationAngleDegrees = 0.0f;  // degrees — direct local spindle axis-angle, positive for forward roll
    float SpringForce = 0.0f;
    float AppliedBrakeTorqueNm = 0.0f;
    float AppliedBrakePressure = 0.0f;

    // Trace
    FAircraftNativeGroundHit TraceResult;
    FVector TraceStart = FVector::ZeroVector;
    FVector TraceEnd = FVector::ZeroVector;
};

// =============================================================================
//  GEAR COMMAND — processed controls consumed by the gear simulation
// =============================================================================

struct FAircraftGearCommand
{
    float LeftBrakeCommand = 0.0f;
    float RightBrakeCommand = 0.0f;
    float SteeringCommand = 0.0f;  // authoritative shaped ground steering [-1, 1]
    bool bParkingBrakeCommand = false;
    float EffectiveGravityMagnitude = 9.80665f; // effective aircraft gravity in m/s^2
    bool bGearDownCommand = true;       // false = retracted (no simulation)
};

// =============================================================================
//  WHEEL PHYSICS PACKET — trivially-copyable PT-to-GT wheel snapshot
// =============================================================================

struct FAircraftWheelPhysicsPacket
{
    bool bInContact = false;
    bool bIsLocked = false;
    bool bIsSlipping = false;
    bool bIsSkidding = false;
    bool bAntiSkidActive = false;
    bool bBrakeFallbackActive = false;
    bool bBrakeSolveFailed = false;
    float WheelRadiusCm = 0.0f;
    float SuspensionOffsetCm = 0.0f;
    float SmoothedSuspensionOffsetCm = 0.0f;
    float SpringForceN = 0.0f;
    float WheelLoadForceN = 0.0f;
    float AngularVelocityRadPerSecond = 0.0f;
    float SpinAngleDegrees = 0.0f;
    float SteeringAngleDegrees = 0.0f;
    float SteeringTargetAngleDegrees = 0.0f;
    float SteeringSpeedScale = 0.0f;
    float AppliedBrakeTorqueNm = 0.0f;
    float AppliedBrakePressure = 0.0f;
    float SlipAngleDegrees = 0.0f;
    float SlipMagnitudePercent = 0.0f;
    float SkidMagnitudeDegrees = 0.0f;
    FVector ContactPoint = FVector::ZeroVector;
    FVector HitLocation = FVector::ZeroVector;
    FVector HitNormal = FVector::ZeroVector;
    FVector SkidNormal = FVector::ZeroVector;
    FVector TraceStart = FVector::ZeroVector;
    FVector TraceEnd = FVector::ZeroVector;
};

// =============================================================================
//  SUSPENSION SIM STATE — per-wheel spring/damper state
// =============================================================================

struct FGearSuspensionState
{
    FVector LocalRestPosition = FVector::ZeroVector;  // in chassis root body space
    float SpringDisplacement = 0.0f;
    float LastDisplacement = 0.0f;
    float LastSpeed = 0.0f;
    float SprungMass = 0.0f;
    float RestingForce = 0.0f;
    float NaturalFrequency = 0.0f;
    float DampingCoefficient = 0.0f;
    float EffectiveStiffness_N_cm = 0.0f;
    float EffectiveStiffness_N_m = 0.0f;
    float MaxLength = 0.0f;         // SuspensionMaxRaise + SuspensionMaxDrop
    float TraceLength = 0.0f;       // MaxLength + WheelRadius
};

// =============================================================================
//  RESOLVED ANTI-ROLL PAIR — plain game-thread snapshot for physics use
// =============================================================================

struct FResolvedGearAntiRollPair
{
    FName PairName = NAME_None;
    FName FirstWheelBone = NAME_None;
    FName SecondWheelBone = NAME_None;
    int32 FirstWheelIndex = INDEX_NONE;
    int32 SecondWheelIndex = INDEX_NONE;
    float RollbarScaling = 0.0f;
};

