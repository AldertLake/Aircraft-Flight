// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "CoreMinimal.h"
#include "AircraftGearIOTypes.generated.h"

/** Selects which aircraft toe-brake circuit commands a brake-enabled wheel. */
UENUM(BlueprintType)
enum class EGearBrakeSide : uint8
{
    Both = 0    UMETA(DisplayName = "All Channels / Both"),
    Left = 1    UMETA(DisplayName = "Left Channel"),
    Right = 2   UMETA(DisplayName = "Right Channel"),
};

FORCEINLINE float ResolveGearBrakePressure(EGearBrakeSide Side, float LeftPressure, float RightPressure)
{
    const float Left = FMath::Clamp(FMath::IsFinite(LeftPressure) ? LeftPressure : 0.0f, 0.0f, 1.0f);
    const float Right = FMath::Clamp(FMath::IsFinite(RightPressure) ? RightPressure : 0.0f, 0.0f, 1.0f);
    switch (Side)
    {
    case EGearBrakeSide::Left:
        return Left;
    case EGearBrakeSide::Right:
        return Right;
    case EGearBrakeSide::Both:
    default:
        return FMath::Max(Left, Right);
    }
}

/** Immediate steering shaping and physics-thread hydraulic brake pressure slew. */
USTRUCT(BlueprintType)
struct FGearControlSettings
{
    GENERATED_BODY()

    /** Immediate signed steering response exponent. 1 is linear; 2 is squared. Each wheel's SteeringRateDegreesPerSecond is the sole physical steering slew. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ground Control", meta = (ClampMin = "0.01", UIMin = "0.01"))
    float SteeringResponseExponent = 2.0f;

    /** Maximum hydraulic wheel-brake pressure increase per second. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ground Control", meta = (ClampMin = "0.0", UIMin = "0.0"))
    float WheelBrakeApplicationRate = 6.0f;

    /** Maximum hydraulic wheel-brake pressure decrease per second. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ground Control", meta = (ClampMin = "0.0", UIMin = "0.0"))
    float WheelBrakeReleaseRate = 10.0f;
};

/** Raw pilot wheel-brake, nosewheel steering, and gear retraction commands. */
USTRUCT(BlueprintType)
struct FAircraftGearInput
{
    GENERATED_BODY()

    /** Ground steering request [-1, 1]. Positive = steer right. */
    UPROPERTY(BlueprintReadWrite, Category = "Ground Control")
    float Steering = 0.f;

    /** Raw left brake-channel request [0, 1]; routed to wheels assigned to the left channel. */
    UPROPERTY(BlueprintReadWrite, Category = "Ground Control")
    float LeftBrake = 0.f;

    /** Raw right brake-channel request [0, 1]; routed to wheels assigned to the right channel. */
    UPROPERTY(BlueprintReadWrite, Category = "Ground Control")
    float RightBrake = 0.f;

    /** Latched parking-brake switch state. Requests full pressure on both brake sides. */
    UPROPERTY(BlueprintReadWrite, Category = "Ground Control")
    bool bParkingBrake = false;

    /** Retraction lever: false = gear down, true = gear up. */
    UPROPERTY(BlueprintReadWrite, Category = "Ground Control")
    bool bGearRetracted = false;
};

/** Unified Blueprint-ready wheel kinematics and telemetry output.
 *  Spin is a bone-local axis-angle; steering is aircraft component +Z yaw.
 *  Compose steering * incoming bone * spin, then add the component-space LocationOffset. */
USTRUCT(BlueprintType)
struct AIRCRAFTFLIGHTRUNTIME_API FAircraftWheelOutput
{
    GENERATED_BODY()

    UPROPERTY(BlueprintReadOnly, Category = "Wheel Animation")
    int32 WheelIndex = INDEX_NONE;

    UPROPERTY(BlueprintReadOnly, Category = "Wheel Animation")
    FName BoneName = NAME_None;

    /** True after a complete physics result has been received for this wheel. */
    UPROPERTY(BlueprintReadOnly, Category = "Wheel Animation")
    bool bIsValid = false;

    /** Signed angle about SpindleAxis using quaternion axis-angle semantics. Forward roll is positive with the default +Y spindle. */
    UPROPERTY(BlueprintReadOnly, Category = "Wheel Animation")
    float SpinAngleDegrees = 0.0f;

    /** Physical wheel steering angle about aircraft component +Z; positive steers right. */
    UPROPERTY(BlueprintReadOnly, Category = "Wheel Animation")
    float SteeringAngleDegrees = 0.0f;

    /** Normalized spindle in the incoming wheel bone's local space. Stable local setup metadata, not network payload. */
    UPROPERTY(BlueprintReadOnly, Category = "Wheel Animation")
    FVector SpindleAxis = FVector::RightVector;

    /** Ready suspension translation along the configured suspension axis. */
    UPROPERTY(BlueprintReadOnly, Category = "Wheel Animation")
    FVector LocationOffset = FVector::ZeroVector;

    /** Signed revolutions per minute about SpindleAxis. SpinAngleDegrees advances by RPM * 6 * seconds; forward roll is positive. */
    UPROPERTY(BlueprintReadOnly, Category = "Wheel Animation", meta = (DisplayName = "Wheel RPM"))
    float WheelRPM = 0.0f;

    /** 0 is full droop and 1 is full compression, using the smoothed visual offset. */
    UPROPERTY(BlueprintReadOnly, Category = "Wheel Animation", meta = (ClampMin = "0.0", ClampMax = "1.0"))
    float SuspensionCompression = 0.0f;

    UPROPERTY(BlueprintReadOnly, Category = "Wheel Animation", meta = (DisplayName = "Suspension Offset (cm)"))
    float SuspensionOffsetCm = 0.0f;

    UPROPERTY(BlueprintReadOnly, Category = "Wheel Telemetry", meta = (DisplayName = "Wheel Radius (cm)"))
    float WheelRadiusCm = 0.0f;

    UPROPERTY(BlueprintReadOnly, Category = "Wheel Telemetry", meta = (DisplayName = "Spring Force (N)"))
    float SpringForceN = 0.0f;

    /** Normal load used to limit tire forces, in newtons. */
    UPROPERTY(BlueprintReadOnly, Category = "Wheel Telemetry", meta = (DisplayName = "Wheel Load Force (N)"))
    float WheelLoadForceN = 0.0f;

    UPROPERTY(BlueprintReadOnly, Category = "Wheel Telemetry", meta = (DisplayName = "Applied Brake Torque (Nm)"))
    float AppliedBrakeTorqueNm = 0.0f;

    UPROPERTY(BlueprintReadOnly, Category = "Wheel Telemetry", meta = (DisplayName = "Applied Brake Pressure"))
    float AppliedBrakePressure = 0.0f;

    /** Continuous acute contact slip, including tiny motion; this raw angle drives tire resistance. */
    UPROPERTY(BlueprintReadOnly, Category = "Wheel Telemetry", meta = (DisplayName = "Slip Angle (Degrees)"))
    float SlipAngleDegrees = 0.0f;

    UPROPERTY(BlueprintReadOnly, Category = "Wheel Telemetry", meta = (DisplayName = "Slip Magnitude (Percent)"))
    float SlipMagnitudePercent = 0.0f;

    /** Contact slip angle for effects when support-relative planar speed is >= 10 cm/s; otherwise zero. */
    UPROPERTY(BlueprintReadOnly, Category = "Wheel Telemetry", meta = (DisplayName = "Skid Magnitude (Degrees)"))
    float SkidMagnitudeDegrees = 0.0f;

    UPROPERTY(BlueprintReadOnly, Category = "Wheel State")
    bool bInContact = false;

    UPROPERTY(BlueprintReadOnly, Category = "Wheel State")
    bool bIsLocked = false;

    UPROPERTY(BlueprintReadOnly, Category = "Wheel State")
    bool bIsSlipping = false;

    /** Qualified contact skid warning: meaningful planar motion and angle above SkidThreshold. */
    UPROPERTY(BlueprintReadOnly, Category = "Wheel State")
    bool bIsSkidding = false;

    UPROPERTY(BlueprintReadOnly, Category = "Wheel State")
    bool bAntiSkidActive = false;

    /** Clears changing values while preserving stable setup metadata. */
    void ResetDynamicState()
    {
        bIsValid = false;
        SpinAngleDegrees = SteeringAngleDegrees = 0.0f;
        LocationOffset = FVector::ZeroVector;
        WheelRPM = 0.0f;
        SuspensionCompression = 0.0f;
        SuspensionOffsetCm = 0.0f;
        SpringForceN = 0.0f;
        WheelLoadForceN = 0.0f;
        AppliedBrakeTorqueNm = 0.0f;
        AppliedBrakePressure = 0.0f;
        SlipAngleDegrees = 0.0f;
        SlipMagnitudePercent = 0.0f;
        SkidMagnitudeDegrees = 0.0f;
        bInContact = false;
        bIsLocked = false;
        bIsSlipping = false;
        bIsSkidding = false;
        bAntiSkidActive = false;
    }
};

/** Consolidated landing gear output state and prepared wheel array. */
USTRUCT(BlueprintType)
struct AIRCRAFTFLIGHTRUNTIME_API FAircraftGearOutput
{
    GENERATED_BODY()

    UPROPERTY(BlueprintReadOnly, Category = "Gear State")
    bool bAnyWheelOnGround = false;

    UPROPERTY(BlueprintReadOnly, Category = "Gear State")
    int32 NumWheelsOnGround = 0;

    /** Bitmask (bits 0..15) indicating which configured wheels currently have ground contact. */
    UPROPERTY(BlueprintReadOnly, Category = "Gear State")
    int32 WheelContactMask = 0;

    /** Expected static load share carried by wheels with clean supporting contact. */
    UPROPERTY(BlueprintReadOnly, Category = "Gear State")
    float GroundSupportRatio = 0.0f;

    UPROPERTY(BlueprintReadOnly, Category = "Gear Controls")
    float AppliedSteeringCommand = 0.0f;

    UPROPERTY(BlueprintReadOnly, Category = "Gear Controls")
    float AppliedLeftBrakePressure = 0.0f;

    UPROPERTY(BlueprintReadOnly, Category = "Gear Controls")
    float AppliedRightBrakePressure = 0.0f;

    UPROPERTY(BlueprintReadOnly, Category = "Gear Controls")
    bool bParkingBrakeCommand = false;

    /** Effective gravity magnitude used for landing-gear resting loads, in m/s^2. */
    UPROPERTY(BlueprintReadOnly, Category = "Gear State")
    float EffectiveGravityMagnitude = 9.80665f;

    /** Prepared wheel kinematics and telemetry in authored setup/index order. */
    UPROPERTY(BlueprintReadOnly, Category = "Gear Wheels")
    TArray<FAircraftWheelOutput> Wheels;

    void Reset()
    {
        bAnyWheelOnGround = false;
        NumWheelsOnGround = 0;
        WheelContactMask = 0;
        GroundSupportRatio = 0.0f;
        AppliedSteeringCommand = 0.0f;
        AppliedLeftBrakePressure = 0.0f;
        AppliedRightBrakePressure = 0.0f;
        bParkingBrakeCommand = false;
        EffectiveGravityMagnitude = 9.80665f;
        Wheels.Reset();
    }
};

/** Local-only per-wheel raycast geometry and constraint solver diagnostics; never replicated. */
USTRUCT(BlueprintType)
struct AIRCRAFTFLIGHTRUNTIME_API FAircraftWheelTraceDiagnostic
{
    GENERATED_BODY()

    UPROPERTY(BlueprintReadOnly, Category = "Gear Diagnostics")
    FVector TraceStart = FVector::ZeroVector;

    UPROPERTY(BlueprintReadOnly, Category = "Gear Diagnostics")
    FVector TraceEnd = FVector::ZeroVector;

    UPROPERTY(BlueprintReadOnly, Category = "Gear Diagnostics")
    FVector ContactPoint = FVector::ZeroVector;

    UPROPERTY(BlueprintReadOnly, Category = "Gear Diagnostics")
    FVector HitLocation = FVector::ZeroVector;

    UPROPERTY(BlueprintReadOnly, Category = "Gear Diagnostics")
    FVector HitNormal = FVector::ZeroVector;

    UPROPERTY(BlueprintReadOnly, Category = "Gear Diagnostics")
    FVector SkidNormal = FVector::ZeroVector;

    UPROPERTY(BlueprintReadOnly, Category = "Gear Diagnostics")
    float SteeringTargetAngleDegrees = 0.0f;

    UPROPERTY(BlueprintReadOnly, Category = "Gear Diagnostics")
    float SteeringSpeedScale = 0.0f;

    UPROPERTY(BlueprintReadOnly, Category = "Gear Diagnostics")
    bool bBrakeFallbackActive = false;

    UPROPERTY(BlueprintReadOnly, Category = "Gear Diagnostics")
    bool bBrakeSolveFailed = false;
};

/** Local-only landing gear equilibrium and per-wheel trace diagnostics; never replicated. */
USTRUCT(BlueprintType)
struct AIRCRAFTFLIGHTRUNTIME_API FAircraftGearDiagnostics
{
    GENERATED_BODY()

    /** True when reference sprung loads balance mass and horizontal COM moments. False exposes an equal-load fallback. */
    UPROPERTY(BlueprintReadOnly, Category = "Gear Diagnostics")
    bool bSprungLoadEquilibriumValid = false;

    UPROPERTY(BlueprintReadOnly, Category = "Gear Diagnostics")
    TArray<FAircraftWheelTraceDiagnostic> WheelTraces;

    void Reset()
    {
        bSprungLoadEquilibriumValid = false;
        WheelTraces.Reset();
    }
};
