// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "CoreMinimal.h"
#include "AircraftAssistanceTypes.generated.h"

/**
 * Authoring settings for the Virtual Instructor / Mouse Aim flight assistance helper.
 */
USTRUCT(BlueprintType)
struct AIRCRAFTFLIGHTRUNTIME_API FAircraftAssistanceSettings
{
    GENERATED_BODY()

    /** When true, assistance calculates and commands pitch (elevator). If false, pitch assistance is skipped and manual pitch passes through. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|Axes")
    bool bEnablePitchControl = true;

    /** When true, assistance calculates and commands roll (ailerons). If false, roll assistance is skipped and manual roll passes through. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|Axes")
    bool bEnableRollControl = true;

    /** When true, assistance calculates and commands yaw (rudder). If false, yaw assistance is skipped and rudder remains purely manual. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|Axes")
    bool bEnableYawControl = true;

    /** Master toggle for Bank-to-Turn (BTT) logic. When true, turns are executed by banking the lift vector. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|Modes")
    bool bEnableBankToTurn = true;

    /** When true, bounds desired angular rate by the authored stopping-distance curve when settling onto the target vector. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|Modes")
    bool bEnableDecelerationCurve = true;

    /** When true, reduces automatic pitch toward configured angle-of-attack or G limits; manual overrides retain pilot authority. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|Modes")
    bool bEnableEnvelopeProtection = true;

    /** When true, rudder is dedicated to turn coordination (canceling sideslip beta -> 0 and matching coordinated yaw rate). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|Modes")
    bool bEnableTurnCoordination = true;

    /** When true, schedules rate feedback by sqrt(reference dynamic pressure / actual dynamic pressure). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|Modes")
    bool bEnableGainScheduling = true;

    /** Maximum allowed bank angle in degrees under automatic guidance (e.g., 85 deg or up to 180 deg for acrobatic fighters). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|Maneuver", meta = (ClampMin = "10.0", ClampMax = "180.0", Units = "deg"))
    float MaxBankDegrees = 85.0f;

    /** Maximum automatic target elevation relative to the horizon. The visible marker is never moved by this limit. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|Maneuver", meta = (ClampMin = "10.0", ClampMax = "89.0", Units = "deg"))
    float MaxPitchDegrees = 89.0f;

    /** Outer-loop bank response time in seconds. Lower values roll more aggressively into turns. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|Maneuver", meta = (ClampMin = "0.1", ClampMax = "5.0", Units = "s"))
    float BankResponseSeconds = 1.0f;

    /** Gain mapping azimuth heading error to target bank angle in Bank-to-Turn guidance (e.g. 2.0 = 45 deg bank for 22.5 deg heading error). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|Maneuver", meta = (ClampMin = "0.5", ClampMax = "5.0"))
    float BankLeadGain = 2.0f;

    /** Outer-loop pitch response time in seconds. Lower values pull onto target faster. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|Maneuver", meta = (ClampMin = "0.1", ClampMax = "5.0", Units = "s"))
    float PitchResponseSeconds = 0.8f;

    /** Maximum automatic body rates, X/Y/Z = right roll, nose-up pitch, right yaw (deg/s).
     * Also normalizes rate feedback into pilot-command units. Tune to the aircraft/control law. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|Feedback", meta = (ClampMin = "1.0", Units = "deg/s"))
    FVector MaximumBodyRatesDegPerSec = FVector(90.0, 45.0, 20.0);

    /** Proportional gains on normalized body-rate error, X/Y/Z = roll/pitch/yaw. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|Feedback", meta = (ClampMin = "0.0"))
    FVector RateProportionalGains = FVector(1.0);

    /** Integral gains remove persistent trim/airframe biases. X/Y/Z = roll/pitch/yaw, per second. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|Feedback", meta = (ClampMin = "0.0"))
    FVector RateIntegralGains = FVector(0.3, 0.4, 0.2);

    /** Maximum normalized command reserved for integral bias compensation. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|Feedback", meta = (ClampMin = "0.0", ClampMax = "1.0"))
    float IntegralAuthorityLimit = 0.5f;

    /** Exact exponential rise smoothing for held axis input only. Zero disables it.
     * Releasing an axis stops its target immediately; mouse deltas remain direct and frame independent. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|VirtualTarget", meta = (ClampMin = "0.0", Units = "s"))
    float AssistedInputResponseSeconds = 0.06f;

    /** Precision scale in degrees for continuous attenuation of pointing error. Rate braking remains active at zero error. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|Precision", meta = (ClampMin = "0.05", ClampMax = "5.0", Units = "deg"))
    float AimDeadbandDegrees = 0.25f;

    /** Horizon heading-error scale for a continuous transition between fine rudder aiming and banked turns. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|Precision", meta = (ClampMin = "0.5", ClampMax = "10.0", Units = "deg"))
    float MicroAimAzimuthThresholdDegrees = 2.0f;

    /** Authored angular braking capability (deg/s^2). Limits target rate by sqrt(2 * deceleration * remaining angle). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|Precision", meta = (ClampMin = "10.0", ClampMax = "720.0"))
    float AngularDecelerationMaxDegPerSec2 = 120.0f;

    /** Margin below critical AoA over which automatic pitch toward the stall is reduced. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|Envelope", meta = (ClampMin = "0.5", ClampMax = "5.0", Units = "deg"))
    float CriticalAoAMarginDegrees = 2.0f;

    /** Fallback critical stall AoA in degrees when not authoritatively configured on the airframe. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|Envelope", meta = (ClampMin = "5.0", ClampMax = "35.0", Units = "deg"))
    float FallbackStallAoADegrees = 16.0f;

    /** Maximum positive G-load before pitch-up command is throttled down. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|Envelope", meta = (ClampMin = "2.0", ClampMax = "15.0"))
    float MaxPositiveG = 9.0f;

    /** Maximum negative G-load before pitch-down command is throttled down. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|Envelope", meta = (ClampMin = "1.0", ClampMax = "8.0"))
    float MaxNegativeG = 3.0f;

    /** Reference equivalent airspeed in m/s for inverse-square-root dynamic-pressure feedback scheduling. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|GainScheduling", meta = (ClampMin = "10.0", ClampMax = "300.0", Units = "m/s"))
    float ReferenceAirspeedMps = 100.0f;

    /** Minimum gain scale at ultra-high dynamic pressures to prevent actuator over-sensitivity. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|GainScheduling", meta = (ClampMin = "0.05", ClampMax = "1.0"))
    float MinGainScale = 0.2f;

    /** Gain from positive sideslip beta (velocity toward body right) to right rudder. Units: normalized input per degree. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|Coordination", meta = (ClampMin = "0.001", ClampMax = "1.0"))
    float SideslipDampingGain = 0.08f;

    /** Blend strength [0, 1] of coordinated body-yaw rate during banked turns; fine aim uses pointing feedback. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|Coordination", meta = (ClampMin = "0.001", ClampMax = "2.0"))
    float YawRateCoordinationGain = 1.0f;

    /** Magnitude of manual input (|Roll|, |Yaw|, |Pitch|) required to trigger manual override. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|Override", meta = (ClampMin = "0.01", ClampMax = "0.5"))
    float ManualOverrideThreshold = 0.05f;

    /** Duration in seconds over which assistance smoothly reacquires authority after manual input is released. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|Override", meta = (ClampMin = "0.05", ClampMax = "1.0", Units = "s"))
    float ManualOverrideBlendTimeSeconds = 0.2f;

    /** Suppress wing banking when aircraft wheels have ground contact. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|Ground")
    bool bSuppressBankOnGround = true;

    /** Proportional gain from azimuth error to ground steering input [-1, 1] on the runway. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|Ground", meta = (ClampMin = "0.1", ClampMax = "5.0"))
    float GroundSteeringGain = 1.0f;

    /** Forward distance in cm to the imagined virtual target point (default: 50,000 cm = 500 m). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|VirtualTarget", meta = (ClampMin = "500.0", ClampMax = "500000.0", Units = "cm"))
    float VirtualTargetRange = 50000.0f;

    /** Sensitivity scale applied to horizontal X assisted input. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|VirtualTarget", meta = (ClampMin = "0.01", ClampMax = "10.0"))
    float VirtualTargetSensitivityX = 1.0f;

    /** Sensitivity scale applied to vertical Y assisted input. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|VirtualTarget", meta = (ClampMin = "0.01", ClampMax = "10.0"))
    float VirtualTargetSensitivityY = 1.0f;

    /** Maximum slew rate in degrees per second for continuous deflection input (SetAssistedInput). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|VirtualTarget", meta = (ClampMin = "5.0", ClampMax = "720.0", Units = "deg/s"))
    float VirtualTargetSlewRateDegPerSec = 90.0f;

    /** Maximum allowed elevation angle relative to horizon in degrees for the virtual target (to avoid straight-up gimbal lock). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|VirtualTarget", meta = (ClampMin = "10.0", ClampMax = "88.0", Units = "deg"))
    float VirtualTargetMaxPitchAngle = 85.0f;

    /** When true, inverts vertical Y input so positive pulls down instead of up. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|VirtualTarget")
    bool bInvertAssistedPitch = false;

    /** When true, renders a 3D debug sphere at the virtual target location and a line from the aircraft nose in PIE/Editor. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assistance|VirtualTarget")
    bool bDrawDebugVirtualTarget = false;
};

/**
 * Real-time diagnostic telemetry published by the assistance helper.
 */
USTRUCT(BlueprintType)
struct AIRCRAFTFLIGHTRUNTIME_API FAircraftAssistanceTelemetry
{
    GENERATED_BODY()

    /** 3D world location of the imagined virtual target point. Ideal for HUD reticle / crosshair rendering. */
    UPROPERTY(BlueprintReadOnly, Category = "Assistance Telemetry")
    FVector VirtualTargetLocationWorld = FVector::ZeroVector;

    /** Unit direction vector in world space from aircraft to the virtual target. */
    UPROPERTY(BlueprintReadOnly, Category = "Assistance Telemetry")
    FVector VirtualTargetDirectionWorld = FVector::ForwardVector;

    /** Current persistent world heading of the virtual target point in degrees. */
    UPROPERTY(BlueprintReadOnly, Category = "Assistance Telemetry")
    float WorldAimYaw = 0.0f;

    /** Current persistent world pitch of the virtual target point in degrees. */
    UPROPERTY(BlueprintReadOnly, Category = "Assistance Telemetry")
    float WorldAimPitch = 0.0f;

    /** Current processed assisted horizontal input [-1, 1]. */
    UPROPERTY(BlueprintReadOnly, Category = "Assistance Telemetry")
    float AssistedInputX = 0.0f;

    /** Current processed assisted vertical input [-1, 1]. */
    UPROPERTY(BlueprintReadOnly, Category = "Assistance Telemetry")
    float AssistedInputY = 0.0f;

    /** Measured body rates (deg/s), X/Y/Z = right roll, nose-up pitch, right yaw. */
    UPROPERTY(BlueprintReadOnly, Category = "Assistance Telemetry")
    FVector MeasuredBodyRatesDegPerSec = FVector::ZeroVector;

    /** Desired body rates after guidance/stopping shaping (deg/s), X/Y/Z = roll/pitch/yaw. */
    UPROPERTY(BlueprintReadOnly, Category = "Assistance Telemetry")
    FVector DesiredBodyRatesDegPerSec = FVector::ZeroVector;

    /** True only when this local controller is publishing controls this tick. */
    UPROPERTY(BlueprintReadOnly, Category = "Assistance Telemetry")
    bool bDrivingControls = false;

    /** Target bank angle in degrees computed by Bank-to-Turn guidance. */
    UPROPERTY(BlueprintReadOnly, Category = "Assistance Telemetry")
    float TargetRollDegrees = 0.0f;

    /** Current body elevation error to the aim target in degrees. */
    UPROPERTY(BlueprintReadOnly, Category = "Assistance Telemetry")
    float ElevationErrorDegrees = 0.0f;

    /** Current body azimuth error to the aim target in degrees. */
    UPROPERTY(BlueprintReadOnly, Category = "Assistance Telemetry")
    float AzimuthErrorDegrees = 0.0f;

    /** Total off-boresight angle to the target vector in degrees. */
    UPROPERTY(BlueprintReadOnly, Category = "Assistance Telemetry")
    float OffBoresightAngleDegrees = 0.0f;

    /** True if pilot is currently providing manual roll override (e.g. A/D keys). */
    UPROPERTY(BlueprintReadOnly, Category = "Assistance Telemetry")
    bool bRollOverridden = false;

    /** True if pilot is currently providing manual pitch override (e.g. W/S keys). */
    UPROPERTY(BlueprintReadOnly, Category = "Assistance Telemetry")
    bool bPitchOverridden = false;

    /** True if pilot is currently providing manual yaw override (e.g. Q/E keys). */
    UPROPERTY(BlueprintReadOnly, Category = "Assistance Telemetry")
    bool bYawOverridden = false;

    /** Commanded pitch input [-1, 1] dispatched to UAircraftComponent. */
    UPROPERTY(BlueprintReadOnly, Category = "Assistance Telemetry")
    float CommandedPitch = 0.0f;

    /** Commanded roll input [-1, 1] dispatched to UAircraftComponent. */
    UPROPERTY(BlueprintReadOnly, Category = "Assistance Telemetry")
    float CommandedRoll = 0.0f;

    /** Commanded yaw input [-1, 1] dispatched to UAircraftComponent. */
    UPROPERTY(BlueprintReadOnly, Category = "Assistance Telemetry")
    float CommandedYaw = 0.0f;

    /** Commanded ground steering input [-1, 1] dispatched to UAircraftComponent. */
    UPROPERTY(BlueprintReadOnly, Category = "Assistance Telemetry")
    float CommandedSteering = 0.0f;

    /** Fraction [0, 1] of pitch-up authority allowed by the AoA limiter (1 = full authority, 0 = hard clamped). */
    UPROPERTY(BlueprintReadOnly, Category = "Assistance Telemetry")
    float AoALimitFactor = 1.0f;

    /** Fraction [0, 1] of pitch-up authority allowed by the G limiter. */
    UPROPERTY(BlueprintReadOnly, Category = "Assistance Telemetry")
    float GLimitFactor = 1.0f;

    /** Dynamic pressure gain scaling multiplier applied to control demands. */
    UPROPERTY(BlueprintReadOnly, Category = "Assistance Telemetry")
    float DynamicPressureGainScale = 1.0f;

    /** True if assistance is currently in ground steering mode. */
    UPROPERTY(BlueprintReadOnly, Category = "Assistance Telemetry")
    bool bGroundModeActive = false;
};
