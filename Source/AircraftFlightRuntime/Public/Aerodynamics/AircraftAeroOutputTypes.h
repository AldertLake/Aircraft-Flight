// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "CoreMinimal.h"
#include "Common/AircraftFlightEnums.h"
#include "AircraftAeroOutputTypes.generated.h"

/** Aerodynamic attitude, stall warning, inertial load factors, and ground-contact flight state. */
USTRUCT(BlueprintType)
struct FAircraftAeroOutput
{
    GENERATED_BODY()

    /** Angle of attack (deg). +ve = nose above velocity vector. */
    UPROPERTY(BlueprintReadOnly, Category = "Aerodynamics", meta = (DisplayName = "Angle of Attack (deg)"))
    float AoADegrees = 0.f;

    /** Sideslip angle beta (deg). Positive means a positive rightward air-relative velocity component in body FRD. */
    UPROPERTY(BlueprintReadOnly, Category = "Aerodynamics", meta = (DisplayName = "Sideslip Angle (deg)"))
    float SideslipDegrees = 0.f;

    /** Axial g (body +Z, spine). +1g level, +9g hard pull, -1g inverted. */
    UPROPERTY(BlueprintReadOnly, Category = "G-Force", meta = (DisplayName = "Axial G"))
    float GForceAxial = 1.f;

    /** Lateral g (body +Y, right wing). Non-zero in uncoordinated turns. */
    UPROPERTY(BlueprintReadOnly, Category = "G-Force", meta = (DisplayName = "Lateral G"))
    float GForceLateral = 0.f;

    /** Longitudinal g (body +X, nose). +ve = accelerating, -ve = braking. */
    UPROPERTY(BlueprintReadOnly, Category = "G-Force", meta = (DisplayName = "Longitudinal G"))
    float GForceLongitudinal = 0.f;

    /** Vector magnitude of all three g components. */
    UPROPERTY(BlueprintReadOnly, Category = "G-Force", meta = (DisplayName = "Total G"))
    float GForceTotal = 1.f;

    /** Stall status requires meaningful flow (section dynamic pressure >= 1 Pa); it never gates aerodynamic forces. */
    UPROPERTY(BlueprintReadOnly, Category = "Stall", meta = (DisplayName = "Is Stalled"))
    bool bIsStalled = false;

    /** Flow-qualified [0, 1] warning intensity: smoothed in lumped mode, maximum qualifying station separation in station mode. */
    UPROPERTY(BlueprintReadOnly, Category = "Stall", meta = (DisplayName = "Stall Intensity"))
    float StallIntensity = 0.f;

    /** True from JetFlight wheel contact, or supporting chassis/custom contact when its gear is disabled. */
    UPROPERTY(BlueprintReadOnly, Category = "State", meta = (DisplayName = "Has Ground Contact"))
    bool bHasGroundContact = false;

    /** Aircraft body yaw rate in degrees per second. */
    UPROPERTY(BlueprintReadOnly, Category = "Ground Control", meta = (DisplayName = "Body Yaw Rate (deg/s)"))
    float BodyYawRateDegPerSec = 0.f;

    /** Current multiplier on the flight controller's yaw-rate damping term. */
    UPROPERTY(BlueprintReadOnly, Category = "Ground Control", meta = (DisplayName = "Ground Yaw Damper Scale"))
    float GroundYawDamperScale = 1.f;
};

/** Flight safety status combining numerical fault latching with VNE overspeed and buffet telemetry. */
USTRUCT(BlueprintType)
struct FAircraftSafetyOutput
{
    GENERATED_BODY()

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Safety")
    EAircraftNumericalFault NumericalFault = EAircraftNumericalFault::None;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Safety")
    EAircraftVNEAirspeedBasis AirspeedBasis = EAircraftVNEAirspeedBasis::TAS;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Safety")
    float SelectedAirspeedMps = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Safety")
    float LimitRatio = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Safety")
    float BuffetAmplitude = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Safety")
    bool bOverspeed = false;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Safety")
    bool bDamageThresholdExceeded = false;
};

/** Auxiliary aerodynamic device (spoiler / speedbrake / slat) telemetry output. */
USTRUCT(BlueprintType)
struct FAircraftAeroDeviceOutput
{
    GENERATED_BODY()

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    int32 DeviceId = 0;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    float CommandFraction = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    float AchievedFraction = 0.f;
};

/** Opt-in local diagnostic sample per aerodynamic station; never part of cockpit network serialization. */
USTRUCT(BlueprintType)
struct FAircraftStationOutput
{
    GENERATED_BODY()

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Diagnostics")
    int32 StationId = 0;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Diagnostics")
    float Damage = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Diagnostics")
    float EffectiveAreaM2 = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Diagnostics")
    float AlphaDegrees = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Diagnostics")
    float BetaDegrees = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Diagnostics")
    float CL = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Diagnostics")
    float CD = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Diagnostics")
    float Separation = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Diagnostics")
    float DynamicPressurePa = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Diagnostics")
    FVector ForceBodyN = FVector::ZeroVector;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Diagnostics")
    FVector MomentBodyNm = FVector::ZeroVector;
};
