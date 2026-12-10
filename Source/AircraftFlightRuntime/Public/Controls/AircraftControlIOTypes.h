// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "CoreMinimal.h"
#include "Common/AircraftFlightEnums.h"
#include "Controls/AircraftTrimTypes.h"
#include "AircraftControlIOTypes.generated.h"

/** Primary aerodynamic flight-control and secondary-surface pilot input. */
USTRUCT(BlueprintType)
struct FAircraftFlightInput
{
    GENERATED_BODY()

    UPROPERTY(BlueprintReadOnly, Category = "Flight Control")
    FAircraftTrimInput Trim;

    /** Pitch axis [-1, 1]. +1 = nose up. */
    UPROPERTY(BlueprintReadWrite, Category = "Flight Control")
    float Pitch = 0.f;

    /** Roll axis [-1, 1]. +1 = right wing down. */
    UPROPERTY(BlueprintReadWrite, Category = "Flight Control")
    float Roll = 0.f;

    /** Yaw axis [-1, 1]. +1 = nose right. */
    UPROPERTY(BlueprintReadWrite, Category = "Flight Control")
    float Yaw = 0.f;

    /** Flap deployment [0, 1]. 0 = retracted, 1 = fully extended. */
    UPROPERTY(BlueprintReadWrite, Category = "Surfaces Control")
    float Flaps = 0.f;

    /** Speed / air brake deployment [0, 1]. 0 = stowed, 1 = fully deployed. */
    UPROPERTY(BlueprintReadWrite, Category = "Surfaces Control")
    float AirBrake = 0.f;

#if WITH_DEV_AUTOMATION_TESTS
    // Development equation oracle only: neither reflected nor present in Shipping.
    EAircraftControlLaw RequestedControlLaw = EAircraftControlLaw::SimpleRateDemand;
    bool bControlLawRequestPresent = false;
#endif
};

enum class EAircraftSurfaceTelemetryField : uint32
{
    Desired = 1,
    Achieved = 2,
    HingeMoment = 4,
    Authority = 8,
    Status = 16
};

enum class EAircraftSurfaceStatus : uint32
{
    None = 0,
    PositionLimited = 1,
    RateLimited = 2,
    BlowbackLimited = 4,
    Damaged = 8,
    Jammed = 16,
    Lost = 32,
    ParentSuppressed = 64
};

enum class EAircraftControlStatus : uint32
{
    None = 0,
    AlphaProtection = 1,
    GLimited = 2,
    GroundMode = 4,
    AllocationFault = 8,
    LawChangeRejected = 16,
    AlphaFloor = 32,
    Autothrottle = 64,
    TAC = 128,
    ScheduleLimited = 256,
    GroundTransition = 512
};

/** Physical control-surface actuator telemetry output. */
USTRUCT(BlueprintType)
struct FAircraftSurfaceOutput
{
    GENERATED_BODY()

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    int32 SurfaceId = 0;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    int32 ValidFields = 0;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    float DesiredAngleRadians = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    float AchievedAngleRadians = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    float AerodynamicHingeMomentNm = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    float RemainingAuthority = 1.f;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    int32 StatusFlags = 0;
};

/** Consolidated flight-control system, trim, and physical surface telemetry output. */
USTRUCT(BlueprintType)
struct FAircraftControlsOutput
{
    GENERATED_BODY()

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    FAircraftTrimOutput Trim;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    bool bUsesArcadeLoads = false;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    FVector VirtualDemand = FVector::ZeroVector;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    FVector AchievedVirtualControl = FVector::ZeroVector;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    FVector TrackingIntegrator = FVector::ZeroVector;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    float MeasuredNormalLoadG = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    float MeasuredCStar = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    float DemandedCStar = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    float GroundControlBlend = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    float CommandAgeSeconds = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    int32 StatusFlags = 0;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    int32 FCSTickCount = 0;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    int32 LawTransitionCounter = 0;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    TArray<FAircraftSurfaceOutput> Surfaces;
};
