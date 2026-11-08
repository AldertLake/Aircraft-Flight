// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "Controls/AircraftControlLawTypes.h"
#include "Controls/AircraftControlTypes.h"

struct FAircraftActuatorPhysics
{
    float TrimTabInfluence=0.f;
    int32 SurfaceId = 0;
    int32 StationIndex = 0;
    float MinRadians = -0.5f;
    float MaxRadians = 0.5f;
    float LagSeconds = 0.1f;
    float RateUpRadiansPerSecond = 1.f;
    float RateDownRadiansPerSecond = 1.f;
    float HingeCh0 = 0.f;
    float HingeChAlpha = 0.f;
    float HingeChDelta = 0.f;
    float HingeAreaM2 = 1.f;
    float HingeChordM = 1.f;
    float TorqueLimitNm = 18000.f;
    float StationIncidenceScale = 1.f;
    float ProfileDragCoefficientPerRadianSquared=0.1f;
    float PassiveReturnRateRadiansPerSecond = 0.5f;
    float PoweredTorqueFraction = 1.f;
    FVector Allocation = FVector::ZeroVector;
};
// The neutral used by a held physical command, shared by allocation and feedback.
struct FAircraftResolvedControlTrim
{
    FVector FixedRadians=FVector::ZeroVector;
    float AutoPitchRadians=0.f;
};


/** Installed physical layout. Loss masks never renormalize the surviving mixer. */
struct FAircraftControlAllocationConfig
{
    float AllocationDamping = 0.02f;
    EAircraftControlAllocationMode AllocationMode = EAircraftControlAllocationMode::AuthoredMixer;
    uint8 ActuatorsCount = 0;
    FAircraftActuatorPhysics Actuators[AircraftControlLawLimits::MaxSurfaces];
};

enum class EAircraftAllocationTermination : uint8 { InvalidInput, AuthoredMixer, Converged, NumericalFailure, PassCeiling };
struct FAircraftAllocationDiagnostics
{
    int32 Passes=0;
    bool bOptimal=false, bCeilingExhausted=false;
    EAircraftAllocationTermination Termination=EAircraftAllocationTermination::InvalidInput;
};

struct FAircraftControlLawSurfaceAngles
{
    float Radians[AircraftControlLawLimits::MaxSurfaces]{};
};

/** Pure native functions; no allocation or engine-object access. False is an explicit
 * invalid/numerical result, never permission to apply partially computed targets. */
AIRCRAFTFLIGHTRUNTIME_API bool ValidateAircraftControlAllocation(const FAircraftControlAllocationConfig& Config);
AIRCRAFTFLIGHTRUNTIME_API bool AllocateAircraftControl(const FAircraftControlAllocationConfig& Config,
    const FVector& VirtualDemand, const FAircraftResolvedControlTrim& Trim,
    const FAircraftControlLawSurfaceAngles& Current, FAircraftControlLawSurfaceAngles& Desired,
    FVector& TrackingReference, FAircraftAllocationDiagnostics& Diagnostics);
AIRCRAFTFLIGHTRUNTIME_API bool ReconstructAircraftControl(const FAircraftControlAllocationConfig& Config,
    const FAircraftControlLawSurfaceAngles& Angles, const FAircraftResolvedControlTrim& Trim,
    uint32 UnavailableMask, FVector& DeliveredControl);
/** Inverts DLS attenuation once; use this for handoff, not ordinary delivered-control feedback.
 * Mark lost/parent-suppressed surfaces unavailable, but retain attached jammed surface angles. */
AIRCRAFTFLIGHTRUNTIME_API bool ReconstructAircraftControlHandoff(const FAircraftControlAllocationConfig& Config,
    const FAircraftControlLawSurfaceAngles& Angles, const FAircraftResolvedControlTrim& Trim,
    uint32 UnavailableMask, FVector& HandoffDemand);
