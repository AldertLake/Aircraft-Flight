// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "CoreMinimal.h"
#include "Controls/AircraftControlLawTypes.h"
#include "AircraftControlLawStatus.generated.h"

/** Slow/on-change control-law identity, revision, and fault metadata. */
USTRUCT(BlueprintType)
struct AIRCRAFTFLIGHTRUNTIME_API FAircraftControlLawIdentity
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") bool bPrepared=false;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") FName DefaultEntry;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") FName RequestedEntry;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") FName ActiveEntry;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") FName FallbackEntry;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") FName FailedEntry;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") FGuid ProviderId;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") FGuid FailedProviderId;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") int64 Revision=0;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") int64 FailedRevision=0;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") EAircraftControlLawActivation LastActivation=EAircraftControlLawActivation::Initial;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") EAircraftControlLawFault Fault=EAircraftControlLawFault::None;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") EAircraftControlLawFault LastRejection=EAircraftControlLawFault::None;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") EAircraftControlLawCommandMode CommandMode=EAircraftControlLawCommandMode::VirtualAxes;
};

/** Named GT/network presentation. Native evaluator state and dispatch are never exposed. */
USTRUCT(BlueprintType)
struct AIRCRAFTFLIGHTRUNTIME_API FAircraftControlLawDiagnosticValue
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") FName Name;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") FName Units;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") bool bValid=false;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") double Value=0;
};
USTRUCT(BlueprintType)
struct AIRCRAFTFLIGHTRUNTIME_API FAircraftControlLawSurfaceTelemetry
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") int32 SurfaceId=0;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") double RequestedRadians=0;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") double AchievedRadians=0;
};
USTRUCT(BlueprintType)
struct AIRCRAFTFLIGHTRUNTIME_API FAircraftControlLawEngineTelemetry
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") bool bOwnThrottle=false;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") bool bOwnVector=false;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") double RequestedThrottle=0;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") double AppliedThrottle=0;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") double RequestedVectorPitch=0;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") double RequestedVectorYaw=0;
};
/** Accepted PT publication, including fault-only packets. Names and units resolve on GT.
 * Surfaces are actual physical targets after allocation, never fictitious pilot axes. */
USTRUCT(BlueprintType)
struct AIRCRAFTFLIGHTRUNTIME_API FAircraftControlLawStatus
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") FAircraftControlLawIdentity Identity;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") bool bHasValidCommand=false;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") bool bOverrideRequested=false;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") bool bFaultLatched=false;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") bool bScheduleLimited=false;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") int64 RequestSequence=0;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") int64 TransitionSequence=0;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") int64 EvaluationCount=0;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") double CommandAgeSeconds=0;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") int32 ProviderStatus=0;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") FVector VirtualDemand=FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") bool bOwnFlaps=false;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") bool bOwnAirbrake=false;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") double RequestedFlaps=0;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") double AchievedFlaps=0;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") double RequestedAirbrake=0;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") double AchievedAirbrake=0;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") TArray<FAircraftControlLawSurfaceTelemetry> Surfaces;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") TArray<FAircraftControlLawEngineTelemetry> Engines;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft|Control Law") TArray<FAircraftControlLawDiagnosticValue> Diagnostics;
    bool NetSerialize(FArchive& Ar,UPackageMap* Map,bool& bOutSuccess);
};
template<> struct TStructOpsTypeTraits<FAircraftControlLawStatus> : TStructOpsTypeTraitsBase2<FAircraftControlLawStatus>
{enum {WithNetSerializer=true};};
