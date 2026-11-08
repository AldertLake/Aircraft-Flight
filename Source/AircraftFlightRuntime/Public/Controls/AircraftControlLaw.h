// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "CoreMinimal.h"
#include "Engine/DataAsset.h"
#include "Controls/AircraftControlLawEvaluator.h"
#include "Controls/AircraftControlLawAllocation.h"
#include "AircraftControlLaw.generated.h"

/** GT-only binding information; installed order is the PT surface array order. */
struct FAircraftControlLawBakeContext
{
    uint8 SurfaceCount = 0, EngineCount = 0;
    /** Borrowed immutable GT hardware snapshot; no authoring UObject is exposed here. */
    const FAircraftControlAllocationConfig* Allocation = nullptr;
    float WingAreaM2=0, WingspanM=0, PositiveStructuralG=0, NegativeStructuralG=0;
    int32 SurfaceIds[AircraftControlLawLimits::MaxSurfaces]{};
    /** GT candidate aircraft pool. The bank baker stages a private copy and commits it
     * only after every entry validates. Null is valid for providers without tables. */
    FAircraftCurveTablePoolPhysics* Tables = nullptr;
    AIRCRAFTFLIGHTRUNTIME_API bool BakeCurve(const FRuntimeFloatCurve& Curve, FAircraftCurveHandle& Handle,
        FText& Error, EAircraftTableUnits InputUnits = EAircraftTableUnits::Dimensionless,
        EAircraftTableUnits OutputUnits = EAircraftTableUnits::Dimensionless, float Tolerance = .001f) const;
    AIRCRAFTFLIGHTRUNTIME_API bool BakeTable(const FAircraftRegularTable& Table,
        FAircraftTableHandle& Handle, FText& Error) const;
    int32 FindSurface(int32 SurfaceId) const
    {
        for (uint8 I = 0; I < SurfaceCount; ++I) if (SurfaceIds[I] == SurfaceId) return I;
        return INDEX_NONE;
    }
};

USTRUCT(BlueprintType)
struct AIRCRAFTFLIGHTRUNTIME_API FAircraftControlLawScalarChannel
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law") FName Name;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law") FString Units;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law") double DefaultValue = 0;
};

USTRUCT(BlueprintType)
struct AIRCRAFTFLIGHTRUNTIME_API FAircraftControlLawSwitchChannel
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law") FName Name;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law") bool bDefaultValue = false;
};

USTRUCT(BlueprintType)
struct AIRCRAFTFLIGHTRUNTIME_API FAircraftControlLawDiagnosticChannel
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law") FName Name;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law") FString Units;
};

/** Reflected authoring only. Native evaluator methods never execute on this UObject.
 * Subclass in a game/runtime module, expose parameters, and implement the two native GT methods.
 * The evaluator binding must remain valid until every aircraft using it has retired. */
UCLASS(Abstract, BlueprintType, NotBlueprintable, EditInlineNew, DefaultToInstanced)
class AIRCRAFTFLIGHTRUNTIME_API UAircraftControlLaw : public UObject
{
    GENERATED_BODY()
public:
    /** Zero: every solver substep. A positive period holds commands between evaluations. */
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law", meta=(ClampMin="0", Units="s"))
    double PeriodSeconds = 0;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Channels")
    TArray<FAircraftControlLawScalarChannel> ScalarChannels;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Channels")
    TArray<FAircraftControlLawSwitchChannel> SwitchChannels;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Channels")
    TArray<FAircraftControlLawDiagnosticChannel> DiagnosticChannels;

    /** Native observation cadence; built-ins observe every substep while retaining
     * their authored command period internally. External laws normally use PeriodSeconds. */
    virtual double GetExecutionPeriod_GameThread() const { return PeriodSeconds; }

    /** Called only while baking on GT. No Blueprint dispatch is provided. */
    virtual FAircraftControlLawBinding GetEvaluatorBinding_GameThread() const
        PURE_VIRTUAL(UAircraftControlLaw::GetEvaluatorBinding_GameThread, return {};);
    /** Write only the descriptor's ConfigurationBytes. The destination starts zeroed.
     * Bake deterministic bytes including padding/unused capacity: value-initialize the
     * native config (T()) before populating fields; never copy indeterminate storage.
     * Permissions declare command mode and allowable engine/device ownership, not channel counts.
     * All authoring curves/UObjects must be resolved to native values here. */
    virtual bool BakeParameters_GameThread(const FAircraftControlLawBakeContext& Context,
        FAircraftControlLawPayload& Payload, FAircraftControlLawPermissions& Permissions, FText& Error) const
        PURE_VIRTUAL(UAircraftControlLaw::BakeParameters_GameThread, return false;);
};

UCLASS(BlueprintType, meta=(DisplayName="Aircraft Control Law Profile"))
class AIRCRAFTFLIGHTRUNTIME_API UAircraftControlLawProfile : public UPrimaryDataAsset
{
    GENERATED_BODY()
public:
    UPROPERTY(EditAnywhere, Instanced, BlueprintReadOnly, Category="Control Law")
    TObjectPtr<UAircraftControlLaw> Law;
};

USTRUCT(BlueprintType)
struct AIRCRAFTFLIGHTRUNTIME_API FAircraftControlLawEntry
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law") FName Name;
    /** Select a local control law OR a reusable profile, never both. Clear the selection to change source. */
    UPROPERTY(EditAnywhere, Instanced, BlueprintReadOnly, Category="Control Law", meta=(EditCondition="Profile == nullptr", EditConditionHides))
    TObjectPtr<UAircraftControlLaw> ControlLaw;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law", meta=(EditCondition="ControlLaw == nullptr", EditConditionHides))
    TObjectPtr<UAircraftControlLawProfile> Profile;
    const UAircraftControlLaw* Resolve() const { return ControlLaw ? ControlLaw.Get() : (Profile ? Profile->Law.Get() : nullptr); }
};

/** GT presentation and name lookup only; never placed in an async packet. */
struct FAircraftControlLawEntryMetadata
{
    FName Name;
    TArray<FAircraftControlLawScalarChannel> Scalars;
    TArray<FAircraftControlLawSwitchChannel> Switches;
    TArray<FAircraftControlLawDiagnosticChannel> Diagnostics;
};

/** Transactional bake: none of the output arguments change on failure. */
AIRCRAFTFLIGHTRUNTIME_API bool BakeAircraftControlLawBank_GameThread(
    const TArray<FAircraftControlLawEntry>& Entries, FName DefaultEntry, FName FallbackEntry,
    const FAircraftControlLawBakeContext& Context, uint64 Revision,
    FAircraftControlLawBankSnapshot& OutBank, FAircraftControlLawBindings& OutBindings,
    TArray<FAircraftControlLawEntryMetadata>& OutMetadata, TArray<FText>& Errors);
