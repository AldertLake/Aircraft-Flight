// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "CoreMinimal.h"
#include "Curves/CurveFloat.h"
#include "AircraftDamageTypes.generated.h"

UENUM(BlueprintType)
enum class EAircraftDamageTargetType : uint8
{
    AeroStation, ControlSurface, Engine, FuelTank, LandingGear
};

UENUM(BlueprintType)
enum class EAircraftSurfaceDamageMode : uint8 { DegradeAuthority, JamAtThreshold };

UENUM(BlueprintType)
enum class EAircraftEngineDamageMode : uint8 { DegradeThrust, Flameout, Seize };

/** Rejections are explicit; accepted reports are still acknowledged only after all physical consumers commit. */
UENUM(BlueprintType)
enum class EAircraftDamageReportResult : uint8
{
    Accepted, NoChange, Disabled, InvalidAmount, InvalidBone, Unmapped, NotAuthority,
    NotReady, InvalidConfiguration, UnsupportedUntilPhysicalStages
};

/** One physical target; bone aliases reference this record rather than duplicating mass. */
USTRUCT(BlueprintType)
struct FAircraftDamageTargetConfig
{
    GENERATED_BODY()
    /** Speed/VNE -> incremental damage severity per second; empty disables overspeed damage. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Damage", meta=(DisplayName="Overspeed Damage Rate Curve")) FRuntimeFloatCurve OverspeedDamageRateCurve;


    /** Selects the aerodynamic station, control surface, engine, tank or gear domain for this damage record. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Damage", meta=(DisplayName="Target Type"))
    EAircraftDamageTargetType TargetType = EAircraftDamageTargetType::AeroStation;
    /** StationId or SurfaceId; Engine, FuelTank and LandingGear use installation array indices. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Damage", meta=(ClampMin="0", DisplayName="Target Id"))
    int32 TargetId = 0;
    /** Optional index into Damage.Targets. Parent severance removes this target too. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Damage", meta=(ClampMin="-1", DisplayName="Parent Target Index"))
    int32 ParentTargetIndex = INDEX_NONE;

    /** Own structural mass ALREADY INCLUDED in dry mass, excluding children and fuel. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Structural Loss", meta=(ClampMin="0", Units="kg", DisplayName="Structural Mass (kg)", EditCondition="!bExplicitlyMassless", EditConditionHides))
    float StructuralMassKg = 0.f;
    /** Explicit opt-in for a target that owns physical effects but no detachable dry mass. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Structural Loss", meta=(DisplayName="Explicitly Massless"))
    bool bExplicitlyMassless = false;
    /** UE body datum coordinates, metres. Never initial-COM relative. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Structural Loss", meta=(DisplayName="Structural Centroid Datum M", EditCondition="!bExplicitlyMassless", EditConditionHides))
    FVector StructuralCentroidDatumM = FVector::ZeroVector;
    /** Centroidal tensor in UE datum axes, kg m^2; zero tensor explicitly means point mass. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Structural Loss", meta=(DisplayName="Structural Inertia Diagonal (kg m2)", EditCondition="!bExplicitlyMassless", EditConditionHides))
    FVector StructuralInertiaDiagonalKgM2 = FVector::ZeroVector;
    /** Actual matrix Ixy, Ixz, Iyz, not unsigned engineering products. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Structural Loss", meta=(DisplayName="Structural Inertia Off Diagonal (kg m2)", EditCondition="!bExplicitlyMassless", EditConditionHides))
    FVector StructuralInertiaOffDiagonalKgM2 = FVector::ZeroVector;

    /** Remaining attached panel AC at complete area loss; UE datum metres. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aero Damage", meta=(EditCondition="TargetType == EAircraftDamageTargetType::AeroStation", EditConditionHides, DisplayName="Inboard Aerodynamic Center Datum M"))
    FVector InboardAerodynamicCenterDatumM = FVector::ZeroVector;
    /** Increment on ORIGINAL station area, not the vanishing surviving area. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aero Damage", meta=(ClampMin="0", EditCondition="TargetType == EAircraftDamageTargetType::AeroStation", EditConditionHides, DisplayName="Ragged Drag Delta CD0"))
    float RaggedDragDeltaCD0 = 0.f;
    /** Residual exposed-root Cd*area [m^2], applies after severance only. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aero Damage", meta=(ClampMin="0", EditCondition="TargetType == EAircraftDamageTargetType::AeroStation", EditConditionHides, DisplayName="Severed Root Drag Area (m2)"))
    float SeveredRootDragAreaM2 = 0.f;

    /** Chooses gradual surface-authority loss or a jam at the configured threshold. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Surface Damage", meta=(EditCondition="TargetType == EAircraftDamageTargetType::ControlSurface", EditConditionHides, DisplayName="Surface Mode"))
    EAircraftSurfaceDamageMode SurfaceMode = EAircraftSurfaceDamageMode::DegradeAuthority;
    /** Chooses gradual engine thrust loss, flameout or seizure at the configured threshold. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine Damage", meta=(EditCondition="TargetType == EAircraftDamageTargetType::Engine", EditConditionHides, DisplayName="Engine Mode"))
    EAircraftEngineDamageMode EngineMode = EAircraftEngineDamageMode::DegradeThrust;
    /** Deterministic jam/flameout/seizure threshold; no random avionics state machine. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Damage", meta=(ClampMin="0.001", ClampMax="1", DisplayName="Failure Threshold", EditCondition="(TargetType == EAircraftDamageTargetType::ControlSurface && SurfaceMode == EAircraftSurfaceDamageMode::JamAtThreshold) || (TargetType == EAircraftDamageTargetType::Engine && EngineMode != EAircraftEngineDamageMode::DegradeThrust)", EditConditionHides))
    float FailureThreshold = 0.5f;
    /** Fuel leak rate when tank damage severity reaches one. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Tank Damage", meta=(ClampMin="0", EditCondition="TargetType == EAircraftDamageTargetType::FuelTank", EditConditionHides, DisplayName="Leak Kg Per Second At Full Damage"))
    float LeakKgPerSecondAtFullDamage = 0.f;
};

USTRUCT(BlueprintType)
struct FAircraftBoneDamageMapping
{
    GENERATED_BODY()
    /** Skeletal-mesh bone whose reported damage maps to the selected physical target. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Damage", meta=(DisplayName="Bone Name"))
    FName BoneName = NAME_None;
    /** Selects the aerodynamic station, control surface, engine, tank or gear domain for this damage record. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Damage", meta=(DisplayName="Target Type"))
    EAircraftDamageTargetType TargetType = EAircraftDamageTargetType::AeroStation;
    /** Domain identifier resolved on GT; engines use their Engines array index (0..7). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Damage", meta=(ClampMin="0", DisplayName="Target Id"))
    int32 TargetId = 0;
    /** Hides this mapped bone after the target is authoritatively lost. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Damage", meta=(DisplayName="Hide Bone On Loss"))
    bool bHideBoneOnLoss = true;
};

USTRUCT(BlueprintType)
struct FAircraftDamageSettings
{
    GENERATED_BODY()
    /** Authoring opt-in. Physical damage activation remains gated until its consumers exist. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Damage", meta=(DisplayName="Support Surfaces Damage"))
    bool bSupportSurfacesDamage = false;
    /** Maps damaged skeletal-mesh bones to authored physical damage targets. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Damage", meta=(EditCondition="bSupportSurfacesDamage", EditConditionHides, DisplayName="Bone Mappings"))
    TArray<FAircraftBoneDamageMapping> BoneMappings;
    /** Physical damage targets that can lose force, control, mass or fuel authority. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Damage", meta=(EditCondition="bSupportSurfacesDamage", EditConditionHides, DisplayName="Targets"))
    TArray<FAircraftDamageTargetConfig> Targets;
};

/** Applied loss only, never optimistic GT requests. Bit positions are resolved domain indices. */
USTRUCT(BlueprintType)
struct FAircraftDamageOutput
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Damage") bool bValid = false;
    UPROPERTY(BlueprintReadOnly, Category="Damage") int32 SeveredAeroStationMask = 0;
    UPROPERTY(BlueprintReadOnly, Category="Damage") int32 LostControlSurfaceMask = 0;
    UPROPERTY(BlueprintReadOnly, Category="Damage") int32 DetachedEngineMask = 0;
    UPROPERTY(BlueprintReadOnly, Category="Damage") int32 LostFuelTankMask = 0;
    UPROPERTY(BlueprintReadOnly, Category="Damage") int32 LostLandingGearMask = 0;
    UPROPERTY(BlueprintReadOnly, Category="Damage") int64 SimulationEpoch = 0;
    UPROPERTY(BlueprintReadOnly, Category="Damage") int64 ConfigurationRevision = 0;
    UPROPERTY(BlueprintReadOnly, Category="Damage") int64 AcknowledgedSequence = 0;
    UPROPERTY(BlueprintReadOnly, Category="Damage") int64 LossTransitionSequence = 0;
    /** Target-index ordered authoritative severity, bounded by the 76-target snapshot limit. */
    UPROPERTY(BlueprintReadOnly, Category="Damage") TArray<float> AppliedSeverity;
    /** Bit 0 jammed, bit 1 severed. */
    UPROPERTY(BlueprintReadOnly, Category="Damage") TArray<uint8> AppliedStatus;
};
