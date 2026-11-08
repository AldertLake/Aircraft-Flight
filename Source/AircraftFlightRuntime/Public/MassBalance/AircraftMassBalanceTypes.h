// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "CoreMinimal.h"
#include "Common/AircraftTableTypes.h"
#include "Common/AircraftFlightEnums.h"
#include "AircraftMassBalanceTypes.generated.h"

USTRUCT(BlueprintType)
struct FAircraftFuelTransferConfig
{
    GENERATED_BODY()
    /** Tank array index from which this transfer draws fuel. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Source Tank Index"))
    int32 SourceTankIndex=0;
    /** Tank array index receiving fuel from this transfer. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Destination Tank Index"))
    int32 DestinationTankIndex=1;
    /** Maximum flow through this transfer edge, in kilograms per second. Zero disables the edge. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Max Flow (kg/s)"))
    float MaxFlowKgPerSecond=0.f;
    /** Starts this fuel-transfer route open at physics initialization. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Initially Enabled"))
    bool bInitiallyEnabled=false;
};

USTRUCT(BlueprintType)
struct FAircraftPayloadConfig
{
    GENERATED_BODY()
    /** Stable identifier for this payload mass entry. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Payload Id"))
    int32 PayloadId=0;
    /** Prevents adding this payload mass again when it is already included in Dry Mass. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Included In Dry Mass"))
    bool bIncludedInDryMass=false;
    /** Payload mass added to aircraft mass properties unless included in dry mass. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Mass (kg)", EditCondition="!bIncludedInDryMass", EditConditionHides))
    float MassKg=0.f;
    /** Position of this station or payload relative to the aircraft body datum, in metres. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Position Datum M", EditCondition="!bIncludedInDryMass", EditConditionHides))
    FVector PositionDatumM=FVector::ZeroVector;
    /** Payload centroidal principal inertia contribution, in kilogram square metres. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Inertia (kg m2)", EditCondition="!bIncludedInDryMass", EditConditionHides))
    FVector InertiaKgM2=FVector::ZeroVector;
};

USTRUCT(BlueprintType)
struct FAircraftFuelTankConfig
{
    GENERATED_BODY()
    /** Human-readable editor and avionics label; never copied to physics state. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Tank Name"))
    FName TankName = TEXT("Fuel Tank");
    /** Whether this tank slot is attached at initialization. Detached slots have no fuel. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Attached"))
    bool bAttached = true;
    /** Maximum fuel mass this tank can hold. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Capacity (kg)"))
    float CapacityKg = 0.f;
    /** Fuel mass present in this tank when physics state is created. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Initial Fuel (kg)"))
    float InitialFuelKg = 0.f;
    /** Fuel remaining below which engines cannot draw from this tank. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Unusable Fuel (kg)"))
    float UnusableFuelKg = 0.f;
    /** Centroid of a full tank's fuel relative to body datum, in metres. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Centroid M"))
    FVector CentroidM = FVector::ZeroVector;
    /** Centroid used as tank fuel approaches empty, in body-datum metres. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Empty Centroid M"))
    FVector EmptyCentroidM = FVector::ZeroVector;
    /** Full-tank fuel inertia about its centroid, in kilogram square metres. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Local Inertia (kg m2)"))
    FVector LocalInertiaKgM2 = FVector::ZeroVector;
    /** Near-empty fuel inertia about its centroid, in kilogram square metres. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Empty Local Inertia (kg m2)"))
    FVector EmptyLocalInertiaKgM2 = FVector::ZeroVector;
    /** Optional bilinear centroid schedule: X is fill 0..1, Y is XYZ component 0/1/2, output metres. Empty uses full/empty interpolation. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Centroid Versus Fill")) FAircraftRegularTable CentroidVersusFill;
    /** Optional bilinear centroidal inertia schedule: X is fill 0..1, Y is XYZ component 0/1/2, output kg m2. Empty uses full/empty interpolation. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Inertia Versus Fill")) FAircraftRegularTable InertiaVersusFill;
    /** Larger values are drawn first across eligible tanks; equal priorities draw proportionally. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Priority"))
    int32 Priority = 0;
    /** Maximum shared tank outlet flow for engine feed, transfers and dump, and transfer inlet flow. Zero means no tank-specific limit. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Max Flow (kg/s)"))
    float MaxFlowKgPerSecond = 0.f;
    /** Emergency dump outlet rate. Zero disables dumping. Dumping retains unusable fuel. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Dump Rate (kg/s)", ClampMin="0.0"))
    float DumpRateKgPerSecond = 0.f;
};

USTRUCT(BlueprintType)
struct FAircraftMassBalanceSettings
{
    GENERATED_BODY()
    /** Additional payload masses and locations; items already in dry mass are not added twice. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Payloads"))
    TArray<FAircraftPayloadConfig> Payloads;
    /** Optional tank-to-tank transfer routes and maximum flow rates. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Transfers"))
    TArray<FAircraftFuelTransferConfig> Transfers;

    /** Dry-aircraft roll-axis principal inertia, in kilogram square metres. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Moment Of Inertia Roll"))
    float MomentOfInertia_Roll = 12700.f;
    /** Dry-aircraft pitch-axis principal inertia, in kilogram square metres. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Moment Of Inertia Pitch"))
    float MomentOfInertia_Pitch = 75700.f;
    /** Dry-aircraft yaw-axis principal inertia, in kilogram square metres. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Moment Of Inertia Yaw"))
    float MomentOfInertia_Yaw = 85500.f;
    /** Aircraft mass without fuel or separately added payload, in kilograms. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Dry Mass (kg)"))
    float DryMassKg = 1500.f;
    /** Centre of mass of the dry aircraft, in body-datum metres. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Dry COM Datum M"))
    FVector DryCOMDatumM = FVector::ZeroVector;
    /** Dry-aircraft cross-inertia terms Ixy, Ixz and Iyz in body axes. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Inertia Off Diagonal (kg m2)"))
    FVector InertiaOffDiagonalKgM2 = FVector::ZeroVector;
    /** Selects fixed mass, changing mass with fixed distribution, or fully dynamic mass/COM/inertia updates. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Mode", DisplayPriority="0"))
    EAircraftMassMode Mode = EAircraftMassMode::Fixed;
    /** Maximum interval between ordinary fuel-burn mass installations. Discrete loss is immediate. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(ClampMin="0.001", Units="s", DisplayName="Maximum Update Interval (s)", EditCondition="Mode != EAircraftMassMode::Fixed", EditConditionHides))
    float MaximumUpdateIntervalSeconds = 0.05f;
    /** Minimum relative mass change that triggers a new Chaos mass installation. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(ClampMin="0", DisplayName="Relative Mass Update Threshold", EditCondition="Mode != EAircraftMassMode::Fixed", EditConditionHides))
    float RelativeMassUpdateThreshold = 0.0005f;
    /** Minimum centre-of-mass movement that triggers a new Chaos mass installation. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(ClampMin="0", Units="m", DisplayName="COM Update Threshold M", EditCondition="Mode == EAircraftMassMode::Dynamic", EditConditionHides))
    float COMUpdateThresholdM = 0.001f;
    /** Minimum relative inertia-tensor change that triggers a new Chaos mass installation. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(ClampMin="0", DisplayName="Relative Tensor Update Threshold", EditCondition="Mode != EAircraftMassMode::Fixed", EditConditionHides))
    float RelativeTensorUpdateThreshold = 0.0005f;
    /** Fuel tanks define finite inventory and fuel mass distribution, even when engine fuel is configured infinite. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Tanks", TitleProperty="TankName"))
    TArray<FAircraftFuelTankConfig> Tanks;
};

