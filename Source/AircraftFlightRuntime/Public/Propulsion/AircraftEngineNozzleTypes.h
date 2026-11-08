// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "CoreMinimal.h"
#include "Common/AircraftTableTypes.h"
#include "Curves/CurveFloat.h"
#include "AircraftEngineNozzleTypes.generated.h"

UENUM(BlueprintType)
enum class EAircraftNozzleGeometry : uint8 { Fixed, Coupled, Independent };
UENUM(BlueprintType)
enum class EAircraftNozzleSupply : uint8 { AlwaysAvailable, ShaftDrivenHydraulic };
UENUM(BlueprintType)
enum class EAircraftEngineShaftReference : uint8 { Core, N1, N2, N3 };
UENUM(BlueprintType)
enum class EAircraftAugmentationMode : uint8 { Continuous, Staged };
/** Lookup axes are selected explicitly; only calibration lookups may consume actual travel or errors. */
UENUM(BlueprintType)
enum class EAircraftNozzleInput : uint8
{
    ReferenceSpeed, CorrectedReferenceSpeed, DryPower, Augmentation, Mach, Altitude,
    GroundContact, ThroatPosition, ExitPosition, ThroatError, ExitError
};

/** A regular one/two/three-dimensional calibration, baked on GT. */
USTRUCT(BlueprintType)
struct FAircraftNozzleMap
{
    GENERATED_BODY()
    /** Coordinate source; speed, power and travel are fractions, altitude is metres. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="X Input"))
    EAircraftNozzleInput XInput = EAircraftNozzleInput::ReferenceSpeed;
    /** Coordinate source; speed, power and travel are fractions, altitude is metres. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Y Input"))
    EAircraftNozzleInput YInput = EAircraftNozzleInput::Mach;
    /** Coordinate source; speed, power and travel are fractions, altitude is metres. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Z Input"))
    EAircraftNozzleInput ZInput = EAircraftNozzleInput::Augmentation;
    /** Optional lookup; dimensionless output except indication, which is percent. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Calibration Table")) FAircraftRegularTable Table;
};

/** Travel schedule with an explicit fallback when its optional table is absent. */
USTRUCT(BlueprintType)
struct FAircraftNozzleLookup : public FAircraftNozzleMap
{
    GENERATED_BODY()
    /** Scheduled travel when no table is provided. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Constant", ClampMin="0", ClampMax="1"))
    float Constant = 0.f;
};

/** Schedules express commanded travel, not area or cockpit gauge position. */
USTRUCT(BlueprintType)
struct FAircraftNozzleSchedules
{
    GENERATED_BODY()
    /** Stopped actuator travel schedule in [0,1]. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Stopped Schedule")) FAircraftNozzleLookup Stopped;
    /** Starting actuator travel schedule in [0,1]. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Starting Schedule")) FAircraftNozzleLookup Starting;
    /** Dry actuator travel schedule in [0,1]. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Dry Schedule")) FAircraftNozzleLookup Dry;
    /** ReverseIdle actuator travel schedule in [0,1]. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Reverse / Idle Schedule")) FAircraftNozzleLookup ReverseIdle;
    /** Priming actuator travel schedule in [0,1]. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Priming Schedule")) FAircraftNozzleLookup Priming;
    /** Lighting actuator travel schedule in [0,1]. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Lighting Schedule")) FAircraftNozzleLookup Lighting;
    /** Active actuator travel schedule in [0,1]. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Active Schedule")) FAircraftNozzleLookup Active;
    FAircraftNozzleSchedules() { Active.Constant=Priming.Constant=Lighting.Constant=1.f; }
};

/** Physical area and light-off calibration for a variable nozzle section. */
USTRUCT(BlueprintType)
struct FAircraftNozzleAreaSettings
{
    GENERATED_BODY()
    /** Area at the lower travel stop; fixed geometry has separate constant area settings. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Minimum Area (m2)", ClampMin="0.000001"))
    float MinimumAreaM2 = 1.f;
    /** Area at the upper travel stop. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Maximum Area (m2)", ClampMin="0.000001"))
    float MaximumAreaM2 = 1.f;
    /** Minimum actual travel required to light the augmentor. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Lightoff Minimum Position", ClampMin="0", ClampMax="1"))
    float LightoffMinimumPosition = 0.f;
    /** Optional physical area in square metres versus actual normalized travel. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Position To Area")) FRuntimeFloatCurve PositionToArea;
};

/** Normalized mechanical actuator and its physical area calibration. */
USTRUCT(BlueprintType)
struct FAircraftNozzleActuatorSettings : public FAircraftNozzleAreaSettings
{
    GENERATED_BODY()
    /** Mechanical lower travel stop. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Minimum Position", ClampMin="0", ClampMax="1"))
    float MinimumPosition = 0.f;
    /** Mechanical upper travel stop. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Maximum Position", ClampMin="0", ClampMax="1"))
    float MaximumPosition = 1.f;
    /** Opening travel per second. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Opening Rate (1/s)", ClampMin="0"))
    float OpeningRate = 1.f;
    /** Closing travel per second. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Closing Rate (1/s)", ClampMin="0"))
    float ClosingRate = 1.f;
    /** Unpowered travel per second toward the Stopped schedule. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Spring Return Rate (1/s)", ClampMin="0"))
    float SpringReturnRate = 1.f;
    /** Phase-dependent travel commands. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Travel Schedules")) FAircraftNozzleSchedules Schedules;
};

/** Independent nozzle hydraulic supply; engine oil pressure is not actuator pressure. */
USTRUCT(BlueprintType)
struct FAircraftNozzleHydraulicSettings
{
    GENERATED_BODY()
    /** Shaft mechanically driving the hydraulic pump. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Pump Shaft"))
    EAircraftEngineShaftReference PumpShaft = EAircraftEngineShaftReference::Core;
    /** Pump RPM divided by selected shaft RPM. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Pump Drive Ratio", ClampMin="0.001"))
    float PumpDriveRatio = 1.f;
    /** Pump speed corresponding to rated pressure. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Rated Pump RPM", ClampMin="0.001", Units="rpm"))
    float RatedPumpRPM = 12000.f;
    /** Unregulated pump pressure at rated pump speed. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Rated Pressure (psi)", ClampMin="0"))
    float RatedPressurePsi = 3000.f;
    /** Pressure relief regulation limit. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Relief Pressure (psi)", ClampMin="0"))
    float ReliefPressurePsi = 3000.f;
    /** Pressure required for powered travel. Below this, spring return owns the actuator. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Minimum Operating Pressure (psi)", ClampMin="0"))
    float MinimumOperatingPressurePsi = 500.f;
    /** Physical pressure build time constant; zero is instantaneous. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Build Seconds", ClampMin="0", Units="s"))
    float BuildSeconds = 0.25f;
    /** Physical pressure decay time constant; zero is instantaneous. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Decay Seconds", ClampMin="0", Units="s"))
    float DecaySeconds = 0.25f;
    /** Pressure fraction versus pump RPM/rated RPM; absent calibration uses a linear pump model. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Pump Pressure Calibration")) FRuntimeFloatCurve PressureCurve;
};

/** Nozzle geometry, control and optional off-schedule residual corrections. */
USTRUCT(BlueprintType)
struct FAircraftEngineNozzleSettings
{
    GENERATED_BODY()
    /** Fixed, mechanically coupled, or independently actuated throat and exit. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Geometry"))
    EAircraftNozzleGeometry Geometry = EAircraftNozzleGeometry::Fixed;
    /** Constant throat area for Fixed geometry. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Fixed Throat Area (m2)", ClampMin="0.000001", EditCondition="Geometry == EAircraftNozzleGeometry::Fixed", EditConditionHides)) float FixedThroatAreaM2=1.f;
    /** Constant exit area for Fixed geometry. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Fixed Exit Area (m2)", ClampMin="0.000001", EditCondition="Geometry == EAircraftNozzleGeometry::Fixed", EditConditionHides)) float FixedExitAreaM2=1.f;
    /** Shaft used by nozzle speed schedule coordinates. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Reference Shaft", EditCondition="Geometry != EAircraftNozzleGeometry::Fixed", EditConditionHides))
    EAircraftEngineShaftReference ReferenceShaft = EAircraftEngineShaftReference::Core;
    /** Select independent hydraulic modeling or an always available actuator supply. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Supply", EditCondition="Geometry != EAircraftNozzleGeometry::Fixed", EditConditionHides))
    EAircraftNozzleSupply Supply = EAircraftNozzleSupply::AlwaysAvailable;
    /** Primary throat geometry and actuator. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Throat", EditCondition="Geometry != EAircraftNozzleGeometry::Fixed", EditConditionHides)) FAircraftNozzleActuatorSettings Throat;
    /** Exit geometry driven by the single throat actuator in Coupled layout. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Coupled Exit Calibration", EditCondition="Geometry == EAircraftNozzleGeometry::Coupled", EditConditionHides)) FAircraftNozzleAreaSettings CoupledExit;
    /** Separate exit actuator, schedules and geometry in Independent layout. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Exit", EditCondition="Geometry == EAircraftNozzleGeometry::Independent", EditConditionHides)) FAircraftNozzleActuatorSettings Exit;
    /** Shaft-driven nozzle hydraulic calibration. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Hydraulics", EditCondition="Supply == EAircraftNozzleSupply::ShaftDrivenHydraulic && Geometry != EAircraftNozzleGeometry::Fixed", EditConditionHides)) FAircraftNozzleHydraulicSettings Hydraulics;
    /** Cockpit gauge percent versus primary travel; absent curve uses travel times 100. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Indication Curve", EditCondition="Geometry != EAircraftNozzleGeometry::Fixed", EditConditionHides)) FRuntimeFloatCurve IndicationCurve;
    /** Optional cockpit percent map using actual throat/exit travel. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Indication Map", EditCondition="Geometry != EAircraftNozzleGeometry::Fixed", EditConditionHides)) FAircraftNozzleMap IndicationMap;
    /** Fractional thrust delta from actual-minus-scheduled travel; zero error must return zero. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Thrust Delta Map", EditCondition="Geometry != EAircraftNozzleGeometry::Fixed", EditConditionHides)) FAircraftNozzleMap ThrustDeltaMap;
    /** Fractional fuel delta from actual-minus-scheduled travel; zero error must return zero. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Fuel Delta Map", EditCondition="Geometry != EAircraftNozzleGeometry::Fixed", EditConditionHides)) FAircraftNozzleMap FuelDeltaMap;
    FAircraftEngineNozzleSettings() { IndicationMap.XInput=EAircraftNozzleInput::ThroatPosition; IndicationMap.YInput=EAircraftNozzleInput::ExitPosition; ThrustDeltaMap.XInput=FuelDeltaMap.XInput=EAircraftNozzleInput::ThroatError; ThrustDeltaMap.YInput=FuelDeltaMap.YInput=EAircraftNozzleInput::ExitError; }
};

/** One staged augmentor operating point; threshold zero applies to positive demand only. */
USTRUCT(BlueprintType)
struct FAircraftAugmentationStage
{
    GENERATED_BODY()
    /** Lower demand threshold for this stage. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Afterburner", meta=(DisplayName="Demand Threshold", ClampMin="0", ClampMax="1"))
    float DemandThreshold = 0.f;
    /** Normalized augmentation power at this stage. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Afterburner", meta=(DisplayName="Power Fraction", ClampMin="0.000001", ClampMax="1"))
    float PowerFraction = 1.f;
};

/** Continuous or staged augmentation calibration, independent of nozzle geometry. */
USTRUCT(BlueprintType)
struct FAircraftAugmentationSettings
{
    GENERATED_BODY()
    /** Continuous demand or explicitly authored discrete stages. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Afterburner", meta=(DisplayName="Mode"))
    EAircraftAugmentationMode Mode = EAircraftAugmentationMode::Continuous;
    /** Up to 16 stages, increasing thresholds and power. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Afterburner", meta=(DisplayName="Augmentation Stages", EditCondition="Mode == EAircraftAugmentationMode::Staged", EditConditionHides)) TArray<FAircraftAugmentationStage> Stages;
    /** Fraction of the full augmentation thrust increment versus applied augmentation; absent curve is linear. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Afterburner", meta=(DisplayName="Thrust Gain Curve")) FRuntimeFloatCurve ThrustGainCurve;
    /** Fraction of the full augmentation fuel increment versus augmentation; must increase monotonically and pass through zero and one. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Afterburner", meta=(DisplayName="Fuel Gain Curve")) FRuntimeFloatCurve FuelGainCurve;
};
