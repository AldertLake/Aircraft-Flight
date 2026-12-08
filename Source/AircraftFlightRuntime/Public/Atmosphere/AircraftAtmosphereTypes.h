// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "CoreMinimal.h"
#include "Common/AircraftTableTypes.h"
#include "Common/AircraftFlightEnums.h"
#include "AircraftAtmosphereTypes.generated.h"

USTRUCT(BlueprintType)
struct FAircraftGustConfig
{
    GENERATED_BODY()
    /** Normalized world-space direction of the gust velocity increment. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Direction"))
    FVector Direction=FVector::UpVector;
    /** Peak gust velocity increment in metres per second. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Peak (m/s)"))
    float PeakMps=0.f;
    /** Complete ramp-up-and-down duration, independent of aircraft motion. Zero requires reauthoring a legacy gust. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(ClampMin="0.001", Units="s", DisplayName="Duration (s)"))
    float DurationSeconds=2.f;
    /** Absolute Chaos solver time when this gust becomes active; callback recreation does not restart it. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Start Time (s)"))
    float StartTimeSeconds=0.f;
};

USTRUCT(BlueprintType)
struct FAircraftAtmosphereSettings
{
    GENERATED_BODY()
    /** Discrete gust events superimposed on mean wind when atmospheric wind is enabled. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Gusts"))
    TArray<FAircraftGustConfig> Gusts;
    /** Height at which Mean Wind is specified for the power-law shear profile. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Wind Reference Height M", EditCondition="WindShearExponent > 0", EditConditionHides))
    float WindReferenceHeightM=10.f;
    /** Lower clamp for the AGL power-law wind profile. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Wind", meta=(ClampMin="0.01", Units="m", DisplayName="Wind Shear Minimum Height M", EditCondition="WindShearExponent > 0", EditConditionHides))
    float WindShearMinimumHeightM=1.f;
    /** Upper AGL limit of the authored boundary layer. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Wind", meta=(ClampMin="1.0", Units="m", DisplayName="Wind Shear Boundary Height M", EditCondition="WindShearExponent > 0", EditConditionHides))
    float WindShearBoundaryHeightM=500.f;
    /** Optional turbulence-intensity multiplier versus height above ground. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Dryden Intensity Profile"))
    FAircraftRegularTable DrydenIntensityProfile;
    /** Optional Dryden correlation-length multiplier versus height above ground. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Dryden Scale Profile"))
    FAircraftRegularTable DrydenScaleProfile;

    /** World Z coordinate treated as sea level when converting aircraft height to atmospheric altitude. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="World Sea Level Z (cm)"))
    float WorldSeaLevelZ_cm = 0.f;
    /** Opt-in infinite flat ocean at World Sea Level Z; affects airflow only, never collision or gear support. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft|Terrain", meta=(DisplayName="Enable Ocean Surface"))
    bool bEnableOceanSurface = false;
    /** Flight-model preset tracking member for conditional property editing. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Flight Model Mode", EditCondition="false", EditConditionHides))
    EFlightModel FlightModel = EFlightModel::SemiRealistic;
    /** Lets the flight system apply aircraft gravity through the Chaos body. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Apply Gravity", EditCondition="FlightModel == EFlightModel::Custom"))
    bool bApplyGravity = true;
    /** Multiplier on standard gravity applied by the flight system; presets may overwrite it. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Gravity Scale", EditCondition="bApplyGravity && FlightModel == EFlightModel::Custom"))
    float GravityScale = 1.f;
    /** Makes the Simple atmosphere's density fall with altitude; presets may overwrite it. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Altitude Affects Density", EditCondition="Model == EAircraftAtmosphereModel::Simple && FlightModel == EFlightModel::Custom"))
    bool bAltitudeAffectsDensity = true;
    /** Simple-atmosphere sea-level density and arcade-control reference density. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Sea Level Air Density"))
    float SeaLevelAirDensity = 1.225f;
    /** Selects the Simple density model or the layered ISA atmosphere. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Model", DisplayPriority="0"))
    EAircraftAtmosphereModel Model = EAircraftAtmosphereModel::Simple;
    /** World-space mean wind vector added to local aircraft airflow when wind is enabled. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Mean Wind (m/s)"))
    FVector MeanWindMps = FVector::ZeroVector;
    /** Temperature offset from the selected atmospheric profile, in kelvin. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Temperature Offset K"))
    float TemperatureOffsetK = 0.f;
    /** Power-law exponent for mean wind variation with height above ground; zero disables shear. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Wind Shear Exponent"))
    float WindShearExponent = 0.f;
    /** X/Y/Z translational turbulence intensities; zero disables that axis. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Dryden Intensity (m/s)"))
    FVector DrydenIntensityMps = FVector::ZeroVector;
    /** X/Y/Z turbulence correlation lengths used by Dryden filters. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Dryden Scale M"))
    FVector DrydenScaleM = FVector(100.0);
    /** Use the MIL-F-8785C low-altitude formulas below 1,000 ft and blend to authored values by 2,000 ft. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Turbulence", meta=(DisplayName="Use MIL-F-8785C Low-Altitude Turbulence"))
    bool bUseMILF8785CLowAltitude = false;
    /** 20-foot reference wind speed used by the MIL-F-8785C low-altitude turbulence formula. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Turbulence", meta=(ClampMin="0.0", Units="m/s", DisplayName="Surface Wind At20 Feet (m/s)", EditCondition="bUseMILF8785CLowAltitude", EditConditionHides))
    float SurfaceWindAt20FeetMps = 15.f;
    /** Minimum airflow speed used to keep Dryden filter coefficients finite. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Turbulence", meta=(ClampMin="0.0", Units="m/s", DisplayName="Dryden Minimum Convection Speed (m/s)"))
    float DrydenMinimumConvectionSpeedMps = 1.f;
    /** Decay time of turbulence state when airflow is below the minimum convection speed. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Turbulence", meta=(ClampMin="0.01", Units="s", DisplayName="Dryden Low Speed Decay (s)"))
    float DrydenLowSpeedDecaySeconds = 2.f;
    /** Maximum native terrain-query depth for COM AGL and nearby wing geometry. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Terrain", meta=(ClampMin="1.0", Units="m", DisplayName="Terrain Query Depth M"))
    float TerrainQueryDepthM = 5000.f;
    /** Maximum age of a reusable static wing sample. Zero requires a fresh query each substep. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Terrain", meta=(ClampMin="0.0", Units="s", DisplayName="Ground Sample Max Age (s)"))
    float GroundSampleMaxAgeSeconds = 0.1f;
    /** Maximum station displacement from a cached static observation. Zero disables reuse. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Terrain", meta=(ClampMin="0.0", Units="m", DisplayName="Ground Sample Reuse Distance M"))
    float GroundSampleReuseDistanceM = 0.05f;
    /** Deterministic random seed for this aircraft's turbulence process. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Seed"))
    int32 Seed = 1;
};

/** Computes compressible calibrated airspeed (m/s) from static pressure (Pa), speed of sound (m/s) and true airspeed (m/s). */
AIRCRAFTFLIGHTRUNTIME_API double ComputeAircraftCalibratedAirspeed(
    double StaticPressurePa, double SoundSpeedMps, double TrueAirspeedMps);

