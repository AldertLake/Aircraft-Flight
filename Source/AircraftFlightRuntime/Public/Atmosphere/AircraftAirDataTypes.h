// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "CoreMinimal.h"
#include "Common/AircraftFlightEnums.h"
#include "AircraftAirDataTypes.generated.h"

/** Atmospheric state, airspeeds, altitude, AGL, and wind telemetry output. */
USTRUCT(BlueprintType)
struct FAircraftAirDataOutput
{
    GENERATED_BODY()

    UPROPERTY(BlueprintReadOnly, Category = "Air Data", meta = (DisplayName = "True Airspeed (m/s)"))
    float TrueAirspeedMps = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Air Data", meta = (DisplayName = "Equivalent Airspeed (m/s)"))
    float EquivalentAirspeedMps = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Air Data", meta = (DisplayName = "Calibrated Airspeed (m/s)"))
    float CalibratedAirspeedMps = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Air Data", meta = (DisplayName = "Ground Speed (m/s)"))
    float GroundSpeedMps = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Air Data", meta = (DisplayName = "Mach"))
    float Mach = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Air Data", meta = (DisplayName = "Dynamic Pressure (Pa)"))
    float DynamicPressurePa = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Air Data", meta = (DisplayName = "Air Density (kg/m3)"))
    float AirDensityKgM3 = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Air Data", meta = (DisplayName = "Static Pressure (Pa)"))
    float StaticPressurePa = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Air Data", meta = (DisplayName = "Static Temperature (K)"))
    float StaticTemperatureK = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Air Data", meta = (DisplayName = "Speed of Sound (m/s)"))
    float SpeedOfSoundMps = 0.f;

    /** Altitude above WorldSeaLevelZ_cm (m). Negative = below sea level. */
    UPROPERTY(BlueprintReadOnly, Category = "Air Data", meta = (DisplayName = "Altitude (m)"))
    float AltitudeM = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Air Data", meta = (DisplayName = "Geopotential Altitude (m)"))
    float GeopotentialAltitudeM = 0.f;

    /** Measured distance to the resolved local surface plane; valid only for Collision or Ocean. */
    UPROPERTY(BlueprintReadOnly, Category = "Air Data")
    float HeightAboveSurfaceM = 0.f;

    /** Completed downward search clearance; this is not a measured AGL. */
    UPROPERTY(BlueprintReadOnly, Category = "Air Data")
    float SurfaceHeightLowerBoundM = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Air Data")
    EAircraftSurfaceReference SurfaceReference = EAircraftSurfaceReference::Unavailable;

    /** Resolved world-space atmospheric velocity at COM in m/s, including mean wind, weather offset and gusts. */
    UPROPERTY(BlueprintReadOnly, Category = "Air Data")
    FVector WindVelocityWorldMps = FVector::ZeroVector;

    UPROPERTY(BlueprintReadOnly, Category = "Air Data")
    bool bAtmosphereOutOfRange = false;
};

/** Local-only per-force-step scene-query counters; omitted from network serialization. */
USTRUCT(BlueprintType)
struct FAircraftSurfaceQueryDiagnostics
{
    GENERATED_BODY()

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Diagnostics")
    int32 COMRaycasts = 0;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Diagnostics")
    int32 StationRaycasts = 0;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Diagnostics")
    int32 BroadphasePasses = 0;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Diagnostics")
    int32 BroadphaseSkips = 0;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Diagnostics")
    int32 CacheReuses = 0;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Diagnostics")
    int32 CollisionSamples = 0;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Diagnostics")
    int32 OceanSamples = 0;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Diagnostics")
    int32 CandidateOverflows = 0;
};
