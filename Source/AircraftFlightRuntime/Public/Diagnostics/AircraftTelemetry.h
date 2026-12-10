// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "CoreMinimal.h"
#include "Common/AircraftInputTypes.h"
#include "Atmosphere/AircraftAirDataTypes.h"
#include "Aerodynamics/AircraftAeroOutputTypes.h"
#include "Propulsion/AircraftPropulsionIOTypes.h"
#include "MassBalance/AircraftMassBalanceIOTypes.h"
#include "Controls/AircraftControlIOTypes.h"
#include "Controls/AircraftControlLawStatus.h"
#include "LandingGear/AircraftGearIOTypes.h"
#include "Damage/AircraftDamageOutputTypes.h"
#include "AircraftTelemetry.generated.h"

/** Complete consolidated aircraft systems output structure. Replicated to clients.
 *  Contains gameplay/cockpit telemetry and accepted ResultInput; local-only debug diagnostics
 *  live separately in FAircraftLocalDiagnostics. */
USTRUCT(BlueprintType)
struct AIRCRAFTFLIGHTRUNTIME_API FAircraftSystemsOutput
{
    GENERATED_BODY()

    void Reset()
    {
        SimulationEpoch = SimulationStep = AppliedConfigurationRevision = 0;
        PublishedFieldMask = 0;
        SimulationTimeSeconds = 0.0;
        OutputAgeSeconds = 0.0f;
        ResultInput = FAircraftInput{};
        Safety = FAircraftSafetyOutput{};
        AirData = FAircraftAirDataOutput{};
        Aero = FAircraftAeroOutput{};
        Controls = FAircraftControlsOutput{};
        ControlLaw = FAircraftControlLawStatus{};
        Engines.Reset();
        AeroDevices.Reset();
        MassBalance = FAircraftMassBalanceOutput{};
        Damage = FAircraftDamageOutput{};
        Gear.Reset();
    }

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    int64 SimulationEpoch = 0;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    int64 SimulationStep = 0;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    int64 AppliedConfigurationRevision = 0;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    int32 PublishedFieldMask = 0;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    double SimulationTimeSeconds = 0.0;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    float OutputAgeSeconds = 0.0f;

    /** Latest accepted physics-reported controls, atomically paired with this output snapshot. */
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Input")
    FAircraftInput ResultInput;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Safety")
    FAircraftSafetyOutput Safety;

    UPROPERTY(BlueprintReadOnly, Category = "Air Data")
    FAircraftAirDataOutput AirData;

    UPROPERTY(BlueprintReadOnly, Category = "Aerodynamics")
    FAircraftAeroOutput Aero;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Controls")
    FAircraftControlsOutput Controls;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft|Control Law")
    FAircraftControlLawStatus ControlLaw;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    TArray<FAircraftEngineOutput> Engines;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    TArray<FAircraftAeroDeviceOutput> AeroDevices;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    FAircraftMassBalanceOutput MassBalance;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Damage")
    FAircraftDamageOutput Damage;

    UPROPERTY(BlueprintReadOnly, Category = "Landing Gear")
    FAircraftGearOutput Gear;

    /** Bounded cockpit/visual replication with section-presence gating. */
    bool NetSerialize(FArchive& Ar, UPackageMap* Map, bool& bOutSuccess);
};

template<>
struct TStructOpsTypeTraits<FAircraftSystemsOutput> : TStructOpsTypeTraitsBase2<FAircraftSystemsOutput>
{
    enum { WithNetSerializer = true };
};

/** Non-replicated local diagnostic outputs; populated only on the simulating machine when requested. */
USTRUCT(BlueprintType)
struct AIRCRAFTFLIGHTRUNTIME_API FAircraftLocalDiagnostics
{
    GENERATED_BODY()

    void Reset()
    {
        Stations.Reset();
        SurfaceQueries = FAircraftSurfaceQueryDiagnostics{};
        Gear.Reset();
    }

    /** Detailed local-only station records, filled only for opt-in diagnostic publications. */
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Diagnostics")
    TArray<FAircraftStationOutput> Stations;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Diagnostics")
    FAircraftSurfaceQueryDiagnostics SurfaceQueries;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Diagnostics")
    FAircraftGearDiagnostics Gear;
};
