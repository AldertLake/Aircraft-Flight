// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "Simulation/AircraftPhysicsTypes.h"

struct FAircraftAeroDeviceEffects
{
    FAircraftForceMoment Loads;
    float StationLiftRetention[AircraftLimits::MaxAeroStations]{};
};

/** Called once per solver step after the held virtual control demand is resolved. */
float StepAeroDevices_Internal(const FAircraftStepContext& Step,const FAircraftPhysicsConfig& Config,
    float AirbrakeCommand,float RollCommand,FAircraftPhysicsState& State,FAircraftSurfaceState& Surfaces);

/** Local device loads and multiplicative station lift retention; all inputs and results are bounded values. */
void EvaluateAeroDeviceEffects_Internal(const FAircraftPhysicsConfig& Config,const FAircraftBodyState& Body,
    const FAircraftAtmosphereField& Atmosphere,const FAircraftAirData& AirData,
    const FAircraftSurfaceState& Surfaces,const FAircraftPropwashField& Propwash,
    const FAircraftDamageState& Damage,FAircraftAeroDeviceEffects& Out);

void WriteAeroDeviceTelemetry_Internal(const FAircraftPhysicsConfig& Config,const FAircraftPhysicsState& State,
    FAircraftSystemsPhysicsOutput& Packet);
