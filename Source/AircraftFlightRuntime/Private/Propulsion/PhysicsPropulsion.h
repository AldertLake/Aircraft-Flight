// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "Simulation/AircraftPhysicsTypes.h"

/** Optional plain-value load decomposition. No allocations or additional integration. */
struct FAircraftPropulsionDiagnostics
{
    FVector GyroNm=FVector::ZeroVector, MomentumChangeNm=FVector::ZeroVector;
    FVector PropellerReactionNm=FVector::ZeroVector, ForceArmNm=FVector::ZeroVector;
    float SignedMomentum[AircraftLimits::MaxEngines]{};
};

void InitializeEngineControlInputs_Internal(const FAircraftPhysicsConfig& Config,
    FAircraftInput& Input, uint8 FirstSlot = 0);

void ResolveEngineCommands_Internal(const FAircraftPhysicsConfig& Config,
    const FAircraftEngineInput (&Inputs)[AircraftInputLimits::MaxEngines], FAircraftEngineCommands& OutCommands);

void ApplyEngineAutothrottle_Internal(float Minimum,const FAircraftPhysicsState& State,
    FAircraftEngineCommands& Commands);

void InitializePropulsion_Internal(const FAircraftPhysicsConfig& Config,
    FAircraftPhysicsState& State);

void PreparePropulsionFuelDemand_Internal(const FAircraftStepContext& Step,
    const FAircraftPhysicsConfig& Config, const FAircraftAirData& AirData,
    const FAircraftEngineCommands& Commands, const FAircraftDamageState& Damage,
    const FAircraftPhysicsState& State, FAircraftFuelDemand& OutDemand,
    const FAircraftPropulsionEnvironment& Environment = {});

void StepPropulsion_Internal(const FAircraftStepContext& Step,
    const FAircraftPhysicsConfig& Config, const FAircraftBodyState& Body,
    const FAircraftAirData& AirData, const FAircraftEngineCommands& Commands,
    const FAircraftFuelAllocation& Fuel, const FAircraftDamageState& Damage,
    FAircraftPhysicsState& State, FAircraftForceMoment& OutLoads,
    FAircraftPropwashField& OutPropwash,
    const FAircraftPropulsionEnvironment& Environment = {},
    FAircraftPropulsionDiagnostics* Diagnostics = nullptr);

void WriteEngineTelemetry_Internal(const FAircraftPhysicsConfig& Config,
    const FAircraftPhysicsState& State, FAircraftFlightPhysicsPacket& OutPacket);

