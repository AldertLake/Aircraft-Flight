// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "Simulation/AircraftPhysicsTypes.h"

struct FAircraftEngineSettings;
bool BakeEngineNozzle_GameThread(const FAircraftEngineSettings& Source,FAircraftEnginePhysicsConfig& Engine,
    FAircraftCurveTablePoolPhysics& Pool,TArray<FText>& Errors);
void InitializeEngineNozzle_Internal(const FAircraftPhysicsConfig& Config,const FAircraftEnginePhysicsConfig& Engine,
    bool bRunning,FAircraftEngineState& State);
void PredictEngineNozzle_Internal(const FAircraftPhysicsConfig& Config,const FAircraftEnginePhysicsConfig& Engine,
    const FAircraftAirData& Air,const FAircraftEngineCommand& Command,const FAircraftEngineState& Previous,
    float Dt,bool bCombustion,bool bStarting,const FAircraftPropulsionEnvironment& Environment,FAircraftEngineState& Next);
float AugmentationFuelIncrement_Internal(const FAircraftPhysicsConfig& Config,const FAircraftEnginePhysicsConfig& Engine,float Power);
float AugmentationThrustGain_Internal(const FAircraftPhysicsConfig& Config,const FAircraftEnginePhysicsConfig& Engine,float Power);
float LimitAugmentationFuel_Internal(const FAircraftPhysicsConfig& Config,const FAircraftEnginePhysicsConfig& Engine,
    float RequestedPower,float AvailableIncrement);
