// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "Simulation/PhysicsSimpleStep.h"

struct FAircraftISAResult
{
    double GeometricAltitudeM=0;
    double GeopotentialAltitudeM=0;
    double TemperatureK=288.15;
    double PressurePa=101325.0;
    double DensityKgM3=1.225;
    double SoundSpeedMps=340.294;
    bool bOutOfRange=false;
};

// Required after editing plain authoring fields in a direct-config fixture; production calls this during GT bake.
void FinalizeAircraftAtmosphereConfig_GameThread(FAircraftAtmospherePhysicsConfig& Config);

bool EvaluateISA_Internal(double GeometricAltitudeM, double TemperatureOffsetK,
    FAircraftISAResult& OutResult);
double ComputePitotImpactPressure_Internal(double StaticPressurePa, double Mach);
double ComputeCalibratedAirspeed_Internal(double ImpactPressurePa);

void StepAtmosphere_Internal(const FAircraftStepContext& Step,
    const FAircraftAtmospherePhysicsConfig& Config, bool bWindEnabled,
    const FAircraftEnvironmentInput& Environment, const FAircraftBodyState& Body,
    const FAircraftGroundSample& Ground, FAircraftDrydenState& State,
    FAircraftAtmosphereField& OutField, FAircraftAirData& OutAirData,
    FAircraftAtmosphereDiagnostics* OptionalDiagnostics=nullptr,
    const FAircraftCurveTablePoolPhysics* OptionalTables=nullptr);

FVector SampleAtmosphericVelocity_Internal(const FAircraftAtmosphereField& Field,
    const FVector& PositionWorldM);

/** Exact spatial velocity difference for the current affine field; avoids duplicate base sampling. */
FVector SampleAtmosphericVelocityDifference_Internal(const FAircraftAtmosphereField& Field,
    const FVector& PositionWorldM,const FVector& ReferenceWorldM);

void EvaluateSimpleAtmosphere_Internal(const FAircraftPhysicsConfig& C,
    float Dt, FAircraftPhysicsState& State,
    FAircraftSimpleStepScratch& S, FAircraftAirDataOutput& OutAirData, FAircraftAeroOutput& OutAero);
