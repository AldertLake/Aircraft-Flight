// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "Simulation/PhysicsSimpleStep.h"

/** Status-only flow floor (Pa). Never gates separation or aerodynamic loads. */
inline bool HasMeaningfulStallFlow_Internal(float SectionDynamicPressurePa)
{
    return FMath::IsFinite(SectionDynamicPressurePa)&&SectionDynamicPressurePa>=1.f;
}
void EvaluateLumpedAerodynamics_Internal(const FAircraftPhysicsConfig& C, float Dt, FAircraftPhysicsState& State, FAircraftSimpleStepScratch& S, FAircraftAirDataOutput& OutAirData, FAircraftAeroOutput& OutAero);
void EvaluateSimpleAeroMoments_Internal(const FAircraftPhysicsConfig& C, float Dt, FAircraftPhysicsState& State, FAircraftSimpleStepScratch& S, FAircraftAirDataOutput& OutAirData, FAircraftAeroOutput& OutAero, bool bArcadeAssists=true);

/** Physical bone-free station path. All returned loads are SI in body FRD about the current COM. */
void EvaluateAerodynamics_Internal(const FAircraftStepContext& Step,
    const FAircraftPhysicsConfig& Config, const FAircraftBodyState& Body,
    const FAircraftAtmosphereField& Atmosphere, const FAircraftAirData& AirData,
    const FAircraftSurfaceState& Surfaces, const FAircraftPropwashField& Propwash,
    const FAircraftGroundSamples& Ground, const FAircraftDamageState& Damage,
    FAircraftPhysicsState& State, FAircraftForceMoment& OutLoads,
    FAircraftAeroDiagnostics* OptionalDiagnostics=nullptr);

/** Validates the station-domain portion of a complete damage candidate; structural mass closure is owned by the callback transaction. */
bool CanCommitAerodynamicDamage_Internal(const FAircraftPhysicsConfig& Config,
    const FAircraftDamageState& Applied, const FAircraftDamageState& Candidate,
    bool bAllowDomainOnlySeverance=false);
