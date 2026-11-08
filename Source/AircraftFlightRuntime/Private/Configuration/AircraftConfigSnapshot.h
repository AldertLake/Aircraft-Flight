// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "Simulation/AircraftPhysicsTypes.h"
#include "Controls/AircraftControlLaw.h"
class UFixedWingFlightConfig;
struct FRuntimeFloatCurve;
struct FAircraftRegularTable;

bool BuildAircraftPhysicsSnapshot_GameThread(const UFixedWingFlightConfig& Asset, uint64 Revision,
    FAircraftPhysicsConfig& OutConfig, TArray<FText>& OutErrors);
float EvaluateCurve_Internal(const FAircraftCurveTablePoolPhysics& Pool, FAircraftCurveHandle Handle,
    float X, float Fallback);
// Pure installation predicate: pooled/repeated inputs cannot roll back a configuration.
bool CanInstallAircraftConfiguration_Internal(uint64 CallbackEpoch, uint64 InputEpoch,
    const FAircraftPhysicsConfig& Active, const FAircraftPhysicsConfig& Candidate);
float EvaluateTable_Internal(const FAircraftCurveTablePoolPhysics& Pool, FAircraftTableHandle Handle,
    const FVector& Coordinates, float Fallback);

/** Adds a prepared roster to an already validated candidate aircraft revision.
 * Commits the provider table additions and bank outputs only after complete success. */
bool BuildAircraftControlLawBank_GameThread(const UFixedWingFlightConfig& Asset,
    FAircraftPhysicsConfig& CandidateAircraft,FAircraftControlLawBankSnapshot& OutBank,
    FAircraftControlLawBindings& OutBindings,TArray<FAircraftControlLawEntryMetadata>& OutMetadata,TArray<FText>& Errors);
