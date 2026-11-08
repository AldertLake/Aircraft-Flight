// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "Controls/AircraftControlLawHost.h"
#include "Controls/PhysicsControls.h"

/** Ages are supplied by the authoritative caller, not fabricated by the input adapter. */
struct FAircraftControlLawSampleContext
{
    double PilotAgeSeconds=0,CompletedSolveAgeSeconds=0;
    bool bHasCompletedSolve=false;
    FVector SpecificForceFRDMps2=FVector::ZeroVector;
};
FAircraftControlLawInput MakeAircraftControlLawInput_Internal(const FAircraftStepContext& Step,
    const FAircraftPhysicsConfig& Config,const FAircraftInput& Pilot,const FAircraftBodyState& Body,
    const FAircraftControlSensorState& Sensors,const FAircraftPhysicsState& State,
    const FAircraftControlLawSampleContext& Samples);
/** Advances only the selected law and resolves permitted command ownership.
 * Physical actuators and propulsion still advance once in the authoritative caller.
 * False means no command may be used; the caller must reject the numerical flight step. */
bool StepAircraftControlLaw_Internal(FAircraftControlLawHost& Host,const FAircraftControlLawInput& Input,
    const FAircraftControlLawRequest& Request,const FAircraftPhysicsConfig& Config,
    const FAircraftInput& Pilot,FAircraftPhysicsState& State,FAircraftControlStepResult& Result,
    FAircraftInput& Resolved,FAircraftControlDiagnostics* Diagnostics=nullptr);
