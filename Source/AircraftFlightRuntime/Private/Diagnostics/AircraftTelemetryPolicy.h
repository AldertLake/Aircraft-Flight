// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "Simulation/AircraftPhysicsTypes.h"

/** Advances publication clocks without altering any domain integration timestep. */
inline uint32 StepAircraftPublication_Internal(const FAircraftTelemetryPolicy& Policy,
    FAircraftPhysicsState& State,double Dt,uint32 RequestedMask,bool bConfigurationInstalled,bool bEventReceipt)
{
    State.FlightElapsed+=Dt;State.EngineElapsed+=Dt;
    const bool bDiagnosticsRequested=(RequestedMask&AircraftTelemetryFields::Diagnostics)!=0;
    State.DiagnosticElapsed=bDiagnosticsRequested?State.DiagnosticElapsed+Dt:0.0;
    uint32 Mask=0;
    const bool bForced=bConfigurationInstalled||bEventReceipt;
    // A forced sample starts a fresh interval. On a periodic sample, an epsilon
    // trigger just below the boundary must still consume the entire interval.
    auto PublishClock=[](double& Elapsed,float Period,bool bForce)
    {
        if(bForce){Elapsed=0.0;return true;}
        if(!FMath::IsFinite(Period)||Period<=0.f){Elapsed=0.0;return false;}
        const double SafePeriod=double(Period);
        if(Elapsed+1.e-9<SafePeriod)return false;
        Elapsed=Elapsed<SafePeriod?0.0:FMath::Fmod(Elapsed,SafePeriod);
        return true;
    };
    if(PublishClock(State.FlightElapsed,Policy.FlightPeriodSeconds,bForced))Mask|=AircraftTelemetryFields::Flight;
    if(PublishClock(State.EngineElapsed,Policy.EngineSurfacePeriodSeconds,bForced))Mask|=AircraftTelemetryFields::EngineSurface;
    if(bDiagnosticsRequested&&PublishClock(State.DiagnosticElapsed,Policy.DiagnosticPeriodSeconds,false))
        Mask|=AircraftTelemetryFields::Diagnostics;
    if(bConfigurationInstalled)Mask|=AircraftTelemetryFields::Configuration;
    if(bEventReceipt)Mask|=AircraftTelemetryFields::Event;
    return Mask;
}
