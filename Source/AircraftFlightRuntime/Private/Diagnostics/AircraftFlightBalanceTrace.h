// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "Controls/PhysicsControls.h"
#include "Propulsion/PhysicsPropulsion.h"
#include "Diagnostics/AircraftGroundBalanceTrace.h"
#include "Aircraft/AircraftBodyActivation.h"

#if WITH_DEV_AUTOMATION_TESTS
/** Test-only synchronized measurements; never replicated or used as force feedback.
 *  The fixture enables/drains this storage only after solver synchronization.
 *  Count/Overflow are PT-owned while running; overflow invalidates the evidence.
 */
struct FAircraftFlightBalanceSample
{
    FAircraftBodyActivation Activation;
    uint8 PostObjectState=255,PostSleepPolicy=255;
    bool bSolveObserved=false;
    uint64 Epoch=0,Revision=0,Step=0,InputSequence=0;
    double Time=0,Dt=0;
    FQuat PreQ=FQuat::Identity,PostQ=FQuat::Identity;
    FVector PreV=FVector::ZeroVector,PostV=FVector::ZeroVector;
    FVector PreW=FVector::ZeroVector,PostW=FVector::ZeroVector;
    FVector PreCOM=FVector::ZeroVector,PostCOM=FVector::ZeroVector,COMDatumFRDM=FVector::ZeroVector;
    FVector PrincipalKgM2=FVector::ZeroVector;
    FQuat MassOrientation=FQuat::Identity;
    double MassKg=0;
    uint8 EngineCount=0;
    FAircraftAirData Air;
    FAircraftInput RawInput,Input;
    float EngineFuelFlow[AircraftLimits::MaxEngines]{},EnginePowerW[AircraftLimits::MaxEngines]{};
    float CrankRPM[AircraftLimits::MaxEngines]{},PropellerRPM[AircraftLimits::MaxEngines]{};
    FAircraftForceMoment Total,Aero,Propulsion;
    FAircraftPropulsionDiagnostics PropulsionTerms;
    FAircraftAeroDiagnostics Stations;
    FAircraftControlDiagnostics Controller;
    FAircraftSurfaceState Surfaces;
    FAircraftSurfaceCommands Targets;
    FAircraftActuatorState Actuators[AircraftLimits::MaxActuators];
    float PriorActuatorAngles[AircraftLimits::MaxActuators]{};
    FAircraftPropwashField ActuatorPropwash;
    FVector Command=FVector::ZeroVector,Integral=FVector::ZeroVector;
    FAircraftGroundBalance Ground;
    bool bContact=false,bGyroEnabled=false;
};
struct FAircraftFlightBalanceTrace
{
    static constexpr uint32 Capacity=64;
    FAircraftFlightBalanceSample Samples[Capacity],Pending;
    FAircraftControlDiagnostics LastController;
    uint32 Count=0,Overflow=0;
    bool bEnabled=false,bPublish=false,bPending=false;
    bool IsEnabled() const { return bEnabled || bPublish; }
    FAircraftGroundBalance Previous;
};
#endif
