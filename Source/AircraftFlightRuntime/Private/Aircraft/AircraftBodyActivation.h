// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "CoreMinimal.h"
#include "Chaos/ParticleHandle.h"
namespace Chaos { class FPBDRigidsSolver; }

// Private native ownership/activation evidence. No UObject, pointer publication or heap scratch.
enum class EAircraftActivationReason : uint8 { None, Initialization, Substep, FlightLoad, FaultGravity };
enum class EAircraftActivationFailure : uint8 { None, MissingEvolution, WrongOwner, Disabled, WrongState, InvalidBody, InvalidLoad, TransitionFailed };
struct FAircraftBodyActivation
{
    uint8 BeforeState=255,BeforePolicy=255,AfterState=255,AfterPolicy=255;
    EAircraftActivationReason Reason=EAircraftActivationReason::None;
    EAircraftActivationFailure Failure=EAircraftActivationFailure::None;
    bool bAttempted=false,bPrepared=false;
    void Capture(const Chaos::FPBDRigidParticleHandle& P)
    {BeforeState=AfterState=uint8(P.ObjectState());BeforePolicy=AfterPolicy=uint8(P.SleepType());}
    void Merge(const FAircraftBodyActivation& Other)
    {
        if(Other.AfterState!=255){AfterState=Other.AfterState;AfterPolicy=Other.AfterPolicy;}
        if(Other.bAttempted){bAttempted=true;Reason=Other.Reason;}
        bPrepared|=Other.bPrepared;
        if(Failure==EAircraftActivationFailure::None)Failure=Other.Failure;
    }
};
bool PrepareAircraftBody_Internal(Chaos::FPBDRigidParticleHandle& Particle,Chaos::FPBDRigidsSolver& Solver,
    EAircraftActivationReason Reason,FAircraftBodyActivation& Result);
// Atomic native accumulator primitive: finite math tests can use unregistered particles.
// Production dispatch uses the explicitly owned overload below.
bool AccumulateAircraftFlightLoads_Internal(Chaos::FPBDRigidParticleHandle& Particle,const FVector& Force,const FVector& Torque);
bool ApplyAircraftFlightLoads_Internal(Chaos::FPBDRigidParticleHandle& Particle,const FVector& Force,const FVector& Torque,
    Chaos::FPBDRigidsSolver& Solver,FAircraftBodyActivation* Result=nullptr);
bool ApplyAircraftGravity_Internal(Chaos::FPBDRigidParticleHandle& Particle,const FVector& Force,
    Chaos::FPBDRigidsSolver& Solver,FAircraftBodyActivation* Result=nullptr);
