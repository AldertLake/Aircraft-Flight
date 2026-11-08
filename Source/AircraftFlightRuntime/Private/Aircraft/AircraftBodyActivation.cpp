// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Aircraft/AircraftBodyActivation.h"
#include "Chaos/Particle/ParticleUtilities.h"
#include "PBDRigidsSolver.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"

namespace
{
bool Fail(FAircraftBodyActivation& R,EAircraftActivationFailure Failure)
{R.Failure=Failure;return false;}
bool ValidateOwner(Chaos::FPBDRigidParticleHandle& P,Chaos::FPBDRigidsSolver& Solver,FAircraftBodyActivation& R)
{
    if(!Solver.GetEvolution())return Fail(R,EAircraftActivationFailure::MissingEvolution);
    const auto* Proxy=P.PhysicsProxy();
    if(!Proxy || Proxy->GetType()!=EPhysicsProxyType::SingleParticleProxy || Proxy->GetSolverBase()!=&Solver ||
        static_cast<const Chaos::FSingleParticlePhysicsProxy*>(Proxy)->GetHandle_LowLevel()!=&P)
        return Fail(R,EAircraftActivationFailure::WrongOwner);
    if(P.Disabled() || P.LightWeightDisabled())return Fail(R,EAircraftActivationFailure::Disabled);
    if(!P.IsDynamic())return Fail(R,EAircraftActivationFailure::WrongState);
    const FQuat Q(P.GetR()),MassQ(P.RotationOfMass());
    if(!FMath::IsFinite(P.M()) || !(P.M()>0) || !FMath::IsFinite(P.InvM()) || !(P.InvM()>0) ||
        FVector(P.GetX()).ContainsNaN() || Q.ContainsNaN() || !Q.IsNormalized() ||
        FVector(P.GetV()).ContainsNaN() || FVector(P.GetW()).ContainsNaN() ||
        FVector(P.CenterOfMass()).ContainsNaN() || MassQ.ContainsNaN() || !MassQ.IsNormalized() ||
        FVector(P.InvI()).ContainsNaN() || FVector(P.I()).ContainsNaN())
        return Fail(R,EAircraftActivationFailure::InvalidBody);
    return true;
}
bool ValidPair(const Chaos::FPBDRigidParticleHandle& P,const Chaos::FVec3& F,const Chaos::FVec3& T)
{
    return !FVector(F).ContainsNaN() && !FVector(T).ContainsNaN() &&
        !FVector(P.Acceleration()+F*P.InvM()).ContainsNaN() &&
        !FVector(P.AngularAcceleration()+Chaos::FParticleUtilitiesXR::GetWorldInvInertia(&P)*T).ContainsNaN();
}
}
bool PrepareAircraftBody_Internal(Chaos::FPBDRigidParticleHandle& P,Chaos::FPBDRigidsSolver& Solver,
    EAircraftActivationReason Reason,FAircraftBodyActivation& R)
{
    R={};R.Capture(P);
    if(!ValidateOwner(P,Solver,R))return false;
    if(Reason==EAircraftActivationReason::Initialization || P.IsSleeping() || P.SleepType()!=Chaos::ESleepType::NeverSleep)
    {
        R.bAttempted=true;R.Reason=Reason;
        // The evolution updates active views/island bookkeeping. A particle-only setter does not.
        Solver.GetEvolution()->SetParticleSleepType(&P,Chaos::ESleepType::NeverSleep);
        R.AfterState=uint8(P.ObjectState());R.AfterPolicy=uint8(P.SleepType());
        if(P.ObjectState()!=Chaos::EObjectStateType::Dynamic || P.SleepType()!=Chaos::ESleepType::NeverSleep)
            return Fail(R,EAircraftActivationFailure::TransitionFailed);
    }
    R.bPrepared=true;return true;
}
bool AccumulateAircraftFlightLoads_Internal(Chaos::FPBDRigidParticleHandle& P,const FVector& Force,const FVector& Torque)
{
    const Chaos::FVec3 F(Force),T(Torque);
    if(!ValidPair(P,F,T))return false;
    P.AddForce(F,false);P.AddTorque(T,false);return true;
}
bool ApplyAircraftFlightLoads_Internal(Chaos::FPBDRigidParticleHandle& P,const FVector& Force,const FVector& Torque,
    Chaos::FPBDRigidsSolver& Solver,FAircraftBodyActivation* Result)
{
    FAircraftBodyActivation Local;auto& R=Result?*Result:Local;R={};R.Capture(P);
    const Chaos::FVec3 F(Force),T(Torque);
    // Validate the complete pair before any wake or accumulator mutation.
    if(!ValidPair(P,F,T))return Fail(R,EAircraftActivationFailure::InvalidLoad);
    if(!ValidateOwner(P,Solver,R))return false;
    if(Force.IsZero() && Torque.IsZero())return true;
    if(!PrepareAircraftBody_Internal(P,Solver,EAircraftActivationReason::FlightLoad,R))return false;
    P.AddForce(F,false);P.AddTorque(T,false);return true;
}
bool ApplyAircraftGravity_Internal(Chaos::FPBDRigidParticleHandle& P,const FVector& Force,
    Chaos::FPBDRigidsSolver& Solver,FAircraftBodyActivation* Result)
{
    FAircraftBodyActivation Local;auto& R=Result?*Result:Local;R={};R.Capture(P);
    const Chaos::FVec3 F(Force);
    // An unrelated angular-accumulator fault must not discard independently valid gravity.
    if(FVector(F).ContainsNaN() || !FMath::IsFinite(P.InvM()) ||
        FVector(P.Acceleration()+F*P.InvM()).ContainsNaN())return Fail(R,EAircraftActivationFailure::InvalidLoad);
    if(!ValidateOwner(P,Solver,R))return false;
    if(Force.IsZero())return true;
    if(!PrepareAircraftBody_Internal(P,Solver,EAircraftActivationReason::FaultGravity,R))return false;
    P.AddForce(F,false);return true;
}
