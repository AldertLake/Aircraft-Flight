// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Configuration/AircraftConfigSnapshot.h"
#include "Propulsion/PhysicsPropulsion.h"
#include "Simulation/AircraftPhysicsMath.h"
#include "Aerodynamics/PhysicsAerodynamics.h"
#include "Atmosphere/PhysicsAtmosphere.h"
#include "Controls/PhysicsControls.h"
#include "Controls/AircraftControlLawExecution.h"
#include "Aerodynamics/PhysicsAeroDevices.h"
#include "Diagnostics/AircraftTelemetryPolicy.h"
#include "MassBalance/PhysicsMassBalance.h"
#include "Simulation/AircraftPhysicsAsync.h"
#include "Simulation/PhysicsSceneQueries.h"
#include "LandingGear/AircraftGearMath.h"
#include "Chaos/Collision/CollisionConstraintAllocator.h"
#include "Chaos/Collision/PBDCollisionConstraint.h"
#include "Chaos/Collision/ParticleCollisions.h"
#include "Chaos/PhysicsObjectInternalInterface.h"
#include "Chaos/PhysicsObject.h"
#include "Chaos/Particle/ParticleUtilities.h"
#include "Math/UnrealMathUtility.h"
#include "PBDRigidsSolver.h"


#include "Chaos/PBDRigidParticles.h"
#include "Chaos/Matrix.h"
#include "Chaos/SimCallbackObject.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"

// Chaos/PBDRigidParticles.h provides TVec3 and all
// particle handle methods. Chaos/Matrix.h is not needed — SetI/SetInvI take
// TVec3<FRealSingle> (diagonal principal values), not a full PMatrix.

// =============================================================================
//  UNIT SYSTEM
//
//  All FJetFlightConfiguration values stored in SI. Converted once at use.
//
//    Force   N    →  kg·cm/s²   × 100      kMToCm
//    Torque  N·m  →  kg·cm²/s² × 10000    kNmToUE
//    MoI     kg·m² → kg·cm²    × 10000    kMoItoUE
// =============================================================================



void FAircraftPhysicsAsync::OnPreShutdown_External()
{
    // Chaos may consume the queued registration only when this world's solver is destroyed.
    // Once retired, initialization must not resolve or configure an already removed body.
    bRetired.store(true,std::memory_order_release);
    // Callback destruction can be deferred until after the solver evolution is
    // gone. Signal retirement atomically; never touch the evolution or PT
    // contact handles here. The live container removes retired contacts on PT.
    if (GearSimulation) GearSimulation->RetireBrakeContacts();
}

void FAircraftPhysicsAsync::OnPhysicsObjectUnregistered_Internal(Chaos::FConstPhysicsObjectHandle InPhysicsObject)
{
    if (PhysicsObject == InPhysicsObject)
    {
        if (GearSimulation) GearSimulation->DisableBrakeContacts();
        bPendingGearSolve = bPendingPublication = false;
        PhysicsObject = nullptr;
        RigidParticle = nullptr;
        SpecificForceHistory.Reset();
        WingGroundCache.Reset();
    }
}

// =============================================================================
//  OnPostInitialize_Internal
//
//  Runs on the physics thread once, right after the callback is registered.
//  Acquires RigidParticle and disables all conflicting Chaos defaults.
//
//  WHY EACH STEP IS NECESSARY:
//    SetSleepType(NeverSleep): Chaos ignores AddForce on sleeping particles.
//    SetGravityEnabled(false): Chaos applies m×g every substep. We apply gravity
//      ourselves so the aircraft doesn't fall at (1+GravityScale)×g.
//    SetLinearEtherDrag(0): Chaos's velocity drag stacks with our DragForce → 2× decel.
//    SetAngularEtherDrag(0): Chaos's angular drag would stack with our control torque — disable it.
//    SetI/SetInvI: AddTorque integrates ω += InvI_chaos × τ × dt. We compute
//      τ = ω_error × I_config × Gain, so we need I_chaos = I_config for α = ω_error × Gain.
//    SetMaxLinearSpeedSq: Physics assets often cap speed at ~3 m/s. F-16 flies at 686 m/s.
// =============================================================================

void FAircraftPhysicsAsync::OnPostInitialize_Internal()
{
    if (bRetired.load(std::memory_order_acquire)) return;
    if (!PhysicsObject) return;

    // Acquire the rigid particle from the physics object.
    // FPhysicsObjectInternalInterface::GetWrite() returns an interface with a lock
    // that is valid for the duration of this physics thread call.
    RigidParticle = Chaos::FPhysicsObjectInternalInterface::GetWrite()
        .GetRigidParticle(PhysicsObject);
    SpecificForceHistory.Reset();
    WingGroundCache.Reset();

    if (!RigidParticle)
    {
        UE_LOG(LogTemp, Error,
            TEXT("FAircraftPhysicsAsync::OnPostInitialize_Internal: RigidParticle is null. "
                "Verify PhysicsObject is set and JetMesh has simulation enabled."));
        return;
    }

    // Never sleep — forces must always be integrated.
    if(!PrepareAircraftBody_Internal(*RigidParticle,*static_cast<Chaos::FPBDRigidsSolver*>(GetSolver()),
        EAircraftActivationReason::Initialization,BodyActivation))
    {LatchedNumericalFault=EAircraftNumericalFault::BodyState;RigidParticle=nullptr;return;}

    // Disable Chaos built-in gravity — we are the sole gravity source.
    RigidParticle->SetGravityEnabled(false);

    // Disable linear ether drag — we model all drag via DragForce_UE.
    RigidParticle->SetLinearEtherDrag(0.f);

    // Disable angular ether drag — we do NOT use a separate damping torque — control torque already damps ω.
    RigidParticle->SetAngularEtherDrag(0.f);

    // Configuration may be installed before a particle becomes available in a
    // recreation/test lifecycle. Install its authoritative mass exactly once
    // when the real handle is acquired.
    if(ActiveConfiguration.Revision!=0 && State.Fuel.bInitialized && !State.Mass.bInitialized)
    {
        FAircraftMassProperties InitialMass;
        if(ComputeMassProperties_Internal(ActiveConfiguration,State.Damage,State.Fuel,InitialMass))
            ApplyMassProperties_Internal(*RigidParticle,ActiveConfiguration,InitialMass,State.Mass,true,0.f);
    }
    RigidParticle->SetMaxLinearSpeedSq(FMath::Square(250000.f));


}

// =============================================================================
//  MEMBER HELPERS
// =============================================================================

bool FAircraftPhysicsAsync::HasSupportingChaosContact(const FVector& GravityDirectionWorld) const
{
    if (!RigidParticle)
    {
        return false;
    }

    bool bHasSupportingContact = false;
    RigidParticle->ParticleCollisions().VisitConstCollisions(
        [this, &bHasSupportingContact, &GravityDirectionWorld](const Chaos::FPBDCollisionConstraint& Constraint)
        {
            if (Constraint.GetIsProbe() || Constraint.GetPhi() > 1.0f)
            {
                return Chaos::ECollisionVisitorResult::Continue;
            }

            FVector SupportNormal = FVector(Constraint.CalculateWorldContactNormal());
            if (Constraint.GetParticle1() == RigidParticle)
            {
                SupportNormal *= -1.0f;
            }
            else if (Constraint.GetParticle0() != RigidParticle)
            {
                return Chaos::ECollisionVisitorResult::Continue;
            }

            if (AircraftGearMath::IsSupportingContactNormal(SupportNormal, -GravityDirectionWorld))
            {
                bHasSupportingContact = true;
                return Chaos::ECollisionVisitorResult::Stop;
            }
            return Chaos::ECollisionVisitorResult::Continue;
        });
    return bHasSupportingContact;
}

// =============================================================================
//  MAIN PHYSICS TICK
// =============================================================================

namespace
{
bool CanCommitPhysicalDamage(const FAircraftPhysicsConfig& Config,const FAircraftDamageState& Applied,
    FAircraftDamageState& Candidate,const FAircraftPhysicsState& PhysicsState,bool& bOutDiscreteMassLoss)
{
    bOutDiscreteMassLoss=false;
    bool bLossTransition=false;
    for(uint8 I=0;I<Config.Damage.TargetCount;++I)
    {
        const auto& Before=Applied.Targets[I];auto& After=Candidate.Targets[I];const auto& Target=Config.Damage.Targets[I];
        if(After.AppliedDamage<=Before.AppliedDamage && After.bSevered==Before.bSevered)continue;
        switch(Target.TargetType)
        {
        case EAircraftDamageTargetType::AeroStation:
            if(Config.Execution.bLumpedAero || Target.DomainIndex>=Config.Geometry.StationsCount)return false;
            break;
        case EAircraftDamageTargetType::Engine:
            if(Target.DomainIndex>=Config.EngineCount)return false;
            break;
        case EAircraftDamageTargetType::FuelTank:
            if(Target.DomainIndex>=Config.MassBalance.TanksCount)return false;
            break;
        case EAircraftDamageTargetType::LandingGear:
            if(Target.DomainIndex>=AircraftLimits::MaxGearWheels)return false;
            break;
        case EAircraftDamageTargetType::ControlSurface:
            if(Target.DomainIndex>=Config.Controls.ActuatorsCount||
                PhysicsState.bUsesArcadeControl)return false;
            if(Target.SurfaceMode==EAircraftSurfaceDamageMode::JamAtThreshold&&
                !Before.bJammed&&After.AppliedDamage>=Target.FailureThreshold)
            {
                After.bJammed=true;
                After.JammedAngleRadians=PhysicsState.Actuators[Target.DomainIndex].AngleRadians;
            }
            break;
        default:return false;
        }
        bLossTransition|=After.bSevered&&!Before.bSevered;
        if(After.bSevered && !Before.bSevered && Target.StructuralMassKg>0)
        {
            if(Config.MassBalance.Mode!=EAircraftMassMode::Dynamic)return false;
            bOutDiscreteMassLoss=true;
        }
        if(After.bSevered && Target.StructuralMassKg<=0 && !Target.bExplicitlyMassless)return false;
    }
    if(bLossTransition)Candidate.LossTransitionSequence=Applied.LossTransitionSequence+1;
    return true;
}
}

void FAircraftPhysicsAsync::OnPreSimulate_Internal()
{
    // ── 0.  ACQUIRE ───────────────────────────────────────────────────────────

    if(bRetired.load(std::memory_order_acquire))
    {
        if(GearSimulation)GearSimulation->DisableBrakeContacts();
        bPendingPublication=bPendingGearSolve=false;
#if WITH_DEV_AUTOMATION_TESTS
        BalanceTrace.bPending=false;
#endif
        return;
    }
    if(RigidParticle){BodyActivation={};BodyActivation.Capture(*RigidParticle);}
    const FAircraftAsyncInput* AsyncInput = GetConsumerInput_Internal();
    // Build into callback-owned storage retained through PostSolve. Chaos output storage is acquired only
    // when a configured cadence or acknowledgement requires publication.
    bPendingPublication = bPendingGearSolve = false;
    PendingOutput.Reset();
    PendingOutput.InternalTime = GetSimTime_Internal();
    FAircraftAsyncOutput& AsyncOutput = PendingOutput;

    if (!RigidParticle)
    {
        if (GearSimulation) GearSimulation->DisableBrakeContacts();
        AsyncOutput.NumericalFault=LatchedNumericalFault;
        AsyncOutput.SimulationEpoch=SimulationEpoch;
        AsyncOutput.SimulationStep=++SimulationStep;
        AsyncOutput.PublishedFieldMask=AircraftTelemetryFields::Flight;
        // Empty solvers may skip PostSolve. Preserve immediate invalidation.
        PublishPendingOutput_Internal();
        return;
    }

    // GetDeltaTime_Internal() returns the exact Chaos substep Dt for this call.
    // Critical: AsyncPhysicsTickActor fires once per game frame but
    // OnPreSimulate_Internal fires once per substep. With 2 substeps per frame,
    // game-frame Dt (16.7 ms) per substep would make throttle spool 2× too fast.
    const float Dt = static_cast<float>(GetDeltaTime_Internal());
    if (!FMath::IsFinite(Dt) || Dt < SMALL_NUMBER)
    {
        if (GearSimulation) GearSimulation->DisableBrakeContacts();
        return;
    }

    const FQuat ParticleQ(RigidParticle->GetR());
    if(ParticleQ.ContainsNaN() || !ParticleQ.IsNormalized() || FVector(RigidParticle->GetX()).ContainsNaN() ||
        FVector(RigidParticle->GetV()).ContainsNaN() || FVector(RigidParticle->GetW()).ContainsNaN() ||
        FVector(RigidParticle->CenterOfMass()).ContainsNaN() || FVector(RigidParticle->InvI()).ContainsNaN() ||
        FQuat(RigidParticle->RotationOfMass()).ContainsNaN() || !FQuat(RigidParticle->RotationOfMass()).IsNormalized() || !FMath::IsFinite(RigidParticle->M()) || !(RigidParticle->M()>0) || !FMath::IsFinite(RigidParticle->InvM()))
    {
        if(ActiveConfiguration.Revision==0 && AsyncInput && AsyncInput->bHasConfiguration &&
            (!ControlLawHost || ControlLawHost->GetBank().Revision==AsyncInput->FlightConfiguration_Internal.Revision) &&
            CanInstallAircraftConfiguration_Internal(SimulationEpoch,AsyncInput->SimulationEpoch,ActiveConfiguration,AsyncInput->FlightConfiguration_Internal))
            ActiveConfiguration=AsyncInput->FlightConfiguration_Internal; // Snapshot only: no domain/mass mutations on an invalid body.
        AsyncOutput.SimulationEpoch=SimulationEpoch;AsyncOutput.AppliedConfigurationRevision=ActiveConfiguration.Revision;
        AsyncOutput.SimulationStep=++SimulationStep;SimulationTimeSeconds+=Dt;AsyncOutput.SimulationTimeSeconds=SimulationTimeSeconds;
        BodyActivation.Failure=EAircraftActivationFailure::InvalidBody;
        RejectFlightStep_Internal(EAircraftNumericalFault::BodyState,Dt);return;
    }

    if(!PrepareAircraftBody_Internal(*RigidParticle,*static_cast<Chaos::FPBDRigidsSolver*>(GetSolver()),
        EAircraftActivationReason::Substep,BodyActivation))
    {
        AsyncOutput.SimulationEpoch=SimulationEpoch;AsyncOutput.AppliedConfigurationRevision=ActiveConfiguration.Revision;
        AsyncOutput.SimulationStep=++SimulationStep;SimulationTimeSeconds+=Dt;AsyncOutput.SimulationTimeSeconds=SimulationTimeSeconds;
        RejectFlightStep_Internal(EAircraftNumericalFault::BodyState,Dt);return;
    }

    // A latched callback cannot accept live configuration/domain changes. Only
    // recreation creates a fresh numerical state; native contacts remain active.
    if(LatchedNumericalFault!=EAircraftNumericalFault::None)
    {
        AsyncOutput.SimulationEpoch=SimulationEpoch;AsyncOutput.AppliedConfigurationRevision=ActiveConfiguration.Revision;
        AsyncOutput.SimulationStep=++SimulationStep;SimulationTimeSeconds+=Dt;AsyncOutput.SimulationTimeSeconds=SimulationTimeSeconds;
        if(AsyncInput && AsyncInput->SimulationEpoch==SimulationEpoch)
            OverspeedAcknowledgedSequence=FMath::Max(OverspeedAcknowledgedSequence,AsyncInput->OverspeedAcknowledgedSequence);
        RejectFlightStep_Internal(LatchedNumericalFault,Dt);return;
    }

    bool bConfigurationInstalled=false;
    if(AsyncInput && AsyncInput->SimulationEpoch==SimulationEpoch)
    {
        bConfigurationInstalled=InstallConfiguration_Internal(*AsyncInput);
        if(AsyncInput->InputSequence>LastInputSequence)
        {
            LastInputSequence=AsyncInput->InputSequence;
            LastInputTimeSeconds=SimulationTimeSeconds;
            LastControls=AsyncInput->RawAircraftInput_Internal;
            if(ControlLawHost && AsyncInput->ControlLawRevision_Internal==ActiveConfiguration.Revision &&
                AsyncInput->ControlLawLayout_Internal==ControlLawHost->GetBank().LayoutFingerprint &&
                ControlLawHost->SetSetpoints(AsyncInput->ControlLawSetpoints_Internal))
                LastControlLawRequest=AsyncInput->ControlLawRequest_Internal;
            LastTrimCommands=AsyncInput->TrimCommands_Internal;
            LastGroundControls=AsyncInput->GearControlSettings_Internal;
            LastGearCommand=AsyncInput->GearFBWCommand;
            LastEnvironment=AsyncInput->Environment_Internal;
            LastRequestedTelemetryMask=AsyncInput->RequestedTelemetryMask;
            bLastGearEnabled=AsyncInput->bGearSystemEnabled;
            bLastExternalGroundContact=AsyncInput->bExternalGroundContact;
#if WITH_DEV_AUTOMATION_TESTS
            BalanceTrace.bPublish=AsyncInput->bCaptureGroundBalance;
#endif
        }
    }
#if WITH_DEV_AUTOMATION_TESTS
    if(GearSimulation)GearSimulation->BeginBalanceCapture(BalanceTrace.IsEnabled());
#endif
    if (!ActiveConfiguration.Revision) return;

    const FAircraftPhysicsConfig& C = ActiveConfiguration;
    AsyncOutput.SimulationEpoch=SimulationEpoch;AsyncOutput.AppliedConfigurationRevision=C.Revision;
    AsyncOutput.SimulationStep=++SimulationStep;SimulationTimeSeconds+=Dt;
    AsyncOutput.SimulationTimeSeconds=SimulationTimeSeconds;
    if(AsyncInput && AsyncInput->SimulationEpoch==SimulationEpoch)
        OverspeedAcknowledgedSequence=FMath::Max(OverspeedAcknowledgedSequence,AsyncInput->OverspeedAcknowledgedSequence);
    if(LastEnvironment.WindOffsetWorldMps.ContainsNaN())
    {RejectFlightStep_Internal(EAircraftNumericalFault::Environment,Dt);return;}
    const float EffectiveGravityScale = C.Atmosphere.bApplyGravity ? FMath::Clamp(
        FMath::IsFinite(C.Atmosphere.GravityScale) ? C.Atmosphere.GravityScale : 1.0f,
        0.0f, 3.0f) : 0.0f;
    // Direction is independent of magnitude, preserving the configured
    // ground-reference convention even when gravity is intentionally disabled.
    const FVector GravityDirectionWorld(0.f, 0.f, -1.f);
    const float EffectiveGravityMagnitude_SI = JetPhysics::kGravity_SI * EffectiveGravityScale;
    const FVector GravityWorldMps2 = GravityDirectionWorld * EffectiveGravityMagnitude_SI;
    FVector CompletedStepSpecificForceWorldMps2;
    const bool bMeasuredSpecificForce = SpecificForceHistory.Sample(
        FVector(RigidParticle->GetV()) * JetPhysics::kCmToM,
        GravityWorldMps2, Dt,
        CompletedStepSpecificForceWorldMps2);

    // Apply the mass state produced by the preceding substep before any contact,
    // gravity, aerodynamic, or propulsion work for this one. Fuel consumption is
    // committed at the end of a force-producing step, so deferring its ordinary
    // mass update keeps every subsystem on one coherent rigid-body mass/COM for
    // the complete substep. Discrete detachments below remain immediate and
    // transactional because they change the structure itself.
    FAircraftMassProperties PendingMass;
    if(ComputeMassProperties_Internal(ActiveConfiguration,State.Damage,State.Fuel,PendingMass))
        ApplyMassProperties_Internal(*RigidParticle,ActiveConfiguration,PendingMass,State.Mass,false,Dt);

    if(AsyncInput && AsyncInput->Events_Internal.Damage.Count)
    {
        FAircraftDamageState Candidate;
        AsyncOutput.DamageReceipt=PrepareAircraftDamage_Internal(ActiveConfiguration.Damage,State.Damage,
            AsyncInput->Events_Internal.Damage,AsyncInput->SimulationEpoch,SimulationEpoch,ActiveConfiguration.Revision,Candidate);
        if(AsyncOutput.DamageReceipt.Result==EAircraftDamageTransactionResult::Prepared)
        {
            bool bDiscreteMassLoss=false;
            if(CanCommitPhysicalDamage(ActiveConfiguration,State.Damage,Candidate,State,bDiscreteMassLoss))
            {
                FAircraftFuelState CandidateFuel=State.Fuel;
                SynchronizeFuelDamage_Internal(ActiveConfiguration,Candidate,CandidateFuel);
                // A massless tank can still carry fuel. Its inventory is removed
                // transactionally, so the solver must shed that mass before this
                // substep's gear, gravity, aerodynamic and propulsion work.
                const bool bDetachedFuelMass=CandidateFuel.TotalDetachedFuelKg>State.Fuel.TotalDetachedFuelKg;
                if(bDetachedFuelMass && ActiveConfiguration.MassBalance.Mode!=EAircraftMassMode::Dynamic)
                    AsyncOutput.DamageReceipt.Result=EAircraftDamageTransactionResult::Unsupported;
                else
                {
                    bDiscreteMassLoss|=bDetachedFuelMass;
                    FAircraftMassProperties CandidateMass;
                    const bool bMassValid=ComputeMassProperties_Internal(ActiveConfiguration,Candidate,CandidateFuel,CandidateMass);
                    if(bMassValid && (!bDiscreteMassLoss || ApplyMassProperties_Internal(*RigidParticle,ActiveConfiguration,
                        CandidateMass,State.Mass,true,Dt)))
                    {
                        Candidate.AcknowledgedSequence=AsyncInput->Events_Internal.Damage.Sequence;
                        State.Fuel=CandidateFuel;State.Damage=Candidate;
                        AsyncOutput.DamageReceipt.Result=EAircraftDamageTransactionResult::Applied;
                    }
                    else AsyncOutput.DamageReceipt.Result=EAircraftDamageTransactionResult::ConsumerRejected;
                }
            }
            else AsyncOutput.DamageReceipt.Result=EAircraftDamageTransactionResult::Unsupported;
        }
    }
    if(AsyncInput && AsyncInput->FuelCommands_Internal.Count)
        ApplyFuelCommands_Internal(ActiveConfiguration,State.Damage,AsyncInput->FuelCommands_Internal,
            AsyncInput->SimulationEpoch,SimulationEpoch,State.Fuel,State.Mass,RigidParticle);
    SpecificForceHistory.RebaseVelocity(FVector(RigidParticle->GetV()) * JetPhysics::kCmToM);
    AsyncOutput.AppliedDamage=State.Damage;
    AsyncOutput.AcknowledgedDamageSequence=State.Damage.AcknowledgedSequence;
    const FAircraftInput& P = LastControls;
    FFlightAeroOutput& Out = AsyncOutput.AircraftSystemsOutput_Internal.FlightAeroOutput;
    FAircraftInput& CtrlOut = AsyncOutput.ResultAircraftInput;

    // ── 1.  INPUTS ────────────────────────────────────────────────────────────

    const float InPitch = AircraftGearMath::FiniteClamp(P.FlightControlInput.PitchInput, -1.f, 1.f, 0.f);
    const float InRoll = AircraftGearMath::FiniteClamp(P.FlightControlInput.RollInput, -1.f, 1.f, 0.f);
    const float InYaw = AircraftGearMath::FiniteClamp(P.FlightControlInput.YawInput, -1.f, 1.f, 0.f);
    float InFlap = AircraftGearMath::FiniteClamp(P.FlightControlInput.FlapInput, 0.f, 1.f, 0.f);
    float InAirbrake = AircraftGearMath::FiniteClamp(P.FlightControlInput.AirBrakeInput, 0.f, 1.f, 0.f);

    const bool bGearDown = !P.GroundControlInput.bGearRetractionInput;   // lever false = gear DOWN

    // Raw replicated intent is processed only here, inside the authoritative
    // callback. Applied state therefore advances once per real Chaos substep.
    const FGearControlSettings& GroundControl = LastGroundControls;
    const float RawSteering = AircraftGearMath::FiniteClamp(P.GroundControlInput.SteeringInput, -1.0f, 1.0f, 0.0f);
    // Shape intent immediately. ProcessSteering owns the only physical actuator slew.
    AppliedSteeringCommand = AircraftGearMath::SignedPower(
        RawSteering, GroundControl.SteeringResponseExponent);

    const float RawLeftBrake = AircraftGearMath::FiniteClamp(
        P.GroundControlInput.LeftChannelBrake, 0.0f, 1.0f, 0.0f);
    const float RawRightBrake = AircraftGearMath::FiniteClamp(
        P.GroundControlInput.RightChannelBrake, 0.0f, 1.0f, 0.0f);
    const float TargetLeftBrake = AircraftGearMath::BrakePressureTarget(
        RawLeftBrake, P.GroundControlInput.bParkingBrakeEngaged);
    const float TargetRightBrake = AircraftGearMath::BrakePressureTarget(
        RawRightBrake, P.GroundControlInput.bParkingBrakeEngaged);
    AppliedLeftBrakePressure = AircraftGearMath::RateLimitUnsignedInput(
        AppliedLeftBrakePressure, TargetLeftBrake, Dt,
        GroundControl.WheelBrakeApplicationRate, GroundControl.WheelBrakeReleaseRate);
    AppliedRightBrakePressure = AircraftGearMath::RateLimitUnsignedInput(
        AppliedRightBrakePressure, TargetRightBrake, Dt,
        GroundControl.WheelBrakeApplicationRate, GroundControl.WheelBrakeReleaseRate);

    CtrlOut=P;
    CtrlOut.EnginesNumber=C.EngineCount;
    CtrlOut.FlightControlInput.PitchInput = InPitch;
    CtrlOut.FlightControlInput.RollInput = InRoll;
    CtrlOut.FlightControlInput.YawInput = InYaw;
    CtrlOut.FlightControlInput.FlapInput = InFlap;
    CtrlOut.FlightControlInput.AirBrakeInput = InAirbrake;
    CtrlOut.GroundControlInput.bGearRetractionInput = P.GroundControlInput.bGearRetractionInput;
    CtrlOut.GroundControlInput.SteeringInput = AppliedSteeringCommand;
    CtrlOut.GroundControlInput.LeftChannelBrake = AppliedLeftBrakePressure;
    CtrlOut.GroundControlInput.RightChannelBrake = AppliedRightBrakePressure;
    CtrlOut.GroundControlInput.bParkingBrakeEngaged = P.GroundControlInput.bParkingBrakeEngaged;

    // ── LANDING GEAR WHEEL SIMULATION ─────────────────────────────────────
    const bool bGearSystemActive = bLastGearEnabled && GearSimulation.IsValid();
    if (GearSimulation.IsValid())
    {
        uint16 LostWheelMask=0;float GearAuthority[AircraftLimits::MaxGearWheels];
        for(float& Authority:GearAuthority)Authority=1.f;
        for(uint8 TargetIndex=0;TargetIndex<C.Damage.TargetCount;++TargetIndex)
        {
            const auto& Target=C.Damage.Targets[TargetIndex];
            if(Target.TargetType!=EAircraftDamageTargetType::LandingGear || Target.DomainIndex>=AircraftLimits::MaxGearWheels)continue;
            GearAuthority[Target.DomainIndex]=FMath::Min(GearAuthority[Target.DomainIndex],1.f-State.Damage.Targets[TargetIndex].AppliedDamage);
            if(State.Damage.Targets[TargetIndex].bSevered)LostWheelMask|=uint16(1u<<Target.DomainIndex);
        }
        GearSimulation->UpdateAppliedMassAndDamage(static_cast<float>(RigidParticle->M()),FVector(RigidParticle->CenterOfMass()),
            EffectiveGravityMagnitude_SI,LostWheelMask,GearAuthority,AircraftLimits::MaxGearWheels);
        if (GetSolver())
        {
            FGearFBWCommand GearFBWCommand = LastGearCommand;
            GearFBWCommand.bGearDownCommand = AircraftGearMath::ShouldSimulateGearForces(
                bGearSystemActive, GearFBWCommand.bGearDownCommand);
            GearFBWCommand.EffectiveGravityMagnitude = EffectiveGravityMagnitude_SI;
            GearFBWCommand.SteeringCommand = AppliedSteeringCommand;
            GearFBWCommand.LeftBrakeCommand = AppliedLeftBrakePressure;
            GearFBWCommand.RightBrakeCommand = AppliedRightBrakePressure;
            GearFBWCommand.bParkingBrakeCommand = P.GroundControlInput.bParkingBrakeEngaged;
            GearSimulation->Simulate(Dt, GearFBWCommand, RigidParticle, {static_cast<Chaos::FPBDRigidsSolver*>(GetSolver()), RigidParticle});
            bPendingGearSolve = true;
            // Contact/support state is available now for this substep's controls.
            GearSimulation->FillOutput(AsyncOutput.GearResultOutput_Internal);
        }
    }

    constexpr float FallbackContactGraceSeconds = 0.10f;
    const bool bFallbackGroundContact = AircraftGearMath::ResolveGroundContact(
        HasSupportingChaosContact(GravityDirectionWorld), bLastExternalGroundContact, Dt,
        FallbackContactGraceSeconds, FallbackGroundContactGraceRemaining);
    const AircraftGearMath::FGroundSupportState GroundSupport =
        AircraftGearMath::CombineWheelAndHullSupport(bGearSystemActive,
            AsyncOutput.GearResultOutput_Internal.bAnyWheelOnGround,
            AsyncOutput.GearResultOutput_Internal.GroundSupportRatio,
            bFallbackGroundContact);
    const bool bHasGroundContact = GroundSupport.bHasGroundContact;
    Out.bHasGroundContact = bHasGroundContact;
    const float GroundSupportRatio = GroundSupport.SupportRatio;
    const float TargetYawDamperScale =
        AircraftGearMath::FlightYawControllerScale(GroundSupportRatio);
    GroundYawDamperScale = AircraftGearMath::FiniteClamp(
        GroundYawDamperScale, 0.0f, 1.0f, 1.0f);

    // Hand yaw-rate damping between the flight controller and physical ground
    // reactions according to the expected static load share in clean contact.
    // Ground acquisition is quick; airborne restoration is deliberately slower
    // so a one-substep wheel bounce cannot inject a large opposing yaw torque.
    constexpr float GroundYawSuppressionRatePerSecond = 10.0f;
    constexpr float AirborneYawRestorationRatePerSecond = 4.0f;
    const float YawDamperBlendRate = TargetYawDamperScale < GroundYawDamperScale ?
        GroundYawSuppressionRatePerSecond : AirborneYawRestorationRatePerSecond;
    GroundYawDamperScale = FMath::FInterpConstantTo(
        GroundYawDamperScale, TargetYawDamperScale, Dt, YawDamperBlendRate);
    FAircraftSimpleStepScratch S;
    S.InPitch=InPitch;
    S.InRoll=InRoll;
    S.InYaw=InYaw;
    S.InFlap=InFlap;
    S.EffectiveGravityMagnitude_SI=EffectiveGravityMagnitude_SI;
    S.GroundYawDamperScale=GroundYawDamperScale;
    S.bGearDown=bGearDown;
    S.sPitch = ShapeInput_Internal(S.InPitch, C.Controls.PitchInputExponent);
    S.sRoll = ShapeInput_Internal(S.InRoll, C.Controls.RollInputExponent);
    S.sYaw = ShapeInput_Internal(S.InYaw, C.Controls.YawInputExponent);

    // ── 2.  RIGID BODY STATE ──────────────────────────────────────────────────

    S.Q = FQuat(RigidParticle->GetR());
    S.Pos_cm = FVector(RigidParticle->GetX());
    S.Vel_cm = FVector(RigidParticle->GetV());
    S.WorldOmega = FVector(RigidParticle->GetW());
    S.Mass_kg = static_cast<float>(RigidParticle->M());

    if (!FMath::IsFinite(S.Mass_kg) || !(S.Mass_kg > 0.f))
    {
        RejectFlightStep_Internal(EAircraftNumericalFault::BodyState,Dt);
        return;
    }

    S.Fwd = S.Q.GetForwardVector();
    S.Right = S.Q.GetRightVector();
    S.Up = S.Q.GetUpVector();
    S.LocalOmega = S.Q.UnrotateVector(S.WorldOmega);
    S.GroundVel_ms = S.Vel_cm * JetPhysics::kCmToM;
    S.GroundSpeed = static_cast<float>(S.GroundVel_ms.Size());

    FAircraftBodyState Body;
    Body.Orientation=S.Q;
    Body.PositionWorldM=S.Pos_cm*JetPhysics::kCmToM;
    Body.DatumWorldM=(S.Pos_cm+S.Q.RotateVector(C.DatumInBodyCm))*JetPhysics::kCmToM;
    Body.COMWorldM=FVector(Chaos::FParticleUtilitiesXR::GetCoMWorldPosition(RigidParticle))*JetPhysics::kCmToM;
    Body.COMDatumFRDM=AircraftPhysicsMath::PolarUEToFRD_Internal(
        (FVector(RigidParticle->CenterOfMass())-C.DatumInBodyCm)*JetPhysics::kCmToM);
    Body.VelocityWorldMps=S.GroundVel_ms;
    Body.AngularVelocityFRD=AircraftPhysicsMath::AxialUEToFRD_Internal(S.LocalOmega);
    Body.Mass.MassKg=S.Mass_kg;
    Body.Mass.COMDatumM=AircraftPhysicsMath::PolarUEToFRD_Internal(Body.COMDatumFRDM);

    const FAircraftStepContext Step{Dt,SimulationTimeSeconds,SimulationStep,C.Revision,0,double(GetSimTime_Internal())+Dt};
    const FAircraftSceneQueryContext QueryContext{static_cast<Chaos::FPBDRigidsSolver*>(GetSolver()),RigidParticle};
    FAircraftSurfaceQueryDiagnostics SurfaceQueries;
    FAircraftGroundSample CenterGround;
    QueryGroundSample_Internal(QueryContext,FlightGroundQueryFilter,Body.COMWorldM,
        C.Atmosphere.TerrainQueryDepthM,SimulationTimeSeconds,CenterGround,&SurfaceQueries.COMRaycasts);
    CenterGround=ResolveAircraftSurface_Internal(C.Atmosphere,Body.COMWorldM,SimulationTimeSeconds,CenterGround);
    CountAircraftSurface_Internal(CenterGround,SurfaceQueries);
    StepAtmosphere_Internal(Step,C.Atmosphere,C.Execution.bWind,LastEnvironment,Body,CenterGround,
        State.Dryden,S.AtmosphereField,S.AirData,nullptr,&C.Tables);
    if(S.AirData.RelativeVelocityWorldMps.ContainsNaN() || S.AirData.RelativeVelocityFRD.ContainsNaN() ||
        S.AtmosphereField.BaseVelocityWorldMps.ContainsNaN() || !FMath::IsFinite(S.AirData.TAS) ||
        !FMath::IsFinite(S.AirData.CAS) || !FMath::IsFinite(S.AirData.EAS) || !FMath::IsFinite(S.AirData.DynamicPressure) ||
        !FMath::IsFinite(S.AirData.Density) || !FMath::IsFinite(S.AirData.Mach) ||
        !FMath::IsFinite(S.AirData.AlphaRadians) || !FMath::IsFinite(S.AirData.BetaRadians))
    {RejectFlightStep_Internal(EAircraftNumericalFault::AirData,Dt);return;}
    FAircraftForceMoment OverspeedLoads;
    StepOverspeed_Internal(Step,C,S.AirData,State,OverspeedLoads);
    if(!FMath::IsFinite(State.Overspeed.LimitRatio) || !FMath::IsFinite(State.Overspeed.BuffetAmplitude))
    {RejectFlightStep_Internal(EAircraftNumericalFault::AirData,Dt);return;}
    S.Vel_ms=S.AirData.RelativeVelocityWorldMps;
    S.LocalVel=S.Q.UnrotateVector(S.Vel_ms);
    S.Airspeed=S.AirData.TAS;
    S.bMoving=S.Airspeed>JetPhysics::kMinSpeed_ms;
    S.Alt_m=S.AirData.GeometricAltitudeM;
    S.GeopotentialAlt_m=S.AirData.GeopotentialAltitudeM;
    S.AGL_m=S.AirData.AGLM;
    S.bGroundSampleValid=S.AirData.Has(EAircraftAirDataField::SurfaceAGL);

    if (bMeasuredSpecificForce)
        State.LastNormalLoadG = static_cast<float>(FVector::DotProduct(
            CompletedStepSpecificForceWorldMps2, S.Up) / JetPhysics::kGravity_SI);

    EvaluateSimpleAtmosphere_Internal(C, Dt, State, S, Out);

    // ── 5. CONTROL SENSORS / FCS / ACTUATORS ─────────────────────────────────
    // Feedback is causal: normal load and propulsion asymmetry are the completed
    // preceding-step values. The FCS samples deterministically; actuators integrate
    // every Chaos step from held commands.
    FAircraftControlSensorState ControlSensors;
    ControlSensors.AirData=S.AirData;ControlSensors.AngularVelocityFRD=Body.AngularVelocityFRD;
    ControlSensors.PreviousNormalLoadG=State.LastNormalLoadG;
    ControlSensors.GroundSupportRatio=GroundSupportRatio;ControlSensors.GroundYawDamperScale=GroundYawDamperScale;
    ControlSensors.PreviousPropulsionYawMomentNm=State.LastPropulsionYawMomentNm;
    ControlSensors.bHasGroundContact=bHasGroundContact;
    FAircraftControlStepResult ControlResult;
    FAircraftControlDiagnostics* ControlDiagnostics=nullptr;
#if WITH_DEV_AUTOMATION_TESTS
    if(BalanceTrace.IsEnabled())
    {
        BalanceTrace.Pending={};
        BalanceTrace.Pending.ActuatorPropwash=State.LastPropwash;
        for(uint8 I=0;I<C.Controls.ActuatorsCount;++I)
            BalanceTrace.Pending.PriorActuatorAngles[I]=State.Actuators[I].AngleRadians;
        ControlDiagnostics=&BalanceTrace.LastController;
    }
#endif
    StepPilotTrim_Internal(Step.DtSeconds,C.Controls,LastTrimCommands,State.PilotTrim);
    CtrlOut.FlightControlInput.Trim=State.PilotTrim.Accepted;
    if(ControlLawHost)
    {
        FAircraftControlLawSampleContext Samples;
        Samples.PilotAgeSeconds=FMath::Max(0.0,SimulationTimeSeconds-LastInputTimeSeconds);
        Samples.bHasCompletedSolve=bMeasuredSpecificForce;Samples.CompletedSolveAgeSeconds=Dt;
        if(bMeasuredSpecificForce)Samples.SpecificForceFRDMps2=AircraftPhysicsMath::PolarUEToFRD_Internal(
            S.Q.UnrotateVector(CompletedStepSpecificForceWorldMps2));
        const auto LawInput=MakeAircraftControlLawInput_Internal(Step,C,P,Body,ControlSensors,State,Samples);
        LastControlLawObservation=LawInput;bHasControlLawObservation=true;
        FAircraftInput LawCommands;
        if(!StepAircraftControlLaw_Internal(*ControlLawHost,LawInput,LastControlLawRequest,C,P,State,
            ControlResult,LawCommands,ControlDiagnostics))
        {RejectFlightStep_Internal(EAircraftNumericalFault::FlightLoads,Dt);return;}
        InFlap=LawCommands.FlightControlInput.FlapInput;InAirbrake=LawCommands.FlightControlInput.AirBrakeInput;
        for(uint8 I=0;I<C.EngineCount;++I)
        {
            CtrlOut.EngineCommandInput[I].Throttle=LawCommands.EngineCommandInput[I].Throttle;
            CtrlOut.EngineCommandInput[I].ThrustVectorPitch=LawCommands.EngineCommandInput[I].ThrustVectorPitch;
            CtrlOut.EngineCommandInput[I].ThrustVectorYaw=LawCommands.EngineCommandInput[I].ThrustVectorYaw;
        }
    }
#if WITH_DEV_AUTOMATION_TESTS
    else StepFlightControls_Internal(Step,C,CtrlOut.FlightControlInput,Body,ControlSensors,State.Damage,State,ControlResult,ControlDiagnostics);
#else
    else {RejectFlightStep_Internal(EAircraftNumericalFault::FlightLoads,Dt);return;}
#endif
    // Every device advances once, after provider ownership resolution.
    S.InFlap=StepFlapActuator_Internal(Step,C,InFlap,State);
    CtrlOut.FlightControlInput.FlapInput=S.InFlap;
    S.InAirbrake=C.Aerodynamics.DevicesCount==0?StepAirbrakeActuator_Internal(Step,C,InAirbrake,State):0.f;
    CtrlOut.FlightControlInput.AirBrakeInput=S.InAirbrake;
    if(!ControlResult.bUseArcadeLoads)
        StepActuators_Internal(Step,C,Body,S.AtmosphereField,S.AirData,State.Damage,
            ControlResult.SurfaceCommands,State,ControlResult.Surfaces);
    ControlResult.Surfaces.FlapFraction=S.InFlap;ControlResult.Surfaces.AirbrakeFraction=S.InAirbrake;
    if(C.Aerodynamics.DevicesCount>0)
    {
        S.InAirbrake=StepAeroDevices_Internal(Step,C,InAirbrake,float(State.ControllerCommand.X),State,ControlResult.Surfaces);
        CtrlOut.FlightControlInput.AirBrakeInput=S.InAirbrake;
    }
    ControlResult.Surfaces.bGearDown=S.bGearDown;

    // ── 6.  PROPULSION / FUEL ─────────────────────────────────────────────────

    FAircraftEngineCommands EngineCommands;
    const FAircraftInput LawResolved=CtrlOut;
    ResolveEngineCommands_Internal(C, CtrlOut.EngineCommandInput, EngineCommands);
    ApplyEngineAutothrottle_Internal(ControlResult.AutothrottleMinimum,State,EngineCommands);
    for (uint8 I = 0; I < C.EngineCount; ++I)
    {
        auto& Applied = CtrlOut.EngineCommandInput[I];
        Applied = LawResolved.EngineCommandInput[I].Sanitized();
        Applied.Throttle = EngineCommands.Engines[I].Throttle;
    }
    const FAircraftPropulsionEnvironment PropulsionEnvironment{bHasGroundContact};
    FAircraftFuelDemand FuelDemand;
    PreparePropulsionFuelDemand_Internal(Step,C,S.AirData,EngineCommands,State.Damage,State,FuelDemand,PropulsionEnvironment);
    for(uint8 I=0;I<FuelDemand.Count;++I)if(!FMath::IsFinite(FuelDemand.RequestedKgPerSecond[I]))
    {RejectFlightStep_Internal(EAircraftNumericalFault::FlightLoads,Dt);return;}
    FAircraftFuelAllocation FuelAllocation;
    AllocateFuel_Internal(Step, C, P.FuelCommandInput, FuelDemand, State.Damage, State.Fuel, FuelAllocation);
    FAircraftForceMoment PropulsionLoads;
    FAircraftPropwashField Propwash;
    FAircraftPropulsionDiagnostics* PropulsionDiagnostics=nullptr;
#if WITH_DEV_AUTOMATION_TESTS
    if(BalanceTrace.IsEnabled())PropulsionDiagnostics=&BalanceTrace.Pending.PropulsionTerms;
#endif
    StepPropulsion_Internal(Step,C,Body,S.AirData,EngineCommands,FuelAllocation,State.Damage,State,PropulsionLoads,Propwash,PropulsionEnvironment,PropulsionDiagnostics);
    State.LastPropwash=Propwash;
    float ActualFuelFlow[AircraftLimits::MaxEngines]{};
    for(uint8 I=0;I<C.EngineCount;++I)ActualFuelFlow[I]=State.Engines[I].FuelFlowKgPerSecond;
    CommitFuel_Internal(Step, C, P.FuelCommandInput, FuelAllocation, ActualFuelFlow, State.Damage, State.Fuel);

    S.ThrustForce_UE=AircraftPhysicsMath::ForceFRDToWorldChaos_Internal(S.Q,PropulsionLoads.ForceBodyN);
    S.Thrust_N=FVector::DotProduct(PropulsionLoads.ForceBodyN,FVector::ForwardVector);

    FAircraftForceMoment StationLoads,PhysicalControlLoads;
    const uint32 RequestedStationTelemetryMask=C.Execution.bLumpedAero?
        (LastRequestedTelemetryMask&~AircraftTelemetryFields::Diagnostics):LastRequestedTelemetryMask;
    bool bCaptureStationDiagnostics=
        (RequestedStationTelemetryMask&AircraftTelemetryFields::Diagnostics)!=0 &&
        State.DiagnosticElapsed+Dt+1.e-9>=C.Telemetry.DiagnosticPeriodSeconds;
#if WITH_DEV_AUTOMATION_TESTS
    bCaptureStationDiagnostics|=BalanceTrace.IsEnabled();
#endif
    FAircraftAeroDiagnostics StationDiagnostics;
    FAircraftForceMoment LumpedDeviceLoads;
    if(C.Execution.bLumpedAero)
    {
        EvaluateLumpedAerodynamics_Internal(C, Dt, State, S, Out);
        if(!ControlResult.bUseArcadeLoads)
            EvaluateLumpedPhysicalControlLoads_Internal(C,S.AirData,ControlResult.Surfaces,PhysicalControlLoads);
        FAircraftAeroDeviceEffects DeviceEffects;
        EvaluateAeroDeviceEffects_Internal(C,Body,S.AtmosphereField,S.AirData,ControlResult.Surfaces,Propwash,State.Damage,DeviceEffects);
        LumpedDeviceLoads=DeviceEffects.Loads;
        S.DragForce_UE+=AircraftPhysicsMath::ForceFRDToWorldChaos_Internal(S.Q,LumpedDeviceLoads.ForceBodyN);
    }
    else
    {
        FAircraftGroundSamples StationGround;
        SampleAircraftWingGround_Internal(QueryContext,FlightGroundQueryFilter,C,Body,SimulationTimeSeconds,
            WingGroundCache,StationGround,SurfaceQueries);
        // In arcade mode the surface record is empty, so stations receive no primary-axis
        // incidence and the direct-torque controller remains the sole control owner.
        EvaluateAerodynamics_Internal(Step,C,Body,S.AtmosphereField,S.AirData,ControlResult.Surfaces,Propwash,StationGround,
            State.Damage,State,StationLoads,bCaptureStationDiagnostics?&StationDiagnostics:nullptr);
        S.LiftForce_UE=AircraftPhysicsMath::ForceFRDToWorldChaos_Internal(S.Q,StationLoads.ForceBodyN);
        S.DragForce_UE=FVector::ZeroVector;
        S.SideForce_UE=FVector::ZeroVector;
        S.bIsStalled=State.StallIntensity>0.5f;
    }

    // ── 10. GRAVITY ───────────────────────────────────────────────────────────

    S.GravForce_UE = GravityWorldMps2 * (JetPhysics::kMToCm * S.Mass_kg);

    // ── 11. G-FORCE (completed Chaos solve, gravity excluded) ────────────────
    // The first substep has no completed solve to observe; seed it from this
    // substep's flight-applied force until a real acceleration sample exists.

    const FVector PhysicalControlForceUE=AircraftPhysicsMath::ForceFRDToWorldChaos_Internal(S.Q,PhysicalControlLoads.ForceBodyN);
    S.AeroThrust_N = (S.ThrustForce_UE + S.LiftForce_UE + S.DragForce_UE
        + S.SideForce_UE + PhysicalControlForceUE) * JetPhysics::kCmToM;

    const FVector SpecificForceWorldMps2 = bMeasuredSpecificForce ?
        CompletedStepSpecificForceWorldMps2 : S.AeroThrust_N / S.Mass_kg;
    Out.GForce_Axial = static_cast<float>(FVector::DotProduct(SpecificForceWorldMps2, S.Up) / JetPhysics::kGravity_SI);
    Out.GForce_Lateral = static_cast<float>(FVector::DotProduct(SpecificForceWorldMps2, S.Right) / JetPhysics::kGravity_SI);
    Out.GForce_Longitudinal = static_cast<float>(FVector::DotProduct(SpecificForceWorldMps2, S.Fwd) / JetPhysics::kGravity_SI);
    Out.GForce_Total = static_cast<float>(SpecificForceWorldMps2.Size() / JetPhysics::kGravity_SI);

    if(C.Execution.bLumpedAero)
    {
        const FVector AppliedI=State.Mass.Applied.bValid?State.Mass.Applied.InertiaDiagonalKgM2:
            FVector(C.MassBalance.MomentOfInertia_Roll,C.MassBalance.MomentOfInertia_Pitch,C.MassBalance.MomentOfInertia_Yaw);
        S.Ixx_UE=AppliedI.X*JetPhysics::kMoItoUE;S.Iyy_UE=AppliedI.Y*JetPhysics::kMoItoUE;S.Izz_UE=AppliedI.Z*JetPhysics::kMoItoUE;
        S.RAuth=1.f;S.CtrlTorque_Local=FVector::ZeroVector;
        EvaluateSimpleAeroMoments_Internal(C, Dt, State, S, Out, ControlResult.bUseArcadeLoads);
    }

    // ── 19. TOTAL TORQUE → WORLD SPACE ───────────────────────────────────────

    S.TotalTorque_World = S.Q.RotateVector(
        S.CtrlTorque_Local + S.AeroDampTorque_Local + S.StabTorque_Local
        + S.AssistTorque_Local + S.AirbrakeFlapTorque_Local + S.StallTorque_Local);
    if(ControlResult.bUseArcadeLoads)
        S.TotalTorque_World+=AircraftPhysicsMath::MomentFRDToWorldChaos_Internal(S.Q,ControlResult.ArcadeLoads.MomentBodyNm);
    else
        S.TotalTorque_World+=AircraftPhysicsMath::MomentFRDToWorldChaos_Internal(S.Q,PhysicalControlLoads.MomentBodyNm);
    if(!C.Execution.bLumpedAero)
        S.TotalTorque_World+=AircraftPhysicsMath::MomentFRDToWorldChaos_Internal(S.Q,StationLoads.MomentBodyNm);
    S.TotalTorque_World+=AircraftPhysicsMath::MomentFRDToWorldChaos_Internal(S.Q,LumpedDeviceLoads.MomentBodyNm);
    S.TotalTorque_World+=AircraftPhysicsMath::MomentFRDToWorldChaos_Internal(S.Q,PropulsionLoads.MomentBodyNm);
    S.TotalTorque_World+=AircraftPhysicsMath::MomentFRDToWorldChaos_Internal(S.Q,OverspeedLoads.MomentBodyNm);

    // ── 20. TOTAL FORCE ───────────────────────────────────────────────────────
    // Structural G limits constrain requested control authority, not the
    // physical aerodynamic force or its accompanying moments.
    S.AeroOnly_UE = S.ThrustForce_UE + S.LiftForce_UE + S.DragForce_UE
        + S.SideForce_UE + PhysicalControlForceUE;
    S.TotalForce_UE = S.AeroOnly_UE + S.GravForce_UE;

    // ── 21. APPLY TO RIGID PARTICLE ───────────────────────────────────────────
    //  AddForce / AddTorque — Chaos additive acceleration API.
    //  Accumulates with contacts/constraints. bInvalidate=false: Chaos syncs at substep end.

    FAircraftBodyActivation LoadActivation;
    const bool bLoadsApplied=ApplyAircraftFlightLoads_Internal(*RigidParticle,S.TotalForce_UE,S.TotalTorque_World,
        *static_cast<Chaos::FPBDRigidsSolver*>(GetSolver()),&LoadActivation);
    BodyActivation.Merge(LoadActivation);
    if(!bLoadsApplied){RejectFlightStep_Internal(EAircraftNumericalFault::FlightLoads,Dt);return;}
#if WITH_DEV_AUTOMATION_TESTS
    if(BalanceTrace.IsEnabled())
    {
        auto& D=BalanceTrace.Pending;
        D.Activation=BodyActivation;D.bSolveObserved=false;
        D.Epoch=SimulationEpoch;D.Revision=C.Revision;D.Step=SimulationStep;D.InputSequence=LastInputSequence;
        D.Time=SimulationTimeSeconds;D.Dt=Dt;D.PreQ=S.Q;D.PreW=S.WorldOmega;D.PreV=S.GroundVel_ms;
        D.PreCOM=Body.COMWorldM;D.COMDatumFRDM=Body.COMDatumFRDM;
        D.PrincipalKgM2=FVector(RigidParticle->I())*.0001;
        D.MassOrientation=FQuat(RigidParticle->RotationOfMass());D.MassKg=RigidParticle->M();
        D.bGyroEnabled=RigidParticle->GyroscopicTorqueEnabled();
        D.EngineCount=C.EngineCount;D.Air=S.AirData;D.RawInput=P;D.Input=CtrlOut;D.Aero=StationLoads;D.Propulsion=PropulsionLoads;
        for(uint8 I=0;I<C.EngineCount;++I)
        {
            D.EngineFuelFlow[I]=State.Engines[I].FuelFlowKgPerSecond;D.EnginePowerW[I]=State.Engines[I].ShaftPowerW;
            D.CrankRPM[I]=State.Engines[I].CrankshaftRadiansPerSecond*30.f/UE_PI;
            D.PropellerRPM[I]=State.Engines[I].PropellerRadiansPerSecond*30.f/UE_PI;
        }
        D.Stations=StationDiagnostics;D.Controller=BalanceTrace.LastController;
        D.Surfaces=ControlResult.Surfaces;D.Command=State.ControllerCommand;D.Integral=State.ControllerIntegral;D.bContact=bHasGroundContact;
        D.Targets=ControlResult.SurfaceCommands;
        for(uint8 I=0;I<C.Controls.ActuatorsCount;++I)D.Actuators[I]=State.Actuators[I];
        D.Total.ForceBodyN=AircraftPhysicsMath::PolarUEToFRD_Internal(S.Q.UnrotateVector(S.TotalForce_UE))*.01;
        D.Total.MomentBodyNm=AircraftPhysicsMath::AxialUEToFRD_Internal(S.Q.UnrotateVector(S.TotalTorque_World))*.0001;
        BalanceTrace.bPending=true;
    }
#endif
    State.LastNormalLoadG=Out.GForce_Axial;

    // ── 22. OUTPUT ────────────────────────────────────────────────────────────

    auto& Packet=AsyncOutput.AircraftSystemsOutput_Internal;
    Packet.Overspeed=State.Overspeed;
    bool bLawEvent=false;
    if(ControlLawHost)
    {
        const auto& Status=ControlLawHost->GetStatus();const auto& Published=LastPublishedControlLawStatus;
        bLawEvent=Status.TransitionSequence!=Published.TransitionSequence || Status.LastRequestSequence!=Published.LastRequestSequence ||
            Status.Fault!=Published.Fault || Status.LastRejection!=Published.LastRejection || Status.bFaultLatched!=Published.bFaultLatched;
    }
    AsyncOutput.PublishedFieldMask=StepAircraftPublication_Internal(C.Telemetry,State,Dt,
        RequestedStationTelemetryMask,bConfigurationInstalled,
        AsyncOutput.DamageReceipt.Result!=EAircraftDamageTransactionResult::None || bLawEvent);
    // Every force, state update and publication clock has advanced. Avoid
    // telemetry-only tensor reconstruction and packet filling on silent steps.
    if(AsyncOutput.PublishedFieldMask==0
#if WITH_DEV_AUTOMATION_TESTS
        && !BalanceTrace.bPublish
#endif
        )return;
    FAircraftMassProperties UpdatedMass;
    ComputeMassProperties_Internal(C,State.Damage,State.Fuel,UpdatedMass);
    if((AsyncOutput.PublishedFieldMask&AircraftTelemetryFields::EngineSurface)!=0)
        WriteEngineTelemetry_Internal(C,State,Packet);
    if((AsyncOutput.PublishedFieldMask&AircraftTelemetryFields::Diagnostics)!=0)
    {
        Packet.AeroDiagnostics=StationDiagnostics;
        Packet.SurfaceQueries=SurfaceQueries;
    }
    WriteControlTelemetry_Internal(C,ControlSensors,State,Packet,
        (AsyncOutput.PublishedFieldMask&AircraftTelemetryFields::EngineSurface)!=0);
    if((AsyncOutput.PublishedFieldMask&AircraftTelemetryFields::EngineSurface)!=0)
        WriteAeroDeviceTelemetry_Internal(C,State,Packet);
    Packet.MassBalance.ValidFields=0x1fff; // All thirteen merged mass fields are populated.
    Packet.MassBalance.TotalMassKg=UpdatedMass.bValid?UpdatedMass.MassKg:State.Mass.Applied.MassKg;
    Packet.MassBalance.SimulatedMassKg=S.Mass_kg;
    Packet.MassBalance.FuelMassKg=TotalFuelMass_Internal(C.MassBalance,State.Fuel);
    Packet.MassBalance.CenterOfMassDatum_m=State.Mass.Applied.COMDatumM;
    Packet.MassBalance.CenterOfMassLocal_cm=FVector(RigidParticle->CenterOfMass());
    Packet.MassBalance.PrincipalInertia_kgm2=FVector(RigidParticle->I()) / JetPhysics::kMoItoUE;
    Packet.MassBalance.InertiaOffDiagonal_kgm2=State.Mass.Applied.InertiaOffDiagonalKgM2;
    Packet.MassBalance.PrincipalOrientation=State.Mass.Applied.PrincipalOrientation;
    Packet.MassBalance.EffectiveGravity_mps2=S.EffectiveGravityMagnitude_SI;
    Packet.MassBalance.TotalGravityLoad_N=S.Mass_kg*S.EffectiveGravityMagnitude_SI;
    Packet.MassBalance.LeakedFuelKg=State.Fuel.TotalLeakedKg;
    Packet.MassBalance.DetachedFuelKg=State.Fuel.TotalDetachedFuelKg;
    Packet.MassBalance.bMassApplicationFault=State.Mass.bFault;
    AsyncOutput.bValid=true;
    Out.TrueAirspeedMps = S.AirData.TAS;
    Out.EquivalentAirspeedMps = S.AirData.EAS;
    Out.CalibratedAirspeedMps = S.AirData.CAS;
    Out.GroundSpeedMps = S.AirData.GroundSpeed;
    Out.CurrentMach = S.TrueMach;
    Out.DynPressure = S.q;
    Out.AirDensity = S.Rho;
    Out.StaticPressurePa = S.AirData.PressurePa;
    Out.StaticTemperatureK = S.AirData.TemperatureK;
    Out.SpeedOfSoundMps = S.AirData.SoundSpeed;
    Out.AoA_Degrees = S.AoA_deg;
    Out.SideslipAngle_Degrees = FMath::RadiansToDegrees(S.Beta_rad);
    Out.Altitude_m = S.Alt_m;
    Out.GeopotentialAltitudeM = S.GeopotentialAlt_m;
    Out.HeightAboveSurfaceM=S.AirData.AGLM;
    Out.SurfaceHeightLowerBoundM=S.AirData.SurfaceHeightLowerBoundM;
    Out.SurfaceReference=S.AirData.SurfaceReference;
    Out.WindVelocityWorldMps=S.AtmosphereField.BaseVelocityWorldMps;
    Out.bAtmosphereOutOfRange = S.AirData.Has(EAircraftAirDataField::OutOfRange);
    // Lumped stall state also drives forces/buffet: qualify publication only.
    // Station intensity was qualified against each station's local flow.
    const bool bStallFlowValid=!C.Execution.bLumpedAero||HasMeaningfulStallFlow_Internal(S.q);
    Out.bIsStalled = bStallFlowValid&&S.bIsStalled;
    Out.StallIntensity = bStallFlowValid?State.StallIntensity:0.f;
    Out.BodyYawRateDegreesPerSecond = FMath::RadiansToDegrees(S.LocalOmega.Z);
    Out.GroundYawDamperScale = S.GroundYawDamperScale;

    Packet.Damage.bValid=C.Damage.bSupportSurfacesDamage;
    Packet.Damage.SimulationEpoch=SimulationEpoch;Packet.Damage.ConfigurationRevision=C.Revision;
    Packet.Damage.AcknowledgedSequence=State.Damage.AcknowledgedSequence;
    Packet.Damage.LossTransitionSequence=State.Damage.LossTransitionSequence;
    Packet.Damage.TargetCount=C.Damage.TargetCount;
    for(uint8 I=0;I<C.Damage.TargetCount;++I)
    {
        Packet.Damage.AppliedSeverity[I]=State.Damage.Targets[I].AppliedDamage;
        Packet.Damage.AppliedStatus[I]=(State.Damage.Targets[I].bJammed?1u:0u)|(State.Damage.Targets[I].bSevered?2u:0u);
        if(!State.Damage.Targets[I].bSevered)continue;
        const auto& Target=C.Damage.Targets[I];
        const int32 Bit=Target.DomainIndex<32 ? int32(1u<<Target.DomainIndex) : 0;
        switch(Target.TargetType)
        {
        case EAircraftDamageTargetType::AeroStation: Packet.Damage.SeveredAeroStationMask|=Bit; break;
        case EAircraftDamageTargetType::ControlSurface: Packet.Damage.LostControlSurfaceMask|=Bit; break;
        case EAircraftDamageTargetType::Engine: Packet.Damage.DetachedEngineMask|=Bit; break;
        case EAircraftDamageTargetType::FuelTank: Packet.Damage.LostFuelTankMask|=Bit; break;
        case EAircraftDamageTargetType::LandingGear: Packet.Damage.LostLandingGearMask|=Bit; break;
        default: break;
        }
    }

    // Publication cadence never changes integration cadence. Event/configuration
    // acknowledgements force a compact fresh snapshot so GT retransmit can stop.
    bPendingPublication = AsyncOutput.PublishedFieldMask != 0;
#if WITH_DEV_AUTOMATION_TESTS
    bPendingPublication |= BalanceTrace.bPublish;
#endif
}

void FAircraftPhysicsAsync::OnPostSolve_Internal()
{
    if(bRetired.load(std::memory_order_acquire))
    {
        bPendingPublication=bPendingGearSolve=false;
#if WITH_DEV_AUTOMATION_TESTS
        BalanceTrace.bPending=false;
#endif
        return;
    }
    if(bPendingGearSolve && GearSimulation)GearSimulation->FinalizeSimulation(float(GetDeltaTime_Internal()));
#if WITH_DEV_AUTOMATION_TESTS
    if(BalanceTrace.bPending && RigidParticle)
    {
        // PostSolve exposes solved predicted Q; committed R still denotes the presolve pose.
        auto& D=BalanceTrace.Pending;D.bSolveObserved=true;D.PostObjectState=uint8(RigidParticle->ObjectState());D.PostSleepPolicy=uint8(RigidParticle->SleepType());D.PostQ=FQuat(RigidParticle->GetQ());
        D.PostW=FVector(RigidParticle->GetW());D.PostV=FVector(RigidParticle->GetV())*.01;
        D.PostCOM=(FVector(RigidParticle->GetP())+D.PostQ.RotateVector(FVector(RigidParticle->CenterOfMass())))*.01;
        if(GearSimulation)GearSimulation->CaptureBalance(D.Ground,FTransform(FQuat(RigidParticle->GetR()),FVector(RigidParticle->GetX())));
        D.Ground.PreviousStep=BalanceTrace.Previous.PreviousStep;
        D.Ground.bPreviousValid=BalanceTrace.Previous.bPreviousValid;
        D.Ground.PreviousPostCOM=BalanceTrace.Previous.PreviousPostCOM;
        D.Ground.PreviousPostQ=BalanceTrace.Previous.PreviousPostQ;
        D.Ground.PreviousPostV=BalanceTrace.Previous.PreviousPostV;
        D.Ground.PreviousPostW=BalanceTrace.Previous.PreviousPostW;
        BalanceTrace.Previous.PreviousStep=D.Step;BalanceTrace.Previous.bPreviousValid=true;
        BalanceTrace.Previous.PreviousPostCOM=D.PostCOM;BalanceTrace.Previous.PreviousPostQ=D.PostQ;
        BalanceTrace.Previous.PreviousPostV=D.PostV;BalanceTrace.Previous.PreviousPostW=D.PostW;
        RigidParticle->ParticleCollisions().VisitConstCollisions([&](const Chaos::FPBDCollisionConstraint& C)
        {
            if(D.Ground.HullConstraints++>=FAircraftGroundBalance::MaxHullPoints)
            {++D.Ground.HullOverflow;return Chaos::ECollisionVisitorResult::Stop;}
            const bool First=C.GetParticle0()==RigidParticle;
            if(!First && C.GetParticle1()!=RigidParticle)return Chaos::ECollisionVisitorResult::Continue;
            const double Sign=First?1.:-1.;
            // GetNetLinearImpulse reports manifold velocity impulses. The solver's
            // accumulated result also includes pushout/Dt and CCD impulse.
            if(!C.GetIsProbe())D.Ground.HullNetImpulseNs+=FVector(C.AccumulatedImpulse)*(Sign*.01);
            for(int32 I=0;I<C.NumManifoldPoints();++I)
            {
                if(!C.IsManifoldPointActive(I))continue;
                if(D.Ground.HullCount>=FAircraftGroundBalance::MaxHullPoints){++D.Ground.HullOverflow;return Chaos::ECollisionVisitorResult::Stop;}
                auto& H=D.Ground.Hull[D.Ground.HullCount++];const auto& R=C.GetManifoldPointResult(I);
                const auto& Point=C.GetManifoldPoint(I).ContactPoint;
                H.OtherParticle=(First?C.GetParticle1():C.GetParticle0())->UniqueIdx().Idx;
                H.PointWorldM=FVector(C.GetShapeWorldTransform(First?0:1).TransformPosition(Chaos::FVec3(Point.ShapeContactPoints[First?0:1])))*.01;
                H.Normal=FVector(C.GetShapeWorldTransform1().TransformVector(Chaos::FVec3(Point.ShapeContactNormal)))*Sign;
                H.bProbe=C.GetIsProbe();H.bValid=R.bIsValid;H.bSupporting=AircraftGearMath::IsSupportingContactNormal(H.Normal,FVector::UpVector);
                if(H.bValid && !H.bProbe)
                {
                    H.PushOutImpulseNs=FVector(R.NetPushOut)*(Sign*.01/D.Dt);H.VelocityImpulseNs=FVector(R.NetImpulse)*(Sign*.01);
                    H.AngularImpulseNms=FVector::CrossProduct(H.PointWorldM-D.PostCOM,H.PushOutImpulseNs+H.VelocityImpulseNs);
                }
            }
            return Chaos::ECollisionVisitorResult::Continue;
        });
        if(BalanceTrace.bEnabled)
        {
            if(BalanceTrace.Count<FAircraftFlightBalanceTrace::Capacity)BalanceTrace.Samples[BalanceTrace.Count++]=D;
            else ++BalanceTrace.Overflow;
        }
        if(BalanceTrace.bPublish){PendingOutput.GroundBalance=D;PendingOutput.bHasGroundBalance=true;}
        BalanceTrace.bPending=false;
    }
#endif
    if (bPendingGearSolve && GearSimulation)
    {
        GearSimulation->FillOutput(PendingOutput.GearResultOutput_Internal);
    }
    if (bPendingPublication) PublishPendingOutput_Internal();
    bPendingGearSolve = bPendingPublication = false;
}

void FAircraftPhysicsAsync::PublishPendingOutput_Internal()
{
    if(ControlLawHost)
    {
        auto& P=PendingOutput.ControlLawPublication;const auto& Bank=ControlLawHost->GetBank();
        P.bPresent=true;P.Revision=Bank.Revision;P.LayoutFingerprint=Bank.LayoutFingerprint;
        P.DefaultSlot=Bank.DefaultSlot;P.FallbackSlot=Bank.FallbackSlot;
        P.Status=ControlLawHost->GetStatus();P.Command=ControlLawHost->GetCommand();
        LastPublishedControlLawStatus=P.Status;
        P.SurfaceCount=Bank.SurfaceCount;P.EngineCount=Bank.EngineCount;
        P.AchievedFlaps=State.FlapFraction;P.AchievedAirbrake=State.AirbrakeFraction;
        for(uint8 I=0;I<P.SurfaceCount;++I)
        {P.RequestedSurfaceRadians[I]=State.Actuators[I].DesiredRadians;P.AchievedSurfaceRadians[I]=State.Actuators[I].AngleRadians;}
        for(uint8 I=0;I<P.EngineCount;++I)P.AppliedThrottle[I]=State.Engines[I].AppliedThrottle;
    }
    auto& Destination = GetProducerOutputData_Internal();
    // Chaos may finalize presim callbacks before PostSolve; explicitly flush a
    // completed packet here. Keep the originating step's eligibility timestamp.
    Destination.InternalTime = PendingOutput.InternalTime;
    Destination.SimulationEpoch = PendingOutput.SimulationEpoch;
    Destination.SimulationStep = PendingOutput.SimulationStep;
    Destination.AppliedConfigurationRevision = PendingOutput.AppliedConfigurationRevision;
    Destination.SimulationTimeSeconds = PendingOutput.SimulationTimeSeconds;
    Destination.PublishedFieldMask = PendingOutput.PublishedFieldMask;
    Destination.AcknowledgedDamageSequence = PendingOutput.AcknowledgedDamageSequence;
    Destination.DamageReceipt = PendingOutput.DamageReceipt;
    Destination.AppliedDamage = PendingOutput.AppliedDamage;
    Destination.FuelCheckpoint = CaptureFuelCheckpoint_External();
    Destination.TrimCheckpoint = CaptureTrimCheckpoint_External();
    Destination.NumericalFault=PendingOutput.NumericalFault;
    if(State.OverspeedDamage.Sequence>OverspeedAcknowledgedSequence)Destination.OverspeedDamageRequest=CaptureOverspeedDamage_External();
    else Destination.OverspeedDamageRequest={};
    Destination.bValid = PendingOutput.bValid;
#if WITH_DEV_AUTOMATION_TESTS
    const auto* TraceInput=GetConsumerInput_Internal();
    const bool bTraceFailure=BalanceTrace.bPublish || (TraceInput && TraceInput->SimulationEpoch==SimulationEpoch && TraceInput->bCaptureGroundBalance);
    Destination.bHasActivationFailure=bTraceFailure && !PendingOutput.bValid && BodyActivation.Failure!=EAircraftActivationFailure::None;
    if(Destination.bHasActivationFailure)Destination.ActivationFailure=BodyActivation;
    Destination.bHasGroundBalance=PendingOutput.bHasGroundBalance;
    if(PendingOutput.bHasGroundBalance)Destination.GroundBalance=PendingOutput.GroundBalance;
#endif
    Destination.ControlLawPublication=PendingOutput.ControlLawPublication;
    Destination.ResultAircraftInput = PendingOutput.ResultAircraftInput;
    Destination.AircraftSystemsOutput_Internal = PendingOutput.AircraftSystemsOutput_Internal;
    Destination.GearResultOutput_Internal = PendingOutput.GearResultOutput_Internal;
    FinalizeOutputData_Internal();
}

bool FAircraftPhysicsAsync::InstallConfiguration_Internal(const FAircraftAsyncInput& Input)
{
    if(!Input.bHasConfiguration || !CanInstallAircraftConfiguration_Internal(SimulationEpoch,Input.SimulationEpoch,ActiveConfiguration,Input.FlightConfiguration_Internal))return false;
    if(ControlLawHost)
    {
        const uint64 Revision=Input.FlightConfiguration_Internal.Revision;
        if(ControlLawHost->GetBank().Revision!=Revision &&
            (!Input.bHasControlLawBank || Input.ControlLawBank_Internal.Revision!=Revision))return false;
        if(Input.bHasControlLawBank && Input.ControlLawBank_Internal.Revision!=Revision)return false;
        if(ControlLawHost->GetBank().Revision!=Revision)
        {
            if(!bHasControlLawObservation || !RigidParticle || Input.ControlLawRevision_Internal!=Revision ||
                Input.ControlLawLayout_Internal!=Input.ControlLawBank_Internal.LayoutFingerprint)return false;
            auto Observation=LastControlLawObservation;
            const double Now=double(GetSimTime_Internal())+double(GetDeltaTime_Internal());
            const double Age=FMath::Max(0.0,Now-Observation.SimulationTimeSeconds);
            Observation.AirDataAgeSeconds+=Age;Observation.GroundSampleAgeSeconds+=Age;
            Observation.CompletedSolveAgeSeconds+=Age;
            Observation.SimulationTimeSeconds=Now;Observation.DeltaSeconds=GetDeltaTime_Internal();
            Observation.ConfigurationRevision=Revision;Observation.SimulationStep=SimulationStep+1;
            Observation.BodyToWorldUE=FQuat(RigidParticle->GetR());
            Observation.PositionWorldM=FVector(RigidParticle->GetX())*JetPhysics::kCmToM;
            Observation.VelocityWorldMps=FVector(RigidParticle->GetV())*JetPhysics::kCmToM;
            Observation.AngularVelocityFRDRadPerSecond=AircraftPhysicsMath::AxialUEToFRD_Internal(
                Observation.BodyToWorldUE.UnrotateVector(FVector(RigidParticle->GetW())));
            Observation.MassKg=RigidParticle->M();
            const auto& Raw=Input.RawAircraftInput_Internal;
            Observation.PilotAxes=FVector(Raw.FlightControlInput.RollInput,Raw.FlightControlInput.PitchInput,Raw.FlightControlInput.YawInput);
            Observation.PilotFlaps=Raw.FlightControlInput.FlapInput;Observation.PilotAirbrake=Raw.FlightControlInput.AirBrakeInput;
            Observation.ShapedPilotAxes=FVector(
                ShapeInput_Internal(float(Observation.PilotAxes.X),Input.FlightConfiguration_Internal.Controls.RollInputExponent),
                ShapeInput_Internal(float(Observation.PilotAxes.Y),Input.FlightConfiguration_Internal.Controls.PitchInputExponent),
                ShapeInput_Internal(float(Observation.PilotAxes.Z),Input.FlightConfiguration_Internal.Controls.YawInputExponent));
            Observation.AchievedVirtualControl=State.AchievedVirtualControl;
            Observation.AllocationTrackingReference=State.AllocationTrackingReference;Observation.ActuatorAuthorityLoss=State.ActuatorAuthorityLoss;
            Observation.PreviousAutomaticTrimPitchRadians=State.AutoTrimPitchRadians;
            Observation.AchievedFlaps=State.FlapFraction;Observation.AchievedAirbrake=State.AirbrakeFraction;
            for(int32 I=0;I<3;++I)Observation.PilotTrimPosition[I]=State.PilotTrim.Output.Axis(I).Position;
            for(uint8 I=0;I<Observation.SurfaceCount;++I)
            {
                Observation.Surfaces[I].AngleRadians=State.Actuators[I].AngleRadians;
                Observation.Surfaces[I].PreviousTargetRadians=State.Actuators[I].DesiredRadians;
                Observation.Surfaces[I].Status=State.Actuators[I].Status;
            }
            Observation.PilotCommandAgeSeconds=Input.InputSequence>LastInputSequence?0:Age+Observation.PilotCommandAgeSeconds;
            for(uint8 I=0;I<Observation.EngineCount;++I)
            {
                Observation.Engines[I].AppliedThrottle=State.Engines[I].AppliedThrottle;
                Observation.Engines[I].NetThrustN=State.Engines[I].NetThrustN;
                Observation.Engines[I].Status=State.Engines[I].StatusFlags;
                for(int32 J=0;J<3;++J)Observation.Engines[I].SpoolRadiansPerSecond[J]=State.Engines[I].SpoolRadiansPerSecond[J];
                Observation.Engines[I].PilotThrottle=Raw.EngineCommandInput[I].Throttle;
                Observation.Engines[I].PilotVectorPitch=Raw.EngineCommandInput[I].ThrustVectorPitch;
                Observation.Engines[I].PilotVectorYaw=Raw.EngineCommandInput[I].ThrustVectorYaw;
            }
            if(!ControlLawHost->TryInstallBank(Input.ControlLawBank_Internal,Observation,
                &Input.FlightConfiguration_Internal.Tables,true,&Input.ControlLawRequest_Internal,
                &Input.ControlLawSetpoints_Internal))return false;
        }
    }
    const bool bFirstInstall=ActiveConfiguration.Revision==0;
    if(bFirstInstall && ControlLawPhysicalRestore.bValid &&
        !ValidateAircraftControlLawPhysicalCheckpoint(ControlLawPhysicalRestore,Input.FlightConfiguration_Internal))return false;
    ActiveConfiguration=Input.FlightConfiguration_Internal;
    WingGroundCache.Reset();
    if(bFirstInstall)
    {
        // Native Chaos must integrate omega x (I omega) for the installed full tensor.
        // Rotor gyro/reaction in propulsion is a separate physical load, not this rigid-body term.
        if(RigidParticle)RigidParticle->SetGyroscopicTorqueEnabled(true);
        const auto& TrimRestore=Input.TrimRestore_Internal;
        if(TrimRestore.bValid&&TrimRestore.LayoutHash==ActiveConfiguration.Controls.TrimLayoutHash)
        {State.PilotTrim=TrimRestore.State;State.AutoTrimPitchRadians=TrimRestore.AutoPitchRadians;}
#if WITH_DEV_AUTOMATION_TESTS
        State.ActiveControlLaw=ActiveConfiguration.Controls.Law;
#endif
        State.bControlInitialized=true;
        InitializeMassBalance_Internal(ActiveConfiguration.MassBalance,State);
        const auto& Restore=Input.FuelRestore_Internal;
        const bool bRestore=Restore.bValid && Restore.LayoutHash==ActiveConfiguration.MassBalance.FuelLayoutHash;
        if(bRestore)State.Fuel=Restore.Fuel;
        InitializePropulsion_Internal(ActiveConfiguration,State);
        if(ControlLawPhysicalRestore.bValid)
        {
            RestoreAircraftControlLawPhysicalCheckpoint(ControlLawPhysicalRestore,State);
            ControlLawPhysicalRestore.bValid=false;
        }
        FAircraftMassProperties InitialMass;
        if(RigidParticle && ComputeMassProperties_Internal(ActiveConfiguration,State.Damage,State.Fuel,InitialMass))
        {
            // Fixed and fixed-distribution modes retain their original reference across recreation.
            if(bRestore && Restore.Mass.bInitialized)
            {
                if(ActiveConfiguration.MassBalance.Mode==EAircraftMassMode::Fixed)InitialMass=Restore.Mass.Applied;
                else if(ActiveConfiguration.MassBalance.Mode==EAircraftMassMode::VariableMassFixedDistribution)
                {
                    State.Mass=Restore.Mass;
                }
            }
            ApplyMassProperties_Internal(*RigidParticle,ActiveConfiguration,InitialMass,State.Mass,true,0.f);
            if(bRestore && Restore.Mass.bInitialized)State.Mass.Reference=Restore.Mass.Reference;
        }
        if(RigidParticle)RigidParticle->SetMaxLinearSpeedSq(FMath::Square(250000.f));
    }
    return true;
}

void FAircraftPhysicsAsync::CompleteControlLawRetirement_External()
{
    check(IsInGameThread());check(bRetired.load(std::memory_order_acquire));
    ControlLawHost=nullptr;
    auto* Token=HostRetirement.Token;HostRetirement.Token=nullptr;
    if(Token)Token->bHostUseFinished.store(true,std::memory_order_release);
}

void FAircraftPhysicsAsync::CaptureControlLawPhysicalCheckpoint_External(FAircraftControlLawPhysicalCheckpoint& Out) const
{
    Out={};
    if(ControlLawHost && ActiveConfiguration.Revision==0 && ControlLawPhysicalRestore.bValid)
    {Out=ControlLawPhysicalRestore;return;}
    if(!ControlLawHost || !ActiveConfiguration.Revision || !bHasControlLawObservation ||
        LatchedNumericalFault!=EAircraftNumericalFault::None)return;
    Out.TopologyHash=ActiveConfiguration.TopologyHash;Out.TrimLayoutHash=ActiveConfiguration.Controls.TrimLayoutHash;
    Out.SimulationStep=SimulationStep;Out.SimulationTimeSeconds=SimulationTimeSeconds;
    Out.SurfaceCount=ActiveConfiguration.Controls.ActuatorsCount;Out.EngineCount=ActiveConfiguration.EngineCount;
    Out.AeroDeviceCount=ActiveConfiguration.Aerodynamics.DevicesCount;
    for(uint8 I=0;I<Out.SurfaceCount;++I)Out.Actuators[I]=State.Actuators[I];
    for(uint8 I=0;I<Out.EngineCount;++I)Out.Engines[I]=State.Engines[I];
    Out.LastPropwash=State.LastPropwash;Out.FlapFraction=State.FlapFraction;Out.AirbrakeFraction=State.AirbrakeFraction;
    for(uint8 I=0;I<Out.AeroDeviceCount;++I){Out.AeroDeviceFractions[I]=State.AeroDeviceFractions[I];Out.AeroDeviceCommands[I]=State.AeroDeviceCommands[I];}
    Out.AchievedVirtualControl=State.AchievedVirtualControl;Out.AllocatedVirtualControl=State.AllocatedVirtualControl;
    Out.AllocationTrackingReference=State.AllocationTrackingReference;Out.ActuatorAuthorityLoss=State.ActuatorAuthorityLoss;
    Out.AppliedTrim=State.AppliedControlTrim;Out.AutoPitchRadians=State.AutoTrimPitchRadians;
    Out.PreviousNormalLoadG=State.LastNormalLoadG;Out.PreviousPropulsionYawMomentNm=State.LastPropulsionYawMomentNm;
    Out.bValid=true;Out.bValid=ValidateAircraftControlLawPhysicalCheckpoint(Out,ActiveConfiguration);
}

FAircraftTrimCheckpoint FAircraftPhysicsAsync::CaptureTrimCheckpoint_External() const
{
    FAircraftTrimCheckpoint R;R.Epoch=SimulationEpoch;R.Step=SimulationStep;
    R.LayoutHash=ActiveConfiguration.Controls.TrimLayoutHash;R.State=State.PilotTrim;
    R.AutoPitchRadians=State.AutoTrimPitchRadians;R.bValid=State.PilotTrim.bInitialized;return R;
}

FAircraftFuelCheckpoint FAircraftPhysicsAsync::CaptureFuelCheckpoint_External() const
{
    FAircraftFuelCheckpoint Result;
    Result.Epoch=SimulationEpoch;Result.Revision=ActiveConfiguration.Revision;Result.Step=SimulationStep;
    Result.LayoutHash=ActiveConfiguration.MassBalance.FuelLayoutHash;
    Result.Fuel=State.Fuel;Result.Mass=State.Mass;Result.bValid=State.Fuel.bInitialized;
    return Result;
}

FAircraftOverspeedDamageRequest FAircraftPhysicsAsync::CaptureOverspeedDamage_External() const
{
    auto R=State.OverspeedDamage;R.Epoch=SimulationEpoch;R.Revision=ActiveConfiguration.Revision;return R;
}

void FAircraftPhysicsAsync::RejectFlightStep_Internal(EAircraftNumericalFault Fault,float Dt)
{
    if(LatchedNumericalFault==EAircraftNumericalFault::None)LatchedNumericalFault=Fault;
    if(GearSimulation)GearSimulation->DisableBrakeContacts();
    bPendingGearSolve=false;
    const auto& A=ActiveConfiguration.Atmosphere;
    const double Mass=RigidParticle?RigidParticle->M():0;
    const double G=A.bApplyGravity?JetPhysics::kGravity_SI*A.GravityScale:0;
    const FVector Gravity(0,0,-Mass*G*JetPhysics::kMToCm);
    const Chaos::FVec3 ChaosGravity(Gravity);
    if(RigidParticle && !bRetired.load(std::memory_order_acquire) && Mass>0 && FMath::IsFinite(Mass))
    {
        FAircraftBodyActivation GravityActivation;
        ApplyAircraftGravity_Internal(*RigidParticle,FVector(ChaosGravity),
            *static_cast<Chaos::FPBDRigidsSolver*>(GetSolver()),&GravityActivation);
        BodyActivation.Merge(GravityActivation);
    }

    PendingOutput.AircraftSystemsOutput_Internal.Reset();PendingOutput.GearResultOutput_Internal.Reset();PendingOutput.ResultAircraftInput={};
    PendingOutput.bValid=false;PendingOutput.NumericalFault=LatchedNumericalFault;
    PendingOutput.AppliedDamage=State.Damage;PendingOutput.AcknowledgedDamageSequence=State.Damage.AcknowledgedSequence;
    PendingOutput.PublishedFieldMask=AircraftTelemetryFields::Flight|AircraftTelemetryFields::Event;
    PublishPendingOutput_Internal();
}
