// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

//
//  AircraftGearSimulation.h
//
//  Self-contained landing gear wheel simulation adapted from
//  Epic's Chaos Wheeled Vehicle plugin. Provides suspension traces,
//  spring-damper forces, tire friction, nosewheel steering, and braking.
//
//  Runs entirely on the physics thread inside FAircraftPhysicsAsync.
//  Enabled / disabled via bEnableGearSystem on UAircraftComponent.
//
// ---------------------------------------------------

#pragma once

#include "LandingGear/AircraftGearPhysicsTypes.h"
#include "Diagnostics/AircraftGroundBalanceTrace.h"
#include "PhysicsInterfaceDeclaresCore.h"

class USkeletalMeshComponent;
struct FCollisionResponseContainer;
struct FAircraftSceneQueryContext;
struct FAircraftGearPhysicsStorage;
namespace Chaos
{
    class FPBDRigidsSolver;
    class FSuspensionConstraintPhysicsProxy;
}

// =============================================================================
//  FAircraftGearSimulation
//
//  The main simulation object. Created on game thread, runs on physics thread.
//  One instance per aircraft, owned by FAircraftPhysicsAsync.
// =============================================================================

class FAircraftGearSimulation
{
public:

    FAircraftGearSimulation();
    ~FAircraftGearSimulation();

    // NON-COPYABLE
    FAircraftGearSimulation(const FAircraftGearSimulation&) = delete;
    FAircraftGearSimulation& operator=(const FAircraftGearSimulation&) = delete;

    // ── Game Thread Initialization ──────────────────────────────────────

    /** Initialize wheel configs and resolve bone rest positions.
     *  Called from UAircraftComponent::OnCreatePhysicsState(). */
    void Initialize(const TArray<FAircraftWheelSetup>& InSetups,
                    const TArray<FAircraftAntiRollPair>& InAntiRollPairs, USkeletalMeshComponent* Mesh,
                    const FCollisionResponseContainer* InTraceResponses = nullptr);

    /** Disable physics on wheel bones, tear PhysicsAsset constraints,
     *  and create Chaos FSuspensionConstraint objects.
     *  Called from UAircraftComponent::OnCreatePhysicsState(). */
    void FixupSkeletalMesh(USkeletalMeshComponent* Mesh, const TArray<FAircraftWheelSetup>& Setups,
        TArray<FPhysicsConstraintHandle>& OutHandles);

    /** Prepare compliant spring rows for the installed native registrations, with solver tasks quiescent. */
    void PrepareSuspensionContacts_GameThread();

    /** Prepare brake slots and disabled body-registration rows before callback registration.
     *  OutHandles owns the external rows until synchronized physics-state teardown. */
    void PrepareBrakeContacts_GameThread(Chaos::FPBDRigidsSolver& Solver,
        const FPhysicsActorHandle& Chassis, TArray<FPhysicsConstraintHandle>& OutHandles);

    // ── Physics Thread Simulation ───────────────────────────────────────

    /** Pre-solve preparation — call from FAircraftPhysicsAsync::OnPreSimulate_Internal().
     *  Traces, prepares suspension/steering and brake constraints, and applies unbraked forces. */
    void Simulate(float DeltaTime, const FAircraftGearCommand& Command,
                  Chaos::FPBDRigidParticleHandle* Handle, const FAircraftSceneQueryContext& Queries);

    /** Completes brake telemetry/spin after Chaos has solved this substep. */
    void FinalizeSimulation(float DeltaTime);
    /** Disables all wheel spring and brake constraints before a missing body/invalid step. */
    void DisableBrakeContacts();
    /** Signals PT retirement before unregister; also safe during deferred destruction. */
    void RetireBrakeContacts();

    /** Refreshes surviving-wheel sprung loads from the authoritative applied body mass/COM and damage state. Physics thread only. */
    void UpdateAppliedMassAndDamage(float TotalMassKg, const FVector& LocalCOMCm,
        float EffectiveGravityMagnitude, uint16 LostWheelMask, const float* WheelAuthority, int32 AuthorityCount);

    /** Fill output data for game thread consumption. */
    void FillOutput(struct FAircraftGearPhysicsPacket& Output) const;

    // ── Accessors ───────────────────────────────────────────────────────

    int32 GetNumWheels() const { return WheelConfigs.Num(); }
    bool IsInitialized() const { return bInitialized; }
    bool IsAnyWheelOnGround() const;
#if WITH_DEV_AUTOMATION_TESTS
    void BeginBalanceCapture(bool bEnabled)
    {
        bCaptureBalance=bEnabled;DirectForceWorldN=DirectMomentWorldNm=FVector::ZeroVector;
        if(bEnabled)for(auto& W:CapturedWheelForces)W={};
    }
    void CaptureBalance(FAircraftGroundBalance& Out,const FTransform& PreSolveChassis) const;
#endif

private:
    friend class FAircraftGearParkingLoadTest;
    friend class FAircraftParkingFixture;
    friend class FAircraftGearNativeReactionTest;
    friend class FAircraftGearNativeConstraintFixture;
    friend class FAircraftGearDamageRefreshTest;
    friend class FAircraftGearLowSpeedFrictionTest;
    friend class FAircraftSkidStatusMotionTest;
#if WITH_DEV_AUTOMATION_TESTS
    friend class FAircraftGearInvestigationFixture;
#endif

    // ── Internal Simulation Steps ───────────────────────────────────────

    void CaptureWheelState(Chaos::FPBDRigidParticleHandle* Handle);
    void PerformSuspensionTraces(const FAircraftSceneQueryContext& Queries, Chaos::FPBDRigidParticleHandle* Handle);
    void DisableSuspensionContact(int32 WheelIdx);
    void ApplySuspensionForces(float DeltaTime, Chaos::FPBDRigidParticleHandle* Handle);
    void ProcessSteering(float DeltaTime, const FAircraftGearCommand& Command);
    void ApplyWheelFrictionForces(float DeltaTime, const FAircraftGearCommand& Command, Chaos::FPBDRigidParticleHandle* Handle);

    // ── Helpers ─────────────────────────────────────────────────────────

    /** Resolves bone rest position in chassis-root-body space.
     *  Adapted from UChaosVehicleMovementComponent::LocateBoneOffset. */
    static bool LocateBoneOffset(USkeletalMeshComponent* Mesh, FName BoneName, FVector& OutOffset);

    /** Compute sprung masses across wheels based on their positions and Center of Mass.
     *  Conserves total mass and both horizontal moments; reports unsupported layouts. */
    static bool ComputeSprungMasses(const TArray<FVector>& WheelPositions, const FVector& LocalCOM,
                                     float TotalMass, TArray<float>& OutSprungMasses);

    /** Apply force at world position to rigid body (generates torque about COM). */
    void AddForceAtPosition(Chaos::FPBDRigidParticleHandle* Handle,
                            const FVector& Force, const FVector& Position) const;

    void AddContactForce(Chaos::FPBDRigidParticleHandle* Handle, const FVector& Force,
        const FVector& Position, const FGearWheelRuntimeState& State) const;

    // ── Data ────────────────────────────────────────────────────────────

    TArray<FAircraftWheelPhysicsConfig, TFixedAllocator<16>> WheelConfigs;
    TArray<FGearWheelRuntimeState, TFixedAllocator<16>> WheelStates;
    TArray<FGearSuspensionState, TFixedAllocator<16>> SuspensionStates;
    TUniquePtr<FAircraftGearPhysicsStorage> PhysicsStorage;
    TArray<Chaos::FSuspensionConstraintPhysicsProxy*, TFixedAllocator<16>> ConstraintProxies;
    bool bWheelLost[16]{};
    float WheelAuthority[16]{1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1};
    uint16 LastLostWheelMask = 0;
    void CacheSprungMassFractions(const float* SprungMasses, float TotalMassKg,
        const FVector& LocalCOMCm, uint16 LostWheelMask);
    double SprungMassFractions[16]{};
    // Geometry-solve baseline; mass-only deliveries scale the cached fractions.
    float LastSprungMassKg = 0.f;
#if WITH_DEV_AUTOMATION_TESTS
    bool bCaptureBalance=false,bCaptureTirePhase=false;
    mutable FAircraftGroundWheelBalance CapturedWheelForces[16];
    mutable FVector DirectForceWorldN=FVector::ZeroVector,DirectMomentWorldNm=FVector::ZeroVector;
    uint64 SprungMassSolveCount = 0;
    bool bFailSuspensionRecoveryQueryForTest = false;
#endif
    bool bSprungLoadEquilibriumValid = false;
    FVector LastAppliedCOMCm = FVector(MAX_flt,MAX_flt,MAX_flt);

    // Cached vehicle state for the current frame
    FTransform VehicleWorldTransform = FTransform::Identity;
    FVector VehicleUpAxis = FVector::UpVector;
    FVector VehicleRightAxis = FVector::RightVector;
    FVector VehicleForwardAxis = FVector::ForwardVector;
    float VehicleForwardSpeed = 0.0f;

    // Trace params cached on init


    bool bInitialized = false;

    float LastParticleMass = 0.0f;
    float LastGravityMagnitude = 9.80665f;
    float LastSteeringCommand = 0.0f;
    float LastAppliedLeftBrakePressure = 0.0f;
    float LastAppliedRightBrakePressure = 0.0f;
    bool bLastParkingBrakeCommand = false;
};
