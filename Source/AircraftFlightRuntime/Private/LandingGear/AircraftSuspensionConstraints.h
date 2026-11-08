// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "Chaos/Evolution/IndexedConstraintContainer.h"
#include "Chaos/Evolution/SolverBodyContainer.h"
#include "LandingGear/AircraftBrakeConstraints.h"

namespace Chaos { class FPBDRigidsSolver; }
namespace Chaos { class FSuspensionConstraintPhysicsProxy; }
class FAircraftSuspensionConstraints;

struct FAircraftSuspensionContact
{
    Chaos::FGeometryParticleHandle* Chassis = nullptr;
    Chaos::FGeometryParticleHandle* Support = nullptr;
    FVector PointCm = FVector::ZeroVector;
    FVector Axis = FVector::UpVector;
    double CompressionCm = 0;
    double StiffnessNPerM = 0;
    double DampingNsPerM = 0;
};

struct FAircraftSuspensionResult
{
    FVector PushOut = FVector::ZeroVector; // kg cm; impulse = PushOut / dt
#if WITH_DEV_AUTOMATION_TESTS
    FVector ChassisAngularImpulse = FVector::ZeroVector; // kg cm^2/s, actual corrected-arm increments
#endif
    bool bValid = false;
};

class FAircraftSuspensionConstraintHandle final : public Chaos::TIndexedContainerConstraintHandle<FAircraftSuspensionConstraints>
{
public:
    FAircraftSuspensionConstraintHandle(FAircraftSuspensionConstraints* Container, int32 Index)
        : TIndexedContainerConstraintHandle(Container, Index) {}
    Chaos::FParticlePair GetConstrainedParticles() const override;
    static const Chaos::FConstraintHandleTypeID& StaticType();
};

/** Solver-lifetime container. Contacts belong to aircraft callbacks, not UObjects.
 * All contact mutations run before/after the solve, never inside parallel island tasks. */
class FAircraftSuspensionConstraints final : public Chaos::FPBDConstraintContainer
{
public:
    using FConstraintContainerHandle = FAircraftSuspensionConstraintHandle;
    explicit FAircraftSuspensionConstraints(Chaos::FPBDRigidsSolver* InSolver = nullptr);
    static TSharedPtr<FAircraftSuspensionConstraints, ESPMode::ThreadSafe> ForSolver(Chaos::FPBDRigidsSolver& Solver);
    /** Lifecycle only: GT with solver tasks quiescent, before callback registration. */
    int32 AddContact(const TSharedPtr<FAircraftBrakeOwner, ESPMode::ThreadSafe>& Owner = {},
        Chaos::FSuspensionConstraintPhysicsProxy* Registration = nullptr);
    /** Returns true only when the compliant row accepts the registered native pair. */
    bool SetContact(int32 Index, const FAircraftSuspensionContact& Contact);
    void RemoveConstraint(int32 Index);
    void SetConstraintEnabled(int32 Index, bool bEnabled);
    bool IsConstraintEnabled(int32 Index) const;
    Chaos::FParticlePair GetConstrainedParticles(int32 Index) const;
    const FAircraftSuspensionResult& GetResult(int32 Index) const;
    const TArray<FAircraftSuspensionConstraintHandle*>& GetConstraintHandles() const { return Handles; }
    int32 GetNumConstraints() const override { return Contacts.Num(); }
    void ResetConstraints() override;
    TUniquePtr<Chaos::FConstraintContainerSolver> CreateSceneSolver(int32 Priority) override
    { return MakeUnique<Chaos::TSimpleConstraintContainerSolver<FAircraftSuspensionConstraints>>(*this, Priority); }
    TUniquePtr<Chaos::FConstraintContainerSolver> CreateGroupSolver(int32 Priority) override
    { return MakeUnique<Chaos::TIndexedConstraintContainerSolver<FAircraftSuspensionConstraints>>(*this, Priority); }
    void PrepareTick() override;
    void UnprepareTick() override {}
    void DisconnectConstraints(const TSet<Chaos::FGeometryParticleHandle*>& Removed) override;
    void OnDisableParticle(Chaos::FGeometryParticleHandle* Particle) override;
    void OnEnableParticle(Chaos::FGeometryParticleHandle*) override {}
    void AddConstraintsToGraph(Chaos::Private::FPBDIslandManager& Islands) override;

    void AddBodies(Chaos::FSolverBodyContainer& Bodies);
    void AddBodies(const TArrayView<int32>& Indices, Chaos::FSolverBodyContainer& Bodies);
    void GatherInput(Chaos::FReal Dt);
    void GatherInput(const TArrayView<int32>& Indices, Chaos::FReal Dt);
    void ScatterOutput(Chaos::FReal Dt);
    void ScatterOutput(const TArrayView<int32>& Indices, Chaos::FReal Dt);
    void ApplyPositionConstraints(Chaos::FReal Dt, int32 It, int32 NumIts);
    void ApplyPositionConstraints(const TArrayView<int32>& Indices, Chaos::FReal Dt, int32 It, int32 NumIts);
    void ApplyVelocityConstraints(Chaos::FReal Dt, int32 It, int32 NumIts);
    void ApplyVelocityConstraints(const TArrayView<int32>& Indices, Chaos::FReal Dt, int32 It, int32 NumIts);
    void ApplyProjectionConstraints(Chaos::FReal, int32, int32) {}
    void ApplyProjectionConstraints(const TArrayView<int32>&, Chaos::FReal, int32, int32) {}

private:
    struct FContactState
    {
        FAircraftSuspensionContact Contact;
        FAircraftSuspensionResult Result;
        TSharedPtr<FAircraftBrakeOwner, ESPMode::ThreadSafe> Owner;
        Chaos::FSolverBody* Bodies[2]{};
        Chaos::FSuspensionConstraintPhysicsProxy* BodyRegistration = nullptr;
        FVector LocalPoint[2]{};
        double AccumulatedPushOut = 0;
#if WITH_DEV_AUTOMATION_TESTS
        FVector AccumulatedChassisAngularImpulse = FVector::ZeroVector;
#endif
        // Intrusive lookup uses integer links into prepared storage, never heap scratch.
        int32 LookupHead = INDEX_NONE, LookupNext[2]{INDEX_NONE, INDEX_NONE};
        bool bAllocated = false, bEnabled = false;
        bool bQuarantined = false, bPendingGraphRemoval = false;
        const void* FailedRegistration = nullptr;
#if WITH_DEV_AUTOMATION_TESTS
        int32 LastSweepCount = 0;
        int32 BodyMatchVisits = 0;
#endif
    };
    void DetachSolver();
    void RemoveFromGraph(int32 Index);
    void RegisterBodies(int32 Index, Chaos::FSolverBodyContainer& Bodies);
    void FailSolve(int32 Index);
    void GatherInput(int32 Index, double Dt);
    void ScatterOutput(int32 Index, double Dt);
    void Solve(int32 Index, double Dt);
    void SolveRange(const TArrayView<int32>& Indices, double Dt);
    Chaos::FPBDRigidsSolver* Solver;
    TArray<FContactState> Contacts;
    TArray<TUniquePtr<FAircraftSuspensionConstraintHandle>> OwnedHandles;
    TArray<FAircraftSuspensionConstraintHandle*> Handles;
    TArray<int32> ContactIndices; // Built at setup; scene solve never constructs scratch arrays.
};
