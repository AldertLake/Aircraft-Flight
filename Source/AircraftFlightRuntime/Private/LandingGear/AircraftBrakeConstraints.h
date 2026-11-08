// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "Chaos/Evolution/IndexedConstraintContainer.h"
#include "Chaos/Evolution/SolverBodyContainer.h"
#include "Templates/Atomic.h"

namespace Chaos { class FPBDRigidsSolver; }
namespace Chaos { class FSuspensionConstraintPhysicsProxy; }
class FAircraftBrakeConstraints;

/** The sole cross-thread signal; contact handles remain physics-thread-owned. */
struct FAircraftBrakeOwner
{
    TAtomic<bool> bRetired{false};
};

struct FAircraftBrakeContact
{
    Chaos::FGeometryParticleHandle* Chassis = nullptr;
    Chaos::FGeometryParticleHandle* Support = nullptr;
    FVector PointCm = FVector::ZeroVector;
    FVector Longitudinal = FVector::ForwardVector;
    FVector Lateral = FVector::RightVector;
    double MaximumBrakeForceN = 0;
    double GripN = 0;
    double LateralForceN = 0;
    float SkidRetention = 1;
    bool bAntiSkidOperational = false;
#if WITH_DEV_AUTOMATION_TESTS
    bool bCaptureBalance = false;
#endif
};

struct FAircraftBrakeResult
{
    double LongitudinalForceN = 0;
    double RelativeSpeedCmS = 0;
    bool bAntiSkidActive = false;
    bool bGripClipped = false;
    bool bValid = false;
#if WITH_DEV_AUTOMATION_TESTS
    FVector ImpulseWorldNs=FVector::ZeroVector,AngularImpulseWorldNms=FVector::ZeroVector;
#endif
};

class FAircraftBrakeConstraintHandle final : public Chaos::TIndexedContainerConstraintHandle<FAircraftBrakeConstraints>
{
public:
    FAircraftBrakeConstraintHandle(FAircraftBrakeConstraints* Container, int32 Index)
        : TIndexedContainerConstraintHandle(Container, Index) {}
    Chaos::FParticlePair GetConstrainedParticles() const override;
    static const Chaos::FConstraintHandleTypeID& StaticType();
};

/** Solver-lifetime container. Contacts belong to aircraft callbacks, not UObjects.
 * All contact mutations run before/after the solve, never inside parallel island tasks. */
class FAircraftBrakeConstraints final : public Chaos::FPBDConstraintContainer
{
public:
    using FConstraintContainerHandle = FAircraftBrakeConstraintHandle;
    explicit FAircraftBrakeConstraints(Chaos::FPBDRigidsSolver* InSolver = nullptr);
    static TSharedPtr<FAircraftBrakeConstraints, ESPMode::ThreadSafe> ForSolver(Chaos::FPBDRigidsSolver& Solver);
    /** Lifecycle only: GT with solver tasks quiescent, before callback registration. */
    int32 AddContact(const TSharedPtr<FAircraftBrakeOwner, ESPMode::ThreadSafe>& Owner = {},
        Chaos::FSuspensionConstraintPhysicsProxy* Registration = nullptr);
    /** Returns true only when the native row accepts ownership of tangential demand. */
    bool SetContact(int32 Index, const FAircraftBrakeContact& Contact);
    void RemoveConstraint(int32 Index);
    void SetConstraintEnabled(int32 Index, bool bEnabled);
    bool IsConstraintEnabled(int32 Index) const;
    Chaos::FParticlePair GetConstrainedParticles(int32 Index) const;
    const FAircraftBrakeResult& GetResult(int32 Index) const;
    const TArray<FAircraftBrakeConstraintHandle*>& GetConstraintHandles() const { return Handles; }
    int32 GetNumConstraints() const override { return Contacts.Num(); }
    void ResetConstraints() override;
    TUniquePtr<Chaos::FConstraintContainerSolver> CreateSceneSolver(int32 Priority) override
    { return MakeUnique<Chaos::TSimpleConstraintContainerSolver<FAircraftBrakeConstraints>>(*this, Priority); }
    TUniquePtr<Chaos::FConstraintContainerSolver> CreateGroupSolver(int32 Priority) override
    { return MakeUnique<Chaos::TIndexedConstraintContainerSolver<FAircraftBrakeConstraints>>(*this, Priority); }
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
    friend class FAircraftBrakeConstraintTest;
    friend class FAircraftBrakeRepairFixture;
    friend class FAircraftGearInvestigationFixture;
    struct FContactState
    {
        FAircraftBrakeContact Contact;
        FAircraftBrakeResult Result;
        TSharedPtr<FAircraftBrakeOwner, ESPMode::ThreadSafe> Owner;
        Chaos::FSolverBody* Bodies[2]{};
        Chaos::FSuspensionConstraintPhysicsProxy* BodyRegistration = nullptr;
        FVector LocalPoint[2]{};
        double PositionImpulse = 0, LateralPositionImpulse = 0, VelocityImpulse = 0, LateralVelocityImpulse = 0;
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
    void Solve(int32 Index, double Dt, bool bPosition);
    void SolveRange(const TArrayView<int32>& Indices, double Dt, bool bPosition);
    Chaos::FPBDRigidsSolver* Solver;
    TArray<FContactState> Contacts;
    TArray<TUniquePtr<FAircraftBrakeConstraintHandle>> OwnedHandles;
    TArray<FAircraftBrakeConstraintHandle*> Handles;
    TArray<int32> ContactIndices; // Built at setup; scene solve never constructs scratch arrays.
};
