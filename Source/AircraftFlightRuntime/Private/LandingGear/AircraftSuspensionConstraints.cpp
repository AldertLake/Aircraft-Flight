// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "LandingGear/AircraftSuspensionConstraints.h"
#include "PBDRigidsSolver.h"
#include "Misc/ScopeLock.h"
#include "PhysicsProxy/SuspensionConstraintProxy.h"
#include <limits>

namespace
{
namespace SuspensionSolver
{
FCriticalSection RegistryLock;
TMap<Chaos::FPBDRigidsSolver*, TSharedPtr<FAircraftSuspensionConstraints, ESPMode::ThreadSafe>> Registry;

FVector Point(const Chaos::FSolverBody* Body, const FVector& Local, bool bCorrected)
{
    if (!Body) return Local;
    return FVector(bCorrected ? Body->CorrectedP() : Body->X()) +
        FQuat(bCorrected ? Body->CorrectedQ() : Body->R()).RotateVector(Local);
}
double InverseMass(const Chaos::FSolverBody* Body, const FVector& Arm, const FVector& Axis)
{
    if (!Body || !Body->IsDynamic()) return 0;
    const Chaos::FSolverVec3 Cross(FVector::CrossProduct(Arm, Axis));
    return Body->InvM() + FVector::DotProduct(FVector(Cross), FVector(Body->InvI() * Cross));
}
void Apply(Chaos::FSolverBody* Body, const FVector& Arm, const FVector& Impulse, double Dt)
{
    if (!Body || !Body->IsDynamic()) return;
    const Chaos::FSolverVec3 DV(Impulse * Body->InvM());
    const Chaos::FSolverVec3 DW = Body->InvI() * Chaos::FSolverVec3(FVector::CrossProduct(Arm, Impulse));
    Body->ApplyTransformDelta(DV * Dt, DW * Dt);
}
Chaos::FPBDSuspensionConstraintHandle* ValidRegistration(Chaos::FPBDRigidsSolver* Solver,
    Chaos::FSuspensionConstraintPhysicsProxy* Proxy)
{
    if (!Solver || !Proxy || Proxy->GetSolverBase() != Solver || !Proxy->GetHandle()) return nullptr;
    auto* Handle = Proxy->GetHandle(); const int32 Index = Handle->GetConstraintIndex();
    auto& Container = Solver->GetSuspensionConstraints();
    return Index >= 0 && Index < Container.NumConstraints() && Container.GetConstraintHandle(Index) == Handle ? Handle : nullptr;
}
}
}

const Chaos::FConstraintHandleTypeID& FAircraftSuspensionConstraintHandle::StaticType()
{
    static const Chaos::FConstraintHandleTypeID Type(TEXT("FAircraftSuspensionConstraint"), &Chaos::FIndexedConstraintHandle::StaticType());
    return Type;
}
Chaos::FParticlePair FAircraftSuspensionConstraintHandle::GetConstrainedParticles() const
{
    return ConcreteContainer()->GetConstrainedParticles(GetConstraintIndex());
}
FAircraftSuspensionConstraints::FAircraftSuspensionConstraints(Chaos::FPBDRigidsSolver* InSolver)
    : FPBDConstraintContainer(FAircraftSuspensionConstraintHandle::StaticType()), Solver(InSolver) {}

TSharedPtr<FAircraftSuspensionConstraints, ESPMode::ThreadSafe> FAircraftSuspensionConstraints::ForSolver(Chaos::FPBDRigidsSolver& InSolver)
{
    check(IsInGameThread());
    InSolver.WaitOnPendingTasks_External();
    FScopeLock Lock(&SuspensionSolver::RegistryLock);
    if (auto* Existing = SuspensionSolver::Registry.Find(&InSolver)) return *Existing;
    auto Container = MakeShared<FAircraftSuspensionConstraints, ESPMode::ThreadSafe>(&InSolver);
    // Evolution retains this address and has no container removal API. The
    // solver teardown event runs after its evolution/tasks have been destroyed.
    InSolver.GetEvolution()->AddConstraintContainer(*Container, 90);
    SuspensionSolver::Registry.Add(&InSolver, Container);
    InSolver.AddTeardownCallback(FSolverTeardown::FDelegate::CreateLambda([Key = &InSolver]()
    {
        FScopeLock TeardownLock(&SuspensionSolver::RegistryLock);
        if (auto* Entry = SuspensionSolver::Registry.Find(Key)) { (*Entry)->DetachSolver(); SuspensionSolver::Registry.Remove(Key); }
    }));
    return Container;
}
void FAircraftSuspensionConstraints::DetachSolver()
{
    Solver = nullptr;
    for (auto& State : Contacts) { State.bEnabled = false; State.Contact = {}; State.Bodies[0] = State.Bodies[1] = nullptr; }
}
int32 FAircraftSuspensionConstraints::AddContact(const TSharedPtr<FAircraftBrakeOwner, ESPMode::ThreadSafe>& Owner,
    Chaos::FSuspensionConstraintPhysicsProxy* Registration)
{
    check(IsInGameThread());
    PrepareTick();
    int32 I = 0;
    for (; I < Contacts.Num(); ++I) if (!Contacts[I].bAllocated) break;
    if (I == Contacts.Num())
    {
        Contacts.AddDefaulted();
        OwnedHandles.Add(MakeUnique<FAircraftSuspensionConstraintHandle>(this, I));
        Handles.Add(OwnedHandles.Last().Get());
        ContactIndices.Add(I);
    }
    auto& State = Contacts[I];
    State = {}; State.bAllocated = true; State.Owner = Owner; State.BodyRegistration = Registration;
    return I;
}
void FAircraftSuspensionConstraints::RemoveFromGraph(int32 I)
{
    if (Solver && Handles[I]->IsInConstraintGraph()) Solver->GetEvolution()->GetIslandManager().RemoveConstraint(Handles[I]);
}
bool FAircraftSuspensionConstraints::SetContact(int32 I, const FAircraftSuspensionContact& Contact)
{
    if (!Contacts.IsValidIndex(I) || !Contacts[I].bAllocated) return false;
    auto& State = Contacts[I];
    auto* Registration = State.BodyRegistration;
    const void* RegistrationHandle = Registration ? Registration->GetHandle() : nullptr;
    const bool bPairChanged = State.Contact.Chassis != Contact.Chassis || State.Contact.Support != Contact.Support;
    if (bPairChanged || State.bPendingGraphRemoval) RemoveFromGraph(I);
    State.bPendingGraphRemoval = false;
    if (bPairChanged || RegistrationHandle != State.FailedRegistration) State.bQuarantined = false;
    State.Contact = Contact; State.Result = {};
    State.Bodies[0] = State.Bodies[1] = nullptr;
    State.bEnabled = !State.bQuarantined && (!State.Owner || !State.Owner->bRetired.Load()) &&
        Contact.Chassis && Contact.Chassis != Contact.Support &&
        Contact.StiffnessNPerM >= 0 && Contact.DampingNsPerM >= 0 &&
        FMath::IsFinite(Contact.StiffnessNPerM) && FMath::IsFinite(Contact.DampingNsPerM) &&
        FMath::IsFinite(Contact.CompressionCm) && !Contact.PointCm.ContainsNaN() &&
        !Contact.Axis.ContainsNaN() && Contact.Axis.IsNormalized();
    if (Solver && State.bEnabled)
    {
        auto BelongsToSolver = [this](Chaos::FGeometryParticleHandle* P)
        { return P && P->PhysicsProxy() && P->PhysicsProxy()->GetSolverBase() == Solver; };
        // Static terrain needs no responding solver body. Preserve its actual
        // identity in Contact for disconnect notifications and diagnostics.
        auto* RegisteredSupport = Contact.Support && Contact.Support->ObjectState() != Chaos::EObjectStateType::Static ? Contact.Support : nullptr;
        auto* NativeHandle = SuspensionSolver::ValidRegistration(Solver, Registration);
        if (!NativeHandle ||
            !BelongsToSolver(Contact.Chassis) || (RegisteredSupport && !BelongsToSolver(RegisteredSupport)) ||
            (Contact.Support && Contact.Support->PhysicsProxy() && !BelongsToSolver(Contact.Support)))
        {
            State.bEnabled = false;
        }
        else
        {
            const auto Pair = NativeHandle->GetConstrainedParticles();
            State.bEnabled = Pair[0] == Contact.Chassis && Pair[1] == RegisteredSupport;
        }
    }
    if (!State.bEnabled) RemoveFromGraph(I);
    return State.bEnabled;
}
void FAircraftSuspensionConstraints::PrepareTick()
{
    for (int32 I = 0; I < Contacts.Num(); ++I)
    {
        auto& State = Contacts[I];
        if (State.bAllocated && State.Owner && State.Owner->bRetired.Load()) RemoveConstraint(I);
        else if (State.bPendingGraphRemoval)
        {
            RemoveFromGraph(I); State.bPendingGraphRemoval = false; State.bEnabled = false;
        }
    }
}
void FAircraftSuspensionConstraints::RemoveConstraint(int32 I)
{
    if (!Contacts.IsValidIndex(I)) return;
    RemoveFromGraph(I); Contacts[I] = {};
}
void FAircraftSuspensionConstraints::SetConstraintEnabled(int32 I, bool bEnabled)
{
    if (!Contacts.IsValidIndex(I) || !Contacts[I].bAllocated) return;
    auto& State = Contacts[I];
    if (!bEnabled)
    {
        RemoveFromGraph(I); State.bEnabled = false; State.Result = {};
        State.Bodies[0] = State.Bodies[1] = nullptr;
        State.bQuarantined = State.bPendingGraphRemoval = false; State.FailedRegistration = nullptr;
    }
    // Enabling must repeat the same acceptance checks, not resurrect a bad row.
    else SetContact(I, State.Contact);
}
bool FAircraftSuspensionConstraints::IsConstraintEnabled(int32 I) const
{
    return Contacts.IsValidIndex(I) && Contacts[I].bAllocated && Contacts[I].bEnabled &&
        (!Contacts[I].Owner || !Contacts[I].Owner->bRetired.Load());
}
Chaos::FParticlePair FAircraftSuspensionConstraints::GetConstrainedParticles(int32 I) const
{
    if (!Contacts.IsValidIndex(I) || !Contacts[I].bAllocated ||
        (Contacts[I].Owner && Contacts[I].Owner->bRetired.Load())) return {nullptr, nullptr};
    return {Contacts[I].Contact.Chassis, Contacts[I].Contact.Support};
}
const FAircraftSuspensionResult& FAircraftSuspensionConstraints::GetResult(int32 I) const
{
    static const FAircraftSuspensionResult Empty;
    return Contacts.IsValidIndex(I) && Contacts[I].bAllocated &&
        (!Contacts[I].Owner || !Contacts[I].Owner->bRetired.Load()) ? Contacts[I].Result : Empty;
}
void FAircraftSuspensionConstraints::ResetConstraints() { for (int32 I = 0; I < Contacts.Num(); ++I) SetConstraintEnabled(I, false); }
void FAircraftSuspensionConstraints::DisconnectConstraints(const TSet<Chaos::FGeometryParticleHandle*>& Removed)
{
    for (int32 I = 0; I < Contacts.Num(); ++I) if (Removed.Contains(Contacts[I].Contact.Chassis) || Removed.Contains(Contacts[I].Contact.Support))
    { SetConstraintEnabled(I, false); Contacts[I].Contact = {}; }
}
void FAircraftSuspensionConstraints::OnDisableParticle(Chaos::FGeometryParticleHandle* Particle)
{
    for (int32 I = 0; I < Contacts.Num(); ++I)
        if (Contacts[I].Contact.Chassis == Particle || Contacts[I].Contact.Support == Particle) SetConstraintEnabled(I, false);
}
void FAircraftSuspensionConstraints::AddConstraintsToGraph(Chaos::Private::FPBDIslandManager& Islands)
{ Islands.AddContainerConstraints(*this); }
void FAircraftSuspensionConstraints::RegisterBodies(int32 I, Chaos::FSolverBodyContainer& Bodies)
{
    auto& S = Contacts[I];
    S.Bodies[0] = S.Bodies[1] = nullptr; S.Result = {};
    if (Solver)
    {
        auto* NativeHandle = SuspensionSolver::ValidRegistration(Solver, S.BodyRegistration);
        if (!NativeHandle) { FailSolve(I); return; }
        auto* ExpectedSupport = S.Contact.Support && S.Contact.Support->ObjectState() != Chaos::EObjectStateType::Static ? S.Contact.Support : nullptr;
        const auto Pair = NativeHandle->GetConstrainedParticles();
        if (Pair[0] != S.Contact.Chassis || Pair[1] != ExpectedSupport)
        { FailSolve(I); return; }
        // Native FindOrAdd also trusts a dynamic particle's cached index.
        // Reject a stale/cross-island index before entering the exported adapter.
        for (int32 Side = 0; Side < 2; ++Side) if (Pair[Side])
            if (auto* Rigid = Pair[Side]->CastToRigidParticle(); Rigid && Rigid->IsDynamic())
            {
                const int32 Index = Rigid->SolverBodyIndex();
                if (Index != INDEX_NONE && (Index < 0 || Index >= Bodies.Num() || Bodies.GetParticle(Index) != Pair[Side]))
                { FailSolve(I); return; }
            }
        int32 RegistrationIndex = NativeHandle->GetConstraintIndex();
        Solver->GetSuspensionConstraints().AddBodies(MakeArrayView(&RegistrationIndex, 1), Bodies);
    }
}
void FAircraftSuspensionConstraints::FailSolve(int32 I)
{
    auto& S = Contacts[I];
    S.bQuarantined = S.bPendingGraphRemoval = true;
    S.FailedRegistration = S.BodyRegistration ? S.BodyRegistration->GetHandle() : nullptr;
    S.Result = {}; S.Bodies[0] = S.Bodies[1] = nullptr;
    S.AccumulatedPushOut = 0;
    // Island tasks own disjoint contacts, but share the graph. Defer edge
    // removal to SetContact/PrepareTick instead of mutating it in this task.
}
void FAircraftSuspensionConstraints::AddBodies(const TArrayView<int32>& Indices, Chaos::FSolverBodyContainer& Bodies)
{
    if (Indices.IsEmpty()) return;
    for (int32 I : Indices) if (!Contacts.IsValidIndex(I)) return;
    for (int32 I : Indices)
    {
        Contacts[I].LookupHead = INDEX_NONE;
        Contacts[I].LookupNext[0] = Contacts[I].LookupNext[1] = INDEX_NONE;
#if WITH_DEV_AUTOMATION_TESTS
        Contacts[I].BodyMatchVisits = 0;
#endif
        if (IsConstraintEnabled(I)) RegisterBodies(I, Bodies);
    }
    // Each range member supplies a bucket and two nodes. Island ranges are
    // disjoint, including when many aircraft share the same dynamic support.
    auto Bucket = [&](Chaos::FGeometryParticleHandle* P) -> int32&
    { return Contacts[Indices[GetTypeHash(P) % uint32(Indices.Num())]].LookupHead; };
    bool bNeedsScan = false;
    for (int32 I : Indices) if (IsConstraintEnabled(I) && !Contacts[I].bQuarantined)
    {
        auto& S = Contacts[I];
        for (int32 B = 0; B < 2; ++B)
        {
            auto* P = B ? S.Contact.Support : S.Contact.Chassis;
            if (!P || (B == 1 && P->ObjectState() == Chaos::EObjectStateType::Static)) continue;
            if (auto* Rigid = P->CastToRigidParticle(); Rigid && Rigid->IsDynamic())
            {
                const int32 Index = Rigid->SolverBodyIndex();
#if WITH_DEV_AUTOMATION_TESTS
                ++S.BodyMatchVisits;
#endif
                if (Index >= 0 && Index < Bodies.Num() && Bodies.GetParticle(Index) == P)
                    S.Bodies[B] = &Bodies.GetSolverBody(Index);
            }
            else
            {
                int32& Head = Bucket(P); S.LookupNext[B] = Head; Head = I * 2 + B; bNeedsScan = true;
            }
        }
    }
    if (bNeedsScan) for (int32 B = 0; B < Bodies.Num(); ++B)
    {
        auto* P = Bodies.GetParticle(B);
#if WITH_DEV_AUTOMATION_TESTS
        ++Contacts[Indices[0]].BodyMatchVisits;
#endif
        for (int32 Node = Bucket(P); Node != INDEX_NONE; )
        {
            auto& S = Contacts[Node / 2]; const int32 Side = Node % 2;
            if ((Side ? S.Contact.Support : S.Contact.Chassis) == P) S.Bodies[Side] = &Bodies.GetSolverBody(B);
            Node = S.LookupNext[Side];
        }
    }
    for (int32 I : Indices) if (IsConstraintEnabled(I) && !Contacts[I].bQuarantined)
    {
        const auto& S = Contacts[I];
        const bool NeedsSupport = S.Contact.Support && S.Contact.Support->ObjectState() != Chaos::EObjectStateType::Static;
        if (!S.Bodies[0] || (NeedsSupport && !S.Bodies[1])) FailSolve(I);
    }
}
void FAircraftSuspensionConstraints::GatherInput(int32 I, double)
{
    auto& S = Contacts[I]; S.AccumulatedPushOut = 0; S.Result = {};
#if WITH_DEV_AUTOMATION_TESTS
    S.AccumulatedChassisAngularImpulse = FVector::ZeroVector;
#endif
    for (int32 B = 0; B < 2; ++B)
        S.LocalPoint[B] = S.Bodies[B] ? FQuat(S.Bodies[B]->R()).UnrotateVector(S.Contact.PointCm - FVector(S.Bodies[B]->X())) : S.Contact.PointCm;
}
void FAircraftSuspensionConstraints::ScatterOutput(int32 I, double Dt)
{
    auto& S = Contacts[I];
    S.Result.bValid = !S.bQuarantined && S.Bodies[0] && FMath::IsFinite(Dt) && Dt > 0;
    S.Result.PushOut = S.Result.bValid ? S.Contact.Axis * S.AccumulatedPushOut : FVector::ZeroVector;
#if WITH_DEV_AUTOMATION_TESTS
    S.Result.ChassisAngularImpulse = S.Result.bValid ? S.AccumulatedChassisAngularImpulse : FVector::ZeroVector;
#endif
    S.Bodies[0] = S.Bodies[1] = nullptr;
}
void FAircraftSuspensionConstraints::Solve(int32 I, double Dt)
{
    auto& S = Contacts[I]; const auto& C = S.Contact;
    if (!S.bEnabled || S.bQuarantined || !S.Bodies[0]) return;
    FVector Arm[2];
    for (int32 B = 0; B < 2; ++B)
        Arm[B] = S.Bodies[B] ? FQuat(S.Bodies[B]->CorrectedQ()).RotateVector(S.LocalPoint[B]) : FVector::ZeroVector;
    const double Mobility = SuspensionSolver::InverseMass(S.Bodies[0], Arm[0], C.Axis) + SuspensionSolver::InverseMass(S.Bodies[1], Arm[1], C.Axis);
    if (!FMath::IsFinite(Mobility) || Mobility <= 0) return;
    const double Separation = FVector::DotProduct(C.Axis,
        (SuspensionSolver::Point(S.Bodies[0], S.LocalPoint[0], true) - SuspensionSolver::Point(S.Bodies[0], S.LocalPoint[0], false)) -
        (SuspensionSolver::Point(S.Bodies[1], S.LocalPoint[1], true) - SuspensionSolver::Point(S.Bodies[1], S.LocalPoint[1], false)));
    // Backward Euler Kelvin-Voigt strut, in Chaos cm/kg/s units:
    // L = h^2 k (x0 - separation) - h c separation, L = h * impulse.
    // Solve its residual against the TOTAL accumulated L. Further iterations
    // converge the same physical equation rather than reapplying a spring.
    const double Elastic = Dt * Dt * C.StiffnessNPerM;
    const double ComplianceDenominator = Elastic + Dt * C.DampingNsPerM;
    const double Delta = (Elastic * C.CompressionCm - ComplianceDenominator * Separation - S.AccumulatedPushOut) /
        (1 + ComplianceDenominator * Mobility);
    // Massless wheel/ground support is unilateral: it cannot pull on terrain.
    const double Next = FMath::Max(0., S.AccumulatedPushOut + Delta);
    const FVector Impulse = C.Axis * ((Next - S.AccumulatedPushOut) / Dt);
#if WITH_DEV_AUTOMATION_TESTS
    S.AccumulatedChassisAngularImpulse += FVector::CrossProduct(Arm[0], Impulse);
#endif
    SuspensionSolver::Apply(S.Bodies[0], Arm[0], Impulse, Dt);
    SuspensionSolver::Apply(S.Bodies[1], Arm[1], -Impulse, Dt);
    S.AccumulatedPushOut = Next;
}
void FAircraftSuspensionConstraints::SolveRange(const TArrayView<int32>& Indices, double Dt)
{
    if (!FMath::IsFinite(Dt) || Dt <= 0) return;
    for (int32 I : Indices) if (!Contacts.IsValidIndex(I)) return;
    // Converge shared-wheel coupling without allocating island scratch. This
    // bound controls work only; no force or damping coefficient depends on it.
    constexpr int32 MaximumSweeps = 64;
    for (int32 Sweep = 0; Sweep < MaximumSweeps; ++Sweep)
    {
        double LargestChange = 0, LargestPushOut = 1;
        for (int32 N = 0; N < Indices.Num(); ++N)
        {
            const int32 I = Indices[(Sweep & 1) ? Indices.Num() - 1 - N : N];
            const double Before = Contacts[I].AccumulatedPushOut;
            Solve(I, Dt);
            LargestChange = FMath::Max(LargestChange, FMath::Abs(Contacts[I].AccumulatedPushOut - Before));
            LargestPushOut = FMath::Max(LargestPushOut, FMath::Abs(Contacts[I].AccumulatedPushOut));
        }
        constexpr double RelativeTolerance = 8. * std::numeric_limits<Chaos::FSolverReal>::epsilon();
        if (LargestChange <= RelativeTolerance * LargestPushOut) break;
    }
}
// Scene and island solvers share the same accumulated constitutive equation.
void FAircraftSuspensionConstraints::AddBodies(Chaos::FSolverBodyContainer& B) { AddBodies(ContactIndices, B); }
void FAircraftSuspensionConstraints::GatherInput(Chaos::FReal Dt) { GatherInput(ContactIndices, Dt); }
void FAircraftSuspensionConstraints::GatherInput(const TArrayView<int32>& Indices, Chaos::FReal Dt)
{ for (int32 I : Indices) if (IsConstraintEnabled(I)) GatherInput(I, Dt); }
void FAircraftSuspensionConstraints::ScatterOutput(Chaos::FReal Dt) { ScatterOutput(ContactIndices, Dt); }
void FAircraftSuspensionConstraints::ScatterOutput(const TArrayView<int32>& Indices, Chaos::FReal Dt)
{ for (int32 I : Indices) if (IsConstraintEnabled(I)) ScatterOutput(I, Dt); }
void FAircraftSuspensionConstraints::ApplyPositionConstraints(Chaos::FReal Dt, int32 It, int32 N)
{ ApplyPositionConstraints(ContactIndices, Dt, It, N); }
void FAircraftSuspensionConstraints::ApplyPositionConstraints(const TArrayView<int32>& Indices, Chaos::FReal Dt, int32, int32)
{ SolveRange(Indices, Dt); }
void FAircraftSuspensionConstraints::ApplyVelocityConstraints(Chaos::FReal, int32, int32) {}
void FAircraftSuspensionConstraints::ApplyVelocityConstraints(const TArrayView<int32>&, Chaos::FReal, int32, int32) {}
