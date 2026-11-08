// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "LandingGear/AircraftBrakeConstraints.h"
#include "LandingGear/AircraftGearMath.h"
#include "PBDRigidsSolver.h"
#include "Misc/ScopeLock.h"
#include "PhysicsProxy/SuspensionConstraintProxy.h"
#include <limits>

namespace
{
FCriticalSection RegistryLock;
TMap<Chaos::FPBDRigidsSolver*, TSharedPtr<FAircraftBrakeConstraints, ESPMode::ThreadSafe>> Registry;

FVector Point(const Chaos::FSolverBody* Body, const FVector& Local, bool bCorrected)
{
    if (!Body) return Local;
    return FVector(bCorrected ? Body->CorrectedP() : Body->X()) +
        FQuat(bCorrected ? Body->CorrectedQ() : Body->R()).RotateVector(Local);
}
FVector PointVelocity(const Chaos::FSolverBody* Body, const FVector& Local)
{
    if (!Body) return FVector::ZeroVector;
    const FVector Arm = FQuat(Body->CorrectedQ()).RotateVector(Local);
    return FVector(Body->V()) + FVector::CrossProduct(FVector(Body->W()), Arm);
}
double InverseMass(const Chaos::FSolverBody* Body, const FVector& Arm, const FVector& Axis)
{
    if (!Body || !Body->IsDynamic()) return 0;
    const Chaos::FSolverVec3 Cross(FVector::CrossProduct(Arm, Axis));
    return Body->InvM() + FVector::DotProduct(FVector(Cross), FVector(Body->InvI() * Cross));
}
void Apply(Chaos::FSolverBody* Body, const FVector& Arm, const FVector& Impulse, double Dt, bool bPosition)
{
    if (!Body || !Body->IsDynamic()) return;
    const Chaos::FSolverVec3 DV(Impulse * Body->InvM());
    const Chaos::FSolverVec3 DW = Body->InvI() * Chaos::FSolverVec3(FVector::CrossProduct(Arm, Impulse));
    if (bPosition) Body->ApplyTransformDelta(DV * Dt, DW * Dt);
    else Body->ApplyVelocityDelta(DV, DW);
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

const Chaos::FConstraintHandleTypeID& FAircraftBrakeConstraintHandle::StaticType()
{
    static const Chaos::FConstraintHandleTypeID Type(TEXT("FAircraftBrakeConstraint"), &Chaos::FIndexedConstraintHandle::StaticType());
    return Type;
}
Chaos::FParticlePair FAircraftBrakeConstraintHandle::GetConstrainedParticles() const
{
    return ConcreteContainer()->GetConstrainedParticles(GetConstraintIndex());
}
FAircraftBrakeConstraints::FAircraftBrakeConstraints(Chaos::FPBDRigidsSolver* InSolver)
    : FPBDConstraintContainer(FAircraftBrakeConstraintHandle::StaticType()), Solver(InSolver) {}

TSharedPtr<FAircraftBrakeConstraints, ESPMode::ThreadSafe> FAircraftBrakeConstraints::ForSolver(Chaos::FPBDRigidsSolver& InSolver)
{
    check(IsInGameThread());
    InSolver.WaitOnPendingTasks_External();
    FScopeLock Lock(&RegistryLock);
    if (auto* Existing = Registry.Find(&InSolver)) return *Existing;
    auto Container = MakeShared<FAircraftBrakeConstraints, ESPMode::ThreadSafe>(&InSolver);
    // Evolution retains this address and has no container removal API. The
    // solver teardown event runs after its evolution/tasks have been destroyed.
    InSolver.GetEvolution()->AddConstraintContainer(*Container, 100);
    Registry.Add(&InSolver, Container);
    InSolver.AddTeardownCallback(FSolverTeardown::FDelegate::CreateLambda([Key = &InSolver]()
    {
        FScopeLock TeardownLock(&RegistryLock);
        if (auto* Entry = Registry.Find(Key)) { (*Entry)->DetachSolver(); Registry.Remove(Key); }
    }));
    return Container;
}
void FAircraftBrakeConstraints::DetachSolver()
{
    Solver = nullptr;
    for (auto& State : Contacts) { State.bEnabled = false; State.Contact = {}; State.Bodies[0] = State.Bodies[1] = nullptr; }
}
int32 FAircraftBrakeConstraints::AddContact(const TSharedPtr<FAircraftBrakeOwner, ESPMode::ThreadSafe>& Owner,
    Chaos::FSuspensionConstraintPhysicsProxy* Registration)
{
    check(IsInGameThread());
    PrepareTick();
    int32 I = 0;
    for (; I < Contacts.Num(); ++I) if (!Contacts[I].bAllocated) break;
    if (I == Contacts.Num())
    {
        Contacts.AddDefaulted();
        OwnedHandles.Add(MakeUnique<FAircraftBrakeConstraintHandle>(this, I));
        Handles.Add(OwnedHandles.Last().Get());
        ContactIndices.Add(I);
    }
    auto& State = Contacts[I];
    State = {}; State.bAllocated = true; State.Owner = Owner; State.BodyRegistration = Registration;
    return I;
}
void FAircraftBrakeConstraints::RemoveFromGraph(int32 I)
{
    if (Solver && Handles[I]->IsInConstraintGraph()) Solver->GetEvolution()->GetIslandManager().RemoveConstraint(Handles[I]);
}
bool FAircraftBrakeConstraints::SetContact(int32 I, const FAircraftBrakeContact& Contact)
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
        Contact.MaximumBrakeForceN > 0 && Contact.GripN > 0 &&
        FMath::IsFinite(Contact.MaximumBrakeForceN) && FMath::IsFinite(Contact.GripN) &&
        FMath::IsFinite(Contact.LateralForceN) && FMath::IsFinite(Contact.SkidRetention) &&
        !Contact.PointCm.ContainsNaN() && !Contact.Longitudinal.ContainsNaN() && !Contact.Lateral.ContainsNaN();
    if (Solver && State.bEnabled)
    {
        auto BelongsToSolver = [this](Chaos::FGeometryParticleHandle* P)
        { return P && P->PhysicsProxy() && P->PhysicsProxy()->GetSolverBase() == Solver; };
        // Static terrain needs no responding solver body. Preserve its actual
        // identity in Contact for disconnect notifications and diagnostics.
        auto* RegisteredSupport = Contact.Support && Contact.Support->ObjectState() != Chaos::EObjectStateType::Static ? Contact.Support : nullptr;
        auto* NativeHandle = ValidRegistration(Solver, Registration);
        if (!NativeHandle ||
            !BelongsToSolver(Contact.Chassis) || (RegisteredSupport && !BelongsToSolver(RegisteredSupport)) ||
            (Contact.Support && Contact.Support->PhysicsProxy() && !BelongsToSolver(Contact.Support)))
        {
            State.bEnabled = false;
        }
        else
        {
            auto Pair = NativeHandle->GetConstrainedParticles();
            if (Pair[1] != RegisteredSupport)
            {
                Registration->UpdateTargetOnPhysicsThread(Solver, Contact.PointCm,
                    RegisteredSupport ? RegisteredSupport->PhysicsProxy() : nullptr, FVector::UpVector, false);
                Pair = NativeHandle->GetConstrainedParticles();
            }
            State.bEnabled = Pair[0] == Contact.Chassis && Pair[1] == RegisteredSupport;
        }
    }
    if (!State.bEnabled) RemoveFromGraph(I);
    return State.bEnabled;
}
void FAircraftBrakeConstraints::PrepareTick()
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
void FAircraftBrakeConstraints::RemoveConstraint(int32 I)
{
    if (!Contacts.IsValidIndex(I)) return;
    RemoveFromGraph(I); Contacts[I] = {};
}
void FAircraftBrakeConstraints::SetConstraintEnabled(int32 I, bool bEnabled)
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
bool FAircraftBrakeConstraints::IsConstraintEnabled(int32 I) const
{
    return Contacts.IsValidIndex(I) && Contacts[I].bAllocated && Contacts[I].bEnabled &&
        (!Contacts[I].Owner || !Contacts[I].Owner->bRetired.Load());
}
Chaos::FParticlePair FAircraftBrakeConstraints::GetConstrainedParticles(int32 I) const
{
    if (!Contacts.IsValidIndex(I) || !Contacts[I].bAllocated ||
        (Contacts[I].Owner && Contacts[I].Owner->bRetired.Load())) return {nullptr, nullptr};
    return {Contacts[I].Contact.Chassis, Contacts[I].Contact.Support};
}
const FAircraftBrakeResult& FAircraftBrakeConstraints::GetResult(int32 I) const
{
    static const FAircraftBrakeResult Empty;
    return Contacts.IsValidIndex(I) && Contacts[I].bAllocated &&
        (!Contacts[I].Owner || !Contacts[I].Owner->bRetired.Load()) ? Contacts[I].Result : Empty;
}
void FAircraftBrakeConstraints::ResetConstraints() { for (int32 I = 0; I < Contacts.Num(); ++I) SetConstraintEnabled(I, false); }
void FAircraftBrakeConstraints::DisconnectConstraints(const TSet<Chaos::FGeometryParticleHandle*>& Removed)
{
    for (int32 I = 0; I < Contacts.Num(); ++I) if (Removed.Contains(Contacts[I].Contact.Chassis) || Removed.Contains(Contacts[I].Contact.Support))
    { SetConstraintEnabled(I, false); Contacts[I].Contact = {}; }
}
void FAircraftBrakeConstraints::OnDisableParticle(Chaos::FGeometryParticleHandle* Particle)
{
    for (int32 I = 0; I < Contacts.Num(); ++I)
        if (Contacts[I].Contact.Chassis == Particle || Contacts[I].Contact.Support == Particle) SetConstraintEnabled(I, false);
}
void FAircraftBrakeConstraints::AddConstraintsToGraph(Chaos::Private::FPBDIslandManager& Islands)
{ Islands.AddContainerConstraints(*this); }
void FAircraftBrakeConstraints::RegisterBodies(int32 I, Chaos::FSolverBodyContainer& Bodies)
{
    auto& S = Contacts[I];
    S.Bodies[0] = S.Bodies[1] = nullptr; S.Result = {};
    if (Solver)
    {
        auto* NativeHandle = ValidRegistration(Solver, S.BodyRegistration);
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
void FAircraftBrakeConstraints::FailSolve(int32 I)
{
    auto& S = Contacts[I];
    S.bQuarantined = S.bPendingGraphRemoval = true;
    S.FailedRegistration = S.BodyRegistration ? S.BodyRegistration->GetHandle() : nullptr;
    S.Result = {}; S.Bodies[0] = S.Bodies[1] = nullptr;
    S.PositionImpulse = S.VelocityImpulse = S.LateralPositionImpulse = S.LateralVelocityImpulse = 0;
    // Island tasks own disjoint contacts, but share the graph. Defer edge
    // removal to SetContact/PrepareTick instead of mutating it in this task.
}
void FAircraftBrakeConstraints::AddBodies(const TArrayView<int32>& Indices, Chaos::FSolverBodyContainer& Bodies)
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
void FAircraftBrakeConstraints::GatherInput(int32 I, double)
{
    auto& S = Contacts[I]; S.PositionImpulse = S.VelocityImpulse = S.LateralPositionImpulse = S.LateralVelocityImpulse = 0; S.Result = {};
    for (int32 B = 0; B < 2; ++B)
        S.LocalPoint[B] = S.Bodies[B] ? FQuat(S.Bodies[B]->R()).UnrotateVector(S.Contact.PointCm - FVector(S.Bodies[B]->X())) : S.Contact.PointCm;
}
void FAircraftBrakeConstraints::ScatterOutput(int32 I, double Dt)
{
    auto& S = Contacts[I];
    if (S.bQuarantined || !S.Bodies[0] || !FMath::IsFinite(Dt) || Dt <= 0)
    { S.Result = {}; S.Bodies[0] = S.Bodies[1] = nullptr; return; }
    S.Result.bValid = true;
    S.Result.LongitudinalForceN = (S.PositionImpulse + S.VelocityImpulse) / (100 * Dt);
    S.Result.RelativeSpeedCmS = FVector::DotProduct(PointVelocity(S.Bodies[0], S.LocalPoint[0]) - PointVelocity(S.Bodies[1], S.LocalPoint[1]), S.Contact.Longitudinal);
    if (!FMath::IsFinite(S.Result.LongitudinalForceN) || !FMath::IsFinite(S.Result.RelativeSpeedCmS))
    { FailSolve(I); return; }
    S.Bodies[0] = S.Bodies[1] = nullptr;
}
void FAircraftBrakeConstraints::Solve(int32 I, double Dt, bool bPosition)
{
    auto& S = Contacts[I]; const auto& C = S.Contact;
    if (!S.bEnabled || S.bQuarantined || !S.Bodies[0] || !FMath::IsFinite(Dt) || Dt <= 0) return;
    FVector Arm[2]; for (int32 B = 0; B < 2; ++B) Arm[B] = S.Bodies[B] ? FQuat(S.Bodies[B]->CorrectedQ()).RotateVector(S.LocalPoint[B]) : FVector::ZeroVector;
    const double K = InverseMass(S.Bodies[0], Arm[0], C.Longitudinal) + InverseMass(S.Bodies[1], Arm[1], C.Longitudinal);
    if (!FMath::IsFinite(K) || K <= 0) return;
    const FVector Relative = bPosition ?
        ((Point(S.Bodies[0], S.LocalPoint[0], true) - Point(S.Bodies[0], S.LocalPoint[0], false)) -
         (Point(S.Bodies[1], S.LocalPoint[1], true) - Point(S.Bodies[1], S.LocalPoint[1], false))) / Dt :
        PointVelocity(S.Bodies[0], S.LocalPoint[0]) - PointVelocity(S.Bodies[1], S.LocalPoint[1]);
    const double Old = S.PositionImpulse + S.VelocityImpulse;
    const double Desired = Old - FVector::DotProduct(Relative, C.Longitudinal) / K;
    const double TorqueBound = C.MaximumBrakeForceN * 100 * Dt;
    double LongN = FMath::Clamp(Desired, -TorqueBound, TorqueBound) / (100 * Dt);
    double LatN = C.LateralForceN;
    if (C.bAntiSkidOperational)
        S.Result.bAntiSkidActive |= AircraftGearMath::ApplyAntiSkidBrakeLimit(C.GripN, LatN, LongN);
    S.Result.bGripClipped |= AircraftGearMath::ApplyFrictionCircle(C.GripN, double(C.SkidRetention), LongN, LatN);
    const double New = LongN * 100 * Dt;
    const double DeltaX = New - Old;
    // Constitutive lateral demand is applied once as an impulse, rather than
    // once per solver iteration. It shares this wheel's friction circle.
    const double DeltaY = LatN * 100 * Dt - (S.LateralPositionImpulse + S.LateralVelocityImpulse);
    const FVector Impulse = C.Longitudinal * DeltaX + C.Lateral * DeltaY;
    Apply(S.Bodies[0], Arm[0], Impulse, Dt, bPosition);
    Apply(S.Bodies[1], Arm[1], -Impulse, Dt, bPosition);
#if WITH_DEV_AUTOMATION_TESTS
    if(C.bCaptureBalance)
    {
        S.Result.ImpulseWorldNs += Impulse * .01;
        S.Result.AngularImpulseWorldNms += FVector::CrossProduct(Arm[0],Impulse) * .0001;
    }
#endif
    if (bPosition) { S.PositionImpulse += DeltaX; S.LateralPositionImpulse += DeltaY; }
    else { S.VelocityImpulse += DeltaX; S.LateralVelocityImpulse += DeltaY; }
}

void FAircraftBrakeConstraints::SolveRange(const TArrayView<int32>& Indices, double Dt, bool bPosition)
{
    if (!FMath::IsFinite(Dt) || Dt <= 0) return;
    for (int32 I : Indices) if (!Contacts.IsValidIndex(I)) return;
    // Locally converge the bounded tangential system on the shared bodies.
    // Native iterations still couple this block to suspension/hull constraints.
    // Alternating order reduces wheel-order bias; only net impulses accumulate.
    constexpr int32 MaximumSweeps = 64;
    for (int32 Sweep = 0; Sweep < MaximumSweeps; ++Sweep)
    {
        double LargestChange = 0, LargestImpulse = 1;
        for (int32 N = 0; N < Indices.Num(); ++N)
        {
            const int32 I = Indices[(Sweep & 1) ? Indices.Num() - 1 - N : N];
            const auto& S = Contacts[I];
            if (!S.bEnabled || S.bQuarantined || !S.Bodies[0]) continue;
#if WITH_DEV_AUTOMATION_TESTS
            Contacts[I].LastSweepCount = Sweep + 1;
#endif
            const double BeforeX = S.PositionImpulse + S.VelocityImpulse;
            const double BeforeY = S.LateralPositionImpulse + S.LateralVelocityImpulse;
            Solve(I, Dt, bPosition);
            const double AfterX = S.PositionImpulse + S.VelocityImpulse;
            const double AfterY = S.LateralPositionImpulse + S.LateralVelocityImpulse;
            LargestChange = FMath::Max(LargestChange, FMath::Max(FMath::Abs(AfterX - BeforeX), FMath::Abs(AfterY - BeforeY)));
            LargestImpulse = FMath::Max(LargestImpulse, FMath::Max(FMath::Abs(AfterX), FMath::Abs(AfterY)));
        }
        // The body correction/velocity storage is FSolverReal, even when
        // contact projection is double. Allow eight solver ULPs for roundoff.
        constexpr double RelativeTolerance = 8. * std::numeric_limits<Chaos::FSolverReal>::epsilon();
        if (LargestChange <= RelativeTolerance * LargestImpulse) break;
    }
}

// Scene and island solvers use the same equations and shared solver bodies.
#define AIRCRAFT_BRAKE_RANGE(Name, Args, Call) \
void FAircraftBrakeConstraints::Name Args { for (int32 I : Indices) if (IsConstraintEnabled(I)) Call; }
void FAircraftBrakeConstraints::AddBodies(Chaos::FSolverBodyContainer& B) { AddBodies(ContactIndices, B); }
void FAircraftBrakeConstraints::GatherInput(Chaos::FReal Dt) { GatherInput(ContactIndices, Dt); }
AIRCRAFT_BRAKE_RANGE(GatherInput, (const TArrayView<int32>& Indices, Chaos::FReal Dt), GatherInput(I, Dt))
void FAircraftBrakeConstraints::ScatterOutput(Chaos::FReal Dt) { ScatterOutput(ContactIndices, Dt); }
AIRCRAFT_BRAKE_RANGE(ScatterOutput, (const TArrayView<int32>& Indices, Chaos::FReal Dt), ScatterOutput(I, Dt))
void FAircraftBrakeConstraints::ApplyPositionConstraints(Chaos::FReal Dt, int32 It, int32 N) { ApplyPositionConstraints(ContactIndices, Dt, It, N); }
void FAircraftBrakeConstraints::ApplyPositionConstraints(const TArrayView<int32>& Indices, Chaos::FReal Dt, int32, int32) { SolveRange(Indices, Dt, true); }
void FAircraftBrakeConstraints::ApplyVelocityConstraints(Chaos::FReal Dt, int32 It, int32 N) { ApplyVelocityConstraints(ContactIndices, Dt, It, N); }
void FAircraftBrakeConstraints::ApplyVelocityConstraints(const TArrayView<int32>& Indices, Chaos::FReal Dt, int32, int32) { SolveRange(Indices, Dt, false); }
#undef AIRCRAFT_BRAKE_RANGE
