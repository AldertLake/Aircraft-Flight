// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Aircraft/AircraftRootBodyPolicy.h"
#include "Components/SkeletalMeshComponent.h"
#include "Engine/World.h"
#include "PhysicsEngine/BodyInstance.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"

bool FAircraftRootBodyPolicy::Acquire(USkeletalMeshComponent& InMesh)
{
    check(IsInGameThread());
    if(Actor || !InMesh.GetWorld() || !InMesh.GetWorld()->GetPhysicsScene())return false;
    auto* Body=InMesh.GetBodyInstance();const auto Candidate=Body?Body->GetPhysicsActor():nullptr;
    if(!Candidate)return false;
    bool Accepted=false;
    FPhysicsCommand::ExecuteWrite(Candidate,[&](const FPhysicsActorHandle& Handle)
    {
        auto& Native=Handle->GetGameThreadAPI();
        const auto State=Native.ObjectState();
        if(Native.Disabled() || (State!=Chaos::EObjectStateType::Dynamic && State!=Chaos::EObjectStateType::Sleeping))return;
        Previous=Native.SleepType();
        if(Previous!=Chaos::ESleepType::NeverSleep)Native.SetSleepType(Chaos::ESleepType::NeverSleep);
        Accepted=true;
    });
    if(Accepted){Mesh=&InMesh;Actor=Candidate;}
    return Accepted;
}
void FAircraftRootBodyPolicy::Release()
{
    check(IsInGameThread());
    // A physics-created delegate invalidates this lease before binding a replacement body.
    auto* Target=Mesh.Get();
    // A detached/retiring scene cannot supply the external physics write lock.
    // The actor is no longer a safe policy target; invalidate without dereferencing it.
    if(!Target || !Target->GetWorld() || !Target->GetWorld()->GetPhysicsScene()){Invalidate();return;}
    auto* Body=Target->GetBodyInstance();
    const auto Current=Body?Body->GetPhysicsActor():nullptr;
    if(Current && Current==Actor)
        FPhysicsCommand::ExecuteWrite(Current,[&](const FPhysicsActorHandle& Handle)
        {
            auto& Native=Handle->GetGameThreadAPI();
            // Preserve a later external author's policy change. Never force sleep or alter velocity.
            if(Native.SleepType()==Chaos::ESleepType::NeverSleep && Previous!=Chaos::ESleepType::NeverSleep)Native.SetSleepType(Previous);
        });
    Invalidate();
}
