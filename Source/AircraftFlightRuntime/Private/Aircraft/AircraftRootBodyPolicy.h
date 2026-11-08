// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "CoreMinimal.h"
#include "Physics/PhysicsInterfaceCore.h"
#include "Chaos/ParticleHandle.h"
class USkeletalMeshComponent;

// GT-only lease on one root body's external sleep policy. Never dereference a saved stale actor.
struct FAircraftRootBodyPolicy
{
    TWeakObjectPtr<USkeletalMeshComponent> Mesh;
    FPhysicsActorHandle Actor=nullptr;
    Chaos::ESleepType Previous=Chaos::ESleepType::MaterialSleep;
    bool Acquire(USkeletalMeshComponent& InMesh);
    void Release();
    void Invalidate(){Mesh.Reset();Actor=nullptr;}
};
