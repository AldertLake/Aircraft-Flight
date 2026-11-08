// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "CoreMinimal.h"
#include "Physics/PhysicsInterfaceCore.h"

// Game-thread ownership only. Explicit constraint release stays in the
// component's synchronized physics-state teardown, before this storage dies.
struct FAircraftGearConstraintStorage
{
    TArray<FPhysicsConstraintHandle> Handles;
};
