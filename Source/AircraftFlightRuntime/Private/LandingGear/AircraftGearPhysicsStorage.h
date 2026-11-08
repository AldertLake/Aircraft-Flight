// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "LandingGear/AircraftBrakeConstraints.h"
#include "LandingGear/AircraftSuspensionConstraints.h"
#include "Simulation/AircraftPhysicsTypes.h"
#include "Simulation/PhysicsSceneQueries.h"
struct FAircraftGearPhysicsStorage
{
    TSharedPtr<FAircraftBrakeConstraints, ESPMode::ThreadSafe> Brakes;
    TSharedPtr<FAircraftBrakeOwner, ESPMode::ThreadSafe> BrakeOwner = MakeShared<FAircraftBrakeOwner, ESPMode::ThreadSafe>();
    TSharedPtr<FAircraftSuspensionConstraints, ESPMode::ThreadSafe> Springs;
    int32 SpringContacts[16];
    bool SpringContactsUpdated[16]{};
    int32 BrakeContacts[16];
    bool BrakeContactsUpdated[16]{};
    FAircraftGearPhysicsStorage() { for (int32& Index : BrakeContacts) Index = INDEX_NONE; for (int32& Index : SpringContacts) Index = INDEX_NONE; }
    FAircraftCurveTablePoolPhysics Curves;
    FAircraftCurveHandle Steering[16], Lateral[16];
    struct FAntiRoll { int32 FirstWheelIndex=0, SecondWheelIndex=0; float RollbarScaling=0; };
    TArray<FAntiRoll, TFixedAllocator<120>> AntiRollPairs;
    FAircraftGroundQueryFilter Filter;
};
