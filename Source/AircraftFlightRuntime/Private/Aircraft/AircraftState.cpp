// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Aircraft/AircraftComponent.h"
#include "Animation/AircraftAnimationInstance.h"
#include "ChaosWheeledVehicleMovementComponent.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"
#include "Physics/PhysicsInterfaceCore.h"
#include "PBDRigidsSolver.h"

// DEBUG FUNCTIONS ------ //

void UAircraftComponent::PrintError(FString ErrorText)
{
#if WITH_EDITOR
    if (GEngine && bEnableDebugMode)
    {
        const FString FormattedError = FString::Printf(TEXT("Error: %s"), *ErrorText);
        GEngine->AddOnScreenDebugMessage(-1, 3.f, FColor::Red, FormattedError);
    }
#endif
}




bool UAircraftComponent::GetEngineOutput(int32 EngineIndex, FAircraftEngineOutput& OutEngine) const
{
    OutEngine={};
    if(!AircraftSystemsOutput.EngineOutputs.IsValidIndex(EngineIndex))return false;
    OutEngine=AircraftSystemsOutput.EngineOutputs[EngineIndex];return true;
}
