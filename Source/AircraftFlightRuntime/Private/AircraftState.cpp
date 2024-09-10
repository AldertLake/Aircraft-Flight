// ---------------------------------------------------
// Copyright (c) 2025 AldertLake. All Rights Reserved.
// GitHub:   https://github.com/AldertLake/
// Support:  https://ko-fi.com/aldertlake
// ---------------------------------------------------

//THIS FILE IS USED TO DEFINE STATIC FUNCTIONS 
//RETURNING A SPECIFIC DATA OR STATE ABOUT THE JET

#include "AircraftComponent.h"
#include "AircraftAnimationInstance.h"
#include "ChaosWheeledVehicleMovementComponent.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"
//#include "Chaos/PhysicsSolver.h"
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


/*
FAircraftAnimRate AAircraftPawn::GetJetCurrentAnimationRates() const
{
    if (JetAnimationInstance)
    {
        return JetAnimationInstance.Get()->GetAnimationRates();
    }

    return FAircraftAnimRate{};
}

UJetAnimConfig* AAircraftPawn::GetJetAnimationConfiguration() const {
    return GetVehicleMovementComponent() ? GetVehicleMovementComponent()->AnimationConfiguration : nullptr;
}

UFixedWingFlightConfig* AAircraftPawn::GetFlightConfiguration() const
{
    if (auto* VMC = GetVehicleMovementComponent())
    {
        if (VMC->FlightConfiguration)
        {
            return VMC->FlightConfiguration;
        }
    }

    const_cast<AAircraftPawn*>(this)->PrintError(TEXT("FlightConfiguration Asset Is Not Valid !"));
    return nullptr;
}

FAircraftAnimRate AAircraftPawn::GetJetLocalAnimationRates() const {
    return AnimationRates;
}

*/

