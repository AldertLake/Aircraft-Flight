#include "AircraftComponent.h"
#include "Net/UnrealNetwork.h"

void UAircraftComponent::GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const
{
    Super::GetLifetimeReplicatedProps(OutLifetimeProps);

    DOREPLIFETIME(UAircraftComponent, PlayerInput);
    DOREPLIFETIME(UAircraftComponent, AnimationRates);
}

void AAircraftPawn::GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const
{
    Super::GetLifetimeReplicatedProps(OutLifetimeProps);
}

