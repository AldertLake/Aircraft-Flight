#include "AircraftComponent.h"
#include "Net/UnrealNetwork.h"

void UAircraftComponent::GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const
{
    Super::GetLifetimeReplicatedProps(OutLifetimeProps);

    DOREPLIFETIME(UAircraftComponent, FlightControlInput);
    DOREPLIFETIME(UAircraftComponent, AnimationRates);
    DOREPLIFETIME(UAircraftComponent, AircraftSystemsOutput);
}

void AAircraftPawn::GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const
{
    Super::GetLifetimeReplicatedProps(OutLifetimeProps);
}

