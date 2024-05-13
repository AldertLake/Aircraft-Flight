#include "AircraftComponent.h"
#include "Net/UnrealNetwork.h"

void AAircraftPawn::GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const
{
    Super::GetLifetimeReplicatedProps(OutLifetimeProps);

    DOREPLIFETIME(AAircraftPawn, PlayerInput);
    DOREPLIFETIME(AAircraftPawn, AnimationRates);

}
