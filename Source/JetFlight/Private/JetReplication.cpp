#include "JetAircraftPawn.h"
#include "Net/UnrealNetwork.h"

void AJetAircraftPawn::GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const
{
    Super::GetLifetimeReplicatedProps(OutLifetimeProps);

    DOREPLIFETIME(AJetAircraftPawn, PlayerInput);
    DOREPLIFETIME(AJetAircraftPawn, AnimationRates);

}