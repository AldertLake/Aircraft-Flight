// JetMovementCore.cpp
#include "JetMovementCore.h"
#include "Net/UnrealNetwork.h"
#include "Kismet/GameplayStatics.h"
#include "Components/PrimitiveComponent.h"

// 1. REPLICATION SETUP
void AJetMovementCore::GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const
{
    Super::GetLifetimeReplicatedProps(OutLifetimeProps);

    DOREPLIFETIME(AJetMovementCore, TargetThrottle);
    DOREPLIFETIME(AJetMovementCore, ThrottleInput);
    DOREPLIFETIME(AJetMovementCore, YawInput);
    DOREPLIFETIME(AJetMovementCore, RollInput);
    DOREPLIFETIME(AJetMovementCore, PitchInput);
    DOREPLIFETIME(AJetMovementCore, BrakeInput);
    DOREPLIFETIME(AJetMovementCore, JetAnimData);
    DOREPLIFETIME(AJetMovementCore, bIsEngineOn);
    DOREPLIFETIME(AJetMovementCore, FlapMode);
    DOREPLIFETIME(AJetMovementCore, CustomFlap);
    DOREPLIFETIME(AJetMovementCore, bAreWheelsRetracted);
}