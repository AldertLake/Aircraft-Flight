// JetMovementCore.cpp
#include "JetMovementCore.h"
#include "Net/UnrealNetwork.h"
//#include "Kismet/GameplayStatics.h"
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
    DOREPLIFETIME(AJetMovementCore, AirBrakeInput);
    DOREPLIFETIME(AJetMovementCore, AnimationRates);
    DOREPLIFETIME(AJetMovementCore, bIsEngineOn);
    DOREPLIFETIME(AJetMovementCore, FlapsState);
    DOREPLIFETIME(AJetMovementCore, bAreWheelsRetracted);

    /*
    DOREPLIFETIME_CONDITION(AJetMovementCore, AOA, COND_OwnerOnly);
    DOREPLIFETIME_CONDITION(AJetMovementCore, AppliedGForce, COND_OwnerOnly);
    DOREPLIFETIME_CONDITION(AJetMovementCore, TurnRateDeg, COND_OwnerOnly);
    DOREPLIFETIME_CONDITION(AJetMovementCore, SlipAngleDeg, COND_OwnerOnly);
    DOREPLIFETIME_CONDITION(AJetMovementCore, StallAlpha, COND_OwnerOnly);
    DOREPLIFETIME_CONDITION(AJetMovementCore, bIsStalling, COND_OwnerOnly);
    */
}