#include "JetAnimationInstance.h"
#include "JetMovementCore.h"
#include "Engine/Engine.h" 

void UJetAnimationInstance::NativeInitializeAnimation()
{
    
    APawn* OwningPawn = TryGetPawnOwner();

    if (!OwningPawn)
    {
        return;
    }

    AJetMovementCore* JetPawn = Cast<AJetMovementCore>(OwningPawn);

    if (JetPawn)
    {
        FighterJetInstance = JetPawn;
    }
    else
    {

        UWorld* World = GetWorld();
        if (World && World->IsGameWorld())
        {
            if (GEngine)
            {
                GEngine->AddOnScreenDebugMessage(
                    -1,
                    10.f,
                    FColor::Red,
                    TEXT("ERROR: UJetAnimationInstance cast failed! Are you using the wrong Pawn?")
                );
            }
        }
    }
    
}

void UJetAnimationInstance::NativeUpdateAnimation(float DeltaTime)
{

    if (FighterJetInstance.IsValid())
    {

        JetAnimCache = FighterJetInstance.Get()->JetAnimData;

        bIsFlying = FighterJetInstance.Get()->bIsFlying;

        bIsEngineOn = FighterJetInstance.Get()->bIsEngineOn;

 
    }

}