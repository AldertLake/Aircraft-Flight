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
    // Validate pawn reference is still valid - handles dynamic possession changes
    if (!FighterJetInstance.IsValid())
    {
        // Pawn was destroyed or reassigned - return with cached data
        return;
    }

    // Safe to access jet pawn data now
    JetAnimCache = FighterJetInstance->GetJetLocalAnimationData();
    bIsFlying = FighterJetInstance->IsJetFlying();
    bIsEngineOn = FighterJetInstance->GetJetEngineState();
}