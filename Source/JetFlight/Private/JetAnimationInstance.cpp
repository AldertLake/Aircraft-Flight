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


// Constructor
FAnimNode_JetAnimation::FAnimNode_JetAnimation()
{
    // Default settings
}

// 1. Evaluate (Run every frame)
void FAnimNode_JetAnimation::EvaluateSkeletalControl_AnyThread(FComponentSpacePoseContext& Output, TArray<FBoneTransform>& OutBoneTransforms)
{
    // DO NOTHING: The pose passes through automatically.
    // Later, you will put your bone math here.
}

// 2. Validity Check
bool FAnimNode_JetAnimation::IsValidToEvaluate(const USkeleton* Skeleton, const FBoneContainer& RequiredBones)
{
    // Return true so the node is always active
    return true;
}