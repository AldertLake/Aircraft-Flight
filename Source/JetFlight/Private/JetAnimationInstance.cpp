#include "JetAnimationInstance.h"
#include "JetMovementCore.h"
#include "Engine/Engine.h" //maybe
#include "Animation/AnimInstanceProxy.h"
#include "Animation/AnimSequence.h"
#include "Animation/AnimCurveTypes.h"   
#include "Animation/AnimAttributes.h"    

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
        JetPawnReff = JetPawn;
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
    if (!JetPawnReff.IsValid())
    {
        // Pawn was destroyed or reassigned - return with cached data
        return;
    }

    // Safe to access jet pawn data now
    AnimationRates = JetPawnReff->GetJetLocalAnimationRates();
	bIsJetFlying = JetPawnReff->IsJetFlying();
}

FJetAnimRates UJetAnimationInstance::GetAnimationRates() const {
	return AnimationRates;
}

bool UJetAnimationInstance::IsJetFlying() const {
	return bIsJetFlying;
}

AJetMovementCore* UJetAnimationInstance::GetJetReference() const {
	return JetPawnReff.Get();
}


void FAnimNode_JetController::EvaluateSkeletalControl_AnyThread(FComponentSpacePoseContext& Output, TArray<FBoneTransform>& OutBoneTransforms)
{
	// 1. SAFE ACCESS VIA GETTERS
	UJetAnimationInstance* AnimInst = Cast<UJetAnimationInstance>(Output.AnimInstanceProxy->GetAnimInstanceObject());
	if (!AnimInst) return;

	// Use Public Getter for Jet Reference
	AJetMovementCore* JetCore = AnimInst->GetJetReference();
	if (!JetCore) return;

	const UJetAnimConfig* Config = JetCore->GetJetAnimationConfiguration();
	if (!Config) return;

	// Use Public Getter for Rates
	const FJetAnimRates Rates = AnimInst->GetAnimationRates();

	// Access Core Data
	const FBoneContainer& BoneContainer = Output.Pose.GetPose().GetBoneContainer();
	const FReferenceSkeleton& RefSkeleton = Output.AnimInstanceProxy->GetSkeleton()->GetReferenceSkeleton();

	// 2. PERFORMANCE: Validate Cache
	// If the LOD changed or Skeleton updated, we must wipe the cache.
	if (BoneContainer.GetSerialNumber() != CachedBoneContainerSerialNumber)
	{
		BoneIndexCache.Reset();
		CachedBoneContainerSerialNumber = BoneContainer.GetSerialNumber();
	}

	// 3. LOGIC: Use a Map to Accumulate Transforms
	// This prevents duplicates and allows mixing Pitch+Roll on the same bone.
	TMap<FCompactPoseBoneIndex, FTransform> BoneMap;

	// --- HELPER LAMBDA: PROCESS SURFACE GROUP ---
	auto ProcessGroup = [&](const TArray<FJetSurfaceConfig>& Surfaces, float Rate)
		{
			if (Surfaces.IsEmpty()) return;

			for (const FJetSurfaceConfig& Surface : Surfaces)
			{
				// A. RESOLVE BONE INDEX (Cached Lookup)
				int32 MeshBoneIndex = INDEX_NONE;

				if (const int32* CachedIndex = BoneIndexCache.Find(Surface.BoneName))
				{
					MeshBoneIndex = *CachedIndex;
				}
				else
				{
					// Expensive Lookup (Runs only once per bone per LOD)
					MeshBoneIndex = RefSkeleton.FindBoneIndex(Surface.BoneName);
					BoneIndexCache.Add(Surface.BoneName, MeshBoneIndex);
				}

				if (MeshBoneIndex == INDEX_NONE) continue;

				// B. CONVERT TO COMPACT INDEX
				const FCompactPoseBoneIndex BoneIndex = BoneContainer.MakeCompactPoseIndex(FMeshPoseBoneIndex(MeshBoneIndex));
				if (BoneIndex == INDEX_NONE) continue;

				// C. CALCULATE TRANSFORM
				if (Surface.TargetType == EJetBindingType::BoneRotation)
				{
					// Calculate Rotation
					const FRotator TargetRot = FMath::Lerp(Surface.MinRotation, Surface.MaxRotation, Rate);
					const FQuat AdditionalRotation = TargetRot.Quaternion();

					// Find or Add to Map
					FTransform* ExistingTrans = BoneMap.Find(BoneIndex);

					if (ExistingTrans)
					{
						// CASE 1: Bone already moved (Accumulate or Overwrite)
						if (Surface.bAccumulate)
						{
							// Get Parent Transform
							const FCompactPoseBoneIndex ParentIndex = BoneContainer.GetParentBoneIndex(BoneIndex);
							FTransform ParentTM = (ParentIndex != INDEX_NONE) ? Output.Pose.GetComponentSpaceTransform(ParentIndex) : FTransform::Identity;

							// Convert to Local -> Rotate -> Back to Component
							FTransform Local = ExistingTrans->GetRelativeTransform(ParentTM);
							Local.SetRotation(Local.GetRotation() * AdditionalRotation);
							*ExistingTrans = Local * ParentTM;
						}
						else
						{
							// Overwrite Logic
							FTransform CSTransform = Output.Pose.GetComponentSpaceTransform(BoneIndex);
							const FCompactPoseBoneIndex ParentIndex = BoneContainer.GetParentBoneIndex(BoneIndex);
							FTransform ParentTM = (ParentIndex != INDEX_NONE) ? Output.Pose.GetComponentSpaceTransform(ParentIndex) : FTransform::Identity;

							FTransform Local = CSTransform.GetRelativeTransform(ParentTM);
							Local.SetRotation(Local.GetRotation() * AdditionalRotation);
							*ExistingTrans = Local * ParentTM;
						}
					}
					else
					{
						// CASE 2: First touch
						FTransform CSTransform = Output.Pose.GetComponentSpaceTransform(BoneIndex);
						const FCompactPoseBoneIndex ParentIndex = BoneContainer.GetParentBoneIndex(BoneIndex);
						FTransform ParentTM = (ParentIndex != INDEX_NONE) ? Output.Pose.GetComponentSpaceTransform(ParentIndex) : FTransform::Identity;

						FTransform Local = CSTransform.GetRelativeTransform(ParentTM);
						Local.SetRotation(Local.GetRotation() * AdditionalRotation);
						BoneMap.Add(BoneIndex, Local * ParentTM);
					}
				}
				else if (Surface.TargetType == EJetBindingType::BoneScale)
				{
					// Scale Logic
					const FVector TargetScale = FMath::Lerp(Surface.MinScale, Surface.MaxScale, Rate);
					FTransform* ExistingTrans = BoneMap.Find(BoneIndex);

					FTransform CSTransform = (ExistingTrans) ? *ExistingTrans : Output.Pose.GetComponentSpaceTransform(BoneIndex);
					const FCompactPoseBoneIndex ParentIndex = BoneContainer.GetParentBoneIndex(BoneIndex);
					FTransform ParentTM = (ParentIndex != INDEX_NONE) ? Output.Pose.GetComponentSpaceTransform(ParentIndex) : FTransform::Identity;

					FTransform Local = CSTransform.GetRelativeTransform(ParentTM);
					Local.SetScale3D(TargetScale);

					if (ExistingTrans) *ExistingTrans = Local * ParentTM;
					else BoneMap.Add(BoneIndex, Local * ParentTM);
				}
			}
		};

	// 4. EXECUTE GROUPS
	ProcessGroup(Config->PitchSurfaces, Rates.PitchRate);
	ProcessGroup(Config->RollSurfaces, Rates.RollRate);
	ProcessGroup(Config->YawSurfaces, Rates.YawRate);
	ProcessGroup(Config->FlapsSurfaces, Rates.FlapsRate);
	ProcessGroup(Config->AirbrakeSurfaces, Rates.AirbrakeRate);
	ProcessGroup(Config->WheelsRetractSurfaces, Rates.WheelsRetractRate);
	ProcessGroup(Config->BrakeSurfaces, Rates.BrakeRate);
	ProcessGroup(Config->ThrottleSurfaces, Rates.ThrottleRate);
	ProcessGroup(Config->TurbofanSurfaces, Rates.TurbofanRate);

	// 5. FINALIZE OUTPUT
	OutBoneTransforms.Reserve(BoneMap.Num());
	for (auto& Elem : BoneMap)
	{
		OutBoneTransforms.Add(FBoneTransform(Elem.Key, Elem.Value));
	}

	// 6. CRITICAL FIX: SORT BY BONE INDEX
	OutBoneTransforms.Sort([](const FBoneTransform& A, const FBoneTransform& B)
		{
			return A.BoneIndex < B.BoneIndex;
		});
}