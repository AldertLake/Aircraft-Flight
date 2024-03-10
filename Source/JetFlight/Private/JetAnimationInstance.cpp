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
	// 1. SAFE ACCESS
	UJetAnimationInstance* AnimInst = Cast<UJetAnimationInstance>(Output.AnimInstanceProxy->GetAnimInstanceObject());
	if (!AnimInst) return;

	AJetMovementCore* JetCore = AnimInst->GetJetReference();
	if (!JetCore) return;

	const UJetAnimConfig* Config = JetCore->GetJetAnimationConfiguration();
	if (!Config) return;

	const FJetAnimRates Rates = AnimInst->GetAnimationRates();

	const FBoneContainer& BoneContainer = Output.Pose.GetPose().GetBoneContainer();
	const FReferenceSkeleton& RefSkeleton = Output.AnimInstanceProxy->GetSkeleton()->GetReferenceSkeleton();

	// 2. PERFORMANCE CACHE: Validate Skeleton Update
	if (BoneContainer.GetSerialNumber() != CachedBoneContainerSerialNumber)
	{
		BoneIndexCache.Reset();
		CachedBoneContainerSerialNumber = BoneContainer.GetSerialNumber();
	}

	// 3. LOGIC: Transform Accumulator Map
	TMap<FCompactPoseBoneIndex, FTransform> BoneMap;

	// --- CORE LAMBDA ---
	auto ProcessGroup = [&](const TArray<FJetSurfaceConfig>& Surfaces, float Rate)
		{
			for (const FJetSurfaceConfig& Surface : Surfaces)
			{
				// A. Fast Cache Lookup
				int32 MeshBoneIndex = INDEX_NONE;
				if (const int32* CachedIndex = BoneIndexCache.Find(Surface.BoneName))
				{
					MeshBoneIndex = *CachedIndex;
				}
				else
				{
					MeshBoneIndex = RefSkeleton.FindBoneIndex(Surface.BoneName);
					BoneIndexCache.Add(Surface.BoneName, MeshBoneIndex);
				}

				if (MeshBoneIndex == INDEX_NONE) continue;

				const FCompactPoseBoneIndex BoneIndex = BoneContainer.MakeCompactPoseIndex(FMeshPoseBoneIndex(MeshBoneIndex));
				if (BoneIndex == INDEX_NONE) continue;

				// B. Resolve Base Space (Get existing modification or base pose)
				FTransform* ExistingTrans = BoneMap.Find(BoneIndex);
				FTransform CSTransform = ExistingTrans ? *ExistingTrans : Output.Pose.GetComponentSpaceTransform(BoneIndex);

				const FCompactPoseBoneIndex ParentIndex = BoneContainer.GetParentBoneIndex(BoneIndex);
				FTransform ParentTM = (ParentIndex != INDEX_NONE) ? Output.Pose.GetComponentSpaceTransform(ParentIndex) : FTransform::Identity;

				FTransform Local = CSTransform.GetRelativeTransform(ParentTM);

				// C. Apply Transformations based on Mode & Accumulation
				if (Surface.TargetType == EJetBindingType::BoneRotation)
				{
					const FQuat TargetRot = FMath::Lerp(Surface.MinRotation, Surface.MaxRotation, Rate).Quaternion();
					if (Surface.bAccumulate) Local.SetRotation(Local.GetRotation() * TargetRot);
					else Local.SetRotation(TargetRot);
				}
				else if (Surface.TargetType == EJetBindingType::BoneLocation)
				{
					const FVector TargetLoc = FMath::Lerp(Surface.MinLocation, Surface.MaxLocation, Rate);
					if (Surface.bAccumulate) Local.AddToTranslation(TargetLoc);
					else Local.SetTranslation(TargetLoc);
				}
				else if (Surface.TargetType == EJetBindingType::BoneScale)
				{
					const FVector TargetScale = FMath::Lerp(Surface.MinScale, Surface.MaxScale, Rate);
					if (Surface.bAccumulate) Local.SetScale3D(Local.GetScale3D() * TargetScale);
					else Local.SetScale3D(TargetScale);
				}

				// D. Save Back to Component Space
				if (ExistingTrans) *ExistingTrans = Local * ParentTM;
				else BoneMap.Add(BoneIndex, Local * ParentTM);
			}
		};

	// 4. EXECUTE GROUPS (Optimized: Skip function call entirely if array is empty)
	if (!Config->PitchBones.IsEmpty())         ProcessGroup(Config->PitchBones, Rates.PitchRate);
	if (!Config->RollBones.IsEmpty())          ProcessGroup(Config->RollBones, Rates.RollRate);
	if (!Config->YawBones.IsEmpty())           ProcessGroup(Config->YawBones, Rates.YawRate);
	if (!Config->FlapsBones.IsEmpty())         ProcessGroup(Config->FlapsBones, Rates.FlapsRate);
	if (!Config->AirBrakeBones.IsEmpty())      ProcessGroup(Config->AirBrakeBones, Rates.AirbrakeRate);
	if (!Config->WheelsRetractBones.IsEmpty()) ProcessGroup(Config->WheelsRetractBones, Rates.WheelsRetractRate);
	if (!Config->BrakeBones.IsEmpty())         ProcessGroup(Config->BrakeBones, Rates.BrakeRate);
	if (!Config->ThrottleBones.IsEmpty())      ProcessGroup(Config->ThrottleBones, Rates.ThrottleRate);
	if (!Config->EngineBones.IsEmpty())        ProcessGroup(Config->EngineBones, Rates.EngineRate);

	// 5. FINALIZE (Push to Array)
	OutBoneTransforms.Reserve(BoneMap.Num());
	for (const auto& Elem : BoneMap)
	{
		OutBoneTransforms.Add(FBoneTransform(Elem.Key, Elem.Value));
	}

	// 6. CRITICAL CRASH FIX: Sort by Bone Index
	OutBoneTransforms.Sort([](const FBoneTransform& A, const FBoneTransform& B)
		{
			return A.BoneIndex < B.BoneIndex;
		});
}