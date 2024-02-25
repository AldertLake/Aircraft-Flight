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
	UJetAnimationInstance* AnimInst = Cast<UJetAnimationInstance>(Output.AnimInstanceProxy->GetAnimInstanceObject());
	if (!AnimInst) return;

	AJetMovementCore* Jet = AnimInst->GetJetReference();
	if (!IsValid(Jet)) return;          // or: if (!Jet) return;

	const UJetAnimConfig* Config = Jet->GetJetAnimationConfiguration();
	if (!Config) return;

	const FJetAnimRates& Rates = AnimInst->GetAnimationRates();

	// Process All Groups
	ProcessSurfaceGroup(Config->PitchSurfaces, Rates.PitchRate, Output, OutBoneTransforms);
	ProcessSurfaceGroup(Config->RollSurfaces, Rates.RollRate, Output, OutBoneTransforms);
	ProcessSurfaceGroup(Config->YawSurfaces, Rates.YawRate, Output, OutBoneTransforms);
	ProcessSurfaceGroup(Config->FlapsSurfaces, Rates.FlapsRate, Output, OutBoneTransforms);
	ProcessSurfaceGroup(Config->AirbrakeSurfaces, Rates.AirbrakeRate, Output, OutBoneTransforms);
	ProcessSurfaceGroup(Config->WheelsRetractSurfaces, Rates.WheelsRetractRate, Output, OutBoneTransforms);
	ProcessSurfaceGroup(Config->BrakeSurfaces, Rates.BrakeRate, Output, OutBoneTransforms);
	ProcessSurfaceGroup(Config->ThrottleSurfaces, Rates.ThrottleRate, Output, OutBoneTransforms);
	ProcessSurfaceGroup(Config->TurbofanSurfaces, Rates.TurbofanRate, Output, OutBoneTransforms);

	OutBoneTransforms.Sort([](const FBoneTransform& A, const FBoneTransform& B)
		{
			return A.BoneIndex < B.BoneIndex;
		});
}

void FAnimNode_JetController::ProcessSurfaceGroup(const TArray<FJetSurfaceConfig>& Surfaces, float Rate, FComponentSpacePoseContext& Output, TArray<FBoneTransform>& OutBoneTransforms)
{
	if (Surfaces.IsEmpty()) return;

	for (const FJetSurfaceConfig& Surface : Surfaces)
	{
		switch (Surface.TargetType)
		{
		case EJetBindingType::BoneRotation:
			ApplyBoneRotation(Surface, Rate, Output, OutBoneTransforms);
			break;
		case EJetBindingType::BoneScale:
			ApplyBoneScale(Surface, Rate, Output, OutBoneTransforms);
			break;
		}
	}
}

void FAnimNode_JetController::ApplyBoneRotation(const FJetSurfaceConfig& Surface, float Rate, FComponentSpacePoseContext& Output, TArray<FBoneTransform>& OutBoneTransforms)
{
	const FBoneContainer& BoneContainer = Output.Pose.GetPose().GetBoneContainer();
	const int32 MeshBoneIndex = Output.AnimInstanceProxy->GetSkeleton()->GetReferenceSkeleton().FindBoneIndex(Surface.BoneName);

	if (MeshBoneIndex == INDEX_NONE) return;
	const FCompactPoseBoneIndex BoneIndex = BoneContainer.MakeCompactPoseIndex(FMeshPoseBoneIndex(MeshBoneIndex));
	if (BoneIndex == INDEX_NONE) return;

	// Math: Lerp Rotator -> Quat
	// This works for multi-axis (Pitch+Roll+Yaw) simultaneously
	const FRotator TargetRot = FMath::Lerp(Surface.MinRotation, Surface.MaxRotation, Rate);
	const FQuat DesiredRotation = TargetRot.Quaternion();

	// Local Space Logic
	FTransform CSTransform = Output.Pose.GetComponentSpaceTransform(BoneIndex);
	const FCompactPoseBoneIndex ParentIndex = BoneContainer.GetParentBoneIndex(BoneIndex);
	FTransform ParentCSTransform = (ParentIndex != INDEX_NONE) ? Output.Pose.GetComponentSpaceTransform(ParentIndex) : FTransform::Identity;

	FTransform LocalTransform = CSTransform.GetRelativeTransform(ParentCSTransform);
	LocalTransform.SetRotation(LocalTransform.GetRotation() * DesiredRotation); // Additive Rotation

	OutBoneTransforms.Add(FBoneTransform(BoneIndex, LocalTransform * ParentCSTransform));
}


void FAnimNode_JetController::ApplyBoneScale(const FJetSurfaceConfig& Surface, float Rate, FComponentSpacePoseContext& Output, TArray<FBoneTransform>& OutBoneTransforms)
{
	const FBoneContainer& BoneContainer = Output.Pose.GetPose().GetBoneContainer();
	const int32 MeshBoneIndex = Output.AnimInstanceProxy->GetSkeleton()->GetReferenceSkeleton().FindBoneIndex(Surface.BoneName);

	if (MeshBoneIndex == INDEX_NONE) return;
	const FCompactPoseBoneIndex BoneIndex = BoneContainer.MakeCompactPoseIndex(FMeshPoseBoneIndex(MeshBoneIndex));
	if (BoneIndex == INDEX_NONE) return;

	// Math: Lerp Vector
	const FVector TargetScale = FMath::Lerp(Surface.MinScale, Surface.MaxScale, Rate);

	// Local Space Logic
	FTransform CSTransform = Output.Pose.GetComponentSpaceTransform(BoneIndex);
	const FCompactPoseBoneIndex ParentIndex = BoneContainer.GetParentBoneIndex(BoneIndex);
	FTransform ParentCSTransform = (ParentIndex != INDEX_NONE) ? Output.Pose.GetComponentSpaceTransform(ParentIndex) : FTransform::Identity;

	FTransform LocalTransform = CSTransform.GetRelativeTransform(ParentCSTransform);
	LocalTransform.SetScale3D(TargetScale); // Override Scale

	OutBoneTransforms.Add(FBoneTransform(BoneIndex, LocalTransform * ParentCSTransform));
}