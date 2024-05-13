#include "AircraftAnimationInstance.h"
#include "AircraftComponent.h"
#include "Engine/Engine.h" //maybe
#include "Animation/AnimInstanceProxy.h"
#include "Animation/AnimSequence.h"
#include "Animation/AnimCurveTypes.h"   
#include "Animation/AnimAttributes.h"

/* Helper im using to print errors */
namespace AircraftAnimationDebug
{
	void PrintError(const FString& ErrorMessage)
	{
		// Print to log with ERROR prefix (appears red)
		UE_LOG(LogTemp, Error, TEXT("%s"), *ErrorMessage);

		// Print to screen
		if (UWorld* World = GEngine->GetWorld())
		{
			if (World && World->IsGameWorld() && GEngine)
			{
				GEngine->AddOnScreenDebugMessage(
					-1,
					10.f,
					FColor::Red,
					*ErrorMessage
				);
			}
		}
	}
}

void UFixedWingAnimationInstance::NativeInitializeAnimation()
{
    
    APawn* OwningPawn = TryGetPawnOwner();

    if (!OwningPawn)
    {
        return;
    }

    AAircraftPawn* JetPawn = Cast<AAircraftPawn>(OwningPawn);

    if (JetPawn)
    {
        JetPawnReff = JetPawn;
    }
    else
    {
        AircraftAnimationDebug::PrintError(TEXT("ERROR: UFixedWingAnimationInstance cast failed! Are you using the wrong Pawn?"));
    }
    
}

void UFixedWingAnimationInstance::NativeUpdateAnimation(float DeltaTime)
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

FJetAnimRates UFixedWingAnimationInstance::GetAnimationRates() const {
	return AnimationRates;
}

bool UFixedWingAnimationInstance::IsJetFlying() const {
	return bIsJetFlying;
}

AAircraftPawn* UFixedWingAnimationInstance::GetJetReference() const {
	return JetPawnReff.Get();
}

void FAnimNode_JetController::EvaluateSkeletalControl_AnyThread(FComponentSpacePoseContext& Output, TArray<FBoneTransform>& OutBoneTransforms)
{
	// 1. SAFE ACCESS
	UFixedWingAnimationInstance* AnimInst = Cast<UFixedWingAnimationInstance>(Output.AnimInstanceProxy->GetAnimInstanceObject());
	if (!AnimInst) return;

	AAircraftPawn* JetCore = AnimInst->GetJetReference();
	if (!JetCore) return;

	const UJetAnimConfig* Config = JetCore->GetJetAnimationConfiguration();
	if (!Config) return;

	const FJetAnimRates Rates = AnimInst->GetAnimationRates();

	const FBoneContainer& BoneContainer = Output.Pose.GetPose().GetBoneContainer();
	const FReferenceSkeleton& RefSkeleton = Output.AnimInstanceProxy->GetSkeleton()->GetReferenceSkeleton();

	// Grab DeltaTime natively for accurate RPM spin
	const float DeltaTime = Output.AnimInstanceProxy->GetDeltaSeconds();

	// 2. PERFORMANCE CACHE
	if (BoneContainer.GetSerialNumber() != CachedBoneContainerSerialNumber)
	{
		BoneIndexCache.Reset();
		CachedBoneContainerSerialNumber = BoneContainer.GetSerialNumber();
	}

	// 3. LOGIC: Transform Accumulator Map
	TMap<FCompactPoseBoneIndex, FTransform> BoneMap;

	// --- CONTROL SURFACES LAMBDA ---
	auto ProcessGroup = [&](const TArray<FJetSurfaceConfig>& Surfaces, float Rate)
		{
			for (const FJetSurfaceConfig& Surface : Surfaces)
			{
				int32 MeshBoneIndex = INDEX_NONE;
				if (const int32* CachedIndex = BoneIndexCache.Find(Surface.BoneName)) MeshBoneIndex = *CachedIndex;
				else
				{
					MeshBoneIndex = RefSkeleton.FindBoneIndex(Surface.BoneName);
					BoneIndexCache.Add(Surface.BoneName, MeshBoneIndex);
				}

				if (MeshBoneIndex == INDEX_NONE) continue;

				const FCompactPoseBoneIndex BoneIndex = BoneContainer.MakeCompactPoseIndex(FMeshPoseBoneIndex(MeshBoneIndex));
				if (BoneIndex == INDEX_NONE) continue;

				FTransform* ExistingTrans = BoneMap.Find(BoneIndex);
				FTransform CSTransform = ExistingTrans ? *ExistingTrans : Output.Pose.GetComponentSpaceTransform(BoneIndex);

				const FCompactPoseBoneIndex ParentIndex = BoneContainer.GetParentBoneIndex(BoneIndex);
				FTransform ParentTM = (ParentIndex != INDEX_NONE) ? Output.Pose.GetComponentSpaceTransform(ParentIndex) : FTransform::Identity;
				FTransform Local = CSTransform.GetRelativeTransform(ParentTM);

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

				if (ExistingTrans) *ExistingTrans = Local * ParentTM;
				else BoneMap.Add(BoneIndex, Local * ParentTM);
			}
		};

	// --- TURBOFANS / PROPELLERS LAMBDA ---
	auto ProcessTurbofans = [&](const TArray<FJetTurbofanConfig>& Fans, float Rate)
		{
			for (const FJetTurbofanConfig& Fan : Fans)
			{
				int32 MeshBoneIndex = INDEX_NONE;
				if (const int32* CachedIndex = BoneIndexCache.Find(Fan.BoneName)) MeshBoneIndex = *CachedIndex;
				else
				{
					MeshBoneIndex = RefSkeleton.FindBoneIndex(Fan.BoneName);
					BoneIndexCache.Add(Fan.BoneName, MeshBoneIndex);
				}

				if (MeshBoneIndex == INDEX_NONE) continue;

				const FCompactPoseBoneIndex BoneIndex = BoneContainer.MakeCompactPoseIndex(FMeshPoseBoneIndex(MeshBoneIndex));
				if (BoneIndex == INDEX_NONE) continue;

				// Fetch or initialize persistent angle
				float& CurrentAngle = PersistentSpinAngles.FindOrAdd(Fan.BoneName);

				// Only calculate step if engine is active (Saves CPU, but still applies last known angle so it doesn't snap back)
				if (Rate > 0.001f)
				{
					const float DegreesPerSecond = (Fan.MaxRPM * 360.0f) / 60.0f;
					const float Step = DegreesPerSecond * Rate * DeltaTime;
					CurrentAngle = FMath::Fmod(CurrentAngle + Step, 360.0f); // Prevents float precision death
				}

				FRotator FanRotator = FRotator::ZeroRotator;
				switch (Fan.SpinAxis)
				{
				case ETurbofanAxis::RollAxis:  FanRotator.Roll = CurrentAngle; break;
				case ETurbofanAxis::PitchAxis: FanRotator.Pitch = CurrentAngle; break;
				case ETurbofanAxis::YawAxis:   FanRotator.Yaw = CurrentAngle; break;
				}
				const FQuat AdditionalRotation = FanRotator.Quaternion();

				FTransform* ExistingTrans = BoneMap.Find(BoneIndex);
				FTransform CSTransform = ExistingTrans ? *ExistingTrans : Output.Pose.GetComponentSpaceTransform(BoneIndex);
				const FCompactPoseBoneIndex ParentIndex = BoneContainer.GetParentBoneIndex(BoneIndex);
				FTransform ParentTM = (ParentIndex != INDEX_NONE) ? Output.Pose.GetComponentSpaceTransform(ParentIndex) : FTransform::Identity;

				FTransform Local = CSTransform.GetRelativeTransform(ParentTM);
				if (Fan.bAccumulate) Local.SetRotation(Local.GetRotation() * AdditionalRotation);
				else Local.SetRotation(AdditionalRotation);

				if (ExistingTrans) *ExistingTrans = Local * ParentTM;
				else BoneMap.Add(BoneIndex, Local * ParentTM);
			}
		};

	// 4. EXECUTE GROUPS (Optimized)
	if (!Config->PitchBones.IsEmpty())         ProcessGroup(Config->PitchBones, Rates.PitchRate);
	if (!Config->RollBones.IsEmpty())          ProcessGroup(Config->RollBones, Rates.RollRate);
	if (!Config->YawBones.IsEmpty())           ProcessGroup(Config->YawBones, Rates.YawRate);
	if (!Config->FlapsBones.IsEmpty())         ProcessGroup(Config->FlapsBones, Rates.FlapsRate);
	if (!Config->AirBrakeBones.IsEmpty())      ProcessGroup(Config->AirBrakeBones, Rates.AirbrakeRate);
	if (!Config->WheelsRetractBones.IsEmpty()) ProcessGroup(Config->WheelsRetractBones, Rates.WheelsRetractRate);
	if (!Config->BrakeBones.IsEmpty())         ProcessGroup(Config->BrakeBones, Rates.BrakeRate);
	if (!Config->ThrottleBones.IsEmpty())      ProcessGroup(Config->ThrottleBones, Rates.ThrottleRate);
	if (!Config->EngineBones.IsEmpty())        ProcessGroup(Config->EngineBones, Rates.EngineRate);

	// Execute Turbofans
	if (!Config->TurbofanBones.IsEmpty())      ProcessTurbofans(Config->TurbofanBones, Rates.TurbofanRate);

	// 5. FINALIZE & SORT (Crash Prevention)
	OutBoneTransforms.Reserve(BoneMap.Num());
	for (const auto& Elem : BoneMap)
	{
		OutBoneTransforms.Add(FBoneTransform(Elem.Key, Elem.Value));
	}

	OutBoneTransforms.Sort([](const FBoneTransform& A, const FBoneTransform& B)
		{
			return A.BoneIndex < B.BoneIndex;
		});
}
