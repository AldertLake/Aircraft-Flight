#include "AircraftAnimationInstance.h"
#include "AircraftComponent.h"
#include "AircraftGearSystem.h"
#include "Engine/Engine.h" //maybe
#include "Animation/AnimInstanceProxy.h"
#include "Animation/AnimSequence.h"
#include "Animation/AnimCurveTypes.h"   
#include "Animation/AnimAttributes.h"
#include "AnimationRuntime.h"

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



void UAircraftAnimationInstance::NativeInitializeAnimation()
{
    APawn* OwningPawn = TryGetPawnOwner();

    if (!OwningPawn)
    {
        return;
    }

    UAircraftComponent* Component = OwningPawn->FindComponentByClass<UAircraftComponent>();

    if (Component)
    {
        AircraftComponentRef = Component;
    }
    else
    {
        AircraftAnimationDebug::PrintError(TEXT("ERROR: UAircraftAnimationInstance could not find UAircraftComponent on the Pawn!"));
    }
}

void UAircraftAnimationInstance::NativeUpdateAnimation(float DeltaTime)
{
    // Validate component reference is still valid - handles dynamic possession changes
    if (!AircraftComponentRef.IsValid())
    {
        return;
    }

    // Safe to access jet pawn data now
    AnimationRates = AircraftComponentRef->GetJetCurrentAnimationRates();
	bIsJetFlying = AircraftComponentRef->AreWheelsOnGround() == false; // flying if wheels are NOT on ground

    // Populate gear wheel animation data from gear system output
    if (AircraftComponentRef.IsValid() && AircraftComponentRef->IsGearSystemEnabled())
    {
        const FGearSystemOutput& GearOutput = AircraftComponentRef->GetGearOutput();
        const TArray<FAircraftWheelSetup>& GearSetups = AircraftComponentRef->GetGearWheelSetups();
        
        if (GearWheelAnimData.Num() != GearSetups.Num())
        {
            GearWheelAnimData.SetNum(GearSetups.Num());
            for (int32 i = 0; i < GearSetups.Num(); ++i)
            {
                GearWheelAnimData[i].BoneName = GearSetups[i].BoneName;
                GearWheelAnimData[i].LocOffset = FVector::ZeroVector;
                GearWheelAnimData[i].RotOffset = FRotator::ZeroRotator;
            }
        }

        for (int32 i = 0; i < GearWheelAnimData.Num() && i < GearOutput.Wheels.Num(); ++i)
        {
            const FGearWheelOutput& WheelOut = GearOutput.Wheels[i];
            FWheelAnimationData& AnimData = GearWheelAnimData[i];
            
            // Steering angle -> Yaw rotation
            AnimData.RotOffset.Yaw = WheelOut.SteeringAngle;
            // Wheel spin -> Pitch rotation  
            AnimData.RotOffset.Pitch = WheelOut.RotationAngle;
            AnimData.RotOffset.Roll = 0.0f;
            
            // Suspension offset -> Translation along suspension axis
            const FVector SuspensionAxis = GearSetups[i].WheelConfig.SuspensionAxis;
            AnimData.LocOffset = -SuspensionAxis * WheelOut.SuspensionOffset;
        }
    }
    else
    {
        GearWheelAnimData.Empty();
    }
}


FJetAnimRates UAircraftAnimationInstance::GetAnimationRates() const {
	return AnimationRates;
}

bool UAircraftAnimationInstance::IsJetFlying() const {
	return bIsJetFlying;
}

UAircraftComponent* UAircraftAnimationInstance::GetAircraftComponent() const {
	return AircraftComponentRef.Get();
}

void FAnimNode_AircraftAnimation::EvaluateSkeletalControl_AnyThread(FComponentSpacePoseContext& Output, TArray<FBoneTransform>& OutBoneTransforms)
{
	// 1. SAFE ACCESS
	UAircraftAnimationInstance* AnimInst = Cast<UAircraftAnimationInstance>(Output.AnimInstanceProxy->GetAnimInstanceObject());
	if (!AnimInst) return;

	UAircraftComponent* JetCore = AnimInst->GetAircraftComponent();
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


// =============================================================================
//  FAnimNode_GearController — Gear Wheel Bone Animation
//  Adapted from FAnimNode_WheelController in ChaosVehicles plugin
// =============================================================================

void FAnimNode_GearController::Initialize_AnyThread(const FAnimationInitializeContext& Context)
{
    FAnimNode_SkeletalControlBase::Initialize_AnyThread(Context);
    AnimInstanceProxy = Cast<UAircraftAnimationInstance>(Context.AnimInstanceProxy->GetAnimInstanceObject());
}

void FAnimNode_GearController::InitializeBoneReferences(const FBoneContainer& RequiredBones)
{
    if (!AnimInstanceProxy) return;
    
    const TArray<FWheelAnimationData>& WheelAnimData = AnimInstanceProxy->GetGearWheelAnimData();
    const int32 NumWheels = WheelAnimData.Num();
    WheelBones.Empty(NumWheels);

    for (int32 WheelIndex = 0; WheelIndex < NumWheels; ++WheelIndex)
    {
        FGearBoneLookup& Entry = WheelBones.AddDefaulted_GetRef();
        Entry.WheelIndex = WheelIndex;
        Entry.BoneReference.BoneName = WheelAnimData[WheelIndex].BoneName;
        Entry.BoneReference.Initialize(RequiredBones);
    }

    // Sort by bone index for correct evaluation order
    WheelBones.Sort([](const FGearBoneLookup& A, const FGearBoneLookup& B)
    {
        return A.BoneReference.BoneIndex < B.BoneReference.BoneIndex;
    });
}

bool FAnimNode_GearController::IsValidToEvaluate(const USkeleton* Skeleton, const FBoneContainer& RequiredBones)
{
    for (const FGearBoneLookup& Wheel : WheelBones)
    {
        if (Wheel.BoneReference.IsValidToEvaluate(RequiredBones))
        {
            return true;
        }
    }
    return false;
}

void FAnimNode_GearController::EvaluateSkeletalControl_AnyThread(
    FComponentSpacePoseContext& Output,
    TArray<FBoneTransform>& OutBoneTransforms)
{
    check(OutBoneTransforms.Num() == 0);

    if (!AnimInstanceProxy) return;
    
    const TArray<FWheelAnimationData>& WheelAnimData = AnimInstanceProxy->GetGearWheelAnimData();
    if (WheelAnimData.Num() == 0) return;

    const FBoneContainer& BoneContainer = Output.Pose.GetPose().GetBoneContainer();

    for (const FGearBoneLookup& Wheel : WheelBones)
    {
        if (!Wheel.BoneReference.IsValidToEvaluate(BoneContainer)) continue;
        if (Wheel.WheelIndex >= WheelAnimData.Num()) continue;

        const FWheelAnimationData& AnimData = WheelAnimData[Wheel.WheelIndex];
        FCompactPoseBoneIndex BoneIndex = Wheel.BoneReference.GetCompactPoseIndex(BoneContainer);

        // Get current transform in component space
        FTransform NewBoneTM = Output.Pose.GetComponentSpaceTransform(BoneIndex);

        // Convert to bone space for modification
        FAnimationRuntime::ConvertCSTransformToBoneSpace(
            Output.AnimInstanceProxy->GetComponentTransform(),
            Output.Pose, NewBoneTM, BoneIndex, BCS_ComponentSpace);

        // Apply rotation offset (Pitch = wheel spin, Yaw = steering)
        const FQuat BoneQuat(AnimData.RotOffset);
        NewBoneTM.SetRotation(BoneQuat * NewBoneTM.GetRotation());

        // Apply translation offset (suspension travel)
        NewBoneTM.AddToTranslation(AnimData.LocOffset);

        // Convert back to component space
        FAnimationRuntime::ConvertBoneSpaceTransformToCS(
            Output.AnimInstanceProxy->GetComponentTransform(),
            Output.Pose, NewBoneTM, BoneIndex, BCS_ComponentSpace);

        OutBoneTransforms.Add(FBoneTransform(BoneIndex, NewBoneTM));
    }
}
