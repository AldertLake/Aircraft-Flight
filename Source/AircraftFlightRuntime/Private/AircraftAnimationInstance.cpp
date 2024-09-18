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



FAnimInstanceProxy* UAircraftAnimationInstance::CreateAnimInstanceProxy()
{
    return &AircraftProxy;
}

void UAircraftAnimationInstance::DestroyAnimInstanceProxy(FAnimInstanceProxy* InProxy)
{
}

void FAircraftAnimationInstanceProxy::PreUpdate(UAnimInstance* InAnimInstance, float DeltaSeconds)
{
    FAnimInstanceProxy::PreUpdate(InAnimInstance, DeltaSeconds);

    if (UAircraftAnimationInstance* AircraftAnimInst = Cast<UAircraftAnimationInstance>(InAnimInstance))
    {
        if (UAircraftComponent* Component = AircraftAnimInst->GetAircraftComponent())
        {
            AnimationRates = Component->GetAircraftAnimationRates();
            GearWheelsOutput = Component->AircraftSystemsOutput.GearWheelsOutput;
            bOnGround = Component->GetFlightAeroOutput().bHasGroundContact;
            AnimationConfiguration = Component->GetAircraftAnimationConfiguration();
            bEnableAircraftAnimation = Component->IsAircraftAnimationEnabled();
        }
        else
        {
            AnimationRates = FAircraftAnimRate();
            GearWheelsOutput.Reset();
            bOnGround = false;
            AnimationConfiguration = nullptr;
            bEnableAircraftAnimation = false;
        }
    }
}

void UAircraftAnimationInstance::NativeInitializeAnimation()
{
    Super::NativeInitializeAnimation();

    APawn* OwningPawn = TryGetPawnOwner();

    if (!OwningPawn)
    {
        return;
    }

    AircraftPawn = Cast<AAircraftPawn>(OwningPawn);

    UAircraftComponent* Component = OwningPawn->FindComponentByClass<UAircraftComponent>();

    if (Component)
    {
        AircraftComponent = Component;
    }
    else
    {
        AircraftAnimationDebug::PrintError(TEXT("ERROR: UAircraftAnimationInstance could not find UAircraftComponent on the Pawn!"));
    }
}


void UAircraftAnimationInstance::NativeUpdateAnimation(float DeltaTime)
{
    Super::NativeUpdateAnimation(DeltaTime);
}

bool UAircraftAnimationInstance::GetWheelAnimationResult(int32 WheelIndex,
    FGearWheelOutput& OutResult) const
{
    if (!AircraftProxy.GearWheelsOutput.IsValidIndex(WheelIndex))
    {
        OutResult = FGearWheelOutput();
        return false;
    }

    OutResult = AircraftProxy.GearWheelsOutput[WheelIndex];
    return true;
}

bool UAircraftAnimationInstance::IsJetFlying() const
{
    return !AircraftProxy.bOnGround;
}


void FAnimNode_AircraftAnimation::EvaluateSkeletalControl_AnyThread(FComponentSpacePoseContext& Output, TArray<FBoneTransform>& OutBoneTransforms)
{
	FAircraftAnimationInstanceProxy* AircraftProxy = static_cast<FAircraftAnimationInstanceProxy*>(Output.AnimInstanceProxy);
	if (!AircraftProxy || !AircraftProxy->bEnableAircraftAnimation || !AircraftProxy->AnimationConfiguration)
	{
		return;
	}

	const UAircraftAnimConfig* Config = AircraftProxy->AnimationConfiguration;
	const FAircraftAnimRate& Rates = AircraftProxy->AnimationRates;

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
	auto ProcessGroup = [&](const TArray<FAircraftSurfaceConfig>& Surfaces, float Rate)
		{
			for (const FAircraftSurfaceConfig& Surface : Surfaces)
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

				if (Surface.TargetType == EAircraftBindingType::BoneRotation)
				{
					const FQuat TargetRot = FMath::Lerp(Surface.MinRotation, Surface.MaxRotation, Rate).Quaternion();
					if (Surface.bAccumulate) Local.SetRotation(Local.GetRotation() * TargetRot);
					else Local.SetRotation(TargetRot);
				}
				else if (Surface.TargetType == EAircraftBindingType::BoneLocation)
				{
					const FVector TargetLoc = FMath::Lerp(Surface.MinLocation, Surface.MaxLocation, Rate);
					if (Surface.bAccumulate) Local.AddToTranslation(TargetLoc);
					else Local.SetTranslation(TargetLoc);
				}
				else if (Surface.TargetType == EAircraftBindingType::BoneScale)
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
	auto ProcessTurbofans = [&](const TArray<FAircraftFanConfig>& Fans, float Rate)
		{
			for (const FAircraftFanConfig& Fan : Fans)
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

				if (Rate > -1.0f)
				{
					float TargetRPM = 0.0f;
					if (Rate > 0.0f)
					{
						TargetRPM = FMath::Lerp(Fan.MinRPM, Fan.MaxRPM, Rate);
					}
					else
					{
						TargetRPM = FMath::Lerp(0.0f, Fan.MinRPM, Rate + 1.0f);
					}

					const float DegreesPerSecond = (TargetRPM * 360.0f) / 60.0f;
					const float Step = DegreesPerSecond * DeltaTime;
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

	// Execute RotaryFans
	if (!Config->RotaryFanBones.IsEmpty()) ProcessTurbofans(Config->RotaryFanBones, Rates.RotaryFanRate);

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
    AnimInstanceProxy = static_cast<const FAircraftAnimationInstanceProxy*>(
        Context.AnimInstanceProxy);
}

void FAnimNode_GearController::InitializeBoneReferences(const FBoneContainer& RequiredBones)
{
    if (!AnimInstanceProxy) return;
    
    const TArray<FGearWheelOutput>& WheelAnimData =
        AnimInstanceProxy->GetGearAnimationResults();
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
    if (!AnimInstanceProxy) return false;

    const TArray<FGearWheelOutput>& WheelAnimData =
        AnimInstanceProxy->GetGearAnimationResults();
    if (WheelAnimData.Num() == 0) return false;

    // Self-healing: If WheelBones was initialized empty or size changed, re-initialize from RequiredBones
    if (WheelBones.Num() != WheelAnimData.Num())
    {
        const_cast<FAnimNode_GearController*>(this)->InitializeBoneReferences(RequiredBones);
    }

    for (const FGearBoneLookup& Wheel : WheelBones)
    {
        if (Wheel.BoneReference.IsValidToEvaluate(RequiredBones))
        {
            return true;
        }
    }
    return false;
}

void FAnimNode_GearController::GatherDebugData(FNodeDebugData& DebugData)
{
    FString DebugLine = DebugData.GetNodeName(this);
    DebugLine += "(";
    AddDebugNodeData(DebugLine);
    DebugLine += ")";
    DebugData.AddDebugItem(DebugLine);

    if (AnimInstanceProxy)
    {
        const TArray<FGearWheelOutput>& WheelAnimData =
            AnimInstanceProxy->GetGearAnimationResults();
        for (const FGearBoneLookup& Wheel : WheelBones)
        {
            if (Wheel.BoneReference.BoneIndex != INDEX_NONE && Wheel.WheelIndex < WheelAnimData.Num())
            {
                DebugLine = FString::Printf(TEXT(" [Gear Wheel %d] Bone: %s, RotOffset: %s, LocOffset: %s"),
                    Wheel.WheelIndex, *Wheel.BoneReference.BoneName.ToString(),
                    *WheelAnimData[Wheel.WheelIndex].RotationOffset.ToString(),
                    *WheelAnimData[Wheel.WheelIndex].LocationOffset.ToString());
            }
            else
            {
                DebugLine = FString::Printf(TEXT(" [Gear Wheel %d] Bone: %s (invalid bone)"),
                    Wheel.WheelIndex, *Wheel.BoneReference.BoneName.ToString());
            }
            DebugData.AddDebugItem(DebugLine);
        }
    }

    ComponentPose.GatherDebugData(DebugData);
}

void FAnimNode_GearController::EvaluateSkeletalControl_AnyThread(
    FComponentSpacePoseContext& Output,
    TArray<FBoneTransform>& OutBoneTransforms)
{
    check(OutBoneTransforms.Num() == 0);

    if (!AnimInstanceProxy && Output.AnimInstanceProxy)
    {
        AnimInstanceProxy = static_cast<const FAircraftAnimationInstanceProxy*>(
            Output.AnimInstanceProxy);
    }

    if (!AnimInstanceProxy) return;
    
    const TArray<FGearWheelOutput>& WheelAnimData =
        AnimInstanceProxy->GetGearAnimationResults();
    if (WheelAnimData.Num() == 0) return;

    const FBoneContainer& BoneContainer = Output.Pose.GetPose().GetBoneContainer();

    // Ensure bone references match current wheel count
    if (WheelBones.Num() != WheelAnimData.Num())
    {
        InitializeBoneReferences(BoneContainer);
    }

    for (const FGearBoneLookup& Wheel : WheelBones)
    {
        if (!Wheel.BoneReference.IsValidToEvaluate(BoneContainer)) continue;
        if (Wheel.WheelIndex >= WheelAnimData.Num()) continue;

        const FGearWheelOutput& AnimData = WheelAnimData[Wheel.WheelIndex];
        if (!AnimData.bIsValid) continue;
        FCompactPoseBoneIndex BoneIndex = Wheel.BoneReference.GetCompactPoseIndex(BoneContainer);

        // Get current transform in component space
        FTransform NewBoneTM = Output.Pose.GetComponentSpaceTransform(BoneIndex);

        // Convert to bone space for modification
        FAnimationRuntime::ConvertCSTransformToBoneSpace(
            Output.AnimInstanceProxy->GetComponentTransform(),
            Output.Pose, NewBoneTM, BoneIndex, BCS_ComponentSpace);

        // Apply rotation offset (Pitch = wheel spin, Yaw = steering)
        const FQuat BoneQuat(AnimData.RotationOffset);
        NewBoneTM.SetRotation(BoneQuat * NewBoneTM.GetRotation());

        // Apply translation offset (suspension travel)
        NewBoneTM.AddToTranslation(AnimData.LocationOffset);

        // Convert back to component space
        FAnimationRuntime::ConvertBoneSpaceTransformToCS(
            Output.AnimInstanceProxy->GetComponentTransform(),
            Output.Pose, NewBoneTM, BoneIndex, BCS_ComponentSpace);

        OutBoneTransforms.Add(FBoneTransform(BoneIndex, NewBoneTM));
    }
}
