// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Animation/AircraftAnimationInstance.h"
#include "Animation/AircraftGearAnimation.h"
#include "Animation/AircraftEngineAnimation.h"
#include "Aircraft/AircraftComponent.h"
#include "Aircraft/AircraftPawn.h"
#include "LandingGear/AircraftGearSystem.h"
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
            SimulationEpoch = Component->AircraftSystemsOutput.SimulationEpoch;
            bOnGround = Component->GetFlightAeroOutput().bHasGroundContact;
            bEnableAircraftAnimation = Component->IsAircraftAnimationEnabled();
            PitchBones.Reset();RollBones.Reset();YawBones.Reset();FlapsBones.Reset();AirBrakeBones.Reset();
            WheelsRetractBones.Reset();BrakeBones.Reset();
            AppliedSurfaceSamples.Reset();AppliedEngineSamples.Reset();AppliedFanSamples.Reset();HiddenDamageBoneIndices.Reset();
            if(const UAircraftAnimConfig* Config=Component->GetAircraftAnimationConfiguration())
            {
                // GT snapshot: workers consume only proxy-owned value arrays.
                PitchBones=Config->PitchBones;RollBones=Config->RollBones;YawBones=Config->YawBones;
                FlapsBones=Config->FlapsBones;AirBrakeBones=Config->AirBrakeBones;
                WheelsRetractBones=Config->WheelsRetractBones;BrakeBones=Config->BrakeBones;
                for(const auto& Binding:Config->PhysicalSurfaceBones)
                    if(const FAircraftSurfaceOutput* Surface=Component->AircraftSystemsOutput.SurfaceOutputs.FindByPredicate(
                        [&](const FAircraftSurfaceOutput& Value){return Value.SurfaceId==Binding.SurfaceId;}))
                    {
                        auto& Sample=AppliedSurfaceSamples.AddDefaulted_GetRef();Sample.Transform=Binding.Transform;
                        const float Span=Binding.MaximumAngleRadians-Binding.MinimumAngleRadians;
                        Sample.NormalizedValue=FMath::IsFinite(Span)&&FMath::Abs(Span)>UE_SMALL_NUMBER&&
                            FMath::IsFinite(Surface->AchievedAngleRadians)?
                            FMath::Clamp((Surface->AchievedAngleRadians-Binding.MinimumAngleRadians)/Span,0.f,1.f):0.f;
                    }
                for(const auto& Binding:Config->PerEngineBones)
                    if(Component->AircraftSystemsOutput.EngineOutputs.IsValidIndex(Binding.EngineIndex))
                    {
                        const auto& Engine=Component->AircraftSystemsOutput.EngineOutputs[Binding.EngineIndex];
                        float Value=0;
                        if(!TryGetAircraftEngineAnimationValue(Engine,Binding.Source,Value))continue;
                        auto& Sample=AppliedEngineSamples.AddDefaulted_GetRef();Sample.Transform=Binding.Transform;
                        const float Span=Binding.SourceMaximum-Binding.SourceMinimum;
                        Sample.NormalizedValue=FMath::IsFinite(Span)&&FMath::Abs(Span)>UE_SMALL_NUMBER&&FMath::IsFinite(Value)?
                            FMath::Clamp((Value-Binding.SourceMinimum)/Span,0.f,1.f):0.f;
                    }
                for(const auto& Binding:Config->PerEngineFans)
                    if(Component->AircraftSystemsOutput.EngineOutputs.IsValidIndex(Binding.EngineIndex))
                    {
                        const auto& Engine=Component->AircraftSystemsOutput.EngineOutputs[Binding.EngineIndex];
                        auto& Sample=AppliedFanSamples.AddDefaulted_GetRef();Sample.Fan=Binding.Fan;
                        const auto Required=Binding.bUsePropellerRPM?EAircraftEngineTelemetryField::Propeller:EAircraftEngineTelemetryField::N1;
                        Sample.RPM=(Engine.ValidFields&int32(Required))==0?0.f:(Binding.bUsePropellerRPM?Engine.PropellerRPM:
                            Engine.N1Percent*FMath::Max(Binding.Fan.MaxRPM,0.f)*0.01f);
                    }
            }
            if(Component->FlightConfiguration&&Component->AircraftSystemsOutput.DamageOutput.bValid)
            {
                const USkeletalMeshComponent* Mesh=Component->GetMesh();
                const USkeletalMesh* Asset=Mesh?Mesh->GetSkeletalMeshAsset():nullptr;
                if(Asset)HiddenDamageBoneIndices=ResolveLostBoneMask_GameThread(
                    Component->FlightConfiguration->FlightConfiguration.Damage,
                    Component->AircraftSystemsOutput.DamageOutput,Asset->GetRefSkeleton());
            }
        }
        else
        {
            AnimationRates = FAircraftAnimRate();
            GearWheelsOutput.Reset();
            SimulationEpoch = 0;
            bOnGround = false;
            bEnableAircraftAnimation = false;
            PitchBones.Reset();RollBones.Reset();YawBones.Reset();FlapsBones.Reset();AirBrakeBones.Reset();
            WheelsRetractBones.Reset();BrakeBones.Reset();
            AppliedSurfaceSamples.Reset();AppliedEngineSamples.Reset();AppliedFanSamples.Reset();HiddenDamageBoneIndices.Reset();
        }
    }
}

void UAircraftAnimationInstance::NativeInitializeAnimation()
{
    Super::NativeInitializeAnimation();

    AActor* Owner=GetOwningComponent()?GetOwningComponent()->GetOwner():nullptr;
    AircraftPawn=Cast<AAircraftPawn>(Owner);
    UAircraftComponent* Component=Owner?Owner->FindComponentByClass<UAircraftComponent>():nullptr;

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
	if (!AircraftProxy || !AircraftProxy->bEnableAircraftAnimation)
	{
		return;
	}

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
	auto ProcessSurface = [&](const FAircraftSurfaceConfig& Surface, float Rate)
		{
				int32 MeshBoneIndex = INDEX_NONE;
				if (const int32* CachedIndex = BoneIndexCache.Find(Surface.BoneName)) MeshBoneIndex = *CachedIndex;
				else
				{
					MeshBoneIndex = RefSkeleton.FindBoneIndex(Surface.BoneName);
					BoneIndexCache.Add(Surface.BoneName, MeshBoneIndex);
				}

				if (MeshBoneIndex == INDEX_NONE) return;

				const FCompactPoseBoneIndex BoneIndex = BoneContainer.MakeCompactPoseIndex(FMeshPoseBoneIndex(MeshBoneIndex));
				if (BoneIndex == INDEX_NONE) return;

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
		};
	auto ProcessGroup = [&](const TArray<FAircraftSurfaceConfig>& Surfaces, float Rate)
		{ for (const FAircraftSurfaceConfig& Surface : Surfaces) ProcessSurface(Surface,Rate); };

    auto ProcessFanRPM=[&](const FAircraftFanConfig& Fan,float RPM)
    {
        int32 MeshBoneIndex=RefSkeleton.FindBoneIndex(Fan.BoneName);if(MeshBoneIndex==INDEX_NONE)return;
        const FCompactPoseBoneIndex BoneIndex=BoneContainer.MakeCompactPoseIndex(FMeshPoseBoneIndex(MeshBoneIndex));if(BoneIndex==INDEX_NONE)return;
        float& CurrentAngle=PersistentSpinAngles.FindOrAdd(Fan.BoneName);
        CurrentAngle=FMath::Fmod(CurrentAngle+RPM*6.f*DeltaTime,360.f);
        FRotator Rotation=FRotator::ZeroRotator;
        if(Fan.SpinAxis==ETurbofanAxis::RollAxis)Rotation.Roll=CurrentAngle;
        else if(Fan.SpinAxis==ETurbofanAxis::PitchAxis)Rotation.Pitch=CurrentAngle;else Rotation.Yaw=CurrentAngle;
        FTransform* Existing=BoneMap.Find(BoneIndex);FTransform CS=Existing?*Existing:Output.Pose.GetComponentSpaceTransform(BoneIndex);
        const FCompactPoseBoneIndex Parent=BoneContainer.GetParentBoneIndex(BoneIndex);
        const FTransform ParentTM=Parent!=INDEX_NONE?Output.Pose.GetComponentSpaceTransform(Parent):FTransform::Identity;
        FTransform Local=CS.GetRelativeTransform(ParentTM);Local.SetRotation(Fan.bAccumulate?Local.GetRotation()*Rotation.Quaternion():Rotation.Quaternion());
        if(Existing)*Existing=Local*ParentTM;else BoneMap.Add(BoneIndex,Local*ParentTM);
    };

	// 4. EXECUTE GROUPS (Optimized)
	if (!AircraftProxy->PitchBones.IsEmpty())         ProcessGroup(AircraftProxy->PitchBones, Rates.PitchRate);
	if (!AircraftProxy->RollBones.IsEmpty())          ProcessGroup(AircraftProxy->RollBones, Rates.RollRate);
	if (!AircraftProxy->YawBones.IsEmpty())           ProcessGroup(AircraftProxy->YawBones, Rates.YawRate);
	if (!AircraftProxy->FlapsBones.IsEmpty())         ProcessGroup(AircraftProxy->FlapsBones, Rates.FlapsRate);
	if (!AircraftProxy->AirBrakeBones.IsEmpty())      ProcessGroup(AircraftProxy->AirBrakeBones, Rates.AirbrakeRate);
	if (!AircraftProxy->WheelsRetractBones.IsEmpty()) ProcessGroup(AircraftProxy->WheelsRetractBones, Rates.WheelsRetractRate);
	if (!AircraftProxy->BrakeBones.IsEmpty())         ProcessGroup(AircraftProxy->BrakeBones, Rates.BrakeRate);
    for(const auto& Sample:AircraftProxy->AppliedSurfaceSamples)ProcessSurface(Sample.Transform,Sample.NormalizedValue);
    for(const auto& Sample:AircraftProxy->AppliedEngineSamples)ProcessSurface(Sample.Transform,Sample.NormalizedValue);

    for(const auto& Sample:AircraftProxy->AppliedFanSamples)ProcessFanRPM(Sample.Fan,Sample.RPM);

    // Loss masking is intentionally last: no ordinary surface/engine/wheel pose can
    // resurrect a severed bone. Skeletal descendants inherit the zero parent scale.
    for(const int32 MeshBoneIndex:AircraftProxy->HiddenDamageBoneIndices)
    {
        const FCompactPoseBoneIndex BoneIndex=BoneContainer.MakeCompactPoseIndex(FMeshPoseBoneIndex(MeshBoneIndex));if(BoneIndex==INDEX_NONE)continue;
        FTransform* Existing=BoneMap.Find(BoneIndex);FTransform CS=Existing?*Existing:Output.Pose.GetComponentSpaceTransform(BoneIndex);
        const FCompactPoseBoneIndex Parent=BoneContainer.GetParentBoneIndex(BoneIndex);
        const FTransform ParentTM=Parent!=INDEX_NONE?Output.Pose.GetComponentSpaceTransform(Parent):FTransform::Identity;
        FTransform Local=CS.GetRelativeTransform(ParentTM);Local.SetScale3D(FVector::ZeroVector);
        if(Existing)*Existing=Local*ParentTM;else BoneMap.Add(BoneIndex,Local*ParentTM);
    }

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
    WheelBones.Reset(); PersistentWheelSpinAngles.Reset();
    SpinSimulationEpoch = 0; WheelBoneContainerSerial = 0; WheelBoneContainer = nullptr;
}

void FAnimNode_GearController::InitializeBoneReferences(const FBoneContainer& RequiredBones)
{
    if (!AnimInstanceProxy) return;
    
    const TArray<FGearWheelOutput>& WheelAnimData =
        AnimInstanceProxy->GetGearAnimationResults();
    const int32 NumWheels = WheelAnimData.Num();
    WheelBones.Empty(NumWheels);
    PersistentWheelSpinAngles.Reset();
    WheelBoneContainerSerial = RequiredBones.GetSerialNumber();
    WheelBoneContainer = &RequiredBones;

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

bool FAnimNode_GearController::AreWheelBindingsCurrent(const TArray<FGearWheelOutput>& Wheels) const
{
    if (WheelBones.Num() != Wheels.Num()) return false;
    for (const FGearBoneLookup& Wheel : WheelBones)
        if (!Wheels.IsValidIndex(Wheel.WheelIndex) || Wheel.BoneReference.BoneName != Wheels[Wheel.WheelIndex].BoneName)
            return false;
    return true;
}

bool FAnimNode_GearController::IsValidToEvaluate(const USkeleton* Skeleton, const FBoneContainer& RequiredBones)
{
    if (!AnimInstanceProxy) return false;

    const TArray<FGearWheelOutput>& WheelAnimData =
        AnimInstanceProxy->GetGearAnimationResults();
    if (WheelAnimData.Num() == 0)
    {
        WheelBones.Reset(); PersistentWheelSpinAngles.Reset();
        return false;
    }

    if (WheelBoneContainer != &RequiredBones || WheelBoneContainerSerial != RequiredBones.GetSerialNumber() || !AreWheelBindingsCurrent(WheelAnimData))
        const_cast<FAnimNode_GearController*>(this)->InitializeBoneReferences(RequiredBones);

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
                DebugLine = FString::Printf(TEXT(" [Gear Wheel %d] Bone: %s, Spin: %.3f, Steer: %.3f, Spindle: %s, LocOffset: %s"),
                    Wheel.WheelIndex, *Wheel.BoneReference.BoneName.ToString(),
                    WheelAnimData[Wheel.WheelIndex].SpinAngleDegrees, WheelAnimData[Wheel.WheelIndex].SteeringAngleDegrees,
                    *WheelAnimData[Wheel.WheelIndex].SpindleAxis.ToString(),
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
    if (WheelAnimData.Num() == 0)
    {
        WheelBones.Reset(); PersistentWheelSpinAngles.Reset();
        return;
    }

    const FBoneContainer& BoneContainer = Output.Pose.GetPose().GetBoneContainer();

    // Ensure bone references match current wheel count
    if (WheelBoneContainer != &BoneContainer || WheelBoneContainerSerial != BoneContainer.GetSerialNumber() || !AreWheelBindingsCurrent(WheelAnimData))
    {
        InitializeBoneReferences(BoneContainer);
    }

    if(SpinSimulationEpoch!=AnimInstanceProxy->SimulationEpoch)
    {
        PersistentWheelSpinAngles.Reset();
        SpinSimulationEpoch=AnimInstanceProxy->SimulationEpoch;
    }
    const float DeltaSeconds=Output.AnimInstanceProxy->GetDeltaSeconds();

    for (const FGearBoneLookup& Wheel : WheelBones)
    {
        if (!Wheel.BoneReference.IsValidToEvaluate(BoneContainer)) continue;
        if (Wheel.WheelIndex >= WheelAnimData.Num()) continue;

        const FGearWheelOutput& AnimData = WheelAnimData[Wheel.WheelIndex];
        if (!AnimData.bIsValid)
        {
            PersistentWheelSpinAngles.Remove(AnimData.BoneName);
            continue;
        }
        FCompactPoseBoneIndex BoneIndex = Wheel.BoneReference.GetCompactPoseIndex(BoneContainer);

        FTransform NewBoneTM = Output.Pose.GetComponentSpaceTransform(BoneIndex);
        const FVector SpindleAxis = NormalizeAircraftSpindleAxis(AnimData.SpindleAxis);
        FWheelSpinState* Spin = PersistentWheelSpinAngles.Find(AnimData.BoneName);
        if (!Spin || Spin->WheelIndex != Wheel.WheelIndex || !Spin->SpindleAxis.Equals(SpindleAxis, UE_SMALL_NUMBER))
        {
            FWheelSpinState Seed;
            Seed.AngleDegrees = FMath::IsFinite(AnimData.SpinAngleDegrees) ? AnimData.SpinAngleDegrees : 0.f;
            Seed.SpindleAxis = SpindleAxis; Seed.WheelIndex = Wheel.WheelIndex;
            Spin = &PersistentWheelSpinAngles.Add(AnimData.BoneName, Seed);
        }
        if (FMath::IsFinite(AnimData.WheelRPM) && FMath::IsFinite(DeltaSeconds) && DeltaSeconds > 0.f)
        {
            const double Angle = double(Spin->AngleDegrees) + double(AnimData.WheelRPM) * 6.0 * DeltaSeconds;
            Spin->AngleDegrees = static_cast<float>(FMath::Fmod(Angle, 360.0));
        }
        const float Steering = FMath::IsFinite(AnimData.SteeringAngleDegrees) ? AnimData.SteeringAngleDegrees : 0.f;
        const FQuat SteeringQuat(FVector::UpVector, FMath::DegreesToRadians(Steering));
        const FQuat SpinQuat(SpindleAxis, FMath::DegreesToRadians(Spin->AngleDegrees));
        // Spin is a local rotation on the right; yaw is a component rotation on the left.
        // The spindle direction therefore cannot precess with spin phase.
        NewBoneTM.SetRotation((SteeringQuat * NewBoneTM.GetRotation() * SpinQuat).GetNormalized());
        if (!AnimData.LocationOffset.ContainsNaN()) NewBoneTM.AddToTranslation(AnimData.LocationOffset);

        OutBoneTransforms.Add(FBoneTransform(BoneIndex, NewBoneTM));
    }
}
