// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "CoreMinimal.h"
#include "Animation/AnimInstance.h"
#include "Animation/AnimInstanceProxy.h"
#include "BoneControllers/AnimNode_SkeletalControlBase.h"
#include "Aircraft/AircraftComponent.h"
#include "Aircraft/AircraftPawn.h"
#include "LandingGear/AircraftGearIOTypes.h"
#include "AircraftAnimationInstance.generated.h"


class AAircraftPawn;

struct FAircraftSurfaceAnimationSample
{
    FAircraftSurfaceConfig Transform;
    float NormalizedValue=0;
};
struct FAircraftFanAnimationSample
{
    FAircraftFanConfig Fan;
    float RPM=0;
};

/** Proxy override for aircraft animation instance */
USTRUCT()
struct AIRCRAFTFLIGHTRUNTIME_API FAircraftAnimationInstanceProxy : public FAnimInstanceProxy
{
    GENERATED_BODY()

    FAircraftAnimationInstanceProxy()
        : FAnimInstanceProxy()
    {
    }

    FAircraftAnimationInstanceProxy(UAnimInstance* Instance)
        : FAnimInstanceProxy(Instance)
    {
    }

    virtual void PreUpdate(UAnimInstance* InAnimInstance, float DeltaSeconds) override;

    FAircraftAnimRate AnimationRates;
    TArray<FAircraftWheelOutput> GearWheelsOutput;
    int64 SimulationEpoch = 0;
    bool bOnGround = false;
    bool bEnableAircraftAnimation = false;
    TArray<FAircraftSurfaceConfig> PitchBones,RollBones,YawBones,FlapsBones,AirBrakeBones;
    TArray<FAircraftSurfaceConfig> WheelsRetractBones,BrakeBones;
    TArray<FAircraftSurfaceAnimationSample> AppliedSurfaceSamples,AppliedEngineSamples;
    TArray<FAircraftFanAnimationSample> AppliedFanSamples;
    TArray<int32> HiddenDamageBoneIndices;

    const TArray<FAircraftWheelOutput>& GetGearAnimationResults() const
    {
        return GearWheelsOutput;
    }
};

/* Animation Instance Of Aircrafts */
UCLASS(transient)
class AIRCRAFTFLIGHTRUNTIME_API UAircraftAnimationInstance : public UAnimInstance {

	GENERATED_BODY()

public:
    
    virtual void NativeInitializeAnimation() override;
    virtual void NativeUpdateAnimation(float DeltaTime) override;

    /** Returns the aircraft pawn that owns this animation instance, if the owner derives from AAircraftPawn. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Animation", meta = (BlueprintThreadSafe))
    AAircraftPawn* GetAircraftPawn() const { return AircraftPawn.Get(); }

    /** Returns the aircraft component from the owning actor. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Animation", meta = (BlueprintThreadSafe))
    UAircraftComponent* GetAircraftComponent() const { return AircraftComponent.Get(); }

    /** Returns true when the aircraft has no authoritative ground contact. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Animation", meta = (BlueprintThreadSafe))
    bool IsAirborne() const;

    /** Returns the full aircraft animation rates snapshot from the thread-safe proxy. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Animation", meta = (BlueprintThreadSafe))
    const FAircraftAnimRate& GetAnimationRates() const { return AircraftProxy.AnimationRates; }

    /** Returns the number of prepared landing gear wheels on the thread-safe proxy. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Animation|Gear", meta = (BlueprintThreadSafe))
    int32 GetGearWheelCount() const { return AircraftProxy.GearWheelsOutput.Num(); }

    /** Returns one prepared wheel output from the thread-safe animation proxy; invalid indices return false and clear OutWheel. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Animation|Gear", meta = (BlueprintThreadSafe))
    bool GetGearWheelOutput(int32 WheelIndex, FAircraftWheelOutput& OutWheel) const;

    /** Returns every prepared wheel output in setup/index order without copying. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Animation|Gear", meta = (BlueprintThreadSafe))
    const TArray<FAircraftWheelOutput>& GetGearWheelsOutput() const { return AircraftProxy.GearWheelsOutput; }


protected:
    virtual FAnimInstanceProxy* CreateAnimInstanceProxy() override;
    virtual void DestroyAnimInstanceProxy(FAnimInstanceProxy* InProxy) override;

private:

    FAircraftAnimationInstanceProxy AircraftProxy;

    UPROPERTY(Transient)
    TWeakObjectPtr<UAircraftComponent> AircraftComponent;

    UPROPERTY(Transient)
    TWeakObjectPtr<AAircraftPawn> AircraftPawn;

};


USTRUCT(BlueprintInternalUseOnly)
struct AIRCRAFTFLIGHTRUNTIME_API FAnimNode_AircraftAnimation : public FAnimNode_SkeletalControlBase
{
    GENERATED_USTRUCT_BODY()

public:
    virtual void EvaluateSkeletalControl_AnyThread(FComponentSpacePoseContext& Output, TArray<FBoneTransform>& OutBoneTransforms) override;
    virtual bool IsValidToEvaluate(const USkeleton* Skeleton, const FBoneContainer& RequiredBones) override { return true; }

private:
    // --- PERFORMANCE CACHE ---
    // Maps Bone Name -> Skeleton Index. 
    // Prevents slow string lookups every frame.
    TMap<FName, int32> BoneIndexCache;

    // Tracks when the skeleton changes (LOD switch) to invalidate cache
    uint16 CachedBoneContainerSerialNumber = 0;

    // Remembers continuous rotation angles to prevent snapping and precision death
    TMap<FName, float> PersistentSpinAngles; 
};



/** Gear Controller — animates wheel bones based on gear system output.
 *  Applies component yaw steering, bone-local spindle spin, and separate
 *  component-space suspension translation. Workers consume proxy values only. */
USTRUCT(BlueprintInternalUseOnly)
struct AIRCRAFTFLIGHTRUNTIME_API FAnimNode_GearController : public FAnimNode_SkeletalControlBase
{
    GENERATED_USTRUCT_BODY()

public:
    FAnimNode_GearController() : AnimInstanceProxy(nullptr) {}

    virtual void Initialize_AnyThread(const FAnimationInitializeContext& Context) override;
    virtual void EvaluateSkeletalControl_AnyThread(FComponentSpacePoseContext& Output,
        TArray<FBoneTransform>& OutBoneTransforms) override;
    virtual bool IsValidToEvaluate(const USkeleton* Skeleton,
        const FBoneContainer& RequiredBones) override;
    virtual void GatherDebugData(FNodeDebugData& DebugData) override;

private:
    virtual void InitializeBoneReferences(const FBoneContainer& RequiredBones) override;

    struct FGearBoneLookup
    {
        int32 WheelIndex;
        FBoneReference BoneReference;
    };

    TArray<FGearBoneLookup> WheelBones;
    struct FWheelSpinState
    {
        float AngleDegrees = 0;
        FVector SpindleAxis = FVector::RightVector;
        int32 WheelIndex = INDEX_NONE;
    };
    bool AreWheelBindingsCurrent(const TArray<FAircraftWheelOutput>& Wheels) const;
    TMap<FName, FWheelSpinState> PersistentWheelSpinAngles;
    int64 SpinSimulationEpoch = 0;
    uint16 WheelBoneContainerSerial = 0;
    const FBoneContainer* WheelBoneContainer = nullptr; // identity only; never dereference retained pointer
    const FAircraftAnimationInstanceProxy* AnimInstanceProxy; // thread-safe proxy snapshot
};
