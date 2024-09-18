// Fill out your copyright notice in the Description page of Project Settings.

#pragma once

#include "CoreMinimal.h"
#include "Animation/AnimInstance.h"
#include "Animation/AnimInstanceProxy.h"
#include "BoneControllers/AnimNode_SkeletalControlBase.h"
#include "AircraftComponent.h"
#include "AircraftGearSystem.h"
#include "AircraftAnimationInstance.generated.h"


class AAircraftPawn;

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
    TArray<FGearWheelOutput> GearWheelsOutput;
    bool bOnGround = false;
    bool bEnableAircraftAnimation = false;
    const UAircraftAnimConfig* AnimationConfiguration = nullptr;

    const TArray<FGearWheelOutput>& GetGearAnimationResults() const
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

	// Returns the aircraft pawn that owns this animation instance.
	// Note: Works only if Using AAircraftPawn Otherwise Get Owner Directly & Cast To Your Whatveer Pawn Your Using.
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State", meta = (BlueprintThreadSafe))
    AAircraftPawn* GetAircraftPawn() const { return AircraftPawn.Get(); }

	// Returns the aircraft component from the owning pawn.
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State", meta = (BlueprintThreadSafe))
    UAircraftComponent* GetAircraftComponent() const { return AircraftComponent.Get(); }


	UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State", meta = (BlueprintThreadSafe))
	bool IsJetFlying() const;

    /** Returns the number of gear wheels configured */
    int32 GetNumGearWheels() const { return AircraftProxy.GearWheelsOutput.Num(); }

    /** Returns one prepared wheel result from the thread-safe animation proxy. */
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|Gear Animation",
        meta = (BlueprintThreadSafe, DisplayName = "Get Wheel Animation Result"))
    bool GetWheelAnimationResult(int32 WheelIndex,
        FGearWheelOutput& OutResult) const;

    /** Returns every prepared wheel result in setup/index order. */
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|Gear Animation",
        meta = (BlueprintThreadSafe, DisplayName = "Get Wheel Animation Results"))
    TArray<FGearWheelOutput> GetWheelAnimationResults() const
    {
        return AircraftProxy.GearWheelsOutput;
    }

    /** Returns the full aircraft animation rates struct */
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State", meta = (BlueprintThreadSafe))
    const FAircraftAnimRate& GetAnimationRates() const { return AircraftProxy.AnimationRates; }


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
 *  Applies steering rotation (yaw), rolling rotation (pitch), and
 *  suspension travel (translation) per wheel bone.
 *  Adapted from FAnimNode_WheelController in ChaosVehicles plugin. */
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
    const FAircraftAnimationInstanceProxy* AnimInstanceProxy; // thread-safe proxy snapshot
};
