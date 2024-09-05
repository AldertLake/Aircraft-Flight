// Fill out your copyright notice in the Description page of Project Settings.

#pragma once

#include "CoreMinimal.h"
#include "VehicleAnimationInstance.h"
#include "BoneControllers/AnimNode_SkeletalControlBase.h"
#include "AircraftComponent.h"
#include "AircraftGearSystem.h"
#include "AircraftAnimationInstance.generated.h"


class AAircraftPawn;

/* Fixed-wing animation instance */
UCLASS(transient)
class AIRCRAFTFLIGHTRUNTIME_API UAircraftAnimationInstance : public UVehicleAnimationInstance {
	GENERATED_BODY()

public:
    
   

    // Override functions
    virtual void NativeInitializeAnimation() override;
    virtual void NativeUpdateAnimation(float DeltaTime) override;


	UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State", meta = (BlueprintThreadSafe))
	FJetAnimRates GetAnimationRates() const;

	UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State", meta = (BlueprintThreadSafe))
	UAircraftComponent* GetAircraftComponent() const;

	UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State", meta = (BlueprintThreadSafe))
	bool IsJetFlying() const;

    /** Returns gear wheel animation data for the gear controller node */
    const TArray<FWheelAnimationData>& GetGearWheelAnimData() const { return GearWheelAnimData; }

    /** Returns the number of gear wheels configured */
    int32 GetNumGearWheels() const { return GearWheelAnimData.Num(); }

private:

    UPROPERTY(Transient)
	FJetAnimRates AnimationRates;

    UPROPERTY(Transient)
    TWeakObjectPtr<UAircraftComponent> AircraftComponentRef;

	bool bIsJetFlying = true;

    // Gear animation data — populated from gear system output each frame
    TArray<FWheelAnimationData> GearWheelAnimData;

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

private:
    virtual void InitializeBoneReferences(const FBoneContainer& RequiredBones) override;

    struct FGearBoneLookup
    {
        int32 WheelIndex;
        FBoneReference BoneReference;
    };

    TArray<FGearBoneLookup> WheelBones;
    const UAircraftAnimationInstance* AnimInstanceProxy; // cached for eval
};


/* Rotary-wing animation instance */
UCLASS(transient)
class AIRCRAFTFLIGHTRUNTIME_API URotaryWingAnimationInstance : public UVehicleAnimationInstance {
    GENERATED_BODY()    

    // i will do ths later, don't touch it & forget about it for now, it's a whole different system for helicopters.
};