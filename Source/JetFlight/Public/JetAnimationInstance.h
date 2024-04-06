// Fill out your copyright notice in the Description page of Project Settings.

#pragma once

#include "CoreMinimal.h"
#include "VehicleAnimationInstance.h"
#include "BoneControllers/AnimNode_SkeletalControlBase.h"
#include "JetAircraftPawn.h"
#include "JetAnimationInstance.generated.h"


class AJetAircraftPawn;

UCLASS(transient)
class JETFLIGHT_API UJetAnimationInstance : public UVehicleAnimationInstance
{
	GENERATED_BODY()

public:
    
    // --- Overrides needed for the C++ logic to run --- \\

    virtual void NativeInitializeAnimation() override;
    virtual void NativeUpdateAnimation(float DeltaTime) override;

	UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State", meta = (BlueprintThreadSafe))
	FJetAnimRates GetAnimationRates() const;

	UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State", meta = (BlueprintThreadSafe))
	AJetAircraftPawn* GetJetReference() const;

	UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State", meta = (BlueprintThreadSafe))
	bool IsJetFlying() const;

private:

    UPROPERTY(Transient)
	FJetAnimRates AnimationRates;

    UPROPERTY(Transient)
    TWeakObjectPtr<AJetAircraftPawn> JetPawnReff;

	bool bIsJetFlying = true;

};


USTRUCT(BlueprintInternalUseOnly)
struct JETFLIGHT_API FAnimNode_JetController : public FAnimNode_SkeletalControlBase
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