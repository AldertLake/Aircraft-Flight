// Fill out your copyright notice in the Description page of Project Settings.

#pragma once

#include "CoreMinimal.h"
#include "BoneControllers/AnimNode_SkeletalControlBase.h" 
#include "VehicleAnimationInstance.h"
#include "JetMovementCore.h"
#include "JetAnimationInstance.generated.h"

USTRUCT(BlueprintInternalUseOnly)
struct JETFLIGHT_API FAnimNode_JetAnimation : public FAnimNode_SkeletalControlBase
{
    GENERATED_BODY()

    virtual void EvaluateSkeletalControl_AnyThread(FComponentSpacePoseContext& Output, TArray<FBoneTransform>& OutBoneTransforms) override;
    virtual bool IsValidToEvaluate(const USkeleton* Skeleton, const FBoneContainer& RequiredBones) override;

    FAnimNode_JetAnimation();
};

class AJetMovementCore;

UCLASS()
class JETFLIGHT_API UJetAnimationInstance : public UVehicleAnimationInstance
{
	GENERATED_BODY()

public:

    // --- Overrides needed for the C++ logic to run --- \\

    virtual void NativeInitializeAnimation() override;
    virtual void NativeUpdateAnimation(float DeltaTime) override;

    UPROPERTY(BlueprintReadWrite, Category = "Jet|Animation", Transient)
    FJetAnimData JetAnimCache;

    UPROPERTY(BlueprintReadWrite, Category = "Jet|State", Transient)
    TWeakObjectPtr<AJetMovementCore> FighterJetInstance;

    UPROPERTY(BlueprintReadWrite, Category = "Jet|State", Transient)
    bool bIsFlying = false;

    UPROPERTY(BlueprintReadWrite, Category = "Jet|State", Transient)
    bool bIsEngineOn = false;





    // The visual node holds the runtime struct
    UPROPERTY(EditAnywhere, Category = "Settings")
    FAnimNode_JetAnimation Node;

    // Visual Titles
    virtual FText GetNodeTitle(ENodeTitleType::Type TitleType) const override { return FText::FromString("Jet Animation"); }
    virtual FText GetTooltipText() const override { return FText::FromString("Custom Jet Logic Node"); }

protected:
    // Link the editor node to the runtime struct
    virtual const FAnimNode_SkeletalControlBase* GetNode() const override { return &Node; }
    
};
