// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "CoreMinimal.h"
#include "AnimGraphNode_SkeletalControlBase.h"
#include "Animation/AircraftAnimationInstance.h" // To see the struct
#include "AircraftAnimationController.generated.h"

UCLASS()
class AIRCRAFTFLIGHTUNCOOKED_API UAnimGraphNode_AircraftAnimation : public UAnimGraphNode_SkeletalControlBase
{
    GENERATED_BODY()

    UPROPERTY(EditAnywhere, Category = Settings)
    FAnimNode_AircraftAnimation Node;

public:
    // Node Visuals
    virtual FText GetNodeTitle(ENodeTitleType::Type TitleType) const override;
    virtual FLinearColor GetNodeTitleColor() const override;
    virtual FText GetTooltipText() const override;

    // Internal Link
    virtual const FAnimNode_SkeletalControlBase* GetNode() const override { return &Node; }
};

UCLASS()
class AIRCRAFTFLIGHTUNCOOKED_API UAnimGraphNode_GearController : public UAnimGraphNode_SkeletalControlBase
{
    GENERATED_BODY()

    UPROPERTY(EditAnywhere, Category = Settings)
    FAnimNode_GearController Node;

public:
    virtual FText GetNodeTitle(ENodeTitleType::Type TitleType) const override;
    virtual FLinearColor GetNodeTitleColor() const override;
    virtual FText GetTooltipText() const override;
    virtual const FAnimNode_SkeletalControlBase* GetNode() const override { return &Node; }
    virtual void ValidateAnimNodePostCompile(class FCompilerResultsLog& MessageLog, class UAnimBlueprintGeneratedClass* CompiledClass, int32 CompiledNodeIndex) override;
    virtual bool IsCompatibleWithGraph(const UEdGraph* TargetGraph) const override;
};
