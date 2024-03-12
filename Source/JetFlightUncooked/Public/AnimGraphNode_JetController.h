// ---------------------------------------------------
// Copyright (c) 2025 AldertLake. All Rights Reserved.
// GitHub:   https://github.com/AldertLake/
// Support:  https://ko-fi.com/aldertlake
// ---------------------------------------------------

#pragma once

#include "CoreMinimal.h"
#include "AnimGraphNode_SkeletalControlBase.h"
#include "JetAnimationInstance.h" // To see the struct
#include "AnimGraphNode_JetController.generated.h"

UCLASS()
class JETFLIGHTUNCOOKED_API UAnimGraphNode_JetController : public UAnimGraphNode_SkeletalControlBase
{
    GENERATED_BODY()

    UPROPERTY(EditAnywhere, Category = Settings)
    FAnimNode_JetController Node;

public:
    // Node Visuals
    virtual FText GetNodeTitle(ENodeTitleType::Type TitleType) const override;
    virtual FLinearColor GetNodeTitleColor() const override;
    virtual FText GetTooltipText() const override;

    // Internal Link
    virtual const FAnimNode_SkeletalControlBase* GetNode() const override { return &Node; }
};