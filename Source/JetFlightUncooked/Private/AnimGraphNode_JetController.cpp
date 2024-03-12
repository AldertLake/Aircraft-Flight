// ---------------------------------------------------
// Copyright (c) 2025 AldertLake. All Rights Reserved.
// GitHub:   https://github.com/AldertLake/
// Support:  https://ko-fi.com/aldertlake
// ---------------------------------------------------

#include "AnimGraphNode_JetController.h"

#define LOCTEXT_NAMESPACE "JetFlightNodes"

FText UAnimGraphNode_JetController::GetNodeTitle(ENodeTitleType::Type TitleType) const
{
    return LOCTEXT("JetControllerTitle", "Jet Controller");
}

FLinearColor UAnimGraphNode_JetController::GetNodeTitleColor() const
{
    return FLinearColor(0.75f, 0.75f, 0.10f); // Yellow-ish
}

FText UAnimGraphNode_JetController::GetTooltipText() const
{
    return LOCTEXT("JetControllerTooltip", "Controls Jet Surfaces and Gear based on Data Asset configuration.");
}

#undef LOCTEXT_NAMESPACE
