// ---------------------------------------------------
// Copyright (c) 2025 AldertLake. All Rights Reserved.
// GitHub:   https://github.com/AldertLake/
// Support:  https://ko-fi.com/aldertlake
// ---------------------------------------------------

#include "AircraftAnimationController.h"

#define LOCTEXT_NAMESPACE "JetFlightNodes"

FText UAnimGraphNode_AircraftAnimation::GetNodeTitle(ENodeTitleType::Type TitleType) const
{
    return LOCTEXT("AircraftAnimationTitle", "Aircraft Animation");
}

FLinearColor UAnimGraphNode_AircraftAnimation::GetNodeTitleColor() const
{
    return FLinearColor(0.75f, 0.75f, 0.10f); // Yellow-ish
}

FText UAnimGraphNode_AircraftAnimation::GetTooltipText() const
{
    return LOCTEXT("AircraftAnimationTooltip", "Controls Jet Surfaces and Gear based on Data Asset configuration.");
}

FText UAnimGraphNode_GearController::GetNodeTitle(ENodeTitleType::Type TitleType) const
{
    return LOCTEXT("GearControllerTitle", "Gear Controller");
}

FLinearColor UAnimGraphNode_GearController::GetNodeTitleColor() const
{
    return FLinearColor(0.2f, 0.8f, 0.2f); // Green
}

FText UAnimGraphNode_GearController::GetTooltipText() const
{
    return LOCTEXT("GearControllerTooltip", "Animates landing gear wheel bones (spin, steering, suspension travel) based on Aircraft Gear System output.");
}

#undef LOCTEXT_NAMESPACE
