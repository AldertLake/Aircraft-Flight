// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "AircraftAnimationController.h"
#include "Kismet2/BlueprintEditorUtils.h"
#include "Kismet2/CompilerResultsLog.h"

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

void UAnimGraphNode_GearController::ValidateAnimNodePostCompile(class FCompilerResultsLog& MessageLog, class UAnimBlueprintGeneratedClass* CompiledClass, int32 CompiledNodeIndex)
{
    if (CompiledClass && !CompiledClass->IsChildOf(UAircraftAnimationInstance::StaticClass()))
    {
        MessageLog.Error(TEXT("@@ is only allowed in AircraftAnimationInstance. If this is for an aircraft, please change the parent class to AircraftAnimationInstance (File -> Reparent Blueprint)."), this);
    }
}

bool UAnimGraphNode_GearController::IsCompatibleWithGraph(const UEdGraph* TargetGraph) const
{
    UBlueprint* Blueprint = FBlueprintEditorUtils::FindBlueprintForGraph(TargetGraph);
    return (Blueprint != nullptr) && Blueprint->ParentClass && Blueprint->ParentClass->IsChildOf<UAircraftAnimationInstance>() && Super::IsCompatibleWithGraph(TargetGraph);
}

#undef LOCTEXT_NAMESPACE
