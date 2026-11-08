// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "AircraftAssetTools.h"
#include "Animation/AnimationConfiguration.h"

FGenericDataAssetActions::FGenericDataAssetActions(FText InName, FColor InColor, UClass* InClass, uint32 InCategory)
    : Name(InName), Color(InColor), SupportedClass(InClass), AssetCategory(InCategory) {
}

UJetAnimConfigFactory::UJetAnimConfigFactory()
{
    SupportedClass = UAircraftAnimConfig::StaticClass();
    bCreateNew = true;
    bEditAfterNew = true;
}

UObject* UJetAnimConfigFactory::FactoryCreateNew(UClass* Class, UObject* InParent, FName Name, EObjectFlags Flags, UObject* Context, FFeedbackContext* Warn)
{
    return NewObject<UAircraftAnimConfig>(InParent, Class, Name, Flags);
}

#include "Propulsion/AircraftEngineConfig.h"
#include "Configuration/FlightConfiguration.h"

UAircraftEngineConfigFactory::UAircraftEngineConfigFactory()
{ SupportedClass=UAircraftEngineConfig::StaticClass(); bCreateNew=true; bEditAfterNew=true; }
UObject* UAircraftEngineConfigFactory::FactoryCreateNew(UClass* Class,UObject* InParent,FName Name,EObjectFlags Flags,UObject* Context,FFeedbackContext* Warn)
{
    UAircraftEngineConfig* Asset=NewObject<UAircraftEngineConfig>(InParent,Class,Name,Flags);
    InitializeF110GE129Defaults_GameThread(Asset->Settings);
    return Asset;
}

UFixedWingFlightConfigFactory::UFixedWingFlightConfigFactory()
{ SupportedClass=UFixedWingFlightConfig::StaticClass(); bCreateNew=true; bEditAfterNew=true; }
UObject* UFixedWingFlightConfigFactory::FactoryCreateNew(UClass* Class,UObject* InParent,FName Name,EObjectFlags Flags,UObject* Context,FFeedbackContext* Warn)
{ return NewObject<UFixedWingFlightConfig>(InParent,Class,Name,Flags); }
