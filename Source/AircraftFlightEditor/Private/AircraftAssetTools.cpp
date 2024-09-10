// ---------------------------------------------------
// Copyright (c) 2025 AldertLake. All Rights Reserved.
// GitHub:   https://github.com/AldertLake/
// Support:  https://ko-fi.com/aldertlake
// ---------------------------------------------------

#include "AircraftAssetTools.h"
#include "AnimationConfiguration.h"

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
