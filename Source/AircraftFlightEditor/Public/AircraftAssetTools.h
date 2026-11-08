// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "CoreMinimal.h"
#include "AssetTypeActions_Base.h"
#include "Factories/Factory.h"
#include "AircraftAssetTools.generated.h"

class FGenericDataAssetActions : public FAssetTypeActions_Base
{
public:
    FGenericDataAssetActions(FText InName, FColor InColor, UClass* InClass, uint32 InCategory);

    virtual FText GetName() const override { return Name; }
    virtual FColor GetTypeColor() const override { return Color; }
    virtual UClass* GetSupportedClass() const override { return SupportedClass; }
    virtual uint32 GetCategories() override { return AssetCategory; }

private:
    FText Name;
    FColor Color;
    UClass* SupportedClass;
    uint32 AssetCategory;
};

UCLASS()
class AIRCRAFTFLIGHTEDITOR_API UJetAnimConfigFactory : public UFactory
{
    GENERATED_BODY()
public:
    UJetAnimConfigFactory();
    virtual UObject* FactoryCreateNew(UClass* Class, UObject* InParent, FName Name, EObjectFlags Flags, UObject* Context, FFeedbackContext* Warn) override;
};

UCLASS()
class AIRCRAFTFLIGHTEDITOR_API UAircraftEngineConfigFactory : public UFactory
{
    GENERATED_BODY()
public:
    UAircraftEngineConfigFactory();
    virtual UObject* FactoryCreateNew(UClass* Class,UObject* InParent,FName Name,EObjectFlags Flags,UObject* Context,FFeedbackContext* Warn) override;
};

UCLASS()
class AIRCRAFTFLIGHTEDITOR_API UFixedWingFlightConfigFactory : public UFactory
{
    GENERATED_BODY()
public:
    UFixedWingFlightConfigFactory();
    virtual UObject* FactoryCreateNew(UClass* Class,UObject* InParent,FName Name,EObjectFlags Flags,UObject* Context,FFeedbackContext* Warn) override;
};
