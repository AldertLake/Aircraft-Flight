// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "CoreMinimal.h"
#include "Modules/ModuleManager.h"
#include "IAssetTypeActions.h"

class FAircraftFlightEditor : public IModuleInterface
{
public:
    virtual void StartupModule() override;
    virtual void ShutdownModule() override;

private:
    void RegisterCustomAsset(FText AssetName, FColor AssetColor, UClass* AssetClass, const FString& Icon16FileName, const FString& Thumb64FileName, uint32 Category);

    TArray<TSharedPtr<IAssetTypeActions>> CreatedAssetTypeActions;
    TSharedPtr<class FSlateStyleSet> StyleSet;
    uint32 AircraftFlightCategory; //USED FOR CUSTOM CATEGORIES
};
