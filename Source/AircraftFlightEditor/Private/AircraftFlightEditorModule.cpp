// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "AircraftFlightEditorModule.h"
#include "AircraftAssetTools.h"
#include "AssetToolsModule.h"
#include "IAssetTools.h"
#include "Styling/SlateStyleRegistry.h"
#include "Styling/SlateStyle.h"
#include "Misc/Paths.h"
#include "Animation/AnimationConfiguration.h"
#include "Propulsion/AircraftEngineConfig.h"
#include "Configuration/FlightConfiguration.h"

IMPLEMENT_MODULE(FAircraftFlightEditor, AircraftFlightEditor)

void FAircraftFlightEditor::StartupModule()
{
    StyleSet = MakeShared<FSlateStyleSet>("AircraftFlightStyle");
    IAssetTools& AssetTools = FModuleManager::LoadModuleChecked<FAssetToolsModule>("AssetTools").Get();

    // Custom Category (Optional for other assets)
    AircraftFlightCategory = AssetTools.RegisterAdvancedAssetCategory(FName(TEXT("AircraftFlight")), FText::FromString("Aircraft Flight"));

    // Register Jet Anim Config under built-in Animation category
    RegisterCustomAsset(FText::FromString("Jet Animation Config"), FColor(0, 162, 232), UAircraftAnimConfig::StaticClass(), "JetAnimConfig16.svg", "JetAnimConfig64.svg", EAssetTypeCategories::Animation);

    RegisterCustomAsset(FText::FromString("Aircraft Engine Config"),FColor(240,140,40),UAircraftEngineConfig::StaticClass(),TEXT(""),TEXT(""),AircraftFlightCategory);
    RegisterCustomAsset(FText::FromString("Fixed Wing Flight Config"),FColor(70,160,220),UFixedWingFlightConfig::StaticClass(),TEXT(""),TEXT(""),AircraftFlightCategory);

    FSlateStyleRegistry::RegisterSlateStyle(*StyleSet.Get());
}

void FAircraftFlightEditor::RegisterCustomAsset(FText AssetName, FColor AssetColor, UClass* AssetClass, const FString& IconFileName, const FString& ThumbFileName, uint32 Category)
{
    IAssetTools& AssetTools = FModuleManager::LoadModuleChecked<FAssetToolsModule>("AssetTools").Get();

    TSharedRef<IAssetTypeActions> Action = MakeShared<FGenericDataAssetActions>(AssetName, AssetColor, AssetClass, Category);
    AssetTools.RegisterAssetTypeActions(Action);
    CreatedAssetTypeActions.Add(Action);

    if(IconFileName.IsEmpty() || ThumbFileName.IsEmpty())return;

    FString ResourceDir = FPaths::ProjectPluginsDir() / TEXT("JetFlight/Resources");
    FString ClassName = AssetClass->GetName();

    auto CreateBrush = [](const FString& FilePath, const FVector2D& Size) -> FSlateBrush* {
        if (FPaths::GetExtension(FilePath).Equals(TEXT("svg"), ESearchCase::IgnoreCase))
        {
            return new FSlateVectorImageBrush(FilePath, Size);
        }
        return new FSlateImageBrush(FilePath, Size);
        };

    FString IconPath = ResourceDir / IconFileName;
    StyleSet->Set(FName("ClassIcon." + ClassName), CreateBrush(IconPath, FVector2D(16.0f, 16.0f)));

    FString ThumbPath = ResourceDir / ThumbFileName;
    StyleSet->Set(FName("ClassThumbnail." + ClassName), CreateBrush(ThumbPath, FVector2D(64.0f, 64.0f)));
}

void FAircraftFlightEditor::ShutdownModule()
{
    if (FModuleManager::Get().IsModuleLoaded("AssetTools"))
    {
        IAssetTools& AssetTools = FModuleManager::GetModuleChecked<FAssetToolsModule>("AssetTools").Get();
        for (auto& Action : CreatedAssetTypeActions)
        {
            AssetTools.UnregisterAssetTypeActions(Action.ToSharedRef());
        }
    }
    CreatedAssetTypeActions.Empty();

    if (StyleSet.IsValid())
    {
        FSlateStyleRegistry::UnRegisterSlateStyle(*StyleSet.Get());
        StyleSet.Reset();
    }
}
