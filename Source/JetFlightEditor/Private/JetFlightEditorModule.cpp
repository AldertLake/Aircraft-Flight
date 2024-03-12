// ---------------------------------------------------
// Copyright (c) 2025 AldertLake. All Rights Reserved.
// GitHub:   https://github.com/AldertLake/
// Support:  https://ko-fi.com/aldertlake
// ---------------------------------------------------

#include "JetFlightEditorModule.h"
#include "JetFlightAssetTool.h"
#include "AssetToolsModule.h"
#include "IAssetTools.h"
#include "Styling/SlateStyleRegistry.h"
#include "Styling/SlateStyle.h"
#include "Misc/Paths.h"
#include "JetAnimConfig.h"

IMPLEMENT_MODULE(FJetFlightEditor, JetFlightEditor)

void FJetFlightEditor::StartupModule()
{
    StyleSet = MakeShared<FSlateStyleSet>("JetFlightStyle");
    IAssetTools& AssetTools = FModuleManager::LoadModuleChecked<FAssetToolsModule>("AssetTools").Get();

    // Custom Category (Optional for other assets)
    JetFlightCategory = AssetTools.RegisterAdvancedAssetCategory(FName(TEXT("JetFlight")), FText::FromString("Jet Flight"));

    // Register Jet Anim Config under built-in Animation category
    RegisterCustomAsset(FText::FromString("Jet Animation Config"), FColor(0, 162, 232), UJetAnimConfig::StaticClass(), "JetAnimConfig16.svg", "JetAnimConfig64.svg", EAssetTypeCategories::Animation);

    FSlateStyleRegistry::RegisterSlateStyle(*StyleSet.Get());
}

void FJetFlightEditor::RegisterCustomAsset(FText AssetName, FColor AssetColor, UClass* AssetClass, const FString& IconFileName, const FString& ThumbFileName, uint32 Category)
{
    IAssetTools& AssetTools = FModuleManager::LoadModuleChecked<FAssetToolsModule>("AssetTools").Get();

    TSharedRef<IAssetTypeActions> Action = MakeShared<FGenericDataAssetActions>(AssetName, AssetColor, AssetClass, Category);
    AssetTools.RegisterAssetTypeActions(Action);
    CreatedAssetTypeActions.Add(Action);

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

void FJetFlightEditor::ShutdownModule()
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