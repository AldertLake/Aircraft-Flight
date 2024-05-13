// ---------------------------------------------------
// Copyright (c) 2025 AldertLake. All Rights Reserved.
// GitHub:   https://github.com/AldertLake/
// Support:  https://ko-fi.com/aldertlake
// ---------------------------------------------------

using UnrealBuildTool;

public class AircraftFlightEditor : ModuleRules
{
    public AircraftFlightEditor(ReadOnlyTargetRules Target) : base(Target)
    {
        PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;

        PublicDependencyModuleNames.AddRange(new string[] {
            "Core",
            "CoreUObject",
            "Engine",
            "AircraftFlightRuntime"
        });

        PrivateDependencyModuleNames.AddRange(new string[] {
            "UnrealEd",   
            "AssetTools", 
            "Slate",  
            "SlateCore"
        });
    }
}
