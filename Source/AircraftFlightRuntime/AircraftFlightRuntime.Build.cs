// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

using UnrealBuildTool;

public class AircraftFlightRuntime : ModuleRules
{

    public AircraftFlightRuntime(ReadOnlyTargetRules Target) : base(Target)
    {
        PCHUsage = ModuleRules.PCHUsageMode.UseExplicitOrSharedPCHs;


        PublicDependencyModuleNames.AddRange(new string[] { "Core", "CoreUObject", "Engine", "AnimGraphRuntime", "PhysicsCore" });
        PrivateDependencyModuleNames.AddRange(new string[] { "NetCore", "Slate", "SlateCore" });
        // Solver implementation is private; gameplay headers expose authoring/results only.
        PrivateDependencyModuleNames.AddRange(new string[] { "Chaos", "ChaosCore", "ChaosVehicles", "ChaosVehiclesCore" });
    }
}
