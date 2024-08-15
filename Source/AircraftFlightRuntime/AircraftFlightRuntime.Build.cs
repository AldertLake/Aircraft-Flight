// Some copyright should be here... will add it later..

using UnrealBuildTool;

public class AircraftFlightRuntime : ModuleRules
{

    public AircraftFlightRuntime(ReadOnlyTargetRules Target) : base(Target)
    {
        PCHUsage = ModuleRules.PCHUsageMode.UseExplicitOrSharedPCHs;

        //PublicIncludePaths.AddRange(new string[] { });
        //PrivateIncludePaths.AddRange(new string[] { });

        PublicDependencyModuleNames.AddRange(new string[] { "Core", "AnimGraphRuntime", "PhysicsCore" });
        PrivateDependencyModuleNames.AddRange(new string[] { "CoreUObject", "Engine", "Slate", "SlateCore" });
        //DynamicallyLoadedModuleNames.AddRange(new string[] { });
        PublicDependencyModuleNames.AddRange(new string[] { "Chaos", "ChaosCore", "ChaosVehicles", "ChaosVehiclesCore" });
        PrivateDependencyModuleNames.AddRange(new string[] { "ChaosVehicles" });

    }
}
