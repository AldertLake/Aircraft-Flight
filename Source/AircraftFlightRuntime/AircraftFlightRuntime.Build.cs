// Some copyright should be here...

using UnrealBuildTool;

public class AircraftFlightRuntime : ModuleRules
{
    private readonly bool bUseChaosVehicles = true;

    public AircraftFlightRuntime(ReadOnlyTargetRules Target) : base(Target)
    {
        PCHUsage = ModuleRules.PCHUsageMode.UseExplicitOrSharedPCHs;

        PublicIncludePaths.AddRange(new string[] { });
        PrivateIncludePaths.AddRange(new string[] { });

        PublicDependencyModuleNames.AddRange(new string[] { "Core", "AnimGraphRuntime", "PhysicsCore" });
        PrivateDependencyModuleNames.AddRange(new string[] { "CoreUObject", "Engine", "Slate", "SlateCore" });
        DynamicallyLoadedModuleNames.AddRange(new string[] { });

        if (bUseChaosVehicles)
        {
            PublicDefinitions.Add("WITH_CHAOS_VEHICLE=1");
            PublicDependencyModuleNames.AddRange(new string[] { "Chaos", "ChaosCore", "ChaosVehicles", "ChaosVehiclesCore" });
            PrivateDependencyModuleNames.AddRange(new string[] { "ChaosVehicles" });
        }
        else
        {
            PublicDefinitions.Add("WITH_CHAOS_VEHICLE=0");
        }
    }
}
