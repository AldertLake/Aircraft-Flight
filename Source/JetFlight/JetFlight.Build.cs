// Some copyright should be here...

using UnrealBuildTool;

public class JetFlight : ModuleRules
{
	public JetFlight(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = ModuleRules.PCHUsageMode.UseExplicitOrSharedPCHs;
		
		PublicIncludePaths.AddRange(
			new string[] {
				// ... add public include paths required here ...
			}
			);
				
		
		PrivateIncludePaths.AddRange(
			new string[] {
				// ... add other private include paths required here ...
			}
			);
			
		
		PublicDependencyModuleNames.AddRange(
			new string[]
			{
				"Core",
                "AnimGraphRuntime",
                "PhysicsCore",

                "Chaos",            // Required for TSimCallbackObject and Solver
            "ChaosCore",        // Required for basic Chaos types

			"ChaosVehicles",      // <--- ADD THIS
        "ChaosVehiclesCore"  // <--- AND THIS (Safety)
				// ... add other public dependencies that you statically link with here ...
			}
			);
			
		
		PrivateDependencyModuleNames.AddRange(
			new string[]
			{
				"CoreUObject",
				"Engine",
				"Slate",
				"SlateCore",
                "ChaosVehicles"
            }
			);
		
		
		DynamicallyLoadedModuleNames.AddRange(
			new string[]
			{
				// ... add any modules that your module loads dynamically here ...
			}
			);
	}
}
