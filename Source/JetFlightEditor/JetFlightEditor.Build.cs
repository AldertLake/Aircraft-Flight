using UnrealBuildTool;

public class JetFlightEditor: ModuleRules
{
    public JetFlightEditor(ReadOnlyTargetRules Target) : base(Target)
    {
        PrivateDependencyModuleNames.AddRange(new string[] {"Core", "CoreUObject", "Engine"});

        PublicDependencyModuleNames.AddRange(
    new string[]
    {
        "Core",
        "CoreUObject",
        "Engine",
        "UnrealEd",           // Required for Editor nodes
        "AnimGraph",          // Required for AnimGraph nodes
        "BlueprintGraph",     // Required for K2 nodes
        "JetFlight"           // <--- YOUR RUNTIME MODULE NAME
    }
);
    }


}
