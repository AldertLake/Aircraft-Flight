using UnrealBuildTool;

public class JetWeapons: ModuleRules
{
    public JetWeapons(ReadOnlyTargetRules Target) : base(Target)
    {
        PrivateDependencyModuleNames.AddRange(new string[] {"Core", "CoreUObject", "Engine"});
    }
}
