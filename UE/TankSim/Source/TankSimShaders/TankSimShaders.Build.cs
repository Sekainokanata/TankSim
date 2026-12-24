using UnrealBuildTool;

/** Shaders of our own. A module by itself, because the engine wants to know them long before the game starts (PostConfigInit). */
public class TankSimShaders : ModuleRules
{
	public TankSimShaders(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
		PublicDependencyModuleNames.AddRange(new string[] { "Core" });
		PrivateDependencyModuleNames.AddRange(new string[] { "CoreUObject", "RHI", "RenderCore" });
	}
}
