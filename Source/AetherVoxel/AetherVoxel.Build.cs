// Copyright AetherVoxel. All rights reserved.

using UnrealBuildTool;

public class AetherVoxel : ModuleRules
{
	public AetherVoxel(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
		CppStandard = CppStandardVersion.Cpp20;

		// The game module is the composition root: it is the only module allowed to depend on
		// several feature plugins at once (to wire game mode, pawns and defaults together).
		PublicDependencyModuleNames.AddRange(new string[] { "Core", "CoreUObject", "Engine", "InputCore", "EnhancedInput", "AVCore" });
	}
}
