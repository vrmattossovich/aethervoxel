// Copyright AetherVoxel. All rights reserved.

using UnrealBuildTool;

public class AVPlayer : ModuleRules
{
	public AVPlayer(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
		CppStandard = CppStandardVersion.Cpp20;

		// Dependency rule: engine modules + AVCore only. Never another AV feature plugin.
		// Tools/check_plugin_deps.py fails CI if this list gains one.
		PublicDependencyModuleNames.AddRange(new string[] { "Core", "CoreUObject", "Engine", "EnhancedInput", "AVCore" });
		// ImageCore: FImageView, for the self-tests that save and measure their own screenshots.
		PrivateDependencyModuleNames.AddRange(new string[] { "ImageCore" });
	}
}
