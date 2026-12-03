// Copyright AetherVoxel. All rights reserved.

using UnrealBuildTool;

public class AVAudio : ModuleRules
{
	public AVAudio(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
		CppStandard = CppStandardVersion.Cpp20;

		// Dependency rule: engine modules + AVCore only. Never another AV feature plugin.
		// Tools/check_plugin_deps.py fails CI if this list gains one.
		PublicDependencyModuleNames.AddRange(new string[] { "Core", "CoreUObject", "Engine", "AVCore", "MetasoundEngine", "MetasoundFrontend", "AudioMixer" });
	}
}
