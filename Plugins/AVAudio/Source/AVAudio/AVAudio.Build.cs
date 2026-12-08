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
		// All sound is synthesised in C++ (Pure/), hosted by AudioMixer synth components; no
		// MetaSound graphs or sample assets are required.
		PublicDependencyModuleNames.AddRange(new string[] { "Core", "CoreUObject", "Engine", "AVCore", "AudioMixer", "InputCore", "EnhancedInput" });
	}
}
