// Copyright AetherVoxel. All rights reserved.

using UnrealBuildTool;

public class AVPlanetGen : ModuleRules
{
	public AVPlanetGen(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
		CppStandard = CppStandardVersion.Cpp20;

		// Determinism: generation must give the same bits on every platform, so no fast-math and
		// no FMA contraction in this module (golden hashes in PlanetGen/Tests depend on it).
		FPSemantics = FPSemanticsMode.Precise;

		// Dependency rule: engine modules + AVCore only. Never another AV feature plugin.
		// Tools/check_plugin_deps.py fails CI if this list gains one.
		PublicDependencyModuleNames.AddRange(new string[] { "Core", "CoreUObject", "Engine", "DeveloperSettings", "AVCore" });
		PrivateDependencyModuleNames.AddRange(new string[] { "ImageCore" });
	}
}
