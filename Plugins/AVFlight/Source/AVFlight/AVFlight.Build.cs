// Copyright AetherVoxel. All rights reserved.

using UnrealBuildTool;

public class AVFlight : ModuleRules
{
	public AVFlight(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
		CppStandard = CppStandardVersion.Cpp20;

		// Dependency rule: engine modules + AVCore only. Never another AV feature plugin.
		// Tools/check_plugin_deps.py fails CI if this list gains one.
		PublicDependencyModuleNames.AddRange(new string[] { "Core", "CoreUObject", "Engine", "InputCore", "EnhancedInput", "AVCore" });
		// The saucer's hull is generated (AVSaucerHullMesh.h) into a procedural mesh.
		PublicDependencyModuleNames.Add("ProceduralMeshComponent");
	}
}
