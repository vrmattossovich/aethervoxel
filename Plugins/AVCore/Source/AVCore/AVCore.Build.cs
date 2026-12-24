// Copyright AetherVoxel. All rights reserved.

using UnrealBuildTool;

public class AVCore : ModuleRules
{
	public AVCore(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
		CppStandard = CppStandardVersion.Cpp20;

		PublicDependencyModuleNames.AddRange(new string[]
		{
			"Core",
			"CoreUObject",
			"Engine",
		});

		// AV.Perf.Bench reads the GPU and thread timings.
		PrivateDependencyModuleNames.AddRange(new string[] { "RHI", "RenderCore" });
		// AVCockpitPartLibrary bakes meshes in the editor.
		PrivateDependencyModuleNames.AddRange(new string[] { "MeshDescription", "StaticMeshDescription", "PhysicsCore" });
		if (Target.bBuildEditor)
		{
			PrivateDependencyModuleNames.Add("AssetRegistry");
		}

		// AVCore is the root of the dependency graph: it must never depend on another AV plugin.
		// Tools/check_plugin_deps.py enforces this in CI.
	}
}
