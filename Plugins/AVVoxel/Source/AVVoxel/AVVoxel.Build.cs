// Copyright AetherVoxel. All rights reserved.

using UnrealBuildTool;

public class AVVoxel : ModuleRules
{
	public AVVoxel(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
		CppStandard = CppStandardVersion.Cpp20;

		// Seam vertices are shared between independently meshed chunks bit for bit; keep
		// floating point strict (no fused multiply-add contraction, no fast-math reordering).
		FPSemantics = FPSemanticsMode.Precise;

		// Dependency rule: engine modules + AVCore only. Never another AV feature plugin.
		// Tools/check_plugin_deps.py fails CI if this list gains one.
		PublicDependencyModuleNames.AddRange(new string[] { "Core", "CoreUObject", "Engine", "AVCore" });
		PrivateDependencyModuleNames.AddRange(new string[] { "ProceduralMeshComponent" });
	}
}
