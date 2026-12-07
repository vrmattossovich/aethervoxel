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
		PrivateDependencyModuleNames.AddRange(new string[] { "ProceduralMeshComponent", "RenderCore", "RHI", "Renderer", "PhysicsCore" });

		// Terrain renderer (AVTerrainMeshComponent). Set AV_VOXEL_WITH_PROXY to 0 if the custom scene
		// proxy fails to compile on a new engine version: terrain then draws through the clustered
		// ProceduralMeshComponent fallback (AV.Voxel.Renderer 0). AV_VOXEL_PROXY_RAYTRACING = 0 keeps
		// the proxy but leaves terrain out of hardware ray tracing.
		PublicDefinitions.Add("AV_VOXEL_WITH_PROXY=1");
		PublicDefinitions.Add("AV_VOXEL_PROXY_RAYTRACING=1");
	}
}
