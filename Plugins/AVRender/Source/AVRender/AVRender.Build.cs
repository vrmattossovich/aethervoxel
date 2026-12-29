// Copyright AetherVoxel. All rights reserved.

using UnrealBuildTool;

public class AVRender : ModuleRules
{
	public AVRender(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
		CppStandard = CppStandardVersion.Cpp20;

		// Dependency rule: engine modules + AVCore only. Never another AV feature plugin.
		// Tools/check_plugin_deps.py fails CI if this list gains one.
		PublicDependencyModuleNames.AddRange(new string[] { "Core", "CoreUObject", "Engine", "DeveloperSettings", "AVCore" });
		PrivateDependencyModuleNames.AddRange(new string[] { "ProceduralMeshComponent", "RHI", "RenderCore", "MeshDescription", "StaticMeshDescription", "PhysicsCore", "Slate", "SlateCore" });
		if (Target.bBuildEditor)
		{
			PrivateDependencyModuleNames.Add("AssetRegistry"); // AVGroundTextureBaker and AVPlantBaker create assets
			PrivateDependencyModuleNames.Add("ImageCore"); // AVGroundTextureBaker reads scanned textures
		}
	}
}
