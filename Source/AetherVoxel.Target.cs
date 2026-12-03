// Copyright AetherVoxel. All rights reserved.

using UnrealBuildTool;

public class AetherVoxelTarget : TargetRules
{
	public AetherVoxelTarget(TargetInfo Target) : base(Target)
	{
		Type = TargetType.Game;
		DefaultBuildSettings = BuildSettingsVersion.Latest;
		IncludeOrderVersion = EngineIncludeOrderVersion.Latest;
		ExtraModuleNames.Add("AetherVoxel");
	}
}
