// Copyright AetherVoxel. All rights reserved.

using UnrealBuildTool;

public class AetherVoxelEditorTarget : TargetRules
{
	public AetherVoxelEditorTarget(TargetInfo Target) : base(Target)
	{
		Type = TargetType.Editor;
		DefaultBuildSettings = BuildSettingsVersion.Latest;
		IncludeOrderVersion = EngineIncludeOrderVersion.Latest;
		ExtraModuleNames.Add("AetherVoxel");
	}
}
