// Copyright AetherVoxel. All rights reserved.

using UnrealBuildTool;

public class AVUI : ModuleRules
{
	public AVUI(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
		CppStandard = CppStandardVersion.Cpp20;

		// Dependency rule: engine modules + AVCore only. Never another AV feature plugin.
		// Tools/check_plugin_deps.py fails CI if this list gains one.
		PublicDependencyModuleNames.AddRange(new string[] { "Core", "CoreUObject", "Engine", "InputCore", "AVCore" });
		// Slate draws every instrument, the HUD and the menus in C++ (no UMG assets); UMG only for
		// UWidgetComponent, which puts the glass displays into the cockpit.
		PrivateDependencyModuleNames.AddRange(new string[] { "Slate", "SlateCore", "UMG", "ApplicationCore" });
	}
}
