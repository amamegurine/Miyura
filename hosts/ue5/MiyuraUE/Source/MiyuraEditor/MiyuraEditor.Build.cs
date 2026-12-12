// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
using UnrealBuildTool;

public class MiyuraEditor : ModuleRules
{
	public MiyuraEditor(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;

		PublicDependencyModuleNames.AddRange(new string[]
		{
			"Core", "CoreUObject", "Engine", "MiyuraRuntime", "MiyuraRig"
		});
		PrivateDependencyModuleNames.AddRange(new string[]
		{
			"Slate", "SlateCore", "UnrealEd", "PropertyEditor", "AnimGraph", "BlueprintGraph", "AnimGraphRuntime"
		});
	}
}
