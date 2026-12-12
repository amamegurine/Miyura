// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
using UnrealBuildTool;

public class MiyuraTest : ModuleRules
{
	public MiyuraTest(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
		PublicDependencyModuleNames.AddRange(new string[]
		{
			"Core", "CoreUObject", "Engine", "AnimGraphRuntime", "MiyuraRuntime", "MiyuraRig"
		});
		PrivateDependencyModuleNames.AddRange(new string[]
		{
			"UnrealEd", "AnimGraph", "BlueprintGraph", "AssetTools", "Json", "MiyuraEditor"
		});
	}
}
