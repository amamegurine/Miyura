// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
using UnrealBuildTool;

public class MiyuraRuntime : ModuleRules
{
	public MiyuraRuntime(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;

		PublicDependencyModuleNames.AddRange(new string[]
		{
			"Core", "CoreUObject", "Engine", "AnimGraphRuntime", "MiyuraRig"
		});
		PrivateDependencyModuleNames.AddRange(new string[]
		{
			"Json", "Projects"
		});
	}
}
