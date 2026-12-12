// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
using System.IO;
using UnrealBuildTool;

public class MiyuraRig : ModuleRules
{
	public MiyuraRig(ReadOnlyTargetRules Target) : base(Target)
	{
		Type = ModuleType.External;

		string Root = ModuleDirectory;
		PublicSystemIncludePaths.Add(Path.Combine(Root, "include"));

		if (Target.Platform == UnrealTargetPlatform.Win64)
		{
			PublicDefinitions.Add("MIYURA_RIG_USE_SHARED=1");
			PublicAdditionalLibraries.Add(Path.Combine(Root, "lib", "Win64", "miyura.lib"));
			PublicDelayLoadDLLs.Add("miyura.dll");
			// 打包时把 DLL 放到插件 Binaries/ThirdParty 下；运行时由 MiyuraRuntime 模块启动时显式加载
			RuntimeDependencies.Add("$(PluginDir)/Binaries/ThirdParty/MiyuraRig/Win64/miyura.dll",
				Path.Combine(Root, "bin", "Win64", "miyura.dll"));
		}
	}
}
