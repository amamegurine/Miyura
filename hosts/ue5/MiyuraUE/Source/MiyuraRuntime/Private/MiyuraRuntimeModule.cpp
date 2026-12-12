// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "Modules/ModuleManager.h"
#include "HAL/PlatformProcess.h"
#include "Interfaces/IPluginManager.h"
#include "Misc/Paths.h"

DEFINE_LOG_CATEGORY_STATIC(LogMiyuraRuntime, Log, All);

class FMiyuraRuntimeModule : public IModuleInterface
{
public:
	virtual void StartupModule() override
	{
#if PLATFORM_WINDOWS
		// miyura.dll 是延迟加载的：必须在第一次调用 rig 之前显式载入
		TSharedPtr<IPlugin> Plugin = IPluginManager::Get().FindPlugin(TEXT("MiyuraUE"));
		if (!Plugin.IsValid())
		{
			return;
		}
		const FString Base = Plugin->GetBaseDir();
		const FString Candidates[] = {
			FPaths::Combine(Base, TEXT("Binaries/ThirdParty/MiyuraRig/Win64/miyura.dll")),
			FPaths::Combine(Base, TEXT("Source/ThirdParty/MiyuraRig/bin/Win64/miyura.dll")),
		};
		for (const FString& Path : Candidates)
		{
			if (FPaths::FileExists(Path))
			{
				RigDll = FPlatformProcess::GetDllHandle(*Path);
				if (RigDll)
				{
					return;
				}
			}
		}
		UE_LOG(LogMiyuraRuntime, Error, TEXT("miyura.dll could not be loaded; run tools/build_ue5_plugin.cmd to stage it."));
#endif
	}

	virtual void ShutdownModule() override
	{
#if PLATFORM_WINDOWS
		if (RigDll)
		{
			FPlatformProcess::FreeDllHandle(RigDll);
			RigDll = nullptr;
		}
#endif
	}

private:
	void* RigDll = nullptr;
};

IMPLEMENT_MODULE(FMiyuraRuntimeModule, MiyuraRuntime)
