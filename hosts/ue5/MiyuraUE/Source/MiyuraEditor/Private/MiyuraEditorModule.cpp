// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "Modules/ModuleManager.h"
#include "PropertyEditorModule.h"
#include "MiyuraRigAsset.h"
#include "MiyuraRigAssetDetails.h"

class FMiyuraEditorModule : public IModuleInterface
{
public:
	virtual void StartupModule() override
	{
		FPropertyEditorModule& PropertyModule = FModuleManager::LoadModuleChecked<FPropertyEditorModule>("PropertyEditor");
		PropertyModule.RegisterCustomClassLayout(
			UMiyuraRigAsset::StaticClass()->GetFName(),
			FOnGetDetailCustomizationInstance::CreateStatic(&FMiyuraRigAssetDetails::MakeInstance));
	}

	virtual void ShutdownModule() override
	{
		if (FModuleManager::Get().IsModuleLoaded("PropertyEditor"))
		{
			FPropertyEditorModule& PropertyModule = FModuleManager::GetModuleChecked<FPropertyEditorModule>("PropertyEditor");
			PropertyModule.UnregisterCustomClassLayout(UMiyuraRigAsset::StaticClass()->GetFName());
		}
	}
};

IMPLEMENT_MODULE(FMiyuraEditorModule, MiyuraEditor)
