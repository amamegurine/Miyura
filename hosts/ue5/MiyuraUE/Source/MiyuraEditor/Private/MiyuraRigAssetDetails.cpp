// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "MiyuraRigAssetDetails.h"

#include "DetailCategoryBuilder.h"
#include "DetailLayoutBuilder.h"
#include "DetailWidgetRow.h"
#include "ScopedTransaction.h"
#include "MiyuraRigAsset.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/Text/STextBlock.h"

#define LOCTEXT_NAMESPACE "MiyuraRigAssetDetails"

TSharedRef<IDetailCustomization> FMiyuraRigAssetDetails::MakeInstance()
{
	return MakeShared<FMiyuraRigAssetDetails>();
}

void FMiyuraRigAssetDetails::CustomizeDetails(IDetailLayoutBuilder& DetailBuilder)
{
	TArray<TWeakObjectPtr<UObject>> Objects;
	DetailBuilder.GetObjectsBeingCustomized(Objects);
	if (Objects.Num() != 1)
	{
		return;
	}
	TWeakObjectPtr<UMiyuraRigAsset> Asset = Cast<UMiyuraRigAsset>(Objects[0].Get());
	if (!Asset.IsValid())
	{
		return;
	}

	IDetailCategoryBuilder& Category = DetailBuilder.EditCategory("Presets", LOCTEXT("PresetsCategory", "Presets"), ECategoryPriority::Important);

	// The rig rejected the presets (schema v1 document, hand-edited error): say why and offer the reset
	Category.AddCustomRow(LOCTEXT("PresetStatusFilter", "Preset Status"))
	.Visibility(TAttribute<EVisibility>::CreateLambda([Asset]()
	{
		return Asset.IsValid() && !Asset->PresetsStatus.IsEmpty() ? EVisibility::Visible : EVisibility::Collapsed;
	}))
	.NameContent()
	[
		SNew(STextBlock)
		.Font(IDetailLayoutBuilder::GetDetailFont())
		.ColorAndOpacity(FSlateColor(FLinearColor(1.0f, 0.4f, 0.3f)))
		.AutoWrapText(true)
		.Text_Lambda([Asset]()
		{
			return Asset.IsValid() ? FText::Format(LOCTEXT("PresetRejected", "Presets rejected: {0}"), FText::FromString(Asset->PresetsStatus))
			                       : FText::GetEmpty();
		})
	]
	.ValueContent()
	[
		SNew(SButton)
		.Text(LOCTEXT("ResetToPluginDefaults", "Reset to plugin defaults"))
		.OnClicked_Lambda([Asset]()
		{
			if (UMiyuraRigAsset* A = Asset.Get())
			{
				const FScopedTransaction Tx(LOCTEXT("ResetDefaults", "Reset Miyura Presets To Plugin Defaults"));
				A->RestoreDefaults();
			}
			return FReply::Handled();
		})
	];
}

#undef LOCTEXT_NAMESPACE
