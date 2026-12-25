// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "MiyuraRigAssetDetails.h"

#include "DetailCategoryBuilder.h"
#include "DetailLayoutBuilder.h"
#include "DetailWidgetRow.h"
#include "IDetailGroup.h"
#include "IDetailPropertyRow.h"
#include "IPropertyUtilities.h"
#include "Internationalization/Culture.h"
#include "Internationalization/Internationalization.h"
#include "PropertyHandle.h"
#include "ScopedTransaction.h"
#include "MiyuraRigAsset.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/Text/STextBlock.h"

#define LOCTEXT_NAMESPACE "MiyuraRigAssetDetails"

namespace
{
	/** The plugin ships no localization data: Chinese editors get the names of the Blender panel, all others English */
	FText Tr(const TCHAR* En, const TCHAR* Zh)
	{
		const bool bZh = FInternationalization::Get().GetCurrentLanguage()->GetTwoLetterISOLanguageName() == TEXT("zh");
		return FText::FromString(bZh ? Zh : En);
	}

	struct FFeelRow
	{
		const TCHAR* Property;
		FText Name;
		FText Tip;
	};

	TArray<FFeelRow> FeelRows()
	{
		return {
			{TEXT("Soft"), Tr(TEXT("Soft"), TEXT("软硬")), Tr(TEXT("0 stiff, 1 soft. Softer hair swings more slowly."), TEXT("0 最硬，1 最软。越软摆得越慢。"))},
			{TEXT("Settle"), Tr(TEXT("Settle"), TEXT("停得干脆")), Tr(TEXT("Higher values stop without swinging back and forth."), TEXT("越高越不会来回晃。"))},
			{TEXT("Float"), Tr(TEXT("Float"), TEXT("飘逸")), Tr(TEXT("Higher values feel lighter and follow the movement with a wider swing."), TEXT("越高越轻，也越容易跟着动作甩起来。"))},
			{TEXT("SwingLimit"), Tr(TEXT("Swing Limit"), TEXT("甩动幅度上限")), Tr(TEXT("How far each segment may bend."), TEXT("每一节最多能折多大的角度。"))},
		};
	}
}

void FMiyuraRigAssetDetails::Refresh()
{
	if (const TSharedPtr<IPropertyUtilities> U = Utilities.Pin())
	{
		U->RequestForceRefresh();
	}
}

void FMiyuraRigAssetDetails::AddFeel(IDetailLayoutBuilder& DetailBuilder, UMiyuraRigAsset* Asset)
{
	Utilities = DetailBuilder.GetPropertyUtilities();
	Asset->OnFeelLayoutChanged.AddSP(this, &FMiyuraRigAssetDetails::Refresh);

	IDetailCategoryBuilder& Category = DetailBuilder.EditCategory("Feel", Tr(TEXT("Feel"), TEXT("手感")), ECategoryPriority::Important);
	const TSharedRef<IPropertyHandle> List = DetailBuilder.GetProperty(GET_MEMBER_NAME_CHECKED(UMiyuraRigAsset, Feel));
	DetailBuilder.HideProperty(List);
	const TArray<FFeelRow> Rows = FeelRows();
	const TWeakObjectPtr<UMiyuraRigAsset> Weak = Asset;
	const bool bKnown = Asset->UsedPresets.Num() > 0;
	for (const bool bUsed : {true, false})
	{
		for (int32 i = 0; i < Asset->Feel.Num(); ++i)
		{
			const FName Preset = Asset->Feel[i].Preset;
			if ((!bKnown || Asset->UsedPresets.Contains(Preset)) != bUsed)
			{
				continue;
			}
			const FString& Label = Asset->Feel[i].Label;
			const FString Zh = Label.IsEmpty() ? Preset.ToString() : FString::Printf(TEXT("%s（%s）"), *Label, *Preset.ToString());
			IDetailGroup& Group = Category.AddGroup(Preset, Tr(*Preset.ToString(), *Zh), !bUsed, bKnown && bUsed);
			const TSharedPtr<IPropertyHandle> Item = List->GetChildHandle(i);
			for (int32 k = 0; Item.IsValid() && k < Rows.Num(); ++k)
			{
				const TSharedPtr<IPropertyHandle> H = Item->GetChildHandle(FName(Rows[k].Property));
				if (!H.IsValid())
				{
					continue;
				}
				auto Changed = [Weak, i, k]() { return Weak.IsValid() && Weak->Feel.IsValidIndex(i) && (Weak->Feel[i].Changed & (1 << k)) != 0; };
				Group.AddPropertyRow(H.ToSharedRef())
				.DisplayName(Rows[k].Name)
				.ToolTip(Rows[k].Tip)
				.OverrideResetToDefault(FResetToDefaultOverride::Create(TAttribute<bool>::CreateLambda(Changed), FSimpleDelegate::CreateLambda([Weak, Preset, k]()
				{
					if (UMiyuraRigAsset* A = Weak.Get())
					{
						const FScopedTransaction Tx(LOCTEXT("ResetFeelSlider", "Reset Miyura Feel Slider"));
						A->ResetFeelSlider(Preset, k);
					}
				})));
			}
		}
	}
}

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

	AddFeel(DetailBuilder, Asset.Get());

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
