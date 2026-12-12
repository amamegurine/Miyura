// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "MiyuraRigAssetDetails.h"

#include "DetailCategoryBuilder.h"
#include "DetailLayoutBuilder.h"
#include "DetailWidgetRow.h"
#include "IDetailGroup.h"
#include "ScopedTransaction.h"
#include "MiyuraRigAsset.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/Input/SSpinBox.h"
#include "Widgets/Text/STextBlock.h"

#define LOCTEXT_NAMESPACE "MiyuraRigAssetDetails"

namespace
{
	const std::vector<MiyuraHost::ParamMeta>& Meta()
	{
		static const std::vector<MiyuraHost::ParamMeta> Table = MiyuraHost::LoadParamMeta();
		return Table;
	}

	void AddParamRow(IDetailGroup& Group, const MiyuraHost::ParamMeta& M, TWeakObjectPtr<UMiyuraRigAsset> Asset)
	{
		const FString Name = UTF8_TO_TCHAR(M.name.c_str());
		const FText Display = FText::FromString(Name);
		const FText Tip = FText::FromString(UTF8_TO_TCHAR(M.unit.c_str()));
		const bool bPending = M.Pending();
		const bool bHasMin = (M.info.flags & MIYURA_RIG_PARAM_FLAG_HAS_MIN) != 0;
		const bool bHasMax = (M.info.flags & MIYURA_RIG_PARAM_FLAG_HAS_MAX) != 0;
		const bool bInteger = M.info.type != MIYURA_RIG_PARAM_TYPE_FLOAT;
		const double Neutral = static_cast<double>(M.info.default_value);
		const double MinV = (M.info.flags & MIYURA_RIG_PARAM_FLAG_SENTINEL_MINUS_ONE) ? -1.0 : static_cast<double>(M.info.min_value);
		const double MaxV = static_cast<double>(M.info.max_value);
		// 实例级扩展字段（PARAM_FLAG_INSTANCE）不进预设 JSON：存 InstanceParams，建模时走 set_extension_param
		const bool bInstance = (M.info.flags & MIYURA_RIG_PARAM_FLAG_INSTANCE) != 0;

		FDetailWidgetRow& Row = Group.AddWidgetRow();
		Row.FilterString(Display);
		Row.NameContent()
		[
			SNew(STextBlock)
			.Text(Display)
			.ToolTipText(Tip)
			.Font(IDetailLayoutBuilder::GetDetailFont())
		];
		Row.ValueContent()
		.MinDesiredWidth(120.0f)
		[
			SNew(SSpinBox<double>)
			.Font(IDetailLayoutBuilder::GetDetailFont())
			.IsEnabled(!bPending)
			.ToolTipText(Tip)
			.MinValue(bHasMin ? TOptional<double>(MinV) : TOptional<double>())
			.MaxValue(bHasMax ? TOptional<double>(MaxV) : TOptional<double>())
			.Delta(bInteger ? 1.0 : 0.001)
			.Value_Lambda([Asset, Name, Neutral, bInstance]()
			{
				if (!Asset.IsValid())
				{
					return Neutral;
				}
				return bInstance ? Asset->GetInstanceParam(Name, Neutral) : Asset->GetEffectiveParam(Name, Neutral);
			})
			.OnValueCommitted_Lambda([Asset, Name, bInstance](double NewValue, ETextCommit::Type)
			{
				if (UMiyuraRigAsset* A = Asset.Get())
				{
					const FScopedTransaction Tx(LOCTEXT("EditParam", "Edit Miyura Parameter"));
					if (bInstance)
					{
						A->SetInstanceParam(Name, NewValue);
					}
					else
					{
						A->SetParamOverride(Name, NewValue);
					}
				}
			})
		];
		Row.OverrideResetToDefault(FResetToDefaultOverride::Create(
			FIsResetToDefaultVisible::CreateLambda([Asset, Name, bInstance](TSharedPtr<IPropertyHandle>)
			{
				return Asset.IsValid() && (bInstance ? Asset->HasInstanceParam(Name) || Asset->HasParamOverride(Name) : Asset->HasParamOverride(Name));
			}),
			FResetToDefaultHandler::CreateLambda([Asset, Name, bInstance](TSharedPtr<IPropertyHandle>)
			{
				if (UMiyuraRigAsset* A = Asset.Get())
				{
					const FScopedTransaction Tx(LOCTEXT("ResetParam", "Reset Miyura Parameter"));
					if (bInstance)
					{
						A->ClearInstanceParam(Name);
					}
					A->ClearParamOverride(Name);
				}
			})));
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

	DetailBuilder.HideProperty(GET_MEMBER_NAME_CHECKED(UMiyuraRigAsset, ParamOverrides));
	DetailBuilder.HideProperty(GET_MEMBER_NAME_CHECKED(UMiyuraRigAsset, InstanceParams));
	IDetailCategoryBuilder& Category = DetailBuilder.EditCategory(
		"Parameters", LOCTEXT("ParametersCategory", "Parameters"), ECategoryPriority::Important);

	// 预设被 rig 拒收（旧资产 / 手改坏）：给出原因与“用插件默认重置”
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
			return Asset.IsValid() ? FText::Format(LOCTEXT("PresetRejected", "Presets rejected by rig: {0}"), FText::FromString(Asset->PresetsStatus))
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

	const std::vector<MiyuraHost::ParamMeta>& M = Meta();
	for (const uint32 Tier : {static_cast<uint32>(MIYURA_RIG_PARAM_TIER_BASIC), static_cast<uint32>(MIYURA_RIG_PARAM_TIER_ADVANCED)})
	{
		const bool bAdvanced = Tier == MIYURA_RIG_PARAM_TIER_ADVANCED;
		const std::vector<MiyuraHost::ParamGroup> Groups = MiyuraHost::BuildParamLayout(M, Tier);
		for (const MiyuraHost::ParamGroup& G : Groups)
		{
			FString Title = UTF8_TO_TCHAR(G.name.c_str());
			if (bAdvanced)
			{
				Title += TEXT(" (advanced)");
			}
			// basic 分组默认展开；advanced 分组（标题带 (advanced)）默认收起（5.8 的 AddGroup 没有 bForAdvanced 形参）
			IDetailGroup& Group = Category.AddGroup(
				FName(*FString::Printf(TEXT("%s_%u"), bAdvanced ? TEXT("Adv") : TEXT("Basic"), G.uiGroup)),
				FText::FromString(Title), !bAdvanced);
			for (const uint32 Idx : G.items)
			{
				AddParamRow(Group, M[Idx], Asset);
			}
		}
	}
}

#undef LOCTEXT_NAMESPACE
