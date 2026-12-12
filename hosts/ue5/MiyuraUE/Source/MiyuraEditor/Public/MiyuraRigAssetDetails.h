// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include "CoreMinimal.h"
#include "IDetailCustomization.h"

/**
 * UMiyuraRigAsset 的 Details 定制：按 miyura_rig 参数元数据动态生成 basic（默认展开）与 advanced（折叠）两层分组，
 * 不手写参数清单。行的值写入资产的 ParamOverrides。
 */
class FMiyuraRigAssetDetails : public IDetailCustomization
{
public:
	static TSharedRef<IDetailCustomization> MakeInstance();
	virtual void CustomizeDetails(IDetailLayoutBuilder& DetailBuilder) override;
};
