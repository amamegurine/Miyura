// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include "CoreMinimal.h"
#include "IDetailCustomization.h"

class IPropertyUtilities;

/**
 * Details customization of UMiyuraRigAsset: the feel sliders, one group per chain preset with the ones the model uses first, and
 * the reason why presets were rejected (for example a schema v1 document) with a one-click reset to the shipped texts.
 */
class FMiyuraRigAssetDetails : public IDetailCustomization
{
public:
	static TSharedRef<IDetailCustomization> MakeInstance();
	virtual void CustomizeDetails(IDetailLayoutBuilder& DetailBuilder) override;

private:
	void AddFeel(IDetailLayoutBuilder& DetailBuilder, class UMiyuraRigAsset* Asset);
	void Refresh();

	TWeakPtr<IPropertyUtilities> Utilities;
};
