// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include "CoreMinimal.h"
#include "IDetailCustomization.h"

/**
 * Details customization of UMiyuraRigAsset: shows why the presets were rejected (for example a schema v1 document) and offers
 * a one-click reset to the plugin's shipped schema v2 texts. The rig library has no parameter metadata API, so presets stay
 * plain JSON text and the fabric tier is the only preset knob the asset exposes.
 */
class FMiyuraRigAssetDetails : public IDetailCustomization
{
public:
	static TSharedRef<IDetailCustomization> MakeInstance();
	virtual void CustomizeDetails(IDetailLayoutBuilder& DetailBuilder) override;
};
