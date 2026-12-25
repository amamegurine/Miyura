// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include "CoreMinimal.h"
#include "MiyuraRigGlue.h"

/** Immutable copy of everything the animation threads need from a UMiyuraRigAsset (never touches UObject properties). */
struct FMiyuraAssetSnapshot
{
	uint32 Revision = 0;           // changes whenever any setting changes; the node rebuilds its session
	MiyuraHost::BuildInput Input;  // skeleton / skin pointers are empty; the node fills them before building
	bool bMeshFit = true;          // hand the skin cache to the rig
	MiyuraHost::SkinData Skin;     // editor-time skin cache (mesh fit)
	std::vector<std::string> SkinBones;
	std::vector<std::string> AnimatedBones;
};

using FMiyuraSnapshotPtr = TSharedPtr<const FMiyuraAssetSnapshot, ESPMode::ThreadSafe>;
