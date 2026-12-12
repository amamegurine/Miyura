// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "AnimGraphNode_MiyuraRig.h"

#define LOCTEXT_NAMESPACE "MiyuraEditor"

FText UAnimGraphNode_MiyuraRig::GetControllerDescription() const
{
	return LOCTEXT("MiyuraRigDescription", "Miyura Chain Physics");
}

FText UAnimGraphNode_MiyuraRig::GetNodeTitle(ENodeTitleType::Type TitleType) const
{
	return GetControllerDescription();
}

FText UAnimGraphNode_MiyuraRig::GetTooltipText() const
{
	return LOCTEXT("MiyuraRigTooltip", "Deterministic hair / cloth chain physics driven by a Miyura Rig Asset (hosted over miyura_rig).");
}

FString UAnimGraphNode_MiyuraRig::GetNodeCategory() const
{
	return TEXT("Miyura");
}

#undef LOCTEXT_NAMESPACE
