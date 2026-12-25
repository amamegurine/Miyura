// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "AnimGraphNode_MiyuraRig.h"

#include "Components/SkeletalMeshComponent.h"
#include "SceneManagement.h"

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

void UAnimGraphNode_MiyuraRig::Draw(FPrimitiveDrawInterface* PDI, USkeletalMeshComponent* PreviewSkelMeshComp) const
{
	if (!PDI || !PreviewSkelMeshComp)
	{
		return;
	}
	const FAnimNode_MiyuraRig* Active = GetActiveInstanceNode<FAnimNode_MiyuraRig>(PreviewSkelMeshComp->GetAnimInstance());
	FMiyuraNodeDebug D;
	if (!Active || !Active->bDebugDraw || !Active->GetDebugGeometry(D))
	{
		return;
	}
	const FTransform ToWorld = PreviewSkelMeshComp->GetComponentTransform();
	const FLinearColor ChainColor(0.2f, 0.85f, 0.35f), X2Color(1.0f, 0.9f, 0.1f);
	for (int32 i = 0; i + 1 < D.ChainLines.Num(); i += 2)
	{
		PDI->DrawLine(ToWorld.TransformPosition(D.ChainLines[i]), ToWorld.TransformPosition(D.ChainLines[i + 1]), ChainColor, SDPG_Foreground);
	}
	for (int32 i = 0; i + 1 < D.X2Lines.Num(); i += 2)
	{
		PDI->DrawLine(ToWorld.TransformPosition(D.X2Lines[i]), ToWorld.TransformPosition(D.X2Lines[i + 1]), X2Color, SDPG_Foreground, 0.3f);
	}
	// colliders are stored at the reference pose: move them with their bone's current component transform
	const TArray<FTransform>& Comp = PreviewSkelMeshComp->GetComponentSpaceTransforms();
	auto ZoneColor = [](uint32 Zones)
	{
		if (Zones & 1u) return FLinearColor(0.25f, 0.45f, 1.0f);   // head
		if (Zones & 2u) return FLinearColor(0.2f, 0.85f, 0.35f);   // torso / legs
		if (Zones & 4u) return FLinearColor(1.0f, 0.9f, 0.1f);     // upper arms
		if (Zones & 8u) return FLinearColor(1.0f, 0.5f, 0.05f);    // forearms / hands
		return FLinearColor(0.6f, 0.6f, 0.6f);
	};
	for (const FMiyuraNodeDebug::FCollider& C : D.Colliders)
	{
		FMatrix Move = FMatrix::Identity;
		if (C.Bone >= 0 && C.Bone < Comp.Num() && C.Bone < D.RestOfBone.Num())
		{
			Move = D.RestOfBone[C.Bone].Inverse() * Comp[C.Bone].ToMatrixWithScale();
		}
		const FVector A = ToWorld.TransformPosition(Move.TransformPosition(C.A));
		const FVector B = ToWorld.TransformPosition(Move.TransformPosition(C.B));
		const FLinearColor Col = ZoneColor(C.Zones);
		DrawWireSphereAutoSides(PDI, A, Col, C.Radius, SDPG_World);
		if (!A.Equals(B, 0.01))
		{
			DrawWireSphereAutoSides(PDI, B, Col, C.Radius, SDPG_World);
			PDI->DrawLine(A, B, Col, SDPG_World);
		}
	}
}

#undef LOCTEXT_NAMESPACE
