// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "MiyuraRigLibrary.h"

#include "AnimNode_MiyuraRig.h"
#include "Animation/AnimClassInterface.h"
#include "Animation/AnimInstance.h"
#include "Components/SkeletalMeshComponent.h"

FAnimNode_MiyuraRig* UMiyuraRigLibrary::FindNode(UAnimInstance* AnimInstance)
{
	if (!AnimInstance)
	{
		return nullptr;
	}
	// A worker may be evaluating the node right now: finish that evaluation first, as the engine does when the game thread
	// asks for an instance's proxy. The caller then has the node to itself until the component's next update.
	if (IsInGameThread())
	{
		if (USkeletalMeshComponent* Component = Cast<USkeletalMeshComponent>(AnimInstance->GetOuter()))
		{
			Component->HandleExistingParallelEvaluationTask(/*bBlockOnTask=*/true, /*bPerformPostAnimEvaluation=*/true);
		}
	}
	if (IAnimClassInterface* CI = IAnimClassInterface::GetFromClass(AnimInstance->GetClass()))
	{
		for (FStructProperty* P : CI->GetAnimNodeProperties())
		{
			if (P && P->Struct == FAnimNode_MiyuraRig::StaticStruct())
			{
				return P->ContainerPtrToValuePtr<FAnimNode_MiyuraRig>(AnimInstance);
			}
		}
	}
	return nullptr;
}

bool UMiyuraRigLibrary::SaveRigState(UAnimInstance* AnimInstance, TArray<uint8>& OutState)
{
	const FAnimNode_MiyuraRig* N = FindNode(AnimInstance);
	OutState.Reset();
	return N && N->SaveState(OutState);
}

bool UMiyuraRigLibrary::RestoreRigState(UAnimInstance* AnimInstance, const TArray<uint8>& State)
{
	FAnimNode_MiyuraRig* N = FindNode(AnimInstance);
	return N && N->RestoreState(State);
}

FString UMiyuraRigLibrary::GetRigDiagnostics(UAnimInstance* AnimInstance)
{
	const FAnimNode_MiyuraRig* N = FindNode(AnimInstance);
	if (!N)
	{
		return TEXT("no Miyura node");
	}
	const FMiyuraNodeDiag D = N->GetDiag();
	FString Out = FString::Printf(TEXT("session=%d chains=%d sheets=%d outputs=%d rebuilds=%d hot_updates=%d warmups=%d"), D.bSessionValid ? 1 : 0,
	                              D.BuiltChains, D.BuiltSheets, D.OutputBones, D.RebuildCount, D.HotUpdateCount, D.WarmupCount);
	if (D.bHasStats)
	{
		Out += FString::Printf(TEXT(" steps=%llu saturation=0x%x conflicts=%u colliders=%u max_residual=%g x2_links=%u x2_pulled=%u x5_jumps=%u x9_hits=%u x12_hits=%u"),
		                       static_cast<unsigned long long>(D.TotalSteps), D.SaturationMask, D.ConflictCount, D.ActiveColliders,
		                       static_cast<double>(D.MaxResidual), D.X2ActiveLinks, D.X2PulledPairs, D.X5Jumps, D.X9HitPairs, D.X12Hits);
	}
	if (!D.LastFailure.IsEmpty())
	{
		Out += TEXT(" failure=") + D.LastFailure;
	}
	return Out;
}
