// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include "CoreMinimal.h"
#include "Kismet/BlueprintFunctionLibrary.h"
#include "MiyuraRigLibrary.generated.h"

class UAnimInstance;
struct FAnimNode_MiyuraRig;

/** Game-thread access to the Miyura nodes of an animation instance (an evaluation that is running on a worker is waited for). */
UCLASS()
class MIYURARUNTIME_API UMiyuraRigLibrary : public UBlueprintFunctionLibrary
{
	GENERATED_BODY()
public:
	/** Session state of the first Miyura node (core snapshot format); false when the instance has no running session */
	UFUNCTION(BlueprintCallable, Category = "Miyura")
	static bool SaveRigState(UAnimInstance* AnimInstance, TArray<uint8>& OutState);

	/** Restore a state saved from the same asset and skeleton; false (state unchanged) for a state of another session */
	UFUNCTION(BlueprintCallable, Category = "Miyura")
	static bool RestoreRigState(UAnimInstance* AnimInstance, const TArray<uint8>& State);

	/** One-line counters of the first Miyura node (session, rebuilds, hot updates, warm-ups, last statistics, last failure) */
	UFUNCTION(BlueprintCallable, Category = "Miyura")
	static FString GetRigDiagnostics(UAnimInstance* AnimInstance);

	/** The first Miyura node of an animation instance, or null */
	static FAnimNode_MiyuraRig* FindNode(UAnimInstance* AnimInstance);
};
