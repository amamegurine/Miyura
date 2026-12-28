// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include "CoreMinimal.h"
#include "BoneControllers/AnimNode_SkeletalControlBase.h"
#include "MiyuraRigAsset.h"
#include "AnimNode_MiyuraRig.generated.h"

struct FMiyuraNodeState;

/** Read-only counters for tests and tools (not used by the evaluation, holds no solver data) */
struct FMiyuraNodeDiag
{
	bool bSessionValid = false;
	int32 BuiltChains = 0;
	int32 BuiltSheets = 0;
	int32 OutputBones = 0;
	/** Output bones driven by cloth sheets (the cloth bone mapping) */
	int32 ClothBones = 0;
	int32 RebuildCount = 0;
	/** Presets changes taken without a rebuild */
	int32 HotUpdateCount = 0;
	int32 WarmupCount = 0;
	/** Statistics of the last update that stepped (or reset), filled only while bCollectStats is on */
	bool bHasStats = false;
	uint64 TotalSteps = 0;
	uint32 SaturationMask = 0;
	uint32 ConflictCount = 0;
	uint32 ActiveColliders = 0;
	float MaxResidual = 0.0f;
	uint32 X2ActiveLinks = 0;
	uint32 X2PulledPairs = 0;
	uint32 X5Jumps = 0;
	uint32 X9HitPairs = 0;
	uint32 X12Hits = 0;
	/** Last failure (build, update or step), empty when none */
	FString LastFailure;
};

/** Debug geometry of the last step for the editor viewport (component space, centimetres) */
struct FMiyuraNodeDebug
{
	TArray<FVector> ChainLines;     // pairs: consecutive nodes of every core chain
	TArray<FVector> X2Lines;        // pairs: the node pairs every X2 link holds
	struct FCollider { FVector A, B; float Radius = 0.0f; int32 Bone = -1; uint32 Zones = 0; };
	TArray<FCollider> Colliders;    // effective colliders at the reference pose; Bone is the host bone they ride on
	TArray<FMatrix> RestOfBone;     // component reference pose per host bone (for moving the colliders)
};

/**
 * Miyura chain / cloth physics node (thin host over miyura_rig):
 *  - when the bones are cached it builds one rig session from the asset snapshot;
 *  - every frame it samples the component-space bone matrices into a pre-allocated block, steps the session and writes the
 *    local rotations of the output bones back, and the local translations of cloth sheet bones;
 *  - axis, unit and handedness conversion happen inside the library through the Unreal host convention;
 *  - no solver logic lives here.
 * Each animation instance owns one session; the animation system evaluates a given instance serially.
 */
USTRUCT(BlueprintInternalUseOnly)
struct MIYURARUNTIME_API FAnimNode_MiyuraRig : public FAnimNode_SkeletalControlBase
{
	GENERATED_BODY()

	/** Rig asset: rules, presets, manual edits and session configuration */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura")
	TObjectPtr<UMiyuraRigAsset> RigAsset = nullptr;

	/** 0 = animation only, 1 = physics only (blended on the local rotations, and on the translations of cloth sheet bones) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura", meta = (PinShownByDefault, ClampMin = "0.0", ClampMax = "1.0"))
	float BlendWeight = 1.0f;

	/** Wind velocity in Unreal world axes, metres per second */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura", meta = (PinHiddenByDefault))
	FVector GlobalWind = FVector::ZeroVector;

	/** Gust amplitude, metres per second (0 = steady wind only) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura", AdvancedDisplay, meta = (PinHiddenByDefault, ClampMin = "0.0"))
	float GustAmplitude = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura", AdvancedDisplay, meta = (PinHiddenByDefault, ClampMin = "0.0"))
	float GustFrequencyHz = 0.6f;

	/** Time scale applied to the frame step; 0 freezes the simulation */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura", AdvancedDisplay, meta = (PinHiddenByDefault, ClampMin = "0.0", ClampMax = "4.0"))
	float TimeScale = 1.0f;

	/** Hold the current physics state */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura", AdvancedDisplay, meta = (PinHiddenByDefault))
	bool bPause = false;

	/** While true every frame is a reset frame (teleports, cut scenes): the state restarts from the animation pose */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura", AdvancedDisplay, meta = (PinHiddenByDefault))
	bool bResetDynamics = false;

	/** Override the asset's root linear inertia scale for this node */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura", AdvancedDisplay)
	bool bOverrideLinearInertia = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura", AdvancedDisplay, meta = (PinHiddenByDefault, EditCondition = "bOverrideLinearInertia", ClampMin = "0.0", ClampMax = "1.0"))
	float LinearInertiaOverride = 1.0f;

	/** Rising edge: warm the simulation up from the current pose before this frame's step (no output, no frame advance).
	 *  On a reset frame the request waits for the first frame after it */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura", AdvancedDisplay, meta = (PinHiddenByDefault))
	bool bWarmupNow = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura", AdvancedDisplay, meta = (PinHiddenByDefault, ClampMin = "1", ClampMax = "600"))
	int32 WarmupNowSteps = 60;

	/** Give the simulated bones the reference pose's local translation instead of the animation's. For motions that carry baked
	 *  physics (MMD), whose translation keys on those bones show as jitter. Off: the animation's translation is kept. Cloth
	 *  sheet bones take their solved translation either way (on a scaled component they are treated like the others) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura", AdvancedDisplay, meta = (PinHiddenByDefault))
	bool bUseReferenceTranslation = false;

	/** Read the frame and extension statistics after every step (diagnostics; small per-frame cost, no allocation) */
	UPROPERTY(EditAnywhere, Category = "Miyura|Debug", AdvancedDisplay)
	bool bCollectStats = false;

	/** Keep chain nodes, X2 links and colliders of the last step for the editor viewport */
	UPROPERTY(EditAnywhere, Category = "Miyura|Debug", AdvancedDisplay)
	bool bDebugDraw = false;

	FAnimNode_MiyuraRig();
	FAnimNode_MiyuraRig(const FAnimNode_MiyuraRig&) = default;
	FAnimNode_MiyuraRig& operator=(const FAnimNode_MiyuraRig&) = default;
	~FAnimNode_MiyuraRig();

	/** Counters of this instance's current session; all zero before the node is initialized */
	FMiyuraNodeDiag GetDiag() const;

	/** Session state snapshot (core format) and its restore; game thread, between evaluations */
	bool SaveState(TArray<uint8>& Out) const;
	bool RestoreState(const TArray<uint8>& In);

	/** Copy of the debug geometry of the last step (empty unless bDebugDraw) */
	bool GetDebugGeometry(FMiyuraNodeDebug& Out) const;

	// FAnimNode_Base
	virtual void Initialize_AnyThread(const FAnimationInitializeContext& Context) override;
	virtual bool NeedsDynamicReset() const override { return true; }
	virtual void ResetDynamics(ETeleportType InTeleportType) override;

	// FAnimNode_SkeletalControlBase
	virtual void EvaluateSkeletalControl_AnyThread(FComponentSpacePoseContext& Output, TArray<FBoneTransform>& OutBoneTransforms) override;
	virtual bool IsValidToEvaluate(const USkeleton* Skeleton, const FBoneContainer& RequiredBones) override;

protected:
	virtual void UpdateInternal(const FAnimationUpdateContext& Context) override;
	virtual void InitializeBoneReferences(const FBoneContainer& RequiredBones) override;

private:
	/** One per instance; empty while the node is a template (CDO -> instance copy), created in Initialize_AnyThread */
	TSharedPtr<FMiyuraNodeState> State;
};
