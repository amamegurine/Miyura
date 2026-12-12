// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include "CoreMinimal.h"
#include "BoneControllers/AnimNode_SkeletalControlBase.h"
#include "MiyuraRigAsset.h"
#include "AnimNode_MiyuraRig.generated.h"

struct FMiyuraNodeState;

/** X10 抓取目标（每帧一次性；需要实例参数 x10.max_targets_per_frame > 0） */
USTRUCT(BlueprintType)
struct MIYURARUNTIME_API FMiyuraGrabTarget
{
	GENERATED_BODY()
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura") FName Bone;
	/** UE 世界坐标（厘米） */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura") FVector Position = FVector::ZeroVector;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura", meta = (ClampMin = "0.0", ClampMax = "1.0")) float Weight = 1.0f;
	/** 最大拉动距离（厘米；-1 = 继承实例参数） */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura") float MaxPullDistance = -1.0f;
	/** 1 = 抑制拉回速度 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura") int32 Flags = 0;
};

/** 动态碰撞体（UE 世界坐标，厘米） */
USTRUCT(BlueprintType)
struct MIYURARUNTIME_API FMiyuraDynamicCollider
{
	GENERATED_BODY()
	/** 1 球 / 2 胶囊 / 3 平面 / 4 椭球 / 5 AABB */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura", meta = (ClampMin = "1", ClampMax = "5")) int32 Type = 1;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura", meta = (ClampMin = "0.0")) float Radius = 5.0f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura", meta = (ClampMin = "0.0")) float Friction = 0.0f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura") FVector PointA = FVector::ZeroVector;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura") FVector PointB = FVector::ZeroVector;
};

/** 只读诊断（测试与工具用；不参与求值，不含任何求解数据） */
struct FMiyuraNodeDiag
{
	bool bSessionValid = false;
	int32 BuiltChains = 0;
	int32 OutputBones = 0;
	int32 RebuildCount = 0;
	int32 HotUpdateCount = 0;
	int32 RejectedUpdateCount = 0;
};

/**
 * Miyura 链物理动画节点（薄层）：
 *  - 初始化 / 缓存骨骼时，用骨架建 rig 上下文与会话；
 *  - 每帧整块采样组件空间骨骼矩阵 -> miyura_rig_session_step_online -> 按输出槽位写回局部旋转；
 *  - 组件 / Actor 缩放：会话在 UpdateInternal 里读组件世界矩阵后，以 hasArmatureWorld 声明缩放再建；
 *    缩放变化（相对 > 1e-3）或 Step 返回 CODE_SCALE_MISMATCH 时下一次 UpdateInternal 重建；
 *    非均匀缩放（CODE_NON_UNIFORM_SCALE）只警告一次并保持输入姿态；
 *  - 不含任何求解逻辑，坐标 / 单位 / 手性转换全部由 rig 的 UE5 宿主预置完成。
 * 每个动画实例各有一份节点状态（一个会话），同一会话由动画系统串行求值。
 */
USTRUCT(BlueprintInternalUseOnly)
struct MIYURARUNTIME_API FAnimNode_MiyuraRig : public FAnimNode_SkeletalControlBase
{
	GENERATED_BODY()

	/** 物理资产：命名规则、预设、手工覆盖、会话配置 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura")
	TObjectPtr<UMiyuraRigAsset> RigAsset = nullptr;

	/** 0 = 纯动画，1 = 纯物理（rig 在局部旋转上做混合） */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura", meta = (PinShownByDefault, ClampMin = "0.0", ClampMax = "1.0"))
	float BlendWeight = 1.0f;

	/** 宿主轴系下的全局风向量（UE 世界坐标，不乘单位） */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura", meta = (PinHiddenByDefault))
	FVector GlobalWind = FVector::ZeroVector;

	/** 按每链预设的湍流参数叠加湍流风 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura", AdvancedDisplay)
	bool bEnableWindTurbulence = false;

	/** 时间倍率；0 = 冻结 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura", AdvancedDisplay, meta = (PinHiddenByDefault, ClampMin = "0.0"))
	float TimeScale = 1.0f;

	/** 暂停：保持上一帧物理状态（PAUSE） */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura", AdvancedDisplay, meta = (PinHiddenByDefault))
	bool bPause = false;

	/** 跳过：本帧不求解、直接跟随动画（SKIP） */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura", AdvancedDisplay, meta = (PinHiddenByDefault))
	bool bSkip = false;

	/** 本帧全部链 move_cancel（0 = 不抵消） */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura", AdvancedDisplay, meta = (PinHiddenByDefault, ClampMin = "0.0", ClampMax = "1.0"))
	float MoveCancel = 0.0f;

	/** X10 抓取目标（每帧） */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura", AdvancedDisplay, meta = (PinHiddenByDefault))
	TArray<FMiyuraGrabTarget> GrabTargets;

	/** 动态碰撞体（每帧） */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura", AdvancedDisplay, meta = (PinHiddenByDefault))
	TArray<FMiyuraDynamicCollider> DynamicColliders;

	FAnimNode_MiyuraRig();
	FAnimNode_MiyuraRig(const FAnimNode_MiyuraRig&) = default;
	FAnimNode_MiyuraRig& operator=(const FAnimNode_MiyuraRig&) = default;
	~FAnimNode_MiyuraRig();

	/** 本实例当前会话的诊断计数；节点尚未初始化时全为零 */
	FMiyuraNodeDiag GetDiag() const;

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
	/** 每个实例一份；复制节点（CDO -> 实例）时为空，在 Initialize_AnyThread 中新建 */
	TSharedPtr<FMiyuraNodeState> State;
};
