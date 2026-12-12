// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "AnimNode_MiyuraRig.h"

#include "Animation/AnimInstanceProxy.h"
#include "AnimationRuntime.h"
#include "BonePose.h"
#include "ReferenceSkeleton.h"

#include <atomic>
#include <vector>
#include <cmath>

DEFINE_LOG_CATEGORY_STATIC(LogMiyuraNode, Log, All);

/** 写回表中的一项：槽位骨或随动骨（对应 MiyuraHost::SlotOp，已换成压缩骨骼索引） */
struct FMiyuraOp
{
	FCompactPoseBoneIndex Compact;
	FCompactPoseBoneIndex ParentCompact;
	int32 Slot = -1;
	int32 ParentOp = -1;
};

/** 采样表中的一项：参与每帧输入采样的骨骼 */
struct FMiyuraSample
{
	FCompactPoseBoneIndex Compact;
	int32 RigBone = 0;
};

struct FMiyuraNodeState
{
	MiyuraHost::SkeletonData Skeleton;
	MiyuraHost::RigRuntime Rt;
	TArray<FMiyuraOp> Ops;
	TArray<FTransform> OpComponent;  // 预分配的暂存：各写回项的新组件空间变换
	TArray<FMiyuraSample> Samples;
	TArray<int32> CompactOfRigBone;  // 每根 rig 骨骼的压缩索引；不在当前 LOD 的为 INDEX_NONE
	FMiyuraSnapshotPtr Snapshot;
	TWeakObjectPtr<UMiyuraRigAsset> AssetUsed;
	uint32 SeenSerial = 0;
	double AccumDt = 0.0;
	int64 FrameCounter = 0;
	bool bPendingReset = true;
	bool bHaveSkeleton = false;
	MiyuraHost::BuildReport Report;
	int32 RebuildCount = 0;
	int32 HotUpdateCount = 0;
	int32 RejectedUpdateCount = 0;

	// ---- 组件缩放。UpdateInternal 与 Evaluate 对同一实例由动画系统串行调度，
	// 仅 bScaleMismatch 用原子标志（Evaluate 置位，下一次 UpdateInternal 取走）。
	double CompWorld[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};  // 最近一次读到的组件矩阵（FMatrix 布局）
	double AttemptNorms[3] = {0, 0, 0};  // 上次（含失败的）建会话时组件矩阵三列模长
	bool bAttempted = false;             // 是否已用组件矩阵尝试过建会话
	bool bNeedRebuild = false;           // 资产 / 骨骼变化后等待在 UpdateInternal 里（拿到组件矩阵后）建会话
	bool bNonUniformWarned = false;      // 非均匀缩放警告已打印；缩放变化重建后清除
	std::atomic<bool> bScaleMismatch{false};  // 上一帧 Step 返回 CODE_SCALE_MISMATCH
	MiyuraHost::SkeletonData BuildSkeleton;   // 建模用骨架（叠加快照里的骨骼标志）
	MiyuraHost::SkinData Skin;                // 快照里的蒙皮副本（rig 建模期引用）
	std::vector<MiyuraRigGrabTarget> GrabScratch;
	std::vector<MiyuraRigDynamicCollider> DynScratch;
	bool bDynActive = false;
	bool bGrabWarned = false;
};

namespace
{
	/** 用快照（重新）建会话与写回表；失败时保持无效状态并写日志 */
	void ColumnNorms(const double M[16], double Out[3])
	{
		for (int c = 0; c < 3; ++c)
		{
			Out[c] = std::sqrt(M[4 * c] * M[4 * c] + M[4 * c + 1] * M[4 * c + 1] + M[4 * c + 2] * M[4 * c + 2]);
		}
	}

	/** 用快照和 S.CompWorld（组件世界矩阵，建模期声明）建会话 */
	void RebuildSession(FMiyuraNodeState& S, const FMiyuraSnapshotPtr& Snap)
	{
		S.Rt.Reset();
		S.Ops.Reset();
		S.OpComponent.Reset();
		S.Snapshot = Snap;
		if (!Snap.IsValid() || !S.bHaveSkeleton)
		{
			return;
		}
		MiyuraHost::BuildInput In = Snap->Input;
		S.BuildSkeleton = S.Skeleton;
		S.Skin = Snap->Skin;
		const bool bSkin = UMiyuraRigAsset::ApplySourceFlags(S.BuildSkeleton, Snap->SkinBones, S.Skin, Snap->AnimatedBones);
		In.skeleton = &S.BuildSkeleton;
		In.skin = bSkin ? &S.Skin : nullptr;
		S.bDynActive = false;
		S.bGrabWarned = false;
		In.hasArmatureWorld = true;
		FMemory::Memcpy(In.armatureWorld, S.CompWorld, sizeof(double) * 16);
		ColumnNorms(S.CompWorld, S.AttemptNorms);
		S.bAttempted = true;
		S.bNeedRebuild = false;
		S.bNonUniformWarned = false;
		S.bScaleMismatch.store(false, std::memory_order_relaxed);
		MiyuraHost::BuildReport Rep;
		const MiyuraHost::RigFailure F = S.Rt.Build(In, &Rep);
		S.Report = Rep;
		++S.RebuildCount;
		if (!F.Ok())
		{
			if (F.code == MIYURA_RIG_CODE_NON_UNIFORM_SCALE)
			{
				S.bNonUniformWarned = true;
				UE_LOG(LogMiyuraNode, Warning,
				       TEXT("Miyura: component has non-uniform scale or shear, physics disabled until it becomes uniform: %s"),
				       UTF8_TO_TCHAR(F.Describe().c_str()));
				return;
			}
			UE_LOG(LogMiyuraNode, Warning, TEXT("Miyura: session build failed: %s"), UTF8_TO_TCHAR(F.Describe().c_str()));
			return;
		}
		const MiyuraHost::SlotPlan Plan = MiyuraHost::BuildSlotPlan(S.Rt.OutputBones(), S.Skeleton.parents);
		if (!Plan.ok)
		{
			UE_LOG(LogMiyuraNode, Warning, TEXT("Miyura: skeleton bone order is not parent-first, node disabled"));
			S.Rt.Reset();
			return;
		}
		TArray<int32> Remap;
		Remap.Init(INDEX_NONE, static_cast<int32>(Plan.ops.size()));
		S.Ops.Reserve(static_cast<int32>(Plan.ops.size()));
		for (size_t k = 0; k < Plan.ops.size(); ++k)
		{
			const MiyuraHost::SlotOp& P = Plan.ops[k];
			const int32 C = S.CompactOfRigBone[static_cast<int32>(P.bone)];
			if (C == INDEX_NONE)
			{
				continue;  // 当前 LOD 里不存在的骨骼（其后代同样不存在）
			}
			FMiyuraOp Op;
			Op.Compact = FCompactPoseBoneIndex(C);
			Op.Slot = P.slot;
			Op.ParentCompact = FCompactPoseBoneIndex(P.parentBone >= 0 ? S.CompactOfRigBone[P.parentBone] : INDEX_NONE);
			Op.ParentOp = P.parentOp >= 0 ? Remap[P.parentOp] : INDEX_NONE;
			Remap[static_cast<int32>(k)] = S.Ops.Num();
			S.Ops.Add(Op);
		}
		S.OpComponent.SetNum(S.Ops.Num());
	}
}

FAnimNode_MiyuraRig::FAnimNode_MiyuraRig()
{
}

FAnimNode_MiyuraRig::~FAnimNode_MiyuraRig()
{
}

void FAnimNode_MiyuraRig::Initialize_AnyThread(const FAnimationInitializeContext& Context)
{
	FAnimNode_SkeletalControlBase::Initialize_AnyThread(Context);
	State = MakeShared<FMiyuraNodeState>();
}

FMiyuraNodeDiag FAnimNode_MiyuraRig::GetDiag() const
{
	FMiyuraNodeDiag D;
	if (State.IsValid())
	{
		D.bSessionValid = State->Rt.Valid();
		D.BuiltChains = static_cast<int32>(State->Report.builtChains);
		D.OutputBones = static_cast<int32>(State->Report.outputBones);
		D.RebuildCount = State->RebuildCount;
		D.HotUpdateCount = State->HotUpdateCount;
		D.RejectedUpdateCount = State->RejectedUpdateCount;
	}
	return D;
}

void FAnimNode_MiyuraRig::ResetDynamics(ETeleportType InTeleportType)
{
	if (State.IsValid())
	{
		State->bPendingReset = true;
	}
}

void FAnimNode_MiyuraRig::InitializeBoneReferences(const FBoneContainer& RequiredBones)
{
	if (!State.IsValid())
	{
		State = MakeShared<FMiyuraNodeState>();
	}
	FMiyuraNodeState& S = *State;
	S.Rt.Reset();
	S.Ops.Reset();
	S.Samples.Reset();
	S.Skeleton = MiyuraHost::SkeletonData();
	S.bHaveSkeleton = false;

	// 一次性（非帧循环）：取参考骨架的组件空间静止姿态（与编辑期工具共用同一搬运函数）
	const FReferenceSkeleton& Ref = RequiredBones.GetReferenceSkeleton();
	const int32 N = Ref.GetNum();
	if (N <= 0)
	{
		return;
	}
	MiyuraMakeSkeletonData(Ref, S.Skeleton);
	S.CompactOfRigBone.SetNum(N);
	for (int32 i = 0; i < N; ++i)
	{
		const FCompactPoseBoneIndex C = RequiredBones.MakeCompactPoseIndex(FMeshPoseBoneIndex(i));
		S.CompactOfRigBone[i] = C.GetInt();
		if (C.GetInt() != INDEX_NONE)
		{
			FMiyuraSample Smp;
			Smp.Compact = C;
			Smp.RigBone = i;
			S.Samples.Add(Smp);
		}
	}
	S.bHaveSkeleton = true;

	if (RigAsset)
	{
		// 这里拿不到组件变换：只记下快照并标记延迟重建，会话在下一次 UpdateInternal 里用组件矩阵建
		S.AssetUsed = RigAsset;
		S.SeenSerial = RigAsset->GetSnapshotSerial();
		S.Snapshot = RigAsset->GetSnapshot();
		S.bNeedRebuild = true;
	}
	S.bPendingReset = true;
}

void FAnimNode_MiyuraRig::UpdateInternal(const FAnimationUpdateContext& Context)
{
	FAnimNode_SkeletalControlBase::UpdateInternal(Context);
	if (!State.IsValid())
	{
		return;
	}
	FMiyuraNodeState& S = *State;
	S.AccumDt += static_cast<double>(Context.GetDeltaTime());
	if (!RigAsset || !S.bHaveSkeleton)
	{
		return;
	}
	// 组件缩放：读组件世界矩阵（与每帧 arm world 同格式）。首次、缩放相对变化 > 1e-3、或上一帧 Step 报 506 时，
	// 用新的组件矩阵声明重建会话（游戏 / 动画线程里重建，与资产变化重建同一机制）。
	{
		const FMatrix W = Context.AnimInstanceProxy->GetComponentTransform().ToMatrixWithScale();
		static_assert(sizeof(W.M) == sizeof(double) * 16, "FMatrix must be 16 doubles");
		FMemory::Memcpy(S.CompWorld, &W.M[0][0], sizeof(double) * 16);
		double Norms[3];
		ColumnNorms(S.CompWorld, Norms);
		bool bScaleRebuild = S.bNeedRebuild || !S.bAttempted || S.bScaleMismatch.exchange(false, std::memory_order_relaxed);
		for (int c = 0; c < 3 && !bScaleRebuild; ++c)
		{
			bScaleRebuild = MiyuraHost::ScaleChanged(S.AttemptNorms[c], Norms[c]);
		}
		if (bScaleRebuild)
		{
			S.SeenSerial = RigAsset->GetSnapshotSerial();
			S.AssetUsed = RigAsset;
			RebuildSession(S, RigAsset->GetSnapshot());
			S.bPendingReset = true;
			return;
		}
	}
	// 资产快照检查：序号不变时无锁无开销；变化时由本实例自己在此线程热更新或重建
	// （快照是游戏线程生成的不可变对象，这里不读任何 UObject 属性）
	const uint32 Serial = RigAsset->GetSnapshotSerial();
	if (Serial == S.SeenSerial && S.AssetUsed.Get() == RigAsset.Get())
	{
		return;
	}
	// 换了另一个资产对象时修订号没有可比性：一律重建（修订号只在同一资产内单调）
	const bool bSameAsset = S.AssetUsed.Get() == RigAsset.Get();
	S.SeenSerial = Serial;
	S.AssetUsed = RigAsset;
	FMiyuraSnapshotPtr Snap = RigAsset->GetSnapshot();
	if (!Snap.IsValid())
	{
		return;
	}
	const bool bSameTopology = bSameAsset && S.Snapshot.IsValid() && S.Rt.Valid() && S.Snapshot->TopologyRevision == Snap->TopologyRevision;
	if (bSameTopology)
	{
		MiyuraHost::RigFailure F;
		const MiyuraHost::RigRuntime::UpdateResult R = S.Rt.UpdateParams(Snap->Input.presetsJson, &F);
		if (R == MiyuraHost::RigRuntime::UpdateResult::Hot)
		{
			++S.HotUpdateCount;
			S.Snapshot = Snap;
			return;
		}
		if (R == MiyuraHost::RigRuntime::UpdateResult::Failed)
		{
			++S.RejectedUpdateCount;
			UE_LOG(LogMiyuraNode, Warning, TEXT("Miyura: parameter update rejected: %s"), UTF8_TO_TCHAR(F.Describe().c_str()));
			S.Snapshot = Snap;  // 保留旧会话，不重复报错
			return;
		}
		// NeedsRebuild：rig 不支持热更新或拓扑变化，落入重建
	}
	RebuildSession(S, Snap);
	S.bPendingReset = true;
}

bool FAnimNode_MiyuraRig::IsValidToEvaluate(const USkeleton* Skeleton, const FBoneContainer& RequiredBones)
{
	// 注意：SkeletalControlBase 只在本函数为真时调用 UpdateInternal，而会话正是在 UpdateInternal 里（拿到组件矩阵后）建的；
	// 因此骨架就绪且有资产即为真，会话尚未建成时 EvaluateSkeletalControl_AnyThread 不输出任何骨骼（保持输入姿态）。
	return RigAsset != nullptr && State.IsValid() && State->bHaveSkeleton;
}

void FAnimNode_MiyuraRig::EvaluateSkeletalControl_AnyThread(FComponentSpacePoseContext& Output, TArray<FBoneTransform>& OutBoneTransforms)
{
	check(OutBoneTransforms.Num() == 0);
	if (!State.IsValid() || !State->Rt.Valid() || State->Ops.Num() == 0)
	{
		return;
	}
	FMiyuraNodeState& S = *State;

	// 1) 整块采样：组件空间骨骼矩阵 -> 预分配的扁平 double 缓冲（FMatrix 内存布局 = rig 列主序）
	double* In = S.Rt.InMatrices();
	for (const FMiyuraSample& Smp : S.Samples)
	{
		const FMatrix M = Output.Pose.GetComponentSpaceTransform(Smp.Compact).ToMatrixWithScale();
		FMemory::Memcpy(In + static_cast<size_t>(Smp.RigBone) * 16u, &M.M[0][0], sizeof(double) * 16);
	}
	{
		const FMatrix W = Output.AnimInstanceProxy->GetComponentTransform().ToMatrixWithScale();
		FMemory::Memcpy(S.Rt.ArmWorld(), &W.M[0][0], sizeof(double) * 16);
	}

	// 2) 步进
	MiyuraHost::FrameParams P;
	P.frameIndex = S.FrameCounter++;
	P.dtSeconds = static_cast<float>(S.AccumDt);
	S.AccumDt = 0.0;
	P.timeScale = TimeScale;
	P.wind[0] = static_cast<float>(GlobalWind.X);
	P.wind[1] = static_cast<float>(GlobalWind.Y);
	P.wind[2] = static_cast<float>(GlobalWind.Z);
	P.blendWeight = FMath::Clamp(BlendWeight, 0.0f, 1.0f);
	P.reset = S.bPendingReset;
	P.turbulence = bEnableWindTurbulence;
	P.pause = bPause;
	P.skip = bSkip;
	P.moveCancelOverride = FMath::Clamp(MoveCancel, 0.0f, 1.0f);
	S.bPendingReset = false;

	// 每帧输入（一次性）：抓取目标、动态碰撞体。UE 世界坐标原样交给 rig（轴系 / 单位由 UE5 宿主预置处理）
	if (GrabTargets.Num() > 0)
	{
		S.GrabScratch.clear();
		const FReferenceSkeleton& RefSk = Output.Pose.GetPose().GetBoneContainer().GetReferenceSkeleton();
		for (const FMiyuraGrabTarget& G : GrabTargets)
		{
			const int32 Bone = RefSk.FindBoneIndex(G.Bone);  // rig 骨序 = 参考骨架序
			if (Bone == INDEX_NONE)
			{
				continue;
			}
			MiyuraRigGrabTarget T;
			FMemory::Memzero(T);
			T.bone = static_cast<uint32>(Bone);
			T.flags = static_cast<uint32>(G.Flags);
			T.position[0] = G.Position.X;
			T.position[1] = G.Position.Y;
			T.position[2] = G.Position.Z;
			T.weight = FMath::Clamp(G.Weight, 0.0f, 1.0f);
			T.max_pull_distance = G.MaxPullDistance;
			S.GrabScratch.push_back(T);
		}
		const MiyuraHost::RigFailure GF = S.Rt.SetGrabTargets(S.GrabScratch);
		if (!GF.Ok() && !S.bGrabWarned)
		{
			S.bGrabWarned = true;
			UE_LOG(LogMiyuraNode, Warning, TEXT("Miyura: grab targets rejected: %s"), UTF8_TO_TCHAR(GF.Describe().c_str()));
		}
	}
	if (DynamicColliders.Num() > 0 || S.bDynActive)
	{
		S.DynScratch.clear();
		for (const FMiyuraDynamicCollider& D : DynamicColliders)
		{
			MiyuraRigDynamicCollider C;
			FMemory::Memzero(C);
			C.type = static_cast<uint32>(FMath::Clamp(D.Type, 1, 5));
			C.radius = FMath::Max(D.Radius, 0.0f);
			C.friction = FMath::Max(D.Friction, 0.0f);
			for (int k = 0; k < 3; ++k)
			{
				C.point_a[k] = D.PointA[k];
				C.point_b[k] = C.type == 1u ? 0.0 : D.PointB[k];
			}
			S.DynScratch.push_back(C);
		}
		S.Rt.SetDynamicColliders(S.DynScratch);
		S.bDynActive = !S.DynScratch.empty();
	}
	const MiyuraHost::RigFailure F = S.Rt.Step(P);
	if (!F.Ok())
	{
		// rig 保证失败时不写输出；本帧不改动姿态
		if (F.code == MIYURA_RIG_CODE_SCALE_MISMATCH)
		{
			S.bScaleMismatch.store(true, std::memory_order_relaxed);  // 下一次 UpdateInternal 用当前组件矩阵重建
		}
		else if (F.code == MIYURA_RIG_CODE_NON_UNIFORM_SCALE && !S.bNonUniformWarned)
		{
			S.bNonUniformWarned = true;  // 只打一次，直到缩放改变触发重建
			UE_LOG(LogMiyuraNode, Warning, TEXT("Miyura: component scale is non-uniform or sheared, keeping input pose: %s"),
			       UTF8_TO_TCHAR(F.Describe().c_str()));
		}
		return;
	}

	// 3) 写回：局部旋转来自输出槽位；其余各项只随父骨重算组件空间（引擎 API 完成复合）
	const float* Q = S.Rt.OutQuats();
	OutBoneTransforms.Reserve(S.Ops.Num());
	for (int32 k = 0; k < S.Ops.Num(); ++k)
	{
		const FMiyuraOp& Op = S.Ops[k];
		FTransform Local = Output.Pose.GetLocalSpaceTransform(Op.Compact);
		if (Op.Slot >= 0)
		{
			const float* q = Q + static_cast<size_t>(Op.Slot) * 4u;  // xyzw
			Local.SetRotation(FQuat(q[0], q[1], q[2], q[3]));
			Local.NormalizeRotation();
		}
		FTransform Comp = Local;
		if (Op.ParentOp >= 0)
		{
			Comp = Local * S.OpComponent[Op.ParentOp];
		}
		else if (Op.ParentCompact.GetInt() != INDEX_NONE)
		{
			Comp = Local * Output.Pose.GetComponentSpaceTransform(Op.ParentCompact);
		}
		S.OpComponent[k] = Comp;
		OutBoneTransforms.Add(FBoneTransform(Op.Compact, Comp));
	}
}
