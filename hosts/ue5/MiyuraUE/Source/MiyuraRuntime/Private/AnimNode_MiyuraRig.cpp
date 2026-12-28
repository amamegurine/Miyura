// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "AnimNode_MiyuraRig.h"

#include "Animation/AnimInstanceProxy.h"
#include "AnimationRuntime.h"
#include "BonePose.h"
#include "Misc/ScopeLock.h"
#include "ReferenceSkeleton.h"

DEFINE_LOG_CATEGORY_STATIC(LogMiyuraNode, Log, All);

/** One write-back entry: an output bone or a follower of one (compact indices of the current LOD) */
struct FMiyuraOp
{
	FCompactPoseBoneIndex Compact;
	FCompactPoseBoneIndex ParentCompact;
	int32 Slot = -1;
	int32 ParentOp = -1;
	int32 HostParent = -1;                 // host bone index of the parent
	double RefTranslation[3] = {0, 0, 0};  // local translation in the reference pose
	bool bSheet = false;                   // a cloth sheet's bone: takes its solved position
};

/** One sampled bone: compact index in the pose and its row in the rig input block */
struct FMiyuraSample
{
	FCompactPoseBoneIndex Compact;
	int32 RigBone = 0;
};

struct FMiyuraNodeState
{
	MiyuraHost::SkeletonData Skeleton;       // reference skeleton in component space
	MiyuraHost::SkeletonData BuildSkeleton;  // plus the source flags of the snapshot
	MiyuraHost::SkinData Skin;
	MiyuraHost::RigRuntime Rt;
	TArray<FMiyuraOp> Ops;
	TArray<FTransform> OpComponent;  // pre-allocated scratch: new component transform of every write-back entry
	TArray<FMiyuraSample> Samples;
	TArray<int32> CompactOfHostBone;  // INDEX_NONE for bones that are not in the current LOD
	TArray<FVector> RefTranslation;   // reference pose local translation per host bone
	std::vector<MiyuraHost::MissingSample> Missing;  // rig inputs whose bone the current LOD does not have
	FMiyuraSnapshotPtr Snapshot;
	TWeakObjectPtr<UMiyuraRigAsset> AssetUsed;
	uint32 SeenSerial = 0;
	double AccumDt = 0.0;
	double SimTime = 0.0;
	int64 FrameCounter = 0;
	bool bPendingReset = true;
	bool bHaveSkeleton = false;
	uint32 LastStepFailure = 0;
	MiyuraHost::BuildReport Report;
	int32 ClothBoneCount = 0;
	int32 RebuildCount = 0;
	int32 HotUpdateCount = 0;
	int32 WarmupCount = 0;
	MiyuraHost::WarmupRequest WarmupRequest;
	FString LastFailure;
	// statistics of the last step (bCollectStats)
	bool bHasStats = false;
	MiyuraHost::FrameStatsRecord Stats{};
	MiyuraHost::ExtensionStatsRecord ExtStats[4]{};  // X2, X5, X9, X12
	// debug geometry (bDebugDraw): buffers sized at build time, filled after each step under the lock
	mutable FCriticalSection DebugLock;
	std::vector<float> NodeXyz;
	std::vector<uint32_t> NodeOffset;  // first node of every discovered chain in NodeXyz / 3
	std::vector<uint32_t> NodeCap;
	std::vector<uint32_t> NodeCount;   // nodes written by the last step (0: not a core chain)
	std::vector<MiyuraRigX2EffectiveLink> X2Links;
	std::vector<MiyuraRigDiagCollider> Colliders;
};

namespace
{
	/** The tables that depend on the bones of the current LOD: what is written back, what is sampled, what is derived */
	void BindRequiredBones(FMiyuraNodeState& S)
	{
		S.Ops.Reset();
		S.OpComponent.Reset();
		S.Samples.Reset();
		S.Missing.clear();
		if (!S.Rt.Valid())
		{
			return;
		}
		const MiyuraHost::SlotPlan Plan = MiyuraHost::BuildSlotPlan(S.Rt.OutputHostBones(), S.Skeleton.parents);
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
			const int32 C = S.CompactOfHostBone[P.bone];
			if (C == INDEX_NONE)
			{
				continue;  // not in the current LOD (neither are its descendants)
			}
			FMiyuraOp Op;
			Op.Compact = FCompactPoseBoneIndex(C);
			Op.Slot = P.slot;
			Op.ParentCompact = FCompactPoseBoneIndex(P.parentBone >= 0 ? S.CompactOfHostBone[P.parentBone] : INDEX_NONE);
			Op.ParentOp = P.parentOp >= 0 ? Remap[P.parentOp] : INDEX_NONE;
			Op.HostParent = P.parentBone;
			Op.bSheet = S.Rt.IsSheetRow(P.slot);
			const FVector& T = S.RefTranslation[P.bone];
			Op.RefTranslation[0] = T.X;
			Op.RefTranslation[1] = T.Y;
			Op.RefTranslation[2] = T.Z;
			Remap[static_cast<int32>(k)] = S.Ops.Num();
			S.Ops.Add(Op);
		}
		S.OpComponent.SetNum(S.Ops.Num());
		const std::vector<int32_t>& Map = S.Rt.SampleMap();
		for (size_t i = 0; i < Map.size(); ++i)
		{
			const int32 C = S.CompactOfHostBone[Map[i]];
			if (C != INDEX_NONE)
			{
				FMiyuraSample Smp;
				Smp.Compact = FCompactPoseBoneIndex(C);
				Smp.RigBone = static_cast<int32>(i);
				S.Samples.Add(Smp);
			}
		}
		std::vector<uint8_t> Present(static_cast<size_t>(S.CompactOfHostBone.Num()), 0u);
		for (int32 i = 0; i < S.CompactOfHostBone.Num(); ++i)
		{
			Present[static_cast<size_t>(i)] = S.CompactOfHostBone[i] != INDEX_NONE ? 1u : 0u;
		}
		S.Missing = MiyuraHost::PlanMissingSamples(Map, S.Skeleton, Present);
	}

	/** (Re)build the session and the write-back tables from the snapshot */
	void RebuildSession(FMiyuraNodeState& S, const FMiyuraSnapshotPtr& Snap)
	{
		S.Rt.Reset();
		S.Ops.Reset();
		S.OpComponent.Reset();
		S.Samples.Reset();
		S.Snapshot = Snap;
		S.ClothBoneCount = 0;
		S.LastStepFailure = 0;
		if (!Snap.IsValid() || !S.bHaveSkeleton)
		{
			return;
		}
		MiyuraHost::BuildInput In = Snap->Input;
		S.BuildSkeleton = S.Skeleton;
		S.Skin = Snap->Skin;
		const bool bSkin = UMiyuraRigAsset::ApplySourceFlags(S.BuildSkeleton, Snap->SkinBones, S.Skin, Snap->AnimatedBones);
		In.skeleton = &S.BuildSkeleton;
		In.skin = (bSkin && Snap->bMeshFit) ? &S.Skin : nullptr;
		MiyuraHost::BuildReport Rep;
		const MiyuraHost::Failure F = S.Rt.Build(In, &Rep);
		S.Report = Rep;
		++S.RebuildCount;
		if (!F.Ok())
		{
			S.LastFailure = UTF8_TO_TCHAR(F.Describe().c_str());
			UE_LOG(LogMiyuraNode, Warning, TEXT("Miyura: session build failed: %s"), *S.LastFailure);
			return;
		}
		S.LastFailure.Reset();
		{
			FScopeLock Lock(&S.DebugLock);
			const size_t Chains = Rep.chainList.size();
			S.NodeOffset.assign(Chains, 0u);
			S.NodeCap.assign(Chains, 0u);
			S.NodeCount.assign(Chains, 0u);
			uint32_t Total = 0;
			for (size_t c = 0; c < Chains; ++c)
			{
				S.NodeOffset[c] = Total;
				S.NodeCap[c] = Rep.chainList[c].nodeCount;
				Total += Rep.chainList[c].nodeCount;
			}
			S.NodeXyz.assign(static_cast<size_t>(Total) * 3u, 0.0f);
			S.X2Links = S.Rt.X2EffectiveLinks();
			S.Colliders = S.Rt.DiagColliders();
		}
		BindRequiredBones(S);
		if (!S.Rt.Valid())
		{
			return;
		}
		S.ClothBoneCount = static_cast<int32>(S.Rt.ClothBones().size());
	}

	/** Take what changed in the asset since the session last looked; true when the session was rebuilt */
	bool SyncAsset(FMiyuraNodeState& S, UMiyuraRigAsset* RigAsset)
	{
		// The snapshot is an immutable object made on the game thread; an unchanged serial costs nothing here
		const uint32 Serial = RigAsset->GetSnapshotSerial();
		if (Serial == S.SeenSerial && S.AssetUsed.Get() == RigAsset)
		{
			return false;
		}
		S.SeenSerial = Serial;
		const FMiyuraSnapshotPtr New = RigAsset->GetSnapshot();
		// A presets-only change keeps the session: the rig rebuilds the model and the session takes the new parameters
		// (state kept, no reset). Anything else, or a refused update, rebuilds the session.
		if (S.AssetUsed.Get() == RigAsset && S.Rt.Valid() && S.Snapshot.IsValid() && New.IsValid() &&
		    S.Snapshot->bMeshFit == New->bMeshFit && S.Snapshot->SkinBones == New->SkinBones && S.Snapshot->AnimatedBones == New->AnimatedBones &&
		    S.Snapshot->Skin.positions == New->Skin.positions && S.Snapshot->Skin.weights == New->Skin.weights &&
		    MiyuraHost::SameBuildExceptPresets(S.Snapshot->Input, New->Input))
		{
			if (S.Snapshot->Input.presetsJson == New->Input.presetsJson)
			{
				S.Snapshot = New;
				return false;
			}
			const MiyuraHost::Failure F = S.Rt.UpdatePresets(New->Input.presetsJson);
			if (F.Ok())
			{
				S.Snapshot = New;
				++S.HotUpdateCount;
				return false;
			}
			UE_LOG(LogMiyuraNode, Log, TEXT("Miyura: presets need a new session: %s"), UTF8_TO_TCHAR(F.Describe().c_str()));
		}
		S.AssetUsed = RigAsset;
		RebuildSession(S, New);
		S.bPendingReset = true;
		return true;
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
		D.BuiltChains = static_cast<int32>(State->Report.chains);
		D.BuiltSheets = static_cast<int32>(State->Report.sheets);
		D.OutputBones = static_cast<int32>(State->Report.outputBones);
		D.ClothBones = State->ClothBoneCount;
		D.RebuildCount = State->RebuildCount;
		D.HotUpdateCount = State->HotUpdateCount;
		D.WarmupCount = State->WarmupCount;
		D.LastFailure = State->LastFailure;
		D.bHasStats = State->bHasStats;
		if (State->bHasStats)
		{
			const MiyuraHost::FrameStatsRecord& St = State->Stats;
			D.TotalSteps = St.total_steps_completed;
			D.SaturationMask = St.saturation_mask;
			D.ConflictCount = St.conflict_count;
			D.ActiveColliders = St.active_colliders;
			for (float R : St.max_residual)
			{
				D.MaxResidual = FMath::Max(D.MaxResidual, R);
			}
			D.X2ActiveLinks = State->ExtStats[0].words[0];
			D.X2PulledPairs = State->ExtStats[0].words[1];
			D.X5Jumps = State->ExtStats[1].words[2];
			D.X9HitPairs = State->ExtStats[2].words[1];
			D.X12Hits = State->ExtStats[3].words[0] + State->ExtStats[3].words[1];
		}
	}
	return D;
}

bool FAnimNode_MiyuraRig::SaveState(TArray<uint8>& Out) const
{
	Out.Reset();
	if (!State.IsValid() || !State->Rt.Valid())
	{
		return false;
	}
	std::vector<uint8_t> Buf;
	if (!State->Rt.SaveState(Buf).Ok())
	{
		return false;
	}
	Out.Append(Buf.data(), static_cast<int32>(Buf.size()));
	return true;
}

bool FAnimNode_MiyuraRig::RestoreState(const TArray<uint8>& In)
{
	if (!State.IsValid() || !State->Rt.Valid())
	{
		return false;
	}
	const std::vector<uint8_t> Buf(In.GetData(), In.GetData() + In.Num());
	const MiyuraHost::Failure F = State->Rt.LoadState(Buf);
	if (!F.Ok())
	{
		State->LastFailure = UTF8_TO_TCHAR(F.Describe().c_str());
		return false;
	}
	State->bPendingReset = false;
	State->WarmupRequest.pending = false;  // it was for the state just replaced
	return true;
}

// TODO: the viewport calls this on the node itself, not through UMiyuraRigLibrary::FindNode, so nothing waits for an evaluation
// that rebuilds the session meanwhile; the lock covers the debug buffers only, not the session and the skeleton read here.
bool FAnimNode_MiyuraRig::GetDebugGeometry(FMiyuraNodeDebug& Out) const
{
	Out = FMiyuraNodeDebug();
	if (!State.IsValid() || !State->Rt.Valid())
	{
		return false;
	}
	const FMiyuraNodeState& S = *State;
	FScopeLock Lock(&S.DebugLock);
	auto Node = [&](size_t Chain, uint32_t K)
	{
		const float* P = &S.NodeXyz[(static_cast<size_t>(S.NodeOffset[Chain]) + K) * 3u];
		return FVector(P[0], P[1], P[2]);
	};
	for (size_t c = 0; c < S.NodeCount.size(); ++c)
	{
		for (uint32_t k = 1; k < S.NodeCount[c]; ++k)
		{
			Out.ChainLines.Add(Node(c, k - 1));
			Out.ChainLines.Add(Node(c, k));
		}
	}
	for (const MiyuraRigX2EffectiveLink& L : S.X2Links)
	{
		const size_t A = L.link.chain_a, B = L.link.chain_b;
		if (A >= S.NodeCount.size() || B >= S.NodeCount.size())
		{
			continue;
		}
		for (uint32_t k = 0; k < L.link.pair_count; ++k)
		{
			const uint32_t Depth = L.link.first_depth + k;
			if (Depth < S.NodeCount[A] && Depth < S.NodeCount[B])
			{
				Out.X2Lines.Add(Node(A, Depth));
				Out.X2Lines.Add(Node(B, Depth));
			}
		}
	}
	const std::vector<int32_t>& Map = S.Rt.SampleMap();
	for (const MiyuraRigDiagCollider& C : S.Colliders)
	{
		FMiyuraNodeDebug::FCollider X;
		X.A = FVector(C.point_a[0], C.point_a[1], C.point_a[2]);
		X.B = FVector(C.point_b[0], C.point_b[1], C.point_b[2]);
		X.Radius = C.effective_radius;
		X.Bone = (C.bone_a >= 0 && static_cast<size_t>(C.bone_a) < Map.size()) ? Map[static_cast<size_t>(C.bone_a)] : -1;
		X.Zones = C.zone_layer_mask;
		Out.Colliders.Add(X);
	}
	const size_t N = S.Skeleton.Count();
	Out.RestOfBone.SetNum(static_cast<int32>(N));
	for (size_t i = 0; i < N; ++i)
	{
		FMemory::Memcpy(&Out.RestOfBone[static_cast<int32>(i)].M[0][0], &S.Skeleton.restMatrices[i * 16u], sizeof(double) * 16);
	}
	return true;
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

	// One-off (not per frame): the reference skeleton's component-space rest pose, shared with the editor tools
	const FReferenceSkeleton& Ref = RequiredBones.GetReferenceSkeleton();
	const int32 N = Ref.GetNum();
	MiyuraHost::SkeletonData Now;
	if (N > 0)
	{
		MiyuraMakeSkeletonData(Ref, Now);
	}
	// Also called on every LOD switch: the physics carries on when only the required bones changed
	const bool bKeep = N > 0 && MiyuraHost::CanKeepSession(S.Rt.Valid(), S.Skeleton, Now, S.AssetUsed.Get(), RigAsset.Get());
	if (!bKeep)
	{
		S.Rt.Reset();
	}
	S.Ops.Reset();
	S.Samples.Reset();
	S.Missing.clear();
	S.bHaveSkeleton = false;
	S.Skeleton = MoveTemp(Now);
	if (N <= 0)
	{
		return;
	}
	S.CompactOfHostBone.SetNum(N);
	S.RefTranslation.SetNum(N);
	for (int32 i = 0; i < N; ++i)
	{
		S.CompactOfHostBone[i] = RequiredBones.MakeCompactPoseIndex(FMeshPoseBoneIndex(i)).GetInt();
		S.RefTranslation[i] = Ref.GetRefBonePose()[i].GetTranslation();
	}
	S.bHaveSkeleton = true;
	if (bKeep)
	{
		if (!SyncAsset(S, RigAsset))  // a rebuild binds by itself
		{
			BindRequiredBones(S);
		}
		return;
	}
	S.bPendingReset = true;
	if (RigAsset)
	{
		S.AssetUsed = RigAsset;
		S.SeenSerial = RigAsset->GetSnapshotSerial();
		RebuildSession(S, RigAsset->GetSnapshot());
	}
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
	SyncAsset(S, RigAsset);
}

bool FAnimNode_MiyuraRig::IsValidToEvaluate(const USkeleton* Skeleton, const FBoneContainer& RequiredBones)
{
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

	// 1) Sample the component-space bone matrices into the pre-allocated block (FMatrix memory layout = the library's input layout)
	double* In = S.Rt.InMatrices();
	for (const FMiyuraSample& Smp : S.Samples)
	{
		const FMatrix M = Output.Pose.GetComponentSpaceTransform(Smp.Compact).ToMatrixWithScale();
		FMemory::Memcpy(In + static_cast<size_t>(Smp.RigBone) * 16u, &M.M[0][0], sizeof(double) * 16);
	}
	for (const MiyuraHost::MissingSample& Miss : S.Missing)
	{
		const FCompactPoseBoneIndex Ancestor(S.CompactOfHostBone[Miss.ancestor]);
		const FMatrix M = Output.Pose.GetComponentSpaceTransform(Ancestor).ToMatrixWithScale();
		MiyuraHost::Multiply(Miss.relative, &M.M[0][0], In + static_cast<size_t>(Miss.row) * 16u);
	}
	{
		const FMatrix W = Output.AnimInstanceProxy->GetComponentTransform().ToMatrixWithScale();
		FMemory::Memcpy(S.Rt.ArmWorld(), &W.M[0][0], sizeof(double) * 16);
	}

	// Immediate warm-up on the rising edge of bWarmupNow (from the pose just sampled; a reset frame puts it off to the next)
	if (S.WarmupRequest.Take(bWarmupNow, S.bPendingReset || bResetDynamics))
	{
		const MiyuraHost::Failure W = S.Rt.Warmup(static_cast<uint32_t>(FMath::Clamp(WarmupNowSteps, 1, 600)));
		if (W.Ok())
		{
			++S.WarmupCount;
		}
		else
		{
			S.LastFailure = UTF8_TO_TCHAR(W.Describe().c_str());
		}
	}

	// 2) Step
	const float Dt = static_cast<float>(S.AccumDt * static_cast<double>(FMath::Max(TimeScale, 0.0f)));
	S.AccumDt = 0.0;
	S.SimTime += static_cast<double>(Dt);
	MiyuraHost::FrameParams P;
	P.frameIndex = S.FrameCounter++;
	P.simTimeSeconds = S.SimTime;
	P.dtSeconds = Dt;
	P.reset = S.bPendingReset || bResetDynamics;
	P.pause = bPause;
	P.diagResiduals = bCollectStats;
	P.linearInertiaOverride = bOverrideLinearInertia ? FMath::Clamp(LinearInertiaOverride, 0.0f, 1.0f) : -1.0f;
	P.wind[0] = static_cast<float>(GlobalWind.X);
	P.wind[1] = static_cast<float>(GlobalWind.Y);
	P.wind[2] = static_cast<float>(GlobalWind.Z);
	P.gustAmplitude = FMath::Max(GustAmplitude, 0.0f);
	P.gustFrequencyHz = FMath::Max(GustFrequencyHz, 0.0f);
	S.bPendingReset = false;
	const MiyuraHost::Failure F = S.Rt.Step(P);
	if (!F.Ok())
	{
		// The rig writes nothing on failure: keep the input pose, report each distinct code once
		if (F.code != S.LastStepFailure)
		{
			S.LastStepFailure = F.code;
			S.LastFailure = UTF8_TO_TCHAR(F.Describe().c_str());
			UE_LOG(LogMiyuraNode, Warning, TEXT("Miyura: step failed, keeping the input pose: %s"), *S.LastFailure);
		}
		return;
	}
	S.LastStepFailure = 0;
	if (bCollectStats)
	{
		// Half of all updates can come without time: Sequencer moves the player and the component ticks again
		MiyuraHost::FrameStatsRecord Now;
		if (!S.Rt.ReadFrameStats(0u, -1, Now))
		{
			S.bHasStats = false;
		}
		else if (MiyuraHost::TakesFrameStats(Now, P.reset, S.bHasStats))
		{
			S.bHasStats = true;
			S.Stats = Now;
			static const uint32_t Ids[4] = {2u, 5u, 9u, 12u};
			for (int k = 0; k < 4; ++k)
			{
				S.Rt.ReadExtensionStats(Ids[k], -1, S.ExtStats[k]);  // zero when the extension is not in the session
			}
		}
	}
	if (bDebugDraw)
	{
		FScopeLock Lock(&S.DebugLock);
		for (size_t c = 0; c < S.NodeCap.size(); ++c)
		{
			S.NodeCount[c] = S.NodeCap[c] ? S.Rt.ChainNodes(static_cast<uint32_t>(c), &S.NodeXyz[static_cast<size_t>(S.NodeOffset[c]) * 3u], S.NodeCap[c]) : 0u;
		}
	}

	// 3) Write back: local rotation from the output row, for cloth sheets the local translation too; every other entry only
	// follows its parent (the engine composes the transforms)
	const float* Q = S.Rt.OutQuats();
	const float* Pos = S.Rt.OutPositions();
	const FVector ComponentScale = Output.AnimInstanceProxy->GetComponentTransform().GetScale3D();
	const double CompScale[3] = {ComponentScale.X, ComponentScale.Y, ComponentScale.Z};
	const float Weight = FMath::Clamp(BlendWeight, 0.0f, 1.0f);
	OutBoneTransforms.Reserve(S.Ops.Num());
	for (int32 k = 0; k < S.Ops.Num(); ++k)
	{
		const FMiyuraOp& Op = S.Ops[k];
		FTransform Local = Output.Pose.GetLocalSpaceTransform(Op.Compact);
		if (Op.Slot >= 0 && Weight > 0.0f)
		{
			const float* q = Q + static_cast<size_t>(Op.Slot) * 4u;  // xyzw
			FQuat Phys(q[0], q[1], q[2], q[3]);
			Phys.Normalize();
			Local.SetRotation(Weight >= 1.0f ? Phys : FQuat::Slerp(Local.GetRotation(), Phys, Weight));
			Local.NormalizeRotation();
		}
		if (Weight > 0.0f && Op.Slot >= 0)
		{
			// A solved position comes first; the reference translation is for the other simulated bones
			double Solved[3];
			bool bSolved = false;
			if (Op.bSheet && (Op.ParentOp >= 0 || Op.ParentCompact.GetInt() != INDEX_NONE))
			{
				const FVector Scale = Op.ParentOp >= 0 ? S.OpComponent[Op.ParentOp].GetScale3D()
				                                       : Output.Pose.GetComponentSpaceTransform(Op.ParentCompact).GetScale3D();
				const double ParentScale[3] = {Scale.X, Scale.Y, Scale.Z};
				bSolved = MiyuraHost::SolvedTranslation(Op.bSheet, Op.HostParent, Pos + static_cast<size_t>(Op.Slot) * 3u, CompScale, ParentScale, Solved);
			}
			if (bSolved || MiyuraHost::TakesReferenceTranslation(bUseReferenceTranslation, Op.Slot, Op.HostParent))
			{
				const FVector T = Local.GetTranslation();
				const double Anim[3] = {T.X, T.Y, T.Z};
				double Out[3];
				MiyuraHost::BlendTranslation(Anim, bSolved ? Solved : Op.RefTranslation, Weight, Out);
				Local.SetTranslation(FVector(Out[0], Out[1], Out[2]));
			}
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
