// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "MiyuraXhostLibrary.h"

#include "Animation/AnimSequence.h"
#include "Animation/AnimData/IAnimationDataController.h"
#include "Animation/AnimData/IAnimationDataModel.h"
#include "Animation/AttributesRuntime.h"
#include "AnimationRuntime.h"
#include "BonePose.h"
#include "Engine/SkeletalMesh.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "UObject/Package.h"
#include "MiyuraRigAsset.h"
#include "MiyuraRigGlue.h"

namespace
{
	FString JsonEscape(const FString& S)
	{
		return S.Replace(TEXT("\\"), TEXT("\\\\")).Replace(TEXT("\""), TEXT("\\\""));
	}

	/** 某一时刻的局部姿态（参考骨架序） */
	// 采样局部姿态：直接读动画数据模型的原始轨道（导入时的关键帧，不经运行时压缩），无轨道的骨用参考姿态。
	// 跨宿主对比要求两边喂给 rig 的输入相同：Blender 直接读 FBX 关键帧，UE 运行时压缩（ACL）会把根平移的逐帧抖动磨掉几毫米。
	void SampleLocal(UAnimSequence* Anim, const FReferenceSkeleton& Ref, double T, int32 N, TArray<FTransform>& OutLocal)
	{
		const IAnimationDataModel* DM = Anim->GetDataModel();
		const FFrameRate Rate = DM->GetFrameRate();
		const FFrameTime FT = Rate.AsFrameTime(T);
		const TArray<FTransform>& RefPose = Ref.GetRefBonePose();
		OutLocal.SetNum(N);
		for (int32 i = 0; i < N; ++i)
		{
			const FName Bn = Ref.GetBoneName(i);
			OutLocal[i] = DM->IsValidBoneTrackName(Bn) ? DM->EvaluateBoneTrackTransform(Bn, FT, EAnimInterpolationType::Linear) : RefPose[i];
		}
	}

	void ToComponent(const FReferenceSkeleton& Ref, const TArray<FTransform>& Local, TArray<FTransform>& Comp)
	{
		Comp.SetNum(Local.Num());
		for (int32 i = 0; i < Local.Num(); ++i)
		{
			const int32 P = Ref.GetParentIndex(i);
			Comp[i] = P >= 0 ? Local[i] * Comp[P] : Local[i];
		}
	}
}

UMiyuraRigAsset* UMiyuraXhostLibrary::MakeRigAsset(USkeletalMesh* SourceMesh, UAnimSequence* RefAnim, const FString& AssetFile, bool bMeshFit,
                                                   bool bGround, double GroundHeightCm, FString& OutInfo)
{
	UMiyuraRigAsset* A = NewObject<UMiyuraRigAsset>(GetTransientPackage(), NAME_None, RF_Transient);
	A->AddToRoot();
	A->SourceMesh = SourceMesh;
	A->bMeshFit = bMeshFit;
	A->bGround = bGround;
	A->GroundHeight = GroundHeightCm;
	A->ReferenceAnimation = RefAnim;
	if (bMeshFit || RefAnim)
	{
		A->RefreshSourceCaches();
	}
	if (!AssetFile.IsEmpty())
	{
		A->ImportFile.FilePath = AssetFile;
		A->ImportPresetsFromFile();  // .miyura -> AssetText（资产模式）
	}
	A->RefreshSnapshot(true);
	A->UpdateAssetInfo();
	OutInfo = A->AssetText.IsEmpty() ? FString::Printf(TEXT("analysis mode, skin vertices=%d, animated bones=%d"), A->SkinPositions.Num(), A->AnimatedBones.Num()) : A->AssetInfo;
	return A;
}

void UMiyuraXhostLibrary::Refresh(UMiyuraRigAsset* Asset)
{
	if (Asset)
	{
		Asset->RefreshSnapshot(true);
		Asset->UpdateAssetInfo();
	}
}

FString UMiyuraXhostLibrary::Diagnose(UMiyuraRigAsset* Asset)
{
	if (!Asset)
	{
		return TEXT("no asset");
	}
	Asset->Analyze();
	return Asset->DiagnosticsText;
}

bool UMiyuraXhostLibrary::DumpPoses(UMiyuraRigAsset* Asset, USkeletalMesh* Mesh, UAnimSequence* Anim, int32 FirstFrame, int32 LastFrame,
                                    int32 AnimFrame0, float Fps, const TArray<float>& LiftCm, const FString& OutBase, FString& OutInfo)
{
	if (!Asset || !Mesh || !Anim || LastFrame < FirstFrame || Fps <= 0.0f)
	{
		OutInfo = TEXT("invalid arguments");
		return false;
	}
	const FReferenceSkeleton& Ref = Mesh->GetRefSkeleton();
	const int32 N = Ref.GetNum();
	const FMiyuraSnapshotPtr Snap = Asset->GetSnapshot();
	if (!Snap.IsValid())
	{
		OutInfo = TEXT("asset has no snapshot");
		return false;
	}

	// 建会话：与动画节点 RebuildSession 相同（组件在原点、无缩放；场景层抬升只进每帧 ArmWorld）
	MiyuraHost::SkeletonData Sk;
	MiyuraMakeSkeletonData(Ref, Sk);
	MiyuraHost::SkinData Skin = Snap->Skin;
	const bool bSkin = UMiyuraRigAsset::ApplySourceFlags(Sk, Snap->SkinBones, Skin, Snap->AnimatedBones);
	MiyuraHost::BuildInput In = Snap->Input;
	In.skeleton = &Sk;
	In.skin = bSkin ? &Skin : nullptr;
	In.hasArmatureWorld = true;
	const FMatrix Id = FMatrix::Identity;
	FMemory::Memcpy(In.armatureWorld, &Id.M[0][0], sizeof(double) * 16);
	MiyuraHost::RigRuntime Rt;
	MiyuraHost::BuildReport Rep;
	const MiyuraHost::RigFailure F = Rt.Build(In, &Rep);
	if (!F.Ok())
	{
		OutInfo = FString::Printf(TEXT("build failed: %s"), UTF8_TO_TCHAR(F.Describe().c_str()));
		return false;
	}
	const MiyuraHost::SlotPlan Plan = MiyuraHost::BuildSlotPlan(Rt.OutputBones(), Sk.parents);
	if (!Plan.ok)
	{
		OutInfo = TEXT("bone order is not parent-first");
		return false;
	}

	TArray<FBoneIndexType> Req;
	Req.SetNum(N);
	for (int32 i = 0; i < N; ++i)
	{
		Req[i] = static_cast<FBoneIndexType>(i);
	}
	FBoneContainer BC(Req, UE::Anim::FCurveFilterSettings(UE::Anim::ECurveFilterMode::DisallowAll), *Mesh);

	const int32 NumFrames = LastFrame - FirstFrame + 1;
	const double AnimLast = static_cast<double>(Anim->GetPlayLength());
	TArray<double> Out;
	Out.SetNumUninitialized(NumFrames * N * 16);
	TArray<FTransform> Local, Comp;
	int32 StepFails = 0;
	for (int32 k = 0; k < NumFrames; ++k)
	{
		const int32 Frame = FirstFrame + k;
		const double T = FMath::Clamp(static_cast<double>(Frame - AnimFrame0) / Fps, 0.0, AnimLast);
		SampleLocal(Anim, Ref, T, N, Local);
		ToComponent(Ref, Local, Comp);
		double* InM = Rt.InMatrices();
		for (int32 i = 0; i < N; ++i)
		{
			const FMatrix M = Comp[i].ToMatrixWithScale();
			FMemory::Memcpy(InM + static_cast<size_t>(i) * 16u, &M.M[0][0], sizeof(double) * 16);
		}
		const double Lift = LiftCm.IsValidIndex(k) ? static_cast<double>(LiftCm[k]) : 0.0;
		const FTransform ArmT(FVector(0.0, 0.0, Lift));
		const FMatrix W = ArmT.ToMatrixWithScale();
		FMemory::Memcpy(Rt.ArmWorld(), &W.M[0][0], sizeof(double) * 16);

		MiyuraHost::FrameParams P;
		// 与 Blender 烘焙同口径：帧号 = 场景帧号，首帧不置 FORCE_RESET（新会话首帧 rig 按顺序步进处理）
		P.frameIndex = Frame;
		P.dtSeconds = 1.0f / Fps;
		P.reset = false;
		const MiyuraHost::RigFailure SF = Rt.Step(P);
		if (SF.Ok())
		{
			const float* Q = Rt.OutQuats();
			for (const MiyuraHost::SlotOp& Op : Plan.ops)
			{
				FTransform L = Local[static_cast<int32>(Op.bone)];
				if (Op.slot >= 0)
				{
					const float* q = Q + static_cast<size_t>(Op.slot) * 4u;
					L.SetRotation(FQuat(q[0], q[1], q[2], q[3]));
					L.NormalizeRotation();
				}
				Comp[static_cast<int32>(Op.bone)] = Op.parentBone >= 0 ? L * Comp[Op.parentBone] : L;
			}
		}
		else
		{
			++StepFails;
		}
		for (int32 i = 0; i < N; ++i)
		{
			const FMatrix M = (Comp[i] * ArmT).ToMatrixWithScale();
			FMemory::Memcpy(&Out[(static_cast<size_t>(k) * N + i) * 16u], &M.M[0][0], sizeof(double) * 16);
		}
	}

	TArray<uint8> Bytes;
	Bytes.Append(reinterpret_cast<const uint8*>(Out.GetData()), Out.Num() * sizeof(double));
	if (!FFileHelper::SaveArrayToFile(Bytes, *(OutBase + TEXT(".bin"))))
	{
		OutInfo = TEXT("cannot write .bin");
		return false;
	}
	FString J = TEXT("{\n \"layout\": \"float64 [frames x bones x 16], FMatrix memory layout (row-vector, translation in elements 12..14), UE world cm\",\n");
	J += FString::Printf(TEXT(" \"first_frame\": %d,\n \"last_frame\": %d,\n \"anim_frame0\": %d,\n \"fps\": %g,\n \"step_failures\": %d,\n"), FirstFrame,
	                     LastFrame, AnimFrame0, Fps, StepFails);
	J += FString::Printf(TEXT(" \"built_chains\": %u,\n \"output_bones\": %u,\n \"mode\": \"%s\",\n \"asset_info\": \"%s\",\n \"names\": ["),
	                     Rep.builtChains, Rep.outputBones, Asset->AssetText.IsEmpty() ? TEXT("analysis") : TEXT("asset"), *JsonEscape(Asset->AssetInfo));
	for (int32 i = 0; i < N; ++i)
	{
		J += FString::Printf(TEXT("%s\"%s\""), i ? TEXT(", ") : TEXT(""), *JsonEscape(Ref.GetBoneName(i).ToString()));
	}
	J += TEXT("],\n \"parents\": [");
	for (int32 i = 0; i < N; ++i)
	{
		J += FString::Printf(TEXT("%s%d"), i ? TEXT(", ") : TEXT(""), Ref.GetParentIndex(i));
	}
	J += TEXT("]\n}\n");
	FFileHelper::SaveStringToFile(J, *(OutBase + TEXT(".json")), FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
	OutInfo = FString::Printf(TEXT("frames=%d bones=%d chains=%u output_bones=%u step_failures=%d"), NumFrames, N, Rep.builtChains, Rep.outputBones,
	                          StepFails);
	return StepFails == 0;
}

UAnimSequence* UMiyuraXhostLibrary::PosesToAnimSequence(USkeletalMesh* Mesh, const FString& DumpBase, const FString& PackagePath, const FString& Name,
                                                        float Fps, int32 SkipFrames, FString& OutInfo)
{
	TArray<uint8> Bytes;
	if (!Mesh || !FFileHelper::LoadFileToArray(Bytes, *(DumpBase + TEXT(".bin"))))
	{
		OutInfo = TEXT("cannot read dump");
		return nullptr;
	}
	const FReferenceSkeleton& Ref = Mesh->GetRefSkeleton();
	const int32 N = Ref.GetNum();
	const int32 FAll = Bytes.Num() / static_cast<int32>(sizeof(double) * 16 * N);
	const int32 Skip = FMath::Clamp(SkipFrames, 0, FMath::Max(FAll - 1, 0));
	const int32 F = FAll - Skip;
	if (F <= 0)
	{
		OutInfo = TEXT("empty dump");
		return nullptr;
	}
	const double* D = reinterpret_cast<const double*>(Bytes.GetData()) + static_cast<size_t>(Skip) * N * 16u;
	UPackage* Pkg = CreatePackage(*(PackagePath / Name));
	UAnimSequence* Seq = NewObject<UAnimSequence>(Pkg, FName(*Name), RF_Public | RF_Standalone);
	Seq->SetSkeleton(Mesh->GetSkeleton());
	Seq->SetPreviewMesh(Mesh);
	IAnimationDataController& Ctl = Seq->GetController();
	Ctl.InitializeModel();
	Ctl.OpenBracket(FText::FromString(TEXT("Miyura xhost")), false);
	Ctl.SetFrameRate(FFrameRate(FMath::RoundToInt(Fps), 1), false);
	Ctl.SetNumberOfFrames(FFrameNumber(F - 1), false);
	TArray<TArray<FVector3f>> Pos;
	TArray<TArray<FQuat4f>> Rot;
	TArray<TArray<FVector3f>> Scl;
	Pos.SetNum(N);
	Rot.SetNum(N);
	Scl.SetNum(N);
	TArray<FTransform> World;
	World.SetNum(N);
	for (int32 k = 0; k < F; ++k)
	{
		for (int32 i = 0; i < N; ++i)
		{
			FMatrix M;
			FMemory::Memcpy(&M.M[0][0], D + (static_cast<size_t>(k) * N + i) * 16u, sizeof(double) * 16);
			World[i] = FTransform(M);
		}
		for (int32 i = 0; i < N; ++i)
		{
			const int32 P = Ref.GetParentIndex(i);
			const FTransform L = P >= 0 ? World[i].GetRelativeTransform(World[P]) : World[i];
			Pos[i].Add(FVector3f(L.GetTranslation()));
			Rot[i].Add(FQuat4f(L.GetRotation()));
			Scl[i].Add(FVector3f(L.GetScale3D()));
		}
	}
	for (int32 i = 0; i < N; ++i)
	{
		const FName B = Ref.GetBoneName(i);
		Ctl.AddBoneCurve(B, false);
		Ctl.SetBoneTrackKeys(B, Pos[i], Rot[i], Scl[i], false);
	}
	Ctl.NotifyPopulated();
	Ctl.CloseBracket(false);
	Seq->MarkPackageDirty();
	OutInfo = FString::Printf(TEXT("anim %s: %d frames, %d bones"), *Name, F, N);
	return Seq;
}

bool UMiyuraXhostLibrary::DumpSkin(UMiyuraRigAsset* Asset, const FString& OutPath)
{
	if (!Asset)
	{
		return false;
	}
	FString J = TEXT("{\n \"bones\": [");
	for (int32 i = 0; i < Asset->SkinBoneNames.Num(); ++i)
	{
		J += FString::Printf(TEXT("%s\"%s\""), i ? TEXT(",") : TEXT(""), *Asset->SkinBoneNames[i].ToString());
	}
	J += TEXT("],\n \"animated\": [");
	for (int32 i = 0; i < Asset->AnimatedBones.Num(); ++i)
	{
		J += FString::Printf(TEXT("%s\"%s\""), i ? TEXT(",") : TEXT(""), *Asset->AnimatedBones[i].ToString());
	}
	J += TEXT("],\n \"pos\": [");
	for (int32 i = 0; i < Asset->SkinPositions.Num(); ++i)
	{
		const FVector& P = Asset->SkinPositions[i];
		J += FString::Printf(TEXT("%s%.5f,%.5f,%.5f"), i ? TEXT(",") : TEXT(""), P.X, P.Y, P.Z);
	}
	auto Ints = [&J](const TCHAR* Key, const TArray<int32>& A)
	{
		J += FString::Printf(TEXT("],\n \"%s\": ["), Key);
		for (int32 i = 0; i < A.Num(); ++i)
		{
			J += FString::Printf(TEXT("%s%d"), i ? TEXT(",") : TEXT(""), A[i]);
		}
	};
	Ints(TEXT("off"), Asset->SkinWeightOffsets);
	Ints(TEXT("wb"), Asset->SkinWeightBones);
	Ints(TEXT("mi"), Asset->SkinMeshIds);
	J += TEXT("],\n \"w\": [");
	for (int32 i = 0; i < Asset->SkinWeights.Num(); ++i)
	{
		J += FString::Printf(TEXT("%s%.6f"), i ? TEXT(",") : TEXT(""), Asset->SkinWeights[i]);
	}
	J += TEXT("]\n}\n");
	return FFileHelper::SaveStringToFile(J, *OutPath, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
}

