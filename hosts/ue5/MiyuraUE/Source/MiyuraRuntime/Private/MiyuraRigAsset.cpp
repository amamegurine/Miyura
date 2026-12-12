// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "MiyuraRigAsset.h"

#include "AnimationRuntime.h"
#include "Dom/JsonObject.h"
#include "Dom/JsonValue.h"
#include "Interfaces/IPluginManager.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Misc/ScopeLock.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#if WITH_EDITOR
#include "Animation/AnimData/IAnimationDataModel.h"
#include "Animation/Skeleton.h"
#include "Rendering/SkeletalMeshLODModel.h"
#include "Rendering/SkeletalMeshModel.h"
#endif

#include <cstdlib>
#include <unordered_map>

DEFINE_LOG_CATEGORY_STATIC(LogMiyuraAsset, Log, All);

namespace
{
	const std::vector<MiyuraHost::ParamMeta>& ParamMetaTable()
	{
		static const std::vector<MiyuraHost::ParamMeta> Table = MiyuraHost::LoadParamMeta();
		return Table;
	}

	std::string ToUtf8(const FString& S)
	{
		FTCHARToUTF8 Conv(*S);
		return std::string(Conv.Get(), static_cast<size_t>(Conv.Length()));
	}

	std::string ToUtf8(const FName& N)
	{
		return N.IsNone() ? std::string() : ToUtf8(N.ToString());
	}

	FString FromUtf8(const std::string& S)
	{
		return FString(UTF8_TO_TCHAR(S.c_str()));
	}

	const MiyuraHost::ParamMeta* FindMeta(const FString& Name)
	{
		const std::string Key = ToUtf8(Name);
		for (const MiyuraHost::ParamMeta& M : ParamMetaTable())
		{
			if (M.name == Key)
			{
				return &M;
			}
		}
		return nullptr;
	}

	bool IsInstanceParam(const FString& Name)
	{
		const MiyuraHost::ParamMeta* M = FindMeta(Name);
		return M && (M->info.flags & MIYURA_RIG_PARAM_FLAG_INSTANCE) != 0;
	}

	TSharedPtr<FJsonObject> ParseObject(const FString& Text)
	{
		TSharedPtr<FJsonObject> Root;
		TSharedRef<TJsonReader<TCHAR>> Reader = TJsonReaderFactory<TCHAR>::Create(Text);
		if (!FJsonSerializer::Deserialize(Reader, Root) || !Root.IsValid())
		{
			return nullptr;
		}
		return Root;
	}

	/** .miyura 资产（schema "miyura.asset/N"）与 rig 预设 JSON 的区分：扩展名或文本头 */
	bool LooksLikeMiyuraAsset(const FString& Path, const FString& Text)
	{
		return FPaths::GetExtension(Path).Equals(TEXT("miyura"), ESearchCase::IgnoreCase) || Text.Left(512).Contains(TEXT("\"miyura.asset/"));
	}

	/** 实例级扩展参数名 "x10.max_targets_per_frame" -> (10, "max_targets_per_frame") */
	bool SplitExtName(const FString& Name, uint32& OutId, std::string& OutField)
	{
		FString Left, Right;
		if (!Name.Split(TEXT("."), &Left, &Right) || Left.Len() < 2 || (Left[0] != TCHAR('x') && Left[0] != TCHAR('X')))
		{
			return false;
		}
		OutId = static_cast<uint32>(FCString::Atoi(*Left.Mid(1)));
		OutField = ToUtf8(Right);
		return OutId > 0 && !OutField.empty();
	}

	void CopyMatrix(const FMatrix& M, double Out[16])
	{
		static_assert(sizeof(M.M) == sizeof(double) * 16, "FMatrix must be 16 doubles");
		FMemory::Memcpy(Out, &M.M[0][0], sizeof(double) * 16);
	}
}

void MiyuraMakeSkeletonData(const FReferenceSkeleton& Ref, MiyuraHost::SkeletonData& Sk)
{
	Sk = MiyuraHost::SkeletonData();
	const int32 N = Ref.GetNum();
	if (N <= 0)
	{
		return;
	}
	TArray<FTransform> Component;
	FAnimationRuntime::FillUpComponentSpaceTransforms(Ref, Ref.GetRefBonePose(), Component);
	Sk.names.reserve(static_cast<size_t>(N));
	Sk.parents.reserve(static_cast<size_t>(N));
	Sk.restMatrices.resize(static_cast<size_t>(N) * 16u);
	Sk.heads.resize(static_cast<size_t>(N) * 3u);
	for (int32 i = 0; i < N; ++i)
	{
		Sk.names.push_back(ToUtf8(Ref.GetBoneName(i).ToString()));
		Sk.parents.push_back(Ref.GetParentIndex(i));
		CopyMatrix(Component[i].ToMatrixWithScale(), &Sk.restMatrices[static_cast<size_t>(i) * 16u]);
		const FVector Head = Component[i].GetTranslation();
		Sk.heads[static_cast<size_t>(i) * 3u + 0] = Head.X;
		Sk.heads[static_cast<size_t>(i) * 3u + 1] = Head.Y;
		Sk.heads[static_cast<size_t>(i) * 3u + 2] = Head.Z;
	}
	MiyuraHost::FillTails(Sk.parents, Sk.heads, Sk.tails, Sk.flags);
}

UMiyuraRigAsset::UMiyuraRigAsset()
{
}

bool UMiyuraRigAsset::LoadPluginDefaultText(const TCHAR* FileName, FString& Out)
{
	TSharedPtr<IPlugin> Plugin = IPluginManager::Get().FindPlugin(TEXT("MiyuraUE"));
	if (!Plugin.IsValid())
	{
		return false;
	}
	const FString Path = FPaths::Combine(Plugin->GetBaseDir(), TEXT("Resources/Presets"), FileName);
	return FFileHelper::LoadFileToString(Out, *Path);
}

void UMiyuraRigAsset::PostInitProperties()
{
	Super::PostInitProperties();
	if (!HasAnyFlags(RF_ClassDefaultObject | RF_NeedLoad | RF_WasLoaded))
	{
		// 新建资产自带一份当前随包版本的默认文本（插件打包时从 rig/presets 复制），资产因此自包含
		if (RulesJson.IsEmpty())
		{
			LoadPluginDefaultText(TEXT("naming_rules.json"), RulesJson);
		}
		if (PresetsJson.IsEmpty())
		{
			LoadPluginDefaultText(TEXT("default_presets.json"), PresetsJson);
		}
		// 新建（非加载）的资产没有 PostLoad，必须在这里生成首份快照，否则节点拿到空快照而不建会话
		RefreshSnapshot(true);
	}
}

void UMiyuraRigAsset::PostLoad()
{
	Super::PostLoad();
	RefreshSnapshot(true);
}

#if WITH_EDITOR
void UMiyuraRigAsset::PostEditChangeProperty(FPropertyChangedEvent& PropertyChangedEvent)
{
	Super::PostEditChangeProperty(PropertyChangedEvent);
	const FName Prop = PropertyChangedEvent.GetPropertyName();
	const bool bParamOnly = Prop == GET_MEMBER_NAME_CHECKED(UMiyuraRigAsset, PresetsJson) ||
		Prop == GET_MEMBER_NAME_CHECKED(UMiyuraRigAsset, EditPreset) ||
		Prop == GET_MEMBER_NAME_CHECKED(UMiyuraRigAsset, ParamOverrides);
	RefreshSnapshot(!bParamOnly);
	if (Prop == GET_MEMBER_NAME_CHECKED(UMiyuraRigAsset, AssetText) || Prop == GET_MEMBER_NAME_CHECKED(UMiyuraRigAsset, bAllowRestMismatch) ||
		Prop == GET_MEMBER_NAME_CHECKED(UMiyuraRigAsset, SourceMesh))
	{
		UpdateAssetInfo();
	}
}

void UMiyuraRigAsset::ImportPresetsFromFile()
{
	FString Text;
	if (!FFileHelper::LoadFileToString(Text, *ImportFile.FilePath) || Text.IsEmpty())
	{
		UE_LOG(LogMiyuraAsset, Warning, TEXT("Miyura: failed to read '%s'"), *ImportFile.FilePath);
		return;
	}
	Modify();
	if (LooksLikeMiyuraAsset(ImportFile.FilePath, Text))
	{
		AssetText = Text;  // 资产模式：模型来自 .miyura，不进预设
		RefreshSnapshot(true);
		UpdateAssetInfo();
	}
	else
	{
		PresetsJson = Text;
		RefreshSnapshot(false);
	}
}

void UMiyuraRigAsset::ExportPresetsToFile()
{
	if (!FFileHelper::SaveStringToFile(PresetsJson, *ExportFile.FilePath, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM))
	{
		UE_LOG(LogMiyuraAsset, Warning, TEXT("Miyura: failed to write '%s'"), *ExportFile.FilePath);
	}
}

void UMiyuraRigAsset::ClearAssetText()
{
	Modify();
	AssetText.Empty();
	AssetInfo.Empty();
	RefreshSnapshot(true);
}

void UMiyuraRigAsset::RestoreDefaults()
{
	Modify();
	LoadPluginDefaultText(TEXT("naming_rules.json"), RulesJson);
	LoadPluginDefaultText(TEXT("default_presets.json"), PresetsJson);
	ParamOverrides.Empty();
	RefreshSnapshot(true);
}

void UMiyuraRigAsset::RefreshSourceCaches()
{
	Modify();
	SkinBoneNames.Reset();
	SkinPositions.Reset();
	SkinWeightOffsets.Reset();
	SkinWeightBones.Reset();
	SkinWeights.Reset();
	SkinMeshIds.Reset();
	AnimatedBones.Reset();
	if (USkeletalMesh* Mesh = SourceMesh.LoadSynchronous())
	{
		const FReferenceSkeleton& Ref = Mesh->GetRefSkeleton();
		for (int32 i = 0; i < Ref.GetNum(); ++i)
		{
			SkinBoneNames.Add(Ref.GetBoneName(i));
		}
		// LOD0 全部分段：顶点位置（组件空间，静止姿态）+ 骨权重（CSR），每分段一个网格号
		FSkeletalMeshModel* Model = Mesh->GetImportedModel();
		if (Model && Model->LODModels.Num() > 0)
		{
			const FSkeletalMeshLODModel& Lod = Model->LODModels[0];
			// 网格号 = 渲染分段号
			SkinWeightOffsets.Add(0);
			for (int32 SecIdx = 0; SecIdx < Lod.Sections.Num(); ++SecIdx)
			{
				const FSkelMeshSection& Sec = Lod.Sections[SecIdx];
				for (const FSoftSkinVertex& V : Sec.SoftVertices)
				{
					SkinPositions.Add(FVector(V.Position));
					for (int32 k = 0; k < MAX_TOTAL_INFLUENCES; ++k)
					{
						const float W = static_cast<float>(V.InfluenceWeights[k]) / 65535.0f;
						if (W <= 0.0f || !Sec.BoneMap.IsValidIndex(V.InfluenceBones[k]))
						{
							continue;
						}
						SkinWeightBones.Add(static_cast<int32>(Sec.BoneMap[V.InfluenceBones[k]]));
						SkinWeights.Add(W);
					}
					SkinWeightOffsets.Add(SkinWeights.Num());
					SkinMeshIds.Add(SecIdx);
				}
			}
		}
		else
		{
			UE_LOG(LogMiyuraAsset, Warning, TEXT("Miyura: '%s' has no imported LOD0 model; skin cache left empty"), *Mesh->GetPathName());
		}
	}
	if (UAnimSequence* Anim = ReferenceAnimation.LoadSynchronous())
	{
		// UE 导入会给每根骨建轨道（含静止骨），“有轨道”不等于“有动画”。与 Blender（只有带动画曲线的骨才有 F 曲线）等价的口径：
		// 轨道上任一关键帧偏离参考姿态，或轨道本身有变化。参考姿态取 SourceMesh（无则取动画所属骨架）。
		const IAnimationDataModel* DM = Anim->GetDataModelInterface().GetInterface();
		const USkeletalMesh* RefMesh = SourceMesh.LoadSynchronous();
		const FReferenceSkeleton* RefSk = RefMesh ? &RefMesh->GetRefSkeleton() : (Anim->GetSkeleton() ? &Anim->GetSkeleton()->GetReferenceSkeleton() : nullptr);
		TArray<FName> Tracks;
		DM->GetBoneTrackNames(Tracks);
		TArray<FTransform> Keys;
		for (const FName& Tn : Tracks)
		{
			Keys.Reset();
			DM->GetBoneTrackTransforms(Tn, Keys);
			if (Keys.Num() == 0)
			{
				continue;
			}
			const int32 Bi = RefSk ? RefSk->FindBoneIndex(Tn) : INDEX_NONE;
			const FTransform Base = Bi != INDEX_NONE ? RefSk->GetRefBonePose()[Bi] : Keys[0];
			const double PosTol = 1e-3 * FMath::Max(1.0, Base.GetTranslation().Size());  // 相对 1e-3（导入舍入）
			bool bMoves = false;
			for (const FTransform& K : Keys)
			{
				if (!K.GetRotation().Equals(Base.GetRotation(), 1e-4) || !K.GetTranslation().Equals(Base.GetTranslation(), PosTol) ||
				    !K.GetScale3D().Equals(Base.GetScale3D(), 1e-4))
				{
					bMoves = true;
					break;
				}
			}
			if (bMoves)
			{
				AnimatedBones.Add(Tn);
			}
		}
	}
	UE_LOG(LogMiyuraAsset, Log, TEXT("Miyura: source caches: %d bones, %d skinned vertices, %d animated bones"), SkinBoneNames.Num(),
	       SkinPositions.Num(), AnimatedBones.Num());
	RefreshSnapshot(true);
}

bool UMiyuraRigAsset::BuildEditorRuntime(MiyuraHost::RigRuntime& Rt, MiyuraHost::SkeletonData& Sk, MiyuraHost::SkinData& Skin,
                                         FString& OutError, MiyuraHost::BuildReport* Report)
{
	USkeletalMesh* Mesh = SourceMesh.LoadSynchronous();
	if (!Mesh)
	{
		OutError = TEXT("SourceMesh is not set");
		return false;
	}
	MiyuraMakeSkeletonData(Mesh->GetRefSkeleton(), Sk);
	MiyuraHost::BuildInput In;
	std::vector<std::string> SkinBones, Animated;
	FillBuildInput(In, Skin, SkinBones, Animated);
	const bool bSkin = ApplySourceFlags(Sk, SkinBones, Skin, Animated);
	In.skeleton = &Sk;
	In.skin = bSkin ? &Skin : nullptr;
	const MiyuraHost::RigFailure F = Rt.Build(In, Report);
	if (!F.Ok())
	{
		OutError = UTF8_TO_TCHAR(F.Describe().c_str());
		return false;
	}
	return true;
}

void UMiyuraRigAsset::UpdateAssetInfo()
{
	AssetInfo.Empty();
	if (AssetText.IsEmpty())
	{
		return;
	}
	MiyuraHost::RigRuntime Rt;
	MiyuraHost::SkeletonData Sk;
	MiyuraHost::SkinData Skin;
	FString Err;
	if (!BuildEditorRuntime(Rt, Sk, Skin, Err))
	{
		AssetInfo = FString::Printf(TEXT("load failed: %s"), *Err);
		return;
	}
	const MiyuraRigAssetInfo I = Rt.AssetInfo();
	AssetInfo = FString::Printf(TEXT("mode=%u profile=%u abi=%u.%u chains=%u collision_bones=%u output_bones=%u extensions=%u rest_warn=%u max_dev=%.3f mm flags=0x%x"),
	                            I.mode, I.profile_version, I.created_abi_major, I.created_abi_minor, I.chain_count, I.collision_bone_count,
	                            I.output_bone_count, I.extension_count, I.rest_warn_count, I.rest_max_dev_m * 1000.0f, I.flags);
}

void UMiyuraRigAsset::ExportMiyuraAsset()
{
	MiyuraHost::RigRuntime Rt;
	MiyuraHost::SkeletonData Sk;
	MiyuraHost::SkinData Skin;
	FString Err;
	if (!BuildEditorRuntime(Rt, Sk, Skin, Err))
	{
		UE_LOG(LogMiyuraAsset, Warning, TEXT("Miyura: export failed: %s"), *Err);
		return;
	}
	std::string Out;
	const uint32 Flags = (bExportHexF32 ? MIYURA_RIG_ASSET_EXPORT_HEX_F32 : 0u) | (bExportNoSources ? MIYURA_RIG_ASSET_EXPORT_NO_SOURCES : 0u);
	const MiyuraHost::RigFailure F = Rt.ExportAsset(Out, Flags);
	if (!F.Ok())
	{
		UE_LOG(LogMiyuraAsset, Warning, TEXT("Miyura: export failed: %s"), UTF8_TO_TCHAR(F.Describe().c_str()));
		return;
	}
	// 原样写字节（rig 输出即 UTF-8）
	TArray<uint8> Bytes;
	Bytes.Append(reinterpret_cast<const uint8*>(Out.data()), static_cast<int32>(Out.size()));
	if (!FFileHelper::SaveArrayToFile(Bytes, *ExportFile.FilePath))
	{
		UE_LOG(LogMiyuraAsset, Warning, TEXT("Miyura: failed to write '%s'"), *ExportFile.FilePath);
		return;
	}
	UE_LOG(LogMiyuraAsset, Log, TEXT("Miyura: exported %d bytes to '%s'"), Bytes.Num(), *ExportFile.FilePath);
}

void UMiyuraRigAsset::Analyze()
{
	MiyuraHost::RigRuntime Rt;
	MiyuraHost::SkeletonData Sk;
	MiyuraHost::SkinData Skin;
	MiyuraHost::BuildReport Rep;
	FString Err;
	if (!BuildEditorRuntime(Rt, Sk, Skin, Err, &Rep))
	{
		DiagnosticsText = FString::Printf(TEXT("build failed: %s"), *Err);
		return;
	}
	TArray<FString> Lines;
	Lines.Add(FString::Printf(TEXT("mode=%s discovered=%u built=%u skipped=%u nodes=%u output_bones=%u colliders=%u preflight=%u hinge=%u"),
	                          AssetText.IsEmpty() ? TEXT("analysis") : TEXT("asset"), Rep.discoveredChains, Rep.builtChains, Rep.skippedChains,
	                          Rep.totalNodes, Rep.outputBones, Rep.colliders, Rep.preflightOverlaps, Rep.hingeViolations));
	for (const std::string& L : Rt.Diagnostics())
	{
		Lines.Add(FromUtf8(L));
	}
	DiagnosticsText = FString::Join(Lines, TEXT("\n"));
	UE_LOG(LogMiyuraAsset, Log, TEXT("Miyura diagnostics\n%s"), *DiagnosticsText);
}

void UMiyuraRigAsset::FillX2Suggestions()
{
	MiyuraHost::RigRuntime Rt;
	MiyuraHost::SkeletonData Sk;
	MiyuraHost::SkinData Skin;
	FString Err;
	if (!BuildEditorRuntime(Rt, Sk, Skin, Err))
	{
		UE_LOG(LogMiyuraAsset, Warning, TEXT("Miyura: X2 suggestion failed: %s"), *Err);
		return;
	}
	Modify();
	X2Links.Reset();
	for (const MiyuraHost::X2LinkDef& L : Rt.SuggestX2Links())
	{
		FMiyuraX2Link X;
		X.RootA = FName(FromUtf8(L.rootA));
		X.RootB = FName(FromUtf8(L.rootB));
		X.FirstDepth = static_cast<int32>(L.firstDepth);
		X.PairCount = static_cast<int32>(L.pairCount);
		X.Stiffness = L.stiffness;
		X.MaxStretchRatio = L.maxStretchRatio;
		X2Links.Add(X);
	}
	RefreshSnapshot(true);
}

void UMiyuraRigAsset::FillReferenceBoneSuggestions()
{
	MiyuraHost::RigRuntime Rt;
	MiyuraHost::SkeletonData Sk;
	MiyuraHost::SkinData Skin;
	FString Err;
	if (!BuildEditorRuntime(Rt, Sk, Skin, Err))
	{
		UE_LOG(LogMiyuraAsset, Warning, TEXT("Miyura: reference bone suggestion failed: %s"), *Err);
		return;
	}
	Modify();
	for (const auto& P : Rt.SuggestReferenceBoneNames())
	{
		const FName Root(FromUtf8(P.first));
		FMiyuraChainOverride* O = ChainOverrides.FindByPredicate([&](const FMiyuraChainOverride& X) { return X.RootBone == Root; });
		if (!O)
		{
			O = &ChainOverrides.AddDefaulted_GetRef();
			O->RootBone = Root;
		}
		O->ReferenceBone = FName(FromUtf8(P.second));
	}
	RefreshSnapshot(true);
}
#endif

void UMiyuraRigAsset::SetParamOverride(const FString& Name, double Value)
{
	Modify();
	ParamOverrides.Add(Name, Value);
	RefreshSnapshot(false);
}

void UMiyuraRigAsset::ClearParamOverride(const FString& Name)
{
	Modify();
	ParamOverrides.Remove(Name);
	RefreshSnapshot(false);
}

void UMiyuraRigAsset::SetInstanceParam(const FString& Name, double Value)
{
	Modify();
	InstanceParams.Add(Name, Value);
	RefreshSnapshot(true);
}

void UMiyuraRigAsset::ClearInstanceParam(const FString& Name)
{
	Modify();
	InstanceParams.Remove(Name);
	RefreshSnapshot(true);
}

double UMiyuraRigAsset::GetInstanceParam(const FString& Name, double Fallback) const
{
	if (const double* V = InstanceParams.Find(Name))
	{
		return *V;
	}
	if (const double* V = ParamOverrides.Find(Name))  // 旧资产曾把实例级字段存进参数覆盖
	{
		return *V;
	}
	return Fallback;
}

double UMiyuraRigAsset::GetEffectiveParam(const FString& Name, double Fallback) const
{
	if (const double* V = ParamOverrides.Find(Name))
	{
		return *V;
	}
	const MiyuraHost::ParamMeta* M = FindMeta(Name);
	if (!M)
	{
		return Fallback;
	}
	const MiyuraHost::JsonTarget T = MiyuraHost::ResolveJsonTarget(*M);
	if (!T.valid)
	{
		return Fallback;
	}
	TSharedPtr<FJsonObject> Root = ParseObject(PresetsJson);
	const TArray<TSharedPtr<FJsonValue>>* Presets = nullptr;
	if (!Root.IsValid() || !Root->TryGetArrayField(TEXT("presets"), Presets) || !Presets)
	{
		return Fallback;
	}
	for (const TSharedPtr<FJsonValue>& PV : *Presets)
	{
		TSharedPtr<FJsonObject> P = PV.IsValid() ? PV->AsObject() : nullptr;
		if (!P.IsValid())
		{
			continue;
		}
		if (!EditPreset.IsNone() && P->GetStringField(TEXT("name")) != EditPreset.ToString())
		{
			continue;
		}
		const TSharedPtr<FJsonObject>* Sec = nullptr;
		if (!P->TryGetObjectField(FromUtf8(T.section), Sec) || !Sec)
		{
			return Fallback;
		}
		double Out = Fallback;
		TSharedPtr<FJsonObject> Leaf = *Sec;
		if (!T.sub.empty())
		{
			const TSharedPtr<FJsonObject>* SubObj = nullptr;
			if (!Leaf->TryGetObjectField(FromUtf8(T.sub), SubObj) || !SubObj)
			{
				return Fallback;
			}
			Leaf = *SubObj;
		}
		if (T.arrayIndex >= 0)
		{
			const TArray<TSharedPtr<FJsonValue>>* Arr = nullptr;
			if (Leaf->TryGetArrayField(FromUtf8(T.key), Arr) && Arr && Arr->IsValidIndex(T.arrayIndex) &&
				(*Arr)[T.arrayIndex]->TryGetNumber(Out))
			{
				return Out;
			}
		}
		else if (Leaf->TryGetNumberField(FromUtf8(T.key), Out))
		{
			return Out;
		}
		return Fallback;  // 缺省或为曲线对象：显示元数据中性默认值
	}
	return Fallback;
}

FString UMiyuraRigAsset::BuildEffectivePresetsJson(FString* OutError) const
{
	// [宿主对齐] 与 Blender「应用修改」同一条路：rig 的 set_preset_param 逐项写入（非法值当场拦下），再 export_presets。
	// 实例级扩展字段不进预设（走 InstanceParams -> extParams）。没有覆盖时也经 rig 校验一次，结果写进 PresetsStatus。
	std::vector<MiyuraHost::PresetParamEdit> Edits;
	const std::string Preset = EditPreset.IsNone() ? std::string() : ToUtf8(EditPreset);
	for (const TPair<FString, double>& O : ParamOverrides)
	{
		if (IsInstanceParam(O.Key))
		{
			continue;
		}
		Edits.push_back(MiyuraHost::PresetParamEdit{Preset, ToUtf8(O.Key), {static_cast<float>(O.Value)}});
	}
	std::string Out;
	const MiyuraHost::RigFailure F = MiyuraHost::ApplyPresetParams(ToUtf8(PresetsJson), Edits, Out);
	if (!F.Ok())
	{
		if (OutError)
		{
			*OutError = UTF8_TO_TCHAR(F.Describe().c_str());
		}
		return PresetsJson;  // 原样交给 rig，由它在建模时报告定位明确的错误
	}
	return Edits.empty() ? PresetsJson : FromUtf8(Out);
}

void UMiyuraRigAsset::FillBuildInput(MiyuraHost::BuildInput& In, MiyuraHost::SkinData& OutSkin, std::vector<std::string>& OutSkinBones,
                                     std::vector<std::string>& OutAnimated) const
{
	In = MiyuraHost::BuildInput();
	In.rulesJson = ToUtf8(RulesJson);
	In.presetsJson = ToUtf8(BuildEffectivePresetsJson());
	In.hostPreset = MIYURA_RIG_HOST_PRESET_UE5;
	In.referenceOrigin[0] = ReferenceOrigin.X;
	In.referenceOrigin[1] = ReferenceOrigin.Y;
	In.referenceOrigin[2] = ReferenceOrigin.Z;
	for (const FName& N : ManualChainRoots)
	{
		In.manualAddRoots.push_back(ToUtf8(N));
	}
	for (const FName& N : ExcludedChainRoots)
	{
		In.manualRemoveRoots.push_back(ToUtf8(N));
	}
	for (const FMiyuraChainRuleOverride& O : ChainRuleOverrides)
	{
		In.ruleOverrides.push_back(MiyuraHost::ChainRuleOverride{ToUtf8(O.RootBone), ToUtf8(O.RuleName)});
	}
	for (const FMiyuraColliderDef& C : Colliders)
	{
		MiyuraHost::ColliderDef D;
		D.shape = C.Shape == EMiyuraColliderShape::Capsule ? MIYURA_RIG_SHAPE_CAPSULE : MIYURA_RIG_SHAPE_SPHERE;
		D.boneA = ToUtf8(C.BoneA);
		D.boneB = ToUtf8(C.BoneB);
		D.radius = C.Radius;
		for (int k = 0; k < 3; ++k)
		{
			D.pointA[k] = C.PointA[k];
			D.pointB[k] = C.PointB[k];
		}
		In.colliders.push_back(D);
	}
	MiyuraRigSessionConfig& Cfg = In.session;
	const EMiyuraTimePolicy Policy = Session.TimePolicy == EMiyuraTimePolicy::Default ? EMiyuraTimePolicy::FixedSubstepInterp : Session.TimePolicy;
	Cfg.time_policy = static_cast<uint32>(Policy);
	Cfg.ref_frame_rate_hz = Session.ReferenceFrameRate;
	if (Policy == EMiyuraTimePolicy::FixedSubstepInterp || Policy == EMiyuraTimePolicy::FixedSubstepInterpConstDelay)
	{
		Cfg.max_substeps = static_cast<uint32>(FMath::Clamp(Session.MaxSubsteps, 1, 64));
		Cfg.fixed_step_ref_frames = 1.0f;
		Cfg.max_variable_step_ref_frames = 0.0f;
	}
	else if (Policy == EMiyuraTimePolicy::VariableDirect)
	{
		Cfg.max_substeps = 1u;
		Cfg.fixed_step_ref_frames = 0.0f;
		Cfg.max_variable_step_ref_frames = Session.MaxVariableStepRefFrames;
	}
	if (Debug.bDiagResiduals)
	{
		Cfg.flags |= MIYURA_RIG_SESSION_FLAG_DIAG_RESIDUALS;
	}
	In.arcLengthSampling = Session.bSampleCurvesByArcLength;
	In.autoExcludePreflight = Session.bAutoExcludePreflightOverlaps;

	// ---- 宿主对齐：与 Blender 宿主同口径的建模选项
	In.meshFit.enabled = bMeshFit;
	In.meshFit.taperedLimbs = bMeshFitTapered;
	In.meshFit.radiusMargin = FMath::Clamp(MeshFitMarginMm, 0.0f, 30.0f) * 1.0e-3f;  // 面板毫米 -> rig 权威米（同 Blender）
	for (const FMiyuraWorldColliderDef& W : WorldColliders)
	{
		MiyuraHost::WorldColliderDef D;
		D.bone = ToUtf8(W.Bone);
		switch (W.Shape)
		{
			case EMiyuraWorldColliderShape::Sphere: D.shapeHint = MIYURA_RIG_WORLD_COLLIDER_SPHERE; break;
			case EMiyuraWorldColliderShape::Capsule: D.shapeHint = MIYURA_RIG_WORLD_COLLIDER_CAPSULE; break;
			case EMiyuraWorldColliderShape::Box: D.shapeHint = MIYURA_RIG_WORLD_COLLIDER_BOX; break;
			default: D.shapeHint = MIYURA_RIG_WORLD_COLLIDER_AUTO; break;
		}
		D.layerFlags = W.bSecondaryLayer ? MIYURA_RIG_COLLIDER_LAYER_SECONDARY : 0u;
		D.fallbackRadius = W.FallbackRadius;
		for (int k = 0; k < 3; ++k)
		{
			D.dimensions[k] = W.Dimensions[k];
		}
		CopyMatrix(W.Transform.ToMatrixWithScale(), D.worldMatrix);
		In.worldColliders.push_back(D);
	}
	for (const FMiyuraX4Def& X : X4Prims)
	{
		MiyuraHost::X4PrimDef D;
		D.kind = static_cast<uint32_t>(FMath::Clamp(X.Kind, 1, 4));
		D.boneA = ToUtf8(X.BoneA);
		D.boneB = ToUtf8(X.BoneB);
		D.flags = static_cast<uint32_t>(X.Flags);
		D.radiusA = X.RadiusA;
		D.radiusB = X.RadiusB;
		for (int k = 0; k < 3; ++k)
		{
			D.pointA[k] = X.PointA[k];
			D.pointB[k] = X.PointB[k];
		}
		In.x4Prims.push_back(D);
	}
	// 实例级扩展参数：InstanceParams，加上旧资产误存在 ParamOverrides 里的实例字段（迁移，不进预设 JSON）
	TMap<FString, double> Inst = InstanceParams;
	for (const TPair<FString, double>& O : ParamOverrides)
	{
		if (IsInstanceParam(O.Key) && !Inst.Contains(O.Key))
		{
			Inst.Add(O.Key, O.Value);
		}
	}
	for (const TPair<FString, double>& O : Inst)
	{
		MiyuraHost::ExtParamDef D;
		if (SplitExtName(O.Key, D.extensionId, D.name))
		{
			D.values.push_back(static_cast<float>(O.Value));
			In.extParams.push_back(D);
		}
	}
	for (const FMiyuraExtToggle& T : ExtensionToggles)
	{
		In.extEnabled.push_back({static_cast<uint32_t>(T.ExtensionId), T.bEnabled});
	}
	if (bSkirtX2)
	{
		In.autoX2.push_back(MiyuraHost::AutoX2Def{"skirt"});
	}
	if (bSkirtG10)
	{
		In.autoTargetPresets.push_back("skirt");
	}
	// 构建位与 Blender _fin 同式：固定 HINGE_RELATIVE_TO_REST，其余按开关；地面开启时胶水再叠加 HINGE_YIELD | GROUND_FINAL_CLAMP
	In.buildFlags = MIYURA_RIG_BUILD_HINGE_RELATIVE_TO_REST | (bForceSkirtX9 ? 0u : MIYURA_RIG_BUILD_DISABLE_AUTO_X9) |
		(bHingeYield ? MIYURA_RIG_BUILD_HINGE_YIELD : 0u) | (bSegDimless ? MIYURA_RIG_BUILD_SEG_CAPSULE_DIMLESS : 0u) |
		static_cast<uint32_t>(Debug.ExtraBuildFlags);
	In.selectFlags = (bIgnoreMasks ? MIYURA_RIG_SELECT_IGNORE_MASKS : 0u) | static_cast<uint32_t>(Debug.ExtraSelectFlags);
	In.profileVersion = static_cast<uint32_t>(Debug.ProfileVersion);
	In.hasWorldUp = bDeclareWorldUp;
	In.worldUp[0] = static_cast<float>(WorldUp.X);
	In.worldUp[1] = static_cast<float>(WorldUp.Y);
	In.worldUp[2] = static_cast<float>(WorldUp.Z);
	In.assetText = ToUtf8(AssetText);
	In.assetImportFlags = bAllowRestMismatch ? MIYURA_RIG_ASSET_IMPORT_ALLOW_REST_MISMATCH : 0u;
	In.hasGround = bGround;
	In.groundPoint[0] = 0.0;
	In.groundPoint[1] = 0.0;
	In.groundPoint[2] = GroundHeight;
	In.groundNormal[0] = 0.0;
	In.groundNormal[1] = 0.0;
	In.groundNormal[2] = 1.0;
	In.groundMargin = GroundMargin;
	In.candidateMode = CandidateMode == EMiyuraCandidateMode::Suggest ? MiyuraHost::CandidateMode::Suggest : MiyuraHost::CandidateMode::NamingRules;
	for (const FMiyuraChainOverride& O : ChainOverrides)
	{
		MiyuraHost::ChainOverrideDef D;
		D.rootBone = ToUtf8(O.RootBone);
		D.ruleName = ToUtf8(O.RuleName);
		D.presetName = ToUtf8(O.PresetName);
		D.collisionEnabled = O.Collision == EMiyuraChainCollision::Keep ? -1 : (O.Collision == EMiyuraChainCollision::On ? 1 : 0);
		D.hasFilter = O.bOverrideFilter;
		D.group = static_cast<uint32_t>(O.Group);
		D.ignoreMask = static_cast<uint32_t>(O.IgnoreMask);
		D.targetRoot = ToUtf8(O.TargetRoot);
		D.referenceBone = ToUtf8(O.ReferenceBone);
		for (const FMiyuraCompanionDef& C : O.Companions)
		{
			D.companions.push_back(MiyuraHost::CompanionDef{static_cast<uint32_t>(C.Node), ToUtf8(C.CompanionRoot), static_cast<uint32_t>(C.CompanionNode)});
		}
		for (const FMiyuraOrientRefDef& R : O.OrientRefs)
		{
			MiyuraHost::OrientRefDef OD;
			OD.node = static_cast<uint32_t>(R.Node);
			const FMiyuraOrientTarget* T5[5] = {&R.N, &R.U, &R.D, &R.L, &R.R};
			for (int k = 0; k < 5; ++k)
			{
				OD.t[k] = MiyuraHost::OrientTargetDef{ToUtf8(T5[k]->ChainRoot), static_cast<uint32_t>(T5[k]->Node), T5[k]->bTerminal};
			}
			D.orientRefs.push_back(OD);
		}
		D.contain = O.bContainment;
		D.containFlags = O.bContainmentCapsule ? MIYURA_RIG_X4_CONTAIN_CAPSULE : 0u;
		D.containMargin = O.ContainmentMarginM;
		for (const FMiyuraNodeMaskDef& M : O.NodeMasks)
		{
			D.nodeMasks.push_back(MiyuraHost::NodeMaskDef{static_cast<uint32_t>(M.Collider), static_cast<uint64_t>(M.Mask)});
		}
		In.chainOverrides.push_back(D);
	}
	for (const FMiyuraX2Link& L : X2Links)
	{
		In.x2Links.push_back(MiyuraHost::X2LinkDef{ToUtf8(L.RootA), ToUtf8(L.RootB), static_cast<uint32_t>(L.FirstDepth),
		                                           static_cast<uint32_t>(L.PairCount), L.Stiffness, L.MaxStretchRatio});
	}
	In.deferredWarmup = static_cast<uint32_t>(Debug.DeferredWarmup);
	In.chainFrameFlags = static_cast<uint32_t>(Debug.ChainFrameFlags);
	In.moveCancelOverride = Debug.MoveCancelOverride;
	In.nodeForce[0] = static_cast<float>(Debug.NodeForce.X);
	In.nodeForce[1] = static_cast<float>(Debug.NodeForce.Y);
	In.nodeForce[2] = static_cast<float>(Debug.NodeForce.Z);

	// 编辑期缓存
	OutSkin = MiyuraHost::SkinData();
	OutSkinBones.clear();
	OutAnimated.clear();
	for (const FName& N : SkinBoneNames)
	{
		OutSkinBones.push_back(ToUtf8(N));
	}
	if (SkinPositions.Num() > 0 && SkinWeightOffsets.Num() == SkinPositions.Num() + 1 && SkinWeightBones.Num() == SkinWeights.Num())
	{
		OutSkin.positions.reserve(static_cast<size_t>(SkinPositions.Num()) * 3u);
		for (const FVector& P : SkinPositions)
		{
			OutSkin.positions.push_back(P.X);
			OutSkin.positions.push_back(P.Y);
			OutSkin.positions.push_back(P.Z);
		}
		for (int32 V : SkinWeightOffsets)
		{
			OutSkin.weightOffsets.push_back(static_cast<uint32_t>(V));
		}
		for (int32 B : SkinWeightBones)
		{
			OutSkin.weightBones.push_back(static_cast<uint32_t>(B));
		}
		OutSkin.weights.assign(SkinWeights.GetData(), SkinWeights.GetData() + SkinWeights.Num());
		for (int32 M : SkinMeshIds)
		{
			OutSkin.meshIds.push_back(static_cast<uint32_t>(M));
		}
		if (OutSkin.meshIds.size() != static_cast<size_t>(SkinPositions.Num()))
		{
			OutSkin.meshIds.clear();
		}
	}
	for (const FName& N : AnimatedBones)
	{
		OutAnimated.push_back(ToUtf8(N));
	}
}

bool UMiyuraRigAsset::ApplySourceFlags(MiyuraHost::SkeletonData& Sk, const std::vector<std::string>& SkinBones, const MiyuraHost::SkinData& Skin,
                                       const std::vector<std::string>& Animated)
{
	const size_t N = Sk.names.size();
	if (Sk.flags.size() != N)
	{
		Sk.flags.assign(N, 0u);
	}
	if (!Animated.empty())
	{
		std::unordered_map<std::string, size_t> ByName;
		for (size_t i = 0; i < N; ++i)
		{
			ByName.emplace(Sk.names[i], i);
		}
		for (const std::string& A : Animated)
		{
			auto It = ByName.find(A);
			if (It != ByName.end())
			{
				Sk.flags[It->second] |= MIYURA_RIG_BONE_HAS_ANIMATION;
			}
		}
	}
	// 蒙皮骨序须与骨架一致（同一参考骨架）；否则不交给 rig（与 Blender 一样不做骨名重映射以外的推断）
	if (Skin.VertexCount() == 0 || SkinBones != Sk.names)
	{
		return false;
	}
	for (uint32_t B : Skin.weightBones)
	{
		if (B < N)
		{
			Sk.flags[B] |= MIYURA_RIG_BONE_IS_DEFORM;
		}
	}
	return true;
}

FMiyuraSnapshotPtr UMiyuraRigAsset::GetSnapshot() const
{
	FScopeLock Lock(&SnapshotLock);
	return Snapshot;
}

void UMiyuraRigAsset::RefreshSnapshot(bool bTopologyChanged)
{
	// 只在游戏线程上调用：读取 UPROPERTY，生成不可变快照后在锁内换指针
	if (bTopologyChanged)
	{
		++TopologyRev;
	}
	++ParamRev;

	TSharedRef<FMiyuraAssetSnapshot, ESPMode::ThreadSafe> Snap = MakeShared<FMiyuraAssetSnapshot, ESPMode::ThreadSafe>();
	Snap->TopologyRevision = TopologyRev;
	Snap->ParamRevision = ParamRev;
	FillBuildInput(Snap->Input, Snap->Skin, Snap->SkinBones, Snap->AnimatedBones);
	// 预设检查：rig 拒收时 Details 给出“用插件默认重置”
	FString Err;
	BuildEffectivePresetsJson(&Err);
	PresetsStatus = Err;

	{
		FScopeLock Lock(&SnapshotLock);
		Snapshot = Snap;
	}
	SnapshotSerial.Increment();
}
