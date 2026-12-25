// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "MiyuraRigAsset.h"

#include "AnimationRuntime.h"
#include "Engine/Engine.h"
#include "Dom/JsonObject.h"
#include "Dom/JsonValue.h"
#include "Interfaces/IPluginManager.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Misc/ScopeLock.h"
#include "Policies/CondensedJsonPrintPolicy.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "Serialization/JsonWriter.h"
#if WITH_EDITOR
#include "Animation/AnimData/IAnimationDataModel.h"
#include "Animation/Skeleton.h"
#include "Rendering/SkeletalMeshLODModel.h"
#include "Rendering/SkeletalMeshModel.h"
#endif

#include <unordered_map>

DEFINE_LOG_CATEGORY_STATIC(LogMiyuraAsset, Log, All);

namespace
{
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

	/** A `.miyura` document ("schema": "miyura.asset/N") versus a presets document: by extension or by the text head */
	bool LooksLikeMiyuraAsset(const FString& Path, const FString& Text)
	{
		return FPaths::GetExtension(Path).Equals(TEXT("miyura"), ESearchCase::IgnoreCase) || Text.Left(512).Contains(TEXT("\"miyura.asset/"));
	}

	const TCHAR* FabricName(EMiyuraFabricTier Tier)
	{
		switch (Tier)
		{
			case EMiyuraFabricTier::SilkChiffon: return TEXT("silk_chiffon");
			case EMiyuraFabricTier::DenimWool: return TEXT("denim_wool");
			case EMiyuraFabricTier::LeatherArmor: return TEXT("leather_armor");
			default: return TEXT("cotton_linen");
		}
	}

	/** Bone names of a `.miyura` document in document order (the session's skeleton order in asset mode) */
	void ReadAssetBoneNames(const FString& Text, std::vector<std::string>& Out)
	{
		Out.clear();
		TSharedPtr<FJsonObject> Root = ParseObject(Text);
		const TArray<TSharedPtr<FJsonValue>>* Bones = nullptr;
		if (!Root.IsValid() || !Root->TryGetArrayField(TEXT("bones"), Bones) || !Bones)
		{
			return;
		}
		for (const TSharedPtr<FJsonValue>& V : *Bones)
		{
			TSharedPtr<FJsonObject> B = V.IsValid() ? V->AsObject() : nullptr;
			FString Name;
			if (B.IsValid() && B->TryGetStringField(TEXT("name"), Name))
			{
				Out.push_back(ToUtf8(Name));
			}
		}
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
		// A new asset carries the shipped schema v2 texts so it is self-contained
		if (RulesJson.IsEmpty())
		{
			LoadPluginDefaultText(TEXT("naming_rules.json"), RulesJson);
		}
		if (PresetsJson.IsEmpty())
		{
			LoadPluginDefaultText(TEXT("default_presets.json"), PresetsJson);
		}
		RefreshExtensionList();
		// A freshly created asset never gets PostLoad: build the first snapshot here
		RefreshSnapshot();
	}
}

void UMiyuraRigAsset::PostLoad()
{
	Super::PostLoad();
	RefreshExtensionList();
	// 0.1.1 texts are only reported here; the snapshot build refuses them until the user migrates
	// TODO: 0.1.1 properties that 0.1.2 removed are skipped by tagged serialization before PostLoad, so they are not mapped
	// to the declarations (the migration report and the README name them for review); mapping needs a custom Serialize.
	LegacyStatus = DetectLegacy();
	if (!LegacyStatus.IsEmpty())
	{
		UE_LOG(LogMiyuraAsset, Warning, TEXT("Miyura: '%s' holds 0.1.1 data (%s); run Migrate Legacy Data"), *GetPathName(), *LegacyStatus);
	}
	RefreshSnapshot();
}

namespace
{
	int32 DocSchemaVersion(const FString& Text)
	{
		TSharedPtr<FJsonObject> Obj;
		const TSharedRef<TJsonReader<TCHAR>> R = TJsonReaderFactory<TCHAR>::Create(Text);
		int32 V = 0;
		return FJsonSerializer::Deserialize(R, Obj) && Obj.IsValid() && Obj->TryGetNumberField(TEXT("schema_version"), V) ? V : 0;
	}
}

FString UMiyuraRigAsset::DetectLegacy() const
{
	TArray<FString> Found;
	if (!RulesJson.IsEmpty() && DocSchemaVersion(RulesJson) == 1)
	{
		Found.Add(TEXT("rules"));
	}
	if (!PresetsJson.IsEmpty() && DocSchemaVersion(PresetsJson) == 1)
	{
		Found.Add(TEXT("presets"));
	}
	if (!AssetText.IsEmpty() && MiyuraHost::AssetSchemaVersion(ToUtf8(AssetText)) == 1u)
	{
		Found.Add(TEXT("asset"));
	}
	return FString::Join(Found, TEXT(", "));
}

void UMiyuraRigAsset::RefreshExtensionList()
{
	TArray<FMiyuraExtensionSetting> Old = Extensions;
	Extensions.Reset();
	for (const MiyuraHost::ExtensionDescriptor& D : MiyuraHost::LibraryExtensions())
	{
		if (!D.implemented)
		{
			continue;
		}
		FMiyuraExtensionSetting E;
		E.Key = FName(UTF8_TO_TCHAR(D.key.c_str()));
		E.Id = static_cast<int32>(D.id);
		E.Info = FString::Printf(TEXT("id %u, version %u, rule %u, new projects %s"), D.id, D.version, D.ruleVersion,
		                         D.defaultMode == MIYURA_RIG_EXT_MODE_ON ? TEXT("on") : TEXT("off"));
		for (const FMiyuraExtensionSetting& O : Old)
		{
			if (O.Key == E.Key)
			{
				E.Mode = O.Mode;
			}
		}
		Extensions.Add(E);
	}
}

#if WITH_EDITOR
void UMiyuraRigAsset::PostEditChangeProperty(FPropertyChangedEvent& PropertyChangedEvent)
{
	Super::PostEditChangeProperty(PropertyChangedEvent);
	if (PropertyChangedEvent.GetMemberPropertyName() == GET_MEMBER_NAME_CHECKED(UMiyuraRigAsset, Feel))
	{
		WriteFeel();
	}
	RefreshSnapshot();
	const FName Prop = PropertyChangedEvent.GetPropertyName();
	if (Prop == GET_MEMBER_NAME_CHECKED(UMiyuraRigAsset, AssetText) || Prop == GET_MEMBER_NAME_CHECKED(UMiyuraRigAsset, SourceMesh))
	{
		UpdateAssetInfo();
	}
	if (Prop == GET_MEMBER_NAME_CHECKED(UMiyuraRigAsset, AssetText) || Prop == GET_MEMBER_NAME_CHECKED(UMiyuraRigAsset, RulesJson) ||
	    Prop == GET_MEMBER_NAME_CHECKED(UMiyuraRigAsset, PresetsJson))
	{
		LegacyStatus = DetectLegacy();
	}
}

void UMiyuraRigAsset::MigrateLegacyData()
{
	const FString Found = DetectLegacy();
	if (Found.IsEmpty())
	{
		LegacyStatus.Empty();
		UE_LOG(LogMiyuraAsset, Log, TEXT("Miyura: no 0.1.1 data to migrate"));
		return;
	}
	TArray<FString> Reports;
	TArray<FString> Failed;
	auto Doc = [&](FString& Text, FString& Keep, bool bRules) {
		const MiyuraHost::Migration M = MiyuraHost::MigrateDocument(ToUtf8(Text), bRules);
		Reports.Add(FromUtf8(M.report));
		if (!M.failure.Ok())
		{
			Failed.Add(FString::Printf(TEXT("%s: %s"), bRules ? TEXT("rules") : TEXT("presets"), UTF8_TO_TCHAR(M.failure.Describe().c_str())));
			return;
		}
		Keep = Text;
		Text = FromUtf8(M.text);
	};
	Modify();
	if (!RulesJson.IsEmpty() && DocSchemaVersion(RulesJson) == 1)
	{
		Doc(RulesJson, LegacyRulesJson, true);
	}
	if (!PresetsJson.IsEmpty() && DocSchemaVersion(PresetsJson) == 1)
	{
		Doc(PresetsJson, LegacyPresetsJson, false);
	}
	if (!AssetText.IsEmpty() && MiyuraHost::AssetSchemaVersion(ToUtf8(AssetText)) == 1u)
	{
		USkeletalMesh* Mesh = SourceMesh.LoadSynchronous();
		if (!Mesh)
		{
			Failed.Add(TEXT("asset: SourceMesh is not set (the migration rebuilds the chains on its skeleton)"));
		}
		else
		{
			MiyuraHost::SkeletonData Sk;
			MiyuraMakeSkeletonData(Mesh->GetRefSkeleton(), Sk);
			MiyuraHost::BuildInput In;
			MiyuraHost::SkinData Skin;
			std::vector<std::string> SkinBones, Animated;
			FillBuildInput(In, Skin, SkinBones, Animated);
			In.skeleton = &Sk;
			MiyuraHost::RigRuntime Rt;
			const MiyuraHost::Migration M = Rt.MigrateAsset(In, ToUtf8(AssetText));
			Reports.Add(FromUtf8(M.report));
			if (!M.failure.Ok())
			{
				Failed.Add(FString::Printf(TEXT("asset: %s"), UTF8_TO_TCHAR(M.failure.Describe().c_str())));
			}
			else
			{
				LegacyAssetText = AssetText;
				AssetText = FromUtf8(M.text);
			}
		}
	}
	// 0.1.1 properties this version removed never reach PostLoad (tagged serialization skips them): name them for review
	Reports.Add(TEXT("UE: 0.1.1 asset properties removed in 0.1.2 are not migrated; check and set again in Host, Manual, Colliders, ")
	            TEXT("Session, Extensions, Files: TimePolicy, ReferenceFrameRate, MaxVariableStepRefFrames, bSampleCurvesByArcLength, ")
	            TEXT("bAutoExcludePreflightOverlaps, HostPreset, EditPreset, ParamOverrides, ChainRuleOverrides, CandidateMode, Colliders, ")
	            TEXT("MeshFitMarginMm, bMeshFitTapered, bIgnoreMasks, WorldColliders, X4Prims, bSkirtX2, bSkirtG10, bForceSkirtX9, ")
	            TEXT("bHingeYield, bSegDimless, bDeclareWorldUp, ExtensionToggles, InstanceParams, Debug, bAllowRestMismatch, SkinMeshIds, ")
	            TEXT("bExportHexF32, bExportNoSources"));
	MigrationReport = FString::Join(Reports, TEXT("\n"));
	LegacyStatus = DetectLegacy();
	if (!Failed.IsEmpty())
	{
		LegacyStatus += FString::Printf(TEXT(" (migration failed: %s)"), *FString::Join(Failed, TEXT("; ")));
		UE_LOG(LogMiyuraAsset, Warning, TEXT("Miyura: migration of %s: %s"), *Found, *FString::Join(Failed, TEXT("; ")));
	}
	else
	{
		UE_LOG(LogMiyuraAsset, Log, TEXT("Miyura: migrated %s; originals kept in the Legacy fields"), *Found);
	}
	RefreshSnapshot();
	UpdateAssetInfo();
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
		AssetText = Text;
		RefreshSnapshot();
		UpdateAssetInfo();
	}
	else
	{
		PresetsJson = Text;
		RefreshSnapshot();
	}
	LegacyStatus = DetectLegacy();
}

void UMiyuraRigAsset::ExportPresetsToFile()
{
	if (!FFileHelper::SaveStringToFile(PresetsJson, *ExportFile.FilePath, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM))
	{
		UE_LOG(LogMiyuraAsset, Warning, TEXT("Miyura: failed to write '%s'"), *ExportFile.FilePath);
	}
}

void UMiyuraRigAsset::ExportMiyuraAsset()
{
	MiyuraHost::RigRuntime Rt;
	MiyuraHost::SkeletonData Sk;
	MiyuraHost::SkinData Skin;
	FString Err;
	if (!BuildEditorRuntime(Rt, Sk, Skin, Err))
	{
		UE_LOG(LogMiyuraAsset, Warning, TEXT("Miyura: export failed, build: %s"), *Err);
		return;
	}
	std::string Text;
	const uint32 Flags = (bExportFullAsset ? MIYURA_RIG_ASSET_EXPORT_FULL : 0u) | (bExportHexFloats ? MIYURA_RIG_ASSET_EXPORT_HEX_F32 : 0u);
	const MiyuraHost::Failure F = Rt.ExportAsset(Text, Flags);
	if (!F.Ok())
	{
		UE_LOG(LogMiyuraAsset, Warning, TEXT("Miyura: export failed: %s"), UTF8_TO_TCHAR(F.Describe().c_str()));
		return;
	}
	TArray<uint8> Bytes;
	Bytes.Append(reinterpret_cast<const uint8*>(Text.data()), static_cast<int32>(Text.size()));
	if (!FFileHelper::SaveArrayToFile(Bytes, *ExportFile.FilePath))
	{
		UE_LOG(LogMiyuraAsset, Warning, TEXT("Miyura: failed to write '%s'"), *ExportFile.FilePath);
		return;
	}
	UE_LOG(LogMiyuraAsset, Log, TEXT("Miyura: exported %d bytes to '%s'"), Bytes.Num(), *ExportFile.FilePath);
}

void UMiyuraRigAsset::ClearAssetText()
{
	Modify();
	AssetText.Empty();
	AssetInfo.Empty();
	RefreshSnapshot();
}

namespace
{
	FName NameOf(const MiyuraHost::SkeletonData& Sk, int32 Bone)
	{
		return Bone >= 0 && static_cast<size_t>(Bone) < Sk.names.size() ? FName(UTF8_TO_TCHAR(Sk.names[static_cast<size_t>(Bone)].c_str())) : NAME_None;
	}
}

void UMiyuraRigAsset::DisableCollidersMatching(int32 ZoneMask)
{
	MiyuraHost::RigRuntime Rt;
	MiyuraHost::SkeletonData Sk;
	MiyuraHost::SkinData Skin;
	FString Err;
	if (!BuildEditorRuntime(Rt, Sk, Skin, Err))
	{
		UE_LOG(LogMiyuraAsset, Warning, TEXT("Miyura: build failed: %s"), *Err);
		return;
	}
	Modify();
	for (const MiyuraRigDiagCollider& C : Rt.DiagColliders())
	{
		if (C.source_kind != MIYURA_RIG_COLLIDER_SOURCE_SKIN_FIT && C.source_kind != MIYURA_RIG_COLLIDER_SOURCE_BONE_FIT)
		{
			continue;  // native primitives are removed from Native Colliders instead
		}
		if (ZoneMask != 0 && (static_cast<int32>(C.zone_layer_mask) & ZoneMask) == 0)
		{
			continue;
		}
		const FName A = NameOf(Sk, C.bone_a), B = NameOf(Sk, C.bone_b);
		FMiyuraColliderOverride* O = ColliderOverrides.FindByPredicate([&](const FMiyuraColliderOverride& X)
		{
			return X.BoneA == A && X.BoneB == B && X.Zones == static_cast<int32>(C.zone_layer_mask);
		});
		if (!O)
		{
			O = &ColliderOverrides.AddDefaulted_GetRef();
			O->BoneA = A;
			O->BoneB = B;
			O->Zones = static_cast<int32>(C.zone_layer_mask);
		}
		O->bDisabled = true;
	}
	RefreshSnapshot();
}

void UMiyuraRigAsset::DisableAllColliders()
{
	DisableCollidersMatching(0);
}

void UMiyuraRigAsset::DisableCollidersInZones()
{
	if (ZonesToDisable != 0)
	{
		DisableCollidersMatching(ZonesToDisable);
	}
}

void UMiyuraRigAsset::RestoreAllColliders()
{
	Modify();
	ColliderOverrides.Reset();
	RefreshSnapshot();
}

void UMiyuraRigAsset::SuggestReferenceBones()
{
	MiyuraHost::RigRuntime Rt;
	MiyuraHost::SkeletonData Sk;
	MiyuraHost::SkinData Skin;
	FString Err;
	if (!BuildEditorRuntime(Rt, Sk, Skin, Err))
	{
		UE_LOG(LogMiyuraAsset, Warning, TEXT("Miyura: build failed: %s"), *Err);
		return;
	}
	const std::vector<int32_t> Refs = Rt.SuggestedReferenceBones();
	TArray<FMiyuraReferenceBone> Before = ReferenceBones;
	Modify();
	ReferenceBones.Reset();
	for (size_t c = 0; c < Refs.size(); ++c)
	{
		if (Refs[c] >= 0)
		{
			FMiyuraReferenceBone& R = ReferenceBones.AddDefaulted_GetRef();
			R.RootBone = FName(UTF8_TO_TCHAR(Rt.ChainRoot(static_cast<uint32_t>(c)).c_str()));
			R.ReferenceBone = NameOf(Sk, Refs[c]);
		}
	}
	RefreshSnapshot();
	// the rig only takes a reference bone on a chain whose preset has x5.blend_weight above 0: keep the old list otherwise
	MiyuraHost::RigRuntime Check;
	if (!BuildEditorRuntime(Check, Sk, Skin, Err))
	{
		UE_LOG(LogMiyuraAsset, Warning, TEXT("Miyura: suggested reference bones not taken: %s"), *Err);
		DiagnosticsText = FString::Printf(TEXT("suggested reference bones not taken: %s"), *Err);
		ReferenceBones = Before;
		RefreshSnapshot();
	}
}

void UMiyuraRigAsset::SuggestX2Links()
{
	MiyuraHost::RigRuntime Rt;
	MiyuraHost::SkeletonData Sk;
	MiyuraHost::SkinData Skin;
	FString Err;
	if (!BuildEditorRuntime(Rt, Sk, Skin, Err))
	{
		UE_LOG(LogMiyuraAsset, Warning, TEXT("Miyura: build failed: %s"), *Err);
		return;
	}
	Modify();
	X2Links.Reset();
	for (const MiyuraRigX2Link& L : Rt.SuggestedX2Links())
	{
		FMiyuraX2Link& X = X2Links.AddDefaulted_GetRef();
		X.RootA = FName(UTF8_TO_TCHAR(Rt.ChainRoot(L.chain_a).c_str()));
		X.RootB = FName(UTF8_TO_TCHAR(Rt.ChainRoot(L.chain_b).c_str()));
		X.FirstDepth = static_cast<int32>(L.first_depth);
		X.PairCount = static_cast<int32>(L.pair_count);
		X.Stiffness = L.stiffness;
		X.MaxStretchRatio = L.max_stretch_ratio;
	}
	RefreshSnapshot();
}

void UMiyuraRigAsset::ResetExtensionsToAutomatic()
{
	Modify();
	for (FMiyuraExtensionSetting& E : Extensions)
	{
		E.Mode = EMiyuraExtensionMode::Inherit;
	}
	ExtensionFields.Reset();
	ReferenceBones.Reset();
	X2Links.Reset();
	NominalFrameDt = 0.0f;
	RefreshSnapshot();
}

void UMiyuraRigAsset::ResetSessionToLibraryDefaults()
{
	MiyuraRigSessionConfig C;
	miyura_rig_session_config_default(&C);
	Modify();
	Session.Policy = static_cast<EMiyuraTimePolicy>(FMath::Clamp(static_cast<int32>(C.time_policy), 0, 2));
	Session.MaxSubsteps = static_cast<int32>(C.max_substeps);
	Session.MaxDtClamp = C.max_dt_clamp;
	Session.RootLinearInertiaScale = C.root_linear_inertia_scale;
	Session.RootAngularInertiaScale = C.root_angular_inertia_scale;
	Session.WarmupSteps = static_cast<int32>(C.initial_warmup_steps);
	RefreshSnapshot();
}

#if WITH_EDITORONLY_DATA
namespace
{
	// Numbers stay the text they were, so writing a slider leaves the rest of the document as it is
	TSharedPtr<FJsonObject> ParsePresets(const FString& Text)
	{
		TSharedPtr<FJsonObject> Root;
		const TSharedRef<TJsonReader<TCHAR>> Reader = TJsonReaderFactory<TCHAR>::Create(Text);
		return FJsonSerializer::Deserialize(Reader, Root, FJsonSerializer::EFlags::StoreNumbersAsStrings) ? Root : nullptr;
	}

	/** (name, object) of every preset a chain solver runs, in document order */
	TArray<TPair<FName, TSharedPtr<FJsonObject>>> ChainPresets(const TSharedPtr<FJsonObject>& Root)
	{
		TArray<TPair<FName, TSharedPtr<FJsonObject>>> Out;
		const TArray<TSharedPtr<FJsonValue>>* List = nullptr;
		if (Root.IsValid() && Root->TryGetArrayField(TEXT("presets"), List) && List)
		{
			for (const TSharedPtr<FJsonValue>& V : *List)
			{
				const TSharedPtr<FJsonObject> P = V.IsValid() ? V->AsObject() : nullptr;
				FString Name, Kind;
				if (P.IsValid() && P->TryGetStringField(TEXT("name"), Name) && P->TryGetStringField(TEXT("solver_kind"), Kind) &&
				    Kind.StartsWith(TEXT("chain.")))
				{
					Out.Emplace(FName(*Name), P);
				}
			}
		}
		return Out;
	}

	struct FFeelKey
	{
		const TCHAR* Object;
		const TCHAR* Key;
		double MiyuraHost::FeelFields::*Member;
	};
	const FFeelKey GFeelKeys[] = {
		{TEXT("chain"), TEXT("stiffness_rate"), &MiyuraHost::FeelFields::stiffness},
		{TEXT("chain"), TEXT("damping_rate"), &MiyuraHost::FeelFields::damping},
		{TEXT("chain"), TEXT("gravity_scale"), &MiyuraHost::FeelFields::gravity},
		{TEXT("chain"), TEXT("root_linear_inertia_scale"), &MiyuraHost::FeelFields::inertia},
		{TEXT("nodes"), TEXT("cone_limit_rad"), &MiyuraHost::FeelFields::cone},
		{TEXT("chain"), TEXT("angle_limit_softness"), &MiyuraHost::FeelFields::softness},
	};

	MiyuraHost::FeelFields FeelFieldsOf(const FJsonObject& Preset)
	{
		MiyuraHost::FeelFields F;
		for (const FFeelKey& K : GFeelKeys)
		{
			const TSharedPtr<FJsonObject>* Obj = nullptr;
			if (!Preset.TryGetObjectField(K.Object, Obj) || !Obj || !(*Obj)->HasField(K.Key))
			{
				continue;
			}
			double V = 0.0;
			F.*K.Member = (*Obj)->TryGetNumberField(K.Key, V) ? V : -1.0;  // -1: a cone per direction or along the chain
		}
		return F;
	}

	TSharedRef<FJsonObject> SubObject(FJsonObject& Preset, const TCHAR* Key)
	{
		const TSharedPtr<FJsonObject>* Obj = nullptr;
		if (Preset.TryGetObjectField(Key, Obj) && Obj)
		{
			return Obj->ToSharedRef();
		}
		const TSharedRef<FJsonObject> New = MakeShared<FJsonObject>();
		Preset.SetObjectField(Key, New);
		return New;
	}

	/** The fields that changed, written into the preset */
	bool PutFeelFields(FJsonObject& Preset, const MiyuraHost::FeelFields& Old, const MiyuraHost::FeelFields& New)
	{
		bool bChanged = false;
		for (const FFeelKey& K : GFeelKeys)
		{
			if (New.*K.Member == Old.*K.Member)
			{
				continue;
			}
			bChanged = true;
			if (K.Member == &MiyuraHost::FeelFields::cone && New.cone <= 0.0)
			{
				SubObject(Preset, K.Object)->RemoveField(K.Key);  // no limit
			}
			else
			{
				SubObject(Preset, K.Object)->SetField(K.Key, MakeShared<FJsonValueNumberString>(FString::Printf(TEXT("%.6g"), New.*K.Member)));
			}
		}
		return bChanged;
	}

	FString PresetsText(const TSharedPtr<FJsonObject>& Root)
	{
		FString Out;
		const TSharedRef<TJsonWriter<TCHAR>> Writer = TJsonWriterFactory<TCHAR>::Create(&Out);
		return FJsonSerializer::Serialize(Root.ToSharedRef(), Writer) ? Out : FString();
	}
}

const TMap<FName, MiyuraHost::FeelFields>& UMiyuraRigAsset::ShippedFeel()
{
	static const TMap<FName, MiyuraHost::FeelFields> Shipped = []()
	{
		TMap<FName, MiyuraHost::FeelFields> Out;
		FString Text;
		if (LoadPluginDefaultText(TEXT("default_presets.json"), Text))
		{
			for (const TPair<FName, TSharedPtr<FJsonObject>>& P : ChainPresets(ParsePresets(Text)))
			{
				Out.Add(P.Key, FeelFieldsOf(*P.Value));
			}
		}
		return Out;
	}();
	return Shipped;
}

void UMiyuraRigAsset::ReadFeel()
{
	const TArray<TPair<FName, TSharedPtr<FJsonObject>>> Presets = ChainPresets(ParsePresets(PresetsJson));
	// in place: the details panel holds on to the elements while a slider is dragged
	bool bLayout = Feel.Num() != Presets.Num();
	Feel.SetNum(Presets.Num());
	for (int32 i = 0; i < Presets.Num(); ++i)
	{
		const MiyuraHost::FeelFields Fields = FeelFieldsOf(*Presets[i].Value);
		const MiyuraHost::FeelSliders S = MiyuraHost::SlidersOf(Fields);
		FMiyuraFeel& F = Feel[i];
		bLayout |= F.Preset != Presets[i].Key;
		F.Preset = Presets[i].Key;
		Presets[i].Value->TryGetStringField(TEXT("label"), F.Label);
		F.Soft = static_cast<float>(S.soft);
		F.Settle = static_cast<float>(S.settle);
		F.Float = static_cast<float>(S.floaty);
		F.SwingLimit = static_cast<EMiyuraSwing>(S.swing);
		F.Custom = static_cast<uint8>((S.customSoft ? 1 : 0) | (S.customSettle ? 2 : 0) | (S.customFloat ? 4 : 0) | (S.customSwing ? 8 : 0));
		F.Changed = 0;
		if (const MiyuraHost::FeelFields* D = ShippedFeel().Find(F.Preset))
		{
			for (int32 k = 0; k < 4; ++k)
			{
				F.Changed |= MiyuraHost::SameFeel(Fields, *D, k) ? 0 : static_cast<uint8>(1 << k);
			}
		}
	}
	if (bLayout)
	{
		OnFeelLayoutChanged.Broadcast();
	}
}

void UMiyuraRigAsset::WriteFeel()
{
	const TSharedPtr<FJsonObject> Root = ParsePresets(PresetsJson);
	bool bChanged = false;
	for (const TPair<FName, TSharedPtr<FJsonObject>>& P : ChainPresets(Root))
	{
		const FMiyuraFeel* F = Feel.FindByPredicate([&P](const FMiyuraFeel& X) { return X.Preset == P.Key; });
		if (!F)
		{
			continue;
		}
		const MiyuraHost::FeelFields Old = FeelFieldsOf(*P.Value);
		const MiyuraHost::FeelSliders Was = MiyuraHost::SlidersOf(Old);
		MiyuraHost::FeelFields New = Old;
		auto Moved = [](float Now, double Before) { return FMath::Abs(static_cast<double>(Now) - Before) > 1.0e-6; };
		if (Moved(F->Soft, Was.soft)) MiyuraHost::SetFeelSoft(New, F->Soft);
		if (Moved(F->Settle, Was.settle)) MiyuraHost::SetFeelSettle(New, F->Settle);
		if (Moved(F->Float, Was.floaty)) MiyuraHost::SetFeelFloat(New, F->Float);
		if (static_cast<int32>(F->SwingLimit) != Was.swing) MiyuraHost::SetFeelSwing(New, static_cast<int32>(F->SwingLimit));
		bChanged |= PutFeelFields(*P.Value, Old, New);
	}
	const FString Text = bChanged ? PresetsText(Root) : FString();
	if (!Text.IsEmpty())
	{
		PresetsJson = Text;
	}
}
#endif

#if WITH_EDITOR
void UMiyuraRigAsset::ResetFeel()
{
	FString Shipped;
	if (!LoadPluginDefaultText(TEXT("default_presets.json"), Shipped))
	{
		return;
	}
	const TSharedPtr<FJsonObject> Root = ParsePresets(PresetsJson);
	const TArray<TPair<FName, TSharedPtr<FJsonObject>>> Defaults = ChainPresets(ParsePresets(Shipped));
	for (const TPair<FName, TSharedPtr<FJsonObject>>& P : ChainPresets(Root))
	{
		const TPair<FName, TSharedPtr<FJsonObject>>* D = Defaults.FindByPredicate([&P](const auto& X) { return X.Key == P.Key; });
		if (!D)
		{
			continue;
		}
		for (const FFeelKey& K : GFeelKeys)
		{
			const TSharedPtr<FJsonValue> V = SubObject(*D->Value, K.Object)->TryGetField(K.Key);
			const TSharedRef<FJsonObject> To = SubObject(*P.Value, K.Object);
			if (V.IsValid())
			{
				To->SetField(K.Key, V);
			}
			else
			{
				To->RemoveField(K.Key);
			}
		}
	}
	const FString Text = Root.IsValid() ? PresetsText(Root) : FString();
	if (!Text.IsEmpty())
	{
		Modify();
		PresetsJson = Text;
		RefreshSnapshot();
	}
}

void UMiyuraRigAsset::ResetFeelSlider(FName Preset, int32 Slider)
{
	const MiyuraHost::FeelFields* D = ShippedFeel().Find(Preset);
	const TSharedPtr<FJsonObject> Root = ParsePresets(PresetsJson);
	bool bChanged = false;
	for (const TPair<FName, TSharedPtr<FJsonObject>>& P : ChainPresets(Root))
	{
		if (D && P.Key == Preset)
		{
			const MiyuraHost::FeelFields Old = FeelFieldsOf(*P.Value);
			MiyuraHost::FeelFields New = Old;
			MiyuraHost::CopyFeel(New, *D, Slider);
			bChanged |= PutFeelFields(*P.Value, Old, New);
		}
	}
	const FString Text = bChanged ? PresetsText(Root) : FString();
	if (!Text.IsEmpty())
	{
		Modify();
		PresetsJson = Text;
		RefreshSnapshot();
	}
}

void UMiyuraRigAsset::PostEditUndo()
{
	Super::PostEditUndo();
	RefreshSnapshot();
}
#endif

void UMiyuraRigAsset::RestoreDefaults()
{
	Modify();
	LoadPluginDefaultText(TEXT("naming_rules.json"), RulesJson);
	LoadPluginDefaultText(TEXT("default_presets.json"), PresetsJson);
	RefreshSnapshot();
}

void UMiyuraRigAsset::RefreshSourceCaches()
{
	Modify();
	SkinBoneNames.Reset();
	SkinPositions.Reset();
	SkinWeightOffsets.Reset();
	SkinWeightBones.Reset();
	SkinWeights.Reset();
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
	RefreshSnapshot();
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
	In.skin = (bSkin && bMeshFit) ? &Skin : nullptr;
	const MiyuraHost::Failure F = Rt.Build(In, Report);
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
	MiyuraHost::BuildReport Rep;
	FString Err;
	if (MiyuraHost::AssetSchemaVersion(ToUtf8(AssetText)) == 1u)
	{
		AssetInfo = TEXT("0.1.1 document (miyura.asset/1): run Migrate Legacy Data, or use the archived 0.1.1 plugin to reproduce it");
		return;
	}
	if (!BuildEditorRuntime(Rt, Sk, Skin, Err, &Rep))
	{
		AssetInfo = FString::Printf(TEXT("load failed: %s"), *Err);
		return;
	}
	AssetInfo = FString::Printf(TEXT("schema=%u form=%s rest_warn=%u rest_max_dev_m=%.3g library_changed=%d chains=%u sheets=%u output_bones=%u colliders=%u"),
		Rep.assetSchema, Rep.assetSchema == 3u ? (Rep.assetForm ? TEXT("full") : TEXT("compact")) : TEXT("v2"), Rep.restWarnCount,
		static_cast<double>(Rep.restMaxDevM), (Rep.assetFlags & MIYURA_RIG_ASSET_INFO_LIBRARY_CHANGED) ? 1 : 0, Rep.chains, Rep.sheets,
		Rep.outputBones, Rep.colliders);
}

namespace
{
	FString Condensed(const TSharedPtr<FJsonValue>& V)
	{
		FString Out;
		TSharedRef<TJsonWriter<TCHAR, TCondensedJsonPrintPolicy<TCHAR>>> W = TJsonWriterFactory<TCHAR, TCondensedJsonPrintPolicy<TCHAR>>::Create(&Out);
		FJsonSerializer::Serialize(V, FString(), W);
		return Out;
	}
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
		LastReportJson.Empty();
		return;
	}
	TArray<FName> Used;
	for (const MiyuraHost::ChainSummary& C : Rep.chainList)
	{
		if (C.skipReason == 0u && C.sheetIndex < 0 && C.presetIndex >= 0)
		{
			Used.AddUnique(FName(*FromUtf8(Rt.PresetName(C.presetIndex))));
		}
	}
	if (Used != UsedPresets)
	{
		UsedPresets = Used;
		OnFeelLayoutChanged.Broadcast();
	}
	TArray<FString> Lines;
	// summary, session identity, chains, declarations whose names were not found (A1)
	for (const std::string& L : MiyuraHost::ReportLines(Rep))
	{
		Lines.Add(FromUtf8(L));
	}
	// per-chain build status (A3) and the collider overrides as the rig holds them (A10)
	for (const std::string& L : Rt.ChainStatusLines())
	{
		Lines.Add(FromUtf8(L));
	}
	for (const MiyuraRigColliderOverride& O : Rt.ColliderOverrides())
	{
		Lines.Add(FString::Printf(TEXT("override bone_a=%s bone_b=%s zones=0x%x%s%s%s radius=%g margin=%g"), *NameOf(Sk, O.bone_a).ToString(),
			O.bone_b >= 0 ? *NameOf(Sk, O.bone_b).ToString() : TEXT("-"), O.zone_layer_mask,
			(O.flags & MIYURA_RIG_COLLIDER_OVERRIDE_DISABLE) ? TEXT(" disabled") : TEXT(""),
			(O.flags & MIYURA_RIG_COLLIDER_OVERRIDE_RADIUS) ? TEXT(" radius") : TEXT(""),
			(O.flags & MIYURA_RIG_COLLIDER_OVERRIDE_MARGIN) ? TEXT(" margin") : TEXT(""), O.radius, O.margin));
	}
	// sources (A11), warnings (A4) and the automatic configuration of the extensions, from the build report
	LastReportJson = FromUtf8(Rt.BuildReportJson());
	if (TSharedPtr<FJsonObject> R = ParseObject(LastReportJson))
	{
		const TSharedPtr<FJsonObject>* Src = nullptr;
		if (R->TryGetObjectField(TEXT("sources"), Src) && Src)
		{
			const TSharedPtr<FJsonObject>* Counts = nullptr;
			if ((*Src)->TryGetObjectField(TEXT("counts"), Counts) && Counts)
			{
				FString C;
				for (const auto& KV : (*Counts)->Values)
				{
					C += FString::Printf(TEXT(" %s=%s"), *KV.Key, *Condensed(KV.Value));
				}
				Lines.Add(TEXT("sources") + C);
			}
			const TArray<TSharedPtr<FJsonValue>>* Skipped = nullptr;
			if ((*Src)->TryGetArrayField(TEXT("fit_skipped_bones"), Skipped) && Skipped)
			{
				for (const TSharedPtr<FJsonValue>& V : *Skipped)
				{
					Lines.Add(TEXT("fit skipped ") + Condensed(V));
				}
			}
		}
		const TArray<TSharedPtr<FJsonValue>>* Warnings = nullptr;
		if (R->TryGetArrayField(TEXT("warnings"), Warnings) && Warnings)
		{
			for (const TSharedPtr<FJsonValue>& V : *Warnings)
			{
				Lines.Add(TEXT("warning ") + Condensed(V));
			}
		}
		const TSharedPtr<FJsonObject>* Ext = nullptr;
		if (R->TryGetObjectField(TEXT("extensions"), Ext) && Ext)
		{
			const TArray<TSharedPtr<FJsonValue>>* X2 = nullptr;
			if ((*Ext)->TryGetArrayField(TEXT("x2_links"), X2) && X2)
			{
				for (const TSharedPtr<FJsonValue>& V : *X2)
				{
					const TSharedPtr<FJsonObject> O = V->AsObject();
					if (!O.IsValid())
					{
						continue;
					}
					const uint32 A = static_cast<uint32>(O->GetNumberField(TEXT("chain_a"))), B = static_cast<uint32>(O->GetNumberField(TEXT("chain_b")));
					FString Source;
					O->TryGetStringField(TEXT("source"), Source);
					Lines.Add(FString::Printf(TEXT("x2 link %s <-> %s depth=%d pairs=%d source=%s"), *FromUtf8(Rt.ChainRoot(A)), *FromUtf8(Rt.ChainRoot(B)),
						static_cast<int32>(O->GetNumberField(TEXT("first_depth"))), static_cast<int32>(O->GetNumberField(TEXT("pair_count"))), *Source));
				}
			}
			for (const TCHAR* Key : {TEXT("x5_chains"), TEXT("x9_chains"), TEXT("x12_proxies"), TEXT("x9_degraded")})
			{
				const TArray<TSharedPtr<FJsonValue>>* Items = nullptr;
				if ((*Ext)->TryGetArrayField(Key, Items) && Items)
				{
					for (const TSharedPtr<FJsonValue>& V : *Items)
					{
						const TSharedPtr<FJsonObject> O = V->AsObject();
						double Chain = -1.0;
						const FString Root = O.IsValid() && O->TryGetNumberField(TEXT("chain"), Chain) ? FromUtf8(Rt.ChainRoot(static_cast<uint32>(Chain))) : FString();
						Lines.Add(FString::Printf(TEXT("%s %s %s"), Key, *Root, *Condensed(V)));
					}
				}
			}
		}
	}
	// Cloth bone mapping: which skeleton bone sits at which node of which sheet
	for (const MiyuraHost::ClothBone& C : Rt.ClothBones())
	{
		Lines.Add(FString::Printf(TEXT("cloth bone=%s sheet=%u node=%u"), *FromUtf8(Sk.names[static_cast<size_t>(C.hostBone)]), C.sheetIndex, C.nodeIndex));
	}
	DiagnosticsText = FString::Join(Lines, TEXT("\n"));
	UE_LOG(LogMiyuraAsset, Log, TEXT("Miyura diagnostics\n%s"), *DiagnosticsText);
}

void UMiyuraRigAsset::ExportDiagnostics()
{
	Analyze();
	const FString Path = DiagnosticsFile.FilePath;
	if (Path.IsEmpty())
	{
		UE_LOG(LogMiyuraAsset, Warning, TEXT("Miyura: set Diagnostics File first"));
		return;
	}
	const FString Json = FPaths::ChangeExtension(Path, TEXT("report.json"));
	const bool bText = FFileHelper::SaveStringToFile(DiagnosticsText, *Path, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
	const bool bJson = FFileHelper::SaveStringToFile(LastReportJson, *Json, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
	if (!bText || !bJson)
	{
		UE_LOG(LogMiyuraAsset, Warning, TEXT("Miyura: failed to write '%s' / '%s'"), *Path, *Json);
	}
}
#endif

FString UMiyuraRigAsset::BuildEffectivePresetsJson(FString* OutError) const
{
	TSharedPtr<FJsonObject> Root = ParseObject(PresetsJson);
	if (!Root.IsValid())
	{
		if (OutError)
		{
			*OutError = TEXT("the presets text is not a valid JSON document");
		}
		return PresetsJson;
	}
	double Schema = 0.0;
	if (!Root->TryGetNumberField(TEXT("schema_version"), Schema) || Schema != 2.0)
	{
		if (OutError)
		{
			*OutError = TEXT("the presets are not schema_version 2 (v1 documents are rejected); use Reset to plugin defaults");
		}
		return PresetsJson;
	}
	const TArray<TSharedPtr<FJsonValue>>* Presets = nullptr;
	if (Root->TryGetArrayField(TEXT("presets"), Presets) && Presets)
	{
		for (const TSharedPtr<FJsonValue>& PV : *Presets)
		{
			TSharedPtr<FJsonObject> P = PV.IsValid() ? PV->AsObject() : nullptr;
			FString Kind;
			if (P.IsValid() && P->TryGetStringField(TEXT("solver_kind"), Kind) && Kind.StartsWith(TEXT("cloth_sheet.")))
			{
				P->SetStringField(TEXT("fabric_tier"), FabricName(FabricTier));
			}
		}
	}
	FString Out;
	TSharedRef<TJsonWriter<TCHAR, TCondensedJsonPrintPolicy<TCHAR>>> Writer = TJsonWriterFactory<TCHAR, TCondensedJsonPrintPolicy<TCHAR>>::Create(&Out);
	if (!FJsonSerializer::Serialize(Root.ToSharedRef(), Writer))
	{
		if (OutError)
		{
			*OutError = TEXT("the presets could not be rewritten");
		}
		return PresetsJson;
	}
	return Out;
}

void UMiyuraRigAsset::FillDeclarations(MiyuraHost::BuildInput& In) const
{
	// frame interval: the asset's own, else the project's fixed frame rate, else the rig default
	if (NominalFrameDt > 0.0f)
	{
		In.nominalFrameDt = NominalFrameDt;
	}
	else if (GEngine && GEngine->bUseFixedFrameRate && GEngine->FixedFrameRate > 0.0f)
	{
		In.nominalFrameDt = FMath::Min(1.0f, 1.0f / GEngine->FixedFrameRate);
	}
	for (const FMiyuraExtensionSetting& E : Extensions)
	{
		if (E.Mode != EMiyuraExtensionMode::Inherit && E.Id > 0)
		{
			In.extensionModes.push_back({static_cast<uint32_t>(E.Id), static_cast<uint32_t>(E.Mode)});
		}
	}
	for (const FMiyuraExtensionField& F : ExtensionFields)
	{
		for (const FMiyuraExtensionSetting& E : Extensions)
		{
			if (E.Key == F.Extension && !F.Field.IsNone())
			{
				In.extensionParams.push_back({static_cast<uint32_t>(E.Id), ToUtf8(F.Field), {F.Value}});
			}
		}
	}
	for (const FMiyuraColliderOverride& O : ColliderOverrides)
	{
		MiyuraHost::ColliderOverrideSpec D;
		D.boneA = ToUtf8(O.BoneA);
		D.boneB = ToUtf8(O.BoneB);
		D.zoneMask = static_cast<uint32_t>(O.Zones);
		D.flags = (O.bDisabled ? MIYURA_RIG_COLLIDER_OVERRIDE_DISABLE : 0u) | (O.bOverrideRadius ? MIYURA_RIG_COLLIDER_OVERRIDE_RADIUS : 0u) |
		          (O.bOverrideMargin ? MIYURA_RIG_COLLIDER_OVERRIDE_MARGIN : 0u);
		D.radius = O.Radius;
		D.margin = O.Margin;
		In.colliderOverrides.push_back(D);
	}
	static const uint32_t Kinds[] = {MiyuraHost::kColliderSphere, MiyuraHost::kColliderCapsule, MiyuraHost::kColliderTaperedCapsule,
	                                 MiyuraHost::kColliderBox, MiyuraHost::kColliderPlane};
	for (const FMiyuraColliderPrimitive& C : NativeColliders)
	{
		MiyuraHost::ColliderSpec D;
		D.bone = ToUtf8(C.Bone);
		D.kind = Kinds[FMath::Clamp(static_cast<int32>(C.Shape), 0, 4)];
		D.layerMask = static_cast<uint32_t>(C.Zones);
		const FMatrix M = C.Local.ToMatrixNoScale();
		FMemory::Memcpy(D.local, &M.M[0][0], sizeof(double) * 16);
		for (int k = 0; k < 3; ++k)
		{
			D.p0[k] = C.P0[k];
			D.p1[k] = C.P1[k];
			D.radii[k] = C.Radii[k];
		}
		In.colliders.push_back(D);
	}
	for (const FMiyuraChainFilter& F : ChainFilters)
	{
		MiyuraHost::ChainFilterSpec D;
		D.root = ToUtf8(F.RootBone);
		if (F.bOverrideZones)
		{
			D.flags |= MIYURA_RIG_CHAIN_FILTER_LAYER_MASK;
			D.layerMask = static_cast<uint32_t>(F.Zones);
		}
		for (int32 Node : F.ExcludedNodes)
		{
			if (Node >= 0 && Node < 64)
			{
				D.flags |= MIYURA_RIG_CHAIN_FILTER_NODE_EXCLUDE;
				D.nodeExcludeMask |= uint64_t(1) << Node;
			}
		}
		In.chainFilters.push_back(D);
	}
	for (const FMiyuraReferenceBone& R : ReferenceBones)
	{
		In.referenceBones.push_back({ToUtf8(R.RootBone), ToUtf8(R.ReferenceBone)});
	}
	for (const FMiyuraX2Link& L : X2Links)
	{
		MiyuraHost::X2LinkSpec D;
		D.rootA = ToUtf8(L.RootA);
		D.rootB = ToUtf8(L.RootB);
		D.firstDepth = static_cast<uint32_t>(FMath::Max(1, L.FirstDepth));
		D.pairCount = static_cast<uint32_t>(FMath::Max(1, L.PairCount));
		D.stiffness = L.Stiffness;
		D.maxStretchRatio = L.MaxStretchRatio;
		In.x2Links.push_back(D);
	}
}

void UMiyuraRigAsset::FillBuildInput(MiyuraHost::BuildInput& In, MiyuraHost::SkinData& OutSkin, std::vector<std::string>& OutSkinBones,
                                     std::vector<std::string>& OutAnimated) const
{
	In = MiyuraHost::BuildInput();
	In.rulesJson = ToUtf8(RulesJson);
	In.presetsJson = ToUtf8(BuildEffectivePresetsJson());
	In.boneAxis = static_cast<uint32>(BoneAxis);
	for (int k = 0; k < 3; ++k)
	{
		In.referenceOrigin[k] = ReferenceOrigin[k];
		In.worldUp[k] = WorldUp[k];
	}
	In.stripNames = bStripNames;
	for (const FName& N : ManualChainRoots)
	{
		In.manualAddRoots.push_back(ToUtf8(N));
	}
	for (const FName& N : ExcludedChainRoots)
	{
		In.manualRemoveRoots.push_back(ToUtf8(N));
	}
	for (const FMiyuraChainOverride& O : ChainOverrides)
	{
		MiyuraHost::ChainOverride D;
		D.rootBone = ToUtf8(O.RootBone);
		D.presetName = ToUtf8(O.PresetName);
		D.collision = O.Collision == EMiyuraChainCollision::Keep ? -1 : (O.Collision == EMiyuraChainCollision::On ? 1 : 0);
		In.chainOverrides.push_back(D);
	}
	In.buildFlags = (bDisablePushout ? MIYURA_RIG_BUILD_FLAG_DISABLE_PUSHOUT : 0u) | (bDisableSheets ? MIYURA_RIG_BUILD_FLAG_DISABLE_SHEETS : 0u);
	MiyuraHost::SessionSettings& S = In.session;
	S.timePolicy = static_cast<uint32>(Session.Policy);
	S.maxSubsteps = static_cast<uint32>(FMath::Clamp(Session.MaxSubsteps, 1, 64));
	S.warmupSteps = static_cast<uint32>(FMath::Clamp(Session.WarmupSteps, 0, 600));
	S.maxDtClamp = FMath::Clamp(Session.MaxDtClamp, 0.001f, 1.0f);
	S.dropLateTime = Session.bDropLateTime;
	S.rootLinearInertiaScale = FMath::Clamp(Session.RootLinearInertiaScale, 0.0f, 1.0f);
	S.rootAngularInertiaScale = FMath::Clamp(Session.RootAngularInertiaScale, 0.0f, 1.0f);
	In.ground = bGround;
	In.groundHeight = GroundHeight;
	In.groundMargin = GroundMargin;
	FillDeclarations(In);
	In.assetText = ToUtf8(AssetText);
	if (!AssetText.IsEmpty())
	{
		ReadAssetBoneNames(AssetText, In.assetBones);  // v2 only: a v3 document is bound by the rig
	}
	// UE's FBX import renames bones; the rig's v3 binding falls back to a normalised name for those (a v2 list does not).

	// editor-time caches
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
	// the cached skin only goes to the rig when its bone order is this skeleton's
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

void UMiyuraRigAsset::RefreshSnapshot()
{
	// Game thread only: read the UPROPERTYs, build an immutable snapshot, swap the pointer under the lock
	++Revision;
#if WITH_EDITORONLY_DATA
	ReadFeel();
#endif
	TSharedRef<FMiyuraAssetSnapshot, ESPMode::ThreadSafe> Snap = MakeShared<FMiyuraAssetSnapshot, ESPMode::ThreadSafe>();
	Snap->Revision = Revision;
	Snap->bMeshFit = bMeshFit;
	FillBuildInput(Snap->Input, Snap->Skin, Snap->SkinBones, Snap->AnimatedBones);
	FString Err;
	BuildEffectivePresetsJson(&Err);
	PresetsStatus = Err;
	{
		FScopeLock Lock(&SnapshotLock);
		Snapshot = Snap;
	}
	SnapshotSerial.Increment();
}
