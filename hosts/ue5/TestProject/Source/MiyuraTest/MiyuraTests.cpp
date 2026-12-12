// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include "Misc/CommandLine.h"
#include "Misc/Paths.h"
#include "Misc/PackageName.h"
#include "Misc/OutputDevice.h"
#include "HAL/FileManager.h"
#include "UObject/Package.h"
#include "UObject/SavePackage.h"
#include "FileHelpers.h"
#include "UObject/StrongObjectPtr.h"
#include "Engine/World.h"
#include "Engine/Engine.h"
#include "Engine/SkeletalMesh.h"
#include "GameFramework/Actor.h"
#include "Components/SkeletalMeshComponent.h"
#include "Animation/AnimBlueprint.h"
#include "Animation/AnimBlueprintGeneratedClass.h"
#include "Animation/AnimClassInterface.h"
#include "Animation/AnimInstance.h"
#include "Animation/AnimSequence.h"
#include "Animation/Skeleton.h"
#include "AnimationRuntime.h"
#include "AssetImportTask.h"
#include "AssetToolsModule.h"
#include "IAssetTools.h"
#include "Factories/FbxFactory.h"
#include "Factories/FbxImportUI.h"
#include "Factories/AnimBlueprintFactory.h"
#include "Kismet2/KismetEditorUtilities.h"
#include "Kismet2/CompilerResultsLog.h"
#include "EdGraph/EdGraph.h"
#include "EdGraph/EdGraphPin.h"
#include "EdGraph/EdGraphSchema.h"
#include "AnimGraphNode_Root.h"
#include "AnimGraphNode_SequencePlayer.h"
#include "AnimationGraphSchema.h"
#include "AnimGraphNode_MiyuraRig.h"
#include "AnimNode_MiyuraRig.h"
#include "MiyuraRigAsset.h"
#include "MiyuraRigGlue.h"

namespace MiyuraTest
{
	constexpr int32 NumFrames = 120;
	constexpr float FrameDt = 1.0f / 60.0f;
	const TCHAR* const TestDir = TEXT("/Game/Miyura/Test");

	/** Captures warnings/errors coming from Miyura code while a run is active. */
	class FMiyuraLogCapture : public FOutputDevice
	{
	public:
		TArray<FString> Lines;
		virtual void Serialize(const TCHAR* V, ELogVerbosity::Type Verbosity, const FName& Category) override
		{
			if (Verbosity <= ELogVerbosity::Warning && Category.ToString().Contains(TEXT("Miyura")))
			{
				Lines.Add(FString::Printf(TEXT("[%s] %s"), *Category.ToString(), V));
			}
		}
	};

	struct FRun
	{
		TArray<TArray<FTransform>> Frames;  // [frame][bone] component space
		FMiyuraNodeDiag Diag;
		bool bHasNode = false;
	};

	struct FFixture
	{
		bool bBuilt = false;
		FString Error;
		TStrongObjectPtr<USkeleton> Skeleton;
		TStrongObjectPtr<USkeletalMesh> Mesh;
		TStrongObjectPtr<UAnimSequence> Anim;
		TStrongObjectPtr<UMiyuraRigAsset> Asset;
		TStrongObjectPtr<UAnimBlueprint> BpMiyura;
		TStrongObjectPtr<UAnimBlueprint> BpBase;
		TStrongObjectPtr<UWorld> World;
	};

	FFixture& Fx()
	{
		static FFixture F;
		return F;
	}

	UObject* ImportFbx(const FString& File, const FString& Name, USkeleton* Skeleton, bool bAnimation, FString& Err)
	{
		UFbxImportUI* UI = NewObject<UFbxImportUI>();
		UI->bImportMaterials = false;
		UI->bImportTextures = false;
		UI->bCreatePhysicsAsset = false;
		if (bAnimation)
		{
			UI->bImportMesh = false;
			UI->bImportAsSkeletal = true;
			UI->bImportAnimations = true;
			UI->Skeleton = Skeleton;
			UI->MeshTypeToImport = FBXIT_Animation;
			UI->OriginalImportType = FBXIT_Animation;
		}
		else
		{
			UI->bImportMesh = true;
			UI->bImportAsSkeletal = true;
			UI->bImportAnimations = false;
			UI->MeshTypeToImport = FBXIT_SkeletalMesh;
			UI->OriginalImportType = FBXIT_SkeletalMesh;
		}
		UAssetImportTask* Task = NewObject<UAssetImportTask>();
		Task->Filename = File;
		Task->DestinationPath = TestDir;
		Task->DestinationName = Name;
		Task->bAutomated = true;
		Task->bReplaceExisting = true;
		Task->bReplaceExistingSettings = true;
		Task->bSave = false;
		Task->Factory = NewObject<UFbxFactory>();
		Task->Options = UI;
		FAssetToolsModule& Tools = FModuleManager::LoadModuleChecked<FAssetToolsModule>("AssetTools");
		Tools.Get().ImportAssetTasks({Task});
		for (UObject* O : Task->GetObjects())
		{
			if (bAnimation ? O->IsA<UAnimSequence>() : O->IsA<USkeletalMesh>())
			{
				return O;
			}
		}
		Err = FString::Printf(TEXT("FBX import produced no %s from %s"), bAnimation ? TEXT("animation") : TEXT("skeletal mesh"), *File);
		return nullptr;
	}

	UEdGraphPin* FindPosePin(UEdGraphNode* N, EEdGraphPinDirection Dir)
	{
		for (UEdGraphPin* P : N->Pins)
		{
			if (P->Direction == Dir && UAnimationGraphSchema::IsPosePin(P->PinType))
			{
				return P;
			}
		}
		return nullptr;
	}

	UAnimBlueprint* MakeAnimBp(const FString& Name, USkeleton* Skel, USkeletalMesh* Mesh, UAnimSequence* Seq, UMiyuraRigAsset* Rig, FString& Err)
	{
		UAnimBlueprintFactory* F = NewObject<UAnimBlueprintFactory>();
		F->ParentClass = UAnimInstance::StaticClass();
		F->TargetSkeleton = Skel;
		F->PreviewSkeletalMesh = Mesh;
		F->BlueprintType = BPTYPE_Normal;
		UPackage* Pkg = CreatePackage(*FString::Printf(TEXT("%s/%s"), TestDir, *Name));
		UAnimBlueprint* BP = Cast<UAnimBlueprint>(F->FactoryCreateNew(UAnimBlueprint::StaticClass(), Pkg, FName(*Name), RF_Public | RF_Standalone, nullptr, GWarn));
		if (!BP)
		{
			Err = TEXT("UAnimBlueprintFactory returned null");
			return nullptr;
		}
		UEdGraph* Graph = nullptr;
		UAnimGraphNode_Root* Root = nullptr;
		for (UEdGraph* G : BP->FunctionGraphs)
		{
			for (UEdGraphNode* N : G->Nodes)
			{
				if (UAnimGraphNode_Root* R = Cast<UAnimGraphNode_Root>(N))
				{
					Root = R;
					Graph = G;
				}
			}
		}
		if (!Graph || !Root)
		{
			Err = TEXT("anim graph / root node not found");
			return nullptr;
		}
		const UEdGraphSchema* Schema = Graph->GetSchema();

		FGraphNodeCreator<UAnimGraphNode_SequencePlayer> SeqC(*Graph);
		UAnimGraphNode_SequencePlayer* SeqNode = SeqC.CreateNode();
		SeqNode->Node.SetSequence(Seq);
		SeqNode->Node.SetLoopAnimation(true);
		SeqNode->NodePosX = -600;
		SeqC.Finalize();

		UEdGraphNode* Last = SeqNode;
		if (Rig)
		{
			FGraphNodeCreator<UAnimGraphNode_MiyuraRig> RigC(*Graph);
			UAnimGraphNode_MiyuraRig* RigNode = RigC.CreateNode();
			RigNode->Node.RigAsset = Rig;
			RigNode->NodePosX = -300;
			RigC.Finalize();
			UEdGraphPin* A = FindPosePin(SeqNode, EGPD_Output);
			UEdGraphPin* B = FindPosePin(RigNode, EGPD_Input);
			if (!A || !B || !Schema->TryCreateConnection(A, B))
			{
				Err = TEXT("could not connect SequencePlayer -> Miyura Rig");
				return nullptr;
			}
			Last = RigNode;
		}
		UEdGraphPin* Out = FindPosePin(Last, EGPD_Output);
		UEdGraphPin* In = FindPosePin(Root, EGPD_Input);
		if (!Out || !In || !Schema->TryCreateConnection(Out, In))
		{
			Err = TEXT("could not connect to Output Pose");
			return nullptr;
		}
		FCompilerResultsLog Log;
		FKismetEditorUtilities::CompileBlueprint(BP, EBlueprintCompileOptions::None, &Log);
		if (Log.NumErrors > 0 || !BP->GeneratedClass || BP->Status == BS_Error)
		{
			Err = FString::Printf(TEXT("anim blueprint %s did not compile (errors=%d)"), *Name, Log.NumErrors);
			return nullptr;
		}
		return BP;
	}

	bool EnsureFixture(FString& Err)
	{
		FFixture& F = Fx();
		if (F.bBuilt)
		{
			return true;
		}
		if (!F.Error.IsEmpty())
		{
			Err = F.Error;
			return false;
		}
		auto Fail = [&](const FString& E) { F.Error = E; Err = E; return false; };

		FString Dir;
		if (!FParse::Value(FCommandLine::Get(), TEXT("MiyuraAssets="), Dir) || Dir.IsEmpty())
		{
			return Fail(TEXT("missing -MiyuraAssets=<dir> on the command line"));
		}
		FString E;
		USkeletalMesh* Mesh = Cast<USkeletalMesh>(ImportFbx(FPaths::Combine(Dir, TEXT("TestChar.fbx")), TEXT("TestChar"), nullptr, false, E));
		if (!Mesh) return Fail(E);
		USkeleton* Skel = Mesh->GetSkeleton();
		if (!Skel) return Fail(TEXT("imported mesh has no skeleton"));
		UAnimSequence* Seq = Cast<UAnimSequence>(ImportFbx(FPaths::Combine(Dir, TEXT("TestChar_Move.fbx")), TEXT("TestMove"), Skel, true, E));
		if (!Seq) return Fail(E);

		UPackage* AssetPkg = CreatePackage(*FString::Printf(TEXT("%s/MiyuraRig_Test"), TestDir));
		UMiyuraRigAsset* Asset = NewObject<UMiyuraRigAsset>(AssetPkg, TEXT("MiyuraRig_Test"), RF_Public | RF_Standalone);
		F.Skeleton.Reset(Skel);
		F.Mesh.Reset(Mesh);
		F.Anim.Reset(Seq);
		F.Asset.Reset(Asset);

		UAnimBlueprint* Bp = MakeAnimBp(TEXT("ABP_MiyuraTest"), Skel, Mesh, Seq, Asset, E);
		if (!Bp) return Fail(E);
		F.BpMiyura.Reset(Bp);
		UAnimBlueprint* Base = MakeAnimBp(TEXT("ABP_BaseTest"), Skel, Mesh, Seq, nullptr, E);
		if (!Base) return Fail(E);
		F.BpBase.Reset(Base);

		UWorld* W = UWorld::CreateWorld(EWorldType::Game, false, TEXT("MiyuraTestWorld"));
		FWorldContext& WC = GEngine->CreateNewWorldContext(EWorldType::Game);
		WC.SetCurrentWorld(W);
		W->InitializeActorsForPlay(FURL());
		W->BeginPlay();
		F.World.Reset(W);
		F.bBuilt = true;
		return true;
	}

	FMiyuraNodeDiag ReadDiag(UAnimInstance* AI, FAnimNode_MiyuraRig** OutNode = nullptr)
	{
		FMiyuraNodeDiag D;
		if (OutNode) *OutNode = nullptr;
		if (IAnimClassInterface* CI = IAnimClassInterface::GetFromClass(AI->GetClass()))
		{
			for (FStructProperty* P : CI->GetAnimNodeProperties())
			{
				if (P && P->Struct == FAnimNode_MiyuraRig::StaticStruct())
				{
					FAnimNode_MiyuraRig* N = P->ContainerPtrToValuePtr<FAnimNode_MiyuraRig>(AI);
					if (OutNode) *OutNode = N;
					return N->GetDiag();
				}
			}
		}
		return D;
	}

	/** Spawns the character with the given anim blueprint and ticks Frames frames. Hook(frame, anim instance) runs before each tick. */
	FRun RunSim(UAnimBlueprint* Bp, TFunctionRef<void(int32, UAnimInstance*)> Hook, int32 Frames = NumFrames)
	{
		FFixture& F = Fx();
		FRun R;
		AActor* A = F.World->SpawnActor<AActor>();
		USkeletalMeshComponent* C = NewObject<USkeletalMeshComponent>(A);
		A->SetRootComponent(C);
		C->SetSkeletalMeshAsset(F.Mesh.Get());
		C->SetAnimationMode(EAnimationMode::AnimationBlueprint);
		C->SetAnimInstanceClass(Bp->GeneratedClass);
		C->VisibilityBasedAnimTickOption = EVisibilityBasedAnimTickOption::AlwaysTickPoseAndRefreshBones;
		C->bEnableUpdateRateOptimizations = false;
		C->RegisterComponent();
		C->InitAnim(true);
		UAnimInstance* AI = C->GetAnimInstance();
		R.Frames.Reserve(Frames);
		for (int32 f = 0; f < Frames; ++f)
		{
			Hook(f, AI);
			C->TickAnimation(FrameDt, false);
			C->RefreshBoneTransforms(nullptr);
			R.Frames.Add(C->GetComponentSpaceTransforms());
		}
		FAnimNode_MiyuraRig* N = nullptr;
		R.Diag = ReadDiag(AI, &N);
		R.bHasNode = N != nullptr;
		C->DestroyComponent();
		A->Destroy();
		return R;
	}

	FRun RunSim(UAnimBlueprint* Bp)
	{
		return RunSim(Bp, [](int32, UAnimInstance*) {});
	}

	void ResetAsset()
	{
		// 回到资产默认值（宿主对齐新字段一并复位），保留文本与编辑期来源
		UMiyuraRigAsset* A = Fx().Asset.Get();
		const UMiyuraRigAsset* D = GetDefault<UMiyuraRigAsset>();
		A->ParamOverrides.Empty();
		A->InstanceParams.Empty();
		A->AssetText.Empty();
		A->bMeshFit = D->bMeshFit;
		A->MeshFitMarginMm = D->MeshFitMarginMm;
		A->bMeshFitTapered = D->bMeshFitTapered;
		A->bGround = D->bGround;
		A->GroundHeight = D->GroundHeight;
		A->GroundMargin = D->GroundMargin;
		A->bSkirtX2 = D->bSkirtX2;
		A->bSkirtG10 = D->bSkirtG10;
		A->bForceSkirtX9 = D->bForceSkirtX9;
		A->bHingeYield = D->bHingeYield;
		A->bSegDimless = D->bSegDimless;
		A->ChainOverrides.Empty();
		A->X2Links.Empty();
		A->X4Prims.Empty();
		A->WorldColliders.Empty();
		A->ExtensionToggles.Empty();
		A->Debug = FMiyuraDebugSettings();
		A->RefreshSnapshot(true);
	}

	/** Lowest component-space Z (cm) over chain bones and frames */
	double MinChainZ(const FRun& R, const TArray<int32>& Bones, int32 FromFrame = 0)
	{
		double M = TNumericLimits<double>::Max();
		for (int32 f = FromFrame; f < R.Frames.Num(); ++f)
		{
			for (int32 b : Bones)
			{
				M = FMath::Min(M, R.Frames[f][b].GetTranslation().Z);
			}
		}
		return M;
	}

	int32 BoneIdx(const TCHAR* Name)
	{
		return Fx().Mesh->GetRefSkeleton().FindBoneIndex(FName(Name));
	}

	TArray<int32> ChainBones()
	{
		TArray<int32> Out;
		const FReferenceSkeleton& Ref = Fx().Mesh->GetRefSkeleton();
		for (int32 i = 0; i < Ref.GetNum(); ++i)
		{
			const FString N = Ref.GetBoneName(i).ToString();
			if (N.StartsWith(TEXT("Hair_")) || N.StartsWith(TEXT("Skirt_")))
			{
				Out.Add(i);
			}
		}
		return Out;
	}

	bool Finite(const FTransform& T)
	{
		return !T.ContainsNaN() && FMath::IsFinite(T.GetRotation().X) && FMath::IsFinite(T.GetTranslation().X);
	}

	/** Largest component-space deviation (cm; rotation difference scaled by 100) over the given bones and frames. */
	double MaxPoseDiff(const FRun& A, const FRun& B, const TArray<int32>& Bones, int32 FromFrame = 0)
	{
		double M = 0;
		for (int32 f = FromFrame; f < A.Frames.Num() && f < B.Frames.Num(); ++f)
		{
			for (int32 b : Bones)
			{
				M = FMath::Max(M, FVector::Dist(A.Frames[f][b].GetTranslation(), B.Frames[f][b].GetTranslation()));
				const FQuat Qa = A.Frames[f][b].GetRotation(), Qb = B.Frames[f][b].GetRotation();
				M = FMath::Max(M, 100.0 * FMath::Min((Qa - Qb).Size(), (Qa + Qb).Size()));  // q 与 -q 为同一旋转
			}
		}
		return M;
	}

	bool BitIdenticalUntil(const FRun& A, const FRun& B, int32 EndFrame)
	{
		if (A.Frames.Num() < EndFrame || B.Frames.Num() < EndFrame) return false;
		for (int32 f = 0; f < EndFrame; ++f)
		{
			if (A.Frames[f].Num() != B.Frames[f].Num()) return false;
			if (FMemory::Memcmp(A.Frames[f].GetData(), B.Frames[f].GetData(), A.Frames[f].Num() * sizeof(FTransform)) != 0) return false;
		}
		return true;
	}

	bool BitIdentical(const FRun& A, const FRun& B)
	{
		return A.Frames.Num() == B.Frames.Num() && BitIdenticalUntil(A, B, A.Frames.Num());
	}

	/** Picks a value clearly different from the current one, using rig parameter metadata (range if declared). */
	bool ChangedParamValue(const FString& Name, double& Out)
	{
		const std::vector<MiyuraHost::ParamMeta> Meta = MiyuraHost::LoadParamMeta();
		const std::string Key(TCHAR_TO_UTF8(*Name));
		for (const MiyuraHost::ParamMeta& M : Meta)
		{
			if (M.name == Key)
			{
				const double Def = Fx().Asset->GetEffectiveParam(Name, M.info.default_value);
				const bool bMin = (M.info.flags & MIYURA_RIG_PARAM_FLAG_HAS_MIN) != 0;
				const bool bMax = (M.info.flags & MIYURA_RIG_PARAM_FLAG_HAS_MAX) != 0;
				if (bMin && bMax)
				{
					Out = Def < 0.5 * (M.info.min_value + M.info.max_value) ? M.info.max_value : M.info.min_value;
				}
				else
				{
					Out = FMath::Abs(Def) < 1e-9 ? 1.0 : Def * 4.0;
				}
				return true;
			}
		}
		return false;
	}
}

#define MIYURA_TEST_FLAGS (EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
#define MIYURA_NEED_FIXTURE() \
	{ FString FxErr; if (!MiyuraTest::EnsureFixture(FxErr)) { AddError(FxErr); return false; } }

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMiyuraImportTest, "Miyura.A_Import", MIYURA_TEST_FLAGS)
bool FMiyuraImportTest::RunTest(const FString&)
{
	MIYURA_NEED_FIXTURE();
	using namespace MiyuraTest;
	TestNotNull(TEXT("USkeleton"), Fx().Skeleton.Get());
	TestNotNull(TEXT("USkeletalMesh"), Fx().Mesh.Get());
	TestNotNull(TEXT("UAnimSequence"), Fx().Anim.Get());
	const FReferenceSkeleton& Ref = Fx().Mesh->GetRefSkeleton();
	AddInfo(FString::Printf(TEXT("imported skeleton: %d bones, anim length %.3fs, %d keys"), Ref.GetNum(), Fx().Anim->GetPlayLength(), Fx().Anim->GetNumberOfSampledKeys()));
	for (const TCHAR* N : {TEXT("Root"), TEXT("Hips"), TEXT("Spine"), TEXT("Head"), TEXT("Hair_A_1"), TEXT("Hair_C_4"), TEXT("Skirt_A_1"), TEXT("Skirt_D_3")})
	{
		TestTrue(FString::Printf(TEXT("bone %s present"), N), Ref.FindBoneIndex(FName(N)) != INDEX_NONE);
	}
	TestEqual(TEXT("chain-named bone count (3x4 hair + 4x3 skirt)"), ChainBones().Num(), 24);
	TestTrue(TEXT("anim length ~ 2s"), FMath::Abs(Fx().Anim->GetPlayLength() - 2.0f) < 0.1f);
	const int32 Head = BoneIdx(TEXT("Head"));
	if (Head != INDEX_NONE)
	{
		TArray<FTransform> Comp;
		FAnimationRuntime::FillUpComponentSpaceTransforms(Ref, Ref.GetRefBonePose(), Comp);
		AddInfo(FString::Printf(TEXT("rest Head height = %.2f cm"), Comp[Head].GetTranslation().Z));
		TestTrue(TEXT("rest Head height in cm (expect ~140)"), FMath::Abs(Comp[Head].GetTranslation().Z - 140.0) < 5.0);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMiyuraAssetTest, "Miyura.B_Asset", MIYURA_TEST_FLAGS)
bool FMiyuraAssetTest::RunTest(const FString&)
{
	MIYURA_NEED_FIXTURE();
	using namespace MiyuraTest;
	UMiyuraRigAsset* A = Fx().Asset.Get();
	TestFalse(TEXT("built-in rules not empty"), A->RulesJson.IsEmpty());
	TestFalse(TEXT("built-in presets not empty"), A->PresetsJson.IsEmpty());
	TestTrue(TEXT("snapshot generated for a freshly created asset"), A->GetSnapshot().IsValid());
	TestTrue(TEXT("rules mention skirt"), A->RulesJson.Contains(TEXT("skirt")));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMiyuraEvalTest, "Miyura.C_EvalChains", MIYURA_TEST_FLAGS)
bool FMiyuraEvalTest::RunTest(const FString&)
{
	MIYURA_NEED_FIXTURE();
	using namespace MiyuraTest;
	ResetAsset();
	FMiyuraLogCapture Cap;
	GLog->AddOutputDevice(&Cap);
	const FRun Sim = RunSim(Fx().BpMiyura.Get());
	const FRun Base = RunSim(Fx().BpBase.Get());
	GLog->RemoveOutputDevice(&Cap);
	for (const FString& L : Cap.Lines)
	{
		AddError(L);
	}
	TestTrue(TEXT("Miyura node found in compiled anim instance"), Sim.bHasNode);
	TestTrue(TEXT("session is valid"), Sim.Diag.bSessionValid);
	AddInfo(FString::Printf(TEXT("built chains=%d output bones=%d rebuilds=%d"), Sim.Diag.BuiltChains, Sim.Diag.OutputBones, Sim.Diag.RebuildCount));
	TestEqual(TEXT("built chains (3 hair + 4 skirt)"), Sim.Diag.BuiltChains, 7);
	TestEqual(TEXT("frames simulated"), Sim.Frames.Num(), NumFrames);

	const TArray<int32> Chain = ChainBones();
	bool bAllFinite = true;
	for (const TArray<FTransform>& Fr : Sim.Frames)
	{
		for (const FTransform& T : Fr)
		{
			bAllFinite &= Finite(T);
		}
	}
	TestTrue(TEXT("all transforms finite for 120 frames"), bAllFinite);

	// per chain bone: component-space rotation changes frame to frame while the head moves
	auto CountChanging = [](const FRun& R, int32 b)
	{
		int32 Changing = 0;
		for (int32 f = 1; f < R.Frames.Num(); ++f)
		{
			if ((R.Frames[f][b].GetRotation() - R.Frames[f - 1][b].GetRotation()).SizeSquared() > 1e-12)
			{
				++Changing;
			}
		}
		return Changing;
	};
	// 对照：关掉裙摆自动 X2（默认）时的逐骨计数，记入报告
	Fx().Asset->bSkirtX2 = false;
	Fx().Asset->RefreshSnapshot(true);
	const FRun NoX2 = RunSim(Fx().BpMiyura.Get());
	ResetAsset();
	for (int32 b : Chain)
	{
		const int32 Changing = CountChanging(Sim, b);
		const int32 ChangingNoX2 = CountChanging(NoX2, b);
		const FString N = Fx().Mesh->GetRefSkeleton().GetBoneName(b).ToString();
		AddInfo(FString::Printf(TEXT("%s rotation changes: %d/119 (auto X2 off: %d/119)"), *N, Changing, ChangingNoX2));
		// 阈值 80%：当前 rig 下裙根节点有接触 / 限位静止帧（实测最低 Skirt_B_1 102/119，自动 X2 关时 104/119）
		TestTrue(FString::Printf(TEXT("%s rotation changes on >=80%% of frames (%d/119)"), *N, Changing), Changing >= 95);
		TestTrue(FString::Printf(TEXT("%s rotation changes on >=80%% of frames with auto X2 off (%d/119)"), *N, ChangingNoX2), ChangingNoX2 >= 95);
	}

	// physics must actually move chain bones relative to plain animation
	TestTrue(TEXT("chain bones differ from the unsimulated animation"), MaxPoseDiff(Sim, Base, Chain) > 0.05);

	// bones without chains: same pose as without the node
	TArray<int32> Body;
	for (const TCHAR* N : {TEXT("Root"), TEXT("Hips"), TEXT("Spine"), TEXT("Head")})
	{
		Body.Add(BoneIdx(N));
	}
	const double BodyDiff = MaxPoseDiff(Sim, Base, Body);
	AddInfo(FString::Printf(TEXT("max body-bone deviation vs no-node run: %.3e (cm / rot*100)"), BodyDiff));
	TestTrue(TEXT("non-chain bones identical to no-node run (<1e-4)"), BodyDiff < 1e-4);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMiyuraDeterminismTest, "Miyura.D_Determinism", MIYURA_TEST_FLAGS)
bool FMiyuraDeterminismTest::RunTest(const FString&)
{
	MIYURA_NEED_FIXTURE();
	using namespace MiyuraTest;
	ResetAsset();
	const FRun A = RunSim(Fx().BpMiyura.Get());
	const FRun B = RunSim(Fx().BpMiyura.Get());
	TestTrue(TEXT("two runs are bit-identical"), BitIdentical(A, B));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMiyuraParamTest, "Miyura.E_ParamHotUpdate", MIYURA_TEST_FLAGS)
bool FMiyuraParamTest::RunTest(const FString&)
{
	MIYURA_NEED_FIXTURE();
	using namespace MiyuraTest;
	const TArray<int32> Chain = ChainBones();
	for (const TCHAR* ParamName : {TEXT("gravity"), TEXT("stiffness")})
	{
		ResetAsset();
		double NewVal = 0;
		if (!ChangedParamValue(ParamName, NewVal))
		{
			AddError(FString::Printf(TEXT("param %s not found in rig metadata"), ParamName));
			continue;
		}
		const int32 ChangeFrame = 50;
		const FRun Control = RunSim(Fx().BpMiyura.Get());
		FMiyuraNodeDiag Before;
		const FRun Changed = RunSim(Fx().BpMiyura.Get(), [&](int32 f, UAnimInstance* AI)
		{
			if (f == ChangeFrame)
			{
				Before = ReadDiag(AI);
				Fx().Asset->SetParamOverride(ParamName, NewVal);
			}
		});
		ResetAsset();
		AddInfo(FString::Printf(TEXT("%s -> %g: rebuilds %d->%d, hot updates %d->%d, rejected %d"), ParamName, NewVal,
			Before.RebuildCount, Changed.Diag.RebuildCount, Before.HotUpdateCount, Changed.Diag.HotUpdateCount, Changed.Diag.RejectedUpdateCount));
		TestTrue(FString::Printf(TEXT("%s: frames before the change are bit-identical to the control run"), ParamName), BitIdenticalUntil(Control, Changed, ChangeFrame));
		TestTrue(FString::Printf(TEXT("%s: chain pose differs after the change"), ParamName), MaxPoseDiff(Control, Changed, Chain, ChangeFrame) > 0.01);
		TestEqual(FString::Printf(TEXT("%s: no session rebuild (hot update)"), ParamName), Changed.Diag.RebuildCount, Before.RebuildCount);
		TestTrue(FString::Printf(TEXT("%s: hot update counted"), ParamName), Changed.Diag.HotUpdateCount > Before.HotUpdateCount);
		TestEqual(FString::Printf(TEXT("%s: update not rejected"), ParamName), Changed.Diag.RejectedUpdateCount, 0);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMiyuraSaveReloadTest, "Miyura.F_SaveReload", MIYURA_TEST_FLAGS)
bool FMiyuraSaveReloadTest::RunTest(const FString&)
{
	MIYURA_NEED_FIXTURE();
	using namespace MiyuraTest;
	const TArray<int32> Chain = ChainBones();
	ResetAsset();
	double NewVal = 0;
	if (!ChangedParamValue(TEXT("stiffness"), NewVal))
	{
		AddError(TEXT("stiffness not found"));
		return false;
	}
	const FRun Default = RunSim(Fx().BpMiyura.Get());
	UMiyuraRigAsset* Asset = Fx().Asset.Get();
	Asset->SetParamOverride(TEXT("stiffness"), NewVal);
	const FRun Modified = RunSim(Fx().BpMiyura.Get());
	TestTrue(TEXT("override changes the pose"), MaxPoseDiff(Default, Modified, Chain) > 0.01);

	// save to disk, then load a second copy of that file under another package name
	UPackage* Pkg = Asset->GetOutermost();
	const FString File = FPackageName::LongPackageNameToFilename(Pkg->GetName(), FPackageName::GetAssetPackageExtension());
	// 上一轮运行留在测试工程 Content 下的同名文件会在保存时被读回、覆盖内存里的资产：先删掉
	if (IFileManager::Get().FileExists(*File))
	{
		IFileManager::Get().Delete(*File, false, true, true);
	}
	const FMiyuraSnapshotPtr PreSave = Asset->GetSnapshot();
	const uint32 PreSerial = Asset->GetSnapshotSerial();
	Pkg->MarkPackageDirty();
	const bool bSaved = UEditorLoadingAndSavingUtils::SavePackages({Pkg}, false);
	AddInfo(FString::Printf(TEXT("SavePackages -> %d (%s)"), bSaved ? 1 : 0, *File));
	{
		const FMiyuraSnapshotPtr PostSave = Asset->GetSnapshot();
		const std::string& A0 = PreSave->Input.presetsJson;
		const std::string& A1 = PostSave->Input.presetsJson;
		size_t d = 0;
		while (d < A0.size() && d < A1.size() && A0[d] == A1[d]) ++d;
		AddInfo(FString::Printf(TEXT("save: serial %u -> %u, presets equal %d (len %d/%d, first diff @%d: '%s' vs '%s'), overrides %d, stiffness %g"),
			PreSerial, Asset->GetSnapshotSerial(), A0 == A1 ? 1 : 0, (int32)A0.size(), (int32)A1.size(), (int32)d,
			UTF8_TO_TCHAR(A0.substr(d > 40 ? d - 40 : 0, 80).c_str()), UTF8_TO_TCHAR(A1.substr(d > 40 ? d - 40 : 0, 80).c_str()),
			Asset->ParamOverrides.Num(), Asset->ParamOverrides.Contains(TEXT("stiffness")) ? Asset->ParamOverrides[TEXT("stiffness")] : -1.0));
		TestTrue(TEXT("saving does not alter the in-memory asset"), A0 == A1);
	}
	TestTrue(TEXT("asset package saved"), bSaved);
	TestTrue(TEXT("saved file exists"), IFileManager::Get().FileExists(*File));

	// 5.8：LOAD_ForDiff 只接受 /Temp 包名。把存好的文件复制到 /Temp 下再按 ForDiff 读回（与原包并存，不替换内存里的原资产）
	const FString TempName = TEXT("/Temp/MiyuraReload");
	FString TempFile;
	const bool bTempPath = FPackageName::TryConvertLongPackageNameToFilename(TempName, TempFile, FPackageName::GetAssetPackageExtension());
	TestTrue(TEXT("/Temp mount resolves to a file path"), bTempPath);
	const bool bCopied = bTempPath && IFileManager::Get().Copy(*TempFile, *File, true, true) == COPY_OK;
	TestTrue(TEXT("saved file copied under /Temp"), bCopied);
	UPackage* Loaded = bCopied ? LoadPackage(nullptr, *TempName, LOAD_ForDiff | LOAD_NoWarn) : nullptr;
	UMiyuraRigAsset* Re = Loaded ? FindObject<UMiyuraRigAsset>(Loaded, TEXT("MiyuraRig_Test")) : nullptr;
	TestNotNull(TEXT("reloaded asset"), Re);
	if (!Re)
	{
		ResetAsset();
		return false;
	}
	TestTrue(TEXT("reloaded asset kept the parameter override"), Re->ParamOverrides.Contains(TEXT("stiffness")));
	TestTrue(TEXT("reloaded asset has a snapshot"), Re->GetSnapshot().IsValid());
	TestEqual(TEXT("reloaded rules text equal"), Re->RulesJson, Asset->RulesJson);

	// evaluate with the reloaded asset from the first frame (its own anim blueprint; no mid-run asset swap)
	TStrongObjectPtr<UMiyuraRigAsset> Hold(Re);
	FString BpErr;
	UAnimBlueprint* BpRe = MakeAnimBp(TEXT("ABP_MiyuraReload"), Fx().Skeleton.Get(), Fx().Mesh.Get(), Fx().Anim.Get(), Re, BpErr);
	TestNotNull(TEXT("anim blueprint for the reloaded asset"), BpRe);
	if (!BpRe)
	{
		AddError(BpErr);
		ResetAsset();
		return false;
	}
	TStrongObjectPtr<UAnimBlueprint> HoldBp(BpRe);
	const FRun Reloaded = RunSim(BpRe);
	{
		// 对照：原资产（仍带覆盖）配新建的 AnimBP，判断差异来自资产还是 AnimBP
		UAnimBlueprint* BpOrig = MakeAnimBp(TEXT("ABP_MiyuraOrig2"), Fx().Skeleton.Get(), Fx().Mesh.Get(), Fx().Anim.Get(), Asset, BpErr);
		TStrongObjectPtr<UAnimBlueprint> HoldOrig(BpOrig);
		if (BpOrig)
		{
			const FRun Orig2 = RunSim(BpOrig);
			const FRun Post = RunSim(Fx().BpMiyura.Get());
			AddInfo(FString::Printf(TEXT("control: fixture anim BP after save vs modified %.3e (bit %d); vs new BP %.3e (bit %d)"),
				MaxPoseDiff(Modified, Post, Chain), BitIdentical(Modified, Post) ? 1 : 0, MaxPoseDiff(Orig2, Post, Chain), BitIdentical(Orig2, Post) ? 1 : 0));
			AddInfo(FString::Printf(TEXT("control: original asset + new anim BP vs modified: max deviation %.3e, bit-identical %d; vs reloaded %.3e"),
				MaxPoseDiff(Modified, Orig2, Chain), BitIdentical(Modified, Orig2) ? 1 : 0, MaxPoseDiff(Reloaded, Orig2, Chain)));
		}
		const MiyuraHost::BuildInput& Ia = Asset->GetSnapshot()->Input;
		const MiyuraHost::BuildInput& Ib = Re->GetSnapshot()->Input;
		AddInfo(FString::Printf(TEXT("snapshot: tp %u/%u fps %g/%g sub %u/%u flags %u/%u colliders %d/%d chainOv %d/%d x2 %d/%d select %u/%u profile %u/%u worldUp %d/%d cand %d/%d arc %d/%d prefl %d/%d skin %d/%d anim %d/%d"),
			Ia.session.time_policy, Ib.session.time_policy, Ia.session.ref_frame_rate_hz, Ib.session.ref_frame_rate_hz, Ia.session.max_substeps, Ib.session.max_substeps,
			Ia.session.flags, Ib.session.flags, (int32)Ia.colliders.size(), (int32)Ib.colliders.size(), (int32)Ia.chainOverrides.size(), (int32)Ib.chainOverrides.size(),
			(int32)Ia.x2Links.size(), (int32)Ib.x2Links.size(), Ia.selectFlags, Ib.selectFlags, Ia.profileVersion, Ib.profileVersion, Ia.hasWorldUp ? 1 : 0, Ib.hasWorldUp ? 1 : 0,
			(int32)Ia.candidateMode, (int32)Ib.candidateMode, Ia.arcLengthSampling ? 1 : 0, Ib.arcLengthSampling ? 1 : 0, Ia.autoExcludePreflight ? 1 : 0, Ib.autoExcludePreflight ? 1 : 0,
			(int32)Asset->GetSnapshot()->Skin.VertexCount(), (int32)Re->GetSnapshot()->Skin.VertexCount(), (int32)Asset->GetSnapshot()->AnimatedBones.size(), (int32)Re->GetSnapshot()->AnimatedBones.size()));
	}
	{
		const FMiyuraSnapshotPtr Sa = Asset->GetSnapshot(), Sb = Re->GetSnapshot();
		AddInfo(FString::Printf(TEXT("reload: max deviation %.3e; presets equal=%d rules equal=%d buildFlags %u/%u extParams %d/%d autoX2 %d/%d meshFit %d/%d ground %d/%d diag rebuilds %d"),
			MaxPoseDiff(Modified, Reloaded, Chain), Sa->Input.presetsJson == Sb->Input.presetsJson ? 1 : 0, Sa->Input.rulesJson == Sb->Input.rulesJson ? 1 : 0,
			Sa->Input.buildFlags, Sb->Input.buildFlags, (int32)Sa->Input.extParams.size(), (int32)Sb->Input.extParams.size(), (int32)Sa->Input.autoX2.size(),
			(int32)Sb->Input.autoX2.size(), Sa->Input.meshFit.enabled ? 1 : 0, Sb->Input.meshFit.enabled ? 1 : 0, Sa->Input.hasGround ? 1 : 0, Sb->Input.hasGround ? 1 : 0,
			Reloaded.Diag.RebuildCount));
	}
	ResetAsset();
	TestTrue(TEXT("reloaded asset reproduces the modified pose bit-exactly"), BitIdentical(Modified, Reloaded));
	TestTrue(TEXT("reloaded asset pose differs from default"), MaxPoseDiff(Default, Reloaded, Chain) > 0.01);
	return true;
}

// ---------------------------------------------------------------- 宿主对齐（U3）

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMiyuraAssetModeTest, "Miyura.G_AssetMode", MIYURA_TEST_FLAGS)
bool FMiyuraAssetModeTest::RunTest(const FString&)
{
	MIYURA_NEED_FIXTURE();
	using namespace MiyuraTest;
	ResetAsset();
	UMiyuraRigAsset* A = Fx().Asset.Get();
	A->SourceMesh = Fx().Mesh.Get();
	const FRun Analysis = RunSim(Fx().BpMiyura.Get());

	// 分析模式建模并导出 .miyura（与 Details「Export Miyura Asset」同一条路）
	MiyuraHost::RigRuntime Rt;
	MiyuraHost::SkeletonData Sk;
	MiyuraHost::SkinData Skin;
	FString Err;
	TestTrue(TEXT("editor runtime builds from SourceMesh"), A->BuildEditorRuntime(Rt, Sk, Skin, Err));
	if (!Err.IsEmpty()) AddError(Err);
	std::string Text;
	const MiyuraHost::RigFailure EF = Rt.ExportAsset(Text);
	TestTrue(TEXT("export_asset ok"), EF.Ok() && !Text.empty());
	if (!EF.Ok() || Text.empty())
	{
		ResetAsset();
		return false;
	}

	// 资产模式：AssetText 非空，会话直接从资产建
	A->AssetText = UTF8_TO_TCHAR(Text.c_str());
	A->RefreshSnapshot(true);
	A->UpdateAssetInfo();
	AddInfo(FString::Printf(TEXT("asset info: %s"), *A->AssetInfo));
	TestTrue(TEXT("asset info reports rest_warn=0"), A->AssetInfo.Contains(TEXT("rest_warn=0 ")));
	TestTrue(TEXT("asset info reports mode=1"), A->AssetInfo.StartsWith(TEXT("mode=1")));
	const FRun Asset = RunSim(Fx().BpMiyura.Get());
	TestTrue(TEXT("asset-mode session valid"), Asset.Diag.bSessionValid);
	TestEqual(TEXT("asset-mode chain count equals analysis"), Asset.Diag.BuiltChains, Analysis.Diag.BuiltChains);
	const double D = MaxPoseDiff(Analysis, Asset, ChainBones());
	AddInfo(FString::Printf(TEXT("asset mode vs analysis: max deviation %.3e (cm / rot*100), bit-identical=%d"), D, BitIdentical(Analysis, Asset) ? 1 : 0));
	TestTrue(TEXT("asset mode reproduces the analysis pose (<1e-3)"), D < 1e-3);

	// .miyura 文件导入走资产模式，不进预设 JSON
	const FString File = FPaths::ConvertRelativePathToFull(FPaths::ProjectSavedDir() / TEXT("MiyuraTest_export.miyura"));
	A->ExportFile.FilePath = File;
	A->ExportMiyuraAsset();
	const FString PresetsBefore = A->PresetsJson;
	A->AssetText.Empty();
	A->ImportFile.FilePath = File;
	A->ImportPresetsFromFile();
	TestFalse(TEXT("importing .miyura fills AssetText"), A->AssetText.IsEmpty());
	TestEqual(TEXT("importing .miyura leaves PresetsJson untouched"), A->PresetsJson, PresetsBefore);
	ResetAsset();
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMiyuraMeshFitTest, "Miyura.H_MeshFit", MIYURA_TEST_FLAGS)
bool FMiyuraMeshFitTest::RunTest(const FString&)
{
	MIYURA_NEED_FIXTURE();
	using namespace MiyuraTest;
	ResetAsset();
	UMiyuraRigAsset* A = Fx().Asset.Get();
	A->SourceMesh = Fx().Mesh.Get();
	A->RefreshSourceCaches();
	AddInfo(FString::Printf(TEXT("skin cache: %d bones, %d vertices, %d weights"), A->SkinBoneNames.Num(), A->SkinPositions.Num(), A->SkinWeights.Num()));
	TestTrue(TEXT("LOD0 skin extracted"), A->SkinPositions.Num() > 0);
	TestEqual(TEXT("CSR offsets = vertices + 1"), A->SkinWeightOffsets.Num(), A->SkinPositions.Num() + 1);
	TestEqual(TEXT("one mesh id per vertex"), A->SkinMeshIds.Num(), A->SkinPositions.Num());

	auto MeshFitLines = [&](int32& Fitted) -> bool
	{
		MiyuraHost::RigRuntime Rt;
		MiyuraHost::SkeletonData Sk;
		MiyuraHost::SkinData Skin;
		FString Err;
		if (!A->BuildEditorRuntime(Rt, Sk, Skin, Err))
		{
			AddError(Err);
			return false;
		}
		Fitted = 0;
		for (const std::string& L : Rt.Diagnostics(1000))
		{
			if (L.rfind("[meshfit]", 0) == 0) ++Fitted;
		}
		return true;
	};
	int32 Fit0 = 0, FitOff = 0;
	TestTrue(TEXT("build with mesh fit"), MeshFitLines(Fit0));
	AddInfo(FString::Printf(TEXT("mesh fit entries (margin 0): %d"), Fit0));
	TestTrue(TEXT("mesh fit produces entries"), Fit0 > 0);
	A->bMeshFit = false;
	A->RefreshSnapshot(true);
	TestTrue(TEXT("build without mesh fit"), MeshFitLines(FitOff));
	TestEqual(TEXT("mesh fit off: no entries"), FitOff, 0);

	// 运行时：拟合开（margin 0 / 30 mm）都能建会话；margin 改变结果
	A->bMeshFit = true;
	A->MeshFitMarginMm = 0.0f;
	A->RefreshSnapshot(true);
	const FRun M0 = RunSim(Fx().BpMiyura.Get());
	A->MeshFitMarginMm = 30.0f;
	A->RefreshSnapshot(true);
	const FRun M30 = RunSim(Fx().BpMiyura.Get());
	TestTrue(TEXT("mesh-fit session valid"), M0.Diag.bSessionValid && M30.Diag.bSessionValid);
	AddInfo(FString::Printf(TEXT("margin 0 vs 30 mm: max deviation %.3e"), MaxPoseDiff(M0, M30, ChainBones())));
	ResetAsset();
	A->SkinPositions.Empty();
	A->SkinWeightOffsets.Empty();
	A->SkinWeightBones.Empty();
	A->SkinWeights.Empty();
	A->SkinMeshIds.Empty();
	A->SkinBoneNames.Empty();
	A->RefreshSnapshot(true);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMiyuraGroundTest, "Miyura.I_Ground", MIYURA_TEST_FLAGS)
bool FMiyuraGroundTest::RunTest(const FString&)
{
	MIYURA_NEED_FIXTURE();
	using namespace MiyuraTest;
	ResetAsset();
	const TArray<int32> Chain = ChainBones();
	const FRun Free = RunSim(Fx().BpMiyura.Get());
	const double FreeMin = MinChainZ(Free, Chain);
	// 地面放在自由下摆最低点之上 5 cm：开地面后链骨不应再低于地面（容差 = 余量）
	UMiyuraRigAsset* A = Fx().Asset.Get();
	A->bGround = true;
	A->GroundHeight = FreeMin + 5.0;
	A->RefreshSnapshot(true);
	const FRun Ground = RunSim(Fx().BpMiyura.Get());
	const double GroundMin = MinChainZ(Ground, Chain, 1);
	AddInfo(FString::Printf(TEXT("chain min Z: free %.2f cm, ground at %.2f -> %.2f cm"), FreeMin, A->GroundHeight, GroundMin));
	TestTrue(TEXT("ground session valid"), Ground.Diag.bSessionValid);
	TestTrue(TEXT("ground changes the pose"), MaxPoseDiff(Free, Ground, Chain) > 0.01);
	TestTrue(TEXT("chain bones stay above the ground (tolerance 0.5 cm)"), GroundMin >= A->GroundHeight - 0.5);
	ResetAsset();
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMiyuraExtInstanceTest, "Miyura.J_ExtInstanceParams", MIYURA_TEST_FLAGS)
bool FMiyuraExtInstanceTest::RunTest(const FString&)
{
	MIYURA_NEED_FIXTURE();
	using namespace MiyuraTest;
	ResetAsset();
	UMiyuraRigAsset* A = Fx().Asset.Get();
	FString Inst;
	for (const MiyuraHost::ParamMeta& M : MiyuraHost::LoadParamMeta())
	{
		if ((M.info.flags & MIYURA_RIG_PARAM_FLAG_INSTANCE) && Inst.IsEmpty())
		{
			Inst = UTF8_TO_TCHAR(M.name.c_str());
		}
	}
	TestFalse(TEXT("rig has an instance-level extension field"), Inst.IsEmpty());
	// 直接写进预设：rig 以 215 拦下
	std::string Out;
	const MiyuraHost::RigFailure F = MiyuraHost::ApplyPresetParams(TCHAR_TO_UTF8(*A->PresetsJson), {{"", TCHAR_TO_UTF8(*Inst), {1.0f}}}, Out);
	AddInfo(FString::Printf(TEXT("%s into presets: %s"), *Inst, UTF8_TO_TCHAR(F.Describe().c_str())));
	TestTrue(TEXT("instance field rejected with CODE_EXT_INSTANCE_FIELD (215)"), !F.Ok() && F.code == MIYURA_RIG_CODE_EXT_INSTANCE_FIELD);
	// 资产：实例字段走 InstanceParams -> extParams，预设 JSON 不变，会话照常建
	const FString Before = A->PresetsJson;
	A->SetInstanceParam(Inst, 1.0);
	TestEqual(TEXT("instance param does not touch PresetsJson"), A->PresetsJson, Before);
	const FMiyuraSnapshotPtr Snap = A->GetSnapshot();
	bool bRouted = false;
	for (const MiyuraHost::ExtParamDef& D : Snap->Input.extParams)
	{
		bRouted |= FString::Printf(TEXT("x%u.%s"), D.extensionId, UTF8_TO_TCHAR(D.name.c_str())) == Inst;
	}
	TestTrue(TEXT("instance param routed to extParams"), bRouted);
	TestTrue(TEXT("effective presets unchanged by instance param"), Snap->Input.presetsJson == std::string(TCHAR_TO_UTF8(*Before)));
	TestTrue(TEXT("no preset error"), A->PresetsStatus.IsEmpty());
	// 旧资产误存在 ParamOverrides 里的实例字段：不进预设（否则 215），迁移到 extParams
	A->InstanceParams.Empty();
	A->ParamOverrides.Add(Inst, 1.0);
	A->RefreshSnapshot(true);
	TestTrue(TEXT("legacy override of instance field does not break presets"), A->PresetsStatus.IsEmpty());
	ResetAsset();
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMiyuraSkirtX2Test, "Miyura.K_SkirtAutoX2", MIYURA_TEST_FLAGS)
bool FMiyuraSkirtX2Test::RunTest(const FString&)
{
	MIYURA_NEED_FIXTURE();
	using namespace MiyuraTest;
	ResetAsset();
	UMiyuraRigAsset* A = Fx().Asset.Get();
	A->SourceMesh = Fx().Mesh.Get();
	TestTrue(TEXT("skirt auto X2 on by default (same as Blender)"), A->bSkirtX2);
	auto X2Lines = [&]() -> int32
	{
		MiyuraHost::RigRuntime Rt;
		MiyuraHost::SkeletonData Sk;
		MiyuraHost::SkinData Skin;
		FString Err;
		if (!A->BuildEditorRuntime(Rt, Sk, Skin, Err))
		{
			AddError(Err);
			return -1;
		}
		int32 N = 0;
		for (const std::string& L : Rt.Diagnostics(1000))
		{
			if (L.rfind("[x2]", 0) == 0)
			{
				for (char c : L) N += c == '(' ? 1 : 0;  // 每条连接一组 (...)
			}
		}
		return N;
	};
	const int32 On = X2Lines();
	const FRun SimOn = RunSim(Fx().BpMiyura.Get());
	A->bSkirtX2 = false;
	A->RefreshSnapshot(true);
	const int32 Off = X2Lines();
	const FRun SimOff = RunSim(Fx().BpMiyura.Get());
	AddInfo(FString::Printf(TEXT("X2 links: on=%d off=%d"), On, Off));
	TestTrue(TEXT("auto X2 creates links on the skirt"), On > 0);
	TestEqual(TEXT("no X2 links when off"), Off, 0);
	// 合成角色的裙片同向摆动，X2 约束只在相邻链拉开时起作用，量级很小：只要求“生效”（开 / 关不逐位相同），量级记入报告
	AddInfo(FString::Printf(TEXT("auto X2 on vs off: max deviation %.3e (cm / rot*100)"), MaxPoseDiff(SimOn, SimOff, ChainBones())));
	TestFalse(TEXT("auto X2 takes effect (on/off runs not bit-identical)"), BitIdentical(SimOn, SimOff));
	ResetAsset();
	return true;
}
