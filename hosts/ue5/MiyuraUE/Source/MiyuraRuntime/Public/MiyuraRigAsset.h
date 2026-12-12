// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include "CoreMinimal.h"
#include "Engine/DataAsset.h"
#include "Engine/EngineTypes.h"
#include "Misc/Paths.h"
#include "HAL/ThreadSafeCounter.h"
#include "MiyuraRigSnapshot.h"
#include "Engine/SkeletalMesh.h"
#include "ReferenceSkeleton.h"
#include "Animation/AnimSequence.h"
#include "MiyuraRigAsset.generated.h"

/** 参考骨架 -> rig 骨架数据（组件空间静止矩阵、头尾、末端标志）。数学由引擎 API 完成，这里只搬运。节点与编辑期工具共用。 */
MIYURARUNTIME_API void MiyuraMakeSkeletonData(const FReferenceSkeleton& Ref, MiyuraHost::SkeletonData& Sk);

UENUM(BlueprintType)
enum class EMiyuraHostPreset : uint8
{
	UE5 UMETA(DisplayName = "UE5 (left-handed, Z-up, cm, double, xyzw, relative to parent)")
};

UENUM(BlueprintType)
enum class EMiyuraTimePolicy : uint8
{
	Default = 0 UMETA(DisplayName = "Default (fixed substeps)"),
	ManualOnly = 1 UMETA(DisplayName = "Manual only (fixed reference step)"),
	FixedSubstepInterp = 2 UMETA(DisplayName = "Fixed substeps with interpolation"),
	VariableDirect = 3 UMETA(DisplayName = "Variable step"),
	// rig ABI 1.1：与 2 相同的状态推进，显示输出恒延迟一个固定子步（输出时间戳稳定）
	FixedSubstepInterpConstDelay = 4 UMETA(DisplayName = "Fixed substeps, constant one-substep delay")
};

UENUM(BlueprintType)
enum class EMiyuraColliderShape : uint8
{
	Sphere,
	Capsule
};

/** 手工碰撞体：长度单位厘米，局部坐标按所附骨骼的 UE 局部空间。 */
USTRUCT(BlueprintType)
struct MIYURARUNTIME_API FMiyuraColliderDef
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura")
	EMiyuraColliderShape Shape = EMiyuraColliderShape::Sphere;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura")
	FName BoneA;

	/** 仅胶囊使用 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura")
	FName BoneB;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura", meta = (ClampMin = "0.0"))
	double Radius = 5.0;

	/** 球：球心；胶囊：在 BoneA 局部的端点 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura")
	FVector PointA = FVector::ZeroVector;

	/** 胶囊：在 BoneB 局部的端点 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura")
	FVector PointB = FVector::ZeroVector;
};

/** 把某条链改绑到命名规则表里的另一条规则（按根骨名）。 */
USTRUCT(BlueprintType)
struct MIYURARUNTIME_API FMiyuraChainRuleOverride
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura")
	FName RootBone;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura")
	FName RuleName;
};

/** 物理候选来源（宿主对齐） */
UENUM(BlueprintType)
enum class EMiyuraCandidateMode : uint8
{
	/** 只按命名规则（行为） */
	NamingRules,
	/** rig 候选建议（默认，与 Blender 相同；参考动作标出的动画骨会参与建议） */
	Suggest
};

UENUM(BlueprintType)
enum class EMiyuraChainCollision : uint8
{
	Keep UMETA(DisplayName = "Keep (preset)"),
	On,
	Off
};

USTRUCT(BlueprintType)
struct MIYURARUNTIME_API FMiyuraCompanionDef
{
	GENERATED_BODY()
	UPROPERTY(EditAnywhere, Category = "Miyura", meta = (ClampMin = "1")) int32 Node = 1;
	UPROPERTY(EditAnywhere, Category = "Miyura") FName CompanionRoot;
	UPROPERTY(EditAnywhere, Category = "Miyura", meta = (ClampMin = "0")) int32 CompanionNode = 0;
};

USTRUCT(BlueprintType)
struct MIYURARUNTIME_API FMiyuraOrientTarget
{
	GENERATED_BODY()
	UPROPERTY(EditAnywhere, Category = "Miyura") FName ChainRoot;
	UPROPERTY(EditAnywhere, Category = "Miyura", meta = (ClampMin = "0")) int32 Node = 0;
	UPROPERTY(EditAnywhere, Category = "Miyura") bool bTerminal = false;
};

/** 五点朝向参考：N / U / D / L / R */
USTRUCT(BlueprintType)
struct MIYURARUNTIME_API FMiyuraOrientRefDef
{
	GENERATED_BODY()
	UPROPERTY(EditAnywhere, Category = "Miyura", meta = (ClampMin = "1")) int32 Node = 1;
	UPROPERTY(EditAnywhere, Category = "Miyura") FMiyuraOrientTarget N;
	UPROPERTY(EditAnywhere, Category = "Miyura") FMiyuraOrientTarget U;
	UPROPERTY(EditAnywhere, Category = "Miyura") FMiyuraOrientTarget D;
	UPROPERTY(EditAnywhere, Category = "Miyura") FMiyuraOrientTarget L;
	UPROPERTY(EditAnywhere, Category = "Miyura") FMiyuraOrientTarget R;
};

USTRUCT(BlueprintType)
struct MIYURARUNTIME_API FMiyuraNodeMaskDef
{
	GENERATED_BODY()
	/** 原语下标（同诊断里的 collider 序号） */
	UPROPERTY(EditAnywhere, Category = "Miyura", meta = (ClampMin = "0")) int32 Collider = 0;
	/** 位 k = 节点 k 跳过该碰撞体；位 63 = 节点 >= 63 全部跳过 */
	UPROPERTY(EditAnywhere, Category = "Miyura") int64 Mask = 0;
};

/** 逐链覆盖（按链根骨名）。全部缺省 = 不调用对应 rig 入口。 */
USTRUCT(BlueprintType)
struct MIYURARUNTIME_API FMiyuraChainOverride
{
	GENERATED_BODY()
	UPROPERTY(EditAnywhere, Category = "Miyura") FName RootBone;
	/** 改绑命名规则（空 = 不改） */
	UPROPERTY(EditAnywhere, Category = "Miyura") FName RuleName;
	/** 改用预设（空 = 不改） */
	UPROPERTY(EditAnywhere, Category = "Miyura") FName PresetName;
	UPROPERTY(EditAnywhere, Category = "Miyura") EMiyuraChainCollision Collision = EMiyuraChainCollision::Keep;
	/** 覆盖本链碰撞组 / 不碰撞掩码 */
	UPROPERTY(EditAnywhere, Category = "Miyura") bool bOverrideFilter = false;
	UPROPERTY(EditAnywhere, Category = "Miyura", meta = (EditCondition = "bOverrideFilter", ClampMin = "0", ClampMax = "31")) int32 Group = 0;
	UPROPERTY(EditAnywhere, Category = "Miyura", meta = (EditCondition = "bOverrideFilter")) int32 IgnoreMask = 0;
	/** 显式目标链根（空 = 不设；"-" = 清除） */
	UPROPERTY(EditAnywhere, Category = "Miyura|Advanced") FName TargetRoot;
	/** X5 参考骨（空 = 自动；预设 x5.blend_weight 为 0 时 rig 拒绝显式参考骨） */
	UPROPERTY(EditAnywhere, Category = "Miyura|Advanced") FName ReferenceBone;
	/** 自动内含形状 */
	UPROPERTY(EditAnywhere, Category = "Miyura|Advanced") bool bContainment = false;
	UPROPERTY(EditAnywhere, Category = "Miyura|Advanced", meta = (EditCondition = "bContainment")) bool bContainmentCapsule = false;
	/** 内含形状余量（权威米，[0, 1]） */
	UPROPERTY(EditAnywhere, Category = "Miyura|Advanced", meta = (EditCondition = "bContainment", ClampMin = "0.0", ClampMax = "1.0")) float ContainmentMarginM = 0.0f;
	/** 同伴引用 */
	UPROPERTY(EditAnywhere, Category = "Miyura|Advanced") TArray<FMiyuraCompanionDef> Companions;
	/** 节点排除掩码 */
	UPROPERTY(EditAnywhere, Category = "Miyura|Advanced") TArray<FMiyuraNodeMaskDef> NodeMasks;
	/** 朝向参考（调试） */
	UPROPERTY(EditAnywhere, Category = "Miyura|Debug") TArray<FMiyuraOrientRefDef> OrientRefs;
};

/** X2 手动连接（按链根骨名） */
USTRUCT(BlueprintType)
struct MIYURARUNTIME_API FMiyuraX2Link
{
	GENERATED_BODY()
	UPROPERTY(EditAnywhere, Category = "Miyura") FName RootA;
	UPROPERTY(EditAnywhere, Category = "Miyura") FName RootB;
	UPROPERTY(EditAnywhere, Category = "Miyura", meta = (ClampMin = "1")) int32 FirstDepth = 1;
	UPROPERTY(EditAnywhere, Category = "Miyura", meta = (ClampMin = "1")) int32 PairCount = 1;
	UPROPERTY(EditAnywhere, Category = "Miyura", meta = (ClampMin = "0.0", ClampMax = "1.0")) float Stiffness = 0.5f;
	UPROPERTY(EditAnywhere, Category = "Miyura", meta = (ClampMin = "1.0", ClampMax = "1000.0")) float MaxStretchRatio = 1.2f;
};

/** X4 原语（kind 1 胶囊 / 2 球 / 3 锥形胶囊 / 4 平面；骨名为空 = 世界绑定端点；长度厘米，局部坐标按所附骨的 UE 局部空间） */
USTRUCT(BlueprintType)
struct MIYURARUNTIME_API FMiyuraX4Def
{
	GENERATED_BODY()
	UPROPERTY(EditAnywhere, Category = "Miyura", meta = (ClampMin = "1", ClampMax = "4")) int32 Kind = 2;
	UPROPERTY(EditAnywhere, Category = "Miyura") FName BoneA;
	UPROPERTY(EditAnywhere, Category = "Miyura") FName BoneB;
	UPROPERTY(EditAnywhere, Category = "Miyura") FVector PointA = FVector::ZeroVector;
	UPROPERTY(EditAnywhere, Category = "Miyura") FVector PointB = FVector::ZeroVector;
	UPROPERTY(EditAnywhere, Category = "Miyura", meta = (ClampMin = "0.0")) double RadiusA = 5.0;
	UPROPERTY(EditAnywhere, Category = "Miyura", meta = (ClampMin = "0.0")) double RadiusB = 5.0;
	UPROPERTY(EditAnywhere, Category = "Miyura") int32 Flags = 0;
};

UENUM(BlueprintType)
enum class EMiyuraWorldColliderShape : uint8
{
	Auto,
	Sphere,
	Capsule,
	Box
};

/** 世界空间定向碰撞体（挂到骨上，随骨运动；尺寸与变换为 UE 世界单位厘米） */
USTRUCT(BlueprintType)
struct MIYURARUNTIME_API FMiyuraWorldColliderDef
{
	GENERATED_BODY()
	UPROPERTY(EditAnywhere, Category = "Miyura") FName Bone;
	UPROPERTY(EditAnywhere, Category = "Miyura") EMiyuraWorldColliderShape Shape = EMiyuraWorldColliderShape::Auto;
	/** 二级环境层（家具 / 地形）：只有开了逐链帧标志 ENABLE_SECONDARY_ENV 的链才碰 */
	UPROPERTY(EditAnywhere, Category = "Miyura") bool bSecondaryLayer = false;
	UPROPERTY(EditAnywhere, Category = "Miyura") FVector Dimensions = FVector(10.0);
	UPROPERTY(EditAnywhere, Category = "Miyura") FTransform Transform;
	UPROPERTY(EditAnywhere, Category = "Miyura", meta = (ClampMin = "0.0")) double FallbackRadius = 0.0;
};

USTRUCT(BlueprintType)
struct MIYURARUNTIME_API FMiyuraExtToggle
{
	GENERATED_BODY()
	UPROPERTY(EditAnywhere, Category = "Miyura", meta = (ClampMin = "1")) int32 ExtensionId = 1;
	UPROPERTY(EditAnywhere, Category = "Miyura") bool bEnabled = true;
};

/** 高级 / 调试设置。默认值 = rig 默认值，不改变结果。 */
USTRUCT(BlueprintType)
struct MIYURARUNTIME_API FMiyuraDebugSettings
{
	GENERATED_BODY()
	/** 构建档案版本：0 / 1 = 档案 1；2 = 档案 2（预设须给 retention_k） */
	UPROPERTY(EditAnywhere, Category = "Miyura", meta = (ClampMin = "0", ClampMax = "2")) int32 ProfileVersion = 0;
	/** 额外构建位（MIYURA_RIG_BUILD_*：2 / 4 / 16 高级；64 / 128 / 256 / 8192 / 16384 调试），按位或 */
	UPROPERTY(EditAnywhere, Category = "Miyura") int32 ExtraBuildFlags = 0;
	/** 额外选择位（MIYURA_RIG_SELECT_*：2 / 4 / 8），按位或 */
	UPROPERTY(EditAnywhere, Category = "Miyura") int32 ExtraSelectFlags = 0;
	/** 逐链帧标志（全部链；1 = 二级环境层，2 = 跳过静态碰撞） */
	UPROPERTY(EditAnywhere, Category = "Miyura") int32 ChainFrameFlags = 0;
	/** move_cancel 覆盖（全部链；-1 = 不覆盖） */
	UPROPERTY(EditAnywhere, Category = "Miyura", meta = (ClampMin = "-1.0", ClampMax = "1.0")) float MoveCancelOverride = -1.0f;
	/** 逐节点外力（全部节点同值；UE 轴系，厘米 / 帧²） */
	UPROPERTY(EditAnywhere, Category = "Miyura") FVector NodeForce = FVector::ZeroVector;
	/** 延迟预热轮数（0 = 不预热；仅重置型会话） */
	UPROPERTY(EditAnywhere, Category = "Miyura", meta = (ClampMin = "0", ClampMax = "1000")) int32 DeferredWarmup = 0;
	/** 会话残差诊断（SESSION_FLAG_DIAG_RESIDUALS） */
	UPROPERTY(EditAnywhere, Category = "Miyura") bool bDiagResiduals = false;
};

/** 会话配置（对应 MiyuraRigSessionConfig 中面向用户的部分，其余取 rig 推荐默认值）。 */
USTRUCT(BlueprintType)
struct MIYURARUNTIME_API FMiyuraSessionSettings
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura")
	EMiyuraTimePolicy TimePolicy = EMiyuraTimePolicy::FixedSubstepInterp;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura", meta = (ClampMin = "1", ClampMax = "64"))
	int32 MaxSubsteps = 4;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura", meta = (ClampMin = "1.0"))
	float ReferenceFrameRate = 60.0f;

	/** 仅可变步长策略使用，单位：参考帧 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura", meta = (ClampMin = "0.01"))
	float MaxVariableStepRefFrames = 2.0f;

	/** 曲线按静止弧长采样（默认按节点序号） */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura")
	bool bSampleCurvesByArcLength = false;

	/** 开局穿插的碰撞体自动从该链排除（默认只报告） */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura")
	bool bAutoExcludePreflightOverlaps = false;
};

/**
 * Miyura 角色物理资产：命名规则、预设 JSON、手工覆盖与会话配置。
 * 原生参数不另造宏参数：ParamOverrides 的键就是 miyura_rig 参数元数据里的参数名。
 */
UCLASS(BlueprintType)
class MIYURARUNTIME_API UMiyuraRigAsset : public UDataAsset
{
	GENERATED_BODY()

public:
	UMiyuraRigAsset();

	UPROPERTY(EditAnywhere, Category = "Host")
	EMiyuraHostPreset HostPreset = EMiyuraHostPreset::UE5;

	/** 宿主空间参考原点（厘米），一般保持 0 */
	UPROPERTY(EditAnywhere, Category = "Host", AdvancedDisplay)
	FVector ReferenceOrigin = FVector::ZeroVector;

	/** 命名规则表 JSON（rig/presets/naming_rules.json 格式） */
	UPROPERTY(EditAnywhere, Category = "Rules", meta = (MultiLine = "true"))
	FString RulesJson;

	/** 预设库 JSON（rig/presets/default_presets.json 格式） */
	UPROPERTY(EditAnywhere, Category = "Presets", meta = (MultiLine = "true"))
	FString PresetsJson;

	/** 参数覆盖只写入哪个预设；None 表示写入全部预设 */
	UPROPERTY(EditAnywhere, Category = "Presets")
	FName EditPreset;

	/** 参数覆盖：键 = rig 参数名（如 stiffness、hinge_min[0]、wind.seed），值 = 常数。由 Details 面板编辑。 */
	UPROPERTY()
	TMap<FString, double> ParamOverrides;

	/** 手动加入为链根的骨骼 */
	UPROPERTY(EditAnywhere, Category = "Manual")
	TArray<FName> ManualChainRoots;

	/** 手动移除的链根（连同整棵子树） */
	UPROPERTY(EditAnywhere, Category = "Manual")
	TArray<FName> ExcludedChainRoots;

	UPROPERTY(EditAnywhere, Category = "Manual")
	TArray<FMiyuraChainRuleOverride> ChainRuleOverrides;

	/** 逐链覆盖（规则 / 预设 / 碰撞开关 / 组号掩码 / 目标 / 参考骨 / 同伴 / 内含形状 / 节点掩码 / 朝向参考） */
	UPROPERTY(EditAnywhere, Category = "Manual")
	TArray<FMiyuraChainOverride> ChainOverrides;

	/** 物理候选来源 */
	UPROPERTY(EditAnywhere, Category = "Manual")
	EMiyuraCandidateMode CandidateMode = EMiyuraCandidateMode::Suggest;

	UPROPERTY(EditAnywhere, Category = "Colliders")
	TArray<FMiyuraColliderDef> Colliders;

	/** 网格拟合碰撞体（Blender 口径：有世界碰撞体时不拟合；蒙皮来自 SourceMesh 的编辑期缓存） */
	UPROPERTY(EditAnywhere, Category = "Colliders")
	bool bMeshFit = true;

	/** 网格拟合半径余量（毫米，0–30） */
	UPROPERTY(EditAnywhere, Category = "Colliders", meta = (EditCondition = "bMeshFit", ClampMin = "0.0", ClampMax = "30.0"))
	float MeshFitMarginMm = 0.0f;

	/** 网格拟合：四肢用锥形胶囊 */
	UPROPERTY(EditAnywhere, Category = "Colliders", meta = (EditCondition = "bMeshFit"))
	bool bMeshFitTapered = false;

	/** 自动排除重叠碰撞体时忽略碰撞组 / 掩码（选择位 IGNORE_MASKS） */
	UPROPERTY(EditAnywhere, Category = "Colliders")
	bool bIgnoreMasks = false;

	/** 世界空间定向碰撞体 */
	UPROPERTY(EditAnywhere, Category = "Colliders")
	TArray<FMiyuraWorldColliderDef> WorldColliders;

	/** X4 原语 */
	UPROPERTY(EditAnywhere, Category = "Colliders")
	TArray<FMiyuraX4Def> X4Prims;

	/** 会话地面（水平面，UE 世界 Z = GroundHeight） */
	UPROPERTY(EditAnywhere, Category = "Ground")
	bool bGround = false;

	/** 地面高度（厘米，世界 Z） */
	UPROPERTY(EditAnywhere, Category = "Ground", meta = (EditCondition = "bGround"))
	double GroundHeight = 0.0;

	/** 地面余量（厘米；Blender 0.012 m） */
	UPROPERTY(EditAnywhere, Category = "Ground", meta = (EditCondition = "bGround", ClampMin = "0.0"))
	double GroundMargin = 1.2;

	/** 裙摆横向连携（按“裙摆”预设自动 X2：闭环、刚度 0.5、最大拉伸比 1.2、迭代 4） */
	UPROPERTY(EditAnywhere, Category = "Build")
	bool bSkirtX2 = true;

	/** 裙摆自动跨链目标 */
	UPROPERTY(EditAnywhere, Category = "Build")
	bool bSkirtG10 = false;

	/** 自动 X9 互撞（关闭 = 构建位 DISABLE_AUTO_X9） */
	UPROPERTY(EditAnywhere, Category = "Build")
	bool bForceSkirtX9 = true;

	/** 铰链让位（地面开启时自动叠加） */
	UPROPERTY(EditAnywhere, Category = "Build")
	bool bHingeYield = false;

	/** 骨段胶囊无量纲化 */
	UPROPERTY(EditAnywhere, Category = "Build")
	bool bSegDimless = false;

	/** 声明世界向上轴（组件空间；默认不声明，由 rig 推导） */
	UPROPERTY(EditAnywhere, Category = "Build")
	bool bDeclareWorldUp = false;

	UPROPERTY(EditAnywhere, Category = "Build", meta = (EditCondition = "bDeclareWorldUp"))
	FVector WorldUp = FVector(0.0, 0.0, 1.0);

	/** X2 手动连接（Details「Fill X2 Suggestions」可填入建议值） */
	UPROPERTY(EditAnywhere, Category = "Build", AdvancedDisplay)
	TArray<FMiyuraX2Link> X2Links;

	/** 模型级扩展启停 */
	UPROPERTY(EditAnywhere, Category = "Build", AdvancedDisplay)
	TArray<FMiyuraExtToggle> ExtensionToggles;

	/** 实例级扩展参数（参数元数据带 INSTANCE 标志的字段；不进预设 JSON，走 set_extension_param）。由 Details 编辑。 */
	UPROPERTY()
	TMap<FString, double> InstanceParams;

	UPROPERTY(EditAnywhere, Category = "Session")
	FMiyuraSessionSettings Session;

	UPROPERTY(EditAnywhere, Category = "Debug", AdvancedDisplay)
	FMiyuraDebugSettings Debug;

	// ---- .miyura 资产模式：AssetText 非空时会话直接从资产建模（不再分析）
	UPROPERTY(EditAnywhere, Category = "Asset", AdvancedDisplay, meta = (MultiLine = "true"))
	FString AssetText;

	/** 资产模式：静止姿态偏差超阈也接受（只计入 rest_warn） */
	UPROPERTY(EditAnywhere, Category = "Asset")
	bool bAllowRestMismatch = false;

	/** 资产信息（只读；资产模式建模后刷新） */
	UPROPERTY(VisibleAnywhere, Transient, Category = "Asset", meta = (MultiLine = "true"))
	FString AssetInfo;

	// ---- 蒙皮与参考动作的编辑期缓存（运行时只用缓存，不读网格 / 动作）
	UPROPERTY()
	TArray<FName> SkinBoneNames;
	UPROPERTY()
	TArray<FVector> SkinPositions;
	UPROPERTY()
	TArray<int32> SkinWeightOffsets;
	UPROPERTY()
	TArray<int32> SkinWeightBones;
	UPROPERTY()
	TArray<float> SkinWeights;
	UPROPERTY()
	TArray<int32> SkinMeshIds;
	/** 参考动作里有轨道的骨骼（骨骼标志 HAS_ANIMATION；候选模式 Suggest 用） */
	UPROPERTY(VisibleAnywhere, Category = "Sources")
	TArray<FName> AnimatedBones;

	/** 预设检查结果（只读；空 = rig 接受当前预设） */
	UPROPERTY(VisibleAnywhere, Transient, Category = "Presets")
	FString PresetsStatus;

#if WITH_EDITORONLY_DATA
	UPROPERTY(EditAnywhere, Category = "Files", meta = (FilePathFilter = "miyura|json"))
	FFilePath ImportFile;

	UPROPERTY(EditAnywhere, Category = "Files", meta = (FilePathFilter = "miyura|json"))
	FFilePath ExportFile;

	/** .miyura 导出：浮点写成 hex_f32 */
	UPROPERTY(EditAnywhere, Category = "Files")
	bool bExportHexF32 = false;

	/** .miyura 导出：不写规则 / 预设原文 */
	UPROPERTY(EditAnywhere, Category = "Files")
	bool bExportNoSources = false;

	/** 编辑期来源：骨架、蒙皮（网格拟合）都取自它；分析 / 诊断 / 导出也用它的骨架 */
	UPROPERTY(EditAnywhere, Category = "Sources")
	TSoftObjectPtr<USkeletalMesh> SourceMesh;

	/** 编辑期参考动作：关键帧偏离参考姿态（或轨道有变化）的骨骼标 HAS_ANIMATION（可空；UE 导入给每根骨都建轨道，静止轨道不算） */
	UPROPERTY(EditAnywhere, Category = "Sources")
	TSoftObjectPtr<UAnimSequence> ReferenceAnimation;

	/** 诊断明细（只读；Analyze 后刷新） */
	UPROPERTY(VisibleAnywhere, Transient, Category = "Diagnostics", meta = (MultiLine = "true"))
	FString DiagnosticsText;
#endif

#if WITH_EDITOR
	/** 从 ImportFile 读入：.miyura 进 AssetText（资产模式），其余按 rig 预设 JSON 进 PresetsJson */
	UFUNCTION(CallInEditor, Category = "Files")
	void ImportPresetsFromFile();

	/** 把 PresetsJson 原样写到 ExportFile（UTF-8，无 BOM） */
	UFUNCTION(CallInEditor, Category = "Files")
	void ExportPresetsToFile();

	/** 按当前设置分析 SourceMesh 骨架、构建，把 .miyura 写到 ExportFile */
	UFUNCTION(CallInEditor, Category = "Files")
	void ExportMiyuraAsset();

	/** 清空 AssetText，回到分析模式 */
	UFUNCTION(CallInEditor, Category = "Asset")
	void ClearAssetText();

	/** 用插件自带的默认命名规则与预设覆盖本资产的文本 */
	UFUNCTION(CallInEditor, Category = "Files")
	void RestoreDefaults();

	/** 从 SourceMesh LOD0 重新提取蒙皮（全部分段）、从 ReferenceAnimation 重新收集有动画的骨骼 */
	UFUNCTION(CallInEditor, Category = "Sources")
	void RefreshSourceCaches();

	/** 用 SourceMesh 骨架按当前设置建模，诊断明细写进 DiagnosticsText */
	UFUNCTION(CallInEditor, Category = "Diagnostics")
	void Analyze();

	/** 把 rig 的 X2 建议连接填进 X2Links */
	UFUNCTION(CallInEditor, Category = "Diagnostics")
	void FillX2Suggestions();

	/** 把 rig 的人形参考骨建议填进 ChainOverrides 的 ReferenceBone */
	UFUNCTION(CallInEditor, Category = "Diagnostics")
	void FillReferenceBoneSuggestions();

	/** 用 SourceMesh 骨架建模（编辑期工具共用；Sk / Skin 须在 Rt 存续期间保持有效）；失败返回 false 并写 OutError */
	bool BuildEditorRuntime(MiyuraHost::RigRuntime& Rt, MiyuraHost::SkeletonData& Sk, MiyuraHost::SkinData& Skin, FString& OutError,
	                        MiyuraHost::BuildReport* Report = nullptr);
	void UpdateAssetInfo();
#endif

	// ---- 参数覆盖（Details 定制用）
	bool HasParamOverride(const FString& Name) const { return ParamOverrides.Contains(Name); }
	void SetParamOverride(const FString& Name, double Value);
	void ClearParamOverride(const FString& Name);
	/** 覆盖值 > 编辑目标预设里的现值 > Fallback */
	double GetEffectiveParam(const FString& Name, double Fallback) const;

	// ---- 实例级扩展参数（Details 定制用；不进预设 JSON）
	bool HasInstanceParam(const FString& Name) const { return InstanceParams.Contains(Name); }
	void SetInstanceParam(const FString& Name, double Value);
	void ClearInstanceParam(const FString& Name);
	double GetInstanceParam(const FString& Name, double Fallback) const;

	/** 按当前属性生成建模输入（skeleton / skin 指针为空，由使用方填） */
	void FillBuildInput(MiyuraHost::BuildInput& In, MiyuraHost::SkinData& OutSkin, std::vector<std::string>& OutSkinBones,
	                    std::vector<std::string>& OutAnimated) const;
	/** 把骨骼标志（HAS_ANIMATION / IS_DEFORM）按缓存叠到骨架上；蒙皮骨名与骨架一致时返回 true（可把蒙皮交给 rig） */
	static bool ApplySourceFlags(MiyuraHost::SkeletonData& Sk, const std::vector<std::string>& SkinBones, const MiyuraHost::SkinData& Skin,
	                             const std::vector<std::string>& Animated);

	// ---- 线程安全快照（动画工作线程使用）
	FMiyuraSnapshotPtr GetSnapshot() const;
	uint32 GetSnapshotSerial() const { return SnapshotSerial.GetValue(); }
	void RefreshSnapshot(bool bTopologyChanged);

	virtual void PostInitProperties() override;
	virtual void PostLoad() override;
#if WITH_EDITOR
	virtual void PostEditChangeProperty(FPropertyChangedEvent& PropertyChangedEvent) override;
#endif

private:
	FString BuildEffectivePresetsJson(FString* OutError = nullptr) const;
	static bool LoadPluginDefaultText(const TCHAR* FileName, FString& Out);

	mutable FCriticalSection SnapshotLock;
	FMiyuraSnapshotPtr Snapshot;
	FThreadSafeCounter SnapshotSerial;
	uint32 TopologyRev = 0;
	uint32 ParamRev = 0;
};
