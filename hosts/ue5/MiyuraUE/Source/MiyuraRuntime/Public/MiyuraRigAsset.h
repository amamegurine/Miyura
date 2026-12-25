// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include "CoreMinimal.h"
#include "Engine/DataAsset.h"
#include "Engine/EngineTypes.h"
#include "HAL/ThreadSafeCounter.h"
#include "MiyuraRigSnapshot.h"
#include "Engine/SkeletalMesh.h"
#include "ReferenceSkeleton.h"
#include "Animation/AnimSequence.h"
#include "MiyuraRigAsset.generated.h"

/** Reference skeleton -> rig skeleton data (component-space rest matrices, heads, tails, end flags). Shared by the node and the editor tools. */
MIYURARUNTIME_API void MiyuraMakeSkeletonData(const FReferenceSkeleton& Ref, MiyuraHost::SkeletonData& Sk);

/** Core time policy of the session (values match the core enum). */
UENUM(BlueprintType)
enum class EMiyuraTimePolicy : uint8
{
	Fixed60 = 0 UMETA(DisplayName = "Fixed 60 Hz"),
	SubstepFixed = 1 UMETA(DisplayName = "Fixed substeps (default)"),
	VariableDtClamped = 2 UMETA(DisplayName = "Variable step, clamped")
};

/** Fabric pack applied to every cloth-sheet preset (hair / ribbon chains are not affected). */
UENUM(BlueprintType)
enum class EMiyuraFabricTier : uint8
{
	SilkChiffon UMETA(DisplayName = "Silk / chiffon"),
	CottonLinen UMETA(DisplayName = "Cotton / linen"),
	DenimWool UMETA(DisplayName = "Denim / wool"),
	LeatherArmor UMETA(DisplayName = "Leather / armor")
};

/** Direction of a bone segment in the skeleton's local frame (values match the rig enum). */
/** How far each segment may bend */
UENUM(BlueprintType)
enum class EMiyuraSwing : uint8
{
	Small = 0 UMETA(DisplayName = "Small (0.5 rad)"),
	Medium = 1 UMETA(DisplayName = "Medium (0.7 rad)"),
	Large = 2 UMETA(DisplayName = "Large (1.0 rad)")
};

/** The feel of one chain preset: the four sliders of the Blender panel. They read and write Presets Json. */
USTRUCT(BlueprintType)
struct MIYURARUNTIME_API FMiyuraFeel
{
	GENERATED_BODY()
	UPROPERTY(VisibleAnywhere, Category = "Miyura") FName Preset;
	/** 0 stiff .. 1 soft: softer hair swings more slowly */
	UPROPERTY(EditAnywhere, Category = "Miyura", meta = (ClampMin = "0.0", ClampMax = "1.0", UIMin = "0.0", UIMax = "1.0", Delta = "0.01")) float Soft = 0.0f;
	/** Higher values stop without swinging back and forth */
	UPROPERTY(EditAnywhere, Category = "Miyura", meta = (ClampMin = "0.0", ClampMax = "1.0", UIMin = "0.0", UIMax = "1.0", Delta = "0.01")) float Settle = 0.0f;
	/** Higher values feel lighter and follow the movement with a wider swing */
	UPROPERTY(EditAnywhere, Category = "Miyura", meta = (ClampMin = "0.0", ClampMax = "1.0", UIMin = "0.0", UIMax = "1.0", Delta = "0.01")) float Float = 0.0f;
	/** How far each segment may bend */
	UPROPERTY(EditAnywhere, Category = "Miyura") EMiyuraSwing SwingLimit = EMiyuraSwing::Small;
	/** Bit k = slider k (soft, settle, float, swing limit): its preset values lie off the scale, moving it overwrites them */
	UPROPERTY() uint8 Custom = 0;
	/** Bit k = slider k differs from the shipped preset */
	UPROPERTY() uint8 Changed = 0;
	UPROPERTY() FString Label;
};

UENUM(BlueprintType)
enum class EMiyuraBoneAxis : uint8
{
	PlusX = 0,
	MinusX = 1,
	PlusY = 2,
	MinusY = 3,
	PlusZ = 4,
	MinusZ = 5
};

UENUM(BlueprintType)
enum class EMiyuraChainCollision : uint8
{
	Keep UMETA(DisplayName = "Keep (preset)"),
	On,
	Off
};

/** Per-chain override, addressed by the chain's root bone name. */
USTRUCT(BlueprintType)
struct MIYURARUNTIME_API FMiyuraChainOverride
{
	GENERATED_BODY()
	UPROPERTY(EditAnywhere, Category = "Miyura") FName RootBone;
	/** Preset to use for this chain (empty = keep the discovered one) */
	UPROPERTY(EditAnywhere, Category = "Miyura") FName PresetName;
	UPROPERTY(EditAnywhere, Category = "Miyura") EMiyuraChainCollision Collision = EMiyuraChainCollision::Keep;
};

/** Collision zones of the rig (bit values of its zone layer mask). */
UENUM(BlueprintType, meta = (Bitflags, UseEnumValuesAsMaskValuesInEditor = "true"))
enum class EMiyuraZone : uint8
{
	None = 0 UMETA(Hidden),
	Head = 1,
	TorsoLeg = 2 UMETA(DisplayName = "Torso / legs"),
	UpperArm = 4 UMETA(DisplayName = "Upper arms"),
	ForearmHand = 8 UMETA(DisplayName = "Forearms / hands")
};
ENUM_CLASS_FLAGS(EMiyuraZone);

/** Extension mode: Inherit follows the rig's default for new projects (X2 / X5 on, X9 / X12 off). */
UENUM(BlueprintType)
enum class EMiyuraExtensionMode : uint8
{
	Inherit = 0 UMETA(DisplayName = "Automatic"),
	Off = 1,
	On = 2
};

/** One extension the linked library offers (the list is read from the library). */
USTRUCT(BlueprintType)
struct MIYURARUNTIME_API FMiyuraExtensionSetting
{
	GENERATED_BODY()
	UPROPERTY(VisibleAnywhere, Category = "Miyura") FName Key;
	UPROPERTY(EditAnywhere, Category = "Miyura") EMiyuraExtensionMode Mode = EMiyuraExtensionMode::Inherit;
	/** Extension id, version and automatic rule version as the library reports them */
	UPROPERTY(VisibleAnywhere, Category = "Miyura") FString Info;
	UPROPERTY() int32 Id = 0;
};

/** Instance-level extension field (x2.iteration_count, x9.iteration_count, x9.repulsion_stiffness). */
USTRUCT(BlueprintType)
struct MIYURARUNTIME_API FMiyuraExtensionField
{
	GENERATED_BODY()
	UPROPERTY(EditAnywhere, Category = "Miyura") FName Extension;
	UPROPERTY(EditAnywhere, Category = "Miyura") FName Field;
	UPROPERTY(EditAnywhere, Category = "Miyura") float Value = 0.0f;
};

/** Override of one fitted collider, addressed by its bones and zones (BoneB None: a single-bone collider). */
USTRUCT(BlueprintType)
struct MIYURARUNTIME_API FMiyuraColliderOverride
{
	GENERATED_BODY()
	UPROPERTY(EditAnywhere, Category = "Miyura") FName BoneA;
	UPROPERTY(EditAnywhere, Category = "Miyura") FName BoneB;
	UPROPERTY(EditAnywhere, Category = "Miyura", meta = (Bitmask, BitmaskEnum = "/Script/MiyuraRuntime.EMiyuraZone")) int32 Zones = 0;
	/** Leave the collider out of the model */
	UPROPERTY(EditAnywhere, Category = "Miyura") bool bDisabled = false;
	UPROPERTY(EditAnywhere, Category = "Miyura") bool bOverrideRadius = false;
	/** Radius in centimetres */
	UPROPERTY(EditAnywhere, Category = "Miyura", meta = (EditCondition = "bOverrideRadius", ClampMin = "0.0")) float Radius = 5.0f;
	UPROPERTY(EditAnywhere, Category = "Miyura") bool bOverrideMargin = false;
	/** Inflation margin in centimetres */
	UPROPERTY(EditAnywhere, Category = "Miyura", meta = (EditCondition = "bOverrideMargin", ClampMin = "0.0")) float Margin = 0.0f;
};

/** Static collision filter of one chain, by its root bone. */
USTRUCT(BlueprintType)
struct MIYURARUNTIME_API FMiyuraChainFilter
{
	GENERATED_BODY()
	UPROPERTY(EditAnywhere, Category = "Miyura") FName RootBone;
	/** Collide with these zones instead of the automatic choice */
	UPROPERTY(EditAnywhere, Category = "Miyura") bool bOverrideZones = false;
	UPROPERTY(EditAnywhere, Category = "Miyura", meta = (EditCondition = "bOverrideZones", Bitmask, BitmaskEnum = "/Script/MiyuraRuntime.EMiyuraZone")) int32 Zones = 0;
	/** Nodes (0 = root, counting down the chain) that ignore static colliders; not for cloth-sheet columns */
	UPROPERTY(EditAnywhere, Category = "Miyura") TArray<int32> ExcludedNodes;
};

/** X5 reference bone of a chain: the chain's jump protection follows this bone. */
USTRUCT(BlueprintType)
struct MIYURARUNTIME_API FMiyuraReferenceBone
{
	GENERATED_BODY()
	UPROPERTY(EditAnywhere, Category = "Miyura") FName RootBone;
	/** None = no reference bone */
	UPROPERTY(EditAnywhere, Category = "Miyura") FName ReferenceBone;
};

/** Declared X2 link between two chains (by root bone): consecutive same-depth node pairs held at their rest distance. */
USTRUCT(BlueprintType)
struct MIYURARUNTIME_API FMiyuraX2Link
{
	GENERATED_BODY()
	UPROPERTY(EditAnywhere, Category = "Miyura") FName RootA;
	UPROPERTY(EditAnywhere, Category = "Miyura") FName RootB;
	/** First node below the roots (1 = the node under the root) */
	UPROPERTY(EditAnywhere, Category = "Miyura", meta = (ClampMin = "1")) int32 FirstDepth = 1;
	UPROPERTY(EditAnywhere, Category = "Miyura", meta = (ClampMin = "1")) int32 PairCount = 1;
	UPROPERTY(EditAnywhere, Category = "Miyura", meta = (ClampMin = "0.0", ClampMax = "1.0")) float Stiffness = 1.0f;
	UPROPERTY(EditAnywhere, Category = "Miyura", meta = (ClampMin = "1.0", ClampMax = "1000.0")) float MaxStretchRatio = 1.1f;
};

UENUM(BlueprintType)
enum class EMiyuraColliderShape : uint8
{
	Sphere,
	Capsule,
	TaperedCapsule UMETA(DisplayName = "Tapered capsule"),
	Box,
	Plane
};

/**
 * Native collision primitive: attached to a bone, or a static world primitive when Bone is None.
 * Local is the primitive frame relative to the bone's reference pose (world: a world transform). In that frame:
 * Sphere P0 + Radii.X; Capsule P0-P1 + Radii.X; Tapered capsule Radii.X at P0, Radii.Y at P1; Box centre P0, half extents
 * Radii; Plane point P0, outward normal P1. Centimetres.
 */
USTRUCT(BlueprintType)
struct MIYURARUNTIME_API FMiyuraColliderPrimitive
{
	GENERATED_BODY()
	UPROPERTY(EditAnywhere, Category = "Miyura") FName Bone;
	UPROPERTY(EditAnywhere, Category = "Miyura") EMiyuraColliderShape Shape = EMiyuraColliderShape::Sphere;
	UPROPERTY(EditAnywhere, Category = "Miyura") FTransform Local;
	UPROPERTY(EditAnywhere, Category = "Miyura") FVector P0 = FVector::ZeroVector;
	UPROPERTY(EditAnywhere, Category = "Miyura") FVector P1 = FVector::ZeroVector;
	UPROPERTY(EditAnywhere, Category = "Miyura") FVector Radii = FVector(5.0, 5.0, 5.0);
	/** 0 = the rig's zone of the bone (world: every zone) */
	UPROPERTY(EditAnywhere, Category = "Miyura", meta = (Bitmask, BitmaskEnum = "/Script/MiyuraRuntime.EMiyuraZone")) int32 Zones = 0;
};

/** Session configuration (maps onto MiyuraRigSessionConfig). */
USTRUCT(BlueprintType)
struct MIYURARUNTIME_API FMiyuraSessionSettings
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura")
	EMiyuraTimePolicy Policy = EMiyuraTimePolicy::SubstepFixed;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura", meta = (ClampMin = "1", ClampMax = "64"))
	int32 MaxSubsteps = 4;

	/** Longest frame step in seconds; the excess time is dropped so a hitch cannot blow the simulation up. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura", meta = (ClampMin = "0.001", ClampMax = "1.0"))
	float MaxDtClamp = 0.1f;

	/** Below about 15 fps the physics cannot keep up: drop the time it is late instead of replaying it fast once the frame
	 *  rate recovers. Turn off only for offline rendering at a fixed frame rate. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura")
	bool bDropLateTime = true;

	/** 1 = full translational inertia of the root motion, 0 = follow the root rigidly. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura", meta = (ClampMin = "0.0", ClampMax = "1.0"))
	float RootLinearInertiaScale = 1.0f;

	/** 1 = full rotational inertia of the root motion, 0 = follow the root rigidly. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura", meta = (ClampMin = "0.0", ClampMax = "1.0"))
	float RootAngularInertiaScale = 1.0f;

	/** Silent warm-up steps after every reset, so the start pose settles first. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Miyura", meta = (ClampMin = "0", ClampMax = "600"))
	int32 WarmupSteps = 0;
};

/**
 * Miyura rig asset: naming rules, presets (schema v2), manual chain edits and the session configuration.
 * The asset only stores settings; the node builds one rig session per animation instance from an immutable snapshot.
 */
UCLASS(BlueprintType)
class MIYURARUNTIME_API UMiyuraRigAsset : public UDataAsset
{
	GENERATED_BODY()

public:
	UMiyuraRigAsset();

	/** Direction of the bone segments in the skeleton's local frame */
	UPROPERTY(EditAnywhere, Category = "Host", AdvancedDisplay)
	EMiyuraBoneAxis BoneAxis = EMiyuraBoneAxis::PlusX;

	/** Host-space reference origin (centimetres), normally zero */
	UPROPERTY(EditAnywhere, Category = "Host", AdvancedDisplay)
	FVector ReferenceOrigin = FVector::ZeroVector;

	/** World up in component space */
	UPROPERTY(EditAnywhere, Category = "Host", AdvancedDisplay)
	FVector WorldUp = FVector(0.0, 0.0, 1.0);

	/** Naming rules (rig/presets/naming_rules.json, schema_version 2) */
	UPROPERTY(EditAnywhere, Category = "Rules", AdvancedDisplay, meta = (MultiLine = "true"))
	FString RulesJson;

	/** Preset library (rig/presets/default_presets.json, schema_version 2) */
	UPROPERTY(EditAnywhere, Category = "Presets", AdvancedDisplay, meta = (MultiLine = "true"))
	FString PresetsJson;

	UPROPERTY(EditAnywhere, Category = "Presets")
	EMiyuraFabricTier FabricTier = EMiyuraFabricTier::CottonLinen;

	/** Pure topology: ignore bone names, discover chains and body zones from the skeleton and skin only */
	UPROPERTY(EditAnywhere, Category = "Manual")
	bool bStripNames = false;

	/** Bones added as chain roots */
	UPROPERTY(EditAnywhere, Category = "Manual")
	TArray<FName> ManualChainRoots;

	/** Chain roots removed together with their sub-trees */
	UPROPERTY(EditAnywhere, Category = "Manual")
	TArray<FName> ExcludedChainRoots;

	UPROPERTY(EditAnywhere, Category = "Manual")
	TArray<FMiyuraChainOverride> ChainOverrides;

	/** Fit body colliders to the cached skin of SourceMesh (four zones: head, torso+legs, upper arm, forearm+hand) */
	UPROPERTY(EditAnywhere, Category = "Colliders")
	bool bMeshFit = true;

	/** Build without the push-out stage */
	UPROPERTY(EditAnywhere, Category = "Colliders", AdvancedDisplay)
	bool bDisablePushout = false;

	/** Build without cloth sheets (every column simulates as a plain chain) */
	UPROPERTY(EditAnywhere, Category = "Colliders", AdvancedDisplay)
	bool bDisableSheets = false;

	/** Session ground plane (horizontal, world Z = GroundHeight) */
	UPROPERTY(EditAnywhere, Category = "Ground")
	bool bGround = false;

	/** Ground height (centimetres, world Z) */
	UPROPERTY(EditAnywhere, Category = "Ground", meta = (EditCondition = "bGround"))
	double GroundHeight = 0.0;

	/** Ground margin (centimetres) */
	UPROPERTY(EditAnywhere, Category = "Ground", meta = (EditCondition = "bGround", ClampMin = "0.0"))
	double GroundMargin = 1.2;

	UPROPERTY(EditAnywhere, Category = "Session")
	FMiyuraSessionSettings Session;

	// ---- Colliders and chains
	/** Overrides of fitted colliders (disable, radius, margin); the disable / restore buttons write this list */
	UPROPERTY(EditAnywhere, Category = "Colliders")
	TArray<FMiyuraColliderOverride> ColliderOverrides;

	/** Zones the "Disable Colliders In Zones" button switches off */
	UPROPERTY(EditAnywhere, Category = "Colliders", meta = (Bitmask, BitmaskEnum = "/Script/MiyuraRuntime.EMiyuraZone"))
	int32 ZonesToDisable = 0;

	/** Native primitives on bones or in the world */
	UPROPERTY(EditAnywhere, Category = "Colliders")
	TArray<FMiyuraColliderPrimitive> NativeColliders;

	/** Per-chain collision filters */
	UPROPERTY(EditAnywhere, Category = "Manual")
	TArray<FMiyuraChainFilter> ChainFilters;

	// ---- Extensions (expert)
	/** Extensions the linked library offers; Automatic keeps the rig's default for new projects */
	UPROPERTY(EditAnywhere, EditFixedSize, Category = "Extensions", AdvancedDisplay)
	TArray<FMiyuraExtensionSetting> Extensions;

	/** Instance-level extension fields */
	UPROPERTY(EditAnywhere, Category = "Extensions", AdvancedDisplay)
	TArray<FMiyuraExtensionField> ExtensionFields;

	/** X5 reference bones (each needs a preset with x5.blend_weight above 0) */
	UPROPERTY(EditAnywhere, Category = "Extensions", AdvancedDisplay)
	TArray<FMiyuraReferenceBone> ReferenceBones;

	/** Declared X2 links; chains no declaration touches keep the automatic links */
	UPROPERTY(EditAnywhere, Category = "Extensions", AdvancedDisplay)
	TArray<FMiyuraX2Link> X2Links;

	/** Build-time frame interval of the frame-based extension fields (X5 thresholds and fades), seconds; 0 = the project's fixed
	 *  frame rate when it uses one, else the rig default (1/30 s) */
	UPROPERTY(EditAnywhere, Category = "Extensions", AdvancedDisplay, meta = (ClampMin = "0.0", ClampMax = "1.0"))
	float NominalFrameDt = 0.0f;

	/** `.miyura` document ("miyura.asset/3", or "/2"); when set the model comes from it and no analysis runs. The rig reads it:
	 *  the compact form is rebuilt from its recipe, the full form runs its stored model. */
	UPROPERTY(EditAnywhere, Category = "Asset", AdvancedDisplay, meta = (MultiLine = "true"))
	FString AssetText;

	/** Read-only summary of the loaded document */
	UPROPERTY(VisibleAnywhere, Transient, Category = "Asset", meta = (MultiLine = "true"))
	FString AssetInfo;

	/** 0.1.1 data found in Rules / Presets / Asset text (checked on load and on edit). Nothing converts until Migrate Legacy Data;
	 *  to reproduce a 0.1.1 shot exactly, use the archived 0.1.1 plugin. */
	UPROPERTY(VisibleAnywhere, Transient, Category = "Migration")
	FString LegacyStatus;

	/** Report of the last migration (miyura.migration/1: converted / approximate / not_preserved per item) */
	UPROPERTY(VisibleAnywhere, Category = "Migration", meta = (MultiLine = "true"))
	FString MigrationReport;

	/** The texts as they were before the migration, kept for going back */
	UPROPERTY(EditAnywhere, Category = "Migration", AdvancedDisplay, meta = (MultiLine = "true"))
	FString LegacyRulesJson;
	UPROPERTY(EditAnywhere, Category = "Migration", AdvancedDisplay, meta = (MultiLine = "true"))
	FString LegacyPresetsJson;
	UPROPERTY(EditAnywhere, Category = "Migration", AdvancedDisplay, meta = (MultiLine = "true"))
	FString LegacyAssetText;

	/** Which texts hold 0.1.1 (schema 1) data: "rules", "presets", "asset", comma separated; empty when none */
	FString DetectLegacy() const;

	// ---- editor-time caches: skin (mesh fit) and the bones animated by the reference clip
	UPROPERTY() TArray<FName> SkinBoneNames;
	UPROPERTY() TArray<FVector> SkinPositions;
	UPROPERTY() TArray<int32> SkinWeightOffsets;
	UPROPERTY() TArray<int32> SkinWeightBones;
	UPROPERTY() TArray<float> SkinWeights;

	UPROPERTY(VisibleAnywhere, Category = "Sources")
	TArray<FName> AnimatedBones;

	/** Result of the presets check (empty = accepted) */
	UPROPERTY(VisibleAnywhere, Transient, Category = "Presets")
	FString PresetsStatus;

#if WITH_EDITORONLY_DATA
	/** Feel of the chain presets (hair, ribbons, accessories), the same sliders as in Blender. Skirts and capes take Fabric Tier.
	 *  Changes reach a running preview at once. No effect while Asset Text is set. */
	UPROPERTY(EditAnywhere, EditFixedSize, Transient, Category = "Feel", meta = (TitleProperty = "Preset"))
	TArray<FMiyuraFeel> Feel;

	/** Chain presets the last Analyze used; the panel shows these first */
	UPROPERTY() TArray<FName> UsedPresets;

	UPROPERTY(EditAnywhere, Category = "Files", meta = (FilePathFilter = "miyura|json"))
	FFilePath ImportFile;

	UPROPERTY(EditAnywhere, Category = "Files", meta = (FilePathFilter = "miyura|json"))
	FFilePath ExportFile;

	/** Export the full form (stored model, independent of the rule version, not editable after loading) instead of the compact one */
	UPROPERTY(EditAnywhere, Category = "Files", AdvancedDisplay)
	bool bExportFullAsset = false;

	/** Write floats as hexadecimal (bit-exact, easy to diff) instead of shortest decimal */
	UPROPERTY(EditAnywhere, Category = "Files", AdvancedDisplay)
	bool bExportHexFloats = false;

	/** Skeleton and skin come from this mesh (analysis, diagnostics) */
	UPROPERTY(EditAnywhere, Category = "Sources")
	TSoftObjectPtr<USkeletalMesh> SourceMesh;

	/** Optional reference clip: bones whose keys leave the reference pose are flagged as animated */
	UPROPERTY(EditAnywhere, Category = "Sources")
	TSoftObjectPtr<UAnimSequence> ReferenceAnimation;

	/** Analyze output (read-only): summary, session identity, per-chain status, overrides, collider sources, warnings,
	 *  automatic extension configuration, cloth bone mapping */
	UPROPERTY(VisibleAnywhere, Transient, Category = "Diagnostics", meta = (MultiLine = "true"))
	FString DiagnosticsText;

	/** Build report of the last Analyze (miyura.report/1 JSON) */
	UPROPERTY(Transient)
	FString LastReportJson;

	/** Export Diagnostics writes the table here and the JSON report next to it (.report.json) */
	UPROPERTY(EditAnywhere, Category = "Diagnostics", meta = (FilePathFilter = "txt"))
	FFilePath DiagnosticsFile;
#endif

#if WITH_EDITOR
	/** Feel of every chain preset back to the shipped values; the other preset fields stay */
	UFUNCTION(CallInEditor, Category = "Feel", meta = (DisplayName = "Reset Feel"))
	void ResetFeel();
	/** One slider (0 soft, 1 settle, 2 float, 3 swing limit) back to the shipped preset */
	void ResetFeelSlider(FName Preset, int32 Slider);
	/** The list of presets, or which of them are used, changed */
	FSimpleMulticastDelegate OnFeelLayoutChanged;

	/** Read ImportFile: a `.miyura` goes to AssetText, anything else is taken as a presets document */
	UFUNCTION(CallInEditor, Category = "Files")
	void ImportPresetsFromFile();

	/** Write PresetsJson to ExportFile (UTF-8, no BOM) */
	UFUNCTION(CallInEditor, Category = "Files")
	void ExportPresetsToFile();

	/** Build from the current settings and write the model as a `.miyura` (miyura.asset/3) to ExportFile; the rig writes the text */
	UFUNCTION(CallInEditor, Category = "Files")
	void ExportMiyuraAsset();

	/** Clear AssetText and go back to analysis mode */
	UFUNCTION(CallInEditor, Category = "Asset")
	void ClearAssetText();

	/** Switch every fitted collider off (written to Collider Overrides; Restore All Colliders undoes it) */
	UFUNCTION(CallInEditor, Category = "Colliders")
	void DisableAllColliders();

	/** Switch off the fitted colliders of the zones in Zones To Disable */
	UFUNCTION(CallInEditor, Category = "Colliders")
	void DisableCollidersInZones();

	/** Remove every collider override */
	UFUNCTION(CallInEditor, Category = "Colliders")
	void RestoreAllColliders();

	/** Fill Reference Bones from the rig's suggestion (head / torso / pelvis by body zone) */
	UFUNCTION(CallInEditor, Category = "Extensions")
	void SuggestReferenceBones();

	/** Fill X2 Links from the rig's suggestion (same-anchor sibling chains in ring order) */
	UFUNCTION(CallInEditor, Category = "Extensions")
	void SuggestX2Links();

	/** Back to automatic: every extension Automatic, no fields, links, reference bones or custom frame interval */
	UFUNCTION(CallInEditor, Category = "Extensions")
	void ResetExtensionsToAutomatic();

	/** Session settings back to the library's defaults */
	UFUNCTION(CallInEditor, Category = "Session")
	void ResetSessionToLibraryDefaults();

	/** Convert the 0.1.1 texts LegacyStatus names (rules / presets schema 1 -> 2; a miyura.asset/1 with its editor binding -> a
	 *  compact miyura.asset/3 on the SourceMesh skeleton). The originals go to the Legacy* fields; the report to MigrationReport. */
	UFUNCTION(CallInEditor, Category = "Migration")
	void MigrateLegacyData();

	/** Replace rules and presets with the plugin's shipped schema v2 files */
	UFUNCTION(CallInEditor, Category = "Files")
	void RestoreDefaults();

	/** Re-extract the skin (LOD0) from SourceMesh and the animated bones from ReferenceAnimation */
	UFUNCTION(CallInEditor, Category = "Sources")
	void RefreshSourceCaches();

	/** Build with the SourceMesh skeleton and write the chain / sheet / cloth bone report to DiagnosticsText */
	UFUNCTION(CallInEditor, Category = "Diagnostics")
	void Analyze();

	/** Analyze, then write the table and the JSON report to Diagnostics File */
	UFUNCTION(CallInEditor, Category = "Diagnostics")
	void ExportDiagnostics();

	/** Build with the SourceMesh skeleton (editor tools; Sk / Skin must outlive Rt) */
	bool BuildEditorRuntime(MiyuraHost::RigRuntime& Rt, MiyuraHost::SkeletonData& Sk, MiyuraHost::SkinData& Skin, FString& OutError,
	                        MiyuraHost::BuildReport* Report = nullptr);
	void UpdateAssetInfo();
#endif

	/** Settings -> build input (skeleton / skin pointers stay empty) */
	/** The declarations of the asset (extensions, colliders, filters, reference bones, X2 links, frame interval) */
	void FillDeclarations(MiyuraHost::BuildInput& In) const;
#if WITH_EDITOR
	void DisableCollidersMatching(int32 ZoneMask);
#endif
	void FillBuildInput(MiyuraHost::BuildInput& In, MiyuraHost::SkinData& OutSkin, std::vector<std::string>& OutSkinBones,
	                    std::vector<std::string>& OutAnimated) const;
	/** Put the HAS_ANIMATION / IS_DEFORM flags on the skeleton; true when the cached skin matches the skeleton and may go to the rig */
	static bool ApplySourceFlags(MiyuraHost::SkeletonData& Sk, const std::vector<std::string>& SkinBones, const MiyuraHost::SkinData& Skin,
	                             const std::vector<std::string>& Animated);

	// ---- thread-safe snapshot (animation worker threads)
	/** Read the extension list from the linked library, keeping the modes set so far (by key) */
	void RefreshExtensionList();

	FMiyuraSnapshotPtr GetSnapshot() const;
	uint32 GetSnapshotSerial() const { return SnapshotSerial.GetValue(); }
	void RefreshSnapshot();

	virtual void PostInitProperties() override;
	virtual void PostLoad() override;
#if WITH_EDITOR
	virtual void PostEditChangeProperty(FPropertyChangedEvent& PropertyChangedEvent) override;
	virtual void PostEditUndo() override;
#endif

private:
	/** Presets text with the chosen fabric tier on every cloth-sheet preset; OutError set when the document is unusable */
	FString BuildEffectivePresetsJson(FString* OutError = nullptr) const;
	static bool LoadPluginDefaultText(const TCHAR* FileName, FString& Out);
#if WITH_EDITORONLY_DATA
	static const TMap<FName, MiyuraHost::FeelFields>& ShippedFeel();
	/** Feel from Presets Json */
	void ReadFeel();
	/** The sliders of Feel that differ from what Presets Json gives, written into it */
	void WriteFeel();
#endif

	mutable FCriticalSection SnapshotLock;
	FMiyuraSnapshotPtr Snapshot;
	FThreadSafeCounter SnapshotSerial;
	uint32 Revision = 0;
};
