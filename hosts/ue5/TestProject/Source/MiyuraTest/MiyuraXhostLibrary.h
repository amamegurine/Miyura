// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include "CoreMinimal.h"
#include "Kismet/BlueprintFunctionLibrary.h"
#include "MiyuraXhostLibrary.generated.h"

class UMiyuraRigAsset;
class USkeletalMesh;
class UAnimSequence;
class UAnimBlueprint;

UCLASS()
class UMiyuraXhostLibrary : public UBlueprintFunctionLibrary
{
	GENERATED_BODY()
public:
	/** 新建（瞬态）Miyura 物理资产：插件默认规则 / 预设；AssetFile 非空时读入为资产模式；RefAnim 非空时作为 Reference Animation（动画骨标志） */
	UFUNCTION(BlueprintCallable, Category = "Miyura|Xhost")
	static UMiyuraRigAsset* MakeRigAsset(USkeletalMesh* SourceMesh, UAnimSequence* RefAnim, const FString& AssetFile, bool bMeshFit, bool bGround,
	                                     double GroundHeightCm, FString& OutInfo);

	/** 属性改动后刷新快照（脚本里 set_editor_property 不走 PostEditChange） */
	UFUNCTION(BlueprintCallable, Category = "Miyura|Xhost")
	static void Refresh(UMiyuraRigAsset* Asset);

	/** 编辑期建模诊断（与 Details「Analyze」同一份文本） */
	UFUNCTION(BlueprintCallable, Category = "Miyura|Xhost")
	static FString Diagnose(UMiyuraRigAsset* Asset);

	/**
	 * 逐帧跑会话并导出全部骨骼世界矩阵（与动画节点同一条会话路径：组件空间采样 -> step_online -> 按输出槽位写回）。
	 * 帧 f 的动画时间 = clamp(f - AnimFrame0, 0, 动画末帧) / Fps；帧号 = 场景帧号、首帧不强制重置（与 Blender 烘焙同口径）；LiftCm[k]（可空）为第 k 帧场景层抬升（世界 Z，厘米）。
	 * 输出：OutBase.bin（float64 [F x N x 16]，FMatrix 内存布局，UE 世界厘米）+ OutBase.json（骨名、帧号、约定说明）。
	 */
	UFUNCTION(BlueprintCallable, Category = "Miyura|Xhost")
	static bool DumpPoses(UMiyuraRigAsset* Asset, USkeletalMesh* Mesh, UAnimSequence* Anim, int32 FirstFrame, int32 LastFrame, int32 AnimFrame0,
	                      float Fps, const TArray<float>& LiftCm, const FString& OutBase, FString& OutInfo);

	/** 诊断：把资产的蒙皮缓存与动画骨列表写成 JSON（与 Blender 交给 rig 的蒙皮逐顶点对照） */
	UFUNCTION(BlueprintCallable, Category = "Miyura|Xhost")
	static bool DumpSkin(UMiyuraRigAsset* Asset, const FString& OutPath);

	/** 把 DumpPoses 的结果写成 AnimSequence（世界 -> 局部；根骨含场景层抬升），跳过前 SkipFrames 帧（预热段），供 MRQ 渲染 */
	UFUNCTION(BlueprintCallable, Category = "Miyura|Xhost")
	static UAnimSequence* PosesToAnimSequence(USkeletalMesh* Mesh, const FString& DumpBase, const FString& PackagePath, const FString& Name,
	                                          float Fps, int32 SkipFrames, FString& OutInfo);
};
