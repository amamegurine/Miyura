// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include "CoreMinimal.h"
#include "MiyuraRigGlue.h"

struct FMiyuraAssetSnapshot
{
	uint32 TopologyRevision = 0;  // 变化时必须重建会话
	uint32 ParamRevision = 0;     // 仅参数变化时先尝试热更新
	MiyuraHost::BuildInput Input;  // skeleton / skin 指针为空，由节点在使用前填入
	// [宿主对齐] 编辑期缓存：蒙皮（网格拟合）与骨名、参考动作里有轨道的骨骼
	MiyuraHost::SkinData Skin;
	std::vector<std::string> SkinBones;
	std::vector<std::string> AnimatedBones;
};

using FMiyuraSnapshotPtr = TSharedPtr<const FMiyuraAssetSnapshot, ESPMode::ThreadSafe>;
