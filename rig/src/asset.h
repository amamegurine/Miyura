// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// （rig ABI 1.3）：角色资产 .miyura 的导出与读入（第 12 节）。
// 格式层（信封、model 子树）在 documents.cpp；本模块负责：
//   导出：已构建模型 -> AssetDocument（bone_table = 碰撞骨表，model / 扩展块原样）+ editor.miyura_rig；
//   读入：解析 -> 核心校验 -> 按名字绑定宿主骨架 -> 静止几何核对 -> 资产模式的 BuiltModel。
#pragma once
#include <cstddef>
#include <cstdint>
#include <string>

#include "errors.h"

struct MiyuraRigContext;

namespace miyura_rig {

// editor.miyura_rig 的格式修订号（本库读写的唯一值；更新的读入报 CODE_ASSET_NO_BINDING）
constexpr uint32_t kAssetEditorFormat = 1;

struct AssetExportOptions {
    bool hex_f32 = false;      // float_encoding = "hex_f32"
    bool no_sources = false;   // 不写 editor.miyura_rig.sources
};

// 前置：上下文有已构建模型（分析模式 build_model 成功，或资产模式）。失败不改 out。
bool export_asset(const MiyuraRigContext& ctx, const AssetExportOptions& opt, std::string& out, Error& err);

struct AssetImportOptions {
    float rest_warn_m = 1e-5f;  // 静止几何偏差的警告阈值（权威米）
    float rest_fail_m = 1e-3f;  // 拒收阈值；allow_rest_mismatch 时只计数
    bool allow_rest_mismatch = false;
};

// 前置：宿主约定与骨架已载入。成功后上下文进入资产模式（built = 资产模型），并恢复 editor 区里的
// 规则 / 预设原文、手工覆盖与实例级扩展设置（不触发重新派生）。失败原子：上下文不变。
bool import_asset(MiyuraRigContext& ctx, const char* data, size_t len, const AssetImportOptions& opt, Error& err);

}  // namespace miyura_rig
