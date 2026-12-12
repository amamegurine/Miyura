// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 建模期上下文：规则、预设与 全部建模状态。
#pragma once
#include "preset.h"
#include "rigmodel.h"
#include "rules.h"

struct MiyuraRigContext {
    miyura_rig::RuleSet rules;
    miyura_rig::PresetSet presets;
    miyura_rig::ModelState model;
    std::string rules_text;  // 最近一次成功载入的规则 JSON 原文（导出 .miyura 的 editor.sources.rules）
};
