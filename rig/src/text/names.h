// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace miyura_rig {

enum class Side : uint8_t { None = 0, Left = 1, Right = 2 };

struct Token {
    std::string text;       // UTF-8
    bool is_number = false;  // 全部由 ASCII 数字组成
    uint64_t number = 0;     // is_number 时的数值；超过 10^18 时饱和为 10^18
};

struct NormalizedName {
    std::string full;                  // 归一化全名（UTF-8）
    std::vector<uint32_t> full_cps;    // 同上，码点序列
    std::vector<Token> tokens;
    Side side = Side::None;
    bool side_conflict = false;
    bool had_invalid_utf8 = false;
};

NormalizedName normalize_name(std::string_view utf8);

// 对模式文本做与全名相同的字符折叠（全角转半角、小写、分隔符折叠、首尾去空格）。
// 保留 '*' 与 '?'（含它们的全角形式折叠后的结果）。不切词元、不识别侧。
std::vector<uint32_t> fold_text(std::string_view utf8, bool* had_invalid_utf8 = nullptr);

// Key under which a bone name and the name Unreal gives it on FBX import compare equal; used to bind assets only when
// the exact name is missing. Never a display name, and not the folding of the naming rules (case is kept).
std::string canonical_bone_key(std::string_view utf8);

}  // namespace miyura_rig
