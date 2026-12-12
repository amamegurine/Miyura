// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 4.1 名字归一化。
// 流程（全部是确定的码点级变换，不依赖区域设置，不含 Unicode 数据表）：
//  1. UTF-8 解码；非法字节逐字节替换为 U+FFFD，并置 had_invalid_utf8。
//  2. 全角 ASCII U+FF01..U+FF5E 转半角（减 0xFEE0）；U+3000 全角空格转空格。
//  3. ASCII 大写转小写。
//  4. 空格、'_'、'.'、'-' 视为分隔符；连续分隔符折叠为一个空格，首尾分隔符去掉 -> full。
//  5. 词元化：full 按空格切开；再在“ASCII 数字”与“非 ASCII 数字”的交界处继续切开
//     （例如 tail1 -> tail、1；後髪2 -> 後髪、2）。纯数字词元标记 is_number。
//  6. 左右侧识别：词元恰为 l / r / left / right / 左 / 右 时整个词元作为侧标记移除；
//     非纯数字词元以 左 / 右 开头或结尾且长度大于 1 码点时，剥掉这一个码点并记录侧。
//     同时出现左与右标记时 side = None 且 side_conflict = true。
//  full 保留侧标记（供通配符匹配）；tokens 不含侧标记。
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

}  // namespace miyura_rig
