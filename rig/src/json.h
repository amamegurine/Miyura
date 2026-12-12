// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 严格 JSON 解析器（RFC 8259）。
// 严格模式：拒绝尾逗号、注释、重复键、非法 UTF-8、未配对代理、前导零、非有限数；
// 嵌套深度上限 kMaxDepth；文档大小上限 kMaxBytes。允许（忽略）文档开头的一个 UTF-8 BOM。
// 数字：词法按 RFC 8259 校验后，用 std::from_chars 直接解析为 float（不经 double）；
// 无小数点与指数的词法另外解析为 64 位整数幅值。float 上溢或下溢到不可表示（from_chars 报
// result_out_of_range）一律报错 CODE_JSON_NUMBER_OUT_OF_RANGE。
#pragma once
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "errors.h"

namespace miyura_rig {
namespace json {

constexpr size_t kMaxDepth = 64;                 // 数组/对象的最大嵌套层数（顶层容器为第 1 层）
constexpr size_t kMaxBytes = size_t(16) << 20;   // 16 MiB

enum class Type : uint8_t { Null, Bool, Number, String, Array, Object };

struct Value {
    Type type = Type::Null;
    bool b = false;
    // Number
    float f = 0.0f;           // from_chars 直接得到的 binary32
    bool integral = false;    // 词法上无 '.'、'e'、'E'
    bool negative = false;    // 词法上以 '-' 开头
    bool mag_fits = false;    // integral 时，幅值是否能放进 uint64
    uint64_t mag = 0;         // integral 且 mag_fits 时的幅值
    // String
    std::string s;
    // Array / Object（对象成员保持文档顺序；keys 与 vals 平行）
    std::vector<Value> arr;
    std::vector<std::string> keys;
    std::vector<Value> vals;
    size_t offset = 0;        // 该值在文本中的起始字节偏移

    const Value* find(std::string_view key) const;  // 仅对象；找不到返回 nullptr
    bool as_int64(int64_t& out) const;              // 仅整数词法且能放进 int64
    bool as_uint64(uint64_t& out) const;            // 仅整数词法、非负（-0 视为 0）且能放进 uint64
};

struct Options {
    size_t max_depth = kMaxDepth;
    size_t max_bytes = kMaxBytes;
};

// 成功返回 true。失败时 err 写入错误码、字节偏移、行列与 JSON 指针，out 内容未定义。
bool parse(const char* data, size_t len, Value& out, Error& err, const Options& opt = Options());

// 由字节偏移计算 1 起始的行、列（列按字节；\n、\r\n、单独 \r 都算换行）
void line_column(const char* data, size_t len, size_t offset, uint32_t& line, uint32_t& column);

}  // namespace json
}  // namespace miyura_rig
