// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 对已解析的 JSON 文档做逐字段校验时用的小工具：维护 JSON 指针路径，统一生成错误记录。
#pragma once
#include <cmath>
#include <initializer_list>
#include <string>
#include <vector>

#include "errors.h"
#include "json.h"

namespace miyura_rig {

class Schema {
public:
    explicit Schema(Error& e) : err_(e) {}

    void push(const std::string& t) { path_.push_back(t); }
    void push_index(size_t i) { path_.push_back(std::to_string(i)); }
    void pop() { path_.pop_back(); }

    // 记录错误（路径取当前路径），返回 false 便于直接 return
    bool fail(uint32_t code, const json::Value* at = nullptr) {
        err_.code = code;
        std::string p;
        for (const auto& t : path_) pointer_append(p, t);
        err_.path = p;
        if (at) err_.offset = at->offset;
        return false;
    }
    bool fail_key(uint32_t code, const std::string& key, const json::Value* at = nullptr) {
        push(key);
        bool r = fail(code, at);
        pop();
        return r;
    }

    bool object(const json::Value& v) {
        return v.type == json::Type::Object ? true : fail(CODE_TYPE_MISMATCH, &v);
    }
    bool array(const json::Value& v) {
        return v.type == json::Type::Array ? true : fail(CODE_TYPE_MISMATCH, &v);
    }
    bool string(const json::Value& v, std::string& out, size_t max_bytes, bool non_empty) {
        if (v.type != json::Type::String) return fail(CODE_TYPE_MISMATCH, &v);
        if (non_empty && v.s.empty()) return fail(CODE_EMPTY_VALUE, &v);
        if (v.s.size() > max_bytes) return fail(CODE_LIMIT_EXCEEDED, &v);
        out = v.s;
        return true;
    }
    // 未知字段报错（不忽略）
    bool known_fields(const json::Value& obj, std::initializer_list<const char*> allowed) {
        for (size_t i = 0; i < obj.keys.size(); ++i) {
            bool ok = false;
            for (const char* a : allowed)
                if (obj.keys[i] == a) { ok = true; break; }
            if (!ok) return fail_key(CODE_UNKNOWN_FIELD, obj.keys[i], &obj.vals[i]);
        }
        return true;
    }
    // 必填字段；缺失时报错并把路径指向该字段
    const json::Value* require(const json::Value& obj, const char* key) {
        const json::Value* v = obj.find(key);
        if (!v) { fail_key(CODE_MISSING_REQUIRED, key, &obj); return nullptr; }
        return v;
    }
    bool finite_float(const json::Value& v, float& out) {
        if (v.type != json::Type::Number) return fail(CODE_TYPE_MISMATCH, &v);
        out = v.f;
        return true;  // 解析器已保证有限
    }
    bool uint_in(const json::Value& v, uint64_t lo, uint64_t hi, uint64_t& out) {
        if (v.type != json::Type::Number) return fail(CODE_TYPE_MISMATCH, &v);
        uint64_t m;
        if (!v.as_uint64(m)) {
            // 整数词法但为负或过大 -> 范围；带小数或指数 -> 类型
            return fail(v.integral ? CODE_OUT_OF_RANGE : CODE_TYPE_MISMATCH, &v);
        }
        if (m < lo || m > hi) return fail(CODE_OUT_OF_RANGE, &v);
        out = m;
        return true;
    }

    Error& err_ref() { return err_; }

private:
    Error& err_;
    std::vector<std::string> path_;
};

}  // namespace miyura_rig
