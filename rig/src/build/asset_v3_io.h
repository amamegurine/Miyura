// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <initializer_list>
#include <string>
#include <vector>

#include "build/asset_v3.h"
#include "text/schema.h"

namespace miyura_rig {

struct Out {  // canonical compact JSON writer
    std::string s;
    bool hex = false;
    std::vector<bool> first;  // per open container: nothing written yet

    void open(char c) {
        s += c;
        first.push_back(true);
    }
    void close(char c) {
        s += c;
        first.pop_back();
    }
    void sep() {
        if (first.empty()) return;
        if (!first.back()) s += ',';
        first.back() = false;
    }
    void key(const char* k) {
        sep();
        s += '"';
        s += k;
        s += "\":";
    }
    void u(uint64_t v) { s += std::to_string(v); }
    void i(int64_t v) { s += std::to_string(v); }
    void f(float v) { put_f32(s, v, hex); }
    void kv_u(const char* k, uint64_t v) { key(k); u(v); }
    void kv_i(const char* k, int64_t v) { key(k); i(v); }
    void kv_str(const char* k, const std::string& v) { key(k); put_json_string(s, v); }
    void floats(const float* p, size_t n) {
        open('[');
        for (size_t k = 0; k < n; ++k) {
            sep();
            f(p[k]);
        }
        close(']');
    }
    void doubles(const double* p, size_t n) {
        open('[');
        for (size_t k = 0; k < n; ++k) {
            sep();
            put_f64(s, p[k]);
        }
        close(']');
    }
    void element() { sep(); }
};

struct Rd {
    Schema sc;
    const char* src;
    size_t len;
    bool hex = false;
    Rd(Error& e, const char* s, size_t n) : sc(e), src(s), len(n) {}

    bool f32(const json::Value& v, float& out) {
        if (hex) {
            if (v.type != json::Type::String) return sc.fail(CODE_TYPE_MISMATCH, &v);
            if (!parse_hex_f32(v.s, out)) return sc.fail(CODE_BAD_PATTERN, &v);
            return true;
        }
        return sc.finite_float(v, out);
    }
    bool f64(const json::Value& v, double& out) {
        if (v.type != json::Type::Number) return sc.fail(CODE_TYPE_MISMATCH, &v);
        if (!parse_f64_at(src, len, v, out)) return sc.fail(CODE_OUT_OF_RANGE, &v);
        return true;
    }
    bool u32(const json::Value& v, uint32_t& out) {
        uint64_t m = 0;
        if (!sc.uint_in(v, 0, 0xFFFFFFFFull, m)) return false;
        out = static_cast<uint32_t>(m);
        return true;
    }
    bool u64(const json::Value& v, uint64_t& out) { return sc.uint_in(v, 0, ~0ull, out); }
    bool i32(const json::Value& v, int32_t& out) {
        if (v.type != json::Type::Number) return sc.fail(CODE_TYPE_MISMATCH, &v);
        int64_t m = 0;
        if (!v.as_int64(m)) return sc.fail(v.integral ? CODE_OUT_OF_RANGE : CODE_TYPE_MISMATCH, &v);
        if (m < INT32_MIN || m > INT32_MAX) return sc.fail(CODE_OUT_OF_RANGE, &v);
        out = static_cast<int32_t>(m);
        return true;
    }
    // Array of exactly n (n == SIZE_MAX: any length up to cap) floats.
    bool floats(const json::Value& v, float* out, size_t n) {
        if (!sc.array(v)) return false;
        if (v.arr.size() != n) return sc.fail(CODE_OUT_OF_RANGE, &v);
        for (size_t k = 0; k < n; ++k) {
            sc.push_index(k);
            if (!f32(v.arr[k], out[k])) return false;
            sc.pop();
        }
        return true;
    }
    bool doubles(const json::Value& v, double* out, size_t n) {
        if (!sc.array(v)) return false;
        if (v.arr.size() != n) return sc.fail(CODE_OUT_OF_RANGE, &v);
        for (size_t k = 0; k < n; ++k) {
            sc.push_index(k);
            if (!f64(v.arr[k], out[k])) return false;
            sc.pop();
        }
        return true;
    }
    const json::Value* field(const json::Value& obj, const char* k) { return sc.require(obj, k); }
    // Keys outside `allowed` and the table are refused.
    bool keys(const json::Value& obj, const AssetFieldTable* t, std::initializer_list<const char*> allowed) {
        for (size_t i = 0; i < obj.keys.size(); ++i) {
            bool ok = false;
            for (const char* a : allowed) ok = ok || obj.keys[i] == a;
            for (uint32_t k = 0; t && k < t->count && !ok; ++k) ok = obj.keys[i] == t->fields[k].name;
            if (!ok) return sc.fail_key(CODE_UNKNOWN_FIELD, obj.keys[i], &obj.vals[i]);
        }
        return true;
    }
    bool fields(const json::Value& obj, const AssetFieldTable& t, void* dst) {
        unsigned char* base = static_cast<unsigned char*>(dst);
        for (uint32_t k = 0; k < t.count; ++k) {
            const AssetField& fd = t.fields[k];
            if (fd.with_flag != 0u && obj.find(fd.name) == nullptr) continue;
            const json::Value* v = field(obj, fd.name);
            if (!v) return false;
            sc.push(fd.name);
            unsigned char* p = base + fd.offset;
            const bool arr = fd.count > 1;
            if (arr && !sc.array(*v)) return false;
            if (arr && v->arr.size() != fd.count) return sc.fail(CODE_OUT_OF_RANGE, v);
            for (uint32_t j = 0; j < fd.count; ++j) {
                const json::Value& e = arr ? v->arr[j] : *v;
                if (arr) sc.push_index(j);
                switch (fd.kind) {
                    case AF_F32: { float x; if (!f32(e, x)) return false; std::memcpy(p + 4u * j, &x, 4); break; }
                    case AF_U32: { uint32_t x; if (!u32(e, x)) return false; std::memcpy(p + 4u * j, &x, 4); break; }
                    case AF_I32: { int32_t x; if (!i32(e, x)) return false; std::memcpy(p + 4u * j, &x, 4); break; }
                    default: { uint64_t x; if (!u64(e, x)) return false; std::memcpy(p + 8u * j, &x, 8); break; }
                }
                if (arr) sc.pop();
            }
            sc.pop();
        }
        return true;
    }
    bool overrides(const json::Value& obj, std::vector<MiyuraColliderOverride>& out) {
        const json::Value* v = field(obj, "collider_overrides");
        if (!v) return false;
        sc.push("collider_overrides");
        if (!sc.array(*v)) return false;
        if (v->arr.size() > MIYURA_MAX_COLLIDERS * 64u) return sc.fail(CODE_LIMIT_EXCEEDED, v);  // one per column on a sheet
        out.assign(v->arr.size(), MiyuraColliderOverride{});
        for (size_t i = 0; i < v->arr.size(); ++i) {
            sc.push_index(i);
            if (!sc.object(v->arr[i]) || !keys(v->arr[i], &asset_override_fields(), {"column"})) return false;
            out[i].struct_size = sizeof(MiyuraColliderOverride);
            if (!fields(v->arr[i], asset_override_fields(), &out[i])) return false;
            if (out[i].flags & MIYURA_COLL_OVR_COLUMN) {
                const json::Value* col = field(v->arr[i], "column");
                if (!col || !u32(*col, out[i].column)) return false;
            }
            sc.pop();
        }
        sc.pop();
        return true;
    }
};

inline bool lower_hex(const std::string& s) {
    for (char ch : s)
        if (!((ch >= '0' && ch <= '9') || (ch >= 'a' && ch <= 'f'))) return false;
    return true;
}
inline uint8_t nib(char ch) { return static_cast<uint8_t>(ch <= '9' ? ch - '0' : ch - 'a' + 10); }

inline bool want_string(Rd& r, const json::Value& obj, const char* k, const char* expect) {
    const json::Value* v = r.field(obj, k);
    if (!v) return false;
    r.sc.push(k);
    std::string s;
    if (!r.sc.string(*v, s, 64, true)) return false;
    if (s != expect) return r.sc.fail(CODE_BAD_ENUM, v);
    r.sc.pop();
    return true;
}

// Binds the asset's bone names to the host skeleton, the same way for both forms (asset_bind.cpp): a name the host has
// is bound to it (two host bones of that name: ambiguous); only a name the host lacks is bound by canonical_bone_key,
// and only when one asset name and one host bone have that key. CODE_NONE, CODE_ASSET_BONE_NOT_FOUND or _AMBIGUOUS.
struct BoneBinding {
    std::vector<uint32_t> host;  // asset bone -> host bone
    uint32_t by_key = 0;         // bound by the key, not the exact name
    size_t failed = 0;           // refused: the asset bone
    int32_t host_bone = -1;      // ambiguous: one of the host bones
};
uint32_t bind_asset_bones(const Skeleton& sk, const std::vector<std::string>& names, BoneBinding& out);

// Compact-form reader (asset_v3_compact.cpp), called by asset_v3_load once the envelope, metadata, coordinate system
// and an empty bone table are read. want_ext: the ids and versions metadata lists (params ""); want_digest: T / C / P.
bool asset_v3_load_compact(Context& c, const json::Value& doc, Rd& r, AssetState& st,
                           const std::vector<BuiltModel::ExtBlock>& want_ext, const std::string want_digest[3],
                           uint32_t info_flags, const MiyuraRigAssetImportOptions& opt, Error& err);

// Envelope head shared by both forms: "{" schema, metadata (extension params "" in the compact form), coordinate
// system and float encoding; the caller writes bone_table onwards.
void write_head(Out& o, const Context& c, const BuiltModel& m, const MiyuraDigestSet& dg, bool compact);

// Byte length of the JSON object or array starting at src[at] (strings and escapes skipped); 0 when it does not close.
inline size_t json_value_extent(const char* src, size_t len, size_t at) {
    int depth = 0;
    bool str = false, esc = false;
    for (size_t i = at; i < len; ++i) {
        const char ch = src[i];
        if (str) {
            if (esc) esc = false;
            else if (ch == '\\') esc = true;
            else if (ch == '"') str = false;
            continue;
        }
        if (ch == '"') str = true;
        else if (ch == '{' || ch == '[') ++depth;
        else if ((ch == '}' || ch == ']') && --depth == 0) return i - at + 1;
    }
    return 0;
}

// Binding check of both v3 forms: the full form runs its stored model and the compact form rebuilds on the recipe's
// bone geometry, so neither reads the host's bone tails, and a host without bone tails (UE: the first child's head)
// cannot reproduce the authoring host's. Only the head and the frame are compared; the frame deviation is weighted by
// the asset's own bone length (metres at its tail).
inline double asset_rest_deviation_frame(const Bone& h, const float rest[16], const float tail[3]) {
    const double dt = std::sqrt(static_cast<double>((h.rest[3] - rest[3]) * (h.rest[3] - rest[3]) +
                                                    (h.rest[7] - rest[7]) * (h.rest[7] - rest[7]) +
                                                    (h.rest[11] - rest[11]) * (h.rest[11] - rest[11])));
    const double len = std::sqrt(static_cast<double>((tail[0] - rest[3]) * (tail[0] - rest[3]) +
                                                     (tail[1] - rest[7]) * (tail[1] - rest[7]) +
                                                     (tail[2] - rest[11]) * (tail[2] - rest[11])));
    double dr = 0.0;
    for (int row = 0; row < 3; ++row)
        for (int col = 0; col < 3; ++col)
            dr = std::max(dr, std::fabs(static_cast<double>(h.rest[row * 4 + col] - rest[row * 4 + col])));
    return std::max(dt, dr * len);
}

}  // namespace miyura_rig
