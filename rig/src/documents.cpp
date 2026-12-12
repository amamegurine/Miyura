// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// `.miyura` 文档种类分派、预设库与命名规则表的解析校验实现（接口见 documents.h）。
#include "documents.h"
#include "rigext.h"

#include <charconv>
#include <cmath>
#include <cstring>
#include <limits>
#include <unordered_set>

#include "casefold.h"
#include "schema.h"
#include "miyura/miyura_field_codes.h"
#include "utf8.h"

namespace miyura_rig {

const char* doc_code_message(uint32_t code) {
    switch (code) {
        case DOC_KIND_MISMATCH: return "document kind does not match the expected kind";
        case DOC_UNKNOWN_SCHEMA: return "unknown or unsupported document schema";
        case DOC_NOT_IMPLEMENTED: return "character asset body parsing is not implemented (no longer produced)";
        case DOC_BAD_IDENTIFIER: return "identifier must be 1..64 characters of [a-z0-9._-]";
        case DOC_BAD_PRESET_REF: return "preset reference must be <preset_id> or <library_id>:<preset_id>";
        case DOC_UNSUPPORTED_EXTENSION: return "unknown or unsupported extension / version";
        case DOC_BOM_NOT_ALLOWED: return "document must not start with a UTF-8 BOM";
        case DOC_BAD_ARRAY_LENGTH: return "array length does not match the field definition";
        case DOC_BAD_HEX_FLOAT: return "not an exactly representable C99 hexadecimal binary32 string";
        case DOC_NEGATIVE_ZERO: return "negative zero is not allowed";
        case DOC_BAD_GLOB: return "glob pattern ends with a single unescaped backslash";
        case DOC_BAD_PATTERN_LENGTH: return "pattern must be 1..256 Unicode scalar values";
        case DOC_FORMAT_REVISION_TOO_NEW: return "format_revision is newer than this loader supports";
        case DOC_BAD_PARAMS_HEX: return "extension params must be lowercase hexadecimal with an even number of digits";
        case DOC_BAD_COORDINATE_SYSTEM: return "coordinate_system does not match the required right-handed +Y / +X / meter system";
        case DOC_BAD_BONE_TABLE: return "bone_id must be unique and different from MIYURA_BONE_ID_NONE";
        case DOC_UNSUPPORTED_PROFILE: return "profile_version is not supported";
        case DOC_MODEL_EXT_FIELD: return "model extension key out of range or has unregistered bits";
        default: return code_message(code);
    }
}

// ---------------------------------------------------------------- 基础工具

bool is_valid_identifier(std::string_view s) {
    if (s.empty() || s.size() > kMaxIdLength) return false;
    for (char c : s) {
        bool ok = (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '.' || c == '_' || c == '-';
        if (!ok) return false;
    }
    return true;
}

bool parse_preset_ref(std::string_view s, std::string& library, std::string& preset_id) {
    library.clear();
    preset_id.clear();
    size_t colon = s.find(':');
    if (colon == std::string_view::npos) {
        if (!is_valid_identifier(s)) return false;
        preset_id = std::string(s);
        return true;
    }
    if (s.find(':', colon + 1) != std::string_view::npos) return false;  // 至多一个冒号
    std::string_view lib = s.substr(0, colon), id = s.substr(colon + 1);
    if (!is_valid_identifier(lib) || !is_valid_identifier(id)) return false;  // 空段 / 首尾冒号 / 非法字符
    library = std::string(lib);
    preset_id = std::string(id);
    return true;
}

bool decode_scalars(std::string_view utf8, std::vector<uint32_t>& out) {
    out.clear();
    const unsigned char* p = reinterpret_cast<const unsigned char*>(utf8.data());
    size_t n = utf8.size(), i = 0;
    while (i < n) {
        uint32_t cp = 0;
        size_t k = utf8_decode(p + i, n - i, cp);
        if (k == 0) return false;
        out.push_back(cp);
        i += k;
    }
    return true;
}

void decode_scalars_lossy(std::string_view utf8, std::vector<uint32_t>& out) {
    out.clear();
    const unsigned char* p = reinterpret_cast<const unsigned char*>(utf8.data());
    size_t n = utf8.size(), i = 0;
    while (i < n) {
        uint32_t cp = 0;
        size_t k = utf8_decode(p + i, n - i, cp);
        if (k == 0) { out.push_back(0xFFFDu); ++i; }
        else { out.push_back(cp); i += k; }
    }
}

bool parse_hex_f32(std::string_view s, float& out) {
    // 文法：-?0x(H+|H*\.H+|H+\.)p[+-]?D+。"0x" 与 "p" 只接受小写；十六进制数字大小写皆可。
    size_t i = 0, n = s.size();
    bool neg = false;
    if (i < n && s[i] == '-') { neg = true; ++i; }
    if (i + 1 >= n || s[i] != '0' || s[i + 1] != 'x') return false;
    i += 2;
    auto hexv = [](char c) -> int {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        if (c >= 'A' && c <= 'F') return c - 'A' + 10;
        return -1;
    };
    std::string digs;       // 整数部分 + 小数部分的十六进制数字值（0..15）
    size_t int_digits = 0, frac_digits = 0;
    while (i < n && hexv(s[i]) >= 0) { digs.push_back(static_cast<char>(hexv(s[i]))); ++i; ++int_digits; }
    if (i < n && s[i] == '.') {
        ++i;
        while (i < n && hexv(s[i]) >= 0) { digs.push_back(static_cast<char>(hexv(s[i]))); ++i; ++frac_digits; }
    }
    // H+ | H*\.H+ | H+\.：至少一位数字；整数部分为空时小数部分必须非空（上面的循环已保证 '.' 存在）
    if (int_digits + frac_digits == 0) return false;
    if (i >= n || s[i] != 'p') return false;
    ++i;
    bool eneg = false;
    if (i < n && (s[i] == '+' || s[i] == '-')) { eneg = (s[i] == '-'); ++i; }
    if (i >= n) return false;  // D+ 至少一位
    int64_t e = 0;
    for (; i < n; ++i) {
        if (s[i] < '0' || s[i] > '9') return false;
        if (e < (int64_t(1) << 40)) e = e * 10 + (s[i] - '0');  // 饱和：超大指数只影响“越界”判定，不影响文法
    }
    if (eneg) e = -e;
    int64_t exp2 = e - 4 * static_cast<int64_t>(frac_digits);
    // 去前导零、去尾零（尾零每个 +4 位指数）
    size_t lead = 0;
    while (lead < digs.size() && digs[lead] == 0) ++lead;
    digs.erase(0, lead);
    while (!digs.empty() && digs.back() == 0) { digs.pop_back(); exp2 += 4; }
    if (digs.empty()) {
        out = neg ? -0.0f : 0.0f;  // 数值为零：指数大小无关
        return true;
    }
    if (digs.size() > 16) return false;  // 有效位超过 64，必不能精确落入 binary32
    uint64_t m = 0;
    for (char d : digs) m = (m << 4) | static_cast<uint64_t>(d);
    while ((m & 1u) == 0) { m >>= 1; ++exp2; }
    int bits = 0;
    for (uint64_t t = m; t != 0; t >>= 1) ++bits;
    int64_t top = exp2 + bits - 1;  // 规格化指数
    if (bits > 24 || top > 127 || exp2 < -149) return false;
    double v = std::ldexp(static_cast<double>(m), static_cast<int>(exp2));  // 精确
    float f = static_cast<float>(v);
    out = neg ? -f : f;
    return true;
}

bool format_hex_f32(float v, std::string& out) {
    uint32_t b;
    std::memcpy(&b, &v, 4);
    const bool neg = (b >> 31) != 0;
    const uint32_t ef = (b >> 23) & 0xFFu, mant = b & 0x7FFFFFu;
    out.clear();
    if (ef == 0xFFu) return false;  // inf / nan
    if (neg) out.push_back('-');
    if (ef == 0 && mant == 0) {
        out += "0x0p+0";
        return true;
    }
    int e;
    uint32_t frac24;  // 小数部分左对齐到 24 位（6 个十六进制位）
    if (ef != 0) {
        e = static_cast<int>(ef) - 127;
        frac24 = mant << 1;
    } else {  // 非规格化：m x 2^-149，规格化为 1.f x 2^(h - 149)
        int h = 0;
        for (uint32_t t = mant; t > 1; t >>= 1) ++h;
        e = h - 149;
        frac24 = (mant - (1u << h)) << (24 - h);
    }
    out += "0x1";
    if (frac24 != 0) {
        int nd = 6;
        while ((frac24 & 0xFu) == 0) { frac24 >>= 4; --nd; }
        out.push_back('.');
        static const char kHex[] = "0123456789abcdef";
        for (int k = nd - 1; k >= 0; --k) out.push_back(kHex[(frac24 >> (4 * k)) & 0xFu]);
    }
    out.push_back('p');
    out.push_back(e < 0 ? '-' : '+');
    out += std::to_string(e < 0 ? -e : e);
    return true;
}

bool format_decimal_f32(float v, std::string& out) {
    out.clear();
    if (!std::isfinite(v)) return false;
    char buf[64];
    auto r = std::to_chars(buf, buf + sizeof buf, v);
    if (r.ec != std::errc()) return false;
    out.assign(buf, r.ptr);
    return true;
}

// ---------------------------------------------------------------- 种类分派

bool parse_document_text(const char* data, size_t len, json::Value& out, Error& err) {
    err = Error();
    if (len >= 3 && static_cast<unsigned char>(data[0]) == 0xEF && static_cast<unsigned char>(data[1]) == 0xBB &&
        static_cast<unsigned char>(data[2]) == 0xBF) {
        err.code = DOC_BOM_NOT_ALLOWED;
        err.offset = 0;
        err.line = 1;
        err.column = 1;
        return false;
    }
    return json::parse(data, len, out, err);
}

bool classify_document(const json::Value& doc, DocKind& kind, Error& err) {
    err = Error();
    err.object_kind = OBJ_DOCUMENT;
    Schema sc(err);
    if (!sc.object(doc)) return false;
    const json::Value* sv = sc.require(doc, "schema");
    if (!sv) return false;
    sc.push("schema");
    if (sv->type != json::Type::String) return sc.fail(CODE_TYPE_MISMATCH, sv);
    if (sv->s == kSchemaAsset) kind = DocKind::Asset;
    else if (sv->s == kSchemaPreset) kind = DocKind::Preset;
    else if (sv->s == kSchemaNameRules) kind = DocKind::NameRules;
    else return sc.fail(DOC_UNKNOWN_SCHEMA, sv);
    err = Error();
    return true;
}

bool expect_document_kind(const json::Value& doc, DocKind expected, Error& err) {
    DocKind k;
    if (!classify_document(doc, k, err)) return false;
    if (k != expected) {
        Schema sc(err);
        sc.push("schema");
        err.object_kind = OBJ_DOCUMENT;
        return sc.fail(DOC_KIND_MISMATCH, doc.find("schema"));
    }
    return true;
}

// ---------------------------------------------------------------- 共用字段解析

namespace {

bool free_object(Schema& sc, const json::Value& obj, const char* key) {
    const json::Value* v = obj.find(key);
    if (!v) return true;
    sc.push(key);
    if (!sc.object(*v)) return false;
    sc.pop();
    return true;
}

bool identifier(Schema& sc, const json::Value& v, std::string& out) {
    if (v.type != json::Type::String) return sc.fail(CODE_TYPE_MISMATCH, &v);
    if (!is_valid_identifier(v.s)) return sc.fail(DOC_BAD_IDENTIFIER, &v);
    out = v.s;
    return true;
}

bool uint32_field(Schema& sc, const json::Value& v, uint32_t lo, uint32_t& out) {
    uint64_t x = 0;
    if (!sc.uint_in(v, lo, 0xFFFFFFFFull, x)) return false;
    out = static_cast<uint32_t>(x);
    return true;
}

// metadata：created_abi / format_revision / <id_key> / <rev_key> / import_provenance（自由键对象）
bool parse_metadata(Schema& sc, const json::Value& doc, const char* id_key, const char* rev_key,
                    uint32_t& abi_major, uint32_t& abi_minor, uint32_t& format_revision, std::string& id,
                    uint32_t& revision) {
    const json::Value* md = sc.require(doc, "metadata");
    if (!md) return false;
    sc.push("metadata");
    if (!sc.object(*md)) return false;
    if (!sc.known_fields(*md, {"created_abi", "format_revision", id_key, rev_key, "import_provenance"}))
        return false;

    const json::Value* abi = sc.require(*md, "created_abi");
    if (!abi) return false;
    sc.push("created_abi");
    if (!sc.object(*abi)) return false;
    if (!sc.known_fields(*abi, {"major", "minor"})) return false;
    for (int k = 0; k < 2; ++k) {
        const char* key = k == 0 ? "major" : "minor";
        const json::Value* v = sc.require(*abi, key);
        if (!v) return false;
        sc.push(key);
        uint64_t x = 0;
        if (!sc.uint_in(*v, 0, 0xFFFFull, x)) return false;
        (k == 0 ? abi_major : abi_minor) = static_cast<uint32_t>(x);
        sc.pop();
    }
    sc.pop();

    const json::Value* fr = sc.require(*md, "format_revision");
    if (!fr) return false;
    sc.push("format_revision");
    {
        uint64_t x = 0;
        if (!sc.uint_in(*fr, 0, 0xFFFFFFFFull, x)) return false;
        if (x > kSupportedFormatRevision) return sc.fail(DOC_FORMAT_REVISION_TOO_NEW, fr);
        if (x < 1) return sc.fail(CODE_OUT_OF_RANGE, fr);  // 本版固定为 1
        format_revision = static_cast<uint32_t>(x);
    }
    sc.pop();

    const json::Value* iv = sc.require(*md, id_key);
    if (!iv) return false;
    sc.push(id_key);
    if (!identifier(sc, *iv, id)) return false;
    sc.pop();

    const json::Value* rv = sc.require(*md, rev_key);
    if (!rv) return false;
    sc.push(rev_key);
    if (!uint32_field(sc, *rv, 1, revision)) return false;
    sc.pop();

    if (!free_object(sc, *md, "import_provenance")) return false;
    sc.pop();
    return true;
}

// ---------------------------------------------------------------- 预设值解析

enum class Dom : uint8_t { Any, NonNeg, Unit01, Weight, MoveCancel, UnitOrZeroDir };

struct CoreDef {
    const char* key;
    ParamType type;
    Dom dom;
};

const CoreDef kChainDefs[] = {
    {"root_radius", ParamType::Float, Dom::NonNeg},
    {"terminal_length", ParamType::Float, Dom::NonNeg},
    {"local_root_offset", ParamType::Vec3, Dom::Any},
    {"base_root_rotation", ParamType::Vec3, Dom::Any},
    {"init_root_rotation", ParamType::Vec3, Dom::Any},
    {"directional_force_dir_local", ParamType::Vec3, Dom::UnitOrZeroDir},
    {"gravity", ParamType::Float, Dom::NonNeg},
    {"stiffness", ParamType::Float, Dom::NonNeg},
    {"wind_coeff", ParamType::Float, Dom::NonNeg},
    {"chain_friction", ParamType::Float, Dom::NonNeg},
    {"air_resistance", ParamType::Float, Dom::Unit01},
    {"wetness", ParamType::Float, Dom::Unit01},
    {"move_cancel", ParamType::Float, Dom::MoveCancel},
};
const CoreDef kNodeDefs[] = {
    {"rest_length", ParamType::Float, Dom::NonNeg},
    {"collision_radius", ParamType::Float, Dom::NonNeg},
    {"weight", ParamType::Float, Dom::Weight},
    {"inertia_cancel", ParamType::Float, Dom::Unit01},
    {"rest_local_target", ParamType::Vec3, Dom::Any},
    {"directional_force_mag", ParamType::Float, Dom::Any},
    {"directional_force_scale", ParamType::Float, Dom::NonNeg},
    {"hinge_min", ParamType::Vec2, Dom::Any},
    {"hinge_max", ParamType::Vec2, Dom::Any},
    {"local_correction", ParamType::Mat16, Dom::Any},
};
const CoreDef kColliderDefs[] = {
    {"radius", ParamType::Float, Dom::NonNeg},
};

constexpr float kMinWeightF = 0x1.0c6f7ap-20f;  // 位模式 0x358637bd

uint32_t count_of(ParamType t, uint32_t k) {
    switch (t) {
        case ParamType::Float: return 1;
        case ParamType::Vec2: return 2;
        case ParamType::Vec3: return 3;
        case ParamType::Mat16: return 16;
        case ParamType::FloatVec: return k;
        case ParamType::Uint32: return 0;
    }
    return 0;
}

// 浮点标量：decimal_shortest 要求 JSON 数字；hex_f32 要求十六进制串。
bool parse_float(Schema& sc, const json::Value& v, FloatEncoding enc, const PresetLoadOptions& opt, float& out) {
    if (enc == FloatEncoding::DecimalShortest) {
        if (v.type != json::Type::Number) return sc.fail(CODE_TYPE_MISMATCH, &v);
        out = v.f;
    } else {
        if (v.type != json::Type::String) return sc.fail(CODE_TYPE_MISMATCH, &v);
        if (!parse_hex_f32(v.s, out)) return sc.fail(DOC_BAD_HEX_FLOAT, &v);
    }
    if (!std::isfinite(out)) return sc.fail(CODE_OUT_OF_RANGE, &v);
    if (opt.reject_negative_zero) {
        uint32_t bits;
        std::memcpy(&bits, &out, 4);
        if (bits == 0x80000000u) return sc.fail(DOC_NEGATIVE_ZERO, &v);
    }
    return true;
}

bool dom_ok(Dom d, float x) {
    switch (d) {
        case Dom::Any: return true;
        case Dom::NonNeg: return x >= 0.0f;
        case Dom::Unit01: return x >= 0.0f && x <= 1.0f;
        case Dom::Weight: return x >= kMinWeightF;
        case Dom::MoveCancel: return x == -1.0f || (x >= 0.0f && x <= 1.0f);
        case Dom::UnitOrZeroDir: return true;  // 整向量判定
    }
    return true;
}

// 解析定长浮点数组（路径由调用方已 push）
bool parse_float_array(Schema& sc, const json::Value& v, uint32_t k, FloatEncoding enc,
                       const PresetLoadOptions& opt, float* dst) {
    if (!sc.array(v)) return false;
    if (v.arr.size() != k) return sc.fail(DOC_BAD_ARRAY_LENGTH, &v);
    for (uint32_t i = 0; i < k; ++i) {
        sc.push_index(i);
        if (!parse_float(sc, v.arr[i], enc, opt, dst[i])) return false;
        sc.pop();
    }
    return true;
}

bool parse_core_param(Schema& sc, const json::Value& v, const CoreDef& def, FloatEncoding enc,
                      const PresetLoadOptions& opt, ParamValue& out) {
    out = ParamValue();
    out.type = def.type;
    out.count = count_of(def.type, 0);
    if (def.type == ParamType::Float) {
        if (!parse_float(sc, v, enc, opt, out.f[0])) return false;
        if (!dom_ok(def.dom, out.f[0])) return sc.fail(CODE_OUT_OF_RANGE, &v);
        return true;
    }
    if (!parse_float_array(sc, v, out.count, enc, opt, out.f)) return false;
    if (def.dom == Dom::UnitOrZeroDir) {
        const float x = out.f[0], y = out.f[1], z = out.f[2];
        bool zero = (x == 0.0f && y == 0.0f && z == 0.0f);
        float len2 = (x * x + y * y) + z * z;  // 自左向右结合
        bool unit = std::fabs(len2 - 1.0f) <= 1.0e-4f;
        if (!zero && !unit) return sc.fail(CODE_OUT_OF_RANGE, &v);
    }
    return true;
}

bool parse_ext_param(Schema& sc, const json::Value& v, const ExtensionField& f, FloatEncoding enc,
                     const PresetLoadOptions& opt_in, ParamValue& out) {
    PresetLoadOptions opt = opt_in;
    opt.reject_negative_zero = opt.reject_negative_zero || f.reject_neg_zero;
    out = ParamValue();
    out.type = f.type;
    if (f.type == ParamType::Uint32) {
        // 严格 JSON 非负整数：无小数、无指数、非字符串、非布尔；不受 float_encoding 影响
        if (v.type != json::Type::Number) return sc.fail(CODE_TYPE_MISMATCH, &v);
        if (!v.integral) return sc.fail(CODE_TYPE_MISMATCH, &v);
        uint64_t x = 0;
        if (!v.as_uint64(x) || x > 0xFFFFFFFFull) return sc.fail(CODE_OUT_OF_RANGE, &v);
        out.u = static_cast<uint32_t>(x);
        out.count = 0;
        if (f.has_min && x < static_cast<uint64_t>(f.min)) return sc.fail(CODE_OUT_OF_RANGE, &v);
        if (f.has_max && x > static_cast<uint64_t>(f.max)) return sc.fail(CODE_OUT_OF_RANGE, &v);
        return true;
    }
    uint32_t k = (f.type == ParamType::FloatVec) ? f.count : 1;
    if (k == 0 || k > 16) return sc.fail(CODE_UNSUPPORTED, &v);  // 注入的字段定义本身不合法
    out.count = k;
    if (f.type == ParamType::FloatVec) {
        if (!parse_float_array(sc, v, k, enc, opt, out.f)) return false;
    } else {
        if (!parse_float(sc, v, enc, opt, out.f[0])) return false;
    }
    for (uint32_t i = 0; i < k; ++i) {
        if (f.has_min && !(out.f[i] >= f.min)) return sc.fail(CODE_OUT_OF_RANGE, &v);
        if (f.has_max && !(out.f[i] <= f.max)) return sc.fail(CODE_OUT_OF_RANGE, &v);
    }
    return true;
}

template <size_t N>
const CoreDef* find_def(const CoreDef (&defs)[N], const std::string& key) {
    for (const CoreDef& d : defs)
        if (key == d.key) return &d;
    return nullptr;
}

bool parse_preset_entry(Schema& sc, const json::Value& pv, FloatEncoding enc, const PresetLoadOptions& opt,
                        PresetEntry& e) {
    if (!sc.object(pv)) return false;
    if (!sc.known_fields(pv, {"id", "scope", "params", "extension", "display"})) return false;

    const json::Value* idv = sc.require(pv, "id");
    if (!idv) return false;
    sc.push("id");
    if (!identifier(sc, *idv, e.id)) return false;
    sc.pop();

    const json::Value* scv = sc.require(pv, "scope");
    if (!scv) return false;
    sc.push("scope");
    if (scv->type != json::Type::String) return sc.fail(CODE_TYPE_MISMATCH, scv);
    if (scv->s == "chain") e.scope = PresetScope::Chain;
    else if (scv->s == "node") e.scope = PresetScope::Node;
    else if (scv->s == "collider") e.scope = PresetScope::Collider;
    else if (scv->s == "extension") e.scope = PresetScope::Extension;
    else return sc.fail(CODE_BAD_ENUM, scv);
    sc.pop();

    const json::Value* pm = sc.require(pv, "params");
    if (!pm) return false;

    // extension：scope == extension 时必选，其余严禁
    const json::Value* ev = pv.find("extension");
    const ExtensionSpec* spec = nullptr;
    if (e.scope == PresetScope::Extension) {
        if (!ev) { sc.fail_key(CODE_MISSING_REQUIRED, "extension", &pv); return false; }
        sc.push("extension");
        if (!sc.object(*ev)) return false;
        if (!sc.known_fields(*ev, {"extension_id", "version"})) return false;
        const json::Value* xi = sc.require(*ev, "extension_id");
        if (!xi) return false;
        sc.push("extension_id");
        if (!uint32_field(sc, *xi, 0, e.extension_id)) return false;
        sc.pop();
        const json::Value* xv = sc.require(*ev, "version");
        if (!xv) return false;
        sc.push("version");
        if (!uint32_field(sc, *xv, 0, e.extension_version)) return false;
        sc.pop();
        spec = opt.extensions ? opt.extensions->find(e.extension_id, e.extension_version) : nullptr;
        if (!spec) return sc.fail(DOC_UNSUPPORTED_EXTENSION, ev);
        sc.pop();
    } else if (ev) {
        return sc.fail_key(CODE_UNKNOWN_FIELD, "extension", ev);
    }

    sc.push("params");
    if (!sc.object(*pm)) return false;
    if (pm->keys.empty()) return sc.fail(CODE_EMPTY_VALUE, pm);
    for (size_t i = 0; i < pm->keys.size(); ++i) {
        const std::string& key = pm->keys[i];
        const json::Value& val = pm->vals[i];
        PresetParam p;
        p.key = key;
        sc.push(key);
        if (e.scope == PresetScope::Extension) {
            const ExtensionField* f = nullptr;
            for (const ExtensionField& c : spec->fields)
                if (c.name == key) { f = &c; break; }
            if (!f) { sc.pop(); return sc.fail_key(CODE_UNKNOWN_FIELD, key, &val); }
            if (!parse_ext_param(sc, val, *f, enc, opt, p.value)) return false;
        } else {
            const CoreDef* d = nullptr;
            if (e.scope == PresetScope::Chain) d = find_def(kChainDefs, key);
            else if (e.scope == PresetScope::Node) d = find_def(kNodeDefs, key);
            else d = find_def(kColliderDefs, key);
            if (!d) { sc.pop(); return sc.fail_key(CODE_UNKNOWN_FIELD, key, &val); }
            if (!parse_core_param(sc, val, *d, enc, opt, p.value)) return false;
        }
        sc.pop();
        e.params.push_back(std::move(p));
    }
    // 成对校验：hinge_min[k] <= hinge_max[k]
    if (e.scope == PresetScope::Node) {
        const PresetParam* lo = e.find("hinge_min");
        const PresetParam* hi = e.find("hinge_max");
        if (lo && hi) {
            for (int k = 0; k < 2; ++k)
                if (!(lo->value.f[k] <= hi->value.f[k])) {
                    sc.push("hinge_min");
                    return sc.fail(CODE_HINGE_ORDER, pm);
                }
        }
    }
    sc.pop();

    if (const json::Value* dv = pv.find("display")) {
        sc.push("display");
        if (!sc.object(*dv)) return false;
        sc.pop();
        e.has_display = true;
    }
    return true;
}

}  // namespace

const PresetParam* PresetEntry::find(std::string_view key) const {
    for (const PresetParam& p : params)
        if (p.key == key) return &p;
    return nullptr;
}

int32_t PresetLibrary::find(std::string_view id) const {
    for (size_t i = 0; i < presets.size(); ++i)
        if (presets[i].id == id) return static_cast<int32_t>(i);
    return -1;
}

const ExtensionSpec* ExtensionTable::find(uint32_t id, uint32_t version) const {
    for (const ExtensionSpec& s : specs)
        if (s.extension_id == id && s.version == version) return &s;
    return nullptr;
}

bool load_preset_library(const json::Value& doc, PresetLibrary& out, Error& err, const PresetLoadOptions& opt_in) {
    // 未注入扩展表时，用扩展注册表生成默认表（热字段表不再手填）
    ExtensionTable default_table;
    PresetLoadOptions opt = opt_in;
    if (!opt.extensions) {
        make_extension_table(default_registry(), default_table);
        opt.extensions = &default_table;
    }
    out = PresetLibrary();
    if (!expect_document_kind(doc, DocKind::Preset, err)) return false;
    err = Error();
    err.object_kind = OBJ_DOCUMENT;
    Schema sc(err);
    if (!sc.known_fields(doc, {"schema", "metadata", "float_encoding", "presets", "editor", "user_data"}))
        return false;

    if (!parse_metadata(sc, doc, "library_id", "library_revision", out.abi_major, out.abi_minor,
                        out.format_revision, out.library_id, out.library_revision))
        return false;

    const json::Value* fe = sc.require(doc, "float_encoding");
    if (!fe) return false;
    sc.push("float_encoding");
    if (fe->type != json::Type::String) return sc.fail(CODE_TYPE_MISMATCH, fe);
    if (fe->s == "decimal_shortest") out.float_encoding = FloatEncoding::DecimalShortest;
    else if (fe->s == "hex_f32") out.float_encoding = FloatEncoding::HexF32;
    else return sc.fail(CODE_BAD_ENUM, fe);
    sc.pop();

    const json::Value* list = sc.require(doc, "presets");
    if (!list) return false;
    sc.push("presets");
    if (!sc.array(*list)) return false;
    if (list->arr.size() > kMaxPresetsPerLibrary) return sc.fail(CODE_LIMIT_EXCEEDED, list);
    std::unordered_set<std::string> seen;
    for (size_t i = 0; i < list->arr.size(); ++i) {
        sc.push_index(i);
        err.object_kind = OBJ_PRESET;
        err.object_index = static_cast<int32_t>(i);
        PresetEntry e;
        if (!parse_preset_entry(sc, list->arr[i], out.float_encoding, opt, e)) return false;
        if (!seen.insert(e.id).second) {  // 库内 id 唯一（哈希集合，避免 O(n^2)）
            sc.push("id");
            return sc.fail(CODE_DUPLICATE_NAME, list->arr[i].find("id"));
        }
        out.presets.push_back(std::move(e));
        sc.pop();
    }
    sc.pop();
    err.object_kind = OBJ_DOCUMENT;
    err.object_index = -1;

    if (!free_object(sc, doc, "editor")) return false;
    if (!free_object(sc, doc, "user_data")) return false;
    err = Error();
    return true;
}

// ---------------------------------------------------------------- 命名规则表

namespace {

// 步骤 1：glob 词法解析（早于大小写折叠）。非 glob 种类全部按字面处理，`\` 无转义语义。
bool compile_pattern(const std::vector<uint32_t>& cps, NamePatternKind kind, bool case_sensitive,
                     std::vector<GlobToken>& out) {
    out.clear();
    if (kind != NamePatternKind::Glob) {
        for (uint32_t c : cps) out.push_back({GlobToken::Literal, c});
    } else {
        for (size_t i = 0; i < cps.size();) {
            uint32_t c = cps[i];
            if (c == '*') { out.push_back({GlobToken::Star, 0}); ++i; }
            else if (c == '?') { out.push_back({GlobToken::Any, 0}); ++i; }
            else if (c == '\\') {
                if (i + 1 >= cps.size()) return false;  // 以单个未转义反斜杠结尾
                out.push_back({GlobToken::Literal, cps[i + 1]});
                i += 2;
            } else { out.push_back({GlobToken::Literal, c}); ++i; }
        }
    }
    // 步骤 2（编译期部分）：折叠每个字面量标量，包括转义得到者
    if (!case_sensitive)
        for (GlobToken& t : out)
            if (t.kind == GlobToken::Literal) t.cp = case_fold_cs(t.cp);
    return true;
}

bool parse_rule(Schema& sc, const json::Value& rv, NameRule& r) {
    if (!sc.object(rv)) return false;
    if (!sc.known_fields(rv, {"id", "pattern", "pattern_kind", "case_sensitive", "group", "preset", "display"}))
        return false;

    const json::Value* idv = sc.require(rv, "id");
    if (!idv) return false;
    sc.push("id");
    if (!identifier(sc, *idv, r.id)) return false;
    sc.pop();

    const json::Value* pv = sc.require(rv, "pattern");
    if (!pv) return false;
    sc.push("pattern");
    if (pv->type != json::Type::String) return sc.fail(CODE_TYPE_MISMATCH, pv);
    std::vector<uint32_t> cps;
    if (!decode_scalars(pv->s, cps)) return sc.fail(CODE_JSON_INVALID_UTF8, pv);
    if (cps.empty() || cps.size() > kMaxPatternScalars) return sc.fail(DOC_BAD_PATTERN_LENGTH, pv);
    r.pattern = pv->s;
    sc.pop();

    const json::Value* kv = sc.require(rv, "pattern_kind");
    if (!kv) return false;
    sc.push("pattern_kind");
    if (kv->type != json::Type::String) return sc.fail(CODE_TYPE_MISMATCH, kv);
    if (kv->s == "exact") r.kind = NamePatternKind::Exact;
    else if (kv->s == "prefix") r.kind = NamePatternKind::Prefix;
    else if (kv->s == "suffix") r.kind = NamePatternKind::Suffix;
    else if (kv->s == "glob") r.kind = NamePatternKind::Glob;
    else return sc.fail(CODE_BAD_ENUM, kv);
    sc.pop();

    r.case_sensitive = true;
    if (const json::Value* cv = rv.find("case_sensitive")) {
        sc.push("case_sensitive");
        if (cv->type != json::Type::Bool) return sc.fail(CODE_TYPE_MISMATCH, cv);
        r.case_sensitive = cv->b;
        sc.pop();
    }

    const json::Value* gv = sc.require(rv, "group");
    if (!gv) return false;
    sc.push("group");
    if (!identifier(sc, *gv, r.group)) return false;
    sc.pop();

    if (const json::Value* prv = rv.find("preset")) {
        sc.push("preset");
        if (prv->type != json::Type::String) return sc.fail(CODE_TYPE_MISMATCH, prv);
        if (!parse_preset_ref(prv->s, r.preset_library, r.preset_id)) return sc.fail(DOC_BAD_PRESET_REF, prv);
        r.preset = prv->s;
        r.has_preset = true;
        sc.pop();
    }

    if (const json::Value* dv = rv.find("display")) {
        sc.push("display");
        if (!sc.object(*dv)) return false;
        sc.pop();
        r.has_display = true;
    }

    // glob 词法在 pattern 路径上报错
    if (!compile_pattern(cps, r.kind, r.case_sensitive, r.tokens)) {
        sc.push("pattern");
        return sc.fail(DOC_BAD_GLOB, pv);
    }
    return true;
}

}  // namespace

bool load_name_rules(const json::Value& doc, NameRuleTable& out, Error& err) {
    out = NameRuleTable();
    if (!expect_document_kind(doc, DocKind::NameRules, err)) return false;
    err = Error();
    err.object_kind = OBJ_DOCUMENT;
    Schema sc(err);
    // float_encoding 不在键集内：出现即按未知键拒收
    if (!sc.known_fields(doc, {"schema", "metadata", "rules", "editor", "user_data"})) return false;

    if (!parse_metadata(sc, doc, "table_id", "table_revision", out.abi_major, out.abi_minor, out.format_revision,
                        out.table_id, out.table_revision))
        return false;

    const json::Value* list = sc.require(doc, "rules");
    if (!list) return false;
    sc.push("rules");
    if (!sc.array(*list)) return false;
    if (list->arr.size() > kMaxRulesPerTable) return sc.fail(CODE_LIMIT_EXCEEDED, list);
    out.rules.reserve(list->arr.size());
    std::unordered_set<std::string> seen;
    for (size_t i = 0; i < list->arr.size(); ++i) {
        sc.push_index(i);
        err.object_kind = OBJ_RULE;
        err.object_index = static_cast<int32_t>(i);
        NameRule r;
        if (!parse_rule(sc, list->arr[i], r)) return false;
        if (!seen.insert(r.id).second) {  // 表内 id 唯一
            sc.push("id");
            return sc.fail(CODE_DUPLICATE_NAME, list->arr[i].find("id"));
        }
        out.rules.push_back(std::move(r));
        sc.pop();
    }
    sc.pop();
    err.object_kind = OBJ_DOCUMENT;
    err.object_index = -1;

    if (!free_object(sc, doc, "editor")) return false;
    if (!free_object(sc, doc, "user_data")) return false;
    err = Error();
    return true;
}

// ---------------------------------------------------------------- 匹配

bool glob_match(const std::vector<GlobToken>& t, const std::vector<uint32_t>& s) {
    const size_t npos = static_cast<size_t>(-1);
    size_t i = 0, j = 0, star = npos, mark = 0;
    while (j < s.size()) {
        if (i < t.size() && (t[i].kind == GlobToken::Any || (t[i].kind == GlobToken::Literal && t[i].cp == s[j]))) {
            ++i;
            ++j;
        } else if (i < t.size() && t[i].kind == GlobToken::Star) {
            star = i++;
            mark = j;
        } else if (star != npos) {
            i = star + 1;
            j = ++mark;
        } else {
            return false;
        }
    }
    while (i < t.size() && t[i].kind == GlobToken::Star) ++i;
    return i == t.size();
}

bool name_rule_matches(const NameRule& r, const std::vector<uint32_t>& name,
                       const std::vector<uint32_t>& folded_name) {
    const std::vector<uint32_t>& s = r.case_sensitive ? name : folded_name;
    const std::vector<GlobToken>& t = r.tokens;
    switch (r.kind) {
        case NamePatternKind::Exact:
            if (t.size() != s.size()) return false;
            for (size_t i = 0; i < t.size(); ++i)
                if (t[i].cp != s[i]) return false;
            return true;
        case NamePatternKind::Prefix:
            if (t.size() > s.size()) return false;
            for (size_t i = 0; i < t.size(); ++i)
                if (t[i].cp != s[i]) return false;
            return true;
        case NamePatternKind::Suffix: {
            if (t.size() > s.size()) return false;
            size_t off = s.size() - t.size();
            for (size_t i = 0; i < t.size(); ++i)
                if (t[i].cp != s[off + i]) return false;
            return true;
        }
        case NamePatternKind::Glob:
            return glob_match(t, s);
    }
    return false;
}

NameRuleMatch match_name_rules_cps(const NameRuleTable& tbl, const std::vector<uint32_t>& name) {
    NameRuleMatch m;
    std::vector<uint32_t> folded;
    bool have_folded = false;
    for (size_t i = 0; i < tbl.rules.size(); ++i) {
        const NameRule& r = tbl.rules[i];
        if (!r.case_sensitive && !have_folded) {
            folded.reserve(name.size());
            for (uint32_t c : name) folded.push_back(case_fold_cs(c));
            have_folded = true;
        }
        if (name_rule_matches(r, name, folded)) {
            m.assigned = true;
            m.rule_index = static_cast<int32_t>(i);
            return m;
        }
    }
    return m;
}

NameRuleMatch match_name_rules(const NameRuleTable& tbl, std::string_view bone_name_utf8) {
    std::vector<uint32_t> cps;
    decode_scalars_lossy(bone_name_utf8, cps);
    return match_name_rules_cps(tbl, cps);
}

// ---------------------------------------------------------------- 角色资产

void AssetModel::relink() {
    size_t node_at = 0, comp_at = 0, coll_at = 0;
    for (MiyuraChainDesc& c : chains) {
        const size_t nn = c.node_count >= 1 ? c.node_count - 1 : 0;
        c.nodes = nn ? nodes.data() + node_at : nullptr;
        for (size_t k = 0; k < nn; ++k) {
            MiyuraNodeDesc& nd = nodes[node_at + k];
            nd.companions = nd.companion_count ? companions.data() + comp_at : nullptr;
            comp_at += nd.companion_count;
        }
        node_at += nn;
        c.primary_colliders = c.primary_collider_count ? colliders.data() + coll_at : nullptr;
        coll_at += c.primary_collider_count;
        c.secondary_env_colliders = c.secondary_env_collider_count ? colliders.data() + coll_at : nullptr;
        coll_at += c.secondary_env_collider_count;
    }
    // 扩展键数组按 0 补齐；任一非零时改用 200 字节链描述（MiyuraChainDescEx）
    chain_flags.resize(chains.size(), 0u);
    retention_k.resize(chains.size(), 0u);
    min_node.resize(colliders.size(), 0u);
    ref_flags.resize(colliders.size(), 0u);
    node_mask.resize(colliders.size(), 0u);
    bool any_ext = false;
    for (size_t c = 0; c < chains.size(); ++c)
        if (chain_flags[c] || retention_k[c]) any_ext = true;
    for (size_t k = 0; k < colliders.size(); ++k)
        if (min_node[k] || ref_flags[k] || node_mask[k]) any_ext = true;
    chains_ex.clear();
    if (any_ext) {
        chains_ex.resize(chains.size());
        size_t at = 0;
        for (size_t c = 0; c < chains.size(); ++c) {
            MiyuraChainDescEx& x = chains_ex[c];
            std::memset(&x, 0, sizeof x);
            x.base = chains[c];
            x.base.struct_size = sizeof(MiyuraChainDescEx);
            const uint32_t np = chains[c].primary_collider_count, ns = chains[c].secondary_env_collider_count;
            x.primary_collider_min_node = np ? min_node.data() + at : nullptr;
            x.primary_collider_ref_flags = np ? ref_flags.data() + at : nullptr;
            x.secondary_env_collider_min_node = ns ? min_node.data() + at + np : nullptr;
            x.secondary_env_collider_ref_flags = ns ? ref_flags.data() + at + np : nullptr;
            bool nxp = false, nxs = false;  // 全 0 的列表传空指针（与全零逐位等价）
            for (uint32_t k = 0; k < np; ++k) nxp = nxp || node_mask[at + k] != 0;
            for (uint32_t k = 0; k < ns; ++k) nxs = nxs || node_mask[at + np + k] != 0;
            x.primary_collider_node_exclude_mask = nxp ? node_mask.data() + at : nullptr;
            x.secondary_env_collider_node_exclude_mask = nxs ? node_mask.data() + at + np : nullptr;
            x.flags = chain_flags[c];
            x.retention_k = retention_k[c];
            at += static_cast<size_t>(np) + ns;
        }
    }
    desc = MiyuraModelDesc();
    desc.struct_size = sizeof(MiyuraModelDesc);
    desc.chain_count = static_cast<uint32_t>(chains.size());
    if (any_ext) desc.chains = reinterpret_cast<const MiyuraChainDesc*>(chains_ex.data());
    else desc.chains = chains.empty() ? nullptr : chains.data();
}

namespace {

// ---- 读取

int hex_nibble_lower(char c);  // 定义见下

struct AssetReader {
    Schema& sc;
    FloatEncoding enc;
    PresetLoadOptions opt;  // 默认：不拒负零（核心字段按规格数值比较）

    // 可选扩展键的原值（类型检查已通过；超出 uint64 的正整数记为 UINT64_MAX），范围检查在全部读完后统一做
    struct ExtRaw {
        uint64_t flags = 0, retention_k = 0;
        std::vector<uint64_t> prim_min, prim_ref, sec_min, sec_ref, prim_nx, sec_nx;
        const json::Value* at_flags = nullptr;
        const json::Value* at_rk = nullptr;
    };
    std::vector<ExtRaw> ext;
    // 可选非负整数键：缺键为 0。非整数、负数、带小数部分按既有整数键类型不符的归类拒收
    bool opt_uint(const json::Value& obj, const char* key, uint64_t& dst, const json::Value** at = nullptr) {
        const json::Value* v = obj.find(key);
        dst = 0;
        if (!v) return true;
        if (at) *at = v;
        sc.push(key);
        if (v->type != json::Type::Number) return sc.fail(CODE_TYPE_MISMATCH, v);
        uint64_t m;
        if (!v->as_uint64(m)) {
            if (!v->integral || v->f < 0.0) return sc.fail(v->integral ? CODE_OUT_OF_RANGE : CODE_TYPE_MISMATCH, v);
            m = UINT64_MAX;  // 正整数但超出 uint64：交给范围检查
        }
        dst = m;
        sc.pop();
        return true;
    }

    // 对象字段读取：必填键；成功时路径已回退
    const json::Value* req(const json::Value& obj, const char* key) {
        const json::Value* v = sc.require(obj, key);
        if (v) sc.push(key);
        return v;
    }
    template <class T>
    bool un(const json::Value& obj, const char* key, T& dst) {
        const json::Value* v = req(obj, key);
        uint64_t x = 0;
        if (!v || !sc.uint_in(*v, 0, std::numeric_limits<T>::max(), x)) return false;
        dst = static_cast<T>(x);
        sc.pop();
        return true;
    }
    bool i32(const json::Value& obj, const char* key, int32_t& dst) {
        const json::Value* v = req(obj, key);
        if (!v) return false;
        if (v->type != json::Type::Number) return sc.fail(CODE_TYPE_MISMATCH, v);
        int64_t x = 0;
        if (!v->as_int64(x)) return sc.fail(v->integral ? CODE_OUT_OF_RANGE : CODE_TYPE_MISMATCH, v);
        if (x < INT32_MIN || x > INT32_MAX) return sc.fail(CODE_OUT_OF_RANGE, v);
        dst = static_cast<int32_t>(x);
        sc.pop();
        return true;
    }
    bool f(const json::Value& obj, const char* key, float& dst) {
        const json::Value* v = req(obj, key);
        if (!v || !parse_float(sc, *v, enc, opt, dst)) return false;
        sc.pop();
        return true;
    }
    bool fv(const json::Value& obj, const char* key, uint32_t k, float* dst) {
        const json::Value* v = req(obj, key);
        if (!v || !parse_float_array(sc, *v, k, enc, opt, dst)) return false;
        sc.pop();
        return true;
    }
    bool vec3(const json::Value& obj, const char* key, MiyuraVec3& d) {
        float t[3];
        if (!fv(obj, key, 3, t)) return false;
        d.x = t[0];
        d.y = t[1];
        d.z = t[2];
        return true;
    }
    // 数组字段：返回数组值，路径已 push（调用方 pop）
    const json::Value* arr(const json::Value& obj, const char* key) {
        const json::Value* v = req(obj, key);
        if (!v || !sc.array(*v)) return nullptr;
        return v;
    }
    // 嵌套对象字段：返回对象值，路径已 push（调用方 pop）
    const json::Value* sub(const json::Value& obj, const char* key, std::initializer_list<const char*> allowed) {
        const json::Value* v = req(obj, key);
        if (!v || !sc.object(*v) || !sc.known_fields(*v, allowed)) return nullptr;
        return v;
    }

    bool node_ref(const json::Value& obj, const char* key, MiyuraNodeRef& r) {
        const json::Value* v = sub(obj, key, {"chain_index", "node_index", "is_terminal"});
        if (!v) return false;
        r = MiyuraNodeRef();
        if (!un(*v, "chain_index", r.chain_index) || !un(*v, "node_index", r.node_index) ||
            !un(*v, "is_terminal", r.is_terminal))
            return false;
        sc.pop();
        return true;
    }

    // 增补二：node_exclude_mask 为恰 16 个小写十六进制数字的字符串（大端书写的 64 位值）；缺键为 0
    bool opt_mask(const json::Value& obj, const char* key, uint64_t& dst) {
        const json::Value* v = obj.find(key);
        dst = 0;
        if (!v) return true;
        sc.push(key);
        if (v->type != json::Type::String) return sc.fail(CODE_TYPE_MISMATCH, v);
        if (v->s.size() != 16) return sc.fail(DOC_MODEL_EXT_FIELD, v);
        uint64_t m = 0;
        for (char ch : v->s) {
            const int d = hex_nibble_lower(ch);
            if (d < 0) return sc.fail(DOC_MODEL_EXT_FIELD, v);
            m = (m << 4) | static_cast<uint64_t>(d);
        }
        dst = m;
        sc.pop();
        return true;
    }

    bool collider(const json::Value& v, MiyuraStaticCollider& c, uint64_t* min_raw, uint64_t* ref_raw, uint64_t* nx_raw) {
        if (!sc.object(v) || !sc.known_fields(v, {"type", "bone_id_a", "bone_id_b", "radius", "point_a", "point_b",
                                                  "min_node", "ref_flags", "node_exclude_mask"}))
            return false;
        c = MiyuraStaticCollider();
        return un(v, "type", c.type) && un(v, "bone_id_a", c.bone_id_a) && un(v, "bone_id_b", c.bone_id_b) &&
               f(v, "radius", c.radius) && vec3(v, "point_a", c.point_a) && vec3(v, "point_b", c.point_b) &&
               opt_uint(v, "min_node", *min_raw) && opt_uint(v, "ref_flags", *ref_raw) &&
               opt_mask(v, "node_exclude_mask", *nx_raw);
    }

    bool orient_ref(const json::Value& nv, MiyuraOrientRefDesc& o) {
        const json::Value* v = sub(nv, "orient_ref", {"enabled", "target_n", "target_u", "target_d", "target_l",
                                                       "target_r", "local_correction"});
        if (!v) return false;
        o = MiyuraOrientRefDesc();
        if (!un(*v, "enabled", o.enabled) || !node_ref(*v, "target_n", o.target_n) ||
            !node_ref(*v, "target_u", o.target_u) || !node_ref(*v, "target_d", o.target_d) ||
            !node_ref(*v, "target_l", o.target_l) || !node_ref(*v, "target_r", o.target_r) ||
            !fv(*v, "local_correction", 16, o.local_correction.m))
            return false;
        sc.pop();
        return true;
    }

    bool node(const json::Value& v, AssetModel& m) {
        if (!sc.object(v) ||
            !sc.known_fields(v, {"rest_length", "collision_radius", "weight", "inertia_cancel", "rest_local_target",
                                 "directional_force_mag", "directional_force_scale", "hinge_min", "hinge_max",
                                 "rotation_axis_order", "companions", "orient_ref"}))
            return false;
        MiyuraNodeDesc n{};
        n.struct_size = sizeof(MiyuraNodeDesc);
        if (!f(v, "rest_length", n.rest_length) || !f(v, "collision_radius", n.collision_radius) ||
            !f(v, "weight", n.weight) || !f(v, "inertia_cancel", n.inertia_cancel) ||
            !vec3(v, "rest_local_target", n.rest_local_target) ||
            !f(v, "directional_force_mag", n.directional_force_mag) ||
            !f(v, "directional_force_scale", n.directional_force_scale) || !fv(v, "hinge_min", 2, n.hinge_min) ||
            !fv(v, "hinge_max", 2, n.hinge_max) || !un(v, "rotation_axis_order", n.rotation_axis_order))
            return false;
        const json::Value* cl = arr(v, "companions");
        if (!cl) return false;
        if (cl->arr.size() > 0xFFFFFFFFull) return sc.fail(CODE_LIMIT_EXCEEDED, cl);
        for (size_t k = 0; k < cl->arr.size(); ++k) {
            sc.push_index(k);
            const json::Value& cv = cl->arr[k];
            if (!sc.object(cv) || !sc.known_fields(cv, {"chain_index", "node_index"})) return false;
            MiyuraCompanionRef r{};
            if (!un(cv, "chain_index", r.chain_index) || !un(cv, "node_index", r.node_index)) return false;
            m.companions.push_back(r);
            sc.pop();
        }
        sc.pop();
        n.companion_count = static_cast<uint32_t>(cl->arr.size());
        if (!orient_ref(v, n.orient_ref)) return false;
        m.nodes.push_back(n);
        return true;
    }

    bool colliders(const json::Value& cv, const char* key, AssetModel& m, uint32_t& count, std::vector<uint64_t>& mins,
                   std::vector<uint64_t>& refs, std::vector<uint64_t>& nxs) {
        const json::Value* l = arr(cv, key);
        if (!l) return false;
        if (l->arr.size() > 0xFFFFFFFFull) return sc.fail(CODE_LIMIT_EXCEEDED, l);
        for (size_t k = 0; k < l->arr.size(); ++k) {
            sc.push_index(k);
            MiyuraStaticCollider c;
            uint64_t mn = 0, rf = 0, nx = 0;
            if (!collider(l->arr[k], c, &mn, &rf, &nx)) return false;
            m.colliders.push_back(c);
            mins.push_back(mn);
            refs.push_back(rf);
            nxs.push_back(nx);
            sc.pop();
        }
        count = static_cast<uint32_t>(l->arr.size());
        sc.pop();
        return true;
    }

    bool chain(const json::Value& v, AssetModel& m) {
        if (!sc.object(v) ||
            !sc.known_fields(v, {"has_external_parent", "collision_mode", "compute_mode", "first_pass_priority",
                                 "stage_a_refresh_matrices", "has_terminal_bone", "parent_ref",
                                 "target_chain_index", "root_radius", "terminal_length", "local_root_offset",
                                 "base_root_rotation", "init_root_rotation", "directional_force_dir_local",
                                 "gravity", "stiffness", "wind_coeff", "chain_friction", "air_resistance",
                                 "wetness", "move_cancel", "nodes", "primary_colliders",
                                 "secondary_env_colliders", "flags", "retention_k"}))
            return false;
        ExtRaw xr;
        if (!opt_uint(v, "flags", xr.flags, &xr.at_flags) || !opt_uint(v, "retention_k", xr.retention_k, &xr.at_rk))
            return false;
        MiyuraChainDesc c{};
        c.struct_size = sizeof(MiyuraChainDesc);
        if (!un(v, "has_external_parent", c.has_external_parent) || !un(v, "collision_mode", c.collision_mode) ||
            !un(v, "compute_mode", c.compute_mode) || !un(v, "first_pass_priority", c.first_pass_priority) ||
            !un(v, "stage_a_refresh_matrices", c.stage_a_refresh_matrices) ||
            !un(v, "has_terminal_bone", c.has_terminal_bone) || !node_ref(v, "parent_ref", c.parent_ref) ||
            !i32(v, "target_chain_index", c.target_chain_index) || !f(v, "root_radius", c.root_radius) ||
            !f(v, "terminal_length", c.terminal_length) || !vec3(v, "local_root_offset", c.local_root_offset) ||
            !vec3(v, "base_root_rotation", c.base_root_rotation) ||
            !vec3(v, "init_root_rotation", c.init_root_rotation) ||
            !vec3(v, "directional_force_dir_local", c.directional_force_dir_local) ||
            !f(v, "gravity", c.gravity) || !f(v, "stiffness", c.stiffness) || !f(v, "wind_coeff", c.wind_coeff) ||
            !f(v, "chain_friction", c.chain_friction) || !f(v, "air_resistance", c.air_resistance) ||
            !f(v, "wetness", c.wetness) || !f(v, "move_cancel", c.move_cancel))
            return false;
        const json::Value* nl = arr(v, "nodes");
        if (!nl) return false;
        if (nl->arr.size() >= 0xFFFFFFFFull) return sc.fail(CODE_LIMIT_EXCEEDED, nl);
        for (size_t k = 0; k < nl->arr.size(); ++k) {
            sc.push_index(k);
            if (!node(nl->arr[k], m)) return false;
            sc.pop();
        }
        sc.pop();
        c.node_count = static_cast<uint32_t>(nl->arr.size()) + 1;  // 计数字段由数组长度得到：node_count = nodes 长度 + 1
        if (!colliders(v, "primary_colliders", m, c.primary_collider_count, xr.prim_min, xr.prim_ref, xr.prim_nx) ||
            !colliders(v, "secondary_env_colliders", m, c.secondary_env_collider_count, xr.sec_min, xr.sec_ref,
                       xr.sec_nx))
            return false;
        m.chains.push_back(c);
        ext.push_back(std::move(xr));
        return true;
    }

    // 范围检查。⑨(c) 先于 ⑨(d) 先于 ⑨(f)；同子阶段内链下标升序；同一链内
    // 链级键 → 主列表元素下标升序（元素内先 ref_flags 后 min_node）→ 二级环境列表元素。
    bool ext_fail(MiyuraStatus st, uint32_t field, uint32_t chain, int32_t item, const char* list, const char* key) {
        sc.push("chains");
        sc.push_index(chain);
        if (list) {
            sc.push(list);
            sc.push_index(static_cast<size_t>(item));
        }
        sc.fail_key(DOC_MODEL_EXT_FIELD, key);
        sc.err_ref().core_status = st;
        sc.err_ref().field_code = field;
        sc.err_ref().chain_index = static_cast<int32_t>(chain);
        sc.err_ref().object_index = item;
        return false;
    }
    bool ext_check(AssetModel& m, uint32_t profile) {
        const size_t M = ext.size();
        for (size_t c = 0; c < M; ++c) {  // ⑨(c)
            const ExtRaw& x = ext[c];
            if (x.flags >= (1ull << 32) || (x.flags & ~static_cast<uint64_t>(MIYURA_CHAIN_FLAGS_KNOWN)))
                return ext_fail(MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, MIYURA_FIELD_CHAIN_FLAGS, static_cast<uint32_t>(c), -1,
                                nullptr, "flags");
            for (size_t k = 0; k < x.prim_ref.size(); ++k)
                if (x.prim_ref[k] >= 256u || (x.prim_ref[k] & ~static_cast<uint64_t>(MIYURA_COLLIDER_REF_FLAGS_KNOWN)))
                    return ext_fail(MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, MIYURA_FIELD_CHAIN_PRIMARY_COLLIDER_REF_FLAGS,
                                    static_cast<uint32_t>(c), static_cast<int32_t>(k), "primary_colliders", "ref_flags");
            for (size_t k = 0; k < x.sec_ref.size(); ++k)
                if (x.sec_ref[k] >= 256u || (x.sec_ref[k] & ~static_cast<uint64_t>(MIYURA_COLLIDER_REF_FLAGS_KNOWN)))
                    return ext_fail(MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, MIYURA_FIELD_CHAIN_SECONDARY_COLLIDER_REF_FLAGS,
                                    static_cast<uint32_t>(c), static_cast<int32_t>(k), "secondary_env_colliders",
                                    "ref_flags");
        }
        if (profile == MIYURA_PROFILE_VERSION_1)  // ⑨(d)：档案 1 下 retention_k 非零
            for (size_t c = 0; c < M; ++c)
                if (ext[c].retention_k != 0u)
                    return ext_fail(MIYURA_ERR_INVALID_ARGUMENT, MIYURA_FIELD_CHAIN_RETENTION_K, static_cast<uint32_t>(c),
                                    -1, nullptr, "retention_k");
        for (size_t c = 0; c < M; ++c) {  // ⑨(f)
            const ExtRaw& x = ext[c];
            if (profile == MIYURA_PROFILE_VERSION_2 && (x.retention_k < 1u || x.retention_k > 256u))
                return ext_fail(MIYURA_ERR_INVALID_DOMAIN, MIYURA_FIELD_CHAIN_RETENTION_K, static_cast<uint32_t>(c), -1,
                                nullptr, "retention_k");
            const uint32_t nc = m.chains[c].node_count;
            const uint64_t hi = (nc - 1u) < 255u ? (nc - 1u) : 255u;
            for (size_t k = 0; k < x.prim_min.size(); ++k)
                if (x.prim_min[k] > hi)
                    return ext_fail(MIYURA_ERR_INVALID_DOMAIN, MIYURA_FIELD_CHAIN_PRIMARY_COLLIDER_MIN_NODE,
                                    static_cast<uint32_t>(c), static_cast<int32_t>(k), "primary_colliders", "min_node");
            for (size_t k = 0; k < x.sec_min.size(); ++k)
                if (x.sec_min[k] > hi)
                    return ext_fail(MIYURA_ERR_INVALID_DOMAIN, MIYURA_FIELD_CHAIN_SECONDARY_COLLIDER_MIN_NODE,
                                    static_cast<uint32_t>(c), static_cast<int32_t>(k), "secondary_env_colliders",
                                    "min_node");
        }
        // 通过：写入数值模型
        m.chain_flags.clear();
        m.retention_k.clear();
        m.min_node.clear();
        m.ref_flags.clear();
        m.node_mask.clear();
        for (size_t c = 0; c < M; ++c) {
            const ExtRaw& x = ext[c];
            m.chain_flags.push_back(static_cast<uint32_t>(x.flags));
            m.retention_k.push_back(static_cast<uint32_t>(x.retention_k));
            for (size_t k = 0; k < x.prim_min.size(); ++k) {
                m.min_node.push_back(static_cast<uint8_t>(x.prim_min[k]));
                m.ref_flags.push_back(static_cast<uint8_t>(x.prim_ref[k]));
                m.node_mask.push_back(x.prim_nx[k]);
            }
            for (size_t k = 0; k < x.sec_min.size(); ++k) {
                m.min_node.push_back(static_cast<uint8_t>(x.sec_min[k]));
                m.ref_flags.push_back(static_cast<uint8_t>(x.sec_ref[k]));
                m.node_mask.push_back(x.sec_nx[k]);
            }
        }
        return true;
    }

    bool model(const json::Value& mv, AssetModel& m, uint32_t profile) {
        if (!sc.object(mv) || !sc.known_fields(mv, {"chains"})) return false;
        const json::Value* cl = arr(mv, "chains");
        if (!cl) return false;
        if (cl->arr.size() > 0xFFFFFFFFull) return sc.fail(CODE_LIMIT_EXCEEDED, cl);
        for (size_t k = 0; k < cl->arr.size(); ++k) {
            sc.push_index(k);
            if (!chain(cl->arr[k], m)) return false;
            sc.pop();
        }
        sc.pop();
        if (!ext_check(m, profile)) return false;
        m.relink();
        return true;
    }
};

int hex_nibble_lower(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

}  // namespace

bool load_asset_document(const json::Value& doc, AssetDocument& out, Error& err) {
    out = AssetDocument();
    if (!expect_document_kind(doc, DocKind::Asset, err)) return false;
    err = Error();
    err.object_kind = OBJ_DOCUMENT;
    Schema sc(err);
    if (!sc.known_fields(doc, {"schema", "metadata", "coordinate_system", "float_encoding", "bone_table", "model",
                               "editor", "user_data"}))
        return false;

    // metadata
    const json::Value* md = sc.require(doc, "metadata");
    if (!md) return false;
    sc.push("metadata");
    if (!sc.object(*md)) return false;
    if (!sc.known_fields(*md, {"created_abi", "profile_version", "extensions", "migration_history",
                               "import_provenance"}))
        return false;
    {
        const json::Value* abi = sc.require(*md, "created_abi");
        if (!abi) return false;
        sc.push("created_abi");
        if (!sc.object(*abi) || !sc.known_fields(*abi, {"major", "minor"})) return false;
        for (int k = 0; k < 2; ++k) {
            const char* key = k == 0 ? "major" : "minor";
            const json::Value* v = sc.require(*abi, key);
            if (!v) return false;
            sc.push(key);
            uint64_t x = 0;
            if (!sc.uint_in(*v, 0, 0xFFFFull, x)) return false;
            (k == 0 ? out.abi_major : out.abi_minor) = static_cast<uint32_t>(x);
            sc.pop();
        }
        sc.pop();
    }
    {
        const json::Value* pv = sc.require(*md, "profile_version");
        if (!pv) return false;
        sc.push("profile_version");
        if (!uint32_field(sc, *pv, 0, out.profile_version)) return false;
        if (out.profile_version != MIYURA_PROFILE_VERSION_1 && out.profile_version != MIYURA_PROFILE_VERSION_2)
            return sc.fail(DOC_UNSUPPORTED_PROFILE, pv);  // 起支持档案 2
        sc.pop();
    }
    {
        const json::Value* el = sc.require(*md, "extensions");
        if (!el) return false;
        sc.push("extensions");
        if (!sc.array(*el)) return false;
        for (size_t i = 0; i < el->arr.size(); ++i) {
            sc.push_index(i);
            const json::Value& ev = el->arr[i];
            if (!sc.object(ev) || !sc.known_fields(ev, {"extension_id", "version", "params"})) return false;
            AssetExtension x;
            const json::Value* iv = sc.require(ev, "extension_id");
            if (!iv) return false;
            sc.push("extension_id");
            if (!uint32_field(sc, *iv, 0, x.extension_id)) return false;
            sc.pop();
            const json::Value* vv = sc.require(ev, "version");
            if (!vv) return false;
            sc.push("version");
            if (!uint32_field(sc, *vv, 0, x.version)) return false;
            sc.pop();
            const json::Value* pv = sc.require(ev, "params");
            if (!pv) return false;
            sc.push("params");
            if (pv->type != json::Type::String) return sc.fail(CODE_TYPE_MISMATCH, pv);
            if (pv->s.size() % 2 != 0) return sc.fail(DOC_BAD_PARAMS_HEX, pv);
            x.params.reserve(pv->s.size() / 2);
            for (size_t k = 0; k < pv->s.size(); k += 2) {
                int hi = hex_nibble_lower(pv->s[k]), lo = hex_nibble_lower(pv->s[k + 1]);
                if (hi < 0 || lo < 0) return sc.fail(DOC_BAD_PARAMS_HEX, pv);
                x.params.push_back(static_cast<uint8_t>((hi << 4) | lo));  // 按字节原序，高 4 位在前
            }
            sc.pop();
            // 扩展编号 / 版本不受支持立即拒收
            const ExtDesc* d = default_registry().find_id(x.extension_id);
            if (!d || !d->wired || !d->accepts_version(x.version)) {  // X4 接受 {1, 2}
                sc.push("extension_id");
                return sc.fail(DOC_UNSUPPORTED_EXTENSION, iv);
            }
            out.extensions.push_back(std::move(x));
            sc.pop();
        }
        sc.pop();
    }
    {
        const json::Value* mh = sc.require(*md, "migration_history");  // 必填数组；元素键清单随延后，不校验元素
        if (!mh) return false;
        sc.push("migration_history");
        if (!sc.array(*mh)) return false;
        out.migration_history_count = static_cast<uint32_t>(mh->arr.size());
        sc.pop();
    }
    if (const json::Value* ip = md->find("import_provenance")) {
        sc.push("import_provenance");
        if (!sc.object(*ip)) return false;
        sc.pop();
        out.has_import_provenance = true;
    }
    sc.pop();

    // coordinate_system（精确匹配）
    {
        const json::Value* cs = sc.require(doc, "coordinate_system");
        if (!cs) return false;
        sc.push("coordinate_system");
        if (!sc.object(*cs) || !sc.known_fields(*cs, {"handedness", "up_axis", "bone_axis", "unit"})) return false;
        const struct {
            const char* key;
            const char* val;
        } want[4] = {{"handedness", "right"}, {"up_axis", "+Y"}, {"bone_axis", "+X"}, {"unit", "meter"}};
        for (const auto& w : want) {
            const json::Value* v = sc.require(*cs, w.key);
            if (!v) return false;
            sc.push(w.key);
            if (v->type != json::Type::String) return sc.fail(CODE_TYPE_MISMATCH, v);
            if (v->s != w.val) return sc.fail(DOC_BAD_COORDINATE_SYSTEM, v);
            sc.pop();
        }
        sc.pop();
    }

    // float_encoding
    {
        const json::Value* fe = sc.require(doc, "float_encoding");
        if (!fe) return false;
        sc.push("float_encoding");
        if (fe->type != json::Type::String) return sc.fail(CODE_TYPE_MISMATCH, fe);
        if (fe->s == "decimal_shortest") out.float_encoding = FloatEncoding::DecimalShortest;
        else if (fe->s == "hex_f32") out.float_encoding = FloatEncoding::HexF32;
        else return sc.fail(CODE_BAD_ENUM, fe);
        sc.pop();
    }

    // bone_table
    {
        const json::Value* bt = sc.require(doc, "bone_table");
        if (!bt) return false;
        sc.push("bone_table");
        if (!sc.array(*bt)) return false;
        std::unordered_set<uint32_t> seen;
        for (size_t i = 0; i < bt->arr.size(); ++i) {
            sc.push_index(i);
            const json::Value& bv = bt->arr[i];
            if (!sc.object(bv) || !sc.known_fields(bv, {"bone_id", "name"})) return false;
            AssetBone b;
            const json::Value* iv = sc.require(bv, "bone_id");
            if (!iv) return false;
            sc.push("bone_id");
            if (!uint32_field(sc, *iv, 0, b.bone_id)) return false;
            if (b.bone_id == MIYURA_BONE_ID_NONE || !seen.insert(b.bone_id).second)
                return sc.fail(DOC_BAD_BONE_TABLE, iv);
            sc.pop();
            const json::Value* nv = sc.require(bv, "name");
            if (!nv) return false;
            sc.push("name");
            if (nv->type != json::Type::String) return sc.fail(CODE_TYPE_MISMATCH, nv);
            b.name = nv->s;
            sc.pop();
            out.bones.push_back(std::move(b));
            sc.pop();
        }
        sc.pop();
    }

    // model
    {
        const json::Value* mv = sc.require(doc, "model");
        if (!mv) return false;
        sc.push("model");
        err.object_kind = OBJ_MODEL;
        AssetReader rd{sc, out.float_encoding, PresetLoadOptions()};
        if (!rd.model(*mv, out.model, out.profile_version)) return false;
        err.object_kind = OBJ_DOCUMENT;
        sc.pop();
    }

    if (!free_object(sc, doc, "editor")) return false;
    if (!free_object(sc, doc, "user_data")) return false;
    out.has_editor = doc.find("editor") != nullptr;
    if (out.has_editor) out.editor = *doc.find("editor");
    out.has_user_data = doc.find("user_data") != nullptr;
    err = Error();
    return true;
}

bool load_asset_text(const char* data, size_t len, AssetDocument& out, Error& err) {
    json::Value v;
    if (!parse_document_text(data, len, v, err)) return false;
    return load_asset_document(v, out, err);
}

// ---- 写出

bool append_json_string(std::string& s, const std::string& t) {
    std::vector<uint32_t> cps;
    if (!decode_scalars(t, cps)) return false;
    static const char kHex[] = "0123456789abcdef";
    s.push_back('"');
    for (char c : t) {
        const unsigned char uc = static_cast<unsigned char>(c);
        if (c == '"') s += "\\\"";
        else if (c == '\\') s += "\\\\";
        else if (uc < 0x20) {
            s += "\\u00";
            s.push_back(kHex[uc >> 4]);
            s.push_back(kHex[uc & 0xF]);
        } else s.push_back(c);
    }
    s.push_back('"');
    return true;
}

namespace {

struct JsonWriter {
    std::string s;
    FloatEncoding enc;
    bool ok = true;
    explicit JsonWriter(FloatEncoding e) : enc(e) {}

    void raw(const char* t) { s += t; }
    void u(uint64_t x) { s += std::to_string(x); }
    void i(int64_t x) { s += std::to_string(x); }
    void f(float x) {
        std::string t;
        if (enc == FloatEncoding::HexF32) {
            if (!format_hex_f32(x, t)) { ok = false; return; }
            s.push_back('"');
            s += t;
            s.push_back('"');
        } else {
            if (!format_decimal_f32(x, t)) { ok = false; return; }
            s += t;
        }
    }
    void fv(const float* p, size_t k) {
        s.push_back('[');
        for (size_t n = 0; n < k; ++n) {
            if (n) s.push_back(',');
            f(p[n]);
        }
        s.push_back(']');
    }
    void v3(const MiyuraVec3& v) {
        float t[3] = {v.x, v.y, v.z};
        fv(t, 3);
    }
    void str(const std::string& t) {
        if (!append_json_string(s, t)) ok = false;
    }
    void node_ref(const char* k, const MiyuraNodeRef& r) {
        s.push_back('"');
        s += k;
        s += "\":{\"chain_index\":";
        u(r.chain_index);
        raw(",\"node_index\":");
        u(r.node_index);
        raw(",\"is_terminal\":");
        u(r.is_terminal);
        raw("}");
    }
    void collider(const MiyuraStaticCollider& c) {
        raw("{\"type\":");
        u(c.type);
        raw(",\"bone_id_a\":");
        u(c.bone_id_a);
        raw(",\"bone_id_b\":");
        u(c.bone_id_b);
        raw(",\"radius\":");
        f(c.radius);
        raw(",\"point_a\":");
        v3(c.point_a);
        raw(",\"point_b\":");
        v3(c.point_b);
        raw("}");
    }
    // 不带收尾 '}'，供可选键追加
    void collider_open(const MiyuraStaticCollider& c) {
        collider(c);
        s.pop_back();
    }
};

// 链数组按公共 struct_size 步长访问（152 / 176 / 200）；扩展字段只在对应档位存在时读取
inline const MiyuraChainDesc& chain_elem(const MiyuraModelDesc& m, uint32_t ci) {
    const uint8_t* b = reinterpret_cast<const uint8_t*>(m.chains);
    return *reinterpret_cast<const MiyuraChainDesc*>(b + static_cast<size_t>(ci) * m.chains[0].struct_size);
}
inline const MiyuraChainDescEx* chain_elem_ex(const MiyuraChainDesc& c, uint32_t min_size) {
    return c.struct_size >= min_size ? reinterpret_cast<const MiyuraChainDescEx*>(&c) : nullptr;
}
// 碰撞体元素的可选键：值为 0 时省略
void write_collider_ext(JsonWriter& w, const MiyuraChainDesc& c, int list, uint32_t k) {
    const MiyuraChainDescEx* x1 = chain_elem_ex(c, 176);
    const MiyuraChainDescEx* x2 = chain_elem_ex(c, 200);
    const uint8_t* mn = x1 ? (list ? x1->secondary_env_collider_min_node : x1->primary_collider_min_node) : nullptr;
    const uint8_t* rf = x2 ? (list ? x2->secondary_env_collider_ref_flags : x2->primary_collider_ref_flags) : nullptr;
    if (mn && mn[k]) {
        w.raw(",\"min_node\":");
        w.u(mn[k]);
    }
    if (rf && rf[k]) {
        w.raw(",\"ref_flags\":");
        w.u(rf[k]);
    }
    const MiyuraChainDescEx* x3 = chain_elem_ex(c, 216);  // 增补二：置于 ref_flags 之后，0 省略
    const uint64_t* nx = x3 ? (list ? x3->secondary_env_collider_node_exclude_mask : x3->primary_collider_node_exclude_mask) : nullptr;
    if (nx && nx[k]) {
        static const char kHex[] = "0123456789abcdef";
        char buf[19];
        buf[0] = '"';
        for (int d = 0; d < 16; ++d) buf[1 + d] = kHex[(nx[k] >> (60 - 4 * d)) & 0xFu];
        buf[17] = '"';
        buf[18] = 0;
        w.raw(",\"node_exclude_mask\":");
        w.raw(buf);
    }
}

bool write_model_into(JsonWriter& w, const MiyuraModelDesc& m) {
    if (m.chain_count && !m.chains) return false;
    w.raw("{\"chains\":[");
    for (uint32_t ci = 0; ci < m.chain_count; ++ci) {
        const MiyuraChainDesc& c = chain_elem(m, ci);
        if (c.node_count < 1 || (c.node_count > 1 && !c.nodes) || (c.primary_collider_count && !c.primary_colliders) ||
            (c.secondary_env_collider_count && !c.secondary_env_colliders))
            return false;
        if (ci) w.raw(",");
        w.raw("{\"has_external_parent\":");
        w.u(c.has_external_parent);
        w.raw(",\"collision_mode\":");
        w.u(c.collision_mode);
        w.raw(",\"compute_mode\":");
        w.u(c.compute_mode);
        w.raw(",\"first_pass_priority\":");
        w.u(c.first_pass_priority);
        w.raw(",\"stage_a_refresh_matrices\":");
        w.u(c.stage_a_refresh_matrices);
        w.raw(",\"has_terminal_bone\":");
        w.u(c.has_terminal_bone);
        w.raw(",");
        w.node_ref("parent_ref", c.parent_ref);
        w.raw(",\"target_chain_index\":");
        w.i(c.target_chain_index);
        w.raw(",\"root_radius\":");
        w.f(c.root_radius);
        w.raw(",\"terminal_length\":");
        w.f(c.terminal_length);
        w.raw(",\"local_root_offset\":");
        w.v3(c.local_root_offset);
        w.raw(",\"base_root_rotation\":");
        w.v3(c.base_root_rotation);
        w.raw(",\"init_root_rotation\":");
        w.v3(c.init_root_rotation);
        w.raw(",\"directional_force_dir_local\":");
        w.v3(c.directional_force_dir_local);
        w.raw(",\"gravity\":");
        w.f(c.gravity);
        w.raw(",\"stiffness\":");
        w.f(c.stiffness);
        w.raw(",\"wind_coeff\":");
        w.f(c.wind_coeff);
        w.raw(",\"chain_friction\":");
        w.f(c.chain_friction);
        w.raw(",\"air_resistance\":");
        w.f(c.air_resistance);
        w.raw(",\"wetness\":");
        w.f(c.wetness);
        w.raw(",\"move_cancel\":");
        w.f(c.move_cancel);
        w.raw(",\"nodes\":[");
        for (uint32_t ni = 0; ni + 1 < c.node_count; ++ni) {
            const MiyuraNodeDesc& n = c.nodes[ni];
            if (n.companion_count && !n.companions) return false;
            if (ni) w.raw(",");
            w.raw("{\"rest_length\":");
            w.f(n.rest_length);
            w.raw(",\"collision_radius\":");
            w.f(n.collision_radius);
            w.raw(",\"weight\":");
            w.f(n.weight);
            w.raw(",\"inertia_cancel\":");
            w.f(n.inertia_cancel);
            w.raw(",\"rest_local_target\":");
            w.v3(n.rest_local_target);
            w.raw(",\"directional_force_mag\":");
            w.f(n.directional_force_mag);
            w.raw(",\"directional_force_scale\":");
            w.f(n.directional_force_scale);
            w.raw(",\"hinge_min\":");
            w.fv(n.hinge_min, 2);
            w.raw(",\"hinge_max\":");
            w.fv(n.hinge_max, 2);
            w.raw(",\"rotation_axis_order\":");
            w.u(n.rotation_axis_order);
            w.raw(",\"companions\":[");
            for (uint32_t k = 0; k < n.companion_count; ++k) {
                if (k) w.raw(",");
                w.raw("{\"chain_index\":");
                w.u(n.companions[k].chain_index);
                w.raw(",\"node_index\":");
                w.u(n.companions[k].node_index);
                w.raw("}");
            }
            w.raw("],\"orient_ref\":{\"enabled\":");
            w.u(n.orient_ref.enabled);
            w.raw(",");
            w.node_ref("target_n", n.orient_ref.target_n);
            w.raw(",");
            w.node_ref("target_u", n.orient_ref.target_u);
            w.raw(",");
            w.node_ref("target_d", n.orient_ref.target_d);
            w.raw(",");
            w.node_ref("target_l", n.orient_ref.target_l);
            w.raw(",");
            w.node_ref("target_r", n.orient_ref.target_r);
            w.raw(",\"local_correction\":");
            w.fv(n.orient_ref.local_correction.m, 16);
            w.raw("}}");
        }
        w.raw("],\"primary_colliders\":[");
        for (uint32_t k = 0; k < c.primary_collider_count; ++k) {
            if (k) w.raw(",");
            w.collider_open(c.primary_colliders[k]);
            write_collider_ext(w, c, 0, k);
            w.raw("}");
        }
        w.raw("],\"secondary_env_colliders\":[");
        for (uint32_t k = 0; k < c.secondary_env_collider_count; ++k) {
            if (k) w.raw(",");
            w.collider_open(c.secondary_env_colliders[k]);
            write_collider_ext(w, c, 1, k);
            w.raw("}");
        }
        w.raw("]");
        // 链级可选键（值为 0 时省略），写在链元素末尾
        if (const MiyuraChainDescEx* x1 = chain_elem_ex(c, 176)) {
            if (x1->flags) {
                w.raw(",\"flags\":");
                w.u(x1->flags);
            }
        }
        if (const MiyuraChainDescEx* x2 = chain_elem_ex(c, 200)) {
            if (x2->retention_k) {
                w.raw(",\"retention_k\":");
                w.u(x2->retention_k);
            }
        }
        w.raw("}");
    }
    w.raw("]}");
    return w.ok;
}

}  // namespace

bool write_model_json(const MiyuraModelDesc& model, FloatEncoding enc, std::string& out) {
    JsonWriter w(enc);
    out.clear();
    if (!write_model_into(w, model)) return false;
    out = std::move(w.s);
    return true;
}

bool write_asset_document(const AssetDocument& d, std::string& out) {
    JsonWriter w(d.float_encoding);
    out.clear();
    w.raw("{\"schema\":\"miyura.asset/1\",\"metadata\":{\"created_abi\":{\"major\":");
    w.u(d.abi_major);
    w.raw(",\"minor\":");
    w.u(d.abi_minor);
    w.raw("},\"profile_version\":");
    w.u(d.profile_version);
    w.raw(",\"extensions\":[");
    static const char kHex[] = "0123456789abcdef";
    for (size_t i = 0; i < d.extensions.size(); ++i) {
        const AssetExtension& x = d.extensions[i];
        if (i) w.raw(",");
        w.raw("{\"extension_id\":");
        w.u(x.extension_id);
        w.raw(",\"version\":");
        w.u(x.version);
        w.raw(",\"params\":\"");
        for (uint8_t b : x.params) {
            w.s.push_back(kHex[b >> 4]);
            w.s.push_back(kHex[b & 0xF]);
        }
        w.raw("\"}");
    }
    w.raw("],\"migration_history\":[]},");  // 写出器一律输出空数组
    w.raw("\"coordinate_system\":{\"handedness\":\"right\",\"up_axis\":\"+Y\",\"bone_axis\":\"+X\",\"unit\":\"meter\"},");
    w.raw(d.float_encoding == FloatEncoding::HexF32 ? "\"float_encoding\":\"hex_f32\","
                                                    : "\"float_encoding\":\"decimal_shortest\",");
    w.raw("\"bone_table\":[");
    for (size_t i = 0; i < d.bones.size(); ++i) {
        if (i) w.raw(",");
        w.raw("{\"bone_id\":");
        w.u(d.bones[i].bone_id);
        w.raw(",\"name\":");
        w.str(d.bones[i].name);
        w.raw("}");
    }
    w.raw("],\"model\":");
    if (!write_model_into(w, d.model.desc)) return false;
    if (!d.editor_json.empty()) {
        w.raw(",\"editor\":");
        w.s += d.editor_json;
    }
    w.raw("}");
    if (!w.ok) return false;
    out = std::move(w.s);
    return true;
}

void make_asset_config(const AssetDocument& doc, const MiyuraTimeAdapterConfig& time_adapter, uint32_t run_mode,
                       std::vector<MiyuraExtensionSelection>& sel_storage, MiyuraInstanceConfig& cfg) {
    sel_storage.clear();
    for (const AssetExtension& x : doc.extensions) {
        MiyuraExtensionSelection s{};
        s.struct_size = sizeof s;
        s.extension_id = x.extension_id;
        s.version = x.version;
        s.params_bytes = static_cast<uint32_t>(x.params.size());
        s.params = x.params.empty() ? nullptr : x.params.data();
        sel_storage.push_back(s);
    }
    cfg = MiyuraInstanceConfig();
    cfg.struct_size = sizeof cfg;
    cfg.profile_version = doc.profile_version;
    cfg.run_mode = run_mode;
    cfg.extension_count = static_cast<uint32_t>(sel_storage.size());
    cfg.model = &doc.model.desc;
    cfg.extensions = sel_storage.empty() ? nullptr : sel_storage.data();
    cfg.time_adapter = time_adapter;
}

MiyuraStatus validate_asset_document(const AssetDocument& doc, const MiyuraTimeAdapterConfig& time_adapter,
                                     uint32_t run_mode, MiyuraErrorDetail* detail) {
    std::vector<MiyuraExtensionSelection> sel;
    MiyuraInstanceConfig cfg;
    make_asset_config(doc, time_adapter, run_mode, sel, cfg);
    return miyura_validate_config(&cfg, detail);
}

}  // namespace miyura_rig
