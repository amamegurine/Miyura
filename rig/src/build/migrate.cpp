// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "build/migrate.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstring>
#include <ctime>
#include <map>
#include <set>

#include "build/asset_v3.h"
#include "common/errors.h"
#include "miyura_rig/miyura_rig.h"
#include "schema/builtin_docs.h"
#include "text/json.h"
#include "topo/context.h"

namespace miyura_rig {

namespace {

constexpr double kV1Step = 1.0 / 60.0;
constexpr double kV1Gravity = 9.81 * kV1Step * kV1Step;  // 0.002725: the v1 gravity of a full-weight preset

std::string num(double v) {
    char b[32];
    const std::to_chars_result r = std::to_chars(b, b + sizeof b, static_cast<float>(v));
    std::string s(b, r.ptr);
    if (s == "-0") s = "0";
    return s;
}

const json::Value* field(const json::Value* o, const char* k) {
    return (o && o->type == json::Type::Object) ? o->find(k) : nullptr;
}

bool number(const json::Value* v, double& out) {
    if (!v || v->type != json::Type::Number) return false;
    out = static_cast<double>(v->f);
    return std::isfinite(out);
}

// An ordered list of "key": raw-JSON pairs (a preset block being rebuilt)
struct Fields {
    std::vector<std::pair<std::string, std::string>> kv;
    void set(const std::string& k, const std::string& raw) {
        for (auto& e : kv)
            if (e.first == k) {
                e.second = raw;
                return;
            }
        kv.emplace_back(k, raw);
    }
    bool has(const std::string& k) const {
        for (const auto& e : kv)
            if (e.first == k) return true;
        return false;
    }
    void write(std::string& o) const {
        o += '{';
        for (size_t i = 0; i < kv.size(); ++i) {
            if (i) o += ',';
            put_json_string(o, kv[i].first);
            o += ':';
            o += kv[i].second;
        }
        o += '}';
    }
};

// A v2 preset rebuilt field by field
struct V2Preset {
    std::string name;
    std::vector<std::pair<std::string, std::string>> head;  // label, solver_kind, category, fabric_tier
    Fields chain, nodes, sheet;
    std::map<std::string, Fields> ext;
    bool cloth = false;

    std::string text() const {
        std::string o = "{";
        o += "\"name\":";
        put_json_string(o, name);
        for (const auto& h : head) {
            o += ',';
            put_json_string(o, h.first);
            o += ':';
            o += h.second;
        }
        auto block = [&](const char* k, const Fields& f) {
            if (f.kv.empty()) return;
            o += ",\"";
            o += k;
            o += "\":";
            f.write(o);
        };
        block("chain", chain);
        block("sheet", sheet);
        block("nodes", nodes);
        if (!ext.empty()) {
            o += ",\"extensions\":{";
            bool first = true;
            for (const auto& e : ext) {
                if (e.second.kv.empty()) continue;
                if (!first) o += ',';
                first = false;
                put_json_string(o, e.first);
                o += ':';
                e.second.write(o);
            }
            o += '}';
        }
        o += '}';
        return o;
    }
};

std::string canon_of(const json::Value& v) {
    std::string s;
    json::canonical(v, s);
    return s;
}

void fill_fields(const json::Value* obj, Fields& f) {
    if (!obj || obj->type != json::Type::Object) return;
    for (size_t i = 0; i < obj->keys.size(); ++i) f.set(obj->keys[i], canon_of(obj->vals[i]));
}

// The built-in v2 preset a v1 preset starts from: same name, else skirt for a radial-hinge (cloth) preset, else long_hair
bool base_preset(const std::string& v1name, bool radial, V2Preset& out, std::string& base_name) {
    const PresetSet& lib = builtin_presets();
    int32_t i = lib.find(v1name);
    base_name = v1name;
    if (i < 0) {
        base_name = radial ? "skirt" : "long_hair";
        i = lib.find(base_name);
    }
    if (i < 0) return false;
    json::Value v;
    Error e;
    const std::string& canon = lib.presets[static_cast<size_t>(i)].canon;
    if (!json::parse(canon.data(), canon.size(), v, e)) return false;
    out = V2Preset();
    out.name = v1name;
    for (const char* k : {"label", "solver_kind", "category", "fabric_tier"})
        if (const json::Value* x = v.find(k)) out.head.emplace_back(k, canon_of(*x));
    fill_fields(v.find("chain"), out.chain);
    fill_fields(v.find("nodes"), out.nodes);
    fill_fields(v.find("sheet"), out.sheet);
    if (const json::Value* ex = v.find("extensions"))
        for (size_t k = 0; k < ex->keys.size(); ++k) fill_fields(&ex->vals[k], out.ext[ex->keys[k]]);
    const json::Value* sk = v.find("solver_kind");
    out.cloth = sk && sk->type == json::Type::String && sk->s.rfind("cloth_sheet.", 0) == 0;
    return true;
}

void set_label(V2Preset& p, const json::Value* label) {
    if (!label || label->type != json::Type::String) return;
    for (auto& h : p.head)
        if (h.first == "label") {
            h.second = canon_of(*label);
            return;
        }
    p.head.insert(p.head.begin(), {"label", canon_of(*label)});
}

// v1 chain-level quantities (a preset's "chain" block, or a v1 asset model chain) onto a v2 preset. v1 used one stiffness and
// one air resistance along the chain, so the per-node curves of the built-in base preset go, unless keep_curves (a v1 asset
// with the per-node stiffness extension, whose values are not read).
void convert_chain(const json::Value* c1, V2Preset& p, MigrationReport& rep, const std::string& obj, bool keep_curves = false) {
    if (!c1) return;
    Fields& tgt = p.cloth ? p.sheet : p.chain;
    double v = 0.0;
    if (number(field(c1, "gravity"), v)) {
        tgt.set("gravity_scale", num(std::max(0.0, std::min(4.0, v / kV1Gravity))));
        rep.add(obj, "gravity", "converted", "gravity_scale = gravity / 0.002725（v1 按 60 Hz 每步）");
    }
    if (number(field(c1, "stiffness"), v)) {
        if (p.cloth) {
            rep.add(obj, "stiffness", "not_preserved", "布片的回复由面料柔度决定，v1 刚度无对应");
        } else {
            p.chain.set("stiffness_rate", num(std::sqrt(std::max(0.0, v)) / kV1Step));
            if (!keep_curves) p.nodes.set("stiffness_mul", "1");
            rep.add(obj, "stiffness", "approximate", "stiffness_rate = sqrt(stiffness) x 60 /s（v1 每步回复比例 → 角频率）");
        }
    }
    if (number(field(c1, "air_resistance"), v)) {
        if (p.cloth) {
            rep.add(obj, "air_resistance", "not_preserved", "布片阻尼由面料与空气动力决定");
        } else if (v > 0.0 && v <= 1.0) {
            p.chain.set("damping_rate", num(-std::log(v) / kV1Step));
            if (!keep_curves) p.nodes.set("damping_mul", "1");
            rep.add(obj, "air_resistance", "converted", "damping_rate = -ln(air_resistance) x 60 /s（每步速度保留比例）");
        } else {
            rep.add(obj, "air_resistance", "not_preserved", "取值不在 (0, 1]");
        }
    }
    if (number(field(c1, "wetness"), v) && v != 0.0) {
        if (p.cloth) {
            rep.add(obj, "wetness", "not_preserved", "布片没有湿度参数");
        } else {
            p.chain.set("wetness", num(std::max(0.0, std::min(1.0, v))));
            rep.add(obj, "wetness", "converted", "");
        }
    }
    if (number(field(c1, "wind_coeff"), v)) {
        tgt.set("wind_response", num(std::max(0.0, std::min(4.0, v))));
        rep.add(obj, "wind_coeff", "approximate", "wind_response 取同值；风场模型不同");
    }
    if (number(field(c1, "move_cancel"), v)) {
        tgt.set("root_linear_inertia_scale", num(std::max(0.0, std::min(1.0, 1.0 - v))));
        rep.add(obj, "move_cancel", "approximate", "root_linear_inertia_scale = 1 - move_cancel");
    }
    if (number(field(c1, "chain_friction"), v) && v != 0.0) rep.add(obj, "chain_friction", "not_preserved", "0.1.2 没有链间摩擦");
    if (number(field(c1, "collision_mode"), v) && v == 0.0)
        rep.add(obj, "collision_mode", "approximate", "碰撞关闭：迁移为该链的碰撞开关（预设本身不再带开关）");
}

// v1 per-node stiffness, (k_root (1 - u)^5 + k_mid) / k_mid times the chain's (u: 0 at the first free node, 1 at the tip),
// as a rate multiplier: its square root.
void convert_stiffness_profile(const json::Value* sp, V2Preset& p, MigrationReport& rep, const std::string& obj) {
    double root = 0.0, mid = 0.0;
    if (!sp || p.cloth || !number(field(sp, "k_root"), root) || !number(field(sp, "k_mid"), mid)) return;
    if (!(root >= 0.0) || !(mid > 0.0)) {
        rep.add(obj, "stiffness_profile", "not_preserved", "k_mid 为 0，没有可换算的基准");
        return;
    }
    std::string keys;
    for (const double u : {0.0, 0.1, 0.2, 0.3, 0.5, 1.0}) {
        const double om = 1.0 - u, m = std::sqrt((root * om * om * om * om * om + mid) / mid);
        keys += (keys.empty() ? "[" : ",[") + num(u) + "," + num(std::min(4.0, m)) + "]";
    }
    p.nodes.set("stiffness_mul", "{\"keys\":[" + keys + "]}");
    rep.add(obj, "stiffness_profile", "approximate", "k_root / k_mid 折成逐节倍率 stiffness_mul；卷曲段 k_curl 与 ref_seg_length 无对应");
}

void convert_nodes(const json::Value* n1, V2Preset& p, MigrationReport& rep, const std::string& obj) {
    if (!n1) return;
    double v = 0.0;
    if (const json::Value* r = field(n1, "collision_radius")) {
        if (p.cloth) {
            rep.add(obj, "collision_radius", "not_preserved", "布片用厚度，不用节点半径");
        } else if (r->type == json::Type::Number || r->type == json::Type::Object) {
            p.nodes.set("radius_m", canon_of(*r));
            rep.add(obj, "collision_radius", "converted", "radius_m（米，曲线照搬）");
        }
    }
    const json::Value *lo = field(n1, "hinge_min"), *hi = field(n1, "hinge_max");
    if (lo && hi && lo->type == json::Type::Array && hi->type == json::Type::Array && lo->arr.size() == 2 && hi->arr.size() == 2) {
        if (p.cloth) {
            rep.add(obj, "hinge_min / hinge_max", "not_preserved", "布片没有节点锥限");
        } else {
            const double kPi = 3.14159265;
            auto c = [&](const json::Value& x, double sign) {
                return num(std::max(0.0, std::min(kPi, sign * static_cast<double>(x.f))));
            };
            p.nodes.set("cone_limit_rad", "[" + c(hi->arr[0], 1.0) + "," + c(lo->arr[0], -1.0) + "," + c(hi->arr[1], 1.0) + "," +
                                              c(lo->arr[1], -1.0) + "]");
            rep.add(obj, "hinge_min / hinge_max", "approximate", "四向锥限 [+x, -x, +z, -z]；铰链轴与锥轴的约定不同");
        }
    }
    if (number(field(n1, "inertia_cancel"), v) && v != 0.0) {
        (p.cloth ? p.sheet : p.chain).set("root_angular_inertia_scale", num(std::max(0.0, std::min(1.0, 1.0 - v))));
        rep.add(obj, "inertia_cancel", "approximate", "root_angular_inertia_scale = 1 - inertia_cancel（逐节点值取整链）");
    }
    if (number(field(n1, "weight"), v) && v != 1.0) rep.add(obj, "weight", "not_preserved", "v1 相对权重；0.1.2 用质量 mass_kg");
    if (number(field(n1, "directional_force_mag"), v) && v != 0.0)
        rep.add(obj, "directional_force", "not_preserved", "逐链方向力不在 0.1.2 基础内（原 X6 只吸收了重力倍率）");
}

// extension fields of a v1 preset ("extensions": {"x5": {...}}) onto the v2 preset
void convert_preset_ext(const json::Value* ex, V2Preset& p, MigrationReport& rep, const std::string& obj) {
    if (!ex || ex->type != json::Type::Object) return;
    static const std::set<std::string> kX2 = {"stiffness", "max_stretch_ratio"};
    static const std::set<std::string> kX5 = {"translation_ratio", "rotation_ratio", "inertia_cap", "blend_weight",
                                             "jump_translation_threshold", "jump_rotation_threshold_rad", "jump_policy", "fade_frames"};
    static const std::set<std::string> kX9 = {"group_mask", "collide_mask", "first_depth", "flags", "radius_scale"};
    static const std::set<std::string> kX12 = {"mode", "flags", "ext_length", "proxy_radius", "max_push_ratio", "axial_feedback"};
    for (size_t k = 0; k < ex->keys.size(); ++k) {
        const std::string& key = ex->keys[k];
        const json::Value& blk = ex->vals[k];
        const std::set<std::string>* known = key == "x2" ? &kX2 : key == "x5" ? &kX5 : key == "x9" ? &kX9 : key == "x12" ? &kX12 : nullptr;
        if (!known) {
            rep.add(obj, "extensions." + key, (key == "x1" || key == "x4" || key == "x6" || key == "x7" || key == "x10" || key == "x11")
                                                  ? "merged_into_base"
                                                  : "not_preserved",
                    "0.1.2 只有 X2 / X5 / X9 / X12 扩展；其余或已并入档案 3 基础，或无法保义");
            continue;
        }
        if (blk.type != json::Type::Object) continue;
        for (size_t f = 0; f < blk.keys.size(); ++f) {
            const std::string& name = blk.keys[f];
            if (!known->count(name)) {
                rep.add(obj, "extensions." + key + "." + name, "not_preserved", "0.1.2 的该扩展没有这个字段");
                continue;
            }
            std::string raw = canon_of(blk.vals[f]);
            const char* status = "converted";
            std::string note;
            if (key == "x5" && name == "inertia_cap" && blk.vals[f].type == json::Type::Number && blk.vals[f].f > 0.0f) {
                // v1 metres per step -> v2 metres per second; a preset carries no frame rate: the v1 60 Hz step
                raw = num(static_cast<double>(blk.vals[f].f) * 60.0);
                status = "approximate";
                note = "米 / 帧 → 米 / 秒：按 v1 每步 60 Hz 换算（×60）；动画帧率不同须重调";
            } else if (key == "x5" && (name == "jump_translation_threshold" || name == "fade_frames")) {
                status = "approximate";
                note = "按帧计的量：0.1.1 与 0.1.2 都按动画帧计，帧率不同须重调";
            }
            if (key == "x12" && name == "mode" && blk.vals[f].type == json::Type::Number && blk.vals[f].f == 1.0f) {
                raw = "2";
                status = "approximate";
                note = "模式 1（蒙皮推导长度）换算为模式 2（固定长度）；ext_length 未给时为 0，须在 0.1.2 里设定";
            }
            p.ext[key].set(name, raw);
            rep.add(obj, "extensions." + key + "." + name, status, note);
        }
    }
}

void report_dropped_blocks(const json::Value& pv, MigrationReport& rep, const std::string& obj) {
    static const char* kDropped[] = {"hinge_radial", "hinge_curvature", "wind", "auto_root_exit", "build_hinge_yield",
                                     "curl_protect"};
    for (const char* k : kDropped)
        if (pv.find(k))
            rep.add(obj, k, "not_preserved", std::strcmp(k, "wind") == 0 ? "0.1.2 的风由会话风场给出，预设不带风噪声" : "0.1.2 没有对应参数");
}

bool fail(Error& err, uint32_t code, const std::string& path) {
    err = Error();
    err.code = code;
    err.path = path;
    err.object_kind = OBJ_DOCUMENT;
    return false;
}

bool v1_schema(const json::Value& doc, const char* key, double want) {
    double v = 0.0;
    return doc.type == json::Type::Object && number(doc.find(key), v) && v == want;
}

// one v1 preset (object) -> v2 preset text
bool convert_preset(const json::Value& pv, const std::string& name, V2Preset& p, MigrationReport& rep) {
    std::string base;
    if (!base_preset(name, pv.find("hinge_radial") != nullptr, p, base)) return false;
    rep.add(name, "(base)", base == name ? "converted" : "approximate",
            base == name ? "以 0.1.2 内置同名预设为底" : "0.1.2 没有同名内置预设，以 " + base + " 为底");
    set_label(p, pv.find("label"));
    convert_chain(pv.find("chain"), p, rep, name);
    convert_stiffness_profile(pv.find("stiffness_profile"), p, rep, name);
    convert_nodes(pv.find("nodes"), p, rep, name);
    double m = 0.0;
    if (number(pv.find("collision_margin"), m)) {
        (p.cloth ? p.sheet : p.chain).set("collision_margin_m", num(std::max(0.0, m)));
        rep.add(name, "collision_margin", "converted", "collision_margin_m（米）");
    }
    convert_preset_ext(pv.find("extensions"), p, rep, name);
    report_dropped_blocks(pv, rep, name);
    return true;
}

std::vector<uint8_t> unhex(const std::string& s) {
    std::vector<uint8_t> out;
    if (s.size() % 2) return out;
    for (size_t i = 0; i + 1 < s.size(); i += 2) {
        auto nib = [](char c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : -1; };
        const int hi = nib(s[i]), lo = nib(s[i + 1]);
        if (hi < 0 || lo < 0) return {};
        out.push_back(static_cast<uint8_t>((hi << 4) | lo));
    }
    return out;
}

uint32_t u32(const std::vector<uint8_t>& b, size_t at) {
    uint32_t v = 0;
    if (at + 4 <= b.size()) std::memcpy(&v, b.data() + at, 4);
    return v;
}
float f32(const std::vector<uint8_t>& b, size_t at) {
    float v = 0.0f;
    if (at + 4 <= b.size()) std::memcpy(&v, b.data() + at, 4);
    return v;
}

struct V1Ext {
    uint32_t id = 0, version = 0;
    std::vector<uint8_t> bytes;
};

std::vector<V1Ext> v1_extensions(const json::Value& doc) {
    std::vector<V1Ext> out;
    const json::Value* ex = field(field(&doc, "metadata"), "extensions");
    if (!ex || ex->type != json::Type::Array) return out;
    for (const json::Value& e : ex->arr) {
        V1Ext x;
        double v = 0.0;
        if (number(field(&e, "extension_id"), v)) x.id = static_cast<uint32_t>(v);
        if (number(field(&e, "version"), v)) x.version = static_cast<uint32_t>(v);
        const json::Value* pm = field(&e, "params");
        if (pm && pm->type == json::Type::String) x.bytes = unhex(pm->s);
        out.push_back(std::move(x));
    }
    return out;
}

const char* ext_status(uint32_t id) {
    switch (id) {
        case 2u: case 5u: case 9u: case 12u: return "converted";
        case 1u: case 4u: case 6u: case 7u: case 10u: case 11u: return "merged_into_base";
        default: return "not_preserved";
    }
}

void report_v1_extensions(const std::vector<V1Ext>& exts, MigrationReport& rep) {
    for (const V1Ext& x : exts) {
        const std::string obj = "x" + std::to_string(x.id);
        const char* st = ext_status(x.id);
        rep.add(obj, "v" + std::to_string(x.version), st,
                std::strcmp(st, "converted") == 0 ? "按链与字段换算到 0.1.2 的同名扩展（细节见各链条目）"
                : std::strcmp(st, "merged_into_base") == 0 ? "已并入档案 3 基础行为，其余部分无法保义"
                                                            : "0.1.2 没有该扩展，无法保义");
    }
}

std::string iso_date() {
    const std::time_t t = std::time(nullptr);
    std::tm tm{};
#if defined(_WIN32)
    gmtime_s(&tm, &t);
#else
    gmtime_r(&t, &tm);
#endif
    char b[16];
    std::strftime(b, sizeof b, "%Y-%m-%d", &tm);
    return b;
}

}  // namespace

void MigrationReport::add(const std::string& object, const std::string& field_name, const char* status, const std::string& note) {
    items.push_back(Item{object, field_name, status, note});
}

std::string MigrationReport::text() const {
    std::map<std::string, uint32_t> count;
    for (const Item& i : items) ++count[i.status];
    std::string o = "{\"format\":\"miyura.migration/1\",\"kind\":";
    put_json_string(o, kind);
    o += ",\"summary\":{";
    bool first = true;
    for (const auto& c : count) {
        if (!first) o += ',';
        first = false;
        put_json_string(o, c.first);
        o += ':' + std::to_string(c.second);
    }
    o += "},\"items\":[";
    for (size_t k = 0; k < items.size(); ++k) {
        if (k) o += ',';
        o += "{\"object\":";
        put_json_string(o, items[k].object);
        o += ",\"field\":";
        put_json_string(o, items[k].field);
        o += ",\"status\":";
        put_json_string(o, items[k].status);
        o += ",\"note\":";
        put_json_string(o, items[k].note);
        o += '}';
    }
    o += "],\"notes\":[";
    for (size_t k = 0; k < notes.size(); ++k) {
        if (k) o += ',';
        put_json_string(o, notes[k]);
    }
    o += "]}";
    return o;
}

bool migrate_presets_v1(const json::Value& doc, std::string& out, MigrationReport& rep, Error& err) {
    rep.kind = "presets";
    if (!v1_schema(doc, "schema_version", 1.0)) return fail(err, CODE_UNSUPPORTED_SCHEMA_VERSION, "/schema_version");
    const json::Value* ps = doc.find("presets");
    if (!ps || ps->type != json::Type::Array) return fail(err, CODE_TYPE_MISMATCH, "/presets");
    out = "{\"schema_version\":2,\"presets\":[";
    std::set<std::string> seen;
    bool first = true;
    for (size_t i = 0; i < ps->arr.size(); ++i) {
        const json::Value& pv = ps->arr[i];
        const json::Value* nm = field(&pv, "name");
        if (!nm || nm->type != json::Type::String || nm->s.empty() || !seen.insert(nm->s).second)
            return fail(err, CODE_TYPE_MISMATCH, "/presets/" + std::to_string(i) + "/name");
        V2Preset p;
        if (!convert_preset(pv, nm->s, p, rep)) return fail(err, CODE_UNSUPPORTED_SCHEMA_VERSION, "/presets/" + std::to_string(i));
        if (!first) out += ',';
        first = false;
        out += p.text();
    }
    out += "]}";
    rep.notes.push_back("迁移产物是 schema_version 2 的预设文档；v1 的数值按 60 Hz 每步换算，手感需在 0.1.2 里复核");
    rep.notes.push_back("要原样复现 0.1.1 的结果，请安装 0.1.1 归档版插件");
    // the result must load as presets v2
    MiyuraRigContext* probe = nullptr;
    miyura_rig_create(&probe);
    MiyuraRigError e;
    std::memset(&e, 0, sizeof e);
    e.struct_size = sizeof e;
    const MiyuraRigStatus st = miyura_rig_load_presets(probe, out.data(), out.size(), &e);
    miyura_rig_destroy(probe);
    if (st != MIYURA_RIG_OK) {
        err = Error();
        err.code = e.code ? e.code : CODE_UNSUPPORTED;
        err.path = e.path;
        return false;
    }
    return true;
}

bool migrate_rules_v1(const json::Value& doc, std::string& out, MigrationReport& rep, Error& err) {
    rep.kind = "rules";
    if (!v1_schema(doc, "schema_version", 1.0)) return fail(err, CODE_UNSUPPORTED_SCHEMA_VERSION, "/schema_version");
    const PresetSet& lib = builtin_presets();
    std::string body;
    for (size_t i = 0; i < doc.keys.size(); ++i) {
        if (doc.keys[i] == "schema_version") continue;
        body += ',';
        put_json_string(body, doc.keys[i]);
        body += ':';
        body += canon_of(doc.vals[i]);
        if (doc.keys[i] == "rules" && doc.vals[i].type == json::Type::Array)
            for (const json::Value& r : doc.vals[i].arr) {
                const json::Value *nm = field(&r, "name"), *pr = field(&r, "preset");
                const std::string rn = (nm && nm->type == json::Type::String) ? nm->s : "?";
                if (pr && pr->type == json::Type::String && lib.find(pr->s) < 0)
                    rep.add(rn, "preset", "not_found", "规则引用的预设 " + pr->s + " 不在 0.1.2 内置库里：需随预设一同迁移");
                else
                    rep.add(rn, "patterns", "converted", "");
            }
    }
    out = "{\"schema_version\":2" + body + "}";
    rep.notes.push_back("规则表结构不变，只升 schema_version；0.1.2 内置表另有新增条目，可改用内置表");
    MiyuraRigContext* probe = nullptr;
    miyura_rig_create(&probe);
    MiyuraRigError e;
    std::memset(&e, 0, sizeof e);
    e.struct_size = sizeof e;
    const MiyuraRigStatus st = miyura_rig_load_rules(probe, out.data(), out.size(), &e);
    miyura_rig_destroy(probe);
    if (st != MIYURA_RIG_OK) {
        err = Error();
        err.code = e.code ? e.code : CODE_UNSUPPORTED;
        err.path = e.path;
        return false;
    }
    return true;
}

static bool has_node_stiffness(const std::vector<V1Ext>& exts) {  // X1: per-node stiffness
    return std::any_of(exts.begin(), exts.end(), [](const V1Ext& x) { return x.id == 1u; });
}

void inspect_v1_items(const json::Value& doc, MigrationReport& rep) {
    rep.kind = "asset";
    const std::vector<V1Ext> exts = v1_extensions(doc);
    const json::Value* binding = field(field(&doc, "editor"), "miyura_rig");
    const json::Value* chains = field(field(&doc, "model"), "chains");
    const json::Value* bchains = field(binding, "chains");
    const size_t n = chains && chains->type == json::Type::Array ? chains->arr.size() : 0;
    for (size_t i = 0; i < n; ++i) {
        const json::Value* bc = (bchains && bchains->type == json::Type::Array && i < bchains->arr.size()) ? &bchains->arr[i] : nullptr;
        const json::Value* bones = field(bc, "bones");
        std::string obj = "chain " + std::to_string(i);
        if (bones && bones->type == json::Type::Array && !bones->arr.empty() && bones->arr[0].type == json::Type::String)
            obj = bones->arr[0].s;
        if (!bc) {
            rep.add(obj, "(chain)", "not_preserved", "没有 editor.miyura_rig 绑定：链对不到宿主骨骼");
            continue;
        }
        rep.add(obj, "(chain)", "converted", "按绑定的骨名在宿主骨架上重新识别");
        const json::Value* pr = field(bc, "preset");
        V2Preset p;
        std::string base;
        const std::string pn = (pr && pr->type == json::Type::String && !pr->s.empty()) ? pr->s : "long_hair";
        if (base_preset(pn, false, p, base)) {
            convert_chain(&chains->arr[i], p, rep, obj, has_node_stiffness(exts));
            if (const json::Value* nodes = field(&chains->arr[i], "nodes"); nodes && nodes->type == json::Type::Array && !nodes->arr.empty())
                convert_nodes(&nodes->arr[0], p, rep, obj);
        }
    }
    report_v1_extensions(exts, rep);
    rep.notes.push_back("迁移需要：已载入的宿主骨架（v1 资产没有骨骼位置）与宿主约定");
    rep.notes.push_back("复现 0.1.1 的原镜头：安装 0.1.1 归档版插件与求解库；迁移不保证原轨迹，旧快照不转换");
}

bool migrate_asset_v1(const Context& c, const json::Value& doc, uint32_t flags, std::string& out, MigrationReport& rep, Error& err) {
    (void)flags;
    rep.kind = "asset";
    const json::Value* sv = doc.type == json::Type::Object ? doc.find("schema") : nullptr;
    if (!sv || sv->type != json::Type::String || sv->s != "miyura.asset/1") return fail(err, CODE_UNSUPPORTED_SCHEMA_VERSION, "/schema");
    const json::Value* binding = field(field(&doc, "editor"), "miyura_rig");
    const json::Value* mchains = field(field(&doc, "model"), "chains");
    const json::Value* bchains = field(binding, "chains");
    if (!binding || !bchains || bchains->type != json::Type::Array) {
        inspect_v1_items(doc, rep);
        rep.notes.push_back("建议：在新骨架上重新分析，再按名套用迁移过的预设（migrate_presets）");
        return fail(err, CODE_ASSET_NO_BINDING, "/editor/miyura_rig");
    }
    if (!c.has_conv || !c.has_skel) {
        err = Error();
        err.code = CODE_WRONG_STATE;
        err.object_kind = OBJ_MODEL;
        rep.notes.push_back("迁移前先载入宿主约定与宿主骨架");
        return false;
    }
    const size_t M = bchains->arr.size();
    std::map<std::string, int32_t> host;
    for (size_t b = 0; b < c.skel.bones.size(); ++b) host.emplace(c.skel.bones[b].name, static_cast<int32_t>(b));
    // bone table of the v1 document (X5 reference bones are bone ids)
    std::map<uint32_t, std::string> bone_of_id;
    if (const json::Value* bt = doc.find("bone_table"); bt && bt->type == json::Type::Array)
        for (const json::Value& e : bt->arr) {
            double id = 0.0;
            const json::Value* nm = field(&e, "name");
            if (number(field(&e, "bone_id"), id) && nm && nm->type == json::Type::String) bone_of_id[static_cast<uint32_t>(id)] = nm->s;
        }

    // ---- per chain: root, preset (converted from the asset's own values), switches
    struct ChainPlan {
        std::string root, preset_text, preset_name;
        bool collision = true, usable = false;
        V2Preset p;
        std::string ref_bone;
    };
    std::vector<ChainPlan> plan(M);
    const std::vector<V1Ext> exts = v1_extensions(doc);
    for (size_t i = 0; i < M; ++i) {
        const json::Value& bc = bchains->arr[i];
        const json::Value* bones = field(&bc, "bones");
        ChainPlan& cp = plan[i];
        if (!bones || bones->type != json::Type::Array || bones->arr.empty() || bones->arr[0].type != json::Type::String) {
            rep.add("chain " + std::to_string(i), "bones", "not_preserved", "绑定里没有骨名");
            continue;
        }
        cp.root = bones->arr[0].s;
        bool all = true;
        for (const json::Value& b : bones->arr)
            if (b.type != json::Type::String || !host.count(b.s)) all = false;
        if (!all) {
            rep.add(cp.root, "(chain)", "not_found", "链上的骨在宿主骨架里不全，已跳过");
            continue;
        }
        cp.usable = true;
        const json::Value* ce = field(&bc, "collision_enabled");
        cp.collision = !(ce && ce->type == json::Type::Bool && !ce->b);
        const json::Value* pr = field(&bc, "preset");
        const std::string pn = (pr && pr->type == json::Type::String && !pr->s.empty()) ? pr->s : "long_hair";
        std::string base;
        if (!base_preset(pn, field(&bc, "radial") && field(&bc, "radial")->type == json::Type::Array, cp.p, base))
            return fail(err, CODE_UNSUPPORTED, "/editor/miyura_rig/chains/" + std::to_string(i));
        rep.add(cp.root, "(base)", base == pn ? "converted" : "approximate", "预设 " + pn + (base == pn ? "：以 0.1.2 内置同名预设为底" : "：以 " + base + " 为底"));
        const json::Value* mc = (mchains && mchains->type == json::Type::Array && i < mchains->arr.size()) ? &mchains->arr[i] : nullptr;
        convert_chain(mc, cp.p, rep, cp.root, has_node_stiffness(exts));
        if (const json::Value* nodes = field(mc, "nodes"); nodes && nodes->type == json::Type::Array && !nodes->arr.empty())
            convert_nodes(&nodes->arr[0], cp.p, rep, cp.root);
        if (!cp.collision) rep.add(cp.root, "collision_enabled", "converted", "链碰撞关闭");
        if (field(&bc, "wind") && field(&bc, "wind")->type == json::Type::Object)
            rep.add(cp.root, "wind", "not_preserved", "0.1.2 的风由会话风场给出");
    }

    // ---- extension blocks (model chain order = binding order)
    report_v1_extensions(exts, rep);
    struct Link {
        std::string a, b;
        uint32_t depth, pairs;
        float k, s;
    };
    std::vector<Link> links;
    uint32_t x2_iters = 0;
    for (const V1Ext& x : exts) {
        const std::vector<uint8_t>& b = x.bytes;
        if (x.id == 2u && b.size() >= 16) {
            x2_iters = u32(b, 4);
            const uint32_t L = u32(b, 8);
            for (uint32_t l = 0; l < L && 16 + 32 * (l + 1) <= b.size(); ++l) {
                const size_t r = 16 + 32 * static_cast<size_t>(l);
                const uint32_t ca = u32(b, r), cb = u32(b, r + 4);
                if (ca < M && cb < M && plan[ca].usable && plan[cb].usable) {
                    links.push_back({plan[ca].root, plan[cb].root, u32(b, r + 8), u32(b, r + 12), f32(b, r + 16), f32(b, r + 20)});
                    rep.add(plan[ca].root + " - " + plan[cb].root, "x2 link", "converted", "链对与深度照搬");
                } else {
                    rep.add("x2 link " + std::to_string(l), "chains", "not_found", "连接的链未迁移");
                }
            }
        } else if (x.id == 5u && b.size() >= 16) {
            static const char* kF[6] = {"translation_ratio", "rotation_ratio", "inertia_cap", "blend_weight", "jump_translation_threshold",
                                        "jump_rotation_threshold_rad"};
            for (uint32_t i = 0; i < M && 16 + 36 * (i + 1) <= b.size(); ++i) {
                if (!plan[i].usable) continue;
                const size_t r = 16 + 36 * static_cast<size_t>(i);
                Fields& f = plan[i].p.ext["x5"];
                for (int k = 0; k < 6; ++k) f.set(kF[k], num(f32(b, r + 4 * static_cast<size_t>(k))));
                // inertia_cap: v1 metres per frame -> v2 metres per second over the nominal frame interval
                const float cap = f32(b, r + 8);
                if (cap > 0.0f) f.set("inertia_cap", num(static_cast<double>(cap) / static_cast<double>(c.nominal_frame_dt)));
                f.set("jump_policy", std::to_string(u32(b, r + 28)));
                f.set("fade_frames", std::to_string(u32(b, r + 32)));
                rep.add(plan[i].root, "x5", "approximate",
                        "inertia_cap 米 / 帧 → 米 / 秒，按名义帧间隔 " + num(static_cast<double>(c.nominal_frame_dt)) +
                            " s 换算；突变阈值与渐入帧数仍按帧计：帧率不同须重调");
                const uint32_t ref = u32(b, r + 24);
                if (ref != 0xFFFFFFFFu) {
                    const auto it = bone_of_id.find(ref);
                    if (it != bone_of_id.end() && host.count(it->second)) {
                        plan[i].ref_bone = it->second;
                        rep.add(plan[i].root, "x5 reference bone", "converted", "参考骨 " + it->second + "（转为根槽位）");
                    } else {
                        rep.add(plan[i].root, "x5 reference bone", "not_found", "参考骨不在宿主骨架里");
                    }
                }
            }
        } else if (x.id == 9u && b.size() >= 16) {
            for (uint32_t i = 0; i < M && 16 + 20 * (i + 1) <= b.size(); ++i) {
                if (!plan[i].usable) continue;
                const size_t r = 16 + 20 * static_cast<size_t>(i);
                Fields& f = plan[i].p.ext["x9"];
                f.set("group_mask", std::to_string(u32(b, r)));
                f.set("collide_mask", std::to_string(u32(b, r + 4)));
                f.set("first_depth", std::to_string(std::max(1u, u32(b, r + 8))));
                f.set("flags", std::to_string(u32(b, r + 12) & 3u));
                f.set("radius_scale", num(f32(b, r + 16)));
                rep.add(plan[i].root, "x9", "converted", "");
            }
        } else if (x.id == 12u && b.size() >= 16) {
            const uint32_t K = u32(b, 4);
            for (uint32_t k = 0; k < K && 16 + 28 * (k + 1) <= b.size(); ++k) {
                const size_t r = 16 + 28 * static_cast<size_t>(k);
                const uint32_t mi = u32(b, r);
                if (mi >= M || !plan[mi].usable) continue;
                Fields& f = plan[mi].p.ext["x12"];
                uint32_t mode = u32(b, r + 4);
                float len = f32(b, r + 12);
                if (mode == 1u) {
                    // the hem extends by the length of the chain's last bone on the host skeleton
                    const json::Value* bones = field(&bchains->arr[mi], "bones");
                    len = static_cast<float>(c.skel.bones[static_cast<size_t>(host[bones->arr.back().s])].length);
                    mode = 2u;
                    rep.add(plan[mi].root, "x12 mode", "approximate", "模式 1 换算为模式 2，长度取宿主骨架上末端骨的长度");
                } else {
                    rep.add(plan[mi].root, "x12", "converted", "");
                }
                f.set("mode", std::to_string(mode));
                f.set("flags", std::to_string(u32(b, r + 8) & 3u));
                f.set("ext_length", num(len));
                f.set("proxy_radius", num(f32(b, r + 16)));
                f.set("max_push_ratio", num(std::max(1.17549435e-38f, f32(b, r + 20))));
                f.set("axial_feedback", num(f32(b, r + 24)));
            }
        }
    }

    // ---- presets: one per distinct converted text (chains sharing a v1 preset with equal values share one)
    std::map<std::string, std::string> name_of_text;
    std::set<std::string> used;
    for (ChainPlan& cp : plan) {
        if (!cp.usable) continue;
        const std::string t0 = cp.p.text();
        const auto it = name_of_text.find(t0);
        if (it != name_of_text.end()) {
            cp.preset_name = it->second;
            continue;
        }
        std::string nm = cp.p.name;
        if (used.count(nm)) nm += "@" + cp.root;
        used.insert(nm);
        cp.p.name = nm;
        cp.preset_name = nm;
        name_of_text[t0] = nm;
        cp.preset_text = cp.p.text();
    }
    std::string presets = "{\"schema_version\":2,\"presets\":[";
    bool first = true;
    for (const Preset& bp : builtin_presets().presets) {
        if (used.count(bp.name)) continue;
        if (!first) presets += ',';
        first = false;
        presets += bp.canon;
    }
    for (const ChainPlan& cp : plan)
        if (!cp.preset_text.empty()) {
            if (!first) presets += ',';
            first = false;
            presets += cp.preset_text;
        }
    presets += "]}";

    // ---- rebuild on the host skeleton in a private context, then write the compact form
    MiyuraRigContext tmp;
    tmp.c.conv = c.conv;
    tmp.c.has_conv = true;
    tmp.c.skel = c.skel;
    tmp.c.has_skel = true;
    tmp.c.skin = c.skin;
    tmp.c.up = c.up;
    tmp.c.has_up = c.has_up;
    tmp.c.nominal_frame_dt = c.nominal_frame_dt;
    MiyuraRigError e;
    std::memset(&e, 0, sizeof e);
    e.struct_size = sizeof e;
    auto rig_fail = [&](const char* where) {
        err = Error();
        err.code = e.code ? e.code : CODE_UNSUPPORTED;
        err.path = e.path;
        rep.notes.push_back(std::string("重建失败于 ") + where + "：" + e.message);
        return false;
    };
    const std::string& rules = builtin_rules().canon;
    if (miyura_rig_load_rules(&tmp, rules.data(), rules.size(), &e) != MIYURA_RIG_OK) return rig_fail("load_rules");
    if (miyura_rig_load_presets(&tmp, presets.data(), presets.size(), &e) != MIYURA_RIG_OK) return rig_fail("load_presets");
    if (x2_iters >= 1u) {
        const float it = static_cast<float>(std::min(16u, x2_iters));
        miyura_rig_set_extension_param(&tmp, 2u, "iteration_count", 15, &it, 1u, &e);
    }
    // chain set = the binding's chains: discovered ones kept, missing ones added by root, others removed
    std::set<std::string> want;
    for (const ChainPlan& cp : plan)
        if (cp.usable) want.insert(cp.root);
    if (miyura_rig_discover_chains(&tmp, 0u, &e) != MIYURA_RIG_OK) return rig_fail("discover_chains");
    auto chains_now = [&]() {
        std::map<std::string, uint32_t> m;
        uint32_t n = 0;
        miyura_rig_get_chain_count(&tmp, &n);
        for (uint32_t i = 0; i < n; ++i) {
            MiyuraRigChainInfo ci;
            std::memset(&ci, 0, sizeof ci);
            ci.struct_size = sizeof ci;
            if (miyura_rig_get_chain_info(&tmp, i, &ci) == MIYURA_RIG_OK && ci.root_bone < tmp.c.skel.bones.size())
                m.emplace(tmp.c.skel.bones[ci.root_bone].name, i);
        }
        return m;
    };
    {
        const std::map<std::string, uint32_t> found = chains_now();
        bool changed = false;
        for (const std::string& r : want)
            if (!found.count(r)) {
                miyura_rig_manual_add_chain_root(&tmp, static_cast<uint32_t>(host[r]));
                changed = true;
            }
        for (const auto& f : found)
            if (!want.count(f.first)) {
                miyura_rig_manual_remove_chain_root(&tmp, static_cast<uint32_t>(host[f.first]));
                changed = true;
            }
        if (changed && miyura_rig_discover_chains(&tmp, 0u, &e) != MIYURA_RIG_OK) return rig_fail("discover_chains");
    }
    const std::map<std::string, uint32_t> found = chains_now();
    std::vector<int32_t> refs(found.size() + 1, -1);
    bool any_ref = false;
    for (const ChainPlan& cp : plan) {
        if (!cp.usable) continue;
        const auto it = found.find(cp.root);
        if (it == found.end()) {
            rep.add(cp.root, "(chain)", "not_found", "宿主骨架上识别不出这条链");
            continue;
        }
        int32_t pi = -1;
        miyura_rig_find_preset(&tmp, cp.preset_name.c_str(), &pi);
        if (pi >= 0) miyura_rig_set_chain_preset(&tmp, it->second, pi);
        if (!cp.collision) miyura_rig_set_chain_collision_enabled(&tmp, it->second, 0u);
        if (!cp.ref_bone.empty() && it->second < refs.size()) {
            refs[it->second] = host[cp.ref_bone];
            any_ref = true;
        }
    }
    if (any_ref && miyura_rig_set_chain_reference_bones(&tmp, refs.data(), static_cast<uint32_t>(found.size()), &e) != MIYURA_RIG_OK)
        return rig_fail("set_chain_reference_bones");
    if (!links.empty()) {
        std::vector<MiyuraRigX2Link> ls;
        for (const Link& l : links) {
            const auto a = found.find(l.a), b = found.find(l.b);
            if (a == found.end() || b == found.end()) continue;
            ls.push_back(MiyuraRigX2Link{a->second, b->second, l.depth, l.pairs, l.k, l.s});
        }
        if (!ls.empty() && miyura_rig_set_x2_links(&tmp, ls.data(), static_cast<uint32_t>(ls.size()), &e) != MIYURA_RIG_OK)
            return rig_fail("set_x2_links");
    }
    MiyuraRigBuildOptions bo;
    std::memset(&bo, 0, sizeof bo);
    bo.struct_size = sizeof bo;
    if (miyura_rig_build_model(&tmp, &bo, &e) != MIYURA_RIG_OK) return rig_fail("build_model");

    // ---- the migration record, then the compact form
    AssetMigration g;
    g.from_schema = "miyura.asset/1";
    double prof = 1.0;
    number(field(field(&doc, "metadata"), "profile_version"), prof);
    g.from_profile = static_cast<uint32_t>(prof);
    g.tool = std::string("miyura_rig ") + std::to_string(MIYURA_RIG_ABI_MAJOR) + "." + std::to_string(MIYURA_RIG_ABI_MINOR) + "." +
             std::to_string(MIYURA_RIG_PATCH) + " migrate_asset";
    g.date = iso_date();
    rep.notes.push_back("迁移不保证原轨迹；复现 0.1.1 原镜头请用 0.1.1 归档版插件，旧快照不转换");
    g.report_digest = json::sha256_hex(rep.text());
    // earlier entries of the v1 document are kept ahead of this one
    if (const json::Value* mh = field(field(&doc, "metadata"), "migration_history"); mh && mh->type == json::Type::Array)
        for (const json::Value& m : mh->arr) {
            AssetMigration o;
            const json::Value *fs = field(&m, "from_schema"), *tl = field(&m, "tool"), *dt = field(&m, "date"), *rd = field(&m, "report_digest");
            double fp = 0.0;
            number(field(&m, "from_profile"), fp);
            o.from_schema = fs && fs->type == json::Type::String ? fs->s : "";
            o.tool = tl && tl->type == json::Type::String ? tl->s : "";
            o.date = dt && dt->type == json::Type::String ? dt->s : "";
            o.report_digest = rd && rd->type == json::Type::String ? rd->s : "";
            o.from_profile = static_cast<uint32_t>(fp);
            tmp.c.asset.migrations.push_back(o);
        }
    tmp.c.asset.migrations.push_back(g);
    Error we;
    if (!asset_v3_export_compact(tmp.c, 0u, out, we)) {
        err = we;
        return false;
    }
    return true;
}

}  // namespace miyura_rig
