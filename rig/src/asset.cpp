// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// （rig ABI 1.3）：角色资产 .miyura 的导出与读入。见 asset.h。
#include "asset.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <unordered_map>

#include "context.h"
#include "documents.h"

namespace miyura_rig {

namespace {

constexpr uint32_t kX4Id = 4, kX4Header = 16, kX4Rec = 60;  // X4 参数块布局（与 rigext_x4.cpp 一致）

bool fail(Error& e, uint32_t code, uint32_t kind, const std::string& path = std::string(), int32_t chain = -1,
          int32_t node = -1) {
    e = Error();
    e.code = code;
    e.object_kind = kind;
    e.path = path;
    e.chain_index = chain;
    e.object_index = chain;
    e.node_index = node;
    return false;
}

std::string idx_path(const std::string& base, size_t i) { return base + "/" + std::to_string(i); }

// ---------------------------------------------------------------- editor 区写出
struct EdWriter {
    std::string s;
    bool hex = false;
    bool ok = true;
    void raw(const char* t) { s += t; }
    void key(const char* k) {
        s.push_back('"');
        s += k;
        s += "\":";
    }
    void u(uint64_t x) { s += std::to_string(x); }
    void f(float x) {
        std::string t;
        if (hex) {
            if (!format_hex_f32(x, t)) { ok = false; return; }
            s.push_back('"');
            s += t;
            s.push_back('"');
        } else {
            if (!format_decimal_f32(x, t)) { ok = false; return; }
            s += t;
        }
    }
    void fv(const float* p, size_t n) {
        s.push_back('[');
        for (size_t i = 0; i < n; ++i) {
            if (i) s.push_back(',');
            f(p[i]);
        }
        s.push_back(']');
    }
    void str(const std::string& t) {
        if (!append_json_string(s, t)) ok = false;
    }
    void hex64(uint64_t v) {
        static const char kHex[] = "0123456789abcdef";
        s.push_back('"');
        for (int k = 15; k >= 0; --k) s.push_back(kHex[(v >> (4 * k)) & 0xF]);
        s.push_back('"');
    }
};

// X4 块中骨骼为 NONE 的记录（世界锚定：地面平面等场景数据）
void scene_x4_records(const BuiltModel& bm, std::vector<uint32_t>& out) {
    out.clear();
    for (const BuiltModel::ExtBlockOut& b : bm.ext_blocks) {
        if (b.id != kX4Id || b.bytes.size() < kX4Header) continue;
        uint32_t K = 0;
        std::memcpy(&K, b.bytes.data() + 4, 4);
        for (uint32_t k = 0; k < K; ++k) {
            const size_t r = kX4Header + static_cast<size_t>(kX4Rec) * k;
            if (r + 12 > b.bytes.size()) break;
            uint32_t bone_a = 0;
            std::memcpy(&bone_a, b.bytes.data() + r + 8, 4);
            if (bone_a == MIYURA_BONE_ID_NONE) out.push_back(k);
        }
    }
}

bool write_editor(const MiyuraRigContext& ctx, const BuiltModel& bm, const AssetExportOptions& opt, std::string& out) {
    const ModelState& ms = ctx.model;
    const Skeleton& sk = ms.skel;
    EdWriter w;
    w.hex = opt.hex_f32;
    w.raw("{\"miyura_rig\":{");
    w.key("format");
    w.u(kAssetEditorFormat);
    w.raw(",\"rig_abi\":{\"major\":");
    const uint32_t abi_maj = (bm.from_asset && bm.asset_rig_abi_major != 0) ? bm.asset_rig_abi_major : MIYURA_RIG_ABI_MAJOR;
    const uint32_t abi_min = (bm.from_asset && bm.asset_rig_abi_major != 0) ? bm.asset_rig_abi_minor : MIYURA_RIG_ABI_MINOR;
    w.u(abi_maj);
    w.raw(",\"minor\":");
    w.u(abi_min);
    w.raw("},");
    w.key("build_flags");
    w.u(bm.build_flags);
    w.raw(",");
    w.key("armature_scale");
    w.f(static_cast<float>(ms.has_armature_world ? ms.armature_scale : 1.0));
    w.raw(",\"chains\":[");
    const size_t M = bm.chains.size();
    for (size_t mi = 0; mi < M; ++mi) {
        if (mi) w.raw(",");
        w.raw("{\"bones\":[");
        for (size_t k = 0; k < bm.model_bones[mi].size(); ++k) {
            if (k) w.raw(",");
            w.str(sk.bones[bm.model_bones[mi][k]].name);
        }
        w.raw("],\"parent_bone\":");
        const Layout& ly = bm.layout[mi];
        const int32_t pb = ly.external_index >= 0 ? bm.external_parent[static_cast<size_t>(ly.external_index)] : -1;
        if (pb >= 0) w.str(sk.bones[static_cast<size_t>(pb)].name);
        else w.raw("null");
        w.raw(",\"tail\":");
        w.raw(bm.tail_node[mi] ? "true" : "false");
        w.raw(",\"radial\":");
        if (bm.has_radial[mi]) w.fv(bm.radial[mi].data(), 3);
        else w.raw("null");
        // 湍流：与会话创建时的取值规则一致（资产模式取资产值；否则取生效预设）
        bool has_wind = false;
        WindParams wp;
        std::string group, preset, source;
        if (bm.from_asset) {
            has_wind = bm.asset_has_wind[mi] != 0;
            wp = bm.asset_wind[mi];
            group = bm.asset_group[mi];
            preset = bm.asset_preset[mi];
            source = bm.asset_source[mi];
        } else {
            const ChainTopo& ct = ms.chains[bm.src_of_model[mi]];
            const int32_t pi = ct.preset_index;
            if (pi >= 0 && static_cast<size_t>(pi) < ctx.presets.presets.size()) {
                const Preset& pr = ctx.presets.presets[static_cast<size_t>(pi)];
                has_wind = pr.has_wind;
                wp = pr.wind;
                preset = pr.name;
            }
            if (ct.rule_index >= 0 && static_cast<size_t>(ct.rule_index) < ctx.rules.rules.size())
                group = ctx.rules.rules[static_cast<size_t>(ct.rule_index)].name;
            source = (ct.flags & MIYURA_RIG_CHAIN_FLAG_MANUAL_ADDED)  ? "manual"
                     : (ct.flags & MIYURA_RIG_CHAIN_FLAG_PHYSICS_RIG) ? "physics_rig"
                                                                       : "auto";
        }
        w.raw(",\"wind\":");
        if (has_wind) {
            w.raw("{\"seed\":");
            w.hex64(wp.seed);
            w.raw(",\"frequency\":");
            w.f(wp.frequency);
            w.raw(",\"amplitude\":");
            w.f(wp.amplitude);
            w.raw(",\"sync\":");
            w.f(wp.sync);
            w.raw("}");
        } else {
            w.raw("null");
        }
        w.raw(",\"group\":");
        w.str(group);
        w.raw(",\"preset\":");
        w.str(preset);
        w.raw(",\"source\":");
        w.str(source);
        const bool col_en = bm.from_asset ? (mi < bm.asset_collision_enabled.size() ? bm.asset_collision_enabled[mi] != 0 : true)
                                          : ms.chains[bm.src_of_model[mi]].collision_enabled;
        if (!col_en) w.raw(",\"collision_enabled\":false");
        w.raw("}");
    }
    w.raw("],\"scene_x4\":[");
    std::vector<uint32_t> sx;
    scene_x4_records(bm, sx);
    for (size_t i = 0; i < sx.size(); ++i) {
        if (i) w.raw(",");
        w.u(sx[i]);
    }
    w.raw("]");

    // 手工覆盖（按根骨名；预设 / 规则按名字）
    {
        struct Ent {
            const Overrides::Group* g = nullptr;
            const std::pair<uint32_t, uint32_t>* f = nullptr;
            bool nocol = false;
        };
        std::map<uint32_t, Ent> per_root;
        for (const auto& kv : ms.ov.group) per_root[kv.first].g = &kv.second;
        for (const auto& kv : ms.ov.filter) per_root[kv.first].f = &kv.second;
        for (uint32_t b : ms.ov.collision_disabled) per_root[b].nocol = true;
        w.raw(",\"overrides\":{\"add_roots\":[");
        bool first = true;
        for (uint32_t b : ms.ov.add_roots) {
            if (b >= sk.bones.size()) continue;
            if (!first) w.raw(",");
            first = false;
            w.str(sk.bones[b].name);
        }
        w.raw("],\"remove_roots\":[");
        first = true;
        for (uint32_t b : ms.ov.remove_roots) {
            if (b >= sk.bones.size()) continue;
            if (!first) w.raw(",");
            first = false;
            w.str(sk.bones[b].name);
        }
        w.raw("],\"chains\":[");
        first = true;
        for (const auto& kv : per_root) {
            if (kv.first >= sk.bones.size()) continue;
            if (!first) w.raw(",");
            first = false;
            w.raw("{\"root\":");
            w.str(sk.bones[kv.first].name);
            if (const Overrides::Group* g = kv.second.g) {
                if (g->preset == -1) {
                    w.raw(",\"preset\":null");
                } else if (g->preset >= 0 && static_cast<size_t>(g->preset) < ctx.presets.presets.size()) {
                    w.raw(",\"preset\":");
                    w.str(ctx.presets.presets[static_cast<size_t>(g->preset)].name);
                }
                if (g->rule >= 0 && static_cast<size_t>(g->rule) < ctx.rules.rules.size()) {
                    w.raw(",\"rule\":");
                    w.str(ctx.rules.rules[static_cast<size_t>(g->rule)].name);
                }
            }
            if (const std::pair<uint32_t, uint32_t>* f = kv.second.f) {
                w.raw(",\"filter\":[");
                w.u(f->first);
                w.raw(",");
                w.u(f->second);
                w.raw("]");
            }
            if (kv.second.nocol) w.raw(",\"collision_enabled\":false");
            w.raw("}");
        }
        w.raw("]}");
    }

    // 实例级扩展设置（显式启用与 set_extension_param 设置过的字段）
    {
        const ExtRegistry& reg = default_registry();
        w.raw(",\"ext_instance\":{\"enabled\":[");
        bool first = true;
        for (uint32_t i = 0; i < reg.count; ++i) {
            const ExtDesc* d = reg.items[i];
            if (!d || d->id == 0 || d->id > kMaxExt || !ms.ext_inst.enable[d->id - 1]) continue;
            if (!first) w.raw(",");
            first = false;
            w.u(d->id);
        }
        w.raw("],\"fields\":[");
        first = true;
        for (uint32_t i = 0; i < reg.count; ++i) {
            const ExtDesc* d = reg.items[i];
            if (!d || d->id == 0 || d->id > kMaxExt) continue;
            const std::vector<ExtFieldValue>& fv = ms.ext_inst.fields[d->id - 1];
            for (uint32_t j = 0; j < fv.size() && j < d->field_count; ++j) {
                if (!fv[j].present || d->fields[j].kind != ExtFieldKind::Instance) continue;
                if (!first) w.raw(",");
                first = false;
                w.raw("{\"ext\":");
                w.u(d->id);
                w.raw(",\"field\":");
                w.str(d->fields[j].name);
                w.raw(",\"value\":");
                w.fv(fv[j].v, std::min<uint32_t>(d->fields[j].comps, 4u));
                w.raw("}");
            }
        }
        w.raw("]}");
    }

    // 可选 mesh_fit 元信息（维持 kAssetEditorFormat = 1，默认 0.75 / 0.0 或非 mesh_fit 严格省略）
    {
        bool write_mf = false;
        float mf_q = 0.75f, mf_m = 0.0f;
        if (bm.from_asset) {
            if (bm.asset_has_mesh_fit) {
                write_mf = true;
                mf_q = bm.asset_mesh_fit_quantile;
                mf_m = bm.asset_mesh_fit_margin;
            }
        } else if (ms.meshfit.valid) {
            const float q = ms.meshfit.last_opts.radius_quantile;
            const float m = ms.meshfit.last_opts.radius_margin;
            if (m != 0.0f || q != 0.75f) {
                write_mf = true;
                mf_q = q;
                mf_m = m;
            }
        }
        if (write_mf) {
            w.raw(",\"mesh_fit\":{\"radius_quantile\":");
            w.f(mf_q);
            w.raw(",\"radius_margin\":");
            w.f(mf_m);
            w.raw("}");
        }
    }

    if (!opt.no_sources) {
        w.raw(",\"sources\":{");
        bool any = false;
        if (!ctx.rules_text.empty()) {
            w.raw("\"rules\":");
            w.str(ctx.rules_text);
            any = true;
        }
        if (!ctx.presets.presets.empty()) {
            std::string pt;
            export_preset_set(ctx.presets, pt);
            if (any) w.raw(",");
            w.raw("\"presets\":");
            w.str(pt);
        }
        w.raw("}");
    }
    w.raw("}}");
    if (!w.ok) return false;
    out = std::move(w.s);
    return true;
}

// ---------------------------------------------------------------- editor 区读入
struct EdReader {
    Error& err;
    bool hex = false;
    const json::Value* obj(const json::Value& parent, const char* k, const std::string& path, bool required) {
        const json::Value* v = parent.find(k);
        if (!v) {
            if (required) fail(err, CODE_ASSET_NO_BINDING, OBJ_DOCUMENT, path + "/" + k);
            return nullptr;
        }
        return v;
    }
    bool type(const json::Value* v, json::Type t, const std::string& path) {
        if (v->type != t) return fail(err, CODE_TYPE_MISMATCH, OBJ_DOCUMENT, path);
        return true;
    }
    bool u32(const json::Value& v, const std::string& path, uint32_t& out) {
        uint64_t x = 0;
        if (v.type != json::Type::Number || !v.as_uint64(x) || x > 0xFFFFFFFFull)
            return fail(err, CODE_TYPE_MISMATCH, OBJ_DOCUMENT, path);
        out = static_cast<uint32_t>(x);
        return true;
    }
    bool f32(const json::Value& v, const std::string& path, float& out) {
        if (hex) {
            if (v.type != json::Type::String || !parse_hex_f32(v.s, out))
                return fail(err, CODE_TYPE_MISMATCH, OBJ_DOCUMENT, path);
        } else {
            if (v.type != json::Type::Number) return fail(err, CODE_TYPE_MISMATCH, OBJ_DOCUMENT, path);
            out = v.f;
        }
        if (!std::isfinite(out)) return fail(err, CODE_NON_FINITE_INPUT, OBJ_DOCUMENT, path);
        return true;
    }
    bool str(const json::Value& v, const std::string& path, std::string& out) {
        if (v.type != json::Type::String) return fail(err, CODE_TYPE_MISMATCH, OBJ_DOCUMENT, path);
        out = v.s;
        return true;
    }
    bool hex64(const json::Value& v, const std::string& path, uint64_t& out) {
        if (v.type != json::Type::String || v.s.size() != 16) return fail(err, CODE_TYPE_MISMATCH, OBJ_DOCUMENT, path);
        out = 0;
        for (char c : v.s) {
            int d = c >= '0' && c <= '9' ? c - '0' : (c >= 'a' && c <= 'f' ? c - 'a' + 10 : -1);
            if (d < 0) return fail(err, CODE_TYPE_MISMATCH, OBJ_DOCUMENT, path);
            out = (out << 4) | static_cast<uint64_t>(d);
        }
        return true;
    }
};

struct ChainBind {
    std::vector<std::string> bones;
    bool has_parent = false;
    std::string parent;
    bool tail = true;
    bool has_radial = false;
    Vec3f radial{};
    bool has_wind = false;
    WindParams wind;
    std::string group, preset, source;
    bool collision_enabled = true;
};

struct EditorData {
    uint32_t rig_abi_major = 0, rig_abi_minor = 0;
    uint32_t build_flags = 0;
    bool has_mesh_fit = false;
    float mesh_fit_quantile = 0.75f;
    float mesh_fit_margin = 0.0f;
    std::vector<ChainBind> chains;
    const json::Value* overrides = nullptr;
    const json::Value* ext_instance = nullptr;
    const json::Value* sources = nullptr;
};

bool read_editor(const AssetDocument& doc, EditorData& ed, Error& err) {
    const std::string base = "/editor/miyura_rig";
    const json::Value* root = doc.has_editor ? doc.editor.find("miyura_rig") : nullptr;
    if (!root || root->type != json::Type::Object) return fail(err, CODE_ASSET_NO_BINDING, OBJ_DOCUMENT, base);
    EdReader r{err};
    r.hex = doc.float_encoding == FloatEncoding::HexF32;
    const json::Value* v = r.obj(*root, "format", base, true);
    if (!v) return false;
    uint32_t fmt = 0;
    if (!r.u32(*v, base + "/format", fmt)) return false;
    if (fmt != kAssetEditorFormat) return fail(err, CODE_ASSET_NO_BINDING, OBJ_DOCUMENT, base + "/format");
    if (const json::Value* ra = root->find("rig_abi")) {
        const std::string rap = base + "/rig_abi";
        if (!r.type(ra, json::Type::Object, rap)) return false;
        const json::Value *maj = r.obj(*ra, "major", rap, true), *minv = maj ? r.obj(*ra, "minor", rap, true) : nullptr;
        if (!minv || !r.u32(*maj, rap + "/major", ed.rig_abi_major) || !r.u32(*minv, rap + "/minor", ed.rig_abi_minor))
            return false;
    }
    if (!(v = r.obj(*root, "build_flags", base, true)) || !r.u32(*v, base + "/build_flags", ed.build_flags))
        return false;
    const json::Value* ch = r.obj(*root, "chains", base, true);
    if (!ch || !r.type(ch, json::Type::Array, base + "/chains")) return false;
    ed.chains.resize(ch->arr.size());
    for (size_t c = 0; c < ch->arr.size(); ++c) {
        const std::string cp = idx_path(base + "/chains", c);
        const json::Value& e = ch->arr[c];
        if (!r.type(&e, json::Type::Object, cp)) return false;
        ChainBind& b = ed.chains[c];
        const json::Value* bv = r.obj(e, "bones", cp, true);
        if (!bv || !r.type(bv, json::Type::Array, cp + "/bones")) return false;
        b.bones.resize(bv->arr.size());
        for (size_t k = 0; k < bv->arr.size(); ++k)
            if (!r.str(bv->arr[k], idx_path(cp + "/bones", k), b.bones[k])) return false;
        const json::Value* pv = r.obj(e, "parent_bone", cp, true);
        if (!pv) return false;
        if (pv->type != json::Type::Null) {
            if (!r.str(*pv, cp + "/parent_bone", b.parent)) return false;
            b.has_parent = true;
        }
        const json::Value* tv = r.obj(e, "tail", cp, true);
        if (!tv || !r.type(tv, json::Type::Bool, cp + "/tail")) return false;
        b.tail = tv->b;
        const json::Value* rv = r.obj(e, "radial", cp, true);
        if (!rv) return false;
        if (rv->type != json::Type::Null) {
            if (rv->type != json::Type::Array || rv->arr.size() != 3)
                return fail(err, CODE_TYPE_MISMATCH, OBJ_DOCUMENT, cp + "/radial");
            for (int k = 0; k < 3; ++k)
                if (!r.f32(rv->arr[static_cast<size_t>(k)], idx_path(cp + "/radial", static_cast<size_t>(k)), b.radial[k]))
                    return false;
            b.has_radial = true;
        }
        const json::Value* wv = r.obj(e, "wind", cp, true);
        if (!wv) return false;
        if (wv->type != json::Type::Null) {
            const std::string wp = cp + "/wind";
            if (!r.type(wv, json::Type::Object, wp)) return false;
            const json::Value* x;
            if (!(x = r.obj(*wv, "seed", wp, true)) || !r.hex64(*x, wp + "/seed", b.wind.seed)) return false;
            if (!(x = r.obj(*wv, "frequency", wp, true)) || !r.f32(*x, wp + "/frequency", b.wind.frequency)) return false;
            if (!(x = r.obj(*wv, "amplitude", wp, true)) || !r.f32(*x, wp + "/amplitude", b.wind.amplitude)) return false;
            if (!(x = r.obj(*wv, "sync", wp, true)) || !r.f32(*x, wp + "/sync", b.wind.sync)) return false;
            if (b.wind.frequency < 0.0f || b.wind.amplitude < 0.0f || b.wind.sync < 0.0f || b.wind.sync > 1.0f)
                return fail(err, CODE_BAD_WIND_PARAM, OBJ_DOCUMENT, wp);
            b.has_wind = true;
        }
        for (const char* k : {"group", "preset", "source"}) {
            const json::Value* sv = e.find(k);
            if (!sv) continue;
            std::string& dst = k[0] == 'g' ? b.group : (k[0] == 'p' ? b.preset : b.source);
            if (!r.str(*sv, cp + "/" + k, dst)) return false;
        }
        if (const json::Value* cv = e.find("collision_enabled")) {
            if (!r.type(cv, json::Type::Bool, cp + "/collision_enabled")) return false;
            b.collision_enabled = cv->b;
        }
    }
    ed.overrides = root->find("overrides");
    ed.ext_instance = root->find("ext_instance");
    ed.sources = root->find("sources");
    if (const json::Value* mf = root->find("mesh_fit")) {
        const std::string mfp = base + "/mesh_fit";
        if (!r.type(mf, json::Type::Object, mfp)) return false;
        const json::Value* qv = r.obj(*mf, "radius_quantile", mfp, true);
        const json::Value* mv = qv ? r.obj(*mf, "radius_margin", mfp, true) : nullptr;
        if (!mv || !r.f32(*qv, mfp + "/radius_quantile", ed.mesh_fit_quantile) ||
            !r.f32(*mv, mfp + "/radius_margin", ed.mesh_fit_margin))
            return false;
        if (!(ed.mesh_fit_quantile > 0.0f && ed.mesh_fit_quantile <= 1.0f))
            return fail(err, CODE_OUT_OF_RANGE, OBJ_DOCUMENT, mfp + "/radius_quantile");
        if (!(ed.mesh_fit_margin >= 0.0f))
            return fail(err, CODE_OUT_OF_RANGE, OBJ_DOCUMENT, mfp + "/radius_margin");
        ed.has_mesh_fit = true;
    }
    return true;
}

// 骨名 -> 下标（宿主骨架）。重名的名字映射为 -2。
struct NameMap {
    std::unordered_map<std::string, int32_t> m;
    explicit NameMap(const Skeleton& sk) {
        for (size_t i = 0; i < sk.bones.size(); ++i) {
            auto it = m.find(sk.bones[i].name);
            if (it == m.end()) m.emplace(sk.bones[i].name, static_cast<int32_t>(i));
            else it->second = -2;
        }
    }
    // 成功写 out；找不到 / 重名报错（定位 path）
    bool get(const std::string& name, const std::string& path, uint32_t& out, Error& err) const {
        auto it = m.find(name);
        if (it == m.end()) {
            fail(err, CODE_ASSET_BONE_NOT_FOUND, OBJ_BONE, path);
            err.bone_name = name;
            return false;
        }
        if (it->second < 0) {
            fail(err, CODE_ASSET_BONE_AMBIGUOUS, OBJ_BONE, path);
            err.bone_name = name;
            return false;
        }
        out = static_cast<uint32_t>(it->second);
        return true;
    }
};

double max_dev3(const Vec3f& a, const MiyuraVec3& b) {
    return std::max({std::fabs(static_cast<double>(a[0]) - b.x), std::fabs(static_cast<double>(a[1]) - b.y),
                     std::fabs(static_cast<double>(a[2]) - b.z)});
}

// 规则 / 预设原文、手工覆盖、实例级扩展设置的恢复（全部写进临时对象，提交时一次替换）
struct Restored {
    bool has_rules = false, has_presets = false;
    std::string rules_text;
    RuleSet rules;
    PresetSet presets;
    Overrides ov;
    ExtInstanceSettings ext;
};

bool restore_editing(const MiyuraRigContext& ctx, const EditorData& ed, const Skeleton& sk, const NameMap& names,
                     bool hex, Restored& out, Error& err) {
    const std::string base = "/editor/miyura_rig";
    EdReader r{err};
    r.hex = hex;
    if (ed.sources) {
        const std::string sp = base + "/sources";
        if (!r.type(ed.sources, json::Type::Object, sp)) return false;
        auto load = [&](const char* key, auto loader) -> int {  // 1 载入，0 缺键，-1 失败
            const json::Value* t = ed.sources->find(key);
            if (!t) return 0;
            const std::string kp = sp + "/" + key;
            if (t->type != json::Type::String) {
                fail(err, CODE_TYPE_MISMATCH, OBJ_DOCUMENT, kp);
                return -1;
            }
            json::Value d;
            Error e;
            if (!json::parse(t->s.data(), t->s.size(), d, e) || !loader(d, e)) {
                err = e;
                err.path = kp + e.path;
                return -1;
            }
            return 1;
        };
        int rs = load("rules", [&](const json::Value& d, Error& e) { return load_rule_set(d, out.rules, e); });
        if (rs < 0) return false;
        if (rs > 0) {
            out.has_rules = true;
            out.rules_text = ed.sources->find("rules")->s;
        }
        int ps = load("presets", [&](const json::Value& d, Error& e) { return load_preset_set(d, out.presets, e); });
        if (ps < 0) return false;
        out.has_presets = ps > 0;
    }
    const RuleSet& rules = out.has_rules ? out.rules : ctx.rules;
    const PresetSet& presets = out.has_presets ? out.presets : ctx.presets;

    if (ed.overrides) {
        const std::string op = base + "/overrides";
        if (!r.type(ed.overrides, json::Type::Object, op)) return false;
        for (int which = 0; which < 2; ++which) {
            const char* k = which ? "remove_roots" : "add_roots";
            const json::Value* a = ed.overrides->find(k);
            if (!a) continue;
            const std::string ap = op + "/" + k;
            if (!r.type(a, json::Type::Array, ap)) return false;
            for (size_t i = 0; i < a->arr.size(); ++i) {
                std::string nm;
                uint32_t b = 0;
                if (!r.str(a->arr[i], idx_path(ap, i), nm) || !names.get(nm, idx_path(ap, i), b, err)) return false;
                (which ? out.ov.remove_roots : out.ov.add_roots).insert(b);
            }
        }
        if (const json::Value* cs = ed.overrides->find("chains")) {
            const std::string cp = op + "/chains";
            if (!r.type(cs, json::Type::Array, cp)) return false;
            for (size_t i = 0; i < cs->arr.size(); ++i) {
                const std::string ep = idx_path(cp, i);
                const json::Value& e = cs->arr[i];
                if (!r.type(&e, json::Type::Object, ep)) return false;
                const json::Value* rv = r.obj(e, "root", ep, true);
                std::string nm;
                uint32_t root = 0;
                if (!rv || !r.str(*rv, ep + "/root", nm) || !names.get(nm, ep + "/root", root, err)) return false;
                Overrides::Group g;
                bool has_g = false;
                if (const json::Value* pv = e.find("preset")) {
                    has_g = true;
                    if (pv->type == json::Type::Null) {
                        g.preset = -1;
                    } else {
                        std::string pn;
                        if (!r.str(*pv, ep + "/preset", pn)) return false;
                        g.preset = presets.find(pn);
                        if (g.preset < 0) return fail(err, CODE_NOT_FOUND, OBJ_PRESET, ep + "/preset");
                    }
                }
                if (const json::Value* rv2 = e.find("rule")) {
                    has_g = true;
                    std::string rn;
                    if (!r.str(*rv2, ep + "/rule", rn)) return false;
                    for (size_t q = 0; q < rules.rules.size(); ++q)
                        if (rules.rules[q].name == rn) g.rule = static_cast<int32_t>(q);
                    if (g.rule < 0) return fail(err, CODE_NOT_FOUND, OBJ_RULE, ep + "/rule");
                }
                if (has_g) out.ov.group[root] = g;
                if (const json::Value* fv = e.find("filter")) {
                    uint32_t gr = 0, mk = 0;
                    if (fv->type != json::Type::Array || fv->arr.size() != 2 || !r.u32(fv->arr[0], ep + "/filter/0", gr) ||
                        !r.u32(fv->arr[1], ep + "/filter/1", mk))
                        return fail(err, CODE_TYPE_MISMATCH, OBJ_DOCUMENT, ep + "/filter");
                    out.ov.filter[root] = {gr, mk};
                }
                if (const json::Value* cv = e.find("collision_enabled")) {
                    if (!r.type(cv, json::Type::Bool, ep + "/collision_enabled")) return false;
                    if (!cv->b) out.ov.collision_disabled.insert(root);
                }
            }
        }
    }
    (void)sk;

    if (ed.ext_instance) {
        const std::string xp = base + "/ext_instance";
        if (!r.type(ed.ext_instance, json::Type::Object, xp)) return false;
        const ExtRegistry& reg = default_registry();
        if (const json::Value* en = ed.ext_instance->find("enabled")) {
            if (!r.type(en, json::Type::Array, xp + "/enabled")) return false;
            for (size_t i = 0; i < en->arr.size(); ++i) {
                uint32_t id = 0;
                Error e;
                if (!r.u32(en->arr[i], idx_path(xp + "/enabled", i), id)) return false;
                if (!ext_set_enabled(out.ext, reg, id, true, e)) {
                    err = e;
                    err.path = idx_path(xp + "/enabled", i);
                    return false;
                }
            }
        }
        if (const json::Value* fs = ed.ext_instance->find("fields")) {
            if (!r.type(fs, json::Type::Array, xp + "/fields")) return false;
            for (size_t i = 0; i < fs->arr.size(); ++i) {
                const std::string fp = idx_path(xp + "/fields", i);
                const json::Value& e = fs->arr[i];
                if (!r.type(&e, json::Type::Object, fp)) return false;
                const json::Value *iv = r.obj(e, "ext", fp, true), *nv = iv ? r.obj(e, "field", fp, true) : nullptr,
                                  *vv = nv ? r.obj(e, "value", fp, true) : nullptr;
                uint32_t id = 0;
                std::string nm;
                if (!vv || !r.u32(*iv, fp + "/ext", id) || !r.str(*nv, fp + "/field", nm) ||
                    !r.type(vv, json::Type::Array, fp + "/value"))
                    return false;
                if (vv->arr.size() > 4) return fail(err, CODE_LIMIT_EXCEEDED, OBJ_DOCUMENT, fp + "/value");
                float vals[4] = {};
                for (size_t k = 0; k < vv->arr.size(); ++k)
                    if (!r.f32(vv->arr[k], idx_path(fp + "/value", k), vals[k])) return false;
                Error e2;
                if (!ext_set_instance_field(out.ext, reg, id, nm, vals, static_cast<uint32_t>(vv->arr.size()), e2)) {
                    err = e2;
                    err.path = fp;
                    return false;
                }
            }
        }
    }
    return true;
}

}  // namespace

// ================================================================ 导出
bool export_asset(const MiyuraRigContext& ctx, const AssetExportOptions& opt, std::string& out, Error& err) {
    const ModelState& ms = ctx.model;
    if (!ms.built_valid || !ms.built) return fail(err, CODE_WRONG_STATE, OBJ_MODEL);
    const BuiltModel& bm = *ms.built;
    sync_core_desc(bm);

    AssetDocument d;
    MiyuraVersionInfo vi{};
    vi.struct_size = sizeof vi;
    if (miyura_query_version(&vi) != MIYURA_OK) return fail(err, CODE_CORE_RUNTIME_ERROR, OBJ_MODEL);
    d.abi_major = vi.abi_major;  // 核心库 ABI
    d.abi_minor = vi.abi_minor;
    d.profile_version = bm.profile_version;
    for (const BuiltModel::ExtBlockOut& b : bm.ext_blocks) d.extensions.push_back({b.id, b.version, b.bytes});
    d.float_encoding = opt.hex_f32 ? FloatEncoding::HexF32 : FloatEncoding::DecimalShortest;
    for (size_t j = 0; j < bm.collision_bones.size(); ++j)
        d.bones.push_back({static_cast<uint32_t>(j), ms.skel.bones[bm.collision_bones[j]].name});

    AssetModel& am = d.model;
    const size_t M = bm.chains.size();
    for (size_t c = 0; c < M; ++c) {
        MiyuraChainDesc cd = bm.chains[c];
        cd.struct_size = sizeof(MiyuraChainDesc);
        cd.nodes = nullptr;
        cd.primary_colliders = cd.secondary_env_colliders = nullptr;
        am.chains.push_back(cd);
        for (const MiyuraNodeDesc& nd : bm.nodes[c]) {
            MiyuraNodeDesc n = nd;
            for (uint32_t k = 0; k < nd.companion_count; ++k) am.companions.push_back(nd.companions[k]);
            n.companions = nullptr;
            am.nodes.push_back(n);
        }
        for (size_t k = 0; k < bm.prim[c].size(); ++k) {
            am.colliders.push_back(bm.prim[c][k]);
            am.min_node.push_back(c < bm.min_node.size() && k < bm.min_node[c].size() ? bm.min_node[c][k] : 0u);
            am.ref_flags.push_back(c < bm.ref_flags.size() && k < bm.ref_flags[c].size() ? bm.ref_flags[c][k] : 0u);
            am.node_mask.push_back(c < bm.node_mask.size() && k < bm.node_mask[c].size() ? bm.node_mask[c][k] : 0u);
        }
        // 二级环境碰撞体紧随本链主层之后（documents relink 同序）；逐引用数组按 0
        if (c < bm.sec.size())
            for (const MiyuraStaticCollider& s : bm.sec[c]) {
                am.colliders.push_back(s);
                am.min_node.push_back(0u);
                am.ref_flags.push_back(0u);
                am.node_mask.push_back(0u);
            }
        am.chain_flags.push_back(c < bm.chain_flags.size() ? bm.chain_flags[c] : 0u);
        am.retention_k.push_back(c < bm.retention_k.size() ? bm.retention_k[c] : 0u);
    }
    am.relink();
    if (!write_editor(ctx, bm, opt, d.editor_json)) return fail(err, CODE_NON_FINITE_INPUT, OBJ_DOCUMENT, "/editor");
    std::string text;
    if (!write_asset_document(d, text)) return fail(err, CODE_NON_FINITE_INPUT, OBJ_MODEL);
    out = std::move(text);
    return true;
}

// ================================================================ 读入
bool import_asset(MiyuraRigContext& ctx, const char* data, size_t len, const AssetImportOptions& opt, Error& err) {
    ModelState& ms = ctx.model;
    if (!ms.has_conv || !ms.has_skel) return fail(err, CODE_WRONG_STATE, OBJ_MODEL);
    const Skeleton& sk = ms.skel;

    // 1. 格式层（信封、model 子树、扩展版本）
    AssetDocument doc;
    if (!load_asset_text(data, len, doc, err)) {
        if (err.line == 0) json::line_column(data, len, static_cast<size_t>(err.offset), err.line, err.column);
        return false;
    }
    const MiyuraModelDesc& md = doc.model.desc;
    const uint32_t M = md.chain_count;
    // 同伴引用、二级环境碰撞体（C6）、五点朝向参考（C11）均原样读入
    // bone_table 必须恰为 0..K-1（会话按 bone_id = 下标逐帧送碰撞骨）
    const size_t K = doc.bones.size();
    std::vector<int32_t> id_at(K, -1);
    for (size_t i = 0; i < K; ++i) {
        const uint32_t id = doc.bones[i].bone_id;
        if (id >= K) return fail(err, CODE_UNSUPPORTED, OBJ_BONE, "/bone_table/" + std::to_string(i) + "/bone_id");
        id_at[id] = static_cast<int32_t>(i);
    }

    // 2. editor 区绑定
    EditorData ed;
    if (!read_editor(doc, ed, err)) return false;
    if (ed.chains.size() != M)
        return fail(err, CODE_ASSET_TOPOLOGY_MISMATCH, OBJ_MODEL, "/editor/miyura_rig/chains");
    const NameMap names(sk);
    const bool terminal_mode = (ed.build_flags & MIYURA_RIG_BUILD_TERMINAL_LAST_BONE) != 0;

    std::unique_ptr<BuiltModel> bm(new BuiltModel());
    BuiltModel& m = *bm;
    m.from_asset = true;
    m.profile_version = doc.profile_version;
    m.build_flags = ed.build_flags;
    m.collision_bones.resize(K);
    for (size_t j = 0; j < K; ++j) {
        uint32_t b = 0;
        const size_t ti = static_cast<size_t>(id_at[j]);
        if (!names.get(doc.bones[ti].name, "/bone_table/" + std::to_string(ti) + "/name", b, err)) return false;
        m.collision_bones[j] = b;
    }

    m.chains.assign(M, MiyuraChainDesc());
    m.nodes.assign(M, {});
    m.prim.assign(M, {});
    m.sec.assign(M, {});
    m.comp.assign(M, {});
    m.target_src.assign(M, -1);
    m.target_gated.assign(M, 0u);
    m.min_node.assign(M, {});
    m.chain_flags.assign(M, 0u);
    m.model_bones.assign(M, {});
    m.has_radial.assign(M, 0u);
    m.radial.assign(M, Vec3f{});
    m.tail_node.assign(M, 1u);
    m.asset_has_wind.assign(M, 0u);
    m.asset_wind.assign(M, WindParams());
    m.asset_group.assign(M, std::string());
    m.asset_preset.assign(M, std::string());
    m.asset_source.assign(M, std::string());
    m.asset_collision_enabled.assign(M, 1u);
    m.asset_rig_abi_major = ed.rig_abi_major;
    m.asset_rig_abi_minor = ed.rig_abi_minor;
    m.asset_has_mesh_fit = ed.has_mesh_fit;
    m.asset_mesh_fit_quantile = ed.mesh_fit_quantile;
    m.asset_mesh_fit_margin = ed.mesh_fit_margin;
    bool any_rf = false, any_rk = false, any_nm = false;
    std::vector<std::vector<uint8_t>> rf(M);
    std::vector<std::vector<uint64_t>> nm(M);
    std::vector<uint32_t> rk(M, 0u);
    std::vector<std::vector<Mat>> frames(M);
    uint32_t flat = 0, rest_base = 0, ext_count = 0, term_count = 0, out_slots = 0;
    double max_dev = 0.0;
    uint32_t warn_count = 0;
    size_t coll_at = 0, node_at = 0;
    const MiyuraChainDescEx* cx = doc.model.chains_ex.empty() ? nullptr : doc.model.chains_ex.data();

    for (uint32_t c = 0; c < M; ++c) {
        const MiyuraChainDesc& cd = doc.model.chains[c];
        const ChainBind& cb = ed.chains[c];
        const std::string cp = "/editor/miyura_rig/chains/" + std::to_string(c);
        const int32_t ic = static_cast<int32_t>(c);
        // 主干骨：宿主里须为一条父子链
        ChainTopo t;
        for (size_t k = 0; k < cb.bones.size(); ++k) {
            uint32_t b = 0;
            if (!names.get(cb.bones[k], cp + "/bones/" + std::to_string(k), b, err)) return false;
            if (k > 0 && sk.bones[b].parent != static_cast<int32_t>(t.bones.back()))
                return fail(err, CODE_ASSET_TOPOLOGY_MISMATCH, OBJ_CHAIN, cp + "/bones/" + std::to_string(k), ic);
            t.bones.push_back(b);
        }
        if (t.bones.empty()) return fail(err, CODE_ASSET_TOPOLOGY_MISMATCH, OBJ_CHAIN, cp + "/bones", ic);
        t.tail_node = cb.tail;
        const std::vector<Vec3f> P = chain_node_positions(sk, t, terminal_mode);
        const uint32_t N = static_cast<uint32_t>(P.size());
        const bool has_term = t.tail_node && terminal_mode && t.bones.size() >= 2;
        if (N != cd.node_count || (has_term ? 1u : 0u) != cd.has_terminal_bone)
            return fail(err, CODE_ASSET_TOPOLOGY_MISMATCH, OBJ_CHAIN, cp + "/bones", ic);

        // 父变换
        Mat Mp = mat_identity();
        int32_t ext_bone = -1;
        if (cd.has_external_parent) {
            if (cb.has_parent) {
                uint32_t pb = 0;
                if (!names.get(cb.parent, cp + "/parent_bone", pb, err)) return false;
                bool anc = false;  // 外部父骨须为根骨的祖先（锚点 = 最近的非候选祖先）
                for (int32_t a = sk.bones[t.bones[0]].parent; a >= 0; a = sk.bones[static_cast<size_t>(a)].parent)
                    if (a == static_cast<int32_t>(pb)) { anc = true; break; }
                if (!anc) return fail(err, CODE_ASSET_TOPOLOGY_MISMATCH, OBJ_CHAIN, cp + "/parent_bone", ic);
                ext_bone = static_cast<int32_t>(pb);
                Mp = mat_from(sk.bones[pb].rest);
            }
        } else {
            const uint32_t pc = cd.parent_ref.chain_index, pn = cd.parent_ref.node_index;
            if (pc >= c || pn >= doc.model.chains[pc].node_count)
                return fail(err, CODE_ASSET_TOPOLOGY_MISMATCH, OBJ_CHAIN, "/model/chains/" + std::to_string(c), ic);
            // is_terminal = 1：父变换为父链终端矩阵（此前读入忽略该位，按节点 0 取帧）
            if (cd.parent_ref.is_terminal) {
                const MiyuraChainDesc& pcd = doc.model.chains[pc];
                if (!pcd.has_terminal_bone || pn != 0)
                    return fail(err, CODE_ASSET_TOPOLOGY_MISMATCH, OBJ_CHAIN, "/model/chains/" + std::to_string(c), ic);
                Mp = terminal_frame(frames[pc][pcd.node_count - 1u], pcd.terminal_length);
            } else {
                Mp = frames[pc][pn];
            }
        }
        ChainRest rest;
        compute_chain_rest(Mp, P, rest, cb.has_radial ? &cb.radial : nullptr);
        frames[c] = rest.frames;

        // 静止几何核对（权威米；核心始终用资产里的值）
        double cdev = max_dev3(rest.t_local, cd.local_root_offset);
        if (has_term)
            cdev = std::max(cdev, std::fabs(sk.bones[t.bones.back()].length - static_cast<double>(cd.terminal_length)));
        auto account = [&](double dv, int32_t node) -> bool {
            max_dev = std::max(max_dev, dv);
            if (dv >= static_cast<double>(opt.rest_fail_m) && !opt.allow_rest_mismatch) {
                fail(err, CODE_ASSET_REST_MISMATCH, OBJ_NODE, cp, ic, node);
                return false;
            }
            if (dv >= static_cast<double>(opt.rest_warn_m)) ++warn_count;
            return true;
        };
        if (!account(cdev, 0)) return false;
        for (uint32_t i = 1; i < N; ++i) {
            const MiyuraNodeDesc& nd = cd.nodes[i - 1];
            const double dv = std::max(std::fabs(static_cast<double>(rest.L[i]) - nd.rest_length),
                                       max_dev3(rest.r_rest[i], nd.rest_local_target));
            if (!account(dv, static_cast<int32_t>(i))) return false;
        }

        // 模型：原样
        MiyuraChainDesc ch = cd;
        ch.struct_size = sizeof(MiyuraChainDesc);
        ch.nodes = nullptr;
        ch.primary_colliders = ch.secondary_env_colliders = nullptr;
        m.chains[c] = ch;
        m.target_src[c] = cd.target_chain_index;  // 资产模式模型链序即发现序
        m.nodes[c].assign(cd.nodes, cd.nodes + (N - 1));
        for (MiyuraNodeDesc& nd : m.nodes[c]) {
            nd.struct_size = sizeof(MiyuraNodeDesc);
            for (uint32_t k = 0; k < nd.companion_count; ++k) m.comp[c].push_back(nd.companions[k]);
            nd.companions = nullptr;
        }
        const uint32_t np = cd.primary_collider_count;
        m.prim[c].assign(cd.primary_colliders, cd.primary_colliders + np);
        m.min_node[c].assign(doc.model.min_node.begin() + static_cast<std::ptrdiff_t>(coll_at),
                             doc.model.min_node.begin() + static_cast<std::ptrdiff_t>(coll_at + np));
        rf[c].assign(doc.model.ref_flags.begin() + static_cast<std::ptrdiff_t>(coll_at),
                     doc.model.ref_flags.begin() + static_cast<std::ptrdiff_t>(coll_at + np));
        for (uint8_t v : rf[c]) any_rf = any_rf || v != 0;
        if (doc.model.node_mask.size() >= coll_at + np) {
            nm[c].assign(doc.model.node_mask.begin() + static_cast<std::ptrdiff_t>(coll_at),
                         doc.model.node_mask.begin() + static_cast<std::ptrdiff_t>(coll_at + np));
            for (uint64_t v : nm[c]) any_nm = any_nm || v != 0;
        }
        coll_at += np;
        // 二级层的逐引用数组本库不生成：非 0 时拒收（保证再导出逐位不变）
        for (uint32_t k = 0; k < cd.secondary_env_collider_count; ++k) {
            const size_t q = coll_at + k;
            if ((q < doc.model.min_node.size() && doc.model.min_node[q] != 0) ||
                (q < doc.model.ref_flags.size() && doc.model.ref_flags[q] != 0) ||
                (q < doc.model.node_mask.size() && doc.model.node_mask[q] != 0))
                return fail(err, CODE_UNSUPPORTED, OBJ_CHAIN, cp + "/secondary_env_colliders", ic);
        }
        m.sec[c].assign(cd.secondary_env_colliders, cd.secondary_env_colliders + cd.secondary_env_collider_count);
        coll_at += cd.secondary_env_collider_count;
        node_at += N - 1;
        m.chain_flags[c] = cx ? cx[c].flags : 0u;
        rk[c] = cx ? cx[c].retention_k : 0u;
        any_rk = any_rk || rk[c] != 0;

        // 映射表
        if (cd.has_external_parent) m.external_parent.push_back(ext_bone);
        m.model_bones[c] = t.bones;
        m.has_radial[c] = cb.has_radial ? 1u : 0u;
        m.radial[c] = cb.radial;
        m.tail_node[c] = cb.tail ? 1u : 0u;
        m.asset_has_wind[c] = cb.has_wind ? 1u : 0u;
        m.asset_wind[c] = cb.wind;
        m.asset_group[c] = cb.group;
        m.asset_preset[c] = cb.preset;
        m.asset_source[c] = cb.source;
        m.asset_collision_enabled[c] = cb.collision_enabled ? 1u : 0u;
        Layout ly{};
        ly.src_chain = c;
        ly.node_count = N;
        ly.first_flat_node = flat;
        ly.first_rest_pose = rest_base;
        ly.external_index = cd.has_external_parent ? static_cast<int32_t>(ext_count++) : -1;
        ly.terminal_index = has_term ? static_cast<int32_t>(term_count++) : -1;
        ly.first_out_slot = out_slots;
        ly.out_slot_count = static_cast<uint32_t>(t.bones.size());
        m.layout.push_back(ly);
        for (uint32_t i = 1; i < N; ++i)
            for (int k = 0; k < 3; ++k) m.rest_poses.push_back(rest.q_local[i][k]);
        flat += N;
        rest_base += N - 1;
        out_slots += ly.out_slot_count;
        m.src_of_model.push_back(c);
        m.model_of_src.push_back(static_cast<int32_t>(c));
    }
    (void)node_at;
    if (any_rf) m.ref_flags = std::move(rf);
    if (any_nm) m.node_mask = std::move(nm);
    if (any_rk) m.retention_k = std::move(rk);
    m.total_nodes = flat;
    m.total_terminals = term_count;
    m.reg = &default_registry();
    for (const AssetExtension& x : doc.extensions) m.ext_blocks.push_back({x.extension_id, x.version, x.params});
    for (const BuiltModel::ExtBlockOut& b : m.ext_blocks) {
        MiyuraExtensionSelection es{};
        es.struct_size = sizeof(MiyuraExtensionSelection);
        es.extension_id = b.id;
        es.version = b.version;
        es.params_bytes = static_cast<uint32_t>(b.bytes.size());
        es.params = b.bytes.empty() ? nullptr : b.bytes.data();
        m.ext_sel.push_back(es);
    }
    build_out_slots(sk, frames, m);
    for (uint32_t c = 0; c < M; ++c) {
        m.chains[c].nodes = m.nodes[c].empty() ? nullptr : m.nodes[c].data();
        m.chains[c].primary_colliders = m.prim[c].empty() ? nullptr : m.prim[c].data();
        m.chains[c].secondary_env_colliders = m.sec[c].empty() ? nullptr : m.sec[c].data();
    }
    link_companions(m);
    m.chains_ex.reserve(M);
    sync_core_desc(m);

    // 3. 核心校验 + 碰撞骨并集核对（临时实例；bone_table 必须恰为模型与扩展引用的骨）
    {
        MiyuraTimeAdapterConfig ta{};
        ta.struct_size = sizeof ta;
        ta.policy = MIYURA_TIME_POLICY_MANUAL_ONLY;
        MiyuraInstanceConfig cfg;
        fill_core_config(m, MIYURA_RUN_MODE_REFERENCE, ta, cfg);
        MiyuraErrorDetail det{};
        det.struct_size = sizeof det;
        MiyuraStatus s = miyura_validate_config(&cfg, &det);
        if (s != MIYURA_OK) {
            fail(err, CODE_CORE_REJECTED, det.chain_index >= 0 ? OBJ_CHAIN : OBJ_MODEL, "/model", det.chain_index,
                 det.node_index);
            err.core_status = s;
            err.field_code = det.field_code;
            err.element_index = det.element_index;
            return false;
        }
        MiyuraInstance* inst = nullptr;
        s = miyura_create(&cfg, &inst);
        if (s != MIYURA_OK || !inst) {
            fail(err, CODE_CORE_REJECTED, OBJ_MODEL, "/model");
            err.core_status = s;
            return false;
        }
        MiyuraInstanceLayout il{};
        il.struct_size = sizeof il;
        s = miyura_query_instance_layout(inst, &il);
        miyura_destroy(inst);
        if (s != MIYURA_OK) {
            fail(err, CODE_CORE_RUNTIME_ERROR, OBJ_MODEL);
            err.core_status = s;
            return false;
        }
        if (il.collision_bone_count != K) return fail(err, CODE_UNSUPPORTED, OBJ_BONE, "/bone_table");
    }

    // 4. 编辑状态（规则 / 预设原文、覆盖、实例级扩展设置）
    Restored rs;
    if (!restore_editing(ctx, ed, sk, names, doc.float_encoding == FloatEncoding::HexF32, rs, err)) return false;

    // 5. 资产信息
    m.asset_abi_major = doc.abi_major;
    m.asset_abi_minor = doc.abi_minor;
    m.asset_rest_warn = warn_count;
    m.asset_rest_max_dev = static_cast<float>(max_dev);
    m.asset_info_flags = 1u | (ed.sources ? 2u : 0u) | 4u;
    if (doc.has_user_data || doc.has_import_provenance || doc.editor.keys.size() > 1) m.asset_info_flags |= 8u;

    // 6. 提交（以下不再失败）
    if (rs.has_rules) {
        ctx.rules = std::move(rs.rules);
        ctx.rules_text = std::move(rs.rules_text);
    }
    if (rs.has_presets) ctx.presets = std::move(rs.presets);
    ms.invalidate_from_chains();
    ms.has_cand = false;
    ms.sugg.clear();
    ms.chains_valid = ms.grouped = false;
    ms.chains.clear();
    ms.had_built = ms.had_pre = false;
    ms.ov = std::move(rs.ov);
    ms.ext_inst = std::move(rs.ext);
    ms.built = std::move(bm);
    ms.built_valid = true;
    return true;
}

}  // namespace miyura_rig
