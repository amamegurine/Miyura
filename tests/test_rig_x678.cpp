// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// r5a：扩展 X6（广义重力与静止保型）、X7（平滑椭圆锥角度约束）、X8（轴向弹性伸缩）在 miyura_rig 中的接入。
// 预设解析与报错路径、非中性启用 / 全中性不启用、与手工组装参数块的核心实例逐位一致、
// 在线 / 整段离线 / 分段离线逐位一致、真实热更新（与重建 + 载入快照逐位一致、零堆分配）、拓扑改动被拒、
// validate_config 定位映射；全部与 X1 同时启用。
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "documents.h"
#include "json.h"
#include "preset.h"
#include "r4_alloc.h"
#include "rig_ext_common.h"

using namespace miyura_rig;
using rs::new_err;

namespace {

// ------------------------------------------------------------------ 规格表：一份描述同时生成预设 JSON 与手工参数块
struct Fld {
    std::string key;
    int kind = 0;  // 0 常数，1 两键曲线 [[0,a],[1,b]]，2 三分量向量（a,b,c）
    float a = 0, b = 0, c = 0;
};
using Spec = std::vector<Fld>;

Fld K(const char* k, float v) { return Fld{k, 0, v, 0, 0}; }
Fld KK(const char* k, float a, float b) { return Fld{k, 1, a, b, 0}; }
Fld V3(const char* k, float a, float b, float c) { return Fld{k, 2, a, b, c}; }

// ext：1/6/7/8；variant：0 = P0，1 = P1（同样的启用集合、不同数值）
Spec spec_of(int ext, const std::string& preset, int variant) {
    const bool sk = preset == "skirt", pt = preset == "ponytail";
    Spec s;
    if (ext == 1) {
        if (variant == 0) {
            if (sk) s = {KK("stiffness_scale", 1.0f, 3.0f), K("damping_scale", 0.8f), KK("gravity_scale", 1.0f, 0.2f)};
            if (pt) s = {K("gravity_scale", 0.3f)};
        } else {
            if (sk) s = {KK("stiffness_scale", 2.0f, 0.5f), KK("damping_scale", 1.5f, 0.4f), K("gravity_scale", 0.6f)};
            if (pt) s = {K("stiffness_scale", 0.2f), K("damping_scale", 2.0f)};
        }
    } else if (ext == 6) {
        if (variant == 0) {
            if (sk)
                s = {V3("direction", 0.6f, -0.8f, 0.0f), K("magnitude_scale", 1.5f), K("radius", 0.05f), KK("min_factor", 0.2f, 0.8f),
                     K("rest_center_x", 0.1f), KK("rest_center_y", 0.0f, -0.3f), K("rest_center_z", 0.0f)};
            if (pt)
                s = {K("magnitude_scale", 2.0f), K("radius", 0.04f), K("min_factor", 0.3f), K("rest_center_x", 0.05f),
                     K("rest_center_y", -0.1f), K("rest_center_z", 0.02f)};
        } else {
            if (sk)
                s = {V3("direction", 0.0f, 0.0f, -1.0f), K("magnitude_scale", 0.7f), KK("radius", 0.02f, 0.08f), K("min_factor", 0.1f),
                     K("rest_center_x", 0.05f), KK("rest_center_y", 0.0f, -0.3f), K("rest_center_z", 0.01f)};
            if (pt)  // 本来没有 X6 的链在热更新里获得非中性值（计数拓扑不变）
                s = {V3("direction", 0.8f, -0.6f, 0.0f), K("radius", 0.1f), K("min_factor", 0.5f), K("rest_center_x", 0.0f),
                     K("rest_center_y", -0.05f), K("rest_center_z", 0.0f)};
        }
    } else if (ext == 7) {
        if (variant == 0) {
            if (sk)
                s = {K("center_0", 0.05f), K("center_1", -0.02f), KK("semi_axis_0", 0.1f, 0.05f), K("semi_axis_1", 0.08f),
                     K("soft_margin", 0.2f)};
            if (pt) s = {K("semi_axis_0", 0.06f), K("semi_axis_1", 0.06f)};
        } else {
            if (sk) s = {K("center_0", 0.0f), K("semi_axis_0", 0.03f), K("semi_axis_1", 0.04f), K("soft_margin", 0.5f)};
            if (pt) s = {KK("center_0", 0.0f, 0.1f), K("semi_axis_0", 0.02f), K("semi_axis_1", 0.1f), K("soft_margin", 0.1f)};
        }
    } else if (ext == 8) {
        if (variant == 0) {
            if (sk) s = {KK("max_stretch_ratio", 1.2f, 1.6f), K("min_compress_ratio", 0.8f), K("rebound_stiffness", 0.1f)};
            if (pt) s = {K("max_stretch_ratio", 1.3f), K("rebound_stiffness", 0.4f)};
        } else {
            if (sk) s = {K("max_stretch_ratio", 1.05f), K("min_compress_ratio", 0.9f), K("rebound_stiffness", 0.5f)};
            if (pt) s = {K("min_compress_ratio", 0.7f), K("rebound_stiffness", 0.2f)};
        }
    }
    return s;
}

std::string num(float v) {
    char b[48];
    std::snprintf(b, sizeof b, "%.9g", static_cast<double>(v));
    return b;
}

std::string fld_json(const Fld& f) {
    if (f.kind == 0) return num(f.a);
    if (f.kind == 1) return "{\"keys\":[[0," + num(f.a) + "],[1," + num(f.b) + "]]}";
    return "[" + num(f.a) + "," + num(f.b) + "," + num(f.c) + "]";
}

// mask 位 e 对应扩展 e（1、6、7、8）
std::string ext_json(unsigned mask, int variant, const std::string& preset) {
    std::string body;
    for (int e : {1, 6, 7, 8}) {
        if (!(mask & (1u << e))) continue;
        Spec s = spec_of(e, preset, variant);
        if (s.empty()) continue;
        if (!body.empty()) body += ",";
        body += "\"x" + std::to_string(e) + "\":{";
        for (size_t i = 0; i < s.size(); ++i) body += (i ? ",\"" : "\"") + s[i].key + "\":" + fld_json(s[i]);
        body += "}";
    }
    return body.empty() ? std::string() : "{" + body + "}";
}

constexpr unsigned kAll = (1u << 1) | (1u << 6) | (1u << 7) | (1u << 8);

std::unique_ptr<rx::Scene> make_scene(unsigned mask, int variant, double skirt_gravity = 0.004, bool colliders = true) {
    return std::make_unique<rx::Scene>(
        rx::presets_with_ext([=](const std::string& n) { return ext_json(mask, variant, n); }, skirt_gravity), colliders,
        MIYURA_RIG_BUILD_C3_REPORT_ONLY);  // 这些用例用远超稳定域的倍乘检验块的原值，不经 C3 钳位
}

// ------------------------------------------------------------------ 手工组装（不经注册表）
void put_u(std::vector<uint8_t>& b, size_t off, uint32_t v) { std::memcpy(&b[off], &v, 4); }
void put_f(std::vector<uint8_t>& b, size_t off, float v) { std::memcpy(&b[off], &v, 4); }

const Fld* find(const Spec& s, const char* k) {
    for (const Fld& f : s)
        if (f.key == k) return &f;
    return nullptr;
}

float eval(const Fld* f, uint32_t i, uint32_t N, float dflt) {
    if (!f) return dflt;
    if (f->kind == 0) return f->a;
    Curve c;
    c.is_constant = false;
    c.keys = {{0.0f, f->a}, {1.0f, f->b}};
    return eval_curve(c, static_cast<float>(i) / static_cast<float>(N - 1u));
}

std::string name_of(const BuiltModel& bm, const ModelState& st, const PresetSet& ps, uint32_t mi) {
    return ps.presets[static_cast<size_t>(st.chains[bm.src_of_model[mi]].preset_index)].name;
}

std::vector<uint8_t> manual_block(int ext, int variant, const BuiltModel& bm, const ModelState& st, const PresetSet& ps) {
    uint32_t T = 0;
    const uint32_t M = static_cast<uint32_t>(bm.layout.size());
    for (const auto& ly : bm.layout) T += ly.node_count - 1;
    std::vector<uint8_t> b;
    if (ext == 1) {
        b.assign(16 + 12 * static_cast<size_t>(T), 0);
        const uint32_t hdr[4] = {static_cast<uint32_t>(b.size()), T, T, T};
        std::memcpy(b.data(), hdr, 16);
        const char* keys[3] = {"stiffness_scale", "damping_scale", "gravity_scale"};
        for (uint32_t f = 0; f < 3; ++f) {
            uint32_t j = 0;
            for (uint32_t mi = 0; mi < M; ++mi) {
                const Spec s = spec_of(1, name_of(bm, st, ps, mi), variant);
                const uint32_t N = bm.layout[mi].node_count;
                for (uint32_t i = 1; i < N; ++i, ++j) put_f(b, 16 + 4 * (static_cast<size_t>(f) * T + j), eval(find(s, keys[f]), i, N, 1.0f));
            }
        }
    } else if (ext == 6) {
        const size_t ab = 16 + 16 * static_cast<size_t>(M);
        b.assign(ab + 20 * static_cast<size_t>(T), 0);
        const uint32_t hdr[4] = {static_cast<uint32_t>(b.size()), M, T, 0};
        std::memcpy(b.data(), hdr, 16);
        uint32_t j = 0;
        for (uint32_t mi = 0; mi < M; ++mi) {
            const Spec s = spec_of(6, name_of(bm, st, ps, mi), variant);
            const Fld* d = find(s, "direction");
            put_f(b, 16 + 16 * static_cast<size_t>(mi), d ? d->a : 0.0f);
            put_f(b, 16 + 16 * static_cast<size_t>(mi) + 4, d ? d->b : -1.0f);
            put_f(b, 16 + 16 * static_cast<size_t>(mi) + 8, d ? d->c : 0.0f);
            const Fld* m = find(s, "magnitude_scale");
            put_f(b, 16 + 16 * static_cast<size_t>(mi) + 12, m ? m->a : 1.0f);
            const uint32_t N = bm.layout[mi].node_count;
            for (uint32_t i = 1; i < N; ++i, ++j) {
                const size_t o = ab + 20 * static_cast<size_t>(j);
                put_f(b, o, eval(find(s, "rest_center_x"), i, N, 0.0f));
                put_f(b, o + 4, eval(find(s, "rest_center_y"), i, N, 0.0f));
                put_f(b, o + 8, eval(find(s, "rest_center_z"), i, N, 0.0f));
                put_f(b, o + 12, eval(find(s, "radius"), i, N, -1.0f));
                put_f(b, o + 16, eval(find(s, "min_factor"), i, N, 1.0f));
            }
        }
    } else if (ext == 7) {
        b.assign(12 + 20 * static_cast<size_t>(T), 0);
        put_u(b, 0, static_cast<uint32_t>(b.size()));
        put_u(b, 4, T);
        uint32_t j = 0;
        const char* keys[5] = {"center_0", "center_1", "semi_axis_0", "semi_axis_1", "soft_margin"};
        const float dv[5] = {0.0f, 0.0f, -1.0f, -1.0f, 0.0f};
        for (uint32_t mi = 0; mi < M; ++mi) {
            const Spec s = spec_of(7, name_of(bm, st, ps, mi), variant);
            const uint32_t N = bm.layout[mi].node_count;
            for (uint32_t i = 1; i < N; ++i, ++j)
                for (uint32_t f = 0; f < 5; ++f) {
                    float v = eval(find(s, keys[f]), i, N, dv[f]);
                    if (f < 2) {  // center = 静止角 + 偏移，截到 [-pi, pi]
                        const float th = (f == 0 ? bm.rest_theta0 : bm.rest_theta1)[mi][i];
                        v = static_cast<float>(std::min(3.14159274, std::max(-3.14159274, static_cast<double>(th) + static_cast<double>(v))));
                    }
                    put_f(b, 12 + 20 * static_cast<size_t>(j) + 4 * f, v);
                }
        }
    } else {
        b.assign(12 + 12 * static_cast<size_t>(T), 0);
        put_u(b, 0, static_cast<uint32_t>(b.size()));
        put_u(b, 4, T);
        uint32_t j = 0;
        const char* keys[3] = {"max_stretch_ratio", "min_compress_ratio", "rebound_stiffness"};
        const float dv[3] = {1.0f, 1.0f, 0.0f};
        for (uint32_t mi = 0; mi < M; ++mi) {
            const Spec s = spec_of(8, name_of(bm, st, ps, mi), variant);
            const uint32_t N = bm.layout[mi].node_count;
            for (uint32_t i = 1; i < N; ++i, ++j)
                for (uint32_t f = 0; f < 3; ++f) put_f(b, 12 + 12 * static_cast<size_t>(j) + 4 * f, eval(find(s, keys[f]), i, N, dv[f]));
        }
    }
    return b;
}

struct IdBlock {
    uint32_t id;
    std::vector<uint8_t> bytes;
};

std::vector<IdBlock> manual_blocks(unsigned mask, int variant, const BuiltModel& bm, const ModelState& st, const PresetSet& ps) {
    std::vector<IdBlock> v;
    for (int e : {1, 6, 7, 8})
        if (mask & (1u << e)) v.push_back({static_cast<uint32_t>(e), manual_block(e, variant, bm, st, ps)});
    return v;
}

MiyuraInstance* make_core(const BuiltModel& bm, const std::vector<IdBlock>& blocks) {
    MiyuraTimeAdapterConfig ta{};
    ta.struct_size = sizeof ta;
    ta.policy = MIYURA_TIME_POLICY_MANUAL_ONLY;
    MiyuraModelDesc md = bm.desc_ex;
    std::vector<MiyuraExtensionSelection> es(blocks.size());
    for (size_t i = 0; i < blocks.size(); ++i) {
        es[i] = MiyuraExtensionSelection{};
        es[i].struct_size = sizeof(MiyuraExtensionSelection);
        es[i].extension_id = blocks[i].id;
        es[i].version = 1;
        es[i].params_bytes = static_cast<uint32_t>(blocks[i].bytes.size());
        es[i].params = blocks[i].bytes.data();
    }
    MiyuraInstanceConfig cfg{};
    cfg.struct_size = sizeof cfg;
    cfg.profile_version = MIYURA_PROFILE_VERSION_1;
    cfg.run_mode = MIYURA_RUN_MODE_REFERENCE;
    cfg.model = &md;
    cfg.extension_count = static_cast<uint32_t>(es.size());
    cfg.extensions = es.empty() ? nullptr : es.data();
    cfg.time_adapter = ta;
    MiyuraInstance* inst = nullptr;
    CHECK(miyura_create(&cfg, &inst) == MIYURA_OK && inst);
    return inst;
}

bool same_positions(const rx::CoreDriver& a, const rx::CoreDriver& b) {
    return a.pos.size() == b.pos.size() && std::memcmp(a.pos.data(), b.pos.data(), a.pos.size() * sizeof(MiyuraVec3)) == 0;
}

MiyuraRigSession* make_session(const rs::Ctx& ctx, uint32_t policy) {
    MiyuraRigSessionConfig cfg = rx::make_cfg(policy);
    MiyuraRigSession* s = nullptr;
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_session_create(ctx.c, &cfg, &s, &e) == MIYURA_RIG_OK && s);
    return s;
}

// ---- 预设解析用的最小合法片段
const char* kChain =
    "\"chain\":{\"gravity\":1.0,\"stiffness\":0.5,\"air_resistance\":0.1,\"wetness\":0.0,"
    "\"wind_coeff\":0.5,\"chain_friction\":0.2,\"move_cancel\":0.0,\"collision_mode\":1}";
const char* kNodes =
    "\"nodes\":{\"collision_radius\":0.03,\"weight\":1.0,\"inertia_cancel\":0.1,"
    "\"hinge_min\":[-0.5,-0.5],\"hinge_max\":[0.5,0.5],\"directional_force_mag\":0.0,\"directional_force_scale\":1.0}";

std::string pdoc(const std::string& preset_extra) {
    return std::string("{\"schema_version\":1,\"presets\":[{\"name\":\"p\",") + kChain + "," + kNodes + "," + preset_extra + "}]}";
}
bool load(const std::string& text, PresetSet& ps, Error& e) {
    json::Value doc;
    if (!json::parse(text.data(), text.size(), doc, e)) return false;
    return load_preset_set(doc, ps, e);
}
Error bad(const std::string& text) {
    PresetSet ps;
    Error e;
    CHECK(!load(text, ps, e));
    return e;
}

}  // namespace

// ------------------------------------------------------------------ 预设解析与报错路径
TEST(x678_preset_parse_and_error_paths) {
    PresetSet ps;
    Error e;
    CHECK(load(pdoc("\"extensions\":{\"x6\":{\"direction\":[0.6,-0.8,0],\"magnitude_scale\":2,\"radius\":{\"keys\":[[0,0.1],[1,0.2]]},"
                    "\"min_factor\":0.5,\"rest_center_x\":0.1},\"x7\":{\"semi_axis_0\":0.5,\"semi_axis_1\":-1,\"soft_margin\":0.5},"
                    "\"x8\":{\"max_stretch_ratio\":2,\"min_compress_ratio\":0.5,\"rebound_stiffness\":0.25}}"),
               ps, e));
    const PresetExt& x6 = ps.presets[0].ext[5];
    CHECK(x6.present && x6.fields.size() == 7 && x6.fields[0].present && x6.fields[0].v[0] == 0.6f && x6.fields[0].v[1] == -0.8f);
    CHECK(x6.fields[1].present && x6.fields[1].v[0] == 2.0f && !x6.fields[3].present && x6.fields[2].present);
    CHECK(ps.presets[0].ext[6].present && ps.presets[0].ext[6].fields[3].curve.value == -1.0f);  // 禁用哨兵可显式写出
    CHECK(ps.presets[0].ext[7].present && ps.presets[0].ext[7].fields.size() == 3);
    CHECK(load(pdoc("\"extensions\":{\"x6\":{},\"x7\":{},\"x8\":{}}"), ps, e));

    e = bad(pdoc("\"extensions\":{\"x6\":{\"direction\":[0,1]}}"));
    CHECK(e.code == CODE_TYPE_MISMATCH && e.path == "/presets/0/extensions/x6/direction");
    e = bad(pdoc("\"extensions\":{\"x6\":{\"direction\":[0,2,0]}}"));
    CHECK(e.code == CODE_OUT_OF_RANGE && e.path == "/presets/0/extensions/x6/direction/1");
    e = bad(pdoc("\"extensions\":{\"x6\":{\"magnitude_scale\":1000.5}}"));
    CHECK(e.code == CODE_OUT_OF_RANGE && e.path == "/presets/0/extensions/x6/magnitude_scale");
    e = bad(pdoc("\"extensions\":{\"x6\":{\"magnitude_scale\":-0.0}}"));
    CHECK(e.code == CODE_OUT_OF_RANGE && e.path == "/presets/0/extensions/x6/magnitude_scale");
    e = bad(pdoc("\"extensions\":{\"x6\":{\"radius\":-0.0}}"));
    CHECK(e.code == CODE_OUT_OF_RANGE && e.path == "/presets/0/extensions/x6/radius");
    e = bad(pdoc("\"extensions\":{\"x6\":{\"min_factor\":{\"keys\":[[0,0.5],[1,1.5]]}}}"));
    CHECK(e.code == CODE_OUT_OF_RANGE && e.path == "/presets/0/extensions/x6/min_factor/keys/1/1");
    e = bad(pdoc("\"extensions\":{\"x6\":{\"rest_center\":1}}"));
    CHECK(e.code == CODE_UNKNOWN_FIELD && e.path == "/presets/0/extensions/x6/rest_center");
    e = bad(pdoc("\"extensions\":{\"x7\":{\"center_0\":3.2}}"));
    CHECK(e.code == CODE_OUT_OF_RANGE && e.path == "/presets/0/extensions/x7/center_0");
    e = bad(pdoc("\"extensions\":{\"x7\":{\"semi_axis_1\":3.2}}"));
    CHECK(e.code == CODE_OUT_OF_RANGE && e.path == "/presets/0/extensions/x7/semi_axis_1");
    e = bad(pdoc("\"extensions\":{\"x7\":{\"soft_margin\":0.995}}"));
    CHECK(e.code == CODE_OUT_OF_RANGE && e.path == "/presets/0/extensions/x7/soft_margin");
    e = bad(pdoc("\"extensions\":{\"x7\":{\"soft_margin\":\"a\"}}"));
    CHECK(e.code == CODE_TYPE_MISMATCH && e.path == "/presets/0/extensions/x7/soft_margin");
    e = bad(pdoc("\"extensions\":{\"x8\":{\"max_stretch_ratio\":0.5}}"));
    CHECK(e.code == CODE_OUT_OF_RANGE && e.path == "/presets/0/extensions/x8/max_stretch_ratio");
    e = bad(pdoc("\"extensions\":{\"x8\":{\"min_compress_ratio\":1.5}}"));
    CHECK(e.code == CODE_OUT_OF_RANGE && e.path == "/presets/0/extensions/x8/min_compress_ratio");
    e = bad(pdoc("\"extensions\":{\"x8\":{\"rebound_stiffness\":{\"keys\":[[0,0],[1,-0.0]]}}}"));
    CHECK(e.code == CODE_OUT_OF_RANGE && e.path == "/presets/0/extensions/x8/rebound_stiffness/keys/1/1");
    e = bad(pdoc("\"extensions\":{\"x8\":{\"foo\":1}}"));
    CHECK(e.code == CODE_UNKNOWN_FIELD && e.path == "/presets/0/extensions/x8/foo");
    // X6-X8 没有实例级字段；经 C ABI 设置返回找不到
    rs::Ctx x;
    MiyuraRigError ce = new_err();
    const float one = 1.0f;
    CHECK(miyura_rig_set_extension_param(x.c, 6, "magnitude_scale", 15, &one, 1, &ce) == MIYURA_RIG_ERR_NOT_FOUND);
    CHECK(miyura_rig_set_extension_enabled(x.c, 8, 1, &ce) == MIYURA_RIG_OK);
    for (uint32_t id : {6u, 7u, 8u}) {
        MiyuraRigExtensionInfo in{};
        in.struct_size = sizeof in;
        CHECK(miyura_rig_get_extension_info(id - 1, &in) == MIYURA_RIG_OK && in.implemented == 1u && in.extension_id == id);
        CHECK(in.field_count == (id == 6 ? 7u : id == 7 ? 7u : 3u));  // X7 增负侧半轴两字段
    }
}

// ------------------------------------------------------------------ 启用规则、块组装、与手工组装的核心实例逐位一致
TEST(x678_enable_rule_and_block_assembly) {
    // 给了字段但全部中性：不启用
    rx::Scene sn(rx::presets_with_ext([](const std::string& n) {
        if (n == "skirt")
            return std::string("{\"x6\":{\"direction\":[0,-1,0],\"magnitude_scale\":1,\"min_factor\":0.1,\"rest_center_x\":3},"
                               "\"x7\":{\"semi_axis_0\":-1,\"semi_axis_1\":-1,\"center_0\":0.3,\"soft_margin\":0.5},"
                               "\"x8\":{\"max_stretch_ratio\":1,\"min_compress_ratio\":1,\"rebound_stiffness\":0}}");
        return std::string();
    }));
    CHECK(sn.model().ext_blocks.empty() && sn.model().ext_sel.empty());
    // 各自非中性：只启用对应扩展
    for (int e : {6, 7, 8}) {
        auto sc = make_scene(1u << e, 0);
        const BuiltModel& bm = sc->model();
        CHECK(bm.ext_blocks.size() == 1 && bm.ext_blocks[0].id == static_cast<uint32_t>(e));
        CHECK(bm.ext_blocks[0].bytes == manual_block(e, 0, bm, sc->ctx.c->model, sc->ctx.c->presets));
    }
    auto all = make_scene(kAll, 0);
    const BuiltModel& bm = all->model();
    CHECK(bm.ext_blocks.size() == 4);
    const uint32_t ids[4] = {1, 6, 7, 8};
    for (size_t i = 0; i < 4; ++i) {
        CHECK(bm.ext_blocks[i].id == ids[i]);
        CHECK(bm.ext_blocks[i].bytes == manual_block(static_cast<int>(ids[i]), 0, bm, all->ctx.c->model, all->ctx.c->presets));
    }
    // 弧长采样标志也走同一采样器（块仍可构建、拓扑不变）
    const size_t x6_size = bm.ext_blocks[1].bytes.size();
    CHECK(all->build(MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST | MIYURA_RIG_BUILD_SAMPLE_BY_ARC_LENGTH) == MIYURA_RIG_OK);
    CHECK(all->model().ext_blocks.size() == 4 && all->model().ext_blocks[1].bytes.size() == x6_size);
}

TEST(x6_default_rest_center_follows_rest_geometry) {
    // 只给 radius / min_factor：rest_center 取静止姿态下节点在链根局部空间的位置（刚体变换保距）
    rx::Scene sc(rx::presets_with_ext([](const std::string& n) {
        return n == "ponytail" ? std::string("{\"x6\":{\"radius\":0.05,\"min_factor\":0}}") : std::string();
    }));
    const BuiltModel& bm = sc.model();
    CHECK(bm.ext_blocks.size() == 1 && bm.ext_blocks[0].id == 6);
    const std::vector<uint8_t>& b = bm.ext_blocks[0].bytes;
    const uint32_t M = static_cast<uint32_t>(bm.layout.size());
    uint32_t j = 0, found = 0;
    for (uint32_t mi = 0; mi < M; ++mi) {
        const uint32_t N = bm.layout[mi].node_count;
        const std::string nm = name_of(bm, sc.ctx.c->model, sc.ctx.c->presets, mi);
        if (nm == "ponytail") {
            ++found;
            float prev[3] = {0, 0, 0};
            float seg1 = 0;
            for (uint32_t i = 1; i < N; ++i) {
                float e[3];
                std::memcpy(e, &b[16 + 16 * static_cast<size_t>(M) + 20 * static_cast<size_t>(j + i - 1)], 12);
                float rad;
                std::memcpy(&rad, &b[16 + 16 * static_cast<size_t>(M) + 20 * static_cast<size_t>(j + i - 1) + 12], 4);
                CHECK(rad == 0.05f);
                const float d = std::sqrt((e[0] - prev[0]) * (e[0] - prev[0]) + (e[1] - prev[1]) * (e[1] - prev[1]) +
                                          (e[2] - prev[2]) * (e[2] - prev[2]));
                CHECK(d > 0.01f);
                if (i == 1) seg1 = d;
                else CHECK(std::fabs(d - seg1) < 2e-3f);
                std::memcpy(prev, e, 12);
            }
        } else {  // 其它链：radius = -1，min_factor 缺省 1
            float rad;
            std::memcpy(&rad, &b[16 + 16 * static_cast<size_t>(M) + 20 * static_cast<size_t>(j) + 12], 4);
            CHECK(rad == -1.0f);
        }
        j += N - 1;
    }
    CHECK(found == 1);
}

TEST(x678_session_matches_hand_assembled_core_and_plain) {
    rx::Scene plain_sc(rx::presets_with_ext([](const std::string&) { return std::string(); }));
    MiyuraInstance* plain = make_core(plain_sc.model(), {});
    rx::CoreDriver dp(plain, plain_sc.model(), plain_sc.skel());
    std::vector<std::vector<MiyuraVec3>> plain_pos;
    for (int k = 0; k < 40; ++k) {
        CHECK(dp.step(plain) == MIYURA_OK);
        plain_pos.push_back(dp.pos);
    }
    for (unsigned mask : {1u << 6, 1u << 7, 1u << 8, kAll}) {
        auto sc = make_scene(mask, 0);
        const BuiltModel& bm = sc->model();
        const std::vector<IdBlock> blocks = manual_blocks(mask, 0, bm, sc->ctx.c->model, sc->ctx.c->presets);
        CHECK(blocks.size() == bm.ext_blocks.size());
        MiyuraRigSession* s = make_session(sc->ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
        size_t need = 0;
        uint32_t got[8] = {};
        CHECK(miyura_rig_session_get_extensions(s, got, 8, &need) == MIYURA_RIG_OK && need == blocks.size());
        MiyuraInstance* h = make_core(bm, blocks);
        rx::CoreDriver da(s->inst, bm, sc->skel()), db(h, bm, sc->skel());
        bool differs = false;
        for (int k = 0; k < 40; ++k) {
            CHECK(da.step(s->inst) == MIYURA_OK && db.step(h) == MIYURA_OK);
            CHECK(same_positions(da, db));
            if (std::memcmp(da.pos.data(), plain_pos[static_cast<size_t>(k)].data(), da.pos.size() * sizeof(MiyuraVec3)) != 0) differs = true;
        }
        CHECK(differs);  // 该组参数确实改变了结果
        CHECK(rx::save_state(s->inst) == rx::save_state(h));
        miyura_destroy(h);
        miyura_rig_session_destroy(s);
    }
    miyura_destroy(plain);
}

// ------------------------------------------------------------------ 全中性与旧行为逐字节一致
TEST(x678_neutral_matches_legacy_instance) {
    rx::Scene sc(rx::presets_with_ext([](const std::string& n) {
        if (n == "skirt")
            return std::string("{\"x6\":{\"direction\":[0,-1,0],\"magnitude_scale\":1},\"x7\":{\"semi_axis_0\":-1,\"semi_axis_1\":-1},"
                               "\"x8\":{\"max_stretch_ratio\":1,\"min_compress_ratio\":1,\"rebound_stiffness\":0}}");
        return std::string();
    }));
    const BuiltModel& bm = sc.model();
    CHECK(bm.ext_blocks.empty());
    MiyuraRigSession* s = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    size_t need = 9;
    CHECK(miyura_rig_session_get_extensions(s, nullptr, 0, &need) == MIYURA_RIG_OK && need == 0);
    MiyuraInstance* legacy = make_core(bm, {});
    rx::CoreDriver da(s->inst, bm, sc.skel()), dl(legacy, bm, sc.skel());
    for (int k = 0; k < 40; ++k) {
        CHECK(da.step(s->inst) == MIYURA_OK && dl.step(legacy) == MIYURA_OK);
        CHECK(same_positions(da, dl));
    }
    CHECK(rx::save_state(s->inst) == rx::save_state(legacy));
    miyura_destroy(legacy);
    miyura_rig_session_destroy(s);
    // 显式启用后块里全为中性值：输出与不启用逐位相同
    for (uint32_t id : {6u, 7u, 8u}) {
        rx::Scene en(rx::presets_with_ext([](const std::string&) { return std::string(); }));
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_set_extension_enabled(en.ctx.c, id, 1, &e) == MIYURA_RIG_OK);
        CHECK(en.build() == MIYURA_RIG_OK);
        CHECK(en.model().ext_blocks.size() == 1 && en.model().ext_blocks[0].id == id);
        MiyuraRigSession* se = make_session(en.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
        MiyuraInstance* lg = make_core(en.model(), {});
        rx::CoreDriver d1(se->inst, en.model(), en.skel()), d2(lg, en.model(), en.skel());
        for (int k = 0; k < 40; ++k) {
            CHECK(d1.step(se->inst) == MIYURA_OK && d2.step(lg) == MIYURA_OK);
            CHECK(same_positions(d1, d2));
        }
        miyura_destroy(lg);
        miyura_rig_session_destroy(se);
    }
}

// ------------------------------------------------------------------ 在线 / 整段离线 / 分段离线逐位一致，四个扩展同时启用
TEST(x678_online_offline_chunked_bitwise_identical) {
    auto sc = make_scene(kAll, 0);
    const uint32_t nb = static_cast<uint32_t>(sc->syn.bones.size());
    const uint32_t N = 24;
    std::vector<double> all(static_cast<size_t>(N) * nb * 16);
    std::vector<MiyuraRigFrameInfo> fi(N);
    for (uint32_t i = 0; i < N; ++i) {
        std::vector<double> fm;
        rx::anim_matrices(sc->syn, i, fm);
        std::memcpy(&all[static_cast<size_t>(i) * nb * 16], fm.data(), nb * 16 * sizeof(double));
        fi[i] = rx::make_finfo(i);
    }
    for (uint32_t pol : {MIYURA_RIG_TIME_POLICY_MANUAL_ONLY, MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP,
                         MIYURA_RIG_TIME_POLICY_VARIABLE_DIRECT}) {
        MiyuraRigSession *on = make_session(sc->ctx, pol), *off = make_session(sc->ctx, pol), *chk = make_session(sc->ctx, pol);
        MiyuraRigSessionInfo si{};
        si.struct_size = sizeof si;
        CHECK(miyura_rig_session_query_info(on, &si) == MIYURA_RIG_OK);
        const uint32_t nout = si.output_bone_count;
        std::vector<float> qa(N * nout * 4), pa(N * nout * 3), qb(N * nout * 4), pb(N * nout * 3), qc(N * nout * 4), pc(N * nout * 3);
        MiyuraRigError e = new_err();
        for (uint32_t i = 0; i < N; ++i)
            CHECK(miyura_rig_session_step_online(on, &all[static_cast<size_t>(i) * nb * 16], nullptr, &fi[i], &qa[i * nout * 4],
                                                 &pa[i * nout * 3], nullptr, &e) == MIYURA_RIG_OK);
        CHECK(miyura_rig_session_bake_offline(off, all.data(), nullptr, fi.data(), N, qb.data(), pb.data(), nullptr, &e) == MIYURA_RIG_OK);
        const uint32_t cuts[] = {0, 5, 6, 13, 24};
        for (int k = 0; k < 4; ++k)
            CHECK(miyura_rig_session_bake_offline(chk, &all[static_cast<size_t>(cuts[k]) * nb * 16], nullptr, &fi[cuts[k]],
                                                  cuts[k + 1] - cuts[k], &qc[cuts[k] * nout * 4], &pc[cuts[k] * nout * 3], nullptr,
                                                  &e) == MIYURA_RIG_OK);
        CHECK(std::memcmp(qa.data(), qb.data(), qa.size() * 4) == 0 && std::memcmp(pa.data(), pb.data(), pa.size() * 4) == 0);
        CHECK(std::memcmp(qa.data(), qc.data(), qa.size() * 4) == 0 && std::memcmp(pa.data(), pc.data(), pa.size() * 4) == 0);
        miyura_rig_session_destroy(on);
        miyura_rig_session_destroy(off);
        miyura_rig_session_destroy(chk);
    }
}

// ------------------------------------------------------------------ 热更新
TEST(x678_hot_update_equals_rebuild_with_loaded_state_and_is_alloc_free) {
    auto sc = make_scene(kAll, 0, 0.004);
    auto unupdated = make_scene(kAll, 0, 0.004);
    MiyuraRigSession* s = make_session(sc->ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    MiyuraRigSession* u = make_session(unupdated->ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    rx::CoreDriver ds(s->inst, sc->model(), sc->skel()), du(u->inst, unupdated->model(), unupdated->skel());
    for (int k = 0; k < 15; ++k) {
        CHECK(ds.step(s->inst) == MIYURA_OK && du.step(u->inst) == MIYURA_OK);
        CHECK(same_positions(ds, du));
    }
    const std::vector<uint8_t> blob0 = rx::save_state(s->inst);
    const std::vector<MiyuraVec3> before = ds.pos;
    const std::vector<std::vector<uint8_t>> blocks0 = s->ext_blocks;

    const std::string p1 = rx::presets_with_ext([](const std::string& n) { return ext_json(kAll, 1, n); }, 0.012);
    CHECK(sc->reload_presets(p1) == MIYURA_RIG_OK);
    CHECK(sc->model().ext_blocks.size() == 4);
    for (size_t i = 0; i < 4; ++i) CHECK(sc->model().ext_blocks[i].bytes.size() == unupdated->model().ext_blocks[i].bytes.size());
    for (size_t i = 1; i < 4; ++i) CHECK(sc->model().ext_blocks[i].bytes != unupdated->model().ext_blocks[i].bytes);
    MiyuraRigError err = new_err();
    {
        AllocScope scope;
        CHECK(miyura_rig_session_update_params(s, sc->ctx.c, &err) == MIYURA_RIG_OK);
        CHECK(scope.count() == 0u);
    }
    CHECK(err.code == 0);
    // 节点状态未清空
    std::vector<MiyuraVec3> rp(ds.nodes);
    std::vector<MiyuraMat4x4> r1(ds.nodes), r2(ds.nodes), t1(ds.terms ? ds.terms : 1), t2(ds.terms ? ds.terms : 1);
    MiyuraFrameOutput ro{};
    ro.struct_size = sizeof ro;
    ro.node_capacity = ds.nodes;
    ro.terminal_capacity = ds.terms;
    ro.node_positions = rp.data();
    ro.node_matrices_unscaled = r1.data();
    ro.node_matrices_scaled = r2.data();
    ro.terminal_matrices_unscaled = ds.terms ? t1.data() : nullptr;
    ro.terminal_matrices_scaled = ds.terms ? t2.data() : nullptr;
    CHECK(miyura_read_output(s->inst, &ro) == MIYURA_OK);
    CHECK(std::memcmp(rp.data(), before.data(), before.size() * sizeof(MiyuraVec3)) == 0);

    // 参照：用新模型 + 手工组装的新块重建核心实例，载入更新前的快照，接着用同样的输入继续
    const BuiltModel& nb = sc->model();
    const std::vector<IdBlock> manual = manual_blocks(kAll, 1, nb, sc->ctx.c->model, sc->ctx.c->presets);
    for (size_t i = 0; i < 4; ++i) CHECK(manual[i].bytes == nb.ext_blocks[i].bytes);
    MiyuraInstance* ref = make_core(nb, manual);
    CHECK(miyura_load_state(ref, blob0.data(), static_cast<uint32_t>(blob0.size())) == MIYURA_OK);
    rx::CoreDriver dr(ref, nb, sc->skel());
    dr.steps = 15;
    bool differs = false;
    for (int k = 0; k < 25; ++k) {
        CHECK(ds.step(s->inst) == MIYURA_OK && dr.step(ref) == MIYURA_OK && du.step(u->inst) == MIYURA_OK);
        CHECK(same_positions(ds, dr));
        if (!same_positions(ds, du)) differs = true;
    }
    CHECK(differs);
    CHECK(rx::save_state(s->inst) == rx::save_state(ref));
    // 反复更新（改回 P0 再到 P1）不累积副作用
    CHECK(sc->reload_presets(rx::presets_with_ext([](const std::string& n) { return ext_json(kAll, 0, n); }, 0.004)) == MIYURA_RIG_OK);
    CHECK(miyura_rig_session_update_params(s, sc->ctx.c, &err) == MIYURA_RIG_OK);
    for (size_t i = 0; i < 4; ++i) CHECK(s->ext_blocks[i] == sc->model().ext_blocks[i].bytes);
    miyura_destroy(ref);
    miyura_rig_session_destroy(s);
    miyura_rig_session_destroy(u);
}

TEST(x678_hot_update_each_extension_alone_and_explicit_enable) {
    // 单独启用某个扩展：热更新同样与重建 + 载入快照逐位一致
    for (int e : {6, 7, 8}) {
        auto sc = make_scene(1u << e, 0);
        MiyuraRigSession* s = make_session(sc->ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
        rx::CoreDriver ds(s->inst, sc->model(), sc->skel());
        for (int k = 0; k < 10; ++k) CHECK(ds.step(s->inst) == MIYURA_OK);
        const std::vector<uint8_t> blob0 = rx::save_state(s->inst);
        CHECK(sc->reload_presets(rx::presets_with_ext([&](const std::string& n) { return ext_json(1u << e, 1, n); })) == MIYURA_RIG_OK);
        MiyuraRigError err = new_err();
        CHECK(miyura_rig_session_update_params(s, sc->ctx.c, &err) == MIYURA_RIG_OK);
        const std::vector<IdBlock> manual = manual_blocks(1u << e, 1, sc->model(), sc->ctx.c->model, sc->ctx.c->presets);
        MiyuraInstance* ref = make_core(sc->model(), manual);
        CHECK(miyura_load_state(ref, blob0.data(), static_cast<uint32_t>(blob0.size())) == MIYURA_OK);
        rx::CoreDriver dr(ref, sc->model(), sc->skel());
        dr.steps = 10;
        for (int k = 0; k < 20; ++k) {
            CHECK(ds.step(s->inst) == MIYURA_OK && dr.step(ref) == MIYURA_OK);
            CHECK(same_positions(ds, dr));
        }
        CHECK(rx::save_state(s->inst) == rx::save_state(ref));
        miyura_destroy(ref);
        miyura_rig_session_destroy(s);
    }
    // 创建时全中性但显式启用 X6/X7/X8：之后改成非中性可热更新
    rx::Scene sc(rx::presets_with_ext([](const std::string&) { return std::string(); }));
    MiyuraRigError e = new_err();
    for (uint32_t id : {6u, 7u, 8u}) CHECK(miyura_rig_set_extension_enabled(sc.ctx.c, id, 1, &e) == MIYURA_RIG_OK);
    CHECK(sc.build() == MIYURA_RIG_OK);
    MiyuraRigSession* s = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    rx::CoreDriver ds(s->inst, sc.model(), sc.skel());
    for (int k = 0; k < 8; ++k) CHECK(ds.step(s->inst) == MIYURA_OK);
    const std::vector<uint8_t> blob0 = rx::save_state(s->inst);
    CHECK(sc.reload_presets(rx::presets_with_ext([](const std::string& n) { return ext_json(kAll & ~2u, 0, n); })) == MIYURA_RIG_OK);
    CHECK(sc.model().ext_blocks.size() == 3);
    CHECK(miyura_rig_session_update_params(s, sc.ctx.c, &e) == MIYURA_RIG_OK);
    const std::vector<IdBlock> manual = manual_blocks(kAll & ~2u, 0, sc.model(), sc.ctx.c->model, sc.ctx.c->presets);
    MiyuraInstance* ref = make_core(sc.model(), manual);
    CHECK(miyura_load_state(ref, blob0.data(), static_cast<uint32_t>(blob0.size())) == MIYURA_OK);
    rx::CoreDriver dr(ref, sc.model(), sc.skel());
    dr.steps = 8;
    for (int k = 0; k < 20; ++k) {
        CHECK(ds.step(s->inst) == MIYURA_OK && dr.step(ref) == MIYURA_OK);
        CHECK(same_positions(ds, dr));
    }
    miyura_destroy(ref);
    miyura_rig_session_destroy(s);
}

TEST(x678_update_params_rejects_topology_changes) {
    MiyuraRigError e = new_err();
    // 启用集合变化（创建时只有 X6，新模型再加 X7）属拓扑
    {
        auto sc = make_scene(1u << 6, 0);
        MiyuraRigSession* s = make_session(sc->ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
        CHECK(sc->reload_presets(rx::presets_with_ext([](const std::string& n) { return ext_json((1u << 6) | (1u << 7), 0, n); })) == MIYURA_RIG_OK);
        AllocScope scope;
        CHECK(miyura_rig_session_update_params(s, sc->ctx.c, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
        CHECK(e.code == MIYURA_RIG_CODE_TOPOLOGY_MISMATCH && scope.count() == 0u);
        miyura_rig_session_destroy(s);
    }
    // 各扩展块的拓扑头被改：hot_rewrite 拒绝，field_code = (id<<16)|0x7FFF
    for (int ext : {6, 7, 8}) {
        auto sc = make_scene(1u << ext, 0);
        MiyuraRigSession* s = make_session(sc->ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
        std::vector<uint8_t>& blk = sc->ctx.c->model.built->ext_blocks[0].bytes;
        for (size_t off : {size_t(4), ext == 6 ? size_t(8) : size_t(0)}) {
            uint32_t keep;
            std::memcpy(&keep, &blk[off], 4);
            const uint32_t other = keep + 1;
            std::memcpy(&blk[off], &other, 4);
            CHECK(miyura_rig_session_update_params(s, sc->ctx.c, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
            CHECK(e.code == MIYURA_RIG_CODE_TOPOLOGY_MISMATCH && e.reserved0 == ((static_cast<uint32_t>(ext) << 16) | 0x7FFFu));
            std::memcpy(&blk[off], &keep, 4);
            CHECK(miyura_rig_session_update_params(s, sc->ctx.c, &e) == MIYURA_RIG_OK);
        }
        miyura_rig_session_destroy(s);
    }
    // 核心拒收的热字段数值：映射为 CORE_REJECTED，会话缓冲不被半途写入（X6 radius = +0.0f）
    {
        auto sc = make_scene(1u << 6, 0);
        MiyuraRigSession* s = make_session(sc->ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
        rx::CoreDriver ds(s->inst, sc->model(), sc->skel());
        for (int k = 0; k < 5; ++k) CHECK(ds.step(s->inst) == MIYURA_OK);
        const std::vector<uint8_t> state_before = rx::save_state(s->inst);
        const std::vector<uint8_t> blk_before = s->ext_blocks[0];
        BuiltModel& bm = *sc->ctx.c->model.built;
        const size_t M = bm.layout.size();
        const size_t j = bm.layout[0].node_count - 1 + 1;  // 链 1 的第 2 个非根节点
        std::vector<uint8_t>& blk = bm.ext_blocks[0].bytes;
        const size_t off = 16 + 16 * M + 20 * j + 12;
        uint8_t keep[4];
        std::memcpy(keep, &blk[off], 4);
        const uint32_t zero = 0;
        std::memcpy(&blk[off], &zero, 4);
        AllocScope scope;
        CHECK(miyura_rig_session_update_params(s, sc->ctx.c, &e) == MIYURA_RIG_ERR_CORE_REJECTED);
        CHECK(scope.count() == 0u);
        CHECK(e.code == MIYURA_RIG_CODE_CORE_REJECTED && e.core_status == MIYURA_ERR_INVALID_DOMAIN && e.reserved0 == 0x00060043u);
        CHECK(e.chain_index == static_cast<int32_t>(bm.src_of_model[1]) && e.node_index == 2);
        CHECK(s->ext_blocks[0] == blk_before);
        std::memcpy(&blk[off], keep, 4);
        CHECK(rx::save_state(s->inst) == state_before);
        CHECK(miyura_rig_session_update_params(s, sc->ctx.c, &e) == MIYURA_RIG_OK);
        miyura_rig_session_destroy(s);
    }
}

// ------------------------------------------------------------------ validate_config 定位映射
TEST(x678_validate_locates_fields_chains_and_bones) {
    auto sc = make_scene(kAll, 0);
    ModelState& st = sc->ctx.c->model;
    BuiltModel& bm = *st.built;
    const PresetSet& presets = sc->ctx.c->presets;
    Error err;
    int32_t core = 0;
    CHECK(validate_with_core(st, bm, err, &core, &presets) && core == MIYURA_OK);
    const uint32_t M = static_cast<uint32_t>(bm.layout.size());
    uint32_t T = 0;
    for (const auto& ly : bm.layout) T += ly.node_count - 1;
    const uint32_t mc = 2, node = 3;
    uint32_t j = 0;
    for (uint32_t i = 0; i < mc; ++i) j += bm.layout[i].node_count - 1;
    j += node - 1;
    auto blk_of = [&](uint32_t id) -> std::vector<uint8_t>& {
        for (auto& b : bm.ext_blocks)
            if (b.id == id) return b.bytes;
        CHECK(false);
        return bm.ext_blocks[0].bytes;
    };
    const int32_t preset_idx = st.chains[bm.src_of_model[mc]].preset_index;
    const std::string preset_name = name_of(bm, st, presets, mc);
    const auto& cbones = st.chains[bm.src_of_model[mc]].bones;
    const uint32_t bone = cbones[std::min<size_t>(node, cbones.size() - 1)];
    auto put_u32 = [&](std::vector<uint8_t>& b, size_t off, uint32_t v) { std::memcpy(&b[off], &v, 4); };
    auto get_u32 = [&](std::vector<uint8_t>& b, size_t off) {
        uint32_t v;
        std::memcpy(&v, &b[off], 4);
        return v;
    };
    // 节点级：期望 field_code / 字段名 / element_index = j / 链 / 节点 / 骨骼 / 预设 / 路径
    auto expect_node = [&](uint32_t id, uint32_t local, const char* field, int32_t status) {
        CHECK(!validate_with_core(st, bm, err, &core, &presets));
        CHECK(core == status && err.code == CODE_CORE_REJECTED);
        CHECK(err.field_code == ((id << 16) | local) && err.ext_id == id && err.field_name == field);
        CHECK(err.element_index == static_cast<int32_t>(j));
        CHECK(err.chain_index == static_cast<int32_t>(bm.src_of_model[mc]) && err.node_index == static_cast<int32_t>(node));
        CHECK(err.object_kind == OBJ_NODE && err.bone_index == static_cast<int32_t>(bone) && err.bone_name == st.skel.bones[bone].name);
        CHECK(err.preset_index == preset_idx && err.preset_name == preset_name);
        CHECK(err.path == "/presets/" + std::to_string(preset_idx) + "/extensions/x" + std::to_string(id) + "/" + field);
    };
    // ---- X6
    {
        std::vector<uint8_t>& b = blk_of(6);
        const size_t ab = 16 + 16 * static_cast<size_t>(M) + 20 * static_cast<size_t>(j);
        const uint32_t keep_r = get_u32(b, ab + 12), keep_m = get_u32(b, ab + 16);
        put_u32(b, ab + 12, 0x00000000u);  // radius = +0.0f
        expect_node(6, 0x0043, "radius", MIYURA_ERR_INVALID_DOMAIN);
        put_u32(b, ab + 12, 0x358637BCu);  // 比 1e-6f 小的最大值
        expect_node(6, 0x0043, "radius", MIYURA_ERR_INVALID_DOMAIN);
        put_u32(b, ab + 12, 0x358637BDu);  // 1e-6f 通过
        CHECK(validate_with_core(st, bm, err, &core, &presets));
        put_u32(b, ab + 12, keep_r);
        put_u32(b, ab + 16, 0x80000000u);  // min_factor = -0.0f
        expect_node(6, 0x0044, "min_factor", MIYURA_ERR_INVALID_DOMAIN);
        put_u32(b, ab + 16, keep_m);
        const uint32_t keep_x = get_u32(b, ab);
        put_u32(b, ab, 0x7F800000u);  // rest_center.x = +Inf
        expect_node(6, 0x0042, "rest_center_x", MIYURA_ERR_INVALID_DOMAIN);
        put_u32(b, ab, keep_x);
        // 链级：direction 非单位 / magnitude_scale 越界；element_index = 链号，节点 -1
        const size_t co = 16 + 16 * static_cast<size_t>(mc);
        const uint32_t keep_d = get_u32(b, co + 4), keep_s = get_u32(b, co + 12);
        put_u32(b, co + 4, 0u);
        put_u32(b, co, 0u);
        put_u32(b, co + 8, 0u);  // 零向量
        CHECK(!validate_with_core(st, bm, err, &core, &presets));
        CHECK(core == MIYURA_ERR_INVALID_DOMAIN && err.field_code == 0x00060040u && err.field_name == "direction");
        CHECK(err.element_index == static_cast<int32_t>(mc) && err.chain_index == static_cast<int32_t>(bm.src_of_model[mc]) &&
              err.node_index == -1 && err.object_kind == OBJ_CHAIN);
        CHECK(err.preset_name == preset_name && err.path == "/presets/" + std::to_string(preset_idx) + "/extensions/x6/direction");
        const Spec sp = spec_of(6, preset_name, 0);
        const Fld* d = find(sp, "direction");
        float dv[3] = {d ? d->a : 0.0f, d ? d->b : -1.0f, d ? d->c : 0.0f};
        std::memcpy(&b[co], dv, 12);
        put_u32(b, co + 12, 0x447A0001u);
        CHECK(!validate_with_core(st, bm, err, &core, &presets) && err.field_code == 0x00060041u && err.field_name == "magnitude_scale");
        put_u32(b, co + 12, keep_s);
        (void)keep_d;
        // 块级：attenuation_count 既非 0 也非 T
        const uint32_t keep_a = get_u32(b, 8), full = static_cast<uint32_t>(b.size());
        size_t bi = 0;
        for (size_t i = 0; i < bm.ext_blocks.size(); ++i)
            if (bm.ext_blocks[i].id == 6) bi = i;
        put_u32(b, 0, full - 20);
        put_u32(b, 8, T - 1);
        bm.ext_sel[bi].params_bytes = full - 20;
        CHECK(!validate_with_core(st, bm, err, &core, &presets));
        CHECK(core == MIYURA_ERR_INVALID_ARGUMENT && err.field_code == 0x00060004u && err.chain_index == -1 && err.node_index == -1 &&
              err.path == "/extensions/x6");
        put_u32(b, 8, keep_a);
        put_u32(b, 0, full);
        bm.ext_sel[bi].params_bytes = full;
        put_u32(b, 12, 1);  // reserved != 0
        CHECK(!validate_with_core(st, bm, err, &core, &presets) && core == MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM && err.field_code == 0x00060020u);
        put_u32(b, 12, 0);
        CHECK(validate_with_core(st, bm, err, &core, &presets));
    }
    // ---- X7
    {
        std::vector<uint8_t>& b = blk_of(7);
        const size_t o = 12 + 20 * static_cast<size_t>(j);
        const uint32_t k0 = get_u32(b, o), k2 = get_u32(b, o + 8), k3 = get_u32(b, o + 12), k4 = get_u32(b, o + 16);
        put_u32(b, o, 0x40490FDCu);  // center_0 刚好大于 pi
        expect_node(7, 0x0040, "center_0", MIYURA_ERR_INVALID_DOMAIN);
        put_u32(b, o, k0);
        put_u32(b, o + 16, 0x3F7D70A5u);  // soft_margin 大于 0.99f
        expect_node(7, 0x0044, "soft_margin", MIYURA_ERR_INVALID_DOMAIN);
        put_u32(b, o + 16, k4);
        put_u32(b, o + 12, 0xBF800000u);  // 半轴 1 禁用而半轴 0 启用 -> 0x0022
        expect_node(7, 0x0022, "semi_axis_1", MIYURA_ERR_INVALID_ARGUMENT);
        put_u32(b, o + 12, k3);
        put_u32(b, o + 8, 0x3F800000u);  // 半轴 0 = 1.0 < pi 合法
        CHECK(validate_with_core(st, bm, err, &core, &presets));
        put_u32(b, o + 8, 0x358637BCu);  // 低于下界
        expect_node(7, 0x0042, "semi_axis_0", MIYURA_ERR_INVALID_DOMAIN);
        put_u32(b, o + 8, k2);
        const uint32_t keep_c = get_u32(b, 4), full = static_cast<uint32_t>(b.size());
        size_t bi = 0;
        for (size_t i = 0; i < bm.ext_blocks.size(); ++i)
            if (bm.ext_blocks[i].id == 7) bi = i;
        put_u32(b, 0, full - 20);
        put_u32(b, 4, T - 1);
        bm.ext_sel[bi].params_bytes = full - 20;
        CHECK(!validate_with_core(st, bm, err, &core, &presets));
        CHECK(core == MIYURA_ERR_INVALID_ARGUMENT && err.field_code == 0x00070003u && err.path == "/extensions/x7" && err.chain_index == -1);
        put_u32(b, 4, keep_c);
        put_u32(b, 0, full);
        bm.ext_sel[bi].params_bytes = full;
        CHECK(validate_with_core(st, bm, err, &core, &presets));
    }
    // ---- X8
    {
        std::vector<uint8_t>& b = blk_of(8);
        const size_t o = 12 + 12 * static_cast<size_t>(j);
        const uint32_t k0 = get_u32(b, o), k1 = get_u32(b, o + 4), k2 = get_u32(b, o + 8);
        put_u32(b, o, 0x3F7FFFFFu);  // max_stretch_ratio 略小于 1
        expect_node(8, 0x0040, "max_stretch_ratio", MIYURA_ERR_INVALID_DOMAIN);
        put_u32(b, o, 0x447A0000u);  // 1000 通过
        CHECK(validate_with_core(st, bm, err, &core, &presets));
        put_u32(b, o, k0);
        put_u32(b, o + 4, 0x3F800001u);  // min_compress_ratio 略大于 1
        expect_node(8, 0x0041, "min_compress_ratio", MIYURA_ERR_INVALID_DOMAIN);
        put_u32(b, o + 4, k1);
        put_u32(b, o + 8, 0x7FC00000u);  // rebound_stiffness = NaN
        expect_node(8, 0x0042, "rebound_stiffness", MIYURA_ERR_INVALID_DOMAIN);
        put_u32(b, o + 8, k2);
        CHECK(validate_with_core(st, bm, err, &core, &presets));
    }
    // X1 同时在场：其定位仍然正确
    {
        std::vector<uint8_t>& b = blk_of(1);
        const size_t o = 16 + 4 * (static_cast<size_t>(T) + j);
        const uint32_t keep = get_u32(b, o);
        put_u32(b, o, 0x7FC00000u);
        expect_node(1, 0x0011, "damping_scale", MIYURA_ERR_INVALID_DOMAIN);
        put_u32(b, o, keep);
        CHECK(validate_with_core(st, bm, err, &core, &presets));
    }
}

TFW_MAIN()
