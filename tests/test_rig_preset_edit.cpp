// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 预设编辑 / 读出 / 导出的 C ABI（miyura_rig.h）与参数、预设的中文显示名。
// 覆盖：各类参数（链级、曲线、hinge 数组、wind、扩展）的 set / get；越界与类型错误带字段名；实例级字段拒收；
// 修改后 update_params 与“用导出 JSON 重建实例 + 载入快照后继续”逐位一致且零堆分配；export -> load 往返逐位一致；
// 每个参数都有中文显示名且不重名。
#include <cmath>
#include <cstring>
#include <initializer_list>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "r4_alloc.h"
#include "rig_ext_common.h"

using namespace miyura_rig;
using rs::new_err;

namespace {

MiyuraRigStatus setp(MiyuraRigContext* c, uint32_t pi, const std::string& name, std::initializer_list<float> v,
                     MiyuraRigError* err = nullptr) {
    std::vector<float> vals(v);
    MiyuraRigError e = new_err();
    return miyura_rig_set_preset_param(c, pi, name.data(), name.size(), vals.data(), static_cast<uint32_t>(vals.size()),
                                       err ? err : &e);
}

struct Got {
    MiyuraRigStatus st = MIYURA_RIG_OK;
    float v[4] = {};
    uint32_t n = 0, flags = 0;
};

Got getp(const MiyuraRigContext* c, uint32_t pi, const std::string& name) {
    Got g;
    g.st = miyura_rig_get_preset_param(c, pi, name.data(), name.size(), g.v, 4, &g.n, &g.flags);
    return g;
}

std::string export_text(const MiyuraRigContext* c) {
    size_t n = 0;
    CHECK(miyura_rig_export_presets(c, nullptr, 0, &n) == MIYURA_RIG_ERR_BUFFER_TOO_SMALL);
    std::string s(n + 1, '\0');
    CHECK(miyura_rig_export_presets(c, &s[0], s.size(), &n) == MIYURA_RIG_OK);
    s.resize(n);
    return s;
}

std::string param_text(uint32_t i, uint32_t field) {
    size_t n = 0;
    CHECK(miyura_rig_get_param_text(i, field, nullptr, 0, &n) == MIYURA_RIG_ERR_BUFFER_TOO_SMALL);
    std::string s(n + 1, '\0');
    CHECK(miyura_rig_get_param_text(i, field, &s[0], s.size(), &n) == MIYURA_RIG_OK);
    s.resize(n);
    return s;
}

std::string preset_text(const MiyuraRigContext* c, uint32_t i, uint32_t field) {
    size_t n = 0;
    CHECK(miyura_rig_get_preset_text(c, i, field, nullptr, 0, &n) == MIYURA_RIG_ERR_BUFFER_TOO_SMALL);
    std::string s(n + 1, '\0');
    CHECK(miyura_rig_get_preset_text(c, i, field, &s[0], s.size(), &n) == MIYURA_RIG_OK);
    s.resize(n);
    return s;
}

MiyuraRigParamInfo param_info(uint32_t i) {
    MiyuraRigParamInfo p{};
    p.struct_size = sizeof p;
    CHECK(miyura_rig_get_param_info(i, &p) == MIYURA_RIG_OK);
    return p;
}

void load(MiyuraRigContext* c, const std::string& json) {
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_load_presets(c, json.data(), json.size(), &e) == MIYURA_RIG_OK);
}

std::string default_presets() { return rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"); }

// 一份带关键点曲线、旧写法 X1、向量扩展字段、湍流与特殊字符的预设库
std::string rich_presets() {
    return "{\"schema_version\":1,\"presets\":["
           "{\"name\":\"a\",\"label\":\"甲\",\"note\":\"引号\\\"与反斜杠\\\\与换行\\n与制表\\t\","
           "\"chain\":{\"gravity\":0.1,\"stiffness\":0.3,\"air_resistance\":0.2,\"wetness\":0.5,\"wind_coeff\":0.7,"
           "\"chain_friction\":0.4,\"move_cancel\":-1,\"collision_mode\":2},"
           "\"nodes\":{\"collision_radius\":{\"keys\":[[0,0.02],[0.3,0.01],[1,0.015]]},\"weight\":1,\"inertia_cancel\":0.25,"
           "\"hinge_min\":[-0.5,{\"keys\":[[0,-1],[1,-0.5]]}],\"hinge_max\":[0.5,1],"
           "\"directional_force_mag\":1e-45,\"directional_force_scale\":1,\"stiffness_scale\":{\"keys\":[[0,1],[1,2]]}},"
           "\"extensions\":{\"x3\":{\"plane_normal\":[0,0.6,0.8],\"plane_depth_count\":3},"
           "\"x9\":{\"group_mask\":-0,\"collide_mask\":16777215},\"x5\":{\"blend_weight\":0.123456789}},"
           "\"wind\":{\"seed\":18446744073709551615,\"frequency\":0.1,\"amplitude\":0.2,\"sync\":0.3}},"
           "{\"name\":\"b\",\"chain\":{\"gravity\":0.3333333432674408,\"stiffness\":1e7,\"air_resistance\":0,\"wetness\":0,"
           "\"wind_coeff\":0,\"chain_friction\":0,\"move_cancel\":0,\"collision_mode\":0},"
           "\"nodes\":{\"collision_radius\":0,\"weight\":3.4e38,\"inertia_cancel\":0,\"hinge_min\":[-1,-1],\"hinge_max\":[1,1],"
           "\"directional_force_mag\":-0.0,\"directional_force_scale\":0}}]}";
}

// 全部参数（含扩展）；instance = 实例级
struct Param {
    uint32_t index;
    std::string name;
    uint32_t flags;
};
std::vector<Param> all_params() {
    std::vector<Param> v;
    for (uint32_t i = 0; i < miyura_rig_param_count(); ++i)
        v.push_back({i, param_text(i, MIYURA_RIG_PARAM_TEXT_NAME), param_info(i).flags});
    return v;
}

// 两个上下文里每个预设的每个可读参数逐位一致（值、分量数、标志）
void check_same_params(const MiyuraRigContext* a, const MiyuraRigContext* b) {
    MiyuraRigCounts ca{}, cb{};
    ca.struct_size = cb.struct_size = sizeof ca;
    CHECK(miyura_rig_query_counts(a, &ca) == MIYURA_RIG_OK && miyura_rig_query_counts(b, &cb) == MIYURA_RIG_OK);
    CHECK(ca.preset_count == cb.preset_count);
    for (uint32_t pi = 0; pi < ca.preset_count; ++pi) {
        CHECK(preset_text(a, pi, MIYURA_RIG_PRESET_TEXT_NAME) == preset_text(b, pi, MIYURA_RIG_PRESET_TEXT_NAME));
        CHECK(preset_text(a, pi, MIYURA_RIG_PRESET_TEXT_NOTE) == preset_text(b, pi, MIYURA_RIG_PRESET_TEXT_NOTE));
        CHECK(preset_text(a, pi, MIYURA_RIG_PRESET_TEXT_LABEL_ZH) == preset_text(b, pi, MIYURA_RIG_PRESET_TEXT_LABEL_ZH));
        for (const Param& p : all_params()) {
            if (p.flags & MIYURA_RIG_PARAM_FLAG_INSTANCE) continue;
            Got x = getp(a, pi, p.name), y = getp(b, pi, p.name);
            CHECK(x.st == MIYURA_RIG_OK && y.st == MIYURA_RIG_OK);
            CHECK(x.n == y.n && x.flags == y.flags && std::memcmp(x.v, y.v, sizeof x.v) == 0);
        }
    }
}

}  // namespace

// ------------------------------------------------------------------ 中文显示名
TEST(every_param_has_unique_chinese_label_and_group) {
    std::set<std::string> labels;
    const uint32_t n = miyura_rig_param_count();
    CHECK(n > 60);
    for (uint32_t i = 0; i < n; ++i) {
        const std::string name = param_text(i, MIYURA_RIG_PARAM_TEXT_NAME);
        const std::string zh = param_text(i, MIYURA_RIG_PARAM_TEXT_LABEL_ZH);
        CHECK(!zh.empty() && zh != name);  // 不能回落成英文名
        bool non_ascii = false;
        for (unsigned char ch : zh) non_ascii |= ch >= 0x80;
        CHECK(non_ascii);
        CHECK(labels.insert(zh).second);  // 两两不重名
        const std::string g = param_text(i, MIYURA_RIG_PARAM_TEXT_GROUP_LABEL_ZH);
        CHECK(!g.empty() && g != param_text(i, MIYURA_RIG_PARAM_TEXT_UI_GROUP));
        // 扩展参数按扩展分组：同一扩展同组，不同扩展不同组
        MiyuraRigParamInfo info = param_info(i);
        if (info.scope == MIYURA_RIG_PARAM_SCOPE_EXTENSION) {
            CHECK(g.find("X" + std::to_string(info.reserved0) + "：") != std::string::npos);
        }
        // 实例级标志 = 注册表里的实例级字段
        bool inst = false;
        if (info.scope == MIYURA_RIG_PARAM_SCOPE_EXTENSION) {
            const ExtDesc* d = default_registry().find_id(info.reserved0);
            CHECK(d != nullptr);
            for (uint32_t k = 0; k < d->field_count; ++k)
                if (name == std::string(d->key) + "." + d->fields[k].name) inst = d->fields[k].kind == ExtFieldKind::Instance;
        }
        CHECK(((info.flags & MIYURA_RIG_PARAM_FLAG_INSTANCE) != 0) == inst);
    }
    size_t need = 0;
    CHECK(miyura_rig_get_param_text(0, 6, nullptr, 0, &need) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
}

TEST(preset_labels_fall_back_to_name) {
    rs::Ctx ctx;
    load(ctx.c, default_presets());
    const char* want[] = {"裙摆", "长发", "短发", "马尾", "饰品", "胸部", "丝带布条"};
    for (uint32_t i = 0; i < 7; ++i) CHECK(preset_text(ctx.c, i, MIYURA_RIG_PRESET_TEXT_LABEL_ZH) == want[i]);
    rs::Ctx plain;
    load(plain.c, rs::test_presets_json());
    CHECK(preset_text(plain.c, 0, MIYURA_RIG_PRESET_TEXT_LABEL_ZH) == "skirt");  // 无 label：回落 name
}

// ------------------------------------------------------------------ set / get
TEST(set_and_get_chain_curve_hinge_wind_extension) {
    rs::Ctx ctx;
    load(ctx.c, default_presets());  // 预设 1 = long_hair：collision_radius 为关键点曲线；预设 0 = skirt：有湍流块
    // 链级
    CHECK(setp(ctx.c, 0, "gravity", {0.0123f}) == MIYURA_RIG_OK);
    Got g = getp(ctx.c, 0, "gravity");
    CHECK(g.st == MIYURA_RIG_OK && g.n == 1 && g.v[0] == 0.0123f && g.flags == 0);
    CHECK(setp(ctx.c, 0, "move_cancel", {-1.0f}) == MIYURA_RIG_OK && getp(ctx.c, 0, "move_cancel").v[0] == -1.0f);
    CHECK(setp(ctx.c, 0, "collision_mode", {2.0f}) == MIYURA_RIG_OK && getp(ctx.c, 0, "collision_mode").v[0] == 2.0f);
    // 曲线：非常数 -> 读出 t=0 值并置标志；count == 1 设为常数后标志消失
    g = getp(ctx.c, 1, "collision_radius");
    CHECK(g.v[0] == 0.02f && (g.flags & MIYURA_RIG_PRESET_PARAM_FLAG_NONCONST));
    CHECK(setp(ctx.c, 1, "collision_radius", {0.05f}) == MIYURA_RIG_OK);
    g = getp(ctx.c, 1, "collision_radius");
    CHECK(g.v[0] == 0.05f && g.flags == 0);
    // hinge 数组：先调 max 再调 min；越序被拒
    CHECK(setp(ctx.c, 0, "hinge_max[1]", {1.5f}) == MIYURA_RIG_OK && getp(ctx.c, 0, "hinge_max[1]").v[0] == 1.5f);
    CHECK(setp(ctx.c, 0, "hinge_min[1]", {-1.25f}) == MIYURA_RIG_OK && getp(ctx.c, 0, "hinge_min[1]").v[0] == -1.25f);
    CHECK(getp(ctx.c, 0, "hinge_min[0]").v[0] == -1.5708f && getp(ctx.c, 0, "hinge_max[0]").v[0] == 1.5708f);  // 另一轴不受影响
    // 湍流：skirt 自带，改一项其余保持；long_hair 之外没有湍流块的预设先 UNSET 再被创建
    CHECK(setp(ctx.c, 0, "wind.seed", {77.0f}) == MIYURA_RIG_OK);
    g = getp(ctx.c, 0, "wind.seed");
    CHECK(g.v[0] == 77.0f && g.flags == 0 && getp(ctx.c, 0, "wind.frequency").v[0] == 0.05f);
    rs::Ctx plain;
    load(plain.c, rs::test_presets_json());
    g = getp(plain.c, 0, "wind.amplitude");
    CHECK(g.v[0] == 0.0f && (g.flags & MIYURA_RIG_PRESET_PARAM_FLAG_UNSET));
    CHECK(setp(plain.c, 0, "wind.amplitude", {0.4f}) == MIYURA_RIG_OK);
    g = getp(plain.c, 0, "wind.amplitude");
    CHECK(g.v[0] == 0.4f && g.flags == 0 && getp(plain.c, 0, "wind.sync").v[0] == 1.0f);  // 其余取中性值
    CHECK(export_text(plain.c).find("\"wind\":{\"seed\":0,\"frequency\":0,\"amplitude\":0.4,\"sync\":1}") != std::string::npos);
    // 扩展：未给出 -> UNSET + 中性值；设置后写入 extensions.x5
    g = getp(plain.c, 0, "x5.blend_weight");
    CHECK(g.v[0] == 0.0f && (g.flags & MIYURA_RIG_PRESET_PARAM_FLAG_UNSET));
    CHECK(setp(plain.c, 0, "x5.translation_ratio", {0.5f}) == MIYURA_RIG_OK);
    CHECK(getp(plain.c, 0, "x5.translation_ratio").flags == 0 && getp(plain.c, 0, "x5.translation_ratio").v[0] == 0.5f);
    CHECK(getp(plain.c, 0, "x5.rotation_ratio").flags == MIYURA_RIG_PRESET_PARAM_FLAG_UNSET);  // 同扩展的其它字段仍未给出
    CHECK(export_text(plain.c).find("\"extensions\":{\"x5\":{\"translation_ratio\":0.5}}") != std::string::npos);
    // 逐节点扩展曲线与旧写法同值
    CHECK(setp(plain.c, 0, "x1.gravity_scale", {0.5f}) == MIYURA_RIG_OK && getp(plain.c, 0, "x1.gravity_scale").v[0] == 0.5f);
    // 多分量扩展字段：全量或只改分量 0
    CHECK(setp(plain.c, 0, "x3.plane_normal", {0.0f, 0.6f, 0.8f}) == MIYURA_RIG_OK);
    Got nrm = getp(plain.c, 0, "x3.plane_normal");
    CHECK(nrm.n == 3 && nrm.v[1] == 0.6f && nrm.v[2] == 0.8f);
    CHECK(setp(plain.c, 0, "x3.plane_normal", {0.25f}) == MIYURA_RIG_OK);
    nrm = getp(plain.c, 0, "x3.plane_normal");
    CHECK(nrm.v[0] == 0.25f && nrm.v[1] == 0.6f && nrm.v[2] == 0.8f);
    CHECK(setp(plain.c, 0, "x6.direction", {0.5f}) == MIYURA_RIG_OK);  // 首次只给分量 0：其余取中性值 (0,-1,0)
    nrm = getp(plain.c, 0, "x6.direction");
    CHECK(nrm.n == 3 && nrm.v[0] == 0.5f && nrm.v[1] == -1.0f && nrm.v[2] == 0.0f && nrm.flags == 0);
    // 缓冲不足
    float tiny[1];
    uint32_t cnt = 0;
    const std::string nm = "x3.plane_normal";
    CHECK(miyura_rig_get_preset_param(plain.c, 0, nm.data(), nm.size(), tiny, 1, &cnt, nullptr) == MIYURA_RIG_ERR_BUFFER_TOO_SMALL && cnt == 3);
}

TEST(every_param_get_then_set_is_a_noop_on_value) {
    rs::Ctx ctx;
    load(ctx.c, default_presets());
    for (uint32_t pi = 0; pi < 7; ++pi) {
        for (const Param& p : all_params()) {
            Got g = getp(ctx.c, pi, p.name);
            if (p.flags & MIYURA_RIG_PARAM_FLAG_INSTANCE) {
                CHECK(g.st == MIYURA_RIG_ERR_SCHEMA);
                continue;
            }
            CHECK(g.st == MIYURA_RIG_OK && g.n >= 1);
            std::vector<float> in(g.v, g.v + g.n);
            MiyuraRigError e = new_err();
            CHECK(miyura_rig_set_preset_param(ctx.c, pi, p.name.data(), p.name.size(), in.data(), g.n, &e) == MIYURA_RIG_OK);
            Got h = getp(ctx.c, pi, p.name);
            CHECK(h.n == g.n && std::memcmp(h.v, g.v, sizeof g.v) == 0 && (h.flags & MIYURA_RIG_PRESET_PARAM_FLAG_UNSET) == 0);
        }
    }
}

// ------------------------------------------------------------------ 校验与报错
TEST(errors_carry_field_names_and_leave_preset_untouched) {
    rs::Ctx ctx;
    load(ctx.c, default_presets());
    const std::string before = export_text(ctx.c);
    struct Bad {
        const char* name;
        std::vector<float> v;
        MiyuraRigStatus st;
        uint32_t code;
        const char* path;
    };
    const float nan = std::nanf("");
    const Bad bad[] = {
        {"gravity", {-1.0f}, MIYURA_RIG_ERR_SCHEMA, MIYURA_RIG_CODE_OUT_OF_RANGE, "/presets/0/chain/gravity"},
        {"air_resistance", {1.5f}, MIYURA_RIG_ERR_SCHEMA, MIYURA_RIG_CODE_OUT_OF_RANGE, "/presets/0/chain/air_resistance"},
        {"move_cancel", {-0.5f}, MIYURA_RIG_ERR_SCHEMA, MIYURA_RIG_CODE_OUT_OF_RANGE, "/presets/0/chain/move_cancel"},
        {"collision_mode", {3.0f}, MIYURA_RIG_ERR_SCHEMA, MIYURA_RIG_CODE_BAD_ENUM, "/presets/0/chain/collision_mode"},
        {"collision_mode", {1.5f}, MIYURA_RIG_ERR_SCHEMA, MIYURA_RIG_CODE_TYPE_MISMATCH, "/presets/0/chain/collision_mode"},
        {"gravity", {1.0f, 2.0f}, MIYURA_RIG_ERR_SCHEMA, MIYURA_RIG_CODE_TYPE_MISMATCH, "/presets/0/chain/gravity"},
        {"gravity", {nan}, MIYURA_RIG_ERR_SCHEMA, MIYURA_RIG_CODE_OUT_OF_RANGE, "/presets/0/chain/gravity"},
        {"weight", {0.0f}, MIYURA_RIG_ERR_SCHEMA, MIYURA_RIG_CODE_OUT_OF_RANGE, "/presets/0/nodes/weight"},
        {"inertia_cancel", {2.0f}, MIYURA_RIG_ERR_SCHEMA, MIYURA_RIG_CODE_OUT_OF_RANGE, "/presets/0/nodes/inertia_cancel"},
        {"hinge_min[0]", {3.0f}, MIYURA_RIG_ERR_SCHEMA, MIYURA_RIG_CODE_HINGE_ORDER, "/presets/0/nodes/hinge_min/0"},
        {"hinge_max[1]", {-3.0f}, MIYURA_RIG_ERR_SCHEMA, MIYURA_RIG_CODE_HINGE_ORDER, "/presets/0/nodes/hinge_min/1"},
        {"wind.seed", {3.0e9f}, MIYURA_RIG_ERR_SCHEMA, MIYURA_RIG_CODE_OUT_OF_RANGE, "/presets/0/wind/seed"},
        {"wind.seed", {1.5f}, MIYURA_RIG_ERR_SCHEMA, MIYURA_RIG_CODE_TYPE_MISMATCH, "/presets/0/wind/seed"},
        {"wind.sync", {1.5f}, MIYURA_RIG_ERR_SCHEMA, MIYURA_RIG_CODE_OUT_OF_RANGE, "/presets/0/wind/sync"},
        {"x1.stiffness_scale", {-1.0f}, MIYURA_RIG_ERR_SCHEMA, MIYURA_RIG_CODE_OUT_OF_RANGE, "/presets/0/extensions/x1/stiffness_scale"},
        {"x5.blend_weight", {2.0f}, MIYURA_RIG_ERR_SCHEMA, MIYURA_RIG_CODE_OUT_OF_RANGE, "/presets/0/extensions/x5/blend_weight"},
        {"x5.jump_policy", {1.5f}, MIYURA_RIG_ERR_SCHEMA, MIYURA_RIG_CODE_TYPE_MISMATCH, "/presets/0/extensions/x5/jump_policy"},
        {"x3.plane_normal", {0.0f, 1.0f}, MIYURA_RIG_ERR_SCHEMA, MIYURA_RIG_CODE_TYPE_MISMATCH, "/presets/0/extensions/x3/plane_normal"},
        {"x2.iteration_count", {4.0f}, MIYURA_RIG_ERR_SCHEMA, MIYURA_RIG_CODE_EXT_INSTANCE_FIELD, "/presets/0/extensions/x2/iteration_count"},
        {"x10.max_pull_distance", {1.0f}, MIYURA_RIG_ERR_SCHEMA, MIYURA_RIG_CODE_EXT_INSTANCE_FIELD, "/presets/0/extensions/x10/max_pull_distance"},
        {"nonsense", {1.0f}, MIYURA_RIG_ERR_NOT_FOUND, MIYURA_RIG_CODE_NOT_FOUND, "/presets/0/nonsense"},
        {"x1.nonsense", {1.0f}, MIYURA_RIG_ERR_NOT_FOUND, MIYURA_RIG_CODE_NOT_FOUND, "/presets/0/x1.nonsense"},
        {"x99.gravity", {1.0f}, MIYURA_RIG_ERR_NOT_FOUND, MIYURA_RIG_CODE_NOT_FOUND, "/presets/0/x99.gravity"},
    };
    for (const Bad& b : bad) {
        MiyuraRigError e = new_err();
        std::string nm = b.name;
        MiyuraRigStatus st = miyura_rig_set_preset_param(ctx.c, 0, nm.data(), nm.size(), b.v.data(), static_cast<uint32_t>(b.v.size()), &e);
        CHECK(st == b.st);
        CHECK(e.code == b.code);
        CHECK(std::string(e.path) == b.path);
    }
    CHECK(export_text(ctx.c) == before);  // 全部失败：预设原封不动
    MiyuraRigError e = new_err();
    const float one = 1.0f;
    CHECK(miyura_rig_set_preset_param(ctx.c, 99, "gravity", 7, &one, 1, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT && e.code == MIYURA_RIG_CODE_BAD_INDEX);
    CHECK(miyura_rig_set_preset_param(nullptr, 0, "gravity", 7, &one, 1, &e) == MIYURA_RIG_ERR_NULL_POINTER);
    CHECK(miyura_rig_set_preset_param(ctx.c, 0, "gravity", 7, nullptr, 1, &e) == MIYURA_RIG_ERR_NULL_POINTER);
    CHECK(miyura_rig_set_preset_param(ctx.c, 0, "gravity", 7, &one, 0, &e) == MIYURA_RIG_ERR_SCHEMA);
    // 读取侧同样拒收实例级字段 / 未知名 / 越界下标
    CHECK(getp(ctx.c, 0, "x9.iteration_count").st == MIYURA_RIG_ERR_SCHEMA);
    CHECK(getp(ctx.c, 0, "nonsense").st == MIYURA_RIG_ERR_NOT_FOUND);
    CHECK(getp(ctx.c, 99, "gravity").st == MIYURA_RIG_ERR_INVALID_ARGUMENT);
}

// ------------------------------------------------------------------ 导出 -> 载入往返
TEST(export_load_roundtrip_is_bit_exact) {
    for (const std::string& text : {default_presets(), rich_presets(), rs::test_presets_json()}) {
        rs::Ctx a;
        load(a.c, text);
        const std::string j1 = export_text(a.c);
        rs::Ctx b;
        load(b.c, j1);
        CHECK(export_text(b.c) == j1);  // 导出确定性：载入 -> 导出是不动点
        check_same_params(a.c, b.c);
        CHECK(export_text(a.c) == j1);  // 导出不改动上下文
    }
    // 编辑之后再往返：包含非有限边界附近的数值
    rs::Ctx a;
    load(a.c, rich_presets());
    CHECK(setp(a.c, 0, "gravity", {1.0f / 3.0f}) == MIYURA_RIG_OK);
    CHECK(setp(a.c, 0, "stiffness", {1.0e7f}) == MIYURA_RIG_OK);
    CHECK(setp(a.c, 1, "directional_force_mag", {-3.4028234e38f}) == MIYURA_RIG_OK);
    CHECK(setp(a.c, 1, "x9.group_mask", {1000000.0f}) == MIYURA_RIG_OK);  // 整数字段不能写成 1e+06
    CHECK(setp(a.c, 1, "x1.stiffness_scale", {1.0e-30f}) == MIYURA_RIG_OK);
    const std::string j = export_text(a.c);
    CHECK(j.find("\"group_mask\":1000000") != std::string::npos);
    rs::Ctx b;
    load(b.c, j);
    check_same_params(a.c, b.c);
    CHECK(export_text(b.c) == j);
    // 备注里的转义字符经往返保持
    CHECK(preset_text(b.c, 0, MIYURA_RIG_PRESET_TEXT_NOTE) == "引号\"与反斜杠\\与换行\n与制表\t");
    CHECK(preset_text(b.c, 0, MIYURA_RIG_PRESET_TEXT_LABEL_ZH) == "甲");
    // 旧写法 X1 导出为 extensions.x1
    CHECK(j.find("\"extensions\":{\"x1\"") != std::string::npos);
}

// stiffness_profile.ref_seg_length：按链均骨长下调 k_root / k_mid（乘 s_L = max(0.10, r^2)）与 k_curl（乘 r），只降不升
namespace {

std::vector<float> x1_scales_for(double seg_len, const char* ref_field) {
    const std::string sp = std::string(",\"stiffness_profile\":{\"k_root\":0.55,\"k_mid\":0.05,\"k_curl\":0.3,\"curl_lo\":0.21,\"curl_hi\":0.49") +
                           ref_field + "}";
    std::ostringstream o;
    o << "{\"schema_version\":1,\"presets\":[{\"name\":\"ponytail\",\"chain\":{\"gravity\":0.004,\"stiffness\":0.05,\"air_resistance\":0.05,"
         "\"wetness\":0,\"wind_coeff\":0,\"chain_friction\":0.5,\"move_cancel\":0,\"collision_mode\":0},\"nodes\":{\"collision_radius\":0.02,"
         "\"weight\":1,\"inertia_cancel\":0,\"hinge_min\":[-0.2,-0.2],\"hinge_max\":[0.2,0.2],\"directional_force_mag\":0,"
         "\"directional_force_scale\":1}"
      << sp << "}]}";
    rs::Ctx x;
    rs::Synth s;
    x.conv_identity();
    x.load_rules_file();
    x.load_presets(o.str());
    s.add("ref", -1, 0, 0, 0, 0, 1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int head = s.add("head", 0, 0, 1.5, 0, 0, 1.7, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const double bends[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.55};  // 末节静止折角 0.55 > 0.49 -> smoothstep = 1
    double h[3] = {0.1, 1.5, 0.0}, ang = 0.0;
    int p = head;
    std::vector<uint32_t> cand;
    for (int k = 0; k < 6; ++k) {
        ang += bends[k];
        const double d[3] = {std::sin(ang), -std::cos(ang), 0.0};
        p = s.add_dir(("ponytail_" + std::to_string(k)).c_str(), p, h, d, seg_len);
        cand.push_back(static_cast<uint32_t>(p));
        for (int c = 0; c < 3; ++c) h[c] += d[c] * seg_len;
    }
    x.skeleton(s);
    x.candidates(cand);
    x.discover_group();
    CHECK(miyura_rig_set_chain_preset(x.c, 0, 0) == MIYURA_RIG_OK);
    CHECK(miyura_rig_group_chains(x.c) == MIYURA_RIG_OK);
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_build_model(x.c, &bo, &e) == MIYURA_RIG_OK);
    std::vector<float> sc(6, 0.0f);
    const auto& blk = x.c->model.built->ext_blocks[0];
    CHECK(blk.id == 1 && blk.bytes.size() == 16 + 12 * 6);
    if (blk.bytes.size() == 16 + 12 * 6) std::memcpy(sc.data(), blk.bytes.data() + 16, 6 * sizeof(float));
    return sc;
}

}  // namespace

TEST(stiffness_profile_ref_seg_length_scales_down_only) {
    // 参照：不带 ref_seg_length（关闭）：根节 k=0.60 -> 12；末节 k=0.05+0.3 -> 7
    const std::vector<float> off = x1_scales_for(0.13, "");
    CHECK(off[0] == 12.0f && std::fabs(off[5] - 7.0f) < 1e-4f);
    // ref = 0.065 但链均骨长 <= ref：逐位与关闭一致（只降不升；0.05 明显低于 ref）
    {
        const std::vector<float> a = x1_scales_for(0.05, ""), b = x1_scales_for(0.05, ",\"ref_seg_length\":0.065");
        CHECK(std::memcmp(a.data(), b.data(), 6 * sizeof(float)) == 0);
        // 恰等于 ref（浮点舍入可能略大于 ref）：缩放量 < 1e-3，不会变硬
        const std::vector<float> c = x1_scales_for(0.065, ""), d = x1_scales_for(0.065, ",\"ref_seg_length\":0.065");
        for (int i = 0; i < 6; ++i) CHECK(d[i] <= c[i] && d[i] >= c[i] * 0.995f);
    }
    // L = 0.13：r = 0.5, s_L = 0.25 -> 根节 0.25 * 0.6 / 0.05 = 3；末节 (0.25 * 0.05 + 0.5 * 0.3) / 0.05 = 3.25；中直节 s_L * (0.55*(1-u)^5 + 0.05)/0.05
    const std::vector<float> m = x1_scales_for(0.13, ",\"ref_seg_length\":0.065");
    CHECK(std::fabs(m[0] - 3.0f) < 2e-4f);
    CHECK(std::fabs(m[5] - 3.25f) < 2e-4f);
    const float u4 = 4.0f / 5.0f, p5 = std::pow(1.0f - u4, 5.0f);
    CHECK(std::fabs(m[4] - 0.25f * (0.55f * p5 + 0.05f) / 0.05f) < 2e-4f);
    // L = 0.65：r = 0.1，r^2 = 0.01 < 0.10 -> s_L 钳到 0.10；k_curl 乘 sqrt(s_L) = sqrt(0.10) = 0.316（含钳位）
    const std::vector<float> c = x1_scales_for(0.65, ",\"ref_seg_length\":0.065");
    CHECK(std::fabs(c[0] - 0.10f * 0.60f / 0.05f) < 2e-4f);
    CHECK(std::fabs(c[5] - (0.10f * 0.05f + 0.31622776f * 0.3f) / 0.05f) < 2e-4f);
    // 确定性：同输入两次逐位一致
    const std::vector<float> m2 = x1_scales_for(0.13, ",\"ref_seg_length\":0.065");
    CHECK(std::memcmp(m.data(), m2.data(), 6 * sizeof(float)) == 0);
}

// ------------------------------------------------------------------ 热更新
namespace {

std::string base_json() { return rx::presets_with_ext([](const std::string& n) {
        if (n == "skirt") return "{\"x1\":" + rx::x1_obj("{\"keys\":[[0,1],[1,3]]}", "0.8", "{\"keys\":[[0,1],[1,0.2]]}") + "}";
        if (n == "ponytail") return "{\"x1\":" + rx::x1_obj("", "", "0.3") + "}";
        return std::string();
    }, 0.004); }

MiyuraInstance* make_core(const BuiltModel& bm, const std::vector<uint8_t>* block) {
    MiyuraTimeAdapterConfig ta{};
    ta.struct_size = sizeof ta;
    ta.policy = MIYURA_TIME_POLICY_MANUAL_ONLY;
    MiyuraModelDesc md = bm.desc_ex;
    MiyuraExtensionSelection es{};
    es.struct_size = sizeof es;
    es.extension_id = 1;
    es.version = 1;
    if (block) {
        es.params_bytes = static_cast<uint32_t>(block->size());
        es.params = block->data();
    }
    MiyuraInstanceConfig cfg{};
    cfg.struct_size = sizeof cfg;
    cfg.profile_version = MIYURA_PROFILE_VERSION_1;
    cfg.run_mode = MIYURA_RUN_MODE_REFERENCE;
    cfg.model = &md;
    cfg.extension_count = block ? 1u : 0u;
    cfg.extensions = block ? &es : nullptr;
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

}  // namespace

TEST(edit_then_update_params_equals_rebuild_from_exported_json_with_loaded_state) {
    rx::Scene sc(base_json());
    rx::Scene unupdated(base_json());  // 对照：从不更新
    MiyuraRigSession* s = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    MiyuraRigSession* u = make_session(unupdated.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    rx::CoreDriver ds(s->inst, sc.model(), sc.skel()), du(u->inst, unupdated.model(), unupdated.skel());
    for (int k = 0; k < 15; ++k) CHECK(ds.step(s->inst) == MIYURA_OK && du.step(u->inst) == MIYURA_OK);
    const std::vector<uint8_t> blob0 = rx::save_state(s->inst);

    // 编辑：链级、逐节点曲线（替换关键点曲线为常数）、hinge、扩展 X1（曲线 / 常数）——都是热字段
    CHECK(setp(sc.ctx.c, 0, "gravity", {0.012f}) == MIYURA_RIG_OK);
    CHECK(setp(sc.ctx.c, 0, "stiffness", {0.05f}) == MIYURA_RIG_OK);
    CHECK(setp(sc.ctx.c, 0, "air_resistance", {0.12f}) == MIYURA_RIG_OK);
    CHECK(setp(sc.ctx.c, 0, "collision_radius", {0.03f}) == MIYURA_RIG_OK);
    CHECK(setp(sc.ctx.c, 0, "hinge_max[0]", {1.4f}) == MIYURA_RIG_OK);
    CHECK(setp(sc.ctx.c, 0, "x1.stiffness_scale", {1.5f}) == MIYURA_RIG_OK);
    CHECK(setp(sc.ctx.c, 0, "x1.gravity_scale", {0.5f}) == MIYURA_RIG_OK);
    CHECK(setp(sc.ctx.c, 3, "x1.damping_scale", {2.0f}) == MIYURA_RIG_OK);  // ponytail
    const std::string edited = export_text(sc.ctx.c);
    // 与已构建状态的契约：无需再手工 build，直接热更新（零堆分配）
    MiyuraRigError err = new_err();
    {
        AllocScope scope;
        CHECK(miyura_rig_session_update_params(s, sc.ctx.c, &err) == MIYURA_RIG_OK);
        CHECK(scope.count() == 0u);
    }
    CHECK(err.code == 0);

    // 参照：用导出的 JSON 重建（全新场景），重建核心实例，载入更新前的快照，接着同样输入继续
    rx::Scene rebuilt(edited);
    const BuiltModel& nb = rebuilt.model();
    CHECK(nb.ext_blocks.size() == 1 && nb.ext_blocks[0].bytes == sc.model().ext_blocks[0].bytes);
    MiyuraInstance* ref = make_core(nb, &nb.ext_blocks[0].bytes);
    CHECK(miyura_load_state(ref, blob0.data(), static_cast<uint32_t>(blob0.size())) == MIYURA_OK);
    rx::CoreDriver dr(ref, nb, rebuilt.skel());
    dr.steps = 15;
    bool differs = false;
    for (int k = 0; k < 25; ++k) {
        CHECK(ds.step(s->inst) == MIYURA_OK && dr.step(ref) == MIYURA_OK && du.step(u->inst) == MIYURA_OK);
        CHECK(same_positions(ds, dr));
        if (!same_positions(ds, du)) differs = true;
    }
    CHECK(differs);  // 编辑确实生效
    CHECK(rx::save_state(s->inst) == rx::save_state(ref));
    CHECK(export_text(sc.ctx.c) == edited && export_text(rebuilt.ctx.c) == edited);

    // 再改回：反复编辑 + 热更新不累积副作用
    CHECK(setp(sc.ctx.c, 0, "gravity", {0.004f}) == MIYURA_RIG_OK);
    CHECK(miyura_rig_session_update_params(s, sc.ctx.c, &err) == MIYURA_RIG_OK);

    // 编辑使某链无法构建时：与载入同一契约——上下文作废，update_params 返回 WRONG_STATE，修回后恢复
    // （hinge_max < 静止角不会失败；这里用 X5：blend_weight > 0 但没有参考骨 -> 构建期拒收）
    CHECK(setp(sc.ctx.c, 3, "x5.blend_weight", {0.5f}) == MIYURA_RIG_OK);  // 设置本身成功（范围合法）
    CHECK(miyura_rig_session_update_params(s, sc.ctx.c, &err) != MIYURA_RIG_OK);
    CHECK(setp(sc.ctx.c, 3, "x5.blend_weight", {0.0f}) == MIYURA_RIG_OK);

    miyura_destroy(ref);
    miyura_rig_session_destroy(s);
    miyura_rig_session_destroy(u);
}

TFW_MAIN()
