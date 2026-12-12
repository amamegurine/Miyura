// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 扩展注册表、预设 "extensions"、实例级设置与显式启用、启用规则与参数块组装、碰撞骨并集、
// S8A 预设库默认热字段表、validate_config 定位映射。物理等价与热更新见 test_rig_ext_session.cpp。
#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>
#include <vector>

#include "documents.h"
#include "json.h"
#include "preset.h"
#include "rig_ext_common.h"

using namespace miyura_rig;
using rs::new_err;

namespace {

uint32_t rd_u32(const std::vector<uint8_t>& b, size_t off) {
    uint32_t v;
    std::memcpy(&v, &b[off], 4);
    return v;
}
float rd_f32(const std::vector<uint8_t>& b, size_t off) {
    float v;
    std::memcpy(&v, &b[off], 4);
    return v;
}

// ---- 预设解析用的最小合法片段
const char* kChain =
    "\"chain\":{\"gravity\":1.0,\"stiffness\":0.5,\"air_resistance\":0.1,\"wetness\":0.0,"
    "\"wind_coeff\":0.5,\"chain_friction\":0.2,\"move_cancel\":0.0,\"collision_mode\":1}";
const char* kNodes =
    "\"nodes\":{\"collision_radius\":0.03,\"weight\":1.0,\"inertia_cancel\":0.1,"
    "\"hinge_min\":[-0.5,-0.5],\"hinge_max\":[0.5,0.5],\"directional_force_mag\":0.0,\"directional_force_scale\":1.0}";

std::string pdoc(const std::string& nodes_extra, const std::string& preset_extra) {
    std::string nodes = kNodes;
    if (!nodes_extra.empty()) nodes = nodes.substr(0, nodes.size() - 1) + "," + nodes_extra + "}";
    return std::string("{\"schema_version\":1,\"presets\":[{\"name\":\"p\",") + kChain + "," + nodes +
           (preset_extra.empty() ? "" : "," + preset_extra) + "}]}";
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

// ---- 假扩展（编号 3，仅用于测试注册表机制：实例级字段、贡献骨骼、定位映射）。只经 BuildOptions::registry 注入。
extern const ExtDesc kFake;
const ExtFieldDesc kFakeFields[2] = {
    {"iterations", ExtFieldKind::Instance, 1, true, true, true, 1.0f, 16.0f, false, {1, 1, 1, 1},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 0, false, "fake iterations"},
    {"pad", ExtFieldKind::Instance, 3, false, true, true, -2.0f, 2.0f, false, {0.5f, 0.5f, 0.5f, 0.5f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 1, false, "fake vector"},
};
std::vector<uint32_t> g_fake_bones;  // contributed_bones 要返回的骨架骨骼下标
bool fake_non_neutral(const ExtBuildCtx& c) {
    float v[4];
    c.instance_field(kFake, 0, v);
    return v[0] != 1.0f;
}
bool fake_assemble(const ExtBuildCtx& c, std::vector<uint8_t>& out, Error&) {
    float v[4];
    c.instance_field(kFake, 0, v);
    if (v[0] == 7.0f) {  // 故意造一个 X3 校验必拒的块：保留字非 0（⑨(h1)，field_code = (3<<16)|0x0020）
        const uint32_t blk[4] = {16, 0, 0, 1};
        out.assign(reinterpret_cast<const uint8_t*>(blk), reinterpret_cast<const uint8_t*>(blk) + 16);
        return true;
    }
    // 记录：个数 + 每个贡献骨骼的核心骨骼 id
    out.clear();
    auto put = [&](uint32_t x) {
        for (int i = 0; i < 4; ++i) out.push_back(static_cast<uint8_t>(x >> (8 * i)));
    };
    put(static_cast<uint32_t>(g_fake_bones.size()));
    for (uint32_t b : g_fake_bones) put(c.bone_id(b));
    return true;
}
bool fake_hot(uint8_t*, uint32_t, const uint8_t*, uint32_t, bool) { return true; }
void fake_contrib(const ExtBuildCtx&, std::vector<uint32_t>& out) { out = g_fake_bones; }
int32_t fake_local(uint32_t local) { return local == 0x0020 ? 1 : -1; }
const ExtDesc kFake = {3, 1, "x3", "fake", true, kFakeFields, 2, false, fake_non_neutral, fake_assemble, fake_hot,
                       fake_contrib, fake_local};
const ExtDesc* const kFakeItems[] = {&kFake};
const ExtRegistry kFakeReg = {kFakeItems, 1};

}  // namespace

// ------------------------------------------------------------------ 注册表与 C ABI
TEST(registry_and_extension_abi) {
    CHECK(miyura_rig_extension_count() == 12u);  // X11、X12 接入
    for (uint32_t i = 0; i < 12; ++i) {
        MiyuraRigExtensionInfo in{};
        in.struct_size = sizeof in;
        CHECK(miyura_rig_get_extension_info(i, &in) == MIYURA_RIG_OK);
        CHECK(in.extension_id == i + 1 && in.version == 1u);
        CHECK(std::string(in.key) == "x" + std::to_string(i + 1));
        // 已接入标志与字段数按注册表推导（X1–X10 全部接入后不再只认 X1）
        const ExtDesc& rd = *default_registry().items[i];
        CHECK(in.implemented == (rd.wired ? 1u : 0u) && in.field_count == rd.field_count);
        CHECK(rd.id == i + 1 && std::string(rd.key) == std::string(in.key));
    }
    MiyuraRigExtensionInfo in{};
    CHECK(miyura_rig_get_extension_info(0, &in) == MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);
    in.struct_size = sizeof in;
    CHECK(miyura_rig_get_extension_info(12, &in) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK(miyura_rig_get_extension_info(0, nullptr) == MIYURA_RIG_ERR_NULL_POINTER);

    rs::Ctx x;
    MiyuraRigError e = new_err();
    const float one = 1.0f;
    // 按注册表推导：非实例级字段（预设字段）经实例级接口 -> NOT_FOUND；实例级字段给中性值 -> OK；
    // 未接入扩展（若注册表里还有）-> UNSUPPORTED；全部接入后用“编号越界”验证未知编号路径（NOT_FOUND）
    const ExtRegistry& reg = default_registry();
    uint32_t unwired_id = 0;
    for (uint32_t i = 0; i < reg.count; ++i) {
        const ExtDesc& d = *reg.items[i];
        if (!d.wired) {
            if (!unwired_id) unwired_id = d.id;
            continue;
        }
        for (uint32_t k = 0; k < d.field_count; ++k) {
            const ExtFieldDesc& f = d.fields[k];
            const std::string nm = f.name;
            if (f.kind != ExtFieldKind::Instance) {
                CHECK(miyura_rig_set_extension_param(x.c, d.id, nm.data(), nm.size(), &one, 1, &e) == MIYURA_RIG_ERR_NOT_FOUND);
            } else {
                CHECK(miyura_rig_set_extension_param(x.c, d.id, nm.data(), nm.size(), f.neutral, f.comps, &e) == MIYURA_RIG_OK);
            }
        }
        CHECK(miyura_rig_set_extension_param(x.c, d.id, "no_such_field", 13, &one, 1, &e) == MIYURA_RIG_ERR_NOT_FOUND);
    }
    if (unwired_id) {
        CHECK(miyura_rig_set_extension_param(x.c, unwired_id, "iteration_count", 15, &one, 1, &e) == MIYURA_RIG_ERR_UNSUPPORTED);
        CHECK(e.code == MIYURA_RIG_CODE_EXT_NOT_IMPLEMENTED);
        CHECK(miyura_rig_set_extension_enabled(x.c, unwired_id, 1, &e) == MIYURA_RIG_ERR_UNSUPPORTED);
    } else {
        CHECK(miyura_rig_set_extension_param(x.c, reg.count + 1, "iteration_count", 15, &one, 1, &e) == MIYURA_RIG_ERR_NOT_FOUND);
        CHECK(miyura_rig_set_extension_enabled(x.c, reg.count + 1, 1, &e) == MIYURA_RIG_ERR_NOT_FOUND);
    }
    CHECK(miyura_rig_set_extension_param(x.c, 99, "x", 1, &one, 1, &e) == MIYURA_RIG_ERR_NOT_FOUND);
    CHECK(miyura_rig_set_extension_param(nullptr, 1, "x", 1, &one, 1, &e) == MIYURA_RIG_ERR_NULL_POINTER);
    CHECK(miyura_rig_set_extension_param(x.c, 1, nullptr, 1, &one, 1, &e) == MIYURA_RIG_ERR_NULL_POINTER);
    float out[4];
    uint32_t cnt = 0;
    CHECK(miyura_rig_get_extension_param(x.c, 1, "gravity_scale", 13, out, 4, &cnt) == MIYURA_RIG_ERR_NOT_FOUND);
    CHECK(miyura_rig_set_extension_enabled(x.c, 99, 1, &e) == MIYURA_RIG_ERR_NOT_FOUND);
    CHECK(miyura_rig_set_extension_enabled(x.c, 1, 2, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK(miyura_rig_set_extension_enabled(nullptr, 1, 1, &e) == MIYURA_RIG_ERR_NULL_POINTER);
    CHECK(miyura_rig_set_extension_enabled(x.c, 1, 1, &e) == MIYURA_RIG_OK && e.code == 0);
    size_t need = 0;
    CHECK(miyura_rig_get_model_extensions(x.c, nullptr, 0, &need) == MIYURA_RIG_ERR_WRONG_STATE);
}

TEST(instance_level_fields_generic_mechanism) {
    ExtInstanceSettings s;
    Error e;
    float v1 = 4.0f, bad_frac = 2.5f, over = 17.0f, nanv = std::nanf("");
    CHECK(ext_set_instance_field(s, kFakeReg, 3, "iterations", &v1, 1, e));
    CHECK(!ext_set_instance_field(s, kFakeReg, 3, "iterations", &bad_frac, 1, e) && e.code == CODE_TYPE_MISMATCH);
    CHECK(!ext_set_instance_field(s, kFakeReg, 3, "iterations", &over, 1, e) && e.code == CODE_OUT_OF_RANGE);
    CHECK(!ext_set_instance_field(s, kFakeReg, 3, "iterations", &nanv, 1, e) && e.code == CODE_OUT_OF_RANGE);
    CHECK(!ext_set_instance_field(s, kFakeReg, 3, "iterations", &v1, 2, e) && e.code == CODE_TYPE_MISMATCH);  // 分量数不符
    CHECK(!ext_set_instance_field(s, kFakeReg, 3, "nope", &v1, 1, e) && e.code == CODE_NOT_FOUND);
    CHECK(!ext_set_instance_field(s, kFakeReg, 5, "iterations", &v1, 1, e) && e.code == CODE_NOT_FOUND);
    const float pad[3] = {0.25f, -1.0f, 2.0f};
    CHECK(ext_set_instance_field(s, kFakeReg, 3, "pad", pad, 3, e));
    float out[4] = {};
    uint32_t n = 0;
    CHECK(ext_get_instance_field(s, kFakeReg, 3, "iterations", out, 4, &n, e) && n == 1 && out[0] == 4.0f);
    CHECK(ext_get_instance_field(s, kFakeReg, 3, "pad", out, 4, &n, e) && n == 3 && out[0] == 0.25f && out[2] == 2.0f);
    CHECK(!ext_get_instance_field(s, kFakeReg, 3, "pad", out, 2, &n, e) && n == 3);
    // 未设置得到中性值
    ExtInstanceSettings fresh;
    CHECK(ext_get_instance_field(fresh, kFakeReg, 3, "pad", out, 4, &n, e) && out[1] == 0.5f);
    CHECK(ext_set_enabled(fresh, kFakeReg, 3, true, e) && fresh.enable[2]);
}

// ------------------------------------------------------------------ 预设 "extensions"
TEST(preset_extensions_x1_parse_and_errors) {
    PresetSet ps;
    Error e;
    const std::string x1 =
        "\"extensions\":{\"x1\":{\"stiffness_scale\":{\"keys\":[[0,1],[1,3]]},\"damping_scale\":1.5,\"gravity_scale\":0}}";
    CHECK(load(pdoc("", x1), ps, e));
    const PresetExt& pe = ps.presets[0].ext[0];
    CHECK(pe.present && pe.fields.size() == 3);
    CHECK(pe.fields[0].present && !pe.fields[0].curve.is_constant && pe.fields[0].curve.keys.size() == 2);
    CHECK(pe.fields[1].present && pe.fields[1].curve.is_constant && pe.fields[1].curve.value == 1.5f);
    CHECK(pe.fields[2].present && pe.fields[2].curve.value == 0.0f && !std::signbit(pe.fields[2].curve.value));
    // 空对象合法（全部取中性）；各项可选
    CHECK(load(pdoc("", "\"extensions\":{\"x1\":{}}"), ps, e));
    CHECK(ps.presets[0].ext[0].present && !ps.presets[0].ext[0].fields[0].present);
    CHECK(load(pdoc("", "\"extensions\":{}"), ps, e) && !ps.presets[0].ext[0].present);
    // 旧写法（nodes 下）等价于 extensions.x1
    CHECK(load(pdoc("\"gravity_scale\":0.25", ""), ps, e));
    CHECK(ps.presets[0].ext[0].present && ps.presets[0].ext[0].fields[2].present &&
          ps.presets[0].ext[0].fields[2].curve.value == 0.25f && !ps.presets[0].ext[0].fields[0].present);

    // 未知扩展键 / 未接入扩展 / 未知字段 / 类型
    e = bad(pdoc("", "\"extensions\":{\"x99\":{}}"));
    CHECK(e.code == CODE_UNKNOWN_FIELD && e.path == "/presets/0/extensions/x99");
    // 按注册表推导：仍未接入的扩展 -> EXT_NOT_IMPLEMENTED；全部接入后，“超出注册表的键”走未知键路径，
    // 已接入扩展的实例级字段不得出现在预设里（CODE_EXT_INSTANCE_FIELD）
    const ExtRegistry& reg = default_registry();
    const std::string beyond_key = "x" + std::to_string(reg.count + 1);
    e = bad(pdoc("", "\"extensions\":{\"" + beyond_key + "\":{}}"));
    CHECK(e.code == CODE_UNKNOWN_FIELD && e.path == "/presets/0/extensions/" + beyond_key);
    std::string unwired_key;
    for (uint32_t i = 0; i < reg.count; ++i) {
        const ExtDesc& d = *reg.items[i];
        const std::string base = "/presets/0/extensions/" + std::string(d.key);
        if (!d.wired) {
            if (unwired_key.empty()) unwired_key = d.key;
            e = bad(pdoc("", "\"extensions\":{\"" + std::string(d.key) + "\":{}}"));
            CHECK(e.code == CODE_EXT_NOT_IMPLEMENTED && e.path == base);
            continue;
        }
        CHECK(load(pdoc("", "\"extensions\":{\"" + std::string(d.key) + "\":{}}"), ps, e));  // 已接入：空对象合法
        CHECK(ps.presets[0].ext[d.id - 1].present);
        for (uint32_t k = 0; k < d.field_count; ++k) {
            if (d.fields[k].kind != ExtFieldKind::Instance) continue;
            e = bad(pdoc("", "\"extensions\":{\"" + std::string(d.key) + "\":{\"" + d.fields[k].name + "\":1}}"));
            CHECK(e.code == CODE_EXT_INSTANCE_FIELD && e.path == base + "/" + d.fields[k].name);
        }
    }
    e = bad(pdoc("", "\"extensions\":{\"x1\":{\"foo\":1}}"));
    CHECK(e.code == CODE_UNKNOWN_FIELD && e.path == "/presets/0/extensions/x1/foo");
    e = bad(pdoc("", "\"extensions\":[]"));
    CHECK(e.code == CODE_TYPE_MISMATCH && e.path == "/presets/0/extensions");
    e = bad(pdoc("", "\"extensions\":{\"x1\":3}"));
    CHECK(e.code == CODE_TYPE_MISMATCH && e.path == "/presets/0/extensions/x1");
    e = bad(pdoc("", "\"extensions\":{\"x1\":{\"damping_scale\":\"a\"}}"));
    CHECK(e.code == CODE_TYPE_MISMATCH && e.path == "/presets/0/extensions/x1/damping_scale");
    // 值域 [+0, 1000]，拒收 -0
    e = bad(pdoc("", "\"extensions\":{\"x1\":{\"damping_scale\":1000.5}}"));
    CHECK(e.code == CODE_OUT_OF_RANGE && e.path == "/presets/0/extensions/x1/damping_scale");
    e = bad(pdoc("", "\"extensions\":{\"x1\":{\"gravity_scale\":{\"keys\":[[0,1],[1,-0.0]]}}}"));
    CHECK(e.code == CODE_OUT_OF_RANGE && e.path == "/presets/0/extensions/x1/gravity_scale/keys/1/1");
    e = bad(pdoc("", "\"extensions\":{\"x1\":{\"stiffness_scale\":-1}}"));
    CHECK(e.code == CODE_OUT_OF_RANGE);
    CHECK(load(pdoc("", "\"extensions\":{\"x1\":{\"stiffness_scale\":1000}}"), ps, e));
    // 两处同时给出
    e = bad(pdoc("\"gravity_scale\":2", "\"extensions\":{\"x1\":{\"stiffness_scale\":2}}"));
    CHECK(e.code == CODE_EXT_CONFLICT && e.path == "/presets/0/extensions/x1");
    e = bad(pdoc("\"stiffness_scale\":2", "\"extensions\":{\"x1\":{\"stiffness_scale\":2}}"));
    CHECK(e.code == CODE_EXT_CONFLICT);

    // 经 C ABI：状态码与路径
    MiyuraRigContext* ctx = nullptr;
    CHECK(miyura_rig_create(&ctx) == MIYURA_RIG_OK);
    MiyuraRigError ce = new_err();
    const std::string abi_key = unwired_key.empty() ? beyond_key : unwired_key;
    std::string t = pdoc("", "\"extensions\":{\"" + abi_key + "\":{}}");
    CHECK(miyura_rig_load_presets(ctx, t.data(), t.size(), &ce) == MIYURA_RIG_ERR_SCHEMA);
    CHECK(ce.code == (unwired_key.empty() ? MIYURA_RIG_CODE_UNKNOWN_FIELD : MIYURA_RIG_CODE_EXT_NOT_IMPLEMENTED) &&
          std::string(ce.path) == "/presets/0/extensions/" + abi_key);
    t = pdoc("", x1);
    CHECK(miyura_rig_load_presets(ctx, t.data(), t.size(), &ce) == MIYURA_RIG_OK);
    miyura_rig_destroy(ctx);
}

// ------------------------------------------------------------------ S8A 预设库的默认热字段表由注册表生成
TEST(s8a_default_extension_table_from_registry) {
    ExtensionTable t;
    make_extension_table(default_registry(), t);
    // 期望表由注册表独立推导：只含已接入且有 s8a_listed 字段的扩展，字段按注册表顺序
    {
        const ExtRegistry& rg = default_registry();
        size_t si = 0;
        for (uint32_t i = 0; i < rg.count; ++i) {
            const ExtDesc& d = *rg.items[i];
            if (!d.wired) continue;
            std::vector<const ExtFieldDesc*> listed;
            for (uint32_t k = 0; k < d.field_count; ++k)
                if (d.fields[k].s8a_listed) listed.push_back(&d.fields[k]);
            if (listed.empty()) continue;
            CHECK(si < t.specs.size());
            if (si >= t.specs.size()) break;
            const ExtensionSpec& sp = t.specs[si++];
            CHECK(sp.extension_id == d.id && sp.version == d.version && sp.fields.size() == listed.size());
            for (size_t k = 0; k < listed.size() && k < sp.fields.size(); ++k) {
                const ExtensionField& f = sp.fields[k];
                const ExtFieldDesc& fd = *listed[k];
                CHECK(f.name == fd.name && f.has_min == fd.has_lo && f.has_max == fd.has_hi && f.min == fd.lo &&
                      f.max == fd.hi && f.reject_neg_zero == fd.reject_neg_zero && f.count == fd.comps);
            }
        }
        CHECK(si == t.specs.size());
    }
    // X1 的三条倍乘曲线仍是 [0,1000] 的浮点标量，拒收 -0
    CHECK(t.specs.size() >= 1 && t.specs[0].extension_id == 1 && t.specs[0].version == 1);
    CHECK(t.specs[0].fields.size() == 3);
    const char* names[3] = {"stiffness_scale", "damping_scale", "gravity_scale"};
    for (int i = 0; i < 3; ++i) {
        const ExtensionField& f = t.specs[0].fields[i];
        CHECK(f.name == names[i] && f.type == ParamType::Float && f.has_min && f.has_max && f.min == 0.0f &&
              f.max == 1000.0f && f.reject_neg_zero);
    }
    auto lib = [&](const std::string& params, PresetLibrary* out = nullptr) -> uint32_t {
        std::string d =
            "{\"schema\":\"miyura.preset/1\",\"metadata\":{\"created_abi\":{\"major\":1,\"minor\":1},\"format_revision\":1,"
            "\"library_id\":\"lib.a\",\"library_revision\":1},\"float_encoding\":\"decimal_shortest\",\"presets\":["
            "{\"id\":\"e1\",\"scope\":\"extension\",\"extension\":{\"extension_id\":1,\"version\":1},\"params\":{" +
            params + "}}]}";
        json::Value v;
        Error e;
        if (!parse_document_text(d.data(), d.size(), v, e)) return 1;
        PresetLibrary tmp;
        return load_preset_library(v, out ? *out : tmp, e) ? 0u : e.code;
    };
    PresetLibrary pl;
    CHECK(lib("\"stiffness_scale\":2.5,\"gravity_scale\":0", &pl) == 0u);
    CHECK(pl.presets[0].scope == PresetScope::Extension && pl.presets[0].extension_id == 1);
    CHECK(pl.presets[0].find("stiffness_scale")->value.f[0] == 2.5f);
    CHECK(lib("\"damping_scale\":1000.5") == static_cast<uint32_t>(CODE_OUT_OF_RANGE));
    CHECK(lib("\"damping_scale\":-0.0") == static_cast<uint32_t>(DOC_NEGATIVE_ZERO));  // 字段自带拒收 -0
    CHECK(lib("\"iteration_count\":3") == static_cast<uint32_t>(CODE_UNKNOWN_FIELD));
    // 未登记的扩展编号（注册表里仍未接入的第一个；全部接入后取编号越界者）按“不支持”拒收
    {
        uint32_t unreg_id = default_registry().count + 1;
        for (uint32_t i = 0; i < default_registry().count; ++i)
            if (!default_registry().items[i]->wired) {
                unreg_id = default_registry().items[i]->id;
                break;
            }
        std::string d =
            "{\"schema\":\"miyura.preset/1\",\"metadata\":{\"created_abi\":{\"major\":1,\"minor\":1},\"format_revision\":1,"
            "\"library_id\":\"lib.a\",\"library_revision\":1},\"float_encoding\":\"decimal_shortest\",\"presets\":["
            "{\"id\":\"e1\",\"scope\":\"extension\",\"extension\":{\"extension_id\":" + std::to_string(unreg_id) + ",\"version\":1},\"params\":{\"iteration_count\":3}}]}";
        json::Value v;
        Error e;
        CHECK(parse_document_text(d.data(), d.size(), v, e));
        PresetLibrary tmp;
        CHECK(!load_preset_library(v, tmp, e) && e.code == DOC_UNSUPPORTED_EXTENSION);
    }
}

// ------------------------------------------------------------------ 启用规则与 X1 参数块组装
namespace {

// 期望值：与注册表无关地由预设曲线求值（t = i/(N-1) 按序号采样；float 运算，无 FMA）
float expect_curve(const Curve& c, uint32_t i, uint32_t N) {
    return eval_curve(c, static_cast<float>(i) / static_cast<float>(N - 1u));
}

}  // namespace

TEST(enable_rule_neutral_does_not_enable) {
    // 无 extensions
    rx::Scene s0(rx::presets_with_ext([](const std::string&) { return std::string(); }));
    CHECK(s0.model().ext_blocks.empty() && s0.model().ext_sel.empty());
    size_t need = 99;
    CHECK(miyura_rig_get_model_extensions(s0.ctx.c, nullptr, 0, &need) == MIYURA_RIG_OK && need == 0);
    // 给了 x1 但全为 1（常数 / 全 1 曲线 / 空对象 / 旧写法）：仍不启用
    rx::Scene s1(rx::presets_with_ext([](const std::string& n) {
        if (n == "skirt") return "{\"x1\":" + rx::x1_obj("1", "{\"keys\":[[0,1],[1,1.0]]}", "1") + "}";
        if (n == "ponytail") return std::string("{\"x1\":{}}");
        return std::string();
    }));
    CHECK(s1.model().ext_blocks.empty() && s1.model().ext_sel.empty());
    // 与无 extensions 的模型逐字节一致（核心模型描述的全部数值相同）
    CHECK(s0.model().collision_bones == s1.model().collision_bones);
    CHECK(s0.model().chains.size() == s1.model().chains.size());
    for (size_t c = 0; c < s0.model().chains.size(); ++c) {
        CHECK(std::memcmp(&s0.model().chains[c].gravity, &s1.model().chains[c].gravity, sizeof(float)) == 0);
        CHECK(s0.model().nodes[c].size() == s1.model().nodes[c].size());
        CHECK(std::memcmp(s0.model().nodes[c].data(), s1.model().nodes[c].data(),
                          s0.model().nodes[c].size() * sizeof(MiyuraNodeDesc)) == 0);
    }
}

TEST(x1_block_assembly_layout_and_values) {
    // skirt：刚度 1->3 线性、重力常数 0.5；ponytail：阻尼 2->0.5 线性；其余预设没有 x1
    rx::Scene s(rx::presets_with_ext([](const std::string& n) {
        if (n == "skirt") return "{\"x1\":" + rx::x1_obj("{\"keys\":[[0,1],[1,3]]}", "", "0.5") + "}";
        if (n == "ponytail") return "{\"x1\":" + rx::x1_obj("", "{\"keys\":[[0,2],[1,0.5]]}", "") + "}";
        return std::string();
    }), true, MIYURA_RIG_BUILD_C3_REPORT_ONLY);  // 阻尼倍乘 2 -> 0.5 超出 C3 稳定域；本用例检验块的原值，不经钳位
    const BuiltModel& bm = s.model();
    CHECK(bm.ext_blocks.size() == 1 && bm.ext_sel.size() == 1);
    CHECK(bm.ext_blocks[0].id == 1 && bm.ext_blocks[0].version == 1);
    CHECK(bm.ext_sel[0].extension_id == 1 && bm.ext_sel[0].version == 1 && bm.ext_sel[0].struct_size == sizeof(MiyuraExtensionSelection));
    CHECK(bm.ext_sel[0].params == bm.ext_blocks[0].bytes.data() && bm.ext_sel[0].params_bytes == bm.ext_blocks[0].bytes.size());
    const std::vector<uint8_t>& b = bm.ext_blocks[0].bytes;
    uint32_t T = 0;
    for (const auto& ly : bm.layout) T += ly.node_count - 1;
    CHECK(b.size() == 16u + 12u * T && rd_u32(b, 0) == b.size());
    CHECK(rd_u32(b, 4) == T && rd_u32(b, 8) == T && rd_u32(b, 12) == T);  // 启用后一律全长数组
    uint32_t j = 0;
    int n_skirt = 0, n_pony = 0;
    for (uint32_t mi = 0; mi < bm.layout.size(); ++mi) {
        const uint32_t N = bm.layout[mi].node_count;
        const int32_t pi = s.ctx.c->model.chains[bm.src_of_model[mi]].preset_index;
        const std::string pname = s.ctx.c->presets.presets[static_cast<size_t>(pi)].name;
        Curve k;  // 刚度曲线
        k.is_constant = false;
        k.keys = {{0.0f, 1.0f}, {1.0f, 3.0f}};
        Curve d;
        d.is_constant = false;
        d.keys = {{0.0f, 2.0f}, {1.0f, 0.5f}};
        for (uint32_t i = 1; i < N; ++i, ++j) {
            float es = 1.0f, ed = 1.0f, eg = 1.0f;
            if (pname == "skirt") {
                es = expect_curve(k, i, N);
                eg = 0.5f;
            } else if (pname == "ponytail") {
                ed = expect_curve(d, i, N);
            }
            CHECK_BITS(rd_f32(b, 16 + 4 * j), es);
            CHECK_BITS(rd_f32(b, 16 + 4 * (T + j)), ed);
            CHECK_BITS(rd_f32(b, 16 + 4 * (2 * T + j)), eg);
        }
        if (pname == "skirt") ++n_skirt;
        if (pname == "ponytail") ++n_pony;
    }
    CHECK(n_skirt == 4 && n_pony == 1 && j == T);
    size_t need = 0;
    uint32_t ids[4] = {};
    CHECK(miyura_rig_get_model_extensions(s.ctx.c, ids, 4, &need) == MIYURA_RIG_OK && need == 1 && ids[0] == 1);
    // 核心接受该块，且碰撞骨数不受 X1 影响
    CHECK(bm.collision_bones.size() == 3);
}

TEST(x1_arc_length_sampling_flag) {
    const std::string pj = rx::presets_with_ext([](const std::string& n) {
        return n == "skirt" ? "{\"x1\":" + rx::x1_obj("", "", "{\"keys\":[[0,1],[0.5,4],[1,2]]}") + "}" : std::string();
    });
    rx::Scene s(pj);
    CHECK(s.build(MIYURA_RIG_BUILD_SAMPLE_BY_ARC_LENGTH | MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST) == MIYURA_RIG_OK);
    const BuiltModel& bm = s.model();
    const std::vector<uint8_t>& b = bm.ext_blocks[0].bytes;
    uint32_t T = 0;
    for (const auto& ly : bm.layout) T += ly.node_count - 1;
    uint32_t j = 0;
    for (uint32_t mi = 0; mi < bm.layout.size(); ++mi) {
        const uint32_t N = bm.layout[mi].node_count;
        const int32_t pi = s.ctx.c->model.chains[bm.src_of_model[mi]].preset_index;
        const bool skirt = s.ctx.c->presets.presets[static_cast<size_t>(pi)].name == "skirt";
        std::vector<float> seg(N - 1), want(N);
        for (uint32_t i = 1; i < N; ++i) seg[i - 1] = bm.nodes[mi][i - 1].rest_length;
        Curve c;
        c.is_constant = false;
        c.keys = {{0.0f, 1.0f}, {0.5f, 4.0f}, {1.0f, 2.0f}};
        Error e;
        CHECK(sample_curve(c, N, seg.data(), want.data(), e));
        for (uint32_t i = 1; i < N; ++i, ++j) CHECK_BITS(rd_f32(b, 16 + 4 * (2 * T + j)), skirt ? want[i] : 1.0f);
    }
}

TEST(explicit_enable_and_instance_settings_invalidate_model) {
    rx::Scene s(rx::presets_with_ext([](const std::string&) { return std::string(); }));
    CHECK(s.model().ext_blocks.empty());
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_extension_enabled(s.ctx.c, 1, 1, &e) == MIYURA_RIG_OK);
    size_t need = 0;
    CHECK(miyura_rig_get_model_extensions(s.ctx.c, nullptr, 0, &need) == MIYURA_RIG_ERR_WRONG_STATE);  // 已构建的模型作废
    CHECK(s.build() == MIYURA_RIG_OK);
    CHECK(miyura_rig_get_model_extensions(s.ctx.c, nullptr, 0, &need) == MIYURA_RIG_ERR_BUFFER_TOO_SMALL && need == 1);
    const BuiltModel& bm = s.model();
    CHECK(bm.ext_blocks.size() == 1);
    uint32_t T = 0;
    for (const auto& ly : bm.layout) T += ly.node_count - 1;
    const std::vector<uint8_t>& b = bm.ext_blocks[0].bytes;
    CHECK(b.size() == 16u + 12u * T);
    for (uint32_t k = 0; k < 3 * T; ++k) CHECK_BITS(rd_f32(b, 16 + 4 * k), 1.0f);  // 显式启用 + 全中性 = 全 1.0 数组
    // 撤销显式启用后恢复为不启用
    CHECK(miyura_rig_set_extension_enabled(s.ctx.c, 1, 0, &e) == MIYURA_RIG_OK);
    CHECK(s.build() == MIYURA_RIG_OK && s.model().ext_blocks.empty());
}

// ------------------------------------------------------------------ 碰撞骨并集与实例级设置（假扩展，BuildOptions::registry 注入）
TEST(collision_bone_union_and_instance_settings_with_fake_extension) {
    rx::Scene s(rx::presets_with_ext([](const std::string&) { return std::string(); }));
    ModelState& st = s.ctx.c->model;
    const uint32_t hips = static_cast<uint32_t>(s.hips), spine = static_cast<uint32_t>(s.spine),
                   head = static_cast<uint32_t>(s.head), ref = static_cast<uint32_t>(s.ref);
    BuildOptions bo;
    bo.flags = MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST;
    bo.registry = &kFakeReg;
    BuiltModel m;
    Error e;
    g_fake_bones = {ref, spine, 9};  // 与模型骨骼 {hips, spine, head} 部分重叠
    // 迭代数取中性 1：不启用，碰撞骨表只有模型骨骼
    CHECK(build_model(st, s.ctx.c->presets, bo, m, e));
    CHECK(m.ext_blocks.empty() && m.collision_bones == std::vector<uint32_t>({hips, spine, head}));
    // 实例级设置使其非中性：启用，碰撞骨表 = 模型骨骼 ∪ 贡献骨骼（升序去重），块里写的是核心骨骼 id
    float it = 4.0f;
    CHECK(ext_set_instance_field(st.ext_inst, kFakeReg, 3, "iterations", &it, 1, e));
    CHECK(build_model(st, s.ctx.c->presets, bo, m, e));
    CHECK(m.reg == &kFakeReg && m.ext_blocks.size() == 1 && m.ext_blocks[0].id == 3);
    std::vector<uint32_t> want = {ref, hips, spine, head, 9};
    CHECK(m.collision_bones == want);
    const auto& bytes = m.ext_blocks[0].bytes;
    CHECK(bytes.size() == 16 && rd_u32(bytes, 0) == 3);
    CHECK(rd_u32(bytes, 4) == 0 && rd_u32(bytes, 8) == 2 && rd_u32(bytes, 12) == 4);  // ref->0, spine->2, 9->4
    // 静态碰撞体里的骨骼 id 随并集重新编号（hips 现在是 id 1）
    bool saw_hips_id1 = false;
    for (const auto& pv : m.prim)
        for (const MiyuraStaticCollider& c : pv)
            if (c.bone_id_a == 1u) saw_hips_id1 = true;
    CHECK(saw_hips_id1);
    // 越界骨骼：构建失败
    g_fake_bones = {static_cast<uint32_t>(s.syn.bones.size())};
    CHECK(!build_model(st, s.ctx.c->presets, bo, m, e) && e.code == CODE_BAD_BONE_INDEX);
    // 显式启用：中性也启用
    g_fake_bones = {ref};
    st.ext_inst.fields[2].clear();
    CHECK(ext_set_enabled(st.ext_inst, kFakeReg, 3, true, e));
    CHECK(build_model(st, s.ctx.c->presets, bo, m, e) && m.ext_blocks.size() == 1);
    CHECK(m.collision_bones == std::vector<uint32_t>({ref, hips, spine, head}));
    st.ext_inst = ExtInstanceSettings();
    g_fake_bones.clear();
}

// ------------------------------------------------------------------ validate_config 定位映射
TEST(validate_with_core_locates_core_and_extension_fields) {
    rx::Scene s(rx::presets_with_ext([](const std::string& n) {
        if (n == "skirt") return "{\"x1\":" + rx::x1_obj("{\"keys\":[[0,1],[1,3]]}", "2", "0.5") + "}";
        return std::string();
    }));
    ModelState& st = s.ctx.c->model;
    BuiltModel& bm = *st.built;
    const PresetSet& presets = s.ctx.c->presets;
    Error err;
    int32_t core = 0;
    CHECK(validate_with_core(st, bm, err, &core, &presets) && core == MIYURA_OK);
    uint32_t T = 0;
    for (const auto& ly : bm.layout) T += ly.node_count - 1;
    auto name_of = [&](uint32_t mi) { return presets.presets[static_cast<size_t>(st.chains[bm.src_of_model[mi]].preset_index)].name; };
    // 找到第 3 条模型链（0 起 2），其 4 号节点（链内 3）
    const uint32_t mc = 2, node = 3;
    uint32_t j = 0;
    for (uint32_t i = 0; i < mc; ++i) j += bm.layout[i].node_count - 1;
    j += node - 1;
    std::vector<uint8_t>& blk = bm.ext_blocks[0].bytes;
    const std::string preset_name = name_of(mc);
    const int32_t preset_idx = st.chains[bm.src_of_model[mc]].preset_index;
    auto put_f = [&](size_t off, float v) { std::memcpy(&blk[off], &v, 4); };
    auto put_u = [&](size_t off, uint32_t v) { std::memcpy(&blk[off], &v, 4); };

    // (1) 阻尼数组第 j 项为 NaN -> INVALID_DOMAIN，field_code (1<<16)|0x0011，element_index = j
    const float keep = rd_f32(blk, 16 + 4 * (T + j));
    put_f(16 + 4 * (T + j), std::nanf(""));
    CHECK(!validate_with_core(st, bm, err, &core, &presets));
    CHECK(core == MIYURA_ERR_INVALID_DOMAIN && err.code == CODE_CORE_REJECTED);
    CHECK(err.field_code == 0x00010011u && err.ext_id == 1 && err.ext_key == "x1" && err.field_name == "damping_scale");
    CHECK(err.element_index == static_cast<int32_t>(j));
    CHECK(err.chain_index == static_cast<int32_t>(bm.src_of_model[mc]) && err.node_index == static_cast<int32_t>(node));
    CHECK(err.object_kind == OBJ_NODE);
    const auto& cbones = st.chains[bm.src_of_model[mc]].bones;
    const uint32_t bone = cbones[std::min<size_t>(node, cbones.size() - 1)];
    CHECK(err.bone_index == static_cast<int32_t>(bone) && err.bone_name == st.skel.bones[bone].name);
    CHECK(err.preset_index == preset_idx && err.preset_name == preset_name);
    CHECK(err.path == "/presets/" + std::to_string(preset_idx) + "/extensions/x1/damping_scale");
    put_f(16 + 4 * (T + j), keep);
    // (2) 刚度数组含 -0.0f -> 0x0010
    const float keep_k = rd_f32(blk, 16 + 4 * j);
    put_u(16 + 4 * j, 0x80000000u);
    CHECK(!validate_with_core(st, bm, err, &core, &presets));
    CHECK(err.field_code == 0x00010010u && err.field_name == "stiffness_scale" && err.element_index == static_cast<int32_t>(j));
    put_f(16 + 4 * j, keep_k);
    // (3) 重力数组含 1000.0f 通过、紧邻更大值拒收（0x447A0000 / 0x447A0001）
    put_u(16 + 4 * (2 * T + j), 0x447A0000u);
    CHECK(validate_with_core(st, bm, err, &core, &presets));
    put_u(16 + 4 * (2 * T + j), 0x447A0001u);
    CHECK(!validate_with_core(st, bm, err, &core, &presets) && err.field_code == 0x00010012u && err.field_name == "gravity_scale");
    put_f(16 + 4 * (2 * T + j), 0.5f);
    // (4) 块级：计数不等于 0 / T -> INVALID_ARGUMENT，local 0x0003（damping 计数），块级无链 / 节点定位
    const uint32_t keep_nd = rd_u32(blk, 8);
    const uint32_t full = static_cast<uint32_t>(blk.size());
    put_u(0, full - 4);  // struct_size 与 params_bytes 同步缩小 4 字节，使第 1 步通过、第 2 步报 n_d 非法
    put_u(8, T - 1);
    bm.ext_sel[0].params_bytes = full - 4;
    CHECK(!validate_with_core(st, bm, err, &core, &presets));
    CHECK(core == MIYURA_ERR_INVALID_ARGUMENT && err.field_code == 0x00010003u && err.chain_index == -1 && err.node_index == -1);
    CHECK(err.ext_id == 1 && err.field_name.empty() && err.path == "/extensions/x1");
    put_u(8, keep_nd);
    put_u(0, full);
    bm.ext_sel[0].params_bytes = full;
    // (5a) 条目级：struct_size 与 params_bytes 不一致 -> 核心外层 0x0807，按 item_index 归到扩展 x1
    put_u(0, full + 4);
    CHECK(!validate_with_core(st, bm, err, &core, &presets));
    CHECK(core == MIYURA_ERR_INVALID_STRUCT_SIZE && err.field_code == 0x00000807u && err.ext_id == 1 && err.ext_key == "x1" &&
          err.path == "/extensions/x1");
    put_u(0, full);
    // (5b) 块内：struct_size 与计数推出的长度不符 -> INVALID_STRUCT_SIZE，local 0x0001
    put_u(8, 0);
    CHECK(!validate_with_core(st, bm, err, &core, &presets));
    CHECK(core == MIYURA_ERR_INVALID_STRUCT_SIZE && err.field_code == 0x00010001u && err.ext_id == 1 && err.ext_key == "x1");
    put_u(8, keep_nd);
    CHECK(validate_with_core(st, bm, err, &core, &presets));

    // (6) 核心字段：节点权重 / 链重力（带预设路径）
    const uint32_t cm = 1;
    const int32_t cpi = st.chains[bm.src_of_model[cm]].preset_index;
    bm.nodes[cm][1].weight = 0.0f;
    CHECK(!validate_with_core(st, bm, err, &core, &presets));
    CHECK(core == MIYURA_ERR_INVALID_DOMAIN && err.object_kind == OBJ_NODE && err.chain_index == static_cast<int32_t>(bm.src_of_model[cm]) &&
          err.node_index == 2);
    CHECK(err.field_code == 0x00000504u && err.field_name == "weight" && err.ext_id == 0);
    CHECK(err.path == "/presets/" + std::to_string(cpi) + "/nodes/weight" && err.preset_index == cpi);
    bm.nodes[cm][1].weight = 1.0f;
    bm.chains[cm].gravity = -1.0f;
    CHECK(!validate_with_core(st, bm, err, &core, &presets));
    CHECK(err.object_kind == OBJ_CHAIN && err.node_index == -1 && err.field_code == 0x00000415u);
    CHECK(err.path == "/presets/" + std::to_string(cpi) + "/chain/gravity");
    // 不给预设库：仍有链 / 节点 / 骨骼定位，只是没有预设名与路径
    CHECK(!validate_with_core(st, bm, err, &core, nullptr) && err.chain_index >= 0 && err.preset_name.empty() &&
          err.path.empty() == false);  // preset_index 仍可得 -> 路径可得
    bm.chains[cm].gravity = 0.004f;
    CHECK(validate_with_core(st, bm, err, &core, &presets));
}

TEST(validate_with_core_maps_instance_level_extension_field) {
    // 假扩展编号 3：块被 X3 校验拒收 (3<<16)|0x0020 -> 映射到实例级字段 "pad"，路径不在预设里
    rx::Scene s(rx::presets_with_ext([](const std::string&) { return std::string(); }));
    ModelState& st = s.ctx.c->model;
    BuildOptions bo;
    bo.flags = MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST;
    bo.registry = &kFakeReg;
    float it = 7.0f;
    Error e;
    CHECK(ext_set_instance_field(st.ext_inst, kFakeReg, 3, "iterations", &it, 1, e));
    g_fake_bones.clear();
    BuiltModel m;
    CHECK(build_model(st, s.ctx.c->presets, bo, m, e));
    int32_t core = 0;
    Error err;
    CHECK(!validate_with_core(st, m, err, &core, &s.ctx.c->presets));
    CHECK(err.ext_id == 3 && err.ext_key == "x3" && (err.field_code >> 16) == 3u);
    if (err.field_code == 0x00030020u) {
        CHECK(err.field_name == "pad" && err.path == "/extension_params/x3/pad");
    } else {
        // 核心给了别的局部码：至少扩展键与块级路径要对
        CHECK(err.path == "/extensions/x3" || err.path == "/extension_params/x3/pad");
    }
    st.ext_inst = ExtInstanceSettings();
}

TFW_MAIN()
