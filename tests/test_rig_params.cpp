// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// miyura_rig 参数元数据表：完整性、层级划分、范围与中性默认值、界面分组与排序、文本查询。
#include <cmath>
#include <cstring>
#include <map>
#include <set>
#include <string>
#include <utility>

#include "rigext.h"
#include "miyura_rig/miyura_rig.h"
#include "tfw.h"

namespace {

std::string text(uint32_t i, uint32_t field) {
    size_t n = 0;
    MiyuraRigStatus s = miyura_rig_get_param_text(i, field, nullptr, 0, &n);
    CHECK(s == MIYURA_RIG_ERR_BUFFER_TOO_SMALL);
    std::string out(n + 1, '\0');
    CHECK(miyura_rig_get_param_text(i, field, &out[0], out.size(), &n) == MIYURA_RIG_OK);
    out.resize(n);
    return out;
}

MiyuraRigParamInfo info(uint32_t i) {
    MiyuraRigParamInfo p;
    std::memset(&p, 0, sizeof p);
    p.struct_size = sizeof p;
    CHECK(miyura_rig_get_param_info(i, &p) == MIYURA_RIG_OK);
    return p;
}

}  // namespace

TEST(table_covers_every_native_parameter) {
    const uint32_t n = miyura_rig_param_count();
    CHECK(n > 0);
    std::set<std::string> names;
    for (uint32_t i = 0; i < n; ++i) names.insert(text(i, MIYURA_RIG_PARAM_TEXT_NAME));
    CHECK(names.size() == n);  // 名称唯一
    // 预设 JSON 里的每个原生参数（链级 8 项、逐节点 9 条曲线、湍流 4 项）
    const char* want[] = {"gravity", "stiffness", "air_resistance", "wetness", "wind_coeff", "chain_friction", "move_cancel",
                          "collision_mode", "collision_radius", "weight", "inertia_cancel", "hinge_min[0]", "hinge_min[1]",
                          "hinge_max[0]", "hinge_max[1]", "directional_force_mag", "directional_force_scale", "wind.seed",
                          "wind.frequency", "wind.amplitude", "wind.sync"};
    for (const char* w : want) CHECK(names.count(w) == 1);
    // 扩展参数由注册表生成：每个已接入扩展的每个字段一行，名字带扩展键前缀 "<key>.<field>"
    const miyura_rig::ExtRegistry& reg = miyura_rig::default_registry();
    size_t ext_rows = 0;
    for (uint32_t i = 0; i < reg.count; ++i) {
        const miyura_rig::ExtDesc& d = *reg.items[i];
        for (uint32_t k = 0; k < d.field_count; ++k) {
            const std::string full = std::string(d.key) + "." + d.fields[k].name;
            CHECK(names.count(full) == (d.wired ? 1u : 0u));  // 未接入的扩展不出现
            if (d.wired) ++ext_rows;
        }
    }
    CHECK(n == sizeof want / sizeof want[0] + ext_rows);
}

TEST(tiers_ranges_defaults_and_ui_layout) {
    const uint32_t n = miyura_rig_param_count();
    const miyura_rig::ExtRegistry& reg = miyura_rig::default_registry();
    uint32_t basic = 0;
    std::set<std::string> basic_names;
    std::map<uint32_t, std::string> group_name;
    std::set<std::pair<uint32_t, uint32_t>> slots;
    for (uint32_t i = 0; i < n; ++i) {
        MiyuraRigParamInfo p = info(i);
        std::string nm = text(i, MIYURA_RIG_PARAM_TEXT_NAME);
        CHECK(!nm.empty() && !text(i, MIYURA_RIG_PARAM_TEXT_UNIT).empty());
        CHECK(p.tier == MIYURA_RIG_PARAM_TIER_BASIC || p.tier == MIYURA_RIG_PARAM_TIER_ADVANCED);
        if (p.tier == MIYURA_RIG_PARAM_TIER_BASIC) {
            ++basic;
            basic_names.insert(nm);
        }
        CHECK(p.scope <= MIYURA_RIG_PARAM_SCOPE_EXTENSION && p.type <= MIYURA_RIG_PARAM_TYPE_UINT64);
        // 中性默认值落在声明的范围内
        if (p.flags & MIYURA_RIG_PARAM_FLAG_HAS_MIN) CHECK(p.default_value >= p.min_value);
        if (p.flags & MIYURA_RIG_PARAM_FLAG_HAS_MAX) CHECK(p.default_value <= p.max_value);
        CHECK(std::isfinite(p.default_value));
        // 曲线编号只对逐节点曲线有效
        if (p.scope == MIYURA_RIG_PARAM_SCOPE_NODE_CURVE) CHECK(p.curve_id < MIYURA_RIG_CURVE_COUNT);
        else CHECK(p.curve_id == MIYURA_RIG_PARAM_CURVE_NONE);
        // 扩展参数（按注册表推导：名字 "<key>.<field>" 对应已接入扩展的字段；不带 PENDING 标志；
        // reserved0 = 扩展编号；层级 / 范围 / 默认值取字段描述里的值）
        if (p.scope == MIYURA_RIG_PARAM_SCOPE_EXTENSION) {
            const miyura_rig::ExtDesc* ed = nullptr;
            const miyura_rig::ExtFieldDesc* ef = nullptr;
            for (uint32_t xi = 0; xi < reg.count && !ef; ++xi) {
                const miyura_rig::ExtDesc& d = *reg.items[xi];
                if (!d.wired) continue;
                for (uint32_t k = 0; k < d.field_count; ++k)
                    if (nm == std::string(d.key) + "." + d.fields[k].name) {
                        ed = &d;
                        ef = &d.fields[k];
                        break;
                    }
            }
            CHECK(ef != nullptr);
            if (ef) {
                CHECK(!(p.flags & MIYURA_RIG_PARAM_FLAG_PENDING_EXTENSION) && p.reserved0 == ed->id &&
                      p.tier == ef->tier && p.default_value == ef->neutral[0]);
                CHECK(((p.flags & MIYURA_RIG_PARAM_FLAG_HAS_MIN) != 0) == ef->has_lo &&
                      ((p.flags & MIYURA_RIG_PARAM_FLAG_HAS_MAX) != 0) == ef->has_hi && p.min_value == ef->lo &&
                      p.max_value == ef->hi);
            }
        } else {
            CHECK(p.reserved0 == 0u);
        }
        // 同一界面分组序号对应同一个分组名；(分组, 组内序) 不重复
        std::string g = text(i, MIYURA_RIG_PARAM_TEXT_UI_GROUP);
        auto it = group_name.find(p.ui_group);
        if (it == group_name.end()) group_name[p.ui_group] = g;
        else CHECK(it->second == g);
        CHECK(slots.insert({p.ui_group, p.ui_order}).second);
    }
    // 初版层级：日常调参最常用的 3 至 6 个为 basic
    CHECK(basic >= 3 && basic <= 6);
    CHECK((basic_names == std::set<std::string>{"stiffness", "gravity", "air_resistance", "wind_coeff", "collision_radius"}));
    // 与预设校验一致的范围
    for (uint32_t i = 0; i < n; ++i) {
        std::string nm = text(i, MIYURA_RIG_PARAM_TEXT_NAME);
        MiyuraRigParamInfo p = info(i);
        if (nm == "air_resistance" || nm == "wetness" || nm == "inertia_cancel")
            CHECK((p.flags & 3u) == 3u && p.min_value == 0.0f && p.max_value == 1.0f);
        if (nm == "weight") CHECK(p.min_value == 1e-6f && p.default_value == 1.0f);
        if (nm == "move_cancel") CHECK(p.flags & MIYURA_RIG_PARAM_FLAG_SENTINEL_MINUS_ONE);
        if (nm == "collision_mode") CHECK(p.type == MIYURA_RIG_PARAM_TYPE_ENUM && p.min_value == 0.0f && p.max_value == 2.0f);
        if (nm == "wind.seed") CHECK(p.type == MIYURA_RIG_PARAM_TYPE_UINT64 && p.scope == MIYURA_RIG_PARAM_SCOPE_WIND);
    }
}

TEST(queries_validate_arguments) {
    MiyuraRigParamInfo p;
    std::memset(&p, 0, sizeof p);
    CHECK(miyura_rig_get_param_info(0, &p) == MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);
    p.struct_size = sizeof p;
    CHECK(miyura_rig_get_param_info(9999, &p) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK(miyura_rig_get_param_info(0, nullptr) == MIYURA_RIG_ERR_NULL_POINTER);
    size_t n = 0;
    char buf[4];
    CHECK(miyura_rig_get_param_text(0, MIYURA_RIG_PARAM_TEXT_NAME, buf, sizeof buf, &n) == MIYURA_RIG_ERR_BUFFER_TOO_SMALL && n >= sizeof buf);
    CHECK(miyura_rig_get_param_text(0, 99, buf, sizeof buf, &n) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK(miyura_rig_get_param_text(9999, MIYURA_RIG_PARAM_TEXT_NAME, buf, sizeof buf, &n) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK(miyura_rig_get_param_text(0, MIYURA_RIG_PARAM_TEXT_NAME, buf, sizeof buf, nullptr) == MIYURA_RIG_ERR_NULL_POINTER);
}

TFW_MAIN()
