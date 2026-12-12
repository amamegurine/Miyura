// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 4.4 参数元数据表：每个原生参数一条（名称、所属、类型、范围、中性默认值、显示层级、界面分组与排序、单位说明）。
// 显示层级的初版划分：日常调参最常用的 5 个为 basic —— stiffness、gravity、air_resistance、
// wind_coeff、collision_radius；其余全部 advanced。中性默认值 = 套用后不产生额外效果，不是推荐取值。
#include <cstring>
#include <string>
#include <string_view>

#include "rigext.h"
#include "miyura_rig/miyura_rig.h"

namespace {

struct ParamRow {
    const char* name;
    uint32_t scope, type, tier, ui_group, ui_order, curve_id, flags;
    float min_v, max_v, def;
    const char* unit;
};

constexpr uint32_t HMIN = MIYURA_RIG_PARAM_FLAG_HAS_MIN, HMAX = MIYURA_RIG_PARAM_FLAG_HAS_MAX;
constexpr uint32_t CH = MIYURA_RIG_PARAM_SCOPE_CHAIN, ND = MIYURA_RIG_PARAM_SCOPE_NODE_CURVE,
                   WD = MIYURA_RIG_PARAM_SCOPE_WIND;
constexpr uint32_t F = MIYURA_RIG_PARAM_TYPE_FLOAT, E = MIYURA_RIG_PARAM_TYPE_ENUM, U64 = MIYURA_RIG_PARAM_TYPE_UINT64;
constexpr uint32_t B = MIYURA_RIG_PARAM_TIER_BASIC, A = MIYURA_RIG_PARAM_TIER_ADVANCED;
constexpr uint32_t NC = MIYURA_RIG_PARAM_CURVE_NONE;
constexpr float PI_F = 3.14159274f;

// 界面分组：0 运动  1 风  2 碰撞  3 形状与质量  4 铰链限位  5 方向力  6 湍流  7 扩展
// 扩展参数行（scope = EXTENSION）不在本表：由扩展注册表（rigext.h）按已接入扩展的字段表生成并接在本表之后；
// 未接入的扩展（X2–X10 暂时）不出现。扩展行的 MiyuraRigParamInfo.reserved0 = 扩展编号。
const char* const kGroups[] = {"motion", "wind", "collision", "shape", "hinge_limits", "directional_force",
                               "turbulence", "extensions"};

const ParamRow kRows[] = {
    {"stiffness", CH, F, B, 0, 0, NC, HMIN, 0.0f, 0.0f, 0.0f, "链刚度，>= 0；0 = 无刚度回复"},
    {"gravity", CH, F, B, 0, 1, NC, HMIN, 0.0f, 0.0f, 0.0f, "重力标量，>= 0，按核心的参考帧单位；0 = 无重力"},
    {"air_resistance", CH, F, B, 0, 2, NC, HMIN | HMAX, 0.0f, 1.0f, 0.0f, "空气阻力保持系数，[0,1]；阻尼为 1-此值，数值越大阻尼越小（常用 0.85-0.95，<0.5 会过阻尼反向抖动）"},
    {"wetness", CH, F, A, 0, 3, NC, HMIN | HMAX, 0.0f, 1.0f, 0.0f, "湿度系数，[0,1]"},
    {"move_cancel", CH, F, A, 0, 4, NC, HMIN | HMAX | MIYURA_RIG_PARAM_FLAG_SENTINEL_MINUS_ONE, 0.0f, 1.0f, 0.0f,
     "移动抵消，[0,1]；-1 = 停用静态值、改取每帧覆盖值"},
    {"chain_friction", CH, F, A, 2, 0, NC, HMIN, 0.0f, 0.0f, 0.0f, "链碰撞摩擦，>= 0"},
    {"collision_mode", CH, E, A, 2, 1, NC, HMIN | HMAX, 0.0f, 2.0f, 0.0f,
     "0 仅点碰撞；1 线段碰撞从节点 2 起；2 线段碰撞从节点 1 起"},
    {"wind_coeff", CH, F, B, 1, 0, NC, HMIN, 0.0f, 0.0f, 0.0f, "受风系数，>= 0；0 = 不受风"},
    {"collision_radius", ND, F, B, 3, 0, MIYURA_RIG_CURVE_COLLISION_RADIUS, HMIN, 0.0f, 0.0f, 0.0f, "节点碰撞半径（米），>= 0"},
    {"weight", ND, F, A, 3, 1, MIYURA_RIG_CURVE_WEIGHT, HMIN, 1e-6f, 0.0f, 1.0f, "质量权重，>= 1e-6；1 = 标称"},
    {"inertia_cancel", ND, F, A, 3, 2, MIYURA_RIG_CURVE_INERTIA_CANCEL, HMIN | HMAX, 0.0f, 1.0f, 0.0f, "惯性抵消，[0,1]"},
    {"hinge_min[0]", ND, F, A, 4, 0, MIYURA_RIG_CURVE_HINGE_MIN_0, 0, 0.0f, 0.0f, -PI_F, "铰链角 0（绕 Y）下限（弧度）；-pi = 不限"},
    {"hinge_max[0]", ND, F, A, 4, 1, MIYURA_RIG_CURVE_HINGE_MAX_0, 0, 0.0f, 0.0f, PI_F, "铰链角 0（绕 Y）上限（弧度）；pi = 不限"},
    {"hinge_min[1]", ND, F, A, 4, 2, MIYURA_RIG_CURVE_HINGE_MIN_1, 0, 0.0f, 0.0f, -PI_F, "铰链角 1（绕 Z）下限（弧度）；-pi = 不限"},
    {"hinge_max[1]", ND, F, A, 4, 3, MIYURA_RIG_CURVE_HINGE_MAX_1, 0, 0.0f, 0.0f, PI_F, "铰链角 1（绕 Z）上限（弧度）；pi = 不限"},
    {"directional_force_mag", ND, F, A, 5, 0, MIYURA_RIG_CURVE_DIRECTIONAL_FORCE_MAG, 0, 0.0f, 0.0f, 0.0f, "方向力幅值；0 = 无"},
    {"directional_force_scale", ND, F, A, 5, 1, MIYURA_RIG_CURVE_DIRECTIONAL_FORCE_SCALE, HMIN, 0.0f, 0.0f, 1.0f,
     "方向力倍乘因子，>= 0；1 = 不缩放"},
    {"wind.seed", WD, U64, A, 6, 0, NC, HMIN, 0.0f, 0.0f, 0.0f, "湍流噪声种子（整数）"},
    {"wind.frequency", WD, F, A, 6, 1, NC, HMIN, 0.0f, 0.0f, 0.0f, "每帧前进的噪声格点数，>= 0"},
    {"wind.amplitude", WD, F, A, 6, 2, NC, HMIN, 0.0f, 0.0f, 0.0f, "湍流幅度，>= 0；0 = 只用基础风"},
    {"wind.sync", WD, F, A, 6, 3, NC, HMIN | HMAX, 0.0f, 1.0f, 1.0f, "各链相位相关程度，[0,1]；1 = 全部同相"},
};
constexpr uint32_t kRowCount = static_cast<uint32_t>(sizeof(kRows) / sizeof(kRows[0]));

// 扩展行：按注册表顺序、已接入扩展的字段顺序展开
uint32_t ext_row_count() {
    const miyura_rig::ExtRegistry& reg = miyura_rig::default_registry();
    uint32_t n = 0;
    for (uint32_t i = 0; i < reg.count; ++i)
        if (reg.items[i]->wired) n += reg.items[i]->field_count;
    return n;
}

bool ext_row(uint32_t k, const miyura_rig::ExtDesc*& d, const miyura_rig::ExtFieldDesc*& f) {
    const miyura_rig::ExtRegistry& reg = miyura_rig::default_registry();
    for (uint32_t i = 0; i < reg.count; ++i) {
        if (!reg.items[i]->wired) continue;
        if (k < reg.items[i]->field_count) {
            d = reg.items[i];
            f = &reg.items[i]->fields[k];
            return true;
        }
        k -= reg.items[i]->field_count;
    }
    return false;
}

#include "param_labels_zh.inc"

// 中文显示名；表里缺项时回落参数名（tests/test_rig_preset_edit.cpp 检查不会缺项）
const char* label_zh(const std::string& full_name) {
    for (const LabelZh& l : kLabelsZh)
        if (full_name == l.name) return l.zh;
    return nullptr;
}

MiyuraRigStatus put_text(const char* s, char* buf, size_t cap, size_t* needed) {
    if (!needed) return MIYURA_RIG_ERR_NULL_POINTER;
    size_t n = std::strlen(s);
    *needed = n;
    if (!buf || cap < n + 1) return MIYURA_RIG_ERR_BUFFER_TOO_SMALL;
    std::memcpy(buf, s, n + 1);
    return MIYURA_RIG_OK;
}

}  // namespace

extern "C" {

uint32_t miyura_rig_param_count(void) { return kRowCount + ext_row_count(); }

MiyuraRigStatus miyura_rig_get_param_info(uint32_t index, MiyuraRigParamInfo* out) {
    if (!out) return MIYURA_RIG_ERR_NULL_POINTER;
    if (out->struct_size < sizeof(MiyuraRigParamInfo)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    if (index >= kRowCount) {
        const miyura_rig::ExtDesc* d = nullptr;
        const miyura_rig::ExtFieldDesc* f = nullptr;
        if (!ext_row(index - kRowCount, d, f)) return MIYURA_RIG_ERR_INVALID_ARGUMENT;
        out->scope = MIYURA_RIG_PARAM_SCOPE_EXTENSION;
        out->type = MIYURA_RIG_PARAM_TYPE_FLOAT;
        out->tier = f->tier;
        out->ui_group = 7;
        out->ui_order = d->id * 100u + f->ui_order;
        out->curve_id = NC;
        out->flags = (f->has_lo ? HMIN : 0u) | (f->has_hi ? HMAX : 0u) |
                     (f->kind == miyura_rig::ExtFieldKind::Instance ? MIYURA_RIG_PARAM_FLAG_INSTANCE : 0u);
        out->min_value = f->lo;
        out->max_value = f->hi;
        out->default_value = f->neutral[0];
        out->reserved0 = d->id;
        return MIYURA_RIG_OK;
    }
    const ParamRow& r = kRows[index];
    out->scope = r.scope;
    out->type = r.type;
    out->tier = r.tier;
    out->ui_group = r.ui_group;
    out->ui_order = r.ui_order;
    out->curve_id = r.scope == MIYURA_RIG_PARAM_SCOPE_NODE_CURVE ? r.curve_id : NC;
    out->flags = r.flags;
    out->min_value = r.min_v;
    out->max_value = r.max_v;
    out->default_value = r.def;
    out->reserved0 = 0;
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_get_param_text(uint32_t index, uint32_t field, char* buf, size_t buf_cap, size_t* needed) {
    if (!needed) return MIYURA_RIG_ERR_NULL_POINTER;
    if (index >= kRowCount) {
        const miyura_rig::ExtDesc* d = nullptr;
        const miyura_rig::ExtFieldDesc* f = nullptr;
        if (!ext_row(index - kRowCount, d, f)) return MIYURA_RIG_ERR_INVALID_ARGUMENT;
        switch (field) {
            // 扩展参数名带扩展键前缀（"x5.blend_weight"），避免跨扩展重名（X2/X9 iteration_count）及与宿主自有属性重名；
            // 预设 JSON（extensions.x5.blend_weight）与 S8A 预设库热字段表仍用规格字段名
            case MIYURA_RIG_PARAM_TEXT_NAME: return put_text((std::string(d->key) + "." + f->name).c_str(), buf, buf_cap, needed);
            case MIYURA_RIG_PARAM_TEXT_UNIT: return put_text(f->unit, buf, buf_cap, needed);
            case MIYURA_RIG_PARAM_TEXT_UI_GROUP: return put_text(kGroups[7], buf, buf_cap, needed);
            case MIYURA_RIG_PARAM_TEXT_LABEL_ZH: {
                const std::string full = std::string(d->key) + "." + f->name;
                const char* zh = label_zh(full);
                return put_text(zh ? zh : full.c_str(), buf, buf_cap, needed);
            }
            case MIYURA_RIG_PARAM_TEXT_GROUP_LABEL_ZH: return put_text(kExtGroupsZh[d->id - 1], buf, buf_cap, needed);
            default: return MIYURA_RIG_ERR_INVALID_ARGUMENT;
        }
    }
    const ParamRow& r = kRows[index];
    switch (field) {
        case MIYURA_RIG_PARAM_TEXT_NAME: return put_text(r.name, buf, buf_cap, needed);
        case MIYURA_RIG_PARAM_TEXT_UNIT: return put_text(r.unit, buf, buf_cap, needed);
        case MIYURA_RIG_PARAM_TEXT_UI_GROUP: return put_text(kGroups[r.ui_group], buf, buf_cap, needed);
        case MIYURA_RIG_PARAM_TEXT_LABEL_ZH: {
            const char* zh = label_zh(r.name);
            return put_text(zh ? zh : r.name, buf, buf_cap, needed);
        }
        case MIYURA_RIG_PARAM_TEXT_GROUP_LABEL_ZH: return put_text(kGroupsZh[r.ui_group], buf, buf_cap, needed);
        default: return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    }
}

}  // extern "C"
