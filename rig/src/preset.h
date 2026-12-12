// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 4.4 预设。JSON 格式（schema_version = 1），未知字段一律报错：
// {
//   "schema_version": 1,
//   "presets": [ {
//       "name": "skirt",                       // 必填，非空，文件内唯一
//       "note": "...",                         // 可选
//       "label": "...",                        // 可选：界面显示名；缺省时界面回落 name
//       "chain": {                             // 必填，且下列 8 项全部必填
//           "gravity": >=0, "stiffness": >=0, "air_resistance": [0,1], "wetness": [0,1],
//           "wind_coeff": >=0, "chain_friction": >=0,
//           "move_cancel": -1 或 [0,1], "collision_mode": 0|1|2,
//           // 高级可选字段（缺省 = 旧行为；导出只写非缺省值）：
//           "directional_force_dir": [x, y, z] 有限（链父变换局部方向，宿主轴系；构建时轴映射并单位化；全 0 = 无方向力），
//           "compute_mode": 0|1|2（0 AUTO）, "first_pass_priority": 0|1（缺省 1），
//           "retention_k": 整数 0..256（只在构建选项 profile_version = 2 时写入核心，档案 2 须 >= 1） },
//       "nodes": {                             // 必填；下列 9 条曲线全部必填（见下）
//           "collision_radius": >=0, "weight": >=1e-6 (位模式 0x358637bd),
//           "inertia_cancel": [0,1],
//           "hinge_min": [曲线, 曲线], "hinge_max": [曲线, 曲线]   // 两个铰链轴，逐点要求 min <= max，有限
//           "directional_force_mag": 有限, "directional_force_scale": >=0,
//           // X1 逐节点倍乘（旧写法，仍接受，可选，默认常数 1，值域 [+0, 1000]，等价于 extensions.x1；
//           // 与 extensions.x1 同时给出报 CODE_EXT_CONFLICT）：
//           "stiffness_scale", "damping_scale", "gravity_scale" },
//       "extensions": {                        // 可选：键名取自扩展注册表（"x1"…）
//           "x1": { "stiffness_scale": 曲线, "damping_scale": 曲线, "gravity_scale": 曲线 }  // 各项可选
//       },                                     // 未知键 / 未接入扩展 / 实例级字段均报错（带 JSON 路径）
//       "wind": { "seed": 整数 0..2^64-1, "frequency": >=0, "amplitude": >=0, "sync": [0,1] },  // 可选，四项齐全
//       // 铰链曲率缩放（可选，数据化；缺省 = 不缩放，铰链半宽取曲线值）。每节半宽 w = 两轴 (max-min)/2 的平均：
//       // w <= apply_max_halfwidth 时取 clamp(w * 节长 / ref_length, min_halfwidth, max_halfwidth)，否则保持曲线值；
//       // 被缩放节的半宽合计 < chain_min_total 时按合计比例放大（单节封顶 node_cap）。
//       // short_chain（可选）：节点数 <= max_nodes 的链，第 1 节半宽 first、其余 rest，不再按曲率缩放。
//       // curl_protect（可选）：静止折角 >= min_angle 的关节，半宽 = clamp(ratio * 折角, min_halfwidth, max_halfwidth)。
//       "hinge_curvature": { "ref_length": >0, "apply_max_halfwidth": >0, "min_halfwidth": >=0, "max_halfwidth": >= min,
//                            "chain_min_total": >=0, "node_cap": >0,
//                            "short_chain": { "max_nodes": 整数 2..64, "first": >=0, "rest": >=0 },
//                            "curl_protect": { "min_angle": >=0, "ratio": >=0, "min_halfwidth": >=0, "max_halfwidth": >= min } },
//       // 径向非对称铰链（可选，裙摆保形）：同预设的链根相对“环中心”（同预设链根的平均位置）的水平外法线，被定为链根标架的
//       // 局部 +Y 轴，故第二个铰链角 theta1 的正向 = 向外、负向 = 向内。以下为相对静止角的限位（弧度，>= 0）：
//       // theta1 in [-inward, +outward]，theta0（切向）in [-tangent, +tangent]。
//       "hinge_radial": { "inward": >=0, "outward": >=0, "tangent": >=0 },
//       // X1 逐节点刚度曲线（可选）：k_i = k_root*(1-u)^3.5 + k_mid + k_curl*smoothstep(curl_lo, curl_hi, theta_i^0)
//       // ref_seg_length（可选，米，>= 0，默认 0 = 关闭，导出只写非零值）：链均骨长 L_mean > ref_seg_length 时
//       // r = ref/L_mean, s_L = max(0.10, r*r)；k_root、k_mid 乘 s_L，k_curl 乘 r（只降不升）。
//       "stiffness_profile": { "k_root": >=0, "k_mid": >=0, "k_curl": >=0, "curl_lo": >=0, "curl_hi": > curl_lo, "ref_seg_length": >=0 },
//       // 节点碰撞外扩余量（可选，米，>= 0，默认 0）：先外扩再做静止间隙截断
//       "collision_margin": >=0
//   } ]
// }
// 曲线 = 数字（常数）或 {"keys": [[t, v], ...]}：2..64 个点，t 严格升序且在 [0,1]；
// 每个 v 都按字段的取值范围校验（线性插值不会越出两端点之间，采样结果另外夹回该区间）。
// 整数字段必须是整数词法（"1.0" 与 "1e0" 都不接受）。
#pragma once
#include <string>
#include <string_view>
#include <vector>

#include "curve.h"
#include "errors.h"
#include "json.h"
#include "wind.h"

namespace miyura_rig {

enum CurveId : uint32_t {
    CURVE_COLLISION_RADIUS = 0,
    CURVE_WEIGHT = 1,
    CURVE_INERTIA_CANCEL = 2,
    CURVE_HINGE_MIN_0 = 3,
    CURVE_HINGE_MIN_1 = 4,
    CURVE_HINGE_MAX_0 = 5,
    CURVE_HINGE_MAX_1 = 6,
    CURVE_DIRECTIONAL_FORCE_MAG = 7,
    CURVE_DIRECTIONAL_FORCE_SCALE = 8,
    CURVE_COUNT = 9,
};

struct ChainParams {
    float gravity = 0.0f;
    float stiffness = 0.0f;
    float air_resistance = 0.0f;
    float wetness = 0.0f;
    float wind_coeff = 0.0f;
    float chain_friction = 0.0f;
    float move_cancel = 0.0f;
    uint32_t collision_mode = 0;
    // 高级可选字段（缺省 = 旧行为）
    float df_dir[3] = {0.0f, 0.0f, 0.0f};
    uint32_t compute_mode = 0;
    uint32_t first_pass_priority = 1;
    uint32_t retention_k = 0;
};

// 扩展字段值（逐节点曲线 / 逐链标量或向量 / 实例级设置）。present = false 表示未给出，取中性值。
struct ExtFieldValue {
    bool present = false;
    Curve curve;            // 逐节点字段
    float v[4] = {};        // 逐链 / 实例级字段的分量
};
constexpr uint32_t kMaxExt = 12;  // 扩展编号 1..12，下标 = 编号 - 1（X11、X12）

struct PresetExt {
    bool present = false;                 // 预设里给出了该扩展的对象
    std::vector<ExtFieldValue> fields;    // 与注册表字段表同序同长（present 时）
};

// 铰链曲率缩放参数（数据化，字段含义见文件头注释）
struct HingeShortChain {
    bool present = false;
    uint32_t max_nodes = 0;
    float first = 0.0f, rest = 0.0f;
};
struct HingeCurlProtect {
    bool present = false;
    float min_angle = 0.26f;
    float ratio = 0.11f;
    float min_halfwidth = 0.04f, max_halfwidth = 0.22f;
};
struct HingeCurvature {
    bool present = false;
    float ref_length = 0.05f;
    float apply_max_halfwidth = 0.45f;
    float min_halfwidth = 0.14f, max_halfwidth = 0.28f;
    float chain_min_total = 1.0f, node_cap = 0.6f;
    HingeShortChain short_chain;
    HingeCurlProtect curl_protect;
};
// 径向非对称铰链（裙摆保形）
struct HingeRadial {
    bool present = false;
    float inward = 0.0f, outward = 0.0f, tangent = 0.0f;
};
// X1 逐节点刚度曲线
struct StiffnessProfile {
    bool present = false;
    float k_root = 0.0f, k_mid = 0.05f, k_curl = 0.0f;
    float curl_lo = 0.26f, curl_hi = 0.49f;
    float ref_seg_length = 0.0f;  // 0 = 不按骨段长度缩放
};

struct Preset {
    std::string name;
    std::string note;
    std::string label;      // 可选界面显示名；空 = 界面回落 name
    ChainParams chain;
    Curve curves[CURVE_COUNT];
    bool has_wind = false;
    WindParams wind;
    HingeCurvature hinge_curvature;
    HingeRadial hinge_radial;
    StiffnessProfile stiffness_profile;
    float collision_margin = 0.0f;  // 节点半径外扩（米，>= 0）
    bool auto_orient_ref = false;   // 同预设链闭环自动五点朝向参考（默认关）
    bool auto_root_exit = true;     // 0 = 本预设链不自动置 ROOT_EXIT（默认 1 = 照常）
    bool build_hinge_yield = true;  // 0 = 构建位 1024 不按位或到本预设链（默认 1 = 照常）
    PresetExt ext[kMaxExt];
};

struct PresetSet {
    std::vector<Preset> presets;
    int32_t find(const std::string& name) const;  // 找不到 -1
};

constexpr size_t kMaxPresets = 1024;
constexpr float kMinWeight = 0x1.0c6f7ap-20f;  // 位模式 0x358637bd

bool load_preset_set(const json::Value& doc, PresetSet& out, Error& err);

// ---- 预设编辑与导出（实现追加在 preset.cpp 尾部）----
// 参数名 = 参数元数据名（"gravity"、"hinge_min[0]"、"wind.seed"、"x5.blend_weight"）。校验与载入 JSON 同一套取值范围；
// 失败时 err.code 取载入时的同名错误码，err.path 为 "/presets/<下标>/<段>/<字段>"。成功才改动 p。
constexpr uint32_t kParamFlagNonConstCurve = 1u;  // 读出：曲线非常数，值取自 t = 0
constexpr uint32_t kParamFlagUnset = 2u;          // 读出：预设里未给出（扩展字段 / 湍流块），值为中性值
constexpr uint32_t kParamFlagLossy = 4u;          // 读出：值无法用 float 精确表示（湍流种子 > 2^24）
constexpr uint32_t kMaxExactSeed = 1u << 24;
bool preset_set_param(Preset& p, size_t preset_index, std::string_view name, const float* values, uint32_t count, Error& err);
// cap 不足：返回 false 且 err.code = CODE_LIMIT_EXCEEDED，*count 仍给出分量数
bool preset_get_param(const Preset& p, size_t preset_index, std::string_view name, float* out, uint32_t cap,
                      uint32_t* count, uint32_t* flags, Error& err);
// 导出为 schema_version 1 的紧凑 JSON：字段顺序固定，浮点按能逐位往返的最短十进制，整数字段按整数写。
void export_preset_set(const PresetSet& set, std::string& out);

}  // namespace miyura_rig
