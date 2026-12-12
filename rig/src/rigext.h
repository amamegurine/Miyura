// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 扩展注册表（rigext）。每个扩展一个 rigext_xN.cpp，向编译期注册表登记一个 ExtDesc：
// 编号与版本、预设 / 实例级字段表、参数元数据行（由字段表生成）、预设库热字段表条目（由字段表生成）、
// 非中性判定、参数块组装函数、热字段重写函数、贡献骨骼枚举、核心 field_code 局部码到字段的映射。
// 本库不实现任何扩展的物理，只负责“从链与预设组装参数块、实例级设置、热更新”。语义与取值一律以*.md 为准。
// 未接入的扩展（wired = false）在注册表里占位：预设里出现它的键报 CODE_EXT_NOT_IMPLEMENTED，不进入参数元数据表。
// 接入一个扩展的步骤（供 X2–X10 的实现者照做）：
//   1. 在 rigext_xN.cpp 把 kExtXN 的 wired 改为 true，填 fields[]（名称、种类、分量数、范围、中性值、元数据文字）；
//   2. 实现 non_neutral（读 ExtBuildCtx 的逐链预设值 / 实例级设置）、assemble（输出完整参数块字节，小端无填充）；
//      启用后块的拓扑字段（计数等）必须只由模型拓扑 + 启用集合决定，不得随预设数值变化——否则热更新会被核心拒收；
//   3. 实现 hot_rewrite(dst, dst_bytes, src, src_bytes, commit)：校验拓扑字段（规格的“扩展拓扑投影”）逐字节相同，
//      commit = true 时只覆盖热字段；零堆分配；
//   4. 有骨骼贡献（X4 的 bone_id_a/b、X5 的 reference_bone_id）时实现 contributed_bones，返回骨架骨骼下标，
//      builder 会并入碰撞骨表（升序去重），assemble 里用 ctx.bone_id(骨架骨骼下标) 取得写入块的核心骨骼 id；
//   5. field_of_local 把核心 field_code 的低 16 位映射回 fields[] 下标（块级返回 -1），用于错误定位。
#pragma once
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "errors.h"
#include "geom.h"
#include "preset.h"

namespace miyura_rig {

struct ModelState;
struct BuiltModel;
struct ExtBuildCtx;

enum class ExtFieldKind : uint8_t {
    NodeCurve = 0,   // 逐节点曲线（预设里写曲线，按链节点数采样）
    ChainValue = 1,  // 逐链标量 / 向量（预设里写数字或数组）
    Instance = 2,    // 实例级（只能经 miyura_rig_set_extension_param 设置，不得出现在预设里）
};

struct ExtFieldDesc {
    const char* name;        // 预设 JSON 键 / 参数元数据名 / 登记字段名
    ExtFieldKind kind;
    uint32_t comps;          // 分量数（NodeCurve 恒为 1）
    bool is_integer;         // 值必须是整数（实例级迭代次数等）
    bool has_lo, has_hi;
    float lo, hi;            // 闭区间
    bool reject_neg_zero;    // 拒收 -0.0f
    float neutral[4];        // 中性值（每分量）
    uint32_t tier;           // MIYURA_RIG_PARAM_TIER_*
    uint32_t ui_order;       // 界面组内排序
    bool s8a_listed;         // 是否登记在预设库可用热字段表（单元素浮点标量模板）
    const char* unit;        // 单位 / 含义说明（UTF-8）
};

struct ExtDesc {
    uint32_t id;
    uint32_t version;
    const char* key;         // 预设里 extensions 下的键名："x1"…
    const char* title;
    bool wired;              // false = 占位，尚未接入
    const ExtFieldDesc* fields;
    uint32_t field_count;
    bool legacy_nodes_alias; // 字段也接受写在预设 nodes 下（X1 的旧写法），与 extensions 两处同时给出报错

    // 以下函数指针仅在 wired 时非空
    bool (*non_neutral)(const ExtBuildCtx& c);
    // 组装完整参数块。启用（非中性或显式启用）后才会被调用。
    bool (*assemble)(const ExtBuildCtx& c, std::vector<uint8_t>& out, Error& err);
    // 热更新：校验 dst（会话持有的块）与 src（新构建的块）的拓扑字段一致；commit = true 时把 src 的热字段写入 dst。
    // 返回 false = 拓扑不一致。零堆分配。
    bool (*hot_rewrite)(uint8_t* dst, uint32_t dst_bytes, const uint8_t* src, uint32_t src_bytes, bool commit);
    // 可空。追加本扩展引用的骨架骨骼下标（可有重复，builder 去重）。
    void (*contributed_bones)(const ExtBuildCtx& c, std::vector<uint32_t>& out);
    // 核心 field_code 低 16 位 -> fields[] 下标；块级 / 未知返回 -1
    int32_t (*field_of_local)(uint32_t local);
    // 本库支持的最高版本（0 = 只支持 version）；.miyura 读入接受 version..max_version
    uint32_t max_version = 0;
    // 可空：按组装出的参数块决定本次构建的版本（X4：keep_count > 0 为 2，否则 1）；空 = version
    uint32_t (*block_version)(const uint8_t* bytes, size_t n) = nullptr;
    bool accepts_version(uint32_t v) const { return v >= version && v <= (max_version > version ? max_version : version); }
};

struct ExtRegistry {
    const ExtDesc* const* items;  // 编号升序
    uint32_t count;
    const ExtDesc* find_id(uint32_t id) const;
    const ExtDesc* find_key(std::string_view key) const;
};

// X1..X12 的描述（X11、X12 接入）
extern const ExtDesc kExtX1, kExtX2, kExtX3, kExtX4, kExtX5, kExtX6, kExtX7, kExtX8, kExtX9, kExtX10, kExtX11, kExtX12;
const ExtRegistry& default_registry();

// ------------------------------------------------------------------ 实例级设置与显式启用（ModelState 持有）
struct ExtInstanceSettings {
    bool enable[kMaxExt] = {};                 // 显式启用（4.11 启用规则 (b)）
    std::vector<ExtFieldValue> fields[kMaxExt];  // 实例级字段值（下标同 ExtDesc::fields，只有 Instance 种类有意义）
};

// 设置 / 读取实例级字段。成功返回 true；失败填 err（CODE_NOT_FOUND / CODE_EXT_NOT_IMPLEMENTED / CODE_TYPE_MISMATCH /
// CODE_OUT_OF_RANGE）。读取未设置的字段得到中性值。
bool ext_set_instance_field(ExtInstanceSettings& s, const ExtRegistry& reg, uint32_t ext_id, std::string_view name,
                            const float* values, uint32_t count, Error& err);
bool ext_get_instance_field(const ExtInstanceSettings& s, const ExtRegistry& reg, uint32_t ext_id,
                            std::string_view name, float* out, uint32_t cap, uint32_t* count, Error& err);
bool ext_set_enabled(ExtInstanceSettings& s, const ExtRegistry& reg, uint32_t ext_id, bool enabled, Error& err);

// ------------------------------------------------------------------ 构建上下文（builder 传给注册表函数）
struct ExtChainInfo {
    uint32_t model_chain = 0;
    uint32_t src_chain = 0;
    uint32_t node_count = 0;          // 含根节点
    const Preset* preset = nullptr;   // 生效预设
    std::vector<float> seg;           // 节点 j 到 j+1 的静止骨长（node_count - 1 项）
    // 静止姿态
    std::vector<Vec3f> rest_pos;      // 节点 0..N-1 的世界位置
    Mat parent_rest{};                // 本链 M_parent 的静止值（外部父骨静止矩阵或上游链节点帧）
    const ChainRest* rest = nullptr;  // compute_chain_rest 结果（t_local、base_rot、frames 等），仅在 build_model 期间有效
    std::vector<float> node_radius;   // 节点碰撞半径（含宿主覆盖与预设外扩，同写入核心的值）
    bool has_radial = false;          // 链根标架局部 +Y 为径向外法线（hinge_radial 预设）
    bool has_terminal = false;        // 本链核心描述 has_terminal_bone（X12 TERMINAL_BONE 要求）
    // [T6] 构建期自动配置写入的逐链字段（下标 = 扩展编号 - 1，同注册表字段表）。预设里显式给出该扩展对象时以预设为准，忽略这里。
    std::vector<ExtFieldValue> auto_fields[kMaxExt];
};

struct ExtBuildCtx {
    const ModelState* st = nullptr;
    const ExtRegistry* reg = nullptr;
    const ExtInstanceSettings* inst = nullptr;
    bool by_arc = false;                       // 曲线按静止弧长采样（BUILD_SAMPLE_BY_ARC_LENGTH）
    uint32_t build_flags = 0;                  // 本次构建位（MIYURA_RIG_BUILD_*）
    std::vector<ExtChainInfo> chains;          // 按模型链序
    uint32_t total_nonroot = 0;                // T = Σ(N_c - 1)
    std::vector<ExtFieldValue> auto_inst[kMaxExt];  // [T6] 构建期自动配置的实例级字段；用户经 set_extension_param 设置过的字段优先
    // C3 稳定域钳位对 X1 倍乘的改写（逐节点；model_chain、节点序号 1..N-1）。非空即令 X1 启用，assemble 时覆盖对应元素。
    struct X1Override {
        uint32_t model_chain, node;
        float scale_k, scale_d;
    };
    std::vector<X1Override> x1_override;
    const std::vector<uint32_t>* collision_bones = nullptr;  // 最终碰撞骨表（骨架骨骼下标，升序）；contributed_bones 阶段为空

    // 骨架骨骼下标 -> 核心骨骼 id（在碰撞骨表里的位置）。不在表里返回 0xFFFFFFFF。
    uint32_t bone_id(uint32_t skeleton_bone) const;
    // 逐链预设里 ext 的字段值；未给出返回 nullptr
    const ExtFieldValue* chain_field(uint32_t model_chain, const ExtDesc& ext, uint32_t field_idx) const;
    // 实例级字段：未设置时填中性值并返回 false
    bool instance_field(const ExtDesc& ext, uint32_t field_idx, float out[4]) const;
    // 把预设里的逐节点曲线按本链节点数采样（out 长 node_count，含根）。字段未给出时填中性值。
    bool sample_node_field(uint32_t model_chain, const ExtDesc& ext, uint32_t field_idx, float* out, Error& err) const;
};

// 链 model_chain 的 X1 逐节点刚度 / 阻尼倍乘（与 assemble 同一来源，未叠加 x1_override）；out_k / out_d 长 node_count，下标 0 = 1.0。
bool x1_chain_scales(const ExtBuildCtx& c, uint32_t model_chain, float* out_k, float* out_d, Error& err);

// 判定启用集合（编号升序）：显式启用，或 non_neutral。只返回 wired 的扩展。
void ext_enabled_set(const ExtBuildCtx& c, std::vector<const ExtDesc*>& out);

// 由注册表生成预设库的“支持的扩展及其热字段表”（只含 wired 且字段 s8a_listed 的扩展）
struct ExtensionTable;
void make_extension_table(const ExtRegistry& reg, ExtensionTable& out);

// 判定一条曲线是否处处等于 v（用于非中性判定）
bool curve_all_equal(const Curve& c, float v);
// 有链开了 X4 geom_keep（预设或自动值）
bool x4_any_geom_keep(const ExtBuildCtx& c);
// 链 model_chain 开了 X4 geom_keep
bool x4_chain_geom_keep(const ExtBuildCtx& c, uint32_t model_chain);
// hinge_radial -> X7 第 2 版径向换算：预设未显式配置 X7、本链未开 X4 geom_keep 的径向链写自动值
// （a0 = tangent、a1_neg = inward、a1_pos = outward、soft_margin = 0.15、中心 = 静止角）；返回写入链数
uint32_t x7_auto_radial(ExtBuildCtx& ec);
// 链 model_chain 是否列入 X7 第 2 版的链列表（GEOM_KEEP 只与同链 X7 v2 互斥）；以及本次 X7 是否写第 2 版
bool x7_chain_listed(const ExtBuildCtx& c, uint32_t model_chain);
bool x7_writes_v2(const ExtBuildCtx& c);

}  // namespace miyura_rig
