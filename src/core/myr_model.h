// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 内部不可变模型（创建期由 MiyuraModelDesc 校验后拷入实例内存）与模型校验。
#pragma once

#include <cstdint>

#include "core/myr_diag.h"
#include "math/myr_vecmath.h"
#include "miyura/miyura.h"

namespace miyura {

struct NodeRefI {
    uint32_t chain;
    uint32_t node;
    uint8_t is_terminal;
};

// 非根节点静态参数
struct NodeParam {
    float L;        // rest_length
    float r;        // collision_radius
    float w;        // weight
    float eta;      // inertia_cancel
    V3 r_rest;      // rest_local_target
    float f_dir;    // directional_force_mag
    float k_force;  // directional_force_scale
    float hmin[2];
    float hmax[2];
    uint8_t axis;   // rotation_axis_order
    uint8_t orient_enabled;
    uint32_t comp_first;  // Model::companions 下标
    uint32_t comp_count;
    NodeRefI orient[5];   // N, U, D, L, R
    M4 M_ref;
};

// 静态碰撞体
struct ColliderParam {
    uint32_t type;
    uint32_t bone_a, bone_b;
    uint32_t slot_a, slot_b;  // Model::bones 下标（不用的为 0）
    float r;
    V3 a, b;
    uint8_t min_node;         // 仅对本链节点 >= min_node 的点碰撞、骨段 s = (i - 1) >= min_node 的线段碰撞生效；默认 0
    uint8_t ref_flags;        // 位 0 ROOT_EXIT；默认 0
    uint64_t nx;              // 节点排除掩码（位 k 跳过节点 k，位 63 跳过 k >= 63）；默认 0；热参数
};

// ex(k)
inline bool node_excluded(uint64_t nx, uint32_t k) { return ((nx >> (k <= 62u ? k : 63u)) & 1u) != 0u; }
// +：以门限下标 g 判定点碰撞是否跳过该引用
inline bool point_gate_skip(const ColliderParam& cp, uint32_t g) { return cp.min_node > g || node_excluded(cp.nx, g); }
// +：骨段 g → g+1 是否跳过该引用（ROOT_EXIT 例外由调用方先行处理）
inline bool seg_gate_skip(const ColliderParam& cp, uint32_t g) {
    return cp.min_node > g || node_excluded(cp.nx, g) || node_excluded(cp.nx, g + 1u);
}

// 链级静态参数及创建期推导量
struct ChainParam {
    uint8_t has_ext;
    uint8_t collision_mode;
    uint8_t compute_mode;
    uint8_t first_pass;
    uint8_t stage_a_refresh;
    uint8_t has_terminal;
    uint8_t in_group;        // 1 = 分阶段群组管线，0 = 单链顺序管线
    uint8_t zero_inject;      // 1 = 零速度注入（写回平移上一位置并携带下游；首步碰撞推出不注入速度），默认 0
    uint8_t passive_stiff;    // C3：1 = 被动刚度递推与柔度加权反向限幅，默认 0
    uint8_t post_p3_static;   // 1 = P3 之后、阶段 E 之前用既有静态碰撞缓存补做本链点 + 线段静态投影，默认 0
    uint8_t x9_shell_outward; // 1 = 闭合壳体标记（X9 外向防反推 + 活体弦面外向阻挡），默认 0
    uint8_t hinge_yield;      // 1 = 铰链让步（HINGE_YIELD），默认 0；热参数
    uint8_t seg_dimless;      // 1 = 段对胶囊按无量纲判据分支（SEG_CAPSULE_DIMLESS），默认 0；热参数
    uint8_t ground_final;     // 1 = 地面最后写者（GROUND_FINAL_CLAMP），默认 0；热参数
    uint32_t retention_k;     // 档案 2 保留率 k（1..256）；档案 1 恒 0
    NodeRefI parent;        // has_ext == 0 时有效
    uint32_t ext_index;      // has_ext == 1 时为 k(c)
    uint32_t top_chain;      // 父子链族最顶层外部父链 c_top
    uint32_t N;
    int32_t target;
    float r0, L_term;
    V3 t_local, a_base, a_init, u_dir;
    float g, k_stiff, c_wind, mu, r_air, r_wet, move_cancel;
    uint32_t prim_first, prim_count;  // Model::colliders 下标
    uint32_t sec_first, sec_count;
    uint32_t node_first;     // 节点 i（1..N-1）在 Model::nodes 中位于 node_first + i - 1
    uint32_t flat;           // 扁平节点数组中节点 0 的下标
    int32_t terminal_index;  // 未启用为 -1
};

struct Model {
    uint32_t M = 0;
    uint32_t M_ext = 0;
    uint32_t total_nodes = 0;
    uint32_t total_terminals = 0;
    uint32_t total_nonroot = 0;
    uint32_t total_colliders = 0;
    uint32_t total_companions = 0;
    uint32_t n_bones = 0;
    bool group_mode_enabled = false;
    bool any_group_chain = false;
    ChainParam* chains = nullptr;
    NodeParam* nodes = nullptr;
    ColliderParam* colliders = nullptr;
    NodeRefI* companions = nullptr;   // is_terminal 恒 0
    uint32_t* bones = nullptr;        // 升序去重的活动碰撞骨骼

    const ChainParam& chain(uint32_t c) const { return chains[c]; }
    const NodeParam& node(uint32_t c, uint32_t i) const { return nodes[chains[c].node_first + i - 1]; }
};

// 模型规模（校验通过后用于分配内存）
struct ModelCounts {
    uint32_t M, M_ext, total_nodes, total_terminals, total_nonroot, total_colliders, total_companions, n_bones;
};

// v1.1 全序校验（实现见 validate.cpp）：① → ② → ③ → ⑨(b)(c)(d)(e)(f)(h1)(h2)。
// dg 可空；非空时记录首个错误的完整定位。counts 可空；校验通过时填写。
// out_too_small 仅供 miyura_validate_config：out 非空且 struct_size < 36 时在 ① 之后、② 最先报 INVALID_STRUCT_SIZE。
// 全程不分配、无全局可变状态。
MiyuraStatus validate_config(const MiyuraInstanceConfig* cfg, Diag* dg, ModelCounts* counts, bool out_too_small);

// 拆分形式（供 miyura_update_params 在 ③ 与 ⑨ 之间插入 ⑤ 并发守卫）：
//   validate_config_pre = ① → ② → ③（out_too_small 含义同上）；validate_config_content = ⑨(b)..(h2)。
// validate_config 恒等于二者顺序调用。
MiyuraStatus validate_config_pre(const MiyuraInstanceConfig* cfg, Diag* dg, bool out_too_small);
MiyuraStatus validate_config_content(const MiyuraInstanceConfig* cfg, Diag* dg, ModelCounts* counts);

// miyura_create 的配置校验（不含模型拷贝）。out_instance 为空时报 NULL_POINTER。
MiyuraStatus validate_create_config(const MiyuraInstanceConfig* config, MiyuraInstance** out_instance,
                                    ModelCounts* counts, Diag* dg = nullptr);

// 模型规模统计（模型已通过 ⑨(b)）；不分配
void compute_counts(const MiyuraModelDesc* m, ModelCounts* out);

// 存在 collision_mode != 0 / target_chain_index >= 0 / 同伴 / 朝向参考 时启用分阶段群组管线
bool group_mode_of(const MiyuraModelDesc* m);
inline bool chain_in_group(bool group_mode, uint8_t compute_mode) {
    return group_mode ? (compute_mode != 1) : (compute_mode == 2);
}

// miyura_compute_model_digest 的模型校验（①②③ 与 ⑨(b)–(f)）
MiyuraStatus validate_model_for_digest(const MiyuraModelDesc* model, uint32_t profile_version,
                                       const uint8_t* out_digest, ModelCounts* counts);

// 把已校验的模型拷入 dst 各数组（dst 的数组指针已由调用方指向足够大的内存）
// cfg（可空）：并入其已启用扩展贡献的碰撞骨骼，Model::bones 为模型与扩展骨骼的升序去重并集
void build_model(const MiyuraModelDesc* desc, const MiyuraInstanceConfig* cfg, const ModelCounts& counts, Model* dst);

// 仅刷新热参数（HP）：dst 已按相同拓扑 build_model 过；零分配（miyura_update_params 使用）
void refresh_hot_params(const MiyuraModelDesc* desc, Model* dst);

// model_digest、config_ext_digest（含启用扩展的 id/version/params，按 id 升序）
void compute_model_digest(const MiyuraModelDesc* model, uint32_t profile_version, uint8_t out[32]);
void compute_config_ext_digest(const MiyuraInstanceConfig* config, uint8_t out[32]);

// 链描述尾部扩展（MiyuraChainDescEx）：仅当 struct_size >= 176 时存在，否则按零缺省
// 增补二：struct_size >= 200 时另读第二段尾部（ref_flags、retention_k、reserved3），否则按零缺省
constexpr uint32_t SZ_CHAIN_BASE = 152, SZ_CHAIN_EX = 176, SZ_CHAIN_EX2 = 200, SZ_CHAIN_EX3 = 216;
inline const MiyuraChainDescEx* chain_ex(const MiyuraChainDesc* c) {
    return c->struct_size >= SZ_CHAIN_EX ? reinterpret_cast<const MiyuraChainDescEx*>(c) : nullptr;
}
inline const MiyuraChainDescEx* chain_ex2(const MiyuraChainDesc* c) {
    return c->struct_size >= SZ_CHAIN_EX2 ? reinterpret_cast<const MiyuraChainDescEx*>(c) : nullptr;
}
inline uint8_t chain_ref_flags(const MiyuraChainDesc* c, int list, uint32_t i) {
    const MiyuraChainDescEx* e = chain_ex2(c);
    if (e == nullptr) return 0;
    const uint8_t* a = list ? e->secondary_env_collider_ref_flags : e->primary_collider_ref_flags;
    return a ? a[i] : 0;
}
inline uint32_t chain_retention_k(const MiyuraChainDesc* c) {
    const MiyuraChainDescEx* e = chain_ex2(c);
    return e ? e->retention_k : 0u;
}
inline uint32_t chain_reserved3(const MiyuraChainDesc* c) {
    const MiyuraChainDescEx* e = chain_ex2(c);
    return e ? e->reserved3 : 0u;
}
inline uint32_t chain_ex_v1_size(const MiyuraChainDesc* c) {  // tail_zero 的“已知大小”（152 / 176 / 200 / 216 四档）
    return c->struct_size >= SZ_CHAIN_EX3
               ? SZ_CHAIN_EX3
               : (c->struct_size >= SZ_CHAIN_EX2 ? SZ_CHAIN_EX2 : (c->struct_size >= SZ_CHAIN_EX ? SZ_CHAIN_EX : SZ_CHAIN_BASE));
}
inline const MiyuraChainDescEx* chain_ex3(const MiyuraChainDesc* c) {
    return c->struct_size >= SZ_CHAIN_EX3 ? reinterpret_cast<const MiyuraChainDescEx*>(c) : nullptr;
}
// 节点排除掩码（空指针 / 旧档位 = 0）
inline uint64_t chain_node_exclude(const MiyuraChainDesc* c, int list, uint32_t i) {
    const MiyuraChainDescEx* e = chain_ex3(c);
    if (e == nullptr) return 0;
    const uint64_t* a = list ? e->secondary_env_collider_node_exclude_mask : e->primary_collider_node_exclude_mask;
    return a ? a[i] : 0;
}
inline uint8_t chain_min_node(const MiyuraChainDesc* c, int list, uint32_t i) {
    const MiyuraChainDescEx* e = chain_ex(c);
    if (e == nullptr) return 0;
    const uint8_t* a = list ? e->secondary_env_collider_min_node : e->primary_collider_min_node;
    return a ? a[i] : 0;
}
inline uint32_t chain_flags(const MiyuraChainDesc* c) {
    const MiyuraChainDescEx* e = chain_ex(c);
    return e ? e->flags : 0u;
}

// 模型描述数组的元素访问（数组元素步长取公共 struct_size）
inline const MiyuraChainDesc* chain_at(const MiyuraModelDesc* m, uint32_t i) {
    const uint8_t* base = reinterpret_cast<const uint8_t*>(m->chains);
    return reinterpret_cast<const MiyuraChainDesc*>(base + static_cast<size_t>(i) * m->chains[0].struct_size);
}
inline const MiyuraNodeDesc* node_at(const MiyuraChainDesc* c, uint32_t i) {
    const uint8_t* base = reinterpret_cast<const uint8_t*>(c->nodes);
    return reinterpret_cast<const MiyuraNodeDesc*>(base + static_cast<size_t>(i) * c->nodes[0].struct_size);
}

// 档案 2 的步长域 {+0.0f} ∪ {j / 16，j = 1..16}（调用方已把 -0.0f 规范为 +0.0f）
inline bool profile2_step_on_grid(float dt) {
    if (k::bits_of(dt) == 0u) return true;
    if (!(dt > 0.0f && dt <= 1.0f)) return false;
    const float s = dt * 16.0f;
    const uint32_t j = static_cast<uint32_t>(s);
    return j >= 1u && j <= 16u && static_cast<float>(j) == s && static_cast<float>(j) / 16.0f == dt;
}

// 浮点判定工具
inline bool is_finite(float f) {
    uint32_t u = k::bits_of(f);
    return (u & 0x7f800000u) != 0x7f800000u;
}
inline bool is_zero_bytes(const void* p, size_t n) {
    const uint8_t* b = static_cast<const uint8_t*>(p);
    for (size_t i = 0; i < n; ++i)
        if (b[i]) return false;
    return true;
}
// 版本化结构体尾部（v1 大小之后、struct_size 之内）全零
// struct_size == 64 的配置把 diag_flags / diag_reserved 视为 0（校验已保证只有 64 或 >= 72）
inline uint32_t config_diag_flags(const MiyuraInstanceConfig* c) { return c->struct_size >= 72u ? c->diag_flags : 0u; }
inline uint32_t config_diag_reserved(const MiyuraInstanceConfig* c) { return c->struct_size >= 72u ? c->diag_reserved : 0u; }

inline bool tail_zero(const void* s, uint32_t v1_size) {
    uint32_t sz = *static_cast<const uint32_t*>(s);
    if (sz <= v1_size) return true;
    return is_zero_bytes(static_cast<const uint8_t*>(s) + v1_size, sz - v1_size);
}

// 外部变换合法性（有限、底行、正交容差、正行列式）
bool valid_rigid_transform(const MiyuraMat4x4& m);

}  // namespace miyura
