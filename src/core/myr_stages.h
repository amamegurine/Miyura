// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 帧内核的共享上下文与各阶段函数。
// 单链顺序管线与分阶段群组管线共用这些阶段函数；新增阶段（碰撞、群组、朝向参考）
// 在各自的 .cpp 中实现这里声明的函数。上下文结构与阶段函数签名属于地基接口。
#pragma once

#include <cstdint>

#include "core/myr_frame.h"
#include "core/myr_ext_points.h"
#include "core/myr_instance.h"
#include "core/myr_stats.h"
#include "math/myr_vecmath.h"

namespace miyura {

// 内核调用选项（常规步进 / 预热轮 / 时间适配层内部步进）
struct KernelOpts {
    float dt = 0.0f;                    // 已做负零规范化的步长
    uint8_t pause = 0;
    bool warmup = false;                // 预热轮：屏蔽风，清理门限 1
    bool single_chain_warm_dt = false;  // 单链管线使用状态块中的单链预热步长
    bool increment_steps = true;        // 帧尾 completed_steps 加 1
    const uint8_t* reset_override = nullptr;  // 非空时替代各链 reset_mode
    bool suppress_reset_poses = false;  // 为真时忽略 reset_poses（时间适配层 k >= 1 子步）
    bool suppress_move_cancel_override = false;  // 为真时阶段 A 写入 0.0f 而非输入的 move_cancel_override
    ChainStats* stats = nullptr;        // v1.1 帧统计候选记录；预热轮与非记录调用为空
};

struct Ctx {
    MiyuraInstance* inst;
    const Model& m;
    StateView S;
    const FrameView& f;
    KernelOpts o;
    float dt_eff;  // pause == 1 时为 +0，否则为 o.dt

    const MiyuraChainFrameControl& cc(uint32_t c) const { return f.chain(c); }
    uint8_t reset_mode(uint32_t c) const { return o.reset_override ? o.reset_override[c] : cc(c).reset_mode; }
    // 本链本次推进使用的有效步长：单链预热轮取状态块单链预热步长，其余取 dt_eff
    float chain_dt(uint32_t c) const { return o.single_chain_warm_dt ? S.warm_dt[c] : dt_eff; }
    V3 scale(uint32_t c) const { return V3{cc(c).scale.x, cc(c).scale.y, cc(c).scale.z}; }
    // 节点 i 在扁平数组中的下标
    uint32_t idx(uint32_t c, uint32_t i) const { return m.chains[c].flat + i; }
    // 链 c 本步是否处于“首步”且启用零速度注入。首步 = 本步链 c 有重置请求，或 completed_steps == 0
    // （创建 / 预热之后的第一步，含预热各轮）；仅读状态块已有字段，不引入新状态。
    bool first_zero(uint32_t c) const {
        return m.chains[c].zero_inject != 0 && (*S.completed_steps == 0 || S.flag(c, CF_RESET_REQ) != 0);
    }
    // 帧统计累加：不改变任何状态与求值顺序
    void count(uint32_t chain, StatId id, uint32_t n) const { stat_add(o.stats, chain, id, n); }
};

// ---- 父变换----
M4 parent_matrix(const Ctx& x, uint32_t c);  // 外部父变换或上游链当前无缩放输出矩阵
M4 hist_matrix(const Ctx& x, uint32_t c);    // M_hist = 顶链外部父变换

// ---- 阶段 A----
void stage_a(Ctx& x, uint32_t c, const M4& Mp);

// ---- 阶段 B。group_branch 为真时执行前向处理 ----
// lmax_out / k3_out（可空）：K3 阶段 B 主调用点写出的有效长度上限 L_max,i（i = 1..N-1），供单链阶段 E 消费。
// 无 K3 扩展（或 dt 不大于 0）时 *k3_out 为假，调用方沿用原式 s_x·L_i。
void stage_b_motion(Ctx& x, uint32_t c, const M4& Mp, float dt, bool group_branch, float* lmax_out = nullptr,
                    bool* k3_out = nullptr);
// 行为档案 2 的，由 stage_b_motion 在 Δt_eff > 0 时调用
void stage_b_profile2(Ctx& x, uint32_t c, const M4& Mp, float h, V3* acc, float* invD, const float* Kv, float* keff);

// C-内联扩展点：对节点 (c, i) 在动态附加点碰撞之后调用；调用方已判定 has_ext 与 dt > 0.0f
void run_c_inline(Ctx& x, uint32_t c, uint32_t i, float dt);

// ---- 碰撞。实现见 collision.cpp ----
void refresh_collision_cache(Ctx& x, uint32_t c);
// 对节点 (pc, pi) 的位置做一层缓存的点碰撞；layer 0 = 主缓存，1 = 二级环境缓存。
// 缓存取自 cache_chain；命中数累加到 (pc, pi) 的碰撞计数。
// owner_node：发起碰撞的本链节点下标，用于碰撞体 min_node 门限；MIYURA_INDEX_NONE 取 pi（非同伴调用）。
void point_collide_cache(Ctx& x, uint32_t cache_chain, int layer, uint32_t pc, uint32_t pi, float radius,
                         uint32_t owner_node = MIYURA_INDEX_NONE);
// 对节点 (c, i) 遍历本链动态附加碰撞切片（带摩擦）
void point_collide_dynamic(Ctx& x, uint32_t c, uint32_t i);

// ---- 阶段 D 线段碰撞。实现见 segment.cpp ----
// 对链 c 执行完整阶段 D（含条件判断 dt_eff > 0 && collision_mode != 0 && skip_static_collision == 0、
// 同伴链段与自身链段、二级环境层与主层）。
void segment_collide_chain(Ctx& x, uint32_t c);
// P3 之后的纯静态自身骨段二次投影（复用已刷新缓存，不触发 D-内联、不碰同伴链）。
void segment_collide_self_static(Ctx& x, uint32_t c);
// (b)(c)：候选位置 X（骨段近端 P）是否穿入链 c 节点 i 适用的静态缓存条目（只读）。实现见 segment.cpp
bool hinge_pen_static(const Ctx& x, uint32_t c, uint32_t i, V3 P, V3 X);
// 族 1：单个静态缓存条目（类型 {1, 2, 4}，e 为缓存条目）对骨段的求值（只读）。实现见 segment.cpp
bool seg_entry_eval(uint32_t type, const float* e, V3 S0, V3 S1, float r_seg, bool p2, bool dimless, V3 H, float* t_out,
                    V3* dp);
// 段对胶囊求值：dimless 为真按（H 为远端节点当前 p_prev），否则按规格（p2：档案 2 的判据）。
bool seg_capsule_eval(V3 S0, V3 S1, V3 A, V3 B, float R, bool p2, bool dimless, V3 H, float* t_out, V3* dp);

// ---- 地面----
float ground_base(const Ctx& x, uint32_t c);
void ground_project(Ctx& x, uint32_t c, uint32_t i, float y_base);

// ---- 阶段 E 写回----
// dt：本链本次推进步长（K3 下限衔接门限 dt > 0.0f 用；阶段 A 刷新时忽略）
// 阶段 E 的附加输入 / 输出（调用方栈上构造；零分配）。proxy_*：代理点参数；gforced：逐节点标记。
struct StageEAux {
    float proxy_len = 0.0f;
    float proxy_r = 0.0f;
    bool any_gforced = false;
    uint8_t gforced[MIYURA_MAX_NODES_PER_CHAIN];
};
void joint_writeback(Ctx& x, uint32_t c, const M4& Mp, bool stage_a_refresh, float dt, StageEAux* aux = nullptr);
void velocity_writeback(Ctx& x, uint32_t c, const M4& Mp, float dt, const StageEAux* aux = nullptr);

// ---- 阶段 F----
void cleanup_f1(Ctx& x, uint32_t c);
void orient_refs_f2(Ctx& x);  // 实现见 orient.cpp

// ---- 预热。实现见 warmup.cpp ----
// 在 state 指向的候选状态块上执行 rounds 轮完整预热：初始姿态构建、收敛轮、末尾 F.2，
// 并按规格“立即预热 / 延迟预热”两列重置相关字段（不读不写延迟预热计数，不改 completed_steps）。
// f 为本次输入（立即预热为 MiyuraWarmupInput，延迟预热为当帧输入），已通过帧内容校验。
void run_warmup(MiyuraInstance* inst, uint8_t* state, const FrameView& f, uint32_t rounds);

// ---- 时间适配层。实现见 time_adapter.cpp ----
// miyura_advance_time 的第 ⑩ 阶段：入口 ① 至 ⑨ 已由 api.cpp 完成（skip == 0，帧内容已校验，
// f.dt 为原始 delta_seconds）。本函数负责：把现行状态块复制到候选块、按规格消费延迟预热、
// 按规格执行瞬移 / 暂停 / 策略 2 / 策略 3 分支与内部步进、非有限检查（含插值输出）、
// 成功时一次性提交状态块并写 out 与非空 *out_substeps；失败时不改现行状态块、不写任何输出。
MiyuraStatus time_adapter_run(MiyuraInstance* inst, const FrameView& f, MiyuraFrameOutput* out,
                              uint32_t* out_substeps);

// ---- 管线 ----
void run_single_chain(Ctx& x, uint32_t c);
void run_group_pipeline(Ctx& x);            // 实现见 pipeline_group.cpp

// 帧内核（步骤 1 至 4）：在 x.S 指向的候选状态块上原位计算。
void step_kernel(MiyuraInstance* inst, uint8_t* state, const FrameView& f, const KernelOpts& o);

// 把标架 M 朝向局部方向 v 旋转。clamp 为假时不做铰链夹紧。
// H1 挂接：mid 非空时在角分解之后、夹紧之前调用 mid->fn，其可改写 (θ0, θ1) 并置 *ext_flag；
// mid 为空时与改动前逐位相同。is_clamped_ext（可空）输出 H1 的命中标志。
struct AimMid {
    void (*fn)(void* ctx, V3 v, float* th0, float* th1, bool* ext_flag);
    void* ctx;
};
M4 aim_segment(const M4& M, V3 v, uint8_t axis, bool clamp, const float hmin[2], const float hmax[2],
               bool* is_clamped, const AimMid* mid = nullptr, bool* is_clamped_ext = nullptr);
// aim_segment 的分步形式（H2 插在第 3、4 步之间）。aim_decompose 为双轴角分解（不夹紧）。
void aim_decompose(V3 v, uint8_t axis, float* th0, float* th1);
void aim_angles(V3 v, uint8_t axis, bool clamp_on, const float hmin[2], const float hmax[2], bool* is_clamped,
                const AimMid* mid, bool* is_clamped_ext, float* t0, float* t1);
M4 aim_build(const M4& M, uint8_t axis, float t0, float t1);

// ---- 扩展点调度辅助：表为空时 has_ext 为假，调用方整体跳过视图构造，零操作、零浮点运算----
inline bool has_ext(const MiyuraInstance* inst, ext::Point pt) { return inst->ext.dispatch_count[pt] != 0; }
inline bool has_ext(const Ctx& x, ext::Point pt) { return has_ext(x.inst, pt); }
// B/C 类按链点：chain 为当前链
inline void call_ext(Ctx& x, ext::Point pt, uint32_t chain, void* view, const uint32_t* mark_ix = nullptr,
                     uint32_t mark_n = 0) {
    ext::dispatch(x.inst, pt, x.S.base, chain, x.inst->frame_blocks_by_slot, x.o.warmup, view, mark_ix, mark_n);
}
// A 类阶段间点 P1–P4
inline M4 phase_parent_fn(const void* core, uint32_t c) { return parent_matrix(*static_cast<const Ctx*>(core), c); }
inline void call_phase(Ctx& x, ext::Point pt, bool group_only, float dt_eff) {
    ext::PhaseView v{pt, group_only, dt_eff, &x.f, &phase_parent_fn, &x};
    ext::dispatch_phase(x.inst, pt, x.S.base, group_only, x.o.warmup, &v);
}

}  // namespace miyura
