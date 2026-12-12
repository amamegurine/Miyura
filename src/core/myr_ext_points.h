// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 各扩展点的专属视图结构体。经 HookCtx::point_data 传入扩展回调。
// 这些结构体是 X1–X10实现的契约：字段语义逐条对应 S2A 条款，注释标出条款号。
// 通则（第 2 项“阶段内瞬时视图”）：
//  1. 视图只存活于当前链当次阶段执行内，绝不写入状态块、不跨链或跨帧留存；
//  2. 注释标“只读”的字段扩展不得写入（核心不做防护，写入属契约违反）；标“可写”的字段为回写接口；
//  3. 按节点下标的数组一律以节点序号 i 直接索引（i = 1 .. N-1 有效，下标 0 不用；根节点位置只读）；
//  4. 视图结构体在调用方栈上构造，仅在对应挂接点的 ext::dispatch 调用期间有效；
//  5. 扩展全关时调用方不构造视图、不求值任何浮点量。
#pragma once

#include <cstdint>

#include "core/myr_ext.h"
#include "math/myr_vecmath.h"
#include "miyura/miyura.h"

namespace miyura {
namespace ext {

// ---------------------------------------------------------------- K2（阶段 A）
// 挂接位置：求得有效抵消系数 α 之后、非根节点刚体搬移循环之前；每链每帧至多一次（受“已执行移动抵消”标志保护）。
// 无 Δt_eff 门限、无 α 门限；预热收敛轮照常触发；初始姿态构建不触发。
struct K2View {
    uint32_t node_count;             // N（含根）
    float alpha;                     // 只读：求得的有效抵消系数 α
    float dt_eff;                    // 只读：本链本次推进步长 Δt_eff（暂停时 +0.0f；单链预热轮为单链预热步长）
    const M4* m_parent;              // 只读：M_parent
    const M4* m_hist;                // 只读：M_hist（链族顶层外部父变换）
    const M4* m_prev;                // 只读：M_prev（实时：trigger_chain_reset 之后即为 M_hist）
    const uint8_t* reset_done;       // 只读：“本帧已重置”标志（实时：trigger_chain_reset 之后为 1）
    V3* p;                           // p[0] 根节点只读；p[1] .. p[N-1] 可写（“可写非根节点位置”）
    bool override_move_cancel_loop;  // 可写，初值 false：为 true 则核心跳过原搬移循环（其后 stage_a_refresh 矩阵重建照常）
    // 唯一受控重置动作，核心原子完成五项：
    //   (a) 执行本链节点重置（以内置恢复记录重置非根节点位置与速度）；(b) M_prev ← M_hist；
    //   (c) 置位本链“本帧已重置”；(d) 本链当步 reset_req_c 置 1（原为 0 时；原为非零时保持），并在离开阶段 A 前
    //       将 active_c = (reset_req_c != 0) || (dt_eff > 0.0f) 晋升为真；(e) override_move_cancel_loop = true。
    // 不论 dt_eff 是否为正均可调用；同点多次调用幂等。M_prev、已重置标志、reset_req_c/active_c 一律禁止扩展直接写入。
    void (*trigger_fn)(void* core, K2View* v);
    void* core;
    void trigger_chain_reset() { trigger_fn(core, this); }
};

// ---------------------------------------------------------------- K1（阶段 B/B′ 与单链阶段 B）
// 挂接位置：力累加段入口判定 Δt_eff > 0.0f 通过之后、开始之前。仅 Δt_eff > 0.0f 时调用（!active_c 与零步长重置放行帧跳过）；
// 预热收敛轮照常；初始姿态构建不调用。链级分支条件仍读取静态 k_stiff > 0.0f。
struct K1View {
    uint32_t node_count;  // N
    float dt_eff;         // 只读
    float* G;             // 可写：有效重力系数 G_i，初值 g；供读取
    float* F;             // 可写：有效阻尼系数 F_i，初值 (1.0f - r_air)；供第 2、5 步读取
    float* K;             // 可写：有效刚度系数 K_i，初值 k_stiff；供读取
};

// ---------------------------------------------------------------- F1
// 挂接位置：（f_1 .. f_{N-1} 求值完毕）之后、开始之前；门限同 K1。直接消费写回后的 f_i。
struct F1View {
    uint32_t node_count;
    float dt_eff;          // 只读
    const float* G;        // 只读：G_1 .. G_{N-1}（K1 写回后的值；无 K1 扩展时为静态 g）
    const M4* m_parent;    // 只读：M_parent
    V3 scale;              // 只读：本链缩放 s
    V3* f;                 // 可写：重力项 f_i（初值为输出）
};

// ---------------------------------------------------------------- K3
// 两次调用，以 phase 区分（同一个 hook 入口，point 均为 PT_K3）：
//  K3_PHASE_B：阶段 B/B′ 主调用点，仅 Δt_eff > 0.0f；可写 L_max（初值 s_x·L_i），
//              其值被（用 L_max,i+1）、（分阶段前向限幅）、（单链阶段 E 前驱限幅）取代 s_x·L_i；p 为当前位置（p[0] 只读，p[1..] 可写：回弹写回 p_i）。
//  K3_PHASE_E_LMIN：阶段 E 需要有效长度下限 L_min,i 时（Δt_eff > 0.0f 且非阶段 A 刷新）每链调用一次，
//              时机为该链第一个非根节点的之前（H1 之后）；可写 L_min（初值 s_x·L_i）。依规格，类别 N 扩展须仅凭
//              实例当前参数、拓扑与本帧 s_x 当场确定性重算；依赖阶段 B 运行时变量者须归类别 S 经扩展区传递。
//              判定：q < L_min,i·L_min,i 时 is_compressed = true、L_out = L_min,i，否则 sqrt_f32(q)。
// 地面重投影保持使用未缩放 L_i；P2/P3 骨长修复继续使用 s_x·L_i，均不读 K3 的界。
constexpr uint32_t K3_PHASE_B = 0;
constexpr uint32_t K3_PHASE_E_LMIN = 1;
struct K3View {
    uint32_t phase;
    uint32_t node_count;
    float dt_eff;     // 只读（恒 > 0.0f）
    float scale_x;    // 只读：s_x
    V3* p;            // K3_PHASE_B：本链节点当前位置（p[0] 根只读；p[1..] 可写，供 X8 轴向回弹写回）；其余相位只读
    float* L_max;     // K3_PHASE_B 可写；其余相位为 nullptr
    float* L_min;     // K3_PHASE_E_LMIN 可写；其余相位为 nullptr
};

// ---------------------------------------------------------------- H1（阶段 E 逐非根节点循环内）
// 挂接位置：（按 axis_i 分解得原始双轴角 (θ0, θ1)）之后、（核心盒形限位夹紧，保留共存）之前。
// 仅 active_c（reset_req_c != 0 || dt_eff > 0.0f，含 K2 晋升者）时调用；阶段 A 矩阵刷新与初始姿态构建不调用；预热轮照常。
// 扩展改写任一角时须置 is_clamped_ext = true；hinge_clamps 仅统计 is_clamped_box；
// 写回判据为 !stage_a_refresh && (is_clamped_box || is_clamped_ext || is_compressed)。
struct H1View {
    uint32_t chain;
    uint32_t node;            // i
    uint8_t axis;             // 只读：axis_i
    V3 v;                     // 只读：局部向量 v = inverse_point(M_cur, p_i)
    float box_min[2];         // 只读：静态盒形区间 θ_min,k
    float box_max[2];         // 只读：θ_max,k
    float theta[2];           // 可写：(θ0, θ1)，初值为分解结果
    bool is_clamped_ext;      // 可写，初值 false
};

// ---------------------------------------------------------------- V1（阶段 E 逐非根节点循环内）
// 挂接位置：（碰撞速度衰减）之后、（速度上限限幅）之前。仅 active_c 时调用；预热轮照常。
struct V1View {
    uint32_t chain;
    uint32_t node;        // i
    float dt_eff;         // 只读
    float hit_count;      // 只读：本节点碰撞计数
    V3* v;                // 可写：v_i（已过）
    float scale_x;        // 增补，只读：本链 s_x（门限 T = 0.01f · (s_x · L_i)）
};

// ---------------------------------------------------------------- H2（第 3 步之后、第 4 步之前）
// 挂接位置：对节点 i 的第 3 步（H1 与核心盒形夹紧）之后、第 4 步（构造 M_seg）之前；两条管线均有，阶段 A 刷新时不调用。
// 扩展改写 theta 时须置 forced = true：写回条件扩为 (is_clamped || is_compressed || h2_forced)。
// L_out 为按规格（含 K3 下限衔接）预先求得的推进长度，与角度无关（转写疑问 TW7-A7）。
// 注：已复核：H2 先于铰链让步执行，h2_forced 的节点不再让步；本视图与挂接位置定稿。
struct H2View {
    uint32_t chain;
    uint32_t node;            // i
    uint8_t axis;             // 只读：axis_i
    float box_min[2];         // 只读：静态盒形区间 θ_min,k
    float box_max[2];         // 只读：θ_max,k
    float theta[2];           // 可写：初值为第 3 步结果 (θ0,c, θ1,c)
    const M4* m_cur;          // 只读：M_cur（平移列为节点 i-1 的写回位置）
    float L_out;              // 只读
    float dt_eff;             // 只读
    const V3* p;              // 只读：本链节点位置 p[0..N-1]（第 i 步写回之前）
    uint32_t node_count;      // N
    bool forced;              // 可写，初值 false
    // 只读回调，按规格第 1、3 项（以本节点 L_out）判定角度 (θ0, θ1) 的候选位置是否穿入本链身体静态缓存
    bool (*body_pen)(const void* core, float t0, float t1);
    const void* core;
};

// ---------------------------------------------------------------- C-内联
// 阶段 C（及单链阶段 E 节点循环）：对每个非根节点 i，在动态附加点碰撞之后、skip_static_collision 判定之前调用（不受其屏蔽）；
// 仅 Δt_eff > 0.0f 时调用（门限）；预热轮照常；初始姿态不调用。仅作用于当前自身节点 i，即时写回。
// 规格未逐项列举视图字段，hit_count / friction 的暴露按规格末段“命中数加 1、摩擦取 min”的既有语义预留，由 X4 规格确定。
struct CInlineView {
    uint32_t chain;       // 当前链
    uint32_t node;        // i
    float dt_eff;
    float radius;         // 只读：r_i
    V3* p;                // 可写：p_i
    float* hit_count;     // 可写：节点碰撞计数
    float* friction;      // 可写：动态节点摩擦 μ_node,i
    // 增补：只读，当前链本帧控制（skip_static_collision、enable_secondary_env 等）。本点在 skip_static_collision
    // 判定之前调用，扩展须自行按规格响应该开关。
    const MiyuraChainFrameControl* control;
};

// ---------------------------------------------------------------- D-内联
// 阶段 D：对每条待测骨段，在二级环境层之前调用，即时写回（门限：Δt_eff > 0.0f、collision_mode != 0、skip_static_collision == 0）。
// dispatch 的 chain 为碰撞层所属（当前）链；seg_chain 为骨段所在链（同伴骨段时与 chain 不同）。
struct DInlineView {
    uint32_t chain;       // 碰撞层所属链
    uint32_t seg_chain;   // 骨段所在链
    uint32_t seg_node;    // j：骨段为 (j-1, j)
    float dt_eff;
    float radius;         // 只读：r_seg
    bool lock_start;      // 只读：固定根锁
    V3* S0;               // 可写：近端 p_{j-1}
    V3* S1;               // 可写：远端 p_j
    float* hit_near;      // 可写：近端节点碰撞计数
    float* hit_far;       // 可写：远端节点碰撞计数
    // 增补：近端/远端节点动态摩擦 μ_node（可写）与碰撞层所属链本帧控制（只读）
    float* mu_near;
    float* mu_far;
    const MiyuraChainFrameControl* control;
};

// ---------------------------------------------------------------- J1（内单链点投影替换点）
// 挂接位置：分阶段群组管线 P3 之后的中、本链点投影部分的位置；仅在门限满足时调用（has_ext(PT_P3)、dt_eff > 0、
// in_group、post_p3_static == 1、本帧未重置、skip_static_collision == 0）。扩展接管本链点投影时置 handled = true，
// 核心随即跳过第一部分；未接管时原样执行（空转）。skip_segments 仅在 handled 时生效（X11 SKIP_C4_SEGMENTS）。
struct J1View {
    uint32_t chain;
    float dt_eff;          // 只读
    bool first_zero;       // 只读：首步判据（对联合投影位移同样适用）
    const MiyuraChainFrameControl* control;  // 只读
    bool handled;          // 可写，初值 false
    bool skip_segments;    // 可写，初值 false
};

// ---------------------------------------------------------------- Z1（阶段 E 末提交点）
// 挂接位置：分阶段群组管线阶段 E 中，本链节点循环全部结束之后、阶段 F 清理之前；
// 只要本链本步执行了阶段 E 就调用（含 Δt_eff == +0.0f、重置帧与预热各轮）。
struct Z1View {
    uint32_t chain;
    float dt_eff;          // 只读
    const MiyuraChainFrameControl* control;  // 只读
};

// ---------------------------------------------------------------- 阶段间扩展点 P1–P4（A 类）
// 同点多扩展按表序整体先后：“按链”扩展在 P1–P3 上对分阶段群组参与链集合 G（in_group）按链号升序各调用一次，
// 在 P4 上对全部链 0 .. M-1 按链号升序各调用一次（HookCtx::chain 为链号）；“整实例一次”扩展调用一次（chain == MIYURA_INDEX_NONE），
// 由扩展自行遍历所涉链：P1–P3 为 G，P4 为全部链（group_only 标明）。G 为空时 P1–P3 不调用；P4 每步调用。
// P1–P3 的 dt_eff 为 x.dt_eff；P4 的 dt_eff 为本步 Δt_eff。
// 增补（X10/X2/X3/X9）：常用读取（s_x、“本帧已重置”、触及节点骨长修复）见 core/ext_util.h。
struct PhaseView {
    Point point;
    bool group_only;      // P1–P3 为真（链集合 = G）；P4 为假（链集合 = 全部链）
    float dt_eff;
    const void* frame;    // 本步帧视图（const FrameView*，供需要读取输入者使用；预热轮亦有效）
    // 只读：链 c 的父变换 M_parent，与阶段 B/B′ 所用 parent_matrix 同源同值
    // （外部父变换或上游链当前无缩放输出矩阵；P1–P3 时上游链阶段 E 尚未执行，故即阶段 A 读入并沿用至 B′ 之值，X3 第 2 节）。
    // 仅求值、无副作用；扩展不调用时零开销。
    M4 (*parent_fn)(const void* core, uint32_t chain);
    const void* core;
    M4 parent(uint32_t c) const { return parent_fn(core, c); }
};

// ----------------------------------------------------------------（代理点碰撞）
// 挂接位置：分阶段群组管线阶段 C 本链节点循环之后；单链顺序管线 i = N-1 的静态点碰撞之后。仅 Δt_eff > 0。
struct Q1View {
    uint32_t chain;
    float dt_eff;          // 只读
    bool first_zero;       // 只读：首步判据
    const MiyuraChainFrameControl* control;  // 只读
    float scale_x;         // 只读：本链 s_x
};

// ----------------------------------------------------------------（代理点地面）
// 挂接位置：本链之后。仅 Δt_eff > 0。扩展写回 proxy_len / proxy_radius（初值 +0.0f），
// 核心交本链本步使用（(a) 增补）。
struct Q2View {
    uint32_t chain;
    float dt_eff;          // 只读
    float y_base;          // 只读：本步阶段 E 的地面基准 y_b
    bool first_zero;       // 只读
    const MiyuraChainFrameControl* control;  // 只读
    float proxy_len;       // 可写
    float proxy_radius;    // 可写
    float scale_x;         // 只读：本链 s_x
};

}  // namespace ext
}  // namespace miyura
