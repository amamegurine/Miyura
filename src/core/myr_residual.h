// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 提交后残差诊断。最后改写者跟踪与九族残差、超阈 / 冲突计数。
// 只读物理量：不改变任何求值顺序、输出、状态块与错误码；工作区在创建期一律预留（instance.cpp）。
#pragma once

#include <cstdint>
#include <cstring>

#include "core/myr_instance.h"

namespace miyura {

struct Ctx;

// 最后改写者码（码表只增不改）
enum WriterCode : uint8_t {
    WR_NONE = 0,
    WR_B = 1,           // 阶段 B / B′（含 K1、F1、K3）
    WR_X10 = 2,
    WR_X2 = 3,
    WR_X3 = 4,
    WR_DYN = 5,         // 动态附加点碰撞
    WR_X4C = 6,         // X4 C-内联
    WR_STATIC_PT = 7,   // 阶段 C 静态点碰撞（含同伴写回）
    WR_X4D = 8,         // X4 D-内联
    WR_SEG = 9,         // 阶段 D 静态骨段碰撞（含同伴、ROOT_EXIT）
    WR_P3 = 10,         // P3 扩展（X9，含 C5）
    WR_C4 = 11,         // C4 与 X11（J1，及 X11 的其它挂接点）
    WR_TARGET = 12,     // 跨链目标球
    WR_GROUND = 13,     // 阶段 E 地面（含单链节点循环内的地面投影）
    WR_HINGE = 14,      // 铰链写回（含 H1、K3 衔接、下游平移）
    WR_H2 = 15,         // X4 第 2 版 H2 改选后的写回
    WR_YIELD = 16,      // 铰链让步后的写回
    WR_SC_LIMIT = 17,   // 单链节点循环的步长插值与前驱限幅
    WR_A = 18,          // 阶段 A（含 K2）
    WR_OTHER = 19,      // 其它扩展
    WR_GROUND_FINAL = 20,  // 地面最后写者的写回
};

// 节点 j（扁平下标）位置位模式若与上次比对不同，则记最后改写者码 code
inline void dmark_node(MiyuraInstance* inst, const StateView& S, uint32_t j, uint8_t code) {
    DiagTrack& t = inst->dtrack;
    if (!t.on) return;
    if (std::memcmp(&S.p[j], &t.snap[j], sizeof(V3)) != 0) {
        t.writer[j] = code;
        t.snap[j] = S.p[j];
    }
}
void dmark_chain(MiyuraInstance* inst, const StateView& S, uint32_t c, uint8_t code);  // 链 c 的非根节点
void dmark_all(MiyuraInstance* inst, const StateView& S, uint8_t code);                // 全部链的非根节点
// 阶段间点与内联点上扩展写入的码（末段：按挂接位置与扩展编号；内联点见）
uint8_t diag_phase_code(uint32_t point, uint32_t ext_id);

// 常规内部步开始 / 结束（step_kernel 调用）。开始：DIAG_RESIDUALS 开、记录调用且非预热轮时开启跟踪，
// 清最后改写者码并以当前位置为比对基准。结束：在提交后状态上按链计算九族残差并累计入候选记录。
void diag_step_begin(Ctx& x);
void diag_step_end(Ctx& x);

}  // namespace miyura
