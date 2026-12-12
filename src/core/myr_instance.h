// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 实例与状态块。一个实例对应一次分配的一整块连续内存：
//   [MiyuraInstance 头][不可变模型数组][状态块（现行）][候选状态块][每帧临时区]
// 状态块本身是连续字节：前段为整数区，后段为全部 binary32 字段组成的浮点区
// （的非有限数检查只需扫描浮点区）。实例之外没有任何可变状态。
#pragma once

#include <atomic>
#include <cstdint>

#include "core/myr_diag.h"
#include "core/myr_ext.h"
#include "core/myr_model.h"
#include "math/myr_vecmath.h"
#include "miyura/miyura.h"

namespace miyura {

// v1.1 帧统计：九项计数，编号 0..8 与 MiyuraFrameStats 字段同序。
// 存于状态块之外（不入快照、摘要、compare_state）。步进写入候选记录，提交时与状态块同时提交；
// 回滚时候选记录丢弃，已提交记录不变。
enum StatId : uint32_t {
    ST_POINT_DYNAMIC = 0, ST_POINT_PRIMARY, ST_POINT_SECONDARY, ST_SEGMENT_PRIMARY, ST_SEGMENT_SECONDARY,
    ST_TARGET_REPEL, ST_GROUND_PROJ, ST_HINGE_CLAMP, ST_SPEED_CAP, ST_COUNT
};
// 残差族数与数组槽数（有效族 0..8，槽 9..11 保留）
constexpr uint32_t DIAG_FAMILIES = 9;
constexpr uint32_t DIAG_SLOTS = 12;
struct ChainStats {
    uint32_t v[ST_COUNT];       // 饱和于 UINT32_MAX
    uint32_t saturation_mask;   // 位 k：编号 k 已饱和；位 9 + f 为 viol_count[f]，位 21 为 conflict_count
    // ---- 残差记录（DIAG_RESIDUALS == 0 时保持全 0）----
    uint32_t residual_mask;
    uint32_t conflict_count;
    float max_residual[DIAG_SLOTS];
    uint32_t viol_count[DIAG_SLOTS];
    uint8_t worst_writer[DIAG_SLOTS];
};

// 最后改写者跟踪与残差计算的帧内工作区（创建期一律预留，与 diag_flags 取值无关；不入状态块）
struct DiagTrack {
    uint32_t flags;         // diag_flags（HP）
    uint8_t on;             // 本常规内部步正在跟踪
    V3* snap;               // [total_nodes] 上次比对时的位置位模式
    uint8_t* writer;        // [total_nodes] 最后改写者码（非根节点有效）
    float* ldes;            // [total_nodes] 本步所用 L_des（族 3）
    float* hexc;            // [total_nodes] 实际角度相对盒形的超出量（族 4）
    uint8_t* jw_ran;        // [M] 本步执行过非阶段 A 刷新的
    uint8_t* reset_done;    // [M] 阶段 F.1 清除之前的“本帧已重置”标志（判定用）
    M4* root_basis;         // [M] 本步起始的根基矩阵（族 6）
    M4* mat_frozen;         // [total_nodes] 本步阶段 E 写回之前的节点无缩放矩阵（族 5 的截面标架）
};
struct StatsRecord {
    uint32_t source;            // MIYURA_STATS_SOURCE_*
    uint32_t internal_steps;
    uint64_t completed_steps_at_record;
    ChainStats* chains;         // [M]，指向实例内存
    // 本次调用的丢时间记录（实例级，与链无关；随记录提交 / 回滚）
    float time_dropped;         // 的 e；无丢弃为 +0.0f
    uint32_t time_drop_mask;    // MIYURA_TIME_DROP_*
};
// 饱和位
constexpr uint32_t SAT_BIT_TIME_DROP_TOTAL = 22;

// v1.1 五项摘要缓存：创建与热更新成功时在预留区重算，查询直接拷出
struct DigestCache {
    uint8_t model_digest[32];
    uint8_t config_ext_digest[32];
    uint8_t topology_digest[32];
    uint8_t config_topology_digest[32];
    uint8_t params_digest[32];
};

// 每链生命周期标志在状态块中的字节下标
enum ChainFlag : uint32_t {
    CF_PENDING_ADVANCE = 0,  // 待推进标志
    CF_DONE = 1,             // 本帧已完成标志 done_flag
    CF_RESET_REQ = 2,        // 本帧重置请求（0 / 1 / 2）
    CF_RESET_DONE = 3,       // 本帧已重置
    CF_MOVE_CANCEL_DONE = 4, // 已执行移动抵消
    CF_COUNT = 8,
};

// 每个碰撞缓存条目在浮点区占 24 个 float：
//   [0..2] A、[3..5] B 或平面法向 n、[6] 半径；类型 5 时 [0..15] 为骨骼 A 世界矩阵、
//   [16..21] 局部边界 a、b、[22] 半径。类型字段在整数区（cache_type）。
constexpr uint32_t CACHE_FLOATS = 24;

// 状态块各字段的字节偏移
struct StateLayout {
    // 整数区
    uint32_t completed_steps;   // uint64_t
    uint32_t deferred_warmup;   // int32_t
    uint32_t has_interp;        // uint8_t
    uint32_t has_prev_ext;      // uint8_t
    uint32_t model_digest;      // uint8_t[32]
    uint32_t config_digest;     // uint8_t[32]
    uint32_t chain_flags;       // uint8_t[M][CF_COUNT]
    uint32_t cache_valid;       // uint32_t[M][2]：主缓存、二级环境缓存有效项数
    uint32_t cache_type;        // uint32_t[total_colliders]：缓存条目类型（降级后的类型）
    // 浮点区
    uint32_t float_begin;
    uint32_t accumulator;       // float
    uint32_t prev_ext;          // M4[M_ext]
    uint32_t snap_pos;          // V3[total_nodes]
    uint32_t snap_mu;           // M4[total_nodes]
    uint32_t snap_ms;           // M4[total_nodes]
    uint32_t snap_tu;           // M4[total_terminals]
    uint32_t snap_ts;           // M4[total_terminals]
    uint32_t m_prev;            // M4[M]
    uint32_t warm_dt;           // float[M]
    uint32_t mc_override;       // float[M]
    uint32_t p;                 // V3[total_nodes]
    uint32_t p_prev;            // V3[total_nodes]
    uint32_t v;                 // V3[total_nodes]
    uint32_t hit_count;         // float[total_nodes]
    uint32_t friction;          // float[total_nodes]
    uint32_t p_rst;             // V3[total_nodes]（节点 0 不用，恒为 0）
    uint32_t v_rst;             // V3[total_nodes]
    uint32_t f_ext;             // V3[total_nodes]
    uint32_t mat_u;             // M4[total_nodes]
    uint32_t mat_s;             // M4[total_nodes]
    uint32_t term_u;            // M4[total_terminals]
    uint32_t term_s;            // M4[total_terminals]
    uint32_t cache;             // float[total_colliders][CACHE_FLOATS]
    uint32_t float_end;         // = 状态块总字节数
};

StateLayout make_state_layout(const ModelCounts& c);

// 状态块的类型化视图（指向现行或候选状态块）
struct StateView {
    uint8_t* base;
    uint64_t* completed_steps;
    int32_t* deferred_warmup;
    uint8_t* has_interp;
    uint8_t* has_prev_ext;
    uint8_t* model_digest;
    uint8_t* config_digest;
    uint8_t* chain_flags;
    uint32_t* cache_valid;
    uint32_t* cache_type;
    float* accumulator;
    M4* prev_ext;
    V3* snap_pos;
    M4* snap_mu;
    M4* snap_ms;
    M4* snap_tu;
    M4* snap_ts;
    M4* m_prev;
    float* warm_dt;
    float* mc_override;
    V3* p;
    V3* p_prev;
    V3* v;
    float* hit_count;
    float* friction;
    V3* p_rst;
    V3* v_rst;
    V3* f_ext;
    M4* mat_u;
    M4* mat_s;
    M4* term_u;
    M4* term_s;
    float* cache;

    uint8_t& flag(uint32_t chain, ChainFlag f) const { return chain_flags[chain * CF_COUNT + f]; }
};

StateView make_state_view(const StateLayout& L, uint8_t* base);

}  // namespace miyura

// 不透明句柄的定义（全局命名空间，与公开头文件的前向声明一致）
struct MiyuraInstance {
    std::atomic<uint32_t> guard;  // 并发守卫（不属于逻辑状态，允许在状态块之外）
    uint32_t alloc_bytes;
    uint32_t run_mode;
    uint32_t profile_version;
    MiyuraTimeAdapterConfig ta;
    miyura::Model model;
    miyura::StateLayout layout;
    uint32_t state_bytes;
    uint8_t* state;      // 现行状态块
    uint8_t* candidate;  // 候选状态块：一切计算先写这里，成功后一次性提交
    // 每帧临时区（非状态）：碰撞骨骼按槽位索引的输入指针、去重标记
    const MiyuraBoneTransform** bone_slots;
    uint8_t* bone_seen;

    // ---- v1.1。以下全部位于同一次创建期分配之内（零堆分配）----
    // 状态块 = [1.0 基础区 layout.float_end 字节][扩展私有状态 ext.ext_region_state_bytes 字节]；
    // state_bytes 为二者之和。基础区布局与 1.0 逐字节相同。
    miyura::ext::ExtTable ext;
    // 帧统计：已提交记录与候选记录（各 M 项 ChainStats）
    miyura::StatsRecord stats;
    miyura::StatsRecord stats_candidate;
    // 累计丢弃量（非逻辑状态；创建、load_state、warmup 成功时归零）与其饱和标志（位 22）
    float time_dropped_total;
    uint32_t time_drop_total_sat;
    // 残差诊断开关与工作区
    miyura::DiagTrack dtrack;
    // 热更新暂存模型：与 model 同形的数组，miyura_update_params 先构建到这里，全部校验通过后提交
    miyura::Model model_staging;
    miyura::DigestCache digests;
    // 扩展拓扑投影暂存区（⑨(j) 比对、config_topology_digest 计算）：连续两半，每半 topo_half 字节
    // （topo_half = 全部扩展 topology_bytes 的最大值，创建期预留，零堆分配）
    uint8_t* topo_scratch;
    uint32_t topo_half;
    // 每帧临时区：本帧每个扩展槽对应的每帧块（slots 下标 → 块指针，无块为 nullptr）
    const MiyuraExtensionFrameBlock** frame_blocks_by_slot;
#if defined(MIYURA_ENABLE_TEST_FIXTURES)
    // 每帧扩展校验定位只写接收端（核心只写不读；置空时行为逐位不变）
    MiyuraErrorDetail* test_frame_error_sink;
    // 第 2、5 项：调用序列/位置记录夹具的只写接收端（测试侧提供缓冲区；核心逻辑不读不写，仅夹具回调追加记录）
    miyura::ext::ExtTrace* test_ext_trace;
    // 计数累积器预置钩子。下一次“记录更新调用”开始时把候选记录预置为 test_stats_seed
    // （M 项 ChainStats，位于实例内存），随即清除 test_stats_seed_valid。仅测试构建存在。
    miyura::ChainStats* test_stats_seed;
    uint32_t test_stats_seed_valid;
#endif
};

namespace miyura {

// 创建：配置已通过 validate_create_config。失败（内存不足）返回 nullptr。
MiyuraInstance* instance_create(const MiyuraInstanceConfig* cfg, const ModelCounts& counts);
void instance_destroy(MiyuraInstance* inst);

// 确定性初态
void state_init(MiyuraInstance* inst, uint8_t* state);

// 并发守卫：非阻塞获取，失败返回 false
inline bool guard_acquire(const MiyuraInstance* inst) {
    uint32_t expected = 0;
    return const_cast<MiyuraInstance*>(inst)->guard.compare_exchange_strong(expected, 1u, std::memory_order_acquire);
}
inline void guard_release(const MiyuraInstance* inst) {
    const_cast<MiyuraInstance*>(inst)->guard.store(0u, std::memory_order_release);
}
struct GuardScope {
    const MiyuraInstance* inst;
    bool held;
    explicit GuardScope(const MiyuraInstance* i) : inst(i), held(guard_acquire(i)) {}
    ~GuardScope() { if (held) guard_release(inst); }
    GuardScope(const GuardScope&) = delete;
    GuardScope& operator=(const GuardScope&) = delete;
};

// 扫描状态块浮点区：存在 NaN / ±Inf 返回 false
bool state_all_finite(const MiyuraInstance* inst, const uint8_t* state);

// 第 (9) 类：白盒初态注入（仅测试构建生效）。在两次公开调用之间，向现行状态块基础区写入链 chain、
// 非根节点 node 的位置 p、上一位置 p_prev 与速度 v（三者均须有限）；其它字段一律不写。
// 返回：公开构建 MIYURA_ERR_UNSUPPORTED_VERSION；instance 为空 NULL_POINTER；实例忙 INSTANCE_IN_USE；
// chain >= M 或 node 不在 1..N-1 为 INVALID_ARGUMENT；任一分量非有限为 INVALID_DOMAIN（均不写入）。
// 入口形式规格未定，此处为核心内部 C++ 接口，不导出 C 符号。
MiyuraStatus test_inject_node_state(MiyuraInstance* inst, uint32_t chain, uint32_t node, V3 p, V3 p_prev, V3 v);

}  // namespace miyura
