// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// v1.1 扩展框架：静态注册表、实例扩展表、调度清单与状态区布局。
// 设计要点：
//  1. 注册表是编译期常量表（ExtDescriptor），实例之外无任何可变全局状态。
//     公开构建的注册表只含“已实现且有效”的核心发布扩展；阶段为空（X1–X10 于 逐个接入）。
//     测试构建（定义 MIYURA_ENABLE_TEST_FIXTURES）额外含八类夹具，编号位于私有段，
//     公开构建对这些编号一律返回 MIYURA_ERR_UNSUPPORTED_VERSION。
//  2. 一个实例的扩展集合在创建时固化为 ExtTable：按 extension_id 升序存放（状态区序、
//     拓扑摘要序），另为 12 个扩展点各建一份按静态表序排好的调度清单。
//     调度与 extensions[] 数组排列无关。
//  3. 扩展私有状态紧接在 1.0 基础区（StateLayout::float_end）之后，按 extension_id 升序连续存放，
//     随现行/候选状态块一起整块提交与回滚，因此无需另设事务。
//     快照的 "SGEX" 扩展区与 112 字节元信息区在 state_io 中由此现场组装。
//  4. 参数块在创建期拷入实例内存（current），另预留同尺寸的热更新暂存区（staging）：
//     miyura_update_params 先把新参数块校验并写入 staging，全部通过后再一次性 memcpy 进 current。
//  5. 全部入口零堆分配：本文件的所有工作区都在 instance_create 的那一次分配中预留。
#pragma once

#include <cstdint>

#include "core/myr_diag.h"
#include "core/myr_model.h"
#include "miyura/miyura.h"

namespace miyura {
namespace ext {

// 12 个扩展点，按单帧调度先后排列。值同时用作位掩码下标。
enum Point : uint32_t {
    PT_K2 = 0,        // 阶段 A：移动抵消覆写（按链）
    PT_P1 = 1,        // 阶段 A 之后、阶段 B 之前
    PT_K1 = 2,        // 系数覆写（按链）
    PT_F1 = 3,        // 力项覆写（按链）
    PT_K3 = 4,        // 长度界与轴向弹性（按链）
    PT_P2 = 5,        // 阶段 B′ 之后、阶段 C 之前
    PT_C_INLINE = 6,  // 碰撞内联位
    PT_D_INLINE = 7,  // 碰撞内联位
    PT_P3 = 8,        // 阶段 D 之后、阶段 E 之前
    PT_H1 = 9,        // 铰链限位（按链）
    PT_V1 = 10,       // 速度修饰（按链）
    PT_P4 = 11,       // 阶段 F.2 之后、completed_steps 递增之前（全实例帧尾；预热收敛轮不调用）
    // 新增（追加在末尾，旧编号不变；值只作位掩码下标，不入任何持久数据）
    PT_J1 = 12,       // 内单链点投影替换点（按链）
    PT_Z1 = 13,       // 阶段 E 节点循环之后的提交点（按链）
    PT_H2 = 14,       // （H1 与盒形夹紧）之后、第 4 步之前的写回方向改选点（按链，逐节点）
    PT_Q1 = 15,       // 代理点碰撞（阶段 C 末 / 单链末节点静态碰撞后，按链，仅 Δt_eff > 0）
    PT_Q2 = 16,       // 代理点地面（按链，仅 Δt_eff > 0）
    PT_COUNT = 17,
};
constexpr uint32_t PT_COUNT_V11 = 12;  // v1.1 原有 12 个扩展点（通用夹具只挂这些点）

#if defined(MIYURA_ENABLE_TEST_FIXTURES)
// 第 2、5 项：调用序列/位置记录夹具的只写接收端。缓冲区由测试侧提供，经 MiyuraInstance::test_ext_trace 指向；
// 夹具回调只向其追加记录，核心逻辑永不回读（同 test_frame_error_sink，不违反规格；置空时核心行为逐位不变）。
struct ExtTraceEvent {
    uint32_t point;      // Point
    uint32_t chain;      // HookCtx::chain（整实例调用为 MIYURA_INDEX_NONE）
    uint32_t ext_id;
    uint32_t node;       // 逐节点/逐骨段点的节点号；其余为 MIYURA_INDEX_NONE
    uint32_t flags;      // bit0 预热轮；bit1 本次有每帧块；bit2 整实例调用
    uint32_t aux;        // K3：相位；D-内联：骨段所在链；其余 0
    uint32_t pos_first;  // 位置记录：pool 中的起始下标（浮点数）
    uint32_t pos_count;  // 位置记录：浮点数个数（3 的倍数）
};
struct ExtTrace {
    ExtTraceEvent* events;
    uint32_t event_capacity;
    uint32_t event_count;
    float* pool;
    uint32_t pool_capacity;
    uint32_t pool_count;
    uint32_t overflow;   // 因容量不足被丢弃的记录数
};
#endif

enum class Granularity : uint8_t { PerChain = 0, WholeInstance = 1 };
enum class StateClass : uint8_t { N = 0, S = 1, H = 2 };

// 每个扩展点的调用上下文。字段由 按规格逐点补全（此处只定公共部分）；
// 各点专属的可写视图（G/F/K 系数、f_i、L_max/L_min、(θ0,θ1)、override_move_cancel_loop、
// trigger_chain_reset 等）以独立结构体经 point_data 传入，结构体定义放在 core/ext_points.h。
struct HookCtx {
    MiyuraInstance* inst;
    uint8_t* state;            // 候选状态块基址（基础区 + 扩展区）
    uint32_t chain;            // 按链调用时的链号；整实例调用时为 MIYURA_INDEX_NONE
    const uint8_t* params;     // 本扩展当前参数块（current）
    uint32_t params_bytes;
    uint8_t* ext_state;        // 本扩展私有状态（位于 state 内），state_bytes == 0 时为 nullptr
    uint32_t ext_state_bytes;
    const MiyuraExtensionFrameBlock* frame_block;  // 本帧本扩展的每帧数据块；无块或预热抑制时为 nullptr
    bool warmup_round;         // 处于预热收敛轮
    void* point_data;          // 指向 ext_points.h 中对应扩展点的视图结构体；无则 nullptr
    uint8_t* scratch;          // 本扩展帧内工作区（不入状态块），无则 nullptr
};

// 参数块/每帧块校验的定位输出：local_code 与块内 element_index，链/节点可定位时填写。
struct ExtErr {
    MiyuraStatus status;
    uint32_t local_code;
    int32_t element_index;
    int32_t chain_index;
    int32_t node_index;
};

// 碰撞骨骼并集（对修订，地基）：模型静态碰撞体与全部已启用扩展所贡献非 NONE 骨骼的累进去重集合。
// 栈上开放寻址哈希表（与 validate.cpp distinct_bones 同式），协议上限 MIYURA_MAX_COLLISION_BONES（4096）。
struct BoneUnion {
    static constexpr uint32_t kTable = 8192;
    uint32_t table[kTable];
    uint32_t count;
    void init() {
        for (uint32_t i = 0; i < kTable; ++i) table[i] = MIYURA_BONE_ID_NONE;
        count = 0;
    }
    // 并入 id（NONE 忽略）；并入后去重总数超过 4096 时返回 false（此后不得再调用）
    bool add(uint32_t id) {
        if (id == MIYURA_BONE_ID_NONE) return true;
        uint32_t h = (id * 2654435761u) >> 19;  // 13 位
        while (true) {
            if (table[h] == MIYURA_BONE_ID_NONE) {
                table[h] = id;
                ++count;
                return count <= MIYURA_MAX_COLLISION_BONES;
            }
            if (table[h] == id) return true;
            h = (h + 1) & (kTable - 1);
        }
    }
};

// ⑨(h1) 参数块校验的上下文（增补，取代原恒为空的 model 指针）。
//  bones：以模型经 ⑨(b) 通过的去重骨骼集合为初值，按 extensions[] 下标升序逐扩展累进（多扩展联合校验次序）。
//         贡献碰撞骨骼的扩展须在其规格规定的校验层（X4 L5 等）按规定次序逐个 bones->add(id)，返回 false 即报该层的
//         LIMIT_EXCEEDED（块级定位）；校验通过时必须恰好并入其 collision_bones 枚举的全部骨骼。
struct ValidateCtx {
    BoneUnion* bones;
};

// 编译期常量注册项。函数指针为空表示该能力不适用（见各字段说明）。
// 族 5–8：扩展提交后残差的只读视图（diag_step_end 构造）
struct DiagView {
    const MiyuraInstance* inst;
    uint8_t* state;                                 // 候选状态块基址（只读使用）
    uint32_t chain;
    const uint8_t* params;
    uint32_t params_bytes;
    const uint8_t* ext_state;
    const MiyuraExtensionFrameBlock* frame_block;   // 本帧本扩展的每帧块（无则 nullptr）
    float dt_eff;
    const MiyuraChainFrameControl* control;
    const M4* root_basis;                           // 本步起始的根基矩阵；本步未执行时为 nullptr
    const M4* sec_frame;                            // [N] 本链节点在本子步冻结的无缩放矩阵（族 5 的截面标架）
    bool reset_done;                                // 本帧已重置（阶段 F.1 清除之前的值）
};

struct ExtDescriptor {
    uint32_t id;
    uint32_t version;              // 首批扩展均只有版本 1
    uint32_t intro_minor;          // 引入次版本（快照包头 abi_minor = max(1, ...)）
    uint32_t profile_mask;         // 位 (profile_version - 1) 置位表示适用
    StateClass state_class;
    uint32_t point_mask;           // 挂接的扩展点集合（1u << Point）
    uint32_t whole_instance_mask;  // 其中按“整实例一次”粒度调用的点；其余按链
    uint32_t table_order[PT_COUNT];// 在各点静态表内的序号（自 1 起）；0 表示未列表，排在已列项之后按编号升序

    // ⑨(h1) 参数块内容校验（块外层 struct_size/params_bytes 已由 ② 查过）。通过返回 MIYURA_OK。
    // 可读模型与配置（拓扑引用校验需要）。必须是纯函数。
    MiyuraStatus (*validate_params)(const MiyuraInstanceConfig* cfg, ValidateCtx* vctx,
                                    const uint8_t* params, uint32_t bytes, ExtErr* err);
    // 私有状态字节数，仅依赖 TI 与扩展拓扑字段；按 64 位求值供 ⑨(h2) 判上限。
    uint64_t (*state_bytes)(const MiyuraInstanceConfig* cfg, const uint8_t* params, uint32_t bytes);
    // 拓扑投影：先问长度，再写字节。为空表示投影为空串（topology_bytes == 0）。
    uint32_t (*topology_bytes)(const uint8_t* params, uint32_t bytes);
    void (*write_topology)(const uint8_t* params, uint32_t bytes, uint8_t* out);
    // ⑨(i2) 每帧块内容校验；为空表示本扩展不接受每帧块（收到块时按 ⑨(i2) 以 local_code 0x0001 拒收）。
    MiyuraStatus (*validate_frame)(const MiyuraInstance* inst, const uint8_t* params, uint32_t params_bytes,
                                   const uint8_t* data, uint32_t data_bytes, ExtErr* err);
    // 把私有状态置为清洁/初始值（创建、各重置路径按扩展规格调用）。为空表示全零。
    void (*init_state)(const MiyuraInstance* inst, const uint8_t* params, uint32_t params_bytes,
                       uint8_t* ext_state, uint32_t ext_state_bytes);
    // load_state 时核验私有状态合法（类别 S 清洁态、类别 H 不变量、C-X5）。为空表示总是合法。
    bool (*check_loaded_state)(const MiyuraInstance* inst, const uint8_t* params, uint32_t params_bytes,
                               const uint8_t* ext_state, uint32_t ext_state_bytes);
    // 扩展点回调：pt 必在 point_mask 内。
    void (*hook)(Point pt, HookCtx& ctx);
    // ---- 增补（可空）----
    // 本扩展贡献的碰撞骨骼：按规格校验次序逐个 emit 非 NONE 的 bone_id（参数块已通过校验）。
    // 实例创建时与模型骨骼一起并入 Model::bones（升序去重），每帧 collision_bones[] 须与并集完全一致（修订）。
    void (*collision_bones)(const uint8_t* params, uint32_t bytes, void* sink, void (*emit)(void* sink, uint32_t bone_id));
    // 初始姿态构建（含零轮立即预热与延迟预热）在收敛轮之前调用，作用于预热所写状态块中的本扩展私有状态，
    // 按扩展规格的重置表处置（如全部清零）。为空表示预热不触碰私有状态。
    void (*on_initial_pose)(const MiyuraInstance* inst, const uint8_t* params, uint32_t params_bytes, uint8_t* ext_state,
                            uint32_t ext_state_bytes);
    // ---- float 字段范围声明（内部结构，非 ABI）----
    // 的非有限数扫描只覆盖扩展布局声明为 float 的私有状态字段。
    // float_stride == 0：整段私有状态均为 float（缺省）。否则私有状态为 float_stride 字节一条的记录序列，
    // 每条记录内只有 [float_off, float_off + float_len) 为 float 字段，其余按整数字段处理，不扫描。
    uint32_t float_stride;
    uint32_t float_off;
    uint32_t float_len;
    // 增补（可空）：私有状态的 float 字段不能用单一 (stride, off, len) 描述时（X11 节点块与几何块交错），
    // 由扩展自行扫描其布局声明为 float 的字段；非空时取代上面三项。全部有限返回 true。
    bool (*state_finite)(const MiyuraInstance* inst, const uint8_t* params, uint32_t params_bytes, const uint8_t* ext_state,
                         uint32_t ext_state_bytes);
    // 增补（可空）：帧内工作区字节数（不入状态块，创建期在实例内存中一次预留； p^E0）。只依赖拓扑。
    uint32_t (*scratch_bytes)(const MiyuraInstanceConfig* cfg, const uint8_t* params, uint32_t bytes);
    // 增补（可空）：族 5–8 的提交后残差（只读，不写任何量）。diag_family 为族号，0 表示无。
    // 返回 false 表示本链本步无适用对象；否则写出最大值与最差节点（同值取节点下标最小者）。
    uint32_t diag_family;
    bool (*diag_residual)(const DiagView& v, float* max_out, uint32_t* node_out);
};

// 新增扩展与扩展新版本的引入次版本（选 (A)：当前已发布次版本 1 加 1 2）。
// 快照包头 abi_minor = max(1, 已启用扩展的引入次版本)：只有启用 X11 或 X4 第 2 / 3 版时为 2。
constexpr uint32_t W7D_INTRO_MINOR = 2u;
static_assert(W7D_INTRO_MINOR <= MIYURA_ABI_MINOR, "引入次版本不得超过库的 ABI 次版本");

// 注册表查询：未知/预留/撤回/公开构建中的私有编号返回 nullptr（→ ③ EXT_ID）。
// 单参数形式返回该编号的基础版本描述符（只用于判断编号是否已知）；
// 双参数形式（X4 有版本 1/2/3）返回指定版本的描述符，版本不受支持时返回 nullptr（→ ③ EXT_VERSION）。
const ExtDescriptor* find(uint32_t extension_id);
const ExtDescriptor* find(uint32_t extension_id, uint32_t version);
// miyura_query_version 的有效扩展清单：按编号/版本升序的只读静态数组；count == 0 时返回 nullptr。
const MiyuraExtensionVersion* supported_list(uint32_t* count);

// 实例内的一个已启用扩展
struct ExtSlot {
    const ExtDescriptor* d;
    uint32_t params_bytes;
    uint8_t* params;          // current 参数块（实例内存）
    uint8_t* params_staging;  // 热更新暂存区（同尺寸）
    uint32_t state_offset;    // 私有状态在状态块内的字节偏移（>= StateLayout::float_end）
    uint32_t state_bytes;     // 4 的倍数
    uint32_t topology_bytes;  // 拓扑投影长度（创建期固化，热更新 ⑨(j) 比对用）
    uint8_t* scratch;         // 帧内工作区（ExtDescriptor::scratch_bytes），无则 nullptr
    uint32_t scratch_bytes;
};

// 实例扩展表：slots 按 extension_id 升序；dispatch[pt] 为该点的调用序列（slots 下标）
struct ExtTable {
    uint32_t count = 0;
    ExtSlot slots[MIYURA_MAX_EXTENSIONS];
    uint8_t dispatch_count[PT_COUNT] = {};
    uint8_t dispatch[PT_COUNT][MIYURA_MAX_EXTENSIONS] = {};
    uint32_t ext_region_state_bytes = 0;  // 全部私有状态字节之和（不含 SGEX 头与条目头）
    uint32_t abi_minor = 1;               // max(1, intro_minor...)
};

// 供状态块尺寸计算（instance_create 前调用；配置已通过全部校验）：私有状态总字节
uint64_t total_state_bytes(const MiyuraInstanceConfig* cfg);
// 快照扩展区字节数（"SGEX" + count + 每项 12 字节头 + 私有状态）；扩展为空时为 0
uint32_t sgex_region_bytes(const ExtTable& t);

// 创建期固化扩展表。params 内存由 instance_create 预留并传入（arena 指向 2 × Σparams_bytes 的空间）。
void table_build(const MiyuraInstanceConfig* cfg, uint32_t state_base_offset, uint8_t* arena, ExtTable* out);

// 在扩展点 pt 依表序调用全部挂接扩展。按链点由调用方在链循环内传入 chain；整实例点传 MIYURA_INDEX_NONE。
// 表为空时为零操作（空转）。mark_ix 非空时（内联点），残差诊断开启下每个扩展调用之后对这 mark_n 个节点
// （扁平下标）按该扩展的改写者码比对标记。
void dispatch(MiyuraInstance* inst, Point pt, uint8_t* state, uint32_t chain,
              const MiyuraExtensionFrameBlock* const* frame_blocks_by_slot, bool warmup_round, void* point_data,
              const uint32_t* mark_ix = nullptr, uint32_t mark_n = 0);

// 阶段间扩展点（A 类，P1–P4）的整体先后调度：按表序逐个扩展——
// 粒度“按链”者对链集合按链号升序各调用一次（chain = 链号；group_only 为真时链集合 = 分阶段群组参与链 G，否则 = 全部链），
// 粒度“整实例一次”者调用一次（chain = MIYURA_INDEX_NONE）——完整执行完一个扩展再进入下一个。表为空时零操作。
// （增补：原 dispatch 对 A 类混合粒度无法表达“整体先后”。）
void dispatch_phase(MiyuraInstance* inst, Point pt, uint8_t* state, bool group_only, bool warmup_round,
                    void* point_data);

}  // namespace ext
}  // namespace miyura
