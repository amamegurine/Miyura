// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// v1.1 扩展框架：静态注册表、实例扩展表构建、调度。
// 公开注册表由 ext_registry.h 的 X1–X10 描述符组成（未实现者为 nullptr）；测试构建（MIYURA_ENABLE_TEST_FIXTURES）
// 额外含私有段夹具。注册表是编译期常量/首次使用时构造的只读对象，实例之外无可变全局状态。
#include "core/myr_residual.h"
#include "core/myr_ext.h"
#include "core/myr_ext_points.h"
#include "core/myr_ext_registry.h"
#include "core/myr_instance.h"

#include <cstring>

namespace miyura {
namespace ext {
namespace {

// ---- 公开注册表：编号 1..10 → 描述符----
constexpr uint32_t kRegistryCount = 12;
using DescFn = const ExtDescriptor* (*)();
const DescFn kRegistry[kRegistryCount] = {x1_descriptor, x2_descriptor, x3_descriptor, x4_descriptor,
                                          x5_descriptor, x6_descriptor, x7_descriptor, x8_descriptor,
                                          x9_descriptor, x10_descriptor, x11_descriptor, x12_descriptor};

// 有效扩展清单：按编号/版本升序的只读静态数组（首次使用时构造一次，之后只读）
constexpr uint32_t kMaxVersionsPerExt = 4;
struct SupportedList {
    MiyuraExtensionVersion v[kRegistryCount * kMaxVersionsPerExt];
    uint32_t n = 0;
    SupportedList() {
        for (uint32_t i = 0; i < kRegistryCount; ++i) {
            const ExtDescriptor* d = kRegistry[i]();
            if (!d) continue;
            v[n++] = MiyuraExtensionVersion{d->id, d->version};
            for (uint32_t ver = d->version + 1u; ver < d->version + kMaxVersionsPerExt; ++ver)  // 后续版本
                if (const ExtDescriptor* x = extra_version(d->id, ver)) v[n++] = MiyuraExtensionVersion{x->id, x->version};
        }
    }
};

#if defined(MIYURA_ENABLE_TEST_FIXTURES)
// ---- 夹具（私有编号段；公开构建一律不识别）----
// 0x80000001 空夹具（类别 N、state_bytes 0、无挂接点、参数块仅 4 字节 struct_size）
// 0x80000002 故意在 ⑨(h1) 失败的夹具（参数块 8 字节：struct_size + uint32 flag；flag 非 0 → INVALID_DOMAIN、local 0x0001、element 0）
// 0x80000003 单扩展状态超限夹具（state_bytes 恒为 67108868 = 64 MiB + 4，用于(1)）
// 0x80000100..0x8000013F 共 64 个“恰 64 MiB”状态夹具（单扩展不超限，合计使全实例超 UINT32_MAX，用于(2)）
// ---- 追加（私有编号自 0x80000010 起）----
// 0x80000010 拓扑+热字段夹具：参数块 = struct_size(u32)、topo_count(u32，拓扑字段)、hot[topo_count](float，热字段)；
//            总字节 8 + 4 * topo_count。⑨(h1)：params_bytes 与 topo_count 不符 → INVALID_STRUCT_SIZE（local 0x0001）；
//            hot[i] 非有限 → INVALID_DOMAIN（local 0x0002，element i）。拓扑投影 = topo_count（4 字节）。类别 N，无私有状态。
// 0x80000011 类别 H 夹具：参数块 4 字节；私有状态 12 字节（3 个 float），init_state 写 {1.0f, 2.0f, 3.0f}；
//            check_loaded_state：三个 float 均有限（类别 H 不变量）。无挂接点（前扩展点调度未接入）。
// 0x80000012 类别 S 夹具：参数块 4 字节；私有状态 8 字节；清洁态 = 全零（init_state 缺省）；
//            check_loaded_state：全零，否则拒收。
MiyuraStatus fx_validate_empty(const MiyuraInstanceConfig*, ValidateCtx*, const uint8_t*, uint32_t bytes, ExtErr* err) {
    if (bytes != 4) {
        err->status = MIYURA_ERR_INVALID_STRUCT_SIZE;
        err->local_code = 0x0001u;
        return MIYURA_ERR_INVALID_STRUCT_SIZE;
    }
    return MIYURA_OK;
}

MiyuraStatus fx_validate_fail(const MiyuraInstanceConfig*, ValidateCtx*, const uint8_t* params, uint32_t bytes,
                              ExtErr* err) {
    if (bytes != 8) {
        err->status = MIYURA_ERR_INVALID_STRUCT_SIZE;
        err->local_code = 0x0001u;
        return MIYURA_ERR_INVALID_STRUCT_SIZE;
    }
    uint32_t flag = 0;
    std::memcpy(&flag, params + 4, 4);
    if (flag != 0) {
        err->status = MIYURA_ERR_INVALID_DOMAIN;
        err->local_code = 0x0001u;
        err->element_index = 0;
        return MIYURA_ERR_INVALID_DOMAIN;
    }
    return MIYURA_OK;
}

MiyuraStatus fx_validate_any(const MiyuraInstanceConfig*, ValidateCtx*, const uint8_t*, uint32_t, ExtErr*) {
    return MIYURA_OK;
}

uint64_t fx_state_zero(const MiyuraInstanceConfig*, const uint8_t*, uint32_t) { return 0u; }
uint64_t fx_state_over(const MiyuraInstanceConfig*, const uint8_t*, uint32_t) { return 67108868u; }
uint64_t fx_state_64mib(const MiyuraInstanceConfig*, const uint8_t*, uint32_t) { return 67108864u; }

// ---- 0x80000010
MiyuraStatus fx_validate_topo_hot(const MiyuraInstanceConfig*, ValidateCtx*, const uint8_t* params, uint32_t bytes,
                                  ExtErr* err) {
    uint32_t topo = 0;
    if (bytes >= 8) std::memcpy(&topo, params + 4, 4);
    if (bytes < 8 || (bytes - 8u) / 4u != topo || (bytes - 8u) % 4u != 0) {
        err->status = MIYURA_ERR_INVALID_STRUCT_SIZE;
        err->local_code = 0x0001u;
        return MIYURA_ERR_INVALID_STRUCT_SIZE;
    }
    for (uint32_t i = 0; i < topo; ++i) {
        uint32_t u = 0;
        std::memcpy(&u, params + 8 + 4u * i, 4);
        if ((u & 0x7f800000u) == 0x7f800000u) {
            err->status = MIYURA_ERR_INVALID_DOMAIN;
            err->local_code = 0x0002u;
            err->element_index = static_cast<int32_t>(i);
            return MIYURA_ERR_INVALID_DOMAIN;
        }
    }
    return MIYURA_OK;
}
uint32_t fx_topo_bytes_topo_hot(const uint8_t*, uint32_t) { return 4u; }
void fx_write_topo_topo_hot(const uint8_t* params, uint32_t bytes, uint8_t* out) {
    uint32_t topo = 0;
    if (bytes >= 8) std::memcpy(&topo, params + 4, 4);
    std::memcpy(out, &topo, 4);
}

// ---- 0x80000011 / 0x80000012
uint64_t fx_state_12(const MiyuraInstanceConfig*, const uint8_t*, uint32_t) { return 12u; }
uint64_t fx_state_8(const MiyuraInstanceConfig*, const uint8_t*, uint32_t) { return 8u; }
void fx_init_h(const MiyuraInstance*, const uint8_t*, uint32_t, uint8_t* st, uint32_t bytes) {
    const float v[3] = {1.0f, 2.0f, 3.0f};
    if (bytes >= 12) std::memcpy(st, v, 12);
}
bool fx_check_h(const MiyuraInstance*, const uint8_t*, uint32_t, const uint8_t* st, uint32_t bytes) {
    for (uint32_t i = 0; i + 4 <= bytes; i += 4) {
        uint32_t u = 0;
        std::memcpy(&u, st + i, 4);
        if ((u & 0x7f800000u) == 0x7f800000u) return false;
    }
    return true;
}
bool fx_check_s(const MiyuraInstance*, const uint8_t*, uint32_t, const uint8_t* st, uint32_t bytes) {
    for (uint32_t i = 0; i < bytes; ++i)
        if (st[i] != 0) return false;
    return true;
}

// ---- 追加（私有编号自 0x80000020 起；全部只在测试构建存在）----
// 0x80000020 全 12 点空夹具（回调为空操作；参数块 4 字节；按链粒度）                                       
// 0x80000021 / 0x80000023 / 0x80000024：全 12 点调用序列记录夹具（按链；0x80000024 有静态表序 1 = “已列项”，其余未列表）
// 0x80000022 同上，但 P1–P4 为“整实例一次”粒度
// 0x80000025 / 0x80000026 位置记录夹具：参数块 8 字节 {struct_size, point}；在指定挂接点记录当前链全部非根节点位置  
// 0x80000027 每帧块消费夹具：每帧块数据 8 字节 {struct_size, float dx}；P2 按链：有块则把本链节点 1 的 x 增加 dx；P2/P4 记录
// 0x80000028 故意在 ⑨(i2) 失败的夹具：每帧块数据 8 字节 {struct_size, flag}；flag != 0 → INVALID_DOMAIN、local 0x0001、
//            element 3、chain 1、node 2（块数据长度不为 8 → INVALID_STRUCT_SIZE、local 0x0002）
// 0x80000029 类别 S 夹具（8 字节，清洁态全零）：K2 把 state[0] 置 1.0f（弄脏），P4 记录脏值后复位为 0
// 0x8000002A 类别 H 夹具（12 字节，初值 {1,2,3}）：P4 把 state[0] += 1.0f；参数块 8 字节 {struct_size, poison}，
//            poison != 0 时 P4 另把 state[1] 写 NaN（触发整步回滚）
// 0x80000030 K1 改写夹具：参数块 20 字节 {struct_size, mask, G, F, K}；mask 位 0/1/2 分别把全部 G_i/F_i/K_i 置为给定值
// 0x80000031 F1 改写夹具：把全部 f_i 置 (+0, +0, +0)
// 0x80000032 K3 改写夹具：参数块 16 字节 {struct_size, mode, scale_max, scale_min}；mode 位 0：L_max,i ← scale_max · 默认；
//            位 1：L_min,i ← scale_min · 默认
// 0x80000033 阶段间点平移夹具：参数块 28 字节 {struct_size, point, chain, node, dx, dy, dz}；在 point（P1..P4）上对 chain 链的 node 号节点平移
// 0x80000034 K2 改写夹具：参数块 20 字节 {struct_size, trigger_mask, override_mask, write_mask, write_x}：按链号位掩码
//            调用 trigger_chain_reset / 置 override_move_cancel_loop / 把 p_1.x 写为 write_x
// 0x80000035 H1 改写夹具：参数块 16 字节 {struct_size, dtheta0, dtheta1, flag}：θk ← θk - dthetak；flag != 0 时置 is_clamped_ext
// 0x80000036 V1 改写夹具：参数块 8 字节 {struct_size, scale}：v_i ← scale · v_i
// 0x80000037 C-内联平移夹具：参数块 16 字节 {struct_size, dx, dy, dz}：p_i += (dx, dy, dz)
// 0x80000038 D-内联平移夹具：参数块 16 字节 {struct_size, dx, dy, dz}：S1 += (dx, dy, dz)
constexpr uint32_t kFxR33Base = 0x80000020u;
constexpr uint32_t kFxR33Count = 0x20u;
constexpr uint32_t kAllPoints = (1u << PT_COUNT_V11) - 1u;  // 新增点不挂通用夹具，旧调用序列逐项不变
constexpr uint32_t kPhasePoints = (1u << PT_P1) | (1u << PT_P2) | (1u << PT_P3) | (1u << PT_P4);

template <uint32_t N>
MiyuraStatus fx_validate_size(const MiyuraInstanceConfig*, ValidateCtx*, const uint8_t*, uint32_t bytes, ExtErr* err) {
    if (bytes != N) {
        err->status = MIYURA_ERR_INVALID_STRUCT_SIZE;
        err->local_code = 0x0001u;
        return MIYURA_ERR_INVALID_STRUCT_SIZE;
    }
    return MIYURA_OK;
}

inline float rd_f(const uint8_t* b, uint32_t off) {
    float f;
    std::memcpy(&f, b + off, 4);
    return f;
}
inline uint32_t rd_u(const uint8_t* b, uint32_t off) {
    uint32_t u;
    std::memcpy(&u, b + off, 4);
    return u;
}

// 记录一条调用事件（可带位置）。测试侧未提供缓冲区时为空操作。
void fx_trace(HookCtx& ctx, uint32_t ext_id, Point pt, bool with_pos) {
    ExtTrace* tr = ctx.inst->test_ext_trace;
    if (tr == nullptr) return;
    uint32_t node = MIYURA_INDEX_NONE, aux = 0;
    switch (pt) {
        case PT_K3: aux = static_cast<const K3View*>(ctx.point_data)->phase; break;
        case PT_C_INLINE: node = static_cast<const CInlineView*>(ctx.point_data)->node; break;
        case PT_D_INLINE: {
            const DInlineView* v = static_cast<const DInlineView*>(ctx.point_data);
            node = v->seg_node;
            aux = v->seg_chain;
            break;
        }
        case PT_H1: node = static_cast<const H1View*>(ctx.point_data)->node; break;
        case PT_V1: node = static_cast<const V1View*>(ctx.point_data)->node; break;
        default: break;
    }
    ExtTraceEvent e{};
    e.point = pt;
    e.chain = ctx.chain;
    e.ext_id = ext_id;
    e.node = node;
    e.flags = (ctx.warmup_round ? 1u : 0u) | (ctx.frame_block ? 2u : 0u) | (ctx.chain == MIYURA_INDEX_NONE ? 4u : 0u);
    e.aux = aux;
    if (with_pos) {
        const Model& m = ctx.inst->model;
        const StateView S = make_state_view(ctx.inst->layout, ctx.state);
        e.pos_first = tr->pool_count;
        uint32_t c0 = 0, c1 = m.M;
        if (ctx.chain != MIYURA_INDEX_NONE) {
            c0 = ctx.chain;
            c1 = ctx.chain + 1;
        }
        uint32_t need = 0;
        for (uint32_t c = c0; c < c1; ++c) need += 3u * (m.chains[c].N - 1u);
        if (tr->pool_count + need > tr->pool_capacity) {
            ++tr->overflow;
            return;
        }
        for (uint32_t c = c0; c < c1; ++c)
            for (uint32_t i = 1; i < m.chains[c].N; ++i) {
                const V3& p = S.p[m.chains[c].flat + i];
                tr->pool[tr->pool_count++] = p.x;
                tr->pool[tr->pool_count++] = p.y;
                tr->pool[tr->pool_count++] = p.z;
            }
        e.pos_count = need;
    }
    if (tr->event_count >= tr->event_capacity) {
        ++tr->overflow;
        return;
    }
    tr->events[tr->event_count++] = e;
}

void fx_hook_noop(Point, HookCtx&) {}
template <uint32_t ID>
void fx_hook_rec(Point pt, HookCtx& ctx) { fx_trace(ctx, ID, pt, false); }
template <uint32_t ID>
void fx_hook_posrec(Point pt, HookCtx& ctx) {
    if (static_cast<uint32_t>(pt) == rd_u(ctx.params, 4)) fx_trace(ctx, ID, pt, true);
}

void fx_hook_frame(Point pt, HookCtx& ctx) {
    fx_trace(ctx, 0x80000027u, pt, false);
    if (pt == PT_P2 && ctx.frame_block != nullptr && ctx.chain != MIYURA_INDEX_NONE) {
        const Model& m = ctx.inst->model;
        StateView S = make_state_view(ctx.inst->layout, ctx.state);
        const float dx = rd_f(static_cast<const uint8_t*>(ctx.frame_block->data), 4);
        S.p[m.chains[ctx.chain].flat + 1].x += dx;
    }
}
MiyuraStatus fx_validate_frame_dx(const MiyuraInstance*, const uint8_t*, uint32_t, const uint8_t*, uint32_t bytes, ExtErr* err) {
    if (bytes != 8) {
        err->status = MIYURA_ERR_INVALID_STRUCT_SIZE;
        err->local_code = 0x0002u;
        return MIYURA_ERR_INVALID_STRUCT_SIZE;
    }
    return MIYURA_OK;
}
MiyuraStatus fx_validate_frame_fail(const MiyuraInstance*, const uint8_t*, uint32_t, const uint8_t* data, uint32_t bytes,
                                    ExtErr* err) {
    if (bytes != 8) {
        err->status = MIYURA_ERR_INVALID_STRUCT_SIZE;
        err->local_code = 0x0002u;
        return MIYURA_ERR_INVALID_STRUCT_SIZE;
    }
    if (rd_u(data, 4) != 0) {
        err->status = MIYURA_ERR_INVALID_DOMAIN;
        err->local_code = 0x0001u;
        err->element_index = 3;
        err->chain_index = 1;
        err->node_index = 2;
        return MIYURA_ERR_INVALID_DOMAIN;
    }
    return MIYURA_OK;
}

void fx_hook_s(Point pt, HookCtx& ctx) {
    if (pt == PT_K2) {
        const float one = 1.0f;
        std::memcpy(ctx.ext_state, &one, 4);
    } else if (pt == PT_P4) {
        ExtTrace* tr = ctx.inst->test_ext_trace;
        if (tr) {  // 记录复位前的脏值位模式（aux），证明步内确被弄脏
            ExtTraceEvent e{};
            e.point = pt;
            e.chain = ctx.chain;
            e.ext_id = 0x80000029u;
            e.node = MIYURA_INDEX_NONE;
            std::memcpy(&e.aux, ctx.ext_state, 4);
            if (tr->event_count < tr->event_capacity) tr->events[tr->event_count++] = e;
            else ++tr->overflow;
        }
        std::memset(ctx.ext_state, 0, ctx.ext_state_bytes);
    }
}
void fx_hook_h(Point pt, HookCtx& ctx) {
    if (pt != PT_P4) return;
    float v0;
    std::memcpy(&v0, ctx.ext_state, 4);
    v0 += 1.0f;
    std::memcpy(ctx.ext_state, &v0, 4);
    if (rd_u(ctx.params, 4) != 0) {
        const uint32_t nan = 0x7fc00000u;
        std::memcpy(ctx.ext_state + 4, &nan, 4);
    }
}

void fx_hook_k1(Point, HookCtx& ctx) {
    K1View* v = static_cast<K1View*>(ctx.point_data);
    const uint32_t mask = rd_u(ctx.params, 4);
    for (uint32_t i = 1; i < v->node_count; ++i) {
        if (mask & 1u) v->G[i] = rd_f(ctx.params, 8);
        if (mask & 2u) v->F[i] = rd_f(ctx.params, 12);
        if (mask & 4u) v->K[i] = rd_f(ctx.params, 16);
    }
}
void fx_hook_f1(Point, HookCtx& ctx) {
    F1View* v = static_cast<F1View*>(ctx.point_data);
    for (uint32_t i = 1; i < v->node_count; ++i) v->f[i] = V3{0.0f, 0.0f, 0.0f};
}
void fx_hook_k3(Point, HookCtx& ctx) {
    K3View* v = static_cast<K3View*>(ctx.point_data);
    const uint32_t mode = rd_u(ctx.params, 4);
    if (v->phase == K3_PHASE_B && (mode & 1u))
        for (uint32_t i = 1; i < v->node_count; ++i) v->L_max[i] = rd_f(ctx.params, 8) * v->L_max[i];
    if (v->phase == K3_PHASE_E_LMIN && (mode & 2u))
        for (uint32_t i = 1; i < v->node_count; ++i) v->L_min[i] = rd_f(ctx.params, 12) * v->L_min[i];
}
void fx_hook_move(Point pt, HookCtx& ctx) {
    if (static_cast<uint32_t>(pt) != rd_u(ctx.params, 4) || ctx.chain != rd_u(ctx.params, 8)) return;
    const Model& m = ctx.inst->model;
    StateView S = make_state_view(ctx.inst->layout, ctx.state);
    V3& p = S.p[m.chains[ctx.chain].flat + rd_u(ctx.params, 12)];
    p = V3{p.x + rd_f(ctx.params, 16), p.y + rd_f(ctx.params, 20), p.z + rd_f(ctx.params, 24)};
}
void fx_hook_k2(Point, HookCtx& ctx) {
    K2View* v = static_cast<K2View*>(ctx.point_data);
    const uint32_t bit = 1u << ctx.chain;
    if (rd_u(ctx.params, 4) & bit) v->trigger_chain_reset();
    if (rd_u(ctx.params, 8) & bit) v->override_move_cancel_loop = true;
    if ((rd_u(ctx.params, 12) & bit) && v->node_count > 1) v->p[1].x = rd_f(ctx.params, 16);
}
void fx_hook_h1(Point, HookCtx& ctx) {
    H1View* v = static_cast<H1View*>(ctx.point_data);
    v->theta[0] -= rd_f(ctx.params, 4);
    v->theta[1] -= rd_f(ctx.params, 8);
    if (rd_u(ctx.params, 12) != 0) v->is_clamped_ext = true;
}
void fx_hook_v1(Point, HookCtx& ctx) {
    V1View* v = static_cast<V1View*>(ctx.point_data);
    *v->v = mul(*v->v, rd_f(ctx.params, 4));
}
void fx_hook_cinl(Point, HookCtx& ctx) {
    CInlineView* v = static_cast<CInlineView*>(ctx.point_data);
    *v->p = V3{v->p->x + rd_f(ctx.params, 4), v->p->y + rd_f(ctx.params, 8), v->p->z + rd_f(ctx.params, 12)};
}
void fx_hook_dinl(Point, HookCtx& ctx) {
    DInlineView* v = static_cast<DInlineView*>(ctx.point_data);
    *v->S1 = V3{v->S1->x + rd_f(ctx.params, 4), v->S1->y + rd_f(ctx.params, 8), v->S1->z + rd_f(ctx.params, 12)};
}

ExtDescriptor fx_make(uint32_t id, decltype(ExtDescriptor::validate_params) v, decltype(ExtDescriptor::state_bytes) s) {
    ExtDescriptor d{};
    d.id = id;
    d.version = 1;
    d.intro_minor = 1;
    d.profile_mask = 1u;  // 档案 1
    d.state_class = StateClass::N;
    d.point_mask = 0;
    d.whole_instance_mask = 0;
    d.validate_params = v;
    d.state_bytes = s;
    return d;
}

struct Fixtures {
    ExtDescriptor empty, fail_h1, over, big[64], topo_hot, class_h, class_s;
    ExtDescriptor r33[kFxR33Count];  // 0x80000020 .. 0x8000003F；id == 0 表示未用
    Fixtures()
        : empty(fx_make(0x80000001u, fx_validate_empty, fx_state_zero)),
          fail_h1(fx_make(0x80000002u, fx_validate_fail, fx_state_zero)),
          over(fx_make(0x80000003u, fx_validate_any, fx_state_over)),
          topo_hot(fx_make(0x80000010u, fx_validate_topo_hot, fx_state_zero)),
          class_h(fx_make(0x80000011u, fx_validate_empty, fx_state_12)),
          class_s(fx_make(0x80000012u, fx_validate_empty, fx_state_8)) {
        for (uint32_t i = 0; i < 64; ++i) big[i] = fx_make(0x80000100u + i, fx_validate_any, fx_state_64mib);
        topo_hot.topology_bytes = fx_topo_bytes_topo_hot;
        topo_hot.write_topology = fx_write_topo_topo_hot;
        class_h.state_class = StateClass::H;
        class_h.init_state = fx_init_h;
        class_h.check_loaded_state = fx_check_h;
        class_s.state_class = StateClass::S;
        class_s.check_loaded_state = fx_check_s;
        build_r33();
    }
    void add(uint32_t id, decltype(ExtDescriptor::validate_params) v, decltype(ExtDescriptor::state_bytes) s,
             uint32_t pmask, uint32_t wmask, decltype(ExtDescriptor::hook) h) {
        ExtDescriptor d = fx_make(id, v, s);
        d.point_mask = pmask;
        d.whole_instance_mask = wmask;
        d.hook = h;
        r33[id - kFxR33Base] = d;
    }
    void build_r33() {
        add(0x80000020u, fx_validate_empty, fx_state_zero, kAllPoints, 0, fx_hook_noop);
        add(0x80000021u, fx_validate_empty, fx_state_zero, kAllPoints, 0, fx_hook_rec<0x80000021u>);
        add(0x80000022u, fx_validate_empty, fx_state_zero, kAllPoints, kPhasePoints, fx_hook_rec<0x80000022u>);
        add(0x80000023u, fx_validate_empty, fx_state_zero, kAllPoints, 0, fx_hook_rec<0x80000023u>);
        add(0x80000024u, fx_validate_empty, fx_state_zero, kAllPoints, 0, fx_hook_rec<0x80000024u>);
        for (uint32_t pt = 0; pt < PT_COUNT_V11; ++pt) r33[0x80000024u - kFxR33Base].table_order[pt] = 1;  // “已列项”
        add(0x80000025u, fx_validate_size<8>, fx_state_zero, kAllPoints, 0, fx_hook_posrec<0x80000025u>);
        add(0x80000026u, fx_validate_size<8>, fx_state_zero, kAllPoints, 0, fx_hook_posrec<0x80000026u>);
        add(0x80000027u, fx_validate_empty, fx_state_zero, (1u << PT_P2) | (1u << PT_P4), 0, fx_hook_frame);
        r33[0x80000027u - kFxR33Base].validate_frame = fx_validate_frame_dx;
        add(0x80000028u, fx_validate_empty, fx_state_zero, 0, 0, fx_hook_noop);
        r33[0x80000028u - kFxR33Base].validate_frame = fx_validate_frame_fail;
        add(0x80000029u, fx_validate_empty, fx_state_8, (1u << PT_K2) | (1u << PT_P4), 0, fx_hook_s);
        r33[0x80000029u - kFxR33Base].state_class = StateClass::S;
        r33[0x80000029u - kFxR33Base].check_loaded_state = fx_check_s;
        add(0x8000002Au, fx_validate_size<8>, fx_state_12, 1u << PT_P4, 0, fx_hook_h);
        r33[0x8000002Au - kFxR33Base].state_class = StateClass::H;
        r33[0x8000002Au - kFxR33Base].init_state = fx_init_h;
        r33[0x8000002Au - kFxR33Base].check_loaded_state = fx_check_h;
        add(0x80000030u, fx_validate_size<20>, fx_state_zero, 1u << PT_K1, 0, fx_hook_k1);
        add(0x80000031u, fx_validate_empty, fx_state_zero, 1u << PT_F1, 0, fx_hook_f1);
        add(0x80000032u, fx_validate_size<16>, fx_state_zero, 1u << PT_K3, 0, fx_hook_k3);
        add(0x80000033u, fx_validate_size<28>, fx_state_zero, kPhasePoints, 0, fx_hook_move);
        add(0x80000034u, fx_validate_size<20>, fx_state_zero, 1u << PT_K2, 0, fx_hook_k2);
        add(0x80000035u, fx_validate_size<16>, fx_state_zero, 1u << PT_H1, 0, fx_hook_h1);
        add(0x80000036u, fx_validate_size<8>, fx_state_zero, 1u << PT_V1, 0, fx_hook_v1);
        add(0x80000037u, fx_validate_size<16>, fx_state_zero, 1u << PT_C_INLINE, 0, fx_hook_cinl);
        add(0x80000038u, fx_validate_size<16>, fx_state_zero, 1u << PT_D_INLINE, 0, fx_hook_dinl);
    }
};
const Fixtures& fixtures() {
    static const Fixtures f;  // 函数内静态：线程安全，不分配堆
    return f;
}
#endif

}  // namespace

const ExtDescriptor* find(uint32_t id) {
#if defined(MIYURA_ENABLE_TEST_FIXTURES)
    {
        const Fixtures& f = fixtures();
        if (id == 0x80000001u) return &f.empty;
        if (id == 0x80000002u) return &f.fail_h1;
        if (id == 0x80000003u) return &f.over;
        if (id == 0x80000010u) return &f.topo_hot;
        if (id == 0x80000011u) return &f.class_h;
        if (id == 0x80000012u) return &f.class_s;
        if (id >= 0x80000100u && id < 0x80000140u) return &f.big[id - 0x80000100u];
        if (id >= kFxR33Base && id < kFxR33Base + kFxR33Count && f.r33[id - kFxR33Base].id == id)
            return &f.r33[id - kFxR33Base];
    }
#endif
    if (id >= 1u && id <= kRegistryCount) return kRegistry[id - 1u]();
    return nullptr;
}

const ExtDescriptor* find(uint32_t id, uint32_t version) {
    const ExtDescriptor* d = find(id);
    if (d == nullptr) return nullptr;
    if (d->version == version) return d;
    return (id >= 1u && id <= kRegistryCount) ? extra_version(id, version) : nullptr;
}

const MiyuraExtensionVersion* supported_list(uint32_t* count) {
    // 只列已实现的有效核心发布扩展；夹具、预留、撤回与私有扩展永不列出。计数 0 时为 NULL。
    static const SupportedList list;
    *count = list.n;
    return list.n ? list.v : nullptr;
}

uint64_t total_state_bytes(const MiyuraInstanceConfig* cfg) {
    uint64_t sum = 0;
    for (uint32_t i = 0; i < cfg->extension_count; ++i) {
        const uint8_t* base = reinterpret_cast<const uint8_t*>(cfg->extensions);
        const MiyuraExtensionSelection* e = reinterpret_cast<const MiyuraExtensionSelection*>(
            base + static_cast<size_t>(i) * cfg->extensions[0].struct_size);
        const ExtDescriptor* d = find(e->extension_id, e->version);
        if (d && d->state_bytes) sum += d->state_bytes(cfg, static_cast<const uint8_t*>(e->params), e->params_bytes);
    }
    return sum;
}

uint32_t sgex_region_bytes(const ExtTable& t) {
    if (t.count == 0) return 0;
    return 8u + 12u * t.count + t.ext_region_state_bytes;
}

void table_build(const MiyuraInstanceConfig* cfg, uint32_t state_base_offset, uint8_t* arena, ExtTable* out) {
    ExtTable& t = *out;
    t = ExtTable{};
    t.count = cfg->extension_count;
    if (t.count == 0) return;
    const uint8_t* ebase = reinterpret_cast<const uint8_t*>(cfg->extensions);
    const uint32_t stride = cfg->extensions[0].struct_size;
    // 先收集条目并按 extension_id 升序插入（配置已通过 ⑨(d)，id 互异）
    const MiyuraExtensionSelection* src[MIYURA_MAX_EXTENSIONS];
    uint32_t n = 0;
    for (uint32_t i = 0; i < t.count; ++i) {
        const MiyuraExtensionSelection* e = reinterpret_cast<const MiyuraExtensionSelection*>(ebase + static_cast<size_t>(i) * stride);
        uint32_t j = n++;
        while (j > 0 && src[j - 1]->extension_id > e->extension_id) {
            src[j] = src[j - 1];
            --j;
        }
        src[j] = e;
    }
    uint64_t params_total = 0;
    for (uint32_t i = 0; i < n; ++i) params_total += src[i]->params_bytes;
    uint32_t state_off = state_base_offset;
    uint32_t poff = 0;
    for (uint32_t i = 0; i < n; ++i) {
        ExtSlot& s = t.slots[i];
        const MiyuraExtensionSelection* e = src[i];
        s.d = find(e->extension_id, e->version);
        s.params_bytes = e->params_bytes;
        s.params = arena + poff;
        s.params_staging = arena + params_total + poff;
        if (e->params_bytes) {
            std::memcpy(s.params, e->params, e->params_bytes);
            std::memcpy(s.params_staging, e->params, e->params_bytes);
        }
        poff += e->params_bytes;
        uint64_t sb = (s.d && s.d->state_bytes) ? s.d->state_bytes(cfg, s.params, s.params_bytes) : 0u;
        s.state_bytes = static_cast<uint32_t>(sb);
        s.state_offset = state_off;
        state_off += s.state_bytes;
        t.ext_region_state_bytes += s.state_bytes;
        s.topology_bytes = (s.d && s.d->topology_bytes) ? s.d->topology_bytes(s.params, s.params_bytes) : 0u;
        if (s.d && s.d->intro_minor > t.abi_minor) t.abi_minor = s.d->intro_minor;
    }
    // 每个扩展点的调度清单：已列表项按表序，其后未列表项按编号升序；与 extensions[] 排列无关
    for (uint32_t pt = 0; pt < PT_COUNT; ++pt) {
        uint8_t list[MIYURA_MAX_EXTENSIONS];
        uint32_t cnt = 0;
        auto key = [&](uint32_t idx) {
            uint32_t o = t.slots[idx].d->table_order[pt];
            return o == 0 ? 0xFFFFFFFFu : o;
        };
        for (uint32_t i = 0; i < n; ++i) {
            if (!t.slots[i].d || !(t.slots[i].d->point_mask & (1u << pt))) continue;
            uint32_t j = cnt++;
            // slots 已按 id 升序，稳定插入保证同键按编号升序
            while (j > 0 && key(list[j - 1]) > key(i)) {
                list[j] = list[j - 1];
                --j;
            }
            list[j] = static_cast<uint8_t>(i);
        }
        t.dispatch_count[pt] = static_cast<uint8_t>(cnt);
        for (uint32_t i = 0; i < cnt; ++i) t.dispatch[pt][i] = list[i];
    }
}

namespace {
void call_slot(MiyuraInstance* inst, Point pt, uint8_t* state, uint32_t chain,
               const MiyuraExtensionFrameBlock* const* frame_blocks_by_slot, bool warmup_round, void* point_data,
               uint32_t si) {
    const ExtSlot& s = inst->ext.slots[si];
    if (!s.d || !s.d->hook) return;
    HookCtx ctx{};
    ctx.inst = inst;
    ctx.state = state;
    ctx.chain = chain;
    ctx.params = s.params;
    ctx.params_bytes = s.params_bytes;
    ctx.ext_state = s.state_bytes ? state + s.state_offset : nullptr;
    ctx.ext_state_bytes = s.state_bytes;
    ctx.frame_block = (frame_blocks_by_slot && !warmup_round) ? frame_blocks_by_slot[si] : nullptr;
    ctx.warmup_round = warmup_round;
    ctx.point_data = point_data;
    ctx.scratch = s.scratch;
    s.d->hook(pt, ctx);
}
}  // namespace

void dispatch(MiyuraInstance* inst, Point pt, uint8_t* state, uint32_t chain,
              const MiyuraExtensionFrameBlock* const* frame_blocks_by_slot, bool warmup_round, void* point_data,
              const uint32_t* mark_ix, uint32_t mark_n) {
    const ExtTable& t = inst->ext;
    const uint32_t n = t.dispatch_count[pt];
    if (n == 0) return;  // 表空：零操作
    for (uint32_t i = 0; i < n; ++i) {
        const uint32_t si = t.dispatch[pt][i];
        call_slot(inst, pt, state, chain, frame_blocks_by_slot, warmup_round, point_data, si);
        if (mark_n != 0 && inst->dtrack.on && t.slots[si].d) {
            const StateView S = make_state_view(inst->layout, state);
            const uint8_t code = diag_phase_code(pt, t.slots[si].d->id);
            for (uint32_t k = 0; k < mark_n; ++k) dmark_node(inst, S, mark_ix[k], code);
        }
    }
}

void dispatch_phase(MiyuraInstance* inst, Point pt, uint8_t* state, bool group_only, bool warmup_round,
                    void* point_data) {
    const ExtTable& t = inst->ext;
    const uint32_t n = t.dispatch_count[pt];
    if (n == 0) return;  // 表空：零操作
    const Model& m = inst->model;
    for (uint32_t i = 0; i < n; ++i) {
        const uint32_t si = t.dispatch[pt][i];
        const ExtSlot& s = t.slots[si];
        if (!s.d || !s.d->hook) continue;
        if (s.d->whole_instance_mask & (1u << pt)) {
            call_slot(inst, pt, state, MIYURA_INDEX_NONE, inst->frame_blocks_by_slot, warmup_round, point_data, si);
        } else {
            for (uint32_t c = 0; c < m.M; ++c) {
                if (group_only && !m.chains[c].in_group) continue;
                call_slot(inst, pt, state, c, inst->frame_blocks_by_slot, warmup_round, point_data, si);
            }
        }
        if (inst->dtrack.on)  // 按挂接位置与扩展编号记最后改写者（只读比对）
            dmark_all(inst, make_state_view(inst->layout, state), diag_phase_code(pt, s.d->id));
    }
}

}  // namespace ext
}  // namespace miyura
