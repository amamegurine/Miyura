// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 实例的一次性连续分配、状态块布局与初态。
#include "core/myr_instance.h"
#include "core/myr_digest.h"
#include "core/myr_stats.h"

#include <cstring>
#include <new>

namespace miyura {
namespace {

inline uint32_t align_up(uint32_t v, uint32_t a) { return (v + a - 1) & ~(a - 1); }

}  // namespace

StateLayout make_state_layout(const ModelCounts& c) {
    StateLayout L{};
    uint32_t off = 0;
    auto take = [&off](uint32_t bytes, uint32_t align) {
        off = align_up(off, align);
        uint32_t r = off;
        off += bytes;
        return r;
    };
    L.completed_steps = take(8, 8);
    L.deferred_warmup = take(4, 4);
    L.has_interp = take(1, 1);
    L.has_prev_ext = take(1, 1);
    L.model_digest = take(32, 1);
    L.config_digest = take(32, 1);
    L.chain_flags = take(c.M * CF_COUNT, 1);
    L.cache_valid = take(c.M * 2 * 4, 4);
    L.cache_type = take(c.total_colliders * 4, 4);
    L.float_begin = align_up(off, 16);
    off = L.float_begin;
    const uint32_t T = c.total_nodes, TT = c.total_terminals;
    L.accumulator = take(4, 4);
    L.prev_ext = take(c.M_ext * 64, 4);
    L.snap_pos = take(T * 12, 4);
    L.snap_mu = take(T * 64, 4);
    L.snap_ms = take(T * 64, 4);
    L.snap_tu = take(TT * 64, 4);
    L.snap_ts = take(TT * 64, 4);
    L.m_prev = take(c.M * 64, 4);
    L.warm_dt = take(c.M * 4, 4);
    L.mc_override = take(c.M * 4, 4);
    L.p = take(T * 12, 4);
    L.p_prev = take(T * 12, 4);
    L.v = take(T * 12, 4);
    L.hit_count = take(T * 4, 4);
    L.friction = take(T * 4, 4);
    L.p_rst = take(T * 12, 4);
    L.v_rst = take(T * 12, 4);
    L.f_ext = take(T * 12, 4);
    L.mat_u = take(T * 64, 4);
    L.mat_s = take(T * 64, 4);
    L.term_u = take(TT * 64, 4);
    L.term_s = take(TT * 64, 4);
    L.cache = take(c.total_colliders * CACHE_FLOATS * 4, 4);
    L.float_end = align_up(off, 16);  // 末尾填充按浮点 +0 处理（全零字节），不影响非有限检查
    return L;
}

StateView make_state_view(const StateLayout& L, uint8_t* b) {
    StateView v;
    v.base = b;
    v.completed_steps = reinterpret_cast<uint64_t*>(b + L.completed_steps);
    v.deferred_warmup = reinterpret_cast<int32_t*>(b + L.deferred_warmup);
    v.has_interp = b + L.has_interp;
    v.has_prev_ext = b + L.has_prev_ext;
    v.model_digest = b + L.model_digest;
    v.config_digest = b + L.config_digest;
    v.chain_flags = b + L.chain_flags;
    v.cache_valid = reinterpret_cast<uint32_t*>(b + L.cache_valid);
    v.cache_type = reinterpret_cast<uint32_t*>(b + L.cache_type);
    v.accumulator = reinterpret_cast<float*>(b + L.accumulator);
    v.prev_ext = reinterpret_cast<M4*>(b + L.prev_ext);
    v.snap_pos = reinterpret_cast<V3*>(b + L.snap_pos);
    v.snap_mu = reinterpret_cast<M4*>(b + L.snap_mu);
    v.snap_ms = reinterpret_cast<M4*>(b + L.snap_ms);
    v.snap_tu = reinterpret_cast<M4*>(b + L.snap_tu);
    v.snap_ts = reinterpret_cast<M4*>(b + L.snap_ts);
    v.m_prev = reinterpret_cast<M4*>(b + L.m_prev);
    v.warm_dt = reinterpret_cast<float*>(b + L.warm_dt);
    v.mc_override = reinterpret_cast<float*>(b + L.mc_override);
    v.p = reinterpret_cast<V3*>(b + L.p);
    v.p_prev = reinterpret_cast<V3*>(b + L.p_prev);
    v.v = reinterpret_cast<V3*>(b + L.v);
    v.hit_count = reinterpret_cast<float*>(b + L.hit_count);
    v.friction = reinterpret_cast<float*>(b + L.friction);
    v.p_rst = reinterpret_cast<V3*>(b + L.p_rst);
    v.v_rst = reinterpret_cast<V3*>(b + L.v_rst);
    v.f_ext = reinterpret_cast<V3*>(b + L.f_ext);
    v.mat_u = reinterpret_cast<M4*>(b + L.mat_u);
    v.mat_s = reinterpret_cast<M4*>(b + L.mat_s);
    v.term_u = reinterpret_cast<M4*>(b + L.term_u);
    v.term_s = reinterpret_cast<M4*>(b + L.term_s);
    v.cache = reinterpret_cast<float*>(b + L.cache);
    return v;
}

MiyuraInstance* instance_create(const MiyuraInstanceConfig* cfg, const ModelCounts& c) {
    StateLayout L = make_state_layout(c);
    // 状态块 = [1.0 基础区][扩展私有状态]；配置已通过 ⑨(h2)，总和必在 uint32 内
    const uint32_t ext_state_bytes = static_cast<uint32_t>(ext::total_state_bytes(cfg));
    const uint32_t state_bytes = L.float_end + ext_state_bytes;
    uint64_t params_total = 0;
    for (uint32_t i = 0; i < cfg->extension_count; ++i) {
        const uint8_t* eb = reinterpret_cast<const uint8_t*>(cfg->extensions);
        params_total += reinterpret_cast<const MiyuraExtensionSelection*>(eb + static_cast<size_t>(i) * cfg->extensions[0].struct_size)->params_bytes;
    }
    // 扩展拓扑投影暂存区大小：各扩展投影长度的最大值（创建期一次预留，两半）
    uint32_t topo_max = 0;
    for (uint32_t i = 0; i < cfg->extension_count; ++i) {
        const uint8_t* eb = reinterpret_cast<const uint8_t*>(cfg->extensions);
        const MiyuraExtensionSelection* e =
            reinterpret_cast<const MiyuraExtensionSelection*>(eb + static_cast<size_t>(i) * cfg->extensions[0].struct_size);
        const ext::ExtDescriptor* d = ext::find(e->extension_id, e->version);
        if (d && d->topology_bytes) {
            const uint32_t tb = d->topology_bytes(static_cast<const uint8_t*>(e->params), e->params_bytes);
            if (tb > topo_max) topo_max = tb;
        }
    }
    // 扩展帧内工作区（不入状态块）总字节，按 extensions[] 下标逐项 16 字节对齐
    uint64_t scratch_total = 0;
    for (uint32_t i = 0; i < cfg->extension_count; ++i) {
        const uint8_t* eb = reinterpret_cast<const uint8_t*>(cfg->extensions);
        const MiyuraExtensionSelection* e =
            reinterpret_cast<const MiyuraExtensionSelection*>(eb + static_cast<size_t>(i) * cfg->extensions[0].struct_size);
        const ext::ExtDescriptor* d = ext::find(e->extension_id, e->version);
        if (d && d->scratch_bytes)
            scratch_total += align_up(d->scratch_bytes(cfg, static_cast<const uint8_t*>(e->params), e->params_bytes), 16);
    }
    uint32_t off = align_up(static_cast<uint32_t>(sizeof(MiyuraInstance)), 16);
    auto take = [&off](uint64_t bytes) {
        uint32_t r = off;
        off = align_up(off + static_cast<uint32_t>(bytes), 16);
        return r;
    };
    uint32_t o_chains = take(sizeof(ChainParam) * c.M);
    uint32_t o_nodes = take(sizeof(NodeParam) * c.total_nonroot);
    uint32_t o_coll = take(sizeof(ColliderParam) * c.total_colliders);
    uint32_t o_comp = take(sizeof(NodeRefI) * c.total_companions);
    uint32_t o_bones = take(sizeof(uint32_t) * c.n_bones);
    uint32_t o_state = take(state_bytes);
    uint32_t o_cand = take(state_bytes);
    uint32_t o_slots = take(sizeof(void*) * c.n_bones);
    uint32_t o_seen = take(c.n_bones);
    // ---- v1.1 预留区（create 之后全部入口零堆分配）----
    uint32_t o_stats = take(sizeof(ChainStats) * c.M);        // 已提交帧统计记录
    uint32_t o_stats_c = take(sizeof(ChainStats) * c.M);      // 候选帧统计记录
    uint32_t o_st_chains = take(sizeof(ChainParam) * c.M);    // 热更新暂存模型（与 model 同形）
    uint32_t o_st_nodes = take(sizeof(NodeParam) * c.total_nonroot);
    uint32_t o_st_coll = take(sizeof(ColliderParam) * c.total_colliders);
    uint32_t o_st_comp = take(sizeof(NodeRefI) * c.total_companions);
    uint32_t o_st_bones = take(sizeof(uint32_t) * c.n_bones);
    uint32_t o_params = take(2 * params_total);                // 扩展参数块 current + staging
    uint32_t o_fblocks = take(sizeof(void*) * cfg->extension_count);  // 每帧块指针（按槽位）
    uint32_t o_topo = take(2ull * topo_max);                          // 拓扑投影暂存区（两半）
    uint32_t o_scratch = take(scratch_total);                         // 扩展帧内工作区
    // 残差诊断工作区（与 diag_flags 取值无关，一律预留）
    uint32_t o_d_snap = take(sizeof(V3) * c.total_nodes);
    uint32_t o_d_writer = take(c.total_nodes);
    uint32_t o_d_ldes = take(sizeof(float) * c.total_nodes);
    uint32_t o_d_hexc = take(sizeof(float) * c.total_nodes);
    uint32_t o_d_jw = take(c.M);
    uint32_t o_d_rst = take(c.M);
    uint32_t o_d_root = take(sizeof(M4) * c.M);
    uint32_t o_d_mfz = take(sizeof(M4) * c.total_nodes);
#if defined(MIYURA_ENABLE_TEST_FIXTURES)
    uint32_t o_seed = take(sizeof(ChainStats) * c.M);
#endif
    const uint32_t total = off;

    void* mem = ::operator new(total, std::align_val_t(16), std::nothrow);
    if (mem == nullptr) return nullptr;
    std::memset(mem, 0, total);
    uint8_t* b = static_cast<uint8_t*>(mem);
    MiyuraInstance* inst = new (mem) MiyuraInstance();
    inst->guard.store(0u);
    inst->alloc_bytes = total;
    inst->run_mode = cfg->run_mode;
    inst->profile_version = cfg->profile_version;
    inst->ta = cfg->time_adapter;
    inst->model.chains = reinterpret_cast<ChainParam*>(b + o_chains);
    inst->model.nodes = reinterpret_cast<NodeParam*>(b + o_nodes);
    inst->model.colliders = reinterpret_cast<ColliderParam*>(b + o_coll);
    inst->model.companions = reinterpret_cast<NodeRefI*>(b + o_comp);
    inst->model.bones = reinterpret_cast<uint32_t*>(b + o_bones);
    build_model(cfg->model, cfg, c, &inst->model);
    inst->layout = L;
    inst->state_bytes = state_bytes;
    inst->state = b + o_state;
    inst->candidate = b + o_cand;
    inst->bone_slots = reinterpret_cast<const MiyuraBoneTransform**>(b + o_slots);
    inst->bone_seen = b + o_seen;
    inst->stats.chains = reinterpret_cast<ChainStats*>(b + o_stats);
    inst->stats_candidate.chains = reinterpret_cast<ChainStats*>(b + o_stats_c);
    inst->model_staging.chains = reinterpret_cast<ChainParam*>(b + o_st_chains);
    inst->model_staging.nodes = reinterpret_cast<NodeParam*>(b + o_st_nodes);
    inst->model_staging.colliders = reinterpret_cast<ColliderParam*>(b + o_st_coll);
    inst->model_staging.companions = reinterpret_cast<NodeRefI*>(b + o_st_comp);
    inst->model_staging.bones = reinterpret_cast<uint32_t*>(b + o_st_bones);
    inst->frame_blocks_by_slot = reinterpret_cast<const MiyuraExtensionFrameBlock**>(b + o_fblocks);
    inst->topo_scratch = b + o_topo;
    inst->topo_half = topo_max;
    inst->dtrack.flags = config_diag_flags(cfg);
    inst->dtrack.on = 0;
    inst->dtrack.snap = reinterpret_cast<V3*>(b + o_d_snap);
    inst->dtrack.writer = b + o_d_writer;
    inst->dtrack.ldes = reinterpret_cast<float*>(b + o_d_ldes);
    inst->dtrack.hexc = reinterpret_cast<float*>(b + o_d_hexc);
    inst->dtrack.jw_ran = b + o_d_jw;
    inst->dtrack.reset_done = b + o_d_rst;
    inst->dtrack.root_basis = reinterpret_cast<M4*>(b + o_d_root);
    inst->dtrack.mat_frozen = reinterpret_cast<M4*>(b + o_d_mfz);
#if defined(MIYURA_ENABLE_TEST_FIXTURES)
    inst->test_frame_error_sink = nullptr;
    inst->test_ext_trace = nullptr;
    inst->test_stats_seed = reinterpret_cast<ChainStats*>(b + o_seed);
    inst->test_stats_seed_valid = 0;
#endif
    ext::table_build(cfg, L.float_end, b + o_params, &inst->ext);
    {  // 按槽位分配帧内工作区（与 scratch_total 同一求和次序无关：每槽各自 16 字节对齐、首尾相接）
        uint32_t so = o_scratch;
        for (uint32_t i = 0; i < inst->ext.count; ++i) {
            ext::ExtSlot& sl = inst->ext.slots[i];
            sl.scratch_bytes = (sl.d && sl.d->scratch_bytes) ? sl.d->scratch_bytes(cfg, sl.params, sl.params_bytes) : 0u;
            sl.scratch = sl.scratch_bytes ? b + so : nullptr;
            so = align_up(so + sl.scratch_bytes, 16);
        }
    }

    digests_init(inst, cfg);  // 五项摘要缓存；拓扑两项此后恒定，三项全量/参数摘要随热更新重算
    state_init(inst, inst->state);
    StateView sv = make_state_view(L, inst->state);
    // 基础区内嵌的创建期摘要（1.0 布局的一部分，随状态块冻结，不随热更新改变；兼容判定不再使用）
    std::memcpy(sv.model_digest, inst->digests.model_digest, 32);
    std::memcpy(sv.config_digest, inst->digests.config_ext_digest, 32);
    stats_reset_committed(inst, MIYURA_STATS_SOURCE_CREATE, 0);  // 创建置 source = 0 全零
    return inst;
}

void instance_destroy(MiyuraInstance* inst) {
    inst->~MiyuraInstance();
    ::operator delete(static_cast<void*>(inst), std::align_val_t(16));
}

// 初态（逐字段清单、答复）：位置、前帧位置、速度、内置恢复姿态、碰撞计数、外力冲量缓存、
// 碰撞缓存置零；节点/终端输出矩阵与各链 M_prev 取单位阵；动态节点摩擦 1.0f；pending_advance 激活；
// 其余生命周期标志、计数与时间适配层字段全零（立即预热列）。
void state_init(MiyuraInstance* inst, uint8_t* state) {
    const Model& m = inst->model;
    uint8_t digests[64];
    StateView sv = make_state_view(inst->layout, state);
    std::memcpy(digests, sv.model_digest, 32);
    std::memcpy(digests + 32, sv.config_digest, 32);
    std::memset(state, 0, inst->state_bytes);
    std::memcpy(sv.model_digest, digests, 32);
    std::memcpy(sv.config_digest, digests + 32, 32);
    const M4 I = m4_identity();
    for (uint32_t i = 0; i < m.total_nodes; ++i) { sv.mat_u[i] = I; sv.mat_s[i] = I; sv.friction[i] = 1.0f; }
    for (uint32_t i = 0; i < m.total_terminals; ++i) { sv.term_u[i] = I; sv.term_s[i] = I; }
    for (uint32_t c = 0; c < m.M; ++c) {
        sv.m_prev[c] = I;
        sv.chain_flags[c * CF_COUNT + CF_PENDING_ADVANCE] = 1;
    }
    // 扩展私有状态：清洁/初始值（缺省全零，已由 memset 完成）
    for (uint32_t i = 0; i < inst->ext.count; ++i) {
        const ext::ExtSlot& sl = inst->ext.slots[i];
        if (sl.d && sl.d->init_state && sl.state_bytes)
            sl.d->init_state(inst, sl.params, sl.params_bytes, state + sl.state_offset, sl.state_bytes);
    }
}

namespace {
inline bool words_finite(const uint8_t* base, uint32_t bytes) {
    const uint32_t* f = reinterpret_cast<const uint32_t*>(base);
    const uint32_t n = bytes / 4;
    for (uint32_t i = 0; i < n; ++i)
        if ((f[i] & 0x7f800000u) == 0x7f800000u) return false;
    return true;
}
}  // namespace

// 只扫基础区浮点段与各扩展布局声明为 float 的私有状态字段。
// 扩展描述符 float_stride == 0 表示整段私有状态均为 float；否则私有状态按 float_stride 字节的记录排布，
// 每条记录内仅 [float_off, float_off + float_len) 为 float，其余为整数字段，不参与扫描。
bool state_all_finite(const MiyuraInstance* inst, const uint8_t* state) {
    const StateLayout& L = inst->layout;
    if (!words_finite(state + L.float_begin, L.float_end - L.float_begin)) return false;
    for (uint32_t i = 0; i < inst->ext.count; ++i) {
        const ext::ExtSlot& sl = inst->ext.slots[i];
        const uint8_t* st = state + sl.state_offset;
        if (sl.d->state_finite != nullptr) {  // 扩展自定扫描（X11）
            if (!sl.d->state_finite(inst, sl.params, sl.params_bytes, st, sl.state_bytes)) return false;
            continue;
        }
        const uint32_t stride = sl.d->float_stride;
        if (stride == 0) {
            if (!words_finite(st, sl.state_bytes)) return false;
            continue;
        }
        for (uint32_t o = 0; o + stride <= sl.state_bytes; o += stride)
            if (!words_finite(st + o + sl.d->float_off, sl.d->float_len)) return false;
    }
    return true;
}

MiyuraStatus test_inject_node_state(MiyuraInstance* inst, uint32_t chain, uint32_t node, V3 p, V3 p_prev, V3 v) {
#if defined(MIYURA_ENABLE_TEST_FIXTURES)
    if (inst == nullptr) return MIYURA_ERR_NULL_POINTER;
    GuardScope g(inst);
    if (!g.held) return MIYURA_ERR_INSTANCE_IN_USE;
    if (chain >= inst->model.M) return MIYURA_ERR_INVALID_ARGUMENT;
    const ChainParam& ch = inst->model.chains[chain];
    if (node < 1u || node >= ch.N) return MIYURA_ERR_INVALID_ARGUMENT;
    const float all[9] = {p.x, p.y, p.z, p_prev.x, p_prev.y, p_prev.z, v.x, v.y, v.z};
    for (float f : all)
        if (!is_finite(f)) return MIYURA_ERR_INVALID_DOMAIN;
    StateView S = make_state_view(inst->layout, inst->state);
    const uint32_t ix = ch.flat + node;
    S.p[ix] = p;
    S.p_prev[ix] = p_prev;
    S.v[ix] = v;
    return MIYURA_OK;
#else
    (void)inst;
    (void)chain;
    (void)node;
    (void)p;
    (void)p_prev;
    (void)v;
    return MIYURA_ERR_UNSUPPORTED_VERSION;
#endif
}

}  // namespace miyura
