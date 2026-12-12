// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 提交后残差诊断的实现。见 residual.h。
#include "core/myr_residual.h"

#include "core/myr_collision.h"
#include "core/myr_ext.h"
#include "core/myr_stages.h"

namespace miyura {

void dmark_chain(MiyuraInstance* inst, const StateView& S, uint32_t c, uint8_t code) {
    if (!inst->dtrack.on) return;
    const ChainParam& ch = inst->model.chains[c];
    for (uint32_t i = 1; i < ch.N; ++i) dmark_node(inst, S, ch.flat + i, code);
}

void dmark_all(MiyuraInstance* inst, const StateView& S, uint8_t code) {
    if (!inst->dtrack.on) return;
    for (uint32_t c = 0; c < inst->model.M; ++c) dmark_chain(inst, S, c, code);
}

uint8_t diag_phase_code(uint32_t point, uint32_t ext_id) {
    if (point == ext::PT_P2) {
        if (ext_id == 10u) return WR_X10;
        if (ext_id == 2u) return WR_X2;
        if (ext_id == 3u) return WR_X3;
    } else if (point == ext::PT_P3) {
        if (ext_id == 9u) return WR_P3;
        if (ext_id == 11u) return WR_C4;
    } else if (point == ext::PT_C_INLINE) {  // 6 / 8 只给 X4，其余扩展记 19
        if (ext_id == 4u) return WR_X4C;
    } else if (point == ext::PT_D_INLINE) {
        if (ext_id == 4u) return WR_X4D;
    }
    return WR_OTHER;
}

void diag_step_begin(Ctx& x) {
    DiagTrack& t = x.inst->dtrack;
    t.on = (x.o.stats != nullptr && !x.o.warmup && (t.flags & MIYURA_DIAG_RESIDUALS) != 0) ? 1 : 0;
    if (!t.on) return;
    const Model& m = x.m;
    for (uint32_t j = 0; j < m.total_nodes; ++j) {
        t.snap[j] = x.S.p[j];
        t.writer[j] = WR_NONE;
        t.ldes[j] = 0.0f;
        t.hexc[j] = 0.0f;
    }
    for (uint32_t c = 0; c < m.M; ++c) {
        t.jw_ran[c] = 0;
        t.reset_done[c] = 0;
    }
}

namespace {

// 门限 τ_f（族 0..8）
constexpr float kTau[DIAG_FAMILIES] = {0.0005f, 0.0005f, 0.0005f, 0.001f, 0.001f, 0.0005f, 0.0005f, 0.0005f, 0.0005f};
// 本族码集（按码的位掩码）
constexpr uint32_t bitc(uint32_t a) { return 1u << a; }
constexpr uint32_t kOwn[DIAG_FAMILIES] = {
    bitc(7) | bitc(11), bitc(9) | bitc(11), bitc(1) | bitc(13), bitc(1) | bitc(14) | bitc(17), bitc(14),
    bitc(6) | bitc(8) | bitc(15), bitc(4), bitc(3), bitc(2)};

inline void sat_inc(uint32_t* v, uint32_t* sat_mask, uint32_t bit) {
    if (*v == 0xFFFFFFFFu) {
        *sat_mask |= (1u << bit);
        return;
    }
    *v += 1u;
}

// 一族一链一步的累计
void accumulate(ChainStats& cs, uint32_t f, float val, uint8_t code) {
    const uint32_t bit = 1u << f;
    if (!(cs.residual_mask & bit) || val > cs.max_residual[f]) {  // 多内部步：取最大，同值取最早的步
        cs.max_residual[f] = val;
        cs.worst_writer[f] = code;
    }
    cs.residual_mask |= bit;
    if (val > kTau[f]) {
        sat_inc(&cs.viol_count[f], &cs.saturation_mask, 9u + f);
        if (code != WR_NONE && !(kOwn[f] & (1u << code))) sat_inc(&cs.conflict_count, &cs.saturation_mask, 21u);
    }
}

// 最差节点：最大值所在节点，同值取下标最小者（调用方按节点下标升序提交）
struct Best {
    bool any = false;
    float val = 0.0f;
    uint32_t node = 0;
    void put(float v, uint32_t i) {
        if (!any || v > val || (v == val && i < node)) {
            any = true;
            val = v;
            node = i;
        }
    }
};

inline float vlen(V3 d) { return sqrt_f32(len2(d)); }

// 对单个静态缓存条目（命中写 Δp）
bool point_entry(const float* e, uint32_t type, V3 p, float r, V3* dp) {
    if (type == 5) {
        M4 MA;
        for (int k2 = 0; k2 < 16; ++k2) MA.m[k2] = e[k2];
        return point_obb(p, MA, V3{e[16], e[17], e[18]}, V3{e[19], e[20], e[21]}, r + e[22], dp);
    }
    const float R = r + e[6];
    const V3 A{e[0], e[1], e[2]}, B{e[3], e[4], e[5]};
    switch (type) {
        case 1: return point_sphere(p, A, R, dp);
        case 2: return point_capsule(p, A, B, R, dp);
        case 3: return point_plane(p, A, B, R, dp);
        case 4: return point_ellipsoid(p, A, B, R, dp);
        default: return false;
    }
}

// 族 0：静态点接触（阶段 C 的适用条件：Δt_eff > 0、skip_static_collision == 0；二级环境层随开关；门限节点 i）
void fam_point(const Ctx& x, uint32_t c, Best* b) {
    const ChainParam& ch = x.m.chains[c];
    const MiyuraChainFrameControl& cc = x.cc(c);
    if (!(x.dt_eff > 0.0f) || cc.skip_static_collision != 0) return;
    for (uint32_t i = 1; i < ch.N; ++i) {
        const V3 p = x.S.p[ch.flat + i];
        const float r = x.m.node(c, i).r;
        bool app = false;
        float val = 0.0f;
        for (int layer = 1; layer >= 0; --layer) {
            if (layer == 1 && cc.enable_secondary_env != 1) continue;
            const uint32_t first = (layer == 0) ? ch.prim_first : ch.sec_first;
            const uint32_t count = x.S.cache_valid[c * 2 + (layer == 0 ? 0 : 1)];
            for (uint32_t n = 0; n < count; ++n) {
                const uint32_t j = first + n;
                if (point_gate_skip(x.m.colliders[j], i)) continue;  // +
                app = true;
                V3 dp{};
                if (point_entry(x.S.cache + static_cast<size_t>(j) * CACHE_FLOATS, x.S.cache_type[j], p, r, &dp)) {
                    const float d = vlen(dp);
                    if (d > val) val = d;
                }
            }
        }
        if (app) b->put(val, i);
    }
}

// 族 1：静态骨段接触（阶段 D 本步对本链适用：群组管线、Δt_eff > 0、collision_mode != 0、skip_static_collision == 0）
void fam_segment(const Ctx& x, uint32_t c, Best* b) {
    const ChainParam& ch = x.m.chains[c];
    const MiyuraChainFrameControl& cc = x.cc(c);
    if (!ch.in_group || !(x.dt_eff > 0.0f) || ch.collision_mode == 0 || cc.skip_static_collision != 0) return;
    const uint32_t start_i = (ch.collision_mode == 1) ? 2u : 1u;
    const bool p2 = x.inst->profile_version == MIYURA_PROFILE_VERSION_2;
    for (uint32_t i = start_i; i < ch.N; ++i) {
        const V3 S0 = x.S.p[ch.flat + i - 1], S1 = x.S.p[ch.flat + i];
        const float r = x.m.node(c, i).r;
        const V3 H = x.S.p_prev[ch.flat + i];
        bool app = false;
        float val = 0.0f;
        for (int layer = 1; layer >= 0; --layer) {
            if (layer == 1 && cc.enable_secondary_env != 1) continue;
            const uint32_t first = (layer == 0) ? ch.prim_first : ch.sec_first;
            const uint32_t count = x.S.cache_valid[c * 2 + (layer == 0 ? 0 : 1)];
            for (uint32_t n = 0; n < count; ++n) {
                const uint32_t j = first + n;
                if (seg_gate_skip(x.m.colliders[j], i - 1u)) continue;  // +
                const uint32_t type = x.S.cache_type[j];
                if (type != 1 && type != 2 && type != 4) continue;
                app = true;
                float t = 0.0f;
                V3 dp{};
                if (seg_entry_eval(type, x.S.cache + static_cast<size_t>(j) * CACHE_FLOATS, S0, S1, r, p2,
                                   ch.seg_dimless != 0, H, &t, &dp)) {
                    const float d = vlen(dp);
                    if (d > val) val = d;
                }
            }
        }
        if (app) b->put(val, i);
    }
}

}  // namespace

void diag_step_end(Ctx& x) {
    DiagTrack& t = x.inst->dtrack;
    if (!t.on) return;
    const Model& m = x.m;
    ChainStats* rec = x.o.stats;
    for (uint32_t c = 0; c < m.M; ++c) {
        const ChainParam& ch = m.chains[c];
        ChainStats& cs = rec[c];
        auto put = [&](uint32_t f, const Best& b) {
            if (b.any) accumulate(cs, f, b.val, t.writer[ch.flat + b.node]);
        };
        {  // 族 0
            Best b;
            fam_point(x, c, &b);
            put(0, b);
        }
        {  // 族 1
            Best b;
            fam_segment(x, c, &b);
            put(1, b);
        }
        {  // 族 2：地面（提交后的 p0、r0 按规格）
            Best b;
            const float yb = ground_base(x, c);
            for (uint32_t i = 1; i < ch.N; ++i) {
                const float d = (yb + m.node(c, i).r) - x.S.p[ch.flat + i].y;
                b.put(d > 0.0f ? d : 0.0f, i);
            }
            put(2, b);
        }
        if (t.jw_ran[c]) {
            Best b3, b4;
            for (uint32_t i = 1; i < ch.N; ++i) {
                const uint32_t j = ch.flat + i;
                const float Ld = t.ldes[j];
                if (Ld > 0.0f) {  // 族 3：段长下限（相对）
                    const float l = vlen(sub(x.S.p[j], x.S.p[j - 1]));
                    const float d = Ld - l;
                    b3.put((d > 0.0f ? d : 0.0f) / Ld, i);
                }
                b4.put(t.hexc[j], i);  // 族 4：铰链角（执行时记录）
            }
            put(3, b3);
            put(4, b4);
        }
        // 族 5..8：扩展（按槽位；同族多槽合并时取最大，同值取节点下标最小）
        Best fx[DIAG_FAMILIES];
        for (uint32_t si = 0; si < x.inst->ext.count; ++si) {
            const ext::ExtSlot& s = x.inst->ext.slots[si];
            if (!s.d || !s.d->diag_residual || s.d->diag_family >= DIAG_FAMILIES) continue;
            ext::DiagView v{};
            v.inst = x.inst;
            v.state = x.S.base;
            v.chain = c;
            v.params = s.params;
            v.params_bytes = s.params_bytes;
            v.ext_state = s.state_bytes ? x.S.base + s.state_offset : nullptr;
            v.frame_block = x.inst->frame_blocks_by_slot ? x.inst->frame_blocks_by_slot[si] : nullptr;
            v.dt_eff = x.dt_eff;
            v.control = &x.cc(c);
            v.root_basis = t.jw_ran[c] ? &t.root_basis[c] : nullptr;
            v.sec_frame = t.jw_ran[c] ? &t.mat_frozen[ch.flat] : &x.S.mat_u[ch.flat];  // 未执行阶段 E 时矩阵未改写
            v.reset_done = t.reset_done[c] != 0;
            float mx = 0.0f;
            uint32_t nd = 0;
            if (s.d->diag_residual(v, &mx, &nd)) fx[s.d->diag_family].put(mx, nd);
        }
        for (uint32_t f = 5; f < DIAG_FAMILIES; ++f) put(f, fx[f]);
    }
    t.on = 0;
}

}  // namespace miyura
