// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 每链 72 字节私有状态：has_prev_ref（u32）、M_ref_prev（16 × f32，行主序）、fade_remaining（u32）。
#include <cstring>

#include "core/myr_ext_points.h"
#include "core/myr_ext_registry.h"
#include "core/myr_ext_util.h"
#include "core/myr_instance.h"
#include "core/myr_model.h"
#include "math/myr_sfmath.h"
#include "math/myr_vecmath.h"

namespace miyura {
namespace ext {
namespace {

constexpr uint32_t kHdr = 16u;
constexpr uint32_t kRec = 36u;
constexpr uint32_t kStateRec = 72u;

inline uint32_t rd_u(const uint8_t* b, uint32_t off) {
    uint32_t u;
    std::memcpy(&u, b + off, 4);
    return u;
}
inline float rd_f(const uint8_t* b, uint32_t off) {
    float f;
    std::memcpy(&f, b + off, 4);
    return f;
}
inline void wr_u(uint8_t* b, uint32_t off, uint32_t u) { std::memcpy(b + off, &u, 4); }

MiyuraStatus fail(ExtErr* e, MiyuraStatus st, uint32_t code, int32_t el, int32_t ch) {
    e->status = st;
    e->local_code = code;
    e->element_index = el;
    e->chain_index = ch;
    e->node_index = -1;
    return st;
}

// L6：有限、符号位为 0（拒收 -0.0f）、不超过上界
inline bool in_domain(float f, float hi) {
    uint32_t u;
    std::memcpy(&u, &f, 4);
    if ((u & 0x80000000u) != 0u) return false;
    if ((u & 0x7f800000u) == 0x7f800000u) return false;
    return f <= hi;
}

MiyuraStatus x5_validate(const MiyuraInstanceConfig* cfg, ValidateCtx* vctx, const uint8_t* p, uint32_t bytes, ExtErr* err) {
    // L1
    if (bytes < kHdr) return fail(err, MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001u, -1, -1);
    const uint32_t ss = rd_u(p, 0), cc = rd_u(p, 4);
    const uint64_t want = 16ULL + 36ULL * static_cast<uint64_t>(cc);
    if (static_cast<uint64_t>(ss) != want || static_cast<uint64_t>(bytes) != want)
        return fail(err, MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001u, -1, -1);
    const uint32_t M = cfg->model->chain_count;
    // L2
    if (rd_u(p, 8) != 0u || rd_u(p, 12) != 0u) return fail(err, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0020u, -1, -1);
    for (uint32_t c = 0; c < cc; ++c) {
        if (rd_u(p + kHdr + kRec * c, 28) > 3u)
            return fail(err, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0021u, static_cast<int32_t>(c),
                        (c < M) ? static_cast<int32_t>(c) : -1);
    }
    // L3
    if (cc != M) return fail(err, MIYURA_ERR_INVALID_ARGUMENT, 0x0003u, -1, -1);
    for (uint32_t c = 0; c < cc; ++c) {
        const uint8_t* r = p + kHdr + kRec * c;
        const float w = rd_f(r, 12);
        const uint32_t ref = rd_u(r, 24), pol = rd_u(r, 28), ff = rd_u(r, 32);
        const float tt = rd_f(r, 16), tr = rd_f(r, 20);
        const int32_t ci = static_cast<int32_t>(c);
        if ((w > 0.0f && ref == MIYURA_BONE_ID_NONE) || (ref != MIYURA_BONE_ID_NONE && w == 0.0f))
            return fail(err, MIYURA_ERR_INVALID_ARGUMENT, 0x0022u, ci, ci);
        if (pol != 0u && tt == 0.0f && tr == 0.0f) return fail(err, MIYURA_ERR_INVALID_ARGUMENT, 0x0024u, ci, ci);
        if ((pol == 3u && (ff < 1u || ff > 600u)) || (pol != 3u && ff != 0u))
            return fail(err, MIYURA_ERR_INVALID_ARGUMENT, 0x0023u, ci, ci);
    }
    // L5：按链升序并入参考骨，累进去重总数超过 4096 即拒收
    for (uint32_t c = 0; c < cc; ++c) {
        if (!vctx->bones->add(rd_u(p + kHdr + kRec * c, 24))) return fail(err, MIYURA_ERR_LIMIT_EXCEEDED, 0x0004u, -1, -1);
    }
    // L6
    for (uint32_t c = 0; c < cc; ++c) {
        const uint8_t* r = p + kHdr + kRec * c;
        const int32_t ci = static_cast<int32_t>(c);
        const float a = rd_f(r, 0), b = rd_f(r, 4), cap = rd_f(r, 8);
        if (a != -1.0f && !in_domain(a, 1.0f)) return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0040u, ci, ci);
        if (b != -1.0f && !in_domain(b, 1.0f)) return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0041u, ci, ci);
        if (cap != -1.0f && !in_domain(cap, 1.0e6f)) return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0042u, ci, ci);
        if (!in_domain(rd_f(r, 12), 1.0f)) return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0043u, ci, ci);
        if (!in_domain(rd_f(r, 16), 1.0e6f)) return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0044u, ci, ci);
        if (!in_domain(rd_f(r, 20), 3.14159274f)) return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0045u, ci, ci);
    }
    return MIYURA_OK;
}

uint64_t x5_state_bytes(const MiyuraInstanceConfig* cfg, const uint8_t*, uint32_t) {
    return static_cast<uint64_t>(kStateRec) * static_cast<uint64_t>(cfg->model->chain_count);
}

// struct_size、chain_count、reserved0、reserved1 与每链 {reference_bone_id, jump_policy, fade_frames}
uint32_t x5_topo_bytes(const uint8_t* p, uint32_t bytes) {
    if (bytes < kHdr) return kHdr;
    return kHdr + 12u * rd_u(p, 4);
}
void x5_write_topo(const uint8_t* p, uint32_t bytes, uint8_t* out) {
    std::memset(out, 0, x5_topo_bytes(p, bytes));
    if (bytes < kHdr) return;
    std::memcpy(out, p, 16);
    const uint32_t cc = rd_u(p, 4);
    for (uint32_t c = 0; c < cc; ++c) {
        const uint8_t* r = p + kHdr + kRec * c;
        std::memcpy(out + kHdr + 12u * c, r + 24, 12);
    }
}

// 与校验同序 emit 非 NONE 的参考骨
void x5_collision_bones(const uint8_t* p, uint32_t, void* sink, void (*emit)(void*, uint32_t)) {
    const uint32_t cc = rd_u(p, 4);
    for (uint32_t c = 0; c < cc; ++c) {
        const uint32_t id = rd_u(p + kHdr + kRec * c, 24);
        if (id != MIYURA_BONE_ID_NONE) emit(sink, id);
    }
}

// 初始姿态构建丢弃全部历史
void x5_on_initial_pose(const MiyuraInstance*, const uint8_t*, uint32_t, uint8_t* st, uint32_t n) { std::memset(st, 0, n); }

// 逐链不变量
bool x5_check_loaded(const MiyuraInstance*, const uint8_t* p, uint32_t, const uint8_t* st, uint32_t n) {
    const uint32_t cc = rd_u(p, 4);
    if (n != kStateRec * cc) return false;
    for (uint32_t c = 0; c < cc; ++c) {
        const uint8_t* r = p + kHdr + kRec * c;
        const uint8_t* s = st + kStateRec * c;
        const uint32_t ref = rd_u(r, 24), pol = rd_u(r, 28), ff = rd_u(r, 32);
        const uint32_t has = rd_u(s, 0), fade = rd_u(s, 68);
        if (has > 1u) return false;
        if (ref == MIYURA_BONE_ID_NONE && has != 0u) return false;
        if (has == 0u) {
            for (uint32_t k = 4; k < 68; ++k)
                if (s[k] != 0u) return false;
        } else {
            MiyuraMat4x4 m;
            std::memcpy(m.m, s + 4, sizeof m.m);
            if (!valid_rigid_transform(m)) return false;
        }
        if (pol == 3u) {
            if (!(fade < ff)) return false;
        } else if (fade != 0u) {
            return false;
        }
    }
    return true;
}

// 同一括号表达式：(M_prev, M_cur) 左上 3×3 的相对旋转迹
inline float rot_trace(const M4& prev, const M4& cur) {
    const float* b = prev.m;
    const float* a = cur.m;
    float r0 = (b[0] * a[0]) + (b[1] * a[1]);
    r0 = r0 + (b[2] * a[2]);
    float r1 = (b[4] * a[4]) + (b[5] * a[5]);
    r1 = r1 + (b[6] * a[6]);
    float r2 = (b[8] * a[8]) + (b[9] * a[9]);
    r2 = r2 + (b[10] * a[10]);
    float tr = r0 + r1;
    tr = tr + r2;
    return tr;
}
inline V3 trans_diff(const M4& cur, const M4& prev) {
    return V3{cur.m[3] - prev.m[3], cur.m[7] - prev.m[7], cur.m[11] - prev.m[11]};
}

void x5_hook(Point, HookCtx& ctx) {
    K2View& v = *static_cast<K2View*>(ctx.point_data);
    const uint8_t* rec = ctx.params + kHdr + kRec * ctx.chain;
    const float t_ratio = rd_f(rec, 0), r_ratio = rd_f(rec, 4), cap = rd_f(rec, 8);
    const float blend = rd_f(rec, 12), thr_t = rd_f(rec, 16), thr_r = rd_f(rec, 20);
    const uint32_t ref = rd_u(rec, 24), policy = rd_u(rec, 28), fade_frames = rd_u(rec, 32);

    // 中性早退
    if (t_ratio == -1.0f && r_ratio == -1.0f && cap == -1.0f && rd_u(rec, 12) == 0u && ref == MIYURA_BONE_ID_NONE && policy == 0u)
        return;

    uint8_t* st = ctx.ext_state + kStateRec * ctx.chain;
    uint32_t has_prev = rd_u(st, 0);
    uint32_t fade = rd_u(st, 68);
    const bool has_ref = (ref != MIYURA_BONE_ID_NONE);
    M4 ref_cur{};
    if (has_ref) ref_cur = bone_matrix(ctx.inst, ref);

    v.override_move_cancel_loop = true;
    bool triggered3 = false;

    if (*v.reset_done != 0) {
        // 外部重置/时间适配层瞬移——跳过，清零衰减，转入
        fade = 0u;
    } else {
        const float alpha = v.alpha;
        const float at0 = (t_ratio >= 0.0f) ? t_ratio : alpha;
        const float ar0 = (r_ratio >= 0.0f) ? r_ratio : alpha;
        const M4 Mprev = *v.m_prev;
        const M4 Mh = *v.m_hist;
        const V3 TP = trans_diff(Mh, Mprev);
        const bool ref_motion = has_ref && has_prev == 1u;
        M4 Rprev{};
        V3 TR{0.0f, 0.0f, 0.0f};
        if (ref_motion) {
            std::memcpy(Rprev.m, st + 4, sizeof Rprev.m);
            TR = trans_diff(ref_cur, Rprev);
        }
        bool jump = false;
        if (policy != 0u && !ctx.warmup_round) {
            bool det_t = false, det_r = false;
            if (thr_t > 0.0f) {
                const float tt = thr_t * thr_t;
                if (len2(TP) > tt) det_t = true;
                if (ref_motion && len2(TR) > tt) det_t = true;
            }
            if (thr_r > 0.0f) {
                const float tr_thr = 1.0f + (2.0f * cos_f32(thr_r));
                if (rot_trace(Mprev, Mh) < tr_thr) det_r = true;
                if (ref_motion && rot_trace(Rprev, ref_cur) < tr_thr) det_r = true;
            }
            jump = det_t || det_r;
        }
        float at = at0, ar = ar0, weff = 0.0f;
        bool do_shift = true;
        if (jump) {
            if (policy == 1u) {
                v.trigger_chain_reset();
                fade = 0u;
                do_shift = false;
            } else if (policy == 2u) {
                at = 1.0f;
                ar = 1.0f;
                weff = 0.0f;
            } else {  // 3
                at = 1.0f;
                ar = 1.0f;
                weff = 0.0f;
                fade = fade_frames - 1u;
                triggered3 = true;
            }
        } else {
            if (fade > 0u && fade_frames >= 1u) {
                const float f = static_cast<float>(fade) / static_cast<float>(fade_frames);
                at = at0 + ((1.0f - at0) * f);
                ar = ar0 + ((1.0f - ar0) * f);
            }
            weff = (has_prev == 1u) ? blend : 0.0f;
        }
        if (do_shift) {
            const float ota = 1.0f - at, ora = 1.0f - ar;
            for (uint32_t i = 1; i < v.node_count; ++i) {
                const V3 pi = v.p[i];
                const V3 pp = transform_point(Mh, inverse_point(Mprev, pi));
                const V3 SP = sub(pp, pi);
                const V3 OP = sub(SP, TP);
                V3 shift;
                if (weff > 0.0f) {
                    const V3 rr = transform_point(ref_cur, inverse_point(Rprev, pi));
                    const V3 SR = sub(rr, pi);
                    const V3 OR = sub(SR, TR);
                    const V3 a = add(mul(at, TP), mul(ar, OP));
                    const V3 b = add(mul(ota, TR), mul(ora, OR));
                    shift = add(a, mul(weff, b));
                } else {
                    shift = add(mul(at, TP), mul(ar, OP));
                }
                if (cap >= 0.0f) {
                    const V3 dres = sub(SP, shift);
                    const V3 dl = limit(dres, V3{0.0f, 0.0f, 0.0f}, cap);
                    shift = sub(SP, dl);
                }
                v.p[i] = add(pi, shift);
            }
        }
    }

    if (has_ref) {
        std::memcpy(st + 4, ref_cur.m, sizeof ref_cur.m);
        has_prev = 1u;
    }
    if (!triggered3) {
        if (fade > 0u && v.dt_eff > 0.0f) fade -= 1u;
    }
    wr_u(st, 0, has_prev);
    wr_u(st, 68, fade);
}

ExtDescriptor make_x5() {
    ExtDescriptor d{};
    d.id = 5;
    d.version = 1;
    d.intro_minor = 1;
    d.profile_mask = 3u;  // 档案 {1, 2}
    d.state_class = StateClass::H;
    d.point_mask = 1u << PT_K2;
    d.whole_instance_mask = 0;
    d.table_order[PT_K2] = 1;
    d.validate_params = x5_validate;
    d.state_bytes = x5_state_bytes;
    d.topology_bytes = x5_topo_bytes;
    d.write_topology = x5_write_topo;
    d.validate_frame = nullptr;
    d.init_state = nullptr;
    d.check_loaded_state = x5_check_loaded;
    d.hook = x5_hook;
    d.collision_bones = x5_collision_bones;
    d.on_initial_pose = x5_on_initial_pose;
    // 每链 72 B 记录 = has_prev_ref(u32) + 4x4 参考矩阵(16 float, 偏移 4..67) + fade_remaining(u32)
    d.float_stride = kStateRec;
    d.float_off = 4u;
    d.float_len = 64u;
    return d;
}

}  // namespace

const ExtDescriptor* x5_descriptor() {
    static const ExtDescriptor d = make_x5();
    return &d;
}

}  // namespace ext
}  // namespace miyura
