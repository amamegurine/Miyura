// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// X5 每链参考骨与 X10 每帧抓取目标的 C ABI 与目标校验 / 编块。无全局可变状态；
// x10_compose_grab 与 set_grab_targets 在帧路径上严格零堆分配。
#include <cmath>
#include <cstring>

#include "abi_util.h"
#include "context.h"
#include "hostin_x510.h"
#include "session.h"
#include "miyura/miyura_field_codes.h"

namespace miyura_rig {

namespace {

constexpr uint32_t kUnresolved = 0xFFFFFFFFu;
constexpr uint32_t kHdr = 12, kRec = 32;

uint32_t bits_of(float f) {
    uint32_t u;
    std::memcpy(&u, &f, 4);
    return u;
}
bool nonfinite(float f) { return (bits_of(f) & 0x7f800000u) == 0x7f800000u; }
bool signbit_set(float f) { return (bits_of(f) & 0x80000000u) != 0u; }

struct Res {
    uint32_t chain = kUnresolved;  // 模型链
    uint32_t node = 0;
};

Res resolve(const MiyuraRigSession* s, uint32_t bone) {
    Res r;
    r.node = bone;  // 无法解析时，排序键取 (UINT32_MAX, bone)
    if (bone >= s->skeleton_bone_count) return r;
    const int32_t slot = s->bone_to_slot[bone];
    if (slot < 0) return r;
    r.chain = s->output_slots[static_cast<size_t>(slot)].model_chain;
    r.node = s->output_slots[static_cast<size_t>(slot)].node;
    return r;
}

void conv_pos(const MiyuraRigSession* s, const MiyuraRigGrabTarget& t, float out[3]) {
    double o[3];
    convert_point_d(s->conv, t.position, o);
    for (int i = 0; i < 3; ++i) out[i] = to_f32(o[i]);
}

float conv_cap(const MiyuraRigSession* s, float host) {
    if (bits_of(host) == 0xBF800000u) return host;  // -1.0f：继承，原样
    return to_f32(static_cast<double>(host) * s->conv.unit_scale);
}

MiyuraRigStatus fail(MiyuraRigError* e, const MiyuraRigSession* s, uint32_t code, int32_t core_status, uint32_t local,
                     int32_t k, const Res* r, bool with_chain, bool with_node, uint32_t bone) {
    if (e) {
        abi::clear_error(e);
        e->code = code;
        e->object_kind = OBJ_SESSION;
        e->object_index = k;
        e->message = code_message(code);
        e->core_status = core_status;
        e->reserved0 = MIYURA_FIELD_EXT_CODE(10u, local);
        if (r && with_chain && r->chain != kUnresolved && r->chain < s->chain_count)
            e->chain_index = static_cast<int32_t>(s->layouts[r->chain].src_chain);
        if (r && with_node && r->chain != kUnresolved && r->chain < s->chain_count && r->node >= 1 &&
            r->node < s->layouts[r->chain].node_count)
            e->node_index = static_cast<int32_t>(r->node);
        if (bone < s->skeleton_bone_count) {
            e->bone_index = static_cast<int32_t>(bone);
            const char* nm = s->bone_names[bone].c_str();
            const size_t len = std::strlen(nm);
            const size_t n = len < sizeof(e->bone_name) - 1 ? len : sizeof(e->bone_name) - 1;
            std::memcpy(e->bone_name, nm, n);
            e->bone_name[n] = '\0';
        }
    }
    return abi::status_from_code(code);
}

void put_u32(uint8_t* p, uint32_t v) { std::memcpy(p, &v, 4); }
void put_f(uint8_t* p, float f) { std::memcpy(p, &f, 4); }

}  // namespace

MiyuraRigStatus x10_compose_grab(MiyuraRigSession* s, const MiyuraRigGrabTarget* t, uint32_t n,
                                 MiyuraRigError* err) noexcept {
    if (n == 0) {
        s->x10_pending = false;
        abi::clear_error(err);
        return MIYURA_RIG_OK;
    }
    if (!t) return MIYURA_RIG_ERR_NULL_POINTER;
    if (s->x10_stride == 0) {  // X10 未启用（⑨(i1) 0x080B 的对应物）
        if (err) {
            abi::clear_error(err);
            err->code = CODE_UNSUPPORTED;
            err->object_kind = OBJ_SESSION;
            err->message = code_message(CODE_UNSUPPORTED);
            err->core_status = MIYURA_ERR_INVALID_ARGUMENT;
            err->reserved0 = MIYURA_FIELD_EXT_FRAME_NOT_ENABLED;
        }
        return MIYURA_RIG_ERR_UNSUPPORTED;
    }
    // L2：flags 只允许位 0（0x0121）
    for (uint32_t k = 0; k < n; ++k)
        if ((t[k].flags & ~1u) != 0u) {
            const Res r = resolve(s, t[k].bone);
            return fail(err, s, CODE_BAD_FLAGS, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0121u, static_cast<int32_t>(k), &r,
                        true, true, t[k].bone);
        }
    // L4：引用（0x0130 骨骼不是输出骨骼；0x0131 链不在 G；0x0132 节点 0）
    for (uint32_t k = 0; k < n; ++k) {
        const Res r = resolve(s, t[k].bone);
        const int32_t ki = static_cast<int32_t>(k);
        if (r.chain == kUnresolved)
            return fail(err, s, CODE_BAD_INDEX, MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0130u, ki, &r, false, false, t[k].bone);
        if (!s->x10_in_group[r.chain])
            return fail(err, s, CODE_BAD_INDEX, MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0131u, ki, &r, true, false, t[k].bone);
        if (r.node == 0u || r.node >= s->layouts[r.chain].node_count)
            return fail(err, s, CODE_BAD_INDEX, MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0132u, ki, &r, true, false, t[k].bone);
    }
    // L5：目标数上限（0x0104）
    if (n > s->x10_max_targets) {
        const Res r;
        return fail(err, s, CODE_LIMIT_EXCEEDED, MIYURA_ERR_LIMIT_EXCEEDED, 0x0104u, -1, &r, false, false, kUnresolved);
    }
    // 排序：按 (模型链, 节点) 升序做稳定插入排序（至多 max_targets_per_frame 项，工作区已预分配）；
    // 同一节点出现两次 = 重复（0x0122）：object_index = 后出现者的原始下标，byte_offset = 先出现者的原始下标
    uint32_t* ord = s->x10_order.data();
    for (uint32_t k = 0; k < n; ++k) {
        const Res rk = resolve(s, t[k].bone);
        uint32_t j = k;
        while (j > 0) {
            const Res rp = resolve(s, t[ord[j - 1]].bone);
            if (rp.chain > rk.chain || (rp.chain == rk.chain && rp.node > rk.node)) {
                ord[j] = ord[j - 1];
                --j;
            } else {
                break;
            }
        }
        ord[j] = k;
    }
    for (uint32_t i = 1; i < n; ++i) {
        const Res a = resolve(s, t[ord[i - 1]].bone), b = resolve(s, t[ord[i]].bone);
        if (a.chain == b.chain && a.node == b.node) {
            const MiyuraRigStatus st = fail(err, s, CODE_BAD_INDEX, MIYURA_ERR_INVALID_ARGUMENT, 0x0122u,
                                            static_cast<int32_t>(ord[i]), &b, true, true, t[ord[i]].bone);
            if (err) err->byte_offset = ord[i - 1];
            return st;
        }
    }
    // L6：定义域（在换算后的权威值上检查）
    for (uint32_t k = 0; k < n; ++k) {
        const Res r = resolve(s, t[k].bone);
        const int32_t ki = static_cast<int32_t>(k);
        float p[3];
        conv_pos(s, t[k], p);
        if (nonfinite(p[0]) || nonfinite(p[1]) || nonfinite(p[2]))
            return fail(err, s, CODE_NON_FINITE_INPUT, MIYURA_ERR_INVALID_DOMAIN, 0x0140u, ki, &r, true, true, t[k].bone);
        const float w = t[k].weight;
        if (nonfinite(w) || signbit_set(w) || w > 1.0f)
            return fail(err, s, CODE_BAD_FRAME_INFO, MIYURA_ERR_INVALID_DOMAIN, 0x0141u, ki, &r, true, true, t[k].bone);
        const float cap = conv_cap(s, t[k].max_pull_distance);
        if (bits_of(cap) != 0xBF800000u && (nonfinite(cap) || signbit_set(cap) || cap > 1.0e6f))
            return fail(err, s, CODE_BAD_FRAME_INFO, MIYURA_ERR_INVALID_DOMAIN, 0x0142u, ki, &r, true, true, t[k].bone);
    }
    // 通过：编块
    uint8_t* b = s->x10_block.data();
    put_u32(b, kHdr + kRec * n);
    put_u32(b + 4, n);
    put_u32(b + 8, 0u);
    for (uint32_t i = 0; i < n; ++i) {
        const MiyuraRigGrabTarget& tk = t[ord[i]];
        uint8_t* rec = b + kHdr + kRec * i;
        const Res r = resolve(s, tk.bone);
        float p[3];
        conv_pos(s, tk, p);
        put_u32(rec, r.chain);
        put_u32(rec + 4, r.node);
        put_f(rec + 8, p[0]);
        put_f(rec + 12, p[1]);
        put_f(rec + 16, p[2]);
        put_f(rec + 20, tk.weight);
        put_f(rec + 24, conv_cap(s, tk.max_pull_distance));
        put_u32(rec + 28, tk.flags);
    }
    s->x10_pending = true;
    abi::clear_error(err);
    return MIYURA_RIG_OK;
}

}  // namespace miyura_rig

extern "C" {

using namespace miyura_rig;

MiyuraRigStatus miyura_rig_set_chain_reference_bones(MiyuraRigContext* ctx, const int32_t* bones, uint32_t count,
                                                     MiyuraRigError* err) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!abi::err_size_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    if (!bones && count != 0) return MIYURA_RIG_ERR_NULL_POINTER;
    return abi::guarded([&]() -> MiyuraRigStatus {
        ModelState& st = ctx->model;
        Error e;
        if (count == 0) {
            if (st.hostin_x510) hostin510_mut(st).ref_bone.clear();
        } else {
            if (!st.has_skel || !st.chains_valid) {
                e.code = CODE_WRONG_STATE;
                abi::fill_error(err, e);
                return abi::status_from_code(e.code);
            }
            if (count != st.chains.size()) {
                e.code = CODE_BAD_INDEX;
                e.object_kind = OBJ_CHAIN;
                abi::fill_error(err, e);
                return abi::status_from_code(e.code);
            }
            for (uint32_t i = 0; i < count; ++i)
                if (bones[i] < -1 || (bones[i] >= 0 && static_cast<size_t>(bones[i]) >= st.skel.bones.size())) {
                    e.code = CODE_BAD_BONE_INDEX;
                    e.object_kind = OBJ_CHAIN;
                    e.object_index = static_cast<int32_t>(i);
                    e.chain_index = static_cast<int32_t>(i);
                    e.bone_index = bones[i];
                    abi::fill_error(err, e);
                    return abi::status_from_code(e.code);
                }
            hostin510_mut(st).ref_bone.assign(bones, bones + count);
        }
        st.built_valid = false;
        st.built.reset();
        abi::clear_error(err);
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_get_chain_reference_bones(const MiyuraRigContext* ctx, int32_t* out, size_t cap,
                                                     size_t* needed) {
    if (!ctx || !needed) return MIYURA_RIG_ERR_NULL_POINTER;
    const HostIn510* h = hostin510_get(ctx->model);
    const size_t n = h ? h->ref_bone.size() : 0;
    *needed = n;
    if (n == 0) return MIYURA_RIG_OK;
    if (!out || cap < n) return MIYURA_RIG_ERR_BUFFER_TOO_SMALL;
    for (size_t i = 0; i < n; ++i) out[i] = h->ref_bone[i];
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_suggest_chain_reference_bones(const MiyuraRigContext* ctx, int32_t* out, size_t cap,
                                                         size_t* needed) {
    if (!ctx || !needed) return MIYURA_RIG_ERR_NULL_POINTER;
    return abi::guarded([&]() -> MiyuraRigStatus {
        const ModelState& st = ctx->model;
        const size_t n = (st.has_skel && st.chains_valid) ? st.chains.size() : 0;
        *needed = n;
        if (n == 0) return MIYURA_RIG_OK;
        if (!out || cap < n) return MIYURA_RIG_ERR_BUFFER_TOO_SMALL;
        for (size_t i = 0; i < n; ++i) out[i] = x5_auto_ref_bone(st, static_cast<uint32_t>(i));
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_session_set_grab_targets(MiyuraRigSession* sess, const MiyuraRigGrabTarget* targets,
                                                    uint32_t count, MiyuraRigError* err) {
    if (!sess) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!abi::err_size_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    return x10_compose_grab(sess, targets, count, err);
}

}  // extern "C"
