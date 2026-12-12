// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// X2 连接声明 / 建议、X4 扩展碰撞原语的 C ABI（miyura_rig.h）。无全局可变状态。
// 宿主输入存放在 ModelState::hostin_x24（hostin_x24.h），写入采用复制后替换；成功写入使已构建模型作废。
#include <algorithm>
#include <cmath>
#include <cstring>
#include <map>

#include "abi_util.h"
#include "context.h"
#include "hostin_x24.h"

namespace {

using namespace miyura_rig;
using namespace miyura_rig::abi;

MiyuraRigStatus fail(MiyuraRigError* err, uint32_t code, uint32_t kind, int32_t idx, const char* field = nullptr) {
    Error e;
    e.code = code;
    e.object_kind = kind;
    e.object_index = idx;
    e.element_index = idx;
    if (field) e.field_name = field;
    fill_error(err, e);
    return status_from_code(code);
}

void invalidate_built(ModelState& st) {
    st.built_valid = false;
    st.built.reset();
}

bool bad_unit(float v, float lo, float hi) { return !std::isfinite(v) || !(v >= lo) || !(v <= hi) || (v == 0.0f && std::signbit(v)); }

}  // namespace

namespace miyura_rig {

uint32_t x24_chain_node_count(const ModelState& st, uint32_t src_chain, bool terminal_mode) {
    return static_cast<uint32_t>(chain_node_positions(st.skel, st.chains[src_chain], terminal_mode).size());
}

}  // namespace miyura_rig

extern "C" {

MiyuraRigStatus miyura_rig_set_x2_links(MiyuraRigContext* ctx, const MiyuraRigX2Link* links, uint32_t count,
                                        MiyuraRigError* err) {
    if (!ctx || (count > 0 && !links)) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    ModelState& st = ctx->model;
    if (!st.chains_valid) return fail(err, CODE_WRONG_STATE, OBJ_MODEL, -1);
    return guarded([&]() -> MiyuraRigStatus {
        if (count > 4096u) return fail(err, CODE_LIMIT_EXCEEDED, OBJ_MODEL, -1);
        const uint32_t S = static_cast<uint32_t>(st.chains.size());
        std::vector<X2LinkIn> v(count);
        uint64_t total = 0;
        for (uint32_t i = 0; i < count; ++i) {
            const MiyuraRigX2Link& s = links[i];
            const int32_t ii = static_cast<int32_t>(i);
            if (s.chain_a >= S) return fail(err, CODE_BAD_INDEX, OBJ_CHAIN, ii, "chain_a");
            if (s.chain_b >= S) return fail(err, CODE_BAD_INDEX, OBJ_CHAIN, ii, "chain_b");
            if (s.chain_a == s.chain_b) return fail(err, CODE_BAD_INDEX, OBJ_CHAIN, ii, "chain_b");
            if (s.first_depth == 0 || s.first_depth >= kMaxNodesModel) return fail(err, CODE_BAD_INDEX, OBJ_CHAIN, ii, "first_depth");
            if (s.pair_count == 0 || static_cast<uint64_t>(s.first_depth) + s.pair_count - 1ull >= kMaxNodesModel)
                return fail(err, CODE_BAD_INDEX, OBJ_CHAIN, ii, "pair_count");
            if (bad_unit(s.stiffness, 0.0f, 1.0f)) return fail(err, CODE_OUT_OF_RANGE, OBJ_CHAIN, ii, "stiffness");
            if (!std::isfinite(s.max_stretch_ratio) || !(s.max_stretch_ratio >= 1.0f) || !(s.max_stretch_ratio <= 1000.0f))
                return fail(err, CODE_OUT_OF_RANGE, OBJ_CHAIN, ii, "max_stretch_ratio");
            X2LinkIn k;
            k.chain_a = s.chain_a < s.chain_b ? s.chain_a : s.chain_b;
            k.chain_b = s.chain_a < s.chain_b ? s.chain_b : s.chain_a;
            k.first_depth = s.first_depth;
            k.pair_count = s.pair_count;
            k.stiffness = s.stiffness + 0.0f;
            k.max_stretch_ratio = s.max_stretch_ratio;
            v[i] = k;
            total += s.pair_count;
        }
        if (total > 1048576ull) return fail(err, CODE_LIMIT_EXCEEDED, OBJ_MODEL, -1, "pair_count");
        std::stable_sort(v.begin(), v.end(), [](const X2LinkIn& x, const X2LinkIn& y) {
            if (x.chain_a != y.chain_a) return x.chain_a < y.chain_a;
            if (x.chain_b != y.chain_b) return x.chain_b < y.chain_b;
            return x.first_depth < y.first_depth;
        });
        for (uint32_t i = 1; i < count; ++i)  // 同链对的深度区间不得相交
            if (v[i].chain_a == v[i - 1].chain_a && v[i].chain_b == v[i - 1].chain_b &&
                static_cast<uint64_t>(v[i - 1].first_depth) + v[i - 1].pair_count > v[i].first_depth)
                return fail(err, CODE_BAD_INDEX, OBJ_CHAIN, static_cast<int32_t>(i), "first_depth");
        std::shared_ptr<HostInX24> h = hostin_x24_edit(st);
        h->links = std::move(v);
        st.hostin_x24 = h;
        invalidate_built(st);
        clear_error(err);
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_get_x2_links(const MiyuraRigContext* ctx, MiyuraRigX2Link* out, size_t cap, size_t* needed) {
    if (!ctx || !needed) return MIYURA_RIG_ERR_NULL_POINTER;
    const HostInX24* h = hostin_x24_get(ctx->model);
    *needed = h ? h->links.size() : 0;
    if (*needed == 0) return MIYURA_RIG_OK;
    if (!out || cap < *needed) return MIYURA_RIG_ERR_BUFFER_TOO_SMALL;
    for (size_t i = 0; i < h->links.size(); ++i) {
        const X2LinkIn& k = h->links[i];
        out[i] = MiyuraRigX2Link{k.chain_a, k.chain_b, k.first_depth, k.pair_count, k.stiffness, k.max_stretch_ratio};
    }
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_suggest_x2_links(const MiyuraRigContext* ctx, const MiyuraRigX2SuggestOptions* opts,
                                            MiyuraRigX2Link* out, size_t cap, size_t* needed) {
    if (!ctx || !opts || !needed) return MIYURA_RIG_ERR_NULL_POINTER;
    if (opts->struct_size < sizeof(MiyuraRigX2SuggestOptions)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    const ModelState& st = ctx->model;
    if (!st.chains_valid || !st.grouped) return MIYURA_RIG_ERR_WRONG_STATE;
    if (opts->flags & ~3u) return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    if (bad_unit(opts->stiffness, 0.0f, 1.0f) || !std::isfinite(opts->max_stretch_ratio) ||
        !(opts->max_stretch_ratio >= 1.0f) || !(opts->max_stretch_ratio <= 1000.0f))
        return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    return guarded([&]() -> MiyuraRigStatus {
        const bool term = (opts->flags & MIYURA_RIG_X2_SUGGEST_TERMINAL_LAST_BONE) != 0;
        struct Ent {
            uint32_t chain, nodes;
            int quad;
            double x, z;
        };
        std::map<std::pair<int32_t, int32_t>, std::vector<Ent>> groups;
        for (uint32_t ci = 0; ci < st.chains.size(); ++ci) {
            const ChainTopo& c = st.chains[ci];
            if (c.skip_reason != 0 || c.bones.empty()) continue;
            const std::vector<Vec3f> P = chain_node_positions(st.skel, c, term);
            if (P.size() < 2) continue;
            double ax = 0.0, az = 0.0;
            if (c.anchor_bone >= 0 && static_cast<size_t>(c.anchor_bone) < st.skel.bones.size()) {
                ax = st.skel.bones[static_cast<size_t>(c.anchor_bone)].head[0];
                az = st.skel.bones[static_cast<size_t>(c.anchor_bone)].head[2];
            }
            Ent e;
            e.chain = ci;
            e.nodes = static_cast<uint32_t>(P.size());
            e.x = static_cast<double>(P[0][0]) - ax;
            e.z = static_cast<double>(P[0][2]) - az;
            // 象限：自 +X 向 +Z 的角度；零向量单独成桶（排最前）
            if (e.x == 0.0 && e.z == 0.0) e.quad = -1;
            else if (e.x >= 0.0 && e.z >= 0.0) e.quad = 0;
            else if (e.x < 0.0 && e.z >= 0.0) e.quad = 1;
            else if (e.x < 0.0 && e.z < 0.0) e.quad = 2;
            else e.quad = 3;
            groups[{c.anchor_bone, c.rule_index}].push_back(e);
        }
        std::vector<MiyuraRigX2Link> res;
        for (auto& kv : groups) {
            std::vector<Ent>& g = kv.second;
            if (g.size() < 2) continue;
            std::sort(g.begin(), g.end(), [](const Ent& a, const Ent& b) {
                if (a.quad != b.quad) return a.quad < b.quad;
                const double cr = (a.x * b.z) - (a.z * b.x);
                if (cr != 0.0) return cr > 0.0;
                return a.chain < b.chain;
            });
            auto add = [&](const Ent& p, const Ent& q) {
                MiyuraRigX2Link l{};
                l.chain_a = p.chain < q.chain ? p.chain : q.chain;
                l.chain_b = p.chain < q.chain ? q.chain : p.chain;
                l.first_depth = 1;
                l.pair_count = (p.nodes < q.nodes ? p.nodes : q.nodes) - 1u;
                l.stiffness = opts->stiffness;
                l.max_stretch_ratio = opts->max_stretch_ratio;
                res.push_back(l);
            };
            for (size_t i = 0; i + 1 < g.size(); ++i) add(g[i], g[i + 1]);
            if ((opts->flags & MIYURA_RIG_X2_SUGGEST_CLOSE_LOOP) && g.size() >= 3) add(g.back(), g.front());
        }
        return write_array(res, out, cap, needed);
    });
}

MiyuraRigStatus miyura_rig_get_x2_rest_distances(const MiyuraRigContext* ctx, float* out, size_t cap, size_t* needed) {
    if (!ctx || !needed) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!ctx->model.built_valid || !ctx->model.built) return MIYURA_RIG_ERR_WRONG_STATE;
    *needed = 0;
    for (const BuiltModel::ExtBlockOut& b : ctx->model.built->ext_blocks) {
        if (b.id != 2) continue;
        uint32_t L = 0, P = 0;
        std::memcpy(&L, &b.bytes[8], 4);
        std::memcpy(&P, &b.bytes[12], 4);
        *needed = P;
        if (P == 0) return MIYURA_RIG_OK;
        if (!out || cap < P) return MIYURA_RIG_ERR_BUFFER_TOO_SMALL;
        std::memcpy(out, &b.bytes[16 + 32u * static_cast<size_t>(L)], 4u * static_cast<size_t>(P));
        return MIYURA_RIG_OK;
    }
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_set_x4_prims(MiyuraRigContext* ctx, const MiyuraRigX4Prim* prims, uint32_t count,
                                        MiyuraRigError* err) {
    if (!ctx || (count > 0 && !prims)) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    ModelState& st = ctx->model;
    if (!st.has_skel) return fail(err, CODE_WRONG_STATE, OBJ_MODEL, -1);
    return guarded([&]() -> MiyuraRigStatus {
        if (count > 4096u) return fail(err, CODE_LIMIT_EXCEEDED, OBJ_COLLIDER, -1);
        const uint32_t nb = static_cast<uint32_t>(st.skel.bones.size());
        std::vector<X4PrimIn> v(count);
        for (uint32_t i = 0; i < count; ++i) {
            const MiyuraRigX4Prim& s = prims[i];
            const int32_t ii = static_cast<int32_t>(i);
            if (s.kind < MIYURA_RIG_X4_TAPERED_CAPSULE || s.kind > MIYURA_RIG_X4_BOUND_PLANE)
                return fail(err, CODE_BAD_COLLIDER, OBJ_COLLIDER, ii, "kind");
            if (s.flags & ~3u) return fail(err, CODE_BAD_FLAGS, OBJ_COLLIDER, ii, "flags");
            const bool two = s.kind == MIYURA_RIG_X4_TAPERED_CAPSULE || s.kind == MIYURA_RIG_X4_INNER_CAPSULE;
            const bool world_a = s.bone_a == MIYURA_RIG_BONE_NONE;
            const bool world_b = !two || s.bone_b == MIYURA_RIG_BONE_NONE;
            if (!world_a && s.bone_a >= nb) return fail(err, CODE_BAD_BONE_INDEX, OBJ_COLLIDER, ii, "bone_a");
            if (two && !world_b && s.bone_b >= nb) return fail(err, CODE_BAD_BONE_INDEX, OBJ_COLLIDER, ii, "bone_b");
            if (!(s.group <= 15 || s.group == MIYURA_RIG_GROUP_UNSPECIFIED) || s.ignore_mask > 0xFFFFu)
                return fail(err, CODE_BAD_COLLIDER, OBJ_COLLIDER, ii, "group");
            for (int k = 0; k < 3; ++k)
                if (!std::isfinite(s.point_a[k]) || (s.kind != MIYURA_RIG_X4_INNER_SPHERE && !std::isfinite(s.point_b[k])))
                    return fail(err, CODE_NON_FINITE_INPUT, OBJ_COLLIDER, ii, "point");
            if (!std::isfinite(s.radius_a) || s.radius_a < 0.0) return fail(err, CODE_BAD_COLLIDER, OBJ_COLLIDER, ii, "radius_a");
            if (s.kind == MIYURA_RIG_X4_TAPERED_CAPSULE && (!std::isfinite(s.radius_b) || s.radius_b < 0.0))
                return fail(err, CODE_BAD_COLLIDER, OBJ_COLLIDER, ii, "radius_b");
            X4PrimIn p;
            p.kind = s.kind;
            p.bone_a = world_a ? kNoBone : s.bone_a;
            p.bone_b = two && !world_b ? s.bone_b : kNoBone;
            p.group = s.group;
            p.mask = s.group == MIYURA_RIG_GROUP_UNSPECIFIED ? 0u : s.ignore_mask;
            p.flags = s.flags;
            // 绑骨端点在骨局部：U * s；世界绑定端点：U
            const HostConvention& ca = world_a ? st.conv : st.arm_conv();
            const HostConvention& cb = world_b ? st.conv : st.arm_conv();
            p.radius_a = to_f32(s.radius_a * ca.unit_scale);
            if (s.kind == MIYURA_RIG_X4_TAPERED_CAPSULE) p.radius_b = to_f32(s.radius_b * cb.unit_scale);
            if (!(p.radius_a <= 1.0e6f) || !(p.radius_b <= 1.0e6f)) return fail(err, CODE_BAD_COLLIDER, OBJ_COLLIDER, ii, "radius_a");
            double a[3], b[3];
            if (world_a) convert_point_d(st.conv, s.point_a, a);
            else convert_local_d(ca, s.point_a, a);
            for (int k = 0; k < 3; ++k) p.a[k] = to_f32(a[k]);
            if (two) {
                if (world_b) convert_point_d(st.conv, s.point_b, b);
                else convert_local_d(cb, s.point_b, b);
                for (int k = 0; k < 3; ++k) p.b[k] = to_f32(b[k]);
            } else if (s.kind == MIYURA_RIG_X4_BOUND_PLANE) {
                convert_dir_d(st.conv, s.point_b, b);
                const double l = std::sqrt(((b[0] * b[0]) + (b[1] * b[1])) + (b[2] * b[2]));
                if (!(l > 1e-12)) return fail(err, CODE_BAD_COLLIDER, OBJ_COLLIDER, ii, "point_b");
                for (int k = 0; k < 3; ++k) p.b[k] = to_f32(b[k] / l);
            }
            for (int k = 0; k < 3; ++k)
                if (!std::isfinite(p.a[k]) || !std::isfinite(p.b[k])) return fail(err, CODE_NON_FINITE_INPUT, OBJ_COLLIDER, ii, "point");
            v[i] = p;
        }
        std::shared_ptr<HostInX24> h = hostin_x24_edit(st);
        for (const X4PrimIn& q : h->prims)  // 保留库生成的原语（网格拟合渐细胶囊、自动内含形状）
            if (q.origin != kX4OriginHost) v.push_back(q);
        h->prims = std::move(v);
        st.hostin_x24 = h;
        invalidate_built(st);
        clear_error(err);
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_get_x4_selection(const MiyuraRigContext* ctx, uint32_t chain, uint32_t* out, size_t cap,
                                            size_t* needed) {
    if (!ctx || !needed) return MIYURA_RIG_ERR_NULL_POINTER;
    const ModelState& st = ctx->model;
    if (!st.chains_valid || !st.grouped) return MIYURA_RIG_ERR_WRONG_STATE;
    if (chain >= st.chains.size()) return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    return guarded([&]() -> MiyuraRigStatus {
        std::vector<uint32_t> sel;
        x4_select_for_chain(st, chain, sel);
        return write_array(sel, out, cap, needed);
    });
}

}  // extern "C"
