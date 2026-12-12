// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 物理刚体拓扑（PMX 模式）C ABI（miyura_rig.h）。无全局可变状态。
#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <map>
#include <set>
#include <vector>

#include "abi_util.h"
#include "context.h"
#include "hostconv.h"
#include "physics_rig.h"
#include "rigmodel.h"

namespace {

using namespace miyura_rig;
using namespace miyura_rig::abi;

constexpr uint32_t kMaxItems = 1u << 20;

MiyuraRigStatus fail_obj(MiyuraRigError* out, uint32_t code, uint32_t kind, int32_t idx, const char* field = nullptr) {
    Error e;
    e.code = code;
    e.object_kind = kind;
    e.object_index = idx;
    if (field) e.field_name = field;
    fill_error(out, e);
    return status_from_code(code);
}

float f32(double v) { return to_f32(v); }

// 刚体骨局部几何 -> 碰撞原语。size 为宿主长度单位。返回 false = 退化（零尺寸）而被忽略。
bool make_static_prim(const MiyuraRigPhysicsBody& b, double U, const double c[3], const double a[3][3], Prim& out) {
    Prim p;
    p.source = MIYURA_RIG_COLLIDER_SOURCE_PMX;
    p.bone_a = b.bone;
    p.group = b.group;
    p.mask = b.ignore_mask;
    if (b.shape == MIYURA_RIG_SHAPE_SPHERE) {
        if (!(b.size[0] > 0.0)) return false;
        p.shape = MIYURA_RIG_SHAPE_SPHERE;
        p.radius = f32(b.size[0] * U);
        for (int j = 0; j < 3; ++j) p.a[j] = f32(c[j]);
    } else if (b.shape == MIYURA_RIG_SHAPE_CAPSULE) {
        const double r = b.size[0], h = b.size[1];
        if (!(r > 0.0) && !(h > 0.0)) return false;
        p.radius = f32(r * U);
        if (!(h > 0.0)) {
            p.shape = MIYURA_RIG_SHAPE_SPHERE;
            for (int j = 0; j < 3; ++j) p.a[j] = f32(c[j]);
        } else {
            p.shape = MIYURA_RIG_SHAPE_CAPSULE;
            p.bone_b = b.bone;
            const double hh = 0.5 * h * U;
            for (int j = 0; j < 3; ++j) {
                p.a[j] = f32(c[j] - hh * a[1][j]);
                p.b[j] = f32(c[j] + hh * a[1][j]);
            }
        }
    } else {
        if (!(b.size[0] > 0.0) && !(b.size[1] > 0.0) && !(b.size[2] > 0.0)) return false;
        p.shape = MIYURA_RIG_SHAPE_BOX;
        p.radius = 0.0f;
        // 刚体局部第 k 轴 a[k] 与骨局部轴 i 对齐（|a[k][i]| 近 1）时精确置换；否则取外接的骨局部轴对齐包围盒
        int map[3] = {-1, -1, -1};
        bool aligned = true;
        bool used[3] = {false, false, false};
        for (int k = 0; k < 3 && aligned; ++k) {
            for (int i = 0; i < 3; ++i)
                if (std::fabs(a[k][i]) >= 0.9995 && !used[i]) {
                    map[k] = i;
                    used[i] = true;
                    break;
                }
            if (map[k] < 0) aligned = false;
        }
        double ext[3] = {0.0, 0.0, 0.0};
        for (int k = 0; k < 3; ++k) {
            const double hk = b.size[k] * U;
            if (aligned) {
                ext[map[k]] = hk;
            } else {
                for (int i = 0; i < 3; ++i) ext[i] += std::fabs(a[k][i]) * hk;
            }
        }
        for (int j = 0; j < 3; ++j) {
            p.a[j] = f32(c[j] - ext[j]);
            p.b[j] = f32(c[j] + ext[j]);
        }
    }
    for (int j = 0; j < 3; ++j)
        if (!std::isfinite(p.a[j]) || !std::isfinite(p.b[j])) return false;
    if (!std::isfinite(p.radius)) return false;
    out = p;
    return true;
}

}  // namespace

extern "C" {

MiyuraRigStatus miyura_rig_set_physics_rig(MiyuraRigContext* ctx, const MiyuraRigPhysicsBody* bodies, uint32_t body_count,
                                           const MiyuraRigPhysicsJoint* joints, uint32_t joint_count, uint32_t flags,
                                           MiyuraRigError* err) {
    if (!ctx || (body_count > 0 && !bodies) || (joint_count > 0 && !joints)) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    ModelState& st = ctx->model;
    if (!st.has_conv || !st.has_skel) return fail_obj(err, CODE_WRONG_STATE, OBJ_MODEL, -1);
    if (flags & ~(MIYURA_RIG_PHYS_FLAG_NO_RADIUS_OVERRIDE | MIYURA_RIG_PHYS_FLAG_SKIP_STATIC_COLLIDERS))
        return fail_obj(err, CODE_BAD_FLAGS, OBJ_MODEL, -1);
    if (body_count > kMaxItems || joint_count > kMaxItems) return fail_obj(err, CODE_LIMIT_EXCEEDED, OBJ_MODEL, -1);
    return guarded([&]() -> MiyuraRigStatus {
        const uint32_t nb = static_cast<uint32_t>(st.skel.bones.size());
        const double U = st.conv.unit_scale;
        auto h = std::make_shared<HostInPhys>();
        h->flags = flags;
        h->bodies.resize(body_count);
        std::vector<Prim> prims;
        for (uint32_t i = 0; i < body_count; ++i) {
            const MiyuraRigPhysicsBody& s = bodies[i];
            const int32_t ii = static_cast<int32_t>(i);
            if (s.bone != kNoBone && s.bone >= nb) return fail_obj(err, CODE_BAD_BONE_INDEX, OBJ_COLLIDER, ii, "bone");
            if (s.kind > MIYURA_RIG_PBODY_DYNAMIC_ALIGNED) return fail_obj(err, CODE_BAD_COLLIDER, OBJ_COLLIDER, ii, "kind");
            if (s.shape != MIYURA_RIG_SHAPE_SPHERE && s.shape != MIYURA_RIG_SHAPE_CAPSULE && s.shape != MIYURA_RIG_SHAPE_BOX)
                return fail_obj(err, CODE_BAD_COLLIDER, OBJ_COLLIDER, ii, "shape");
            if (s.group > 15u || s.ignore_mask > 0xFFFFu) return fail_obj(err, CODE_BAD_COLLIDER, OBJ_COLLIDER, ii, "group");
            if (s.flags != 0u) return fail_obj(err, CODE_BAD_FLAGS, OBJ_COLLIDER, ii, "flags");
            for (int k = 0; k < 3; ++k) {
                if (!std::isfinite(s.size[k])) return fail_obj(err, CODE_NON_FINITE_INPUT, OBJ_COLLIDER, ii, "size");
                if (s.size[k] < 0.0) return fail_obj(err, CODE_BAD_COLLIDER, OBJ_COLLIDER, ii, "size");
            }
            PhysBodyIn& d = h->bodies[i];
            d.bone = s.bone;
            d.kind = s.kind;
            d.shape = s.shape;
            d.group = s.group;
            d.mask = s.ignore_mask;
            if (s.bone == kNoBone) {
                ++h->ignored;
                continue;
            }
            if (s.kind != MIYURA_RIG_PBODY_STATIC) {
                // 破损 PMX 骨骼防护：动态刚体带真实非零世界位置，却远离所绑骨头 > 0.45 m 且 > 8x 自身尺寸时，
                // 该骨坐标已被错放（如错摆到头顶 1 m 外），忽略此刚体以免拉出 1 m 异常甩杆并污染 X9 分组。
                {
                    const bool rm = st.conv.matrix_order == MIYURA_RIG_MATRIX_ROW_MAJOR;
                    const double tx = s.world_matrix[rm ? 3 : 12], ty = s.world_matrix[rm ? 7 : 13], tz = s.world_matrix[rm ? 11 : 14];
                    if ((tx * tx) + (ty * ty) + (tz * tz) > 1e-8) {
                        double c[3], a[3][3];
                        if (world_frame_to_bone_local(st.conv, st.skel.bones[s.bone].rest, s.world_matrix, s.ref_bone_world, c, a, st.arm_rest_world()) == CODE_NONE) {
                            const double off = std::sqrt(((c[0] * c[0]) + (c[1] * c[1])) + (c[2] * c[2]));
                            const double msz = std::max(s.size[0], std::max(s.size[1], s.size[2])) * U;
                            if (off > 0.45 && off > 8.0 * std::max(msz, 0.02)) {
                                d.bone = kNoBone;
                                ++h->ignored;
                                continue;
                            }
                        }
                    }
                }
                double r = s.size[0];  // 球 r；胶囊 r
                if (s.shape == MIYURA_RIG_SHAPE_BOX) {
                    // 盒：取最小横向半厚，即排除沿骨方向的那一轴（刚体局部轴里与骨轴夹角最小者）。骨方向 / 换算不可得时退回三轴最小
                    r = std::min(s.size[0], std::min(s.size[1], s.size[2]));
                    const Bone& bn = st.skel.bones[s.bone];
                    double c[3], a[3][3];
                    double dir[3];
                    for (int j = 0; j < 3; ++j) {
                        dir[j] = 0.0;
                        for (int q = 0; q < 3; ++q) dir[j] += static_cast<double>(bn.rest[4 * q + j]) * static_cast<double>(bn.tail[q] - bn.head[q]);
                    }
                    const double L = std::sqrt((dir[0] * dir[0]) + (dir[1] * dir[1]) + (dir[2] * dir[2]));
                    if (L > kMinSegmentLength && !bn.tail_unknown &&
                        world_frame_to_bone_local(st.conv, bn.rest, s.world_matrix, s.ref_bone_world, c, a, st.arm_rest_world()) == CODE_NONE) {
                        int along = 0;
                        double best = -1.0;
                        for (int k = 0; k < 3; ++k) {
                            const double cosk = std::fabs((a[k][0] * dir[0]) + (a[k][1] * dir[1]) + (a[k][2] * dir[2])) / L;
                            if (cosk > best) {
                                best = cosk;
                                along = k;
                            }
                        }
                        r = std::min(s.size[(along + 1) % 3], s.size[(along + 2) % 3]);
                    }
                }
                d.node_radius = r > 0.0 ? f32(r * U) : -1.0f;
                continue;
            }
            if (flags & MIYURA_RIG_PHYS_FLAG_SKIP_STATIC_COLLIDERS) continue;  // 保留 h->bodies 记录与锚点解析，跳过静态原语转换
            double c[3], a[3][3];
            const uint32_t fc = world_frame_to_bone_local(st.conv, st.skel.bones[s.bone].rest, s.world_matrix,
                                                          s.ref_bone_world, c, a, st.arm_rest_world());
            if (fc != CODE_NONE) return fail_obj(err, fc, OBJ_COLLIDER, ii, "world_matrix");
            Prim p;
            if (make_static_prim(s, U, c, a, p)) prims.push_back(p);
            else ++h->ignored;
        }
        h->static_prims = static_cast<uint32_t>(prims.size());
        for (uint32_t j = 0; j < joint_count; ++j) {
            if (joints[j].body_a >= body_count || joints[j].body_b >= body_count)
                return fail_obj(err, CODE_BAD_INDEX, OBJ_COLLIDER, static_cast<int32_t>(j), "body_a");
            h->joints.emplace_back(joints[j].body_a, joints[j].body_b);
        }

        // 每骨代表动态刚体、候选集合、连通边、锚点
        h->rep.assign(nb, -1);
        h->anchor_of.assign(nb, -1);
        h->link.assign(nb, 0);
        h->cand.is.assign(nb, 0);
        h->cand.group.assign(nb, MIYURA_RIG_GROUP_UNSPECIFIED);
        h->cand.mask.assign(nb, 0);
        for (uint32_t i = 0; i < body_count; ++i) {
            const PhysBodyIn& d = h->bodies[i];
            if (!phys_is_dynamic(d) || h->rep[d.bone] >= 0) continue;
            h->rep[d.bone] = static_cast<int32_t>(i);
            h->cand.is[d.bone] = 1;
            h->cand.group[d.bone] = d.group;
            h->cand.mask[d.bone] = d.mask;
            ++h->cand.count;
        }
        std::set<std::pair<uint32_t, uint32_t>> joined;
        std::vector<int32_t> anchor_body(nb, -1);
        for (const auto& jt : h->joints) {
            const PhysBodyIn &x = h->bodies[jt.first], &y = h->bodies[jt.second];
            if (phys_is_dynamic(x) && phys_is_dynamic(y)) {
                if (x.bone != y.bone) joined.insert({std::min(x.bone, y.bone), std::max(x.bone, y.bone)});
                continue;
            }
            const uint32_t di = phys_is_dynamic(x) ? jt.first : jt.second, si = phys_is_dynamic(x) ? jt.second : jt.first;
            const PhysBodyIn &dyn = h->bodies[di], &stat = h->bodies[si];
            if (!phys_is_dynamic(dyn) || stat.kind != MIYURA_RIG_PBODY_STATIC || stat.bone == kNoBone) continue;
            if (anchor_body[dyn.bone] < 0 || static_cast<int32_t>(si) < anchor_body[dyn.bone])
                anchor_body[dyn.bone] = static_cast<int32_t>(si);
        }
        for (uint32_t b = 0; b < nb; ++b) {
            const int32_t par = st.skel.bones[b].parent;
            if (h->cand.is[b] && par >= 0 && h->cand.is[static_cast<size_t>(par)] &&
                joined.count({std::min(b, static_cast<uint32_t>(par)), std::max(b, static_cast<uint32_t>(par))}))
                h->link[b] = 1;
            if (anchor_body[b] >= 0) h->anchor_of[b] = static_cast<int32_t>(h->bodies[static_cast<size_t>(anchor_body[b])].bone);
        }

        // 提交
        st.prims = std::move(prims);
        st.meshfit.clear();
        st.has_prims = true;
        st.cand = h->cand;
        st.has_cand = true;
        st.hostin_phys = h;
        st.chains_valid = st.grouped = false;
        st.chains.clear();
        st.invalidate_from_chains();
        clear_error(err);
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_clear_physics_rig(MiyuraRigContext* ctx) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    ModelState& st = ctx->model;
    if (!st.hostin_phys) return MIYURA_RIG_OK;
    st.hostin_phys.reset();
    st.chains_valid = st.grouped = false;
    st.chains.clear();
    st.invalidate_from_chains();
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_get_physics_rig_info(const MiyuraRigContext* ctx, MiyuraRigPhysicsRigInfo* out) {
    if (!ctx || !out) return MIYURA_RIG_ERR_NULL_POINTER;
    if (out->struct_size < sizeof(MiyuraRigPhysicsRigInfo)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    const uint32_t sz = out->struct_size;
    std::memset(out, 0, sizeof *out);
    out->struct_size = sz;
    const HostInPhys* h = hostin_phys_get(ctx->model);
    if (!h) return MIYURA_RIG_OK;
    out->active = 1;
    out->body_count = static_cast<uint32_t>(h->bodies.size());
    out->joint_count = static_cast<uint32_t>(h->joints.size());
    for (const PhysBodyIn& b : h->bodies)
        if (phys_is_dynamic(b)) ++out->dynamic_body_count;
    out->static_prim_count = h->static_prims;
    out->ignored_body_count = h->ignored;
    out->flags = h->flags;
    if (ctx->model.chains_valid)
        for (const ChainTopo& c : ctx->model.chains)
            if (c.flags & MIYURA_RIG_CHAIN_FLAG_FILTER_MIXED) ++out->mixed_filter_chain_count;
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_physics_rig_auto_x2(MiyuraRigContext* ctx, const MiyuraRigX2SuggestOptions* opts,
                                               uint32_t iteration_count, MiyuraRigError* err) {
    if (!ctx || !opts) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err) || opts->struct_size < sizeof(MiyuraRigX2SuggestOptions)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    const ModelState& st = ctx->model;
    const HostInPhys* h = hostin_phys_get(st);
    if (!h || !st.chains_valid || !st.grouped) return fail_obj(err, CODE_WRONG_STATE, OBJ_MODEL, -1);
    if (!std::isfinite(opts->stiffness) || !(opts->stiffness >= 0.0f) || !(opts->stiffness <= 1.0f))
        return fail_obj(err, CODE_OUT_OF_RANGE, OBJ_MODEL, -1, "stiffness");
    if (!std::isfinite(opts->max_stretch_ratio) || !(opts->max_stretch_ratio >= 1.0f) || !(opts->max_stretch_ratio <= 1000.0f))
        return fail_obj(err, CODE_OUT_OF_RANGE, OBJ_MODEL, -1, "max_stretch_ratio");
    if (iteration_count < 1u || iteration_count > 16u) return fail_obj(err, CODE_OUT_OF_RANGE, OBJ_MODEL, -1, "iteration_count");
    return guarded([&]() -> MiyuraRigStatus {
        bool group_mode = false;
        // 骨 -> (链, 深度)：仅可构建的链
        std::vector<std::pair<int32_t, uint32_t>> where(st.skel.bones.size(), {-1, 0u});
        for (uint32_t ci = 0; ci < st.chains.size(); ++ci) {
            const ChainTopo& c = st.chains[ci];
            if (c.skip_reason != 0 || c.preset_index < 0 || static_cast<size_t>(c.preset_index) >= ctx->presets.presets.size()) continue;
            if (c.collision_enabled && ctx->presets.presets[static_cast<size_t>(c.preset_index)].chain.collision_mode != 0)
                group_mode = true;
            for (uint32_t d = 0; d < c.bones.size(); ++d) where[c.bones[d]] = {static_cast<int32_t>(ci), d};
        }
        std::map<std::pair<uint32_t, uint32_t>, std::set<uint32_t>> depths;
        if (group_mode) {
            for (const auto& jt : h->joints) {
                const PhysBodyIn &x = h->bodies[jt.first], &y = h->bodies[jt.second];
                if (!phys_is_dynamic(x) || !phys_is_dynamic(y)) continue;
                const auto &wa = where[x.bone], &wb = where[y.bone];
                if (wa.first < 0 || wb.first < 0 || wa.first == wb.first || wa.second != wb.second || wa.second == 0) continue;
                const uint32_t ca = static_cast<uint32_t>(wa.first), cb = static_cast<uint32_t>(wb.first);
                depths[{std::min(ca, cb), std::max(ca, cb)}].insert(wa.second);
            }
        }
        std::vector<MiyuraRigX2Link> links;
        for (const auto& kv : depths) {
            uint32_t start = 0, len = 0;
            auto flush = [&]() {
                if (len == 0) return;
                MiyuraRigX2Link l{};
                l.chain_a = kv.first.first;
                l.chain_b = kv.first.second;
                l.first_depth = start;
                l.pair_count = len;
                l.stiffness = opts->stiffness;
                l.max_stretch_ratio = opts->max_stretch_ratio;
                links.push_back(l);
                len = 0;
            };
            for (uint32_t d : kv.second) {
                if (len > 0 && d == start + len) {
                    ++len;
                } else {
                    flush();
                    start = d;
                    len = 1;
                }
            }
            flush();
        }
        if (links.empty()) return miyura_rig_set_x2_links(ctx, nullptr, 0, err);
        const MiyuraRigStatus s = miyura_rig_set_x2_links(ctx, links.data(), static_cast<uint32_t>(links.size()), err);
        if (s != MIYURA_RIG_OK) return s;
        const float iter_f = static_cast<float>(iteration_count);
        return miyura_rig_set_extension_param(ctx, 2u, "iteration_count", 15, &iter_f, 1, err);
    });
}

}  // extern "C"
