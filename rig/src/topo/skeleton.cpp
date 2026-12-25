// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <algorithm>
#include "common/rmath.h"

#include "topo/rigmodel.h"

namespace miyura_rig {

namespace {
bool fail(Error& e, uint32_t code, uint32_t kind, int32_t bone, const std::string& name = std::string()) {
    e = Error();
    e.code = code;
    e.object_kind = kind;
    e.object_index = bone;
    e.bone_index = bone;
    e.bone_name = name;
    return false;
}
double dist3(const float a[3], const float b[3]) {
    double s = 0;
    for (int k = 0; k < 3; ++k) {
        const double d = static_cast<double>(b[k]) - a[k];
        s += d * d;
    }
    return sqrt_d(s);
}

// 骨尾不可信的骨架：FBX 导入的骨架，骨尾方向是导入器按关节局部轴定的，与子骨无关。
// 统计“恰有一个子骨”的骨中骨尾指向子骨头部（夹角余弦 > 0.9）的比例；样本 >= 8 且比例 < 0.5 时判为不可信，
// 把几何骨尾按子骨头部修正（细则见下）。
// 只改头尾几何（链节点、网格拟合轴、骨长），静止矩阵不变。
void repair_tails(Skeleton& sk) {
    const size_t n = sk.bones.size();
    uint32_t samples = 0, aligned = 0;
    for (size_t i = 0; i < n; ++i) {
        const Bone& b = sk.bones[i];
        if (sk.children[i].size() != 1 || b.length < kMinSegmentLength) continue;
        const Bone& c = sk.bones[sk.children[i][0]];
        const double dc = dist3(b.head, c.head);
        if (dc < kMinSegmentLength) continue;
        double dot = 0;
        for (int k = 0; k < 3; ++k)
            dot += (static_cast<double>(b.tail[k]) - b.head[k]) * (static_cast<double>(c.head[k]) - b.head[k]);
        ++samples;
        if (dot / (b.length * dc) > 0.9) ++aligned;
    }
    if (samples < 8 || 2 * aligned >= samples) return;
    sk.tails_repaired = 1;
    // 修正规则：
    // - 单子骨：骨尾 = 子骨头部；
    // - 多子骨：只取“顺着父骨延伸方向”的子骨（dot(子头 - 本头, 本头 - 父头) > 0，无父骨时取全部）的头部均值，
    //   避免腰 / 头这类上下、前后都有子骨的枢纽被抵消或拉歪；
    // - 无可用子骨、或算出的长度 < max(父段长 * 0.3, 1 cm)：沿父段方向（本头 - 父头）延伸父段长度；
    // - 无父骨又无可用子骨：方向无从推断，标 tail_unknown，几何保持原样。
    for (uint32_t i : sk.topo) {
        Bone& b = sk.bones[i];
        const auto& ch = sk.children[i];
        double pd[3] = {0, 0, 0}, plen = 0;
        if (b.parent >= 0) {
            const Bone& pb = sk.bones[static_cast<size_t>(b.parent)];
            for (int k = 0; k < 3; ++k) pd[k] = static_cast<double>(b.head[k]) - pb.head[k];
            plen = sqrt_d(pd[0] * pd[0] + pd[1] * pd[1] + pd[2] * pd[2]);
        }
        const bool has_pdir = plen >= kMinSegmentLength;
        double tgt[3] = {0, 0, 0};
        uint32_t used = 0;
        for (uint32_t c : ch) {
            double d[3];
            for (int k = 0; k < 3; ++k) d[k] = static_cast<double>(sk.bones[c].head[k]) - b.head[k];
            if (ch.size() > 1 && has_pdir && d[0] * pd[0] + d[1] * pd[1] + d[2] * pd[2] <= 0.0) continue;
            for (int k = 0; k < 3; ++k) tgt[k] += sk.bones[c].head[k];
            ++used;
        }
        double len = 0;
        if (used) {
            for (int k = 0; k < 3; ++k) tgt[k] /= static_cast<double>(used);
            for (int k = 0; k < 3; ++k) len += (tgt[k] - b.head[k]) * (tgt[k] - b.head[k]);
            len = sqrt_d(len);
        }
        const double min_len = std::max(kMinSegmentLength, has_pdir ? std::max(0.3 * plen, 0.01) : kMinSegmentLength);
        if (used && (len >= min_len || (ch.size() == 1 && len >= kMinSegmentLength))) {
            for (int k = 0; k < 3; ++k) b.tail[k] = to_f32(tgt[k]);
            b.length = dist3(b.head, b.tail);
        } else if (has_pdir) {
            for (int k = 0; k < 3; ++k) b.tail[k] = to_f32(static_cast<double>(b.head[k]) + pd[k]);  // 方向 = 父段方向，长度 = 父段长
            b.length = dist3(b.head, b.tail);
        } else {
            b.tail_unknown = 1;
        }
    }
}
}  // namespace

bool build_skeleton(const HostConvention& conv, const MiyuraRigSkeletonDesc& in, Skeleton& out, Error& err) {
    const uint32_t n = in.bone_count;
    if (n == 0 || n > kMaxBones) return fail(err, n == 0 ? CODE_EMPTY_VALUE : CODE_LIMIT_EXCEEDED, OBJ_MODEL, -1);
    if (!in.bones || !in.rest_matrices || !in.head_positions || !in.tail_positions)
        return fail(err, CODE_BAD_SKELETON, OBJ_MODEL, -1);
    Skeleton sk;
    sk.bones.resize(n);
    sk.children.resize(n);
    for (uint32_t i = 0; i < n; ++i) {
        const MiyuraRigBoneEntry& e = in.bones[i];
        Bone& b = sk.bones[i];
        if (e.name_len != 0 && !e.name) return fail(err, CODE_BAD_SKELETON, OBJ_BONE, static_cast<int32_t>(i));
        b.name.assign(e.name ? e.name : "", e.name_len);
        b.parent = e.parent;
        b.flags = e.flags;
        if (e.parent < -1 || e.parent >= static_cast<int32_t>(n) || e.parent == static_cast<int32_t>(i))
            return fail(err, CODE_BAD_SKELETON, OBJ_BONE, static_cast<int32_t>(i), b.name);
        if (!convert_matrix(conv, static_cast<const char*>(in.rest_matrices) +
                                      static_cast<size_t>(i) * 16 * (conv.element_type ? sizeof(double) : sizeof(float)),
                            b.rest, err)) {
            err.bone_index = static_cast<int32_t>(i);
            err.object_index = static_cast<int32_t>(i);
            err.bone_name = b.name;
            return false;
        }
        for (int which = 0; which < 2; ++which) {
            const void* base = which == 0 ? in.head_positions : in.tail_positions;
            double p[3], o[3];
            for (int k = 0; k < 3; ++k) {
                p[k] = read_element(conv, base, static_cast<size_t>(i) * 3 + static_cast<size_t>(k));
                if (!finite_d(p[k])) return fail(err, CODE_NON_FINITE_INPUT, OBJ_BONE, static_cast<int32_t>(i), b.name);
            }
            convert_point_d(conv, p, o);
            float* dst = which == 0 ? b.head : b.tail;
            for (int k = 0; k < 3; ++k) {
                dst[k] = to_f32(o[k]);
                if (!finite_d(dst[k])) return fail(err, CODE_NON_FINITE_INPUT, OBJ_BONE, static_cast<int32_t>(i), b.name);
            }
        }
        double d[3] = {static_cast<double>(b.tail[0]) - b.head[0], static_cast<double>(b.tail[1]) - b.head[1],
                       static_cast<double>(b.tail[2]) - b.head[2]};
        b.length = sqrt_d(((d[0] * d[0]) + (d[1] * d[1])) + (d[2] * d[2]));
    }
    for (uint32_t i = 0; i < n; ++i)
        if (sk.bones[i].parent >= 0) sk.children[static_cast<size_t>(sk.bones[i].parent)].push_back(i);
    // 拓扑序：父在前；用迭代遍历，未到达的骨骼必在环上
    std::vector<uint8_t> seen(n, 0);
    for (uint32_t i = 0; i < n; ++i)
        if (sk.bones[i].parent < 0) {
            std::vector<uint32_t> stack{i};
            while (!stack.empty()) {
                uint32_t b = stack.back();
                stack.pop_back();
                seen[b] = 1;
                sk.topo.push_back(b);
                const auto& ch = sk.children[b];
                for (size_t k = ch.size(); k-- > 0;) stack.push_back(ch[k]);
            }
        }
    for (uint32_t i = 0; i < n; ++i)
        if (!seen[i]) return fail(err, CODE_BAD_SKELETON, OBJ_BONE, static_cast<int32_t>(i), sk.bones[i].name);
    repair_tails(sk);
    // 诊断
    const int ax = static_cast<int>(conv.bone_axis / 2);   // 宿主轴 0..2
    const double asign = (conv.bone_axis % 2 == 0) ? 1.0 : -1.0;
    int jx = 0;  // 对应的权威轴
    for (int j = 0; j < 3; ++j)
        if (conv.perm[j] == ax) jx = j;
    const double lsign = asign * conv.sign[jx];
    for (uint32_t i = 0; i < n; ++i) {
        Bone& b = sk.bones[i];
        if (b.length < kMinSegmentLength) ++sk.zero_length;
        double dh = 0;
        for (int k = 0; k < 3; ++k) {
            double d = static_cast<double>(b.rest[4 * k + 3]) - b.head[k];
            dh += d * d;
        }
        if (sqrt_d(dh) > 1e-4) {
            ++sk.head_mismatch;
            if (sk.first_head_mismatch < 0) sk.first_head_mismatch = static_cast<int32_t>(i);
        }
        if (b.length >= kMinSegmentLength) {
            double dot = 0;
            for (int k = 0; k < 3; ++k)
                dot += lsign * static_cast<double>(b.rest[4 * k + jx]) * (static_cast<double>(b.tail[k]) - b.head[k]);
            if (dot / b.length < 0.99) {
                ++sk.axis_mismatch;
                if (sk.first_axis_mismatch < 0) sk.first_axis_mismatch = static_cast<int32_t>(i);
            }
        }
    }
    out = std::move(sk);
    return true;
}

bool skeleton_from_bones(std::vector<Bone>&& bones, Skeleton& out, Error& err) {
    const size_t n = bones.size();
    if (n == 0 || n > kMaxBones) return fail(err, n == 0 ? CODE_EMPTY_VALUE : CODE_LIMIT_EXCEEDED, OBJ_MODEL, -1);
    Skeleton sk;
    sk.bones = std::move(bones);
    sk.children.resize(n);
    for (size_t i = 0; i < n; ++i) {
        Bone& b = sk.bones[i];
        if (b.parent < -1 || b.parent >= static_cast<int32_t>(n) || b.parent == static_cast<int32_t>(i))
            return fail(err, CODE_BAD_SKELETON, OBJ_BONE, static_cast<int32_t>(i), b.name);
        // the length as build_skeleton (and the tail repair) computes it from the stored head and tail
        double d[3] = {static_cast<double>(b.tail[0]) - b.head[0], static_cast<double>(b.tail[1]) - b.head[1],
                       static_cast<double>(b.tail[2]) - b.head[2]};
        b.length = sqrt_d(((d[0] * d[0]) + (d[1] * d[1])) + (d[2] * d[2]));
        if (b.parent >= 0) sk.children[static_cast<size_t>(b.parent)].push_back(static_cast<uint32_t>(i));
    }
    std::vector<uint8_t> seen(n, 0);
    for (uint32_t i = 0; i < n; ++i)
        if (sk.bones[i].parent < 0) {
            std::vector<uint32_t> stack{i};
            while (!stack.empty()) {
                uint32_t b = stack.back();
                stack.pop_back();
                seen[b] = 1;
                sk.topo.push_back(b);
                const auto& ch = sk.children[b];
                for (size_t k = ch.size(); k-- > 0;) stack.push_back(ch[k]);
            }
        }
    for (uint32_t i = 0; i < n; ++i)
        if (!seen[i]) return fail(err, CODE_BAD_SKELETON, OBJ_BONE, static_cast<int32_t>(i), sk.bones[i].name);
    out = std::move(sk);
    return true;
}

}  // namespace miyura_rig
