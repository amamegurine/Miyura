// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// M3 集成：群组管线 + 阶段 D 线段碰撞 + 阶段 F.2 朝向参考经公开 C ABI 同时工作。
#include <cmath>
#include <cstdio>
#include <cstring>

#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu;

namespace {

constexpr uint32_t N = 4;
constexpr float L = 0.1f;

// 竖直悬垂的链，骨段 (0,1) 中点 (0, 0.95, 0) 旁放一个绑在骨骼 1 上的静态球：
// 两端节点都在合成半径之外，只有线段碰撞会命中。
Model segment_model(uint8_t collision_mode) {
    Model m = hanging_chain(N, L);
    m.chains[0].compute_mode = MIYURA_COMPUTE_MODE_GROUP_PREFERRED;
    m.chains[0].collision_mode = collision_mode;
    m.chains[0].stiffness = 0.0f;
    m.chains[0].gravity = 0.0f;
    m.prim[0].push_back(MiyuraStaticCollider{MIYURA_COLLIDER_SPHERE, 1, MIYURA_BONE_ID_NONE, 0.03f,
                                             {0.02f, 0.95f, 0.0f}, {0.0f, 0.0f, 0.0f}});
    m.finalize();
    return m;
}

std::vector<MiyuraVec3> run(uint8_t collision_mode, int frames) {
    Model m = segment_model(collision_mode);
    MiyuraInstance* inst = nullptr;
    if (miyura_create(&m.cfg, &inst) != MIYURA_OK) return {};
    Output o(N, 0);
    for (int i = 1; i <= frames; ++i) {
        Frame f = make_frame(m, static_cast<uint64_t>(i), 1.0f);
        f.parents[0] = mat_translate(0.0f, 1.0f, 0.0f);
        f.bones.push_back(MiyuraBoneTransform{1, mat_identity()});
        if (i == 1) {
            f.ctl[0].reset_mode = MIYURA_RESET_POSE_LIST;
            for (uint32_t k = 1; k < N; ++k)
                f.poses[0].push_back(MiyuraResetPose{{0.0f, -L * static_cast<float>(k), 0.0f}, {0.0f, 0.0f, 0.0f}});
        }
        f.finalize();
        if (miyura_step(inst, &f.in, &o.out) != MIYURA_OK) {
            miyura_destroy(inst);
            return {};
        }
    }
    miyura_destroy(inst);
    return o.pos;
}

}  // namespace

// 骨段 (0,1) 到球心的距离
static float seg_dist(const std::vector<MiyuraVec3>& p) {
    float ax = p[1].x - p[0].x, ay = p[1].y - p[0].y;
    float wx = 0.02f - p[0].x, wy = 0.95f - p[0].y;
    float t = (wx * ax + wy * ay) / (ax * ax + ay * ay);
    t = t < 0.0f ? 0.0f : (t > 1.0f ? 1.0f : t);
    float dx = p[0].x + t * ax - 0.02f, dy = p[0].y + t * ay - 0.95f;
    return std::sqrt(dx * dx + dy * dy);
}

TEST(m3_segment_collision_pushes_chain_via_abi) {
    std::vector<MiyuraVec3> none = run(MIYURA_COLLISION_MODE_POINT_ONLY, 3);
    CHECK(none.size() == N);
    if (none.size() != N) return;
    CHECK(std::fabs(none[1].x) < 1e-6f);  // 仅点碰撞：两端节点都在球外，链不受影响
    float prev = 0.02f;                    // 初始骨段到球心距离
    for (int frames : {2, 3, 6, 20}) {
        std::vector<MiyuraVec3> seg = run(MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE1, frames);
        CHECK(seg.size() == N);
        if (seg.size() != N) return;
        CHECK(seg[1].x < -1e-3f);          // 节点 1 被推向 −X（球心在 +X 侧）
        CHECK_BITS(seg[0].x, none[0].x);   // 模式 2 根锁：根节点不动
        CHECK_BITS(seg[0].y, none[0].y);
        float d = seg_dist(seg);
        std::printf("  frames %2d: seg01 to sphere center %.5f (R = 0.05)\n", frames, d);
        // 每帧长度约束先拉回、线段碰撞再推开：距离单调增大并趋向合成半径，规格不保证一帧内完全推出
        CHECK(d > prev);
        CHECK(d < 0.05f + 1e-3f);
        prev = d;
    }
}

TEST(m3_group_with_segment_and_orient_repeatable) {
    auto run_all = [] {
        Model m = segment_model(MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE2);
        m.add_chain(N, L);  // 第二条链：节点 2 的朝向参考指向第一条链
        m.chains[1].compute_mode = MIYURA_COMPUTE_MODE_AUTO;
        MiyuraOrientRefDesc& o = m.nodes[1][1].orient_ref;
        o.enabled = 1;
        o.target_n = MiyuraNodeRef{1, 2, 0, {0, 0, 0}};
        o.target_u = MiyuraNodeRef{0, 1, 0, {0, 0, 0}};
        o.target_d = MiyuraNodeRef{0, 3, 0, {0, 0, 0}};
        o.target_l = MiyuraNodeRef{1, 1, 0, {0, 0, 0}};
        o.target_r = MiyuraNodeRef{1, 3, 0, {0, 0, 0}};
        o.local_correction = mat_identity();
        m.finalize();
        std::vector<uint8_t> all;
        MiyuraInstance* inst = nullptr;
        if (miyura_create(&m.cfg, &inst) != MIYURA_OK) return all;
        for (int i = 1; i <= 60; ++i) {
            Frame f = make_frame(m, static_cast<uint64_t>(i), 1.0f);
            f.parents[0] = mat_rot_z(0.4 * std::sin(i * 0.1), 0.0f, 1.0f, 0.0f);
            f.parents[1] = mat_rot_z(-0.3 * std::sin(i * 0.13), 0.3f, 1.0f, 0.0f);
            f.bones.push_back(MiyuraBoneTransform{1, mat_identity()});
            f.finalize();
            Output out(2 * N, 0);
            if (miyura_step(inst, &f.in, &out.out) != MIYURA_OK) break;
            std::vector<uint8_t> b = out.bytes();
            all.insert(all.end(), b.begin(), b.end());
        }
        miyura_destroy(inst);
        return all;
    };
    std::vector<uint8_t> a = run_all(), b = run_all();
    CHECK(!a.empty());
    CHECK(a.size() == 60u * (2 * N) * (12 + 64 + 64));
    CHECK(a == b);
}

TFW_MAIN()
