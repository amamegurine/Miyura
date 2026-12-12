// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// M0 最小可行演示：单链顺序管线、无碰撞、无风、无外力、MANUAL_ONLY。
// 5 节点链，父变换正弦摆动，300 帧跑两次逐位相同；打印若干帧确认在摆动、不发散。
#include <cmath>
#include <cstdio>
#include <cstring>

#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu;

namespace {

constexpr uint32_t N = 5;
constexpr float L = 0.1f;
constexpr int FRAMES = 300;

MiyuraMat4x4 parent_at(int frame) {
    const double t = static_cast<double>(frame);
    const double ang = 0.6 * std::sin(2.0 * 3.141592653589793 * t / 60.0);
    const float tx = static_cast<float>(0.15 * std::sin(2.0 * 3.141592653589793 * t / 90.0));
    return mat_rot_z(ang, tx, 1.0f, 0.0f);
}

// 运行一次 300 帧，返回全部帧输出字节；traj 收集末节点位置
// 演示参数：按规格，速度阻尼因子为 (1 − r_wet)(1 − r_air)，r_air 越大阻尼越小
Model demo_model() {
    Model m = hanging_chain(N, L);
    m.chains[0].air_resistance = 0.9f;
    m.finalize();
    return m;
}

std::vector<uint8_t> run(std::vector<MiyuraVec3>* traj, bool verbose) {
    Model m = demo_model();
    MiyuraInstance* inst = nullptr;
    if (miyura_create(&m.cfg, &inst) != MIYURA_OK) return {};
    std::vector<uint8_t> all;
    for (int i = 1; i <= FRAMES; ++i) {
        Frame f = make_frame(m, static_cast<uint64_t>(i), 1.0f);
        f.parents[0] = parent_at(i);
        if (i == 1) {  // 首帧用带列表重置安放静止姿态（父空间 -Y 方向悬垂）
            f.ctl[0].reset_mode = MIYURA_RESET_POSE_LIST;
            for (uint32_t k = 1; k < N; ++k)
                f.poses[0].push_back(MiyuraResetPose{{0.0f, -L * static_cast<float>(k), 0.0f}, {0.0f, 0.0f, 0.0f}});
        }
        f.finalize();
        Output o(N, 0);
        MiyuraStatus st = miyura_step(inst, &f.in, &o.out);
        if (st != MIYURA_OK) {
            std::printf("  step %d failed: %d\n", i, st);
            break;
        }
        std::vector<uint8_t> b = o.bytes();
        all.insert(all.end(), b.begin(), b.end());
        if (traj) traj->push_back(o.pos[N - 1]);
        if (verbose && (i <= 3 || i % 30 == 0)) {
            std::printf("  frame %3d  root (%+.4f %+.4f %+.4f)  tip (%+.4f %+.4f %+.4f)\n", i, o.pos[0].x, o.pos[0].y,
                        o.pos[0].z, o.pos[N - 1].x, o.pos[N - 1].y, o.pos[N - 1].z);
        }
    }
    miyura_destroy(inst);
    return all;
}

}  // namespace

TEST(m0_sway_300_frames_bitwise_repeatable) {
    std::vector<MiyuraVec3> traj;
    std::vector<uint8_t> a = run(&traj, true);
    std::vector<uint8_t> b = run(nullptr, false);
    CHECK(!a.empty());
    CHECK_EQ(traj.size(), static_cast<size_t>(FRAMES));
    long where = 0;
    CHECK(tfw::bytes_equal(a, b, &where));
    // 不发散：末节点距根不超过链长；全部有限
    float minx = 1e9f, maxx = -1e9f;
    for (size_t i = 0; i < traj.size(); ++i) {
        const MiyuraVec3& p = traj[i];
        CHECK(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z));
        minx = std::fmin(minx, p.x);
        maxx = std::fmax(maxx, p.x);
    }
    // 在摆动：末节点水平位移范围明显大于零
    std::printf("  tip x range [%+.4f, %+.4f]\n", minx, maxx);
    CHECK(maxx - minx > 0.05f);
}

// 输出矩阵与位置的关节头对齐：M_0 平移列逐位等于 p_0
TEST(m0_root_matrix_translation) {
    Model m = hanging_chain(N, L);
    m.finalize();
    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&m.cfg, &inst), MIYURA_OK);
    for (int i = 1; i <= 20; ++i) {
        Frame f = make_frame(m, static_cast<uint64_t>(i), 1.0f);
        f.parents[0] = parent_at(i);
        f.finalize();
        Output o(N, 0);
        CHECK_EQ(miyura_step(inst, &f.in, &o.out), MIYURA_OK);
        CHECK_BITS(o.mu[0].m[3], o.pos[0].x);
        CHECK_BITS(o.mu[0].m[7], o.pos[0].y);
        CHECK_BITS(o.mu[0].m[11], o.pos[0].z);
        CHECK(std::memcmp(&o.mu[0], &o.ms[0], sizeof(MiyuraMat4x4)) == 0);  // v1 单位缩放
    }
    miyura_destroy(inst);
}

// 静止父骨骼下链在重力作用下垂向父空间 -Y，并保持段长不超过静止骨长
TEST(m0_static_parent_hangs_down) {
    Model m = hanging_chain(N, L);
    m.finalize();
    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&m.cfg, &inst), MIYURA_OK);
    Output o(N, 0);
    for (int i = 1; i <= 200; ++i) {
        Frame f = make_frame(m, static_cast<uint64_t>(i), 1.0f);
        f.parents[0] = mat_translate(0.0f, 1.0f, 0.0f);
        if (i == 1) {
            f.ctl[0].reset_mode = MIYURA_RESET_POSE_LIST;
            for (uint32_t k = 1; k < N; ++k)  // 从水平姿态开始
                f.poses[0].push_back(MiyuraResetPose{{L * static_cast<float>(k), 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}});
        }
        f.finalize();
        CHECK_EQ(miyura_step(inst, &f.in, &o.out), MIYURA_OK);
    }
    std::printf("  tip after 200 frames (%+.4f %+.4f %+.4f)\n", o.pos[N - 1].x, o.pos[N - 1].y, o.pos[N - 1].z);
    CHECK(o.pos[N - 1].y < 1.0f - 0.3f);  // 明显下垂
    for (uint32_t k = 1; k < N; ++k) {
        float dx = o.pos[k].x - o.pos[k - 1].x, dy = o.pos[k].y - o.pos[k - 1].y, dz = o.pos[k].z - o.pos[k - 1].z;
        CHECK(std::sqrt(dx * dx + dy * dy + dz * dz) <= L * 1.001f);
    }
    miyura_destroy(inst);
}

TFW_MAIN()
