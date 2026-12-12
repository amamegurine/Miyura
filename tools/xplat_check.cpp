// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 跨编译器交叉验证驱动（第 3 项的 core 部分：合成驱动输出、快照一方存另一方读续跑与直跑）。
// 不进 CMake：由 tools/xplat_check.cmd 分别用 MSVC 与 clang-cl 编译，链接对应构建目录的 core 静态库。
// 只经公开 C ABI 与 tests/util 的模型 / 帧构造工具。
// 用法：
//   xplat_check run  <snap_out>   直跑全部帧，在第 kCut 帧之后把快照写到 snap_out；打印各场景的输出哈希
//   xplat_check resume <snap_in>  从 snap_in 读快照，续跑 kCut+1..kFrames 帧，打印续跑段的输出哈希
// 比较方法：两种构建的 run 输出逐行相同、快照文件逐字节相同；任一构建 resume 另一构建的快照，
// 续跑段哈希等于两种构建 run 打印的 tail 哈希。

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "miyura/miyura.h"
#include "test_util.h"

using namespace tu;

namespace {

constexpr uint32_t kFrames = 240;
constexpr uint32_t kCut = 120;
uint64_t g_hits[4];  // 汇总记录累计：点命中、骨段命中、铰链夹紧、残差族非零帧数（确认场景不是空跑）

struct Hash {  // FNV-1a 64
    uint64_t h = 1469598103934665603ull;
    void add(const void* p, size_t n) {
        const uint8_t* b = static_cast<const uint8_t*>(p);
        for (size_t i = 0; i < n; ++i) {
            h ^= b[i];
            h *= 1099511628211ull;
        }
    }
};

// 三条链：链 0 群组管线 + 球 / 胶囊；链 1 群组管线 + HINGE_YIELD | SEG_CAPSULE_DIMLESS | ZERO_INJECT、碰撞模式 1；
// 链 2 单链顺序管线。有重力、刚度、空气阻力；残差诊断开启。
struct Scene {
    Model m;
    std::vector<MiyuraChainDescEx> ex;
    MiyuraModelDesc desc{};
    MiyuraInstanceConfig cfg{};
    explicit Scene(uint32_t policy) {
        m = hanging_chain(6, 0.05f);
        m.add_chain(5, 0.06f);
        m.add_chain(4, 0.05f);
        for (uint32_t c = 0; c < 3; ++c) {
            MiyuraChainDesc& ch = m.chains[c];
            ch.gravity = 0.4f + 0.1f * static_cast<float>(c);
            ch.stiffness = 0.05f;
            ch.air_resistance = 0.9f;
            ch.compute_mode = c < 2 ? MIYURA_COMPUTE_MODE_GROUP_PREFERRED : MIYURA_COMPUTE_MODE_SINGLE_CHAIN_ONLY;
            if (c < 2) ch.collision_mode = static_cast<uint8_t>(c == 0 ? 2 : 1);
            for (auto& nd : m.nodes[c]) nd.collision_radius = 0.006f;
        }
        m.prim[0] = {MiyuraStaticCollider{MIYURA_COLLIDER_SPHERE, 1u, MIYURA_BONE_ID_NONE, 0.04f,
                                          {0.03f, -0.12f, 0.01f}, {0.0f, 0.0f, 0.0f}},
                     MiyuraStaticCollider{MIYURA_COLLIDER_CAPSULE, 1u, 1u, 0.02f,
                                          {-0.05f, -0.2f, -0.03f}, {0.05f, -0.18f, 0.04f}}};
        m.prim[1] = {MiyuraStaticCollider{MIYURA_COLLIDER_CAPSULE, 1u, 1u, 0.015f,
                                          {-0.004f, -0.1f, -0.004f}, {0.004f, -0.1f, 0.004f}},
                     MiyuraStaticCollider{MIYURA_COLLIDER_SPHERE, 1u, MIYURA_BONE_ID_NONE, 0.03f,
                                          {0.02f, -0.22f, 0.0f}, {0.0f, 0.0f, 0.0f}}};
        MiyuraTimeAdapterConfig& t = m.cfg.time_adapter;
        t.policy = policy;
        if (policy == MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP_CONST_DELAY) {
            t.ref_frame_rate_hz = 60.0f;
            t.fixed_step_ref_frames = 1.0f;
            t.max_substeps = 4;
        }
        m.finalize();
        ex.resize(m.chains.size());
        for (size_t c = 0; c < ex.size(); ++c) {
            std::memset(&ex[c], 0, sizeof ex[c]);
            ex[c].base = m.chains[c];
            ex[c].base.struct_size = sizeof(MiyuraChainDescEx);
        }
        ex[1].flags = MIYURA_CHAIN_FLAG_HINGE_YIELD | MIYURA_CHAIN_FLAG_SEG_CAPSULE_DIMLESS | MIYURA_CHAIN_FLAG_ZERO_INJECT;
        desc = m.desc;
        desc.chains = reinterpret_cast<const MiyuraChainDesc*>(ex.data());
        cfg = m.cfg;
        cfg.struct_size = sizeof(MiyuraInstanceConfig);
        cfg.model = &desc;
        cfg.diag_flags = MIYURA_DIAG_RESIDUALS;
    }
};

// 第 k 帧的输入：父变换绕 Z 摆动并平移，帧间隔在 1/60 附近抖动
Frame frame_at(const Model& m, uint32_t k) {
    Frame f = make_frame(m, k, 1.0f);
    const double a = 0.6 * std::sin(0.07 * k) + 0.2 * std::sin(0.31 * k);
    for (size_t p = 0; p < f.parents.size(); ++p)
        f.parents[p] = mat_rot_z(a, 0.15f * static_cast<float>(p) + 0.03f * static_cast<float>(std::sin(0.05 * k)),
                                 1.0f, 0.0f);
    f.in.role_wind = MiyuraVec3{0.2f, 0.0f, 0.1f};
    f.bones.assign(1, MiyuraBoneTransform{});  // 静态碰撞体挂在碰撞骨 1 上，随帧小幅平移
    f.bones[0].bone_id = 1;
    f.bones[0].transform = mat_translate(0.01f * static_cast<float>(std::sin(0.11 * k)), 1.0f, 0.0f);
    f.finalize();
    return f;
}
float delta_at(uint32_t k) { return (k % 3u == 0u) ? (1.0f / 120.0f) : ((k % 5u == 0u) ? (1.0f / 30.0f) : (1.0f / 60.0f)); }

MiyuraTimeAdvanceInput adv_of(const Frame& f) {
    MiyuraTimeAdvanceInput a{};
    a.struct_size = sizeof a;
    a.role_wind = f.in.role_wind;
    a.external_parent_count = f.in.external_parent_count;
    a.chain_count = f.in.chain_count;
    a.collision_bone_count = f.in.collision_bone_count;
    a.dynamic_collider_count = f.in.dynamic_collider_count;
    a.external_parent_transforms = f.in.external_parent_transforms;
    a.chains = f.in.chains;
    a.collision_bones = f.in.collision_bones;
    a.dynamic_colliders = f.in.dynamic_colliders;
    return a;
}

bool one_frame(MiyuraInstance* p, const Scene& s, uint32_t k, bool adv, Hash* h) {
    const Frame f = frame_at(s.m, k);
    Output o(total_nodes(s.m), total_terminals(s.m));
    MiyuraStatus st;
    uint32_t subs = 0;
    if (adv) {
        MiyuraTimeAdvanceInput a = adv_of(f);
        st = miyura_advance_time(p, delta_at(k), &a, &o.out, &subs);
    } else {
        st = miyura_step(p, &f.in, &o.out);
        if (st != MIYURA_OK) std::fprintf(stderr, "step %u status %d\n", k, static_cast<int>(st));
    }
    h->add(&st, sizeof st);
    h->add(&subs, sizeof subs);
    const std::vector<uint8_t> b = o.bytes();
    h->add(b.data(), b.size());
    for (int32_t c = -1; c < 3; ++c) {
        MiyuraFrameStats fs{};
        fs.struct_size = sizeof fs;
        if (miyura_read_frame_stats(p, c, &fs) != MIYURA_OK) return false;
        h->add(&fs, sizeof fs);
        if (c == -1) {
            g_hits[0] += fs.point_hits_primary;
            g_hits[1] += fs.segment_hits_primary;
            g_hits[2] += fs.hinge_clamps;
            g_hits[3] += fs.residual_mask != 0u ? 1u : 0u;
        }
    }
    return st == MIYURA_OK;
}

bool warm(MiyuraInstance* p, const Scene& s) {
    const Frame f = frame_at(s.m, 0);
    MiyuraWarmupInput w{};
    w.struct_size = sizeof w;
    w.role_wind = f.in.role_wind;
    w.external_parent_count = f.in.external_parent_count;
    w.chain_count = f.in.chain_count;
    w.external_parent_transforms = f.in.external_parent_transforms;
    w.chains = f.in.chains;
    w.collision_bone_count = f.in.collision_bone_count;
    w.collision_bones = f.in.collision_bones;
    return miyura_warmup(p, &w, 8, nullptr) == MIYURA_OK;
}

std::vector<uint8_t> save(MiyuraInstance* p) {
    uint32_t n = 0;
    miyura_query_state_size(p, &n);
    std::vector<uint8_t> b(n);
    if (miyura_save_state(p, b.data(), n) != MIYURA_OK) b.clear();
    return b;
}

const char* kNames[2] = {"step_manual", "advance_policy4"};

int run_mode(const char* snap_path) {
    std::FILE* fo = std::fopen(snap_path, "wb");
    if (!fo) return 2;
    for (int sc = 0; sc < 2; ++sc) {
        const bool adv = sc == 1;
        Scene s(adv ? MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP_CONST_DELAY : MIYURA_TIME_POLICY_MANUAL_ONLY);
        MiyuraInstance* p = nullptr;
        if (miyura_create(&s.cfg, &p) != MIYURA_OK) {
            MiyuraErrorDetail d{};
            d.struct_size = sizeof d;
            miyura_validate_config(&s.cfg, &d);
            std::fprintf(stderr, "create failed: status %d field 0x%04x chain %d node %d item %d\n",
                         static_cast<int>(d.status), d.field_code, d.chain_index, d.node_index, d.item_index);
            return 3;
        }
        if (!warm(p, s)) {
            std::fprintf(stderr, "warmup failed\n");
            return 3;
        }
        Hash all, tail;
        bool ok = true;
        std::vector<uint8_t> snap;
        for (uint32_t k = 1; k <= kFrames; ++k) {
            Hash fh;
            ok = one_frame(p, s, k, adv, &fh) && ok;
            all.add(&fh.h, sizeof fh.h);
            if (k > kCut) tail.add(&fh.h, sizeof fh.h);
            if (k == kCut) snap = save(p);
        }
        const std::vector<uint8_t> fin = save(p);
        Hash sh, fhash;
        sh.add(snap.data(), snap.size());
        fhash.add(fin.data(), fin.size());
        const uint32_t n = static_cast<uint32_t>(snap.size());
        std::fwrite(&n, 4, 1, fo);
        std::fwrite(snap.data(), 1, snap.size(), fo);
        std::printf("%s hits point=%llu segment=%llu hinge=%llu residual_frames=%llu\n", kNames[sc],
                    static_cast<unsigned long long>(g_hits[0]), static_cast<unsigned long long>(g_hits[1]),
                    static_cast<unsigned long long>(g_hits[2]), static_cast<unsigned long long>(g_hits[3]));
        for (uint64_t& v : g_hits) v = 0;
        std::printf("%s ok=%d all=%016llx tail=%016llx snap=%016llx(%u B) final_state=%016llx\n", kNames[sc], ok ? 1 : 0,
                    static_cast<unsigned long long>(all.h), static_cast<unsigned long long>(tail.h),
                    static_cast<unsigned long long>(sh.h), n, static_cast<unsigned long long>(fhash.h));
        miyura_destroy(p);
    }
    std::fclose(fo);
    return 0;
}

int resume_mode(const char* snap_path) {
    std::FILE* fi = std::fopen(snap_path, "rb");
    if (!fi) return 2;
    for (int sc = 0; sc < 2; ++sc) {
        const bool adv = sc == 1;
        uint32_t n = 0;
        if (std::fread(&n, 4, 1, fi) != 1) return 4;
        std::vector<uint8_t> snap(n);
        if (std::fread(snap.data(), 1, n, fi) != n) return 4;
        Scene s(adv ? MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP_CONST_DELAY : MIYURA_TIME_POLICY_MANUAL_ONLY);
        MiyuraInstance* p = nullptr;
        if (miyura_create(&s.cfg, &p) != MIYURA_OK) return 3;
        const MiyuraStatus ls = miyura_load_state(p, snap.data(), n);
        Hash tail;
        bool ok = ls == MIYURA_OK;
        for (uint32_t k = kCut + 1; k <= kFrames; ++k) {
            Hash fh;
            ok = one_frame(p, s, k, adv, &fh) && ok;
            tail.add(&fh.h, sizeof fh.h);
        }
        const std::vector<uint8_t> fin = save(p);
        Hash fhash;
        fhash.add(fin.data(), fin.size());
        std::printf("%s ok=%d tail=%016llx final_state=%016llx\n", kNames[sc], ok ? 1 : 0,
                    static_cast<unsigned long long>(tail.h), static_cast<unsigned long long>(fhash.h));
        miyura_destroy(p);
    }
    std::fclose(fi);
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 3) {
        std::fprintf(stderr, "usage: xplat_check run|resume <snapshot file>\n");
        return 1;
    }
    if (std::strcmp(argv[1], "run") == 0) return run_mode(argv[2]);
    if (std::strcmp(argv[1], "resume") == 0) return resume_mode(argv[2]);
    return 1;
}
