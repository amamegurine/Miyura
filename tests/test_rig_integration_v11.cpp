// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// rig ABI 1.1 集成批次：
//   1. 时间策略 4：默认仍为 2；校验同策略 2；未知值拒收；输出为策略 2 推迟一个固定子步；离线烘焙拒收
//   2. 会话诊断位：未知位拒收；开启后残差掩码非零、输出与快照逐位不变；update_params 后仍记录
//   3. 核心帧统计转调：尺寸、空指针与链号校验；与直调核心逐字节相同；MiyuraRigFrameStats 仍为 32 字节
//   4. 构建位 1024 / 2048：只按位或、不覆盖既有位；512 仍拒收；热更新后保持
#include <cmath>
#include <cstring>
#include <vector>

#include "rig_synth.h"
#include "session.h"
#include "miyura/miyura.h"
#include "miyura_rig/miyura_rig.h"

using rs::new_err;

static_assert(sizeof(MiyuraRigFrameStats) == 32, "rig 帧统计保持 1.0 布局");
static_assert(MIYURA_RIG_ABI_MAJOR == 1 && MIYURA_RIG_ABI_MINOR >= 1, "rig ABI 1.1 起");

namespace {
constexpr double kPi = 3.14159265358979323846;

struct Rig {
    rs::Ctx ctx;
    rs::Synth syn;
    explicit Rig(uint32_t build_flags = 0) {
        ctx.conv_identity();
        ctx.load_rules_file();
        ctx.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
        int ref = syn.add("ref", -1, 0, 0, 0, 1, 0, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        int hips = syn.add("hips", ref, 0, 1, 0, 0, 1.1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        for (int i = 0; i < 3; ++i) {
            double a = 2.0 * kPi * i / 3.0;
            double d[3] = {0.25 * std::cos(a), -1.0, 0.25 * std::sin(a)};
            double h[3] = {0.15 * std::cos(a), 1.0, 0.15 * std::sin(a)};
            double dl = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
            int p = hips;
            for (int k = 0; k < 3; ++k) {
                std::string nm = "skirt_" + std::to_string(i) + "_" + std::to_string(k + 1);
                p = syn.add_dir(nm.c_str(), p, h, d, 0.1);
                for (int c = 0; c < 3; ++c) h[c] += d[c] / dl * 0.1;
            }
        }
        ctx.skeleton(syn);
        ctx.accept_suggestions();
        ctx.discover_group();
        CHECK(build(build_flags) == MIYURA_RIG_OK);
    }
    MiyuraRigStatus build(uint32_t flags) {
        MiyuraRigBuildOptions bo{};
        bo.struct_size = sizeof bo;
        bo.flags = MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST | flags;
        MiyuraRigError e = new_err();
        return miyura_rig_build_model(ctx.c, &bo, &e);
    }
    uint32_t nb() const { return static_cast<uint32_t>(syn.bones.size()); }
    std::vector<double> mats_at(double t) const {
        std::vector<double> out = syn.mats;
        double tx = 0.05 * std::sin(2.0 * kPi * 1.5 * t), tz = 0.03 * std::cos(2.0 * kPi * 0.7 * t);
        for (size_t b = 0; b < syn.bones.size(); ++b) {
            out[b * 16 + 3] += tx;
            out[b * 16 + 11] += tz;
        }
        return out;
    }
    std::vector<uint32_t> chain_flags() const {
        const MiyuraChainDescEx* ch = nullptr;
        uint32_t n = 0;
        CHECK(miyura_rig_get_model_ex(ctx.c, &ch, &n) == MIYURA_RIG_OK);
        std::vector<uint32_t> f;
        for (uint32_t i = 0; i < n; ++i) f.push_back(ch[i].flags);
        return f;
    }
};

// ref_hz = 1、dt = 1 s：每次调用恰好推进一个固定子步，累加器余量为 0（α == 0）
MiyuraRigSessionConfig cfg_of(uint32_t policy, uint32_t flags = 0) {
    MiyuraRigSessionConfig c{};
    c.struct_size = sizeof c;
    CHECK(miyura_rig_session_config_default(&c) == MIYURA_RIG_OK);
    c.time_policy = policy;
    c.ref_frame_rate_hz = 1.0f;
    c.flags = flags;
    if (policy == MIYURA_RIG_TIME_POLICY_MANUAL_ONLY) {
        c.max_substeps = 0;
        c.fixed_step_ref_frames = 0.0f;
    }
    return c;
}

MiyuraRigFrameInfo fi_of(int64_t f) {
    MiyuraRigFrameInfo fi{};
    fi.struct_size = sizeof fi;
    fi.frame_index = f;
    fi.dt_seconds = 1.0f;
    fi.global_wind[0] = 0.2f;
    fi.blend_weight = 1.0f;
    return fi;
}

struct Online {
    MiyuraRigSession* s = nullptr;
    uint32_t nout = 0;
    std::vector<std::vector<float>> q;
    std::vector<std::vector<uint8_t>> core_sum;  // 每帧读出的核心汇总统计（208 字节）
    ~Online() { miyura_rig_session_destroy(s); }
};

void run_online(const Rig& g, const MiyuraRigSessionConfig& cfg, uint32_t n, Online& o, const Rig* upd_ctx = nullptr,
                uint32_t upd_at = 0) {
    MiyuraRigError err = new_err();
    CHECK(miyura_rig_session_create(g.ctx.c, &cfg, &o.s, &err) == MIYURA_RIG_OK);
    MiyuraRigSessionInfo si{};
    si.struct_size = sizeof si;
    CHECK(miyura_rig_session_query_info(o.s, &si) == MIYURA_RIG_OK);
    o.nout = si.output_bone_count;
    for (uint32_t k = 0; k < n; ++k) {
        if (upd_ctx && k == upd_at) CHECK(miyura_rig_session_update_params(o.s, upd_ctx->ctx.c, &err) == MIYURA_RIG_OK);
        auto m = g.mats_at(double(k) * 0.1);
        MiyuraRigFrameInfo fi = fi_of(k);
        std::vector<float> q(size_t(o.nout) * 4);
        CHECK(miyura_rig_session_step_online(o.s, m.data(), nullptr, &fi, q.data(), nullptr, nullptr, &err) ==
              MIYURA_RIG_OK);
        o.q.push_back(q);
        std::vector<uint8_t> cs(sizeof(MiyuraFrameStats));
        CHECK(miyura_rig_session_read_core_frame_stats(o.s, -1, cs.data(), static_cast<uint32_t>(cs.size()), &err) ==
              MIYURA_RIG_OK);
        o.core_sum.push_back(cs);
    }
}

MiyuraFrameStats as_stats(const std::vector<uint8_t>& b) {
    MiyuraFrameStats s{};
    std::memcpy(&s, b.data(), sizeof s);
    return s;
}
}  // namespace

TEST(v11_abi_version) {
    MiyuraRigVersionInfo v{};
    v.struct_size = sizeof v;
    CHECK(miyura_rig_query_version(&v) == MIYURA_RIG_OK);
    CHECK_EQ(v.abi_major, 1u);
    CHECK(v.abi_minor >= 1u);
}

TEST(v11_policy4_validation_and_default) {
    MiyuraRigSessionConfig d{};
    d.struct_size = sizeof d;
    CHECK(miyura_rig_session_config_default(&d) == MIYURA_RIG_OK);
    CHECK_EQ(d.time_policy, static_cast<uint32_t>(MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP));
    CHECK_EQ(d.flags, 0u);

    Rig g;
    // 合法 / 非法参数：策略 4 与策略 2 得到相同结果
    struct Case {
        float fixed, var;
        uint32_t sub;
    } cases[] = {{1.0f, 0.0f, 4u}, {0.0f, 0.0f, 4u}, {1.0f, 0.5f, 4u}, {1.0f, 0.0f, 0u}, {1.0f, 0.0f, 65u}};
    for (const Case& cs : cases) {
        MiyuraRigStatus st[2];
        uint32_t code[2];
        const uint32_t pol[2] = {MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP,
                                 MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP_CONST_DELAY};
        for (int k = 0; k < 2; ++k) {
            MiyuraRigSessionConfig c = cfg_of(pol[k]);
            c.fixed_step_ref_frames = cs.fixed;
            c.max_variable_step_ref_frames = cs.var;
            c.max_substeps = cs.sub;
            MiyuraRigSession* s = nullptr;
            MiyuraRigError e = new_err();
            st[k] = miyura_rig_session_create(g.ctx.c, &c, &s, &e);
            code[k] = e.code;
            miyura_rig_session_destroy(s);
        }
        CHECK_EQ(st[0], st[1]);
        CHECK_EQ(code[0], code[1]);
    }
    // 未知策略值仍拒收
    for (uint32_t bad : {0u, 5u}) {
        MiyuraRigSessionConfig c = cfg_of(MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP);
        c.time_policy = bad;
        MiyuraRigSession* s = nullptr;
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_session_create(g.ctx.c, &c, &s, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
        CHECK_EQ(e.code, static_cast<uint32_t>(miyura_rig::CODE_BAD_SESSION_CONFIG));
        CHECK(s == nullptr);
    }
}

TEST(v11_policy4_output_is_policy2_delayed_one_substep) {
    Rig g;
    Online p2, p4;
    run_online(g, cfg_of(MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP), 12, p2);
    run_online(g, cfg_of(MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP_CONST_DELAY), 12, p4, &g, 6);
    CHECK_EQ(p2.nout, p4.nout);
    // 第 0 帧两者都在重置姿态；其后策略 4 第 k 帧 == 策略 2 第 k-1 帧（逐位）
    bool all_same = true, differs_from_p2 = false;
    for (size_t k = 2; k < p2.q.size(); ++k) {
        all_same = all_same && std::memcmp(p4.q[k].data(), p2.q[k - 1].data(), p2.q[k].size() * 4) == 0;
        differs_from_p2 = differs_from_p2 || std::memcmp(p4.q[k].data(), p2.q[k].data(), p2.q[k].size() * 4) != 0;
    }
    CHECK(all_same);
    CHECK(differs_from_p2);
    // update_params 之后策略不丢
    MiyuraRigSessionInfo si{};
    si.struct_size = sizeof si;
    CHECK(miyura_rig_session_query_info(p4.s, &si) == MIYURA_RIG_OK);
    CHECK_EQ(si.time_policy, static_cast<uint32_t>(MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP_CONST_DELAY));
}

TEST(v11_policy4_bake_offline_rejected) {
    Rig g;
    MiyuraRigSessionConfig c = cfg_of(MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP_CONST_DELAY);
    MiyuraRigSession* s = nullptr;
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_session_create(g.ctx.c, &c, &s, &e) == MIYURA_RIG_OK);
    MiyuraRigSessionInfo si{};
    si.struct_size = sizeof si;
    CHECK(miyura_rig_session_query_info(s, &si) == MIYURA_RIG_OK);
    const uint32_t n = 3;
    std::vector<double> m(size_t(n) * g.nb() * 16);
    std::vector<MiyuraRigFrameInfo> fi(n);
    for (uint32_t i = 0; i < n; ++i) {
        auto mm = g.mats_at(0.0);
        std::memcpy(&m[size_t(i) * g.nb() * 16], mm.data(), g.nb() * 16 * sizeof(double));
        fi[i] = fi_of(i);
    }
    std::vector<float> q(size_t(n) * si.output_bone_count * 4, -7.0f);
    MiyuraRigFrameStats fs{};
    fs.struct_size = sizeof fs;
    CHECK(miyura_rig_session_bake_offline(s, m.data(), nullptr, fi.data(), n, q.data(), nullptr, &fs, &e) ==
          MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK_EQ(e.code, static_cast<uint32_t>(miyura_rig::CODE_BAD_SESSION_CONFIG));
    CHECK(q[0] == -7.0f);  // 不写输出
    // 同一会话的在线步进照常可用
    std::vector<float> q1(size_t(si.output_bone_count) * 4);
    CHECK(miyura_rig_session_step_online(s, m.data(), nullptr, &fi[0], q1.data(), nullptr, nullptr, &e) == MIYURA_RIG_OK);
    miyura_rig_session_destroy(s);
}

TEST(v11_diag_flag) {
    Rig g;
    {
        MiyuraRigSessionConfig c = cfg_of(MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP, 2u);
        MiyuraRigSession* s = nullptr;
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_session_create(g.ctx.c, &c, &s, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
        CHECK_EQ(e.code, static_cast<uint32_t>(miyura_rig::CODE_BAD_FLAGS));
    }
    Online off, on;
    run_online(g, cfg_of(MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP, 0u), 10, off);
    run_online(g, cfg_of(MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP, MIYURA_RIG_SESSION_FLAG_DIAG_RESIDUALS), 10, on,
               &g, 5);
    for (size_t k = 0; k < off.q.size(); ++k) {
        CHECK(std::memcmp(off.q[k].data(), on.q[k].data(), off.q[k].size() * 4) == 0);  // 诊断只读，不改输出
        const MiyuraFrameStats a = as_stats(off.core_sum[k]), b = as_stats(on.core_sum[k]);
        CHECK_EQ(a.residual_mask, 0u);
        const uint8_t* ab = off.core_sum[k].data();
        bool zero = true;
        for (size_t i = 72; i < 192; ++i) zero = zero && ab[i] == 0;
        CHECK(zero);  // 关闭时残差区全 0
        if (k >= 1) CHECK(b.residual_mask != 0u);  // 开启后有适用族；第 5 帧 update_params 之后照常
    }
    // 状态块（含快照字节）逐位相同：诊断位不入摘要 / 快照
    MiyuraInstanceLayout la{}, lb{};
    la.struct_size = lb.struct_size = sizeof la;
    CHECK(miyura_query_instance_layout(off.s->inst, &la) == MIYURA_OK);
    CHECK(miyura_query_instance_layout(on.s->inst, &lb) == MIYURA_OK);
    CHECK_EQ(la.state_bytes, lb.state_bytes);
    std::vector<uint8_t> sa(la.state_bytes), sb(lb.state_bytes);
    CHECK(miyura_save_state(off.s->inst, sa.data(), static_cast<uint32_t>(sa.size())) == MIYURA_OK);
    CHECK(miyura_save_state(on.s->inst, sb.data(), static_cast<uint32_t>(sb.size())) == MIYURA_OK);
    CHECK(sa == sb);
}

TEST(v11_read_core_frame_stats_passthrough) {
    Rig g;
    Online o;
    run_online(g, cfg_of(MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP, MIYURA_RIG_SESSION_FLAG_DIAG_RESIDUALS), 4, o);
    MiyuraRigError e = new_err();
    std::vector<uint8_t> buf(sizeof(MiyuraFrameStats) + 8, 0xCD);
    CHECK(miyura_rig_session_read_core_frame_stats(nullptr, -1, buf.data(), 208u, &e) == MIYURA_RIG_ERR_NULL_POINTER);
    CHECK(miyura_rig_session_read_core_frame_stats(o.s, -1, nullptr, 208u, &e) == MIYURA_RIG_ERR_NULL_POINTER);
    CHECK(miyura_rig_session_read_core_frame_stats(o.s, -1, buf.data(), 207u, &e) == MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);
    CHECK(miyura_rig_session_read_core_frame_stats(o.s, -1, buf.data(), 209u, &e) == MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);
    CHECK(buf[0] == 0xCD);  // 失败不写
    const int32_t nchain = static_cast<int32_t>(o.s->chain_count);
    CHECK(nchain > 0);
    for (int32_t bad : {-2, nchain}) {
        CHECK(miyura_rig_session_read_core_frame_stats(o.s, bad, buf.data(), 208u, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
        CHECK_EQ(e.code, static_cast<uint32_t>(miyura_rig::CODE_BAD_INDEX));
    }
    CHECK(buf[0] == 0xCD);
    for (int32_t c = -1; c < nchain; ++c) {
        MiyuraFrameStats direct{};
        direct.struct_size = sizeof direct;
        CHECK(miyura_read_frame_stats(o.s->inst, c, &direct) == MIYURA_OK);
        CHECK(miyura_rig_session_read_core_frame_stats(o.s, c, buf.data(), 208u, &e) == MIYURA_RIG_OK);
        CHECK(std::memcmp(buf.data(), &direct, sizeof direct) == 0);
        CHECK(buf[208] == 0xCD);  // 不越界写
    }
    // 旧的 32 字节 rig 帧统计照常可用
    MiyuraRigFrameStats fs{};
    fs.struct_size = 32;
    auto m = g.mats_at(0.5);
    MiyuraRigFrameInfo fi = fi_of(4);
    std::vector<float> q(size_t(o.nout) * 4);
    CHECK(miyura_rig_session_step_online(o.s, m.data(), nullptr, &fi, q.data(), nullptr, &fs, &e) == MIYURA_RIG_OK);
    CHECK_EQ(fs.struct_size, 32u);
    CHECK_EQ(fs.executed_substeps, 1u);
}

TEST(v11_build_flags_or_into_chain_flags) {
    Rig base;
    const std::vector<uint32_t> f0 = base.chain_flags();
    CHECK(!f0.empty());
    for (uint32_t f : f0) CHECK((f & (MIYURA_CHAIN_FLAG_HINGE_YIELD | MIYURA_CHAIN_FLAG_SEG_CAPSULE_DIMLESS)) == 0u);

    const uint32_t combos[3] = {MIYURA_RIG_BUILD_HINGE_YIELD, MIYURA_RIG_BUILD_SEG_CAPSULE_DIMLESS,
                                MIYURA_RIG_BUILD_HINGE_YIELD | MIYURA_RIG_BUILD_SEG_CAPSULE_DIMLESS};
    for (uint32_t bf : combos) {
        Rig g(bf);
        const std::vector<uint32_t> f = g.chain_flags();
        CHECK_EQ(f.size(), f0.size());
        uint32_t want = 0;
        if (bf & MIYURA_RIG_BUILD_HINGE_YIELD) want |= MIYURA_CHAIN_FLAG_HINGE_YIELD;
        if (bf & MIYURA_RIG_BUILD_SEG_CAPSULE_DIMLESS) want |= MIYURA_CHAIN_FLAG_SEG_CAPSULE_DIMLESS;
        for (size_t i = 0; i < f.size(); ++i) CHECK_EQ(f[i], f0[i] | want);  // 只追加，既有位无损
        // 能建会话并步进；热更新后标志保持
        Online o;
        run_online(g, cfg_of(MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP), 4, o, &g, 2);
        CHECK(g.chain_flags() == f);
    }
    // 预留位 512 仍拒收
    Rig g;
    CHECK(g.build(512u) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
}

TFW_MAIN()
