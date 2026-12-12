// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// rig 建链时的 C3（PASSIVE_STIFF）稳定域筛查、钳位与报告。
// 公式与探针见 tests/test_c3_probe.cpp 与 rig/src/c3_screen.h：D = w-(w-1)eta，k = clamp(K_i/D)，d = ((1-r_wet)F_i+F_i)/D，B = (1-k)(1-d)；
// 判定 NEG_B：B < -0.98；HK_UPPER：h_s*k > 2(1+B)-0.02；NEAR_NEUTRAL：B > 0.98 或 0 < h_s*k < 0.02（只报告）。
#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstring>
#include <vector>

#include "r4_alloc.h"
#include "rig_ext_common.h"

using namespace miyura_rig;
using rs::new_err;

namespace {

struct PS {  // 七个标准预设共用的参数（重力 0、无风；铰链 +-1.2）
    double stiff = 0.02, air = 0.05, wet = 0.0, weight = 1.0, eta = 0.0;
    std::string weight_json;  // 非空时取代数值 weight（如曲线 {"keys":[...]}）
    std::string ext;  // 附加到每个预设的 "extensions" 对象体，空 = 不附加
};

std::string preset_json(const PS& p, const std::string& ponytail_ext_override = std::string(), const PS* pony = nullptr) {
    std::string s = "{\"schema_version\":1,\"presets\":[";
    const char* names[] = {"skirt", "long_hair", "short_hair", "ponytail", "accessory", "breast", "default"};
    for (int i = 0; i < 7; ++i) {
        const PS& q = (pony && std::string(names[i]) == "ponytail") ? *pony : p;
        if (i) s += ",";
        char b[1280];
        char wbuf[64];
        std::snprintf(wbuf, sizeof wbuf, "%.9g", q.weight);
        const std::string wj = q.weight_json.empty() ? std::string(wbuf) : q.weight_json;
        std::snprintf(b, sizeof b,
                      "{\"name\":\"%s\",\"chain\":{\"gravity\":0,\"stiffness\":%.9g,\"air_resistance\":%.9g,\"wetness\":%.9g,"
                      "\"wind_coeff\":0.5,\"chain_friction\":0.5,\"move_cancel\":0,\"collision_mode\":%d},"
                      "\"nodes\":{\"collision_radius\":0.02,\"weight\":%s,\"inertia_cancel\":%.9g,\"hinge_min\":[-1.2,-1.2],"
                      "\"hinge_max\":[1.2,1.2],\"directional_force_mag\":0,\"directional_force_scale\":1}",
                      names[i], q.stiff, q.air, q.wet, i == 0 ? 1 : 0, wj.c_str(), q.eta);
        s += b;
        const std::string& e = (pony && std::string(names[i]) == "ponytail" && !ponytail_ext_override.empty()) ? ponytail_ext_override : q.ext;
        if (!e.empty()) s += ",\"extensions\":" + e;
        s += "}";
    }
    return s + "]}";
}

struct Exp {
    double D, k, d, B, hk, lim;
    uint32_t flags;
};
// 独立的 double 推导；F = clamp((1-r_air)*sd)、K = stiff*sk
Exp expect(double stiff, double air, double wet, double w, double eta, double h, double sd = 1.0, double sk = 1.0) {
    Exp e{};
    const double F = std::min(1.0, std::max(0.0, (1.0 - air) * sd));
    e.D = w - (w - 1.0) * eta;
    e.k = std::min(1.0, std::max(0.0, stiff * sk / e.D));
    e.d = ((1.0 - wet) * F + F) / e.D;
    e.B = (1.0 - e.k) * (1.0 - e.d);
    e.hk = h * e.k;
    e.lim = 2.0 * (1.0 + e.B) - 0.02;
    e.flags = 0;
    if (e.B < -0.98) e.flags |= MIYURA_RIG_C3_NEG_B;
    if (e.hk > e.lim) e.flags |= MIYURA_RIG_C3_HK_UPPER;
    if (e.B > 0.98 || (e.hk > 0 && e.hk < 0.02)) e.flags |= MIYURA_RIG_C3_NEAR_NEUTRAL;
    return e;
}

// 钳位目标余量 0.20（c3_screen.cpp 的 kClampMargin）：B >= -(1-0.2)，h*k <= 2(1+B) - 0.2；独立 double 复核
bool meets_clamp_target(double B, double k, double h) { return B >= -0.80 - 1e-6 && h * k <= 2.0 * (1.0 + B) - 0.20 + 1e-6; }

MiyuraRigStatus build_with(rx::Scene& sc, uint32_t flags, float h, uint32_t struct_size = sizeof(MiyuraRigBuildOptions)) {
    MiyuraRigBuildOptions bo{};
    bo.struct_size = struct_size;
    bo.flags = flags;
    bo.c3_screen_h = h;
    MiyuraRigError e = new_err();
    return miyura_rig_build_model(sc.ctx.c, &bo, &e);
}

std::vector<MiyuraRigC3ScreenEntry> get_c3_ctx(MiyuraRigContext* c) {
    size_t need = 0;
    const MiyuraRigStatus qs = miyura_rig_get_c3_screen(c, nullptr, 0, &need);
    CHECK(qs == MIYURA_RIG_OK || qs == MIYURA_RIG_ERR_BUFFER_TOO_SMALL);
    std::vector<MiyuraRigC3ScreenEntry> v(need);
    if (need) CHECK(miyura_rig_get_c3_screen(c, v.data(), v.size(), &need) == MIYURA_RIG_OK);
    return v;
}

std::vector<MiyuraRigC3ScreenEntry> get_c3(const rx::Scene& sc) { return get_c3_ctx(sc.ctx.c); }

uint32_t nonroot_total(const rx::Scene& sc) {
    uint32_t t = 0;
    for (const auto& ly : sc.model().layout) t += ly.node_count - 1;
    return t;
}

MiyuraRigModelCounts counts(const rx::Scene& sc) {
    MiyuraRigModelCounts mc{};
    mc.struct_size = sizeof mc;
    CHECK(miyura_rig_query_model_counts(sc.ctx.c, &mc) == MIYURA_RIG_OK);
    return mc;
}

// 静止根的核心驱动：首帧按静止姿态表重置（可对每个节点加切向扰动），之后固定父变换、零风、无地面
struct StaticRun {
    MiyuraInstance* inst = nullptr;
    rx::CoreDriver d;
    float jolt = 0.0f;  // 第 3 步起把外部父变换沿 +X 平移 jolt（激励 k = 0 的节点）
    StaticRun(const BuiltModel& bm, const Skeleton& sk, float perturb, float vel = 0.0f) : inst(make(bm)), d(inst, bm, sk) {
        if (perturb != 0.0f || vel != 0.0f)
            for (uint32_t c = 0; c < d.chains; ++c) {
                const uint32_t f0 = d.layout[c].first_rest_pose, n = d.layout[c].node_count - 1;
                const MiyuraVec3 a = d.rest[f0 + n - 1].local_position;
                const float al = std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z);
                // 与链轴垂直的方向：轴 x (0,0,1) 或 (1,0,0)
                MiyuraVec3 t = std::fabs(a.z) < 0.9f * al ? MiyuraVec3{a.y, -a.x, 0.0f} : MiyuraVec3{0.0f, a.z, -a.y};
                const float tl = std::sqrt(t.x * t.x + t.y * t.y + t.z * t.z);
                for (uint32_t i = 0; i < n; ++i) {
                    d.rest[f0 + i].local_position.x += perturb * t.x / tl;
                    d.rest[f0 + i].local_position.y += perturb * t.y / tl;
                    d.rest[f0 + i].local_position.z += perturb * t.z / tl;
                    d.rest[f0 + i].local_velocity = {vel * t.x / tl, vel * t.y / tl, vel * t.z / tl};
                }
            }
    }
    ~StaticRun() { miyura_destroy(inst); }
    static MiyuraInstance* make(const BuiltModel& bm) {
        MiyuraTimeAdapterConfig ta{};
        ta.struct_size = sizeof ta;
        ta.policy = MIYURA_TIME_POLICY_MANUAL_ONLY;
        MiyuraInstanceConfig cfg;
        fill_core_config(bm, MIYURA_RUN_MODE_REFERENCE, ta, cfg);
        MiyuraInstance* i = nullptr;
        CHECK(miyura_create(&cfg, &i) == MIYURA_OK && i);
        return i;
    }
    MiyuraStatus step(const BuiltModel& bm, const Skeleton& sk) {
        for (uint32_t k = 0; k < d.ext_n; ++k) {
            const int32_t b = d.ext_bones[k];
            static const float ident[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
            std::memcpy(d.ext[k].m, b >= 0 ? sk.bones[static_cast<size_t>(b)].rest : ident, 64);
        }
        if (d.steps >= 3)
            for (uint32_t k = 0; k < d.ext_n; ++k) d.ext[k].m[3] += jolt;
        for (uint32_t j = 0; j < d.coll_n; ++j) {
            d.cb[j].bone_id = j;
            std::memcpy(d.cb[j].transform.m, sk.bones[d.coll_bones[j]].rest, 64);
        }
        for (uint32_t c = 0; c < d.chains; ++c) {
            if (d.steps == 0) {
                d.ctl[c].reset_mode = MIYURA_RESET_POSE_LIST;
                d.ctl[c].reset_pose_count = d.layout[c].node_count - 1;
                d.ctl[c].reset_poses = &d.rest[d.layout[c].first_rest_pose];
            } else {
                d.ctl[c].reset_mode = 0;
                d.ctl[c].reset_pose_count = 0;
                d.ctl[c].reset_poses = nullptr;
            }
        }
        (void)bm;
        MiyuraFrameInput in{};
        in.struct_size = sizeof in;
        in.frame_index = d.steps + 1;
        in.dt = d.steps == 0 ? 0.0f : 1.0f;
        in.external_parent_count = d.ext_n;
        in.chain_count = d.chains;
        in.collision_bone_count = d.coll_n;
        in.external_parent_transforms = d.ext_n ? d.ext.data() : nullptr;
        in.chains = d.ctl.data();
        in.collision_bones = d.coll_n ? d.cb.data() : nullptr;
        MiyuraFrameOutput out{};
        out.struct_size = sizeof out;
        out.node_capacity = d.nodes;
        out.terminal_capacity = d.terms;
        out.node_positions = d.pos.data();
        out.node_matrices_unscaled = d.mu.data();
        out.node_matrices_scaled = d.ms.data();
        out.terminal_matrices_unscaled = d.terms ? d.tu.data() : nullptr;
        out.terminal_matrices_scaled = d.terms ? d.ts.data() : nullptr;
        const MiyuraStatus st = miyura_step(inst, &in, &out);
        if (st == MIYURA_OK) ++d.steps;
        return st;
    }
};

struct DynResult {
    double end_v_500 = 0, dev_max_500 = 0;  // steps > 500 时第 500 步处的快照
    double dev0 = 0, dev_first100 = 0, dev_last100 = 0, dev_max = 0, end_v = 0;  // 米；end_v：末步最大节点位移 * 60（m/s，60 Hz 参考帧）
};

// 与未扰动静止位置比较的最大偏移；static_ref 取 1 步后的未扰动位置
DynResult run_dynamics(const BuiltModel& bm, const Skeleton& sk, int steps, float perturb, float jolt = 0.0f) {
    StaticRun ref(bm, sk, 0.0f);
    for (int k = 0; k < 2; ++k) CHECK(ref.step(bm, sk) == MIYURA_OK);
    const std::vector<MiyuraVec3> rest_pos = ref.d.pos;
    StaticRun run(bm, sk, perturb);
    run.jolt = jolt;
    DynResult r;
    std::vector<MiyuraVec3> prev;
    for (int k = 0; k <= steps; ++k) {
        CHECK(run.step(bm, sk) == MIYURA_OK);
        double dev = 0;
        for (size_t i = 0; i < rest_pos.size(); ++i) {
            const double dx = run.d.pos[i].x - rest_pos[i].x, dy = run.d.pos[i].y - rest_pos[i].y,
                         dz = run.d.pos[i].z - rest_pos[i].z;
            dev = std::max(dev, std::sqrt(dx * dx + dy * dy + dz * dz));
        }
        if (k == 1) r.dev0 = dev;
        if (k >= 1 && k <= 100) r.dev_first100 = std::max(r.dev_first100, dev);
        if (k > steps - 100) r.dev_last100 = std::max(r.dev_last100, dev);
        r.dev_max = std::max(r.dev_max, dev);
        if (k == 500 && steps > 500) {
            r.dev_max_500 = r.dev_max;
            double mv = 0;
            for (size_t i = 0; i < rest_pos.size(); ++i) {
                const double dx = run.d.pos[i].x - prev[i].x, dy = run.d.pos[i].y - prev[i].y, dz = run.d.pos[i].z - prev[i].z;
                mv = std::max(mv, std::sqrt(dx * dx + dy * dy + dz * dz));
            }
            r.end_v_500 = mv * 60.0;
        }
        if (k == steps) {
            double mv = 0;
            for (size_t i = 0; i < rest_pos.size(); ++i) {
                const double dx = run.d.pos[i].x - prev[i].x, dy = run.d.pos[i].y - prev[i].y, dz = run.d.pos[i].z - prev[i].z;
                mv = std::max(mv, std::sqrt(dx * dx + dy * dy + dz * dz));
            }
            r.end_v = mv * 60.0;
        }
        prev = run.d.pos;
    }
    return r;
}

}  // namespace

// ------------------------------------------------------------------ 门禁 1：Sol 反例
TEST(c3_screen_sol_counterexample_report_clamp_and_dynamics) {
    PS sol;
    sol.stiff = 0.20;
    sol.air = 0.30;
    sol.weight = 0.49;
    const std::string js = preset_json(sol);
    // (a) REPORT_ONLY：全部节点 NEG_B，报告值与独立推导一致，不改任何模型
    rx::Scene sc(js, /*colliders=*/false);
    CHECK(build_with(sc, MIYURA_RIG_BUILD_C3_REPORT_ONLY, 1.0f) == MIYURA_RIG_OK);
    MiyuraRigModelCounts mc = counts(sc);
    const std::vector<MiyuraRigC3ScreenEntry> rep = get_c3(sc);
    CHECK(!rep.empty() && rep.size() == mc.c3_screened_node_count);
    CHECK(mc.c3_clamped_node_count == 0u && mc.c3_skipped_node_count == 0u && mc.c3_near_neutral_count == 0u);
    CHECK(sc.model().ext_blocks.empty());  // 只报告：不启用 X1
    const Exp ex = expect(0.20, 0.30, 0.0, 0.49, 0.0, 1.0);
    for (const auto& e : rep) {
        CHECK((e.flags & MIYURA_RIG_C3_NEG_B) != 0 && (e.flags & MIYURA_RIG_C3_CLAMPED) == 0);
        CHECK(std::fabs(e.k - ex.k) < 2e-6 && std::fabs(e.d - ex.d) < 2e-5 && std::fabs(e.B - ex.B) < 2e-5);
        CHECK(std::fabs(e.B - (-1.0991)) < 1e-3);
        CHECK(e.k_after == e.k && e.B_after == e.B && e.scale_k == 1.0f && e.scale_d == 1.0f);
        CHECK(e.margin_b < 0.0f && e.margin_hk < 0.0f && e.h_screen == 1.0f);
    }
    const DynResult bad = run_dynamics(sc.model(), sc.skel(), 500, 1e-3f);
    std::printf("  REPORT_ONLY: dev0=%.3g m  max=%.3g m  last100=%.3g m  end_v=%.3g m/s\n", bad.dev0, bad.dev_max, bad.dev_last100, bad.end_v);
    CHECK(bad.dev_max > 100.0 * bad.dev0);  // 增长（复现不稳定）
    CHECK(bad.dev_last100 > 20.0 * bad.dev0);

    // (b) 默认（钳位）：所有命中节点被钳位，钳位后满足判据，X1 被启用
    CHECK(build_with(sc, 0u, 1.0f) == MIYURA_RIG_OK);
    mc = counts(sc);
    const std::vector<MiyuraRigC3ScreenEntry> fix = get_c3(sc);
    CHECK(fix.size() == rep.size() && mc.c3_clamped_node_count == rep.size());
    CHECK(sc.model().ext_blocks.size() == 1 && sc.model().ext_blocks[0].id == 1u);
    for (size_t i = 0; i < fix.size(); ++i) {
        const auto& e = fix[i];
        CHECK((e.flags & MIYURA_RIG_C3_CLAMPED) != 0 && (e.flags & MIYURA_RIG_C3_NEG_B) != 0);
        CHECK(e.k == rep[i].k && e.B == rep[i].B);  // 钳位前值与 REPORT_ONLY 一致
        CHECK(e.margin_b_after >= 0.0f && e.margin_hk_after >= 0.0f);
        CHECK(e.scale_d < 1.0f && e.scale_d >= 0.0f);
        // 独立 double 复核钳位后的稳定域条件
        const Exp a = expect(0.20, 0.30, 0.0, 0.49, 0.0, 1.0, e.scale_d, e.scale_k);
        CHECK(a.B >= -0.98 - 1e-6 && a.hk <= a.lim + 1e-6);
        CHECK(meets_clamp_target(a.B, a.k, 1.0));  // 钳位目标余量 0.20
        CHECK(e.margin_b_after >= 0.18f - 1e-5f && e.margin_hk_after >= 0.18f - 1e-5f);  // 条目余量按判定余量 0.02 计，故 >= 0.20 - 0.02
    }
    const DynResult good = run_dynamics(sc.model(), sc.skel(), 500, 1e-3f);
    std::printf("  clamped    : dev0=%.3g m  first100=%.3g m  last100=%.3g m  end_v=%.3g m/s (%.3g m/ref-frame)\n", good.dev0,
                good.dev_first100, good.dev_last100, good.end_v, good.end_v / 60.0);
    // 多段链（本场景的链含 4 / 5 个节点）：钳位目标余量 0.20 下 500 步衰减到 end_v < 1e-4 m/s，且远小于不钳位时的幅度
    CHECK(good.dev_last100 < good.dev_first100);
    CHECK(good.dev_max < 0.5 * bad.dev_max);
    CHECK(good.end_v < 1e-4);
}


// 单链场景：ref / hips / spine / head 加 nb 根 ponytail 骨（链节点数 = nb + 1），无碰撞体
struct Pony {
    rs::Ctx ctx;
    rs::Synth syn;
    explicit Pony(const std::string& presets_json, int nb) {
        ctx.conv_identity();
        ctx.load_rules_file();
        ctx.load_presets(presets_json);
        const int ref = syn.add("ref", -1, 0, 0, 0, 1, 0, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int hips = syn.add("hips", ref, 0, 1, 0, 0, 1.1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int spine = syn.add("spine", hips, 0, 1.1, 0, 0, 1.4, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int head = syn.add("head", spine, 0, 1.4, 0, 0, 1.65, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const double dn[3] = {0, -1, 0};
        double h[3] = {0.15, 1.55, 0};
        int p = head;
        for (int k = 0; k < nb; ++k) {
            const std::string nm = "ponytail_" + std::to_string(k + 1);
            p = syn.add_dir(nm.c_str(), p, h, dn, 0.1);
            h[1] -= 0.1;
        }
        ctx.skeleton(syn);
        MiyuraRigError xe = new_err();
        const float zero = 0.0f;
        CHECK(miyura_rig_set_extension_param(ctx.c, 9, "repulsion_stiffness", 19, &zero, 1, &xe) == MIYURA_RIG_OK);
        ctx.accept_suggestions();
        ctx.discover_group();
        build(0u, 1.0f);
    }
    MiyuraRigStatus build(uint32_t flags, float h) {
        MiyuraRigBuildOptions bo{};
        bo.struct_size = sizeof bo;
        bo.flags = flags | MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST;
        bo.c3_screen_h = h;
        MiyuraRigError e = new_err();
        return miyura_rig_build_model(ctx.c, &bo, &e);
    }
    const BuiltModel& model() const { return *ctx.c->model.built; }
    const Skeleton& skel() const { return ctx.c->model.skel; }
};

TEST(c3_screen_dynamics_by_chain_length) {
    PS sol;
    sol.stiff = 0.20;
    sol.air = 0.30;
    sol.weight = 0.49;
    for (int nb : {1, 2, 3, 4}) {
        Pony pn(preset_json(sol), nb);
        CHECK(pn.build(MIYURA_RIG_BUILD_C3_REPORT_ONLY, 1.0f) == MIYURA_RIG_OK);
        const DynResult bad = run_dynamics(pn.model(), pn.skel(), 500, 1e-3f);
        CHECK(pn.build(0u, 1.0f) == MIYURA_RIG_OK);
        const DynResult good = run_dynamics(pn.model(), pn.skel(), 500, 1e-3f);
        // 单段与 3 到 5 节点链：500 步 end_v < 1e-4 m/s，且不再增长（钳位目标余量 0.20）
        CHECK(good.end_v < 1e-4);
        CHECK(good.dev_last100 < good.dev_first100 || good.dev_last100 < 1e-9);
        CHECK(good.dev_max < 0.5 * bad.dev_max);
        if (nb == 1) CHECK(good.dev_max <= 1.02e-3 && bad.dev_max > 50e-3);
        std::printf("  nodes=%d  report_only: max=%.3g m last100=%.3g m end_v=%.3g m/s | clamped: max=%.3g m first100=%.3g last100=%.3g end_v=%.3g m/s\n",
                    nb + 1, bad.dev_max, bad.dev_last100, bad.end_v, good.dev_max, good.dev_first100, good.dev_last100, good.end_v);
    }
}

// ------------------------------------------------------------------ 门禁 2：边界两侧、h_s 变化、旧 struct_size
TEST(c3_screen_boundary_sides_and_screen_h) {
    struct Case {
        double stiff, air, wet, w, eta;
    };
    // 每组所有节点同参；两侧各 3 组（NEG_B / HK_UPPER 两种越界），均离边界 > 0.01
    const Case sets[] = {
        // |B| / 振荡放大侧：越界（B ≈ -1.06、-1.10、-1.17，同时 hk 越界）与稳定侧（B ≈ -0.64 以内）
        {.20, .30, 0, .51, 0}, {.20, .30, 0, .49, 0}, {.20, .30, 0, .45, 0},
        {.20, .30, 0, 1.0, 0}, {.20, .30, 0, .90, 0}, {.20, .30, 0, .80, 0},
        // 纯 NEG_B（hk 仍在上界内）：D = 1，d = 1.99，k = .004
        {.004, .005, 0, 1.0, 0},
        // h·k 上界：h_s = 1 时 k = .9 稳定；见下方 h_s 扫描
        {.90, .00, 0, 1.0, 0}, {.50, .10, 0, 1.0, 0}, {.80, .10, 0, 1.0, 0},
        // 联合 eta / r_wet
        {.30, .20, .30, .50, .50}, {.30, .20, .30, .30, .50}, {.30, .20, .30, .90, .30},
        // 近中性：B > .98（高空气阻力、低刚度）；hk < .02（极低刚度）
        {.01, .99, 0, 1.0, 0}, {.005, .50, 0, 1.0, 0},
    };
    for (const Case& cs : sets) {
        PS p;
        p.stiff = cs.stiff;
        p.air = cs.air;
        p.wet = cs.wet;
        p.weight = cs.w;
        p.eta = cs.eta;
        rx::Scene sc(preset_json(p), false);
        CHECK(build_with(sc, MIYURA_RIG_BUILD_C3_REPORT_ONLY, 1.0f) == MIYURA_RIG_OK);
        const auto v = get_c3(sc);
        const Exp ex = expect(cs.stiff, cs.air, cs.wet, cs.w, cs.eta, 1.0);
        CHECK(!v.empty());
        for (const auto& e : v) {
            CHECK((e.flags & 7u) == ex.flags);
            CHECK(std::fabs(e.B - ex.B) < 2e-5 && std::fabs(e.k - ex.k) < 2e-6 && std::fabs(e.D - ex.D) < 2e-6);
            // h = 2 的并行判定
            const Exp e2 = expect(cs.stiff, cs.air, cs.wet, cs.w, cs.eta, 2.0);
            CHECK((e.flags_h2 & 7u) == e2.flags);
            CHECK(std::fabs(e.margin_hk_h2 - static_cast<float>(e2.lim - e2.hk)) < 5e-5f);
        }
        std::printf("  K=%.3f ra=%.3f rw=%.2f w=%.2f eta=%.2f -> B=%.4f hk=%.4f lim=%.4f flags=%u (h2: %u)\n", cs.stiff, cs.air,
                    cs.wet, cs.w, cs.eta, ex.B, ex.hk, ex.lim, ex.flags, expect(cs.stiff, cs.air, cs.wet, cs.w, cs.eta, 2.0).flags);
    }
    // 两种越界都有样本：确认集合里确有“仅 NEG_B”与“仅 HK_UPPER”
    {
        const Exp pure_neg = expect(.004, .005, 0, 1.0, 0, 1.0);
        CHECK((pure_neg.flags & 3u) == MIYURA_RIG_C3_NEG_B);
        const Exp hk_only = expect(.5, .1, 0, 1.0, 0, 2.5);
        CHECK(hk_only.flags == MIYURA_RIG_C3_HK_UPPER);
    }
    // h_s 扫描：k = .9、B = -.1，hk 上界 1.78：h_s = .5 / 1 稳定，2 越界；k = .015 的近中性随 h_s 变化
    {
        PS p;
        p.stiff = 0.9;
        p.air = 0.0;
        rx::Scene sc(preset_json(p), false);
        const float hs[] = {0.5f, 1.0f, 2.0f};
        const uint32_t want[] = {0u, 0u, MIYURA_RIG_C3_HK_UPPER};
        for (int i = 0; i < 3; ++i) {
            CHECK(build_with(sc, MIYURA_RIG_BUILD_C3_REPORT_ONLY, hs[i]) == MIYURA_RIG_OK);
            const auto v = get_c3(sc);
            for (const auto& e : v) {
                CHECK((e.flags & 7u) == want[i] && e.h_screen == hs[i]);
                CHECK((e.flags_h2 & 7u) == MIYURA_RIG_C3_HK_UPPER);  // h = 2 并行判定与 h_s 无关
            }
        }
        // 钳位模式：h_s = 2 时钳位，h_s = 1 时不动
        CHECK(build_with(sc, 0u, 1.0f) == MIYURA_RIG_OK);
        CHECK(counts(sc).c3_clamped_node_count == 0u && sc.model().ext_blocks.empty());
        CHECK(build_with(sc, 0u, 2.0f) == MIYURA_RIG_OK);
        CHECK(counts(sc).c3_clamped_node_count == counts(sc).c3_screened_node_count && counts(sc).c3_clamped_node_count > 0u);
        for (const auto& e : get_c3(sc)) {
            CHECK(e.margin_hk_after >= 0.0f && e.margin_b_after >= 0.0f && (e.scale_k < 1.0f || e.scale_d < 1.0f));
            CHECK(meets_clamp_target(e.B_after, e.k_after, 2.0));
        }
    }
    {
        PS p;
        p.stiff = 0.015;
        p.air = 0.5;
        rx::Scene sc(preset_json(p), false);
        const float hs[] = {0.5f, 1.0f, 2.0f};
        const uint32_t want[] = {MIYURA_RIG_C3_NEAR_NEUTRAL, MIYURA_RIG_C3_NEAR_NEUTRAL, 0u};
        for (int i = 0; i < 3; ++i) {
            CHECK(build_with(sc, 0u, hs[i]) == MIYURA_RIG_OK);
            for (const auto& e : get_c3(sc)) CHECK((e.flags & 7u) == want[i]);
            CHECK(counts(sc).c3_clamped_node_count == 0u && sc.model().ext_blocks.empty());  // 近中性只报告，不钳位
            CHECK((counts(sc).c3_near_neutral_count != 0u) == (want[i] != 0u));
        }
    }
    // 旧 struct_size（8，无 c3_screen_h）与 h_s = 0 / 负 / NaN：按 h_s = 1 处理，条目逐字节相同
    {
        PS p;
        p.stiff = 0.9;
        p.air = 0.0;
        rx::Scene sc(preset_json(p), false);
        CHECK(build_with(sc, MIYURA_RIG_BUILD_C3_REPORT_ONLY, 1.0f) == MIYURA_RIG_OK);
        const auto ref = get_c3(sc);
        CHECK(!ref.empty());
        const float junk = 2.0f;  // 旧调用方的缓冲：字段不存在，不得被读取
        (void)junk;
        MiyuraRigBuildOptions bo{};
        bo.struct_size = 8;
        bo.flags = MIYURA_RIG_BUILD_C3_REPORT_ONLY;
        bo.c3_screen_h = 2.0f;  // 旧布局下不属于调用方的数据
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_build_model(sc.ctx.c, &bo, &e) == MIYURA_RIG_OK);
        const auto old = get_c3(sc);
        CHECK(old.size() == ref.size() && std::memcmp(old.data(), ref.data(), ref.size() * sizeof ref[0]) == 0);
        for (float bad : {0.0f, -1.0f, std::nanf(""), INFINITY}) {
            CHECK(build_with(sc, MIYURA_RIG_BUILD_C3_REPORT_ONLY, bad) == MIYURA_RIG_OK);
            const auto v = get_c3(sc);
            CHECK(v.size() == ref.size() && std::memcmp(v.data(), ref.data(), ref.size() * sizeof ref[0]) == 0);
        }
        bo.struct_size = 4;  // 过小
        CHECK(miyura_rig_build_model(sc.ctx.c, &bo, &e) == MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);
        bo.struct_size = sizeof bo;
        bo.flags = 512u;  // 512 预留给，本任务不放行
        CHECK(miyura_rig_build_model(sc.ctx.c, &bo, &e) != MIYURA_RIG_OK);
    }
}

// ------------------------------------------------------------------ ModelCounts 旧 / 新布局
TEST(c3_screen_model_counts_struct_size_compat) {
    PS p;
    p.stiff = 0.20;
    p.air = 0.30;
    p.weight = 0.49;
    rx::Scene sc(preset_json(p), false);
    alignas(8) unsigned char buf[96];
    std::memset(buf, 0xCD, sizeof buf);
    MiyuraRigModelCounts* old = reinterpret_cast<MiyuraRigModelCounts*>(buf);
    old->struct_size = 64;  // 旧布局（Blender bridge.py 的 ModelCounts）
    CHECK(miyura_rig_query_model_counts(sc.ctx.c, old) == MIYURA_RIG_OK);
    CHECK(old->struct_size == 64u && old->chain_count == counts(sc).chain_count && (old->stage_flags & 256u) != 0);
    for (size_t i = 64; i < sizeof buf; ++i) CHECK(buf[i] == 0xCD);  // 不越界写
    const MiyuraRigModelCounts nw = counts(sc);
    CHECK(nw.c3_clamped_node_count == nw.c3_screened_node_count && nw.c3_clamped_node_count > 0u);
    CHECK(nw.c3_skipped_node_count == nonroot_total(sc) - nw.c3_screened_node_count);
    MiyuraRigModelCounts small{};
    small.struct_size = 60;
    CHECK(miyura_rig_query_model_counts(sc.ctx.c, &small) == MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);
}

// ------------------------------------------------------------------ 未命中节点：启用 X1 后与原路径逐位相同
TEST(c3_screen_unhit_nodes_bitwise_unchanged) {
    // (1) 全稳定模型：不启用 X1，无任何改写
    {
        PS p;
        p.stiff = 0.02;
        p.air = 0.88;
        rx::Scene sc(preset_json(p), true);
        CHECK(counts(sc).c3_clamped_node_count == 0u && sc.model().ext_blocks.empty());
    }
    // (2) 同一模型：显式启用全中性 X1 与不启用 X1，逐位相同（在 rig 层的验证）
    {
        PS p;
        p.stiff = 0.2;
        p.air = 0.88;
        rx::Scene a(preset_json(p), true), b(preset_json(p), true);
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_set_extension_enabled(b.ctx.c, 1, 1, &e) == MIYURA_RIG_OK);
        CHECK(b.build() == MIYURA_RIG_OK && b.model().ext_blocks.size() == 1 && a.model().ext_blocks.empty());
        StaticRun ra(a.model(), a.skel(), 1e-3f), rb(b.model(), b.skel(), 1e-3f);
        for (int k = 0; k < 200; ++k) {
            CHECK(ra.step(a.model(), a.skel()) == MIYURA_OK && rb.step(b.model(), b.skel()) == MIYURA_OK);
            CHECK(ra.d.pos.size() == rb.d.pos.size() &&
                  std::memcmp(ra.d.pos.data(), rb.d.pos.data(), ra.d.pos.size() * sizeof(MiyuraVec3)) == 0);
            CHECK(std::memcmp(ra.d.mu.data(), rb.d.mu.data(), ra.d.mu.size() * sizeof(MiyuraMat4x4)) == 0);
        }
    }
    // (3) 一个链组（ponytail 预设）不稳定被钳位而启用 X1，其余链组（稳定）的输出与“ponytail 也稳定、不启用 X1”的模型逐位相同
    {
        PS ok;
        ok.stiff = 0.2;
        ok.air = 0.88;
        PS bad = ok;
        bad.air = 0.30;
        bad.weight = 0.49;
        rx::Scene mixed(preset_json(ok, "", &bad), true);
        rx::Scene calm(preset_json(ok), true);
        CHECK(counts(mixed).c3_clamped_node_count > 0u && !mixed.model().ext_blocks.empty());
        CHECK(counts(calm).c3_clamped_node_count == 0u && calm.model().ext_blocks.empty());
        StaticRun rm(mixed.model(), mixed.skel(), 1e-3f), rc(calm.model(), calm.skel(), 1e-3f);
        const BuiltModel& bm = mixed.model();
        // 只有 ponytail 链（最后一条）被钳位
        const uint32_t pony = static_cast<uint32_t>(bm.layout.size()) - 1;
        for (const auto& e : get_c3(mixed))
            if ((e.flags & MIYURA_RIG_C3_CLAMPED) != 0) CHECK(e.chain == bm.layout[pony].src_chain);
        const uint32_t skirt_nodes = bm.layout[pony].first_flat_node;  // 其前面的全部是裙链
        for (int k = 0; k < 200; ++k) {
            CHECK(rm.step(bm, mixed.skel()) == MIYURA_OK && rc.step(calm.model(), calm.skel()) == MIYURA_OK);
            CHECK(std::memcmp(rm.d.pos.data(), rc.d.pos.data(), skirt_nodes * sizeof(MiyuraVec3)) == 0);
            CHECK(std::memcmp(rm.d.mu.data(), rc.d.mu.data(), skirt_nodes * sizeof(MiyuraMat4x4)) == 0);
        }
        // ponytail 本身确实不同（已钳位）
        CHECK(std::memcmp(rm.d.pos.data() + skirt_nodes, rc.d.pos.data() + skirt_nodes,
                          (rm.d.pos.size() - skirt_nodes) * sizeof(MiyuraVec3)) != 0);
        // X1 块里未命中的元素都是中性 1.0，命中的元素被改写
        const std::vector<uint8_t>& blk = bm.ext_blocks[0].bytes;
        uint32_t T = 0;
        for (const auto& ly : bm.layout) T += ly.node_count - 1;
        uint32_t j = 0, changed = 0;
        for (uint32_t mi = 0; mi < bm.layout.size(); ++mi)
            for (uint32_t i = 1; i < bm.layout[mi].node_count; ++i, ++j) {
                float sk, sd, sg;
                std::memcpy(&sk, &blk[16 + 4 * (0 * T + j)], 4);
                std::memcpy(&sd, &blk[16 + 4 * (1 * T + j)], 4);
                std::memcpy(&sg, &blk[16 + 4 * (2 * T + j)], 4);
                const bool neutral = sk == 1.0f && sd == 1.0f && sg == 1.0f;
                if (mi != pony) CHECK(neutral);
                else if (!neutral) ++changed;
                CHECK(sg == 1.0f);
            }
        CHECK(changed == counts(mixed).c3_clamped_node_count);
    }
}

// ------------------------------------------------------------------ 用户 X1 与钳位叠加
TEST(c3_screen_applies_after_user_x1_and_overwrites_only_hit_nodes) {
    PS sol;
    sol.stiff = 0.20;
    sol.air = 0.30;
    sol.weight = 0.49;
    // 用户阻尼倍乘 0.25：F = .175，d = .714，B = .169，稳定 -> 不命中、不钳位，条目反映 X1 作用之后的值
    sol.ext = "{\"x1\":" + rx::x1_obj("", "0.25", "") + "}";
    {
        rx::Scene sc(preset_json(sol), false);
        const Exp ex = expect(0.20, 0.30, 0.0, 0.49, 0.0, 1.0, 0.25, 1.0);
        const auto v = get_c3(sc);
        CHECK(!v.empty() && counts(sc).c3_clamped_node_count == 0u);
        for (const auto& e : v) {
            CHECK(e.flags == 0u && std::fabs(e.d - ex.d) < 2e-5 && std::fabs(e.B - ex.B) < 2e-5);
            CHECK(e.scale_d == 0.25f && e.scale_k == 1.0f);
        }
    }
    // 用户阻尼倍乘 3：F 上界钳到 1（0.7*3 -> 1），d = 4.08：命中并被钳位到用户值以下
    sol.ext = "{\"x1\":" + rx::x1_obj("", "3", "") + "}";
    {
        rx::Scene sc(preset_json(sol), false);
        const auto v = get_c3(sc);
        CHECK(counts(sc).c3_clamped_node_count == v.size() && !v.empty());
        for (const auto& e : v) {
            CHECK((e.flags & MIYURA_RIG_C3_NEG_B) != 0 && e.scale_d < 3.0f && e.scale_d > 0.0f);
            CHECK(e.margin_b_after >= 0.0f && e.margin_hk_after >= 0.0f);
            CHECK(meets_clamp_target(e.B_after, e.k_after, 1.0));
        }
        // 块中写入的就是条目里的最终倍乘（阻尼数组），刚度数组仍为 1
        const BuiltModel& bm = sc.model();
        const std::vector<uint8_t>& blk = bm.ext_blocks[0].bytes;
        uint32_t T = 0;
        for (const auto& ly : bm.layout) T += ly.node_count - 1;
        CHECK(v.size() == T);
        for (uint32_t j = 0; j < T; ++j) {
            float sk, sd;
            std::memcpy(&sk, &blk[16 + 4 * j], 4);
            std::memcpy(&sd, &blk[16 + 4 * (T + j)], 4);
            CHECK(sk == v[j].scale_k && sd == v[j].scale_d);
        }
    }
}

// ------------------------------------------------------------------ 链刚度为 0：走 k = 0 路径（不再跳过）；非 PASSIVE_STIFF 链才跳过
TEST(c3_screen_zero_stiffness_chain_is_screened_on_k0_path) {
    PS p;
    p.stiff = 0.0;
    p.air = 0.30;
    p.weight = 0.49;  // d = (1)(.7)/.49 = 1.43，B = -.43：稳定，不钳位
    rx::Scene sc(preset_json(p), false);
    const MiyuraRigModelCounts mc = counts(sc);
    CHECK(mc.c3_screened_node_count == nonroot_total(sc) && mc.c3_skipped_node_count == 0u && mc.c3_clamped_node_count == 0u);
    const auto v = get_c3(sc);
    CHECK(v.size() == nonroot_total(sc));
    for (const auto& e : v) CHECK((e.flags & MIYURA_RIG_C3_K0_PATH) != 0 && (e.flags & 7u) == 0u && e.k == 0.0f);
    CHECK(sc.model().ext_blocks.empty());
}

// ------------------------------------------------------------------ 确定性
TEST(c3_screen_deterministic_bytes) {
    PS sol;
    sol.stiff = 0.20;
    sol.air = 0.30;
    sol.weight = 0.49;
    PS ok;
    ok.stiff = 0.2;
    ok.air = 0.88;
    const std::string js = preset_json(ok, "", &sol);
    rx::Scene a(js, true), b(js, true);
    const auto va = get_c3(a), vb = get_c3(b);
    CHECK(!va.empty() && va.size() == vb.size() && std::memcmp(va.data(), vb.data(), va.size() * sizeof va[0]) == 0);
    CHECK(a.model().ext_blocks.size() == b.model().ext_blocks.size() && a.model().ext_blocks[0].bytes == b.model().ext_blocks[0].bytes);
    // 同一上下文重复构建
    CHECK(a.build() == MIYURA_RIG_OK);
    const auto vc = get_c3(a);
    CHECK(vc.size() == va.size() && std::memcmp(vc.data(), va.data(), va.size() * sizeof va[0]) == 0);
    CHECK(a.model().ext_blocks[0].bytes == b.model().ext_blocks[0].bytes);
}

// ------------------------------------------------------------------ 热更新路径
TEST(c3_screen_hot_update_rescreens_and_enabled_set_contract) {
    PS ok;
    ok.stiff = 0.2;
    ok.air = 0.88;
    PS sol;
    sol.stiff = 0.20;
    sol.air = 0.30;
    sol.weight = 0.49;
    rx::Scene sc(preset_json(ok), false);
    CHECK(counts(sc).c3_clamped_node_count == 0u && sc.model().ext_blocks.empty());
    MiyuraRigSessionConfig cfg = rx::make_cfg(MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    MiyuraRigSession* s = nullptr;
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_session_create(sc.ctx.c, &cfg, &s, &e) == MIYURA_RIG_OK && s);
    // 载入新预设（自动重新派生）：自动重新筛查并钳位；X1 启用集合变化 -> 与既有契约一致，update_params 报拓扑不一致，需重建会话
    sc.ctx.load_presets(preset_json(sol));
    CHECK(counts(sc).c3_clamped_node_count > 0u && counts(sc).c3_clamped_node_count == counts(sc).c3_screened_node_count);
    CHECK(miyura_rig_session_update_params(s, sc.ctx.c, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK(e.code == MIYURA_RIG_CODE_TOPOLOGY_MISMATCH);
    miyura_rig_session_destroy(s);
    // 新建会话（X1 已在）后再改成另一组仍需钳位的参数：只改 X1 热字段，update_params 成功，且重新筛查
    CHECK(miyura_rig_session_create(sc.ctx.c, &cfg, &s, &e) == MIYURA_RIG_OK && s);
    PS sol2 = sol;
    sol2.weight = 0.45;
    sc.ctx.load_presets(preset_json(sol2));
    CHECK(counts(sc).c3_clamped_node_count > 0u);
    AllocScope scope;
    CHECK(miyura_rig_session_update_params(s, sc.ctx.c, &e) == MIYURA_RIG_OK);
    CHECK(scope.count() == 0u);
    miyura_rig_session_destroy(s);
    // 自动重新派生沿用上次的 h_s 与标志：REPORT_ONLY + h_s = 2 之后换预设，仍按 h_s = 2 报告
    CHECK(build_with(sc, MIYURA_RIG_BUILD_C3_REPORT_ONLY, 2.0f) == MIYURA_RIG_OK);
    sc.ctx.load_presets(preset_json(sol));
    const auto v = get_c3(sc);
    CHECK(!v.empty() && counts(sc).c3_clamped_node_count == 0u);
    for (const auto& x : v) CHECK(x.h_screen == 2.0f);
}

// ------------------------------------------------------------------ k = 0 路径（链刚度为 0 或 K_i = 0）：J = [[1, hB], [0, B]]
TEST(c3_screen_k0_path_zero_chain_stiffness) {
    // k_stiff = 0：d 只含 (1-r_wet)F/D（无 (v_i - v_{i-1})F 项）。w = .2、r_air = 0：d = 5，B = -4（NEG_B），不判 HK_UPPER / NEAR_NEUTRAL
    PS p;
    p.stiff = 0.0;
    p.air = 0.0;
    p.weight = 0.2;
    Pony pn(preset_json(p), 1);
    CHECK(pn.build(MIYURA_RIG_BUILD_C3_REPORT_ONLY, 1.0f) == MIYURA_RIG_OK);
    const auto rep = get_c3_ctx(pn.ctx.c);
    MiyuraRigModelCounts mc{};
    mc.struct_size = sizeof mc;
    CHECK(miyura_rig_query_model_counts(pn.ctx.c, &mc) == MIYURA_RIG_OK);
    CHECK(rep.size() == 1 && mc.c3_screened_node_count == 1u && mc.c3_skipped_node_count == 0u && mc.c3_clamped_node_count == 0u);
    CHECK((rep[0].flags & MIYURA_RIG_C3_K0_PATH) != 0 && (rep[0].flags & 7u) == MIYURA_RIG_C3_NEG_B);
    CHECK(rep[0].k == 0.0f && std::fabs(rep[0].d - 5.0f) < 1e-5f && std::fabs(rep[0].B - (-4.0f)) < 1e-5f);
    CHECK(rep[0].margin_hk == FLT_MAX && rep[0].margin_hk_h2 == FLT_MAX && rep[0].margin_b < 0.0f);
    const DynResult bad = run_dynamics(pn.model(), pn.skel(), 500, 0.0f, 1e-3f);
    CHECK(pn.build(0u, 1.0f) == MIYURA_RIG_OK);
    const auto fix = get_c3_ctx(pn.ctx.c);
    mc.struct_size = sizeof mc;
    CHECK(miyura_rig_query_model_counts(pn.ctx.c, &mc) == MIYURA_RIG_OK && mc.c3_clamped_node_count == 1u);
    CHECK(fix.size() == 1 && (fix[0].flags & MIYURA_RIG_C3_CLAMPED) != 0 && fix[0].scale_k == 1.0f && fix[0].scale_d < 1.0f);
    CHECK(fix[0].margin_b_after >= 0.0f && fix[0].B_after >= -0.80f - 1e-6f);  // k0 路径同样按 0.20 钳位
    const DynResult good = run_dynamics(pn.model(), pn.skel(), 500, 0.0f, 1e-3f);
    std::printf("  k_stiff=0 chain: report_only max=%.3g m end_v=%.3g m/s | clamped max=%.3g m end_v=%.3g m/s (s_d=%.4f)\n", bad.dev_max, bad.end_v,
                good.dev_max, good.end_v, fix[0].scale_d);
    CHECK(bad.dev_max > 10e-3);
    CHECK(good.dev_max < 3e-3 && good.end_v < 1e-4);
    // 稳定的 k = 0 节点不动；B 接近 +1 也不报 NEAR_NEUTRAL
    PS q;
    q.stiff = 0.0;
    q.air = 0.995;
    Pony pq(preset_json(q), 1);
    const auto v = get_c3_ctx(pq.ctx.c);
    CHECK(v.size() == 1 && (v[0].flags & 7u) == 0u && (v[0].flags & MIYURA_RIG_C3_K0_PATH) != 0 && v[0].B > 0.98f);
    mc.struct_size = sizeof mc;
    CHECK(miyura_rig_query_model_counts(pq.ctx.c, &mc) == MIYURA_RIG_OK && mc.c3_near_neutral_count == 0u && mc.c3_clamped_node_count == 0u);
}

TEST(c3_screen_k0_path_zero_node_stiffness_via_x1) {
    // 链刚度 > 0 但 X1 刚度倍乘 = 0（K_i = 0）：d 含两项，d = 2/.2 = 10，B = -9
    PS p;
    p.stiff = 0.2;
    p.air = 0.0;
    p.weight = 0.2;
    p.ext = "{\"x1\":" + rx::x1_obj("0", "", "") + "}";
    Pony pn(preset_json(p), 1);
    CHECK(pn.build(MIYURA_RIG_BUILD_C3_REPORT_ONLY, 1.0f) == MIYURA_RIG_OK);
    const auto rep = get_c3_ctx(pn.ctx.c);
    CHECK(rep.size() == 1 && (rep[0].flags & MIYURA_RIG_C3_K0_PATH) != 0 && (rep[0].flags & 7u) == MIYURA_RIG_C3_NEG_B);
    CHECK(rep[0].k == 0.0f && std::fabs(rep[0].d - 10.0f) < 1e-4f && std::fabs(rep[0].B - (-9.0f)) < 1e-4f);
    const DynResult bad = run_dynamics(pn.model(), pn.skel(), 500, 0.0f, 1e-3f);
    CHECK(pn.build(0u, 1.0f) == MIYURA_RIG_OK);
    const auto fix = get_c3_ctx(pn.ctx.c);
    CHECK(fix.size() == 1 && (fix[0].flags & MIYURA_RIG_C3_CLAMPED) != 0 && fix[0].scale_k == 0.0f && fix[0].scale_d < 1.0f);
    CHECK(!std::signbit(fix[0].scale_k) && !std::signbit(fix[0].scale_d));
    const DynResult good = run_dynamics(pn.model(), pn.skel(), 500, 0.0f, 1e-3f);
    std::printf("  K_i=0 node: report_only max=%.3g m end_v=%.3g m/s | clamped max=%.3g m end_v=%.3g m/s (s_d=%.4f)\n", bad.dev_max, bad.end_v,
                good.dev_max, good.end_v, fix[0].scale_d);
    CHECK(bad.dev_max > 10e-3);
    CHECK(good.dev_max < 3e-3 && good.end_v < 1e-4);
}

// ------------------------------------------------------------------ 测量：钳位目标余量 x 链长 x 500 / 2000 步（判定余量恒 0.02）
namespace {
std::string curve_json(const std::vector<double>& v) {  // v[i] 对应节点 i（含根），按节点序号 i/(N-1) 取点
    std::string s = "{\"keys\":[";
    char b[64];
    for (size_t i = 0; i < v.size(); ++i) {
        std::snprintf(b, sizeof b, "%s[%.9g,%.9g]", i ? "," : "", static_cast<double>(i) / static_cast<double>(v.size() - 1), v[i]);
        s += b;
    }
    return s + "]}";
}
}  // namespace

TEST(c3_screen_clamp_margin_vs_chain_length_table) {
    const int Ns[] = {2, 3, 5, 8, 12, 16, 24, 32};
    const float margins_[] = {0.20f};  // 钳位目标余量现为生产常量 0.20
    std::printf("  %-8s %-4s %-5s | %-10s %-10s %-10s %-10s | %-8s %-8s %-8s\n", "chain", "N", "m", "endv500", "endv2000", "max500(m)", "max2000(m)",
                "mean s_d", "min s_d", "mean s_k");
    for (int randomized = 0; randomized < 2; ++randomized) {
        for (int N : Ns) {
            PS sol;
            sol.stiff = 0.20;
            sol.air = 0.30;
            sol.weight = 0.49;
            if (randomized) {  // 每节点 w、s_d、s_k 各 +-20%（固定种子的 LCG）
                uint32_t st = 12345u + static_cast<uint32_t>(N);
                auto rnd = [&]() {
                    st = st * 1664525u + 1013904223u;
                    return 1.0 + 0.2 * (2.0 * ((st >> 8) / 16777216.0) - 1.0);
                };
                std::vector<double> w(N), sd(N), sk(N);
                for (int i = 0; i < N; ++i) {
                    w[i] = 0.49 * rnd();
                    sd[i] = rnd();
                    sk[i] = rnd();
                }
                sol.weight_json = curve_json(w);
                sol.ext = "{\"x1\":" + rx::x1_obj(curve_json(sk), curve_json(sd), "") + "}";
            }
            Pony pn(preset_json(sol), N - 1);
            for (float m : margins_) {
                (void)m;
                CHECK(pn.build(0u, 1.0f) == MIYURA_RIG_OK);
                const auto en = get_c3_ctx(pn.ctx.c);
                double sum_d = 0, min_d = 1e9, sum_k = 0;
                size_t cl = 0;
                for (const auto& e : en)
                    if (e.flags & MIYURA_RIG_C3_CLAMPED) {
                        const double rd = e.scale_d / std::max(1e-30, static_cast<double>(randomized ? 1.0 : 1.0));
                        sum_d += rd;
                        min_d = std::min(min_d, rd);
                        sum_k += e.scale_k;
                        ++cl;
                    }
                const DynResult r = run_dynamics(pn.model(), pn.skel(), 2000, 1e-3f);
                std::printf("  %-8s %-4d %-5.2f | %-10.3g %-10.3g %-10.3g %-10.3g | %-8.4f %-8.4f %-8.4f  (clamped %zu/%zu)\n",
                            randomized ? "random20" : "uniform", N, m, r.end_v_500, r.end_v, r.dev_max_500, r.dev_max, cl ? sum_d / cl : 1.0,
                            cl ? min_d : 1.0, cl ? sum_k / cl : 1.0, cl, en.size());
                CHECK(cl > 0);
                if (!randomized && N <= 16) CHECK(r.end_v_500 < 1e-4);  // 同参数链 N <= 16：500 步达标
                if (N <= 5) CHECK(r.end_v_500 < 1e-4);
                for (const auto& e : en)
                    if (e.flags & MIYURA_RIG_C3_CLAMPED) CHECK(meets_clamp_target(e.B_after, e.k_after, 1.0));
            }
        }
    }
}

TFW_MAIN()
