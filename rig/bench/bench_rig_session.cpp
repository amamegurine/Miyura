// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// Miyura 会话层性能基准（ctest -L perf）。
// 仅使用合成骨架与标准预置，不依赖外部资产文件；无论指标是否达标恒以 0 退出。
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "miyura/miyura.h"
#include "miyura_rig/miyura_rig.h"

namespace {

constexpr double kPi = 3.14159265358979323846;

using Clock = std::chrono::steady_clock;

std::string read_text_file(const std::string& path) {
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs) return {};
    std::ostringstream oss;
    oss << ifs.rdbuf();
    return oss.str();
}

void write_col_major_basis(float* out16, const double x_axis[3], const double y_axis[3],
                           const double z_axis[3], const double pos[3]) {
    // 列主序 4x4：列 c 在 [4*c + r]
    out16[0] = static_cast<float>(x_axis[0]);
    out16[1] = static_cast<float>(x_axis[1]);
    out16[2] = static_cast<float>(x_axis[2]);
    out16[3] = 0.0f;
    out16[4] = static_cast<float>(y_axis[0]);
    out16[5] = static_cast<float>(y_axis[1]);
    out16[6] = static_cast<float>(y_axis[2]);
    out16[7] = 0.0f;
    out16[8] = static_cast<float>(z_axis[0]);
    out16[9] = static_cast<float>(z_axis[1]);
    out16[10] = static_cast<float>(z_axis[2]);
    out16[11] = 0.0f;
    out16[12] = static_cast<float>(pos[0]);
    out16[13] = static_cast<float>(pos[1]);
    out16[14] = static_cast<float>(pos[2]);
    out16[15] = 1.0f;
}

void make_col_major_yaw_translate(float* out16, double yaw_rad, const double t[3]) {
    const double c = std::cos(yaw_rad);
    const double s = std::sin(yaw_rad);
    // 绕 Z 轴旋转（Blender Z-up）
    const double x[3] = {c, s, 0.0};
    const double y[3] = {-s, c, 0.0};
    const double z[3] = {0.0, 0.0, 1.0};
    write_col_major_basis(out16, x, y, z, t);
}

struct SynthSkeleton {
    std::vector<std::string> names;
    std::vector<MiyuraRigBoneEntry> entries;
    std::vector<float> rest_matrices;   // [N x 16] 列主序（Blender）
    std::vector<float> head_positions;  // [N x 3]
    std::vector<float> tail_positions;  // [N x 3]
    std::vector<MiyuraRigCandidate> candidates;
    std::vector<MiyuraRigColliderPrim> colliders;

    int add_bone(const std::string& nm, int parent, const double head[3], const double dir_unit[3],
                 double len, uint32_t flags, bool is_physical) {
        const uint32_t idx = static_cast<uint32_t>(names.size());
        names.push_back(nm);

        // 构造右手正交基（Blender 骨段沿局部 +Y），y_axis = dir_unit
        double y_ax[3] = {dir_unit[0], dir_unit[1], dir_unit[2]};
        double up_ref[3] = {1.0, 0.0, 0.0};
        if (std::abs(y_ax[0]) > 0.9) {
            up_ref[0] = 0.0;
            up_ref[1] = 1.0;
            up_ref[2] = 0.0;
        }
        // z_ax = normalize(up_ref x y_ax) 或 x_ax = normalize(y_ax x up_ref)
        double x_ax[3] = {
            y_ax[1] * up_ref[2] - y_ax[2] * up_ref[1],
            y_ax[2] * up_ref[0] - y_ax[0] * up_ref[2],
            y_ax[0] * up_ref[1] - y_ax[1] * up_ref[0],
        };
        const double xl = std::sqrt(x_ax[0] * x_ax[0] + x_ax[1] * x_ax[1] + x_ax[2] * x_ax[2]);
        x_ax[0] /= xl;
        x_ax[1] /= xl;
        x_ax[2] /= xl;
        double z_ax[3] = {
            x_ax[1] * y_ax[2] - x_ax[2] * y_ax[1],
            x_ax[2] * y_ax[0] - x_ax[0] * y_ax[2],
            x_ax[0] * y_ax[1] - x_ax[1] * y_ax[0],
        };

        const size_t m_off = rest_matrices.size();
        rest_matrices.resize(m_off + 16);
        write_col_major_basis(&rest_matrices[m_off], x_ax, y_ax, z_ax, head);

        head_positions.push_back(static_cast<float>(head[0]));
        head_positions.push_back(static_cast<float>(head[1]));
        head_positions.push_back(static_cast<float>(head[2]));

        tail_positions.push_back(static_cast<float>(head[0] + dir_unit[0] * len));
        tail_positions.push_back(static_cast<float>(head[1] + dir_unit[1] * len));
        tail_positions.push_back(static_cast<float>(head[2] + dir_unit[2] * len));

        MiyuraRigBoneEntry be{};
        be.name = nullptr;  // 完成后统一绑定指针（避免 names 扩容失效）
        be.name_len = 0;
        be.parent = parent;
        be.flags = flags;
        entries.push_back(be);

        if (is_physical) {
            MiyuraRigCandidate c{};
            c.bone = idx;
            c.group = MIYURA_RIG_GROUP_UNSPECIFIED;
            c.ignore_mask = 0u;
            candidates.push_back(c);
        }
        return static_cast<int>(idx);
    }

    void finalize_pointers() {
        for (size_t i = 0; i < entries.size(); ++i) {
            entries[i].name = names[i].data();
            entries[i].name_len = names[i].size();
        }
    }
};

SynthSkeleton build_synth_rig(uint32_t target_bones, uint32_t n_chains, uint32_t bones_per_chain,
                              uint32_t n_colliders) {
    SynthSkeleton sk;
    const uint32_t phys_bones = n_chains * bones_per_chain;
    const uint32_t nonphys_bones = target_bones > phys_bones ? (target_bones - phys_bones) : 5u;

    const double up_z[3] = {0.0, 0.0, 1.0};
    const double ref_h[3] = {0.0, 0.0, 0.0};
    const double hips_h[3] = {0.0, 0.0, 0.95};
    const double spine_h[3] = {0.0, 0.0, 1.15};
    const double chest_h[3] = {0.0, 0.0, 1.38};
    const double head_h[3] = {0.0, 0.0, 1.58};

    const int ref = sk.add_bone("ref", -1, ref_h, up_z, 0.2, MIYURA_RIG_BONE_HAS_ANIMATION, false);
    const int hips = sk.add_bone("hips", ref, hips_h, up_z, 0.2, MIYURA_RIG_BONE_HAS_ANIMATION, false);
    const int spine = sk.add_bone("spine", hips, spine_h, up_z, 0.23, MIYURA_RIG_BONE_HAS_ANIMATION, false);
    const int chest = sk.add_bone("chest", spine, chest_h, up_z, 0.2, MIYURA_RIG_BONE_HAS_ANIMATION, false);
    const int head = sk.add_bone("head", chest, head_h, up_z, 0.22, MIYURA_RIG_BONE_HAS_ANIMATION, false);

    std::vector<int> aux_bones;
    for (uint32_t a = 5; a < nonphys_bones; ++a) {
        const double ang = 2.0 * kPi * static_cast<double>(a) / static_cast<double>(nonphys_bones);
        const int parent = (a % 2u == 0u) ? chest : hips;
        const double z0 = (a % 2u == 0u) ? 1.40 : 0.92;
        const double h[3] = {0.14 * std::cos(ang), 0.14 * std::sin(ang), z0};
        char buf[32];
        std::snprintf(buf, sizeof buf, "aux_%03u", a);
        const int b = sk.add_bone(buf, parent, h, up_z, 0.12, MIYURA_RIG_BONE_HAS_ANIMATION, false);
        aux_bones.push_back(b);
    }

    // 在头部周围布置一半发丝链，在髋部周围布置一半裙摆链（Blender Z-up，垂向 -Z 略外张）
    for (uint32_t c = 0; c < n_chains; ++c) {
        const bool is_skirt = (c < n_chains / 2u);
        const uint32_t ring_idx = is_skirt ? c : (c - n_chains / 2u);
        const uint32_t ring_cnt = is_skirt ? (n_chains / 2u) : (n_chains - n_chains / 2u);
        const double ang = 2.0 * kPi * static_cast<double>(ring_idx) / static_cast<double>(ring_cnt);
        const double radius = is_skirt ? 0.18 : 0.14;
        double h[3] = {
            radius * std::cos(ang),
            radius * std::sin(ang),
            is_skirt ? 0.94 : 1.62,
        };
        double dir[3] = {0.18 * std::cos(ang), 0.18 * std::sin(ang), -1.0};
        const double dl = std::sqrt(dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2]);
        dir[0] /= dl;
        dir[1] /= dl;
        dir[2] /= dl;

        int parent = is_skirt ? hips : head;
        for (uint32_t k = 0; k < bones_per_chain; ++k) {
            char nm[48];
            if (is_skirt) {
                std::snprintf(nm, sizeof nm, "skirt_%03u_%02u", c, k + 1u);
            } else {
                std::snprintf(nm, sizeof nm, "hair_%03u_%02u", c, k + 1u);
            }
            parent = sk.add_bone(nm, parent, h, dir, 0.08, 0u, true);
            h[0] += dir[0] * 0.08;
            h[1] += dir[1] * 0.08;
            h[2] += dir[2] * 0.08;
        }
    }

    // 静态球形碰撞体均匀挂在躯干与辅助骨上（组 0/1 区分上下身或全部参与距离筛选截断到每链 <= 63）
    for (uint32_t i = 0; i < n_colliders; ++i) {
        MiyuraRigColliderPrim col{};
        col.shape = MIYURA_RIG_SHAPE_SPHERE;
        col.bone_a = aux_bones.empty() ? static_cast<uint32_t>(hips)
                                       : static_cast<uint32_t>(aux_bones[i % aux_bones.size()]);
        col.bone_b = MIYURA_RIG_BONE_NONE;
        col.group = MIYURA_RIG_GROUP_UNSPECIFIED;
        col.ignore_mask = 0u;
        col.source = MIYURA_RIG_COLLIDER_SOURCE_USER;
        col.radius = 0.06;
        const double ang = 2.0 * kPi * static_cast<double>(i) / static_cast<double>(n_colliders);
        col.point_a[0] = 0.04 * std::cos(ang);
        col.point_a[1] = 0.04 * std::sin(ang);
        col.point_a[2] = -0.05;
        sk.colliders.push_back(col);
    }

    sk.finalize_pointers();
    return sk;
}

bool create_context_from_synth(const SynthSkeleton& sk, const std::string& rules_json,
                             const std::string& presets_json, MiyuraRigContext** out_ctx) {
    MiyuraRigContext* ctx = nullptr;
    if (miyura_rig_create(&ctx) != MIYURA_RIG_OK) return false;

    MiyuraRigError err{};
    err.struct_size = sizeof err;

    MiyuraRigHostConvention conv{};
    conv.struct_size = sizeof conv;
    if (miyura_rig_get_host_preset(MIYURA_RIG_HOST_PRESET_BLENDER, &conv) != MIYURA_RIG_OK) {
        miyura_rig_destroy(ctx);
        return false;
    }
    if (miyura_rig_set_host_convention(ctx, &conv, &err) != MIYURA_RIG_OK) {
        std::fprintf(stderr, "set_host_convention error: %s\n", err.message ? err.message : "");
        miyura_rig_destroy(ctx);
        return false;
    }

    if (!rules_json.empty()) {
        if (miyura_rig_load_rules(ctx, rules_json.data(), rules_json.size(), &err) != MIYURA_RIG_OK) {
            std::fprintf(stderr, "load_rules error: %s\n", err.message ? err.message : "");
            miyura_rig_destroy(ctx);
            return false;
        }
    }
    if (!presets_json.empty()) {
        if (miyura_rig_load_presets(ctx, presets_json.data(), presets_json.size(), &err) != MIYURA_RIG_OK) {
            std::fprintf(stderr, "load_presets error: %s\n", err.message ? err.message : "");
            miyura_rig_destroy(ctx);
            return false;
        }
    }

    MiyuraRigSkeletonDesc sdesc{};
    sdesc.struct_size = sizeof sdesc;
    sdesc.bone_count = static_cast<uint32_t>(sk.entries.size());
    sdesc.bones = sk.entries.data();
    sdesc.rest_matrices = sk.rest_matrices.data();
    sdesc.head_positions = sk.head_positions.data();
    sdesc.tail_positions = sk.tail_positions.data();
    if (miyura_rig_load_skeleton(ctx, &sdesc, &err) != MIYURA_RIG_OK) {
        std::fprintf(stderr, "load_skeleton error: %s\n", err.message ? err.message : "");
        miyura_rig_destroy(ctx);
        return false;
    }

    if (miyura_rig_set_candidates(ctx, sk.candidates.data(), static_cast<uint32_t>(sk.candidates.size()),
                                  &err) != MIYURA_RIG_OK) {
        std::fprintf(stderr, "set_candidates error: %s\n", err.message ? err.message : "");
        miyura_rig_destroy(ctx);
        return false;
    }
    if (miyura_rig_discover_chains(ctx, &err) != MIYURA_RIG_OK) {
        std::fprintf(stderr, "discover_chains error: %s\n", err.message ? err.message : "");
        miyura_rig_destroy(ctx);
        return false;
    }
    if (miyura_rig_group_chains(ctx) != MIYURA_RIG_OK) {
        std::fprintf(stderr, "group_chains failed\n");
        miyura_rig_destroy(ctx);
        return false;
    }

    MiyuraRigModelCounts mc{};
    mc.struct_size = sizeof mc;
    miyura_rig_query_model_counts(ctx, &mc);
    for (uint32_t c = 0; c < mc.chain_count; ++c) {
        MiyuraRigChainInfo ci{};
        ci.struct_size = sizeof ci;
        if (miyura_rig_get_chain_info(ctx, c, &ci) == MIYURA_RIG_OK && ci.preset_index < 0) {
            miyura_rig_set_chain_preset(ctx, c, 0);
        }
    }

    if (!sk.colliders.empty()) {
        if (miyura_rig_set_collider_prims(ctx, sk.colliders.data(),
                                          static_cast<uint32_t>(sk.colliders.size()),
                                          &err) != MIYURA_RIG_OK) {
            std::fprintf(stderr, "set_collider_prims error: %s\n", err.message ? err.message : "");
            miyura_rig_destroy(ctx);
            return false;
        }
        MiyuraRigSelectOptions sopts{};
        sopts.struct_size = sizeof sopts;
        if (miyura_rig_select_colliders(ctx, &sopts, &err) != MIYURA_RIG_OK) {
            std::fprintf(stderr, "select_colliders error: %s\n", err.message ? err.message : "");
            miyura_rig_destroy(ctx);
            return false;
        }
    }

    MiyuraRigBuildOptions bopts{};
    bopts.struct_size = sizeof bopts;
    bopts.flags = MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST;
    if (miyura_rig_build_model(ctx, &bopts, &err) != MIYURA_RIG_OK) {
        std::fprintf(stderr, "build_model error: %s\n", err.message ? err.message : "");
        miyura_rig_destroy(ctx);
        return false;
    }

    *out_ctx = ctx;
    return true;
}

struct BenchResult {
    double online_median_ms = 0.0;
    double online_p95_ms = 0.0;
    double online_total_ms = 0.0;
    double offline_total_ms = 0.0;
    double ratio = 0.0;
    MiyuraRigSessionInfo info{};
    bool ok = false;
};

BenchResult run_scenario(const char* name, const SynthSkeleton& sk, const std::string& rules_json,
                         const std::string& presets_json, uint32_t time_policy, uint32_t n_frames,
                         uint32_t collider_count) {
    BenchResult res{};
    MiyuraRigContext* ctx = nullptr;
    if (!create_context_from_synth(sk, rules_json, presets_json, &ctx)) return res;

    MiyuraRigSessionConfig cfg{};
    cfg.struct_size = sizeof cfg;
    miyura_rig_session_config_default(&cfg);
    cfg.time_policy = time_policy;
    cfg.input_space = MIYURA_RIG_INPUT_SPACE_ARMATURE;
    cfg.discontinuity_policy = MIYURA_RIG_DISCONTINUITY_RESET;
    if (time_policy == MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP) {
        cfg.ref_frame_rate_hz = 60.0f;
        cfg.fixed_step_ref_frames = 1.0f;
        cfg.max_substeps = 4u;
    }

    MiyuraRigError err{};
    err.struct_size = sizeof err;
    MiyuraRigSession* sess_warm = nullptr;
    MiyuraRigSession* sess_online = nullptr;
    MiyuraRigSession* sess_offline = nullptr;
    if (miyura_rig_session_create(ctx, &cfg, &sess_warm, &err) != MIYURA_RIG_OK ||
        miyura_rig_session_create(ctx, &cfg, &sess_online, &err) != MIYURA_RIG_OK ||
        miyura_rig_session_create(ctx, &cfg, &sess_offline, &err) != MIYURA_RIG_OK) {
        std::fprintf(stderr, "session_create failed: %s\n", err.message ? err.message : "");
        miyura_rig_session_destroy(sess_warm);
        miyura_rig_session_destroy(sess_online);
        miyura_rig_session_destroy(sess_offline);
        miyura_rig_destroy(ctx);
        return res;
    }

    res.info.struct_size = sizeof res.info;
    miyura_rig_session_query_info(sess_online, &res.info);
    miyura_rig_destroy(ctx);  // 验证会话不依赖 ctx 生命周期

    const uint32_t nbones = res.info.skeleton_bone_count;
    const uint32_t nout = res.info.output_bone_count;

    // 预生成全部输入帧（在计时之外完成）
    std::vector<float> in_mats_all(static_cast<size_t>(n_frames) * nbones * 16u);
    std::vector<float> arm_all(static_cast<size_t>(n_frames) * 16u);
    std::vector<MiyuraRigFrameInfo> finfos(n_frames);
    for (uint32_t f = 0; f < n_frames; ++f) {
        const double t = static_cast<double>(f) / 60.0;
        const double arm_p[3] = {0.06 * std::sin(2.0 * t), 0.02 * std::cos(1.5 * t), 0.0};
        make_col_major_yaw_translate(&arm_all[static_cast<size_t>(f) * 16u], 0.08 * std::sin(t), arm_p);
        float* fm = &in_mats_all[static_cast<size_t>(f) * nbones * 16u];
        std::copy(sk.rest_matrices.begin(), sk.rest_matrices.end(), fm);

        MiyuraRigFrameInfo fi{};
        fi.struct_size = sizeof fi;
        fi.flags = MIYURA_RIG_FRAME_FLAG_ENABLE_WIND_TURBULENCE;
        fi.frame_index = static_cast<int64_t>(f);
        fi.dt_seconds = 1.0f / 60.0f;
        fi.time_scale = 1.0f;
        fi.global_wind[0] = 0.6f;
        fi.global_wind[1] = 0.1f;
        fi.global_wind[2] = 0.0f;
        fi.blend_weight = 1.0f;
        finfos[f] = fi;
    }

    std::vector<float> out_q_online(static_cast<size_t>(nout) * 4u, 0.0f);
    std::vector<float> out_p_online(static_cast<size_t>(nout) * 3u, 0.0f);
    std::vector<float> out_q_offline(static_cast<size_t>(n_frames) * nout * 4u, 0.0f);
    std::vector<float> out_p_offline(static_cast<size_t>(n_frames) * nout * 3u, 0.0f);
    std::vector<double> frame_ms(n_frames, 0.0);

    // 预热 64 帧（不入计时）
    MiyuraRigFrameStats stats{};
    stats.struct_size = sizeof stats;
    for (uint32_t f = 0; f < std::min<uint32_t>(64u, n_frames); ++f) {
        miyura_rig_session_step_online(sess_warm, &in_mats_all[static_cast<size_t>(f) * nbones * 16u],
                                       &arm_all[static_cast<size_t>(f) * 16u], &finfos[f],
                                       out_q_online.data(), out_p_online.data(), &stats, &err);
    }

    // 1. 测量 2000 帧在线 step_online
    const auto t_online_start = Clock::now();
    for (uint32_t f = 0; f < n_frames; ++f) {
        const auto t0 = Clock::now();
        const MiyuraRigStatus st = miyura_rig_session_step_online(
            sess_online, &in_mats_all[static_cast<size_t>(f) * nbones * 16u],
            &arm_all[static_cast<size_t>(f) * 16u], &finfos[f], out_q_online.data(),
            out_p_online.data(), &stats, &err);
        const auto t1 = Clock::now();
        if (st != MIYURA_RIG_OK) {
            std::fprintf(stderr, "%s step_online failed at frame %u: %s\n", name, f,
                         err.message ? err.message : "");
            miyura_rig_session_destroy(sess_warm);
            miyura_rig_session_destroy(sess_online);
            miyura_rig_session_destroy(sess_offline);
            return res;
        }
        frame_ms[f] = std::chrono::duration<double, std::milli>(t1 - t0).count();
    }
    const auto t_online_end = Clock::now();
    res.online_total_ms = std::chrono::duration<double, std::milli>(t_online_end - t_online_start).count();

    std::sort(frame_ms.begin(), frame_ms.end());
    res.online_median_ms = frame_ms[frame_ms.size() / 2u];
    const size_t p95_idx = std::min(frame_ms.size() - 1u, (frame_ms.size() * 95u) / 100u);
    res.online_p95_ms = frame_ms[p95_idx];

    // 2. 测量 2000 帧离线 bake_offline
    const auto t_off_start = Clock::now();
    const MiyuraRigStatus off_st = miyura_rig_session_bake_offline(
        sess_offline, in_mats_all.data(), arm_all.data(), finfos.data(), n_frames,
        out_q_offline.data(), out_p_offline.data(), &stats, &err);
    const auto t_off_end = Clock::now();
    if (off_st != MIYURA_RIG_OK) {
        std::fprintf(stderr, "%s bake_offline failed: %s\n", name, err.message ? err.message : "");
    } else {
        res.offline_total_ms = std::chrono::duration<double, std::milli>(t_off_end - t_off_start).count();
        const double denom = static_cast<double>(n_frames) * res.online_median_ms;
        res.ratio = denom > 0.0 ? (res.offline_total_ms / denom) : 0.0;
        res.ok = true;
    }

    std::printf(
        "[%s] policy=%u bones=%u chains=%u nodes=%u out_bones=%u colliders=%u frames=%u | "
        "online median=%.4f ms p95=%.4f ms total=%.2f ms | "
        "offline total=%.2f ms (ratio vs N*median=%.4fx)\n",
        name, time_policy, res.info.skeleton_bone_count, res.info.chain_count,
        res.info.total_node_count, res.info.output_bone_count, collider_count, n_frames,
        res.online_median_ms, res.online_p95_ms, res.online_total_ms,
        res.offline_total_ms, res.ratio);

    miyura_rig_session_destroy(sess_warm);
    miyura_rig_session_destroy(sess_online);
    miyura_rig_session_destroy(sess_offline);
    return res;
}

void run_stage_breakdown_a(const SynthSkeleton& sk, const std::string& rules_json,
                           const std::string& presets_json, uint32_t n_frames) {
    MiyuraRigContext* ctx = nullptr;
    if (!create_context_from_synth(sk, rules_json, presets_json, &ctx)) return;

    MiyuraRigModelCounts mc{};
    mc.struct_size = sizeof mc;
    miyura_rig_query_model_counts(ctx, &mc);
    const MiyuraModelDesc* model = nullptr;
    miyura_rig_get_model(ctx, &model);

    size_t rest_needed = 0;
    miyura_rig_get_rest_poses(ctx, nullptr, 0, &rest_needed);
    std::vector<float> rest_poses(rest_needed);
    miyura_rig_get_rest_poses(ctx, rest_poses.data(), rest_poses.size(), &rest_needed);

    std::vector<MiyuraRigChainLayout> layouts(mc.built_chain_count);
    size_t nlayout = 0;
    miyura_rig_get_chain_layout(ctx, layouts.data(), layouts.size(), &nlayout);

    MiyuraTimeAdapterConfig tac_interp{};
    tac_interp.struct_size = sizeof tac_interp;
    tac_interp.policy = MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP;
    tac_interp.ref_frame_rate_hz = 60.0f;
    tac_interp.fixed_step_ref_frames = 1.0f;
    tac_interp.max_substeps = 4u;
    tac_interp.teleport_distance_threshold = 0.5f;
    tac_interp.teleport_angle_threshold_rad = 1.5f;

    MiyuraTimeAdapterConfig tac_manual{};
    tac_manual.struct_size = sizeof tac_manual;
    tac_manual.policy = MIYURA_TIME_POLICY_MANUAL_ONLY;

    MiyuraInstanceConfig icfg_interp{};
    icfg_interp.struct_size = sizeof icfg_interp;
    icfg_interp.profile_version = MIYURA_PROFILE_VERSION_1;
    icfg_interp.run_mode = MIYURA_RUN_MODE_REFERENCE;
    icfg_interp.model = model;
    icfg_interp.time_adapter = tac_interp;

    MiyuraInstanceConfig icfg_manual = icfg_interp;
    icfg_manual.time_adapter = tac_manual;

    MiyuraInstance* inst_interp = nullptr;
    MiyuraInstance* inst_manual = nullptr;
    if (miyura_create(&icfg_interp, &inst_interp) != MIYURA_OK ||
        miyura_create(&icfg_manual, &inst_manual) != MIYURA_OK) {
        miyura_destroy(inst_manual);
        miyura_destroy(inst_interp);
        miyura_rig_destroy(ctx);
        return;
    }

    std::vector<float> core_mats(sk.entries.size() * 16u);
    std::vector<float> wind_out(mc.built_chain_count * 3u);
    std::vector<MiyuraMat4x4> ext_parent_mats(mc.external_parent_count);
    std::vector<MiyuraBoneTransform> coll_mats(mc.collision_bone_count);
    std::vector<MiyuraVec3> node_pos(mc.total_nodes);
    std::vector<MiyuraMat4x4> node_mu(mc.total_nodes);
    std::vector<MiyuraMat4x4> node_ms(mc.total_nodes);
    std::vector<MiyuraMat4x4> term_mu(mc.total_terminals);
    std::vector<MiyuraMat4x4> term_ms(mc.total_terminals);
    std::vector<MiyuraChainFrameControl> chain_ctls(mc.built_chain_count);

    MiyuraRigWindParams wp{};
    wp.struct_size = sizeof wp;
    wp.seed = 42u;
    wp.frequency = 0.5f;
    wp.amplitude = 0.3f;
    wp.sync = 0.7f;

    const float base_wind[3] = {0.6f, 0.1f, 0.0f};
    std::vector<MiyuraResetPose> reset_rest_pos(rest_poses.size() / 3u);
    for (size_t i = 0; i < reset_rest_pos.size(); ++i) {
        reset_rest_pos[i].local_position =
            MiyuraVec3{rest_poses[i * 3 + 0], rest_poses[i * 3 + 1], rest_poses[i * 3 + 2]};
        reset_rest_pos[i].local_velocity = MiyuraVec3{0.0f, 0.0f, 0.0f};
    }

    auto measure_median = [&](auto&& fn) -> double {
        std::vector<double> ms(n_frames);
        for (uint32_t f = 0; f < n_frames; ++f) {
            const auto t0 = Clock::now();
            fn(f);
            const auto t1 = Clock::now();
            ms[f] = std::chrono::duration<double, std::milli>(t1 - t0).count();
        }
        std::sort(ms.begin(), ms.end());
        return ms[ms.size() / 2u];
    };

    const double conv_ms = measure_median([&](uint32_t) {
        miyura_rig_convert_matrices(ctx, sk.rest_matrices.data(),
                                    static_cast<uint32_t>(sk.entries.size()), core_mats.data(),
                                    nullptr);
    });
    const double wind_ms = measure_median([&](uint32_t f) {
        miyura_rig_sample_wind(&wp, base_wind, mc.built_chain_count, f, 1u, wind_out.data(), nullptr);
    });

    for (size_t i = 0; i < ext_parent_mats.size(); ++i) {
        for (int r = 0; r < 16; ++r) ext_parent_mats[i].m[r] = (r % 5 == 0) ? 1.0f : 0.0f;
    }
    for (size_t i = 0; i < coll_mats.size(); ++i) {
        coll_mats[i].bone_id = static_cast<uint32_t>(i);
        for (int r = 0; r < 16; ++r) coll_mats[i].transform.m[r] = (r % 5 == 0) ? 1.0f : 0.0f;
    }

    auto fill_chain_ctls = [&](uint32_t f) {
        for (uint32_t c = 0; c < mc.built_chain_count; ++c) {
            MiyuraChainFrameControl& ctl = chain_ctls[c];
            std::memset(&ctl, 0, sizeof ctl);
            ctl.struct_size = sizeof ctl;
            ctl.scale = MiyuraVec3{1.0f, 1.0f, 1.0f};
            ctl.ground_rect = MiyuraGroundRect{0.0f, 0.0f, 0.0f, 0.0f, -1e6f, -1e6f};
            ctl.wind_override = MiyuraVec3{0.6f, 0.1f, 0.0f};
            ctl.has_wind_override = 1u;
            if (f == 0u) {
                ctl.reset_mode = MIYURA_RESET_POSE_LIST;
                ctl.reset_pose_count = layouts[c].node_count - 1u;
                ctl.reset_poses = &reset_rest_pos[layouts[c].first_rest_pose];
            } else {
                ctl.reset_mode = MIYURA_RESET_NONE;
                ctl.reset_pose_count = 0u;
                ctl.reset_poses = nullptr;
            }
        }
    };

    const double core_interp_ms = measure_median([&](uint32_t f) {
        fill_chain_ctls(f);
        MiyuraTimeAdvanceInput fi{};
        fi.struct_size = sizeof fi;
        fi.force_teleport_reset = 0u;
        fi.role_wind = MiyuraVec3{0.6f, 0.1f, 0.0f};
        fi.external_parent_count = mc.external_parent_count;
        fi.chain_count = mc.built_chain_count;
        fi.collision_bone_count = mc.collision_bone_count;
        fi.external_parent_transforms = ext_parent_mats.empty() ? nullptr : ext_parent_mats.data();
        fi.chains = chain_ctls.data();
        fi.collision_bones = coll_mats.empty() ? nullptr : coll_mats.data();
        MiyuraFrameOutput fo{};
        fo.struct_size = sizeof fo;
        fo.node_capacity = mc.total_nodes;
        fo.terminal_capacity = mc.total_terminals;
        fo.node_positions = node_pos.data();
        fo.node_matrices_unscaled = node_mu.data();
        fo.node_matrices_scaled = node_ms.data();
        fo.terminal_matrices_unscaled = term_mu.empty() ? nullptr : term_mu.data();
        fo.terminal_matrices_scaled = term_ms.empty() ? nullptr : term_ms.data();
        uint32_t substeps = 0u;
        miyura_advance_time(inst_interp, 1.0f / 60.0f, &fi, &fo, &substeps);
    });

    const double core_manual_ms = measure_median([&](uint32_t f) {
        fill_chain_ctls(f);
        MiyuraFrameInput fi{};
        fi.struct_size = sizeof fi;
        fi.frame_index = static_cast<uint64_t>(f) + 1u;
        fi.dt = (f == 0u) ? 0.0f : 1.0f;
        fi.role_wind = MiyuraVec3{0.6f, 0.1f, 0.0f};
        fi.external_parent_count = mc.external_parent_count;
        fi.chain_count = mc.built_chain_count;
        fi.collision_bone_count = mc.collision_bone_count;
        fi.external_parent_transforms = ext_parent_mats.empty() ? nullptr : ext_parent_mats.data();
        fi.chains = chain_ctls.data();
        fi.collision_bones = coll_mats.empty() ? nullptr : coll_mats.data();
        MiyuraFrameOutput fo{};
        fo.struct_size = sizeof fo;
        fo.node_capacity = mc.total_nodes;
        fo.terminal_capacity = mc.total_terminals;
        fo.node_positions = node_pos.data();
        fo.node_matrices_unscaled = node_mu.data();
        fo.node_matrices_scaled = node_ms.data();
        fo.terminal_matrices_unscaled = term_mu.empty() ? nullptr : term_mu.data();
        fo.terminal_matrices_scaled = term_ms.empty() ? nullptr : term_ms.data();
        miyura_step(inst_manual, &fi, &fo);
    });

    std::printf(
        "[Scenario A Stage Breakdown (isolated medians over %u frames)]\n"
        "  host_convert_300_mats = %.4f ms\n"
        "  wind_sample_32_chains = %.4f ms\n"
        "  core_advance_time     = %.4f ms\n"
        "  core_step_manual_only = %.4f ms\n",
        n_frames, conv_ms, wind_ms, core_interp_ms, core_manual_ms);

    miyura_destroy(inst_manual);
    miyura_destroy(inst_interp);
    miyura_rig_destroy(ctx);
}

}  // namespace

int main() {
    std::string rules_json;
    std::string presets_json;
#ifdef MIYURA_RIG_PRESET_DIR
    rules_json = read_text_file(std::string(MIYURA_RIG_PRESET_DIR) + "/naming_rules.json");
    presets_json = read_text_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json");
#endif
    if (presets_json.empty()) {
        std::fprintf(stderr, "bench_rig_session: could not load preset files from MIYURA_RIG_PRESET_DIR\n");
        return 0;
    }

    // 场景 A：300 根骨骼，32 条链 / 256 个节点，64 个静态碰撞体，2000 帧在线 + 2000 帧离线
    const SynthSkeleton sk_a = build_synth_rig(300u, 32u, 7u, 64u);
    const BenchResult res_a_interp =
        run_scenario("ScenarioA_FixedInterp", sk_a, rules_json, presets_json,
                     MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP, 2000u, 64u);
    const BenchResult res_a_manual =
        run_scenario("ScenarioA_ManualOnly", sk_a, rules_json, presets_json,
                     MIYURA_RIG_TIME_POLICY_MANUAL_ONLY, 2000u, 64u);

    // 场景 A 分阶段耗时拆解（用于对比参考，不影响上面洁净测量）
    run_stage_breakdown_a(sk_a, rules_json, presets_json, 2000u);
    if (res_a_interp.ok) {
        const double proj_est = std::max(0.0, res_a_interp.online_median_ms);
        std::printf("  note: ScenarioA_FixedInterp target online_median < 0.2000 ms (actual=%.4f ms, %s), "
                    "offline <= N*online_median*1.10 (ratio=%.4fx)\n",
                    proj_est, proj_est < 0.2 ? "PASS" : "OVER_TARGET", res_a_interp.ratio);
    }

    // 场景 B：120 条链 / 1200 个节点（1120 骨骼），64 个静态碰撞体，2000 帧在线 + 2000 帧离线
    const SynthSkeleton sk_b = build_synth_rig(1120u, 120u, 9u, 64u);
    (void)run_scenario("ScenarioB_FixedInterp", sk_b, rules_json, presets_json,
                       MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP, 2000u, 64u);
    (void)run_scenario("ScenarioB_ManualOnly", sk_b, rules_json, presets_json,
                       MIYURA_RIG_TIME_POLICY_MANUAL_ONLY, 2000u, 64u);

    return 0;
}
