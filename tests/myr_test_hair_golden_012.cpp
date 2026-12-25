// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

#include "common/myr_sha256.h"
#include "miyura/miyura.h"
#include "tfw.h"

namespace {

constexpr uint32_t kNumFrames = 180u;
constexpr uint32_t kNumChains = 3u;
constexpr uint32_t kNumScenarios = 4u;
constexpr uint32_t kNumCases = kNumChains * kNumScenarios;
constexpr double kPi = 3.14159265358979323846;
constexpr double kDt = 1.0 / 60.0;

struct ChainSpec {
    const char* name;
    uint32_t segments;
    float seg_len;
    float root_offset[3];
    float tilt_out_deg;
    float stiffness_v1;     // dimensionless v0.1.1 stiffness -> omega_s = 60 * sqrt(k)
    uint32_t retention_k;   // v0.1.1 retention_k / 256 -> damping_rate = -60 * ln(k/256)
    float chain_friction;
    float r_root;
    float r_tip;
    float hinge_half;
    bool has_head_sphere;
    float head_sphere_radius;
};

constexpr ChainSpec kChains[kNumChains] = {
    {
        "long_hair_8seg",
        8u,
        0.065f,
        {0.0f, 0.0f, -0.115f},
        0.0f,
        0.05f,
        230u,
        0.10f,
        0.020f,
        0.015f,
        1.5708f,
        false,
        0.0f,
    },
    {
        "short_hair_4seg",
        4u,
        0.045f,
        {0.115f, 0.0f, 0.0f},
        0.0f,
        0.12f,
        220u,
        0.10f,
        0.012f,
        0.012f,
        1.0472f,
        false,
        0.0f,
    },
    {
        "ponytail_10seg",
        10u,
        0.070f,
        {0.0f, 0.0f, -0.128f},
        25.0f,
        0.05f,
        225u,
        0.10f,
        0.022f,
        0.015f,
        1.5708f,
        true,
        0.105f,
    },
};

struct ScenarioSpec {
    const char* name;
    uint32_t stop_frame;
};

constexpr ScenarioSpec kScenarios[kNumScenarios] = {
    {"head_snap", 25u},
    {"sharp_stop", 30u},
    {"spin_turn", 120u},
    {"vertical_jump", 50u},
};

struct HeadPose {
    float tx, ty, tz;
    double yaw_rad;
};

HeadPose scenario_pose(uint32_t scenario_id, uint32_t frame) {
    HeadPose p{0.0f, 1.55f, 0.0f, 0.0};
    switch (scenario_id) {
        case 0u: {
            if (frame < 15u) p.yaw_rad = 0.0;
            else if (frame < 25u) p.yaw_rad = 8.0 * static_cast<double>(frame - 14u) * kDt;
            else p.yaw_rad = 8.0 * 10.0 * kDt;
            break;
        }
        case 1u: {
            const uint32_t move_f = (frame <= 30u) ? frame : 30u;
            p.tx = static_cast<float>(2.5 * static_cast<double>(move_f) * kDt);
            break;
        }
        case 2u: {
            const uint32_t spin_f = (frame <= 120u) ? frame : 120u;
            p.yaw_rad = (2.0 * kPi) * static_cast<double>(spin_f) * kDt;
            break;
        }
        case 3u: {
            const uint32_t start_f = 10u;
            if (frame >= start_f) {
                const double t = static_cast<double>(frame - start_f) * kDt;
                const double t_air = 0.66;
                if (t < t_air) {
                    const double u = t / t_air;
                    p.ty = static_cast<float>(1.55 + 0.55 * 4.0 * u * (1.0 - u));
                }
            }
            break;
        }
        default: break;
    }
    return p;
}

void write_head_matrix(const HeadPose& hp, float out16[16]) {
    const float c = static_cast<float>(std::cos(hp.yaw_rad));
    const float s = static_cast<float>(std::sin(hp.yaw_rad));
    std::memset(out16, 0, sizeof(float) * 16u);
    out16[0] = c;   out16[2] = s;   out16[3] = hp.tx;
    out16[5] = 1.0f;                out16[7] = hp.ty;
    out16[8] = -s;  out16[10] = c;  out16[11] = hp.tz;
    out16[15] = 1.0f;
}

struct CaseMetrics {
    float peak_swing_rad = 0.0f;
    uint32_t overshoot_count = 0u;
    uint32_t settle_frame = 0u;
    float max_seg_rel_err = 0.0f;
};

struct CaseResult {
    uint32_t chain_id = 0u;
    uint32_t scenario_id = 0u;
    uint32_t node_count = 0u;
    std::vector<float> positions;
    CaseMetrics metrics{};
};

std::string to_hex(const uint8_t digest[32]) {
    static const char kHex[] = "0123456789abcdef";
    std::string s(64, '0');
    for (int i = 0; i < 32; ++i) {
        s[i * 2 + 0] = kHex[(digest[i] >> 4) & 0xFu];
        s[i * 2 + 1] = kHex[digest[i] & 0xFu];
    }
    return s;
}

bool sha256_file(const std::string& path, std::string* out_hex) {
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs) return false;
    std::vector<uint8_t> buf((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    uint8_t digest[32];
    miyura::sha256(buf.data(), buf.size(), digest);
    *out_hex = to_hex(digest);
    return true;
}

CaseMetrics compute_metrics(const ChainSpec& cs, const ScenarioSpec& ss, const std::vector<float>& positions) {
    CaseMetrics m{};
    const uint32_t N = cs.segments + 1u;
    const double tilt = static_cast<double>(cs.tilt_out_deg) * (kPi / 180.0);
    const double r_loc[3] = {0.0, -std::cos(tilt), -std::sin(tilt)};

    std::vector<double> swings(kNumFrames, 0.0);
    std::vector<double> dx_all(kNumFrames * 3u, 0.0);
    std::vector<double> dr_all(kNumFrames * 3u, 0.0);

    double max_rel_err = 0.0;
    for (uint32_t f = 0; f < kNumFrames; ++f) {
        const float* fp = &positions[static_cast<size_t>(f) * N * 3u];
        for (uint32_t i = 1u; i < N; ++i) {
            const double ex = static_cast<double>(fp[i * 3u + 0u]) - static_cast<double>(fp[(i - 1u) * 3u + 0u]);
            const double ey = static_cast<double>(fp[i * 3u + 1u]) - static_cast<double>(fp[(i - 1u) * 3u + 1u]);
            const double ez = static_cast<double>(fp[i * 3u + 2u]) - static_cast<double>(fp[(i - 1u) * 3u + 2u]);
            const double seg = std::sqrt(ex * ex + ey * ey + ez * ez);
            const double rel = std::fabs(seg - static_cast<double>(cs.seg_len)) / static_cast<double>(cs.seg_len);
            if (rel > max_rel_err) max_rel_err = rel;
        }
        const float* p0 = &fp[0];
        const float* pt = &fp[(N - 1u) * 3u];
        double d[3] = {
            static_cast<double>(pt[0]) - static_cast<double>(p0[0]),
            static_cast<double>(pt[1]) - static_cast<double>(p0[1]),
            static_cast<double>(pt[2]) - static_cast<double>(p0[2]),
        };
        const double dl = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
        if (dl > 1e-12) { d[0] /= dl; d[1] /= dl; d[2] /= dl; }

        const HeadPose hp = scenario_pose(static_cast<uint32_t>(&ss - kScenarios), f);
        const double cy = std::cos(hp.yaw_rad);
        const double sy = std::sin(hp.yaw_rad);
        const double dr[3] = {
            cy * r_loc[0] + sy * r_loc[2],
            r_loc[1],
            -sy * r_loc[0] + cy * r_loc[2],
        };
        dx_all[f * 3u + 0u] = d[0]; dx_all[f * 3u + 1u] = d[1]; dx_all[f * 3u + 2u] = d[2];
        dr_all[f * 3u + 0u] = dr[0]; dr_all[f * 3u + 1u] = dr[1]; dr_all[f * 3u + 2u] = dr[2];

        const double dot_v = d[0] * dr[0] + d[1] * dr[1] + d[2] * dr[2];
        const double cx = d[1] * dr[2] - d[2] * dr[1];
        const double cy2 = d[2] * dr[0] - d[0] * dr[2];
        const double cz = d[0] * dr[1] - d[1] * dr[0];
        const double sin_v = std::sqrt(cx * cx + cy2 * cy2 + cz * cz);
        swings[f] = std::atan2(sin_v, dot_v);
        if (swings[f] > static_cast<double>(m.peak_swing_rad)) {
            m.peak_swing_rad = static_cast<float>(swings[f]);
        }
    }
    m.max_seg_rel_err = static_cast<float>(max_rel_err);

    const uint32_t sf = ss.stop_frame;
    uint32_t ref_f = sf;
    double best_sw = -1.0;
    for (uint32_t f = sf; f < std::min<uint32_t>(kNumFrames, sf + 30u); ++f) {
        if (swings[f] > best_sw) { best_sw = swings[f]; ref_f = f; }
    }
    const double* d_ref = &dx_all[ref_f * 3u];
    const double* r_ref = &dr_all[ref_f * 3u];
    const double d_dot_r = d_ref[0] * r_ref[0] + d_ref[1] * r_ref[1] + d_ref[2] * r_ref[2];
    double u_prim[3] = {
        d_ref[0] - d_dot_r * r_ref[0],
        d_ref[1] - d_dot_r * r_ref[1],
        d_ref[2] - d_dot_r * r_ref[2],
    };
    const double ul = std::sqrt(u_prim[0] * u_prim[0] + u_prim[1] * u_prim[1] + u_prim[2] * u_prim[2]);
    if (ul > 1e-9) { u_prim[0] /= ul; u_prim[1] /= ul; u_prim[2] /= ul; }
    else { u_prim[0] = 1.0; u_prim[1] = 0.0; u_prim[2] = 0.0; }

    const double* d_eq = &dx_all[(kNumFrames - 1u) * 3u];
    const double peak_ref = static_cast<double>(m.peak_swing_rad);
    const double sig_thresh = std::max(0.05 * peak_ref, 0.005);

    int prev_sign = 0;
    uint32_t overshoots = 0u;
    for (uint32_t f = sf; f < kNumFrames; ++f) {
        const double* d = &dx_all[f * 3u];
        const double v = (d[0] - d_eq[0]) * u_prim[0] + (d[1] - d_eq[1]) * u_prim[1] + (d[2] - d_eq[2]) * u_prim[2];
        if (std::fabs(v) >= sig_thresh) {
            const int s = (v > 0.0) ? 1 : -1;
            if (prev_sign != 0 && s != prev_sign) ++overshoots;
            prev_sign = s;
        }
    }
    m.overshoot_count = overshoots;

    const double eq_swing = swings[kNumFrames - 1u];
    const double env = std::max(0.05 * peak_ref, 0.005);
    uint32_t settle = kNumFrames - 1u;
    for (uint32_t f = kNumFrames; f-- > sf;) {
        if (std::fabs(swings[f] - eq_swing) > env) {
            settle = (f + 1u < kNumFrames) ? (f + 1u) : (kNumFrames - 1u);
            break;
        }
        settle = f;
    }
    m.settle_frame = settle;
    return m;
}

bool run_case_v2(uint32_t chain_id, uint32_t scenario_id, CaseResult* out) {
    const ChainSpec& cs = kChains[chain_id];
    const uint32_t N = cs.segments + 1u;
    const double tilt_rad = static_cast<double>(cs.tilt_out_deg) * (kPi / 180.0);
    const float rest_dx = 0.0f;
    const float rest_dy = -cs.seg_len * static_cast<float>(std::cos(tilt_rad));
    const float rest_dz = -cs.seg_len * static_cast<float>(std::sin(tilt_rad));

    std::vector<MiyuraChainNodeDesc> nodes(N);
    for (uint32_t i = 0; i < N; ++i) {
        MiyuraChainNodeDesc nd{};
        nd.struct_size = sizeof(MiyuraChainNodeDesc);
        if (i == 0u) {
            nd.flags = MIYURA_NODE_FLAG_PINNED;
            nd.rest_local_pos[0] = cs.root_offset[0];
            nd.rest_local_pos[1] = cs.root_offset[1];
            nd.rest_local_pos[2] = cs.root_offset[2];
            nd.bone_length = 0.0f;
            nd.mass = 1.0f;
            nd.radius = cs.r_root;
        } else {
            nd.flags = MIYURA_NODE_FLAG_HAS_LOCAL_CONE;
            nd.rest_local_pos[0] = rest_dx;
            nd.rest_local_pos[1] = rest_dy;
            nd.rest_local_pos[2] = rest_dz;
            nd.bone_length = cs.seg_len;
            nd.mass = 1.0f;
            const float t = static_cast<float>(i) / static_cast<float>(N - 1u);
            nd.radius = cs.r_root + (cs.r_tip - cs.r_root) * t;
            nd.cone_limit_pos_x = cs.hinge_half;
            nd.cone_limit_neg_x = cs.hinge_half;
            nd.cone_limit_pos_z = cs.hinge_half;
            nd.cone_limit_neg_z = cs.hinge_half;
        }
        nd.stiffness_mul = 1.0f;
        nd.damping_mul = 1.0f;
        nd.gravity_mul = 1.0f;
        nodes[i] = nd;
    }

    // Exact 60 fps SI mapping from Construction Orders D
    const float rho60 = static_cast<float>(cs.retention_k) / 256.0f;
    const float damping_rate = static_cast<float>(-60.0 * std::log(static_cast<double>(rho60)));
    const float stiffness_rate = static_cast<float>(60.0 * std::sqrt(static_cast<double>(cs.stiffness_v1)));

    MiyuraChainDesc ch{};
    ch.struct_size = sizeof(MiyuraChainDesc);
    ch.solver_profile = MIYURA_CHAIN_PROFILE_DIRECT_SPRING;
    ch.flags = MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_ANGLE_LIMIT;
    ch.node_count = N;
    ch.root_transform_slot = 0;
    ch.ref_frame_slot = -1;
    ch.collision_layer_mask = cs.has_head_sphere ? 1u : 0u;
    ch.stiffness_rate = stiffness_rate;
    ch.damping_rate = damping_rate;
    ch.gravity_scale = 1.0f;
    ch.root_linear_inertia_scale = 1.0f;
    ch.root_angular_inertia_scale = 1.0f;
    ch.nodes = nodes.data();

    MiyuraColliderDesc head_sphere{};
    head_sphere.struct_size = sizeof(MiyuraColliderDesc);
    head_sphere.kind = MIYURA_COLLIDER_SPHERE;
    head_sphere.flags = MIYURA_COLL_FLAG_DYNAMIC_TRANSFORM;
    head_sphere.layer_mask = 1u;
    head_sphere.transform_slot = 0;
    head_sphere.radii[0] = cs.head_sphere_radius;
    head_sphere.surface_friction = 1.0f - cs.chain_friction;

    MiyuraTimeConfig tc{};
    tc.struct_size = sizeof(MiyuraTimeConfig);
    tc.policy = MIYURA_TIME_POLICY_FIXED_60;
    tc.max_substeps = 4u;
    tc.flags = MIYURA_TIME_FLAG_CATCHUP_CLAMP;
    tc.fixed_dt_seconds = 1.0f / 60.0f;
    tc.max_dt_clamp = 0.05f;
    tc.time_scale = 1.0f;

    MiyuraModelDesc md{};
    md.struct_size = sizeof(MiyuraModelDesc);
    md.abi_major = MIYURA_ABI_MAJOR;
    md.abi_minor = MIYURA_ABI_MINOR;
    md.chain_count = 1u;
    md.collider_count = cs.has_head_sphere ? 1u : 0u;
    md.root_transform_slot_count = 1u;
    md.collider_transform_slot_count = cs.has_head_sphere ? 1u : 0u;
    md.gravity_mps2[1] = -9.81f;
    md.chains = &ch;
    md.colliders = cs.has_head_sphere ? &head_sphere : nullptr;
    md.time_config = &tc;

    MiyuraInstance* inst = nullptr;
    if (miyura_create(&md, &inst) != MIYURA_OK || !inst) return false;

    float root0[16];
    write_head_matrix(scenario_pose(scenario_id, 0u), root0);
    MiyuraFrameInput reset_in{};
    reset_in.struct_size = sizeof(MiyuraFrameInput);
    reset_in.root_transform_count = 1u;
    reset_in.root_transforms_4x4 = root0;
    reset_in.collider_transform_count = cs.has_head_sphere ? 1u : 0u;
    reset_in.collider_transforms_4x4 = cs.has_head_sphere ? root0 : nullptr;
    if (miyura_reset(inst, &reset_in, 0u) != MIYURA_OK) {
        miyura_destroy(inst);
        return false;
    }

    std::vector<float> out_mats(static_cast<size_t>(N) * 16u, 0.0f);
    MiyuraFrameOutput fo{};
    fo.struct_size = sizeof(MiyuraFrameOutput);
    fo.chain_node_capacity = N;
    fo.out_chain_transforms_4x4 = out_mats.data();

    out->chain_id = chain_id;
    out->scenario_id = scenario_id;
    out->node_count = N;
    out->positions.assign(static_cast<size_t>(kNumFrames) * N * 3u, 0.0f);

    for (uint32_t f = 0; f < kNumFrames; ++f) {
        float mp[16];
        write_head_matrix(scenario_pose(scenario_id, f), mp);
        MiyuraFrameInput fi{};
        fi.struct_size = sizeof(MiyuraFrameInput);
        fi.dt_seconds = 1.0f / 60.0f;
        fi.sim_time_seconds = static_cast<double>(f) * kDt;
        fi.root_transform_count = 1u;
        fi.root_transforms_4x4 = mp;
        fi.collider_transform_count = cs.has_head_sphere ? 1u : 0u;
        fi.collider_transforms_4x4 = cs.has_head_sphere ? mp : nullptr;
        fi.frame_index = static_cast<uint64_t>(f) + 1u;

        if (miyura_step(inst, &fi, &fo) != MIYURA_OK) {
            miyura_destroy(inst);
            return false;
        }
        float* dst = &out->positions[static_cast<size_t>(f) * N * 3u];
        for (uint32_t i = 0; i < N; ++i) {
            dst[i * 3u + 0u] = out_mats[i * 16u + 3u];
            dst[i * 3u + 1u] = out_mats[i * 16u + 7u];
            dst[i * 3u + 2u] = out_mats[i * 16u + 11u];
        }
    }

    miyura_destroy(inst);
    out->metrics = compute_metrics(cs, kScenarios[scenario_id], out->positions);
    return true;
}

std::string golden_dir() {
#ifdef MIYURA_TEST_DATA_DIR
    return std::string(MIYURA_TEST_DATA_DIR) + "/golden_hair_012";
#else
    return "tests/data/golden_hair_012";
#endif
}

struct BinHeader {
    char magic[8];
    uint32_t version;
    uint32_t num_cases;
    uint32_t num_frames;
    uint32_t total_floats;
    uint32_t reserved[2];
};

struct BinCaseHeader {
    uint32_t chain_id;
    uint32_t scenario_id;
    uint32_t node_count;
    uint32_t num_frames;
};

bool verify_sha256sums(const std::string& dir) {
    std::ifstream ifs(dir + "/SHA256SUMS");
    if (!ifs) return false;
    int checked = 0;
    std::string line;
    while (std::getline(ifs, line)) {
        if (line.empty()) continue;
        while (!line.empty() && (line.back() == '\r' || line.back() == '\n')) line.pop_back();
        if (line.find("  ") != 64u) return false;
        const std::string expected = line.substr(0, 64);
        const std::string fname = line.substr(66);
        std::string actual;
        if (!sha256_file(dir + "/" + fname, &actual) || actual != expected) return false;
        ++checked;
    }
    return checked == 2;
}

}  // namespace

TEST(hair_golden_012_verify_abi2_direct_spring) {
    const std::string dir = golden_dir();
    CHECK(verify_sha256sums(dir));

    std::ifstream ifs(dir + "/hair_golden_v011.bin", std::ios::binary);
    CHECK(ifs.good());
    if (!ifs) return;

    BinHeader hdr{};
    ifs.read(reinterpret_cast<char*>(&hdr), sizeof hdr);
    CHECK(ifs.good());
    CHECK(std::memcmp(hdr.magic, "MYRGOLD1", 8) == 0);
    CHECK_EQ(hdr.version, 1u);
    CHECK_EQ(hdr.num_cases, kNumCases);
    CHECK_EQ(hdr.num_frames, kNumFrames);

    double worst_rms = 0.0;
    for (uint32_t idx = 0; idx < kNumCases; ++idx) {
        BinCaseHeader ch{};
        ifs.read(reinterpret_cast<char*>(&ch), sizeof ch);
        CHECK(ifs.good());
        const uint32_t c = idx / kNumScenarios;
        const uint32_t s = idx % kNumScenarios;
        const size_t nfloats = static_cast<size_t>(ch.num_frames) * ch.node_count * 3u;
        std::vector<float> ref_pos(nfloats);
        ifs.read(reinterpret_cast<char*>(ref_pos.data()),
                 static_cast<std::streamsize>(nfloats * sizeof(float)));
        CHECK(ifs.good());

        const CaseMetrics ref_m = compute_metrics(kChains[c], kScenarios[s], ref_pos);

        CaseResult actual{};
        CHECK(run_case_v2(c, s, &actual));
        CHECK_EQ(actual.positions.size(), ref_pos.size());

        // Zero NaN/Inf + segment length conservation < 1e-4
        for (float v : actual.positions) CHECK(std::isfinite(v));
        CHECK(actual.metrics.max_seg_rel_err < 1.0e-4f);

        // Full-frame position RMS error < 0.0015 m (1.5 mm)
        double sum_sq = 0.0;
        const size_t npts = static_cast<size_t>(ch.num_frames) * ch.node_count;
        for (size_t k = 0; k < npts; ++k) {
            const double dx = static_cast<double>(actual.positions[k * 3u + 0u]) - static_cast<double>(ref_pos[k * 3u + 0u]);
            const double dy = static_cast<double>(actual.positions[k * 3u + 1u]) - static_cast<double>(ref_pos[k * 3u + 1u]);
            const double dz = static_cast<double>(actual.positions[k * 3u + 2u]) - static_cast<double>(ref_pos[k * 3u + 2u]);
            sum_sq += (dx * dx + dy * dy + dz * dz);
        }
        const double pos_rms_m = std::sqrt(sum_sq / static_cast<double>(npts));
        if (pos_rms_m > worst_rms) worst_rms = pos_rms_m;

        const double peak_rel = (ref_m.peak_swing_rad > 0.01f)
                                    ? (std::fabs(static_cast<double>(actual.metrics.peak_swing_rad) -
                                                 static_cast<double>(ref_m.peak_swing_rad)) /
                                       static_cast<double>(ref_m.peak_swing_rad))
                                    : std::fabs(static_cast<double>(actual.metrics.peak_swing_rad) -
                                                static_cast<double>(ref_m.peak_swing_rad));
        const int settle_diff = static_cast<int>(actual.metrics.settle_frame) - static_cast<int>(ref_m.settle_frame);

        std::printf("  %-15s %-13s rms=%.6f m  peak_rel=%.4f  overshoot=%u/%u  settle=%u/%u  seg_err=%.2e\n",
                    kChains[c].name, kScenarios[s].name, pos_rms_m, peak_rel,
                    actual.metrics.overshoot_count, ref_m.overshoot_count,
                    actual.metrics.settle_frame, ref_m.settle_frame,
                    static_cast<double>(actual.metrics.max_seg_rel_err));

        CHECK(pos_rms_m < 0.0015);
        if (ref_m.peak_swing_rad > 0.01f) {
            CHECK(peak_rel <= 0.03);
        } else {
            CHECK(peak_rel <= 0.005);
        }
        CHECK_EQ(actual.metrics.overshoot_count, ref_m.overshoot_count);
        CHECK(std::abs(settle_diff) <= 2);
    }
    std::printf("  worst_pos_rms = %.6f m (threshold < 0.001500 m)\n", worst_rms);
}

TFW_MAIN()
