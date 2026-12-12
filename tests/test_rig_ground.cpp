// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// rig ABI 1.5 G1（D1(A) 正式化，原 exp/core-ground 的 test_rig_ground_exp 转正）
// 会话级水平地面交给核心地面。
//   1. 参数校验：空会话、结构体尺寸、未知标志、非有限、负裕量、非水平法向；失败不改状态
//   2. 每链 ground_rect = 地面高度 + 裕量 - 根半径（y_in == y_out）；关闭后恢复 -1e6
//   3. get_ground 读回最近一次成功设置的值；关闭后读回全 0
//   4. 关闭（或从未设置）时输出与未调用逐位相同
//   5. 开启后节点被托住（最低节点高于无地面时）；update_params 后地面保持
// 宿主约定换算（Z 向上的 (0,0,1) 法向）由 test_blender_host 经真实 DLL 覆盖。
#include <cmath>
#include <cstring>
#include <limits>
#include <vector>

#include "rig_synth.h"
#include "session.h"
#include "miyura/miyura.h"
#include "miyura_rig/miyura_rig.h"

using rs::new_err;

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
        MiyuraRigBuildOptions bo{};
        bo.struct_size = sizeof bo;
        bo.flags = MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST | build_flags;
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_build_model(ctx.c, &bo, &e) == MIYURA_RIG_OK);
    }
    // 父骨按帧整体下沉，把裙摆压向地面
    std::vector<double> mats_at(int k) const {
        std::vector<double> out = syn.mats;
        const double ty = -0.004 * k, tx = 0.03 * std::sin(0.3 * k);
        for (size_t b = 0; b < syn.bones.size(); ++b) {
            out[b * 16 + 3] += tx;
            out[b * 16 + 7] += ty;
        }
        return out;
    }
};

MiyuraRigSession* session(const Rig& g) {
    MiyuraRigSessionConfig c{};
    c.struct_size = sizeof c;
    CHECK(miyura_rig_session_config_default(&c) == MIYURA_RIG_OK);
    MiyuraRigSession* s = nullptr;
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_session_create(g.ctx.c, &c, &s, &e) == MIYURA_RIG_OK && s);
    return s;
}

MiyuraRigGround ground(double y, double margin, double nx = 0, double ny = 1, double nz = 0) {
    MiyuraRigGround gr{};
    gr.struct_size = sizeof gr;
    gr.flags = MIYURA_RIG_GROUND_FLAG_ENABLED;
    gr.point[1] = y;
    gr.normal[0] = nx;
    gr.normal[1] = ny;
    gr.normal[2] = nz;
    gr.margin = margin;
    return gr;
}

struct Run {
    std::vector<std::vector<float>> q;
    float min_y = 1e9f;
};

void run(const Rig& g, MiyuraRigSession* s, int n, Run& r) {
    MiyuraRigSessionInfo si{};
    si.struct_size = sizeof si;
    CHECK(miyura_rig_session_query_info(s, &si) == MIYURA_RIG_OK);
    for (int k = 0; k < n; ++k) {
        auto m = g.mats_at(k);
        MiyuraRigFrameInfo fi{};
        fi.struct_size = sizeof fi;
        fi.frame_index = k;
        fi.dt_seconds = 1.0f / 60.0f;
        fi.blend_weight = 1.0f;
        std::vector<float> q(size_t(si.output_bone_count) * 4);
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_session_step_online(s, m.data(), nullptr, &fi, q.data(), nullptr, nullptr, &e) == MIYURA_RIG_OK);
        r.q.push_back(q);
        for (const MiyuraVec3& p : s->core_out_pos) r.min_y = std::min(r.min_y, p.y);
    }
}
}  // namespace

TEST(ground_validation) {
    Rig g;
    MiyuraRigSession* s = session(g);
    MiyuraRigError e = new_err();
    MiyuraRigGround ok = ground(0.5, 0.012);
    CHECK(miyura_rig_session_set_ground(nullptr, &ok, &e) == MIYURA_RIG_ERR_NULL_POINTER);
    MiyuraRigGround bad = ok;
    bad.struct_size = 8;
    CHECK(miyura_rig_session_set_ground(s, &bad, &e) == MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);
    bad = ok;
    bad.flags = 2u;
    CHECK(miyura_rig_session_set_ground(s, &bad, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT && e.code == MIYURA_RIG_CODE_BAD_FLAGS);
    bad = ok;
    bad.point[0] = std::nan("");
    CHECK(miyura_rig_session_set_ground(s, &bad, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    bad = ok;
    bad.margin = -0.001;
    CHECK(miyura_rig_session_set_ground(s, &bad, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    bad = ground(0.5, 0.0, 1, 0, 0);  // 非水平
    CHECK(miyura_rig_session_set_ground(s, &bad, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT && e.code == MIYURA_RIG_CODE_BAD_COLLIDER);
    bad = ground(0.5, 0.0, 0, -1, 0);  // 朝下
    CHECK(miyura_rig_session_set_ground(s, &bad, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    bad = ok;
    bad.margin = std::numeric_limits<double>::infinity();
    CHECK(miyura_rig_session_set_ground(s, &bad, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT && e.code == MIYURA_RIG_CODE_NON_FINITE_INPUT);
    // 失败不改状态（get_ground 仍读回“关闭”）
    for (const auto& k : s->core_chain_ctls) CHECK(k.ground_rect.y_in == -1e6f && k.ground_rect.y_out == -1e6f);
    MiyuraRigGround rd{};
    rd.struct_size = sizeof rd;
    CHECK(miyura_rig_session_get_ground(s, &rd, &e) == MIYURA_RIG_OK && rd.flags == 0u && rd.margin == 0.0);
    CHECK(miyura_rig_session_get_ground(nullptr, &rd, &e) == MIYURA_RIG_ERR_NULL_POINTER);
    CHECK(miyura_rig_session_get_ground(s, nullptr, &e) == MIYURA_RIG_ERR_NULL_POINTER);
    rd.struct_size = 8;
    CHECK(miyura_rig_session_get_ground(s, &rd, &e) == MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);
    // 成功：每链 y = 0.5 + 0.012 - 根半径
    CHECK(miyura_rig_session_set_ground(s, &ok, &e) == MIYURA_RIG_OK);
    for (uint32_t c = 0; c < s->chain_count; ++c) {
        const float want = static_cast<float>(0.512 - static_cast<double>(s->chain_root_r[c]));
        CHECK(s->core_chain_ctls[c].ground_rect.y_in == want && s->core_chain_ctls[c].ground_rect.y_out == want);
    }
    // get_ground 读回宿主原值（较大的 struct_size 保留调用方的值）
    std::memset(&rd, 0xCD, sizeof rd);
    rd.struct_size = sizeof rd + 16u;
    CHECK(miyura_rig_session_get_ground(s, &rd, &e) == MIYURA_RIG_OK);
    CHECK(rd.struct_size == sizeof rd + 16u && rd.flags == MIYURA_RIG_GROUND_FLAG_ENABLED);
    CHECK(rd.point[0] == 0.0 && rd.point[1] == 0.5 && rd.point[2] == 0.0);
    CHECK(rd.normal[0] == 0.0 && rd.normal[1] == 1.0 && rd.normal[2] == 0.0 && rd.margin == 0.012);
    // 再次失败的设置不改已开启的地面
    bad = ground(0.9, 0.0, 1, 0, 0);
    CHECK(miyura_rig_session_set_ground(s, &bad, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    rd.struct_size = sizeof rd;
    CHECK(miyura_rig_session_get_ground(s, &rd, &e) == MIYURA_RIG_OK && rd.point[1] == 0.5);
    CHECK(s->core_chain_ctls[0].ground_rect.y_in == static_cast<float>(0.512 - static_cast<double>(s->chain_root_r[0])));
    // 关闭（NULL 与 flags == 0 等价）：恢复默认，get_ground 读回全 0
    CHECK(miyura_rig_session_set_ground(s, nullptr, &e) == MIYURA_RIG_OK);
    for (const auto& k : s->core_chain_ctls) CHECK(k.ground_rect.y_in == -1e6f && k.ground_rect.y_out == -1e6f);
    CHECK(miyura_rig_session_get_ground(s, &rd, &e) == MIYURA_RIG_OK && rd.flags == 0u && rd.point[1] == 0.0);
    CHECK(miyura_rig_session_set_ground(s, &ok, &e) == MIYURA_RIG_OK);
    MiyuraRigGround off{};
    off.struct_size = sizeof off;
    off.point[1] = 3.0;
    CHECK(miyura_rig_session_set_ground(s, &off, &e) == MIYURA_RIG_OK);
    for (const auto& k : s->core_chain_ctls) CHECK(k.ground_rect.y_in == -1e6f);
    CHECK(miyura_rig_session_get_ground(s, &rd, &e) == MIYURA_RIG_OK && rd.flags == 0u && rd.point[1] == 0.0);
    miyura_rig_session_destroy(s);
}

TEST(ground_off_is_bitwise_default_and_on_holds_nodes) {
    Rig g;
    MiyuraRigSession* a = session(g);
    MiyuraRigSession* b = session(g);
    MiyuraRigSession* c = session(g);
    MiyuraRigError e = new_err();
    MiyuraRigGround off{};
    off.struct_size = sizeof off;
    CHECK(miyura_rig_session_set_ground(b, &off, &e) == MIYURA_RIG_OK);  // flags 0 = 关闭
    const double gy = 0.45;
    MiyuraRigGround on = ground(gy, 0.0);
    CHECK(miyura_rig_session_set_ground(c, &on, &e) == MIYURA_RIG_OK);
    Run ra, rb, rc;
    run(g, a, 120, ra);
    run(g, b, 120, rb);
    run(g, c, 60, rc);
    CHECK(miyura_rig_session_update_params(c, g.ctx.c, &e) == MIYURA_RIG_OK);  // 热更新后地面保持
    for (uint32_t k = 0; k < c->chain_count; ++k)
        CHECK(c->core_chain_ctls[k].ground_rect.y_in == static_cast<float>(gy - static_cast<double>(c->chain_root_r[k])));
    {
        Run tail;
        tail.min_y = rc.min_y;
        // 接着步进 60 帧（帧号续上）
        MiyuraRigSessionInfo si{};
        si.struct_size = sizeof si;
        CHECK(miyura_rig_session_query_info(c, &si) == MIYURA_RIG_OK);
        for (int k = 60; k < 120; ++k) {
            auto m = g.mats_at(k);
            MiyuraRigFrameInfo fi{};
            fi.struct_size = sizeof fi;
            fi.frame_index = k;
            fi.dt_seconds = 1.0f / 60.0f;
            fi.blend_weight = 1.0f;
            std::vector<float> q(size_t(si.output_bone_count) * 4);
            CHECK(miyura_rig_session_step_online(c, m.data(), nullptr, &fi, q.data(), nullptr, nullptr, &e) == MIYURA_RIG_OK);
            for (const MiyuraVec3& p : c->core_out_pos) tail.min_y = std::min(tail.min_y, p.y);
        }
        rc.min_y = tail.min_y;
    }
    for (size_t k = 0; k < ra.q.size(); ++k) CHECK(std::memcmp(ra.q[k].data(), rb.q[k].data(), ra.q[k].size() * 4) == 0);
    CHECK(ra.min_y < static_cast<float>(gy));  // 无地面时确实下沉到地面高度以下
    CHECK(rc.min_y > ra.min_y + 0.05f);          // 有地面时被托住
    miyura_rig_session_destroy(a);
    miyura_rig_session_destroy(b);
    miyura_rig_session_destroy(c);
}

TFW_MAIN()
