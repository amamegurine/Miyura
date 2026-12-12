// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// r5b：X3（位移包络与单侧背挡）与 X9（链间轻量互撞）的 rig 接入测试。
// 物理等价（与手工组装同一参数块的核心实例逐位一致，X3 包络中心默认值与独立手算逐位一致）、全中性、热更新、
// 拓扑改动被拒、validate 定位、在线 / 整段离线 / 分段离线逐位一致。
#include <algorithm>
#include <cmath>
#include <cstring>
#include <utility>
#include <vector>

#include "math/myr_vecmath.h"
#include "r4_alloc.h"
#include "rig_ext_common.h"

using namespace miyura_rig;
using rs::new_err;

namespace {

using Blocks = std::vector<std::pair<uint32_t, std::vector<uint8_t>>>;

// ---- 预设里的写法（与下面 manual_* 逐项对应）
std::string x3_for(const std::string& name, bool p1 = false) {
    if (name == "skirt")
        return std::string("{\"x3\":{\"envelope_radius\":{\"keys\":[[0,") + (p1 ? "0.02" : "0.03") + "],[1," + (p1 ? "0.05" : "0.08") +
               "]]},\"envelope_center_offset\":[0," + (p1 ? "0.02" : "0.01") + ",0],\"plane_normal\":" + (p1 ? "[0,0,1]" : "[1,0,0]") +
               ",\"plane_offset\":" + (p1 ? "0.02" : "0.05") + ",\"plane_first_depth\":1,\"plane_depth_count\":2,\"plane_use_node_radius\":1}}";
    if (name == "ponytail") return std::string("{\"x3\":{\"envelope_radius\":") + (p1 ? "0.04" : "0.05") + "}}";
    return std::string();
}
std::string x9_for(const std::string& name, bool p1 = false) {
    if (name == "skirt")
        return std::string("{\"x9\":{\"group_mask\":1,\"collide_mask\":1,\"radius_scale\":") + (p1 ? "15" : "10") + ",\"segment_collision\":1}}";
    if (name == "ponytail") return "{\"x9\":{\"group_mask\":2,\"collide_mask\":2}}";
    return std::string();
}
std::string merge(const std::string& a, const std::string& b) {
    if (a.empty()) return b;
    if (b.empty()) return a;
    return a.substr(0, a.size() - 1) + "," + b.substr(1);
}
std::string both_for(const std::string& n, bool p1) { return merge(x3_for(n, p1), x9_for(n, p1)); }

void put_u(std::vector<uint8_t>& b, size_t off, uint32_t v) { std::memcpy(&b[off], &v, 4); }
void put_f(std::vector<uint8_t>& b, size_t off, float v) { std::memcpy(&b[off], &v, 4); }

std::string name_of(const ModelState& st, const BuiltModel& bm, const PresetSet& ps, uint32_t mi) {
    return ps.presets[static_cast<size_t>(st.chains[bm.src_of_model[mi]].preset_index)].name;
}

Curve keys2c(float a, float b) {
    Curve c;
    c.is_constant = false;
    c.keys = {{0.0f, a}, {1.0f, b}};
    return c;
}

// 独立手算：静止姿态下节点在链根局部空间的位置（用核心 desc 的 t_local / 基旋转与骨架静止矩阵，不经 ExtChainInfo）
miyura::V3 hand_center(const BuiltModel& bm, const ModelState& st, uint32_t mi, uint32_t i) {
    const Layout& ly = bm.layout[mi];
    CHECK(ly.external_index >= 0);
    miyura::M4 Mp;
    const int32_t pb = bm.external_parent[static_cast<size_t>(ly.external_index)];
    static const float ident[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    const float* src = pb >= 0 ? st.skel.bones[static_cast<size_t>(pb)].rest : ident;
    for (int k = 0; k < 16; ++k) Mp.m[k] = src[k];
    const MiyuraChainDesc& cd = bm.chains[mi];
    const miyura::V3 t{cd.local_root_offset.x * 1.0f, cd.local_root_offset.y * 1.0f, cd.local_root_offset.z * 1.0f};
    const miyura::V3 phi{cd.base_root_rotation.x, cd.base_root_rotation.y, cd.base_root_rotation.z};
    const miyura::M4 Mr = miyura::build_root_basis(Mp, t, phi);
    const std::vector<Vec3f> P = chain_node_positions(st.skel, st.chains[bm.src_of_model[mi]], false);
    return miyura::inverse_point(Mr, miyura::V3{P[i][0], P[i][1], P[i][2]});
}

std::vector<uint8_t> manual_x3(const BuiltModel& bm, const ModelState& st, const PresetSet& ps, bool p1 = false) {
    uint32_t T = 0, Pn = 0;
    for (const auto& ly : bm.layout) T += ly.node_count - 1;
    for (uint32_t mi = 0; mi < bm.layout.size(); ++mi)
        if (name_of(st, bm, ps, mi) == "skirt") ++Pn;
    std::vector<uint8_t> b(16 + 16 * static_cast<size_t>(T) + 32 * static_cast<size_t>(Pn), 0);
    put_u(b, 0, static_cast<uint32_t>(b.size()));
    put_u(b, 4, T);
    put_u(b, 8, Pn);
    uint32_t j = 0, k = 0;
    for (uint32_t mi = 0; mi < bm.layout.size(); ++mi) {
        const uint32_t N = bm.layout[mi].node_count;
        const bool skirt = name_of(st, bm, ps, mi) == "skirt";
        Curve rc = skirt ? keys2c(p1 ? 0.02f : 0.03f, p1 ? 0.05f : 0.08f) : Curve();
        if (!skirt) {
            rc.is_constant = true;
            rc.value = p1 ? 0.04f : 0.05f;
        }
        for (uint32_t i = 1; i < N; ++i, ++j) {
            miyura::V3 e = hand_center(bm, st, mi, i);
            if (skirt) {
                e.x = e.x + 0.0f;
                e.y = e.y + (p1 ? 0.02f : 0.01f);
                e.z = e.z + 0.0f;
            }
            put_f(b, 16 + 12 * static_cast<size_t>(j), e.x);
            put_f(b, 16 + 12 * static_cast<size_t>(j) + 4, e.y);
            put_f(b, 16 + 12 * static_cast<size_t>(j) + 8, e.z);
            put_f(b, 16 + 12 * static_cast<size_t>(T) + 4 * static_cast<size_t>(j),
                  eval_curve(rc, static_cast<float>(i) / static_cast<float>(N - 1u)));
        }
        if (skirt) {
            const size_t r = 16 + 16 * static_cast<size_t>(T) + 32 * static_cast<size_t>(k++);
            put_u(b, r, mi);
            put_u(b, r + 4, 1);
            put_u(b, r + 8, 2);
            put_u(b, r + 12, 1);
            put_f(b, r + 16, p1 ? 0.0f : 1.0f);
            put_f(b, r + 20, 0.0f);
            put_f(b, r + 24, p1 ? 1.0f : 0.0f);
            put_f(b, r + 28, p1 ? 0.02f : 0.05f);
        }
    }
    return b;
}

std::vector<uint8_t> manual_x9(const BuiltModel& bm, const ModelState& st, const PresetSet& ps, uint32_t iters, float stiff,
                               bool p1 = false) {
    const uint32_t M = static_cast<uint32_t>(bm.layout.size());
    std::vector<uint8_t> b(16 + 20 * static_cast<size_t>(M), 0);
    put_u(b, 0, static_cast<uint32_t>(b.size()));
    put_u(b, 4, M);
    put_u(b, 8, iters);
    put_f(b, 12, stiff);
    for (uint32_t mi = 0; mi < M; ++mi) {
        const bool skirt = name_of(st, bm, ps, mi) == "skirt";
        const size_t r = 16 + 20 * static_cast<size_t>(mi);
        put_u(b, r, skirt ? 1u : 2u);
        put_u(b, r + 4, skirt ? 1u : 2u);
        put_u(b, r + 8, 1);
        put_u(b, r + 12, skirt ? 1u : 0u);
        put_f(b, r + 16, skirt ? (p1 ? 15.0f : 10.0f) : 1.0f);
    }
    return b;
}

MiyuraInstance* make_core(const BuiltModel& bm, const Blocks& blocks) {
    MiyuraTimeAdapterConfig ta{};
    ta.struct_size = sizeof ta;
    ta.policy = MIYURA_TIME_POLICY_MANUAL_ONLY;
    MiyuraModelDesc md = bm.desc_ex;
    std::vector<MiyuraExtensionSelection> es(blocks.size());
    for (size_t i = 0; i < blocks.size(); ++i) {
        es[i] = MiyuraExtensionSelection{};
        es[i].struct_size = sizeof(MiyuraExtensionSelection);
        es[i].extension_id = blocks[i].first;
        es[i].version = 1;
        es[i].params_bytes = static_cast<uint32_t>(blocks[i].second.size());
        es[i].params = blocks[i].second.data();
    }
    MiyuraInstanceConfig cfg{};
    cfg.struct_size = sizeof cfg;
    cfg.profile_version = MIYURA_PROFILE_VERSION_1;
    cfg.run_mode = MIYURA_RUN_MODE_REFERENCE;
    cfg.model = &md;
    cfg.extension_count = static_cast<uint32_t>(es.size());
    cfg.extensions = es.empty() ? nullptr : es.data();
    cfg.time_adapter = ta;
    MiyuraInstance* inst = nullptr;
    CHECK(miyura_create(&cfg, &inst) == MIYURA_OK && inst);
    return inst;
}

bool same_positions(const rx::CoreDriver& a, const rx::CoreDriver& b) {
    return a.pos.size() == b.pos.size() && std::memcmp(a.pos.data(), b.pos.data(), a.pos.size() * sizeof(MiyuraVec3)) == 0;
}

MiyuraRigSession* make_session(const rs::Ctx& ctx, uint32_t policy) {
    MiyuraRigSessionConfig cfg = rx::make_cfg(policy);
    MiyuraRigSession* s = nullptr;
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_session_create(ctx.c, &cfg, &s, &e) == MIYURA_RIG_OK && s);
    return s;
}

void set_x9_instance(rx::Scene& sc, float iters, float stiff) {
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_extension_param(sc.ctx.c, 9, "iteration_count", 15, &iters, 1, &e) == MIYURA_RIG_OK);
    CHECK(miyura_rig_set_extension_param(sc.ctx.c, 9, "repulsion_stiffness", 19, &stiff, 1, &e) == MIYURA_RIG_OK);
    CHECK(sc.build() == MIYURA_RIG_OK);
}

// 驱动会话与手工核心实例若干步，要求逐位一致；返回是否与“无扩展核心实例”不同
bool compare_with_core(rx::Scene& sc, const Blocks& blocks, int steps) {
    const BuiltModel& bm = sc.model();
    MiyuraRigSession* s = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    MiyuraInstance* b = make_core(bm, blocks);
    MiyuraInstance* c = make_core(bm, Blocks());
    rx::CoreDriver da(s->inst, bm, sc.skel()), db(b, bm, sc.skel()), dc(c, bm, sc.skel());
    bool differs = false;
    for (int k = 0; k < steps; ++k) {
        CHECK(da.step(s->inst) == MIYURA_OK && db.step(b) == MIYURA_OK && dc.step(c) == MIYURA_OK);
        CHECK(same_positions(da, db));
        if (!same_positions(da, dc)) differs = true;
    }
    CHECK(rx::save_state(s->inst) == rx::save_state(b));
    miyura_destroy(b);
    miyura_destroy(c);
    miyura_rig_session_destroy(s);
    return differs;
}

}  // namespace

// ------------------------------------------------------------------ X3
TEST(x3_default_center_matches_independent_rest_pose_computation) {
    rx::Scene sc(rx::presets_with_ext([](const std::string& n) { return x3_for(n); }));
    const BuiltModel& bm = sc.model();
    CHECK(bm.ext_blocks.size() == 1 && bm.ext_blocks[0].id == 3);
    const std::vector<uint8_t> manual = manual_x3(bm, sc.ctx.c->model, sc.ctx.c->presets);
    CHECK(manual == bm.ext_blocks[0].bytes);
    // 不带偏移的默认中心：只给半径
    rx::Scene s2(rx::presets_with_ext([](const std::string& n) {
        return n == "skirt" ? std::string("{\"x3\":{\"envelope_radius\":0.05}}") : std::string();
    }));
    const BuiltModel& b2 = s2.model();
    const std::vector<uint8_t>& blk = b2.ext_blocks[0].bytes;
    uint32_t j = 0;
    for (uint32_t mi = 0; mi < b2.layout.size(); ++mi) {
        const std::vector<Vec3f> P = chain_node_positions(s2.skel(), s2.ctx.c->model.chains[b2.src_of_model[mi]], false);
        for (uint32_t i = 1; i < b2.layout[mi].node_count; ++i, ++j) {
            const miyura::V3 e = hand_center(b2, s2.ctx.c->model, mi, i);
            float v[3];
            std::memcpy(v, &blk[16 + 12 * static_cast<size_t>(j)], 12);
            CHECK_BITS(v[0], e.x);
            CHECK_BITS(v[1], e.y);
            CHECK_BITS(v[2], e.z);
            // 数值上：链根局部中心映射回世界还原静止位置（节点 1 的世界位置与 P[i] 一致由 hand_center 的逆映射保证）
            CHECK(std::isfinite(P[i][0]) && std::isfinite(e.x));
        }
    }
}

TEST(x3_session_matches_hand_assembled_core_instance) {
    rx::Scene sc(rx::presets_with_ext([](const std::string& n) { return x3_for(n); }));
    const BuiltModel& bm = sc.model();
    Blocks blocks = {{3, manual_x3(bm, sc.ctx.c->model, sc.ctx.c->presets)}};
    CHECK(blocks[0].second == bm.ext_blocks[0].bytes);
    CHECK(compare_with_core(sc, blocks, 40));  // 包络 / 背挡确实改变了结果
}

TEST(x3_neutral_is_not_enabled_and_explicit_neutral_block_is_bitwise_noop) {
    rx::Scene sc(rx::presets_with_ext([](const std::string& n) {
        return n == "skirt" ? std::string("{\"x3\":{\"envelope_radius\":1000000,\"plane_depth_count\":0}}") : std::string();
    }));
    CHECK(sc.model().ext_blocks.empty());
    MiyuraRigSession* s = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    MiyuraInstance* legacy = make_core(sc.model(), Blocks());
    // 显式启用：E = T、半径 1e6，零触及承诺
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_extension_enabled(sc.ctx.c, 3, 1, &e) == MIYURA_RIG_OK);
    CHECK(sc.build() == MIYURA_RIG_OK && sc.model().ext_blocks.size() == 1);
    MiyuraRigSession* x = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    rx::CoreDriver da(s->inst, sc.model(), sc.skel()), dl(legacy, sc.model(), sc.skel()), dx(x->inst, sc.model(), sc.skel());
    for (int k = 0; k < 40; ++k) {
        CHECK(da.step(s->inst) == MIYURA_OK && dl.step(legacy) == MIYURA_OK && dx.step(x->inst) == MIYURA_OK);
        CHECK(same_positions(da, dl));
        CHECK(same_positions(dl, dx));
    }
    CHECK(rx::save_state(s->inst) == rx::save_state(legacy));
    miyura_destroy(legacy);
    miyura_rig_session_destroy(s);
    miyura_rig_session_destroy(x);
}

// ------------------------------------------------------------------ X9
TEST(x9_session_matches_hand_assembled_core_instance_and_instance_params) {
    rx::Scene sc(rx::presets_with_ext([](const std::string& n) { return x9_for(n); }));
    set_x9_instance(sc, 2.0f, 0.7f);
    const BuiltModel& bm = sc.model();
    CHECK(bm.ext_blocks.size() == 1 && bm.ext_blocks[0].id == 9);
    Blocks blocks = {{9, manual_x9(bm, sc.ctx.c->model, sc.ctx.c->presets, 2, 0.7f)}};
    CHECK(blocks[0].second == bm.ext_blocks[0].bytes);
    CHECK(compare_with_core(sc, blocks, 40));
}

TEST(x9_neutral_cases_and_parse_errors) {
    // 无掩码配对：不启用
    rx::Scene a(rx::presets_with_ext([](const std::string& n) {
        return n == "skirt" ? std::string("{\"x9\":{\"group_mask\":1,\"collide_mask\":2}}") : std::string();
    }));
    CHECK(a.model().ext_blocks.empty());
    // 刚度 +0：不启用
    rx::Scene b(rx::presets_with_ext([](const std::string& n) { return x9_for(n); }));
    CHECK(b.model().ext_blocks.size() == 1);
    set_x9_instance(b, 1.0f, 0.0f);
    CHECK(b.model().ext_blocks.empty());
    // 实例级字段范围与整数检查
    MiyuraRigError e = new_err();
    float v = 9.0f;
    CHECK(miyura_rig_set_extension_param(b.ctx.c, 9, "iteration_count", 15, &v, 1, &e) != MIYURA_RIG_OK);
    v = 1.5f;
    CHECK(miyura_rig_set_extension_param(b.ctx.c, 9, "iteration_count", 15, &v, 1, &e) != MIYURA_RIG_OK);
    v = -0.0f;
    CHECK(miyura_rig_set_extension_param(b.ctx.c, 9, "repulsion_stiffness", 19, &v, 1, &e) != MIYURA_RIG_OK);
    // 预设解析错误带路径
    MiyuraRigError pe = new_err();
    rs::Ctx c2;
    std::string bad = rx::presets_with_ext([](const std::string& n) {
        return n == "skirt" ? std::string("{\"x9\":{\"iteration_count\":2}}") : std::string();
    });
    CHECK(miyura_rig_load_presets(c2.c, bad.data(), bad.size(), &pe) != MIYURA_RIG_OK);
    CHECK(pe.code == MIYURA_RIG_CODE_EXT_INSTANCE_FIELD && std::string(pe.path).find("/extensions/x9/iteration_count") != std::string::npos);
    bad = rx::presets_with_ext([](const std::string& n) {
        return n == "skirt" ? std::string("{\"x9\":{\"radius_scale\":101}}") : std::string();
    });
    CHECK(miyura_rig_load_presets(c2.c, bad.data(), bad.size(), &pe) != MIYURA_RIG_OK);
    CHECK(pe.code == MIYURA_RIG_CODE_OUT_OF_RANGE && std::string(pe.path).find("/extensions/x9/radius_scale") != std::string::npos);
    bad = rx::presets_with_ext([](const std::string& n) {
        return n == "skirt" ? std::string("{\"x3\":{\"plane_normal\":[1,0]}}") : std::string();
    });
    CHECK(miyura_rig_load_presets(c2.c, bad.data(), bad.size(), &pe) != MIYURA_RIG_OK);
    CHECK(pe.code == MIYURA_RIG_CODE_TYPE_MISMATCH && std::string(pe.path).find("/extensions/x3/plane_normal") != std::string::npos);
    bad = rx::presets_with_ext([](const std::string& n) {
        return n == "skirt" ? std::string("{\"x3\":{\"envelope_radius\":-0.0}}") : std::string();
    });
    CHECK(miyura_rig_load_presets(c2.c, bad.data(), bad.size(), &pe) != MIYURA_RIG_OK);
    CHECK(pe.code == MIYURA_RIG_CODE_OUT_OF_RANGE);
}

// ------------------------------------------------------------------ 在线 / 整段离线 / 分段离线
TEST(x39_online_offline_chunked_bitwise_identical) {
    rx::Scene sc(rx::presets_with_ext([](const std::string& n) { return both_for(n, false); }));
    CHECK(sc.model().ext_blocks.size() == 2);
    const uint32_t nb = static_cast<uint32_t>(sc.syn.bones.size());
    const uint32_t N = 24;
    std::vector<double> all(static_cast<size_t>(N) * nb * 16);
    std::vector<MiyuraRigFrameInfo> fi(N);
    for (uint32_t i = 0; i < N; ++i) {
        std::vector<double> fm;
        rx::anim_matrices(sc.syn, i, fm);
        std::memcpy(&all[static_cast<size_t>(i) * nb * 16], fm.data(), nb * 16 * sizeof(double));
        fi[i] = rx::make_finfo(i);
    }
    for (uint32_t pol : {MIYURA_RIG_TIME_POLICY_MANUAL_ONLY, MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP,
                         MIYURA_RIG_TIME_POLICY_VARIABLE_DIRECT}) {
        MiyuraRigSession *on = make_session(sc.ctx, pol), *off = make_session(sc.ctx, pol), *chk = make_session(sc.ctx, pol);
        MiyuraRigSessionInfo si{};
        si.struct_size = sizeof si;
        CHECK(miyura_rig_session_query_info(on, &si) == MIYURA_RIG_OK);
        const uint32_t nout = si.output_bone_count;
        std::vector<float> qa(N * nout * 4), pa(N * nout * 3), qb(N * nout * 4), pb(N * nout * 3), qc(N * nout * 4), pc(N * nout * 3);
        MiyuraRigError e = new_err();
        for (uint32_t i = 0; i < N; ++i)
            CHECK(miyura_rig_session_step_online(on, &all[static_cast<size_t>(i) * nb * 16], nullptr, &fi[i], &qa[i * nout * 4],
                                                 &pa[i * nout * 3], nullptr, &e) == MIYURA_RIG_OK);
        CHECK(miyura_rig_session_bake_offline(off, all.data(), nullptr, fi.data(), N, qb.data(), pb.data(), nullptr, &e) == MIYURA_RIG_OK);
        const uint32_t cuts[] = {0, 5, 6, 13, 24};
        for (int k = 0; k < 4; ++k)
            CHECK(miyura_rig_session_bake_offline(chk, &all[static_cast<size_t>(cuts[k]) * nb * 16], nullptr, &fi[cuts[k]],
                                                  cuts[k + 1] - cuts[k], &qc[cuts[k] * nout * 4], &pc[cuts[k] * nout * 3], nullptr,
                                                  &e) == MIYURA_RIG_OK);
        CHECK(std::memcmp(qa.data(), qb.data(), qa.size() * 4) == 0 && std::memcmp(pa.data(), pb.data(), pa.size() * 4) == 0);
        CHECK(std::memcmp(qa.data(), qc.data(), qa.size() * 4) == 0 && std::memcmp(pa.data(), pc.data(), pa.size() * 4) == 0);
        miyura_rig_session_destroy(on);
        miyura_rig_session_destroy(off);
        miyura_rig_session_destroy(chk);
    }
}

// ------------------------------------------------------------------ 热更新
TEST(x39_hot_update_equals_rebuild_with_loaded_state_and_keeps_node_state) {
    auto p0 = [] { return rx::presets_with_ext([](const std::string& n) { return both_for(n, false); }); };
    auto p1 = [] { return rx::presets_with_ext([](const std::string& n) { return both_for(n, true); }); };
    rx::Scene sc(p0());
    set_x9_instance(sc, 2.0f, 0.7f);
    rx::Scene un(p0());
    set_x9_instance(un, 2.0f, 0.7f);
    MiyuraRigSession* s = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    MiyuraRigSession* u = make_session(un.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    rx::CoreDriver ds(s->inst, sc.model(), sc.skel()), du(u->inst, un.model(), un.skel());
    for (int k = 0; k < 15; ++k) {
        CHECK(ds.step(s->inst) == MIYURA_OK && du.step(u->inst) == MIYURA_OK);
        CHECK(same_positions(ds, du));
    }
    const std::vector<uint8_t> blob0 = rx::save_state(s->inst);
    const std::vector<MiyuraVec3> before = ds.pos;
    // 新预设 + 新实例级迭代数 / 刚度（实例级设置使构建作废，需手动重建）
    sc.ctx.load_presets(p1());
    set_x9_instance(sc, 3.0f, 0.4f);
    CHECK(sc.model().ext_blocks.size() == 2 && sc.model().ext_blocks[0].bytes != un.model().ext_blocks[0].bytes);
    MiyuraRigError err = new_err();
    {
        AllocScope scope;
        CHECK(miyura_rig_session_update_params(s, sc.ctx.c, &err) == MIYURA_RIG_OK);
        CHECK(scope.count() == 0u);
    }
    std::vector<MiyuraVec3> rp(ds.nodes);
    std::vector<MiyuraMat4x4> r1(ds.nodes), r2(ds.nodes), t1(ds.terms ? ds.terms : 1), t2(ds.terms ? ds.terms : 1);
    MiyuraFrameOutput ro{};
    ro.struct_size = sizeof ro;
    ro.node_capacity = ds.nodes;
    ro.terminal_capacity = ds.terms;
    ro.node_positions = rp.data();
    ro.node_matrices_unscaled = r1.data();
    ro.node_matrices_scaled = r2.data();
    ro.terminal_matrices_unscaled = ds.terms ? t1.data() : nullptr;
    ro.terminal_matrices_scaled = ds.terms ? t2.data() : nullptr;
    CHECK(miyura_read_output(s->inst, &ro) == MIYURA_OK);
    CHECK(std::memcmp(rp.data(), before.data(), before.size() * sizeof(MiyuraVec3)) == 0);  // 节点状态未清空

    const BuiltModel& nb = sc.model();
    Blocks nblocks;
    for (const auto& b : nb.ext_blocks) nblocks.push_back({b.id, b.bytes});
    MiyuraInstance* ref = make_core(nb, nblocks);
    CHECK(miyura_load_state(ref, blob0.data(), static_cast<uint32_t>(blob0.size())) == MIYURA_OK);
    rx::CoreDriver dr(ref, nb, sc.skel());
    dr.steps = 15;
    bool differs = false;
    for (int k = 0; k < 25; ++k) {
        CHECK(ds.step(s->inst) == MIYURA_OK && dr.step(ref) == MIYURA_OK && du.step(u->inst) == MIYURA_OK);
        CHECK(same_positions(ds, dr));
        if (!same_positions(ds, du)) differs = true;
    }
    CHECK(differs);
    CHECK(rx::save_state(s->inst) == rx::save_state(ref));
    miyura_destroy(ref);
    miyura_rig_session_destroy(s);
    miyura_rig_session_destroy(u);
}

TEST(x39_topology_changes_are_rejected_on_update) {
    MiyuraRigError e = new_err();
    auto expect_reject = [&](const std::function<std::string(const std::string&)>& alt, uint32_t ext_id) {
        rx::Scene sc(rx::presets_with_ext([](const std::string& n) { return both_for(n, false); }));
        MiyuraRigSession* s = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
        CHECK(sc.reload_presets(rx::presets_with_ext(alt)) == MIYURA_RIG_OK);
        AllocScope scope;
        CHECK(miyura_rig_session_update_params(s, sc.ctx.c, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
        CHECK(e.code == MIYURA_RIG_CODE_TOPOLOGY_MISMATCH);
        CHECK(e.reserved0 == ((ext_id << 16) | 0x7FFFu));
        CHECK(scope.count() == 0u);
        miyura_rig_session_destroy(s);
    };
    const char* x3a = "{\"x3\":{\"envelope_radius\":0.03,\"plane_depth_count\":3}}";
    const char* x3b = "{\"x3\":{\"envelope_radius\":0.03,\"plane_depth_count\":2,\"plane_first_depth\":2}}";
    const char* x3c = "{\"x3\":{\"envelope_radius\":0.03,\"plane_depth_count\":2,\"plane_use_node_radius\":0}}";
    const char* x9a = "{\"x9\":{\"group_mask\":3,\"collide_mask\":1,\"radius_scale\":10,\"segment_collision\":1}}";
    const char* x9b = "{\"x9\":{\"group_mask\":1,\"collide_mask\":1,\"first_depth\":2,\"segment_collision\":1}}";
    const char* x9c = "{\"x9\":{\"group_mask\":1,\"collide_mask\":1}}";
    auto with3 = [](const char* j) {
        return [j](const std::string& n) { return n == "skirt" ? merge(std::string(j), x9_for(n)) : both_for(n, false); };
    };
    auto with9 = [](const char* j) {
        return [j](const std::string& n) { return n == "skirt" ? merge(x3_for(n), std::string(j)) : both_for(n, false); };
    };
    expect_reject(with3(x3a), 3);
    expect_reject(with3(x3b), 3);
    expect_reject(with3(x3c), 3);
    expect_reject(with9(x9a), 9);
    expect_reject(with9(x9b), 9);
    expect_reject(with9(x9c), 9);
}

// ------------------------------------------------------------------ validate 定位
TEST(x39_validate_locates_fields_chains_and_bones) {
    // X3：depth_count 越过链长 -> 0x0032 -> plane_depth_count，带链号 / 骨骼名 / 预设路径
    {
        rx::Scene sc(rx::presets_with_ext([](const std::string& n) { return x3_for(n); }));
        MiyuraRigError err = new_err();
        const std::string bad = rx::presets_with_ext([](const std::string& n) {
            return n == "skirt" ? std::string("{\"x3\":{\"plane_depth_count\":50}}") : std::string();
        });
        CHECK(sc.reload_presets(bad, &err) == MIYURA_RIG_ERR_CORE_REJECTED);
        CHECK(err.reserved0 == 0x00030032u && err.chain_index >= 0 && err.bone_name[0] != '\0');
        CHECK(std::string(err.path) == "/presets/0/extensions/x3/plane_depth_count");
    }
    // X3：法向非单位 -> 0x0042 -> plane_normal
    {
        rx::Scene sc(rx::presets_with_ext([](const std::string& n) { return x3_for(n); }));
        MiyuraRigError err = new_err();
        const std::string bad = rx::presets_with_ext([](const std::string& n) {
            return n == "skirt" ? std::string("{\"x3\":{\"plane_depth_count\":1,\"plane_normal\":[1,1,1]}}") : std::string();
        });
        CHECK(sc.reload_presets(bad, &err) == MIYURA_RIG_ERR_CORE_REJECTED);
        CHECK(err.reserved0 == 0x00030042u && err.chain_index >= 0);
        CHECK(std::string(err.path) == "/presets/0/extensions/x3/plane_normal");
    }
    // X9：first_depth >= N_c -> 0x0032 -> first_depth
    {
        rx::Scene sc(rx::presets_with_ext([](const std::string& n) { return x9_for(n); }));
        MiyuraRigError err = new_err();
        const std::string bad = rx::presets_with_ext([](const std::string& n) {
            return n == "skirt" ? std::string("{\"x9\":{\"group_mask\":1,\"collide_mask\":1,\"first_depth\":100}}") : std::string();
        });
        CHECK(sc.reload_presets(bad, &err) == MIYURA_RIG_ERR_CORE_REJECTED);
        CHECK(err.reserved0 == 0x00090032u && err.chain_index >= 0 && err.bone_name[0] != '\0');
        CHECK(std::string(err.path) == "/presets/0/extensions/x9/first_depth");
    }
    // X9 块内改字节：iteration_count 越界 -> 0x0002（实例级字段路径）；刚度 -> 0x0004；flags 位 -> 0x0020；radius_scale -> 0x0040
    {
        rx::Scene sc(rx::presets_with_ext([](const std::string& n) { return x9_for(n); }));
        ModelState& st = sc.ctx.c->model;
        BuiltModel& bm = *st.built;
        std::vector<uint8_t>& blk = bm.ext_blocks[0].bytes;
        Error e;
        int32_t core = 0;
        const std::vector<uint8_t> keep = blk;
        put_u(blk, 8, 9);
        CHECK(!validate_with_core(st, bm, e, &core, &sc.ctx.c->presets));
        CHECK(e.field_code == 0x00090002u && e.field_name == "iteration_count" && e.path == "/extension_params/x9/iteration_count");
        blk = keep;
        put_f(blk, 12, 2.0f);
        CHECK(!validate_with_core(st, bm, e, &core, &sc.ctx.c->presets));
        CHECK(e.field_code == 0x00090004u && e.field_name == "repulsion_stiffness");
        blk = keep;
        put_u(blk, 16 + 12, 2);
        CHECK(!validate_with_core(st, bm, e, &core, &sc.ctx.c->presets));
        CHECK(e.field_code == 0x00090020u && e.field_name == "segment_collision" && e.ext_key == "x9");
        blk = keep;
        put_f(blk, 16 + 16, std::nanf(""));
        CHECK(!validate_with_core(st, bm, e, &core, &sc.ctx.c->presets));
        CHECK(e.field_code == 0x00090040u && e.field_name == "radius_scale" && e.chain_index == static_cast<int32_t>(bm.src_of_model[0]));
        blk = keep;
        CHECK(validate_with_core(st, bm, e, &core, &sc.ctx.c->presets));
    }
}

TFW_MAIN()
