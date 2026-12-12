// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// X1 端到端。物理等价（与手工组装同一参数块的核心实例逐位一致）、全中性与旧行为逐字节一致、
// 在线 / 整段离线 / 分段离线逐位一致、真实参数热更新（与“重建实例 + 载入快照”逐位一致、状态不清空、零堆分配）、
// 拓扑改动与核心拒收的映射。
#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <vector>

#include "r4_alloc.h"
#include "rig_ext_common.h"

using namespace miyura_rig;
using rs::new_err;

namespace {

// 预设里 X1 的写法（与下面 manual_block 里的曲线逐项对应）
std::string x1_json_for(const std::string& name) {
    if (name == "skirt")
        return "{\"x1\":" + rx::x1_obj("{\"keys\":[[0,1],[1,3]]}", "0.8", "{\"keys\":[[0,1],[1,0.2]]}") + "}";
    if (name == "ponytail") return "{\"x1\":" + rx::x1_obj("", "", "0.3") + "}";
    return std::string();
}

struct CurveOpt {
    bool has = false;
    Curve c;
};
CurveOpt konst(float v) {
    CurveOpt o;
    o.has = true;
    o.c.is_constant = true;
    o.c.value = v;
    return o;
}
CurveOpt keys2(float a, float b) {
    CurveOpt o;
    o.has = true;
    o.c.is_constant = false;
    o.c.keys = {{0.0f, a}, {1.0f, b}};
    return o;
}

// 手工组装 X1 参数块（不经注册表）：按预设名取三条曲线，按 i/(N-1) 采样
std::vector<uint8_t> manual_block(const BuiltModel& bm, const ModelState& st, const PresetSet& ps) {
    uint32_t T = 0;
    for (const auto& ly : bm.layout) T += ly.node_count - 1;
    std::vector<uint8_t> b(16 + 12 * static_cast<size_t>(T));
    const uint32_t hdr[4] = {static_cast<uint32_t>(b.size()), T, T, T};
    std::memcpy(b.data(), hdr, 16);
    for (uint32_t f = 0; f < 3; ++f) {
        uint32_t j = 0;
        for (uint32_t mi = 0; mi < bm.layout.size(); ++mi) {
            const uint32_t N = bm.layout[mi].node_count;
            const std::string& name = ps.presets[static_cast<size_t>(st.chains[bm.src_of_model[mi]].preset_index)].name;
            CurveOpt cv[3];
            if (name == "skirt") {
                cv[0] = keys2(1.0f, 3.0f);
                cv[1] = konst(0.8f);
                cv[2] = keys2(1.0f, 0.2f);
            } else if (name == "ponytail") {
                cv[2] = konst(0.3f);
            }
            for (uint32_t i = 1; i < N; ++i, ++j) {
                float v = 1.0f;
                if (cv[f].has) v = eval_curve(cv[f].c, static_cast<float>(i) / static_cast<float>(N - 1u));
                std::memcpy(&b[16 + 4 * (static_cast<size_t>(f) * T + j)], &v, 4);
            }
        }
    }
    return b;
}

MiyuraInstance* make_core(const BuiltModel& bm, const std::vector<uint8_t>* block) {
    MiyuraTimeAdapterConfig ta{};
    ta.struct_size = sizeof ta;
    ta.policy = MIYURA_TIME_POLICY_MANUAL_ONLY;
    MiyuraModelDesc md = bm.desc_ex;
    MiyuraExtensionSelection es{};
    es.struct_size = sizeof es;
    es.extension_id = 1;
    es.version = 1;
    if (block) {
        es.params_bytes = static_cast<uint32_t>(block->size());
        es.params = block->data();
    }
    MiyuraInstanceConfig cfg{};
    cfg.struct_size = sizeof cfg;
    cfg.profile_version = MIYURA_PROFILE_VERSION_1;
    cfg.run_mode = MIYURA_RUN_MODE_REFERENCE;
    cfg.model = &md;
    cfg.extension_count = block ? 1u : 0u;
    cfg.extensions = block ? &es : nullptr;
    cfg.time_adapter = ta;
    MiyuraInstance* inst = nullptr;
    CHECK(miyura_create(&cfg, &inst) == MIYURA_OK && inst);
    return inst;
}

bool same_positions(const rx::CoreDriver& a, const rx::CoreDriver& b) {
    return a.pos.size() == b.pos.size() &&
           std::memcmp(a.pos.data(), b.pos.data(), a.pos.size() * sizeof(MiyuraVec3)) == 0;
}

MiyuraRigSession* make_session(const rs::Ctx& ctx, uint32_t policy, MiyuraRigError* err = nullptr) {
    MiyuraRigSessionConfig cfg = rx::make_cfg(policy);
    MiyuraRigSession* s = nullptr;
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_session_create(ctx.c, &cfg, &s, err ? err : &e) == MIYURA_RIG_OK && s);
    return s;
}

}  // namespace

// ------------------------------------------------------------------ 与手工组装参数块的核心实例逐位一致
TEST(x1_session_matches_hand_assembled_core_instance) {
    rx::Scene sc(rx::presets_with_ext(x1_json_for));
    const BuiltModel& bm = sc.model();
    CHECK(bm.ext_blocks.size() == 1);
    const std::vector<uint8_t> blk = manual_block(bm, sc.ctx.c->model, sc.ctx.c->presets);
    CHECK(blk == bm.ext_blocks[0].bytes);  // 注册表组装的块与独立手工计算逐字节相同

    MiyuraRigSession* s = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    size_t need = 0;
    uint32_t ids[2] = {};
    CHECK(miyura_rig_session_get_extensions(s, ids, 2, &need) == MIYURA_RIG_OK && need == 1 && ids[0] == 1);
    CHECK(s->collision_bone_count == bm.collision_bones.size());

    MiyuraInstance* b = make_core(bm, &blk);
    MiyuraInstance* c = make_core(bm, nullptr);  // 没有 X1 的对照
    rx::CoreDriver da(s->inst, bm, sc.skel()), db(b, bm, sc.skel()), dc(c, bm, sc.skel());
    bool differs_from_plain = false;
    for (int k = 0; k < 40; ++k) {
        CHECK(da.step(s->inst) == MIYURA_OK && db.step(b) == MIYURA_OK && dc.step(c) == MIYURA_OK);
        CHECK(same_positions(da, db));
        if (!same_positions(da, dc)) differs_from_plain = true;
    }
    CHECK(differs_from_plain);  // 这组倍数确实改变了结果
    CHECK(rx::save_state(s->inst) == rx::save_state(b));
    miyura_destroy(b);
    miyura_destroy(c);
    miyura_rig_session_destroy(s);
}

// ------------------------------------------------------------------ 全中性：不启用，与旧行为逐字节一致
TEST(neutral_x1_is_not_enabled_and_matches_legacy_instance) {
    // 预设里给了 x1，但数值全为 1
    rx::Scene sc(rx::presets_with_ext([](const std::string& n) {
        return n == "skirt" ? "{\"x1\":" + rx::x1_obj("1", "{\"keys\":[[0,1],[1,1]]}", "1") + "}" : std::string();
    }));
    const BuiltModel& bm = sc.model();
    CHECK(bm.ext_blocks.empty());
    MiyuraRigSession* s = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    size_t need = 9;
    CHECK(miyura_rig_session_get_extensions(s, nullptr, 0, &need) == MIYURA_RIG_OK && need == 0);
    MiyuraInstance* legacy = make_core(bm, nullptr);
    // 显式启用 X1 的全 1.0 块：输出与不启用逐位相同，状态块基础区之外的元信息不同
    uint32_t T = 0;
    for (const auto& ly : bm.layout) T += ly.node_count - 1;
    std::vector<uint8_t> ones(16 + 12 * static_cast<size_t>(T));
    const uint32_t hdr[4] = {static_cast<uint32_t>(ones.size()), T, T, T};
    std::memcpy(ones.data(), hdr, 16);
    const float one = 1.0f;
    for (uint32_t k = 0; k < 3 * T; ++k) std::memcpy(&ones[16 + 4 * k], &one, 4);
    MiyuraInstance* with_ones = make_core(bm, &ones);
    rx::CoreDriver da(s->inst, bm, sc.skel()), dl(legacy, bm, sc.skel()), dw(with_ones, bm, sc.skel());
    for (int k = 0; k < 40; ++k) {
        CHECK(da.step(s->inst) == MIYURA_OK && dl.step(legacy) == MIYURA_OK && dw.step(with_ones) == MIYURA_OK);
        CHECK(same_positions(da, dl));
        CHECK(same_positions(dl, dw));
    }
    CHECK(rx::save_state(s->inst) == rx::save_state(legacy));  // 逐字节一致（含元信息区）
    miyura_destroy(legacy);
    miyura_destroy(with_ones);
    miyura_rig_session_destroy(s);
}

// ------------------------------------------------------------------ 在线 / 整段离线 / 分段离线逐位一致，带 X1
TEST(x1_online_offline_chunked_bitwise_identical) {
    rx::Scene sc(rx::presets_with_ext(x1_json_for));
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
        std::vector<float> qa(N * nout * 4), pa(N * nout * 3), qb(N * nout * 4), pb(N * nout * 3), qc(N * nout * 4),
            pc(N * nout * 3);
        MiyuraRigError e = new_err();
        for (uint32_t i = 0; i < N; ++i)
            CHECK(miyura_rig_session_step_online(on, &all[static_cast<size_t>(i) * nb * 16], nullptr, &fi[i], &qa[i * nout * 4],
                                                 &pa[i * nout * 3], nullptr, &e) == MIYURA_RIG_OK);
        CHECK(miyura_rig_session_bake_offline(off, all.data(), nullptr, fi.data(), N, qb.data(), pb.data(), nullptr, &e) ==
              MIYURA_RIG_OK);
        const uint32_t cuts[] = {0, 5, 6, 13, 24};
        for (int k = 0; k < 4; ++k)
            CHECK(miyura_rig_session_bake_offline(chk, &all[static_cast<size_t>(cuts[k]) * nb * 16], nullptr, &fi[cuts[k]],
                                                  cuts[k + 1] - cuts[k], &qc[cuts[k] * nout * 4], &pc[cuts[k] * nout * 3],
                                                  nullptr, &e) == MIYURA_RIG_OK);
        CHECK(std::memcmp(qa.data(), qb.data(), qa.size() * 4) == 0 && std::memcmp(pa.data(), pb.data(), pa.size() * 4) == 0);
        CHECK(std::memcmp(qa.data(), qc.data(), qa.size() * 4) == 0 && std::memcmp(pa.data(), pc.data(), pa.size() * 4) == 0);
        miyura_rig_session_destroy(on);
        miyura_rig_session_destroy(off);
        miyura_rig_session_destroy(chk);
    }
    // X1 确实影响输出：与没有 X1 的同一场景相比
    rx::Scene plain(rx::presets_with_ext([](const std::string&) { return std::string(); }));
    MiyuraRigSession *x = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP),
                     *p = make_session(plain.ctx, MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP);
    MiyuraRigSessionInfo si{};
    si.struct_size = sizeof si;
    CHECK(miyura_rig_session_query_info(x, &si) == MIYURA_RIG_OK);
    const uint32_t nout = si.output_bone_count;
    std::vector<float> qx(N * nout * 4), qp(N * nout * 4), px(N * nout * 3), pp(N * nout * 3);
    CHECK(miyura_rig_session_bake_offline(x, all.data(), nullptr, fi.data(), N, qx.data(), px.data(), nullptr, nullptr) == MIYURA_RIG_OK);
    CHECK(miyura_rig_session_bake_offline(p, all.data(), nullptr, fi.data(), N, qp.data(), pp.data(), nullptr, nullptr) == MIYURA_RIG_OK);
    CHECK(std::memcmp(qx.data(), qp.data(), qx.size() * 4) != 0);
    miyura_rig_session_destroy(x);
    miyura_rig_session_destroy(p);
}

// ------------------------------------------------------------------ 热更新
namespace {

std::string p0_json() { return rx::presets_with_ext(x1_json_for, 0.004); }
// P1：链静态重力变了，X1 的曲线与常数都变了
std::string p1_json() {
    return rx::presets_with_ext(
        [](const std::string& n) {
            if (n == "skirt")
                return "{\"x1\":" + rx::x1_obj("{\"keys\":[[0,2],[1,0.5]]}", "{\"keys\":[[0,1.5],[1,0.4]]}", "0.6") + "}";
            if (n == "ponytail") return "{\"x1\":" + rx::x1_obj("0.2", "2", "") + "}";
            return std::string();
        },
        0.012);
}

}  // namespace

TEST(hot_update_equals_rebuild_with_loaded_state_and_keeps_node_state) {
    rx::Scene sc(p0_json());
    rx::Scene unupdated(p0_json());  // 对照：从不更新
    MiyuraRigSession* s = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    MiyuraRigSession* u = make_session(unupdated.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    rx::CoreDriver ds(s->inst, sc.model(), sc.skel()), du(u->inst, unupdated.model(), unupdated.skel());
    for (int k = 0; k < 15; ++k) {
        CHECK(ds.step(s->inst) == MIYURA_OK && du.step(u->inst) == MIYURA_OK);
        CHECK(same_positions(ds, du));
    }
    const std::vector<uint8_t> blob0 = rx::save_state(s->inst);
    const std::vector<MiyuraVec3> before = ds.pos;

    // 新参数：载入新预设库 -> 重新分组 / 选择 / 构建 -> 会话热更新
    CHECK(sc.reload_presets(p1_json()) == MIYURA_RIG_OK);
    CHECK(sc.model().ext_blocks.size() == 1 && sc.model().ext_blocks[0].bytes != unupdated.model().ext_blocks[0].bytes);
    MiyuraRigError err = new_err();
    {
        AllocScope scope;
        CHECK(miyura_rig_session_update_params(s, sc.ctx.c, &err) == MIYURA_RIG_OK);
        CHECK(scope.count() == 0u);  // 热更新零堆分配（会话 + 核心）
    }
    CHECK(err.code == 0);

    // 节点位置与速度没有被清空：读出的最近输出与更新前逐位相同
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
    CHECK(std::memcmp(rp.data(), before.data(), before.size() * sizeof(MiyuraVec3)) == 0);

    // 参照：用新模型 + 新参数块重建核心实例，载入更新前的快照，接着用同样的输入继续
    const BuiltModel& nb = sc.model();
    MiyuraInstance* ref = make_core(nb, &nb.ext_blocks[0].bytes);
    CHECK(miyura_load_state(ref, blob0.data(), static_cast<uint32_t>(blob0.size())) == MIYURA_OK);
    rx::CoreDriver dr(ref, nb, sc.skel());
    dr.steps = 15;
    bool differs_from_unupdated = false;
    for (int k = 0; k < 25; ++k) {
        CHECK(ds.step(s->inst) == MIYURA_OK && dr.step(ref) == MIYURA_OK && du.step(u->inst) == MIYURA_OK);
        CHECK(same_positions(ds, dr));
        if (!same_positions(ds, du)) differs_from_unupdated = true;
    }
    CHECK(differs_from_unupdated);  // 更新确实生效
    CHECK(rx::save_state(s->inst) == rx::save_state(ref));

    size_t need = 0;
    uint32_t ids[2] = {};
    CHECK(miyura_rig_session_get_extensions(s, ids, 2, &need) == MIYURA_RIG_OK && need == 1 && ids[0] == 1);
    // 会话层（rig 的 step_online）在更新前后连续可用，输出有限
    {
        MiyuraRigSession* s2 = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP);
        MiyuraRigSessionInfo si{};
        si.struct_size = sizeof si;
        CHECK(miyura_rig_session_query_info(s2, &si) == MIYURA_RIG_OK);
        std::vector<float> q(si.output_bone_count * 4);
        std::vector<double> mats;
        for (int f = 0; f < 8; ++f) {
            if (f == 4) CHECK(miyura_rig_session_update_params(s2, sc.ctx.c, &err) == MIYURA_RIG_OK);
            rx::anim_matrices(sc.syn, f, mats);
            MiyuraRigFrameInfo fi = rx::make_finfo(f);
            CHECK(miyura_rig_session_step_online(s2, mats.data(), nullptr, &fi, q.data(), nullptr, nullptr, &err) == MIYURA_RIG_OK);
            CHECK(std::isfinite(q[0]) && std::isfinite(q[3]));
        }
        miyura_rig_session_destroy(s2);
    }
    // 再把参数改回 P0：同样可热更新（反复更新不累积副作用）
    CHECK(sc.reload_presets(p0_json()) == MIYURA_RIG_OK);
    CHECK(miyura_rig_session_update_params(s, sc.ctx.c, &err) == MIYURA_RIG_OK);
    CHECK(sc.model().ext_blocks[0].bytes == s->ext_blocks[0]);

    miyura_destroy(ref);
    miyura_rig_session_destroy(s);
    miyura_rig_session_destroy(u);
}

TEST(hot_update_with_explicit_enable_goes_from_neutral_to_non_neutral) {
    // 创建时全中性但显式启用 X1：之后把倍数改成非中性可以热更新（不显式启用则启用集合变化，必须重建）
    const std::string neutral = rx::presets_with_ext([](const std::string&) { return std::string(); });
    rx::Scene sc(neutral);
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_extension_enabled(sc.ctx.c, 1, 1, &e) == MIYURA_RIG_OK);
    CHECK(sc.build() == MIYURA_RIG_OK);
    MiyuraRigSession* s = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    rx::CoreDriver ds(s->inst, sc.model(), sc.skel());
    for (int k = 0; k < 10; ++k) CHECK(ds.step(s->inst) == MIYURA_OK);
    const std::vector<uint8_t> blob0 = rx::save_state(s->inst);
    CHECK(sc.reload_presets(p0_json()) == MIYURA_RIG_OK);  // 显式启用保留在上下文里
    CHECK(sc.model().ext_blocks.size() == 1);
    CHECK(miyura_rig_session_update_params(s, sc.ctx.c, &e) == MIYURA_RIG_OK);
    MiyuraInstance* ref = make_core(sc.model(), &sc.model().ext_blocks[0].bytes);
    CHECK(miyura_load_state(ref, blob0.data(), static_cast<uint32_t>(blob0.size())) == MIYURA_OK);
    rx::CoreDriver dr(ref, sc.model(), sc.skel());
    dr.steps = 10;
    for (int k = 0; k < 20; ++k) {
        CHECK(ds.step(s->inst) == MIYURA_OK && dr.step(ref) == MIYURA_OK);
        CHECK(same_positions(ds, dr));
    }
    miyura_destroy(ref);
    miyura_rig_session_destroy(s);
}

TEST(update_params_after_plain_preset_reload_contract) {
    // 约定：已构建过的上下文载入新预设后自动重新派生，宿主只需 load_presets + update_params
    rx::Scene sc(p0_json());
    MiyuraRigSession* s = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    rx::CoreDriver ds(s->inst, sc.model(), sc.skel());
    for (int k = 0; k < 12; ++k) CHECK(ds.step(s->inst) == MIYURA_OK);
    const std::vector<uint8_t> blob0 = rx::save_state(s->inst);
    sc.ctx.load_presets(p1_json());  // 只载入，不手工重新分组 / 选择 / 构建
    MiyuraRigError err = new_err();
    CHECK(miyura_rig_session_update_params(s, sc.ctx.c, &err) == MIYURA_RIG_OK);
    const BuiltModel& nb = sc.model();
    MiyuraInstance* ref = make_core(nb, &nb.ext_blocks[0].bytes);
    CHECK(miyura_load_state(ref, blob0.data(), static_cast<uint32_t>(blob0.size())) == MIYURA_OK);
    rx::CoreDriver dr(ref, nb, sc.skel());
    dr.steps = 12;
    for (int k = 0; k < 20; ++k) {
        CHECK(ds.step(s->inst) == MIYURA_OK && dr.step(ref) == MIYURA_OK);
        CHECK(same_positions(ds, dr));
    }
    CHECK(rx::save_state(s->inst) == rx::save_state(ref));
    // 无效的新预设（载入本身失败）不改变上下文，update_params 仍然可用
    std::string bad = "{\"schema_version\":1,\"presets\":[1]}";
    CHECK(miyura_rig_load_presets(sc.ctx.c, bad.data(), bad.size(), &err) != MIYURA_RIG_OK);
    CHECK(miyura_rig_session_update_params(s, sc.ctx.c, &err) == MIYURA_RIG_OK);
    miyura_destroy(ref);
    miyura_rig_session_destroy(s);
}

TEST(update_params_rejects_topology_and_enabled_set_changes) {
    const std::string neutral = rx::presets_with_ext([](const std::string&) { return std::string(); });
    MiyuraRigError e = new_err();
    // (1) 创建时未启用 X1，新模型启用了 -> 启用集合属于拓扑
    {
        rx::Scene sc(neutral);
        MiyuraRigSession* s = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
        CHECK(miyura_rig_session_update_params(s, sc.ctx.c, &e) == MIYURA_RIG_OK);  // 空更新
        CHECK(sc.reload_presets(p0_json()) == MIYURA_RIG_OK);
        AllocScope scope;
        CHECK(miyura_rig_session_update_params(s, sc.ctx.c, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
        CHECK(e.code == MIYURA_RIG_CODE_TOPOLOGY_MISMATCH);
        CHECK(scope.count() == 0u);
        miyura_rig_session_destroy(s);
    }
    // (2) 反过来
    {
        rx::Scene sc(p0_json());
        MiyuraRigSession* s = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
        CHECK(sc.reload_presets(neutral) == MIYURA_RIG_OK);
        CHECK(sc.model().ext_blocks.empty());
        CHECK(miyura_rig_session_update_params(s, sc.ctx.c, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
        CHECK(e.code == MIYURA_RIG_CODE_TOPOLOGY_MISMATCH);
        miyura_rig_session_destroy(s);
    }
    // (3) 碰撞体数量不同
    {
        rx::Scene sc(p0_json());
        rx::Scene other(p0_json(), /*colliders=*/false);
        MiyuraRigSession* s = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
        CHECK(miyura_rig_session_update_params(s, other.ctx.c, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
        CHECK(e.code == MIYURA_RIG_CODE_TOPOLOGY_MISMATCH);
        miyura_rig_session_destroy(s);
    }
    // (4) X1 块拓扑字段（16 字节头）被改：hot_rewrite 拒绝，field_code = (1<<16)|0x7FFF
    {
        rx::Scene sc(p0_json());
        MiyuraRigSession* s = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
        BuiltModel& bm = *sc.ctx.c->model.built;
        std::vector<uint8_t>& blk = bm.ext_blocks[0].bytes;
        const uint32_t keep = *reinterpret_cast<uint32_t*>(&blk[4]);
        const uint32_t zero = 0;
        std::memcpy(&blk[4], &zero, 4);
        CHECK(miyura_rig_session_update_params(s, sc.ctx.c, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
        CHECK(e.code == MIYURA_RIG_CODE_TOPOLOGY_MISMATCH && e.reserved0 == 0x00017FFFu);
        std::memcpy(&blk[4], &keep, 4);
        CHECK(miyura_rig_session_update_params(s, sc.ctx.c, &e) == MIYURA_RIG_OK);
        miyura_rig_session_destroy(s);
    }
    // (5) 核心拒收数值（块里热字段非法）：映射为 CORE_REJECTED，带 field_code 与链 / 节点；失败后会话参数保持原状
    {
        rx::Scene sc(p0_json());
        MiyuraRigSession* s = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
        rx::CoreDriver ds(s->inst, sc.model(), sc.skel());
        for (int k = 0; k < 6; ++k) CHECK(ds.step(s->inst) == MIYURA_OK);
        const std::vector<uint8_t> state_before = rx::save_state(s->inst);
        const std::vector<uint8_t> blk_before = s->ext_blocks[0];
        BuiltModel& bm = *sc.ctx.c->model.built;
        uint32_t T = 0;
        for (const auto& ly : bm.layout) T += ly.node_count - 1;
        const uint32_t j = bm.layout[0].node_count - 1 + 1;  // 链 1 的第 2 个非根节点
        std::vector<uint8_t>& blk = bm.ext_blocks[0].bytes;
        const float nanv = std::nanf("");
        float keep;
        std::memcpy(&keep, &blk[16 + 4 * (T + j)], 4);
        std::memcpy(&blk[16 + 4 * (T + j)], &nanv, 4);
        AllocScope scope;
        CHECK(miyura_rig_session_update_params(s, sc.ctx.c, &e) == MIYURA_RIG_ERR_CORE_REJECTED);
        CHECK(scope.count() == 0u);
        CHECK(e.code == MIYURA_RIG_CODE_CORE_REJECTED && e.core_status == MIYURA_ERR_INVALID_DOMAIN);
        CHECK(e.reserved0 == 0x00010011u && e.chain_index == static_cast<int32_t>(bm.src_of_model[1]) && e.node_index == 2);
        CHECK(s->ext_blocks[0] == blk_before);  // 会话缓冲没有被半途写入
        std::memcpy(&blk[16 + 4 * (T + j)], &keep, 4);
        CHECK(rx::save_state(s->inst) == state_before);
        CHECK(miyura_rig_session_update_params(s, sc.ctx.c, &e) == MIYURA_RIG_OK);
        miyura_rig_session_destroy(s);
    }
}

TFW_MAIN()
