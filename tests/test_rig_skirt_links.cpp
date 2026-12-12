// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 相邻裙片与背挡：G10 跨链目标链、G2 同伴引用、G3 X3 自动包络 / 径向背挡、G11 X4 自动内含形状与渐细肢体胶囊，
// 以及六项（X2 / X9 / G10 / G2 / G3 / G11）相互作用。全部为合成数据：
//   1. G10：auto_target_chains 在环上开环成链（目标链号 < 本链）；静姿零穿插门禁；显式设置、自指 / 成环拒收；
//      目标链发现序在后时模型链序稳定拓扑重排；无目标时链序不变；
//   2. G2：设置期校验（根节点、自链、重复、> 16）、构建期校验（越界）；写入核心节点描述（模型链号）；.miyura 往返无损；
//   3. G3：auto_envelope_ratio 派生 max(0.15, ratio * s_i)；auto_radial_backstop 派生平面；本链有自动内含形状时不再自动包络；
//   4. G11：自动内含形状只被本链选中、set_x4_prims 整体替换时保留、CLEAR 删除；TAPERED_LIMBS 对渐细大腿出 X4 渐细胶囊；
//   5. 六项全开：构建成功、烘焙有限、两次逐位一致、导出读入后烘焙逐位一致、再导出幂等。
#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>
#include <vector>

#include "hostin_x24.h"
#include "rig_ext_common.h"
#include "rig_human_synth.h"
#include "rigmodel.h"
#include "tfw.h"

using namespace miyura_rig;
using rs::new_err;

namespace {

constexpr const char* kRadial = ",\"hinge_radial\":{\"inward\":0.015,\"outward\":0.85,\"tangent\":0.35}";

std::string presets(const std::string& skirt_ext, bool radial = false, double skirt_r = 0.02) {
    std::string s = rx::presets_with_ext([&](const std::string& n) -> std::string {
        if (n != "skirt") return "";
        std::string e = skirt_ext.empty() ? std::string("{}") : skirt_ext;
        return radial ? e + kRadial : e;
    });
    if (skirt_r != 0.02) {
        const std::string k = "\"collision_radius\":0.02";
        const size_t at = s.find(k);  // 第一个预设即 skirt
        s.replace(at, k.size(), "\"collision_radius\":" + std::to_string(skirt_r));
    }
    return s;
}

std::vector<uint32_t> skirt_chains(rx::Scene& sc) {
    std::vector<uint32_t> v;
    for (uint32_t i = 0; i < sc.ctx.chain_count(); ++i) {
        const MiyuraRigChainInfo ci = sc.ctx.info(i);
        if (sc.syn.bones[static_cast<size_t>(ci.root_bone)].name.rfind("skirt_", 0) == 0) v.push_back(i);
    }
    return v;
}

uint32_t chain_by_prefix(rx::Scene& sc, const char* pre) {
    for (uint32_t i = 0; i < sc.ctx.chain_count(); ++i)
        if (sc.syn.bones[static_cast<size_t>(sc.ctx.info(i).root_bone)].name.rfind(pre, 0) == 0) return i;
    return UINT32_MAX;
}

MiyuraRigChainTargetInfo target_of(MiyuraRigContext* c, uint32_t chain) {
    MiyuraRigChainTargetInfo t{};
    t.struct_size = sizeof t;
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_get_chain_target(c, chain, &t, &e) == MIYURA_RIG_OK);
    return t;
}

MiyuraRigStatus auto_targets(MiyuraRigContext* c, uint32_t flags = 0, MiyuraRigError* err = nullptr) {
    MiyuraRigTargetAutoOptions o{};
    o.struct_size = sizeof o;
    o.flags = flags;
    MiyuraRigError e = new_err();
    return miyura_rig_auto_target_chains(c, "skirt", 5, &o, err ? err : &e);
}

const BuiltModel::ExtBlockOut* block(const BuiltModel& m, uint32_t id) {
    for (const auto& b : m.ext_blocks)
        if (b.id == id) return &b;
    return nullptr;
}

float f32_at(const std::vector<uint8_t>& v, size_t off) {
    float f;
    std::memcpy(&f, &v[off], 4);
    return f;
}
uint32_t u32_at(const std::vector<uint8_t>& v, size_t off) {
    uint32_t u;
    std::memcpy(&u, &v[off], 4);
    return u;
}

struct Out {
    std::vector<float> q, p;
    bool ok = false;
};

Out bake(MiyuraRigContext* c, const rs::Synth& syn, uint32_t N = 60) {
    Out o;
    MiyuraRigSessionConfig cfg = rx::make_cfg();
    MiyuraRigSession* s = nullptr;
    MiyuraRigError e = new_err();
    const MiyuraRigStatus st = miyura_rig_session_create(c, &cfg, &s, &e);
    if (st != MIYURA_RIG_OK) std::printf("  [p2] session_create %d code %u core %d\n", st, e.code, e.core_status);
    CHECK(st == MIYURA_RIG_OK && s);
    if (!s) return o;
    MiyuraRigSessionInfo si{};
    si.struct_size = sizeof si;
    CHECK(miyura_rig_session_query_info(s, &si) == MIYURA_RIG_OK);
    const size_t nb = syn.bones.size();
    std::vector<double> all(static_cast<size_t>(N) * nb * 16);
    std::vector<MiyuraRigFrameInfo> fi(N);
    for (uint32_t i = 0; i < N; ++i) {
        std::vector<double> fm;
        rx::anim_matrices(syn, i, fm);
        std::memcpy(&all[static_cast<size_t>(i) * nb * 16], fm.data(), nb * 16 * sizeof(double));
        fi[i] = rx::make_finfo(i);
    }
    o.q.assign(static_cast<size_t>(N) * si.output_bone_count * 4, 0.0f);
    o.p.assign(static_cast<size_t>(N) * si.output_bone_count * 3, 0.0f);
    o.ok = miyura_rig_session_bake_offline(s, all.data(), nullptr, fi.data(), N, o.q.data(), o.p.data(), nullptr, &e) == MIYURA_RIG_OK;
    CHECK(o.ok);
    miyura_rig_session_destroy(s);
    for (float v : o.q) o.ok = o.ok && std::isfinite(v);
    for (float v : o.p) o.ok = o.ok && std::isfinite(v);
    return o;
}

bool same(const Out& a, const Out& b) {
    return a.ok && b.ok && a.q.size() == b.q.size() && a.p.size() == b.p.size() &&
           std::memcmp(a.q.data(), b.q.data(), a.q.size() * 4) == 0 && std::memcmp(a.p.data(), b.p.data(), a.p.size() * 4) == 0;
}

std::string export_text(MiyuraRigContext* c) {
    MiyuraRigAssetExportOptions o{};
    o.struct_size = sizeof o;
    MiyuraRigError e = new_err();
    size_t n = 0;
    if (miyura_rig_export_asset(c, &o, nullptr, 0, &n, &e) != MIYURA_RIG_ERR_BUFFER_TOO_SMALL) return std::string();
    std::vector<char> buf(n + 1);
    if (miyura_rig_export_asset(c, &o, buf.data(), buf.size(), &n, &e) != MIYURA_RIG_OK) {
        std::printf("  [p2] export code %u\n", e.code);
        return std::string();
    }
    return std::string(buf.data(), n);
}

// 导出 -> 新上下文读入 -> 节点同伴 / 目标链逐项相同、烘焙逐位、再导出幂等
void roundtrip(rx::Scene& sc, const char* tag) {
    const std::string text = export_text(sc.ctx.c);
    CHECK(!text.empty());
    rs::Ctx h;
    h.conv_identity();
    h.skeleton(sc.syn);
    MiyuraRigAssetImportOptions io{};
    CHECK(miyura_rig_asset_import_options_default(&io) == MIYURA_RIG_OK);
    MiyuraRigError e = new_err();
    const MiyuraRigStatus st = miyura_rig_load_asset(h.c, text.data(), text.size(), &io, &e);
    if (st != MIYURA_RIG_OK) std::printf("  [p2] %s: load status %d code %u chain %d node %d\n", tag, st, e.code, e.chain_index, e.node_index);
    CHECK(st == MIYURA_RIG_OK);
    if (st != MIYURA_RIG_OK) return;
    const BuiltModel& a = sc.model();
    const BuiltModel& b = *h.c->model.built;
    CHECK_EQ(a.chains.size(), b.chains.size());
    for (size_t c = 0; c < a.chains.size() && c < b.chains.size(); ++c) {
        CHECK_EQ(a.chains[c].target_chain_index, b.chains[c].target_chain_index);
        CHECK_EQ(a.nodes[c].size(), b.nodes[c].size());
        for (size_t i = 0; i < a.nodes[c].size() && i < b.nodes[c].size(); ++i) {
            CHECK_EQ(a.nodes[c][i].companion_count, b.nodes[c][i].companion_count);
            for (uint32_t k = 0; k < a.nodes[c][i].companion_count && k < b.nodes[c][i].companion_count; ++k) {
                CHECK_EQ(a.nodes[c][i].companions[k].chain_index, b.nodes[c][i].companions[k].chain_index);
                CHECK_EQ(a.nodes[c][i].companions[k].node_index, b.nodes[c][i].companions[k].node_index);
            }
        }
    }
    const Out direct = bake(sc.ctx.c, sc.syn), via = bake(h.c, sc.syn);
    if (!same(direct, via)) std::printf("  [p2] %s: asset bake not bitwise\n", tag);
    CHECK(same(direct, via));
    CHECK(export_text(h.c) == text);
}

}  // namespace

// ------------------------------------------------------------------ G10
TEST(g10_auto_ring_open_chain_dag) {
    rx::Scene sc(presets(""));
    const std::vector<uint32_t> before = sc.model().src_of_model;
    for (size_t k = 0; k < before.size(); ++k) CHECK_EQ(before[k], static_cast<uint32_t>(k));  // 无目标：发现序
    const std::vector<uint32_t> sk = skirt_chains(sc);
    CHECK_EQ(sk.size(), 4u);
    for (uint32_t c : sk) CHECK_EQ(target_of(sc.ctx.c, c).target_chain, -1);
    CHECK(auto_targets(sc.ctx.c) == MIYURA_RIG_OK);
    CHECK(sc.build() == MIYURA_RIG_OK);
    uint32_t with = 0;
    for (uint32_t c : sk) {
        const MiyuraRigChainTargetInfo t = target_of(sc.ctx.c, c);
        if (t.target_chain < 0) continue;
        ++with;
        CHECK_EQ(t.gate, 1u);
        CHECK_EQ(t.gated, 0u);
        CHECK_EQ(t.built_target, t.target_chain);
        CHECK(std::find(sk.begin(), sk.end(), static_cast<uint32_t>(t.target_chain)) != sk.end());
        // 环上相邻（方位角相差 90°）：链根距离 0.15 * sqrt(2)
        const auto& r0 = sc.syn.bones[static_cast<size_t>(sc.ctx.info(c).root_bone)].head;
        const auto& r1 = sc.syn.bones[static_cast<size_t>(sc.ctx.info(static_cast<uint32_t>(t.target_chain)).root_bone)].head;
        const double d = std::hypot(r0[0] - r1[0], r0[2] - r1[2]);
        CHECK(std::fabs(d - 0.15 * std::sqrt(2.0)) < 1e-6);
    }
    CHECK_EQ(with, 3u);  // 开环：4 条链 3 个目标
    const BuiltModel& m = sc.model();
    uint32_t core_targets = 0;
    for (size_t mi = 0; mi < m.chains.size(); ++mi)
        if (m.chains[mi].target_chain_index >= 0) {
            ++core_targets;
            CHECK(m.chains[mi].target_chain_index < static_cast<int32_t>(mi));
        }
    CHECK_EQ(core_targets, 3u);
    const Out a = bake(sc.ctx.c, sc.syn), b = bake(sc.ctx.c, sc.syn);
    CHECK(a.ok && same(a, b));
    // 清除：重新自动（NO_GATE）后再显式清掉一条
    CHECK(auto_targets(sc.ctx.c, MIYURA_RIG_TARGET_AUTO_NO_GATE) == MIYURA_RIG_OK);
    for (uint32_t c : sk) {
        const MiyuraRigChainTargetInfo t = target_of(sc.ctx.c, c);
        if (t.target_chain >= 0) CHECK_EQ(t.gate, 0u);
        CHECK_EQ(t.built_target, -1);  // 已作废
    }
}

TEST(g10_rest_gate_skips_dense_ring) {
    rx::Scene sc(presets("", false, 0.15));  // 节点半径 0.15：相邻链根距 0.212 < 0.3
    const std::vector<uint32_t> sk = skirt_chains(sc);
    CHECK(auto_targets(sc.ctx.c) == MIYURA_RIG_OK);
    CHECK(sc.build() == MIYURA_RIG_OK);
    uint32_t gated = 0;
    for (uint32_t c : sk) {
        const MiyuraRigChainTargetInfo t = target_of(sc.ctx.c, c);
        if (t.target_chain < 0) continue;
        CHECK_EQ(t.built_target, -1);
        gated += t.gated;
    }
    CHECK_EQ(gated, 3u);
    for (const MiyuraChainDesc& cd : sc.model().chains) CHECK_EQ(cd.target_chain_index, -1);
    // 不做门禁：照写
    CHECK(auto_targets(sc.ctx.c, MIYURA_RIG_TARGET_AUTO_NO_GATE) == MIYURA_RIG_OK);
    CHECK(sc.build() == MIYURA_RIG_OK);
    uint32_t n = 0;
    for (const MiyuraChainDesc& cd : sc.model().chains) n += cd.target_chain_index >= 0 ? 1u : 0u;
    CHECK_EQ(n, 3u);
}

TEST(g10_explicit_reorder_and_errors) {
    rx::Scene sc(presets(""));
    const std::vector<uint32_t> sk = skirt_chains(sc);
    const uint32_t lo = sk.front(), hi = sk.back();
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_chain_target(sc.ctx.c, lo, static_cast<int32_t>(lo), &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK_EQ(e.code, static_cast<uint32_t>(MIYURA_RIG_CODE_BAD_CHAIN_REF));
    CHECK(miyura_rig_set_chain_target(sc.ctx.c, lo, 999, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK(miyura_rig_set_chain_target(sc.ctx.c, lo, -2, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    // 成环：lo -> hi -> lo
    CHECK(miyura_rig_set_chain_target(sc.ctx.c, lo, static_cast<int32_t>(hi), &e) == MIYURA_RIG_OK);
    CHECK(miyura_rig_set_chain_target(sc.ctx.c, hi, static_cast<int32_t>(lo), &e) == MIYURA_RIG_OK);
    e = new_err();
    CHECK(sc.build(MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK_EQ(e.code, static_cast<uint32_t>(MIYURA_RIG_CODE_BAD_CHAIN_REF));
    // 只留 lo -> hi（目标发现序在后）：模型链序重排，目标先于本链；显式设置不做门禁
    CHECK(miyura_rig_set_chain_target(sc.ctx.c, hi, -1, &e) == MIYURA_RIG_OK);
    CHECK(sc.build() == MIYURA_RIG_OK);
    const BuiltModel& m = sc.model();
    const int32_t mlo = m.model_of_src[lo], mhi = m.model_of_src[hi];
    CHECK(mhi < mlo);
    CHECK_EQ(m.chains[static_cast<size_t>(mlo)].target_chain_index, mhi);
    const MiyuraRigChainTargetInfo t = target_of(sc.ctx.c, lo);
    CHECK(t.target_chain == static_cast<int32_t>(hi) && t.gate == 0u && t.built_target == static_cast<int32_t>(hi));
    for (size_t k = 0; k < m.src_of_model.size(); ++k) CHECK_EQ(m.model_of_src[m.src_of_model[k]], static_cast<int32_t>(k));
    CHECK(bake(sc.ctx.c, sc.syn).ok);
    // 设置跟随根骨：重新发现链后仍在
    sc.ctx.discover_group();
    sc.select();
    CHECK_EQ(target_of(sc.ctx.c, lo).target_chain, static_cast<int32_t>(hi));
    // 状态：未发现链
    rs::Ctx fresh;
    CHECK(miyura_rig_set_chain_target(fresh.c, 0, -1, &e) == MIYURA_RIG_ERR_WRONG_STATE);
}

TEST(g10_with_x9_builds_and_bakes) {
    rx::Scene sc(presets(""));
    const float k = 0.5f;
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_extension_param(sc.ctx.c, 9, "repulsion_stiffness", 19, &k, 1, &e) == MIYURA_RIG_OK);
    CHECK(sc.build() == MIYURA_RIG_OK);
    CHECK(block(sc.model(), 9) != nullptr);
    const Out x9only = bake(sc.ctx.c, sc.syn);
    CHECK(auto_targets(sc.ctx.c, MIYURA_RIG_TARGET_AUTO_NO_GATE) == MIYURA_RIG_OK);
    CHECK(sc.build() == MIYURA_RIG_OK);
    CHECK(block(sc.model(), 9) != nullptr);
    const Out both = bake(sc.ctx.c, sc.syn), again = bake(sc.ctx.c, sc.syn);
    CHECK(x9only.ok && both.ok && same(both, again));
}

// ------------------------------------------------------------------ G2
TEST(g2_companions_validate_write_and_roundtrip) {
    rx::Scene sc(presets(""));
    const std::vector<uint32_t> sk = skirt_chains(sc);
    const uint32_t a = sk[0], b = sk[2], pt = chain_by_prefix(sc, "ponytail_");
    CHECK(pt != UINT32_MAX);
    MiyuraRigError e = new_err();
    const MiyuraRigCompanionRef ok2[2] = {{pt, 2}, {b, 1}};
    const MiyuraRigCompanionRef self[1] = {{a, 1}};
    const MiyuraRigCompanionRef root0[1] = {{b, 0}};
    const MiyuraRigCompanionRef dup[2] = {{b, 1}, {b, 1}};
    std::vector<MiyuraRigCompanionRef> many;
    for (uint32_t i = 0; i < 17; ++i) many.push_back({b, 1 + (i % 3)});
    CHECK(miyura_rig_set_chain_companions(sc.ctx.c, a, 0, ok2, 2, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK_EQ(e.code, static_cast<uint32_t>(MIYURA_RIG_CODE_BAD_CHAIN_REF));
    CHECK(miyura_rig_set_chain_companions(sc.ctx.c, a, 1, self, 1, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK(miyura_rig_set_chain_companions(sc.ctx.c, a, 1, root0, 1, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK(miyura_rig_set_chain_companions(sc.ctx.c, a, 1, dup, 2, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK(miyura_rig_set_chain_companions(sc.ctx.c, a, 1, many.data(), 17, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK(miyura_rig_set_chain_companions(sc.ctx.c, a, 1, nullptr, 1, &e) == MIYURA_RIG_ERR_NULL_POINTER);
    CHECK(miyura_rig_set_chain_companions(sc.ctx.c, a, 1, ok2, 2, &e) == MIYURA_RIG_OK);
    size_t n = 0;
    MiyuraRigCompanionRef got[4]{};
    CHECK(miyura_rig_get_chain_companions(sc.ctx.c, a, 1, nullptr, 0, &n) == MIYURA_RIG_ERR_BUFFER_TOO_SMALL && n == 2);
    CHECK(miyura_rig_get_chain_companions(sc.ctx.c, a, 1, got, 4, &n) == MIYURA_RIG_OK && n == 2);
    CHECK(got[0].chain == pt && got[0].node == 2 && got[1].chain == b && got[1].node == 1);
    CHECK(miyura_rig_get_chain_companions(sc.ctx.c, a, 2, got, 4, &n) == MIYURA_RIG_OK && n == 0);
    CHECK(sc.build() == MIYURA_RIG_OK);
    const BuiltModel& m = sc.model();
    const MiyuraNodeDesc& nd = m.nodes[static_cast<size_t>(m.model_of_src[a])][0];
    CHECK_EQ(nd.companion_count, 2u);
    CHECK(nd.companions && nd.companions[0].chain_index == static_cast<uint32_t>(m.model_of_src[pt]) &&
          nd.companions[0].node_index == 2u && nd.companions[1].chain_index == static_cast<uint32_t>(m.model_of_src[b]));
    CHECK(bake(sc.ctx.c, sc.syn).ok);
    roundtrip(sc, "g2");
    // 构建期越界：节点 9 超出 4 节点链
    const MiyuraRigCompanionRef far[1] = {{b, 9}};
    CHECK(miyura_rig_set_chain_companions(sc.ctx.c, a, 2, far, 1, &e) == MIYURA_RIG_OK);
    e = new_err();
    CHECK(sc.build(MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK_EQ(e.code, static_cast<uint32_t>(MIYURA_RIG_CODE_BAD_CHAIN_REF));
    CHECK(miyura_rig_set_chain_companions(sc.ctx.c, a, 2, nullptr, 0, &e) == MIYURA_RIG_OK);
    CHECK(sc.build() == MIYURA_RIG_OK);
}

// ------------------------------------------------------------------ G3
TEST(g3_auto_envelope_and_radial_backstop) {
    {
        rx::Scene sc(presets("{\"x3\":{\"auto_envelope_ratio\":1.0}}"));
        const BuiltModel& m = sc.model();
        const BuiltModel::ExtBlockOut* x3 = block(m, 3);
        CHECK(x3 != nullptr);
        if (x3) {
            const uint32_t E = u32_at(x3->bytes, 4), P = u32_at(x3->bytes, 8);
            CHECK_EQ(E, 16u);  // 4 x 3 + 4
            CHECK_EQ(P, 0u);
            const size_t rad = 16u + 12u * E;
            size_t j = 0;
            for (size_t mi = 0; mi < m.chains.size(); ++mi) {
                const bool skirt = sc.syn.bones[m.model_bones[mi][0]].name.rfind("skirt_", 0) == 0;
                for (uint32_t i = 1; i < m.chains[mi].node_count; ++i, ++j) {
                    const float r = f32_at(x3->bytes, rad + 4 * j);
                    if (skirt) CHECK(std::fabs(r - std::max(0.15f, 0.1f * static_cast<float>(i))) < 1e-5f);
                    else CHECK_EQ(r, 1.0e6f);
                }
            }
        }
        // 本链有自动 X4 内含形状：该链不再自动包络（中性 1e6）
        const uint32_t c0 = skirt_chains(sc)[0];
        MiyuraRigX4ContainmentOptions co{};
        co.struct_size = sizeof co;
        co.margin = 0.02f;
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_auto_x4_containment(sc.ctx.c, c0, &co, &e) == MIYURA_RIG_OK);
        CHECK(sc.build() == MIYURA_RIG_OK);
        const BuiltModel& m2 = sc.model();
        const BuiltModel::ExtBlockOut* y = block(m2, 3);
        CHECK(y != nullptr && block(m2, 4) != nullptr);
        if (y) {
            const uint32_t E = u32_at(y->bytes, 4);
            size_t j = 0;
            for (size_t mi = 0; mi < m2.chains.size(); ++mi)
                for (uint32_t i = 1; i < m2.chains[mi].node_count; ++i, ++j) {
                    const float r = f32_at(y->bytes, 16u + 12u * E + 4 * j);
                    if (m2.src_of_model[mi] == c0) CHECK_EQ(r, 1.0e6f);
                    else if (sc.syn.bones[m2.model_bones[mi][0]].name.rfind("skirt_", 0) == 0) CHECK(r >= 0.15f && r < 1.0f);
                }
        }
        CHECK(bake(sc.ctx.c, sc.syn).ok);
    }
    {
        rx::Scene sc(presets("{\"x3\":{\"auto_radial_backstop\":1}}", true));
        const BuiltModel& m = sc.model();
        const BuiltModel::ExtBlockOut* x3 = block(m, 3);
        CHECK(x3 != nullptr);
        if (x3) {
            CHECK_EQ(u32_at(x3->bytes, 4), 0u);  // 无包络
            const uint32_t P = u32_at(x3->bytes, 8);
            CHECK_EQ(P, 4u);  // 4 条径向裙链各 1 个平面；马尾无
            for (uint32_t k = 0; k < P; ++k) {
                const size_t r = 16u + 32u * k;
                const uint32_t mi = u32_at(x3->bytes, r);
                CHECK(m.has_radial[mi] == 1u);
                CHECK_EQ(u32_at(x3->bytes, r + 4), 1u);
                CHECK_EQ(u32_at(x3->bytes, r + 8), m.chains[mi].node_count - 1u);
                CHECK_EQ(u32_at(x3->bytes, r + 12), 1u);
                CHECK(f32_at(x3->bytes, r + 16) == 0.0f && f32_at(x3->bytes, r + 20) == 1.0f && f32_at(x3->bytes, r + 24) == 0.0f);
                const float off = f32_at(x3->bytes, r + 28);
                CHECK(off < -0.02f && off > -0.06f);  // min(e_y - r) - 0.025
            }
        }
        CHECK(bake(sc.ctx.c, sc.syn).ok);
        // 手填平面优先
        rx::Scene sm(presets("{\"x3\":{\"auto_radial_backstop\":1,\"plane_depth_count\":1,\"plane_offset\":-0.5}}", true));
        const BuiltModel::ExtBlockOut* y = block(sm.model(), 3);
        CHECK(y && u32_at(y->bytes, 8) == 4u && u32_at(y->bytes, 16 + 8) == 1u && f32_at(y->bytes, 16 + 28) == -0.5f);
    }
}

// ------------------------------------------------------------------ G11
TEST(g11_containment_owner_only_preserved_and_cleared) {
    rx::Scene sc(presets(""));
    const std::vector<uint32_t> sk = skirt_chains(sc);
    const uint32_t a = sk[0], b = sk[1];
    MiyuraRigX4Prim host{};
    host.kind = MIYURA_RIG_X4_BOUND_PLANE;
    host.bone_a = MIYURA_RIG_BONE_NONE;
    host.group = MIYURA_RIG_GROUP_UNSPECIFIED;
    host.point_b[1] = 1.0;
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_x4_prims(sc.ctx.c, &host, 1, &e) == MIYURA_RIG_OK);
    MiyuraRigX4ContainmentOptions co{};
    co.struct_size = sizeof co;
    co.flags = MIYURA_RIG_X4_CONTAIN_CAPSULE;
    co.margin = 0.03f;
    CHECK(miyura_rig_auto_x4_containment(sc.ctx.c, a, &co, &e) == MIYURA_RIG_OK);
    auto sel = [&](uint32_t c) {
        size_t n = 0;
        std::vector<uint32_t> v(8);
        CHECK(miyura_rig_get_x4_selection(sc.ctx.c, c, v.data(), v.size(), &n) == MIYURA_RIG_OK);
        v.resize(n);
        return v;
    };
    CHECK(sel(a) == std::vector<uint32_t>({0u, 1u}));
    CHECK(sel(b) == std::vector<uint32_t>({0u}));
    // 几何：胶囊包住全部静止节点（权威空间换回世界）
    {
        const HostInX24* h = hostin_x24_get(sc.ctx.c->model);
        CHECK(h && h->prims.size() == 2);
        const X4PrimIn& p = h->prims[1];
        CHECK(p.kind == MIYURA_RIG_X4_INNER_CAPSULE && p.origin == kX4OriginContainment);
        const float* M = sc.ctx.c->model.skel.bones[p.bone_a].rest;
        auto world = [&](const float l[3], double w[3]) {
            for (int r = 0; r < 3; ++r) w[r] = M[4 * r] * l[0] + M[4 * r + 1] * l[1] + M[4 * r + 2] * l[2] + M[4 * r + 3];
        };
        double A[3], B[3];
        world(p.a, A);
        world(p.b, B);
        for (int k : {0, 2}) CHECK(std::fabs(A[k] - B[k]) < 1e-5);  // 沿 +Y
        const std::vector<Vec3f> P = chain_node_positions(sc.ctx.c->model.skel, sc.ctx.c->model.chains[a], false);
        for (const Vec3f& q : P) {
            const double h2 = std::hypot(q[0] - A[0], q[2] - A[2]);
            CHECK(h2 <= static_cast<double>(p.radius_a) - 0.03 + 1e-5);
            CHECK(q[1] >= std::min(A[1], B[1]) - 1e-5 && q[1] <= std::max(A[1], B[1]) + 1e-5);
        }
    }
    // 宿主整体替换：内含形状保留在宿主原语之后
    CHECK(miyura_rig_set_x4_prims(sc.ctx.c, nullptr, 0, &e) == MIYURA_RIG_OK);
    CHECK(sel(a) == std::vector<uint32_t>({0u}));
    CHECK(sel(b).empty());
    CHECK(sc.build() == MIYURA_RIG_OK);
    CHECK(block(sc.model(), 4) != nullptr);
    CHECK(bake(sc.ctx.c, sc.syn).ok);
    co.flags = MIYURA_RIG_X4_CONTAIN_CLEAR;
    CHECK(miyura_rig_auto_x4_containment(sc.ctx.c, a, &co, &e) == MIYURA_RIG_OK);
    CHECK(sel(a).empty());
    co.flags = 8u;
    CHECK(miyura_rig_auto_x4_containment(sc.ctx.c, a, &co, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    co.flags = 0;
    co.margin = -1.0f;
    CHECK(miyura_rig_auto_x4_containment(sc.ctx.c, a, &co, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
}

TEST(g11_tapered_limbs_meshfit) {
    for (int taper = 0; taper < 2; ++taper) {
        rh::Gen g;
        rh::build(g, taper ? 0.035 : -1.0);
        rs::Ctx x;
        x.conv_identity();
        x.load_rules_file();
        x.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
        x.skeleton(g.s);
        std::vector<uint32_t> off{0};
        std::vector<float> wt(g.prim.size(), 1.0f);
        for (size_t v = 0; v < g.prim.size(); ++v) off.push_back(static_cast<uint32_t>(v + 1));
        MiyuraRigMeshFitInput in{};
        in.struct_size = sizeof in;
        in.vertex_count = static_cast<uint32_t>(g.prim.size());
        in.positions = g.pos.data();
        in.weight_offsets = off.data();
        in.weight_bones = g.prim.data();
        in.weights = wt.data();
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_set_skin(x.c, &in, &e) == MIYURA_RIG_OK);
        x.accept_suggestions();
        x.discover_group();
        MiyuraRigMeshFitOptions o{};
        CHECK(miyura_rig_mesh_fit_options_default(&o) == MIYURA_RIG_OK);
        o.flags = MIYURA_RIG_MESHFIT_TAPERED_LIMBS;
        CHECK(miyura_rig_fit_mesh_colliders(x.c, nullptr, &o, &e) == MIYURA_RIG_OK);
        const HostInX24* h = hostin_x24_get(x.c->model);
        std::vector<const X4PrimIn*> tp;
        if (h)
            for (const X4PrimIn& p : h->prims)
                if (p.origin == kX4OriginMeshFit) tp.push_back(&p);
        size_t n = 0;
        miyura_rig_get_mesh_fit_entries(x.c, nullptr, 0, &n);
        std::vector<MiyuraRigMeshFitEntry> ents(n);
        CHECK(miyura_rig_get_mesh_fit_entries(x.c, ents.data(), n, &n) == MIYURA_RIG_OK);
        uint32_t flagged = 0;
        for (const auto& en : ents) flagged += en.reserved0;
        bool thigh_prim = false;
        for (const Prim& p : x.c->model.prims)
            thigh_prim = thigh_prim || x.c->model.skel.bones[p.bone_a].name.find("UpperLeg") != std::string::npos;
        if (taper) {
            // 两条大腿：近端（0.07 一侧）半径大于远端，比值 >= 1.25；不再出普通胶囊
            CHECK_EQ(tp.size(), 2u);
            for (const X4PrimIn* p : tp) {
                CHECK(p->kind == MIYURA_RIG_X4_TAPERED_CAPSULE && p->bone_a == p->bone_b);
                CHECK(x.c->model.skel.bones[p->bone_a].name.find("UpperLeg") != std::string::npos);
                CHECK(p->radius_a >= 1.25f * p->radius_b);
            }
            CHECK_EQ(flagged, 2u);
            CHECK(!thigh_prim);
        } else {
            CHECK(tp.empty());
            CHECK_EQ(flagged, 0u);
            CHECK(thigh_prim);
        }
        // 再拟合（不带标志）：渐细胶囊被替换为空
        CHECK(miyura_rig_fit_mesh_colliders(x.c, nullptr, nullptr, &e) == MIYURA_RIG_OK);
        h = hostin_x24_get(x.c->model);
        size_t left = 0;
        if (h)
            for (const X4PrimIn& p : h->prims) left += p.origin == kX4OriginMeshFit ? 1u : 0u;
        CHECK_EQ(left, 0u);
    }
}

// ------------------------------------------------------------------ 六项全开
TEST(all_six_on_builds_bakes_deterministic_and_roundtrips) {
    rx::Scene sc(presets("{\"x3\":{\"auto_envelope_ratio\":1.0,\"auto_radial_backstop\":1}}", true));
    MiyuraRigError e = new_err();
    const float k = 0.5f;
    CHECK(miyura_rig_set_extension_param(sc.ctx.c, 9, "repulsion_stiffness", 19, &k, 1, &e) == MIYURA_RIG_OK);  // X9
    MiyuraRigX2SuggestOptions xo{};
    xo.struct_size = sizeof xo;
    xo.flags = MIYURA_RIG_X2_SUGGEST_CLOSE_LOOP;
    xo.stiffness = 0.5f;
    xo.max_stretch_ratio = 1.2f;
    CHECK(miyura_rig_auto_x2_for_preset(sc.ctx.c, "skirt", 5, &xo, 4, &e) == MIYURA_RIG_OK);  // X2
    CHECK(auto_targets(sc.ctx.c, MIYURA_RIG_TARGET_AUTO_NO_GATE) == MIYURA_RIG_OK);           // G10
    const std::vector<uint32_t> sk = skirt_chains(sc);
    const uint32_t pt = chain_by_prefix(sc, "ponytail_");
    const MiyuraRigCompanionRef cr[1] = {{sk[0], 2}};
    CHECK(miyura_rig_set_chain_companions(sc.ctx.c, pt, 3, cr, 1, &e) == MIYURA_RIG_OK);  // G2
    MiyuraRigX4ContainmentOptions co{};
    co.struct_size = sizeof co;
    co.margin = 0.05f;
    CHECK(miyura_rig_auto_x4_containment(sc.ctx.c, pt, &co, &e) == MIYURA_RIG_OK);  // G11
    e = new_err();
    const MiyuraRigStatus st = sc.build(MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST, &e);
    if (st != MIYURA_RIG_OK) std::printf("  [p2] all-on build %d code %u chain %d core %d field %u\n", st, e.code, e.chain_index, e.core_status, e.reserved0);
    CHECK(st == MIYURA_RIG_OK);
    if (st != MIYURA_RIG_OK) return;
    const BuiltModel& m = sc.model();
    for (uint32_t id : {2u, 3u, 4u, 9u}) CHECK(block(m, id) != nullptr);
    uint32_t tg = 0;
    for (size_t mi = 0; mi < m.chains.size(); ++mi)
        if (m.chains[mi].target_chain_index >= 0) {
            ++tg;
            CHECK(m.chains[mi].target_chain_index < static_cast<int32_t>(mi));
        }
    CHECK_EQ(tg, 3u);
    const Out a = bake(sc.ctx.c, sc.syn), b = bake(sc.ctx.c, sc.syn);
    CHECK(a.ok && same(a, b));
    roundtrip(sc, "all-on");
}

TFW_MAIN()
