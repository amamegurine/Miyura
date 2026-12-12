// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// rig ABI 1.5 接入 core ABI 1.3（X12、X11 独立稿）：
//   K6  X4 第 3 / 4 版：section_ax / section_az 截面记录、保持位 2..4、按特性选最小版本、位 2..4 无 geom_keep 拒收
//   K2  构建位 GROUND_FINAL_CLAMP（4096）-> 链标志 0x40
//   K3  set_collider_node_mask -> Tier 4 掩码指针；.miyura node_exclude_mask 往返逐字节
//   K5  X11 预设 -> 参数块布局；.miyura 往返
//   K1  X12 预设 -> 参数块布局、会话可步进；auto_ext_length 无蒙皮推导时中性（不启用）
// 场景同 rig_ext_common.h：4 串裙链（模型链 0..3）+ 马尾（链 4），骨名不参与判定。
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "rig_ext_common.h"

using namespace miyura_rig;
using rs::new_err;

namespace {

uint32_t u32(const std::vector<uint8_t>& b, size_t off) {
    uint32_t v;
    std::memcpy(&v, &b[off], 4);
    return v;
}
float f32(const std::vector<uint8_t>& b, size_t off) {
    float v;
    std::memcpy(&v, &b[off], 4);
    return v;
}

const BuiltModel::ExtBlockOut* blk(const BuiltModel& bm, uint32_t id) {
    for (const auto& b : bm.ext_blocks)
        if (b.id == id) return &b;
    return nullptr;
}

MiyuraRigX4Prim plane(double y) {
    MiyuraRigX4Prim p{};
    p.kind = MIYURA_RIG_X4_BOUND_PLANE;
    p.bone_a = MIYURA_RIG_BONE_NONE;
    p.bone_b = MIYURA_RIG_BONE_NONE;
    p.group = MIYURA_RIG_GROUP_UNSPECIFIED;
    p.point_a[1] = y;
    p.point_b[1] = 1.0;
    return p;
}

// 预设：ponytail / skirt 的 extensions 对象体（键 -> JSON）
std::string presets(const std::string& ponytail_ext, const std::string& skirt_ext = "") {
    return rx::presets_with_ext([=](const std::string& n) {
        if (n == "ponytail") return ponytail_ext;
        if (n == "skirt") return skirt_ext;
        return std::string();
    });
}

rx::Scene* x4_scene(const std::string& json) {
    rx::Scene* sc = new rx::Scene(json);
    MiyuraRigX4Prim p = plane(0.5);
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_x4_prims(sc->ctx.c, &p, 1, &e) == MIYURA_RIG_OK);
    return sc;
}

bool session_steps(rx::Scene& sc, int n) {
    MiyuraRigSessionConfig cfg = rx::make_cfg(MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    MiyuraRigSession* s = nullptr;
    MiyuraRigError e = new_err();
    if (miyura_rig_session_create(sc.ctx.c, &cfg, &s, &e) != MIYURA_RIG_OK || !s) {
        std::fprintf(stderr, "    session_create code %u field_code 0x%x path %s\n", e.code, e.reserved0, e.path);
        return false;
    }
    bool ok = true;
    rx::CoreDriver d(s->inst, sc.model(), sc.skel());
    for (int i = 0; i < n; ++i) ok = ok && d.step(s->inst) == MIYURA_OK;
    miyura_rig_session_destroy(s);
    return ok;
}

std::string export_text(MiyuraRigContext* c) {
    MiyuraRigAssetExportOptions o{};
    o.struct_size = sizeof o;
    MiyuraRigError e = new_err();
    size_t n = 0;
    CHECK(miyura_rig_export_asset(c, &o, nullptr, 0, &n, &e) == MIYURA_RIG_ERR_BUFFER_TOO_SMALL);
    std::vector<char> buf(n + 1);
    CHECK(miyura_rig_export_asset(c, &o, buf.data(), buf.size(), &n, &e) == MIYURA_RIG_OK);
    return std::string(buf.data(), n);
}

// 资产读入后再导出，与原文逐字节相同；返回读入后的模型
const BuiltModel* reload(const rx::Scene& sc, const std::string& text, rs::Ctx& y) {
    y.conv_identity();
    rs::Synth syn = sc.syn;
    y.skeleton(syn);
    MiyuraRigAssetImportOptions o{};
    CHECK(miyura_rig_asset_import_options_default(&o) == MIYURA_RIG_OK);
    MiyuraRigError e = new_err();
    const MiyuraRigStatus ls = miyura_rig_load_asset(y.c, text.data(), text.size(), &o, &e);
    if (ls != MIYURA_RIG_OK) std::fprintf(stderr, "    load_asset %d code %u path %s\n", static_cast<int>(ls), e.code, e.path);
    CHECK(ls == MIYURA_RIG_OK);
    if (ls != MIYURA_RIG_OK) return nullptr;
    CHECK(export_text(y.c) == text);
    return y.c->model.built.get();
}

}  // namespace

// ------------------------------------------------------------------ K6：X4 第 3 / 4 版
TEST(p4b_x4_sections_write_v3) {
    std::unique_ptr<rx::Scene> base(x4_scene(presets("")));
    CHECK(base->build() == MIYURA_RIG_OK);
    const BuiltModel::ExtBlockOut* b0 = blk(base->model(), 4);
    CHECK(b0 && b0->version == 1u && u32(b0->bytes, 12) == 0u);
    // 显式 0 截面：仍为第 1 版且逐字节相同（中性）
    std::unique_ptr<rx::Scene> zero(x4_scene(presets("", "{\"x4\":{\"section_ax\":0,\"section_az\":0}}")));
    CHECK(zero->build() == MIYURA_RIG_OK && blk(zero->model(), 4)->bytes == b0->bytes && blk(zero->model(), 4)->version == 1u);
    // 裙链截面：第 3 版，记录 (chain, node) 升序
    std::unique_ptr<rx::Scene> sc(x4_scene(presets("", "{\"x4\":{\"section_ax\":0.03,\"section_az\":0.02}}")));
    CHECK(sc->build() == MIYURA_RIG_OK);
    const BuiltModel::ExtBlockOut* b = blk(sc->model(), 4);
    CHECK(b && b->version == 3u);
    if (!b) return;
    const uint32_t K = u32(b->bytes, 4), M = u32(b->bytes, 8), S = u32(b->bytes, 12);
    CHECK(M == 0u && S > 0u);
    CHECK(b->bytes.size() == 16u + 60u * K + 12u * M + 16u * S);
    uint32_t pc = 0, pn = 0;
    for (uint32_t q = 0; q < S; ++q) {
        const size_t o = 16u + 60u * K + 16u * q;
        const uint32_t ch = u32(b->bytes, o), nd = u32(b->bytes, o + 4);
        CHECK(ch <= 3u && nd >= 1u && nd < sc->model().layout[ch].node_count);
        if (q) CHECK(ch > pc || (ch == pc && nd > pn));
        pc = ch;
        pn = nd;
        CHECK(f32(b->bytes, o + 8) == 0.03f && f32(b->bytes, o + 12) == 0.02f);
    }
    CHECK(session_steps(*sc, 10));
}

TEST(p4b_x4_keep_bits_write_v4_and_require_geom_keep) {
    std::unique_ptr<rx::Scene> sc(x4_scene(presets("{\"x4\":{\"geom_keep\":1,\"post_hinge_geom\":1,\"final_vel_clamp\":1}}")));
    CHECK(sc->build() == MIYURA_RIG_OK);
    const BuiltModel::ExtBlockOut* b = blk(sc->model(), 4);
    CHECK(b && b->version == 4u);
    if (b) {
        const uint32_t K = u32(b->bytes, 4);
        CHECK(u32(b->bytes, 8) == 1u && u32(b->bytes, 12) == 0u);
        CHECK(u32(b->bytes, 16 + 60 * K) == 4u && u32(b->bytes, 16 + 60 * K + 8) == (1u | 4u | 16u));
    }
    CHECK(session_steps(*sc, 10));
    // geom_keep 只开位 0、1：仍为第 2 版
    std::unique_ptr<rx::Scene> v2(x4_scene(presets("{\"x4\":{\"geom_keep\":1}}")));
    CHECK(v2->build() == MIYURA_RIG_OK && blk(v2->model(), 4)->version == 2u);
    // 位 2..4 无 geom_keep：拒收（核心 0x0065 的 rig 侧预检）
    std::unique_ptr<rx::Scene> bad(x4_scene(presets("{\"x4\":{\"body_guard\":1}}")));
    MiyuraRigError e = new_err();
    CHECK(bad->build(MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST, &e) != MIYURA_RIG_OK);
    CHECK_EQ(e.code, static_cast<uint32_t>(MIYURA_RIG_CODE_OUT_OF_RANGE));
    CHECK(e.chain_index == 4);
}

TEST(p4b_x4_v4_asset_roundtrip) {
    std::unique_ptr<rx::Scene> sc(x4_scene(presets("{\"x4\":{\"geom_keep\":1,\"body_guard\":1}}",
                                                   "{\"x4\":{\"section_ax\":0.03}}")));
    CHECK(sc->build() == MIYURA_RIG_OK);
    const BuiltModel::ExtBlockOut* b = blk(sc->model(), 4);
    CHECK(b && b->version == 4u);
    rs::Ctx y;
    const BuiltModel* im = reload(*sc, export_text(sc->ctx.c), y);
    CHECK(im && blk(*im, 4) && blk(*im, 4)->version == 4u && blk(*im, 4)->bytes == b->bytes);
}

// ------------------------------------------------------------------ K2：构建位 GROUND_FINAL_CLAMP
TEST(p4b_build_bit_ground_final_clamp) {
    std::unique_ptr<rx::Scene> sc(new rx::Scene(presets("")));
    CHECK(sc->build(MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST | MIYURA_RIG_BUILD_GROUND_FINAL_CLAMP | MIYURA_RIG_BUILD_HINGE_YIELD) ==
          MIYURA_RIG_OK);
    for (const MiyuraChainDescEx& x : sc->model().chains_ex)
        CHECK((x.flags & (MIYURA_CHAIN_FLAG_GROUND_FINAL_CLAMP | MIYURA_CHAIN_FLAG_HINGE_YIELD)) ==
              (MIYURA_CHAIN_FLAG_GROUND_FINAL_CLAMP | MIYURA_CHAIN_FLAG_HINGE_YIELD));
    CHECK(session_steps(*sc, 10));
    std::unique_ptr<rx::Scene> off(new rx::Scene(presets("")));
    CHECK(off->build() == MIYURA_RIG_OK);
    for (const MiyuraChainDescEx& x : off->model().chains_ex) CHECK((x.flags & MIYURA_CHAIN_FLAG_GROUND_FINAL_CLAMP) == 0u);
}

// ------------------------------------------------------------------ K3：节点排除掩码
TEST(p4b_collider_node_mask_build_and_asset) {
    std::unique_ptr<rx::Scene> sc(new rx::Scene(presets("")));
    CHECK(sc->build() == MIYURA_RIG_OK);
    // 链 0 选中的第一个碰撞体
    const MiyuraRigContext* cc = sc->ctx.c;
    uint32_t prim = 0xFFFFFFFFu;
    for (const SelEntry& e : cc->model.sel[0].entries)
        if (e.status == MIYURA_RIG_SEL_KEPT) {
            prim = e.collider;
            break;
        }
    CHECK(prim != 0xFFFFFFFFu);
    if (prim == 0xFFFFFFFFu) return;
    // 无设置：Tier 4 指针为空
    CHECK(sc->model().chains_ex[0].primary_collider_node_exclude_mask == nullptr);
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_collider_node_mask(sc->ctx.c, 0, prim, 0x6ull, &e) == MIYURA_RIG_OK);
    uint64_t got = 0;
    CHECK(miyura_rig_get_collider_node_mask(sc->ctx.c, 0, prim, &got) == MIYURA_RIG_OK && got == 0x6ull);
    CHECK(miyura_rig_set_collider_node_mask(sc->ctx.c, 99, prim, 1, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK(sc->build() == MIYURA_RIG_OK);
    const MiyuraChainDescEx& x = sc->model().chains_ex[0];
    CHECK(x.base.struct_size == 216u && x.primary_collider_node_exclude_mask != nullptr);
    if (x.primary_collider_node_exclude_mask) CHECK(x.primary_collider_node_exclude_mask[0] == 0x6ull);
    CHECK(sc->model().chains_ex[1].primary_collider_node_exclude_mask == nullptr);
    CHECK(session_steps(*sc, 10));
    const std::string text = export_text(sc->ctx.c);
    CHECK(text.find("\"node_exclude_mask\":\"0000000000000006\"") != std::string::npos);
    rs::Ctx y;
    const BuiltModel* im = reload(*sc, text, y);
    CHECK(im && !im->node_mask.empty() && im->node_mask[0][0] == 0x6ull);
    // 清除：回到空指针，导出不再含该键
    CHECK(miyura_rig_set_collider_node_mask(sc->ctx.c, 0, prim, 0, &e) == MIYURA_RIG_OK);
    CHECK(sc->build() == MIYURA_RIG_OK && sc->model().chains_ex[0].primary_collider_node_exclude_mask == nullptr);
    CHECK(export_text(sc->ctx.c).find("node_exclude_mask") == std::string::npos);
}

// ------------------------------------------------------------------ K5：X11
TEST(p4b_x11_block_layout_and_asset) {
    std::unique_ptr<rx::Scene> off(new rx::Scene(presets("{\"x11\":{\"enabled\":0}}")));
    CHECK(off->build() == MIYURA_RIG_OK && blk(off->model(), 11) == nullptr);  // 全 0：不启用
    std::unique_ptr<rx::Scene> sc(new rx::Scene(presets("{\"x11\":{\"enabled\":1,\"skip_c4_segments\":1}}",
                                                        "{\"x11\":{\"enabled\":1}}")));
    MiyuraRigError e = new_err();
    const MiyuraRigStatus st = sc->build(MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST, &e);
    CHECK(st == MIYURA_RIG_OK);
    const BuiltModel::ExtBlockOut* b = st == MIYURA_RIG_OK ? blk(sc->model(), 11) : nullptr;
    CHECK(b && b->version == 1u);
    if (!b) return;
    CHECK(b->bytes.size() == 16u + 8u * 5u && u32(b->bytes, 0) == 56u && u32(b->bytes, 4) == 5u);
    CHECK(u32(b->bytes, 8) == 0u && u32(b->bytes, 12) == 0u);
    for (uint32_t k = 0; k < 5; ++k) {
        CHECK(u32(b->bytes, 16 + 8 * k) == k);
        CHECK(u32(b->bytes, 20 + 8 * k) == (k == 4 ? 1u : 0u));
    }
}

// ------------------------------------------------------------------ K1：X12
TEST(p4b_x12_block_layout_steps_and_auto_neutral) {
    std::unique_ptr<rx::Scene> sc(new rx::Scene(presets("", "{\"x12\":{\"mode\":2,\"ext_length\":0.05,\"proxy_radius\":0.01}}")));
    CHECK(sc->build() == MIYURA_RIG_OK);
    const BuiltModel::ExtBlockOut* b = blk(sc->model(), 12);
    CHECK(b && b->version == 1u);
    if (b) {
        CHECK(b->bytes.size() == 16u + 28u * 4u && u32(b->bytes, 4) == 4u);
        for (uint32_t k = 0; k < 4; ++k) {
            const size_t o = 16 + 28 * k;
            CHECK(u32(b->bytes, o) == k && u32(b->bytes, o + 4) == 2u && u32(b->bytes, o + 8) == 3u);
            CHECK(f32(b->bytes, o + 12) == 0.05f && f32(b->bytes, o + 16) == 0.01f);
            CHECK(f32(b->bytes, o + 20) == 0.25f && f32(b->bytes, o + 24) == 1.0f);
        }
    }
    CHECK(session_steps(*sc, 10));
    rs::Ctx y;
    const BuiltModel* im = reload(*sc, export_text(sc->ctx.c), y);
    CHECK(im && blk(*im, 12) && b && blk(*im, 12)->bytes == b->bytes);
    // auto_ext_length 且无蒙皮推导值：记录中性（mode 0），实例不启用 X12
    std::unique_ptr<rx::Scene> au(new rx::Scene(presets("", "{\"x12\":{\"mode\":2,\"auto_ext_length\":1}}")));
    CHECK(au->build() == MIYURA_RIG_OK && blk(au->model(), 12) == nullptr);
    // mode 0：不启用
    std::unique_ptr<rx::Scene> m0(new rx::Scene(presets("", "{\"x12\":{\"mode\":0}}")));
    CHECK(m0->build() == MIYURA_RIG_OK && blk(m0->model(), 12) == nullptr);
}

TFW_MAIN()
