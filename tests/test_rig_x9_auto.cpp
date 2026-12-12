// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// [T6] X9 自动配置：类别到掩码的映射、PMX 尊重作者设定、静止零穿插门禁、用户显式配置优先。
#include <cmath>
#include <cstring>
#include <string>
#include <vector>

#include "context.h"
#include "rig_synth.h"
#include "rigmodel.h"
#include "miyura_rig/miyura_rig.h"
#include "tfw.h"
#include "x9_auto.h"

using namespace miyura_rig;
using rs::new_err;

namespace {

constexpr double kPi = 3.14159265358979323846;

struct Rec {
    uint32_t group, coll, first, flags;
    float scale;
};
struct X9Block {
    bool present = false;
    uint32_t iters = 0;
    float stiff = 0;
    std::vector<Rec> rec;
};

uint32_t rd_u(const std::vector<uint8_t>& b, size_t o) {
    uint32_t v;
    std::memcpy(&v, &b[o], 4);
    return v;
}
float rd_f(const std::vector<uint8_t>& b, size_t o) {
    float v;
    std::memcpy(&v, &b[o], 4);
    return v;
}

X9Block read_x9(const BuiltModel& bm) {
    X9Block x;
    for (const auto& blk : bm.ext_blocks) {
        if (blk.id != 9) continue;
        x.present = true;
        x.iters = rd_u(blk.bytes, 8);
        x.stiff = rd_f(blk.bytes, 12);
        const uint32_t C = rd_u(blk.bytes, 4);
        for (uint32_t i = 0; i < C; ++i) {
            const size_t o = 16 + 20 * static_cast<size_t>(i);
            x.rec.push_back({rd_u(blk.bytes, o), rd_u(blk.bytes, o + 4), rd_u(blk.bytes, o + 8), rd_u(blk.bytes, o + 12), rd_f(blk.bytes, o + 16)});
        }
    }
    return x;
}

std::string preset_name(const rs::Ctx& c, const BuiltModel& bm, uint32_t mi) {
    return c.c->presets.presets[static_cast<size_t>(c.c->model.chains[bm.src_of_model[mi]].preset_index)].name;
}

// 裙摆 4 链（髋部向下外张）+ 发链（头发预设名 long_hair 的名字命中）+ 可选飘带（accessory，>= 4 节）。
// hair_dx / hair_y：发链的水平位置与起始高度，用来构造“静止就贴近裙摆”的场景。
struct GScene {
    rs::Ctx ctx;
    rs::Synth syn;
    int hips = 0;

    GScene(double hair_x, double hair_y, bool ribbon, const std::string& presets_json = std::string(), double hdx = 0.0, double hdy = -1.0) {
        ctx.conv_identity();
        ctx.load_rules_file();
        ctx.load_presets(presets_json.empty() ? rs::test_presets_json() : presets_json);
        const int ref = syn.add("ref", -1, 0, 0, 0, 1, 0, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        hips = syn.add("hips", ref, 0, 1, 0, 0, 1.1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int spine = syn.add("spine", hips, 0, 1.1, 0, 0, 1.4, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int head = syn.add("head", spine, 0, 1.4, 0, 0, 1.65, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        for (int i = 0; i < 4; ++i) {
            const double a = 2.0 * kPi * i / 4.0;
            double d[3] = {0.25 * std::cos(a), -1.0, 0.25 * std::sin(a)};
            double h[3] = {0.15 * std::cos(a), 1.0, 0.15 * std::sin(a)};
            const double dl = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
            int p = hips;
            for (int k = 0; k < 3; ++k) {
                const std::string nm = "skirt_" + std::to_string(i) + "_" + std::to_string(k + 1);
                p = syn.add_dir(nm.c_str(), p, h, d, 0.1);
                for (int c = 0; c < 3; ++c) h[c] += d[c] / dl * 0.1;
            }
        }
        {
            const double dn[3] = {hdx, hdy, 0};
            double h[3] = {hair_x, hair_y, 0};
            int p = head;
            for (int k = 0; k < 4; ++k) {
                const std::string nm = "ponytail_" + std::to_string(k + 1);
                p = syn.add_dir(nm.c_str(), p, h, dn, 0.1);
                h[0] += hdx * 0.1;
                h[1] += hdy * 0.1;
            }
        }
        if (ribbon) {  // 名字不命中任何头发 / 裙规则，经拓扑兜底成饰品；4 骨 = 5 节点
            const double dn[3] = {0, -1, 0};
            double h[3] = {-0.6, 1.2, 0};
            int p = hips;
            for (int k = 0; k < 4; ++k) {
                const std::string nm = "ribbon_" + std::to_string(k + 1);
                p = syn.add_dir(nm.c_str(), p, h, dn, 0.08);
                h[1] -= 0.08;  // 总长 0.32 m <= 0.35 m：不触发“长柔饰品升级为长发”
            }
        }
        ctx.skeleton(syn);
        ctx.accept_suggestions();
        ctx.discover_group();
        MiyuraRigBuildOptions bo{};
        bo.struct_size = sizeof bo;
        bo.flags = MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST;
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_build_model(ctx.c, &bo, &e) == MIYURA_RIG_OK);
    }
    const BuiltModel& model() const { return *ctx.c->model.built; }
};

}  // namespace

TEST(x9_auto_category_mapping) {
    CHECK(x9_category("long_hair", 5) == X9_HAIR);
    CHECK(x9_category("ponytail", 2) == X9_HAIR);
    CHECK(x9_category("short_hair", 3) == X9_HAIR);
    CHECK(x9_category("skirt", 3) == X9_SKIRT);
    CHECK(x9_category("ribbon", 3) == X9_RIBBON);
    CHECK(x9_category("accessory", 4) == X9_RIBBON);
    CHECK(x9_category("accessory", 3) == X9_NONE);  // 短饰品不参与
    CHECK(x9_category("breast", 6) == X9_NONE);
    CHECK(x9_category("default", 6) == X9_NONE);
}

TEST(x9_auto_masks_scales_and_instance_values) {
    GScene s(0.4, 1.55, true);
    const BuiltModel& bm = s.model();
    const X9Block x = read_x9(bm);
    CHECK(x.present);
    CHECK(x.iters == 3 && std::fabs(x.stiff - 1.0f) < 1e-6f);
    CHECK(x.rec.size() == bm.chains.size());
    uint32_t hair = 0, skirt = 0, ribbon = 0;
    for (uint32_t mi = 0; mi < x.rec.size(); ++mi) {
        const std::string n = preset_name(s.ctx, bm, mi);
        const Rec& r = x.rec[mi];
        const uint32_t nodes = bm.chains[mi].node_count;
        if (n == "ponytail") {
            ++hair;
            CHECK(r.group == (1u << 16) && r.coll == ((1u << 17) | (1u << 18)) && (r.flags & 1u) && r.scale == 1.0f);
        } else if (n == "skirt") {
            ++skirt;
            CHECK(r.group == (1u << 17) && r.coll == ((1u << 16) | (1u << 18)) && (r.flags & 1u));
            CHECK(r.scale >= 1.5f - 1e-6f && r.scale <= 3.5f + 1e-6f);
        } else if (n == "accessory" && nodes >= 4) {
            ++ribbon;
            CHECK(r.group == (1u << 18) && r.coll == ((1u << 17) | (1u << 16)) && (r.flags & 1u));
        } else {
            CHECK(r.group == 0 && r.coll == 0);
        }
        CHECK(r.group <= 0xFFFFFFu && r.coll <= 0xFFFFFFu);  // 24 位
    }
    CHECK(hair == 1 && skirt == 4 && ribbon == 1);
}

TEST(x9_auto_user_explicit_config_wins) {
    // 预设里显式给了 x9（即使只给了 ponytail 一条）：该链用用户值，不再自动；实例级用户值优先于自动值
    std::string s = "{\"schema_version\":1,\"presets\":[";
    const char* names[] = {"skirt", "long_hair", "short_hair", "ponytail", "accessory", "breast", "default"};
    for (int i = 0; i < 7; ++i) {
        if (i) s += ",";
        std::string o = rs::preset_obj(names[i], i == 0 ? 1 : 0, 0.004, 1.2);
        if (std::string(names[i]) == "ponytail") {
            o.pop_back();
            o += ",\"extensions\":{\"x9\":{\"group_mask\":65536,\"collide_mask\":131072,\"radius_scale\":2}}}";
        }
        s += o;
    }
    s += "]}";
    GScene g(0.4, 1.55, false, s);
    MiyuraRigError e = new_err();
    float v = 4.0f;
    CHECK(miyura_rig_set_extension_param(g.ctx.c, 9, "iteration_count", 15, &v, 1, &e) == MIYURA_RIG_OK);
    {
        MiyuraRigBuildOptions bo{};
        bo.struct_size = sizeof bo;
        bo.flags = MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST;
        CHECK(miyura_rig_build_model(g.ctx.c, &bo, &e) == MIYURA_RIG_OK);
    }
    const BuiltModel& bm = g.model();
    const X9Block x = read_x9(bm);
    CHECK(x.present);
    CHECK(x.iters == 4);                        // 用户设置的迭代数
    CHECK(std::fabs(x.stiff - 1.0f) < 1e-6f);   // 未设置的刚度仍取自动值
    for (uint32_t mi = 0; mi < x.rec.size(); ++mi) {
        const std::string n = preset_name(g.ctx, bm, mi);
        if (n == "ponytail") CHECK(x.rec[mi].group == 65536 && x.rec[mi].coll == 131072 && x.rec[mi].first == 1 && !(x.rec[mi].flags & 1u) && x.rec[mi].scale == 2.0f);
        if (n == "skirt") CHECK(x.rec[mi].group == (1u << 17));  // 其他链仍走自动
    }
    // 用户把刚度设为 +0：整体关闭
    v = 0.0f;
    CHECK(miyura_rig_set_extension_param(g.ctx.c, 9, "repulsion_stiffness", 19, &v, 1, &e) == MIYURA_RIG_OK);
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    bo.flags = MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST;
    CHECK(miyura_rig_build_model(g.ctx.c, &bo, &e) == MIYURA_RIG_OK);
    CHECK(!read_x9(g.model()).present);
}

TEST(x9_auto_rest_gate_clears_hair_target_when_overlapping_skirt) {
    // 发链与裙链 0 交叉、静止间距远小于 R 之和 + 2 mm，且重叠不局限在根部：first_depth 救不了，整条发链被清除对裙的目标位
    // -> 没有互撞对 -> X9 不启用（不会在第 0 帧把发束弹开）
    GScene g(0.19, 1.0, false);
    const X9Block x = read_x9(g.model());
    if (x.present)
        for (uint32_t mi = 0; mi < x.rec.size(); ++mi)
            if (preset_name(g.ctx, g.model(), mi) == "ponytail") CHECK(x.rec[mi].coll == 0);
    CHECK(!x.present);
    // 发链离裙足够远：保留
    GScene far(0.4, 1.55, false);
    CHECK(read_x9(far.model()).present);
}

TEST(x9_auto_rest_gate_prefers_first_depth_for_root_overlap) {
    // 发链水平伸出，只有根段（节点 0-1）贴着裙摆根：用 first_depth 躲开根段，保留对裙的目标位
    GScene g(0.17, 1.0, false, std::string(), 1.0, 0.0);
    const BuiltModel& bm = g.model();
    const X9Block x = read_x9(bm);
    CHECK(x.present);
    bool seen = false;
    for (uint32_t mi = 0; mi < x.rec.size(); ++mi)
        if (preset_name(g.ctx, bm, mi) == "ponytail") {
            seen = true;
            CHECK((x.rec[mi].coll & (1u << 17)) != 0);
            CHECK(x.rec[mi].first >= 2);
        }
    CHECK(seen);
}

// ------------------------------------------------------------------ PMX：尊重作者的碰撞设定
namespace {
constexpr uint32_t kHeadGroup = 1, kHipsGroup = 2, kSkirtGroup = 3, kHairGroup = 4;

MiyuraRigPhysicsBody body(uint32_t bone, uint32_t kind, uint32_t shape, uint32_t group, uint32_t mask, double s0, double s1,
                          const double* rest, double cx) {
    MiyuraRigPhysicsBody b;
    std::memset(&b, 0, sizeof b);
    b.bone = bone;
    b.kind = kind;
    b.shape = shape;
    b.group = group;
    b.ignore_mask = mask;
    b.size[0] = s0;
    b.size[1] = s1;
    // 世界矩阵 = 骨静止矩阵 * 平移 (cx, 0, 0)
    for (int r = 0; r < 4; ++r)
        for (int k = 0; k < 4; ++k) b.world_matrix[4 * r + k] = rest[4 * r + k];
    for (int r = 0; r < 3; ++r) b.world_matrix[4 * r + 3] += rest[4 * r + 0] * cx;
    return b;
}

// skirt_mask_hair：裙刚体的忽略掩码是否包含头发组；extra_build_flags：可传 MIYURA_RIG_BUILD_PMX_STRICT_X9_MASK
uint32_t pmx_x9_collide_of_skirt(bool skirt_ignores_hair, uint32_t extra_build_flags = 0u) {
    rs::Ctx ctx;
    rs::Synth syn;
    ctx.conv_identity();
    ctx.load_rules_file();
    ctx.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
    const int root = syn.add("root", -1, 0, 0, 0, 0, 1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int hips = syn.add("hips", root, 0, 0.875, 0, 0, 1.0, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int head = syn.add("head", root, 0, 1.5, 0, 0, 1.7, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    int hair[3][3], skirt[4][3];
    for (int s = 0; s < 3; ++s) {
        const double a = 2.0 * kPi * s / 3.0, hx = 0.06 * std::cos(a), hz = 0.06 * std::sin(a);
        int p = head;
        for (int k = 0; k < 3; ++k) {
            const std::string nm = "hair_" + std::to_string(s) + "_" + std::to_string(k);
            const double y = 1.62 - 0.08 * k;
            p = syn.add(nm.c_str(), p, hx, y, hz, hx, y - 0.08, hz);
            hair[s][k] = p;
        }
    }
    for (int i = 0; i < 4; ++i) {
        const double a = 2.0 * kPi * i / 4.0;
        double d[3] = {0.25 * std::cos(a), -1.0, 0.25 * std::sin(a)};
        double h[3] = {0.15 * std::cos(a), 1.0, 0.15 * std::sin(a)};
        const double dl = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
        int p = hips;
        for (int k = 0; k < 3; ++k) {
            const std::string nm = "skirt_" + std::to_string(i) + "_" + std::to_string(k + 1);
            p = syn.add_dir(nm.c_str(), p, h, d, 0.1);
            skirt[i][k] = p;
            for (int c = 0; c < 3; ++c) h[c] += d[c] / dl * 0.1;
        }
    }
    syn.build();
    const std::vector<double>& M = syn.mats;
    std::vector<MiyuraRigPhysicsBody> bodies;
    std::vector<MiyuraRigPhysicsJoint> joints;
    bodies.push_back(body(static_cast<uint32_t>(head), MIYURA_RIG_PBODY_STATIC, MIYURA_RIG_SHAPE_SPHERE, kHeadGroup, 0, 0.125, 0, &M[static_cast<size_t>(head) * 16], 0.125));
    bodies.push_back(body(static_cast<uint32_t>(hips), MIYURA_RIG_PBODY_STATIC, MIYURA_RIG_SHAPE_SPHERE, kHipsGroup, 0, 0.1, 0, &M[static_cast<size_t>(hips) * 16], 0.0));
    uint32_t hb[3][3], sb[4][3];
    for (int s = 0; s < 3; ++s)
        for (int k = 0; k < 3; ++k) {
            hb[s][k] = static_cast<uint32_t>(bodies.size());
            bodies.push_back(body(static_cast<uint32_t>(hair[s][k]), MIYURA_RIG_PBODY_DYNAMIC, MIYURA_RIG_SHAPE_SPHERE, kHairGroup, 1u << kHeadGroup, 0.02, 0,
                                  &M[static_cast<size_t>(hair[s][k]) * 16], 0.0));
        }
    for (int i = 0; i < 4; ++i)
        for (int k = 0; k < 3; ++k) {
            sb[i][k] = static_cast<uint32_t>(bodies.size());
            const uint32_t mask = (1u << kHeadGroup) | (skirt_ignores_hair ? (1u << kHairGroup) : 0u);
            bodies.push_back(body(static_cast<uint32_t>(skirt[i][k]), MIYURA_RIG_PBODY_DYNAMIC, MIYURA_RIG_SHAPE_SPHERE, kSkirtGroup, mask, 0.025, 0,
                                  &M[static_cast<size_t>(skirt[i][k]) * 16], 0.0));
        }
    for (int s = 0; s < 3; ++s) {
        joints.push_back({0u, hb[s][0]});
        for (int k = 0; k < 2; ++k) joints.push_back({hb[s][k], hb[s][k + 1]});
    }
    for (int i = 0; i < 4; ++i) {
        joints.push_back({1u, sb[i][0]});
        for (int k = 0; k < 2; ++k) joints.push_back({sb[i][k], sb[i][k + 1]});
    }
    ctx.skeleton(syn);
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_physics_rig(ctx.c, bodies.data(), static_cast<uint32_t>(bodies.size()), joints.data(), static_cast<uint32_t>(joints.size()), 0, &e) ==
          MIYURA_RIG_OK);
    ctx.discover_group();
    MiyuraRigSelectOptions so{};
    so.struct_size = sizeof so;
    CHECK(miyura_rig_select_colliders(ctx.c, &so, &e) == MIYURA_RIG_OK);
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    bo.flags = MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST | extra_build_flags;
    CHECK(miyura_rig_build_model(ctx.c, &bo, &e) == MIYURA_RIG_OK);
    const BuiltModel& bm = *ctx.c->model.built;
    const X9Block x = read_x9(bm);
    if (!x.present) return 0;
    uint32_t any = 0;
    for (uint32_t mi = 0; mi < x.rec.size(); ++mi) {
        const std::string n = preset_name(ctx, bm, mi);
        if (n == "skirt") any |= x.rec[mi].coll;
    }
    return any | 0x80000000u;  // 高位 = 块存在
}
}  // namespace

TEST(x9_auto_pmx_respects_author_masks) {
    // PMX 低 16 位直映作者刚体组：头发组 4、裙组 3；作者允许时裙置 bit 4
    const uint32_t allowed = pmx_x9_collide_of_skirt(false);
    CHECK((allowed & 0x80000000u) && (allowed & (1u << kHairGroup)));
    // D1 默认行为：闭合 4 链裙环自动补齐外层头发 <-> 裙摆 X9（兼容 YYB 等在 Bullet 中禁用发-裙碰撞的 PMX 模型）
    const uint32_t d1_auto = pmx_x9_collide_of_skirt(true, 0u);
    CHECK((d1_auto & 0x80000000u) && (d1_auto & (1u << kHairGroup)));
    // 手动兜底开关 MIYURA_RIG_BUILD_PMX_STRICT_X9_MASK：严格尊重 PMX 作者禁撞掩码，不强开
    const uint32_t strict_denied = pmx_x9_collide_of_skirt(true, MIYURA_RIG_BUILD_PMX_STRICT_X9_MASK);
    CHECK(!(strict_denied & (1u << kHairGroup)));
}

// D1 + C：PMX 闭合裙环在作者禁用丝带-裙互撞时，自动为贴近裙外侧 4.5 cm 的外丝带补齐 X9 且保持 first_depth = 1（不被膨胀球误伤）；
// 同时静止深埋裙内的内飘带仍由 内层预检排除，绝不推出外裙。
TEST(x9_auto_pmx_d1_outer_ribbon_kept_and_inner_excluded) {
    rs::Ctx ctx;
    rs::Synth syn;
    ctx.conv_identity();
    ctx.load_rules_file();
    ctx.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
    const int root = syn.add("root", -1, 0, 0, 0, 0, 0.5, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int hips = syn.add("hips", root, 0, 0.85, 0, 0, 1.0, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int head = syn.add("head", hips, 0, 1.45, 0, 0, 1.65, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    int skirt[8][4], outer_rib[4], inner_rib[4];
    for (int i = 0; i < 8; ++i) {
        const double a = 2.0 * kPi * i / 8.0;
        double d[3] = {0.25 * std::cos(a), -1.0, 0.25 * std::sin(a)};
        double h[3] = {0.16 * std::cos(a), 0.92, 0.16 * std::sin(a)};
        const double dl = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
        int p = hips;
        for (int k = 0; k < 4; ++k) {
            p = syn.add_dir(("skirt_" + std::to_string(i) + "_" + std::to_string(k)).c_str(), p, h, d, 0.09);
            skirt[i][k] = p;
            for (int c = 0; c < 3; ++c) h[c] += d[c] / dl * 0.09;
        }
    }
    // 外丝带贴近裙 0 外侧 ~5 cm 沿同倾角下垂（旧 7 cm 膨胀球会误伤其 first_depth）
    {
        double d[3] = {0.25, -1.0, 0.0};
        double h[3] = {0.215, 0.92, 0.0};
        const double dl = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
        int p = hips;
        for (int k = 0; k < 4; ++k) {
            p = syn.add_dir(("ribbon_out_" + std::to_string(k)).c_str(), p, h, d, 0.09);
            outer_rib[k] = p;
            for (int c = 0; c < 3; ++c) h[c] += d[c] / dl * 0.09;
        }
    }
    // 内飘带深埋裙内（r = 0.04 m）
    {
        double d[3] = {0.0, -1.0, 0.0};
        double h[3] = {0.04, 0.90, 0.0};
        int p = hips;
        for (int k = 0; k < 4; ++k) {
            p = syn.add_dir(("ribbon_in_" + std::to_string(k)).c_str(), p, h, d, 0.08);
            inner_rib[k] = p;
            h[1] -= 0.08;
        }
    }
    syn.build();
    const std::vector<double>& M = syn.mats;
    std::vector<MiyuraRigPhysicsBody> bodies;
    std::vector<MiyuraRigPhysicsJoint> joints;
    bodies.push_back(body(static_cast<uint32_t>(hips), MIYURA_RIG_PBODY_STATIC, MIYURA_RIG_SHAPE_SPHERE, 1, 0, 0.08, 0, &M[static_cast<size_t>(hips) * 16], 0));
    bodies.push_back(body(static_cast<uint32_t>(head), MIYURA_RIG_PBODY_STATIC, MIYURA_RIG_SHAPE_SPHERE, 2, 0, 0.08, 0, &M[static_cast<size_t>(head) * 16], 0));
    uint32_t sb[8][4], ob[4], ib[4];
    // PMX 作者在掩码中完全禁用裙(组 7)与外丝带(组 8)、内飘带(组 9)的互撞
    const uint32_t ign_all_cloth = (1u << 1) | (1u << 2) | (1u << 7) | (1u << 8) | (1u << 9);
    for (int i = 0; i < 8; ++i)
        for (int k = 0; k < 4; ++k) {
            sb[i][k] = static_cast<uint32_t>(bodies.size());
            bodies.push_back(body(static_cast<uint32_t>(skirt[i][k]), MIYURA_RIG_PBODY_DYNAMIC, MIYURA_RIG_SHAPE_SPHERE, 7, ign_all_cloth, 0.012, 0,
                                  &M[static_cast<size_t>(skirt[i][k]) * 16], 0));
        }
    for (int k = 0; k < 4; ++k) {
        ob[k] = static_cast<uint32_t>(bodies.size());
        bodies.push_back(body(static_cast<uint32_t>(outer_rib[k]), MIYURA_RIG_PBODY_DYNAMIC, MIYURA_RIG_SHAPE_SPHERE, 8, ign_all_cloth, 0.011, 0,
                              &M[static_cast<size_t>(outer_rib[k]) * 16], 0));
        ib[k] = static_cast<uint32_t>(bodies.size());
        bodies.push_back(body(static_cast<uint32_t>(inner_rib[k]), MIYURA_RIG_PBODY_DYNAMIC, MIYURA_RIG_SHAPE_SPHERE, 9, ign_all_cloth, 0.011, 0,
                              &M[static_cast<size_t>(inner_rib[k]) * 16], 0));
    }
    for (int i = 0; i < 8; ++i) {
        joints.push_back({0u, sb[i][0]});
        for (int k = 0; k < 3; ++k) joints.push_back({sb[i][k], sb[i][k + 1]});
    }
    joints.push_back({0u, ob[0]});
    joints.push_back({0u, ib[0]});
    for (int k = 0; k < 3; ++k) {
        joints.push_back({ob[k], ob[k + 1]});
        joints.push_back({ib[k], ib[k + 1]});
    }
    ctx.skeleton(syn);
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_physics_rig(ctx.c, bodies.data(), static_cast<uint32_t>(bodies.size()), joints.data(), static_cast<uint32_t>(joints.size()), 0, &e) == MIYURA_RIG_OK);
    ctx.discover_group();
    MiyuraRigSelectOptions so{};
    so.struct_size = sizeof so;
    CHECK(miyura_rig_select_colliders(ctx.c, &so, &e) == MIYURA_RIG_OK);
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    bo.flags = MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST;
    CHECK(miyura_rig_build_model(ctx.c, &bo, &e) == MIYURA_RIG_OK);
    const BuiltModel& bm = *ctx.c->model.built;
    const X9Block x = read_x9(bm);
    CHECK(x.present);
    int seen_out = 0, seen_in = 0;
    for (uint32_t mi = 0; mi < x.rec.size(); ++mi) {
        const std::string rn = ctx.c->model.skel.bones[ctx.c->model.chains[bm.src_of_model[mi]].bones[0]].name;
        if (rn == "ribbon_out_0") {
            ++seen_out;
            CHECK((x.rec[mi].coll & (1u << 7)) != 0u);  // D1 自动补齐外丝带 <-> 闭合裙环
            CHECK(x.rec[mi].first == 1u);               // C 保住首节不被膨胀球误伤
        } else if (rn == "ribbon_in_0") {
            ++seen_in;
            CHECK((x.rec[mi].coll & (1u << 7)) == 0u);  // 内层预检排除裙内飘带
        }
    }
    CHECK(seen_out == 1 && seen_in == 1);
}

// D1 闭合裙环强开互撞只作用于长链（n >= 4 或总长 >= 0.15 m）；短链（< 4 节点且 < 15 cm）尊重作者禁撞掩码，
// 作者已放行的短链仍互撞，长飘带与“节点少但够长”的链仍由 D1 补齐
TEST(x9_auto_pmx_d1_short_chain_gate_respects_author_mask) {
    rs::Ctx ctx;
    rs::Synth syn;
    ctx.conv_identity();
    ctx.load_rules_file();
    ctx.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
    const int root = syn.add("root", -1, 0, 0, 0, 0, 0.5, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int hips = syn.add("hips", root, 0, 0.85, 0, 0, 1.0, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int head = syn.add("head", hips, 0, 1.45, 0, 0, 1.65, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    int skirt[8][4];
    for (int i = 0; i < 8; ++i) {
        const double a = 2.0 * kPi * i / 8.0;
        double d[3] = {0.25 * std::cos(a), -1.0, 0.25 * std::sin(a)};
        double h[3] = {0.16 * std::cos(a), 0.92, 0.16 * std::sin(a)};
        const double dl = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
        int p = hips;
        for (int k = 0; k < 4; ++k) {
            p = syn.add_dir(("skirt_" + std::to_string(i) + "_" + std::to_string(k)).c_str(), p, h, d, 0.09);
            skirt[i][k] = p;
            for (int c = 0; c < 3; ++c) h[c] += d[c] / dl * 0.09;
        }
    }
    // 四条贴裙外侧 ~5 cm 的外层链（方位 0° / 90° / 180° / 270°）：
    //   A 短链被作者屏蔽裙组（2 骨 x 0.04 m = 0.08 m）  B 短链作者放行裙组（同尺寸）
    //   C 长飘带 4 骨 x 0.09 m，作者屏蔽裙组           D 2 骨 x 0.09 m = 0.18 m（节点少但够长），作者屏蔽裙组
    struct Ext {
        const char* name;
        int bones;
        double seg;
        uint32_t group;
        bool author_blocks_skirt;
    };
    const Ext ext[4] = {{"ext_a_", 2, 0.04, 8u, true}, {"ext_b_", 2, 0.04, 9u, false}, {"ext_c_", 4, 0.09, 10u, true}, {"ext_d_", 2, 0.09, 11u, true}};
    std::vector<int> eb[4];  // 每条外层链的骨
    for (int j = 0; j < 4; ++j) {
        const double a = 2.0 * kPi * j / 4.0;
        double d[3] = {0.25 * std::cos(a), -1.0, 0.25 * std::sin(a)};
        double h[3] = {0.215 * std::cos(a), 0.92, 0.215 * std::sin(a)};
        const double dl = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
        int p = hips;
        for (int k = 0; k < ext[j].bones; ++k) {
            p = syn.add_dir((std::string(ext[j].name) + std::to_string(k)).c_str(), p, h, d, ext[j].seg);
            eb[j].push_back(p);
            for (int c = 0; c < 3; ++c) h[c] += d[c] / dl * ext[j].seg;
        }
    }
    syn.build();
    const std::vector<double>& M = syn.mats;
    std::vector<MiyuraRigPhysicsBody> bodies;
    std::vector<MiyuraRigPhysicsJoint> joints;
    bodies.push_back(body(static_cast<uint32_t>(hips), MIYURA_RIG_PBODY_STATIC, MIYURA_RIG_SHAPE_SPHERE, 1, 0, 0.08, 0, &M[static_cast<size_t>(hips) * 16], 0));
    bodies.push_back(body(static_cast<uint32_t>(head), MIYURA_RIG_PBODY_STATIC, MIYURA_RIG_SHAPE_SPHERE, 2, 0, 0.08, 0, &M[static_cast<size_t>(head) * 16], 0));
    // 裙（组 7）屏蔽 A / C / D 所在组，放行 B（组 9）；B 也放行裙 -> 作者原掩码下 B <-> 裙已互撞
    const uint32_t skirt_ign = (1u << 1) | (1u << 2) | (1u << 7) | (1u << 8) | (1u << 10) | (1u << 11);
    for (int i = 0; i < 8; ++i)
        for (int k = 0; k < 4; ++k) {
            const uint32_t bi = static_cast<uint32_t>(bodies.size());
            bodies.push_back(body(static_cast<uint32_t>(skirt[i][k]), MIYURA_RIG_PBODY_DYNAMIC, MIYURA_RIG_SHAPE_SPHERE, 7, skirt_ign, 0.012, 0,
                                  &M[static_cast<size_t>(skirt[i][k]) * 16], 0));
            joints.push_back({k == 0 ? 0u : bi - 1u, bi});
        }
    for (int j = 0; j < 4; ++j) {
        const uint32_t ign = (1u << 1) | (1u << 2) | (ext[j].author_blocks_skirt ? (1u << 7) : 0u);
        for (int k = 0; k < ext[j].bones; ++k) {
            const uint32_t bi = static_cast<uint32_t>(bodies.size());
            const int bn = eb[j][static_cast<size_t>(k)];
            bodies.push_back(body(static_cast<uint32_t>(bn), MIYURA_RIG_PBODY_DYNAMIC, MIYURA_RIG_SHAPE_SPHERE, ext[j].group, ign, 0.011, 0,
                                  &M[static_cast<size_t>(bn) * 16], 0));
            joints.push_back({k == 0 ? 0u : bi - 1u, bi});
        }
    }
    ctx.skeleton(syn);
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_physics_rig(ctx.c, bodies.data(), static_cast<uint32_t>(bodies.size()), joints.data(), static_cast<uint32_t>(joints.size()), 0, &e) == MIYURA_RIG_OK);
    ctx.discover_group();
    MiyuraRigSelectOptions so{};
    so.struct_size = sizeof so;
    CHECK(miyura_rig_select_colliders(ctx.c, &so, &e) == MIYURA_RIG_OK);
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    bo.flags = MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST;
    CHECK(miyura_rig_build_model(ctx.c, &bo, &e) == MIYURA_RIG_OK);
    const BuiltModel& bm = *ctx.c->model.built;
    const X9Block x = read_x9(bm);
    CHECK(x.present);
    uint32_t ext_coll[4] = {0, 0, 0, 0}, skirt_coll_or = 0, skirt_coll_and = 0xFFFFFFFFu;
    int seen[4] = {0, 0, 0, 0}, n_skirt = 0;
    for (uint32_t mi = 0; mi < x.rec.size(); ++mi) {
        const std::string rn = ctx.c->model.skel.bones[ctx.c->model.chains[bm.src_of_model[mi]].bones[0]].name;
        for (int j = 0; j < 4; ++j)
            if (rn == std::string(ext[j].name) + "0") {
                ++seen[j];
                ext_coll[j] = x.rec[mi].coll;
            }
        if (rn.compare(0, 6, "skirt_") == 0) {
            ++n_skirt;
            skirt_coll_or |= x.rec[mi].coll;
            skirt_coll_and &= x.rec[mi].coll;
        }
    }
    CHECK(n_skirt == 8);
    for (int j = 0; j < 4; ++j) CHECK(seen[j] == 1);
    // A：短链被作者屏蔽 -> D1 不强开（双向都不含）
    CHECK((ext_coll[0] & (1u << 7)) == 0u);
    CHECK((skirt_coll_or & (1u << 8)) == 0u);
    // B：作者放行的短链保持互撞
    CHECK((ext_coll[1] & (1u << 7)) != 0u);
    CHECK((skirt_coll_and & (1u << 9)) != 0u);
    // C：长飘带（>= 4 节点）仍由 D1 补齐
    CHECK((ext_coll[2] & (1u << 7)) != 0u);
    CHECK((skirt_coll_and & (1u << 10)) != 0u);
    // D：节点少但总长 >= 0.15 m 仍由 D1 补齐
    CHECK((ext_coll[3] & (1u << 7)) != 0u);
    CHECK((skirt_coll_and & (1u << 11)) != 0u);
}

// PMX 同组防连坐：双马尾（组 4）与短链 D3（组 5）在中段重叠、长飘带 D2D（同组 5）不重叠 ->
// 只让短链 D3 单方退群，严禁清双马尾对组 5 的 target，确保双马尾 <-> D2D 互撞保持生效。
TEST(x9_auto_pmx_short_chain_opt_out_preserves_same_group_ribbon) {
    rs::Ctx ctx;
    rs::Synth syn;
    ctx.conv_identity();
    ctx.load_rules_file();
    ctx.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
    const int root = syn.add("root", -1, 0, 0, 0, 0, 1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int chest = syn.add("chest", root, 0, 1.2, 0, 0, 1.4, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int head = syn.add("head", chest, 0, 1.5, 0, 0, 1.7, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    // 长马尾（8 骨，组 4）：沿 y = 1.5 -> 0.7 下垂，位于 x = 0.2
    int hair[8];
    int p = head;
    for (int k = 0; k < 8; ++k) {
        p = syn.add(("ponytail_" + std::to_string(k)).c_str(), p, 0.2, 1.5 - 0.1 * k, 0, 0.2, 1.4 - 0.1 * k, 0);
        hair[k] = p;
    }
    // 短链 D3（1 骨，组 5）：紧贴马尾中段 y = 1.0（超过 1/3 链长，first_depth 救不了）
    const int d3 = syn.add("D3_0", chest, 0.2, 1.0, 0, 0.2, 0.92, 0);
    // 长飘带 D2D（5 骨，同在组 5）：远离马尾 x = 0.5
    int d2d[5];
    p = chest;
    for (int k = 0; k < 5; ++k) {
        p = syn.add(("D2D_" + std::to_string(k)).c_str(), p, 0.5, 1.2 - 0.1 * k, 0, 0.5, 1.1 - 0.1 * k, 0);
        d2d[k] = p;
    }
    syn.build();
    const std::vector<double>& M = syn.mats;
    std::vector<MiyuraRigPhysicsBody> bodies;
    std::vector<MiyuraRigPhysicsJoint> joints;
    bodies.push_back(body(static_cast<uint32_t>(head), MIYURA_RIG_PBODY_STATIC, MIYURA_RIG_SHAPE_SPHERE, 1, 0, 0.08, 0, &M[static_cast<size_t>(head) * 16], 0.0));
    bodies.push_back(body(static_cast<uint32_t>(chest), MIYURA_RIG_PBODY_STATIC, MIYURA_RIG_SHAPE_SPHERE, 2, 0, 0.08, 0, &M[static_cast<size_t>(chest) * 16], 0.0));
    uint32_t hb[8], db[5];
    for (int k = 0; k < 8; ++k) {
        hb[k] = static_cast<uint32_t>(bodies.size());
        bodies.push_back(body(static_cast<uint32_t>(hair[k]), MIYURA_RIG_PBODY_DYNAMIC, MIYURA_RIG_SHAPE_SPHERE, 4, (1u << 1) | (1u << 4), 0.03, 0, &M[static_cast<size_t>(hair[k]) * 16], 0.0));
    }
    const uint32_t d3b = static_cast<uint32_t>(bodies.size());
    bodies.push_back(body(static_cast<uint32_t>(d3), MIYURA_RIG_PBODY_DYNAMIC, MIYURA_RIG_SHAPE_SPHERE, 5, (1u << 2) | (1u << 5), 0.02, 0, &M[static_cast<size_t>(d3) * 16], 0.0));
    for (int k = 0; k < 5; ++k) {
        db[k] = static_cast<uint32_t>(bodies.size());
        bodies.push_back(body(static_cast<uint32_t>(d2d[k]), MIYURA_RIG_PBODY_DYNAMIC, MIYURA_RIG_SHAPE_SPHERE, 5, (1u << 2) | (1u << 5), 0.025, 0, &M[static_cast<size_t>(d2d[k]) * 16], 0.0));
    }
    joints.push_back({0u, hb[0]});
    for (int k = 0; k < 7; ++k) joints.push_back({hb[k], hb[k + 1]});
    joints.push_back({1u, d3b});
    joints.push_back({1u, db[0]});
    for (int k = 0; k < 4; ++k) joints.push_back({db[k], db[k + 1]});
    ctx.skeleton(syn);
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_physics_rig(ctx.c, bodies.data(), static_cast<uint32_t>(bodies.size()), joints.data(), static_cast<uint32_t>(joints.size()), 0, &e) == MIYURA_RIG_OK);
    ctx.discover_group();
    MiyuraRigSelectOptions so{};
    so.struct_size = sizeof so;
    CHECK(miyura_rig_select_colliders(ctx.c, &so, &e) == MIYURA_RIG_OK);
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    CHECK(miyura_rig_build_model(ctx.c, &bo, &e) == MIYURA_RIG_OK);
    const BuiltModel& bm = *ctx.c->model.built;
    const X9Block x = read_x9(bm);
    CHECK(x.present && x.rec.size() == 3);
    int seen_h = 0, seen_d3 = 0, seen_d2d = 0;
    for (uint32_t mi = 0; mi < x.rec.size() && mi < bm.src_of_model.size(); ++mi) {
        const std::string rname = ctx.c->model.skel.bones[ctx.c->model.chains[bm.src_of_model[mi]].bones[0]].name;
        if (rname == "ponytail_0") {
            ++seen_h;
            CHECK(x.rec[mi].group == (1u << 4) && (x.rec[mi].coll & (1u << 5)) != 0);  // 严禁清组 5 target！
        } else if (rname == "D3_0") {
            ++seen_d3;
            CHECK(x.rec[mi].group == 0 && x.rec[mi].coll == 0);  // 短链单方退群
        } else if (rname == "D2D_0") {
            ++seen_d2d;
            CHECK(x.rec[mi].group == (1u << 5) && (x.rec[mi].coll & (1u << 4)) != 0);  // 同组长飘带不受连坐
        }
    }
    CHECK(seen_h == 1 && seen_d3 == 1 && seen_d2d == 1);
}

// 10 万骨段对上限：整体跳过并在模型计数里留下诊断标记（不静默）
TEST(x9_auto_pair_limit_sets_diagnostic_flag) {
    auto run = [](int n_skirt, int n_hair, uint32_t* flag, bool* has_x9) {
        rs::Ctx ctx;
        ctx.conv_identity();
        ctx.load_rules_file();
        ctx.load_presets(rs::test_presets_json());
        rs::Synth syn;
        const int ref = syn.add("ref", -1, 0, 0, 0, 1, 0, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int hips = syn.add("hips", ref, 0, 1, 0, 0, 1.1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int spine = syn.add("spine", hips, 0, 1.1, 0, 0, 1.4, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int head = syn.add("head", spine, 0, 1.4, 0, 0, 1.65, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const double dd[3] = {0, -1, 0};
        double h[3] = {0.15, 1.0, 0};
        int p = hips;
        for (int k = 0; k < n_skirt; ++k) {
            p = syn.add_dir(("skirt_0_" + std::to_string(k + 1)).c_str(), p, h, dd, 0.004);
            h[1] -= 0.004;
        }
        double g[3] = {0.4, 1.55, 0};
        p = head;
        for (int k = 0; k < n_hair; ++k) {
            p = syn.add_dir(("ponytail_" + std::to_string(k + 1)).c_str(), p, g, dd, 0.004);
            g[1] -= 0.004;
        }
        ctx.skeleton(syn);
        ctx.accept_suggestions();
        ctx.discover_group();
        MiyuraRigBuildOptions bo{};
        bo.struct_size = sizeof bo;
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_build_model(ctx.c, &bo, &e) == MIYURA_RIG_OK);
        MiyuraRigModelCounts mc{};
        mc.struct_size = sizeof mc;
        CHECK(miyura_rig_query_model_counts(ctx.c, &mc) == MIYURA_RIG_OK);
        *flag = mc.x9_skipped_pair_limit;
        *has_x9 = read_x9(*ctx.c->model.built).present;
    };
    uint32_t f = 9;
    bool x9 = true;
    run(320, 320, &f, &x9);  // 320 * 320 = 102400 > 100000
    CHECK(f == 1 && !x9);
    run(300, 300, &f, &x9);  // 90000：正常启用
    CHECK(f == 0 && x9);
}

// 热更新锁定：改半径曲线后重新派生，X9 链级掩码与 first_depth 与首次构建一致（只有倍率可变）
TEST(x9_auto_hot_reload_locks_masks_and_first_depth) {
    GScene g(0.17, 1.0, false, std::string(), 1.0, 0.0);
    const X9Block a = read_x9(g.model());
    CHECK(a.present);
    std::string js = rs::test_presets_json();
    const std::string needle = "\"collision_radius\":0.02";
    for (size_t q = js.find(needle); q != std::string::npos; q = js.find(needle, q + 1)) js.replace(q, needle.size(), "\"collision_radius\":0.004");
    g.ctx.load_presets(js);  // 触发重新派生（此前构建过）
    CHECK(g.ctx.c->model.built_valid);
    const X9Block b = read_x9(g.model());
    CHECK(b.present && a.rec.size() == b.rec.size());
    for (size_t i = 0; i < a.rec.size() && i < b.rec.size(); ++i)
        CHECK(a.rec[i].group == b.rec[i].group && a.rec[i].coll == b.rec[i].coll && a.rec[i].first == b.rec[i].first && a.rec[i].flags == b.rec[i].flags);
    CHECK(g.ctx.c->model.x9_lock.entries.empty());  // 重新派生结束后锁已清除
}

// 静止门禁对发/裙对的自适应倍率回退：发链在 scale=1.0 时静止不穿裙，但裙摆放大到满倍率后轻微贴近 ->
// 优先回退发/裙倍率保住发<->裙互撞，不再一刀切清掉整条发链对裙组的碰撞位。
TEST(x9_auto_adaptive_backoff_preserves_hair_skirt_pair) {
    // 裙 0 从 (0.15, 1.0, 0) 沿 (0.25, -1, 0) 外张到 x ~= 0.223 (y=0.71)；
    // 发链放在 x = 0.275, y = 1.0 垂直下垂：与裙 0 距离 ~= 0.052 m（> 0.02 + 0.02 + 0.002 = 0.042 m，scale=1.0 清晰不撞；
    // 但裙摆满倍率 3.5x 时 0.02 + 0.07 + 0.002 = 0.092 m > 0.052 m，旧逻辑直接清掉整条发链的裙组碰撞位）
    GScene g(0.275, 1.0, false);
    const BuiltModel& bm = g.model();
    const X9Block x = read_x9(bm);
    CHECK(x.present);
    bool hair_kept = false, skirt_backed = false;
    for (uint32_t mi = 0; mi < x.rec.size(); ++mi) {
        const std::string n = preset_name(g.ctx, bm, mi);
        if (n == "ponytail") {
            CHECK((x.rec[mi].coll & (1u << 17)) != 0);
            CHECK(x.rec[mi].scale >= 0.65f - 1e-5f && x.rec[mi].scale <= 1.0f + 1e-5f);
            hair_kept = true;
        } else if (n == "skirt" && x.rec[mi].scale < 3.49f) {
            CHECK(x.rec[mi].scale >= 1.0f - 1e-5f);
            skirt_backed = true;
        }
    }
    CHECK(hair_kept && skirt_backed);
}

// 离群异常骨抗扰：>=20 根骨的骨架混入 y=+8m / y=-4.5m 的异常飘骨时，身高估算不受拉爆，
// 头发仍归 X9_HAIR、pure_hair 仍生效（不会误归 X9_RIBBON 导致左右发束互撞）。
TEST(x9_auto_outlier_bones_do_not_corrupt_height_and_pure_hair) {
    rs::Ctx ctx;
    rs::Synth syn;
    ctx.conv_identity();
    ctx.load_rules_file();
    ctx.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
    const int root = syn.add("root", -1, 0, 0, 0, 0, 0.5, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int hips = syn.add("hips", root, 0, 0.85, 0, 0, 1.0, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int spine = syn.add("spine", hips, 0, 1.0, 0, 0, 1.35, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int head = syn.add("head", spine, 0, 1.45, 0, 0, 1.65, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    // 补足 >= 20 根常规骨 + 2 根极端离群飘骨
    for (int i = 0; i < 12; ++i)
        syn.add(("body_helper_" + std::to_string(i)).c_str(), spine, 0, 0.2 + 0.1 * i, 0, 0, 0.3 + 0.1 * i, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    syn.add("stray_top", root, 0, 8.0, 0, 0, 8.1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    syn.add("stray_bot", root, 0, -4.5, 0, 0, -4.4, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    // 左右双马尾分属 PMX 组 4 与组 6（作者掩码互相放行），加一条裙摆（组 7）
    int hairL[4], hairR[4], skirt[4][3];
    int pl = head, pr = head;
    for (int k = 0; k < 4; ++k) {
        pl = syn.add(("twintail_L_" + std::to_string(k)).c_str(), pl, 0.35, 1.55 - 0.12 * k, 0, 0.35, 1.43 - 0.12 * k, 0);
        pr = syn.add(("twintail_R_" + std::to_string(k)).c_str(), pr, -0.35, 1.55 - 0.12 * k, 0, -0.35, 1.43 - 0.12 * k, 0);
        hairL[k] = pl;
        hairR[k] = pr;
    }
    for (int i = 0; i < 4; ++i) {
        const double a = 2.0 * kPi * i / 4.0;
        double d[3] = {0.25 * std::cos(a), -1.0, 0.25 * std::sin(a)};
        double h[3] = {0.15 * std::cos(a), 0.95, 0.15 * std::sin(a)};
        const double dl = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
        int p = hips;
        for (int k = 0; k < 3; ++k) {
            p = syn.add_dir(("skirt_" + std::to_string(i) + "_" + std::to_string(k)).c_str(), p, h, d, 0.1);
            skirt[i][k] = p;
            for (int c = 0; c < 3; ++c) h[c] += d[c] / dl * 0.1;
        }
    }
    syn.build();
    const std::vector<double>& M = syn.mats;
    std::vector<MiyuraRigPhysicsBody> bodies;
    std::vector<MiyuraRigPhysicsJoint> joints;
    bodies.push_back(body(static_cast<uint32_t>(head), MIYURA_RIG_PBODY_STATIC, MIYURA_RIG_SHAPE_SPHERE, 1, 0, 0.10, 0, &M[static_cast<size_t>(head) * 16], 0));
    bodies.push_back(body(static_cast<uint32_t>(hips), MIYURA_RIG_PBODY_STATIC, MIYURA_RIG_SHAPE_SPHERE, 2, 0, 0.10, 0, &M[static_cast<size_t>(hips) * 16], 0));
    uint32_t hlb[4], hrb[4], sb[4][3];
    for (int k = 0; k < 4; ++k) {
        hlb[k] = static_cast<uint32_t>(bodies.size());
        bodies.push_back(body(static_cast<uint32_t>(hairL[k]), MIYURA_RIG_PBODY_DYNAMIC, MIYURA_RIG_SHAPE_SPHERE, 4, (1u << 1) | (1u << 4), 0.02, 0, &M[static_cast<size_t>(hairL[k]) * 16], 0));
        hrb[k] = static_cast<uint32_t>(bodies.size());
        bodies.push_back(body(static_cast<uint32_t>(hairR[k]), MIYURA_RIG_PBODY_DYNAMIC, MIYURA_RIG_SHAPE_SPHERE, 6, (1u << 1) | (1u << 6), 0.02, 0, &M[static_cast<size_t>(hairR[k]) * 16], 0));
    }
    for (int i = 0; i < 4; ++i)
        for (int k = 0; k < 3; ++k) {
            sb[i][k] = static_cast<uint32_t>(bodies.size());
            // 薄片宽裙盒刚体：最小半厚 0.008 m（验证薄片宽裙倍率可扩至 > 3.5x 且 <= 8.0x）
            MiyuraRigPhysicsBody b = body(static_cast<uint32_t>(skirt[i][k]), MIYURA_RIG_PBODY_DYNAMIC, MIYURA_RIG_SHAPE_BOX, 7, (1u << 1) | (1u << 7), 0.10, 0.04, &M[static_cast<size_t>(skirt[i][k]) * 16], 0);
            b.size[2] = 0.008;
            bodies.push_back(b);
        }
    joints.push_back({0u, hlb[0]});
    joints.push_back({0u, hrb[0]});
    for (int k = 0; k < 3; ++k) {
        joints.push_back({hlb[k], hlb[k + 1]});
        joints.push_back({hrb[k], hrb[k + 1]});
    }
    for (int i = 0; i < 4; ++i) {
        joints.push_back({1u, sb[i][0]});
        for (int k = 0; k < 2; ++k) joints.push_back({sb[i][k], sb[i][k + 1]});
    }
    ctx.skeleton(syn);
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_physics_rig(ctx.c, bodies.data(), static_cast<uint32_t>(bodies.size()), joints.data(), static_cast<uint32_t>(joints.size()), 0, &e) == MIYURA_RIG_OK);
    ctx.discover_group();
    MiyuraRigSelectOptions so{};
    so.struct_size = sizeof so;
    CHECK(miyura_rig_select_colliders(ctx.c, &so, &e) == MIYURA_RIG_OK);
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    CHECK(miyura_rig_build_model(ctx.c, &bo, &e) == MIYURA_RIG_OK);
    const BuiltModel& bm = *ctx.c->model.built;
    const X9Block x = read_x9(bm);
    CHECK(x.present);
    int seen_hl = 0, seen_hr = 0, seen_sk = 0;
    for (uint32_t mi = 0; mi < x.rec.size(); ++mi) {
        const std::string rn = ctx.c->model.skel.bones[ctx.c->model.chains[bm.src_of_model[mi]].bones[0]].name;
        if (rn == "twintail_L_0") {
            ++seen_hl;
            // pure_hair 清掉另一侧头发组 6，同时保留对裙组 7 的互撞
            CHECK((x.rec[mi].coll & (1u << 6)) == 0);
            CHECK((x.rec[mi].coll & (1u << 7)) != 0);
        } else if (rn == "twintail_R_0") {
            ++seen_hr;
            CHECK((x.rec[mi].coll & (1u << 4)) == 0);
            CHECK((x.rec[mi].coll & (1u << 7)) != 0);
        } else if (rn.rfind("skirt_", 0) == 0) {
            ++seen_sk;
            // 薄片宽裙（原始 r = 0.008 m，另加预设 collision_margin；相邻中段间距 > 0.2 m）：物理有效半径封顶 7 cm
            // -> 有效半径（scale x 半径）> 2.8 cm 且 scale <= 8.0x
            const float margin = ctx.c->presets.presets[static_cast<size_t>(ctx.c->model.chains[bm.src_of_model[mi]].preset_index)].collision_margin;
            CHECK(x.rec[mi].scale * (0.008f + margin) > 0.028f && x.rec[mi].scale <= 8.0f + 1e-5f);
        }
    }
    CHECK(seen_hl == 1 && seen_hr == 1 && seen_sk == 4);
}

// 闭合裙环（>= 4 链且方位覆盖 >= 220°）置 X9_SHELL_OUTWARD；3 链开放后披风不置；
// 静止深埋在闭合裙环弦面内侧的内飘带由内层门禁自动清对裙目标位；参与 X9 的链置 POST_P3_STATIC。
TEST(x9_auto_shell_outward_closed_ring_vs_open_cape_and_inner_ribbon) {
    // (a) 闭合 4 链裙环：裙链置 X9_SHELL_OUTWARD 且不置 POST_P3_STATIC，马尾置 POST_P3_STATIC 且不置 X9_SHELL_OUTWARD
    {
        GScene g(0.4, 1.55, false);
        const MiyuraChainDescEx* ex = nullptr;
        uint32_t n = 0;
        CHECK(miyura_rig_get_model_ex(g.ctx.c, &ex, &n) == MIYURA_RIG_OK && ex && n == g.model().chains.size());
        int sk = 0, pt = 0;
        for (uint32_t mi = 0; mi < n; ++mi) {
            const std::string nm = preset_name(g.ctx, g.model(), mi);
            if (nm == "skirt") {
                ++sk;
                CHECK((ex[mi].flags & MIYURA_CHAIN_FLAG_X9_SHELL_OUTWARD) != 0u);
                CHECK((ex[mi].flags & MIYURA_CHAIN_FLAG_POST_P3_STATIC) == 0u);
            } else if (nm == "ponytail") {
                ++pt;
                CHECK((ex[mi].flags & MIYURA_CHAIN_FLAG_X9_SHELL_OUTWARD) == 0u);
                CHECK((ex[mi].flags & MIYURA_CHAIN_FLAG_POST_P3_STATIC) != 0u);
            }
        }
        CHECK(sk == 4 && pt == 1);
    }

    // (b) 开放 3 链后裙片（仅覆盖后侧 90°）：不得置 X9_SHELL_OUTWARD，仅马尾非裙链置 POST_P3_STATIC
    {
        rs::Ctx ctx;
        rs::Synth syn;
        ctx.conv_identity();
        ctx.load_rules_file();
        ctx.load_presets(rs::test_presets_json());
        const int ref = syn.add("ref", -1, 0, 0, 0, 1, 0, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int hips = syn.add("hips", ref, 0, 1.0, 0, 0, 1.1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int spine = syn.add("spine", hips, 0, 1.1, 0, 0, 1.4, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int head = syn.add("head", spine, 0, 1.4, 0, 0, 1.65, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const double angs[3] = {-0.5, 0.0, 0.5};
        for (int i = 0; i < 3; ++i) {
            double d[3] = {0.25 * std::cos(angs[i]), -1.0, 0.25 * std::sin(angs[i])};
            double h[3] = {0.15 * std::cos(angs[i]), 1.0, 0.15 * std::sin(angs[i])};
            const double dl = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
            int p = hips;
            for (int k = 0; k < 3; ++k) {
                p = syn.add_dir(("skirt_" + std::to_string(i) + "_" + std::to_string(k + 1)).c_str(), p, h, d, 0.1);
                for (int c = 0; c < 3; ++c) h[c] += d[c] / dl * 0.1;
            }
        }
        {
            const double dn[3] = {0, -1, 0};
            double h[3] = {0.4, 1.55, 0};
            int p = head;
            for (int k = 0; k < 4; ++k) {
                p = syn.add_dir(("ponytail_" + std::to_string(k + 1)).c_str(), p, h, dn, 0.1);
                h[1] -= 0.1;
            }
        }
        ctx.skeleton(syn);
        ctx.accept_suggestions();
        ctx.discover_group();
        MiyuraRigBuildOptions bo{};
        bo.struct_size = sizeof bo;
        bo.flags = MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST;
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_build_model(ctx.c, &bo, &e) == MIYURA_RIG_OK);
        const BuiltModel& bm = *ctx.c->model.built;
        CHECK(read_x9(bm).present);
        const MiyuraChainDescEx* ex = nullptr;
        uint32_t n = 0;
        CHECK(miyura_rig_get_model_ex(ctx.c, &ex, &n) == MIYURA_RIG_OK && ex && n == bm.chains.size());
        for (uint32_t mi = 0; mi < n; ++mi) {
            CHECK((ex[mi].flags & MIYURA_CHAIN_FLAG_X9_SHELL_OUTWARD) == 0u);
            const std::string nm = preset_name(ctx, bm, mi);
            if (nm == "skirt") CHECK((ex[mi].flags & MIYURA_CHAIN_FLAG_POST_P3_STATIC) == 0u);
            else CHECK((ex[mi].flags & MIYURA_CHAIN_FLAG_POST_P3_STATIC) != 0u);
        }
    }

    // (c) 静止深埋在 8 片闭合裙环弦面内侧（r = 0.04 m，远小于裙半径 0.20 m 且不碰裙链胶囊）的内飘带：内层门禁自动清对裙目标位
    {
        rs::Ctx ctx;
        rs::Synth syn;
        ctx.conv_identity();
        ctx.load_rules_file();
        ctx.load_presets(rs::test_presets_json());
        const int ref = syn.add("ref", -1, 0, 0, 0, 1, 0, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int hips = syn.add("hips", ref, 0, 1.0, 0, 0, 1.1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int spine = syn.add("spine", hips, 0, 1.1, 0, 0, 1.4, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int head = syn.add("head", spine, 0, 1.4, 0, 0, 1.65, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        for (int i = 0; i < 8; ++i) {
            const double a = 2.0 * kPi * i / 8.0;
            double d[3] = {0.25 * std::cos(a), -1.0, 0.25 * std::sin(a)};
            double h[3] = {0.20 * std::cos(a), 1.0, 0.20 * std::sin(a)};
            const double dl = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
            int p = hips;
            for (int k = 0; k < 3; ++k) {
                p = syn.add_dir(("skirt_" + std::to_string(i) + "_" + std::to_string(k + 1)).c_str(), p, h, d, 0.1);
                for (int c = 0; c < 3; ++c) h[c] += d[c] / dl * 0.1;
            }
        }
        {
            const double dn[3] = {0, -1, 0};
            double h[3] = {0.45, 1.55, 0};
            int p = head;
            for (int k = 0; k < 4; ++k) {
                p = syn.add_dir(("ponytail_" + std::to_string(k + 1)).c_str(), p, h, dn, 0.1);
                h[1] -= 0.1;
            }
        }
        {
            const double dn[3] = {0, -1, 0};
            double h[3] = {0.04, 0.98, 0.0};  // 深埋裙内
            int p = hips;
            for (int k = 0; k < 4; ++k) {
                p = syn.add_dir(("inner_ribbon_" + std::to_string(k + 1)).c_str(), p, h, dn, 0.07);
                h[1] -= 0.07;
            }
        }
        ctx.skeleton(syn);
        ctx.accept_suggestions();
        ctx.discover_group();
        MiyuraRigBuildOptions bo{};
        bo.struct_size = sizeof bo;
        bo.flags = MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST;
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_build_model(ctx.c, &bo, &e) == MIYURA_RIG_OK);
        const BuiltModel& bm = *ctx.c->model.built;
        const X9Block x = read_x9(bm);
        CHECK(x.present);
        bool seen_inner = false;
        for (uint32_t mi = 0; mi < x.rec.size(); ++mi) {
            const std::string rn = ctx.c->model.skel.bones[ctx.c->model.chains[bm.src_of_model[mi]].bones[0]].name;
            if (rn == "inner_ribbon_1") {
                seen_inner = true;
                CHECK((x.rec[mi].coll & kX9BitSkirt) == 0u);  // 内层门禁清掉对裙组的目标位
            }
        }
        CHECK(seen_inner);
    }
}

// DISABLE_AUTO_X9 (32)、NO_POST_P3_STATIC (64)、NO_X9_SHELL (128)；16 语义不变；256 为非法位
namespace {
bool rebuild_with(GScene& g, uint32_t extra) {
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    bo.flags = MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST | extra;
    MiyuraRigError e = new_err();
    return miyura_rig_build_model(g.ctx.c, &bo, &e) == MIYURA_RIG_OK;
}
// 返回 {X9 块存在, 任一链置 C4, 任一链置 C5}
struct X9Seen {
    bool block = false, c4 = false, c5 = false;
    uint32_t sig = 0;
};
X9Seen seen_of(GScene& g) {
    X9Seen s;
    const X9Block x = read_x9(g.model());
    s.block = x.present;
    for (const Rec& r : x.rec) s.sig = s.sig * 31u + r.group * 7u + r.coll * 13u + r.first;
    const MiyuraChainDescEx* ex = nullptr;
    uint32_t n = 0;
    CHECK(miyura_rig_get_model_ex(g.ctx.c, &ex, &n) == MIYURA_RIG_OK && ex);
    for (uint32_t mi = 0; mi < n; ++mi) {
        if (ex[mi].flags & MIYURA_CHAIN_FLAG_POST_P3_STATIC) s.c4 = true;
        if (ex[mi].flags & MIYURA_CHAIN_FLAG_X9_SHELL_OUTWARD) s.c5 = true;
    }
    return s;
}
}  // namespace

TEST(x9_auto_build_flags_disable_and_debug_bits) {
    static_assert(MIYURA_RIG_BUILD_DISABLE_AUTO_X9 == 32u && MIYURA_RIG_BUILD_NO_POST_P3_STATIC == 64u && MIYURA_RIG_BUILD_NO_X9_SHELL == 128u, "flag values");
    // FBX 情形（无 PMX 刚体）
    GScene g(0.4, 1.55, false);
    const X9Seen base = seen_of(g);
    CHECK(base.block && base.c4 && base.c5);
    CHECK(rebuild_with(g, MIYURA_RIG_BUILD_PMX_STRICT_X9_MASK));  // 16：FBX 分支原语义不变
    const X9Seen s16 = seen_of(g);
    CHECK(s16.block && s16.c4 && s16.c5 && s16.sig == base.sig);
    CHECK(rebuild_with(g, MIYURA_RIG_BUILD_DISABLE_AUTO_X9));
    const X9Seen s32 = seen_of(g);
    CHECK(!s32.block && !s32.c4 && !s32.c5);
    CHECK(rebuild_with(g, MIYURA_RIG_BUILD_DISABLE_AUTO_X9 | MIYURA_RIG_BUILD_NO_POST_P3_STATIC | MIYURA_RIG_BUILD_NO_X9_SHELL));
    CHECK(!seen_of(g).block);
    CHECK(rebuild_with(g, MIYURA_RIG_BUILD_NO_POST_P3_STATIC));
    const X9Seen s64 = seen_of(g);
    CHECK(s64.block && !s64.c4 && s64.c5 && s64.sig == base.sig);
    CHECK(rebuild_with(g, MIYURA_RIG_BUILD_NO_X9_SHELL));
    const X9Seen s128 = seen_of(g);
    CHECK(s128.block && s128.c4 && !s128.c5 && s128.sig == base.sig);
    CHECK(rebuild_with(g, 0u));  // 回到默认：与首次构建逐位一致
    const X9Seen again = seen_of(g);
    CHECK(again.block && again.c4 && again.c5 && again.sig == base.sig);

    // 非法位：BAD_FLAGS，且不破坏已有构建
    {
        MiyuraRigBuildOptions bo{};
        bo.struct_size = sizeof bo;
        bo.flags = 512u;  // 4096 = GROUND_FINAL_CLAMP；256 = C3_REPORT_ONLY，512 预留，1024 / 2048 = 链标志位 4 / 5（rig 1.1）
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_build_model(g.ctx.c, &bo, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT && e.code == MIYURA_RIG_CODE_BAD_FLAGS);
        CHECK(g.ctx.c->model.built_valid);
    }

    // 热更新 / 自动重新派生沿用上次构建标志：DISABLE 位保持
    CHECK(rebuild_with(g, MIYURA_RIG_BUILD_DISABLE_AUTO_X9));
    CHECK(g.ctx.c->model.last_build_flags == (MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST | MIYURA_RIG_BUILD_DISABLE_AUTO_X9));
    g.ctx.load_presets(rs::test_presets_json());  // 预设变化 -> rederive_after_change 以上次标志重新构建
    CHECK(g.ctx.c->model.built_valid && !seen_of(g).block);

    // PMX 情形：32 关闭自动 X9；默认与 16 的既有语义不变
    const uint32_t pmx_default = pmx_x9_collide_of_skirt(true, 0u);
    CHECK((pmx_default & 0x80000000u) && (pmx_default & (1u << kHairGroup)));
    CHECK(pmx_x9_collide_of_skirt(true, MIYURA_RIG_BUILD_DISABLE_AUTO_X9) == 0u);
    CHECK(pmx_x9_collide_of_skirt(false, MIYURA_RIG_BUILD_DISABLE_AUTO_X9) == 0u);  // 作者允许时同样不自动配置
    const uint32_t pmx_strict = pmx_x9_collide_of_skirt(true, MIYURA_RIG_BUILD_PMX_STRICT_X9_MASK);
    CHECK(!(pmx_strict & (1u << kHairGroup)));
}

TEST(r7_chain_collision_disabled_skips_auto_and_explicit_x9) {
    // 1. 自动 X9：关闭头发链碰撞后，头发链不再参与互撞（group_mask == 0, collide_mask == 0）
    GScene g(0.4, 1.55, false);
    const X9Seen base = seen_of(g);
    CHECK(base.block);
    const uint32_t nc = g.ctx.chain_count();
    int hair_ci = -1;
    for (uint32_t ci = 0; ci < nc; ++ci) {
        const std::string rn = g.ctx.c->model.skel.bones[g.ctx.c->model.chains[ci].bones[0]].name;
        if (rn.find("ponytail") != std::string::npos || rn.find("hair") != std::string::npos) {
            hair_ci = static_cast<int>(ci);
            CHECK(miyura_rig_set_chain_collision_enabled(g.ctx.c, ci, 0) == MIYURA_RIG_OK);
        }
    }
    CHECK(hair_ci >= 0);
    CHECK(rebuild_with(g, 0u));
    // 所有头发链关闭碰撞后，只剩裙链，不再存在头发 <-> 裙摆跨类互撞，自动 X9 块应消失
    CHECK(!seen_of(g).block);

    // 2. 预设显式 X9：即使预设写了 extensions.x9，对关闭碰撞的链也强制清零 group_mask / collide_mask / segment_collision
    rs::Ctx x;
    x.conv_identity();
    x.load_rules_file();
    const std::string pre =
        "{\"schema_version\":1,\"presets\":[{\"name\":\"skirt\","
        "\"chain\":{\"gravity\":0.002,\"stiffness\":0.05,\"air_resistance\":0.9,\"wetness\":0,\"wind_coeff\":0.5,"
        "\"chain_friction\":0,\"move_cancel\":0,\"collision_mode\":1},"
        "\"nodes\":{\"collision_radius\":0.02,\"weight\":1,\"inertia_cancel\":0,\"hinge_min\":[-0.5,-0.5],"
        "\"hinge_max\":[0.5,0.5],\"directional_force_mag\":0,\"directional_force_scale\":1},"
        "\"extensions\":{\"x9\":{\"group_mask\":1,\"collide_mask\":1,\"first_depth\":1,\"segment_collision\":1,\"radius_scale\":1}}}]}";
    x.load_presets(pre);
    rs::Synth syn;
    const int body = syn.add("body", -1, 0, 0, 0, 1, 0, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    std::vector<uint32_t> cands;
    for (int k = 0; k < 2; ++k) {
        const double x0 = 0.2 * (k == 0 ? -1 : 1);
        const int b0 = syn.add(("skirt_" + std::to_string(k) + "_0").c_str(), body, x0, 1.0, 0, x0, 0.9, 0);
        const int b1 = syn.add(("skirt_" + std::to_string(k) + "_1").c_str(), b0, x0, 0.9, 0, x0, 0.8, 0);
        cands.push_back(static_cast<uint32_t>(b0));
        cands.push_back(static_cast<uint32_t>(b1));
    }
    x.skeleton(syn);
    x.candidates(cands);
    x.discover_group();
    const float stiff = 0.5f;
    MiyuraRigError er = new_err();
    CHECK(miyura_rig_set_extension_param(x.c, 9, "repulsion_stiffness", 19, &stiff, 1, &er) == MIYURA_RIG_OK);
    CHECK(miyura_rig_set_collider_prims(x.c, nullptr, 0, &er) == MIYURA_RIG_OK);
    // 两条链均开启：显式 X9 生效
    MiyuraRigSelectOptions so{};
    so.struct_size = sizeof so;
    CHECK(miyura_rig_select_colliders(x.c, &so, &er) == MIYURA_RIG_OK);
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    CHECK(miyura_rig_build_model(x.c, &bo, &er) == MIYURA_RIG_OK);
    CHECK(read_x9(*x.c->model.built).present);
    // 关闭链 0 碰撞：链 0 掩码强制 0 -> 无有效互撞对 -> x9_non_neutral == false（不产出 X9 块）
    CHECK(miyura_rig_set_chain_collision_enabled(x.c, 0, 0) == MIYURA_RIG_OK);
    CHECK(miyura_rig_select_colliders(x.c, &so, &er) == MIYURA_RIG_OK);
    CHECK(miyura_rig_build_model(x.c, &bo, &er) == MIYURA_RIG_OK);
    CHECK(!read_x9(*x.c->model.built).present);
}

TFW_MAIN()
