// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 单片裙径向外法线与空链专用状态码。
#include <cmath>
#include <string>

#include "context.h"
#include "rig_synth.h"
#include "rigmodel.h"
#include "miyura_rig/miyura_rig.h"
#include "tfw.h"

using rs::new_err;

namespace {

// 单片裙：链根与父骨（hips）头部重合（旧规则取父骨位置当环中心，得到零向量而不设径向），自由节点向 dx 方向外斜。
// 返回首个自由节点的径向铰链“向内”限位（径向非对称生效时很小，否则为对称的大值）。
float single_skirt_inward_limit(double dx) {
    rs::Ctx ctx;
    ctx.conv_identity();
    ctx.load_rules_file();
    ctx.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
    rs::Synth syn;
    const int root = syn.add("root", -1, 0, 0, 0, 0, 1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int hips = syn.add("hips", root, 0, 1.0, 0, 0, 0.9, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const double d[3] = {dx, -1.0, 0.0};
    double h[3] = {0, 1.0, 0};
    int p = hips;
    const double len = 0.1, dl = std::sqrt(dx * dx + 1.0);
    for (int k = 0; k < 4; ++k) {
        p = syn.add_dir(("skirt_" + std::to_string(k + 1)).c_str(), p, h, d, len);
        for (int c = 0; c < 3; ++c) h[c] += d[c] / dl * len;
    }
    ctx.skeleton(syn);
    ctx.accept_suggestions();
    ctx.discover_group();
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_build_model(ctx.c, &bo, &e) == MIYURA_RIG_OK);
    const MiyuraModelDesc* md = nullptr;
    CHECK(miyura_rig_get_model(ctx.c, &md) == MIYURA_RIG_OK && md && md->chain_count == 1);
    return md && md->chain_count == 1 ? md->chains[0].nodes[0].hinge_min[1] : 9.0f;
}

}  // namespace

TEST(single_skirt_radial_uses_parent_head_to_free_node_mean) {
    const float inward_r = single_skirt_inward_limit(0.3);
    const float inward_l = single_skirt_inward_limit(-0.3);
    CHECK(std::fabs(inward_r) < 0.1f);  // 径向非对称生效：向内限位极小（预设 0.015）
    CHECK(std::fabs(inward_l) < 0.1f);  // 方向取决于几何，左右镜像同样成立
}

TEST(no_chains_returns_dedicated_status) {
    rs::Ctx ctx;
    ctx.conv_identity();
    ctx.load_rules_file();
    ctx.load_presets(rs::test_presets_json());
    rs::Synth syn;  // 静态 / 道具：只有两根无动画骨，没有可建链
    const int a = syn.add("prop", -1, 0, 0, 0, 0, 1, 0, 0);
    syn.add("prop_child", a, 0, 1, 0, 0, 2, 0, 0);
    ctx.skeleton(syn);
    ctx.accept_suggestions();
    ctx.discover_group();
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    MiyuraRigError e = new_err();
    const MiyuraRigStatus st = miyura_rig_build_model(ctx.c, &bo, &e);
    CHECK(st == MIYURA_RIG_ERR_NO_CHAINS);
    CHECK(e.code == MIYURA_RIG_CODE_NO_CHAINS && e.object_kind == MIYURA_RIG_OBJECT_MODEL);
}

TFW_MAIN()
