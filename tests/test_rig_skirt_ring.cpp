// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 腿根裙摆豁免、零权重重合根挂点剥离、跨锚点统一裙环分组。
// 合成 VRoid 式人形：12 串裙，每串 = 1 cm 零权重挂点骨 + 与之头部重合的两节蒙皮裙骨；4 串挂 Hips（侧），8 串挂左右大腿。
// 断言：12 串全部发现为连续单链（不含挂点骨、不拆段）、预设 skirt；auto_x2_for_preset 生成 1 个闭环共 12 条 X2 连接；
// 大腿上的扭转骨、裙根高度带内水平前伸的腿包骨、小腿上的下垂饰片不被豁免（不进任何链）。去名对照（骨名全改 bone_###）走无名裙环兜底，结果一致。
#include <cmath>
#include <cstdio>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "context.h"
#include "rig_human_synth.h"
#include "rig_synth.h"
#include "miyura_rig/miyura_rig.h"
#include "tfw.h"

using namespace miyura_rig;
using rs::new_err;

namespace {

using rh::Gen;
using rh::Model;
using rh::build;

struct Run {
    std::vector<std::vector<uint32_t>> chain_bones;
    std::vector<std::string> preset;
    std::vector<MiyuraRigX2Link> links;
};

Run run(Gen& g) {
    rs::Ctx x;
    x.conv_identity();
    x.load_rules_file();
    x.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
    x.skeleton(g.s);
    std::vector<uint32_t> off{0};
    std::vector<float> wt;
    for (size_t v = 0; v < g.prim.size(); ++v) {
        wt.push_back(1.0f);
        off.push_back(static_cast<uint32_t>(v + 1));
    }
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
    Run r;
    for (uint32_t i = 0; i < x.chain_count(); ++i) {
        const MiyuraRigChainInfo ci = x.info(i);
        r.chain_bones.push_back(x.bones_of(i));
        r.preset.push_back(ci.skip_reason == MIYURA_RIG_SKIP_NONE && ci.preset_index >= 0
                               ? x.c->presets.presets[static_cast<size_t>(ci.preset_index)].name
                               : std::string("-"));
    }
    MiyuraRigX2SuggestOptions o{};
    o.struct_size = sizeof o;
    o.flags = MIYURA_RIG_X2_SUGGEST_CLOSE_LOOP;
    o.stiffness = 0.5f;
    o.max_stretch_ratio = 1.2f;
    e = new_err();
    CHECK(miyura_rig_auto_x2_for_preset(x.c, "skirt", 5, &o, 4, &e) == MIYURA_RIG_OK);
    size_t n = 0;
    miyura_rig_get_x2_links(x.c, nullptr, 0, &n);  // 查询所需个数（非零时返回 BUFFER_TOO_SMALL）
    r.links.resize(n);
    if (n) CHECK(miyura_rig_get_x2_links(x.c, r.links.data(), n, &n) == MIYURA_RIG_OK);
    return r;
}

void verify(const Model& m, const Run& r, const Gen& g) {
    for (const auto& bones : r.chain_bones)
        for (uint32_t b : bones) {
            if (m.forbid.count(static_cast<int>(b))) std::fprintf(stderr, "    forbidden bone %u %s in a chain\n", b, g.s.bones[b].name.c_str());
            CHECK(m.forbid.count(static_cast<int>(b)) == 0);
        }
    CHECK(r.chain_bones.size() == m.skirt.size());
    std::map<uint32_t, uint32_t> chain_of;  // 裙串首骨 -> 链号
    for (const auto& segs : m.skirt) {
        int found = -1;
        for (size_t c = 0; c < r.chain_bones.size(); ++c)
            if (r.chain_bones[c] == std::vector<uint32_t>{static_cast<uint32_t>(segs[0]), static_cast<uint32_t>(segs[1])}) found = static_cast<int>(c);
        CHECK(found >= 0);  // 连续单链，恰为两节裙骨（不含挂点、不拆段）
        if (found < 0) continue;
        CHECK(r.preset[static_cast<size_t>(found)] == "skirt");
        chain_of[static_cast<uint32_t>(segs[0])] = static_cast<uint32_t>(found);
    }
    // 一个闭环：12 条连接，每条链恰好出现两次，且环内 Hips 与大腿两类锚点相邻
    CHECK(r.links.size() == m.skirt.size());
    std::map<uint32_t, int> deg;
    bool cross = false;
    std::map<uint32_t, int> host_of_chain;
    for (const auto& kv : chain_of) host_of_chain[kv.second] = m.host.at(static_cast<int>(kv.first));
    for (const MiyuraRigX2Link& l : r.links) {
        ++deg[l.chain_a];
        ++deg[l.chain_b];
        CHECK(l.first_depth == 1u);
        CHECK(l.pair_count == 2u);
        if (host_of_chain.count(l.chain_a) && host_of_chain.count(l.chain_b) && host_of_chain[l.chain_a] != host_of_chain[l.chain_b]) cross = true;
    }
    CHECK(deg.size() == m.skirt.size());
    for (const auto& kv : deg) CHECK(kv.second == 2);
    CHECK(cross);
    // 连通：从任一链沿连接走得到全部 12 条
    std::map<uint32_t, std::vector<uint32_t>> adj;
    for (const MiyuraRigX2Link& l : r.links) {
        adj[l.chain_a].push_back(l.chain_b);
        adj[l.chain_b].push_back(l.chain_a);
    }
    std::set<uint32_t> seen;
    std::vector<uint32_t> st{r.links.empty() ? 0u : r.links[0].chain_a};
    while (!st.empty()) {
        const uint32_t c = st.back();
        st.pop_back();
        if (!seen.insert(c).second) continue;
        for (uint32_t d : adj[c]) st.push_back(d);
    }
    CHECK(seen.size() == m.skirt.size());
}

}  // namespace

TEST(named_vroid_skirt_on_hips_and_thighs) {
    Gen g;
    const Model m = build(g);
    verify(m, run(g), g);
}

TEST(nameless_skirt_ring_fallback) {
    Gen g;
    g.anon = true;
    const Model m = build(g);
    verify(m, run(g), g);
}

TEST(mount_with_skin_is_kept) {
    // 门禁：挂点骨自身有 >= kDeadVerts 个蒙皮顶点时不剥离（防蒙皮顶点失效）——挂点骨出现在某条链里
    Gen g;
    const Model m = build(g);
    const int mount = m.skirt[0][0] - 1;  // build 里挂点骨紧接在两节裙骨之前
    CHECK(g.s.bones[static_cast<size_t>(mount)].name.find("Mount") != std::string::npos);
    for (int i = 0; i < 5; ++i) {
        const auto& b = g.s.bones[static_cast<size_t>(mount)];
        g.pos.push_back(b.head[0] + 0.004 * std::cos(1.3 * i));
        g.pos.push_back(b.head[1] - 0.002);
        g.pos.push_back(b.head[2] + 0.004 * std::sin(1.3 * i));
        g.prim.push_back(static_cast<uint32_t>(mount));
    }
    const Run r = run(g);
    bool in_chain = false;
    for (const auto& bones : r.chain_bones)
        for (uint32_t b : bones) in_chain = in_chain || b == static_cast<uint32_t>(mount);
    CHECK(in_chain);
}

TFW_MAIN()
