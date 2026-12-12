// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// miyura_rig 骨架载入、链发现（主干选择与各级平局、分支子链、锚点）、启发式建议、分组、拓扑兜底与手动接口。
#include <cmath>
#include <cstring>
#include <string>
#include <vector>

#include "rig_synth.h"
#include "rigmodel.h"

using rs::new_err;

namespace {

const double kDown[3] = {0, -1, 0};

struct P3 {
    double v[3];
    operator const double*() const { return v; }
};
P3 p3(double x, double y, double z) { return P3{{x, y, z}}; }

// 在 parent 之下沿 dir 方向加一串 n 根骨，返回各骨下标；骨长 len
std::vector<int> strand(rs::Synth& s, const std::string& prefix, int parent, const double start[3], const double dir[3],
                        int n, double len = 0.1, uint32_t flags = 0) {
    std::vector<int> ids;
    double h[3] = {start[0], start[1], start[2]};
    double dl = std::sqrt(dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2]);
    for (int i = 0; i < n; ++i) {
        std::string nm = prefix + std::to_string(i + 1);
        int id = s.add_dir(nm.c_str(), parent, h, dir, len, flags);
        // 注意：add_dir 保存的是 name 的拷贝（std::string），不依赖临时对象
        ids.push_back(id);
        parent = id;
        for (int k = 0; k < 3; ++k) h[k] += dir[k] / dl * len;
    }
    return ids;
}

MiyuraRigSuggestion sugg(rs::Ctx& x, uint32_t b) {
    MiyuraRigSuggestion s{};
    s.struct_size = sizeof s;
    CHECK(miyura_rig_get_suggestion(x.c, b, &s) == MIYURA_RIG_OK);
    return s;
}

}  // namespace

TEST(skeleton_validation_and_any_order) {
    rs::Ctx x;
    x.conv_identity();
    MiyuraRigError e = new_err();
    rs::Synth s;
    // 父骨排在子骨后面（非拓扑序输入）：被接受
    s.add("child", 1, 0, 1, 0, 0, 2, 0);
    s.add("root", -1, 0, 0, 0, 0, 1, 0);
    s.add("grand", 0, 0, 2, 0, 0, 3, 0);
    CHECK(miyura_rig_load_skeleton(x.c, &s.build(), &e) == MIYURA_RIG_OK && e.code == 0);
    // 越界、自引用、成环、空骨架、空指针
    auto expect_bad = [&](rs::Synth& t) {
        MiyuraRigError er = new_err();
        CHECK(miyura_rig_load_skeleton(x.c, &t.build(), &er) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
        CHECK(er.code == MIYURA_RIG_CODE_BAD_SKELETON && er.object_kind == MIYURA_RIG_OBJECT_BONE);
        return er;
    };
    rs::Synth a;
    a.add("a", 5, 0, 0, 0, 0, 1, 0);
    expect_bad(a);
    rs::Synth b;
    b.add("b", 0, 0, 0, 0, 0, 1, 0);
    expect_bad(b);
    rs::Synth c;
    c.add("r", -1, 0, 0, 0, 0, 1, 0);
    c.add("x", 2, 0, 1, 0, 0, 2, 0);
    c.add("y", 1, 0, 2, 0, 0, 3, 0);
    MiyuraRigError er = expect_bad(c);
    CHECK(er.bone_index == 1 && std::strcmp(er.bone_name, "x") == 0);
    rs::Synth empty;
    MiyuraRigSkeletonDesc d = empty.build();
    CHECK(miyura_rig_load_skeleton(x.c, &d, &e) == MIYURA_RIG_ERR_SCHEMA);  // 空值
    d.struct_size = 4;
    CHECK(miyura_rig_load_skeleton(x.c, &d, &e) == MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);
    CHECK(miyura_rig_load_skeleton(x.c, nullptr, &e) == MIYURA_RIG_ERR_NULL_POINTER);
    // 非有限位置与非法矩阵：报骨骼下标与名字
    rs::Synth f;
    f.add("ok", -1, 0, 0, 0, 0, 1, 0);
    f.add("nanbone", 0, 0, 1, 0, 0, 2, 0);
    f.build();
    f.tails[3 * 1 + 2] = NAN;
    CHECK(miyura_rig_load_skeleton(x.c, &f.desc, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK(e.code == MIYURA_RIG_CODE_NON_FINITE_INPUT && e.bone_index == 1 && std::strcmp(e.bone_name, "nanbone") == 0);
    f.build();
    f.mats[16 * 1 + 4 * 1 + 0] = -1.0;  // 镜像：第 0 列取反
    CHECK(miyura_rig_load_skeleton(x.c, &f.desc, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK(e.code == MIYURA_RIG_CODE_NON_RIGID && e.bone_index == 1 && std::strcmp(e.bone_name, "nanbone") == 0);
    // 失败不改变原有骨架
    MiyuraRigSkeletonDiag dg{};
    dg.struct_size = sizeof dg;
    CHECK(miyura_rig_query_skeleton_diag(x.c, &dg) == MIYURA_RIG_OK && dg.bone_count == 3);
    // 名字
    size_t need = 0;
    char buf[16];
    CHECK(miyura_rig_get_bone_name(x.c, 1, buf, sizeof buf, &need) == MIYURA_RIG_OK && need == 4 && std::strcmp(buf, "root") == 0);
    CHECK(miyura_rig_get_bone_name(x.c, 1, nullptr, 0, &need) == MIYURA_RIG_ERR_BUFFER_TOO_SMALL && need == 4);
    CHECK(miyura_rig_get_bone_name(x.c, 9, buf, sizeof buf, &need) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
}

TEST(stage_order_is_enforced) {
    rs::Ctx x;
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_discover_chains(x.c, &e) == MIYURA_RIG_ERR_WRONG_STATE && e.code == MIYURA_RIG_CODE_WRONG_STATE);
    CHECK(miyura_rig_group_chains(x.c) == MIYURA_RIG_ERR_WRONG_STATE);
    MiyuraRigChainInfo ci{};
    ci.struct_size = sizeof ci;
    CHECK(miyura_rig_get_chain_info(x.c, 0, &ci) == MIYURA_RIG_ERR_WRONG_STATE);
    CHECK(miyura_rig_build_model(x.c, nullptr, &e) == MIYURA_RIG_ERR_WRONG_STATE);
    MiyuraRigCandidate k{};
    CHECK(miyura_rig_set_candidates(x.c, &k, 1, &e) == MIYURA_RIG_ERR_WRONG_STATE);
    // 后续阶段在前置阶段重做后作废
    x.conv_identity();
    rs::Synth s;
    int r = s.add("root", -1, 0, 0, 0, 0, 1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    strand(s, "skirt_", r, p3(0, 1, 0), kDown, 3);
    x.skeleton(s);
    x.load_rules_file();
    x.load_presets(rs::test_presets_json());
    x.accept_suggestions();
    x.discover_group();
    CHECK(x.chain_count() == 1);
    x.candidates({1, 2, 3});  // 重设候选 -> 链作废
    CHECK(miyura_rig_get_chain_info(x.c, 0, &ci) == MIYURA_RIG_ERR_WRONG_STATE);
}

TEST(suggestions_carry_reasons) {
    rs::Ctx x;
    x.conv_identity();
    x.load_rules_file();
    rs::Synth s;
    int root = s.add("root", -1, 0, 0, 0, 0, 1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);                 // 0 有动画
    s.add("skirt_1", root, 0, 1, 0, 0, 0.9, 0);                                                      // 1 可
    s.add("skirt_ctl", root, 0, 1, 0, 0, 0.9, 0, MIYURA_RIG_BONE_HAS_CONSTRAINT);                    // 2 有约束
    s.add("tiny", root, 0, 1, 0, 0, 1.00001, 0);                                                     // 3 零长度
    s.add("left_foot_IK", root, 0, 1, 0, 0, 0.5, 0);                                                 // 4 非物理名
    s.add("endmark", root, 0, 1, 0, 0, 0.8, 0, MIYURA_RIG_BONE_IS_END);                              // 5 末端标志
    s.add("Bone.001", root, 0, 1, 0, 0, 0.7, 0, MIYURA_RIG_BONE_IS_DEFORM);                          // 6 可（变形骨不影响）
    s.add("twist_arm", root, 0, 1, 0, 0, 0.7, 0, MIYURA_RIG_BONE_HAS_ANIMATION | MIYURA_RIG_BONE_HAS_CONSTRAINT);  // 7 先报动画
    x.skeleton(s);
    MiyuraRigSuggestion g{};
    g.struct_size = sizeof g;
    CHECK(miyura_rig_get_suggestion(x.c, 0, &g) == MIYURA_RIG_ERR_WRONG_STATE);  // 尚未生成
    CHECK(miyura_rig_suggest_candidates(x.c) == MIYURA_RIG_OK);
    struct Want {
        uint32_t b, yes, reason;
    } w[] = {{0, 0, MIYURA_RIG_SUGGEST_REASON_HAS_ANIMATION},  {1, 1, MIYURA_RIG_SUGGEST_REASON_OK},
             {2, 0, MIYURA_RIG_SUGGEST_REASON_HAS_CONSTRAINT}, {3, 0, MIYURA_RIG_SUGGEST_REASON_ZERO_LENGTH},
             {4, 0, MIYURA_RIG_SUGGEST_REASON_NON_PHYSICAL},   {5, 0, MIYURA_RIG_SUGGEST_REASON_END_FLAG},
             {6, 1, MIYURA_RIG_SUGGEST_REASON_OK},             {7, 0, MIYURA_RIG_SUGGEST_REASON_HAS_ANIMATION}};
    for (const Want& t : w) {
        MiyuraRigSuggestion r = sugg(x, t.b);
        CHECK(r.suggested == t.yes && r.reason == t.reason);
    }
    CHECK(sugg(x, 4).pattern >= 0 && sugg(x, 1).pattern == -1);
    CHECK(miyura_rig_get_suggestion(x.c, 99, &g) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    // 建议不改变候选集合
    MiyuraRigModelCounts mc{};
    mc.struct_size = sizeof mc;
    CHECK(miyura_rig_query_model_counts(x.c, &mc) == MIYURA_RIG_OK && mc.candidate_count == 0);
}

TEST(trunk_selection_depth_angle_index) {
    rs::Ctx x;
    x.conv_identity();
    // 1) 子树最深者优先：主干下标较大但更深
    {
        rs::Synth s;
        int root = s.add("root", -1, 0, 0, 0, 0, 1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        int fork = s.add("fork", root, 0, 1, 0, 0, 1.1, 0);                                   // 1
        int shallow = s.add("shallow", fork, 0, 1.1, 0, 0, 1.0, 0);                            // 2 向下，只有 1 层
        double h[3] = {0, 1.1, 0}, d[3] = {1, 0, 0};
        int deep1 = s.add_dir("deep1", fork, h, d, 0.1);                                       // 3 横向，但有 3 层
        double h2[3] = {0.1, 1.1, 0};
        int deep2 = s.add_dir("deep2", deep1, h2, d, 0.1);                                      // 4
        double h3[3] = {0.2, 1.1, 0};
        s.add_dir("deep3", deep2, h3, d, 0.1);                                                  // 5
        (void)shallow;
        x.skeleton(s);
        x.candidates({1, 2, 3, 4, 5});
        x.discover_group();
        CHECK(x.chain_count() == 2);
        CHECK((x.bones_of(0) == std::vector<uint32_t>{1, 3, 4, 5}));
        CHECK((x.bones_of(1) == std::vector<uint32_t>{2}));
        MiyuraRigChainInfo br = x.info(1);
        CHECK(br.parent_chain == 0 && br.parent_node == 0 && br.parent_bone == 1);  // 挂在上游链节点 0（骨 fork）上
        CHECK(x.info(0).parent_chain == -1 && x.info(0).parent_bone == 0 && x.info(0).anchor_bone == 0);
        CHECK(br.anchor_bone == 0);  // 分支的锚点仍是最近的非候选祖先
    }
    // 2) 深度平局：与父骨段夹角最小者优先（延伸方向一致者）
    {
        // fork 上面再挂一节候选骨 base，使 fork 不是顶层（顶层且有 >= 3 个候选子骨的是枢纽骨，见 5）
        rs::Synth s;
        int root = s.add("root", -1, 0, 0, 0, 0, 1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        int base = s.add("base", root, 0, 1, 0, 0, 1.05, 0);  // 1
        int fork = s.add("fork", base, 0, 1.05, 0, 0, 1.1, 0);  // 2，沿 +Y
        double h[3] = {0, 1.1, 0};
        double dside[3] = {1, 0.2, 0}, dup[3] = {0.05, 1, 0}, dback[3] = {-1, 0, 0};
        s.add_dir("side", fork, h, dside, 0.1);  // 3 夹角大
        s.add_dir("up", fork, h, dup, 0.1);      // 4 夹角最小
        s.add_dir("back", fork, h, dback, 0.1);  // 5
        (void)base;
        x.skeleton(s);
        x.candidates({1, 2, 3, 4, 5});
        x.discover_group();
        CHECK(x.chain_count() == 3);
        CHECK((x.bones_of(0) == std::vector<uint32_t>{1, 2, 4}));
        // 子链按（挂靠节点升序，骨骼下标升序）依次排在其后
        CHECK((x.bones_of(1) == std::vector<uint32_t>{3}) && (x.bones_of(2) == std::vector<uint32_t>{5}));
        CHECK(x.info(1).parent_chain == 0 && x.info(2).parent_chain == 0);
    }
    // 5) 枢纽骨规则已删除：顶层候选骨下挂 3 个候选子骨时，它与子骨权重最大者连成主干，其余子骨按分叉拆成分支链
    //    （身体枢纽由蒙皮分类剥掉、零权重挂点由候选建议剥掉，见 test_rig_classify.cpp）
    {
        rs::Synth s;
        int root = s.add("root", -1, 0, 0, 0, 0, 1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        int hub = s.add("head", root, 0, 1, 0, 0, 1.1, 0);  // 1
        double h[3] = {0, 1.1, 0};
        double d1[3] = {1, -1, 0}, d2[3] = {-1, -1, 0}, d3[3] = {0, -1, 1};
        int a1 = s.add_dir("tail_l_1", hub, h, d1, 0.1);  // 2
        double h1[3] = {h[0] + 0.0707, h[1] - 0.0707, h[2]};
        s.add_dir("tail_l_2", a1, h1, d1, 0.1);  // 3
        s.add_dir("tail_r_1", hub, h, d2, 0.1);  // 4
        s.add_dir("bang_1", hub, h, d3, 0.1);    // 5
        x.skeleton(s);
        x.candidates({1, 2, 3, 4, 5});
        x.discover_group();
        CHECK(x.chain_count() == 3);
        CHECK((x.bones_of(0) == std::vector<uint32_t>{1, 2, 3}));  // 子树最深的 tail_l 接在 hub 之后
        CHECK((x.bones_of(1) == std::vector<uint32_t>{4}) && (x.bones_of(2) == std::vector<uint32_t>{5}));
        CHECK(x.info(0).parent_chain == -1 && x.info(0).anchor_bone == 0);
        for (uint32_t k = 1; k < 3; ++k) CHECK(x.info(k).parent_chain == 0 && x.info(k).parent_node == 0 && x.info(k).parent_bone == hub);
        // 只有 2 个候选子骨：同样是主干 + 分支
        rs::Synth t;
        int r2 = t.add("root", -1, 0, 0, 0, 0, 1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        int h2 = t.add("head", r2, 0, 1, 0, 0, 1.1, 0);
        t.add_dir("tail_l_1", h2, h, d1, 0.1);
        t.add_dir("tail_r_1", h2, h, d2, 0.1);
        x.skeleton(t);
        x.candidates({1, 2, 3});
        x.discover_group();
        CHECK(x.chain_count() == 2 && (x.bones_of(0) == std::vector<uint32_t>{1, 2}));
    }
    // 3) 深度与夹角都平局（镜像对称）：骨骼下标最小者
    {
        rs::Synth s;
        int root = s.add("root", -1, 0, 0, 0, 0, 1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        int fork = s.add("fork", root, 0, 1, 0, 0, 1.1, 0);
        double h[3] = {0, 1.1, 0};
        double dl[3] = {-1, 1, 0}, dr[3] = {1, 1, 0};
        s.add_dir("right", fork, h, dr, 0.1);  // 2
        s.add_dir("left", fork, h, dl, 0.1);   // 3
        (void)fork;
        x.skeleton(s);
        x.candidates({1, 2, 3});
        x.discover_group();
        CHECK((x.bones_of(0) == std::vector<uint32_t>{1, 2}));
        CHECK((x.bones_of(1) == std::vector<uint32_t>{3}));
    }
    // 4) 两级分叉：分支上的分叉再选主干，子链的子链挂靠在子链的节点上；上游链号恒小于下游
    {
        rs::Synth s;
        int root = s.add("root", -1, 0, 0, 0, 0, 1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        int a = s.add("a", root, 0, 1, 0, 0, 1.1, 0);  // 1
        double h[3] = {0, 1.1, 0}, dr[3] = {1, 0, 0}, dd[3] = {0, 1, 0};
        int b = s.add_dir("b", a, h, dd, 0.2);  // 2 主干
        s.add_dir("c", b, p3(0, 1.3, 0), dd, 0.2);  // 3 主干继续
        int br = s.add_dir("br", a, h, dr, 0.1);  // 4 分支（深度 3 比主干 3 层少？）
        double hb[3] = {0.1, 1.1, 0};
        int br2 = s.add_dir("br2", br, hb, dr, 0.1);  // 5
        double hc[3] = {0.1, 1.1, 0}, dq[3] = {0.1, 1, 0};
        s.add_dir("br3", br, hc, dq, 0.1);  // 6：br 的第二个子骨 -> 分支的分支
        (void)br2;
        x.skeleton(s);
        x.candidates({1, 2, 3, 4, 5, 6});
        x.discover_group();
        CHECK(x.chain_count() == 3);
        for (uint32_t c = 0; c < 3; ++c) {
            MiyuraRigChainInfo ci = x.info(c);
            CHECK(ci.parent_chain < static_cast<int32_t>(c));
        }
        CHECK(x.info(2).parent_chain == 1);
        CHECK(x.info(2).parent_node == 0 && x.info(2).parent_bone == 4);  // 挂在“br”所在的节点 0
    }
}

TEST(anchors_and_roots_follow_topology) {
    rs::Ctx x;
    x.conv_identity();
    rs::Synth s;
    int root = s.add("root", -1, 0, 0, 0, 0, 1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);   // 0
    int mid = s.add("mid", root, 0, 1, 0, 0, 1.1, 0);                                // 1 非候选，无动画
    strand(s, "hairA_", mid, p3(0, 1.1, 0), kDown, 2);                       // 2,3 根的父骨是 mid
    int cand_mid = s.add("hairmid", mid, 0.1, 1.1, 0, 0.1, 1.0, 0);                  // 4 候选
    int gap = s.add("gap", cand_mid, 0.1, 1.0, 0, 0.1, 0.9, 0);                      // 5 非候选夹在中间
    strand(s, "hairB_", gap, p3(0.1, 0.9, 0), kDown, 2);                     // 6,7 父骨 gap 非候选 -> 新的根
    x.skeleton(s);
    x.candidates({2, 3, 4, 6, 7});
    x.discover_group();
    CHECK(x.chain_count() == 3);
    // 骨骼下标升序的根：2、4、6
    CHECK(x.info(0).root_bone == 2 && x.info(1).root_bone == 4 && x.info(2).root_bone == 6);
    // 锚点 = 最近的非候选祖先，只按拓扑，不看关键帧
    CHECK(x.info(0).anchor_bone == 1 && x.info(1).anchor_bone == 1 && x.info(2).anchor_bone == 5);
    CHECK(x.info(2).parent_bone == 5 && x.info(2).parent_chain == -1);
    // 孤立根（没有父骨）：外部父 = 骨架原点（parent_bone = -1），锚点 -1
    rs::Synth t;
    strand(t, "free_", -1, p3(0, 1, 0), kDown, 2);
    x.skeleton(t);
    x.candidates({0, 1});
    x.discover_group();
    CHECK(x.chain_count() == 1 && x.info(0).parent_bone == -1 && x.info(0).anchor_bone == -1);
    // 节点数：末骨有长度 -> 多一个尾端节点；零长度末骨不加
    CHECK(x.info(0).node_count == 3);
    rs::Synth u;
    int r2 = u.add("r", -1, 0, 0, 0, 0, 1, 0);
    int k1 = u.add("k1", r2, 0, 1, 0, 0, 0.9, 0);
    u.add("k2end", k1, 0, 0.9, 0, 0, 0.9, 0);
    x.skeleton(u);
    x.candidates({1, 2});
    { MiyuraRigError de = new_err(); CHECK(miyura_rig_discover_chains(x.c, &de) == MIYURA_RIG_OK); }
    CHECK(x.info(0).node_count == 2 && x.info(0).skip_reason == MIYURA_RIG_SKIP_NONE);
}

TEST(skip_reasons_are_reported) {
    rs::Ctx x;
    x.conv_identity();
    rs::Synth s;
    int root = s.add("root", -1, 0, 0, 0, 0, 1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    s.add("endonly", root, 0, 1, 0, 0, 1, 0);                  // 1：单根零长度 -> 节点数 1
    int a = s.add("a", root, 1, 1, 0, 1, 0.9, 0);               // 2
    s.add("b", a, 1, 0.9, 0, 1, 0.9, 0);                        // 3 中间零长度？不，末骨零长度；a 与 b 头重合不会
    // 中间骨零长度：头重合 -> ZERO_SEGMENT
    int c = s.add("c", root, 2, 1, 0, 2, 1, 0);                 // 4 零长度
    s.add("d", c, 2, 1, 0, 2, 0.9, 0);                          // 5
    x.skeleton(s);
    x.candidates({1, 2, 3, 4, 5});
    { MiyuraRigError de = new_err(); CHECK(miyura_rig_discover_chains(x.c, &de) == MIYURA_RIG_OK); }
    // 头部重合的子骨不再并入主干，而是另起一条挂在 c 上的链
    CHECK(x.chain_count() == 4);
    CHECK(x.info(0).skip_reason == MIYURA_RIG_SKIP_TOO_SHORT);
    CHECK(x.info(1).skip_reason == MIYURA_RIG_SKIP_NONE);
    CHECK(x.info(2).skip_reason == MIYURA_RIG_SKIP_TOO_SHORT);
    CHECK(x.info(3).skip_reason == MIYURA_RIG_SKIP_NONE && x.info(3).parent_chain == 2 && x.info(3).node_count == 2);
    // PMX 先端结构：末端骨（IS_END）下挂一根头部重合的末端“錘”骨 -> 主干止于末端骨，錘骨不成链
    rs::Synth q;
    int q0 = q.add("q0", -1, 0, 0, 0, 0, 1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    int q1 = q.add("q1", q0, 0, 1, 0, 0, 0.9, 0);
    int q2 = q.add("q2", q1, 0, 0.9, 0, 0, 0.8, 0);
    int q3 = q.add("q3tip", q2, 0, 0.8, 0, 0, 0.88, 0, MIYURA_RIG_BONE_IS_END);
    q.add("q3w", q3, 0, 0.8, 0, 0, 0.88, 0, MIYURA_RIG_BONE_IS_END);
    x.skeleton(q);
    x.candidates({1, 2, 3, 4});
    { MiyuraRigError de = new_err(); CHECK(miyura_rig_discover_chains(x.c, &de) == MIYURA_RIG_OK); }
    CHECK(x.chain_count() == 1);
    CHECK(x.info(0).skip_reason == MIYURA_RIG_SKIP_NONE && x.info(0).node_count == 3 && x.info(0).bone_count == 3);
    // 袖口：末端骨下的錘骨只离开 1.15 mm -> 仍不接续；胸部：末端胸骨下的錘骨离开 2.5 cm -> 接续成 2 节点链
    rs::Synth v;
    int v0 = v.add("v0", -1, 0, 0, 0, 0, 1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    int v1 = v.add("sleeve1", v0, 0, 1, 0, 0.1, 1, 0);
    int v2 = v.add("sleeve2tip", v1, 0.1, 1, 0, 0.1, 1.08, 0, MIYURA_RIG_BONE_IS_END);
    v.add("sleeve2w", v2, 0.1008, 1.0008, 0.0004, 0.1008, 1.0808, 0.0004, MIYURA_RIG_BONE_IS_END);
    int b1 = v.add("breast", v0, 0.05, 1.2, 0, 0.05, 1.28, 0, MIYURA_RIG_BONE_IS_END);
    v.add("breastw", b1, 0.05, 1.2, -0.025, 0.05, 1.28, -0.025, MIYURA_RIG_BONE_IS_END);
    x.skeleton(v);
    x.candidates({1, 2, 3, 4, 5});
    { MiyuraRigError de = new_err(); CHECK(miyura_rig_discover_chains(x.c, &de) == MIYURA_RIG_OK); }
    CHECK(x.chain_count() == 2);
    CHECK(x.info(0).skip_reason == MIYURA_RIG_SKIP_NONE && x.info(0).bone_count == 2 && x.info(0).node_count == 2);
    CHECK(x.info(1).skip_reason == MIYURA_RIG_SKIP_NONE && x.info(1).bone_count == 2 && x.info(1).node_count == 2);
    // 链太长
    rs::Synth big;
    int br = big.add("r", -1, 0, 0, 0, 0, 1, 0);
    std::vector<uint32_t> ids;
    int prev = br;
    for (int i = 0; i < 520; ++i) {
        std::string nm = "L" + std::to_string(i);
        prev = big.add(nm.c_str(), prev, 0, 1 - 0.001 * i, 0, 0, 1 - 0.001 * (i + 1), 0);
        ids.push_back(static_cast<uint32_t>(prev));
    }
    x.skeleton(big);
    x.candidates(ids);
    { MiyuraRigError de = new_err(); CHECK(miyura_rig_discover_chains(x.c, &de) == MIYURA_RIG_OK); }
    CHECK(x.chain_count() == 1 && x.info(0).skip_reason == MIYURA_RIG_SKIP_TOO_LONG);
}

TEST(grouping_root_then_anchor_then_topology) {
    rs::Ctx x;
    x.conv_identity();
    x.load_rules_file();
    x.load_presets(rs::test_presets_json());
    rs::Synth s;
    int root = s.add("root", -1, 0, 0, 0, 0, 1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);            // 0
    int hips = s.add("hips", root, 0, 1, 0, 0, 1.1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);        // 1
    int spine = s.add("spine", hips, 0, 1.1, 0, 0, 1.4, 0, MIYURA_RIG_BONE_HAS_ANIMATION);    // 2
    int head = s.add("head", spine, 0, 1.4, 0, 0, 1.65, 0, MIYURA_RIG_BONE_HAS_ANIMATION);    // 3
    int skirt_anchor = s.add("skirt_base", hips, 0.2, 1.0, 0, 0.2, 0.9, 0, MIYURA_RIG_BONE_HAS_ANIMATION);  // 4：锚点名命中 skirt
    strand(s, "Bone.", skirt_anchor, p3(0.2, 0.9, 0), kDown, 2);    // 5,6：根名不命中，锚点命中 skirt
    strand(s, "J_Hair_L_", head, p3(0.2, 1.6, 0), kDown, 2);         // 7,8：根名命中 hair
    strand(s, "Bone.", head, p3(-0.2, 1.6, 0), kDown, 2, 0.1);       // 9,10：无规则命中，挂在头下，干净 -> 拓扑兜底
    int thigh = s.add("thigh", hips, 0.1, 1.0, 0, 0.1, 0.5, 0, MIYURA_RIG_BONE_HAS_ANIMATION);   // 11：腿，不在躯干 / 头部路径上
    strand(s, "Bone.", thigh, p3(0.1, 0.5, 0), kDown, 2, 0.1);      // 12,13：既不命中，也不在躯干 / 头下
    (void)spine;
    x.skeleton(s);
    x.accept_suggestions();
    x.discover_group();
    CHECK(x.chain_count() == 4);
    // 链按根骨下标升序：5、7、9、12
    MiyuraRigChainInfo c0 = x.info(0), c1 = x.info(1), c2 = x.info(2), c3 = x.info(3);
    CHECK(c0.root_bone == 5 && c1.root_bone == 7 && c2.root_bone == 9 && c3.root_bone == 12);
    CHECK(c0.group_source == MIYURA_RIG_GROUP_SOURCE_ANCHOR && c0.anchor_bone == 4 && c0.preset_index >= 0);
    CHECK(c1.group_source == MIYURA_RIG_GROUP_SOURCE_ROOT && c1.side == MIYURA_RIG_SIDE_LEFT && c1.rule_index >= 0 &&
          c1.pattern_index >= 0 && c1.preset_index >= 0);
    CHECK(c2.group_source == MIYURA_RIG_GROUP_SOURCE_TOPOLOGY && c2.rule_index == -1 && c2.preset_index >= 0 &&
          c2.skip_reason == MIYURA_RIG_SKIP_NONE);
    // 名字不命中：统一走几何分类器（的“只兜底躯干 / 头部之下的干净链”已删除），不再有“没有预设”的链
    CHECK(c3.group_source == MIYURA_RIG_GROUP_SOURCE_TOPOLOGY && c3.skip_reason == MIYURA_RIG_SKIP_NONE && c3.preset_index >= 0);
    // 几何分类：头颈区（根高度 > 0.75 H）3 个节点以上的柔软长条 = 长发；腿上的短链 = 默认组（预设 "default"）
    int32_t def = -1, longh = -1;
    CHECK(miyura_rig_find_preset(x.c, "default", 7, &def) == MIYURA_RIG_OK && miyura_rig_find_preset(x.c, "long_hair", 9, &longh) == MIYURA_RIG_OK);
    CHECK(c2.preset_index == longh && c3.preset_index == def);
    (void)head;
}

TEST(topology_fallback_requires_clean_subtree) {
    rs::Ctx x;
    x.conv_identity();
    x.load_rules_file();
    x.load_presets(rs::test_presets_json());
    rs::Synth s;
    int root = s.add("root", -1, 0, 0, 0, 0, 1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    int head = s.add("head", root, 0, 1, 0, 0, 1.5, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    auto a = strand(s, "Bone.", head, p3(0.2, 1.4, 0), kDown, 3);                       // 1,2,3 干净
    auto b = strand(s, "Bone.", head, p3(-0.2, 1.4, 0), kDown, 3);                      // 4,5,6 末端带动画
    s.bones[static_cast<size_t>(b[2])].flags = MIYURA_RIG_BONE_HAS_ANIMATION;
    auto c = strand(s, "Bone.", head, p3(0, 1.4, 0.2), kDown, 3);                       // 7,8,9 含扭转驱动名
    s.bones[static_cast<size_t>(c[1])].name = "twist_Bone";
    x.skeleton(s);
    // 候选由用户确认（这里直接给出全部非动画骨）
    x.candidates({2, 3, 4, 5, 6, 8, 9, 10});
    x.discover_group();
    CHECK(x.chain_count() == 3);
    uint32_t topo = 0, none = 0;
    for (uint32_t i = 0; i < 3; ++i) {
        MiyuraRigChainInfo ci = x.info(i);
        if (ci.group_source == MIYURA_RIG_GROUP_SOURCE_TOPOLOGY) ++topo;
        if (ci.group_source == MIYURA_RIG_GROUP_SOURCE_NONE) ++none;
    }
    // 的“整棵子树干净”门槛已删除：末端带动画、含扭转驱动名的链也由几何分类器给预设（动画 / 扭转由候选建议负责排除）
    CHECK(topo == 3 && none == 0);
    CHECK(x.info(0).group_source == MIYURA_RIG_GROUP_SOURCE_TOPOLOGY);
    (void)a;
}

TEST(manual_interface_overrides_rules) {
    rs::Ctx x;
    x.conv_identity();
    x.load_rules_file();
    x.load_presets(rs::test_presets_json());
    rs::Synth s;
    int root = s.add("root", -1, 0, 0, 0, 0, 1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);            // 0
    int leg = s.add("leg", root, 0, 1, 0, 0, 0.5, 0, MIYURA_RIG_BONE_HAS_ANIMATION);         // 1
    strand(s, "Tentacle", leg, p3(0, 0.5, 0), kDown, 3, 0.1);                         // 2,3,4：未命中、不在躯干下
    strand(s, "skirt_", root, p3(0.3, 1, 0), kDown, 2, 0.1);                         // 5,6 命中 skirt
    x.skeleton(s);
    x.candidates({5, 6});
    x.discover_group();
    CHECK(x.chain_count() == 1 && x.info(0).root_bone == 5);
    // 手动加入根骨 2（连同子树）：自动规则没有它，手动结果算数；未命中规则的手动链归入默认组
    CHECK(miyura_rig_manual_add_chain_root(x.c, 2) == MIYURA_RIG_OK);
    MiyuraRigChainInfo ci{};
    ci.struct_size = sizeof ci;
    CHECK(miyura_rig_get_chain_info(x.c, 0, &ci) == MIYURA_RIG_ERR_WRONG_STATE);  // 需要重新发现
    x.discover_group();
    CHECK(x.chain_count() == 2);
    ci = x.info(0);
    CHECK(ci.root_bone == 2 && (ci.flags & MIYURA_RIG_CHAIN_FLAG_MANUAL_ADDED) &&
          ci.group_source == MIYURA_RIG_GROUP_SOURCE_MANUAL && ci.preset_index >= 0 && ci.skip_reason == 0);
    CHECK((x.bones_of(0) == std::vector<uint32_t>{2, 3, 4}));
    // 改绑到任一分组（规则表里的规则）：ponytail 规则
    int32_t ri = -1;
    for (uint32_t r = 0;; ++r) {
        size_t need = 0;
        char buf[64];
        if (miyura_rig_get_rule_text(x.c, r, MIYURA_RIG_RULE_TEXT_NAME, 0, buf, sizeof buf, &need) != MIYURA_RIG_OK) break;
        if (std::strcmp(buf, "ponytail") == 0) ri = static_cast<int32_t>(r);
    }
    CHECK(ri >= 0);
    CHECK(miyura_rig_set_chain_group(x.c, 0, ri) == MIYURA_RIG_OK);
    CHECK(miyura_rig_group_chains(x.c) == MIYURA_RIG_OK);
    int32_t pony = -1;
    CHECK(miyura_rig_find_preset(x.c, "ponytail", 8, &pony) == MIYURA_RIG_OK);
    ci = x.info(0);
    CHECK(ci.group_source == MIYURA_RIG_GROUP_SOURCE_USER && ci.rule_index == ri && ci.preset_index == pony);
    // 手动结果优先：即使名字命中 skirt，也可以把 skirt 链改绑到 ponytail
    CHECK(x.info(1).group_source == MIYURA_RIG_GROUP_SOURCE_ROOT);
    CHECK(miyura_rig_set_chain_group(x.c, 1, ri) == MIYURA_RIG_OK);
    CHECK(miyura_rig_group_chains(x.c) == MIYURA_RIG_OK);
    CHECK(x.info(1).group_source == MIYURA_RIG_GROUP_SOURCE_USER && x.info(1).preset_index == pony);
    // 手工指定预设 / 排除；改绑结果在重新发现后依然生效（按根骨记录）
    CHECK(miyura_rig_set_chain_preset(x.c, 1, -1) == MIYURA_RIG_OK);
    x.discover_group();
    CHECK(x.info(1).skip_reason == MIYURA_RIG_SKIP_USER);
    CHECK(x.info(0).group_source == MIYURA_RIG_GROUP_SOURCE_USER);
    CHECK(miyura_rig_set_chain_preset(x.c, 1, -2) == MIYURA_RIG_OK);
    CHECK(miyura_rig_set_chain_group(x.c, 1, -1) == MIYURA_RIG_OK);
    CHECK(miyura_rig_group_chains(x.c) == MIYURA_RIG_OK);
    CHECK(x.info(1).group_source == MIYURA_RIG_GROUP_SOURCE_ROOT);
    CHECK(miyura_rig_set_chain_preset(x.c, 1, 99) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK(miyura_rig_set_chain_group(x.c, 1, 99) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    // 移除：连同整棵子树；手动加入的根被移除时只是撤销加入
    CHECK(miyura_rig_manual_remove_chain_root(x.c, 5) == MIYURA_RIG_OK);
    x.discover_group();
    CHECK(x.chain_count() == 1 && x.info(0).root_bone == 2);
    CHECK(miyura_rig_manual_remove_chain_root(x.c, 2) == MIYURA_RIG_OK);  // 撤销手动加入
    x.discover_group();
    CHECK(x.chain_count() == 0);
    CHECK(miyura_rig_manual_clear(x.c) == MIYURA_RIG_OK);
    x.discover_group();
    CHECK(x.chain_count() == 1 && x.info(0).root_bone == 5);
    CHECK(miyura_rig_manual_add_chain_root(x.c, 99) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    // 手动加入一个分叉：整棵子树进入候选，主干与分支按同一规则选
    rs::Synth t;
    int tr = t.add("r", -1, 0, 0, 0, 0, 1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    int f = t.add("f", tr, 0, 1, 0, 0, 1.1, 0);
    double h[3] = {0, 1.1, 0}, d1[3] = {0, 1, 0}, d2[3] = {1, 0, 0};
    t.add_dir("m", f, h, d1, 0.1);
    t.add_dir("n", f, h, d2, 0.1);
    x.skeleton(t);
    CHECK(miyura_rig_manual_add_chain_root(x.c, 1) == MIYURA_RIG_OK);
    x.discover_group();
    CHECK(x.chain_count() == 2 && (x.bones_of(0) == std::vector<uint32_t>{1, 2}) && x.info(1).parent_chain == 0);
}

// 末骨有效骨尾：唯一子骨、几何骨尾背向子骨头部时取子骨头部；骨尾顺向、多子骨、无子骨或子骨头部重合时不变
TEST(chain_last_tail_reversed_single_child) {
    using namespace miyura_rig;
    auto bone = [](float hy, float ty, int parent) {
        Bone b;
        b.parent = parent;
        b.head[1] = hy;
        b.tail[1] = ty;
        b.length = std::fabs(static_cast<double>(ty) - hy);
        return b;
    };
    Skeleton sk;
    sk.bones = {bone(1.0f, 1.2f, -1), bone(0.9f, 1.0f, 0), bone(0.8f, 0.85f, 1)};  // 0 -> 1 -> 2，骨 0、1 尾朝上（背向子骨）
    sk.children = {{1}, {2}, {}};
    float t[3];
    chain_last_tail(sk, 0, t);
    CHECK(t[0] == 0.0f && t[1] == 0.9f && t[2] == 0.0f);  // 反向 -> 子骨头部
    chain_last_tail(sk, 2, t);
    CHECK(t[1] == 0.85f);  // 无子骨 -> 原骨尾
    sk.bones[0].tail[1] = 0.7f;  // 顺向
    chain_last_tail(sk, 0, t);
    CHECK(t[1] == 0.7f);
    sk.bones[0].tail[1] = 1.2f;
    sk.bones.push_back(bone(0.95f, 0.9f, 0));  // 第二个子骨 -> 不改
    sk.children = {{1, 3}, {2}, {}, {}};
    chain_last_tail(sk, 0, t);
    CHECK(t[1] == 1.2f);
    sk.children = {{1}, {2}, {}, {}};
    sk.bones[1].head[1] = 1.0f;  // 子骨头部与本骨头部重合 -> 不改
    chain_last_tail(sk, 0, t);
    CHECK(t[1] == 1.2f);
    // 链节点：单骨链尾端节点取有效骨尾
    ChainTopo c;
    c.bones = {0};
    c.tail_node = 1;
    sk.bones[1].head[1] = 0.9f;
    const std::vector<Vec3f> P = chain_node_positions(sk, c, false);
    CHECK(P.size() == 2u && P[1][1] == 0.9f);
}

TFW_MAIN()
