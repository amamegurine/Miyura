// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// r5d：X5（参考系解算、惯性分离与瞬移保护）与 X10（外部节点抓取与目标牵引）在 miyura_rig 中的接入。
// 覆盖：宿主输入 ABI 与校验定位、非中性启用与手工组装参数块的逐位一致、全中性不启用、热更新（节点状态与 H 类历史保留、零堆分配、
// 拓扑拒收）、在线 / 整段离线 / 分段离线逐位一致、快照缓存重演、X10 目标换算与单次舍入。
#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include "hostin_x510.h"
#include "r4_alloc.h"
#include "rig_ext_common.h"
#include "miyura/miyura_field_codes.h"

using namespace miyura_rig;
using rs::new_err;

namespace {

// ------------------------------------------------------------------ 通用小工具
struct BlockIn {
    uint32_t id;
    std::vector<uint8_t> bytes;
};

MiyuraInstance* make_core(const BuiltModel& bm, const std::vector<BlockIn>& blocks) {
    MiyuraTimeAdapterConfig ta{};
    ta.struct_size = sizeof ta;
    ta.policy = MIYURA_TIME_POLICY_MANUAL_ONLY;
    MiyuraModelDesc md = bm.desc_ex;
    std::vector<MiyuraExtensionSelection> es(blocks.size());
    for (size_t i = 0; i < blocks.size(); ++i) {
        es[i] = MiyuraExtensionSelection{};
        es[i].struct_size = sizeof(MiyuraExtensionSelection);
        es[i].extension_id = blocks[i].id;
        es[i].version = 1;
        es[i].params_bytes = static_cast<uint32_t>(blocks[i].bytes.size());
        es[i].params = blocks[i].bytes.data();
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
    return a.pos.size() == b.pos.size() &&
           std::memcmp(a.pos.data(), b.pos.data(), a.pos.size() * sizeof(MiyuraVec3)) == 0;
}

MiyuraRigSession* make_session(const rs::Ctx& ctx, uint32_t policy, bool cache = false, MiyuraRigError* err = nullptr) {
    MiyuraRigSessionConfig cfg = rx::make_cfg(policy);
    if (cache) {
        cfg.discontinuity_policy = MIYURA_RIG_DISCONTINUITY_SNAPSHOT_CACHE;
        cfg.snapshot_interval = 4;
        cfg.max_snapshots = 8;
        cfg.history_capacity = 40;
    }
    MiyuraRigSession* s = nullptr;
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_session_create(ctx.c, &cfg, &s, err ? err : &e) == MIYURA_RIG_OK && s);
    return s;
}

int find_bone(const rx::Scene& sc, const char* name) {
    const auto& b = sc.skel().bones;
    for (size_t i = 0; i < b.size(); ++i)
        if (b[i].name == name) return static_cast<int>(i);
    CHECK(false);
    return -1;
}

std::string preset_name_of_src(const rx::Scene& sc, uint32_t src) {
    const ModelState& st = sc.ctx.c->model;
    const int32_t pi = st.chains[src].preset_index;
    return pi >= 0 ? sc.ctx.c->presets.presets[static_cast<size_t>(pi)].name : std::string();
}

void put_u32(std::vector<uint8_t>& b, size_t off, uint32_t v) { std::memcpy(&b[off], &v, 4); }
void put_f(std::vector<uint8_t>& b, size_t off, float v) { std::memcpy(&b[off], &v, 4); }

// 一条在线帧：返回 q / p
struct Out {
    std::vector<float> q, p;
};

// 公用动画输入（行主序 float64）
void frame_mats(const rx::Scene& sc, int64_t f, std::vector<double>& m) { rx::anim_matrices(sc.syn, f, m); }

uint32_t out_bones(const MiyuraRigSession* s) {
    MiyuraRigSessionInfo si{};
    si.struct_size = sizeof si;
    CHECK(miyura_rig_session_query_info(s, &si) == MIYURA_RIG_OK);
    return si.output_bone_count;
}

// ------------------------------------------------------------------ X5 预设 / 手工参数块
// 预设 skirt 的 X5 字段：全部非中性，fade 在途
std::string x5_json_for(const std::string& name) {
    if (name == "skirt")
        return "{\"x5\":{\"translation_ratio\":0.5,\"rotation_ratio\":0.2,\"inertia_cap\":0.3,\"blend_weight\":0.6,"
               "\"jump_translation_threshold\":0.004,\"jump_policy\":3,\"fade_frames\":4}}";
    return std::string();
}

struct X5Rec {
    float tr = -1.0f, rot = -1.0f, cap = -1.0f, bw = 0.0f, jt = 0.0f, jr = 0.0f;
    uint32_t ref = 0xFFFFFFFFu, policy = 0, fade = 0;
};

std::vector<uint8_t> x5_block(const std::vector<X5Rec>& recs) {
    std::vector<uint8_t> b(16 + 36 * recs.size(), 0);
    put_u32(b, 0, static_cast<uint32_t>(b.size()));
    put_u32(b, 4, static_cast<uint32_t>(recs.size()));
    for (size_t i = 0; i < recs.size(); ++i) {
        const size_t o = 16 + 36 * i;
        put_f(b, o, recs[i].tr);
        put_f(b, o + 4, recs[i].rot);
        put_f(b, o + 8, recs[i].cap);
        put_f(b, o + 12, recs[i].bw);
        put_f(b, o + 16, recs[i].jt);
        put_f(b, o + 20, recs[i].jr);
        put_u32(b, o + 24, recs[i].ref);
        put_u32(b, o + 28, recs[i].policy);
        put_u32(b, o + 32, recs[i].fade);
    }
    return b;
}

// 给 skirt 链指定参考骨 spine（其余链无）。须在 sc.build 之前调用。
void set_skirt_ref(rx::Scene& sc, int bone) {
    const ModelState& st = sc.ctx.c->model;
    std::vector<int32_t> v(st.chains.size(), -1);
    for (uint32_t i = 0; i < v.size(); ++i)
        if (preset_name_of_src(sc, i) == "skirt") v[i] = bone;
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_chain_reference_bones(sc.ctx.c, v.data(), static_cast<uint32_t>(v.size()), &e) == MIYURA_RIG_OK);
}

std::vector<uint8_t> manual_x5(const rx::Scene& sc) {
    const BuiltModel& bm = sc.model();
    const int spine = find_bone(sc, "spine");
    const uint32_t id = static_cast<uint32_t>(std::lower_bound(bm.collision_bones.begin(), bm.collision_bones.end(),
                                                               static_cast<uint32_t>(spine)) -
                                              bm.collision_bones.begin());
    std::vector<X5Rec> recs(bm.layout.size());
    for (uint32_t mi = 0; mi < recs.size(); ++mi) {
        if (preset_name_of_src(sc, bm.src_of_model[mi]) != "skirt") continue;
        X5Rec& r = recs[mi];
        r.tr = 0.5f;
        r.rot = 0.2f;
        r.cap = 0.3f;
        r.bw = 0.6f;
        r.jt = 0.004f;
        r.ref = id;
        r.policy = 3;
        r.fade = 4;
    }
    return x5_block(recs);
}

// ------------------------------------------------------------------ X10 工具
struct Tgt {
    int bone;
    double pos[3];
    float w, cap;
    uint32_t flags;
};

MiyuraRigGrabTarget gt(const Tgt& t) {
    MiyuraRigGrabTarget g{};
    g.bone = static_cast<uint32_t>(t.bone);
    g.flags = t.flags;
    g.position[0] = t.pos[0];
    g.position[1] = t.pos[1];
    g.position[2] = t.pos[2];
    g.weight = t.w;
    g.max_pull_distance = t.cap;
    return g;
}

// (模型链, 节点) 键，来自模型输出槽位
void key_of(const BuiltModel& bm, int bone, uint32_t& chain, uint32_t& node) {
    for (const OutSlot& s : bm.slots)
        if (static_cast<int>(s.bone) == bone) {
            chain = s.model_chain;
            node = s.node;
            return;
        }
    CHECK(false);
}

// 本帧的目标集合（按键升序）。f % 5 == 4 时无目标。位置 = 骨骼头静止位置 + 随帧偏移（宿主 = 权威，单位矩阵约定）
std::vector<Tgt> frame_targets(const rx::Scene& sc, const std::vector<int>& bones, int64_t f) {
    std::vector<Tgt> v;
    if (f % 5 == 4) return v;
    const BuiltModel& bm = sc.model();
    for (size_t i = 0; i < bones.size(); ++i) {
        const auto& h = sc.syn.bones[static_cast<size_t>(bones[i])].head;
        Tgt t{};
        t.bone = bones[i];
        t.pos[0] = h[0] + 0.10 * std::sin(0.3 * static_cast<double>(f) + static_cast<double>(i));
        t.pos[1] = h[1] + 0.05;
        t.pos[2] = h[2] - 0.08 * std::cos(0.2 * static_cast<double>(f));
        t.w = 0.5f + 0.1f * static_cast<float>(i % 4);
        t.cap = (i % 3 == 0) ? -1.0f : 0.02f;
        t.flags = (i % 2) ? 1u : 0u;
        v.push_back(t);
    }
    std::sort(v.begin(), v.end(), [&](const Tgt& a, const Tgt& b) {
        uint32_t ca, na, cb, nb;
        key_of(bm, a.bone, ca, na);
        key_of(bm, b.bone, cb, nb);
        return ca != cb ? ca < cb : na < nb;
    });
    return v;
}

// 手工组装每帧块（权威 = 宿主，单位矩阵约定；位置与上限经 float 单次舍入）
std::vector<uint8_t> hand_block(const BuiltModel& bm, const std::vector<Tgt>& v) {
    std::vector<uint8_t> b(12 + 32 * v.size(), 0);
    put_u32(b, 0, static_cast<uint32_t>(b.size()));
    put_u32(b, 4, static_cast<uint32_t>(v.size()));
    for (size_t k = 0; k < v.size(); ++k) {
        const size_t o = 12 + 32 * k;
        uint32_t c = 0, n = 0;
        key_of(bm, v[k].bone, c, n);
        put_u32(b, o, c);
        put_u32(b, o + 4, n);
        for (int a = 0; a < 3; ++a) put_f(b, o + 8 + 4 * a, static_cast<float>(v[k].pos[a]));
        put_f(b, o + 20, v[k].w);
        put_f(b, o + 24, v[k].cap);
        put_u32(b, o + 28, v[k].flags);
    }
    return b;
}

void set_param(rs::Ctx& c, uint32_t ext, const char* name, float v) {
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_extension_param(c.c, ext, name, std::strlen(name), &v, 1, &e) == MIYURA_RIG_OK);
}

const std::string kPlain = rx::presets_with_ext([](const std::string&) { return std::string(); });

// X10 场景：启用 X10（上限 8）。返回要抓取的骨骼（skirt_i_2 / skirt_i_3 与 ponytail_2）
void x10_enable(rx::Scene& sc, float max_targets = 8.0f) {
    set_param(sc.ctx, 10, "max_targets_per_frame", max_targets);
    CHECK(sc.build() == MIYURA_RIG_OK);
}
std::vector<int> grab_bones(const rx::Scene& sc) {
    std::vector<int> v;
    for (int i = 0; i < 4; ++i) {
        v.push_back(find_bone(sc, ("skirt_" + std::to_string(i) + "_2").c_str()));
        if (i % 2 == 0) v.push_back(find_bone(sc, ("skirt_" + std::to_string(i) + "_3").c_str()));
    }
    v.push_back(find_bone(sc, "ponytail_2"));
    return v;
}

void run_online(MiyuraRigSession* s, rx::Scene& sc, const std::vector<int>& bones, int n, Out& out, bool use_targets = true,
                int start = 0) {
    const uint32_t nout = out_bones(s);
    out.q.assign(static_cast<size_t>(n) * nout * 4, 0);
    out.p.assign(static_cast<size_t>(n) * nout * 3, 0);
    std::vector<double> m;
    MiyuraRigError e = new_err();
    for (int i = 0; i < n; ++i) {
        const int f = start + i;
        frame_mats(sc, f, m);
        MiyuraRigFrameInfo fi = rx::make_finfo(f);
        if (use_targets) {
            std::vector<Tgt> tv = frame_targets(sc, bones, f);
            std::vector<MiyuraRigGrabTarget> g;
            for (const Tgt& t : tv) g.push_back(gt(t));
            CHECK(miyura_rig_session_set_grab_targets(s, g.empty() ? nullptr : g.data(), static_cast<uint32_t>(g.size()),
                                                      &e) == MIYURA_RIG_OK);
        }
        CHECK(miyura_rig_session_step_online(s, m.data(), nullptr, &fi, &out.q[static_cast<size_t>(i) * nout * 4],
                                             &out.p[static_cast<size_t>(i) * nout * 3], nullptr, &e) == MIYURA_RIG_OK);
    }
}

bool same_out(const Out& a, const Out& b) {
    return a.q.size() == b.q.size() && std::memcmp(a.q.data(), b.q.data(), a.q.size() * 4) == 0 &&
           std::memcmp(a.p.data(), b.p.data(), a.p.size() * 4) == 0;
}

}  // namespace

// ====================================================================== X5
TEST(x5_registered_and_reference_bone_abi) {
    MiyuraRigExtensionInfo ei{};
    ei.struct_size = sizeof ei;
    bool f5 = false, f10 = false;
    for (uint32_t i = 0; i < miyura_rig_extension_count(); ++i) {
        CHECK(miyura_rig_get_extension_info(i, &ei) == MIYURA_RIG_OK);
        if (ei.extension_id == 5) f5 = ei.implemented == 1 && ei.field_count == 8;
        if (ei.extension_id == 10) f10 = ei.implemented == 1 && ei.field_count == 3;
    }
    CHECK(f5 && f10);

    rx::Scene sc(rx::presets_with_ext(x5_json_for));
    MiyuraRigError e = new_err();
    const uint32_t n = static_cast<uint32_t>(sc.ctx.c->model.chains.size());
    std::vector<int32_t> v(n, -1);
    CHECK(miyura_rig_set_chain_reference_bones(sc.ctx.c, v.data(), n + 1, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    v[1] = 9999;
    CHECK(miyura_rig_set_chain_reference_bones(sc.ctx.c, v.data(), n, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK(e.code == MIYURA_RIG_CODE_BAD_BONE_INDEX && e.chain_index == 1 && e.bone_index == 9999);
    v[1] = -2;
    CHECK(miyura_rig_set_chain_reference_bones(sc.ctx.c, v.data(), n, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK(miyura_rig_set_chain_reference_bones(sc.ctx.c, nullptr, 3, &e) == MIYURA_RIG_ERR_NULL_POINTER);
    v[1] = find_bone(sc, "spine");
    CHECK(miyura_rig_set_chain_reference_bones(sc.ctx.c, v.data(), n, &e) == MIYURA_RIG_OK);
    CHECK(!sc.ctx.c->model.built_valid);  // 设置使构建结果作废
    size_t need = 0;
    std::vector<int32_t> back(n);
    CHECK(miyura_rig_get_chain_reference_bones(sc.ctx.c, back.data(), back.size(), &need) == MIYURA_RIG_OK && need == n);
    CHECK(back == v);
    CHECK(miyura_rig_set_chain_reference_bones(sc.ctx.c, nullptr, 0, &e) == MIYURA_RIG_OK);
    CHECK(miyura_rig_get_chain_reference_bones(sc.ctx.c, nullptr, 0, &need) == MIYURA_RIG_OK && need == 0);
}

TEST(x5_session_matches_hand_assembled_core_instance) {
    rx::Scene sc(rx::presets_with_ext(x5_json_for));
    set_skirt_ref(sc, find_bone(sc, "spine"));
    CHECK(sc.build() == MIYURA_RIG_OK);
    const BuiltModel& bm = sc.model();
    CHECK(bm.ext_blocks.size() == 1 && bm.ext_blocks[0].id == 5);
    const std::vector<uint8_t> blk = manual_x5(sc);
    CHECK(blk == bm.ext_blocks[0].bytes);
    // 参考骨已并入碰撞骨表（spine 已因碰撞体在表内；再确认 bone_id 对应）
    CHECK(std::binary_search(bm.collision_bones.begin(), bm.collision_bones.end(),
                             static_cast<uint32_t>(find_bone(sc, "spine"))));

    MiyuraRigSession* s = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    size_t need = 0;
    uint32_t ids[2] = {};
    CHECK(miyura_rig_session_get_extensions(s, ids, 2, &need) == MIYURA_RIG_OK && need == 1 && ids[0] == 5);
    MiyuraInstance* b = make_core(bm, {{5, blk}});
    MiyuraInstance* c = make_core(bm, {});
    rx::CoreDriver da(s->inst, bm, sc.skel()), db(b, bm, sc.skel()), dc(c, bm, sc.skel());
    bool differs = false;
    for (int k = 0; k < 40; ++k) {
        CHECK(da.step(s->inst) == MIYURA_OK && db.step(b) == MIYURA_OK && dc.step(c) == MIYURA_OK);
        CHECK(same_positions(da, db));
        if (!same_positions(da, dc)) differs = true;
    }
    CHECK(differs);
    CHECK(rx::save_state(s->inst) == rx::save_state(b));
    miyura_destroy(b);
    miyura_destroy(c);
    miyura_rig_session_destroy(s);
}

TEST(x5_neutral_is_not_enabled_and_matches_legacy_instance) {
    // 预设写了 x5 但全是中性值；无参考骨
    rx::Scene sc(rx::presets_with_ext([](const std::string& n) {
        return n == "skirt" ? std::string("{\"x5\":{\"translation_ratio\":-1,\"rotation_ratio\":-1,\"inertia_cap\":-1,"
                                          "\"blend_weight\":0,\"jump_translation_threshold\":0.5,\"jump_policy\":0}}")
                            : std::string();
    }));
    CHECK(sc.model().ext_blocks.empty());
    MiyuraRigSession* s = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    MiyuraInstance* legacy = make_core(sc.model(), {});
    rx::CoreDriver da(s->inst, sc.model(), sc.skel()), dl(legacy, sc.model(), sc.skel());
    for (int k = 0; k < 30; ++k) {
        CHECK(da.step(s->inst) == MIYURA_OK && dl.step(legacy) == MIYURA_OK);
        CHECK(same_positions(da, dl));
    }
    CHECK(rx::save_state(s->inst) == rx::save_state(legacy));
    miyura_destroy(legacy);
    miyura_rig_session_destroy(s);
}

TEST(x5_validate_mapping_to_field_chain_and_bone) {
    // (a) blend_weight > 0 但没有参考骨 -> 0x0022，定位到 blend_weight 与 skirt 链
    {
        rx::Scene sc(rx::presets_with_ext(x5_json_for));  // 构建本身会失败：Scene 构造已 build（失败不 CHECK）
        MiyuraRigError e = new_err();
        CHECK(sc.build(MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST, &e) == MIYURA_RIG_ERR_CORE_REJECTED);
        CHECK(e.reserved0 == 0x00050022u);
        CHECK(e.chain_index >= 0 && preset_name_of_src(sc, static_cast<uint32_t>(e.chain_index)) == "skirt");
        CHECK(std::string(e.path).find("/extensions/x5/blend_weight") != std::string::npos);
        CHECK(e.bone_name[0] != '\0' && std::string(e.bone_name).rfind("skirt_", 0) == 0);
    }
    // (b) jump_policy != 0 且两阈值皆 0 -> 0x0024，字段 jump_policy
    {
        rx::Scene sc(rx::presets_with_ext([](const std::string& n) {
            return n == "ponytail" ? std::string("{\"x5\":{\"jump_policy\":2}}") : std::string();
        }));
        MiyuraRigError e = new_err();
        CHECK(sc.build(MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST, &e) == MIYURA_RIG_ERR_CORE_REJECTED);
        CHECK(e.reserved0 == 0x00050024u);
        CHECK(e.chain_index >= 0 && preset_name_of_src(sc, static_cast<uint32_t>(e.chain_index)) == "ponytail");
        CHECK(std::string(e.path).find("/extensions/x5/jump_policy") != std::string::npos);
        CHECK(std::string(e.bone_name).rfind("ponytail", 0) == 0);
    }
    // (c) translation_ratio = -0.5 -> 0x0040（预设范围放行，核心拒收）
    {
        rx::Scene sc(rx::presets_with_ext([](const std::string& n) {
            return n == "skirt" ? std::string("{\"x5\":{\"translation_ratio\":-0.5}}") : std::string();
        }));
        MiyuraRigError e = new_err();
        CHECK(sc.build(MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST, &e) == MIYURA_RIG_ERR_CORE_REJECTED);
        CHECK(e.reserved0 == 0x00050040u && e.core_status == MIYURA_ERR_INVALID_DOMAIN);
        CHECK(std::string(e.path).find("/extensions/x5/translation_ratio") != std::string::npos);
    }
    // (d) jump_policy = 3 而 fade_frames = 0 -> 0x0023
    {
        rx::Scene sc(rx::presets_with_ext([](const std::string& n) {
            return n == "skirt" ? std::string("{\"x5\":{\"jump_translation_threshold\":0.1,\"jump_policy\":3}}") : std::string();
        }));
        MiyuraRigError e = new_err();
        CHECK(sc.build(MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST, &e) == MIYURA_RIG_ERR_CORE_REJECTED);
        CHECK(e.reserved0 == 0x00050023u);
        CHECK(std::string(e.path).find("/extensions/x5/fade_frames") != std::string::npos);
    }
    // (e) 预设层范围：jump_policy = 4、fade_frames 非整数在加载时就被拒
    {
        rs::Ctx c;
        c.conv_identity();
        c.load_rules_file();
        std::string bad = rx::presets_with_ext([](const std::string& n) {
            return n == "skirt" ? std::string("{\"x5\":{\"jump_policy\":4}}") : std::string();
        });
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_load_presets(c.c, bad.data(), bad.size(), &e) != MIYURA_RIG_OK);
    }
}

namespace {
std::string x5_p1_json() {  // 热字段全改；拓扑字段（policy、fade_frames）不变
    return rx::presets_with_ext([](const std::string& n) {
        if (n != "skirt") return std::string();
        return std::string("{\"x5\":{\"translation_ratio\":0.9,\"rotation_ratio\":0.7,\"inertia_cap\":0.05,\"blend_weight\":0.3,"
                           "\"jump_translation_threshold\":0.006,\"jump_rotation_threshold_rad\":0.4,\"jump_policy\":3,"
                           "\"fade_frames\":4}}");
    });
}
}  // namespace

TEST(x5_hot_update_equals_rebuild_with_loaded_state_and_topology_rejected) {
    rx::Scene sc(rx::presets_with_ext(x5_json_for));
    set_skirt_ref(sc, find_bone(sc, "spine"));
    CHECK(sc.build() == MIYURA_RIG_OK);
    MiyuraRigSession* s = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    rx::CoreDriver ds(s->inst, sc.model(), sc.skel());
    for (int k = 0; k < 17; ++k) CHECK(ds.step(s->inst) == MIYURA_OK);
    const std::vector<uint8_t> blob0 = rx::save_state(s->inst);
    const std::vector<MiyuraVec3> before = ds.pos;

    CHECK(sc.reload_presets(x5_p1_json()) == MIYURA_RIG_OK);
    MiyuraRigError err = new_err();
    {
        AllocScope scope;
        CHECK(miyura_rig_session_update_params(s, sc.ctx.c, &err) == MIYURA_RIG_OK);
        CHECK(scope.count() == 0u);
    }
    // 节点状态未被清空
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

    // 参照：新块重建实例并载入更新前的快照（含 H 类历史：参考骨前帧矩阵与衰减计数）
    const BuiltModel& nb = sc.model();
    MiyuraInstance* ref = make_core(nb, {{5, nb.ext_blocks[0].bytes}});
    CHECK(miyura_load_state(ref, blob0.data(), static_cast<uint32_t>(blob0.size())) == MIYURA_OK);
    rx::CoreDriver dr(ref, nb, sc.skel());
    dr.steps = 17;
    for (int k = 0; k < 30; ++k) {
        CHECK(ds.step(s->inst) == MIYURA_OK && dr.step(ref) == MIYURA_OK);
        CHECK(same_positions(ds, dr));
    }
    CHECK(rx::save_state(s->inst) == rx::save_state(ref));
    miyura_destroy(ref);

    // 拓扑改动被拒：jump_policy 2（两阈值非零）
    const std::string pol2 = rx::presets_with_ext([](const std::string& n) {
        return n == "skirt" ? std::string("{\"x5\":{\"translation_ratio\":0.5,\"blend_weight\":0.6,\"jump_translation_threshold\":"
                                          "0.004,\"jump_policy\":2}}")
                            : std::string();
    });
    CHECK(sc.reload_presets(pol2) == MIYURA_RIG_OK);
    {
        AllocScope scope;
        CHECK(miyura_rig_session_update_params(s, sc.ctx.c, &err) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
        CHECK(scope.count() == 0u);
    }
    CHECK(err.code == MIYURA_RIG_CODE_TOPOLOGY_MISMATCH && err.reserved0 == 0x00057FFFu);
    // 改参考骨（属拓扑）也被拒
    CHECK(sc.reload_presets(x5_p1_json()) == MIYURA_RIG_OK);
    CHECK(miyura_rig_session_update_params(s, sc.ctx.c, &err) == MIYURA_RIG_OK);
    set_skirt_ref(sc, find_bone(sc, "head"));
    CHECK(sc.build() == MIYURA_RIG_OK);
    CHECK(miyura_rig_session_update_params(s, sc.ctx.c, &err) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK(err.code == MIYURA_RIG_CODE_TOPOLOGY_MISMATCH);
    miyura_rig_session_destroy(s);
}

TEST(x5_online_offline_chunked_bitwise_identical) {
    rx::Scene sc(rx::presets_with_ext(x5_json_for));
    set_skirt_ref(sc, find_bone(sc, "spine"));
    CHECK(sc.build() == MIYURA_RIG_OK);
    const uint32_t nb = static_cast<uint32_t>(sc.syn.bones.size());
    const uint32_t N = 26;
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
        const uint32_t nout = out_bones(on);
        std::vector<float> qa(N * nout * 4), pa(N * nout * 3), qb(N * nout * 4), pb(N * nout * 3), qc(N * nout * 4),
            pc(N * nout * 3);
        MiyuraRigError e = new_err();
        for (uint32_t i = 0; i < N; ++i)
            CHECK(miyura_rig_session_step_online(on, &all[static_cast<size_t>(i) * nb * 16], nullptr, &fi[i], &qa[i * nout * 4],
                                                 &pa[i * nout * 3], nullptr, &e) == MIYURA_RIG_OK);
        CHECK(miyura_rig_session_bake_offline(off, all.data(), nullptr, fi.data(), N, qb.data(), pb.data(), nullptr, &e) ==
              MIYURA_RIG_OK);
        const uint32_t cuts[] = {0, 5, 6, 13, 26};
        for (int k = 0; k < 4; ++k)
            CHECK(miyura_rig_session_bake_offline(chk, &all[static_cast<size_t>(cuts[k]) * nb * 16], nullptr, &fi[cuts[k]],
                                                  cuts[k + 1] - cuts[k], &qc[cuts[k] * nout * 4], &pc[cuts[k] * nout * 3],
                                                  nullptr, &e) == MIYURA_RIG_OK);
        CHECK(std::memcmp(qa.data(), qb.data(), qa.size() * 4) == 0 && std::memcmp(pa.data(), pb.data(), pa.size() * 4) == 0);
        CHECK(std::memcmp(qa.data(), qc.data(), qa.size() * 4) == 0 && std::memcmp(pa.data(), pc.data(), pa.size() * 4) == 0);
        // 状态（含 X5 的 H 类历史）也一致
        CHECK(rx::save_state(on->inst) == rx::save_state(off->inst));
        CHECK(rx::save_state(on->inst) == rx::save_state(chk->inst));
        miyura_rig_session_destroy(on);
        miyura_rig_session_destroy(off);
        miyura_rig_session_destroy(chk);
    }
    // X5 确实影响输出
    rx::Scene plain(kPlain);
    MiyuraRigSession *x = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY),
                     *p = make_session(plain.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    const uint32_t nout = out_bones(x);
    std::vector<float> qx(N * nout * 4), qp(N * nout * 4);
    CHECK(miyura_rig_session_bake_offline(x, all.data(), nullptr, fi.data(), N, qx.data(), nullptr, nullptr, nullptr) == MIYURA_RIG_OK);
    CHECK(miyura_rig_session_bake_offline(p, all.data(), nullptr, fi.data(), N, qp.data(), nullptr, nullptr, nullptr) == MIYURA_RIG_OK);
    CHECK(std::memcmp(qx.data(), qp.data(), qx.size() * 4) != 0);
    miyura_rig_session_destroy(x);
    miyura_rig_session_destroy(p);
}

// ====================================================================== X10
TEST(x10_instance_fields_enable_rules_and_neutral_equivalence) {
    // 默认（上限 0）不启用
    rx::Scene sc(kPlain);
    CHECK(sc.model().ext_blocks.empty());
    set_param(sc.ctx, 10, "global_weight_scale", 0.5f);
    CHECK(sc.build() == MIYURA_RIG_OK);
    CHECK(sc.model().ext_blocks.empty());  // 只改热字段不启用
    // 上限 > 0 启用，块 20 字节
    x10_enable(sc, 16.0f);
    CHECK(sc.model().ext_blocks.size() == 1 && sc.model().ext_blocks[0].id == 10 && sc.model().ext_blocks[0].bytes.size() == 20);
    std::vector<uint8_t> want(20, 0);
    put_u32(want, 0, 20);
    put_u32(want, 4, 16);
    put_f(want, 8, 0.5f);
    put_f(want, 12, -1.0f);
    CHECK(sc.model().ext_blocks[0].bytes == want);
    // 范围
    MiyuraRigError e = new_err();
    float v = 4097.0f;
    CHECK(miyura_rig_set_extension_param(sc.ctx.c, 10, "max_targets_per_frame", 21, &v, 1, &e) != MIYURA_RIG_OK);
    v = -0.0f;
    CHECK(miyura_rig_set_extension_param(sc.ctx.c, 10, "global_weight_scale", 19, &v, 1, &e) != MIYURA_RIG_OK);
    v = 1.5f;
    CHECK(miyura_rig_set_extension_param(sc.ctx.c, 10, "global_weight_scale", 19, &v, 1, &e) != MIYURA_RIG_OK);

    // 启用但从不传目标 / 传 0 个目标：与不启用 X10 的会话输出逐位一致
    rx::Scene plain(kPlain);
    const std::vector<int> bones = grab_bones(sc);
    for (uint32_t pol : {MIYURA_RIG_TIME_POLICY_MANUAL_ONLY, MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP}) {
        MiyuraRigSession *a = make_session(sc.ctx, pol), *b = make_session(plain.ctx, pol), *c = make_session(sc.ctx, pol);
        Out oa, ob, oc;
        run_online(a, sc, bones, 20, oa, false);
        run_online(b, plain, bones, 20, ob, false);
        for (int i = 0; i < 20; ++i) {  // c：每帧显式 0 个目标
            CHECK(miyura_rig_session_set_grab_targets(c, nullptr, 0, &e) == MIYURA_RIG_OK);
            std::vector<double> m;
            frame_mats(sc, i, m);
            MiyuraRigFrameInfo fi = rx::make_finfo(i);
            const uint32_t nout = out_bones(c);
            if (i == 0) {
                oc.q.assign(20u * nout * 4, 0);
                oc.p.assign(20u * nout * 3, 0);
            }
            CHECK(miyura_rig_session_step_online(c, m.data(), nullptr, &fi, &oc.q[static_cast<size_t>(i) * nout * 4],
                                                 &oc.p[static_cast<size_t>(i) * nout * 3], nullptr, &e) == MIYURA_RIG_OK);
        }
        CHECK(same_out(oa, ob) && same_out(oa, oc));
        miyura_rig_session_destroy(a);
        miyura_rig_session_destroy(b);
        miyura_rig_session_destroy(c);
    }
}

TEST(x10_compose_matches_hand_block_and_core_instance) {
    rx::Scene sc(kPlain);
    x10_enable(sc, 16.0f);
    set_param(sc.ctx, 10, "global_weight_scale", 0.8f);
    set_param(sc.ctx, 10, "max_pull_distance", 0.03f);
    CHECK(sc.build() == MIYURA_RIG_OK);
    const BuiltModel& bm = sc.model();
    const std::vector<int> bones = grab_bones(sc);

    // (1) 核心层：会话实例（经 CoreDriver 驱动）与手工装配参数块的实例逐位一致，每帧块相同
    MiyuraRigSession* s = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    std::vector<uint8_t> pblk(20, 0);
    put_u32(pblk, 0, 20);
    put_u32(pblk, 4, 16);
    put_f(pblk, 8, 0.8f);
    put_f(pblk, 12, 0.03f);
    CHECK(pblk == bm.ext_blocks[0].bytes);
    MiyuraInstance* ref = make_core(bm, {{10, pblk}});
    MiyuraInstance* plain_core = make_core(bm, {});
    rx::CoreDriver da(s->inst, bm, sc.skel()), db(ref, bm, sc.skel()), dp(plain_core, bm, sc.skel());
    auto drive = [&](rx::CoreDriver& d, MiyuraInstance* inst, const std::vector<uint8_t>* blk) {
        // 复制 CoreDriver::step 的输入组装，仅追加每帧扩展块
        const double tx = 0.06 * std::sin(0.31 * static_cast<double>(d.steps));
        const double tz = 0.04 * std::cos(0.23 * static_cast<double>(d.steps));
        for (uint32_t k = 0; k < d.ext_n; ++k) {
            const int32_t b = d.ext_bones[k];
            static const float ident[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
            rx::CoreDriver::place(b >= 0 ? sc.skel().bones[static_cast<size_t>(b)].rest : ident, tx, tz, d.ext[k]);
        }
        for (uint32_t j = 0; j < d.coll_n; ++j) {
            d.cb[j].bone_id = j;
            rx::CoreDriver::place(sc.skel().bones[d.coll_bones[j]].rest, tx, tz, d.cb[j].transform);
        }
        for (uint32_t c = 0; c < d.chains; ++c) {
            if (d.steps == 0) {
                d.ctl[c].reset_mode = MIYURA_RESET_POSE_LIST;
                d.ctl[c].reset_pose_count = d.layout[c].node_count - 1;
                d.ctl[c].reset_poses = &d.rest[d.layout[c].first_rest_pose];
            } else {
                d.ctl[c].reset_mode = 0;
                d.ctl[c].reset_pose_count = 0;
                d.ctl[c].reset_poses = nullptr;
            }
        }
        MiyuraExtensionFrameBlock fb{};
        fb.struct_size = sizeof fb;
        fb.extension_id = 10;
        if (blk) {
            fb.data_bytes = static_cast<uint32_t>(blk->size());
            fb.data = blk->data();
        }
        MiyuraFrameInput in{};
        in.struct_size = sizeof in;
        in.frame_index = d.steps + 1;
        in.dt = 1.0f / 60.0f;
        in.role_wind = {0.2f, 0.0f, -0.1f};
        in.external_parent_count = d.ext_n;
        in.chain_count = d.chains;
        in.collision_bone_count = d.coll_n;
        in.external_parent_transforms = d.ext_n ? d.ext.data() : nullptr;
        in.chains = d.ctl.data();
        in.collision_bones = d.coll_n ? d.cb.data() : nullptr;
        in.extension_frame_count = blk ? 1u : 0u;
        in.extension_frames = blk ? &fb : nullptr;
        MiyuraFrameOutput out{};
        out.struct_size = sizeof out;
        out.node_capacity = d.nodes;
        out.terminal_capacity = d.terms;
        out.node_positions = d.pos.data();
        out.node_matrices_unscaled = d.mu.data();
        out.node_matrices_scaled = d.ms.data();
        out.terminal_matrices_unscaled = d.terms ? d.tu.data() : nullptr;
        out.terminal_matrices_scaled = d.terms ? d.ts.data() : nullptr;
        const MiyuraStatus st = miyura_step(inst, &in, &out);
        if (st == MIYURA_OK) ++d.steps;
        return st;
    };
    bool differs = false;
    for (int f = 0; f < 30; ++f) {
        const std::vector<uint8_t> blk = hand_block(bm, frame_targets(sc, bones, f));
        const std::vector<uint8_t>* bp = blk.size() > 12 ? &blk : nullptr;
        CHECK(drive(da, s->inst, bp) == MIYURA_OK && drive(db, ref, bp) == MIYURA_OK && drive(dp, plain_core, nullptr) == MIYURA_OK);
        CHECK(same_positions(da, db));
        if (!same_positions(da, dp)) differs = true;
    }
    CHECK(differs);
    CHECK(rx::save_state(s->inst) == rx::save_state(ref));
    miyura_destroy(ref);
    miyura_destroy(plain_core);
    miyura_rig_session_destroy(s);

    // (2) 会话层：set_grab_targets 编出的块 == 手工块；经 step_online 的输出与“直接注入手工块”的会话逐位一致，且确有牵引效果
    MiyuraRigSession *A = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP),
                     *B = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP),
                     *C = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP);
    const uint32_t nout = out_bones(A);
    MiyuraRigError e = new_err();
    std::vector<double> m;
    bool eff = false;
    for (int f = 0; f < 24; ++f) {
        std::vector<Tgt> tv = frame_targets(sc, bones, f);
        std::vector<MiyuraRigGrabTarget> g;
        for (const Tgt& t : tv) g.push_back(gt(t));
        CHECK(miyura_rig_session_set_grab_targets(A, g.empty() ? nullptr : g.data(), static_cast<uint32_t>(g.size()), &e) ==
              MIYURA_RIG_OK);
        const std::vector<uint8_t> hb = hand_block(bm, tv);
        if (!tv.empty()) {
            CHECK(A->x10_pending && std::memcmp(A->x10_block.data(), hb.data(), hb.size()) == 0);
            std::memcpy(B->x10_block.data(), hb.data(), hb.size());
            B->x10_pending = true;
        } else {
            CHECK(!A->x10_pending);
            B->x10_pending = false;
        }
        frame_mats(sc, f, m);
        MiyuraRigFrameInfo fi = rx::make_finfo(f);
        std::vector<float> qa(nout * 4), qb(nout * 4), qc(nout * 4);
        CHECK(miyura_rig_session_step_online(A, m.data(), nullptr, &fi, qa.data(), nullptr, nullptr, &e) == MIYURA_RIG_OK);
        CHECK(miyura_rig_session_step_online(B, m.data(), nullptr, &fi, qb.data(), nullptr, nullptr, &e) == MIYURA_RIG_OK);
        CHECK(miyura_rig_session_step_online(C, m.data(), nullptr, &fi, qc.data(), nullptr, nullptr, &e) == MIYURA_RIG_OK);
        CHECK(std::memcmp(qa.data(), qb.data(), qa.size() * 4) == 0);
        CHECK(!A->x10_pending);  // 成功帧后消费
        if (std::memcmp(qa.data(), qc.data(), qa.size() * 4) != 0) eff = true;
    }
    CHECK(eff);
    CHECK(rx::save_state(A->inst) == rx::save_state(B->inst));
    miyura_rig_session_destroy(A);
    miyura_rig_session_destroy(B);
    miyura_rig_session_destroy(C);
}

TEST(x10_grab_validation_and_localisation) {
    rx::Scene sc(kPlain);
    x10_enable(sc, 4.0f);
    const BuiltModel& bm = sc.model();
    MiyuraRigSession* s = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    const int b02 = find_bone(sc, "skirt_0_2"), b03 = find_bone(sc, "skirt_0_3"), b01 = find_bone(sc, "skirt_0_1");
    uint32_t mc = 0, nd = 0;
    key_of(bm, b02, mc, nd);
    const int32_t src0 = static_cast<int32_t>(bm.src_of_model[mc]);
    auto mk = [&](int bone, float w = 0.5f, float cap = -1.0f, uint32_t flags = 0) {
        Tgt t{};
        t.bone = bone;
        t.pos[0] = 0.1;
        t.pos[1] = 0.5;
        t.pos[2] = 0.1;
        t.w = w;
        t.cap = cap;
        t.flags = flags;
        return gt(t);
    };
    MiyuraRigError e = new_err();
    auto expect = [&](const std::vector<MiyuraRigGrabTarget>& v, MiyuraRigStatus st, uint32_t local, int32_t k, int32_t chain,
                      int32_t node, const char* bone, int32_t core_status) {
        e = new_err();
        CHECK(miyura_rig_session_set_grab_targets(s, v.data(), static_cast<uint32_t>(v.size()), &e) == st);
        CHECK(e.reserved0 == MIYURA_FIELD_EXT_CODE(10u, local));
        CHECK(e.object_index == k && e.chain_index == chain && e.node_index == node);
        CHECK(std::string(e.bone_name) == bone);
        CHECK(e.core_status == core_status);
    };
    // 先放一个合法的待用块；之后所有失败都不得改变它
    {
        std::vector<MiyuraRigGrabTarget> ok = {mk(b02)};
        CHECK(miyura_rig_session_set_grab_targets(s, ok.data(), 1, &e) == MIYURA_RIG_OK);
    }
    const std::vector<uint8_t> keep = s->x10_block;
    std::vector<MiyuraRigGrabTarget> ok_keep = {mk(b02)};
    // 0x0121：flags 含位 1
    expect({mk(b02, 0.5f, -1.0f, 2u)}, MIYURA_RIG_ERR_INVALID_ARGUMENT, 0x0121, 0, src0, static_cast<int32_t>(nd), "skirt_0_2",
           MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM);
    // 0x0122：乱序（同链 node 2 在 node 1 之前）与重复
    uint32_t mc3 = 0, nd3 = 0;
    key_of(bm, b03, mc3, nd3);
    {  // 乱序不再是错误：本库自行排序
        std::vector<MiyuraRigGrabTarget> uo = {mk(b03), mk(b02)};
        CHECK(miyura_rig_session_set_grab_targets(s, uo.data(), 2, &e) == MIYURA_RIG_OK);
        uint32_t k0 = 0;
        std::memcpy(&k0, &s->x10_block[12 + 4], 4);
        CHECK(k0 == nd);  // 第一条记录是 node 较小的 skirt_0_2
        CHECK(miyura_rig_session_set_grab_targets(s, ok_keep.data(), 1, &e) == MIYURA_RIG_OK);
    }
    expect({mk(b02), mk(b02)}, MIYURA_RIG_ERR_INVALID_ARGUMENT, 0x0122, 1, src0, static_cast<int32_t>(nd), "skirt_0_2",
           MIYURA_ERR_INVALID_ARGUMENT);
    {  // 非相邻重复：object_index 为后出现者的原始下标，byte_offset 为先出现者
        std::vector<MiyuraRigGrabTarget> dv = {mk(b02), mk(b03), mk(b02)};
        expect(dv, MIYURA_RIG_ERR_INVALID_ARGUMENT, 0x0122, 2, src0, static_cast<int32_t>(nd), "skirt_0_2",
               MIYURA_ERR_INVALID_ARGUMENT);
        CHECK(e.byte_offset == 0);
    }
    // 0x0130：不是输出骨骼（hips）与越界骨骼；链 / 节点 -1
    expect({mk(find_bone(sc, "hips"))}, MIYURA_RIG_ERR_INVALID_ARGUMENT, 0x0130, 0, -1, -1, "hips", MIYURA_ERR_INVALID_TOPOLOGY_REF);
    expect({mk(9999)}, MIYURA_RIG_ERR_INVALID_ARGUMENT, 0x0130, 0, -1, -1, "", MIYURA_ERR_INVALID_TOPOLOGY_REF);
    // 0x0132：链根骨（节点 0）
    expect({mk(b01)}, MIYURA_RIG_ERR_INVALID_ARGUMENT, 0x0132, 0, src0, -1, "skirt_0_1", MIYURA_ERR_INVALID_TOPOLOGY_REF);
    // 0x0104：超过上限 4
    {
        std::vector<int> all = grab_bones(sc);
        CHECK(all.size() == 7);
        std::vector<Tgt> tv = frame_targets(sc, all, 0);
        std::vector<MiyuraRigGrabTarget> g;
        for (const Tgt& t : tv) g.push_back(gt(t));
        CHECK(g.size() == 7);
        e = new_err();
        CHECK(miyura_rig_session_set_grab_targets(s, g.data(), 7, &e) == MIYURA_RIG_ERR_LIMIT_EXCEEDED);
        CHECK(e.reserved0 == 0x000A0104u && e.object_index == -1 && e.chain_index == -1 && e.node_index == -1);
    }
    // 0x0140 / 0x0141 / 0x0142
    {
        std::vector<MiyuraRigGrabTarget> v = {mk(b02)};
        v[0].position[1] = std::numeric_limits<double>::quiet_NaN();
        expect(v, MIYURA_RIG_ERR_INVALID_ARGUMENT, 0x0140, 0, src0, static_cast<int32_t>(nd), "skirt_0_2", MIYURA_ERR_INVALID_DOMAIN);
        v[0].position[1] = 1e300;  // 换算后溢出 float
        expect(v, MIYURA_RIG_ERR_INVALID_ARGUMENT, 0x0140, 0, src0, static_cast<int32_t>(nd), "skirt_0_2", MIYURA_ERR_INVALID_DOMAIN);
    }
    expect({mk(b02, -0.0f)}, MIYURA_RIG_ERR_INVALID_ARGUMENT, 0x0141, 0, src0, static_cast<int32_t>(nd), "skirt_0_2", MIYURA_ERR_INVALID_DOMAIN);
    expect({mk(b02, 1.0000001f)}, MIYURA_RIG_ERR_INVALID_ARGUMENT, 0x0141, 0, src0, static_cast<int32_t>(nd), "skirt_0_2", MIYURA_ERR_INVALID_DOMAIN);
    expect({mk(b02, 0.5f, -2.0f)}, MIYURA_RIG_ERR_INVALID_ARGUMENT, 0x0142, 0, src0, static_cast<int32_t>(nd), "skirt_0_2", MIYURA_ERR_INVALID_DOMAIN);
    expect({mk(b02, 0.5f, 2.0e6f)}, MIYURA_RIG_ERR_INVALID_ARGUMENT, 0x0142, 0, src0, static_cast<int32_t>(nd), "skirt_0_2", MIYURA_ERR_INVALID_DOMAIN);
    // 全序：flags 错在后、乱序在前时先报 0x0121（L2 先于 L3）
    expect({mk(b03), mk(b02, 0.5f, -1.0f, 4u)}, MIYURA_RIG_ERR_INVALID_ARGUMENT, 0x0121, 1, src0, static_cast<int32_t>(nd), "skirt_0_2",
           MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM);
    CHECK(s->x10_pending && std::memcmp(s->x10_block.data(), keep.data(), 12 + 32) == 0);  // 失败不改待用块
    // 空指针
    CHECK(miyura_rig_session_set_grab_targets(s, nullptr, 3, &e) == MIYURA_RIG_ERR_NULL_POINTER);
    CHECK(miyura_rig_session_set_grab_targets(nullptr, nullptr, 0, &e) == MIYURA_RIG_ERR_NULL_POINTER);
    // count = 0 清除
    CHECK(miyura_rig_session_set_grab_targets(s, nullptr, 0, &e) == MIYURA_RIG_OK && !s->x10_pending);
    miyura_rig_session_destroy(s);

    // 未启用 X10 的会话：count > 0 报 UNSUPPORTED（0x080B），count = 0 允许
    rx::Scene plain(kPlain);
    MiyuraRigSession* p = make_session(plain.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    std::vector<MiyuraRigGrabTarget> g = {mk(find_bone(plain, "skirt_0_2"))};
    CHECK(miyura_rig_session_set_grab_targets(p, g.data(), 1, &e) == MIYURA_RIG_ERR_UNSUPPORTED);
    CHECK(e.reserved0 == MIYURA_FIELD_EXT_FRAME_NOT_ENABLED);
    CHECK(miyura_rig_session_set_grab_targets(p, nullptr, 0, &e) == MIYURA_RIG_OK);
    miyura_rig_session_destroy(p);
}

TEST(x10_pending_survives_failed_frame_and_is_one_shot) {
    rx::Scene sc(kPlain);
    x10_enable(sc, 16.0f);
    MiyuraRigSession *a = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY),
                     *b = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    const std::vector<int> bones = grab_bones(sc);
    const uint32_t nout = out_bones(a);
    std::vector<double> m;
    frame_mats(sc, 0, m);
    MiyuraRigError e = new_err();
    std::vector<MiyuraRigGrabTarget> g;
    for (const Tgt& t : frame_targets(sc, bones, 0)) g.push_back(gt(t));
    CHECK(miyura_rig_session_set_grab_targets(a, g.data(), static_cast<uint32_t>(g.size()), &e) == MIYURA_RIG_OK);
    // 坏帧信息：步进失败，待用块保留
    MiyuraRigFrameInfo bad = rx::make_finfo(0);
    bad.dt_seconds = -1.0f;
    std::vector<float> qa(nout * 4), qb(nout * 4);
    CHECK(miyura_rig_session_step_online(a, m.data(), nullptr, &bad, qa.data(), nullptr, nullptr, &e) != MIYURA_RIG_OK);
    CHECK(a->x10_pending);
    MiyuraRigFrameInfo fi = rx::make_finfo(0);
    CHECK(miyura_rig_session_step_online(a, m.data(), nullptr, &fi, qa.data(), nullptr, nullptr, &e) == MIYURA_RIG_OK);
    CHECK(!a->x10_pending);
    CHECK(miyura_rig_session_set_grab_targets(b, g.data(), static_cast<uint32_t>(g.size()), &e) == MIYURA_RIG_OK);
    CHECK(miyura_rig_session_step_online(b, m.data(), nullptr, &fi, qb.data(), nullptr, nullptr, &e) == MIYURA_RIG_OK);
    CHECK(std::memcmp(qa.data(), qb.data(), qa.size() * 4) == 0);
    miyura_rig_session_destroy(a);
    miyura_rig_session_destroy(b);
}

TEST(x10_host_convention_single_rounding_blender_and_ue5) {
    rx::Scene sc(kPlain);
    x10_enable(sc, 16.0f);
    const int bone = find_bone(sc, "skirt_1_2");
    MiyuraRigSession *blender = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY),
                     *ue5 = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    MiyuraRigHostConvention hb{}, hu{};
    hb.struct_size = hu.struct_size = sizeof hb;
    CHECK(miyura_rig_get_host_preset(MIYURA_RIG_HOST_PRESET_BLENDER, &hb) == MIYURA_RIG_OK);
    CHECK(miyura_rig_get_host_preset(MIYURA_RIG_HOST_PRESET_UE5, &hu) == MIYURA_RIG_OK);
    MiyuraRigError e = new_err();
    Error ce;
    CHECK(make_host_convention(hb, blender->conv, ce));
    CHECK(make_host_convention(hu, ue5->conv, ce));
    // 同一物理目标：权威空间 (0.5, 0.25, -0.75) m，上限 0.125 m；由各约定的逆映射得到宿主坐标
    const double core[3] = {0.5, 0.25, -0.75};
    auto to_host = [&](const HostConvention& c, double host[3]) {
        for (int j = 0; j < 3; ++j) host[c.perm[j]] = (c.sign[j] * core[j]) / c.unit_scale + c.origin[c.perm[j]];
    };
    MiyuraRigGrabTarget gb{}, gu{};
    gb.bone = gu.bone = static_cast<uint32_t>(bone);
    gb.weight = gu.weight = 0.75f;
    to_host(blender->conv, gb.position);
    to_host(ue5->conv, gu.position);
    gb.max_pull_distance = static_cast<float>(0.125 / blender->conv.unit_scale);
    gu.max_pull_distance = static_cast<float>(0.125 / ue5->conv.unit_scale);
    CHECK(miyura_rig_session_set_grab_targets(blender, &gb, 1, &e) == MIYURA_RIG_OK);
    CHECK(miyura_rig_session_set_grab_targets(ue5, &gu, 1, &e) == MIYURA_RIG_OK);
    CHECK(blender->x10_block == ue5->x10_block);
    float px, py, pz, cap;
    std::memcpy(&px, &blender->x10_block[12 + 8], 4);
    std::memcpy(&py, &blender->x10_block[12 + 12], 4);
    std::memcpy(&pz, &blender->x10_block[12 + 16], 4);
    std::memcpy(&cap, &blender->x10_block[12 + 24], 4);
    CHECK(px == 0.5f && py == 0.25f && pz == -0.75f && cap == 0.125f);
    // 单次舍入：宿主值（double）经双精度换算后一次舍入到 float，等于用 float(double) 直接舍入的结果
    MiyuraRigGrabTarget odd = gu;
    odd.position[0] = 12.345678901234567;  // 厘米
    odd.position[1] = -7.1;
    odd.position[2] = 33.3333333333;
    CHECK(miyura_rig_session_set_grab_targets(ue5, &odd, 1, &e) == MIYURA_RIG_OK);
    double want[3];
    convert_point_d(ue5->conv, odd.position, want);
    for (int a = 0; a < 3; ++a) {
        float got;
        std::memcpy(&got, &ue5->x10_block[12 + 8 + 4 * a], 4);
        const float wf = to_f32(want[a]);
        CHECK(std::memcmp(&got, &wf, 4) == 0);
    }
    // 上限哨兵 -1 原样通过
    MiyuraRigGrabTarget inh = gu;
    inh.max_pull_distance = -1.0f;
    CHECK(miyura_rig_session_set_grab_targets(ue5, &inh, 1, &e) == MIYURA_RIG_OK);
    std::memcpy(&cap, &ue5->x10_block[12 + 24], 4);
    CHECK(cap == -1.0f);
    miyura_rig_session_destroy(blender);
    miyura_rig_session_destroy(ue5);
}

TEST(x10_online_offline_chunked_and_cache_replay_bitwise_identical) {
    rx::Scene sc(kPlain);
    x10_enable(sc, 16.0f);
    set_param(sc.ctx, 10, "global_weight_scale", 0.9f);
    CHECK(sc.build() == MIYURA_RIG_OK);
    const std::vector<int> bones = grab_bones(sc);
    const uint32_t nb = static_cast<uint32_t>(sc.syn.bones.size());
    const uint32_t N = 30;
    std::vector<double> all(static_cast<size_t>(N) * nb * 16);
    std::vector<MiyuraRigFrameInfo> fi(N);
    std::vector<MiyuraRigGrabTarget> flat;
    std::vector<uint32_t> offs(N), cnts(N);
    for (uint32_t i = 0; i < N; ++i) {
        std::vector<double> fm;
        rx::anim_matrices(sc.syn, i, fm);
        std::memcpy(&all[static_cast<size_t>(i) * nb * 16], fm.data(), nb * 16 * sizeof(double));
        fi[i] = rx::make_finfo(i);
        std::vector<Tgt> tv = frame_targets(sc, bones, i);
        offs[i] = static_cast<uint32_t>(flat.size());
        cnts[i] = static_cast<uint32_t>(tv.size());
        for (const Tgt& t : tv) flat.push_back(gt(t));
    }
    for (uint32_t pol : {MIYURA_RIG_TIME_POLICY_MANUAL_ONLY, MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP,
                         MIYURA_RIG_TIME_POLICY_VARIABLE_DIRECT}) {
        MiyuraRigSession *on = make_session(sc.ctx, pol), *off = make_session(sc.ctx, pol), *chk = make_session(sc.ctx, pol);
        const uint32_t nout = out_bones(on);
        std::vector<float> qa(N * nout * 4), pa(N * nout * 3), qb(N * nout * 4), pb(N * nout * 3), qc(N * nout * 4),
            pc(N * nout * 3);
        MiyuraRigError e = new_err();
        for (uint32_t i = 0; i < N; ++i) {
            CHECK(miyura_rig_session_set_grab_targets(on, cnts[i] ? &flat[offs[i]] : nullptr, cnts[i], &e) == MIYURA_RIG_OK);
            CHECK(miyura_rig_session_step_online(on, &all[static_cast<size_t>(i) * nb * 16], nullptr, &fi[i], &qa[i * nout * 4],
                                                 &pa[i * nout * 3], nullptr, &e) == MIYURA_RIG_OK);
        }
        CHECK(miyura_rig_session_bake_offline_grab(off, all.data(), nullptr, fi.data(), N, flat.data(),
                                                   static_cast<uint32_t>(flat.size()), offs.data(), cnts.data(), qb.data(),
                                                   pb.data(), nullptr, &e) == MIYURA_RIG_OK);
        const uint32_t cuts[] = {0, 5, 6, 13, 30};
        for (int k = 0; k < 4; ++k)
            CHECK(miyura_rig_session_bake_offline_grab(
                      chk, &all[static_cast<size_t>(cuts[k]) * nb * 16], nullptr, &fi[cuts[k]], cuts[k + 1] - cuts[k],
                      flat.data(), static_cast<uint32_t>(flat.size()), &offs[cuts[k]], &cnts[cuts[k]],
                      &qc[cuts[k] * nout * 4], &pc[cuts[k] * nout * 3], nullptr, &e) == MIYURA_RIG_OK);
        CHECK(std::memcmp(qa.data(), qb.data(), qa.size() * 4) == 0 && std::memcmp(pa.data(), pb.data(), pa.size() * 4) == 0);
        CHECK(std::memcmp(qa.data(), qc.data(), qa.size() * 4) == 0 && std::memcmp(pa.data(), pc.data(), pa.size() * 4) == 0);
        CHECK(rx::save_state(on->inst) == rx::save_state(off->inst) && rx::save_state(on->inst) == rx::save_state(chk->inst));
        miyura_rig_session_destroy(on);
        miyura_rig_session_destroy(off);
        miyura_rig_session_destroy(chk);
    }
    // 离线变体的错误：目标校验失败带帧号，出错帧之前的会话状态保留；偏移越界
    {
        MiyuraRigSession* s = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
        const uint32_t nout = out_bones(s);
        std::vector<float> q(N * nout * 4);
        std::vector<MiyuraRigGrabTarget> bad = flat;
        bad[offs[7]].weight = -0.0f;  // 第 7 帧
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_session_bake_offline_grab(s, all.data(), nullptr, fi.data(), N, bad.data(),
                                                   static_cast<uint32_t>(bad.size()), offs.data(), cnts.data(), q.data(),
                                                   nullptr, nullptr, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
        CHECK(e.frame_index == 7 && e.reserved0 == 0x000A0141u && e.object_index == 0);
        CHECK(s->last_frame_index == 6);
        std::vector<uint32_t> oo = offs;
        oo[3] = static_cast<uint32_t>(flat.size());
        MiyuraRigSession* s2 = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
        CHECK(miyura_rig_session_bake_offline_grab(s2, all.data(), nullptr, fi.data(), N, flat.data(),
                                                   static_cast<uint32_t>(flat.size()), oo.data(), cnts.data(), q.data(),
                                                   nullptr, nullptr, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
        CHECK(e.frame_index == 3);
        CHECK(miyura_rig_session_bake_offline_grab(s2, all.data(), nullptr, fi.data(), N, flat.data(), 0, nullptr, cnts.data(),
                                                   q.data(), nullptr, nullptr, &e) == MIYURA_RIG_ERR_NULL_POINTER);
        miyura_rig_session_destroy(s);
        miyura_rig_session_destroy(s2);
    }

    // 快照缓存：时间轴回溯 / 重演，目标随历史保存（第 15 帧的重演依赖第 12..14 帧的历史目标）
    MiyuraRigSession* cs = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY, /*cache=*/true);
    const uint32_t nout = out_bones(cs);
    Out first;
    run_online(cs, sc, bones, 20, first);
    CHECK(cs->hist_count == 20);
    auto step_one = [&](int f, std::vector<float>& q) {
        MiyuraRigError e = new_err();
        std::vector<double> m;
        frame_mats(sc, f, m);
        std::vector<Tgt> tv = frame_targets(sc, bones, f);
        std::vector<MiyuraRigGrabTarget> g;
        for (const Tgt& t : tv) g.push_back(gt(t));
        CHECK(miyura_rig_session_set_grab_targets(cs, g.empty() ? nullptr : g.data(), static_cast<uint32_t>(g.size()), &e) ==
              MIYURA_RIG_OK);
        MiyuraRigFrameInfo fi2 = rx::make_finfo(f);
        MiyuraRigFrameStats st{};
        st.struct_size = sizeof st;
        q.assign(nout * 4, 0);
        CHECK(miyura_rig_session_step_online(cs, m.data(), nullptr, &fi2, q.data(), nullptr, &st, &e) == MIYURA_RIG_OK);
        return st.replayed_frames;
    };
    std::vector<float> q13, q15, q18;
    CHECK(step_one(13, q13) > 0);
    CHECK(std::memcmp(q13.data(), &first.q[13u * nout * 4], nout * 16) == 0);
    CHECK(step_one(15, q15) > 0);  // 跳帧重演 12..14：历史里的目标必须被带上
    CHECK(std::memcmp(q15.data(), &first.q[15u * nout * 4], nout * 16) == 0);
    CHECK(step_one(18, q18) > 0);
    CHECK(std::memcmp(q18.data(), &first.q[18u * nout * 4], nout * 16) == 0);
    miyura_rig_session_destroy(cs);
}

TEST(x10_hot_update_equals_rebuild_with_loaded_state_zero_alloc_and_topology) {
    rx::Scene sc(kPlain);
    x10_enable(sc, 16.0f);
    const std::vector<int> bones = grab_bones(sc);
    MiyuraRigSession* a = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    Out o1;
    run_online(a, sc, bones, 12, o1);
    const std::vector<uint8_t> blob0 = rx::save_state(a->inst);

    set_param(sc.ctx, 10, "global_weight_scale", 0.4f);
    set_param(sc.ctx, 10, "max_pull_distance", 0.01f);
    CHECK(sc.build() == MIYURA_RIG_OK);
    MiyuraRigError e = new_err();
    {
        AllocScope scope;
        CHECK(miyura_rig_session_update_params(a, sc.ctx.c, &e) == MIYURA_RIG_OK);
        CHECK(scope.count() == 0u);
    }
    CHECK(a->ext_blocks[0] == sc.model().ext_blocks[0].bytes);

    // 参照会话：新模型建新会话，载入更新前的状态并同步计数
    MiyuraRigSession* b = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    CHECK(miyura_load_state(b->inst, blob0.data(), static_cast<uint32_t>(blob0.size())) == MIYURA_OK);
    b->core_completed_steps = a->core_completed_steps;
    b->has_last_frame = a->has_last_frame;
    b->last_frame_index = a->last_frame_index;
    Out oa, ob;
    run_online(a, sc, bones, 20, oa, true, 12);
    run_online(b, sc, bones, 20, ob, true, 12);
    CHECK(same_out(oa, ob));
    CHECK(rx::save_state(a->inst) == rx::save_state(b->inst));
    // 更新生效：不更新的对照会话输出不同
    MiyuraRigSession* c = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    CHECK(miyura_load_state(c->inst, blob0.data(), static_cast<uint32_t>(blob0.size())) == MIYURA_OK);
    c->core_completed_steps = b->core_completed_steps - 20;
    c->has_last_frame = true;
    c->last_frame_index = 11;
    // c 与 b 拥有同一新参数；改用旧参数块的会话作对照：旧模型参数 = 默认（1.0 / -1）
    rx::Scene old(kPlain);
    x10_enable(old, 16.0f);
    MiyuraRigSession* d = make_session(old.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    CHECK(miyura_load_state(d->inst, blob0.data(), static_cast<uint32_t>(blob0.size())) == MIYURA_OK);
    d->core_completed_steps = c->core_completed_steps;
    d->has_last_frame = true;
    d->last_frame_index = 11;
    Out od;
    run_online(d, old, bones, 20, od, true, 12);
    CHECK(!same_out(oa, od));

    // 拓扑：改变目标上限被拒
    set_param(sc.ctx, 10, "max_targets_per_frame", 4.0f);
    CHECK(sc.build() == MIYURA_RIG_OK);
    {
        AllocScope scope;
        CHECK(miyura_rig_session_update_params(a, sc.ctx.c, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
        CHECK(scope.count() == 0u);
    }
    CHECK(e.code == MIYURA_RIG_CODE_TOPOLOGY_MISMATCH && e.reserved0 == 0x000A7FFFu);
    // 越界热字段：global_weight_scale 经核心拒收时映射到字段（块内手改）
    sc.ctx.c->model.built->ext_blocks[0].bytes[11] = 0x7F;  // 0x7F...：权重 > 1
    sc.ctx.c->model.built->ext_blocks[0].bytes[4] = 16;     // 恢复上限，只留下非法权重
    sc.ctx.c->model.built->ext_blocks[0].bytes[10] = 0x80;  // 0x7F80xxxx -> 非有限 / 过大
    CHECK(miyura_rig_session_update_params(a, sc.ctx.c, &e) == MIYURA_RIG_ERR_CORE_REJECTED);
    CHECK(e.reserved0 == 0x000A0040u);
    miyura_rig_session_destroy(a);
    miyura_rig_session_destroy(b);
    miyura_rig_session_destroy(c);
    miyura_rig_session_destroy(d);
}

TEST(x10_frame_loop_zero_alloc_manual_policy) {
    rx::Scene sc(kPlain);
    x10_enable(sc, 16.0f);
    const std::vector<int> bones = grab_bones(sc);
    MiyuraRigSession* s = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY, /*cache=*/true);
    const uint32_t nout = out_bones(s);
    std::vector<float> q(nout * 4), p(nout * 3);
    std::vector<double> m;
    // 预先把每帧输入备好（容器构造不计入）
    std::vector<std::vector<MiyuraRigGrabTarget>> gs(10);
    for (int f = 0; f < 10; ++f)
        for (const Tgt& t : frame_targets(sc, bones, f)) gs[static_cast<size_t>(f)].push_back(gt(t));
    frame_mats(sc, 0, m);
    MiyuraRigError e = new_err();
    {
        AllocScope scope;
        for (int f = 0; f < 10; ++f) {
            MiyuraRigFrameInfo fi = rx::make_finfo(f);
            auto& g = gs[static_cast<size_t>(f)];
            CHECK(miyura_rig_session_set_grab_targets(s, g.empty() ? nullptr : g.data(), static_cast<uint32_t>(g.size()), &e) ==
                  MIYURA_RIG_OK);
            CHECK(miyura_rig_session_step_online(s, m.data(), nullptr, &fi, q.data(), p.data(), nullptr, &e) == MIYURA_RIG_OK);
        }
        CHECK(scope.count() == 0u);
    }
    miyura_rig_session_destroy(s);
}

TEST(x10_shuffled_targets_equal_sorted_online_and_bake) {
    rx::Scene sc(kPlain);
    x10_enable(sc, 16.0f);
    const std::vector<int> bones = grab_bones(sc);
    const uint32_t nb = static_cast<uint32_t>(sc.syn.bones.size());
    const uint32_t N = 16;
    std::vector<double> all(static_cast<size_t>(N) * nb * 16);
    std::vector<MiyuraRigFrameInfo> fi(N);
    std::vector<MiyuraRigGrabTarget> sorted_t, shuf_t;
    std::vector<uint32_t> offs(N), cnts(N);
    for (uint32_t i = 0; i < N; ++i) {
        std::vector<double> fm;
        rx::anim_matrices(sc.syn, i, fm);
        std::memcpy(&all[static_cast<size_t>(i) * nb * 16], fm.data(), nb * 16 * sizeof(double));
        fi[i] = rx::make_finfo(i);
        std::vector<Tgt> tv = frame_targets(sc, bones, i);
        offs[i] = static_cast<uint32_t>(sorted_t.size());
        cnts[i] = static_cast<uint32_t>(tv.size());
        for (const Tgt& t : tv) sorted_t.push_back(gt(t));
        // 确定性洗牌：逆序再按步长 3 轮换
        std::vector<Tgt> sh(tv.rbegin(), tv.rend());
        if (sh.size() > 3) std::rotate(sh.begin(), sh.begin() + 3, sh.end());
        for (const Tgt& t : sh) shuf_t.push_back(gt(t));
    }
    for (uint32_t pol : {MIYURA_RIG_TIME_POLICY_MANUAL_ONLY, MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP}) {
        MiyuraRigSession *a = make_session(sc.ctx, pol), *b = make_session(sc.ctx, pol), *c = make_session(sc.ctx, pol),
                         *d = make_session(sc.ctx, pol);
        const uint32_t nout = out_bones(a);
        std::vector<float> qa(N * nout * 4), qb(N * nout * 4), qc(N * nout * 4), qd(N * nout * 4);
        MiyuraRigError e = new_err();
        for (uint32_t i = 0; i < N; ++i) {
            const void* m = &all[static_cast<size_t>(i) * nb * 16];
            CHECK(miyura_rig_session_set_grab_targets(a, cnts[i] ? &sorted_t[offs[i]] : nullptr, cnts[i], &e) == MIYURA_RIG_OK);
            CHECK(miyura_rig_session_step_online(a, m, nullptr, &fi[i], &qa[i * nout * 4], nullptr, nullptr, &e) == MIYURA_RIG_OK);
            CHECK(miyura_rig_session_set_grab_targets(b, cnts[i] ? &shuf_t[offs[i]] : nullptr, cnts[i], &e) == MIYURA_RIG_OK);
            CHECK(!a->x10_pending && b->x10_pending == (cnts[i] > 0));
            CHECK(miyura_rig_session_step_online(b, m, nullptr, &fi[i], &qb[i * nout * 4], nullptr, nullptr, &e) == MIYURA_RIG_OK);
        }
        CHECK(std::memcmp(qa.data(), qb.data(), qa.size() * 4) == 0);
        CHECK(miyura_rig_session_bake_offline_grab(c, all.data(), nullptr, fi.data(), N, sorted_t.data(),
                                                   static_cast<uint32_t>(sorted_t.size()), offs.data(), cnts.data(), qc.data(),
                                                   nullptr, nullptr, &e) == MIYURA_RIG_OK);
        CHECK(miyura_rig_session_bake_offline_grab(d, all.data(), nullptr, fi.data(), N, shuf_t.data(),
                                                   static_cast<uint32_t>(shuf_t.size()), offs.data(), cnts.data(), qd.data(),
                                                   nullptr, nullptr, &e) == MIYURA_RIG_OK);
        CHECK(std::memcmp(qa.data(), qc.data(), qa.size() * 4) == 0 && std::memcmp(qc.data(), qd.data(), qc.size() * 4) == 0);
        CHECK(rx::save_state(a->inst) == rx::save_state(b->inst) && rx::save_state(c->inst) == rx::save_state(d->inst));
        miyura_rig_session_destroy(a);
        miyura_rig_session_destroy(b);
        miyura_rig_session_destroy(c);
        miyura_rig_session_destroy(d);
    }
}

TFW_MAIN()
