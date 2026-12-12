// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// rig ABI 1.2：X4 第 2 版几何保持 / 速度历史。
//   1. 默认（无保持字段或全 0）：X4 仍为版本 1，块与改动前逐字节相同
//   2. 保持开 + 恰 1 个绑定平面：版本 2，保持记录 { chain, collider, flags } 正确，记录按链升序
//   3. 会话与手工组装的核心实例逐位一致；快照包头次版本 2；版本 2 全 flags 0 与版本 1 输出逐位相同
//   4. 多于 1 个平面报 CODE_X4_KEEP_AMBIGUOUS_PLANE（保持关的链不受限）；0 个平面不发记录、仍为版本 1
//   5. GEOM_KEEP 与实例启用的 X7 冲突（本库 X7 启用后对全部链发记录）；VEL_HISTORY 单独可与 X7 共存
//   6. 热更新：非零 flags 互切为热更新；0 <-> 非零、保持链集合变化、平面下标变化均为拓扑改动
#include <array>
#include <cstring>
#include <memory>
#include <utility>
#include <string>
#include <vector>

#include "rig_ext_common.h"

using namespace miyura_rig;
using rs::new_err;

namespace {

uint32_t get_u32(const std::vector<uint8_t>& b, size_t off) {
    uint32_t v;
    std::memcpy(&v, &b[off], 4);
    return v;
}
void put_u32(std::vector<uint8_t>& b, size_t off, uint32_t v) { std::memcpy(&b[off], &v, 4); }

const BuiltModel::ExtBlockOut* x4_of(const BuiltModel& bm) {
    for (const auto& b : bm.ext_blocks)
        if (b.id == 4) return &b;
    return nullptr;
}

MiyuraRigX4Prim plane(double y, uint32_t bone = MIYURA_RIG_BONE_NONE) {
    MiyuraRigX4Prim p{};
    p.kind = MIYURA_RIG_X4_BOUND_PLANE;
    p.bone_a = bone;
    p.bone_b = MIYURA_RIG_BONE_NONE;
    p.group = MIYURA_RIG_GROUP_UNSPECIFIED;
    p.point_a[1] = y;
    p.point_b[1] = 1.0;  // 法向 +Y
    p.radius_a = 0.0;
    return p;
}
MiyuraRigX4Prim sphere(uint32_t bone, double r) {
    MiyuraRigX4Prim p{};
    p.kind = MIYURA_RIG_X4_INNER_SPHERE;
    p.bone_a = bone;
    p.bone_b = MIYURA_RIG_BONE_NONE;
    p.group = MIYURA_RIG_GROUP_UNSPECIFIED;
    p.radius_a = r;
    return p;
}
MiyuraRigStatus set_prims(rx::Scene& sc, const std::vector<MiyuraRigX4Prim>& v, MiyuraRigError* e = nullptr) {
    MiyuraRigError ee = new_err();
    return miyura_rig_set_x4_prims(sc.ctx.c, v.data(), static_cast<uint32_t>(v.size()), e ? e : &ee);
}

// 预设：ponytail（模型链 4）与 skirt（链 0..3）的 x4 / x7 对象体
std::string presets(const std::string& ponytail_x4, const std::string& skirt_x4 = "", const std::string& skirt_x7 = "",
                    const std::string& ponytail_x7 = "") {
    return rx::presets_with_ext([=](const std::string& n) {
        std::string body;
        auto add = [&](const char* k, const std::string& v) {
            if (v.empty()) return;
            body += (body.empty() ? "" : ",") + std::string("\"") + k + "\":" + v;
        };
        if (n == "ponytail") {
            add("x4", ponytail_x4);
            add("x7", ponytail_x7);
        } else if (n == "skirt") {
            add("x4", skirt_x4);
            add("x7", skirt_x7);
        }
        return body.empty() ? std::string() : "{" + body + "}";
    });
}
const char* kX7 = "{\"semi_axis_0\":0.5,\"semi_axis_1\":0.5}";

// 场景：世界平面（y = 1.3，法向 +Y）+ hips 上的内球；所有链都选中这两个原语
rx::Scene* make_scene(const std::string& json) {
    rx::Scene* sc = new rx::Scene(json);
    CHECK(set_prims(*sc, {sphere(static_cast<uint32_t>(sc->hips), 0.05), plane(1.3)}) == MIYURA_RIG_OK);
    return sc;
}

MiyuraInstance* make_core(const BuiltModel& bm, uint32_t x4_version, const std::vector<uint8_t>& x4) {
    MiyuraTimeAdapterConfig ta{};
    ta.struct_size = sizeof ta;
    ta.policy = MIYURA_TIME_POLICY_MANUAL_ONLY;
    MiyuraModelDesc md = bm.desc_ex;
    std::vector<MiyuraExtensionSelection> es;
    for (const auto& b : bm.ext_blocks) {
        MiyuraExtensionSelection s{};
        s.struct_size = sizeof s;
        s.extension_id = b.id;
        s.version = b.id == 4 ? x4_version : b.version;
        const std::vector<uint8_t>& bytes = b.id == 4 ? x4 : b.bytes;
        s.params_bytes = static_cast<uint32_t>(bytes.size());
        s.params = bytes.data();
        es.push_back(s);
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

// 版本 1 块 + 保持记录 -> 手工版本 2 块
std::vector<uint8_t> v2_from_v1(const std::vector<uint8_t>& v1, const std::vector<std::array<uint32_t, 3>>& keeps) {
    std::vector<uint8_t> b = v1;
    for (const auto& k : keeps)
        for (uint32_t w : k) {
            const size_t o = b.size();
            b.resize(o + 4);
            put_u32(b, o, w);
        }
    put_u32(b, 0, static_cast<uint32_t>(b.size()));
    put_u32(b, 8, static_cast<uint32_t>(keeps.size()));
    return b;
}

MiyuraRigSession* session(rx::Scene& sc) {
    MiyuraRigSessionConfig cfg = rx::make_cfg(MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    MiyuraRigSession* s = nullptr;
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_session_create(sc.ctx.c, &cfg, &s, &e) == MIYURA_RIG_OK && s);
    return s;
}

bool same_pos(const rx::CoreDriver& a, const rx::CoreDriver& b) {
    return a.pos.size() == b.pos.size() && std::memcmp(a.pos.data(), b.pos.data(), a.pos.size() * sizeof(MiyuraVec3)) == 0;
}

size_t x4_slot(const MiyuraRigSession* s) {
    for (size_t k = 0; k < s->ext_ids.size(); ++k)
        if (s->ext_ids[k] == 4) return k;
    CHECK(false);
    return 0;
}

}  // namespace

TEST(x4keep_default_stays_version_1_bytewise) {
    std::unique_ptr<rx::Scene> a(make_scene(presets("")));
    CHECK(a->build() == MIYURA_RIG_OK);
    const BuiltModel::ExtBlockOut* b0 = x4_of(a->model());
    CHECK(b0 && b0->version == 1u);
    const std::vector<uint8_t> v1 = b0->bytes;
    CHECK_EQ(get_u32(v1, 8), 0u);
    CHECK_EQ(get_u32(v1, 0), 16u + 60u * get_u32(v1, 4));
    // 显式写 0 与不写逐字节相同
    std::unique_ptr<rx::Scene> z(make_scene(presets("{\"geom_keep\":0,\"vel_history\":0}")));
    CHECK(z->build() == MIYURA_RIG_OK);
    CHECK(x4_of(z->model())->version == 1u && x4_of(z->model())->bytes == v1);
    // 会话快照包头次版本仍为 1
    MiyuraRigSession* s = session(*a);
    CHECK_EQ(rx::save_state(s->inst)[0x12], 1u);
    miyura_rig_session_destroy(s);
}

TEST(x4keep_record_layout_and_version_2) {
    std::unique_ptr<rx::Scene> base(make_scene(presets("")));
    CHECK(base->build() == MIYURA_RIG_OK);
    const std::vector<uint8_t> v1 = x4_of(base->model())->bytes;
    const uint32_t K = get_u32(v1, 4);
    CHECK_EQ(K, 10u);  // 5 链 × 2 原语；链 c 的平面在 2c + 1
    const uint32_t want_flags[3] = {1u, 2u, 3u};
    const char* json[3] = {"{\"geom_keep\":1}", "{\"vel_history\":1}", "{\"geom_keep\":1,\"vel_history\":1}"};
    for (int i = 0; i < 3; ++i) {
        std::unique_ptr<rx::Scene> sc(make_scene(presets(json[i])));
        CHECK(sc->build() == MIYURA_RIG_OK);
        const BuiltModel::ExtBlockOut* b = x4_of(sc->model());
        CHECK(b && b->version == 2u);
        CHECK(b->bytes == v2_from_v1(v1, {{4u, 9u, want_flags[i]}}));
        const size_t rec = 16 + 60 * 9;
        CHECK_EQ(get_u32(b->bytes, rec), 4u);                                         // 记录所属链
        CHECK_EQ(get_u32(b->bytes, rec + 4), static_cast<uint32_t>(MIYURA_RIG_X4_BOUND_PLANE));  // kind 4
    }
    // 两条链（skirt 全部 4 条 + ponytail）：按链升序
    std::unique_ptr<rx::Scene> sc(make_scene(presets("{\"geom_keep\":1}", "{\"vel_history\":1}")));
    CHECK(sc->build() == MIYURA_RIG_OK);
    CHECK(x4_of(sc->model())->bytes ==
          v2_from_v1(v1, {{0u, 1u, 2u}, {1u, 3u, 2u}, {2u, 5u, 2u}, {3u, 7u, 2u}, {4u, 9u, 1u}}));
}

TEST(x4keep_session_matches_hand_core_and_neutral_v2_equals_v1) {
    std::unique_ptr<rx::Scene> base(make_scene(presets("")));
    CHECK(base->build() == MIYURA_RIG_OK);
    const std::vector<uint8_t> v1 = x4_of(base->model())->bytes;
    std::unique_ptr<rx::Scene> sc(make_scene(presets("{\"geom_keep\":1,\"vel_history\":1}")));
    CHECK(sc->build() == MIYURA_RIG_OK);
    MiyuraRigSession* s = session(*sc);
    MiyuraInstance* hand = make_core(sc->model(), 2, v2_from_v1(v1, {{4u, 9u, 3u}}));
    MiyuraInstance* plain = make_core(base->model(), 1, v1);
    MiyuraInstance* neutral = make_core(base->model(), 2, v2_from_v1(v1, {{4u, 9u, 0u}}));  // 版本 2、flags 全 0
    rx::CoreDriver ds(s->inst, sc->model(), sc->skel()), dh(hand, sc->model(), sc->skel());
    rx::CoreDriver dp(plain, base->model(), base->skel()), dn(neutral, base->model(), base->skel());
    bool differs = false;
    for (int k = 0; k < 90; ++k) {
        CHECK(ds.step(s->inst) == MIYURA_OK && dh.step(hand) == MIYURA_OK);
        CHECK(dp.step(plain) == MIYURA_OK && dn.step(neutral) == MIYURA_OK);
        CHECK(same_pos(ds, dh));
        CHECK(same_pos(dp, dn));
        if (!same_pos(ds, dp)) differs = true;
    }
    CHECK(differs);  // 保持确实生效
    const std::vector<uint8_t> ss = rx::save_state(s->inst);
    CHECK(ss == rx::save_state(hand));
    CHECK_EQ(ss[0x12], 2u);  // 快照包头次版本 2
    CHECK(rx::save_state(neutral).size() > rx::save_state(plain).size());  // 版本 2 状态块更大（每非根节点 7 个 float）
    miyura_destroy(hand);
    miyura_destroy(plain);
    miyura_destroy(neutral);
    miyura_rig_session_destroy(s);
}

TEST(x4keep_plane_count_rules) {
    // 多于 1 个平面：保持开的链报错
    std::unique_ptr<rx::Scene> sc(new rx::Scene(presets("{\"geom_keep\":1}")));
    CHECK(set_prims(*sc, {plane(1.3), sphere(static_cast<uint32_t>(sc->hips), 0.05), plane(0.2)}) == MIYURA_RIG_OK);
    MiyuraRigError e = new_err();
    CHECK(sc->build(MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK_EQ(e.code, static_cast<uint32_t>(MIYURA_RIG_CODE_X4_KEEP_AMBIGUOUS_PLANE));
    CHECK(e.chain_index == 4 && std::string(e.bone_name) == "ponytail_1");
    // 保持关时两个平面照常
    std::unique_ptr<rx::Scene> off(new rx::Scene(presets("")));
    CHECK(set_prims(*off, {plane(1.3), sphere(static_cast<uint32_t>(off->hips), 0.05), plane(0.2)}) == MIYURA_RIG_OK);
    CHECK(off->build() == MIYURA_RIG_OK && x4_of(off->model())->version == 1u);
    // 0 个平面：不发记录，版本 1，与保持关逐字节相同
    std::unique_ptr<rx::Scene> np(new rx::Scene(presets("{\"geom_keep\":1,\"vel_history\":1}")));
    std::unique_ptr<rx::Scene> np0(new rx::Scene(presets("")));
    CHECK(set_prims(*np, {sphere(static_cast<uint32_t>(np->hips), 0.05)}) == MIYURA_RIG_OK);
    CHECK(set_prims(*np0, {sphere(static_cast<uint32_t>(np0->hips), 0.05)}) == MIYURA_RIG_OK);
    CHECK(np->build() == MIYURA_RIG_OK && np0->build() == MIYURA_RIG_OK);
    CHECK(x4_of(np->model())->version == 1u && x4_of(np->model())->bytes == x4_of(np0->model())->bytes);
    // 平面被掩码滤掉：同样不发记录
    std::unique_ptr<rx::Scene> mk(new rx::Scene(presets("{\"geom_keep\":1}")));
    MiyuraRigX4Prim pl = plane(1.3);
    pl.group = 3;
    CHECK(set_prims(*mk, {sphere(static_cast<uint32_t>(mk->hips), 0.05), pl}) == MIYURA_RIG_OK);
    CHECK(miyura_rig_set_chain_filter(mk->ctx.c, 4, 0, 1u << 3) == MIYURA_RIG_OK);
    mk->select();
    CHECK(mk->build() == MIYURA_RIG_OK);
    const BuiltModel::ExtBlockOut* b = x4_of(mk->model());
    CHECK(b && b->version == 1u && get_u32(b->bytes, 8) == 0u);
    // 只有保持字段、没有任何原语：X4 不启用
    std::unique_ptr<rx::Scene> none(new rx::Scene(presets("{\"geom_keep\":1}")));
    CHECK(none->build() == MIYURA_RIG_OK && x4_of(none->model()) == nullptr);
}

TEST(x4keep_x7_conflict_option_a) {
    // 同链 X7 + geom_keep
    for (const char* k : {"{\"geom_keep\":1}", "{\"geom_keep\":1,\"vel_history\":1}"}) {
        std::unique_ptr<rx::Scene> sc(make_scene(presets(k, "", "", kX7)));
        MiyuraRigError e = new_err();
        CHECK(sc->build(MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
        CHECK_EQ(e.code, static_cast<uint32_t>(MIYURA_RIG_CODE_X4_KEEP_X7_CONFLICT));
        CHECK_EQ(e.chain_index, 4);
    }
    // vel_history 单独与 X7 共存
    {
        std::unique_ptr<rx::Scene> sc(make_scene(presets("{\"vel_history\":1}", "", "", kX7)));
        CHECK(sc->build() == MIYURA_RIG_OK && x4_of(sc->model())->version == 2u);
        MiyuraRigSession* s = session(*sc);
        rx::CoreDriver d(s->inst, sc->model(), sc->skel());
        for (int i = 0; i < 10; ++i) CHECK(d.step(s->inst) == MIYURA_OK);
        miyura_rig_session_destroy(s);
    }
    // X7 只在别的链上：有 geom_keep 时本库写 X7 第 2 版稀疏链表，只判同链，构建成功并可步进
    {
        std::unique_ptr<rx::Scene> sc(make_scene(presets("{\"geom_keep\":1}", "", kX7)));
        MiyuraRigError e = new_err();
        CHECK(sc->build(MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST, &e) == MIYURA_RIG_OK);
        const BuiltModel::ExtBlockOut* x7 = nullptr;
        for (const auto& b : sc->model().ext_blocks)
            if (b.id == 7u) x7 = &b;
        CHECK(x7 && x7->version == 2u && x4_of(sc->model())->version == 2u);
        MiyuraRigSession* s = session(*sc);
        CHECK(s != nullptr);
        if (s) {
            rx::CoreDriver d(s->inst, sc->model(), sc->skel());
            for (int i = 0; i < 10; ++i) CHECK(d.step(s->inst) == MIYURA_OK);
            miyura_rig_session_destroy(s);
        }
    }
}

TEST(x4keep_hot_update_boundaries) {
    std::unique_ptr<rx::Scene> sc(make_scene(presets("{\"geom_keep\":1}")));
    CHECK(sc->build() == MIYURA_RIG_OK);
    MiyuraRigSession* s = session(*sc);
    const size_t slot = x4_slot(s);
    rx::CoreDriver d(s->inst, sc->model(), sc->skel());
    for (int i = 0; i < 10; ++i) CHECK(d.step(s->inst) == MIYURA_OK);
    auto upd = [&](const std::string& json) {
        sc->ctx.load_presets(json);  // 自动重新派生
        MiyuraRigError e = new_err();
        const MiyuraRigStatus st = miyura_rig_session_update_params(s, sc->ctx.c, &e);
        return std::make_pair(st, e.code);
    };
    // 非零 flags 互切 + 摩擦：热更新
    for (const char* j : {"{\"geom_keep\":1,\"vel_history\":1,\"friction\":0.5}", "{\"vel_history\":1}", "{\"geom_keep\":1}"}) {
        auto r = upd(presets(j));
        CHECK(r.first == MIYURA_RIG_OK);
        CHECK(s->ext_blocks[slot] == x4_of(sc->model())->bytes);
        for (int i = 0; i < 3; ++i) CHECK(d.step(s->inst) == MIYURA_OK);
    }
    // 拓扑改动：关掉最后一条保持链（版本 2 -> 1）、增加保持链、X7 冲突（上下文重新派生失败）
    auto r = upd(presets(""));
    CHECK(r.first == MIYURA_RIG_ERR_INVALID_ARGUMENT && r.second == MIYURA_RIG_CODE_TOPOLOGY_MISMATCH);
    r = upd(presets("{\"geom_keep\":1}", "{\"geom_keep\":1}"));
    CHECK(r.first == MIYURA_RIG_ERR_INVALID_ARGUMENT && r.second == MIYURA_RIG_CODE_TOPOLOGY_MISMATCH);
    r = upd(presets("{\"geom_keep\":1}", "", "", kX7));
    CHECK(r.first != MIYURA_RIG_OK);
    // 平面在记录里的下标变化（在平面前插入一个原语）
    sc->ctx.load_presets(presets("{\"geom_keep\":1}"));
    sc->ctx.discover_group();
    CHECK(set_prims(*sc, {sphere(static_cast<uint32_t>(sc->hips), 0.05), sphere(static_cast<uint32_t>(sc->spine), 0.05),
                          plane(1.3)}) == MIYURA_RIG_OK);
    sc->select();
    CHECK(sc->build() == MIYURA_RIG_OK);
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_session_update_params(s, sc->ctx.c, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK_EQ(e.code, static_cast<uint32_t>(MIYURA_RIG_CODE_TOPOLOGY_MISMATCH));
    // 会话在被拒后仍可步进
    for (int i = 0; i < 3; ++i) CHECK(d.step(s->inst) == MIYURA_OK);
    miyura_rig_session_destroy(s);
}

TEST(x4keep_param_metadata_and_range) {
    std::unique_ptr<rx::Scene> sc(new rx::Scene(presets("")));
    MiyuraRigError e = new_err();
    for (const char* bad : {"{\"geom_keep\":2}", "{\"vel_history\":-1}", "{\"geom_keep\":0.5}"}) {
        const std::string j = presets(bad);
        CHECK(miyura_rig_load_presets(sc->ctx.c, j.data(), j.size(), &e) == MIYURA_RIG_ERR_SCHEMA);
    }
    bool g = false, v = false;
    for (uint32_t i = 0; i < miyura_rig_param_count(); ++i) {
        char name[128];
        size_t need = 0;
        CHECK(miyura_rig_get_param_text(i, MIYURA_RIG_PARAM_TEXT_NAME, name, sizeof name, &need) == MIYURA_RIG_OK);
        g = g || std::string(name) == "x4.geom_keep";
        v = v || std::string(name) == "x4.vel_history";
    }
    CHECK(g && v);
}

TFW_MAIN()
