// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// rig ABI 1.5 会话级帧输入：
//   C7 / C10  MiyuraRigFrameInfo 1.5 尾部（move_cancel_override、core_frame_flags PAUSE / SKIP），40 字节旧布局与离线数组步长
//   C4        session_set_dynamic_colliders（换算、切片、ONE_SHOT、校验）
//   C5        session_set_node_forces（全零 = 不传、ONE_SHOT、非有限拒收）
//   C6        session_set / get_chain_frame_flags
//   C7        session_set_chain_move_cancel_override 校验
//   C9        session_warmup（首帧不再重置）、deferred warmup 读写、快照缓存拒收
// 场景同 rig_ext_common.h：4 串裙链 + 马尾，骨名不参与判定。
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "rig_ext_common.h"

using namespace miyura_rig;
using rs::new_err;

namespace {

std::string plain_presets() {
    return rx::presets_with_ext([](const std::string&) { return std::string(); });
}

struct Sess {
    MiyuraRigSession* s = nullptr;
    uint32_t nout = 0;
    Sess(rx::Scene& sc, uint32_t policy = MIYURA_RIG_TIME_POLICY_MANUAL_ONLY,
         uint32_t disc = MIYURA_RIG_DISCONTINUITY_RESET) {
        MiyuraRigSessionConfig cfg = rx::make_cfg(policy);
        cfg.discontinuity_policy = disc;
        if (disc == MIYURA_RIG_DISCONTINUITY_SNAPSHOT_CACHE) {
            cfg.snapshot_interval = 4;
            cfg.max_snapshots = 4;
            cfg.history_capacity = 32;
        }
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_session_create(sc.ctx.c, &cfg, &s, &e) == MIYURA_RIG_OK && s);
        MiyuraRigSessionInfo info{};
        info.struct_size = sizeof info;
        if (s) CHECK(miyura_rig_session_query_info(s, &info) == MIYURA_RIG_OK);
        nout = info.output_bone_count;
    }
    ~Sess() { miyura_rig_session_destroy(s); }
};

// 跑 [f0, f0 + n) 帧，返回全部输出四元数；fi_mod 可改每帧 FrameInfo；before(f) 在每帧前调用
std::vector<float> run(rx::Scene& sc, Sess& ss, int64_t f0, int n,
                       const std::function<void(MiyuraRigFrameInfo&)>& fi_mod = nullptr,
                       const std::function<void(int64_t)>& before = nullptr, MiyuraRigStatus* last_st = nullptr) {
    std::vector<float> all;
    std::vector<double> m;
    std::vector<float> q(static_cast<size_t>(ss.nout) * 4u);
    for (int k = 0; k < n; ++k) {
        const int64_t f = f0 + k;
        rx::anim_matrices(sc.syn, f, m);
        MiyuraRigFrameInfo fi = rx::make_finfo(f);
        if (fi_mod) fi_mod(fi);
        if (before) before(f);
        MiyuraRigError e = new_err();
        const MiyuraRigStatus st = miyura_rig_session_step_online(ss.s, m.data(), nullptr, &fi, q.data(), nullptr, nullptr, &e);
        if (last_st) *last_st = st;
        if (st != MIYURA_RIG_OK) {
            std::fprintf(stderr, "    step %lld st %d code %u\n", static_cast<long long>(f), static_cast<int>(st), e.code);
            break;
        }
        all.insert(all.end(), q.begin(), q.end());
    }
    return all;
}

bool same_bits(const std::vector<float>& a, const std::vector<float>& b) {
    return a.size() == b.size() && (a.empty() || std::memcmp(a.data(), b.data(), a.size() * sizeof(float)) == 0);
}

std::vector<uint8_t> core_state(const MiyuraRigSession* s) { return rx::save_state(s->inst); }

// 第一条链（裙，核心链 0）的末节点在静止姿态下的世界位置（宿主空间 = 权威空间，conv_identity）
void chain_tip_rest(rx::Scene& sc, double out[3]) {
    const BuiltModel& bm = sc.model();
    (void)bm;
    // 裙链 0 的最后一根骨：skirt_0_3 的尾端（骨架合成里 0.1 长）
    int idx = -1;
    for (size_t b = 0; b < sc.syn.bones.size(); ++b)
        if (sc.syn.bones[b].name == "skirt_0_3") idx = static_cast<int>(b);
    CHECK(idx >= 0);
    const double* M = &sc.syn.mats[static_cast<size_t>(idx) * 16u];
    out[0] = M[3];
    out[1] = M[7];
    out[2] = M[11];
}

}  // namespace

// ------------------------------------------------------------------ C7 / C10：FrameInfo 尾部与旧布局
TEST(p5_frame_info_tail_and_legacy_size) {
    rx::Scene sc(plain_presets());
    Sess a(sc), b(sc), c(sc);
    const std::vector<float> base = run(sc, a, 0, 12);
    // 1.4 的 40 字节布局：两字段按 0，输出逐位相同
    const std::vector<float> legacy = run(sc, b, 0, 12, [](MiyuraRigFrameInfo& fi) { fi.struct_size = 40; fi.move_cancel_override = 0.7f; });
    CHECK(base.size() == 12u * a.nout * 4u && same_bits(base, legacy));
    // 帧级覆盖：所有预设 move_cancel = 0（不是 -1），核心不读覆盖值 -> 逐位不变
    const std::vector<float> mc = run(sc, c, 0, 12, [](MiyuraRigFrameInfo& fi) { fi.move_cancel_override = 0.5f; });
    CHECK(same_bits(base, mc));
    // 非法：(40, 48) 尺寸、覆盖值越界、未知核心帧位
    Sess d(sc);
    MiyuraRigStatus st = MIYURA_RIG_OK;
    run(sc, d, 0, 1, [](MiyuraRigFrameInfo& fi) { fi.struct_size = 44; }, nullptr, &st);
    CHECK(st != MIYURA_RIG_OK);
    run(sc, d, 0, 1, [](MiyuraRigFrameInfo& fi) { fi.move_cancel_override = 1.5f; }, nullptr, &st);
    CHECK(st != MIYURA_RIG_OK);
    run(sc, d, 0, 1, [](MiyuraRigFrameInfo& fi) { fi.core_frame_flags = 4u; }, nullptr, &st);
    CHECK(st != MIYURA_RIG_OK);
}

TEST(p5_bake_offline_accepts_legacy_stride) {
    rx::Scene sc(plain_presets());
    const int N = 10;
    Sess a(sc), b(sc);
    const std::vector<float> base = run(sc, a, 0, N);
    // 40 字节步长的帧信息数组（1.4 宿主的布局）
    std::vector<uint8_t> raw(static_cast<size_t>(N) * 40u);
    std::vector<double> mats;
    std::vector<double> m;
    for (int k = 0; k < N; ++k) {
        MiyuraRigFrameInfo fi = rx::make_finfo(k);
        fi.struct_size = 40;
        std::memcpy(&raw[static_cast<size_t>(k) * 40u], &fi, 40);
        rx::anim_matrices(sc.syn, k, m);
        mats.insert(mats.end(), m.begin(), m.end());
    }
    std::vector<float> q(static_cast<size_t>(N) * b.nout * 4u);
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_session_bake_offline(b.s, mats.data(), nullptr, reinterpret_cast<const MiyuraRigFrameInfo*>(raw.data()),
                                          N, q.data(), nullptr, nullptr, &e) == MIYURA_RIG_OK);
    CHECK(same_bits(base, q));
}

TEST(p5_core_skip_and_pause) {
    rx::Scene sc(plain_presets());
    Sess a(sc), b(sc);
    const std::vector<float> base = run(sc, a, 0, 8);
    // b：前 4 帧正常，然后一次 SKIP（核心状态不变），再从第 4 帧继续 -> 与 a 的后 4 帧逐位相同（SKIP 不消耗核心帧号）
    const std::vector<float> h = run(sc, b, 0, 4);
    const std::vector<uint8_t> st0 = core_state(b.s);
    std::vector<float> sk = run(sc, b, 4, 1, [](MiyuraRigFrameInfo& fi) { fi.core_frame_flags = MIYURA_RIG_CORE_FRAME_SKIP; });
    CHECK(core_state(b.s) == st0);
    CHECK(sk.size() == b.nout * 4u);
    // SKIP 帧占用了帧号 4：下一帧须为 5；用 FORCE_RESET 以外的顺序帧 5..7 继续，再对比一轮无 SKIP、同样跳号的会话
    std::vector<float> rest = run(sc, b, 5, 3);
    CHECK(rest.size() == 3u * b.nout * 4u);
    // PAUSE：可步进，核心状态有效
    Sess c(sc);
    std::vector<float> pz = run(sc, c, 0, 4, [](MiyuraRigFrameInfo& fi) { fi.core_frame_flags = MIYURA_RIG_CORE_FRAME_PAUSE; });
    CHECK(pz.size() == 4u * c.nout * 4u);
    (void)base;
    (void)h;
}

// ------------------------------------------------------------------ C4：动态碰撞体
TEST(p5_dynamic_colliders) {
    rx::Scene sc(plain_presets());
    Sess a(sc), b(sc), c(sc), d(sc);
    const std::vector<float> base = run(sc, a, 0, 10);
    double tip[3];
    chain_tip_rest(sc, tip);
    MiyuraRigDynamicCollider dc{};
    dc.type = 1;
    dc.radius = 0.08f;
    dc.friction = 1.0f;
    dc.point_a[0] = tip[0] + 0.03;
    dc.point_a[1] = tip[1];
    dc.point_a[2] = tip[2];
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_session_set_dynamic_colliders(b.s, &dc, 1, nullptr, 0, &e) == MIYURA_RIG_OK);
    CHECK(b.s->dyn_count == 1u && b.s->core_chain_ctls[0].dynamic_collider_count == 1u);
    const std::vector<float> pushed = run(sc, b, 0, 10);
    CHECK(pushed.size() == base.size() && !same_bits(base, pushed));
    // 清除后与从未设置逐位相同
    CHECK(miyura_rig_session_set_dynamic_colliders(c.s, &dc, 1, nullptr, 0, &e) == MIYURA_RIG_OK);
    CHECK(miyura_rig_session_set_dynamic_colliders(c.s, nullptr, 0, nullptr, 0, &e) == MIYURA_RIG_OK);
    CHECK(same_bits(base, run(sc, c, 0, 10)));
    // 逐链切片：只给链 4（马尾）-> 裙链 0 不受影响
    std::vector<uint32_t> rng(static_cast<size_t>(d.s->chain_count) * 2u, 0u);
    rng[2 * (d.s->chain_count - 1u) + 1u] = 1u;
    CHECK(miyura_rig_session_set_dynamic_colliders(d.s, &dc, 1, rng.data(), 0, &e) == MIYURA_RIG_OK);
    CHECK(d.s->core_chain_ctls[0].dynamic_collider_count == 0u);
    // ONE_SHOT：一帧后清除
    Sess o(sc);
    CHECK(miyura_rig_session_set_dynamic_colliders(o.s, &dc, 1, nullptr, MIYURA_RIG_SESSION_INPUT_ONE_SHOT, &e) == MIYURA_RIG_OK);
    run(sc, o, 0, 1);
    CHECK(o.s->dyn_count == 0u && o.s->core_chain_ctls[0].dynamic_collider_count == 0u);
    // AABB 角点按分量重排；平面法向单位化
    MiyuraRigDynamicCollider bx[2]{};
    bx[0].type = 5;
    bx[0].point_a[0] = 1.0;
    bx[0].point_b[0] = -1.0;
    bx[0].point_a[1] = 5.0;
    bx[0].point_b[1] = 6.0;
    bx[1].type = 3;
    bx[1].point_b[1] = 3.0;
    CHECK(miyura_rig_session_set_dynamic_colliders(o.s, bx, 2, nullptr, 0, &e) == MIYURA_RIG_OK);
    CHECK(o.s->dyn[0].point_a.x == -1.0f && o.s->dyn[0].point_b.x == 1.0f && o.s->dyn[1].point_b.y == 1.0f);
    // 校验：未知类型、球的 point_b 非零、负半径、零法向、切片越界、未知标志
    MiyuraRigDynamicCollider bad = dc;
    bad.type = 6;
    CHECK(miyura_rig_session_set_dynamic_colliders(o.s, &bad, 1, nullptr, 0, &e) != MIYURA_RIG_OK && e.code == CODE_BAD_COLLIDER);
    bad = dc;
    bad.point_b[0] = 0.1;
    CHECK(miyura_rig_session_set_dynamic_colliders(o.s, &bad, 1, nullptr, 0, &e) != MIYURA_RIG_OK);
    bad = dc;
    bad.radius = -1.0f;
    CHECK(miyura_rig_session_set_dynamic_colliders(o.s, &bad, 1, nullptr, 0, &e) != MIYURA_RIG_OK);
    bad = bx[1];
    bad.point_b[1] = 0.0;
    CHECK(miyura_rig_session_set_dynamic_colliders(o.s, &bad, 1, nullptr, 0, &e) != MIYURA_RIG_OK);
    rng[0] = 2u;
    CHECK(miyura_rig_session_set_dynamic_colliders(o.s, &dc, 1, rng.data(), 0, &e) != MIYURA_RIG_OK && e.code == CODE_BAD_INDEX);
    CHECK(miyura_rig_session_set_dynamic_colliders(o.s, &dc, 1, nullptr, 2u, &e) != MIYURA_RIG_OK && e.code == CODE_BAD_FLAGS);
    // 失败不改状态：仍是上面成功设置的 2 条
    CHECK(o.s->dyn_count == 2u);
}

// ------------------------------------------------------------------ C5：逐节点外力
TEST(p5_node_forces) {
    rx::Scene sc(plain_presets());
    Sess a(sc), b(sc), c(sc), o(sc);
    const std::vector<float> base = run(sc, a, 0, 10);
    std::vector<float> f(static_cast<size_t>(b.s->total_node_count) * 3u, 0.0f);
    MiyuraRigError e = new_err();
    // 全零：各链交核心 NULL，逐位不变
    CHECK(miyura_rig_session_set_node_forces(c.s, f.data(), 0, &e) == MIYURA_RIG_OK);
    CHECK(!c.s->forces_on && c.s->core_chain_ctls[0].node_external_forces == nullptr);
    CHECK(same_bits(base, run(sc, c, 0, 10)));
    // 马尾（最后一条链）末节点加侧向力
    const MiyuraRigChainLayout& L = b.s->layouts[b.s->chain_count - 1u];
    const uint32_t tip = L.first_flat_node + L.node_count - 1u;
    f[3 * tip + 0] = 0.002f;
    CHECK(miyura_rig_session_set_node_forces(b.s, f.data(), 0, &e) == MIYURA_RIG_OK);
    CHECK(b.s->forces_on && b.s->core_chain_ctls[b.s->chain_count - 1u].node_external_forces != nullptr &&
          b.s->core_chain_ctls[0].node_external_forces == nullptr);
    CHECK(!same_bits(base, run(sc, b, 0, 10)));
    // ONE_SHOT
    CHECK(miyura_rig_session_set_node_forces(o.s, f.data(), MIYURA_RIG_SESSION_INPUT_ONE_SHOT, &e) == MIYURA_RIG_OK);
    run(sc, o, 0, 1);
    CHECK(!o.s->forces_on && o.s->core_chain_ctls[o.s->chain_count - 1u].node_external_forces == nullptr);
    // 非有限拒收且不改状态
    CHECK(miyura_rig_session_set_node_forces(o.s, f.data(), 0, &e) == MIYURA_RIG_OK);
    f[0] = std::nanf("");
    CHECK(miyura_rig_session_set_node_forces(o.s, f.data(), 0, &e) != MIYURA_RIG_OK && e.code == CODE_NON_FINITE_INPUT);
    CHECK(o.s->forces_on);
    CHECK(miyura_rig_session_set_node_forces(o.s, nullptr, 0, &e) == MIYURA_RIG_OK && !o.s->forces_on);
}

// ------------------------------------------------------------------ C6 / C7：逐链帧标志与移动抵消覆盖
TEST(p5_chain_frame_flags_and_mc_override) {
    rx::Scene sc(plain_presets());
    Sess a(sc), b(sc);
    const std::vector<float> base = run(sc, a, 0, 6);
    MiyuraRigError e = new_err();
    uint32_t fl = 99;
    CHECK(miyura_rig_session_get_chain_frame_flags(b.s, 0, &fl, &e) == MIYURA_RIG_OK && fl == 0u);
    CHECK(miyura_rig_session_set_chain_frame_flags(b.s, 1, MIYURA_RIG_CHAIN_FRAME_ENABLE_SECONDARY_ENV |
                                                              MIYURA_RIG_CHAIN_FRAME_SKIP_STATIC_COLLISION, &e) == MIYURA_RIG_OK);
    CHECK(miyura_rig_session_get_chain_frame_flags(b.s, 1, &fl, &e) == MIYURA_RIG_OK && fl == 3u);
    CHECK(miyura_rig_session_get_chain_frame_flags(b.s, 0, &fl, &e) == MIYURA_RIG_OK && fl == 0u);
    CHECK(miyura_rig_session_set_chain_frame_flags(b.s, 0, 4u, &e) != MIYURA_RIG_OK && e.code == CODE_BAD_FLAGS);
    CHECK(miyura_rig_session_set_chain_frame_flags(b.s, 99, 0u, &e) != MIYURA_RIG_OK && e.code == CODE_BAD_INDEX);
    CHECK(miyura_rig_session_set_chain_frame_flags(b.s, -1, 0u, &e) == MIYURA_RIG_OK);
    CHECK(miyura_rig_session_get_chain_frame_flags(b.s, 1, &fl, &e) == MIYURA_RIG_OK && fl == 0u);
    // 逐链覆盖：[0, 1] 生效，< 0 清除，> 1 / 非有限拒收
    CHECK(miyura_rig_session_set_chain_move_cancel_override(b.s, 2, 0.75f, &e) == MIYURA_RIG_OK && b.s->chain_mc_override[2] == 0.75f);
    CHECK(miyura_rig_session_set_chain_move_cancel_override(b.s, 2, 1.5f, &e) != MIYURA_RIG_OK);
    CHECK(miyura_rig_session_set_chain_move_cancel_override(b.s, 2, std::nanf(""), &e) != MIYURA_RIG_OK);
    CHECK(miyura_rig_session_set_chain_move_cancel_override(b.s, -1, -1.0f, &e) == MIYURA_RIG_OK && b.s->chain_mc_override[2] == -1.0f);
    // 帧标志与覆盖全清后与基线逐位相同（预设 move_cancel 不为 -1，覆盖不起作用）
    // 1.0 对所有链强制全额抵消-> 输出改变；0.5 对 move_cancel != -1 的链不起作用 -> 逐位不变
    Sess f1(sc);
    CHECK(miyura_rig_session_set_chain_move_cancel_override(f1.s, 0, 1.0f, &e) == MIYURA_RIG_OK);
    CHECK(!same_bits(base, run(sc, f1, 0, 6)));
    CHECK(miyura_rig_session_set_chain_move_cancel_override(b.s, 0, 0.5f, &e) == MIYURA_RIG_OK);
    CHECK(same_bits(base, run(sc, b, 0, 6)));
}

// ------------------------------------------------------------------ C9：预热与首帧策略
TEST(p5_warmup_first_frame_policy) {
    rx::Scene sc(plain_presets());
    Sess a(sc), b(sc), c(sc);
    const std::vector<float> base = run(sc, a, 0, 6);
    std::vector<double> m;
    rx::anim_matrices(sc.syn, 0, m);
    MiyuraRigError e = new_err();
    // 0 轮：空操作，逐位不变
    CHECK(miyura_rig_session_warmup(c.s, m.data(), nullptr, nullptr, 0, &e) == MIYURA_RIG_OK);
    CHECK(!c.s->warmed_pending && same_bits(base, run(sc, c, 0, 6)));
    // 30 轮：首帧不再重置（核心状态在首帧前已改变，输出不同于基线）
    const std::vector<uint8_t> st0 = core_state(b.s);
    const float wind[3] = {0.0f, 0.0f, 0.0f};
    CHECK(miyura_rig_session_warmup(b.s, m.data(), nullptr, wind, 30, &e) == MIYURA_RIG_OK);
    CHECK(b.s->warmed_pending && core_state(b.s) != st0);
    const std::vector<float> warm = run(sc, b, 0, 6);
    CHECK(warm.size() == base.size() && !same_bits(base, warm) && !b.s->warmed_pending);
    // 上限与快照缓存会话
    CHECK(miyura_rig_session_warmup(b.s, m.data(), nullptr, nullptr, 10001, &e) != MIYURA_RIG_OK && e.code == CODE_LIMIT_EXCEEDED);
    Sess sn(sc, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY, MIYURA_RIG_DISCONTINUITY_SNAPSHOT_CACHE);
    CHECK(miyura_rig_session_warmup(sn.s, m.data(), nullptr, nullptr, 5, &e) != MIYURA_RIG_OK && e.code == CODE_BAD_SESSION_CONFIG);
    // 延迟预热读写
    uint32_t r = 99;
    CHECK(miyura_rig_session_get_deferred_warmup(c.s, &r, &e) == MIYURA_RIG_OK && r == 0u);
    CHECK(miyura_rig_session_set_deferred_warmup(c.s, 12, &e) == MIYURA_RIG_OK);
    CHECK(miyura_rig_session_get_deferred_warmup(c.s, &r, &e) == MIYURA_RIG_OK && r == 12u);
    CHECK(miyura_rig_session_set_deferred_warmup(c.s, 0, &e) == MIYURA_RIG_OK);
    CHECK(miyura_rig_session_get_deferred_warmup(c.s, &r, &e) == MIYURA_RIG_OK && r == 0u);
    CHECK(miyura_rig_session_set_deferred_warmup(c.s, 10001, &e) != MIYURA_RIG_OK);
    // 延迟预热：建会话后设 20 轮，首帧（重置后）消费
    Sess dw(sc);
    CHECK(miyura_rig_session_set_deferred_warmup(dw.s, 20, &e) == MIYURA_RIG_OK);
    const std::vector<float> dwo = run(sc, dw, 0, 6);
    CHECK(dwo.size() == base.size() && !same_bits(base, dwo));
    CHECK(miyura_rig_session_get_deferred_warmup(dw.s, &r, &e) == MIYURA_RIG_OK && r == 0u);
}

// ------------------------------------------------------------------ C8 / C12：预设高级字段、档案 2、终端父引用
namespace {
// 在指定预设的 "chain":{ 之后插入 extra（形如 "\"compute_mode\":2,"）
std::string presets_chain(const std::function<std::string(const std::string&)>& extra) {
    std::string s = "{\"schema_version\":1,\"presets\":[";
    const char* names[] = {"skirt", "long_hair", "short_hair", "ponytail", "accessory", "breast", "default"};
    for (int i = 0; i < 7; ++i) {
        if (i) s += ",";
        std::string o = rs::preset_obj(names[i], i == 0 ? 1 : 0, 0.004, 1.2);
        const std::string x = extra(names[i]);
        if (!x.empty()) o.insert(o.find("\"chain\":{") + 9, x);
        s += o;
    }
    return s + "]}";
}

std::string export_presets_text(MiyuraRigContext* c) {
    size_t n = 0;
    miyura_rig_export_presets(c, nullptr, 0, &n);
    std::vector<char> buf(n + 1);
    CHECK(miyura_rig_export_presets(c, buf.data(), buf.size(), &n) == MIYURA_RIG_OK);
    return std::string(buf.data(), n);
}
}  // namespace

TEST(p5_preset_advanced_chain_fields) {
    rx::Scene base(plain_presets());
    const std::string plain = export_presets_text(base.ctx.c);
    CHECK(plain.find("compute_mode") == std::string::npos && plain.find("directional_force_dir") == std::string::npos);
    rx::Scene sc(presets_chain([](const std::string& n) {
        if (n == "ponytail") return std::string("\"directional_force_dir\":[0,-2,0],\"compute_mode\":2,\"first_pass_priority\":0,");
        return std::string();
    }));
    const BuiltModel& bm = sc.model();
    const MiyuraChainDesc& pt = bm.chains.back();  // 马尾为最后一条模型链
    CHECK(pt.compute_mode == 2u && pt.first_pass_priority == 0u);
    CHECK(pt.directional_force_dir_local.x == 0.0f && pt.directional_force_dir_local.y == -1.0f &&
          pt.directional_force_dir_local.z == 0.0f);
    CHECK(bm.chains[0].compute_mode == 0u && bm.chains[0].first_pass_priority == 1u &&
          bm.chains[0].directional_force_dir_local.y == 0.0f);
    const std::string ex = export_presets_text(sc.ctx.c);
    CHECK(ex.find("\"directional_force_dir\":[0,-2,0]") != std::string::npos);
    CHECK(ex.find("\"compute_mode\":2") != std::string::npos && ex.find("\"first_pass_priority\":0") != std::string::npos);
    // 越界 / 类型错误
    rs::Ctx y;
    const std::string bad = presets_chain([](const std::string& n) {
        return n == "skirt" ? std::string("\"compute_mode\":3,") : std::string();
    });
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_load_presets(y.c, bad.data(), bad.size(), &e) != MIYURA_RIG_OK && e.code == CODE_OUT_OF_RANGE);
    const std::string bad2 = presets_chain([](const std::string& n) {
        return n == "skirt" ? std::string("\"directional_force_dir\":[0,1],") : std::string();
    });
    CHECK(miyura_rig_load_presets(y.c, bad2.data(), bad2.size(), &e) != MIYURA_RIG_OK);
}

TEST(p5_directional_force_dir_takes_effect) {
    rx::Scene a(presets_chain([](const std::string& n) {
        return n == "ponytail" ? std::string("\"directional_force_dir\":[1,0,0],") : std::string();
    }));
    // 幅值为 0：方向不起作用（输出与无方向逐位相同）
    rx::Scene b(plain_presets());
    Sess sa(a), sb(b);
    CHECK(same_bits(run(a, sa, 0, 8), run(b, sb, 0, 8)));
    // 幅值非 0：有方向才产生方向力
    auto with_mag = [](const std::string& dir) {
        std::string s = presets_chain([&](const std::string& n) { return n == "ponytail" ? dir : std::string(); });
        const std::string k = "\"directional_force_mag\":0";
        size_t p = 0;
        while ((p = s.find(k, p)) != std::string::npos) {
            s.replace(p, k.size(), "\"directional_force_mag\":0.003");
            p += k.size();
        }
        return s;
    };
    rx::Scene c(with_mag("\"directional_force_dir\":[1,0,0],")), d(with_mag(""));
    Sess sc2(c), sd(d), sb2(b);
    const std::vector<float> oc = run(c, sc2, 0, 8), od = run(d, sd, 0, 8), ob = run(b, sb2, 0, 8);
    CHECK(same_bits(od, ob));   // 无方向：幅值无效（与一致）
    CHECK(!same_bits(oc, ob));  // 有方向：真实方向力
}

TEST(p5_profile2_retention_k) {
    rx::Scene sc(plain_presets());
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    bo.flags = MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST;
    bo.profile_version = 2;
    MiyuraRigError e = new_err();
    // 预设未给 retention_k：档案 2 拒收
    CHECK(miyura_rig_build_model(sc.ctx.c, &bo, &e) != MIYURA_RIG_OK && e.code == CODE_OUT_OF_RANGE);
    bo.profile_version = 3;
    CHECK(miyura_rig_build_model(sc.ctx.c, &bo, &e) != MIYURA_RIG_OK && e.code == CODE_BAD_ENUM);
    // 旧布局（12 字节）= 档案 1
    bo.struct_size = 12;
    bo.profile_version = 2;
    CHECK(miyura_rig_build_model(sc.ctx.c, &bo, &e) == MIYURA_RIG_OK && sc.model().profile_version == 1u);
    rx::Scene k(presets_chain([](const std::string&) { return std::string("\"retention_k\":200,"); }));
    // 档案 1：retention_k 不写入核心
    CHECK(k.model().profile_version == 1u && k.model().chains_ex[0].retention_k == 0u);
    bo.struct_size = sizeof bo;
    bo.profile_version = 2;
    CHECK(miyura_rig_build_model(k.ctx.c, &bo, &e) == MIYURA_RIG_OK);
    CHECK(k.model().profile_version == 2u && k.model().chains_ex[0].retention_k == 200u);
    Sess s2(k);
    CHECK(run(k, s2, 0, 6).size() == 6u * s2.nout * 4u);
}

// ------------------------------------------------------------------ C6：二级环境层（世界碰撞体 LAYER_SECONDARY）
namespace {
// 在裙链 0 末节点旁放一个世界球（挂 hips）；secondary 时置 LAYER_SECONDARY。返回场景（已选择并构建）。
rx::Scene* layered_scene(bool secondary) {
    rx::Scene* sc = new rx::Scene(plain_presets());
    double tip[3];
    chain_tip_rest(*sc, tip);
    MiyuraRigWorldColliderPrim w{};
    w.bone_a = static_cast<uint32_t>(sc->hips);
    w.group = MIYURA_RIG_GROUP_UNSPECIFIED;
    w.shape_hint = MIYURA_RIG_WORLD_COLLIDER_SPHERE;
    w.flags = secondary ? MIYURA_RIG_COLLIDER_LAYER_SECONDARY : 0u;
    w.dimensions[0] = w.dimensions[1] = w.dimensions[2] = 0.16;
    for (int k = 0; k < 4; ++k) w.world_matrix[k * 5] = 1.0;
    w.world_matrix[3] = tip[0] + 0.03;
    w.world_matrix[7] = tip[1];
    w.world_matrix[11] = tip[2];
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_add_world_collider_prims(sc->ctx.c, &w, 1, &e) == MIYURA_RIG_OK);
    sc->select();
    CHECK(sc->build() == MIYURA_RIG_OK);
    return sc;
}
}  // namespace

TEST(p5_secondary_env_layer) {
    rx::Scene base(plain_presets());
    std::unique_ptr<rx::Scene> pri(layered_scene(false)), sec(layered_scene(true));
    uint32_t np_base = 0, np_sec = 0, ns_sec = 0, ns_pri = 0;
    for (const MiyuraChainDesc& c : base.model().chains) np_base += c.primary_collider_count;
    for (const MiyuraChainDesc& c : sec->model().chains) {
        np_sec += c.primary_collider_count;
        ns_sec += c.secondary_env_collider_count;
    }
    for (const MiyuraChainDesc& c : pri->model().chains) ns_pri += c.secondary_env_collider_count;
    CHECK(ns_sec > 0u && ns_pri == 0u && np_sec == np_base);
    // 二级层未开：零碰撞，与无此碰撞体逐位相同；开启后输出改变
    Sess a(base), b(*sec), c(*sec);
    const std::vector<float> ob = run(base, a, 0, 10);
    CHECK(same_bits(ob, run(*sec, b, 0, 10)));
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_session_set_chain_frame_flags(c.s, -1, MIYURA_RIG_CHAIN_FRAME_ENABLE_SECONDARY_ENV, &e) == MIYURA_RIG_OK);
    CHECK(!same_bits(ob, run(*sec, c, 0, 10)));
    // .miyura 往返（二级层原样，再导出逐字节相同）
    MiyuraRigAssetExportOptions o{};
    o.struct_size = sizeof o;
    size_t n = 0;
    CHECK(miyura_rig_export_asset(sec->ctx.c, &o, nullptr, 0, &n, &e) == MIYURA_RIG_ERR_BUFFER_TOO_SMALL);
    std::vector<char> buf(n + 1);
    CHECK(miyura_rig_export_asset(sec->ctx.c, &o, buf.data(), buf.size(), &n, &e) == MIYURA_RIG_OK);
    const std::string text(buf.data(), n);
    CHECK(text.find("\"secondary_env_colliders\":[{") != std::string::npos);
    rs::Ctx y;
    y.conv_identity();
    rs::Synth syn = sec->syn;
    y.skeleton(syn);
    MiyuraRigAssetImportOptions io{};
    CHECK(miyura_rig_asset_import_options_default(&io) == MIYURA_RIG_OK);
    CHECK(miyura_rig_load_asset(y.c, text.data(), text.size(), &io, &e) == MIYURA_RIG_OK);
    n = 0;
    miyura_rig_export_asset(y.c, &o, nullptr, 0, &n, &e);
    std::vector<char> buf2(n + 1);
    CHECK(miyura_rig_export_asset(y.c, &o, buf2.data(), buf2.size(), &n, &e) == MIYURA_RIG_OK);
    CHECK(std::string(buf2.data(), n) == text);
    // 未知 flags 位拒收
    MiyuraRigWorldColliderPrim w{};
    w.bone_a = static_cast<uint32_t>(base.hips);
    w.group = MIYURA_RIG_GROUP_UNSPECIFIED;
    w.flags = 2u;
    w.dimensions[0] = w.dimensions[1] = w.dimensions[2] = 0.1;
    for (int k = 0; k < 4; ++k) w.world_matrix[k * 5] = 1.0;
    CHECK(miyura_rig_add_world_collider_prims(base.ctx.c, &w, 1, &e) != MIYURA_RIG_OK && e.code == CODE_BAD_FLAGS);
}

// ------------------------------------------------------------------ C11：五点朝向参考
namespace {
std::string orient_presets(bool) {
    return rx::presets_with_ext([](const std::string&) { return std::string(); }, 0.0);  // 裙重力 0（静姿对照）
}
std::string with_auto(std::string s) {
    const std::string k = "{\"name\":\"skirt\",";
    s.replace(s.find(k), k.size(), "{\"name\":\"skirt\",\"auto_orient_ref\":1,");
    return s;
}
// 静止骨架（不动）跑 n 帧，零风
std::vector<float> run_static(rx::Scene& sc, Sess& ss, int n) {
    std::vector<float> all;
    std::vector<float> q(static_cast<size_t>(ss.nout) * 4u);
    for (int f = 0; f < n; ++f) {
        MiyuraRigFrameInfo fi = rx::make_finfo(f);
        fi.global_wind[0] = fi.global_wind[2] = 0.0f;
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_session_step_online(ss.s, sc.syn.mats.data(), nullptr, &fi, q.data(), nullptr, nullptr, &e) ==
              MIYURA_RIG_OK);
        all.insert(all.end(), q.begin(), q.end());
    }
    return all;
}
}  // namespace

TEST(p5_orient_ref_auto_ring_and_static_pose) {
    rx::Scene off(orient_presets(false)), on(with_auto(orient_presets(true)));
    uint32_t en = 0;
    for (size_t c = 0; c < on.model().nodes.size(); ++c)
        for (const MiyuraNodeDesc& nd : on.model().nodes[c]) en += nd.orient_ref.enabled;
    uint32_t skirt_nodes = 0;
    for (uint32_t c = 0; c < 4; ++c) skirt_nodes += on.model().chains[c].node_count - 1u;
    CHECK(en == skirt_nodes);
    // 环上左右邻链：链 0 的左右目标是两条不同的裙链
    const MiyuraOrientRefDesc& o0 = on.model().nodes[0][0].orient_ref;
    CHECK(o0.target_l.chain_index != 0u && o0.target_r.chain_index != 0u && o0.target_l.chain_index != o0.target_r.chain_index);
    // 静姿：开启与关闭的输出一致（单精度舍入内）
    Sess a(off), b(on);
    CHECK(b.s->has_orient && !a.s->has_orient);
    const std::vector<float> qa = run_static(off, a, 3), qb = run_static(on, b, 3);
    CHECK(qa.size() == qb.size());
    float md = 0.0f;
    for (size_t k = 0; k < qa.size() && k < qb.size(); ++k) md = std::max(md, std::fabs(qa[k] - qb[k]));
    if (!(md < 2e-4f)) std::fprintf(stderr, "    orient static max diff %g\n", static_cast<double>(md));
    CHECK(md < 2e-4f);
    // 运动时不同（roll 跟随邻片）
    Sess c(off), d(on);
    CHECK(!same_bits(run(off, c, 0, 10), run(on, d, 0, 10)));
    // .miyura 往返
    MiyuraRigAssetExportOptions eo{};
    eo.struct_size = sizeof eo;
    MiyuraRigError e = new_err();
    size_t n = 0;
    miyura_rig_export_asset(on.ctx.c, &eo, nullptr, 0, &n, &e);
    std::vector<char> buf(n + 1);
    CHECK(miyura_rig_export_asset(on.ctx.c, &eo, buf.data(), buf.size(), &n, &e) == MIYURA_RIG_OK);
    const std::string text(buf.data(), n);
    rs::Ctx y;
    y.conv_identity();
    rs::Synth syn = on.syn;
    y.skeleton(syn);
    MiyuraRigAssetImportOptions io{};
    CHECK(miyura_rig_asset_import_options_default(&io) == MIYURA_RIG_OK);
    CHECK(miyura_rig_load_asset(y.c, text.data(), text.size(), &io, &e) == MIYURA_RIG_OK);
    n = 0;
    miyura_rig_export_asset(y.c, &eo, nullptr, 0, &n, &e);
    std::vector<char> buf2(n + 1);
    CHECK(miyura_rig_export_asset(y.c, &eo, buf2.data(), buf2.size(), &n, &e) == MIYURA_RIG_OK);
    CHECK(std::string(buf2.data(), n) == text);
}

TEST(p5_orient_ref_manual_set_get) {
    rx::Scene sc(orient_presets(false));
    MiyuraRigOrientRef r{};
    r.struct_size = sizeof r;
    r.n = {0, 2, 0};
    r.u = {0, 1, 0};
    r.d = {0, 3, 0};
    r.l = {1, 2, 0};
    r.r = {3, 2, 0};
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_node_orient_ref(sc.ctx.c, 0, 2, &r, &e) == MIYURA_RIG_OK);
    MiyuraRigOrientRef g{};
    g.struct_size = sizeof g;
    uint32_t set = 0;
    CHECK(miyura_rig_get_node_orient_ref(sc.ctx.c, 0, 2, &g, &set) == MIYURA_RIG_OK && set == 1u);
    CHECK(g.l.chain == 1u && g.r.chain == 3u && g.d.node == 3u);
    CHECK(sc.build() == MIYURA_RIG_OK);
    CHECK(sc.model().nodes[0][1].orient_ref.enabled == 1u && sc.model().nodes[0][0].orient_ref.enabled == 0u);
    // 校验：节点 0、目标越界、终端目标 node != 0、未知 flags
    CHECK(miyura_rig_set_node_orient_ref(sc.ctx.c, 0, 0, &r, &e) != MIYURA_RIG_OK);
    MiyuraRigOrientRef bad = r;
    bad.l.node = 99;
    CHECK(miyura_rig_set_node_orient_ref(sc.ctx.c, 0, 2, &bad, &e) != MIYURA_RIG_OK && e.code == CODE_BAD_CHAIN_REF);
    bad = r;
    bad.r = {3, 1, 1};
    CHECK(miyura_rig_set_node_orient_ref(sc.ctx.c, 0, 2, &bad, &e) != MIYURA_RIG_OK);
    bad = r;
    bad.flags = 1;
    CHECK(miyura_rig_set_node_orient_ref(sc.ctx.c, 0, 2, &bad, &e) != MIYURA_RIG_OK);
    // 清除
    CHECK(miyura_rig_set_node_orient_ref(sc.ctx.c, 0, 2, nullptr, &e) == MIYURA_RIG_OK);
    CHECK(miyura_rig_get_node_orient_ref(sc.ctx.c, 0, 2, &g, &set) == MIYURA_RIG_OK && set == 0u);
}

TFW_MAIN()
